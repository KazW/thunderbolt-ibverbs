// SPDX-License-Identifier: GPL-2.0
/*
 * Multi-hop routing: node ids, distance-vector advertisements, the routing
 * table (RIB) and the forwarding table (FIB) the relay uses. See route.h.
 *
 * Advertisements are TBV_NATIVE_DATA_OP_ROUTE control frames on the data
 * rings, one per known host, sent every TBV_ROUTE_ADV_MS and at once when
 * a link comes up or goes away. They take no data credit and may be lost;
 * an entry lives TBV_ROUTE_HOLD_MS after its last advertisement, so it
 * survives two lost rounds. Loops: split horizon with poisoned reverse (a
 * route learned from a neighbour goes back to it as unreachable), a
 * TBV_ROUTE_MAX_HOPS metric limit (counting to infinity stops there), a
 * hop limit in every routed frame, and hosts lost from the FIB are
 * advertised as unreachable for TBV_ROUTE_WITHDRAW_MS. A link going away
 * drops the routes learned over it at once. Exclusive links: see route.h.
 */

#define pr_fmt(fmt) "thunderbolt_ibverbs: " fmt

#include <linux/debugfs.h>
#include <linux/jhash.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/thunderbolt.h>
#include <linux/uaccess.h>

#include "tbv.h"

#define TBV_ROUTE_ADV_MS 1000
#define TBV_ROUTE_WITHDRAW_MS 3000
#define TBV_ROUTE_RX_QUEUE_MAX 256u
/* Frames one neighbour gets in a round: self, hosts, withdrawn hosts. */
#define TBV_ROUTE_ADV_MAX_FRAMES 48u
/* Unmatched route_exclusive names: first check after load, then repeats. */
#define TBV_ROUTE_EXCL_GRACE_MS 30000
#define TBV_ROUTE_EXCL_WARN_MS 60000
/* "host:<uuid>/<NHI PCI address>" and its NUL. */
#define TBV_ROUTE_EXCL_NAME 64

static ushort route_node_id;
module_param(route_node_id, ushort, 0444);
MODULE_PARM_DESC(route_node_id,
		 "Multi-hop node id of this host (1-65534); 0 derives one from the per-boot host id");

static char *route_exclusive = "";
module_param(route_exclusive, charp, 0444);
MODULE_PARM_DESC(route_exclusive,
		 "Links kept to traffic between the two hosts at their ends, comma-separated: <NHI PCI address>/<XDomain route, hex>, e.g. 0000:67:00.0/1, or host:<remote host router UUID>[/<NHI PCI address>] (default: none; shows the list given at load: debugfs route_exclusive changes and shows the current one)");

struct tbv_route_rx_item {
	struct list_head node;
	u8 from[16];
	/* It came over an exclusive link. */
	bool exclusive;
	struct tbv_native_route_adv adv;
};

static const u8 tbv_route_zero_host[16];

u16 tbv_route_local_node(const struct tbv_state *state)
{
	return state->route ? state->route->node_id : 0;
}

static u32 tbv_route_link_lanes(u32 width)
{
	/* enum tb_link_width bits: SINGLE 1, DUAL 2, ASYM_TX 4, ASYM_RX 8. */
	if (width & BIT(1))
		return 2;
	if (width & BIT(2))
		return 3;
	return 1;
}

static bool tbv_route_rail_usable_locked(const struct tbv_rail *rail)
{
	return tbv_rail_data_ready(rail) && !rail->removing &&
	       READ_ONCE(rail->path.multihop);
}

bool tbv_route_path_exclusive(const struct tbv_path *path)
{
	return READ_ONCE(path->route_exclusive) ||
	       READ_ONCE(path->route_exclusive_remote);
}

/*
 * Usable, and the neighbour's ROUTE frames arrive on it: traffic flows both
 * ways. The neighbour sends them on every usable rail, so each rail of a
 * link is heard on its own.
 */
static bool tbv_route_rail_live_locked(const struct tbv_rail *rail)
{
	unsigned long heard = READ_ONCE(rail->path.route_heard);

	return tbv_route_rail_usable_locked(rail) && heard &&
	       time_before(jiffies, heard + msecs_to_jiffies(TBV_ROUTE_HOLD_MS));
}

/* Heard, and not exclusive: it may carry transit and routed frames. */
bool tbv_route_rail_heard_locked(const struct tbv_rail *rail)
{
	if (!tbv_route_rail_live_locked(rail))
		return false;
	/* The flags tbv_route_rx_adv() set before route_heard. */
	smp_rmb();
	return !tbv_route_path_exclusive(&rail->path);
}

bool tbv_route_link_exclusive_locked(const struct tbv_peer *peer)
{
	const struct tbv_rail *rail;

	lockdep_assert_held(&peer->state->lock);
	list_for_each_entry(rail, &peer->rails, node) {
		if (!tbv_route_rail_live_locked(rail))
			continue;
		/* The flags tbv_route_rx_adv() set before route_heard. */
		smp_rmb();
		if (tbv_route_path_exclusive(&rail->path))
			return true;
	}
	return false;
}

static bool tbv_route_peer_is_self_locked(const struct tbv_peer *peer)
{
	return peer->remote_host_known &&
	       !memcmp(peer->remote_host_id, peer->state->native_host_id, 16);
}

static bool tbv_route_peer_to_locked(const struct tbv_peer *peer,
				     const u8 host[16])
{
	return peer->remote_host_known && !tbv_route_peer_is_self_locked(peer) &&
	       !memcmp(peer->remote_host_id, host, 16);
}

/*
 * Bandwidth of the direct links to neighbour @host that can carry routed
 * frames (@transit), or of all its heard links, in Mb/s: link speed times
 * lanes per cable, once per cable with such a rail (the rails of one cable
 * share it). 0: none.
 */
static u32 tbv_route_link_bw_locked(struct tbv_state *state, const u8 host[16],
				    bool transit)
{
	struct tbv_peer *peer;
	u64 bw = 0;

	lockdep_assert_held(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		if (!tbv_route_peer_to_locked(peer, host))
			continue;
		list_for_each_entry(rail, &peer->rails, node) {
			if (transit ? !tbv_route_rail_heard_locked(rail) :
				      !tbv_route_rail_live_locked(rail))
				continue;
			bw += (u64)max_t(u32, rail->link_speed, 1) * 1000 *
			      tbv_route_link_lanes(rail->link_width);
			break;
		}
	}
	return min_t(u64, bw, U32_MAX - 1);
}

/*
 * Neighbour @host's "last transit heard" time: the latest ROUTE frame heard
 * on a rail of a link to it that is not set exclusive at either end and is
 * not being removed (0: none). A reset clears route_heard but keeps this.
 */
static unsigned long tbv_route_transit_heard_at_locked(struct tbv_state *state,
						       const u8 host[16])
{
	unsigned long last = 0;
	struct tbv_peer *peer;
	struct tbv_rail *rail;

	list_for_each_entry(peer, &state->peers, node) {
		if (!tbv_route_peer_to_locked(peer, host))
			continue;
		list_for_each_entry(rail, &peer->rails, node) {
			unsigned long heard =
				READ_ONCE(rail->path.route_transit_heard);

			/* The flags tbv_route_rx_adv() set before it. */
			smp_rmb();
			if (!heard || rail->removing ||
			    tbv_route_path_exclusive(&rail->path))
				continue;
			if (!last || time_after(heard, last))
				last = heard;
		}
	}
	return last;
}

/*
 * Whether neighbour @host may be a transit hop now: a link to it that is
 * not exclusive was heard within TBV_ROUTE_HOLD_MS. A link that exists but
 * stays silent (one-way, stuck not ready, quarantined) stops counting once
 * that time is over, as a link that is only reset rides it out. Routes
 * through a neighbour that is not are advertised to nobody and dropped,
 * and its own entry serves only for its node id and GIDs. A "soft"
 * exclusive mode (transit as a last resort) would start here; see route.h.
 */
static bool tbv_route_transit_heard_locked(struct tbv_state *state,
					   const u8 host[16])
{
	unsigned long last = tbv_route_transit_heard_at_locked(state, host);

	return last &&
	       time_before(jiffies, last + msecs_to_jiffies(TBV_ROUTE_HOLD_MS));
}

static void tbv_route_entry_del(struct tbv_route_entry *e)
{
	list_del(&e->node);
	kfree(e);
}

/*
 * The best RIB entry for @host: fewest hops, most bandwidth, lowest via;
 * with @transit, among those whose next hop may be a transit hop now
 * (tbv_route_transit_heard_locked()). That one carries frames: the FIB,
 * the next hop and the advertisements use it. Without @transit, the
 * host's node id and GIDs, which a neighbour reached only over exclusive
 * links still has.
 */
static struct tbv_route_entry *
tbv_route_pick_locked(struct tbv_route_state *rs, const u8 host[16],
		      bool transit)
{
	struct tbv_route_entry *best = NULL;
	struct tbv_route_entry *e;

	list_for_each_entry(e, &rs->rib, node) {
		if (memcmp(e->host, host, 16))
			continue;
		if (transit && !tbv_route_transit_heard_locked(rs->state, e->via))
			continue;
		if (!best || e->hops < best->hops ||
		    (e->hops == best->hops &&
		     (e->bw_mbps > best->bw_mbps ||
		      (e->bw_mbps == best->bw_mbps &&
		       memcmp(e->via, best->via, 16) < 0))))
			best = e;
	}
	return best;
}

static struct tbv_route_entry *
tbv_route_best_locked(struct tbv_route_state *rs, const u8 host[16])
{
	return tbv_route_pick_locked(rs, host, false);
}

static struct tbv_route_entry *
tbv_route_best_transit_locked(struct tbv_route_state *rs, const u8 host[16])
{
	return tbv_route_pick_locked(rs, host, true);
}

static bool tbv_route_is_best_locked(struct tbv_route_state *rs,
				     struct tbv_route_entry *e)
{
	return tbv_route_best_locked(rs, e->host) == e;
}

/* Whether another best route's host uses @e's node id. */
static bool tbv_route_node_clash_locked(struct tbv_route_state *rs,
					struct tbv_route_entry *e)
{
	struct tbv_route_entry *o;

	if (e->node_id == rs->node_id)
		return true;
	list_for_each_entry(o, &rs->rib, node) {
		if (o->node_id != e->node_id || !memcmp(o->host, e->host, 16))
			continue;
		if (tbv_route_is_best_locked(rs, o))
			return true;
	}
	return false;
}

static void tbv_route_fib_put_paths(struct tbv_fib *fib)
{
	u32 i;
	u32 j;

	for (i = 0; i < fib->count; i++)
		for (j = 0; j < fib->e[i].npaths; j++)
			tbv_rail_put(fib->e[i].paths[j]->rail);
}

static void tbv_route_fib_free_rcu(struct rcu_head *head)
{
	struct tbv_fib *fib = container_of(head, struct tbv_fib, rcu);

	tbv_route_fib_put_paths(fib);
	kfree(fib);
}

/* The FIB from the RIB and the links that are up now. */
static struct tbv_fib *tbv_route_fib_build_locked(struct tbv_route_state *rs)
{
	struct tbv_state *state = rs->state;
	struct tbv_route_entry *e;
	struct tbv_fib *fib;
	u32 n = 0;

	lockdep_assert_held(&state->lock);
	list_for_each_entry(e, &rs->rib, node)
		n++;
	fib = kzalloc(struct_size(fib, e, n), GFP_KERNEL);
	if (!fib)
		return NULL;

	list_for_each_entry(e, &rs->rib, node) {
		struct tbv_fib_entry *fe = &fib->e[fib->count];
		struct tbv_route_entry *via_best;
		struct tbv_peer *peer;

		if (tbv_route_best_transit_locked(rs, e->host) != e)
			continue;
		if (tbv_route_node_clash_locked(rs, e)) {
			atomic64_inc(&rs->node_collisions);
			pr_warn_ratelimited("route: node 0x%04x is claimed by host %16phN and another; not routing to it\n",
					    e->node_id, e->host);
			continue;
		}
		via_best = tbv_route_best_locked(rs, e->via);
		fe->node_id = e->node_id;
		fe->via_node = via_best ? via_best->node_id : 0;
		fe->hops = e->hops;
		fe->bw_mbps = e->bw_mbps;
		memcpy(fe->host, e->host, 16);
		memcpy(fe->via, e->via, 16);
		list_for_each_entry(peer, &state->peers, node) {
			struct tbv_rail *rail;

			if (!tbv_route_peer_to_locked(peer, e->via))
				continue;
			list_for_each_entry(rail, &peer->rails, node) {
				if (fe->npaths == TBV_FIB_MAX_PATHS)
					break;
				if (!tbv_route_rail_heard_locked(rail))
					continue;
				refcount_inc(&rail->refcnt);
				fe->paths[fe->npaths++] = &rail->path;
			}
		}
		if (fe->npaths)
			fib->count++;
	}
	return fib;
}

static bool tbv_route_fib_equal(const struct tbv_fib *a,
				const struct tbv_fib *b)
{
	u32 i;

	if (!a || !b)
		return a == b;
	if (a->count != b->count)
		return false;
	for (i = 0; i < a->count; i++) {
		const struct tbv_fib_entry *x = &a->e[i];
		const struct tbv_fib_entry *y = &b->e[i];

		if (x->node_id != y->node_id || x->via_node != y->via_node ||
		    x->hops != y->hops || x->bw_mbps != y->bw_mbps ||
		    x->npaths != y->npaths || memcmp(x->host, y->host, 16) ||
		    memcmp(x->via, y->via, 16) ||
		    memcmp(x->paths, y->paths, x->npaths * sizeof(x->paths[0])))
			return false;
	}
	return true;
}

static const struct tbv_fib_entry *
tbv_route_fib_find(const struct tbv_fib *fib, u16 node_id)
{
	u32 i;

	if (!fib)
		return NULL;
	for (i = 0; i < fib->count; i++)
		if (fib->e[i].node_id == node_id)
			return &fib->e[i];
	return NULL;
}

static void tbv_route_note_withdrawn_locked(struct tbv_route_state *rs,
					    const struct tbv_fib_entry *fe)
{
	u32 i;
	u32 slot = 0;

	for (i = 0; i < TBV_ROUTE_MAX_WITHDRAWN; i++) {
		if (!memcmp(rs->withdrawn[i].host, fe->host, 16)) {
			slot = i;
			break;
		}
		if (time_before(rs->withdrawn[i].until,
				rs->withdrawn[slot].until))
			slot = i;
	}
	memcpy(rs->withdrawn[slot].host, fe->host, 16);
	rs->withdrawn[slot].node_id = fe->node_id;
	rs->withdrawn[slot].until = jiffies +
				    msecs_to_jiffies(TBV_ROUTE_WITHDRAW_MS);
}

/*
 * Rebuilds the FIB and publishes it when it changed. Returns whether it
 * did. Hosts that left it are advertised as unreachable for a while.
 */
static bool tbv_route_fib_update_locked(struct tbv_route_state *rs)
{
	struct tbv_fib *old;
	struct tbv_fib *fib;
	u32 i;

	lockdep_assert_held(&rs->state->lock);
	fib = tbv_route_fib_build_locked(rs);
	if (!fib)
		return false;
	old = rcu_dereference_protected(rs->fib,
					lockdep_is_held(&rs->state->lock));
	if (tbv_route_fib_equal(old, fib)) {
		tbv_route_fib_put_paths(fib);
		kfree(fib);
		return false;
	}
	for (i = 0; old && i < old->count; i++) {
		const struct tbv_fib_entry *ne;

		ne = tbv_route_fib_find(fib, old->e[i].node_id);
		if (!ne || memcmp(ne->host, old->e[i].host, 16))
			tbv_route_note_withdrawn_locked(rs, &old->e[i]);
	}
	for (i = 0; i < fib->count; i++) {
		u32 j;

		for (j = 0; j < TBV_ROUTE_MAX_WITHDRAWN; j++)
			if (!memcmp(rs->withdrawn[j].host, fib->e[i].host, 16))
				memset(&rs->withdrawn[j], 0,
				       sizeof(rs->withdrawn[j]));
	}
	rcu_assign_pointer(rs->fib, fib);
	if (old)
		call_rcu(&old->rcu, tbv_route_fib_free_rcu);
	atomic64_inc(&rs->fib_changes);
	return true;
}

/* Whether any link to neighbour @host is still there (not being removed). */
static bool tbv_route_has_link_locked(struct tbv_state *state,
				      const u8 host[16])
{
	struct tbv_peer *peer;
	struct tbv_rail *rail;

	list_for_each_entry(peer, &state->peers, node) {
		if (!tbv_route_peer_to_locked(peer, host))
			continue;
		list_for_each_entry(rail, &peer->rails, node)
			if (!rail->removing)
				return true;
	}
	return false;
}

/*
 * Drops RIB entries that expired, whose neighbour has no link left at all,
 * or that lead through a neighbour that is no transit hop now (only
 * exclusive links, or its normal ones silent past the hold time): the
 * neighbour's own entry stays. A link that is only silent for now (not
 * heard, not ready, being reset) keeps them until their hold time ends:
 * the FIB leaves its rails out meanwhile. Returns whether any went.
 */
static bool tbv_route_expire_locked(struct tbv_route_state *rs)
{
	struct tbv_route_entry *e;
	struct tbv_route_entry *tmp;
	bool changed = false;

	list_for_each_entry_safe(e, tmp, &rs->rib, node) {
		if (time_after(jiffies, e->expires) ||
		    !tbv_route_has_link_locked(rs->state, e->via) ||
		    (memcmp(e->host, e->via, 16) &&
		     !tbv_route_transit_heard_locked(rs->state, e->via))) {
			tbv_route_entry_del(e);
			changed = true;
		}
	}
	return changed;
}

/*
 * Applies one advertisement from neighbour @from, which came over an
 * @exclusive link (that link takes only the neighbour's own). Returns
 * whether the RIB changed.
 */
static bool tbv_route_apply_adv_locked(struct tbv_route_state *rs,
				       const u8 from[16],
				       const struct tbv_native_route_adv *adv,
				       bool exclusive)
{
	struct tbv_state *state = rs->state;
	struct tbv_route_entry *e;
	struct tbv_route_entry *found = NULL;
	bool own = !memcmp(adv->host_id, from, 16);
	u8 flags = adv->flags & TBV_NATIVE_ROUTE_F_TRUNCATED;
	u32 link_bw;
	u8 hops;

	if (!memcmp(adv->host_id, state->native_host_id, 16))
		return false;
	if (adv->node == rs->node_id) {
		atomic64_inc(&rs->node_collisions);
		pr_warn_ratelimited("route: host %16phN uses this host's node id 0x%04x; set route_node_id\n",
				    adv->host_id, adv->node);
		return false;
	}
	/* Only a neighbour's own advertisement may name it as its own host. */
	if (own && adv->hops)
		return false;
	if (exclusive && !own) {
		atomic64_inc(&rs->adv_rx_exclusive_filtered);
		return false;
	}
	/* The neighbour itself is reachable over any link, transit over some. */
	link_bw = tbv_route_link_bw_locked(state, from, true);
	if (!link_bw && own)
		link_bw = tbv_route_link_bw_locked(state, from, false);
	if (!link_bw)
		return false;

	list_for_each_entry(e, &rs->rib, node) {
		if (!memcmp(e->host, adv->host_id, 16) &&
		    !memcmp(e->via, from, 16)) {
			found = e;
			break;
		}
	}
	hops = adv->hops + 1;
	if (adv->hops >= TBV_NATIVE_ROUTE_HOPS_INFINITY ||
	    hops > TBV_ROUTE_MAX_HOPS) {
		if (!found)
			return false;
		tbv_route_entry_del(found);
		return true;
	}

	if (!found) {
		found = kzalloc(sizeof(*found), GFP_KERNEL);
		if (!found)
			return false;
		memcpy(found->host, adv->host_id, 16);
		memcpy(found->via, from, 16);
		list_add_tail(&found->node, &rs->rib);
		e = NULL;
	} else {
		e = found;
	}
	found->expires = jiffies + msecs_to_jiffies(TBV_ROUTE_HOLD_MS);
	if (e && e->node_id == adv->node && e->hops == hops &&
	    e->bw_mbps == min(adv->bw_mbps, link_bw) &&
	    e->flags == flags && e->gid_count == adv->gid_count &&
	    !memcmp(e->gids, adv->gids, adv->gid_count * 16))
		return false;
	found->node_id = adv->node;
	found->hops = hops;
	found->flags = flags;
	found->bw_mbps = min(adv->bw_mbps, link_bw);
	found->gid_count = adv->gid_count;
	memcpy(found->gids, adv->gids, sizeof(found->gids));
	return true;
}

static void tbv_route_schedule_adv(struct tbv_route_state *rs,
				   unsigned long delay)
{
	if (!READ_ONCE(rs->stopping))
		mod_delayed_work(rs->state->workqueue, &rs->adv_work, delay);
}

static void tbv_route_schedule_qp_check(struct tbv_route_state *rs)
{
	if (!READ_ONCE(rs->stopping))
		queue_work(rs->state->workqueue, &rs->qp_work);
}

static void tbv_route_rx_work(struct work_struct *work)
{
	struct tbv_route_state *rs = container_of(work, struct tbv_route_state,
						  rx_work);
	struct tbv_state *state = rs->state;
	LIST_HEAD(items);
	bool changed = false;
	bool fib_changed = false;
	bool excl_changed;
	unsigned long flags;

	spin_lock_irqsave(&rs->rx_lock, flags);
	list_splice_init(&rs->rx_queue, &items);
	rs->rx_queued = 0;
	spin_unlock_irqrestore(&rs->rx_lock, flags);
	excl_changed = atomic_xchg(&rs->excl_changed, 0);

	mutex_lock(&state->lock);
	while (!list_empty(&items)) {
		struct tbv_route_rx_item *it =
			list_first_entry(&items, struct tbv_route_rx_item, node);

		list_del(&it->node);
		changed |= tbv_route_apply_adv_locked(rs, it->from, &it->adv,
						      it->exclusive);
		kfree(it);
	}
	/* A neighbour set or cleared a link exclusive: as a local change. */
	if (excl_changed)
		changed = tbv_route_expire_locked(rs) || changed;
	if (changed || excl_changed)
		fib_changed = tbv_route_fib_update_locked(rs);
	mutex_unlock(&state->lock);

	if (fib_changed || excl_changed) {
		/* Triggered update: tell the neighbours now. */
		tbv_route_schedule_adv(rs, 0);
		tbv_route_schedule_qp_check(rs);
	}
}

void tbv_route_rx_adv(struct tbv_state *state, struct tbv_path *path,
		      const struct tbv_native_data_header *hdr,
		      const void *buf, u32 len)
{
	struct tbv_route_state *rs = state->route;
	struct tbv_route_rx_item *it;
	struct tbv_peer *peer;
	unsigned long flags;
	bool own;

	if (!rs || READ_ONCE(rs->stopping))
		return;
	atomic64_inc(&rs->adv_rx);
	peer = path->rail ? path->rail->peer : NULL;
	if (!READ_ONCE(path->multihop) || !peer || !peer->remote_host_known ||
	    tbv_route_peer_is_self_locked(peer)) {
		atomic64_inc(&rs->adv_rx_dropped);
		return;
	}
	it = kmalloc(sizeof(*it), GFP_ATOMIC);
	if (!it) {
		atomic64_inc(&rs->adv_rx_dropped);
		return;
	}
	if (len < TBV_NATIVE_DATA_HDR_SIZE ||
	    tbv_native_route_parse(hdr,
				   (const u8 *)buf + TBV_NATIVE_DATA_HDR_SIZE,
				   len - TBV_NATIVE_DATA_HDR_SIZE, &it->adv)) {
		atomic64_inc(&rs->adv_rx_bad);
		kfree(it);
		return;
	}
	/* Set under state->lock when the link negotiated; checked again. */
	memcpy(it->from, peer->remote_host_id, 16);
	own = !memcmp(it->adv.host_id, it->from, 16) && !it->adv.hops;
	if (own) {
		bool remote = it->adv.flags & TBV_NATIVE_ROUTE_F_EXCLUSIVE;

		if (READ_ONCE(path->route_exclusive_remote) != remote) {
			WRITE_ONCE(path->route_exclusive_remote, remote);
			/* For rx_work or adv_work, even if @it is dropped. */
			atomic_set(&rs->excl_changed, 1);
		}
		WRITE_ONCE(path->route_peer_node, it->adv.node);
	}
	it->exclusive = tbv_route_path_exclusive(path);
	/* tbv_route_rail_heard_locked() sees the flag with route_heard. */
	smp_wmb();
	WRITE_ONCE(path->route_heard, jiffies ?: 1);
	WRITE_ONCE(path->route_transit_heard, jiffies ?: 1);

	spin_lock_irqsave(&rs->rx_lock, flags);
	if (rs->rx_queued >= TBV_ROUTE_RX_QUEUE_MAX) {
		spin_unlock_irqrestore(&rs->rx_lock, flags);
		atomic64_inc(&rs->adv_rx_dropped);
		kfree(it);
		if (atomic_read(&rs->excl_changed))
			queue_work(state->workqueue, &rs->rx_work);
		return;
	}
	list_add_tail(&it->node, &rs->rx_queue);
	rs->rx_queued++;
	spin_unlock_irqrestore(&rs->rx_lock, flags);
	queue_work(state->workqueue, &rs->rx_work);
}

bool tbv_route_local_rx_allowed(struct tbv_state *state,
				const struct tbv_path *path, u16 src)
{
	struct tbv_route_state *rs = state->route;
	u16 peer;

	if (!rs || !tbv_route_path_exclusive(path))
		return true;
	/*
	 * From the neighbour at the link's far end, or from this host by
	 * way of it (a loop), as the relay lets in (relay.c).
	 */
	peer = READ_ONCE(path->route_peer_node);
	if ((peer && src == peer) || src == rs->node_id)
		return true;
	atomic64_inc(&rs->endpoint_drop_exclusive);
	pr_debug_ratelimited("route: routed frame from node 0x%04x came in on an exclusive link from node 0x%04x; dropped\n",
			     src, peer);
	return false;
}

struct tbv_route_adv_out {
	struct tbv_path *path;
	u8 host[16];
};

/* One frame per advertised host, for the neighbour @to. */
static u32 tbv_route_build_advs_locked(struct tbv_route_state *rs,
				       const u8 to[16],
				       const struct tbv_native_route_adv *self,
				       u8 (*frames)[256], u32 *lens, u32 max)
{
	struct tbv_native_route_adv adv;
	struct tbv_route_entry *e;
	u32 n = 0;
	u32 i;
	int len;

	len = tbv_native_route_build(frames[n], 256, self);
	if (len > 0)
		lens[n++] = len;

	list_for_each_entry(e, &rs->rib, node) {
		struct tbv_route_entry *t;

		if (n == max)
			break;
		if (!tbv_route_is_best_locked(rs, e) ||
		    tbv_route_node_clash_locked(rs, e))
			continue;
		/*
		 * The route that carries frames (@e names the host); a host
		 * with none, reached only over exclusive links or silent
		 * ones, is no transit destination. Split horizon, poisoned
		 * reverse on the route used.
		 */
		t = tbv_route_best_transit_locked(rs, e->host);
		memset(&adv, 0, sizeof(adv));
		memcpy(adv.host_id, e->host, 16);
		adv.node = e->node_id;
		adv.hops = t && memcmp(t->via, to, 16) ?
			   t->hops : TBV_NATIVE_ROUTE_HOPS_INFINITY;
		adv.flags = e->flags;
		adv.bw_mbps = t ? t->bw_mbps : e->bw_mbps;
		adv.gid_count = e->gid_count;
		memcpy(adv.gids, e->gids, sizeof(adv.gids));
		len = tbv_native_route_build(frames[n], 256, &adv);
		if (len > 0)
			lens[n++] = len;
	}
	for (i = 0; i < TBV_ROUTE_MAX_WITHDRAWN && n < max; i++) {
		struct tbv_route_withdrawn *w = &rs->withdrawn[i];

		if (!w->node_id || time_after(jiffies, w->until))
			continue;
		memset(&adv, 0, sizeof(adv));
		memcpy(adv.host_id, w->host, 16);
		adv.node = w->node_id;
		adv.hops = TBV_NATIVE_ROUTE_HOPS_INFINITY;
		len = tbv_native_route_build(frames[n], 256, &adv);
		if (len > 0)
			lens[n++] = len;
	}
	return n;
}

static void tbv_route_excl_check_locked(struct tbv_route_state *rs);

static void tbv_route_adv_work(struct work_struct *work)
{
	struct tbv_route_state *rs = container_of(to_delayed_work(work),
						  struct tbv_route_state,
						  adv_work);
	struct tbv_state *state = rs->state;
	struct tbv_native_route_adv *self;
	struct tbv_peer *peer;
	u8 (*frames)[256];
	/* This host's own advertisement: [1] flagged for exclusive links. */
	u8 (*own)[256];
	int own_len[2];
	u32 *lens;
	bool truncated = false;
	bool fib_changed;
	bool excl_changed;

	if (READ_ONCE(rs->stopping))
		return;

	self = kzalloc(sizeof(*self), GFP_KERNEL);
	frames = kmalloc_array(TBV_ROUTE_ADV_MAX_FRAMES, 256, GFP_KERNEL);
	lens = kcalloc(TBV_ROUTE_ADV_MAX_FRAMES, sizeof(*lens), GFP_KERNEL);
	own = kmalloc_array(2, 256, GFP_KERNEL);
	if (!self || !frames || !lens || !own)
		goto out;

	memcpy(self->host_id, state->native_host_id, 16);
	self->node = rs->node_id;
	self->hops = 0;
	self->bw_mbps = U32_MAX;
	self->gid_count = tbv_native_control_local_gids(
		self->gids, TBV_NATIVE_ROUTE_MAX_GIDS, &truncated);
	if (truncated)
		self->flags |= TBV_NATIVE_ROUTE_F_TRUNCATED;
	own_len[0] = tbv_native_route_build(own[0], 256, self);
	self->flags |= TBV_NATIVE_ROUTE_F_EXCLUSIVE;
	own_len[1] = tbv_native_route_build(own[1], 256, self);
	self->flags &= ~TBV_NATIVE_ROUTE_F_EXCLUSIVE;

	/* A neighbour's flag changed (tbv_route_rx_adv()); rx_work may not. */
	excl_changed = atomic_xchg(&rs->excl_changed, 0);
	mutex_lock(&state->lock);
	fib_changed = tbv_route_expire_locked(rs);
	fib_changed = tbv_route_fib_update_locked(rs) || fib_changed;
	tbv_route_excl_check_locked(rs);

	/*
	 * Every usable rail to every neighbour host carries ROUTE frames, so
	 * the neighbour hears each rail on its own (route_heard) and one rail
	 * that resets or goes one-way leaves the others in use. The full set
	 * goes on one rail per peer, preferring one heard here; the other
	 * rails carry only this host's own advertisement, which is enough to
	 * be heard: per round at most TBV_ROUTE_ADV_MAX_FRAMES plus one frame
	 * per further rail. An exclusive rail never carries the full set,
	 * only the own advertisement, flagged when this end set it. state->lock
	 * is held across the sends: tbv_path_send() only queues a control
	 * frame, and the rail cannot go away under it.
	 */
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;
		struct tbv_path *full = NULL;
		u32 n = 0;
		u32 i;

		if (!peer->remote_host_known ||
		    tbv_route_peer_is_self_locked(peer))
			continue;
		list_for_each_entry(rail, &peer->rails, node) {
			if (!tbv_route_rail_usable_locked(rail) ||
			    tbv_route_path_exclusive(&rail->path))
				continue;
			if (!full || (tbv_route_rail_live_locked(rail) &&
				      !tbv_route_rail_live_locked(full->rail)))
				full = &rail->path;
		}
		if (full)
			n = tbv_route_build_advs_locked(rs, peer->remote_host_id,
							self, frames, lens,
							TBV_ROUTE_ADV_MAX_FRAMES);
		list_for_each_entry(rail, &peer->rails, node) {
			struct tbv_path *path = &rail->path;
			bool excl = READ_ONCE(path->route_exclusive);
			int ret;

			if (!tbv_route_rail_usable_locked(rail))
				continue;
			/* frames[0] is this host's own advertisement too. */
			for (i = 0; i < (path == full ? n : 1u); i++) {
				ret = -EINVAL;
				if (path == full)
					ret = tbv_path_send(path, frames[i],
							    lens[i],
							    TBV_PATH_SEND_CONTROL,
							    NULL, NULL);
				else if (own_len[excl] > 0)
					ret = tbv_path_send(path, own[excl],
							    own_len[excl],
							    TBV_PATH_SEND_CONTROL,
							    NULL, NULL);
				if (ret)
					atomic64_inc(&rs->adv_tx_error);
				else
					atomic64_inc(&rs->adv_tx);
			}
		}
	}
	mutex_unlock(&state->lock);

	if (fib_changed || excl_changed ||
	    atomic_read(&rs->qp_rebind_waiting))
		tbv_route_schedule_qp_check(rs);
out:
	kfree(own);
	kfree(lens);
	kfree(frames);
	kfree(self);
	tbv_route_schedule_adv(rs, msecs_to_jiffies(TBV_ROUTE_ADV_MS));
}

static void tbv_route_qp_work(struct work_struct *work)
{
	struct tbv_route_state *rs = container_of(work, struct tbv_route_state,
						  qp_work);

	atomic_set(&rs->qp_rebind_waiting,
		   tbv_ibdev_check_routed_qps(rs->state));
}

void tbv_route_links_changed(struct tbv_state *state)
{
	if (state->route)
		tbv_route_schedule_adv(state->route, 0);
}

void tbv_route_rail_down(struct tbv_state *state, struct tbv_rail *rail)
{
	struct tbv_route_state *rs = state->route;
	bool fib_changed;

	if (!rs)
		return;

	mutex_lock(&state->lock);
	tbv_route_expire_locked(rs);
	fib_changed = tbv_route_fib_update_locked(rs);
	mutex_unlock(&state->lock);
	if (fib_changed) {
		tbv_route_schedule_adv(rs, 0);
		tbv_route_schedule_qp_check(rs);
	}
}

bool tbv_route_find_gid_locked(struct tbv_state *state, const u8 gid[16],
			       u8 host[16], u16 *node_id)
{
	struct tbv_route_state *rs = state->route;
	const struct tbv_fib *fib;
	u32 i;

	lockdep_assert_held(&state->lock);
	if (!rs)
		return false;
	fib = rcu_dereference_protected(rs->fib, lockdep_is_held(&state->lock));
	for (i = 0; fib && i < fib->count; i++) {
		struct tbv_route_entry *e =
			tbv_route_best_locked(rs, fib->e[i].host);
		u32 g;

		if (!e)
			continue;
		for (g = 0; g < e->gid_count; g++) {
			if (memcmp(e->gids[g], gid, 16))
				continue;
			memcpy(host, e->host, 16);
			*node_id = e->node_id;
			return true;
		}
	}
	return false;
}

u16 tbv_route_host_node_locked(struct tbv_state *state, const u8 host[16])
{
	struct tbv_route_state *rs = state->route;
	struct tbv_route_entry *e;

	lockdep_assert_held(&state->lock);
	if (!rs)
		return 0;
	if (!memcmp(host, state->native_host_id, 16))
		return rs->node_id;
	e = tbv_route_best_locked(rs, host);
	return e ? e->node_id : 0;
}

/* A neighbour that can take routed frames now: a direct FIB entry. */
static const struct tbv_fib_entry *
tbv_route_neighbour_locked(struct tbv_route_state *rs, u16 node_id)
{
	const struct tbv_fib *fib;
	const struct tbv_fib_entry *fe;

	fib = rcu_dereference_protected(rs->fib,
					lockdep_is_held(&rs->state->lock));
	fe = tbv_route_fib_find(fib, node_id);
	if (!fe || fe->hops != 1 || memcmp(fe->via, fe->host, 16))
		return NULL;
	return fe;
}

int tbv_route_next_hop_locked(struct tbv_state *state, u16 dst, u8 via[16],
			      u16 *via_node, u32 *bw_mbps)
{
	struct tbv_route_state *rs = state->route;
	const struct tbv_fib *fib;
	const struct tbv_fib_entry *fe;

	lockdep_assert_held(&state->lock);
	if (!rs || !dst)
		return -EHOSTUNREACH;
	fib = rcu_dereference_protected(rs->fib, lockdep_is_held(&state->lock));
	fe = tbv_route_fib_find(fib, dst);
	if (!fe || !fe->via_node)
		return -EHOSTUNREACH;
	memcpy(via, fe->via, 16);
	*via_node = fe->via_node;
	if (bw_mbps)
		*bw_mbps = fe->bw_mbps;
	return 0;
}

int tbv_route_forced_locked(struct tbv_state *state, u16 dst, u8 via[16],
			    u16 *via_node, u32 *bw_mbps)
{
	struct tbv_route_state *rs = state->route;
	const struct tbv_fib_entry *fe;
	u32 i;

	lockdep_assert_held(&state->lock);
	if (!rs || !dst)
		return -ENOENT;
	for (i = 0; i < rs->nforce; i++) {
		if (rs->force[i].dst != dst)
			continue;
		fe = tbv_route_neighbour_locked(rs, rs->force[i].via);
		if (!fe) {
			pr_warn_ratelimited("route: forced relay node 0x%04x for node 0x%04x is not a multi-hop neighbour\n",
					    rs->force[i].via, dst);
			return -ENETUNREACH;
		}
		memcpy(via, fe->host, 16);
		*via_node = fe->node_id;
		if (bw_mbps)
			*bw_mbps = fe->bw_mbps;
		return 0;
	}
	return -ENOENT;
}

/*
 * A route to @node_id in the RIB that carries frames (@direct: the one to
 * a neighbour itself), still within its hold time and with its next hop
 * heard over a normal link within it: the FIB leaves it out while no rail
 * to its next hop is heard, as when the only one resets.
 */
static bool tbv_route_rib_holds_locked(struct tbv_route_state *rs,
				       u16 node_id, bool direct)
{
	struct tbv_route_entry *e;

	list_for_each_entry(e, &rs->rib, node) {
		if (e->node_id != node_id ||
		    (direct && (e->hops != 1 || memcmp(e->via, e->host, 16))))
			continue;
		if (tbv_route_best_transit_locked(rs, e->host) == e &&
		    !tbv_route_node_clash_locked(rs, e))
			return true;
	}
	return false;
}

/*
 * Whether a QP routed to @dst through neighbour @via keeps its route: the
 * FIB has it, or the RIB still holds it. A rail reset leaves the RIB as it
 * is, so routed QPs ride it out (their frames wait or go again by their
 * retry rules); they move to ERR once the hold time ends with no route, or
 * when the last link to the neighbour is removed.
 */
bool tbv_route_qp_reachable_locked(struct tbv_state *state, u16 dst, u16 via)
{
	struct tbv_route_state *rs = state->route;
	const struct tbv_fib *fib;

	lockdep_assert_held(&state->lock);
	if (!rs)
		return false;
	if (!tbv_route_neighbour_locked(rs, via) &&
	    !tbv_route_rib_holds_locked(rs, via, true))
		return false;
	if (dst == rs->node_id || dst == via)
		return true;
	fib = rcu_dereference_protected(rs->fib, lockdep_is_held(&state->lock));
	return tbv_route_fib_find(fib, dst) ||
	       tbv_route_rib_holds_locked(rs, dst, false);
}

/*
 * Exclusive links (route.h). The text forms, for the module parameter and
 * debugfs: "[DOMAIN:]BUS:SLOT.FUNC/ROUTE", the NHI's PCI address as lspci
 * prints it and the XDomain route as the thunderbolt device name does, in
 * hex ("0x" optional before the route); and "host:UUID[/[DOMAIN:]BUS:
 * SLOT.FUNC]", the remote host router's UUID as its unique_id shows it,
 * with or without the dashes. Names in a list are separated by commas or
 * white space.
 */
static bool tbv_route_excl_sep(char c)
{
	return c == ',' || c == ' ' || c == '\t' || c == '\n';
}

/* At most @digits hex digits at *@sp, before @end, worth at most @max. */
static int tbv_route_excl_hex(const char **sp, const char *end, u32 digits,
			      u64 max, u64 *val)
{
	const char *p = *sp;
	u64 v = 0;
	u32 n = 0;

	while (p < end && n <= digits) {
		char c = *p;
		u32 d;

		if (c >= '0' && c <= '9')
			d = c - '0';
		else if (c >= 'a' && c <= 'f')
			d = c - 'a' + 10;
		else if (c >= 'A' && c <= 'F')
			d = c - 'A' + 10;
		else
			break;
		v = v << 4 | d;
		n++;
		p++;
	}
	if (!n || n > digits || v > max)
		return -EINVAL;
	*sp = p;
	*val = v;
	return 0;
}

/* A PCI address, all of @s up to @end, into @id. */
static int tbv_route_excl_parse_pci(const char *s, const char *end,
				    struct tbv_route_excl_id *id)
{
	const char *p = s;
	const char *q;
	u32 colons = 0;
	u64 domain = 0;
	u64 bus;
	u64 slot;
	u64 func;

	for (q = s; q < end; q++)
		colons += *q == ':';
	if (colons < 1 || colons > 2)
		return -EINVAL;
	if (colons == 2 &&
	    (tbv_route_excl_hex(&p, end, 8, U32_MAX, &domain) || *p++ != ':'))
		return -EINVAL;
	if (tbv_route_excl_hex(&p, end, 2, 0xff, &bus) || *p++ != ':' ||
	    tbv_route_excl_hex(&p, end, 2, 0x1f, &slot) || *p++ != '.' ||
	    tbv_route_excl_hex(&p, end, 1, 7, &func) || p != end)
		return -EINVAL;
	id->pci_domain = domain;
	id->bus = bus;
	id->slot = slot;
	id->func = func;
	return 0;
}

/* A UUID, all of @s up to @end: 32 hex digits, or 36 with the 4 dashes. */
static int tbv_route_excl_parse_uuid(const char *s, const char *end,
				     u8 uuid[16])
{
	bool dashes = end - s == 36;
	bool zero = true;
	u32 n = 0;
	u32 i;

	if (!dashes && end - s != 32)
		return -EINVAL;
	for (i = 0; i < 16; i++) {
		const char *p;
		u64 v;

		if (dashes && (n == 8 || n == 13 || n == 18 || n == 23)) {
			if (s[n] != '-')
				return -EINVAL;
			n++;
		}
		p = s + n;
		if (tbv_route_excl_hex(&p, s + n + 2, 2, 0xff, &v) ||
		    p != s + n + 2)
			return -EINVAL;
		uuid[i] = v;
		zero &= !v;
		n += 2;
	}
	return zero ? -EINVAL : 0;
}

static int tbv_route_excl_parse_id(const char *s, size_t len,
				   struct tbv_route_excl_id *id)
{
	const char *end = s + len;
	const char *slash = memchr(s, '/', len);
	const char *p;
	u64 route;

	memset(id, 0, sizeof(*id));
	if (len > 5 && !strncmp(s, "host:", 5)) {
		id->host = true;
		if (tbv_route_excl_parse_uuid(s + 5, slash ?: end, id->uuid))
			return -EINVAL;
		id->any_nhi = !slash;
		return slash ? tbv_route_excl_parse_pci(slash + 1, end, id) : 0;
	}
	if (!slash || tbv_route_excl_parse_pci(s, slash, id))
		return -EINVAL;
	p = slash + 1;
	if (end - p > 2 && p[0] == '0' && (p[1] == 'x' || p[1] == 'X'))
		p += 2;
	if (tbv_route_excl_hex(&p, end, 16, U64_MAX, &route) || p != end ||
	    !route)
		return -EINVAL;
	id->route = route;
	return 0;
}

static int tbv_route_excl_format(const struct tbv_route_excl_id *id,
				 char *buf, size_t size)
{
	const u8 *u = id->uuid;
	char pci[24];

	snprintf(pci, sizeof(pci), "%04x:%02x:%02x.%x", id->pci_domain,
		 id->bus, id->slot, id->func);
	if (!id->host)
		return snprintf(buf, size, "%s/%llx", pci,
				(unsigned long long)id->route);
	return snprintf(buf, size,
			"host:%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x%s%s",
			u[0], u[1], u[2], u[3], u[4], u[5], u[6], u[7], u[8],
			u[9], u[10], u[11], u[12], u[13], u[14], u[15],
			id->any_nhi ? "" : "/", id->any_nhi ? "" : pci);
}

static bool tbv_route_excl_equal(const struct tbv_route_excl_id *a,
				 const struct tbv_route_excl_id *b)
{
	return a->host == b->host && a->any_nhi == b->any_nhi &&
	       a->pci_domain == b->pci_domain && a->bus == b->bus &&
	       a->slot == b->slot && a->func == b->func &&
	       a->route == b->route && !memcmp(a->uuid, b->uuid, 16);
}

/* Whether the name @set covers a rail with the names @link. */
static bool tbv_route_excl_matches(const struct tbv_route_excl_id *set,
				   const struct tbv_route_excl_id *link)
{
	bool nhi = set->pci_domain == link->pci_domain &&
		   set->bus == link->bus && set->slot == link->slot &&
		   set->func == link->func;

	/* A parsed UUID is never all zero, as an unknown one is. */
	if (set->host)
		return !memcmp(set->uuid, link->uuid, 16) &&
		       (set->any_nhi || nhi);
	return nhi && set->route == link->route;
}

/*
 * Adds the links @s names to @ids, which holds *@n; a link named twice
 * counts once. Returns how many @s names, or -EINVAL for a bad one and
 * -ENOSPC past TBV_ROUTE_MAX_EXCLUSIVE, with *@n unchanged.
 */
static int tbv_route_excl_parse_list(const char *s,
				     struct tbv_route_excl_id *ids, u32 *n)
{
	u32 count = *n;
	int named = 0;

	while (*s) {
		struct tbv_route_excl_id id;
		const char *t;
		u32 i;

		if (tbv_route_excl_sep(*s)) {
			s++;
			continue;
		}
		for (t = s; *t && !tbv_route_excl_sep(*t); t++)
			;
		if (tbv_route_excl_parse_id(s, t - s, &id))
			return -EINVAL;
		for (i = 0; i < count; i++)
			if (tbv_route_excl_equal(&ids[i], &id))
				break;
		if (i == count) {
			if (count == TBV_ROUTE_MAX_EXCLUSIVE)
				return -ENOSPC;
			ids[count++] = id;
		}
		named++;
		s = t;
	}
	*n = count;
	return named;
}

static bool tbv_route_excl_word(const char **s, const char *word)
{
	size_t len = strlen(word);

	if (strncmp(*s, word, len) ||
	    ((*s)[len] && !tbv_route_excl_sep((*s)[len])))
		return false;
	*s += len;
	return true;
}

/*
 * Applies a debugfs route_exclusive command to @ids, which holds *@n:
 * "add <links>", "del <links>", "set <links>" (none: clear) or "clear".
 * All or nothing.
 */
static int tbv_route_excl_cmd(const char *cmd, struct tbv_route_excl_id *ids,
			      u32 *n)
{
	struct tbv_route_excl_id work[TBV_ROUTE_MAX_EXCLUSIVE];
	struct tbv_route_excl_id del[TBV_ROUTE_MAX_EXCLUSIVE];
	u32 count = *n;
	u32 ndel = 0;
	u32 i;
	u32 j;
	int ret;

	while (tbv_route_excl_sep(*cmd))
		cmd++;
	memcpy(work, ids, count * sizeof(*ids));
	if (tbv_route_excl_word(&cmd, "clear")) {
		while (tbv_route_excl_sep(*cmd))
			cmd++;
		if (*cmd)
			return -EINVAL;
		count = 0;
	} else if (tbv_route_excl_word(&cmd, "set")) {
		count = 0;
		ret = tbv_route_excl_parse_list(cmd, work, &count);
		if (ret < 0)
			return ret;
	} else if (tbv_route_excl_word(&cmd, "add")) {
		ret = tbv_route_excl_parse_list(cmd, work, &count);
		if (ret <= 0)
			return ret ?: -EINVAL;
	} else if (tbv_route_excl_word(&cmd, "del")) {
		ret = tbv_route_excl_parse_list(cmd, del, &ndel);
		if (ret <= 0)
			return ret ?: -EINVAL;
		for (i = 0; i < ndel; i++) {
			for (j = 0; j < count; j++)
				if (tbv_route_excl_equal(&work[j], &del[i]))
					break;
			if (j == count)
				return -ENOENT;
			work[j] = work[--count];
		}
	} else {
		return -EINVAL;
	}
	memcpy(ids, work, count * sizeof(*ids));
	*n = count;
	return 0;
}

/*
 * @rail's link as route_exclusive names it: local NHI, XDomain route and
 * the remote host router's UUID (zero while unknown); false without a PCI
 * NHI.
 */
static bool tbv_route_rail_excl_id_locked(const struct tbv_rail *rail,
					  struct tbv_route_excl_id *id)
{
	const struct tb_xdomain *xd = rail->peer ? rail->peer->xd : NULL;
	struct pci_dev *pdev;

	memset(id, 0, sizeof(*id));
	if (!xd || !xd->tb || !xd->tb->nhi || !xd->tb->nhi->dev ||
	    !dev_is_pci(xd->tb->nhi->dev))
		return false;
	pdev = to_pci_dev(xd->tb->nhi->dev);
	id->pci_domain = pci_domain_nr(pdev->bus);
	id->bus = pdev->bus->number;
	id->slot = PCI_SLOT(pdev->devfn);
	id->func = PCI_FUNC(pdev->devfn);
	id->route = rail->key.route;
	if (xd->remote_uuid)
		memcpy(id->uuid, xd->remote_uuid, sizeof(id->uuid));
	return true;
}

static bool tbv_route_rail_excl_set_locked(struct tbv_route_state *rs,
					   const struct tbv_rail *rail)
{
	struct tbv_route_excl_id id;
	u32 i;

	if (!tbv_route_rail_excl_id_locked(rail, &id))
		return false;
	for (i = 0; i < rs->nexcl; i++)
		if (tbv_route_excl_matches(&rs->excl[i], &id))
			return true;
	return false;
}

void tbv_route_rail_added_locked(struct tbv_state *state,
				 struct tbv_rail *rail)
{
	lockdep_assert_held(&state->lock);
	if (state->route)
		WRITE_ONCE(rail->path.route_exclusive,
			   tbv_route_rail_excl_set_locked(state->route, rail));
}

/*
 * The exclusive links changed: marks every rail and applies it at once.
 * Routes through a neighbour now reached only over exclusive links go and
 * the FIB is rebuilt without the exclusive rails; the caller then has the
 * neighbours told (the own advertisement only on exclusive rails, the
 * hosts behind them unreachable on the others) and moves routed QPs whose
 * next hop is gone to ERR. A link no longer exclusive carries the full set
 * again from that advertisement on, and the routes over it come back as
 * the neighbours answer.
 */
static void tbv_route_excl_apply_locked(struct tbv_route_state *rs)
{
	struct tbv_state *state = rs->state;
	struct tbv_peer *peer;
	struct tbv_rail *rail;

	lockdep_assert_held(&state->lock);
	list_for_each_entry(peer, &state->peers, node)
		list_for_each_entry(rail, &peer->rails, node)
			tbv_route_rail_added_locked(state, rail);
	tbv_route_expire_locked(rs);
	tbv_route_fib_update_locked(rs);
	/* Names that match no link: warned about at the next round. */
	rs->excl_warn_at = jiffies;
}

/* The rails, not being removed, whose link the name @set covers now. */
static u32 tbv_route_excl_rails_locked(struct tbv_route_state *rs,
				       const struct tbv_route_excl_id *set)
{
	struct tbv_route_excl_id id;
	struct tbv_peer *peer;
	struct tbv_rail *rail;
	u32 n = 0;

	list_for_each_entry(peer, &rs->state->peers, node)
		list_for_each_entry(rail, &peer->rails, node)
			if (!rail->removing &&
			    tbv_route_rail_excl_id_locked(rail, &id) &&
			    tbv_route_excl_matches(set, &id))
				n++;
	return n;
}

/*
 * Warns about each route_exclusive name that matches no link now: a typo
 * that parses, or a cable moved to another port, leaves the link it was
 * meant for open to transit. From adv_work; after a warning, the next
 * check is TBV_ROUTE_EXCL_WARN_MS later.
 */
static void tbv_route_excl_check_locked(struct tbv_route_state *rs)
{
	char name[TBV_ROUTE_EXCL_NAME];
	bool warned = false;
	u32 i;

	lockdep_assert_held(&rs->state->lock);
	if (time_before(jiffies, rs->excl_warn_at))
		return;
	for (i = 0; i < rs->nexcl; i++) {
		if (tbv_route_excl_rails_locked(rs, &rs->excl[i]))
			continue;
		tbv_route_excl_format(&rs->excl[i], name, sizeof(name));
		pr_warn("route: route_exclusive %s matches no link; the link it is meant for carries transit\n",
			name);
		atomic64_inc(&rs->excl_unmatched_warnings);
		warned = true;
	}
	if (warned)
		rs->excl_warn_at = jiffies +
				   msecs_to_jiffies(TBV_ROUTE_EXCL_WARN_MS);
}

static void tbv_route_show_peer_path(struct seq_file *s,
				     const struct tbv_path *path)
{
	const struct tbv_rail *rail = path->rail;

	seq_printf(s, " peer%u/rail%u", rail->peer->peer_id, rail->rail_id);
}

static int tbv_route_debugfs_show(struct seq_file *s, void *unused)
{
	struct tbv_state *state = s->private;
	struct tbv_route_state *rs = state->route;
	struct tbv_route_entry *e;
	const struct tbv_fib *fib;
	struct tbv_peer *peer;
	u32 i;

	if (!rs)
		return 0;
	mutex_lock(&state->lock);
	seq_printf(s, "node 0x%04x host %16phN\n", rs->node_id,
		   state->native_host_id);
	seq_puts(s, "links:\n");
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		seq_printf(s, "  peer%u host %16phN%s rails", peer->peer_id,
			   peer->remote_host_known ? peer->remote_host_id :
			   tbv_route_zero_host,
			   tbv_route_peer_is_self_locked(peer) ? " (self)" : "");
		list_for_each_entry(rail, &peer->rails, node)
			seq_printf(s, " %u:%s%s%s%s", rail->rail_id,
				   tbv_rail_data_ready(rail) ? "up" : "down",
				   READ_ONCE(rail->path.multihop) ?
				   "/multihop" : "",
				   READ_ONCE(rail->path.route_exclusive) ?
				   "/exclusive" : "",
				   READ_ONCE(rail->path.route_exclusive_remote) ?
				   "/exclusive-remote" : "");
		if (peer->remote_host_known) {
			/* Of the neighbour host, over any of its links. */
			unsigned long t = tbv_route_transit_heard_at_locked(
				state, peer->remote_host_id);

			if (t)
				seq_printf(s, " transit_heard %u ms ago",
					   jiffies_to_msecs(jiffies - t));
			else
				seq_puts(s, " transit_heard never");
		}
		seq_putc(s, '\n');
	}
	for (i = 0; i < rs->nforce; i++)
		seq_printf(s, "force node 0x%04x via 0x%04x\n",
			   rs->force[i].dst, rs->force[i].via);
	seq_puts(s, "rib:\n");
	list_for_each_entry(e, &rs->rib, node)
		seq_printf(s, "  host %16phN node 0x%04x via %16phN hops %u bw %u Mb/s gids %u%s expires %d ms%s\n",
			   e->host, e->node_id, e->via, e->hops, e->bw_mbps,
			   e->gid_count,
			   e->flags & TBV_NATIVE_ROUTE_F_TRUNCATED ? "+" : "",
			   time_after(e->expires, jiffies) ?
			   (int)jiffies_to_msecs(e->expires - jiffies) : 0,
			   tbv_route_best_transit_locked(rs, e->host) == e ?
			   " best" : tbv_route_is_best_locked(rs, e) ?
			   " identity" : "");
	seq_puts(s, "fib:\n");
	fib = rcu_dereference_protected(rs->fib, lockdep_is_held(&state->lock));
	for (i = 0; fib && i < fib->count; i++) {
		const struct tbv_fib_entry *fe = &fib->e[i];
		u32 j;

		seq_printf(s, "  node 0x%04x host %16phN hops %u bw %u Mb/s via node 0x%04x paths",
			   fe->node_id, fe->host, fe->hops, fe->bw_mbps,
			   fe->via_node);
		for (j = 0; j < fe->npaths; j++)
			tbv_route_show_peer_path(s, fe->paths[j]);
		seq_putc(s, '\n');
	}
	for (i = 0; i < TBV_ROUTE_MAX_WITHDRAWN; i++)
		if (rs->withdrawn[i].node_id &&
		    time_before(jiffies, rs->withdrawn[i].until))
			seq_printf(s, "withdrawn node 0x%04x host %16phN\n",
				   rs->withdrawn[i].node_id,
				   rs->withdrawn[i].host);
	mutex_unlock(&state->lock);

#define TBV_ROUTE_SHOW(name) \
	seq_printf(s, #name ": %lld\n", atomic64_read(&rs->name))
	seq_printf(s, "relay_inflight: %d\n",
		   atomic_read(&rs->relay_inflight));
	TBV_ROUTE_SHOW(adv_tx);
	TBV_ROUTE_SHOW(adv_tx_error);
	TBV_ROUTE_SHOW(adv_rx);
	TBV_ROUTE_SHOW(adv_rx_bad);
	TBV_ROUTE_SHOW(adv_rx_dropped);
	TBV_ROUTE_SHOW(adv_rx_exclusive_filtered);
	TBV_ROUTE_SHOW(excl_unmatched_warnings);
	TBV_ROUTE_SHOW(fib_changes);
	TBV_ROUTE_SHOW(node_collisions);
	TBV_ROUTE_SHOW(relay_rx);
	TBV_ROUTE_SHOW(relay_fwd_data);
	TBV_ROUTE_SHOW(relay_fwd_control);
	TBV_ROUTE_SHOW(relay_congested_marked);
	TBV_ROUTE_SHOW(relay_drop_ttl);
	TBV_ROUTE_SHOW(relay_drop_noroute);
	TBV_ROUTE_SHOW(relay_drop_nopath);
	TBV_ROUTE_SHOW(relay_drop_full);
	TBV_ROUTE_SHOW(relay_drop_test);
	TBV_ROUTE_SHOW(relay_drop_error);
	TBV_ROUTE_SHOW(relay_drop_exclusive);
	TBV_ROUTE_SHOW(relay_tx_done);
	TBV_ROUTE_SHOW(relay_tx_canceled);
	TBV_ROUTE_SHOW(relay_stall_cancel);
	TBV_ROUTE_SHOW(endpoint_rx);
	TBV_ROUTE_SHOW(endpoint_rx_bad_src);
	TBV_ROUTE_SHOW(endpoint_drop_exclusive);
	TBV_ROUTE_SHOW(qp_route_lost);
#undef TBV_ROUTE_SHOW
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(tbv_route_debugfs);

#ifdef TBV_DEV_PARAMS
/*
 * Test only. "<node> <via>": QPs to <node> ("self" for this host) go
 * through neighbour <via>, even when <node> has a direct link. "del
 * <node>" and "clear" remove rules. Applies to QPs reaching RTR later.
 */
static ssize_t tbv_route_force_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct tbv_state *state = file->private_data;
	struct tbv_route_state *rs = state->route;
	char buf[64];
	char a[16];
	char b[16];
	u16 dst;
	u16 via;
	u32 i;
	int ret = count;

	if (!rs || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = 0;

	mutex_lock(&state->lock);
	if (sscanf(buf, "%15s %15s", a, b) == 1 && !strcmp(a, "clear")) {
		rs->nforce = 0;
		goto out;
	}
	if (sscanf(buf, "%15s %15s", a, b) != 2) {
		ret = -EINVAL;
		goto out;
	}
	if (!strcmp(a, "del")) {
		if (kstrtou16(b, 0, &dst)) {
			ret = -EINVAL;
			goto out;
		}
		for (i = 0; i < rs->nforce; i++)
			if (rs->force[i].dst == dst)
				rs->force[i--] = rs->force[--rs->nforce];
		goto out;
	}
	if (!strcmp(a, "self"))
		dst = rs->node_id;
	else if (kstrtou16(a, 0, &dst) || !dst) {
		ret = -EINVAL;
		goto out;
	}
	if (kstrtou16(b, 0, &via) || !via || via == rs->node_id) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i < rs->nforce; i++)
		if (rs->force[i].dst == dst)
			break;
	if (i == TBV_ROUTE_MAX_FORCE) {
		ret = -ENOSPC;
		goto out;
	}
	rs->force[i].dst = dst;
	rs->force[i].via = via;
	if (i == rs->nforce)
		rs->nforce++;
out:
	mutex_unlock(&state->lock);
	return ret;
}

static const struct file_operations tbv_route_force_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = tbv_route_force_write,
	.llseek = noop_llseek,
};
#endif

/*
 * route_exclusive: the names set here, each with the rails it matches now
 * (none: the link it is meant for carries transit), then each rail with
 * its link's names and state (local: set here; remote: the neighbour set
 * it) and the relayed frames refused on it.
 */
static int tbv_route_excl_show(struct seq_file *s, void *unused)
{
	struct tbv_state *state = s->private;
	struct tbv_route_state *rs = state->route;
	struct tbv_peer *peer;
	char name[TBV_ROUTE_EXCL_NAME];
	char host[TBV_ROUTE_EXCL_NAME];
	u32 i;

	if (!rs)
		return 0;
	mutex_lock(&state->lock);
	seq_puts(s, rs->nexcl ? "set:\n" : "set: none\n");
	for (i = 0; i < rs->nexcl; i++) {
		u32 n = tbv_route_excl_rails_locked(rs, &rs->excl[i]);

		tbv_route_excl_format(&rs->excl[i], name, sizeof(name));
		seq_printf(s, "  %s rails %u%s\n", name, n,
			   n ? "" : " (matches no link)");
	}
	seq_puts(s, "rails:\n");
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		list_for_each_entry(rail, &peer->rails, node) {
			struct tbv_route_excl_id id;
			bool local = READ_ONCE(rail->path.route_exclusive);
			bool remote =
				READ_ONCE(rail->path.route_exclusive_remote);

			strscpy(name, "-", sizeof(name));
			strscpy(host, "host:-", sizeof(host));
			if (tbv_route_rail_excl_id_locked(rail, &id)) {
				tbv_route_excl_format(&id, name, sizeof(name));
				id.host = true;
				id.any_nhi = true;
				if (memchr_inv(id.uuid, 0, sizeof(id.uuid)))
					tbv_route_excl_format(&id, host,
							      sizeof(host));
			}
			seq_printf(s, "  %s %s peer%u rail%u host %16phN %s local %u remote %u relay_refused %lld\n",
				   name, host, peer->peer_id, rail->rail_id,
				   peer->remote_host_known ?
				   peer->remote_host_id : tbv_route_zero_host,
				   local || remote ? "exclusive" : "normal",
				   local, remote,
				   atomic64_read(&rail->path.relay_exclusive_refused));
		}
	}
	mutex_unlock(&state->lock);
	seq_printf(s, "adv_rx_exclusive_filtered: %lld\n",
		   atomic64_read(&rs->adv_rx_exclusive_filtered));
	seq_printf(s, "relay_drop_exclusive: %lld\n",
		   atomic64_read(&rs->relay_drop_exclusive));
	seq_printf(s, "endpoint_drop_exclusive: %lld\n",
		   atomic64_read(&rs->endpoint_drop_exclusive));
	seq_printf(s, "excl_unmatched_warnings: %lld\n",
		   atomic64_read(&rs->excl_unmatched_warnings));
	return 0;
}

static int tbv_route_excl_open(struct inode *inode, struct file *file)
{
	return single_open(file, tbv_route_excl_show, inode->i_private);
}

/* One command per write; see tbv_route_excl_cmd(). Applies at once. */
static ssize_t tbv_route_excl_write(struct file *file, const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct tbv_state *state = m->private;
	struct tbv_route_state *rs = state->route;
	char *buf;
	int ret;

	if (!rs || READ_ONCE(rs->stopping))
		return -ENODEV;
	if (!count || count >= 1024)
		return -EINVAL;
	buf = memdup_user_nul(ubuf, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	mutex_lock(&state->lock);
	ret = tbv_route_excl_cmd(buf, rs->excl, &rs->nexcl);
	if (!ret)
		tbv_route_excl_apply_locked(rs);
	mutex_unlock(&state->lock);
	if (!ret) {
		pr_info("route: route_exclusive %s%s", buf,
			buf[count - 1] == '\n' ? "" : "\n");
		tbv_route_schedule_adv(rs, 0);
		tbv_route_schedule_qp_check(rs);
	}
	kfree(buf);
	return ret ?: count;
}

static const struct file_operations tbv_route_excl_fops = {
	.owner = THIS_MODULE,
	.open = tbv_route_excl_open,
	.read = seq_read,
	.write = tbv_route_excl_write,
	.llseek = seq_lseek,
	.release = single_release,
};

void tbv_route_debugfs_init(struct tbv_state *state)
{
	struct tbv_route_state *rs = state->route;

	if (!rs || !state->debugfs_dir)
		return;
	rs->debugfs_routes = debugfs_create_file("routes", 0444,
						 state->debugfs_dir, state,
						 &tbv_route_debugfs_fops);
	rs->debugfs_exclusive = debugfs_create_file("route_exclusive", 0644,
						    state->debugfs_dir, state,
						    &tbv_route_excl_fops);
#ifdef TBV_DEV_PARAMS
	rs->debugfs_force = debugfs_create_file("route_force", 0200,
						state->debugfs_dir, state,
						&tbv_route_force_fops);
#endif
}

int tbv_route_init(struct tbv_state *state)
{
	struct tbv_route_state *rs;
	u16 node;
	int ret;

	rs = kzalloc(sizeof(*rs), GFP_KERNEL);
	if (!rs)
		return -ENOMEM;
	/* A list that does not parse fails the load: no link is left open. */
	ret = tbv_route_excl_parse_list(route_exclusive ?: "", rs->excl,
					&rs->nexcl);
	if (ret < 0) {
		pr_err("route: route_exclusive=\"%s\" is not a list of <NHI PCI address>/<XDomain route> or host:<UUID>[/<NHI PCI address>] (%d)\n",
		       route_exclusive, ret);
		kfree(rs);
		return ret;
	}
	rs->state = state;
	INIT_LIST_HEAD(&rs->rib);
	INIT_LIST_HEAD(&rs->rx_queue);
	spin_lock_init(&rs->rx_lock);
	INIT_DELAYED_WORK(&rs->adv_work, tbv_route_adv_work);
	INIT_WORK(&rs->rx_work, tbv_route_rx_work);
	INIT_WORK(&rs->qp_work, tbv_route_qp_work);
	INIT_DELAYED_WORK(&rs->watchdog_work, tbv_relay_watchdog_work);

	node = route_node_id;
	if (!node || node == U16_MAX) {
		node = jhash(state->native_host_id, 16, 0x7476) & 0xffff;
		if (!node || node == U16_MAX)
			node = 1;
	}
	rs->node_id = node;
	/* Links come up after load: names matching none are warned later. */
	rs->excl_warn_at = jiffies + msecs_to_jiffies(TBV_ROUTE_EXCL_GRACE_MS);
	state->route = rs;
	pr_info("route: node 0x%04x, %u exclusive link(s)\n", node, rs->nexcl);
	tbv_route_schedule_adv(rs, msecs_to_jiffies(TBV_ROUTE_ADV_MS));
	return 0;
}

void tbv_route_stop(struct tbv_state *state)
{
	struct tbv_route_state *rs = state->route;

	if (!rs)
		return;
	WRITE_ONCE(rs->stopping, true);
	cancel_delayed_work_sync(&rs->adv_work);
	cancel_work_sync(&rs->rx_work);
	cancel_work_sync(&rs->qp_work);
	cancel_delayed_work_sync(&rs->watchdog_work);
}

void tbv_route_exit(struct tbv_state *state)
{
	struct tbv_route_state *rs = state->route;
	struct tbv_route_entry *e;
	struct tbv_route_entry *tmp;
	struct tbv_fib *fib;

	if (!rs)
		return;
	tbv_route_stop(state);
	while (!list_empty(&rs->rx_queue)) {
		struct tbv_route_rx_item *it =
			list_first_entry(&rs->rx_queue,
					 struct tbv_route_rx_item, node);

		list_del(&it->node);
		kfree(it);
	}
	mutex_lock(&state->lock);
	list_for_each_entry_safe(e, tmp, &rs->rib, node)
		tbv_route_entry_del(e);
	fib = rcu_dereference_protected(rs->fib, lockdep_is_held(&state->lock));
	RCU_INIT_POINTER(rs->fib, NULL);
	mutex_unlock(&state->lock);
	if (fib)
		call_rcu(&fib->rcu, tbv_route_fib_free_rcu);
	rcu_barrier();
	if (atomic_read(&rs->relay_inflight))
		pr_warn("route: unloading with %d relayed frames in flight\n",
			atomic_read(&rs->relay_inflight));
	state->route = NULL;
	kfree(rs);
}
