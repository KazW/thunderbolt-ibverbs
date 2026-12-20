// SPDX-License-Identifier: GPL-2.0

#define pr_fmt(fmt) "thunderbolt_ibverbs: " fmt

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/inetdevice.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/thunderbolt.h>
#include <linux/workqueue.h>
#include <net/addrconf.h>
#include <net/if_inet6.h>
#include <net/ipv6.h>

#include "../proto/native_wire.h"
#include "../proto/tx_liveness.h"
#include "tbv.h"
#include "verbs_control.h"

#define TBV_NATIVE_HELLO_RETRIES 5
#define TBV_NATIVE_TUNNEL_RETRIES 20
#define TBV_NATIVE_READY_RETRIES 10
#define TBV_NATIVE_HELLO_TIMEOUT_MS 1000
#define TBV_NATIVE_HELLO_RETRY_DELAY_MS 200
#define TBV_NATIVE_HELLO_INITIAL_DELAY_MS 100
/* Short: a peer whose build lacks HOST_INFO never answers. */
#define TBV_NATIVE_HOST_INFO_TIMEOUT_MS 300
#define TBV_NATIVE_HOST_INFO_TRIES 2
/* How long an UNSUPPORTED peer waits before it is asked again. */
#define TBV_NATIVE_HOST_INFO_BACKOFF_MS 10000u
#define TBV_NATIVE_HOST_INFO_BACKOFF_MAX_MS 600000u

static void tbv_native_control_work(struct work_struct *work);
static void tbv_native_control_reset_work(struct work_struct *work);
static void tbv_native_control_stale_work(struct work_struct *work);

static bool credit_sync = true;
module_param(credit_sync, bool, 0444);
MODULE_PARM_DESC(credit_sync,
		 "Advertise and use cumulative path credit returns (CREDIT_SYNC) with peers that support them; 0 keeps delta credit frames (default: 1)");

static u32 tbv_native_control_caps(const struct tbv_state *state,
				   const struct tbv_peer *peer,
				   const struct tbv_rail *rail)
{
	u32 caps = 0;

	caps |= TBV_NATIVE_WIRE_CAP_UC | TBV_NATIVE_WIRE_CAP_RC;
	if (peer->nr_rails > 1)
		caps |= TBV_NATIVE_WIRE_CAP_MULTI_RAIL;
	if (tbv_dmabuf_verbs_enabled())
		caps |= TBV_NATIVE_WIRE_CAP_DMABUF_VERBS;
	if (credit_sync)
		caps |= TBV_NATIVE_WIRE_CAP_CREDIT_SYNC;
	caps |= TBV_NATIVE_WIRE_CAP_MULTIHOP;
	caps |= TBV_NATIVE_WIRE_CAP_RAIL_DOWN;
	if (tbv_rail_native_e2e_advertise(rail))
		caps |= TBV_NATIVE_WIRE_CAP_E2E_AUTO;
	return caps;
}

/*
 * A rail incarnation's tag, nonzero. The remote tells a restarted rail by
 * a tag other than the one it negotiated with, so the rails of one module
 * load take theirs from a sequence and never repeat one (until 65535 more
 * rails have come and gone); a random start makes a reloaded module
 * unlikely to repeat its predecessor's.
 */
static u16 tbv_native_control_new_tag(void)
{
	static atomic_t seq = ATOMIC_INIT(0);
	static u16 base;
	u16 tag;

	get_random_once(&base, sizeof(base));
	do {
		tag = base + (u16)atomic_inc_return(&seq);
	} while (!tag);
	return tag;
}

static u32 tbv_native_control_path_flags(const struct tbv_path *path)
{
	u32 flags = 0;

	if (path->cfg.tx_flags & RING_FLAG_FRAME)
		flags |= TBV_NATIVE_WIRE_PATH_FRAME;
	if (path->cfg.e2e)
		flags |= TBV_NATIVE_WIRE_PATH_E2E;

	return flags;
}

static void tbv_native_control_fill_hello(const struct tbv_state *state,
					  const struct tbv_peer *peer,
					  const struct tbv_rail *rail,
					  struct tbv_native_wire_hello *hello)
{
	memset(hello, 0, sizeof(*hello));
	hello->capabilities = tbv_native_control_caps(state, peer, rail);
	hello->rail_id = rail->rail_id;
	hello->route = rail->key.route;
	hello->tx_hop = rail->path.local_tx_hop >= 0 ?
			(u32)rail->path.local_tx_hop : U32_MAX;
	hello->rx_hop = rail->path.local_rx_hop >= 0 ?
			(u32)rail->path.local_rx_hop : U32_MAX;
	hello->transmit_path = rail->path.local_transmit_path >= 0 ?
			rail->path.local_transmit_path : U32_MAX;
	hello->tx_ring_size = rail->path.cfg.tx_ring_size;
	hello->rx_ring_size = rail->path.cfg.rx_ring_size;
	hello->path_flags = tbv_native_control_path_flags(&rail->path);
	if (peer->xd->local_uuid)
		memcpy(hello->src_domain, peer->xd->local_uuid,
		       sizeof(hello->src_domain));
	memcpy(hello->host_id, state->native_host_id, sizeof(hello->host_id));
}

/*
 * The link a message came over, from the sender's domain UUID and XDomain
 * route: two cables to the same host share remote_uuid when both reach the same
 * remote router, while their XDomain routes still differ. Only compared
 * against peer->xd, never dereferenced by callers.
 */
static struct tb_xdomain *
tbv_native_control_find_source(struct tbv_state *state,
			       const struct tbv_native_wire_hello *remote,
			       u64 route)
{
	struct tb_xdomain *found = NULL;
	struct tbv_peer *peer;

	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		if (!peer->xd || !peer->xd->remote_uuid)
			continue;
		if (peer->xd->route != route ||
		    memcmp(peer->xd->remote_uuid, remote->src_domain,
			   sizeof(remote->src_domain)))
			continue;
		found = peer->xd;
		break;
	}
	mutex_unlock(&state->lock);
	return found;
}

static bool tbv_native_control_peer_matches_source(
	const struct tbv_peer *peer, const struct tb_xdomain *source_xd)
{
	return !source_xd || peer->xd == source_xd;
}

static bool tbv_native_control_can_kick_rail(const struct tbv_state *state,
					     const struct tbv_rail *rail)
{
	return rail->native_work_state == state &&
	       !READ_ONCE(rail->native_work_stop) &&
	       rail->path.state != TBV_PATH_STOPPED;
}

static int tbv_native_control_kick_matching_rail(
	struct tbv_state *state, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info, u32 rail_id)
{
	struct tbv_peer *peer;
	int ret = -ENOENT;

	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		if (!tbv_native_control_peer_matches_source(peer, source_xd))
			continue;

		list_for_each_entry(rail, &peer->rails, node) {
			if (rail->key.route != info->route ||
			    rail->rail_id != rail_id)
				continue;

			if (tbv_native_control_can_kick_rail(state, rail))
				schedule_delayed_work(&rail->native_work, 0);
			ret = 0;
			goto out;
		}
	}

out:
	mutex_unlock(&state->lock);
	return ret;
}

static u8 tbv_native_control_sequence(const struct tbv_rail *rail)
{
	if (rail->path.local_transmit_path >= 0)
		return rail->path.local_transmit_path & 0x3;

	return rail->rail_id & 0x3;
}

void tbv_native_control_init_rail(struct tbv_rail *rail,
				  struct tbv_peer *peer)
{
	rail->peer = peer;
	INIT_DELAYED_WORK(&rail->native_work, tbv_native_control_work);
	INIT_WORK(&rail->reset_work, tbv_native_control_reset_work);
	INIT_WORK(&rail->stale_work, tbv_native_control_stale_work);
	rail->local_tag = tbv_native_control_new_tag();
	rail->first_tag = rail->local_tag;
}

void tbv_native_control_queue_rail(struct tbv_state *state,
				   struct tbv_rail *rail)
{
	rail->native_work_state = state;
	WRITE_ONCE(rail->native_work_stop, false);
	rail->native_attempts = 0;
	rail->native_tunnel_attempts = 0;
	rail->native_ready_attempts = 0;
	rail->native_last_error = 0;
	rail->native_ready_sent = false;
	rail->native_remote_ready = false;
	schedule_delayed_work(&rail->native_work,
			      msecs_to_jiffies(TBV_NATIVE_HELLO_INITIAL_DELAY_MS));
}

void tbv_native_control_cancel_rail(struct tbv_rail *rail)
{
	struct tbv_state *state = rail->native_work_state;

	if (state) {
		mutex_lock(&state->lock);
		WRITE_ONCE(rail->native_work_stop, true);
		mutex_unlock(&state->lock);
	} else {
		WRITE_ONCE(rail->native_work_stop, true);
	}
	/*
	 * A reset that has not run yet holds a rail reference. One that runs
	 * sees native_work_stop and does not start native work again.
	 */
	if (cancel_work_sync(&rail->stale_work))
		tbv_rail_put(rail);
	if (cancel_work_sync(&rail->reset_work))
		tbv_rail_put(rail);
	cancel_delayed_work_sync(&rail->native_work);
	rail->native_work_state = NULL;
}

/*
 * A rail being removed answers nothing: a HELLO or READY it took would
 * leave the remote negotiated with a rail that is about to go away.
 */
static int tbv_native_control_snapshot(struct tbv_state *state,
				       const struct tb_xdomain *source_xd,
				       const struct tbv_native_wire_info *info,
				       u32 rail_id,
				       bool require_matching_rail,
				       bool require_tunnel_enabled,
				       struct tbv_native_wire_hello *hello,
				       struct tb_xdomain **xd,
				       u16 *tag)
{
	struct tbv_peer *peer;
	int ret = -ENOENT;

	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		if (!tbv_native_control_peer_matches_source(peer, source_xd))
			continue;

		list_for_each_entry(rail, &peer->rails, node) {
			if (rail->key.route != info->route)
				continue;
			if (require_matching_rail && rail->rail_id != rail_id)
				continue;
			if (rail->removing)
				continue;
			if (require_tunnel_enabled &&
			    (rail->path.state != TBV_PATH_TUNNEL_ENABLED ||
			     rail->resetting))
				continue;

			tbv_native_control_fill_hello(state, peer, rail,
						      hello);
			if (tag)
				*tag = rail->local_tag;
			*xd = tb_xdomain_get(peer->xd);
			ret = 0;
			goto out;
		}
	}

out:
	mutex_unlock(&state->lock);
	return ret;
}

/*
 * @rail took the tag of a HELLO or HELLO_ACK from @host_id (remote_tag).
 * From this host, over a loop cable, the remote rail is one of ours: the
 * one whose local_tag that is. Each end notes the other's first_tag
 * (loop_twin_tag), which, unlike the tags, stays when a stale reset gives
 * either end a new one: once the cable is dead, neither new tag crosses
 * it, and tbv_loop_cable_other_end_locked() still finds the other end.
 * Tags come from one sequence per module load, so none matches a rail
 * of another cable.
 */
static void tbv_native_control_note_loop_twin_locked(struct tbv_state *state,
						     struct tbv_rail *rail,
						     const u8 host_id[16])
{
	struct tbv_peer *peer;
	struct tbv_rail *r;

	lockdep_assert_held(&state->lock);

	if (!rail->remote_tag ||
	    memcmp(host_id, state->native_host_id, sizeof(state->native_host_id)))
		return;
	list_for_each_entry(peer, &state->peers, node)
		list_for_each_entry(r, &peer->rails, node)
			if (r != rail && r->local_tag == rail->remote_tag) {
				rail->loop_twin_tag = r->first_tag;
				r->loop_twin_tag = rail->first_tag;
				return;
			}
}

static int tbv_native_control_apply_remote(struct tbv_state *state,
					   const struct tb_xdomain *source_xd,
					   const struct tbv_native_wire_info *info,
					   const struct tbv_native_wire_hello *remote,
					   bool require_matching_rail,
					   bool from_ack)
{
	u16 remote_tag = remote->capabilities & TBV_NATIVE_WIRE_CAP_RAIL_DOWN ?
			 info->flags : 0;
	struct tbv_peer *peer;
	bool reset_credits;
	bool restarted = false;
	u8 old_host[16] = {};
	int ret = -ENOENT;

	if (!!(remote->capabilities & TBV_NATIVE_WIRE_CAP_DMABUF_VERBS) !=
	    tbv_dmabuf_verbs_enabled())
		return -EPROTONOSUPPORT;

	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		if (!tbv_native_control_peer_matches_source(peer, source_xd))
			continue;
		/* A descriptor session cannot accept a restarted remote kernel on
		 * existing raw rings. Recreate both connections after a restart. */
		if (tbv_dmabuf_verbs_enabled() && peer->remote_host_known &&
		    memcmp(peer->remote_host_id, remote->host_id, 16)) {
			ret = -ESTALE;
			goto out;
		}

		list_for_each_entry(rail, &peer->rails, node) {
			if (rail->key.route != info->route)
				continue;
			if (require_matching_rail &&
			    rail->rail_id != remote->rail_id)
				continue;
			/* reset_work applies what arrives meanwhile. */
			if (rail->resetting) {
				ret = -EAGAIN;
				goto out;
			}

			if (tbv_rail_native_e2e_remote_target(rail,
							      remote->capabilities,
							      remote->path_flags) !=
			    tbv_rail_native_e2e_target(rail,
						       remote->capabilities))
				pr_warn_ratelimited("native rail %u: E2E mismatch (local %u, remote %u); data path will lose frames\n",
						    rail->rail_id,
						    tbv_rail_native_e2e_target(
							    rail,
							    remote->capabilities),
						    tbv_rail_native_e2e_remote_target(
							    rail,
							    remote->capabilities,
							    remote->path_flags));
			/*
			 * A rail sends HELLO only until it is negotiated, so a
			 * HELLO comes from a new remote rail whose credit counts
			 * start at zero: ours start there too. A HELLO_ACK
			 * answers our own HELLO, which we send only before the
			 * tunnel is up; one that arrives on a live tunnel is a
			 * late duplicate, and zeroing the credit totals while
			 * frames counted under them are in flight would lose
			 * those credits for good.
			 */
			reset_credits = !(from_ack && rail->native_negotiated &&
					  rail->path.state ==
					  TBV_PATH_TUNNEL_ENABLED);
			if (!reset_credits)
				pr_info_ratelimited("native rail 0x%x: late HELLO_ACK on a live path, credit state kept\n",
						    rail->rail_id);
			rail->native_negotiated = true;
			rail->remote_tag = remote_tag;
			tbv_native_control_note_loop_twin_locked(
				state, rail, remote->host_id);
			rail->remote_caps = remote->capabilities;
			rail->remote_rail_id = remote->rail_id;
			rail->remote_transmit_path = remote->transmit_path;
			rail->remote_tx_hop = remote->tx_hop;
			rail->remote_rx_hop = remote->rx_hop;
			if (peer->remote_host_known &&
			    memcmp(peer->remote_host_id, remote->host_id,
				   sizeof(peer->remote_host_id))) {
				/* The remote host restarted: its GIDs are unknown. */
				kfree(peer->remote_gids);
				peer->remote_gids = NULL;
				peer->remote_gid_count = 0;
				peer->host_info = TBV_HOST_INFO_UNKNOWN;
				peer->host_info_failures = 0;
				peer->host_info_queried = false;
				peer->host_info_truncated = false;
				peer->host_info_backoff_ms = 0;
				memcpy(old_host, peer->remote_host_id,
				       sizeof(old_host));
				restarted = true;
			}
			memcpy(peer->remote_host_id, remote->host_id,
			       sizeof(peer->remote_host_id));
			peer->remote_host_known = true;
			/*
			 * Its old ID's MAD senders, once no link leads to
			 * that ID.
			 */
			if (restarted)
				tbv_ibdev_forget_host_locked(state, old_host);
			if (reset_credits)
				tbv_path_set_remote_rx_capacity(
					&rail->path, remote->rx_ring_size,
					credit_sync &&
					(remote->capabilities &
					 TBV_NATIVE_WIRE_CAP_CREDIT_SYNC));
			WRITE_ONCE(rail->path.multihop,
				   !!(remote->capabilities &
				      TBV_NATIVE_WIRE_CAP_MULTIHOP));
			ret = 0;
			goto out;
		}
	}

out:
	mutex_unlock(&state->lock);
	return ret;
}

static int tbv_native_control_apply_ack(struct tbv_state *state,
					const struct tb_xdomain *source_xd,
					const struct tbv_native_wire_info *info,
					const struct tbv_native_wire_hello *remote)
{
	return tbv_native_control_apply_remote(state, source_xd, info, remote,
					       true, true);
}

static int tbv_native_control_mark_remote_ready(struct tbv_state *state,
						const struct tb_xdomain *source_xd,
						const struct tbv_native_wire_info *info,
						const struct tbv_native_wire_hello *remote)
{
	struct tbv_rail *publish = NULL;
	struct tbv_peer *peer;
	int ret = -ENOENT;

	if (!!(remote->capabilities & TBV_NATIVE_WIRE_CAP_DMABUF_VERBS) !=
	    tbv_dmabuf_verbs_enabled())
		return -EPROTONOSUPPORT;

	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		if (!tbv_native_control_peer_matches_source(peer, source_xd))
			continue;
		if (tbv_dmabuf_verbs_enabled() && peer->remote_host_known &&
		    memcmp(peer->remote_host_id, remote->host_id, 16)) {
			ret = -ESTALE;
			goto out;
		}

		list_for_each_entry(rail, &peer->rails, node) {
			bool expected_e2e;

			if (rail->key.route != info->route ||
			    rail->rail_id != remote->rail_id)
				continue;

			expected_e2e = rail->path.state ==
				       TBV_PATH_TUNNEL_ENABLED ?
				       rail->path.cfg.e2e :
				       tbv_rail_native_e2e_target(
					       rail, rail->remote_caps);
			if (!!(remote->path_flags & TBV_NATIVE_WIRE_PATH_E2E) !=
			    expected_e2e)
				pr_warn_ratelimited("native rail %u: READY E2E mismatch (local %u, remote %u); data path will lose frames\n",
						    rail->rail_id, expected_e2e,
						    !!(remote->path_flags &
						       TBV_NATIVE_WIRE_PATH_E2E));
			rail->native_remote_ready = true;
			ret = 0;
			/*
			 * Take a refcount so we can call tbv_ibdev_rail_event
			 * after dropping state->lock — ib_register_device may
			 * sleep and can reach back into our ops.
			 */
			if (tbv_rail_data_ready(rail) && !rail->removing) {
				tbv_rail_get_publish(rail);
				publish = rail;
			}
			goto out;
		}
	}

out:
	mutex_unlock(&state->lock);
	if (publish) {
		tbv_ibdev_rail_event(state, publish, true);
		tbv_rail_put_publish(publish);
		tbv_route_links_changed(state);
	}
	return ret;
}

static int tbv_native_control_mark_local_ready_sent(
	struct tbv_state *state, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info, u32 rail_id)
{
	struct tbv_rail *publish = NULL;
	struct tbv_peer *peer;
	int ret = -ENOENT;

	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		struct tbv_rail *rail;

		if (!tbv_native_control_peer_matches_source(peer, source_xd))
			continue;

		list_for_each_entry(rail, &peer->rails, node) {
			if (rail->key.route != info->route ||
			    rail->rail_id != rail_id)
				continue;

			rail->native_ready_sent = true;
			rail->native_last_error = 0;
			ret = 0;
			if (tbv_rail_data_ready(rail) && !rail->removing) {
				tbv_rail_get_publish(rail);
				publish = rail;
			}
			goto out;
		}
	}

out:
	mutex_unlock(&state->lock);
	if (publish) {
		tbv_ibdev_rail_event(state, publish, true);
		tbv_rail_put_publish(publish);
		tbv_route_links_changed(state);
	}
	return ret;
}

static bool tbv_native_control_rail_data_ready(struct tbv_state *state,
					       const struct tbv_rail *rail)
{
	bool ready;

	mutex_lock(&state->lock);
	ready = tbv_rail_data_ready(rail);
	mutex_unlock(&state->lock);
	return ready;
}

/*
 * This host's RoCE GIDs: the IPv4 (as v4-mapped) and IPv6 addresses of the
 * RoCE netdev, which is where the verbs devices take their GID tables from.
 * IPv6 addresses that new connections do not use (tentative, deprecated,
 * temporary) are left out. Sets @truncated when more remain than fit.
 */
u32 tbv_native_control_local_gids(u8 (*gids)[16], u32 max, bool *truncated)
{
	const char *name = tbv_ibdev_roce_netdev_name();
	const struct in_ifaddr *ifa;
	struct net_device *ndev;
	struct in_device *in_dev;
	u32 n = 0;

	*truncated = false;
	if (!name || !*name)
		return 0;
	ndev = dev_get_by_name(&init_net, name);
	if (!ndev)
		return 0;

	rcu_read_lock();
	in_dev = __in_dev_get_rcu(ndev);
	if (in_dev) {
		in_dev_for_each_ifa_rcu(ifa, in_dev) {
			if (n == max) {
				*truncated = true;
				break;
			}
			ipv6_addr_set_v4mapped(ifa->ifa_local,
					       (struct in6_addr *)gids[n]);
			n++;
		}
	}
	rcu_read_unlock();

#if IS_ENABLED(CONFIG_IPV6)
	{
		struct inet6_dev *in6 = in6_dev_get(ndev);
		struct inet6_ifaddr *ifp;

		if (in6) {
			read_lock_bh(&in6->lock);
			list_for_each_entry(ifp, &in6->addr_list, if_list) {
				if (ifp->flags & (IFA_F_TENTATIVE |
						  IFA_F_DEPRECATED |
						  IFA_F_TEMPORARY |
						  IFA_F_DADFAILED))
					continue;
				if (n == max) {
					*truncated = true;
					break;
				}
				memcpy(gids[n++], &ifp->addr, 16);
			}
			read_unlock_bh(&in6->lock);
			in6_dev_put(in6);
		}
	}
#endif
	dev_put(ndev);
	return n;
}

static void tbv_native_control_fill_host_info(const struct tbv_state *state,
					      const struct tb_xdomain *xd,
					      struct tbv_native_wire_host_info *hi)
{
	bool truncated;

	memset(hi, 0, sizeof(*hi));
	if (xd && xd->local_uuid)
		memcpy(hi->src_domain, xd->local_uuid, sizeof(hi->src_domain));
	memcpy(hi->host_id, state->native_host_id, sizeof(hi->host_id));
	hi->gid_count = tbv_native_control_local_gids(
		hi->gids, TBV_NATIVE_WIRE_HOST_INFO_MAX_GIDS, &truncated);
	if (truncated)
		hi->flags |= TBV_NATIVE_WIRE_HOST_INFO_F_TRUNCATED;
}

/* Records a host's GIDs on every peer that links to that host. */
static void
tbv_native_control_apply_host_info(struct tbv_state *state,
				   const struct tbv_native_wire_host_info *hi)
{
	struct tbv_peer *peer;

	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node) {
		u8 (*gids)[16] = NULL;

		if (!peer->remote_host_known ||
		    memcmp(peer->remote_host_id, hi->host_id,
			   sizeof(peer->remote_host_id)))
			continue;
		if (hi->gid_count) {
			gids = kmemdup(hi->gids, hi->gid_count * sizeof(*gids),
				       GFP_KERNEL);
			if (!gids)
				continue;
		}
		kfree(peer->remote_gids);
		peer->remote_gids = gids;
		peer->remote_gid_count = hi->gid_count;
		peer->host_info_truncated =
			hi->flags & TBV_NATIVE_WIRE_HOST_INFO_F_TRUNCATED;
		peer->host_info = TBV_HOST_INFO_KNOWN;
		peer->host_info_failures = 0;
		peer->host_info_backoff_ms = 0;
	}
	mutex_unlock(&state->lock);
}

/*
 * The peer of the link a HOST_INFO message came over: the source XDomain
 * when the handler knows it, else the link whose remote end names
 * @src_domain and matches @route. Caller holds state->lock.
 */
static struct tbv_peer *
tbv_native_control_host_info_peer_locked(struct tbv_state *state,
					 struct tb_xdomain *source_xd,
					 const u8 *src_domain, u64 route)
{
	struct tbv_peer *peer;

	lockdep_assert_held(&state->lock);

	list_for_each_entry(peer, &state->peers, node) {
		if (!peer->xd)
			continue;
		if (source_xd) {
			if (peer->xd == source_xd)
				return peer;
		} else if (peer->xd->remote_uuid &&
			   peer->xd->route == route &&
			   !memcmp(peer->xd->remote_uuid, src_domain, 16)) {
			return peer;
		}
	}
	return NULL;
}

static int tbv_native_control_handle_host_info(struct tbv_state *state,
					       struct tb_xdomain *source_xd,
					       const void *buf, size_t size)
{
	struct tbv_native_wire_host_info remote;
	struct tbv_native_wire_host_info local;
	struct tbv_native_wire_info info;
	u8 reply[TBV_NATIVE_WIRE_HOST_INFO_MAX_MSG_SIZE];
	struct tbv_peer *peer;
	struct tb_xdomain *xd;
	bool trusted;
	bool ours;
	int ret;

	ret = tbv_native_wire_parse_host_info(buf, size, &remote, &info);
	if (ret == -ENOENT)
		return -ENOENT;
	if (ret)
		return 1;

	mutex_lock(&state->lock);
	peer = tbv_native_control_host_info_peer_locked(state, source_xd,
							remote.src_domain,
							info.route);
	if (!peer) {
		mutex_unlock(&state->lock);
		return 1;
	}
	if (info.op == TBV_NATIVE_WIRE_OP_HOST_INFO_ACK) {
		/*
		 * tb_xdomain_request() must see the ACK it waits for, so pass
		 * that one on. Consume any other: the request matcher goes by
		 * route and UUID only, and would take a late ACK as the reply
		 * to the next request on this link.
		 */
		ours = READ_ONCE(peer->host_info_waiting) &&
		       info.seq == READ_ONCE(peer->host_info_seq);
		mutex_unlock(&state->lock);
		return ours ? 0 : 1;
	}
	trusted = peer->remote_host_known &&
		  !memcmp(peer->remote_host_id, remote.host_id,
			  sizeof(remote.host_id));
	xd = tb_xdomain_get(peer->xd);
	mutex_unlock(&state->lock);

	if (trusted)
		tbv_native_control_apply_host_info(state, &remote);
	else
		pr_warn_ratelimited("native HOST_INFO route=0x%llx names host %16phN, not the link's; ignored\n",
				    xd->route, remote.host_id);

	tbv_native_control_fill_host_info(state, xd, &local);
	ret = tbv_native_wire_build_host_info(reply, sizeof(reply), &local,
					      TBV_NATIVE_WIRE_OP_HOST_INFO_ACK,
					      info.seq, xd->route,
					      info.xdomain_sequence);
	if (ret >= 0)
		ret = tb_xdomain_response(xd, reply, ret,
					  TB_CFG_PKG_XDOMAIN_RESP);
	if (ret < 0)
		pr_warn_ratelimited("native HOST_INFO_ACK route=0x%llx failed: %d\n",
				    xd->route, ret);
	tb_xdomain_put(xd);
	return 1;
}

/*
 * Swaps host identity and GIDs with the host behind @peer's link. Only
 * timeouts count against the peer: after TBV_NATIVE_HOST_INFO_TRIES in a row
 * it is marked UNSUPPORTED (a build without HOST_INFO) and asked again only
 * after a backoff that doubles up to TBV_NATIVE_HOST_INFO_BACKOFF_MAX_MS.
 * Without @wait, returns -EBUSY instead of waiting for another exchange on
 * the link.
 */
int tbv_native_control_query_host_info(struct tbv_state *state,
				       struct tbv_peer *peer, bool wait)
{
	struct tbv_native_wire_host_info local;
	struct tbv_native_wire_host_info remote;
	struct tbv_native_wire_info info;
	u8 request[TBV_NATIVE_WIRE_HOST_INFO_MAX_MSG_SIZE];
	u8 response[TBV_NATIVE_WIRE_HOST_INFO_MAX_MSG_SIZE];
	unsigned int backoff;
	u32 seq;
	int len;
	int ret;

	/* Software loopback peers have no XDomain to ask. */
	if (!peer->xd)
		return -ENODEV;

	mutex_lock(&state->lock);
	if (peer->host_info == TBV_HOST_INFO_UNSUPPORTED &&
	    time_before(jiffies, peer->host_info_retry_at)) {
		mutex_unlock(&state->lock);
		return -EOPNOTSUPP;
	}
	mutex_unlock(&state->lock);

	tbv_native_control_fill_host_info(state, peer->xd, &local);

	/* See tbv_native_control_exchange_once() for why this is serialized. */
	if (wait)
		mutex_lock(&peer->control_lock);
	else if (!mutex_trylock(&peer->control_lock))
		return -EBUSY;
	seq = peer->host_info_seq + 1;
	len = tbv_native_wire_build_host_info(request, sizeof(request), &local,
					      TBV_NATIVE_WIRE_OP_HOST_INFO, seq,
					      peer->xd->route, 0);
	if (len < 0) {
		mutex_unlock(&peer->control_lock);
		return len;
	}
	WRITE_ONCE(peer->host_info_seq, seq);
	WRITE_ONCE(peer->host_info_waiting, true);
	memset(response, 0, sizeof(response));
	ret = tb_xdomain_request(peer->xd, request, len,
				 TB_CFG_PKG_XDOMAIN_REQ, response,
				 sizeof(response), TB_CFG_PKG_XDOMAIN_RESP,
				 TBV_NATIVE_HOST_INFO_TIMEOUT_MS);
	WRITE_ONCE(peer->host_info_waiting, false);
	mutex_unlock(&peer->control_lock);

	if (!ret) {
		ret = tbv_native_wire_parse_host_info(response,
						      sizeof(response),
						      &remote, &info);
		if (!ret && (info.op != TBV_NATIVE_WIRE_OP_HOST_INFO_ACK ||
			     info.seq != seq))
			ret = -EPROTO;
	}
	if (!ret) {
		mutex_lock(&state->lock);
		if (!peer->remote_host_known ||
		    memcmp(peer->remote_host_id, remote.host_id,
			   sizeof(remote.host_id)))
			ret = -EPROTO;
		mutex_unlock(&state->lock);
		if (ret)
			pr_warn_ratelimited("peer %u: HOST_INFO_ACK names host %16phN, not the link's; ignored\n",
					    peer->peer_id, remote.host_id);
	}
	if (!ret) {
		tbv_native_control_apply_host_info(state, &remote);
		pr_debug("peer %u: host %16phN has %u GID(s)%s\n",
			 peer->peer_id, remote.host_id, remote.gid_count,
			 remote.flags & TBV_NATIVE_WIRE_HOST_INFO_F_TRUNCATED ?
			 " and more" : "");
		return 0;
	}

	mutex_lock(&state->lock);
	if (ret == -ETIMEDOUT && peer->host_info != TBV_HOST_INFO_KNOWN &&
	    (peer->host_info == TBV_HOST_INFO_UNSUPPORTED ||
	     ++peer->host_info_failures >= TBV_NATIVE_HOST_INFO_TRIES)) {
		backoff = peer->host_info_backoff_ms ?
			  min(2 * peer->host_info_backoff_ms,
			      TBV_NATIVE_HOST_INFO_BACKOFF_MAX_MS) :
			  TBV_NATIVE_HOST_INFO_BACKOFF_MS;
		peer->host_info_backoff_ms = backoff;
		peer->host_info_retry_at = jiffies + msecs_to_jiffies(backoff);
		if (peer->host_info != TBV_HOST_INFO_UNSUPPORTED)
			pr_info("peer %u: no HOST_INFO from the remote host; routing to it by link, asking again in %u ms\n",
				peer->peer_id, backoff);
		peer->host_info = TBV_HOST_INFO_UNSUPPORTED;
	}
	mutex_unlock(&state->lock);
	return ret;
}

/* The rail a native control message names. Caller holds state->lock. */
static struct tbv_rail *
tbv_native_control_find_rail_locked(struct tbv_state *state,
				    const struct tb_xdomain *source_xd,
				    u64 route, u32 rail_id)
{
	struct tbv_peer *peer;
	struct tbv_rail *rail;

	lockdep_assert_held(&state->lock);

	list_for_each_entry(peer, &state->peers, node) {
		if (!tbv_native_control_peer_matches_source(peer, source_xd))
			continue;
		list_for_each_entry(rail, &peer->rails, node)
			if (rail->key.route == route && rail->rail_id == rail_id)
				return rail;
	}
	return NULL;
}

const char *tbv_rail_reset_reason_name(u8 reason)
{
	switch (reason) {
	case TBV_RAIL_RESET_REMOTE_DOWN:
		return "remote_down";
	case TBV_RAIL_RESET_REMOTE_RESTART:
		return "remote_restart";
	case TBV_RAIL_RESET_LOCAL_STALE:
		return "local_stale";
	default:
		return "none";
	}
}

/*
 * Marks @rail resetting and takes the reference reset_work drops. Data
 * selection and native control leave the rail at once (it is no longer
 * negotiated nor ready); reset_work resets the path. Multi-hop leaves it
 * too: until its next HELLO the remote's MULTIHOP capability is unknown
 * (a restarted remote may lack it), and until the new incarnation's ROUTE
 * frames arrive the rail is not heard. tbv_native_control_queue_reset()
 * withdraws the routes over it.
 */
static bool tbv_native_control_start_reset_locked(
	struct tbv_rail *rail, enum tbv_rail_reset_reason reason)
{
	struct tbv_path *path = &rail->path;

	lockdep_assert_held(&rail->peer->state->lock);

	if (rail->removing || rail->resetting ||
	    READ_ONCE(rail->native_work_stop) || !rail->native_work_state ||
	    READ_ONCE(rail->rings_stopped) || tbv_dmabuf_verbs_enabled() ||
	    path->ring_ops != &tbv_hw_ring_ops ||
	    (path->state != TBV_PATH_RING_STARTED &&
	     path->state != TBV_PATH_TUNNEL_ENABLED))
		return false;

	rail->resetting = true;
	rail->reset_reason = reason;
	rail->native_negotiated = false;
	rail->native_ready_sent = false;
	rail->native_remote_ready = false;
	WRITE_ONCE(path->multihop, false);
	WRITE_ONCE(path->route_heard, 0);
	refcount_inc(&rail->refcnt);
	return true;
}

/*
 * Called once the rail is marked resetting, without state->lock. The rail
 * leaves the FIB now, not at the next advertisement round, so the relay
 * stops picking it. The routes themselves stay for their hold time: the
 * neighbour's other rails, heard on their own, keep carrying them, and
 * routed QPs whose next hop has no heard rail left until the reset ends
 * keep their route (tbv_route_qp_reachable_locked()) and move to ERR only
 * if it expires. Relayed frames already queued on the path are dropped by
 * the reset itself (tbv_path_reset() completes them with -ENETRESET); the
 * endpoints' retransmit recovers them.
 */
static void tbv_native_control_queue_reset(struct tbv_rail *rail)
{
	tbv_route_rail_down(rail->peer->state, rail);
	/* It stops rings and waits for their callbacks: not system_wq. */
	if (!queue_work(system_long_wq, &rail->reset_work))
		tbv_rail_put(rail);
}

/*
 * Whether a HELLO comes from a restarted remote rail: one with a new tag
 * while this end is negotiated with an earlier incarnation, or any HELLO
 * that arrives while this end resets. Its frames, credits and sequence
 * numbers belong to a path that is gone: this end's TX ring may hold
 * frames that never complete and its credits are stranded. Starts the
 * reset, and the HELLO is not answered: a HELLO_ACK now would let the
 * remote enable its end while this end's TX ring still sends the old
 * path's frames. The remote asks again, and reset_work starts native work
 * once the path is back to RING_STARTED, which says HELLO itself. Peers
 * without TBV_NATIVE_WIRE_CAP_RAIL_DOWN send no tag and keep the old
 * behavior.
 */
static bool
tbv_native_control_hello_restarts(struct tbv_state *state,
				  const struct tb_xdomain *source_xd,
				  const struct tbv_native_wire_info *info,
				  const struct tbv_native_wire_hello *remote)
{
	u16 tag = remote->capabilities & TBV_NATIVE_WIRE_CAP_RAIL_DOWN ?
		  info->flags : 0;
	struct tbv_rail *rail;
	bool restart = false;
	bool queue = false;

	mutex_lock(&state->lock);
	rail = tbv_native_control_find_rail_locked(state, source_xd,
						   info->route,
						   remote->rail_id);
	if (!rail || rail->removing)
		goto out;
	if (!rail->resetting &&
	    (!tag || !rail->native_negotiated || tag == rail->remote_tag))
		goto out;
	if (!rail->resetting) {
		queue = tbv_native_control_start_reset_locked(
			rail, TBV_RAIL_RESET_REMOTE_RESTART);
		if (!queue)
			goto out;
		pr_warn("peer %u rail %u: the remote rail restarted (tag 0x%04x, was 0x%04x); resetting the path\n",
			rail->peer->peer_id, rail->rail_id, tag,
			rail->remote_tag);
	}
	rail->reset_hello_seen = true;
	restart = true;
out:
	mutex_unlock(&state->lock);
	if (queue)
		tbv_native_control_queue_reset(rail);
	return restart;
}

/*
 * RAIL_DOWN: the remote rail is going away. Ignored unless it names the
 * host and the incarnation this end negotiated with; a late one from an
 * earlier incarnation must not reset the path of its successor.
 */
static void
tbv_native_control_handle_rail_down(struct tbv_state *state,
				    const struct tb_xdomain *source_xd,
				    const struct tbv_native_wire_info *info,
				    const struct tbv_native_wire_hello *remote)
{
	struct tbv_rail *rail;
	bool queue = false;
	u32 peer_id = 0;

	mutex_lock(&state->lock);
	rail = tbv_native_control_find_rail_locked(state, source_xd,
						   info->route,
						   remote->rail_id);
	if (rail && rail->peer->remote_host_known &&
	    !memcmp(rail->peer->remote_host_id, remote->host_id,
		    sizeof(remote->host_id)) &&
	    info->flags == rail->remote_tag &&
	    (rail->native_negotiated ||
	     rail->path.state == TBV_PATH_TUNNEL_ENABLED)) {
		queue = tbv_native_control_start_reset_locked(
			rail, TBV_RAIL_RESET_REMOTE_DOWN);
		peer_id = rail->peer->peer_id;
	}
	mutex_unlock(&state->lock);

	if (!queue) {
		pr_info_ratelimited("native RAIL_DOWN route=0x%llx rail=0x%x tag 0x%04x: no live rail of that incarnation; ignored\n",
				    info->route, remote->rail_id, info->flags);
		return;
	}
	pr_info("peer %u rail %u: the remote rail is going away; resetting the path until it says HELLO again\n",
		peer_id, rail->rail_id);
	tbv_native_control_queue_reset(rail);
}

/*
 * Tells the remote end that @rail is going away, before its tunnel and
 * rings are torn down, so the remote resets its end at once rather than
 * leave frames behind our disabled hop. Sent once, without a reply. A
 * lost one leaves the remote's rail quarantined (rx_dead) until our next
 * HELLO, whose new tag resets it. Only to a remote that advertised the
 * capability.
 */
void tbv_native_control_send_rail_down(struct tbv_rail *rail)
{
	struct tbv_peer *peer = rail->peer;
	struct tbv_state *state = peer->state;
	struct tbv_native_wire_hello local;
	u8 msg[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	bool send;
	u16 tag = 0;
	int ret;

	if (!peer->xd)
		return;
	mutex_lock(&state->lock);
	send = rail->native_negotiated &&
	       (rail->remote_caps & TBV_NATIVE_WIRE_CAP_RAIL_DOWN);
	if (send) {
		tbv_native_control_fill_hello(state, peer, rail, &local);
		tag = rail->local_tag;
	}
	mutex_unlock(&state->lock);
	if (!send || READ_ONCE(peer->xd->is_unplugged))
		return;

	ret = tbv_native_wire_build_hello(msg, sizeof(msg), &local,
					  TBV_NATIVE_WIRE_OP_RAIL_DOWN, tag,
					  rail->rail_id, local.route,
					  tbv_native_control_sequence(rail));
	if (ret >= 0)
		ret = tb_xdomain_response(peer->xd, msg, sizeof(msg),
					  TB_CFG_PKG_XDOMAIN_REQ);
	if (ret < 0)
		pr_warn("peer %u rail %u: RAIL_DOWN not sent: %d\n",
			peer->peer_id, rail->rail_id, ret);
	else
		pr_info("peer %u rail %u: told the remote the rail is going away\n",
			peer->peer_id, rail->rail_id);
}

/*
 * The path's TX liveness check found that the remote end takes nothing
 * (tbv_path_tx_watch()); called from that work, which must not take
 * state->lock. Data selection has already left the path (rx_dead).
 */
void tbv_native_control_rail_stale(struct tbv_rail *rail)
{
	if (!rail->peer || !refcount_inc_not_zero(&rail->refcnt))
		return;
	if (!queue_work(system_long_wq, &rail->stale_work))
		tbv_rail_put(rail);
}

/*
 * Resets a stale rail as a new incarnation: a new local tag, so the
 * remote's next HELLO from this end resets its end too if it is still
 * negotiated with the old one, and native work negotiates again, as after
 * a restarted remote. The frames waiting on the path complete with
 * -ENETRESET and their sends go again over the host's other links. If the
 * remote end is gone, HELLO fails and the rail stays out of data
 * selection until it answers. A remote without
 * TBV_NATIVE_WIRE_CAP_RAIL_DOWN would not reset its end on the new tag,
 * and the two ends' credit and sequence state would disagree: for it the
 * rail only stays quarantined, until a credit comes back, and the sends
 * whose frames wait there fail by their ACK timeout.
 *
 * A remote that answers HELLO but takes no data goes stale again soon
 * after each reset. Resets that repeat back off (tbv_stale_reset_backoff_ms():
 * at most one per 10 s, the wait doubling up to 2 min); one that comes
 * too soon is left for a later check, with the rail still out of data
 * selection.
 *
 * The reset keeps the USB4 tunnel (tbv_path_reset(): tunnel_kept) and
 * only stops and restarts this end's rings. A stale path most likely has
 * packets stuck in the hop, and toggling a tunnel with packets in flight
 * has wedged the hop until a cold cycle, so the tunnel is pinned
 * (tunnel_pinned): if the renegotiation after the reset names another
 * remote hop, tbv_path_enable_tunnel() refuses to move the tunnel rather
 * than disable and enable paths, and the rail stays down.
 */
static void tbv_native_control_stale_work(struct work_struct *work)
{
	struct tbv_rail *rail = container_of(work, struct tbv_rail,
					     stale_work);
	struct tbv_state *state = rail->peer->state;
	unsigned long now = jiffies;
	u32 backoff_ms = 0;
	bool deferred = false;
	bool queue = false;
	u16 old_tag = 0;

	mutex_lock(&state->lock);
	if (READ_ONCE(rail->path.rx_dead) && rail->native_negotiated &&
	    (rail->remote_caps & TBV_NATIVE_WIRE_CAP_RAIL_DOWN)) {
		if (rail->stale_resets &&
		    time_after_eq(now, rail->stale_reset_jiffies +
				  msecs_to_jiffies(TBV_STALE_RESET_QUIET_MS)))
			rail->stale_resets = 0;
		backoff_ms = tbv_stale_reset_backoff_ms(rail->stale_resets);
		if (backoff_ms &&
		    time_before(now, rail->stale_reset_jiffies +
				msecs_to_jiffies(backoff_ms))) {
			deferred = true;
		} else {
			queue = tbv_native_control_start_reset_locked(
				rail, TBV_RAIL_RESET_LOCAL_STALE);
		}
		if (queue) {
			WRITE_ONCE(rail->path.tunnel_pinned, true);
			old_tag = rail->local_tag;
			rail->local_tag = tbv_native_control_new_tag();
			rail->stale_reset_jiffies = now;
			if (rail->stale_resets < U8_MAX)
				rail->stale_resets++;
		}
	}
	mutex_unlock(&state->lock);

	if (queue) {
		pr_warn_ratelimited("peer %u rail %u: the remote end takes nothing; resetting the path as a new incarnation (tag 0x%04x, was 0x%04x)\n",
				    rail->peer->peer_id, rail->rail_id,
				    READ_ONCE(rail->local_tag), old_tag);
		tbv_native_control_queue_reset(rail);
	} else if (deferred) {
		pr_warn_ratelimited("peer %u rail %u: the remote end still takes nothing; next reset no sooner than %u ms after the last\n",
				    rail->peer->peer_id, rail->rail_id,
				    backoff_ms);
	}
	tbv_rail_put(rail);
}

static void tbv_native_control_reset_work(struct work_struct *work)
{
	struct tbv_rail *rail = container_of(work, struct tbv_rail,
					     reset_work);
	struct tbv_peer *peer = rail->peer;
	struct tbv_state *state = peer->state;
	u8 reason = READ_ONCE(rail->reset_reason);
	bool restart;
	bool stop;
	int ret;

	/*
	 * Native work that began before the reset must not enable the tunnel
	 * or send READY on what it negotiated with the old remote after it:
	 * let it finish first. While resetting is set it does not start again,
	 * and its tunnel and READY steps check that under control_lock.
	 */
	cancel_delayed_work_sync(&rail->native_work);

	/* control_lock: native work enables the tunnel under it. */
	mutex_lock(&peer->control_lock);
	ret = tbv_path_reset(&rail->path);
	mutex_unlock(&peer->control_lock);

	/*
	 * The remote is back if it said HELLO, before or during the reset:
	 * native work negotiates with its new incarnation (HELLO, the tunnel,
	 * READY). After a RAIL_DOWN, the remote's next HELLO does.
	 */
	mutex_lock(&state->lock);
	rail->resetting = false;
	rail->reset_count++;
	rail->native_negotiated = false;
	rail->native_ready_sent = false;
	rail->native_remote_ready = false;
	stop = rail->removing || READ_ONCE(rail->native_work_stop);
	restart = rail->reset_hello_seen ||
		  reason == TBV_RAIL_RESET_REMOTE_RESTART ||
		  reason == TBV_RAIL_RESET_LOCAL_STALE;
	rail->reset_hello_seen = false;
	if (!stop && restart) {
		rail->native_attempts = 0;
		rail->native_tunnel_attempts = 0;
		rail->native_ready_attempts = 0;
		rail->native_last_error = 0;
		schedule_delayed_work(&rail->native_work, 0);
	}
	mutex_unlock(&state->lock);

	pr_info("peer %u rail %u: path reset after %s: %d%s\n",
		peer->peer_id, rail->rail_id,
		tbv_rail_reset_reason_name(reason), ret,
		stop ? " (rail going away)" :
		restart ? ", negotiating with the remote again" :
		", waiting for the remote's HELLO");

	tbv_path_kick_build(&rail->path);
	tbv_rail_put(rail);
}

int tbv_native_control_handle_packet(struct tbv_state *state,
				     struct tb_xdomain *source_xd,
				     const void *buf, size_t size)
{
	struct tbv_native_wire_hello remote;
	struct tbv_native_wire_hello local;
	struct tbv_native_wire_info info;
	u8 reply[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	struct tb_xdomain *xd = NULL;
	u16 tag = 0;
	int ret;

	if (!state)
		return 0;
	if (tbv_dmabuf_handle_packet(state, source_xd, buf, size))
		return 1;
	ret = tbv_native_control_handle_host_info(state, source_xd, buf, size);
	if (ret != -ENOENT)
		return ret;

	ret = tbv_native_wire_parse_hello(buf, size, &remote, &info);
	if (ret == -EPROTONOSUPPORT) {
		pr_err_ratelimited("peer speaks revision %u, this build %u: install the same build on both hosts\n",
				   info.version, TBV_NATIVE_WIRE_VERSION);
		return 1;
	}
	if (ret)
		return 0;
	if (!!(remote.capabilities & TBV_NATIVE_WIRE_CAP_DMABUF_VERBS) !=
	    tbv_dmabuf_verbs_enabled()) {
		pr_err_ratelimited("peer dmabuf_verbs=%u does not match local dmabuf_verbs=%u\n",
				   !!(remote.capabilities & TBV_NATIVE_WIRE_CAP_DMABUF_VERBS),
				   tbv_dmabuf_verbs_enabled());
		return 1;
	}

	/*
	 * A source-blind handler does not say which link a message came over;
	 * two links to one host can use the same route, or share remote_uuid
	 * with different routes. Both tell the link apart.
	 */
	if (!source_xd) {
		source_xd = tbv_native_control_find_source(state, &remote,
							   info.route);
		if (!source_xd) {
			if (info.op == TBV_NATIVE_WIRE_OP_HELLO_ACK ||
			    info.op == TBV_NATIVE_WIRE_OP_READY_ACK)
				return 0;
			return 1;
		}
	}

	if (info.op == TBV_NATIVE_WIRE_OP_HELLO_ACK) {
		ret = tbv_native_control_apply_ack(state, source_xd, &info,
						   &remote);
		if (!ret)
			pr_debug("native HELLO_ACK received route=0x%llx rail=0x%x remote_out=%u remote_tx=%u remote_rx=%u\n",
				info.route, remote.rail_id,
				remote.transmit_path, remote.tx_hop,
				remote.rx_hop);
		/*
		 * Let tb_xdomain_request() match the ACK after observing it.
		 * XDomain dispatch calls protocol handlers before request
		 * matching, so consuming the ACK here would make the sender
		 * time out even though the peer replied correctly.
		 */
		return 0;
	}

	if (info.op == TBV_NATIVE_WIRE_OP_READY_ACK)
		return 0;

	if (info.op == TBV_NATIVE_WIRE_OP_READY) {
		memset(&local, 0, sizeof(local));
		ret = tbv_native_control_snapshot(state, source_xd, &info,
						  remote.rail_id, true,
						  false,
						  &local, &xd, NULL);
		if (ret) {
			pr_warn_ratelimited("native READY route=0x%llx rail=0x%x has no matching peer rail\n",
					    info.route, remote.rail_id);
			return 1;
		}
		tb_xdomain_put(xd);
		xd = NULL;
		ret = tbv_native_control_snapshot(state, source_xd, &info,
						  remote.rail_id, true,
						  true,
						  &local, &xd, NULL);
		if (ret) {
			tbv_native_control_mark_remote_ready(state, source_xd,
							    &info, &remote);
			tbv_native_control_kick_matching_rail(state, source_xd,
							      &info,
							      remote.rail_id);
			return 1;
		}

		ret = tbv_native_control_mark_remote_ready(state, source_xd,
							  &info, &remote);
		if (!ret)
			pr_debug("native READY received route=0x%llx rail=0x%x\n",
				info.route, remote.rail_id);

		ret = tbv_native_wire_build_hello(reply, sizeof(reply),
						  &local,
						  TBV_NATIVE_WIRE_OP_READY_ACK,
						  0, info.seq, local.route,
						  info.xdomain_sequence);
		if (ret >= 0)
			ret = tb_xdomain_response(xd, reply, sizeof(reply),
						  TB_CFG_PKG_XDOMAIN_RESP);

		if (ret < 0)
			pr_warn("native READY_ACK route=0x%llx rail=0x%x failed: %d\n",
				info.route, remote.rail_id, ret);
		else
			tbv_native_control_mark_local_ready_sent(state,
								source_xd, &info,
								local.rail_id);

		tb_xdomain_put(xd);
		tbv_native_control_kick_matching_rail(state, source_xd, &info,
						      remote.rail_id);
		return 1;
	}

	if (info.op == TBV_NATIVE_WIRE_OP_RAIL_DOWN) {
		tbv_native_control_handle_rail_down(state, source_xd, &info,
						     &remote);
		return 1;
	}

	if (info.op != TBV_NATIVE_WIRE_OP_HELLO)
		return 0;

	/*
	 * A restarted remote rail, or one that says HELLO while this end
	 * resets: no answer until the reset is done (see
	 * tbv_native_control_hello_restarts()).
	 */
	if (tbv_native_control_hello_restarts(state, source_xd, &info,
					      &remote))
		return 1;

	memset(&local, 0, sizeof(local));
	ret = tbv_native_control_snapshot(state, source_xd, &info,
					  remote.rail_id, true, false, &local,
					  &xd, &tag);
	if (ret) {
		pr_warn("native HELLO route=0x%llx rail=0x%x has no matching peer rail\n",
			info.route, remote.rail_id);
		return 1;
	}

	ret = tbv_native_control_apply_remote(state, source_xd, &info,
					      &remote, true, false);
	if (!ret)
		pr_debug("native HELLO received route=0x%llx rail=0x%x remote_out=%u remote_tx=%u remote_rx=%u\n",
			info.route, remote.rail_id, remote.transmit_path,
			remote.tx_hop, remote.rx_hop);

	ret = tbv_native_wire_build_hello(reply, sizeof(reply), &local,
					  TBV_NATIVE_WIRE_OP_HELLO_ACK,
					  tag, info.seq, local.route,
					  info.xdomain_sequence);
	if (ret >= 0)
		ret = tb_xdomain_response(xd, reply, sizeof(reply),
					  TB_CFG_PKG_XDOMAIN_RESP);

	if (ret < 0)
		pr_warn("native HELLO_ACK route=0x%llx failed: %d\n",
			info.route, ret);
	else
		pr_debug("native HELLO_ACK route=0x%llx rail=0x%x tx_hop=%u rx_hop=%u out_hop=%u\n",
			info.route, local.rail_id, local.tx_hop,
			local.rx_hop, local.transmit_path);

	tb_xdomain_put(xd);
	tbv_native_control_kick_matching_rail(state, source_xd, &info,
					      remote.rail_id);
	return 1;
}

static int tbv_native_control_exchange_once(struct tbv_state *state,
					    struct tbv_peer *peer,
					    struct tbv_rail *rail,
					    u32 attempt)
{
	struct tbv_native_wire_hello local;
	struct tbv_native_wire_hello remote;
	u8 response[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	u8 request[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	struct tbv_native_wire_info info;
	int ret;

	if (rail->path.state != TBV_PATH_RING_STARTED &&
	    !(rail->path.state == TBV_PATH_NEW &&
	      rail->path.local_transmit_path >= 0))
		return -EINVAL;

	/*
	 * tb_xdomain_request() matches responses by XDomain route and protocol
	 * UUID only.  It does not include the XDomain sequence or our native
	 * rail/op fields in the match key, so concurrent native requests over
	 * the same XDomain can steal each other's responses.  Keep one native
	 * control transaction in flight per peer/XDomain.
	 */
	mutex_lock(&peer->control_lock);

	tbv_native_control_fill_hello(state, peer, rail, &local);
	ret = tbv_native_wire_build_hello(request, sizeof(request), &local,
					  TBV_NATIVE_WIRE_OP_HELLO,
					  READ_ONCE(rail->local_tag),
					  rail->rail_id, local.route,
					  tbv_native_control_sequence(rail));
	if (ret < 0)
		goto out_unlock;

	memset(response, 0, sizeof(response));
	ret = tb_xdomain_request(peer->xd, request, sizeof(request),
				 TB_CFG_PKG_XDOMAIN_REQ, response,
				 sizeof(response),
				 TB_CFG_PKG_XDOMAIN_RESP,
				 TBV_NATIVE_HELLO_TIMEOUT_MS);
	if (ret)
		goto out_unlock;

	ret = tbv_native_wire_parse_hello(response, sizeof(response), &remote,
					 &info);
	if (ret == -EPROTONOSUPPORT) {
		pr_err_ratelimited("peer speaks revision %u, this build %u: install the same build on both hosts\n",
				   info.version, TBV_NATIVE_WIRE_VERSION);
		goto out_unlock;
	}
	if (ret)
		goto out_unlock;
	if (info.op != TBV_NATIVE_WIRE_OP_HELLO_ACK) {
		ret = -EPROTO;
		goto out_unlock;
	}
	ret = tbv_native_control_apply_ack(state, peer->xd, &info, &remote);
	if (ret)
		goto out_unlock;

	pr_debug("native HELLO negotiated route=0x%llx rail=0x%x remote_out=%u remote_tx=%u remote_rx=%u attempt=%u\n",
		info.route, remote.rail_id, remote.transmit_path,
		remote.tx_hop, remote.rx_hop, attempt);
out_unlock:
	mutex_unlock(&peer->control_lock);
	return ret;
}

/*
 * Native work that began before a path reset holds what it negotiated
 * with the old remote. Under control_lock, which the reset takes too, a
 * rail that resets or is no longer negotiated gets neither its tunnel nor
 * READY from it.
 */
static int tbv_native_control_check_negotiated(struct tbv_rail *rail)
{
	struct tbv_state *state = rail->peer->state;
	int ret = 0;

	lockdep_assert_held(&rail->peer->control_lock);

	mutex_lock(&state->lock);
	if (rail->resetting || !rail->native_negotiated)
		ret = -EAGAIN;
	mutex_unlock(&state->lock);
	return ret;
}

static int tbv_native_control_ready_once(struct tbv_state *state,
					 struct tbv_peer *peer,
					 struct tbv_rail *rail)
{
	struct tbv_native_wire_hello local;
	struct tbv_native_wire_hello remote;
	u8 response[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	u8 request[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	struct tbv_native_wire_info info;
	int ret;

	if (rail->path.state != TBV_PATH_TUNNEL_ENABLED)
		return -EINVAL;

	/* See tbv_native_control_exchange_once() for why this is serialized. */
	mutex_lock(&peer->control_lock);
	ret = tbv_native_control_check_negotiated(rail);
	if (ret)
		goto out_unlock;

	tbv_native_control_fill_hello(state, peer, rail, &local);
	ret = tbv_native_wire_build_hello(request, sizeof(request), &local,
					  TBV_NATIVE_WIRE_OP_READY, 0,
					  rail->rail_id, local.route,
					  tbv_native_control_sequence(rail));
	if (ret < 0)
		goto out_unlock;

	memset(response, 0, sizeof(response));
	ret = tb_xdomain_request(peer->xd, request, sizeof(request),
				 TB_CFG_PKG_XDOMAIN_REQ, response,
				 sizeof(response),
				 TB_CFG_PKG_XDOMAIN_RESP,
				 TBV_NATIVE_HELLO_TIMEOUT_MS);
	if (ret)
		goto out_unlock;

	ret = tbv_native_wire_parse_hello(response, sizeof(response), &remote,
					 &info);
	if (ret == -EPROTONOSUPPORT) {
		pr_err_ratelimited("peer speaks revision %u, this build %u: install the same build on both hosts\n",
				   info.version, TBV_NATIVE_WIRE_VERSION);
		goto out_unlock;
	}
	if (ret)
		goto out_unlock;
	if (info.op != TBV_NATIVE_WIRE_OP_READY_ACK ||
	    remote.rail_id != rail->rail_id) {
		ret = -EPROTO;
		goto out_unlock;
	}

	ret = tbv_native_control_mark_remote_ready(state, peer->xd, &info,
						  &remote);
	if (ret)
		goto out_unlock;

	pr_debug("native READY sent route=0x%llx rail=0x%x\n",
		info.route, rail->rail_id);
out_unlock:
	mutex_unlock(&peer->control_lock);
	return ret;
}

/*
 * Whether native work may enable @rail's tunnel now, asked under
 * control_lock and state->lock right before tbv_path_enable_tunnel():
 * -ESHUTDOWN once its native work is being stopped
 * (tbv_native_control_cancel_rail() sets native_work_stop under
 * state->lock) or the rail is being removed (removing, set under
 * state->lock at the start of tbv_peer_remove_rail(), before the stop);
 * the work then ends without a retry. -EAGAIN while it resets or is not
 * negotiated, as tbv_native_control_check_negotiated().
 */
static int tbv_native_control_tunnel_check_locked(struct tbv_state *state,
						  const struct tbv_rail *rail)
{
	lockdep_assert_held(&state->lock);

	if (READ_ONCE(rail->native_work_stop) || rail->removing)
		return -ESHUTDOWN;
	if (rail->resetting || !rail->native_negotiated)
		return -EAGAIN;
	return 0;
}

static int tbv_native_control_apply_auto_e2e(struct tbv_peer *peer,
					     struct tbv_rail *rail)
{
	struct tbv_state *state = peer->state;
	bool target_e2e = false;
	bool deferred_alloc = false;
	int ret;

	mutex_lock(&peer->control_lock);
	mutex_lock(&state->lock);
	ret = tbv_native_control_tunnel_check_locked(state, rail);
	if (!ret) {
		target_e2e = tbv_rail_native_e2e_target(rail, rail->remote_caps);
		deferred_alloc = rail->path.state == TBV_PATH_NEW;
	}
	mutex_unlock(&state->lock);
	if (!ret && deferred_alloc) {
		tbv_path_apply_e2e_config(&rail->path, target_e2e);
		ret = tbv_path_alloc_rings(&rail->path, peer->xd, -1);
		if (!ret)
			ret = tbv_path_start_rings(&rail->path);
		if (!ret)
			pr_info("peer %u rail %u: native auto-E2E %s (deferred alloc, tx_hop=%d rx_hop=%d)\n",
				peer->peer_id, rail->rail_id,
				target_e2e ? "enabled" : "disabled",
				rail->path.local_tx_hop,
				rail->path.local_rx_hop);
	} else if (!ret && rail->path.cfg.e2e != target_e2e) {
		ret = tbv_path_reconfigure_e2e(&rail->path, peer->xd,
					       target_e2e);
	}
	mutex_unlock(&peer->control_lock);
	return ret;
}

static int tbv_native_control_enable_tunnel_once(struct tbv_peer *peer,
						 struct tbv_rail *rail)
{
	struct tbv_state *state = peer->state;
	int ret;

	/*
	 * Tunnel activation programs the same XDomain control path as native
	 * HELLO/READY traffic.  Serialize it with those transactions so two
	 * rails on one link do not race Thunderbolt config-space operations.
	 *
	 * tb_xdomain_enable_paths() takes tb->lock. A removal of the rail
	 * waits for this work (tbv_native_control_cancel_rail()), and may do
	 * so where tb->lock is held until it returns: a probe that unwinds in
	 * the XDomain's state work, which tb_stop() cancels under tb->lock at
	 * the NHI's remove(). So the stop is checked here, last, under the
	 * lock the stop is written under. The check and the tb->lock cannot
	 * be one step (state->lock held into tb->lock would order it before
	 * tb->lock, and a removal under tb->lock takes state->lock): a stop
	 * that comes after the check finds this work in tb->lock or waiting
	 * for it. From an NHI unbind that wait ends, as no tb_stop() runs
	 * yet: the PCI notifier's release (tbv_service_release_nhi()) holds
	 * the notifier, and so the NHI's remove(), until every probe under
	 * way on the NHI has returned, its unwind included.
	 */
	mutex_lock(&peer->control_lock);
	mutex_lock(&state->lock);
	ret = tbv_native_control_tunnel_check_locked(state, rail);
	mutex_unlock(&state->lock);
	if (!ret)
		ret = tbv_path_enable_tunnel(&rail->path, peer->xd,
					     rail->remote_transmit_path);
	mutex_unlock(&peer->control_lock);
	return ret;
}

static void tbv_native_control_work(struct work_struct *work)
{
	struct tbv_rail *rail =
		container_of(to_delayed_work(work), struct tbv_rail,
			     native_work);
	struct tbv_state *state = rail->native_work_state;
	struct tbv_peer *peer = rail->peer;
	bool retry = false;
	u32 attempt;
	int ret = 0;

	if (!state || !peer || READ_ONCE(rail->native_work_stop) ||
	    READ_ONCE(rail->resetting))
		return;

	if (rail->path.state != TBV_PATH_RING_STARTED &&
	    rail->path.state != TBV_PATH_TUNNEL_ENABLED &&
	    !(rail->path.state == TBV_PATH_NEW &&
	      rail->path.local_transmit_path >= 0))
		return;

	if (state->negotiate_native && !rail->native_negotiated) {
		attempt = ++rail->native_attempts;
		ret = tbv_native_control_exchange_once(state, peer, rail,
						       attempt);
		rail->native_last_error = ret;
		if (ret) {
			if (attempt < TBV_NATIVE_HELLO_RETRIES) {
				retry = true;
			} else {
				pr_warn("native HELLO route=0x%llx rail=0x%x failed after %u attempts: %d\n",
					rail->key.route, rail->rail_id,
					attempt, ret);
			}
			goto out;
		}
	}

	if (state->enable_tunnels &&
	    (rail->path.state == TBV_PATH_RING_STARTED ||
	     rail->path.state == TBV_PATH_NEW)) {
		if (!rail->native_negotiated ||
		    rail->remote_transmit_path < 0) {
			ret = -ENOTCONN;
			rail->native_last_error = ret;
			goto out;
		}

		ret = tbv_native_control_apply_auto_e2e(peer, rail);
		if (ret) {
			rail->native_last_error = ret;
			if (ret == -ESHUTDOWN)
				goto out;
			attempt = ++rail->native_tunnel_attempts;
			if (attempt < TBV_NATIVE_TUNNEL_RETRIES) {
				retry = true;
			} else {
				pr_warn("native auto-E2E route=0x%llx rail=0x%x failed after %u attempts: %d\n",
					rail->key.route, rail->rail_id,
					attempt, ret);
			}
			goto out;
		}

		attempt = ++rail->native_tunnel_attempts;
		ret = tbv_native_control_enable_tunnel_once(peer, rail);
		rail->native_last_error = ret;
		/* Stopped or removed: no retry, no tunnel. */
		if (ret == -ESHUTDOWN)
			goto out;
		if (ret) {
			if (attempt < TBV_NATIVE_TUNNEL_RETRIES) {
				retry = true;
			} else {
				pr_warn("native tunnel route=0x%llx rail=0x%x enable failed after %u attempts: %d\n",
					rail->key.route, rail->rail_id,
					attempt, ret);
			}
			goto out;
		}

		pr_debug("enabled tunnel route=0x%llx rail=0x%x out_hop=%d remote_out_hop=%d tx_hop=%d rx_hop=%d\n",
			rail->key.route, rail->rail_id,
			rail->path.local_transmit_path,
			rail->remote_transmit_path,
			rail->path.tx_ring->hop, rail->path.rx_ring->hop);

		/*
		 * Tunnel-enable is the third edge that can complete data-readiness
		 * (alongside local READY sent + remote READY received). If both
		 * READYs already arrived during HELLO retries, neither
		 * mark_local_ready_sent nor mark_remote_ready will fire again —
		 * publish synchronously here so the rail's ib_device appears.
		 */
		mutex_lock(&state->lock);
		if (tbv_rail_data_ready(rail) && !rail->removing) {
			tbv_rail_get_publish(rail);
			mutex_unlock(&state->lock);
			tbv_ibdev_rail_event(state, rail, true);
			tbv_rail_put_publish(rail);
		} else {
			mutex_unlock(&state->lock);
		}
	}

	if (state->enable_tunnels &&
	    rail->path.state == TBV_PATH_TUNNEL_ENABLED &&
	    !rail->native_ready_sent) {
		attempt = ++rail->native_ready_attempts;
		ret = tbv_native_control_ready_once(state, peer, rail);
		if (ret && tbv_native_control_rail_data_ready(state, rail))
			ret = 0;
		rail->native_last_error = ret;
		if (ret) {
			if (attempt < TBV_NATIVE_READY_RETRIES) {
				retry = true;
			} else {
				pr_warn("native READY route=0x%llx rail=0x%x failed after %u attempts: %d\n",
					rail->key.route, rail->rail_id,
					attempt, ret);
			}
			goto out;
		}
		rail->native_ready_sent = true;

		/*
		 * We initiated the READY exchange: ready_once already marked the
		 * remote ready (its READY_ACK carried their state), but that hook
		 * fired before we set native_ready_sent above, so it saw
		 * data_ready=false. Re-check now that all three edges
		 * (tunnel_enabled, ready_sent, remote_ready) are in place and
		 * publish if appropriate. The wire-handler path goes through
		 * mark_local_ready_sent which has the publish baked in; this is
		 * the work-function equivalent.
		 */
		mutex_lock(&state->lock);
		if (tbv_rail_data_ready(rail) && !rail->removing) {
			tbv_rail_get_publish(rail);
			mutex_unlock(&state->lock);
			tbv_ibdev_rail_event(state, rail, true);
			tbv_rail_put_publish(rail);
		} else {
			mutex_unlock(&state->lock);
		}
	}

	if (tbv_rail_data_ready(rail)) {
		bool query;

		mutex_lock(&state->lock);
		query = !peer->host_info_queried;
		peer->host_info_queried = true;
		mutex_unlock(&state->lock);
		ret = 0;
		for (attempt = 0; query && attempt < TBV_NATIVE_HOST_INFO_TRIES;
		     attempt++) {
			ret = tbv_native_control_query_host_info(state, peer,
								 true);
			if (!ret || ret == -EOPNOTSUPP || ret == -ENODEV)
				break;
		}
		/* A link flap is not an answer: ask on the next run. */
		if (query && ret && ret != -EOPNOTSUPP && ret != -ENODEV &&
		    ret != -ETIMEDOUT) {
			mutex_lock(&state->lock);
			peer->host_info_queried = false;
			mutex_unlock(&state->lock);
		}
	}

	if (tbv_rail_data_ready(rail) && tbv_control_required(peer)) {
		if (tbv_control_ready(peer)) {
			rail->native_last_error = 0;
			goto out;
		}
		attempt = ++rail->native_control_attempts;
		ret = tbv_control_setup(peer);
		if (ret && tbv_control_ready(peer))
			ret = 0;
		rail->native_last_error = ret;
		if (ret) {
			if (attempt < TBV_NATIVE_TUNNEL_RETRIES)
				retry = true;
			else
				pr_warn("native descriptor control peer=%u failed after %u attempts: %d\n",
					peer->peer_id, attempt, ret);
		}
	}
out:
	if (retry) {
		mutex_lock(&state->lock);
		if (!READ_ONCE(rail->native_work_stop))
			schedule_delayed_work(&rail->native_work,
					      msecs_to_jiffies(TBV_NATIVE_HELLO_RETRY_DELAY_MS));
		mutex_unlock(&state->lock);
	}
}

int tbv_native_control_start(struct tbv_state *state)
{
	int ret;

#ifdef TB_PROTOCOL_HANDLER_HAS_XDOMAIN
	state->native_control_source_aware = true;
	ret = tbv_native_control_xdomain_start(state);
#else
	state->native_control_source_aware = false;
	ret = tbv_native_control_legacy_start(state);
#endif
	if (!ret)
		state->native_control_registered = true;
	return ret;
}

void tbv_native_control_stop(struct tbv_state *state)
{
#ifdef TB_PROTOCOL_HANDLER_HAS_XDOMAIN
	tbv_native_control_xdomain_stop();
#else
	tbv_native_control_legacy_stop();
#endif
	if (state) {
		state->native_control_registered = false;
		state->native_control_source_aware = false;
	}
}

const char *tbv_native_control_mode_name(const struct tbv_state *state)
{
	if (!state || !state->native_control_registered)
		return "off";

	return state->native_control_source_aware ? "source_aware" : "legacy";
}
