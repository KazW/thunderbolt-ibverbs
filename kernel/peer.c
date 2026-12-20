// SPDX-License-Identifier: GPL-2.0

#define pr_fmt(fmt) "thunderbolt_ibverbs: " fmt

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/moduleparam.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/thunderbolt.h>
#include <linux/wait_bit.h>

#include "../proto/native_wire.h"
#include "tbv.h"
#include "verbs_control.h"

static int native_e2e = TBV_NATIVE_E2E_AUTO;
#ifdef TBV_DEV_PARAMS
module_param(native_e2e, int, 0444);
MODULE_PARM_DESC(native_e2e,
		 "Native Linux data ring E2E mode: -1 auto (Intel<->Intel), 0 off, 1 on");
#endif

static bool tbv_native_e2e_auto_enabled(const struct tbv_peer *peer)
{
	/*
	 * E2E must be on at both ends of a path or at neither. Before HELLO
	 * we do not know the remote NHI vendor, so auto mode starts every
	 * rail with E2E off; once HELLO confirms both ends advertise
	 * TBV_NATIVE_WIRE_CAP_E2E_AUTO (Intel<->Intel), native control
	 * reconfigures the rail's rings to E2E before enabling the tunnel.
	 */
	return false;
}

static bool tbv_native_e2e_enabled(const struct tbv_peer *peer)
{
	if (native_e2e >= 0)
		return native_e2e > 0;

	return tbv_native_e2e_auto_enabled(peer);
}

bool tbv_rail_nhi_is_intel(const struct tbv_rail *rail)
{
	struct device *dev;

	if (!rail)
		return false;
	dev = rail->nhi;
	if (!dev && rail->peer && rail->peer->xd) {
		const struct tb_xdomain *xd = rail->peer->xd;

		if (!READ_ONCE(xd->is_unplugged) && !READ_ONCE(xd->removing) &&
		    xd->tb && xd->tb->nhi)
			dev = xd->tb->nhi->dev;
	}
	if (!dev || !dev_is_pci(dev))
		return false;
	return to_pci_dev(dev)->vendor == PCI_VENDOR_ID_INTEL;
}

bool tbv_rail_native_e2e_defer_rings(const struct tbv_rail *rail)
{
	return native_e2e == TBV_NATIVE_E2E_AUTO &&
	       tbv_rail_nhi_is_intel(rail);
}

bool tbv_rail_native_e2e_advertise(const struct tbv_rail *rail)
{
	return tbv_native_e2e_advertise_auto(native_e2e,
					     tbv_rail_nhi_is_intel(rail));
}

bool tbv_rail_native_e2e_target(const struct tbv_rail *rail, u32 remote_caps)
{
	return tbv_native_e2e_target(native_e2e, tbv_rail_nhi_is_intel(rail),
				     remote_caps);
}

bool tbv_rail_native_e2e_remote_target(const struct tbv_rail *rail,
				       u32 remote_caps, u32 remote_path_flags)
{
	return tbv_native_e2e_remote_target(native_e2e,
					    tbv_rail_nhi_is_intel(rail),
					    remote_caps, remote_path_flags);
}

struct tbv_peer *tbv_peer_get_or_create(struct tbv_state *state,
					struct tb_xdomain *xd)
{
	struct tbv_peer *peer;
	struct tbv_peer *pos;

	peer = kzalloc(sizeof(*peer), GFP_KERNEL);
	if (!peer)
		return ERR_PTR(-ENOMEM);

	refcount_set(&peer->refcnt, 1);
	peer->state = state;
	peer->xd = tb_xdomain_get(xd);
	INIT_LIST_HEAD(&peer->rails);
	mutex_init(&peer->control_lock);
	mutex_init(&peer->dmabuf_control_lock);

	mutex_lock(&state->lock);
	if (xd) {
		list_for_each_entry(pos, &state->peers, node) {
			if (pos->xd != xd)
				continue;

			refcount_inc(&pos->refcnt);
			mutex_unlock(&state->lock);
			tb_xdomain_put(peer->xd);
			kfree(peer);
			pr_debug("peer %u reused refs=%u\n", pos->peer_id,
				 refcount_read(&pos->refcnt));
			return pos;
		}
	}

	ida_init(&peer->rail_ids);
	peer->peer_id = state->next_peer_id++;
	list_add_tail(&peer->node, &state->peers);
	mutex_unlock(&state->lock);

	pr_info("peer %u created backend=native\n", peer->peer_id);
	return peer;
}

void tbv_peer_put(struct tbv_state *state, struct tbv_peer *peer)
{
	bool free_peer;

	if (!peer)
		return;

	mutex_lock(&state->lock);
	free_peer = refcount_dec_and_test(&peer->refcnt);
	if (free_peer) {
		list_del_init(&peer->node);
		/* Its host's MAD senders, if this was the last link to it. */
		if (peer->remote_host_known)
			tbv_ibdev_forget_host_locked(state,
						     peer->remote_host_id);
	}
	mutex_unlock(&state->lock);

	if (!free_peer)
		return;

	if (peer->nr_rails)
		pr_warn("peer %u destroyed with %u live rails\n",
			peer->peer_id, peer->nr_rails);

	pr_info("peer %u destroyed backend=native\n", peer->peer_id);
	ida_destroy(&peer->rail_ids);
	kfree(peer->remote_gids);
	tbv_control_destroy(peer);
	tb_xdomain_put(peer->xd);
	kfree(peer);
}

struct tbv_rail *tbv_peer_add_rail(struct tbv_peer *peer,
				   const struct tbv_rail_key *key,
				   u32 native_lane)
{
	struct tbv_path_config path_cfg;
	struct tbv_rail *rail;
	struct tbv_rail *pos;
	int rail_id;

	rail = kzalloc(sizeof(*rail), GFP_KERNEL);
	if (!rail)
		return ERR_PTR(-ENOMEM);

	rail_id = ida_alloc(&peer->rail_ids, GFP_KERNEL);
	if (rail_id < 0) {
		kfree(rail);
		return ERR_PTR(rail_id);
	}

	rail->key = *key;
	rail->rail_id = rail_id;
	rail->native_lane = native_lane;
	atomic_set(&rail->native_qp_bind_count, 0);
	refcount_set(&rail->refcnt, 1);
	init_completion(&rail->refs_zero);
	rail->active = true;
	rail->remote_transmit_path = -1;
	rail->remote_tx_hop = -1;
	rail->remote_rx_hop = -1;
	rail->native_last_error = 0;
	rail->native_tunnel_attempts = 0;
	rail->native_ready_sent = false;
	rail->native_remote_ready = false;
	tbv_native_control_init_rail(rail, peer);
	tbv_path_default_config(&path_cfg);
	if (tbv_native_e2e_enabled(peer)) {
		/*
		 * E2E is hardware flow control only; it does not retransmit
		 * lost frames. In auto mode AMD NHI uses the software data
		 * credit scheme alone because Strix Halo has reproduced TX
		 * completion wedges with multiple native E2E rings active.
		 */
		path_cfg.tx_flags |= RING_FLAG_E2E;
		path_cfg.rx_flags |= RING_FLAG_E2E;
		path_cfg.e2e = true;
	}
	tbv_path_init(&rail->path, &path_cfg, rail);

	mutex_lock(&peer->state->lock);
	/* Before the rail can carry anything: whether its link is exclusive. */
	tbv_route_rail_added_locked(peer->state, rail);
	list_for_each_entry(pos, &peer->rails, node) {
		int cmp = tbv_rail_key_cmp(key, &pos->key);

		if (!cmp) {
			mutex_unlock(&peer->state->lock);
			ida_free(&peer->rail_ids, rail->rail_id);
			kfree(rail);
			return ERR_PTR(-EEXIST);
		}
		if (cmp < 0) {
			list_add_tail(&rail->node, &pos->node);
			peer->nr_rails++;
			mutex_unlock(&peer->state->lock);
			return rail;
		}
	}

	list_add_tail(&rail->node, &peer->rails);
	peer->nr_rails++;
	mutex_unlock(&peer->state->lock);
	return rail;
}

/* Unlinks @rail from its peer and frees it with its path; refs are zero. */
static void tbv_peer_free_rail(struct tbv_rail *rail)
{
	struct tbv_peer *peer = rail->peer;

	mutex_lock(&peer->state->lock);
	if (!list_empty(&rail->node)) {
		list_del_init(&rail->node);
		if (peer->nr_rails)
			peer->nr_rails--;
	}
	mutex_unlock(&peer->state->lock);

	tbv_path_destroy(&rail->path, peer->xd);
	if (rail->teardown_deferred) {
		/* Its NHI's unbind may wait for this: the path is gone now. */
		mutex_lock(&peer->state->lock);
		list_del_init(&rail->deferred_node);
		mutex_unlock(&peer->state->lock);
	}
	ida_free(&peer->rail_ids, rail->rail_id);
	kfree(rail);
}

/* How long removal waits for a rail's references before handing it off. */
#define TBV_RAIL_REMOVE_WAIT_MS		5000
/* When it stops the rings of a link whose frames do not drain. */
#define TBV_RAIL_REMOVE_ABORT_MS	1000
/* How often a removal that does not hand off warns while it waits. */
#define TBV_RAIL_REMOVE_WARN_MS		10000

/*
 * A removal still waiting for @rail's references @ms after it began:
 * warns with what holds them, as far as it is cheap to count
 * (tbv_ibdev_rail_users()), and @why.
 */
static void tbv_peer_warn_rail_users(struct tbv_rail *rail, unsigned int ms,
				     const char *why)
{
	struct tbv_rail_users users;

	tbv_ibdev_rail_users(rail->peer->state, rail, &users);
	pr_warn("peer %u rail %u: %u references held %u ms after removal (bound QPs %u, data frames in flight %u, DMA-BUF jobs %u, ib_device publications %u, reset works %u); %s\n",
		rail->peer->peer_id, rail->rail_id,
		refcount_read(&rail->refcnt), ms, users.qps, users.frames,
		users.dmabuf_jobs, users.publishes, users.works, why);
}

/*
 * A removal whose references outlived the bounded wait in
 * tbv_peer_remove_rail(). The rail is off peer->rails already, so the link
 * can bind again. Holds a peer reference, so the XDomain the path's tunnel
 * belongs to stays valid. Keeps warning while it waits: a reference that
 * never drops is a driver bug, and the rail cannot be freed under it.
 */
static void tbv_peer_rail_teardown_work(struct work_struct *work)
{
	struct tbv_rail *rail = container_of(work, struct tbv_rail,
					     teardown_work);
	struct tbv_peer *peer = rail->peer;
	struct tbv_state *state = peer->state;
	unsigned int waited = 0;

	while (!wait_for_completion_timeout(&rail->refs_zero, 10 * HZ)) {
		waited += 10;
		tbv_peer_warn_rail_users(rail,
					 TBV_RAIL_REMOVE_WAIT_MS + waited * 1000,
					 "still finishing it in the background");
		tbv_ibdev_release_rail_qps(state, rail);
		tbv_ibdev_kick_rails(state, true);
	}
	pr_info("peer %u rail %u: late references dropped; freeing the rail\n",
		peer->peer_id, rail->rail_id);
	tbv_peer_free_rail(rail);
	tbv_peer_put(state, peer);
	if (atomic_dec_and_test(&state->deferred_rail_teardowns))
		wake_up_var(&state->deferred_rail_teardowns);
}

/* Whether a removal handed to teardown_work is under way on NHI @nhi. */
static bool tbv_peer_nhi_teardown_pending(struct tbv_state *state,
					  const struct device *nhi)
{
	struct tbv_rail *rail;
	bool pending = false;

	mutex_lock(&state->lock);
	list_for_each_entry(rail, &state->deferred_rails, deferred_node) {
		if (rail->nhi == nhi) {
			pending = true;
			break;
		}
	}
	mutex_unlock(&state->lock);
	return pending;
}

/*
 * The driver of NHI @nhi is unbinding, and our services on it are
 * released (the PCI notifier, service.c): waits, without a bound, for the
 * removals of its rails that were handed to teardown_work before, by a
 * cable pull or a service unbind whose references outlived the bounded
 * wait. Their work destroys the path (tb_ring_free(),
 * tb_xdomain_disable_paths()), which must happen before nhi_remove()
 * frees the domain and unmaps the BAR. The work keeps releasing the
 * rail's QPs and kicking the rails while it waits, and the removal
 * stopped the rings before handing off; a reference that never drops
 * holds the unbind here, with a warning every 10 s, instead of a
 * use-after-free later.
 */
void tbv_peer_wait_nhi_teardowns(struct tbv_state *state,
				 const struct device *nhi)
{
	unsigned int waited_ms = 0;

	while (tbv_peer_nhi_teardown_pending(state, nhi)) {
		msleep(100);
		waited_ms += 100;
		if (!(waited_ms % 10000))
			pr_warn("NHI %s: unbind waiting %u s for rail removals that still have references\n",
				dev_name(nhi), waited_ms / 1000);
	}
}

/* Module exit: deferred rail removals reference the module's code. */
void tbv_peer_wait_rail_teardowns(struct tbv_state *state)
{
	while (!wait_var_event_timeout(&state->deferred_rail_teardowns,
				       !atomic_read(&state->deferred_rail_teardowns),
				       30 * HZ))
		pr_warn("unload waiting for %d rail removals that still have references\n",
			atomic_read(&state->deferred_rail_teardowns));
}

/*
 * Whether a removal still waiting for @rail's references @ms after it
 * began hands the rest to teardown_work (tbv_peer_remove_rail()). Not
 * while the driver of the rail's NHI is unbinding: the work would destroy
 * the path (tb_ring_free(), tb_xdomain_disable_paths()) after
 * nhi_remove() has freed the domain and unmapped the BAR. The removal
 * waits instead, without a bound, holding the unbind. Nothing it waits
 * for may wait on tb->lock while tb->lock waits on it: see
 * tbv_peer_remove_rail().
 */
static bool tbv_peer_remove_hands_off(struct tbv_state *state,
				      const struct tbv_rail *rail,
				      unsigned int ms)
{
	return ms >= TBV_RAIL_REMOVE_WAIT_MS &&
	       !tbv_nhi_is_unbinding(state, rail->nhi);
}

void tbv_peer_remove_rail(struct tbv_rail *rail)
{
	struct tbv_peer *peer;
	struct tbv_state *state;
	unsigned int next_warn = TBV_RAIL_REMOVE_WAIT_MS;
	unsigned long start;
	bool aborted = false;

	if (!rail)
		return;

	peer = rail->peer;
	state = peer->state;

	/*
	 * Mark the rail as removing but leave it on peer->rails. Selectors
	 * (tbv_select_native_data_path_for_qp_locked et al.) all honor
	 * removing=true so no new TX targets pick this rail. Keeping the
	 * rail visible while ib_unregister_device() drains in-flight verbs
	 * callbacks means debugfs, native control, and any other observer
	 * sees a consistent topology snapshot until teardown actually
	 * completes -- there is never a window where a rail "exists but
	 * isn't reachable through peer->rails".
	 */
	mutex_lock(&state->lock);
	rail->removing = true;
	mutex_unlock(&state->lock);
	/* Before the tunnel goes: the remote resets its end at once. */
	tbv_native_control_send_rail_down(rail);
	tbv_control_stop(peer);
	/* Build jobs parked for staging frames: drop them, and their refs. */
	tbv_path_kick_build(&rail->path);

	/*
	 * Tear down the per-rail ib_device (if any) before the path. Any QPs
	 * pinned to this rail hold a rail refcount, so ib_unregister_device's
	 * destroy_qp callbacks must complete before wait_for_completion
	 * (refs_zero) can return. This serializes data-path cleanup with
	 * verbs lifecycle and removes any chance of post_send racing
	 * tbv_path_destroy. User processes with the device open do not hold
	 * this up: the device disassociates them (tbv_disassociate_ucontext).
	 * While its NHI is present the device is kept instead, without a rail
	 * (its port DOWN), and its QPs stay.
	 */
	tbv_dmabuf_disconnect(rail);
	tbv_ibdev_rail_event(state, rail, false);
	/*
	 * QPs of other devices routed to this rail hold refs too, and so do
	 * those of its own device when it is kept: they move to another link
	 * to their host, or wait unbound for one.
	 */
	tbv_ibdev_release_rail_qps(state, rail);
	/* So does the multi-hop forwarding table. */
	tbv_route_rail_down(state, rail);

	tbv_native_control_cancel_rail(rail);
	tbv_rail_put(rail);

	/*
	 * Bounded: removal can run with the Thunderbolt domain lock held (a
	 * cable pull, on kernels that unregister the XDomain under it) or
	 * under the service's device lock (unbind), and a wait without end
	 * there wedges the whole domain. Wake the build work; after a second
	 * stop the rings, whose frames may never complete; after the limit
	 * hand the rest to teardown_work.
	 *
	 * Except while the rail's NHI is unbinding
	 * (tbv_peer_remove_hands_off()): the NHI's MMIO goes once this
	 * returns, so the wait has no bound then, and warns every
	 * TBV_RAIL_REMOVE_WARN_MS. From the PCI notifier it runs under the
	 * NHI's device lock, the bus notifier's rwsem, service_release_lock
	 * and the service's device lock, with no other lock of ours. From a
	 * probe that unwinds because its NHI was marked, it runs under the
	 * service's device lock in the XDomain's state work, which tb_stop()
	 * cancels under tb->lock: but only after the notifier returns, and
	 * the notifier's release waits for that probe
	 * (tbv_service_release_nhi()), so tb->lock is not held by the NHI's
	 * removal while this waits. What holds the references takes none of
	 * those locks: QPs (the passes below move or park them; the device's
	 * own are gone with it), frames (the ring stop completes them), build
	 * jobs (kicked). Native control work, cancelled above, takes tb->lock
	 * to enable a tunnel; it checks the stop under state->lock just
	 * before (tbv_native_control_tunnel_check_locked()), and one already
	 * past that check gets tb->lock, as no tb_stop() holds it yet.
	 */
	start = jiffies;
	while (!wait_for_completion_timeout(&rail->refs_zero,
					    msecs_to_jiffies(100))) {
		unsigned int ms = jiffies_to_msecs(jiffies - start);

		if (tbv_peer_remove_hands_off(state, rail, ms)) {
			pr_err("peer %u rail %u: %u references held %u ms after removal; finishing it in the background\n",
			       peer->peer_id, rail->rail_id,
			       refcount_read(&rail->refcnt), ms);
			mutex_lock(&state->lock);
			if (!list_empty(&rail->node)) {
				list_del_init(&rail->node);
				if (peer->nr_rails)
					peer->nr_rails--;
			}
			refcount_inc(&peer->refcnt);
			rail->teardown_deferred = true;
			list_add_tail(&rail->deferred_node, &state->deferred_rails);
			mutex_unlock(&state->lock);
			atomic_inc(&state->deferred_rail_teardowns);
			INIT_WORK(&rail->teardown_work,
				  tbv_peer_rail_teardown_work);
			queue_work(system_unbound_wq, &rail->teardown_work);
			return;
		}
		if (ms >= next_warn) {
			tbv_peer_warn_rail_users(rail, ms,
						 "its NHI is going away, so waiting for them (the NHI unbind is held until they drop)");
			next_warn = ms + TBV_RAIL_REMOVE_WARN_MS;
		}
		if (!aborted && ms >= TBV_RAIL_REMOVE_ABORT_MS) {
			pr_warn("peer %u rail %u: %u references held %u ms after removal; stopping its rings\n",
				peer->peer_id, rail->rail_id,
				refcount_read(&rail->refcnt), ms);
			tbv_path_abort(&rail->path);
			aborted = true;
		}
		tbv_ibdev_release_rail_qps(state, rail);
		tbv_ibdev_kick_rails(state, aborted);
	}

	/*
	 * All QPs that held a ref on this rail have now been destroyed
	 * (their refs were dropped in tbv_destroy_qp); it is safe to
	 * unlink the rail from peer->rails and free its path.
	 */
	tbv_peer_free_rail(rail);
}

void tbv_rail_put(struct tbv_rail *rail)
{
	if (refcount_dec_and_test(&rail->refcnt))
		complete(&rail->refs_zero);
}
