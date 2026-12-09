// SPDX-License-Identifier: GPL-2.0
/*
 * Relay: forwards routed frames that are not addressed to this host to the
 * next hop, in RX completion, with one copy (RX buffer to a TX staging
 * frame of the outgoing path). The QP is not terminated here: the frame
 * leaves as it came, with one hop less to go. The relay runs from whatever
 * consumes the RX ring (the RX callback or the RX progress worker) and
 * never polls a ring itself.
 *
 * Credits: no relay ever holds one. Each link direction keeps its own data
 * credits (path.c), and a relayed frame's incoming credit is returned when
 * its RX buffer is reposted, right after the copy, as for any frame. On
 * the outgoing path a frame that took a data credit coming in (SEND,
 * WRITE, READ request and response fragments) joins a bounded relay queue
 * of data frames (TBV_RELAY_QUEUE_MAX, and at most half of the path's
 * staging frames, so the path's own QPs keep the rest), where it waits for
 * that path's credit; when the queue is full the frame is dropped
 * (relay_drop_full). Frames that take no credit (ACKs, READ ACKs, receive
 * credits) go out as control frames: the TX pump serves control before
 * data and keeps staging frames in reserve for it, so congested data never
 * starves ACKs; at most TBV_RELAY_CONTROL_MAX of them may be queued per
 * path. The endpoints' RC retransmit recovers every drop.
 *
 * Why this cannot deadlock: a link direction's credits come back as its
 * receiver reposts RX buffers, and no receiver (relay or endpoint) waits
 * for anything before it reposts. So a credit on one link never waits for
 * a credit on another, the wait-for graph has no edges between links, and
 * no cycle can form on any topology (a ring with traffic in all directions
 * included). The cost is that a relay whose outgoing link is slower than
 * its incoming traffic drops instead of slowing the sender. A stall
 * watchdog also drops relayed frames that sit on an outgoing path that has
 * had no credit and no completion for TBV_RELAY_STALL_MS, so stale frames
 * do not tie up staging frames.
 *
 * A reset of an outgoing path (the remote rail went away or restarted,
 * tbv_path_reset()) completes the relayed frames queued or in flight on it
 * with -ENETRESET, counted in relay_tx_canceled: dropped like a full queue,
 * with no credit to give back (their incoming credit was returned at RX,
 * and the reset zeroes the path's own). The routes over the rail are
 * withdrawn when the reset starts, so nothing is relayed onto it meanwhile,
 * and RX on a resetting path drops what arrives.
 *
 * Exclusive links (route.h) carry only frames between the two hosts at
 * their ends. Routing keeps transit off them, so a relay should never see
 * one come in on an exclusive rail; one that does (a neighbour that
 * ignores the setting, a frame in flight when it was set) is dropped and
 * counted in relay_drop_exclusive and on that rail. No FIB lists an
 * exclusive rail, and the pick skips any that one being replaced still
 * lists.
 */

#define pr_fmt(fmt) "thunderbolt_ibverbs: " fmt

#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "tbv.h"

#define TBV_RELAY_WATCHDOG_MS 50
#define TBV_RELAY_STALL_MS 200
/* Relayed data frames one outgoing path may have queued. */
#define TBV_RELAY_QUEUE_MAX 512u
/* Credit-free frames a relay may have queued on one outgoing path. */
#define TBV_RELAY_CONTROL_MAX 512u


/* A relayed frame left @ctx, the outgoing path, or was dropped there. */
static void tbv_relay_tx_done_batch(void *ctx, u32 frames, int status)
{
	struct tbv_path *path = ctx;
	struct tbv_state *state = path->rail->peer->state;
	struct tbv_route_state *rs = state->route;

	atomic_sub(frames, &path->relay_queued);
	if (!rs)
		return;
	if (status)
		atomic64_add(frames, &rs->relay_tx_canceled);
	else
		atomic64_add(frames, &rs->relay_tx_done);
	atomic_sub(frames, &rs->relay_inflight);
}

static void tbv_relay_tx_done(void *ctx, int status)
{
	tbv_relay_tx_done_batch(ctx, 1, status);
}

/*
 * Ready, multi-hop, and not exclusive: no FIB lists an exclusive rail, but
 * one being replaced may still, and the entry's other paths take the frame.
 */
static bool tbv_relay_path_usable(struct tbv_path *path)
{
	struct tbv_rail *rail = path->rail;

	return tbv_rail_data_ready(rail) && !READ_ONCE(rail->removing) &&
	       READ_ONCE(path->multihop) && !tbv_route_path_exclusive(path);
}

/*
 * Picks the outgoing path for a relayed frame. Reorder-tolerant data
 * (block-striped WRITEs, and SEND/SEND_IMM when fragment striping is on)
 * spreads across usable paths by least queued data load; order-sensitive
 * data pins to one path per (dest_qp, src_qp, psn) flow so fragments
 * keep their arrival order; control frames pick the usable path with
 * the fewest queued control frames.
 */
static struct tbv_path *tbv_relay_pick(const struct tbv_fib_entry *fe,
				       const struct tbv_native_data_header *hdr,
				       bool consumes, bool fragment_striping)
{
	u32 start;
	u32 i;
	bool reorder_tolerant;

	if (!fe->npaths)
		return NULL;

	start = (hdr->dest_qp ^ hdr->src_qp ^ hdr->psn) % fe->npaths;

	if (!consumes) {
		struct tbv_path *best = NULL;
		u32 best_queued = U32_MAX;

		for (i = 0; i < fe->npaths; i++) {
			struct tbv_path *out =
				fe->paths[(start + i) % fe->npaths];
			u32 queued;

			if (!tbv_relay_path_usable(out))
				continue;
			queued = READ_ONCE(out->tx_control_queued);
			if (!best || queued < best_queued) {
				best = out;
				best_queued = queued;
				if (!queued)
					break;
			}
		}
		return best;
	}

	reorder_tolerant = (hdr->flags & TBV_NATIVE_DATA_F_BLOCK) ||
			   ((hdr->opcode == TBV_NATIVE_DATA_OP_SEND ||
			     hdr->opcode == TBV_NATIVE_DATA_OP_SEND_IMM) &&
			    fragment_striping);
	if (!reorder_tolerant) {
		for (i = 0; i < fe->npaths; i++) {
			struct tbv_path *out =
				fe->paths[(start + i) % fe->npaths];

			if (tbv_relay_path_usable(out))
				return out;
		}
		return NULL;
	}

	{
		struct tbv_path *best = NULL;
		struct tbv_path *fallback = NULL;
		u32 best_load = U32_MAX;
		u32 fallback_load = U32_MAX;

		for (i = 0; i < fe->npaths; i++) {
			struct tbv_path *out =
				fe->paths[(start + i) % fe->npaths];
			int rq;
			u32 load;

			if (!tbv_relay_path_usable(out))
				continue;
			rq = atomic_read(&out->relay_queued);
			load = (u32)max(0, rq) +
			       READ_ONCE(out->tx_data_queued);
			if (rq < (int)TBV_RELAY_QUEUE_MAX) {
				if (!best || load < best_load) {
					best = out;
					best_load = load;
					if (!load)
						break;
				}
			} else if (!fallback || load < fallback_load) {
				fallback = out;
				fallback_load = load;
			}
		}
		return best ? best : fallback;
	}
}

/*
 * Whether a frame from node @src to the host of @fe (not this host) may
 * have come in over @path: any link that is not exclusive; an exclusive
 * one only when the frame goes back to the neighbour at its far end and
 * comes from that neighbour or this host, so both its ends are the link's
 * two hosts.
 */
static bool tbv_relay_exclusive_allows(const struct tbv_route_state *rs,
				       const struct tbv_fib_entry *fe,
				       const struct tbv_path *path, u16 src)
{
	const struct tbv_peer *peer = path->rail->peer;

	if (!tbv_route_path_exclusive(path))
		return true;
	return peer && !memcmp(fe->host, peer->remote_host_id, 16) &&
	       (src == rs->node_id || src == fe->node_id);
}

/* Under rcu_read_lock(), as for any path a FIB may hold. */
static void tbv_relay_refuse_exclusive(struct tbv_route_state *rs,
				       struct tbv_path *path,
				       const struct tbv_native_data_header *hdr)
{
	atomic64_inc(&rs->relay_drop_exclusive);
	atomic64_inc(&path->relay_exclusive_refused);
	pr_debug_ratelimited("relay: node 0x%04x to 0x%04x may not cross exclusive peer %u rail %u\n",
			     hdr->route_src, hdr->route_dst,
			     path->rail->peer ? path->rail->peer->peer_id :
			     U32_MAX, path->rail->rail_id);
}

#ifdef TBV_DEV_PARAMS
static uint relay_drop_one_in;
module_param(relay_drop_one_in, uint, 0644);
MODULE_PARM_DESC(relay_drop_one_in,
		 "Test only: drop one in N data frames this host relays (0 off)");

/*
 * At random, not every Nth frame: a retransmitted message N frames long
 * would lose the same fragment on every attempt, and no retry recovers.
 */
static bool tbv_relay_test_drop(struct tbv_route_state *rs)
{
	u32 n = READ_ONCE(relay_drop_one_in);

	return n && !get_random_u32_below(n);
}
#else
static bool tbv_relay_test_drop(struct tbv_route_state *rs)
{
	return false;
}
#endif

void tbv_relay_forward(struct tbv_state *state, struct tbv_path *in,
		       void *buf, u32 len,
		       const struct tbv_native_data_header *hdr, bool consumes)
{
	struct tbv_route_state *rs = state->route;
	const struct tbv_fib_entry *fe;
	struct tbv_path *out;
	const struct tbv_fib *fib;
	u8 *p = buf;
	bool congested_marked = false;
	int ret;

	if (!rs)
		return;
	atomic64_inc(&rs->relay_rx);
	if (hdr->hop_limit <= 1) {
		atomic64_inc(&rs->relay_drop_ttl);
		return;
	}

	rcu_read_lock();
	fib = rcu_dereference(rs->fib);
	fe = NULL;
	if (fib) {
		u32 i;

		for (i = 0; i < fib->count; i++)
			if (fib->e[i].node_id == hdr->route_dst) {
				fe = &fib->e[i];
				break;
			}
	}
	if (!fe) {
		rcu_read_unlock();
		atomic64_inc(&rs->relay_drop_noroute);
		pr_debug_ratelimited("relay: no route to node 0x%04x\n",
				     hdr->route_dst);
		return;
	}
	if (!tbv_relay_exclusive_allows(rs, fe, in, hdr->route_src)) {
		tbv_relay_refuse_exclusive(rs, in, hdr);
		rcu_read_unlock();
		return;
	}
	out = tbv_relay_pick(fe, hdr, consumes,
			     state->native_fragment_striping);
	if (!out) {
		rcu_read_unlock();
		atomic64_inc(&rs->relay_drop_nopath);
		return;
	}
	p[TBV_NATIVE_DATA_ROUTED_HOP_OFFSET] = hdr->hop_limit - 1;

	if (!consumes) {
		/* Credit-free: no path sequence on the next hop either. */
		tbv_wire_put_le16(p + TBV_NATIVE_DATA_PATH_SEQ_OFFSET, 0);
		if (READ_ONCE(out->tx_control_queued) >= TBV_RELAY_CONTROL_MAX) {
			rcu_read_unlock();
			atomic64_inc(&rs->relay_drop_full);
			return;
		}
		ret = tbv_path_send(out, buf, len, TBV_PATH_SEND_CONTROL, NULL,
				    NULL);
		rcu_read_unlock();
		if (ret)
			atomic64_inc(&rs->relay_drop_error);
		else
			atomic64_inc(&rs->relay_fwd_control);
		return;
	}

	if (tbv_relay_test_drop(rs)) {
		rcu_read_unlock();
		atomic64_inc(&rs->relay_drop_test);
		return;
	}
	atomic_inc(&rs->relay_inflight);
	ret = tbv_path_relay_send(out, buf, len, TBV_RELAY_QUEUE_MAX,
				  tbv_relay_tx_done, tbv_relay_tx_done_batch,
				  &congested_marked);
	rcu_read_unlock();
	if (ret) {
		atomic_dec(&rs->relay_inflight);
		if (ret == -ENOMEM)
			atomic64_inc(&rs->relay_drop_full);
		else
			atomic64_inc(&rs->relay_drop_error);
		return;
	}
	if (congested_marked)
		atomic64_inc(&rs->relay_congested_marked);
	atomic64_inc(&rs->relay_fwd_data);
	tbv_relay_arm_watchdog(state);
}

void tbv_relay_arm_watchdog(struct tbv_state *state)
{
	struct tbv_route_state *rs = state->route;

	if (!rs || READ_ONCE(rs->stopping) ||
	    delayed_work_pending(&rs->watchdog_work))
		return;
	queue_delayed_work(state->workqueue, &rs->watchdog_work,
			   msecs_to_jiffies(TBV_RELAY_WATCHDOG_MS));
}

/*
 * A path stalls when it has data queued, no credit, and sent nothing since
 * the last tick. After TBV_RELAY_STALL_MS of that, its queued relayed
 * frames are dropped; its own QPs' frames stay. A path that serves several
 * FIB destinations is checked once per tick (@tick), not once per
 * destination, or its stall would be counted too fast.
 */
static void tbv_relay_check_path(struct tbv_route_state *rs,
				 struct tbv_path *path, u32 tick)
{
	s64 done = atomic64_read(&path->data_tx_completed);
	unsigned long flags;
	bool stalled;
	u32 n;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->relay_check_tick == tick) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return;
	}
	path->relay_check_tick = tick;
	stalled = atomic_read(&path->relay_queued) && path->tx_data_queued &&
		  !path->tx_remote_data_credits &&
		  done == path->relay_progress_mark;
	path->relay_progress_mark = done;
	if (!stalled)
		path->relay_stall_ticks = 0;
	else
		path->relay_stall_ticks++;
	stalled = path->relay_stall_ticks * TBV_RELAY_WATCHDOG_MS >=
		  TBV_RELAY_STALL_MS;
	if (stalled)
		path->relay_stall_ticks = 0;
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (!stalled)
		return;
	n = tbv_path_cancel_queued_done_fn(path, tbv_relay_tx_done);
	if (n) {
		atomic64_add(n, &rs->relay_stall_cancel);
		pr_warn_ratelimited("relay: peer %u rail %u stalled for %u ms; dropped %u relayed frame(s)\n",
				    path->rail->peer->peer_id,
				    path->rail->rail_id, TBV_RELAY_STALL_MS, n);
	}
}

void tbv_relay_watchdog_work(struct work_struct *work)
{
	struct tbv_route_state *rs = container_of(to_delayed_work(work),
						  struct tbv_route_state,
						  watchdog_work);
	const struct tbv_fib *fib;
	u32 tick;
	u32 i;
	u32 j;

	if (READ_ONCE(rs->stopping))
		return;
	/* Never 0, which a path that was never checked holds. */
	tick = ++rs->watchdog_tick ?: ++rs->watchdog_tick;
	rcu_read_lock();
	fib = rcu_dereference(rs->fib);
	for (i = 0; fib && i < fib->count; i++)
		for (j = 0; j < fib->e[i].npaths; j++)
			tbv_relay_check_path(rs, fib->e[i].paths[j], tick);
	rcu_read_unlock();
	if (atomic_read(&rs->relay_inflight))
		queue_delayed_work(rs->state->workqueue, &rs->watchdog_work,
				   msecs_to_jiffies(TBV_RELAY_WATCHDOG_MS));
}
