/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TBV_ROUTE_H
#define TBV_ROUTE_H

/*
 * Multi-hop RDMA over USB4 links (route.c, relay.c).
 *
 * Every host has a 16-bit node id (route_node_id, else derived from its
 * per-boot host id). Over each link whose remote end set
 * TBV_NATIVE_WIRE_CAP_MULTIHOP, hosts exchange distance-vector
 * advertisements (TBV_NATIVE_DATA_OP_ROUTE control frames): one per known
 * host, with its node, hop count, bottleneck bandwidth and GIDs. The
 * routing table (RIB) keeps what each neighbour host says about each host;
 * the best entry per host (fewest hops, then most bandwidth) goes into the
 * forwarding table (FIB), which the relay reads under RCU.
 *
 * A QP whose destination host has no direct link, or that a test rule
 * sends through a given neighbour, is bound at INIT->RTR to the links of
 * the next hop and tags every frame it sends with a routed header
 * (destination node, source node, hop limit). Relays forward routed
 * frames to the next hop without terminating the QP, so PSNs, ACKs,
 * retransmits and RNR stay end to end.
 */

#include <linux/atomic.h>
#include <linux/list.h>
#include <linux/rcupdate.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "../proto/native_data.h"

struct dentry;
struct seq_file;
struct tbv_path;
struct tbv_rail;
struct tbv_state;

/* Longest route a QP may use: a relay drops frames with no hops left. */
#define TBV_ROUTE_MAX_HOPS 7u
/* Paths one FIB entry may spread relayed frames over. */
#define TBV_FIB_MAX_PATHS 16u
#define TBV_ROUTE_MAX_FORCE 8u
#define TBV_ROUTE_MAX_WITHDRAWN 16u

/* What one neighbour host says about one host (state->lock). */
struct tbv_route_entry {
	struct list_head node;
	u8 host[16];
	u8 via[16];
	u16 node_id;
	u8 hops;
	u8 flags;
	u32 bw_mbps;
	unsigned long expires;
	u16 gid_count;
	u8 gids[TBV_NATIVE_ROUTE_MAX_GIDS][16];
};

struct tbv_fib_entry {
	u16 node_id;
	u16 via_node;
	u8 hops;
	u8 host[16];
	u8 via[16];
	u32 bw_mbps;
	u32 npaths;
	/* Data-ready multi-hop rails to @via; each holds a rail reference. */
	struct tbv_path *paths[TBV_FIB_MAX_PATHS];
};

struct tbv_fib {
	struct rcu_head rcu;
	u32 count;
	struct tbv_fib_entry e[];
};

/* Test rule: QPs to node @dst go through neighbour node @via. */
struct tbv_route_force {
	u16 dst;
	u16 via;
};

struct tbv_route_withdrawn {
	u8 host[16];
	u16 node_id;
	unsigned long until;
};

struct tbv_route_state {
	struct tbv_state *state;
	u16 node_id;
	bool stopping;
	/* RIB, force rules and withdrawn hosts: state->lock. */
	struct list_head rib;
	struct tbv_route_force force[TBV_ROUTE_MAX_FORCE];
	u32 nforce;
	struct tbv_route_withdrawn withdrawn[TBV_ROUTE_MAX_WITHDRAWN];
	/* Written under state->lock, read by relays under RCU. */
	struct tbv_fib __rcu *fib;
	struct delayed_work adv_work;
	struct work_struct rx_work;
	struct work_struct qp_work;
	struct delayed_work watchdog_work;
	/* Counts watchdog_work runs; only that work touches it. */
	u32 watchdog_tick;
	spinlock_t rx_lock;
	struct list_head rx_queue;
	u32 rx_queued;
	atomic_t relay_inflight;
	struct dentry *debugfs_routes;
	struct dentry *debugfs_force;
	atomic64_t adv_tx;
	atomic64_t adv_tx_error;
	atomic64_t adv_rx;
	atomic64_t adv_rx_bad;
	atomic64_t adv_rx_dropped;
	atomic64_t fib_changes;
	atomic64_t node_collisions;
	atomic64_t relay_rx;
	atomic64_t relay_fwd_data;
	atomic64_t relay_fwd_control;
	atomic64_t relay_congested_marked;
	atomic64_t relay_drop_ttl;
	atomic64_t relay_drop_noroute;
	atomic64_t relay_drop_nopath;
	atomic64_t relay_drop_full;
	atomic64_t relay_drop_test;
	atomic64_t relay_drop_error;
	atomic64_t relay_tx_done;
	atomic64_t relay_tx_canceled;
	atomic64_t relay_stall_cancel;
	atomic64_t endpoint_rx;
	atomic64_t endpoint_rx_bad_src;
	atomic64_t qp_route_lost;
};

int tbv_route_init(struct tbv_state *state);
void tbv_route_stop(struct tbv_state *state);
void tbv_route_exit(struct tbv_state *state);
u16 tbv_route_local_node(const struct tbv_state *state);
void tbv_route_debugfs_init(struct tbv_state *state);

/* A rail became data-ready: advertise and rebuild the FIB soon. */
void tbv_route_links_changed(struct tbv_state *state);
/*
 * @rail is going away (rail->removing set) or resets: drop it from the FIB
 * and from relay credit returns before the caller waits for its
 * references. Routes through its neighbour go only once no link to it is
 * left, or by their hold time.
 */
void tbv_route_rail_down(struct tbv_state *state, struct tbv_rail *rail);
/*
 * Whether @rail may carry routed frames now: data-ready, MULTIHOP, and the
 * neighbour's ROUTE frames arrive on it. Caller holds state->lock.
 */
bool tbv_route_rail_heard_locked(const struct tbv_rail *rail);
/* A ROUTE frame arrived on @path (RX completion context). */
void tbv_route_rx_adv(struct tbv_state *state, struct tbv_path *path,
		      const struct tbv_native_data_header *hdr,
		      const void *buf, u32 len);

/* QP routing; the caller holds state->lock. */
bool tbv_route_find_gid_locked(struct tbv_state *state, const u8 gid[16],
			       u8 host[16], u16 *node_id);
u16 tbv_route_host_node_locked(struct tbv_state *state, const u8 host[16]);
int tbv_route_next_hop_locked(struct tbv_state *state, u16 dst,
			      u8 via[16], u16 *via_node, u32 *bw_mbps);
int tbv_route_forced_locked(struct tbv_state *state, u16 dst, u8 via[16],
			    u16 *via_node, u32 *bw_mbps);
bool tbv_route_qp_reachable_locked(struct tbv_state *state, u16 dst,
				   u16 via);
/* Moves routed QPs whose route is gone to ERR (ibdev.c). */
void tbv_ibdev_check_routed_qps(struct tbv_state *state);

/*
 * Relay (relay.c), from RX completion. A routed frame not addressed to
 * this host goes to the next hop, or is dropped. @consumes: the frame took
 * a data credit on @in; the caller returns that credit as for any frame.
 */
void tbv_relay_forward(struct tbv_state *state, struct tbv_path *in,
		       void *buf, u32 len,
		       const struct tbv_native_data_header *hdr,
		       bool consumes);
void tbv_relay_arm_watchdog(struct tbv_state *state);
void tbv_relay_watchdog_work(struct work_struct *work);

#endif
