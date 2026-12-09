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
 *
 * Exclusive links: a link set exclusive carries only traffic between the
 * two hosts at its ends. Direct QPs between them stripe over it as over
 * any link; nothing transits it. On its rails a host sends only its own
 * advertisement (with TBV_NATIVE_ROUTE_F_EXCLUSIVE when this end set it),
 * and from them it takes only the neighbour's own. A neighbour is a
 * transit hop only while one of its normal links was heard within
 * TBV_ROUTE_HOLD_MS; the FIB, the next hop and the advertisements use the
 * best route through such a hop, so a host behind an exclusive link is
 * reached the long way round when there is one, and is advertised as
 * unreachable when there is none. The direct entry of a neighbour reached
 * only over exclusive links still gives its node id and GIDs. The FIB
 * never lists an exclusive rail, so no host learns a transit route over
 * one, and a QP to a host behind one finds no route at once. Routed QPs
 * bind to, and send every frame over, rails that carry routes only. As a
 * last check, the relay refuses any frame that comes in on an exclusive
 * rail and does not go between the two hosts (relay_drop_exclusive, and
 * per rail relay_exclusive_refused) and its pick skips exclusive rails,
 * and a routed frame for this host that comes in on one from a third host
 * is dropped (endpoint_drop_exclusive). Either end setting it keeps
 * transit off, against a neighbour that ignores it too: the other end
 * learns it from the flag. Set it at both ends all the same: each end
 * knows only its own names.
 *
 * Links are named two ways. By port: the PCI address of the local NHI
 * (USB4 host interface) and the XDomain route of the remote host from that
 * NHI's host router, in hex as in the thunderbolt device names
 * (/sys/bus/thunderbolt/devices/<domain>-<route>): "0000:67:00.0/1" is the
 * host on port 1 of the router of NHI 0000:67:00.0; it stays the same
 * while the cable stays in the same port. By host: "host:<uuid>" with the
 * UUID of the remote host router as that device's unique_id shows it (one
 * per remote NHI; Linux builds it from the router's UID, so it should
 * survive reboots and reloads) names every link to it, in whatever port;
 * "host:<uuid>/<NHI PCI address>" only those on one local NHI. Not the
 * domain number (NHI probe order), the peer and rail ids (bring-up order)
 * nor the host id that debugfs shows as remote_host (random per load).
 * Every rail (lane) of a link shares the setting. Set them at load time
 * with route_exclusive=<name>[,<name>...] (the parameter keeps showing
 * that list), and at runtime through debugfs route_exclusive ("add
 * <names>", "del <names>", "set <names>", "clear"; reading it lists the
 * names with the rails each matches, then each rail with its names and
 * state). A change applies at once: the FIB is rebuilt, the neighbours are
 * told, and routed QPs whose next hop is now behind an exclusive link move
 * to ERR, and those bound to a link that turned exclusive to another link
 * to their next hop, or to ERR without one. A name that matches no link is
 * warned about, at once after a change and TBV_ROUTE_EXCL_GRACE_MS after
 * load, then once a minute.
 *
 * Not done: a "soft" mode, where an exclusive link carries transit only
 * when no other path exists, would advertise such routes with a metric
 * penalty in tbv_route_build_advs_locked() instead of as unreachable, keep
 * them in tbv_route_expire_locked(), and let the FIB and the relay check
 * use an exclusive rail for a destination with no normal path.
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
/*
 * How long a route lives after its last advertisement, and a neighbour
 * stays a transit hop after its normal links were last heard (route.c);
 * also how long a routed QP waits for a link to move to (ibdev.c).
 */
#define TBV_ROUTE_HOLD_MS 3500
/* Paths one FIB entry may spread relayed frames over. */
#define TBV_FIB_MAX_PATHS 16u
#define TBV_ROUTE_MAX_FORCE 8u
#define TBV_ROUTE_MAX_WITHDRAWN 16u
#define TBV_ROUTE_MAX_EXCLUSIVE 16u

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

/*
 * A name in route_exclusive (see above): a port, local NHI PCI address and
 * XDomain route (@host false); or a remote host router by @uuid, on any
 * local NHI (@any_nhi) or one. For a rail, all of its names at once.
 */
struct tbv_route_excl_id {
	bool host;
	bool any_nhi;
	u32 pci_domain;
	u8 bus;
	u8 slot;
	u8 func;
	u64 route;
	u8 uuid[16];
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
	/* Exclusive links set here: state->lock. */
	struct tbv_route_excl_id excl[TBV_ROUTE_MAX_EXCLUSIVE];
	u32 nexcl;
	/* When adv_work next checks that each matches a link. */
	unsigned long excl_warn_at;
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
	/*
	 * A neighbour set or cleared TBV_NATIVE_ROUTE_F_EXCLUSIVE on a rail:
	 * rx_work or adv_work applies it (expiry, FIB, QP check), whether
	 * or not the queue had room for the frame.
	 */
	atomic_t excl_changed;
	/*
	 * The last QP check left a routed QP waiting for a link to move to
	 * (tbv_ibdev_check_routed_qps()): adv_work checks again each round.
	 */
	atomic_t qp_rebind_waiting;
	atomic_t relay_inflight;
	struct dentry *debugfs_routes;
	struct dentry *debugfs_force;
	struct dentry *debugfs_exclusive;
	atomic64_t adv_tx;
	atomic64_t adv_tx_error;
	atomic64_t adv_rx;
	atomic64_t adv_rx_bad;
	atomic64_t adv_rx_dropped;
	atomic64_t adv_rx_exclusive_filtered;
	atomic64_t excl_unmatched_warnings;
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
	atomic64_t relay_drop_exclusive;
	atomic64_t relay_tx_done;
	atomic64_t relay_tx_canceled;
	atomic64_t relay_stall_cancel;
	atomic64_t endpoint_rx;
	atomic64_t endpoint_rx_bad_src;
	atomic64_t endpoint_drop_exclusive;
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
 * Whether @rail may carry routed frames now: data-ready, MULTIHOP, the
 * neighbour's ROUTE frames arrive on it, and its link is not exclusive.
 * Caller holds state->lock.
 */
bool tbv_route_rail_heard_locked(const struct tbv_rail *rail);
/*
 * Whether a live rail of @peer's link (data-ready, MULTIHOP, heard) is
 * exclusive. Both ends flag every rail of a link alike, but the
 * neighbour's flag reaches each rail with that rail's own ROUTE frame, so
 * while a link turns exclusive (or back) its rails disagree for up to a
 * round. A rail that is not live keeps whatever it heard last and does not
 * count. Caller holds state->lock.
 */
bool tbv_route_link_exclusive_locked(const struct tbv_peer *peer);
/* Whether either end set @path's link exclusive; any context. */
bool tbv_route_path_exclusive(const struct tbv_path *path);
/* A new rail of @rail->peer: whether its link is set exclusive here. */
void tbv_route_rail_added_locked(struct tbv_state *state,
				 struct tbv_rail *rail);
/*
 * Whether a routed frame for this host from node @src that came in on
 * @path may be taken: not over an exclusive link from a third host. Counts
 * a refusal. RX completion context.
 */
bool tbv_route_local_rx_allowed(struct tbv_state *state,
				const struct tbv_path *path, u16 src);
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
/*
 * Moves routed QPs whose route is gone to ERR, and those on a link that
 * turned exclusive to another link (ibdev.c). True while one waits for a
 * link to move to.
 */
bool tbv_ibdev_check_routed_qps(struct tbv_state *state);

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
