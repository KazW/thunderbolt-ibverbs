/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TBV_H
#define TBV_H

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/idr.h>
#include <linux/if.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/notifier.h>
#include <linux/refcount.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/thunderbolt.h>
#include <linux/types.h>
#include <linux/uuid.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>

#include "counters.h"
#include "proto/config.h"

#define TBV_DRV_NAME "thunderbolt_ibverbs"
#define TBV_NATIVE_PROTOCOL_KEY "tbverbs"
#define TBV_NATIVE_MAX_LANES 4
/* Rails one QP may spread data over: those of every link to its host. */
#define TBV_NATIVE_MAX_DATA_PATHS (2 * TBV_NATIVE_MAX_LANES)
/*
 * Path sequence numbers remembered as counted lost (struct tbv_path
 * rx_data_seq_lost): a power of two dividing the 15-bit sequence space, at
 * least the RX ring size and so more than its credit window.
 */
#define TBV_RX_SEQ_LOST_BITS 1024
#define TBV_DATA_PDF_FRAME_START 1
#define TBV_DATA_PDF_FRAME_END 3
#define TBV_NATIVE_PRTCID 1
#define TBV_NATIVE_PRTCVERS 1
#define TBV_NATIVE_PRTCREVS 0

static inline bool tbv_dma_device_ready(const struct device *dev)
{
	if (!dev)
		return false;

	/*
	 * A Thunderbolt core reprobe can briefly expose ring DMA devices whose
	 * IOMMU group is attached before dev->iommu is populated. Calling
	 * dma_map_* in that window reaches iommu_get_dma_domain() and oopses.
	 * Treat it as probe deferral; direct-DMA systems have no iommu_group and
	 * still pass this check.
	 */
	return !dev->iommu_group || dev->iommu;
}

struct tb_property_dir;
struct seq_file;

enum tbv_path_state {
	TBV_PATH_NEW,
	TBV_PATH_RING_ALLOCATED,
	TBV_PATH_RING_STARTED,
	TBV_PATH_TUNNEL_ENABLED,
	TBV_PATH_STOPPED,
};

struct tbv_config {
	u32 lanes_min;
	u32 lanes_max;
	bool lanes_auto;
};

struct tbv_rail_key {
	u64 route;
	u32 local_adapter;
	u32 remote_adapter;
	u32 path_id;
};

struct tbv_path_config {
	u32 tx_ring_size;
	u32 rx_ring_size;
	u32 tx_flags;
	u32 rx_flags;
	int tx_hop;
	int rx_hop;
	int transmit_path;
	int receive_path;
	u16 sof_mask;
	u16 eof_mask;
	bool e2e;
};

typedef void (*tbv_path_tx_done_fn)(void *ctx, int status);
typedef void (*tbv_path_tx_done_batch_fn)(void *ctx, u32 frames, int status);

struct tbv_path;
struct tbv_tx_packet;

struct tbv_data_frame {
	struct ring_frame frame;
	struct tbv_path *path;
	struct list_head node;
	void *buf;
	dma_addr_t dma;
	struct tbv_tx_packet *packet;
	tbv_path_tx_done_fn done;
	tbv_path_tx_done_batch_fn done_batch;
	void *done_ctx;
	void *owner_ctx;
	u32 len;
	u32 start_credit_group_frames;
	u8 sof;
	u8 eof;
	bool tx;
	bool queued;
	bool inflight;
};

struct tbv_ring_ops {
	struct tb_ring *(*alloc_tx)(struct tb_nhi *nhi, int hop, int size,
				    unsigned int flags);
	struct tb_ring *(*alloc_rx)(struct tb_nhi *nhi, int hop, int size,
				    unsigned int flags, int e2e_tx_hop,
				    u16 sof_mask, u16 eof_mask,
				    void (*start_poll)(void *), void *poll_data);
	void (*free)(struct tb_ring *ring);
	void (*start)(struct tb_ring *ring);
	void (*stop)(struct tb_ring *ring);
	int (*tx)(struct tb_ring *ring, struct ring_frame *frame);
	int (*rx)(struct tb_ring *ring, struct ring_frame *frame);
	struct ring_frame *(*poll)(struct tb_ring *ring);
	struct device *(*dma_device)(struct tb_ring *ring);
};

extern const struct tbv_ring_ops tbv_hw_ring_ops;

struct tbv_state;

#ifdef TBV_LOOPBACK
int tbv_loopback_start(struct tbv_state *state);
void tbv_loopback_stop(struct tbv_state *state);
#else
static inline int tbv_loopback_start(struct tbv_state *state) { return 0; }
static inline void tbv_loopback_stop(struct tbv_state *state) {}
#endif

/*
 * Frame types the per-path counters split frames by: the native data
 * opcodes, with PATH_CREDIT split by kind, a headerless raw-stream chunk,
 * and anything else.
 */
enum tbv_path_frame_type {
	TBV_PATH_FRAME_OTHER = 0,
	/* 1..TBV_NATIVE_DATA_OP_MAX: by opcode (PATH_CREDIT: a credit return) */
	TBV_PATH_FRAME_CREDIT_SYNC = 13,
	TBV_PATH_FRAME_CREDIT_REQUEST = 14,
	TBV_PATH_FRAME_RAW = 15,
	TBV_PATH_FRAME_TYPES = 16,
};

struct tbv_path {
	enum tbv_path_state state;
	struct tbv_path_config cfg;
	struct tbv_rail *rail;
	const struct tbv_ring_ops *ring_ops;
	struct tb_ring *tx_ring;
	struct tb_ring *rx_ring;
	struct tbv_data_frame *tx_frames;
	struct tbv_data_frame *rx_frames;
	struct tbv_tx_packet *tx_control_packets;
	u32 tx_frame_count;
	u32 rx_frame_count;
	u32 tx_control_packet_count;
	u32 tx_control_queued;
	u32 tx_data_queued;
	u32 tx_zcopy_queued;
	u32 tx_claimed;
	u32 tx_free_count;
	u32 tx_data_queue_limit;
	u32 tx_remote_data_credits;
	u32 tx_remote_data_credit_max;
	u32 rx_data_credit_pending;
	/* Native per-path frame sequence (TBV_NATIVE_DATA_PATH_SEQ_*). */
	u16 tx_data_seq;
	u16 rx_data_seq_next;
	bool rx_data_seq_valid;
	/*
	 * Which path sequence numbers of the remote's current incarnation
	 * were counted lost (bit seq % TBV_RX_SEQ_LOST_BITS), so that only
	 * those count as reordered when they come late
	 * (tbv_path_rx_note_seq()). Holds the last TBV_RX_SEQ_LOST_BITS
	 * numbers, more than the credit window; cleared with
	 * rx_data_seq_valid. Written only by RX completion.
	 */
	DECLARE_BITMAP(rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);
	/*
	 * Cumulative credit return (TBV_NATIVE_WIRE_CAP_CREDIT_SYNC at both
	 * ends): rx_credit_total counts the credits this end has returned,
	 * tx_credit_seen the total last heard from the remote receiver.
	 * credit_probe_work asks for the total when the path stays stalled.
	 */
	bool credit_sync;
	bool credit_probe_armed;
	/*
	 * Quarantine: data stayed stalled for want of credits, with no credit
	 * coming back, for TBV_PATH_RX_DEAD_MS. The frames leave but nothing
	 * returns, as when the remote end's RX ring stopped taking frames.
	 * Data selection skips the rail while set; any credit or credit total
	 * heard from the remote clears it. credit_stall_since: when the
	 * current stall without credit began.
	 */
	bool rx_dead;
	unsigned long credit_stall_since;
	u32 rx_credit_total;
	u32 tx_credit_seen;
	s64 credit_probe_mark;
	struct delayed_work credit_probe_work;
	/*
	 * Multi-hop (route.c, relay.c). multihop: the remote end set
	 * TBV_NATIVE_WIRE_CAP_MULTIHOP, so routed and ROUTE frames may go
	 * out here. relay_queued: frames relayed out here that have not left
	 * yet. The other relay_* fields are the stall watchdog's.
	 * route_heard: jiffies of the last ROUTE frame received here (0:
	 * none); routes use the rail only while it is recent, so a link that
	 * carries traffic one way only is left out.
	 * route_exclusive: this host keeps the link to traffic between the
	 * two hosts at its ends (route.c, route_exclusive);
	 * route_exclusive_remote: the neighbour's own ROUTE frames on this
	 * rail say it does. Either keeps transit routes and relayed frames
	 * off the rail; relay_exclusive_refused counts the relayed frames
	 * refused for it. route_transit_heard: as route_heard, but kept across
	 * resets: the neighbour stays a transit hop while one of its links
	 * that is not exclusive was heard within the hold time.
	 * route_peer_node: the neighbour's node id, from its own ROUTE frames
	 * here (0: none yet); routed frames for this host that come in on an
	 * exclusive rail are taken only from it (tbv_route_local_rx_allowed()).
	 */
	bool multihop;
	bool route_exclusive;
	bool route_exclusive_remote;
	u16 route_peer_node;
	unsigned long route_heard;
	unsigned long route_transit_heard;
	atomic64_t relay_exclusive_refused;
	atomic_t relay_queued;
	s64 relay_progress_mark;
	u32 relay_stall_ticks;
	u32 relay_check_tick;
	spinlock_t tx_lock;
	struct list_head tx_free;
	struct list_head tx_control_free;
	struct list_head tx_control_queue;
	struct list_head tx_data_queue;
	struct list_head tx_zcopy_queue;
	struct list_head tx_zcopy_inflight;
	struct delayed_work tx_poll_work;
	spinlock_t rx_progress_lock;
	struct delayed_work rx_progress_work;
	bool rx_progress_use;
	bool rx_progress_enabled;
	struct delayed_work rx_supp_poll_work;
	/*
	 * RX interrupt watchdog (hardware rings): a completed frame at the
	 * same ring tail a whole period apart, with data_rx_completed
	 * (rx_watch_completed a period ago) not moved, means nothing takes
	 * the ring's frames. rx_watch_alias: the tail and a completed frame
	 * matched but frames were taken, so the tail went round the ring.
	 * rx_watch_work_late: a stall, but the ring's work was still pending
	 * (the interrupt ran, the work had not), so no re-arm.
	 */
	struct delayed_work rx_watch_work;
	int rx_watch_tail;
	bool rx_watch_seen;
	u64 rx_watch_completed;
	atomic64_t rx_watch_alias;
	atomic64_t rx_watch_work_late;
	/*
	 * Ring interrupt accounting (debugfs). tx_irq_reaped: TX frames taken
	 * in runs the TX ring's interrupt started; the TX poll's are
	 * tx_poll_completed. rx_poll_reaped: RX frames the poll works took;
	 * the rest of data_rx_completed came from the RX interrupt. *_rearmed:
	 * the watchdogs re-armed the ring's interrupt (tbv_path_tx_irq_watch(),
	 * tbv_path_rx_watch_work()); *_rearm_why counts what was wrong: the
	 * status bit set, the enable bit clear, the vector wrong. Vector and
	 * IRQ number as allocated, to match /proc/interrupts.
	 */
	atomic64_t tx_irq_reaped;
	atomic64_t tx_irq_rearmed;
	atomic64_t tx_irq_rearm_why[3];
	atomic64_t rx_poll_reaped;
	atomic64_t rx_irq_rearmed;
	atomic64_t rx_irq_rearm_why[3];
	u64 tx_irq_watch_irq;
	u64 tx_irq_watch_poll;
	u32 tx_irq_watch_periods;
	int tx_ring_vector;
	int tx_ring_irq;
	int rx_ring_vector;
	int rx_ring_irq;
	/*
	 * TX liveness, checked by the same work: data frames wait on the path
	 * (in the TX ring or queued for it) and the remote took none for
	 * TBV_PATH_TX_STALE_MS (no data credit back, or with E2E no data TX
	 * completion; ../proto/tx_liveness.h). The remote end takes
	 * nothing, as when it reloaded and its end of the path is gone while
	 * this end still looks ready: the path is quarantined (rx_dead) and
	 * the rail reset (tbv_native_control_rail_stale()).
	 */
	u64 tx_watch_mark;
	u32 tx_watch_ticks;
	/*
	 * Blocks of native sends whose frames this path still has to build
	 * (ibdev.c). A work item builds them in order, in parallel with the
	 * other paths, so post_send does not build large sends itself.
	 */
	spinlock_t build_lock;
	struct list_head build_jobs;
	/* Jobs taken off build_jobs and still building, under build_lock. */
	u32 build_active;
	struct delayed_work build_work;
	atomic_t tx_inflight;
	/* Of tx_inflight, the control frames: TX liveness watches data only. */
	atomic_t tx_control_inflight;
	/*
	 * Frame cancellation (tbv_path_cancel_data_match()) against teardown:
	 * tbv_path_destroy() sets tx_cancel_closed under tx_lock, then waits
	 * for tx_cancel_users, the cancellations still using the frames, to
	 * drop to zero before it frees them.
	 */
	bool tx_cancel_closed;
	atomic_t tx_cancel_users;
	atomic64_t data_tx_enqueued;
	atomic64_t data_tx_posted;
	atomic64_t data_tx_completed;
	atomic64_t control_tx_enqueued;
	atomic64_t control_tx_posted;
	atomic64_t control_tx_completed;
	atomic64_t control_tx_queue_max_ms;
	atomic64_t data_tx_credit_stalls;
	atomic64_t data_tx_credit_received;
	atomic64_t data_rx_completed;
	atomic64_t data_rx_canceled;
	atomic64_t data_rx_reset_dropped;
	atomic64_t data_rx_credit_sent;
	atomic64_t data_rx_credit_send_error;
	atomic64_t data_rx_repost_failed;
	/* Frames counted missing from a gap in the path sequence; only goes up. */
	atomic64_t data_rx_lost;
	/*
	 * Frames counted in data_rx_lost that came after all, out of order
	 * (tbv_path_rx_note_seq()). Lost for good: data_rx_lost minus this.
	 */
	atomic64_t data_rx_reordered;
	/*
	 * The path sequence started again from a frame that fit neither as
	 * the next one, a gap within the credit window, nor a frame counted
	 * lost (a remote that reloaded, or a duplicate).
	 */
	atomic64_t data_rx_seq_restart;
	atomic64_t data_rx_crc_error;
	/*
	 * Frames by type (tbv_path_frame_type()): control frames as they
	 * enter the TX ring; every frame RX takes, before any check but those
	 * of the descriptor and of a path reset. A type's loss on a link is its TX count
	 * at one end less its RX count at the other. data_rx_unstamped: frames
	 * of a credit-taking opcode that the sender sent credit-free (no path
	 * sequence number), so they take no sequence and return no credit.
	 */
	atomic64_t control_tx_type[TBV_PATH_FRAME_TYPES];
	atomic64_t rx_type[TBV_PATH_FRAME_TYPES];
	atomic64_t data_rx_unstamped;
	atomic64_t credit_sync_received;
	atomic64_t credit_sync_adopted;
	atomic64_t credit_requests_sent;
	atomic64_t credit_requests_answered;
	atomic64_t credit_requests_ignored;
	atomic64_t credit_tail_lost;
	atomic64_t credit_test_dropped;
	/* Frame bytes, headers included, of every frame this path moved. */
	atomic64_t tx_bytes;
	atomic64_t rx_bytes;
	atomic64_t tx_poll_calls;
	atomic64_t tx_poll_completed;
	atomic64_t rx_supp_poll_calls;
	atomic64_t rx_supp_poll_completed;
	unsigned long rx_supp_poll_until;
	u8 rx_raw_opcode;
	u8 rx_raw_flags;
	u32 rx_raw_dest_qp;
	u32 rx_raw_src_qp;
	u32 rx_raw_psn;
	u32 rx_raw_imm_data;
	u32 rx_raw_rkey;
	u32 rx_raw_done;
	u32 rx_raw_remaining;
	u64 rx_raw_base;
	bool rx_raw_pending;
	bool rx_raw_poisoned;
	bool tx_poll_enabled;
	bool rx_supp_poll_enabled;
	/*
	 * tbv_path_reset() left the tunnel in place (state RING_STARTED):
	 * the next enable reuses it if the remote hop is the same.
	 */
	bool tunnel_kept;
	/*
	 * A local_stale reset kept the tunnel with packets likely stuck in
	 * the hop: the next enable reuses it but never moves it (no
	 * tb_xdomain_disable_paths()/enable_paths()). Cleared once the
	 * tunnel is reused or torn down with the path.
	 */
	bool tunnel_pinned;
	/*
	 * tbv_path_reset() is stopping the rings: TX frames it takes off
	 * complete with -ENETRESET (lost, send again) rather than -ECANCELED.
	 */
	bool tx_reset_cancel;
	/*
	 * Set by tbv_path_reset(), cleared when the remote's ring capacity is
	 * known again (tbv_path_set_remote_rx_capacity()): frames that arrive
	 * meanwhile left the remote's previous incarnation, and their
	 * sequence numbers and credits belong to the old path. They are
	 * dropped unread (data_rx_reset_dropped).
	 */
	bool rx_reset_drop;
	bool tx_scheduling;
	bool tx_build_waiting;
	bool tx_raw_stream_active;
	bool tx_raw_stream_end_seen;
	u32 tx_raw_stream_inflight;
	void *tx_raw_stream_owner;
	int local_transmit_path;
	int local_tx_hop;
	int local_rx_hop;
	int remote_transmit_path;
};

struct tbv_rail {
	struct list_head node;
	struct tbv_peer *peer;
	struct tbv_state *native_work_state;
	struct tbv_rail_key key;
	struct tbv_path path;
	struct delayed_work native_work;
	refcount_t refcnt;
	struct completion refs_zero;
	/* Finishes a removal whose references outlived the bounded wait. */
	struct work_struct teardown_work;
	/*
	 * Such a removal is under way: on state->deferred_rails (under
	 * state->lock) until its path is destroyed, so that an unbind of its
	 * NHI waits for it (tbv_peer_wait_nhi_teardowns()).
	 */
	bool teardown_deferred;
	struct list_head deferred_node;
	/*
	 * The NHI the rail's rings are on, set by the service probe: compared
	 * with the NHIs whose driver is unbinding (tbv_nhi_is_unbinding()),
	 * never dereferenced. NULL without an XDomain.
	 */
	struct device *nhi;
	/*
	 * Path reset (tbv_native_control_reset_work()): the remote end went
	 * away or restarted. resetting (under state->lock) keeps the rail out
	 * of data selection and native control until reset_work has taken the
	 * path back to RING_STARTED. A HELLO that arrives meanwhile is not
	 * answered (reset_hello_seen): the remote asks again, and reset_work
	 * starts native work, which says HELLO itself.
	 */
	struct work_struct reset_work;
	/* tbv_native_control_rail_stale(): decides on a reset under state->lock. */
	struct work_struct stale_work;
	/* Stale resets that repeat, and when the last began, for their backoff. */
	unsigned long stale_reset_jiffies;
	u8 stale_resets;
	bool resetting;
	bool reset_hello_seen;
	u8 reset_reason;
	u32 reset_count;
	/*
	 * Incarnation tags (TBV_NATIVE_WIRE_CAP_RAIL_DOWN): ours, sent in
	 * HELLO and HELLO_ACK, and the one the remote rail last sent. Zero
	 * means none (a peer without the capability).
	 */
	u16 local_tag;
	u16 remote_tag;
	/*
	 * Our first local_tag, which a stale reset does not change, and on a
	 * loop cable back to this host the first_tag of the rail at the
	 * cable's other end, noted when a HELLO of it was applied (zero:
	 * none). Written under state->lock.
	 */
	u16 first_tag;
	u16 loop_twin_tag;
	/* Capabilities of the remote rail's last HELLO or HELLO_ACK. */
	u32 remote_caps;
	/*
	 * Per-rail IB device. Lifecycle managed by tbv_ibdev_rail_event()
	 * (see ibdev.c); written under state->rail_register_lock and
	 * state->lock. NULL means this rail has not yet reached the data-ready
	 * edge (or has been torn down). A device outlives its rail while its
	 * NHI is present, and the next rail of that NHI and lane takes it.
	 */
	struct tbv_ibdev *ibdev;
	atomic_t native_qp_bind_count;
	/*
	 * Diagnostics only (tbv_ibdev_rail_users()): rail references held
	 * by DMA-BUF transfers queued on the rail (tbv_dmabuf_submit() to
	 * the end of its work), and by ib_device publications under way
	 * (tbv_rail_get_publish()).
	 */
	atomic_t dmabuf_jobs;
	atomic_t publishes;
	u32 rail_id;
	u32 link_speed;
	u32 link_width;
	u32 remote_rail_id;
	int remote_transmit_path;
	int remote_tx_hop;
	int remote_rx_hop;
	u32 native_attempts;
	u32 native_tunnel_attempts;
	u32 native_ready_attempts;
	u32 native_control_attempts;
	int native_last_error;
	/*
	 * Physical lane index for native rails (0..TBV_NATIVE_MAX_LANES-1).
	 * Set in tbv_peer_add_rail() from the matched service id and consumed
	 * by tbv_ibdev_rail_name_index(). Don't derive this from rail->key.path_id;
	 * the encoded path_id uses TBV_NATIVE_PRTCID as its low byte for lane 0,
	 * which collides with the (prtcid << 8) | lane scheme used for the
	 * other lanes (both lane 0 and lane 1 would round-trip to "lane 1").
	 */
	u32 native_lane;
	bool active;
	bool removing;
	/* The DMA-BUF engine stopped the data rings (data error, abort or
	 * shutdown); they stay stopped until the connection is recreated. */
	bool rings_stopped;
	/* Why the rings were stopped: 1 abort/data error, 2 interrupted batch. */
	int dmabuf_quarantine_reason;
	struct tbv_dmabuf_cache *dmabuf_cache[2];
	/*
	 * Registration unwinding marker. Set under state->rail_register_lock
	 * when ib_register_device() returns nonzero for this rail. While true
	 * tbv_ibdev_start()'s catchup loop and tbv_ibdev_rail_event() will
	 * skip the rail, breaking the spin loop the failed lane would
	 * otherwise cause.
	 */
	bool ibdev_register_failed;
	/*
	 * Retryable registration blocker. A ready rail can reach verbs
	 * registration before the configured RoCE netdev exists; keep it out of
	 * the catchup loop until a matching netdev notifier event retries it.
	 */
	bool ibdev_register_deferred;
	bool native_negotiated;
	bool native_ready_sent;
	bool native_remote_ready;
	bool native_work_stop;
};

enum tbv_host_info_state {
	TBV_HOST_INFO_UNKNOWN,
	TBV_HOST_INFO_KNOWN,
	/* The peer's build does not answer HOST_INFO. */
	TBV_HOST_INFO_UNSUPPORTED,
};

struct tbv_peer {
	struct list_head node;
	refcount_t refcnt;
	struct tbv_state *state;
	u32 peer_id;
	struct tb_xdomain *xd;
	struct list_head rails;
	struct ida rail_ids;
	/* Serializes XDomain control and tunnel setup transactions per link. */
	struct mutex control_lock;
	/* Control storage lives until the peer is destroyed, and is stopped
	 * before any rail teardown drains verbs/data callbacks. */
	struct mutex dmabuf_control_lock;
	struct tbv_control *dmabuf_control;
	bool dmabuf_control_dead;
	u32 native_qp_rr_rail_id;
	u32 nr_rails;
	/*
	 * Host identity the remote side sent in native control (protected by
	 * state->lock). Peers with the same one are links to the same host,
	 * and a QP may spread data over the rails of all of them.
	 */
	u8 remote_host_id[16];
	bool remote_host_known;
	/*
	 * The remote host's RoCE GIDs from HOST_INFO (state->lock), used to
	 * route a QP to the host that owns its destination GID.
	 */
	u8 (*remote_gids)[16];
	u32 remote_gid_count;
	u8 host_info;
	/* HOST_INFO timeouts in a row; UNSUPPORTED at TRIES. */
	u8 host_info_failures;
	bool host_info_queried;
	/* The host owns more GIDs than it sent: a candidate for any GID. */
	bool host_info_truncated;
	/* When an UNSUPPORTED peer may be asked again, and the next backoff. */
	unsigned long host_info_retry_at;
	unsigned int host_info_backoff_ms;
	/*
	 * The sequence number of the outstanding HOST_INFO request, if
	 * host_info_waiting; written under control_lock, read by the RX
	 * handler to tell its ACK from a late one.
	 */
	u32 host_info_seq;
	bool host_info_waiting;
	/* Descriptor rendezvous replay watermark, protected by state->lock. */
	u64 dmabuf_rx_token;
};

static inline bool tbv_rail_data_ready(const struct tbv_rail *rail)
{
	if (!rail || rail->path.state != TBV_PATH_TUNNEL_ENABLED)
		return false;
	if (!rail->peer)
		return true;
	return rail->native_ready_sent && rail->native_remote_ready;
}

#define TBV_CONFIGURED_LINK_NAME_LEN (TBV_CFG_LINK_NAME_MAX + 1u)

struct tbv_configured_link {
	struct list_head node;
	u32 link_id;
	struct tbv_id_selection app_selection;
	char name[TBV_CONFIGURED_LINK_NAME_LEN];
};

struct tbv_route_state;

/*
 * The sender GID of a MAD this host received straight from a peer host, and
 * that host's ID: where replies to a GID no host lists in HOST_INFO go
 * (state->mad_srcs; tbv_resolve_dest_host_locked() in ibdev.c).
 */
#define TBV_MAD_SRCS 32
struct tbv_mad_src {
	u8 gid[16];
	u8 host[16];
	/* jiffies of the last MAD from @gid. */
	unsigned long seen;
	bool used;
};

/* PCI devices whose driver unbinds at once that tbv_state can mark. */
#define TBV_NHI_UNBINDING_MAX 8

struct tbv_state {
	struct tbv_config cfg;
	/* Multi-hop routing (route.c); set from core init to exit. */
	struct tbv_route_state *route;
	struct mutex lock;
	struct list_head peers;
	struct list_head configured_links;
	u32 next_peer_id;
	u32 configured_link_count;
	struct tb_property_dir *native_dirs[TBV_NATIVE_MAX_LANES];
	u32 native_dir_count;
	struct dentry *debugfs_dir;
	bool allocate_rings;
	bool start_rings;
	bool negotiate_native;
	bool enable_tunnels;
	bool native_data;
	bool native_fragment_striping;
	bool native_write_striping;
	u32 native_write_stripe_min_bytes;
	u32 native_domain_mask;
	bool register_verbs;
	bool services_registered;
	bool verbs_registered;
	bool native_control_registered;
	bool native_control_source_aware;
	u8 native_host_id[16];
	struct workqueue_struct *workqueue;
	struct notifier_block ibdev_netdev_nb;
	atomic_t verbs_ucontexts;
	atomic_t verbs_pds;
	atomic_t verbs_cqs;
	atomic_t verbs_qps;
	atomic_t verbs_mrs;
	atomic_t verbs_recv_wqes;
	TBV_STATE_COUNTERS(TBV_COUNTER_DECL)
	struct xarray verbs_mrs_xa;
	struct xarray verbs_qps_xa;
	/*
	 * Serializes per-rail ib_device registration against teardown.
	 * tbv_ibdev_rail_event() publishes one ib_device per active rail as
	 * its data path comes up; tbv_peer_remove_rail() and module-exit
	 * tear them down. Kept separate from state->lock so the sleeping
	 * ib_(un)register_device path doesn't invert against verbs ops that
	 * take state->lock.
	 */
	struct mutex rail_register_lock;
	struct work_struct ibdev_netdev_retry_work;
	/*
	 * Up-event gate, owned by rail_register_lock. Set to true by
	 * tbv_ibdev_start() before any rising-edge events may publish; cleared
	 * by tbv_ibdev_stop() before draining so no late ready-edge event
	 * sneaks a fresh ib_device past module exit. Down events ignore this
	 * flag so existing devices can always be torn down.
	 */
	bool register_enabled;
	bool ibdev_netdev_nb_registered;
	/*
	 * Every registered ib_device (struct tbv_ibdev in ibdev.c): changed
	 * under rail_register_lock and ibdev_netdev_lock, walked under either.
	 * Unregistration walks it under the first, the netdev notifier under
	 * the second.
	 */
	struct list_head ibdevs;
	/*
	 * The same devices, in the same (registration) order, under
	 * state->lock alone, for the receive path: every MAD this host
	 * receives on a link goes to the GSI QP of the first that can take it
	 * (tbv_mad_ibdev_locked() in ibdev.c). Changed with ibdevs.
	 */
	struct list_head mad_ibdevs;
	/*
	 * The host each recent MAD sender's GID came from, for GIDs no host
	 * lists in HOST_INFO (ibdev.c): one entry per GID, at most
	 * TBV_MAD_SRCS (the one heard from longest ago goes first), none
	 * used after TBV_MAD_SRC_MAX_AGE_MS without a MAD, and a host's
	 * dropped once no link leads to it (tbv_ibdev_forget_host_locked()).
	 * Under state->lock.
	 */
	struct tbv_mad_src mad_srcs[TBV_MAD_SRCS];
	/*
	 * The netdev notifier's lock, taken under RTNL: state->ibdevs changes
	 * and each device's netdev attach and detach once it is listed. Never
	 * held while RTNL or rail_register_lock is taken, so
	 * rail_register_lock > RTNL (ib_register_device()) > ibdev_netdev_lock.
	 */
	struct mutex ibdev_netdev_lock;
	/* Binds QPs waiting without a rail to a link that came up (ibdev.c). */
	struct work_struct ibdev_unpark_work;
	/*
	 * PCI bus notifier (service.c): an NHI's driver unbind unbinds our
	 * services on its XDomains and unregisters the ib_devices of that NHI
	 * (tbv_ibdev_nhi_unbinding()). Registered by tbv_services_start()
	 * before our service driver, whenever services are bound, verbs or
	 * not; removed by tbv_services_stop() after it.
	 */
	struct notifier_block nhi_nb;
	bool nhi_nb_registered;
	/*
	 * Serializes the NHI release's walk over the Thunderbolt bus
	 * (tbv_service_release_nhi(), through our service driver's bus) with
	 * that driver's registration and unregistration, which
	 * services_registered follows under it: a walk never runs beside a
	 * driver being registered or unregistered, and an NHI unbind during
	 * either waits for it and then unbinds every service it bound. Never
	 * taken by a probe or remove: the walk takes each service's device
	 * lock under it, waiting for a probe under way.
	 */
	struct mutex service_release_lock;
	/*
	 * NHIs (PCI devices of the thunderbolt core's driver) whose driver is
	 * unbinding (service.c); no other PCI device takes a slot. Marked at
	 * BUS_NOTIFY_UNBIND_DRIVER (or DEL_DEVICE), before our services on
	 * an NHI are released, and cleared at UNBOUND_DRIVER (or
	 * REMOVED_DEVICE, or a bind of the device again). A probe refuses a
	 * service on a marked NHI (tbv_service_probe_check()): between the
	 * release and the NHI's remove() taking its XDomains down, nothing
	 * else stops it. Compared, never dereferenced. Under
	 * nhi_unbinding_lock, taken with no other lock of ours inside it.
	 */
	spinlock_t nhi_unbinding_lock;
	struct device *nhi_unbinding[TBV_NHI_UNBINDING_MAX];
	/*
	 * Reboot notifier: at restart, halt, power off and kexec, ib_devices
	 * are no longer kept without a link, and the kept ones are
	 * unregistered (ibdev.c). From tbv_ibdev_start() to tbv_ibdev_stop().
	 */
	struct notifier_block ibdev_reboot_nb;
	bool ibdev_reboot_nb_registered;
	/* Rail removals handed to teardown_work, still waiting for refs. */
	atomic_t deferred_rail_teardowns;
	/* The same rails (rail->deferred_node), under state->lock. */
	struct list_head deferred_rails;
};

struct dentry;
struct tbv_service_config {
	u32 native_prtcstns;
	bool allocate_rings;
	bool start_rings;
	bool negotiate_native;
	bool enable_tunnels;
};

struct tb_property_dir;
struct tbv_native_data_header;
struct device;
struct page;
struct tb_ring;
struct tb_xdomain;
typedef int (*tbv_path_next_page_fn)(void *ctx, struct page **page,
				     u32 *page_off, u32 *length,
				     tbv_path_tx_done_fn *done,
				     void **done_ctx);
#define TBV_PATH_SEND_CONTROL	BIT(0)
#define TBV_PATH_SEND_DEFER	BIT(1)
extern const uuid_t tbv_native_service_uuid;

int tbv_config_parse(struct tbv_config *cfg, const char *compat,
		     const char *profile, const char *tbnet, const char *lanes);

int tbv_ibdev_start(struct tbv_state *state, bool register_verbs);
void tbv_ibdev_stop(struct tbv_state *state);
const char *tbv_ibdev_roce_netdev_name(void);
/*
 * Notify the verbs layer that rail's data path has come up (joined=true) or
 * is about to be torn down (joined=false). Safe to call repeatedly; only the
 * rising/falling edge of "ibdev published" causes registration changes.
 *
 * Up events are gated on state->register_enabled (flipped off by
 * tbv_ibdev_stop()). Down events are unconditional so module-exit and rail
 * remove can always undo a published device. Returns 0 on success/no-op, or a
 * negative errno if an up event failed to publish (the rail is then
 * permanently marked failed and will be skipped on retry).
 */
void tbv_ibdev_kick_rails(struct tbv_state *state, bool abort_removing);
void tbv_ibdev_release_rail_qps(struct tbv_state *state,
				struct tbv_rail *rail);
void tbv_ibdev_forget_host_locked(struct tbv_state *state, const u8 host[16]);
int tbv_ibdev_rail_event(struct tbv_state *state, struct tbv_rail *rail,
			 bool joined);
void tbv_ibdev_rx_frame(struct tbv_state *state, struct tbv_path *rx_path,
			const void *data, u32 len);
void tbv_ibdev_rx_native_frame(struct tbv_state *state,
			       struct tbv_path *rx_path,
			       const struct tbv_native_data_header *hdr,
			       const void *payload);
int tbv_services_start(struct tbv_state *state, bool bind_services,
		       const struct tbv_service_config *service_cfg);
void tbv_services_stop(struct tbv_state *state);
void tbv_service_release_nhi(struct tbv_state *state, struct device *nhi);
void tbv_ibdev_nhi_unbinding(struct tbv_state *state, struct device *nhi);
bool tbv_nhi_is_unbinding(struct tbv_state *state, const struct device *nhi);
void tbv_peer_wait_nhi_teardowns(struct tbv_state *state,
				 const struct device *nhi);
int tbv_native_control_start(struct tbv_state *state);
void tbv_native_control_stop(struct tbv_state *state);
const char *tbv_native_control_mode_name(const struct tbv_state *state);
int tbv_native_control_xdomain_start(struct tbv_state *state);
void tbv_native_control_xdomain_stop(void);
int tbv_native_control_legacy_start(struct tbv_state *state);
void tbv_native_control_legacy_stop(void);
int tbv_native_control_handle_packet(struct tbv_state *state,
				     struct tb_xdomain *source_xd,
				     const void *buf, size_t size);
u32 tbv_native_control_local_gids(u8 (*gids)[16], u32 max, bool *truncated);
int tbv_native_control_query_host_info(struct tbv_state *state,
				       struct tbv_peer *peer, bool wait);
void tbv_native_control_init_rail(struct tbv_rail *rail,
				  struct tbv_peer *peer);
void tbv_native_control_queue_rail(struct tbv_state *state,
				   struct tbv_rail *rail);
void tbv_native_control_cancel_rail(struct tbv_rail *rail);

enum tbv_rail_reset_reason {
	TBV_RAIL_RESET_REMOTE_DOWN = 1,
	TBV_RAIL_RESET_REMOTE_RESTART,
	TBV_RAIL_RESET_LOCAL_STALE,
};

const char *tbv_rail_reset_reason_name(u8 reason);
void tbv_native_control_send_rail_down(struct tbv_rail *rail);
void tbv_native_control_rail_stale(struct tbv_rail *rail);
void tbv_rail_key_init(struct tbv_rail_key *key, u64 route,
		       u32 local_adapter, u32 remote_adapter, u32 path_id);
int tbv_rail_key_cmp(const struct tbv_rail_key *a,
		     const struct tbv_rail_key *b);
u32 tbv_rail_key_hash(const struct tbv_rail_key *key);
struct tbv_peer *tbv_peer_get_or_create(struct tbv_state *state,
					struct tb_xdomain *xd);
void tbv_peer_put(struct tbv_state *state, struct tbv_peer *peer);
struct tbv_rail *tbv_peer_add_rail(struct tbv_peer *peer,
				   const struct tbv_rail_key *key,
				   u32 native_lane);
void tbv_peer_remove_rail(struct tbv_rail *rail);
void tbv_rail_put(struct tbv_rail *rail);

/*
 * A rail reference held across a publication of the rail's ib_device
 * (tbv_ibdev_rail_event(joined)), counted for a removal's warnings.
 */
static inline void tbv_rail_get_publish(struct tbv_rail *rail)
{
	refcount_inc(&rail->refcnt);
	atomic_inc(&rail->publishes);
}

static inline void tbv_rail_put_publish(struct tbv_rail *rail)
{
	atomic_dec(&rail->publishes);
	tbv_rail_put(rail);
}

/*
 * What holds a rail's references, as far as it is cheap to count, for the
 * warnings of a removal that waits (tbv_ibdev_rail_users()). The counts
 * are read without the holders' locks: a snapshot. Not counted: frames
 * relayed through the rail, forwarding-table entries (dropped by the
 * removal before it waits), DMA-BUF receive batches and short-lived
 * references taken around a post, a retry or a cancel.
 */
struct tbv_rail_users {
	u32 qps;		/* QPs bound to the rail */
	u32 frames;		/* data frames posted, not completed */
	u32 dmabuf_jobs;	/* DMA-BUF transfers queued on it */
	u32 publishes;		/* ib_device publications under way */
	u32 works;		/* reset and stale works queued or running */
};

void tbv_ibdev_rail_users(struct tbv_state *state, struct tbv_rail *rail,
			  struct tbv_rail_users *users);
void tbv_peer_wait_rail_teardowns(struct tbv_state *state);
bool tbv_rail_nhi_is_intel(const struct tbv_rail *rail);
bool tbv_rail_native_e2e_defer_rings(const struct tbv_rail *rail);
bool tbv_rail_native_e2e_advertise(const struct tbv_rail *rail);
bool tbv_rail_native_e2e_target(const struct tbv_rail *rail, u32 remote_caps);
bool tbv_rail_native_e2e_remote_target(const struct tbv_rail *rail,
				       u32 remote_caps, u32 remote_path_flags);
void tbv_path_default_config(struct tbv_path_config *cfg);
void tbv_path_init_optional_symbols(void);
void tbv_path_exit_optional_symbols(void);
void tbv_path_init(struct tbv_path *path,
		   const struct tbv_path_config *cfg, struct tbv_rail *rail);
const char *tbv_path_state_name(enum tbv_path_state state);
int tbv_path_prepare_deferred_rings(struct tbv_path *path,
				    struct tb_xdomain *xd,
				    int requested_transmit_path);
void tbv_path_apply_e2e_config(struct tbv_path *path, bool enable);
int tbv_path_alloc_rings(struct tbv_path *path, struct tb_xdomain *xd,
			 int requested_transmit_path);
int tbv_path_start_rings(struct tbv_path *path);
int tbv_path_reconfigure_e2e(struct tbv_path *path, struct tb_xdomain *xd,
			     bool enable);
int tbv_path_enable_tunnel(struct tbv_path *path, struct tb_xdomain *xd,
			   int remote_transmit_path);
int tbv_path_disable_tunnel(struct tbv_path *path, struct tb_xdomain *xd);
#ifdef TBV_DEV_PARAMS
extern u32 tbv_path_credit_drop;
#endif
void tbv_path_set_remote_rx_capacity(struct tbv_path *path, u32 rx_ring_size,
				     bool credit_sync);
void tbv_path_add_remote_rx_credits(struct tbv_path *path, u32 credits);
void tbv_path_return_rx_data_credit(struct tbv_path *path, u32 credits);
int tbv_path_relay_send(struct tbv_path *path, const void *data, u32 len,
			u32 max, tbv_path_tx_done_fn done,
			tbv_path_tx_done_batch_fn done_batch,
			bool *congested_marked);
u32 tbv_path_cancel_queued_done_fn(struct tbv_path *path,
				   tbv_path_tx_done_fn done);
int tbv_path_claim_tx_frames(struct tbv_path *path, u32 frames,
			     struct list_head *list);
void tbv_path_release_tx_frames(struct tbv_path *path,
				struct list_head *list);
int tbv_path_enqueue_tx_frames(struct tbv_path *path,
			       struct list_head *list, u32 count,
			       unsigned int flags);
bool tbv_path_arm_build_wake(struct tbv_path *path, u32 needed);
void tbv_path_kick_build(struct tbv_path *path);
int tbv_path_quiesce(struct tbv_path *path);
void tbv_path_abort(struct tbv_path *path);
int tbv_path_reset(struct tbv_path *path);
void tbv_ring_clear_int(struct tb_ring *ring);
void tbv_ibdev_path_build_work(struct work_struct *work);
int tbv_path_send(struct tbv_path *path, const void *data, u32 len,
		  unsigned int flags,
		  tbv_path_tx_done_fn done, void *done_ctx);
int tbv_path_send_owned(struct tbv_path *path, void *data, u32 len,
			unsigned int flags,
			tbv_path_tx_done_fn done, void *done_ctx);
int tbv_path_send_marked_owned(struct tbv_path *path, void *data, u32 len,
			       u8 sof, u8 eof, unsigned int flags,
			       tbv_path_tx_done_fn done, void *done_ctx);
int tbv_path_send_page_stream(struct tbv_path *path,
			      const struct tbv_native_data_header *hdr,
			      u32 total_length, unsigned int flags,
			      tbv_path_tx_done_fn meta_done,
			      void *meta_done_ctx,
			      tbv_path_next_page_fn next, void *next_ctx);
void tbv_path_kick_tx(struct tbv_path *path);
void tbv_path_cancel_data_done_ctx(struct tbv_path *path,
				   tbv_path_tx_done_fn done, void *done_ctx);
void tbv_path_cancel_data_owner_ctx(struct tbv_path *path, void *owner_ctx);
bool tbv_path_tx_busy(struct tbv_path *path);
void tbv_native_rx_progress_debugfs_show(struct seq_file *s);
void tbv_path_destroy(struct tbv_path *path, struct tb_xdomain *xd);

int tbv_native_validate_config(const struct tbv_cfg_link *link);
int tbv_link_activate_config(struct tbv_state *state, const char *name,
			     const struct tbv_cfg_link *cfg);
void tbv_link_deactivate_config(struct tbv_state *state, u32 link_id);
u32 tbv_link_count(struct tbv_state *state);
void tbv_link_debugfs_show(struct seq_file *s, struct tbv_state *state);
int tbv_debugfs_init(struct tbv_state *state);
void tbv_debugfs_exit(struct tbv_state *state);
int tbv_configfs_start(struct tbv_state *state);
void tbv_configfs_stop(struct tbv_state *state);

int tbv_core_init(struct tbv_state *state, const struct tbv_config *cfg);
void tbv_core_exit(struct tbv_state *state);

#include "verbs_dmabuf.h"
#include "route.h"

#endif
