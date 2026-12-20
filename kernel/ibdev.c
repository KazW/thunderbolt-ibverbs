// SPDX-License-Identifier: GPL-2.0

#define pr_fmt(fmt) "thunderbolt_ibverbs: " fmt

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/hashtable.h>
#include <linux/highmem.h>
#include <linux/idr.h>
#include <linux/in6.h>
#include <linux/ip.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mmzone.h>
#include <linux/netdevice.h>
#include <linux/overflow.h>
#include <linux/pci.h>
#include <linux/reboot.h>
#include <linux/refcount.h>
#include <linux/scatterlist.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/thunderbolt.h>
#include <linux/version.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <rdma/ib_cache.h>
#include <rdma/ib_mad.h>
#include <rdma/ib_umem.h>
#include <rdma/ib_user_verbs.h>
#include <rdma/ib_verbs.h>

#include "../proto/native_data.h"
#include "../proto/read_resp.h"
#include "../proto/reliability.h"
#include "tbv.h"
#include "verbs_internal.h"
#include "perf.h"

#define TBV_IBDEV_ABI_VERSION 1
#define TBV_IBDEV_PORTS 1
#define TBV_IBDEV_MAX_QP 256
#define TBV_IBDEV_MAX_QP_WR 1024
#define TBV_IBDEV_MAX_CQ 256
#define TBV_IBDEV_MAX_SGE 32
#define TBV_IBDEV_MAX_READ_CTX 128
#define TBV_IBDEV_MAX_QP_RD_ATOM 64
#define TBV_IBDEV_QPN_MIN 0x900
#define TBV_IBDEV_QPN_MAX 0x00ffffff
#define TBV_IBDEV_PAGE_SIZE_CAP (SZ_4K | SZ_2M | SZ_1G)
#define TBV_PSN_MASK 0x00ffffffu
/*
 * Native SEND receives can observe future PSNs when Thunderbolt paths deliver
 * fragments out of order under load.  The provider advertises
 * TBV_IBDEV_MAX_QP_WR outstanding WRs, so the receive-side reorder window must
 * cover that contract instead of failing legal traffic at an arbitrary smaller
 * depth.
 */
#define TBV_RX_REORDER_MAX_MESSAGES TBV_IBDEV_MAX_QP_WR
#define TBV_RX_REORDER_MAX_BYTES (64u * 1024u * 1024u)
#define TBV_RX_REORDER_MAX_FRAGS TBV_NATIVE_DATA_MAX_FRAGS
/* tbv_rx_message and tbv_rx_reorder_msg count fragments in u16. */
static_assert(TBV_RX_REORDER_MAX_FRAGS <= U16_MAX,
	      "native fragment count overflows the u16 reorder counters");
#define TBV_ACK_HISTORY_SIZE TBV_IBDEV_MAX_QP_WR
#define TBV_REACK_SLOTS 16
#define TBV_IBDEV_GID_TBL_LEN 8
#define TBV_QP_TIMEOUT_DEFAULT_MS 5000
#define TBV_QP_TIMEOUT_WORK_INTERVAL_MS 1000
#define TBV_SEND_MAX_RETRIES 7
/*
 * The least a send's frames may wait to leave before it fails: longer than
 * the path TX liveness check (path.c) takes to reset a path whose remote
 * end takes nothing, which sends them again over other links.
 */
#define TBV_SEND_TX_STUCK_MIN_MS 5000
#define TBV_SEND_RNR_RETRIES_INFINITE ((u8)~0u)
#define TBV_READ_RESP_RETRY_MS 100
#define TBV_READ_RESP_MAX_RETRIES 3
#define TBV_PACE_INIT_WINDOW 256u
#define TBV_PACE_MIN_WINDOW 16u
#define TBV_PACE_MAX_WINDOW 1024u
#define TBV_PACE_SLACK_FRAMES 64u
#define TBV_GSI_QPN 1
#define TBV_GSI_MAD_META_SIZE 40
#define TBV_GSI_MAD_META_SGID_OFF 0
#define TBV_GSI_MAD_META_DGID_OFF 16
#define TBV_GSI_MAD_META_PKEY_OFF 32
static char *roce_netdev;
module_param(roce_netdev, charp, 0444);
MODULE_PARM_DESC(roce_netdev,
		 "Netdev used for RoCE GID metadata, for example br0.lan");

static bool dmabuf_host_credits = true;
#ifdef TBV_DEV_PARAMS
module_param(dmabuf_host_credits, bool, 0444);
MODULE_PARM_DESC(dmabuf_host_credits,
                 "Pre-arm SEND credits for eligible aligned host MRs (default: 1)");
#endif

/*
 * Read-only at runtime: turning it off would not release the devices kept
 * already, and a set callback that unregisters them would run
 * ib_unregister_device(), which waits for ULPs, under the module parameter
 * lock. Set it at load; a reload unregisters every device anyway.
 */
static bool device_keep = true;
module_param(device_keep, bool, 0444);
MODULE_PARM_DESC(device_keep,
		 "Keep an NHI's ib_device registered while the NHI is present when its link goes away; its QPs move to another link to their host. Set at load only (default: 1)");

const char *tbv_ibdev_roce_netdev_name(void)
{
	return roce_netdev;
}

static uint zcopy_min_bytes;
static uint qp_timeout_ms = TBV_QP_TIMEOUT_DEFAULT_MS;
#ifdef TBV_DEV_PARAMS
module_param(zcopy_min_bytes, uint, 0644);
MODULE_PARM_DESC(zcopy_min_bytes,
		 "Minimum native bytes before raw zero-copy streaming is requested; retryable native RC WRITE falls back to framed copies");

module_param(qp_timeout_ms, uint, 0644);
MODULE_PARM_DESC(qp_timeout_ms,
		 "Fallback milliseconds for pending native WRs and partial native receives "
		 "when a QP has no verbs ACK timeout; 0 disables fallback timeout work");
#endif

static void tbv_rx_bad_header_context(const struct tbv_path *rx_path,
				      u32 *peer_id, u32 *rail_id,
				      u32 *path_id, u64 *route)
{
	*peer_id = U32_MAX;
	*rail_id = U32_MAX;
	*path_id = 0;
	*route = 0;
	if (!rx_path || !rx_path->rail)
		return;

	*rail_id = rx_path->rail->rail_id;
	*path_id = rx_path->rail->key.path_id;
	*route = rx_path->rail->key.route;
	if (rx_path->rail->peer)
		*peer_id = rx_path->rail->peer->peer_id;
}

static void tbv_rx_bad_header_note(struct tbv_state *state,
				   struct tbv_path *rx_path,
				   atomic64_t *reason_counter,
				   const char *reason,
				   const struct tbv_native_data_header *hdr,
				   u32 frame_len, int ret)
{
	u32 peer_id;
	u32 rail_id;
	u32 path_id;
	u64 route;

	atomic64_inc(&state->data_rx_bad_header);
	if (reason_counter)
		atomic64_inc(reason_counter);

	tbv_rx_bad_header_context(rx_path, &peer_id, &rail_id, &path_id, &route);
	if (hdr) {
		pr_warn_ratelimited("native RX bad header reason=%s ret=%d frame_len=%u op=%u flags=0x%x len=%u imm=%u psn=%u dst=%u src=%u off=%u peer=%u rail=%u path_id=%u route=0x%llx\n",
				    reason, ret, frame_len, hdr->opcode,
				    hdr->flags, hdr->length, hdr->imm_data,
				    hdr->psn, hdr->dest_qp, hdr->src_qp,
				    hdr->frag_offset, peer_id, rail_id, path_id,
				    (unsigned long long)route);
	} else {
		pr_warn_ratelimited("native RX bad header reason=%s ret=%d frame_len=%u peer=%u rail=%u path_id=%u route=0x%llx\n",
				    reason, ret, frame_len, peer_id, rail_id,
				    path_id, (unsigned long long)route);
	}
}

static void tbv_rx_bad_header_parse_note(struct tbv_state *state,
					 struct tbv_path *rx_path,
					 const void *data, u32 len, int ret)
{
	const tbv_wire_u8 *p = data;
	u32 peer_id;
	u32 rail_id;
	u32 path_id;
	u64 route;
	u32 magic = 0;
	u16 version = 0;
	u16 header_size = 0;
	u8 opcode = 0;
	u8 flags = 0;

	atomic64_inc(&state->data_rx_bad_header);
	atomic64_inc(&state->data_rx_bad_header_parse);

	if (p) {
		if (len >= 4)
			magic = tbv_wire_get_le32(p);
		if (len >= 6)
			version = tbv_wire_get_le16(p + 4);
		if (len >= 8)
			header_size = tbv_wire_get_le16(p + 6);
		if (len >= 9)
			opcode = p[8];
		if (len >= 10)
			flags = p[9];
	}

	tbv_rx_bad_header_context(rx_path, &peer_id, &rail_id, &path_id, &route);
	pr_warn_ratelimited("native RX bad header reason=parse ret=%d frame_len=%u magic=0x%x version=%u hdr_size=%u op=%u flags=0x%x peer=%u rail=%u path_id=%u route=0x%llx\n",
			    ret, len, magic, version, header_size, opcode, flags,
			    peer_id, rail_id, path_id, (unsigned long long)route);
}

struct tbv_ucontext {
	struct ib_ucontext base;
	struct tbv_state *owner;
};

struct tbv_pd {
	struct ib_pd base;
	struct tbv_state *owner;
};

struct tbv_recv_wqe {
	u64 wr_id;
	struct ib_cqe *wr_cqe;
	u64 addr;
	u32 length;
	u32 lkey;
	bool kernel_cqe;
	bool kernel_dma;
};

struct tbv_send_segment {
	struct tbv_mr *mr;
	u64 addr;
	u32 length;
};

struct tbv_read_segment {
	struct tbv_mr *mr;
	u64 addr;
	u32 length;
};

struct tbv_rx_message {
	struct tbv_recv_wqe wqe;
	unsigned long started_jiffies;
	u32 src_qp;
	u32 psn;
	u32 total_len;
	u32 imm_data;
	u32 received;
	u32 delivered;
	u16 frag_count;
	u16 frags_received;
	DECLARE_BITMAP(frag_seen, TBV_RX_REORDER_MAX_FRAGS);
	u32 first_rail_id;
	u32 last_rail_id;
	u64 first_route;
	u64 last_route;
	u32 first_path_id;
	u32 last_path_id;
	u32 last_offset;
	u32 last_len;
	int status;
	bool active;
	bool with_imm;
	bool solicited;
	bool congested;
};

struct tbv_rx_write {
	struct tbv_recv_wqe imm_wqe;
	unsigned long started_jiffies;
	u64 remote_addr;
	u32 src_qp;
	u32 psn;
	u32 rkey;
	u32 imm_data;
	u32 received;
	bool active;
	bool with_imm;
	bool solicited;
	bool congested;
};

struct tbv_rx_reorder_frag {
	struct list_head node;
	u32 offset;
	u32 len;
	u8 data[];
};

enum tbv_rx_reorder_kind {
	TBV_RX_REORDER_SEND,
	TBV_RX_REORDER_WRITE,
	TBV_RX_REORDER_READ_REQ,
	/*
	 * Block-striped WRITE: fragments are placed in the target MR on
	 * arrival; the entry only tracks which arrived and orders completion.
	 */
	TBV_RX_REORDER_BLOCK_WRITE,
};

struct tbv_rx_reorder_msg {
	struct list_head node;
	struct hlist_node hnode;
	struct list_head frags;
	unsigned long first_jiffies;
	enum tbv_rx_reorder_kind kind;
	u64 remote_addr;
	u32 src_qp;
	u32 psn;
	u32 total_len;
	u32 imm_data;
	u32 rkey;
	u32 received;
	u32 buffered_bytes;
	u16 frag_count;
	u16 frags_received;
	DECLARE_BITMAP(frag_seen, TBV_RX_REORDER_MAX_FRAGS);
	bool complete;
	bool with_imm;
	bool solicited;
	bool congested;
	/* BLOCK_WRITE: fragments of a retransmission seen since completion. */
	u32 retry_frags;
	/*
	 * BLOCK_WRITE: tells this entry from a later one for the same PSN to a
	 * handler that placed a fragment without rx_lock and relocks.
	 */
	u64 gen;
	/* BLOCK_WRITE: the last fragment (and so the immediate) has arrived. */
	bool last_seen;
	/* The reset generation this entry was validated in. */
	u32 reset_gen;
};
/* Allocated per message; larger entries leave the slab for order-2 pages. */
static_assert(sizeof(struct tbv_rx_reorder_msg) <= SZ_8K,
	      "native reorder entry no longer fits kmalloc-8k");

struct tbv_ack_history_entry {
	u32 psn;
	int status;
	bool valid;
	bool congested;
};

enum tbv_send_post_reason {
	TBV_SEND_POST_INITIAL,
	TBV_SEND_POST_RETRY_TIMEOUT,
	TBV_SEND_POST_RETRY_RNR,
};

struct tbv_send_ctx;

struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	/*
	 * QP rail binding: a QP is bound to one rail from create to destroy,
	 * or to none while its link went away and its ib_device has none
	 * either (tbv_qp_link_lost_locked()), or to none from create to RTR
	 * when it was created on a device with no bindable link of its own,
	 * kept without one or with its link resetting
	 * (tbv_qp_creates_unbound_locked(); it binds by destination at RTR,
	 * on any device's link). Native non-GSI QPs may be
	 * assigned to any ready rail for the same peer so multi-QP workloads
	 * can use all cables while preserving per-QP FIFO ordering. The
	 * binding changes only on INIT->RTR, to a link to the destination host
	 * (tbv_modify_qp()), and when its link goes away: to another link to
	 * the same host, or to its device's link or none after the QP is in
	 * ERR, or to none until a link to its host is back
	 * (tbv_ibdev_release_rail_qps()).
	 */
	struct tbv_rail *rail;
	/*
	 * The host of the last link the QP was bound to, kept when it is
	 * unbound: without a rail its frames take, and its cancels search,
	 * the links to that host (tbv_collect_qp_paths_locked()). Written
	 * with tqp->rail, read under state->lock.
	 */
	u8 last_host[16];
	bool last_host_known;
	spinlock_t lock;
	struct mutex rx_lock;
	/*
	 * Serializes SEND_ACK handling. ACKs for consecutive PSNs can arrive
	 * on different rails at once; without it, two handlers could complete
	 * their drained sends concurrently and report them out of order.
	 */
	struct mutex ack_lock;
	struct mutex post_lock;
	/*
	 * Held by a flush to ERR (tbv_qp_flush_error), so a move to RESET
	 * waits for one that is running before the QP can be used again.
	 */
	struct mutex flush_mutex;
	bool dmabuf_draining;
	wait_queue_head_t credit_wait;
	wait_queue_head_t refs_wait;
	refcount_t refs;
	struct completion refs_zero;
	struct list_head pending_sends;
	struct list_head pending_reads;
	u32 reads_inflight;
	/*
	 * Every posted SEND, WRITE and READ, in posting (PSN) order, until
	 * its work completion is reported (tbv_qp_sq_release()). Under lock.
	 * sq_releasing: one caller reports at a time, so the WCs reach the
	 * CQ in this order. sq_flushing: an error WC was reported; every
	 * later one is a flush error until the QP is reset. A request keeps
	 * its send queue slot (sendq_count) until its WC is reported, so at
	 * most max_send_wr requests are posted or waiting to be reported.
	 */
	struct list_head sq_order;
	bool sq_releasing;
	bool sq_flushing;
	/*
	 * Bumped, under lock, by every move to RESET. An error decision
	 * carries the generation it was made in (tbv_qp_reset_gen), and one
	 * made before a reset does nothing to the QP after it: no move to
	 * ERR, no flush. error_gen: the generation error_work acts for.
	 */
	u32 reset_gen;
	u32 error_gen;
	/*
	 * READ requests to dispatch again from timeout_work: a path reset
	 * lost them, or their path had no free TX frame.
	 */
	bool reads_redispatch;
	/*
	 * SENDs and WRITEs posted behind a READ request that waits for a TX
	 * frame, in PSN order: posted once no such READ is ahead of them, so
	 * they cannot pass it (tbv_qp_release_held_sends()). Under lock.
	 */
	struct list_head held_sends;
	bool held_releasing;
	struct list_head pending_read_resps;
	struct work_struct error_work;
	/*
	 * Flushes the receive queue of a QP a post_recv found in ERR, for
	 * reset generation recv_flush_gen (tbv_qp_queue_recv_flush).
	 */
	struct work_struct recv_flush_work;
	u32 recv_flush_gen;
	struct delayed_work timeout_work;
	struct ib_qp_init_attr init_attr;
	struct ib_qp_attr attr;
	struct tbv_recv_wqe *recvq;
	enum ib_qp_state state;
	enum ib_qp_type type;
	u32 recvq_size;
	u32 recv_head;
	u32 recv_tail;
	u32 recv_count;
	/* Receive WQEs ever removed; identifies a peeked head for credits. */
	u64 recv_popped;
	u32 recv_credits_advertised;
	u32 remote_recv_credits;
	u32 early_remote_recv_credit_src_qp;
	u32 sendq_count;
	u32 send_psn;
	u32 rx_expected_psn;
	u32 rx_rnr_psn;
	u32 rx_rnr_src_qp;
	u32 rx_rnr_frag_offset;
	u64 rx_rnr_remote_addr;
	struct tbv_rx_message rx_msg;
	struct tbv_rx_write rx_write;
	struct list_head rx_reorder;
	/* The rx_reorder entries by PSN, so a fragment finds its own fast. */
	DECLARE_HASHTABLE(rx_reorder_hash, 8);
	/* Generation of the next block-write reorder entry (rx_lock). */
	u64 rx_block_gen;
	struct tbv_ack_history_entry ack_history[TBV_ACK_HISTORY_SIZE];
	/*
	 * Duplicate messages ACKed again, by PSN modulo TBV_REACK_SLOTS: when
	 * first (ktime ns, 0: none), whether that first ACK was for the last
	 * fragment, and whether the second ACK went too, so a message sent
	 * again is ACKed again at most twice per TBV_REACK_GAP_NS, not once
	 * per fragment, even when the fragments of several messages sent
	 * again interleave (rx_lock).
	 */
	struct {
		u64 ns;
		u32 psn;
		bool first_last;
		bool second;
	} reack[TBV_REACK_SLOTS];
	u32 rx_reorder_count;
	u32 rx_reorder_bytes;
	bool qpn_allocated;
	bool rail_binding_counted;
	bool dest_qp_known;
	bool ack_timeout_set;
	bool early_remote_recv_credit_src_known;
	bool rx_rnr_active;
	bool closing;
	bool timeout_work_armed;
	/*
	 * Destroy state, under lock. destroy_failed: tbv_destroy_qp() timed
	 * out waiting for references, and the RDMA core, when a process
	 * exits, keeps the QP's memory but never calls destroy again: the QP
	 * would hold its rail binding for good. tbv_qp_reap() finishes such a
	 * destroy once the references have drained; destroyed: finished.
	 */
	bool destroying;
	bool destroy_failed;
	bool destroyed;
	/*
	 * Multi-hop (route.h): set at INIT->RTR when the QP reaches its
	 * destination node through neighbour route_via; every frame it sends
	 * then carries a routed header. 0: a direct link.
	 * route_rebind_since: when a check first found its link exclusive
	 * and no normal one to move to (tbv_qp_routed_rebind_locked()), 0
	 * otherwise; state->lock.
	 */
	u16 route_dst;
	u16 route_via;
	unsigned long route_rebind_since;
	u32 route_bw_mbps;
	u32 pace_window;
	u32 pace_max_window;
	u32 pace_inflight;
	u64 pace_rtt_us;
	u32 pace_acked_frames;
	u64 pace_last_reduce_ns;
	u32 read_resp_window;
	u32 read_resp_inflight;
	u32 read_resp_acked_frames;
	u64 read_resp_last_reduce_ns;
};

struct tbv_ah {
	struct ib_ah base;
	struct rdma_ah_attr attr;
};

struct tbv_ibdev {
	struct ib_device base;
	struct tbv_state *state;
	struct net_device *netdev;
	struct tbv_qp *gsi_qp;
	/*
	 * The rail the device carries now. GSI QPs stay bound to this rail,
	 * though their MADs leave on a link to the destination host, and the
	 * MADs this host receives go to one device's GSI QP whatever rail
	 * they came in on (tbv_mad_ibdev_locked()). Native
	 * data QPs created on this device may be assigned to sibling rails
	 * for the same peer by tbv_select_qp_rail_locked(), and at RTR to a
	 * link to another host by tbv_qp_select_dest_rail_locked(). NULL
	 * while the device is kept without a link: it belongs to its NHI and
	 * stays registered while the NHI is present (tbv_ibdev_keeps_locked()),
	 * until a rail of the same NHI and lane comes up and takes it
	 * (tbv_ibdev_find_kept_locked()). Written under rail_register_lock and
	 * state->lock; read under either.
	 */
	struct tbv_rail *rail;
	/* On state->ibdevs while registered; under rail_register_lock. */
	struct list_head node;
	/*
	 * On state->mad_ibdevs while on state->ibdevs, in the same order;
	 * under state->lock (tbv_mad_ibdev_locked()).
	 */
	struct list_head mad_node;
	/*
	 * Fixed at registration: the NHI's DMA device (the ib_device's
	 * parent), the rail's lane, whether the rail had an XDomain (not a
	 * software loopback rail), and the name it was registered under.
	 */
	struct device *nhi;
	u32 lane;
	bool xdomain;
	/* Being unregistered; under rail_register_lock and state->lock. */
	bool dying;
	/*
	 * The NHI is a PCI device whose driver unbind state->nhi_nb
	 * watches (fixed), and that unbind has begun (rail_register_lock):
	 * the device is kept without a link only while the first holds and
	 * the second does not (tbv_ibdev_keeps_locked()).
	 */
	bool nhi_watched;
	bool nhi_gone;
	char name[IB_DEVICE_NAME_MAX];
	/*
	 * Serializes the port events of keep and adopt, which each send theirs
	 * after rail_register_lock drops (tbv_ibdev_report_port()), and the
	 * state the last one reported: ACTIVE (true) from registration.
	 * Taken with no lock held; state->lock nests inside it.
	 */
	struct mutex port_event_lock;
	bool port_reported_active;
};

/*
 * A send queue request's place in posting order on tqp->sq_order and its
 * work completion. IB RC reports a send queue's WCs in the order the
 * requests were posted, but a SEND or WRITE completes on its ACK, a READ
 * on its response, and either one on an error or a flush: one that
 * finished before an earlier one waits here until that one has. The
 * entry holds a reference to its request until its WC is reported.
 */
struct tbv_sq_entry {
	struct list_head node;
	struct ib_wc wc;
	bool is_read;
	bool done;
	/* Signaled, or failed: the WC goes to the CQ. */
	bool report;
	/* Posted before a reset to RESET: leaves without a WC. */
	bool discard;
};

struct tbv_send_ctx {
	struct list_head node;
	struct tbv_sq_entry sqe;
	struct list_head retry_node;
	/* On tqp->held_sends while held behind a waiting READ request. */
	struct list_head hold_node;
	struct tbv_qp *tqp;
	refcount_t refs;
	spinlock_t lock;
	unsigned long queued_jiffies;
	unsigned long first_queued_jiffies;
	/*
	 * When a held send's post first found no TX frame, 0 once it left.
	 * Under tqp->lock. One that finds none for the QP's whole retry
	 * budget fails as retries exhausted.
	 */
	unsigned long busy_jiffies;
	/*
	 * When the send's frames last made progress: posted, or one retired.
	 * Under tqp->lock. Bounds how long its frames may wait to leave.
	 */
	unsigned long tx_progress_jiffies;
	u64 wr_id;
	struct tbv_send_segment segs[TBV_IBDEV_MAX_SGE];
	int nsegs;
	u64 remote_addr;
	u32 total_len;
	u32 rkey;
	u32 imm_data;
	u32 psn;
	/* The reset generation it was numbered in. */
	u32 gen;
	u32 nfrags;
	u64 sent_ns;
	enum tbv_native_data_op opcode;
	enum ib_wc_opcode wc_opcode;
	atomic_t tx_pending;
	u8 retries;
	u8 max_retries;
	u8 rnr_retries;
	u8 max_rnr_retries;
	enum tbv_send_post_reason retry_reason;
	int completion_status;
	bool signaled;
	bool completed;
	bool ready;
	bool pending;
	bool retryable;
	bool retrying;
	bool rnr_waiting;
	bool recv_credit_required;
	bool solicited;
	bool sq_counted;
	bool pace_deferred;
	bool pace_charged;
};

struct tbv_read_ctx {
	struct list_head node;
	struct tbv_sq_entry sqe;
	struct tbv_qp *tqp;
	refcount_t refs;
	spinlock_t lock;
	struct mutex data_lock;
	unsigned long queued_jiffies;
	/*
	 * When the request first found its path without a free TX staging
	 * frame, 0 once it left. Under tqp->lock. The requester timeout of a
	 * request that waits for one runs from here.
	 */
	unsigned long busy_jiffies;
	u64 wr_id;
	u64 remote_addr;
	u32 rkey;
	u32 psn;
	u32 total_len;
	u32 nfrags;
	u64 sent_ns;
	u32 received;
	u32 resp_buffered_bytes;
	int nsegs;
	int completion_status;
	bool signaled;
	bool completed;
	bool ready;
	bool dispatched;
	bool sq_counted;
	bool retry_sent;
	bool pace_deferred;
	bool pace_charged;
	bool congested;
	/*
	 * Request frames handed to a path whose TX completion has not run
	 * yet; a timed-out request is sent again only once this is zero, so
	 * this end never has two copies of it in flight. Under tqp->lock.
	 */
	u8 tx_pending;
	/*
	 * Times the request was sent again, after a requester timeout or a
	 * path reset that lost it; the QP's retry count bounds them.
	 */
	u8 retries;
	/*
	 * Requester timeouts that expired while the request waited for a TX
	 * frame (busy_jiffies): nothing was lost, so they are no
	 * retransmits, but they and @retries together stay within the retry
	 * count.
	 */
	u8 busy_expiries;
	struct list_head resp_frags;
	struct tbv_read_segment segs[TBV_IBDEV_MAX_SGE];
};

struct tbv_read_resp_ctx {
	struct list_head node;
	struct list_head retry_node;
	struct tbv_qp *tqp;
	struct tbv_mr *mr;
	struct tbv_path *rx_path;
	refcount_t refs;
	/* Stable RDMA_READ payload snapshot; retries must not re-read the MR. */
	void *data;
	u32 data_len;
	u32 nfrags;
	u64 sent_ns;
	unsigned long queued_jiffies;
	/*
	 * When the responder took the request. The response is held for the
	 * requester's whole retry budget from here (ACK timeout x
	 * (retry_cnt + 1)), so a request the requester sends again within it
	 * finds the response; after TBV_READ_RESP_MAX_RETRIES unprompted
	 * resends it waits for such a request instead of sending again.
	 */
	unsigned long held_jiffies;
	u8 retries;
	bool response_sent;
	bool retrying;
	bool closing;
	bool pace_deferred;
	bool pace_charged;
	bool congested;
	/*
	 * The requester sent the request again (its timeout expired with
	 * the response not complete): the next resend answers it and does
	 * not count against TBV_READ_RESP_MAX_RETRIES, as the requester's
	 * retry count bounds those.
	 */
	bool rerequested;
	struct tbv_native_data_header req;
};

struct tbv_read_req_work {
	struct work_struct work;
	struct tbv_state *state;
	struct tbv_qp *tqp;
	struct tbv_path *rx_path;
	struct tbv_native_data_header hdr;
	u32 gen;
};

struct tbv_send_page_stream {
	struct tbv_send_segment segs[TBV_IBDEV_MAX_SGE];
	struct tbv_send_ctx *send;
	refcount_t refs;
	u32 offset;
	u32 total_len;
	u32 max_chunk;
	int nsegs;
};

struct tbv_gsi_send_ctx {
	struct work_struct work;
	struct tbv_qp *tqp;
	struct ib_cqe *wr_cqe;
	u8 *frame;
	u32 packet_len;
	union ib_gid dgid;
};

static DEFINE_IDA(tbv_qpn_ida);

static void tbv_send_ctx_get(struct tbv_send_ctx *send);
static void tbv_send_ctx_put(struct tbv_send_ctx *send);
static bool tbv_send_complete(struct tbv_send_ctx *send, int status);
static void tbv_send_tx_done(void *ctx, int status);
static void tbv_read_ctx_get(struct tbv_read_ctx *read);
static void tbv_read_ctx_put(struct tbv_read_ctx *read);
static bool tbv_read_complete(struct tbv_read_ctx *read, int status);
static void tbv_read_tx_done(void *ctx, int status);
static void tbv_read_resp_ctx_get(struct tbv_read_resp_ctx *ctx);
static void tbv_read_resp_ctx_put(struct tbv_read_resp_ctx *ctx);
static int tbv_send_read_response_ctx(struct tbv_read_resp_ctx *ctx);
static int tbv_rx_copy_to_wqe(struct tbv_state *state,
			      const struct tbv_recv_wqe *wqe, u32 offset,
			      const void *payload, u32 len, u32 *delivered);
static void tbv_qp_flush_reorder(struct tbv_qp *tqp);
static bool tbv_qp_reap(struct tbv_qp *tqp);
static void tbv_qp_destroy_finish(struct tbv_qp *tqp);
static void tbv_qp_flush_active_rx(struct tbv_qp *tqp);
static void tbv_rx_fail_active_send(struct tbv_state *state, struct tbv_qp *tqp,
				    struct tbv_path *rx_path,
				    enum ib_wc_status status);
static void tbv_rx_fail_active_write_locked(struct tbv_state *state,
						struct tbv_qp *tqp,
						struct tbv_path *rx_path,
						enum ib_wc_status status);
static void tbv_qp_flush_error(struct tbv_qp *tqp, u32 gen);
static void tbv_qp_recv_flush_work(struct work_struct *work);
static void tbv_qp_reset_finish(struct tbv_qp *tqp, u32 reset_gen);
static void tbv_qp_flush_sq(struct tbv_qp *tqp);
static bool tbv_qp_fail_unresent_on_exclusive(struct tbv_qp *tqp);
static void tbv_rx_drop_reorder_msg_locked(struct tbv_state *state,
					   struct tbv_qp *tqp,
					   struct tbv_rx_reorder_msg *msg);
static void tbv_rx_drain_reorder_locked(struct tbv_state *state,
					struct tbv_qp *tqp,
					struct tbv_path *rx_path);
static void tbv_qp_advertise_recv_credits(struct tbv_qp *tqp);
static int tbv_qp_consume_remote_recv_credit(struct tbv_qp *tqp, u32 *gen);
static void tbv_qp_return_remote_recv_credit(struct tbv_qp *tqp, u32 gen);
static u32 tbv_collect_native_data_paths_for_qp_locked(struct tbv_qp *tqp,
						       struct tbv_path **paths,
						       u32 max_paths);
static u32 tbv_get_qp_cancel_paths(struct tbv_qp *tqp,
				   struct tbv_path ***pathsp,
				   struct tbv_path **own);
static void tbv_put_qp_cancel_paths(struct tbv_path **paths, u32 count);
static void tbv_release_path_refs(struct tbv_path **paths, u32 path_count);
static int tbv_send_ack(struct tbv_qp *tqp, u32 dest_qp, u32 src_qp,
			u32 psn, int status);
static int tbv_send_ack_on_path(struct tbv_qp *tqp,
				struct tbv_path *rx_path, u32 dest_qp,
				u32 src_qp, u32 psn, int status,
				bool congested);
static int tbv_send_read_ack_on_path(struct tbv_qp *tqp,
				     struct tbv_path *rx_path, u32 dest_qp,
				     u32 src_qp, u32 psn, int status,
				     bool congested);
static int tbv_send_read_status_on_path(struct tbv_qp *tqp,
					struct tbv_path *rx_path,
					u32 dest_qp, u32 src_qp, u32 psn,
					u32 total_len, int status);
static void tbv_rx_queue_rdma_read_req_work(
	struct tbv_state *state, struct tbv_qp *tqp,
	const struct tbv_native_data_header *hdr, struct tbv_path *rx_path,
	u32 rx_gen);
static void tbv_qp_timeout_work(struct work_struct *work);
static int tbv_qp_dispatch_pending_reads(struct tbv_qp *tqp,
					 struct tbv_read_ctx *initial);
static bool tbv_qp_hold_send_locked(struct tbv_qp *tqp,
				    struct tbv_send_ctx *send);
static void tbv_qp_release_held_sends(struct tbv_qp *tqp);
static void tbv_qp_dispatch_deferred_read_resps(struct tbv_qp *tqp);
static void tbv_release_send_segments(struct tbv_send_segment *segs,
				      int nsegs);
static int tbv_native_send_ctx_post_frames(struct tbv_send_ctx *ctx,
					   enum tbv_send_post_reason reason);
static int tbv_dmabuf_post_send(struct tbv_send_ctx *ctx);
static const char *tbv_ibdev_netdev_name(void);

static u32 tbv_psn_next(u32 psn)
{
	return (psn + 1) & TBV_PSN_MASK;
}

static s32 tbv_psn_delta(u32 a, u32 b)
{
	u32 delta = (a - b) & TBV_PSN_MASK;

	if (delta & 0x00800000u)
		return (s32)(delta | 0xff000000u);
	return (s32)delta;
}

static u32 tbv_qp_max_msg_size(const struct tbv_qp *tqp)
{
	return TBV_NATIVE_DATA_MAX_MSG_SIZE;
}

static bool tbv_qp_is_kernel_gsi(const struct tbv_qp *tqp)
{
	return tqp && tqp->type == IB_QPT_GSI && !tqp->base.uobject;
}

static bool tbv_qp_accepts_kernel_dma_lkey(const struct tbv_qp *tqp,
					   u32 lkey)
{
	return tqp && !tqp->base.uobject &&
	       (tqp->type == IB_QPT_GSI || tqp->type == IB_QPT_RC) &&
	       lkey == tqp->base.pd->local_dma_lkey &&
	       ib_uses_virt_dma(tqp->base.device);
}

static u32 tbv_gsi_effective_remote_qkey(const struct tbv_qp *tqp, u32 qkey)
{
	if (qkey == IB_QP_SET_QKEY)
		return tqp->attr.qkey;
	return qkey;
}

static void *tbv_kernel_dma_sge_ptr(const struct tbv_qp *tqp,
				    const struct ib_sge *sge)
{
	if (!sge || !tbv_qp_accepts_kernel_dma_lkey(tqp, sge->lkey))
		return NULL;

	return ib_virt_dma_to_ptr(sge->addr);
}

static void tbv_recv_wqe_set_wr(struct tbv_qp *tqp, struct tbv_recv_wqe *wqe,
				const struct ib_recv_wr *wr)
{
	if (!wqe || !wr)
		return;

	wqe->wr_id = wr->wr_id;
	wqe->wr_cqe = wr->wr_cqe;
	wqe->kernel_cqe = tqp && !tqp->base.uobject;
}

static void tbv_wc_set_recv_wr(struct ib_wc *wc,
			       const struct tbv_recv_wqe *wqe)
{
	if (!wc || !wqe)
		return;

	if (wqe->kernel_cqe)
		wc->wr_cqe = wqe->wr_cqe;
	else
		wc->wr_id = wqe->wr_id;
}

/*
 * QPNs are part of the wire identity. The transport can still deliver delayed
 * frames after userspace destroys a QP, so recycling a QPN immediately lets old
 * frames target a new connection. Keep QPNs allocated until module unload;
 * failed creates free their unpublished QPN at the allocation site.
 */
static int tbv_alloc_qpn(void)
{
	return ida_alloc_range(&tbv_qpn_ida, TBV_IBDEV_QPN_MIN,
			       TBV_IBDEV_QPN_MAX, GFP_KERNEL);
}

static struct tbv_ibdev *tbv_to_ibdev(struct ib_device *ibdev)
{
	return container_of(ibdev, struct tbv_ibdev, base);
}

struct tbv_state *tbv_ibdev_state(struct ib_device *ibdev)
{
	struct tbv_ibdev *dev = tbv_to_ibdev(ibdev);

	return dev->state;
}

static struct tbv_qp *tbv_qp_get_by_num(struct tbv_state *state, u32 qpn)
{
	struct tbv_qp *tqp;
	XA_STATE(xas, &state->verbs_qps_xa, qpn);
	unsigned long flags;

	xas_lock_irqsave(&xas, flags);
	tqp = xas_load(&xas);
	if (tqp && !tqp->closing && refcount_inc_not_zero(&tqp->refs))
		goto out;
	tqp = NULL;
out:
	xas_unlock_irqrestore(&xas, flags);
	return tqp;
}

/*
 * Drops a reference. The count drops and the waiters wake under
 * refs_wait's lock: a destroy takes that lock once its wait is over
 * (tbv_qp_destroy_quiesce), so it cannot return, and the RDMA core free
 * the QP, while the put that let it through still wakes them.
 */
static void tbv_qp_put(struct tbv_qp *tqp)
{
	unsigned long flags;

	if (!tqp)
		return;
	spin_lock_irqsave(&tqp->refs_wait.lock, flags);
	if (refcount_dec_and_test(&tqp->refs)) {
		spin_unlock_irqrestore(&tqp->refs_wait.lock, flags);
		complete(&tqp->refs_zero);
		return;
	}
	wake_up_all_locked(&tqp->refs_wait);
	spin_unlock_irqrestore(&tqp->refs_wait.lock, flags);
}

/*
 * After a destroy's wait for the references: what dropped one has done
 * with the QP before the destroy returns and the RDMA core frees it.
 * A put wakes the wait under refs_wait's lock (tbv_qp_put), so taking
 * that lock waits for one still waking it. The receive flush and error
 * works drop their reference last thing; flush_work() waits for them to
 * return. Neither is queued again: the QP is closing (tbv_qp_get_live).
 */
static void tbv_qp_destroy_quiesce(struct tbv_qp *tqp)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->refs_wait.lock, flags);
	spin_unlock_irqrestore(&tqp->refs_wait.lock, flags);
	flush_work(&tqp->recv_flush_work);
	flush_work(&tqp->error_work);
}

static bool tbv_qp_get_live(struct tbv_qp *tqp)
{
	bool ok = false;
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!tqp->closing && refcount_inc_not_zero(&tqp->refs))
		ok = true;
	spin_unlock_irqrestore(&tqp->lock, flags);
	return ok;
}

static bool tbv_qp_has_dest_qp(const struct tbv_qp *tqp)
{
	return READ_ONCE(tqp->dest_qp_known);
}

static unsigned long tbv_qp_fallback_timeout_jiffies(void)
{
	uint timeout_ms = READ_ONCE(qp_timeout_ms);

	return timeout_ms ? msecs_to_jiffies(timeout_ms) : 0;
}

static unsigned long tbv_verbs_ack_timeout_jiffies(u8 timeout)
{
	unsigned long delay;
	tbv_rel_u64 nsec;

	nsec = tbv_rel_ack_timeout_ns(timeout);
	delay = nsecs_to_jiffies(nsec);
	return delay ? delay : 1;
}

/*
 * The QP's ACK timeout, 0 for none: an RC QP's IB_QP_TIMEOUT, else
 * qp_timeout_ms. An IB_QP_TIMEOUT of 0 is an infinite timeout on IB, not
 * 4.096 us (which rounds up to one jiffy): it sets no ACK timeout, and the
 * QP falls back to qp_timeout_ms as one that never set it does; with
 * qp_timeout_ms=0 too it has none, see tbv_qp_reset_loss_status_locked.
 */
static unsigned long
tbv_qp_tx_timeout_jiffies_locked(const struct tbv_qp *tqp)
{
	lockdep_assert_held(&tqp->lock);

	if (tqp->type == IB_QPT_RC && tqp->ack_timeout_set &&
	    tqp->attr.timeout)
		return tbv_verbs_ack_timeout_jiffies(tqp->attr.timeout);

	return tbv_qp_fallback_timeout_jiffies();
}

static unsigned long
tbv_qp_rx_timeout_jiffies_locked(const struct tbv_qp *tqp,
				 unsigned long tx_timeout)
{
	unsigned long rx_timeout;
	u8 retry_cnt;

	lockdep_assert_held(&tqp->lock);

	if (!tx_timeout)
		return 0;

	retry_cnt = tqp->attr.retry_cnt & 0x7;

	if (check_mul_overflow(tx_timeout, (unsigned long)retry_cnt + 1,
			       &rx_timeout))
		return MAX_JIFFY_OFFSET;

	return rx_timeout;
}

static unsigned long
tbv_qp_timeout_interval_jiffies_locked(const struct tbv_qp *tqp)
{
	unsigned long timeout = tbv_qp_tx_timeout_jiffies_locked(tqp);
	unsigned long max_interval =
		msecs_to_jiffies(TBV_QP_TIMEOUT_WORK_INTERVAL_MS);
	unsigned long read_interval = msecs_to_jiffies(TBV_READ_RESP_RETRY_MS);
	unsigned long interval;

	lockdep_assert_held(&tqp->lock);

	if (!timeout)
		return 0;
	if (!max_interval)
		max_interval = 1;
	if (!read_interval)
		read_interval = 1;

	interval = min3(timeout, max_interval, read_interval);
	return interval ? interval : 1;
}

static unsigned long tbv_send_retry_jiffies(unsigned long qp_timeout,
					    u8 max_retries)
{
	tbv_rel_u64 retry;

	if (!qp_timeout)
		return 0;

	retry = tbv_rel_retry_interval(qp_timeout, max_retries);
	return retry > MAX_JIFFY_OFFSET ? MAX_JIFFY_OFFSET :
					  (unsigned long)retry;
}

static unsigned long tbv_rnr_timer_jiffies(u8 min_rnr_timer)
{
	static const u32 rnr_timer_us[] = {
		655360, 10, 20, 30, 40, 60, 80, 120,
		160, 240, 320, 480, 640, 960, 1280, 1920,
		2560, 3840, 5120, 7680, 10240, 15360, 20480, 30720,
		40960, 61440, 81920, 122880, 163840, 245760, 327680,
		491520,
	};
	unsigned long delay;

	delay = usecs_to_jiffies(rnr_timer_us[min_t(u8, min_rnr_timer, 31)]);
	return delay ? delay : 1;
}

static unsigned long tbv_read_resp_retry_jiffies(unsigned long qp_timeout)
{
	unsigned long retry;

	if (!qp_timeout)
		return 0;

	retry = msecs_to_jiffies(TBV_READ_RESP_RETRY_MS);
	if (!retry)
		retry = 1;

	return min(retry, qp_timeout);
}

static bool tbv_qp_entry_expired(unsigned long queued, unsigned long now,
				 unsigned long timeout)
{
	return timeout && queued && time_after_eq(now, queued + timeout);
}

static void tbv_qp_schedule_timeout_delay_locked(struct tbv_qp *tqp,
						 unsigned long delay,
						 bool replace)
{
	struct workqueue_struct *wq = tqp->owner && tqp->owner->workqueue ?
				      tqp->owner->workqueue : system_wq;

	lockdep_assert_held(&tqp->lock);

	if ((!delay && !replace) || tqp->closing ||
	    (tqp->timeout_work_armed && !replace))
		return;

	tqp->timeout_work_armed = true;
	mod_delayed_work(wq, &tqp->timeout_work, delay);
}

static void tbv_qp_schedule_timeout_locked(struct tbv_qp *tqp)
{
	lockdep_assert_held(&tqp->lock);

	tbv_qp_schedule_timeout_delay_locked(tqp,
					     tbv_qp_timeout_interval_jiffies_locked(tqp),
					     false);
}

static void tbv_qp_schedule_timeout_now_locked(struct tbv_qp *tqp)
{
	struct workqueue_struct *wq = tqp->owner && tqp->owner->workqueue ?
				      tqp->owner->workqueue : system_wq;

	lockdep_assert_held(&tqp->lock);

	if (!tbv_qp_tx_timeout_jiffies_locked(tqp) || tqp->closing)
		return;

	tqp->timeout_work_armed = true;
	mod_delayed_work(wq, &tqp->timeout_work, 0);
}

static void tbv_qp_schedule_timeout_now(struct tbv_qp *tqp)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	tbv_qp_schedule_timeout_now_locked(tqp);
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static void tbv_qp_schedule_timeout(struct tbv_qp *tqp)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	tbv_qp_schedule_timeout_locked(tqp);
	spin_unlock_irqrestore(&tqp->lock, flags);
}

/* The QP's reset generation now, for an error decided now. */
static u32 tbv_qp_reset_gen(struct tbv_qp *tqp)
{
	return READ_ONCE(tqp->reset_gen);
}

/*
 * Moves the QP to ERR and flushes it, for an error decided in reset
 * generation @gen. A QP reset since stays as it is: the error was about
 * requests that left with the reset, and the QP may be in use again.
 */
static bool tbv_qp_mark_error_gen(struct tbv_qp *tqp, u32 gen)
{
	unsigned long flags;
	bool changed = false;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!tqp->closing && tqp->state != IB_QPS_ERR &&
	    tqp->state != IB_QPS_RESET && gen == tqp->reset_gen) {
		tqp->state = IB_QPS_ERR;
		tqp->attr.qp_state = IB_QPS_ERR;
		changed = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);

	if (changed) {
		wake_up_all(&tqp->credit_wait);
		tbv_qp_flush_error(tqp, gen);
	}

	return changed;
}

static bool tbv_qp_mark_error(struct tbv_qp *tqp)
{
	return tbv_qp_mark_error_gen(tqp, tbv_qp_reset_gen(tqp));
}

static void tbv_qp_error_work(struct work_struct *work)
{
	struct tbv_qp *tqp = container_of(work, struct tbv_qp, error_work);
	unsigned long flags;
	u32 gen;

	spin_lock_irqsave(&tqp->lock, flags);
	gen = tqp->error_gen;
	spin_unlock_irqrestore(&tqp->lock, flags);
	tbv_qp_mark_error_gen(tqp, gen);
	tbv_qp_put(tqp);
}

/*
 * Queues error_work for an error decided in reset generation @gen; one
 * decided before a reset queues nothing. The work acts for the newest
 * generation it was queued for (a reset cancels one queued before it).
 */
static void tbv_qp_queue_error_gen(struct tbv_qp *tqp, u32 gen)
{
	struct workqueue_struct *wq;
	unsigned long flags;
	bool stale;

	if (!tbv_qp_get_live(tqp))
		return;

	spin_lock_irqsave(&tqp->lock, flags);
	stale = gen != tqp->reset_gen;
	if (!stale)
		tqp->error_gen = gen;
	spin_unlock_irqrestore(&tqp->lock, flags);
	wq = tqp->owner && tqp->owner->workqueue ? tqp->owner->workqueue :
						   system_wq;
	if (stale || !queue_work(wq, &tqp->error_work))
		tbv_qp_put(tqp);
}

static void tbv_qp_queue_error(struct tbv_qp *tqp)
{
	tbv_qp_queue_error_gen(tqp, tbv_qp_reset_gen(tqp));
}

/*
 * Queues recv_flush_work for receive WQEs posted to a QP in ERR in reset
 * generation @gen; for one reset since, nothing. Does not sleep: post_recv
 * may be called in softirq (nvme-rdma and iSER post receives from their
 * completion handlers), and the flush sleeps on flush_mutex and rx_lock.
 * The work acts for the newest generation it was queued for (a reset
 * cancels one queued before it), and one queued while it runs runs again,
 * so a WQE queued after the running one looked is flushed too.
 */
static void tbv_qp_queue_recv_flush(struct tbv_qp *tqp, u32 gen)
{
	struct workqueue_struct *wq;
	unsigned long flags;
	bool stale;

	if (!tbv_qp_get_live(tqp))
		return;

	spin_lock_irqsave(&tqp->lock, flags);
	stale = gen != tqp->reset_gen;
	if (!stale)
		tqp->recv_flush_gen = gen;
	spin_unlock_irqrestore(&tqp->lock, flags);
	wq = tqp->owner && tqp->owner->workqueue ? tqp->owner->workqueue :
						   system_wq;
	if (stale || !queue_work(wq, &tqp->recv_flush_work))
		tbv_qp_put(tqp);
}

/*
 * debugfs: one line per QP with its send queue accounting: slots taken
 * (sendq) against max_send_wr, requests in posting order and how many of
 * them are done but not yet reported, and the queued SENDs and READs.
 */
void tbv_ibdev_qps_debugfs_show(struct seq_file *s, struct tbv_state *state)
{
	unsigned long index = 0;

	for (;;) {
		struct tbv_qp *found = NULL;
		struct tbv_sq_entry *e;
		struct list_head *pos;
		struct tbv_qp *tqp;
		unsigned long flags;
		u32 order = 0, order_done = 0, sends = 0, reads = 0;
		u32 sendq, max_wr, inflight, recv, reset_gen;
		u32 route_dst = 0, pace_w = 0, pace_max_w = 0, pace_inflight = 0;
		u32 resp_w = 0, resp_inflight = 0;
		u64 rtt_us = 0;
		bool releasing, flushing, closing, unbound;
		int qp_state;

		xa_lock_irqsave(&state->verbs_qps_xa, flags);
		xa_for_each_start(&state->verbs_qps_xa, index, tqp, index) {
			if (refcount_inc_not_zero(&tqp->refs)) {
				found = tqp;
				break;
			}
		}
		xa_unlock_irqrestore(&state->verbs_qps_xa, flags);
		if (!found)
			return;
		index++;

		spin_lock_irqsave(&found->lock, flags);
		list_for_each_entry(e, &found->sq_order, node) {
			order++;
			if (e->done)
				order_done++;
		}
		list_for_each(pos, &found->pending_sends)
			sends++;
		list_for_each(pos, &found->pending_reads)
			reads++;
		sendq = found->sendq_count;
		max_wr = found->init_attr.cap.max_send_wr;
		inflight = found->reads_inflight;
		recv = found->recv_count;
		reset_gen = found->reset_gen;
		releasing = found->sq_releasing;
		flushing = found->sq_flushing;
		closing = found->closing;
		qp_state = found->state;
		unbound = !READ_ONCE(found->rail);
		route_dst = found->route_dst;
		if (route_dst) {
			pace_w = found->pace_window;
			pace_max_w = found->pace_max_window;
			pace_inflight = found->pace_inflight;
			rtt_us = found->pace_rtt_us;
			resp_w = found->read_resp_window;
			resp_inflight = found->read_resp_inflight;
		}
		spin_unlock_irqrestore(&found->lock, flags);

		seq_printf(s, "qp %u state=%d reset_gen=%u sendq=%u/%u sq_order=%u sq_done=%u sq_releasing=%u sq_flushing=%u pending_sends=%u pending_reads=%u reads_inflight=%u recv=%u closing=%u",
			   found->base.qp_num, qp_state, reset_gen, sendq,
			   max_wr, order, order_done, releasing, flushing,
			   sends, reads, inflight, recv, closing);
		if (route_dst)
			seq_printf(s, " pace_w=%u/%u pace_inflight=%u rtt_us=%llu resp_w=%u resp_inflight=%u",
				   pace_w, pace_max_w, pace_inflight,
				   (unsigned long long)rtt_us,
				   resp_w, resp_inflight);
		/* No rail: waiting for a link to its host, or in ERR. */
		if (unbound)
			seq_puts(s, " unbound=1");
		seq_putc(s, '\n');
		tbv_qp_put(found);
	}
}

void tbv_ibdev_cq_overflow(struct ib_qp *qp)
{
	tbv_qp_queue_error(container_of(qp, struct tbv_qp, base));
}

/*
 * Whether a work request may be posted to run: not while closing, in
 * RESET, or in ERR. In ERR a post is taken and completes as a flush error
 * in order (tbv_post_send_flushed(), tbv_post_recv_impl()), as IB has it;
 * in RESET or while closing it fails at once.
 */
static bool tbv_qp_takes_posts_locked(struct tbv_qp *tqp)
{
	lockdep_assert_held(&tqp->lock);
	return !tqp->closing && tqp->state != IB_QPS_RESET &&
	       tqp->state != IB_QPS_ERR;
}

static bool tbv_qp_allows_post(struct tbv_qp *tqp)
{
	unsigned long flags;
	bool allowed;

	spin_lock_irqsave(&tqp->lock, flags);
	allowed = tbv_qp_takes_posts_locked(tqp);
	spin_unlock_irqrestore(&tqp->lock, flags);
	return allowed;
}

enum tbv_rx_endpoint_status {
	TBV_RX_ENDPOINT_OK,
	TBV_RX_ENDPOINT_UNCONNECTED,
	TBV_RX_ENDPOINT_BAD_PEER,
	TBV_RX_ENDPOINT_QP_ERROR,
};

/*
 * Whether a data frame is for @tqp from its peer; *@gen (if not NULL), the
 * reset generation it was found so in. A handler re-checks that under
 * rx_lock, with tbv_rx_lock_gen: a reset meanwhile cleared what RX held, and
 * the frame is the old peer's.
 */
static enum tbv_rx_endpoint_status
tbv_qp_validate_native_endpoint(struct tbv_qp *tqp,
				const struct tbv_native_data_header *hdr,
				u32 *gen)
{
	enum tbv_rx_endpoint_status status = TBV_RX_ENDPOINT_OK;
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (gen)
		*gen = tqp->reset_gen;
	if (tqp->closing || tqp->state == IB_QPS_ERR) {
		status = TBV_RX_ENDPOINT_QP_ERROR;
	} else if (hdr->dest_qp != tqp->base.qp_num) {
		status = TBV_RX_ENDPOINT_BAD_PEER;
	} else if (!tqp->dest_qp_known) {
		status = TBV_RX_ENDPOINT_UNCONNECTED;
	} else if (hdr->src_qp != tqp->attr.dest_qp_num) {
		status = TBV_RX_ENDPOINT_BAD_PEER;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);

	return status;
}

/*
 * Takes rx_lock for a frame validated in reset generation @gen. False,
 * without the lock, when the QP was reset since: the frame is the old
 * peer's, and what it built would outlive the reset's clear of RX state.
 */
static bool tbv_rx_lock_gen(struct tbv_qp *tqp, u32 gen)
{
	mutex_lock(&tqp->rx_lock);
	if (gen == READ_ONCE(tqp->reset_gen))
		return true;
	mutex_unlock(&tqp->rx_lock);
	atomic64_inc(&tqp->owner->data_rx_unconnected_qp);
	return false;
}

static enum tbv_rx_endpoint_status
tbv_qp_accept_recv_credit(struct tbv_qp *tqp,
			  const struct tbv_native_data_header *hdr)
{
	enum tbv_rx_endpoint_status status = TBV_RX_ENDPOINT_OK;
	unsigned long flags;
	u32 new_credits;

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->closing || tqp->state == IB_QPS_ERR) {
		status = TBV_RX_ENDPOINT_QP_ERROR;
	} else if (tqp->state == IB_QPS_RESET) {
		/* The old peer's, after a reset: a re-used QP starts with none. */
		status = TBV_RX_ENDPOINT_UNCONNECTED;
	} else if (hdr->dest_qp != tqp->base.qp_num) {
		status = TBV_RX_ENDPOINT_BAD_PEER;
	} else if (tqp->dest_qp_known) {
		if (hdr->src_qp != tqp->attr.dest_qp_num) {
			status = TBV_RX_ENDPOINT_BAD_PEER;
		} else if (!check_add_overflow(tqp->remote_recv_credits,
					       hdr->imm_data, &new_credits)) {
			tqp->remote_recv_credits = new_credits;
		}
	} else if (tqp->early_remote_recv_credit_src_known &&
		   tqp->early_remote_recv_credit_src_qp != hdr->src_qp) {
		status = TBV_RX_ENDPOINT_BAD_PEER;
	} else {
		tqp->early_remote_recv_credit_src_known = true;
		tqp->early_remote_recv_credit_src_qp = hdr->src_qp;
		if (!check_add_overflow(tqp->remote_recv_credits, hdr->imm_data,
					&new_credits))
			tqp->remote_recv_credits = new_credits;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);

	return status;
}

static u8 tbv_qp_send_max_retries(const struct tbv_qp *tqp)
{
	return min_t(u8, tqp->attr.retry_cnt, TBV_SEND_MAX_RETRIES);
}

static u8 tbv_qp_send_max_rnr_retries(const struct tbv_qp *tqp)
{
	tbv_rel_u32 retries =
		tbv_rel_decode_verbs_rnr_retry(tqp->attr.rnr_retry);

	return retries == TBV_REL_RETRY_INFINITE ?
		       TBV_SEND_RNR_RETRIES_INFINITE :
		       (u8)retries;
}

static bool tbv_send_rnr_retries_infinite(const struct tbv_send_ctx *send)
{
	return send->max_rnr_retries == TBV_SEND_RNR_RETRIES_INFINITE;
}

static bool tbv_send_rnr_retry_allowed(const struct tbv_send_ctx *send)
{
	return tbv_send_rnr_retries_infinite(send) ||
	       send->rnr_retries < send->max_rnr_retries;
}

static bool tbv_send_rnr_retry_exhausted(const struct tbv_send_ctx *send)
{
	return !tbv_send_rnr_retries_infinite(send) &&
	       send->rnr_retries >= send->max_rnr_retries;
}

static bool tbv_send_rnr_waits_for_recv_credit(const struct tbv_send_ctx *send)
{
	return send->recv_credit_required && tbv_send_rnr_retries_infinite(send);
}

static void tbv_qp_ack_history_store_locked(struct tbv_qp *tqp, u32 psn,
					    int status, bool congested)
{
	struct tbv_ack_history_entry *entry;

	lockdep_assert_held(&tqp->rx_lock);

	entry = &tqp->ack_history[psn % TBV_ACK_HISTORY_SIZE];
	entry->psn = psn & TBV_PSN_MASK;
	entry->status = status;
	entry->congested = congested;
	entry->valid = true;
}

static bool tbv_qp_ack_history_lookup_locked(struct tbv_qp *tqp, u32 psn,
					     int *status, bool *congested)
{
	const struct tbv_ack_history_entry *entry;

	lockdep_assert_held(&tqp->rx_lock);

	entry = &tqp->ack_history[psn % TBV_ACK_HISTORY_SIZE];
	if (!entry->valid || entry->psn != (psn & TBV_PSN_MASK))
		return false;
	if (status)
		*status = entry->status;
	if (congested)
		*congested = entry->congested;
	return true;
}

/*
 * Every fragment of a message sent again arrives as a duplicate; an ACK
 * for each (256 for a 1 MiB message, back to back) is a burst of control
 * frames, which take no data credit, into an RX ring that keeps only
 * TBV_DATA_CREDIT_CONTROL_RESERVE buffers for them. On a relay busy
 * forwarding, such bursts overran the ring: they lost most of themselves
 * and the data frames behind them, and every loss caused more messages to
 * be sent again. The first duplicate fragment of a message is ACKed, and
 * its last fragment (F_LAST, @last) once more, in case the first ACK is
 * lost too; then nothing until TBV_REACK_GAP_NS has passed since the
 * first. Fragments striped over several rails can arrive out of order: if
 * the first duplicate was the last fragment, the second ACK goes to the
 * next duplicate fragment, so the message still draws two ACKs, not one.
 * Each message has its own slot (by PSN), so messages sent again
 * together, whose fragments interleave across striped rails, do not undo
 * each other's limit. An ACK that could not be sent (no control TX frame)
 * leaves the slot as it was, so the next duplicate tries again. The gap is
 * shorter than any ACK timeout (at least a jiffy), so each time the sender
 * sends the message again it gets an ACK again.
 */
#define TBV_REACK_GAP_NS (500 * NSEC_PER_USEC)

static bool tbv_rx_reack_duplicate_locked(struct tbv_state *state,
					  struct tbv_qp *tqp,
					  struct tbv_path *rx_path,
					  u32 dest_qp, u32 src_qp,
					  u32 psn, bool last, bool congested)
{
	int status = 0;
	bool hist_congested = false;
	bool fresh;
	u64 now;
	typeof(&tqp->reack[0]) slot;

	lockdep_assert_held(&tqp->rx_lock);

	if (tbv_psn_delta(psn, tqp->rx_expected_psn) >= 0)
		return false;

	psn &= TBV_PSN_MASK;
	slot = &tqp->reack[psn % TBV_REACK_SLOTS];
	now = ktime_get_ns();
	fresh = !slot->ns || slot->psn != psn ||
		now - slot->ns >= TBV_REACK_GAP_NS;
	if (!fresh && (slot->second || (!last && !slot->first_last))) {
		atomic64_inc(&state->data_rx_duplicate_ack_skipped);
		return true;
	}

	if (tbv_qp_ack_history_lookup_locked(tqp, psn, &status,
					     &hist_congested)) {
		atomic64_inc(&state->data_rx_duplicate_ack);
		congested |= hist_congested;
	} else {
		/*
		 * rx_expected_psn only advances after this QP has consumed the
		 * PSN. If the bounded history no longer has the exact status,
		 * success is the only non-destructive duplicate response.
		 */
		atomic64_inc(&state->data_rx_ack_history_miss);
		status = TBV_NATIVE_SEND_ACK_OK;
	}
	if (tbv_send_ack_on_path(tqp, rx_path, dest_qp, src_qp, psn, status,
				 congested))
		return true;
	if (fresh) {
		slot->ns = now ?: 1;
		slot->psn = psn;
		slot->first_last = last;
		slot->second = false;
	} else {
		slot->second = true;
	}
	return true;
}

static void tbv_send_mark_queued(struct tbv_send_ctx *send,
				 unsigned long now)
{
	now = now ?: 1;
	send->queued_jiffies = now;
	send->tx_progress_jiffies = now;
	if (!send->first_queued_jiffies)
		send->first_queued_jiffies = now;
}

static int tbv_qp_reserve_sendq(struct tbv_qp *tqp)
{
	unsigned long flags;
	u32 max_wr;
	int ret = 0;

	spin_lock_irqsave(&tqp->lock, flags);
	max_wr = tqp->init_attr.cap.max_send_wr;
	if (!tbv_qp_takes_posts_locked(tqp)) {
		ret = -EINVAL;
	} else if (tqp->sendq_count >= max_wr) {
		ret = -ENOMEM;
	} else {
		tqp->sendq_count++;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	return ret;
}

static void tbv_qp_release_sendq_counted_locked(struct tbv_qp *tqp,
						bool *counted)
{
	lockdep_assert_held(&tqp->lock);

	if (!*counted)
		return;
	if (WARN_ON_ONCE(!tqp->sendq_count))
		tqp->sendq_count = 0;
	else
		tqp->sendq_count--;
	*counted = false;
}

static void tbv_qp_release_sendq_counted(struct tbv_qp *tqp, bool *counted)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	tbv_qp_release_sendq_counted_locked(tqp, counted);
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static void tbv_sq_entry_put(struct tbv_sq_entry *e)
{
	if (e->is_read)
		tbv_read_ctx_put(container_of(e, struct tbv_read_ctx, sqe));
	else
		tbv_send_ctx_put(container_of(e, struct tbv_send_ctx, sqe));
}

/* Whether @e's request holds a send queue slot (tqp->sendq_count). */
static bool *tbv_sq_entry_counted(struct tbv_sq_entry *e)
{
	if (e->is_read)
		return &container_of(e, struct tbv_read_ctx, sqe)->sq_counted;
	return &container_of(e, struct tbv_send_ctx, sqe)->sq_counted;
}

/*
 * Numbers a request just posted, in *@psn, and puts it last in posting
 * order; the caller holds its reference for the entry. Numbering and the
 * entry share one hold of the lock, so posting order is PSN order even
 * with several posters. A QP that went to RESET or ERR, or started
 * closing, since the post took its send queue slot takes nothing: the
 * request is not numbered (-EINVAL), and the poster gives the slot back.
 * Checked in this hold, a request numbered before a reset is discarded by
 * it, and none is numbered after it with a PSN the QP may use again.
 */
static int tbv_qp_sq_add_locked(struct tbv_qp *tqp, struct tbv_sq_entry *e,
				bool is_read, u32 *psn)
{
	lockdep_assert_held(&tqp->lock);
	if (!tbv_qp_takes_posts_locked(tqp))
		return -EINVAL;
	*psn = tqp->send_psn & TBV_PSN_MASK;
	tqp->send_psn = tbv_psn_next(*psn);
	e->is_read = is_read;
	e->done = false;
	e->report = false;
	e->discard = false;
	list_add_tail(&e->node, &tqp->sq_order);
	return 0;
}

/*
 * Reports the WCs of the requests at the head of posting order that are
 * done, in order, and stops at the first that is not: a request that
 * finished early is reported once every request posted before it is. An
 * unsignaled request that succeeded is reported by nothing but still keeps
 * its place. After an error WC, every later request is a flush error, as
 * IB flushes the send queue of a QP an error moved to ERR, and the QP goes
 * to ERR (its flush takes what is left). A request posted before a reset
 * leaves without a WC: see tbv_qp_sq_discard_locked. One caller reports at
 * a time (sq_releasing), outside the lock: a request done meanwhile is
 * reported by that caller, as it looks at the head again under the lock.
 * A request gives its send queue slot back when its WC is reported, so
 * requests that finished behind a slow one cannot be posted past
 * max_send_wr and then flood the CQ; and before the WC reaches the CQ,
 * so a poster that polls it may post again at once and find its slot.
 */
static void tbv_qp_sq_release(struct tbv_qp *tqp)
{
	struct tbv_cq *send_cq =
		container_of(tqp->base.send_cq, struct tbv_cq, base);
	struct tbv_sq_entry *e;
	unsigned long flags;
	bool report;
	bool failed;
	u32 gen = 0;

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->sq_releasing) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return;
	}
	tqp->sq_releasing = true;
	for (;;) {
		e = list_first_entry_or_null(&tqp->sq_order,
					     struct tbv_sq_entry, node);
		if (!e || !e->done)
			break;
		list_del_init(&e->node);
		report = e->report;
		failed = false;
		if (e->discard) {
			report = false;
		} else if (tqp->sq_flushing) {
			e->wc.status = IB_WC_WR_FLUSH_ERR;
			e->wc.byte_len = 0;
			report = true;
		} else if (e->wc.status != IB_WC_SUCCESS) {
			tqp->sq_flushing = true;
			failed = (tqp->state != IB_QPS_ERR);
			report = true;
			gen = tqp->reset_gen;
		}
		/*
		 * The slot first: an application keeping exactly max_send_wr
		 * requests out (perftest's tx_depth) posts the moment it polls
		 * this WC, and found the slot still taken (-ENOMEM).
		 */
		tbv_qp_release_sendq_counted_locked(tqp,
						    tbv_sq_entry_counted(e));
		spin_unlock_irqrestore(&tqp->lock, flags);
		if (report)
			tbv_cq_push(send_cq, &e->wc);
		if (failed)
			tbv_qp_queue_error_gen(tqp, gen);
		tbv_sq_entry_put(e);
		spin_lock_irqsave(&tqp->lock, flags);
	}
	tqp->sq_releasing = false;
	spin_unlock_irqrestore(&tqp->lock, flags);
}

/*
 * @e's request finished with @wc, to be reported if @report. A request
 * outside posting order (none today) is reported at once.
 */
static void tbv_qp_sq_finish(struct tbv_qp *tqp, struct tbv_sq_entry *e,
			     const struct ib_wc *wc, bool report)
{
	struct tbv_cq *send_cq =
		container_of(tqp->base.send_cq, struct tbv_cq, base);
	unsigned long flags;
	bool ordered;

	spin_lock_irqsave(&tqp->lock, flags);
	ordered = !list_empty(&e->node);
	if (ordered) {
		e->wc = *wc;
		e->report = report;
		e->done = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (!ordered) {
		if (report)
			tbv_cq_push(send_cq, wc);
		return;
	}
	tbv_qp_sq_release(tqp);
}

/*
 * @e's request leaves posting order without a WC, and gives its send
 * queue slot back: its post failed, and the error went back to the
 * poster. The requests behind it may be reported now. *@put: the caller
 * drops the entry's reference.
 */
static void tbv_qp_sq_cancel_locked(struct tbv_qp *tqp,
				    struct tbv_sq_entry *e, bool *put)
{
	lockdep_assert_held(&tqp->lock);
	*put = !list_empty(&e->node);
	list_del_init(&e->node);
	tbv_qp_release_sendq_counted_locked(tqp, tbv_sq_entry_counted(e));
}

/*
 * The QP goes to RESET: every request still in posting order leaves
 * without a WC, as IB discards the work requests of a QP reset to RESET,
 * however they finish (the reset flushes the ones still queued). With no
 * request left to report, an error reported before the reset no longer
 * makes the later ones flush errors: a QP used again starts clean.
 */
static void tbv_qp_sq_discard_locked(struct tbv_qp *tqp)
{
	struct tbv_sq_entry *e;

	lockdep_assert_held(&tqp->lock);
	list_for_each_entry(e, &tqp->sq_order, node)
		e->discard = true;
	tqp->sq_flushing = false;
}

/*
 * The QP goes to RESET, in the hold of the lock that sets the state: a
 * new reset generation, so an error decided before now does nothing
 * (tbv_qp_mark_error_gen); the send queue discarded; the receive queue
 * emptied without WCs, as IB discards a reset QP's receive WQEs; and no
 * receive credits either way, nor the peer they came from. What RX holds
 * under rx_lock is cleared by tbv_qp_reset_finish.
 */
static u32 tbv_msg_nfrags(u32 total_len)
{
	return max_t(u32, DIV_ROUND_UP(total_len, TBV_NATIVE_DATA_MAX_PAYLOAD),
		     1u);
}

static u32 tbv_pace_compute_max_window(u32 bw_mbps, u64 rtt_us)
{
	u64 bdp_frames;

	if (!bw_mbps || !rtt_us)
		return TBV_PACE_MAX_WINDOW;
	bdp_frames = div_u64((u64)bw_mbps * rtt_us, 8ULL * 4096ULL) +
		     TBV_PACE_SLACK_FRAMES;
	return (u32)clamp_t(u64, bdp_frames, TBV_PACE_MIN_WINDOW,
			    TBV_PACE_MAX_WINDOW);
}

static void tbv_qp_pace_init_locked(struct tbv_qp *tqp, u32 bw_mbps)
{
	lockdep_assert_held(&tqp->lock);
	tqp->route_bw_mbps = bw_mbps;
	tqp->pace_window = TBV_PACE_INIT_WINDOW;
	tqp->pace_max_window = TBV_PACE_MAX_WINDOW;
	tqp->pace_inflight = 0;
	tqp->pace_rtt_us = 0;
	tqp->pace_acked_frames = 0;
	tqp->pace_last_reduce_ns = 0;
	tqp->read_resp_window = TBV_PACE_INIT_WINDOW;
	tqp->read_resp_inflight = 0;
	tqp->read_resp_acked_frames = 0;
	tqp->read_resp_last_reduce_ns = 0;
}

static bool tbv_qp_pace_can_admit_locked(u32 inflight, u32 window, u32 nfrags)
{
	if (!inflight)
		return true;
	return nfrags <= window && inflight <= window - nfrags;
}

static void tbv_pace_charge_locked(u32 *inflight, bool *charged, u32 nfrags,
				   u64 *sent_ns)
{
	if (*charged)
		return;
	*inflight += nfrags;
	*charged = true;
	if (sent_ns)
		*sent_ns = ktime_get_ns();
}

static void tbv_pace_uncharge_locked(u32 *inflight, bool *charged, u32 nfrags)
{
	if (!*charged)
		return;
	if (WARN_ON_ONCE(*inflight < nfrags))
		*inflight = 0;
	else
		*inflight -= nfrags;
	*charged = false;
}

static void tbv_pace_update_rtt_locked(struct tbv_qp *tqp, u64 sent_ns)
{
	u64 now_ns;
	u64 sample_us;

	lockdep_assert_held(&tqp->lock);
	if (!tqp->route_dst || !sent_ns)
		return;
	now_ns = ktime_get_ns();
	if (now_ns <= sent_ns)
		sample_us = 1;
	else
		sample_us = max_t(u64, div_u64(now_ns - sent_ns, 1000ULL),
				  1ULL);
	if (!tqp->pace_rtt_us)
		tqp->pace_rtt_us = sample_us;
	else
		tqp->pace_rtt_us = ((tqp->pace_rtt_us * 7ULL) + sample_us) >> 3;
	tqp->pace_max_window = tbv_pace_compute_max_window(tqp->route_bw_mbps,
							   tqp->pace_rtt_us);
	if (tqp->pace_window > tqp->pace_max_window)
		tqp->pace_window = tqp->pace_max_window;
	if (tqp->read_resp_window > tqp->pace_max_window)
		tqp->read_resp_window = tqp->pace_max_window;
}

static bool tbv_pace_backoff_locked(u32 *window, u64 *last_reduce_ns,
				    u64 rtt_us)
{
	u64 now_ns = ktime_get_ns();
	u64 min_gap_ns = max_t(u64, rtt_us * 1000ULL, 1000000ULL);
	u32 next_window;

	if (*last_reduce_ns && now_ns >= *last_reduce_ns &&
	    now_ns - *last_reduce_ns < min_gap_ns)
		return false;
	next_window = max_t(u32, *window >> 1, TBV_PACE_MIN_WINDOW);
	if (next_window == *window)
		return false;
	*window = next_window;
	*last_reduce_ns = now_ns;
	return true;
}

static void tbv_pace_aimd_locked(struct tbv_qp *tqp, u32 *window,
				 u32 *acked_frames, u64 *last_reduce_ns,
				 u32 max_window, u32 nfrags, bool congested,
				 bool clean)
{
	u32 cap = max_window ? max_window : TBV_PACE_MAX_WINDOW;

	lockdep_assert_held(&tqp->lock);
	if (!tqp->route_dst)
		return;
	if (!*window)
		*window = TBV_PACE_MIN_WINDOW;
	if (congested) {
		*acked_frames = 0;
		if (tbv_pace_backoff_locked(window, last_reduce_ns,
					    tqp->pace_rtt_us))
			atomic64_inc(&tqp->owner->data_wr_pace_backoff_ecn);
		return;
	}
	if (!clean)
		return;
	*acked_frames += nfrags;
	while (*acked_frames >= *window) {
		*acked_frames -= *window;
		if (*window < cap)
			(*window)++;
	}
	if (*window > cap)
		*window = cap;
}

static void tbv_qp_reset_locked(struct tbv_qp *tqp)
{
	struct tbv_send_ctx *send;
	struct tbv_read_ctx *read;
	struct tbv_read_resp_ctx *resp;

	lockdep_assert_held(&tqp->lock);
	WRITE_ONCE(tqp->reset_gen, tqp->reset_gen + 1);
	tbv_qp_sq_discard_locked(tqp);
	list_for_each_entry(send, &tqp->pending_sends, node) {
		send->pace_deferred = false;
		send->pace_charged = false;
	}
	list_for_each_entry(read, &tqp->pending_reads, node) {
		read->pace_deferred = false;
		read->pace_charged = false;
	}
	list_for_each_entry(resp, &tqp->pending_read_resps, node) {
		resp->pace_deferred = false;
		resp->pace_charged = false;
	}
	if (tqp->owner && tqp->recv_count)
		atomic_sub(tqp->recv_count, &tqp->owner->verbs_recv_wqes);
	/* A head peeked before the reset (dmabuf receive) is gone. */
	tqp->recv_popped += tqp->recv_count;
	if (tqp->recvq)
		memset(tqp->recvq, 0, tqp->recvq_size * sizeof(*tqp->recvq));
	tqp->recv_head = 0;
	tqp->recv_tail = 0;
	tqp->recv_count = 0;
	tqp->recv_credits_advertised = 0;
	tqp->remote_recv_credits = 0;
	tqp->early_remote_recv_credit_src_known = false;
	tqp->early_remote_recv_credit_src_qp = 0;
	WRITE_ONCE(tqp->dest_qp_known, false);
	WRITE_ONCE(tqp->route_dst, 0);
	WRITE_ONCE(tqp->route_via, 0);
	tbv_qp_pace_init_locked(tqp, 0);
}

/*
 * Numbers @send and queues it, last in posting order, and takes the
 * reference of its posting order entry; or fails as tbv_qp_sq_add_locked
 * does and leaves it alone.
 */
static int tbv_qp_queue_send_locked(struct tbv_qp *tqp,
				    struct tbv_send_ctx *send)
{
	int ret;

	lockdep_assert_held(&tqp->lock);
	ret = tbv_qp_sq_add_locked(tqp, &send->sqe, false, &send->psn);
	if (ret)
		return ret;
	send->gen = tqp->reset_gen;
	tbv_send_ctx_get(send);
	send->queued_jiffies = 0;
	send->first_queued_jiffies = 0;
	send->tx_progress_jiffies = jiffies;
	send->pending = true;
	send->retrying = false;
	send->rnr_waiting = false;
	send->retry_reason = TBV_SEND_POST_INITIAL;
	list_add_tail(&send->node, &tqp->pending_sends);
	return 0;
}

/*
 * Numbers @read and queues it, last in posting order, or fails as
 * tbv_qp_sq_add_locked does and leaves it alone.
 */
static int tbv_qp_queue_read(struct tbv_qp *tqp, struct tbv_read_ctx *read)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&tqp->lock, flags);
	ret = tbv_qp_sq_add_locked(tqp, &read->sqe, true, &read->psn);
	if (!ret) {
		tbv_read_ctx_get(read);
		read->queued_jiffies = 0;
		list_add_tail(&read->node, &tqp->pending_reads);
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	return ret;
}

static bool tbv_qp_queue_read_resp(struct tbv_qp *tqp,
				   struct tbv_read_resp_ctx *ctx, u32 gen,
				   bool *send_now)
{
	unsigned long flags;
	bool queued = false;
	bool deferred = false;
	bool admit = true;

	spin_lock_irqsave(&tqp->lock, flags);
	if (gen == tqp->reset_gen && !tqp->closing &&
	    tqp->state != IB_QPS_RESET && tqp->state != IB_QPS_ERR) {
		struct tbv_read_resp_ctx *pos;
		bool has_deferred = false;

		if (tqp->route_dst) {
			list_for_each_entry(pos, &tqp->pending_read_resps,
					    node) {
				if (pos->pace_deferred && !pos->closing) {
					has_deferred = true;
					break;
				}
			}
		}
		ctx->queued_jiffies = 0;
		ctx->held_jiffies = jiffies ?: 1;
		if (tqp->route_dst &&
		    (has_deferred ||
		     !tbv_qp_pace_can_admit_locked(tqp->read_resp_inflight,
						    tqp->read_resp_window,
						    ctx->nfrags))) {
			ctx->pace_deferred = true;
			deferred = true;
			admit = false;
			tbv_qp_schedule_timeout_locked(tqp);
		} else {
			ctx->pace_deferred = false;
			if (tqp->route_dst)
				tbv_pace_charge_locked(
					&tqp->read_resp_inflight,
					&ctx->pace_charged, ctx->nfrags,
					&ctx->sent_ns);
		}
		tbv_read_resp_ctx_get(ctx);
		list_add_tail(&ctx->node, &tqp->pending_read_resps);
		queued = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (deferred)
		atomic64_inc(&tqp->owner->data_read_resp_pace_deferred);
	if (send_now)
		*send_now = queued && admit;
	return queued;
}

/*
 * A READ that is taking new bytes is making progress, so its requester
 * timeout starts again. Armed once, one ack timeout has to cover the whole
 * transfer, and a large READ that is draining normally still expires.
 */
static void tbv_qp_restart_read_timeout(struct tbv_qp *tqp,
					struct tbv_read_ctx *read)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!list_empty(&read->node) && read->queued_jiffies) {
		read->queued_jiffies = jiffies;
		tbv_qp_schedule_timeout_locked(tqp);
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static void tbv_qp_arm_read_resp_timeout(struct tbv_qp *tqp,
					 struct tbv_read_resp_ctx *ctx)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!list_empty(&ctx->node) && !ctx->queued_jiffies) {
		ctx->queued_jiffies = jiffies ?: 1;
		tbv_qp_schedule_timeout_locked(tqp);
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static void tbv_qp_note_read_resp_sent(struct tbv_qp *tqp,
				       struct tbv_read_resp_ctx *ctx)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!list_empty(&ctx->node) && !ctx->closing) {
		ctx->response_sent = true;
		ctx->queued_jiffies = jiffies ?: 1;
		tbv_qp_schedule_timeout_locked(tqp);
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
}

enum tbv_unpost {
	/* Out of the queue, its PSN given back: the post fails. */
	TBV_UNPOST_DONE,
	/* Stays posted: its WC reports how it ends. */
	TBV_UNPOST_POSTED,
	/*
	 * Stays posted, but nothing would send it again: fail it, as a send
	 * whose retries are spent.
	 */
	TBV_UNPOST_FAIL,
};

/*
 * Whether a request whose first post failed with nothing of it sent can
 * leave without a trace: it is still the last one on its queue @head and
 * no request was numbered after it, so its PSN can be given back.
 * Otherwise a post that failed would leave a PSN the responder waits for
 * until the requests after it fail. The queue decides, not whether @node
 * is on some list: a flush or a timeout moves requests to a list of its
 * own under the lock and finishes them after, and owns them from then.
 */
static bool tbv_qp_can_unpost_locked(struct tbv_qp *tqp,
				     struct list_head *head,
				     struct list_head *node, u32 psn)
{
	lockdep_assert_held(&tqp->lock);
	return !list_empty(head) && head->prev == node &&
	       (tqp->send_psn & TBV_PSN_MASK) == tbv_psn_next(psn);
}

/*
 * What becomes of a send whose first post failed with nothing of it sent
 * (tbv_qp_unpost_send()); @can_unpost: it can leave without a trace
 * (tbv_qp_can_unpost_locked()); @waits: it found no path and its QP waits
 * unbound for a link to its host, or is still bound to a link that is
 * going away or resetting (tbv_qp_post_waits_locked()); @resends: its ACK
 * timer would send it again (retryable, QP running, an ACK timeout).
 *
 * A waiting QP with an ACK timer keeps the send posted, as one lost on the
 * way: the timer sends it again, each attempt without a path counting a
 * retry, so it leaves once a link to its host is back or ends in
 * RETRY_EXC_ERR, as the sends it had out do. A fresh send is always last
 * on its queue, so without this the post would fail with -ENOTCONN at
 * once while the sends before it still wait. The same holds between its
 * device being kept and the QP being moved or parked (its rail removing),
 * and while its link resets: the move or the binding to a link that comes
 * back sends it again at once, else the timer does.
 *
 * A waiting QP without an ACK timer has nothing that would send it again
 * (no timeout means no resend: fb07b41, eccaabb), so it is decided as on
 * any QP whose post found no path: taken back when it can be, the post
 * failing with -ENOTCONN and the QP still waiting (a ULP can post again
 * once the link is back), else failed as retries exhausted.
 */
static enum tbv_unpost tbv_unpost_send_decide(bool can_unpost, bool waits,
					      bool resends)
{
	if (waits && resends)
		return TBV_UNPOST_POSTED;
	if (can_unpost)
		return TBV_UNPOST_DONE;
	return resends ? TBV_UNPOST_POSTED : TBV_UNPOST_FAIL;
}

/*
 * Whether a READ request whose dispatch found no path or failed to send
 * goes back undispatched for the requester timeout to send again, instead
 * of failing: one @retried already (its first dispatch went out), as
 * before; or a first one whose QP @waits for a link and @resends (an ACK
 * timeout, running: tbv_qp_resends_after_reset_locked()); a send is kept
 * posted the same way (tbv_unpost_send_decide()); @waits
 * (tbv_qp_post_waits_locked()) is only set for a dispatch that found no
 * path. Without a timeout nothing would dispatch
 * it again: its post fails, as on any QP.
 */
static bool tbv_read_requeue_decide(bool retried, bool waits, bool resends)
{
	return retried || (waits && resends);
}

/*
 * The first post of @send failed with nothing of it sent. It leaves the
 * queue and posting order if it can (tbv_qp_can_unpost_locked()), unless
 * its QP waits for a link (@waits) and has an ACK timer. If not, it stays
 * posted, as a send lost on the way: its ACK timer sends it again within
 * the retry count; with no ACK timer, the caller fails it
 * (tbv_unpost_send_decide()); a send a flush already took has its WC from
 * the flush.
 */
static enum tbv_unpost tbv_qp_unpost_send(struct tbv_qp *tqp,
					  struct tbv_send_ctx *send, bool waits)
{
	enum tbv_unpost result = TBV_UNPOST_POSTED;
	unsigned long flags;
	bool put = false;

	spin_lock_irqsave(&tqp->lock, flags);
	if (send->ready || !send->pending) {
		/* Taken by a flush or completed: its WC tells. */
		goto out;
	}
	result = tbv_unpost_send_decide(
		tbv_qp_can_unpost_locked(tqp, &tqp->pending_sends, &send->node,
					 send->psn),
		waits,
		send->retryable && !tqp->closing &&
		tqp->state != IB_QPS_ERR &&
		tbv_qp_tx_timeout_jiffies_locked(tqp));
	if (result == TBV_UNPOST_DONE) {
		list_del_init(&send->node);
		list_del_init(&send->hold_node);
		send->pending = false;
		send->retrying = false;
		send->rnr_waiting = false;
		send->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &send->pace_charged,
					 send->nfrags);
		tbv_qp_release_sendq_counted_locked(tqp, &send->sq_counted);
		tbv_qp_sq_cancel_locked(tqp, &send->sqe, &put);
		tqp->send_psn = send->psn;
	} else if (result == TBV_UNPOST_POSTED) {
		tbv_send_mark_queued(send, jiffies);
		tbv_qp_schedule_timeout_locked(tqp);
	}
out:
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (put)
		tbv_sq_entry_put(&send->sqe);
	return result;
}

static void tbv_qp_drain_ready_sends_locked(struct tbv_qp *tqp,
					    struct list_head *complete)
{
	struct tbv_send_ctx *send;

	lockdep_assert_held(&tqp->lock);

	while (!list_empty(&tqp->pending_sends)) {
		send = list_first_entry(&tqp->pending_sends,
					struct tbv_send_ctx, node);
		if (!send->ready)
			break;
		list_move_tail(&send->node, complete);
		list_del_init(&send->hold_node);
		send->pending = false;
		send->retrying = false;
		send->rnr_waiting = false;
		send->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &send->pace_charged,
					 send->nfrags);
	}
}

/*
 * Completes the pending send numbered @psn with @status, unless it is
 * ready already, and moves the ready sends at the head to @complete.
 * Returns whether a send numbered @psn was pending; *@set_out, if given,
 * whether this call set its status (it was not ready yet).
 */
static bool tbv_qp_complete_send_ordered(struct tbv_qp *tqp, u32 psn,
					 int status, bool congested,
					 struct list_head *complete,
					 struct tbv_send_ctx **matched_out,
					 bool *set_out)
{
	struct tbv_send_ctx *send;
	unsigned long flags;
	bool found = false;
	bool set = false;

	if (matched_out)
		*matched_out = NULL;

	spin_lock_irqsave(&tqp->lock, flags);
	list_for_each_entry(send, &tqp->pending_sends, node) {
		if (send->psn != (psn & TBV_PSN_MASK))
			continue;

		found = true;
		if (matched_out && refcount_inc_not_zero(&send->refs))
			*matched_out = send;
		if (!send->ready) {
			if (!status && tqp->route_dst) {
				bool clean = !send->retries &&
					     !send->rnr_retries;

				if (send->sent_ns && clean)
					tbv_pace_update_rtt_locked(
						tqp, send->sent_ns);
				tbv_pace_aimd_locked(
					tqp, &tqp->pace_window,
					&tqp->pace_acked_frames,
					&tqp->pace_last_reduce_ns,
					tqp->pace_max_window,
					send->nfrags, congested, clean);
			}
			send->ready = true;
			send->completion_status = status;
			send->retrying = false;
			send->rnr_waiting = false;
			send->pace_deferred = false;
			tbv_pace_uncharge_locked(&tqp->pace_inflight,
						 &send->pace_charged,
						 send->nfrags);
			set = true;
		}
		break;
	}
	if (set_out)
		*set_out = set;
	if (!found) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return false;
	}

	tbv_qp_drain_ready_sends_locked(tqp, complete);
	spin_unlock_irqrestore(&tqp->lock, flags);
	return true;
}

/*
 * The first dispatch of @read failed with nothing of it sent: it leaves
 * the queue and posting order if it can (tbv_qp_can_unpost_locked()), and
 * the post fails. Returns false when it cannot; the caller fails it with a
 * WC instead.
 */
static bool tbv_qp_unpost_read(struct tbv_qp *tqp, struct tbv_read_ctx *read)
{
	unsigned long flags;
	bool unposted = false;
	bool put = false;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!read->ready &&
	    tbv_qp_can_unpost_locked(tqp, &tqp->pending_reads, &read->node,
				     read->psn)) {
		list_del_init(&read->node);
		if (read->dispatched) {
			read->dispatched = false;
			if (tqp->reads_inflight)
				tqp->reads_inflight--;
		}
		read->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &read->pace_charged,
					 read->nfrags);
		tbv_qp_release_sendq_counted_locked(tqp, &read->sq_counted);
		tbv_qp_sq_cancel_locked(tqp, &read->sqe, &put);
		tqp->send_psn = read->psn;
		unposted = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (put)
		tbv_sq_entry_put(&read->sqe);
	return unposted;
}

static bool tbv_qp_unqueue_read(struct tbv_qp *tqp, struct tbv_read_ctx *read)
{
	struct tbv_read_ctx *pos;
	unsigned long flags;
	bool found = false;
	bool uncharged = false;

	spin_lock_irqsave(&tqp->lock, flags);
	list_for_each_entry(pos, &tqp->pending_reads, node) {
		if (pos != read)
			continue;
		list_del_init(&read->node);
		if (read->dispatched) {
			read->dispatched = false;
			if (tqp->reads_inflight)
				tqp->reads_inflight--;
		}
		read->pace_deferred = false;
		uncharged = read->pace_charged;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &read->pace_charged,
					 read->nfrags);
		found = true;
		break;
	}
	if (found && tqp->route_dst && uncharged && !tqp->closing &&
	    tqp->state != IB_QPS_RESET && tqp->state != IB_QPS_ERR) {
		bool kick = false;

		list_for_each_entry(pos, &tqp->pending_reads, node) {
			if (!pos->ready && !pos->dispatched) {
				tqp->reads_redispatch = true;
				kick = true;
				break;
			}
		}
		if (!kick && !list_empty(&tqp->held_sends))
			kick = true;
		if (kick) {
			if (tbv_qp_tx_timeout_jiffies_locked(tqp))
				tbv_qp_schedule_timeout_now_locked(tqp);
			else
				tbv_qp_schedule_timeout_delay_locked(tqp, 1,
								     true);
		}
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	return found;
}

static bool tbv_qp_complete_read_ordered(struct tbv_qp *tqp,
					 struct tbv_read_ctx *read,
					 int status)
{
	LIST_HEAD(complete);
	struct tbv_read_ctx *pos;
	unsigned long flags;
	bool found = false;

	spin_lock_irqsave(&tqp->lock, flags);
	list_for_each_entry(pos, &tqp->pending_reads, node) {
		if (pos != read)
			continue;
		if (!read->ready) {
			if (!status && tqp->route_dst) {
				bool clean = !read->retries &&
					     !read->busy_expiries;

				if (read->sent_ns && clean)
					tbv_pace_update_rtt_locked(
						tqp, read->sent_ns);
				tbv_pace_aimd_locked(
					tqp, &tqp->pace_window,
					&tqp->pace_acked_frames,
					&tqp->pace_last_reduce_ns,
					tqp->pace_max_window,
					read->nfrags, read->congested, clean);
			}
			read->ready = true;
			read->completion_status = status;
			read->pace_deferred = false;
			tbv_pace_uncharge_locked(&tqp->pace_inflight,
						 &read->pace_charged,
						 read->nfrags);
		}
		found = true;
		break;
	}
	if (!found) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return false;
	}

	while (!list_empty(&tqp->pending_reads)) {
		pos = list_first_entry(&tqp->pending_reads,
				       struct tbv_read_ctx, node);
		if (!pos->ready)
			break;
		list_move_tail(&pos->node, &complete);
		if (pos->dispatched) {
			pos->dispatched = false;
			if (tqp->reads_inflight)
				tqp->reads_inflight--;
		}
		pos->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &pos->pace_charged,
					 pos->nfrags);
	}
	spin_unlock_irqrestore(&tqp->lock, flags);

	while (!list_empty(&complete)) {
		pos = list_first_entry(&complete, struct tbv_read_ctx, node);

		list_del_init(&pos->node);
		tbv_read_complete(pos, pos->completion_status);
		tbv_read_ctx_put(pos);
	}
	return true;
}

static bool tbv_qp_note_rnr_ack(struct tbv_qp *tqp, u32 psn,
				struct list_head *complete,
				struct tbv_send_ctx **matched_out)
{
	struct tbv_send_ctx *send, *tmp;
	unsigned long flags;
	unsigned long delay;
	bool matched = false;

	if (matched_out)
		*matched_out = NULL;

	spin_lock_irqsave(&tqp->lock, flags);
	delay = tbv_rnr_timer_jiffies(tqp->attr.min_rnr_timer);
	list_for_each_entry_safe(send, tmp, &tqp->pending_sends, node) {
		if (send->psn != (psn & TBV_PSN_MASK))
			continue;

		matched = true;
		if (matched_out && refcount_inc_not_zero(&send->refs))
			*matched_out = send;
		if (tbv_send_rnr_retry_exhausted(send) || tqp->closing ||
		    tqp->state == IB_QPS_ERR) {
			if (!send->ready) {
				send->ready = true;
				send->completion_status = -EAGAIN;
				send->retrying = false;
				send->rnr_waiting = false;
				send->pace_deferred = false;
				tbv_pace_uncharge_locked(&tqp->pace_inflight,
							 &send->pace_charged,
							 send->nfrags);
			}
			tbv_qp_drain_ready_sends_locked(tqp, complete);
			break;
		}

		send->rnr_waiting = true;
		send->retrying = false;
		send->sent_ns = 0;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &send->pace_charged,
					 send->nfrags);
		tbv_send_mark_queued(send, jiffies);
		if (tbv_send_rnr_waits_for_recv_credit(send)) {
			if (tqp->remote_recv_credits)
				tbv_qp_schedule_timeout_now_locked(tqp);
		} else {
			tbv_qp_schedule_timeout_delay_locked(tqp, delay, true);
		}
		break;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	return matched;
}

static bool tbv_qp_send_retry_pending(struct tbv_qp *tqp,
				      struct tbv_send_ctx *send)
{
	unsigned long flags;
	bool pending;

	spin_lock_irqsave(&tqp->lock, flags);
	pending = send->pending && !tqp->closing && tqp->state != IB_QPS_ERR &&
		  !send->rnr_waiting && !atomic_read(&send->tx_pending);
	if (!pending)
		send->retrying = false;
	spin_unlock_irqrestore(&tqp->lock, flags);
	return pending;
}

static bool tbv_qp_ack_is_late_duplicate(struct tbv_qp *tqp, u32 psn)
{
	unsigned long flags;
	bool late;

	spin_lock_irqsave(&tqp->lock, flags);
	late = tbv_psn_delta(psn & TBV_PSN_MASK, tqp->send_psn) < 0;
	spin_unlock_irqrestore(&tqp->lock, flags);
	return late;
}

static struct tbv_read_ctx *tbv_qp_find_read_get(struct tbv_qp *tqp, u32 psn,
						 u32 gen)
{
	struct tbv_read_ctx *read, *found = NULL;
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (gen != tqp->reset_gen) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return NULL;
	}
	list_for_each_entry(read, &tqp->pending_reads, node) {
		if (read->psn != psn)
			continue;
		if (refcount_inc_not_zero(&read->refs))
			found = read;
		break;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	return found;
}

static struct tbv_read_resp_ctx *tbv_qp_take_read_resp(struct tbv_qp *tqp,
						       u32 psn, u32 gen)
{
	struct tbv_read_resp_ctx *ctx, *found = NULL;
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (gen != tqp->reset_gen) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return NULL;
	}
	list_for_each_entry(ctx, &tqp->pending_read_resps, node) {
		if (ctx->req.psn != psn)
			continue;
		list_del_init(&ctx->node);
		ctx->closing = true;
		ctx->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->read_resp_inflight,
					 &ctx->pace_charged, ctx->nfrags);
		found = ctx;
		break;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	return found;
}

/*
 * A READ request arrived again for @psn, which this responder has already
 * taken: the requester's timeout expired before the response was complete.
 * If the response is still held (no READ_ACK OK yet), send it again now;
 * the requester takes each byte once, by PSN and fragment offset. If it is
 * not held, the requester already acknowledged it and the request is a
 * stale copy: nothing to do.
 */
static bool tbv_qp_retry_read_resp(struct tbv_qp *tqp, u32 psn, u32 gen)
{
	struct tbv_read_resp_ctx *ctx;
	unsigned long flags;
	unsigned long timeout;
	bool found = false;

	spin_lock_irqsave(&tqp->lock, flags);
	if (gen != tqp->reset_gen) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return false;
	}
	list_for_each_entry(ctx, &tqp->pending_read_resps, node) {
		if (ctx->req.psn != psn)
			continue;
		if (!ctx->closing && !ctx->pace_deferred) {
			timeout = tbv_read_resp_retry_jiffies(
				tbv_qp_tx_timeout_jiffies_locked(tqp));
			ctx->queued_jiffies = timeout ?
					      jiffies - timeout : 1;
			ctx->rerequested = true;
			ctx->sent_ns = 0;
			tbv_qp_schedule_timeout_now_locked(tqp);
			found = true;
		}
		break;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	return found;
}

static void tbv_qp_cancel_read_resps(struct tbv_qp *tqp, struct list_head *flush)
{
	struct tbv_read_resp_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	list_for_each_entry(ctx, &tqp->pending_read_resps, node) {
		ctx->closing = true;
		ctx->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->read_resp_inflight,
					 &ctx->pace_charged, ctx->nfrags);
	}
	list_splice_init(&tqp->pending_read_resps, flush);
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static void tbv_qp_flush_sends(struct tbv_qp *tqp, struct list_head *flush)
{
	struct tbv_send_ctx *send;
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	list_for_each_entry(send, &tqp->pending_sends, node) {
		if (!send->ready) {
			send->ready = true;
			send->completion_status = -ECANCELED;
		}
		list_del_init(&send->hold_node);
		send->pending = false;
		send->retrying = false;
		send->rnr_waiting = false;
		send->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &send->pace_charged,
					 send->nfrags);
	}
	list_splice_init(&tqp->pending_sends, flush);
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static void tbv_qp_flush_reads(struct tbv_qp *tqp, struct list_head *flush)
{
	unsigned long flags;
	struct tbv_read_ctx *read;

	spin_lock_irqsave(&tqp->lock, flags);
	list_for_each_entry(read, &tqp->pending_reads, node) {
		read->dispatched = false;
		read->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &read->pace_charged,
					 read->nfrags);
	}
	tqp->reads_inflight = 0;
	list_splice_init(&tqp->pending_reads, flush);
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static void tbv_cancel_send_ctx_packets(struct tbv_send_ctx *send)
{
	struct tbv_qp *tqp;
	struct tbv_path **paths;
	struct tbv_path *own;
	u32 path_count = 0;
	u32 i;

	/* Unbound too: its frames may wait on the links to its host. */
	if (!send || !send->tqp)
		return;
	if (tbv_dmabuf_verbs_enabled()) {
		tbv_dmabuf_cancel(send);
		return;
	}

	tqp = send->tqp;
	/*
	 * Even without striping a send may have left on another link to the
	 * host, when its QP's own link was down (see
	 * tbv_select_native_data_path_for_qp_locked()).
	 */
	path_count = tbv_get_qp_cancel_paths(tqp, &paths, &own);
	if (!paths) {
		/* None holds frames, or no memory: the QP's own rail. */
		if (own) {
			tbv_path_cancel_data_owner_ctx(own, send);
			tbv_release_path_refs(&own, 1);
		}
		return;
	}

	for (i = 0; i < path_count; i++)
		tbv_path_cancel_data_owner_ctx(paths[i], send);
	tbv_put_qp_cancel_paths(paths, path_count);
}

static void tbv_cancel_read_ctx_packets(struct tbv_read_ctx *read)
{
	struct tbv_path **paths;
	struct tbv_qp *tqp;
	struct tbv_path *own;
	u32 path_count;
	u32 i;

	if (!read || !read->tqp)
		return;
	tqp = read->tqp;
	/* The request may have left on another link to the host. */
	path_count = tbv_get_qp_cancel_paths(tqp, &paths, &own);
	if (!paths) {
		if (own) {
			tbv_path_cancel_data_done_ctx(own, tbv_read_tx_done,
						      read);
			tbv_release_path_refs(&own, 1);
		}
		return;
	}
	for (i = 0; i < path_count; i++)
		tbv_path_cancel_data_done_ctx(paths[i], tbv_read_tx_done,
					      read);
	tbv_put_qp_cancel_paths(paths, path_count);
}

static bool tbv_rail_get_data_ready_locked(struct tbv_rail *rail)
{
	if (!tbv_rail_data_ready(rail) || rail->removing ||
	    READ_ONCE(rail->path.rx_dead))
		return false;

	refcount_inc(&rail->refcnt);
	return true;
}

static u32 tbv_rail_pending_data_frames(struct tbv_rail *rail)
{
	struct tbv_path *path = &rail->path;
	s64 pending;

	pending = atomic64_read(&path->data_tx_enqueued) -
		  atomic64_read(&path->data_tx_completed);
	if (pending <= 0)
		return 0;
	if (pending > U32_MAX)
		return U32_MAX;
	return (u32)pending;
}

static u32 tbv_qp_rr_distance(u32 rail_id, u32 next_rail_id)
{
	if (rail_id >= next_rail_id)
		return rail_id - next_rail_id;
	return U32_MAX - next_rail_id + 1 + rail_id;
}

static bool tbv_ibdev_rail_publish_ready_locked(struct tbv_state *state,
						struct tbv_rail *rail)
{
	struct tbv_peer *peer;

	if (!state)
		return false;
	lockdep_assert_held(&state->lock);
	if (!rail || rail->removing)
		return false;
	peer = rail->peer;
	if (!peer)
		return false;

	return tbv_rail_data_ready(rail);
}

/*
 * A rail a routed QP's frames may take: it carries routes now
 * (tbv_route_rail_heard_locked()), and no other live rail of its link is
 * exclusive (tbv_route_link_exclusive_locked()): while the neighbour's
 * flag reaches the rails of a link one at a time, the far end refuses
 * routed frames on all of them already, and a QP moved to one would move
 * again.
 */
static bool tbv_rail_routed_ok_locked(const struct tbv_rail *rail)
{
	return tbv_route_rail_heard_locked(rail) &&
	       !tbv_route_link_exclusive_locked(rail->peer);
}

/* A rail a QP may bind to: data-ready and published as an ib_device. */
static bool tbv_rail_bindable_locked(struct tbv_rail *rail)
{
	return tbv_rail_data_ready(rail) && !rail->removing &&
	       (!tbv_dmabuf_verbs_enabled() || tbv_dmabuf_rail_ready(rail)) &&
	       READ_ONCE(rail->ibdev);
}

/*
 * The least loaded published, data-ready rail of one peer; for a @routed
 * QP, among those that carry routes now (tbv_rail_routed_ok_locked(),
 * so never one of an exclusive link). Takes a rail reference and counts
 * the QP binding.
 */
static struct tbv_rail *
tbv_select_peer_rail_locked(struct tbv_peer *peer, bool routed, bool *counted)
{
	struct tbv_rail *rail;
	struct tbv_rail *best = NULL;
	u32 best_qps = U32_MAX;
	u32 best_pending = U32_MAX;
	u32 best_rr_distance = U32_MAX;
	u32 best_rail_id = U32_MAX;
	u32 next_rail_id;

	lockdep_assert_held(&peer->state->lock);

	*counted = false;
	next_rail_id = peer->native_qp_rr_rail_id;
	list_for_each_entry(rail, &peer->rails, node) {
		u32 qps;
		u32 pending;
		u32 rr_distance;

		if (!tbv_rail_bindable_locked(rail) ||
		    (routed && !tbv_rail_routed_ok_locked(rail)))
			continue;

		qps = max_t(int, atomic_read(&rail->native_qp_bind_count), 0);
		pending = tbv_rail_pending_data_frames(rail);
		rr_distance = tbv_qp_rr_distance(rail->rail_id, next_rail_id);
		if (!best || qps < best_qps ||
		    (qps == best_qps &&
		     (pending < best_pending ||
		      (pending == best_pending &&
		       (rr_distance < best_rr_distance ||
			(rr_distance == best_rr_distance &&
			 rail->rail_id < best_rail_id)))))) {
			best = rail;
			best_qps = qps;
			best_pending = pending;
			best_rr_distance = rr_distance;
			best_rail_id = rail->rail_id;
		}
	}

	if (!best)
		return NULL;

	refcount_inc(&best->refcnt);
	atomic_inc(&best->native_qp_bind_count);
	peer->native_qp_rr_rail_id = best->rail_id + 1;
	*counted = true;
	return best;
}

static struct tbv_rail *
tbv_select_qp_rail_locked(struct tbv_ibdev *dev, bool gsi, bool *counted)
{
	struct tbv_rail *home = dev->rail;

	lockdep_assert_held(&dev->state->lock);

	*counted = false;
	/*
	 * No rail of its own to bind to, kept without a link or with its link
	 * resetting: the caller decides whether the QP is created unbound
	 * (tbv_qp_creates_unbound_locked()).
	 */
	if (!home || home->removing)
		return NULL;

	if (gsi) {
		refcount_inc(&home->refcnt);
		return home;
	}

	if (!home->peer)
		return NULL;
	return tbv_select_peer_rail_locked(home->peer, false, counted);
}

/*
 * Whether @dev's own link can take a new data QP now, as
 * tbv_select_qp_rail_locked() binds one: the device has a rail that is not
 * going away; its link has a bindable rail.
 */
static bool tbv_ibdev_link_bindable_locked(const struct tbv_ibdev *dev)
{
	struct tbv_rail *home = dev->rail;
	struct tbv_rail *rail;

	lockdep_assert_held(&dev->state->lock);

	if (!home || home->removing || !home->peer)
		return false;
	list_for_each_entry(rail, &home->peer->rails, node)
		if (tbv_rail_bindable_locked(rail))
			return true;
	return false;
}

/*
 * Whether a QP of @dev, which found no rail at create, is created unbound
 * rather than failing with -ENOTCONN. rdma_cm picks the first device whose
 * GID table holds the source address and does not read the port state, and
 * every device keeps the RoCE netdev's GIDs whether its link is up,
 * resetting or gone, so that device gets new connections; it is also the
 * one that takes every received MAD (tbv_mad_ibdev_locked()), so a passive
 * connection is made there whatever link the REQ came on. So a device with
 * no bindable link of its own creates the QP unbound: kept without a link,
 * or linked with its rail going away (removing) or no rail of its link
 * ready. Such a QP binds by destination at INIT->RTR, to a link to that
 * host on any device (tbv_qp_select_dest_rail_locked(); routed QPs through
 * the routing table as any other), and is then a QP of @dev on another
 * device's link, as one routed there; if that is @dev's own link, back by
 * then, it is one of @dev's QPs as any other. Until RTR it holds no rail,
 * so neither the removal of @dev's rail nor its return touches it. Not a
 * GSI QP (bound to its device's own link), not with DMA-BUF verbs (a
 * transfer runs on the bound rail, and such a QP never moves or waits),
 * not on a software loopback device (it never routes by destination), and
 * not on a device being unregistered.
 */
static bool tbv_qp_creates_unbound_locked(const struct tbv_ibdev *dev,
					  bool gsi)
{
	lockdep_assert_held(&dev->state->lock);

	return !tbv_ibdev_link_bindable_locked(dev) && !dev->dying &&
	       dev->xdomain && !gsi && !tbv_dmabuf_verbs_enabled();
}

/*
 * Whether INIT->RTR fails for @tqp, which routing by destination gives no
 * rail (@binds false: not routed, as without a GRH). A QP created unbound
 * (tbv_qp_creates_unbound_locked()) binds only to its destination;
 * without one it would reach RTS with no link and no host to wait for. A
 * QP unbound since create has no last host, so the unpark work leaves it
 * alone, and only modify_qp binds it: its rail does not change under this
 * read. A bound QP, or one waiting for a link to its last host, is decided
 * as before.
 */
static bool tbv_qp_rtr_needs_dest(const struct tbv_qp *tqp, bool binds)
{
	return !binds && !READ_ONCE(tqp->rail) && !tqp->last_host_known;
}

/*
 * Whether @tqp's link goes to the host @rail's link goes to, for a caller
 * without state->lock or post_lock. tqp->rail may change under it
 * (tbv_qp_routed_rebind_locked(), tbv_qp_release_foreign_rail()); the old
 * rail keeps its binding reference, so it stays allocated, until an RCU
 * grace period after the change.
 */
static bool tbv_qp_rail_same_host(struct tbv_qp *tqp,
				  const struct tbv_rail *rail)
{
	const struct tbv_rail *own;
	bool same;

	rcu_read_lock();
	own = READ_ONCE(tqp->rail);
	same = own && !memcmp(own->peer->remote_host_id,
			      rail->peer->remote_host_id, 16);
	rcu_read_unlock();
	return same;
}

static void tbv_rail_release_binding(struct tbv_rail *rail, bool counted)
{
	if (!rail)
		return;
	if (counted)
		atomic_dec(&rail->native_qp_bind_count);
	tbv_rail_put(rail);
}

static void tbv_qp_unbind_rail(struct tbv_qp *tqp)
{
	if (!tqp->rail)
		return;

	tbv_rail_release_binding(tqp->rail, tqp->rail_binding_counted);
	tqp->rail_binding_counted = false;
	tqp->rail = NULL;
}

static bool tbv_peer_is_self_locked(const struct tbv_peer *peer)
{
	return peer->remote_host_known &&
	       !memcmp(peer->remote_host_id, peer->state->native_host_id,
		       sizeof(peer->remote_host_id));
}

static bool tbv_peer_same_nhi(const struct tbv_peer *a,
			      const struct tbv_peer *b)
{
	return a && b && a->xd && b->xd && a->xd->tb == b->xd->tb;
}

/* Whether the QP's destination GID is one of this host's own GIDs. */
static bool tbv_dgid_is_local(struct tbv_ibdev *dev, const union ib_gid *dgid)
{
	const struct ib_gid_attr *gid_attr;

	gid_attr = rdma_find_gid_by_port(&dev->base, dgid,
					 IB_GID_TYPE_ROCE_UDP_ENCAP, 1, NULL);
	if (IS_ERR(gid_attr))
		gid_attr = rdma_find_gid_by_port(&dev->base, dgid,
						 IB_GID_TYPE_ROCE, 1, NULL);
	if (IS_ERR(gid_attr))
		return false;
	rdma_put_gid_attr(gid_attr);
	return true;
}

static bool tbv_ah_dgid_is_local(struct tbv_ibdev *dev,
				 const struct rdma_ah_attr *ah)
{
	if (!(rdma_ah_get_ah_flags(ah) & IB_AH_GRH))
		return false;
	return tbv_dgid_is_local(dev, &rdma_ah_read_grh(ah)->dgid);
}

static bool tbv_peer_has_gid_locked(const struct tbv_peer *peer,
				    const union ib_gid *gid)
{
	u32 i;

	for (i = 0; i < peer->remote_gid_count; i++)
		if (!memcmp(peer->remote_gids[i], gid->raw, sizeof(gid->raw)))
			return true;
	return false;
}

/* How long a MAD sender's host is used after its last MAD. */
#define TBV_MAD_SRC_MAX_AGE_MS (5 * 60 * 1000)

static bool tbv_mad_src_fresh(const struct tbv_mad_src *src)
{
	return src->used &&
	       time_before(jiffies, src->seen +
			   msecs_to_jiffies(TBV_MAD_SRC_MAX_AGE_MS));
}

/*
 * Notes that a MAD from @gid came in on a link to @host, straight from it:
 * the GID's entry, else a free one, else the one heard from longest ago.
 */
static void tbv_mad_src_note_locked(struct tbv_state *state,
				    const union ib_gid *gid, const u8 host[16])
{
	struct tbv_mad_src *slot = NULL;
	struct tbv_mad_src *src;
	u32 i;

	lockdep_assert_held(&state->lock);

	for (i = 0; i < TBV_MAD_SRCS; i++) {
		src = &state->mad_srcs[i];
		if (src->used && !memcmp(src->gid, gid->raw, 16)) {
			slot = src;
			break;
		}
		if (!slot || (slot->used &&
			      (!src->used || time_before(src->seen, slot->seen))))
			slot = src;
	}
	memcpy(slot->gid, gid->raw, 16);
	memcpy(slot->host, host, 16);
	slot->seen = jiffies;
	slot->used = true;
}

/*
 * The host whose link the last MAD from @gid came in on, if that was less
 * than TBV_MAD_SRC_MAX_AGE_MS ago; an older entry is dropped.
 */
static bool tbv_mad_src_host_locked(struct tbv_state *state,
				    const union ib_gid *gid, u8 host[16])
{
	struct tbv_mad_src *src;
	u32 i;

	lockdep_assert_held(&state->lock);

	for (i = 0; i < TBV_MAD_SRCS; i++) {
		src = &state->mad_srcs[i];
		if (!src->used || memcmp(src->gid, gid->raw, 16))
			continue;
		if (!tbv_mad_src_fresh(src)) {
			src->used = false;
			return false;
		}
		memcpy(host, src->host, 16);
		return true;
	}
	return false;
}

/*
 * Drops the MAD senders noted for @host once no link leads to it: its last
 * link went (tbv_peer_put()), or the links to it now carry another host ID
 * (it restarted). Other hosts' entries stay.
 */
void tbv_ibdev_forget_host_locked(struct tbv_state *state, const u8 host[16])
{
	struct tbv_peer *peer;
	u32 i;

	lockdep_assert_held(&state->lock);

	list_for_each_entry(peer, &state->peers, node)
		if (peer->remote_host_known &&
		    !memcmp(peer->remote_host_id, host, 16))
			return;
	for (i = 0; i < TBV_MAD_SRCS; i++)
		if (state->mad_srcs[i].used &&
		    !memcmp(state->mad_srcs[i].host, host, 16))
			state->mad_srcs[i].used = false;
}

/*
 * The host that owns @dgid. This host when the GID is local. Otherwise the
 * host whose HOST_INFO lists it; failing that, the host whose link the last
 * MAD from @dgid came in on, if recent (tbv_mad_src_host_locked()); every
 * MAD goes to one device (tbv_mad_ibdev_locked()); its link need not lead
 * to the sender, so its replies and the passive side's QPs find the client
 * this way. Failing that, the one candidate host: one that has not said
 * which GIDs it owns (a build without HOST_INFO) or said it owns more than
 * it sent. With several candidates, the host behind @home, the link of the
 * QP's device, if it is one. Sets @gid_missed when no host lists the GID.
 */
static bool tbv_resolve_dest_host_locked(struct tbv_state *state,
					 const union ib_gid *dgid, bool local,
					 const struct tbv_peer *home,
					 u8 host[16], bool *gid_missed)
{
	const struct tbv_peer *candidate = NULL;
	bool several_candidates = false;
	bool home_candidate = false;
	struct tbv_peer *pos;
	bool found = false;

	lockdep_assert_held(&state->lock);

	*gid_missed = false;
	if (local) {
		memcpy(host, state->native_host_id, 16);
		return true;
	}

	list_for_each_entry(pos, &state->peers, node) {
		if (!pos->remote_host_known || tbv_peer_is_self_locked(pos))
			continue;
		if (pos->host_info == TBV_HOST_INFO_KNOWN) {
			if (tbv_peer_has_gid_locked(pos, dgid)) {
				if (found &&
				    memcmp(host, pos->remote_host_id, 16)) {
					pr_warn_ratelimited("GID %pI6 is claimed by two hosts\n",
							    dgid->raw);
					return false;
				}
				memcpy(host, pos->remote_host_id, 16);
				found = true;
				continue;
			}
			if (!pos->host_info_truncated)
				continue;
		}
		if (!candidate)
			candidate = pos;
		else if (memcmp(candidate->remote_host_id,
				pos->remote_host_id, 16))
			several_candidates = true;
		if (pos == home)
			home_candidate = true;
	}
	if (found)
		return true;

	*gid_missed = true;
	if (tbv_mad_src_host_locked(state, dgid, host))
		return true;
	if (candidate && !several_candidates) {
		memcpy(host, candidate->remote_host_id, 16);
		return true;
	}
	if (home_candidate) {
		memcpy(host, home->remote_host_id, 16);
		return true;
	}
	return false;
}

/*
 * The link (peer) to @host for a QP: one with a bindable rail (for a
 * @routed QP, one that carries routes now, as tbv_select_peer_rail_locked()
 * takes), those on @home's NHI first, then the one with the fewest bound
 * QPs, not counting the QP's own binding (@own, @own_counted). Never @skip.
 */
static struct tbv_peer *
tbv_pick_peer_for_host_locked(struct tbv_state *state, const u8 host[16],
			      const struct tbv_peer *home,
			      const struct tbv_rail *own, bool own_counted,
			      const struct tbv_peer *skip, bool routed)
{
	struct tbv_peer *chosen = NULL;
	bool chosen_near = false;
	u32 chosen_qps = U32_MAX;
	struct tbv_peer *pos;
	struct tbv_rail *rail;

	lockdep_assert_held(&state->lock);

	list_for_each_entry(pos, &state->peers, node) {
		bool ready = false;
		bool near;
		u32 qps = 0;

		if (pos == skip || !pos->remote_host_known ||
		    memcmp(pos->remote_host_id, host, 16))
			continue;
		list_for_each_entry(rail, &pos->rails, node) {
			qps += max_t(int,
				     atomic_read(&rail->native_qp_bind_count), 0);
			ready |= tbv_rail_bindable_locked(rail) &&
				 (!routed || tbv_rail_routed_ok_locked(rail));
		}
		if (!ready)
			continue;
		if (own && own_counted && own->peer == pos && qps)
			qps--;
		near = tbv_peer_same_nhi(pos, home);
		if (!chosen || (near && !chosen_near) ||
		    (near == chosen_near && qps < chosen_qps)) {
			chosen = pos;
			chosen_near = near;
			chosen_qps = qps;
		}
	}
	return chosen;
}

/* The longest one modify_qp spends asking hosts for their GIDs. */
#define TBV_HOST_INFO_REFRESH_BUDGET_MS 700
#define TBV_HOST_INFO_REFRESH_MAX_HOSTS 8

/*
 * Asks the other hosts this host links to for their current GIDs, for a
 * destination GID none of them listed: one link per host, skipping links
 * busy with another exchange and UNSUPPORTED peers still in their backoff,
 * and starting no query after TBV_HOST_INFO_REFRESH_BUDGET_MS.
 */
static void tbv_refresh_host_info(struct tbv_state *state)
{
	unsigned long deadline = jiffies +
				 msecs_to_jiffies(TBV_HOST_INFO_REFRESH_BUDGET_MS);
	u8 asked[TBV_HOST_INFO_REFRESH_MAX_HOSTS][16];
	u32 nasked = 0;
	u32 next_id = 0;

	while (nasked < ARRAY_SIZE(asked) && time_before(jiffies, deadline)) {
		struct tbv_peer *peer = NULL;
		struct tbv_peer *pos;
		u8 host[16];
		u32 i;

		mutex_lock(&state->lock);
		list_for_each_entry(pos, &state->peers, node) {
			if (pos->peer_id < next_id || !pos->xd ||
			    !pos->remote_host_known ||
			    tbv_peer_is_self_locked(pos) ||
			    (pos->host_info == TBV_HOST_INFO_UNSUPPORTED &&
			     time_before(jiffies, pos->host_info_retry_at)))
				continue;
			for (i = 0; i < nasked && i < ARRAY_SIZE(asked); i++)
				if (!memcmp(asked[i], pos->remote_host_id, 16))
					break;
			if (i < nasked)
				continue;
			if (!peer || pos->peer_id < peer->peer_id)
				peer = pos;
		}
		if (peer) {
			refcount_inc(&peer->refcnt);
			memcpy(host, peer->remote_host_id, 16);
		}
		mutex_unlock(&state->lock);
		if (!peer)
			return;

		next_id = peer->peer_id + 1;
		if (!tbv_native_control_query_host_info(state, peer, false))
			memcpy(asked[nasked++], host, 16);
		tbv_peer_put(state, peer);
	}
}

/*
 * Whether a QP's binding follows its destination: a connected (not GSI) QP
 * with a GRH, on a link with an XDomain (software loopback links keep the
 * binding they were created with).
 */
static bool tbv_qp_routes_by_dest(const struct tbv_qp *tqp,
				  const struct tbv_ibdev *dev,
				  const struct rdma_ah_attr *ah)
{
	return tqp->type != IB_QPT_GSI &&
	       (rdma_ah_get_ah_flags(ah) & IB_AH_GRH) && dev->xdomain;
}

/*
 * Before a QP is routed, without locks: whether its destination GID is this
 * host's, and when no host lists the GID, one bounded refresh of the other
 * hosts' GIDs (a host may have gained it since it said).
 */
static bool tbv_qp_prepare_dest(struct tbv_ibdev *dev,
				const struct rdma_ah_attr *ah)
{
	struct tbv_state *state = dev->state;
	bool gid_missed;
	u8 host[16];

	if (tbv_ah_dgid_is_local(dev, ah))
		return true;

	mutex_lock(&state->lock);
	tbv_resolve_dest_host_locked(state, &rdma_ah_read_grh(ah)->dgid, false,
				     dev->rail ? dev->rail->peer : NULL, host,
				     &gid_missed);
	if (gid_missed) {
		u16 node;

		/* A host further away, known from its advertisements. */
		gid_missed = !tbv_route_find_gid_locked(
			state, rdma_ah_read_grh(ah)->dgid.raw, host, &node);
	}
	mutex_unlock(&state->lock);
	if (gid_missed)
		tbv_refresh_host_info(state);
	return false;
}

/*
 * When the QP's destination host has no usable direct link, or a test rule
 * sends its traffic through a neighbour (route_force in debugfs), the QP is
 * routed: bound to the links of the next hop (@via), with @dst and @via
 * set to the node ids its frames are tagged with. Returns 0 with *@dst 0
 * when the QP goes direct.
 */
static int tbv_qp_route_locked(struct tbv_qp *tqp, struct tbv_state *state,
			       u16 dst_node, bool direct,
			       u8 via[16], u16 *dst, u16 *via_node,
			       u32 *bw_mbps)
{
	u32 bw = 0;
	int ret;

	*dst = 0;
	*via_node = 0;
	if (bw_mbps)
		*bw_mbps = 0;
	if (!dst_node)
		return direct ? 0 : -ENETUNREACH;
	ret = tbv_route_forced_locked(state, dst_node, via, via_node, &bw);
	if (ret == -ENOENT) {
		if (direct)
			return 0;
		ret = tbv_route_next_hop_locked(state, dst_node, via, via_node,
						&bw);
	}
	if (ret)
		return ret == -EHOSTUNREACH ? -ENETUNREACH : ret;
	if (tbv_dmabuf_verbs_enabled()) {
		pr_warn_ratelimited("qp %u: DMA-BUF verbs cannot be routed through another host\n",
				    tqp->base.qp_num);
		return -EOPNOTSUPP;
	}
	*dst = dst_node;
	if (bw_mbps)
		*bw_mbps = bw;
	return 0;
}

/*
 * The rail for a QP whose destination GID is @dgid. An ib_device is named
 * after one rail, but its NHI may link to several hosts, several times to
 * one host, and back to this host through a loop cable; the device's data
 * QPs reach any host the GID resolves to (tbv_resolve_dest_host_locked()).
 * Among the links to that host, tbv_pick_peer_for_host_locked() picks one;
 * the QP then stripes over the rails of every link to that host
 * (tbv_collect_native_data_paths_for_qp_locked()). A host with no usable
 * direct link, or one a route_force rule names, is reached through the
 * routing table instead (tbv_qp_route_locked()): the QP is bound to a link
 * to the next hop and *@route_dst and *@route_via are set. Returns 0 with
 * *@railp NULL when the QP keeps its rail, else a referenced, counted rail
 * for the caller to bind.
 */
static int tbv_qp_select_dest_rail_locked(struct tbv_qp *tqp,
					  struct tbv_ibdev *dev,
					  const struct rdma_ah_attr *ah,
					  bool local, struct tbv_rail **railp,
					  bool *counted, u16 *route_dst,
					  u16 *route_via, u32 *route_bw_mbps)
{
	struct tbv_state *state = dev->state;
	const union ib_gid *dgid = &rdma_ah_read_grh(ah)->dgid;
	struct tbv_peer *home;
	struct tbv_peer *chosen;
	struct tbv_rail *rail;
	bool gid_missed;
	bool resolved;
	u16 dst_node = 0;
	u8 host[16];
	u8 via[16];
	int ret;

	lockdep_assert_held(&state->lock);

	*railp = NULL;
	*counted = false;
	*route_dst = 0;
	*route_via = 0;
	if (route_bw_mbps)
		*route_bw_mbps = 0;
	if (tqp->rail && !tqp->rail->peer)
		return 0;
	home = dev->rail ? dev->rail->peer :
	       tqp->rail ? tqp->rail->peer : NULL;
	resolved = tbv_resolve_dest_host_locked(state, dgid, local, home, host,
						&gid_missed);
	if (!local && (!resolved || gid_missed) &&
	    tbv_route_find_gid_locked(state, dgid->raw, host, &dst_node))
		resolved = true;
	if (!resolved) {
		pr_warn_ratelimited("qp %u: no linked host owns GID %pI6\n",
				    tqp->base.qp_num, dgid->raw);
		return -EHOSTUNREACH;
	}
	if (!dst_node)
		dst_node = tbv_route_host_node_locked(state, host);

	chosen = tbv_pick_peer_for_host_locked(state, host, home, tqp->rail,
					       tqp->rail_binding_counted, NULL,
					       false);
	ret = tbv_qp_route_locked(tqp, state, dst_node, chosen != NULL,
				  via, route_dst, route_via, route_bw_mbps);
	if (ret) {
		pr_warn_ratelimited("qp %u: no data-ready link or route to host %16phN (%d)\n",
				    tqp->base.qp_num, host, ret);
		return ret;
	}
	if (*route_dst) {
		/* A link that carries routes, never an exclusive one. */
		chosen = tbv_pick_peer_for_host_locked(state, via, home,
						       tqp->rail,
						       tqp->rail_binding_counted,
						       NULL, true);
		if (!chosen) {
			pr_warn_ratelimited("qp %u: no multi-hop link to relay host %16phN\n",
					    tqp->base.qp_num, via);
			*route_dst = 0;
			*route_via = 0;
			if (route_bw_mbps)
				*route_bw_mbps = 0;
			return -ENETUNREACH;
		}
		pr_info("qp %u: routed to node 0x%04x through node 0x%04x (peer %u)\n",
			tqp->base.qp_num, *route_dst, *route_via,
			chosen->peer_id);
	}
	if (tqp->rail && chosen == tqp->rail->peer)
		return 0;

	rail = tbv_select_peer_rail_locked(chosen, *route_dst, counted);
	if (!rail)
		return -ENETUNREACH;
	pr_debug("qp %u: bound to peer %u rail %u for host %16phN\n",
		 tqp->base.qp_num, chosen->peer_id, rail->rail_id, host);
	*railp = rail;
	return 0;
}

/*
 * For @rail on a loop cable back to this host: the link (peer) at the
 * cable's other end, or NULL. That end is a peer of its own, to this host
 * too, and stays data-ready until its own removal runs, though the cable
 * is gone. It is the one whose rail negotiated with @rail: the incarnation
 * tags each end sent the other in HELLO (TBV_NATIVE_WIRE_CAP_RAIL_DOWN,
 * which every rail of this module sends), one way or the other, as a stale
 * reset may have given one end a new tag the other has not seen yet; or,
 * once stale resets gave both ends new tags neither has seen, the first
 * tags they noted of each other (loop_twin_tag). Tags come from one
 * sequence per module load, so the rails of this host never share one.
 */
static struct tbv_peer *
tbv_loop_cable_other_end_locked(struct tbv_state *state,
				const struct tbv_rail *rail)
{
	struct tbv_peer *pos;
	struct tbv_rail *r;

	lockdep_assert_held(&state->lock);

	if (!rail->peer || !tbv_peer_is_self_locked(rail->peer))
		return NULL;
	list_for_each_entry(pos, &state->peers, node) {
		if (pos == rail->peer || !tbv_peer_is_self_locked(pos))
			continue;
		list_for_each_entry(r, &pos->rails, node)
			if ((rail->remote_tag &&
			     r->local_tag == rail->remote_tag) ||
			    (rail->local_tag &&
			     r->remote_tag == rail->local_tag) ||
			    (rail->loop_twin_tag &&
			     r->first_tag == rail->loop_twin_tag) ||
			    (r->loop_twin_tag &&
			     r->loop_twin_tag == rail->first_tag))
				return pos;
	}
	return NULL;
}

/*
 * Another link to the host @rail leads to, for a QP bound to @rail, which
 * is going away: the link (peer) picked as for a new binding, preferring
 * @home's NHI, with a bindable rail, or NULL. Never the other end of
 * @rail's own loop cable, which goes with it. Not for a routed QP (the
 * routing table decides where its relay is) nor with DMA-BUF verbs (a
 * transfer runs on the bound rail itself). Takes nothing.
 */
static struct tbv_peer *
tbv_qp_sibling_peer_locked(const struct tbv_qp *tqp,
			   const struct tbv_peer *home,
			   const struct tbv_rail *rail)
{
	lockdep_assert_held(&tqp->owner->lock);

	if (READ_ONCE(tqp->route_dst) || tbv_dmabuf_verbs_enabled() ||
	    tqp->type == IB_QPT_GSI || !rail->peer ||
	    !rail->peer->remote_host_known ||
	    READ_ONCE(tqp->state) == IB_QPS_ERR)
		return NULL;
	return tbv_pick_peer_for_host_locked(tqp->owner,
					     rail->peer->remote_host_id, home,
					     rail, tqp->rail_binding_counted,
					     tbv_loop_cable_other_end_locked(
						     tqp->owner, rail), false);
}

/*
 * A referenced, counted rail of the link tbv_qp_sibling_peer_locked()
 * picks for @tqp, bound to @rail, which is going away; or NULL.
 */
static struct tbv_rail *
tbv_qp_sibling_rail_locked(struct tbv_qp *tqp, struct tbv_ibdev *dev,
			   struct tbv_rail *rail, bool *counted)
{
	struct tbv_peer *home = dev->rail ? dev->rail->peer : rail->peer;
	struct tbv_peer *peer;

	lockdep_assert_held(&tqp->owner->lock);

	*counted = false;
	peer = tbv_qp_sibling_peer_locked(tqp, home, rail);
	if (!peer)
		return NULL;
	return tbv_select_peer_rail_locked(peer, false, counted);
}

/*
 * What becomes of a QP bound to @rail, which is going away, when no other
 * link to its host takes it (tbv_qp_sibling_rail_locked() is tried first
 * unless KEEP).
 */
enum tbv_qp_link_lost {
	/*
	 * Nothing now: not bound to @rail; or its device is dying, and its
	 * destroy drops the binding; or its device's own link is going away
	 * too, and the next pass of the removal (tbv_peer_remove_rail() asks
	 * again until the rail's references drop) finds the device kept or
	 * dying.
	 */
	TBV_QP_LOST_KEEP,
	/* ERR, bound back to its own device's link. */
	TBV_QP_LOST_HOME,
	/*
	 * Its device has no link: unbound, it waits for a link to its host
	 * (tbv_ibdev_unpark_work()), its sends counting retries meanwhile.
	 */
	TBV_QP_LOST_WAIT,
	/* Its device has no link and the QP cannot wait: ERR, unbound. */
	TBV_QP_LOST_UNBIND,
};

/*
 * Decides for tbv_qp_release_foreign_rail(). A device without a rail that
 * is not dying is kept registered while its NHI is present: its QPs move,
 * wait or fail like those of any other device, but have no link of their
 * device to go back to. Only a plain direct data QP waits: a GSI QP binds
 * to its device's link alone, a routed one's relay is the routing table's,
 * a DMA-BUF transfer runs on the bound rail, the far end of a loop cable
 * back to this host is a link of this host, and one in ERR stays there.
 */
static enum tbv_qp_link_lost
tbv_qp_link_lost_locked(const struct tbv_qp *tqp, const struct tbv_ibdev *dev,
			const struct tbv_rail *rail)
{
	const struct tbv_rail *home = dev->rail;

	lockdep_assert_held(&tqp->owner->lock);

	if (tqp->rail != rail)
		return TBV_QP_LOST_KEEP;
	if (home)
		return home != rail && !home->removing ? TBV_QP_LOST_HOME :
							 TBV_QP_LOST_KEEP;
	if (dev->dying)
		return TBV_QP_LOST_KEEP;
	if (tqp->type != IB_QPT_GSI && !READ_ONCE(tqp->route_dst) &&
	    !tbv_dmabuf_verbs_enabled() &&
	    READ_ONCE(tqp->state) != IB_QPS_ERR && rail->peer &&
	    rail->peer->remote_host_known &&
	    !tbv_peer_is_self_locked(rail->peer))
		return TBV_QP_LOST_WAIT;
	return TBV_QP_LOST_UNBIND;
}

/*
 * Unbinds @tqp from @rail, noting the host @rail leads to for its paths
 * meanwhile. The caller holds post_lock and state->lock, and drops the
 * binding (whether it was counted is returned) after an RCU grace period.
 */
static bool tbv_qp_unbind_lost_rail_locked(struct tbv_qp *tqp,
					   struct tbv_rail *rail)
{
	bool counted = tqp->rail_binding_counted;

	lockdep_assert_held(&tqp->owner->lock);

	tqp->last_host_known = rail->peer && rail->peer->remote_host_known;
	if (tqp->last_host_known)
		memcpy(tqp->last_host, rail->peer->remote_host_id,
		       sizeof(tqp->last_host));
	tqp->rail_binding_counted = false;
	WRITE_ONCE(tqp->rail, NULL);
	return counted;
}

/*
 * Moves a QP off @rail, which is going away: a link of another device the
 * QP was routed to, or its own device's link when the device is kept
 * without one. While another link to the same host is up, the QP binds to
 * it and keeps running: it stripes over all of that host's links
 * (tbv_collect_qp_paths_locked()) and sends again what @rail lost. Such a
 * QP's data and cancel paths follow tqp->rail only under state->lock, which
 * the swap holds, so the old binding is dropped at once (the readers
 * without it, under RCU, are for routed and DMA-BUF QPs, which are not
 * moved this way).
 * Without another link (or for a routed or DMA-BUF QP,
 * tbv_qp_sibling_rail_locked()) tbv_qp_link_lost_locked() decides: the QP
 * goes to ERR and binds back to its own device's rail, or, its device
 * having none, waits unbound for a link to its host or goes to ERR
 * unbound. A QP whose own device is going away too keeps the binding; its
 * destroy drops it.
 */
static void tbv_qp_release_foreign_rail(struct tbv_qp *tqp,
					struct tbv_rail *rail)
{
	struct tbv_ibdev *dev = container_of(tqp->base.device,
					     struct tbv_ibdev, base);
	struct tbv_state *state = tqp->owner;
	enum tbv_qp_link_lost lost;
	struct tbv_rail *home;
	struct tbv_rail *next = NULL;
	u32 next_peer_id = 0, next_rail_id = 0;
	bool next_counted = false;
	bool counted = false;
	bool moved = false;

	mutex_lock(&tqp->post_lock);
	mutex_lock(&state->lock);
	lost = tbv_qp_link_lost_locked(tqp, dev, rail);
	if (lost != TBV_QP_LOST_KEEP)
		next = tbv_qp_sibling_rail_locked(tqp, dev, rail,
						  &next_counted);
	if (next) {
		next_peer_id = next->peer->peer_id;
		next_rail_id = next->rail_id;
		counted = tqp->rail_binding_counted;
		WRITE_ONCE(tqp->rail, next);
		tqp->rail_binding_counted = next_counted;
	} else if (lost == TBV_QP_LOST_WAIT) {
		counted = tbv_qp_unbind_lost_rail_locked(tqp, rail);
	}
	mutex_unlock(&state->lock);
	mutex_unlock(&tqp->post_lock);
	if (!next && lost == TBV_QP_LOST_WAIT) {
		pr_info("qp %u: its link (peer %u rail %u) is going away and no other link reaches its host; QP waits for one\n",
			tqp->base.qp_num, rail->peer->peer_id, rail->rail_id);
		/* Not routed nor DMA-BUF, but the grace period is cheap here. */
		synchronize_rcu();
		tbv_rail_release_binding(rail, counted);
		/*
		 * Its sends go again now, and on every timeout: with no path
		 * each counts a retry, so it ends in RETRY_EXC_ERR unless a
		 * link to its host is back first.
		 */
		tbv_qp_schedule_timeout_now(tqp);
		return;
	}
	if (next) {
		pr_info("qp %u: its link (peer %u rail %u) is going away; QP moved to peer %u rail %u\n",
			tqp->base.qp_num, rail->peer->peer_id, rail->rail_id,
			next_peer_id, next_rail_id);
		tbv_rail_release_binding(rail, counted);
		/* What it had queued on @rail goes again on the new links. */
		tbv_qp_schedule_timeout_now(tqp);
		return;
	}

	if (lost == TBV_QP_LOST_KEEP)
		return;
	tbv_qp_mark_error(tqp);

	mutex_lock(&tqp->post_lock);
	mutex_lock(&state->lock);
	switch (tbv_qp_link_lost_locked(tqp, dev, rail)) {
	case TBV_QP_LOST_HOME:
		home = dev->rail;
		refcount_inc(&home->refcnt);
		counted = tqp->rail_binding_counted;
		WRITE_ONCE(tqp->rail, home);
		tqp->rail_binding_counted = false;
		moved = true;
		break;
	case TBV_QP_LOST_WAIT:
	case TBV_QP_LOST_UNBIND:
		/* In ERR, or on its way there: nothing to wait for. */
		counted = tbv_qp_unbind_lost_rail_locked(tqp, rail);
		moved = true;
		break;
	case TBV_QP_LOST_KEEP:
		break;
	}
	mutex_unlock(&state->lock);
	mutex_unlock(&tqp->post_lock);
	if (!moved)
		return;

	pr_info("qp %u: its link (peer %u rail %u) is going away; QP moved to error\n",
		tqp->base.qp_num, rail->peer->peer_id, rail->rail_id);
	/*
	 * Readers of tqp->rail without the locks do so under RCU
	 * (tbv_qp_rail_same_host()): once they are done, the binding goes.
	 */
	synchronize_rcu();
	tbv_rail_release_binding(rail, counted);
}

/*
 * Runs every rail's build work so jobs parked for staging frames drop their
 * send, QP and rail references once they are no longer needed. With
 * @abort_removing, also stops the rings of rails being removed whose frames
 * have not drained (tbv_path_abort()), completing those frames as canceled.
 * Takes rail references under state->lock and does the work without it.
 */
void tbv_ibdev_kick_rails(struct tbv_state *state, bool abort_removing)
{
	struct tbv_rail *rails[16];
	struct tbv_peer *peer;
	u32 count;
	u32 i;
	u32 skip = 0;

	for (;;) {
		u32 seen = 0;

		count = 0;
		mutex_lock(&state->lock);
		list_for_each_entry(peer, &state->peers, node) {
			struct tbv_rail *rail;

			list_for_each_entry(rail, &peer->rails, node) {
				if (seen++ < skip)
					continue;
				if (count == ARRAY_SIZE(rails))
					break;
				if (!refcount_inc_not_zero(&rail->refcnt))
					continue;
				rails[count++] = rail;
			}
		}
		mutex_unlock(&state->lock);

		for (i = 0; i < count; i++) {
			struct tbv_rail *rail = rails[i];

			if (abort_removing && READ_ONCE(rail->removing) &&
			    !READ_ONCE(rail->rings_stopped)) {
				pr_warn("peer %u rail %u: frames of a link being removed did not drain; stopping its rings\n",
					rail->peer->peer_id, rail->rail_id);
				tbv_path_abort(&rail->path);
			} else {
				tbv_path_kick_build(&rail->path);
			}
			tbv_rail_put(rail);
		}
		if (count < ARRAY_SIZE(rails))
			return;
		skip += count;
	}
}

/*
 * Called when @rail's own ib_device is gone, before the rail waits for its
 * references: a QP of another device routed to this rail holds one that
 * the device teardown did not drop.
 */
void tbv_ibdev_release_rail_qps(struct tbv_state *state, struct tbv_rail *rail)
{
	unsigned long index = 0;

	for (;;) {
		struct tbv_qp *found = NULL;
		struct tbv_qp *tqp;
		unsigned long flags;

		xa_lock_irqsave(&state->verbs_qps_xa, flags);
		xa_for_each_start(&state->verbs_qps_xa, index, tqp, index) {
			if (READ_ONCE(tqp->rail) != rail)
				continue;
			/* Open QPs; and QPs whose destroy timed out. */
			if ((!tqp->closing || READ_ONCE(tqp->destroy_failed)) &&
			    refcount_inc_not_zero(&tqp->refs)) {
				found = tqp;
				break;
			}
		}
		xa_unlock_irqrestore(&state->verbs_qps_xa, flags);
		if (!found)
			return;

		index++;
		if (READ_ONCE(found->closing)) {
			/* Its reference is dropped by the reap if it runs. */
			if (!tbv_qp_reap(found))
				tbv_qp_put(found);
			continue;
		}
		tbv_qp_release_foreign_rail(found, rail);
		tbv_qp_put(found);
	}
}

/*
 * What holds @rail's references, as far as it is cheap to count
 * (struct tbv_rail_users), for the warnings of a removal that waits for
 * them. QPs bound to it are counted under the QP table's lock; the rest
 * are counters read as they are.
 */
void tbv_ibdev_rail_users(struct tbv_state *state, struct tbv_rail *rail,
			  struct tbv_rail_users *users)
{
	unsigned long index;
	unsigned long flags;
	struct tbv_qp *tqp;

	memset(users, 0, sizeof(*users));
	xa_lock_irqsave(&state->verbs_qps_xa, flags);
	xa_for_each(&state->verbs_qps_xa, index, tqp)
		if (READ_ONCE(tqp->rail) == rail)
			users->qps++;
	xa_unlock_irqrestore(&state->verbs_qps_xa, flags);
	users->frames = tbv_rail_pending_data_frames(rail);
	users->dmabuf_jobs = max_t(int, atomic_read(&rail->dmabuf_jobs), 0);
	users->publishes = max_t(int, atomic_read(&rail->publishes), 0);
	users->works = !!work_busy(&rail->reset_work) +
		       !!work_busy(&rail->stale_work);
}

/*
 * Whether @tqp, unbound, waits for a link to its host (TBV_QP_LOST_WAIT):
 * open, not in ERR, a plain direct data QP whose last host is known.
 */
static bool tbv_qp_waits_for_link_locked(const struct tbv_qp *tqp)
{
	lockdep_assert_held(&tqp->owner->lock);

	return !tqp->rail && tqp->last_host_known &&
	       tqp->type != IB_QPT_GSI && !READ_ONCE(tqp->route_dst) &&
	       !tbv_dmabuf_verbs_enabled() &&
	       READ_ONCE(tqp->state) != IB_QPS_ERR && !READ_ONCE(tqp->closing);
}

/*
 * Whether @tqp, still bound, is on a link that cannot carry it now and
 * whose removal or return decides for it soon: its rail is going away
 * (removing: the removal moves the QP to another link to its host or parks
 * it to wait for one, tbv_qp_release_foreign_rail(), a few ms after the
 * device is kept), or no rail of its peer is bindable (the link
 * resetting). The same QPs as tbv_qp_waits_for_link_locked(): a plain
 * direct data QP, open, not in ERR.
 *
 * While the rail is removing, only where the removal carries the QP on:
 * the peer's host must be known (else it is neither moved nor parked);
 * on a loop cable back to this host (a self peer, never parked) only if
 * another link to this host would take it
 * (tbv_qp_sibling_peer_locked(), the move's own pick, never the cable's
 * other end). A reset keeps the link, whatever host it leads to, so a
 * post during one is kept for the timer either way.
 */
static bool tbv_qp_link_going_locked(const struct tbv_qp *tqp)
{
	struct tbv_rail *rail = tqp->rail;
	struct tbv_rail *pos;

	lockdep_assert_held(&tqp->owner->lock);

	if (!rail || !rail->peer || tqp->type == IB_QPT_GSI ||
	    READ_ONCE(tqp->route_dst) || tbv_dmabuf_verbs_enabled() ||
	    READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))
		return false;
	if (rail->removing) {
		if (!rail->peer->remote_host_known)
			return false;
		if (tbv_peer_is_self_locked(rail->peer))
			return tbv_qp_sibling_peer_locked(tqp, rail->peer,
							  rail) != NULL;
		return true;
	}
	list_for_each_entry(pos, &rail->peer->rails, node)
		if (tbv_rail_bindable_locked(pos))
			return false;
	return true;
}

/*
 * Whether a post on @tqp that found no path waits for a link (the @waits
 * of tbv_unpost_send_decide() and tbv_read_requeue_decide()); it does when
 * the QP waits unbound for one (tbv_qp_waits_for_link_locked()) or is
 * still bound to a link that is going away or resetting
 * (tbv_qp_link_going_locked()). In the second case the post comes between
 * the device being kept and the QP being moved or parked, or during a
 * reset: taken back, it would fail with -ENOTCONN although the move, the
 * park and the timer would have carried it.
 */
static bool tbv_qp_post_waits_locked(const struct tbv_qp *tqp)
{
	return tbv_qp_waits_for_link_locked(tqp) ||
	       tbv_qp_link_going_locked(tqp);
}

/*
 * tbv_qp_post_waits_locked(), for a post that found no path; it holds no
 * lock. The answer may be stale by the time the post acts on it: a QP
 * bound meanwhile sends a kept send on its next timeout; one in ERR
 * meanwhile is not kept, as tbv_qp_unpost_send() checks the state again;
 * neither loses the send.
 */
static bool tbv_qp_post_waits(struct tbv_qp *tqp)
{
	bool waits;

	mutex_lock(&tqp->owner->lock);
	waits = tbv_qp_post_waits_locked(tqp);
	mutex_unlock(&tqp->owner->lock);
	return waits;
}

/*
 * Binds @tqp, waiting unbound for a link to its host, to one that is up
 * now, picked as for a new binding, and sends again at once what it had
 * out. Writers of tqp->rail hold post_lock and state->lock; the QP had no
 * binding to drop.
 */
static void tbv_qp_rebind_waiting(struct tbv_qp *tqp)
{
	struct tbv_ibdev *dev = tbv_to_ibdev(tqp->base.device);
	struct tbv_state *state = tqp->owner;
	struct tbv_rail *next = NULL;
	struct tbv_peer *peer;
	u32 peer_id = 0, rail_id = 0;
	bool counted = false;

	mutex_lock(&tqp->post_lock);
	mutex_lock(&state->lock);
	if (tbv_qp_waits_for_link_locked(tqp)) {
		peer = tbv_pick_peer_for_host_locked(state, tqp->last_host,
						     dev->rail ?
						     dev->rail->peer : NULL,
						     NULL, false, NULL, false);
		if (peer)
			next = tbv_select_peer_rail_locked(peer, false,
							   &counted);
	}
	if (next) {
		peer_id = next->peer->peer_id;
		rail_id = next->rail_id;
		tqp->rail_binding_counted = counted;
		WRITE_ONCE(tqp->rail, next);
	}
	mutex_unlock(&state->lock);
	mutex_unlock(&tqp->post_lock);
	if (!next)
		return;
	pr_info("qp %u: a link to its host is up; QP bound to peer %u rail %u\n",
		tqp->base.qp_num, peer_id, rail_id);
	tbv_qp_schedule_timeout_now(tqp);
}

/*
 * Queued whenever a rail is published or ready again: QPs waiting unbound
 * for a link to their host (tbv_qp_release_foreign_rail()) bind to one if
 * it is up. From the workqueue, so the rail-up paths, which run under
 * other locks, take no QP's post_lock.
 */
static void tbv_ibdev_unpark_work(struct work_struct *work)
{
	struct tbv_state *state = container_of(work, struct tbv_state,
					       ibdev_unpark_work);
	unsigned long index = 0;

	for (;;) {
		struct tbv_qp *found = NULL;
		struct tbv_qp *tqp;
		unsigned long flags;

		xa_lock_irqsave(&state->verbs_qps_xa, flags);
		xa_for_each_start(&state->verbs_qps_xa, index, tqp, index) {
			if (READ_ONCE(tqp->rail) || READ_ONCE(tqp->closing))
				continue;
			if (refcount_inc_not_zero(&tqp->refs)) {
				found = tqp;
				break;
			}
		}
		xa_unlock_irqrestore(&state->verbs_qps_xa, flags);
		if (!found)
			return;

		index++;
		tbv_qp_rebind_waiting(found);
		tbv_qp_put(found);
	}
}

/* What tbv_qp_routed_rebind_locked() did with a routed QP. */
enum tbv_qp_rebind {
	/* Not routed, or its link is not exclusive: nothing. */
	TBV_QP_REBIND_STAY,
	/* Bound to another link to its next hop now. */
	TBV_QP_REBIND_MOVED,
	/* No such link carries routes yet: it keeps its binding for now. */
	TBV_QP_REBIND_WAIT,
	/* None for TBV_ROUTE_HOLD_MS: the caller moves it to ERR. */
	TBV_QP_REBIND_LOST,
};

/*
 * For a routed QP whose bound link turned exclusive (its frames already
 * keep off it): binds it to a rail of another link to its next hop that
 * carries routes now, picked as for a new binding, and hands the old
 * binding to the caller in *@old and *@old_counted (MOVED). With no such
 * link it keeps its binding (WAIT): the route is still there (the caller
 * checked), so a normal link that is only resetting comes back, and once
 * its rails are heard again the FIB changes and the QPs are checked again.
 * It waits TBV_ROUTE_HOLD_MS at most from the first check that found none,
 * as long as the route itself rides out a silent link, and then goes to
 * ERR (LOST): a normal link that stays heard but cannot take QPs (not
 * ready one way, for one) keeps the route up and would keep it waiting
 * for good. STAY: not routed, or its link is not exclusive: neither its
 * own rail's flag nor that of any live rail of the link (a rail that is
 * not live keeps the flag it heard last). The caller
 * holds post_lock, as other writers of tqp->rail do, and state->lock.
 */
static enum tbv_qp_rebind tbv_qp_routed_rebind_locked(struct tbv_qp *tqp,
						       const struct tbv_peer *home,
						       struct tbv_rail **old,
						       bool *old_counted)
{
	struct tbv_rail *rail = tqp->rail;
	struct tbv_peer *peer;
	unsigned long since;
	bool counted = false;

	lockdep_assert_held(&tqp->owner->lock);

	*old = NULL;
	*old_counted = false;
	if (!READ_ONCE(tqp->route_dst) || !rail || !rail->peer ||
	    !rail->peer->remote_host_known ||
	    !(tbv_route_path_exclusive(&rail->path) ||
	      tbv_route_link_exclusive_locked(rail->peer))) {
		tqp->route_rebind_since = 0;
		return TBV_QP_REBIND_STAY;
	}
	peer = tbv_pick_peer_for_host_locked(tqp->owner,
					     rail->peer->remote_host_id, home,
					     rail, tqp->rail_binding_counted,
					     NULL, true);
	rail = peer ? tbv_select_peer_rail_locked(peer, true, &counted) : NULL;
	if (rail) {
		*old = tqp->rail;
		*old_counted = tqp->rail_binding_counted;
		WRITE_ONCE(tqp->rail, rail);
		tqp->rail_binding_counted = counted;
		tqp->route_rebind_since = 0;
		return TBV_QP_REBIND_MOVED;
	}
	since = tqp->route_rebind_since;
	if (!since) {
		tqp->route_rebind_since = jiffies ?: 1;
		return TBV_QP_REBIND_WAIT;
	}
	if (time_before(jiffies, since + msecs_to_jiffies(TBV_ROUTE_HOLD_MS)))
		return TBV_QP_REBIND_WAIT;
	return TBV_QP_REBIND_LOST;
}

/* A routed QP moved off an exclusive link, and the binding it left. */
struct tbv_qp_rebound {
	struct tbv_qp *tqp;
	struct tbv_rail *old;
	bool old_counted;
};

/* QPs moved before one wait for the readers of their old rails. */
#define TBV_QP_REBIND_BATCH 16

/*
 * Moves a routed QP off a link that turned exclusive to another link to
 * its next hop, or leaves it waiting for one (tbv_qp_routed_rebind_locked()).
 * On a move, the old binding is handed to the caller in *@moved, to be
 * released after the readers of tqp->rail without the locks are done
 * (tbv_qp_rebound_release()).
 */
static enum tbv_qp_rebind tbv_qp_rebind_routed(struct tbv_qp *tqp,
					       struct tbv_qp_rebound *moved)
{
	struct tbv_ibdev *dev = container_of(tqp->base.device,
					     struct tbv_ibdev, base);
	struct tbv_state *state = tqp->owner;
	enum tbv_qp_rebind ret;
	u32 next_peer_id = 0, next_rail_id = 0;

	mutex_lock(&tqp->post_lock);
	mutex_lock(&state->lock);
	ret = tbv_qp_routed_rebind_locked(tqp,
					  dev->rail ? dev->rail->peer : NULL,
					  &moved->old, &moved->old_counted);
	if (ret == TBV_QP_REBIND_MOVED) {
		next_peer_id = tqp->rail->peer->peer_id;
		next_rail_id = tqp->rail->rail_id;
	}
	mutex_unlock(&state->lock);
	mutex_unlock(&tqp->post_lock);
	if (ret != TBV_QP_REBIND_MOVED)
		return ret;

	moved->tqp = tqp;
	pr_info("qp %u: its link (peer %u rail %u) is exclusive now; routed QP moved to peer %u rail %u\n",
		tqp->base.qp_num, moved->old->peer->peer_id,
		moved->old->rail_id, next_peer_id, next_rail_id);
	return ret;
}

/*
 * Releases the bindings @moved QPs left, and the QP references, after one
 * RCU grace period: the readers of tqp->rail that hold neither state->lock
 * nor post_lock do so under RCU (tbv_qp_rail_same_host(),
 * tbv_dmabuf_post_send()), so none still uses an old rail then, and the
 * rail may go once its binding does. Pending sends and reads hold QP
 * references for as long as they are out, so waiting for those to drain,
 * as this did, took its full timeout for any busy QP.
 */
static void tbv_qp_rebound_release(struct tbv_qp_rebound *moved, u32 count)
{
	u32 i;

	if (!count)
		return;
	synchronize_rcu();
	for (i = 0; i < count; i++) {
		tbv_rail_release_binding(moved[i].old, moved[i].old_counted);
		tbv_qp_put(moved[i].tqp);
	}
}

/*
 * After the routing table changed: routed QPs whose relay is no longer a
 * neighbour, or whose destination is no longer reachable, go to ERR, so
 * their work requests fail now instead of after their retries. Those
 * bound to a link that turned exclusive move to another link to their
 * relay, wait for one, or go to ERR when none came within the hold time.
 * Each QP that moves sends again at once what it had queued on the old
 * link, and one with no ACK timeout to do that, moved or waiting, fails
 * (tbv_qp_fail_unresent_on_exclusive()); the old bindings go together,
 * after one wait per
 * TBV_QP_REBIND_BATCH QPs. Returns true while one waits: the caller
 * checks again (tbv_route_adv_work()) even if the table does not change.
 */
bool tbv_ibdev_check_routed_qps(struct tbv_state *state)
{
	struct tbv_qp_rebound moved[TBV_QP_REBIND_BATCH];
	unsigned long index = 0;
	bool waiting = false;
	u32 nmoved = 0;

	for (;;) {
		struct tbv_qp *found = NULL;
		enum tbv_qp_rebind res = TBV_QP_REBIND_LOST;
		struct tbv_qp *tqp;
		unsigned long flags;
		bool ok;

		xa_lock_irqsave(&state->verbs_qps_xa, flags);
		xa_for_each_start(&state->verbs_qps_xa, index, tqp, index) {
			if (READ_ONCE(tqp->route_dst) && !tqp->closing &&
			    READ_ONCE(tqp->state) != IB_QPS_ERR &&
			    refcount_inc_not_zero(&tqp->refs)) {
				found = tqp;
				break;
			}
		}
		xa_unlock_irqrestore(&state->verbs_qps_xa, flags);
		if (!found)
			break;

		index++;
		mutex_lock(&state->lock);
		ok = tbv_route_qp_reachable_locked(state,
						   READ_ONCE(found->route_dst),
						   READ_ONCE(found->route_via));
		mutex_unlock(&state->lock);
		if (ok)
			res = tbv_qp_rebind_routed(found, &moved[nmoved]);
		/* Without an ACK timeout nothing sends that again. */
		if (res == TBV_QP_REBIND_MOVED || res == TBV_QP_REBIND_WAIT)
			tbv_qp_fail_unresent_on_exclusive(found);
		if (res == TBV_QP_REBIND_MOVED) {
			/* What it had queued on the old link goes again now. */
			tbv_qp_schedule_timeout_now(found);
			/* moved[] keeps its reference until the release. */
			if (++nmoved == ARRAY_SIZE(moved)) {
				tbv_qp_rebound_release(moved, nmoved);
				nmoved = 0;
			}
			continue;
		}
		waiting |= res == TBV_QP_REBIND_WAIT;
		if (res == TBV_QP_REBIND_LOST && tbv_qp_mark_error(found)) {
			if (state->route)
				atomic64_inc(&state->route->qp_route_lost);
			if (ok)
				pr_info("qp %u: its link turned exclusive and no other link to node 0x%04x took it within %u ms; QP moved to error\n",
					found->base.qp_num, found->route_via,
					TBV_ROUTE_HOLD_MS);
			else
				pr_info("qp %u: route to node 0x%04x through node 0x%04x is gone; QP moved to error\n",
					found->base.qp_num, found->route_dst,
					found->route_via);
		}
		tbv_qp_put(found);
	}
	tbv_qp_rebound_release(moved, nmoved);
	return waiting;
}

/*
 * @any: every rail that holds TX frames, ready or not, as for
 * cancellation; otherwise only the rails data may use now, and for a
 * @routed QP only those that carry routes now
 * (tbv_rail_routed_ok_locked(): MULTIHOP, the neighbour's ROUTE frames
 * arrive on it, and its link is not exclusive). With @paths NULL (@any
 * only) counts them and takes no reference.
 */
static u32 tbv_collect_peer_data_paths_locked(struct tbv_peer *peer,
					      struct tbv_path **paths,
					      u32 count, u32 max_paths,
					      bool any, bool routed)
{
	struct tbv_rail *rail;

	lockdep_assert_held(&peer->state->lock);

	list_for_each_entry(rail, &peer->rails, node) {
		if (count == max_paths)
			break;
		if (any) {
			/*
			 * The rail stays allocated while listed under
			 * state->lock; a path that is idle or torn down
			 * has nothing to cancel.
			 */
			if (!tbv_path_tx_busy(&rail->path))
				continue;
			if (!paths) {
				count++;
				continue;
			}
			if (!refcount_inc_not_zero(&rail->refcnt))
				continue;
		} else if ((routed && !tbv_rail_routed_ok_locked(rail)) ||
			   !tbv_rail_get_data_ready_locked(rail)) {
			continue;
		}
		paths[count++] = &rail->path;
	}
	return count;
}

static u32 tbv_collect_qp_paths_locked(struct tbv_qp *tqp,
				       struct tbv_path **paths, u32 max_paths,
				       bool any);

/*
 * The ready data paths of a native QP: its own link's rails first, then
 * those of every other link to the same host, which the remote side names
 * in native control. Takes a reference on each returned path.
 */
static u32 tbv_collect_native_data_paths_for_qp_locked(struct tbv_qp *tqp,
						       struct tbv_path **paths,
						       u32 max_paths)
{
	return tbv_collect_qp_paths_locked(tqp, paths, max_paths, false);
}

/*
 * The paths that may hold @tqp's frames, referenced. With none, or no
 * memory, *@pathsp is NULL and *@own the QP's own rail's path, referenced
 * under the lock that rebinding takes (tbv_qp_release_foreign_rail()).
 */
static u32 tbv_get_qp_cancel_paths(struct tbv_qp *tqp,
				   struct tbv_path ***pathsp,
				   struct tbv_path **own)
{
	struct tbv_path **paths = NULL;
	u32 count;

	*pathsp = NULL;
	*own = NULL;
	mutex_lock(&tqp->owner->lock);
	count = tbv_collect_qp_paths_locked(tqp, NULL, U32_MAX, true);
	if (count)
		paths = kcalloc(count, sizeof(*paths), GFP_KERNEL);
	if (paths) {
		count = tbv_collect_qp_paths_locked(tqp, paths, count, true);
	} else {
		count = 0;
		if (tqp->rail) {
			refcount_inc(&tqp->rail->refcnt);
			*own = &tqp->rail->path;
		}
	}
	mutex_unlock(&tqp->owner->lock);
	*pathsp = paths;
	return count;
}

static void tbv_put_qp_cancel_paths(struct tbv_path **paths, u32 count)
{
	tbv_release_path_refs(paths, count);
	kfree(paths);
}

static u32 tbv_collect_qp_paths_locked(struct tbv_qp *tqp,
				       struct tbv_path **paths, u32 max_paths,
				       bool any)
{
	bool routed = READ_ONCE(tqp->route_dst);
	struct tbv_state *state = tqp->owner;
	struct tbv_peer *peer = NULL;
	struct tbv_peer *pos;
	const u8 *host;
	u32 count = 0;

	lockdep_assert_held(&tqp->owner->lock);

	if (max_paths == 0 || (!paths && !any))
		return 0;
	if (tqp->rail) {
		peer = tqp->rail->peer;
		if (!peer)
			return 0;
		state = peer->state;
		count = tbv_collect_peer_data_paths_locked(peer, paths, 0,
							   max_paths, any,
							   routed);
		if (!peer->remote_host_known)
			return count;
		host = peer->remote_host_id;
	} else if (tqp->last_host_known) {
		/* Unbound: every link to the host it was on. */
		host = tqp->last_host;
	} else {
		return 0;
	}

	list_for_each_entry(pos, &state->peers, node) {
		if (pos == peer || !pos->remote_host_known ||
		    memcmp(pos->remote_host_id, host,
			   sizeof(pos->remote_host_id)))
			continue;
		/*
		 * A loop cable back to this host is two peers, one per end.
		 * Use each cable once, from the ends on this link's NHI, so
		 * the data crosses it one way as on a link to another host.
		 */
		if (peer && tbv_peer_is_self_locked(peer) &&
		    !tbv_peer_same_nhi(pos, peer))
			continue;
		count = tbv_collect_peer_data_paths_locked(pos, paths, count,
							   max_paths, any,
							   routed);
	}
	return count;
}

/*
 * Picks the least loaded of @count referenced paths and drops the
 * references of the others.
 */
static struct tbv_path *tbv_pick_least_loaded_path(struct tbv_path **paths,
						   u32 count)
{
	u32 best_pending = U32_MAX;
	u32 best = 0;
	u32 i;

	for (i = 0; i < count; i++) {
		u32 pending = tbv_rail_pending_data_frames(paths[i]->rail);

		if (pending < best_pending) {
			best = i;
			best_pending = pending;
		}
	}
	for (i = 0; i < count; i++)
		if (i != best)
			tbv_rail_put(paths[i]->rail);
	return count ? paths[best] : NULL;
}

/*
 * The QP's own rail; when that is not ready (its remote end went away, it
 * is quarantined or being reset), or for a routed QP does not carry routes
 * now, the least loaded ready rail of the host's links, as striped data
 * uses them. Returns a referenced path.
 */
static struct tbv_path *
tbv_select_native_data_path_for_qp_locked(struct tbv_qp *tqp)
{
	struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];
	struct tbv_rail *rail = tqp->rail;
	u32 count;

	lockdep_assert_held(&tqp->owner->lock);

	if ((!READ_ONCE(tqp->route_dst) ||
	     (rail && tbv_rail_routed_ok_locked(rail))) &&
	    tbv_rail_get_data_ready_locked(rail))
		return &rail->path;
	/* Without a rail, the links to the host it was on. */
	count = tbv_collect_native_data_paths_for_qp_locked(tqp, paths,
							    ARRAY_SIZE(paths));
	return tbv_pick_least_loaded_path(paths, count);
}

/*
 * A MAD goes to the host that owns its destination GID, as a data QP's
 * traffic does, over a bindable rail of the link chosen for that host; no
 * GIDs are refreshed here. A GID no host lists goes to the host the last
 * MAD from it came from, if recent (tbv_rx_note_mad_src()); when no host is
 * known to own the GID it leaves on the GSI QP's own rail. The replies of
 * the one device that takes every MAD (tbv_mad_ibdev_locked()) find their
 * host this way too, which need not be the one behind its own rail. The
 * GSI QP of a device kept without a link has no rail
 * (tbv_ibdev_keep_locked()): its MADs go by destination alone, over any
 * link to that host, so the connections it carries can still disconnect;
 * with no host for the GID they find no path. Returns a referenced path.
 */
static struct tbv_path *
tbv_select_gsi_path_locked(struct tbv_qp *tqp, const union ib_gid *dgid,
			   bool local)
{
	struct tbv_peer *home = tqp->rail ? tqp->rail->peer : NULL;
	struct tbv_peer *peer;
	struct tbv_rail *rail;
	bool gid_missed;
	u8 host[16];

	lockdep_assert_held(&tqp->owner->lock);

	if ((!home || home->xd) &&
	    tbv_resolve_dest_host_locked(tqp->owner, dgid, local, home, host,
					 &gid_missed)) {
		peer = tbv_pick_peer_for_host_locked(tqp->owner, host, home,
						     NULL, false, NULL, false);
		if (peer && peer != home)
			list_for_each_entry(rail, &peer->rails, node) {
				/*
				 * Ready and published, as a data QP's rail;
				 * the far host hands the MAD to its one MAD
				 * device (tbv_mad_ibdev_locked()).
				 */
				if (!tbv_rail_bindable_locked(rail))
					continue;
				refcount_inc(&rail->refcnt);
				return &rail->path;
			}
	}
	return tbv_select_native_data_path_for_qp_locked(tqp);
}

static void tbv_native_control_path_score(struct tbv_path *path,
					  u32 *data_score, u32 *control_score)
{
	unsigned long flags;
	s64 data_pending;
	s64 control_pending;
	u32 reserved;

	data_pending = atomic64_read(&path->data_tx_enqueued) -
		       atomic64_read(&path->data_tx_completed);
	control_pending = atomic64_read(&path->control_tx_enqueued) -
			  atomic64_read(&path->control_tx_completed);

	spin_lock_irqsave(&path->tx_lock, flags);
	reserved = path->tx_claimed;
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (data_pending < 0)
		data_pending = 0;
	if (control_pending < 0)
		control_pending = 0;

	*data_score = data_pending > U32_MAX - reserved ?
		      U32_MAX : (u32)data_pending + reserved;
	*control_score = control_pending > U32_MAX ?
			 U32_MAX : (u32)control_pending;
}

/*
 * A rail of the QP's own link for its ACKs, NAKs, RNRs and other control
 * frames: the least loaded ready one; for a routed QP, among those that
 * carry routes now (these frames carry the route header too, and never
 * cross an exclusive link). Returns a referenced path.
 */
static struct tbv_path *
tbv_select_native_control_path_for_qp_locked(struct tbv_qp *tqp,
					     struct tbv_path *rx_path)
{
	bool routed = READ_ONCE(tqp->route_dst);
	struct tbv_peer *peer;
	struct tbv_rail *rail;
	struct tbv_rail *best = NULL;
	u32 best_data_score = U32_MAX;
	u32 best_control_score = U32_MAX;

	lockdep_assert_held(&tqp->owner->lock);

	/* Unbound: only the links to the host it was on. */
	if (!tqp->rail)
		goto other_links;
	peer = tqp->rail->peer;
	list_for_each_entry(rail, &peer->rails, node) {
		u32 data_score;
		u32 control_score;

		if ((routed && !tbv_rail_routed_ok_locked(rail)) ||
		    !tbv_rail_get_data_ready_locked(rail))
			continue;

		tbv_native_control_path_score(&rail->path, &data_score,
					      &control_score);
		if (!best || data_score < best_data_score ||
		    (data_score == best_data_score &&
		     (control_score < best_control_score ||
		      (control_score == best_control_score && rx_path &&
		       &best->path == rx_path && &rail->path != rx_path)))) {
			if (best)
				tbv_rail_put(best);
			best = rail;
			best_data_score = data_score;
			best_control_score = control_score;
			continue;
		}

		tbv_rail_put(rail);
	}
	if (best)
		return &best->path;

other_links:
	/* No rail of this link will do: use the host's other links. */
	{
		struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];
		u32 count;

		count = tbv_collect_native_data_paths_for_qp_locked(
			tqp, paths, ARRAY_SIZE(paths));
		return tbv_pick_least_loaded_path(paths, count);
	}
}

/*
 * Whether @dev's GID table holds @gid as a RoCE v2 GID, on any netdev, as
 * rdma_cm looks a source address up (cma_validate_port() calls
 * rdma_find_gid_by_port() with the port's default GID type; ours supports
 * RoCE v2 alone). Safe under state->lock: rdma_find_gid_by_port() takes
 * only the table's rwlock (read_lock_irqsave()); it does not sleep, and
 * rdma_put_gid_attr() defers freeing a deleted entry to a work item; so
 * neither takes the table's mutex nor anything that waits on state->lock.
 * The caller holds @dev on state->mad_ibdevs (joined after
 * ib_register_device(); left before ib_unregister_device()); its GID
 * table exists.
 */
static bool tbv_ibdev_holds_gid(struct tbv_ibdev *dev,
				const union ib_gid *gid)
{
	const struct ib_gid_attr *attr;

	attr = rdma_find_gid_by_port(&dev->base, gid,
				     IB_GID_TYPE_ROCE_UDP_ENCAP, 1, NULL);
	if (IS_ERR(attr))
		return false;
	rdma_put_gid_attr(attr);
	return true;
}

/*
 * The device whose GSI QP takes a MAD for @dgid that came in on @rail: one
 * for every link of this host. The first registered device still listed
 * that has a GSI QP and whose GID table holds @dgid, as rdma_cm picks it
 * (tbv_ibdev_holds_gid()); failing that, the first that has a GSI QP and
 * holds the RoCE netdev's GIDs (any, with no roce_netdev set). Either with
 * a link or kept without one.
 *
 * rdma_cm binds an address to the first registered device whose GID table
 * holds it, without looking at port state (cma_acquire_dev_by_src_ip()),
 * and our devices normally hold the same GIDs, so an address-bound listen
 * is on that device alone; ib_cm matches a REQ only against the listens
 * of the device it came in on (cm_find_listen()). Handing every MAD to the
 * device the link it came on carries rejected REQs for such a listen
 * whenever the client's MAD took another link, or when that device was
 * kept without a link and so took none. The GID decides, not the netdev
 * alone, for when the tables differ for a while: an address added to the
 * netdev reaches the devices' tables one at a time, and a device that
 * left the netdev loses its GIDs. A wildcard listen is on every device,
 * and ib_cm finds the connection of a REP, RTU, DREQ or DREP by its comm
 * ID whatever device it came in on. A connection made on a device with no
 * bindable link creates its QP unbound and binds it at RTR by destination
 * (tbv_qp_creates_unbound_locked()); its MADs leave by destination
 * (tbv_select_gsi_path_locked()).
 *
 * state->mad_ibdevs is in the order the devices registered, as rdma_cm and
 * ib_cm list them, and the choice changes only when that device leaves
 * the list, before ib_unregister_device() (tbv_ibdev_unlist_locked()), or
 * its GIDs change; a device registered later never takes over. A software
 * loopback rail joins two devices of this host: its MADs stay with its own
 * device, as before, and loopback devices take no others. When no device
 * fits, the rail's own, as before.
 */
static struct tbv_ibdev *tbv_mad_ibdev_locked(struct tbv_state *state,
					      struct tbv_rail *rail,
					      const union ib_gid *dgid)
{
	struct tbv_ibdev *first = NULL;
	struct tbv_ibdev *dev;

	lockdep_assert_held(&state->lock);

	if (!rail->peer->xd)
		return rail->ibdev;
	list_for_each_entry(dev, &state->mad_ibdevs, mad_node) {
		if (!dev->xdomain || !dev->gsi_qp)
			continue;
		if (tbv_ibdev_holds_gid(dev, dgid))
			return dev;
		if (!first &&
		    (READ_ONCE(dev->netdev) || !tbv_ibdev_netdev_name()))
			first = dev;
	}
	return first ? first : rail->ibdev;
}

/*
 * The GSI QP, referenced, that takes a MAD for @dgid received on @path
 * (tbv_mad_ibdev_locked()); NULL when there is none.
 */
static struct tbv_qp *tbv_path_get_gsi_qp(struct tbv_path *path,
					  const union ib_gid *dgid)
{
	struct tbv_state *state;
	struct tbv_ibdev *dev;
	struct tbv_qp *tqp = NULL;

	if (!path || !path->rail)
		return NULL;

	state = path->rail->peer->state;
	mutex_lock(&state->lock);
	dev = tbv_mad_ibdev_locked(state, path->rail, dgid);
	if (dev && dev->gsi_qp && tbv_qp_get_live(dev->gsi_qp))
		tqp = dev->gsi_qp;
	mutex_unlock(&state->lock);

	return tqp;
}

static void tbv_release_path_refs(struct tbv_path **paths, u32 path_count)
{
	u32 i;

	/* Per-rail invariant: every path is owned by exactly one rail. */
	for (i = 0; i < path_count; i++) {
		if (paths[i])
			tbv_rail_put(paths[i]->rail);
	}
}

static struct tbv_path *tbv_path_get_for_response(struct tbv_path *path)
{
	struct tbv_rail *rail;

	if (!path)
		return NULL;

	/* Per-rail invariant: every path is owned by exactly one rail. */
	rail = path->rail;
	if (!refcount_inc_not_zero(&rail->refcnt))
		return NULL;

	if (!tbv_rail_data_ready(rail) || rail->removing) {
		tbv_rail_put(rail);
		return NULL;
	}

	return path;
}

static void tbv_path_put_response(struct tbv_path *path)
{
	if (path)
		tbv_rail_put(path->rail);
}

static struct tbv_path *
tbv_select_read_response_path(struct tbv_state *state, struct tbv_qp *tqp,
			      struct tbv_path *rx_path, bool *selected_ref)
{
	bool routed = READ_ONCE(tqp->route_dst);
	struct tbv_path *path;
	bool usable;

	*selected_ref = false;
	usable = rx_path && tbv_rail_data_ready(rx_path->rail) &&
		 !rx_path->rail->removing;
	if (usable && !routed)
		return rx_path;

	mutex_lock(&state->lock);
	/*
	 * A routed QP's responses take its own links: the request may have
	 * come over a link to another host on an asymmetric route, or over
	 * an exclusive one (an older neighbour, a frame in flight when it was
	 * set). The rail it came on serves only if it carries routed frames
	 * and no live rail of its link is exclusive: the neighbour's flag
	 * reaches each rail with that rail's own ROUTE frame, but once it set
	 * the link it refuses routed frames on all of them. That walks the
	 * link's rails, under state->lock.
	 */
	if (usable && rx_path->rail->peer->remote_host_known &&
	    tbv_qp_rail_same_host(tqp, rx_path->rail) &&
	    tbv_route_rail_heard_locked(rx_path->rail) &&
	    !tbv_route_link_exclusive_locked(rx_path->rail->peer)) {
		mutex_unlock(&state->lock);
		return rx_path;
	}
	path = tbv_select_native_data_path_for_qp_locked(tqp);
	mutex_unlock(&state->lock);
	if (path)
		*selected_ref = true;
	return path;
}

static void tbv_kick_paths(struct tbv_path **paths, u32 path_count)
{
	u32 i;

	for (i = 0; i < path_count; i++)
		tbv_path_kick_tx(paths[i]);
}

static bool tbv_ibdev_port_active(struct tbv_ibdev *dev)
{
	bool active;

	/*
	 * Per-rail ib_device: port state must reflect *this* rail only,
	 * never aggregate over sibling rails. Otherwise a device pinned to a
	 * dead lane could report ACTIVE because some other lane on the same
	 * backend is still up, which lies to userspace and to RCCL/UCX.
	 * dev->rail changes under state->lock.
	 */
	mutex_lock(&dev->state->lock);
	active = tbv_ibdev_rail_publish_ready_locked(dev->state, dev->rail);
	mutex_unlock(&dev->state->lock);
	return active;
}

static int tbv_query_device(struct ib_device *ibdev,
			    struct ib_device_attr *attr,
			    struct ib_udata *udata)
{
	memset(attr, 0, sizeof(*attr));
	attr->vendor_id = 0x1d6b;
	attr->vendor_part_id = 0x5442;
	attr->hw_ver = 1;
	attr->fw_ver = 0;
	attr->sys_image_guid = ibdev->node_guid;
	attr->device_cap_flags = IB_DEVICE_CHANGE_PHY_PORT;
	if (!tbv_dmabuf_verbs_enabled()) {
		attr->device_cap_flags |= IB_DEVICE_MEM_MGT_EXTENSIONS;
		attr->max_fast_reg_page_list_len = TBV_IBDEV_MAX_FAST_REG_PAGES;
	}
	attr->kernel_cap_flags = IBK_LOCAL_DMA_LKEY;
	attr->max_mr_size = U64_MAX;
	attr->page_size_cap = TBV_IBDEV_PAGE_SIZE_CAP;
	attr->max_qp = TBV_IBDEV_MAX_QP;
	attr->max_qp_wr = TBV_IBDEV_MAX_QP_WR;
	attr->max_send_sge = TBV_IBDEV_MAX_SGE;
	attr->max_recv_sge = TBV_IBDEV_MAX_SGE;
	attr->max_sge_rd = TBV_IBDEV_MAX_SGE;
	attr->max_cq = TBV_IBDEV_MAX_CQ;
	attr->max_cqe = TBV_IBDEV_MAX_CQE;
	attr->max_mr = 1024;
	attr->max_pd = 256;
	attr->max_qp_rd_atom = TBV_IBDEV_MAX_QP_RD_ATOM;
	attr->max_res_rd_atom = TBV_IBDEV_MAX_QP * TBV_IBDEV_MAX_QP_RD_ATOM;
	attr->max_qp_init_rd_atom = TBV_IBDEV_MAX_QP_RD_ATOM;
	attr->atomic_cap = IB_ATOMIC_NONE;
	attr->max_pkeys = 1;
	attr->local_ca_ack_delay = 15;
	return 0;
}

/*
 * Per-rail traffic as RDMA port counters, readable by anyone under
 * /sys/class/infiniband/<dev>/ports/1/hw_counters/ and with rdma statistic.
 */
enum tbv_hw_stat {
	TBV_HW_STAT_TX_BYTES,
	TBV_HW_STAT_RX_BYTES,
	TBV_HW_STAT_TX_FRAMES,
	TBV_HW_STAT_RX_FRAMES,
	TBV_HW_STAT_RX_LOST_FRAMES,
};

static const struct rdma_stat_desc tbv_hw_stat_descs[] = {
	[TBV_HW_STAT_TX_BYTES] = { .name = "tx_bytes" },
	[TBV_HW_STAT_RX_BYTES] = { .name = "rx_bytes" },
	[TBV_HW_STAT_TX_FRAMES] = { .name = "tx_frames" },
	[TBV_HW_STAT_RX_FRAMES] = { .name = "rx_frames" },
	[TBV_HW_STAT_RX_LOST_FRAMES] = { .name = "rx_lost_frames" },
};

static struct rdma_hw_stats *tbv_alloc_hw_port_stats(struct ib_device *ibdev,
						     u32 port_num)
{
	return rdma_alloc_hw_stats_struct(tbv_hw_stat_descs,
					  ARRAY_SIZE(tbv_hw_stat_descs),
					  RDMA_HW_STATS_DEFAULT_LIFESPAN);
}

static int tbv_get_hw_stats(struct ib_device *ibdev,
			    struct rdma_hw_stats *stats, u32 port, int index)
{
	struct tbv_ibdev *dev = container_of(ibdev, struct tbv_ibdev, base);
	struct tbv_path *path;

	/* The rail may go away, and the device take another: under the lock. */
	mutex_lock(&dev->state->lock);
	if (!dev->rail) {
		mutex_unlock(&dev->state->lock);
		memset(stats->value, 0,
		       sizeof(stats->value[0]) * stats->num_counters);
		return stats->num_counters;
	}
	path = &dev->rail->path;
	stats->value[TBV_HW_STAT_TX_BYTES] = atomic64_read(&path->tx_bytes);
	stats->value[TBV_HW_STAT_RX_BYTES] = atomic64_read(&path->rx_bytes);
	stats->value[TBV_HW_STAT_TX_FRAMES] =
		atomic64_read(&path->data_tx_posted) +
		atomic64_read(&path->control_tx_posted);
	stats->value[TBV_HW_STAT_RX_FRAMES] =
		atomic64_read(&path->data_rx_completed);
	stats->value[TBV_HW_STAT_RX_LOST_FRAMES] =
		atomic64_read(&path->data_rx_lost);
	mutex_unlock(&dev->state->lock);
	return stats->num_counters;
}

static int tbv_query_port(struct ib_device *ibdev, u32 port_num,
			  struct ib_port_attr *attr)
{
	struct tbv_ibdev *dev = container_of(ibdev, struct tbv_ibdev, base);
	bool active;

	if (port_num != 1)
		return -EINVAL;

	memset(attr, 0, sizeof(*attr));
	active = tbv_ibdev_port_active(dev);
	attr->state = active ? IB_PORT_ACTIVE : IB_PORT_DOWN;
	attr->phys_state = active ? IB_PORT_PHYS_STATE_LINK_UP :
				    IB_PORT_PHYS_STATE_DISABLED;
	attr->max_mtu = IB_MTU_4096;
	attr->active_mtu = IB_MTU_4096;
	attr->max_msg_sz = TBV_NATIVE_DATA_MAX_MSG_SIZE;
	attr->lid = 0;
	attr->gid_tbl_len = TBV_IBDEV_GID_TBL_LEN;
	attr->pkey_tbl_len = 1;
	attr->max_vl_num = 1;
	attr->active_width = IB_WIDTH_4X;
	attr->active_speed = IB_SPEED_FDR10;
	return 0;
}

/*
 * Tells the RDMA core and its clients (port state cache, rdma_cm, ULPs)
 * that the port went DOWN (IB_EVENT_PORT_ERR) or ACTIVE: a device kept
 * without a link, or one that took a link again.
 */
static void tbv_ibdev_port_event(struct tbv_ibdev *dev,
				 enum ib_event_type type)
{
	struct ib_event event = {
		.device = &dev->base,
		.event = type,
		.element.port_num = 1,
	};

	ib_dispatch_event(&event);
}

/*
 * Tells the RDMA core the port state @dev has now: IB_EVENT_PORT_ERR once
 * it is kept without a link, IB_EVENT_PORT_ACTIVE once it has one again.
 * Keep and adopt call it after rail_register_lock drops, so for one device
 * a keep's report can run after the adopt that followed it (a rail of the
 * same NHI and lane up within the keep's RCU grace period). Under
 * port_event_lock each report reads the current dev->rail and sends an
 * event only when that differs from what was last reported: the last
 * event always matches the rail the device has, and a stale report sends
 * nothing. The caller holds a reference on the device.
 */
static void tbv_ibdev_report_port(struct tbv_ibdev *dev)
{
	bool linked;

	mutex_lock(&dev->port_event_lock);
	mutex_lock(&dev->state->lock);
	linked = !!dev->rail;
	mutex_unlock(&dev->state->lock);
	if (linked != dev->port_reported_active) {
		dev->port_reported_active = linked;
		tbv_ibdev_port_event(dev, linked ? IB_EVENT_PORT_ACTIVE :
						   IB_EVENT_PORT_ERR);
	}
	mutex_unlock(&dev->port_event_lock);
}

static int tbv_get_port_immutable(struct ib_device *ibdev, u32 port_num,
				  struct ib_port_immutable *immutable)
{
	struct ib_port_attr attr;
	int ret = 0;

	ret = tbv_query_port(ibdev, port_num, &attr);
	if (ret)
		return ret;

	immutable->pkey_tbl_len = attr.pkey_tbl_len;
	immutable->gid_tbl_len = attr.gid_tbl_len;
	immutable->core_cap_flags = RDMA_CORE_PORT_IBA_ROCE_UDP_ENCAP;
	immutable->max_mad_size = IB_MGMT_MAD_SIZE;
	/* DMA-BUF verbs accepts RC QPs only, so kernel MAD/GSI and IB CM
	 * clients cannot operate on these ports. Keep the RoCE addressing
	 * and GID capabilities while avoiding unsupported QP1 creation.
	 */
	if (tbv_dmabuf_verbs_enabled()) {
		immutable->core_cap_flags &= ~(RDMA_CORE_CAP_IB_MAD |
					     RDMA_CORE_CAP_IB_CM);
		immutable->max_mad_size = 0;
	}
	return 0;
}

static enum rdma_link_layer tbv_get_link_layer(struct ib_device *ibdev,
					       u32 port_num)
{
	return IB_LINK_LAYER_ETHERNET;
}

static const char *tbv_ibdev_netdev_name(void)
{
	if (!roce_netdev || !*roce_netdev)
		return NULL;

	return roce_netdev;
}

static int tbv_ibdev_attach_netdev(struct tbv_ibdev *dev)
{
	const char *name = tbv_ibdev_netdev_name();
	struct net_device *ndev;
	int ret = 0;

	if (!name)
		return 0;

	ndev = dev_get_by_name(&init_net, name);
	if (!ndev)
		return -EPROBE_DEFER;

	if (ndev->reg_state != NETREG_REGISTERED) {
		dev_put(ndev);
		return -EPROBE_DEFER;
	}

	ret = ib_device_set_netdev(&dev->base, ndev, 1);
	if (ret) {
		dev_put(ndev);
		return ret;
	}

	WRITE_ONCE(dev->netdev, ndev);
	dev_put(ndev);
	return 0;
}

static void tbv_ibdev_detach_netdev(struct tbv_ibdev *dev)
{
	if (!dev->netdev)
		return;

	ib_device_set_netdev(&dev->base, NULL, 1);
	/* tbv_mad_ibdev_locked() reads it under state->lock alone. */
	WRITE_ONCE(dev->netdev, NULL);
}

static int tbv_query_gid(struct ib_device *ibdev, u32 port_num, int index,
			 union ib_gid *gid)
{
	if (port_num != 1 || index < 0 || index >= TBV_IBDEV_GID_TBL_LEN)
		return -EINVAL;

	memset(gid, 0, sizeof(*gid));
	gid->global.subnet_prefix = cpu_to_be64(0xfe80000000000000ULL);
	gid->global.interface_id = ibdev->node_guid;
	return 0;
}

static int tbv_add_gid(const struct ib_gid_attr *attr, void **context)
{
	*context = NULL;
	return 0;
}

static int tbv_del_gid(const struct ib_gid_attr *attr, void **context)
{
	*context = NULL;
	return 0;
}

static int tbv_query_pkey(struct ib_device *ibdev, u32 port_num, u16 index,
			  u16 *pkey)
{
	if (port_num != 1 || index)
		return -EINVAL;
	*pkey = 0xffff;
	return 0;
}

static int tbv_create_ah(struct ib_ah *ah, struct rdma_ah_init_attr *attr,
			 struct ib_udata *udata)
{
	struct tbv_ah *tah = container_of(ah, struct tbv_ah, base);
	const struct rdma_ah_attr *ah_attr;

	if (!attr || !attr->ah_attr || udata)
		return -EOPNOTSUPP;

	ah_attr = attr->ah_attr;
	if (rdma_ah_get_port_num(ah_attr) != 1 ||
	    ah_attr->type != RDMA_AH_ATTR_TYPE_ROCE ||
	    !(rdma_ah_get_ah_flags(ah_attr) & IB_AH_GRH))
		return -EINVAL;

	tah->attr = *ah_attr;
	tah->attr.grh.sgid_attr = NULL;
	return 0;
}

static int tbv_modify_ah(struct ib_ah *ah, struct rdma_ah_attr *ah_attr)
{
	struct tbv_ah *tah = container_of(ah, struct tbv_ah, base);

	if (!ah_attr ||
	    rdma_ah_get_port_num(ah_attr) != 1 ||
	    ah_attr->type != RDMA_AH_ATTR_TYPE_ROCE ||
	    !(rdma_ah_get_ah_flags(ah_attr) & IB_AH_GRH))
		return -EINVAL;

	tah->attr = *ah_attr;
	tah->attr.grh.sgid_attr = NULL;
	return 0;
}

static int tbv_query_ah(struct ib_ah *ah, struct rdma_ah_attr *ah_attr)
{
	struct tbv_ah *tah = container_of(ah, struct tbv_ah, base);

	if (!ah_attr)
		return -EINVAL;

	*ah_attr = tah->attr;
	ah_attr->grh.sgid_attr = NULL;
	return 0;
}

static int tbv_destroy_ah(struct ib_ah *ah, u32 flags)
{
	return 0;
}

static int tbv_alloc_ucontext(struct ib_ucontext *context,
			      struct ib_udata *udata)
{
	struct tbv_ucontext *ctx = container_of(context, struct tbv_ucontext,
						base);

	ctx->owner = tbv_ibdev_state(context->device);
	atomic_inc(&ctx->owner->verbs_ucontexts);
	return 0;
}

static void tbv_dealloc_ucontext(struct ib_ucontext *context)
{
	struct tbv_ucontext *ctx = container_of(context, struct tbv_ucontext,
						base);

	if (ctx->owner)
		atomic_dec(&ctx->owner->verbs_ucontexts);
}

/*
 * Lets ib_unregister_device() go ahead while processes still have the device
 * open: the RDMA core destroys their QPs, CQs, MRs and PDs itself, and they
 * get IB_EVENT_DEVICE_FATAL and errors from every later verb. Without this
 * hook ib_uverbs waits, with no time limit, until each of them closes the
 * device, and so does the unbind or link removal that unregisters it.
 * Nothing to zap: the driver maps nothing into user space; every verb
 * (post_send, poll_cq included) is a uverbs command.
 */
static void tbv_disassociate_ucontext(struct ib_ucontext *context)
{
}

static int tbv_alloc_pd(struct ib_pd *pd, struct ib_udata *udata)
{
	struct tbv_pd *tpd = container_of(pd, struct tbv_pd, base);

	tpd->owner = tbv_ibdev_state(pd->device);
	atomic_inc(&tpd->owner->verbs_pds);
	return 0;
}

static int tbv_dealloc_pd(struct ib_pd *pd, struct ib_udata *udata)
{
	struct tbv_pd *tpd = container_of(pd, struct tbv_pd, base);

	if (tpd->owner)
		atomic_dec(&tpd->owner->verbs_pds);
	return 0;
}

static int tbv_create_qp(struct ib_qp *qp, struct ib_qp_init_attr *init_attr,
			 struct ib_udata *udata)
{
	struct tbv_qp *tqp = container_of(qp, struct tbv_qp, base);
	struct tbv_state *state = tbv_ibdev_state(qp->device);
	struct tbv_ibdev *dev = tbv_to_ibdev(qp->device);
	unsigned long flags;
	bool gsi;
	int qpn;
	int ret;

	if (!init_attr || init_attr->srq)
		return -EOPNOTSUPP;
	if (tbv_dmabuf_verbs_enabled() && init_attr->qp_type != IB_QPT_RC)
		return -EOPNOTSUPP;
	gsi = init_attr->qp_type == IB_QPT_GSI;
	if (init_attr->qp_type != IB_QPT_RC &&
	    init_attr->qp_type != IB_QPT_UC &&
	    init_attr->qp_type != IB_QPT_GSI)
		return -EOPNOTSUPP;
	/*
	 * The transport cannot retransmit on its own: a SEND that arrives
	 * before the peer has posted its receive gets an RNR NAK.  With the
	 * verbs defaults (rnr_retry = 0, retry_cnt = 0) that SEND completes
	 * immediately with RNR_RETRY_EXC_ERR and marks the QP in error,
	 * taking the whole connection down on a single scheduler-induced
	 * race between the sender's post_send and the receiver's
	 * post_recv.  Default data QPs to infinite RNR retries and a retry
	 * count instead: the SEND then waits for the peer's advertised
	 * recv credits (see tbv_send_rnr_waits_for_recv_credit).  Users can
	 * still override both through modify_qp (IB_QP_RNR_RETRY /
	 * IB_QP_RETRY_CNT).
	 */
	if (!gsi) {
		tqp->attr.rnr_retry = 7; /* infinite, per the IB spec */
		tqp->attr.retry_cnt = TBV_SEND_MAX_RETRIES;
	}
	if (gsi && (udata || init_attr->port_num != 1))
		return -EOPNOTSUPP;

	mutex_lock(&state->lock);
	tqp->rail = tbv_select_qp_rail_locked(dev, gsi,
					      &tqp->rail_binding_counted);
	/* No bindable link of the device's own: unbound until RTR. */
	if (!tqp->rail && !tbv_qp_creates_unbound_locked(dev, gsi)) {
		mutex_unlock(&state->lock);
		return -ENOTCONN;
	}
	mutex_unlock(&state->lock);
	if (init_attr->cap.max_send_wr > TBV_IBDEV_MAX_QP_WR ||
	    init_attr->cap.max_recv_wr > TBV_IBDEV_MAX_QP_WR ||
	    init_attr->cap.max_send_sge > TBV_IBDEV_MAX_SGE ||
	    init_attr->cap.max_recv_sge > TBV_IBDEV_MAX_SGE) {
		ret = -EINVAL;
		goto err_put_rail;
	}

	if (gsi) {
		qpn = TBV_GSI_QPN;
	} else {
		qpn = tbv_alloc_qpn();
		if (qpn < 0) {
			ret = qpn;
			goto err_put_rail;
		}
	}

	if (init_attr->cap.max_recv_wr) {
		tqp->recvq = kcalloc(init_attr->cap.max_recv_wr,
				     sizeof(*tqp->recvq), GFP_KERNEL);
		if (!tqp->recvq) {
			if (!gsi)
				ida_free(&tbv_qpn_ida, qpn);
			ret = -ENOMEM;
			goto err_put_rail;
		}
		tqp->recvq_size = init_attr->cap.max_recv_wr;
	}

	tqp->init_attr = *init_attr;
	tqp->owner = state;
	spin_lock_init(&tqp->lock);
	mutex_init(&tqp->rx_lock);
	mutex_init(&tqp->ack_lock);
	mutex_init(&tqp->post_lock);
	mutex_init(&tqp->flush_mutex);
	init_waitqueue_head(&tqp->credit_wait);
	init_waitqueue_head(&tqp->refs_wait);
	refcount_set(&tqp->refs, 1);
	init_completion(&tqp->refs_zero);
	INIT_LIST_HEAD(&tqp->pending_sends);
	INIT_LIST_HEAD(&tqp->held_sends);
	INIT_LIST_HEAD(&tqp->pending_reads);
	INIT_LIST_HEAD(&tqp->sq_order);
	INIT_LIST_HEAD(&tqp->pending_read_resps);
	INIT_LIST_HEAD(&tqp->rx_reorder);
	hash_init(tqp->rx_reorder_hash);
	INIT_WORK(&tqp->error_work, tbv_qp_error_work);
	INIT_WORK(&tqp->recv_flush_work, tbv_qp_recv_flush_work);
	INIT_DELAYED_WORK(&tqp->timeout_work, tbv_qp_timeout_work);
	tqp->state = IB_QPS_RESET;
	tqp->type = init_attr->qp_type;
	tqp->qpn_allocated = !gsi;
	spin_lock_irqsave(&tqp->lock, flags);
	tbv_qp_pace_init_locked(tqp, 0);
	spin_unlock_irqrestore(&tqp->lock, flags);
	qp->qp_num = qpn;
	init_attr->cap.max_inline_data = 0;
	if (!gsi) {
		xa_lock_irqsave(&tqp->owner->verbs_qps_xa, flags);
		ret = __xa_insert(&tqp->owner->verbs_qps_xa, qpn, tqp,
				  GFP_KERNEL);
		xa_unlock_irqrestore(&tqp->owner->verbs_qps_xa, flags);
		if (ret) {
			kfree(tqp->recvq);
			ida_free(&tbv_qpn_ida, qpn);
			tqp->qpn_allocated = false;
			goto err_put_rail;
		}
	} else {
		mutex_lock(&state->lock);
		if (dev->gsi_qp) {
			mutex_unlock(&state->lock);
			kfree(tqp->recvq);
			ret = -EBUSY;
			goto err_put_rail;
		}
		dev->gsi_qp = tqp;
		mutex_unlock(&state->lock);
	}
	atomic_inc(&tqp->owner->verbs_qps);
	tbv_dmabuf_progress_arm();
	if (!tqp->rail)
		pr_debug("qp %u: created on %s with no bindable link of its own; it binds to a link to its destination at RTR\n",
			 qp->qp_num, dev->name);
	return 0;

err_put_rail:
	tbv_qp_unbind_rail(tqp);
	return ret;
}

/* Timed tools can destroy a QP with a full SQ. A healthy close first drains
 * accepted work, leaving incoming requests alive until the peer becomes quiet.
 * The raw-frame cancellation path still quarantines a truly interrupted DMA.
 * New local posts are serialized out; existing callbacks retain their refs. */
static void tbv_dmabuf_drain_qp(struct tbv_qp *tqp)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(2000), quiet = 0;
	u64 start = tbv_perf_clock();
	struct tbv_perf_id perf = { .src_qp = tqp->base.qp_num };
	int ret = -ETIMEDOUT;

	if (!tbv_dmabuf_verbs_enabled())
		return;
	mutex_lock(&tqp->post_lock);
	WRITE_ONCE(tqp->dmabuf_draining, true);
	mutex_unlock(&tqp->post_lock);
	while (time_before(jiffies, deadline)) {
		if (READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))
			break;
		if (!READ_ONCE(tqp->sendq_count) && refcount_read(&tqp->refs) == 1) {
			if (!quiet)
				quiet = jiffies + msecs_to_jiffies(100);
			if (time_after_eq(jiffies, quiet)) {
				ret = 0;
				break;
			}
		} else {
			quiet = 0;
		}
		msleep(5);
	}
	tbv_perf_span(&perf, "qp_drain", start, ret, READ_ONCE(tqp->sendq_count));
}

/* The tail of a destroy: the QP's own reference is the last one left. */
static void tbv_qp_destroy_finish(struct tbv_qp *tqp)
{
	unsigned long flags;
	u32 pending;

	if (tqp->owner && tqp->qpn_allocated) {
		xa_lock_irqsave(&tqp->owner->verbs_qps_xa, flags);
		__xa_erase(&tqp->owner->verbs_qps_xa, tqp->base.qp_num);
		xa_unlock_irqrestore(&tqp->owner->verbs_qps_xa, flags);
	}

	tbv_qp_put(tqp);
	wait_for_completion(&tqp->refs_zero);
	tbv_qp_flush_active_rx(tqp);
	tbv_qp_flush_reorder(tqp);

	pending = tqp->recv_count;
	if (tqp->owner && pending)
		atomic_sub(pending, &tqp->owner->verbs_recv_wqes);
	kfree(tqp->recvq);
	tqp->recvq = NULL;
	if (tqp->owner)
		atomic_dec(&tqp->owner->verbs_qps);
	tbv_qp_unbind_rail(tqp);
}

static int tbv_destroy_qp(struct ib_qp *qp, struct ib_udata *udata)
{
	struct tbv_qp *tqp = container_of(qp, struct tbv_qp, base);
	LIST_HEAD(flush);
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->destroyed) {
		/* tbv_qp_reap() finished an earlier destroy that timed out. */
		spin_unlock_irqrestore(&tqp->lock, flags);
		tbv_qp_destroy_quiesce(tqp);
		return 0;
	}
	tqp->destroying = true;
	tqp->destroy_failed = false;
	spin_unlock_irqrestore(&tqp->lock, flags);

	tbv_dmabuf_drain_qp(tqp);
	spin_lock_irqsave(&tqp->lock, flags);
	tqp->closing = true;
	spin_unlock_irqrestore(&tqp->lock, flags);
	tbv_dmabuf_cancel_recv(tqp);

	/* Its own device: its rail may be gone, or another device's now. */
	if (tqp->type == IB_QPT_GSI && tqp->owner) {
		struct tbv_ibdev *dev = tbv_to_ibdev(qp->device);

		mutex_lock(&tqp->owner->lock);
		if (dev->gsi_qp == tqp)
			dev->gsi_qp = NULL;
		mutex_unlock(&tqp->owner->lock);
	}

	wake_up_all(&tqp->credit_wait);
	cancel_delayed_work_sync(&tqp->timeout_work);
	spin_lock_irqsave(&tqp->lock, flags);
	tqp->timeout_work_armed = false;
	spin_unlock_irqrestore(&tqp->lock, flags);

	if (tbv_dmabuf_verbs_enabled())
		mutex_lock(&tqp->ack_lock);
	tbv_qp_flush_sends(tqp, &flush);
	while (!list_empty(&flush)) {
		struct tbv_send_ctx *send =
			list_first_entry(&flush, struct tbv_send_ctx, node);
		int status = send->completion_status;

		list_del_init(&send->node);
		tbv_cancel_send_ctx_packets(send);
		tbv_send_complete(send, status);
		tbv_send_ctx_put(send);
	}
	if (tbv_dmabuf_verbs_enabled())
		mutex_unlock(&tqp->ack_lock);

	tbv_qp_flush_reads(tqp, &flush);
	while (!list_empty(&flush)) {
		struct tbv_read_ctx *read =
			list_first_entry(&flush, struct tbv_read_ctx, node);

		list_del_init(&read->node);
		tbv_cancel_read_ctx_packets(read);
		tbv_read_complete(read, -ECANCELED);
		tbv_read_ctx_put(read);
	}

	tbv_qp_cancel_read_resps(tqp, &flush);
	while (!list_empty(&flush)) {
		struct tbv_read_resp_ctx *ctx =
			list_first_entry(&flush, struct tbv_read_resp_ctx, node);

		list_del_init(&ctx->node);
		tbv_read_resp_ctx_put(ctx);
	}

	/*
	 * Build jobs parked for staging frames hold send references; wake
	 * them so they see the QP closing. If a link being removed still
	 * holds frames after a second, stop its rings: they will not drain.
	 */
	if (tqp->owner)
		tbv_ibdev_kick_rails(tqp->owner, false);
	if (!wait_event_timeout(tqp->refs_wait,
				refcount_read(&tqp->refs) == 1,
				msecs_to_jiffies(1000)) && tqp->owner)
		tbv_ibdev_kick_rails(tqp->owner, true);
	if (!wait_event_timeout(tqp->refs_wait,
				refcount_read(&tqp->refs) == 1,
				msecs_to_jiffies(4000))) {
		pr_warn("QP %u destroy timed out with %u refs; leaving it closing for retry\n",
			qp->qp_num, refcount_read(&tqp->refs));
		spin_lock_irqsave(&tqp->lock, flags);
		tqp->destroying = false;
		tqp->destroy_failed = true;
		spin_unlock_irqrestore(&tqp->lock, flags);
		return -ETIMEDOUT;
	}

	tbv_qp_destroy_quiesce(tqp);
	tbv_qp_destroy_finish(tqp);
	return 0;
}

/*
 * Finishes the destroy of a QP whose tbv_destroy_qp() timed out, once only
 * the caller's reference and the QP's own are left: frees what destroy would
 * have and drops the rail binding, so the rail can go away. The QP's memory
 * stays with the RDMA core. A later destroy of it (a retry from user space)
 * then just returns 0. Called with a reference the caller does not drop.
 */
static bool tbv_qp_reap(struct tbv_qp *tqp)
{
	unsigned long flags;
	bool reap = false;

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->destroy_failed && !tqp->destroying && !tqp->destroyed &&
	    refcount_read(&tqp->refs) == 2) {
		tqp->destroy_failed = false;
		tqp->destroyed = true;
		reap = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (!reap)
		return false;

	pr_info("qp %u: finishing a destroy that timed out; its references have drained\n",
		tqp->base.qp_num);
	/* Our reference: tbv_qp_destroy_finish() waits for the QP's own. */
	refcount_dec(&tqp->refs);
	tbv_qp_destroy_finish(tqp);
	return true;
}

static int tbv_validate_modify_qp_locked(struct tbv_qp *tqp,
					 struct ib_qp_attr *attr, int attr_mask,
					 enum ib_qp_state *cur_state,
					 enum ib_qp_state *next_state)
{
	lockdep_assert_held(&tqp->lock);

	*cur_state = tqp->state;
	*next_state = (attr_mask & IB_QP_STATE) ? attr->qp_state : *cur_state;

	if ((attr_mask & IB_QP_CUR_STATE) &&
	    attr->cur_qp_state != *cur_state)
		return -EINVAL;
	if (!ib_modify_qp_is_ok(*cur_state, *next_state, tqp->type, attr_mask)) {
		pr_warn_ratelimited("modify_qp invalid transition qpn=%u type=%u cur=%u next=%u mask=0x%x\n",
				    tqp->base.qp_num, tqp->type,
				    *cur_state, *next_state, attr_mask);
		return -EINVAL;
	}

	return 0;
}

static int tbv_modify_qp(struct ib_qp *qp, struct ib_qp_attr *attr,
			 int attr_mask, struct ib_udata *udata)
{
	struct tbv_qp *tqp = container_of(qp, struct tbv_qp, base);
	struct tbv_ibdev *dev = container_of(qp->device, struct tbv_ibdev, base);
	struct tbv_rail *route_rail = NULL;
	struct tbv_rail *old_rail = NULL;
	enum ib_qp_state cur_state;
	enum ib_qp_state next_state;
	unsigned long flags;
	bool flush_error = false;
	bool reset = false;
	u32 gen = 0;
	bool route_counted = false;
	bool old_counted = false;
	u16 route_dst = 0;
	u16 route_via = 0;
	u32 route_bw_mbps = 0;
	bool route;
	int ret = 0;

	if (!attr)
		return -EINVAL;

	if ((attr_mask & IB_QP_MAX_DEST_RD_ATOMIC) &&
	    attr->max_dest_rd_atomic > TBV_IBDEV_MAX_READ_CTX)
		return -EINVAL;
	if ((attr_mask & IB_QP_MAX_QP_RD_ATOMIC) &&
	    attr->max_rd_atomic > TBV_IBDEV_MAX_READ_CTX)
		return -EINVAL;

	/*
	 * Route by destination on the way from INIT to RTR, before the QP can
	 * carry traffic: once it can, RX and post paths read tqp->rail without
	 * locks. state->lock is held from choosing the rail until the
	 * transition is validated and the binding swapped, so a rail that
	 * starts going away meanwhile is either not chosen or found bound
	 * (tbv_ibdev_release_rail_qps()). A QP created unbound (its device
	 * had no bindable link of its own) takes its first rail here, on any
	 * device's link to its destination; with none, the modify fails and
	 * the QP stays in INIT, unbound, as a QP finding no link at RTR does.
	 */
	route = (attr_mask & IB_QP_AV) && (attr_mask & IB_QP_STATE) &&
		attr->qp_state == IB_QPS_RTR &&
		READ_ONCE(tqp->state) == IB_QPS_INIT &&
		tbv_qp_routes_by_dest(tqp, dev, &attr->ah_attr);
	if (route) {
		bool local = tbv_qp_prepare_dest(dev, &attr->ah_attr);

		mutex_lock(&dev->state->lock);
		ret = tbv_qp_select_dest_rail_locked(tqp, dev, &attr->ah_attr,
						     local, &route_rail,
						     &route_counted,
						     &route_dst, &route_via,
						     &route_bw_mbps);
		if (ret) {
			mutex_unlock(&dev->state->lock);
			return ret;
		}
	}

	spin_lock_irqsave(&tqp->lock, flags);
	ret = tbv_validate_modify_qp_locked(tqp, attr, attr_mask, &cur_state,
					    &next_state);
	if (ret)
		goto out_unlock;
	/* Created unbound: it needs its destination now. */
	if (cur_state == IB_QPS_INIT && next_state == IB_QPS_RTR &&
	    tbv_qp_rtr_needs_dest(tqp, route_rail)) {
		ret = -ENOTCONN;
		goto out_unlock;
	}

	if (route && cur_state == IB_QPS_INIT && next_state == IB_QPS_RTR) {
		WRITE_ONCE(tqp->route_dst, route_dst);
		WRITE_ONCE(tqp->route_via, route_via);
		tqp->route_rebind_since = 0;
		tbv_qp_pace_init_locked(tqp, route_bw_mbps);
	}
	if (route_rail && cur_state == IB_QPS_INIT &&
	    next_state == IB_QPS_RTR) {
		old_rail = tqp->rail;
		old_counted = tqp->rail_binding_counted;
		WRITE_ONCE(tqp->rail, route_rail);
		tqp->rail_binding_counted = route_counted;
		route_rail = NULL;
	}

	if (attr_mask & IB_QP_STATE) {
		flush_error = attr->qp_state == IB_QPS_ERR;
		reset = cur_state != IB_QPS_RESET &&
			attr->qp_state == IB_QPS_RESET;
		tqp->state = attr->qp_state;
		tqp->attr.qp_state = attr->qp_state;
		if (reset)
			tbv_qp_reset_locked(tqp);
		gen = tqp->reset_gen;
	}
	if (attr_mask & IB_QP_PKEY_INDEX)
		tqp->attr.pkey_index = attr->pkey_index;
	if (attr_mask & IB_QP_PORT)
		tqp->attr.port_num = attr->port_num;
	if (attr_mask & IB_QP_QKEY)
		tqp->attr.qkey = attr->qkey;
	if (attr_mask & IB_QP_ACCESS_FLAGS)
		tqp->attr.qp_access_flags = attr->qp_access_flags;
	if (attr_mask & IB_QP_AV)
		tqp->attr.ah_attr = attr->ah_attr;
	if (attr_mask & IB_QP_PATH_MTU)
		tqp->attr.path_mtu = attr->path_mtu;
	if (attr_mask & IB_QP_DEST_QPN) {
		/*
		 * Credits that came before the peer was known from another QP
		 * (the old peer of a QP reset and used again) are not this
		 * peer's: dropped, not a failed modify.
		 */
		if (tqp->early_remote_recv_credit_src_known &&
		    tqp->early_remote_recv_credit_src_qp != attr->dest_qp_num)
			tqp->remote_recv_credits = 0;
		tqp->early_remote_recv_credit_src_known = false;
		tqp->attr.dest_qp_num = attr->dest_qp_num;
		tqp->dest_qp_known = true;
	}
	if (attr_mask & IB_QP_RQ_PSN) {
		tqp->rx_expected_psn = attr->rq_psn & TBV_PSN_MASK;
		tqp->attr.rq_psn = attr->rq_psn & TBV_PSN_MASK;
	}
	if (attr_mask & IB_QP_MAX_DEST_RD_ATOMIC)
		tqp->attr.max_dest_rd_atomic = attr->max_dest_rd_atomic;
	if (attr_mask & IB_QP_MIN_RNR_TIMER)
		tqp->attr.min_rnr_timer = attr->min_rnr_timer;
	if (attr_mask & IB_QP_SQ_PSN) {
		tqp->send_psn = attr->sq_psn & TBV_PSN_MASK;
		tqp->attr.sq_psn = attr->sq_psn & TBV_PSN_MASK;
	}
	if (attr_mask & IB_QP_TIMEOUT) {
		tqp->attr.timeout = attr->timeout;
		tqp->ack_timeout_set = true;
	}
	if (attr_mask & IB_QP_RETRY_CNT)
		tqp->attr.retry_cnt = attr->retry_cnt;
	if (attr_mask & IB_QP_RNR_RETRY)
		tqp->attr.rnr_retry = attr->rnr_retry;
	if (attr_mask & IB_QP_MAX_QP_RD_ATOMIC)
		tqp->attr.max_rd_atomic = attr->max_rd_atomic;
out_unlock:
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (route) {
		/* The rail not taken: never published. */
		tbv_rail_release_binding(route_rail, route_counted);
		mutex_unlock(&dev->state->lock);
	}
	/*
	 * The binding given up: tbv_qp_rail_same_host() and the DMA-BUF send
	 * retry read tqp->rail under RCU alone, so it goes after a grace
	 * period, with no locks held, as for a routed QP moved off an
	 * exclusive link (tbv_qp_rebound_release()).
	 */
	if (old_rail) {
		synchronize_rcu();
		tbv_rail_release_binding(old_rail, old_counted);
	}
	if (ret)
		return ret;
	if (flush_error)
		tbv_qp_flush_error(tqp, gen);
	if (reset)
		tbv_qp_reset_finish(tqp, gen);
	if (attr_mask & (IB_QP_STATE | IB_QP_DEST_QPN))
		tbv_qp_advertise_recv_credits(tqp);
	return 0;
}

static int tbv_query_qp(struct ib_qp *qp, struct ib_qp_attr *attr,
			int attr_mask, struct ib_qp_init_attr *init_attr)
{
	struct tbv_qp *tqp = container_of(qp, struct tbv_qp, base);

	if (attr)
		*attr = tqp->attr;
	if (attr)
		attr->qp_state = tqp->state;
	if (init_attr)
		*init_attr = tqp->init_attr;
	return 0;
}

static void tbv_send_ctx_get(struct tbv_send_ctx *send)
{
	refcount_inc(&send->refs);
}

static void tbv_send_ctx_put(struct tbv_send_ctx *send)
{
	if (refcount_dec_and_test(&send->refs)) {
		tbv_release_send_segments(send->segs, send->nsegs);
		atomic64_dec(&send->tqp->owner->data_wr_live);
		tbv_qp_put(send->tqp);
		kfree(send);
	}
}

static bool tbv_send_complete(struct tbv_send_ctx *send, int status)
{
	struct tbv_qp *tqp = send->tqp;
	unsigned long flags;
	bool complete = false;

	spin_lock_irqsave(&send->lock, flags);
	if (!send->completed) {
		send->completed = true;
		complete = true;
	}
	spin_unlock_irqrestore(&send->lock, flags);
	if (!complete)
		return false;

	/*
	 * Error, timeout and flush paths cancel before completing. A native send
	 * that succeeded without retransmission has no packet left in a path's
	 * software queue: the peer acknowledged each fragment, so each was
	 * dequeued and sent exactly once. Frames still on a ring hold their own
	 * send reference. Skip the cancel walk then; it scans the whole path
	 * queue and every ring slot under the path's TX lock.
	 */
	if (status || send->retries || send->rnr_retries)
		tbv_cancel_send_ctx_packets(send);

	{
		struct ib_wc wc = {};

		wc.wr_id = send->wr_id;
		if (!status)
			wc.status = IB_WC_SUCCESS;
		else if (status == -EAGAIN)
			wc.status = IB_WC_RNR_RETRY_EXC_ERR;
		else if (status == -ETIMEDOUT)
			wc.status = IB_WC_RETRY_EXC_ERR;
		else if (status == -EACCES || status == -EFAULT)
			wc.status = IB_WC_REM_ACCESS_ERR;
		else
			wc.status = IB_WC_WR_FLUSH_ERR;
		wc.opcode = send->wc_opcode;
		wc.qp = &tqp->base;
		wc.port_num = 1;
		/* Reported in posting order (tbv_qp_sq_release()). */
		tbv_qp_sq_finish(tqp, &send->sqe, &wc,
				 send->signaled || status);
	}

	return true;
}

static bool tbv_send_is_completed(struct tbv_send_ctx *send)
{
	unsigned long flags;
	bool completed;

	spin_lock_irqsave(&send->lock, flags);
	completed = send->completed;
	spin_unlock_irqrestore(&send->lock, flags);

	return completed;
}

static void tbv_read_ctx_get(struct tbv_read_ctx *read)
{
	refcount_inc(&read->refs);
}

static void tbv_release_read_segments(struct tbv_read_segment *segs, int nsegs)
{
	int i;

	for (i = 0; i < nsegs; i++)
		tbv_mr_put(segs[i].mr);
}

static void tbv_read_resp_free_frags(struct tbv_read_ctx *read)
{
	struct tbv_rx_reorder_frag *frag;
	struct tbv_rx_reorder_frag *tmp;

	list_for_each_entry_safe(frag, tmp, &read->resp_frags, node) {
		list_del(&frag->node);
		kfree(frag);
	}
	read->resp_buffered_bytes = 0;
}

static void tbv_read_ctx_put(struct tbv_read_ctx *read)
{
	if (refcount_dec_and_test(&read->refs)) {
		tbv_read_resp_free_frags(read);
		tbv_release_read_segments(read->segs, read->nsegs);
		atomic64_dec(&read->tqp->owner->data_wr_live);
		tbv_qp_put(read->tqp);
		kfree(read);
	}
}

static void tbv_read_resp_ctx_get(struct tbv_read_resp_ctx *ctx)
{
	refcount_inc(&ctx->refs);
}

static void tbv_read_resp_ctx_put(struct tbv_read_resp_ctx *ctx)
{
	if (!ctx)
		return;
	if (refcount_dec_and_test(&ctx->refs)) {
		kvfree(ctx->data);
		tbv_path_put_response(ctx->rx_path);
		tbv_mr_put(ctx->mr);
		tbv_qp_put(ctx->tqp);
		kfree(ctx);
	}
}

static enum ib_wc_status tbv_read_wc_status(int status)
{
	if (!status)
		return IB_WC_SUCCESS;
	if (status == -ETIMEDOUT)
		return IB_WC_RETRY_EXC_ERR;
	if (status == -ECANCELED)
		return IB_WC_WR_FLUSH_ERR;
	if (status == -EACCES || status == -EFAULT || status == -EPERM)
		return IB_WC_REM_ACCESS_ERR;
	return IB_WC_GENERAL_ERR;
}

static void tbv_ibdev_atomic64_max_ms(atomic64_t *counter, u64 value)
{
	s64 old;

	if (value > S64_MAX)
		value = S64_MAX;

	for (;;) {
		old = atomic64_read(counter);
		if (old >= (s64)value)
			return;
		if (atomic64_cmpxchg(counter, old, (s64)value) == old)
			return;
	}
}

static void tbv_note_matched_send_ack(struct tbv_state *state,
				      const struct tbv_native_data_header *hdr,
				      const struct tbv_send_ctx *send)
{
	unsigned long now = jiffies;
	unsigned long total_age_ms = 0;
	unsigned long current_age_ms = 0;
	bool retried;

	if (send->first_queued_jiffies)
		total_age_ms =
			jiffies_to_msecs(now - send->first_queued_jiffies);
	if (send->queued_jiffies)
		current_age_ms =
			jiffies_to_msecs(now - send->queued_jiffies);

	retried = send->retry_reason != TBV_SEND_POST_INITIAL ||
		  send->retries || send->rnr_retries;

	atomic64_inc(&state->data_rx_ack_matched);
	tbv_ibdev_atomic64_max_ms(&state->data_rx_ack_match_max_ms,
				  total_age_ms);
	tbv_ibdev_atomic64_max_ms(&state->data_rx_ack_match_current_max_ms,
				  current_age_ms);
	if (total_age_ms > 10)
		atomic64_inc(&state->data_rx_ack_match_over_10ms);
	if (total_age_ms > 64)
		atomic64_inc(&state->data_rx_ack_match_over_64ms);
	if (retried) {
		atomic64_inc(&state->data_rx_ack_match_retried);
		pr_warn_ratelimited("native ACK matched after retry qpn=0x%x dest_qp=0x%x psn=%u ack_status=%u total_age_ms=%lu current_age_ms=%lu retries=%u rnr_retries=%u reason=%u\n",
				    hdr->dest_qp, hdr->src_qp,
				    hdr->psn & TBV_PSN_MASK, hdr->imm_data,
				    total_age_ms, current_age_ms,
				    send->retries, send->rnr_retries,
				    send->retry_reason);
	}
}

static bool tbv_read_complete(struct tbv_read_ctx *read, int status)
{
	struct tbv_qp *tqp = read->tqp;
	unsigned long flags;
	bool complete = false;

	spin_lock_irqsave(&read->lock, flags);
	if (!read->completed) {
		read->completed = true;
		complete = true;
	}
	spin_unlock_irqrestore(&read->lock, flags);
	if (!complete)
		return false;

	{
		struct ib_wc wc = {};

		wc.wr_id = read->wr_id;
		wc.status = tbv_read_wc_status(status);
		wc.opcode = IB_WC_RDMA_READ;
		wc.qp = &tqp->base;
		wc.byte_len = status ? 0 : read->total_len;
		wc.port_num = 1;
		/*
		 * Reported in posting order (tbv_qp_sq_release()); a failed
		 * READ is reported signaled or not, as a failed SEND is.
		 */
		tbv_qp_sq_finish(tqp, &read->sqe, &wc,
				 read->signaled || status);
	}

	return true;
}

/*
 * Whether the QP sends again what a path reset lost (-ENETRESET) or what
 * its requester timeout found unanswered, over the rails that are ready
 * and within its retry count: the ACK timer retransmits a send, and a READ
 * request is dispatched again. Without an ACK timeout nothing would, and
 * the frame fails as canceled.
 */
static bool tbv_qp_resends_after_reset_locked(struct tbv_qp *tqp)
{
	lockdep_assert_held(&tqp->lock);

	return !tqp->closing && tqp->state != IB_QPS_RESET &&
	       tqp->state != IB_QPS_ERR &&
	       tbv_qp_tx_timeout_jiffies_locked(tqp);
}

/*
 * The status of a request whose frame a path reset or a rail removal lost
 * (-ENETRESET), for a QP that does not send it again
 * (tbv_qp_resends_after_reset_locked). A QP closing, reset or in ERR
 * flushes it, and so does a UC QP. A running RC QP without an ACK
 * timeout (it never set IB_QP_TIMEOUT, and qp_timeout_ms=0) has nothing
 * that would send it again, and has lost a frame RC cannot go on without:
 * the request fails as retries exhausted, as one whose frames never left
 * does, and its error WC moves the QP to ERR (tbv_qp_sq_release). A
 * flush error would tell the ULP the QP was in ERR already, and iSER, for
 * one, starts no recovery for that.
 */
static int tbv_qp_reset_loss_status_locked(struct tbv_qp *tqp)
{
	lockdep_assert_held(&tqp->lock);

	if (tqp->type != IB_QPT_RC || tqp->closing ||
	    tqp->state == IB_QPS_RESET || tqp->state == IB_QPS_ERR)
		return -ECANCELED;
	return -ETIMEDOUT;
}

/*
 * Send @read's request again: it goes back among the pending READs
 * undispatched and timeout_work dispatches it on a ready rail, ahead of
 * the READs posted after it. Its requester timeout runs from now. The
 * responder answers a request it already took by sending the response
 * again, and the requester takes each response byte once, so a copy of
 * the request or of the response that was not lost after all is harmless.
 * Caller checked the retry count and that no request frame is pending.
 */
static void tbv_qp_resend_read_locked(struct tbv_qp *tqp,
				      struct tbv_read_ctx *read)
{
	lockdep_assert_held(&tqp->lock);

	read->retries++;
	if (read->dispatched) {
		read->dispatched = false;
		if (tqp->reads_inflight)
			tqp->reads_inflight--;
	}
	read->pace_deferred = false;
	read->sent_ns = 0;
	tbv_pace_uncharge_locked(&tqp->pace_inflight, &read->pace_charged,
				 read->nfrags);
	read->queued_jiffies = jiffies;
	/* A request still waiting for a TX frame starts its next wait now. */
	read->busy_jiffies = 0;
	tqp->reads_redispatch = true;
}

/*
 * A request frame of @read finished leaving with @status. Called with
 * tqp->lock held; the frame is no longer pending. Returns 0 when nothing
 * fails @read here, or the status @read fails with.
 *
 * A copy whose READ has its response, is gone, or is already going
 * again (the timeout put it back undispatched, or dispatched it again,
 * while this frame was in a TX ring) changes nothing: its result is not
 * the READ's. A path reset that lost the only copy (-ENETRESET)
 * dispatches it again from timeout_work on a ready rail, within the
 * retry count; failing that, the status is the retry count spent or
 * nothing to resend it.
 */
static int tbv_read_tx_done_locked(struct tbv_qp *tqp,
				   struct tbv_read_ctx *read, int status)
{
	lockdep_assert_held(&tqp->lock);

	if (read->tx_pending)
		read->tx_pending--;
	if (read->ready || list_empty(&read->node) || !read->dispatched ||
	    read->tx_pending)
		return 0;
	if (!status) {
		if (!read->queued_jiffies) {
			read->queued_jiffies = jiffies;
			tbv_qp_schedule_timeout_locked(tqp);
		}
		return 0;
	}
	if (status != -ENETRESET)
		return status;
	if (!tbv_qp_resends_after_reset_locked(tqp))
		return tbv_qp_reset_loss_status_locked(tqp);
	if (read->retries >= tbv_qp_send_max_retries(tqp))
		return -ETIMEDOUT;
	tbv_qp_resend_read_locked(tqp, read);
	tbv_qp_schedule_timeout_now_locked(tqp);
	atomic64_inc(&tqp->owner->data_wr_reset_resend);
	return 0;
}

static void tbv_read_tx_done(void *ctx, int status)
{
	struct tbv_read_ctx *read = ctx;
	struct tbv_qp *tqp = read->tqp;
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	status = tbv_read_tx_done_locked(tqp, read, status);
	spin_unlock_irqrestore(&tqp->lock, flags);

	if (status && tbv_qp_unqueue_read(tqp, read)) {
		tbv_read_complete(read, status);
		tbv_read_ctx_put(read);
	}
	tbv_read_ctx_put(read);
}

/* Account for DMA completions and abandoned build frames identically. The
 * last retirement must start the ACK/retry timer even when no DMA callback
 * remains to observe tx_pending reaching zero. Caller holds a send reference. */
static void tbv_send_retire_frames(struct tbv_send_ctx *send, u32 frames,
				   int status)
{
	struct tbv_qp *tqp = send->tqp;
	unsigned long flags;
	bool tx_drained;

	if (!send->retryable)
		return;
	spin_lock_irqsave(&tqp->lock, flags);
	send->tx_progress_jiffies = jiffies;
	tx_drained = atomic_sub_and_test(frames, &send->tx_pending);
	if (tx_drained) {
		send->retrying = false;
		if (!status && send->pending && !send->rnr_waiting) {
			tbv_send_mark_queued(send, jiffies);
			tbv_qp_schedule_timeout_locked(tqp);
		}
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
}

/*
 * A frame a path reset or a rail removal lost (-ENETRESET) retires as
 * sent: the send's ACK timer then retransmits it over the rails that are
 * ready, and the RC retry count bounds that. A send nothing would
 * retransmit fails (tbv_qp_reset_loss_status_locked()); an unreliable one
 * as canceled.
 */
static int tbv_send_tx_status(struct tbv_send_ctx *send, int status)
{
	struct tbv_qp *tqp = send->tqp;
	unsigned long flags;
	bool resend;

	if (status != -ENETRESET)
		return status;
	if (!send->retryable)
		return -ECANCELED;
	spin_lock_irqsave(&tqp->lock, flags);
	resend = tbv_qp_resends_after_reset_locked(tqp);
	if (!resend)
		status = tbv_qp_reset_loss_status_locked(tqp);
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (!resend)
		return status;
	atomic64_inc(&tqp->owner->data_wr_reset_resend);
	return 0;
}

static void tbv_send_tx_done(void *ctx, int status)
{
	struct tbv_send_ctx *send = ctx;
	struct tbv_qp *tqp = send->tqp;

	status = tbv_send_tx_status(send, status);
	tbv_send_retire_frames(send, 1, status);

	/* Completion retires ownership before canceling surplus retry frames.
	 * Their callbacks still retire DMA references, but must not complete
	 * the send a second time.
	 */
	if (!status || tbv_send_is_completed(send)) {
		tbv_send_ctx_put(send);
		return;
	}

	{
		LIST_HEAD(complete);
		struct tbv_send_ctx *pos;

		if (tbv_qp_complete_send_ordered(tqp, send->psn, status, false,
						 &complete, NULL, NULL)) {
			while (!list_empty(&complete)) {
				pos = list_first_entry(&complete,
						       struct tbv_send_ctx,
						       node);
				list_del_init(&pos->node);
				tbv_send_complete(pos, pos->completion_status);
				tbv_send_ctx_put(pos);
			}
		}
	}
	tbv_send_ctx_put(send);
}

static void tbv_send_tx_done_batch(void *ctx, u32 frames, int status)
{
	struct tbv_send_ctx *send = ctx;

	if (!frames)
		return;
	status = tbv_send_tx_status(send, status);
	if (!status || tbv_send_is_completed(send)) {
		tbv_send_retire_frames(send, frames, status);
		while (frames--)
			tbv_send_ctx_put(send);
		return;
	}
	if (frames > 1) {
		tbv_send_retire_frames(send, frames - 1, status);
		while (--frames)
			tbv_send_ctx_put(send);
	}
	tbv_send_tx_done(send, status);
}

static bool tbv_qp_timeout_reap_tx(struct tbv_qp *tqp,
				   struct list_head *retry_sends,
				   struct list_head *completed_sends,
				   struct list_head *timed_out_reads,
				   unsigned long now,
				   unsigned long timeout,
				   bool *tx_failed)
{
	struct tbv_send_ctx *send, *send_tmp;
	struct tbv_read_ctx *read, *read_tmp;
	unsigned long stuck_timeout;
	u32 attempts;
	bool busy;
	unsigned long flags;
	bool need_resched = false;

	spin_lock_irqsave(&tqp->lock, flags);
	stuck_timeout = max(tbv_qp_rx_timeout_jiffies_locked(tqp, timeout),
			    msecs_to_jiffies(TBV_SEND_TX_STUCK_MIN_MS));
	list_for_each_entry_safe(send, send_tmp, &tqp->pending_sends, node) {
		u8 max_retries = send->max_retries;
		unsigned long send_timeout =
			(send->retryable && max_retries) ?
				tbv_send_retry_jiffies(timeout, max_retries) :
				timeout;
		unsigned long rnr_timeout =
			tbv_rnr_timer_jiffies(tqp->attr.min_rnr_timer);

		if (send->ready) {
			need_resched = true;
			continue;
		}
		if (send->pace_deferred)
			continue;
		if (send->rnr_waiting) {
			bool credit_wait =
				tbv_send_rnr_waits_for_recv_credit(send);
			bool credit_ready = send->recv_credit_required &&
					    tqp->remote_recv_credits;
			bool timer_expired =
				tbv_qp_entry_expired(send->queued_jiffies, now,
						     rnr_timeout);

			if (credit_wait && !credit_ready)
				continue;
			if (!credit_ready && !timer_expired) {
				need_resched = true;
				continue;
			}
			/*
			 * An RNR can arrive while the attempt it answers is
			 * still being sent; retry once its frames drained.
			 */
			if (send->retryable &&
			    (send->retrying || atomic_read(&send->tx_pending)) &&
			    tbv_send_rnr_retry_allowed(send) &&
			    !tqp->closing && tqp->state != IB_QPS_RESET &&
			    tqp->state != IB_QPS_ERR) {
				need_resched = true;
				continue;
			}
			if (send->retryable && !send->retrying &&
			    !atomic_read(&send->tx_pending) &&
			    tbv_send_rnr_retry_allowed(send) &&
			    !tqp->closing && tqp->state != IB_QPS_RESET &&
			    tqp->state != IB_QPS_ERR) {
				if (credit_ready)
					tqp->remote_recv_credits--;
				send->retrying = true;
				send->rnr_waiting = false;
				send->retry_reason = TBV_SEND_POST_RETRY_RNR;
				tbv_send_ctx_get(send);
				list_add_tail(&send->retry_node, retry_sends);
				continue;
			}
			if (!send->ready) {
				send->ready = true;
				send->completion_status = -EAGAIN;
				send->retrying = false;
				send->rnr_waiting = false;
				send->pace_deferred = false;
				tbv_pace_uncharge_locked(&tqp->pace_inflight,
							 &send->pace_charged,
							 send->nfrags);
			}
			if (tx_failed)
				*tx_failed = true;
			tbv_qp_drain_ready_sends_locked(tqp, completed_sends);
			continue;
		}

		/*
		 * The ACK timer starts once the send's frames have left. A
		 * frame that never leaves (on a path whose remote end takes
		 * nothing) would keep it from starting for good: once its
		 * frames have made no progress for the QP's whole retry
		 * budget, and for longer than the path's TX liveness check
		 * needs to reset such a path and send them again elsewhere,
		 * the send fails as retries exhausted.
		 */
		if (send->retryable && atomic_read(&send->tx_pending)) {
			if (!tbv_qp_entry_expired(send->tx_progress_jiffies,
						  now, stuck_timeout)) {
				need_resched = true;
				continue;
			}
			atomic64_inc(&tqp->owner->data_wr_tx_stuck);
			pr_warn_ratelimited("qp %u: send psn %u: %u frames did not leave for %u ms; failing it\n",
					    tqp->base.qp_num, send->psn,
					    atomic_read(&send->tx_pending),
					    jiffies_to_msecs(now -
							     send->tx_progress_jiffies));
			if (!send->ready) {
				send->ready = true;
				send->completion_status = -ETIMEDOUT;
				send->retrying = false;
				send->rnr_waiting = false;
				send->pace_deferred = false;
				tbv_pace_uncharge_locked(&tqp->pace_inflight,
							 &send->pace_charged,
							 send->nfrags);
			}
			if (tx_failed)
				*tx_failed = true;
			tbv_qp_drain_ready_sends_locked(tqp, completed_sends);
			continue;
		}
		if (!tbv_qp_entry_expired(send->queued_jiffies, now,
					  send_timeout))
			continue;
		if (send->retryable && max_retries && send->retrying) {
			if (!tbv_qp_entry_expired(send->queued_jiffies, now,
						  timeout)) {
				need_resched = true;
				continue;
			}
		}
		if (send->retryable && !send->retrying &&
		    !atomic_read(&send->tx_pending) &&
		    send->retries < max_retries &&
		    !tqp->closing && tqp->state != IB_QPS_RESET &&
		    tqp->state != IB_QPS_ERR) {
			if (tqp->route_dst &&
			    tbv_pace_backoff_locked(&tqp->pace_window,
						    &tqp->pace_last_reduce_ns,
						    tqp->pace_rtt_us)) {
				tqp->pace_acked_frames = 0;
				atomic64_inc(
					&tqp->owner->data_wr_pace_backoff_timeout);
			}
			send->retrying = true;
			send->retry_reason = TBV_SEND_POST_RETRY_TIMEOUT;
			tbv_send_ctx_get(send);
			list_add_tail(&send->retry_node, retry_sends);
			continue;
		}
		if (send->retryable && send->retries >= max_retries)
			atomic64_inc(&tqp->owner->data_wr_retry_exhausted);
		if (!send->ready) {
			send->ready = true;
			send->completion_status = -ETIMEDOUT;
			send->retrying = false;
			send->rnr_waiting = false;
			send->pace_deferred = false;
			tbv_pace_uncharge_locked(&tqp->pace_inflight,
						 &send->pace_charged,
						 send->nfrags);
		}
		if (tx_failed)
			*tx_failed = true;
		tbv_qp_drain_ready_sends_locked(tqp, completed_sends);
	}
	list_for_each_entry_safe(read, read_tmp, &tqp->pending_reads, node) {
		if (read->ready) {
			need_resched = true;
			continue;
		}
		if (read->pace_deferred)
			continue;
		if (!tbv_qp_entry_expired(read->queued_jiffies, now, timeout))
			continue;
		/*
		 * The request never left: it waits for a TX frame. That is
		 * no loss, so it counts as no retransmit; the wait starts
		 * again. Such expiries and the retries share the retry
		 * count, so a READ lives at most (retry count + 1) timeouts,
		 * the time the responder holds its response for.
		 */
		attempts = read->retries + read->busy_expiries;
		busy = !read->dispatched && read->busy_jiffies;
		if (busy && attempts < tbv_qp_send_max_retries(tqp)) {
			read->busy_expiries++;
			read->busy_jiffies = now ?: 1;
			read->queued_jiffies = read->busy_jiffies;
			atomic64_inc(&tqp->owner->data_read_req_busy_expired);
			need_resched = true;
			continue;
		}
		/*
		 * No response, or one that stopped, within the timeout: the
		 * request or the response was lost (a CRC drop, a link
		 * that stopped). Send the request again, as RC does, up to
		 * the retry count. A request frame still on its way out
		 * spends the attempt without a second copy.
		 */
		if (!busy && attempts < tbv_qp_send_max_retries(tqp) &&
		    tbv_qp_resends_after_reset_locked(tqp)) {
			if (tqp->route_dst &&
			    tbv_pace_backoff_locked(&tqp->pace_window,
						    &tqp->pace_last_reduce_ns,
						    tqp->pace_rtt_us)) {
				tqp->pace_acked_frames = 0;
				atomic64_inc(
					&tqp->owner->data_wr_pace_backoff_timeout);
			}
			if (read->dispatched && read->tx_pending) {
				read->retries++;
				read->queued_jiffies = now;
			} else {
				tbv_qp_resend_read_locked(tqp, read);
				atomic64_inc(&tqp->owner->data_read_req_retransmit);
			}
			need_resched = true;
			continue;
		}
		if (attempts)
			atomic64_inc(&tqp->owner->data_wr_retry_exhausted);
		if (read->dispatched) {
			read->dispatched = false;
			if (tqp->reads_inflight)
				tqp->reads_inflight--;
		}
		read->pace_deferred = false;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &read->pace_charged,
					 read->nfrags);
		list_move_tail(&read->node, timed_out_reads);
	}
	need_resched |= !tqp->closing &&
			(!list_empty(retry_sends) ||
			 !list_empty(&tqp->pending_sends) ||
			 !list_empty(&tqp->pending_reads));
	spin_unlock_irqrestore(&tqp->lock, flags);

	return need_resched;
}

static bool tbv_qp_timeout_reap_rx(struct tbv_qp *tqp, unsigned long now,
				   unsigned long timeout)
{
	struct tbv_state *state = tqp->owner;
	u32 gen = tbv_qp_reset_gen(tqp);
	bool need_resched;
	bool timed_out = false;

	mutex_lock(&tqp->rx_lock);
	if (tqp->rx_msg.active &&
	    tbv_qp_entry_expired(tqp->rx_msg.started_jiffies, now, timeout)) {
		atomic64_inc(&state->data_rx_active_timeout);
		pr_warn_ratelimited("native SEND active timeout qpn=0x%x src_qp=0x%x psn=%u received=%u total=%u last_offset=%u last_len=%u first_rail=0x%x first_route=0x%llx first_path=%u last_rail=0x%x last_route=0x%llx last_path=%u\n",
				    tqp->base.qp_num, tqp->rx_msg.src_qp,
				    tqp->rx_msg.psn, tqp->rx_msg.received,
				    tqp->rx_msg.total_len,
				    tqp->rx_msg.last_offset,
				    tqp->rx_msg.last_len,
				    tqp->rx_msg.first_rail_id,
				    tqp->rx_msg.first_route,
				    tqp->rx_msg.first_path_id,
				    tqp->rx_msg.last_rail_id,
				    tqp->rx_msg.last_route,
				    tqp->rx_msg.last_path_id);
		tbv_rx_fail_active_send(state, tqp, NULL, IB_WC_GENERAL_ERR);
		timed_out = true;
	}
	if (tqp->rx_write.active &&
	    tbv_qp_entry_expired(tqp->rx_write.started_jiffies, now, timeout)) {
		atomic64_inc(&state->data_rx_active_timeout);
		pr_warn_ratelimited("native RDMA_WRITE active timeout qpn=0x%x src_qp=0x%x psn=%u base=0x%llx received=%u with_imm=%u\n",
				    tqp->base.qp_num, tqp->rx_write.src_qp,
				    tqp->rx_write.psn,
				    tqp->rx_write.remote_addr,
				    tqp->rx_write.received,
				    tqp->rx_write.with_imm);
		tbv_rx_fail_active_write_locked(state, tqp, NULL,
						    IB_WC_GENERAL_ERR);
		timed_out = true;
	}

	for (;;) {
		struct tbv_rx_reorder_msg *msg;
		u32 src_qp;
		u32 psn;
		u32 total_len;
		enum tbv_rx_reorder_kind kind;
		bool expected;
		bool found = false;

		list_for_each_entry(msg, &tqp->rx_reorder, node) {
			if (!tbv_qp_entry_expired(msg->first_jiffies, now,
						  timeout))
				continue;
			found = true;
			break;
		}
		if (!found)
			break;

		src_qp = msg->src_qp;
		psn = msg->psn;
		total_len = msg->total_len;
		kind = msg->kind;
		expected = psn == tqp->rx_expected_psn;
		pr_warn_ratelimited("native RX reorder timeout qpn=0x%x expected_psn=%u psn=%u kind=%u complete=%u frags=%u/%u total=%u age_ms=%u\n",
				    tqp->base.qp_num, tqp->rx_expected_psn, psn,
				    kind, msg->complete, msg->frags_received,
				    msg->frag_count, total_len,
				    jiffies_to_msecs(now - msg->first_jiffies));
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		atomic64_inc(&state->data_rx_reorder_timeout);
		if (expected)
			tqp->rx_expected_psn = tbv_psn_next(psn);
		if (kind == TBV_RX_REORDER_READ_REQ)
			tbv_send_read_status_on_path(tqp, NULL, src_qp,
						     tqp->base.qp_num, psn,
						     total_len, -ETIMEDOUT);
		else
			tbv_send_ack(tqp, src_qp, tqp->base.qp_num, psn,
				     TBV_NATIVE_SEND_ACK_ERROR);
		timed_out = true;
		if (expected)
			tbv_rx_drain_reorder_locked(state, tqp, NULL);
	}

	need_resched = tqp->rx_msg.active || tqp->rx_write.active ||
		       !list_empty(&tqp->rx_reorder);
	mutex_unlock(&tqp->rx_lock);

	if (timed_out)
		tbv_qp_mark_error_gen(tqp, gen);

	return need_resched;
}

/*
 * Held READ responses: send again those whose resend interval @timeout
 * expired, up to TBV_READ_RESP_MAX_RETRIES unprompted resends, and any the
 * requester asked for again. A response stays held for @hold, the
 * requester's whole retry budget, so a request sent again late in it is
 * still answered; past that the requester has given up, and the response
 * goes to @expire alone, with the QP left as it is. A closing or failed
 * QP's responses go to @drop.
 */
static bool tbv_qp_timeout_reap_read_resps(struct tbv_qp *tqp,
					   struct list_head *retry,
					   struct list_head *drop,
					   struct list_head *expire,
					   unsigned long now,
					   unsigned long timeout,
					   unsigned long hold)
{
	struct tbv_read_resp_ctx *ctx;
	struct tbv_read_resp_ctx *tmp;
	unsigned long flags;
	bool need_resched = false;

	spin_lock_irqsave(&tqp->lock, flags);
	list_for_each_entry_safe(ctx, tmp, &tqp->pending_read_resps, node) {
		if (ctx->pace_deferred) {
			if (tqp->closing || tqp->state == IB_QPS_RESET ||
			    tqp->state == IB_QPS_ERR) {
				list_del_init(&ctx->node);
				ctx->closing = true;
				ctx->pace_deferred = false;
				tbv_pace_uncharge_locked(
					&tqp->read_resp_inflight,
					&ctx->pace_charged, ctx->nfrags);
				list_add_tail(&ctx->retry_node, drop);
				continue;
			}
			if (!ctx->rerequested &&
			    tbv_qp_entry_expired(ctx->held_jiffies, now,
						 hold)) {
				list_del_init(&ctx->node);
				ctx->closing = true;
				ctx->pace_deferred = false;
				tbv_pace_uncharge_locked(
					&tqp->read_resp_inflight,
					&ctx->pace_charged, ctx->nfrags);
				list_add_tail(&ctx->retry_node, expire);
				continue;
			}
			need_resched = true;
			continue;
		}
		if (!tbv_qp_entry_expired(ctx->queued_jiffies, now, timeout)) {
			need_resched = true;
			continue;
		}
		if (ctx->retrying) {
			need_resched = true;
			continue;
		}
		if (tqp->closing || tqp->state == IB_QPS_RESET ||
		    tqp->state == IB_QPS_ERR) {
			list_del_init(&ctx->node);
			ctx->closing = true;
			ctx->pace_deferred = false;
			tbv_pace_uncharge_locked(&tqp->read_resp_inflight,
						 &ctx->pace_charged,
						 ctx->nfrags);
			list_add_tail(&ctx->retry_node, drop);
			continue;
		}
		if (!ctx->rerequested &&
		    tbv_qp_entry_expired(ctx->held_jiffies, now, hold)) {
			list_del_init(&ctx->node);
			ctx->closing = true;
			ctx->pace_deferred = false;
			tbv_pace_uncharge_locked(&tqp->read_resp_inflight,
						 &ctx->pace_charged,
						 ctx->nfrags);
			list_add_tail(&ctx->retry_node, expire);
			continue;
		}
		if (ctx->retries >= TBV_READ_RESP_MAX_RETRIES &&
		    !ctx->rerequested) {
			need_resched = true;
			continue;
		}

		if (tqp->route_dst && ctx->response_sent &&
		    tbv_pace_backoff_locked(&tqp->read_resp_window,
					    &tqp->read_resp_last_reduce_ns,
					    tqp->pace_rtt_us)) {
			tqp->read_resp_acked_frames = 0;
			atomic64_inc(
				&tqp->owner->data_wr_pace_backoff_timeout);
		}
		ctx->retrying = true;
		ctx->sent_ns = 0;
		ctx->queued_jiffies = now;
		tbv_read_resp_ctx_get(ctx);
		list_add_tail(&ctx->retry_node, retry);
		need_resched = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);

	return need_resched;
}

/* Dispatches the READ requests that went back undispatched. */
static bool tbv_qp_timeout_redispatch_reads(struct tbv_qp *tqp)
{
	unsigned long flags;
	bool redispatch;

	spin_lock_irqsave(&tqp->lock, flags);
	redispatch = tqp->reads_redispatch;
	tqp->reads_redispatch = false;
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (redispatch)
		tbv_qp_dispatch_pending_reads(tqp, NULL);
	tbv_qp_release_held_sends(tqp);
	return redispatch;
}

static void tbv_qp_timeout_work(struct work_struct *work)
{
	struct tbv_qp *tqp =
		container_of(to_delayed_work(work), struct tbv_qp,
			     timeout_work);
	LIST_HEAD(retry_sends);
	LIST_HEAD(completed_sends);
	LIST_HEAD(timed_out_reads);
	LIST_HEAD(retry_read_resps);
	LIST_HEAD(drop_read_resps);
	LIST_HEAD(expired_read_resps);
	unsigned long timeout;
	unsigned long rx_timeout;
	unsigned long read_resp_timeout;
	unsigned long now = jiffies;
	unsigned long flags;
	bool need_resched = false;
	bool read_resp_dropped = false;
	bool tx_timed_out = false;
	u32 gen;

	/*
	 * Errors this run finds, timed out READs included, are about the
	 * requests of reset generation @gen: after a reset they do nothing.
	 */
	spin_lock_irqsave(&tqp->lock, flags);
	gen = tqp->reset_gen;
	tqp->timeout_work_armed = false;
	timeout = tbv_qp_tx_timeout_jiffies_locked(tqp);
	rx_timeout = tbv_qp_rx_timeout_jiffies_locked(tqp, timeout);
	spin_unlock_irqrestore(&tqp->lock, flags);
	read_resp_timeout = tbv_read_resp_retry_jiffies(timeout);

	if (!timeout) {
		/* No timers to run, but READ requests may wait for a frame. */
		tbv_qp_timeout_redispatch_reads(tqp);
		return;
	}

	need_resched |= tbv_qp_timeout_reap_tx(tqp, &retry_sends,
					       &completed_sends,
					       &timed_out_reads, now,
					       timeout, &tx_timed_out);
	tx_timed_out |= !list_empty(&timed_out_reads);
	if (tx_timed_out) {
		need_resched = false;
	} else {
		need_resched |=
			tbv_qp_timeout_reap_read_resps(tqp, &retry_read_resps,
						       &drop_read_resps,
						       &expired_read_resps,
						       now, read_resp_timeout,
						       rx_timeout);
	}

	while (!list_empty(&retry_sends)) {
		struct tbv_send_ctx *send =
			list_first_entry(&retry_sends, struct tbv_send_ctx,
					 retry_node);
		enum tbv_send_post_reason reason = send->retry_reason;
		bool pending = false;
		bool fatal = false;
		int ret;

			list_del_init(&send->retry_node);
			if (tbv_send_is_completed(send) ||
			    !tbv_qp_send_retry_pending(tqp, send)) {
				tbv_send_ctx_put(send);
				continue;
			}

		ret = tbv_native_send_ctx_post_frames(send, reason);
		if (ret)
			atomic64_inc(&tqp->owner->data_wr_retry_enqueue_error);

		spin_lock_irqsave(&tqp->lock, flags);
		pending = send->pending && !send->ready && !send->completed &&
			  !send->rnr_waiting && !tqp->closing &&
			  tqp->state != IB_QPS_RESET &&
			  tqp->state != IB_QPS_ERR;
		if (pending && !ret) {
			if (reason == TBV_SEND_POST_RETRY_RNR) {
				if (send->rnr_retries < U8_MAX)
					send->rnr_retries++;
			} else if (send->retries < U8_MAX) {
				send->retries++;
			}
			if (tqp->route_dst)
				tbv_pace_charge_locked(&tqp->pace_inflight,
						       &send->pace_charged,
						       send->nfrags,
						       &send->sent_ns);
			tbv_send_mark_queued(send, jiffies);
			tbv_qp_schedule_timeout_locked(tqp);
			need_resched = true;
		} else if (pending && ret == -ENOMEM) {
			tbv_send_mark_queued(send, jiffies);
			send->retrying = false;
			tbv_qp_schedule_timeout_locked(tqp);
			need_resched = true;
		} else if (pending && ret == -ENOTCONN) {
			if (send->retries < U8_MAX)
				send->retries++;
			tbv_send_mark_queued(send, jiffies);
			send->retrying = false;
			tbv_qp_schedule_timeout_locked(tqp);
			need_resched = true;
		} else if (pending && ret) {
			if (!send->ready) {
				send->ready = true;
				send->completion_status = -ETIMEDOUT;
				send->retrying = false;
				send->rnr_waiting = false;
				send->pace_deferred = false;
				tbv_pace_uncharge_locked(&tqp->pace_inflight,
							 &send->pace_charged,
							 send->nfrags);
			}
			tbv_qp_drain_ready_sends_locked(tqp,
							&completed_sends);
			fatal = true;
		} else {
			send->retrying = false;
		}
		spin_unlock_irqrestore(&tqp->lock, flags);

		if (fatal)
			tx_timed_out = true;
		tbv_send_ctx_put(send);
	}
	if (tx_timed_out) {
		need_resched = false;
	}

	while (!list_empty(&completed_sends)) {
		struct tbv_send_ctx *send =
			list_first_entry(&completed_sends,
					 struct tbv_send_ctx, node);
		int status = send->completion_status;

		list_del_init(&send->node);
		tbv_cancel_send_ctx_packets(send);
		if (status == -ETIMEDOUT)
			atomic64_inc(&tqp->owner->data_wr_timeout);
		else if (status == -EAGAIN)
			atomic64_inc(&tqp->owner->data_wr_rnr_retry_exhausted);
		tbv_send_complete(send, status);
		tbv_send_ctx_put(send);
	}

	if (tx_timed_out)
		tbv_qp_mark_error_gen(tqp, gen);

	while (!list_empty(&timed_out_reads)) {
		struct tbv_read_ctx *read =
			list_first_entry(&timed_out_reads,
					 struct tbv_read_ctx, node);

		list_del_init(&read->node);
		tbv_cancel_read_ctx_packets(read);
		atomic64_inc(&tqp->owner->data_wr_timeout);
		tbv_read_complete(read, -ETIMEDOUT);
		tbv_read_ctx_put(read);
	}

	while (!list_empty(&retry_read_resps)) {
		struct tbv_read_resp_ctx *ctx =
			list_first_entry(&retry_read_resps,
					 struct tbv_read_resp_ctx,
					 retry_node);
		struct tbv_state *state = tqp->owner;
		bool closing;
		bool attempted = false;
		bool was_sent = false;
		bool rerequested;
		int ret = 0;

		list_del_init(&ctx->retry_node);
		spin_lock_irqsave(&tqp->lock, flags);
		closing = ctx->closing;
		was_sent = ctx->response_sent;
		rerequested = ctx->rerequested;
		ctx->rerequested = false;
		spin_unlock_irqrestore(&tqp->lock, flags);
		if (!closing) {
			attempted = true;
			ret = tbv_send_read_response_ctx(ctx);
		}

		if (attempted) {
			if (!ret && was_sent)
				atomic64_inc(&state->data_read_resp_retransmit);
			else if (ret == -ENOMEM)
				atomic64_inc(&state->data_rx_read_req_resp_busy);
			else if (ret)
				atomic64_inc(&state->data_wr_path_send_error);
		}

		spin_lock_irqsave(&tqp->lock, flags);
		if (!ctx->closing) {
			if (!ret) {
				if (was_sent && !rerequested &&
				    ctx->retries < U8_MAX)
					ctx->retries++;
				ctx->response_sent = true;
				ctx->queued_jiffies = jiffies;
			} else if (ret != -ENOMEM) {
				if (ctx->retries < U8_MAX)
					ctx->retries++;
				ctx->queued_jiffies = jiffies;
			} else {
				ctx->queued_jiffies = jiffies;
			}
		}
		ctx->retrying = false;
		closing = ctx->closing;
		spin_unlock_irqrestore(&tqp->lock, flags);
		if (!closing)
			need_resched = true;
		tbv_read_resp_ctx_put(ctx);
	}

	while (!list_empty(&drop_read_resps)) {
		struct tbv_read_resp_ctx *ctx =
			list_first_entry(&drop_read_resps,
					 struct tbv_read_resp_ctx,
					 retry_node);

		list_del_init(&ctx->retry_node);
		read_resp_dropped = true;
		atomic64_inc(&tqp->owner->data_read_resp_drop);
		tbv_read_resp_ctx_put(ctx);
	}
	if (read_resp_dropped)
		tbv_qp_mark_error_gen(tqp, gen);
	while (!list_empty(&expired_read_resps)) {
		struct tbv_read_resp_ctx *ctx =
			list_first_entry(&expired_read_resps,
					 struct tbv_read_resp_ctx,
					 retry_node);

		list_del_init(&ctx->retry_node);
		atomic64_inc(&tqp->owner->data_read_resp_drop);
		tbv_read_resp_ctx_put(ctx);
	}

	need_resched |= tbv_qp_timeout_reap_rx(tqp, now, rx_timeout);
	need_resched |= tbv_qp_timeout_redispatch_reads(tqp);
	if (READ_ONCE(tqp->route_dst))
		tbv_qp_dispatch_deferred_read_resps(tqp);
	if (need_resched)
		tbv_qp_schedule_timeout(tqp);
}

static void tbv_release_send_segments(struct tbv_send_segment *segs, int nsegs)
{
	int i;

	for (i = 0; i < nsegs; i++)
		tbv_mr_put(segs[i].mr);
}

static void tbv_get_send_segments(struct tbv_send_segment *dst,
				  const struct tbv_send_segment *src,
				  int nsegs)
{
	int i;

	for (i = 0; i < nsegs; i++) {
		dst[i] = src[i];
		if (dst[i].mr)
			tbv_mr_ref_op(dst[i].mr);
	}
}

static int tbv_prepare_one_segment(struct tbv_qp *tqp, const struct ib_sge *sge,
				   u32 *total, bool require_local_write,
				   struct tbv_mr **mr_out, u64 *addr_out,
				   u32 *len_out)
{
	struct tbv_mr *mr;
	u64 mr_end;
	u64 end;

	if (check_add_overflow(*total, sge->length, total) ||
	    *total > tbv_qp_max_msg_size(tqp))
		return -EMSGSIZE;
	if (check_add_overflow(sge->addr, (u64)sge->length, &end))
		return -EINVAL;

	if (tbv_qp_accepts_kernel_dma_lkey(tqp, sge->lkey)) {
		if (!ib_virt_dma_to_ptr(sge->addr))
			return -EFAULT;
		*mr_out = NULL;
		*addr_out = sge->addr;
		*len_out = sge->length;
		return 0;
	}

	mr = tbv_mr_get(tqp->owner, sge->lkey);
	if (!mr)
		return -EINVAL;
	if (mr->base.pd != tqp->base.pd) {
		tbv_mr_put(mr);
		return -EACCES;
	}
	if (mr->dma_mr) {
		tbv_mr_put(mr);
		return -EOPNOTSUPP;
	}
	if (check_add_overflow(mr->start, mr->length, &mr_end) ||
	    sge->addr < mr->start || end > mr_end) {
		tbv_mr_put(mr);
		return -EFAULT;
	}
	if (require_local_write && !(mr->access & IB_ACCESS_LOCAL_WRITE)) {
		tbv_mr_put(mr);
		return -EACCES;
	}

	*mr_out = mr;
	*addr_out = sge->addr;
	*len_out = sge->length;
	return 0;
}

static int tbv_prepare_send_segments(struct tbv_qp *tqp,
				     const struct ib_send_wr *wr,
				     struct tbv_send_segment *segs,
				     int *nsegs_out, u32 *length_out)
{
	u32 total = 0;
	int nsegs = 0;
	int ret = 0;
	int i;

	if (wr->send_flags & IB_SEND_INLINE)
		return -EOPNOTSUPP;
	if (wr->num_sge > TBV_IBDEV_MAX_SGE)
		return -EINVAL;
	if (wr->num_sge && !wr->sg_list)
		return -EINVAL;

	for (i = 0; i < wr->num_sge; i++) {
		const struct ib_sge *sge = &wr->sg_list[i];

		if (!sge->length)
			continue;
		ret = tbv_prepare_one_segment(tqp, sge, &total, false,
					      &segs[nsegs].mr,
					      &segs[nsegs].addr,
					      &segs[nsegs].length);
		if (ret)
			goto err_release;
		nsegs++;
	}

	*nsegs_out = nsegs;
	*length_out = total;
	return 0;

err_release:
	tbv_release_send_segments(segs, nsegs);
	return ret;
}

static int tbv_prepare_read_segments(struct tbv_qp *tqp,
				     const struct ib_send_wr *wr,
				     struct tbv_read_segment *segs,
				     int *nsegs_out, u32 *length_out)
{
	u32 total = 0;
	int nsegs = 0;
	int ret = 0;
	int i;

	if (wr->send_flags & IB_SEND_INLINE)
		return -EOPNOTSUPP;
	if (wr->num_sge > TBV_IBDEV_MAX_SGE)
		return -EINVAL;
	if (wr->num_sge && !wr->sg_list)
		return -EINVAL;

	for (i = 0; i < wr->num_sge; i++) {
		const struct ib_sge *sge = &wr->sg_list[i];

		if (!sge->length)
			continue;
		ret = tbv_prepare_one_segment(tqp, sge, &total, true,
					      &segs[nsegs].mr,
					      &segs[nsegs].addr,
					      &segs[nsegs].length);
		if (ret)
			goto err_release;
		nsegs++;
	}

	*nsegs_out = nsegs;
	*length_out = total;
	return 0;

err_release:
	tbv_release_read_segments(segs, nsegs);
	return ret;
}

static int tbv_copy_send_range(const struct tbv_send_segment *segs, int nsegs,
			       u32 offset, void *dst, u32 length)
{
	u32 skipped = 0;
	u32 copied = 0;
	int i;

	if (!length)
		return 0;

	for (i = 0; i < nsegs; i++) {
		const struct tbv_send_segment *seg = &segs[i];
		u32 seg_off = 0;
		u32 chunk;
		int ret;

		if (offset >= skipped + seg->length) {
			skipped += seg->length;
			continue;
		}
		if (offset > skipped)
			seg_off = offset - skipped;

		chunk = min_t(u32, seg->length - seg_off, length - copied);
		if (!seg->mr) {
			const void *src = ib_virt_dma_to_ptr(seg->addr + seg_off);

			if (!src)
				return -EFAULT;
			memcpy((u8 *)dst + copied, src, chunk);
			ret = 0;
		} else {
			ret = tbv_mr_copy_pages(seg->mr,
						tbv_mr_page_offset(seg->mr,
								   seg->addr +
								   seg_off),
						(u8 *)dst + copied, chunk,
						false);
			if (ret == -ENOENT) {
				if (!seg->mr->umem)
					return -EFAULT;
				ret = ib_umem_copy_from((u8 *)dst + copied,
							seg->mr->umem,
							seg->addr + seg_off -
								seg->mr->start,
							chunk);
			}
		}
		if (ret)
			return ret;
		copied += chunk;
		if (copied == length)
			return 0;
		skipped += seg->length;
	}

	return -EFAULT;
}

static void tbv_send_page_stream_put(struct tbv_send_page_stream *stream)
{
	if (refcount_dec_and_test(&stream->refs)) {
		tbv_release_send_segments(stream->segs, stream->nsegs);
		kfree(stream);
	}
}

static void tbv_send_page_stream_done(void *ctx, int status)
{
	struct tbv_send_page_stream *stream = ctx;

	tbv_send_tx_done(stream->send, status);
	tbv_send_page_stream_put(stream);
}

static int tbv_send_page_stream_next(void *ctx, struct page **page,
				     u32 *page_off, u32 *length,
				     tbv_path_tx_done_fn *done,
				     void **done_ctx)
{
	struct tbv_send_page_stream *stream = ctx;
	u32 skipped = 0;
	int i;

	for (i = 0; i < stream->nsegs; i++) {
		struct tbv_send_segment *seg = &stream->segs[i];
		u32 seg_off = 0;
		u32 remaining;
		int ret;

		if (stream->offset >= skipped + seg->length) {
			skipped += seg->length;
			continue;
		}
		if (stream->offset > skipped)
			seg_off = stream->offset - skipped;

		remaining = min_t(u32, seg->length - seg_off,
				  stream->total_len - stream->offset);
		remaining = min_t(u32, remaining, stream->max_chunk);
		ret = tbv_umem_page_from_addr(seg->mr, seg->addr + seg_off,
					      remaining, page, page_off,
					      length);
		if (ret)
			return ret;

		stream->offset += *length;
		refcount_inc(&stream->refs);
		atomic_inc(&stream->send->tx_pending);
		tbv_send_ctx_get(stream->send);
		*done = tbv_send_page_stream_done;
		*done_ctx = stream;
		return 0;
	}

	return -EFAULT;
}

static bool tbv_should_zcopy_payload(u32 len)
{
	return len && zcopy_min_bytes && len >= zcopy_min_bytes;
}

static bool tbv_send_ctx_allows_raw_zcopy(const struct tbv_send_ctx *ctx)
{
	/*
	 * Raw page streams remove the per-frame native header. That is not safe
	 * for retryable RC operations: a retransmit can reach a receiver path
	 * that is still consuming raw bytes from the earlier attempt, and
	 * arbitrary user payload cannot be distinguished from a new frame header.
	 */
	return ctx && !ctx->retryable && !READ_ONCE(ctx->tqp->route_dst);
}

static bool tbv_page_zcopy_safe(struct page *page)
{
	/*
	 * Thunderbolt NHI DMA can stream ordinary system RAM. GPU/HMM/device
	 * pages need the copied path unless/until this driver grows a real
	 * peer-direct contract with the GPU driver.
	 */
	return !is_zone_device_page(page);
}

static bool tbv_send_segments_zcopy_safe(struct tbv_send_segment *segs,
					 int nsegs, u32 total_len)
{
	u32 offset = 0;

	while (offset < total_len) {
		u32 skipped = 0;
		bool found = false;
		int i;

		for (i = 0; i < nsegs; i++) {
			struct tbv_send_segment *seg = &segs[i];
			struct page *page;
			u32 page_off;
			u32 len;
			u32 seg_off = 0;
			u32 remaining;
			int ret;

			if (offset >= skipped + seg->length) {
				skipped += seg->length;
				continue;
			}
			if (offset > skipped)
				seg_off = offset - skipped;

			remaining = min_t(u32, seg->length - seg_off,
					  total_len - offset);
			if (!seg->mr)
				return false;
			ret = tbv_umem_page_from_addr(seg->mr,
						      seg->addr + seg_off,
						      remaining, &page,
						      &page_off, &len);
			if (ret || !len)
				return false;
			if (!tbv_page_zcopy_safe(page))
				return false;

			offset += len;
			found = true;
			break;
		}

		if (!found)
			return false;
	}

	return true;
}

static bool tbv_send_ctx_is_send(const struct tbv_send_ctx *ctx)
{
	return ctx->opcode == TBV_NATIVE_DATA_OP_SEND ||
	       ctx->opcode == TBV_NATIVE_DATA_OP_SEND_IMM;
}

static bool tbv_send_ctx_is_write(const struct tbv_send_ctx *ctx)
{
	return ctx->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE ||
	       ctx->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
}

static bool tbv_send_ctx_has_imm(const struct tbv_send_ctx *ctx)
{
	return ctx->opcode == TBV_NATIVE_DATA_OP_SEND_IMM ||
	       ctx->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
}

/* Routed QPs tag every frame they send with the route (route.h). */
static void tbv_qp_route_header(const struct tbv_qp *tqp,
				struct tbv_native_data_header *hdr)
{
	u16 dst = tqp ? READ_ONCE(tqp->route_dst) : 0;

	if (!dst)
		return;
	hdr->routed = 1;
	hdr->hop_limit = TBV_NATIVE_DATA_ROUTE_HOP_LIMIT;
	hdr->route_dst = dst;
	hdr->route_src = tbv_route_local_node(tqp->owner);
}

static void tbv_send_ctx_build_native_header(struct tbv_send_ctx *ctx,
					     u32 offset, u32 payload_len,
					     bool last, bool block,
					     struct tbv_native_data_header *hdr)
{
	struct tbv_qp *tqp = ctx->tqp;

	memset(hdr, 0, sizeof(*hdr));
	hdr->opcode = ctx->opcode;
	hdr->flags = last ? TBV_NATIVE_DATA_F_LAST : 0;
	if (last && ctx->solicited)
		hdr->flags |= TBV_NATIVE_DATA_F_SOLICITED;
	if (block)
		hdr->flags |= TBV_NATIVE_DATA_F_BLOCK;
	hdr->dest_qp = tqp->attr.dest_qp_num;
	hdr->src_qp = tqp->base.qp_num;
	hdr->psn = ctx->psn;
	hdr->length = payload_len;

	if (tbv_send_ctx_is_send(ctx)) {
		hdr->imm_data = ctx->total_len;
		hdr->remote_addr = 0;
		hdr->frag_offset = offset;
		hdr->rkey = tbv_send_ctx_has_imm(ctx) ? ctx->imm_data : 0;
	} else {
		/*
		 * A block fragment carries the total length so the receiver can
		 * place it before the rest arrives; only the last one of a
		 * WRITE_IMM carries the immediate instead.
		 */
		hdr->imm_data = tbv_send_ctx_has_imm(ctx) && (last || !block) ?
				ctx->imm_data : ctx->total_len;
		hdr->remote_addr = ctx->remote_addr;
		hdr->frag_offset = offset;
		hdr->rkey = ctx->rkey;
	}
	tbv_qp_route_header(tqp, hdr);
}

/*
 * One path's contiguous block of a block-striped send, built by the path's
 * build work. Holds a reference on the send and on the path's rail.
 */
struct tbv_send_build_job {
	struct list_head node;
	struct tbv_send_ctx *send;
	struct tbv_read_resp_ctx *read_resp;
	struct tbv_path *path;
	u32 first_frag;
	u32 frag_stride;
	u32 nfrags;
	bool block_striping;
};

/* Frames a block is built and queued in, so sending starts while it builds. */
#define TBV_SEND_BUILD_CHUNK 64u

/*
 * Builds @nfrags frames of a native send starting at @first_frag with step
 * @frag_stride directly into claimed TX staging frames and queues them on
 * @path. The send's tx_pending already counts them; on failure the caller
 * takes them back out.
 */
static int tbv_native_send_build_chunk(struct tbv_send_ctx *ctx,
				       struct tbv_path *path, u32 first_frag,
				       u32 frag_stride, u32 nfrags,
				       bool block_striping)
{
	struct tbv_qp *tqp = ctx->tqp;
	struct tbv_native_data_header hdr;
	struct tbv_data_frame *f;
	LIST_HEAD(frames);
	u32 i = 0;
	int ret;

	ret = tbv_path_claim_tx_frames(path, nfrags, &frames);
	if (ret == -ENOMEM)
		return -EAGAIN;	/* not enough free staging frames right now */
	if (ret) {
		atomic64_inc(&tqp->owner->data_wr_no_path);
		return ret;
	}

	list_for_each_entry(f, &frames, node) {
		u32 frag_idx = first_frag + i * frag_stride;
		u32 offset = frag_idx * TBV_NATIVE_DATA_MAX_PAYLOAD;
		u32 payload_len = min_t(u32, ctx->total_len - offset,
					TBV_NATIVE_DATA_MAX_PAYLOAD);
		bool last = offset + payload_len == ctx->total_len;
		u32 packet_len = TBV_NATIVE_DATA_HDR_SIZE + payload_len;

		ret = tbv_copy_send_range(ctx->segs, ctx->nsegs, offset,
					  (u8 *)f->buf +
					  TBV_NATIVE_DATA_HDR_SIZE,
					  payload_len);
		if (ret) {
			atomic64_inc(&tqp->owner->data_wr_copy_error);
			goto err_frames;
		}
		tbv_send_ctx_build_native_header(ctx, offset, payload_len,
						 last, block_striping, &hdr);
		ret = tbv_native_data_build_header(f->buf, packet_len, &hdr);
		if (ret < 0)
			goto err_frames;

		f->len = packet_len;
		f->sof = TBV_DATA_PDF_FRAME_START;
		f->eof = TBV_DATA_PDF_FRAME_END;
		f->done = tbv_send_tx_done;
		f->done_batch = tbv_send_tx_done_batch;
		f->done_ctx = ctx;
		f->owner_ctx = ctx;
		i++;
	}

	for (i = 0; i < nfrags; i++) {
		tbv_send_ctx_get(ctx);
		atomic64_inc(&tqp->owner->data_wr_path_send);
	}

	ret = tbv_path_enqueue_tx_frames(path, &frames, nfrags,
					 TBV_PATH_SEND_DEFER);
	if (ret) {
		/* The failed enqueue returned the frames without callbacks. */
		atomic64_inc(&tqp->owner->data_wr_path_send_error);
		for (i = 0; i < nfrags; i++)
			tbv_send_ctx_put(ctx);
		return ret;
	}
	tbv_kick_paths(&path, 1);
	return 0;

err_frames:
	tbv_path_release_tx_frames(path, &frames);
	return ret;
}

/*
 * Builds and queues a block in chunks of TBV_SEND_BUILD_CHUNK frames and
 * stores in @done how many frames were queued. Returns -EAGAIN when the
 * path has too few free staging frames, so the caller can resume once they
 * drain.
 */
static int tbv_native_send_build_block(struct tbv_send_ctx *ctx,
				       struct tbv_path *path, u32 first_frag,
				       u32 frag_stride, u32 nfrags,
				       bool block_striping, u32 *done)
{
	int ret;

	*done = 0;
	while (*done < nfrags) {
		u32 n = min_t(u32, nfrags - *done, TBV_SEND_BUILD_CHUNK);

		ret = tbv_native_send_build_chunk(ctx, path,
						  first_frag +
						  *done * frag_stride,
						  frag_stride, n,
						  block_striping);
		if (ret)
			return ret;
		*done += n;
	}
	return 0;
}

/* A send whose remaining blocks need not be built any more. */
static bool tbv_send_build_needless(struct tbv_send_ctx *ctx)
{
	struct tbv_qp *tqp = ctx->tqp;

	return READ_ONCE(ctx->completed) || READ_ONCE(tqp->closing) ||
	       READ_ONCE(tqp->state) == IB_QPS_ERR;
}

/*
 * Returns true when the path's staging frames are exhausted: the job then
 * keeps its remaining frames and is resumed later, in order.
 */
static bool tbv_native_send_run_build_job(struct tbv_send_build_job *job)
{
	struct tbv_send_ctx *ctx = job->send;
	u32 stride = job->frag_stride ? job->frag_stride : 1;
	u32 done = 0;
	int ret = -ECANCELED;

	if (!tbv_send_build_needless(ctx) &&
	    !READ_ONCE(job->path->rail->removing))
		ret = tbv_native_send_build_block(ctx, job->path,
						  job->first_frag, stride,
						  job->nfrags,
						  job->block_striping, &done);
	if (ret == -EAGAIN) {
		job->first_frag += done * stride;
		job->nfrags -= done;
		atomic64_inc(&ctx->tqp->owner->data_wr_block_deferred);
		return true;
	}
	/*
	 * Frames that will not be sent must not keep the send pending; the
	 * send is then retransmitted after its timeout, or flushed.
	 */
	if (ret)
		tbv_send_retire_frames(ctx, job->nfrags - done, 0);
	return false;
}

static struct workqueue_struct *tbv_send_build_wq(struct tbv_send_ctx *ctx)
{
	struct tbv_state *owner = ctx->tqp->owner;

	return owner->workqueue ? owner->workqueue : system_unbound_wq;
}

static int tbv_read_resp_build_chunk(struct tbv_read_resp_ctx *ctx,
				     struct tbv_path *path, u32 first_frag,
				     u32 nfrags)
{
	const struct tbv_native_data_header *req = &ctx->req;
	u32 total_len = req->imm_data;
	struct tbv_data_frame *f;
	LIST_HEAD(frames);
	u32 i = 0;
	int ret;

	ret = tbv_path_claim_tx_frames(path, nfrags, &frames);
	if (ret == -ENOMEM)
		return -EAGAIN;
	if (ret)
		return ret;

	list_for_each_entry(f, &frames, node) {
		struct tbv_native_data_header resp = {};
		u32 offset = (first_frag + i) * TBV_NATIVE_DATA_MAX_PAYLOAD;
		u32 payload_len = min_t(u32, total_len - offset,
					TBV_NATIVE_DATA_MAX_PAYLOAD);
		u32 packet_len = TBV_NATIVE_DATA_HDR_SIZE + payload_len;
		bool last = offset + payload_len == total_len;
		int len;

		if (payload_len)
			memcpy((u8 *)f->buf + TBV_NATIVE_DATA_HDR_SIZE,
			       (u8 *)ctx->data + offset, payload_len);

		resp.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_RESP;
		resp.flags = last ? TBV_NATIVE_DATA_F_LAST : 0;
		if (ctx->congested)
			resp.flags |= TBV_NATIVE_DATA_F_CONGESTED;
		resp.dest_qp = req->src_qp;
		resp.src_qp = req->dest_qp;
		resp.psn = req->psn;
		resp.length = payload_len;
		resp.imm_data = total_len;
		resp.remote_addr = 0;
		resp.frag_offset = offset;
		tbv_qp_route_header(ctx->tqp, &resp);

		len = tbv_native_data_build_header(f->buf, packet_len, &resp);
		if (len < 0) {
			tbv_path_release_tx_frames(path, &frames);
			return len;
		}
		f->len = packet_len;
		f->sof = TBV_DATA_PDF_FRAME_START;
		f->eof = TBV_DATA_PDF_FRAME_END;
		i++;
	}

	return tbv_path_enqueue_tx_frames(path, &frames, nfrags, 0);
}

static bool tbv_read_resp_run_build_job(struct tbv_send_build_job *job)
{
	struct tbv_read_resp_ctx *ctx = job->read_resp;
	struct tbv_qp *tqp = ctx->tqp;
	u32 done = 0;

	while (done < job->nfrags) {
		u32 n = min_t(u32, job->nfrags - done, TBV_SEND_BUILD_CHUNK);
		int ret;

		if (READ_ONCE(ctx->closing) || READ_ONCE(tqp->closing) ||
		    READ_ONCE(tqp->state) == IB_QPS_ERR ||
		    READ_ONCE(job->path->rail->removing))
			return false;

		ret = tbv_read_resp_build_chunk(ctx, job->path,
						job->first_frag + done, n);
		if (ret == -EAGAIN) {
			job->first_frag += done;
			job->nfrags -= done;
			atomic64_inc(&tqp->owner->data_wr_block_deferred);
			return true;
		}
		if (ret)
			return false;
		done += n;
	}
	return false;
}

void tbv_ibdev_path_build_work(struct work_struct *work)
{
	struct tbv_path *path = container_of(to_delayed_work(work),
					     struct tbv_path, build_work);
	struct tbv_send_build_job *job;
	struct tbv_send_build_job *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	for (;;) {
		bool deferred;

		spin_lock_irqsave(&path->build_lock, flags);
		job = list_first_entry_or_null(&path->build_jobs,
					       struct tbv_send_build_job, node);
		if (job) {
			list_del(&job->node);
			path->build_active++;
		}
		spin_unlock_irqrestore(&path->build_lock, flags);
		if (!job)
			break;
		deferred = job->read_resp ?
			   tbv_read_resp_run_build_job(job) :
			   tbv_native_send_run_build_job(job);
		if (deferred) {
			u32 needed = min_t(u32, job->nfrags,
					   TBV_SEND_BUILD_CHUNK);

			/*
			 * The ring drains as frames complete: resume this job
			 * first so the path keeps sending blocks in order.
			 * The job's rail reference keeps the path alive.
			 */
			spin_lock_irqsave(&path->build_lock, flags);
			list_add(&job->node, &path->build_jobs);
			path->build_active--;
			spin_unlock_irqrestore(&path->build_lock, flags);
			if (tbv_path_arm_build_wake(path, needed))
				break;
			continue;
		}
		spin_lock_irqsave(&path->build_lock, flags);
		path->build_active--;
		spin_unlock_irqrestore(&path->build_lock, flags);
		list_add_tail(&job->node, &done);
	}

	/*
	 * Drop the jobs' references only now: the last rail reference may
	 * let the rail, and so this work item's path, be freed.
	 */
	list_for_each_entry_safe(job, tmp, &done, node) {
		list_del(&job->node);
		if (job->send)
			tbv_send_ctx_put(job->send);
		if (job->read_resp)
			tbv_read_resp_ctx_put(job->read_resp);
		tbv_release_path_refs(&job->path, 1);
		kfree(job);
	}
}

/*
 * Whether any of the paths still has send blocks to build: queued, or taken
 * by the build work and building chunk by chunk.
 */
static bool tbv_native_paths_building(struct tbv_path **paths, u32 path_count)
{
	u32 p;

	for (p = 0; p < path_count; p++) {
		unsigned long flags;
		bool busy;

		spin_lock_irqsave(&paths[p]->build_lock, flags);
		busy = !list_empty(&paths[p]->build_jobs) ||
		       paths[p]->build_active;
		spin_unlock_irqrestore(&paths[p]->build_lock, flags);
		if (busy)
			return true;
	}
	return false;
}

/*
 * Hands each path its contiguous block of a block-striped send (the same
 * split as the synchronous post), to be built by the path's build work.
 * Consumes the path references. A block whose job cannot be allocated is
 * built here instead.
 */
static void tbv_native_send_queue_blocks(struct tbv_send_ctx *ctx,
					 struct tbv_path **paths,
					 u32 path_count, u32 nfrags,
					 bool fragment_striping,
					 bool block_striping)
{
	struct tbv_qp *tqp = ctx->tqp;
	u32 p;

	/* Count every frame up front so the send cannot drain early. */
	atomic_add(nfrags, &ctx->tx_pending);
	for (p = 0; p < path_count; p++) {
		struct tbv_send_build_job *job;
		unsigned long flags;
		u32 first;
		u32 stride;
		u32 count;

		if (fragment_striping) {
			first = (p + path_count - (ctx->psn % path_count)) %
				path_count;
			stride = path_count;
			count = first < nfrags ?
				1 + (nfrags - 1 - first) / path_count : 0;
		} else {
			u32 end = DIV_ROUND_UP((p + 1) * nfrags, path_count);

			first = DIV_ROUND_UP(p * nfrags, path_count);
			stride = 1;
			count = end - first;
		}
		if (!count) {
			tbv_release_path_refs(&paths[p], 1);
			continue;
		}
		job = kzalloc(sizeof(*job), GFP_KERNEL);
		if (!job) {
			u32 done = 0;

			if (tbv_native_send_build_block(ctx, paths[p], first,
							stride, count,
							block_striping, &done))
				tbv_send_retire_frames(ctx, count - done, 0);
			tbv_release_path_refs(&paths[p], 1);
			continue;
		}
		tbv_send_ctx_get(ctx);
		job->send = ctx;
		job->path = paths[p];
		job->first_frag = first;
		job->frag_stride = stride;
		job->nfrags = count;
		job->block_striping = block_striping;
		spin_lock_irqsave(&paths[p]->build_lock, flags);
		list_add_tail(&job->node, &paths[p]->build_jobs);
		spin_unlock_irqrestore(&paths[p]->build_lock, flags);
		queue_delayed_work(tbv_send_build_wq(ctx),
				   &paths[p]->build_work, 0);
	}
	atomic64_inc(&tqp->owner->data_wr_block_async);
}

static int tbv_native_send_ctx_post_frames(struct tbv_send_ctx *ctx,
					   enum tbv_send_post_reason reason)
{
	struct tbv_qp *tqp = ctx->tqp;
	struct tbv_path *path = NULL;
	struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS] = {};
	u32 nfrags = ctx->total_len ?
		     DIV_ROUND_UP(ctx->total_len,
				  TBV_NATIVE_DATA_MAX_PAYLOAD) : 1;
	bool fragment_striping = tqp->owner->native_fragment_striping &&
				  !tbv_send_ctx_is_write(ctx);
	/*
	 * With write striping every WRITE is framed as block fragments, so the
	 * receiver orders all of a QP's WRITEs alike; only those of at least
	 * native_write_stripe_min_bytes are split, one contiguous block per
	 * rail.
	 */
	bool block_striping = tqp->owner->native_write_striping &&
			      tbv_send_ctx_is_write(ctx);
	u32 path_count = 0;
	u32 queued = 0;
	u32 p;
	bool zcopy_requested;
	bool raw_zcopy_allowed = false;
	bool zcopy_safe = false;
	int ret = 0;

	if (tbv_dmabuf_verbs_enabled())
		return tbv_dmabuf_post_send(ctx);

	if (reason == TBV_SEND_POST_RETRY_TIMEOUT ||
	    reason == TBV_SEND_POST_RETRY_RNR) {
		unsigned long age_ms = ctx->queued_jiffies ?
			jiffies_to_msecs(jiffies - ctx->queued_jiffies) : 0;

		if (reason == TBV_SEND_POST_RETRY_RNR)
			atomic64_inc(&tqp->owner->data_wr_rnr_retransmit);
		else
			atomic64_inc(&tqp->owner->data_wr_retransmit);
		pr_warn_ratelimited("native retransmit qpn=0x%x dest_qp=0x%x psn=%u opcode=%u total=%u retries=%u max_retries=%u rnr_retries=%u max_rnr_retries=%u reason=%u age_ms=%lu tx_pending=%d\n",
				    tqp->base.qp_num, tqp->attr.dest_qp_num,
				    ctx->psn, ctx->opcode, ctx->total_len,
				    ctx->retries, ctx->max_retries,
				    ctx->rnr_retries, ctx->max_rnr_retries,
				    reason, age_ms, atomic_read(&ctx->tx_pending));
	}

	zcopy_requested = !fragment_striping && !block_striping &&
			  tbv_send_ctx_is_write(ctx) &&
			  tbv_should_zcopy_payload(ctx->total_len);
	if (zcopy_requested) {
		raw_zcopy_allowed = tbv_send_ctx_allows_raw_zcopy(ctx);
		if (raw_zcopy_allowed)
			zcopy_safe = tbv_send_segments_zcopy_safe(
				ctx->segs, ctx->nsegs, ctx->total_len);
	}

	if (zcopy_requested && raw_zcopy_allowed && zcopy_safe) {
		struct tbv_native_data_header hdr = {};
		struct tbv_send_page_stream *stream;

		mutex_lock(&tqp->owner->lock);
		path = tbv_select_native_data_path_for_qp_locked(tqp);
		mutex_unlock(&tqp->owner->lock);
		if (!path) {
			atomic64_inc(&tqp->owner->data_wr_no_path);
			return -ENOTCONN;
		}
		/*
		 * A page stream enters the TX queue at once: copy instead, so
		 * the send queues behind the blocks the path is still building.
		 */
		if (ctx->retryable && tbv_native_paths_building(&path, 1)) {
			tbv_release_path_refs(&path, 1);
			path = NULL;
			goto copied;
		}
		if (reason == TBV_SEND_POST_INITIAL)
			atomic64_inc(&tqp->owner->data_wr_zcopy);
		tbv_send_ctx_build_native_header(ctx, 0, ctx->total_len,
						 true, false, &hdr);

		stream = kzalloc(sizeof(*stream), GFP_KERNEL);
		if (!stream) {
			tbv_release_path_refs(&path, 1);
			return -ENOMEM;
		}
		refcount_set(&stream->refs, 1);
		stream->send = ctx;
		stream->total_len = ctx->total_len;
		stream->max_chunk = TBV_NATIVE_DATA_FRAME_SIZE;
		stream->nsegs = ctx->nsegs;
		tbv_get_send_segments(stream->segs, ctx->segs, ctx->nsegs);

		tbv_send_ctx_get(ctx);
		tbv_send_ctx_get(ctx);
		atomic_inc(&ctx->tx_pending);
		atomic64_inc(&tqp->owner->data_wr_path_send);
		ret = tbv_path_send_page_stream(path, &hdr, ctx->total_len, 0,
						tbv_send_tx_done, ctx,
						tbv_send_page_stream_next,
						stream);
		tbv_release_path_refs(&path, 1);
		tbv_send_page_stream_put(stream);
		if (ret) {
			tbv_send_ctx_put(ctx);
			atomic64_inc(&tqp->owner->data_wr_path_send_error);
			return ret;
		}
		tbv_send_ctx_put(ctx);
		return 0;
	}

copied:
	if (reason == TBV_SEND_POST_INITIAL) {
		if (zcopy_requested) {
			atomic64_inc(&tqp->owner->data_wr_zcopy_fallback);
			if (raw_zcopy_allowed && !zcopy_safe)
				atomic64_inc(
					&tqp->owner->data_wr_zcopy_fallback_unsafe_sge);
		}
		atomic64_inc(&tqp->owner->data_wr_copied);
	}

	mutex_lock(&tqp->owner->lock);
	if (fragment_striping) {
		path_count = tbv_collect_native_data_paths_for_qp_locked(
			tqp, paths, ARRAY_SIZE(paths));
	} else if (block_striping &&
		   ctx->total_len >= tqp->owner->native_write_stripe_min_bytes) {
		path_count = tbv_collect_native_data_paths_for_qp_locked(
			tqp, paths, ARRAY_SIZE(paths));
		if (path_count > 1 && reason == TBV_SEND_POST_INITIAL) {
			atomic64_inc(&tqp->owner->data_wr_block_split);
			if (ctx->retryable) {
				mutex_unlock(&tqp->owner->lock);
				tbv_native_send_queue_blocks(ctx, paths,
							     path_count, nfrags,
							     false, true);
				return 0;
			}
		}
	} else {
		path = tbv_select_native_data_path_for_qp_locked(tqp);
		if (path) {
			paths[0] = path;
			path_count = 1;
		}
	}
	mutex_unlock(&tqp->owner->lock);
	if (!path_count) {
		atomic64_inc(&tqp->owner->data_wr_no_path);
		return -ENOTCONN;
	}

	/*
	 * Sends larger than one build chunk may exceed a path's free staging
	 * frames; hand them to the build workers so they drain in chunks. So
	 * does a send that finds a path already building: it must not pass
	 * the blocks queued before it.
	 */
	if (ctx->retryable &&
	    (nfrags > TBV_SEND_BUILD_CHUNK ||
	     tbv_native_paths_building(paths, path_count))) {
		tbv_native_send_queue_blocks(ctx, paths, path_count, nfrags,
					     fragment_striping, block_striping);
		return 0;
	}

	atomic_add(nfrags, &ctx->tx_pending);
	for (p = 0; p < path_count; p++) {
		u32 first;
		u32 stride;
		u32 count;

		if (fragment_striping) {
			first = (p + path_count - (ctx->psn % path_count)) %
				path_count;
			stride = path_count;
			count = first < nfrags ?
				1 + (nfrags - 1 - first) / path_count : 0;
		} else {
			u32 end = DIV_ROUND_UP((p + 1) * nfrags, path_count);

			first = DIV_ROUND_UP(p * nfrags, path_count);
			stride = 1;
			count = end - first;
		}
		if (!count)
			continue;

		ret = tbv_native_send_build_chunk(ctx, paths[p], first, stride,
						  count, block_striping);
		if (!ret) {
			queued += count;
			continue;
		}
		/*
		 * Out of staging frames, as when the NHI completes TX slower
		 * than a deep send queue posts: let the build work wait for
		 * frames rather than fail the post. tbv_native_send_queue_blocks
		 * counts the frames again and takes the path references.
		 */
		if (ret == -EAGAIN && !queued && ctx->retryable) {
			atomic_sub(nfrags, &ctx->tx_pending);
			atomic64_inc(&tqp->owner->data_wr_block_deferred);
			tbv_native_send_queue_blocks(ctx, paths, path_count,
						     nfrags, fragment_striping,
						     block_striping);
			return 0;
		}
		if (ret == -EAGAIN) {
			atomic64_inc(&tqp->owner->data_wr_no_path);
			ret = -ENOMEM;
		}
		if (!queued) {
			atomic_sub(nfrags, &ctx->tx_pending);
			tbv_release_path_refs(paths, path_count);
			return ret;
		}
		if (ctx->retryable)
			tbv_send_retire_frames(ctx, nfrags - queued, 0);
		else
			atomic_sub(nfrags - queued, &ctx->tx_pending);
		pr_warn_ratelimited("native partial reserved enqueue qpn=0x%x dest_qp=0x%x psn=%u opcode=%u total=%u ret=%d queued=%u\n",
				    tqp->base.qp_num, tqp->attr.dest_qp_num,
				    ctx->psn, ctx->opcode, ctx->total_len, ret,
				    queued);
		break;
	}

	tbv_release_path_refs(paths, path_count);
	return 0;
}

static u32 tbv_qp_read_limit(const struct tbv_qp *tqp)
{
	u32 limit = tqp->attr.max_rd_atomic;

	return limit ? min_t(u32, limit, TBV_IBDEV_MAX_QP_RD_ATOM) :
		       TBV_IBDEV_MAX_QP_RD_ATOM;
}

#ifdef TBV_DEV_PARAMS
/*
 * Test only: every Nth READ request send and every Nth post of a held send
 * fails as if its path had no free TX frame (-ENOMEM), so that hardware
 * runs exercise held sends without filling a path. 0: off. Use N >= 2: the
 * count is global, so with 1 every attempt is busy, nothing leaves, and
 * every READ and held send fails once its retry budget has passed.
 */
static unsigned int tx_busy_one_in;
module_param(tx_busy_one_in, uint, 0644);
MODULE_PARM_DESC(tx_busy_one_in,
	"Test: every Nth READ request send and held-send post sees -ENOMEM (no TX frame); 0 off, use N >= 2 (1 starves them all)");
static atomic_t tx_busy_count = ATOMIC_INIT(0);

static bool tbv_dev_force_tx_busy(void)
{
	unsigned int n = READ_ONCE(tx_busy_one_in);

	return n && !((u32)atomic_inc_return(&tx_busy_count) % n);
}
#else
static bool tbv_dev_force_tx_busy(void)
{
	return false;
}
#endif

/*
 * Whether a READ request with a PSN before @psn has not left yet: it waits
 * for a TX frame, is being sent again, or was never dispatched (it waits
 * behind held sends, or for a free max_rd_atomic slot). A held send must
 * not pass such a READ.
 */
static bool tbv_qp_read_waits_before_locked(struct tbv_qp *tqp, u32 psn)
{
	struct tbv_read_ctx *read;

	lockdep_assert_held(&tqp->lock);
	list_for_each_entry(read, &tqp->pending_reads, node) {
		if (tbv_psn_delta(read->psn, psn) >= 0)
			break;
		if (read->ready)
			continue;
		if (!read->dispatched || read->busy_jiffies)
			return true;
	}
	return false;
}

/* Whether a held send has a PSN before @psn. */
static bool tbv_qp_held_send_before_locked(struct tbv_qp *tqp, u32 psn)
{
	struct tbv_send_ctx *send;

	lockdep_assert_held(&tqp->lock);
	send = list_first_entry_or_null(&tqp->held_sends, struct tbv_send_ctx,
					hold_node);
	return send && tbv_psn_delta(send->psn, psn) < 0;
}

/*
 * A SEND or WRITE (@send, queued in the same hold of tqp->lock) posted while
 * a READ request before it has not left (it waits for a TX frame or for a
 * max_rd_atomic slot: the test the release makes), or behind sends already
 * held, is held: posted now it would pass the READ, and a READ that waits
 * long under bidirectional load would let the later messages fill the
 * responder's reorder buffer. Only a pending send of a QP that is neither
 * closing nor in error is held; a flush takes the others. The caller holds
 * its own reference to @send. Returns whether @send was held.
 */
static bool tbv_qp_hold_send_locked(struct tbv_qp *tqp,
				    struct tbv_send_ctx *send)
{
	bool pace_blocked;

	lockdep_assert_held(&tqp->lock);
	if (!send->pending || tqp->closing || tqp->state == IB_QPS_RESET ||
	    tqp->state == IB_QPS_ERR)
		return false;
	pace_blocked = tqp->route_dst &&
		       !tbv_qp_pace_can_admit_locked(tqp->pace_inflight,
						      tqp->pace_window,
						      send->nfrags);
	if (!tqp->held_releasing && list_empty(&tqp->held_sends) &&
	    !tbv_qp_read_waits_before_locked(tqp, send->psn) &&
	    !pace_blocked)
		return false;
	if (pace_blocked)
		send->pace_deferred = true;
	list_add_tail(&send->hold_node, &tqp->held_sends);
	return true;
}

/* Whether the first held send can leave now. */
static bool tbv_qp_held_send_ready_locked(struct tbv_qp *tqp)
{
	struct tbv_send_ctx *send;

	lockdep_assert_held(&tqp->lock);
	send = list_first_entry_or_null(&tqp->held_sends, struct tbv_send_ctx,
					hold_node);
	return send && !tqp->closing && tqp->state != IB_QPS_RESET &&
	       tqp->state != IB_QPS_ERR &&
	       !tbv_qp_read_waits_before_locked(tqp, send->psn) &&
	       (!tqp->route_dst ||
		tbv_qp_pace_can_admit_locked(tqp->pace_inflight,
					       tqp->pace_window, send->nfrags));
}

/* Lets timeout_work post the held sends no waiting READ is ahead of. */
static void tbv_qp_kick_held_sends_locked(struct tbv_qp *tqp)
{
	lockdep_assert_held(&tqp->lock);
	if (tbv_qp_held_send_ready_locked(tqp))
		tbv_qp_schedule_timeout_delay_locked(tqp, 0, true);
}

/*
 * Posts the held sends, in order, up to the first one that a READ request
 * that has not left yet is ahead of; sends posted meanwhile join the held
 * ones behind them. Then dispatches the READs that waited behind the posted
 * sends, and goes on with the held sends those READs were ahead of.
 *
 * A send that finds no TX frame (-ENOMEM) lost nothing: it goes back at the
 * head of the held sends, in order, and timeout_work posts it again a tick
 * later, without arming its ACK timer or spending a retry. One that finds
 * none for the QP's whole retry budget (ACK timeout x (retry_cnt + 1)) from
 * its first try fails as retries exhausted. A send whose
 * post fails otherwise is armed for its ACK timeout, which sends it again
 * within the retry count, as for a send lost on the way. From timeout_work.
 */
static void tbv_qp_release_held_sends(struct tbv_qp *tqp)
{
	LIST_HEAD(failed);
	struct tbv_send_ctx *send;
	unsigned long flags;
	unsigned long limit;
	u32 expired_gen = 0;
	bool expired;
	bool busy;
	int ret;

	for (;;) {
		bool completed_failed;

		busy = false;
		expired = false;
		spin_lock_irqsave(&tqp->lock, flags);
		if (tqp->held_releasing || list_empty(&tqp->held_sends)) {
			spin_unlock_irqrestore(&tqp->lock, flags);
			return;
		}
		tqp->held_releasing = true;
		while (tbv_qp_held_send_ready_locked(tqp)) {
			send = list_first_entry(&tqp->held_sends,
						struct tbv_send_ctx, hold_node);
			list_del_init(&send->hold_node);
			if (!send->pending || send->ready)
				continue;
			send->pace_deferred = false;
			if (tqp->route_dst)
				tbv_pace_charge_locked(&tqp->pace_inflight,
						       &send->pace_charged,
						       send->nfrags,
						       &send->sent_ns);
			tbv_send_ctx_get(send);
			spin_unlock_irqrestore(&tqp->lock, flags);
			if (tbv_dev_force_tx_busy())
				ret = -ENOMEM;
			else
				ret = tbv_native_send_ctx_post_frames(
					send, TBV_SEND_POST_INITIAL);
			spin_lock_irqsave(&tqp->lock, flags);
			if (!ret)
				send->busy_jiffies = 0;
			if (ret == -ENOMEM && send->pending && !send->ready &&
			    !atomic_read(&send->tx_pending) &&
			    !tqp->closing && tqp->state != IB_QPS_RESET &&
			    tqp->state != IB_QPS_ERR) {
				if (!send->busy_jiffies)
					send->busy_jiffies = jiffies ?: 1;
				limit = tbv_qp_rx_timeout_jiffies_locked(tqp,
					tbv_qp_tx_timeout_jiffies_locked(tqp));
				if (tbv_qp_entry_expired(send->busy_jiffies,
							 jiffies, limit)) {
					send->ready = true;
					send->completion_status = -ETIMEDOUT;
					send->retrying = false;
					send->rnr_waiting = false;
					send->pace_deferred = false;
					tbv_pace_uncharge_locked(
						&tqp->pace_inflight,
						&send->pace_charged,
						send->nfrags);
					tbv_qp_drain_ready_sends_locked(tqp,
									&failed);
					expired = true;
					expired_gen = tqp->reset_gen;
				} else {
					tbv_pace_uncharge_locked(
						&tqp->pace_inflight,
						&send->pace_charged,
						send->nfrags);
					if (tqp->route_dst)
						send->pace_deferred = true;
					list_add(&send->hold_node,
						 &tqp->held_sends);
					tbv_qp_schedule_timeout_delay_locked(
						tqp, 1, true);
					busy = true;
				}
			} else if (ret && send->pending && !send->ready &&
				   !atomic_read(&send->tx_pending) &&
				   !send->queued_jiffies) {
				send->queued_jiffies = jiffies ?: 1;
				tbv_qp_schedule_timeout_locked(tqp);
			}
			spin_unlock_irqrestore(&tqp->lock, flags);
			if (busy)
				atomic64_inc(&tqp->owner->data_wr_held_send_busy);
			if (expired)
				atomic64_inc(&tqp->owner->data_wr_retry_exhausted);
			tbv_send_ctx_put(send);
			spin_lock_irqsave(&tqp->lock, flags);
			if (busy || expired)
				break;
		}
		tqp->held_releasing = false;
		spin_unlock_irqrestore(&tqp->lock, flags);
		completed_failed = !list_empty(&failed);
		while (!list_empty(&failed)) {
			send = list_first_entry(&failed, struct tbv_send_ctx,
						node);
			list_del_init(&send->node);
			if (send->completion_status == -ETIMEDOUT)
				atomic64_inc(&tqp->owner->data_wr_timeout);
			tbv_send_complete(send, send->completion_status);
			tbv_send_ctx_put(send);
		}
		if (expired && !completed_failed)
			tbv_qp_mark_error_gen(tqp, expired_gen);
		/*
		 * A busy send went back at the head of held_sends and
		 * scheduled a tick retry; a completed failure moves the QP to
		 * ERR (tbv_qp_sq_release()). If an earlier un-ACKed send
		 * prevented failed from draining, mark ERR above and still let
		 * pending READs progress if the QP was reset meanwhile.
		 */
		if (busy || (expired && completed_failed))
			return;
		/*
		 * The first held send, if any, waits for a READ that has not
		 * left: dispatch the READs, which stop at that send, and go
		 * on if they all left.
		 */
		tbv_qp_dispatch_pending_reads(tqp, NULL);
		spin_lock_irqsave(&tqp->lock, flags);
		if (!tbv_qp_held_send_ready_locked(tqp)) {
			spin_unlock_irqrestore(&tqp->lock, flags);
			return;
		}
		spin_unlock_irqrestore(&tqp->lock, flags);
	}
}

/*
 * The request of @read found no free TX staging frame on its path (-ENOMEM:
 * the ring and queue are full, as when READ responses or WRITEs fill the
 * same link the other way). That is a wait for a frame, not an error of the
 * READ: it goes back undispatched, ahead of the later ones, and the QP's
 * timeout work dispatches it again one tick later. Its requester timeout
 * runs from the first busy attempt, so a path that never frees a frame
 * still ends it. Returns whether @read went back.
 */
static bool tbv_qp_requeue_busy_read(struct tbv_qp *tqp,
				     struct tbv_read_ctx *read, int ret)
{
	unsigned long flags;
	bool requeued = false;

	if (ret != -ENOMEM)
		return false;

	spin_lock_irqsave(&tqp->lock, flags);
	if (read->dispatched && !read->ready && !list_empty(&read->node) &&
	    !tqp->closing && tqp->state != IB_QPS_RESET &&
	    tqp->state != IB_QPS_ERR) {
		read->dispatched = false;
		if (tqp->reads_inflight)
			tqp->reads_inflight--;
		read->pace_deferred = false;
		read->sent_ns = 0;
		tbv_pace_uncharge_locked(&tqp->pace_inflight, &read->pace_charged,
					 read->nfrags);
		if (!read->busy_jiffies)
			read->busy_jiffies = jiffies ?: 1;
		read->queued_jiffies = read->busy_jiffies;
		tqp->reads_redispatch = true;
		tbv_qp_schedule_timeout_delay_locked(tqp, 1, true);
		requeued = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (requeued)
		atomic64_inc(&tqp->owner->data_read_req_send_busy);
	return requeued;
}

static int tbv_qp_dispatch_pending_reads(struct tbv_qp *tqp,
					 struct tbv_read_ctx *initial)
{
	u32 limit = tbv_qp_read_limit(tqp);
	int initial_ret = 0;

	for (;;) {
		struct tbv_native_data_header hdr = {};
		u8 frame[TBV_NATIVE_DATA_HDR_SIZE];
		struct tbv_read_ctx *read = NULL;
		struct tbv_read_ctx *pos;
		struct tbv_path *path;
		unsigned long flags;
		bool pace_deferred = false;
		bool waits = false;
		int len;
		int ret;

		spin_lock_irqsave(&tqp->lock, flags);
		if (!tqp->closing && tqp->state != IB_QPS_RESET &&
		    tqp->state != IB_QPS_ERR && tqp->reads_inflight < limit) {
			list_for_each_entry(pos, &tqp->pending_reads, node) {
				if (pos->ready)
					continue;
				/*
				 * A request that waits for a TX frame, being
				 * sent now by another caller: the later ones
				 * wait for it, as for the sends held ahead
				 * of them.
				 */
				if (pos->dispatched) {
					if (pos->busy_jiffies)
						break;
					continue;
				}
				if (tbv_qp_held_send_before_locked(tqp,
								   pos->psn))
					break;
				if (tqp->route_dst &&
				    !tbv_qp_pace_can_admit_locked(
					    tqp->pace_inflight,
					    tqp->pace_window, pos->nfrags)) {
					pos->pace_deferred = true;
					pace_deferred = true;
					break;
				}
				pos->pace_deferred = false;
				pos->dispatched = true;
				tqp->reads_inflight++;
				if (tqp->route_dst)
					tbv_pace_charge_locked(
						&tqp->pace_inflight,
						&pos->pace_charged,
						pos->nfrags, &pos->sent_ns);
				/* Armed again as the request leaves. */
				if (pos->busy_jiffies)
					pos->queued_jiffies = 0;
				tbv_read_ctx_get(pos);
				read = pos;
				break;
			}
		}
		spin_unlock_irqrestore(&tqp->lock, flags);
		if (pace_deferred)
			atomic64_inc(&tqp->owner->data_wr_pace_deferred);
		if (!read)
			break;

		hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_REQ;
		hdr.flags = TBV_NATIVE_DATA_F_LAST;
		hdr.dest_qp = tqp->attr.dest_qp_num;
		hdr.src_qp = tqp->base.qp_num;
		hdr.psn = read->psn;
		hdr.imm_data = read->total_len;
		hdr.remote_addr = read->remote_addr;
		hdr.rkey = read->rkey;
		tbv_qp_route_header(tqp, &hdr);

		len = tbv_native_data_build_header(frame, sizeof(frame), &hdr);
		if (len < 0) {
			ret = len;
			goto err_read;
		}

		mutex_lock(&tqp->owner->lock);
		path = tbv_select_native_data_path_for_qp_locked(tqp);
		waits = !path && tbv_qp_post_waits_locked(tqp);
		mutex_unlock(&tqp->owner->lock);
		if (!path) {
			atomic64_inc(&tqp->owner->data_wr_no_path);
			ret = -ENOTCONN;
			goto err_send;
		}

		tbv_read_ctx_get(read);
		spin_lock_irqsave(&tqp->lock, flags);
		read->tx_pending++;
		spin_unlock_irqrestore(&tqp->lock, flags);
		atomic64_inc(&tqp->owner->data_wr_path_send);
		if (tbv_dev_force_tx_busy())
			ret = -ENOMEM;
		else
			ret = tbv_path_send(path, frame, len, 0,
					    tbv_read_tx_done, read);
		tbv_release_path_refs(&path, 1);
		if (ret) {
			spin_lock_irqsave(&tqp->lock, flags);
			read->tx_pending--;
			spin_unlock_irqrestore(&tqp->lock, flags);
			tbv_read_ctx_put(read);
			if (tbv_qp_requeue_busy_read(tqp, read, ret)) {
				tbv_read_ctx_put(read);
				break;
			}
			atomic64_inc(&tqp->owner->data_wr_path_send_error);
			goto err_send;
		}
		spin_lock_irqsave(&tqp->lock, flags);
		read->busy_jiffies = 0;
		tbv_qp_kick_held_sends_locked(tqp);
		spin_unlock_irqrestore(&tqp->lock, flags);
		tbv_read_ctx_put(read);
		continue;

err_send:
		/*
		 * A request sent again (timeout or path reset) that finds no
		 * ready rail, or whose send fails, goes back undispatched: the
		 * timeout makes the next attempt, within the retry count,
		 * once a rail may be back. So does a first one that finds no
		 * path while its QP waits for a link and has a timeout
		 * (tbv_read_requeue_decide()).
		 */
		spin_lock_irqsave(&tqp->lock, flags);
		if (tbv_read_requeue_decide(read->retries, waits,
					    tbv_qp_resends_after_reset_locked(tqp)) &&
		    read->dispatched && !read->ready &&
		    !list_empty(&read->node)) {
			read->dispatched = false;
			if (tqp->reads_inflight)
				tqp->reads_inflight--;
			read->pace_deferred = false;
			read->sent_ns = 0;
			tbv_pace_uncharge_locked(&tqp->pace_inflight,
						 &read->pace_charged,
						 read->nfrags);
			/* Not a wait for a frame: the timeout runs from now. */
			read->busy_jiffies = 0;
			read->queued_jiffies = jiffies;
			tbv_qp_schedule_timeout_locked(tqp);
			spin_unlock_irqrestore(&tqp->lock, flags);
			tbv_read_ctx_put(read);
			break;
		}
		spin_unlock_irqrestore(&tqp->lock, flags);
err_read:
		if (read == initial && tbv_qp_unpost_read(tqp, read)) {
			tbv_read_ctx_put(read);
			initial_ret = ret;
			break;
		}
		if (tbv_qp_unqueue_read(tqp, read)) {
			tbv_read_complete(read, ret);
			tbv_read_ctx_put(read);
		}
		tbv_read_ctx_put(read);
		break;
	}
	/* A READ that waited for a frame may have left the queue failing. */
	{
		unsigned long flags;

		spin_lock_irqsave(&tqp->lock, flags);
		tbv_qp_kick_held_sends_locked(tqp);
		spin_unlock_irqrestore(&tqp->lock, flags);
	}
	return initial_ret;
}

/*
 * Whether a send queue WR on @tqp is signaled: its WC goes to the CQ on
 * success too. A QP created with sq_sig_type IB_SIGNAL_ALL_WR reports
 * every send WR, IB_SEND_SIGNALED or not (ucmatose waits for each one);
 * an IB_SIGNAL_REQ_WR QP only those that ask. A failed WR is reported
 * either way, by tbv_qp_sq_release.
 */
static bool tbv_qp_send_wr_signaled(const struct tbv_qp *tqp,
				    const struct ib_send_wr *wr)
{
	return tqp->init_attr.sq_sig_type == IB_SIGNAL_ALL_WR ||
	       (wr->send_flags & IB_SEND_SIGNALED);
}

static int tbv_post_rdma_read(struct tbv_qp *tqp, const struct ib_send_wr *wr)
{
	const struct ib_rdma_wr *rwr = rdma_wr(wr);
	struct tbv_read_ctx *ctx;
	u64 remote_end;
	int ret;

	if (!tbv_qp_has_dest_qp(tqp))
		return -EINVAL;
	if (check_add_overflow(rwr->remote_addr, (u64)0, &remote_end))
		return -EINVAL;

	atomic64_inc(&tqp->owner->data_wr_send);
	if (!tbv_qp_get_live(tqp))
		return -EINVAL;
	atomic64_inc(&tqp->owner->data_wr_live);

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ret = -ENOMEM;
		goto err_put_qp;
	}
	ctx->tqp = tqp;
	refcount_set(&ctx->refs, 1);
	spin_lock_init(&ctx->lock);
	mutex_init(&ctx->data_lock);
	INIT_LIST_HEAD(&ctx->resp_frags);
	INIT_LIST_HEAD(&ctx->node);
	INIT_LIST_HEAD(&ctx->sqe.node);

	ret = tbv_prepare_read_segments(tqp, wr, ctx->segs, &ctx->nsegs,
					&ctx->total_len);
	if (ret) {
		atomic64_inc(&tqp->owner->data_wr_copy_error);
		goto err_put_ctx;
	}
	if (check_add_overflow(rwr->remote_addr, (u64)ctx->total_len,
			       &remote_end)) {
		ret = -EINVAL;
		goto err_put_ctx;
	}

	ctx->wr_id = wr->wr_id;
	ctx->remote_addr = rwr->remote_addr;
	ctx->rkey = rwr->rkey;
	ctx->signaled = tbv_qp_send_wr_signaled(tqp, wr);
	ctx->nfrags = tbv_msg_nfrags(ctx->total_len);

	ret = tbv_qp_reserve_sendq(tqp);
	if (ret)
		goto err_put_ctx;
	ctx->sq_counted = true;

	ret = tbv_qp_queue_read(tqp, ctx);
	if (ret)
		goto err_put_ctx;
	ret = tbv_qp_dispatch_pending_reads(tqp, ctx);
	if (ret)
		goto err_put_ctx;

	atomic64_inc(&tqp->owner->data_tx_accepted);
	return 0;

err_put_ctx:
	if (ctx->sq_counted)
		tbv_qp_release_sendq_counted(tqp, &ctx->sq_counted);
	tbv_read_ctx_put(ctx);
	return ret;
err_put_qp:
	atomic64_dec(&tqp->owner->data_wr_live);
	tbv_qp_put(tqp);
	return ret;
}

static void tbv_gsi_meta_put(void *buf, const union ib_gid *sgid,
			     const union ib_gid *dgid, u16 pkey_index)
{
	u8 *p = buf;

	memcpy(p + TBV_GSI_MAD_META_SGID_OFF, sgid, sizeof(*sgid));
	memcpy(p + TBV_GSI_MAD_META_DGID_OFF, dgid, sizeof(*dgid));
	tbv_wire_put_le16(p + TBV_GSI_MAD_META_PKEY_OFF, pkey_index);
	memset(p + TBV_GSI_MAD_META_PKEY_OFF + sizeof(tbv_wire_u16), 0,
	       TBV_GSI_MAD_META_SIZE - TBV_GSI_MAD_META_PKEY_OFF -
	       sizeof(tbv_wire_u16));
}

static int tbv_gsi_meta_parse(const void *payload, u32 len,
			      union ib_gid *sgid, union ib_gid *dgid,
			      u16 *pkey_index, const void **mad,
			      u32 *mad_len)
{
	const u8 *p = payload;

	if (!payload || !sgid || !dgid || !pkey_index || !mad || !mad_len)
		return -EINVAL;
	if (len < TBV_GSI_MAD_META_SIZE + sizeof(struct ib_mad))
		return -EINVAL;

	memcpy(sgid, p + TBV_GSI_MAD_META_SGID_OFF, sizeof(*sgid));
	memcpy(dgid, p + TBV_GSI_MAD_META_DGID_OFF, sizeof(*dgid));
	*pkey_index = tbv_wire_get_le16(p + TBV_GSI_MAD_META_PKEY_OFF);
	*mad = p + TBV_GSI_MAD_META_SIZE;
	*mad_len = len - TBV_GSI_MAD_META_SIZE;
	return 0;
}

static void tbv_gsi_send_done(void *ctx, int status)
{
	struct tbv_gsi_send_ctx *send = ctx;
	struct tbv_qp *tqp = send->tqp;
	struct tbv_cq *send_cq = container_of(tqp->base.send_cq,
					      struct tbv_cq, base);
	struct ib_wc wc = {};

	wc.wr_cqe = send->wr_cqe;
	wc.status = status ? IB_WC_WR_FLUSH_ERR : IB_WC_SUCCESS;
	wc.opcode = IB_WC_SEND;
	wc.qp = &tqp->base;
	wc.port_num = 1;
	tbv_cq_push(send_cq, &wc);

	tbv_qp_put(tqp);
	kfree(send);
}

static int tbv_gsi_get_sgid(struct tbv_qp *tqp, const struct ib_ah *ah,
			    const struct rdma_ah_attr *attr,
			    union ib_gid *sgid)
{
	const struct ib_global_route *grh = rdma_ah_read_grh(attr);

	if (ah->sgid_attr) {
		*sgid = ah->sgid_attr->gid;
		return 0;
	}

	return rdma_query_gid(tqp->base.device, 1, grh->sgid_index, sgid);
}

static void tbv_gsi_send_work(struct work_struct *work)
{
	struct tbv_gsi_send_ctx *ctx = container_of(work,
						    struct tbv_gsi_send_ctx,
						    work);
	struct tbv_qp *tqp = ctx->tqp;
	struct tbv_state *state = tqp->owner;
	struct tbv_ibdev *dev = container_of(tqp->base.device,
					     struct tbv_ibdev, base);
	struct tbv_path *path;
	bool local;
	int ret;

	if (READ_ONCE(tqp->closing)) {
		kfree(ctx->frame);
		tbv_gsi_send_done(ctx, -ECANCELED);
		return;
	}

	local = tbv_dgid_is_local(dev, &ctx->dgid);
	mutex_lock(&state->lock);
	path = tbv_select_gsi_path_locked(tqp, &ctx->dgid, local);
	mutex_unlock(&state->lock);
	if (!path) {
		kfree(ctx->frame);
		tbv_gsi_send_done(ctx, -ENOTCONN);
		return;
	}

	/* tbv_path_send_owned() takes ownership of ctx->frame even on error. */
	ret = tbv_path_send_owned(path, ctx->frame, ctx->packet_len, 0,
				  tbv_gsi_send_done, ctx);
	tbv_release_path_refs(&path, 1);
	if (ret)
		tbv_gsi_send_done(ctx, ret);
}

static int tbv_post_gsi_send(struct tbv_qp *tqp, const struct ib_send_wr *wr)
{
	const struct ib_ud_wr *uwr = ud_wr(wr);
	struct tbv_ah *tah;
	const struct ib_global_route *grh;
	struct tbv_native_data_header hdr = {};
	struct tbv_gsi_send_ctx *ctx = NULL;
	union ib_gid sgid;
	u32 payload_len = 0;
	u32 remote_qkey;
	u32 packet_len;
	u32 offset;
	u8 *frame = NULL;
	int len;
	int ret;
	int i;

	if (!tbv_qp_is_kernel_gsi(tqp))
		return -EOPNOTSUPP;
	if (!tbv_qp_allows_post(tqp))
		return -EINVAL;
	if (!tqp->owner || !tqp->owner->workqueue)
		return -ENODEV;
	if (!uwr->ah || wr->opcode != IB_WR_SEND || (wr->send_flags & IB_SEND_INLINE))
		return -EOPNOTSUPP;
	if (wr->num_sge <= 0 || wr->num_sge > TBV_IBDEV_MAX_SGE)
		return -EINVAL;
	remote_qkey = tbv_gsi_effective_remote_qkey(tqp, uwr->remote_qkey);
	if (uwr->remote_qpn != TBV_GSI_QPN || remote_qkey != IB_QP1_QKEY)
		return -EINVAL;

	tah = container_of(uwr->ah, struct tbv_ah, base);
	if (tah->base.device != tqp->base.device ||
	    !(rdma_ah_get_ah_flags(&tah->attr) & IB_AH_GRH))
		return -EINVAL;

	for (i = 0; i < wr->num_sge; i++) {
		if (!tbv_kernel_dma_sge_ptr(tqp, &wr->sg_list[i]))
			return -EFAULT;
		if (check_add_overflow(payload_len, wr->sg_list[i].length,
				       &payload_len))
			return -EMSGSIZE;
	}
	if (payload_len != sizeof(struct ib_mad))
		return -EMSGSIZE;
	if (check_add_overflow(payload_len, (u32)TBV_GSI_MAD_META_SIZE,
			       &payload_len))
		return -EMSGSIZE;
	if (payload_len > TBV_NATIVE_DATA_MAX_PAYLOAD)
		return -EMSGSIZE;
	packet_len = TBV_NATIVE_DATA_HDR_SIZE + payload_len;

	ret = tbv_gsi_get_sgid(tqp, uwr->ah, &tah->attr, &sgid);
	if (ret)
		return ret;
	grh = rdma_ah_read_grh(&tah->attr);

	if (!tbv_qp_get_live(tqp))
		return -EINVAL;

	/*
	 * ib_send_mad() invokes ib_post_send() while holding its send_queue
	 * spinlock, so GSI posting must not sleep: allocate with GFP_ATOMIC
	 * and defer state->lock path lookup + frame send to state->workqueue.
	 */
	ctx = kzalloc(sizeof(*ctx), GFP_ATOMIC);
	if (!ctx) {
		ret = -ENOMEM;
		goto err_put_qp;
	}
	INIT_WORK(&ctx->work, tbv_gsi_send_work);
	ctx->tqp = tqp;
	ctx->wr_cqe = wr->wr_cqe;

	frame = kmalloc(packet_len, GFP_ATOMIC);
	if (!frame) {
		ret = -ENOMEM;
		goto err_free_ctx;
	}

	hdr.opcode = TBV_NATIVE_DATA_OP_MAD;
	hdr.flags = TBV_NATIVE_DATA_F_LAST;
	hdr.dest_qp = TBV_GSI_QPN;
	hdr.src_qp = TBV_GSI_QPN;
	hdr.length = payload_len;
	hdr.imm_data = sizeof(struct ib_mad);
	len = tbv_native_data_build_header(frame, packet_len, &hdr);
	if (len < 0) {
		ret = len;
		goto err_free_frame;
	}

	tbv_gsi_meta_put(frame + TBV_NATIVE_DATA_HDR_SIZE, &sgid,
			 &grh->dgid, uwr->pkey_index);
	offset = TBV_NATIVE_DATA_HDR_SIZE + TBV_GSI_MAD_META_SIZE;
	for (i = 0; i < wr->num_sge; i++) {
		const struct ib_sge *sge = &wr->sg_list[i];
		const void *src = tbv_kernel_dma_sge_ptr(tqp, sge);

		memcpy(frame + offset, src, sge->length);
		offset += sge->length;
	}

	ctx->frame = frame;
	ctx->packet_len = packet_len;
	ctx->dgid = grh->dgid;
	queue_work(tqp->owner->workqueue, &ctx->work);
	return 0;

err_free_frame:
	kfree(frame);
err_free_ctx:
	kfree(ctx);
err_put_qp:
	tbv_qp_put(tqp);
	return ret;
}

/*
 * Fails posted @send with @status: reported behind the requests before it.
 * False when @send is no longer pending, or was answered (ready) already:
 * then this did not fail it.
 */
static bool tbv_send_fail_posted(struct tbv_send_ctx *send, int status)
{
	LIST_HEAD(complete);
	struct tbv_send_ctx *pos;
	bool set;

	if (!tbv_qp_complete_send_ordered(send->tqp, send->psn, status, false,
					  &complete, NULL, &set))
		return false;
	while (!list_empty(&complete)) {
		pos = list_first_entry(&complete, struct tbv_send_ctx, node);
		list_del_init(&pos->node);
		tbv_send_complete(pos, pos->completion_status);
		tbv_send_ctx_put(pos);
	}
	return set;
}

/*
 * For a routed QP whose link turned exclusive, moved off it or waiting for
 * a link to move to (tbv_ibdev_check_routed_qps()). Until the far end's
 * flag reached this end, the far end may have refused what the QP sent
 * over that link. A QP with an ACK timeout sends that again (its timeout
 * work runs at once after a move). An RC QP without one (IB_QP_TIMEOUT 0
 * or never set, and qp_timeout_ms=0) would wait for its ACK or READ
 * response for good: as for a frame a path reset lost
 * (tbv_qp_reset_loss_status_locked()), its oldest request that left and
 * is not answered fails as retries exhausted (RETRY_EXC_ERR), and that
 * error WC moves the QP to ERR, whose flush takes the rest. Returns true
 * when it failed one; false,
 * doing nothing, for a QP that sends again, a UC QP, one in ERR, reset or
 * closing, one with no request out, or one whose oldest send not answered
 * waits out an RNR NAK: that one was answered, and its RNR timer sends it
 * again on the new link. A later call finds the QP in ERR,
 * or that request done: one at most is failed this way.
 */
static bool tbv_qp_fail_unresent_on_exclusive(struct tbv_qp *tqp)
{
	struct tbv_send_ctx *send = NULL;
	struct tbv_read_ctx *read = NULL;
	struct tbv_sq_entry *e;
	unsigned long flags;
	bool failed = false;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!tbv_qp_resends_after_reset_locked(tqp) &&
	    tbv_qp_reset_loss_status_locked(tqp) == -ETIMEDOUT) {
		/*
		 * The oldest that has left or may have, and is not answered.
		 * Older ones that never left go out on the new link and are
		 * reported first, as their place in posting order has it.
		 */
		list_for_each_entry(e, &tqp->sq_order, node) {
			if (e->done)
				continue;
			if (e->is_read) {
				read = container_of(e, struct tbv_read_ctx,
						    sqe);
				if (!read->dispatched || read->ready) {
					read = NULL;
					continue;
				}
				if (!refcount_inc_not_zero(&read->refs))
					read = NULL;
			} else {
				send = container_of(e, struct tbv_send_ctx,
						    sqe);
				/*
				 * Answered with an RNR NAK: its RNR timer
				 * sends it again on the new link, ACK timeout
				 * or not. Nothing is lost: fail nothing.
				 */
				if (send->rnr_waiting) {
					send = NULL;
					break;
				}
				if (send->ready || send->pace_deferred ||
				    !list_empty(&send->hold_node)) {
					send = NULL;
					continue;
				}
				if (!refcount_inc_not_zero(&send->refs))
					send = NULL;
			}
			break;
		}
	}
	spin_unlock_irqrestore(&tqp->lock, flags);

	if (send) {
		failed = tbv_send_fail_posted(send, -ETIMEDOUT);
		tbv_send_ctx_put(send);
	} else if (read) {
		failed = tbv_qp_unqueue_read(tqp, read);
		if (failed) {
			tbv_read_complete(read, -ETIMEDOUT);
			tbv_read_ctx_put(read);
		}
		tbv_read_ctx_put(read);
	}
	if (failed) {
		atomic64_inc(&tqp->owner->data_wr_timeout);
		pr_info("qp %u: no ACK timeout, so nothing sends again what its link, exclusive now, may have refused; oldest request failed as retries exhausted\n",
			tqp->base.qp_num);
	}
	return failed;
}

static enum ib_wc_opcode tbv_wr_wc_opcode(enum ib_wr_opcode opcode)
{
	switch (opcode) {
	case IB_WR_RDMA_WRITE:
	case IB_WR_RDMA_WRITE_WITH_IMM:
		return IB_WC_RDMA_WRITE;
	case IB_WR_RDMA_READ:
		return IB_WC_RDMA_READ;
	case IB_WR_REG_MR:
		return IB_WC_REG_MR;
	case IB_WR_LOCAL_INV:
		return IB_WC_LOCAL_INV;
	default:
		return IB_WC_SEND;
	}
}

/*
 * A work request posted to a QP in ERR completes as a flush error behind
 * the requests posted before it, as IB has it: ib_drain_sq() moves the QP
 * to ERR, posts a marker and waits for its WC. Nothing is sent and the
 * request's buffers are not looked at. It takes a send queue slot until
 * its WC is reported. A QP in RESET or closing (or a GSI QP) refuses it.
 */
static int tbv_post_send_flushed(struct tbv_qp *tqp,
				 const struct ib_send_wr *wr)
{
	struct tbv_send_ctx *ctx;
	unsigned long flags;
	int ret = 0;

	if (tqp->type == IB_QPT_GSI || READ_ONCE(tqp->state) != IB_QPS_ERR ||
	    !tbv_qp_get_live(tqp))
		return -EINVAL;
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		tbv_qp_put(tqp);
		return -ENOMEM;
	}
	atomic64_inc(&tqp->owner->data_wr_live);
	ctx->tqp = tqp;
	refcount_set(&ctx->refs, 1);
	spin_lock_init(&ctx->lock);
	INIT_LIST_HEAD(&ctx->node);
	INIT_LIST_HEAD(&ctx->retry_node);
	INIT_LIST_HEAD(&ctx->hold_node);
	INIT_LIST_HEAD(&ctx->sqe.node);
	ctx->wr_id = wr->wr_id;
	ctx->wc_opcode = tbv_wr_wc_opcode(wr->opcode);
	ctx->completed = true;
	ctx->sqe.wc.wr_id = wr->wr_id;
	ctx->sqe.wc.status = IB_WC_WR_FLUSH_ERR;
	ctx->sqe.wc.opcode = ctx->wc_opcode;
	ctx->sqe.wc.qp = &tqp->base;
	ctx->sqe.wc.port_num = 1;

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->closing || tqp->state != IB_QPS_ERR) {
		ret = -EINVAL;
	} else if (tqp->sendq_count >= tqp->init_attr.cap.max_send_wr) {
		ret = -ENOMEM;
	} else {
		/* The entry takes the post's reference. */
		tqp->sendq_count++;
		ctx->sq_counted = true;
		ctx->sqe.is_read = false;
		ctx->sqe.done = true;
		ctx->sqe.report = true;
		ctx->sqe.discard = false;
		list_add_tail(&ctx->sqe.node, &tqp->sq_order);
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (ret) {
		tbv_send_ctx_put(ctx);
		return ret;
	}
	atomic64_inc(&tqp->owner->data_wr_flushed_post);
	tbv_qp_sq_release(tqp);
	return 0;
}

static int tbv_post_local_op(struct tbv_qp *tqp, const struct ib_send_wr *wr)
{
	struct tbv_send_ctx *ctx;
	unsigned long flags;
	int ret;

	if (tqp->type != IB_QPT_RC || tbv_dmabuf_verbs_enabled())
		return -EOPNOTSUPP;
	if (!tbv_qp_get_live(tqp))
		return -EINVAL;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		tbv_qp_put(tqp);
		return -ENOMEM;
	}
	atomic64_inc(&tqp->owner->data_wr_live);
	ctx->tqp = tqp;
	refcount_set(&ctx->refs, 1);
	spin_lock_init(&ctx->lock);
	INIT_LIST_HEAD(&ctx->node);
	INIT_LIST_HEAD(&ctx->retry_node);
	INIT_LIST_HEAD(&ctx->hold_node);
	INIT_LIST_HEAD(&ctx->sqe.node);
	ctx->wr_id = wr->wr_id;
	ctx->wc_opcode = tbv_wr_wc_opcode(wr->opcode);
	ctx->signaled = tbv_qp_send_wr_signaled(tqp, wr);
	ctx->completed = true;

	ret = tbv_qp_reserve_sendq(tqp);
	if (ret) {
		tbv_send_ctx_put(ctx);
		return ret;
	}
	ctx->sq_counted = true;

	if (wr->opcode == IB_WR_REG_MR)
		ret = tbv_mr_reg_fast(tqp->owner, tqp->base.pd, reg_wr(wr));
	else
		ret = tbv_mr_local_inv(tqp->owner, tqp->base.pd,
				       wr->ex.invalidate_rkey);
	if (ret) {
		tbv_qp_release_sendq_counted(tqp, &ctx->sq_counted);
		tbv_send_ctx_put(ctx);
		return ret;
	}

	memset(&ctx->sqe.wc, 0, sizeof(ctx->sqe.wc));
	ctx->sqe.wc.wr_id = ctx->wr_id;
	ctx->sqe.wc.status = IB_WC_SUCCESS;
	ctx->sqe.wc.opcode = ctx->wc_opcode;
	ctx->sqe.wc.qp = &tqp->base;
	ctx->sqe.wc.port_num = 1;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!tbv_qp_takes_posts_locked(tqp)) {
		tbv_qp_release_sendq_counted_locked(tqp, &ctx->sq_counted);
		spin_unlock_irqrestore(&tqp->lock, flags);
		tbv_send_ctx_put(ctx);
		return -EINVAL;
	}
	ctx->sqe.is_read = false;
	ctx->sqe.done = true;
	ctx->sqe.report = ctx->signaled;
	ctx->sqe.discard = false;
	list_add_tail(&ctx->sqe.node, &tqp->sq_order);
	spin_unlock_irqrestore(&tqp->lock, flags);

	tbv_qp_sq_release(tqp);
	return 0;
}

static int tbv_post_send_normal(struct tbv_qp *tqp, const struct ib_send_wr *wr)
{
	struct tbv_send_ctx *ctx;
	unsigned long flags;
	bool credit_consumed = false;
	u32 credit_gen = 0;
	bool recv_credit_required;
	bool held;
	bool pace_deferred;
	bool is_send = wr->opcode == IB_WR_SEND ||
		       wr->opcode == IB_WR_SEND_WITH_IMM ||
		       wr->opcode == IB_WR_SEND_WITH_INV;
	bool send_with_imm = wr->opcode == IB_WR_SEND_WITH_IMM;
	bool is_write = wr->opcode == IB_WR_RDMA_WRITE ||
			wr->opcode == IB_WR_RDMA_WRITE_WITH_IMM;
	bool write_with_imm = wr->opcode == IB_WR_RDMA_WRITE_WITH_IMM;
	int ret;

	if (tqp->type == IB_QPT_GSI)
		return tbv_post_gsi_send(tqp, wr);

	if (wr->opcode == IB_WR_REG_MR || wr->opcode == IB_WR_LOCAL_INV)
		return tbv_post_local_op(tqp, wr);

	if (wr->opcode == IB_WR_RDMA_READ && tbv_dmabuf_verbs_enabled())
		return -EOPNOTSUPP;
	if (wr->opcode == IB_WR_RDMA_READ)
		return tbv_post_rdma_read(tqp, wr);

	if (!is_send && !is_write) {
		atomic64_inc(&tqp->owner->data_wr_op_unsupported);
		return -EOPNOTSUPP;
	}
	if ((is_send || is_write) && !tbv_qp_has_dest_qp(tqp))
		return -EINVAL;
	atomic64_inc(&tqp->owner->data_wr_send);
	if (send_with_imm)
		atomic64_inc(&tqp->owner->data_wr_op_send_imm);
	else if (is_send)
		atomic64_inc(&tqp->owner->data_wr_op_send);
	else if (write_with_imm)
		atomic64_inc(&tqp->owner->data_wr_op_write_imm);
	else
		atomic64_inc(&tqp->owner->data_wr_op_write);
	if (!tbv_qp_get_live(tqp))
		return -EINVAL;
	atomic64_inc(&tqp->owner->data_wr_live);

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ret = -ENOMEM;
		goto err_put_qp;
	}
	ctx->tqp = tqp;
	refcount_set(&ctx->refs, 1);
	spin_lock_init(&ctx->lock);
	INIT_LIST_HEAD(&ctx->node);
	INIT_LIST_HEAD(&ctx->retry_node);
	INIT_LIST_HEAD(&ctx->hold_node);
	INIT_LIST_HEAD(&ctx->sqe.node);
	atomic_set(&ctx->tx_pending, 0);

	ret = tbv_prepare_send_segments(tqp, wr, ctx->segs, &ctx->nsegs,
					&ctx->total_len);
	if (ret) {
		atomic64_inc(&tqp->owner->data_wr_copy_error);
		goto err_put_ctx;
	}
	if (tbv_dmabuf_verbs_enabled()) {
		int i;

		for (i = 0; i < ctx->nsegs; i++) {
			if (!ctx->segs[i].mr || !ctx->segs[i].mr->dmabuf)
				continue;
			/* One contiguous GPU output lease; host scatter/gather still
			 * works via ordinary-MR staging in descriptor mode. */
			if (ctx->nsegs != 1 ||
			    (ctx->segs[i].addr - ctx->segs[i].mr->start) % SZ_4K ||
			    ctx->total_len % 32) {
				ret = -EOPNOTSUPP;
				goto err_put_ctx;
			}
		}
	}
	if (is_write) {
		const struct ib_rdma_wr *rwr = rdma_wr(wr);
		u64 remote_end;

		if (check_add_overflow(rwr->remote_addr, (u64)ctx->total_len,
				       &remote_end)) {
			ret = -EINVAL;
			goto err_put_ctx;
		}
	}

	recv_credit_required = is_send || write_with_imm;
	if (recv_credit_required && !tbv_dmabuf_verbs_enabled()) {
		ret = tbv_qp_consume_remote_recv_credit(tqp, &credit_gen);
		if (!ret) {
			credit_consumed = true;
		} else if (ret == -EAGAIN) {
			/*
			 * Native receive credits are an advisory flow-control signal.
			 * They are not reliable enough to be a verbs admission gate:
			 * setup-time credits can legitimately race QP bring-up, and
			 * RC post_send must not fail synchronously just because the
			 * remote credit side-channel has not caught up.
			 *
			 * If the remote really has no receive resource, the receive
			 * side will either buffer within its reorder window or complete
			 * this WR asynchronously with an error ACK.
			 */
			atomic64_inc(&tqp->owner->data_wr_no_recv_credit);
			ret = 0;
		} else {
			goto err_put_ctx;
		}
	}

	ctx->wr_id = wr->wr_id;
	ctx->signaled = tbv_qp_send_wr_signaled(tqp, wr);
	ctx->wc_opcode = is_write ? IB_WC_RDMA_WRITE : IB_WC_SEND;
	ctx->nfrags = tbv_msg_nfrags(ctx->total_len);
	ctx->opcode = send_with_imm ? TBV_NATIVE_DATA_OP_SEND_IMM :
		      is_send ? TBV_NATIVE_DATA_OP_SEND :
		      write_with_imm ? TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM :
				       TBV_NATIVE_DATA_OP_RDMA_WRITE;
	ctx->imm_data = (send_with_imm || write_with_imm) ?
			be32_to_cpu(wr->ex.imm_data) : 0;
	ctx->solicited = !!(wr->send_flags & IB_SEND_SOLICITED);
	ctx->retryable = true;
	ctx->max_retries = tbv_qp_send_max_retries(tqp);
	ctx->max_rnr_retries = tbv_qp_send_max_rnr_retries(tqp);
	ctx->recv_credit_required = recv_credit_required;
	if (is_write) {
		const struct ib_rdma_wr *rwr = rdma_wr(wr);

		ctx->remote_addr = rwr->remote_addr;
		ctx->rkey = rwr->rkey;
	}

	ret = tbv_qp_reserve_sendq(tqp);
	if (ret)
		goto err_put_ctx;
	ctx->sq_counted = true;

	/*
	 * The post's own reference, taken before the send is queued: a flush
	 * may take the queue's reference as soon as tqp->lock drops. One hold
	 * of the lock numbers, queues and holds the send, so the queue stays
	 * in PSN order and a send is held only while it is queued.
	 */
	tbv_send_ctx_get(ctx);
	spin_lock_irqsave(&tqp->lock, flags);
	ret = tbv_qp_queue_send_locked(tqp, ctx);
	held = !ret && tbv_qp_hold_send_locked(tqp, ctx);
	if (!ret && !held && tqp->route_dst)
		tbv_pace_charge_locked(&tqp->pace_inflight, &ctx->pace_charged,
				       ctx->nfrags, &ctx->sent_ns);
	pace_deferred = !ret && held && ctx->pace_deferred;
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (ret) {
		/* Not queued: the post's own reference goes, then the rest. */
		tbv_send_ctx_put(ctx);
		goto err_put_ctx;
	}
	if (held) {
		if (pace_deferred)
			atomic64_inc(&tqp->owner->data_wr_pace_deferred);
		else
			atomic64_inc(&tqp->owner->data_wr_held_for_read);
		atomic64_inc(&tqp->owner->data_tx_accepted);
		tbv_send_ctx_put(ctx);
		return 0;
	}
	ret = tbv_native_send_ctx_post_frames(ctx, TBV_SEND_POST_INITIAL);
	if (ret) {
		/*
		 * No path while its QP waits for a link, or its link is
		 * going away or resetting: the timer resends.
		 */
		bool waits = ret == -ENOTCONN && tbv_qp_post_waits(tqp);

		switch (tbv_qp_unpost_send(tqp, ctx, waits)) {
		case TBV_UNPOST_DONE:
			if (credit_consumed)
				tbv_qp_return_remote_recv_credit(tqp, credit_gen);
			tbv_send_ctx_put(ctx);
			tbv_send_ctx_put(ctx);
			return ret;
		case TBV_UNPOST_FAIL:
			/*
			 * Nothing sends it again: its retries are spent
			 * (RETRY_EXC_ERR). Not a flush error, which only
			 * follows an error WC or a move to ERR.
			 */
			tbv_send_fail_posted(ctx, -ETIMEDOUT);
			break;
		case TBV_UNPOST_POSTED:
			break;
		}
	}
	atomic64_inc(&tqp->owner->data_tx_accepted);
	tbv_send_ctx_put(ctx);
	return 0;
err_put_ctx:
	if (ctx->sq_counted)
		tbv_qp_release_sendq_counted(tqp, &ctx->sq_counted);
	tbv_send_ctx_put(ctx);
	if (credit_consumed)
		tbv_qp_return_remote_recv_credit(tqp, credit_gen);
	return ret;
err_put_qp:
	atomic64_dec(&tqp->owner->data_wr_live);
	tbv_qp_put(tqp);
	return ret;
}

static int tbv_post_send_one(struct tbv_qp *tqp, const struct ib_send_wr *wr)
{
	int ret;

	if (READ_ONCE(tqp->dmabuf_draining))
		return -EINVAL;
	if (!tbv_qp_allows_post(tqp))
		return tbv_post_send_flushed(tqp, wr);
	ret = tbv_post_send_normal(tqp, wr);
	if ((ret == -EINVAL || ret == -ECANCELED) &&
	    READ_ONCE(tqp->state) == IB_QPS_ERR && !READ_ONCE(tqp->closing))
		return tbv_post_send_flushed(tqp, wr);
	return ret;
}

static int tbv_post_send_impl(struct ib_qp *qp, const struct ib_send_wr *wr,
			 const struct ib_send_wr **bad_wr)
{
	struct tbv_qp *tqp = container_of(qp, struct tbv_qp, base);
	const struct ib_send_wr *cur;
	const struct ib_send_wr *next;
	int ret;
	if (tbv_dmabuf_verbs_enabled())
		mutex_lock(&tqp->post_lock);

	/*
	 * Snapshot cur->next before posting cur: once tbv_post_send_one()
	 * publishes the WR, its completion can run on another CPU before
	 * tbv_post_send_one() returns, letting the ULP free or recycle cur
	 * into another chain (e.g. svcrdma's send_ctxt / rw_ctxt pools).
	 */
	for (cur = wr; cur; cur = next) {
		next = cur->next;
		ret = tbv_post_send_one(tqp, cur);
		if (ret) {
			if (bad_wr)
				*bad_wr = cur;
			if (tbv_dmabuf_verbs_enabled())
				mutex_unlock(&tqp->post_lock);
			return ret;
		}
	}

	if (tbv_dmabuf_verbs_enabled())
		mutex_unlock(&tqp->post_lock);
	return 0;
}

static int tbv_post_send(struct ib_qp *qp, const struct ib_send_wr *wr,
			 const struct ib_send_wr **bad_wr)
{
	u64 start = tbv_perf_clock();
	struct tbv_perf_id perf = { .src_qp = qp->qp_num, .tx = true };
	int ret;

	if (start && wr) {
		perf.wr_id = wr->wr_id;
		perf.opcode = wr->opcode;
		if (wr->num_sge == 1 && wr->sg_list)
			perf.bytes = wr->sg_list->length;
	}
	ret = tbv_post_send_impl(qp, wr, bad_wr);
	tbv_perf_span(&perf, "verbs_post_send", start, ret, 0);
	return ret;
}

static int tbv_validate_recv_sge(struct tbv_qp *tqp, const struct ib_sge *sge)
{
	struct tbv_mr *mr;
	u64 mr_end;
	u64 end;
	int ret = 0;

	if (!sge->length)
		return 0;
	if (tbv_qp_accepts_kernel_dma_lkey(tqp, sge->lkey))
		return ib_virt_dma_to_ptr(sge->addr) ? 0 : -EFAULT;
	if (check_add_overflow(sge->addr, (u64)sge->length, &end))
		return -EINVAL;

	mr = tbv_mr_get(tqp->owner, sge->lkey);
	if (!mr)
		return -EINVAL;
	if (mr->base.pd != tqp->base.pd) {
		ret = -EACCES;
		goto err_put;
	}
	if (!(mr->access & IB_ACCESS_LOCAL_WRITE)) {
		ret = -EACCES;
		goto err_put;
	}
	if (check_add_overflow(mr->start, mr->length, &mr_end)) {
		ret = -EINVAL;
		goto err_put;
	}
	if (sge->addr < mr->start || end > mr_end) {
		ret = -EFAULT;
		goto err_put;
	}

	tbv_mr_put(mr);
	return 0;

err_put:
	tbv_mr_put(mr);
	return ret;
}

static int tbv_post_recv_impl(struct ib_qp *qp, const struct ib_recv_wr *wr,
			 const struct ib_recv_wr **bad_wr)
{
	struct tbv_qp *tqp = container_of(qp, struct tbv_qp, base);
	unsigned long flags;
	const struct ib_recv_wr *cur;
	const struct ib_recv_wr *next;
	u32 posted = 0;
	bool flush = false;
	u32 gen = 0;
	int ret;

	/*
	 * Snapshot cur->next before queuing cur: dropping tqp->lock exposes
	 * the WQE to RX immediately, so the ULP may complete and free or
	 * recycle cur before the next loop iteration.
	 */
	for (cur = wr; cur; cur = next) {
		const struct ib_sge *sge = NULL;
		bool in_err = (READ_ONCE(tqp->state) == IB_QPS_ERR);
		bool sge_validated = false;

		next = cur->next;

retry_wr:
		if (!in_err && !sge_validated) {
			if (cur->num_sge > 1) {
				ret = -EINVAL;
				goto err_bad;
			}
			if (cur->num_sge == 1) {
				sge = cur->sg_list;
				if (!sge) {
					ret = -EINVAL;
					goto err_bad;
				}
				ret = tbv_validate_recv_sge(tqp, sge);
				if (ret)
					goto err_bad;
			}
			sge_validated = true;
		}

		spin_lock_irqsave(&tqp->lock, flags);
		if (tqp->closing || tqp->state == IB_QPS_RESET ||
		    (tqp->state == IB_QPS_ERR && tqp->type == IB_QPT_GSI)) {
			spin_unlock_irqrestore(&tqp->lock, flags);
			ret = -EINVAL;
			goto err_bad;
		}
		if (tqp->state != IB_QPS_ERR && !sge_validated) {
			spin_unlock_irqrestore(&tqp->lock, flags);
			in_err = false;
			goto retry_wr;
		}
		if (tqp->recv_count == tqp->recvq_size) {
			spin_unlock_irqrestore(&tqp->lock, flags);
			ret = -ENOMEM;
			goto err_bad;
		}
		/*
		 * In ERR the WQE is queued and flushed behind the ones posted
		 * before it, as IB has it (ib_drain_rq()), by
		 * recv_flush_work.
		 */
		if (tqp->state == IB_QPS_ERR) {
			flush = true;
			gen = tqp->reset_gen;
			sge = NULL;
		}

		tbv_recv_wqe_set_wr(tqp, &tqp->recvq[tqp->recv_tail], cur);
		tqp->recvq[tqp->recv_tail].addr = sge ? sge->addr : 0;
		tqp->recvq[tqp->recv_tail].length = sge ? sge->length : 0;
		tqp->recvq[tqp->recv_tail].lkey = sge ? sge->lkey : 0;
		tqp->recvq[tqp->recv_tail].kernel_dma =
			sge && tbv_qp_accepts_kernel_dma_lkey(tqp, sge->lkey);
		tqp->recv_tail = (tqp->recv_tail + 1) % tqp->recvq_size;
		tqp->recv_count++;
		posted++;
		atomic_inc(&tqp->owner->verbs_recv_wqes);
		spin_unlock_irqrestore(&tqp->lock, flags);
	}

	if (flush)
		goto flush;
	if (posted)
		tbv_qp_advertise_recv_credits(tqp);
	if (posted)
		tbv_dmabuf_recv_posted(tqp);
	if (posted) {
		mutex_lock(&tqp->rx_lock);
		tbv_rx_drain_reorder_locked(tqp->owner, tqp, NULL);
		mutex_unlock(&tqp->rx_lock);
	}
	return 0;

flush:
	/*
	 * The receive half of the ERR flush, in a work item: post_recv
	 * must not sleep. It fails what RX holds before the queue, under
	 * flush_mutex, so the WCs follow posting order whichever flush
	 * runs first.
	 */
	tbv_qp_queue_recv_flush(tqp, gen);
	return 0;

err_bad:
	if (flush && posted)
		tbv_qp_queue_recv_flush(tqp, gen);
	else if (posted)
		tbv_qp_advertise_recv_credits(tqp);
	if (bad_wr)
		*bad_wr = cur;
	return ret;
}

static int tbv_post_recv(struct ib_qp *qp, const struct ib_recv_wr *wr,
			 const struct ib_recv_wr **bad_wr)
{
	u64 start = tbv_perf_clock();
	struct tbv_perf_id perf = { .src_qp = qp->qp_num };
	int ret;

	if (start && wr) {
		perf.wr_id = wr->wr_id;
		if (wr->num_sge == 1 && wr->sg_list)
			perf.bytes = wr->sg_list->length;
	}
	ret = tbv_post_recv_impl(qp, wr, bad_wr);
	tbv_perf_span(&perf, "verbs_post_recv", start, ret, 0);
	return ret;
}

/* Why tbv_qp_pop_recv() took a receive WQE or not. */
enum tbv_recv_pop {
	TBV_RECV_POPPED,
	/* None posted: the sender is told RNR and tries again. */
	TBV_RECV_EMPTY,
	/* The QP is in ERR or closing: the frame is dropped, unanswered. */
	TBV_RECV_QP_ERROR,
};

/*
 * Takes the receive WQE at the head of the queue for a message RX starts
 * to take in. None once the QP is in ERR or closing: an RX handler that
 * passed its state check (tbv_qp_validate_native_endpoint) before the
 * QP went to ERR may get here after the flush. A WQE it took then would
 * be left out of the flush, which fails only what RX held when it ran,
 * and never get a WC; and one posted in ERR, ib_drain_rq()'s marker,
 * would never complete. The caller drops the frame then, as the endpoint
 * check does (tbv_rx_answer_rnr()). The state is set and checked under
 * tqp->lock, so a WQE taken here was taken before the QP went to ERR, by
 * a handler holding rx_lock; the flush takes rx_lock before it flushes
 * the queue, so the handler has completed that WQE, or the flush fails it
 * as the active receive, ahead of the WQEs still queued.
 */
static enum tbv_recv_pop tbv_qp_pop_recv(struct tbv_qp *tqp,
					 struct tbv_recv_wqe *wqe)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->closing || tqp->state == IB_QPS_ERR) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return TBV_RECV_QP_ERROR;
	}
	if (!tqp->recv_count) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return TBV_RECV_EMPTY;
	}

	*wqe = tqp->recvq[tqp->recv_head];
	memset(&tqp->recvq[tqp->recv_head], 0,
	       sizeof(tqp->recvq[tqp->recv_head]));
	tqp->recv_head = (tqp->recv_head + 1) % tqp->recvq_size;
	tqp->recv_count--;
	tqp->recv_popped++;
	if (tqp->recv_credits_advertised)
		tqp->recv_credits_advertised--;
	atomic_dec(&tqp->owner->verbs_recv_wqes);
	spin_unlock_irqrestore(&tqp->lock, flags);
	return TBV_RECV_POPPED;
}

/*
 * A message RX could not start for want of a receive WQE (@pop, from
 * tbv_qp_pop_recv()): whether the caller answers RNR and marks the QP's
 * RNR state, as for an empty queue the peer fills by posting. A QP in ERR
 * or closing drops the frame unanswered, counted as the endpoint check
 * counts one for a QP already in ERR: it advertises no receive credit
 * again, so a sender with rnr_retry 7 (nvme-rdma, iSER), which waits for
 * one with no timer, would stall for good behind an RNR; unanswered, its
 * own retry timer fails the send, as a silent responder in ERR does on IB.
 */
static bool tbv_rx_answer_rnr(struct tbv_state *state, enum tbv_recv_pop pop)
{
	if (pop == TBV_RECV_QP_ERROR) {
		atomic64_inc(&state->data_rx_qp_error);
		return false;
	}
	atomic64_inc(&state->data_rx_rnr);
	return true;
}

/*
 * Under rx_lock, before a SEND or WRITE fragment handler looks at what RX
 * holds: whether the QP is in ERR or closing, and the frame is dropped
 * unanswered, counted as the endpoint check counts one. A handler that
 * passed that check before the QP went to ERR gets here after it. Once
 * fragment 0 was dropped (tbv_rx_answer_rnr()), a later fragment of that
 * message finds no active receive and a nonzero offset, and would answer
 * with an ERROR ACK; a responder in ERR stays silent, as on IB.
 */
static bool tbv_rx_qp_error_locked(struct tbv_state *state,
				   struct tbv_qp *tqp)
{
	unsigned long flags;
	bool error;

	lockdep_assert_held(&tqp->rx_lock);
	spin_lock_irqsave(&tqp->lock, flags);
	error = tqp->closing || tqp->state == IB_QPS_ERR;
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (error)
		atomic64_inc(&state->data_rx_qp_error);
	return error;
}

static int tbv_send_control_frame_on_qp(struct tbv_qp *tqp,
					struct tbv_path *rx_path,
					const void *frame, u32 len)
{
	struct tbv_state *state = tqp->owner;
	struct tbv_path *path;
	int ret;

	mutex_lock(&state->lock);
	path = tbv_select_native_control_path_for_qp_locked(tqp, rx_path);
	mutex_unlock(&state->lock);
	if (!path)
		return -ENOTCONN;

	ret = tbv_path_send(path, frame, len, TBV_PATH_SEND_CONTROL, NULL, NULL);
	tbv_rail_put(path->rail);
	return ret;
}

/*
 * QP control frames are self-identifying by QPN/PSN and do not need to preserve
 * FIFO ordering with unrelated opposite-direction payloads. Prefer the least
 * congested live native rail for the same peer so ACKs do not sit behind a long
 * data FIFO. Some callers (no-local-QP error responses) pass tqp=NULL; for
 * those, the inbound path is the only safe option.
 */
static int tbv_send_control_frame_on_path(struct tbv_qp *tqp,
					  struct tbv_path *rx_path,
					  const void *frame, u32 len)
{
	if (tqp)
		return tbv_send_control_frame_on_qp(tqp, rx_path, frame, len);

	if (rx_path && rx_path->rail && tbv_rail_data_ready(rx_path->rail))
		return tbv_path_send(rx_path, frame, len,
				     TBV_PATH_SEND_CONTROL, NULL, NULL);

	return -ENOTCONN;
}

static int tbv_send_ack_on_path(struct tbv_qp *tqp,
				struct tbv_path *rx_path, u32 dest_qp,
				u32 src_qp, u32 psn, int status,
				bool congested)
{
	struct tbv_native_data_header hdr = {};
	u8 frame[TBV_NATIVE_DATA_HDR_SIZE];
	int len;
	int ret;

	hdr.opcode = TBV_NATIVE_DATA_OP_SEND_ACK;
	if (congested)
		hdr.flags |= TBV_NATIVE_DATA_F_CONGESTED;
	hdr.dest_qp = dest_qp;
	hdr.src_qp = src_qp;
	hdr.psn = psn;
	hdr.imm_data = status;
	tbv_qp_route_header(tqp, &hdr);

	len = tbv_native_data_build_header(frame, sizeof(frame), &hdr);
	if (len < 0)
		return len;

	/*
	 * One ACK, on the path the message arrived on. Copies on every rail
	 * guarded against lost ACKs but caused the losses: control frames take
	 * no data credit, and at high message rates four ACKs per message
	 * overran the peer's RX rings, dropping data frames along with them.
	 */
	ret = tbv_send_control_frame_on_path(tqp, rx_path, frame, len);
	if (tqp && tqp->owner) {
		if (ret)
			atomic64_inc(&tqp->owner->data_tx_ack_send_error);
		else if (status == TBV_NATIVE_SEND_ACK_RNR)
			atomic64_inc(&tqp->owner->data_tx_ack_rnr);
		else if (status == TBV_NATIVE_SEND_ACK_ERROR)
			atomic64_inc(&tqp->owner->data_tx_ack_error);
		else
			atomic64_inc(&tqp->owner->data_tx_ack_ok);
	}
	return ret;
}

static int tbv_send_ack(struct tbv_qp *tqp, u32 dest_qp, u32 src_qp,
			u32 psn, int status)
{
	return tbv_send_ack_on_path(tqp, NULL, dest_qp, src_qp, psn, status,
				    false);
}

static void tbv_count_tx_read_ack(struct tbv_state *state, int status)
{
	switch (status) {
	case TBV_NATIVE_READ_ACK_OK:
		atomic64_inc(&state->data_tx_read_ack_ok);
		break;
	case TBV_NATIVE_READ_ACK_RETRY:
		atomic64_inc(&state->data_tx_read_ack_retry);
		break;
	default:
		atomic64_inc(&state->data_tx_read_ack_error);
		break;
	}
}

static void tbv_count_rx_read_ack(struct tbv_state *state, u32 status)
{
	switch (status) {
	case TBV_NATIVE_READ_ACK_OK:
		atomic64_inc(&state->data_rx_read_ack_ok);
		break;
	case TBV_NATIVE_READ_ACK_RETRY:
		atomic64_inc(&state->data_rx_read_ack_retry);
		break;
	default:
		atomic64_inc(&state->data_rx_read_ack_error);
		break;
	}
}

static int tbv_send_read_ack_on_path(struct tbv_qp *tqp,
				     struct tbv_path *rx_path, u32 dest_qp,
				     u32 src_qp, u32 psn, int status,
				     bool congested)
{
	struct tbv_native_data_header hdr = {};
	u8 frame[TBV_NATIVE_DATA_HDR_SIZE];
	int len;
	int ret;

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_ACK;
	if (congested)
		hdr.flags |= TBV_NATIVE_DATA_F_CONGESTED;
	hdr.dest_qp = dest_qp;
	hdr.src_qp = src_qp;
	hdr.psn = psn;
	hdr.imm_data = status;
	tbv_qp_route_header(tqp, &hdr);

	len = tbv_native_data_build_header(frame, sizeof(frame), &hdr);
	if (len < 0)
		goto err_count;

	ret = tbv_send_control_frame_on_path(tqp, rx_path, frame, len);
	if (!ret) {
		tbv_count_tx_read_ack(tqp->owner, status);
		return 0;
	}

err_count:
	if (tqp && tqp->owner)
		atomic64_inc(&tqp->owner->data_tx_read_ack_error);
	return len < 0 ? len : ret;
}

static int tbv_send_read_status_on_path(struct tbv_qp *tqp,
					struct tbv_path *rx_path,
					u32 dest_qp, u32 src_qp, u32 psn,
					u32 total_len, int status)
{
	struct tbv_native_data_header hdr = {};
	u8 frame[TBV_NATIVE_DATA_HDR_SIZE];
	int len;
	int ret;

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_RESP;
	hdr.flags = TBV_NATIVE_DATA_F_LAST;
	hdr.dest_qp = dest_qp;
	hdr.src_qp = src_qp;
	hdr.psn = psn;
	hdr.imm_data = total_len;
	hdr.rkey = status ? 1 : 0;
	tbv_qp_route_header(tqp, &hdr);

	len = tbv_native_data_build_header(frame, sizeof(frame), &hdr);
	if (len < 0)
		goto err_count;

	ret = tbv_send_control_frame_on_path(tqp, rx_path, frame, len);
	if (!ret)
		return 0;

err_count:
	if (tqp && tqp->owner)
		atomic64_inc(&tqp->owner->data_rx_read_req_resp_error);
	return len < 0 ? len : ret;
}

static int tbv_send_recv_credit(struct tbv_qp *tqp, u32 dest_qp,
				u32 src_qp, u32 credits)
{
	struct tbv_native_data_header hdr = {};
	u8 frame[TBV_NATIVE_DATA_HDR_SIZE];
	int len;

	if (!credits)
		return 0;

	hdr.opcode = TBV_NATIVE_DATA_OP_RECV_CREDIT;
	hdr.dest_qp = dest_qp;
	hdr.src_qp = src_qp;
	hdr.imm_data = credits;
	tbv_qp_route_header(tqp, &hdr);

	len = tbv_native_data_build_header(frame, sizeof(frame), &hdr);
	if (len < 0)
		return len;

	/* Recv-credit is endpoint-scoped, so the control scheduler may use any
	 * live native rail for this peer.
	 */
	return tbv_send_control_frame_on_qp(tqp, NULL, frame, len);
}

static void tbv_qp_advertise_recv_credits(struct tbv_qp *tqp)
{
	unsigned long flags;
	u32 credits;
	u32 dest_qp;
	int ret;
	if (tbv_dmabuf_verbs_enabled())
		return; /* PREPARE observes the receive queue directly. */

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->closing || !tqp->dest_qp_known ||
	    tqp->recv_count <= tqp->recv_credits_advertised) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		return;
	}
	credits = tqp->recv_count - tqp->recv_credits_advertised;
	tqp->recv_credits_advertised += credits;
	dest_qp = tqp->attr.dest_qp_num;
	spin_unlock_irqrestore(&tqp->lock, flags);

	ret = tbv_send_recv_credit(tqp, dest_qp, tqp->base.qp_num, credits);
	if (!ret)
		return;

	atomic64_inc(&tqp->owner->data_rx_credit_send_error);

	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->recv_credits_advertised >= credits)
		tqp->recv_credits_advertised -= credits;
	else
		tqp->recv_credits_advertised = 0;
	spin_unlock_irqrestore(&tqp->lock, flags);
}

static bool tbv_qp_try_consume_remote_recv_credit(struct tbv_qp *tqp,
						  int *ret, u32 *gen)
{
	unsigned long flags;
	bool done = false;

	spin_lock_irqsave(&tqp->lock, flags);
	*gen = tqp->reset_gen;
	if (tqp->closing || tqp->state == IB_QPS_ERR) {
		*ret = -ECANCELED;
		done = true;
	} else if (tqp->remote_recv_credits) {
		tqp->remote_recv_credits--;
		*ret = 0;
		done = true;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);

	return done;
}

/* *@gen: the reset generation the credit was taken in. */
static int tbv_qp_consume_remote_recv_credit(struct tbv_qp *tqp, u32 *gen)
{
	int ret = -EAGAIN;

	if (tbv_qp_try_consume_remote_recv_credit(tqp, &ret, gen))
		return ret;
	return -EAGAIN;
}

/*
 * Gives back a credit taken in reset generation @gen: not to a QP reset
 * since, whose credits are the new peer's.
 */
static void tbv_qp_return_remote_recv_credit(struct tbv_qp *tqp, u32 gen)
{
	unsigned long flags;

	spin_lock_irqsave(&tqp->lock, flags);
	if (!tqp->closing && tqp->state != IB_QPS_ERR &&
	    gen == tqp->reset_gen)
		tqp->remote_recv_credits++;
	spin_unlock_irqrestore(&tqp->lock, flags);
	wake_up_all(&tqp->credit_wait);
}

static int tbv_copy_to_read_segments(struct tbv_read_ctx *read, u32 offset,
				     const void *payload, u32 len)
{
	u32 skipped = 0;
	u32 copied = 0;
	int i;

	if (!len)
		return 0;

	for (i = 0; i < read->nsegs; i++) {
		struct tbv_read_segment *seg = &read->segs[i];
		u32 seg_off = 0;
		u32 chunk;
		int ret;

		if (offset >= skipped + seg->length) {
			skipped += seg->length;
			continue;
		}
		if (offset > skipped)
			seg_off = offset - skipped;

		chunk = min_t(u32, seg->length - seg_off, len - copied);
		if (!seg->mr) {
			void *dst = ib_virt_dma_to_ptr(seg->addr + seg_off);

			if (!dst)
				return -EFAULT;
			memcpy(dst, (const u8 *)payload + copied, chunk);
			ret = 0;
		} else {
			ret = tbv_umem_copy_to(seg->mr, seg->addr + seg_off,
					       (const u8 *)payload + copied,
					       chunk);
		}
		if (ret)
			return ret;

		copied += chunk;
		if (copied == len)
			return 0;
		skipped += seg->length;
	}

	return -EFAULT;
}

static struct tbv_rx_reorder_frag *
tbv_read_resp_find_frag_locked(struct tbv_read_ctx *read, u32 offset)
{
	struct tbv_rx_reorder_frag *frag;

	lockdep_assert_held(&read->data_lock);

	list_for_each_entry(frag, &read->resp_frags, node) {
		if (frag->offset == offset)
			return frag;
	}

	return NULL;
}

static int tbv_read_resp_store_frag_locked(struct tbv_read_ctx *read,
					   u32 offset, const void *payload,
					   u32 len)
{
	struct tbv_rx_reorder_frag *frag;
	struct tbv_rx_reorder_frag *pos;
	u32 new_bytes;

	lockdep_assert_held(&read->data_lock);

	frag = tbv_read_resp_find_frag_locked(read, offset);
	if (frag) {
		if (frag->len != len ||
		    (len && memcmp(frag->data, payload, len)))
			return -EIO;
		return 0;
	}

	if (check_add_overflow(read->resp_buffered_bytes, len, &new_bytes) ||
	    new_bytes > read->total_len)
		return -ENOSPC;

	frag = kmalloc(struct_size(frag, data, len), GFP_ATOMIC);
	if (!frag)
		return -ENOMEM;
	INIT_LIST_HEAD(&frag->node);
	frag->offset = offset;
	frag->len = len;
	if (len)
		memcpy(frag->data, payload, len);

	list_for_each_entry(pos, &read->resp_frags, node) {
		if (offset < pos->offset) {
			list_add_tail(&frag->node, &pos->node);
			read->resp_buffered_bytes = new_bytes;
			return 0;
		}
	}
	list_add_tail(&frag->node, &read->resp_frags);
	read->resp_buffered_bytes = new_bytes;
	return 0;
}

static int tbv_read_resp_drain_frags_locked(struct tbv_read_ctx *read)
{
	struct tbv_rx_reorder_frag *frag;
	int ret;

	lockdep_assert_held(&read->data_lock);

	for (;;) {
		frag = tbv_read_resp_find_frag_locked(read, read->received);
		if (!frag)
			return 0;

		ret = tbv_copy_to_read_segments(read, frag->offset, frag->data,
						frag->len);
		if (ret)
			return ret;
		read->received = frag->offset + frag->len;
		if (read->resp_buffered_bytes >= frag->len)
			read->resp_buffered_bytes -= frag->len;
		else
			read->resp_buffered_bytes = 0;
		list_del(&frag->node);
		kfree(frag);
	}
}

static int tbv_rx_copy_to_wqe(struct tbv_state *state,
			      const struct tbv_recv_wqe *wqe, u32 offset,
			      const void *payload, u32 len, u32 *delivered)
{
	struct tbv_mr *mr;
	u32 copy_len = 0;
	int ret;

	if (offset < wqe->length)
		copy_len = min_t(u32, len, wqe->length - offset);
	if (!copy_len)
		return 0;

	if (wqe->kernel_dma) {
		void *dst = ib_virt_dma_to_ptr(wqe->addr + offset);

		if (!dst) {
			atomic64_inc(&state->data_rx_copy_error);
			return -EFAULT;
		}
		memcpy(dst, payload, copy_len);
		*delivered += copy_len;
		return 0;
	}

	mr = tbv_mr_get(state, wqe->lkey);
	if (!mr) {
		atomic64_inc(&state->data_rx_copy_error);
		return -EINVAL;
	}

	ret = tbv_umem_copy_to(mr, wqe->addr + offset, payload, copy_len);
	tbv_mr_put(mr);
	if (ret) {
		atomic64_inc(&state->data_rx_copy_error);
		return ret;
	}

	*delivered += copy_len;
	return 0;
}

static void tbv_rx_reorder_free_msg(struct tbv_rx_reorder_msg *msg)
{
	struct tbv_rx_reorder_frag *frag;
	struct tbv_rx_reorder_frag *tmp;

	if (!msg)
		return;
	list_for_each_entry_safe(frag, tmp, &msg->frags, node) {
		list_del(&frag->node);
		kfree(frag);
	}
	kfree(msg);
}

static void tbv_qp_flush_reorder(struct tbv_qp *tqp)
{
	struct tbv_rx_reorder_msg *msg;
	struct tbv_rx_reorder_msg *tmp;
	u32 discarded = 0;

	list_for_each_entry_safe(msg, tmp, &tqp->rx_reorder, node) {
		pr_warn_ratelimited("native RX reorder discarded qpn=0x%x expected_psn=%u psn=%u kind=%u complete=%u received=%u frags=%u/%u bytes=%u\n",
				    tqp->base.qp_num, tqp->rx_expected_psn,
				    msg->psn, msg->kind, msg->complete,
				    msg->received, msg->frags_received,
				    msg->frag_count, msg->buffered_bytes);
		list_del(&msg->node);
		hash_del(&msg->hnode);
		tbv_rx_reorder_free_msg(msg);
		discarded++;
	}
	tqp->rx_reorder_count = 0;
	tqp->rx_reorder_bytes = 0;
	if (discarded && tqp->owner)
		atomic64_add(discarded, &tqp->owner->data_rx_pending_discarded);
}

static void tbv_qp_flush_active_rx(struct tbv_qp *tqp)
{
	u32 discarded = 0;

	if (tqp->rx_msg.active) {
		pr_warn_ratelimited("native RX active SEND discarded qpn=0x%x expected_psn=%u psn=%u src_qp=0x%x received=%u total=%u frags=%u/%u\n",
				    tqp->base.qp_num, tqp->rx_expected_psn,
				    tqp->rx_msg.psn, tqp->rx_msg.src_qp,
				    tqp->rx_msg.received, tqp->rx_msg.total_len,
				    tqp->rx_msg.frags_received,
				    tqp->rx_msg.frag_count);
		memset(&tqp->rx_msg, 0, sizeof(tqp->rx_msg));
		discarded++;
	}
	if (tqp->rx_write.active) {
		pr_warn_ratelimited("native RX active WRITE discarded qpn=0x%x expected_psn=%u psn=%u src_qp=0x%x received=%u base=0x%llx with_imm=%u\n",
				    tqp->base.qp_num, tqp->rx_expected_psn,
				    tqp->rx_write.psn, tqp->rx_write.src_qp,
				    tqp->rx_write.received,
				    tqp->rx_write.remote_addr,
				    tqp->rx_write.with_imm);
		memset(&tqp->rx_write, 0, sizeof(tqp->rx_write));
		discarded++;
	}
	if (discarded && tqp->owner)
		atomic64_add(discarded, &tqp->owner->data_rx_pending_discarded);
}

static struct tbv_rx_reorder_msg *
tbv_rx_reorder_find(struct tbv_qp *tqp, u32 psn)
{
	struct tbv_rx_reorder_msg *msg;

	hash_for_each_possible(tqp->rx_reorder_hash, msg, hnode, psn) {
		if (msg->psn == psn)
			return msg;
	}

	return NULL;
}

static bool tbv_rx_fragment_shape_max(u32 total_len, u32 max_payload,
				      u32 offset, u32 len, bool last,
				      u32 *frag_idx, u32 *frag_count)
{
	return !tbv_native_data_fragment_shape(total_len, max_payload,
					       TBV_RX_REORDER_MAX_FRAGS,
					       offset, len, last, frag_idx,
					       frag_count);
}

static bool tbv_rx_fragment_shape(u32 total_len, u32 offset, u32 len,
				  bool last, u32 *frag_idx, u32 *frag_count)
{
	return tbv_rx_fragment_shape_max(total_len, TBV_NATIVE_DATA_MAX_PAYLOAD,
					 offset, len, last, frag_idx,
					 frag_count);
}

static bool tbv_rx_write_fragment_shape(u32 total_len, u32 offset, u32 len,
					bool last, u32 *frag_idx,
					u32 *frag_count)
{
	if (tbv_rx_fragment_shape(total_len, offset, len, last, frag_idx,
				  frag_count))
		return true;

	return tbv_rx_fragment_shape_max(total_len, TBV_NATIVE_DATA_FRAME_SIZE,
					 offset, len, last, frag_idx,
					 frag_count);
}

static void tbv_rx_reorder_link_msg_locked(struct tbv_qp *tqp,
					   struct tbv_rx_reorder_msg *msg)
{
	lockdep_assert_held(&tqp->rx_lock);

	list_add_tail(&msg->node, &tqp->rx_reorder);
	hash_add(tqp->rx_reorder_hash, &msg->hnode, msg->psn);
	tqp->rx_reorder_count++;
}

static void tbv_rx_reorder_unlink_msg_locked(struct tbv_qp *tqp,
					     struct tbv_rx_reorder_msg *msg)
{
	lockdep_assert_held(&tqp->rx_lock);

	list_del(&msg->node);
	hash_del(&msg->hnode);
	tqp->rx_reorder_count--;
	if (tqp->rx_reorder_bytes >= msg->buffered_bytes)
		tqp->rx_reorder_bytes -= msg->buffered_bytes;
	else
		tqp->rx_reorder_bytes = 0;
}

static int tbv_rx_reorder_store_fragment_locked(struct tbv_qp *tqp,
						struct tbv_rx_reorder_msg *msg,
						u32 offset, const void *payload,
						u32 len)
{
	struct tbv_rx_reorder_frag *frag;
	u32 new_bytes;

	lockdep_assert_held(&tqp->rx_lock);

	if (!len)
		return 0;

	if (check_add_overflow(tqp->rx_reorder_bytes, len, &new_bytes) ||
	    new_bytes > TBV_RX_REORDER_MAX_BYTES)
		return -ENOSPC;

	frag = kmalloc(struct_size(frag, data, len), GFP_KERNEL);
	if (!frag)
		return -ENOMEM;

	INIT_LIST_HEAD(&frag->node);
	frag->offset = offset;
	frag->len = len;
	memcpy(frag->data, payload, len);
	list_add_tail(&frag->node, &msg->frags);

	msg->buffered_bytes += len;
	tqp->rx_reorder_bytes = new_bytes;
	return 0;
}

static bool tbv_rx_reorder_fragment_matches_locked(
	const struct tbv_rx_reorder_msg *msg, u32 offset, const void *payload,
	u32 len)
{
	struct tbv_rx_reorder_frag *frag;

	if (!len)
		return true;

	list_for_each_entry(frag, &msg->frags, node) {
		if (frag->offset != offset)
			continue;
		return frag->len == len && !memcmp(frag->data, payload, len);
	}

	return false;
}

static void tbv_rx_record_send_error(struct tbv_state *state,
				     const char *source, struct tbv_qp *tqp,
				     u32 src_qp, u32 psn, int status,
				     bool cq_error, u32 total_len, u32 wqe_len,
				     u32 received, u32 delivered,
				     u32 last_offset, u32 last_len)
{
	if (cq_error)
		atomic64_inc(&state->data_rx_send_cq_error);

	switch (status) {
	case IB_WC_SUCCESS:
		break;
	case IB_WC_LOC_LEN_ERR:
		atomic64_inc(&state->data_rx_send_len_error);
		break;
	case IB_WC_LOC_PROT_ERR:
		atomic64_inc(&state->data_rx_send_prot_error);
		break;
	default:
		atomic64_inc(&state->data_rx_send_prot_error);
		break;
	}

	pr_warn_ratelimited("native SEND %s error qpn=0x%x src_qp=0x%x psn=%u status=%d cq_error=%d total=%u wqe_len=%u received=%u delivered=%u last_offset=%u last_len=%u\n",
			    source, tqp->base.qp_num, src_qp, psn & TBV_PSN_MASK,
			    status, cq_error, total_len, wqe_len, received,
			    delivered, last_offset, last_len);
}

static void tbv_rx_send_error_ack(struct tbv_state *state, struct tbv_qp *tqp,
				  struct tbv_path *rx_path,
				  const struct tbv_native_data_header *hdr,
				  u32 psn, const char *reason, bool sequence)
{
	if (sequence)
		atomic64_inc(&state->data_rx_send_sequence_error);
	else
		atomic64_inc(&state->data_rx_send_bad_fragment);

	pr_warn_ratelimited("native SEND %s qpn=0x%x src_qp=0x%x psn=%u opcode=%u total=%u offset=%llu len=%u flags=0x%x expected_psn=%u\n",
			    reason, tqp->base.qp_num, hdr->src_qp,
			    psn & TBV_PSN_MASK, hdr->opcode, hdr->imm_data,
			    hdr->remote_addr, hdr->length, hdr->flags,
			    tqp->rx_expected_psn);
	tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp, psn,
			     TBV_NATIVE_SEND_ACK_ERROR,
			     !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED));
}

static void tbv_rx_finish_send(struct tbv_state *state, struct tbv_qp *tqp,
			       struct tbv_path *rx_path)
{
	struct tbv_rx_message *msg = &tqp->rx_msg;
	struct tbv_cq *recv_cq = container_of(tqp->base.recv_cq,
					      struct tbv_cq, base);
	struct ib_wc wc = {};
	u32 src_qp = msg->src_qp;
	u32 psn = msg->psn;
	int ack_status = msg->status == IB_WC_SUCCESS ?
			 TBV_NATIVE_SEND_ACK_OK : TBV_NATIVE_SEND_ACK_ERROR;
	bool congested = msg->congested;
	bool cq_error = false;

	tbv_wc_set_recv_wr(&wc, &msg->wqe);
	wc.status = msg->status;
	wc.opcode = IB_WC_RECV;
	wc.qp = &tqp->base;
	wc.byte_len = msg->delivered;
	wc.src_qp = msg->src_qp;
	wc.pkey_index = 0;
	wc.port_num = 1;
	if (msg->with_imm) {
		wc.wc_flags = IB_WC_WITH_IMM;
		wc.ex.imm_data = cpu_to_be32(msg->imm_data);
	}
	if (tbv_cq_push(recv_cq, &wc)) {
		ack_status = TBV_NATIVE_SEND_ACK_ERROR;
		cq_error = true;
	}

	if (msg->status != IB_WC_SUCCESS || cq_error)
		tbv_rx_record_send_error(state, "completion", tqp, src_qp, psn,
					 msg->status, cq_error, msg->total_len,
					 msg->wqe.length, msg->received,
					 msg->delivered, msg->last_offset,
					 msg->last_len);

	memset(msg, 0, sizeof(*msg));
	tqp->rx_expected_psn = tbv_psn_next(psn);
	tbv_qp_ack_history_store_locked(tqp, psn, ack_status, congested);
	tbv_send_ack_on_path(tqp, rx_path, src_qp, tqp->base.qp_num, psn,
			     ack_status, congested);
}

static void tbv_rx_note_active_path(struct tbv_rx_message *msg,
				    struct tbv_path *rx_path, u32 offset,
				    u32 len)
{
	u32 rail_id = 0;
	u64 route = 0;
	u32 path_id = 0;

	if (rx_path && rx_path->rail) {
		rail_id = rx_path->rail->rail_id;
		route = rx_path->rail->key.route;
		path_id = rx_path->rail->key.path_id;
	}

	if (!msg->received) {
		msg->first_rail_id = rail_id;
		msg->first_route = route;
		msg->first_path_id = path_id;
	}

	msg->last_rail_id = rail_id;
	msg->last_route = route;
	msg->last_path_id = path_id;
	msg->last_offset = offset;
	msg->last_len = len;
}

static void tbv_rx_fail_active_send(struct tbv_state *state, struct tbv_qp *tqp,
				    struct tbv_path *rx_path,
				    enum ib_wc_status status)
{
	if (!tqp->rx_msg.active)
		return;
	tqp->rx_msg.status = status;
	tbv_rx_finish_send(state, tqp, rx_path);
}

/* Flushes the receive queue, unless the QP was reset since @gen. */
static void tbv_qp_flush_recv_wqes(struct tbv_qp *tqp, u32 gen)
{
	struct tbv_cq *recv_cq;

	if (!tqp->base.recv_cq)
		return;

	recv_cq = container_of(tqp->base.recv_cq, struct tbv_cq, base);
	for (;;) {
		struct tbv_recv_wqe wqe;
		struct ib_wc wc = {};
		unsigned long flags;

		spin_lock_irqsave(&tqp->lock, flags);
		if (!tqp->recv_count || !tqp->recvq ||
		    gen != tqp->reset_gen) {
			spin_unlock_irqrestore(&tqp->lock, flags);
			return;
		}

		wqe = tqp->recvq[tqp->recv_head];
		memset(&tqp->recvq[tqp->recv_head], 0,
		       sizeof(tqp->recvq[tqp->recv_head]));
		tqp->recv_head = (tqp->recv_head + 1) % tqp->recvq_size;
		tqp->recv_count--;
		tqp->recv_popped++;
		if (tqp->recv_credits_advertised)
			tqp->recv_credits_advertised--;
		if (tqp->owner)
			atomic_dec(&tqp->owner->verbs_recv_wqes);
		spin_unlock_irqrestore(&tqp->lock, flags);

		tbv_wc_set_recv_wr(&wc, &wqe);
		wc.status = IB_WC_WR_FLUSH_ERR;
		wc.opcode = IB_WC_RECV;
		wc.qp = &tqp->base;
		wc.port_num = 1;
		tbv_cq_push(recv_cq, &wc);
	}
}

/*
 * Takes every SEND, WRITE and READ still queued and finishes it as
 * flushed, and drops the READ responses owed to the peer. Each request is
 * reported in posting order, or not at all if the QP was reset.
 */
static void tbv_qp_flush_sq(struct tbv_qp *tqp)
{
	LIST_HEAD(flush);

	if (tbv_dmabuf_verbs_enabled())
		mutex_lock(&tqp->ack_lock);
	tbv_qp_flush_sends(tqp, &flush);
	while (!list_empty(&flush)) {
		struct tbv_send_ctx *send =
			list_first_entry(&flush, struct tbv_send_ctx, node);
		int status = send->completion_status;

		list_del_init(&send->node);
		tbv_cancel_send_ctx_packets(send);
		tbv_send_complete(send, status);
		tbv_send_ctx_put(send);
	}
	if (tbv_dmabuf_verbs_enabled())
		mutex_unlock(&tqp->ack_lock);

	tbv_qp_flush_reads(tqp, &flush);
	while (!list_empty(&flush)) {
		struct tbv_read_ctx *read =
			list_first_entry(&flush, struct tbv_read_ctx, node);

		list_del_init(&read->node);
		tbv_cancel_read_ctx_packets(read);
		tbv_read_complete(read, -ECANCELED);
		tbv_read_ctx_put(read);
	}

	tbv_qp_cancel_read_resps(tqp, &flush);
	while (!list_empty(&flush)) {
		struct tbv_read_resp_ctx *ctx =
			list_first_entry(&flush, struct tbv_read_resp_ctx, node);

		list_del_init(&ctx->node);
		tbv_read_resp_ctx_put(ctx);
	}
}

/*
 * The receive half of the flush of a QP in ERR, for reset generation
 * @gen, under flush_mutex: first, under rx_lock, the receive RX was
 * taking (a SEND's, or a WRITE with immediate's) and the messages it held
 * out of order; then the receive queue. That is posting order: RX took
 * its WQE off the head of the queue, and takes none in ERR
 * (tbv_qp_pop_recv). Nothing for a QP reset since @gen.
 */
static void tbv_qp_flush_recv_half(struct tbv_qp *tqp, u32 gen)
{
	lockdep_assert_held(&tqp->flush_mutex);

	mutex_lock(&tqp->rx_lock);
	if (gen == tbv_qp_reset_gen(tqp)) {
		tbv_rx_fail_active_send(tqp->owner, tqp, NULL,
					IB_WC_WR_FLUSH_ERR);
		tbv_rx_fail_active_write_locked(tqp->owner, tqp, NULL,
						    IB_WC_WR_FLUSH_ERR);
		tbv_qp_flush_reorder(tqp);
	}
	mutex_unlock(&tqp->rx_lock);

	tbv_qp_flush_recv_wqes(tqp, gen);
}

/*
 * Flushes a QP moved to ERR in reset generation @gen. Under flush_mutex,
 * so a reset waits for it (tbv_qp_reset_finish); a flush whose QP was
 * reset since does nothing more, and none flushes what the QP received or
 * was given after the reset.
 */
static void tbv_qp_flush_error(struct tbv_qp *tqp, u32 gen)
{
	mutex_lock(&tqp->flush_mutex);
	if (gen != tbv_qp_reset_gen(tqp))
		goto out;
	tbv_dmabuf_cancel_recv(tqp);
	wake_up_all(&tqp->credit_wait);
	tbv_qp_flush_sq(tqp);
	tbv_qp_flush_recv_half(tqp, gen);
out:
	mutex_unlock(&tqp->flush_mutex);
}

/*
 * Flushes receive WQEs posted in ERR (tbv_qp_queue_recv_flush): the
 * receive half of the ERR flush, as tbv_qp_flush_error does it, so
 * whichever of the two runs first reports in posting order. A DMA-BUF
 * receive armed before ERR ends first there too.
 */
static void tbv_qp_recv_flush_work(struct work_struct *work)
{
	struct tbv_qp *tqp = container_of(work, struct tbv_qp,
					  recv_flush_work);
	unsigned long flags;
	u32 gen;

	spin_lock_irqsave(&tqp->lock, flags);
	gen = tqp->recv_flush_gen;
	spin_unlock_irqrestore(&tqp->lock, flags);
	mutex_lock(&tqp->flush_mutex);
	if (gen == tbv_qp_reset_gen(tqp)) {
		tbv_dmabuf_cancel_recv(tqp);
		tbv_qp_flush_recv_half(tqp, gen);
	}
	mutex_unlock(&tqp->flush_mutex);
	tbv_qp_put(tqp);
}

/*
 * The rest of a move to RESET, after tbv_qp_reset_locked and outside
 * the lock. An error work or receive flush work queued before the reset
 * is cancelled, and a flush to ERR still running is waited for
 * (flush_mutex): none moves or flushes the QP once it may be used again,
 * for what was before the reset.
 * A DMA-BUF receive armed before the reset is canceled (its finish sees
 * the new generation and reports nothing). Then the send queue is
 * emptied without WCs (tbv_qp_sq_discard_locked), and RX drops, also
 * without WCs, the message it was taking, the out-of-order ones it held,
 * the ACKs it remembered for duplicates and those it sent them again
 * (reack): none belongs to the QP used again.
 * @reset_gen is the generation this reset started. A newer reset (another
 * modify_qp at once, a caller's error) runs all of this itself, after it
 * started its generation, and the QP may be in use again in it by now:
 * the flushes and the wipe are left to that reset then, and checked again
 * under rx_lock, as a reset can start while they run.
 */
static void tbv_qp_reset_finish(struct tbv_qp *tqp, u32 reset_gen)
{
	bool error_canceled = cancel_work_sync(&tqp->error_work);
	bool flush_canceled = cancel_work_sync(&tqp->recv_flush_work);
	bool requeue_error;
	bool requeue_flush;
	unsigned long flags;
	u32 gen;

	wake_up_all(&tqp->credit_wait);
	mutex_lock(&tqp->flush_mutex);
	if (reset_gen == tbv_qp_reset_gen(tqp)) {
		/* A DMA-BUF receive armed before the reset ends (no WC). */
		tbv_dmabuf_cancel_recv(tqp);
		tbv_qp_flush_sq(tqp);

		mutex_lock(&tqp->rx_lock);
		if (reset_gen == tbv_qp_reset_gen(tqp)) {
			tbv_qp_flush_active_rx(tqp);
			tbv_qp_flush_reorder(tqp);
			memset(tqp->ack_history, 0, sizeof(tqp->ack_history));
			memset(tqp->reack, 0, sizeof(tqp->reack));
			tqp->rx_rnr_active = false;
		}
		mutex_unlock(&tqp->rx_lock);
	}
	mutex_unlock(&tqp->flush_mutex);

	/*
	 * A work canceled above may have been shared by the generation
	 * after the reset: another modify_qp moved the QP on to ERR
	 * meanwhile (a caller's error, two at once), and a receive posted
	 * then, or an error decided then, found it still queued. Queued
	 * again for that generation, it is not lost (ib_drain_rq()'s marker
	 * would never complete).
	 */
	spin_lock_irqsave(&tqp->lock, flags);
	gen = tqp->reset_gen;
	requeue_error = error_canceled && tqp->error_gen == gen;
	requeue_flush = flush_canceled && tqp->recv_flush_gen == gen &&
			tqp->state == IB_QPS_ERR;
	spin_unlock_irqrestore(&tqp->lock, flags);
	if (requeue_error)
		tbv_qp_queue_error_gen(tqp, gen);
	if (requeue_flush)
		tbv_qp_queue_recv_flush(tqp, gen);
	if (error_canceled)
		tbv_qp_put(tqp);
	if (flush_canceled)
		tbv_qp_put(tqp);
}

static bool tbv_rx_deliver_reorder_msg_locked(struct tbv_state *state,
					      struct tbv_qp *tqp,
					      struct tbv_path *rx_path,
					      struct tbv_rx_reorder_msg *msg)
{
	struct tbv_rx_reorder_frag *frag;

	struct tbv_cq *recv_cq = container_of(tqp->base.recv_cq,
					      struct tbv_cq, base);
	struct tbv_recv_wqe wqe;
	struct ib_wc wc = {};
	enum tbv_recv_pop pop;
	u32 delivered = 0;
	int ack_status = 0;
	int status;
	bool congested = msg->congested;
	bool cq_error = false;

	lockdep_assert_held(&tqp->rx_lock);

	/* In ERR the message stays held, for the flush or a reset to free. */
	pop = tbv_qp_pop_recv(tqp, &wqe);
	if (pop != TBV_RECV_POPPED) {
		if (tbv_rx_answer_rnr(state, pop))
			tbv_send_ack_on_path(tqp, rx_path, msg->src_qp,
					     tqp->base.qp_num, msg->psn,
					     TBV_NATIVE_SEND_ACK_RNR,
					     congested);
		return false;
	}

	tbv_rx_reorder_unlink_msg_locked(tqp, msg);

	status = msg->total_len > wqe.length ? IB_WC_LOC_LEN_ERR :
					       IB_WC_SUCCESS;
	list_for_each_entry(frag, &msg->frags, node) {
		if (tbv_rx_copy_to_wqe(state, &wqe, frag->offset, frag->data,
				       frag->len, &delivered)) {
			status = IB_WC_LOC_PROT_ERR;
			break;
		}
	}

	tbv_wc_set_recv_wr(&wc, &wqe);
	wc.status = status;
	wc.opcode = IB_WC_RECV;
	wc.qp = &tqp->base;
	wc.byte_len = delivered;
	wc.src_qp = msg->src_qp;
	wc.pkey_index = 0;
	wc.port_num = 1;
	if (msg->with_imm) {
		wc.wc_flags = IB_WC_WITH_IMM;
		wc.ex.imm_data = cpu_to_be32(msg->imm_data);
	}
	if (tbv_cq_push(recv_cq, &wc)) {
		ack_status = TBV_NATIVE_SEND_ACK_ERROR;
		cq_error = true;
	}
	if (status != IB_WC_SUCCESS)
		ack_status = TBV_NATIVE_SEND_ACK_ERROR;
	if (status != IB_WC_SUCCESS || cq_error)
		tbv_rx_record_send_error(state, "reorder", tqp, msg->src_qp,
					 msg->psn, status, cq_error,
					 msg->total_len, wqe.length,
					 msg->received, delivered, 0, 0);

	tqp->rx_expected_psn = tbv_psn_next(msg->psn);
	tbv_qp_ack_history_store_locked(tqp, msg->psn, ack_status, congested);
	tbv_send_ack_on_path(tqp, rx_path, msg->src_qp, tqp->base.qp_num,
			     msg->psn, ack_status, congested);
	atomic64_inc(&state->data_rx_reorder_delivered);
	tbv_rx_reorder_free_msg(msg);
	return true;
}

static bool tbv_rx_deliver_reorder_write_locked(struct tbv_state *state,
						struct tbv_qp *tqp,
						struct tbv_path *rx_path,
						struct tbv_rx_reorder_msg *msg)
{
	struct tbv_rx_reorder_frag *frag;
	struct tbv_mr *mr;

	struct ib_wc wc = {};
	enum ib_wc_status status = IB_WC_SUCCESS;
	enum tbv_recv_pop pop;
	int ack_status = TBV_NATIVE_SEND_ACK_OK;
	bool congested = msg->congested;
	bool cq_error = false;
	int ret = 0;

	lockdep_assert_held(&tqp->rx_lock);

	pop = msg->with_imm ? tbv_qp_pop_recv(tqp, &tqp->rx_write.imm_wqe) :
			      TBV_RECV_POPPED;
	if (pop != TBV_RECV_POPPED) {
		if (tbv_rx_answer_rnr(state, pop))
			tbv_send_ack_on_path(tqp, rx_path, msg->src_qp,
					     tqp->base.qp_num, msg->psn,
					     TBV_NATIVE_SEND_ACK_RNR,
					     congested);
		return false;
	}

	tbv_rx_reorder_unlink_msg_locked(tqp, msg);

	mr = tbv_mr_get(state, msg->rkey);
	if (!mr) {
		atomic64_inc(&state->data_rx_copy_error);
		status = IB_WC_LOC_PROT_ERR;
		ret = -EINVAL;
	} else if (mr->base.pd != tqp->base.pd ||
		   !(mr->access & IB_ACCESS_REMOTE_WRITE)) {
		atomic64_inc(&state->data_rx_copy_error);
		status = IB_WC_LOC_PROT_ERR;
		ret = -EACCES;
	} else {
		list_for_each_entry(frag, &msg->frags, node) {
			u64 copy_addr;

			if (check_add_overflow(msg->remote_addr,
					       (u64)frag->offset,
					       &copy_addr)) {
				atomic64_inc(&state->data_rx_copy_error);
				status = IB_WC_LOC_PROT_ERR;
				ret = -EINVAL;
				break;
			}
			ret = tbv_umem_copy_to_iova(mr, copy_addr, frag->data,
						    frag->len);
			if (ret) {
				atomic64_inc(&state->data_rx_copy_error);
				status = IB_WC_LOC_PROT_ERR;
				break;
			}
		}
	}
	if (mr)
		tbv_mr_put(mr);

	if (msg->with_imm) {
		struct tbv_cq *recv_cq = container_of(tqp->base.recv_cq,
						      struct tbv_cq, base);

		tbv_wc_set_recv_wr(&wc, &tqp->rx_write.imm_wqe);
		wc.status = status;
		wc.opcode = status == IB_WC_SUCCESS ?
				    IB_WC_RECV_RDMA_WITH_IMM :
				    IB_WC_RECV;
		wc.qp = &tqp->base;
		wc.src_qp = msg->src_qp;
		wc.pkey_index = 0;
		wc.port_num = 1;
		if (status == IB_WC_SUCCESS) {
			wc.wc_flags = IB_WC_WITH_IMM;
			wc.byte_len = msg->total_len;
			wc.ex.imm_data = cpu_to_be32(msg->imm_data);
		}
		if (tbv_cq_push(recv_cq, &wc)) {
			cq_error = true;
			status = IB_WC_GENERAL_ERR;
			ret = -ENOSPC;
		}
		memset(&tqp->rx_write.imm_wqe, 0, sizeof(tqp->rx_write.imm_wqe));
	}

	if (status != IB_WC_SUCCESS || cq_error)
		ack_status = TBV_NATIVE_SEND_ACK_ERROR;

	tqp->rx_expected_psn = tbv_psn_next(msg->psn);
	tbv_qp_ack_history_store_locked(tqp, msg->psn, ack_status, congested);
	tbv_send_ack_on_path(tqp, rx_path, msg->src_qp, tqp->base.qp_num,
			     msg->psn, ack_status, congested);
	atomic64_inc(&state->data_rx_reorder_delivered);
	tbv_rx_reorder_free_msg(msg);
	return ret != -EAGAIN;
}

/*
 * Completes a block-striped WRITE whose fragments have all been placed: a
 * WRITE_IMM consumes a receive WQE and reports the immediate. Returns false
 * when it must wait for a receive WQE; the peer then retries after RNR.
 */
static bool tbv_rx_deliver_block_write_locked(struct tbv_state *state,
					      struct tbv_qp *tqp,
					      struct tbv_path *rx_path,
					      struct tbv_rx_reorder_msg *msg)
{
	int ack_status = TBV_NATIVE_SEND_ACK_OK;
	u32 src_qp = msg->src_qp;
	u32 psn = msg->psn;
	bool congested = msg->congested;

	lockdep_assert_held(&tqp->rx_lock);

	if (msg->with_imm) {
		struct tbv_cq *recv_cq = container_of(tqp->base.recv_cq,
						      struct tbv_cq, base);
		struct tbv_recv_wqe wqe;
		struct ib_wc wc = {};
		enum tbv_recv_pop pop = tbv_qp_pop_recv(tqp, &wqe);

		if (pop != TBV_RECV_POPPED) {
			if (!tbv_rx_answer_rnr(state, pop))
				return false;
			msg->retry_frags = 0;
			tbv_send_ack_on_path(tqp, rx_path, src_qp,
					     tqp->base.qp_num, psn,
					     TBV_NATIVE_SEND_ACK_RNR,
					     congested);
			return false;
		}

		tbv_wc_set_recv_wr(&wc, &wqe);
		wc.status = IB_WC_SUCCESS;
		wc.opcode = IB_WC_RECV_RDMA_WITH_IMM;
		wc.byte_len = msg->total_len;
		wc.qp = &tqp->base;
		wc.src_qp = src_qp;
		wc.pkey_index = 0;
		wc.port_num = 1;
		wc.wc_flags = IB_WC_WITH_IMM;
		wc.ex.imm_data = cpu_to_be32(msg->imm_data);
		if (tbv_cq_push(recv_cq, &wc))
			ack_status = TBV_NATIVE_SEND_ACK_ERROR;
	}

	tbv_rx_reorder_unlink_msg_locked(tqp, msg);
	tbv_rx_reorder_free_msg(msg);
	tqp->rx_expected_psn = tbv_psn_next(psn);
	tbv_qp_ack_history_store_locked(tqp, psn, ack_status, congested);
	tbv_send_ack_on_path(tqp, rx_path, src_qp, tqp->base.qp_num, psn,
			     ack_status, congested);
	atomic64_inc(&state->data_rx_block_write);
	return true;
}

static void tbv_rx_prune_stale_reorder_locked(struct tbv_state *state,
					      struct tbv_qp *tqp,
					      struct tbv_path *rx_path)
{
	struct tbv_rx_reorder_msg *msg;
	struct tbv_rx_reorder_msg *tmp;

	lockdep_assert_held(&tqp->rx_lock);

	list_for_each_entry_safe(msg, tmp, &tqp->rx_reorder, node) {
		if (tbv_psn_delta(msg->psn, tqp->rx_expected_psn) >= 0)
			continue;

		if (msg->kind == TBV_RX_REORDER_READ_REQ)
			tbv_qp_retry_read_resp(tqp, msg->psn, msg->reset_gen);
		else
			tbv_rx_reack_duplicate_locked(state, tqp, rx_path,
						      msg->src_qp,
						      tqp->base.qp_num,
						      msg->psn, true,
						      msg->congested);
		tbv_rx_reorder_unlink_msg_locked(tqp, msg);
		tbv_rx_reorder_free_msg(msg);
	}
}

static bool tbv_rx_deliver_reorder_read_req_locked(
	struct tbv_state *state, struct tbv_qp *tqp, struct tbv_path *rx_path,
	struct tbv_rx_reorder_msg *msg)
{
	struct tbv_native_data_header hdr = {};

	lockdep_assert_held(&tqp->rx_lock);

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_REQ;
	hdr.flags = TBV_NATIVE_DATA_F_LAST;
	if (msg->congested)
		hdr.flags |= TBV_NATIVE_DATA_F_CONGESTED;
	hdr.dest_qp = tqp->base.qp_num;
	hdr.src_qp = msg->src_qp;
	hdr.psn = msg->psn;
	hdr.imm_data = msg->total_len;
	hdr.remote_addr = msg->remote_addr;
	hdr.rkey = msg->rkey;

	tbv_rx_reorder_unlink_msg_locked(tqp, msg);
	tqp->rx_expected_psn = tbv_psn_next(msg->psn);
	tbv_rx_queue_rdma_read_req_work(state, tqp, &hdr, rx_path,
					msg->reset_gen);
	atomic64_inc(&state->data_rx_reorder_delivered);
	tbv_rx_reorder_free_msg(msg);
	return true;
}

static void tbv_rx_drain_reorder_locked(struct tbv_state *state,
					struct tbv_qp *tqp,
					struct tbv_path *rx_path)
{
	struct tbv_rx_reorder_msg *msg;

	lockdep_assert_held(&tqp->rx_lock);

	while (!tqp->rx_msg.active && !tqp->rx_write.active) {
		tbv_rx_prune_stale_reorder_locked(state, tqp, rx_path);
		msg = tbv_rx_reorder_find(tqp, tqp->rx_expected_psn);
		if (!msg || !msg->complete)
			return;
		if (msg->kind == TBV_RX_REORDER_WRITE) {
			if (!tbv_rx_deliver_reorder_write_locked(state, tqp,
								 rx_path, msg))
				return;
		} else if (msg->kind == TBV_RX_REORDER_BLOCK_WRITE) {
			if (!tbv_rx_deliver_block_write_locked(state, tqp,
							       rx_path, msg))
				return;
		} else if (msg->kind == TBV_RX_REORDER_READ_REQ) {
			if (!tbv_rx_deliver_reorder_read_req_locked(state, tqp,
								    rx_path,
								    msg))
				return;
		} else if (!tbv_rx_deliver_reorder_msg_locked(state, tqp,
							      rx_path, msg)) {
			return;
		}
	}
}

static bool tbv_rx_consume_ordered_psn_ack_locked(struct tbv_state *state,
						  struct tbv_qp *tqp,
						  struct tbv_path *rx_path,
						  u32 psn, int ack_status,
						  bool congested)
{
	lockdep_assert_held(&tqp->rx_lock);

	if (psn != tqp->rx_expected_psn)
		return false;

	tqp->rx_expected_psn = tbv_psn_next(psn);
	tbv_qp_ack_history_store_locked(tqp, psn, ack_status, congested);
	tbv_rx_drain_reorder_locked(state, tqp, rx_path);
	return true;
}

static void tbv_rx_drop_reorder_msg_locked(struct tbv_state *state,
					   struct tbv_qp *tqp,
					   struct tbv_rx_reorder_msg *msg)
{
	lockdep_assert_held(&tqp->rx_lock);

	tbv_rx_reorder_unlink_msg_locked(tqp, msg);
	atomic64_inc(&state->data_rx_reorder_dropped);
	tbv_rx_reorder_free_msg(msg);
}

static bool tbv_rx_rnr_matches_locked(const struct tbv_qp *tqp,
				      u32 src_qp, u32 psn)
{
	lockdep_assert_held(&tqp->rx_lock);

	return tqp->rx_rnr_active && tqp->rx_rnr_src_qp == src_qp &&
	       tqp->rx_rnr_psn == (psn & TBV_PSN_MASK);
}

static bool tbv_rx_rnr_is_first_retry_locked(const struct tbv_qp *tqp,
					     u32 src_qp, u32 psn,
					     u64 remote_addr,
					     u32 frag_offset)
{
	lockdep_assert_held(&tqp->rx_lock);

	return tbv_rx_rnr_matches_locked(tqp, src_qp, psn) &&
	       tqp->rx_rnr_remote_addr == remote_addr &&
	       tqp->rx_rnr_frag_offset == frag_offset;
}

static void tbv_rx_mark_rnr_locked(struct tbv_qp *tqp, u32 src_qp, u32 psn,
				   u64 remote_addr, u32 frag_offset)
{
	lockdep_assert_held(&tqp->rx_lock);

	tqp->rx_rnr_active = true;
	tqp->rx_rnr_src_qp = src_qp;
	tqp->rx_rnr_psn = psn & TBV_PSN_MASK;
	tqp->rx_rnr_remote_addr = remote_addr;
	tqp->rx_rnr_frag_offset = frag_offset;
}

static void tbv_rx_clear_rnr_locked(struct tbv_qp *tqp, u32 src_qp, u32 psn)
{
	lockdep_assert_held(&tqp->rx_lock);

	if (tbv_rx_rnr_matches_locked(tqp, src_qp, psn))
		tqp->rx_rnr_active = false;
}

static void tbv_rx_buffer_read_req_locked(
	struct tbv_state *state, struct tbv_qp *tqp, struct tbv_path *rx_path,
	const struct tbv_native_data_header *hdr, u32 psn, u32 rx_gen)
{
	struct tbv_rx_reorder_msg *msg;

	s32 delta = tbv_psn_delta(psn, tqp->rx_expected_psn);

	lockdep_assert_held(&tqp->rx_lock);

	if (delta < 0) {
		atomic64_inc(&state->data_rx_read_req_duplicate);
		tbv_qp_retry_read_resp(tqp, psn, rx_gen);
		return;
	}
	if (delta >= TBV_RX_REORDER_MAX_MESSAGES) {
		atomic64_inc(&state->data_rx_reorder_window);
		tbv_send_read_status_on_path(tqp, rx_path, hdr->src_qp,
					     hdr->dest_qp, psn,
					     hdr->imm_data, -EINVAL);
		return;
	}

	msg = tbv_rx_reorder_find(tqp, psn);
	if (!msg) {
		if (tqp->rx_reorder_count >= TBV_RX_REORDER_MAX_MESSAGES) {
			atomic64_inc(&state->data_rx_reorder_window);
			tbv_send_read_status_on_path(tqp, rx_path, hdr->src_qp,
						     hdr->dest_qp, psn,
						     hdr->imm_data, -EINVAL);
			return;
		}

		msg = kzalloc(sizeof(*msg), GFP_KERNEL);
		if (!msg) {
			atomic64_inc(&state->data_rx_read_req_alloc_error);
			tbv_send_read_status_on_path(tqp, rx_path, hdr->src_qp,
						     hdr->dest_qp, psn,
						     hdr->imm_data, -ENOMEM);
			return;
		}

		INIT_LIST_HEAD(&msg->frags);
		msg->first_jiffies = jiffies;
		msg->kind = TBV_RX_REORDER_READ_REQ;
		msg->remote_addr = hdr->remote_addr;
		msg->src_qp = hdr->src_qp;
		msg->psn = psn;
		msg->total_len = hdr->imm_data;
		msg->rkey = hdr->rkey;
		msg->complete = true;
		msg->frag_count = 1;
		msg->frags_received = 1;
		msg->congested = !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED);
		msg->reset_gen = rx_gen;
		tbv_rx_reorder_link_msg_locked(tqp, msg);
		atomic64_inc(&state->data_rx_reorder_buffered);
		tbv_qp_schedule_timeout(tqp);
		return;
	}

	if (msg->kind != TBV_RX_REORDER_READ_REQ ||
	    msg->src_qp != hdr->src_qp ||
	    msg->remote_addr != hdr->remote_addr ||
	    msg->total_len != hdr->imm_data ||
	    msg->rkey != hdr->rkey) {
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		tbv_send_read_status_on_path(tqp, rx_path, hdr->src_qp,
					     hdr->dest_qp, psn,
					     hdr->imm_data, -EINVAL);
		return;
	}

	if (hdr->flags & TBV_NATIVE_DATA_F_CONGESTED)
		msg->congested = true;
	if (msg->complete)
		tbv_rx_drain_reorder_locked(state, tqp, rx_path);
}

static void tbv_rx_buffer_fragment_locked(struct tbv_state *state,
					  struct tbv_qp *tqp,
					  struct tbv_path *rx_path,
					  const struct tbv_native_data_header *hdr,
					  u32 psn, u32 total_len, u32 offset,
					  bool last, const void *payload)
{
	struct tbv_rx_reorder_msg *msg;

	s32 delta = tbv_psn_delta(psn, tqp->rx_expected_psn);
	bool with_imm = hdr->opcode == TBV_NATIVE_DATA_OP_SEND_IMM;
	bool congested = !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED);
	u32 imm_data = with_imm ? hdr->rkey : 0;
	u32 frag_idx;
	u32 frag_count;
	int ret;

	lockdep_assert_held(&tqp->rx_lock);

	if (delta < 0) {
		tbv_rx_reack_duplicate_locked(state, tqp, rx_path,
					      hdr->src_qp, hdr->dest_qp,
					      psn,
					      hdr->flags & TBV_NATIVE_DATA_F_LAST,
					      congested);
		return;
	}
	if (delta >= TBV_RX_REORDER_MAX_MESSAGES) {
		atomic64_inc(&state->data_rx_reorder_window);
		tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
				      "reorder window", true);
		return;
	}
	if (!tbv_rx_fragment_shape(total_len, offset, hdr->length, last,
				   &frag_idx, &frag_count)) {
		tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
				      "bad fragment shape", false);
		return;
	}

	msg = tbv_rx_reorder_find(tqp, psn);
	if (!msg) {
		if (tqp->rx_reorder_count >= TBV_RX_REORDER_MAX_MESSAGES) {
			atomic64_inc(&state->data_rx_reorder_window);
			tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
					      "reorder full", true);
			return;
		}

		msg = kzalloc(sizeof(*msg), GFP_KERNEL);
		if (!msg) {
			tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
					      "reorder alloc failed", false);
			return;
		}

		INIT_LIST_HEAD(&msg->frags);
		msg->first_jiffies = jiffies;
		msg->kind = TBV_RX_REORDER_SEND;
		msg->src_qp = hdr->src_qp;
		msg->psn = psn;
		msg->total_len = total_len;
		msg->with_imm = with_imm;
		msg->imm_data = imm_data;
		msg->frag_count = frag_count;
		msg->solicited = hdr->flags & TBV_NATIVE_DATA_F_SOLICITED;
		msg->congested = congested;
		tbv_rx_reorder_link_msg_locked(tqp, msg);
		atomic64_inc(&state->data_rx_reorder_buffered);
		tbv_qp_schedule_timeout(tqp);
	} else if (msg->kind != TBV_RX_REORDER_SEND ||
		   msg->src_qp != hdr->src_qp ||
		   msg->total_len != total_len ||
		   msg->with_imm != with_imm ||
		   msg->imm_data != imm_data ||
		   msg->frag_count != frag_count) {
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
				      "reorder collision", true);
		return;
	} else if (test_bit(frag_idx, msg->frag_seen)) {
		if (!tbv_rx_reorder_fragment_matches_locked(msg, offset,
							    payload,
							    hdr->length)) {
			tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
			tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
					      "reorder collision", true);
			return;
		}
		if (congested)
			msg->congested = true;
		if (msg->complete)
			tbv_rx_drain_reorder_locked(state, tqp, rx_path);
		return;
	} else if (congested) {
		msg->congested = true;
	}

	ret = tbv_rx_reorder_store_fragment_locked(tqp, msg, offset, payload,
						   hdr->length);
	if (ret) {
		if (ret == -ENOSPC)
			atomic64_inc(&state->data_rx_reorder_window);
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
				      "reorder store failed", false);
		return;
	}
	set_bit(frag_idx, msg->frag_seen);
	msg->frags_received++;
	msg->received += hdr->length;
	if (msg->frags_received == msg->frag_count)
		msg->complete = true;
	if (msg->complete)
		tbv_rx_drain_reorder_locked(state, tqp, rx_path);
}

static void tbv_rx_buffer_write_fragment_locked(
	struct tbv_state *state, struct tbv_qp *tqp, struct tbv_path *rx_path,
	const struct tbv_native_data_header *hdr, u32 psn, u32 total_len,
	u32 offset, bool last, bool with_imm, const void *payload)
{
	struct tbv_rx_reorder_msg *msg;

	s32 delta = tbv_psn_delta(psn, tqp->rx_expected_psn);
	u32 imm_data = with_imm ? hdr->imm_data : 0;
	bool congested = !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED);
	u32 frag_idx;
	u32 frag_count;
	int ret;

	lockdep_assert_held(&tqp->rx_lock);

	if (delta < 0) {
		tbv_rx_reack_duplicate_locked(state, tqp, rx_path,
					      hdr->src_qp, hdr->dest_qp, psn,
					      hdr->flags & TBV_NATIVE_DATA_F_LAST,
					      congested);
		return;
	}
	if (delta >= TBV_RX_REORDER_MAX_MESSAGES) {
		atomic64_inc(&state->data_rx_reorder_window);
		tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp,
				     psn, TBV_NATIVE_SEND_ACK_ERROR,
				     congested);
		return;
	}
	if (!tbv_rx_write_fragment_shape(total_len, offset, hdr->length, last,
					 &frag_idx, &frag_count)) {
		atomic64_inc(&state->data_rx_send_bad_fragment);
		tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp,
				     psn, TBV_NATIVE_SEND_ACK_ERROR,
				     congested);
		return;
	}

	msg = tbv_rx_reorder_find(tqp, psn);
	if (!msg) {
		if (tqp->rx_reorder_count >= TBV_RX_REORDER_MAX_MESSAGES) {
			atomic64_inc(&state->data_rx_reorder_window);
			tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp,
					     hdr->dest_qp, psn,
					     TBV_NATIVE_SEND_ACK_ERROR,
					     congested);
			return;
		}

		msg = kzalloc(sizeof(*msg), GFP_KERNEL);
		if (!msg) {
			tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp,
					     hdr->dest_qp, psn,
					     TBV_NATIVE_SEND_ACK_ERROR,
					     congested);
			return;
		}

		INIT_LIST_HEAD(&msg->frags);
		msg->first_jiffies = jiffies;
		msg->kind = TBV_RX_REORDER_WRITE;
		msg->remote_addr = hdr->remote_addr;
		msg->src_qp = hdr->src_qp;
		msg->psn = psn;
		msg->total_len = total_len;
		msg->imm_data = imm_data;
		msg->rkey = hdr->rkey;
		msg->frag_count = frag_count;
		msg->with_imm = with_imm;
		msg->solicited = hdr->flags & TBV_NATIVE_DATA_F_SOLICITED;
		msg->congested = congested;
		tbv_rx_reorder_link_msg_locked(tqp, msg);
		atomic64_inc(&state->data_rx_reorder_buffered);
		tbv_qp_schedule_timeout(tqp);
	} else if (msg->kind != TBV_RX_REORDER_WRITE ||
		   msg->src_qp != hdr->src_qp ||
		   msg->remote_addr != hdr->remote_addr ||
		   msg->total_len != total_len ||
		   msg->with_imm != with_imm ||
		   msg->imm_data != imm_data ||
		   msg->rkey != hdr->rkey ||
		   msg->frag_count != frag_count) {
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp,
				     psn, TBV_NATIVE_SEND_ACK_ERROR,
				     congested);
		return;
	} else if (test_bit(frag_idx, msg->frag_seen)) {
		if (!tbv_rx_reorder_fragment_matches_locked(msg, offset,
							    payload,
							    hdr->length)) {
			tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
			tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp,
					     hdr->dest_qp, psn,
					     TBV_NATIVE_SEND_ACK_ERROR,
					     congested);
			return;
		}
		if (congested)
			msg->congested = true;
		if (msg->complete)
			tbv_rx_drain_reorder_locked(state, tqp, rx_path);
		return;
	} else if (congested) {
		msg->congested = true;
	}

	ret = tbv_rx_reorder_store_fragment_locked(tqp, msg, offset, payload,
						   hdr->length);
	if (ret) {
		if (ret == -ENOSPC)
			atomic64_inc(&state->data_rx_reorder_window);
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp,
				     psn, TBV_NATIVE_SEND_ACK_ERROR,
				     congested);
		return;
	}
	set_bit(frag_idx, msg->frag_seen);
	msg->frags_received++;
	msg->received += hdr->length;
	if (msg->frags_received == msg->frag_count)
		msg->complete = true;
	if (msg->complete)
		tbv_rx_drain_reorder_locked(state, tqp, rx_path);
}

static void tbv_rx_handle_send_fragment(struct tbv_state *state,
					struct tbv_qp *tqp,
					const struct tbv_native_data_header *hdr,
					const void *payload,
					struct tbv_path *rx_path, u32 rx_gen)
{
	struct tbv_rx_message *msg = &tqp->rx_msg;
	u32 total_len = hdr->imm_data;
	u32 psn = hdr->psn & TBV_PSN_MASK;
	enum tbv_recv_pop pop;
	u64 frag_end64;
	u32 offset;
	u32 copy_offset;
	u32 copy_len;
	bool last = hdr->flags & TBV_NATIVE_DATA_F_LAST;
	bool with_imm = hdr->opcode == TBV_NATIVE_DATA_OP_SEND_IMM;
	bool congested = !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED);
	u32 imm_data = with_imm ? hdr->rkey : 0;
	const void *copy_payload = payload;

	if (hdr->remote_addr ||
	    check_add_overflow((u64)hdr->frag_offset, (u64)hdr->length,
			       &frag_end64) ||
	    frag_end64 > total_len ||
	    total_len > TBV_NATIVE_DATA_MAX_MSG_SIZE ||
	    (!last && !hdr->length) ||
	    (hdr->flags & ~(TBV_NATIVE_DATA_F_LAST |
			    TBV_NATIVE_DATA_F_SOLICITED |
			    TBV_NATIVE_DATA_F_CONGESTED)) ||
	    (!with_imm && hdr->rkey) ||
	    last != (frag_end64 == total_len)) {
		tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
				      "bad header", false);
		return;
	}
	offset = hdr->frag_offset;
	copy_offset = offset;
	copy_len = hdr->length;

	if (!tbv_rx_lock_gen(tqp, rx_gen))
		return;
	if (tbv_rx_qp_error_locked(state, tqp)) {
		mutex_unlock(&tqp->rx_lock);
		return;
	}
	if (tbv_rx_rnr_matches_locked(tqp, hdr->src_qp, psn)) {
		if (!tbv_rx_rnr_is_first_retry_locked(tqp, hdr->src_qp, psn,
						      hdr->remote_addr,
						      hdr->frag_offset)) {
			atomic64_inc(&state->data_rx_rnr_suppressed);
			mutex_unlock(&tqp->rx_lock);
			return;
		}
		tbv_rx_clear_rnr_locked(tqp, hdr->src_qp, psn);
	}

	if (state->native_fragment_striping) {
		u32 frag_idx;
		u32 frag_count;
		s32 delta;

		if (!tbv_rx_fragment_shape(total_len, offset, hdr->length,
					   last, &frag_idx, &frag_count)) {
			mutex_unlock(&tqp->rx_lock);
			tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
					      "bad fragment shape", false);
			return;
		}

		delta = tbv_psn_delta(psn, tqp->rx_expected_psn);
		if (delta < 0) {
			tbv_rx_reack_duplicate_locked(state, tqp, rx_path,
						      hdr->src_qp,
						      hdr->dest_qp, psn,
						      hdr->flags & TBV_NATIVE_DATA_F_LAST,
						      congested);
			mutex_unlock(&tqp->rx_lock);
			return;
		}
		if (delta > 0 ||
		    (!msg->active && tbv_rx_reorder_find(tqp, psn))) {
			tbv_rx_buffer_fragment_locked(state, tqp, rx_path, hdr,
						      psn, total_len, offset,
						      last, payload);
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		if (msg->active) {
			if (msg->src_qp != hdr->src_qp || msg->psn != psn ||
			    msg->total_len != total_len ||
			    msg->with_imm != with_imm ||
			    msg->imm_data != imm_data ||
			    msg->frag_count != frag_count) {
				tbv_rx_fail_active_send(state, tqp, rx_path,
							IB_WC_LOC_PROT_ERR);
				mutex_unlock(&tqp->rx_lock);
				tbv_rx_send_error_ack(state, tqp, rx_path, hdr,
						      psn, "active mismatch",
						      true);
				return;
			}
			if (congested)
				msg->congested = true;
		} else {
			pop = tbv_qp_pop_recv(tqp, &msg->wqe);
			if (pop != TBV_RECV_POPPED) {
				if (tbv_rx_answer_rnr(state, pop)) {
					tbv_rx_mark_rnr_locked(tqp, hdr->src_qp,
							       psn,
							       hdr->remote_addr,
							       hdr->frag_offset);
					tbv_send_ack_on_path(tqp, rx_path,
							     hdr->src_qp,
							     hdr->dest_qp, psn,
							     TBV_NATIVE_SEND_ACK_RNR,
							     congested);
				}
				mutex_unlock(&tqp->rx_lock);
				return;
			}

			msg->active = true;
			msg->started_jiffies = jiffies;
			msg->src_qp = hdr->src_qp;
			msg->psn = psn;
			msg->total_len = total_len;
			msg->with_imm = with_imm;
			msg->imm_data = imm_data;
			msg->status = total_len > msg->wqe.length ?
					      IB_WC_LOC_LEN_ERR :
					      IB_WC_SUCCESS;
			msg->solicited = hdr->flags & TBV_NATIVE_DATA_F_SOLICITED;
			msg->congested = congested;
			msg->frag_count = frag_count;
			bitmap_zero(msg->frag_seen, TBV_RX_REORDER_MAX_FRAGS);
			tbv_qp_schedule_timeout(tqp);
		}

		if (!test_bit(frag_idx, msg->frag_seen)) {
			tbv_rx_note_active_path(msg, rx_path, offset,
						hdr->length);
			if (tbv_rx_copy_to_wqe(state, &msg->wqe, offset,
					       payload, hdr->length,
					       &msg->delivered))
				msg->status = IB_WC_LOC_PROT_ERR;
			set_bit(frag_idx, msg->frag_seen);
			msg->frags_received++;
			msg->received += hdr->length;
		}

		if (msg->frags_received == msg->frag_count) {
			tbv_rx_finish_send(state, tqp, rx_path);
			tbv_rx_drain_reorder_locked(state, tqp, rx_path);
		}
		mutex_unlock(&tqp->rx_lock);
		return;
	}

	if (msg->active) {
		if (msg->src_qp != hdr->src_qp || msg->psn != psn ||
		    msg->total_len != total_len ||
		    msg->with_imm != with_imm ||
		    msg->imm_data != imm_data ||
		    msg->received != offset) {
			s32 delta = tbv_psn_delta(psn, tqp->rx_expected_psn);

			if (delta < 0) {
				tbv_rx_reack_duplicate_locked(state, tqp,
							      rx_path,
							      hdr->src_qp,
							      hdr->dest_qp,
							      psn,
							      hdr->flags & TBV_NATIVE_DATA_F_LAST,
							      congested);
				mutex_unlock(&tqp->rx_lock);
				return;
			}
			if (tbv_psn_delta(psn, tqp->rx_expected_psn) > 0) {
				tbv_rx_buffer_fragment_locked(state, tqp,
							      rx_path, hdr,
							      psn, total_len,
							      offset, last,
							      payload);
				mutex_unlock(&tqp->rx_lock);
				return;
			}
			if (msg->src_qp == hdr->src_qp && msg->psn == psn &&
			    msg->total_len == total_len &&
			    msg->with_imm == with_imm &&
			    msg->imm_data == imm_data &&
			    offset < msg->received) {
				u32 duplicate = msg->received - offset;

				if (congested)
					msg->congested = true;
				if (duplicate >= hdr->length) {
					mutex_unlock(&tqp->rx_lock);
					return;
				}
				copy_payload = (const u8 *)payload + duplicate;
				copy_offset = msg->received;
				copy_len = hdr->length - duplicate;
			} else if (msg->src_qp == hdr->src_qp &&
				   msg->psn == psn &&
				   msg->total_len == total_len &&
				   msg->with_imm == with_imm &&
				   msg->imm_data == imm_data &&
				   offset > msg->received) {
				if (congested)
					msg->congested = true;
				mutex_unlock(&tqp->rx_lock);
				return;
			} else {
				tbv_rx_fail_active_send(state, tqp, rx_path,
							IB_WC_LOC_PROT_ERR);
				mutex_unlock(&tqp->rx_lock);
				tbv_rx_send_error_ack(state, tqp, rx_path, hdr,
						      psn, "active mismatch",
						      true);
				return;
			}
		} else if (congested) {
			msg->congested = true;
		}
	} else if (tbv_rx_reorder_find(tqp, psn) ||
		   psn != tqp->rx_expected_psn) {
		tbv_rx_buffer_fragment_locked(state, tqp, rx_path, hdr, psn,
					      total_len, offset, last,
					      payload);
		mutex_unlock(&tqp->rx_lock);
		return;
	} else {
		if (offset) {
			mutex_unlock(&tqp->rx_lock);
			tbv_rx_send_error_ack(state, tqp, rx_path, hdr, psn,
					      "idle nonzero offset", true);
			return;
		}
		pop = tbv_qp_pop_recv(tqp, &msg->wqe);
		if (pop != TBV_RECV_POPPED) {
			if (tbv_rx_answer_rnr(state, pop)) {
				tbv_rx_mark_rnr_locked(tqp, hdr->src_qp, psn,
						       hdr->remote_addr,
						       hdr->frag_offset);
				tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp,
						     hdr->dest_qp, psn,
						     TBV_NATIVE_SEND_ACK_RNR,
						     congested);
			}
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		msg->active = true;
		msg->started_jiffies = jiffies;
		msg->src_qp = hdr->src_qp;
		msg->psn = psn;
		msg->total_len = total_len;
		msg->with_imm = with_imm;
		msg->imm_data = imm_data;
		msg->status = total_len > msg->wqe.length ?
				      IB_WC_LOC_LEN_ERR :
				      IB_WC_SUCCESS;
		msg->solicited = hdr->flags & TBV_NATIVE_DATA_F_SOLICITED;
		msg->congested = congested;
		tbv_qp_schedule_timeout(tqp);
	}

	tbv_rx_note_active_path(msg, rx_path, copy_offset, copy_len);
	if (tbv_rx_copy_to_wqe(state, &msg->wqe, copy_offset, copy_payload,
			       copy_len, &msg->delivered))
		msg->status = IB_WC_LOC_PROT_ERR;

	msg->received += copy_len;
	if (last) {
		tbv_rx_finish_send(state, tqp, rx_path);
		tbv_rx_drain_reorder_locked(state, tqp, rx_path);
	}
	mutex_unlock(&tqp->rx_lock);
}

static int tbv_rx_finish_write_locked(struct tbv_state *state,
				      struct tbv_qp *tqp,
				      struct tbv_path *rx_path,
				      enum ib_wc_status status)
{
	struct tbv_rx_write *wrx = &tqp->rx_write;
	struct ib_wc wc = {};
	u32 src_qp;
	u32 psn;
	int ack_status = status == IB_WC_SUCCESS ? TBV_NATIVE_SEND_ACK_OK :
						 TBV_NATIVE_SEND_ACK_ERROR;
	bool congested;
	bool cq_error = false;

	lockdep_assert_held(&tqp->rx_lock);

	if (!wrx->active)
		return 0;

	src_qp = wrx->src_qp;
	psn = wrx->psn;
	congested = wrx->congested;
	if (wrx->with_imm) {
		struct tbv_cq *recv_cq = container_of(tqp->base.recv_cq,
						      struct tbv_cq, base);

		tbv_wc_set_recv_wr(&wc, &wrx->imm_wqe);
		wc.status = status;
		wc.opcode = status == IB_WC_SUCCESS ?
				    IB_WC_RECV_RDMA_WITH_IMM :
				    IB_WC_RECV;
		wc.qp = &tqp->base;
		wc.src_qp = src_qp;
		wc.pkey_index = 0;
		wc.port_num = 1;
		if (status == IB_WC_SUCCESS) {
			wc.wc_flags = IB_WC_WITH_IMM;
			wc.byte_len = wrx->received;
			wc.ex.imm_data = cpu_to_be32(wrx->imm_data);
		}
		if (tbv_cq_push(recv_cq, &wc)) {
			ack_status = TBV_NATIVE_SEND_ACK_ERROR;
			cq_error = true;
		}
	}

	memset(wrx, 0, sizeof(*wrx));
	if (!tbv_rx_consume_ordered_psn_ack_locked(state, tqp, rx_path, psn,
						   ack_status, congested)) {
		tbv_send_ack_on_path(tqp, rx_path, src_qp, tqp->base.qp_num, psn,
				     TBV_NATIVE_SEND_ACK_ERROR, congested);
		return -EINVAL;
	}
	tbv_send_ack_on_path(tqp, rx_path, src_qp, tqp->base.qp_num, psn,
			     ack_status, congested);
	return cq_error ? -ENOSPC : 0;
}

static void tbv_rx_fail_active_write_locked(struct tbv_state *state,
						struct tbv_qp *tqp,
						struct tbv_path *rx_path,
						enum ib_wc_status status)
{
	lockdep_assert_held(&tqp->rx_lock);

	if (!tqp->rx_write.active)
		return;
	tbv_rx_finish_write_locked(state, tqp, rx_path, status);
}

/*
 * One fragment of a block-striped WRITE (TBV_NATIVE_DATA_F_BLOCK). Fragments
 * of one message may arrive over several rails in any order: each is copied
 * to its place in the target MR at once, and the message completes, in PSN
 * order, once every fragment has arrived. A retransmission only fills gaps.
 */
static void tbv_rx_handle_block_write_fragment(struct tbv_state *state,
					       struct tbv_qp *tqp,
					       const struct tbv_native_data_header *hdr,
					       const void *payload,
					       struct tbv_path *rx_path, u32 rx_gen)
{
	bool last = hdr->flags & TBV_NATIVE_DATA_F_LAST;
	bool with_imm = hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	bool congested = !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED);
	u32 psn = hdr->psn & TBV_PSN_MASK;
	struct tbv_rx_reorder_msg *msg;
	struct tbv_mr *mr;
	u64 remote_addr;
	u64 frag_end;
	u64 copy_addr;
	u64 gen;
	u32 total_len;
	u32 frag_idx;
	u32 frag_count;
	u32 rkey;
	s32 delta;
	int ret;

	/*
	 * Only the last fragment of a WRITE_IMM lacks the total length; it
	 * ends the message, so its own end is the total length.
	 */
	if (check_add_overflow((u64)hdr->frag_offset, (u64)hdr->length,
			       &frag_end) ||
	    frag_end > TBV_NATIVE_DATA_MAX_MSG_SIZE)
		goto bad_header;
	total_len = with_imm && last ? (u32)frag_end : hdr->imm_data;
	if ((hdr->flags & ~(TBV_NATIVE_DATA_F_LAST |
			    TBV_NATIVE_DATA_F_SOLICITED |
			    TBV_NATIVE_DATA_F_BLOCK |
			    TBV_NATIVE_DATA_F_CONGESTED)) ||
	    total_len > TBV_NATIVE_DATA_MAX_MSG_SIZE ||
	    frag_end > total_len || last != (frag_end == total_len) ||
	    !tbv_rx_fragment_shape(total_len, hdr->frag_offset, hdr->length,
				   last, &frag_idx, &frag_count) ||
	    !(tqp->attr.qp_access_flags & IB_ACCESS_REMOTE_WRITE))
		goto bad_header;

	if (!tbv_rx_lock_gen(tqp, rx_gen))
		return;
	if (tbv_rx_qp_error_locked(state, tqp)) {
		mutex_unlock(&tqp->rx_lock);
		return;
	}
	delta = tbv_psn_delta(psn, tqp->rx_expected_psn);
	if (delta < 0) {
		tbv_rx_reack_duplicate_locked(state, tqp, rx_path, hdr->src_qp,
					      hdr->dest_qp, psn,
					      hdr->flags & TBV_NATIVE_DATA_F_LAST,
					      congested);
		goto out_unlock;
	}
	if (delta >= TBV_RX_REORDER_MAX_MESSAGES) {
		atomic64_inc(&state->data_rx_reorder_window);
		goto error_ack;
	}

	msg = tbv_rx_reorder_find(tqp, psn);
	if (!msg) {
		if (tqp->rx_reorder_count >= TBV_RX_REORDER_MAX_MESSAGES) {
			atomic64_inc(&state->data_rx_reorder_window);
			goto error_ack;
		}
		msg = kzalloc(sizeof(*msg), GFP_KERNEL);
		if (!msg)
			goto error_ack;
		INIT_LIST_HEAD(&msg->frags);
		msg->first_jiffies = jiffies;
		msg->kind = TBV_RX_REORDER_BLOCK_WRITE;
		msg->remote_addr = hdr->remote_addr;
		msg->src_qp = hdr->src_qp;
		msg->psn = psn;
		msg->total_len = total_len;
		msg->rkey = hdr->rkey;
		msg->frag_count = frag_count;
		msg->with_imm = with_imm;
		msg->congested = congested;
		msg->gen = ++tqp->rx_block_gen;
		tbv_rx_reorder_link_msg_locked(tqp, msg);
		tbv_qp_schedule_timeout(tqp);
	} else if (msg->kind != TBV_RX_REORDER_BLOCK_WRITE ||
		   msg->src_qp != hdr->src_qp ||
		   msg->remote_addr != hdr->remote_addr ||
		   msg->rkey != hdr->rkey || msg->total_len != total_len ||
		   msg->with_imm != with_imm ||
		   (last && msg->last_seen && with_imm &&
		    msg->imm_data != hdr->imm_data)) {
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		goto error_ack;
	} else if (congested) {
		msg->congested = true;
	}

	if (test_bit(frag_idx, msg->frag_seen)) {
		/*
		 * A retransmitted fragment. A delivery that waited for a
		 * receive WQE is retried once a whole retransmission arrived,
		 * so a further RNR reaches the peer after it finished sending.
		 */
		if (msg->complete && ++msg->retry_frags >= msg->frag_count) {
			msg->retry_frags = 0;
			if (psn == tqp->rx_expected_psn)
				tbv_rx_drain_reorder_locked(state, tqp,
							    rx_path);
		}
		goto out_unlock;
	}

	/*
	 * Claim the fragment and place it without rx_lock: the rails of a QP
	 * deliver in parallel, and placing is most of the work. The fragment
	 * counts once placed, so the message completes only after every copy.
	 */
	set_bit(frag_idx, msg->frag_seen);
	if (last) {
		msg->last_seen = true;
		msg->imm_data = with_imm ? hdr->imm_data : 0;
		msg->solicited = hdr->flags & TBV_NATIVE_DATA_F_SOLICITED;
	}
	gen = msg->gen;
	rkey = msg->rkey;
	remote_addr = msg->remote_addr;
	mutex_unlock(&tqp->rx_lock);

	ret = 0;
	if (hdr->length) {
		mr = tbv_mr_get(state, rkey);
		if (!mr || mr->base.pd != tqp->base.pd ||
		    !(mr->access & IB_ACCESS_REMOTE_WRITE) ||
		    check_add_overflow(remote_addr, (u64)hdr->frag_offset,
				       &copy_addr))
			ret = -EFAULT;
		else
			ret = tbv_umem_copy_to_iova(mr, copy_addr, payload,
						    hdr->length);
		if (mr)
			tbv_mr_put(mr);
	}

	mutex_lock(&tqp->rx_lock);
	/* The entry may have timed out or been flushed meanwhile. */
	msg = tbv_rx_reorder_find(tqp, psn);
	if (!msg || msg->kind != TBV_RX_REORDER_BLOCK_WRITE || msg->gen != gen)
		goto out_unlock;
	if (ret) {
		atomic64_inc(&state->data_rx_copy_error);
		tbv_rx_drop_reorder_msg_locked(state, tqp, msg);
		goto error_ack;
	}
	msg->frags_received++;
	msg->received += hdr->length;
	if (msg->frags_received == msg->frag_count) {
		msg->complete = true;
		if (psn == tqp->rx_expected_psn)
			tbv_rx_drain_reorder_locked(state, tqp, rx_path);
	}
out_unlock:
	mutex_unlock(&tqp->rx_lock);
	return;

error_ack:
	tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp, psn,
			     TBV_NATIVE_SEND_ACK_ERROR, congested);
	mutex_unlock(&tqp->rx_lock);
	return;

bad_header:
	tbv_rx_bad_header_note(state, rx_path, &state->data_rx_bad_header_write,
			       "write", hdr,
			       TBV_NATIVE_DATA_HDR_SIZE + hdr->length, 0);
	tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp, hdr->psn,
			     TBV_NATIVE_SEND_ACK_ERROR, congested);
}

static void tbv_rx_handle_rdma_write_fragment(struct tbv_state *state,
					      struct tbv_qp *tqp,
					      const struct tbv_native_data_header *hdr,
					      const void *payload,
					      struct tbv_path *rx_path, u32 rx_gen)
{
	struct tbv_rx_write *wrx = &tqp->rx_write;
	const void *copy_payload = payload;
	struct tbv_mr *mr;
	enum tbv_recv_pop pop;
	bool last = hdr->flags & TBV_NATIVE_DATA_F_LAST;
	bool with_imm = hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	bool congested = !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED);
	u32 offset = hdr->frag_offset;
	u32 copy_offset = offset;
	u32 total_len = with_imm ? 0 : hdr->imm_data;
	u64 frag_end;
	u64 copy_addr;
	u32 psn = hdr->psn & TBV_PSN_MASK;
	u32 copy_len = hdr->length;
	int ret;

	if (hdr->flags & TBV_NATIVE_DATA_F_BLOCK) {
		tbv_rx_handle_block_write_fragment(state, tqp, hdr, payload,
						   rx_path, rx_gen);
		return;
	}

	if ((hdr->flags & ~(TBV_NATIVE_DATA_F_LAST |
			    TBV_NATIVE_DATA_F_SOLICITED |
			    TBV_NATIVE_DATA_F_CONGESTED)) ||
	    check_add_overflow((u64)hdr->frag_offset, (u64)hdr->length,
			       &frag_end) ||
	    frag_end > TBV_NATIVE_DATA_MAX_MSG_SIZE ||
	    (!with_imm && (!total_len ||
			   total_len > TBV_NATIVE_DATA_MAX_MSG_SIZE ||
			   frag_end > total_len ||
			   last != (frag_end == total_len))) ||
	    (!last && !hdr->length) ||
	    !(tqp->attr.qp_access_flags & IB_ACCESS_REMOTE_WRITE)) {
		tbv_rx_bad_header_note(state, rx_path,
				       &state->data_rx_bad_header_write,
				       "write", hdr,
				       TBV_NATIVE_DATA_HDR_SIZE + hdr->length, 0);
		tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp,
				     hdr->dest_qp, hdr->psn,
				     TBV_NATIVE_SEND_ACK_ERROR, congested);
		return;
	}

	if (!tbv_rx_lock_gen(tqp, rx_gen))
		return;
	if (tbv_rx_qp_error_locked(state, tqp)) {
		mutex_unlock(&tqp->rx_lock);
		return;
	}
	if (tbv_rx_rnr_matches_locked(tqp, hdr->src_qp, psn)) {
		if (!tbv_rx_rnr_is_first_retry_locked(tqp, hdr->src_qp, psn,
						      hdr->remote_addr,
						      hdr->frag_offset)) {
			atomic64_inc(&state->data_rx_rnr_suppressed);
			mutex_unlock(&tqp->rx_lock);
			return;
		}
		tbv_rx_clear_rnr_locked(tqp, hdr->src_qp, psn);
	}

	if (tbv_rx_reack_duplicate_locked(state, tqp, rx_path, hdr->src_qp,
					  hdr->dest_qp, psn,
					  hdr->flags & TBV_NATIVE_DATA_F_LAST,
					  congested)) {
		mutex_unlock(&tqp->rx_lock);
		return;
	}

	if (wrx->active) {
		bool same_write = wrx->src_qp == hdr->src_qp &&
				  wrx->psn == psn &&
				  wrx->with_imm == with_imm &&
				  wrx->rkey == hdr->rkey &&
				  wrx->imm_data == hdr->imm_data &&
				  wrx->remote_addr == hdr->remote_addr;

		if (!same_write) {
			s32 delta = tbv_psn_delta(psn, tqp->rx_expected_psn);

			if (delta < 0) {
				tbv_rx_reack_duplicate_locked(state, tqp, rx_path,
							      hdr->src_qp,
							      hdr->dest_qp,
							      psn,
							      hdr->flags & TBV_NATIVE_DATA_F_LAST,
							      congested);
				mutex_unlock(&tqp->rx_lock);
				return;
			}
			if (delta > 0) {
				if (!with_imm) {
					tbv_rx_buffer_write_fragment_locked(
						state, tqp, rx_path, hdr, psn,
						total_len, offset, last, with_imm,
						payload);
					mutex_unlock(&tqp->rx_lock);
					return;
				}
				mutex_unlock(&tqp->rx_lock);
				return;
			}
			atomic64_inc(&state->data_rx_send_sequence_error);
			tbv_rx_fail_active_write_locked(state, tqp, rx_path,
							IB_WC_LOC_PROT_ERR);
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		if (congested)
			wrx->congested = true;
		if (offset < wrx->received) {
			u32 duplicate = wrx->received - offset;

			if (duplicate >= hdr->length) {
				mutex_unlock(&tqp->rx_lock);
				return;
			}
			copy_payload = (const u8 *)payload + duplicate;
			copy_offset = wrx->received;
			copy_len = hdr->length - duplicate;
		} else if (offset > wrx->received) {
			if (!with_imm)
				tbv_rx_buffer_write_fragment_locked(
					state, tqp, rx_path, hdr, psn,
					total_len, offset, last, with_imm,
					payload);
			mutex_unlock(&tqp->rx_lock);
			return;
		}
	} else {
		if (psn != tqp->rx_expected_psn) {
			if (!with_imm) {
				tbv_rx_buffer_write_fragment_locked(
					state, tqp, rx_path, hdr, psn, total_len,
					offset, last, with_imm, payload);
				mutex_unlock(&tqp->rx_lock);
				return;
			}
			mutex_unlock(&tqp->rx_lock);
			return;
		}
		if (!with_imm && tbv_rx_reorder_find(tqp, psn)) {
			tbv_rx_buffer_write_fragment_locked(
				state, tqp, rx_path, hdr, psn, total_len, offset,
				last, with_imm, payload);
			mutex_unlock(&tqp->rx_lock);
			return;
		}
		if (offset) {
			if (!with_imm) {
				tbv_rx_buffer_write_fragment_locked(
					state, tqp, rx_path, hdr, psn,
					total_len, offset, last, with_imm, payload);
				mutex_unlock(&tqp->rx_lock);
				return;
			}
			mutex_unlock(&tqp->rx_lock);
			tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp,
					     hdr->dest_qp, hdr->psn,
					     TBV_NATIVE_SEND_ACK_ERROR,
					     congested);
			return;
		}
		pop = with_imm ? tbv_qp_pop_recv(tqp, &wrx->imm_wqe) :
				 TBV_RECV_POPPED;
		if (pop != TBV_RECV_POPPED) {
			if (tbv_rx_answer_rnr(state, pop)) {
				tbv_rx_mark_rnr_locked(tqp, hdr->src_qp, psn,
						       hdr->remote_addr,
						       hdr->frag_offset);
				tbv_send_ack_on_path(tqp, rx_path, hdr->src_qp,
						     hdr->dest_qp, psn,
						     TBV_NATIVE_SEND_ACK_RNR,
						     congested);
			}
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		wrx->active = true;
		wrx->started_jiffies = jiffies;
		wrx->src_qp = hdr->src_qp;
		wrx->psn = psn;
		wrx->remote_addr = hdr->remote_addr;
		wrx->rkey = hdr->rkey;
		wrx->imm_data = hdr->imm_data;
		wrx->with_imm = with_imm;
		wrx->solicited = hdr->flags & TBV_NATIVE_DATA_F_SOLICITED;
		wrx->congested = congested;
		tbv_qp_schedule_timeout(tqp);
	}

	if (copy_len) {
		if (check_add_overflow(wrx->remote_addr, (u64)copy_offset,
				       &copy_addr)) {
			atomic64_inc(&state->data_rx_copy_error);
			tbv_rx_fail_active_write_locked(
				state, tqp, rx_path, IB_WC_LOC_PROT_ERR);
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		mr = tbv_mr_get(state, wrx->rkey);
		if (!mr) {
			atomic64_inc(&state->data_rx_copy_error);
			tbv_rx_fail_active_write_locked(
				state, tqp, rx_path, IB_WC_LOC_PROT_ERR);
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		if (mr->base.pd != tqp->base.pd ||
		    !(mr->access & IB_ACCESS_REMOTE_WRITE)) {
			atomic64_inc(&state->data_rx_copy_error);
			tbv_mr_put(mr);
			tbv_rx_fail_active_write_locked(
				state, tqp, rx_path, IB_WC_LOC_PROT_ERR);
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		ret = tbv_umem_copy_to_iova(mr, copy_addr, copy_payload, copy_len);
		tbv_mr_put(mr);
		if (ret) {
			atomic64_inc(&state->data_rx_copy_error);
			tbv_rx_fail_active_write_locked(
				state, tqp, rx_path, IB_WC_LOC_PROT_ERR);
			mutex_unlock(&tqp->rx_lock);
			return;
		}

		wrx->received = copy_offset + copy_len;
	}
	if (last) {
		tbv_rx_finish_write_locked(state, tqp, rx_path,
					       IB_WC_SUCCESS);
	}
	mutex_unlock(&tqp->rx_lock);
}

static struct tbv_read_resp_ctx *
tbv_read_resp_ctx_alloc(struct tbv_qp *tqp, struct tbv_mr *mr,
			struct tbv_path *rx_path,
			const struct tbv_native_data_header *req, int *status)
{
	struct tbv_read_resp_ctx *ctx;
	int ret = 0;

	if (status)
		*status = 0;
	if (!tbv_qp_get_live(tqp)) {
		if (status)
			*status = -EINVAL;
		return NULL;
	}

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		if (status)
			*status = -ENOMEM;
		tbv_qp_put(tqp);
		return NULL;
	}

	INIT_LIST_HEAD(&ctx->node);
	INIT_LIST_HEAD(&ctx->retry_node);
	ctx->tqp = tqp;
	ctx->rx_path = tbv_path_get_for_response(rx_path);
	refcount_set(&ctx->refs, 1);
	ctx->req = *req;
	ctx->congested = !!(req->flags & TBV_NATIVE_DATA_F_CONGESTED);
	ctx->data_len = req->imm_data;
	ctx->nfrags = tbv_msg_nfrags(ctx->data_len);
	if (ctx->data_len) {
		ctx->data = kvmalloc(ctx->data_len, GFP_KERNEL);
		if (!ctx->data) {
			if (status)
				*status = -ENOMEM;
			tbv_read_resp_ctx_put(ctx);
			return NULL;
		}
		ret = tbv_umem_copy_from_iova(mr, req->remote_addr, ctx->data,
					      ctx->data_len);
		if (ret) {
			if (status)
				*status = ret;
			tbv_read_resp_ctx_put(ctx);
			return NULL;
		}
	}
	return ctx;
}

static int tbv_send_read_response_ctx(struct tbv_read_resp_ctx *ctx)
{
	struct tbv_qp *tqp = ctx->tqp;
	struct tbv_state *state = tqp->owner;
	const struct tbv_native_data_header *req = &ctx->req;
	u32 total_len = req->imm_data;
	u32 nfrags = total_len ? DIV_ROUND_UP(total_len,
					      TBV_NATIVE_DATA_MAX_PAYLOAD) : 1;
	struct tbv_send_build_job *job;
	struct tbv_path *path;
	unsigned long flags;
	bool selected_ref = false;

	if (!READ_ONCE(tqp->route_dst) &&
	    total_len >= state->native_write_stripe_min_bytes) {
		struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS] = {};
		u32 path_count;
		u32 i;

		mutex_lock(&state->lock);
		path_count = tbv_collect_native_data_paths_for_qp_locked(
			tqp, paths, ARRAY_SIZE(paths));
		mutex_unlock(&state->lock);
		if (path_count > 1) {
			u32 idx = req->psn % path_count;

			path = paths[idx];
			selected_ref = true;
			for (i = 0; i < path_count; i++) {
				if (i != idx)
					tbv_release_path_refs(&paths[i], 1);
			}
		} else {
			tbv_release_path_refs(paths, path_count);
			path = tbv_select_read_response_path(state, tqp,
							     ctx->rx_path,
							     &selected_ref);
		}
	} else {
		path = tbv_select_read_response_path(state, tqp, ctx->rx_path,
						     &selected_ref);
	}
	if (!path)
		return -ENOTCONN;
	if (!selected_ref) {
		path = tbv_path_get_for_response(path);
		if (!path)
			return -ENOTCONN;
	}

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job) {
		tbv_release_path_refs(&path, 1);
		return -ENOMEM;
	}

	tbv_read_resp_ctx_get(ctx);
	job->read_resp = ctx;
	job->path = path;
	job->first_frag = 0;
	job->frag_stride = 1;
	job->nfrags = nfrags;

	spin_lock_irqsave(&path->build_lock, flags);
	list_add_tail(&job->node, &path->build_jobs);
	spin_unlock_irqrestore(&path->build_lock, flags);
	queue_delayed_work(state->workqueue ? state->workqueue :
			   system_unbound_wq, &path->build_work, 0);
	return 0;
}

static void tbv_qp_dispatch_deferred_read_resps(struct tbv_qp *tqp)
{
	for (;;) {
		struct tbv_read_resp_ctx *ctx = NULL;
		struct tbv_read_resp_ctx *pos;
		unsigned long flags;
		u32 gen = 0;
		int ret;

		spin_lock_irqsave(&tqp->lock, flags);
		if (!tqp->closing && tqp->state != IB_QPS_RESET &&
		    tqp->state != IB_QPS_ERR && tqp->route_dst) {
			list_for_each_entry(pos, &tqp->pending_read_resps, node) {
				if (!pos->pace_deferred || pos->closing)
					continue;
				if (!tbv_qp_pace_can_admit_locked(
					    tqp->read_resp_inflight,
					    tqp->read_resp_window, pos->nfrags))
					break;
				pos->pace_deferred = false;
				tbv_pace_charge_locked(
					&tqp->read_resp_inflight,
					&pos->pace_charged, pos->nfrags,
					&pos->sent_ns);
				tbv_read_resp_ctx_get(pos);
				gen = tqp->reset_gen;
				ctx = pos;
				break;
			}
		}
		spin_unlock_irqrestore(&tqp->lock, flags);
		if (!ctx)
			break;

		ret = tbv_send_read_response_ctx(ctx);
		if (!ret) {
			tbv_qp_note_read_resp_sent(tqp, ctx);
		} else if (ret == -ENOMEM) {
			atomic64_inc(&tqp->owner->data_rx_read_req_resp_busy);
			tbv_qp_arm_read_resp_timeout(tqp, ctx);
		} else {
			struct tbv_read_resp_ctx *taken;

			atomic64_inc(&tqp->owner->data_rx_read_req_resp_error);
			taken = tbv_qp_take_read_resp(tqp, ctx->req.psn, gen);
			if (taken)
				tbv_read_resp_ctx_put(taken);
			if (gen == tbv_qp_reset_gen(tqp))
				tbv_send_read_status_on_path(
					tqp, ctx->rx_path, ctx->req.src_qp,
					ctx->req.dest_qp, ctx->req.psn,
					ctx->req.imm_data, ret);
		}
		tbv_read_resp_ctx_put(ctx);
		if (ret == -ENOMEM)
			break;
	}
}

static void tbv_read_req_workfn(struct work_struct *work)
{
	struct tbv_read_req_work *req_work =
		container_of(work, struct tbv_read_req_work, work);
	struct tbv_native_data_header *req = &req_work->hdr;
	struct tbv_state *state = req_work->state;
	struct tbv_qp *tqp = req_work->tqp;
	struct tbv_path *rx_path = req_work->rx_path;
	struct tbv_mr *mr;
	u64 addr;
	int ret = 0;

	if (!READ_ONCE(state->verbs_registered) ||
	    req_work->gen != tbv_qp_reset_gen(tqp))
		goto out_free;

	if (!(tqp->attr.qp_access_flags & IB_ACCESS_REMOTE_READ)) {
		atomic64_inc(&state->data_rx_read_req_no_access);
		ret = -EACCES;
		goto out_put_qp_status;
	}

	mr = tbv_mr_get(state, req->rkey);
	if (!mr) {
		atomic64_inc(&state->data_rx_read_req_no_mr);
		ret = -EACCES;
		goto out_put_qp_status;
	}
	if (mr->base.pd != tqp->base.pd ||
	    !(mr->access & IB_ACCESS_REMOTE_READ)) {
		atomic64_inc(&state->data_rx_read_req_mr_access);
		ret = -EACCES;
		goto out_put_mr_status;
	}
	if (req->imm_data > TBV_NATIVE_DATA_MAX_MSG_SIZE) {
		atomic64_inc(&state->data_rx_read_req_too_large);
		ret = -EMSGSIZE;
		goto out_put_mr_status;
	}
	ret = tbv_umem_iova_to_addr(mr, req->remote_addr, req->imm_data,
				    &addr);
	if (ret) {
		atomic64_inc(&state->data_rx_read_req_bad_iova);
		goto out_put_mr_status;
	}

	if (!req->imm_data) {
		if (req_work->gen == tbv_qp_reset_gen(tqp))
			tbv_send_read_status_on_path(tqp, rx_path, req->src_qp,
						     req->dest_qp, req->psn,
						     0, 0);
		goto out_put_mr;
	}

		{
			struct tbv_read_resp_ctx *resp;
			struct tbv_read_resp_ctx *taken;
			bool send_now = false;
			int snapshot_status = 0;

			resp = tbv_read_resp_ctx_alloc(tqp, mr, rx_path, req,
						       &snapshot_status);
			if (!resp) {
				if (snapshot_status == -ENOMEM)
					atomic64_inc(&state->data_rx_read_req_alloc_error);
				else
					atomic64_inc(&state->data_rx_read_req_bad_iova);
				ret = snapshot_status ?: -ENOMEM;
				goto out_send_status;
			}

		if (!tbv_qp_queue_read_resp(tqp, resp, req_work->gen,
					    &send_now)) {
			tbv_read_resp_ctx_put(resp);
			goto out_put_mr;
		}
		if (send_now) {
			ret = tbv_send_read_response_ctx(resp);
			if (!ret)
				tbv_qp_note_read_resp_sent(tqp, resp);
			if (ret) {
				if (ret == -ENOMEM) {
					/*
					 * Transient responder TX pressure: keep the
					 * response queued and let the retry timer send it.
					 */
					atomic64_inc(&state->data_rx_read_req_resp_busy);
					tbv_qp_arm_read_resp_timeout(tqp, resp);
					ret = 0;
				} else {
					taken = tbv_qp_take_read_resp(tqp, req->psn,
								      req_work->gen);
					if (taken) {
						tbv_read_resp_ctx_put(taken);
						if (READ_ONCE(tqp->route_dst))
							tbv_qp_dispatch_deferred_read_resps(tqp);
					}
				}
			}
		}
		tbv_read_resp_ctx_put(resp);
	}
	if (ret) {
		if (ret == -ENOMEM)
			atomic64_inc(&state->data_rx_read_req_resp_busy);
		else
			atomic64_inc(&state->data_rx_read_req_resp_error);
out_send_status:
		if (req_work->gen == tbv_qp_reset_gen(tqp))
			tbv_send_read_status_on_path(tqp, rx_path, req->src_qp,
						     req->dest_qp, req->psn,
						     req->imm_data, ret);
	}

out_put_mr:
	tbv_mr_put(mr);
	goto out_free;

out_put_mr_status:
	tbv_mr_put(mr);
out_put_qp_status:
	if (req_work->gen == tbv_qp_reset_gen(tqp))
		tbv_send_read_status_on_path(tqp, rx_path, req->src_qp,
					     req->dest_qp, req->psn,
					     req->imm_data, ret);
out_free:
	tbv_qp_put(tqp);
	tbv_path_put_response(rx_path);
	kfree(req_work);
}

static void tbv_rx_queue_rdma_read_req_work(
	struct tbv_state *state, struct tbv_qp *tqp,
	const struct tbv_native_data_header *hdr, struct tbv_path *rx_path,
	u32 rx_gen)
{
	struct tbv_read_req_work *work;

	work = kzalloc(sizeof(*work), GFP_ATOMIC);
	if (!work) {
		if (rx_gen == tbv_qp_reset_gen(tqp))
			tbv_send_read_status_on_path(tqp, rx_path, hdr->src_qp,
						     hdr->dest_qp, hdr->psn,
						     hdr->imm_data, -ENOMEM);
		return;
	}
	if (!tbv_qp_get_live(tqp)) {
		kfree(work);
		return;
	}
	INIT_WORK(&work->work, tbv_read_req_workfn);
	work->state = state;
	work->tqp = tqp;
	work->rx_path = tbv_path_get_for_response(rx_path);
	work->hdr = *hdr;
	work->gen = rx_gen;
	queue_work(state->workqueue ? state->workqueue : system_unbound_wq,
		   &work->work);
}

static void tbv_rx_handle_rdma_read_req(struct tbv_state *state,
					struct tbv_qp *tqp,
					const struct tbv_native_data_header *hdr,
					struct tbv_path *rx_path, u32 rx_gen)
{
	u32 psn = hdr->psn & TBV_PSN_MASK;
	s32 delta;
	bool queue = false;

	if (hdr->length || !(hdr->flags & TBV_NATIVE_DATA_F_LAST) ||
	    (hdr->flags & ~(TBV_NATIVE_DATA_F_LAST |
			    TBV_NATIVE_DATA_F_CONGESTED))) {
		tbv_rx_bad_header_note(state, rx_path,
				       &state->data_rx_bad_header_read_req,
				       "read_req", hdr,
				       TBV_NATIVE_DATA_HDR_SIZE + hdr->length, 0);
		tbv_send_read_status_on_path(tqp, rx_path, hdr->src_qp,
					     hdr->dest_qp, hdr->psn,
					     hdr->imm_data, -EINVAL);
		return;
	}

	if (!tbv_rx_lock_gen(tqp, rx_gen))
		return;
	delta = tbv_psn_delta(psn, tqp->rx_expected_psn);
	if (delta < 0) {
		tbv_rx_buffer_read_req_locked(state, tqp, rx_path, hdr, psn,
					      rx_gen);
	} else if (delta > 0 || tqp->rx_msg.active || tqp->rx_write.active ||
		   tbv_rx_reorder_find(tqp, psn)) {
		tbv_rx_buffer_read_req_locked(state, tqp, rx_path, hdr, psn,
					      rx_gen);
	} else {
		tqp->rx_expected_psn = tbv_psn_next(psn);
		tbv_rx_drain_reorder_locked(state, tqp, rx_path);
		queue = true;
	}
	mutex_unlock(&tqp->rx_lock);

	if (queue)
		tbv_rx_queue_rdma_read_req_work(state, tqp, hdr, rx_path,
						rx_gen);
}

static void tbv_rx_handle_rdma_read_resp(struct tbv_state *state,
					 struct tbv_qp *tqp,
					 const struct tbv_native_data_header *hdr,
					 const void *payload,
					 struct tbv_path *rx_path, u32 rx_gen)
{
	struct tbv_read_ctx *read;
	enum tbv_read_resp_action action;
	u32 next_received;
	u32 frag_idx;
	u32 frag_count;
	u32 taken;
	bool last = hdr->flags & TBV_NATIVE_DATA_F_LAST;
	bool congested = !!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED);
	int ret = 0;

	read = tbv_qp_find_read_get(tqp, hdr->psn, rx_gen);
	if (!read) {
		if (rx_gen != tbv_qp_reset_gen(tqp)) {
			atomic64_inc(&state->data_rx_unconnected_qp);
			return;
		}
		atomic64_inc(&state->data_rx_read_resp_duplicate);
		tbv_send_read_ack_on_path(tqp, rx_path, hdr->src_qp,
					  hdr->dest_qp, hdr->psn,
					  TBV_NATIVE_READ_ACK_OK, congested);
		return;
	}

	mutex_lock(&read->data_lock);
	if (hdr->rkey) {
		atomic64_inc(&state->data_rx_read_resp_remote_error);
		ret = -EIO;
		goto complete_ack;
	}
	if (hdr->remote_addr ||
	    hdr->imm_data != read->total_len ||
	    check_add_overflow(hdr->frag_offset, hdr->length,
			       &next_received) ||
	    next_received > read->total_len ||
	    (hdr->flags & ~(TBV_NATIVE_DATA_F_LAST |
			    TBV_NATIVE_DATA_F_SOLICITED |
			    TBV_NATIVE_DATA_F_CONGESTED)) ||
	    !tbv_rx_fragment_shape(read->total_len, hdr->frag_offset,
				   hdr->length, last, &frag_idx, &frag_count)) {
		atomic64_inc(&state->data_rx_read_resp_bad_header);
		ret = -EINVAL;
		goto complete_ack;
	}
	if (congested)
		read->congested = true;
	action = tbv_read_resp_classify(read->received, read->retry_sent,
					hdr->frag_offset);
	if (action == TBV_READ_RESP_DUPLICATE) {
		atomic64_inc(&state->data_rx_read_resp_duplicate);
		mutex_unlock(&read->data_lock);
		tbv_read_ctx_put(read);
		return;
	}
	if (action != TBV_READ_RESP_IN_ORDER) {
		atomic64_inc(&state->data_rx_read_resp_gap);
		ret = tbv_read_resp_store_frag_locked(read, hdr->frag_offset,
						      payload, hdr->length);
		if (ret == -EIO) {
			atomic64_inc(&state->data_rx_read_resp_bad_header);
			goto complete_ack;
		}
		if (action == TBV_READ_RESP_GAP_RETRY) {
			read->retry_sent = true;
			tbv_send_read_ack_on_path(tqp, rx_path, hdr->src_qp,
						  hdr->dest_qp, hdr->psn,
						  TBV_NATIVE_READ_ACK_RETRY,
						  read->congested);
		}
		mutex_unlock(&read->data_lock);
		tbv_read_ctx_put(read);
		return;
	}

	ret = tbv_copy_to_read_segments(read, hdr->frag_offset, payload,
					hdr->length);
	if (ret) {
		atomic64_inc(&state->data_rx_read_resp_copy_error);
		goto complete_ack;
	}

	taken = read->received;
	read->received = next_received;
	ret = tbv_read_resp_drain_frags_locked(read);
	if (ret) {
		atomic64_inc(&state->data_rx_read_resp_copy_error);
		goto complete_ack;
	}
	if (tbv_read_resp_advanced(taken, read->received)) {
		read->retry_sent = false;
		tbv_qp_restart_read_timeout(tqp, read);
	}
	if (read->received != read->total_len) {
		mutex_unlock(&read->data_lock);
		tbv_read_ctx_put(read);
		return;
	}

complete_ack:
	tbv_send_read_ack_on_path(tqp, rx_path, hdr->src_qp, hdr->dest_qp,
				  hdr->psn, ret ? TBV_NATIVE_READ_ACK_ERROR :
						 TBV_NATIVE_READ_ACK_OK,
				  read->congested);
	tbv_qp_complete_read_ordered(tqp, read, ret);
	mutex_unlock(&read->data_lock);
	tbv_read_ctx_put(read);
	if (READ_ONCE(tqp->route_dst))
		tbv_qp_release_held_sends(tqp);
	tbv_qp_dispatch_pending_reads(tqp, NULL);
}

/*
 * Notes the host @sgid, the sender of a MAD that came in on @rx_path, is
 * on: the host at the far end of that link, unless the frame was relayed
 * from a third host (routed), or the link is a software loopback or a
 * loop cable back to this host. Every MAD goes to one device's GSI QP
 * (tbv_mad_ibdev_locked()), whose own link need not lead to the sender;
 * a reply to a GID no host lists in HOST_INFO goes where the request came
 * from this way (tbv_resolve_dest_host_locked()); this holds for any
 * number of hosts.
 */
static void tbv_rx_note_mad_src(struct tbv_state *state,
				struct tbv_path *rx_path,
				const struct tbv_native_data_header *hdr,
				const union ib_gid *sgid)
{
	struct tbv_peer *peer;

	if (hdr->routed || !rx_path->rail)
		return;
	peer = rx_path->rail->peer;
	mutex_lock(&state->lock);
	if (peer && peer->xd && peer->remote_host_known &&
	    !tbv_peer_is_self_locked(peer))
		tbv_mad_src_note_locked(state, sgid, peer->remote_host_id);
	mutex_unlock(&state->lock);
}

static void tbv_rx_handle_mad(struct tbv_state *state, struct tbv_path *rx_path,
			      const struct tbv_native_data_header *hdr,
			      const void *payload)
{
	struct tbv_qp *tqp;
	struct tbv_cq *recv_cq;
	struct tbv_recv_wqe wqe;
	struct ib_grh grh = {};
	struct ib_wc wc = {};
	union ib_gid sgid;
	union ib_gid dgid;
	const void *mad;
	void *dst = NULL;
	u16 pkey_index;
	u32 mad_len;
	enum ib_wc_status status = IB_WC_SUCCESS;
	int ret;

	if (!rx_path || hdr->flags != TBV_NATIVE_DATA_F_LAST ||
	    hdr->dest_qp != TBV_GSI_QPN || hdr->src_qp != TBV_GSI_QPN ||
	    hdr->imm_data != sizeof(struct ib_mad)) {
		tbv_rx_bad_header_note(state, rx_path,
				       &state->data_rx_bad_header_mad,
				       "mad_header", hdr,
				       TBV_NATIVE_DATA_HDR_SIZE + hdr->length, 0);
		return;
	}

	ret = tbv_gsi_meta_parse(payload, hdr->length, &sgid, &dgid,
				 &pkey_index, &mad, &mad_len);
	if (ret || mad_len != sizeof(struct ib_mad)) {
		tbv_rx_bad_header_note(state, rx_path,
				       &state->data_rx_bad_header_mad,
				       "mad_meta", hdr,
				       TBV_NATIVE_DATA_HDR_SIZE + hdr->length, ret);
		return;
	}

	tbv_rx_note_mad_src(state, rx_path, hdr, &sgid);
	tqp = tbv_path_get_gsi_qp(rx_path, &dgid);
	if (!tqp) {
		atomic64_inc(&state->data_rx_no_qp);
		return;
	}

	if (tbv_qp_pop_recv(tqp, &wqe) != TBV_RECV_POPPED) {
		atomic64_inc(&state->data_rx_no_recv);
		tbv_qp_put(tqp);
		return;
	}

	if (wqe.length < sizeof(grh) + mad_len) {
		status = IB_WC_LOC_LEN_ERR;
	} else if (!tbv_qp_accepts_kernel_dma_lkey(tqp, wqe.lkey)) {
		status = IB_WC_LOC_PROT_ERR;
	} else {
		dst = ib_virt_dma_to_ptr(wqe.addr);
		if (!dst) {
			status = IB_WC_LOC_PROT_ERR;
		} else {
			grh.version_tclass_flow = cpu_to_be32(6 << 28);
			grh.paylen = cpu_to_be16(mad_len);
			grh.next_hdr = IPPROTO_UDP;
			grh.hop_limit = 0xff;
			grh.sgid = sgid;
			grh.dgid = dgid;
			memcpy(dst, &grh, sizeof(grh));
			memcpy((u8 *)dst + sizeof(grh), mad, mad_len);
		}
	}

	recv_cq = container_of(tqp->base.recv_cq, struct tbv_cq, base);
	tbv_wc_set_recv_wr(&wc, &wqe);
	wc.status = status;
	wc.opcode = IB_WC_RECV;
	wc.qp = &tqp->base;
	wc.byte_len = status == IB_WC_SUCCESS ? sizeof(grh) + mad_len : 0;
	wc.src_qp = hdr->src_qp;
	wc.wc_flags = IB_WC_GRH | IB_WC_WITH_NETWORK_HDR_TYPE;
	/*
	 * The receiving device's own identity, which ib_cm takes for the
	 * connection: its one port, the index of the default P_Key in its
	 * own table (tbv_query_pkey(); the sender's @pkey_index indexes the
	 * sender's), and, from the GRH, @dgid, which ib_cm looks up in its
	 * GID table: the device holds the RoCE netdev's GIDs
	 * (tbv_mad_ibdev_locked()), each at one index while it is
	 * registered, kept without a link or not.
	 */
	wc.pkey_index = 0;
	wc.port_num = 1;
	wc.network_hdr_type = RDMA_NETWORK_IPV6;
	tbv_cq_push(recv_cq, &wc);
	tbv_qp_put(tqp);
}

void tbv_ibdev_rx_native_frame(struct tbv_state *state,
			       struct tbv_path *rx_path,
			       const struct tbv_native_data_header *hdr,
			       const void *payload)
{
	struct tbv_qp *tqp;
	enum tbv_rx_endpoint_status endpoint_status;
	u32 rx_gen;

	if (!state || !state->verbs_registered)
		return;

	switch (hdr->opcode) {
	case TBV_NATIVE_DATA_OP_SEND_ACK:
	case TBV_NATIVE_DATA_OP_RDMA_READ_ACK:
	case TBV_NATIVE_DATA_OP_RECV_CREDIT:
	case TBV_NATIVE_DATA_OP_RDMA_READ_REQ:
	case TBV_NATIVE_DATA_OP_RDMA_READ_RESP:
	case TBV_NATIVE_DATA_OP_SEND:
	case TBV_NATIVE_DATA_OP_SEND_IMM:
	case TBV_NATIVE_DATA_OP_RDMA_WRITE:
	case TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM:
	case TBV_NATIVE_DATA_OP_MAD:
		break;
	default:
		tbv_rx_bad_header_note(state, rx_path,
				       &state->data_rx_bad_header_opcode,
				       "opcode", hdr,
				       TBV_NATIVE_DATA_HDR_SIZE + hdr->length, 0);
		return;
	}

	if (hdr->opcode == TBV_NATIVE_DATA_OP_MAD) {
		tbv_rx_handle_mad(state, rx_path, hdr, payload);
		return;
	}

	tqp = tbv_qp_get_by_num(state, hdr->dest_qp);
	if (!tqp) {
		atomic64_inc(&state->data_rx_no_qp);
		return;
	}

	if (hdr->routed && state->route) {
		u16 dst = READ_ONCE(tqp->route_dst);

		atomic64_inc(&state->route->endpoint_rx);
		/* A routed QP takes routed frames only from its destination. */
		if (dst && hdr->route_src != dst) {
			atomic64_inc(&state->route->endpoint_rx_bad_src);
			atomic64_inc(&state->data_rx_bad_peer);
			tbv_qp_put(tqp);
			return;
		}
	}

	if (hdr->opcode == TBV_NATIVE_DATA_OP_RECV_CREDIT) {
		atomic64_inc(&state->data_rx_ack);
		if (!hdr->imm_data) {
			tbv_rx_bad_header_note(state, rx_path,
					       &state->data_rx_bad_header_recv_credit,
					       "recv_credit", hdr,
					       TBV_NATIVE_DATA_HDR_SIZE +
					       hdr->length, 0);
			tbv_qp_put(tqp);
			return;
		}

		endpoint_status = tbv_qp_accept_recv_credit(tqp, hdr);
		if (endpoint_status != TBV_RX_ENDPOINT_OK) {
			if (endpoint_status == TBV_RX_ENDPOINT_QP_ERROR)
				atomic64_inc(&state->data_rx_qp_error);
			else if (endpoint_status == TBV_RX_ENDPOINT_UNCONNECTED)
				atomic64_inc(&state->data_rx_unconnected_qp);
			else
				atomic64_inc(&state->data_rx_bad_peer);
			tbv_qp_put(tqp);
			return;
		}

		wake_up_all(&tqp->credit_wait);
		tbv_qp_schedule_timeout_now(tqp);
		tbv_qp_put(tqp);
		return;
	}

	endpoint_status = tbv_qp_validate_native_endpoint(tqp, hdr, &rx_gen);
	if (endpoint_status != TBV_RX_ENDPOINT_OK) {
		if (endpoint_status == TBV_RX_ENDPOINT_UNCONNECTED)
			atomic64_inc(&state->data_rx_unconnected_qp);
		else if (endpoint_status == TBV_RX_ENDPOINT_QP_ERROR)
			atomic64_inc(&state->data_rx_qp_error);
		else
			atomic64_inc(&state->data_rx_bad_peer);
		tbv_qp_put(tqp);
		return;
	}

	if (hdr->opcode == TBV_NATIVE_DATA_OP_SEND_ACK) {
		LIST_HEAD(acked);
		struct tbv_send_ctx *matched_send = NULL;
		int status;
		bool saw_ack = false;
		bool completed_ack = false;
		bool completed_error = false;
		u32 gen = rx_gen;

		atomic64_inc(&state->data_rx_ack);
		mutex_lock(&tqp->ack_lock);
		/* The old peer's ACK, validated before a reset. */
		if (gen != tbv_qp_reset_gen(tqp)) {
			mutex_unlock(&tqp->ack_lock);
			atomic64_inc(&state->data_rx_unconnected_qp);
			tbv_qp_put(tqp);
			return;
		}
		switch (hdr->imm_data) {
		case TBV_NATIVE_SEND_ACK_OK:
			status = 0;
			saw_ack = tbv_qp_complete_send_ordered(
				tqp, hdr->psn, status,
				!!(hdr->flags & TBV_NATIVE_DATA_F_CONGESTED),
				&acked, &matched_send, NULL);
			break;
		case TBV_NATIVE_SEND_ACK_RNR:
			status = -EAGAIN;
			atomic64_inc(&state->data_rx_ack_rnr);
			saw_ack = tbv_qp_note_rnr_ack(tqp, hdr->psn,
						      &acked, &matched_send);
			break;
		case TBV_NATIVE_SEND_ACK_ERROR:
			status = -EIO;
			saw_ack = tbv_qp_complete_send_ordered(
				tqp, hdr->psn, status, false, &acked,
				&matched_send, NULL);
			break;
		default:
			mutex_unlock(&tqp->ack_lock);
			tbv_rx_bad_header_note(state, rx_path,
					       &state->data_rx_bad_header_ack,
					       "send_ack", hdr,
					       TBV_NATIVE_DATA_HDR_SIZE +
					       hdr->length, 0);
			tbv_qp_put(tqp);
			return;
		}
		if (matched_send) {
			tbv_note_matched_send_ack(state, hdr, matched_send);
			tbv_send_ctx_put(matched_send);
		}
		if (!saw_ack) {
			if (tbv_qp_ack_is_late_duplicate(tqp, hdr->psn))
				atomic64_inc(&state->data_rx_late_ack);
			else
				atomic64_inc(&state->data_rx_ack_miss);
		}
		while (!list_empty(&acked)) {
			struct tbv_send_ctx *send =
				list_first_entry(&acked, struct tbv_send_ctx,
						 node);

			list_del_init(&send->node);
			completed_ack = true;
			if (send->completion_status)
				completed_error = true;
			if (send->completion_status == -EAGAIN)
				atomic64_inc(&state->data_wr_rnr_retry_exhausted);
			tbv_send_complete(send, send->completion_status);
			tbv_send_ctx_put(send);
		}
		mutex_unlock(&tqp->ack_lock);
		if (completed_error && completed_ack)
			tbv_qp_mark_error_gen(tqp, gen);
		if (saw_ack && READ_ONCE(tqp->route_dst)) {
			tbv_qp_release_held_sends(tqp);
			tbv_qp_dispatch_pending_reads(tqp, NULL);
		}
		tbv_qp_put(tqp);
		return;
	}

	if (hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_READ_ACK) {
		struct tbv_read_resp_ctx *ctx;

		atomic64_inc(&state->data_rx_ack);
		tbv_count_rx_read_ack(state, hdr->imm_data);
		if (hdr->imm_data == TBV_NATIVE_READ_ACK_RETRY) {
			tbv_qp_retry_read_resp(tqp, hdr->psn, rx_gen);
		} else {
			ctx = tbv_qp_take_read_resp(tqp, hdr->psn, rx_gen);
			if (ctx) {
				if (hdr->imm_data == TBV_NATIVE_READ_ACK_OK &&
				    READ_ONCE(tqp->route_dst)) {
					unsigned long flags;
					bool congested = !!(hdr->flags &
						TBV_NATIVE_DATA_F_CONGESTED);

					spin_lock_irqsave(&tqp->lock, flags);
					if (!ctx->retries && ctx->sent_ns)
						tbv_pace_update_rtt_locked(
							tqp, ctx->sent_ns);
					tbv_pace_aimd_locked(
						tqp, &tqp->read_resp_window,
						&tqp->read_resp_acked_frames,
						&tqp->read_resp_last_reduce_ns,
						tqp->pace_max_window,
						ctx->nfrags, congested,
						!ctx->retries &&
						!ctx->rerequested);
					spin_unlock_irqrestore(&tqp->lock, flags);
				}
				tbv_read_resp_ctx_put(ctx);
				if (READ_ONCE(tqp->route_dst))
					tbv_qp_dispatch_deferred_read_resps(tqp);
			}
		}
		tbv_qp_put(tqp);
		return;
	}

	if (hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_READ_REQ) {
		tbv_rx_handle_rdma_read_req(state, tqp, hdr, rx_path, rx_gen);
		tbv_qp_put(tqp);
		return;
	}

	if (hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_READ_RESP) {
		tbv_rx_handle_rdma_read_resp(state, tqp, hdr, payload, rx_path,
					     rx_gen);
		tbv_qp_put(tqp);
		return;
	}

	atomic64_inc(&state->data_rx_send);
	if (hdr->opcode == TBV_NATIVE_DATA_OP_SEND)
		atomic64_inc(&state->data_rx_op_send);
	else if (hdr->opcode == TBV_NATIVE_DATA_OP_SEND_IMM)
		atomic64_inc(&state->data_rx_op_send_imm);
	else if (hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM)
		atomic64_inc(&state->data_rx_op_write_imm);
	else
		atomic64_inc(&state->data_rx_op_write);

	if (hdr->opcode == TBV_NATIVE_DATA_OP_SEND ||
	    hdr->opcode == TBV_NATIVE_DATA_OP_SEND_IMM)
		tbv_rx_handle_send_fragment(state, tqp, hdr, payload,
					    rx_path, rx_gen);
	else
		tbv_rx_handle_rdma_write_fragment(state, tqp, hdr, payload,
						  rx_path, rx_gen);
	tbv_qp_put(tqp);
}

void tbv_ibdev_rx_frame(struct tbv_state *state, struct tbv_path *rx_path,
			const void *data, u32 len)
{
	struct tbv_native_data_header hdr;
	const u8 *payload;
	int ret;

	if (!state || !state->verbs_registered)
		return;

	ret = tbv_native_data_parse_header(data, len, &hdr);
	if (ret) {
		tbv_rx_bad_header_parse_note(state, rx_path, data, len, ret);
		return;
	}
	if (hdr.length > len - TBV_NATIVE_DATA_HDR_SIZE) {
		tbv_rx_bad_header_note(state, rx_path,
				       &state->data_rx_bad_header_len,
				       "frame_len", &hdr, len, 0);
		return;
	}

	payload = (const u8 *)data + TBV_NATIVE_DATA_HDR_SIZE;
	tbv_ibdev_rx_native_frame(state, rx_path, &hdr, payload);
}

struct tbv_dmabuf_recv_ctx {
	struct tbv_qp *tqp;
	struct tbv_mr *mr;
	struct tbv_recv_wqe wqe;
	struct tbv_native_data_header hdr;
	u64 address;
	/* A pre-armed credit inspects the head WQE without consuming it. */
	u64 recv_popped;
	/* The reset generation it was validated in. */
	u32 gen;
	bool has_recv;
	bool peeked;
};

static bool tbv_dmabuf_send_alive(void *context)
{
	struct tbv_send_ctx *send = context;
	struct tbv_qp *tqp = send->tqp;

	return tbv_qp_allows_post(tqp) &&
	       send->gen == tbv_qp_reset_gen(tqp) &&
	       !tbv_send_is_completed(send);
}

static int tbv_dmabuf_send_copy(void *context, u32 offset, void *data,
				u32 bytes, bool to_mr)
{
	struct tbv_send_ctx *send = context;
	u32 copied = 0;
	int i;

	if (to_mr || offset > send->total_len || bytes > send->total_len - offset)
		return -EINVAL;
	for (i = 0; i < send->nsegs && copied < bytes; i++) {
		struct tbv_send_segment *seg = &send->segs[i];
		u32 chunk;
		int ret;

		if (offset >= seg->length) {
			offset -= seg->length;
			continue;
		}
		chunk = min_t(u32, seg->length - offset, bytes - copied);
		if (!seg->mr) {
			const void *src = ib_virt_dma_to_ptr(seg->addr + offset);

			if (!src)
				return -EFAULT;
			memcpy(data + copied, src, chunk);
			ret = 0;
		} else {
			ret = tbv_umem_copy_from_iova(seg->mr,
				seg->mr->virt_addr + seg->addr - seg->mr->start + offset,
				data + copied, chunk);
		}
		if (ret)
			return ret;
		copied += chunk;
		offset = 0;
	}
	return copied == bytes ? 0 : -EFAULT;
}

static int tbv_dmabuf_send_finish(void *context, int status)
{
	struct tbv_send_ctx *send = context;
	struct tbv_qp *tqp = send->tqp;
	u32 gen = send->gen;
	LIST_HEAD(complete);
	bool stale;

	/* The worker's reference survives the ordered completion drain. Local
	 * descriptors and remote placement are both complete before success.
	 * A send numbered before a reset left with it (its PSN may be a new
	 * send's now): no completion, no error. A reset flushes the send
	 * queue under ack_lock, so none starts between check and match. */
	mutex_lock(&tqp->ack_lock);
	stale = gen != tbv_qp_reset_gen(tqp);
	if (!stale)
		tbv_qp_complete_send_ordered(tqp, send->psn, status, false,
					     &complete, NULL, NULL);
	while (!list_empty(&complete)) {
		struct tbv_send_ctx *pos = list_first_entry(&complete,
							 struct tbv_send_ctx, node);

		list_del_init(&pos->node);
		tbv_send_complete(pos, pos->completion_status);
		tbv_send_ctx_put(pos);
	}
	mutex_unlock(&tqp->ack_lock);
	if (!stale && status)
		tbv_qp_queue_error_gen(tqp, gen);
	else if (!stale)
		atomic64_inc(&tqp->owner->data_rx_ack);
	/* Drops exactly the reference and tx_pending reserved at submission.
	 * No timeout is armed for a send already removed from pending_sends. */
	tbv_send_tx_done(send, 0);
	return status;
}

static int tbv_dmabuf_post_send(struct tbv_send_ctx *ctx)
{
	struct tbv_dmabuf_buffer buffer = {
		.context = ctx,
		.wr_id = ctx->wr_id,
		.copy = tbv_dmabuf_send_copy,
		.alive = tbv_dmabuf_send_alive,
		.finish = tbv_dmabuf_send_finish,
	};
	struct tbv_native_data_header hdr = {
		.opcode = ctx->opcode,
		.flags = ctx->solicited ? TBV_NATIVE_DATA_F_SOLICITED : 0,
		.dest_qp = ctx->tqp->attr.dest_qp_num,
		.src_qp = ctx->tqp->base.qp_num,
		.psn = ctx->psn,
		.length = ctx->total_len,
		.imm_data = ctx->imm_data,
		.remote_addr = ctx->remote_addr,
		.rkey = ctx->rkey,
	};
	struct tbv_rail *rail;
	unsigned long flags;
	unsigned long timeout;
	int ret;

	if (ctx->nsegs == 1 && ctx->segs[0].mr && ctx->segs[0].mr->dmabuf) {
		buffer.mr = ctx->segs[0].mr->dmabuf;
		buffer.offset = ctx->segs[0].addr - ctx->segs[0].mr->start;
		atomic64_inc(&ctx->tqp->owner->data_wr_zcopy);
	} else if (ctx->nsegs == 1 && ctx->segs[0].mr &&
		   tbv_host_dma_eligible(ctx->segs[0].mr,
					 ctx->segs[0].addr - ctx->segs[0].mr->start,
					 ctx->total_len)) {
		buffer.host_mr = ctx->segs[0].mr;
		buffer.offset = ctx->segs[0].addr - ctx->segs[0].mr->start;
	} else {
		atomic64_inc(&ctx->tqp->owner->data_wr_copied);
	}
	spin_lock_irqsave(&ctx->tqp->lock, flags);
	timeout = tbv_qp_tx_timeout_jiffies_locked(ctx->tqp);
	spin_unlock_irqrestore(&ctx->tqp->lock, flags);
	/*
	 * A retry runs without post_lock: the QP may move meanwhile, and its
	 * old rail stays allocated only until an RCU grace period after that
	 * (tbv_qp_rail_same_host()).
	 */
	rcu_read_lock();
	rail = READ_ONCE(ctx->tqp->rail);
	if (rail && !refcount_inc_not_zero(&rail->refcnt))
		rail = NULL;
	rcu_read_unlock();
	tbv_send_ctx_get(ctx);
	atomic_inc(&ctx->tx_pending);
	ret = tbv_dmabuf_submit(ctx->tqp->owner, rail, &hdr, &buffer,
				ctx->max_retries, ctx->max_rnr_retries, timeout);
	if (ret) {
		atomic_dec(&ctx->tx_pending);
		tbv_send_ctx_put(ctx);
	}
	if (rail)
		tbv_rail_put(rail);
	return ret;
}

static bool tbv_dmabuf_recv_alive(void *context)
{
	struct tbv_dmabuf_recv_ctx *ctx = context;
	struct tbv_qp *tqp = ctx->tqp;

	return tbv_qp_allows_post(tqp) && ctx->gen == tbv_qp_reset_gen(tqp);
}

static int tbv_dmabuf_recv_copy(void *context, u32 offset, void *data,
				u32 bytes, bool to_mr)
{
	struct tbv_dmabuf_recv_ctx *ctx = context;

	if (!to_mr || offset > ctx->hdr.length || bytes > ctx->hdr.length - offset)
		return -EINVAL;
	return tbv_umem_copy_to_iova(ctx->mr, ctx->address + offset, data, bytes);
}

static int tbv_dmabuf_recv_finish(void *context, int status)
{
	struct tbv_dmabuf_recv_ctx *ctx = context;
	struct tbv_qp *tqp = ctx->tqp;
	u32 gen = ctx->gen;
	bool is_write = ctx->hdr.opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE ||
			ctx->hdr.opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	bool imm = ctx->hdr.opcode == TBV_NATIVE_DATA_OP_SEND_IMM ||
		   ctx->hdr.opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;

	if (ctx->peeked && !ctx->has_recv) {
		/* An unclaimed credit consumed no WQE and no PSN. */
		if (gen != tbv_qp_reset_gen(tqp))
			status = -ECANCELED;
		tbv_mr_put(ctx->mr);
		tbv_qp_put(tqp);
		kfree(ctx);
		return status;
	}
	mutex_lock(&tqp->rx_lock);
	if (gen != tbv_qp_reset_gen(tqp)) {
		/*
		 * A transfer that crossed a reset: its WQE went with the reset,
		 * without a WC, and the PSN state is the re-used QP's. Return
		 * -ECANCELED so the dmabuf engine sends no DONE and advances no
		 * credit.
		 */
		mutex_unlock(&tqp->rx_lock);
		status = -ECANCELED;
		goto out;
	}
	if (ctx->has_recv) {
		struct tbv_cq *cq = container_of(tqp->base.recv_cq, struct tbv_cq, base);
		struct ib_wc wc = {};

		tbv_wc_set_recv_wr(&wc, &ctx->wqe);
		wc.status = status == -ECANCELED ? IB_WC_WR_FLUSH_ERR :
			    status ? IB_WC_LOC_PROT_ERR : IB_WC_SUCCESS;
		wc.opcode = is_write && !status ? IB_WC_RECV_RDMA_WITH_IMM : IB_WC_RECV;
		wc.qp = &tqp->base;
		wc.src_qp = ctx->hdr.src_qp;
		wc.byte_len = status ? 0 : ctx->hdr.length;
		wc.port_num = 1;
		if (imm && !status) {
			wc.wc_flags = IB_WC_WITH_IMM;
			wc.ex.imm_data = cpu_to_be32(ctx->hdr.imm_data);
		}
		if (tbv_cq_push(cq, &wc))
			status = -ENOSPC;
	}
	tqp->rx_expected_psn = tbv_psn_next(ctx->hdr.psn);
	tbv_qp_ack_history_store_locked(tqp, ctx->hdr.psn,
		status ? TBV_NATIVE_SEND_ACK_ERROR : TBV_NATIVE_SEND_ACK_OK,
		!!(ctx->hdr.flags & TBV_NATIVE_DATA_F_CONGESTED));
	mutex_unlock(&tqp->rx_lock);
	if (status)
		tbv_qp_queue_error_gen(tqp, gen);
out:
	tbv_mr_put(ctx->mr);
	tbv_qp_put(tqp);
	kfree(ctx);
	return status;
}

int tbv_ibdev_dmabuf_begin(struct tbv_state *state, struct tbv_rail *rail,
			    const struct tbv_native_data_header *hdr,
			    struct tbv_dmabuf_buffer *buffer)
{
	struct tbv_dmabuf_recv_ctx *ctx;
	struct tbv_qp *tqp;
	bool is_write = hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE ||
			hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	bool needs_recv = !is_write || hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	enum tbv_recv_pop pop;
	u64 end, mr_end;
	int old_status;
	int ret = -EACCES;
	u32 gen;

	tqp = tbv_qp_get_by_num(state, hdr->dest_qp);
	if (!tqp)
		return -ENOENT;
	if (tqp->type != IB_QPT_RC || !tbv_qp_allows_post(tqp) ||
	    tbv_qp_validate_native_endpoint(tqp, hdr, &gen) != TBV_RX_ENDPOINT_OK ||
	    !tbv_qp_rail_same_host(tqp, rail)) {
		tbv_qp_put(tqp);
		return -EACCES;
	}
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		tbv_qp_put(tqp);
		return -ENOMEM;
	}
	ctx->tqp = tqp;
	ctx->hdr = *hdr;
	ctx->gen = gen;
	if (!tbv_rx_lock_gen(tqp, gen)) {
		tbv_qp_put(tqp);
		kfree(ctx);
		return -EACCES;
	}
	if (hdr->psn != tqp->rx_expected_psn) {
		ret = tbv_qp_ack_history_lookup_locked(tqp, hdr->psn,
						       &old_status, NULL) ?
			(old_status == TBV_NATIVE_SEND_ACK_OK ? TBV_DMABUF_DONE : -EIO) :
			TBV_DMABUF_BUSY;
		goto fail;
	}
	if (is_write) {
		ctx->mr = tbv_mr_get(state, hdr->rkey);
		ctx->address = hdr->remote_addr;
		if (!(READ_ONCE(tqp->attr.qp_access_flags) & IB_ACCESS_REMOTE_WRITE) ||
		    !ctx->mr || ctx->mr->base.pd != tqp->base.pd ||
		    !(ctx->mr->access & IB_ACCESS_REMOTE_WRITE))
			goto fail;
	}
	if (needs_recv) {
		/* In ERR the frame is refused unanswered, as above. */
		pop = tbv_qp_pop_recv(tqp, &ctx->wqe);
		if (pop != TBV_RECV_POPPED) {
			if (pop == TBV_RECV_EMPTY)
				ret = TBV_DMABUF_RNR;
			goto fail;
		}
		ctx->has_recv = true;
		if (!is_write && hdr->length) {
			ctx->mr = tbv_mr_get(state, ctx->wqe.lkey);
			if (!ctx->mr || ctx->mr->base.pd != tqp->base.pd ||
			    !(ctx->mr->access & IB_ACCESS_LOCAL_WRITE) ||
			    hdr->length > ctx->wqe.length)
				goto fail;
			ctx->address = ctx->mr->virt_addr + ctx->wqe.addr - ctx->mr->start;
		}
	}
	if ((is_write || hdr->length) && (!ctx->mr || ctx->mr->dma_mr ||
	    check_add_overflow(ctx->address, (u64)hdr->length, &end) ||
	    check_add_overflow(ctx->mr->virt_addr, ctx->mr->length, &mr_end) ||
	    ctx->address < ctx->mr->virt_addr || end > mr_end ||
	    (ctx->mr->dmabuf && (ctx->address - ctx->mr->virt_addr) % SZ_4K)))
		goto fail;
	/* Sub-32-byte raw tails overwrote GPU guard bytes on the test NHIs.
	 * Reject them before arming DMA; host staging copies only logical bytes.
	 * RX frame buffers are always 4 KiB in NHI hardware. Even a short
	 * logical tail needs a complete registered page, and SEND must reserve
	 * that page in its receive WQE. TX still sends only the logical bytes. */
	if (ctx->mr && ctx->mr->dmabuf &&
	    (hdr->length % 32 || ALIGN(hdr->length, SZ_4K) > mr_end - ctx->address ||
	     (!is_write && ALIGN(hdr->length, SZ_4K) > ctx->wqe.length)))
		goto fail;
	*buffer = (struct tbv_dmabuf_buffer) {
		.mr = ctx->mr ? ctx->mr->dmabuf : NULL,
		.offset = ctx->mr ? ctx->address - ctx->mr->virt_addr : 0,
		.owner = tqp,
		.context = ctx,
		.copy = tbv_dmabuf_recv_copy,
		.alive = tbv_dmabuf_recv_alive,
		.finish = tbv_dmabuf_recv_finish,
	};
	if (tbv_host_dma_eligible(ctx->mr, buffer->offset, hdr->length))
		buffer->host_mr = ctx->mr;
	mutex_unlock(&tqp->rx_lock);
	return 0;
fail:
	mutex_unlock(&tqp->rx_lock);
	if (ctx->has_recv) {
		tbv_dmabuf_recv_finish(ctx, ret);
	} else {
		tbv_mr_put(ctx->mr);
		tbv_qp_put(tqp);
		kfree(ctx);
	}
	return ret;
}

/*
 * Pre-arm the head receive WQE of a GPU or opted-in direct host SEND stream. Validates exactly as
 * tbv_ibdev_dmabuf_begin() for a SEND of hdr->length at the QP's expected
 * PSN, which it returns in hdr->psn, but leaves the WQE posted. Returns
 * -EAGAIN with buffer->owner set (no reference) when the RQ is empty.
 */
int tbv_ibdev_dmabuf_peek(struct tbv_state *state, struct tbv_rail *rail,
			  struct tbv_native_data_header *hdr,
			  struct tbv_dmabuf_buffer *buffer)
{
	struct tbv_dmabuf_recv_ctx *ctx;
	struct tbv_qp *tqp;
	unsigned long flags;
	u64 end, mr_end;
	int ret = -EACCES;
	u32 gen;

	if ((hdr->opcode != TBV_NATIVE_DATA_OP_SEND &&
	     hdr->opcode != TBV_NATIVE_DATA_OP_SEND_IMM) || !hdr->length)
		return -EINVAL;
	tqp = tbv_qp_get_by_num(state, hdr->dest_qp);
	if (!tqp)
		return -ENOENT;
	mutex_lock(&tqp->rx_lock);
	hdr->psn = tqp->rx_expected_psn;
	if (tqp->type != IB_QPT_RC || !tbv_qp_allows_post(tqp) ||
	    tbv_qp_validate_native_endpoint(tqp, hdr, &gen) != TBV_RX_ENDPOINT_OK ||
	    !tbv_qp_rail_same_host(tqp, rail))
		goto put;
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ret = -ENOMEM;
		goto put;
	}
	spin_lock_irqsave(&tqp->lock, flags);
	if (!tqp->recv_count || tqp->closing) {
		spin_unlock_irqrestore(&tqp->lock, flags);
		kfree(ctx);
		buffer->owner = tqp;
		ret = -EAGAIN;
		goto put;
	}
	ctx->wqe = tqp->recvq[tqp->recv_head];
	ctx->recv_popped = tqp->recv_popped;
	spin_unlock_irqrestore(&tqp->lock, flags);
	ctx->tqp = tqp;
	ctx->hdr = *hdr;
	ctx->gen = gen;
	ctx->peeked = true;
	ctx->mr = tbv_mr_get(state, ctx->wqe.lkey);
	if (!ctx->mr || ctx->mr->dma_mr || ctx->mr->base.pd != tqp->base.pd ||
	    !(ctx->mr->access & IB_ACCESS_LOCAL_WRITE) ||
	    hdr->length % 32 || ALIGN(hdr->length, SZ_4K) > ctx->wqe.length)
		goto fail;
	ctx->address = ctx->mr->virt_addr + ctx->wqe.addr - ctx->mr->start;
	if (check_add_overflow(ctx->address, (u64)ALIGN(hdr->length, SZ_4K), &end) ||
	    check_add_overflow(ctx->mr->virt_addr, ctx->mr->length, &mr_end) ||
	    ctx->address < ctx->mr->virt_addr || end > mr_end ||
	    (ctx->address - ctx->mr->virt_addr) % SZ_4K)
		goto fail;
	/* Ordinary pages may be armed only through the direct-host DMA path.
	 * Its eligibility check keeps page alignment, pinned-page ownership,
	 * bounded MR size and full logical-length bounds. Staging is never
	 * speculative: it would need a separate lease from a running TX. */
	if (!ctx->mr->dmabuf &&
	    (!dmabuf_host_credits ||
	     !tbv_host_dma_eligible(ctx->mr, ctx->address - ctx->mr->virt_addr,
	                           hdr->length)))
		goto fail;
	*buffer = (struct tbv_dmabuf_buffer) {
		.mr = ctx->mr->dmabuf,
		.host_mr = ctx->mr->dmabuf ? NULL : ctx->mr,
		.offset = ctx->address - ctx->mr->virt_addr,
		.owner = tqp,
		.context = ctx,
		.copy = tbv_dmabuf_recv_copy,
		.alive = tbv_dmabuf_recv_alive,
		.finish = tbv_dmabuf_recv_finish,
	};
	mutex_unlock(&tqp->rx_lock);
	return 0;
fail:
	tbv_mr_put(ctx->mr);
	kfree(ctx);
put:
	mutex_unlock(&tqp->rx_lock);
	tbv_qp_put(tqp);
	return ret;
}

/* Consume the WQE a credit armed, for the WR that arrived on it. Fails if
 * anything else removed it or advanced the PSN; the armed pages stay valid
 * either way, and finish() then reports without consuming a WQE. */
int tbv_ibdev_dmabuf_claim(struct tbv_dmabuf_buffer *buffer,
			   const struct tbv_native_data_header *hdr)
{
	struct tbv_dmabuf_recv_ctx *ctx = buffer->context;
	struct tbv_qp *tqp = ctx->tqp;
	unsigned long flags;
	int ret = -ESTALE;

	if (!ctx->peeked || ctx->has_recv)
		return -EINVAL;
	mutex_lock(&tqp->rx_lock);
	if (hdr->psn != tqp->rx_expected_psn || hdr->length != ctx->hdr.length ||
	    ctx->gen != tbv_qp_reset_gen(tqp) || !tbv_qp_allows_post(tqp))
		goto out;
	/* The sequence check and the removal share one lock hold, so the
	 * consumed WQE is the one whose pages the credit armed. */
	spin_lock_irqsave(&tqp->lock, flags);
	if (tqp->recv_popped == ctx->recv_popped && tqp->recv_count &&
	    !tqp->closing) {
		memset(&tqp->recvq[tqp->recv_head], 0,
		       sizeof(tqp->recvq[tqp->recv_head]));
		tqp->recv_head = (tqp->recv_head + 1) % tqp->recvq_size;
		tqp->recv_count--;
		tqp->recv_popped++;
		if (tqp->recv_credits_advertised)
			tqp->recv_credits_advertised--;
		atomic_dec(&tqp->owner->verbs_recv_wqes);
		ctx->has_recv = true;
		ctx->hdr = *hdr;
		ret = 0;
	}
	spin_unlock_irqrestore(&tqp->lock, flags);
out:
	mutex_unlock(&tqp->rx_lock);
	return ret;
}

static const struct ib_device_ops tbv_ibdev_ops = {
	.owner = THIS_MODULE,
	.driver_id = RDMA_DRIVER_UNKNOWN,
	.uverbs_abi_ver = TBV_IBDEV_ABI_VERSION,
	.uverbs_no_driver_id_binding = 1,

	.query_device = tbv_query_device,
	.query_port = tbv_query_port,
	.alloc_hw_port_stats = tbv_alloc_hw_port_stats,
	.get_hw_stats = tbv_get_hw_stats,
	.query_gid = tbv_query_gid,
	.query_pkey = tbv_query_pkey,
	.get_port_immutable = tbv_get_port_immutable,
	.get_link_layer = tbv_get_link_layer,
	.add_gid = tbv_add_gid,
	.del_gid = tbv_del_gid,
	.get_dma_mr = tbv_get_dma_mr,

	.alloc_ucontext = tbv_alloc_ucontext,
	.dealloc_ucontext = tbv_dealloc_ucontext,
	.disassociate_ucontext = tbv_disassociate_ucontext,
	.alloc_pd = tbv_alloc_pd,
	.dealloc_pd = tbv_dealloc_pd,
	.create_ah = tbv_create_ah,
	.modify_ah = tbv_modify_ah,
	.query_ah = tbv_query_ah,
	.destroy_ah = tbv_destroy_ah,
	.create_cq = tbv_create_cq,
	.destroy_cq = tbv_destroy_cq,
	.create_qp = tbv_create_qp,
	.destroy_qp = tbv_destroy_qp,
	.modify_qp = tbv_modify_qp,
	.query_qp = tbv_query_qp,
	.post_send = tbv_post_send,
	.post_recv = tbv_post_recv,
	.poll_cq = tbv_poll_cq,
	.req_notify_cq = tbv_req_notify_cq,
	.reg_user_mr = tbv_reg_user_mr,
	.reg_user_mr_dmabuf = tbv_reg_user_mr_dmabuf,
	.alloc_mr = tbv_alloc_mr,
	.map_mr_sg = tbv_map_mr_sg,
	.dereg_mr = tbv_dereg_mr,

	INIT_RDMA_OBJ_SIZE(ib_ucontext, tbv_ucontext, base),
	INIT_RDMA_OBJ_SIZE(ib_pd, tbv_pd, base),
	INIT_RDMA_OBJ_SIZE(ib_ah, tbv_ah, base),
	INIT_RDMA_OBJ_SIZE(ib_cq, tbv_cq, base),
	INIT_RDMA_OBJ_SIZE(ib_qp, tbv_qp, base),
};

static int tbv_ibdev_register_one(struct tbv_state *state,
				  struct tbv_rail *rail,
				  const char *name,
				  struct tbv_ibdev **out)
{
	struct tbv_ibdev *dev;
	struct device *dma_device;
	int ret;

	if (!rail->path.tx_ring)
		return -ENODEV;

	dev = ib_alloc_device(tbv_ibdev, base);
	if (!dev)
		return -ENOMEM;

	dev->state = state;
	dev->rail = rail;
	INIT_LIST_HEAD(&dev->node);
	INIT_LIST_HEAD(&dev->mad_node);
	mutex_init(&dev->port_event_lock);
	dev->port_reported_active = true;
	dev->lane = rail->native_lane;
	dev->xdomain = rail->peer && rail->peer->xd;
	strscpy(dev->name, name, sizeof(dev->name));
	dev->base.phys_port_cnt = TBV_IBDEV_PORTS;
	dev->base.num_comp_vectors = num_possible_cpus();
	dev->base.local_dma_lkey = 0;
	dev->base.node_type = RDMA_NODE_IB_CA;
	/*
	 * Encode rail identity in the low bits so each lane's ib_device has
	 * a distinct GID — RCCL keys discovery on this.
	 */
	dev->base.node_guid =
		cpu_to_be64(0x0200544256524253ULL +
			    ((u64)rail->peer->peer_id << 24) +
			    rail->rail_id);
	dev->base.uverbs_cmd_mask |=
		BIT_ULL(IB_USER_VERBS_CMD_POST_SEND) |
		BIT_ULL(IB_USER_VERBS_CMD_POST_RECV) |
		BIT_ULL(IB_USER_VERBS_CMD_POLL_CQ) |
		BIT_ULL(IB_USER_VERBS_CMD_REQ_NOTIFY_CQ);

	ib_set_device_ops(&dev->base, &tbv_ibdev_ops);

	dma_device = get_device(rail->path.ring_ops->dma_device(rail->path.tx_ring));
	dev->base.dev.parent = dma_device;
	/* Valid while registered: the ib_device holds its parent. */
	dev->nhi = dma_device;
	dev->nhi_watched = state->nhi_nb_registered &&
			   dma_device && dma_device->bus == &pci_bus_type;
	ret = tbv_ibdev_attach_netdev(dev);
	if (ret) {
		if (ret == -EPROBE_DEFER)
			pr_debug("deferred native RoCE netdev %s attach for %s\n",
				 tbv_ibdev_netdev_name() ?: "(none)",
				 name);
		else
			pr_warn("failed to attach native RoCE netdev %s for %s: %d\n",
				tbv_ibdev_netdev_name() ?: "(none)",
				name, ret);
		put_device(dma_device);
		mutex_destroy(&dev->port_event_lock);
		ib_dealloc_device(&dev->base);
		return ret;
	}

	/*
	 * The ordinary software provider uses RDMA-core virtual DMA so
	 * kernel local-DMA SGEs stay CPU-visible for MAD/CM QP1 handling.
	 * Descriptor verbs has no QP1 and must give the umem DMA-BUF helpers
	 * a real importer device. Its MR lifetime anchor uses this rail's
	 * NHI; descriptor mappings still attach to each actual NHI separately.
	 */
	ret = ib_register_device(&dev->base, name,
				 tbv_dmabuf_verbs_enabled() ? dma_device : NULL);
	if (ret) {
		tbv_ibdev_detach_netdev(dev);
		put_device(dma_device);
		mutex_destroy(&dev->port_event_lock);
		ib_dealloc_device(&dev->base);
		return ret;
	}

	if (out)
		*out = dev;
	pr_info("registered native ib_device %s rail=peer%u/%u domain=%d guid=%016llx\n",
		dev_name(&dev->base.dev),
		rail->peer->peer_id, rail->rail_id,
		rail->peer->xd && rail->peer->xd->tb ?
		rail->peer->xd->tb->index : -1,
		be64_to_cpu(dev->base.node_guid));
	put_device(dma_device);
	return 0;
}

/*
 * Compute the deterministic ib_device name suffix for a per-lane rail.
 *
 * The historical commit (module/ ca70710) called out that probe-order
 * naming gives different ib_device numbers on different nodes for the
 * same physical lane, which breaks any tooling that pins to "usb4_rdma2".
 * Use (tb_domain_index * (TBV_NATIVE_MAX_LANES + 1) + lane) so the same lane
 * on the same domain always gets the same name: with four lanes, domain 0
 * names usb4_rdma0..3 and domain 1 usb4_rdma5..8.
 */
static int tbv_ibdev_rail_name_index(const struct tbv_rail *rail)
{
	int domain_idx;

	if (!rail || !rail->peer)
		return -ENODEV;
	if (!rail->peer->xd) {
		if (rail->path.ring_ops != &tbv_hw_ring_ops)
			return rail->peer->peer_id > 0 ?
				(int)(rail->peer->peer_id - 1) : 0;
		return -ENODEV;
	}
	if (!rail->peer->xd->tb)
		return -ENODEV;

	domain_idx = rail->peer->xd->tb->index;
	if (domain_idx < 0)
		return -ENODEV;

	if (rail->native_lane >= TBV_NATIVE_MAX_LANES)
		return -ERANGE;

	return domain_idx * (TBV_NATIVE_MAX_LANES + 1) + rail->native_lane;
}

/* How many links (peers with an XDomain) share @rail's NHI. */
static u32 tbv_ibdev_nhi_links(struct tbv_state *state,
			       const struct tbv_rail *rail)
{
	struct tbv_peer *peer;
	u32 links = 0;

	if (!rail->peer->xd)
		return 0;
	mutex_lock(&state->lock);
	list_for_each_entry(peer, &state->peers, node)
		if (peer->xd && peer->xd->tb == rail->peer->xd->tb)
			links++;
	mutex_unlock(&state->lock);
	return links;
}

/*
 * Takes @dev off state->ibdevs, state->mad_ibdevs and its rail, and marks
 * it dying, so a QP of it keeps its binding (tbv_qp_link_lost_locked())
 * until the RDMA core destroys it. The caller then calls
 * tbv_ibdev_unregister().
 */
static void tbv_ibdev_unlist_locked(struct tbv_state *state,
				    struct tbv_ibdev *dev)
{
	lockdep_assert_held(&state->rail_register_lock);

	mutex_lock(&state->ibdev_netdev_lock);
	list_del_init(&dev->node);
	mutex_unlock(&state->ibdev_netdev_lock);
	mutex_lock(&state->lock);
	/* MADs go to the next device from now (tbv_mad_ibdev_locked()). */
	list_del_init(&dev->mad_node);
	dev->dying = true;
	if (dev->rail && dev->rail->ibdev == dev)
		WRITE_ONCE(dev->rail->ibdev, NULL);
	mutex_unlock(&state->lock);
}

/*
 * Puts @dev, just registered, on state->ibdevs and state->mad_ibdevs. The
 * netdev notifier finds it on the first
 * (tbv_ibdev_detach_matching_netdev()); the notifier walks the list under
 * ibdev_netdev_lock, not rail_register_lock, which is held across
 * ib_register_device() and its RTNL. So a NETDEV_UNREGISTER or
 * NETDEV_CHANGENAME of the netdev @dev attached in
 * tbv_ibdev_register_one() may have run before @dev was listed; it missed
 * @dev. By then the netdev is out of the name hash (unlist_netdevice() comes
 * before the notifiers), or under another name: when the expected name no
 * longer finds the netdev @dev holds, it is detached here, as the notifier
 * would have. One that runs later finds @dev listed.
 */
static void tbv_ibdev_list_locked(struct tbv_state *state,
				  struct tbv_ibdev *dev)
{
	struct net_device *ndev = NULL;
	const char *name;

	lockdep_assert_held(&state->rail_register_lock);

	mutex_lock(&state->ibdev_netdev_lock);
	list_add_tail(&dev->node, &state->ibdevs);
	name = tbv_ibdev_netdev_name();
	if (dev->netdev) {
		if (name)
			ndev = dev_get_by_name(&init_net, name);
		if (ndev != dev->netdev) {
			pr_info("detaching ib_device %s from netdev %s: renamed or unregistering while the device registered\n",
				dev->name, dev->netdev->name);
			tbv_ibdev_detach_netdev(dev);
		}
		if (ndev)
			dev_put(ndev);
	}
	mutex_unlock(&state->ibdev_netdev_lock);
	/*
	 * Last, as on state->ibdevs: MADs come to it only once every device
	 * registered before it is gone (tbv_mad_ibdev_locked()).
	 */
	mutex_lock(&state->lock);
	list_add_tail(&dev->mad_node, &state->mad_ibdevs);
	mutex_unlock(&state->lock);
}

/*
 * ib_unregister_device() may wait for verbs ops to drain: called with no
 * lock held, once tbv_ibdev_unlist_locked() made @dev unreachable.
 */
static void tbv_ibdev_unregister(struct tbv_ibdev *dev)
{
	/* Unlisted: the netdev notifier no longer reaches it. */
	mutex_lock(&dev->state->ibdev_netdev_lock);
	tbv_ibdev_detach_netdev(dev);
	mutex_unlock(&dev->state->ibdev_netdev_lock);
	ib_unregister_device(&dev->base);
	mutex_destroy(&dev->port_event_lock);
	ib_dealloc_device(&dev->base);
}

/*
 * Whether @dev stays registered when its rail goes away. An ib_device
 * belongs to its NHI, not to one link: it is kept while the NHI is
 * present, and unregistered when the NHI's driver unbinds
 * (tbv_ibdev_nhi_unbinding()) or the module stops. Not for a software
 * loopback rail, nor for an NHI whose unbind is not watched.
 */
static bool tbv_ibdev_keeps_locked(struct tbv_state *state,
				   const struct tbv_ibdev *dev)
{
	lockdep_assert_held(&state->rail_register_lock);

	return READ_ONCE(device_keep) && state->register_enabled &&
	       dev->xdomain && dev->nhi_watched && !dev->nhi_gone &&
	       !dev->dying;
}

/*
 * A device kept without a link for a rail of NHI @nhi and lane @lane that
 * came up: the one registered as @name, the rail's own name, else any
 * other kept for that NHI and lane. The device keeps its name and GUID.
 */
static struct tbv_ibdev *tbv_ibdev_find_kept_locked(struct tbv_state *state,
						     const struct device *nhi,
						     u32 lane, const char *name)
{
	struct tbv_ibdev *dev;
	struct tbv_ibdev *any = NULL;

	lockdep_assert_held(&state->rail_register_lock);

	list_for_each_entry(dev, &state->ibdevs, node) {
		if (dev->rail || dev->dying || dev->nhi_gone ||
		    dev->nhi != nhi || dev->lane != lane)
			continue;
		if (!strcmp(dev->name, name))
			return dev;
		if (!any)
			any = dev;
	}
	return any;
}

/*
 * @rail, which carried @dev, goes away, and @dev is kept: no rail for it
 * now, and its GSI QP, bound to its rail alone, loses the binding (its
 * MADs go by destination over another link to their host meanwhile,
 * tbv_select_gsi_path_locked(); they find no path without one). Its other
 * QPs move to another link or wait (tbv_ibdev_release_rail_qps(), next in
 * the removal); QPs created on it meanwhile bind at RTR to a link to their
 * destination, and none of them moves back when it takes a link again
 * (tbv_ibdev_adopt_locked() binds only the GSI QP; a QP moved to another
 * link to its host stays there too). GSI QPs exist only without DMA-BUF
 * verbs, whose posts are the
 * only other holders of post_lock: state->lock covers the GSI QP's rail.
 * Returns the GSI QP's binding, if it had one, for the caller to drop
 * after an RCU grace period.
 */
static bool tbv_ibdev_keep_locked(struct tbv_state *state,
				  struct tbv_ibdev *dev, struct tbv_rail *rail,
				  bool *gsi_counted)
{
	struct tbv_qp *gsi;
	bool unbound = false;

	lockdep_assert_held(&state->rail_register_lock);

	mutex_lock(&state->lock);
	WRITE_ONCE(rail->ibdev, NULL);
	dev->rail = NULL;
	gsi = dev->gsi_qp;
	if (gsi && gsi->rail == rail) {
		*gsi_counted = gsi->rail_binding_counted;
		gsi->rail_binding_counted = false;
		WRITE_ONCE(gsi->rail, NULL);
		unbound = true;
	}
	mutex_unlock(&state->lock);
	return unbound;
}

/* A kept @dev takes @rail; its GSI QP binds to it again. */
static void tbv_ibdev_adopt_locked(struct tbv_state *state,
				   struct tbv_ibdev *dev, struct tbv_rail *rail)
{
	struct tbv_qp *gsi;

	lockdep_assert_held(&state->rail_register_lock);

	mutex_lock(&state->lock);
	dev->rail = rail;
	WRITE_ONCE(rail->ibdev, dev);
	gsi = dev->gsi_qp;
	if (gsi && !gsi->rail) {
		refcount_inc(&rail->refcnt);
		gsi->rail_binding_counted = false;
		WRITE_ONCE(gsi->rail, rail);
	}
	mutex_unlock(&state->lock);
}

/*
 * The next device kept without a link to unregister: one of NHI @nhi, whose
 * devices are all marked going away (nhi_gone) so none is kept when its
 * link goes; or, with @nhi NULL, one of any NHI (the system is going down,
 * and register_enabled, cleared, keeps no other).
 */
static struct tbv_ibdev *tbv_ibdev_next_kept_locked(struct tbv_state *state,
						     const struct device *nhi)
{
	struct tbv_ibdev *dev = NULL;
	struct tbv_ibdev *pos;

	lockdep_assert_held(&state->rail_register_lock);

	list_for_each_entry(pos, &state->ibdevs, node) {
		if (nhi && pos->nhi != nhi)
			continue;
		if (nhi && !pos->nhi_gone)
			pr_info("ib_device %s: its NHI %s is going away\n",
				pos->name, dev_name(nhi));
		if (nhi)
			pos->nhi_gone = true;
		if (!pos->rail && !dev)
			dev = pos;
	}
	return dev;
}

/*
 * Unregisters the devices kept without a link, of NHI @nhi or of every NHI
 * (@nhi NULL), one at a time with no lock held, once each is unlisted.
 */
static void tbv_ibdev_unregister_kept(struct tbv_state *state,
				      const struct device *nhi)
{
	struct tbv_ibdev *dev;

	do {
		mutex_lock(&state->rail_register_lock);
		dev = tbv_ibdev_next_kept_locked(state, nhi);
		if (dev)
			tbv_ibdev_unlist_locked(state, dev);
		mutex_unlock(&state->rail_register_lock);
		if (dev) {
			pr_info("unregistering ib_device %s, kept without a link, with %s\n",
				dev->name, nhi ? "its NHI" : "the system");
			tbv_ibdev_unregister(dev);
		}
	} while (dev);
}

/*
 * The driver of NHI @nhi is about to unbind (driver unbind, PCI removal,
 * thunderbolt unload): from the PCI bus notifier (service.c), for an NHI
 * (tbv_pci_dev_is_nhi()), with register_verbs=0 too (state->ibdevs is
 * then empty). Every
 * device of the NHI is marked so it is not kept when its link goes, and
 * the ones already kept without a link go now, while the NHI is bound.
 * Then our services on the NHI's XDomains are unbound
 * (tbv_service_release_nhi()): their rails, rings and linked devices go
 * now too, as nhi_remove() does not remove the services on every kernel.
 * Last, a device registered meanwhile by a rail of the NHI that came up
 * after the marking, and kept since, goes as well.
 */
void tbv_ibdev_nhi_unbinding(struct tbv_state *state, struct device *nhi)
{
	tbv_ibdev_unregister_kept(state, nhi);
	tbv_service_release_nhi(state, nhi);
	tbv_ibdev_unregister_kept(state, nhi);
}

/*
 * Whether a reboot notifier event ends keeping: every one does (restart,
 * halt, power off, and kexec, which restarts through
 * kernel_restart_prepare()). Clears register_enabled, so no device is kept
 * or registered from now on (tbv_ibdev_keeps_locked()); returns whether
 * it was set.
 */
static bool tbv_ibdev_reboot_locked(struct tbv_state *state)
{
	bool was = state->register_enabled;

	lockdep_assert_held(&state->rail_register_lock);

	state->register_enabled = false;
	return was;
}

/*
 * The system is going down. nhi_pci_shutdown() removes the domain directly,
 * with no driver unbind for the NHI notifier (service.c) to see, and the
 * NHI of a device kept without a link has no link of ours left to shut
 * down: without this, kept devices, and linked ones whose links go in the
 * shutdown, would stay registered past the NHI's shutdown, and their ULPs
 * would get no DEVICE_REMOVAL. Reboot notifiers run before device_shutdown(): keeping
 * ends here, the devices kept now are unregistered, and the linked ones are
 * unregistered with their links, as before keeping existed.
 */
static int tbv_ibdev_reboot_event(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct tbv_state *state =
		container_of(nb, struct tbv_state, ibdev_reboot_nb);
	bool was;

	mutex_lock(&state->rail_register_lock);
	was = tbv_ibdev_reboot_locked(state);
	mutex_unlock(&state->rail_register_lock);
	if (was)
		pr_info("system going down: ib_devices are no longer kept without a link\n");
	tbv_ibdev_unregister_kept(state, NULL);
	return NOTIFY_DONE;
}

static int __tbv_ibdev_rail_event(struct tbv_state *state,
				  struct tbv_rail *rail, bool joined)
{
	struct tbv_ibdev *dev;
	char name[IB_DEVICE_NAME_MAX];
	bool ready;
	int idx;
	int ret;

	if (!state || !rail)
		return 0;

	if (!joined) {
		/*
		 * Down edge is unconditional: even after tbv_ibdev_stop() has
		 * disabled new joins, an already-published ib_device still has
		 * to be unregistered when its rail goes away, unless it is kept
		 * for its NHI (tbv_ibdev_keeps_locked(); never once joins are
		 * disabled).
		 */
		bool gsi_counted = false;
		bool gsi_unbound = false;
		bool held = false;
		bool keep;

		mutex_lock(&state->rail_register_lock);
		dev = rail->ibdev;
		rail->ibdev_register_deferred = false;
		keep = dev && tbv_ibdev_keeps_locked(state, dev);
		if (keep) {
			gsi_unbound = tbv_ibdev_keep_locked(state, dev, rail,
							    &gsi_counted);
			/*
			 * Under the lock: once it drops, the NHI's unbind may
			 * unregister and free the kept device.
			 */
			pr_info("ib_device %s kept without a link: peer=%u rail=%u went away, its NHI stays\n",
				dev->name, rail->peer->peer_id, rail->rail_id);
			/*
			 * It stays on the RoCE netdev with its GIDs, so each
			 * keeps its index (a QP or rdma_cm ID pins its entry,
			 * and a fixed index such as perftest -x or
			 * NCCL_IB_GID_INDEX must name the same GID after the
			 * link is back). rdma_cm may still give it a new
			 * connection: its QPs are created unbound and bind to
			 * a link to their destination at RTR, any device's
			 * (tbv_qp_creates_unbound_locked()); its MADs leave on
			 * a link to their host (tbv_select_gsi_path_locked()),
			 * and if it registered first it still takes every MAD
			 * this host receives (tbv_mad_ibdev_locked()). The
			 * registration reference keeps the device through the
			 * event below.
			 */
			held = ib_device_try_get(&dev->base);
		} else if (dev) {
			tbv_ibdev_unlist_locked(state, dev);
		}
		mutex_unlock(&state->rail_register_lock);
		if (!dev)
			return 0;
		if (keep) {
			if (gsi_unbound) {
				synchronize_rcu();
				tbv_rail_release_binding(rail, gsi_counted);
			}
			if (held) {
				tbv_ibdev_report_port(dev);
				ib_device_put(&dev->base);
			}
			return 0;
		}
		tbv_ibdev_unregister(dev);
		pr_info("unregistered per-rail ib_device peer=%u rail=%u\n",
			rail->peer->peer_id, rail->rail_id);
		return 0;
	}

	mutex_lock(&state->rail_register_lock);
	if (!state->register_enabled) {
		mutex_unlock(&state->rail_register_lock);
		return 0;
	}
	if (rail->ibdev) {
		mutex_unlock(&state->rail_register_lock);
		return 0;
	}
	if (rail->ibdev_register_failed) {
		mutex_unlock(&state->rail_register_lock);
		return 0;
	}
	if (rail->ibdev_register_deferred) {
		mutex_unlock(&state->rail_register_lock);
		return 0;
	}

	/*
	 * Re-check removing under the registration lock. tbv_peer_remove_rail()
	 * sets rail->removing (under state->lock) before invoking the down
	 * event, which itself serializes on rail_register_lock. So either:
	 *  - remove gets here first: its down event publishes nothing (ibdev
	 *    was NULL) and removing is set, so our check below skips publish.
	 *  - we get here first: we publish, remove's down event then tears
	 *    rail->ibdev down under the same lock.
	 *
	 * The data-ready check is best-effort: we re-evaluate it under
	 * state->lock for stable list/state reads, but the source-of-truth for
	 * "is this rail going away" is rail->removing, which is monotonic.
	 */
	mutex_lock(&state->lock);
	ready = tbv_ibdev_rail_publish_ready_locked(state, rail);
	mutex_unlock(&state->lock);
	if (!ready) {
		mutex_unlock(&state->rail_register_lock);
		return 0;
	}

	idx = tbv_ibdev_rail_name_index(rail);
	if (idx < 0) {
		rail->ibdev_register_failed = true;
		rail->ibdev_register_deferred = false;
		mutex_unlock(&state->rail_register_lock);
		pr_warn("rail event ignored: cannot derive deterministic name (peer=%u rail=%u err=%d)\n",
			rail->peer->peer_id, rail->rail_id, idx);
		return idx;
	}
	/*
	 * usb4_rdma<N> is per NHI and lane. When the NHI carries more than one
	 * link, every link's rail is named after its route as well, so a name
	 * does not depend on which link came up first:
	 * usb4_rdma<N>_<route in hex>. Links that are all present at load get
	 * these names; a rail that registered while its link was the NHI's
	 * only one keeps usb4_rdma<N> until it registers again, and a link
	 * added beside it takes the route name.
	 */
	if (tbv_ibdev_nhi_links(state, rail) > 1)
		snprintf(name, sizeof(name), "usb4_rdma%d_%llx", idx,
			 (unsigned long long)rail->peer->xd->route);
	else
		snprintf(name, sizeof(name), "usb4_rdma%d", idx);
	/* A device of this NHI and lane kept without a link takes the rail. */
	dev = rail->path.tx_ring ?
	      tbv_ibdev_find_kept_locked(state,
					 rail->path.ring_ops->dma_device(
						 rail->path.tx_ring),
					 rail->native_lane, name) : NULL;
	if (dev) {
		bool held;

		tbv_ibdev_adopt_locked(state, dev, rail);
		rail->ibdev_register_deferred = false;
		pr_info("ib_device %s has a link again: peer=%u rail=%u domain=%d\n",
			dev->name, rail->peer->peer_id, rail->rail_id,
			rail->peer->xd && rail->peer->xd->tb ?
			rail->peer->xd->tb->index : -1);
		/* Its netdev and GIDs never left (the down edge). */
		held = ib_device_try_get(&dev->base);
		mutex_unlock(&state->rail_register_lock);
		if (held) {
			tbv_ibdev_report_port(dev);
			ib_device_put(&dev->base);
		}
		return 0;
	}
	dev = NULL;
	ret = tbv_ibdev_register_one(state, rail, name, &dev);
	if (ret == -ENFILE && rail->peer->xd &&
	    !strchr(name + strlen("usb4_rdma"), '_')) {
		/* Another link on the NHI took usb4_rdma<N> before this one. */
		snprintf(name, sizeof(name), "usb4_rdma%d_%llx", idx,
			 (unsigned long long)rail->peer->xd->route);
		ret = tbv_ibdev_register_one(state, rail, name, &dev);
	}
	if (ret) {
		if (ret == -EPROBE_DEFER) {
			rail->ibdev_register_deferred = true;
			mutex_unlock(&state->rail_register_lock);
			pr_info("deferred per-rail ib_device %s registration until RoCE netdev %s exists\n",
				name,
				tbv_ibdev_netdev_name() ?:
				"(none)");
			return ret;
		}
		rail->ibdev_register_failed = true;
		rail->ibdev_register_deferred = false;
		mutex_unlock(&state->rail_register_lock);
		pr_warn("failed to register per-rail ib_device %s: %d (will not retry automatically)\n",
			name, ret);
		return ret;
	}
	rail->ibdev_register_deferred = false;
	tbv_ibdev_list_locked(state, dev);
	mutex_lock(&state->lock);
	WRITE_ONCE(rail->ibdev, dev);
	mutex_unlock(&state->lock);
	mutex_unlock(&state->rail_register_lock);
	return 0;
}

int tbv_ibdev_rail_event(struct tbv_state *state, struct tbv_rail *rail,
			 bool joined)
{
	int ret = __tbv_ibdev_rail_event(state, rail, joined);

	/*
	 * A rail published, or ready again after a reset: QPs waiting for a
	 * link to their host may take it.
	 */
	if (joined && state && rail && READ_ONCE(rail->ibdev) &&
	    state->workqueue)
		queue_work(state->workqueue, &state->ibdev_unpark_work);
	return ret;
}

static bool tbv_ibdev_required_netdev_registered(struct tbv_state *state,
						const struct tbv_rail *rail)
{
	const char *name;
	struct net_device *ndev;
	bool registered;

	if (!rail || !rail->peer)
		return false;

	name = tbv_ibdev_netdev_name();
	if (!name)
		return true;

	ndev = dev_get_by_name(&init_net, name);
	if (!ndev)
		return false;

	registered = ndev->reg_state == NETREG_REGISTERED;
	dev_put(ndev);
	return registered;
}

static void tbv_ibdev_netdev_retry_work(struct work_struct *work)
{
	struct tbv_state *state =
		container_of(work, struct tbv_state, ibdev_netdev_retry_work);
	struct tbv_peer *peer;

	for (;;) {
		struct tbv_rail *target = NULL;
		bool skip = false;

		mutex_lock(&state->lock);
		list_for_each_entry(peer, &state->peers, node) {
			struct tbv_rail *rail;
			bool ready;

			list_for_each_entry(rail, &peer->rails, node) {
				if (!READ_ONCE(rail->ibdev_register_deferred) ||
				    READ_ONCE(rail->ibdev) ||
				    READ_ONCE(rail->ibdev_register_failed))
					continue;
				if (!tbv_ibdev_required_netdev_registered(state, rail))
					continue;
				ready = tbv_ibdev_rail_publish_ready_locked(state, rail);
				if (!ready)
					continue;
				tbv_rail_get_publish(rail);
				target = rail;
				break;
			}
			if (target)
				break;
		}
		mutex_unlock(&state->lock);

		if (!target)
			break;

		mutex_lock(&state->rail_register_lock);
		if (target->ibdev_register_deferred && !target->ibdev &&
		    !target->ibdev_register_failed) {
			/*
			 * Clear the latch before replaying the up-edge. The
			 * event path re-checks all publication gates under the
			 * same lock and would otherwise return early.
			 */
			target->ibdev_register_deferred = false;
		} else {
			skip = true;
		}
		mutex_unlock(&state->rail_register_lock);

		if (!skip)
			tbv_ibdev_rail_event(state, target, true);
		tbv_rail_put_publish(target);
	}
}

static void tbv_ibdev_detach_matching_netdev(struct tbv_state *state,
					     struct net_device *ndev,
					     bool detach_renamed)
{
	struct tbv_ibdev *dev;

	/*
	 * Every registered device, with a rail or kept without one. Under
	 * RTNL: ibdev_netdev_lock, never rail_register_lock, which
	 * registration holds while ib_register_device() takes RTNL
	 * (rdma_roce_rescan_device()). A device registering now is listed
	 * after, and checks its netdev then (tbv_ibdev_list_locked()).
	 */
	mutex_lock(&state->ibdev_netdev_lock);
	list_for_each_entry(dev, &state->ibdevs, node) {
		const char *expected_name;

		if (dev->netdev != ndev)
			continue;

		expected_name = tbv_ibdev_netdev_name();
		if (detach_renamed && expected_name &&
		    !strcmp(expected_name, ndev->name))
			continue;

		pr_info("detaching ib_device %s from %s netdev %s%s%s\n",
			dev_name(&dev->base.dev),
			detach_renamed ? "renamed" : "unregistering",
			ndev->name,
			detach_renamed && expected_name ?
				", expected " : "",
			detach_renamed && expected_name ?
				expected_name : "");
		tbv_ibdev_detach_netdev(dev);
	}
	mutex_unlock(&state->ibdev_netdev_lock);
}

static int tbv_ibdev_netdev_event(struct notifier_block *nb,
				  unsigned long event, void *ptr)
{
	struct tbv_state *state =
		container_of(nb, struct tbv_state, ibdev_netdev_nb);
	struct net_device *ndev = netdev_notifier_info_to_dev(ptr);

	switch (event) {
	case NETDEV_REGISTER:
	case NETDEV_UP:
	case NETDEV_CHANGE:
	case NETDEV_CHANGEADDR:
		if (state->workqueue)
			queue_work(state->workqueue,
				   &state->ibdev_netdev_retry_work);
		return NOTIFY_DONE;
	case NETDEV_CHANGENAME:
		tbv_ibdev_detach_matching_netdev(state, ndev, true);
		if (state->workqueue)
			queue_work(state->workqueue,
				   &state->ibdev_netdev_retry_work);
		return NOTIFY_DONE;
	case NETDEV_UNREGISTER:
		tbv_ibdev_detach_matching_netdev(state, ndev, false);
		return NOTIFY_DONE;
	default:
		return NOTIFY_DONE;
	}
}

static int tbv_ibdev_register_netdev_notifier(struct tbv_state *state)
{
	int ret;

	if (state->ibdev_netdev_nb_registered)
		return 0;

	INIT_WORK(&state->ibdev_netdev_retry_work,
		  tbv_ibdev_netdev_retry_work);
	state->ibdev_netdev_nb.notifier_call = tbv_ibdev_netdev_event;
	ret = register_netdevice_notifier(&state->ibdev_netdev_nb);
	if (ret)
		return ret;

	state->ibdev_netdev_nb_registered = true;
	return 0;
}

static void tbv_ibdev_unregister_netdev_notifier(struct tbv_state *state)
{
	if (!state->ibdev_netdev_nb_registered)
		return;

	unregister_netdevice_notifier(&state->ibdev_netdev_nb);
	state->ibdev_netdev_nb_registered = false;
	cancel_work_sync(&state->ibdev_netdev_retry_work);
}

int tbv_ibdev_start(struct tbv_state *state, bool register_verbs)
{
	struct tbv_peer *peer;
	struct tbv_rail *catchup;
	int ret;

	INIT_WORK(&state->ibdev_unpark_work, tbv_ibdev_unpark_work);
	state->register_verbs = register_verbs;
	if (!register_verbs)
		return 0;

	ret = tbv_ibdev_register_netdev_notifier(state);
	if (ret)
		return ret;

	/*
	 * The NHI notifier is up already whenever services bind
	 * (tbv_services_start(), before this), so nhi_watched is fixed for
	 * every device; without services there is no XDomain device to keep.
	 * The reboot notifier: with no lock of ours held, as the callback
	 * takes rail_register_lock under the reboot notifier chain's rwsem.
	 */
	state->ibdev_reboot_nb.notifier_call = tbv_ibdev_reboot_event;
	if (!register_reboot_notifier(&state->ibdev_reboot_nb))
		state->ibdev_reboot_nb_registered = true;
	else
		pr_warn("cannot watch reboots; ib_devices kept without a link stay registered through shutdown\n");

	state->verbs_registered = true;
	mutex_lock(&state->rail_register_lock);
	state->register_enabled = true;
	mutex_unlock(&state->rail_register_lock);

	/*
	 * Catch up any rails that became data-ready before this ran. After
	 * register_enabled is true, native_control and service hooks publish
	 * rising-edge events directly; this loop replays the edges they
	 * would have missed. Rails that previously failed permanently or are
	 * waiting for a late RoCE netdev are skipped so a single lane cannot
	 * spin the loop forever.
	 */
	for (;;) {
		bool ready;

		catchup = NULL;
		mutex_lock(&state->lock);
		list_for_each_entry(peer, &state->peers, node) {
			struct tbv_rail *rail;

			list_for_each_entry(rail, &peer->rails, node) {
				/*
				 * Read registration state without
				 * rail_register_lock: this is only a hint to
				 * avoid waking the event on rails that have
				 * obviously already been handled or deferred.
				 * The real gates are re-checked inside the
				 * event under rail_register_lock. Taking
				 * rail_register_lock here would invert the lock
				 * order we use in tbv_ibdev_rail_event
				 * (register-then-state).
				 */
				if (READ_ONCE(rail->ibdev) ||
				    READ_ONCE(rail->ibdev_register_failed) ||
				    READ_ONCE(rail->ibdev_register_deferred))
					continue;
				ready = tbv_ibdev_rail_publish_ready_locked(state, rail);
				if (!ready)
					continue;
				tbv_rail_get_publish(rail);
				catchup = rail;
				break;
			}
			if (catchup)
				break;
		}
		mutex_unlock(&state->lock);
		if (!catchup)
			break;
		/*
		 * Ignore the per-rail return: on failure the rail is marked
		 * failed or deferred inside the event, so the next loop
		 * iteration skips it and we make forward progress instead of
		 * pinning the same lane. Other rails should still publish.
		 */
		tbv_ibdev_rail_event(state, catchup, true);
		tbv_rail_put_publish(catchup);
	}
	return 0;
}

void tbv_ibdev_stop(struct tbv_state *state)
{
	struct tbv_ibdev *dev;

	/*
	 * Disable rising-edge registrations before draining. Doing this under
	 * rail_register_lock ensures any in-flight up event either runs to
	 * completion before us (its ib_device is then visible in the loop
	 * below) or observes register_enabled=false and bails out without
	 * publishing.
	 */
	mutex_lock(&state->rail_register_lock);
	state->register_enabled = false;
	mutex_unlock(&state->rail_register_lock);

	state->verbs_registered = false;
	if (state->workqueue)
		flush_workqueue(state->workqueue);

	/*
	 * Unregister every device still published, with a rail or not.
	 * register_enabled is already false above, so no new one appears.
	 * ib_unregister_device may block waiting for verbs ops to drain, so
	 * it runs with no lock held, once the device is off the list.
	 */
	do {
		dev = NULL;
		mutex_lock(&state->rail_register_lock);
		if (!list_empty(&state->ibdevs)) {
			dev = list_first_entry(&state->ibdevs, struct tbv_ibdev,
					       node);
			tbv_ibdev_unlist_locked(state, dev);
		}
		mutex_unlock(&state->rail_register_lock);
		if (dev) {
			pr_info("unregistering ib_device %s\n", dev->name);
			tbv_ibdev_unregister(dev);
		}
	} while (dev);
	if (state->ibdev_reboot_nb_registered) {
		unregister_reboot_notifier(&state->ibdev_reboot_nb);
		state->ibdev_reboot_nb_registered = false;
	}
	cancel_work_sync(&state->ibdev_unpark_work);

	if (state->workqueue)
		flush_workqueue(state->workqueue);
	tbv_ibdev_unregister_netdev_notifier(state);
	ida_destroy(&tbv_qpn_ida);
}
