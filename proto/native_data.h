/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
#ifndef TBV_NATIVE_DATA_H
#define TBV_NATIVE_DATA_H

#include "native_wire.h"

#define TBV_NATIVE_DATA_MAGIC		0x31445654u /* "TVD1" little-endian */
#define TBV_NATIVE_DATA_VERSION		1u
#define TBV_NATIVE_DATA_HDR_SIZE	48u
#define TBV_NATIVE_DATA_FRAME_SIZE	4096u
#define TBV_NATIVE_DATA_MAX_PAYLOAD \
	(TBV_NATIVE_DATA_FRAME_SIZE - TBV_NATIVE_DATA_HDR_SIZE)
/*
 * Largest native message. Gufo's TP2 prefill exchanges a 16,512-row partial
 * of 2,560 floats (169,082,880 bytes) in one RDMA WRITE, and strixfold needs
 * 200 MiB transfers. The receiver counts fragments in u16, so the cap must stay
 * below 65,535 * 4,048 bytes (about 253 MiB). Its per-message reorder entry
 * holds a bitmap sized by this cap, which fills kmalloc-8k above 249 MiB. The
 * kernel checks both at build time.
 */
#define TBV_NATIVE_DATA_MAX_MSG_SIZE	(248u * 1024u * 1024u)
#define TBV_NATIVE_DATA_CREDIT_BATCH	32u
#define TBV_NATIVE_DATA_MAX_FRAGS \
	((TBV_NATIVE_DATA_MAX_MSG_SIZE + TBV_NATIVE_DATA_MAX_PAYLOAD - 1u) / \
	 TBV_NATIVE_DATA_MAX_PAYLOAD)

enum tbv_native_data_op {
	TBV_NATIVE_DATA_OP_SEND = 1,
	TBV_NATIVE_DATA_OP_SEND_ACK = 2,
	TBV_NATIVE_DATA_OP_RDMA_WRITE = 3,
	TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM = 4,
	TBV_NATIVE_DATA_OP_RECV_CREDIT = 5,
	TBV_NATIVE_DATA_OP_SEND_IMM = 6,
	TBV_NATIVE_DATA_OP_RDMA_READ_REQ = 7,
	TBV_NATIVE_DATA_OP_RDMA_READ_RESP = 8,
	TBV_NATIVE_DATA_OP_PATH_CREDIT = 9,
	TBV_NATIVE_DATA_OP_RDMA_READ_ACK = 10,
	TBV_NATIVE_DATA_OP_MAD = 11,
	/*
	 * Multi-hop route advertisement, sent only to a peer that set
	 * TBV_NATIVE_WIRE_CAP_MULTIHOP, as a control frame (no data credit).
	 * The payload is one struct tbv_native_route_adv. Never routed.
	 */
	TBV_NATIVE_DATA_OP_ROUTE = 12,
	TBV_NATIVE_DATA_OP_MAX = TBV_NATIVE_DATA_OP_ROUTE,
};

enum tbv_native_data_flag {
	TBV_NATIVE_DATA_F_LAST = 1u << 0,
	TBV_NATIVE_DATA_F_SOLICITED = 1u << 1,
	TBV_NATIVE_DATA_F_RAW_STREAM = 1u << 2,
	/*
	 * Fragment of an RDMA_WRITE/RDMA_WRITE_IMM whose fragments may arrive
	 * over several rails in any order. The receiver places each fragment at
	 * remote_addr + frag_offset as it arrives. imm_data carries the total
	 * message length, except in the last fragment of an RDMA_WRITE_IMM,
	 * where it carries the immediate data.
	 */
	TBV_NATIVE_DATA_F_BLOCK = 1u << 3,
	/*
	 * PATH_CREDIT only, with TBV_NATIVE_WIRE_CAP_CREDIT_SYNC. CREDIT_SYNC:
	 * imm_data is the total of data credits the receiver has returned on
	 * this path since negotiation (mod 2^32), set as the frame enters the
	 * TX ring, so a lost credit frame is made up by the next one.
	 * CREDIT_REQUEST: a stalled sender asks for a CREDIT_SYNC; psn is its
	 * next path sequence number, set as the frame enters the TX ring, so
	 * the receiver also returns the credits of frames lost at the tail.
	 */
	TBV_NATIVE_DATA_F_CREDIT_SYNC = 1u << 4,
	TBV_NATIVE_DATA_F_CREDIT_REQUEST = 1u << 5,
	/*
	 * Explicit congestion notification: set by a relay forwarding a
	 * routed data frame when its outgoing relay queue is more than half
	 * full, and echoed by the receiver on SEND_ACK / RDMA_READ_ACK /
	 * RDMA_READ_RESP.
	 */
	TBV_NATIVE_DATA_F_CONGESTED = 1u << 6,
};

enum tbv_native_read_ack_status {
	TBV_NATIVE_READ_ACK_OK = 0,
	TBV_NATIVE_READ_ACK_RETRY = 1,
	TBV_NATIVE_READ_ACK_ERROR = 2,
};

enum tbv_native_send_ack_status {
	TBV_NATIVE_SEND_ACK_OK = 0,
	TBV_NATIVE_SEND_ACK_RNR = 1,
	TBV_NATIVE_SEND_ACK_ERROR = 2,
};

struct tbv_native_data_header {
	tbv_wire_u8 opcode;
	tbv_wire_u8 flags;
	tbv_wire_u32 dest_qp;
	tbv_wire_u32 src_qp;
	tbv_wire_u32 psn;
	/*
	 * length is this fragment's payload bytes. frag_offset is this
	 * fragment's byte offset within the operation. For SEND/SEND_IMM,
	 * imm_data is total message bytes, remote_addr is zero, and rkey carries
	 * immediate data for SEND_IMM. For RDMA_WRITE/RDMA_WRITE_IMM,
	 * remote_addr is the base remote IOVA, rkey is the remote key, and
	 * imm_data carries immediate data only for RDMA_WRITE_IMM. For
	 * SEND_ACK, imm_data is enum tbv_native_send_ack_status.
	 */
	tbv_wire_u32 length;
	tbv_wire_u32 imm_data;
	tbv_wire_u64 remote_addr;
	tbv_wire_u32 rkey;
	tbv_wire_u32 frag_offset;
	/*
	 * Routed frames only (TBV_NATIVE_WIRE_CAP_MULTIHOP at every hop). A
	 * routed frame keeps the 48-byte layout and payload size, but its
	 * bytes 0-7 carry the route instead of magic, version and header
	 * size: "TVR", the hops it may still take, and the le16 node ids of
	 * the destination and source hosts. A relay forwards it whole when
	 * route_dst is not its own node; everything after byte 7 is the
	 * endpoints' business. Not routed: routed == 0 and the rest zero.
	 */
	tbv_wire_u8 routed;
	tbv_wire_u8 hop_limit;
	tbv_wire_u16 route_dst;
	tbv_wire_u16 route_src;
};

/* Bytes 0-2 of a routed frame, little-endian, and its byte 3. */
#define TBV_NATIVE_DATA_ROUTED_MAGIC	0x00525654u /* "TVR" */
#define TBV_NATIVE_DATA_ROUTED_MAGIC_MASK 0x00ffffffu
#define TBV_NATIVE_DATA_ROUTED_HOP_OFFSET 3
/* Hops a routed frame may take before a relay drops it. */
#define TBV_NATIVE_DATA_ROUTE_HOP_LIMIT	8u

static inline int tbv_native_data_frame_is_routed(const void *buf,
						  size_t size)
{
	return buf && size >= TBV_NATIVE_DATA_HDR_SIZE &&
	       (tbv_wire_get_le32((const tbv_wire_u8 *)buf) &
		TBV_NATIVE_DATA_ROUTED_MAGIC_MASK) ==
	       TBV_NATIVE_DATA_ROUTED_MAGIC;
}

/*
 * Header bytes 10-11, zero before and ignored by the parser: the sender's
 * per-path sequence number of frames that take a data credit, set as the
 * frame enters the TX ring. A receiver that sees a gap knows frames were
 * lost on the path and returns their credits, which would otherwise be gone
 * for good. Without the PRESENT bit a frame carries no number.
 */
#define TBV_NATIVE_DATA_PATH_SEQ_OFFSET 10
#define TBV_NATIVE_DATA_PATH_SEQ_PRESENT 0x8000u
#define TBV_NATIVE_DATA_PATH_SEQ_MASK 0x7fffu

/* Header field offsets, as tbv_native_data_build_header() lays them out. */
#define TBV_NATIVE_DATA_OPCODE_OFFSET 8
#define TBV_NATIVE_DATA_FLAGS_OFFSET 9
#define TBV_NATIVE_DATA_PSN_OFFSET 20
#define TBV_NATIVE_DATA_IMM_DATA_OFFSET 28

static inline tbv_wire_u32
tbv_native_data_credit_return_threshold(tbv_wire_u32 credit_window)
{
	if (credit_window && credit_window < TBV_NATIVE_DATA_CREDIT_BATCH)
		return credit_window;
	return TBV_NATIVE_DATA_CREDIT_BATCH;
}

static inline tbv_wire_u32
tbv_native_data_start_credit_required(tbv_wire_u32 frames,
				      tbv_wire_u32 credit_window)
{
	tbv_wire_u32 threshold;

	if (!frames)
		return 0;

	threshold = tbv_native_data_credit_return_threshold(credit_window);
	return frames < threshold ? frames : threshold;
}

static inline int
tbv_native_data_build_header(void *buf, size_t size,
			     const struct tbv_native_data_header *hdr)
{
	tbv_wire_u8 *p = buf;

	if (!p || !hdr)
		return -EINVAL;
	if (size < TBV_NATIVE_DATA_HDR_SIZE)
		return -ENOSPC;
	if (!hdr->opcode || hdr->opcode > TBV_NATIVE_DATA_OP_MAX)
		return -EINVAL;
	if (hdr->length > ((hdr->flags & TBV_NATIVE_DATA_F_RAW_STREAM) ?
			   TBV_NATIVE_DATA_MAX_MSG_SIZE :
			   TBV_NATIVE_DATA_MAX_PAYLOAD))
		return -EMSGSIZE;

	if (hdr->routed && (!hdr->hop_limit || !hdr->route_dst ||
			    hdr->opcode == TBV_NATIVE_DATA_OP_ROUTE ||
			    (hdr->flags & TBV_NATIVE_DATA_F_RAW_STREAM)))
		return -EINVAL;

	memset(p, 0, TBV_NATIVE_DATA_HDR_SIZE);
	if (hdr->routed) {
		tbv_wire_put_le32(p, TBV_NATIVE_DATA_ROUTED_MAGIC |
				     ((tbv_wire_u32)hdr->hop_limit << 24));
		tbv_wire_put_le16(p + 4, hdr->route_dst);
		tbv_wire_put_le16(p + 6, hdr->route_src);
	} else {
		tbv_wire_put_le32(p, TBV_NATIVE_DATA_MAGIC);
		tbv_wire_put_le16(p + 4, TBV_NATIVE_DATA_VERSION);
		tbv_wire_put_le16(p + 6, TBV_NATIVE_DATA_HDR_SIZE);
	}
	p[8] = hdr->opcode;
	p[9] = hdr->flags;
	tbv_wire_put_le32(p + 12, hdr->dest_qp);
	tbv_wire_put_le32(p + 16, hdr->src_qp);
	tbv_wire_put_le32(p + 20, hdr->psn);
	tbv_wire_put_le32(p + 24, hdr->length);
	tbv_wire_put_le32(p + 28, hdr->imm_data);
	tbv_wire_put_le64(p + 32, hdr->remote_addr);
	tbv_wire_put_le32(p + 40, hdr->rkey);
	tbv_wire_put_le32(p + 44, hdr->frag_offset);

	return TBV_NATIVE_DATA_HDR_SIZE;
}

static inline int
tbv_native_data_parse_header(const void *buf, size_t size,
			     struct tbv_native_data_header *hdr)
{
	const tbv_wire_u8 *p = buf;
	tbv_wire_u16 version;
	tbv_wire_u16 header_size;

	if (!p || !hdr)
		return -EINVAL;
	if (size < TBV_NATIVE_DATA_HDR_SIZE)
		return -EINVAL;
	if (tbv_native_data_frame_is_routed(p, size)) {
		memset(hdr, 0, sizeof(*hdr));
		hdr->routed = 1;
		hdr->hop_limit = p[TBV_NATIVE_DATA_ROUTED_HOP_OFFSET];
		hdr->route_dst = tbv_wire_get_le16(p + 4);
		hdr->route_src = tbv_wire_get_le16(p + 6);
		if (!hdr->hop_limit || !hdr->route_dst)
			return -EINVAL;
	} else {
		if (tbv_wire_get_le32(p) != TBV_NATIVE_DATA_MAGIC)
			return -EINVAL;

		version = tbv_wire_get_le16(p + 4);
		header_size = tbv_wire_get_le16(p + 6);
		if (version != TBV_NATIVE_DATA_VERSION ||
		    header_size != TBV_NATIVE_DATA_HDR_SIZE)
			return -EINVAL;
		memset(hdr, 0, sizeof(*hdr));
	}

	hdr->opcode = p[8];
	hdr->flags = p[9];
	hdr->dest_qp = tbv_wire_get_le32(p + 12);
	hdr->src_qp = tbv_wire_get_le32(p + 16);
	hdr->psn = tbv_wire_get_le32(p + 20);
	hdr->length = tbv_wire_get_le32(p + 24);
	hdr->imm_data = tbv_wire_get_le32(p + 28);
	hdr->remote_addr = tbv_wire_get_le64(p + 32);
	hdr->rkey = tbv_wire_get_le32(p + 40);
	hdr->frag_offset = tbv_wire_get_le32(p + 44);

	if (!hdr->opcode || hdr->opcode > TBV_NATIVE_DATA_OP_MAX)
		return -EINVAL;
	if (hdr->routed && (hdr->opcode == TBV_NATIVE_DATA_OP_ROUTE ||
			    (hdr->flags & TBV_NATIVE_DATA_F_RAW_STREAM)))
		return -EINVAL;
	if (hdr->length > ((hdr->flags & TBV_NATIVE_DATA_F_RAW_STREAM) ?
			   TBV_NATIVE_DATA_MAX_MSG_SIZE :
			   TBV_NATIVE_DATA_MAX_PAYLOAD))
		return -EMSGSIZE;

	return 0;
}

static inline int
tbv_native_data_raw_payload_header(const struct tbv_native_data_header *stream,
				   tbv_wire_u32 done,
				   tbv_wire_u32 remaining,
				   tbv_wire_u32 payload_len,
				   struct tbv_native_data_header *payload)
{
	if (!stream || !payload)
		return -EINVAL;
	if (!(stream->flags & TBV_NATIVE_DATA_F_RAW_STREAM))
		return -EINVAL;
	if (!payload_len || payload_len > remaining)
		return -EINVAL;

	*payload = *stream;
	payload->flags &= ~(TBV_NATIVE_DATA_F_RAW_STREAM |
			    TBV_NATIVE_DATA_F_LAST |
			    TBV_NATIVE_DATA_F_SOLICITED);
	if (payload_len == remaining)
		payload->flags |= stream->flags &
				  (TBV_NATIVE_DATA_F_LAST |
				   TBV_NATIVE_DATA_F_SOLICITED);
	payload->length = payload_len;
	payload->frag_offset = done;
	return 0;
}

static inline int
tbv_native_data_fragment_shape(tbv_wire_u32 total_len,
			       tbv_wire_u32 max_payload,
			       tbv_wire_u32 max_frags,
			       tbv_wire_u32 offset,
			       tbv_wire_u32 len,
			       bool last,
			       tbv_wire_u32 *frag_idx,
			       tbv_wire_u32 *frag_count)
{
	tbv_wire_u32 idx;
	tbv_wire_u32 count;
	tbv_wire_u32 expected_len;

	if (!max_payload || !max_frags || !frag_idx || !frag_count)
		return -EINVAL;

	if (!total_len) {
		if (offset || len || !last)
			return -EINVAL;
		*frag_idx = 0;
		*frag_count = 1;
		return 0;
	}

	if (offset % max_payload)
		return -EINVAL;
	idx = offset / max_payload;
	count = (total_len + max_payload - 1u) / max_payload;
	if (idx >= count || count > max_frags)
		return -EINVAL;

	expected_len = idx == count - 1 ?
			      total_len - idx * max_payload : max_payload;
	if (len != expected_len)
		return -EINVAL;
	if (last != (idx == count - 1))
		return -EINVAL;

	*frag_idx = idx;
	*frag_count = count;
	return 0;
}

/*
 * TBV_NATIVE_DATA_OP_ROUTE payload: what the sender knows about one host.
 * hops is the sender's distance to it (0: the sender itself;
 * TBV_NATIVE_ROUTE_HOPS_INFINITY: unreachable, or reachable only back
 * through the receiver), bw_mbps the bottleneck link bandwidth on the
 * sender's path to it (U32_MAX for the sender itself), gids the RoCE GIDs
 * that host's verbs devices use (TBV_NATIVE_ROUTE_F_TRUNCATED: it has
 * more). TBV_NATIVE_ROUTE_F_EXCLUSIVE, only in a host's own advertisement
 * (hops 0): the sender keeps the link this frame came over to traffic
 * between the two hosts at its ends, so the receiver must neither route
 * through it nor tell other hosts about routes over it. A build that
 * predates the flag rejects the frame, so it never hears the link and
 * never routes over it either. Layout: host_id[16], le16 node, u8 hops,
 * u8 flags, le32 bw_mbps, le16 gid_count, le16 reserved (0),
 * gids[gid_count][16].
 */
#define TBV_NATIVE_ROUTE_MAX_GIDS	10u
#define TBV_NATIVE_ROUTE_ADV_FIXED	28u
#define TBV_NATIVE_ROUTE_ADV_SIZE(gids) \
	(TBV_NATIVE_ROUTE_ADV_FIXED + (gids) * 16u)
#define TBV_NATIVE_ROUTE_HOPS_INFINITY	16u
#define TBV_NATIVE_ROUTE_F_TRUNCATED	0x1u
#define TBV_NATIVE_ROUTE_F_EXCLUSIVE	0x2u
#define TBV_NATIVE_ROUTE_F_KNOWN \
	(TBV_NATIVE_ROUTE_F_TRUNCATED | TBV_NATIVE_ROUTE_F_EXCLUSIVE)

struct tbv_native_route_adv {
	tbv_wire_u8 host_id[16];
	tbv_wire_u16 node;
	tbv_wire_u8 hops;
	tbv_wire_u8 flags;
	tbv_wire_u32 bw_mbps;
	tbv_wire_u16 gid_count;
	tbv_wire_u8 gids[TBV_NATIVE_ROUTE_MAX_GIDS][16];
};

/* Builds header and payload; returns the frame length. */
static inline int
tbv_native_route_build(void *buf, size_t size,
		       const struct tbv_native_route_adv *adv)
{
	struct tbv_native_data_header hdr;
	tbv_wire_u8 *p = (tbv_wire_u8 *)buf + TBV_NATIVE_DATA_HDR_SIZE;
	tbv_wire_u32 plen;
	int ret;

	if (!buf || !adv || adv->gid_count > TBV_NATIVE_ROUTE_MAX_GIDS ||
	    !adv->node || adv->hops > TBV_NATIVE_ROUTE_HOPS_INFINITY ||
	    (adv->flags & ~TBV_NATIVE_ROUTE_F_KNOWN) ||
	    ((adv->flags & TBV_NATIVE_ROUTE_F_EXCLUSIVE) && adv->hops))
		return -EINVAL;
	plen = TBV_NATIVE_ROUTE_ADV_SIZE(adv->gid_count);
	if (size < TBV_NATIVE_DATA_HDR_SIZE + plen)
		return -ENOSPC;

	memset(&hdr, 0, sizeof(hdr));
	hdr.opcode = TBV_NATIVE_DATA_OP_ROUTE;
	hdr.length = plen;
	ret = tbv_native_data_build_header(buf, size, &hdr);
	if (ret < 0)
		return ret;
	memset(p, 0, plen);
	memcpy(p, adv->host_id, 16);
	tbv_wire_put_le16(p + 16, adv->node);
	p[18] = adv->hops;
	p[19] = adv->flags;
	tbv_wire_put_le32(p + 20, adv->bw_mbps);
	tbv_wire_put_le16(p + 24, adv->gid_count);
	memcpy(p + TBV_NATIVE_ROUTE_ADV_FIXED, adv->gids,
	       adv->gid_count * 16u);
	return (int)(TBV_NATIVE_DATA_HDR_SIZE + plen);
}

/* Parses the payload of a ROUTE frame whose header is @hdr. */
static inline int
tbv_native_route_parse(const struct tbv_native_data_header *hdr,
		       const void *payload, size_t size,
		       struct tbv_native_route_adv *adv)
{
	const tbv_wire_u8 *p = payload;
	tbv_wire_u16 count;

	if (!hdr || !p || !adv || hdr->opcode != TBV_NATIVE_DATA_OP_ROUTE ||
	    hdr->routed || hdr->flags || hdr->dest_qp || hdr->src_qp ||
	    hdr->length < TBV_NATIVE_ROUTE_ADV_FIXED || hdr->length > size)
		return -EINVAL;
	count = tbv_wire_get_le16(p + 24);
	if (count > TBV_NATIVE_ROUTE_MAX_GIDS ||
	    hdr->length != TBV_NATIVE_ROUTE_ADV_SIZE(count) ||
	    tbv_wire_get_le16(p + 26))
		return -EINVAL;
	memset(adv, 0, sizeof(*adv));
	memcpy(adv->host_id, p, 16);
	adv->node = tbv_wire_get_le16(p + 16);
	adv->hops = p[18];
	adv->flags = p[19];
	adv->bw_mbps = tbv_wire_get_le32(p + 20);
	adv->gid_count = count;
	memcpy(adv->gids, p + TBV_NATIVE_ROUTE_ADV_FIXED, count * 16u);
	if (!adv->node || adv->hops > TBV_NATIVE_ROUTE_HOPS_INFINITY ||
	    (adv->flags & ~TBV_NATIVE_ROUTE_F_KNOWN) ||
	    ((adv->flags & TBV_NATIVE_ROUTE_F_EXCLUSIVE) && adv->hops))
		return -EINVAL;
	return 0;
}

#endif /* TBV_NATIVE_DATA_H */
