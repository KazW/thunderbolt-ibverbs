/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TBV_NATIVE_WIRE_H
#define TBV_NATIVE_WIRE_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
typedef u8 tbv_wire_u8;
typedef u16 tbv_wire_u16;
typedef u32 tbv_wire_u32;
typedef u64 tbv_wire_u64;
#else
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef uint8_t tbv_wire_u8;
typedef uint16_t tbv_wire_u16;
typedef uint32_t tbv_wire_u32;
typedef uint64_t tbv_wire_u64;
#endif

#define TBV_NATIVE_WIRE_MAGIC		0x31564254u /* "TBV1" little-endian */
/*
 * Protocol revision number carried in every native control header. Both
 * hosts must run the same revision; bump it when a message both hosts must
 * understand changes. An optional op that an older build drops unparsed
 * (as HOST_INFO) is added without a bump.
 */
#define TBV_NATIVE_WIRE_VERSION		3u
#define TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE 32u
#define TBV_NATIVE_WIRE_HDR_SIZE	16u
#define TBV_NATIVE_WIRE_ID_SIZE		16u
#define TBV_NATIVE_WIRE_HELLO_SIZE	(40u + 2u * TBV_NATIVE_WIRE_ID_SIZE)
#define TBV_NATIVE_WIRE_HELLO_MSG_SIZE \
	(TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE + TBV_NATIVE_WIRE_HDR_SIZE + \
	 TBV_NATIVE_WIRE_HELLO_SIZE)

static const tbv_wire_u8 tbv_native_wire_uuid[16] = {
	0x7c, 0x2c, 0x8f, 0x1e, 0x5b, 0x4d, 0x4a, 0x01,
	0x9f, 0x3a, 0x2b, 0x8e, 0x6d, 0x4c, 0x1a, 0x07,
};

enum tbv_native_wire_op {
	TBV_NATIVE_WIRE_OP_HELLO = 1,
	TBV_NATIVE_WIRE_OP_HELLO_ACK = 2,
	TBV_NATIVE_WIRE_OP_READY = 3,
	TBV_NATIVE_WIRE_OP_READY_ACK = 4,
	/*
	 * Optional, once a link is data-ready: the sender names its host and
	 * the RoCE GIDs its verbs devices use, and the ACK carries the
	 * responder's. A QP is routed to the host that owns its destination
	 * GID. A build without these ops drops them (the type is not one it
	 * parses), so the request times out and routing falls back. 5-12 are
	 * the DMABUF control ops, which share the UUID.
	 */
	TBV_NATIVE_WIRE_OP_HOST_INFO = 16,
	TBV_NATIVE_WIRE_OP_HOST_INFO_ACK = 17,
	/*
	 * Optional, to a peer that advertises TBV_NATIVE_WIRE_CAP_RAIL_DOWN:
	 * the sender's rail is going away (unbind, unload, shutdown), so the
	 * receiver resets its end of the path and waits for a new HELLO. HELLO
	 * layout; sent once without a reply, as XDomain matches replies by
	 * route and UUID only. A build without the op drops it unparsed.
	 */
	TBV_NATIVE_WIRE_OP_RAIL_DOWN = 18,
};

enum tbv_native_wire_cap {
	TBV_NATIVE_WIRE_CAP_UC = 1u << 0,
	TBV_NATIVE_WIRE_CAP_RC = 1u << 1,
	TBV_NATIVE_WIRE_CAP_MULTI_RAIL = 1u << 2,
	/* Verbs-owned descriptor transport and kernel USB4 rendezvous. */
	TBV_NATIVE_WIRE_CAP_DMABUF_VERBS = 1u << 4,
	/*
	 * PATH_CREDIT frames carry the receiver's cumulative credit total
	 * (TBV_NATIVE_DATA_F_CREDIT_SYNC) and a stalled sender may ask for it
	 * (TBV_NATIVE_DATA_F_CREDIT_REQUEST). Used on a path only when both
	 * ends advertise it; older builds ignore the bit and keep deltas.
	 */
	TBV_NATIVE_WIRE_CAP_CREDIT_SYNC = 1u << 5,
	/*
	 * The sender takes TBV_NATIVE_DATA_OP_ROUTE advertisements and routed
	 * data frames (bytes 0-2 "TVR", see native_data.h) on this link: it
	 * delivers those addressed to its node and relays the others. Routed
	 * frames and ROUTE frames are only ever sent to a link whose remote
	 * end set this bit; older builds ignore it.
	 */
	TBV_NATIVE_WIRE_CAP_MULTIHOP = 1u << 6,
	/*
	 * The sender takes TBV_NATIVE_WIRE_OP_RAIL_DOWN, and its HELLO and
	 * HELLO_ACK carry its rail's incarnation tag (nonzero) in the header
	 * flags: a HELLO with a new tag on a negotiated path comes from a
	 * restarted remote rail, so the path is reset before it is used again.
	 */
	TBV_NATIVE_WIRE_CAP_RAIL_DOWN = 1u << 7,
	/*
	 * The sender's local NHI supports and prefers hardware E2E flow
	 * control (Intel NHI in auto mode, or explicit native_e2e=1). In auto
	 * mode a rail enables E2E if and only if both ends advertise this bit;
	 * AMD NHIs and older builds omit it, keeping AMD<->AMD, Intel<->AMD,
	 * and mixed-version links at e2e=0.
	 */
	TBV_NATIVE_WIRE_CAP_E2E_AUTO = 1u << 8,
};

enum tbv_native_wire_path_flag {
	TBV_NATIVE_WIRE_PATH_FRAME = 1u << 0,
	TBV_NATIVE_WIRE_PATH_E2E = 1u << 1,
};

#define TBV_NATIVE_E2E_AUTO	(-1)

static inline bool tbv_native_e2e_advertise_auto(int mode,
						 bool local_intel_nhi)
{
	if (mode == 0)
		return false;
	if (mode > 0)
		return true;
	return local_intel_nhi;
}

static inline bool tbv_native_e2e_target(int mode, bool local_intel_nhi,
					 tbv_wire_u32 remote_caps)
{
	if (mode >= 0)
		return mode > 0;
	return local_intel_nhi &&
	       !!(remote_caps & TBV_NATIVE_WIRE_CAP_E2E_AUTO);
}

static inline bool tbv_native_e2e_remote_target(int mode, bool local_intel_nhi,
						tbv_wire_u32 remote_caps,
						tbv_wire_u32 remote_path_flags)
{
	if (remote_path_flags & TBV_NATIVE_WIRE_PATH_E2E)
		return true;
	return !!(remote_caps & TBV_NATIVE_WIRE_CAP_E2E_AUTO) &&
	       tbv_native_e2e_advertise_auto(mode, local_intel_nhi);
}

struct tbv_native_wire_info {
	tbv_wire_u16 op;
	tbv_wire_u16 flags;
	tbv_wire_u16 version;
	tbv_wire_u8 xdomain_sequence;
	tbv_wire_u32 seq;
	tbv_wire_u64 route;
};

struct tbv_native_wire_hello {
	tbv_wire_u32 capabilities;
	tbv_wire_u32 rail_id;
	tbv_wire_u64 route;
	tbv_wire_u32 tx_hop;
	tbv_wire_u32 rx_hop;
	tbv_wire_u32 transmit_path;
	tbv_wire_u32 tx_ring_size;
	tbv_wire_u32 rx_ring_size;
	tbv_wire_u32 path_flags;
	/*
	 * Always present: the UUID of the sender's host router on the link
	 * that carries the message, and a per-boot identity of the sending
	 * host. They name the link and the host even when the receiver's
	 * XDomain protocol handler does not report which link a message came
	 * from.
	 */
	tbv_wire_u8 src_domain[TBV_NATIVE_WIRE_ID_SIZE];
	tbv_wire_u8 host_id[TBV_NATIVE_WIRE_ID_SIZE];
};

static inline void tbv_wire_put_le16(tbv_wire_u8 *p, tbv_wire_u16 value)
{
	p[0] = value & 0xffu;
	p[1] = value >> 8;
}

static inline void tbv_wire_put_le32(tbv_wire_u8 *p, tbv_wire_u32 value)
{
	p[0] = value & 0xffu;
	p[1] = (value >> 8) & 0xffu;
	p[2] = (value >> 16) & 0xffu;
	p[3] = value >> 24;
}

static inline void tbv_wire_put_le64(tbv_wire_u8 *p, tbv_wire_u64 value)
{
	tbv_wire_put_le32(p, value & 0xffffffffull);
	tbv_wire_put_le32(p + 4, value >> 32);
}

static inline tbv_wire_u16 tbv_wire_get_le16(const tbv_wire_u8 *p)
{
	return (tbv_wire_u16)p[0] | ((tbv_wire_u16)p[1] << 8);
}

static inline tbv_wire_u32 tbv_wire_get_le32(const tbv_wire_u8 *p)
{
	return (tbv_wire_u32)p[0] |
	       ((tbv_wire_u32)p[1] << 8) |
	       ((tbv_wire_u32)p[2] << 16) |
	       ((tbv_wire_u32)p[3] << 24);
}

static inline tbv_wire_u64 tbv_wire_get_le64(const tbv_wire_u8 *p)
{
	return (tbv_wire_u64)tbv_wire_get_le32(p) |
	       ((tbv_wire_u64)tbv_wire_get_le32(p + 4) << 32);
}

static inline void tbv_native_wire_put_header(tbv_wire_u8 *p,
					      tbv_wire_u16 op,
					      tbv_wire_u16 length,
					      tbv_wire_u16 flags,
					      tbv_wire_u32 seq)
{
	tbv_wire_put_le32(p, TBV_NATIVE_WIRE_MAGIC);
	tbv_wire_put_le16(p + 4, TBV_NATIVE_WIRE_VERSION);
	tbv_wire_put_le16(p + 6, op);
	tbv_wire_put_le16(p + 8, length);
	tbv_wire_put_le16(p + 10, flags);
	tbv_wire_put_le32(p + 12, seq);
}

static inline void tbv_native_wire_put_xdomain_header(tbv_wire_u8 *p,
						     tbv_wire_u64 route,
						     tbv_wire_u8 sequence,
						     tbv_wire_u32 type,
						     tbv_wire_u16 size)
{
	tbv_wire_u32 length_sn = (size - 12u) / 4u;

	length_sn |= ((tbv_wire_u32)sequence & 0x3u) << 27;

	tbv_wire_put_le32(p, route >> 32);
	tbv_wire_put_le32(p + 4, route & 0xffffffffull);
	tbv_wire_put_le32(p + 8, length_sn);
	memcpy(p + 12, tbv_native_wire_uuid, sizeof(tbv_native_wire_uuid));
	tbv_wire_put_le32(p + 28, type);
}

static inline tbv_wire_u64 tbv_native_wire_xdomain_route(const void *buf)
{
	const tbv_wire_u8 *p = buf;

	return (((tbv_wire_u64)tbv_wire_get_le32(p) << 32) |
		tbv_wire_get_le32(p + 4)) & ~(1ull << 63);
}

static inline int
tbv_native_wire_build_hello(void *buf, size_t size,
			    const struct tbv_native_wire_hello *hello,
			    tbv_wire_u16 op, tbv_wire_u16 flags,
			    tbv_wire_u32 seq, tbv_wire_u64 route,
			    tbv_wire_u8 xdomain_sequence)
{
	tbv_wire_u8 *p = buf;

	if (!p || !hello)
		return -EINVAL;

	if (op != TBV_NATIVE_WIRE_OP_HELLO &&
	    op != TBV_NATIVE_WIRE_OP_HELLO_ACK &&
	    op != TBV_NATIVE_WIRE_OP_READY &&
	    op != TBV_NATIVE_WIRE_OP_READY_ACK &&
	    op != TBV_NATIVE_WIRE_OP_RAIL_DOWN)
		return -EINVAL;

	if (size < TBV_NATIVE_WIRE_HELLO_MSG_SIZE)
		return -ENOSPC;

	memset(p, 0, TBV_NATIVE_WIRE_HELLO_MSG_SIZE);
	tbv_native_wire_put_xdomain_header(p, route, xdomain_sequence, op,
					   TBV_NATIVE_WIRE_HELLO_MSG_SIZE);
	p += TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE;
	tbv_native_wire_put_header(p, op, TBV_NATIVE_WIRE_HELLO_MSG_SIZE,
				   flags, seq);

	p += TBV_NATIVE_WIRE_HDR_SIZE;
	tbv_wire_put_le32(p, hello->capabilities);
	tbv_wire_put_le32(p + 4, hello->rail_id);
	tbv_wire_put_le64(p + 8, hello->route);
	tbv_wire_put_le32(p + 16, hello->tx_hop);
	tbv_wire_put_le32(p + 20, hello->rx_hop);
	tbv_wire_put_le32(p + 24, hello->transmit_path);
	tbv_wire_put_le32(p + 28, hello->tx_ring_size);
	tbv_wire_put_le32(p + 32, hello->rx_ring_size);
	tbv_wire_put_le32(p + 36, hello->path_flags);
	memcpy(p + 40, hello->src_domain, TBV_NATIVE_WIRE_ID_SIZE);
	memcpy(p + 40 + TBV_NATIVE_WIRE_ID_SIZE, hello->host_id,
	       TBV_NATIVE_WIRE_ID_SIZE);

	return TBV_NATIVE_WIRE_HELLO_MSG_SIZE;
}

static inline int
tbv_native_wire_parse_hello(const void *buf, size_t size,
			    struct tbv_native_wire_hello *hello,
			    struct tbv_native_wire_info *info)
{
	const tbv_wire_u8 *p = buf;
	tbv_wire_u16 op;
	tbv_wire_u16 length;
	tbv_wire_u16 version;
	tbv_wire_u32 length_sn;
	tbv_wire_u32 msg_size;

	if (!p || !hello)
		return -EINVAL;

	if (size < TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE + TBV_NATIVE_WIRE_HDR_SIZE)
		return -EINVAL;

	if (memcmp(p + 12, tbv_native_wire_uuid,
		   sizeof(tbv_native_wire_uuid)) != 0)
		return -EINVAL;

	if (tbv_wire_get_le32(p + 28) != TBV_NATIVE_WIRE_OP_HELLO &&
	    tbv_wire_get_le32(p + 28) != TBV_NATIVE_WIRE_OP_HELLO_ACK &&
	    tbv_wire_get_le32(p + 28) != TBV_NATIVE_WIRE_OP_READY &&
	    tbv_wire_get_le32(p + 28) != TBV_NATIVE_WIRE_OP_READY_ACK &&
	    tbv_wire_get_le32(p + 28) != TBV_NATIVE_WIRE_OP_RAIL_DOWN)
		return -EINVAL;

	length_sn = tbv_wire_get_le32(p + 8);
	if (info) {
		info->xdomain_sequence = (length_sn >> 27) & 0x3u;
		info->route = tbv_native_wire_xdomain_route(p);
	}

	p += TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE;
	if (tbv_wire_get_le32(p) != TBV_NATIVE_WIRE_MAGIC)
		return -EINVAL;

	version = tbv_wire_get_le16(p + 4);
	if (info)
		info->version = version;
	if (version != TBV_NATIVE_WIRE_VERSION)
		return -EPROTONOSUPPORT;

	msg_size = TBV_NATIVE_WIRE_HELLO_MSG_SIZE;
	if (size < msg_size ||
	    (length_sn & 0x3fu) != (msg_size - 12u) / 4u)
		return -EINVAL;

	op = tbv_wire_get_le16(p + 6);
	if (op != TBV_NATIVE_WIRE_OP_HELLO &&
	    op != TBV_NATIVE_WIRE_OP_HELLO_ACK &&
	    op != TBV_NATIVE_WIRE_OP_READY &&
	    op != TBV_NATIVE_WIRE_OP_READY_ACK &&
	    op != TBV_NATIVE_WIRE_OP_RAIL_DOWN)
		return -EINVAL;

	if (op != tbv_wire_get_le32((const tbv_wire_u8 *)buf + 28))
		return -EINVAL;

	length = tbv_wire_get_le16(p + 8);
	if (length != msg_size)
		return -EINVAL;

	if (info) {
		info->op = op;
		info->flags = tbv_wire_get_le16(p + 10);
		info->seq = tbv_wire_get_le32(p + 12);
	}

	p += TBV_NATIVE_WIRE_HDR_SIZE;
	hello->capabilities = tbv_wire_get_le32(p);
	hello->rail_id = tbv_wire_get_le32(p + 4);
	hello->route = tbv_wire_get_le64(p + 8);
	hello->tx_hop = tbv_wire_get_le32(p + 16);
	hello->rx_hop = tbv_wire_get_le32(p + 20);
	hello->transmit_path = tbv_wire_get_le32(p + 24);
	hello->tx_ring_size = tbv_wire_get_le32(p + 28);
	hello->rx_ring_size = tbv_wire_get_le32(p + 32);
	hello->path_flags = tbv_wire_get_le32(p + 36);
	memcpy(hello->src_domain, p + 40, TBV_NATIVE_WIRE_ID_SIZE);
	memcpy(hello->host_id, p + 40 + TBV_NATIVE_WIRE_ID_SIZE,
	       TBV_NATIVE_WIRE_ID_SIZE);

	return 0;
}

#define TBV_NATIVE_WIRE_GID_SIZE	16u
/* Keeps the largest message under the 256-byte XDomain packet. */
#define TBV_NATIVE_WIRE_HOST_INFO_MAX_GIDS 10u
/* src_domain, host_id, le16 gid_count, le16 reserved (0). */
#define TBV_NATIVE_WIRE_HOST_INFO_FIXED	(2u * TBV_NATIVE_WIRE_ID_SIZE + 4u)
/*
 * Header flag: the sender owns more GIDs than the message carries, so a GID
 * that no host lists may still be one of its.
 */
#define TBV_NATIVE_WIRE_HOST_INFO_F_TRUNCATED 0x1u
#define TBV_NATIVE_WIRE_HOST_INFO_MSG_SIZE(gids) \
	(TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE + TBV_NATIVE_WIRE_HDR_SIZE + \
	 TBV_NATIVE_WIRE_HOST_INFO_FIXED + (gids) * TBV_NATIVE_WIRE_GID_SIZE)
#define TBV_NATIVE_WIRE_HOST_INFO_MAX_MSG_SIZE \
	TBV_NATIVE_WIRE_HOST_INFO_MSG_SIZE(TBV_NATIVE_WIRE_HOST_INFO_MAX_GIDS)

struct tbv_native_wire_host_info {
	/* As in HELLO: the sender's host router UUID on this link. */
	tbv_wire_u8 src_domain[TBV_NATIVE_WIRE_ID_SIZE];
	tbv_wire_u8 host_id[TBV_NATIVE_WIRE_ID_SIZE];
	tbv_wire_u16 gid_count;
	tbv_wire_u16 flags;
	tbv_wire_u8 gids[TBV_NATIVE_WIRE_HOST_INFO_MAX_GIDS]
		       [TBV_NATIVE_WIRE_GID_SIZE];
};

static inline int
tbv_native_wire_build_host_info(void *buf, size_t size,
				const struct tbv_native_wire_host_info *hi,
				tbv_wire_u16 op, tbv_wire_u32 seq,
				tbv_wire_u64 route,
				tbv_wire_u8 xdomain_sequence)
{
	tbv_wire_u8 *p = buf;
	tbv_wire_u32 msg_size;

	if (!p || !hi || hi->gid_count > TBV_NATIVE_WIRE_HOST_INFO_MAX_GIDS)
		return -EINVAL;
	if (op != TBV_NATIVE_WIRE_OP_HOST_INFO &&
	    op != TBV_NATIVE_WIRE_OP_HOST_INFO_ACK)
		return -EINVAL;
	if (hi->flags & ~TBV_NATIVE_WIRE_HOST_INFO_F_TRUNCATED)
		return -EINVAL;

	msg_size = TBV_NATIVE_WIRE_HOST_INFO_MSG_SIZE(hi->gid_count);
	if (size < msg_size)
		return -ENOSPC;

	memset(p, 0, msg_size);
	tbv_native_wire_put_xdomain_header(p, route, xdomain_sequence, op,
					   msg_size);
	p += TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE;
	tbv_native_wire_put_header(p, op, msg_size, hi->flags, seq);
	p += TBV_NATIVE_WIRE_HDR_SIZE;
	memcpy(p, hi->src_domain, TBV_NATIVE_WIRE_ID_SIZE);
	memcpy(p + TBV_NATIVE_WIRE_ID_SIZE, hi->host_id,
	       TBV_NATIVE_WIRE_ID_SIZE);
	tbv_wire_put_le16(p + 2 * TBV_NATIVE_WIRE_ID_SIZE, hi->gid_count);
	memcpy(p + TBV_NATIVE_WIRE_HOST_INFO_FIXED, hi->gids,
	       hi->gid_count * TBV_NATIVE_WIRE_GID_SIZE);

	return msg_size;
}

/*
 * Returns -ENOENT when buf is not a HOST_INFO message at all, so the caller
 * can go on to the other parsers.
 */
static inline int
tbv_native_wire_parse_host_info(const void *buf, size_t size,
				struct tbv_native_wire_host_info *hi,
				struct tbv_native_wire_info *info)
{
	const tbv_wire_u8 *p = buf;
	tbv_wire_u32 type;
	tbv_wire_u32 msg_size;
	tbv_wire_u16 op;
	tbv_wire_u16 count;
	tbv_wire_u16 flags;

	if (!p || !hi ||
	    size < TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE + TBV_NATIVE_WIRE_HDR_SIZE ||
	    memcmp(p + 12, tbv_native_wire_uuid, sizeof(tbv_native_wire_uuid)))
		return -ENOENT;
	type = tbv_wire_get_le32(p + 28);
	if (type != TBV_NATIVE_WIRE_OP_HOST_INFO &&
	    type != TBV_NATIVE_WIRE_OP_HOST_INFO_ACK)
		return -ENOENT;

	if (info) {
		tbv_wire_u32 length_sn = tbv_wire_get_le32(p + 8);

		info->xdomain_sequence = (length_sn >> 27) & 0x3u;
		info->route = tbv_native_wire_xdomain_route(p);
	}

	p += TBV_NATIVE_WIRE_XDOMAIN_HDR_SIZE;
	if (tbv_wire_get_le32(p) != TBV_NATIVE_WIRE_MAGIC ||
	    tbv_wire_get_le16(p + 4) != TBV_NATIVE_WIRE_VERSION)
		return -EINVAL;
	op = tbv_wire_get_le16(p + 6);
	if (op != type)
		return -EINVAL;
	if (size < TBV_NATIVE_WIRE_HOST_INFO_MSG_SIZE(0))
		return -EINVAL;
	count = tbv_wire_get_le16(p + TBV_NATIVE_WIRE_HDR_SIZE +
				  2 * TBV_NATIVE_WIRE_ID_SIZE);
	if (count > TBV_NATIVE_WIRE_HOST_INFO_MAX_GIDS ||
	    tbv_wire_get_le16(p + TBV_NATIVE_WIRE_HDR_SIZE +
			      2 * TBV_NATIVE_WIRE_ID_SIZE + 2))
		return -EINVAL;
	msg_size = TBV_NATIVE_WIRE_HOST_INFO_MSG_SIZE(count);
	if (size < msg_size || tbv_wire_get_le16(p + 8) != msg_size ||
	    (tbv_wire_get_le32((const tbv_wire_u8 *)buf + 8) & 0x3fu) !=
	    (msg_size - 12u) / 4u)
		return -EINVAL;

	flags = tbv_wire_get_le16(p + 10);
	if (info) {
		info->op = op;
		info->flags = flags;
		info->version = TBV_NATIVE_WIRE_VERSION;
		info->seq = tbv_wire_get_le32(p + 12);
	}
	p += TBV_NATIVE_WIRE_HDR_SIZE;
	memset(hi, 0, sizeof(*hi));
	memcpy(hi->src_domain, p, TBV_NATIVE_WIRE_ID_SIZE);
	memcpy(hi->host_id, p + TBV_NATIVE_WIRE_ID_SIZE,
	       TBV_NATIVE_WIRE_ID_SIZE);
	hi->gid_count = count;
	hi->flags = flags & TBV_NATIVE_WIRE_HOST_INFO_F_TRUNCATED;
	memcpy(hi->gids, p + TBV_NATIVE_WIRE_HOST_INFO_FIXED,
	       count * TBV_NATIVE_WIRE_GID_SIZE);
	return 0;
}

#endif
