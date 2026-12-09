#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production multi-rail relay egress path picker."""
import re
from smoke_support import ROOT, functions, run_c

relay = (ROOT / 'kernel/relay.c').read_text()
queue_max = re.search(r'^#define\s+TBV_RELAY_QUEUE_MAX\s+\S+', relay, re.M)
assert queue_max, 'Missing TBV_RELAY_QUEUE_MAX in kernel/relay.c'
body = functions(relay, ('tbv_relay_path_usable', 'tbv_relay_pick'))

shim = rf'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "proto/native_data.h"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define U32_MAX 0xffffffffu
#define READ_ONCE(x) (x)
#define max(a, b) ((a) > (b) ? (a) : (b))
{queue_max.group(0)}

typedef struct {{ int counter; }} atomic_t;
static int atomic_read(const atomic_t *v) {{ return v->counter; }}

struct tbv_peer {{
	u32 peer_id;
}};

struct tbv_rail {{
	struct tbv_peer *peer;
	u32 rail_id;
	bool ready;
	bool removing;
}};

struct tbv_path {{
	struct tbv_rail *rail;
	bool multihop;
	atomic_t relay_queued;
	u32 tx_data_queued;
	u32 tx_control_queued;
}};

struct tbv_fib_entry {{
	u32 npaths;
	struct tbv_path *paths[16];
}};

static bool tbv_rail_data_ready(const struct tbv_rail *rail)
{{
	return rail && rail->ready;
}}

/* Exclusive links: route-exclusive-smoke.py. */
static bool tbv_route_path_exclusive(const struct tbv_path *path)
{{
	return false;
}}
'''

test = r'''
static void reset_path(struct tbv_path *p, struct tbv_rail *r,
		       struct tbv_peer *peer, u32 peer_id, u32 rail_id)
{
	peer->peer_id = peer_id;
	r->peer = peer;
	r->rail_id = rail_id;
	r->ready = true;
	r->removing = false;
	p->rail = r;
	p->multihop = true;
	p->relay_queued.counter = 0;
	p->tx_data_queued = 0;
	p->tx_control_queued = 0;
}

int main(void)
{
	struct tbv_peer peers[2];
	struct tbv_rail rails[2];
	struct tbv_path paths[2];
	struct tbv_fib_entry fe = {
		.npaths = 2,
		.paths = { &paths[0], &paths[1] },
	};
	struct tbv_native_data_header hdr = { 0 };
	int seen0 = 0;
	int seen1 = 0;
	u32 psn;

	reset_path(&paths[0], &rails[0], &peers[0], 0, 0);
	reset_path(&paths[1], &rails[1], &peers[1], 2, 0);

	/* Empty FIB entry yields NULL. */
	fe.npaths = 0;
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == NULL);
	fe.npaths = 2;

	/*
	 * Same-parity peer IDs (peer 0 and peer 2, both rail 0): flow hash
	 * spreads across both egress paths based on (dest_qp, src_qp, psn).
	 */
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_RESP;
	hdr.dest_qp = 0x100;
	hdr.src_qp = 0x100;
	for (psn = 0; psn < 8; psn++) {
		struct tbv_path *picked;

		hdr.psn = psn;
		picked = tbv_relay_pick(&fe, &hdr, true, true);
		if (psn % 2 == 0) {
			assert(picked == &paths[0]);
			seen0++;
		} else {
			assert(picked == &paths[1]);
			seen1++;
		}
	}
	assert(seen0 == 4 && seen1 == 4);

	/* Changing dest_qp / src_qp shifts flow pinning too. */
	hdr.psn = 0;
	hdr.dest_qp = 0x101;
	hdr.src_qp = 0x100;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[1]);
	hdr.src_qp = 0x101;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[0]);

	/*
	 * Reorder-tolerant data (F_BLOCK and striped SEND/SEND_IMM) spills to
	 * the less-loaded egress path even when start == 0.
	 */
	hdr.dest_qp = 0x100;
	hdr.src_qp = 0x100;
	hdr.psn = 0; /* start = 0 */
	paths[0].relay_queued.counter = 5;
	paths[0].tx_data_queued = 5; /* load 10 */
	paths[1].relay_queued.counter = 8;
	paths[1].tx_data_queued = 0; /* load 8 */

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE;
	hdr.flags = TBV_NATIVE_DATA_F_BLOCK;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[1]);

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[1]);

	hdr.flags = 0;
	hdr.opcode = TBV_NATIVE_DATA_OP_SEND;
	assert(tbv_relay_pick(&fe, &hdr, true, true) == &paths[1]);

	hdr.opcode = TBV_NATIVE_DATA_OP_SEND_IMM;
	assert(tbv_relay_pick(&fe, &hdr, true, true) == &paths[1]);

	/*
	 * Paths at or above TBV_RELAY_QUEUE_MAX are avoided while another
	 * usable path is below TBV_RELAY_QUEUE_MAX, even if the free path has
	 * higher total load from local tx_data_queued.
	 */
	paths[0].relay_queued.counter = TBV_RELAY_QUEUE_MAX;
	paths[0].tx_data_queued = 0; /* load 512, full for relay */
	paths[1].relay_queued.counter = TBV_RELAY_QUEUE_MAX - 1;
	paths[1].tx_data_queued = 100; /* load 611, still has relay room */
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE;
	hdr.flags = TBV_NATIVE_DATA_F_BLOCK;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[1]);

	/*
	 * When every usable path is >= TBV_RELAY_QUEUE_MAX, fall back to the
	 * least-queued usable path so tbv_relay_forward() counts relay_drop_full.
	 */
	paths[1].relay_queued.counter = TBV_RELAY_QUEUE_MAX;
	paths[1].tx_data_queued = 10; /* load 522 > 512 */
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[0]);

	/*
	 * Order-sensitive data stays pinned to its flow-hashed path even when
	 * that path is heavily loaded and another path is idle.
	 */
	paths[0].relay_queued.counter = 200;
	paths[0].tx_data_queued = 200;
	paths[1].relay_queued.counter = 0;
	paths[1].tx_data_queued = 0;
	hdr.dest_qp = 0x100;
	hdr.src_qp = 0x100;
	hdr.psn = 0; /* start = 0 */

	hdr.flags = 0;
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_RESP;
	assert(tbv_relay_pick(&fe, &hdr, true, true) == &paths[0]);

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_REQ;
	assert(tbv_relay_pick(&fe, &hdr, true, true) == &paths[0]);

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE;
	assert(tbv_relay_pick(&fe, &hdr, true, true) == &paths[0]);

	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	assert(tbv_relay_pick(&fe, &hdr, true, true) == &paths[0]);

	hdr.opcode = TBV_NATIVE_DATA_OP_SEND;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[0]);

	hdr.opcode = TBV_NATIVE_DATA_OP_SEND_IMM;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[0]);

	/* Control frames (!consumes) pick minimum tx_control_queued. */
	hdr.opcode = TBV_NATIVE_DATA_OP_SEND_ACK;
	hdr.flags = 0;
	paths[0].tx_control_queued = 4;
	paths[1].tx_control_queued = 1;
	assert(tbv_relay_pick(&fe, &hdr, false, true) == &paths[1]);

	paths[0].tx_control_queued = 0;
	paths[0].tx_data_queued = 500; /* data queue does not affect control */
	paths[1].tx_control_queued = 1;
	assert(tbv_relay_pick(&fe, &hdr, false, true) == &paths[0]);

	/* Unusable paths (not ready, removing, non-multihop) are skipped. */
	paths[0].relay_queued.counter = 0;
	paths[0].tx_data_queued = 0;
	paths[0].tx_control_queued = 0;
	paths[1].relay_queued.counter = 10;
	paths[1].tx_data_queued = 10;
	paths[1].tx_control_queued = 10;

	rails[0].ready = false;
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_RESP;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[1]);
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE;
	hdr.flags = TBV_NATIVE_DATA_F_BLOCK;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == &paths[1]);
	hdr.opcode = TBV_NATIVE_DATA_OP_SEND_ACK;
	hdr.flags = 0;
	assert(tbv_relay_pick(&fe, &hdr, false, false) == &paths[1]);

	rails[0].ready = true;
	rails[0].removing = true;
	assert(tbv_relay_pick(&fe, &hdr, false, false) == &paths[1]);

	rails[0].removing = false;
	paths[0].multihop = false;
	assert(tbv_relay_pick(&fe, &hdr, false, false) == &paths[1]);

	/* When all paths are unusable, returns NULL across all modes. */
	rails[1].ready = false;
	assert(tbv_relay_pick(&fe, &hdr, false, false) == NULL);
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_READ_RESP;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == NULL);
	hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE;
	hdr.flags = TBV_NATIVE_DATA_F_BLOCK;
	assert(tbv_relay_pick(&fe, &hdr, true, false) == NULL);

	puts("relay pick: PASS (flow-pinned order-sensitive, load-balanced reorder-tolerant, least-queued control, skips unusable)");
	return 0;
}
'''

run_c('relay-pick', shim + body + test)
