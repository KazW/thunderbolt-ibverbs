#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Exercise production per-link Intel<->Intel auto-E2E negotiation and ring reconfiguration."""
import re
from smoke_support import ROOT, functions, run_c

peer_c = (ROOT / 'kernel/peer.c').read_text()
path_c = (ROOT / 'kernel/path.c').read_text()
native_control_c = (ROOT / 'kernel/native_control.c').read_text()

# Source-level ordering checks.
native_work = functions(native_control_c, ('tbv_native_control_work',))
assert native_work.index('tbv_native_control_apply_auto_e2e(peer, rail)') < \
    native_work.index('tbv_native_control_enable_tunnel_once(peer, rail)'), \
    'native_control.c: auto-E2E must reconfigure rings before enabling tunnel'
caps_fn = functions(native_control_c, ('tbv_native_control_caps',))
assert 'TBV_NATIVE_WIRE_CAP_E2E_AUTO' in caps_fn and \
    'tbv_rail_native_e2e_advertise(rail)' in caps_fn, \
    'native_control.c: HELLO caps must advertise TBV_NATIVE_WIRE_CAP_E2E_AUTO via tbv_rail_native_e2e_advertise()'
fill_hello = functions(native_control_c, ('tbv_native_control_fill_hello',))
assert 'rail->path.local_tx_hop' in fill_hello and \
    'rail->path.local_rx_hop' in fill_hello, \
    'native_control.c: fill_hello must read local_tx_hop/local_rx_hop without dereferencing rings'

peer_funcs = functions(peer_c, (
    'tbv_rail_nhi_is_intel',
    'tbv_rail_native_e2e_advertise',
    'tbv_rail_native_e2e_target',
    'tbv_rail_native_e2e_remote_target',
))
path_funcs = functions(path_c, (
    'tbv_path_reconfigure_e2e',
))
ctrl_funcs = functions(native_control_c, (
    'tbv_native_control_tunnel_check_locked',
    'tbv_native_control_apply_auto_e2e',
))

shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "proto/native_wire.h"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define PCI_VENDOR_ID_INTEL	0x8086u
#define PCI_VENDOR_ID_AMD	0x1022u

#define RING_FLAG_FRAME		(1u << 0)
#define RING_FLAG_E2E		(1u << 1)
#define TBV_RX_WATCH_MS		1000u

#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define pr_info(...) do {} while (0)
#define pr_warn_ratelimited(...) do {} while (0)
#define msecs_to_jiffies(ms) (ms)

struct mutex { int held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
static void lockdep_assert_held(struct mutex *m) { assert(m->held); }

struct device { bool is_pci; };
struct pci_dev { struct device dev; u16 vendor; };
static bool dev_is_pci(const struct device *dev) { return dev && dev->is_pci; }
static struct pci_dev *to_pci_dev(struct device *dev)
{
	return (struct pci_dev *)((char *)dev - offsetof(struct pci_dev, dev));
}

struct tb_nhi { struct device *dev; };
struct tb { struct tb_nhi *nhi; };
struct tb_xdomain {
	struct tb *tb;
	bool is_unplugged;
	bool removing;
};

struct delayed_work { int armed; };
struct tb_ring {
	int hop;
	int vector;
	int irq;
	unsigned int flags;
	int e2e_tx_hop;
	bool is_tx;
	bool running;
	bool freed;
	void (*start_poll)(void *);
	void *poll_data;
};
struct tbv_data_frame { int posted; };

struct tbv_ring_ops {
	struct tb_ring *(*alloc_tx)(struct tb_nhi *nhi, int hop, int size,
				    unsigned int flags);
	struct tb_ring *(*alloc_rx)(struct tb_nhi *nhi, int hop, int size,
				    unsigned int flags, int e2e_tx_hop,
				    u16 sof_mask, u16 eof_mask,
				    void (*start_poll)(void *),
				    void *poll_data);
	void (*free)(struct tb_ring *ring);
	void (*start)(struct tb_ring *ring);
	void (*stop)(struct tb_ring *ring);
	struct device *(*dma_device)(struct tb_ring *ring);
};

enum tbv_path_state {
	TBV_PATH_NEW = 0,
	TBV_PATH_RING_ALLOCATED,
	TBV_PATH_RING_STARTED,
	TBV_PATH_TUNNEL_ENABLED,
	TBV_PATH_STOPPED,
};

struct tbv_path_config {
	u32 tx_ring_size;
	u32 rx_ring_size;
	unsigned int tx_flags;
	unsigned int rx_flags;
	u16 sof_mask;
	u16 eof_mask;
	bool e2e;
};

struct tbv_rail;
struct tbv_peer;
struct tbv_state { struct mutex lock; };

struct tbv_path {
	struct tbv_rail *rail;
	const struct tbv_ring_ops *ring_ops;
	struct tbv_path_config cfg;
	enum tbv_path_state state;
	struct tb_ring *tx_ring;
	struct tb_ring *rx_ring;
	int local_tx_hop;
	int local_rx_hop;
	int local_transmit_path;
	int remote_transmit_path;
	int tx_ring_vector;
	int tx_ring_irq;
	int rx_ring_vector;
	int rx_ring_irq;
	bool tunnel_kept;
	bool tunnel_pinned;
	bool rx_progress_use;
	bool rx_progress_enabled;
	bool rx_watch_seen;
	bool rx_reset_drop;
	struct delayed_work tx_poll_work;
	struct delayed_work rx_supp_poll_work;
	struct delayed_work rx_watch_work;
	struct delayed_work credit_probe_work;
	struct tbv_data_frame *tx_frames;
	struct tbv_data_frame *rx_frames;
	u32 tx_frame_count;
	u32 rx_frame_count;
};

struct tbv_rail {
	struct tbv_peer *peer;
	struct device *nhi;
	struct tbv_path path;
	u32 rail_id;
	u32 remote_caps;
	bool removing;
	bool resetting;
	bool rings_stopped;
	bool native_negotiated;
	bool native_work_stop;
};

struct tbv_peer {
	struct tbv_state *state;
	struct tb_xdomain *xd;
	struct mutex control_lock;
	u32 peer_id;
};

static int native_e2e = TBV_NATIVE_E2E_AUTO;
static u32 native_rx_recheck_ms = 50;

/* Instrumentation counters for fake NHI / ring ops. */
static int g_stop_count;
static int g_free_count;
static int g_alloc_tx_count;
static int g_alloc_rx_count;
static int g_start_count;
static int g_throttle_count;
static int g_disable_tunnel_count;
static int g_clear_int_count;
static int g_rx_progress_disable_count;
static int g_rx_progress_queue_count;
static int g_rx_watch_queue_count;
static int g_post_rx_count;
static int g_free_frames_dev_count;
static int g_reject_exact_tx_hop = -1;
static int g_reject_exact_rx_hop = -1;
static bool g_fail_next_alloc_tx;
static bool g_fail_next_alloc_rx;
static int g_next_fallback_hop = 9;
static struct tbv_state *g_state_for_lock_check;

static void reset_counters(void)
{
	g_stop_count = 0;
	g_free_count = 0;
	g_alloc_tx_count = 0;
	g_alloc_rx_count = 0;
	g_start_count = 0;
	g_throttle_count = 0;
	g_disable_tunnel_count = 0;
	g_clear_int_count = 0;
	g_rx_progress_disable_count = 0;
	g_rx_progress_queue_count = 0;
	g_rx_watch_queue_count = 0;
	g_post_rx_count = 0;
	g_free_frames_dev_count = 0;
	g_reject_exact_tx_hop = -1;
	g_reject_exact_rx_hop = -1;
	g_fail_next_alloc_tx = false;
	g_fail_next_alloc_rx = false;
	g_next_fallback_hop = 9;
}

static struct tbv_state *tbv_path_state(const struct tbv_path *path)
{
	return path && path->rail && path->rail->peer ?
	       path->rail->peer->state : NULL;
}

static void tbv_path_set_state(struct tbv_path *path, enum tbv_path_state st)
{
	path->state = st;
}

static int tbv_path_disable_tunnel(struct tbv_path *path, struct tb_xdomain *xd)
{
	(void)xd;
	g_disable_tunnel_count++;
	path->tunnel_kept = false;
	path->remote_transmit_path = -1;
	return 0;
}

static void cancel_delayed_work_sync(struct delayed_work *w)
{
	w->armed = 0;
}

static void tbv_path_rx_progress_disable(struct tbv_path *path)
{
	g_rx_progress_disable_count++;
	path->rx_progress_enabled = false;
}

static void tbv_path_rx_start_poll(void *data) { (void)data; }

static int tbv_path_configure_rings_throttling(struct tb_ring *tx,
					       struct tb_ring *rx)
{
	assert(tx && rx);
	assert(!g_state_for_lock_check || !g_state_for_lock_check->lock.held);
	g_throttle_count++;
	return 0;
}

static int tbv_path_post_rx_frame(struct tbv_data_frame *f)
{
	f->posted++;
	g_post_rx_count++;
	return 0;
}

static void tbv_ring_clear_int(struct tb_ring *r)
{
	assert(r && r->running);
	g_clear_int_count++;
}

static void tbv_path_queue_delayed_work(struct tbv_path *path,
					struct delayed_work *w, unsigned long d)
{
	(void)path;
	(void)d;
	w->armed = 1;
	if (w == &path->rx_watch_work)
		g_rx_watch_queue_count++;
}

static void tbv_path_rx_progress_queue(struct tbv_path *path, unsigned long d,
				       bool force)
{
	(void)path;
	(void)d;
	(void)force;
	g_rx_progress_queue_count++;
}

static void tbv_path_free_frames_dev(struct tbv_path *path, bool tx,
				     struct device *dma_dev)
{
	assert(dma_dev != NULL);
	g_free_frames_dev_count++;
	if (tx) {
		free(path->tx_frames);
		path->tx_frames = NULL;
		path->tx_frame_count = 0;
	} else {
		free(path->rx_frames);
		path->rx_frames = NULL;
		path->rx_frame_count = 0;
	}
}

static struct device g_fake_dma_dev = { .is_pci = true };

static struct tb_ring *fake_alloc_tx(struct tb_nhi *nhi, int hop, int size,
				     unsigned int flags)
{
	struct tb_ring *r;

	(void)nhi;
	(void)size;
	assert(!g_state_for_lock_check || !g_state_for_lock_check->lock.held);
	g_alloc_tx_count++;
	if (g_fail_next_alloc_tx)
		return NULL;
	if (hop >= 0 && hop == g_reject_exact_tx_hop)
		return NULL;
	r = calloc(1, sizeof(*r));
	assert(r);
	r->hop = hop >= 0 ? hop : g_next_fallback_hop++;
	r->vector = r->hop;
	r->irq = 100 + r->hop;
	r->flags = flags;
	r->is_tx = true;
	return r;
}

static struct tb_ring *fake_alloc_rx(struct tb_nhi *nhi, int hop, int size,
				     unsigned int flags, int e2e_tx_hop,
				     u16 sof_mask, u16 eof_mask,
				     void (*start_poll)(void *),
				     void *poll_data)
{
	struct tb_ring *r;

	(void)nhi;
	(void)size;
	(void)sof_mask;
	(void)eof_mask;
	assert(!g_state_for_lock_check || !g_state_for_lock_check->lock.held);
	g_alloc_rx_count++;
	if (g_fail_next_alloc_rx)
		return NULL;
	if (hop >= 0 && hop == g_reject_exact_rx_hop)
		return NULL;
	r = calloc(1, sizeof(*r));
	assert(r);
	r->hop = hop >= 0 ? hop : g_next_fallback_hop++;
	r->vector = r->hop;
	r->irq = 200 + r->hop;
	r->flags = flags;
	r->e2e_tx_hop = e2e_tx_hop;
	r->is_tx = false;
	r->start_poll = start_poll;
	r->poll_data = poll_data;
	return r;
}

static void fake_free(struct tb_ring *r)
{
	assert(r && !r->running && !r->freed);
	assert(!g_state_for_lock_check || !g_state_for_lock_check->lock.held);
	r->freed = true;
	free(r);
	g_free_count++;
}

static void fake_start(struct tb_ring *r)
{
	assert(r && !r->running);
	r->running = true;
	g_start_count++;
}

static void fake_stop(struct tb_ring *r)
{
	assert(r && r->running);
	r->running = false;
	g_stop_count++;
}

static struct device *fake_dma_device(struct tb_ring *r)
{
	assert(r);
	return &g_fake_dma_dev;
}

static const struct tbv_ring_ops tbv_hw_ring_ops = {
	.alloc_tx = fake_alloc_tx,
	.alloc_rx = fake_alloc_rx,
	.free = fake_free,
	.start = fake_start,
	.stop = fake_stop,
	.dma_device = fake_dma_device,
};
'''

tests = r'''
static void setup_rail(struct tbv_state *state, struct tbv_peer *peer,
		       struct tbv_rail *rail, struct tb_xdomain *xd,
		       struct tb *tb, struct tb_nhi *nhi,
		       struct pci_dev *pdev, bool initial_e2e)
{
	memset(state, 0, sizeof(*state));
	memset(peer, 0, sizeof(*peer));
	memset(rail, 0, sizeof(*rail));
	memset(xd, 0, sizeof(*xd));
	memset(tb, 0, sizeof(*tb));
	memset(nhi, 0, sizeof(*nhi));
	reset_counters();
	g_state_for_lock_check = state;

	nhi->dev = pdev ? &pdev->dev : NULL;
	tb->nhi = nhi;
	xd->tb = tb;

	peer->state = state;
	peer->xd = xd;
	peer->peer_id = 1;

	rail->peer = peer;
	rail->nhi = nhi->dev;
	rail->rail_id = 0;
	rail->native_negotiated = true;

	rail->path.rail = rail;
	rail->path.ring_ops = &tbv_hw_ring_ops;
	rail->path.state = TBV_PATH_RING_STARTED;
	rail->path.cfg.tx_ring_size = 256;
	rail->path.cfg.rx_ring_size = 256;
	rail->path.cfg.tx_flags = RING_FLAG_FRAME | (initial_e2e ? RING_FLAG_E2E : 0);
	rail->path.cfg.rx_flags = RING_FLAG_FRAME | (initial_e2e ? RING_FLAG_E2E : 0);
	rail->path.cfg.e2e = initial_e2e;
	rail->path.local_transmit_path = 11;
	rail->path.remote_transmit_path = 12;
	rail->path.rx_progress_use = true;
	rail->path.rx_progress_enabled = true;

	rail->path.tx_ring = fake_alloc_tx(nhi, 1, 256, rail->path.cfg.tx_flags);
	rail->path.rx_ring = fake_alloc_rx(nhi, 2, 256, rail->path.cfg.rx_flags,
					   initial_e2e ? 1 : 0, 0, 0,
					   tbv_path_rx_start_poll, &rail->path);
	rail->path.tx_ring->running = true;
	rail->path.rx_ring->running = true;
	rail->path.local_tx_hop = 1;
	rail->path.local_rx_hop = 2;

	rail->path.tx_frame_count = 4;
	rail->path.rx_frame_count = 4;
	rail->path.tx_frames = calloc(4, sizeof(struct tbv_data_frame));
	rail->path.rx_frames = calloc(4, sizeof(struct tbv_data_frame));
	assert(rail->path.tx_frames && rail->path.rx_frames);
}

static void cleanup_rail(struct tbv_rail *rail)
{
	g_state_for_lock_check = NULL;
	if (rail->path.tx_ring) {
		rail->path.tx_ring->running = false;
		free(rail->path.tx_ring);
	}
	if (rail->path.rx_ring) {
		rail->path.rx_ring->running = false;
		free(rail->path.rx_ring);
	}
	free(rail->path.tx_frames);
	free(rail->path.rx_frames);
}

static void test_wire_roundtrip_and_truth_table(void)
{
	struct tbv_native_wire_hello in, out;
	struct tbv_native_wire_info info;
	u8 msg[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	int modes[3] = { TBV_NATIVE_E2E_AUTO, 0, 1 };

	memset(&in, 0, sizeof(in));
	in.capabilities = TBV_NATIVE_WIRE_CAP_UC | TBV_NATIVE_WIRE_CAP_RC |
			  TBV_NATIVE_WIRE_CAP_E2E_AUTO;
	in.rail_id = 0;
	in.route = 0x1;
	in.tx_hop = 1;
	in.rx_hop = 2;
	in.transmit_path = 11;
	in.tx_ring_size = 256;
	in.rx_ring_size = 256;
	in.path_flags = TBV_NATIVE_WIRE_PATH_FRAME;
	assert(tbv_native_wire_build_hello(msg, sizeof(msg), &in,
					   TBV_NATIVE_WIRE_OP_HELLO, 1, 0, 0x1,
					   0) == (int)sizeof(msg));
	assert(tbv_native_wire_parse_hello(msg, sizeof(msg), &out, &info) == 0);
	assert((out.capabilities & TBV_NATIVE_WIRE_CAP_E2E_AUTO) != 0);

	/* Intel<->Intel AUTO: both enable E2E, no mismatch warning. */
	assert(tbv_native_e2e_advertise_auto(TBV_NATIVE_E2E_AUTO, true));
	assert(tbv_native_e2e_target(TBV_NATIVE_E2E_AUTO, true,
				     TBV_NATIVE_WIRE_CAP_E2E_AUTO));
	assert(tbv_native_e2e_remote_target(TBV_NATIVE_E2E_AUTO, true,
					    TBV_NATIVE_WIRE_CAP_E2E_AUTO, 0));

	/* AMD<->AMD AUTO: both keep e2e=0, no mismatch warning. */
	assert(!tbv_native_e2e_advertise_auto(TBV_NATIVE_E2E_AUTO, false));
	assert(!tbv_native_e2e_target(TBV_NATIVE_E2E_AUTO, false, 0));
	assert(!tbv_native_e2e_remote_target(TBV_NATIVE_E2E_AUTO, false, 0, 0));

	/* Intel<->AMD AUTO (both directions): both keep e2e=0, no mismatch. */
	assert(!tbv_native_e2e_target(TBV_NATIVE_E2E_AUTO, true, 0));
	assert(!tbv_native_e2e_remote_target(TBV_NATIVE_E2E_AUTO, true, 0, 0));
	assert(!tbv_native_e2e_target(TBV_NATIVE_E2E_AUTO, false,
				      TBV_NATIVE_WIRE_CAP_E2E_AUTO));
	assert(!tbv_native_e2e_remote_target(TBV_NATIVE_E2E_AUTO, false,
					     TBV_NATIVE_WIRE_CAP_E2E_AUTO, 0));

	/* Intel AUTO vs old build (no CAP_E2E_AUTO, PATH_E2E=0): e2e=0. */
	assert(!tbv_native_e2e_target(TBV_NATIVE_E2E_AUTO, true, 0));
	assert(!tbv_native_e2e_remote_target(TBV_NATIVE_E2E_AUTO, true, 0, 0));

	/* Intel AUTO vs old build with forced PATH_E2E=1: mismatch detected. */
	assert(!tbv_native_e2e_target(TBV_NATIVE_E2E_AUTO, true, 0));
	assert(tbv_native_e2e_remote_target(TBV_NATIVE_E2E_AUTO, true, 0,
					    TBV_NATIVE_WIRE_PATH_E2E));

	/* Symmetry check across all new-build pairs. */
	for (int li = 0; li < 3; li++) {
		for (int l_intel = 0; l_intel <= 1; l_intel++) {
			for (int ri = 0; ri < 3; ri++) {
				for (int r_intel = 0; r_intel <= 1; r_intel++) {
					int lm = modes[li], rm = modes[ri];
					u32 lcaps = tbv_native_e2e_advertise_auto(lm, l_intel) ?
						    TBV_NATIVE_WIRE_CAP_E2E_AUTO : 0;
					u32 rcaps = tbv_native_e2e_advertise_auto(rm, r_intel) ?
						    TBV_NATIVE_WIRE_CAP_E2E_AUTO : 0;
					u32 rpf = rm > 0 ? TBV_NATIVE_WIRE_PATH_E2E : 0;
					bool lt = tbv_native_e2e_target(lm, l_intel, rcaps);
					bool rt = tbv_native_e2e_target(rm, r_intel, lcaps);
					bool rpred = tbv_native_e2e_remote_target(lm, l_intel, rcaps, rpf);

					/* Predicted remote target must match actual remote target. */
					assert(rpred == rt);
					/* Whenever neither forces an incompatible mode on AMD, both agree. */
					if (!(lm > 0 && rm == 0) &&
					    !(rm > 0 && lm == 0) &&
					    !(lm > 0 && rm == TBV_NATIVE_E2E_AUTO && !r_intel) &&
					    !(rm > 0 && lm == TBV_NATIVE_E2E_AUTO && !l_intel))
						assert(lt == rt);
				}
			}
		}
	}
}

static void test_vendor_detection(void)
{
	struct pci_dev intel = { .dev = { .is_pci = true }, .vendor = PCI_VENDOR_ID_INTEL };
	struct pci_dev amd = { .dev = { .is_pci = true }, .vendor = PCI_VENDOR_ID_AMD };
	struct device non_pci = { .is_pci = false };
	struct tb_nhi nhi = { .dev = &intel.dev };
	struct tb tb = { .nhi = &nhi };
	struct tb_xdomain xd = { .tb = &tb };
	struct tbv_peer peer = { .xd = &xd };
	struct tbv_rail rail = { .peer = &peer };

	rail.nhi = &intel.dev;
	assert(tbv_rail_nhi_is_intel(&rail));
	rail.nhi = &amd.dev;
	assert(!tbv_rail_nhi_is_intel(&rail));
	rail.nhi = &non_pci;
	assert(!tbv_rail_nhi_is_intel(&rail));

	/* Fallback through live xd->tb->nhi->dev before rail->nhi is set. */
	rail.nhi = NULL;
	assert(tbv_rail_nhi_is_intel(&rail));
	xd.removing = true;
	assert(!tbv_rail_nhi_is_intel(&rail));
	xd.removing = false;
	xd.is_unplugged = true;
	assert(!tbv_rail_nhi_is_intel(&rail));

	/* Software loopback (no xd, no nhi). */
	peer.xd = NULL;
	assert(!tbv_rail_nhi_is_intel(&rail));
}

static void test_intel_upgrade_and_amd_noop(void)
{
	struct pci_dev intel = { .dev = { .is_pci = true }, .vendor = PCI_VENDOR_ID_INTEL };
	struct pci_dev amd = { .dev = { .is_pci = true }, .vendor = PCI_VENDOR_ID_AMD };
	struct tbv_state state;
	struct tbv_peer peer;
	struct tbv_rail rail;
	struct tb_xdomain xd;
	struct tb tb;
	struct tb_nhi nhi;

	/* Scenario A: Intel<->Intel AUTO upgrades 0 -> 1 cleanly. */
	native_e2e = TBV_NATIVE_E2E_AUTO;
	setup_rail(&state, &peer, &rail, &xd, &tb, &nhi, &intel, false);
	rail.remote_caps = TBV_NATIVE_WIRE_CAP_E2E_AUTO;
	reset_counters();
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == 0);
	assert(rail.path.cfg.e2e == true);
	assert((rail.path.cfg.tx_flags & RING_FLAG_E2E) != 0);
	assert((rail.path.cfg.rx_flags & RING_FLAG_E2E) != 0);
	assert(rail.path.tx_ring && rail.path.rx_ring);
	assert(rail.path.tx_ring->running && rail.path.rx_ring->running);
	assert((rail.path.tx_ring->flags & RING_FLAG_E2E) != 0);
	assert((rail.path.rx_ring->flags & RING_FLAG_E2E) != 0);
	assert(rail.path.rx_ring->e2e_tx_hop == rail.path.tx_ring->hop);
	assert(rail.path.local_tx_hop == 1 && rail.path.local_rx_hop == 2);
	assert(rail.path.local_transmit_path == 11);
	assert(rail.path.rx_reset_drop == false);
	assert(g_stop_count == 2 && g_free_count == 2);
	assert(g_alloc_tx_count == 1 && g_alloc_rx_count == 1);
	assert(g_start_count == 2 && g_throttle_count == 1);
	assert(g_post_rx_count == 4 && g_clear_int_count == 1);
	assert(g_rx_progress_disable_count == 1 && g_rx_progress_queue_count == 1);
	assert(g_rx_watch_queue_count == 1);

	/* Second call is an idempotent no-op. */
	reset_counters();
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == 0);
	assert(g_stop_count == 0 && g_alloc_tx_count == 0);
	cleanup_rail(&rail);

	/* Scenario B1: Intel<->AMD AUTO stays e2e=0 with zero ring churn. */
	setup_rail(&state, &peer, &rail, &xd, &tb, &nhi, &intel, false);
	rail.remote_caps = 0;
	reset_counters();
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == 0);
	assert(rail.path.cfg.e2e == false);
	assert(g_stop_count == 0 && g_free_count == 0 && g_alloc_tx_count == 0);
	cleanup_rail(&rail);

	/* Scenario B2: AMD<->Intel AUTO stays e2e=0 with zero ring churn. */
	setup_rail(&state, &peer, &rail, &xd, &tb, &nhi, &amd, false);
	rail.remote_caps = TBV_NATIVE_WIRE_CAP_E2E_AUTO;
	reset_counters();
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == 0);
	assert(rail.path.cfg.e2e == false);
	assert(g_stop_count == 0 && g_free_count == 0 && g_alloc_tx_count == 0);
	cleanup_rail(&rail);
}

static void test_downgrade_fallback_oom_and_shutdown(void)
{
	struct pci_dev intel = { .dev = { .is_pci = true }, .vendor = PCI_VENDOR_ID_INTEL };
	struct tbv_state state;
	struct tbv_peer peer;
	struct tbv_rail rail;
	struct tb_xdomain xd;
	struct tb tb;
	struct tb_nhi nhi;

	/* Scenario C: Downgrade 1 -> 0 with tunnel_kept disables tunnel first. */
	setup_rail(&state, &peer, &rail, &xd, &tb, &nhi, &intel, true);
	rail.path.tunnel_kept = true;
	rail.path.tunnel_pinned = true;
	rail.remote_caps = 0;
	reset_counters();
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == -EBUSY);
	assert(rail.path.cfg.e2e == true);
	assert(g_disable_tunnel_count == 0);

	rail.path.tunnel_pinned = false;
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == 0);
	assert(g_disable_tunnel_count == 1);
	assert(rail.path.cfg.e2e == false);
	assert((rail.path.cfg.tx_flags & RING_FLAG_E2E) == 0);
	assert((rail.path.cfg.rx_flags & RING_FLAG_E2E) == 0);
	assert(rail.path.rx_ring->e2e_tx_hop == 0);
	cleanup_rail(&rail);

	/* Scenario D: Fallback to hop -1 when old hops are taken. */
	setup_rail(&state, &peer, &rail, &xd, &tb, &nhi, &intel, false);
	rail.remote_caps = TBV_NATIVE_WIRE_CAP_E2E_AUTO;
	reset_counters();
	g_reject_exact_tx_hop = 1;
	g_reject_exact_rx_hop = 2;
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == 0);
	assert(g_alloc_tx_count == 2 && g_alloc_rx_count == 2);
	assert(rail.path.local_tx_hop == 9 && rail.path.local_rx_hop == 10);
	assert(rail.path.rx_ring->e2e_tx_hop == 9);
	assert(rail.path.local_transmit_path == 11);
	cleanup_rail(&rail);

	/* Scenario E: Allocation failure cleans up frames and stops path with zero leaks. */
	setup_rail(&state, &peer, &rail, &xd, &tb, &nhi, &intel, false);
	rail.remote_caps = TBV_NATIVE_WIRE_CAP_E2E_AUTO;
	reset_counters();
	g_fail_next_alloc_rx = true;
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == -ENOMEM);
	assert(rail.path.state == TBV_PATH_STOPPED);
	assert(rail.path.tx_ring == NULL && rail.path.rx_ring == NULL);
	assert(rail.path.tx_frames == NULL && rail.path.rx_frames == NULL);
	assert(g_free_frames_dev_count == 2);
	cleanup_rail(&rail);

	/* Scenario F: Stopping/removing rail refuses before touching rings. */
	setup_rail(&state, &peer, &rail, &xd, &tb, &nhi, &intel, false);
	rail.remote_caps = TBV_NATIVE_WIRE_CAP_E2E_AUTO;
	rail.native_work_stop = true;
	reset_counters();
	assert(tbv_native_control_apply_auto_e2e(&peer, &rail) == -ESHUTDOWN);
	assert(g_stop_count == 0 && g_alloc_tx_count == 0);
	cleanup_rail(&rail);
}

int main(void)
{
	test_wire_roundtrip_and_truth_table();
	test_vendor_detection();
	test_intel_upgrade_and_amd_noop();
	test_downgrade_fallback_oom_and_shutdown();
	puts("intel auto-e2e: PASS (wire cap, full mode/vendor truth table, Intel<->Intel ring upgrade, AMD/mixed no-op, tunnel_kept downgrade, hop fallback, OOM cleanup, shutdown guard)");
	return 0;
}
'''

run_c('intel-auto-e2e', '\n'.join((shim, peer_funcs, path_funcs, ctrl_funcs, tests)))
