#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Verify non-sleeping GSI MAD posting (tbv_post_gsi_send / tbv_gsi_send_work)."""
from smoke_support import ROOT, functions, run_c

ibdev_c = (ROOT / 'kernel/ibdev.c').read_text()

post_gsi = functions(ibdev_c, ('tbv_post_gsi_send',))
assert 'mutex_lock' not in post_gsi and 'GFP_KERNEL' not in post_gsi and \
    'GFP_ATOMIC' in post_gsi and 'queue_work(tqp->owner->workqueue, &ctx->work)' in post_gsi, \
    'ibdev.c: tbv_post_gsi_send() must never sleep (no mutex_lock / GFP_KERNEL)'

gsi_funcs = functions(ibdev_c, ('tbv_gsi_send_work',))

shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef uint8_t u8;
typedef uint32_t u32;

#define READ_ONCE(x) (x)
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))
#define kfree(p) free(p)

struct mutex { int held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }

struct work_struct { int unused; };
struct tbv_state { struct mutex lock; };
struct ib_device { int unused; };
struct tbv_ibdev { struct ib_device base; };
struct ib_qp { struct ib_device *device; };
struct ib_cqe { int unused; };
union ib_gid { u8 raw[16]; };
struct tbv_path { int unused; };
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	bool closing;
};
struct tbv_gsi_send_ctx {
	struct work_struct work;
	struct tbv_qp *tqp;
	struct ib_cqe *wr_cqe;
	u8 *frame;
	u32 packet_len;
	union ib_gid dgid;
};

static struct tbv_path *g_gsi_selected_path;
static int g_gsi_send_owned_ret;
static int g_gsi_done_called;
static int g_gsi_done_status;
static int g_gsi_path_refs_released;
static int g_gsi_path_send_called;

static bool tbv_dgid_is_local(struct tbv_ibdev *dev, const union ib_gid *dgid)
{
	(void)dev;
	(void)dgid;
	return false;
}

static struct tbv_path *tbv_select_gsi_path_locked(struct tbv_qp *tqp,
						   const union ib_gid *dgid,
						   bool local)
{
	(void)dgid;
	(void)local;
	assert(tqp->owner->lock.held);
	return g_gsi_selected_path;
}

static void tbv_gsi_send_done(void *ctx, int status)
{
	struct tbv_gsi_send_ctx *send = ctx;

	g_gsi_done_called++;
	g_gsi_done_status = status;
	free(send);
}

static int tbv_path_send_owned(struct tbv_path *path, void *data, u32 len,
			       unsigned int flags,
			       void (*done)(void *, int), void *done_ctx)
{
	(void)path;
	(void)len;
	(void)flags;
	g_gsi_path_send_called++;
	/* Matches production tbv_path_send_owned(): always owns/frees data. */
	free(data);
	if (g_gsi_send_owned_ret)
		return g_gsi_send_owned_ret;
	done(done_ctx, 0);
	return 0;
}

static void tbv_release_path_refs(struct tbv_path **paths, int count)
{
	(void)paths;
	g_gsi_path_refs_released += count;
}
'''

tests = r'''
int main(void)
{
	struct tbv_state state = { 0 };
	struct tbv_ibdev dev = { 0 };
	struct tbv_qp tqp = { .base = { .device = &dev.base }, .owner = &state };
	struct tbv_path fake_path = { 0 };
	struct tbv_gsi_send_ctx *ctx;

	/* (a) Happy path: selects path under state->lock, sends, releases ref. */
	g_gsi_selected_path = &fake_path;
	g_gsi_send_owned_ret = 0;
	g_gsi_done_called = 0;
	g_gsi_path_refs_released = 0;
	g_gsi_path_send_called = 0;
	ctx = calloc(1, sizeof(*ctx));
	ctx->tqp = &tqp;
	ctx->frame = malloc(64);
	ctx->packet_len = 64;
	tbv_gsi_send_work(&ctx->work);
	assert(g_gsi_path_send_called == 1 && g_gsi_path_refs_released == 1);
	assert(g_gsi_done_called == 1 && g_gsi_done_status == 0);
	assert(!state.lock.held);

	/* (b) No path: frees frame and completes with -ENOTCONN. */
	g_gsi_selected_path = NULL;
	g_gsi_done_called = 0;
	ctx = calloc(1, sizeof(*ctx));
	ctx->tqp = &tqp;
	ctx->frame = malloc(64);
	ctx->packet_len = 64;
	tbv_gsi_send_work(&ctx->work);
	assert(g_gsi_done_called == 1 && g_gsi_done_status == -ENOTCONN);

	/* (c) tbv_path_send_owned failure: no double-free, completes with error. */
	g_gsi_selected_path = &fake_path;
	g_gsi_send_owned_ret = -EAGAIN;
	g_gsi_done_called = 0;
	g_gsi_path_refs_released = 0;
	ctx = calloc(1, sizeof(*ctx));
	ctx->tqp = &tqp;
	ctx->frame = malloc(64);
	ctx->packet_len = 64;
	tbv_gsi_send_work(&ctx->work);
	assert(g_gsi_path_refs_released == 1);
	assert(g_gsi_done_called == 1 && g_gsi_done_status == -EAGAIN);

	/* (d) Closing QP: frees frame and completes with -ECANCELED without sending. */
	tqp.closing = true;
	g_gsi_done_called = 0;
	g_gsi_path_send_called = 0;
	ctx = calloc(1, sizeof(*ctx));
	ctx->tqp = &tqp;
	ctx->frame = malloc(64);
	ctx->packet_len = 64;
	tbv_gsi_send_work(&ctx->work);
	assert(g_gsi_path_send_called == 0);
	assert(g_gsi_done_called == 1 && g_gsi_done_status == -ECANCELED);

	puts("gsi atomic send: PASS (non-sleeping post_gsi_send invariants, workqueue path lookup, no-path/error/closing ownership)");
	return 0;
}
'''

run_c('gsi-atomic-send', '\n'.join((shim, gsi_funcs, tests)))
