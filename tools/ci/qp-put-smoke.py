#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production QP reference put against a destroy that waits for it,
on two threads: the destroy may not return while the put still wakes it."""
import re

from smoke_support import ROOT, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = functions(ibdev, ('tbv_qp_put', 'tbv_qp_destroy_quiesce'))

# tbv_destroy_qp(): closing first, then the waits for the references,
# then the quiesce, before the QP's own reference goes.
start = ibdev.index("\nstatic int tbv_destroy_qp(struct ib_qp *qp,")
destroy = ibdev[start:ibdev.index("\n}\n", start)]
closing = destroy.index("tqp->closing = true;")
waited = [m.end() for m in re.finditer(r"refcount_read\(&tqp->refs\) == 1",
                                       destroy)]
quiesce = destroy.rfind("tbv_qp_destroy_quiesce(tqp);")
finish = destroy.rfind("tbv_qp_destroy_finish(tqp);")
assert len(waited) == 2 and closing < waited[-1] < quiesce < finish, destroy
# A destroy tbv_qp_reap() finished returns 0 at once: quiesced too.
assert re.search(r"if \(tqp->destroyed\) \{[^}]*tbv_qp_destroy_quiesce\(tqp\);"
                 r"\n\t\treturn 0;", destroy)

shim = r'''
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <unistd.h>
typedef struct { pthread_mutex_t m; } spinlock_t;
typedef struct { spinlock_t lock; } wait_queue_head_t;
#define spin_lock_irqsave(l,f) ((f) = 0, pthread_mutex_lock(&(l)->m))
#define spin_unlock_irqrestore(l,f) ((void)(f), pthread_mutex_unlock(&(l)->m))
typedef struct { atomic_int refs; } refcount_t;
static bool refcount_dec_and_test(refcount_t *r)
{
	return atomic_fetch_sub(&r->refs, 1) == 1;
}
static int refcount_read(refcount_t *r) { return atomic_load(&r->refs); }
struct completion { int done; };
struct work_struct { int flushed; };
static void flush_work(struct work_struct *w) { w->flushed++; }
struct tbv_qp {
	wait_queue_head_t refs_wait;
	refcount_t refs;
	struct completion refs_zero;
	struct work_struct recv_flush_work;
	struct work_struct error_work;
};
static void complete(struct completion *c) { c->done++; }

/* Set once the destroy returned: the RDMA core frees the QP then. */
static atomic_bool freed;
static atomic_int woken;
/*
 * A waker the scheduler stops for a while after the count dropped: what
 * it touches must still be there.
 */
static void wake(wait_queue_head_t *wq)
{
	usleep(100 * 1000);
	assert(!atomic_load(&freed));
	atomic_fetch_add(&woken, 1);
}
static inline void wake_up_all_locked(wait_queue_head_t *wq)
{
	assert(pthread_mutex_trylock(&wq->lock.m) == EBUSY);
	wake(wq);
}
static inline void wake_up_all(wait_queue_head_t *wq) { wake(wq); }
'''
test = r'''
static struct tbv_qp qp;

static void *put_thread(void *arg)
{
	tbv_qp_put(&qp);
	return NULL;
}

int main(void)
{
	pthread_t t;

	pthread_mutex_init(&qp.refs_wait.lock.m, NULL);

	/*
	 * The work (or an RX handler) drops its reference: the destroy's
	 * wait sees one left and finishes, and returns only once that put
	 * is done with the QP.
	 */
	atomic_store(&qp.refs.refs, 2);
	assert(!pthread_create(&t, NULL, put_thread, NULL));
	while (refcount_read(&qp.refs) != 1)
		usleep(1000);
	tbv_qp_destroy_quiesce(&qp);
	assert(atomic_load(&woken) == 1);
	assert(qp.recv_flush_work.flushed == 1 && qp.error_work.flushed == 1);
	atomic_store(&freed, true);
	assert(!pthread_join(t, NULL));

	/* The last put completes refs_zero and wakes no one. */
	atomic_store(&freed, false);
	atomic_store(&qp.refs.refs, 1);
	tbv_qp_put(&qp);
	assert(qp.refs_zero.done == 1 && atomic_load(&woken) == 1);
	tbv_qp_put(NULL);

	puts("qp put: PASS (a destroy returns only after the put that let its wait through is done with the QP; the works are flushed)");
	return 0;
}
'''
run_c('qp-put', shim + body + test)
