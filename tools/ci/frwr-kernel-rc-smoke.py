#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Exercise production FRWR MR lifecycle, kernel RC local_dma_lkey, and local SQ ops."""
from smoke_support import ROOT, functions, run_c

verbs_mr = (ROOT / 'kernel/verbs_mr.c').read_text()
ibdev = (ROOT / 'kernel/ibdev.c').read_text()

mr_funcs = functions(verbs_mr, (
    'tbv_mr_get', 'tbv_mr_free', 'tbv_mr_free_work', 'tbv_mr_unref',
    'tbv_mr_ref_op', 'tbv_mr_put', 'tbv_mr_page_offset', 'tbv_mr_copy_pages',
    'tbv_umem_copy_to', 'tbv_umem_copy_to_iova', 'tbv_umem_iova_to_addr',
    'tbv_umem_copy_from_iova', 'tbv_umem_page_from_addr', 'tbv_mr_publish',
    'tbv_alloc_mr', 'tbv_set_page', 'tbv_map_mr_sg', 'tbv_mr_reg_fast',
    'tbv_mr_local_inv', 'tbv_dereg_mr',
))

ibdev_funcs = functions(ibdev, (
    'tbv_qp_release_sendq_counted_locked',
    'tbv_sq_entry_put', 'tbv_sq_entry_counted',
    'tbv_qp_takes_posts_locked', 'tbv_qp_reserve_sendq',
    'tbv_qp_release_sendq_counted', 'tbv_qp_sq_release',
    'tbv_qp_send_wr_signaled', 'tbv_qp_accepts_kernel_dma_lkey',
    'tbv_wr_wc_opcode', 'tbv_post_local_op',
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

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;

#define TBV_PSN_MASK 0x00ffffffu
#define TBV_MR_INDEX_SHIFT 8
#define TBV_MR_INDEX_MAX 0x00ffffffU
#define TBV_IBDEV_MAX_FAST_REG_PAGES 512U
#define TBV_NATIVE_DATA_FRAME_SIZE 4096U
#define TBV_FRWR_ACCESS_MASK \
	(IB_ACCESS_LOCAL_WRITE | IB_ACCESS_REMOTE_WRITE | IB_ACCESS_REMOTE_READ)

#define PAGE_SIZE 4096UL
#define PAGE_SHIFT 12
#define PAGE_MASK (~(PAGE_SIZE - 1))
#define GFP_KERNEL 0
#define GFP_ZERO 1

#define ERR_PTR(e) ((void *)(intptr_t)(e))
#define PTR_ERR(p) ((long)(intptr_t)(p))
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)(-4095L))

#define min_t(type, x, y) ({ type __x = (x); type __y = (y); __x < __y ? __x : __y; })
#define check_add_overflow(a, b, p) __builtin_add_overflow((a), (b), (p))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (x)
#define WARN_ON_ONCE(c) (c)
#define lockdep_assert_held(l) ((void)(l))
#define spin_lock_init(l) ((void)(l))
#define spin_lock_irqsave(l, f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l, f) ((void)(l), (void)(f))
#define mutex_init(m) ((void)(m))
#define xa_lock_irqsave(x, f) ((f) = 0, (void)(x))
#define xa_unlock_irqrestore(x, f) ((void)(x), (void)(f))
#define xas_lock_irqsave(x, f) ((f) = 0, (void)(x))
#define xas_unlock_irqrestore(x, f) ((void)(x), (void)(f))

struct list_head { struct list_head *next, *prev; };
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
static void list_del_init(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }
#define list_first_entry_or_null(h, t, m) \
	(list_empty(h) ? NULL : container_of((h)->next, t, m))

typedef struct { int counter; } atomic_t;
typedef struct { long counter; } atomic64_t;
typedef struct { int refs; } refcount_t;
typedef struct { int woken; } wait_queue_head_t;
struct work_struct { void (*func)(struct work_struct *); };
struct workqueue_struct { int unused; };
static void atomic_set(atomic_t *v, int i) { v->counter = i; }
static int atomic_read(const atomic_t *v) { return v->counter; }
static void atomic_inc(atomic_t *v) { v->counter++; }
static void atomic_dec(atomic_t *v) { v->counter--; }
static bool atomic_dec_and_test(atomic_t *v) { return --v->counter == 0; }
static void atomic64_inc(atomic64_t *v) { v->counter++; }
static void atomic64_dec(atomic64_t *v) { v->counter--; }
static void refcount_set(refcount_t *r, int n) { r->refs = n; }
static void refcount_inc(refcount_t *r) { r->refs++; }
static bool refcount_inc_not_zero(refcount_t *r) { if (r->refs > 0) { r->refs++; return true; } return false; }
static bool refcount_dec_and_test(refcount_t *r) { return --r->refs == 0; }
static void init_waitqueue_head(wait_queue_head_t *q) { q->woken = 0; }
static void wake_up_all(wait_queue_head_t *q) { q->woken++; }
#define wait_event(wq, cond) do { assert(cond); (void)(wq); } while (0)
#define INIT_WORK(w, fn) do { (w)->func = (fn); } while (0)
static struct workqueue_struct *system_unbound_wq;
static void queue_work(struct workqueue_struct *wq, struct work_struct *w)
{ (void)wq; w->func(w); }

static void *kzalloc(size_t n, int flags) { (void)flags; return calloc(1, n); }
static void kfree(const void *p) { free((void *)p); }
static void *kvcalloc(size_t n, size_t sz, int flags) { (void)flags; return calloc(n, sz); }
static void kvfree(const void *p) { free((void *)p); }

struct page { uint8_t data[PAGE_SIZE]; };
static struct page test_pages[16];
static struct page *ib_virt_dma_to_page(u64 dma_addr)
{
	uintptr_t p = (uintptr_t)dma_addr;
	return &test_pages[(p / PAGE_SIZE) % 16];
}
static inline void *ib_virt_dma_to_ptr(u64 dma_addr) { return (void *)(uintptr_t)dma_addr; }
static u8 *kmap_local_page(struct page *p) { return p->data; }
static void kunmap_local(void *v) { (void)v; }
static void flush_dcache_page(struct page *p) { (void)p; }
static size_t offset_in_page(size_t off) { return off & ~PAGE_MASK; }

#define MAX_XA_SLOTS 128
struct xarray { void *slots[MAX_XA_SLOTS]; };
struct xa_state { struct xarray *xa; unsigned long index; };
#define XA_STATE(name, xa_ptr, idx) struct xa_state name = { (xa_ptr), (idx) }
static void *xas_load(struct xa_state *xas)
{ return xas->index < MAX_XA_SLOTS ? xas->xa->slots[xas->index] : NULL; }
static int __xa_insert(struct xarray *xa, unsigned long idx, void *entry, int gfp)
{
	(void)gfp;
	if (idx >= MAX_XA_SLOTS || xa->slots[idx])
		return -EBUSY;
	xa->slots[idx] = entry;
	return 0;
}
static void *__xa_erase(struct xarray *xa, unsigned long idx)
{
	void *old = idx < MAX_XA_SLOTS ? xa->slots[idx] : NULL;
	if (idx < MAX_XA_SLOTS)
		xa->slots[idx] = NULL;
	return old;
}

static unsigned long ida_bits;
#define DEFINE_IDA(name) static int name = 0
DEFINE_IDA(tbv_mr_ida);
static int ida_alloc_range(int *ida, unsigned int min, unsigned int max, int gfp)
{
	(void)ida; (void)gfp;
	for (unsigned int i = min; i <= max && i < 64; i++) {
		if (!(ida_bits & (1UL << i))) {
			ida_bits |= (1UL << i);
			return (int)i;
		}
	}
	return -ENOSPC;
}
static void ida_free(int *ida, unsigned int id)
{ (void)ida; if (id < 64) ida_bits &= ~(1UL << id); }

enum ib_mr_type { IB_MR_TYPE_USER, IB_MR_TYPE_DMA, IB_MR_TYPE_MEM_REG };
enum ib_access_flags {
	IB_ACCESS_LOCAL_WRITE = 1,
	IB_ACCESS_REMOTE_WRITE = 2,
	IB_ACCESS_REMOTE_READ = 4,
	IB_ACCESS_REMOTE_ATOMIC = 8,
};
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2 };
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS, IB_QPS_ERR = 6 };
enum ib_sig_type { IB_SIGNAL_ALL_WR, IB_SIGNAL_REQ_WR };
#define IB_SEND_SIGNALED 1
enum ib_wc_status { IB_WC_SUCCESS, IB_WC_WR_FLUSH_ERR = 5 };
enum ib_wc_opcode {
	IB_WC_SEND, IB_WC_RDMA_WRITE, IB_WC_RDMA_READ,
	IB_WC_REG_MR, IB_WC_LOCAL_INV,
};
enum ib_wr_opcode {
	IB_WR_RDMA_WRITE, IB_WR_RDMA_WRITE_WITH_IMM, IB_WR_SEND,
	IB_WR_SEND_WITH_IMM, IB_WR_RDMA_READ, IB_WR_SEND_WITH_INV,
	IB_WR_LOCAL_INV, IB_WR_REG_MR,
};

struct ib_device { u64 node_guid; };
struct ib_pd { struct ib_device *device; u32 local_dma_lkey; };
struct ib_mr { struct ib_device *device; struct ib_pd *pd; u32 lkey, rkey; u64 iova, length; unsigned int page_size; enum ib_mr_type type; };
struct scatterlist { u64 dma_addr; unsigned int len, length, offset; };
struct sg_table { struct scatterlist *sgl; unsigned int orig_nents; };
struct ib_umem { struct { struct sg_table sgt; } sgt_append; size_t offset; };
struct ib_udata { int unused; };
struct ib_cq { int unused; };
struct ib_qp { struct ib_device *device; struct ib_pd *pd; struct ib_cq *send_cq; void *uobject; enum ib_qp_type qp_type; };
struct ib_send_wr { u64 wr_id; enum ib_wr_opcode opcode; int send_flags; union { u32 invalidate_rkey; } ex; };
struct ib_reg_wr { struct ib_send_wr wr; struct ib_mr *mr; u32 key; int access; };
static const struct ib_reg_wr *reg_wr(const struct ib_send_wr *wr)
{ return container_of(wr, struct ib_reg_wr, wr); }
struct ib_wc { u64 wr_id; enum ib_wc_status status; enum ib_wc_opcode opcode; u32 byte_len; struct ib_qp *qp; int port_num; };

static size_t ib_umem_offset(const struct ib_umem *u) { return u ? u->offset : 0; }
static size_t ib_umem_copy_from(void *dst, struct ib_umem *u, size_t off, size_t len)
{ (void)dst; (void)u; (void)off; (void)len; return -EFAULT; }
static size_t sg_pcopy_from_buffer(void *sgl, unsigned int nents, const void *src, size_t len, size_t off)
{ (void)sgl; (void)nents; (void)src; (void)len; (void)off; return 0; }
static void ib_umem_release(struct ib_umem *u) { (void)u; }
#define for_each_sgtable_sg(sgt, sg, i) for ((i) = 0, (sg) = NULL; (i) < (sgt)->orig_nents && 0; (i)++)
static struct page *sg_page(struct scatterlist *sg) { (void)sg; return NULL; }
static u64 page_to_pfn(struct page *p) { (void)p; return 0; }
static struct page *pfn_to_page(u64 pfn) { (void)pfn; return NULL; }

static int ib_sg_to_pages(struct ib_mr *mr, struct scatterlist *sgl, int sg_nents,
			  unsigned int *sg_offset, int (*set_page)(struct ib_mr *, u64))
{
	u64 total = 0;
	int i, ret;
	(void)sg_offset;
	if (!sgl || sg_nents <= 0)
		return 0;
	mr->iova = sgl[0].dma_addr;
	for (i = 0; i < sg_nents; i++) {
		u64 addr = sgl[i].dma_addr & PAGE_MASK;
		u64 end = sgl[i].dma_addr + sgl[i].len;
		while (addr < end) {
			ret = set_page(mr, addr);
			if (ret)
				return ret;
			addr += PAGE_SIZE;
		}
		total += sgl[i].len;
	}
	mr->length = total;
	return sg_nents;
}

static bool ib_uses_virt_dma(const struct ib_device *dev) { (void)dev; return true; }

enum tbv_mr_state { TBV_MR_STATE_FREE = 0, TBV_MR_STATE_VALID };
struct tbv_mr {
	struct ib_mr base;
	struct tbv_state *owner;
	struct ib_umem *umem;
	void *dmabuf;
	struct page **pages;
	unsigned long npages;
	int host_dma_lock;
	refcount_t refs;
	atomic_t active_ops;
	wait_queue_head_t inv_wq;
	struct work_struct free_work;
	u64 start;
	u64 length;
	u64 virt_addr;
	u32 xa_index;
	u32 max_pages;
	u32 page_off;
	enum tbv_mr_state state;
	int access;
	bool closing;
	bool dma_mr;
	bool fast_reg;
};

struct tbv_state {
	struct xarray verbs_mrs_xa;
	atomic_t verbs_mrs;
	struct workqueue_struct *workqueue;
	atomic64_t data_wr_live;
};

struct tbv_cq { struct ib_cq base; struct ib_wc wc[64]; int count; };
struct tbv_sq_entry { struct list_head node; struct ib_wc wc; bool is_read, done, report, discard; };
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	enum ib_qp_type type;
	int lock;
	enum ib_qp_state state;
	struct { enum ib_sig_type sq_sig_type; struct { u32 max_send_wr; } cap; } init_attr;
	u32 sendq_count;
	u32 send_psn;
	struct list_head sq_order;
	bool sq_releasing;
	bool sq_flushing;
	bool closing;
	u32 reset_gen;
	int refs;
};
struct tbv_send_ctx {
	struct list_head node;
	struct tbv_sq_entry sqe;
	struct list_head retry_node;
	struct list_head hold_node;
	struct tbv_qp *tqp;
	refcount_t refs;
	int lock;
	u64 wr_id;
	enum ib_wc_opcode wc_opcode;
	bool signaled;
	bool completed;
	bool sq_counted;
};
struct tbv_read_ctx { struct tbv_sq_entry sqe; bool sq_counted; };

static struct tbv_state state_inst;
static bool dmabuf_enabled;
static bool tbv_dmabuf_verbs_enabled(void) { return dmabuf_enabled; }
static struct tbv_state *tbv_ibdev_state(struct ib_device *d) { (void)d; return &state_inst; }
static void tbv_host_dma_release(struct tbv_mr *m) { (void)m; }
static void tbv_dmabuf_release(void *d) { (void)d; }
static inline bool tbv_qp_is_kernel_gsi(const struct tbv_qp *tqp) { return tqp && tqp->type == IB_QPT_GSI && !tqp->base.uobject; }
static bool tbv_qp_get_live(struct tbv_qp *tqp) { if (tqp->closing || tqp->state == IB_QPS_RESET) return false; tqp->refs++; return true; }
static void tbv_qp_put(struct tbv_qp *tqp) { assert(tqp->refs > 0); tqp->refs--; }
static void tbv_send_ctx_put(struct tbv_send_ctx *send)
{
	if (refcount_dec_and_test(&send->refs)) {
		atomic64_dec(&send->tqp->owner->data_wr_live);
		tbv_qp_put(send->tqp);
		free(send);
	}
}
static void tbv_read_ctx_put(struct tbv_read_ctx *r) { (void)r; }
static void tbv_qp_queue_error_gen(struct tbv_qp *tqp, u32 gen) { (void)tqp; (void)gen; }
static int tbv_cq_push(struct tbv_cq *tcq, const struct ib_wc *wc)
{ assert(tcq->count < 64); tcq->wc[tcq->count++] = *wc; return 0; }
'''

trailer = r'''
int main(void)
{
	struct ib_device dev = { .node_guid = 0x1234 };
	struct ib_pd pd1 = { .device = &dev, .local_dma_lkey = 0xdead0001u };
	struct ib_pd pd2 = { .device = &dev, .local_dma_lkey = 0xdead0002u };
	struct tbv_cq cq = { 0 };
	struct tbv_qp krc = {
		.base = { .device = &dev, .pd = &pd1, .send_cq = &cq.base, .qp_type = IB_QPT_RC },
		.owner = &state_inst,
		.type = IB_QPT_RC,
		.state = IB_QPS_RTS,
		.init_attr = { .sq_sig_type = IB_SIGNAL_REQ_WR, .cap = { .max_send_wr = 4 } },
		.refs = 1,
	};
	struct tbv_qp urc = krc;
	struct ib_mr *ibmr;
	struct tbv_mr *mr;
	struct scatterlist sgl[2] = {
		{ .dma_addr = (0 * PAGE_SIZE) + 0x180, .len = PAGE_SIZE - 0x180 },
		{ .dma_addr = (1 * PAGE_SIZE), .len = 512 },
	};
	u32 key1, key2;
	uint8_t src[5000], dst[5000];
	struct ib_reg_wr rwr;
	struct ib_send_wr inv_wr;
	int dummy_uobj = 1;

	INIT_LIST_HEAD(&krc.sq_order);

	/* 1. Kernel RC accepts local_dma_lkey; userspace RC and wrong key reject */
	urc.base.uobject = &dummy_uobj;
	assert(tbv_qp_accepts_kernel_dma_lkey(&krc, pd1.local_dma_lkey));
	assert(!tbv_qp_accepts_kernel_dma_lkey(&krc, pd2.local_dma_lkey));
	assert(!tbv_qp_accepts_kernel_dma_lkey(&urc, pd1.local_dma_lkey));
	assert(tbv_wr_wc_opcode(IB_WR_REG_MR) == IB_WC_REG_MR);
	assert(tbv_wr_wc_opcode(IB_WR_LOCAL_INV) == IB_WC_LOCAL_INV);
	assert(tbv_wr_wc_opcode(IB_WR_SEND_WITH_INV) == IB_WC_SEND);

	/* 2. FRWR alloc -> map -> REG_MR via tbv_post_local_op */
	ibmr = tbv_alloc_mr(&pd1, IB_MR_TYPE_MEM_REG, 4);
	assert(!IS_ERR(ibmr));
	mr = container_of(ibmr, struct tbv_mr, base);
	key1 = (mr->xa_index << TBV_MR_INDEX_SHIFT) | 0x42U;
	assert(mr->state == TBV_MR_STATE_FREE);
	assert(tbv_mr_get(&state_inst, ibmr->lkey) == NULL);

	assert(tbv_map_mr_sg(ibmr, sgl, 2, NULL) == 2);
	assert(mr->npages == 2 && mr->page_off == 0x180);
	assert(ibmr->length == (PAGE_SIZE - 0x180 + 512));

	ibmr->lkey = key1;
	ibmr->rkey = key1;
	memset(&rwr, 0, sizeof(rwr));
	rwr.wr.wr_id = 101;
	rwr.wr.opcode = IB_WR_REG_MR;
	rwr.wr.send_flags = IB_SEND_SIGNALED;
	rwr.mr = ibmr;
	rwr.key = key1;
	rwr.access = IB_ACCESS_LOCAL_WRITE | IB_ACCESS_REMOTE_READ | IB_ACCESS_REMOTE_WRITE;

	assert(tbv_post_local_op(&krc, &rwr.wr) == 0);
	assert(mr->state == TBV_MR_STATE_VALID);
	assert(cq.count == 1 && cq.wc[0].wr_id == 101 && cq.wc[0].opcode == IB_WC_REG_MR &&
	       cq.wc[0].status == IB_WC_SUCCESS);
	assert(krc.sendq_count == 0);

	/* Re-reg while VALID fails */
	assert(tbv_mr_reg_fast(&state_inst, &pd1, &rwr) == -EINVAL);

	/* Stale key rejected; valid key succeeds and transfers across pages */
	assert(tbv_mr_get(&state_inst, (mr->xa_index << 8) | 0x01U) == NULL);
	struct tbv_mr *held = tbv_mr_get(&state_inst, key1);
	assert(held == mr && atomic_read(&mr->active_ops) == 1);

	for (size_t i = 0; i < ibmr->length; i++)
		src[i] = (uint8_t)(i * 13 + 7);
	assert(tbv_umem_copy_to_iova(held, ibmr->iova, src, ibmr->length) == 0);
	memset(dst, 0, sizeof(dst));
	assert(tbv_umem_copy_from_iova(held, ibmr->iova, dst, ibmr->length) == 0);
	assert(memcmp(src, dst, ibmr->length) == 0);

	struct page *pg = NULL;
	u32 poff = 0, plen = 0;
	assert(tbv_umem_page_from_addr(held, ibmr->iova + 16, 128, &pg, &poff, &plen) == 0);
	assert(pg == &test_pages[0] && poff == 0x190 && plen == 128);
	tbv_mr_put(held);
	assert(atomic_read(&mr->active_ops) == 0);

	/* 3. Unsignaled LOCAL_INV + SQ full handling */
	assert(tbv_mr_local_inv(&state_inst, &pd2, key1) == -EINVAL);
	assert(tbv_mr_local_inv(&state_inst, &pd1, key1 ^ 1) == -EINVAL);

	memset(&inv_wr, 0, sizeof(inv_wr));
	inv_wr.wr_id = 102;
	inv_wr.opcode = IB_WR_LOCAL_INV;
	inv_wr.ex.invalidate_rkey = key1;
	assert(tbv_post_local_op(&krc, &inv_wr) == 0);
	assert(mr->state == TBV_MR_STATE_FREE);
	assert(cq.count == 1); /* unsignaled */
	assert(tbv_mr_get(&state_inst, key1) == NULL);

	/* Double invalidate returns -EINVAL */
	assert(tbv_mr_local_inv(&state_inst, &pd1, key1) == -EINVAL);

	/* SQ full returns -ENOMEM before mutating MR state */
	key2 = (mr->xa_index << TBV_MR_INDEX_SHIFT) | 0x43U;
	ibmr->lkey = key2;
	ibmr->rkey = key2;
	rwr.key = key2;
	krc.sendq_count = krc.init_attr.cap.max_send_wr;
	assert(tbv_post_local_op(&krc, &rwr.wr) == -ENOMEM);
	assert(mr->state == TBV_MR_STATE_FREE);
	krc.sendq_count = 0;

	/* Re-reg after inv works */
	assert(tbv_post_local_op(&krc, &rwr.wr) == 0);
	assert(mr->state == TBV_MR_STATE_VALID && cq.count == 2);

	/* 4. FIFO sq_order behind an unfinished earlier SQ entry */
	struct tbv_send_ctx *earlier = calloc(1, sizeof(*earlier));
	assert(earlier != NULL);
	earlier->tqp = &krc;
	krc.refs++;
	earlier->sq_counted = true;
	refcount_set(&earlier->refs, 1);
	INIT_LIST_HEAD(&earlier->sqe.node);
	earlier->sqe.wc.wr_id = 200;
	earlier->sqe.wc.status = IB_WC_SUCCESS;
	earlier->sqe.wc.opcode = IB_WC_SEND;
	earlier->sqe.report = true;
	earlier->sqe.done = false;
	list_add_tail(&earlier->sqe.node, &krc.sq_order);
	krc.sendq_count = 1;
	atomic64_inc(&state_inst.data_wr_live);

	inv_wr.wr_id = 201;
	inv_wr.send_flags = IB_SEND_SIGNALED;
	inv_wr.ex.invalidate_rkey = key2;
	assert(tbv_post_local_op(&krc, &inv_wr) == 0);
	assert(cq.count == 2); /* still blocked behind wr_id 200 */
	earlier->sqe.done = true;
	tbv_qp_sq_release(&krc);
	assert(cq.count == 4 && cq.wc[2].wr_id == 200 && cq.wc[3].wr_id == 201 &&
	       cq.wc[3].opcode == IB_WC_LOCAL_INV);
	assert(krc.sendq_count == 0);

	/* 5. Deregister cleanly clears xa_index and IDA */
	u32 saved_idx = mr->xa_index;
	assert(tbv_dereg_mr(ibmr, NULL) == 0);
	assert(state_inst.verbs_mrs_xa.slots[saved_idx] == NULL);
	assert(atomic_read(&state_inst.verbs_mrs) == 0);
	assert(ida_bits == 0);
	assert(krc.refs == 1 && state_inst.data_wr_live.counter == 0);

	printf("frwr-kernel-rc: PASS (FRWR lifecycle, key8 rotation, stale-key/PD checks, local_dma_lkey, sq_order)\n");
	return 0;
}
'''

run_c("frwr-kernel-rc", shim + mr_funcs + ibdev_funcs + trailer)
