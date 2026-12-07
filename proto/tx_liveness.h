/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
#ifndef TBV_TX_LIVENESS_H
#define TBV_TX_LIVENESS_H

#ifdef __KERNEL__
#include <linux/types.h>
typedef u32 tbv_live_u32;
typedef u64 tbv_live_u64;
#else
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t tbv_live_u32;
typedef uint64_t tbv_live_u64;
#endif

/*
 * TX liveness of a path (path.c) and the backoff of the resets it starts
 * (native_control.c), kept free of kernel types so the module and the unit
 * test share them.
 *
 * Progress is what only the remote end can cause. With E2E flow control a
 * data frame completes once the remote took it, so data TX completions
 * count. Without it a frame completes when it leaves this end, taken or
 * not, and only the data credits the remote returns (CREDIT_SYNC or delta
 * frames) show that it took any; a path with no credit window at all
 * never waits on the remote, so its own completions are all there is.
 * Control frames never count: they complete locally without E2E, and
 * credit requests and credit returns keep going while the remote takes
 * no data.
 */
static inline tbv_live_u64 tbv_tx_liveness_mark(bool e2e, bool credit_window,
						tbv_live_u64 data_tx_completed,
						tbv_live_u64 data_credits_received)
{
	if (!e2e && credit_window)
		return data_credits_received;
	return data_tx_completed;
}

/*
 * One check, every @period_ms: @waiting is whether data frames wait on the
 * path (in the TX ring or queued for it). Returns true once they have
 * waited @stale_ms with @mark unchanged, and starts counting again. An
 * idle path is never stale.
 */
static inline bool tbv_tx_liveness_tick(tbv_live_u64 *last_mark,
					tbv_live_u32 *ticks, bool waiting,
					tbv_live_u64 mark,
					tbv_live_u32 period_ms,
					tbv_live_u32 stale_ms)
{
	if (!waiting || mark != *last_mark)
		*ticks = 0;
	else
		(*ticks)++;
	*last_mark = mark;
	if ((tbv_live_u64)*ticks * period_ms < stale_ms)
		return false;
	*ticks = 0;
	return true;
}

/*
 * Stale resets of one rail: at most one per TBV_STALE_RESET_MIN_MS. The
 * first goes at once; while they repeat
 * (the remote answers control but takes no data), each waits twice as
 * long after the last as the one before, from TBV_STALE_RESET_MIN_MS to
 * TBV_STALE_RESET_MAX_MS. TBV_STALE_RESET_QUIET_MS after the last reset
 * the count starts again.
 */
#define TBV_STALE_RESET_MIN_MS 10000u
#define TBV_STALE_RESET_MAX_MS 120000u
#define TBV_STALE_RESET_QUIET_MS 600000u

/* The wait after the last of @resets recent stale resets before the next. */
static inline tbv_live_u32 tbv_stale_reset_backoff_ms(tbv_live_u32 resets)
{
	tbv_live_u32 ms = TBV_STALE_RESET_MIN_MS;

	if (!resets)
		return 0;
	while (--resets && ms < TBV_STALE_RESET_MAX_MS)
		ms *= 2;
	return ms < TBV_STALE_RESET_MAX_MS ? ms : TBV_STALE_RESET_MAX_MS;
}

#endif
