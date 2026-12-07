/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/* sim mirrors tbv_path_tx_watch() and must be kept in step with it. */
#include <assert.h>
#include <stdio.h>

#include "proto/tx_liveness.h"

#define PERIOD_MS 1000u
#define STALE_MS 2000u

/* One path as tbv_path_tx_watch() sees it once a second. */
struct sim {
	bool e2e;
	bool credit_window;
	tbv_live_u64 data_tx_completed;
	tbv_live_u64 control_tx_completed;
	tbv_live_u64 credits;
	tbv_live_u64 mark;
	tbv_live_u32 ticks;
};

static bool tick(struct sim *s, bool waiting)
{
	return tbv_tx_liveness_tick(&s->mark, &s->ticks, waiting,
				    tbv_tx_liveness_mark(s->e2e,
							 s->credit_window,
							 s->data_tx_completed,
							 s->credits),
				    PERIOD_MS, STALE_MS);
}

/*
 * One-way stall without E2E (native_e2e unset, the default): the remote
 * takes nothing, but data frames still complete locally up to the credit
 * window, and credit requests and credit returns complete every period.
 * None of that is progress: the path goes stale.
 */
static void test_one_way_stall_without_e2e(void)
{
	struct sim s = { .credit_window = true };
	int i;
	int stale_at = -1;

	for (i = 0; i < 6; i++) {
		s.control_tx_completed += 500;
		if (i < 2)
			s.data_tx_completed += 64;
		if (tick(&s, true) && stale_at < 0)
			stale_at = i;
	}
	assert(stale_at >= 0 && stale_at <= 3);
}

/* The same traffic with credits coming back is never stale. */
static void test_credits_keep_it_alive(void)
{
	struct sim s = { .credit_window = true };
	int i;

	for (i = 0; i < 10; i++) {
		s.data_tx_completed += 64;
		s.credits += 64;
		assert(!tick(&s, true));
	}
}

/* With E2E, data TX completions are the remote taking frames. */
static void test_e2e_counts_completions(void)
{
	struct sim s = { .e2e = true, .credit_window = true };
	int i;
	int stale = 0;

	for (i = 0; i < 10; i++) {
		s.data_tx_completed += 8;
		assert(!tick(&s, true));
	}
	/* Credits alone do not count with E2E: stale after 2 s, once. */
	for (i = 0; i < 3; i++) {
		s.control_tx_completed += 500;
		s.credits += 1;
		stale += tick(&s, true);
	}
	assert(stale == 1);
}

/* Nothing waiting is idle, not dead, however long nothing moves. */
static void test_idle_is_not_stale(void)
{
	struct sim s = { .credit_window = true };
	int i;

	for (i = 0; i < 10; i++) {
		s.control_tx_completed += 500;
		assert(!tick(&s, false));
	}
}

/* A path without a credit window never waits on the remote. */
static void test_no_credit_window(void)
{
	struct sim s = { 0 };
	int i;

	for (i = 0; i < 10; i++) {
		s.data_tx_completed += 64;
		assert(!tick(&s, true));
	}
}

static void test_stale_reset_backoff(void)
{
	assert(tbv_stale_reset_backoff_ms(0) == 0);
	assert(tbv_stale_reset_backoff_ms(1) == TBV_STALE_RESET_MIN_MS);
	assert(tbv_stale_reset_backoff_ms(1) == 10000);
	assert(tbv_stale_reset_backoff_ms(2) == 2 * TBV_STALE_RESET_MIN_MS);
	assert(tbv_stale_reset_backoff_ms(4) == 80000);
	assert(TBV_STALE_RESET_QUIET_MS == 600000);
	assert(tbv_stale_reset_backoff_ms(5) == TBV_STALE_RESET_MAX_MS);
	assert(tbv_stale_reset_backoff_ms(200) == TBV_STALE_RESET_MAX_MS);
	assert(tbv_stale_reset_backoff_ms(~0u) == TBV_STALE_RESET_MAX_MS);
}

int main(void)
{
	test_one_way_stall_without_e2e();
	test_credits_keep_it_alive();
	test_e2e_counts_completions();
	test_idle_is_not_stale();
	test_no_credit_window();
	test_stale_reset_backoff();
	printf("tx-liveness smoke OK\n");
	return 0;
}
