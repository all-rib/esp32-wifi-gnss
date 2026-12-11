/* Host tests for components/supervisor/reset_policy.c (plain C, no ESP-IDF). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "reset_policy.h"

static int s_failures;

#define CHECK(cond)                                                                    \
	do {                                                                           \
		if (!(cond)) {                                                         \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
			s_failures++;                                                  \
		}                                                                      \
	} while (0)

#define ALL (RP_PART_IMU | RP_PART_GNSS)

static rp_record_t fresh(void)
{
	rp_record_t r;
	memset(&r, 0, sizeof r);
	return r;
}

/* Non-crash boots and crashes after a stable boot change nothing. */
static void test_boots_that_do_not_count(void)
{
	rp_record_t r = fresh();
	CHECK(!rp_boot(&r, RP_BOOT_POWER_ON, false, ALL, ALL));
	CHECK(!rp_boot(&r, RP_BOOT_RESTART, false, ALL, ALL));
	CHECK(!rp_boot(&r, RP_BOOT_DEEP_SLEEP, false, ALL, ALL));
	CHECK(!rp_boot(&r, RP_BOOT_BROWNOUT, false, ALL, ALL));
	CHECK(!rp_boot(&r, RP_BOOT_CRASH, true, ALL, ALL));
	CHECK(r.crash_boots == 0 && r.off == 0);
}

/* Two early crashes with the fusion running: the fusion goes off, the GNSS stays. Two more: all off. */
static void test_crash_loop_ladder(void)
{
	rp_record_t r = fresh();
	CHECK(rp_boot(&r, RP_BOOT_CRASH, false, ALL, ALL));
	CHECK(r.crash_boots == 1 && r.off == 0);
	CHECK(rp_boot(&r, RP_BOOT_CRASH, false, ALL, ALL));
	CHECK(r.off == RP_PART_IMU && r.crash_boots == 0);
	/* the fusion is off now, so it was not running at the next crashes */
	CHECK(rp_boot(&r, RP_BOOT_CRASH, false, RP_PART_GNSS, ALL));
	CHECK(r.off == RP_PART_IMU);
	CHECK(rp_boot(&r, RP_BOOT_CRASH, false, RP_PART_GNSS, ALL));
	CHECK(r.off == ALL);
	/* still crashing with everything off: nothing more to switch off, the record stays sane */
	CHECK(rp_boot(&r, RP_BOOT_CRASH, false, 0, ALL));
	CHECK(rp_boot(&r, RP_BOOT_CRASH, false, 0, ALL));
	CHECK(r.off == ALL);
}

/* A crash before the fusion started (not running) skips the fusion step. */
static void test_crash_without_fusion_running(void)
{
	rp_record_t r = fresh();
	rp_boot(&r, RP_BOOT_CRASH, false, RP_PART_GNSS, ALL);
	rp_boot(&r, RP_BOOT_CRASH, false, RP_PART_GNSS, ALL);
	CHECK(r.off == ALL);
}

/* A stock build (no fusion): the GNSS is the only part. */
static void test_stock_build(void)
{
	rp_record_t r = fresh();
	rp_boot(&r, RP_BOOT_CRASH, false, RP_PART_GNSS, RP_PART_GNSS);
	rp_boot(&r, RP_BOOT_CRASH, false, RP_PART_GNSS, RP_PART_GNSS);
	CHECK(r.off == RP_PART_GNSS);
}

/* One early crash, then a stable boot: the count starts over. */
static void test_stable_clears_count(void)
{
	rp_record_t r = fresh();
	rp_boot(&r, RP_BOOT_CRASH, false, ALL, ALL);
	bool changed = false;
	CHECK(rp_stable(&r, &changed) == 0);
	CHECK(changed && r.crash_boots == 0);
	CHECK(rp_stable(&r, &changed) == 0 && !changed);
	rp_boot(&r, RP_BOOT_CRASH, false, ALL, ALL);
	CHECK(r.off == 0);
}

/* Safe mode: after RP_STABLE_S the parts that are off are tried again; a good try clears them. */
static void test_retry(void)
{
	rp_record_t r = fresh();
	rp_boot(&r, RP_BOOT_CRASH, false, ALL, ALL);
	rp_boot(&r, RP_BOOT_CRASH, false, ALL, ALL);
	bool changed;
	CHECK(rp_stable(&r, &changed) == RP_PART_IMU);
	/* the retried fusion crashes after the stable mark: no count, still off at the next boot */
	CHECK(!rp_boot(&r, RP_BOOT_CRASH, true, RP_PART_GNSS | RP_PART_IMU, ALL));
	CHECK(r.off == RP_PART_IMU);
	/* another retry that works for RP_STABLE_S */
	CHECK(rp_part_ok(&r, RP_PART_IMU));
	CHECK(r.off == 0);
	CHECK(!rp_part_ok(&r, RP_PART_IMU));
}

/* The ESP restart rule: wait for RP_STABLE_S, at most RP_RESTART_LIMIT in a row, then give up. */
static void test_restart_rule(void)
{
	rp_record_t r = fresh();
	CHECK(rp_restart(&r, RP_PART_GNSS, 0) == RP_RESTART_LATER);
	CHECK(rp_restart(&r, RP_PART_GNSS, RP_STABLE_S - 1) == RP_RESTART_LATER);
	CHECK(r.restarts[1] == 0);
	CHECK(rp_restart(&r, RP_PART_GNSS, RP_STABLE_S) == RP_RESTART_NOW);
	CHECK(rp_restart(&r, RP_PART_GNSS, RP_STABLE_S + 5) == RP_RESTART_NOW);
	CHECK(r.restarts[1] == RP_RESTART_LIMIT);
	CHECK(rp_restart(&r, RP_PART_GNSS, RP_STABLE_S + 5) == RP_RESTART_GIVE_UP);
	CHECK(r.given_up == RP_PART_GNSS);
	/* given up: early or late, no more restarts for it */
	CHECK(rp_restart(&r, RP_PART_GNSS, 0) == RP_RESTART_GIVE_UP);
	CHECK(rp_restart(&r, RP_PART_GNSS, 99999) == RP_RESTART_GIVE_UP);
	/* the other part has its own count */
	CHECK(rp_restart(&r, RP_PART_IMU, RP_STABLE_S) == RP_RESTART_NOW);
	CHECK(r.restarts[0] == 1);
	/* the GNSS works again for RP_STABLE_S: restarts allowed again from zero */
	CHECK(rp_part_ok(&r, RP_PART_GNSS));
	CHECK(r.given_up == 0 && r.restarts[1] == 0);
	CHECK(rp_restart(&r, RP_PART_GNSS, RP_STABLE_S) == RP_RESTART_NOW);
}

/* Restarts survive boots: the count is in the record, not in RAM. A restart boot does not reset it. */
static void test_restart_count_across_boots(void)
{
	rp_record_t r = fresh();
	CHECK(rp_restart(&r, RP_PART_IMU, RP_STABLE_S) == RP_RESTART_NOW);
	CHECK(!rp_boot(&r, RP_BOOT_RESTART, true, ALL, ALL));
	CHECK(rp_restart(&r, RP_PART_IMU, RP_STABLE_S) == RP_RESTART_NOW);
	CHECK(!rp_boot(&r, RP_BOOT_RESTART, true, ALL, ALL));
	CHECK(rp_restart(&r, RP_PART_IMU, RP_STABLE_S) == RP_RESTART_GIVE_UP);
}

/* Bad part values never index out of the record. */
static void test_bad_part(void)
{
	rp_record_t r = fresh();
	CHECK(rp_restart(&r, 0, RP_STABLE_S) == RP_RESTART_GIVE_UP);
	CHECK(rp_restart(&r, ALL, RP_STABLE_S) == RP_RESTART_GIVE_UP);
	CHECK(rp_restart(&r, 0x80, RP_STABLE_S) == RP_RESTART_GIVE_UP);
	CHECK(!rp_part_ok(&r, 0x80));
	CHECK(r.given_up == 0);
}

static void test_names(void)
{
	CHECK(strcmp(rp_parts_name(0), "none") == 0);
	CHECK(strcmp(rp_parts_name(RP_PART_IMU), "imu") == 0);
	CHECK(strcmp(rp_parts_name(RP_PART_GNSS), "gnss") == 0);
	CHECK(strcmp(rp_parts_name(ALL), "imu+gnss") == 0);
	CHECK(strcmp(rp_boot_name(RP_BOOT_BROWNOUT), "brownout") == 0);
}

int main(void)
{
	test_boots_that_do_not_count();
	test_crash_loop_ladder();
	test_crash_without_fusion_running();
	test_stock_build();
	test_stable_clears_count();
	test_retry();
	test_restart_rule();
	test_restart_count_across_boots();
	test_bad_part();
	test_names();
	if (s_failures) {
		fprintf(stderr, "reset_policy_host_test: %d failure(s)\n", s_failures);
		return EXIT_FAILURE;
	}
	printf("reset policy host tests passed\n");
	return EXIT_SUCCESS;
}
