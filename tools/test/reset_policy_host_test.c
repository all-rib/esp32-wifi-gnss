/* Host tests for components/supervisor/reset_policy.c (plain C, no ESP-IDF). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "reset_policy.h"
#include "rtc_seal.h"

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

/* --- the record in RTC memory (rp_rtc_*), as reset_ctl.c uses it --- */

#define ELF_A "0123456789abcdef"
#define ELF_B "fedcba9876543210"

/* One boot as reset_ctl_boot runs it: returns the parts that start. */
static uint8_t boot(rp_rtc_t *rtc, const char *elf, rp_boot_t kind, uint8_t parts, bool *kept)
{
	rp_record_t rec;
	bool last_stable;
	uint8_t running;
	const bool k = rp_rtc_boot(rtc, elf, kind, parts, &rec, &last_stable, &running);
	if (kept) {
		*kept = k;
	}
	CHECK(rtc->running == 0 && rtc->stable == 0);
	return parts & (uint8_t)~rec.off;
}

/* What a power-on leaves in RTC memory: anything. */
static void power_on(rp_rtc_t *rtc, uint8_t junk)
{
	memset(rtc, junk, sizeof *rtc);
}

static void test_rtc_crc(void)
{
	CHECK(rtc_crc32("123456789", 9) == 0xcbf43926u); /* the CRC-32 check value */
	CHECK(rtc_crc32("", 0) == 0);
	CHECK(sizeof(rp_rtc_t) == 32);
}

/* Garbage after a power-on is never taken for a record; the boot after it seals a fresh one. */
static void test_rtc_power_on(void)
{
	rp_rtc_t rtc;
	bool kept = true;
	for (int junk = 0; junk < 256; junk += 51) {
		power_on(&rtc, (uint8_t)junk);
		CHECK(boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, &kept) == ALL && !kept);
		CHECK(rtc_sealed(&rtc, sizeof rtc, RP_RTC_MAGIC));
	}
	/* a magic that matches by chance, with a wrong CRC */
	power_on(&rtc, 0);
	rtc.magic = RP_RTC_MAGIC;
	rtc.rec.off = ALL;
	CHECK(boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, &kept) == ALL && !kept);
}

/* The crash-loop guard with the record in RTC only: no flash, no tablet. */
static void test_rtc_crash_loop_to_safe_mode(void)
{
	rp_rtc_t rtc;
	bool kept;
	power_on(&rtc, 0xa5);
	CHECK(boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, &kept) == ALL && !kept);
	/* both parts run, then a panic before the stable mark, twice */
	rp_rtc_running(&rtc, RP_PART_GNSS, true);
	rp_rtc_running(&rtc, RP_PART_IMU, true);
	CHECK(boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, &kept) == ALL && kept);
	rp_rtc_running(&rtc, RP_PART_GNSS, true);
	rp_rtc_running(&rtc, RP_PART_IMU, true);
	CHECK(boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, &kept) == RP_PART_GNSS && kept); /* fusion off */
	/* still crashing without the fusion: everything off, the AP/HTTP/OTA stay up */
	rp_rtc_running(&rtc, RP_PART_GNSS, true);
	CHECK(boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, NULL) == RP_PART_GNSS);
	rp_rtc_running(&rtc, RP_PART_GNSS, true);
	CHECK(boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, NULL) == 0);
	/* safe mode holds through a software restart and a deep-sleep wake */
	CHECK(boot(&rtc, ELF_A, RP_BOOT_RESTART, ALL, &kept) == 0 && kept);
	CHECK(boot(&rtc, ELF_A, RP_BOOT_DEEP_SLEEP, ALL, &kept) == 0 && kept);
	/* a power-on starts from zero: both parts get a fresh try */
	power_on(&rtc, 0x5a);
	CHECK(boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, &kept) == ALL && !kept);
}

/* A part that stopped before the crash is not blamed: running bits are what the RTC holds. */
static void test_rtc_running_bits(void)
{
	rp_rtc_t rtc;
	power_on(&rtc, 0);
	boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, NULL);
	rp_rtc_running(&rtc, RP_PART_IMU, true);
	rp_rtc_running(&rtc, RP_PART_GNSS, true);
	rp_rtc_running(&rtc, RP_PART_IMU, false);
	CHECK(rtc.running == RP_PART_GNSS && rtc_sealed(&rtc, sizeof rtc, RP_RTC_MAGIC));
	rp_record_t rec;
	bool last_stable;
	uint8_t running;
	CHECK(rp_rtc_boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, &rec, &last_stable, &running));
	CHECK(running == RP_PART_GNSS && !last_stable && rec.crash_boots == 1);
	CHECK(rp_rtc_boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, &rec, &last_stable, &running));
	CHECK(running == 0 && rec.off == ALL); /* nothing was running: every part goes off */
}

/* A stable boot clears the count; a crash after the stable mark does not count. */
static void test_rtc_stable(void)
{
	rp_rtc_t rtc;
	power_on(&rtc, 0);
	boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, NULL);
	rp_rtc_running(&rtc, RP_PART_IMU, true);
	boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, NULL);
	CHECK(rtc.rec.crash_boots == 1);
	rp_rtc_stable(&rtc);
	rp_record_t rec = rtc.rec;
	bool changed;
	rp_stable(&rec, &changed);
	rp_rtc_put(&rtc, &rec);
	CHECK(changed && rtc.rec.crash_boots == 0 && rtc_sealed(&rtc, sizeof rtc, RP_RTC_MAGIC));
	bool last_stable;
	uint8_t running;
	CHECK(rp_rtc_boot(&rtc, ELF_A, RP_BOOT_CRASH, ALL, &rec, &last_stable, &running));
	CHECK(last_stable && rec.crash_boots == 0 && rec.off == 0);
}

/* ESP restarts for a silent part: the count lives through the restarts it causes. */
static void test_rtc_restart_count(void)
{
	rp_rtc_t rtc;
	power_on(&rtc, 0);
	boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, NULL);
	for (int i = 0; i < (int)RP_RESTART_LIMIT; i++) {
		rp_record_t rec = rtc.rec;
		CHECK(rp_restart(&rec, RP_PART_GNSS, RP_STABLE_S) == RP_RESTART_NOW);
		rp_rtc_put(&rtc, &rec); /* stored before esp_restart() */
		boot(&rtc, ELF_A, RP_BOOT_RESTART, ALL, NULL);
	}
	rp_record_t rec = rtc.rec;
	CHECK(rp_restart(&rec, RP_PART_GNSS, RP_STABLE_S) == RP_RESTART_GIVE_UP);
}

/* Another image (an OTA, a USB flash) or a damaged byte starts from zero. */
static void test_rtc_other_image_or_damage(void)
{
	rp_rtc_t rtc;
	bool kept;
	power_on(&rtc, 0);
	boot(&rtc, ELF_A, RP_BOOT_POWER_ON, ALL, NULL);
	rp_record_t rec = { .off = RP_PART_IMU, .crash_boots = 1 };
	rp_rtc_put(&rtc, &rec);
	CHECK(boot(&rtc, ELF_B, RP_BOOT_RESTART, ALL, &kept) == ALL && !kept);
	CHECK(strcmp(rtc.elf, ELF_B) == 0);
	rp_rtc_put(&rtc, &rec);
	CHECK(boot(&rtc, ELF_B, RP_BOOT_RESTART, ALL, &kept) == RP_PART_GNSS && kept);
	for (size_t i = 0; i < sizeof rtc; i++) {
		rp_rtc_put(&rtc, &rec);
		((uint8_t *)&rtc)[i] ^= 0x10;
		CHECK(boot(&rtc, ELF_B, RP_BOOT_RESTART, ALL, &kept) == ALL && !kept);
	}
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
	test_rtc_crc();
	test_rtc_power_on();
	test_rtc_crash_loop_to_safe_mode();
	test_rtc_running_bits();
	test_rtc_stable();
	test_rtc_restart_count();
	test_rtc_other_image_or_damage();
	if (s_failures) {
		fprintf(stderr, "reset_policy_host_test: %d failure(s)\n", s_failures);
		return EXIT_FAILURE;
	}
	printf("reset policy host tests passed\n");
	return EXIT_SUCCESS;
}
