/* Host test for components/supervisor/bb_core.c: the event log, its clock and boot token, detection. */
#include <stdio.h>
#include <string.h>

#include "bb_core.h"
#include "bb_events.h"
#include "rtc_seal.h"

static int s_fail;
#define CHECK(c)                                                                  \
	do {                                                                      \
		if (!(c)) {                                                       \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
			s_fail++;                                                 \
		}                                                                 \
	} while (0)

/* esp_reset_reason_t */
enum { R_UNKNOWN, R_POWERON, R_EXT, R_SW, R_PANIC, R_INT_WDT, R_TASK_WDT, R_WDT, R_DEEPSLEEP, R_BROWNOUT,
       R_SDIO, R_USB, R_JTAG, R_EFUSE, R_PWR_GLITCH, R_CPU_LOCKUP };

#define S 1000000ull /* µs */

static uint32_t s_next_token = 0x5f3a9c21;
static int s_token_calls;
static uint32_t token(void)
{
	s_token_calls++;
	return s_next_token++;
}

static void fresh(bb_log_t *g, uint64_t rtc_us)
{
	uint64_t now;
	memset(g, 0xA5, sizeof *g); /* power-on garbage */
	CHECK(!bb_log_open(g, R_POWERON, rtc_us, token, &now));
	CHECK(now == rtc_us);
}

static void test_layout_and_names(void)
{
	CHECK(sizeof(bb_log_t) == 232);
	CHECK(BB_PAYLOAD_MAX == 197);
	/* the contract's table, code by code */
	static const char *const T[] = {
		NULL,
		"boot after power-on", "boot after panic", "boot after interrupt watchdog", "boot after task watchdog",
		"boot after brownout", "boot after software restart", "wake from deep sleep", "safe mode entered",
		"GNSS silent", "GNSS back", "IMU silent", "IMU back", "temperature high",
		"temperature back to normal", "free heap low", "free heap back", "tablet joined the Wi-Fi",
		"tablet left the Wi-Fi", "firmware update received, waiting for confirmation",
		"firmware update confirmed", "firmware update rolled back", "deep sleep entered", "mount learned",
		"mount dropped", "boot after abort", "boot after other reset",
	};
	CHECK(BB_EV_END == 27);
	for (int c = 1; c < BB_EV_END; c++) {
		CHECK(!strcmp(bb_event_name((uint8_t)c), T[c]));
	}
	CHECK(!strcmp(bb_event_name(0), "?") && !strcmp(bb_event_name(27), "?") && !strcmp(bb_event_name(255), "?"));
	CHECK(!strcmp(bb_reason_name(R_PANIC), "PANIC") && !strcmp(bb_reason_name(99), "?"));
}

static void test_boot_events(void)
{
	CHECK(bb_boot_event(R_POWERON, false) == BB_EV_BOOT_POWER_ON);
	CHECK(bb_boot_event(R_PANIC, false) == BB_EV_BOOT_PANIC);
	CHECK(bb_boot_event(R_PANIC, true) == BB_EV_BOOT_ABORT);
	CHECK(bb_boot_event(R_INT_WDT, false) == BB_EV_BOOT_INT_WDT);
	CHECK(bb_boot_event(R_TASK_WDT, false) == BB_EV_BOOT_TASK_WDT);
	CHECK(bb_boot_event(R_BROWNOUT, false) == BB_EV_BOOT_BROWNOUT);
	CHECK(bb_boot_event(R_PWR_GLITCH, false) == BB_EV_BOOT_BROWNOUT);
	CHECK(bb_boot_event(R_SW, false) == BB_EV_BOOT_SW);
	CHECK(bb_boot_event(R_DEEPSLEEP, false) == BB_EV_WAKE);
	const uint8_t other[] = { R_UNKNOWN, R_EXT, R_WDT, R_SDIO, R_USB, R_JTAG, R_EFUSE, R_CPU_LOCKUP, 200 };
	for (size_t i = 0; i < sizeof other; i++) {
		CHECK(bb_boot_event(other[i], false) == BB_EV_BOOT_OTHER);
	}
}

/* The boot token: the same across every reset of one power cycle, new after a power-on. */
static void test_boot_token_across_resets(void)
{
	bb_log_t g;
	fresh(&g, 300000);
	const uint32_t t = g.boot;
	CHECK(t == 0x5f3a9c21 && g.first == 1 && g.next == 1 && bb_log_count(&g) == 0 && bb_log_valid(&g));
	bb_log_push(&g, 300000, 300000, BB_EV_BOOT_POWER_ON);
	const uint8_t kinds[] = { R_PANIC, R_INT_WDT, R_TASK_WDT, R_SW, R_DEEPSLEEP, R_BROWNOUT, R_EXT, R_WDT,
				  R_CPU_LOCKUP };
	uint64_t rtc = 10 * S, now;
	for (size_t i = 0; i < sizeof kinds; i++) {
		const int calls = s_token_calls;
		CHECK(bb_log_open(&g, kinds[i], rtc, token, &now));
		CHECK(g.boot == t && s_token_calls == calls); /* no new token, the RNG not even asked */
		bb_log_push(&g, now, rtc, bb_boot_event(kinds[i], false));
		rtc += 5 * S;
	}
	CHECK(bb_log_count(&g) == 1 + sizeof kinds && g.next == 2 + sizeof kinds); /* sequence numbers go on */
	CHECK(!bb_log_open(&g, R_POWERON, rtc, token, &now)); /* even a valid-looking log after a power-on */
	CHECK(g.boot != t && g.first == 1 && g.next == 1 && g.dropped == 0);
	/* token 0 is never used */
	s_next_token = 0;
	CHECK(!bb_log_open(&g, R_POWERON, rtc, token, &now) && g.boot == 1);
	s_next_token = 0x12345678;
}

static void test_clock(void)
{
	bb_log_t g;
	uint64_t now;
	fresh(&g, 400000); /* the boot took 0.4 s */
	CHECK(g.at_us == 400000);
	bb_log_clock(&g, 100 * S, 100 * S + 400000);
	/* reset 3 s after the last update: now = 100 s + 3 s */
	CHECK(bb_log_open(&g, R_SW, 103 * S + 400000, token, &now) && now == 103 * S);
	/* deep sleep: the RTC timer counts it */
	bb_log_clock(&g, 200 * S, 500 * S);
	CHECK(bb_log_open(&g, R_DEEPSLEEP, 3500 * S, token, &now) && now == 3200 * S);
	/* the RTC timer went back (should not happen): no gap, never back */
	bb_log_clock(&g, 3300 * S, 3600 * S);
	CHECK(bb_log_open(&g, R_BROWNOUT, 2 * S, token, &now) && now == 3300 * S);
	bb_log_clock(&g, 10 * S, 3 * S); /* a smaller now does not move the clock back */
	CHECK(g.at_us == 3300 * S && g.at_rtc_us == 3 * S);
	/* event time: seconds since power-on, mod 65536 */
	bb_log_push(&g, 65537 * S + 999999, 3 * S, BB_EV_GNSS_SILENT);
	uint16_t t;
	uint8_t code;
	CHECK(bb_log_get(&g, g.next - 1, &t, &code) && t == 1 && code == BB_EV_GNSS_SILENT);
	CHECK(g.at_us == 65537 * S + 999999); /* a push also updates the clock */
}

static void test_ring_overflow_and_dropped(void)
{
	bb_log_t g;
	fresh(&g, 0);
	for (int i = 0; i < BB_RING; i++) {
		bb_log_push(&g, (uint64_t)i * S, 0, (uint8_t)(1 + i % 26));
	}
	CHECK(bb_log_count(&g) == 64 && g.dropped == 0 && g.first == 1);
	for (int i = 64; i < 70; i++) {
		bb_log_push(&g, (uint64_t)i * S, 0, (uint8_t)(1 + i % 26));
	}
	CHECK(bb_log_count(&g) == 64 && g.dropped == 6 && g.first == 7 && g.next == 71);
	uint16_t t;
	uint8_t code;
	CHECK(!bb_log_get(&g, 6, &t, &code)); /* dropped */
	CHECK(bb_log_get(&g, 7, &t, &code) && t == 6 && code == 7);
	CHECK(bb_log_get(&g, 70, &t, &code) && t == 69 && code == 1 + 69 % 26);
	uint8_t p[BB_PAYLOAD_MAX];
	uint32_t rev;
	CHECK(bb_log_payload(&g, p, sizeof p, &rev) == 197 && rev == 70);
	CHECK(p[0] == 1 && p[1] == 7 && p[2] == 0 && p[3] == 0 && p[4] == 0);
	CHECK(p[5] == 6 && p[6] == 0 && p[7] == 7);        /* event 7: t=6 LE, code 7 */
	CHECK(p[194] == 69 && p[195] == 0 && p[196] == 18); /* event 70 */
	CHECK(bb_log_payload(&g, p, 196, &rev) == 0);       /* does not fit */
	/* an acknowledged ring is not full: no drop */
	CHECK(bb_log_ack(&g, 70) && bb_log_count(&g) == 0);
	bb_log_push(&g, 0, 0, BB_EV_HEAP_LOW);
	CHECK(g.dropped == 6 && bb_log_count(&g) == 1);
	CHECK(bb_log_payload(&g, p, sizeof p, &rev) == 8 && rev == 71 && p[1] == 71);
}

static void test_ack(void)
{
	bb_log_t g;
	fresh(&g, 0);
	uint8_t p[BB_PAYLOAD_MAX];
	uint32_t rev = 0;
	CHECK(bb_log_payload(&g, p, sizeof p, &rev) == 0); /* nothing to offer */
	for (int i = 0; i < 5; i++) {
		bb_log_push(&g, (uint64_t)i * S, 0, BB_EV_TABLET_JOINED);
	}
	CHECK(bb_log_payload(&g, p, sizeof p, &rev) == 20 && rev == 5); /* the tablet reads 1..5 */
	bb_log_push(&g, 9 * S, 0, BB_EV_TABLET_LEFT);                    /* 6 and 7 arrive after the GET */
	bb_log_push(&g, 9 * S, 0, BB_EV_MOUNT_LEARNED);
	CHECK(bb_log_ack(&g, 5) && bb_log_count(&g) == 2 && g.first == 6); /* partial ack: 6, 7 stay */
	CHECK(!bb_log_ack(&g, 5) && bb_log_count(&g) == 2);  /* repeated: ignored */
	CHECK(!bb_log_ack(&g, 3) && bb_log_count(&g) == 2);  /* older: ignored */
	CHECK(!bb_log_ack(&g, 8) && bb_log_count(&g) == 2);  /* not given out yet: ignored */
	CHECK(bb_log_payload(&g, p, sizeof p, &rev) == 11 && rev == 7 && p[1] == 6);
	CHECK(p[7] == BB_EV_TABLET_LEFT && p[10] == BB_EV_MOUNT_LEARNED);
	CHECK(bb_log_ack(&g, 7) && bb_log_count(&g) == 0 && bb_log_valid(&g));
}

static void test_seal_damage(void)
{
	bb_log_t g;
	uint64_t now;
	fresh(&g, 0);
	bb_log_push(&g, S, 0, BB_EV_IMU_SILENT);
	const uint32_t t = g.boot;
	for (size_t i = 0; i < sizeof g; i += 7) {
		bb_log_t d = g;
		((uint8_t *)&d)[i] ^= 0x10;
		CHECK(!bb_log_valid(&d));
		CHECK(!bb_log_open(&d, R_PANIC, S, token, &now)); /* damaged: a new log, a new token */
		CHECK(d.boot != t && bb_log_count(&d) == 0 && bb_log_valid(&d));
	}
	/* a sealed log with impossible counters is not used either */
	bb_log_t d = g;
	d.next = d.first + BB_RING + 1;
	rtc_seal(&d, sizeof d, BB_LOG_MAGIC);
	CHECK(!bb_log_valid(&d));
}

static bb_tick_t tick(void)
{
	return (bb_tick_t){ .gnss_age_s = BB_AGE_NONE, .imu_age_s = BB_AGE_NONE, .temp_c10 = BB_TEMP_NONE,
			    .heap_kb = 100 };
}

static void test_detect(void)
{
	bb_detect_t d = { 0 };
	uint8_t c[4];
	bb_tick_t in = tick();
	CHECK(bb_detect(&d, &in, c, 4) == 0); /* never seen: not silent */
	in.gnss_age_s = 4;
	CHECK(bb_detect(&d, &in, c, 4) == 0);
	in.gnss_age_s = 5;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_GNSS_SILENT);
	in.gnss_age_s = 9;
	CHECK(bb_detect(&d, &in, c, 4) == 0); /* once */
	in.gnss_age_s = 2;
	CHECK(bb_detect(&d, &in, c, 4) == 0); /* hysteresis */
	in.gnss_age_s = 0;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_GNSS_BACK);
	in.gnss_off = true; /* asleep or safe mode: no verdict */
	in.gnss_age_s = 60;
	CHECK(bb_detect(&d, &in, c, 4) == 0);

	in = tick();
	in.imu_age_s = 2;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_IMU_SILENT);
	in.imu_age_s = 1;
	CHECK(bb_detect(&d, &in, c, 4) == 0);
	in.imu_age_s = 0;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_IMU_BACK);
	in.imu_off = true;
	in.imu_age_s = 30;
	CHECK(bb_detect(&d, &in, c, 4) == 0);

	in = tick();
	in.temp_c10 = 699;
	CHECK(bb_detect(&d, &in, c, 4) == 0);
	in.temp_c10 = 700;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_TEMP_HIGH);
	in.temp_c10 = 800;
	CHECK(bb_detect(&d, &in, c, 4) == 0);
	in.temp_c10 = 650; /* not below the normal mark yet */
	CHECK(bb_detect(&d, &in, c, 4) == 0);
	in.temp_c10 = 649;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_TEMP_NORMAL);
	in.temp_c10 = BB_TEMP_NONE;
	CHECK(bb_detect(&d, &in, c, 4) == 0);

	in = tick();
	in.heap_kb = 15;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_HEAP_LOW);
	in.heap_kb = 20;
	CHECK(bb_detect(&d, &in, c, 4) == 0);
	in.heap_kb = 24;
	CHECK(bb_detect(&d, &in, c, 4) == 1 && c[0] == BB_EV_HEAP_BACK);

	/* several at once, and max respected */
	bb_detect_t e = { 0 };
	in = (bb_tick_t){ .gnss_age_s = 10, .imu_age_s = 10, .temp_c10 = 900, .heap_kb = 1 };
	CHECK(bb_detect(&e, &in, c, 4) == 4);
	bb_detect_t f = { 0 };
	CHECK(bb_detect(&f, &in, c, 2) == 2);
}

int main(void)
{
	test_layout_and_names();
	test_boot_events();
	test_boot_token_across_resets();
	test_clock();
	test_ring_overflow_and_dropped();
	test_ack();
	test_seal_damage();
	test_detect();
	if (s_fail) {
		fprintf(stderr, "blackbox: %d check(s) failed\n", s_fail);
		return 1;
	}
	puts("blackbox: event codes, boot token across resets, clock, ring overflow, acks, seal damage, detection passed");
	return 0;
}
