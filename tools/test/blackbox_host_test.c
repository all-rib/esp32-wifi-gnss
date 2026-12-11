/* Host test for components/supervisor/bb_core.c: events, text and JSON of the black box. */
#include <stdio.h>
#include <string.h>

#include "bb_core.h"

static int s_fail;
#define CHECK(c)                                                                  \
	do {                                                                      \
		if (!(c)) {                                                       \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
			s_fail++;                                                 \
		}                                                                 \
	} while (0)

static bb_snap_t snap(uint32_t t)
{
	bb_snap_t s;
	memset(&s, 0, sizeof s);
	s.uptime_s = t;
	s.temp_c10 = BB_TEMP_NONE;
	s.gnss_age_s = BB_AGE_NONE;
	s.imu_age_s = BB_AGE_NONE;
	s.heap_kb = 100;
	s.heap_min_kb = 90;
	s.cpu_mhz = 160;
	return s;
}

static void test_sizes(void)
{
	CHECK(sizeof(bb_snap_t) == 24);
	CHECK(sizeof(bb_event_t) == 8);
	CHECK(sizeof(bb_record_t) == 368); /* the bb.record payload of the contract */
	CHECK(sizeof(bb_slot_t) == 384);
	CHECK(sizeof(bb_ring_t) == 28 + BB_RING * 384);
}

static void test_gnss_silent_and_back(void)
{
	bb_detect_t d = { 0 };
	bb_event_t ev[8];
	bb_snap_t s = snap(10);
	CHECK(bb_detect(&d, &s, ev, 8) == 0); /* never seen: not silent */
	s.gnss_age_s = 4;
	CHECK(bb_detect(&d, &s, ev, 8) == 0);
	s.gnss_age_s = 5;
	CHECK(bb_detect(&d, &s, ev, 8) == 1 && ev[0].code == BB_EV_GNSS_SILENT && ev[0].b == 5);
	s.gnss_age_s = 9;
	CHECK(bb_detect(&d, &s, ev, 8) == 0); /* once */
	s.gnss_age_s = 2;
	CHECK(bb_detect(&d, &s, ev, 8) == 0); /* hysteresis */
	s.gnss_age_s = 0;
	CHECK(bb_detect(&d, &s, ev, 8) == 1 && ev[0].code == BB_EV_GNSS_BACK);
	/* off on purpose (safe mode): no verdict */
	s.flags = BB_F_GNSS_OFF;
	s.gnss_age_s = 60;
	CHECK(bb_detect(&d, &s, ev, 8) == 0);
}

static void test_imu_silent_and_back(void)
{
	bb_detect_t d = { 0 };
	bb_event_t ev[8];
	bb_snap_t s = snap(3);
	s.imu_age_s = 1;
	CHECK(bb_detect(&d, &s, ev, 8) == 0);
	s.imu_age_s = 2;
	CHECK(bb_detect(&d, &s, ev, 8) == 1 && ev[0].code == BB_EV_IMU_SILENT);
	s.imu_age_s = 0;
	CHECK(bb_detect(&d, &s, ev, 8) == 1 && ev[0].code == BB_EV_IMU_BACK);
}

static void test_temperature_levels(void)
{
	bb_detect_t d = { 0 };
	bb_event_t ev[8];
	bb_snap_t s = snap(100);
	s.temp_c10 = 495;
	CHECK(bb_detect(&d, &s, ev, 8) == 0);
	s.temp_c10 = 712; /* straight past 50, 60 and 70 */
	int n = bb_detect(&d, &s, ev, 8);
	CHECK(n == 3);
	CHECK(ev[0].code == BB_EV_TEMP_UP && ev[0].a == 50 && ev[0].b == 712);
	CHECK(ev[2].code == BB_EV_TEMP_UP && ev[2].a == 70);
	CHECK(d.temp_level == 3);
	s.temp_c10 = 675; /* below 70 but within 3 °C */
	CHECK(bb_detect(&d, &s, ev, 8) == 0);
	s.temp_c10 = 669;
	n = bb_detect(&d, &s, ev, 8);
	CHECK(n == 1 && ev[0].code == BB_EV_TEMP_DOWN && ev[0].a == 70);
	s.temp_c10 = 900; /* 70 again, then 80; no level above 80 */
	n = bb_detect(&d, &s, ev, 8);
	CHECK(n == 2 && ev[1].a == 80 && d.temp_level == BB_TEMP_LEVELS);
	s.temp_c10 = BB_TEMP_NONE; /* a missing reading changes nothing */
	CHECK(bb_detect(&d, &s, ev, 8) == 0 && d.temp_level == BB_TEMP_LEVELS);
	/* max limits the output, the state still moves */
	bb_detect_t d2 = { 0 };
	s.temp_c10 = 850;
	CHECK(bb_detect(&d2, &s, ev, 1) == 1 && d2.temp_level == 4);
}

static void test_heap(void)
{
	bb_detect_t d = { 0 };
	bb_event_t ev[8];
	bb_snap_t s = snap(1);
	s.heap_kb = 15;
	CHECK(bb_detect(&d, &s, ev, 8) == 1 && ev[0].code == BB_EV_HEAP_LOW && ev[0].b == 15);
	s.heap_kb = 20;
	CHECK(bb_detect(&d, &s, ev, 8) == 0);
	s.heap_kb = 24;
	CHECK(bb_detect(&d, &s, ev, 8) == 1 && ev[0].code == BB_EV_HEAP_OK);
}

static void test_names(void)
{
	CHECK(!strcmp(bb_reason_name(9), "BROWNOUT"));
	CHECK(!strcmp(bb_reason_name(6), "TASK_WDT"));
	CHECK(!strcmp(bb_reason_name(15), "CPU_LOCKUP"));
	CHECK(!strcmp(bb_reason_name(200), "?"));
	CHECK(!strcmp(bb_exception_name(3), "ABORT"));
	CHECK(!strcmp(bb_event_name(BB_EV_STA_LEAVE), "STA_LEAVE"));
	CHECK(!strcmp(bb_event_name(BB_EV_COUNT), "?"));
}

static bb_record_t crash_record(void)
{
	bb_record_t r;
	memset(&r, 0, sizeof r);
	r.seq = 7;
	r.boot = 41;
	r.reason = 6; /* TASK_WDT */
	r.source = BB_SRC_RTC;
	strcpy(r.elf, "0123456789abcdef");
	r.last = snap(11523);
	r.last.utc = 1796400131; /* 2026-12-04 16:02:11 UTC */
	r.last.temp_c10 = 785;
	r.last.gnss_age_s = 0;
	r.last.imu_age_s = 0;
	r.last.stations = 1;
	r.last.rssi = -61;
	r.last.clients = 1;
	r.temp_max_c10 = 790;
	r.crash.valid = 1;
	r.crash.exception = BB_EXC_ABORT;
	r.crash.pc = 0x400d1234;
	r.crash.bt[0] = 0x400d1234;
	r.crash.bt[1] = 0x400d5678;
	strcpy(r.crash.detail, "say \"hi\"\n\\");
	strcpy(r.crash.task, "gnss_uart");
	r.crash.wdt_uptime_s = 11522;
	strcpy(r.crash.wdt, "gnss_uart (CPU 0)");
	r.n_events = 2;
	r.ev[0] = (bb_event_t){ 11000, BB_EV_TEMP_UP, 70, 701 };
	r.ev[1] = (bb_event_t){ 11500, BB_EV_STA_LEAVE, 1, 200 };
	return r;
}

static void test_summary(void)
{
	bb_record_t r = crash_record();
	char buf[1024];
	const size_t n = bb_summary(buf, sizeof buf, &r);
	CHECK(n == strlen(buf));
	CHECK(strstr(buf, "boot 41 ended: TASK_WDT"));
	CHECK(strstr(buf, "after 3h12m03s"));
	CHECK(strstr(buf, "2026-12-04 16:02:11 UTC"));
	CHECK(strstr(buf, "IMU 78.5 C (max 79.0)"));
	CHECK(strstr(buf, "1 station -61 dBm"));
	CHECK(strstr(buf, "crash: ABORT"));
	CHECK(strstr(buf, "at 0x400d1234 in task gnss_uart"));
	CHECK(strstr(buf, "backtrace 0x400d1234 0x400d5678;"));
	CHECK(strstr(buf, "task watchdog at 11522 s: gnss_uart (CPU 0)"));
	CHECK(strstr(buf, "11000 s TEMP_UP 70 C (70.1)"));
	CHECK(strstr(buf, "11500 s STA_LEAVE aid 1 reason 200"));

	/* cut short, still terminated */
	char small[40];
	const size_t k = bb_summary(small, sizeof small, &r);
	CHECK(k == sizeof small - 1 && small[k] == '\0');
	CHECK(bb_summary(small, 1, &r) == 0 && small[0] == '\0');
	CHECK(bb_summary(small, 0, &r) == 0);

	/* power cut with no checkpoint */
	bb_record_t none;
	memset(&none, 0, sizeof none);
	none.boot = 3;
	none.reason = 1;
	bb_summary(buf, sizeof buf, &none);
	CHECK(!strcmp(buf, "boot 3 ended: POWERON (power was cut (or first power-on)); nothing recorded about it"));

	/* negative temperature */
	r.last.temp_c10 = -5;
	r.temp_max_c10 = BB_TEMP_NONE;
	bb_summary(buf, sizeof buf, &r);
	CHECK(strstr(buf, "IMU -0.5 C,"));
}

/* Enough of a JSON check for this output: quotes balance outside strings, brackets nest. */
static int json_ok(const char *s)
{
	int depth = 0;
	bool in_str = false;
	for (; *s; s++) {
		if (in_str) {
			if (*s == '\\') {
				if (!s[1]) {
					return 0;
				}
				s++;
			} else if (*s == '"') {
				in_str = false;
			} else if ((unsigned char)*s < 0x20) {
				return 0;
			}
		} else if (*s == '"') {
			in_str = true;
		} else if (*s == '{' || *s == '[') {
			depth++;
		} else if (*s == '}' || *s == ']') {
			if (--depth < 0) {
				return 0;
			}
		}
	}
	return depth == 0 && !in_str;
}

static void test_json(void)
{
	bb_record_t r = crash_record();
	char buf[2048];
	bb_json_record(buf, sizeof buf, &r);
	CHECK(json_ok(buf));
	CHECK(strstr(buf, "\"ended_by\":\"TASK_WDT\""));
	CHECK(strstr(buf, "\"utc\":\"2026-12-04T16:02:11Z\""));
	CHECK(strstr(buf, "\"temp_c\":78.5"));
	CHECK(strstr(buf, "\"detail\":\"say \\\"hi\\\"\\u000a\\\\\""));
	CHECK(strstr(buf, "\"backtrace\":[\"0x400d1234\",\"0x400d5678\"],\"wdt_uptime_s\":11522"));
	CHECK(strstr(buf, "{\"uptime_s\":11500,\"event\":\"STA_LEAVE\",\"a\":1,\"b\":200}"));

	/* no crash, no events, unknown values */
	bb_record_t q;
	memset(&q, 0, sizeof q);
	q.reason = 9;
	q.source = BB_SRC_CHECKPOINT;
	q.last = snap(70);
	q.last.flags = BB_F_GNSS_OFF | BB_F_IMU_OFF | BB_F_NO_WIFI;
	q.temp_max_c10 = BB_TEMP_NONE;
	bb_json_record(buf, sizeof buf, &q);
	CHECK(json_ok(buf));
	CHECK(strstr(buf, "\"utc\":null,\"temp_c\":null"));
	CHECK(strstr(buf, "\"gnss_age_s\":null,\"imu_age_s\":null,\"stations\":null"));
	CHECK(strstr(buf, "\"safe_mode\":\"gnss+imu\""));
	CHECK(!strstr(buf, "crash"));
	CHECK(strstr(buf, "\"events\":[]}"));

	/* a field with no NUL stops at its size */
	memset(r.crash.task, 'x', sizeof r.crash.task);
	bb_json_record(buf, sizeof buf, &r);
	CHECK(json_ok(buf));
	CHECK(strstr(buf, "\"task\":\"xxxxxxxxxxxxxxxx\""));

	/* cut short: terminated, never past the buffer */
	char small[64];
	memset(small, 'Z', sizeof small);
	const size_t k = bb_json_record(small, 50, &r);
	CHECK(k == 49 && small[49] == '\0' && small[50] == 'Z');
}

/* The RTC ring: power-on garbage, newest first, revisions, kept flags, drops, damage. */
static void test_ring(void)
{
	static bb_ring_t g;
	memset(&g, 0x5a, sizeof g); /* what a power-on leaves */
	CHECK(!bb_ring_open(&g));
	CHECK(g.hdr.count == 0 && g.hdr.boot == 0 && bb_ring_get(&g, 0) == NULL && bb_ring_pending(&g) == 0);
	CHECK(bb_ring_new_boot(&g) == 1);
	CHECK(bb_ring_open(&g)); /* a reset that keeps RTC memory: same ring */
	CHECK(g.hdr.boot == 1);

	/* six boots end: the ring keeps the last four, newest first */
	for (uint32_t b = 1; b <= 6; b++) {
		bb_record_t r;
		memset(&r, 0, sizeof r);
		r.boot = b;
		r.reason = 3;
		const bb_slot_t *s = bb_ring_push(&g, &r);
		CHECK(s->rev == b && s->rec.seq == b && !s->kept && r.seq == b);
		if (b == 2) {
			CHECK(bb_ring_ack(&g, 2)); /* the tablet kept boot 2 before it was pushed out */
		}
		CHECK(bb_ring_new_boot(&g) == b + 1);
	}
	CHECK(g.hdr.count == BB_RING);
	CHECK(g.hdr.dropped == 1); /* boot 1 went unkept; boot 2 had been kept */
	for (unsigned i = 0; i < BB_RING; i++) {
		const bb_slot_t *s = bb_ring_get(&g, i);
		CHECK(s && s->rec.boot == 6 - i && s->rev == 6 - i);
	}
	CHECK(bb_ring_get(&g, BB_RING) == NULL);
	CHECK(bb_ring_pending(&g) == 4);

	/* acks: a known revision once, an old or unknown one is ignored */
	CHECK(bb_ring_ack(&g, 5));
	CHECK(bb_ring_ack(&g, 5)); /* a repeated ack is harmless */
	CHECK(!bb_ring_ack(&g, 1));
	CHECK(!bb_ring_ack(&g, 0));
	CHECK(bb_ring_pending(&g) == 3 && bb_ring_get(&g, 1)->kept);
	/* a kept record pushed out is not a drop */
	bb_record_t r7;
	memset(&r7, 0, sizeof r7);
	CHECK(bb_ring_ack(&g, 3));
	bb_ring_push(&g, &r7);
	CHECK(g.hdr.dropped == 1 && bb_ring_get(&g, 0)->rev == 7);

	/* JSON of a ring record carries rev and kept */
	char buf[2048];
	bb_json_slot(buf, sizeof buf, bb_ring_get(&g, 2));
	CHECK(json_ok(buf));
	CHECK(strstr(buf, "\"rev\":5,\"kept\":true}"));
	bb_json_slot(buf, sizeof buf, bb_ring_get(&g, 0));
	CHECK(json_ok(buf) && strstr(buf, "\"source\":\"none\",\"rev\":7,\"kept\":false}"));

	/* a damaged record is skipped, the rest stay */
	((uint8_t *)&g.slot[(g.hdr.head + BB_RING - 2) % BB_RING].rec)[10] ^= 1;
	CHECK(bb_ring_get(&g, 1) == NULL && bb_ring_get(&g, 0) && bb_ring_get(&g, 2));
	CHECK(bb_ring_open(&g));
	/* a damaged header empties the ring */
	g.hdr.dropped ^= 0x100;
	CHECK(!bb_ring_open(&g) && g.hdr.count == 0 && g.hdr.dropped == 0);
}

static void test_event_text(void)
{
	char buf[64];
	const bb_event_t e = { 12, BB_EV_GNSS_SILENT, 0, 5 };
	bb_event_text(buf, sizeof buf, &e);
	CHECK(!strcmp(buf, "12 s GNSS_SILENT 5 s"));
}

int main(void)
{
	test_sizes();
	test_gnss_silent_and_back();
	test_imu_silent_and_back();
	test_temperature_levels();
	test_heap();
	test_names();
	test_summary();
	test_json();
	test_event_text();
	test_ring();
	if (s_fail) {
		fprintf(stderr, "blackbox_host_test: %d failed\n", s_fail);
		return 1;
	}
	printf("blackbox_host_test: all passed\n");
	return 0;
}
