/*
 * Host test for components/keep/keep_core.c (GET/POST /keep text, the item table, wants, restore)
 * with the real event log (bb_core.c) and the real imu.mount payload check (mount_payload.c).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bb_core.h"
#include "bb_events.h"
#include "keep_core.h"
#include "mount_payload.h"
#include "rtc_seal.h"

static int s_fail;
#define CHECK(c)                                                                  \
	do {                                                                      \
		if (!(c)) {                                                       \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
			s_fail++;                                                 \
		}                                                                 \
	} while (0)

#define MAC "94:51:dc:2d:17:b4"
#define BOOT 0x5f3a9c21u
#define ID "mac=" MAC "\nboot=5f3a9c21\n"

/* --- the antenna under test: keep state, event log, and an owner of imu.mount like gnss_fusion.c --- */

static keep_state_t s_st;
static bb_log_t s_log;
static struct {
	bool known, restored;
	float rows[9];
	int calls;
} s_mount;

static uint32_t token(void)
{
	return BOOT;
}

static bool restore(keep_kind_t kind, const uint8_t *data, size_t len, void *ctx)
{
	(void)ctx;
	s_mount.calls++;
	float rows[9];
	if (kind != KEEP_IMU_MOUNT || !mount_payload_decode(data, len, rows) || s_mount.known) {
		return false; /* bad payload: nothing to restore; a learned mount wins */
	}
	s_mount.known = s_mount.restored = true;
	memcpy(s_mount.rows, rows, sizeof rows);
	return true;
}

static void events_ack(uint32_t seq, void *ctx)
{
	(void)ctx;
	bb_log_ack(&s_log, seq);
}

static const keep_ops_t OPS = { .restore = restore, .events_ack = events_ack };

static keep_req_t s_req;
static char s_why[96];

/* As keep.c: check every line, apply only then. */
static int post(const char *body)
{
	const int code = kc_parse(body, strlen(body), MAC, BOOT, &s_req, s_why, sizeof s_why);
	if (code == 200) {
		kc_apply(&s_st, &s_req, &OPS);
	}
	return code;
}

static char s_body[KEEP_BODY_MAX + 1];
static const char *get(uint64_t now_s)
{
	CHECK(kc_format(s_body, sizeof s_body, &s_st, &s_log, MAC, now_s) > 0);
	return s_body;
}

static void power_on(void)
{
	uint64_t now;
	memset(&s_log, 0x5A, sizeof s_log);
	memset(&s_st, 0x5A, sizeof s_st);
	bb_log_open(&s_log, 1 /* POWERON */, 0, token, &now);
	CHECK(!kc_open(&s_st, s_log.boot));
	kc_want(&s_st, KEEP_IMU_MOUNT); /* keep_register in a fusion build */
	memset(&s_mount, 0, sizeof s_mount);
}

static const float ROWS[9] = { 0.6f, 0.8f, 0, -0.8f, 0.6f, 0, 0, 0, 1 }; /* yaw 53.13 deg */

static void mount_hex(char *out, const float rows[9])
{
	uint8_t p[MOUNT_PAYLOAD_LEN];
	mount_payload_encode(rows, p);
	for (int i = 0; i < MOUNT_PAYLOAD_LEN; i++) {
		sprintf(out + 2 * i, "%02x", p[i]);
	}
}

/* --- tests --- */

static void test_mount_payload(void)
{
	uint8_t p[MOUNT_PAYLOAD_LEN];
	float r[9];
	mount_payload_encode(ROWS, p);
	CHECK(p[0] == 1 && MOUNT_PAYLOAD_LEN == 37);
	CHECK(p[1] == 0x9a && p[2] == 0x99 && p[3] == 0x19 && p[4] == 0x3f); /* 0.6f little-endian */
	CHECK(mount_payload_decode(p, sizeof p, r) && !memcmp(r, ROWS, sizeof r));
	CHECK(!mount_payload_decode(p, 36, r) && !mount_payload_decode(p, 38, r) && !mount_payload_decode(NULL, 37, r));
	uint8_t q[MOUNT_PAYLOAD_LEN];
	memcpy(q, p, sizeof q);
	q[0] = 2; /* version */
	CHECK(!mount_payload_decode(q, sizeof q, r));
	const float nan_rows[9] = { NAN, 0, 0, 0, 1, 0, 0, 0, 1 };
	mount_payload_encode(nan_rows, q);
	CHECK(!mount_payload_decode(q, sizeof q, r));
	const float long_row[9] = { 1.01f, 0, 0, 0, 1, 0, 0, 0, 1 };
	mount_payload_encode(long_row, q);
	CHECK(!mount_payload_decode(q, sizeof q, r));
	const float skew[9] = { 1, 0, 0, 0.1f, 0.995f, 0, 0, 0, 1 };
	mount_payload_encode(skew, q);
	CHECK(!mount_payload_decode(q, sizeof q, r));
	const float left_handed[9] = { 1, 0, 0, 0, -1, 0, 0, 0, 1 };
	mount_payload_encode(left_handed, q);
	CHECK(!mount_payload_decode(q, sizeof q, r));
}

static void test_get_shapes(void)
{
	power_on();
	CHECK(!strcmp(get(8125), ID "now=8125\nwant=imu.mount\n"));
	CHECK(!strcmp(get(65536 + 7), ID "now=7\nwant=imu.mount\n")); /* mod 65536 */
	CHECK(kc_pending(&s_st, bb_log_count(&s_log)) == 0);
	bb_log_push(&s_log, 0, 0, BB_EV_BOOT_POWER_ON);
	bb_log_push(&s_log, 5000000, 0, BB_EV_TABLET_JOINED);
	CHECK(!strcmp(get(9), ID "now=9\nwant=imu.mount\nitem=bb.events 2 0101000000000001050011\n"));
	CHECK(kc_pending(&s_st, bb_log_count(&s_log)) == 1);
	CHECK(kc_format(s_body, 40, &s_st, &s_log, MAC, 9) == 0 && s_body[0] == '\0'); /* does not fit: nothing */
	CHECK(!strcmp(keep_kind_name(KEEP_IMU_MOUNT), "imu.mount") && !strcmp(keep_kind_name(KEEP_BB_EVENTS), "bb.events"));
}

/* After a power-on imu.mount is wanted and never offered while wanted; done=restore closes the want. */
static void test_restore_gating(void)
{
	char hex[2 * MOUNT_PAYLOAD_LEN + 1], body[512];
	mount_hex(hex, ROWS);

	/* 1. the tablet has a mount: put + done=restore */
	power_on();
	snprintf(body, sizeof body, ID "put=imu.mount %s\ndone=restore\n", hex);
	CHECK(post(body) == 200 && s_mount.calls == 1 && s_mount.restored && !memcmp(s_mount.rows, ROWS, sizeof ROWS));
	CHECK(s_st.want == 0 && !strcmp(get(1), ID "now=1\n"));
	CHECK(post(body) == 200 && s_mount.calls == 1); /* not wanted any more: a put is ignored */

	/* 2. the tablet has nothing: done=restore alone; defaults stay */
	power_on();
	CHECK(post(ID "done=restore\n") == 200 && s_st.want == 0 && s_mount.calls == 0 && !s_mount.known);

	/* 3. a bad payload is "nothing to restore", not an error */
	power_on();
	const float bad[9] = { 2, 0, 0, 0, 1, 0, 0, 0, 1 };
	mount_hex(hex, bad);
	snprintf(body, sizeof body, ID "put=imu.mount %s\ndone=restore\n", hex);
	CHECK(post(body) == 200 && s_mount.calls == 1 && !s_mount.known && s_st.want == 0);
	CHECK(post(ID "put=imu.mount 01\n") == 200); /* well-formed hex, wrong size: also just ignored */
	power_on();
	CHECK(post(ID "put=imu.mount -\n") == 200 && s_mount.calls == 0 && s_st.want == 1); /* "-": nothing */

	/* 4. a put without done=restore keeps the want open */
	power_on();
	mount_hex(hex, ROWS);
	snprintf(body, sizeof body, ID "put=imu.mount %s\n", hex);
	CHECK(post(body) == 200 && s_mount.restored && s_st.want == 1);
	CHECK(post(ID "done=restore\n") == 200 && s_st.want == 0);

	/* 5. a mount learned before the restore wins, and is offered once the want is closed */
	power_on();
	s_mount.known = true; /* converged here */
	uint8_t learned[MOUNT_PAYLOAD_LEN];
	mount_payload_encode(ROWS, learned);
	CHECK(kc_offer(&s_st, KEEP_IMU_MOUNT, learned, sizeof learned) && s_st.slot[KEEP_IMU_MOUNT].rev == 1);
	CHECK(!strcmp(get(2), ID "now=2\nwant=imu.mount\n")); /* hidden while wanted */
	CHECK(kc_pending(&s_st, 0) == 0);
	const float other[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
	mount_hex(hex, other);
	snprintf(body, sizeof body, ID "put=imu.mount %s\ndone=restore\n", hex);
	CHECK(post(body) == 200 && s_mount.calls == 1 && !s_mount.restored);
	mount_hex(hex, ROWS);
	char want[256];
	snprintf(want, sizeof want, ID "now=3\nitem=imu.mount 1 %s\n", hex);
	CHECK(!strcmp(get(3), want) && kc_pending(&s_st, 0) == 1);

	/* 6. learned then dropped before the restore: the forget is pending; a restore taken clears it */
	power_on();
	CHECK(kc_offer(&s_st, KEEP_IMU_MOUNT, NULL, 0) && s_st.slot[KEEP_IMU_MOUNT].forget);
	snprintf(body, sizeof body, ID "put=imu.mount %s\ndone=restore\n", hex);
	CHECK(post(body) == 200 && s_mount.restored && s_st.slot[KEEP_IMU_MOUNT].rev == 0);
	CHECK(!strcmp(get(4), ID "now=4\n")); /* no "-" that would delete what the tablet just gave */

	/* 7. a re-learn before the restore closes the want: "-" shown at once, the old mount not restored */
	power_on();
	kc_unwant(&s_st, KEEP_IMU_MOUNT);
	CHECK(kc_offer(&s_st, KEEP_IMU_MOUNT, NULL, 0) && s_st.want == 0);
	CHECK(!strcmp(get(5), ID "now=5\nitem=imu.mount 1 -\n") && kc_pending(&s_st, 0) == 1);
	snprintf(body, sizeof body, ID "put=imu.mount %s\ndone=restore\n", hex);
	CHECK(post(body) == 200 && s_mount.calls == 0 && !s_mount.restored);
	CHECK(post(ID "ack=imu.mount 1\n") == 200 && kc_pending(&s_st, 0) == 0);
}

/* For a replace kind only the newest revision is offered; an ack drops it only if rev matches. */
static void test_ack_matching_and_coalescing(void)
{
	power_on();
	CHECK(post(ID "done=restore\n") == 200);
	uint8_t p[MOUNT_PAYLOAD_LEN];
	mount_payload_encode(ROWS, p);
	CHECK(kc_offer(&s_st, KEEP_IMU_MOUNT, p, sizeof p));      /* rev 1: the mount */
	CHECK(kc_offer(&s_st, KEEP_IMU_MOUNT, NULL, 0));          /* rev 2: dropped before the tablet kept it */
	CHECK(!strcmp(get(5), ID "now=5\nitem=imu.mount 2 -\n")); /* only the newest */
	CHECK(kc_pending(&s_st, 0) == 1);
	CHECK(post(ID "ack=imu.mount 1\n") == 200 && s_st.slot[KEEP_IMU_MOUNT].rev == 2); /* stale: ignored */
	CHECK(post(ID "ack=imu.mount 3\n") == 200 && s_st.slot[KEEP_IMU_MOUNT].rev == 2); /* unknown: ignored */
	CHECK(post(ID "ack=imu.mount 2\n") == 200 && s_st.slot[KEEP_IMU_MOUNT].rev == 0);
	CHECK(!strcmp(get(5), ID "now=5\n") && kc_pending(&s_st, 0) == 0);
	CHECK(post(ID "ack=imu.mount 2\n") == 200); /* repeated: harmless */
	CHECK(kc_offer(&s_st, KEEP_IMU_MOUNT, p, sizeof p) && s_st.slot[KEEP_IMU_MOUNT].rev == 3); /* revs grow */
	CHECK(!kc_offer(&s_st, KEEP_BB_EVENTS, p, sizeof p));           /* not a replace kind */
	uint8_t big[KEEP_SLOT_MAX + 1] = { 0 };
	CHECK(!kc_offer(&s_st, KEEP_IMU_MOUNT, big, sizeof big) && s_st.slot[KEEP_IMU_MOUNT].rev == 3);
	/* unknown kinds are the tablet's business: an ack or put of one is ignored */
	CHECK(post(ID "ack=foo.bar 1\nput=foo.bar 00ff\n") == 200 && s_st.slot[KEEP_IMU_MOUNT].rev == 3);
}

static void test_bb_events_partial_ack(void)
{
	power_on();
	CHECK(post(ID "done=restore\n") == 200);
	for (int i = 0; i < 5; i++) {
		bb_log_push(&s_log, (uint64_t)i * 1000000, 0, BB_EV_TABLET_JOINED);
	}
	CHECK(strstr(get(10), "item=bb.events 5 0101000000"));
	bb_log_push(&s_log, 10000000, 0, BB_EV_TABLET_LEFT); /* after the GET */
	CHECK(post(ID "ack=bb.events 5\n") == 200 && bb_log_count(&s_log) == 1);
	CHECK(strstr(get(11), "item=bb.events 6 01060000000a0012\n")); /* event 6 only: t=10, code 18 */
	CHECK(post(ID "ack=bb.events 5\n") == 200 && bb_log_count(&s_log) == 1); /* repeated */
	CHECK(post(ID "ack=bb.events 2\n") == 200 && bb_log_count(&s_log) == 1); /* older */
	CHECK(post(ID "ack=bb.events 9\n") == 200 && bb_log_count(&s_log) == 1); /* not given out yet */
	CHECK(post(ID "ack=bb.events 6\n") == 200 && bb_log_count(&s_log) == 0);
	CHECK(!strcmp(get(12), ID "now=12\n"));
	/* overflow: the ring keeps 64 and counts the rest in keep_dropped */
	for (int i = 0; i < 70; i++) {
		bb_log_push(&s_log, 0, 0, BB_EV_HEAP_LOW);
	}
	CHECK(bb_log_count(&s_log) == 64 && s_log.dropped == 6);
	char line[64];
	snprintf(line, sizeof line, "item=bb.events %u 01%02x000000", (unsigned)(s_log.next - 1), (unsigned)s_log.first);
	CHECK(strstr(get(13), line));
}

static void test_412_identity(void)
{
	power_on();
	const uint32_t want = s_st.want;
	CHECK(post("mac=94:51:dc:2d:17:b5\nboot=5f3a9c21\ndone=restore\n") == 412); /* the AP MAC, not ours */
	CHECK(post("mac=" MAC "\nboot=5f3a9c22\ndone=restore\n") == 412);         /* before a power-on */
	CHECK(post("boot=5f3a9c21\nmac=" MAC "\ndone=restore\n") == 412);         /* order */
	CHECK(post("done=restore\n") == 412);
	CHECK(post("mac=" MAC "\n") == 412);
	CHECK(post("") == 412);
	CHECK(post("mac=" MAC "\nboot=5f3a9c2\n") == 412);   /* 7 digits */
	CHECK(post("mac=" MAC "\nboot=5f3a9c21x\n") == 412); /* 9 characters */
	CHECK(post("mac=" MAC " \nboot=5f3a9c21\n") == 412);
	/* 412 wins over a bad line: the POST was meant for another antenna */
	CHECK(post("mac=94:51:dc:2d:17:b5\nboot=5f3a9c21\nnonsense\n") == 412);
	CHECK(s_st.want == want && s_mount.calls == 0); /* nothing applied */
	CHECK(post("mac=94:51:DC:2D:17:B4\r\nboot=5F3A9C21\r\n\r\n") == 200); /* case ignored, CRLF */
}

static void test_400_atomic_and_limits(void)
{
	power_on();
	for (int i = 0; i < 3; i++) {
		bb_log_push(&s_log, 0, 0, BB_EV_GNSS_SILENT);
	}
	char hex[2 * MOUNT_PAYLOAD_LEN + 1], body[8192];
	mount_hex(hex, ROWS);
	const keep_state_t before = s_st;
	const bb_log_t log_before = s_log;
	/* good lines first, one bad line last: nothing at all applied */
	const char *bad[] = {
		"nonsense",
		"ack=bb.events",
		"ack=bb.events 0",
		"ack=bb.events 4294967296",
		"ack=bb.events  3",
		"ack=bb.events 3 ",
		"ack=bb.events -3",
		"ack=bb.events 0x3",
		"ack=BB.events 3",
		"ack=imu.mount\t1",
		"put=imu.mount",
		"put=imu.mount 0",
		"put=imu.mount 0g",
		"put=imu.mount ",
		"done=yes",
		"done=",
		"mac=" MAC,
		"boot=5f3a9c21",
		"want=imu.mount",
		"item=bb.events 3 00",
		"ack=abcdefghijklmnopqrstuvwxyz012345 1", /* kind of 32 characters */
		"ack=bb.events 3\x01",
	};
	for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		snprintf(body, sizeof body, ID "ack=bb.events 3\nput=imu.mount %s\ndone=restore\n%s\n", hex, bad[i]);
		if (post(body) != 400) {
			fprintf(stderr, "  not refused: %s\n", bad[i]);
			s_fail++;
		}
	}
	CHECK(!memcmp(&s_st, &before, sizeof before) && !memcmp(&s_log, &log_before, sizeof log_before));
	CHECK(s_mount.calls == 0);
	char hi[] = ID "ack=bb.events 3\n\xc3\xa9\n";
	CHECK(post(hi) == 400);

	/* kind names up to 31 characters, revisions up to 4294967295, payloads up to 512 bytes */
	CHECK(post(ID "ack=abcdefghijklmnopqrstuvwxyz01234 4294967295\n") == 200);
	char *p = body + snprintf(body, sizeof body, ID "put=x.y ");
	for (int i = 0; i < 512; i++) {
		p += sprintf(p, "%02X", i & 0xff);
	}
	strcpy(p, "\n");
	CHECK(post(body) == 200 && s_req.n_put == 1 && s_req.put[0].len == 512 && s_req.put[0].kind == -1);
	CHECK(s_req.data[s_req.put[0].off + 255] == 0xff);
	p = body + snprintf(body, sizeof body, ID "put=x.y ");
	for (int i = 0; i < 513; i++) {
		p += sprintf(p, "00");
	}
	strcpy(p, "\n");
	CHECK(post(body) == 400); /* 513 bytes */

	/* line counts: 16 acks and 8 puts at most */
	p = body + snprintf(body, sizeof body, ID);
	for (int i = 0; i < KEEP_ACKS_MAX; i++) {
		p += sprintf(p, "ack=bb.events %d\n", i + 1);
	}
	CHECK(post(body) == 200 && s_req.n_ack == KEEP_ACKS_MAX);
	strcpy(p, "ack=bb.events 99\n");
	CHECK(post(body) == 400);
	p = body + snprintf(body, sizeof body, ID);
	for (int i = 0; i < KEEP_ITEMS_MAX; i++) {
		p += sprintf(p, "put=k%d 00\n", i);
	}
	CHECK(post(body) == 200 && s_req.n_put == KEEP_ITEMS_MAX);
	strcpy(p, "put=k9 00\n");
	CHECK(post(body) == 400);

	/* body at most 4096 bytes */
	memset(body, 0, sizeof body);
	p = body + snprintf(body, sizeof body, ID);
	while (p - body < KEEP_BODY_MAX - 1) {
		*p++ = '\n';
	}
	*p++ = '\n';
	CHECK(strlen(body) == KEEP_BODY_MAX && post(body) == 200);
	*p++ = '\n';
	CHECK(strlen(body) == KEEP_BODY_MAX + 1 && post(body) == 400);
}

static void test_get_limits(void)
{
	/* the biggest GET this firmware can build fits 4096 bytes and 8 items */
	power_on();
	uint8_t p[MOUNT_PAYLOAD_LEN];
	mount_payload_encode(ROWS, p);
	CHECK(post(ID "done=restore\n") == 200);
	for (int i = 0; i < 100; i++) {
		bb_log_push(&s_log, 0, 0, BB_EV_IMU_SILENT);
	}
	for (int i = 0; i < 1000; i++) {
		kc_offer(&s_st, KEEP_IMU_MOUNT, p, sizeof p);
	}
	const size_t n = kc_format(s_body, sizeof s_body, &s_st, &s_log, MAC, 65535);
	CHECK(n > 0 && n <= KEEP_BODY_MAX);
	unsigned items = 0;
	for (const char *q = s_body; (q = strstr(q, "item=")); q++) {
		items++;
	}
	CHECK(items == 2 && items <= KEEP_ITEMS_MAX && kc_pending(&s_st, bb_log_count(&s_log)) == 2);
	const char *ev = strstr(s_body, "item=bb.events ");
	CHECK(ev && strcspn(strchr(ev + 15, ' ') + 1, "\n") == 2 * BB_PAYLOAD_MAX); /* the full ring */
}

static void test_rtc_seal_damage(void)
{
	power_on();
	CHECK(post(ID "done=restore\n") == 200);
	uint8_t p[MOUNT_PAYLOAD_LEN];
	mount_payload_encode(ROWS, p);
	kc_offer(&s_st, KEEP_IMU_MOUNT, p, sizeof p);
	const keep_state_t good = s_st;
	CHECK(kc_open(&s_st, BOOT)); /* a reset in the same power cycle: kept */
	CHECK(!memcmp(&s_st, &good, sizeof good));
	for (size_t i = 0; i < sizeof good; i += 5) {
		keep_state_t d = good;
		((uint8_t *)&d)[i] ^= 0x01;
		CHECK(!kc_open(&d, BOOT)); /* damaged: starts empty */
		CHECK(d.want == 0 && d.slot[0].rev == 0 && d.boot == BOOT && kc_open(&d, BOOT));
	}
	keep_state_t other = good;
	CHECK(!kc_open(&other, BOOT + 1)); /* another boot token (a power-on in between): empty */
	CHECK(other.slot[0].rev == 0 && other.boot == BOOT + 1);
	/* sealed but impossible contents are refused too */
	keep_state_t odd = good;
	odd.slot[0].len = KEEP_SLOT_MAX + 1;
	rtc_seal(&odd, sizeof odd, KEEP_MAGIC);
	CHECK(!kc_open(&odd, BOOT));
	odd = good;
	odd.want = 1u << KEEP_KINDS;
	rtc_seal(&odd, sizeof odd, KEEP_MAGIC);
	CHECK(!kc_open(&odd, BOOT));
}

int main(void)
{
	test_mount_payload();
	test_get_shapes();
	test_restore_gating();
	test_ack_matching_and_coalescing();
	test_bb_events_partial_ack();
	test_412_identity();
	test_400_atomic_and_limits();
	test_get_limits();
	test_rtc_seal_damage();
	if (s_fail) {
		fprintf(stderr, "keep: %d check(s) failed\n", s_fail);
		return 1;
	}
	puts("keep: GET/POST text, restore gating, ack matching and coalescing, bb.events partial ack, 412, 400 "
	     "atomicity, size limits, RTC damage, mount payload passed");
	return 0;
}
