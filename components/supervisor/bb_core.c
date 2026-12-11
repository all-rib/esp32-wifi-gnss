/* Black box, the part without ESP-IDF: see bb_core.h. */
#include "bb_core.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "rtc_seal.h"

RTC_SEAL_LAYOUT(bb_slot_t);
RTC_SEAL_LAYOUT(bb_ring_hdr_t);
_Static_assert(sizeof(bb_record_t) == 368, "bb_record_t is the bb.record payload (contract)");
_Static_assert(sizeof(bb_slot_t) == 384 && sizeof(bb_ring_hdr_t) == 28, "no padding in the RTC ring");

/* --- bounded writer --- */

typedef struct {
	char *buf;
	size_t cap;
	size_t n;
} out_t;

static out_t out_start(char *buf, size_t cap)
{
	if (cap > 0) {
		buf[0] = '\0';
	}
	return (out_t){ buf, cap, 0 };
}

static void put(out_t *o, const char *fmt, ...)
{
	if (o->cap == 0 || o->n >= o->cap - 1) {
		return;
	}
	va_list ap;
	va_start(ap, fmt);
	const int k = vsnprintf(o->buf + o->n, o->cap - o->n, fmt, ap);
	va_end(ap);
	if (k > 0) {
		const size_t room = o->cap - o->n - 1;
		o->n += (size_t)k < room ? (size_t)k : room;
	}
}

/* A JSON string from a char field that may fill its array with no NUL. */
static void put_str(out_t *o, const char *s, size_t max)
{
	put(o, "\"");
	for (size_t i = 0; i < max && s[i]; i++) {
		const unsigned char c = (unsigned char)s[i];
		if (c == '"' || c == '\\') {
			put(o, "\\%c", c);
		} else if (c < 0x20) {
			put(o, "\\u%04x", c);
		} else {
			put(o, "%c", c);
		}
	}
	put(o, "\"");
}

/* 0.1 °C as "-0.5", "78.5". */
static void put_c10(out_t *o, int16_t c10)
{
	const int v = c10 < 0 ? -(int)c10 : c10;
	put(o, "%s%d.%d", c10 < 0 ? "-" : "", v / 10, v % 10);
}

/* Unix seconds to calendar UTC (H. Hinnant's civil_from_days). */
static void civil(uint32_t t, int f[6])
{
	const int64_t z = (int64_t)(t / 86400) + 719468;
	const uint32_t r = t % 86400;
	const int64_t era = z / 146097; /* z >= 0 for any uint32_t time */
	const unsigned doe = (unsigned)(z - era * 146097);
	const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
	const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
	const unsigned mp = (5 * doy + 2) / 153;
	const unsigned d = doy - (153 * mp + 2) / 5 + 1;
	const unsigned m = mp < 10 ? mp + 3 : mp - 9;
	f[0] = (int)((int64_t)yoe + era * 400 + (m <= 2));
	f[1] = (int)m;
	f[2] = (int)d;
	f[3] = (int)(r / 3600);
	f[4] = (int)(r / 60 % 60);
	f[5] = (int)(r % 60);
}

static void put_utc(out_t *o, uint32_t t, const char *sep, const char *end)
{
	int f[6];
	civil(t, f);
	put(o, "%04d-%02d-%02d%s%02d:%02d:%02d%s", f[0], f[1], f[2], sep, f[3], f[4], f[5], end);
}

static void put_uptime(out_t *o, uint32_t s)
{
	if (s >= 86400) {
		put(o, "%ud%02uh%02um", (unsigned)(s / 86400), (unsigned)(s / 3600 % 24), (unsigned)(s / 60 % 60));
	} else if (s >= 3600) {
		put(o, "%uh%02um%02us", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
	} else if (s >= 60) {
		put(o, "%um%02us", (unsigned)(s / 60), (unsigned)(s % 60));
	} else {
		put(o, "%us", (unsigned)s);
	}
}

/* --- events --- */

int16_t bb_temp_threshold(int n)
{
	return (int16_t)(500 + 100 * n);
}

int bb_detect(bb_detect_t *d, const bb_snap_t *s, bb_event_t *out, int max)
{
	int n = 0;
#define EMIT(c, A, B)                                                                                          \
	do {                                                                                                   \
		if (n < max) {                                                                                 \
			out[n].uptime_s = s->uptime_s;                                                         \
			out[n].code = (c);                                                                     \
			out[n].a = (uint8_t)(A);                                                               \
			out[n].b = (int16_t)(B);                                                               \
			n++;                                                                                   \
		}                                                                                              \
	} while (0)

	/* A part that is off on purpose (or never sent anything) is not silent. */
	if (s->gnss_age_s != BB_AGE_NONE && !(s->flags & BB_F_GNSS_OFF)) {
		if (!d->gnss_silent && s->gnss_age_s >= BB_GNSS_SILENT_S) {
			d->gnss_silent = true;
			EMIT(BB_EV_GNSS_SILENT, 0, s->gnss_age_s);
		} else if (d->gnss_silent && s->gnss_age_s <= 1) {
			d->gnss_silent = false;
			EMIT(BB_EV_GNSS_BACK, 0, 0);
		}
	}
	if (s->imu_age_s != BB_AGE_NONE && !(s->flags & BB_F_IMU_OFF)) {
		if (!d->imu_silent && s->imu_age_s >= BB_IMU_SILENT_S) {
			d->imu_silent = true;
			EMIT(BB_EV_IMU_SILENT, 0, s->imu_age_s);
		} else if (d->imu_silent && s->imu_age_s == 0) {
			d->imu_silent = false;
			EMIT(BB_EV_IMU_BACK, 0, 0);
		}
	}
	if (s->temp_c10 != BB_TEMP_NONE) {
		while (d->temp_level < BB_TEMP_LEVELS && s->temp_c10 >= bb_temp_threshold(d->temp_level)) {
			EMIT(BB_EV_TEMP_UP, bb_temp_threshold(d->temp_level) / 10, s->temp_c10);
			d->temp_level++;
		}
		while (d->temp_level > 0 &&
		       s->temp_c10 < bb_temp_threshold(d->temp_level - 1) - BB_TEMP_HYST_C10) {
			d->temp_level--;
			EMIT(BB_EV_TEMP_DOWN, bb_temp_threshold(d->temp_level) / 10, s->temp_c10);
		}
	}
	if (!d->heap_low && s->heap_kb < BB_HEAP_LOW_KB) {
		d->heap_low = true;
		EMIT(BB_EV_HEAP_LOW, 0, s->heap_kb);
	} else if (d->heap_low && s->heap_kb >= BB_HEAP_OK_KB) {
		d->heap_low = false;
		EMIT(BB_EV_HEAP_OK, 0, s->heap_kb);
	}
#undef EMIT
	return n;
}

/* --- names --- */

/* esp_reset_reason_t, in order (checked in blackbox.c). */
static const char *const REASON[][2] = {
	{ "UNKNOWN", "reset reason unknown" },
	{ "POWERON", "power was cut (or first power-on)" },
	{ "EXT", "external reset pin" },
	{ "SW", "software restart (OTA, reset controller, esp_restart)" },
	{ "PANIC", "crash: exception, abort() or assert()" },
	{ "INT_WDT", "interrupt watchdog: an interrupt or a critical section hung" },
	{ "TASK_WDT", "task watchdog: a task stopped running" },
	{ "WDT", "other watchdog (RTC or main timer)" },
	{ "DEEPSLEEP", "woke from deep sleep" },
	{ "BROWNOUT", "supply voltage fell below the brownout level" },
	{ "SDIO", "SDIO reset" },
	{ "USB", "USB peripheral reset" },
	{ "JTAG", "JTAG reset" },
	{ "EFUSE", "eFuse error" },
	{ "PWR_GLITCH", "power glitch" },
	{ "CPU_LOCKUP", "CPU lockup (double exception)" },
};

const char *bb_reason_name(uint8_t reason)
{
	return reason < sizeof REASON / sizeof REASON[0] ? REASON[reason][0] : "?";
}

const char *bb_reason_text(uint8_t reason)
{
	return reason < sizeof REASON / sizeof REASON[0] ? REASON[reason][1] : "?";
}

const char *bb_event_name(uint8_t code)
{
	static const char *const NAME[BB_EV_COUNT] = {
		"NONE", "GNSS_SILENT", "GNSS_BACK", "IMU_SILENT", "IMU_BACK", "TEMP_UP",
		"TEMP_DOWN", "HEAP_LOW", "HEAP_OK", "STA_JOIN", "STA_LEAVE",
	};
	return code < BB_EV_COUNT ? NAME[code] : "?";
}

const char *bb_exception_name(uint8_t exception)
{
	static const char *const NAME[] = { "DEBUG", "INT_WDT", "TASK_WDT", "ABORT", "FAULT" };
	return exception < sizeof NAME / sizeof NAME[0] ? NAME[exception] : "?";
}

const char *bb_source_name(uint8_t source)
{
	static const char *const NAME[] = { "none", "rtc", "checkpoint" };
	return source < sizeof NAME / sizeof NAME[0] ? NAME[source] : "?";
}

/* --- text --- */

static void put_event_text(out_t *o, const bb_event_t *e)
{
	put(o, "%u s %s", (unsigned)e->uptime_s, bb_event_name(e->code));
	switch (e->code) {
	case BB_EV_GNSS_SILENT:
	case BB_EV_IMU_SILENT:
		put(o, " %d s", e->b);
		break;
	case BB_EV_TEMP_UP:
	case BB_EV_TEMP_DOWN:
		put(o, " %u C (", e->a);
		put_c10(o, e->b);
		put(o, ")");
		break;
	case BB_EV_HEAP_LOW:
	case BB_EV_HEAP_OK:
		put(o, " %d KB", e->b);
		break;
	case BB_EV_STA_JOIN:
		put(o, " aid %u", e->a);
		break;
	case BB_EV_STA_LEAVE:
		put(o, " aid %u reason %d", e->a, e->b);
		break;
	default:
		break;
	}
}

size_t bb_event_text(char *buf, size_t cap, const bb_event_t *e)
{
	out_t o = out_start(buf, cap);
	put_event_text(&o, e);
	return o.n;
}

static void put_age_text(out_t *o, const char *what, uint16_t age)
{
	if (age == BB_AGE_NONE) {
		put(o, ", %s never", what);
	} else {
		put(o, ", %s %u s ago", what, (unsigned)age);
	}
}

size_t bb_summary(char *buf, size_t cap, const bb_record_t *r)
{
	out_t o = out_start(buf, cap);
	put(&o, "boot %u ended: %s (%s)", (unsigned)r->boot, bb_reason_name(r->reason), bb_reason_text(r->reason));
	if (r->source == BB_SRC_NONE) {
		put(&o, "; nothing recorded about it");
		return o.n;
	}
	const bb_snap_t *s = &r->last;
	put(&o, " after ");
	put_uptime(&o, s->uptime_s);
	put(&o, ", image %.*s; %s: ", BB_ELF_LEN - 1, r->elf,
	    r->source == BB_SRC_RTC ? "last second" : "last checkpoint (up to 60 s before the cut)");
	if (s->utc) {
		put_utc(&o, s->utc, " ", " UTC, ");
	}
	if (s->temp_c10 != BB_TEMP_NONE) {
		put(&o, "IMU ");
		put_c10(&o, s->temp_c10);
		put(&o, " C");
		if (r->temp_max_c10 != BB_TEMP_NONE) {
			put(&o, " (max ");
			put_c10(&o, r->temp_max_c10);
			put(&o, ")");
		}
	} else {
		put(&o, "no temperature");
	}
	put(&o, ", heap %u KB (min %u)", s->heap_kb, s->heap_min_kb);
	if (s->flags & BB_F_NO_WIFI) {
		put(&o, ", Wi-Fi not readable");
	} else {
		put(&o, ", %u station%s", s->stations, s->stations == 1 ? "" : "s");
		if (s->stations) {
			put(&o, " %d dBm", s->rssi);
		}
	}
	put(&o, ", %u stream client%s", s->clients, s->clients == 1 ? "" : "s");
	put_age_text(&o, "GNSS", s->gnss_age_s);
	put_age_text(&o, "IMU", s->imu_age_s);
	put(&o, ", %u MHz", s->cpu_mhz);
	if (s->flags & (BB_F_GNSS_OFF | BB_F_IMU_OFF)) {
		put(&o, ", safe mode:%s%s", s->flags & BB_F_GNSS_OFF ? " gnss" : "", s->flags & BB_F_IMU_OFF ? " imu" : "");
	}

	const bb_crash_t *c = &r->crash;
	if (c->valid) {
		put(&o, "; crash: %s", bb_exception_name(c->exception));
		if (c->reason[0]) {
			put(&o, " %.*s", (int)sizeof c->reason, c->reason);
		}
		if (c->detail[0]) {
			put(&o, " '%.*s'", (int)sizeof c->detail, c->detail);
		}
		put(&o, " at 0x%08x in task %.*s, core %u", (unsigned)c->pc, (int)sizeof c->task, c->task, c->core);
		if (c->exception == BB_EXC_FAULT) {
			put(&o, ", exccause %u, excvaddr 0x%08x", (unsigned)c->exccause, (unsigned)c->excvaddr);
		}
		put(&o, ", backtrace");
		for (int i = 0; i < BB_BT && c->bt[i]; i++) {
			put(&o, " 0x%08x", (unsigned)c->bt[i]);
		}
	}
	if (c->wdt_uptime_s) {
		put(&o, "; task watchdog at %u s: %.*s", (unsigned)c->wdt_uptime_s, (int)sizeof c->wdt, c->wdt);
	}
	if (r->n_events) {
		put(&o, "; events:");
		for (int i = 0; i < r->n_events && i < BB_REC_EVENTS; i++) {
			put(&o, i ? ", " : " ");
			put_event_text(&o, &r->ev[i]);
		}
	}
	return o.n;
}

/* --- JSON --- */

static void put_json_snap(out_t *o, const bb_snap_t *s)
{
	put(o, "{\"uptime_s\":%u,\"utc\":", (unsigned)s->uptime_s);
	if (s->utc) {
		put(o, "\"");
		put_utc(o, s->utc, "T", "Z\"");
	} else {
		put(o, "null");
	}
	put(o, ",\"temp_c\":");
	if (s->temp_c10 != BB_TEMP_NONE) {
		put_c10(o, s->temp_c10);
	} else {
		put(o, "null");
	}
	put(o, ",\"heap_kb\":%u,\"heap_min_kb\":%u", s->heap_kb, s->heap_min_kb);
	put(o, s->gnss_age_s == BB_AGE_NONE ? ",\"gnss_age_s\":null" : ",\"gnss_age_s\":%u", s->gnss_age_s);
	put(o, s->imu_age_s == BB_AGE_NONE ? ",\"imu_age_s\":null" : ",\"imu_age_s\":%u", s->imu_age_s);
	if (s->flags & BB_F_NO_WIFI) {
		put(o, ",\"stations\":null,\"rssi\":null");
	} else {
		put(o, ",\"stations\":%u,\"rssi\":%d", s->stations, s->rssi);
	}
	put(o, ",\"clients\":%u,\"cpu_mhz\":%u,\"safe_mode\":\"%s%s%s\"}", s->clients, s->cpu_mhz,
	    s->flags & BB_F_GNSS_OFF ? "gnss" : "",
	    (s->flags & BB_F_GNSS_OFF) && (s->flags & BB_F_IMU_OFF) ? "+" : "", s->flags & BB_F_IMU_OFF ? "imu" : "");
}

size_t bb_json_snap(char *buf, size_t cap, const bb_snap_t *s)
{
	out_t o = out_start(buf, cap);
	put_json_snap(&o, s);
	return o.n;
}

/* The record's JSON object without its closing brace. */
static void put_json_record(out_t *o, const bb_record_t *r);

size_t bb_json_record(char *buf, size_t cap, const bb_record_t *r)
{
	out_t o = out_start(buf, cap);
	put_json_record(&o, r);
	put(&o, "}");
	return o.n;
}

size_t bb_json_slot(char *buf, size_t cap, const bb_slot_t *s)
{
	out_t o = out_start(buf, cap);
	put_json_record(&o, &s->rec);
	put(&o, ",\"rev\":%u,\"kept\":%s}", (unsigned)s->rev, s->kept ? "true" : "false");
	return o.n;
}

static void put_json_record(out_t *o, const bb_record_t *r)
{
	put(o, "{\"seq\":%u,\"boot\":%u,\"ended_by\":\"%s\",\"meaning\":", (unsigned)r->seq, (unsigned)r->boot,
	    bb_reason_name(r->reason));
	put_str(o, bb_reason_text(r->reason), 128);
	put(o, ",\"source\":\"%s\"", bb_source_name(r->source));
	if (r->source == BB_SRC_NONE) {
		return;
	}
	put(o, ",\"elf\":");
	put_str(o, r->elf, BB_ELF_LEN - 1);
	put(o, ",\"last\":");
	put_json_snap(o, &r->last);
	put(o, ",\"temp_max_c\":");
	if (r->temp_max_c10 != BB_TEMP_NONE) {
		put_c10(o, r->temp_max_c10);
	} else {
		put(o, "null");
	}
	const bb_crash_t *c = &r->crash;
	if (c->valid || c->wdt_uptime_s) {
		put(o, ",\"crash\":{");
		if (c->valid) {
			put(o, "\"exception\":\"%s\",\"reason\":", bb_exception_name(c->exception));
			put_str(o, c->reason, sizeof c->reason);
			put(o, ",\"detail\":");
			put_str(o, c->detail, sizeof c->detail);
			put(o, ",\"task\":");
			put_str(o, c->task, sizeof c->task);
			put(o, ",\"core\":%u,\"pc\":\"0x%08x\",\"exccause\":%u,\"excvaddr\":\"0x%08x\",\"backtrace\":[",
			    c->core, (unsigned)c->pc, (unsigned)c->exccause, (unsigned)c->excvaddr);
			for (int i = 0; i < BB_BT && c->bt[i]; i++) {
				put(o, i ? ",\"0x%08x\"" : "\"0x%08x\"", (unsigned)c->bt[i]);
			}
			put(o, "]%s", c->wdt_uptime_s ? "," : "");
		}
		if (c->wdt_uptime_s) {
			put(o, "\"wdt_uptime_s\":%u,\"wdt_tasks\":", (unsigned)c->wdt_uptime_s);
			put_str(o, c->wdt, sizeof c->wdt);
		}
		put(o, "}");
	}
	put(o, ",\"events\":[");
	for (int i = 0; i < r->n_events && i < BB_REC_EVENTS; i++) {
		const bb_event_t *e = &r->ev[i];
		put(o, "%s{\"uptime_s\":%u,\"event\":\"%s\",\"a\":%u,\"b\":%d}", i ? "," : "", (unsigned)e->uptime_s,
		    bb_event_name(e->code), e->a, e->b);
	}
	put(o, "]");
}

/* --- the ring of ended-boot records --- */

static bool ring_hdr_ok(const bb_ring_t *g)
{
	return rtc_sealed(&g->hdr, sizeof g->hdr, BB_RING_MAGIC) && g->hdr.head < BB_RING && g->hdr.count <= BB_RING;
}

bool bb_ring_open(bb_ring_t *g)
{
	if (ring_hdr_ok(g)) {
		return true;
	}
	memset(g, 0, sizeof *g);
	g->hdr.next_seq = 1;
	g->hdr.next_rev = 1;
	rtc_seal(&g->hdr, sizeof g->hdr, BB_RING_MAGIC);
	return false;
}

uint32_t bb_ring_new_boot(bb_ring_t *g)
{
	g->hdr.boot++;
	rtc_seal(&g->hdr, sizeof g->hdr, BB_RING_MAGIC);
	return g->hdr.boot;
}

static bool slot_ok(const bb_slot_t *s)
{
	return rtc_sealed(s, sizeof *s, BB_SLOT_MAGIC) && s->rev != 0;
}

const bb_slot_t *bb_ring_push(bb_ring_t *g, bb_record_t *r)
{
	bb_slot_t *s = &g->slot[g->hdr.head];
	if (g->hdr.count == BB_RING && slot_ok(s) && !s->kept) {
		g->hdr.dropped++;
	}
	r->seq = g->hdr.next_seq++;
	memset(s, 0, sizeof *s);
	s->rev = g->hdr.next_rev++;
	if (!g->hdr.next_rev) {
		g->hdr.next_rev = 1; /* rev is 1..4294967295 */
	}
	s->rec = *r;
	rtc_seal(s, sizeof *s, BB_SLOT_MAGIC);
	g->hdr.head = (uint16_t)((g->hdr.head + 1) % BB_RING);
	if (g->hdr.count < BB_RING) {
		g->hdr.count++;
	}
	rtc_seal(&g->hdr, sizeof g->hdr, BB_RING_MAGIC);
	return s;
}

const bb_slot_t *bb_ring_get(const bb_ring_t *g, unsigned i)
{
	if (i >= g->hdr.count) {
		return NULL;
	}
	const bb_slot_t *s = &g->slot[(g->hdr.head + BB_RING - 1 - i) % BB_RING];
	return slot_ok(s) ? s : NULL;
}

bool bb_ring_ack(bb_ring_t *g, uint32_t rev)
{
	for (unsigned i = 0; rev && i < BB_RING; i++) {
		bb_slot_t *s = &g->slot[i];
		if (slot_ok(s) && s->rev == rev) {
			s->kept = 1;
			rtc_seal(s, sizeof *s, BB_SLOT_MAGIC);
			return true;
		}
	}
	return false;
}

unsigned bb_ring_pending(const bb_ring_t *g)
{
	unsigned n = 0;
	for (unsigned i = 0; i < g->hdr.count; i++) {
		const bb_slot_t *s = bb_ring_get(g, i);
		n += s && !s->kept;
	}
	return n;
}
