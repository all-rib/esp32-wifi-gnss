/* /keep, the part without ESP-IDF: see keep_core.h. */
#include "keep_core.h"

#include <stdio.h>
#include <string.h>

#include "rtc_seal.h"

RTC_SEAL_LAYOUT(keep_state_t);
_Static_assert(sizeof(keep_slot_t) == 52 && sizeof(keep_state_t) == 16 + 52 * KEEP_REPLACE_KINDS,
	       "no padding in the RTC state");
_Static_assert(KEEP_KINDS <= KEEP_ITEMS_MAX, "one item per kind at most: the GET stays inside the item limit");
_Static_assert(KEEP_SLOT_MAX <= KEEP_PAYLOAD_MAX && BB_PAYLOAD_MAX <= KEEP_PAYLOAD_MAX, "payload limit");
_Static_assert(KEEP_KINDS <= 32, "want mask");

/* The longest GET body: identity, one want line per kind, one item per kind (hex payloads). */
#define LINE_MAX_ITEM(payload) (5 + KEEP_KIND_LEN + 1 + 10 + 1 + 2 * (payload) + 1)
_Static_assert(4 + 17 + 1 + 5 + 8 + 1 + 4 + 5 + 1 + KEEP_KINDS * (5 + KEEP_KIND_LEN + 1) +
			       KEEP_REPLACE_KINDS * LINE_MAX_ITEM(KEEP_SLOT_MAX) + LINE_MAX_ITEM(BB_PAYLOAD_MAX) <=
		       KEEP_BODY_MAX,
	       "a GET body always fits the contract's 4096 bytes");

static const char *const NAME[KEEP_KINDS] = {
	[KEEP_IMU_MOUNT] = "imu.mount",
	[KEEP_BB_EVENTS] = "bb.events",
};

const char *keep_kind_name(keep_kind_t kind)
{
	return (unsigned)kind < KEEP_KINDS ? NAME[kind] : "?";
}

static void seal(keep_state_t *s)
{
	rtc_seal(s, sizeof *s, KEEP_MAGIC);
}

static bool state_ok(const keep_state_t *s, uint32_t boot)
{
	if (!rtc_sealed(s, sizeof *s, KEEP_MAGIC) || s->boot != boot || (s->want >> KEEP_KINDS)) {
		return false;
	}
	for (int k = 0; k < KEEP_REPLACE_KINDS; k++) {
		const keep_slot_t *t = &s->slot[k];
		if (t->len > KEEP_SLOT_MAX || t->forget > 1 || t->rev > t->last || (t->forget && t->len)) {
			return false;
		}
	}
	return true;
}

bool kc_open(keep_state_t *s, uint32_t boot)
{
	if (state_ok(s, boot)) {
		return true;
	}
	memset(s, 0, sizeof *s);
	s->boot = boot;
	seal(s);
	return false;
}

void kc_want(keep_state_t *s, keep_kind_t kind)
{
	if ((unsigned)kind < KEEP_REPLACE_KINDS) {
		s->want |= 1u << kind;
		seal(s);
	}
}

void kc_unwant(keep_state_t *s, keep_kind_t kind)
{
	if ((unsigned)kind < KEEP_REPLACE_KINDS) {
		s->want &= ~(1u << kind);
		seal(s);
	}
}

bool kc_offer(keep_state_t *s, keep_kind_t kind, const uint8_t *data, size_t len)
{
	if ((unsigned)kind >= KEEP_REPLACE_KINDS || (data && (len == 0 || len > KEEP_SLOT_MAX))) {
		return false;
	}
	keep_slot_t *t = &s->slot[kind];
	t->last = t->last == UINT32_MAX ? 1 : t->last + 1; /* rev is 1..4294967295 */
	t->rev = t->last;
	t->forget = data == NULL;
	t->len = data ? (uint8_t)len : 0;
	memset(t->data, 0, sizeof t->data);
	if (data) {
		memcpy(t->data, data, len);
	}
	seal(s);
	return true;
}

static bool shown(const keep_state_t *s, int k)
{
	return s->slot[k].rev && !(s->want & (1u << k));
}

unsigned kc_pending(const keep_state_t *s, uint32_t events_pending)
{
	unsigned n = events_pending ? 1 : 0;
	for (int k = 0; k < KEEP_REPLACE_KINDS; k++) {
		n += shown(s, k);
	}
	return n;
}

/* --- GET --- */

typedef struct {
	char *buf;
	size_t cap, n;
	bool ok;
} out_t;

static void put_str(out_t *o, const char *s)
{
	const size_t k = strlen(s);
	if (!o->ok || o->n + k >= o->cap) {
		o->ok = false;
		return;
	}
	memcpy(o->buf + o->n, s, k + 1);
	o->n += k;
}

static void put_hex(out_t *o, const uint8_t *p, size_t len)
{
	static const char HEX[] = "0123456789abcdef";
	if (!o->ok || o->n + 2 * len >= o->cap) {
		o->ok = false;
		return;
	}
	for (size_t i = 0; i < len; i++) {
		o->buf[o->n++] = HEX[p[i] >> 4];
		o->buf[o->n++] = HEX[p[i] & 15];
	}
	o->buf[o->n] = '\0';
}

size_t kc_format(char *out, size_t cap, const keep_state_t *s, const bb_log_t *log, const char *mac,
		 uint64_t now_s)
{
	if (!cap) {
		return 0;
	}
	out_t o = { out, cap, 0, true };
	char line[64];
	snprintf(line, sizeof line, "mac=%s\nboot=%08lx\nnow=%u\n", mac, (unsigned long)log->boot,
		 (unsigned)(uint16_t)now_s);
	put_str(&o, line);
	for (int k = 0; k < KEEP_KINDS; k++) {
		if (s->want & (1u << k)) {
			snprintf(line, sizeof line, "want=%s\n", NAME[k]);
			put_str(&o, line);
		}
	}
	for (int k = 0; k < KEEP_REPLACE_KINDS; k++) {
		if (!shown(s, k)) {
			continue;
		}
		const keep_slot_t *t = &s->slot[k];
		snprintf(line, sizeof line, "item=%s %lu ", NAME[k], (unsigned long)t->rev);
		put_str(&o, line);
		if (t->forget) {
			put_str(&o, "-");
		} else {
			put_hex(&o, t->data, t->len);
		}
		put_str(&o, "\n");
	}
	uint8_t p[BB_PAYLOAD_MAX];
	uint32_t rev;
	const size_t n = bb_log_payload(log, p, sizeof p, &rev);
	if (n) {
		snprintf(line, sizeof line, "item=%s %lu ", NAME[KEEP_BB_EVENTS], (unsigned long)rev);
		put_str(&o, line);
		put_hex(&o, p, n);
		put_str(&o, "\n");
	}
	if (!o.ok) {
		out[0] = '\0';
		return 0;
	}
	return o.n;
}

/* --- POST --- */

typedef struct {
	const char *p;
	size_t n;
} span_t;

static bool span_is(span_t s, const char *lit)
{
	return s.n == strlen(lit) && !memcmp(s.p, lit, s.n);
}

static int hexval(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'a' && c <= 'f') {
		return c - 'a' + 10;
	}
	if (c >= 'A' && c <= 'F') {
		return c - 'A' + 10;
	}
	return -1;
}

static char lower(char c)
{
	return c >= 'A' && c <= 'Z' ? (char)(c - 'A' + 'a') : c;
}

/* "mac=<mac>" with our MAC, case ignored. */
static bool mac_line(span_t l, const char *mac)
{
	const size_t k = strlen(mac);
	if (l.n != 4 + k || memcmp(l.p, "mac=", 4)) {
		return false;
	}
	for (size_t i = 0; i < k; i++) {
		if (lower(l.p[4 + i]) != lower(mac[i])) {
			return false;
		}
	}
	return true;
}

/* "boot=<8 hex digits>" with our token. */
static bool boot_line(span_t l, uint32_t boot)
{
	if (l.n != 13 || memcmp(l.p, "boot=", 5)) {
		return false;
	}
	uint32_t v = 0;
	for (int i = 0; i < 8; i++) {
		const int d = hexval(l.p[5 + i]);
		if (d < 0) {
			return false;
		}
		v = v << 4 | (uint32_t)d;
	}
	return v == boot;
}

/* A kind name: 1..KEEP_KIND_LEN of [a-z0-9._-]. *kind = its index, or -1 for one we do not know. */
static bool parse_kind(span_t s, int8_t *kind)
{
	if (s.n < 1 || s.n > KEEP_KIND_LEN) {
		return false;
	}
	for (size_t i = 0; i < s.n; i++) {
		const char c = s.p[i];
		if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-')) {
			return false;
		}
	}
	*kind = -1;
	for (int k = 0; k < KEEP_KINDS; k++) {
		if (span_is(s, NAME[k])) {
			*kind = (int8_t)k;
		}
	}
	return true;
}

/* A revision: decimal, 1..4294967295. */
static bool parse_rev(span_t s, uint32_t *rev)
{
	if (s.n < 1 || s.n > 10) {
		return false;
	}
	uint64_t v = 0;
	for (size_t i = 0; i < s.n; i++) {
		if (s.p[i] < '0' || s.p[i] > '9') {
			return false;
		}
		v = v * 10 + (uint64_t)(s.p[i] - '0');
	}
	if (v < 1 || v > UINT32_MAX) {
		return false;
	}
	*rev = (uint32_t)v;
	return true;
}

/* "<kind> <rest>": one space between them. */
static bool split_kind(span_t v, span_t *kind, span_t *rest)
{
	const char *sp = memchr(v.p, ' ', v.n);
	if (!sp) {
		return false;
	}
	*kind = (span_t){ v.p, (size_t)(sp - v.p) };
	*rest = (span_t){ sp + 1, v.n - kind->n - 1 };
	return true;
}

#define FAIL(code, ...)                                   \
	do {                                              \
		if (why_cap) {                            \
			snprintf(why, why_cap, __VA_ARGS__); \
		}                                         \
		return (code);                            \
	} while (0)

int kc_parse(const char *body, size_t len, const char *mac, uint32_t boot, keep_req_t *req, char *why,
	     size_t why_cap)
{
	memset(req, 0, sizeof *req);
	if (why_cap) {
		why[0] = '\0';
	}
	if (len > KEEP_BODY_MAX) {
		FAIL(400, "body longer than %u bytes\n", KEEP_BODY_MAX);
	}
	size_t pos = 0;
	unsigned lineno = 0;
	size_t data = 0;
	while (pos < len) {
		const char *nl = memchr(body + pos, '\n', len - pos);
		span_t l = { body + pos, nl ? (size_t)(nl - (body + pos)) : len - pos };
		pos += l.n + (nl ? 1 : 0);
		if (l.n && l.p[l.n - 1] == '\r') {
			l.n--;
		}
		if (!l.n) {
			continue;
		}
		lineno++;
		if (lineno == 1) {
			if (!mac_line(l, mac)) {
				FAIL(412, "first line must be mac=%s\n", mac);
			}
			continue;
		}
		if (lineno == 2) {
			if (!boot_line(l, boot)) {
				FAIL(412, "second line must be boot=%08lx\n", (unsigned long)boot);
			}
			continue;
		}
		for (size_t i = 0; i < l.n; i++) {
			if (l.p[i] < 0x20 || l.p[i] > 0x7e) {
				FAIL(400, "line %u: not printable ASCII\n", lineno);
			}
		}
		const char *eq = memchr(l.p, '=', l.n);
		if (!eq) {
			FAIL(400, "line %u: no '='\n", lineno);
		}
		const span_t name = { l.p, (size_t)(eq - l.p) };
		const span_t value = { eq + 1, l.n - name.n - 1 };
		span_t ks, rest;
		int8_t kind;
		if (span_is(name, "ack")) {
			uint32_t rev;
			if (!split_kind(value, &ks, &rest) || !parse_kind(ks, &kind) || !parse_rev(rest, &rev)) {
				FAIL(400, "line %u: ack=<kind> <rev>\n", lineno);
			}
			if (req->n_ack == KEEP_ACKS_MAX) {
				FAIL(400, "more than %u ack lines\n", KEEP_ACKS_MAX);
			}
			req->ack[req->n_ack++] = (keep_ack_t){ kind, rev };
		} else if (span_is(name, "put")) {
			if (!split_kind(value, &ks, &rest) || !parse_kind(ks, &kind)) {
				FAIL(400, "line %u: put=<kind> <payload>\n", lineno);
			}
			if (req->n_put == KEEP_ITEMS_MAX) {
				FAIL(400, "more than %u put lines\n", KEEP_ITEMS_MAX);
			}
			keep_put_t *p = &req->put[req->n_put];
			*p = (keep_put_t){ .kind = kind, .off = (uint16_t)data };
			if (span_is(rest, "-")) {
				p->none = true;
			} else {
				if (rest.n < 2 || rest.n % 2 || rest.n > 2 * KEEP_PAYLOAD_MAX) {
					FAIL(400, "line %u: payload must be 1 to %u bytes of hex, or -\n", lineno,
					     KEEP_PAYLOAD_MAX);
				}
				for (size_t i = 0; i < rest.n; i += 2) {
					const int hi = hexval(rest.p[i]), lo = hexval(rest.p[i + 1]);
					if (hi < 0 || lo < 0) {
						FAIL(400, "line %u: payload is not hex\n", lineno);
					}
					req->data[data++] = (uint8_t)(hi << 4 | lo); /* < len / 2 <= sizeof data */
				}
				p->len = (uint16_t)(rest.n / 2);
			}
			req->n_put++;
		} else if (span_is(name, "done")) {
			if (!span_is(value, "restore")) {
				FAIL(400, "line %u: done=restore\n", lineno);
			}
			req->done = true;
		} else {
			FAIL(400, "line %u: only ack=, put= and done= after mac= and boot=\n", lineno);
		}
	}
	if (lineno < 2) {
		FAIL(412, "the body must start with mac=%s and boot=%08lx\n", mac, (unsigned long)boot);
	}
	return 200;
}

unsigned kc_apply(keep_state_t *s, const keep_req_t *req, const keep_ops_t *ops)
{
	unsigned taken = 0;
	for (unsigned i = 0; i < req->n_ack; i++) {
		const keep_ack_t *a = &req->ack[i];
		if (a->kind == KEEP_BB_EVENTS) {
			if (ops && ops->events_ack) {
				ops->events_ack(a->rev, ops->ctx);
			}
		} else if (a->kind >= 0 && a->kind < KEEP_REPLACE_KINDS) {
			keep_slot_t *t = &s->slot[a->kind];
			if (t->rev && t->rev == a->rev) {
				t->rev = 0; /* the tablet has it: nothing pending */
			}
		}
	}
	for (unsigned i = 0; i < req->n_put; i++) {
		const keep_put_t *p = &req->put[i];
		if (p->kind < 0 || p->kind >= KEEP_REPLACE_KINDS || !(s->want & (1u << p->kind)) || p->none) {
			continue; /* not asked for, or nothing to restore */
		}
		if (ops && ops->restore && ops->restore((keep_kind_t)p->kind, req->data + p->off, p->len, ops->ctx)) {
			s->slot[p->kind].rev = 0; /* the tablet's value is in use: nothing to offer back */
			taken++;
		}
	}
	if (req->done) {
		s->want = 0;
	}
	seal(s);
	return taken;
}
