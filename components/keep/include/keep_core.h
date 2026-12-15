#pragma once
/*
 * /keep, the part without ESP-IDF (host-tested, tools/test/keep_host_test.c): what the antenna asks
 * the tablet to keep or give back, and the text of GET and POST /keep
 * (docs/antenna-state-contract.md). The ESP side is keep.c.
 *
 * Kinds are fixed at build time: `replace` kinds (one value per antenna, offered as the newest
 * revision only) and `bb.events` (append: the black box's event log, bb_core.h). The pending
 * replace items, their revisions and the wanted kinds live in one sealed struct in RTC memory,
 * bound to the boot token: a power-on (new token) starts it empty.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bb_core.h"

typedef enum {
	KEEP_IMU_MOUNT,     /* replace: the IMU mount, 37 B (gnss_fusion mount_payload.h) */
	KEEP_REPLACE_KINDS, /* replace kinds come first */
	KEEP_BB_EVENTS = KEEP_REPLACE_KINDS, /* append: the black box's events */
	KEEP_KINDS
} keep_kind_t;

/* Contract limits. */
#define KEEP_ITEMS_MAX 8       /* item lines in a GET */
#define KEEP_PAYLOAD_MAX 512   /* bytes of one payload (1024 hex digits) */
#define KEEP_BODY_MAX 4096     /* bytes of a GET or POST body */
#define KEEP_KIND_LEN 31       /* longest kind name this firmware parses */
#define KEEP_SLOT_MAX 40       /* largest replace payload this firmware keeps (imu.mount: 37 B) */
#define KEEP_ACKS_MAX 16       /* ack lines in one POST */
#define KEEP_MAGIC 0x4b505331u /* "KPS1": change it with the layout */

/* The kind's name on the wire ("imu.mount", "bb.events"). */
const char *keep_kind_name(keep_kind_t kind);

/* One replace kind's pending item. 52 bytes. */
typedef struct {
	uint32_t rev;    /* revision offered; 0 = nothing pending */
	uint32_t last;   /* last revision given out since power-on (revisions grow per kind) */
	uint8_t forget;  /* the item is "-" */
	uint8_t len;     /* payload bytes */
	uint8_t reserved[2];
	uint8_t data[KEEP_SLOT_MAX];
} keep_slot_t;

/* In RTC memory, sealed (rtc_seal.h). */
typedef struct {
	uint32_t magic;
	uint32_t boot; /* the boot token it belongs to */
	uint32_t want; /* bit per kind: the antenna has no value and asks the tablet for it */
	keep_slot_t slot[KEEP_REPLACE_KINDS];
	uint32_t crc;
} keep_state_t;

/* At boot: true when *s is valid and belongs to boot token `boot`; otherwise empties it, false. */
bool kc_open(keep_state_t *s, uint32_t boot);

/* The kind is wanted (after a power-on, for kinds that have an owner). Seals. */
void kc_want(keep_state_t *s, keep_kind_t kind);

/* The kind is no longer wanted: its owner dropped the value on purpose (a re-learn), so a restore
 * from the tablet must not bring the old one back; a later put for it is ignored. Seals. */
void kc_unwant(keep_state_t *s, keep_kind_t kind);

/*
 * A new value for a replace kind (data NULL: "-", forget it): it replaces any pending item, with
 * the next revision. Seals. False (nothing changes) for an append kind or a payload too long.
 */
bool kc_offer(keep_state_t *s, keep_kind_t kind, const uint8_t *data, size_t len);

/* Item lines a GET shows now (wanted kinds hide theirs); events_pending: bb_log_count(). */
unsigned kc_pending(const keep_state_t *s, uint32_t events_pending);

/*
 * GET body: mac, boot, now (seconds since power-on, mod 65536), want lines, item lines. Returns its
 * length, 0 if it does not fit cap (cap KEEP_BODY_MAX + 1 always fits).
 */
size_t kc_format(char *out, size_t cap, const keep_state_t *s, const bb_log_t *log, const char *mac,
		 uint64_t now_s);

/* --- POST --- */

typedef struct {
	int8_t kind; /* keep_kind_t, or -1: a kind this firmware does not know (ignored) */
	uint32_t rev;
} keep_ack_t;

typedef struct {
	int8_t kind; /* keep_kind_t, or -1 */
	bool none;   /* payload "-": nothing to restore */
	uint16_t len;
	uint16_t off; /* into keep_req_t.data */
} keep_put_t;

/* A POST body, checked and decoded (about 2.2 KB: keep it off small stacks). */
typedef struct {
	uint8_t n_ack, n_put;
	bool done; /* done=restore */
	keep_ack_t ack[KEEP_ACKS_MAX];
	keep_put_t put[KEEP_ITEMS_MAX];
	uint8_t data[KEEP_BODY_MAX / 2];
} keep_req_t;

/*
 * Checks a POST body: `mac=` and `boot=` first, equal to mac and boot (case ignored), else 412;
 * then only ack=/put=/done= lines, each well formed and inside the limits, else 400. Returns 200 and
 * fills *req when every line is good; nothing is applied here. why: a one-line reason on failure.
 */
int kc_parse(const char *body, size_t len, const char *mac, uint32_t boot, keep_req_t *req, char *why,
	     size_t why_cap);

/* What a checked request acts on besides the keep state. */
typedef struct {
	/* Restores a wanted replace kind; validates the payload; true = taken (its pending item goes). */
	bool (*restore)(keep_kind_t kind, const uint8_t *data, size_t len, void *ctx);
	/* The tablet kept every event up to seq (bb_log_ack). */
	void (*events_ack)(uint32_t seq, void *ctx);
	void *ctx;
} keep_ops_t;

/*
 * Applies a request kc_parse accepted, in order: acks (a replace item goes when its rev matches;
 * an older or unknown rev is ignored), puts (only for wanted kinds), done=restore (clears every
 * want). Seals. Returns how many puts were taken.
 */
unsigned kc_apply(keep_state_t *s, const keep_req_t *req, const keep_ops_t *ops);
