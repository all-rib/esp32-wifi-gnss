#pragma once
/*
 * /keep: the antenna asks the tablet to keep what it learns or records, and to give back what it
 * lost at a power-on (docs/antenna-state-contract.md). Nothing here touches the flash: the pending
 * items and the wanted kinds are in RTC memory (keep_core.h), the events in the black box's log.
 *
 *   GET /keep    mac, boot, now, want=<kind> lines, item=<kind> <rev> <payload> lines
 *   POST /keep   mac=, boot= first (412 if not ours), then ack=, put=, done=restore lines;
 *                400 and nothing applied on one bad line, 409 while busy, 200 with a GET body
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_http_server.h"

#include "keep_core.h"

#define KEEP_ROUTE "/keep"

/* At boot, after blackbox_boot() (the state is bound to its boot token). */
void keep_boot(void);

/*
 * The owner of a replace kind, at boot before the HTTP server starts. After a power-on (a new boot
 * token) the kind starts wanted. restore() runs in the HTTP task when the tablet puts a value for
 * the wanted kind: it validates the payload (a bad one is "nothing to restore") and returns true
 * when it took it.
 */
void keep_register(keep_kind_t kind, bool (*restore)(const uint8_t *data, size_t len));

/*
 * A re-learn: the owner dropped the kind's value on purpose. Closes the kind's want, so a restore
 * the tablet sends afterwards is ignored and a "-" offered next is shown at once. Any task.
 */
void keep_unwant(keep_kind_t kind);

/* Offers a replace kind's new value to the tablet (data NULL: "-", forget it). Any task. */
void keep_offer(keep_kind_t kind, const uint8_t *data, size_t len);

/* For /info, /gnss/settings and /fusion/status: items a GET shows now, any want, dropped events. */
void keep_counts(unsigned *pending, bool *want, uint32_t *dropped);

/* GET and POST KEEP_ROUTE. */
esp_err_t keep_register_http_handlers(httpd_handle_t server);
