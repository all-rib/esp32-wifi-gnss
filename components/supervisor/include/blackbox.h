#pragma once
/*
 * Black box: a log of small events (bb_events.h), kept in RTC memory until the tablet keeps them
 * through /keep (kind bb.events, docs/antenna-state-contract.md), and the boot token and clock that
 * /keep uses. Nothing goes to flash and nothing else is recorded: a power-on loses what the tablet
 * has not kept, and without the tablet there is no way to read it anyway.
 *
 * - Each boot adds how the previous one ended (power-on, panic, abort, watchdogs, brownout,
 *   restart, deep sleep wake). Other parts add theirs with bb_event().
 * - Once a second the supervisor checks GNSS and IMU data age, IMU temperature and free heap.
 * - GET /blackbox (bench tool, tools/blackbox.py) shows the events and the counters.
 */
#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_http_server.h"

#include "bb_core.h"
#include "bb_events.h"

#define BLACKBOX_ROUTE "/blackbox"

/* Where the once-a-second check reads the parts' state. Any pointer may be NULL (not built). */
typedef struct {
	uint32_t (*gnss_sentences)(void); /* NMEA sentences from the module since boot */
	uint32_t (*imu_samples)(void);    /* IMU samples since boot */
	int16_t (*temp_c10)(void);        /* IMU temperature, 0.1 °C, BB_TEMP_NONE if not known */
	bool (*gnss_resting)(void);       /* the module is asleep or switching on purpose (power policy) */
	bool (*imu_resting)(void);        /* the IMU is armed for motion wake or switching on purpose */
} blackbox_sources_t;

/*
 * Early at boot, before Wi-Fi starts (the boot token needs the RNG's entropy source): opens the log
 * (a new one with a new token after a power-on), starts the clock and records how the last boot
 * ended. Before any task that might crash.
 */
void blackbox_boot(void);

/* Set once, before supervisor_start(). The struct must outlive the program (static). */
void blackbox_set_sources(const blackbox_sources_t *sources);

/* After the Wi-Fi is up: records stations joining and leaving (called by supervisor_start). */
void blackbox_start(void);

/* Once a second, from the supervisor task. */
void blackbox_tick(uint32_t uptime_s);

/* The boot token (/keep `boot`), 0 before blackbox_boot(). */
uint32_t blackbox_boot_token(void);

/* Seconds since power-on (/keep `now` is this mod 65536): the clock of the events. */
uint64_t blackbox_now_s(void);

/* A copy of the log, for /keep. */
void blackbox_log_copy(bb_log_t *out);

/* The tablet kept every event up to seq (/keep ack). Ignored for a seq not kept. */
void blackbox_events_ack(uint32_t seq);

/* Events not kept by the tablet yet, and events dropped from a full ring since power-on. */
void blackbox_events_counts(uint32_t *pending, uint32_t *dropped);

/* GET BLACKBOX_ROUTE: the events not kept yet and the counters, as JSON. */
esp_err_t blackbox_register_http_handlers(httpd_handle_t server);
