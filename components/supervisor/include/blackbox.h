#pragma once
/*
 * Black box: how each boot ended, and the antenna's state just before, recorded without anyone
 * watching and read later over Wi-Fi (GET /blackbox) or in the boot log.
 *
 * - Every second a snapshot (temperature, heap, Wi-Fi, GNSS and IMU data age, clock) goes into a
 *   ring in RTC memory, which survives a crash, a watchdog reset, a brownout reset, a software
 *   restart and deep sleep. Nothing goes to flash: a power cut loses what the tablet has not kept.
 * - A crash leaves its cause, PC, backtrace and task in RTC memory (ESP-IDF's panic handler is
 *   wrapped). The task watchdog leaves the names of the tasks that stopped feeding it.
 * - At the next boot one record of how the previous boot ended goes to the log and to a ring of
 *   the last BB_RING records in RTC memory (bb_core.h), each with a revision and a "kept" flag for
 *   the tablet (/keep, kind bb.record, docs/antenna-state-contract.md).
 *
 * Crash PCs belong to the image named in the record (its ELF SHA-256 prefix): decode them with
 * tools/blackbox.py and that image's ELF.
 */
#include <stdint.h>

#include "esp_err.h"
#include "esp_http_server.h"

#include "bb_core.h"

#define BLACKBOX_ROUTE "/blackbox"

/* Where the snapshot reads the parts' state. Any pointer may be NULL (that part is not built). */
typedef struct {
	uint32_t (*gnss_sentences)(void); /* NMEA sentences from the module since boot */
	uint32_t (*imu_samples)(void);    /* IMU samples since boot */
	int16_t (*temp_c10)(void);        /* IMU temperature, 0.1 °C, BB_TEMP_NONE if not known */
	uint32_t (*utc)(void);            /* GNSS UTC now, Unix seconds, 0 if not known */
	uint32_t (*stream_clients)(void); /* /stream clients */
} blackbox_sources_t;

/*
 * At boot, right after reset_ctl_boot: records how the previous boot ended, logs it, and starts
 * this boot's RTC ring. Before any task that might crash.
 */
void blackbox_boot(void);

/* Set once, before supervisor_start(). The struct must outlive the program (static). */
void blackbox_set_sources(const blackbox_sources_t *sources);

/* After the Wi-Fi is up: records stations joining and leaving (called by supervisor_start). */
void blackbox_start(void);

/* Once a second, from the supervisor task. */
void blackbox_tick(uint32_t uptime_s);

/* An event from another part (BB_EV_*), any task. */
void blackbox_event(uint8_t code, uint8_t a, int16_t b);

/* GET BLACKBOX_ROUTE: this boot, the records (newest first) and the ended boot's last minute. */
esp_err_t blackbox_register_http_handlers(httpd_handle_t server);
