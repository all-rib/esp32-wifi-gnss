#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include "gnss_config_text.h"

#define GNSS_NMEA_MAX_SENTENCE_LEN 128
#define GNSS_PUBLICATION_MAX_LEN (GNSS_NMEA_MAX_SENTENCE_LEN * 2)

/*
 * A publication contains the original selected GGA and RMC bytes. Parsing is
 * used only to decide which pair to publish; the HTTP body remains raw NMEA.
 */
typedef struct {
	uint32_t sequence;
	uint16_t len;
	int hdop_milli;
	uint8_t data[GNSS_PUBLICATION_MAX_LEN];
} gnss_publication_t;

typedef struct {
	bool detected;
	int baud_rate;
} gnss_loopback_result_t;

esp_err_t gnss_stack_init(void);
/* Starts the GNSS tasks and the fusion (when its part is on, see reset_ctl). Runs once; a second
 * call (the safe-mode retry) does nothing. */
esp_err_t gnss_stack_start_tasks(void);
/* Starts the fusion alone, for its safe-mode retry while the GNSS tasks run (no-op without
 * CONFIG_GNSS_FUSION). */
esp_err_t gnss_start_fusion(void);
/* Checksum-valid NMEA sentences received from the module since boot (wraps). Any task. */
uint32_t gnss_link_sentences(void);
bool gnss_publication_receive(gnss_publication_t *publication, TickType_t ticks_to_wait);

/*
 * A single HTTP writer can temporarily replace UART2 as the parser input.
 * The same checksum, pairing, HDOP selection, timer, and publication path is
 * used for both sources so mock files exercise the real GNSS pipeline.
 */
esp_err_t gnss_input_override_begin(void);
esp_err_t gnss_input_override_feed(const uint8_t *data, size_t len);
void gnss_input_override_end(void);

/*
 * Sends a known byte sequence on UART2 TX and reads it back on UART2 RX. A
 * caller-supplied timeout guards mutex acquisition; the loopback echo itself
 * uses a fixed 100 ms window per baud rate. Returns the first baud rate at
 * which the echo matched, or .detected=false if no baud rate echoed correctly.
 */
gnss_loopback_result_t gnss_uart_loopback_test(TickType_t timeout_ticks);

/*
 * u-blox M10 configuration state for GET /gnss/config (see gnss_m10.c for the
 * settings table and README "GNSS module configuration" for the behavior).
 */
void gnss_config_status_get(gnss_config_status_t *status);

/*
 * Sets the BeiDou choice in the kept set (GNSS_BEIDOU_CHOICE_DEFAULT puts the
 * Kconfig default back) and reconfigures the module, waiting up to `timeout`
 * for the result. *status is filled in every case except ESP_ERR_INVALID_STATE.
 *
 *   ESP_OK                 kept and confirmed by the module
 *   ESP_ERR_INVALID_STATE  another configuration pass is running (nothing kept)
 *   ESP_FAIL / ESP_ERR_TIMEOUT
 *                          kept, but the module did not confirm (yet); the
 *                          boot pass reapplies it
 *   ESP_ERR_NO_MEM         no memory for the request
 */
esp_err_t gnss_config_beidou_set(gnss_beidou_choice_t choice, TickType_t timeout,
				 gnss_config_status_t *status);

/*
 * GET /gnss/settings: reads every catalog key from the module's RAM now.
 *   ESP_OK                 module answered; snapshot holds the values
 *   ESP_FAIL               module did not answer (snapshot->module = not_responding)
 *   ESP_ERR_INVALID_STATE  a configuration pass is running (409)
 *   ESP_ERR_TIMEOUT        no answer in time, or no module locked yet
 */
esp_err_t gnss_settings_read(gnss_settings_snapshot_t *snapshot, TickType_t timeout);

/*
 * POST /gnss/settings: merges present[] values into the kept set (or resets
 * it to the firmware defaults), keeps it in RAM plus a sealed copy in RTC memory
 * (never in flash), applies it and reads back. After a power-on the firmware
 * defaults apply until the tablet sends its set again.
 *   ESP_OK                 every key read back equals the kept set
 *   ESP_FAIL / ESP_ERR_TIMEOUT
 *                          kept, but not (yet) confirmed by the module
 *   ESP_ERR_INVALID_STATE  a configuration pass is running; nothing kept (409)
 */
esp_err_t gnss_settings_apply(const uint32_t *values, const bool *present, bool reset,
			      uint32_t filter_index, bool filter_present,
			      TickType_t timeout, gnss_settings_snapshot_t *snapshot);

/* Asynchronous power requests, executed by the GNSS configuration task. */
typedef struct {
    bool busy, asleep, ready;
    esp_err_t result;
    uint32_t sentences;
} gnss_power_status_t;
esp_err_t gnss_power_request(bool asleep);
void gnss_power_status(gnss_power_status_t *status);

/*
 * Every satellite the M10 knows or tracks (UBX-NAV-SAT, polled on request). GGA's satellite
 * field stops at 12; this is the full list, with the ones used in the fix flagged.
 */
#define GNSS_SATS_MAX 42 /* NAV-SAT payload 8 + 12 per satellite must fit UBX_RX_MAX_PAYLOAD (512) */
typedef struct {
    uint8_t gnss_id; /* 0 GPS, 1 SBAS, 2 Galileo, 3 BeiDou, 5 QZSS, 6 GLONASS */
    uint8_t sv_id;
    uint8_t cno;     /* dBHz, 0 = no signal */
    int8_t elev;     /* degrees, outside -90..90 = unknown */
    int16_t azim;    /* degrees */
    uint8_t quality; /* NAV-SAT qualityInd 0..7 */
    bool used;       /* used in the navigation solution */
} gnss_sat_t;
typedef struct {
    uint32_t itow_ms;
    uint32_t age_ms;  /* since the reply arrived */
    uint8_t count;
    gnss_sat_t sat[GNSS_SATS_MAX];
} gnss_sats_t;
/*
 * Polls UBX-NAV-SAT and waits for the reply. Never wakes a sleeping module.
 *   ESP_OK                 *sats filled
 *   ESP_ERR_INVALID_STATE  module asleep, configuring or not linked yet (HTTP 409)
 *   ESP_ERR_TIMEOUT        no reply in time (more than GNSS_SATS_MAX satellites is dropped too)
 */
esp_err_t gnss_sats_read(gnss_sats_t *sats, TickType_t timeout);
