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
esp_err_t gnss_stack_start_tasks(void);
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
 * Saves the BeiDou choice in NVS (GNSS_BEIDOU_CHOICE_DEFAULT erases it) and
 * reconfigures the module, waiting up to `timeout` for the result. *status is
 * filled in every case except ESP_ERR_INVALID_STATE.
 *
 *   ESP_OK                 saved and confirmed by the module
 *   ESP_ERR_INVALID_STATE  another configuration pass is running (nothing saved)
 *   ESP_FAIL / ESP_ERR_TIMEOUT
 *                          saved, but the module did not confirm (yet); the
 *                          boot pass reapplies it
 *   other                  saving to NVS failed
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
 * POST /gnss/settings: merges present[] values into the stored set (or resets
 * it to the firmware defaults), saves it in NVS, applies it and reads back.
 *   ESP_OK                 every key read back equals the stored set
 *   ESP_FAIL / ESP_ERR_TIMEOUT
 *                          saved, but not (yet) confirmed by the module
 *   ESP_ERR_INVALID_STATE  a configuration pass is running; nothing saved (409)
 *   other                  saving to NVS failed
 */
esp_err_t gnss_settings_apply(const uint32_t *values, const bool *present, bool reset,
			      uint32_t filter_index, bool filter_present,
			      TickType_t timeout, gnss_settings_snapshot_t *snapshot);
