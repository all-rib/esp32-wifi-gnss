/*
 * THROWAWAY - section-relays Phase 1 bench gate (branch relay-bench-scratch, never merge).
 *
 * UART_NUM_2 on GPIO25 TX / GPIO26 RX, DE on GPIO27 driven by the UART's RTS in RS485
 * half-duplex mode, 9600 8N1. Sends a counter byte (bit 7 = 0, a command) every ~100 ms so a
 * USB-UART listener on GPIO25 can show whether anything else leaves the pin between power-on
 * and the first counter byte, and whether the stream stays continuous through an OTA or a
 * /gnss/settings save. Anything received on GPIO26 is logged.
 */
#include <inttypes.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "relay_bench.h"

#define RELAY_BENCH_PORT UART_NUM_2
#define RELAY_BENCH_TX GPIO_NUM_25
#define RELAY_BENCH_RX GPIO_NUM_26
#define RELAY_BENCH_DE GPIO_NUM_27
#define RELAY_BENCH_BAUD 9600
#define RELAY_BENCH_PERIOD_MS 100

static const char *TAG = "relay_bench";

static void relay_bench_task(void *arg)
{
	uint32_t sent = 0;
	uint8_t rx[16];

	(void)arg;
	for (;;) {
		const uint8_t command = (uint8_t)(sent & 0x7F);

		uart_write_bytes(RELAY_BENCH_PORT, &command, 1);
		uart_wait_tx_done(RELAY_BENCH_PORT, pdMS_TO_TICKS(20));
		if (sent == 0) {
			ESP_LOGI(TAG, "first byte 0x%02x at %" PRIu32 " ms after boot", command,
				 esp_log_timestamp());
		} else if (sent % 50 == 0) {
			ESP_LOGI(TAG, "sent %" PRIu32 " bytes, last 0x%02x", sent + 1, command);
		}
		sent++;

		/* The read timeout is also the send period. */
		const int n = uart_read_bytes(RELAY_BENCH_PORT, rx, sizeof(rx),
					      pdMS_TO_TICKS(RELAY_BENCH_PERIOD_MS));
		for (int i = 0; i < n; i++) {
			ESP_LOGI(TAG, "rx 0x%02x", rx[i]);
		}
	}
}

esp_err_t relay_bench_start(void)
{
	const uart_config_t config = {
		.baud_rate = RELAY_BENCH_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	ESP_RETURN_ON_ERROR(uart_driver_install(RELAY_BENCH_PORT, 256, 0, 0, NULL, 0), TAG,
			    "driver install");
	ESP_RETURN_ON_ERROR(uart_param_config(RELAY_BENCH_PORT, &config), TAG, "param config");
	ESP_RETURN_ON_ERROR(uart_set_pin(RELAY_BENCH_PORT, RELAY_BENCH_TX, RELAY_BENCH_RX,
					 RELAY_BENCH_DE, UART_PIN_NO_CHANGE),
			    TAG, "set pin");
	ESP_RETURN_ON_ERROR(uart_set_mode(RELAY_BENCH_PORT, UART_MODE_RS485_HALF_DUPLEX), TAG,
			    "rs485 mode");

	if (xTaskCreatePinnedToCore(relay_bench_task, "relay_bench", 3072, NULL,
				    tskIDLE_PRIORITY + 3, NULL, tskNO_AFFINITY) != pdPASS) {
		return ESP_ERR_NO_MEM;
	}
	ESP_LOGI(TAG, "UART2 TX 25 / RX 26 / DE 27, 9600 8N1, RS485 half-duplex, counter every %d ms",
		 RELAY_BENCH_PERIOD_MS);
	return ESP_OK;
}
