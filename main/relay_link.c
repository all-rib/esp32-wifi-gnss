/*
 * Section relay link (AgroLine plans/section-relays).
 *
 * The tablet sends the sections it wants on as a UDP datagram to
 * RELAY_UDP_PORT, on change and every ~200 ms. The relay task sends the board
 * the matching byte on RS485 - UART_NUM_2, GPIO25 TX / GPIO26 RX / GPIO27 DE,
 * 9600 8N1, DE driven by the UART's RTS in RS485 half-duplex mode - and repeats
 * it every RELAY_REFRESH_MS even when it is 0x00: the board switches its relays
 * off by itself after silence, and its replies are how the tablet learns that
 * a board is there. Each reply says which valves the board actuated; the
 * tablet paints only those (Allan, 2026-11-16).
 *
 * Fail-safe (relay_proto.h): 0x00 at boot before Wi-Fi, after one second
 * without a command, and while an OTA is written.
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "relay_link.h"
#include "relay_proto.h"

#define RELAY_UART UART_NUM_2
#define RELAY_TX_PIN GPIO_NUM_25
#define RELAY_RX_PIN GPIO_NUM_26
#define RELAY_DE_PIN GPIO_NUM_27
#define RELAY_BAUD 9600
#define RELAY_UART_RX_BUFFER 256

#define RELAY_UDP_PORT 5005
#define RELAY_ROUTE "/relays"

/* Repeat period of the byte, and how long a reply may take after it. */
#define RELAY_REFRESH_MS 200
#define RELAY_REPLY_WAIT_MS 50

#define RELAY_TASK_STACK 3072
#define RELAY_TASK_PRIORITY (tskIDLE_PRIORITY + 4)
#define RELAY_UDP_TASK_STACK 3584
#define RELAY_UDP_TASK_PRIORITY (tskIDLE_PRIORITY + 4)

static const char *TAG = "relay_link";

static SemaphoreHandle_t s_lock;
static TaskHandle_t s_relay_task;
static relay_state_t s_state;
static uint8_t s_last_sent;
static uint32_t s_bytes_sent;
static uint32_t s_uart_errors;

static inline uint32_t now_ms(void)
{
	return esp_log_timestamp();
}

static void lock(void)
{
	xSemaphoreTake(s_lock, portMAX_DELAY);
}

static void unlock(void)
{
	xSemaphoreGive(s_lock);
}

static void wake_relay_task(void)
{
	if (s_relay_task != NULL) {
		xTaskNotifyGive(s_relay_task);
	}
}

/* Reads the board's answer to the byte just sent; stops at the first reply. */
static void read_board_reply(void)
{
	const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(RELAY_REPLY_WAIT_MS);

	for (;;) {
		const TickType_t now = xTaskGetTickCount();
		if ((int32_t)(deadline - now) <= 0) {
			return;
		}

		uint8_t byte;
		if (uart_read_bytes(RELAY_UART, &byte, 1, deadline - now) != 1) {
			return;
		}

		lock();
		const uint8_t before = s_state.board;
		const bool had_board = s_state.has_board;
		const bool reply = relay_board_byte(&s_state, byte, now_ms());
		unlock();

		if (!reply) {
			ESP_LOGD(TAG, "ignored 0x%02x from the bus (bit 7 = 0: not a board reply)", byte);
			continue;
		}
		if (!had_board || before != (byte & RELAY_SECTION_BITS)) {
			ESP_LOGI(TAG, "board actuates 0x%02x", byte & RELAY_SECTION_BITS);
		}
		return;
	}
}

static void relay_task(void *arg)
{
	(void)arg;

	for (;;) {
		lock();
		const uint32_t now = now_ms();
		const uint8_t out = relay_output(&s_state, now);
		unlock();

		/* Whatever is waiting belongs to an older exchange. */
		uart_flush_input(RELAY_UART);
		if (uart_write_bytes(RELAY_UART, &out, 1) != 1 ||
		    uart_wait_tx_done(RELAY_UART, pdMS_TO_TICKS(20)) != ESP_OK) {
			s_uart_errors++;
		}
		if (out != s_last_sent || s_bytes_sent == 0) {
			ESP_LOGI(TAG, "board <- 0x%02x", out);
		}
		s_last_sent = out;
		s_bytes_sent++;

		read_board_reply();

		/*
		 * Next byte after the refresh period, or as soon as the command
		 * changes (notification), or when the watchdog drops it.
		 */
		lock();
		uint32_t wait_ms = RELAY_REFRESH_MS;
		const uint32_t expiry = relay_ms_until_expiry(&s_state, now_ms());
		unlock();
		if (expiry > 0 && expiry < wait_ms) {
			wait_ms = expiry;
		}
		ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
	}
}

static void relay_udp_task(void *arg)
{
	(void)arg;

	for (;;) {
		const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
		if (sock < 0) {
			ESP_LOGE(TAG, "udp socket: errno %d", errno);
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}

		struct sockaddr_in local = {
			.sin_family = AF_INET,
			.sin_port = htons(RELAY_UDP_PORT),
			.sin_addr.s_addr = htonl(INADDR_ANY),
		};
		if (bind(sock, (struct sockaddr *)&local, sizeof(local)) != 0) {
			ESP_LOGE(TAG, "udp bind %d: errno %d", RELAY_UDP_PORT, errno);
			close(sock);
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}
		ESP_LOGI(TAG, "udp commands on port %d", RELAY_UDP_PORT);

		for (;;) {
			uint8_t datagram[16];
			struct sockaddr_storage from;
			socklen_t from_len = sizeof(from);
			const int len = recvfrom(sock, datagram, sizeof(datagram), 0,
						 (struct sockaddr *)&from, &from_len);
			if (len < 0) {
				ESP_LOGW(TAG, "udp recv: errno %d", errno);
				break;
			}

			uint8_t status[RELAY_STATUS_LEN];
			lock();
			const uint32_t now = now_ms();
			const uint8_t before = relay_output(&s_state, now);
			const uint8_t command_before = s_state.command;
			const bool expired_before = relay_command_expired(&s_state, now);
			const relay_accept_t result =
				relay_accept_command(&s_state, datagram, (size_t)len, now);
			const uint8_t after = relay_output(&s_state, now);
			relay_build_status(&s_state, now, status);
			unlock();

			if (result == RELAY_MALFORMED) {
				ESP_LOGW(TAG, "dropped a malformed datagram (%d bytes)", len);
				continue;
			}
			if (result == RELAY_ACCEPTED &&
			    (expired_before || command_before != datagram[3])) {
				ESP_LOGI(TAG, "tablet wants 0x%02x", datagram[3]);
			}
			if (after != before) {
				wake_relay_task();
			}
			sendto(sock, status, sizeof(status), 0, (struct sockaddr *)&from, from_len);
		}
		close(sock);
		vTaskDelay(pdMS_TO_TICKS(200));
	}
}

static esp_err_t relays_get_handler(httpd_req_t *req)
{
	char body[384];

	lock();
	const uint32_t now = now_ms();
	const relay_state_t state = s_state;
	const uint8_t out = relay_output(&state, now);
	unlock();

	snprintf(body, sizeof(body),
		 "output=0x%02x\n"
		 "command=0x%02x\n"
		 "seq=%u\n"
		 "command_age_ms=%" PRIu32 "\n"
		 "watchdog=%d\n"
		 "ota_hold=%d\n"
		 "board=0x%02x\n"
		 "board_fresh=%d\n"
		 "board_age_ms=%" PRIu32 "\n"
		 "accepted=%" PRIu32 "\n"
		 "malformed=%" PRIu32 "\n"
		 "stale=%" PRIu32 "\n"
		 "bytes_sent=%" PRIu32 "\n"
		 "board_replies=%" PRIu32 "\n"
		 "ignored_bytes=%" PRIu32 "\n"
		 "last_ignored=0x%02x\n"
		 "uart_errors=%" PRIu32 "\n",
		 out, state.command, state.seq,
		 state.has_command ? (uint32_t)(now - state.command_at) : UINT32_MAX,
		 relay_command_expired(&state, now) ? 1 : 0, state.ota_hold ? 1 : 0,
		 state.board, relay_board_fresh(&state, now) ? 1 : 0,
		 state.has_board ? (uint32_t)(now - state.board_at) : UINT32_MAX,
		 state.accepted, state.malformed, state.stale, s_bytes_sent, state.board_replies,
		 state.ignored_bytes, state.last_ignored, s_uart_errors);

	httpd_resp_set_type(req, "text/plain");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	return httpd_resp_sendstr(req, body);
}

static const httpd_uri_t relays_uri = {
	.uri = RELAY_ROUTE,
	.method = HTTP_GET,
	.handler = relays_get_handler,
};

esp_err_t relay_link_stack_init(void)
{
	const uart_config_t config = {
		.baud_rate = RELAY_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	s_lock = xSemaphoreCreateMutex();
	if (s_lock == NULL) {
		return ESP_ERR_NO_MEM;
	}

	ESP_RETURN_ON_ERROR(uart_driver_install(RELAY_UART, RELAY_UART_RX_BUFFER, 0, 0, NULL, 0),
			    TAG, "driver install");
	ESP_RETURN_ON_ERROR(uart_param_config(RELAY_UART, &config), TAG, "param config");
	ESP_RETURN_ON_ERROR(uart_set_pin(RELAY_UART, RELAY_TX_PIN, RELAY_RX_PIN, RELAY_DE_PIN,
					 UART_PIN_NO_CHANGE),
			    TAG, "set pin");
	ESP_RETURN_ON_ERROR(uart_set_mode(RELAY_UART, UART_MODE_RS485_HALF_DUPLEX), TAG,
			    "rs485 mode");

	/* The task's first byte is 0x00: no command has been accepted yet. */
	if (xTaskCreatePinnedToCore(relay_task, "relay", RELAY_TASK_STACK, NULL,
				    RELAY_TASK_PRIORITY, &s_relay_task, tskNO_AFFINITY) != pdPASS) {
		return ESP_ERR_NO_MEM;
	}
	ESP_LOGI(TAG, "UART2 TX 25 / RX 26 / DE 27, %d 8N1, RS485 half-duplex, refresh %d ms",
		 RELAY_BAUD, RELAY_REFRESH_MS);
	return ESP_OK;
}

esp_err_t relay_link_start_udp_task(void)
{
	if (xTaskCreatePinnedToCore(relay_udp_task, "relay_udp", RELAY_UDP_TASK_STACK, NULL,
				    RELAY_UDP_TASK_PRIORITY, NULL, tskNO_AFFINITY) != pdPASS) {
		return ESP_ERR_NO_MEM;
	}
	return ESP_OK;
}

esp_err_t relay_link_register_http_handlers(httpd_handle_t server)
{
	return httpd_register_uri_handler(server, &relays_uri);
}

void relay_link_set_ota_hold(bool hold)
{
	if (s_lock == NULL) {
		return;
	}
	lock();
	const bool changed = s_state.ota_hold != hold;
	s_state.ota_hold = hold;
	unlock();
	if (changed) {
		ESP_LOGI(TAG, "OTA %s: %s", hold ? "started" : "ended",
			 hold ? "board gets 0x00" : "commands apply again");
		wake_relay_task();
	}
}
