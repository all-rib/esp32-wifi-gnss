#pragma once

#include <stdbool.h>

#include "esp_err.h"
#include "esp_http_server.h"

/*
 * Section relay link: tablet -> UDP -> this antenna -> RS485 -> relay board.
 * Protocol and fail-safe rules: relay_proto.h.
 */

/* UART and its task. Call before Wi-Fi: the board hears 0x00 first. */
esp_err_t relay_link_stack_init(void);

/* UDP listener for the tablet's commands. Call once the network stack is up. */
esp_err_t relay_link_start_udp_task(void);

/* GET /relays: the link's state as key=value lines. */
esp_err_t relay_link_register_http_handlers(httpd_handle_t server);

/* While an OTA is written the board gets 0x00, whatever the tablet asks. */
void relay_link_set_ota_hold(bool hold);
