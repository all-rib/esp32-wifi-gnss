#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_http_server.h"

/* Boot before Wi-Fi; the supervisor calls the policy once a second. */
void power_save_init(void);
void power_save_tick(uint32_t uptime_s);
esp_err_t power_save_register_http_handlers(httpd_handle_t server);

/* Atomic exclusion against the final deep-sleep commit. A successful OTA keeps
 * the hold until reboot; failed uploads release it. Pending confirmation also inhibits sleep. */
bool power_save_ota_begin(void);
void power_save_ota_end(void);
