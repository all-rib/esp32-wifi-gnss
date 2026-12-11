#pragma once
/*
 * Supervisor task: one loop, once a second. Today it drives the reset controller (stable mark,
 * retries of parts that are off). It never touches a peripheral: the GNSS tasks own the UART and
 * the fusion task owns I2C.
 */
#include "esp_err.h"
#include <stdint.h>

/* Optional application policy, called once a second. Set before starting the task. */
void supervisor_set_power_tick(void (*tick)(uint32_t uptime_s));

/* Starts the task. Call after reset_ctl_boot() and reset_ctl_set_starter(). */
esp_err_t supervisor_start(void);
