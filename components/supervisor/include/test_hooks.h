#pragma once
/*
 * Bench test hooks (CONFIG_POWER_TEST_HOOKS, test builds only): faults on demand for the
 * unattended bench routine (plans/power-saving/BENCH-RIG.md). Without the option every function
 * here is an empty inline and nothing is registered.
 *
 * POST /test?action=...
 *   state                              the armed hooks, as text
 *   clear                              disarm everything
 *   panic                              esp_system_abort("test panic") 300 ms after the answer
 *   hang&task=gnss_uart|fusion|supervisor
 *                                      that task stops feeding the task watchdog (this boot only)
 *   crash&part=imu|gnss&count=N&after=S
 *                                      the part's task aborts S s after the part starts, in each
 *                                      of the next N boots that run it, from the next boot on (not
 *                                      the one that armed it). The count is kept in RTC memory,
 *                                      which survives a panic; an EN reset or a power cut clears it
 *   mount                              the fusion takes a fixed mount as if it had just converged
 *                                      (the bench cannot drive): learned now, offered to the tablet
 *                                      on /keep as imu.mount after it stayed in use 120 s
 */
#include <stdint.h>

#include "esp_err.h"
#include "esp_http_server.h"
#include "sdkconfig.h"

typedef enum {
	TH_TASK_GNSS_UART,
	TH_TASK_FUSION,
	TH_TASK_SUPERVISOR,
	TH_TASKS,
} th_task_t;

#if CONFIG_POWER_TEST_HOOKS
/*
 * Called once per loop by each hooked task. part: RP_PART_* the task belongs to (0 for none);
 * part_up_s: seconds since that part started in this boot. Does not return when a hook fires.
 */
void test_hooks_point(th_task_t task, uint8_t part, uint32_t part_up_s);

esp_err_t test_hooks_register_http_handlers(httpd_handle_t server);

/* What `action=mount` calls (gnss_fusion_test_mount in fusion builds). Set once at boot. */
void test_hooks_set_mount(esp_err_t (*inject)(void));
#else
static inline void test_hooks_point(th_task_t task, uint8_t part, uint32_t part_up_s)
{
	(void)task;
	(void)part;
	(void)part_up_s;
}

static inline esp_err_t test_hooks_register_http_handlers(httpd_handle_t server)
{
	(void)server;
	return ESP_OK;
}
#endif
