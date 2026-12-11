/* Supervisor task: see supervisor.h. */
#include "supervisor.h"

#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "blackbox.h"
#include "flash_count.h"
#include "reset_ctl.h"
#include "test_hooks.h"

#define SUPERVISOR_PERIOD_MS 1000
#define SUPERVISOR_STACK 4096 /* the retry starts the GNSS tasks from here */
#define SUPERVISOR_PRIO 2

static const char *TAG = "supervisor";
static void (*s_power_tick)(uint32_t);

void supervisor_set_power_tick(void (*tick)(uint32_t))
{
	s_power_tick = tick;
}

/*
 * The task watchdog resets the ESP (panic) at all times, not only while an OTA image waits for its
 * confirmation: a stuck task then ends in a reset that reset_ctl counts as a crash, instead of an
 * antenna that hangs until someone cuts its power. Only tasks that never wait on the network are
 * subscribed (GNSS, fusion, this one): an HTTP send to a slow tablet may block for seconds.
 */
static void task_wdt_panic_on(void)
{
	esp_task_wdt_config_t config = {
		.timeout_ms = CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000,
		.idle_core_mask = 0,
		.trigger_panic = true,
	};
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0
	config.idle_core_mask |= 1 << 0;
#endif
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1 && CONFIG_FREERTOS_NUMBER_OF_CORES > 1
	config.idle_core_mask |= 1 << 1;
#endif
	const esp_err_t err = esp_task_wdt_reconfigure(&config);
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "task watchdog panic not applied: %s", esp_err_to_name(err));
	}
}

static void supervisor_task(void *arg)
{
	ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
	TickType_t last = xTaskGetTickCount();
	for (;;) {
		esp_task_wdt_reset();
		test_hooks_point(TH_TASK_SUPERVISOR, 0, 0);
		vTaskDelayUntil(&last, pdMS_TO_TICKS(SUPERVISOR_PERIOD_MS));
		const uint32_t uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
		reset_ctl_tick(uptime_s);
		blackbox_tick(uptime_s);
		flash_count_tick(uptime_s);
		if (s_power_tick) {
			s_power_tick(uptime_s);
		}
	}
}

esp_err_t supervisor_start(void)
{
	task_wdt_panic_on();
	blackbox_start();
	return xTaskCreatePinnedToCore(supervisor_task, "supervisor", SUPERVISOR_STACK, NULL, SUPERVISOR_PRIO, NULL,
				       tskNO_AFFINITY) == pdPASS
		       ? ESP_OK
		       : ESP_ERR_NO_MEM;
}
