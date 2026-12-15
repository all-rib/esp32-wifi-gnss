/*
 * Application entry point.
 *
 * Each subsystem has an initialization function and one or more FreeRTOS
 * tasks. Keeping resource creation separate from task startup makes ownership
 * explicit and gives future subsystems a small template to follow.
 */

#include <inttypes.h>
#include <string.h>

#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_flash.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_system.h"
#include "sdkconfig.h"

#include "app_version.h"
#include "blackbox.h"
#include "flash_count.h"
#include "generic_task.h"
#include "gnss.h"
#if CONFIG_GNSS_FUSION
#include "gnss_fusion.h"
#endif
#include "http_stream.h"
#include "keep.h"
#include "log_stream.h"
#include "ota_update.h"
#include "reset_ctl.h"
#include "supervisor.h"
#include "power_save.h"
#include "test_hooks.h"
#include "wifi_ap.h"

#ifdef GNSS_SERIAL_SELFTEST
void gnss_serial_selftest_start(void);
#endif

static const char *TAG = "app_main";

/* Parts the antenna can run without (reset_ctl): the GNSS tasks, and the fusion when built. */
#if CONFIG_GNSS_FUSION
#define APP_PARTS (RP_PART_GNSS | RP_PART_IMU)
#else
#define APP_PARTS RP_PART_GNSS
#endif

/* Starts parts that were off after a crash loop, for their retry (supervisor task). */
static void start_parts(uint8_t parts)
{
	if (parts & RP_PART_GNSS) {
		ESP_ERROR_CHECK(gnss_stack_start_tasks()); /* the fusion too, when its part is on */
	} else if (parts & RP_PART_IMU) {
		ESP_ERROR_CHECK(gnss_start_fusion());
	}
}

/*
 * Print the hardware identity once at boot. The hardware test harness parses
 * these lines from the UART transcript into its verbose batch log, so the
 * "key: value" shape must stay stable.
 */
static void log_chip_info(void)
{
	esp_chip_info_t chip_info;
	uint32_t flash_size = 0;
	char features[48] = "";

	esp_chip_info(&chip_info);
	if (chip_info.features & CHIP_FEATURE_WIFI_BGN) {
		strlcat(features, "WiFi/", sizeof(features));
	}
	if (chip_info.features & CHIP_FEATURE_BT) {
		strlcat(features, "BT/", sizeof(features));
	}
	if (chip_info.features & CHIP_FEATURE_BLE) {
		strlcat(features, "BLE/", sizeof(features));
	}
	if (chip_info.features & CHIP_FEATURE_IEEE802154) {
		strlcat(features, "802.15.4/", sizeof(features));
	}
	size_t features_len = strlen(features);
	if (features_len > 0) {
		features[features_len - 1] = '\0';
	}

	ESP_LOGI(TAG, "chip: %s rev=v%d.%d cores=%d features=%s",
		 CONFIG_IDF_TARGET,
		 chip_info.revision / 100, chip_info.revision % 100,
		 chip_info.cores, features);

	if (esp_flash_get_size(NULL, &flash_size) == ESP_OK) {
		ESP_LOGI(TAG, "flash: %" PRIu32 "MB %s",
			 flash_size / (uint32_t)(1024 * 1024),
			 (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
	} else {
		ESP_LOGW(TAG, "flash: size query failed");
	}

	ESP_LOGI(TAG, "min free heap: %" PRIu32 " bytes", esp_get_minimum_free_heap_size());
}

/* The power policy put the module to sleep, or is switching it: not "GNSS silent". */
static bool gnss_resting(void)
{
	gnss_power_status_t st;
	gnss_power_status(&st);
	return st.asleep || st.busy;
}

#if CONFIG_GNSS_FUSION
/* The IMU is armed for motion wake (no samples) or switching: not "IMU silent". */
static bool imu_resting(void)
{
	fusion_power_status_t st;
	gnss_fusion_power_status(&st);
	return st.busy || st.mode == FUSION_POWER_ARMED;
}
#endif

/* What the black box checks once a second. */
static const blackbox_sources_t BLACKBOX_SOURCES = {
	.gnss_sentences = gnss_link_sentences,
	.gnss_resting = gnss_resting,
#if CONFIG_GNSS_FUSION
	.imu_samples = gnss_fusion_imu_samples,
	.temp_c10 = gnss_fusion_temp_c10,
	.imu_resting = imu_resting,
#endif
};

void app_main(void)
{
	/*
	 * Before anything can write the flash: the write counter learns which ranges an OTA update
	 * may write (flash_count.h). It only reads the partition table and logs one line.
	 */
	flash_count_init();

	/*
	 * Install the log capture hook before anything else logs. It only swaps a
	 * function pointer, so it has no init-order dependency, and capturing from
	 * the first line keeps GET /log close to what a serial monitor attached at
	 * power-on would have shown.
	 */
	ESP_ERROR_CHECK(log_stream_stack_init());

	/*
	 * Right after the log hook, before Wi-Fi and GNSS: a newly booted OTA
	 * image starts its rollback timer here, so an image that hangs in any later
	 * init still reboots back into the previous one.
	 */
	ESP_ERROR_CHECK(ota_update_stack_init());

	/*
	 * No NVS: the flash holds only firmware and OTA state. What must outlive a
	 * reset is in RTC memory (reset record, event log, /keep items, GNSS set,
	 * IMU mount); the tablet keeps what must outlive a power-on (/keep).
	 *
	 * The event log first (before Wi-Fi: the boot token needs the RNG's
	 * entropy source): how the last boot ended, then this boot's events.
	 */
	blackbox_boot();
	blackbox_set_sources(&BLACKBOX_SOURCES);
	if (ota_update_confirmation_pending()) {
		bb_event(BB_EV_OTA_RECEIVED);
	}
	keep_boot(); /* bound to the boot token */
#if CONFIG_GNSS_FUSION
	keep_register(KEEP_IMU_MOUNT, gnss_fusion_mount_restore); /* wanted after a power-on */
#if CONFIG_POWER_TEST_HOOKS
	test_hooks_set_mount(gnss_fusion_test_mount);
#endif
#endif

	/*
	 * Before any part starts: after a crash loop the reset controller keeps
	 * the GNSS and/or fusion off, so the AP, HTTP, OTA and /log below stay
	 * reachable whatever those parts do.
	 */
	reset_ctl_boot(APP_PARTS);
	reset_ctl_set_starter(start_parts);
	power_save_init();

	/*
	 * Start the LED indicator early so its five-blink startup sequence runs while
	 * the remaining stacks initialize. The GNSS init task performs UART setup and
	 * baud scan later so a disconnected device cannot delay Wi-Fi or HTTP.
	 */
	ESP_ERROR_CHECK(generic_stack_init());
	ESP_ERROR_CHECK(generic_stack_start_task());

	ESP_ERROR_CHECK(wifi_ap_stack_init());
	ESP_ERROR_CHECK(gnss_stack_init());
	ESP_ERROR_CHECK(http_stream_stack_init());

	/*
	 * Start the OTA worker before SoftAP begins accepting clients. A newly
	 * booted OTA image may be awaiting explicit remote confirmation.
	 */
	ESP_ERROR_CHECK(ota_update_start_task());
	if (reset_ctl_part_on(RP_PART_GNSS)) {
		ESP_ERROR_CHECK(gnss_stack_start_tasks());
	}
	ESP_ERROR_CHECK(http_stream_start_tasks());
	ESP_ERROR_CHECK(log_stream_start_task());
	ESP_ERROR_CHECK(supervisor_start());

	log_chip_info();

	/* Mirrors the *_start_task calls above; update both together. */
	ESP_LOGI(TAG, "tasks: led,ota,%shttp_stream,log_stream,supervisor",
		 reset_ctl_part_on(RP_PART_GNSS) ? "gnss," : "");

	uint8_t mac[6];
	ESP_ERROR_CHECK(esp_efuse_mac_get_default(mac));
	ESP_LOGI(TAG, "chip MAC: %02x:%02x:%02x:%02x:%02x:%02x",
		 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
	ESP_LOGI(TAG, "version:%s", app_version_string());
	ESP_LOGI(TAG, APP_BOOT_NORMAL_MARKER);
#ifdef GNSS_SERIAL_SELFTEST
	gnss_serial_selftest_start();
#endif
}
