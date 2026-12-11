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
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "app_version.h"
#include "generic_task.h"
#include "gnss.h"
#include "http_stream.h"
#include "log_stream.h"
#include "ota_update.h"
#include "relay_link.h"
#include "wifi_ap.h"

#ifdef GNSS_SERIAL_SELFTEST
void gnss_serial_selftest_start(void);
#endif

static const char *TAG = "app_main";

static void init_nvs(void)
{
	esp_err_t err = nvs_flash_init();

	/*
	 * These errors require rebuilding NVS after a partition-table or ESP-IDF
	 * change. Recovery clears the saved BeiDou choice, so the firmware default
	 * applies until an operator saves a new choice.
	 */
	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		err = nvs_flash_init();
	}

	ESP_ERROR_CHECK(err);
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

void app_main(void)
{
	/*
	 * Install the log capture hook before anything else logs. It only swaps a
	 * function pointer, so it has no init-order dependency, and capturing from
	 * the first line keeps GET /log close to what a serial monitor attached at
	 * power-on would have shown.
	 */
	ESP_ERROR_CHECK(log_stream_stack_init());

	/*
	 * Right after the log hook, before NVS, Wi-Fi and GNSS: a newly booted OTA
	 * image starts its rollback timer here, so an image that hangs in any later
	 * init still reboots back into the previous one.
	 */
	ESP_ERROR_CHECK(ota_update_stack_init());

	init_nvs();

	/*
	 * Section relays before Wi-Fi: the board's first byte is 0x00, and it
	 * keeps getting 0x00 until the tablet asks for sections.
	 */
	ESP_ERROR_CHECK(relay_link_stack_init());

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
	ESP_ERROR_CHECK(gnss_stack_start_tasks());
	ESP_ERROR_CHECK(http_stream_start_tasks());
	ESP_ERROR_CHECK(log_stream_start_task());
	ESP_ERROR_CHECK(relay_link_start_udp_task());

	log_chip_info();

	/* Mirrors the *_start_task calls above; update both together. */
	ESP_LOGI(TAG, "tasks: led,ota,gnss,http_stream,log_stream,relay,relay_udp");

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
