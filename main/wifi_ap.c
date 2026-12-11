/*
 * Wi-Fi SoftAP setup and station event processing.
 *
 * Reduced from ESP-IDF's wifi/getting_started/softAP example. The ESP-IDF
 * event callback stays short: it copies station events into a FreeRTOS queue.
 * The application task owns logging and any future connection policy.
 */

#include <stdint.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "lwip/ip4_addr.h"

#include "wifi_ap.h"

static const char *TAG = "wifi_ap";

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
			       int32_t event_id, void *event_data)
{
	if (event_id == WIFI_EVENT_AP_STACONNECTED) {
		const wifi_event_ap_staconnected_t *event = event_data;
		ESP_LOGI(TAG, "station " MACSTR " joined, AID=%d",
			 MAC2STR(event->mac), event->aid);
	} else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
		const wifi_event_ap_stadisconnected_t *event = event_data;
		ESP_LOGI(TAG, "station " MACSTR " left, AID=%d, reason=%d",
			 MAC2STR(event->mac), event->aid, event->reason);
	}
}

static void set_softap_ip(esp_netif_t *ap_netif)
{
	esp_netif_ip_info_t ip_info = { 0 };

	/*
	 * The address comes from menuconfig (CONFIG_STREAM_AP_IP). The ESP32 is
	 * also the gateway of its own network, so the gateway follows the AP
	 * address. An unparseable configured value aborts here at boot.
	 */
	ESP_ERROR_CHECK(esp_netif_str_to_ip4(CONFIG_STREAM_AP_IP, &ip_info.ip));
	ip_info.gw = ip_info.ip;
	IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);

	/*
	 * Restart DHCP after changing the access point address so connected
	 * stations receive addresses in the /24 around CONFIG_STREAM_AP_IP.
	 */
	ESP_ERROR_CHECK(esp_netif_dhcps_stop(ap_netif));
	ESP_ERROR_CHECK(esp_netif_set_ip_info(ap_netif, &ip_info));
	ESP_ERROR_CHECK(esp_netif_dhcps_start(ap_netif));
}

esp_err_t wifi_ap_stack_init(void)
{
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());

	esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
	if (ap_netif == NULL) {
		return ESP_ERR_NO_MEM;
	}
	set_softap_ip(ap_netif);

	wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&config));
	/* Flash keeps only firmware and OTA state: the Wi-Fi driver keeps its config in RAM
	 * (CONFIG_ESP_WIFI_NVS_ENABLED is off too; this holds whatever the sdkconfig says). */
	ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
	ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
							    ESP_EVENT_ANY_ID,
							    &wifi_event_handler,
							    NULL,
							    NULL));

	wifi_config_t wifi_config = {
		.ap = {
			.ssid = CONFIG_STREAM_WIFI_SSID,
			.ssid_len = strlen(CONFIG_STREAM_WIFI_SSID),
			.channel = CONFIG_STREAM_WIFI_CHANNEL,
			.password = CONFIG_STREAM_WIFI_PASSWORD,
			.max_connection = CONFIG_STREAM_MAX_STA_CONNECTIONS,
			.authmode = WIFI_AUTH_WPA2_PSK,
		},
	};

	/*
	 * An empty password intentionally creates an open AP. Non-empty passwords
	 * should contain at least eight characters or esp_wifi_set_config() fails.
	 */
	if (strlen(CONFIG_STREAM_WIFI_PASSWORD) == 0) {
		wifi_config.ap.authmode = WIFI_AUTH_OPEN;
	}

	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
	ESP_ERROR_CHECK(esp_wifi_start());

	ESP_LOGI(TAG, "SoftAP ready: SSID=%s channel=%d IP=%s max_stations=%d",
		 CONFIG_STREAM_WIFI_SSID, CONFIG_STREAM_WIFI_CHANNEL,
		 CONFIG_STREAM_AP_IP, CONFIG_STREAM_MAX_STA_CONNECTIONS);
	/*
	 * Print connection credentials after startup so a technician can configure
	 * a phone or laptop using only the serial monitor. This intentionally exposes
	 * the AP password in logs; remove this line if logs become externally visible.
	 */
	ESP_LOGI(TAG, "SoftAP credentials: SSID=%s password=%s",
		 CONFIG_STREAM_WIFI_SSID,
		 strlen(CONFIG_STREAM_WIFI_PASSWORD) > 0
			 ? CONFIG_STREAM_WIFI_PASSWORD
			 : "<open network>");
	return ESP_OK;
}

