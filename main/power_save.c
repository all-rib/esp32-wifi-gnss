/* Motion-based policy. UART and I2C are operated asynchronously by their owners. */
#include "power_save.h"
#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_pm.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "app_version.h"
#include "generic_task.h"
#include "gnss.h"
#include "gnss_fusion.h"
#include "ota_update.h"
#include "supervisor.h"

#define REST_S 300u
#define SLEEP_S 1200u
#define TRANSITION_TIMEOUT_S 30u
#define MOTION_PIN GPIO_NUM_32
#if CONFIG_POWER_SAVE && CONFIG_GNSS_FUSION && CONFIG_GNSS_FUSION_IMU_MPU6050
#define HAVE_MOTION_POWER 1
#else
#define HAVE_MOTION_POWER 0
#endif

typedef enum { ACTIVE, STOP_GNSS, STOP_IMU, REST, ARM_IMU, SLEEP_PENDING,
               WAKE_GNSS, WAKE_IMU } power_state_t;
static const char *const STATES[] = { "ACTIVE", "REST_GNSS", "REST_IMU", "REST",
                                    "ARMING_WAKE", "SLEEP_PENDING", "WAKE_GNSS", "WAKE_IMU" };
typedef struct {
    power_state_t state;
    uint32_t uptime_s, idle_s, motion_mg, last_sample_s;
    uint32_t peak_mg, last_motion_mg, motion_events;
    bool motion_source, ota_hold, m10_backup;
    int error;
    const char *reason;
} public_status_t;
static public_status_t s_public = { .reason = "starting" };
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_ota_hold, s_committing_sleep;
static const char *TAG = "power";

static esp_err_t s_pm_error;
#if HAVE_MOTION_POWER
static bool s_hold_client;
static power_state_t s_state;
static uint32_t s_since, s_last_motion, s_stop_count;
static bool s_sent;
static esp_err_t s_error;
static void enter(power_state_t next, uint32_t now)
{
    ESP_LOGI(TAG, "%s -> %s (idle %lu s)", STATES[s_state], STATES[next],
             (unsigned long)(now - s_last_motion));
    s_state = next;
    s_since = now;
    s_sent = false;
}
static void recover(uint32_t now, esp_err_t error)
{
    s_error = error;
    s_last_motion = now; /* an unsuccessful transition never loops straight back to sleep */
    enter(WAKE_GNSS, now);
}
#endif

bool power_save_ota_begin(void)
{
    taskENTER_CRITICAL(&s_lock);
    const bool ok = !s_committing_sleep && !s_ota_hold;
    if (ok) s_ota_hold = true;
    taskEXIT_CRITICAL(&s_lock);
    return ok;
}
void power_save_ota_end(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_ota_hold = false;
    taskEXIT_CRITICAL(&s_lock);
}

void power_save_init(void)
{
#if CONFIG_POWER_SAVE
    /* Configure before Wi-Fi starts. Never switch through 240 MHz at runtime. */
    const esp_pm_config_t pm = { .max_freq_mhz = 160, .min_freq_mhz = 80, .light_sleep_enable = false };
    s_pm_error = esp_pm_configure(&pm);
    ESP_LOGI(TAG, "DFS 160/80 MHz: %s", esp_err_to_name(s_pm_error));
#endif
#if HAVE_MOTION_POWER
    /* ext0 leaves the pad in RTC mode after deep sleep. Restore a pulled input. */
    rtc_gpio_deinit(MOTION_PIN);
    gpio_set_direction(MOTION_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(MOTION_PIN, GPIO_PULLDOWN_ONLY);
    nvs_handle_t h;
    uint8_t hold = 0;
    if (nvs_open("power", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "hold_client", &hold);
        nvs_close(h);
    }
    s_hold_client = hold != 0;
    ESP_LOGI(TAG, "REST at 300 s, sleep at 1200 s without motion; wake GPIO32; boot=%s",
             (esp_sleep_get_wakeup_causes() & (1u << ESP_SLEEP_WAKEUP_EXT0)) != 0 ? "motion" : "normal");
#endif
    supervisor_set_power_tick(power_save_tick);
}

void power_save_tick(uint32_t now)
{
    taskENTER_CRITICAL(&s_lock);
    const bool ota = s_ota_hold;
    taskEXIT_CRITICAL(&s_lock);
    public_status_t pub = { .uptime_s = now, .state = ACTIVE,
        .ota_hold = ota || ota_update_confirmation_pending(), .error = s_pm_error,
        .reason = CONFIG_POWER_SAVE ? "no_mpu_fusion" : "disabled" };
#if HAVE_MOTION_POWER
    fusion_power_status_t imu;
    gnss_power_status_t gnss;
    gnss_fusion_power_status(&imu);
    gnss_power_status(&gnss);
    if (!s_last_motion || !imu.available || pub.ota_hold ||
        (s_hold_client && generic_stream_clients())) s_last_motion = now;
    if (imu.last_motion_s > s_last_motion) s_last_motion = imu.last_motion_s;
    const uint32_t idle = now - s_last_motion;
    pub.motion_source = imu.available;
    pub.motion_mg = imu.motion_mg;
    pub.peak_mg = imu.peak_mg;
    pub.last_motion_mg = imu.last_motion_mg;
    pub.motion_events = imu.motion_events;
    pub.last_sample_s = imu.last_sample_s;
    pub.m10_backup = gnss.asleep;
    pub.idle_s = idle;
    pub.reason = pub.ota_hold ? "ota" : !imu.available ? "no_motion_samples" :
        s_error != ESP_OK ? "recovering" : "motion_timer";
    /* A moving board, a lost motion source, or an OTA cancels any sleep preparation. */
    if (s_state >= STOP_GNSS && s_state <= SLEEP_PENDING &&
        (idle < REST_S || !imu.available || pub.ota_hold)) recover(now, ESP_OK);
    switch (s_state) {
    case ACTIVE:
        if (imu.available && !pub.ota_hold && idle >= REST_S && gnss.ready && !imu.busy && !s_pm_error)
            enter(STOP_GNSS, now);
        break;
    case STOP_GNSS:
        if (!s_sent) {
            s_stop_count = gnss.sentences;
            s_sent = gnss_power_request(true) == ESP_OK;
        } else if (!gnss.busy) {
            if (gnss.result != ESP_OK || !gnss.asleep) recover(now, gnss.result ?: ESP_FAIL);
            else if (now - s_since >= 3 && gnss.sentences == s_stop_count) enter(STOP_IMU, now);
            else if (now - s_since >= 5) recover(now, ESP_FAIL);
            s_stop_count = gnss.sentences;
        }
        if (now - s_since > TRANSITION_TIMEOUT_S) recover(now, ESP_ERR_TIMEOUT);
        break;
    case STOP_IMU:
        if (!s_sent) s_sent = gnss_fusion_power_request(FUSION_POWER_REST) == ESP_OK;
        else if (!imu.busy) {
            if (imu.result != ESP_OK) recover(now, imu.result);
            else enter(REST, now);
        }
        if (now - s_since > TRANSITION_TIMEOUT_S) recover(now, ESP_ERR_TIMEOUT);
        break;
    case REST:
        if (idle >= SLEEP_S) enter(ARM_IMU, now);
        break;
    case ARM_IMU:
        if (!s_sent) s_sent = gnss_fusion_power_request(FUSION_POWER_ARMED) == ESP_OK;
        else if (!imu.busy) {
            if (imu.result != ESP_OK) recover(now, imu.result);
            else if (gpio_get_level(MOTION_PIN)) recover(now, ESP_OK);
            else enter(SLEEP_PENDING, now);
        }
        if (now - s_since > TRANSITION_TIMEOUT_S) recover(now, ESP_ERR_TIMEOUT);
        break;
    case SLEEP_PENDING:
        if (gpio_get_level(MOTION_PIN)) {
            recover(now, ESP_OK);
        } else if (now - s_since >= 5) {
            /* Exclude uploads atomically, including one arriving on the other core. */
            taskENTER_CRITICAL(&s_lock);
            const bool can_sleep = !s_ota_hold;
            if (can_sleep) s_committing_sleep = true;
            taskEXIT_CRITICAL(&s_lock);
            if (!can_sleep || ota_update_confirmation_pending()) {
                taskENTER_CRITICAL(&s_lock);
                s_committing_sleep = false;
                taskEXIT_CRITICAL(&s_lock);
                recover(now, ESP_OK);
                break;
            }
            esp_err_t err = esp_sleep_enable_ext0_wakeup(MOTION_PIN, 1);
            if (err == ESP_OK) err = rtc_gpio_pullup_dis(MOTION_PIN);
            if (err == ESP_OK) err = rtc_gpio_pulldown_en(MOTION_PIN);
            if (err == ESP_OK && !rtc_gpio_get_level(MOTION_PIN)) {
                ESP_LOGI(TAG, "deep sleep: idle %lu s; motion wakes GPIO32; Wi-Fi/HTTP offline",
                         (unsigned long)idle);
                esp_deep_sleep_start();
            }
            taskENTER_CRITICAL(&s_lock);
            s_committing_sleep = false;
            taskEXIT_CRITICAL(&s_lock);
            rtc_gpio_deinit(MOTION_PIN);
            gpio_set_direction(MOTION_PIN, GPIO_MODE_INPUT);
            gpio_set_pull_mode(MOTION_PIN, GPIO_PULLDOWN_ONLY);
            recover(now, err);
        }
        break;
    case WAKE_GNSS:
        if (!s_sent) s_sent = gnss_power_request(false) == ESP_OK;
        else if (!gnss.busy) {
            if (gnss.result != ESP_OK) s_error = gnss.result;
            enter(WAKE_IMU, now); /* always restore the motion source too */
        }
        if (now - s_since > TRANSITION_TIMEOUT_S) {
            s_error = ESP_ERR_TIMEOUT;
            enter(WAKE_IMU, now);
        }
        break;
    case WAKE_IMU:
        if (!s_sent) s_sent = gnss_fusion_power_request(FUSION_POWER_ACTIVE) == ESP_OK;
        else if (!imu.busy && imu.result == ESP_OK && gnss.ready && !gnss.asleep) {
            s_error = ESP_OK;
            s_last_motion = now;
            enter(ACTIVE, now);
        }
        if (now - s_since > TRANSITION_TIMEOUT_S) recover(now, ESP_ERR_TIMEOUT);
        break;
    }
    pub.state = s_state;
    pub.error = s_error ?: s_pm_error;
#endif
    taskENTER_CRITICAL(&s_lock);
    s_public = pub;
    taskEXIT_CRITICAL(&s_lock);
}

static esp_err_t status_get(httpd_req_t *req)
{
    public_status_t st;
    taskENTER_CRITICAL(&s_lock);
    st = s_public;
    taskEXIT_CRITICAL(&s_lock);
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    char body[768];
    const int len = snprintf(body, sizeof body,
        "{\"state\":\"%s\",\"reason\":\"%s\",\"uptime_s\":%lu,\"idle_s\":%lu,"
        "\"rest_after_s\":%u,\"sleep_after_s\":%u,\"motion_threshold_mg\":%u,\"motion_hold_ms\":500,\"rest_motion_hold_ms\":600,\"motion_source\":%s,\"motion_mg\":%lu,"
        "\"last_sample_s\":%lu,\"peak_mg\":%lu,\"last_motion_mg\":%lu,\"motion_events\":%lu,\"ota_hold\":%s,\"m10_backup\":%s,\"error\":\"%s\","
        "\"wake\":\"%s\",\"version\":\"%s\",\"mac_ap\":\"%02x:%02x:%02x:%02x:%02x:%02x\"}",
        STATES[st.state], st.reason, (unsigned long)st.uptime_s, (unsigned long)st.idle_s,
        REST_S, SLEEP_S, CONFIG_POWER_MOTION_RMS_MG, st.motion_source ? "true" : "false", (unsigned long)st.motion_mg,
        (unsigned long)st.last_sample_s, (unsigned long)st.peak_mg,
        (unsigned long)st.last_motion_mg, (unsigned long)st.motion_events, st.ota_hold ? "true" : "false",
        st.m10_backup ? "true" : "false", esp_err_to_name(st.error),
        (esp_sleep_get_wakeup_causes() & (1u << ESP_SLEEP_WAKEUP_EXT0)) != 0 ? "motion" : "normal",
        app_version_string(), mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, len);
}

/* Like /info: plain values. Visualisation belongs to the PC's local server. */
static esp_err_t page_get(httpd_req_t *req)
{
    public_status_t st;
    taskENTER_CRITICAL(&s_lock);
    st = s_public;
    taskEXIT_CRITICAL(&s_lock);
    char body[512];
    const int len = snprintf(body, sizeof body,
        "state=%s\nreason=%s\nuptime_s=%lu\nidle_s=%lu\nrest_after_s=300\nsleep_after_s=1200\nmotion_threshold_mg=%u\n"
        "motion_source=%s\nmotion_mg=%lu\npeak_mg=%lu\nlast_motion_mg=%lu\nmotion_events=%lu\nota_hold=%s\nm10_backup=%s\nerror=%s\n",
        STATES[st.state], st.reason, (unsigned long)st.uptime_s, (unsigned long)st.idle_s,
        CONFIG_POWER_MOTION_RMS_MG, st.motion_source ? "yes" : "no", (unsigned long)st.motion_mg,
        (unsigned long)st.peak_mg, (unsigned long)st.last_motion_mg, (unsigned long)st.motion_events,
        st.ota_hold ? "yes" : "no", st.m10_backup ? "yes" : "no", esp_err_to_name(st.error));
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, len);
}
esp_err_t power_save_register_http_handlers(httpd_handle_t server)
{
    const httpd_uri_t page = { .uri = "/power", .method = HTTP_GET, .handler = page_get };
    const httpd_uri_t status = { .uri = "/power/status", .method = HTTP_GET, .handler = status_get };
    esp_err_t err = httpd_register_uri_handler(server, &page);
    return err == ESP_OK ? httpd_register_uri_handler(server, &status) : err;
}
