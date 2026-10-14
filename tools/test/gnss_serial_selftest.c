/* Opt-in bench image: exercise the GNSS API over serial, without host Wi-Fi.
 * No code from this file is linked when GNSS_SERIAL_SELFTEST is OFF.
 * NVS records test progress across reboots; operator choices are restored.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "nvs.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gnss.h"

#define SELFTEST_MAGIC 0x474e4254u
static struct {
    uint32_t magic;
    unsigned stage;
    gnss_beidou_choice_t original;
    bool original_beidou;
    bool original_saved;
} s_test;
static const char *TAG = "gnss_selftest";

static bool save_progress(void)
{
    nvs_handle_t handle;
    esp_err_t error = nvs_open("gnss_test", NVS_READWRITE, &handle);
    if (error != ESP_OK) {
        return false;
    }
    error = nvs_set_blob(handle, "state", &s_test, sizeof(s_test));
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    nvs_close(handle);
    return error == ESP_OK;
}

static void load_progress(void)
{
    nvs_handle_t handle;
    if (nvs_open("gnss_test", NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    size_t size = sizeof(s_test);
    if (nvs_get_blob(handle, "state", &s_test, &size) != ESP_OK ||
        size != sizeof(s_test) || s_test.stage > 5) {
        s_test.magic = 0;
    }
    nvs_close(handle);
}


static void print_status(const char *label, const gnss_config_status_t *status)
{
    char text[GNSS_CONFIG_STATUS_TEXT_MAX];
    if (gnss_config_status_format(text, sizeof(text), status)) {
        ESP_LOGI(TAG, "%s\n%s", label, text);
    }
}

static bool wait_ready(gnss_config_status_t *status)
{
    for (unsigned n = 0; n < 600; n++) {
        gnss_config_status_get(status);
        if (status->module == GNSS_MODULE_OK) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return false;
}

static bool apply(gnss_beidou_choice_t choice, bool expected, bool saved)
{
    gnss_config_status_t status = {0};
    esp_err_t error = gnss_config_beidou_set(choice, pdMS_TO_TICKS(10000), &status);
    print_status("after change", &status);
    return error == ESP_OK && status.module == GNSS_MODULE_OK &&
           status.beidou == expected && status.beidou_saved == saved && status.rate_hz == 10;
}

static void selftest_task(void *argument)
{
    gnss_config_status_t status;
    if (!wait_ready(&status)) {
        ESP_LOGE(TAG, "GNSS_SERIAL_SELFTEST_FAIL: module did not become ready");
        vTaskDelete(NULL);
        return;
    }
    print_status("boot state", &status);
    load_progress();
    if (s_test.magic != SELFTEST_MAGIC) {
        s_test.magic = SELFTEST_MAGIC;
        s_test.stage = 0;
        s_test.original_beidou = status.beidou;
        s_test.original_saved = status.beidou_saved;
        s_test.original = status.beidou_saved ?
            (status.beidou ? GNSS_BEIDOU_CHOICE_ON : GNSS_BEIDOU_CHOICE_OFF) :
            GNSS_BEIDOU_CHOICE_DEFAULT;
#ifdef GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE
        /* Recovery override: restore the baseline known before an interrupted test. */
        s_test.original = GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE;
        s_test.original_saved = s_test.original != GNSS_BEIDOU_CHOICE_DEFAULT;
        s_test.original_beidou = s_test.original_saved ?
            s_test.original == GNSS_BEIDOU_CHOICE_ON : CONFIG_GNSS_M10_BEIDOU_DEFAULT;
#endif
        if (!save_progress()) {
            ESP_LOGE(TAG, "GNSS_SERIAL_SELFTEST_FAIL: cannot save initial progress");
            vTaskDelete(NULL);
            return;
        }
    }
    ESP_LOGI(TAG, "stage=%u", s_test.stage);
    bool ok = false;
    switch (s_test.stage) {
    case 0:
        ok = apply(GNSS_BEIDOU_CHOICE_OFF, false, true);
        break;
    case 1:
        ok = !status.beidou && status.beidou_saved &&
             apply(GNSS_BEIDOU_CHOICE_ON, true, true);
        break;
    case 2:
        ok = status.beidou && status.beidou_saved &&
             apply(s_test.original, s_test.original_beidou, s_test.original_saved);
        break;
    case 3:
    case 4:
        ok = status.beidou == s_test.original_beidou &&
             status.beidou_saved == s_test.original_saved && status.rate_hz == 10;
        if (ok) {
            s_test.stage = 4;
            if (!save_progress()) {
                ESP_LOGE(TAG, "GNSS_SERIAL_SELFTEST_FAIL: cannot save completed progress");
                vTaskDelete(NULL);
                return;
            }
            ESP_LOGI(TAG, "GNSS_SERIAL_SELFTEST_PASS: off/on persisted across reboots; original choice restored");
            vTaskDelete(NULL);
            return;
        }
        break;
    default:
        break;
    }
    if (!ok) {
        ESP_LOGE(TAG, "GNSS_SERIAL_SELFTEST_FAIL: stage=%u; restoring original choice", s_test.stage);
        apply(s_test.original, s_test.original_beidou, s_test.original_saved);
        s_test.stage = 5;
        save_progress();
        vTaskDelete(NULL);
        return;
    }
    s_test.stage++;
    if (!save_progress()) {
        ESP_LOGE(TAG, "GNSS_SERIAL_SELFTEST_FAIL: cannot save reboot progress; restoring original choice");
        apply(s_test.original, s_test.original_beidou, s_test.original_saved);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "stage complete; rebooting to verify NVS");
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

void gnss_serial_selftest_start(void)
{
    if (xTaskCreate(selftest_task, "gnss_selftest", 4096, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "GNSS_SERIAL_SELFTEST_FAIL: cannot start task");
    }
}
