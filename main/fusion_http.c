/* The tablet interface. Reads copies; POST queues work to the existing I2C owner. */
#include "fusion_http.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_mac.h"
#include "esp_timer.h"
#include "flash_count.h"
#include "fusion_settings.h"
#include "keep.h"
#include "sdkconfig.h"
#if CONFIG_GNSS_FUSION
#include "gnss_fusion.h"
#endif

static esp_err_t reply(httpd_req_t *req, const char *status, const char *text)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, text);
}

static bool identity(char mac[18])
{
    uint8_t m[6];
    if (esp_read_mac(m, ESP_MAC_WIFI_STA) != ESP_OK) return false;
    snprintf(mac, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
    return true;
}

static esp_err_t settings_get(httpd_req_t *req)
{
    char mac[18];
    if (!identity(mac)) return httpd_resp_send_500(req);
    fusion_params_t params;
    bool active = false, raw = false;
    const char *state = "off";
#if CONFIG_GNSS_FUSION
    gnss_fusion_settings_get(&params, &active, &raw);
    state = active ? "on" : "no_imu";
#else
    fusion_params_defaults(&params);
    (void)active;
#endif
    char *body = malloc(FUSION_SETTINGS_TEXT_MAX);
    if (!body) return httpd_resp_send_500(req);
    esp_err_t result = ESP_FAIL;
    if (fusion_settings_format(body, FUSION_SETTINGS_TEXT_MAX, mac, state, raw, &params))
        result = reply(req, "200 OK", body);
    else result = httpd_resp_send_500(req);
    free(body);
    return result;
}

static esp_err_t settings_post(httpd_req_t *req)
{
    if (!req->content_len || req->content_len > FUSION_SETTINGS_BODY_MAX) {
        /* Close an unread oversized body: it must not be parsed as the next HTTP request. */
        httpd_resp_set_hdr(req, "Connection", "close");
        return reply(req, "400 Bad Request", "empty or oversized body\n");
    }
    char *body = malloc(req->content_len);
    if (!body) return httpd_resp_send_500(req);
    size_t n = 0;
    while (n < req->content_len) {
        const int got = httpd_req_recv(req, body + n, req->content_len - n);
        if (got <= 0) {
            free(body);
            httpd_resp_set_hdr(req, "Connection", "close");
            return reply(req, "408 Request Timeout", "incomplete body\n");
        }
        n += (size_t)got;
    }
    fusion_settings_request_t q;
    const bool valid = fusion_settings_parse(body, n, &q);
    free(body);
    if (!valid) return reply(req, "400 Bad Request", "invalid settings or command; nothing applied\n");
#if CONFIG_GNSS_FUSION
    const esp_err_t result = gnss_fusion_control(&q, 2000);
    if (result == ESP_OK) return settings_get(req);
    if (result == ESP_ERR_INVALID_STATE)
        return reply(req, "409 Conflict", "fusion unavailable, resting or busy; nothing applied\n");
    return reply(req, "503 Service Unavailable", "control did not complete successfully; read back before retry\n");
#else
    return reply(req, "409 Conflict", "fusion is disabled in this build\n");
#endif
}

typedef struct { char *body; size_t used; bool ok; } text_t;
static void line(text_t *text, const char *format, ...)
{
    if (!text->ok) return;
    va_list args;
    va_start(args, format);
    const size_t left = FUSION_SETTINGS_TEXT_MAX - text->used;
    const int n = vsnprintf(text->body + text->used, left, format, args);
    va_end(args);
    if (n < 0 || (size_t)n >= left) text->ok = false;
    else text->used += (size_t)n;
}

#if CONFIG_GNSS_FUSION
/* A measured value: %.6g, or "-" when not known. */
static void number(text_t *text, const char *key, bool known, double value)
{
    if (!known || !isfinite(value)) line(text, "%s=-\n", key);
    else line(text, "%s=%.6g\n", key, value);
}

/* A count or a whole number of milliseconds: every digit (%.6g would print 1.23457e+06). */
static void integer(text_t *text, const char *key, bool known, double value)
{
    if (!known || !isfinite(value)) line(text, "%s=-\n", key);
    else line(text, "%s=%.0f\n", key, value);
}
#endif

static esp_err_t status_get(httpd_req_t *req)
{
    char mac[18];
    if (!identity(mac)) return httpd_resp_send_500(req);
    text_t text = { .body = malloc(FUSION_SETTINGS_TEXT_MAX), .ok = true };
    if (!text.body) return httpd_resp_send_500(req);
    line(&text, "mac=%s\n", mac);
    const int64_t now = esp_timer_get_time();
#if CONFIG_GNSS_FUSION
    gnss_fusion_status_t st;
    gnss_fusion_status_get(&st);
    const bool have = st.available;
    integer(&text, "age_ms", have, (double)((now - st.at_us) / 1000));
    line(&text, "imu=%s\n", have ? st.imu : "none");
    if (have) line(&text, "imu_addr=0x%02x\nimu_who_am_i=0x%02x\n", st.addr, st.who_am_i);
    else line(&text, "imu_addr=-\nimu_who_am_i=-\n");
    number(&text, "imu_rate_hz", have, st.rate_hz);
    integer(&text, "imu_sample_age_ms", have && st.sample_us != 0, (double)((now - st.sample_us) / 1000));
    integer(&text, "imu_samples", have, st.samples);
    integer(&text, "imu_overruns", have, st.overruns);
    integer(&text, "imu_i2c_errors", have, st.i2c_errors);
    integer(&text, "imu_fifo_stalls", have, st.stalls);
    integer(&text, "imu_recoveries", have, st.recoveries);
    number(&text, "imu_temp_c", have && st.temp_c10 != INT16_MIN, st.temp_c10 / 10.0);
    line(&text, "mode=%s\nforce_raw=%d\nfilter_running=%d\n",
         have ? st.mode : "raw", have && st.force_raw, have && st.running);
    integer(&text, "gnss_accepted", have, st.accepted);
    integer(&text, "gnss_rejected", have, st.rejected);
    integer(&text, "gnss_rejects_in_row", have, st.rejects_in_row);
    number(&text, "nis_avg", have && st.metrics_valid, st.nis);
    number(&text, "sigma_pos_m", have && st.metrics_valid, st.sigma_pos);
    number(&text, "sigma_hdg_deg", have && st.metrics_valid, st.sigma_hdg);
    number(&text, "bias_w_dps", have && st.metrics_valid, st.bias_w);
    number(&text, "bias_f_ms2", have && st.metrics_valid, st.bias_f);
    line(&text, "still=%d\nmount=%s\n", have && st.still, have ? st.mount : "none");
    integer(&text, "mount_windows", have, st.mount_windows);
    if (have && (!strcmp(st.mount, "learned") || !strcmp(st.mount, "restored")))
        line(&text, "mount_ypr_deg=%.6g %.6g %.6g\n", (double)st.ypr[0], (double)st.ypr[1], (double)st.ypr[2]);
    else line(&text, "mount_ypr_deg=-\n");
    integer(&text, "busy_max_ms", have, roundf(st.busy_max_ms));
#else
    (void)now;
    line(&text, "age_ms=-\nimu=none\nimu_addr=-\nimu_who_am_i=-\nimu_rate_hz=-\n"
         "imu_sample_age_ms=-\nimu_samples=-\nimu_overruns=-\nimu_i2c_errors=-\n"
         "imu_fifo_stalls=-\nimu_recoveries=-\nimu_temp_c=-\nmode=raw\nforce_raw=0\n"
         "filter_running=0\ngnss_accepted=-\ngnss_rejected=-\ngnss_rejects_in_row=-\n"
         "nis_avg=-\nsigma_pos_m=-\nsigma_hdg_deg=-\nbias_w_dps=-\nbias_f_ms2=-\n"
         "still=0\nmount=none\nmount_windows=-\nmount_ypr_deg=-\nbusy_max_ms=-\n");
#endif
    flash_count_t flash;
    flash_count_get(&flash);
    line(&text, "flash_writes=%lu\nflash_writes_ota=%lu\n", (unsigned long)flash.writes, (unsigned long)flash.writes_ota);
    unsigned pending;
    bool want;
    uint32_t dropped;
    keep_counts(&pending, &want, &dropped);
    line(&text, "keep_pending=%u\nkeep_want=%d\nkeep_dropped=%lu\n", pending, want, (unsigned long)dropped);
    const esp_err_t result = text.ok ? reply(req, "200 OK", text.body) : httpd_resp_send_500(req);
    free(text.body);
    return result;
}

esp_err_t fusion_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[] = {
        { .uri = "/fusion/settings", .method = HTTP_GET, .handler = settings_get },
        { .uri = "/fusion/settings", .method = HTTP_POST, .handler = settings_post },
        { .uri = "/fusion/status", .method = HTTP_GET, .handler = status_get },
    };
    for (size_t i = 0; i < sizeof routes / sizeof routes[0]; i++) {
        const esp_err_t err = httpd_register_uri_handler(server, &routes[i]);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}
