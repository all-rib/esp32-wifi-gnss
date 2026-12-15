/* Executes the real HTTP adapters, with only transport and hardware mocked. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#include "fusion_http.h"
#include "gnss_fusion.h"
#include "flash_count.h"

static httpd_uri_t routes[3];
static int registered, calls;
static bool mac_failed;
static esp_err_t control_result;
static fusion_params_t params;
static bool active = true, raw;
static gnss_fusion_status_t snapshot;

esp_err_t httpd_register_uri_handler(httpd_handle_t s, const httpd_uri_t *r)
{ (void)s; assert(registered < 3); routes[registered++] = *r; return ESP_OK; }
esp_err_t httpd_resp_set_status(httpd_req_t *r, const char *s)
{ snprintf(r->status, sizeof r->status, "%s", s); return ESP_OK; }
esp_err_t httpd_resp_set_type(httpd_req_t *r, const char *s) { (void)r; (void)s; return ESP_OK; }
esp_err_t httpd_resp_set_hdr(httpd_req_t *r, const char *k, const char *v)
{ (void)r; (void)k; (void)v; return ESP_OK; }
esp_err_t httpd_resp_sendstr(httpd_req_t *r, const char *s)
{ assert(strlen(s) < sizeof r->response); strcpy(r->response, s); return ESP_OK; }
esp_err_t httpd_resp_send_500(httpd_req_t *r)
{ httpd_resp_set_status(r, "500 Internal Server Error"); return ESP_OK; }
int httpd_req_recv(httpd_req_t *r, char *out, size_t n)
{
    if (r->fail_recv) return -1;
    if (r->chunk && n > (size_t)r->chunk) n = r->chunk;
    memcpy(out, r->input + r->received, n);
    r->received += n;
    return (int)n;
}
esp_err_t esp_read_mac(uint8_t *m, int type)
{ (void)type; const uint8_t mac[] = {0x94,0x51,0xdc,0x2d,0x17,0xb4}; memcpy(m, mac, 6); return mac_failed ? ESP_FAIL : ESP_OK; }
int64_t esp_timer_get_time(void) { return 2000000; }
void flash_count_get(flash_count_t *out) { *out = (flash_count_t){.writes=0, .writes_ota=17}; }
void keep_counts(unsigned *pending, bool *want, uint32_t *dropped) { *pending = 2; *want = true; *dropped = 70000; }
void gnss_fusion_settings_get(fusion_params_t *out, bool *a, bool *r)
{ *out = params; *a = active; *r = raw; }
void gnss_fusion_status_get(gnss_fusion_status_t *out) { *out = snapshot; }
esp_err_t gnss_fusion_control(const fusion_settings_request_t *q, uint32_t ms)
{
    assert(ms <= 2000); calls++;
    if (control_result) return control_result;
    fusion_params_merge(&params, q);
    if (q->command == FC_RAW_ON) raw = true;
    if (q->command == FC_RAW_OFF) raw = false;
    return ESP_OK;
}
static httpd_req_t request(int route, const char *body)
{
    httpd_req_t req = {.uri=routes[route].uri, .input=body, .content_len=body?strlen(body):0, .chunk=3};
    assert(routes[route].handler(&req) == ESP_OK);
    return req;
}
int main(void)
{
    fusion_params_defaults(&params);
    assert(fusion_http_register(NULL) == ESP_OK && registered == 3);
    assert(!strcmp(routes[0].uri, "/fusion/settings") && routes[0].method == HTTP_GET);
    assert(!strcmp(routes[1].uri, "/fusion/settings") && routes[1].method == HTTP_POST);
    assert(!strcmp(routes[2].uri, "/fusion/status") && routes[2].method == HTTP_GET);
    httpd_req_t r = request(0, NULL);
    assert(!strcmp(r.status, "200 OK") && strstr(r.response, "mac=94:51:dc:2d:17:b4\n"));
#if CONFIG_GNSS_FUSION
    assert(strstr(r.response, "fusion=on\n"));
    r = request(1, "gnss.pos_scale=2\nstill_acc=0.1\n");
    assert(!strcmp(r.status, "200 OK") && calls == 1 && params.value[FP_GNSS_POS_SCALE] == 2);
    assert(strstr(r.response, "gnss.pos_scale=2\n"));
    r = request(1, "cmd=raw_on\n");
    assert(!strcmp(r.status, "200 OK") && strstr(r.response, "force_raw=1\n"));
    for (int i = 0; i < 2; i++) {
        control_result = i ? ESP_ERR_TIMEOUT : ESP_ERR_INVALID_STATE;
        r = request(1, "cmd=filter_restart\n");
        assert(!strncmp(r.status, i ? "503" : "409", 3));
    }
    control_result = ESP_OK;
    active = false; r = request(0, NULL); assert(strstr(r.response, "fusion=no_imu\n"));
    snapshot = (gnss_fusion_status_t){.available=true, .imu="mpu6500", .mode="raw", .mount="learning",
        .at_us=1800000, .sample_us=1990000, .addr=0x68, .who_am_i=0x70, .samples=1234567,
        .temp_c10=314, .rate_hz=200, .metrics_valid=false};
    r = request(2, NULL);
    assert(!strcmp(r.status, "200 OK") && strstr(r.response, "imu=mpu6500\n"));
    assert(strstr(r.response, "age_ms=200\n") && strstr(r.response, "imu_sample_age_ms=10\n"));
    assert(strstr(r.response, "imu_temp_c=31.4\n") && strstr(r.response, "sigma_pos_m=-\n"));
    assert(strstr(r.response, "imu_samples=1234567\n")); /* every digit, not 1.23457e+06 */
    assert(strstr(r.response, "mount=learning\n") && strstr(r.response, "mount_ypr_deg=-\n"));
    snapshot.metrics_valid=true; snapshot.sigma_pos=0.4f; snapshot.mount="restored";
    r = request(2, NULL); assert(strstr(r.response, "sigma_pos_m=0.4\n"));
    assert(strstr(r.response, "mount_ypr_deg=0 0 0\n"));
    snapshot.available=false; r = request(2, NULL); assert(strstr(r.response, "imu=none\n"));
#else
    assert(strstr(r.response, "fusion=off\n"));
    r = request(1, "cmd=raw_on\n"); assert(!strncmp(r.status, "409", 3) && calls == 0);
    r = request(2, NULL); assert(strstr(r.response, "filter_running=0\n") && strstr(r.response, "imu=none\n"));
#endif
    assert(strstr(r.response, "flash_writes=0\nflash_writes_ota=17\n"));
    assert(strstr(r.response, "keep_pending=2\nkeep_want=1\nkeep_dropped=70000\n"));
    const int before = calls;
    r = request(1, "still_acc=0.2\nunknown=1\n"); assert(!strncmp(r.status, "400", 3) && calls == before);
    httpd_req_t big = {.content_len=FUSION_SETTINGS_BODY_MAX+1};
    assert(routes[1].handler(&big) == ESP_OK && !strncmp(big.status, "400", 3));
    httpd_req_t interrupted = {.content_len=10, .fail_recv=1};
    assert(routes[1].handler(&interrupted) == ESP_OK && !strncmp(interrupted.status, "408", 3));
    mac_failed=true; r = request(0, NULL); assert(!strncmp(r.status, "500", 3));
    puts("fusion HTTP: real routes, partial input, read-back, busy/error, health and stock behavior passed");
    return 0;
}
