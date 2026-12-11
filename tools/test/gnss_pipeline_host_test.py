"""Exercise the firmware parser/rate functions with queue and lock stubs.

This checks serial parsing and counting on the host, not FreeRTOS concurrency.
The tested function bodies are read from components/gnss/gnss.c; they are not copies.
"""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile
s=(Path(__file__).resolve().parents[2] / 'components/gnss/gnss.c').read_text()
def function(name):
    import re
    m=re.search(r'^(?:static (?:inline )?)?[^\n]+\b'+name+r'\([^;]+?\n\{',s,re.M)
    if not m: raise ValueError(name)
    start=m.start(); i=m.end(); depth=1
    while depth:
        depth+=(s[i]=='{')-(s[i]=='}'); i+=1
    return s[start:i]+'\n'
header=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gnss_config_text.h"
#define GNSS_NMEA_MAX_SENTENCE_LEN 128
#define NMEA_PREFIX_LEN 6
#define NMEA_TYPE_OFFSET 3
#define CONFIG_GNSS_MAX_HDOP_TENTHS 25 /* the drop path stays covered */
#define GNSS_FIX_RATE_WINDOW_S 10
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
typedef void *TimerHandle_t;
typedef struct { uint16_t gga_len; uint8_t gga[128]; uint16_t rmc_len; uint8_t rmc[128]; int hdop_milli; uint32_t input_epoch; } gnss_candidate_t;
typedef struct { bool in_sentence; uint16_t sentence_len; uint8_t sentence[128]; bool has_pending_gga; uint16_t pending_gga_len; uint8_t pending_gga[128]; int pending_gga_hdop_milli; bool pending_gga_has_fix; bool pending_gga_dropped; bool has_pending_rmc; uint16_t pending_rmc_len; uint8_t pending_rmc[128]; } nmea_parser_state_t;
static bool s_input_override_active;
static uint32_t s_input_epoch=1, s_fix_total, s_fix_snapshot_index, s_fix_snapshots[11];
static int s_fix_rate_lock, candidates;
static gnss_candidate_t last_candidate;
static void gnss_candidate_send(const gnss_candidate_t *c) { last_candidate=*c; candidates++; }
typedef int esp_err_t;
typedef unsigned TickType_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_TIMEOUT 0x107
#define pdTRUE 1
#define portMAX_DELAY 0xffffffffU
#define ESP_ERR_NO_MEM 0x101
#define ESP_LOGE(...) ((void)0)
#define CONFIG_GNSS_M10_BEIDOU_DEFAULT 1
typedef enum { GNSS_CFG_REQUEST_BOOT, GNSS_CFG_REQUEST_APPLY, GNSS_CFG_REQUEST_READ } gnss_cfg_request_type_t;
typedef struct { gnss_cfg_request_type_t type; } gnss_cfg_request_t;
static bool s_cfg_busy, s_cfg_link_ready=true, s_desired_saved, s_power_asleep;
static uint32_t s_desired[GNSS_M10_MAX_SETTINGS];
static gnss_m10_report_t s_last_report;
static uint32_t s_rate_hz=10;
static gnss_module_state_t s_module_state=GNSS_MODULE_OK;
static int s_cfg_mutex, s_cfg_done, s_cfg_request_queue;
static int store_error=0x1105, stores, erases, requests;
static int xSemaphoreTake(int semaphore, unsigned timeout) { (void)semaphore; (void)timeout; return 1; }
static void xSemaphoreGive(int semaphore) { (void)semaphore; }
static int xQueueSend(int queue, const void *request, unsigned timeout) { (void)queue; (void)request; (void)timeout; requests++; return 1; }
static esp_err_t gnss_desired_store(const uint32_t *values, uint32_t filter_index) { (void)filter_index; if (values) stores++; else erases++; return store_error; }
#define GNSS_FILTER_INDEX_DEFAULT 3
static volatile uint32_t s_filter_index = GNSS_FILTER_INDEX_DEFAULT;
#define ESP_LOGI(...) ((void)0)
'''
names=['hex_digit_value','nmea_checksum_ok','nmea_get_field_range','nmea_parse_decimal_milli','nmea_parse_hdop_milli','nmea_field_starts_with','nmea_same_time','nmea_pair_emit','nmea_parser_complete_sentence','nmea_parser_feed','gnss_fix_hz_tenths','fix_rate_timer_callback','gnss_bds_index','gnss_desired_defaults','gnss_snapshot_fill','gnss_status_fill','gnss_config_status_get','gnss_cfg_claim','gnss_cfg_run','gnss_settings_apply','gnss_config_beidou_set']
tests=r'''
static void feed(nmea_parser_state_t *p, const char *payload) {
    uint8_t checksum=0; char sentence[128];
    for (const char *q=payload; *q; q++) checksum^=(uint8_t)*q;
    int n=snprintf(sentence,sizeof(sentence),"$%s*%02X\r\n",payload,checksum);
    nmea_parser_feed(p,(const uint8_t *)sentence,n);
}
static void pair(nmea_parser_state_t *p, const char *quality, const char *hdop, const char *status) {
    char payload[120];
    snprintf(payload,sizeof(payload),"GNGGA,120000.00,2600.000,S,05200.000,W,%s,10,%s,100,M,0,M,,",quality,hdop);
    feed(p,payload);
    snprintf(payload,sizeof(payload),"GNRMC,120000.00,%s,2600.000,S,05200.000,W,0,0,091026,,,A",status);
    feed(p,payload);
}
int main(void) {
    nmea_parser_state_t parser={0};
    for (int sec=0; sec<10; sec++) {
        for (int n=0; n<10; n++) pair(&parser,"1","1.0","A");
        fix_rate_timer_callback(NULL);
    }
    assert(candidates==100 && s_fix_total==100 && gnss_fix_hz_tenths()==100);
    s_input_override_active=true;
    pair(&parser,"1","1.0","A");
    assert(candidates==101 && s_fix_total==100);
    s_input_override_active=false;
    pair(&parser,"0","1.0","A");
    pair(&parser,"","1.0","A");
    pair(&parser,"x","1.0","A");
    pair(&parser,"1","3.0","A");
    pair(&parser,"1","1.0","V");
    /* No-fix pairs are forwarded (antenna stays visible) but never counted;
     * only the real fix above the HDOP limit (3.0 > 2.5) is dropped. */
    assert(candidates==105 && s_fix_total==100);
    /* An empty HDOP field reads as 99.99: a no-fix pair is still forwarded,
     * a fix without HDOP falls above the HDOP limit like any poor fix. */
    pair(&parser,"0","","V");
    assert(candidates==106 && s_fix_total==100);
    pair(&parser,"1","","A");
    assert(candidates==106 && s_fix_total==100);
    for (int sec=0; sec<10; sec++) fix_rate_timer_callback(NULL);
    assert(gnss_fix_hz_tenths()==0);
    /* M10 order: RMC then GGA within each epoch. Every pair must hold ONE epoch (2026-12-09:
     * pairing a GGA with the next RMC mixed epochs 0.1 s apart). */
    {
        nmea_parser_state_t m10={0};
        const char *tod[]={"121438.00","121438.10","121438.20","121438.30"};
        int before=candidates;
        for (int i=0; i<4; i++) {
            char payload[120];
            snprintf(payload,sizeof(payload),"GNRMC,%s,A,2612.50697,S,05242.03513,W,0.022,,091226,,,A,V",tod[i]); feed(&m10,payload);
            snprintf(payload,sizeof(payload),"GNGGA,%s,2612.50697,S,05242.03513,W,1,12,0.64,778.1,M,4.2,M,,",tod[i]); feed(&m10,payload);
            assert(candidates==before+i+1);
            assert(memcmp(last_candidate.gga+7,tod[i],9)==0 && memcmp(last_candidate.rmc+7,tod[i],9)==0);
            assert(memcmp(last_candidate.gga+3,"GGA",3)==0 && memcmp(last_candidate.rmc+3,"RMC",3)==0);
        }
        /* An RMC whose GGA never comes is replaced by the next epoch's, never paired across. */
        feed(&m10,"GNRMC,121438.40,A,2612.50697,S,05242.03513,W,0.022,,091226,,,A,V");
        feed(&m10,"GNRMC,121438.50,A,2612.50697,S,05242.03513,W,0.022,,091226,,,A,V");
        feed(&m10,"GNGGA,121438.50,2612.50697,S,05242.03513,W,1,12,0.64,778.1,M,4.2,M,,");
        assert(candidates==before+5 && memcmp(last_candidate.rmc+7,"121438.50",9)==0);
        /* A GGA with no RMC of its epoch is not paired with the next epoch's RMC either. */
        feed(&m10,"GNGGA,121438.60,2612.50697,S,05242.03513,W,1,12,0.64,778.1,M,4.2,M,,");
        feed(&m10,"GNRMC,121438.70,A,2612.50697,S,05242.03513,W,0.022,,091226,,,A,V");
        assert(candidates==before+5);
        feed(&m10,"GNGGA,121438.70,2612.50697,S,05242.03513,W,1,12,0.64,778.1,M,4.2,M,,");
        assert(candidates==before+6 && memcmp(last_candidate.gga+7,"121438.70",9)==0);
        /* A GGA over the HDOP limit takes its own RMC with it, in either order. */
        int fixes=(int)s_fix_total;
        feed(&m10,"GNRMC,121438.80,A,2612.50697,S,05242.03513,W,0.022,,091226,,,A,V");
        feed(&m10,"GNGGA,121438.80,2612.50697,S,05242.03513,W,1,12,3.00,778.1,M,4.2,M,,");
        feed(&m10,"GNGGA,121438.90,2612.50697,S,05242.03513,W,1,12,3.00,778.1,M,4.2,M,,");
        feed(&m10,"GNRMC,121438.90,A,2612.50697,S,05242.03513,W,0.022,,091226,,,A,V");
        feed(&m10,"GNGGA,121439.00,2612.50697,S,05242.03513,W,1,12,0.64,778.1,M,4.2,M,,");
        assert(candidates==before+6 && (int)s_fix_total==fixes && !m10.has_pending_rmc);
        /* No time yet (both fields empty): still a pair, so the antenna stays visible. */
        feed(&m10,"GNRMC,,V,,,,,,,,,,N,V");
        feed(&m10,"GNGGA,,,,,,0,00,99.99,,,,,,");
        assert(candidates==before+7);
    }
    size_t count; const gnss_m10_setting_t *settings = gnss_m10_settings(&count);
    int meas = gnss_m10_find("CFG-RATE-MEAS", 13), bds = gnss_bds_index();
    gnss_desired_defaults(s_desired);
    uint32_t values[GNSS_M10_MAX_SETTINGS]={0}; bool present[GNSS_M10_MAX_SETTINGS]={false};
    gnss_settings_snapshot_t snap;
    values[meas]=200; present[meas]=true;
    /* NVS failure: nothing applied, busy released, set unchanged. */
    assert(gnss_settings_apply(values,present,false,0,false,100,&snap)==store_error);
    assert(stores==1 && requests==0 && !s_cfg_busy && s_desired[meas]==100);
    /* Busy: 409 before anything is saved. */
    s_cfg_busy=true;
    assert(gnss_settings_apply(values,present,false,0,false,100,&snap)==ESP_ERR_INVALID_STATE);
    assert(stores==1 && requests==0 && s_cfg_busy);
    /* No module locked yet: saved, not applied, busy released. */
    s_cfg_busy=false; store_error=ESP_OK; s_cfg_link_ready=false;
    assert(gnss_settings_apply(values,present,false,0,false,100,&snap)==ESP_ERR_TIMEOUT);
    assert(stores==2 && requests==0 && !s_cfg_busy && s_desired[meas]==200 && s_desired_saved);
    /* Applied and read back equal: 200. */
    s_cfg_link_ready=true;
    for (size_t i=0;i<count;i++){ s_last_report.state[i]=GNSS_M10_KEY_VALUE; s_last_report.value[i]=s_desired[i]; }
    assert(gnss_settings_apply(values,present,false,0,false,100,&snap)==ESP_OK && requests==1);
    assert(snap.state[meas]==GNSS_M10_KEY_VALUE && snap.value[meas]==200);
    /* Read back differs: 503 path. */
    s_cfg_busy=false; /* the configuration task clears it after each pass */
    s_last_report.value[meas]=100;
    assert(gnss_settings_apply(values,present,false,0,false,100,&snap)==ESP_FAIL);
    /* Reset: firmware defaults, stored set erased. */
    s_cfg_busy=false; /* the configuration task clears it after each pass */
    for (size_t i=0;i<count;i++) s_last_report.value[i]=gnss_m10_setting_target(&settings[i],true);
    assert(gnss_settings_apply(values,present,true,0,false,100,&snap)==ESP_OK && erases==1 && !s_desired_saved && s_desired[meas]==100);
    /* Filtering index only: stored, applied, the module is not touched. */
    s_cfg_busy=false;
    { bool none[GNSS_M10_MAX_SETTINGS]={false}; int before=requests;
      assert(gnss_settings_apply(values,none,false,5,true,100,&snap)==ESP_OK);
      assert(requests==before && s_filter_index==5 && snap.filter_index==5 && !s_cfg_busy); }
    /* Reset restores the default filtering index too. */
    s_cfg_busy=false;
    for (size_t i=0;i<count;i++) s_last_report.value[i]=gnss_m10_setting_target(&settings[i],true);
    assert(gnss_settings_apply(values,present,true,0,false,100,&snap)==ESP_OK && s_filter_index==GNSS_FILTER_INDEX_DEFAULT);
    /* Legacy BeiDou route maps onto CFG-SIGNAL-BDS_ENA. */
    s_cfg_busy=false; /* the configuration task clears it after each pass */
    s_last_report.value[bds]=0;
    gnss_config_status_t status={0};
    assert(gnss_config_beidou_set(GNSS_BEIDOU_CHOICE_OFF,100,&status)==ESP_OK);
    assert(s_desired[bds]==0 && !status.beidou && status.beidou_saved && status.module==GNSS_MODULE_OK);
    puts("GNSS parser/rate/save checks passed: 10 Hz input, mock exclusion, no-fix forwarding, HDOP discard, idle decay, settings save failure, busy, missing link, read-back match/mismatch, reset, filtering index and legacy BeiDou");
}
'''
with tempfile.TemporaryDirectory(prefix='gnss-pipeline-') as directory:
    source = Path(directory) / 'check.c'
    binary = Path(directory) / 'check'
    source.write_text(header+'\n'.join(function(n) for n in names)+tests)
    flags = shlex.split(os.environ.get('CFLAGS', '-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined'))
    compiler = shlex.split(os.environ.get('CC', 'cc'))
    subprocess.run(compiler + flags + ['-Wno-unused-parameter', '-I', str(Path(__file__).resolve().parents[2] / 'components/gnss/include'), str(source), str(Path(__file__).resolve().parents[2] / 'components/gnss/gnss_m10.c'), str(Path(__file__).resolve().parents[2] / 'components/gnss/ubx.c'), str(Path(__file__).resolve().parents[2] / 'components/gnss/gnss_config_text.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
