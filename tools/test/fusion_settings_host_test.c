#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fusion.h"
#include "fusion_settings.h"
#include "rtc_seal.h"

void fusion_tuning_apply(fusion_t *, const fusion_params_t *);

static void invalid(const char *body)
{
    fusion_settings_request_t before, out;
    memset(&before, 0xa5, sizeof before);
    out = before;
    assert(!fusion_settings_parse(body, strlen(body), &out));
    assert(!memcmp(&before, &out, sizeof out));
}

int main(int argc, char **argv)
{
    fusion_params_t params;
    fusion_params_defaults(&params);
    assert(fusion_params_valid(&params));
    /* Catalog defaults must leave the established production filter unchanged. */
    fusion_t defaults;
    fusion_init(&defaults, NULL, 1);
    const fusion_cfg_t default_cfg = defaults.cfg;
    const car_model_cfg_t default_car = defaults.car;
    const gnss_pvt_cfg_t default_gnss = defaults.gnss;
    const imu_cfg_t default_imu = defaults.imu;
    const health_cfg_t default_health = defaults.health.cfg;
    const mount_est_cfg_t default_mount = defaults.me.cfg;
    fusion_tuning_apply(&defaults, &params);
    assert(!memcmp(&default_cfg, &defaults.cfg, sizeof default_cfg));
    assert(!memcmp(&default_car, &defaults.car, sizeof default_car));
    assert(!memcmp(&default_gnss, &defaults.gnss, sizeof default_gnss));
    assert(!memcmp(&default_imu, &defaults.imu, sizeof default_imu));
    assert(!memcmp(&default_health, &defaults.health.cfg, sizeof default_health));
    assert(!memcmp(&default_mount, &defaults.me.cfg, sizeof default_mount));
    /* Used by the cross-language contract check. */
    if (argc > 1 && !strcmp(argv[1], "--catalog")) {
        for (int i = 0; i < FUSION_PARAM_COUNT; i++) {
            const fusion_param_entry_t *e = &fusion_param_catalog[i];
            printf("%s %.12g %.12g %.12g %d\n", e->name, e->initial, e->min, e->max, e->integer);
        }
        return 0;
    }
    invalid(""); invalid("\n"); invalid("unknown=1"); invalid("still_acc=nan");
    invalid("still_acc=inf"); invalid("still_acc=0x1p-1"); invalid("still_acc=1e-1");
    invalid("still_acc=0.1junk"); invalid("still_acc= 0.1"); invalid("still_acc=0.001");
    invalid("still_acc=0.1\nstill_acc=0.2"); invalid("mount.n_min=6.1");
    invalid("cmd=raw_on\nstill_acc=0.1"); invalid("still_acc=0.1\ncmd=raw_on");
    invalid("cmd=unknown"); invalid("cmd=raw_on\ncmd=raw_off");
    invalid("still_acc=0.1\nhealth.reject_bad=101"); invalid("still_acc=0.1\rfoo=2");
    char large[FUSION_SETTINGS_BODY_MAX + 1]; memset(large, 'a', sizeof large);
    fusion_settings_request_t q;
    assert(!fusion_settings_parse(large, sizeof large, &q));
    assert(!fusion_settings_parse("still_acc=0.1\0x", 15, &q));
    const char *body = "gnss.pos_scale=2\r\nmount.n_min=100\nstill_acc=0.1\n";
    assert(fusion_settings_parse(body, strlen(body), &q));
    fusion_params_merge(&params, &q);
    assert(params.value[FP_GNSS_POS_SCALE] == 2 && params.value[FP_MOUNT_N_MIN] == 100);
    assert(params.value[FP_STILL_ACC] == 0.1f && params.value[FP_IMU_RW_W] == 0.0002f);
    for (int i = 0; i < FUSION_PARAM_COUNT; i++) {
        const fusion_param_entry_t *e = &fusion_param_catalog[i];
        char one[96];
        snprintf(one, sizeof one, "%s=%.12f", e->name, e->min);
        assert(fusion_settings_parse(one, strlen(one), &q));
        snprintf(one, sizeof one, "%s=%.12f", e->name, e->max);
        assert(fusion_settings_parse(one, strlen(one), &q));
    }
    const char *commands[] = { "mount_relearn", "raw_on", "raw_off", "filter_restart", "imu_reinit" };
    for (int i = 0; i < 5; i++) {
        char cmd[64]; snprintf(cmd, sizeof cmd, "cmd=%s\n", commands[i]);
        assert(fusion_settings_parse(cmd, strlen(cmd), &q) && q.command == (fusion_command_t)(i + 1) && q.mask == 0);
    }
    char text[FUSION_SETTINGS_TEXT_MAX];
    assert(fusion_settings_format(text, sizeof text, "94:51:dc:2d:17:b4", "on", false, &params));
    assert(strstr(text, "mac=94:51:dc:2d:17:b4\nfusion=on\nforce_raw=0\nrestart_pending=0\n"));
    assert(strstr(text, "gnss.pos_scale=2\n") && strstr(text, "mount.n_min=100\n"));
    assert(!fusion_settings_format(text, 10, "94:51:dc:2d:17:b4", "on", false, &params));
    params.value[FP_CAR_Q_JERK] = NAN;
    assert(!fusion_params_valid(&params));

    /* Every tuning is applied to the real model; it must survive automatic convergence reset. */
    fusion_params_defaults(&params);
    for (int i = 0; i < FUSION_PARAM_COUNT; i++) params.value[i] *= 2;
    fusion_t f;
    fusion_init(&f, NULL, 1);
    fusion_tuning_apply(&f, &params);
    const float rows[] = {1,0,0, 0,1,0, 0,0,1};
    fusion_set_mount(&f, rows);
    const fusion_cfg_t cfg = f.cfg;
    const car_model_cfg_t car = f.car;
    const imu_cfg_t imu = f.imu;
    const health_cfg_t health = f.health.cfg;
    const mount_est_cfg_t mount = f.me.cfg;
    const float pos_scale = f.gnss.pos_scale, vel_scale = f.gnss.vel_scale, down = f.gnss.vdown_scale;
    f.restart_pending = 1;
    fusion_gnss(&f, 10, 3, -26, -52, 0, 4, 0, 0.3f, 0.1f);
    assert(f.mount_ok && f.started && !f.restart_pending);
    assert(!memcmp(&cfg, &f.cfg, sizeof cfg) && !memcmp(&car, &f.car, sizeof car));
    assert(!memcmp(&imu, &f.imu, sizeof imu) && !memcmp(&health, &f.health.cfg, sizeof health));
    assert(!memcmp(&mount, &f.me.cfg, sizeof mount));
    assert(f.gnss.pos_scale == pos_scale && f.gnss.vel_scale == vel_scale && f.gnss.vdown_scale == down);
    /* Sensor contexts must remain bound to this filter after reset, not a copied struct. */
    assert(f.model.ctx == &f.car && f.s_gnss.ctx == &f.gnss && f.s_imu.ctx == &f.imu);
    assert(f.kf.sensor[f.ig] == &f.s_gnss && f.kf.model.ctx == &f.car);

    /* RTC CRC rejects one-byte damage; settings must also pass semantic validation. */
    struct { uint32_t magic; fusion_params_t params; uint32_t raw, crc; } rtc = {0};
    rtc.params = params;
    rtc_seal(&rtc, sizeof rtc, 0x46535431);
    assert(rtc_sealed(&rtc, sizeof rtc, 0x46535431) && fusion_params_valid(&rtc.params));
    ((unsigned char *)&rtc.params)[3] ^= 1;
    assert(!rtc_sealed(&rtc, sizeof rtc, 0x46535431));
    puts("fusion settings: validation, atomic parsing, catalog boundaries, tuning/reset and RTC passed");
    return 0;
}
