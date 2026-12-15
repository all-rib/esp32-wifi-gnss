/*
 * GNSS + IMU fusion glue: see gnss_fusion.h.
 *
 * One task (core 1) owns the filter: it probes and polls the IMU, feeds the NAV-PVT frames the
 * UART task queued, and computes the rewritten /stream pairs the publisher hands it (so the
 * publisher's stack and the stock path stay as they were). Times are esp_timer seconds.
 *
 * Nothing is allocated for the filter until an IMU answers. The crash-loop guard lives in the
 * reset controller (components/supervisor, reset_ctl.h): this task tells it when it runs, and after
 * a crash loop with the fusion running the fusion stays off at boot (/stream is the receiver's
 * NMEA again) until its retry.
 */
#include "gnss_fusion.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "bb_events.h"
#include "fusion.h"
#include "keep.h"
#include "mount_payload.h"
#include "nmea_fused.h"
#include "reset_ctl.h"
#include "rtc_seal.h"
#include "test_hooks.h"
#include "sdkconfig.h"

#if CONFIG_GNSS_FUSION_IMU_BNO055
#include "bno055.h"
#elif CONFIG_GNSS_FUSION_IMU_MPU6050
#include "mpu6050.h"
#else
#error "GNSS_FUSION needs an IMU choice"
#endif

#define TASK_STACK 10240
#define TASK_PRIO 10
#define TASK_CORE 1
#define PVT_QUEUE_LEN 4
#define NAV_PVT_LEN 92
#define PROBE_TRIES 10
#define PROBE_GAP_MS 300
#define MOUNT_KEEP_AFTER_S 120.0 /* a converged mount is offered to the tablet once it stayed in use this long */
#define STATS_EVERY_S 60.0
#define TEMP_EVERY_S 1.0 /* IMU temperature for the black box */
#define EPOCHS 8
#define PAIR_MAX 128             /* GNSS_NMEA_MAX_SENTENCE_LEN */
#define REWRITE_WAIT_MS 30       /* the publisher sends the pair raw if the task takes longer */
#define G0 9.80665f
#define MOUNT_RTC_MAGIC 0x4d4e5433u /* "MNT3": change it with the layout */

static const char *TAG = "fusion";

typedef struct {
	int64_t rx_us;
	uint8_t p[NAV_PVT_LEN];
} pvt_msg_t;

/*
 * The mount in RTC memory, sealed (rtc_seal.h): a deep sleep, a crash, a watchdog reset or a
 * software restart keep it; a power-on loses it (the tablet gives it back through /keep, kind
 * imu.mount, or the filter learns it again while driving). Nothing is in flash. 48 bytes.
 */
typedef struct {
	uint32_t magic;
	uint8_t known;    /* 1 = rows hold the mount in use */
	uint8_t restored; /* 1 = the tablet gave it back (/keep put); 0 = learned on this antenna */
	uint8_t offer;    /* 1 = learned, offered to the tablet once it stayed in use MOUNT_KEEP_AFTER_S */
	uint8_t reserved;
	float rows[9];    /* forward/left/up in board axes */
	uint32_t crc;
} mount_rtc_t;
RTC_SEAL_LAYOUT(mount_rtc_t);

static RTC_NOINIT_ATTR mount_rtc_t s_mount;
/* s_mount and s_mount_apply: written by the task and by a /keep restore (HTTP task) */
static portMUX_TYPE s_mount_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_mount_apply; /* a mount the tablet gave back waits for the task to use it */
#if CONFIG_POWER_TEST_HOOKS
static volatile bool s_test_mount; /* bench: take a fixed mount as if it had just converged */
#endif

/* One pair handed from the publisher to the task (under s_lock). */
typedef struct {
	uint32_t gen;
	bool pending, done, ok;
	uint8_t gga[PAIR_MAX], rmc[PAIR_MAX];
	uint16_t gga_len, rmc_len;
	size_t cap;
	int64_t rx_us;
} rewrite_req_t;

static fusion_t *s_f; /* allocated once an IMU answered */
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_req_done;
static QueueHandle_t s_pvt_q;
static TaskHandle_t s_task;
static volatile bool s_active;
static volatile bool s_power_paused;
static portMUX_TYPE s_power_lock = portMUX_INITIALIZER_UNLOCKED;
static fusion_power_status_t s_power;
#if CONFIG_GNSS_FUSION_IMU_MPU6050
static fusion_power_mode_t s_power_target;
static bool s_power_pending;
#endif

static void (*s_imu_found)(void);
static rewrite_req_t s_req;

/* UTC time of day of each recent NAV-PVT (ms, 10 ms steps) and its epoch in filter time (s) */
static struct {
	int32_t tod_ms;
	double t;
} s_epochs[EPOCHS];
static int s_epoch_i;

/* task only */
static nmea_fill_t s_fill;
static int s_last_mode = -1;
static uint32_t s_samples, s_faults, s_steps, s_rewrites;
static volatile uint32_t s_samples_total; /* never reset: the black box's liveness counter */
static volatile int16_t s_temp_c10 = INT16_MIN;
static int64_t s_busy_us, s_busy_max_us;

#define SETTINGS_RTC_MAGIC 0x46535431u /* FST1; change with the catalog/layout */
typedef struct {
    uint32_t magic;
    fusion_params_t params;
    uint32_t raw;
    uint32_t crc;
} settings_rtc_t;
RTC_SEAL_LAYOUT(settings_rtc_t);
static RTC_NOINIT_ATTR settings_rtc_t s_settings_rtc;
static fusion_params_t s_params;
static bool s_params_ready, s_force_raw, s_mount_restored;
static portMUX_TYPE s_api_lock = portMUX_INITIALIZER_UNLOCKED;
static gnss_fusion_status_t s_status;
static SemaphoreHandle_t s_control_gate, s_control_done;
enum { CONTROL_IDLE, CONTROL_QUEUED, CONTROL_RUNNING, CONTROL_DONE };
static int s_control_state;
static fusion_settings_request_t s_control_request;
static esp_err_t s_control_result;
static int64_t s_sample_us;
static uint32_t s_accepted_base, s_rejected_base, s_manual_recoveries;
static int64_t s_peak_busy_us;
static fusion_out_t s_output;
static bool s_output_valid;
static void status_publish(void);
void fusion_tuning_apply(fusion_t *f, const fusion_params_t *params);

static void count_filter_before_reset(void)
{
    const kf_sensor_stats_t *gs = &s_f->kf.stats[s_f->ig];
    s_accepted_base += gs->accepted + gs->forced;
    s_rejected_base += gs->rejected;
}

static void runtime_init(fusion_t *f, const float *rows)
{
    fusion_init(f, NULL, 1);
    fusion_tuning_apply(f, &s_params);
    if (rows) fusion_set_mount(f, rows);
    memset(&s_fill, 0, sizeof s_fill);
    memset(s_epochs, 0, sizeof s_epochs);
    s_last_mode = -1;
    s_output_valid = false;
}

static double now_s(void)
{
	return (double)esp_timer_get_time() / 1e6;
}

/* --- IMU -------------------------------------------------------------------------------------- */

#if CONFIG_GNSS_FUSION_IMU_BNO055

#define IMU_NAME "bno055"
#define IMU_PERIOD_MS 10 /* 100 Hz, the chip's fusion output rate */
#define BNO_SAVE_HOLD 100 /* samples a calibration level must hold before it is kept */
#define BNO_RTC_MAGIC 0x424e4f31u /* "BNO1" */

static bno055_t s_imu = {
	.sda = CONFIG_GNSS_FUSION_I2C_SDA,
	.scl = CONFIG_GNSS_FUSION_I2C_SCL,
	.addr = 0x28,
	.mode = BNO055_MODE_NDOF,
};
static uint8_t s_profile[BNO055_PROFILE_BYTES];
static bool s_have_profile;
static int s_calib_level, s_calib_hold;

/* The chip's own calibration, kept in RTC memory (sealed): lost at a power-on, never in flash. */
typedef struct {
	uint32_t magic;
	uint8_t profile[BNO055_PROFILE_BYTES];
	uint8_t reserved[2];
	uint32_t crc;
} bno_rtc_t;
RTC_SEAL_LAYOUT(bno_rtc_t);
_Static_assert(BNO055_PROFILE_BYTES == 22, "bno_rtc_t padding assumes 22 profile bytes");
static RTC_NOINIT_ATTR bno_rtc_t s_bno_rtc;

static bool profile_load(void)
{
	if (!rtc_sealed(&s_bno_rtc, sizeof s_bno_rtc, BNO_RTC_MAGIC)) {
		return false;
	}
	memcpy(s_profile, s_bno_rtc.profile, sizeof s_profile);
	int ff = 0;
	for (size_t i = 0; i < sizeof s_profile; i++) {
		ff += s_profile[i] == 0xFF;
	}
	return ff < (int)sizeof s_profile; /* all 0xFF: read off a dead bus, never write it back */
}

static esp_err_t imu_probe(void)
{
	static bool loaded;
	if (!loaded) {
		s_have_profile = profile_load();
		loaded = true;
	}
	const esp_err_t err = bno055_init(&s_imu, s_have_profile ? s_profile : NULL);
	ESP_LOGI(TAG, "%s @0x%02x: %s (id 0x%02x ids %02x/%02x/%02x st 0x%02x, %s)", IMU_NAME, s_imu.addr,
		 esp_err_to_name(err), s_imu.chip_id, s_imu.sensor_ids[0], s_imu.sensor_ids[1],
		 s_imu.sensor_ids[2], s_imu.st_result, s_have_profile ? "profile" : "no profile");
	return err;
}

/* Stores the chip's own calibration once it reached a new level and held it for a second. */
static void profile_maybe_store(const bno055_sample_t *s)
{
	if (s->sys_status != 5) {
		s_calib_hold = 0;
		return;
	}
	const int gyr = (s->calib >> 4) & 3, acc = (s->calib >> 2) & 3, mag = s->calib & 3;
	const int now = (gyr == 3 && acc == 3) ? (mag == 3 ? 2 : 1) : 0;
	s_calib_hold = now > s_calib_level ? s_calib_hold + 1 : 0;
	if (s_calib_hold < BNO_SAVE_HOLD) {
		return;
	}
	s_calib_hold = 0;
	s_calib_level = now;
	uint8_t p[BNO055_PROFILE_BYTES];
	esp_err_t err = bno055_get_profile(&s_imu, p);
	if (err == ESP_OK && !(s_have_profile && !memcmp(p, s_profile, sizeof p))) {
		memset(&s_bno_rtc, 0, sizeof s_bno_rtc);
		memcpy(s_bno_rtc.profile, p, sizeof p);
		rtc_seal(&s_bno_rtc, sizeof s_bno_rtc, BNO_RTC_MAGIC);
		memcpy(s_profile, p, sizeof p);
		s_have_profile = true;
	}
	ESP_LOGI(TAG, "%s calibration level %d (0x%02x): %s", IMU_NAME, now, s->calib, esp_err_to_name(err));
}

/* One poll: feeds the filter (caller holds s_lock). */
static void imu_poll(bool late)
{
	bno055_sample_t s;
	const double t = now_s();
	const bool ok = bno055_read(&s_imu, &s) == ESP_OK;
	if (!ok || late) {
		s_faults++;
	}
	if (!ok) {
		s_f->imu_fault = 1; /* no sample: the health monitor holds off fusion for a while */
		return;
	}
	const float a[3] = { s.acc[0] / (100 * G0), s.acc[1] / (100 * G0), s.acc[2] / (100 * G0) };
	const float g[3] = { s.gyr[0] / 16.0f, s.gyr[1] / 16.0f, s.gyr[2] / 16.0f };
	fusion_imu(s_f, t, a, g, 0);
	s_samples++;
	s_samples_total++;
    s_sample_us = esp_timer_get_time();
	xSemaphoreGive(s_lock);
	profile_maybe_store(&s); /* may pause the chip ~35 ms: outside the lock */
	xSemaphoreTake(s_lock, portMAX_DELAY);
}

static esp_err_t imu_temp(int16_t *c10)
{
	return bno055_read_temp(&s_imu, c10);
}

#elif CONFIG_GNSS_FUSION_IMU_MPU6050

#define IMU_NAME "mpu6050"
#define IMU_PERIOD_MS 50 /* FIFO drained every 50 ms (200 Hz samples) */
#define IMU_RATE_HZ 200

static mpu6050_t s_imu = {
	.sda = CONFIG_GNSS_FUSION_I2C_SDA,
	.scl = CONFIG_GNSS_FUSION_I2C_SCL,
	.addr = 0x68,
	.dlpf_cfg = 3,                 /* 44 Hz accel / 42 Hz gyro: anti-alias for 200 Hz */
	.smplrt_div = 4,               /* 1 kHz / 5 = 200 Hz */
	.accel_fs = MPU6050_ACCEL_4G,  /* gravity + bumps well inside +-4 g */
	.gyro_fs = MPU6050_GYRO_500DPS,
};

static esp_err_t imu_probe(void)
{
	const esp_err_t err = mpu6050_init(&s_imu);
	ESP_LOGI(TAG, "%s @0x%02x: %s (WHO_AM_I 0x%02x)", IMU_NAME, s_imu.addr, esp_err_to_name(err), s_imu.who_am_i);
	return err;
}

/* An unused BNO055 was present on the probe rig. Suspend only a positively
 * identified BNO, using the MPU owner's existing bus, as in power-probe. */
static void suspend_unused_bno(void)
{
    if (!s_imu.bus || i2c_master_probe(s_imu.bus, 0x28, 20) != ESP_OK) return;
    const i2c_device_config_t cfg = { .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x28, .scl_speed_hz = 100000 };
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t err = i2c_master_bus_add_device(s_imu.bus, &cfg, &dev);
    if (err != ESP_OK) return;
    uint8_t reg = 0, id = 0;
    err = i2c_master_transmit_receive(dev, &reg, 1, &id, 1, 50);
    if (err == ESP_OK && id == 0xa0) {
        const uint8_t page[] = { 0x07, 0 }, config[] = { 0x3d, 0 }, suspend[] = { 0x3e, 2 };
        err = i2c_master_transmit(dev, page, 2, 50);
        if (err == ESP_OK) err = i2c_master_transmit(dev, config, 2, 50);
        vTaskDelay(pdMS_TO_TICKS(25));
        if (err == ESP_OK) err = i2c_master_transmit(dev, suspend, 2, 50);
        reg = 0x3e;
        uint8_t mode = 0xff;
        if (err == ESP_OK) err = i2c_master_transmit_receive(dev, &reg, 1, &mode, 1, 50);
        ESP_LOGI(TAG, "unused BNO suspend: %s, mode 0x%02x", esp_err_to_name(err), mode);
    }
    i2c_master_bus_rm_device(dev);
}

/* Separate from the navigation filter's standstill: retain engine vibration. */
static void motion_sample(const float a[3], bool resting)
{
    static float low[3];
    static bool have_low;
    const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000);
    if (!have_low) {
        memcpy(low, a, sizeof low);
        have_low = true;
    }
    const float alpha = resting ? 0.611f : 0.136f; /* 5 Hz LP, 20 / 200 Hz samples */
    float level = 0;
    for (int i = 0; i < 3; i++) {
        low[i] += alpha * (a[i] - low[i]);
        const float hp = fabsf(a[i] - low[i]);
        if (hp > level) level = hp;
    }
    /* A single noisy 5 ms sample must not restart a five-minute timer.
     * RMS over 100 ms in ACTIVE, 200 ms in REST; all axes, no GNSS drift. */
    static float energy;
    static unsigned count, moving_windows;
    static uint32_t last_logged;
    static bool was_resting;
    if (was_resting != resting) { energy = 0; count = moving_windows = 0; was_resting = resting; }
    energy += level * level;
    count++;
    const bool window = count >= (resting ? 4 : 20);
    const uint32_t mg = window ? (uint32_t)(sqrtf(energy / count) * 1000) : 0;
    /* Stationary bench has isolated ~400 ms transients. Require sustained motion:
     * 5 x 100 ms in ACTIVE, 3 x 200 ms in REST. Engine threshold is still provisional. */
    const unsigned required = resting ? 3 : 5;
    if (window) moving_windows = mg >= CONFIG_POWER_MOTION_RMS_MG ? (moving_windows < required ? moving_windows + 1 : required) : 0;
    const bool moving = window && moving_windows >= required;
    taskENTER_CRITICAL(&s_power_lock);
    s_power.last_sample_s = now;
    if (window) {
        s_power.motion_mg = mg;
        if (mg > s_power.peak_mg) s_power.peak_mg = mg;
    }
    if (moving || s_power.last_motion_s == 0) s_power.last_motion_s = now;
    if (moving) {
        s_power.last_motion_mg = mg;
        s_power.motion_events++;
    }
    taskEXIT_CRITICAL(&s_power_lock);
    if (moving && now != last_logged) {
        last_logged = now;
        ESP_LOGI(TAG, "power motion: %lu mg RMS sustained for at least %u ms",
                 (unsigned long)mg, resting ? 600u : 500u);
    }
    if (window) { energy = 0; count = 0; }
}

static void imu_poll(bool late)
{
    if (s_power_paused) {
        int16_t raw[3];
        if (mpu6050_read_accel(&s_imu, raw) == ESP_OK) {
            const float k = (float)(1 << s_imu.accel_fs) / 16384;
            const float a[3] = { raw[0]*k, raw[1]*k, raw[2]*k };
            motion_sample(a, true);
            s_samples++;
            s_samples_total++;
    s_sample_us = esp_timer_get_time();
        } else s_faults++;
        return;
    }
    int16_t s[MPU6050_MAX_BATCH][6];
    bool overrun = false;
	uint8_t entries = 0;
	const int n = mpu6050_read_fifo(&s_imu, s, MPU6050_MAX_BATCH, &entries, &overrun);
	const double t = now_s();
	if (n < 0 || overrun || late) {
		s_faults++;
		s_f->imu_fault = 1;
	}
	const float ka = (float)(1 << s_imu.accel_fs) / 16384, kg = (float)(1 << s_imu.gyro_fs) / 131;
	for (int i = 0; i < n; i++) {
		const float a[3] = { s[i][0] * ka, s[i][1] * ka, s[i][2] * ka };
		const float g[3] = { s[i][3] * kg, s[i][4] * kg, s[i][5] * kg };
        motion_sample(a, s_power_paused);
        if (!s_power_paused) {
            fusion_imu(s_f, t - (double)(n - 1 - i) / IMU_RATE_HZ, a, g, 0);
        }
		s_samples++;
		s_samples_total++;
    s_sample_us = esp_timer_get_time();
	}
}

static esp_err_t imu_temp(int16_t *c10)
{
	return mpu6050_read_temp(&s_imu, c10);
}

#endif

/* --- mount in RTC memory, and /keep ------------------------------------------------------------- */

static void mount_seal(void)
{
	rtc_seal(&s_mount, sizeof s_mount, MOUNT_RTC_MAGIC);
}

/* Caller holds s_mount_lock. RTC garbage (a power-on) becomes "no mount". */
static void mount_check(void)
{
	if (!rtc_sealed(&s_mount, sizeof s_mount, MOUNT_RTC_MAGIC) || s_mount.known > 1 || s_mount.restored > 1 ||
	    s_mount.offer > 1) {
		memset(&s_mount, 0, sizeof s_mount);
		mount_seal();
	}
}

/*
 * When the filter (re)starts: the mount kept in RTC memory, if any, including one the tablet just
 * gave back. *offer (may be NULL): it was learned here and not offered to the tablet yet.
 */
static bool mount_load(float rows[9], bool *offer)
{
	taskENTER_CRITICAL(&s_mount_lock);
	mount_check();
	bool known = s_mount.known;
	for (int i = 0; known && i < 9; i++) {
		known = isfinite(s_mount.rows[i]);
	}
	if (known) {
		memcpy(rows, s_mount.rows, sizeof s_mount.rows);
	}
	const bool restored = known && s_mount.restored, learned_not_offered = known && s_mount.offer;
	s_mount_apply = false; /* the caller starts the filter with it */
	taskEXIT_CRITICAL(&s_mount_lock);
	s_mount_restored = restored;
	if (offer) {
		*offer = learned_not_offered;
	}
	return known;
}

/*
 * The filter's mount converged (rows): kept, offered to the tablet once it stayed in use
 * MOUNT_KEEP_AFTER_S. False when a mount the tablet gave back came first: that one is used.
 */
static bool mount_learned(const float rows[9])
{
	taskENTER_CRITICAL(&s_mount_lock);
	const bool tablet_first = s_mount_apply;
	if (!tablet_first) {
		s_mount.known = 1;
		s_mount.restored = 0;
		s_mount.offer = 1;
		memcpy(s_mount.rows, rows, sizeof s_mount.rows);
		mount_seal();
	}
	taskEXIT_CRITICAL(&s_mount_lock);
	if (tablet_first) {
		ESP_LOGI(TAG, "mount converged, but the tablet gave one back first: using the tablet's");
		return false;
	}
	s_mount_restored = false;
	bb_event(BB_EV_MOUNT_LEARNED);
	ESP_LOGI(TAG, "mount kept in RTC memory; offered to the tablet if still in use after %.0f s", MOUNT_KEEP_AFTER_S);
	return true;
}

/* The health monitor dropped the mount, or a re-learn was asked: forget it, and ask the tablet to. */
static void mount_forget(const char *why)
{
	taskENTER_CRITICAL(&s_mount_lock);
	mount_check();
	const bool had = s_mount.known;
	memset(&s_mount, 0, sizeof s_mount);
	mount_seal();
	s_mount_apply = false;
	taskEXIT_CRITICAL(&s_mount_lock);
	s_mount_restored = false;
	if (had) {
		bb_event(BB_EV_MOUNT_DROPPED);
	}
	ESP_LOGI(TAG, "mount forgotten (%s); the tablet is asked to forget it too", why);
	keep_offer(KEEP_IMU_MOUNT, NULL, 0);
}

/* The learned mount stayed in use MOUNT_KEEP_AFTER_S: offer it to the tablet (/keep imu.mount). */
static void mount_offer(void)
{
	float rows[9];
	taskENTER_CRITICAL(&s_mount_lock);
	const bool offer = s_mount.known && s_mount.offer && !s_mount.restored;
	if (offer) {
		memcpy(rows, s_mount.rows, sizeof rows);
		s_mount.offer = 0;
		mount_seal();
	}
	taskEXIT_CRITICAL(&s_mount_lock);
	if (offer) {
		uint8_t p[MOUNT_PAYLOAD_LEN];
		mount_payload_encode(rows, p);
		keep_offer(KEEP_IMU_MOUNT, p, sizeof p);
	}
}

/* A mount the tablet gave back, waiting for the task (caller holds s_lock: the filter restarts). */
static bool mount_take_restored(float rows[9])
{
	taskENTER_CRITICAL(&s_mount_lock);
	const bool take = s_mount_apply && s_mount.known;
	if (take) {
		memcpy(rows, s_mount.rows, sizeof s_mount.rows);
	}
	s_mount_apply = false;
	taskEXIT_CRITICAL(&s_mount_lock);
	return take;
}

bool gnss_fusion_mount_restore(const uint8_t *data, size_t len)
{
	float rows[9];
	if (!mount_payload_decode(data, len, rows)) {
		ESP_LOGW(TAG, "mount from the tablet not used: not a valid imu.mount payload (%u bytes)", (unsigned)len);
		return false;
	}
	taskENTER_CRITICAL(&s_mount_lock);
	mount_check();
	const bool take = !s_mount.known; /* a mount learned here before the restore wins */
	if (take) {
		s_mount.known = 1;
		s_mount.restored = 1;
		s_mount.offer = 0;
		memcpy(s_mount.rows, rows, sizeof rows);
		mount_seal();
		s_mount_apply = true; /* the task restarts the filter with it */
	}
	taskEXIT_CRITICAL(&s_mount_lock);
	ESP_LOGI(TAG, "%s", take ? "mount restored from the tablet" : "mount from the tablet not used: one was learned here first");
	return take;
}

#if CONFIG_POWER_TEST_HOOKS
esp_err_t gnss_fusion_test_mount(void)
{
	if (!s_active || !s_f) {
		return ESP_ERR_INVALID_STATE;
	}
	s_test_mount = true;
	return ESP_OK;
}
#endif

static uint32_t rd_u32(const uint8_t *p)
{
	uint32_t v;
	memcpy(&v, p, 4);
	return v;
}

static int32_t rd_i32(const uint8_t *p)
{
	int32_t v;
	memcpy(&v, p, 4);
	return v;
}

/* NAV-PVT -> filter (caller holds s_lock). */
static void handle_pvt(const pvt_msg_t *m)
{
	const uint8_t *b = m->p;
	const double t_rx = (double)m->rx_us / 1e6;
	if (b[11] & 0x02) { /* validTime: remember this epoch's UTC time of day for the NMEA pairs */
		const double ms = ((b[8] * 60 + b[9]) * 60 + b[10]) * 1000.0 + rd_i32(b + 16) / 1e6;
		int32_t tod = (int32_t)lround(ms / 10) * 10;
		tod = (tod % 86400000 + 86400000) % 86400000;
		s_epochs[s_epoch_i].tod_ms = tod;
		s_epochs[s_epoch_i].t = t_rx - s_f->cfg.gnss_latency;
		s_epoch_i = (s_epoch_i + 1) % EPOCHS;
	}
	if (s_f->restart_pending) {
        count_filter_before_reset();
        s_output_valid = false;
    }
	fusion_gnss(s_f, t_rx, b[20], rd_i32(b + 28) * 1e-7, rd_i32(b + 24) * 1e-7, rd_i32(b + 48) / 1e3f,
		    rd_i32(b + 52) / 1e3f, rd_i32(b + 56) / 1e3f, rd_u32(b + 40) / 1e3f, rd_u32(b + 68) / 1e3f);
}

/* Runs on the I2C owner; the supervisor only posts and observes. */
static void power_service(void)
{
#if CONFIG_GNSS_FUSION_IMU_MPU6050
    taskENTER_CRITICAL(&s_power_lock);
    const bool pending = s_power_pending;
    const fusion_power_mode_t target = s_power_target;
    s_power_pending = false;
    taskEXIT_CRITICAL(&s_power_lock);
    if (!pending) return;
    s_power_paused = true;
    esp_err_t err;
    if (target == FUSION_POWER_REST) {
        suspend_unused_bno();
        err = mpu6050_rest(&s_imu);
    } else if (target == FUSION_POWER_ARMED) {
        err = mpu6050_arm_motion_wake(&s_imu, 4);
    } else {
        err = mpu6050_init(&s_imu);
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (err == ESP_OK && target == FUSION_POWER_ACTIVE) {
        float rows[9];
        const bool mounted = mount_load(rows, NULL);
        count_filter_before_reset();
        runtime_init(s_f, mounted ? rows : NULL);
        memset(&s_fill, 0, sizeof s_fill);
        memset(s_epochs, 0, sizeof s_epochs);
        s_last_mode = -1;
        s_power_paused = false;
    }
    xQueueReset(s_pvt_q);
    s_req.ok = false;
    s_req.done = true;
    xSemaphoreGive(s_lock);
    xSemaphoreGive(s_req_done);
    taskENTER_CRITICAL(&s_power_lock);
    if (err == ESP_OK) s_power.mode = target;
    s_power.result = err;
    s_power.busy = false;
    taskEXIT_CRITICAL(&s_power_lock);
    ESP_LOGI(TAG, "power: IMU mode %d: %s, stack free %u", target,
             esp_err_to_name(err), (unsigned)uxTaskGetStackHighWaterMark(NULL));
#endif
}

/* --- task ------------------------------------------------------------------------------------- */

static void status_publish(void)
{
    const int64_t now = esp_timer_get_time();
    static int64_t rate_at;
    static uint32_t rate_samples;
    static float rate;
    if (rate_at && now > rate_at)
        rate = (float)((double)(s_samples_total - rate_samples) * 1e6 / (now - rate_at));
    rate_at = now;
    rate_samples = s_samples_total;
    const kf_sensor_stats_t *gs = &s_f->kf.stats[s_f->ig];
    gnss_fusion_status_t st = {
        .available = true, .metrics_valid = s_output_valid, .force_raw = s_force_raw,
        .imu = IMU_NAME, .mode = s_force_raw || s_power_paused ? "raw" : health_name(s_f->mode),
        .mount = s_f->mount_ok ? (s_mount_restored ? "restored" : "learned") : "learning",
        .addr = s_imu.addr, .at_us = now, .sample_us = s_sample_us,
        .samples = s_samples_total, .overruns = s_imu.overruns, .i2c_errors = s_imu.i2c_errors,
        .recoveries = s_imu.bus_resets + s_manual_recoveries, .rate_hz = rate, .temp_c10 = s_temp_c10,
        .running = !s_power_paused && s_f->started && s_f->kf.running,
        .accepted = s_accepted_base + gs->accepted + gs->forced,
        .rejected = s_rejected_base + gs->rejected, .rejects_in_row = gs->consecutive_rejects,
        .nis = s_f->health.nis_avg, .sigma_pos = s_output.sigma_pos,
        .sigma_hdg = s_output.sigma_hdg_deg, .still = s_f->is_still,
        .mount_windows = s_f->me.n, .busy_max_ms = s_peak_busy_us / 1000.0f,
    };
#if CONFIG_GNSS_FUSION_IMU_MPU6050
    st.who_am_i = s_imu.who_am_i;
    st.stalls = s_imu.fifo_stalls;
    if (st.who_am_i == MPU6500_WHO_AM_I) st.imu = "mpu6500";
#else
    st.who_am_i = s_imu.chip_id;
#endif
    if (s_output_valid) {
        const int a = kf_aug(&s_f->kf, s_f->ii);
        st.bias_w = s_output.x[a] * (180.0f / 3.14159265358979323846f);
        st.bias_f = s_output.x[a + 1];
    }
    if (s_f->mount_ok) {
        const float *r = s_f->imu.mount;
        const float deg = 180.0f / 3.14159265358979323846f;
        st.ypr[0] = atan2f(r[1], r[0]) * deg;
        st.ypr[1] = asinf(fmaxf(-1, fminf(1, -r[2]))) * deg;
        st.ypr[2] = atan2f(r[5], r[8]) * deg;
    }
    taskENTER_CRITICAL(&s_api_lock);
    s_status = st;
    taskEXIT_CRITICAL(&s_api_lock);
}

/* One outstanding control transaction, owned by this task; no HTTP task touches I2C. */
static void control_service(void)
{
    taskENTER_CRITICAL(&s_api_lock);
    if (s_control_state != CONTROL_QUEUED) {
        taskEXIT_CRITICAL(&s_api_lock);
        return;
    }
    s_control_state = CONTROL_RUNNING;
    const fusion_settings_request_t q = s_control_request;
    taskEXIT_CRITICAL(&s_api_lock);

    esp_err_t result = ESP_OK;
    if (s_power_paused) result = ESP_ERR_INVALID_STATE;
    if (result == ESP_OK && q.command == FC_IMU_REINIT) {
        result = imu_probe();
        if (result == ESP_OK) s_manual_recoveries++;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (result == ESP_OK) {
        const bool restart = q.command == FC_SETTINGS || q.command == FC_FILTER_RESTART ||
                             q.command == FC_MOUNT_RELEARN || q.command == FC_IMU_REINIT;
        taskENTER_CRITICAL(&s_api_lock);
        if (q.command == FC_SETTINGS) fusion_params_merge(&s_params, &q);
        if (q.command == FC_RAW_ON) s_force_raw = true;
        if (q.command == FC_RAW_OFF) s_force_raw = false;
        taskEXIT_CRITICAL(&s_api_lock);
        s_settings_rtc.params = s_params;
        s_settings_rtc.raw = s_force_raw;
        rtc_seal(&s_settings_rtc, sizeof s_settings_rtc, SETTINGS_RTC_MAGIC);
        if (q.command == FC_MOUNT_RELEARN) {
            keep_unwant(KEEP_IMU_MOUNT); /* the old mount must not come back from the tablet */
            mount_forget("re-learn asked");
        }
        if (restart) {
            float rows[9];
            const bool mounted = mount_load(rows, NULL);
            count_filter_before_reset();
            runtime_init(s_f, mounted ? rows : NULL);
            xQueueReset(s_pvt_q);
            /* A publisher may already be waiting for a pair from before this reset. */
            s_req.ok = false;
            s_req.done = true;
            xSemaphoreGive(s_req_done);
        }
    } else if (q.command == FC_IMU_REINIT) {
        s_f->imu_fault = 1; /* unsuccessful discovery must never look like a healthy filter */
    }
    xSemaphoreGive(s_lock);
    status_publish();
    taskENTER_CRITICAL(&s_api_lock);
    s_control_result = result;
    s_control_state = CONTROL_DONE;
    taskEXIT_CRITICAL(&s_api_lock);
    xSemaphoreGive(s_control_done);
}

void gnss_fusion_settings_get(fusion_params_t *out, bool *active, bool *raw)
{
    taskENTER_CRITICAL(&s_api_lock);
    const bool ready = s_params_ready;
    if (ready) *out = s_params;
    *raw = ready && s_force_raw;
    *active = s_active;
    taskEXIT_CRITICAL(&s_api_lock);
    if (!ready) fusion_params_defaults(out);
}

void gnss_fusion_status_get(gnss_fusion_status_t *out)
{
    taskENTER_CRITICAL(&s_api_lock);
    *out = s_status;
    taskEXIT_CRITICAL(&s_api_lock);
}

esp_err_t gnss_fusion_control(const fusion_settings_request_t *q, uint32_t wait_ms)
{
    if (!s_control_gate || !s_task || !s_active || !s_f) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_control_gate, 0) != pdTRUE) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_control_done, 0);
    taskENTER_CRITICAL(&s_api_lock);
    if (s_control_state == CONTROL_RUNNING || s_control_state == CONTROL_QUEUED) {
        taskEXIT_CRITICAL(&s_api_lock);
        xSemaphoreGive(s_control_gate);
        return ESP_ERR_INVALID_STATE;
    }
    /* Completion state, not the semaphore alone, identifies this transaction. */
    s_control_request = *q;
    s_control_state = CONTROL_QUEUED;
    taskEXIT_CRITICAL(&s_api_lock);
    xTaskNotifyGive(s_task);
    const TickType_t start = xTaskGetTickCount(), budget = pdMS_TO_TICKS(wait_ms);
    esp_err_t result = ESP_ERR_TIMEOUT;
    for (;;) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed < budget) xSemaphoreTake(s_control_done, budget - elapsed);
        taskENTER_CRITICAL(&s_api_lock);
        const bool done = s_control_state == CONTROL_DONE;
        const bool expired = xTaskGetTickCount() - start >= budget;
        if (done) result = s_control_result;
        else if (expired && s_control_state == CONTROL_QUEUED) s_control_state = CONTROL_IDLE;
        taskEXIT_CRITICAL(&s_api_lock);
        if (done || expired) break;
    }
    /* If already running, the owner finishes it. Another caller sees busy until then. */
    xSemaphoreGive(s_control_gate);
    return result;
}

/* The publisher's pair, rewritten if the health monitor says so (caller holds s_lock). */
static void serve_rewrite(void)
{
	rewrite_req_t *q = &s_req;
	if (!q->pending || q->done) {
		return;
	}
    q->ok = false;
    if (s_power_paused) { q->done = true; return; }
    nmea_fill_update(&s_fill, q->gga, q->gga_len);
	/* the pair's epoch in filter time: the NAV-PVT with the same UTC time of day */
	const int32_t tod = nmea_gga_tod_ms(q->gga, q->gga_len);
	double t = (double)q->rx_us / 1e6; /* the pair completes within its own epoch */
	for (int i = 0; i < EPOCHS; i++) {
		if (tod >= 0 && s_epochs[i].tod_ms == tod && s_epochs[i].t > 0) {
			t = s_epochs[i].t;
			break;
		}
	}
	if (s_f->started && t < s_f->kf.t) {
		t = s_f->kf.t;
	}
	fusion_out_t o = {0};
	const health_mode_t mode = fusion_output(s_f, t, &o);
    s_output = o;
    s_output_valid = s_f->started;
	if ((int)mode != s_last_mode) {
		ESP_LOGI(TAG, "mode %s", health_name(mode));
		s_last_mode = (int)mode;
	}
	if (!s_force_raw && (mode == HEALTH_FUSED || mode == HEALTH_ESTIMATED)) {
		q->ok = nmea_fused_pair(q->gga, &q->gga_len, q->rmc, &q->rmc_len, q->cap, o.lat, o.lon, o.speed,
					o.course_deg, mode == HEALTH_ESTIMATED, &s_fill);
		s_rewrites += q->ok;
	}
	q->done = true;
#if CONFIG_GNSS_FUSION_TEST_CRASH_S > 0
	static double first_fused;
	if (q->ok && first_fused == 0) {
		first_fused = now_s();
	}
	if (first_fused > 0 && now_s() - first_fused > CONFIG_GNSS_FUSION_TEST_CRASH_S) {
		ESP_LOGE(TAG, "test crash (CONFIG_GNSS_FUSION_TEST_CRASH_S)");
		abort();
	}
#endif
}

static void fusion_task(void *arg)
{
	reset_ctl_running(RP_PART_IMU, true);
	esp_err_t err = ESP_FAIL;
	for (int i = 0; i < PROBE_TRIES && err != ESP_OK; i++) {
		if (i > 0) {
			vTaskDelay(pdMS_TO_TICKS(PROBE_GAP_MS));
		}
		err = imu_probe();
	}
	fusion_t *f = err == ESP_OK ? heap_caps_calloc(1, sizeof *f, MALLOC_CAP_8BIT) : NULL;
	if (!f) {
		ESP_LOGI(TAG, "%s: /stream stays the receiver's NMEA",
			 err != ESP_OK ? "no IMU" : "no memory for the filter");
		reset_ctl_running(RP_PART_IMU, false);
		s_task = NULL;
		vTaskDelete(NULL);
		return;
	}
	float rows[9];
	bool offer = false;
	const bool have_mount = mount_load(rows, &offer);
	runtime_init(f, have_mount ? rows : NULL);
	xSemaphoreTake(s_lock, portMAX_DELAY);
	s_f = f;
	xSemaphoreGive(s_lock);
	ESP_LOGI(TAG, "%s found, mount %s; filter %u bytes, free heap %u", IMU_NAME,
		 !have_mount ? "not known yet (found while driving)" : s_mount_restored ? "from the tablet (RTC memory)" : "from RTC memory", (unsigned)sizeof *f,
		 (unsigned)esp_get_free_heap_size());
	s_active = true;
    status_publish();
	if (s_imu_found) {
		s_imu_found();
	}

	const double t_start = now_s();
	/* a mount kept in RTC memory that was still waiting for its offer waits again from here */
	double offer_at = offer ? t_start + MOUNT_KEEP_AFTER_S : 0;
	double next_stats = t_start + STATS_EVERY_S, next_temp = t_start;
	const TickType_t period = pdMS_TO_TICKS(IMU_PERIOD_MS) > 0 ? pdMS_TO_TICKS(IMU_PERIOD_MS) : 1;
	TickType_t next = xTaskGetTickCount() + period;
	/* On the task watchdog from here (the IMU probe above may take a few seconds): a stuck poll
	 * resets the ESP, and the reset controller counts it as a crash. */
	ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
	for (;;) {
		esp_task_wdt_reset();
		test_hooks_point(TH_TASK_FUSION, RP_PART_IMU, (uint32_t)(now_s() - t_start));
		/* sleep until the next IMU poll, or until the publisher hands over a pair */
		const TickType_t tick = xTaskGetTickCount();
        ulTaskNotifyTake(pdTRUE, (int32_t)(next - tick) > 0 ? next - tick : 0);
        power_service();
        control_service();
        if (esp_timer_get_time() - s_status.at_us >= 1000000) status_publish();
        taskENTER_CRITICAL(&s_power_lock);
        const bool armed = s_power.mode == FUSION_POWER_ARMED;
        taskEXIT_CRITICAL(&s_power_lock);
        if (armed) {
            vTaskDelay(pdMS_TO_TICKS(100)); /* do not read INT_STATUS: preserve the motion latch */
            next = xTaskGetTickCount() + period;
            continue;
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
		const bool served = s_req.pending && !s_req.done;
		serve_rewrite();
		xSemaphoreGive(s_lock);
		if (served) {
			xSemaphoreGive(s_req_done);
		}
		const TickType_t now_tick = xTaskGetTickCount();
		if ((int32_t)(now_tick - next) < 0) {
			continue;
		}
		const bool late = (int32_t)(now_tick - next) >= (int32_t)period;
		next = late ? now_tick + period : next + period;

		const int64_t t0 = esp_timer_get_time();
		xSemaphoreTake(s_lock, portMAX_DELAY);
		pvt_msg_t m;
		while (xQueueReceive(s_pvt_q, &m, 0) == pdTRUE) {
            if (!s_power_paused) handle_pvt(&m);
		}
		imu_poll(late);
		bool injected = false;
		if (!s_power_paused && mount_take_restored(rows)) {
			/* the tablet gave the mount back: the filter starts again with it (it ran on GNSS) */
			count_filter_before_reset();
			runtime_init(s_f, rows);
			s_mount_restored = true;
			offer_at = 0;
		}
#if CONFIG_POWER_TEST_HOOKS
		if (s_test_mount && !s_power_paused) {
			static const float TEST_ROWS[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
			s_test_mount = false;
			memcpy(rows, TEST_ROWS, sizeof rows);
			count_filter_before_reset();
			runtime_init(s_f, rows);
			injected = true;
		}
#endif
		const int ev = injected ? 1 : s_power_paused ? 0 : fusion_mount_event(s_f, rows);
		const int mount_ok = s_f->mount_ok;
		xSemaphoreGive(s_lock);
		const int64_t busy = esp_timer_get_time() - t0;
		s_busy_us += busy;
		s_busy_max_us = busy > s_busy_max_us ? busy : s_busy_max_us;
        if (busy > s_peak_busy_us) s_peak_busy_us = busy;
		s_steps++;

		const double t = now_s();
		if (ev > 0) {
			ESP_LOGI(TAG, "%s", injected ? "mount injected (bench test hook)" : "mount converged");
			offer_at = mount_learned(rows) ? t + MOUNT_KEEP_AFTER_S : 0;
		} else if (ev < 0) {
			ESP_LOGW(TAG, "mount dropped (forward bias): finding it again while driving");
			offer_at = 0;
			mount_forget("dropped by the health monitor");
		}
		if (offer_at > 0 && t >= offer_at) {
			offer_at = 0;
			if (mount_ok) {
				mount_offer();
			}
		}
		if (t >= next_temp) {
			next_temp = t + TEMP_EVERY_S;
			int16_t c10;
			if (imu_temp(&c10) == ESP_OK) { /* this task owns the I2C bus: no lock */
				s_temp_c10 = c10;
			}
		}
		if (t >= next_stats) {
			next_stats = t + STATS_EVERY_S;
			ESP_LOGI(TAG,
				 "stats: %lu samples, %lu faults, %lu pairs rewritten, busy avg %lld us max %lld us "
				 "per %d ms poll, stack free %u, heap free %u min %u",
				 (unsigned long)s_samples, (unsigned long)s_faults, (unsigned long)s_rewrites,
				 s_steps ? s_busy_us / s_steps : 0, s_busy_max_us, IMU_PERIOD_MS,
				 (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)esp_get_free_heap_size(),
				 (unsigned)esp_get_minimum_free_heap_size());
#if CONFIG_GNSS_FUSION_IMU_MPU6050
			ESP_LOGI(TAG, "MPU FIFO: addr=0x%02x WHO_AM_I=0x%02x, ready=%s, recoveries=%lu, stalls=%lu, last recovery=%s",
				 s_imu.addr, s_imu.who_am_i, s_imu.fifo_ready ? "yes" : "no", (unsigned long)s_imu.bus_resets,
				 (unsigned long)s_imu.fifo_stalls, esp_err_to_name(s_imu.last_recovery_error));
#endif
			s_samples = s_faults = s_steps = s_rewrites = 0;
			s_busy_us = s_busy_max_us = 0;
		}
	}
}

esp_err_t gnss_fusion_start(void (*imu_found)(void))
{
    if (!s_params_ready) {
        if (!rtc_sealed(&s_settings_rtc, sizeof s_settings_rtc, SETTINGS_RTC_MAGIC) ||
            !fusion_params_valid(&s_settings_rtc.params) || s_settings_rtc.raw > 1 ||
            esp_reset_reason() == ESP_RST_POWERON) {
            memset(&s_settings_rtc, 0, sizeof s_settings_rtc);
            fusion_params_defaults(&s_settings_rtc.params);
            rtc_seal(&s_settings_rtc, sizeof s_settings_rtc, SETTINGS_RTC_MAGIC);
        }
        taskENTER_CRITICAL(&s_api_lock);
        s_params = s_settings_rtc.params;
        s_force_raw = s_settings_rtc.raw != 0;
        s_params_ready = true;
        taskEXIT_CRITICAL(&s_api_lock);
        s_control_gate = xSemaphoreCreateMutex();
        s_control_done = xSemaphoreCreateBinary();
        if (!s_control_gate || !s_control_done) return ESP_ERR_NO_MEM;
    }
	if (!reset_ctl_part_on(RP_PART_IMU)) {
		ESP_LOGE(TAG, "safe mode: fusion off after a crash loop; /stream is the receiver's NMEA");
		return ESP_OK; /* as if no IMU were there; the reset controller retries it */
	}
	if (s_lock) {
		return ESP_OK; /* already started */
	}
	s_imu_found = imu_found;
	s_lock = xSemaphoreCreateMutex();
	s_req_done = xSemaphoreCreateBinary();
	s_pvt_q = xQueueCreate(PVT_QUEUE_LEN, sizeof(pvt_msg_t));
	if (!s_lock || !s_req_done || !s_pvt_q) {
		return ESP_ERR_NO_MEM;
	}
	return xTaskCreatePinnedToCore(fusion_task, "fusion", TASK_STACK, NULL, TASK_PRIO, &s_task, TASK_CORE) ==
			       pdPASS
		       ? ESP_OK
		       : ESP_ERR_NO_MEM;
}

bool gnss_fusion_active(void)
{
	return s_active;
}

void gnss_fusion_nav_pvt(const uint8_t *payload, size_t len)
{
	if (!s_active || s_power_paused || len != NAV_PVT_LEN) {
		return;
	}
	pvt_msg_t m = { .rx_us = esp_timer_get_time() };
	memcpy(m.p, payload, NAV_PVT_LEN);
	xQueueSend(s_pvt_q, &m, 0); /* full: the task is stuck; dropping a fix is the safe side */
}

bool gnss_fusion_rewrite(uint8_t *gga, uint16_t *gga_len, uint8_t *rmc, uint16_t *rmc_len, size_t cap,
			 int64_t rx_us)
{
	if (!s_active || s_power_paused || *gga_len > PAIR_MAX || *rmc_len > PAIR_MAX) {
		return false;
	}
	xSemaphoreTake(s_lock, portMAX_DELAY);
	const uint32_t gen = ++s_req.gen;
	memcpy(s_req.gga, gga, *gga_len);
	memcpy(s_req.rmc, rmc, *rmc_len);
	s_req.gga_len = *gga_len;
	s_req.rmc_len = *rmc_len;
	s_req.cap = cap < PAIR_MAX ? cap : PAIR_MAX;
	s_req.rx_us = rx_us;
	s_req.pending = true;
	s_req.done = s_req.ok = false;
	xSemaphoreGive(s_lock);
	xSemaphoreTake(s_req_done, 0); /* a late answer to an earlier, abandoned pair */
	xTaskNotifyGive(s_task);
	const bool answered = xSemaphoreTake(s_req_done, pdMS_TO_TICKS(REWRITE_WAIT_MS)) == pdTRUE;
	bool ok = false;
	xSemaphoreTake(s_lock, portMAX_DELAY);
	if (answered && s_req.gen == gen && s_req.done && s_req.ok) {
		memcpy(gga, s_req.gga, s_req.gga_len);
		memcpy(rmc, s_req.rmc, s_req.rmc_len);
		*gga_len = s_req.gga_len;
		*rmc_len = s_req.rmc_len;
		ok = true;
	}
	s_req.pending = false;
	xSemaphoreGive(s_lock);
	return ok;
}

uint32_t gnss_fusion_imu_samples(void)
{
	return s_samples_total;
}

int16_t gnss_fusion_temp_c10(void)
{
	return s_temp_c10;
}

void gnss_fusion_power_status(fusion_power_status_t *st)
{
    taskENTER_CRITICAL(&s_power_lock);
    *st = s_power;
    taskEXIT_CRITICAL(&s_power_lock);
#if CONFIG_GNSS_FUSION_IMU_MPU6050
    const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000);
    st->available = s_active && (st->mode == FUSION_POWER_ARMED ||
                     (st->last_sample_s && now - st->last_sample_s <= 2));
#endif
}

esp_err_t gnss_fusion_power_request(fusion_power_mode_t mode)
{
#if CONFIG_GNSS_FUSION_IMU_MPU6050
    if (!s_active || mode > FUSION_POWER_ARMED) return ESP_ERR_INVALID_STATE;
    taskENTER_CRITICAL(&s_power_lock);
    if (s_power.busy) {
        taskEXIT_CRITICAL(&s_power_lock);
        return ESP_ERR_INVALID_STATE;
    }
    s_power.busy = s_power_pending = true;
    s_power.result = ESP_ERR_NOT_FINISHED;
    s_power_target = mode;
    taskEXIT_CRITICAL(&s_power_lock);
    xTaskNotifyGive(s_task);
    return ESP_OK;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}
