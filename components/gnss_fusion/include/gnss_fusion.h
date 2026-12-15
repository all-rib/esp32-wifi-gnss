#pragma once
/*
 * GNSS + IMU fusion glue (CONFIG_GNSS_FUSION): IMU task, NAV-PVT input, NMEA rewrite.
 * The filter itself is components/fusion (copied from its home repo, see SYNCED_FROM there).
 *
 * Without an IMU answering at boot nothing here touches /stream: gnss_fusion_active() stays false
 * and the GNSS path behaves as if this component were not built.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "sdkconfig.h"
#include "fusion_settings.h"

/*
 * Starts the IMU task. It probes the IMU in the background (the BNO055 needs ~650 ms after
 * power-on); once one answers, gnss_fusion_active() turns true and imu_found() is called once
 * (from that task) so the caller can ask the module for UBX-NAV-PVT.
 */
esp_err_t gnss_fusion_start(void (*imu_found)(void));

/* An IMU answered: the module must send UBX-NAV-PVT and /stream carries the filter output. */
bool gnss_fusion_active(void);

/* IMU samples since boot (wraps). Any task. */
uint32_t gnss_fusion_imu_samples(void);

/* The IMU's temperature, read once a second, in 0.1 °C; INT16_MIN until a reading. Any task. */
int16_t gnss_fusion_temp_c10(void);

/*
 * /keep restore of kind imu.mount (keep_register): the tablet gives back the mount after a
 * power-on. Validates the payload (mount_payload.h); a mount learned here first wins. True when
 * taken: the fusion task restarts the filter with it. Any task.
 */
bool gnss_fusion_mount_restore(const uint8_t *data, size_t len);

#if CONFIG_POWER_TEST_HOOKS
/* Bench test hook (POST /test?action=mount): a fixed mount, as if it had just converged. */
esp_err_t gnss_fusion_test_mount(void);
#endif

/* One UBX-NAV-PVT payload as it arrived (any context; copies and queues it). */
void gnss_fusion_nav_pvt(const uint8_t *payload, size_t len);

/*
 * Rewrites one GGA + RMC pair (NUL-free byte strings with "\r\n", capacity cap each) with the
 * filter's position, speed and course at the pair's epoch, according to the health monitor:
 * raw / no fix -> left as is (returns false); fused -> position, speed, course replaced;
 * estimated -> also GGA quality 6 and RMC mode E, filling a no-fix pair from the last fix.
 * rx_us: when the pair completed, within its own epoch (fallback if no NAV-PVT matches its UTC time).
 */
bool gnss_fusion_rewrite(uint8_t *gga, uint16_t *gga_len, uint8_t *rmc, uint16_t *rmc_len, size_t cap,
			 int64_t rx_us);

/* Requests are executed by the fusion task, the only I2C owner. */
typedef enum { FUSION_POWER_ACTIVE, FUSION_POWER_REST, FUSION_POWER_ARMED } fusion_power_mode_t;
typedef struct {
    bool available, busy;
    fusion_power_mode_t mode;
    esp_err_t result;
    uint32_t last_sample_s, last_motion_s, motion_mg;
    uint32_t peak_mg, last_motion_mg, motion_events;
} fusion_power_status_t;
void gnss_fusion_power_status(fusion_power_status_t *status);
esp_err_t gnss_fusion_power_request(fusion_power_mode_t mode);

/* HTTP reads copies only. I2C and filter mutation stay on the fusion task. */
typedef struct {
    bool available, metrics_valid, force_raw, running, still;
    const char *imu, *mode, *mount;
    uint8_t addr, who_am_i;
    int64_t at_us, sample_us;
    uint32_t samples, overruns, i2c_errors, stalls, recoveries;
    uint32_t accepted, rejected;
    int rejects_in_row, mount_windows;
    float rate_hz, nis, sigma_pos, sigma_hdg, bias_w, bias_f, ypr[3], busy_max_ms;
    int16_t temp_c10;
} gnss_fusion_status_t;
void gnss_fusion_status_get(gnss_fusion_status_t *out);
void gnss_fusion_settings_get(fusion_params_t *out, bool *active, bool *force_raw);
/* Timeout is ambiguous only if execution started; a still-queued request is cancelled. */
esp_err_t gnss_fusion_control(const fusion_settings_request_t *request, uint32_t wait_ms);
