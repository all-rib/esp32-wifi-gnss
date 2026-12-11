#pragma once

/*
 * Automatic mount estimate: how the board sits in the car (board -> car rotation), found while
 * driving, with no installation routine. The same physics as tools/mount.py, incremental and with
 * fixed memory so it runs on the ESP32:
 *
 * Over 1 s windows with GNSS speed > v_min, the mean board-frame specific force f is
 *     f = lon * fwd + lat * left + g * up (+ noise)
 *     lon = dv/dt + g sin(slope)   (GNSS speed change and road slope from GNSS v_down)
 *     lat = v * yaw rate           (centripetal; yaw = gyro projected on the current up)
 * Least squares over all windows with regressors (lon, lat, 1) gives three board-frame vectors;
 * up = the constant term, forward = the lon term made perpendicular to up, left = up x forward.
 * Only the 3x3 sums are kept (sum x x^T and sum x f^T).
 *
 * Known weakness: road camber is sideways gravity that GNSS cannot see; when it lasts through a
 * braking it tilts forward (car drive 1 @869-877 s: 0.7 m/s^2 for 8 s of braking, ~5 deg).
 * Regressing on window-to-window differences cancels it but converged 2-4x slower; on car
 * drives 1-2 the filter after convergence did as well with this version as with the offline
 * mount (2026-11-23), so the faster one stays.
 *
 * The caller forwards every IMU block (board frame, calibrated: m/s^2 and rad/s) and every GNSS
 * fix; windows are cut at GNSS epochs. The result counts as converged once there is enough
 * accelerating/braking and turning and the forward axis has stopped moving (thresholds in the
 * config). Until then the fused output must not be used (the health rule: raw GNSS meanwhile).
 */

typedef struct {
	float v_min;       /* m/s: windows slower than this are skipped (default 2: tractors run 5-12 km/h) */
	int n_min;         /* windows needed before convergence (default 60) */
	float lon_min;     /* sum of (d lon)^2, (m/s^2)^2 (default 20) */
	float lat_min;     /* same for lat (default 0: straight roads are fine) */
	float settle_deg;  /* forward must move less than this over settle_n windows (default 0.5) */
	int settle_n;      /* (default 20) */
} mount_est_cfg_t;

#define MOUNT_EST_RING 32 /* IMU blocks kept (at 10 Hz: 3.2 s) */

typedef struct {
	mount_est_cfg_t cfg;
	/* IMU block ring: time and running sums of f and w (double: hours of sums at 10 Hz) */
	double ring_t[MOUNT_EST_RING];
	double ring_f[MOUNT_EST_RING][3], ring_w[MOUNT_EST_RING][3];
	long ring_n[MOUNT_EST_RING];
	int ring_head, ring_count;
	double cum_f[3], cum_w[3];
	long cum_n;
	/* GNSS fixes of the current window */
	double win_t0;
	float win_v0, win_vd0;
	int win_fixes;
	float sxx[3][3], sxf[3][3];
	float f_sum[3];
	float lon_s, lon_s2, lat_s, lat_s2;
	int n;
	/* result */
	float fwd[3], left[3], up[3];
	float fwd_ref[3];
	int since_ref;
	int converged;
} mount_est_t;

mount_est_cfg_t mount_est_defaults(void);

void mount_est_init(mount_est_t *m, const mount_est_cfg_t *cfg);

/* One IMU block (e.g. the 10 Hz mean): time (s), board-frame specific force (m/s^2), rates (rad/s). */
void mount_est_imu(mount_est_t *m, double t, const float f[3], const float w[3]);

/* One GNSS fix at its epoch time (s): ground speed (m/s), v_down (m/s), fix usable (3D). */
void mount_est_gnss(mount_est_t *m, double t, float speed, float v_down, int fix_ok);

/* Rows forward, left, up in board axes (as imu_cfg_t.mount); returns 1 once converged. Before
 * the first window it leaves rows untouched and returns 0. */
int mount_est_get(const mount_est_t *m, float rows[9]);

/* Mount check after convergence: run a second estimator in batches and compare it with the
 * mount in use. Returns the angle (deg) between the batch's forward axis and rows[0..2] once the
 * batch has n_min windows and lon_min of excitation, else -1 (keep feeding). The caller starts a
 * new batch (mount_est_init) after each answer. */
float mount_est_check(const mount_est_t *batch, const float rows[9]);

/* Forward axis angle from board X about board Z (deg, CCW) and tilt of up from board Z (deg). */
void mount_est_angles(const mount_est_t *m, float *forward_deg, float *tilt_deg);
