#pragma once

/*
 * Health monitor: decides, step by step, what the antenna sends. It is the user's rule
 * (2026-11-23): "is there an IMU? is the filtered signal good? then switch it on by itself".
 * The device cannot know that the fused position is better (no truth on board); it can know
 * that the filter is healthy:
 *
 *   RAW        raw GNSS, as the stock antenna: no IMU, an IMU fault (I2C error, saturation)
 *              in the last fault_hold s, mount not found yet, filter not running, or the
 *              filter disagreeing with GNSS (normalised innovation above nis_bad on average,
 *              or reject_bad GNSS rejections in a row) until it agrees again for recover_s,
 *              or a forward accelerometer bias beyond bias_f_max (with the mount found
 *              automatically, the filter learns a wrong mount as bias: car drive 1 stayed
 *              <= 0.27 m/s^2 with the right mount, calibrated or not; 90° off 0.78, 180° 1.24)
 *   FUSED      the filter's position, GNSS present
 *   ESTIMATED  GNSS gone: the filter's position, flagged as estimated (GGA quality 6), for at
 *              most coast_max s and while its position sigma stays below sigma_max
 *   NOFIX      no usable position (same as the stock antenna without GNSS)
 *
 * Plain inputs, so the same code runs in the replay tool, in host tests and on the ESP32.
 */

typedef enum { HEALTH_RAW, HEALTH_FUSED, HEALTH_ESTIMATED, HEALTH_NOFIX } health_mode_t;

typedef struct {
	float fault_hold; /* s (default 10) */
	float nis_tau;    /* s, averaging time of the normalised innovation (default 2) */
	float nis_bad;    /* average above this = disagreeing (default 4; 1 is nominal) */
	float nis_ok;     /* average below this counts as agreeing again (default 2) */
	float recover_s;  /* agreeing this long before FUSED again (default 3) */
	int reject_bad;   /* GNSS rejections in a row = disagreeing (default 10) */
	float coast_max;  /* s (default 5) */
	float sigma_max;  /* m (default 3) */
	float bias_f_max; /* m/s^2 (default 0.45) */
} health_cfg_t;

typedef struct {
	int imu_present;    /* found at start-up */
	int imu_fault;      /* I2C error or a saturated reading since the last step */
	int mount_ok;       /* automatic mount converged */
	int filter_running;
	int gnss_fresh;     /* a usable fix in the last 0.3 s */
	int gnss_updates;   /* GNSS updates the filter made since the last step */
	float gnss_nis;     /* the last one's Mahalanobis distance / rows (valid if gnss_updates > 0) */
	int gnss_rejects;   /* GNSS rejections in a row, as the filter counts them */
	float sigma_pos;    /* m, the filter's position sigma at output time */
	float bias_f;       /* m/s^2, the filter's forward accelerometer bias */
} health_in_t;

typedef struct {
	health_cfg_t cfg;
	double t_prev, t_fault, t_gnss, t_agree;
	float nis_avg;
	int disagree;
	int bias_bad;       /* latched until health_init: the mount is suspect, find it again */
	int started;
	health_mode_t mode;
} health_t;

health_cfg_t health_defaults(void);

void health_init(health_t *h, const health_cfg_t *cfg);

/* One step at time t (s); returns the mode to send. */
health_mode_t health_step(health_t *h, double t, const health_in_t *in);

const char *health_name(health_mode_t m);
