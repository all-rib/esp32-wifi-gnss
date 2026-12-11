#pragma once

/*
 * Generic extended Kalman filter for N sensors (plain C99, float, no allocation).
 *
 * The state is [base | aug_1 | aug_2 | ...]: the base states belong to the motion model
 * (kf_model_t, e.g. car_model.c); each sensor added with kf_add_sensor() may append its own
 * states (biases, scale factors), which the core propagates as random walks.
 *
 * Measurements are queued with their own time stamps (kf_push) and processed in time order
 * once they are older than `lag` seconds (kf_advance), so sensors that report late or in
 * batches still update the filter in the right order. kf_output() predicts a copy of the
 * state forward to "now" for display, without touching the filter.
 *
 * Every update is gated on the Mahalanobis distance and applied in Joseph form.
 */

#include <stdint.h>

#define KF_MAX_STATES 16
#define KF_MAX_SENSORS 8
#define KF_MAX_MEAS 10 /* values pushed per measurement (rows used <= this) */
#define KF_QUEUE_LEN 96

/* Motion model: owns states [0, n_base). */
typedef struct {
	int n_base;
	/* Propagate the base states by dt (in place) and fill, for those states only,
	 * F (n_base x n_base, row-major, Jacobian of the step) and Q (n_base x n_base). */
	void (*predict)(void *ctx, float *x, float dt, float *F, float *Q);
	void *ctx;
} kf_model_t;

/* Sensor plugin. */
typedef struct {
	const char *name;
	int n_aug; /* extra states this sensor brings (0 is fine) */
	/* Initial value and variance of the extra states. */
	void (*init_aug)(void *ctx, float *x_aug, float *var_aug);
	/* Variance the extra states gain over dt (random walk). May be NULL. */
	void (*aug_noise)(void *ctx, float dt, float *q_aug);
	/*
	 * Measurement model at state x (n states; this sensor's extra states start at `aug`).
	 * z (m values, as pushed) may be adjusted in place (e.g. angle wrapping).
	 * Fill zhat (m), H (m x n, row-major) and R (m x m). Return the number of rows used
	 * (<= m), or 0 to skip this measurement.
	 */
	int (*model)(void *ctx, const float *x, int n, int aug, float *z, int m, float *zhat, float *H,
		     float *R);
	float gate; /* chi-square threshold on the Mahalanobis distance; 0 = no gating */
	/* After this many rejections in a row the next measurement skips the gate, so the filter
	 * can re-converge after drifting (e.g. GNSS back after a dropout); 0 = never. */
	int reset_after;
	void *ctx;
} kf_sensor_t;

typedef struct {
	uint32_t accepted;
	uint32_t rejected; /* failed the gate */
	uint32_t late;     /* arrived older than the filter time: dropped */
	uint32_t overflow; /* queue full: dropped */
	uint32_t invalid;  /* bad size: dropped */
	uint32_t forced;   /* accepted past the gate by reset_after */
	int consecutive_rejects;
	float last_d2;     /* Mahalanobis distance of the last update */
} kf_sensor_stats_t;

typedef struct {
	double t;
	int sensor;
	int m;
	float z[KF_MAX_MEAS];
} kf_meas_t;

typedef struct {
	int n;  /* total states */
	float x[KF_MAX_STATES];
	float P[KF_MAX_STATES * KF_MAX_STATES];
	double t; /* time of x, seconds */
	int running;
	float lag;    /* seconds the filter stays behind the newest measurement */
	float max_dt; /* longest single prediction step */
	kf_model_t model;
	int n_sensors;
	const kf_sensor_t *sensor[KF_MAX_SENSORS];
	int aug_off[KF_MAX_SENSORS];
	kf_sensor_stats_t stats[KF_MAX_SENSORS];
	int q_len;
	kf_meas_t q[KF_QUEUE_LEN];
} kf_t;

/* lag: see above (e.g. 0.15 s); max_dt: prediction sub-step (e.g. 0.01 s). */
void kf_init(kf_t *kf, const kf_model_t *model, float lag, float max_dt);

/* Adds a sensor before kf_start(). Returns its index, or -1 if full. */
int kf_add_sensor(kf_t *kf, const kf_sensor_t *sensor);

/* Starts the filter at time t with the base states x0 and their variances var0
 * (the sensors' extra states come from their init_aug). */
void kf_start(kf_t *kf, double t, const float *x0, const float *var0);

/* Queues a measurement. Dropped (and counted) before kf_start() too. Returns 0 if queued. */
int kf_push(kf_t *kf, int sensor, double t, const float *z, int m);

/* Processes every queued measurement with t <= now - lag, in time order. */
void kf_advance(kf_t *kf, double now);

/* Copies the state predicted forward to t (>= kf->t) into x_out / P_out (either may be NULL). */
void kf_output(const kf_t *kf, double t, float *x_out, float *P_out);

/* Offset of a sensor's extra states in x. */
static inline int kf_aug(const kf_t *kf, int sensor) { return kf->aug_off[sensor]; }
