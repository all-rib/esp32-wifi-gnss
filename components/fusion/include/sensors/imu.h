#pragma once

/*
 * IMU plugin (accelerometer + gyroscope, e.g. MPU-6050), 5 extra states (IMU_N_AUG):
 *   b_w yaw-rate bias (rad/s), b_f forward accelerometer bias (m/s^2), b_q pitch-rate bias (rad/s),
 *   b_p roll-rate bias (rad/s), b_l lateral accelerometer bias (m/s^2).
 *
 * Measurement pushed to the filter (IMU_M values), in the car frame (forward, left, up):
 *   yaw rate about up (rad/s, CCW), forward specific force (m/s^2),
 *   rotation rate about the left axis (rad/s; nose DOWN positive),
 *   rotation rate about the forward axis (rad/s; right side down positive),
 *   lateral (left) specific force (m/s^2)
 * plus, optionally, the measured noise of each of the five (same units; 0 = use the config):
 * the caller knows the vibration level (e.g. RMS over the last second) and R follows it, so on
 * cobblestones (~3 m/s² RMS in drive 1) the filter stops reading vibration as pitch.
 * imu_to_meas() builds the first five from raw board-frame readings: calibration, gyro bias
 * and the mount rotation (board -> car) come from imu_cfg_t.
 *
 * Model: yaw = W + b_w, forward = A + g sin(THETA) + b_f, about-left = -Q + b_q,
 * about-forward = P + b_p, lateral = V W + g sin(PHI) cos(THETA) + b_l.
 * Roll is needed because on a tilted car the yaw rate turns into pitch (see car_model.h); the
 * lateral reading only measures roll here (the turn itself comes from the gyro), so the old
 * problem of lateral offsets read as turns at low speed does not come back.
 * A mount-yaw error state (forward += d V^2 K) was tried on drives 1-2 and did not learn d
 * (too few turns): the mount comes from tools/mount.py instead.
 * The pitch rate keeps THETA (and so the gravity in the forward reading) right through a GNSS
 * gap over a crest or dip (drive 1: -5° → -9° in 4 s). The lateral accelerometer is not used:
 * at low speed any lateral offset (road camber, a bias not yet learnt) reads as a turn
 * (lateral / V), which cost 15-20° of heading in 5 s in drive 1; the gyro measures the turn
 * directly. (That was the lateral reading as a turn-rate source, removed; it is back since
 * 2026-11-23 as a roll source only.)
 */

#include "kf.h"

#define IMU_ROWS 5
#define IMU_M (2 * IMU_ROWS) /* values pushed: 5 readings + 5 noise sigmas */
#define IMU_N_AUG 5

typedef struct {
	float accel_offset_g[3]; /* calibrated_g = accel_matrix @ (raw_g - accel_offset_g) */
	float accel_matrix[9];
	float gyro_bias_dps[3];  /* calibrated_dps = raw_dps - gyro_bias_dps */
	float mount[9];          /* rows: car forward, left, up, in board axes */
	float sigma_yaw;         /* R, rad/s */
	float sigma_fwd;         /* R, m/s^2 */
	float sigma_pitch;       /* R, rad/s (also the roll rate) */
	float sigma_lat;         /* R, m/s^2 */
	float bias_w0, bias_a0;  /* initial sigma of the bias states */
	float rw_w, rw_a;        /* bias random walk, per sqrt(s) */
	int hold_bias;           /* 1: no random walk; the caller pins the bias states (manual tuning) */
} imu_cfg_t;

/* Identity calibration and mount, default noises. */
imu_cfg_t imu_defaults(void);

kf_sensor_t imu_sensor(imu_cfg_t *cfg);

/* Raw board-frame accel (g) + gyro (deg/s) -> calibrated board frame: a (m/s^2), w (rad/s). */
void imu_board(const imu_cfg_t *cfg, const float acc_g[3], const float gyro_dps[3], float a[3], float w[3]);

/* Raw board-frame accel (g) + gyro (deg/s) -> z[0..4]; z[5..9] (noise) are set to 0. */
void imu_to_meas(const imu_cfg_t *cfg, const float acc_g[3], const float gyro_dps[3], float z[IMU_M]);
