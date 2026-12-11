#include "sensors/imu.h"

#include <math.h>

#include "car_model.h"

#define G0 9.80665f
#define DEG2RAD 0.017453292519943295f

imu_cfg_t imu_defaults(void)
{
	return (imu_cfg_t){
		.accel_matrix = { 1, 0, 0, 0, 1, 0, 0, 0, 1 },
		.mount = { 1, 0, 0, 0, 1, 0, 0, 0, 1 },
		.sigma_yaw = 0.03f,
		.sigma_fwd = 0.3f,
		.sigma_pitch = 0.01f,
		.sigma_lat = 0.3f,
		.bias_w0 = 0.01f,
		.bias_a0 = 0.3f,
		.rw_w = 2e-4f,
		.rw_a = 2e-3f,
	};
}

void imu_board(const imu_cfg_t *c, const float acc_g[3], const float gyro_dps[3], float a[3], float w[3])
{
	float d[3];
	for (int i = 0; i < 3; i++) {
		d[i] = acc_g[i] - c->accel_offset_g[i];
		w[i] = (gyro_dps[i] - c->gyro_bias_dps[i]) * DEG2RAD;
	}
	for (int i = 0; i < 3; i++) {
		a[i] = (c->accel_matrix[i * 3 + 0] * d[0] + c->accel_matrix[i * 3 + 1] * d[1] +
			c->accel_matrix[i * 3 + 2] * d[2]) *
		       G0;
	}
}

void imu_to_meas(const imu_cfg_t *c, const float acc_g[3], const float gyro_dps[3], float z[IMU_M])
{
	float a[3], w[3];
	imu_board(c, acc_g, gyro_dps, a, w);
	const float *fwd = &c->mount[0], *left = &c->mount[3], *up = &c->mount[6];
	z[0] = up[0] * w[0] + up[1] * w[1] + up[2] * w[2];
	z[1] = fwd[0] * a[0] + fwd[1] * a[1] + fwd[2] * a[2];
	z[2] = left[0] * w[0] + left[1] * w[1] + left[2] * w[2];
	z[3] = fwd[0] * w[0] + fwd[1] * w[1] + fwd[2] * w[2];
	z[4] = left[0] * a[0] + left[1] * a[1] + left[2] * a[2];
	for (int i = IMU_ROWS; i < IMU_M; i++) {
		z[i] = 0;
	}
}

static void init_aug(void *ctx, float *x, float *var)
{
	const imu_cfg_t *c = ctx;
	for (int i = 0; i < IMU_N_AUG; i++) {
		x[i] = 0;
	}
	var[0] = var[2] = var[3] = c->bias_w0 * c->bias_w0;
	var[1] = var[4] = c->bias_a0 * c->bias_a0;
}

static void aug_noise(void *ctx, float dt, float *q)
{
	const imu_cfg_t *c = ctx;
	if (c->hold_bias) {
		for (int i = 0; i < IMU_N_AUG; i++) {
			q[i] = 0;
		}
		return;
	}
	q[0] = q[2] = q[3] = c->rw_w * c->rw_w * dt;
	q[1] = q[4] = c->rw_a * c->rw_a * dt;
}

static int model(void *ctx, const float *x, int n, int aug, float *z, int m, float *zhat, float *H, float *R)
{
	const imu_cfg_t *c = ctx;
	if (m < IMU_ROWS) {
		return 0;
	}
	const float th = x[CAR_THETA], ph = x[CAR_PHI];
	const float st = sinf(th), ct = cosf(th), sp = sinf(ph), cp = cosf(ph);
	zhat[0] = x[CAR_W] + x[aug + 0];
	zhat[1] = x[CAR_A] + G0 * st + x[aug + 1];
	zhat[2] = -x[CAR_Q] + x[aug + 2];
	zhat[3] = x[CAR_P] + x[aug + 3];
	zhat[4] = x[CAR_V] * x[CAR_W] + G0 * sp * ct + x[aug + 4];

	H[0 * n + CAR_W] = 1;
	H[0 * n + aug + 0] = 1;
	H[1 * n + CAR_A] = 1;
	H[1 * n + CAR_THETA] = G0 * ct;
	H[1 * n + aug + 1] = 1;
	H[2 * n + CAR_Q] = -1;
	H[2 * n + aug + 2] = 1;
	H[3 * n + CAR_P] = 1;
	H[3 * n + aug + 3] = 1;
	H[4 * n + CAR_V] = x[CAR_W];
	H[4 * n + CAR_W] = x[CAR_V];
	H[4 * n + CAR_PHI] = G0 * cp * ct;
	H[4 * n + CAR_THETA] = -G0 * sp * st;
	H[4 * n + aug + 4] = 1;

	const float cfg_sigma[IMU_ROWS] = { c->sigma_yaw, c->sigma_fwd, c->sigma_pitch, c->sigma_pitch, c->sigma_lat };
	for (int i = 0; i < IMU_ROWS; i++) {
		const float s = (m >= IMU_M && z[IMU_ROWS + i] > cfg_sigma[i]) ? z[IMU_ROWS + i] : cfg_sigma[i];
		R[i * IMU_ROWS + i] = s * s;
	}
	return IMU_ROWS;
}

kf_sensor_t imu_sensor(imu_cfg_t *cfg)
{
	return (kf_sensor_t){
		.name = "imu",
		.n_aug = IMU_N_AUG,
		.init_aug = init_aug,
		.aug_noise = aug_noise,
		.model = model,
		.gate = 0, /* IMU readings are trusted; vibration is in R */
		.ctx = cfg,
	};
}
