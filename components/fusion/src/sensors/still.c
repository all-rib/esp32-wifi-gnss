#include "sensors/still.h"

#include "car_model.h"

still_cfg_t still_defaults(void)
{
	return (still_cfg_t){ .sigma_v = 0.02f, .sigma_a = 0.05f, .sigma_w = 0.002f };
}

static int model(void *ctx, const float *x, int n, int aug, float *z, int m, float *zhat, float *H, float *R)
{
	(void)aug, (void)m;
	const still_cfg_t *c = ctx;
	enum { ROWS = 5 };
	for (int i = 0; i < ROWS; i++) {
		z[i] = 0;
	}
	zhat[0] = x[CAR_V];
	zhat[1] = x[CAR_A];
	zhat[2] = x[CAR_W];
	zhat[3] = x[CAR_Q];
	zhat[4] = x[CAR_P];
	H[0 * n + CAR_V] = 1;
	H[1 * n + CAR_A] = 1;
	H[2 * n + CAR_W] = 1;
	H[3 * n + CAR_Q] = 1;
	H[4 * n + CAR_P] = 1;
	R[0 * ROWS + 0] = c->sigma_v * c->sigma_v;
	R[1 * ROWS + 1] = c->sigma_a * c->sigma_a;
	R[2 * ROWS + 2] = R[3 * ROWS + 3] = R[4 * ROWS + 4] = c->sigma_w * c->sigma_w;
	return ROWS;
}

kf_sensor_t still_sensor(still_cfg_t *cfg)
{
	return (kf_sensor_t){ .name = "still", .model = model, .ctx = cfg };
}
