#include "sensors/gnss_pvt.h"

#include <math.h>

#include "car_model.h"

#define EARTH_R 6378137.0
#define DEG (3.14159265358979323846 / 180.0)

gnss_pvt_cfg_t gnss_pvt_defaults(void)
{
	return (gnss_pvt_cfg_t){
		.pos_scale = 1.5f,
		.vel_scale = 1.5f,
		.vdown_scale = 2.0f,
		.min_pos_sigma = 0.3f,
		.min_vel_sigma = 0.05f,
	};
}

void gnss_to_meas(gnss_pvt_cfg_t *c, double lat, double lon, float vn, float ve, float vd, float h_acc,
		  float s_acc, float z[GNSS_M])
{
	if (!c->has_origin) {
		c->lat0_deg = lat;
		c->lon0_deg = lon;
		c->has_origin = 1;
	}
	/* Equirectangular: fine for the few km of a drive. */
	z[0] = (float)((lon - c->lon0_deg) * DEG * EARTH_R * cos(c->lat0_deg * DEG));
	z[1] = (float)((lat - c->lat0_deg) * DEG * EARTH_R);
	z[2] = ve;
	z[3] = vn;
	z[4] = vd;
	z[5] = h_acc;
	z[6] = s_acc;
}

void gnss_to_latlon(const gnss_pvt_cfg_t *c, float east, float north, double *lat, double *lon)
{
	*lat = c->lat0_deg + north / EARTH_R / DEG;
	*lon = c->lon0_deg + east / (EARTH_R * cos(c->lat0_deg * DEG)) / DEG;
}

static int model(void *ctx, const float *x, int n, int aug, float *z, int m, float *zhat, float *H, float *R)
{
	(void)aug;
	const gnss_pvt_cfg_t *c = ctx;
	if (m < GNSS_M) {
		return 0;
	}
	const float v = x[CAR_V];
	const float cs = cosf(x[CAR_PSI]);
	const float sn = sinf(x[CAR_PSI]);
	const float st = sinf(x[CAR_THETA]);
	const float ct = cosf(x[CAR_THETA]);

	zhat[0] = x[CAR_X];
	zhat[1] = x[CAR_Y];
	zhat[2] = v * cs;
	zhat[3] = v * sn;
	zhat[4] = -v * st;

	H[0 * n + CAR_X] = 1;
	H[1 * n + CAR_Y] = 1;
	H[2 * n + CAR_V] = cs;
	H[2 * n + CAR_PSI] = -v * sn;
	H[3 * n + CAR_V] = sn;
	H[3 * n + CAR_PSI] = v * cs;
	H[4 * n + CAR_V] = -st;
	H[4 * n + CAR_THETA] = -v * ct;

	float sp = z[5] * c->pos_scale;
	float sv = z[6] * c->vel_scale;
	sp = sp > c->min_pos_sigma ? sp : c->min_pos_sigma;
	sv = sv > c->min_vel_sigma ? sv : c->min_vel_sigma;
	const int k = 5;
	R[0 * k + 0] = sp * sp;
	R[1 * k + 1] = sp * sp;
	R[2 * k + 2] = sv * sv;
	R[3 * k + 3] = sv * sv;
	R[4 * k + 4] = (sv * c->vdown_scale) * (sv * c->vdown_scale);
	return k;
}

kf_sensor_t gnss_pvt_sensor(gnss_pvt_cfg_t *cfg)
{
	return (kf_sensor_t){
		.name = "gnss_pvt",
		.n_aug = 0,
		.model = model,
		.gate = 30.0f, /* chi-square, 5 dof: p ≈ 1e-5 */
		.reset_after = 10, /* 1 s of rejected fixes: trust GNSS again */
		.ctx = cfg,
	};
}
