#pragma once

/*
 * GNSS position + velocity plugin (u-blox NAV-PVT), no extra states.
 *
 * Measurement pushed to the filter (GNSS_M values), in the local ENU frame:
 *   east m, north m, v_east m/s, v_north m/s, v_down m/s, h_acc m, s_acc m/s
 * h_acc / s_acc are the receiver's accuracy estimates; they set R (times the inflation
 * factors below) and are not measured themselves. gnss_to_meas() builds it from a fix.
 *
 * Model: east = X, north = Y, v_east = V cos PSI, v_north = V sin PSI, v_down = -V sin THETA.
 */

#include "kf.h"

#define GNSS_M 7

typedef struct {
	double lat0_deg, lon0_deg; /* local origin, set from the first fix */
	int has_origin;
	float pos_scale;  /* R position sigma = h_acc * pos_scale */
	float vel_scale;  /* R velocity sigma = s_acc * vel_scale */
	float vdown_scale;
	float min_pos_sigma, min_vel_sigma;
} gnss_pvt_cfg_t;

gnss_pvt_cfg_t gnss_pvt_defaults(void);

kf_sensor_t gnss_pvt_sensor(gnss_pvt_cfg_t *cfg);

/* Fix -> measurement vector (sets the origin on the first call). */
void gnss_to_meas(gnss_pvt_cfg_t *cfg, double lat_deg, double lon_deg, float vn, float ve, float vd,
		  float h_acc, float s_acc, float z[GNSS_M]);

/* Local east/north (m) -> lat/lon (deg). */
void gnss_to_latlon(const gnss_pvt_cfg_t *cfg, float east, float north, double *lat_deg, double *lon_deg);
