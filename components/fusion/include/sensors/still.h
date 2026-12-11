#pragma once

/*
 * Zero-velocity plugin ("ZUPT"), no extra states. The caller decides the car is standing still
 * (e.g. the IMU is quiet: tools/replay uses the spread of 10 Hz accel and gyro means over 1 s)
 * and pushes an empty measurement; the plugin then measures V = 0, A = 0 and the body rates
 * W = Q = P = 0 with small noise.
 *
 * Without it nothing tells the filter the car is stopped: the IMU only reports accelerations and
 * rotations, a constant (even false) GNSS velocity has none, and at low speed any GNSS heading
 * change fits a turn the gyro cannot rule out. Indoors (hAcc 5 m) the GNSS "drove" 58 m
 * with the board on a desk and the filter followed it. With V = 0 the position stops moving,
 * the heading freezes (W = 0) and the gyro shows its bias.
 */

#include "kf.h"

typedef struct {
	float sigma_v; /* m/s */
	float sigma_a; /* m/s^2 */
	float sigma_w; /* rad/s */
} still_cfg_t;

still_cfg_t still_defaults(void);

kf_sensor_t still_sensor(still_cfg_t *cfg);
