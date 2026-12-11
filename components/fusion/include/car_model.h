#pragma once

/*
 * Vehicle motion model (base states of the filter), local ENU frame in metres:
 *
 *   X, Y    position east / north (m)
 *   PSI     heading, radians counter-clockwise from east (compass deg = 90 - PSI deg)
 *   V       speed along the heading (m/s), negative when reversing
 *   A       longitudinal acceleration (m/s^2)
 *   W       yaw rate, counter-clockwise positive (rad/s). A state of its own (not V x curvature),
 *           so the gyro carries the heading at any speed, stopped and reversing included; the
 *           standstill plugin pins it to 0, which shows the gyro its own bias
 *   THETA   pitch of the car, nose up positive (rad): road slope + body pitch
 *   Q       pitch rate about the car's left axis, nose up positive (rad/s)
 *   PHI     roll of the car, right side down positive (rad): road cross-slope + body roll
 *   P       roll rate about the car's forward axis, same sign (rad/s)
 *
 * W, Q and P are body rates (what the gyro measures); PSI, THETA and PHI are Euler angles
 * (yaw-pitch-roll). On a tilted car a body yaw rate also changes the pitch:
 *   theta' = Q cos(phi) + W sin(phi)
 *   psi'   = (W cos(phi) - Q sin(phi)) / cos(theta)
 *   phi'   = P + (Q sin(phi) - W cos(phi)) tan(theta)
 * (2026-11-23, car drive 1 @1219-1222 s: turning ~15 °/s onto a -10° ramp with ~10° of roll,
 * the pitch-rate gyro alone saw -4° of the slope change; with the coupling the gyro gives
 * -10.9° against -9.8° from GNSS height over distance.)
 *
 * Prediction: x += v cos(psi) dt, y += v sin(psi) dt, the three angles as above, v += a dt;
 * a, w, q and p are random walks driven by white jerk and angular accelerations.
 *
 * GNSS velocity alone cannot tell (V, PSI) from (-V, PSI + pi). The gyro-held heading can: once
 * PSI is known, a GNSS velocity against it means reversing. (Until 2026-11-23 curvature K made
 * yaw = V K, the heading went soft at low speed, and a "forward only" flip papered over the
 * mirrored solution; every one of the worst dropouts of car drive 1 was such a flip.)
 */

#include "kf.h"

enum { CAR_X, CAR_Y, CAR_PSI, CAR_V, CAR_A, CAR_W, CAR_THETA, CAR_Q, CAR_PHI, CAR_P, CAR_N };

typedef struct {
	float q_v;     /* speed noise not explained by A, (m/s)^2 per s */
	float q_jerk;  /* (m/s^3)^2 per Hz */
	float q_wdot;  /* (rad/s^2)^2 per Hz */
	float q_theta; /* pitch noise not explained by Q, (rad)^2 per s */
	float q_qdot;  /* (rad/s^2)^2 per Hz */
	float q_phi;   /* roll noise not explained by P, (rad)^2 per s */
	float q_pdot;  /* (rad/s^2)^2 per Hz */
	float q_scale; /* multiplier on all of the above (1; 0 counts as 1); the replay's auto.q tunes it */
} car_model_cfg_t;

/* Defaults (tuned on car drives below 60 km/h). */
car_model_cfg_t car_model_defaults(void);

/* Fills a kf_model_t that uses cfg (which must outlive the filter). */
kf_model_t car_model(car_model_cfg_t *cfg);
