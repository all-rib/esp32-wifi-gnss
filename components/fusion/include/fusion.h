#pragma once
/*
 * The device pipeline: everything between the raw sensors and what the antenna sends, in one
 * place so the ESP32 and the host run the same code (tools/replay/fusion_run.c checks it against
 * tools/replay on recorded drives).
 *
 *   IMU samples (board frame, raw g and deg/s) -> blocks averaged to ~10 Hz -> standstill
 *   detector (zero-velocity updates) -> automatic mount (mount_est) -> IMU plugin
 *   GNSS fixes (NAV-PVT) -> GNSS plugin, weighed 10x less while standing still
 *   health monitor -> what to send: raw GNSS, fused, estimated (GGA 6) or no fix
 *
 * It is the production path of tools/replay with `--set mount_auto=1` and every AUTO switch at
 * its default (receiver accuracy, standstill, bias learning, mount; auto.vib and auto.q off),
 * no PPS (fix epoch = arrival - gnss_latency) and no per-unit IMU calibration.
 *
 * Until the mount converges the filter runs on GNSS alone and the antenna sends raw GNSS; when it
 * converges the filter starts afresh with the IMU (at the next fix). A mount saved earlier (NVS on
 * the ESP32) can be given with fusion_set_mount() so the filter uses the IMU from the start; the
 * health monitor drops it again if it turns out wrong (forward bias), and fusion_mount_event()
 * tells the caller when to save or erase it.
 *
 * Not thread safe: one caller at a time (the ESP32 glue holds a mutex).
 */
#include <stdint.h>

#include "car_model.h"
#include "health.h"
#include "kf.h"
#include "mount_est.h"
#include "sensors/gnss_pvt.h"
#include "sensors/imu.h"
#include "sensors/still.h"

#define FUSION_IMU_BLOCK_MAX 40
#define FUSION_STILL_N 10 /* blocks (1 s at 10 Hz) for the standstill detector */

typedef struct {
	float lag;          /* s the filter stays behind the newest input (default 0.15) */
	int imu_block;      /* samples per block; 0 = from the rate of the first samples (~10 Hz) */
	double gnss_latency; /* s from the fix epoch to its arrival, no PPS (default 0.054, drive 1) */
	double gnss_fresh;   /* s a fix counts as current (default 0.3) */
	float still_acc;    /* m/s^2: spread of the block means over 1 s (default 0.08) */
	float still_gyro;   /* deg/s: same for the gyro (default 0.5) */
	float still_hacc;   /* GNSS position sigma factor while standing still (default 10) */
	float sat_g, sat_dps; /* a sample beyond these is an IMU fault (default 3.95 g / 495 deg/s) */
} fusion_cfg_t;

typedef struct {
	health_mode_t mode;
	double lat, lon;    /* deg: the filter's position (mode FUSED / ESTIMATED) */
	float speed;        /* m/s along the direction of travel (>= 0) */
	float course_deg;   /* direction of travel, compass deg (reversing: heading + 180) */
	float heading_deg;  /* where the vehicle points, compass deg */
	double sigma_pos;   /* m */
	double sigma_hdg_deg;
	int reversing;
	int gnss_used;      /* the filter took a GNSS fix in the last gnss_fresh + lag s */
	float x[KF_MAX_STATES]; /* the whole state at t (tools; aug states of the IMU at kf_aug) */
} fusion_out_t;

typedef struct {
	fusion_cfg_t cfg;
	int imu_present;
	car_model_cfg_t car;
	gnss_pvt_cfg_t gnss;
	imu_cfg_t imu;
	still_cfg_t still;
	kf_model_t model;
	kf_sensor_t s_gnss, s_imu, s_still;
	kf_t kf;
	int ig, ii, is;
	/* IMU blocks */
	int imu_block;
	float imu_acc[FUSION_IMU_BLOCK_MAX][3], imu_gyr[FUSION_IMU_BLOCK_MAX][3];
	double imu_t[FUSION_IMU_BLOCK_MAX];
	int imu_n;
	int rate_n;
	double rate_t0;
	int imu_fault;
	/* standstill */
	float still_a[FUSION_STILL_N][3], still_g[FUSION_STILL_N][3];
	int still_n, still_i;
	uint32_t still_count;
	int is_still;
	/* filter */
	int started, heading_set;
	double t_start;
	/* latest GNSS fix */
	double g_t, g_seen_t, g_used_t;
	float g_e, g_n, g_ve, g_vn, g_hdg, g_v;
	uint32_t g_accepted, g_events;
	/* mount */
	mount_est_t me;
	int mount_ok, restart_pending;
	int mount_event; /* 1 = converged (save it), -1 = dropped (erase it), 0 = nothing new */
	/* health */
	health_t health;
	int mode;
} fusion_t;

fusion_cfg_t fusion_defaults(void);
/* cfg NULL = defaults. imu_present: an IMU answered at start-up (0 = raw GNSS only, as stock). */
void fusion_init(fusion_t *f, const fusion_cfg_t *cfg, int imu_present);
/* A mount known from before (rows forward, left, up in board axes, as imu_cfg_t.mount): the IMU
 * is used from the first fix. Call after fusion_init, before any input. */
void fusion_set_mount(fusion_t *f, const float rows[9]);
/* One raw IMU sample at time t (s): board-frame accel (g) and gyro (deg/s); fault = the driver
 * saw an I2C error or a bad reading since the last sample. */
void fusion_imu(fusion_t *f, double t, const float acc_g[3], const float gyro_dps[3], int fault);
/* One GNSS fix as it arrives at t_rx (s): fix type (3 = 3D), deg, NED m/s, receiver accuracy (m, m/s). */
void fusion_gnss(fusion_t *f, double t_rx, int fix, double lat, double lon, float vn, float ve, float vd,
		 float h_acc, float s_acc);
/* Host tools only (GNSS blanking tests): a fix the filter must not use, as tools/replay --blank
 * hides it (still starts the filter and restarts it after the mount converged). */
void fusion_gnss_hidden(fusion_t *f, double t_rx, int fix, double lat, double lon, float vn, float ve,
			float vd, float h_acc, float s_acc);
/* What to send for time t (>= the filter time; e.g. now - a little). Steps the health monitor,
 * so call it once per output. Returns out->mode. */
health_mode_t fusion_output(fusion_t *f, double t, fusion_out_t *out);
/* 1 = the mount just converged (rows filled: save them), -1 = the mount was dropped (erase the saved
 * one), 0 = nothing new. Clears the event. */
int fusion_mount_event(fusion_t *f, float rows[9]);
/* Compass degrees from the filter heading (rad, CCW from east). */
double fusion_compass_deg(double psi);
