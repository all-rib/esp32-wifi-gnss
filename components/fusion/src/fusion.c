#include "fusion.h"

#include <math.h>
#include <string.h>

/* The production path of tools/replay/replay.c (mount_auto=1, AUTO switches at their defaults):
 * keep the two in step - tools/replay/fusion_run.c must give byte-identical output on the drives. */

#define PI 3.14159265358979323846
#define G0 9.80665
#define IMU_BLOCK_DEFAULT 20 /* until the rate is known (200 Hz -> 10 Hz, as replay) */

fusion_cfg_t fusion_defaults(void)
{
	return (fusion_cfg_t){
		.lag = 0.15f,
		.imu_block = 0,
		.gnss_latency = 0.054,
		.gnss_fresh = 0.3,
		.still_acc = 0.08f,
		.still_gyro = 0.5f,
		.still_hacc = 10,
		.sat_g = 3.95f,
		.sat_dps = 495.0f,
	};
}

double fusion_compass_deg(double psi)
{
	double h = 90.0 - psi * 180.0 / PI;
	h = fmod(h, 360.0);
	return h < 0 ? h + 360.0 : h;
}

/* Everything back to "just switched on", except the configuration, the IMU calibration and mount,
 * the mount estimator and the IMU rate (replay.c reset() + setup()). */
static void reset(fusion_t *f)
{
	const fusion_cfg_t cfg = f->cfg;
	const imu_cfg_t imu = f->imu;
	const car_model_cfg_t car = f->car;
	const gnss_pvt_cfg_t gnss = f->gnss;
	const health_cfg_t health = f->health.cfg;
	const mount_est_cfg_t mount = f->me.cfg;
	const int imu_present = f->imu_present, imu_block = f->imu_block;
	memset(f, 0, sizeof *f);
	f->cfg = cfg;
	f->imu = imu;
	f->imu_present = imu_present;
	f->imu_block = imu_block;
	f->car = car;
	f->gnss = gnss;
	f->gnss.has_origin = 0;
	f->gnss.lat0_deg = f->gnss.lon0_deg = 0;
	f->model = car_model(&f->car);
	f->s_gnss = gnss_pvt_sensor(&f->gnss);
	f->s_imu = imu_sensor(&f->imu);
	f->still = still_defaults();
	f->s_still = still_sensor(&f->still);
	f->g_t = -1e9;
	f->g_used_t = -1e9;
	f->g_seen_t = -1e9;
	mount_est_init(&f->me, &mount);
	health_init(&f->health, &health);
	kf_init(&f->kf, &f->model, f->cfg.lag, 0.01f);
	f->ig = kf_add_sensor(&f->kf, &f->s_gnss);
	f->ii = kf_add_sensor(&f->kf, &f->s_imu);
	f->is = kf_add_sensor(&f->kf, &f->s_still);
}

void fusion_init(fusion_t *f, const fusion_cfg_t *cfg, int imu_present)
{
	memset(f, 0, sizeof *f);
	f->cfg = cfg ? *cfg : fusion_defaults();
	f->imu = imu_defaults();
	f->car = car_model_defaults();
	f->gnss = gnss_pvt_defaults();
	f->health.cfg = health_defaults();
	f->me.cfg = mount_est_defaults();
	f->imu_present = imu_present;
	f->imu_block = f->cfg.imu_block > 0 ? f->cfg.imu_block : IMU_BLOCK_DEFAULT;
	if (f->imu_block > FUSION_IMU_BLOCK_MAX) {
		f->imu_block = FUSION_IMU_BLOCK_MAX;
	}
	reset(f);
}

void fusion_set_mount(fusion_t *f, const float rows[9])
{
	memcpy(f->imu.mount, rows, sizeof f->imu.mount);
	f->mount_ok = 1;
}

/* Filter up to the newest input, and note when GNSS was last used (replay.c line()). */
static void advance(fusion_t *f, double t)
{
	if (!f->started) {
		return;
	}
	kf_advance(&f->kf, t);
	const kf_sensor_stats_t *gs = &f->kf.stats[f->ig];
	if (gs->accepted + gs->forced != f->g_accepted) {
		f->g_accepted = gs->accepted + gs->forced;
		f->g_used_t = f->kf.t;
	}
}

static void on_imu(fusion_t *f, double t, const float acc[3], const float gyr[3])
{
	/* block size from the rate of the first 11 samples, unless configured (replay on_imu) */
	if (f->cfg.imu_block <= 0 && f->rate_n <= 10) {
		if (f->rate_n == 0) {
			f->rate_t0 = t;
		}
		if (f->rate_n++ == 10 && t > f->rate_t0) {
			const double hz = 10 / (t - f->rate_t0);
			const int b = (int)lround(hz / 10);
			f->imu_block = b < 1 ? 1 : b > FUSION_IMU_BLOCK_MAX ? FUSION_IMU_BLOCK_MAX : b;
		}
	}
	const int k = f->imu_n++;
	memcpy(f->imu_acc[k], acc, sizeof f->imu_acc[k]);
	memcpy(f->imu_gyr[k], gyr, sizeof f->imu_gyr[k]);
	f->imu_t[k] = t;
	if (f->imu_n < f->imu_block) {
		return;
	}
	f->imu_n = 0;
	const int nb = f->imu_block;
	for (int i = 0; i < nb; i++) {
		for (int j = 0; j < 3; j++) {
			if (fabsf(f->imu_acc[i][j]) > f->cfg.sat_g || fabsf(f->imu_gyr[i][j]) > f->cfg.sat_dps) {
				f->imu_fault = 1;
			}
		}
	}
	if (!f->started) {
		return;
	}
	float a[3] = { 0 }, g[3] = { 0 };
	double tm = 0;
	for (int i = 0; i < nb; i++) {
		for (int j = 0; j < 3; j++) {
			a[j] += f->imu_acc[i][j] / nb;
			g[j] += f->imu_gyr[i][j] / nb;
		}
		tm += f->imu_t[i] / nb;
	}
	/* Standstill: the block means barely change for 1 s (idle vibration averages out). */
	memcpy(f->still_a[f->still_i], a, sizeof a);
	memcpy(f->still_g[f->still_i], g, sizeof g);
	f->still_i = (f->still_i + 1) % FUSION_STILL_N;
	if (f->still_n < FUSION_STILL_N) {
		f->still_n++;
	}
	f->is_still = 0;
	if (f->still_n == FUSION_STILL_N) {
		double va = 0, vg = 0;
		for (int j = 0; j < 3; j++) {
			double sa = 0, sa2 = 0, sg = 0, sg2 = 0;
			for (int i = 0; i < FUSION_STILL_N; i++) {
				sa += f->still_a[i][j], sa2 += (double)f->still_a[i][j] * f->still_a[i][j];
				sg += f->still_g[i][j], sg2 += (double)f->still_g[i][j] * f->still_g[i][j];
			}
			va += sa2 / FUSION_STILL_N - (sa / FUSION_STILL_N) * (sa / FUSION_STILL_N);
			vg += sg2 / FUSION_STILL_N - (sg / FUSION_STILL_N) * (sg / FUSION_STILL_N);
		}
		const double acc_sd = sqrt(va > 0 ? va : 0) * G0, gyro_sd = sqrt(vg > 0 ? vg : 0);
		if (acc_sd < f->cfg.still_acc && gyro_sd < f->cfg.still_gyro) {
			const float none = 0;
			kf_push(&f->kf, f->is, tm, &none, 1);
			f->is_still = 1;
			f->still_count++;
		}
	}
	float fb[3], wb[3];
	imu_board(&f->imu, a, g, fb, wb);
	mount_est_imu(&f->me, tm, fb, wb);
	if (!f->mount_ok) {
		if (f->restart_pending || !mount_est_get(&f->me, f->imu.mount)) {
			return; /* no mount yet: GNSS alone, the antenna sends raw GNSS */
		}
		f->restart_pending = 1; /* the next GNSS fix restarts the filter with this mount */
		f->mount_event = 1;
		return;
	}
	float z[IMU_M];
	imu_to_meas(&f->imu, a, g, z); /* z[5..9] = 0: the configured noise */
	kf_push(&f->kf, f->ii, tm, z, IMU_M);
}

void fusion_imu(fusion_t *f, double t, const float acc_g[3], const float gyro_dps[3], int fault)
{
	if (!f->imu_present) {
		return;
	}
	if (fault) {
		f->imu_fault = 1;
	}
	on_imu(f, t, acc_g, gyro_dps);
	advance(f, t);
}

static void on_gnss(fusion_t *f, double t_rx, int fix, double lat, double lon, float vn, float ve, float vd,
		    float hacc, float sacc, int hidden)
{
	if (f->restart_pending) {
		/* Mount just found: start afresh with it. Running without the IMU until then lets the
		 * rate and attitude variances grow without bound, and the first IMU updates blow up. */
		const mount_est_t me = f->me;
		reset(f);
		f->me = me;
		f->mount_ok = 1;
	}
	const double t = t_rx - f->cfg.gnss_latency; /* no PPS: epoch = arrival - latency */
	if (fix < 3) {
		return;
	}
	float z[GNSS_M];
	gnss_to_meas(&f->gnss, lat, lon, vn, ve, vd, hacc, sacc, z);
	const float speed = hypotf(vn, ve);
	f->g_t = t;
	f->g_e = z[0];
	f->g_n = z[1];
	f->g_v = speed;
	f->g_ve = ve;
	f->g_vn = vn;
	f->g_hdg = (float)fusion_compass_deg(atan2(vn, ve));

	kf_t *kf = &f->kf;
	if (!f->started) {
		float x0[CAR_N] = { 0 }, v0[CAR_N];
		x0[CAR_X] = z[0];
		x0[CAR_Y] = z[1];
		x0[CAR_V] = speed;
		x0[CAR_PSI] = speed > 3 ? atan2f(vn, ve) : 0;
		f->heading_set = speed > 3;
		v0[CAR_X] = v0[CAR_Y] = hacc * hacc + 0.1f;
		v0[CAR_PSI] = f->heading_set ? 0.01f : 10.0f;
		v0[CAR_V] = 0.25f;
		v0[CAR_A] = 1.0f;
		v0[CAR_W] = 0.01f;
		v0[CAR_THETA] = 0.003f;
		v0[CAR_Q] = 0.001f;
		v0[CAR_PHI] = 0.003f;
		v0[CAR_P] = 0.001f;
		kf_start(kf, t, x0, v0);
		f->started = 1;
		f->t_start = t;
		return;
	}
	if (hidden) {
		return;
	}
	mount_est_gnss(&f->me, t, speed, vd, 1);
	f->g_seen_t = t_rx;
	/* Heading unknown since a standstill start: take the GNSS course once moving. */
	if (!f->heading_set && speed > 3) {
		const int n = kf->n;
		kf_advance(kf, t + kf->lag);
		kf->x[CAR_PSI] = atan2f(vn, ve);
		for (int i = 0; i < n; i++) {
			kf->P[CAR_PSI * n + i] = kf->P[i * n + CAR_PSI] = 0;
		}
		kf->P[CAR_PSI * n + CAR_PSI] = 0.01f;
		f->heading_set = 1;
	}
	if (f->is_still) {
		/* Standing still: successive fixes share a slowly wandering error; weigh them less. */
		z[5] *= f->cfg.still_hacc;
	}
	kf_push(kf, f->ig, t, z, GNSS_M);
}

void fusion_gnss(fusion_t *f, double t_rx, int fix, double lat, double lon, float vn, float ve, float vd,
		 float h_acc, float s_acc)
{
	on_gnss(f, t_rx, fix, lat, lon, vn, ve, vd, h_acc, s_acc, 0);
	advance(f, t_rx);
}

void fusion_gnss_hidden(fusion_t *f, double t_rx, int fix, double lat, double lon, float vn, float ve,
			float vd, float h_acc, float s_acc)
{
	on_gnss(f, t_rx, fix, lat, lon, vn, ve, vd, h_acc, s_acc, 1);
	advance(f, t_rx);
}

health_mode_t fusion_output(fusion_t *f, double t, fusion_out_t *out)
{
	memset(out, 0, sizeof *out);
	if (!f->started) {
		out->mode = HEALTH_RAW;
		return out->mode;
	}
	kf_t *kf = &f->kf;
	float *x = out->x, P[KF_MAX_STATES * KF_MAX_STATES];
	kf_output(kf, t, x, P);
	const int n = kf->n, a = kf_aug(kf, f->ii);
	gnss_to_latlon(&f->gnss, x[CAR_X], x[CAR_Y], &out->lat, &out->lon);
	out->sigma_pos = sqrt(P[CAR_X * n + CAR_X] + P[CAR_Y * n + CAR_Y]);
	out->sigma_hdg_deg = sqrt(P[CAR_PSI * n + CAR_PSI]) * 180 / PI;
	out->heading_deg = (float)fusion_compass_deg(x[CAR_PSI]);
	out->reversing = x[CAR_V] < 0;
	out->speed = fabsf(x[CAR_V]);
	out->course_deg = (float)fusion_compass_deg(x[CAR_PSI] + (out->reversing ? PI : 0));
	out->gnss_used = t - f->g_used_t <= f->cfg.gnss_fresh + kf->lag;

	/* health monitor on what the device knows at t */
	const kf_sensor_stats_t *gs = &kf->stats[f->ig];
	const uint32_t ev = gs->accepted + gs->rejected + gs->forced;
	const health_in_t hin = {
		.imu_present = f->imu_present,
		.imu_fault = f->imu_fault,
		.mount_ok = f->mount_ok,
		.filter_running = f->started && f->mount_ok,
		.gnss_fresh = t - f->g_seen_t <= f->cfg.gnss_fresh + kf->lag,
		.gnss_updates = (int)(ev - f->g_events),
		.gnss_nis = gs->last_d2 / 5.0f,
		.gnss_rejects = gs->consecutive_rejects,
		.sigma_pos = (float)out->sigma_pos,
		.bias_f = x[a + 1],
	};
	f->g_events = ev;
	f->imu_fault = 0;
	const health_mode_t mode = health_step(&f->health, t, &hin);
	if (f->health.bias_bad && f->mount_ok) {
		/* a wrong mount shows up as bias: find it again (raw GNSS meanwhile), then restart */
		const mount_est_cfg_t cfg = f->me.cfg;
		mount_est_init(&f->me, &cfg);
		f->mount_ok = 0;
		f->mount_event = -1;
	}
	f->mode = (int)mode;
	out->mode = mode;
	return mode;
}

int fusion_mount_event(fusion_t *f, float rows[9])
{
	const int e = f->mount_event;
	if (e > 0 && rows) {
		memcpy(rows, f->imu.mount, sizeof f->imu.mount);
	}
	f->mount_event = 0;
	return e;
}
