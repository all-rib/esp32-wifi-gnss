#include "mount_est.h"

#include <math.h>
#include <string.h>

#define G0 9.80665f
#define RAD2DEG 57.29577951308232f

mount_est_cfg_t mount_est_defaults(void)
{
	return (mount_est_cfg_t){
		.v_min = 2.0f,
		.n_min = 60,
		.lon_min = 20.0f,
		.lat_min = 0.0f,
		.settle_deg = 0.5f,
		.settle_n = 20,
	};
}

void mount_est_init(mount_est_t *m, const mount_est_cfg_t *cfg)
{
	memset(m, 0, sizeof *m);
	m->cfg = cfg ? *cfg : mount_est_defaults();
}

void mount_est_imu(mount_est_t *m, double t, const float f[3], const float w[3])
{
	for (int i = 0; i < 3; i++) {
		m->cum_f[i] += f[i];
		m->cum_w[i] += w[i];
	}
	m->cum_n++;
	const int k = m->ring_head;
	m->ring_t[k] = t;
	memcpy(m->ring_f[k], m->cum_f, sizeof m->cum_f);
	memcpy(m->ring_w[k], m->cum_w, sizeof m->cum_w);
	m->ring_n[k] = m->cum_n;
	m->ring_head = (k + 1) % MOUNT_EST_RING;
	if (m->ring_count < MOUNT_EST_RING) {
		m->ring_count++;
	}
}

/* Ring entry of the last block before time T; -1 if the ring does not reach back that far. */
static int block_before(const mount_est_t *m, double T)
{
	int best = -1;
	for (int j = 0; j < m->ring_count; j++) {
		const int k = (m->ring_head - 1 - j + MOUNT_EST_RING) % MOUNT_EST_RING;
		if (m->ring_t[k] < T) {
			best = k;
			break;
		}
	}
	return best;
}

static float dot3(const float a[3], const float b[3])
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static int normalize3(float a[3])
{
	const float n = sqrtf(dot3(a, a));
	if (n < 1e-6f) {
		return 0;
	}
	a[0] /= n, a[1] /= n, a[2] /= n;
	return 1;
}

static void cross3(const float a[3], const float b[3], float c[3])
{
	c[0] = a[1] * b[2] - a[2] * b[1];
	c[1] = a[2] * b[0] - a[0] * b[2];
	c[2] = a[0] * b[1] - a[1] * b[0];
}

/* Solve sxx C = sxf (3x3, symmetric sxx) and turn C into an orthonormal frame. */
static void solve(mount_est_t *m)
{
	const float(*A)[3] = m->sxx;
	float inv[3][3];
	inv[0][0] = A[1][1] * A[2][2] - A[1][2] * A[2][1];
	inv[0][1] = A[0][2] * A[2][1] - A[0][1] * A[2][2];
	inv[0][2] = A[0][1] * A[1][2] - A[0][2] * A[1][1];
	inv[1][0] = A[1][2] * A[2][0] - A[1][0] * A[2][2];
	inv[1][1] = A[0][0] * A[2][2] - A[0][2] * A[2][0];
	inv[1][2] = A[0][2] * A[1][0] - A[0][0] * A[1][2];
	inv[2][0] = A[1][0] * A[2][1] - A[1][1] * A[2][0];
	inv[2][1] = A[0][1] * A[2][0] - A[0][0] * A[2][1];
	inv[2][2] = A[0][0] * A[1][1] - A[0][1] * A[1][0];
	const float det = A[0][0] * inv[0][0] + A[0][1] * inv[1][0] + A[0][2] * inv[2][0];
	float up[3];
	memcpy(up, m->f_sum, sizeof up);
	if (!(fabsf(det) > 1e-4f * fabsf(A[0][0] * A[1][1] * A[2][2]))) {
		/* no acceleration/turn variety yet: only gravity is known */
		if (normalize3(up)) {
			memcpy(m->up, up, sizeof up);
		}
		return;
	}
	float C[3][3];
	for (int r = 0; r < 3; r++) {
		for (int c = 0; c < 3; c++) {
			C[r][c] = (inv[r][0] * m->sxf[0][c] + inv[r][1] * m->sxf[1][c] + inv[r][2] * m->sxf[2][c]) / det;
		}
	}
	memcpy(up, C[2], sizeof up);
	if (!normalize3(up)) {
		return;
	}
	float fwd[3];
	const float k = dot3(C[0], up);
	for (int i = 0; i < 3; i++) {
		fwd[i] = C[0][i] - k * up[i];
	}
	if (!normalize3(fwd)) {
		return;
	}
	memcpy(m->up, up, sizeof up);
	memcpy(m->fwd, fwd, sizeof fwd);
	cross3(up, fwd, m->left);
}

static void add_window(mount_est_t *m, const float f[3], const float w[3], float lon_dvdt, float vbar,
		       float sin_th)
{
	float up[3];
	if (m->n > 0 && dot3(m->up, m->up) > 0.5f) {
		memcpy(up, m->up, sizeof up);
	} else {
		memcpy(up, f, sizeof up);
		if (!normalize3(up)) {
			return;
		}
	}
	const float x[3] = { lon_dvdt + G0 * sin_th, vbar * dot3(w, up), 1.0f };
	for (int r = 0; r < 3; r++) {
		for (int c = 0; c < 3; c++) {
			m->sxx[r][c] += x[r] * x[c];
			m->sxf[r][c] += x[r] * f[c];
		}
		m->f_sum[r] += f[r];
	}
	m->lon_s += x[0], m->lon_s2 += x[0] * x[0];
	m->lat_s += x[1], m->lat_s2 += x[1] * x[1];
	m->n++;
	solve(m);

	if (m->converged || dot3(m->fwd, m->fwd) < 0.5f) {
		return;
	}
	const float n = (float)m->n;
	const int enough = m->n >= m->cfg.n_min && m->lon_s2 - m->lon_s * m->lon_s / n >= m->cfg.lon_min &&
			   m->lat_s2 - m->lat_s * m->lat_s / n >= m->cfg.lat_min;
	if (++m->since_ref >= m->cfg.settle_n) {
		const float c = dot3(m->fwd, m->fwd_ref);
		const float moved = acosf(c > 1.0f ? 1.0f : c) * RAD2DEG;
		if (enough && moved < m->cfg.settle_deg) {
			m->converged = 1;
		}
		memcpy(m->fwd_ref, m->fwd, sizeof m->fwd);
		m->since_ref = 0;
	}
}

void mount_est_gnss(mount_est_t *m, double t, float speed, float v_down, int fix_ok)
{
	if (!fix_ok || speed < m->cfg.v_min) {
		m->win_fixes = 0;
		return;
	}
	if (m->win_fixes == 0 || t <= m->win_t0) {
		m->win_t0 = t, m->win_v0 = speed, m->win_vd0 = v_down, m->win_fixes = 1;
		return;
	}
	m->win_fixes++;
	const double dt = t - m->win_t0;
	if (dt < 0.95) {
		return;
	}
	if (dt < 1.5) { /* a longer gap means missed fixes: drop the window */
		const int a = block_before(m, m->win_t0), b = block_before(m, t);
		const long nb = (a >= 0 && b >= 0) ? m->ring_n[b] - m->ring_n[a] : 0;
		if (nb >= 5) {
			float f[3], w[3];
			for (int i = 0; i < 3; i++) {
				f[i] = (float)((m->ring_f[b][i] - m->ring_f[a][i]) / (double)nb);
				w[i] = (float)((m->ring_w[b][i] - m->ring_w[a][i]) / (double)nb);
			}
			const float vbar = 0.5f * (speed + m->win_v0);
			add_window(m, f, w, (speed - m->win_v0) / (float)dt, vbar, -0.5f * (v_down + m->win_vd0) / vbar);
		}
	}
	m->win_t0 = t, m->win_v0 = speed, m->win_vd0 = v_down, m->win_fixes = 1;
}

int mount_est_get(const mount_est_t *m, float rows[9])
{
	if (dot3(m->fwd, m->fwd) < 0.5f) {
		return 0;
	}
	memcpy(&rows[0], m->fwd, sizeof m->fwd);
	memcpy(&rows[3], m->left, sizeof m->left);
	memcpy(&rows[6], m->up, sizeof m->up);
	return m->converged;
}

void mount_est_angles(const mount_est_t *m, float *forward_deg, float *tilt_deg)
{
	/* as tools/mount.py: board X projected on the plane normal to up, then forward's angle in it */
	const float *up = m->up;
	float ex[3] = { 1.0f - up[0] * up[0], -up[0] * up[1], -up[0] * up[2] }, ey[3];
	normalize3(ex);
	cross3(up, ex, ey);
	if (forward_deg) {
		*forward_deg = atan2f(dot3(m->fwd, ey), dot3(m->fwd, ex)) * RAD2DEG;
	}
	if (tilt_deg) {
		*tilt_deg = acosf(up[2] > 1.0f ? 1.0f : up[2]) * RAD2DEG;
	}
}

float mount_est_check(const mount_est_t *b, const float rows[9])
{
	const float n = (float)b->n;
	if (b->n < b->cfg.n_min || b->lon_s2 - b->lon_s * b->lon_s / n < b->cfg.lon_min || dot3(b->fwd, b->fwd) < 0.5f) {
		return -1.0f;
	}
	const float c = dot3(b->fwd, rows);
	return acosf(c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c)) * RAD2DEG;
}
