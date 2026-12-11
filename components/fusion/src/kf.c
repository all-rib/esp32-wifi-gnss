#include "kf.h"

#include <math.h>
#include <string.h>

#define N KF_MAX_STATES
#define M KF_MAX_MEAS

void kf_init(kf_t *kf, const kf_model_t *model, float lag, float max_dt)
{
	memset(kf, 0, sizeof *kf);
	kf->model = *model;
	kf->n = model->n_base;
	kf->lag = lag;
	kf->max_dt = max_dt > 0 ? max_dt : 0.01f;
}

int kf_add_sensor(kf_t *kf, const kf_sensor_t *s)
{
	if (kf->running || kf->n_sensors >= KF_MAX_SENSORS || kf->n + s->n_aug > KF_MAX_STATES) {
		return -1;
	}
	const int i = kf->n_sensors++;
	kf->sensor[i] = s;
	kf->aug_off[i] = kf->n;
	kf->n += s->n_aug;
	return i;
}

void kf_start(kf_t *kf, double t, const float *x0, const float *var0)
{
	const int n = kf->n;
	memset(kf->x, 0, sizeof kf->x);
	memset(kf->P, 0, sizeof kf->P);
	for (int i = 0; i < kf->model.n_base; i++) {
		kf->x[i] = x0[i];
		kf->P[i * n + i] = var0[i];
	}
	for (int s = 0; s < kf->n_sensors; s++) {
		const kf_sensor_t *sen = kf->sensor[s];
		if (sen->n_aug == 0) {
			continue;
		}
		float xa[N] = { 0 };
		float va[N] = { 0 };
		if (sen->init_aug) {
			sen->init_aug(sen->ctx, xa, va);
		}
		for (int k = 0; k < sen->n_aug; k++) {
			const int j = kf->aug_off[s] + k;
			kf->x[j] = xa[k];
			kf->P[j * n + j] = va[k];
		}
	}
	kf->t = t;
	kf->running = 1;
}

/* One prediction step of dt on (x, P) with n states. */
static void predict_step(const kf_t *kf, float *x, float *P, float dt)
{
	const int n = kf->n;
	const int nb = kf->model.n_base;
	float Fb[N * N] = { 0 };
	float Qb[N * N] = { 0 };
	float T[N * N];

	kf->model.predict(kf->model.ctx, x, dt, Fb, Qb);

	/* T = F P with F = blockdiag(Fb, I) */
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < n; j++) {
			if (i < nb) {
				float acc = 0;
				for (int k = 0; k < nb; k++) {
					acc += Fb[i * nb + k] * P[k * n + j];
				}
				T[i * n + j] = acc;
			} else {
				T[i * n + j] = P[i * n + j];
			}
		}
	}
	/* P = T F^T */
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < n; j++) {
			if (j < nb) {
				float acc = 0;
				for (int k = 0; k < nb; k++) {
					acc += T[i * n + k] * Fb[j * nb + k];
				}
				P[i * n + j] = acc;
			} else {
				P[i * n + j] = T[i * n + j];
			}
		}
	}
	for (int i = 0; i < nb; i++) {
		for (int j = 0; j < nb; j++) {
			P[i * n + j] += Qb[i * nb + j];
		}
	}
	for (int s = 0; s < kf->n_sensors; s++) {
		const kf_sensor_t *sen = kf->sensor[s];
		if (sen->n_aug == 0 || sen->aug_noise == NULL) {
			continue;
		}
		float qa[N] = { 0 };
		sen->aug_noise(sen->ctx, dt, qa);
		for (int k = 0; k < sen->n_aug; k++) {
			const int j = kf->aug_off[s] + k;
			P[j * n + j] += qa[k];
		}
	}
}

static void predict(const kf_t *kf, float *x, float *P, double dt)
{
	while (dt > 1e-9) {
		const float step = (float)(dt < kf->max_dt ? dt : kf->max_dt);
		predict_step(kf, x, P, step);
		dt -= step;
	}
}

/* In-place Cholesky of an m x m SPD matrix (lower triangle). Returns 0 if not SPD. */
static int cholesky(float *A, int m)
{
	for (int j = 0; j < m; j++) {
		float d = A[j * m + j];
		for (int k = 0; k < j; k++) {
			d -= A[j * m + k] * A[j * m + k];
		}
		if (!(d > 0)) {
			return 0;
		}
		d = sqrtf(d);
		A[j * m + j] = d;
		for (int i = j + 1; i < m; i++) {
			float s = A[i * m + j];
			for (int k = 0; k < j; k++) {
				s -= A[i * m + k] * A[j * m + k];
			}
			A[i * m + j] = s / d;
		}
	}
	return 1;
}

/* Solves L L^T v = b in place (L from cholesky). */
static void chol_solve(const float *L, int m, float *b)
{
	for (int i = 0; i < m; i++) {
		float s = b[i];
		for (int k = 0; k < i; k++) {
			s -= L[i * m + k] * b[k];
		}
		b[i] = s / L[i * m + i];
	}
	for (int i = m - 1; i >= 0; i--) {
		float s = b[i];
		for (int k = i + 1; k < m; k++) {
			s -= L[k * m + i] * b[k];
		}
		b[i] = s / L[i * m + i];
	}
}

static void update(kf_t *kf, const kf_meas_t *meas)
{
	const int n = kf->n;
	const kf_sensor_t *sen = kf->sensor[meas->sensor];
	kf_sensor_stats_t *st = &kf->stats[meas->sensor];
	float z[M];
	float zhat[M] = { 0 };
	float H[M * N] = { 0 };
	float R[M * M] = { 0 };

	memcpy(z, meas->z, sizeof z);
	const int m = sen->model(sen->ctx, kf->x, n, kf->aug_off[meas->sensor], z, meas->m, zhat, H, R);
	if (m <= 0) {
		return;
	}

	float y[M];
	for (int i = 0; i < m; i++) {
		y[i] = z[i] - zhat[i];
	}
	/* PHt = P H^T (n x m), S = H P H^T + R (m x m) */
	float PHt[N * M];
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < m; j++) {
			float acc = 0;
			for (int k = 0; k < n; k++) {
				acc += kf->P[i * n + k] * H[j * n + k];
			}
			PHt[i * m + j] = acc;
		}
	}
	float L[M * M];
	for (int i = 0; i < m; i++) {
		for (int j = 0; j < m; j++) {
			float acc = R[i * m + j];
			for (int k = 0; k < n; k++) {
				acc += H[i * n + k] * PHt[k * m + j];
			}
			L[i * m + j] = acc;
		}
	}
	if (!cholesky(L, m)) {
		st->rejected++;
		return;
	}
	float w[M];
	memcpy(w, y, sizeof(float) * (size_t)m);
	chol_solve(L, m, w); /* w = S^-1 y */
	float d2 = 0;
	for (int i = 0; i < m; i++) {
		d2 += y[i] * w[i];
	}
	st->last_d2 = d2;
	if (sen->gate > 0 && d2 > sen->gate) {
		if (sen->reset_after > 0 && st->consecutive_rejects >= sen->reset_after) {
			st->forced++;
		} else {
			st->rejected++;
			st->consecutive_rejects++;
			return;
		}
	}
	st->consecutive_rejects = 0;

	/* K = PHt S^-1: solve S k_i = PHt row i (S symmetric) */
	float K[N * M];
	for (int i = 0; i < n; i++) {
		float row[M];
		memcpy(row, &PHt[i * m], sizeof(float) * (size_t)m);
		chol_solve(L, m, row);
		memcpy(&K[i * m], row, sizeof(float) * (size_t)m);
	}
	for (int i = 0; i < n; i++) {
		float acc = 0;
		for (int j = 0; j < m; j++) {
			acc += K[i * m + j] * y[j];
		}
		kf->x[i] += acc;
	}

	/* Joseph form: P = A P A^T + K R K^T, A = I - K H */
	float A[N * N];
	float T[N * N];
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < n; j++) {
			float acc = (i == j) ? 1.0f : 0.0f;
			for (int k = 0; k < m; k++) {
				acc -= K[i * m + k] * H[k * n + j];
			}
			A[i * n + j] = acc;
		}
	}
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < n; j++) {
			float acc = 0;
			for (int k = 0; k < n; k++) {
				acc += A[i * n + k] * kf->P[k * n + j];
			}
			T[i * n + j] = acc;
		}
	}
	float KR[N * M];
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < m; j++) {
			float acc = 0;
			for (int k = 0; k < m; k++) {
				acc += K[i * m + k] * R[k * m + j];
			}
			KR[i * m + j] = acc;
		}
	}
	for (int i = 0; i < n; i++) {
		for (int j = 0; j <= i; j++) {
			float acc = 0;
			for (int k = 0; k < n; k++) {
				acc += T[i * n + k] * A[j * n + k];
			}
			for (int k = 0; k < m; k++) {
				acc += KR[i * m + k] * K[j * m + k];
			}
			kf->P[i * n + j] = acc;
			kf->P[j * n + i] = acc;
		}
	}
	st->accepted++;
}

int kf_push(kf_t *kf, int sensor, double t, const float *z, int m)
{
	if (sensor < 0 || sensor >= kf->n_sensors) {
		return -1;
	}
	kf_sensor_stats_t *st = &kf->stats[sensor];
	if (m <= 0 || m > KF_MAX_MEAS) {
		st->invalid++;
		return -1;
	}
	if (!kf->running || t < kf->t) {
		st->late++;
		return -1;
	}
	if (kf->q_len >= KF_QUEUE_LEN) {
		st->overflow++;
		return -1;
	}
	/* Insert sorted by t (stable: equal times keep arrival order). */
	int i = kf->q_len;
	while (i > 0 && kf->q[i - 1].t > t) {
		kf->q[i] = kf->q[i - 1];
		i--;
	}
	kf_meas_t *q = &kf->q[i];
	q->t = t;
	q->sensor = sensor;
	q->m = m;
	memset(q->z, 0, sizeof q->z);
	memcpy(q->z, z, sizeof(float) * (size_t)m);
	kf->q_len++;
	return 0;
}

void kf_advance(kf_t *kf, double now)
{
	int done = 0;
	while (done < kf->q_len && kf->q[done].t <= now - kf->lag) {
		const kf_meas_t *q = &kf->q[done];
		if (q->t > kf->t) {
			predict(kf, kf->x, kf->P, q->t - kf->t);
			kf->t = q->t;
		}
		update(kf, q);
		done++;
	}
	if (done) {
		memmove(kf->q, kf->q + done, sizeof(kf_meas_t) * (size_t)(kf->q_len - done));
		kf->q_len -= done;
	}
}

void kf_output(const kf_t *kf, double t, float *x_out, float *P_out)
{
	float x[N];
	float P[N * N];
	memcpy(x, kf->x, sizeof x);
	memcpy(P, kf->P, sizeof P);
	if (t > kf->t) {
		predict(kf, x, P, t - kf->t);
	}
	if (x_out) {
		memcpy(x_out, x, sizeof(float) * (size_t)kf->n);
	}
	if (P_out) {
		memcpy(P_out, P, sizeof(float) * (size_t)(kf->n * kf->n));
	}
}
