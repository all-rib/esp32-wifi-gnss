#include "health.h"

#include <math.h>
#include <string.h>

health_cfg_t health_defaults(void)
{
	return (health_cfg_t){
		.fault_hold = 10.0f,
		.nis_tau = 2.0f,
		.nis_bad = 4.0f,
		.nis_ok = 2.0f,
		.recover_s = 3.0f,
		.reject_bad = 10,
		.coast_max = 5.0f,
		.sigma_max = 3.0f,
		.bias_f_max = 0.45f,
	};
}

void health_init(health_t *h, const health_cfg_t *cfg)
{
	memset(h, 0, sizeof *h);
	h->cfg = cfg ? *cfg : health_defaults();
	h->t_fault = h->t_gnss = -1e9;
	h->nis_avg = 1.0f;
	h->mode = HEALTH_NOFIX;
}

health_mode_t health_step(health_t *h, double t, const health_in_t *in)
{
	const health_cfg_t *c = &h->cfg;
	const float dt = h->started ? (float)(t - h->t_prev) : 0.0f;
	h->t_prev = t;
	h->started = 1;

	if (in->gnss_fresh) {
		h->t_gnss = t;
	}
	if (in->imu_fault) {
		h->t_fault = t;
	}
	if (!in->filter_running) {
		h->nis_avg = 1.0f, h->disagree = 0;
	} else if (in->gnss_updates > 0) {
		const float a = dt > 0 ? 1.0f - expf(-dt / c->nis_tau) : 1.0f;
		h->nis_avg += a * (in->gnss_nis - h->nis_avg);
	}
	if (in->filter_running) {
		if (h->nis_avg > c->nis_bad || in->gnss_rejects >= c->reject_bad) {
			h->disagree = 1;
			h->t_agree = t;
		} else if (h->disagree && h->nis_avg < c->nis_ok) {
			if (t - h->t_agree >= c->recover_s) {
				h->disagree = 0;
			}
		} else if (h->disagree) {
			h->t_agree = t; /* in between: keep waiting */
		}
	}

	if (in->filter_running && fabsf(in->bias_f) > c->bias_f_max) {
		h->bias_bad = 1;
	}
	const int usable = !h->bias_bad && in->imu_present && in->mount_ok && in->filter_running && !h->disagree &&
			   t - h->t_fault >= c->fault_hold;
	if (!usable) {
		h->mode = in->gnss_fresh ? HEALTH_RAW : HEALTH_NOFIX;
	} else if (in->gnss_fresh) {
		h->mode = HEALTH_FUSED;
	} else if (t - h->t_gnss <= c->coast_max && in->sigma_pos <= c->sigma_max) {
		h->mode = HEALTH_ESTIMATED;
	} else {
		h->mode = HEALTH_NOFIX;
	}
	return h->mode;
}

const char *health_name(health_mode_t m)
{
	static const char *const names[] = { "raw", "fused", "estimated", "nofix" };
	return (unsigned)m < 4 ? names[m] : "?";
}
