#include "car_model.h"

#include <math.h>

car_model_cfg_t car_model_defaults(void)
{
	return (car_model_cfg_t){
		.q_v = 0.01f,
		.q_jerk = 2.0f,
		.q_wdot = 0.1f,
		.q_theta = 1e-6f,
		.q_qdot = 1e-3f,
		.q_phi = 1e-6f,
		.q_pdot = 1e-3f,
		.q_scale = 1.0f,
	};
}

static void predict(void *ctx, float *x, float dt, float *F, float *Q)
{
	const car_model_cfg_t *c = ctx;
	const float psi = x[CAR_PSI];
	const float v = x[CAR_V];
	const float cs = cosf(psi);
	const float sn = sinf(psi);
	const float w = x[CAR_W], q = x[CAR_Q];
	const float cf = cosf(x[CAR_PHI]), sf = sinf(x[CAR_PHI]);
	float ct = cosf(x[CAR_THETA]);
	if (ct < 0.1f) {
		ct = 0.1f; /* never near-vertical; keeps 1/cos and tan finite */
	}
	const float tt = sinf(x[CAR_THETA]) / ct;

	x[CAR_X] += v * cs * dt;
	x[CAR_Y] += v * sn * dt;
	x[CAR_PSI] += (w * cf - q * sf) / ct * dt;
	x[CAR_V] += x[CAR_A] * dt;
	x[CAR_THETA] += (q * cf + w * sf) * dt;
	x[CAR_PHI] += (x[CAR_P] + (q * sf - w * cf) * tt) * dt;

	for (int i = 0; i < CAR_N; i++) {
		F[i * CAR_N + i] = 1.0f;
	}
	F[CAR_X * CAR_N + CAR_PSI] = -v * sn * dt;
	F[CAR_X * CAR_N + CAR_V] = cs * dt;
	F[CAR_Y * CAR_N + CAR_PSI] = v * cs * dt;
	F[CAR_Y * CAR_N + CAR_V] = sn * dt;
	F[CAR_PSI * CAR_N + CAR_W] = cf / ct * dt;
	F[CAR_PSI * CAR_N + CAR_Q] = -sf / ct * dt;
	F[CAR_PSI * CAR_N + CAR_PHI] = (-w * sf - q * cf) / ct * dt;
	F[CAR_PSI * CAR_N + CAR_THETA] = (w * cf - q * sf) * tt / ct * dt;
	F[CAR_V * CAR_N + CAR_A] = dt;
	F[CAR_THETA * CAR_N + CAR_Q] = cf * dt;
	F[CAR_THETA * CAR_N + CAR_W] = sf * dt;
	F[CAR_THETA * CAR_N + CAR_PHI] = (-q * sf + w * cf) * dt;
	F[CAR_PHI * CAR_N + CAR_P] = dt;
	F[CAR_PHI * CAR_N + CAR_Q] = sf * tt * dt;
	F[CAR_PHI * CAR_N + CAR_W] = -cf * tt * dt;
	F[CAR_PHI * CAR_N + CAR_PHI] += (q * cf + w * sf) * tt * dt;
	F[CAR_PHI * CAR_N + CAR_THETA] = (q * sf - w * cf) / (ct * ct) * dt;

	const float s = (c->q_scale > 0 ? c->q_scale : 1.0f) * dt;
	Q[CAR_V * CAR_N + CAR_V] = c->q_v * s;
	Q[CAR_A * CAR_N + CAR_A] = c->q_jerk * s;
	Q[CAR_W * CAR_N + CAR_W] = c->q_wdot * s;
	Q[CAR_THETA * CAR_N + CAR_THETA] = c->q_theta * s;
	Q[CAR_Q * CAR_N + CAR_Q] = c->q_qdot * s;
	Q[CAR_PHI * CAR_N + CAR_PHI] = c->q_phi * s;
	Q[CAR_P * CAR_N + CAR_P] = c->q_pdot * s;
}

kf_model_t car_model(car_model_cfg_t *cfg)
{
	return (kf_model_t){ .n_base = CAR_N, .predict = predict, .ctx = cfg };
}
