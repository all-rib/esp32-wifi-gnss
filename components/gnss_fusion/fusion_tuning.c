#include "fusion.h"
#include "fusion_settings.h"

/* Call just after fusion_init, before any input. Sensor contexts refer to these members. */
void fusion_tuning_apply(fusion_t *f, const fusion_params_t *p)
{
#define SET(field, id) f->field = p->value[FP_##id]
    SET(gnss.pos_scale, GNSS_POS_SCALE);
    SET(gnss.vel_scale, GNSS_VEL_SCALE);
    SET(gnss.vdown_scale, GNSS_VDOWN_SCALE);
    SET(cfg.still_acc, STILL_ACC);
    SET(cfg.still_gyro, STILL_GYRO);
    SET(cfg.still_hacc, STILL_HACC);
    SET(imu.rw_w, IMU_RW_W);
    SET(imu.rw_a, IMU_RW_A);
    SET(imu.bias_w0, IMU_BIAS_W0);
    SET(imu.bias_a0, IMU_BIAS_A0);
    SET(car.q_v, CAR_Q_V);
    SET(car.q_jerk, CAR_Q_JERK);
    SET(car.q_wdot, CAR_Q_WDOT);
    SET(car.q_theta, CAR_Q_THETA);
    SET(car.q_qdot, CAR_Q_QDOT);
    SET(car.q_phi, CAR_Q_PHI);
    SET(car.q_pdot, CAR_Q_PDOT);
    SET(car.q_scale, CAR_Q_SCALE);
    SET(imu.sigma_yaw, IMU_SIGMA_YAW);
    SET(imu.sigma_fwd, IMU_SIGMA_FWD);
    SET(imu.sigma_pitch, IMU_SIGMA_PITCH);
    SET(imu.sigma_lat, IMU_SIGMA_LAT);
    SET(health.cfg.fault_hold, HEALTH_FAULT_HOLD);
    SET(health.cfg.nis_tau, HEALTH_NIS_TAU);
    SET(health.cfg.nis_bad, HEALTH_NIS_BAD);
    SET(health.cfg.nis_ok, HEALTH_NIS_OK);
    SET(health.cfg.recover_s, HEALTH_RECOVER_S);
    SET(health.cfg.reject_bad, HEALTH_REJECT_BAD);
    SET(health.cfg.coast_max, HEALTH_COAST_MAX);
    SET(health.cfg.sigma_max, HEALTH_SIGMA_MAX);
    SET(health.cfg.bias_f_max, HEALTH_BIAS_F_MAX);
    SET(me.cfg.v_min, MOUNT_V_MIN);
    SET(me.cfg.n_min, MOUNT_N_MIN);
#undef SET
}
