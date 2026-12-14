/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — C99 SIL Plant (IPMSM + 2-Level Inverter + 12-bit Sensors +
 *                                1 kHz EV Longitudinal Vehicle Dynamics)
 */

#include "sil_plant.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define SIL_PI            3.14159265358979323846f
#define SIL_TWO_PI        6.28318530717958647692f
#define SIL_SQRT3_OVER_2  0.86602540378443864676f
#define SIL_INV_SQRT3     0.57735026918962576451f
#define SIL_GRAVITY_MPS2  9.80665f

static inline float sil_clampf(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline float sil_wrap_2pi(float rad) {
    float r = fmodf(rad, SIL_TWO_PI);
    if (r < 0.0f) {
        r += SIL_TWO_PI;
    }
    return r;
}

/* Deterministic xorshift32 PRNG returning approximately zero-mean unit-sigma noise */
static uint32_t sil_xorshift32(uint32_t *state) {
    uint32_t x = *state;
    if (x == 0u) {
        x = 0x9E3779B9u;
    }
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* Sum of 3 uniforms scaled to mean 0, variance 1 (Irwin-Hall approximation) */
static float sil_randn_approx(uint32_t *state) {
    const float inv_max = 1.0f / 4294967296.0f;
    float u1 = (float)sil_xorshift32(state) * inv_max;
    float u2 = (float)sil_xorshift32(state) * inv_max;
    float u3 = (float)sil_xorshift32(state) * inv_max;
    /* Sum of 3 U[0,1] has mean 1.5 and variance 3/12 = 0.25 (sigma = 0.5) */
    return 2.0f * ((u1 + u2 + u3) - 1.5f);
}

static float sil_quantize_12bit_bipolar(float val, float fs_abs) {
    float norm = sil_clampf((val + fs_abs) / (2.0f * fs_abs), 0.0f, 1.0f);
    float code = floorf(norm * 4095.0f + 0.5f);
    return (code / 4095.0f) * (2.0f * fs_abs) - fs_abs;
}

static float sil_quantize_12bit_unipolar(float val, float fs_max) {
    float norm = sil_clampf(val / fs_max, 0.0f, 1.0f);
    float code = floorf(norm * 4095.0f + 0.5f);
    return (code / 4095.0f) * fs_max;
}

static float sil_quantize_12bit_angle(float rad) {
    float w = sil_wrap_2pi(rad);
    float code = floorf((w / SIL_TWO_PI) * 4096.0f);
    if (code >= 4096.0f) {
        code = 0.0f;
    }
    return (code / 4096.0f) * SIL_TWO_PI;
}

void sil_plant_params_default_p1(OdeSilPlantParams *p) {
    memset(p, 0, sizeof(*p));

    /* P1 traction IPMSM defaults */
    p->pole_pairs       = 4u;
    p->rs_ohm           = 0.010f;
    p->ld_h             = 0.0002f;
    p->lq_h             = 0.0005f;
    p->psi_pm_wb        = 0.070f;
    p->v_dc_nom_v       = 400.0f;
    p->r_batt_ohm       = 0.0f;
    p->f_pwm_hz         = 20000.0f;
    p->pwm_update_delay = 1u;

    /* Mechanical & 1 kHz EV longitudinal vehicle dynamics */
    p->load_mode        = ODE_SIL_LOAD_VEHICLE;
    p->j_rotor_kgm2     = 0.050f;
    p->b_viscous_nms    = 0.002f;
    p->t_load_ext_nm    = 0.0f;
    p->omega_lock_rad_s = 0.0f;

    p->veh_mass_kg      = 1600.0f;
    p->wheel_radius_m   = 0.33f;
    p->gear_ratio       = 9.0f;
    p->drivetrain_eff   = 0.96f;
    p->rho_air_kgm3     = 1.225f;
    p->cd_a_m2          = 0.65f;
    p->c_rr             = 0.012f;
    p->road_grade_rad   = 0.0f;

    /* 12-bit sensor quantization & low-level noise */
    p->quantize_12bit_en = 1u;
    p->sensor_noise_en   = 1u;
    p->i_adc_fs_a        = 500.0f;
    p->v_adc_fs_v        = 600.0f;
    p->i_noise_sigma_a   = 0.15f;
    p->v_noise_sigma_v   = 0.10f;

    /* Thermal defaults */
    p->t_coolant_init_c  = 40.0f;
    p->t_winding_init_c  = 60.0f;
    p->t_magnet_init_c   = 65.0f;
}

float sil_plant_effective_inertia(const OdeSilPlantParams *p) {
    if (p->load_mode == ODE_SIL_LOAD_VEHICLE) {
        float ratio = p->wheel_radius_m / (p->gear_ratio > 1.0e-3f ? p->gear_ratio : 1.0f);
        return p->j_rotor_kgm2 + p->veh_mass_kg * ratio * ratio;
    }
    return (p->j_rotor_kgm2 > 1.0e-4f) ? p->j_rotor_kgm2 : 1.0e-4f;
}

static void sil_update_phase_currents(OdeSilPlant *pl) {
    float s = sinf(pl->theta_el_true);
    float c = cosf(pl->theta_el_true);
    float i_alpha = pl->id_true * c - pl->iq_true * s;
    float i_beta  = pl->id_true * s + pl->iq_true * c;
    pl->ia_true =  i_alpha;
    pl->ib_true = -0.5f * i_alpha + SIL_SQRT3_OVER_2 * i_beta;
    pl->ic_true = -0.5f * i_alpha - SIL_SQRT3_OVER_2 * i_beta;
}

void sil_plant_init(OdeSilPlant *plant, const OdeSilPlantParams *params, uint32_t seed) {
    memset(plant, 0, sizeof(*plant));
    if (params != NULL) {
        plant->params = *params;
    } else {
        sil_plant_params_default_p1(&plant->params);
    }

    plant->vdc_true_v     = plant->params.v_dc_nom_v;
    plant->t_coolant_c    = plant->params.t_coolant_init_c;
    plant->t_winding_c    = plant->params.t_winding_init_c;
    plant->t_mag_true_c   = plant->params.t_magnet_init_c;
    plant->t_mag_nn_est_c = plant->params.t_magnet_init_c;

    plant->pend_da     = 0.5f;
    plant->pend_db     = 0.5f;
    plant->pend_dc     = 0.5f;
    plant->pend_pwm_en = 0u;

    plant->prng_state  = (seed != 0u) ? seed : 0x0DE20261u;

    if (plant->params.load_mode == ODE_SIL_LOAD_DYNO_SPEED_LOCK) {
        sil_plant_set_mech_state(plant, 0.0f, plant->params.omega_lock_rad_s);
    }
}

void sil_plant_set_mech_state(OdeSilPlant *plant,
                              float        theta_mech_rad,
                              float        omega_mech_rad_s) {
    const OdeSilPlantParams *p = &plant->params;
    plant->theta_mech_true = sil_wrap_2pi(theta_mech_rad);
    plant->omega_mech_true = omega_mech_rad_s;
    plant->theta_el_true   = sil_wrap_2pi(plant->theta_mech_true * (float)p->pole_pairs);
    plant->omega_el_true   = omega_mech_rad_s * (float)p->pole_pairs;
    float ratio = p->wheel_radius_m / (p->gear_ratio > 1.0e-3f ? p->gear_ratio : 1.0f);
    plant->veh_speed_mps   = omega_mech_rad_s * ratio;
    sil_update_phase_currents(plant);
}

void sil_plant_read_sensors(OdeSilPlant *plant, OdeFocSensors *s) {
    const OdeSilPlantParams *p = &plant->params;
    memset(s, 0, sizeof(*s));

    float ia = plant->ia_true;
    float ib = plant->ib_true;
    float ic = plant->ic_true;
    float vdc = plant->override_vdc_en ? plant->override_vdc_v : plant->vdc_true_v;

    if (p->sensor_noise_en) {
        ia  += sil_randn_approx(&plant->prng_state) * p->i_noise_sigma_a;
        ib  += sil_randn_approx(&plant->prng_state) * p->i_noise_sigma_a;
        ic  += sil_randn_approx(&plant->prng_state) * p->i_noise_sigma_a;
        vdc += sil_randn_approx(&plant->prng_state) * p->v_noise_sigma_v;
    }

    if (p->quantize_12bit_en) {
        s->ia            = sil_quantize_12bit_bipolar(ia, p->i_adc_fs_a);
        s->ib            = sil_quantize_12bit_bipolar(ib, p->i_adc_fs_a);
        s->ic            = sil_quantize_12bit_bipolar(ic, p->i_adc_fs_a);
        s->vdc_v         = sil_quantize_12bit_unipolar(vdc, p->v_adc_fs_v);
        s->theta_enc_rad = sil_quantize_12bit_angle(plant->theta_mech_true);
    } else {
        s->ia            = ia;
        s->ib            = ib;
        s->ic            = ic;
        s->vdc_v         = vdc;
        s->theta_enc_rad = plant->theta_mech_true;
    }

    s->enc_valid      = plant->inject_enc_invalid ? 0u : 1u;
    s->t_coolant_c    = plant->t_coolant_c;
    s->t_winding_c    = plant->t_winding_c;
    s->t_mag_nn_est_c = plant->override_t_mag_nn_en
                            ? plant->override_t_mag_nn_c
                            : plant->t_mag_nn_est_c;
    s->fault_flags    = plant->inject_fault_flags;
}

/* 1 kHz vehicle longitudinal road-load & lumped thermal update */
static void sil_step_1khz_vehicle_and_thermal(OdeSilPlant *pl, float dt_1khz) {
    const OdeSilPlantParams *p = &pl->params;

    /* Vehicle longitudinal load torque reflected to motor shaft */
    if (p->load_mode == ODE_SIL_LOAD_VEHICLE) {
        float ratio = p->wheel_radius_m / (p->gear_ratio > 1.0e-3f ? p->gear_ratio : 1.0f);
        float v = pl->omega_mech_true * ratio;
        pl->veh_speed_mps = v;
        pl->veh_dist_m   += v * dt_1khz;

        float f_aero = 0.5f * p->rho_air_kgm3 * p->cd_a_m2 * v * fabsf(v);
        /* Smooth sign for rolling resistance around standstill */
        float smooth_sign = tanhf(v * 2.0f);
        float f_roll = p->c_rr * p->veh_mass_kg * SIL_GRAVITY_MPS2 *
                       cosf(p->road_grade_rad) * smooth_sign;
        float f_grade = p->veh_mass_kg * SIL_GRAVITY_MPS2 * sinf(p->road_grade_rad);
        float f_total = f_aero + f_roll + f_grade;
        float eff = (p->drivetrain_eff > 0.2f) ? p->drivetrain_eff : 1.0f;
        pl->t_road_nm = (f_total * ratio) / eff;
    } else {
        pl->t_road_nm = p->t_load_ext_nm;
    }

    /* Simple 2-node thermal update (winding copper loss + magnet eddy loss) */
    float i_sq = pl->id_true * pl->id_true + pl->iq_true * pl->iq_true;
    float p_cu_w = 1.5f * p->rs_ohm * i_sq;
    float p_mag_w = 0.015f * p_cu_w + 1.0e-5f * pl->omega_el_true * pl->omega_el_true;

    /* Winding thermal mass Cw = 2500 J/K, Rth_w_c = 0.03 K/W; Magnet Cm = 1200 J/K */
    float dt_w = (p_cu_w - (pl->t_winding_c - pl->t_coolant_c) / 0.030f) / 2500.0f;
    float dt_m = (p_mag_w + (pl->t_winding_c - pl->t_mag_true_c) / 0.40f -
                  (pl->t_mag_true_c - pl->t_coolant_c) / 0.25f) / 1200.0f;
    pl->t_winding_c  += dt_w * dt_1khz;
    pl->t_mag_true_c += dt_m * dt_1khz;
    /* Simulated NN magnet estimate tracks true magnet temp smoothly */
    pl->t_mag_nn_est_c += (pl->t_mag_true_c - pl->t_mag_nn_est_c) * (dt_1khz * 5.0f);
}

typedef struct {
    float id;
    float iq;
    float theta_m;
    float omega_m;
} SilState4;

static SilState4 sil_deriv(const OdeSilPlant *pl,
                           const SilState4   *x,
                           float              v_alpha,
                           float              v_beta,
                           uint8_t            pwm_en,
                           float              j_tot) {
    const OdeSilPlantParams *p = &pl->params;
    float pp = (float)p->pole_pairs;
    float theta_el = x->theta_m * pp;
    float omega_el = x->omega_m * pp;

    SilState4 dx;
    if (pwm_en) {
        float s = sinf(theta_el);
        float c = cosf(theta_el);
        float vd =  v_alpha * c + v_beta * s;
        float vq = -v_alpha * s + v_beta * c;
        dx.id = (vd - p->rs_ohm * x->id + omega_el * p->lq_h * x->iq) / p->ld_h;
        dx.iq = (vq - p->rs_ohm * x->iq - omega_el * (p->ld_h * x->id + p->psi_pm_wb)) / p->lq_h;
    } else {
        /* Gate drive disabled (SAFE_OFF): rapid passive freewheel decay to zero */
        const float r_off = 2.0f;
        dx.id = -(r_off * x->id) / p->ld_h;
        dx.iq = -(r_off * x->iq) / p->lq_h;
    }

    float te = 1.5f * pp * (p->psi_pm_wb * x->iq + (p->ld_h - p->lq_h) * x->id * x->iq);

    if (p->load_mode == ODE_SIL_LOAD_DYNO_SPEED_LOCK) {
        dx.omega_m = 0.0f;
        dx.theta_m = p->omega_lock_rad_s;
    } else {
        float t_net = te - pl->t_road_nm - p->b_viscous_nms * x->omega_m;
        dx.omega_m = t_net / j_tot;
        dx.theta_m = x->omega_m;
    }
    return dx;
}

void sil_plant_step(OdeSilPlant *plant, const OdeFocOutputs *ctrl_out) {
    const OdeSilPlantParams *p = &plant->params;
    float dt_pwm = 1.0f / (p->f_pwm_hz > 100.0f ? p->f_pwm_hz : 20000.0f);

    /* Apply either current step duties or 1-sample shadow-register delayed duties */
    float da_app, db_app, dc_app;
    uint8_t en_app;
    if (p->pwm_update_delay) {
        da_app = plant->pend_da;
        db_app = plant->pend_db;
        dc_app = plant->pend_dc;
        en_app = plant->pend_pwm_en;

        plant->pend_da     = sil_clampf(ctrl_out->da, 0.0f, 1.0f);
        plant->pend_db     = sil_clampf(ctrl_out->db, 0.0f, 1.0f);
        plant->pend_dc     = sil_clampf(ctrl_out->dc, 0.0f, 1.0f);
        plant->pend_pwm_en = ctrl_out->pwm_enable;
    } else {
        da_app = sil_clampf(ctrl_out->da, 0.0f, 1.0f);
        db_app = sil_clampf(ctrl_out->db, 0.0f, 1.0f);
        dc_app = sil_clampf(ctrl_out->dc, 0.0f, 1.0f);
        en_app = ctrl_out->pwm_enable;
    }

    /* 2-level inverter average phase-to-neutral voltages in alpha-beta */
    float vdc = plant->override_vdc_en ? plant->override_vdc_v : plant->vdc_true_v;
    float van = da_app * vdc;
    float vbn = db_app * vdc;
    float vcn = dc_app * vdc;
    float v_neutral = (van + vbn + vcn) * 0.333333333f;
    float va = van - v_neutral;
    float vb = vbn - v_neutral;
    float vc = vcn - v_neutral;

    float v_alpha = (2.0f * va - vb - vc) * 0.333333333f;
    float v_beta  = (vb - vc) * SIL_INV_SQRT3;

    /* 4-substep RK4 integration of electromechanical ODEs over dt_pwm */
    float j_tot = sil_plant_effective_inertia(p);
    const int n_sub = 4;
    float h = dt_pwm / (float)n_sub;

    SilState4 x;
    x.id      = plant->id_true;
    x.iq      = plant->iq_true;
    x.theta_m = plant->theta_mech_true;
    x.omega_m = (p->load_mode == ODE_SIL_LOAD_DYNO_SPEED_LOCK)
                    ? p->omega_lock_rad_s
                    : plant->omega_mech_true;

    for (int sub = 0; sub < n_sub; ++sub) {
        SilState4 k1 = sil_deriv(plant, &x, v_alpha, v_beta, en_app, j_tot);

        SilState4 x2;
        x2.id      = x.id      + 0.5f * h * k1.id;
        x2.iq      = x.iq      + 0.5f * h * k1.iq;
        x2.theta_m = x.theta_m + 0.5f * h * k1.theta_m;
        x2.omega_m = x.omega_m + 0.5f * h * k1.omega_m;
        SilState4 k2 = sil_deriv(plant, &x2, v_alpha, v_beta, en_app, j_tot);

        SilState4 x3;
        x3.id      = x.id      + 0.5f * h * k2.id;
        x3.iq      = x.iq      + 0.5f * h * k2.iq;
        x3.theta_m = x.theta_m + 0.5f * h * k2.theta_m;
        x3.omega_m = x.omega_m + 0.5f * h * k2.omega_m;
        SilState4 k3 = sil_deriv(plant, &x3, v_alpha, v_beta, en_app, j_tot);

        SilState4 x4;
        x4.id      = x.id      + h * k3.id;
        x4.iq      = x.iq      + h * k3.iq;
        x4.theta_m = x.theta_m + h * k3.theta_m;
        x4.omega_m = x.omega_m + h * k3.omega_m;
        SilState4 k4 = sil_deriv(plant, &x4, v_alpha, v_beta, en_app, j_tot);

        float h6 = h / 6.0f;
        x.id      += h6 * (k1.id      + 2.0f * k2.id      + 2.0f * k3.id      + k4.id);
        x.iq      += h6 * (k1.iq      + 2.0f * k2.iq      + 2.0f * k3.iq      + k4.iq);
        x.theta_m += h6 * (k1.theta_m + 2.0f * k2.theta_m + 2.0f * k3.theta_m + k4.theta_m);
        x.omega_m += h6 * (k1.omega_m + 2.0f * k2.omega_m + 2.0f * k3.omega_m + k4.omega_m);
    }

    plant->id_true         = x.id;
    plant->iq_true         = x.iq;
    plant->theta_mech_true = sil_wrap_2pi(x.theta_m);
    plant->omega_mech_true = (p->load_mode == ODE_SIL_LOAD_DYNO_SPEED_LOCK)
                                 ? p->omega_lock_rad_s
                                 : x.omega_m;
    plant->theta_el_true   = sil_wrap_2pi(plant->theta_mech_true * (float)p->pole_pairs);
    plant->omega_el_true   = plant->omega_mech_true * (float)p->pole_pairs;

    /* Instantaneous true dq voltage, torque, phase currents, DC bus current */
    float s_el = sinf(plant->theta_el_true);
    float c_el = cosf(plant->theta_el_true);
    plant->vd_true = en_app ? ( v_alpha * c_el + v_beta * s_el) : 0.0f;
    plant->vq_true = en_app ? (-v_alpha * s_el + v_beta * c_el) : 0.0f;
    plant->torque_true_nm = 1.5f * (float)p->pole_pairs *
                            (p->psi_pm_wb * plant->iq_true +
                             (p->ld_h - p->lq_h) * plant->id_true * plant->iq_true);
    sil_update_phase_currents(plant);

    float p_el_w = 1.5f * (plant->vd_true * plant->id_true + plant->vq_true * plant->iq_true);
    plant->i_dc_a = (vdc > 1.0f) ? (p_el_w / vdc) : 0.0f;
    if (p->r_batt_ohm > 0.0f) {
        plant->vdc_true_v = sil_clampf(p->v_dc_nom_v - p->r_batt_ohm * plant->i_dc_a,
                                       50.0f, 1.5f * p->v_dc_nom_v);
    } else {
        plant->vdc_true_v = p->v_dc_nom_v;
    }

    plant->step_count++;
    plant->sim_time_s += (double)dt_pwm;

    /* 1 kHz vehicle longitudinal dynamics & thermal update (every f_pwm/1000 steps) */
    uint32_t sub_1khz = (uint32_t)(p->f_pwm_hz / 1000.0f + 0.5f);
    if (sub_1khz < 1u) {
        sub_1khz = 1u;
    }
    if ((plant->step_count % sub_1khz) == 0u) {
        sil_step_1khz_vehicle_and_thermal(plant, (float)sub_1khz * dt_pwm);
    }
}
