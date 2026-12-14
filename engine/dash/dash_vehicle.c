/* SPDX-License-Identifier: MIT */
#include "dash_vehicle.h"

#include <math.h>
#include <string.h>

#define DASH_VEH_TWO_PI 6.28318530717958647692

static double clamp_d(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Deterministic xorshift64* PRNG for repeatable Gaussian radar noise */
static double rng_uniform01(uint64_t *state) {
    uint64_t x = *state;
    if (x == 0ULL) x = 0x9E3779B97F4A7C15ULL;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;
    return (double)((x * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}

static double rng_gaussian(uint64_t *state) {
    double u1 = rng_uniform01(state);
    double u2 = rng_uniform01(state);
    if (u1 < 1e-12) u1 = 1e-12;
    return sqrt(-2.0 * log(u1)) * cos(DASH_VEH_TWO_PI * u2);
}

/* Exact P1 Battery OCV(SOC) lookup table from sim/reference/configs/p1_default.json */
double dash_battery_ocv_v(double soc) {
    static const double OCV_TBL[11] = {
        319.3, 353.0, 365.7, 372.5, 377.8,
        383.2, 388.8, 394.5, 400.0, 412.5, 427.5
    };
    double s = clamp_d(soc, 0.0, 1.0) * 10.0;
    int idx = (int)s;
    double frac;
    if (idx >= 10) return OCV_TBL[10];
    frac = s - (double)idx;
    return OCV_TBL[idx] + frac * (OCV_TBL[idx + 1] - OCV_TBL[idx]);
}

void dash_vehicle_params_p1_default(DashVehicleParams *p) {
    if (!p) return;
    p->mass_kg             = 1600.0;
    p->cd_a_m2             = 0.6;
    p->c_rr                = 0.012;
    p->wheel_radius_m      = 0.32;
    p->gear_ratio          = 9.0;
    p->drivetrain_eff      = 0.97;
    p->air_density_kgm3    = 1.225;
    p->gravity_ms2         = 9.81;

    p->batt_capacity_ah    = 120.0;
    p->batt_r_int_ohm      = 0.045;

    p->acc_kp              = 0.32;   /* [m/s^2 per m] */
    p->acc_ki              = 0.035;  /* [m/s^2 per m*s] */
    p->acc_kd              = 0.85;   /* [m/s^2 per (m/s)] */
    p->acc_d_tau_s         = 0.15;   /* 1st-order derivative filter [s] */
    p->acc_min_gap_m       = 6.0;
    p->acc_headway_s       = 1.5;
    p->acc_set_speed_kmh   = 90.0;
    p->acc_a_min_ms2       = -4.5;
    p->acc_a_max_ms2       = 3.5;

    p->radar_rate_hz       = 20.0;
    p->radar_gap_sigma_m   = 0.15;
    p->radar_vrel_sigma_ms = 0.08;
}

void dash_vehicle_init(DashVehicleState *st, uint64_t seed) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    dash_vehicle_params_p1_default(&st->params);
    st->soc             = 0.80;
    st->v_ocv_v         = dash_battery_ocv_v(st->soc);
    st->v_dc_v          = st->v_ocv_v;
    st->x_ego_m         = 0.0;
    st->v_ego_ms        = 15.0;
    st->x_lead_m        = 35.0;
    st->v_lead_ms       = 18.0;
    st->gap_true_m      = 35.0;
    st->radar_gap_meas_m   = 35.0;
    st->radar_vrel_meas_ms = 3.0;
    st->acc_enabled     = 1;
    st->gap_target_m    = st->params.acc_min_gap_m + st->params.acc_headway_s * st->v_ego_ms;
    st->time_headway_s  = st->gap_true_m / fmax(st->v_ego_ms, 0.5);
    st->rng_state       = (seed != 0ULL) ? seed : 20261214ULL;
    st->motor_omega_rads = (st->v_ego_ms / st->params.wheel_radius_m) * st->params.gear_ratio;
}

void dash_vehicle_step(DashVehicleState *st,
                       double dt_s,
                       double motor_torque_nm,
                       double p_dc_elec_w,
                       double lead_speed_ms) {
    const DashVehicleParams *p;
    double slope_rad, cos_a, sin_a, v;
    double eff, f_trac, f_resist, a_ego;
    double radar_dt;

    if (!st || dt_s <= 0.0) return;
    p = &st->params;
    st->sim_time_s += dt_s;

    /* 1. Longitudinal Vehicle Resistances & Dynamics (SIM-08) */
    v = st->v_ego_ms;
    slope_rad = atan(st->grade_pct * 0.01);
    cos_a = cos(slope_rad);
    sin_a = sin(slope_rad);

    st->f_aero_n  = 0.5 * p->air_density_kgm3 * p->cd_a_m2 * v * fabs(v);
    st->f_rr_n    = p->c_rr * p->mass_kg * p->gravity_ms2 * cos_a * tanh(v / 0.25);
    st->f_grade_n = p->mass_kg * p->gravity_ms2 * sin_a;

    /* Drivetrain efficiency works symmetrically for motoring vs regenerative braking */
    eff = (motor_torque_nm >= 0.0) ? p->drivetrain_eff : (1.0 / fmax(p->drivetrain_eff, 0.1));
    f_trac = (motor_torque_nm * p->gear_ratio * eff) / fmax(p->wheel_radius_m, 0.05);
    st->f_traction_n = f_trac;

    f_resist = st->f_aero_n + st->f_rr_n + st->f_grade_n;
    a_ego = (f_trac - f_resist) / fmax(p->mass_kg, 100.0);
    st->a_ego_ms2 = a_ego;

    st->v_ego_ms += a_ego * dt_s;
    if (st->v_ego_ms < 0.0) {
        st->v_ego_ms = 0.0;
        if (st->a_ego_ms2 < 0.0) st->a_ego_ms2 = 0.0;
    }
    st->x_ego_m += st->v_ego_ms * dt_s;

    /* Motor mechanical speed and reflected load torque for HIL plant */
    st->motor_omega_rads = (st->v_ego_ms / fmax(p->wheel_radius_m, 0.05)) * p->gear_ratio;
    st->load_torque_nm   = (f_resist * p->wheel_radius_m) / (p->gear_ratio * fmax(p->drivetrain_eff, 0.1));

    /* 2. Battery OCV(SOC) - I*R_int & Regenerative Energy Recovery (SIM-12) */
    st->v_ocv_v = dash_battery_ocv_v(st->soc);
    {
        /* Solve V_dc * I_dc = P_dc where V_dc = V_ocv - I_dc * R_int */
        double r = p->batt_r_int_ohm;
        double disc = st->v_ocv_v * st->v_ocv_v - 4.0 * r * p_dc_elec_w;
        if (disc < 100.0) disc = 100.0;
        st->i_dc_a = (st->v_ocv_v - sqrt(disc)) / (2.0 * fmax(r, 1e-4));
        st->v_dc_v = clamp_d(st->v_ocv_v - st->i_dc_a * r, 150.0, 500.0);
        st->p_batt_kw = (st->v_dc_v * st->i_dc_a) * 1e-3;
        /* Update SOC: dSOC = -I_dc * dt / (Capacity_Ah * 3600) */
        st->soc = clamp_d(st->soc - (st->i_dc_a * dt_s) / (fmax(p->batt_capacity_ah, 1.0) * 3600.0),
                          0.05, 1.0);
        if (p_dc_elec_w < 0.0) {
            st->e_regen_wh += (-p_dc_elec_w * dt_s) / 3600.0;
        }
    }

    /* 3. Lead Vehicle Kinematics & 20 Hz Radar Model (CTL-09) */
    if (lead_speed_ms >= 0.0) {
        st->v_lead_ms = lead_speed_ms;
    } else {
        /* Smooth highway lead-vehicle speed oscillation (60..95 km/h) */
        st->v_lead_ms = 21.0 + 4.5 * sin(0.18 * st->sim_time_s) + 1.5 * cos(0.07 * st->sim_time_s);
        if (st->v_lead_ms < 5.0) st->v_lead_ms = 5.0;
    }
    st->x_lead_m += st->v_lead_ms * dt_s;
    st->gap_true_m = st->x_lead_m - st->x_ego_m;
    if (st->gap_true_m < 1.0) {
        st->gap_true_m = 1.0;
        st->x_lead_m = st->x_ego_m + 1.0;
    }

    radar_dt = 1.0 / fmax(p->radar_rate_hz, 1.0);
    st->radar_accum_s += dt_s;
    if (st->radar_accum_s >= radar_dt) {
        st->radar_accum_s -= radar_dt;
        st->radar_gap_meas_m   = fmax(0.5, st->gap_true_m + p->radar_gap_sigma_m * rng_gaussian(&st->rng_state));
        st->radar_vrel_meas_ms = (st->v_lead_ms - st->v_ego_ms) + p->radar_vrel_sigma_ms * rng_gaussian(&st->rng_state);
    }

    /* 4. ACC PID Controller with Filtered D-Term & Anti-Windup (CTL-09) */
    st->gap_target_m   = p->acc_min_gap_m + p->acc_headway_s * st->v_ego_ms;
    st->time_headway_s = st->gap_true_m / fmax(st->v_ego_ms, 0.5);

    if (st->acc_enabled) {
        double v_set_ms = p->acc_set_speed_kmh / 3.6;
        double err_d    = st->radar_gap_meas_m - st->gap_target_m;
        double raw_de   = (err_d - st->pid_err_prev) / dt_s;
        double alpha_d  = dt_s / (fmax(p->acc_d_tau_s, 0.01) + dt_s);
        double d_blend;
        double a_unsat_gap, a_cruise, a_unsat, a_sat;
        double f_req;

        /* Blend finite-difference derivative with direct radar relative velocity for smooth D-term */
        st->pid_d_filt += alpha_d * (0.5 * raw_de + 0.5 * st->radar_vrel_meas_ms - st->pid_d_filt);
        d_blend = st->pid_d_filt;
        st->pid_err_prev = err_d;

        st->pid_p_term = p->acc_kp * err_d;
        st->pid_d_term = p->acc_kd * d_blend;
        st->pid_i_term = st->pid_integrator;

        a_unsat_gap = st->pid_p_term + st->pid_i_term + st->pid_d_term;
        a_cruise    = 0.65 * (v_set_ms - st->v_ego_ms);

        /* Min-select between cruise speed regulation and gap-keeping controller */
        a_unsat = (a_unsat_gap < a_cruise) ? a_unsat_gap : a_cruise;
        a_sat   = clamp_d(a_unsat, p->acc_a_min_ms2, p->acc_a_max_ms2);

        /* Conditional integration + back-calculation anti-windup */
        if (a_unsat_gap <= a_cruise) {
            double i_next = st->pid_integrator + p->acc_ki * err_d * dt_s + 0.4 * (a_sat - a_unsat) * dt_s;
            st->pid_integrator = clamp_d(i_next, -2.5, 2.5);
        } else {
            /* Gentle bleed toward zero when in free-flow cruise */
            st->pid_integrator *= (1.0 - 0.5 * dt_s);
        }
        st->pid_i_term = st->pid_integrator;

        st->acc_accel_cmd_ms2 = a_sat;
        f_req = p->mass_kg * a_sat + f_resist;
        st->acc_torque_cmd_nm = clamp_d(
            (f_req * p->wheel_radius_m) / (p->gear_ratio * fmax(p->drivetrain_eff, 0.1)),
            -230.0, 235.0
        );
    } else {
        st->pid_p_term = 0.0;
        st->pid_i_term = 0.0;
        st->pid_d_term = 0.0;
        st->acc_accel_cmd_ms2 = 0.0;
        st->acc_torque_cmd_nm = 0.0;
    }
}

float dash_vehicle_speed_kmh(const DashVehicleState *st) {
    if (!st) return 0.0f;
    return (float)(st->v_ego_ms * 3.6);
}

float dash_vehicle_motor_rpm(const DashVehicleState *st) {
    if (!st) return 0.0f;
    return (float)(st->motor_omega_rads * (60.0 / DASH_VEH_TWO_PI));
}
