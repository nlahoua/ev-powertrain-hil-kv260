/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — 1 kHz Longitudinal Vehicle Dynamics, Battery & ACC PID (SIM-08, SIM-12, CTL-09)
 */
#ifndef DASH_VEHICLE_H
#define DASH_VEHICLE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Vehicle parameters (P1 default: 1600 kg, cw*A=0.6, c_rr=0.012, r_w=0.32, 9:1) */
    double mass_kg;
    double cd_a_m2;
    double c_rr;
    double wheel_radius_m;
    double gear_ratio;
    double drivetrain_eff;
    double air_density_kgm3;
    double gravity_ms2;

    /* Battery parameters (SIM-12) */
    double batt_capacity_ah;
    double batt_r_int_ohm;

    /* ACC PID parameters (CTL-09) */
    double acc_kp;
    double acc_ki;
    double acc_kd;
    double acc_d_tau_s;       /* Filtered derivative time constant [s] */
    double acc_min_gap_m;     /* Standstill gap d_0 [m] */
    double acc_headway_s;     /* Target time headway h_t [s] */
    double acc_set_speed_kmh; /* Cruise target speed [km/h] */
    double acc_a_min_ms2;     /* Max braking deceleration [m/s^2] */
    double acc_a_max_ms2;     /* Max acceleration [m/s^2] */

    /* 20 Hz Radar sensor model parameters */
    double radar_rate_hz;
    double radar_gap_sigma_m;
    double radar_vrel_sigma_ms;
} DashVehicleParams;

typedef struct {
    DashVehicleParams params;

    /* Longitudinal vehicle state */
    double sim_time_s;
    double v_ego_ms;
    double a_ego_ms2;
    double x_ego_m;
    double grade_pct;          /* Road grade [%] */
    double f_aero_n;
    double f_rr_n;
    double f_grade_n;
    double f_traction_n;
    double load_torque_nm;     /* Reflected motor shaft load torque [Nm] */
    double motor_omega_rads;   /* Motor mechanical angular speed [rad/s] */

    /* Battery state (SIM-12) */
    double soc;                /* [0.0 .. 1.0] */
    double v_ocv_v;
    double v_dc_v;
    double i_dc_a;             /* >0 discharging, <0 regenerative charging */
    double p_batt_kw;          /* >0 motoring, <0 regen */
    double e_regen_wh;         /* Cumulative recovered energy [Wh] */

    /* Lead vehicle & 20 Hz radar state (CTL-09) */
    double x_lead_m;
    double v_lead_ms;
    double gap_true_m;
    double radar_accum_s;
    double radar_gap_meas_m;
    double radar_vrel_meas_ms;
    uint64_t rng_state;

    /* ACC PID state & individually logged terms (CTL-09, VIS-07) */
    int    acc_enabled;
    double gap_target_m;
    double time_headway_s;
    double pid_err_prev;
    double pid_integrator;
    double pid_d_filt;
    double pid_p_term;
    double pid_i_term;
    double pid_d_term;
    double acc_accel_cmd_ms2;
    double acc_torque_cmd_nm;
} DashVehicleState;

void   dash_vehicle_params_p1_default(DashVehicleParams *p);
void   dash_vehicle_init(DashVehicleState *st, uint64_t seed);
double dash_battery_ocv_v(double soc);

/*
 * Advance vehicle + battery + 20 Hz radar + ACC PID by dt_s (typically 0.001 s = 1 kHz).
 *   motor_torque_nm: electromagnetic torque produced by IPMSM [Nm] (negative = regen braking)
 *   p_dc_elec_w:     electrical DC-link power [W] (negative during regenerative braking)
 *   lead_speed_ms:   lead vehicle speed [m/s] (< 0 to use built-in scenic lead profile)
 */
void   dash_vehicle_step(DashVehicleState *st,
                         double dt_s,
                         double motor_torque_nm,
                         double p_dc_elec_w,
                         double lead_speed_ms);

/* Convenience conversions */
float  dash_vehicle_speed_kmh(const DashVehicleState *st);
float  dash_vehicle_motor_rpm(const DashVehicleState *st);

#ifdef __cplusplus
}
#endif

#endif /* DASH_VEHICLE_H */
