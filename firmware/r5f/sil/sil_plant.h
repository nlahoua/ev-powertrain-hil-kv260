/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — C99 Software-in-the-Loop (SIL) IPMSM + Inverter + Vehicle Plant
 *
 * Implements ARC-07 so the exact firmware/r5f/foc_core.c runs standalone on
 * host PC / Linux / KV260 without FPGA hardware:
 *   - 4-substep RK4 IPMSM electromagnetic model in true rotor dq frame
 *   - 2-level 3-phase inverter with configurable 1-sample PWM update latency
 *   - 12-bit ADC current/voltage quantization + 12-bit mechanical encoder
 *   - 1 kHz EV longitudinal vehicle dynamics (aero, rolling, grade, gearing)
 *     plus dyno-free and dyno-speed-lock modes for Bode & HFI verification
 *   - Simple 2-node thermal model + fault/temperature injection hooks
 */

#ifndef ODE_SIL_PLANT_H
#define ODE_SIL_PLANT_H

#include <stdint.h>
#include "foc_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ODE_SIL_LOAD_VEHICLE         = 0, /* EV longitudinal dynamics @ 1 kHz */
    ODE_SIL_LOAD_DYNO_FREE       = 1, /* Free rotor inertia + external load torque */
    ODE_SIL_LOAD_DYNO_SPEED_LOCK = 2  /* Constant shaft speed dynamometer */
} OdeSilLoadMode;

typedef struct {
    /* IPMSM plant parameters (true physical plant, initialized to P1 defaults) */
    uint32_t pole_pairs;
    float    rs_ohm;
    float    ld_h;
    float    lq_h;
    float    psi_pm_wb;
    float    v_dc_nom_v;
    float    r_batt_ohm;      /* Optional DC-link internal resistance [Ohm] */
    float    f_pwm_hz;        /* PWM carrier / FOC step rate [Hz] */
    uint8_t  pwm_update_delay;/* 1: realistic 1-sample PWM shadow register lag, 0: none */

    /* Mechanical & 1 kHz EV longitudinal vehicle parameters */
    OdeSilLoadMode load_mode;
    float    j_rotor_kgm2;    /* Motor rotor inertia [kg*m^2] */
    float    b_viscous_nms;   /* Shaft viscous friction [Nm/(rad/s)] */
    float    t_load_ext_nm;   /* External dyno load torque [Nm] */
    float    omega_lock_rad_s;/* Fixed shaft mechanical speed [rad/s] (SPEED_LOCK) */

    float    veh_mass_kg;     /* Vehicle mass [kg] (default: 1600) */
    float    wheel_radius_m;  /* Effective tire radius [m] (default: 0.33) */
    float    gear_ratio;      /* Single-speed reduction ratio (default: 9.0) */
    float    drivetrain_eff;  /* Mechanical drivetrain efficiency (default: 0.96) */
    float    rho_air_kgm3;    /* Air density [kg/m^3] (default: 1.225) */
    float    cd_a_m2;         /* Drag coeff * frontal area [m^2] (default: 0.65) */
    float    c_rr;            /* Rolling resistance coeff (default: 0.012) */
    float    road_grade_rad;  /* Road slope [rad] (default: 0.0) */

    /* 12-bit sensor model & noise */
    uint8_t  quantize_12bit_en; /* 1: apply 12-bit ADC & encoder quantization */
    uint8_t  sensor_noise_en;   /* 1: add deterministic low-level ADC noise */
    float    i_adc_fs_a;        /* Current ADC +/- full scale [A] (default: 500) */
    float    v_adc_fs_v;        /* Voltage ADC 0..full scale [V] (default: 600) */
    float    i_noise_sigma_a;   /* Phase current noise std-dev [A] (default: 0.15) */
    float    v_noise_sigma_v;   /* DC bus voltage noise std-dev [V] (default: 0.10) */

    /* Thermal defaults */
    float    t_coolant_init_c;
    float    t_winding_init_c;
    float    t_magnet_init_c;
} OdeSilPlantParams;

typedef struct {
    OdeSilPlantParams params;

    /* Ground-truth electromagnetic state (NEVER passed to foc_core_step!) */
    float id_true;
    float iq_true;
    float ia_true;
    float ib_true;
    float ic_true;
    float vd_true;
    float vq_true;
    float torque_true_nm;
    float vdc_true_v;
    float i_dc_a;

    /* Ground-truth mechanical & vehicle state */
    float theta_mech_true;   /* True mechanical rotor angle [rad, 0..2*pi) */
    float theta_el_true;     /* True electrical rotor angle [rad, 0..2*pi) */
    float omega_mech_true;   /* True mechanical speed [rad/s] */
    float omega_el_true;     /* True electrical speed [rad/s] */
    float veh_speed_mps;     /* Vehicle longitudinal speed [m/s] */
    float veh_dist_m;        /* Distance traveled [m] */
    float t_road_nm;         /* 1 kHz updated road load torque at motor shaft [Nm] */

    /* Thermal ground-truth state */
    float t_coolant_c;
    float t_winding_c;
    float t_mag_true_c;
    float t_mag_nn_est_c;

    /* Inverter shadow register for 1-sample PWM latency */
    float   pend_da, pend_db, pend_dc;
    uint8_t pend_pwm_en;

    /* Fault & test injection controls */
    uint8_t  inject_enc_invalid;
    uint32_t inject_fault_flags;
    uint8_t  override_t_mag_nn_en;
    float    override_t_mag_nn_c;
    uint8_t  override_vdc_en;
    float    override_vdc_v;

    /* Internal counters & deterministic PRNG state */
    uint32_t step_count;
    uint32_t prng_state;
    double   sim_time_s;
} OdeSilPlant;

/* Populate OdeSilPlantParams with P1 motor & EV vehicle defaults */
void sil_plant_params_default_p1(OdeSilPlantParams *params);

/* Compute total reflected inertia seen at motor shaft [kg*m^2] */
float sil_plant_effective_inertia(const OdeSilPlantParams *params);

/* Initialize SIL plant state (optional deterministic seed) */
void sil_plant_init(OdeSilPlant *plant, const OdeSilPlantParams *params, uint32_t seed);

/* Set initial true rotor mechanical angle & speed (useful for VAL-08 startup tests) */
void sil_plant_set_mech_state(OdeSilPlant *plant,
                              float        theta_mech_rad,
                              float        omega_mech_rad_s);

/* Produce CTL-01 compliant sensor readings (12-bit quantized + optional noise) */
void sil_plant_read_sensors(OdeSilPlant *plant, OdeFocSensors *sensors_out);

/* Advance physical plant by one PWM period (1/f_pwm_hz) using controller outputs */
void sil_plant_step(OdeSilPlant *plant, const OdeFocOutputs *ctrl_out);

#ifdef __cplusplus
}
#endif

#endif /* ODE_SIL_PLANT_H */
