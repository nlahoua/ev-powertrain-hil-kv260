/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Deterministic 20 kHz IPMSM Field-Oriented Control (FOC) Core
 *
 * Target: AMD Kria KV260 Cortex-R5F_0 (TCM-resident, hardware VFPv3-D16)
 *         and portable C99 host/aarch64 SIL harness.
 *
 * Design Guarantees (GEM-02, GEM-04, GEM-07, GEM-10, CTL-01..08, NN-08):
 *   - Pure ISO C99, zero dynamic memory allocation, zero stdio/printf.
 *   - Zero external libm dependency on Cortex-R5F (deterministic FP32 math +
 *     hardware vsqrt.f32) for < 10 us execution at 20 kHz inside ATCM/BTCM.
 *   - CTL-01: foc_core_step() consumes ONLY OdeFocSensors (phase currents,
 *     encoder angle/valid, DC-link voltage, coolant/winding temperatures,
 *     NN-estimated magnet temperature, hardware fault flags). It NEVER
 *     receives ground-truth rotor angle or ground-truth magnet temperature.
 *   - Amplitude-invariant Clarke transform:
 *       alpha = (2*ia - ib - ic) / 3  [= ia when ia + ib + ic == 0]
 *       beta  = (ib - ic) / sqrt(3)   [= (ia + 2*ib) / sqrt(3) when balanced]
 *     matching Te = 1.5 * p * (psi_pm * iq + (Ld - Lq) * id * iq).
 */

#ifndef ODE_FOC_CORE_H
#define ODE_FOC_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * Compile-time constants & fault bitmask definitions
 * -------------------------------------------------------------------------- */

#define ODE_FOC_MAX_DELAY_STEPS   8u
#define ODE_FOC_DELAY_BUF_LEN     (ODE_FOC_MAX_DELAY_STEPS + 1u)
#define ODE_FOC_MULTISINE_TONES   16u
#define ODE_FOC_HFI_COMB_MAX      32u

/* Fault flags (both hardware input and controller latched faults) */
#define ODE_FAULT_NONE             0u
#define ODE_FAULT_OVERCURRENT      (1u << 0)
#define ODE_FAULT_OVERVOLTAGE      (1u << 1)
#define ODE_FAULT_UNDERVOLTAGE     (1u << 2)
#define ODE_FAULT_OVERTEMP_WINDING (1u << 3)
#define ODE_FAULT_OVERTEMP_MAGNET  (1u << 4)
#define ODE_FAULT_ENCODER          (1u << 5)
#define ODE_FAULT_EXTERNAL_HW      (1u << 6)

/* --------------------------------------------------------------------------
 * Operating modes (CTL-05) & excitation modes (CTL-08)
 * -------------------------------------------------------------------------- */

typedef enum {
    ODE_MODE_SAFE_OFF     = 0, /* Gate drive disabled, integrators reset */
    ODE_MODE_TORQUE       = 1, /* Torque reference -> MTPA + FW -> dq PI */
    ODE_MODE_SPEED        = 2, /* Mechanical speed PI -> MTPA + FW -> dq PI */
    ODE_MODE_OPEN_LOOP_VF = 3  /* Scalar open-loop V/f spin-up mode */
} OdeFocMode;

typedef enum {
    ODE_EXCITE_OFF          = 0,
    ODE_EXCITE_CHIRP_LINEAR = 1,
    ODE_EXCITE_CHIRP_LOG    = 2,
    ODE_EXCITE_MULTISINE    = 3
} OdeExciteMode;

/* --------------------------------------------------------------------------
 * Motor & controller parameters (P1 defaults, live-recomputable via CTL-04)
 * -------------------------------------------------------------------------- */

typedef struct {
    /* IPMSM electromagnetic & electrical limits (P1 defaults) */
    uint32_t pole_pairs;       /* Pole pairs p (default: 4) */
    float    rs_ohm;           /* Stator phase resistance [Ohm] (default: 0.010) */
    float    ld_h;             /* d-axis inductance [H] (default: 0.0002) */
    float    lq_h;             /* q-axis inductance [H] (default: 0.0005) */
    float    psi_pm_wb;        /* PM flux linkage, peak amp-inv [Wb] (default: 0.070) */
    float    i_max_a;          /* Peak phase current limit [A] (default: 400.0) */
    float    v_dc_nom_v;       /* Nominal DC-link voltage [V] (default: 400.0) */
    float    f_pwm_hz;         /* PWM & FOC ISR frequency [Hz] (default: 20000.0) */

    /* Loop tuning parameters (CTL-04, CTL-07, DEM-05) */
    float    bw_i_hz;          /* Current loop bandwidth [Hz] (default: 1000.0) */
    float    bw_w_hz;          /* Speed loop bandwidth [Hz] (default: 15.0) */
    float    j_inertia_kgm2;   /* Equivalent shaft inertia for speed PI [kg*m^2] */
    float    v_max_margin;     /* Voltage ellipse margin vs Vdc/sqrt(3) (default: 0.982) */

    /* Thermal derating & protection limits (NN-08) */
    float    derate_start_c;   /* Magnet NN temp derating start [degC] (default: 140.0) */
    float    derate_max_c;     /* Magnet NN temp 20% floor [degC] (default: 160.0) */
    float    derate_min_frac;  /* Minimum torque fraction at derate_max_c (default: 0.20) */
    float    t_winding_trip_c; /* Winding overtemperature trip [degC] (default: 185.0) */
    float    t_magnet_trip_c;  /* Magnet overtemperature trip [degC] (default: 180.0) */
    float    i_trip_mult;      /* Software overcurrent trip multiple of i_max (default: 1.35) */
    float    v_dc_over_mult;   /* Overvoltage trip multiple of v_dc_nom (default: 1.25) */
    float    v_dc_under_mult;  /* Undervoltage trip multiple of v_dc_nom (default: 0.25) */

    /* Sensorless HFI + Active-Flux observer configuration (CTL-06, VIS-05) */
    float    hfi_freq_hz;          /* HF injection carrier frequency [Hz] (default: 1000.0) */
    float    hfi_voltage_v;        /* HF d-axis carrier amplitude [V] (default: 25.0) */
    float    hfi_lpf_hz;           /* 2nd-order demodulation LPF cutoff [Hz] (default: 120.0) */
    float    hfi_pll_bw_hz;        /* Unified sensorless PLL natural freq [Hz] (default: 35.0) */
    float    hfi_pll_zeta;         /* Unified sensorless PLL damping (default: 0.85) */
    float    af_gamma_rad_s;       /* Active-flux current-model correction gain [rad/s] */
    float    sensorless_blend_lo;  /* El. speed [rad/s] below which 100% HFI (~10% rated) */
    float    sensorless_blend_hi;  /* El. speed [rad/s] above which 100% Active-Flux */

    /* Open-loop V/f scalar control parameters (CTL-05) */
    float    vf_v_boost_v;         /* Low-speed stator IR boost [V] (default: 8.0) */
    float    vf_v_per_rad_s;       /* Volts per electrical rad/s (default: 0.072) */
} OdeFocParams;

/* --------------------------------------------------------------------------
 * CTL-01: Sensor-only input structure (NO ground-truth angle or magnet temp!)
 * -------------------------------------------------------------------------- */

typedef struct {
    float    ia;             /* Phase A current [A] */
    float    ib;             /* Phase B current [A] */
    float    ic;             /* Phase C current [A] */
    float    theta_enc_rad;  /* Encoder mechanical angle [rad, 0..2*pi) */
    uint8_t  enc_valid;      /* Non-zero if encoder signal is valid */
    float    vdc_v;          /* Measured DC-link voltage [V] */
    float    t_coolant_c;    /* Coolant temperature [degC] */
    float    t_winding_c;    /* Stator winding temperature [degC] */
    float    t_mag_nn_est_c; /* NN-estimated magnet temperature [degC] */
    uint32_t fault_flags;    /* External hardware/inverter fault bitmask */
} OdeFocSensors;

/* --------------------------------------------------------------------------
 * Control command & live-tunable switches (CTL-05, CTL-07)
 * -------------------------------------------------------------------------- */

typedef struct {
    OdeFocMode mode;                /* Operating mode */
    float      torque_ref_nm;       /* Torque command [Nm] (ODE_MODE_TORQUE) */
    float      omega_ref_rad_s;     /* Mechanical speed command [rad/s] (SPEED / VF) */
    uint8_t    enc_enabled;         /* 1: encoder angle, 0: sensorless HFI + AF */
    uint8_t    decoupling_enabled;  /* 1: cross-coupling feedforward ON, 0: OFF */
    uint8_t    sensorless_fallback; /* 1: bumpless fallback if enc_valid==0 */
    uint8_t    extra_delay_steps;   /* 0..8 extra PWM sample delay (Act 2 demo) */
} OdeFocCmd;

/* --------------------------------------------------------------------------
 * Excitation generator configuration (CTL-08: Chirp / Multisine on iq_ref)
 * -------------------------------------------------------------------------- */

typedef struct {
    OdeExciteMode mode;
    float         amplitude_a;  /* Peak/nominal current excitation amplitude [A] */
    float         f_start_hz;   /* Start frequency [Hz] */
    float         f_end_hz;     /* End frequency [Hz] */
    float         duration_s;   /* Sweep/window duration [s] */
    uint8_t       repeat;       /* 1: loop continuously, 0: single shot */
} OdeExciteCfg;

/* --------------------------------------------------------------------------
 * Step outputs & telemetry (VIS-05, VIS-06, CTL-02..08)
 * -------------------------------------------------------------------------- */

typedef struct {
    float    da;              /* Phase A SVPWM duty [0.0, 1.0] */
    float    db;              /* Phase B SVPWM duty [0.0, 1.0] */
    float    dc;              /* Phase C SVPWM duty [0.0, 1.0] */
    uint8_t  pwm_enable;      /* 1: inverter enabled, 0: safe-off */

    float    id_meas;         /* Measured d-axis current [A] */
    float    iq_meas;         /* Measured q-axis current [A] */
    float    id_ref;          /* Commanded d-axis current [A] */
    float    iq_ref;          /* Commanded q-axis current (incl. excitation) [A] */
    float    vd_cmd;          /* Commanded d-axis voltage [V] */
    float    vq_cmd;          /* Commanded q-axis voltage [V] */
    float    v_alpha;         /* Commanded alpha voltage (after delay) [V] */
    float    v_beta;          /* Commanded beta voltage (after delay) [V] */

    float    torque_est_nm;   /* Estimated electromagnetic torque [Nm] */
    float    torque_lim_nm;   /* Active torque limit after NN derating [Nm] */
    float    derate_factor;   /* NN thermal derating factor [0.2 .. 1.0] (VIS-06) */
    uint8_t  derating_active; /* 1 if t_mag_nn_est_c > derate_start_c (VIS-06) */
    uint8_t  fw_active;       /* 1 if voltage-ellipse field weakening is active */

    float    theta_est;       /* Sensorless estimated electrical angle [rad, 0..2*pi) */
    float    omega_est;       /* Sensorless estimated electrical speed [rad/s] */
    float    theta_ctrl;      /* Active electrical angle used by Park/InvPark [rad] */
    float    omega_mech_est;  /* Active mechanical speed estimate [rad/s] */
    float    hfi_carrier;     /* Injected HF carrier voltage [V] (VIS-05) */
    float    hfi_demod;       /* Demodulated HF error signal [A] (VIS-05) */
    float    hfi_blend;       /* 0.0 = pure HFI, 1.0 = pure Active-Flux */

    float    excite_signal;   /* Instantaneous iq excitation [A] (CTL-08) */
    float    excite_freq_hz;  /* Instantaneous excitation freq [Hz] (CTL-08) */
    uint8_t  excite_active;   /* 1 while excitation is active */

    uint32_t fault_latched;   /* Active latched fault bitmask */
    uint8_t  using_sensorless;/* 1 if control loop currently uses sensorless angle */
} OdeFocOutputs;

/* --------------------------------------------------------------------------
 * Precomputed controller gains (populated by foc_recompute_gains())
 * -------------------------------------------------------------------------- */

typedef struct {
    float dt_s;               /* 1.0 / f_pwm_hz */
    float kp_d;               /* 2*pi*bw_i*Ld */
    float ki_d;               /* 2*pi*bw_i*Rs */
    float kp_q;               /* 2*pi*bw_i*Lq */
    float ki_q;               /* 2*pi*bw_i*Rs */
    float kb_d_dt;            /* d-axis PI anti-windup tracking gain (ki_d/kp_d)*dt */
    float kb_q_dt;            /* q-axis PI anti-windup tracking gain (ki_q/kp_q)*dt */
    float kp_w;               /* Speed PI proportional gain [Nm / (rad/s)] */
    float ki_w;               /* Speed PI integral gain [Nm / rad] */
    float kb_w_dt;            /* Speed PI anti-windup back-calc factor * dt */
    float t_max_nom_nm;       /* Peak MTPA torque at i_max_a [Nm] */
    float hfi_dphi;           /* Carrier phase increment per ISR [rad] */
    float hfi_gain_a_per_rad; /* Nominal demod gain [A/rad] at full V_hf */
    float hfi_lpf_b0, hfi_lpf_b1, hfi_lpf_b2;
    float hfi_lpf_a1, hfi_lpf_a2;
    uint32_t hfi_half_period; /* Half-period samples for exact comb separation */
    float pll_kp;
    float pll_ki;
} OdeFocGains;

/* --------------------------------------------------------------------------
 * Complete FOC controller state (statically allocatable in BTCM, zero heap)
 * -------------------------------------------------------------------------- */

typedef struct {
    OdeFocParams params;
    OdeFocGains  gains;

    /* Current & speed PI integrators */
    float int_d;
    float int_q;
    float int_w;

    /* Encoder tracking PLL (mechanical rad & rad/s) */
    float   enc_theta_est;
    float   enc_omega_est;
    uint8_t enc_pll_init;

    /* Open-loop V/f angle & slew-rate ramped frequency (electrical rad, rad/s) */
    float vf_theta_el;
    float vf_omega_el;

    /* Sensorless HFI lock-in + half-period comb + 2nd-order LPF + Active-Flux + PI-PLL */
    float    hfi_phase;
    float    hfi_lpf_z1, hfi_lpf_z2; /* Direct Form II transposed LPF states */
    float    hfi_id_hist[ODE_FOC_HFI_COMB_MAX];
    float    hfi_iq_hist[ODE_FOC_HFI_COMB_MAX];
    uint32_t hfi_comb_idx;
    uint32_t hfi_comb_primed;
    /* Active-flux stator flux observer in alpha-beta */
    float af_psi_alpha;
    float af_psi_beta;
    float prev_v_alpha_1;
    float prev_v_beta_1;
    float prev_v_alpha_2;
    float prev_v_beta_2;
    /* Unified sensorless PI-PLL */
    float sl_theta_el;
    float sl_omega_el;
    float sl_pll_int;
    float sl_omega_filt;

    /* Extra dead-time delay ring buffer (CTL-07, 0..8 samples) */
    float    delay_da[ODE_FOC_DELAY_BUF_LEN];
    float    delay_db[ODE_FOC_DELAY_BUF_LEN];
    float    delay_dc[ODE_FOC_DELAY_BUF_LEN];
    float    delay_va[ODE_FOC_DELAY_BUF_LEN];
    float    delay_vb[ODE_FOC_DELAY_BUF_LEN];
    uint32_t delay_wr_idx;

    /* Synchronized excitation state (CTL-08) */
    OdeExciteCfg excite_cfg;
    uint32_t     excite_step;
    uint32_t     excite_total_steps;
    float        excite_phase;
    float        excite_curr_freq;
    float        excite_freq_mul;
    float        excite_ms_phase[ODE_FOC_MULTISINE_TONES];
    float        excite_ms_dphi[ODE_FOC_MULTISINE_TONES];
    float        excite_ms_scale;
    uint8_t      excite_running;

    /* Fault latch & sample counter */
    uint32_t fault_latched;
    uint32_t step_count;
} OdeFocState;

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */

/* Populate OdeFocParams with P1 defaults (4pp, Rs=10m, Ld=0.2m, Lq=0.5m, ...) */
void foc_params_default_p1(OdeFocParams *params);

/* Analytical PI + observer + MTPA peak torque gain recomputation (CTL-04, CTL-07) */
void foc_recompute_gains(OdeFocState *st);

/* Initialize full FOC state from parameters (zeroes integrators & observers) */
void foc_core_init(OdeFocState *st, const OdeFocParams *params);

/* Update parameters live and immediately recompute analytical gains (DEM-05) */
void foc_update_params(OdeFocState *st, const OdeFocParams *params);

/* Configure & arm synchronized Chirp or Multisine excitation on iq_ref (CTL-08) */
void foc_configure_excitation(OdeFocState *st, const OdeExciteCfg *cfg);

/* Clear latched faults (controller remains in SAFE_OFF until cmd.mode changes) */
void foc_clear_faults(OdeFocState *st);

/* Execute one deterministic 20 kHz FOC ISR step (CTL-01, CTL-02) */
void foc_core_step(OdeFocState         *st,
                   const OdeFocSensors *sensors,
                   const OdeFocCmd     *cmd,
                   OdeFocOutputs       *out);

/* --------------------------------------------------------------------------
 * Pure mathematical building blocks (exposed for unit testing & reuse)
 * -------------------------------------------------------------------------- */

/* Amplitude-invariant 3-phase Clarke transform */
void foc_clarke(float ia, float ib, float ic, float *alpha, float *beta);

/* Park transform (alpha, beta) -> (d, q) at electrical angle theta_el [rad] */
void foc_park(float alpha, float beta, float sin_t, float cos_t,
              float *d, float *q);

/* Inverse Park transform (d, q) -> (alpha, beta) */
void foc_inv_park(float d, float q, float sin_t, float cos_t,
                  float *alpha, float *beta);

/* Min-max zero-sequence SVPWM: (v_alpha, v_beta, vdc) -> (da, db, dc) in [0,1] */
void foc_svpwm(float v_alpha, float v_beta, float vdc,
               float *da, float *db, float *dc);

/* Fast deterministic FP32 sin/cos & sqrt (zero libm dependency on R5F) */
void  foc_sincosf(float rad, float *s_out, float *c_out);
float foc_sqrtf(float x);

/* Exact IPMSM MTPA + Voltage-Ellipse FW + Current Circle + MTPV (<= 6 iters) */
void foc_calc_mtpa_fw(const OdeFocParams *p,
                      float               torque_cmd_nm,
                      float               omega_el_rad_s,
                      float               vdc_v,
                      float              *id_ref_out,
                      float              *iq_ref_out,
                      uint8_t            *fw_active_out);

/* Analytical MTPA torque & corner electrical speed helper for verification */
float foc_calc_mtpa_max_torque(const OdeFocParams *p);
float foc_calc_fw_corner_omega_el(const OdeFocParams *p,
                                  float               torque_nm,
                                  float               vdc_v);

#ifdef __cplusplus
}
#endif

#endif /* ODE_FOC_CORE_H */
