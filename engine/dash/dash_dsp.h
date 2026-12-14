/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Real-Time Scientific DSP, Spectral Analysis, Bode H1 & float64 Validator
 * Requirements: VIS-02, VIS-03, VIS-04, VIS-05, VIS-08, VIS-09, VIS-13, VAL-01, VAL-05, CTL-07
 */
#ifndef DASH_DSP_H
#define DASH_DSP_H

#include <stdint.h>
#include "../../hardware/common/ode_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * P1 IPMSM Motor & Inverter Parameters (matches sim/reference/configs/p1_default.json)
 * ============================================================================ */
typedef struct {
    int    pole_pairs;
    double rs_20c_ohm;
    double alpha_cu_per_k;
    double ld_h;
    double lq_h;
    double psi_pm_20c_vs;
    double alpha_pm_per_k;
    double j_kgm2;
    double b_nms;
    double i_max_peak_a;
    double vdc_nom_v;
    double f_pwm_hz;
    double v_ce_sat_v;
    double r_ce_ohm;
    double e_sw_on_j;
    double e_sw_off_j;
    double sw_v_ref_v;
    double sw_i_ref_a;
    double kh_steinmetz;
    double ke_steinmetz;
    double n_max_rpm;
} DashMotorParams;

void dash_motor_params_p1_default(DashMotorParams *m);

/* ============================================================================
 * 4096-Point Radix-2 Hann FFT & Harmonic/Fault Marker Extractor (VIS-03)
 * ============================================================================ */
#define DASH_FFT_N            4096u
#define DASH_FFT_HALF         (DASH_FFT_N / 2u)
#define DASH_FFT_BINS         (DASH_FFT_HALF + 1u)
#define DASH_FFT_MAX_MARKERS  24u

typedef enum {
    DASH_MARK_FUNDAMENTAL = 0,
    DASH_MARK_6K_PM_1     = 1,
    DASH_MARK_6K_DQ       = 2,
    DASH_MARK_PWM_SB      = 3,
    DASH_MARK_FAULT_OPEN  = 4,
    DASH_MARK_FAULT_OFF   = 5,
    DASH_MARK_FAULT_GAIN  = 6
} DashMarkerKind;

typedef struct {
    float          freq_hz;
    float          mag_db;
    float          mag_lin;
    DashMarkerKind kind;
    char           label[16];
} DashFftMarker;

typedef struct {
    float  re[DASH_FFT_N];
    float  im[DASH_FFT_N];
    float  window[DASH_FFT_N];
    float  tw_cos[DASH_FFT_HALF];
    float  tw_sin[DASH_FFT_HALF];
    uint16_t bitrev[DASH_FFT_N];
    float  win_sum;

    /* One-sided spectrum (DC .. Nyquist) */
    float  mag_lin[DASH_FFT_BINS];
    float  mag_db[DASH_FFT_BINS];
    float  avg_pow[DASH_FFT_BINS];
    float  fs_hz;
    float  fund_hz;
    float  fund_amp;
    float  thd_pct;
    float  thd_db;
    float  dc_amp;
    uint32_t avg_frames;

    DashFftMarker markers[DASH_FFT_MAX_MARKERS];
    int           marker_count;
    int           fault_open_detected;
    int           fault_offset_detected;
    int           fault_gain_detected;
} DashFftCtx;

void dash_fft_init(DashFftCtx *ctx);
void dash_fft_reset_avg(DashFftCtx *ctx);

/*
 * Run 4096-point Hann-windowed FFT on real input signal x[0..DASH_FFT_N-1].
 *   fs_hz:        sampling rate [Hz]
 *   avg_alpha:    exponential averaging factor in (0, 1]; 1.0 = instantaneous (no avg),
 *                 <= 0.0 = linear cumulative average across frames
 *   expected_fe:  expected electrical fundamental frequency [Hz] (<= 0 for auto-detect)
 *   f_pwm_hz:     PWM carrier frequency [Hz] for sideband markers
 *   is_dq:        0 = phase current (ia: 6k+/-1, DC+even), 1 = dq current (iq: 6k, 1*fe, 2*fe)
 */
void dash_fft_compute(DashFftCtx *ctx,
                      const float *x,
                      float fs_hz,
                      float avg_alpha,
                      float expected_fe_hz,
                      float f_pwm_hz,
                      int is_dq);

/* ============================================================================
 * H1 Frequency Response & Coherence Estimator + 1.5*Ts Analytical Bode (VIS-04, VAL-05)
 * ============================================================================ */
#define DASH_BODE_N           512u
#define DASH_BODE_BINS        (DASH_BODE_N / 2u + 1u)

typedef struct {
    float  window[DASH_BODE_N];
    float  tw_cos[DASH_BODE_N / 2u];
    float  tw_sin[DASH_BODE_N / 2u];
    uint16_t bitrev[DASH_BODE_N];

    /* Welch cross-spectral accumulators */
    double suu[DASH_BODE_BINS];
    double syy[DASH_BODE_BINS];
    double syu_re[DASH_BODE_BINS];
    double syu_im[DASH_BODE_BINS];
    uint32_t segments;
    float  fs_hz;

    /* Estimated H1 closed-loop response */
    float  freq_hz[DASH_BODE_BINS];
    float  meas_mag_db[DASH_BODE_BINS];
    float  meas_phase_deg[DASH_BODE_BINS];
    float  coherence[DASH_BODE_BINS];

    /* Analytical 1.5*Ts (+ extra delay) closed-loop Bode */
    float  theo_mag_db[DASH_BODE_BINS];
    float  theo_phase_deg[DASH_BODE_BINS];

    /* Extracted loop stability metrics (VAL-05) */
    float  meas_fc_hz;
    float  meas_pm_deg;
    float  meas_bw3db_hz;
    float  theo_fc_hz;
    float  theo_pm_deg;
    float  theo_bw3db_hz;
} DashBodeCtx;

void dash_bode_init(DashBodeCtx *ctx);
void dash_bode_reset(DashBodeCtx *ctx);

/*
 * Accumulate Welch 50%-overlapping Hann blocks from excitation u[0..n-1] and response y[0..n-1],
 * then update H1(f), coherence gamma^2(f), and measured crossover/phase margin.
 */
void dash_bode_accumulate(DashBodeCtx *ctx,
                          const float *u,
                          const float *y,
                          int n_samples,
                          float fs_hz);

/*
 * Compute analytical current-loop closed-loop Bode T(jw) = Gol / (1 + Gol) with
 * Gol(jw) = (2*pi*bw_hz / (j*w)) * exp(-j*w*(1.5 + extra_delay_steps)/f_pwm_hz).
 */
void dash_bode_compute_theory(DashBodeCtx *ctx,
                              float fs_hz,
                              float bw_hz,
                              float f_pwm_hz,
                              int extra_delay_steps);

/* ============================================================================
 * Live float64 Trace Re-Simulator & VAL-01 Validator (VIS-09)
 * ============================================================================ */
#define DASH_VAL_MAX_SAMPLES  512u

typedef struct {
    int    count;
    float  t_ms[DASH_VAL_MAX_SAMPLES];
    float  id_pl[DASH_VAL_MAX_SAMPLES];
    float  iq_pl[DASH_VAL_MAX_SAMPLES];
    float  id_f64[DASH_VAL_MAX_SAMPLES];
    float  iq_f64[DASH_VAL_MAX_SAMPLES];
    float  res_id[DASH_VAL_MAX_SAMPLES];
    float  res_iq[DASH_VAL_MAX_SAMPLES];
    float  te_pl[DASH_VAL_MAX_SAMPLES];
    float  te_f64[DASH_VAL_MAX_SAMPLES];
    float  tol_band_a;      /* +/-1% full-scale VAL-01 band [A] */
    float  rms_err_a;
    float  max_err_a;
    float  max_err_pct;
    int    pass_val01;
} DashValResult;

void dash_f64_validate_dq(const DashMotorParams *m,
                          double dt_s,
                          const double *ud_v,
                          const double *uq_v,
                          const double *omega_e_rads,
                          double t_wnd_c,
                          double t_mag_c,
                          const double *id_pl,
                          const double *iq_pl,
                          int count,
                          DashValResult *out);

void dash_f64_validate_trace(const DashMotorParams *m,
                             const OdeTraceSample *samples,
                             int count,
                             double ud_v,
                             double uq_v,
                             double omega_e_rads,
                             double t_wnd_c,
                             DashValResult *out);

/* ============================================================================
 * Min/Max Per-Pixel-Column Decimator (VIS-13)
 * ============================================================================ */
void dash_decimate_minmax(const float *y,
                          int n_samples,
                          int n_cols,
                          float *out_min,
                          float *out_max,
                          int *out_cols);

/* ============================================================================
 * Analytical Motor Curves & Efficiency Map Generator (VIS-02, VIS-05, VIS-08)
 * ============================================================================ */
float dash_mtpa_id_for_iq(const DashMotorParams *m, float iq_a, float t_mag_c);
void  dash_voltage_ellipse_point(const DashMotorParams *m,
                                 float omega_e_rads,
                                 float vdc_v,
                                 float t_mag_c,
                                 float angle_rad,
                                 float *out_id,
                                 float *out_iq);
float dash_torque_hyperbola_iq(const DashMotorParams *m,
                               float te_nm,
                               float id_a,
                               float t_mag_c);
float dash_hfi_lockin_theory(float dtheta_rad);

/*
 * Generate Torque-Speed Efficiency Map (VIS-08):
 *   map_w x map_h grid over speed [0 .. m->n_max_rpm], torque [0 .. t_max_nm].
 *   out_eta_grid[row * map_w + col]: efficiency in [0, 1] (0 outside envelope).
 *   out_env_torque[col]: max continuous torque envelope [Nm] at speed bin col.
 *   out_rgba[(row * map_w + col) * 4]: color-blind-safe RGBA8888 heatmap texture.
 */
void dash_eff_map_generate(const DashMotorParams *m,
                           float vdc_v,
                           float t_wnd_c,
                           float t_mag_c,
                           int map_w,
                           int map_h,
                           float t_max_nm,
                           float *out_eta_grid,
                           float *out_env_torque,
                           uint8_t *out_rgba);

#ifdef __cplusplus
}
#endif

#endif /* DASH_DSP_H */
