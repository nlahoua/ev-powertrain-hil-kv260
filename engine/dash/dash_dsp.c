/* SPDX-License-Identifier: MIT */
#include "dash_dsp.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define DASH_PI  3.14159265358979323846
#define DASH_2PI 6.28318530717958647692

/* ============================================================================
 * P1 Default Motor & Inverter Parameters
 * ============================================================================ */
void dash_motor_params_p1_default(DashMotorParams *m) {
    if (!m) return;
    m->pole_pairs     = 4;
    m->rs_20c_ohm     = 0.010;
    m->alpha_cu_per_k = 0.00393;
    m->ld_h           = 0.0002;
    m->lq_h           = 0.0005;
    m->psi_pm_20c_vs  = 0.070;
    m->alpha_pm_per_k = -0.0012;
    m->j_kgm2         = 0.025;
    m->b_nms          = 0.0005;
    m->i_max_peak_a   = 400.0;
    m->vdc_nom_v      = 400.0;
    m->f_pwm_hz       = 20000.0;
    m->v_ce_sat_v     = 1.5;
    m->r_ce_ohm       = 0.002;
    m->e_sw_on_j      = 0.0015;
    m->e_sw_off_j     = 0.0010;
    m->sw_v_ref_v     = 400.0;
    m->sw_i_ref_a     = 300.0;
    m->kh_steinmetz   = 0.65;
    m->ke_steinmetz   = 0.0035;
    m->n_max_rpm      = 12000.0;
}

static double motor_rs(const DashMotorParams *m, double t_wnd_c) {
    return m->rs_20c_ohm * (1.0 + m->alpha_cu_per_k * (t_wnd_c - 20.0));
}

static double motor_psi(const DashMotorParams *m, double t_mag_c) {
    double psi = m->psi_pm_20c_vs * (1.0 + m->alpha_pm_per_k * (t_mag_c - 20.0));
    return (psi > 0.01) ? psi : 0.01;
}

/* ============================================================================
 * Generic In-Place Radix-2 Cooley-Tukey FFT Helper
 * ============================================================================ */
static void build_radix2_tables(uint32_t n,
                                float *window,
                                float *tw_cos,
                                float *tw_sin,
                                uint16_t *bitrev,
                                float *out_win_sum) {
    uint32_t log2n = 0u;
    uint32_t tmp = n;
    uint32_t i;
    double wsum = 0.0;

    while (tmp > 1u) {
        tmp >>= 1;
        ++log2n;
    }

    for (i = 0u; i < n; ++i) {
        uint32_t rev = 0u;
        uint32_t b;
        double w = 0.5 * (1.0 - cos(DASH_2PI * (double)i / (double)(n - 1u)));
        window[i] = (float)w;
        wsum += w;
        for (b = 0u; b < log2n; ++b) {
            rev = (rev << 1) | ((i >> b) & 1u);
        }
        bitrev[i] = (uint16_t)rev;
    }

    for (i = 0u; i < n / 2u; ++i) {
        double ang = -DASH_2PI * (double)i / (double)n;
        tw_cos[i] = (float)cos(ang);
        tw_sin[i] = (float)sin(ang);
    }

    if (out_win_sum) *out_win_sum = (float)wsum;
}

static void fft_radix2_inplace(uint32_t n,
                               float *re,
                               float *im,
                               const float *tw_cos,
                               const float *tw_sin,
                               const uint16_t *bitrev) {
    uint32_t i, len;

    for (i = 0u; i < n; ++i) {
        uint32_t j = (uint32_t)bitrev[i];
        if (i < j) {
            float tr = re[i];
            float ti = im[i];
            re[i] = re[j];
            im[i] = im[j];
            re[j] = tr;
            im[j] = ti;
        }
    }

    for (len = 2u; len <= n; len <<= 1) {
        uint32_t half = len >> 1;
        uint32_t step = n / len;
        uint32_t base;
        for (base = 0u; base < n; base += len) {
            uint32_t k;
            for (k = 0u; k < half; ++k) {
                uint32_t tw_idx = k * step;
                float wr = tw_cos[tw_idx];
                float wi = tw_sin[tw_idx];
                uint32_t idx0 = base + k;
                uint32_t idx1 = idx0 + half;
                float xr = re[idx1];
                float xi = im[idx1];
                float tr = wr * xr - wi * xi;
                float ti = wr * xi + wi * xr;
                re[idx1] = re[idx0] - tr;
                im[idx1] = im[idx0] - ti;
                re[idx0] = re[idx0] + tr;
                im[idx0] = im[idx0] + ti;
            }
        }
    }
}

/* ============================================================================
 * 4096-Point Hann FFT & Harmonic/Fault Marker Extractor (VIS-03)
 * ============================================================================ */
void dash_fft_init(DashFftCtx *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    build_radix2_tables(DASH_FFT_N, ctx->window, ctx->tw_cos, ctx->tw_sin,
                        ctx->bitrev, &ctx->win_sum);
}

void dash_fft_reset_avg(DashFftCtx *ctx) {
    if (!ctx) return;
    memset(ctx->avg_pow, 0, sizeof(ctx->avg_pow));
    ctx->avg_frames = 0u;
}

static float fft_peak_around_hz(const DashFftCtx *ctx, float target_hz, int half_span_bins, float *out_peak_hz) {
    float df;
    int center, lo, hi, k, best_k;
    float best_val = -1.0f;

    if (ctx->fs_hz <= 0.0f || target_hz < 0.0f || target_hz >= 0.5f * ctx->fs_hz) {
        if (out_peak_hz) *out_peak_hz = target_hz;
        return 0.0f;
    }

    df = ctx->fs_hz / (float)DASH_FFT_N;
    center = (int)(target_hz / df + 0.5f);
    lo = center - half_span_bins;
    hi = center + half_span_bins;
    if (lo < 0) lo = 0;
    if (hi >= (int)DASH_FFT_BINS) hi = (int)DASH_FFT_BINS - 1;

    best_k = lo;
    for (k = lo; k <= hi; ++k) {
        if (ctx->mag_lin[k] > best_val) {
            best_val = ctx->mag_lin[k];
            best_k = k;
        }
    }

    if (out_peak_hz) {
        /* Parabolic interpolation on log magnitude for sub-bin accuracy */
        float frac = 0.0f;
        if (best_k > 0 && best_k < (int)DASH_FFT_BINS - 1) {
            float a = ctx->mag_db[best_k - 1];
            float b = ctx->mag_db[best_k];
            float c = ctx->mag_db[best_k + 1];
            float den = a - 2.0f * b + c;
            if (fabsf(den) > 1e-6f) {
                frac = 0.5f * (a - c) / den;
                if (frac < -0.5f) frac = -0.5f;
                if (frac >  0.5f) frac =  0.5f;
            }
        }
        *out_peak_hz = ((float)best_k + frac) * df;
        /* Compensate Hann window scalloping loss: W_hann(frac) = sinc(frac) / (1 - frac^2) */
        if (fabsf(frac) > 1e-3f && best_val > 0.0f) {
            float pf = (float)DASH_PI * frac;
            float w_scallop = (sinf(pf) / pf) / (1.0f - frac * frac);
            if (w_scallop > 0.5f) {
                best_val /= w_scallop;
            }
        }
    }
    return (best_val > 0.0f) ? best_val : 0.0f;
}

/* Integrated lobe energy around a frequency (compensates Hann window ENBW = 1.5 bins) */
static double fft_lobe_amp_sq(const DashFftCtx *ctx, float target_hz) {
    float df = ctx->fs_hz / (float)DASH_FFT_N;
    int center = (int)(target_hz / df + 0.5f);
    int k, lo, hi;
    double sum_sq = 0.0;
    if (center <= 0 || center >= (int)DASH_FFT_BINS) return 0.0;
    lo = (center - 2 > 1) ? (center - 2) : 1;
    hi = (center + 2 < (int)DASH_FFT_BINS - 1) ? (center + 2) : ((int)DASH_FFT_BINS - 1);
    for (k = lo; k <= hi; ++k) {
        double a = (double)ctx->mag_lin[k];
        sum_sq += a * a;
    }
    /* Divide by Hann ENBW (1.5) to recover exact sinusoidal squared peak amplitude */
    return sum_sq / 1.5;
}

static void add_marker(DashFftCtx *ctx, float freq_hz, float mag_lin, DashMarkerKind kind, const char *label) {
    DashFftMarker *mk;
    if (ctx->marker_count >= (int)DASH_FFT_MAX_MARKERS) return;
    if (freq_hz < 0.0f || freq_hz >= 0.495f * ctx->fs_hz) return;
    mk = &ctx->markers[ctx->marker_count++];
    mk->freq_hz = freq_hz;
    mk->mag_lin = mag_lin;
    mk->mag_db  = 20.0f * log10f((mag_lin > 1e-6f) ? mag_lin : 1e-6f);
    mk->kind    = kind;
    snprintf(mk->label, sizeof(mk->label), "%s", label);
}

void dash_fft_compute(DashFftCtx *ctx,
                      const float *x,
                      float fs_hz,
                      float avg_alpha,
                      float expected_fe_hz,
                      float f_pwm_hz,
                      int is_dq) {
    uint32_t i;
    float df;
    float inv_wsum;
    float best_fe_hz = 0.0f;
    float best_fe_amp = 0.0f;
    double fund_p = 0.0;
    double harm_p = 0.0;
    int h;

    if (!ctx || !x || fs_hz <= 0.0f) return;
    ctx->fs_hz = fs_hz;
    df = fs_hz / (float)DASH_FFT_N;
    inv_wsum = (ctx->win_sum > 1e-6f) ? (1.0f / ctx->win_sum) : (2.0f / (float)DASH_FFT_N);

    for (i = 0u; i < DASH_FFT_N; ++i) {
        ctx->re[i] = x[i] * ctx->window[i];
        ctx->im[i] = 0.0f;
    }

    fft_radix2_inplace(DASH_FFT_N, ctx->re, ctx->im, ctx->tw_cos, ctx->tw_sin, ctx->bitrev);

    ++ctx->avg_frames;
    for (i = 0u; i < DASH_FFT_BINS; ++i) {
        float scale = (i == 0u || i == DASH_FFT_HALF) ? inv_wsum : (2.0f * inv_wsum);
        float mag = hypotf(ctx->re[i], ctx->im[i]) * scale;
        float p = mag * mag;

        if (ctx->avg_frames == 1u || avg_alpha >= 0.999f) {
            ctx->avg_pow[i] = p;
        } else if (avg_alpha > 0.0f) {
            ctx->avg_pow[i] = avg_alpha * p + (1.0f - avg_alpha) * ctx->avg_pow[i];
        } else {
            float w = 1.0f / (float)ctx->avg_frames;
            ctx->avg_pow[i] = w * p + (1.0f - w) * ctx->avg_pow[i];
        }

        ctx->mag_lin[i] = sqrtf((ctx->avg_pow[i] > 0.0f) ? ctx->avg_pow[i] : 0.0f);
        ctx->mag_db[i]  = 20.0f * log10f((ctx->mag_lin[i] > 1e-6f) ? ctx->mag_lin[i] : 1e-6f);
    }

    ctx->dc_amp = ctx->mag_lin[0];

    /* Fundamental frequency detection */
    if (expected_fe_hz > df * 1.5f && expected_fe_hz < 0.45f * fs_hz) {
        best_fe_amp = fft_peak_around_hz(ctx, expected_fe_hz, 3, &best_fe_hz);
    } else {
        uint32_t best_k = 2u;
        float max_a = 0.0f;
        for (i = 2u; i < DASH_FFT_BINS - 1u; ++i) {
            if (ctx->mag_lin[i] > max_a) {
                max_a = ctx->mag_lin[i];
                best_k = i;
            }
        }
        best_fe_amp = fft_peak_around_hz(ctx, (float)best_k * df, 1, &best_fe_hz);
    }

    ctx->fund_hz  = best_fe_hz;
    ctx->fund_amp = best_fe_amp;

    /* THD calculation over harmonics 2..25 */
    if (!is_dq && best_fe_hz > df * 2.0f && best_fe_amp > 1e-4f) {
        fund_p = fft_lobe_amp_sq(ctx, best_fe_hz);
        for (h = 2; h <= 25; ++h) {
            float fh = best_fe_hz * (float)h;
            if (fh >= 0.48f * fs_hz) break;
            harm_p += fft_lobe_amp_sq(ctx, fh);
        }
        if (fund_p > 1e-12) {
            double ratio = sqrt(harm_p / fund_p);
            ctx->thd_pct = (float)(ratio * 100.0);
            ctx->thd_db  = (float)(20.0 * log10((ratio > 1e-6) ? ratio : 1e-6));
        } else {
            ctx->thd_pct = 0.0f;
            ctx->thd_db  = -120.0f;
        }
    } else {
        ctx->thd_pct = 0.0f;
        ctx->thd_db  = -120.0f;
    }

    /* Extract harmonic & fault-fingerprint markers (VIS-03, Act 4 & Act 5) */
    ctx->marker_count = 0;
    ctx->fault_open_detected = 0;
    ctx->fault_offset_detected = 0;
    ctx->fault_gain_detected = 0;

    if (best_fe_hz > df * 1.5f) {
        if (!is_dq) {
            static const int HARMS_6KPM1[6] = { 5, 7, 11, 13, 17, 19 };
            int idx;
            float pk_hz = 0.0f;
            float amp;
            float amp_2fe;
            char lbl[16];

            add_marker(ctx, best_fe_hz, best_fe_amp, DASH_MARK_FUNDAMENTAL, "1fe");

            for (idx = 0; idx < 6; ++idx) {
                int mult = HARMS_6KPM1[idx];
                float target = best_fe_hz * (float)mult;
                if (target >= 0.49f * fs_hz) break;
                amp = fft_peak_around_hz(ctx, target, 2, &pk_hz);
                snprintf(lbl, sizeof(lbl), "%dfe", mult);
                add_marker(ctx, target, amp, DASH_MARK_6K_PM_1, lbl);
            }

            /* PWM carrier & sidebands */
            if (f_pwm_hz > 0.0f && f_pwm_hz < 0.49f * fs_hz) {
                amp = fft_peak_around_hz(ctx, f_pwm_hz, 2, &pk_hz);
                add_marker(ctx, f_pwm_hz, amp, DASH_MARK_PWM_SB, "fPWM");
                if (f_pwm_hz - 2.0f * best_fe_hz > 0.0f) {
                    amp = fft_peak_around_hz(ctx, f_pwm_hz - 2.0f * best_fe_hz, 2, &pk_hz);
                    add_marker(ctx, f_pwm_hz - 2.0f * best_fe_hz, amp, DASH_MARK_PWM_SB, "PWM-2fe");
                }
                if (f_pwm_hz + 2.0f * best_fe_hz < 0.49f * fs_hz) {
                    amp = fft_peak_around_hz(ctx, f_pwm_hz + 2.0f * best_fe_hz, 2, &pk_hz);
                    add_marker(ctx, f_pwm_hz + 2.0f * best_fe_hz, amp, DASH_MARK_PWM_SB, "PWM+2fe");
                }
            }

            /* Open-switch fault fingerprint: DC + even harmonics (2*fe, 4*fe) */
            amp_2fe = fft_peak_around_hz(ctx, 2.0f * best_fe_hz, 2, &pk_hz);
            if (best_fe_amp > 1.0f && (ctx->dc_amp > 0.04f * best_fe_amp || amp_2fe > 0.04f * best_fe_amp)) {
                ctx->fault_open_detected = 1;
                add_marker(ctx, 0.0f, ctx->dc_amp, DASH_MARK_FAULT_OPEN, "DC(SW)");
                add_marker(ctx, 2.0f * best_fe_hz, amp_2fe, DASH_MARK_FAULT_OPEN, "2fe(SW)");
                if (4.0f * best_fe_hz < 0.49f * fs_hz) {
                    amp = fft_peak_around_hz(ctx, 4.0f * best_fe_hz, 2, &pk_hz);
                    add_marker(ctx, 4.0f * best_fe_hz, amp, DASH_MARK_FAULT_OPEN, "4fe(SW)");
                }
            }
        } else {
            /* dq-frame spectrum: 6k ripple + 1*fe offset fault + 2*fe gain error fault */
            static const int HARMS_6K[3] = { 6, 12, 18 };
            int idx;
            float pk_hz = 0.0f;
            float amp_1fe = fft_peak_around_hz(ctx, best_fe_hz, 2, &pk_hz);
            float amp_2fe = fft_peak_around_hz(ctx, 2.0f * best_fe_hz, 2, &pk_hz);
            float ref_dc = (ctx->dc_amp > 5.0f) ? ctx->dc_amp : 20.0f;

            if (amp_1fe > 0.015f * ref_dc) {
                ctx->fault_offset_detected = 1;
            }
            add_marker(ctx, best_fe_hz, amp_1fe, DASH_MARK_FAULT_OFF, "1fe(OFF)");

            if (amp_2fe > 0.015f * ref_dc) {
                ctx->fault_gain_detected = 1;
            }
            add_marker(ctx, 2.0f * best_fe_hz, amp_2fe, DASH_MARK_FAULT_GAIN, "2fe(GAIN)");

            for (idx = 0; idx < 3; ++idx) {
                int mult = HARMS_6K[idx];
                float target = best_fe_hz * (float)mult;
                float amp;
                char lbl[16];
                if (target >= 0.49f * fs_hz) break;
                amp = fft_peak_around_hz(ctx, target, 2, &pk_hz);
                snprintf(lbl, sizeof(lbl), "%dfe", mult);
                add_marker(ctx, target, amp, DASH_MARK_6K_DQ, lbl);
            }
        }
    }
}

/* ============================================================================
 * H1 Frequency Response & Coherence Estimator + 1.5*Ts Theory (VIS-04, VAL-05)
 * ============================================================================ */
void dash_bode_init(DashBodeCtx *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    build_radix2_tables(DASH_BODE_N, ctx->window, ctx->tw_cos, ctx->tw_sin,
                        ctx->bitrev, NULL);
}

void dash_bode_reset(DashBodeCtx *ctx) {
    if (!ctx) return;
    memset(ctx->suu, 0, sizeof(ctx->suu));
    memset(ctx->syy, 0, sizeof(ctx->syy));
    memset(ctx->syu_re, 0, sizeof(ctx->syu_re));
    memset(ctx->syu_im, 0, sizeof(ctx->syu_im));
    ctx->segments = 0u;
    ctx->meas_fc_hz = 0.0f;
    ctx->meas_pm_deg = 0.0f;
    ctx->meas_bw3db_hz = 0.0f;
}

static float wrap_phase_deg(float deg) {
    while (deg > 45.0f)  deg -= 360.0f;
    while (deg <= -315.0f) deg += 360.0f;
    return deg;
}

void dash_bode_accumulate(DashBodeCtx *ctx,
                          const float *u,
                          const float *y,
                          int n_samples,
                          float fs_hz) {
    float u_re[DASH_BODE_N];
    float u_im[DASH_BODE_N];
    float y_re[DASH_BODE_N];
    float y_im[DASH_BODE_N];
    int hop = (int)(DASH_BODE_N / 2u);
    int offset;
    uint32_t k;
    float df;
    int found_bw = 0;
    int found_fc = 0;
    float prev_ol_mag_db = 100.0f;
    float prev_f = 0.0f;
    float prev_ol_ph = -90.0f;

    if (!ctx || !u || !y || n_samples < (int)DASH_BODE_N || fs_hz <= 0.0f) return;
    ctx->fs_hz = fs_hz;
    df = fs_hz / (float)DASH_BODE_N;

    for (offset = 0; offset + (int)DASH_BODE_N <= n_samples; offset += hop) {
        for (k = 0u; k < DASH_BODE_N; ++k) {
            float w = ctx->window[k];
            u_re[k] = u[offset + (int)k] * w;
            u_im[k] = 0.0f;
            y_re[k] = y[offset + (int)k] * w;
            y_im[k] = 0.0f;
        }
        fft_radix2_inplace(DASH_BODE_N, u_re, u_im, ctx->tw_cos, ctx->tw_sin, ctx->bitrev);
        fft_radix2_inplace(DASH_BODE_N, y_re, y_im, ctx->tw_cos, ctx->tw_sin, ctx->bitrev);

        for (k = 0u; k < DASH_BODE_BINS; ++k) {
            double ur = (double)u_re[k];
            double ui = (double)u_im[k];
            double yr = (double)y_re[k];
            double yi = (double)y_im[k];
            ctx->suu[k]    += ur * ur + ui * ui;
            ctx->syy[k]    += yr * yr + yi * yi;
            /* S_yu = Y * conj(U) */
            ctx->syu_re[k] += yr * ur + yi * ui;
            ctx->syu_im[k] += yi * ur - yr * ui;
        }
        ++ctx->segments;
    }

    ctx->meas_bw3db_hz = 0.0f;
    ctx->meas_fc_hz = 0.0f;
    ctx->meas_pm_deg = 0.0f;

    for (k = 0u; k < DASH_BODE_BINS; ++k) {
        double suu = ctx->suu[k];
        double syy = ctx->syy[k];
        double re  = ctx->syu_re[k];
        double im  = ctx->syu_im[k];
        double h_re = (suu > 1e-18) ? (re / suu) : 0.0;
        double h_im = (suu > 1e-18) ? (im / suu) : 0.0;
        double h_mag = hypot(h_re, h_im);
        double coh_den = suu * syy;
        double coh = (coh_den > 1e-24) ? ((re * re + im * im) / coh_den) : 0.0;

        if (coh < 0.0) coh = 0.0;
        if (coh > 1.0) coh = 1.0;

        ctx->freq_hz[k] = (float)k * df;
        ctx->meas_mag_db[k] = (float)(20.0 * log10((h_mag > 1e-6) ? h_mag : 1e-6));
        ctx->meas_phase_deg[k] = wrap_phase_deg((float)(atan2(h_im, h_re) * (180.0 / DASH_PI)));
        ctx->coherence[k] = (float)coh;

        /* Extract -3 dB closed-loop bandwidth and open-loop crossover (G_ol = T / (1 - T)) */
        if (k >= 1u && coh >= 0.5) {
            if (!found_bw && ctx->meas_mag_db[k] <= -3.0f && k > 1u && ctx->meas_mag_db[k - 1u] > -3.0f) {
                float m0 = ctx->meas_mag_db[k - 1u];
                float m1 = ctx->meas_mag_db[k];
                float frac = (-3.0f - m0) / ((m1 - m0) != 0.0f ? (m1 - m0) : -1.0f);
                ctx->meas_bw3db_hz = ctx->freq_hz[k - 1u] + frac * df;
                found_bw = 1;
            }

            /* Infer open-loop G_ol = H1 / (1 - H1) */
            {
                double dr = 1.0 - h_re;
                double di = -h_im;
                double d2 = dr * dr + di * di;
                if (d2 > 1e-9) {
                    double ol_re = (h_re * dr + h_im * di) / d2;
                    double ol_im = (h_im * dr - h_re * di) / d2;
                    float ol_mag_db = (float)(20.0 * log10(fmax(hypot(ol_re, ol_im), 1e-6)));
                    float ol_ph_deg = (float)(atan2(ol_im, ol_re) * (180.0 / DASH_PI));
                    if (ol_ph_deg > 0.0f) ol_ph_deg -= 360.0f;

                    if (!found_fc && prev_f > 0.0f && prev_ol_mag_db >= 0.0f && ol_mag_db < 0.0f) {
                        float frac = (0.0f - prev_ol_mag_db) / (ol_mag_db - prev_ol_mag_db);
                        float fc = prev_f + frac * (ctx->freq_hz[k] - prev_f);
                        float ph_at_fc = prev_ol_ph + frac * (ol_ph_deg - prev_ol_ph);
                        ctx->meas_fc_hz = fc;
                        ctx->meas_pm_deg = 180.0f + ph_at_fc;
                        found_fc = 1;
                    }
                    prev_ol_mag_db = ol_mag_db;
                    prev_ol_ph = ol_ph_deg;
                    prev_f = ctx->freq_hz[k];
                }
            }
        }
    }
}

void dash_bode_compute_theory(DashBodeCtx *ctx,
                              float fs_hz,
                              float bw_hz,
                              float f_pwm_hz,
                              int extra_delay_steps) {
    uint32_t k;
    double df;
    double w_bw;
    double ts;
    double tau_d;
    int found_bw = 0;

    if (!ctx || fs_hz <= 0.0f || bw_hz <= 0.0f || f_pwm_hz <= 0.0f) return;
    if (extra_delay_steps < 0) extra_delay_steps = 0;

    ctx->fs_hz = fs_hz;
    df = (double)fs_hz / (double)DASH_BODE_N;
    w_bw = DASH_2PI * (double)bw_hz;
    ts = 1.0 / (double)f_pwm_hz;
    tau_d = (1.5 + (double)extra_delay_steps) * ts;

    /* For G_ol(jw) = (w_bw / jw) * exp(-j*w*tau_d), |G_ol| = 1 exactly at w_c = w_bw */
    ctx->theo_fc_hz = bw_hz;
    ctx->theo_pm_deg = (float)(90.0 - (w_bw * tau_d) * (180.0 / DASH_PI));
    ctx->theo_bw3db_hz = bw_hz;

    ctx->freq_hz[0] = 0.0f;
    ctx->theo_mag_db[0] = 0.0f;
    ctx->theo_phase_deg[0] = 0.0f;

    for (k = 1u; k < DASH_BODE_BINS; ++k) {
        double f = (double)k * df;
        double w = DASH_2PI * f;
        double mag_ol = w_bw / w;
        double ph_ol = -0.5 * DASH_PI - w * tau_d;
        double ol_re = mag_ol * cos(ph_ol);
        double ol_im = mag_ol * sin(ph_ol);
        double den_re = 1.0 + ol_re;
        double den_im = ol_im;
        double den2 = den_re * den_re + den_im * den_im;
        double cl_re = (den2 > 1e-18) ? ((ol_re * den_re + ol_im * den_im) / den2) : 0.0;
        double cl_im = (den2 > 1e-18) ? ((ol_im * den_re - ol_re * den_im) / den2) : 0.0;
        double cl_mag = hypot(cl_re, cl_im);
        float mag_db = (float)(20.0 * log10((cl_mag > 1e-6) ? cl_mag : 1e-6));
        float ph_deg = wrap_phase_deg((float)(atan2(cl_im, cl_re) * (180.0 / DASH_PI)));

        ctx->freq_hz[k] = (float)f;
        ctx->theo_mag_db[k] = mag_db;
        ctx->theo_phase_deg[k] = ph_deg;

        if (!found_bw && k > 1u && mag_db <= -3.0f && ctx->theo_mag_db[k - 1u] > -3.0f) {
            float m0 = ctx->theo_mag_db[k - 1u];
            float frac = (-3.0f - m0) / (mag_db - m0);
            ctx->theo_bw3db_hz = (float)((double)(k - 1u) * df + (double)frac * df);
            found_bw = 1;
        }
    }
}

/* ============================================================================
 * Live float64 Trace Re-Simulator & VAL-01 Validator (VIS-09)
 * ============================================================================ */
static void ipmsm_dq_rhs(const DashMotorParams *m,
                         double rs,
                         double psi_pm,
                         double ud,
                         double uq,
                         double we,
                         double id,
                         double iq,
                         double *did_dt,
                         double *diq_dt) {
    *did_dt = (ud - rs * id + we * m->lq_h * iq) / m->ld_h;
    *diq_dt = (uq - rs * iq - we * (m->ld_h * id + psi_pm)) / m->lq_h;
}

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
                          DashValResult *out) {
    double rs, psi_pm;
    double id, iq;
    double sum_sq = 0.0;
    double max_err = 0.0;
    int i;

    if (!m || !ud_v || !uq_v || !omega_e_rads || !id_pl || !iq_pl || !out || count <= 0) return;
    memset(out, 0, sizeof(*out));
    if (count > (int)DASH_VAL_MAX_SAMPLES) count = (int)DASH_VAL_MAX_SAMPLES;

    rs = motor_rs(m, t_wnd_c);
    psi_pm = motor_psi(m, t_mag_c);
    id = id_pl[0];
    iq = iq_pl[0];

    out->count = count;
    out->tol_band_a = (float)(0.01 * m->i_max_peak_a); /* VAL-01: +/-1% full scale (4.0 A) */

    for (i = 0; i < count; ++i) {
        double eid = id_pl[i] - id;
        double eiq = iq_pl[i] - iq;
        double emag = hypot(eid, eiq);
        double te_f64 = 1.5 * (double)m->pole_pairs * (psi_pm * iq + (m->ld_h - m->lq_h) * id * iq);
        double te_pl  = 1.5 * (double)m->pole_pairs * (psi_pm * iq_pl[i] + (m->ld_h - m->lq_h) * id_pl[i] * iq_pl[i]);

        out->t_ms[i]   = (float)((double)i * dt_s * 1e3);
        out->id_pl[i]  = (float)id_pl[i];
        out->iq_pl[i]  = (float)iq_pl[i];
        out->id_f64[i] = (float)id;
        out->iq_f64[i] = (float)iq;
        out->res_id[i] = (float)eid;
        out->res_iq[i] = (float)eiq;
        out->te_pl[i]  = (float)te_pl;
        out->te_f64[i] = (float)te_f64;

        sum_sq += eid * eid + eiq * eiq;
        if (emag > max_err) max_err = emag;

        /* RK4 integration step to i+1 */
        if (i + 1 < count) {
            double ud0 = ud_v[i], uq0 = uq_v[i], we0 = omega_e_rads[i];
            double ud1 = ud_v[i + 1], uq1 = uq_v[i + 1], we1 = omega_e_rads[i + 1];
            double udm = 0.5 * (ud0 + ud1);
            double uqm = 0.5 * (uq0 + uq1);
            double wem = 0.5 * (we0 + we1);
            double k1d, k1q, k2d, k2q, k3d, k3q, k4d, k4q;

            ipmsm_dq_rhs(m, rs, psi_pm, ud0, uq0, we0, id, iq, &k1d, &k1q);
            ipmsm_dq_rhs(m, rs, psi_pm, udm, uqm, wem, id + 0.5 * dt_s * k1d, iq + 0.5 * dt_s * k1q, &k2d, &k2q);
            ipmsm_dq_rhs(m, rs, psi_pm, udm, uqm, wem, id + 0.5 * dt_s * k2d, iq + 0.5 * dt_s * k2q, &k3d, &k3q);
            ipmsm_dq_rhs(m, rs, psi_pm, ud1, uq1, we1, id + dt_s * k3d, iq + dt_s * k3q, &k4d, &k4q);

            id += (dt_s / 6.0) * (k1d + 2.0 * k2d + 2.0 * k3d + k4d);
            iq += (dt_s / 6.0) * (k1q + 2.0 * k2q + 2.0 * k3q + k4q);
        }
    }

    out->rms_err_a   = (float)sqrt(sum_sq / (double)(2 * count));
    out->max_err_a   = (float)max_err;
    out->max_err_pct = (float)(100.0 * max_err / fmax(m->i_max_peak_a, 1.0));
    out->pass_val01  = (out->max_err_pct <= 1.0f) ? 1 : 0;
}

void dash_f64_validate_trace(const DashMotorParams *m,
                             const OdeTraceSample *samples,
                             int count,
                             double ud_v,
                             double uq_v,
                             double omega_e_rads,
                             double t_wnd_c,
                             DashValResult *out) {
    double ud_arr[DASH_VAL_MAX_SAMPLES];
    double uq_arr[DASH_VAL_MAX_SAMPLES];
    double we_arr[DASH_VAL_MAX_SAMPLES];
    double id_arr[DASH_VAL_MAX_SAMPLES];
    double iq_arr[DASH_VAL_MAX_SAMPLES];
    double dt_s = 1e-6;
    double t_mag_c = 25.0;
    int i;

    if (!m || !samples || !out || count <= 1) return;
    if (count > (int)DASH_VAL_MAX_SAMPLES) count = (int)DASH_VAL_MAX_SAMPLES;

    {
        uint64_t t0 = ode_trace_sample_ts64(&samples[0], 0u);
        uint64_t t1 = ode_trace_sample_ts64(&samples[1], 0u);
        if (t1 > t0) {
            dt_s = (double)(t1 - t0) * ODE_PL_TICK_NS * 1e-9;
        }
    }
    t_mag_c = ODE_FROM_Q8_7(samples[0].t_mag_true);

    for (i = 0; i < count; ++i) {
        ud_arr[i] = ud_v;
        uq_arr[i] = uq_v;
        we_arr[i] = omega_e_rads;
        id_arr[i] = (double)ODE_TRACE_I_TO_F(samples[i].id);
        iq_arr[i] = (double)ODE_TRACE_I_TO_F(samples[i].iq);
    }

    dash_f64_validate_dq(m, dt_s, ud_arr, uq_arr, we_arr, t_wnd_c, t_mag_c, id_arr, iq_arr, count, out);
}

/* ============================================================================
 * Min/Max Per-Pixel-Column Decimator (VIS-13)
 * ============================================================================ */
void dash_decimate_minmax(const float *y,
                          int n_samples,
                          int n_cols,
                          float *out_min,
                          float *out_max,
                          int *out_cols) {
    int col;
    if (!y || !out_min || !out_max || n_samples <= 0 || n_cols <= 0) {
        if (out_cols) *out_cols = 0;
        return;
    }

    if (n_samples <= n_cols) {
        for (col = 0; col < n_samples; ++col) {
            out_min[col] = y[col];
            out_max[col] = y[col];
        }
        if (out_cols) *out_cols = n_samples;
        return;
    }

    for (col = 0; col < n_cols; ++col) {
        int i0 = (int)(((int64_t)col * (int64_t)n_samples) / (int64_t)n_cols);
        int i1 = (int)(((int64_t)(col + 1) * (int64_t)n_samples) / (int64_t)n_cols);
        int i;
        float vmin, vmax;
        if (i1 <= i0) i1 = i0 + 1;
        if (i1 > n_samples) i1 = n_samples;
        vmin = y[i0];
        vmax = y[i0];
        for (i = i0 + 1; i < i1; ++i) {
            if (y[i] < vmin) vmin = y[i];
            if (y[i] > vmax) vmax = y[i];
        }
        out_min[col] = vmin;
        out_max[col] = vmax;
    }
    if (out_cols) *out_cols = n_cols;
}

/* ============================================================================
 * Analytical Motor Curves & Efficiency Map (VIS-02, VIS-05, VIS-08)
 * ============================================================================ */
float dash_mtpa_id_for_iq(const DashMotorParams *m, float iq_a, float t_mag_c) {
    double dL, psi, ratio;
    if (!m) return 0.0f;
    dL = m->lq_h - m->ld_h;
    if (fabs(dL) < 1e-9) return 0.0f;
    psi = motor_psi(m, (double)t_mag_c);
    ratio = psi / (2.0 * dL);
    return (float)(ratio - sqrt(ratio * ratio + (double)iq_a * (double)iq_a));
}

void dash_voltage_ellipse_point(const DashMotorParams *m,
                                float omega_e_rads,
                                float vdc_v,
                                float t_mag_c,
                                float angle_rad,
                                float *out_id,
                                float *out_iq) {
    double we = fabs((double)omega_e_rads);
    double vmax = (double)vdc_v / sqrt(3.0);
    double psi = motor_psi(m, (double)t_mag_c);
    double r;
    if (we < 10.0) we = 10.0;
    r = vmax / we;
    if (out_id) *out_id = (float)((-psi + r * cos((double)angle_rad)) / m->ld_h);
    if (out_iq) *out_iq = (float)((r * sin((double)angle_rad)) / m->lq_h);
}

float dash_torque_hyperbola_iq(const DashMotorParams *m,
                               float te_nm,
                               float id_a,
                               float t_mag_c) {
    double psi, den;
    if (!m) return 0.0f;
    psi = motor_psi(m, (double)t_mag_c);
    den = 1.5 * (double)m->pole_pairs * (psi + (m->ld_h - m->lq_h) * (double)id_a);
    if (fabs(den) < 1e-6) return 0.0f;
    return (float)((double)te_nm / den);
}

float dash_hfi_lockin_theory(float dtheta_rad) {
    return sinf(2.0f * dtheta_rad);
}

/* Color-blind-safe dark Viridis-inspired ramp for efficiency map [0.55 .. 0.97] */
static void eff_colormap(float eta, uint8_t rgba[4]) {
    /* 5-stop Viridis-like color-blind-safe gradient:
     * 0.0 -> #0F172A, 0.35 -> #1E3A8A, 0.60 -> #0E7490, 0.82 -> #14B8A6, 1.0 -> #F59E0B */
    static const float STOPS[5][4] = {
        { 0.00f,  15.0f,  23.0f,  42.0f },
        { 0.35f,  30.0f,  58.0f, 138.0f },
        { 0.62f,  14.0f, 116.0f, 144.0f },
        { 0.84f,  45.0f, 212.0f, 191.0f },
        { 1.00f, 245.0f, 158.0f,  11.0f }
    };
    float t = (eta - 0.55f) / (0.97f - 0.55f);
    int i;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    for (i = 0; i < 4; ++i) {
        if (t <= STOPS[i + 1][0]) {
            float u = (t - STOPS[i][0]) / (STOPS[i + 1][0] - STOPS[i][0]);
            rgba[0] = (uint8_t)(STOPS[i][1] + u * (STOPS[i + 1][1] - STOPS[i][1]) + 0.5f);
            rgba[1] = (uint8_t)(STOPS[i][2] + u * (STOPS[i + 1][2] - STOPS[i][2]) + 0.5f);
            rgba[2] = (uint8_t)(STOPS[i][3] + u * (STOPS[i + 1][3] - STOPS[i][3]) + 0.5f);
            rgba[3] = 235u;
            return;
        }
    }
    rgba[0] = 245u; rgba[1] = 158u; rgba[2] = 11u; rgba[3] = 235u;
}

void dash_eff_map_generate(const DashMotorParams *m,
                           float vdc_v,
                           float t_wnd_c,
                           float t_mag_c,
                           int map_w,
                           int map_h,
                           float t_max_nm,
                           float *out_eta_grid,
                           float *out_env_torque,
                           uint8_t *out_rgba) {
    double rs, psi, vmax;
    int col, row;

    if (!m || map_w <= 1 || map_h <= 1 || t_max_nm <= 0.0f) return;
    rs = motor_rs(m, (double)t_wnd_c);
    psi = motor_psi(m, (double)t_mag_c);
    vmax = ((double)vdc_v / sqrt(3.0)) * 0.96;

    for (col = 0; col < map_w; ++col) {
        double rpm = ((double)col / (double)(map_w - 1)) * m->n_max_rpm;
        double wm  = rpm * (DASH_2PI / 60.0);
        double we  = wm * (double)m->pole_pairs;
        double fe  = we / DASH_2PI;
        double best_te_env = 0.0;

        /* Find maximum feasible torque envelope at this speed via sweep over current angle */
        {
            int k;
            double imax = m->i_max_peak_a * 0.90; /* 360 A MTPA peak */
            for (k = 0; k <= 90; ++k) {
                double beta = (DASH_PI * 0.5) * ((double)k / 90.0); /* 0..90 deg into negative id */
                double iq = imax * cos(beta);
                double id = -imax * sin(beta);
                double ud = rs * id - we * m->lq_h * iq;
                double uq = rs * iq + we * (m->ld_h * id + psi);
                double umag = hypot(ud, uq);
                if (umag <= vmax) {
                    double te = 1.5 * (double)m->pole_pairs * (psi * iq + (m->ld_h - m->lq_h) * id * iq);
                    if (te > best_te_env) best_te_env = te;
                } else if (we > 1.0) {
                    /* Scale current down radially along ray until voltage fits */
                    double scale = vmax / umag;
                    double iq_s = iq * scale;
                    double id_s = id * scale;
                    double te = 1.5 * (double)m->pole_pairs * (psi * iq_s + (m->ld_h - m->lq_h) * id_s * iq_s);
                    if (te > best_te_env) best_te_env = te;
                }
            }
        }
        if (out_env_torque) out_env_torque[col] = (float)best_te_env;

        for (row = 0; row < map_h; ++row) {
            /* Row 0 = bottom (0 Nm), row map_h-1 = top (t_max_nm) */
            double te_req = ((double)row / (double)(map_h - 1)) * (double)t_max_nm;
            int idx = row * map_w + col;
            uint8_t *px = out_rgba ? (out_rgba + idx * 4) : NULL;

            if (te_req <= 1.0 || rpm <= 10.0 || te_req > best_te_env * 1.01) {
                if (out_eta_grid) out_eta_grid[idx] = 0.0f;
                if (px) {
                    px[0] = 14u; px[1] = 22u; px[2] = 34u; px[3] = 200u;
                }
                continue;
            }

            /* Solve MTPA current for te_req, then add field-weakening id if voltage exceeds vmax */
            double iq = te_req / (1.5 * (double)m->pole_pairs * psi);
            double id = 0.0;
            int iter;
            for (iter = 0; iter < 6; ++iter) {
                id = (double)dash_mtpa_id_for_iq(m, (float)iq, t_mag_c);
                iq = te_req / (1.5 * (double)m->pole_pairs * (psi + (m->ld_h - m->lq_h) * id));
            }

            /* Check voltage limit and pull id more negative if in field weakening */
            {
                double ud = rs * id - we * m->lq_h * iq;
                double uq = rs * iq + we * (m->ld_h * id + psi);
                if (hypot(ud, uq) > vmax && we > 10.0) {
                    double vq_lim = sqrt(fmax(vmax * vmax - (we * m->lq_h * iq) * (we * m->lq_h * iq), 0.0));
                    double id_fw = (vq_lim / we - psi) / m->ld_h;
                    if (id_fw < id) {
                        id = id_fw;
                        iq = te_req / (1.5 * (double)m->pole_pairs * (psi + (m->ld_h - m->lq_h) * id));
                    }
                }
            }

            {
                double i_pk = hypot(id, iq);
                double p_mech = te_req * wm;
                double p_cu   = 1.5 * rs * (id * id + iq * iq);
                double psi_tot = hypot(m->ld_h * id + psi, m->lq_h * iq);
                double b_rat = psi_tot / m->psi_pm_20c_vs;
                double p_iron = (m->kh_steinmetz * fe + m->ke_steinmetz * fe * fe) * pow(fmax(b_rat, 0.05), 1.8);
                double p_fric = m->b_nms * wm * wm;
                double i_rms  = i_pk / sqrt(2.0);
                double p_cond = 3.0 * (m->v_ce_sat_v * (i_pk / DASH_PI) + m->r_ce_ohm * i_rms * i_rms);
                double p_sw   = 3.0 * m->f_pwm_hz * (m->e_sw_on_j + m->e_sw_off_j)
                                * ((double)vdc_v / m->sw_v_ref_v) * (i_pk / m->sw_i_ref_a) / DASH_PI;
                double p_loss = p_cu + p_iron + p_fric + p_cond + p_sw;
                double eta    = (p_mech > 1.0) ? (p_mech / (p_mech + p_loss)) : 0.0;
                if (eta < 0.0) eta = 0.0;
                if (eta > 0.99) eta = 0.99;

                if (out_eta_grid) out_eta_grid[idx] = (float)eta;
                if (px) eff_colormap((float)eta, px);
            }
        }
    }
}
