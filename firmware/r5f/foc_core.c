/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Deterministic 20 kHz IPMSM Field-Oriented Control (FOC) Core
 *
 * Pure ISO C99, zero heap allocation, zero stdio, zero libm calls on R5F.
 * Designed for Cortex-R5F_0 ATCM/BTCM execution with hardware VFPv3-D16.
 */

#include "foc_core.h"

#include <stddef.h>
#include <string.h>

#if !(defined(__ARM_FP) && !defined(__aarch64__))
#include <math.h>
#endif

/* --------------------------------------------------------------------------
 * Compile-time mathematical constants (single-precision FP32)
 * -------------------------------------------------------------------------- */

#define ODE_PI             3.14159265358979323846f
#define ODE_TWO_PI         6.28318530717958647692f
#define ODE_HALF_PI        1.57079632679489661923f
#define ODE_INV_TWO_PI     0.15915494309189533577f
#define ODE_TWO_OVER_PI    0.63661977236758134308f
#define ODE_INV_SQRT3      0.57735026918962576451f
#define ODE_SQRT3_OVER_2   0.86602540378443864676f
#define ODE_SQRT2          1.41421356237309504880f
#define ODE_LN2            0.69314718055994530942f
#define ODE_INV_LN2        1.44269504088896340736f

/* Cody-Waite split of pi/2 for exact float32 quadrant reduction */
#define ODE_HALF_PI_HI     1.5707962512969970703125f
#define ODE_HALF_PI_LO     7.549789948768648e-8f

/* --------------------------------------------------------------------------
 * Fast deterministic FP32 math primitives (zero external libm on R5F)
 * -------------------------------------------------------------------------- */

static inline float ode_fabsf(float x) {
    return (x < 0.0f) ? -x : x;
}

static inline float ode_clampf(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline float ode_minf(float a, float b) {
    return (a < b) ? a : b;
}

static inline float ode_maxf(float a, float b) {
    return (a > b) ? a : b;
}

static inline float ode_wrap_2pi(float rad) {
    if (!(rad >= -1.0e7f && rad <= 1.0e7f)) {
        return 0.0f;
    }
    float k = (float)((int32_t)(rad * ODE_INV_TWO_PI));
    rad -= k * ODE_TWO_PI;
    if (rad < 0.0f) {
        rad += ODE_TWO_PI;
    }
    if (rad >= ODE_TWO_PI) {
        rad -= ODE_TWO_PI;
    }
    return rad;
}

static inline float ode_wrap_pi(float rad) {
    if (!(rad >= -1.0e7f && rad <= 1.0e7f)) {
        return 0.0f;
    }
    float shift = (rad >= 0.0f) ? 0.5f : -0.5f;
    float k = (float)((int32_t)(rad * ODE_INV_TWO_PI + shift));
    rad -= k * ODE_TWO_PI;
    if (rad > ODE_PI) {
        rad -= ODE_TWO_PI;
    }
    if (rad < -ODE_PI) {
        rad += ODE_TWO_PI;
    }
    return rad;
}

float foc_sqrtf(float x) {
    if (x <= 0.0f) {
        return 0.0f;
    }
#if defined(__ARM_FP) && !defined(__aarch64__)
    float y;
    __asm__("vsqrt.f32 %0, %1" : "=t"(y) : "t"(x));
    return y;
#else
    return sqrtf(x);
#endif
}

/*
 * Simultaneous sin/cos with Cody-Waite quadrant reduction and degree-9/8
 * Taylor-Horner polynomials on [-pi/4, pi/4]. Max error < 1e-7 (< 2 ULP).
 */
void foc_sincosf(float rad, float *s_out, float *c_out) {
    float x = ode_wrap_pi(rad);
    float qf = x * ODE_TWO_OVER_PI + ((x >= 0.0f) ? 0.5f : -0.5f);
    int32_t q = (int32_t)qf;
    float q_flt = (float)q;

    float r = (x - q_flt * ODE_HALF_PI_HI) - q_flt * ODE_HALF_PI_LO;
    float z = r * r;

    /* sin(r) = r * (1 - z/6 + z^2/120 - z^3/5040 + z^4/362880) */
    float s = r * (1.0f + z * (-1.66666667e-1f +
                   z * (8.33333333e-3f +
                   z * (-1.98412698e-4f +
                   z * 2.75573192e-6f))));

    /* cos(r) = 1 - z/2 + z^2/24 - z^3/720 + z^4/40320 */
    float c = 1.0f + z * (-0.5f +
              z * (4.16666667e-2f +
              z * (-1.38888889e-3f +
              z * 2.48015873e-5f)));

    uint32_t quad = ((uint32_t)q) & 3u;
    switch (quad) {
        case 0u:
            *s_out = s;
            *c_out = c;
            break;
        case 1u:
            *s_out = c;
            *c_out = -s;
            break;
        case 2u:
            *s_out = -s;
            *c_out = -c;
            break;
        default:
            *s_out = -c;
            *c_out = s;
            break;
    }
}

/*
 * Portable pure-C99 logf/expf used ONLY in foc_configure_excitation()
 * (offline/setup path) so foc_core.o needs zero external libm on R5F.
 */
static float ode_logf_pos(float x) {
    if (x <= 1.0e-30f) {
        return -69.07755f;
    }
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    int32_t exp_unbiased = (int32_t)((bits >> 23) & 0xFFu) - 127;
    uint32_t mant_bits = (bits & 0x007FFFFFu) | (127u << 23);
    float m = 1.0f;
    memcpy(&m, &mant_bits, sizeof(m));

    if (m > 1.41421356f) {
        m *= 0.5f;
        exp_unbiased += 1;
    }
    float t = (m - 1.0f) / (m + 1.0f);
    float t2 = t * t;
    float poly = 2.0f * t * (1.0f + t2 * (0.33333333f +
                             t2 * (0.2f + t2 * 0.14285714f)));
    return (float)exp_unbiased * ODE_LN2 + poly;
}

static float ode_expf_safe(float x) {
    x = ode_clampf(x, -80.0f, 80.0f);
    float kf = x * ODE_INV_LN2 + ((x >= 0.0f) ? 0.5f : -0.5f);
    int32_t k = (int32_t)kf;
    float r = x - (float)k * ODE_LN2;
    float er = 1.0f + r * (1.0f + r * (0.5f + r * (1.66666667e-1f +
               r * (4.16666667e-2f + r * (8.33333333e-3f +
               r * 1.38888889e-3f)))));
    uint32_t scale_bits = ((uint32_t)(k + 127)) << 23;
    float scale = 1.0f;
    memcpy(&scale, &scale_bits, sizeof(scale));
    return er * scale;
}

/* Direct Form II Transposed biquad filter step */
static inline float ode_biquad_step(float x,
                                    float b0, float b1, float b2,
                                    float a1, float a2,
                                    float *z1, float *z2) {
    float y = b0 * x + *z1;
    *z1 = b1 * x - a1 * y + *z2;
    *z2 = b2 * x - a2 * y;
    return y;
}

/* --------------------------------------------------------------------------
 * Pure mathematical transforms (Clarke, Park, Inverse Park, SVPWM)
 * -------------------------------------------------------------------------- */

void foc_clarke(float ia, float ib, float ic, float *alpha, float *beta) {
    /*
     * Amplitude-invariant 3-phase Clarke transform:
     *   alpha = (2*ia - ib - ic) / 3  [equals ia when ia + ib + ic == 0]
     *   beta  = (ib - ic) / sqrt(3)   [equals (ia + 2*ib)/sqrt(3) when balanced]
     * Rejects common-mode ADC offset while preserving amplitude invariance.
     */
    *alpha = (2.0f * ia - ib - ic) * 0.333333333f;
    *beta  = (ib - ic) * ODE_INV_SQRT3;
}

void foc_park(float alpha, float beta, float sin_t, float cos_t,
              float *d, float *q) {
    *d =  alpha * cos_t + beta * sin_t;
    *q = -alpha * sin_t + beta * cos_t;
}

void foc_inv_park(float d, float q, float sin_t, float cos_t,
                  float *alpha, float *beta) {
    *alpha = d * cos_t - q * sin_t;
    *beta  = d * sin_t + q * cos_t;
}

void foc_svpwm(float v_alpha, float v_beta, float vdc,
               float *da, float *db, float *dc) {
    if (vdc <= 1.0f) {
        *da = 0.5f;
        *db = 0.5f;
        *dc = 0.5f;
        return;
    }

    /* Limit voltage vector to inscribed linear SVPWM circle Vdc / sqrt(3) */
    float v_max = vdc * ODE_INV_SQRT3;
    float v_sq  = v_alpha * v_alpha + v_beta * v_beta;
    if (v_sq > v_max * v_max) {
        float scale = v_max / foc_sqrtf(v_sq);
        v_alpha *= scale;
        v_beta  *= scale;
    }

    /* Inverse Clarke to 3-phase reference voltages */
    float va =  v_alpha;
    float vb = -0.5f * v_alpha + ODE_SQRT3_OVER_2 * v_beta;
    float vc = -0.5f * v_alpha - ODE_SQRT3_OVER_2 * v_beta;

    /* Min-max zero-sequence injection (centered space vector modulation) */
    float v_min = ode_minf(va, ode_minf(vb, vc));
    float v_max_ph = ode_maxf(va, ode_maxf(vb, vc));
    float v_zero = -0.5f * (v_min + v_max_ph);

    float inv_vdc = 1.0f / vdc;
    *da = ode_clampf(0.5f + (va + v_zero) * inv_vdc, 0.0f, 1.0f);
    *db = ode_clampf(0.5f + (vb + v_zero) * inv_vdc, 0.0f, 1.0f);
    *dc = ode_clampf(0.5f + (vc + v_zero) * inv_vdc, 0.0f, 1.0f);
}

/* --------------------------------------------------------------------------
 * Exact IPMSM MTPA + Voltage-Ellipse Field Weakening + Current Circle + MTPV
 * -------------------------------------------------------------------------- */

float foc_calc_mtpa_max_torque(const OdeFocParams *p) {
    float pp = (float)p->pole_pairs;
    float delta = p->lq_h - p->ld_h; /* > 0 for IPMSM (Lq > Ld) */
    float imax = p->i_max_a;

    if (ode_fabsf(delta) < 1.0e-7f) {
        return 1.5f * pp * p->psi_pm_wb * imax;
    }

    float abs_d = ode_fabsf(delta);
    float disc = p->psi_pm_wb * p->psi_pm_wb +
                 8.0f * abs_d * abs_d * imax * imax;
    float id_mag = (foc_sqrtf(disc) - p->psi_pm_wb) / (4.0f * abs_d);
    if (id_mag > imax) {
        id_mag = imax;
    }
    float id_opt = (delta > 0.0f) ? -id_mag : id_mag;
    float iq_opt = foc_sqrtf(ode_maxf(0.0f, imax * imax - id_opt * id_opt));
    return 1.5f * pp * (p->psi_pm_wb * iq_opt +
                        (p->ld_h - p->lq_h) * id_opt * iq_opt);
}

/*
 * Analytical MTPA current pair (id, iq) minimizing id^2 + iq^2 for torque_nm.
 * Uses 4 fixed Newton steps on strictly convex h(s) = s*(s^2+1)^(3/2) - tau = 0
 * starting from guaranteed upper bound s0 = min(tau, tau^(1/4)) -> <1e-7 rel err.
 */
static void ode_mtpa_solve(const OdeFocParams *p,
                           float               torque_nm,
                           float              *id_out,
                           float              *iq_out) {
    float pp = (float)p->pole_pairs;
    float sign_t = (torque_nm >= 0.0f) ? 1.0f : -1.0f;
    float t_abs = ode_fabsf(torque_nm);

    if (t_abs < 1.0e-7f || pp <= 0.0f) {
        *id_out = 0.0f;
        *iq_out = 0.0f;
        return;
    }

    float delta = p->lq_h - p->ld_h;
    float abs_d = ode_fabsf(delta);
    if (abs_d < 1.0e-7f || p->psi_pm_wb < 1.0e-7f) {
        float denom = 1.5f * pp * ode_maxf(p->psi_pm_wb, 1.0e-7f);
        float iq = ode_minf(t_abs / denom, p->i_max_a);
        *id_out = 0.0f;
        *iq_out = sign_t * iq;
        return;
    }

    /* Normalized torque tau = |Te| / (1.5 * p * psi^2 / |delta|) */
    float a = p->psi_pm_wb / abs_d;
    float t_scale = 1.5f * pp * p->psi_pm_wb * a;
    float tau = t_abs / t_scale;

    /* Guaranteed upper bound s0 >= s* for monotonic quadratic Newton convergence */
    float tau_qtr = foc_sqrtf(foc_sqrtf(tau));
    float s = (tau < tau_qtr) ? tau : tau_qtr;

    /* Exactly 4 deterministic constant-time Newton-Raphson iterations */
    for (int iter = 0; iter < 4; ++iter) {
        float s2p1 = s * s + 1.0f;
        float r = foc_sqrtf(s2p1);
        float h = s * r * s2p1 - tau;
        float hp = r * (4.0f * s * s + 1.0f);
        s -= h / hp;
        if (s < 0.0f) {
            s = 0.0f;
        }
    }

    float id_mag = a * s * s;
    float iq_mag = a * s * foc_sqrtf(s * s + 1.0f);
    float id = (delta > 0.0f) ? -id_mag : id_mag;
    float iq = sign_t * iq_mag;

    /* Belt-and-suspenders clamp onto I_max circle */
    float i_sq = id * id + iq * iq;
    float imax_sq = p->i_max_a * p->i_max_a;
    if (i_sq > imax_sq) {
        float scale = p->i_max_a / foc_sqrtf(i_sq);
        id *= scale;
        iq *= scale;
    }

    *id_out = id;
    *iq_out = iq;
}

float foc_calc_fw_corner_omega_el(const OdeFocParams *p,
                                  float               torque_nm,
                                  float               vdc_v) {
    float id0 = 0.0f;
    float iq0 = 0.0f;
    ode_mtpa_solve(p, torque_nm, &id0, &iq0);

    float psi_d = p->ld_h * id0 + p->psi_pm_wb;
    float psi_q = p->lq_h * iq0;
    float psi_mag = foc_sqrtf(psi_d * psi_d + psi_q * psi_q);
    float v_max_eff = p->v_max_margin * vdc_v * ODE_INV_SQRT3;
    if (psi_mag < 1.0e-7f) {
        return 1.0e6f;
    }
    return v_max_eff / psi_mag;
}

/* Torque magnitude on the voltage ellipse at given stator d-flux psi_d */
static inline float ode_ellipse_torque(const OdeFocParams *p,
                                       float               psi_d,
                                       float               psi_max_sq,
                                       float              *iq_mag_out) {
    float psi_q_sq = psi_max_sq - psi_d * psi_d;
    if (psi_q_sq <= 0.0f) {
        *iq_mag_out = 0.0f;
        return 0.0f;
    }
    float psi_q = foc_sqrtf(psi_q_sq);
    float iq_mag = psi_q / p->lq_h;
    float id = (psi_d - p->psi_pm_wb) / p->ld_h;
    float flux_eff = p->psi_pm_wb + (p->ld_h - p->lq_h) * id;
    *iq_mag_out = iq_mag;
    return 1.5f * (float)p->pole_pairs * ode_maxf(0.0f, flux_eff) * iq_mag;
}

void foc_calc_mtpa_fw(const OdeFocParams *p,
                      float               torque_cmd_nm,
                      float               omega_el_rad_s,
                      float               vdc_v,
                      float              *id_ref_out,
                      float              *iq_ref_out,
                      uint8_t            *fw_active_out) {
    /* 1. Compute exact MTPA target */
    float id0 = 0.0f;
    float iq0 = 0.0f;
    ode_mtpa_solve(p, torque_cmd_nm, &id0, &iq0);

    float sign_t = (torque_cmd_nm >= 0.0f) ? 1.0f : -1.0f;
    float t_abs  = ode_fabsf(torque_cmd_nm);

    /* 2. Check lossless voltage ellipse: (w*Lq*iq)^2 + (w*(Ld*id+psi))^2 <= v_max_eff^2 */
    float w_abs = ode_fabsf(omega_el_rad_s);
    float v_max_eff = p->v_max_margin * ode_maxf(vdc_v, 1.0f) * ODE_INV_SQRT3;
    float psi_d0 = p->ld_h * id0 + p->psi_pm_wb;
    float psi_q0 = p->lq_h * iq0;
    float v_req_sq = (w_abs * w_abs) * (psi_d0 * psi_d0 + psi_q0 * psi_q0);

    if (w_abs < 1.0f || v_req_sq <= v_max_eff * v_max_eff) {
        *id_ref_out = id0;
        *iq_ref_out = iq0;
        *fw_active_out = 0u;
        return;
    }

    *fw_active_out = 1u;

    /*
     * 3. Field Weakening active: operate inside intersection of current circle
     *    (id^2 + iq^2 <= I_max^2) and voltage ellipse (psi_d^2 + psi_q^2 <= psi_max^2).
     */
    float psi_max = v_max_eff / w_abs;
    float psi_max_sq = psi_max * psi_max;
    float imax = p->i_max_a;
    float imax_sq = imax * imax;
    float ld = p->ld_h;
    float lq = p->lq_h;
    float psi_pm = p->psi_pm_wb;
    float delta = lq - ld; /* > 0 for IPMSM */

    /*
     * Step 3a: Analytical MTPV optimum on the voltage ellipse:
     *   2*delta*psi_d^2 - lq*psi_pm*psi_d - delta*psi_max^2 = 0
     */
    float psi_d_mtpv = 0.0f;
    if (delta > 1.0e-7f) {
        float lq_psi = lq * psi_pm;
        float disc = lq_psi * lq_psi + 8.0f * delta * delta * psi_max_sq;
        psi_d_mtpv = (lq_psi - foc_sqrtf(disc)) / (4.0f * delta);
    } else if (delta < -1.0e-7f) {
        float abs_d = -delta;
        float lq_psi = lq * psi_pm;
        float disc = lq_psi * lq_psi + 8.0f * abs_d * abs_d * psi_max_sq;
        psi_d_mtpv = (-lq_psi + foc_sqrtf(disc)) / (4.0f * abs_d);
    }
    psi_d_mtpv = ode_clampf(psi_d_mtpv, -psi_max, psi_max);

    float id_mtpv = (psi_d_mtpv - psi_pm) / ld;
    float iq_mtpv_sq = ode_maxf(0.0f, psi_max_sq - psi_d_mtpv * psi_d_mtpv) / (lq * lq);

    /*
     * Step 3b: Determine peak-torque feasible boundary point (psi_d_peak):
     *   - If MTPV point lies inside the I_max circle, peak = MTPV.
     *   - Otherwise peak = closed-form circle/ellipse intersection.
     */
    float id_peak = id_mtpv;
    float iq_peak = foc_sqrtf(iq_mtpv_sq);

    if (id_mtpv * id_mtpv + iq_mtpv_sq > imax_sq) {
        /* Circle-ellipse intersection:
         *   (ld^2 - lq^2)*id^2 + 2*ld*psi_pm*id + (psi_pm^2 + lq^2*Imax^2 - psi_max^2) = 0
         */
        float a_q = ld * ld - lq * lq;
        float b_q = 2.0f * ld * psi_pm;
        float c_q = psi_pm * psi_pm + lq * lq * imax_sq - psi_max_sq;

        if (ode_fabsf(a_q) < 1.0e-12f) {
            id_peak = -c_q / ode_maxf(b_q, 1.0e-9f);
        } else {
            float disc = b_q * b_q - 4.0f * a_q * c_q;
            if (disc >= 0.0f) {
                float r = foc_sqrtf(disc);
                /* Select the root inside [-I_max, 0] */
                float r1 = (-b_q + r) / (2.0f * a_q);
                float r2 = (-b_q - r) / (2.0f * a_q);
                if (r1 >= -imax && r1 <= 0.0f) {
                    id_peak = r1;
                } else if (r2 >= -imax && r2 <= 0.0f) {
                    id_peak = r2;
                } else {
                    id_peak = ode_clampf(r1, -imax, 0.0f);
                }
            } else {
                /* Extreme overspeed where ellipse and circle do not meet */
                id_peak = -imax;
            }
        }
        id_peak = ode_clampf(id_peak, -imax, 0.0f);
        float psi_d_int = ld * id_peak + psi_pm;
        float iq_ell = foc_sqrtf(ode_maxf(0.0f, psi_max_sq - psi_d_int * psi_d_int)) / lq;
        float iq_cir = foc_sqrtf(ode_maxf(0.0f, imax_sq - id_peak * id_peak));
        iq_peak = ode_minf(iq_ell, iq_cir);
    }

    float psi_d_peak = ld * id_peak + psi_pm;
    float iq_tmp = 0.0f;
    float t_peak = 1.5f * (float)p->pole_pairs *
                   ode_maxf(0.0f, psi_pm + (ld - lq) * id_peak) * iq_peak;

    /* If requested torque meets or exceeds voltage-limited peak, clamp directly */
    if (t_abs >= t_peak || t_peak < 1.0e-6f) {
        *id_ref_out = id_peak;
        *iq_ref_out = sign_t * iq_peak;
        return;
    }

    /*
     * Step 3c: Partial torque inside FW: find exact root on voltage ellipse
     *   in [psi_d_peak, psi_d_hi] where T_ell(psi_d) is strictly decreasing.
     *   Deterministic 6-iteration safeguarded Newton / bisection solver.
     */
    float psi_d_hi = ode_minf(psi_d0, psi_max);
    float lo = psi_d_peak;
    float hi = (psi_d_hi > lo) ? psi_d_hi : lo;
    float psi_d = 0.5f * (lo + hi);
    float k_ell = 1.5f * (float)p->pole_pairs / (ld * lq);
    float lq_psi = lq * psi_pm;

    for (int iter = 0; iter < 6; ++iter) {
        float t_cur = ode_ellipse_torque(p, psi_d, psi_max_sq, &iq_tmp);
        float err = t_cur - t_abs;
        if (err > 0.0f) {
            lo = psi_d;
        } else {
            hi = psi_d;
        }

        /* Analytical derivative dT/d(psi_d) on ellipse (negative on [lo, hi]) */
        float psi_q_sq = psi_max_sq - psi_d * psi_d;
        float next_psi = 0.5f * (lo + hi);
        if (psi_q_sq > 1.0e-10f) {
            float psi_q = foc_sqrtf(psi_q_sq);
            float num = -delta * psi_q_sq - psi_d * (lq_psi - delta * psi_d);
            float dt_dpsi = k_ell * (num / psi_q);
            if (ode_fabsf(dt_dpsi) > 1.0e-5f) {
                float cand = psi_d - err / dt_dpsi;
                if (cand > lo && cand < hi) {
                    next_psi = cand;
                }
            }
        }
        psi_d = next_psi;
    }

    float id_final = ode_clampf((psi_d - psi_pm) / ld, -imax, imax);
    float psi_d_fin = ld * id_final + psi_pm;
    float iq_ell_fin = foc_sqrtf(ode_maxf(0.0f, psi_max_sq - psi_d_fin * psi_d_fin)) / lq;
    float iq_cir_fin = foc_sqrtf(ode_maxf(0.0f, imax_sq - id_final * id_final));
    float iq_final = sign_t * ode_minf(iq_ell_fin, iq_cir_fin);

    *id_ref_out = id_final;
    *iq_ref_out = iq_final;
}

/* --------------------------------------------------------------------------
 * Defaults, Analytical Gain Calculation (CTL-04, DEM-05), & Initialization
 * -------------------------------------------------------------------------- */

void foc_params_default_p1(OdeFocParams *p) {
    memset(p, 0, sizeof(*p));

    /* P1 traction IPMSM defaults */
    p->pole_pairs       = 4u;
    p->rs_ohm           = 0.010f;
    p->ld_h             = 0.0002f;
    p->lq_h             = 0.0005f;
    p->psi_pm_wb        = 0.070f;
    p->i_max_a          = 400.0f;
    p->v_dc_nom_v       = 400.0f;
    p->f_pwm_hz         = 20000.0f;

    /* Loop bandwidths & margins */
    p->bw_i_hz          = 1000.0f;
    p->bw_w_hz          = 15.0f;
    p->j_inertia_kgm2   = 0.20f;
    p->v_max_margin     = 0.982f;

    /* Thermal derating (NN-08) & fault trip thresholds */
    p->derate_start_c   = 140.0f;
    p->derate_max_c     = 160.0f;
    p->derate_min_frac  = 0.20f;
    p->t_winding_trip_c = 185.0f;
    p->t_magnet_trip_c  = 180.0f;
    p->i_trip_mult      = 1.35f;
    p->v_dc_over_mult   = 1.25f;
    p->v_dc_under_mult  = 0.25f;

    /* Sensorless HFI + Active-Flux observer (CTL-06, VIS-05, VAL-08) */
    p->hfi_freq_hz         = 1000.0f;
    p->hfi_voltage_v       = 25.0f;
    p->hfi_lpf_hz          = 180.0f;
    p->hfi_pll_bw_hz       = 45.0f;
    p->hfi_pll_zeta        = 0.90f;
    p->af_gamma_rad_s      = 35.0f;
    /* ~10% of base speed (3337 rpm -> 1400 rad/s el -> blend 120..220 rad/s el) */
    p->sensorless_blend_lo = 120.0f;
    p->sensorless_blend_hi = 220.0f;

    /* Open-loop V/f defaults */
    p->vf_v_boost_v        = 12.0f;
    p->vf_v_per_rad_s      = 0.072f;
}

static void ode_design_butterworth_2nd(float fc_hz, float fs_hz,
                                       uint8_t is_hpf,
                                       float *b0, float *b1, float *b2,
                                       float *a1, float *a2) {
    float ratio = ode_clampf(fc_hz / ode_maxf(fs_hz, 1.0f), 1.0e-4f, 0.45f);
    float s = 0.0f;
    float c = 1.0f;
    foc_sincosf(ODE_PI * ratio, &s, &c);
    float k = s / ode_maxf(c, 1.0e-6f);
    float k2 = k * k;
    float norm = 1.0f / (1.0f + ODE_SQRT2 * k + k2);

    if (is_hpf) {
        *b0 =  norm;
        *b1 = -2.0f * norm;
        *b2 =  norm;
    } else {
        *b0 =  k2 * norm;
        *b1 =  2.0f * k2 * norm;
        *b2 =  k2 * norm;
    }
    *a1 = 2.0f * (k2 - 1.0f) * norm;
    *a2 = (1.0f - ODE_SQRT2 * k + k2) * norm;
}

void foc_recompute_gains(OdeFocState *st) {
    const OdeFocParams *p = &st->params;
    OdeFocGains *g = &st->gains;

    float fs = ode_maxf(p->f_pwm_hz, 100.0f);
    g->dt_s = 1.0f / fs;

    /* CTL-04 analytical current PI gains (pole-zero cancellation) */
    float w_ci = ODE_TWO_PI * ode_maxf(p->bw_i_hz, 1.0f);
    g->kp_d = w_ci * p->ld_h;
    g->ki_d = w_ci * p->rs_ohm;
    g->kp_q = w_ci * p->lq_h;
    g->ki_q = w_ci * p->rs_ohm;
    /* Textbook back-calculation anti-windup: T_t = Kp / Ki = L / Rs (zero reverse windup) */
    g->kb_d_dt = ode_clampf((g->kp_d > 1.0e-6f) ? ((g->ki_d / g->kp_d) * g->dt_s) : 0.0f,
                            0.0f, 0.5f);
    g->kb_q_dt = ode_clampf((g->kp_q > 1.0e-6f) ? ((g->ki_q / g->kp_q) * g->dt_s) : 0.0f,
                            0.0f, 0.5f);

    /* Analytical speed PI gains (symmetrical optimum zero at w_cw/4) */
    float w_cw = ODE_TWO_PI * ode_maxf(p->bw_w_hz, 0.5f);
    float j_eq = ode_maxf(p->j_inertia_kgm2, 1.0e-4f);
    g->kp_w = j_eq * w_cw;
    g->ki_w = g->kp_w * (0.25f * w_cw);
    g->kb_w_dt = ode_clampf((g->kp_w > 1.0e-6f) ? ((g->ki_w / g->kp_w) * g->dt_s) : 0.0f,
                            0.0f, 0.5f);

    /* Peak MTPA torque at nominal I_max */
    g->t_max_nom_nm = foc_calc_mtpa_max_torque(p);

    /* HFI demodulation gain & 2nd-order Butterworth filters */
    float w_hf = ODE_TWO_PI * ode_maxf(p->hfi_freq_hz, 50.0f);
    g->hfi_dphi = w_hf * g->dt_s;

    float ld_lq = ode_maxf(p->ld_h * p->lq_h, 1.0e-12f);
    /* Demodulated DC slope [A / rad]: (V_hf / (2*w_hf)) * ((Lq - Ld) / (Ld*Lq)) */
    g->hfi_gain_a_per_rad = (p->hfi_voltage_v / (2.0f * w_hf)) *
                            ((p->lq_h - p->ld_h) / ld_lq);

    /* Half-period comb length = round(f_pwm / (2 * f_hf)) (10 samples @ 20kHz/1kHz) */
    float hp_f = fs / (2.0f * ode_maxf(p->hfi_freq_hz, 50.0f));
    uint32_t hp = (uint32_t)(hp_f + 0.5f);
    if (hp < 1u) {
        hp = 1u;
    }
    if (hp > ODE_FOC_HFI_COMB_MAX) {
        hp = ODE_FOC_HFI_COMB_MAX;
    }
    g->hfi_half_period = hp;

    /* 2nd-order Butterworth LPF removes 2*f_hf (2 kHz) demodulation harmonic */
    ode_design_butterworth_2nd(ode_maxf(p->hfi_lpf_hz, 10.0f), fs, 0u,
                               &g->hfi_lpf_b0, &g->hfi_lpf_b1, &g->hfi_lpf_b2,
                               &g->hfi_lpf_a1, &g->hfi_lpf_a2);

    /* Unified Type-2 sensorless PI-PLL gains */
    float w_pll = ODE_TWO_PI * ode_maxf(p->hfi_pll_bw_hz, 2.0f);
    float zeta  = ode_clampf(p->hfi_pll_zeta, 0.3f, 2.0f);
    g->pll_kp = 2.0f * zeta * w_pll;
    g->pll_ki = w_pll * w_pll;
}

static void ode_reset_delay_buffer(OdeFocState *st) {
    for (uint32_t i = 0u; i < ODE_FOC_DELAY_BUF_LEN; ++i) {
        st->delay_da[i] = 0.5f;
        st->delay_db[i] = 0.5f;
        st->delay_dc[i] = 0.5f;
        st->delay_va[i] = 0.0f;
        st->delay_vb[i] = 0.0f;
    }
    st->delay_wr_idx = 0u;
}

void foc_core_init(OdeFocState *st, const OdeFocParams *params) {
    memset(st, 0, sizeof(*st));
    if (params != NULL) {
        st->params = *params;
    } else {
        foc_params_default_p1(&st->params);
    }
    foc_recompute_gains(st);
    ode_reset_delay_buffer(st);
    /* Initialize active-flux observer along initial d-axis (theta = 0) */
    st->af_psi_alpha = st->params.psi_pm_wb;
    st->af_psi_beta  = 0.0f;
}

void foc_update_params(OdeFocState *st, const OdeFocParams *params) {
    if (params == NULL) {
        return;
    }
    st->params = *params;
    foc_recompute_gains(st);
}

void foc_clear_faults(OdeFocState *st) {
    st->fault_latched = ODE_FAULT_NONE;
}

/* --------------------------------------------------------------------------
 * Synchronized Excitation Generator (CTL-08: Linear/Log Chirp, Multisine)
 * -------------------------------------------------------------------------- */

void foc_configure_excitation(OdeFocState *st, const OdeExciteCfg *cfg) {
    if (cfg == NULL || cfg->mode == ODE_EXCITE_OFF || cfg->amplitude_a <= 0.0f) {
        st->excite_cfg.mode = ODE_EXCITE_OFF;
        st->excite_running = 0u;
        return;
    }

    st->excite_cfg = *cfg;
    float fs = ode_maxf(st->params.f_pwm_hz, 100.0f);
    float f0 = ode_clampf(cfg->f_start_hz, 0.5f, 0.40f * fs);
    float f1 = ode_clampf(cfg->f_end_hz, f0, 0.45f * fs);
    float dur = ode_maxf(cfg->duration_s, 1.0f / fs);
    uint32_t total = (uint32_t)(dur * fs + 0.5f);
    if (total < 1u) {
        total = 1u;
    }

    st->excite_cfg.f_start_hz = f0;
    st->excite_cfg.f_end_hz   = f1;
    st->excite_step           = 0u;
    st->excite_total_steps    = total;
    st->excite_phase          = 0.0f;
    st->excite_curr_freq      = f0;
    st->excite_running        = 1u;

    if (cfg->mode == ODE_EXCITE_CHIRP_LOG) {
        float ln_ratio = ode_logf_pos(f1 / f0);
        st->excite_freq_mul = ode_expf_safe(ln_ratio / (float)total);
    } else {
        st->excite_freq_mul = 1.0f;
    }

    if (cfg->mode == ODE_EXCITE_MULTISINE) {
        float ln_ratio = ode_logf_pos(f1 / f0);
        float inv_n = 1.0f / (float)ODE_FOC_MULTISINE_TONES;
        /* Schroeder phases minimize crest factor (~1.7x RMS) */
        for (uint32_t m = 0u; m < ODE_FOC_MULTISINE_TONES; ++m) {
            float frac = (float)m / (float)(ODE_FOC_MULTISINE_TONES - 1u);
            float fm = f0 * ode_expf_safe(ln_ratio * frac);
            st->excite_ms_dphi[m] = ODE_TWO_PI * fm * st->gains.dt_s;
            float mf = (float)m;
            float schroeder = -ODE_PI * mf * (mf + 1.0f) * inv_n;
            st->excite_ms_phase[m] = ode_wrap_2pi(schroeder);
        }
        /* Normalize so combined peak stays near amplitude_a */
        st->excite_ms_scale = cfg->amplitude_a / (0.65f * (float)ODE_FOC_MULTISINE_TONES);
    }
}

static void ode_excite_step(OdeFocState *st,
                            float *sig_out,
                            float *freq_out,
                            uint8_t *active_out) {
    if (!st->excite_running || st->excite_cfg.mode == ODE_EXCITE_OFF) {
        *sig_out = 0.0f;
        *freq_out = 0.0f;
        *active_out = 0u;
        return;
    }

    float dt = st->gains.dt_s;
    float sig = 0.0f;
    float freq = st->excite_curr_freq;

    if (st->excite_cfg.mode == ODE_EXCITE_CHIRP_LINEAR) {
        float frac = (float)st->excite_step / (float)st->excite_total_steps;
        freq = st->excite_cfg.f_start_hz +
               (st->excite_cfg.f_end_hz - st->excite_cfg.f_start_hz) * frac;
        float s = 0.0f, c = 1.0f;
        foc_sincosf(st->excite_phase, &s, &c);
        sig = st->excite_cfg.amplitude_a * s;
        st->excite_phase = ode_wrap_2pi(st->excite_phase + ODE_TWO_PI * freq * dt);
        st->excite_curr_freq = freq;
    } else if (st->excite_cfg.mode == ODE_EXCITE_CHIRP_LOG) {
        float s = 0.0f, c = 1.0f;
        foc_sincosf(st->excite_phase, &s, &c);
        sig = st->excite_cfg.amplitude_a * s;
        st->excite_phase = ode_wrap_2pi(st->excite_phase + ODE_TWO_PI * freq * dt);
        st->excite_curr_freq *= st->excite_freq_mul;
    } else if (st->excite_cfg.mode == ODE_EXCITE_MULTISINE) {
        float acc = 0.0f;
        for (uint32_t m = 0u; m < ODE_FOC_MULTISINE_TONES; ++m) {
            float s = 0.0f, c = 1.0f;
            foc_sincosf(st->excite_ms_phase[m], &s, &c);
            acc += s;
            st->excite_ms_phase[m] = ode_wrap_2pi(st->excite_ms_phase[m] +
                                                  st->excite_ms_dphi[m]);
        }
        sig = ode_clampf(acc * st->excite_ms_scale,
                         -st->excite_cfg.amplitude_a,
                          st->excite_cfg.amplitude_a);
        freq = 0.5f * (st->excite_cfg.f_start_hz + st->excite_cfg.f_end_hz);
    }

    st->excite_step++;
    if (st->excite_step >= st->excite_total_steps) {
        if (st->excite_cfg.repeat) {
            st->excite_step = 0u;
            st->excite_curr_freq = st->excite_cfg.f_start_hz;
        } else {
            st->excite_running = 0u;
        }
    }

    *sig_out = sig;
    *freq_out = freq;
    *active_out = 1u;
}

/* --------------------------------------------------------------------------
 * Encoder Tracking PLL & Sensorless HFI + Active-Flux Observer (CTL-06)
 * -------------------------------------------------------------------------- */

static void ode_update_encoder_observer(OdeFocState *st,
                                        float theta_enc_rad,
                                        uint8_t enc_valid) {
    if (!enc_valid) {
        return;
    }
    float dt = st->gains.dt_s;
    float th = ode_wrap_2pi(theta_enc_rad);
    if (!st->enc_pll_init) {
        st->enc_theta_est = th;
        st->enc_omega_est = 0.0f;
        st->enc_pll_init  = 1u;
        return;
    }
    /* Mechanical angle tracking PLL (~240 Hz bandwidth, zeta = 0.8) */
    float err = ode_wrap_pi(th - st->enc_theta_est);
    const float w_n = 1500.0f;
    const float kp = 2.0f * 0.8f * w_n;
    const float ki = w_n * w_n;
    st->enc_omega_est += ki * err * dt;
    st->enc_omega_est = ode_clampf(st->enc_omega_est, -3000.0f, 3000.0f);
    st->enc_theta_est = ode_wrap_2pi(st->enc_theta_est +
                                     (st->enc_omega_est + kp * err) * dt);
}

/* --------------------------------------------------------------------------
 * Main 20 kHz FOC ISR Step (CTL-01, CTL-02, CTL-03, CTL-05..08, NN-08)
 * -------------------------------------------------------------------------- */

void foc_core_step(OdeFocState         *st,
                   const OdeFocSensors *sensors,
                   const OdeFocCmd     *cmd,
                   OdeFocOutputs       *out) {
    const OdeFocParams *p = &st->params;
    const OdeFocGains  *g = &st->gains;
    float dt = g->dt_s;

    memset(out, 0, sizeof(*out));
    st->step_count++;

    /* ----------------------------------------------------------------------
     * 1. Fault detection & protection latch (using ONLY OdeFocSensors)
     * ---------------------------------------------------------------------- */
    uint32_t new_faults = ODE_FAULT_NONE;
    if (sensors->fault_flags != ODE_FAULT_NONE) {
        new_faults |= sensors->fault_flags | ODE_FAULT_EXTERNAL_HW;
    }

    float i_trip = p->i_max_a * p->i_trip_mult;
    if (ode_fabsf(sensors->ia) > i_trip ||
        ode_fabsf(sensors->ib) > i_trip ||
        ode_fabsf(sensors->ic) > i_trip) {
        new_faults |= ODE_FAULT_OVERCURRENT;
    }
    if (sensors->vdc_v > p->v_dc_nom_v * p->v_dc_over_mult) {
        new_faults |= ODE_FAULT_OVERVOLTAGE;
    }
    if (cmd->mode != ODE_MODE_SAFE_OFF &&
        sensors->vdc_v < p->v_dc_nom_v * p->v_dc_under_mult) {
        new_faults |= ODE_FAULT_UNDERVOLTAGE;
    }
    if (sensors->t_winding_c > p->t_winding_trip_c) {
        new_faults |= ODE_FAULT_OVERTEMP_WINDING;
    }
    if (sensors->t_mag_nn_est_c > p->t_magnet_trip_c) {
        new_faults |= ODE_FAULT_OVERTEMP_MAGNET;
    }

    uint8_t use_sensorless = (cmd->enc_enabled == 0u) ? 1u : 0u;
    if (cmd->enc_enabled && !sensors->enc_valid) {
        if (cmd->sensorless_fallback) {
            use_sensorless = 1u;
        } else {
            new_faults |= ODE_FAULT_ENCODER;
        }
    }

    st->fault_latched |= new_faults;
    out->fault_latched = st->fault_latched;
    out->using_sensorless = use_sensorless;

    /* ----------------------------------------------------------------------
     * 2. NN Magnet-Temperature Derating (NN-08, VIS-06)
     * ---------------------------------------------------------------------- */
    float derate_factor = 1.0f;
    uint8_t derating_active = 0u;
    if (sensors->t_mag_nn_est_c > p->derate_start_c) {
        derating_active = 1u;
        float span = ode_maxf(p->derate_max_c - p->derate_start_c, 1.0e-3f);
        float frac = ode_clampf((sensors->t_mag_nn_est_c - p->derate_start_c) / span,
                                0.0f, 1.0f);
        derate_factor = 1.0f - (1.0f - p->derate_min_frac) * frac;
    }
    float t_lim_nm = g->t_max_nom_nm * derate_factor;
    out->derate_factor   = derate_factor;
    out->derating_active = derating_active;
    out->torque_lim_nm   = t_lim_nm;

    /* ----------------------------------------------------------------------
     * 3. Clarke transform & observer updates (always run for live telemetry)
     * ---------------------------------------------------------------------- */
    float i_alpha = 0.0f;
    float i_beta  = 0.0f;
    foc_clarke(sensors->ia, sensors->ib, sensors->ic, &i_alpha, &i_beta);

    ode_update_encoder_observer(st, sensors->theta_enc_rad, sensors->enc_valid);
    float pp = (float)p->pole_pairs;
    float theta_el_enc = ode_wrap_2pi(sensors->theta_enc_rad * pp);
    float omega_el_enc = st->enc_omega_est * pp;

    /* Sensorless observer frame Park transform (before PLL update) */
    float sin_sl = 0.0f, cos_sl = 1.0f;
    foc_sincosf(st->sl_theta_el, &sin_sl, &cos_sl);
    float id_sl = 0.0f, iq_sl = 0.0f;
    foc_park(i_alpha, i_beta, sin_sl, cos_sl, &id_sl, &iq_sl);

    /* HFI-to-Active-Flux smooth blend factor driven by filtered speed (no chatter) */
    float w_sl_abs = ode_fabsf(st->sl_omega_filt);
    float blend_span = ode_maxf(p->sensorless_blend_hi - p->sensorless_blend_lo, 1.0f);
    float blend = ode_clampf((w_sl_abs - p->sensorless_blend_lo) / blend_span,
                             0.0f, 1.0f);

    /* Active-Flux observer in stationary alpha-beta (Boldea IPMSM observer)
     * Uses 1-sample shadow-register aligned voltage (prev_v_*_2) matching PWM ZOH. */
    {
        /* Current-model flux in estimated rotor frame */
        float psi_d_cm = p->ld_h * id_sl + p->psi_pm_wb;
        float psi_q_cm = p->lq_h * iq_sl;
        float psi_a_cm = 0.0f, psi_b_cm = 0.0f;
        foc_inv_park(psi_d_cm, psi_q_cm, sin_sl, cos_sl, &psi_a_cm, &psi_b_cm);

        /* Closed-loop stator flux integration */
        float dpsi_a = st->prev_v_alpha_2 - p->rs_ohm * i_alpha +
                       p->af_gamma_rad_s * (psi_a_cm - st->af_psi_alpha);
        float dpsi_b = st->prev_v_beta_2 - p->rs_ohm * i_beta +
                       p->af_gamma_rad_s * (psi_b_cm - st->af_psi_beta);
        st->af_psi_alpha += dpsi_a * dt;
        st->af_psi_beta  += dpsi_b * dt;
    }

    float psi_af_a = st->af_psi_alpha - p->lq_h * i_alpha;
    float psi_af_b = st->af_psi_beta  - p->lq_h * i_beta;
    float psi_af_mag = foc_sqrtf(psi_af_a * psi_af_a + psi_af_b * psi_af_b);
    float e_af = (-psi_af_a * sin_sl + psi_af_b * cos_sl) /
                 ode_maxf(psi_af_mag, 0.015f);
    e_af = ode_clampf(e_af, -1.0f, 1.0f);

    /* HFI synchronous carrier phase & half-period comb demodulation (VIS-05, VAL-08) */
    float hfi_sin = 0.0f, hfi_cos = 1.0f;
    foc_sincosf(st->hfi_phase, &hfi_sin, &hfi_cos);
    /* Demodulation reference aligned to 1.5-sample digital PWM + ZOH lag */
    float demod_sin = 0.0f, demod_cos = 1.0f;
    foc_sincosf(st->hfi_phase - 1.5f * g->hfi_dphi, &demod_sin, &demod_cos);

    float v_hf_eff = 0.0f;
    float hfi_demod_lpf = 0.0f;
    float e_hfi = 0.0f;
    float id_comb_fund = id_sl;
    float iq_comb_fund = iq_sl;
    uint8_t hfi_inject_on = (use_sensorless &&
                             cmd->mode != ODE_MODE_SAFE_OFF &&
                             st->fault_latched == ODE_FAULT_NONE &&
                             blend < 0.999f) ? 1u : 0u;

    if (hfi_inject_on) {
        v_hf_eff = p->hfi_voltage_v * (1.0f - blend);

        /* Half-period comb separation (exact -inf dB notch at f_hf, zero IIR ringing):
         *   i_fund = 0.5 * (i[k] + i[k - N/2])  -> removes 1 kHz HFI from current PI
         *   iq_hf  = 0.5 * (iq[k] - iq[k - N/2])-> extracts 1 kHz HFI with 0 DC leak */
        uint32_t hp = g->hfi_half_period;
        uint32_t idx = st->hfi_comb_idx;
        float id_old = st->hfi_id_hist[idx];
        float iq_old = st->hfi_iq_hist[idx];
        st->hfi_id_hist[idx] = id_sl;
        st->hfi_iq_hist[idx] = iq_sl;
        st->hfi_comb_idx = (idx + 1u) % hp;

        if (st->hfi_comb_primed < hp) {
            st->hfi_comb_primed++;
        } else {
            id_comb_fund = 0.5f * (id_sl + id_old);
            iq_comb_fund = 0.5f * (iq_sl + iq_old);
            float iq_hf  = 0.5f * (iq_sl - iq_old);

            /* Synchronous lock-in demodulation: iq_hf * sin(w_hf * t - lag) */
            float demod_raw = iq_hf * demod_sin;

            /* 2nd-order Butterworth LPF strips 2*w_hf component */
            hfi_demod_lpf = ode_biquad_step(demod_raw,
                                            g->hfi_lpf_b0, g->hfi_lpf_b1, g->hfi_lpf_b2,
                                            g->hfi_lpf_a1, g->hfi_lpf_a2,
                                            &st->hfi_lpf_z1, &st->hfi_lpf_z2);

            float gain_eff = g->hfi_gain_a_per_rad * (1.0f - blend);
            if (ode_fabsf(gain_eff) > 1.0e-4f) {
                e_hfi = ode_clampf(hfi_demod_lpf / gain_eff, -1.0f, 1.0f);
            }
        }
    } else {
        st->hfi_lpf_z1 = 0.0f;
        st->hfi_lpf_z2 = 0.0f;
        st->hfi_comb_idx = 0u;
        st->hfi_comb_primed = 0u;
    }

    /* Update unified sensorless PI-PLL or keep synced to healthy encoder */
    if (use_sensorless) {
        float e_total = (1.0f - blend) * e_hfi + blend * e_af;
        st->sl_pll_int += g->pll_ki * e_total * dt;
        st->sl_pll_int = ode_clampf(st->sl_pll_int, -12000.0f, 12000.0f);
        st->sl_omega_el = ode_clampf(st->sl_pll_int + g->pll_kp * e_total,
                                     -12000.0f, 12000.0f);
        st->sl_theta_el = ode_wrap_2pi(st->sl_theta_el + st->sl_omega_el * dt);
        /* Smooth speed estimate (from PLL integrator, ~180 Hz LPF) for speed PI & blend */
        float alpha_w = ode_clampf(ODE_TWO_PI * 180.0f * dt, 0.01f, 0.35f);
        st->sl_omega_filt += alpha_w * (st->sl_pll_int - st->sl_omega_filt);
    } else if (sensors->enc_valid) {
        /* Warm-sync sensorless state for bumpless fallback on encoder fault */
        st->sl_theta_el   = theta_el_enc;
        st->sl_omega_el   = omega_el_enc;
        st->sl_pll_int    = omega_el_enc;
        st->sl_omega_filt = omega_el_enc;
        /* Keep active-flux synchronized during encoder mode */
        float sin_e = 0.0f, cos_e = 1.0f;
        foc_sincosf(theta_el_enc, &sin_e, &cos_e);
        float id_e = 0.0f, iq_e = 0.0f;
        foc_park(i_alpha, i_beta, sin_e, cos_e, &id_e, &iq_e);
        float psid = p->ld_h * id_e + p->psi_pm_wb;
        float psiq = p->lq_h * iq_e;
        foc_inv_park(psid, psiq, sin_e, cos_e, &st->af_psi_alpha, &st->af_psi_beta);
    }

    /* Select active control angle & smooth speed (never feed raw PLL kp spike to speed PI) */
    float theta_ctrl = use_sensorless ? st->sl_theta_el : theta_el_enc;
    float omega_el_ctrl = use_sensorless ? st->sl_omega_filt : omega_el_enc;
    float omega_mech_ctrl = (pp > 0.0f) ? (omega_el_ctrl / pp) : 0.0f;

    out->theta_est      = st->sl_theta_el;
    out->omega_est      = st->sl_omega_filt;
    out->theta_ctrl     = theta_ctrl;
    out->omega_mech_est = omega_mech_ctrl;
    out->hfi_demod      = hfi_demod_lpf;
    out->hfi_blend      = blend;

    /* ----------------------------------------------------------------------
     * 4. Park transform in active control frame
     * ---------------------------------------------------------------------- */
    float sin_t = 0.0f, cos_t = 1.0f;
    foc_sincosf(theta_ctrl, &sin_t, &cos_t);
    float id_meas = 0.0f, iq_meas = 0.0f;
    foc_park(i_alpha, i_beta, sin_t, cos_t, &id_meas, &iq_meas);

    out->id_meas = id_meas;
    out->iq_meas = iq_meas;
    out->torque_est_nm = 1.5f * pp * (p->psi_pm_wb * iq_meas +
                                      (p->ld_h - p->lq_h) * id_meas * iq_meas);

    /* ----------------------------------------------------------------------
     * 5. SAFE_OFF or Fault Trip Handling (CTL-05)
     * ---------------------------------------------------------------------- */
    if (cmd->mode == ODE_MODE_SAFE_OFF || st->fault_latched != ODE_FAULT_NONE) {
        st->int_d = 0.0f;
        st->int_q = 0.0f;
        st->int_w = 0.0f;
        st->vf_omega_el = 0.0f;
        st->hfi_comb_idx = 0u;
        st->hfi_comb_primed = 0u;
        ode_reset_delay_buffer(st);
        st->prev_v_alpha_1 = 0.0f;
        st->prev_v_beta_1  = 0.0f;
        st->prev_v_alpha_2 = 0.0f;
        st->prev_v_beta_2  = 0.0f;

        out->da         = 0.5f;
        out->db         = 0.5f;
        out->dc         = 0.5f;
        out->pwm_enable = 0u;
        out->hfi_carrier = 0.0f;
        return;
    }

    /* ----------------------------------------------------------------------
     * 6. Open-Loop V/f Mode (CTL-05, slew-rate ramped for synchronous lock)
     * ---------------------------------------------------------------------- */
    if (cmd->mode == ODE_MODE_OPEN_LOOP_VF) {
        float w_el_target = cmd->omega_ref_rad_s * pp;
        const float max_slew_el = 600.0f * dt; /* 600 rad/s^2 el = 150 rad/s^2 mech */
        float dw = ode_clampf(w_el_target - st->vf_omega_el, -max_slew_el, max_slew_el);
        st->vf_omega_el += dw;
        float w_el_cmd = st->vf_omega_el;

        st->vf_theta_el = ode_wrap_2pi(st->vf_theta_el + w_el_cmd * dt);
        float s_vf = 0.0f, c_vf = 1.0f;
        foc_sincosf(st->vf_theta_el, &s_vf, &c_vf);

        float v_max_eff = p->v_max_margin * sensors->vdc_v * ODE_INV_SQRT3;
        float sign_w = (w_el_cmd >= 0.0f) ? 1.0f : -1.0f;
        float vq_vf = sign_w * ode_minf(p->vf_v_boost_v +
                                        p->vf_v_per_rad_s * ode_fabsf(w_el_cmd),
                                        v_max_eff);
        float va_vf = 0.0f, vb_vf = 0.0f;
        foc_inv_park(0.0f, vq_vf, s_vf, c_vf, &va_vf, &vb_vf);

        float da_vf = 0.5f, db_vf = 0.5f, dc_vf = 0.5f;
        foc_svpwm(va_vf, vb_vf, sensors->vdc_v, &da_vf, &db_vf, &dc_vf);

        st->prev_v_alpha_2 = st->prev_v_alpha_1;
        st->prev_v_beta_2  = st->prev_v_beta_1;
        st->prev_v_alpha_1 = va_vf;
        st->prev_v_beta_1  = vb_vf;
        out->vd_cmd     = 0.0f;
        out->vq_cmd     = vq_vf;
        out->v_alpha    = va_vf;
        out->v_beta     = vb_vf;
        out->da         = da_vf;
        out->db         = db_vf;
        out->dc         = dc_vf;
        out->pwm_enable = 1u;
        out->theta_ctrl = st->vf_theta_el;
        return;
    }

    /* ----------------------------------------------------------------------
     * 7. Outer Speed Loop (ODE_MODE_SPEED) or Direct Torque (ODE_MODE_TORQUE)
     * ---------------------------------------------------------------------- */
    float torque_cmd = 0.0f;
    if (cmd->mode == ODE_MODE_SPEED) {
        float err_w = cmd->omega_ref_rad_s - omega_mech_ctrl;
        float t_unsat = g->kp_w * err_w + st->int_w;
        float t_sat = ode_clampf(t_unsat, -t_lim_nm, t_lim_nm);
        st->int_w += g->ki_w * err_w * dt + g->kb_w_dt * (t_sat - t_unsat);
        st->int_w = ode_clampf(st->int_w, -t_lim_nm, t_lim_nm);
        torque_cmd = t_sat;
    } else {
        /* ODE_MODE_TORQUE */
        st->int_w = 0.0f;
        torque_cmd = ode_clampf(cmd->torque_ref_nm, -t_lim_nm, t_lim_nm);
    }

    /* ----------------------------------------------------------------------
     * 8. MTPA + Voltage-Ellipse Field Weakening + Current Limit Circle (CTL-03)
     * ---------------------------------------------------------------------- */
    float id_ref = 0.0f;
    float iq_ref = 0.0f;
    uint8_t fw_active = 0u;
    foc_calc_mtpa_fw(p, torque_cmd, omega_el_ctrl, sensors->vdc_v,
                     &id_ref, &iq_ref, &fw_active);

    /* ----------------------------------------------------------------------
     * 9. Synchronized Chirp / Multisine Excitation added to iq_ref (CTL-08)
     * ---------------------------------------------------------------------- */
    float exc_sig = 0.0f;
    float exc_freq = 0.0f;
    uint8_t exc_active = 0u;
    ode_excite_step(st, &exc_sig, &exc_freq, &exc_active);

    iq_ref += exc_sig;
    /* Re-enforce current limit circle after adding excitation */
    float i_ref_sq = id_ref * id_ref + iq_ref * iq_ref;
    if (i_ref_sq > p->i_max_a * p->i_max_a) {
        float max_iq = foc_sqrtf(ode_maxf(0.0f, p->i_max_a * p->i_max_a - id_ref * id_ref));
        iq_ref = ode_clampf(iq_ref, -max_iq, max_iq);
    }

    out->id_ref        = id_ref;
    out->iq_ref        = iq_ref;
    out->fw_active     = fw_active;
    out->excite_signal = exc_sig;
    out->excite_freq_hz = exc_freq;
    out->excite_active = exc_active;

    /* ----------------------------------------------------------------------
     * 10. HFI Half-Period Comb Feedback & Carrier Generation
     * ---------------------------------------------------------------------- */
    float id_fb = id_meas;
    float iq_fb = iq_meas;
    float hfi_carrier = 0.0f;
    float pi_bw_scale = 1.0f;

    if (hfi_inject_on) {
        /* Blend comb-notched fundamental feedback (0 at f_hf, 5-sample group delay)
         * smoothly back to raw feedback as HFI fades into Active-Flux. */
        float w_hfi = 1.0f - blend;
        id_fb = w_hfi * id_comb_fund + blend * id_meas;
        iq_fb = w_hfi * iq_comb_fund + blend * iq_meas;
        /* Scale current loop bandwidth to ~250 Hz during comb active (>60 deg PM) */
        pi_bw_scale = 0.25f * w_hfi + 1.0f * blend;

        hfi_carrier = v_hf_eff * hfi_cos;
        st->hfi_phase = ode_wrap_2pi(st->hfi_phase + g->hfi_dphi);
    }
    out->hfi_carrier = hfi_carrier;

    /* ----------------------------------------------------------------------
     * 11. d/q Current PI Controllers + Decoupling + Back-Calc Anti-Windup
     * ---------------------------------------------------------------------- */
    float err_d = id_ref - id_fb;
    float err_q = iq_ref - iq_fb;

    float v_ff_d = 0.0f;
    float v_ff_q = 0.0f;
    if (cmd->decoupling_enabled) {
        v_ff_d = -omega_el_ctrl * p->lq_h * iq_fb;
        v_ff_q =  omega_el_ctrl * (p->ld_h * id_fb + p->psi_pm_wb);
    }

    float kp_d_eff = g->kp_d * pi_bw_scale;
    float ki_d_eff = g->ki_d * pi_bw_scale;
    float kp_q_eff = g->kp_q * pi_bw_scale;
    float ki_q_eff = g->ki_q * pi_bw_scale;

    float vd_unsat = kp_d_eff * err_d + st->int_d + v_ff_d;
    float vq_unsat = kp_q_eff * err_q + st->int_q + v_ff_q;

    /* Reserve carrier headroom if HFI is active, saturate radially to Vdc/sqrt(3) */
    float v_lim_total = ode_maxf(sensors->vdc_v, 1.0f) * ODE_INV_SQRT3;
    float v_lim_pi = ode_maxf(v_lim_total - ode_fabsf(v_hf_eff), 1.0f);

    float vd_sat = vd_unsat;
    float vq_sat = vq_unsat;
    float v_sq = vd_unsat * vd_unsat + vq_unsat * vq_unsat;
    if (v_sq > v_lim_pi * v_lim_pi) {
        float scale = v_lim_pi / foc_sqrtf(v_sq);
        vd_sat = vd_unsat * scale;
        vq_sat = vq_unsat * scale;
    }

    /* Back-calculation anti-windup integrator update (T_t = Kp / Ki = L / Rs) */
    st->int_d += ki_d_eff * err_d * dt + g->kb_d_dt * (vd_sat - vd_unsat);
    st->int_q += ki_q_eff * err_q * dt + g->kb_q_dt * (vq_sat - vq_unsat);
    st->int_d = ode_clampf(st->int_d, -v_lim_total, v_lim_total);
    st->int_q = ode_clampf(st->int_q, -v_lim_total, v_lim_total);

    /* Add HF carrier on estimated d-axis after PI saturation */
    float vd_cmd = vd_sat + hfi_carrier;
    float vq_cmd = vq_sat;

    /* ----------------------------------------------------------------------
     * 12. Inverse Park (with 1.5*Ts digital PWM angle-lead compensation) ->
     *     SVPWM -> Extra Dead-Time Delay Buffer (CTL-07)
     * ---------------------------------------------------------------------- */
    float theta_inv = ode_wrap_2pi(theta_ctrl + 1.5f * omega_el_ctrl * dt);
    float sin_inv = 0.0f, cos_inv = 1.0f;
    foc_sincosf(theta_inv, &sin_inv, &cos_inv);

    float v_alpha_now = 0.0f;
    float v_beta_now  = 0.0f;
    foc_inv_park(vd_cmd, vq_cmd, sin_inv, cos_inv, &v_alpha_now, &v_beta_now);

    float da_now = 0.5f, db_now = 0.5f, dc_now = 0.5f;
    foc_svpwm(v_alpha_now, v_beta_now, sensors->vdc_v, &da_now, &db_now, &dc_now);

    uint32_t wr = st->delay_wr_idx;
    st->delay_da[wr] = da_now;
    st->delay_db[wr] = db_now;
    st->delay_dc[wr] = dc_now;
    st->delay_va[wr] = v_alpha_now;
    st->delay_vb[wr] = v_beta_now;

    uint32_t delay_n = (uint32_t)cmd->extra_delay_steps;
    if (delay_n > ODE_FOC_MAX_DELAY_STEPS) {
        delay_n = ODE_FOC_MAX_DELAY_STEPS;
    }
    uint32_t rd = (wr + ODE_FOC_DELAY_BUF_LEN - delay_n) % ODE_FOC_DELAY_BUF_LEN;
    st->delay_wr_idx = (wr + 1u) % ODE_FOC_DELAY_BUF_LEN;

    float v_alpha_out = st->delay_va[rd];
    float v_beta_out  = st->delay_vb[rd];

    /* Pipeline applied stator voltage to match 1-sample PWM shadow-register lag */
    st->prev_v_alpha_2 = st->prev_v_alpha_1;
    st->prev_v_beta_2  = st->prev_v_beta_1;
    st->prev_v_alpha_1 = v_alpha_out;
    st->prev_v_beta_1  = v_beta_out;

    out->vd_cmd     = vd_cmd;
    out->vq_cmd     = vq_cmd;
    out->v_alpha    = v_alpha_out;
    out->v_beta     = v_beta_out;
    out->da         = st->delay_da[rd];
    out->db         = st->delay_db[rd];
    out->dc         = st->delay_dc[rd];
    out->pwm_enable = 1u;
}
