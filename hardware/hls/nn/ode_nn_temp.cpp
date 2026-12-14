// SPDX-License-Identifier: MIT
/*
 * Ocean Drive E — Quantized Virtual Temperature Neural Network Vitis HLS IP
 * Target Device : AMD Kria KV260 (xck26-sfvc784-2LV-c), Vitis HLS 2026.2
 * PL Clock      : clk_pl_0 @ 142.857143 MHz (7.000 ns period; ARC-02, ARC-05)
 *
 * Implements:
 *   1. Dual-mode input path:
 *      - Direct pre-normalized ap_fixed<16,6> feature vector via AXI-Lite FEAT_PAIR0..7
 *        (ODE_NN_CTRL_FEAT_DIRECT=1) for 0-LSB deterministic golden-vector verification (NN-06).
 *      - Live autonomous PL / host-injected raw electrical inputs (id, iq, ud, uq, omega_m,
 *        V_dc, T_amb, T_coolant) with on-chip multi-timescale EWMA filter bank
 *        (tau = 15 s, 90 s, 300 s, 600 s) and fixed-point z-score normalization (NN-01).
 *   2. Quantized fixed-point 16 -> 24 -> 16 -> 2 ReLU MLP (NN-02, NN-03, NN-05):
 *      - Inputs / weights / biases : ap_fixed<16, 6, AP_TRN, AP_SAT>
 *      - Hidden ReLU activations   : ap_fixed<20, 9, AP_TRN, AP_SAT>
 *      - Accumulators              : ap_fixed<36, 16> (L1), ap_fixed<40, 19> (L2/L3)
 *      - Outputs                   : T_magnet_est & T_winding_est in Q8.8 (AXI) & Q8.7 (PL wire)
 *   3. Hardware linear torque derating unit (NN-08, zero-divider reciprocal LUT):
 *      - Linear derate from 1.0 (0xFFFF) at T_warn (default 140 C) down to 0.2 (13107)
 *        at T_crit (default 160 C), asserting ODE_NN_STAT_DERATING (bit 5) to ode_timebase64.
 *   4. Hardware PL cycle latency counter latched from ode_timebase64/time64_out (ARC-05).
 */

#include "ode_nn_temp.h"

static inline ode_feat_t raw_q10_to_fx(int16_t raw) {
#pragma HLS INLINE
    ode_feat_t v;
    v.range(15, 0) = (ap_int<16>)raw;
    return v;
}

static inline int16_t clamp_i16(int32_t v) {
#pragma HLS INLINE
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

/* ============================================================================
 * NN-08: Zero-Divider Hardware Linear Thermal Derating Unit (1-cycle slope)
 *   T <= T_warn              -> scale = 0xFFFF (1.0000)
 *   T_warn < T < T_crit      -> linear ramp 1.0 -> 0.2 (0xFFFF -> 13107)
 *   T >= T_crit              -> scale = 13107  (0.2000 limp-home floor)
 * Reciprocal LUT entry d (1..64 deg C span): round(52428 * 65536 / (d * 256))
 * ============================================================================ */
static uint16_t compute_single_channel_derate(
    int32_t t_q8_8,
    int32_t t_warn_q8_8,
    int32_t t_crit_q8_8
) {
#pragma HLS INLINE off
    static const uint32_t DERATE_RECIP_Q16[65] = {
        13421568u, 13421568u,  6710784u,  4473856u,  3355392u,
         2684314u,  2236928u,  1917367u,  1677696u,  1491285u,
         1342157u,  1220143u,  1118464u,  1032428u,   958683u,
          894771u,   838848u,   789504u,   745643u,   706398u,
          671078u,   639122u,   610071u,   583546u,   559232u,
          536863u,   516214u,   497095u,   479342u,   462813u,
          447386u,   432954u,   419424u,   406714u,   394752u,
          383473u,   372821u,   362745u,   353199u,   344143u,
          335539u,   327355u,   319561u,   312129u,   305036u,
          298257u,   291773u,   285565u,   279616u,   273910u,
          268431u,   263168u,   258107u,   253237u,   248548u,
          244029u,   239671u,   235466u,   231406u,   227484u,
          223693u,   220026u,   216477u,   213041u,   209712u
    };
#pragma HLS BIND_STORAGE variable=DERATE_RECIP_Q16 type=rom_1p impl=lutram

    if (t_q8_8 <= t_warn_q8_8) {
        return (uint16_t)ODE_NN_DERATE_FULL_Q0_16;
    }
    if (t_q8_8 >= t_crit_q8_8) {
        return (uint16_t)ODE_NN_DERATE_FLOOR_Q0_16;
    }
    int32_t span = t_crit_q8_8 - t_warn_q8_8;
    if (span <= 0) {
        return (uint16_t)ODE_NN_DERATE_FLOOR_Q0_16;
    }
    int32_t span_deg = (span + 128) >> 8;
    if (span_deg < 1)  span_deg = 1;
    if (span_deg > 64) span_deg = 64;

    uint32_t excess = (uint32_t)(t_q8_8 - t_warn_q8_8);
    uint64_t prod   = (uint64_t)excess * (uint64_t)DERATE_RECIP_Q16[span_deg];
    uint32_t drop   = (uint32_t)((prod + 32768ULL) >> 16);
    if (drop >= ODE_NN_DERATE_SPAN_Q0_16) {
        return (uint16_t)ODE_NN_DERATE_FLOOR_Q0_16;
    }
    return (uint16_t)(ODE_NN_DERATE_FULL_Q0_16 - drop);
}

void ode_nn_compute_derating(
    int32_t   t_mag_q8_8,
    int32_t   t_wnd_q8_8,
    int32_t   t_warn_mag_q8_8,
    int32_t   t_crit_mag_q8_8,
    int32_t   t_warn_wnd_q8_8,
    int32_t   t_crit_wnd_q8_8,
    bool      derate_en,
    uint16_t *derate_scale_q0_16,
    uint16_t *derate_status_bits
) {
#pragma HLS INLINE
#pragma HLS ALLOCATION function instances=compute_single_channel_derate limit=1
    /* Q8.8 temperatures in [-512, +511] deg C fit exactly in signed 18-bit */
    ap_int<18> tm_q8  = (ap_int<18>)t_mag_q8_8;
    ap_int<18> tw_q8  = (ap_int<18>)t_wnd_q8_8;
    ap_int<18> wm_in  = (ap_int<18>)t_warn_mag_q8_8;
    ap_int<18> cm_in  = (ap_int<18>)t_crit_mag_q8_8;
    ap_int<18> ww_in  = (ap_int<18>)t_warn_wnd_q8_8;
    ap_int<18> cw_in  = (ap_int<18>)t_crit_wnd_q8_8;

    ap_int<18> eff_warn_mag = (wm_in > 0) ? wm_in : (ap_int<18>)ODE_NN_DEFAULT_T_WARN_MAG;
    ap_int<18> eff_crit_mag = (cm_in > 0) ? cm_in : (ap_int<18>)ODE_NN_DEFAULT_T_CRIT_MAG;
    ap_int<18> eff_warn_wnd = (ww_in > 0) ? ww_in : (ap_int<18>)ODE_NN_DEFAULT_T_WARN_WND;
    ap_int<18> eff_crit_wnd = (cw_in > 0) ? cw_in : (ap_int<18>)ODE_NN_DEFAULT_T_CRIT_WND;

    uint16_t status = (uint16_t)ODE_NN_STAT_READY;
    if (tm_q8 >= eff_warn_mag) status |= (uint16_t)ODE_NN_STAT_MAG_WARN;
    if (tm_q8 >= eff_crit_mag) status |= (uint16_t)ODE_NN_STAT_MAG_CRIT;
    if (tw_q8 >= eff_warn_wnd) status |= (uint16_t)ODE_NN_STAT_WND_WARN;
    if (tw_q8 >= eff_crit_wnd) status |= (uint16_t)ODE_NN_STAT_WND_CRIT;

    uint16_t scale_mag = compute_single_channel_derate((int32_t)tm_q8, (int32_t)eff_warn_mag, (int32_t)eff_crit_mag);
    uint16_t scale_wnd = compute_single_channel_derate((int32_t)tw_q8, (int32_t)eff_warn_wnd, (int32_t)eff_crit_wnd);
    uint16_t scale_eff = (scale_mag < scale_wnd) ? scale_mag : scale_wnd;

    if (derate_en) {
        if (scale_eff < (uint16_t)ODE_NN_DERATE_FULL_Q0_16) {
            status |= (uint16_t)ODE_NN_STAT_DERATING;
        }
        *derate_scale_q0_16 = scale_eff;
    } else {
        *derate_scale_q0_16 = (uint16_t)ODE_NN_DERATE_FULL_Q0_16;
    }
    *derate_status_bits = status;
}

/* ============================================================================
 * Fused On-Chip Multi-Timescale EWMA & Z-Score Preprocessor (NN-01)
 * Single 16-iteration II=1 loop (~22 cycles, <= 6 DSP48E2, 0 BRAM).
 * ============================================================================ */
static void ode_nn_preprocess_ewma(
    int32_t    id_q16,
    int32_t    iq_q16,
    int32_t    ud_q16,
    int32_t    uq_q16,
    int32_t    omega_q16,
    int32_t    t_amb_q8_8,
    int32_t    t_cool_q8_8,
    bool       reset_state,
    int32_t    ewma_state[ODE_NN_N_IN],
    ode_feat_t x_out[ODE_NN_N_IN]
) {
#pragma HLS INLINE off
    /* Per-feature EWMA alpha in Q0.16 (0 = instantaneous passthrough, no EWMA) */
    static const uint16_t ALPHA_Q16[ODE_NN_N_IN] = {
        0u,                          /* 0:  i_sq_inst */
        8181u, 1440u, 435u, 218u,    /* 1..4:  ewma_isq (15, 90, 300, 600 s) */
        8181u, 1440u, 435u, 218u,    /* 5..8:  ewma_usq (15, 90, 300, 600 s) */
        1440u, 218u,                 /* 9..10: ewma_wabs (90, 600 s) */
        435u,                        /* 11:    ewma_pmech (300 s) */
        0u,                          /* 12:    t_coolant_c */
        1440u, 218u,                 /* 13..14: ewma_tcool (90, 600 s) */
        0u                           /* 15:    t_ambient_c */
    };
#pragma HLS ARRAY_PARTITION variable=ALPHA_Q16 complete dim=1
#pragma HLS BIND_STORAGE variable=ODE_NN_FEAT_MEAN_SCALED_Q16    type=rom_1p impl=lutram
#pragma HLS BIND_STORAGE variable=ODE_NN_FEAT_INV_STD_SCALED_Q16 type=rom_1p impl=lutram

    /* Compact 16/24-bit proxy products (fits single DSP48E2 each) */
    ap_int<16> id_q4 = (ap_int<16>)(id_q16 >> 12);
    ap_int<16> iq_q4 = (ap_int<16>)(iq_q16 >> 12);
    int32_t i_sq_s = (int32_t)(((ap_int<33>)id_q4 * (ap_int<33>)id_q4
                              + (ap_int<33>)iq_q4 * (ap_int<33>)iq_q4) >> 8);

    ap_int<16> ud_q4 = (ap_int<16>)(ud_q16 >> 12);
    ap_int<16> uq_q4 = (ap_int<16>)(uq_q16 >> 12);
    int32_t u_sq_s = (int32_t)(((ap_int<33>)ud_q4 * (ap_int<33>)ud_q4
                              + (ap_int<33>)uq_q4 * (ap_int<33>)uq_q4) >> 8);

    int32_t w_abs_q16 = (omega_q16 >= 0) ? omega_q16 : -omega_q16;
    int32_t w_abs_s   = w_abs_q16 >> 10;

    /* Nominal measurable torque proxy: Te_est = 0.42*iq - 0.0018*id*iq */
    ap_int<18> id_q4_s = (ap_int<18>)id_q4;
    ap_int<18> iq_q4_s = (ap_int<18>)iq_q4;
    int32_t te_pm_q8   = (int32_t)(((ap_int<32>)iq_q4_s * (ap_int<32>)1720) >> 8); /* 0.42*256/16*256 = 1720 */
    int32_t id_iq_q0   = (int32_t)(((ap_int<36>)id_q4_s * (ap_int<36>)iq_q4_s) >> 8);
    int32_t te_rel_q8  = (int32_t)(((ap_int<36>)id_iq_q0 * (ap_int<36>)118) >> 18); /* 0.0018*256*2^18/2^8 */
    int32_t te_q8      = te_pm_q8 - te_rel_q8;
    int32_t te_abs_q8  = (te_q8 >= 0) ? te_q8 : -te_q8;
    int32_t p_mech_s   = (int32_t)(((ap_int<40>)te_abs_q8 * (ap_int<40>)(w_abs_q16 >> 12)) >> 12);

    int32_t t_cool_s = t_cool_q8_8 << 1;
    int32_t t_amb_s  = t_amb_q8_8 << 1;

    int32_t src_val[ODE_NN_N_IN] = {
        i_sq_s, i_sq_s, i_sq_s, i_sq_s, i_sq_s,
        u_sq_s, u_sq_s, u_sq_s, u_sq_s,
        w_abs_s, w_abs_s,
        p_mech_s,
        t_cool_s, t_cool_s, t_cool_s,
        t_amb_s
    };
#pragma HLS ARRAY_PARTITION variable=src_val complete dim=1

    /* Fused EWMA state update + z-score normalization (16 iterations, II=1) */
    EWMA_NORM_LOOP: for (int k = 0; k < (int)ODE_NN_N_IN; ++k) {
#pragma HLS PIPELINE II=1
        uint16_t alpha = ALPHA_Q16[k];
        int32_t val_scaled;
        if (alpha == 0u) {
            val_scaled = src_val[k];
        } else {
            int32_t prev = ewma_state[k];
            int32_t next_v;
            if (reset_state) {
                next_v = (k >= 13) ? t_amb_s : 0;
            } else {
                ap_int<25> diff = (ap_int<25>)(src_val[k] - prev);
                next_v = prev + (int32_t)(((ap_int<42>)diff * (ap_int<42>)alpha) >> 16);
            }
            ewma_state[k] = next_v;
            val_scaled = next_v;
        }
        ap_int<25> d_norm = (ap_int<25>)(val_scaled - ODE_NN_FEAT_MEAN_SCALED_Q16[k]);
        ap_int<18> inv_s  = (ap_int<18>)(ODE_NN_FEAT_INV_STD_SCALED_Q16[k] >> 6);
        int32_t z_q10     = (int32_t)(((ap_int<43>)d_norm * (ap_int<43>)inv_s) >> 16);
        x_out[k]          = raw_q10_to_fx(clamp_i16(z_q10));
    }
}

/* Bit-exact, ultra-lean ReLU + saturation matching ap_fixed<20,9,AP_TRN,AP_SAT> (0 LSB).
 * Uses 1-bit sign check + upper-bit OR instead of full 40-bit signed comparators. */
static inline ode_act_t relu_acc1_to_act(ode_acc1_t acc) {
#pragma HLS INLINE
    ap_int<36> raw;
    raw.range(35, 0) = acc.range(35, 0);
    bool is_neg = (raw[35] != 0);
    bool is_ovf = (raw.range(34, 28) != 0);
    ap_uint<19> mag;
    if (is_neg) {
        mag = 0u;
    } else if (is_ovf) {
        mag = 0x7FFFFu; /* 524287 = 2^19 - 1 */
    } else {
        mag = (ap_uint<19>)raw.range(27, 9);
    }
    ode_act_t out;
    out.range(19, 19) = 0;
    out.range(18, 0)  = mag;
    return out;
}

static inline ode_act_t relu_acc2_to_act(ode_acc2_t acc) {
#pragma HLS INLINE
    ap_int<40> raw;
    raw.range(39, 0) = acc.range(39, 0);
    bool is_neg = (raw[39] != 0);
    bool is_ovf = (raw.range(38, 29) != 0);
    ap_uint<19> mag;
    if (is_neg) {
        mag = 0u;
    } else if (is_ovf) {
        mag = 0x7FFFFu;
    } else {
        mag = (ap_uint<19>)raw.range(28, 10);
    }
    ode_act_t out;
    out.range(19, 19) = 0;
    out.range(18, 0)  = mag;
    return out;
}

/* ============================================================================
 * Bit-Exact Fixed-Point Quantized MLP Core (16 -> 24 -> 16 -> 2, ReLU)
 * Matches sim/train/train_temp_nn.py::fixed_point_forward_int() to 0 LSB.
 * All three layers use DSP48E2-native MAC accumulation (zero adder trees, zero BRAM).
 * ============================================================================ */
static void ode_nn_mlp_core(
    const ode_feat_t x[ODE_NN_N_IN],
    int32_t         &t_mag_q8_8_out,
    int32_t         &t_wnd_q8_8_out,
    int16_t         &t_mag_q8_7_out,
    int16_t         &t_wnd_q8_7_out
) {
#pragma HLS INLINE off
#pragma HLS ARRAY_PARTITION variable=ODE_NN_W1_Q10 complete dim=1
#pragma HLS ARRAY_PARTITION variable=ODE_NN_B1_Q10 complete dim=1
#pragma HLS ARRAY_PARTITION variable=ODE_NN_W2_Q10 complete dim=1
#pragma HLS ARRAY_PARTITION variable=ODE_NN_B2_Q10 complete dim=1
#pragma HLS ARRAY_PARTITION variable=ODE_NN_W3_Q10 complete dim=1
#pragma HLS ARRAY_PARTITION variable=ODE_NN_B3_Q10 complete dim=1

    ode_acc1_t acc1[ODE_NN_N_H1];
    ode_acc2_t acc2[ODE_NN_N_H2];
    ode_acc2_t acc3[ODE_NN_N_OUT];
#pragma HLS ARRAY_PARTITION variable=acc1 complete dim=1
#pragma HLS ARRAY_PARTITION variable=acc2 complete dim=1
#pragma HLS ARRAY_PARTITION variable=acc3 complete dim=1

    /* ---- Layer 1: 16 -> 24 (24 DSP48E2, ~21 cycles) ---- */
    L1_BIAS: for (int j = 0; j < (int)ODE_NN_N_H1; ++j) {
#pragma HLS UNROLL
        acc1[j] = (ode_acc1_t)raw_q10_to_fx(ODE_NN_B1_Q10[j]);
    }

    L1_MAC: for (int i = 0; i < (int)ODE_NN_N_IN; ++i) {
#pragma HLS PIPELINE II=1
        ode_feat_t xi = x[i];
        L1_OUT_UNROLL: for (int j = 0; j < (int)ODE_NN_N_H1; ++j) {
#pragma HLS UNROLL
            ode_weight_t w = raw_q10_to_fx(ODE_NN_W1_Q10[j][i]);
            acc1[j] += (ode_acc1_t)(xi * w);
        }
    }

    /* ---- Layer 2: 24 -> 16 with fused L1 ReLU (16 DSP48E2, 1 ReLU unit, ~29 cycles) ---- */
    L2_BIAS: for (int j = 0; j < (int)ODE_NN_N_H2; ++j) {
#pragma HLS UNROLL
        acc2[j] = (ode_acc2_t)raw_q10_to_fx(ODE_NN_B2_Q10[j]);
    }

    L2_MAC: for (int i = 0; i < (int)ODE_NN_N_H1; ++i) {
#pragma HLS PIPELINE II=1
        ode_act_t hi = relu_acc1_to_act(acc1[i]);
        L2_OUT_UNROLL: for (int j = 0; j < (int)ODE_NN_N_H2; ++j) {
#pragma HLS UNROLL
            ode_weight_t w = raw_q10_to_fx(ODE_NN_W2_Q10[j][i]);
            acc2[j] += (ode_acc2_t)(hi * w);
        }
    }

    /* ---- Layer 3: 16 -> 2 with fused L2 ReLU (4 DSP48E2, 2 ReLU units, ~13 cycles) ---- */
    L3_BIAS: for (int j = 0; j < (int)ODE_NN_N_OUT; ++j) {
#pragma HLS UNROLL
        acc3[j] = (ode_acc2_t)raw_q10_to_fx(ODE_NN_B3_Q10[j]);
    }

    L3_MAC: for (int i = 0; i < (int)ODE_NN_N_H2; i += 2) {
#pragma HLS PIPELINE II=1
        ode_act_t h0 = relu_acc2_to_act(acc2[i]);
        ode_act_t h1 = relu_acc2_to_act(acc2[i + 1]);
        L3_OUT_UNROLL: for (int j = 0; j < (int)ODE_NN_N_OUT; ++j) {
#pragma HLS UNROLL
            ode_weight_t w0 = raw_q10_to_fx(ODE_NN_W3_Q10[j][i]);
            ode_weight_t w1 = raw_q10_to_fx(ODE_NN_W3_Q10[j][i + 1]);
            acc3[j] += (ode_acc2_t)(h0 * w0) + (ode_acc2_t)(h1 * w1);
        }
    }

    int32_t out_q8_8[ODE_NN_N_OUT];
    int16_t out_q8_7[ODE_NN_N_OUT];
#pragma HLS ARRAY_PARTITION variable=out_q8_8 complete dim=1
#pragma HLS ARRAY_PARTITION variable=out_q8_7 complete dim=1

    L3_POST: for (int j = 0; j < (int)ODE_NN_N_OUT; ++j) {
#pragma HLS UNROLL
        /* Bit-exact affine output: T_q8_8 = (acc3_q21 >> 10) + (96 << 8) */
        ap_int<40> raw_q21;
        raw_q21.range(39, 0) = acc3[j].range(39, 0);
        int32_t t_q8_8 = (int32_t)(raw_q21 >> 10) + ODE_NN_OUT_OFFSET_Q8_8;
        out_q8_8[j] = t_q8_8;
        out_q8_7[j] = clamp_i16(t_q8_8 >> 1);
    }

    t_mag_q8_8_out = out_q8_8[0];
    t_wnd_q8_8_out = out_q8_8[1];
    t_mag_q8_7_out = out_q8_7[0];
    t_wnd_q8_7_out = out_q8_7[1];
}

/* ============================================================================
 * Top-Level Vitis HLS Accelerator: ode_nn_temp
 * ============================================================================ */
void ode_nn_temp(
    uint32_t           ctrl,
    int32_t            t_warn_mag,
    int32_t            t_crit_mag,
    int32_t            t_warn_wnd,
    int32_t            t_crit_wnd,
    uint32_t          *model_hash_lo,
    uint32_t          *model_hash_hi,
    int32_t            in_id,
    int32_t            in_iq,
    int32_t            in_ud,
    int32_t            in_uq,
    int32_t            in_omega,
    int32_t            in_vdc,
    int32_t            in_t_amb,
    int32_t           *t_mag_est,
    int32_t           *t_wnd_est,
    uint32_t          *derate_scale,
    uint32_t          *derate_status,
    uint32_t          *latency_cyc,
    uint32_t          *latency_max,
    uint32_t          *infer_count,
    int32_t            in_t_coolant,
    uint32_t           feat_pair0,
    uint32_t           feat_pair1,
    uint32_t           feat_pair2,
    uint32_t           feat_pair3,
    uint32_t           feat_pair4,
    uint32_t           feat_pair5,
    uint32_t           feat_pair6,
    uint32_t           feat_pair7,
    volatile uint64_t *time64_in,
    int32_t            pl_id_in,
    int32_t            pl_iq_in,
    int32_t            pl_ud_in,
    int32_t            pl_uq_in,
    int32_t            pl_omega_in,
    int32_t            pl_vdc_in,
    int32_t            pl_t_amb_in,
    int32_t            pl_t_cool_in,
    int16_t           *nn_t_mag_out,
    int16_t           *nn_t_wnd_out,
    uint16_t          *nn_derate_scale_out,
    uint16_t          *nn_derate_status_out
) {
/* Exact ODE_FPD_NN_BASE (0xA0030000) AXI4-Lite register ABI matching hardware/common/ode_regs.h */
#pragma HLS INTERFACE s_axilite port=return                        bundle=control
#pragma HLS INTERFACE s_axilite port=ctrl          offset=0x0010   bundle=control
#pragma HLS INTERFACE s_axilite port=t_warn_mag    offset=0x0018   bundle=control
#pragma HLS INTERFACE s_axilite port=t_crit_mag    offset=0x0020   bundle=control
#pragma HLS INTERFACE s_axilite port=t_warn_wnd    offset=0x0028   bundle=control
#pragma HLS INTERFACE s_axilite port=t_crit_wnd    offset=0x0030   bundle=control
#pragma HLS INTERFACE s_axilite port=model_hash_lo offset=0x0038   bundle=control
#pragma HLS INTERFACE s_axilite port=model_hash_hi offset=0x0040   bundle=control
#pragma HLS INTERFACE s_axilite port=in_id         offset=0x0048   bundle=control
#pragma HLS INTERFACE s_axilite port=in_iq         offset=0x0050   bundle=control
#pragma HLS INTERFACE s_axilite port=in_ud         offset=0x0058   bundle=control
#pragma HLS INTERFACE s_axilite port=in_uq         offset=0x0060   bundle=control
#pragma HLS INTERFACE s_axilite port=in_omega      offset=0x0068   bundle=control
#pragma HLS INTERFACE s_axilite port=in_vdc        offset=0x0070   bundle=control
#pragma HLS INTERFACE s_axilite port=in_t_amb      offset=0x0078   bundle=control
#pragma HLS INTERFACE s_axilite port=t_mag_est     offset=0x0080   bundle=control
#pragma HLS INTERFACE s_axilite port=t_wnd_est     offset=0x0088   bundle=control
#pragma HLS INTERFACE s_axilite port=derate_scale  offset=0x0090   bundle=control
#pragma HLS INTERFACE s_axilite port=derate_status offset=0x0098   bundle=control
#pragma HLS INTERFACE s_axilite port=latency_cyc   offset=0x00A0   bundle=control
#pragma HLS INTERFACE s_axilite port=latency_max   offset=0x00A8   bundle=control
#pragma HLS INTERFACE s_axilite port=infer_count   offset=0x00B0   bundle=control
#pragma HLS INTERFACE s_axilite port=in_t_coolant  offset=0x00B8   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair0    offset=0x00C0   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair1    offset=0x00C8   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair2    offset=0x00D0   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair3    offset=0x00D8   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair4    offset=0x00E0   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair5    offset=0x00E8   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair6    offset=0x00F0   bundle=control
#pragma HLS INTERFACE s_axilite port=feat_pair7    offset=0x00F8   bundle=control

/* Direct PL wires from ode_timebase64 & ode_hil_plant */
#pragma HLS INTERFACE ap_none   port=time64_in
#pragma HLS INTERFACE ap_none   port=pl_id_in
#pragma HLS INTERFACE ap_none   port=pl_iq_in
#pragma HLS INTERFACE ap_none   port=pl_ud_in
#pragma HLS INTERFACE ap_none   port=pl_uq_in
#pragma HLS INTERFACE ap_none   port=pl_omega_in
#pragma HLS INTERFACE ap_none   port=pl_vdc_in
#pragma HLS INTERFACE ap_none   port=pl_t_amb_in
#pragma HLS INTERFACE ap_none   port=pl_t_cool_in

/* Direct registered PL wires to ode_timebase64 */
#pragma HLS INTERFACE ap_none   port=nn_t_mag_out
#pragma HLS INTERFACE ap_none   port=nn_t_wnd_out
#pragma HLS INTERFACE ap_none   port=nn_derate_scale_out
#pragma HLS INTERFACE ap_none   port=nn_derate_status_out

    /* Persistent PL state registers (0 BRAM) */
    static int32_t  ewma_state[ODE_NN_N_IN] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    static uint32_t s_infer_count    = 0u;
    static uint32_t s_latency_max    = 0u;
    static int32_t  s_last_t_mag_q8  = ODE_TO_Q8_8(25.0);
    static int32_t  s_last_t_wnd_q8  = ODE_TO_Q8_8(25.0);
    static int16_t  s_last_t_mag_q7  = ODE_TO_Q8_7(25.0);
    static int16_t  s_last_t_wnd_q7  = ODE_TO_Q8_7(25.0);
    static uint16_t s_last_scale_q16 = (uint16_t)ODE_NN_DERATE_FULL_Q0_16;
    static uint16_t s_last_stat      = (uint16_t)ODE_NN_STAT_READY;
#pragma HLS BIND_STORAGE variable=ewma_state type=ram_s2p impl=lutram

    /* Always expose embedded model SHA-256 provenance fingerprint (ARC-06) */
    *model_hash_lo = ODE_NN_MODEL_HASH_LO_VAL;
    *model_hash_hi = ODE_NN_MODEL_HASH_HI_VAL;

    const bool enable      = (ctrl & ODE_NN_CTRL_ENABLE)      != 0u;
    const bool reset_state = (ctrl & ODE_NN_CTRL_RESET_STATE) != 0u;
    const bool derate_en   = (ctrl & ODE_NN_CTRL_DERATE_EN)   != 0u;
    const bool host_input  = (ctrl & ODE_NN_CTRL_HOST_INPUT)  != 0u;
    const bool feat_direct = (ctrl & ODE_NN_CTRL_FEAT_DIRECT) != 0u;

    (void)in_vdc;
    (void)pl_vdc_in;

    if (reset_state) {
        s_infer_count = 0u;
        s_latency_max = 0u;
    }

    if (!enable) {
        *t_mag_est            = s_last_t_mag_q8;
        *t_wnd_est            = s_last_t_wnd_q8;
        *derate_scale         = (uint32_t)s_last_scale_q16;
        *derate_status        = (uint32_t)s_last_stat;
        *latency_cyc          = 0u;
        *latency_max          = s_latency_max;
        *infer_count          = s_infer_count;
        *nn_t_mag_out         = s_last_t_mag_q7;
        *nn_t_wnd_out         = s_last_t_wnd_q7;
        *nn_derate_scale_out  = s_last_scale_q16;
        *nn_derate_status_out = s_last_stat;
        return;
    }

    /* Latch start timestamp from ode_timebase64/time64_out */
    uint64_t t_start = *time64_in;

    ode_feat_t x[ODE_NN_N_IN];
#pragma HLS ARRAY_PARTITION variable=x complete dim=1

    if (feat_direct) {
        /* Direct pre-normalized Q5.10 feature vector (NN-06 deterministic verification) */
        x[0]  = raw_q10_to_fx((int16_t)(feat_pair0 & 0xFFFFu));
        x[1]  = raw_q10_to_fx((int16_t)((feat_pair0 >> 16) & 0xFFFFu));
        x[2]  = raw_q10_to_fx((int16_t)(feat_pair1 & 0xFFFFu));
        x[3]  = raw_q10_to_fx((int16_t)((feat_pair1 >> 16) & 0xFFFFu));
        x[4]  = raw_q10_to_fx((int16_t)(feat_pair2 & 0xFFFFu));
        x[5]  = raw_q10_to_fx((int16_t)((feat_pair2 >> 16) & 0xFFFFu));
        x[6]  = raw_q10_to_fx((int16_t)(feat_pair3 & 0xFFFFu));
        x[7]  = raw_q10_to_fx((int16_t)((feat_pair3 >> 16) & 0xFFFFu));
        x[8]  = raw_q10_to_fx((int16_t)(feat_pair4 & 0xFFFFu));
        x[9]  = raw_q10_to_fx((int16_t)((feat_pair4 >> 16) & 0xFFFFu));
        x[10] = raw_q10_to_fx((int16_t)(feat_pair5 & 0xFFFFu));
        x[11] = raw_q10_to_fx((int16_t)((feat_pair5 >> 16) & 0xFFFFu));
        x[12] = raw_q10_to_fx((int16_t)(feat_pair6 & 0xFFFFu));
        x[13] = raw_q10_to_fx((int16_t)((feat_pair6 >> 16) & 0xFFFFu));
        x[14] = raw_q10_to_fx((int16_t)(feat_pair7 & 0xFFFFu));
        x[15] = raw_q10_to_fx((int16_t)((feat_pair7 >> 16) & 0xFFFFu));
    } else {
        /* Autonomous PL or raw-host feature extraction via multi-timescale EWMA bank */
        int32_t sel_id    = host_input ? in_id    : pl_id_in;
        int32_t sel_iq    = host_input ? in_iq    : pl_iq_in;
        int32_t sel_ud    = host_input ? in_ud    : pl_ud_in;
        int32_t sel_uq    = host_input ? in_uq    : pl_uq_in;
        int32_t sel_omega = host_input ? in_omega : pl_omega_in;
        int32_t sel_tamb  = host_input ? in_t_amb : pl_t_amb_in;
        int32_t raw_tcool = host_input ? in_t_coolant : pl_t_cool_in;
        int32_t sel_tcool = (raw_tcool != 0) ? raw_tcool : ODE_NN_DEFAULT_T_COOLANT;

        ode_nn_preprocess_ewma(
            sel_id, sel_iq, sel_ud, sel_uq, sel_omega, sel_tamb, sel_tcool,
            reset_state, ewma_state, x
        );
    }

    /* Execute fixed-point quantized 16 -> 24 -> 16 -> 2 MLP */
    int32_t t_mag_q8 = 0;
    int32_t t_wnd_q8 = 0;
    int16_t t_mag_q7 = 0;
    int16_t t_wnd_q7 = 0;
    ode_nn_mlp_core(x, t_mag_q8, t_wnd_q8, t_mag_q7, t_wnd_q7);

    /* Compute hardware linear thermal torque derating (NN-08) */
    uint16_t scale_q16 = (uint16_t)ODE_NN_DERATE_FULL_Q0_16;
    uint16_t stat_bits = (uint16_t)ODE_NN_STAT_READY;
    ode_nn_compute_derating(
        t_mag_q8, t_wnd_q8,
        t_warn_mag, t_crit_mag,
        t_warn_wnd, t_crit_wnd,
        derate_en,
        &scale_q16, &stat_bits
    );

    /* Latch end timestamp with data dependency to prevent premature scheduler hoist */
    uint64_t dep_mask = (uint64_t)((uint32_t)t_mag_q8 ^ (uint32_t)t_wnd_q8 ^ (uint32_t)scale_q16) & 0ULL;
    uint64_t t_end    = (*time64_in) ^ dep_mask;
    uint32_t cyc      = (uint32_t)(t_end - t_start);

    if (cyc > s_latency_max) {
        s_latency_max = cyc;
    }
    s_infer_count++;

    s_last_t_mag_q8  = t_mag_q8;
    s_last_t_wnd_q8  = t_wnd_q8;
    s_last_t_mag_q7  = t_mag_q7;
    s_last_t_wnd_q7  = t_wnd_q7;
    s_last_scale_q16 = scale_q16;
    s_last_stat      = stat_bits;

    /* Drive AXI-Lite outputs */
    *t_mag_est     = t_mag_q8;
    *t_wnd_est     = t_wnd_q8;
    *derate_scale  = (uint32_t)scale_q16;
    *derate_status = (uint32_t)stat_bits;
    *latency_cyc   = cyc;
    *latency_max   = s_latency_max;
    *infer_count   = s_infer_count;

    /* Drive direct PL wires into ode_timebase64 */
    *nn_t_mag_out         = t_mag_q7;
    *nn_t_wnd_out         = t_wnd_q7;
    *nn_derate_scale_out  = scale_q16;
    *nn_derate_status_out = stat_bits;
}
