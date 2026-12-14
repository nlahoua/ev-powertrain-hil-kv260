// SPDX-License-Identifier: MIT
#ifndef ODE_NN_TEMP_H
#define ODE_NN_TEMP_H

/*
 * Ocean Drive E — Quantized Virtual Temperature Neural Network Vitis HLS IP
 * Target Device : AMD Kria KV260 (xck26-sfvc784-2LV-c), Vitis HLS 2026.2
 * PL Clock      : clk_pl_0 @ 142.857143 MHz (7.000 ns period; ARC-02, ARC-05)
 * Register ABI  : hardware/common/ode_regs.h (ODE_FPD_NN_BASE = 0xA0030000)
 *
 * Requirements  : NN-03, NN-05 (<= 1.0 us latency, >= 10 kHz rate),
 *                 NN-06 (0-LSB bit-exact parity vs Python fixed-point ref),
 *                 NN-08 (hardware linear torque derating 140->160 C: 1.0->0.2),
 *                 NFR-07 (<= 6% LUT, <= 6% DSP48E2, <= 2% BRAM), ARC-06.
 */

#include <ap_fixed.h>
#include <ap_int.h>
#include <stdint.h>

#include "../../common/ode_regs.h"
#include "ode_nn_weights.h"

/* Extended control flag (bits 0..3 locked by hardware/common/ode_regs.h) */
#define ODE_NN_CTRL_FEAT_DIRECT       (1u << 4) /* Feed 16 pre-normalized Q5.10 features via FEAT_PAIR0..7 */

/* Extended non-overlapping AXI-Lite register offsets (0x0010..0x00B0 locked by ode_regs.h) */
#define ODE_NN_REG_IN_T_COOLANT       0x00B8u   /* RW: Feature input T_coolant (signed Q8.8 [deg C]) */
#define ODE_NN_REG_FEAT_PAIR0         0x00C0u   /* RW: [15:0]=feat[0],  [31:16]=feat[1]  (ap_fixed<16,6>) */
#define ODE_NN_REG_FEAT_PAIR1         0x00C8u   /* RW: [15:0]=feat[2],  [31:16]=feat[3]  */
#define ODE_NN_REG_FEAT_PAIR2         0x00D0u   /* RW: [15:0]=feat[4],  [31:16]=feat[5]  */
#define ODE_NN_REG_FEAT_PAIR3         0x00D8u   /* RW: [15:0]=feat[6],  [31:16]=feat[7]  */
#define ODE_NN_REG_FEAT_PAIR4         0x00E0u   /* RW: [15:0]=feat[8],  [31:16]=feat[9]  */
#define ODE_NN_REG_FEAT_PAIR5         0x00E8u   /* RW: [15:0]=feat[10], [31:16]=feat[11] */
#define ODE_NN_REG_FEAT_PAIR6         0x00F0u   /* RW: [15:0]=feat[12], [31:16]=feat[13] */
#define ODE_NN_REG_FEAT_PAIR7         0x00F8u   /* RW: [15:0]=feat[14], [31:16]=feat[15] */

/* NN-08 default derating thresholds (signed Q8.8 [deg C]) and floor (Q0.16) */
#define ODE_NN_DEFAULT_T_WARN_MAG     (140 << 8) /* 140.0 deg C = 35840 */
#define ODE_NN_DEFAULT_T_CRIT_MAG     (160 << 8) /* 160.0 deg C = 40960 */
#define ODE_NN_DEFAULT_T_WARN_WND     (160 << 8) /* 160.0 deg C = 40960 */
#define ODE_NN_DEFAULT_T_CRIT_WND     (180 << 8) /* 180.0 deg C = 46080 */
#define ODE_NN_DEFAULT_T_COOLANT      (40 << 8)  /*  40.0 deg C = 10240 */

#define ODE_NN_DERATE_FULL_Q0_16      0xFFFFu    /* 1.0000 in Q0.16 (65535/65536) */
#define ODE_NN_DERATE_FLOOR_Q0_16     13107u     /* 0.2000 in Q0.16 (round(0.2 * 65536)) */
#define ODE_NN_DERATE_SPAN_Q0_16      52428u     /* 0.8000 in Q0.16 (65535 - 13107) */

/* Exact fixed-point types matched bit-for-bit with sim/train/train_temp_nn.py
 * Accumulators use AP_WRAP because bitwidths (36b/40b) guarantee zero overflow by construction
 * and map directly into DSP48E2 48-bit internal P-register accumulators (zero LUT saturation). */
typedef ap_fixed<16, 6, AP_TRN, AP_SAT>   ode_feat_t;    /* Q5.10:  10 frac bits */
typedef ap_fixed<16, 6, AP_TRN, AP_SAT>   ode_weight_t;  /* Q5.10:  10 frac bits */
typedef ap_fixed<16, 6, AP_TRN, AP_SAT>   ode_bias_t;    /* Q5.10:  10 frac bits */
typedef ap_fixed<20, 9, AP_TRN, AP_SAT>   ode_act_t;     /* Q8.11:  11 frac bits */
typedef ap_fixed<36, 16, AP_TRN, AP_WRAP> ode_acc1_t;    /* Q15.20: 20 frac bits */
typedef ap_fixed<40, 19, AP_TRN, AP_WRAP> ode_acc2_t;    /* Q18.21: 21 frac bits */

/* Helper to pack two signed Q5.10 features into one 32-bit AXI-Lite word */
static inline uint32_t ode_nn_pack_feat_pair(int16_t lo, int16_t hi) {
    return ((uint32_t)(uint16_t)lo) | (((uint32_t)(uint16_t)hi) << 16);
}

/* Exposed helper for unit testing the exact NN-08 derating law independently */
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
);

/* Top-level Vitis HLS IP entry point */
void ode_nn_temp(
    /* AXI4-Lite slave registers (ODE_FPD_NN_BASE 0xA0030000, matching ode_regs.h) */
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
    /* Extended AXI4-Lite registers (0x00B8..0x00F8) */
    int32_t            in_t_coolant,
    uint32_t           feat_pair0,
    uint32_t           feat_pair1,
    uint32_t           feat_pair2,
    uint32_t           feat_pair3,
    uint32_t           feat_pair4,
    uint32_t           feat_pair5,
    uint32_t           feat_pair6,
    uint32_t           feat_pair7,
    /* Direct PL wires from ode_timebase64 & ode_hil_plant */
    volatile uint64_t *time64_in,
    int32_t            pl_id_in,
    int32_t            pl_iq_in,
    int32_t            pl_ud_in,
    int32_t            pl_uq_in,
    int32_t            pl_omega_in,
    int32_t            pl_vdc_in,
    int32_t            pl_t_amb_in,
    int32_t            pl_t_cool_in,
    /* Direct PL wires to ode_timebase64 (Q8.7 temps + Q0.16 derating + status) */
    int16_t           *nn_t_mag_out,
    int16_t           *nn_t_wnd_out,
    uint16_t          *nn_derate_scale_out,
    uint16_t          *nn_derate_status_out
);

#endif /* ODE_NN_TEMP_H */
