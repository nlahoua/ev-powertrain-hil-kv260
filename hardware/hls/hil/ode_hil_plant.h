// SPDX-License-Identifier: MIT
#ifndef ODE_HIL_PLANT_H
#define ODE_HIL_PLANT_H

/*
 * Ocean Drive E — PL Real-Time IPMSM + 2-Level Inverter + 4-Node Thermal HIL Plant
 * Target Device : AMD Kria KV260 (xck26-sfvc784-2LV-c), Vitis HLS 2026.2
 * PL Clock      : 142.857143 MHz (7.000 ns period; HLS target 6.667 ns / 150 MHz)
 * Register ABI  : hardware/common/ode_regs.h (ODE_FPD_HIL_BASE = 0xA0020000)
 *
 * Requirements  : SIM-01..SIM-07, SIM-09, SIM-10, SIM-13, VAL-01..VAL-03,
 *                 ARC-02, ARC-05, NFR-01, NFR-06, NFR-07
 *
 * AXI4-Lite Register Map (s_axi_control — 100% bit-exact ode_regs.h 0x0010..0x0150):
 *   0x0010..0x0034 : Trace DMA control/status scalars (trace_mem..trace_dropped)
 *   0x0040..0x007F : cfg_ctrl[16]  (64B BRAM RW window: ODE_HIL_REG_CTRL .. ODE_HIL_REG_LD_UH)
 *   0x0080..0x00BF : cfg_motor[16] (64B BRAM RW window: ODE_HIL_REG_LQ_UH .. ODE_HIL_REG_FAULT_MASK)
 *   0x00C0..0x00DF : fault_cfg[8]  (32B BRAM RW window: ODE_HIL_REG_FAULT_I_OFFSET .. FAULT_PARAM_PCT)
 *   0x00E0..0x00FF : stat_ro[8]    (32B BRAM RO window: ODE_HIL_REG_STATUS .. ODE_HIL_REG_TRUE_IA)
 *   0x0100..0x017F : telem_ro[32]  (128B BRAM RO window: ODE_HIL_REG_TRUE_IB..TRUE_LOSS_W at
 *                    0x0100..0x0150 + extended energy/thermal/TS telemetry at 0x0158..0x0178)
 *   0x0180..0x018F : ext_cfg[4]    (16B BRAM RW window: extended flags & initial state loader)
 */

#include <ap_fixed.h>
#include <ap_int.h>
#include <stdint.h>

#include "../../common/ode_regs.h"

/* ============================================================================
 * BRAM-Backed AXI4-Lite Register Window Word Indices (Bit-Exact ode_regs.h!)
 * ============================================================================ */
/* Window 1: cfg_ctrl[16] mapped at 0x0040..0x007F */
#define ODE_HIL_CFG_CTRL_BASE           0x0040u
#define ODE_HIL_CC_CTRL                 0u      /* 0x0040: ODE_HIL_REG_CTRL */
#define ODE_HIL_CC_STEP_CYCLES          2u      /* 0x0048: ODE_HIL_REG_STEP_CYCLES */
#define ODE_HIL_CC_PWM_PERIOD           4u      /* 0x0050: ODE_HIL_REG_PWM_PERIOD */
#define ODE_HIL_CC_DEADTIME_CYC         6u      /* 0x0058: ODE_HIL_REG_DEADTIME_CYC */
#define ODE_HIL_CC_OCP_LIMIT            8u      /* 0x0060: ODE_HIL_REG_OCP_LIMIT */
#define ODE_HIL_CC_VDC_NOM              10u     /* 0x0068: ODE_HIL_REG_VDC_NOM */
#define ODE_HIL_CC_RS_MOHM              12u     /* 0x0070: ODE_HIL_REG_RS_MOHM */
#define ODE_HIL_CC_LD_UH                14u     /* 0x0078: ODE_HIL_REG_LD_UH */

/* Window 2: cfg_motor[16] mapped at 0x0080..0x00BF */
#define ODE_HIL_CFG_MOTOR_BASE          0x0080u
#define ODE_HIL_CM_LQ_UH                0u      /* 0x0080: ODE_HIL_REG_LQ_UH */
#define ODE_HIL_CM_PSI_F_MWB            2u      /* 0x0088: ODE_HIL_REG_PSI_F_MWB */
#define ODE_HIL_CM_INERTIA_GM2          4u      /* 0x0090: ODE_HIL_REG_INERTIA_GM2 */
#define ODE_HIL_CM_FRICTION_MNMS        6u      /* 0x0098: ODE_HIL_REG_FRICTION_MNMS */
#define ODE_HIL_CM_POLE_PAIRS           8u      /* 0x00A0: ODE_HIL_REG_POLE_PAIRS */
#define ODE_HIL_CM_LOAD_TORQUE          10u     /* 0x00A8: ODE_HIL_REG_LOAD_TORQUE */
#define ODE_HIL_CM_AMB_TEMP             12u     /* 0x00B0: ODE_HIL_REG_AMB_TEMP */
#define ODE_HIL_CM_FAULT_MASK           14u     /* 0x00B8: ODE_HIL_REG_FAULT_MASK */

/* Window 3: fault_cfg[8] mapped at 0x00C0..0x00DF */
#define ODE_HIL_FAULT_CFG_BASE          0x00C0u
#define ODE_HIL_FC_I_OFFSET             0u      /* 0x00C0: ODE_HIL_REG_FAULT_I_OFFSET */
#define ODE_HIL_FC_I_GAIN               2u      /* 0x00C8: ODE_HIL_REG_FAULT_I_GAIN */
#define ODE_HIL_FC_VDC_SCALE            4u      /* 0x00D0: ODE_HIL_REG_FAULT_VDC_SCALE */
#define ODE_HIL_FC_PARAM_PCT            6u      /* 0x00D8: ODE_HIL_REG_FAULT_PARAM_PCT */

/* Window 4: stat_ro[8] mapped at 0x00E0..0x00FF */
#define ODE_HIL_STAT_RO_BASE            0x00E0u
#define ODE_HIL_SR_STATUS               0u      /* 0x00E0: ODE_HIL_REG_STATUS */
#define ODE_HIL_SR_STEP_COUNT           2u      /* 0x00E8: ODE_HIL_REG_STEP_COUNT */
#define ODE_HIL_SR_LAST_STEP_CYC        4u      /* 0x00F0: ODE_HIL_REG_LAST_STEP_CYC */
#define ODE_HIL_SR_TRUE_IA              6u      /* 0x00F8: ODE_HIL_REG_TRUE_IA */

/* Window 5: telem_ro[32] mapped at 0x0100..0x017F */
#define ODE_HIL_TELEM_RO_BASE           0x0100u
#define ODE_HIL_TR_TRUE_IB              0u      /* 0x0100: ODE_HIL_REG_TRUE_IB */
#define ODE_HIL_TR_TRUE_IC              2u      /* 0x0108: ODE_HIL_REG_TRUE_IC */
#define ODE_HIL_TR_TRUE_VDC             4u      /* 0x0110: ODE_HIL_REG_TRUE_VDC */
#define ODE_HIL_TR_TRUE_ID              6u      /* 0x0118: ODE_HIL_REG_TRUE_ID */
#define ODE_HIL_TR_TRUE_IQ              8u      /* 0x0120: ODE_HIL_REG_TRUE_IQ */
#define ODE_HIL_TR_TRUE_TE              10u     /* 0x0128: ODE_HIL_REG_TRUE_TE */
#define ODE_HIL_TR_TRUE_OMEGA           12u     /* 0x0130: ODE_HIL_REG_TRUE_OMEGA */
#define ODE_HIL_TR_TRUE_THETA_E         14u     /* 0x0138: ODE_HIL_REG_TRUE_THETA_E */
#define ODE_HIL_TR_TRUE_T_MAG           16u     /* 0x0140: ODE_HIL_REG_TRUE_T_MAG */
#define ODE_HIL_TR_TRUE_T_WND           18u     /* 0x0148: ODE_HIL_REG_TRUE_T_WND */
#define ODE_HIL_TR_TRUE_LOSS_W          20u     /* 0x0150: ODE_HIL_REG_TRUE_LOSS_W */
/* Extended RO telemetry (additive above ode_regs.h 0x0150) */
#define ODE_HIL_TR_P_DC_Q8              22u     /* 0x0158: Last-step P_dc (int32 Q23.8 [W]) */
#define ODE_HIL_TR_P_MECH_Q8            23u     /* 0x015C: Last-step P_mech (int32 Q23.8 [W]) */
#define ODE_HIL_TR_E_RESID_MJ_Q8        24u     /* 0x0160: Cumulative energy residual (int32 Q23.8 [mJ]) */
#define ODE_HIL_TR_E_DC_J_Q8            25u     /* 0x0164: Cumulative DC energy (int32 Q23.8 [J]) */
#define ODE_HIL_TR_P_DC_1S_Q8           26u     /* 0x0168: 1-second average P_dc (int32 Q23.8 [W]) */
#define ODE_HIL_TR_P_RESID_1S_Q8        27u     /* 0x016C: 1-second energy residual (int32 Q23.8 [W]) */
#define ODE_HIL_TR_TRACE_TS_HI16        28u     /* 0x0170: [15:0]=time64_in[63:48] epoch high bits */
#define ODE_HIL_TR_THERM_AUX_Q87        29u     /* 0x0174: [15:0]=T_stator (Q8.7), [31:16]=T_coolant (Q8.7) */
#define ODE_HIL_TR_THERM_FILT_Q87       30u     /* 0x0178: [15:0]=filt T_wnd (Q8.7), [31:16]=filt T_cool (Q8.7) */

/* Window 6: ext_cfg[4] mapped at 0x0180..0x018F */
#define ODE_HIL_REG_EXT_CFG_BASE        0x0180u
#define ODE_HIL_EXT_CFG_FLAGS           0u      /* 0x0180: ODE_HIL_EXT_* bitmask & thermal time-lapse */
#define ODE_HIL_EXT_CFG_INIT_OMEGA      1u      /* 0x0184: Initial/dyno mechanical speed (int32 Q16.16 [rad/s]) */
#define ODE_HIL_EXT_CFG_INIT_ID_IQ      2u      /* 0x0188: [15:0]=init_id (Q9.6 A), [31:16]=init_iq (Q9.6 A) */
#define ODE_HIL_EXT_CFG_INIT_THETA_M    3u      /* 0x018C: Initial mechanical angle on RESET_STATE (Q0.32 turns) */

/* ODE_HIL_EXT_CFG_FLAGS bit definitions */
#define ODE_HIL_EXT_TIMELAPSE_MASK      0x000000FFu /* [7:0]: Thermal time-lapse factor 1..100 (0 -> 1x) */
#define ODE_HIL_EXT_IDEAL_INVERTER      (1u << 8)   /* Force ideal lossless 0-deadtime inverter (VAL-03) */
#define ODE_HIL_EXT_HOLD_SPEED          (1u << 9)   /* Hold mechanical speed constant (dyno mode) */
#define ODE_HIL_EXT_ENC_QUANT_OFF       (1u << 10)  /* Disable 12-bit encoder quantization (SIM-05 toggle) */
#define ODE_HIL_EXT_ENERGY_RESET        (1u << 11)  /* Zero cumulative energy balance accumulators */
#define ODE_HIL_EXT_LOAD_INIT           (1u << 12)  /* Load INIT_* on RESET_STATE; track dyno speed if HOLD_SPEED */
#define ODE_HIL_EXT_PACED_RT            (1u << 13)  /* Hardware 1.0 us crystal-locked pacer (20.000 kHz exact RT) */
#define ODE_HIL_EXT_OPEN_SW_LO_SHIFT    16u         /* [18:16]: Optional lower-IGBT open-switch faults A/B/C */
#define ODE_HIL_EXT_OPEN_SW_LO_MASK     (0x7u << ODE_HIL_EXT_OPEN_SW_LO_SHIFT)

/* ============================================================================
 * DSP48E2-Aligned Fixed-Point Datatypes (Native <=18x18 Single-DSP Multiplies)
 * ============================================================================ */
typedef ap_fixed<26, 10>   fp_curr_state_t; /* [-512, +512) A, 16 frac bits (exact Q10.16, LSB 15.3 uA) */
typedef ap_fixed<32, 12>   fp_omega_state_t;/* [-2048, +2048) rad/s, 20 frac bits (LSB 0.95 urad/s) */
typedef ap_fixed<32, 10>   fp_temp_state_t; /* [-512, +512) deg C, 22 frac bits (LSB 2.38e-7 C) */

typedef ap_fixed<18, 10>   fp_curr_t;       /* [-512, +512) A, 8 frac bits (LSB 3.91 mA, 5-LUT DSP) */
typedef ap_fixed<18, 11>   fp_volt_t;       /* [-1024, +1024) V, 7 frac bits (LSB 7.81 mV, 5-LUT DSP) */
typedef ap_fixed<18, 12>   fp_omega_t;      /* [-2048, +2048) rad/s, 6 frac bits (LSB 15.6 mrad/s) */
typedef ap_fixed<18, 14>   fp_we_t;         /* [-8192, +8192) rad/s, 4 frac bits (electrical speed) */
typedef ap_fixed<18, 10>   fp_torque_t;     /* [-512, +512) N*m, 8 frac bits (LSB 3.91 mNm, 5-LUT DSP) */
typedef ap_fixed<22, 19>   fp_power_t;      /* [-262 kW, +262 kW), 3 frac bits (LSB 0.125 W) */

typedef ap_fixed<18, 2>    fp_trig_t;       /* [-2, +2), 16 frac bits (sin/cos) */
typedef ap_ufixed<12, 1>   ufrac_t;         /* [0, 2), 11 frac bits (exact 0.0, 0.5, 1.0; 0.49 ns LSB) */
typedef ap_fixed<18, 1>    fp_flux_t;       /* [-1, +1) Vs, 17 frac bits (LSB 7.6 uVs) */
typedef ap_ufixed<17, -1>  fp_res_t;        /* [0, 0.5) Ohm, 18 frac bits */
typedef ap_ufixed<17, -6>  fp_ind_t;        /* [0, 15.625 mH), 23 frac bits */
typedef ap_ufixed<17, -3>  fp_invl_dt_t;    /* dt/L in [0, 0.125) A/V, 20 frac bits */
typedef ap_ufixed<17, -9>  fp_invj_dt_t;    /* dt/J in [0, 1.95e-3) rad/(s*Nm), 26 frac bits */

/* ============================================================================
 * Top-Level Synthesizable Vitis HLS IP Prototype
 * ============================================================================ */
void ode_hil_plant(
    /* 128-bit HP AXI Trace DMA Master (32-byte OdeTraceSample = 2 beats) */
    ap_uint<128>        *trace_mem,

    /* Trace DMA Ring Control (EXACT ode_regs.h 0x001C..0x0034) */
    uint32_t             trace_capacity,
    uint32_t             trace_ctrl,
    uint32_t            *trace_wr_idx,
    uint32_t            *trace_dropped,

    /* BRAM-backed AXI4-Lite Register Windows (EXACT ode_regs.h 0x0040..0x0150 + Ext 0x0158..0x018F) */
    uint32_t             cfg_ctrl[16],
    uint32_t             cfg_motor[16],
    uint32_t             fault_cfg[8],
    uint32_t             stat_ro[8],
    uint32_t             telem_ro[32],
    uint32_t             ext_cfg[4],

    /* Direct Synchronous PL Wires <-> ode_timebase64 & ode_nn_temp (142.857 MHz) */
    volatile uint64_t   *time64_in,
    uint16_t             pwm_duty_a_in,
    uint16_t             pwm_duty_b_in,
    uint16_t             pwm_duty_c_in,
    bool                 pwm_gate_en_in,
    int16_t              nn_t_mag_in,
    uint16_t             theta_est_in,

    bool                *pwm_irq_out,
    bool                *pwm_reload_out,
    bool                *ocp_trip_out,
    bool                *hil_miss_out,
    bool                *hil_running_out,
    ap_uint<12>         *adc_ia_out,
    ap_uint<12>         *adc_ib_out,
    ap_uint<12>         *adc_ic_out,
    ap_uint<12>         *adc_vdc_out,
    ap_uint<12>         *enc_theta_m_out,
    ap_uint<12>         *enc_theta_e_out,
    bool                *enc_index_out,
    int32_t             *enc_omega_out,
    uint16_t            *pwm_carrier_out,
    uint16_t            *pwm_period_out,
    uint32_t            *hil_step_cycles_out,
    bool                *hil_step_done_out
);

#endif /* ODE_HIL_PLANT_H */
