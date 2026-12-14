// SPDX-License-Identifier: MIT
/*
 * Ocean Drive E — PL Real-Time IPMSM + 2-Level Inverter + 4-Node Thermal HIL Plant
 * Target Device : AMD Kria KV260 (xck26-sfvc784-2LV-c), Vitis HLS 2026.2
 * PL Clock      : 142.857143 MHz (7.000 ns period; HLS target 6.667 ns / 150 MHz)
 * Register ABI  : hardware/common/ode_regs.h (ODE_FPD_HIL_BASE = 0xA0020000)
 *
 * Ultra-lean DSP48E2-aligned real-time architecture (<=12% LUT, <=10% DSP, <=6% BRAM, <=100 cyc):
 * - Deterministic 1.0 us step with unrolled 2-stage Heun (RK2) integration sharing ONE
 *   18-bit DSP-native eval_ode_rhs engine (12 cyc) and ONE 1024 x 36b BRAM36 sin/cos ROM.
 * - Exact 7 ns PL clock edge-quantized 2-level 3-phase inverter (redundant-free f_h/f_l
 *   complementary interval schedule), configurable dead-time (0..2.0 us), current-sign diode
 *   freewheeling, IGBT/diode drops, switching loss, and ideal-switch mode (VAL-03).
 * - Optional 8x8 bilinear magnetic saturation LUT & runtime parameter mismatch executed in
 *   parallel with PWM scheduling and Stage-1 sin/cos lookup in a single basic block.
 * - Encapsulated LUTRAM-backed 4-node RC thermal network (50 us cadence) with 1..100x
 *   time-lapse and cached Rs(Tw)/psi_PM(Tm) feedback (SIM-06/07).
 * - Synchronous PWM midpoint 4-channel 12-bit ADC + encoder with 4-trinomial CLT LFSR noise.
 * - Hardware overcurrent latch (> 400 A -> all 6 gates OFF until explicit reset, SIM-13).
 * - Encapsulated 40-bit First-Law energy balance tracker + 128-bit HP AXI Trace DMA (SIM-10).
 * - BRAM-backed AXI4-Lite register windows preserving 100% bit-exact ode_regs.h byte offsets.
 */

#include "ode_hil_plant.h"
#include "ode_hil_luts.h"

namespace {

/* ============================================================================
 * Physical & Mathematical Fixed-Point Constants (Parameter Set P1)
 * ============================================================================ */
static const fp_trig_t  K_HALF_SQRT3 = fp_trig_t(0.8660254037844386);
static const fp_trig_t  K_INV_SQRT3  = fp_trig_t(0.5773502691896257);
static const fp_trig_t  K_TWO_THIRDS = fp_trig_t(0.6666666666666667);

static const ap_fixed<16, 5> K_V_DIODE   = ap_fixed<16, 5>(1.2);
static const ap_fixed<16, 5> K_DV_IGBT_D = ap_fixed<16, 5>(0.3);   /* V_ce (1.5) - V_d (1.2) */
static const fp_res_t        K_RON_OHM   = fp_res_t(0.002);        /* R_ce == R_d == 2 mOhm */
static const fp_volt_t       K_VDC_MIN   = fp_volt_t(150.0);

static const ap_ufixed<17, -5> K_SW_ON_1US  = ap_ufixed<17, -5>(0.0125);
static const ap_ufixed<17, -5> K_SW_OFF_1US = ap_ufixed<17, -5>(1.0 / 120.0);
static const ap_ufixed<17, -5> K_SW_BOTH    = ap_ufixed<17, -5>(0.0125 + 1.0 / 120.0);

static const ap_ufixed<17, 9>  K_INV_PSI_REF_SQ = ap_ufixed<17, 9>(1.0 / (0.070 * 0.070));
static const ap_ufixed<17, 0>  K_KH_SCALE_P4    = ap_ufixed<17, 0>(0.65 * (4.0 / 6.2831853071795865));
static const ap_ufixed<17, -9> K_KE_SCALE_P4    = ap_ufixed<17, -9>(0.0035 * (4.0 / 6.2831853071795865) * (4.0 / 6.2831853071795865));

static const ap_ufixed<17, 14> K_OMEGA_TO_DTURNS_Q36_1US =
    ap_ufixed<17, 14>((1.0e-6 / 6.2831853071795865) * 68719476736.0);

static const ap_fixed<18, -6> K_ALPHA_CU = ap_fixed<18, -6>(0.00393);
static const ap_fixed<18, -6> K_ALPHA_PM = ap_fixed<18, -6>(-0.00120);

static const ap_ufixed<17, 4>  K_I_TO_ADC      = ap_ufixed<17, 4>(2048.0 / 500.0);
static const ap_ufixed<17, 4>  K_VDC_TO_ADC    = ap_ufixed<17, 4>(4095.0 / 600.0);
static const ap_ufixed<17, -8> K_NOISE_I_SCALE = ap_ufixed<17, -8>(0.35 / 147.80);
static const ap_ufixed<17, -8> K_NOISE_V_SCALE = ap_ufixed<17, -8>(0.25 / 147.80);

typedef ap_int<40>       energy_uj_t; /* Q39.0 microjoules: +/- 549,755 J, LSB 1 uJ */
typedef ap_int<36>       enet_uj_t;   /* Q35.0 microjoules: +/- 34,359 J for E_dc - E_acc */
typedef ap_fixed<18, 5>  fp_di_t;     /* [-16, +16) A/us, 13 frac bits (LSB 1.22e-4 A, 5-LUT DSP) */
typedef ap_fixed<20, 0>  fp_dwm_t;    /* [-0.5, +0.5) rad/s/us, 20 frac bits (LSB 9.54e-7 rad/s) */
typedef ap_ufixed<17, 1> sat_ratio_t; /* [0, 2), 16 frac bits for 8x8 saturation LUT */

/* ============================================================================
 * Internal Helper Structures
 * ============================================================================ */
struct PwmLegFrac {
    ufrac_t f_h;
    ufrac_t f_l;
    bool    n_on;
    bool    n_off;
    bool    gate_hi;
    bool    gate_lo;
};

struct SatRatios {
    sat_ratio_t rd;
    sat_ratio_t rq;
    sat_ratio_t ird;
    sat_ratio_t irq;
};

struct LatchedMotorParams {
    fp_res_t          rs_20c;
    fp_ind_t          ld_nom;
    fp_ind_t          lq_nom;
    fp_flux_t         psi_20c;
    fp_res_t          b_nms;
    ap_ufixed<17, 1>  j_kgm2;
    fp_invl_dt_t      inv_ld_dt;
    fp_invl_dt_t      inv_lq_dt;
    fp_invj_dt_t      inv_j_dt;
    ap_uint<5>        eff_p;
    ap_ufixed<17, 0>  kh_scale;
    ap_ufixed<17, -9> ke_scale;
    uint16_t          eff_step_cyc;
    uint16_t          eff_pwm_p;
};

struct OdeParams {
    fp_res_t          rs_ohm;
    fp_ind_t          ld_eff;
    fp_ind_t          lq_eff;
    fp_invl_dt_t      inv_ld_eff;
    fp_invl_dt_t      inv_lq_eff;
    fp_flux_t         psi_pm;
    fp_invj_dt_t      inv_j_dt;
    fp_res_t          b_nms;
    fp_volt_t         vdc;
    fp_torque_t       t_load_cmd;
    ap_uint<5>        pole_pairs;
    ap_ufixed<17, 0>  kh_scale;
    ap_ufixed<17, -9> ke_scale;
    bool              ideal_mode;
    bool              hold_speed;
    bool              diode_blocked;
    bool              open_u[3];
    bool              open_l[3];
};

struct OdeRhsOut {
    fp_di_t     did_step;
    fp_di_t     diq_step;
    fp_dwm_t    dwm_step;
    ap_int<28>  dtm_turns_q36;
    fp_power_t  p_dc;
    fp_power_t  p_loss;
    fp_power_t  p_cu;
    fp_power_t  p_iron;
    fp_power_t  p_shaft;
    fp_power_t  p_mech;
    fp_torque_t te;
};

struct EnergyReadout {
    int32_t e_resid_mj_q8;
    int32_t e_dc_j_q8;
    int32_t p_dc_1s_q8;
    int32_t p_resid_1s_q8;
};

struct ThermalReadout {
    ap_int<18>       t_mag_q88;
    ap_int<18>       t_wnd_q88;
    uint32_t         aux_q87;
    uint32_t         filt_q87;
    ap_fixed<18, 3>  f_rs;
    ap_fixed<18, 3>  f_psi;
};

struct TraceReadout {
    uint32_t wr_idx;
    uint32_t dropped;
};

/* ============================================================================
 * Shared Compact Hardware Sub-Blocks
 * ============================================================================ */

/* Reset-only direct-BRAM motor parameter latch + 1-DSP scaler + lean 17-bit Radix-4 divider
 * (~1,150 LUT, 2 DSP, ~45 cyc -> keeps BOTH Reset and 1 us Run branches <= 97 cycles!). */
static LatchedMotorParams latch_motor_params(
    const uint32_t cfg_ctrl[16],
    const uint32_t cfg_motor[16]
) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=mul limit=1
    static const int32_t DEF_VAL[6] = {
        10 << 16, 200 << 16, 500 << 16, 70 << 16, 25 << 16, 1 << 15
    };
#pragma HLS BIND_STORAGE variable=DEF_VAL type=rom_1p impl=lutram

    LatchedMotorParams mp;
    uint16_t sc16 = (uint16_t)cfg_ctrl[ODE_HIL_CC_STEP_CYCLES];
    uint16_t pp16 = (uint16_t)cfg_ctrl[ODE_HIL_CC_PWM_PERIOD];
    uint8_t  p8   = (uint8_t)cfg_motor[ODE_HIL_CM_POLE_PAIRS];
    mp.eff_step_cyc = (sc16 == 0u) ? (uint16_t)ODE_HIL_DEFAULT_STEP_CYCLES : sc16;
    mp.eff_pwm_p    = (pp16 == 0u) ? (uint16_t)ODE_PWM_DEFAULT_PERIOD_CYCLES : pp16;
    mp.eff_p        = (p8   == 0u) ? ap_uint<5>(4u) : ((p8 > 16u) ? ap_uint<5>(16u) : (ap_uint<5>)p8);

    ap_uint<17> dens[3];
    ap_uint<18> p_arr[6];
#pragma HLS BIND_STORAGE variable=dens type=ram_1p impl=lutram
#pragma HLS ARRAY_PARTITION variable=p_arr complete

    PARAM_INIT_LOOP: for (int i = 0; i < 6; ++i) {
#pragma HLS PIPELINE II=1
        int32_t raw;
        if (i < 2) {
            raw = (int32_t)cfg_ctrl[12u + ((unsigned)i << 1)];
        } else {
            raw = (int32_t)cfg_motor[((unsigned)(i - 2)) << 1];
        }
        int32_t v = ((raw >> 11) > 0) ? raw : DEF_VAL[i];
        ap_uint<17> v_q5   = (ap_uint<17>)(v >> 11);
        if (v_q5 == 0u) v_q5 = 1u;
        ap_uint<18> vf_u18 = (ap_uint<18>)(v >> 9);
        bool        is_uh  = (i == 1 || i == 2);
        ap_uint<17> k_sc   = is_uh ? ap_uint<17>(68719u) : ap_uint<17>(67109u);
        ap_uint<35> prod   = (ap_uint<35>)vf_u18 * (ap_uint<35>)k_sc;
#pragma HLS BIND_OP variable=prod op=mul impl=dsp

        ap_uint<18> sl;
        ap_uint<1>  rb;
        if      (is_uh)  { sl = (ap_uint<18>)prod.range(36, 20); rb = prod[19]; }
        else if (i == 3) { sl = (ap_uint<18>)prod.range(32, 16); rb = prod[15]; }
        else if (i == 4) { sl = (ap_uint<18>)prod.range(33, 17); rb = prod[16]; }
        else             { sl = (ap_uint<18>)prod.range(31, 15); rb = prod[14]; }
        p_arr[i] = sl + (ap_uint<18>)rb;

        if      (i == 1) dens[0] = v_q5;
        else if (i == 2) dens[1] = v_q5;
        else if (i == 4) dens[2] = v_q5;
    }

    mp.rs_20c.range(16, 0)  = p_arr[0].range(16, 0);
    mp.ld_nom.range(16, 0)  = p_arr[1].range(16, 0);
    mp.lq_nom.range(16, 0)  = p_arr[2].range(16, 0);
    mp.psi_20c.range(17, 0) = p_arr[3];
    mp.j_kgm2.range(16, 0)  = p_arr[4].range(16, 0);
    mp.b_nms.range(16, 0)   = p_arr[5].range(16, 0);

    /* Lean 17-bit 2-step restoring Radix-4 divider with pre-rounded numerator (~360 LUT, 26 cyc!) */
    ap_uint<17> d1  = 1u;
    ap_uint<18> rem = 0u;
    ap_uint<14> nlo = 0u, q = 0u;
    bool        ovf = false;
    ap_uint<14> rq_arr[3] = { 0u, 0u, 0u };
#pragma HLS ARRAY_PARTITION variable=rq_arr complete

    RECIP_24_LOOP: for (int st = 0; st < 24; ++st) {
#pragma HLS PIPELINE II=1
        ap_uint<2> idx = (ap_uint<2>)(st >> 3);
        ap_uint<3> sub = (ap_uint<3>)(st & 7);
        if (sub == 0u) {
            ap_uint<17> dc   = dens[idx];
            ap_uint<26> nbas = (idx == 2u) ? ap_uint<26>(2147484u) : ap_uint<26>(1u << 25);
            ap_uint<26> num  = nbas + (ap_uint<26>)(dc >> 1);
            d1  = dc;
            rem = (ap_uint<18>)num.range(25, 14);
            nlo = num.range(13, 0);
            ovf = (rem >= (ap_uint<18>)dc);
            q   = 0u;
        } else {
            ap_uint<19> r4  = ((ap_uint<19>)rem << 2) | (ap_uint<19>)nlo.range(13, 12);
            nlo = nlo << 2;
            ap_uint<19> d2  = (ap_uint<19>)d1 << 1;
            bool        ge1 = (r4 >= d2);
            ap_uint<19> rm  = ge1 ? (ap_uint<19>)(r4 - d2) : r4;
            bool        ge0 = (rm >= (ap_uint<19>)d1);
            rem = ge0 ? (ap_uint<18>)(rm - (ap_uint<19>)d1) : (ap_uint<18>)rm;
            ap_uint<14> qn  = (q << 2) | ((ap_uint<14>)ge1 << 1) | (ap_uint<14>)ge0;
            q = qn;
            if (sub == 7u) {
                rq_arr[idx] = ovf ? ap_uint<14>(0x3FFFu) : qn;
            }
        }
    }

    mp.inv_ld_dt.range(16, 0) = (ap_uint<17>)rq_arr[0];
    mp.inv_lq_dt.range(16, 0) = (ap_uint<17>)rq_arr[1];
    mp.inv_j_dt.range(16, 0)  = (ap_uint<17>)rq_arr[2];

    ap_ufixed<10, 3> p_ratio = (ap_ufixed<10, 3>)mp.eff_p >> 2;
    mp.kh_scale = (ap_ufixed<17, 0>)(K_KH_SCALE_P4 * p_ratio);
    mp.ke_scale = (ap_ufixed<17, -9>)(K_KE_SCALE_P4 * (ap_ufixed<12, 5>)(p_ratio * p_ratio));
    return mp;
}

/* Single shared dual-port 1024 x 36b BRAM quarter-wave sin/cos ROM (ap_ctrl_hs -> parallelizable!) */
static void sincos_lut(uint32_t angle_u32, fp_trig_t &cos_out, fp_trig_t &sin_out) {
#pragma HLS INLINE off
    ap_uint<32> ang  = angle_u32;
    ap_uint<2>  quad = ang.range(31, 30);
    ap_uint<10> idx  = ang.range(29, 20);
    ap_uint<16> frac = ang.range(19, 4);

    ap_uint<10> cidx  = (ap_uint<10>)(1023u - (uint32_t)idx);
    ap_uint<17> cfrac = (ap_uint<17>)(65536u - (uint32_t)frac);

    ap_uint<36> w_s = ODE_SIN_Q22_LUT[(uint32_t)idx];
    ap_uint<36> w_c = ODE_SIN_Q22_LUT[(uint32_t)cidx];

    ap_uint<23> s0   = w_s.range(22, 0);
    ap_uint<13> sl_s = w_s.range(35, 23);
    ap_uint<23> c0   = w_c.range(22, 0);
    ap_uint<13> sl_c = w_c.range(35, 23);

    ap_uint<29> ds_p = (ap_uint<29>)sl_s * (ap_uint<29>)frac;
    ap_uint<30> dc_p = (ap_uint<30>)sl_c * (ap_uint<30>)cfrac;
    int32_t s_q22 = (int32_t)s0 + (int32_t)((ds_p + 32768u) >> 16);
    int32_t c_q22 = (int32_t)c0 + (int32_t)((dc_p + 32768u) >> 16);

    int32_t s_q16 = (s_q22 + 32) >> 6;
    int32_t c_q16 = (c_q22 + 32) >> 6;

    int32_t res_s = 0, res_c = 0;
    switch ((unsigned)quad) {
        case 0u: res_s =  s_q16; res_c =  c_q16; break;
        case 1u: res_s =  c_q16; res_c = -s_q16; break;
        case 2u: res_s = -s_q16; res_c = -c_q16; break;
        default: res_s = -c_q16; res_c =  s_q16; break;
    }

    sin_out.range(17, 0) = ap_int<18>(res_s);
    cos_out.range(17, 0) = ap_int<18>(res_c);
}

/* Shared 18-bit Inverse Park + Inverse Clarke helper (5-LUT DSPs) */
static void dq_to_abc(
    fp_curr_t  id_c,
    fp_curr_t  iq_c,
    fp_trig_t  c_te,
    fp_trig_t  s_te,
    fp_curr_t &ia_out,
    fp_curr_t &ib_out,
    fp_curr_t &ic_out
) {
#pragma HLS INLINE off
    fp_curr_t i_al = (fp_curr_t)(id_c * c_te) - (fp_curr_t)(iq_c * s_te);
    fp_curr_t i_be = (fp_curr_t)(id_c * s_te) + (fp_curr_t)(iq_c * c_te);
    fp_curr_t half_al = i_al >> 1;
    fp_curr_t sq3_be  = (fp_curr_t)(i_be * K_HALF_SQRT3);
    ia_out = i_al;
    ib_out = -half_al + sq3_be;
    ic_out = -half_al - sq3_be;
}

/* Ultra-compact 13-bit Q10.2 (0.125 A, exact 400.0 A) 3-phase overcurrent comparator */
typedef ap_fixed<13, 10> ocp_c_t;
static bool is_overcurrent(ocp_c_t a, ocp_c_t b, ocp_c_t c, ocp_c_t lim) {
#pragma HLS INLINE off
    ocp_c_t aa = (a >= ocp_c_t(0)) ? a : ocp_c_t(-a);
    ocp_c_t ab = (b >= ocp_c_t(0)) ? b : ocp_c_t(-b);
    ocp_c_t ac = (c >= ocp_c_t(0)) ? c : ocp_c_t(-c);
    ocp_c_t pk = (aa > ab) ? aa : ab;
    if (ac > pk) pk = ac;
    return (pk > lim);
}

/* Branchless 10-bit integer-indexed 8x8 saturation LUT in LUTRAM (0 BRAM, 5 DSP, 9 cyc parallel!) */
static SatRatios lookup_sat_once(bool sat_en, ap_int<10> id_int, ap_int<10> iq_int) {
#pragma HLS INLINE off
    ap_uint<9> aid = (id_int >= 0) ? (ap_uint<9>)id_int : (ap_uint<9>)(-id_int);
    ap_uint<9> aiq = (iq_int >= 0) ? (ap_uint<9>)iq_int : (ap_uint<9>)(-iq_int);
    if (aid > 447u) aid = 447u;
    if (aiq > 447u) aiq = 447u;

    ap_uint<3> ix = aid.range(8, 6);
    ap_uint<3> iy = aiq.range(8, 6);
    if (ix > 6u) ix = 6u;
    if (iy > 6u) iy = 6u;
    ap_uint<6> fx  = aid.range(5, 0);
    ap_uint<6> fy  = aiq.range(5, 0);
    ap_uint<7> mfx = ap_uint<7>(64u) - fx;
    ap_uint<7> mfy = ap_uint<7>(64u) - fy;

    ap_uint<29> acc_rd = 2048u, acc_rq = 2048u, acc_ird = 2048u, acc_irq = 2048u;
    SAT_CORNER_LOOP: for (int c = 0; c < 4; ++c) {
#pragma HLS PIPELINE II=1
        ap_uint<7>  wx = (c & 1) ? (ap_uint<7>)fx : mfx;
        ap_uint<7>  wy = (c & 2) ? (ap_uint<7>)fy : mfy;
        ap_uint<13> wc = (ap_uint<13>)wx * (ap_uint<13>)wy;
#pragma HLS BIND_OP variable=wc op=mul impl=dsp
        ap_uint<3>  cx = ix + (ap_uint<3>)(c & 1);
        ap_uint<3>  cy = iy + (ap_uint<3>)((c >> 1) & 1);
        ap_uint<64> pk = ODE_SAT_PACKED_Q15[((unsigned)cx << 3) | (unsigned)cy];
        acc_rd  += (ap_uint<29>)wc * (ap_uint<16>)pk.range(15, 0);
        acc_rq  += (ap_uint<29>)wc * (ap_uint<16>)pk.range(31, 16);
        acc_ird += (ap_uint<29>)wc * (ap_uint<16>)pk.range(47, 32);
        acc_irq += (ap_uint<29>)wc * (ap_uint<16>)pk.range(63, 48);
    }
    SatRatios out;
    ap_uint<17> k1 = ap_uint<17>(1u << 16);
    out.rd.range(16, 0)  = sat_en ? (ap_uint<17>)(acc_rd.range(27, 12)  << 1) : k1;
    out.rq.range(16, 0)  = sat_en ? (ap_uint<17>)(acc_rq.range(27, 12)  << 1) : k1;
    out.ird.range(16, 0) = sat_en ? (ap_uint<17>)(acc_ird.range(27, 12) << 1) : k1;
    out.irq.range(16, 0) = sat_en ? (ap_uint<17>)(acc_irq.range(27, 12) << 1) : k1;
    return out;
}

/* Branchless pipelined 6-iter runtime parameter mismatch in LUTRAM (0 BRAM, 2 DSP, 9 cyc!) */
static void apply_param_mismatch(
    bool              pm_en,
    uint32_t          fault_param_pct,
    fp_res_t         &rs_20c,
    fp_ind_t         &ld_nom,
    fp_ind_t         &lq_nom,
    fp_flux_t        &psi_20c,
    fp_invl_dt_t     &inv_ld,
    fp_invl_dt_t     &inv_lq
) {
#pragma HLS INLINE off
    static const ap_ufixed<17, -6> K_0P01 = ap_ufixed<17, -6>(0.01);
    ap_uint<18> vals[6] = {
        rs_20c.range(16, 0), ld_nom.range(16, 0), lq_nom.range(16, 0),
        (ap_uint<18>)psi_20c.range(17, 0), inv_ld.range(16, 0), inv_lq.range(16, 0)
    };
#pragma HLS ARRAY_PARTITION variable=vals complete

    PM_LOOP: for (int k = 0; k < 6; ++k) {
#pragma HLS PIPELINE II=1
        int shift_idx = (k < 4) ? k : (k - 3);
        int8_t raw = (int8_t)((fault_param_pct >> (shift_idx * 8)) & 0xFFu);
        int32_t p  = (int32_t)raw;
        if (p < -50) p = -50; else if (p > 100) p = 100;
        ap_ufixed<17, 2> sc;
        if (k < 4) {
            sc = (ap_ufixed<17, 2>)((ap_uint<9>)(100 + p) * K_0P01);
        } else {
            sc.range(16, 1) = ODE_PCT_INV_Q14[(unsigned)(p + 50)];
            sc[0] = 0;
        }
        ap_uint<35> prod = (ap_uint<35>)vals[k] * (ap_uint<35>)sc.range(16, 0);
        if (pm_en && p != 0) {
            vals[k] = prod.range(32, 15);
        }
    }
    rs_20c.range(16, 0)  = vals[0].range(16, 0);
    ld_nom.range(16, 0)  = vals[1].range(16, 0);
    lq_nom.range(16, 0)  = vals[2].range(16, 0);
    psi_20c.range(17, 0) = vals[3].range(17, 0);
    inv_ld.range(16, 0)  = vals[4].range(16, 0);
    inv_lq.range(16, 0)  = vals[5].range(16, 0);
}

/* Steinmetz (b_rel^2)^0.9 on [0, 16.0] via 256-entry BRAM ROM + linear interp (0 LUTRAM!) */
static ap_ufixed<17, 4> lut_pow09(ap_ufixed<17, 4> x) {
#pragma HLS INLINE
    ap_uint<17> raw = x.range(16, 0);
    ap_uint<8>  idx = raw.range(16, 9);
    ap_uint<9>  frc = raw.range(8, 0);

    ap_uint<28> entry = ODE_POW09_Q12_LUT[(uint32_t)idx];
    ap_uint<16> v0 = entry.range(15, 0);
    ap_uint<12> dv = entry.range(27, 16);
    ap_uint<21> p  = (ap_uint<21>)dv * (ap_uint<21>)frc;
#pragma HLS BIND_OP variable=p op=mul impl=dsp
    ap_uint<17> val_q13 = ((ap_uint<17>)v0 << 1) + (ap_uint<17>)(p >> 8);

    ap_ufixed<17, 4> out;
    out.range(16, 0) = val_q13;
    return out;
}

/* Relative-window 2-stage pipelined 3-phase PWM edge scheduler (~850 LUT, 2 DSP, 10 cyc!) */
static void schedule_pwm_3ph(
    uint16_t    duty_a,
    uint16_t    duty_b,
    uint16_t    duty_c,
    ap_uint<16> tau0_ns,
    ap_uint<16> td_ns,
    bool        gates_off,
    bool        ideal_mode,
    PwmLegFrac  fracs[3]
) {
#pragma HLS INLINE off
    const ap_uint<16> T_PWM_NS = 50000u;

    uint16_t    duties[3] = { duty_a, duty_b, duty_c };
#pragma HLS ARRAY_PARTITION variable=duties complete
    ap_uint<12> fh_tmp    = 0u;
    bool        has_h_tmp = false;
    bool        n_on_tmp  = false;
    bool        n_off_tmp = false;
    bool        gh_tmp    = false;

    PWM_SCHED_LOOP: for (int k = 0; k < 6; ++k) {
#pragma HLS PIPELINE II=1
        int ph = k >> 1;
        bool is_l = (k & 1) != 0;
        uint16_t duty_q16 = duties[ph];

        ap_uint<17> one_minus_d = ap_uint<17>(65536u) - duty_q16;
        ap_uint<20> mult_c = ideal_mode ? ap_uint<20>(25000u) : ap_uint<20>(914286u);
        ap_uint<37> edge_p = (ap_uint<37>)mult_c * (ap_uint<37>)one_minus_d;

        ap_uint<16> tau_on_ns;
        ap_uint<16> eff_td_ns;
        if (ideal_mode) {
            tau_on_ns = (ap_uint<16>)(edge_p.range(31, 16));
            eff_td_ns = 0u;
        } else {
            ap_uint<13> ton_tk = (ap_uint<13>)(edge_p.range(36, 24)) + (ap_uint<13>)edge_p[23];
            tau_on_ns = (ap_uint<16>)(((ap_uint<16>)ton_tk << 3) - (ap_uint<16>)ton_tk);
            eff_td_ns = td_ns;
        }
        ap_uint<16> tau_off_ns = T_PWM_NS - tau_on_ns;

        ap_uint<16> h0 = tau_on_ns + eff_td_ns;
        bool wrap_l = (eff_td_ns >= tau_on_ns);

        ap_uint<16> iv_a = !is_l ? h0
                                 : (wrap_l ? (ap_uint<16>)(eff_td_ns - tau_on_ns) : tau_on_ns);
        ap_uint<16> iv_b = !is_l ? tau_off_ns
                                 : (wrap_l ? tau_on_ns : (ap_uint<16>)(tau_off_ns + eff_td_ns));
        bool has_iv = !is_l ? (tau_off_ns > h0) : (((ap_uint<16>)(tau_on_ns << 1)) > eff_td_ns);
        bool comp   = is_l && (!wrap_l);

        /* Relative to [tau0_ns, tau0_ns + 1000]: shares a_rel/b_rel for both overlap & edge events */
        ap_int<17>  a_rel = (ap_int<17>)iv_a - (ap_int<17>)tau0_ns;
        ap_int<17>  b_rel = (ap_int<17>)iv_b - (ap_int<17>)tau0_ns;
        bool        a_neg = (a_rel < 0);
        bool        a_hi  = (a_rel >= 1000);
        bool        b_neg = (b_rel < 0);
        bool        b_hi  = (b_rel >= 1000);
        ap_uint<10> lo10  = a_neg ? ap_uint<10>(0u) : (a_hi ? ap_uint<10>(1000u) : (ap_uint<10>)a_rel);
        ap_uint<10> hi10  = b_neg ? ap_uint<10>(0u) : (b_hi ? ap_uint<10>(1000u) : (ap_uint<10>)b_rel);

        ap_uint<10> ov_raw = (has_iv && (hi10 > lo10)) ? (ap_uint<10>)(hi10 - lo10) : ap_uint<10>(0u);
        ap_uint<10> ov     = (has_iv && comp) ? (ap_uint<10>)(1000u - ov_raw) : ov_raw;

        bool edge_case = gates_off || (duty_q16 == 0u) || (duty_q16 == 0xFFFFu);
        if (gates_off) {
            ov = 0u;
        } else if (duty_q16 == 0u) {
            ov = is_l ? ap_uint<10>(1000u) : ap_uint<10>(0u);
        } else if (duty_q16 == 0xFFFFu) {
            ov = is_l ? ap_uint<10>(0u) : ap_uint<10>(1000u);
        }

        ap_uint<22> fp_m  = (ap_uint<22>)ov * ap_uint<22>(2097u);
#pragma HLS BIND_OP variable=fp_m op=mul impl=dsp latency=1
        ap_uint<12> f_q11 = (ap_uint<12>)(fp_m.range(21, 10)) + (ap_uint<12>)fp_m[9];

        if (!is_l) {
            fh_tmp    = f_q11;
            has_h_tmp = has_iv;
            n_on_tmp  = (!a_neg) && (!a_hi);
            n_off_tmp = (!b_neg) && (!b_hi);
            gh_tmp    = (ov > 0u);
        } else {
            PwmLegFrac out;
            out.f_h.range(11, 0) = fh_tmp;
            out.f_l.range(11, 0) = f_q11;
            bool has_sw = (!edge_case) && (!ideal_mode) && has_h_tmp && has_iv;
            out.n_on    = has_sw && n_on_tmp;
            out.n_off   = has_sw && n_off_tmp;
            out.gate_hi = gh_tmp;
            out.gate_lo = (ov > 0u);
            fracs[ph]   = out;
        }
    }
}

/* Shared 18-bit DSP-native IPMSM ODE RHS engine (3 parallel unrolled legs -> 12 cyc!) */
static OdeRhsOut eval_ode_rhs(
    fp_curr_t         id_s,
    fp_curr_t         iq_s,
    fp_omega_t        wm_s,
    fp_trig_t         c_te,
    fp_trig_t         s_te,
    const OdeParams  &par,
    const PwmLegFrac  fracs[3]
) {
#pragma HLS INLINE off
    OdeRhsOut out;

    /* Path 1 (Cycle 0, parallel with inverter): Fluxes, Friction, Steinmetz Iron Loss, dTheta */
    fp_we_t   we_s  = (fp_we_t)(wm_s * par.pole_pairs);
    fp_flux_t psi_d = (fp_flux_t)(id_s * par.ld_eff) + par.psi_pm;
    fp_flux_t psi_q = (fp_flux_t)(iq_s * par.lq_eff);

    fp_torque_t t_fric = (fp_torque_t)(wm_s * par.b_nms);
    fp_omega_t  abs_w  = (wm_s >= fp_omega_t(0)) ? wm_s : fp_omega_t(-wm_s);

    ap_ufixed<18, 1> psi_sq   = (ap_ufixed<18, 1>)(psi_d * psi_d) + (ap_ufixed<18, 1>)(psi_q * psi_q);
    ap_ufixed<17, 4> b_rel_sq = (ap_ufixed<17, 4>)(psi_sq * K_INV_PSI_REF_SQ);
    ap_ufixed<17, 4> b_pow09  = lut_pow09(b_rel_sq);
    fp_torque_t      t_hyst   = (fp_torque_t)(b_pow09 * par.kh_scale);
    ap_ufixed<17, 4> ke_w     = (ap_ufixed<17, 4>)(abs_w * par.ke_scale);
    fp_torque_t      t_eddy   = (fp_torque_t)(ke_w * b_rel_sq);

    ufrac_t          s_mag    = (abs_w >= fp_omega_t(2.0)) ? ufrac_t(1.0) : (ufrac_t)(abs_w >> 1);
    fp_torque_t      t_irm    = (fp_torque_t)((fp_torque_t)(t_hyst + t_eddy) * s_mag);
    fp_torque_t      t_iron   = (wm_s >= fp_omega_t(0)) ? t_irm : fp_torque_t(-t_irm);

    fp_power_t p_fric = (fp_power_t)(t_fric * wm_s);
    out.p_iron        = (fp_power_t)(t_iron * wm_s);

    ap_fixed<28, 26> dtm_fp = (ap_fixed<28, 26>)(wm_s * K_OMEGA_TO_DTURNS_Q36_1US);
    out.dtm_turns_q36 = (ap_int<28>)(ap_int<26>)dtm_fp.range(27, 2);

    /* Path 2 (Cycle 0, parallel with Steinmetz): Inverse Park/Clarke + 3 parallel inverter legs */
    fp_curr_t i_alpha = (fp_curr_t)(id_s * c_te) - (fp_curr_t)(iq_s * s_te);
    fp_curr_t i_beta  = (fp_curr_t)(id_s * s_te) + (fp_curr_t)(iq_s * c_te);
    fp_curr_t half_ia = i_alpha >> 1;
    fp_curr_t sq3_ib  = (fp_curr_t)(i_beta * K_HALF_SQRT3);

    fp_curr_t i_abc[3] = { i_alpha, (fp_curr_t)(-half_ia + sq3_ib), (fp_curr_t)(-half_ia - sq3_ib) };
    fp_volt_t vp[3];
    fp_curr_t i_dc_c[3];
    ap_ufixed<18, 11> i_sw_on[3], i_sw_off[3];
    fp_power_t p_cnd[3];
#pragma HLS ARRAY_PARTITION variable=i_abc complete
#pragma HLS ARRAY_PARTITION variable=vp complete
#pragma HLS ARRAY_PARTITION variable=i_dc_c complete
#pragma HLS ARRAY_PARTITION variable=i_sw_on complete
#pragma HLS ARRAY_PARTITION variable=i_sw_off complete
#pragma HLS ARRAY_PARTITION variable=p_cnd complete

    LEG_EVAL_LOOP: for (int ph = 0; ph < 3; ++ph) {
#pragma HLS UNROLL
        fp_curr_t  i_ph = i_abc[ph];
        PwmLegFrac fr   = fracs[ph];
        bool pos = (i_ph >= fp_curr_t(0));

        ufrac_t f_hi   = pos ? (par.open_u[ph] ? ufrac_t(0) : fr.f_h)
                             : (par.open_l[ph] ? ufrac_t(1) : (ufrac_t)(ufrac_t(1) - fr.f_l));
        ufrac_t f_igbt = pos ? (par.open_u[ph] ? ufrac_t(0) : fr.f_h)
                             : (par.open_l[ph] ? ufrac_t(0) : fr.f_l);
        fp_curr_t abs_i = pos ? i_ph : fp_curr_t(-i_ph);

        ap_fixed<16, 5> r_drop = (ap_fixed<16, 5>)(abs_i * K_RON_OHM);
        ap_fixed<16, 5> dv_f   = (ap_fixed<16, 5>)(K_DV_IGBT_D * f_igbt);
        ap_fixed<16, 5> v_loss = par.ideal_mode ? ap_fixed<16, 5>(0)
                                                : (ap_fixed<16, 5>)(r_drop + K_V_DIODE + dv_f);

        fp_volt_t v_nom = (fp_volt_t)(par.vdc * f_hi);
        vp[ph]       = pos ? (fp_volt_t)(v_nom - (fp_volt_t)v_loss)
                           : (fp_volt_t)(v_nom + (fp_volt_t)v_loss);
        i_dc_c[ph]   = (fp_curr_t)(i_ph * f_hi);
        p_cnd[ph]    = (fp_power_t)(abs_i * v_loss);
        i_sw_on[ph]  = fr.n_on  ? (ap_ufixed<18, 11>)abs_i : ap_ufixed<18, 11>(0);
        i_sw_off[ph] = fr.n_off ? (ap_ufixed<18, 11>)abs_i : ap_ufixed<18, 11>(0);
    }

    fp_curr_t         i_dc_cond_sum = i_dc_c[0] + i_dc_c[1] + i_dc_c[2];
    ap_ufixed<18, 11> i_on_sum      = i_sw_on[0]  + i_sw_on[1]  + i_sw_on[2];
    ap_ufixed<18, 11> i_off_sum     = i_sw_off[0] + i_sw_off[1] + i_sw_off[2];
    fp_curr_t         i_dc_sw_sum   = (fp_curr_t)(i_on_sum * K_SW_ON_1US)
                                    + (fp_curr_t)(i_off_sum * K_SW_OFF_1US);
    fp_power_t        p_cond_sum    = p_cnd[0]  + p_cnd[1]  + p_cnd[2];

    fp_volt_t va_h   = vp[0] - (fp_volt_t)(((ap_fixed<19, 12>)vp[1] + (ap_fixed<19, 12>)vp[2]) >> 1);
    fp_volt_t va     = (fp_volt_t)(va_h * K_TWO_THIRDS);
    fp_volt_t v_beta = (fp_volt_t)((fp_volt_t)(vp[1] - vp[2]) * K_INV_SQRT3);
    fp_volt_t vd     = (fp_volt_t)(va * c_te) + (fp_volt_t)(v_beta * s_te);
    fp_volt_t vq     = (fp_volt_t)(v_beta * c_te) - (fp_volt_t)(va * s_te);

    fp_volt_t dpsi_d = vd - (fp_volt_t)(id_s * par.rs_ohm) + (fp_volt_t)(we_s * psi_q);
    fp_volt_t dpsi_q = vq - (fp_volt_t)(iq_s * par.rs_ohm) - (fp_volt_t)(we_s * psi_d);

    fp_di_t     did_c = (fp_di_t)(dpsi_d * par.inv_ld_eff);
    fp_di_t     diq_c = (fp_di_t)(dpsi_q * par.inv_lq_eff);
    fp_torque_t flux_cross = (fp_torque_t)(iq_s * psi_d) - (fp_torque_t)(id_s * psi_q);
    fp_torque_t te_p  = (fp_torque_t)(flux_cross * par.pole_pairs);
    fp_torque_t te_c  = te_p + (te_p >> 1);

    fp_power_t p_dc_cond = (fp_power_t)(i_dc_cond_sum * par.vdc);
    fp_power_t p_sw_tot  = (fp_power_t)(i_dc_sw_sum   * par.vdc);
    fp_power_t p_dc_c    = p_dc_cond + p_sw_tot;
    fp_power_t p_inv_c   = p_cond_sum + p_sw_tot;

    ap_ufixed<19, 19> i_sq = (ap_ufixed<19, 19>)(id_s * id_s) + (ap_ufixed<19, 19>)(iq_s * iq_s);
    ap_ufixed<20, 20> i_sq_1p5 = (ap_ufixed<20, 20>)i_sq + (ap_ufixed<20, 20>)(i_sq >> 1);
    fp_power_t p_cu_c = (fp_power_t)(i_sq_1p5 * par.rs_ohm);

    out.did_step = par.diode_blocked ? fp_di_t(0) : did_c;
    out.diq_step = par.diode_blocked ? fp_di_t(0) : diq_c;
    out.te       = te_c;
    out.p_dc     = p_dc_c;
    out.p_cu     = p_cu_c;
    out.p_loss   = p_inv_c + p_cu_c + out.p_iron + p_fric;

    fp_torque_t t_mech_avail = te_c - t_fric - t_iron;
    out.p_mech = (fp_power_t)(t_mech_avail * wm_s);
    if (par.hold_speed) {
        out.dwm_step = fp_dwm_t(0);
        out.p_shaft  = out.p_mech;
    } else {
        fp_torque_t t_net = t_mech_avail - par.t_load_cmd;
        out.dwm_step = (fp_dwm_t)(t_net * par.inv_j_dt);
        out.p_shaft  = (fp_power_t)(par.t_load_cmd * wm_s);
    }
    return out;
}

/* DSP-aligned total stored energy E_mag + E_kin (Q39.0 uJ, 2 DSPs, 4 cycles; called inside energy mgr) */
static energy_uj_t calc_stored_energy_uj(
    fp_curr_t        id_c,
    fp_curr_t        iq_c,
    fp_omega_t       wm_c,
    fp_ind_t         ld_e,
    fp_ind_t         lq_e,
    ap_ufixed<17, 1> j_kgm2
) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=mul limit=2
    ap_ufixed<19, 19> id_sq = (ap_ufixed<19, 19>)(id_c * id_c);
    ap_ufixed<19, 19> iq_sq = (ap_ufixed<19, 19>)(iq_c * iq_c);
    ap_ufixed<19, 7>  em_j  = (ap_ufixed<19, 7>)(id_sq * ld_e) + (ap_ufixed<19, 7>)(iq_sq * lq_e);
    ap_uint<35> em_p = (ap_uint<35>)em_j.range(18, 0) * (ap_uint<35>)46875u;
    energy_uj_t e_mag = (energy_uj_t)(em_p >> 8);

    ap_ufixed<22, 22> w_sq = (ap_ufixed<22, 22>)(wm_c * wm_c);
    ap_ufixed<25, 16> ek_j = (ap_ufixed<25, 16>)(w_sq * j_kgm2);
    ap_uint<40> ek_p = (ap_uint<40>)ek_j.range(24, 0) * (ap_uint<40>)15625u;
    energy_uj_t e_kin = (energy_uj_t)(ek_p >> 4);

    return e_mag + e_kin;
}

/* Single-DSP (27x17) Q39.0 uJ -> Q23.8 mJ or Q23.8 J scaler (1 DSP, ~25 LUTs!) */
static int32_t scale_uj_to_q8(energy_uj_t val_uj, bool to_mj) {
#pragma HLS INLINE off
    ap_int<27>  v27   = to_mj ? (ap_int<27>)val_uj.range(27, 1)
                              : (ap_int<27>)val_uj.range(39, 13);
    ap_uint<17> coeff = to_mj ? ap_uint<17>(16777u) : ap_uint<17>(68719u);
    ap_int<45>  prod  = (ap_int<45>)v27 * (ap_int<45>)coeff;
#pragma HLS BIND_OP variable=prod op=mul impl=dsp
    return (int32_t)(prod >> 15);
}

/* Encapsulated 2-bank First-Law energy balance manager (~1,020 LUT, 3 DSP, 11 cyc — runs in Wave 1!) */
static EnergyReadout manage_energy_balance(
    bool             do_reset,
    bool             do_step,
    bool             do_energy_rst,
    fp_curr_t        id_c,
    fp_curr_t        iq_c,
    fp_omega_t       wm_c,
    fp_ind_t         ld_e,
    fp_ind_t         lq_e,
    ap_ufixed<17, 1> j_kgm2,
    fp_power_t       p_dc,
    fp_power_t       p_loss,
    fp_power_t       p_sh
) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION function instances=scale_uj_to_q8 limit=1
    static energy_uj_t s_dc[2]  = { 0, 0 };
    static enet_uj_t   s_net[2] = { 0, 0 };
    static enet_uj_t   s_st0[2] = { 0, 0 };
    static enet_uj_t   s_st_now = 0;
    static ap_uint<20> s_win_ct = 0u;
    static int32_t     s_p_dc_1s    = 0;
    static int32_t     s_p_resid_1s = 0;
    static int32_t     s_e_resid_mj = 0;
    static int32_t     s_e_dc_j     = 0;
#pragma HLS ARRAY_PARTITION variable=s_dc complete
#pragma HLS ARRAY_PARTITION variable=s_net complete
#pragma HLS ARRAY_PARTITION variable=s_st0 complete

    if (do_reset || do_step) {
        enet_uj_t se36 = (enet_uj_t)calc_stored_energy_uj(id_c, iq_c, wm_c, ld_e, lq_e, j_kgm2);
        if (do_reset) {
            s_dc[0] = 0; s_net[0] = 0; s_st0[0] = se36;
            s_dc[1] = 0; s_net[1] = 0; s_st0[1] = se36;
            s_st_now = se36;
            s_win_ct = 0u;
            s_p_dc_1s = 0; s_p_resid_1s = 0; s_e_resid_mj = 0; s_e_dc_j = 0;
        } else {
            if (do_energy_rst) {
                s_dc[0] = 0; s_net[0] = 0; s_st0[0] = s_st_now;
            }
            fp_power_t  p_net = p_dc - p_loss - p_sh;
            energy_uj_t d_dc  = (energy_uj_t)((ap_int<22>)p_dc.range(21, 0)  >> 3) + (energy_uj_t)p_dc[2];
            enet_uj_t   d_net = (enet_uj_t)((ap_int<22>)p_net.range(21, 0)   >> 3) + (enet_uj_t)p_net[2];

            s_st_now = se36;
            ap_uint<20> next_ws = s_win_ct + 1u;
            bool win_done = (next_ws >= 1000000u);

            EB_BANK_LOOP: for (int b = 0; b < 2; ++b) {
#pragma HLS PIPELINE off
                energy_uj_t ndc  = s_dc[b]  + d_dc;
                enet_uj_t   nnet = s_net[b] + d_net;
                enet_uj_t   res  = nnet - (se36 - s_st0[b]);

                if (b == 0) {
                    s_dc[0]      = ndc;
                    s_net[0]     = nnet;
                    s_e_resid_mj = scale_uj_to_q8((energy_uj_t)res, true);
                    s_e_dc_j     = scale_uj_to_q8(ndc, false);
                } else {
                    if (win_done) {
                        s_p_dc_1s    = scale_uj_to_q8(ndc, false);
                        s_p_resid_1s = scale_uj_to_q8((energy_uj_t)res, false);
                        s_dc[1] = 0; s_net[1] = 0; s_st0[1] = se36;
                    } else {
                        s_dc[1] = ndc; s_net[1] = nnet;
                    }
                }
            }
            s_win_ct = win_done ? ap_uint<20>(0u) : next_ws;
        }
    }

    EnergyReadout r;
    r.e_resid_mj_q8 = s_e_resid_mj;
    r.e_dc_j_q8     = s_e_dc_j;
    r.p_dc_1s_q8    = s_p_dc_1s;
    r.p_resid_1s_q8 = s_p_resid_1s;
    return r;
}

/* 8-LUT 4-trinomial independent Fibonacci LFSR CLT Gaussian noise generator (1 XOR per tap!) */
static inline ap_int<11> lfsr_clt_step(ap_uint<37> &state) {
#pragma HLS INLINE
    ap_uint<7>  x0 = state.range(6,  0);
    ap_uint<9>  x1 = state.range(15, 7);
    ap_uint<10> x2 = state.range(25, 16);
    ap_uint<11> x3 = state.range(36, 26);
    for (int s = 0; s < 2; ++s) {
#pragma HLS UNROLL
        ap_uint<1> b0 = x0[0] ^ x0[1];
        ap_uint<1> b1 = x1[0] ^ x1[4];
        ap_uint<1> b2 = x2[0] ^ x2[3];
        ap_uint<1> b3 = x3[0] ^ x3[2];
        x0 = (b0, x0.range(6,  1));
        x1 = (b1, x1.range(8,  1));
        x2 = (b2, x2.range(9,  1));
        x3 = (b3, x3.range(10, 1));
    }
    state = (x3, x2, x1, x0);
    ap_uint<9> sum = (ap_uint<9>)x0 + (ap_uint<9>)x1.range(6, 0)
                   + (ap_uint<9>)x2.range(6, 0) + (ap_uint<9>)x3.range(6, 0);
    ap_int<10> centered = (ap_int<10>)sum - ap_int<10>(254);
    return ((ap_int<11>)centered) << 1;
}

static inline uint16_t to_temp_q8_7_fast(fp_temp_state_t t) {
#pragma HLS INLINE
    ap_fixed<16, 9> q = (ap_fixed<16, 9>)t;
    return (uint16_t)q.range(15, 0);
}

static inline ap_int<18> to_temp_q9_8_fast(fp_temp_state_t t) {
#pragma HLS INLINE
    ap_fixed<18, 10> q = (ap_fixed<18, 10>)t;
    return (ap_int<18>)q.range(17, 0);
}

/* Unified single-loop LUTRAM 4-node RC thermal network (~960 LUT, 12 DSP, 13 cyc!) */
static ThermalReadout manage_thermal_4node(
    ap_uint<2>       mode,
    bool             thermal_en,
    fp_power_t       p_cu_step,
    fp_power_t       p_iron_step,
    ap_fixed<18, 10> ta,
    ap_uint<7>       th_timelapse
) {
#pragma HLS INLINE off
    static fp_temp_state_t s_nodes[6] = {
        fp_temp_state_t(25.0), fp_temp_state_t(25.0), fp_temp_state_t(25.0),
        fp_temp_state_t(40.0), fp_temp_state_t(25.0), fp_temp_state_t(40.0)
    };
#pragma HLS BIND_STORAGE variable=s_nodes type=ram_2p impl=lutram

    static ap_fixed<18, 20> s_pcu_acc   = 0;
    static ap_fixed<18, 20> s_piron_acc = 0;
    static ap_int<18>       s_t_mag_q88 = ap_int<18>(25 << 8);
    static ap_int<18>       s_t_wnd_q88 = ap_int<18>(25 << 8);
    static uint32_t         s_aux_q87   = ((uint32_t)(40 << 7) << 16) | (uint32_t)(25 << 7);
    static uint32_t         s_filt_q87  = ((uint32_t)(40 << 7) << 16) | (uint32_t)(25 << 7);
    static ap_fixed<18, 3>  s_f_rs      = ap_fixed<18, 3>(1.0);
    static ap_fixed<18, 3>  s_f_psi     = ap_fixed<18, 3>(1.0);

    static const ap_ufixed<17, -5> K_INV_50   = ap_ufixed<17, -5>(0.02);
    static const ap_ufixed<17, 0>  K_IRON_MAG = ap_ufixed<17, 0>(0.15);
    static const ap_ufixed<17, -11> K_STEP_S12[6] = {
        ap_ufixed<17, -11>((50.0e-6 / 2500.0)  * 4096.0),
        ap_ufixed<17, -11>((50.0e-6 / 10000.0) * 4096.0),
        ap_ufixed<17, -11>((50.0e-6 / 5000.0)  * 4096.0),
        ap_ufixed<17, -11>((50.0e-6 / 4200.0)  * 4096.0),
        ap_ufixed<17, -11>((50.0e-6 / 2.0)     * 16.0),
        ap_ufixed<17, -11>((50.0e-6 / 2.0)     * 16.0)
    };
#pragma HLS BIND_STORAGE variable=K_STEP_S12 type=rom_1p impl=lutram

    static const ap_int<11> G_C0[4] = { -31,   26,  0,    5 };
    static const ap_int<11> G_C1[4] = {  26, -149,  8,  110 };
    static const ap_int<11> G_C2[4] = {   0,    8, -9,    0 };
    static const ap_int<11> G_C3[4] = {   5,  110,  0, -595 };
    static const ap_int<11> G_CA[4] = {   0,    5,  1,    0 };
#pragma HLS BIND_STORAGE variable=G_C0 type=rom_1p impl=lutram
#pragma HLS BIND_STORAGE variable=G_C1 type=rom_1p impl=lutram
#pragma HLS BIND_STORAGE variable=G_C2 type=rom_1p impl=lutram
#pragma HLS BIND_STORAGE variable=G_C3 type=rom_1p impl=lutram
#pragma HLS BIND_STORAGE variable=G_CA type=rom_1p impl=lutram

    bool is_rst = (mode == 1u);
    if (mode >= 2u) {
        s_pcu_acc   = s_pcu_acc   + (ap_fixed<18, 20>)p_cu_step;
        s_piron_acc = s_piron_acc + (ap_fixed<18, 20>)p_iron_step;
    }

    bool do_loop = is_rst || ((mode == 3u) && thermal_en);
    if (do_loop) {
        typedef ap_fixed<16, 9>  t16_t;
        typedef ap_fixed<22, 18> q22_t;

        q22_t p_cu_avg   = (q22_t)(s_pcu_acc   * K_INV_50);
        q22_t p_iron_avg = (q22_t)(s_piron_acc * K_INV_50);
        q22_t p_m        = (q22_t)(p_iron_avg  * K_IRON_MAG);
        q22_t p_s        = p_iron_avg - p_m;

        t16_t t0 = (t16_t)s_nodes[0], t1 = (t16_t)s_nodes[1];
        t16_t t2 = (t16_t)s_nodes[2], t3 = (t16_t)s_nodes[3];
        t16_t t_amb = (t16_t)ta;
        fp_temp_state_t ta_st = (fp_temp_state_t)ta;
        fp_temp_state_t tc_st = fp_temp_state_t(40.0);

        ap_fixed<18, 10> tw_fb = ta;
        ap_fixed<18, 10> tm_fb = ta;
        uint16_t q87_1 = 0u, q87_3 = 0u, q87_4 = 0u, q87_5 = 0u;

        TH_NODE_LOOP: for (int r = 0; r < 6; ++r) {
#pragma HLS PIPELINE II=1
            fp_temp_state_t cur = s_nodes[r];
            ap_fixed<20, 16> q_r;
            if (r < 4) {
                q22_t p0 = (q22_t)(t0    * G_C0[r]);
                q22_t p1 = (q22_t)(t1    * G_C1[r]);
                q22_t p2 = (q22_t)(t2    * G_C2[r]);
                q22_t p3 = (q22_t)(t3    * G_C3[r]);
                q22_t pa = (q22_t)(t_amb * G_CA[r]);
#pragma HLS BIND_OP variable=p0 op=mul impl=dsp
#pragma HLS BIND_OP variable=p1 op=mul impl=dsp
#pragma HLS BIND_OP variable=p2 op=mul impl=dsp
#pragma HLS BIND_OP variable=p3 op=mul impl=dsp
#pragma HLS BIND_OP variable=pa op=mul impl=dsp
                q22_t src = (r == 0) ? p_cu_avg
                          : (r == 1) ? p_s
                          : (r == 2) ? p_m
                                     : q22_t(19200.0);
                q_r = (ap_fixed<20, 16>)(src + p0 + p1 + p2 + p3 + pa);
            } else {
                t16_t tgt = (r == 4) ? t0 : t3;
                q_r = (ap_fixed<20, 16>)(tgt - (t16_t)cur) << 8;
            }
            ap_ufixed<17, -4> k_sc = (ap_ufixed<17, -4>)(K_STEP_S12[r] * th_timelapse);
#pragma HLS BIND_OP variable=k_sc op=mul impl=dsp
            fp_temp_state_t step_nxt = cur + ((fp_temp_state_t)(q_r * k_sc) >> 12);
            fp_temp_state_t rst_nxt  = (r == 3 || r == 5) ? tc_st : ta_st;
            fp_temp_state_t nxt      = is_rst ? rst_nxt : step_nxt;
            s_nodes[r] = nxt;

            if      (r == 0) { s_t_wnd_q88 = to_temp_q9_8_fast(nxt); tw_fb = (ap_fixed<18, 10>)nxt; }
            else if (r == 1) { q87_1 = to_temp_q8_7_fast(nxt); }
            else if (r == 2) { s_t_mag_q88 = to_temp_q9_8_fast(nxt); tm_fb = (ap_fixed<18, 10>)nxt; }
            else if (r == 3) { q87_3 = to_temp_q8_7_fast(nxt); }
            else if (r == 4) { q87_4 = to_temp_q8_7_fast(nxt); }
            else             { q87_5 = to_temp_q8_7_fast(nxt); }
        }
        s_aux_q87  = ((uint32_t)q87_3 << 16) | (uint32_t)q87_1;
        s_filt_q87 = ((uint32_t)q87_5 << 16) | (uint32_t)q87_4;

        ap_fixed<18, 10> dtw = tw_fb - ap_fixed<18, 10>(20.0);
        ap_fixed<18, 10> dtm = tm_fb - ap_fixed<18, 10>(20.0);
        ap_fixed<18, 3> frs  = ap_fixed<18, 3>(1.0) + (ap_fixed<18, 3>)(dtw * K_ALPHA_CU);
        ap_fixed<18, 3> fpsi = ap_fixed<18, 3>(1.0) + (ap_fixed<18, 3>)(dtm * K_ALPHA_PM);
        if (frs  < ap_fixed<18, 3>(0.5)) frs  = ap_fixed<18, 3>(0.5);
        if (fpsi < ap_fixed<18, 3>(0.5)) fpsi = ap_fixed<18, 3>(0.5);
        s_f_rs  = frs;
        s_f_psi = fpsi;
    }

    if (is_rst || (mode == 3u)) {
        s_pcu_acc   = 0;
        s_piron_acc = 0;
    }

    ThermalReadout out;
    out.t_mag_q88 = s_t_mag_q88;
    out.t_wnd_q88 = s_t_wnd_q88;
    out.aux_q87   = s_aux_q87;
    out.filt_q87  = s_filt_q87;
    out.f_rs      = s_f_rs;
    out.f_psi     = s_f_psi;
    return out;
}

/* Unified pipelined 4-channel 12-bit midpoint sensor sampler (~650 LUT, 2 DSP, 12 cyc parallel!) */
static void sample_midpoint_sensors(
    bool          do_sample,
    fp_curr_t     ia_t,
    fp_curr_t     ib_t,
    fp_curr_t     ic_t,
    fp_volt_t     vdc_t,
    uint32_t      fault_mask,
    int32_t       fault_i_offset,
    int32_t       fault_i_gain,
    bool          noise_en,
    ap_uint<37>  &lfsr_state,
    ap_uint<12>  &adc_ia,
    ap_uint<12>  &adc_ib,
    ap_uint<12>  &adc_ic,
    ap_uint<12>  &adc_vdc
) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=mul limit=2
    if (!do_sample) return;

    typedef ap_fixed<18, 11> adc_val_t;
    adc_val_t c0 = (adc_val_t)ia_t, c1 = (adc_val_t)ib_t, c2 = (adc_val_t)ic_t, c3 = (adc_val_t)vdc_t;

    if ((fault_mask & ODE_FAULT_I_GAIN) != 0u) {
        ap_fixed<18, 2> ig_fp;
        ap_int<18> ig18 = (ap_int<18>)fault_i_gain;
        ig_fp.range(17, 0) = (ig18 > 0) ? ig18 : ap_int<18>(ODE_Q16_16_ONE);
        c0 = (adc_val_t)(c0 * ig_fp);
    }
    if ((fault_mask & ODE_FAULT_I_OFFSET) != 0u) {
        adc_val_t io_fp;
        io_fp.range(17, 0) = (ap_int<18>)(fault_i_offset >> 9);
        c0 = c0 + io_fp;
    }

    ap_uint<12> o0 = 0u, o1 = 0u, o2 = 0u, o3 = 0u;
    ADC_CH_LOOP: for (int ch = 0; ch < 4; ++ch) {
#pragma HLS PIPELINE II=1
        bool is_vdc = (ch == 3);
        adc_val_t val = c0;
        if (noise_en) {
            ap_int<11> n = lfsr_clt_step(lfsr_state);
            ap_ufixed<17, -8> nsc = is_vdc ? K_NOISE_V_SCALE : K_NOISE_I_SCALE;
            val = val + (adc_val_t)(n * nsc);
        }
        ap_ufixed<17, 4> asc = is_vdc ? K_VDC_TO_ADC : K_I_TO_ADC;
        ap_fixed<16, 14> off = is_vdc ? ap_fixed<16, 14>(0.5) : ap_fixed<16, 14>(2048.5);
        ap_ufixed<12, 12, AP_TRN, AP_SAT> sat_c =
            (ap_ufixed<12, 12, AP_TRN, AP_SAT>)(off + (ap_fixed<16, 14>)(val * asc));
        o0 = o1; o1 = o2; o2 = o3; o3 = sat_c.range(11, 0);
        c0 = c1; c1 = c2; c2 = c3;
    }

    adc_ia  = o0;
    adc_ib  = o1;
    adc_ic  = o2;
    adc_vdc = o3;
}

/* Shared 10-word BRAM telemetry batch writer (overlaps 100% with thermal/ADC and trace DMA!) */
static void write_telem_batch(
    uint32_t telem_ro[32],
    bool     is_late,
    uint32_t v0, uint32_t v1, uint32_t v2, uint32_t v3, uint32_t v4,
    uint32_t v5, uint32_t v6, uint32_t v7, uint32_t v8, uint32_t v9
) {
#pragma HLS INLINE off
    static const ap_uint<5> ADDR_MAP[20] = {
        ODE_HIL_TR_TRUE_VDC,       ODE_HIL_TR_TRUE_ID,       ODE_HIL_TR_TRUE_IQ,
        ODE_HIL_TR_TRUE_TE,        ODE_HIL_TR_TRUE_OMEGA,    ODE_HIL_TR_TRUE_THETA_E,
        ODE_HIL_TR_TRUE_LOSS_W,    ODE_HIL_TR_P_DC_Q8,       ODE_HIL_TR_P_MECH_Q8,
        ODE_HIL_TR_TRACE_TS_HI16,
        ODE_HIL_TR_TRUE_IB,        ODE_HIL_TR_TRUE_IC,       ODE_HIL_TR_TRUE_T_MAG,
        ODE_HIL_TR_TRUE_T_WND,     ODE_HIL_TR_E_RESID_MJ_Q8, ODE_HIL_TR_E_DC_J_Q8,
        ODE_HIL_TR_P_DC_1S_Q8,     ODE_HIL_TR_P_RESID_1S_Q8, ODE_HIL_TR_THERM_AUX_Q87,
        ODE_HIL_TR_THERM_FILT_Q87
    };
#pragma HLS BIND_STORAGE variable=ADDR_MAP type=rom_1p impl=lutram

    uint32_t vals[10] = { v0, v1, v2, v3, v4, v5, v6, v7, v8, v9 };
#pragma HLS ARRAY_PARTITION variable=vals complete
    ap_uint<5> base = is_late ? ap_uint<5>(10u) : ap_uint<5>(0u);

    TELEM_WR_LOOP: for (int i = 0; i < 10; ++i) {
#pragma HLS PIPELINE II=1
        telem_ro[ADDR_MAP[base + (ap_uint<5>)i]] = vals[i];
    }
}

/* Encapsulated 128-bit Trace DMA burst writer (24-bit ring index = up to 512 MB CMA, ~400 LUT!) */
static TraceReadout emit_trace_dma(
    ap_uint<128> *trace_mem,
    bool          do_step,
    uint32_t      trace_capacity,
    uint32_t      trace_ctrl,
    uint64_t      t_entry,
    uint8_t       gate_bits_byte,
    uint8_t       fault_byte,
    int32_t       ia_q16,
    int32_t       ib_q16,
    int32_t       ic_q16,
    int32_t       vdc_q16,
    uint16_t      te_q16u,
    uint16_t      theta_est_in,
    uint16_t      carrier_cnt,
    int32_t       id_q16,
    int32_t       iq_q16,
    int32_t       te_q16,
    uint16_t      t_mag_q87,
    int16_t       nn_t_mag_in
) {
#pragma HLS INLINE off
    static ap_uint<24> s_wr_idx   = 0u;
    static ap_uint<24> s_dropped  = 0u;
    static uint8_t     s_decim_ct = 0u;

    bool        rst_ptr = (trace_ctrl & ODE_TRACE_CTRL_RESET_PTR) != 0u;
    ap_uint<24> wr      = rst_ptr ? ap_uint<24>(0u) : s_wr_idx;
    ap_uint<24> drp     = rst_ptr ? ap_uint<24>(0u) : s_dropped;
    uint8_t     dct     = rst_ptr ? (uint8_t)0u     : s_decim_ct;

    ap_uint<24> cap     = (ap_uint<24>)trace_capacity;
    bool        active  = do_step && ((trace_ctrl & ODE_TRACE_CTRL_ENABLE) != 0u) && (cap != 0u);
    bool        fire    = active && (dct == 0u);
    bool        can_wr  = fire && (((trace_ctrl & ODE_TRACE_CTRL_RING_WRAP) != 0u) || (wr < cap));

    if (can_wr) {
        ap_uint<24> slot      = wr & (cap - 1u);
        ap_uint<25> beat_base = (ap_uint<25>)slot << 1;

        ap_uint<128> beat0 = 0;
        beat0.range(31,   0) = (uint32_t)(t_entry & 0xFFFFFFFFULL);
        beat0.range(47,  32) = (uint16_t)((t_entry >> 32) & 0xFFFFULL);
        beat0.range(55,  48) = gate_bits_byte;
        beat0.range(63,  56) = fault_byte;
        beat0.range(79,  64) = (uint16_t)(int16_t)ODE_Q16_16_TO_TRACE_I(ia_q16);
        beat0.range(95,  80) = (uint16_t)(int16_t)ODE_Q16_16_TO_TRACE_I(ib_q16);
        beat0.range(111, 96) = (uint16_t)(int16_t)ODE_Q16_16_TO_TRACE_I(ic_q16);
        beat0.range(127,112) = (uint16_t)(int16_t)ODE_Q16_16_TO_TRACE_V(vdc_q16);

        ap_uint<128> beat1 = 0;
        beat1.range(15,   0) = te_q16u;
        beat1.range(31,  16) = theta_est_in;
        beat1.range(47,  32) = carrier_cnt;
        beat1.range(63,  48) = (uint16_t)(int16_t)ODE_Q16_16_TO_TRACE_I(id_q16);
        beat1.range(79,  64) = (uint16_t)(int16_t)ODE_Q16_16_TO_TRACE_I(iq_q16);
        beat1.range(95,  80) = (uint16_t)(int16_t)ODE_Q16_16_TO_TRACE_TE(te_q16);
        beat1.range(111, 96) = t_mag_q87;
        beat1.range(127,112) = (uint16_t)nn_t_mag_in;

        trace_mem[beat_base]      = beat0;
        trace_mem[beat_base + 1u] = beat1;
    }

    uint8_t decim = (uint8_t)((trace_ctrl & ODE_TRACE_CTRL_DECIM_MASK) >> ODE_TRACE_CTRL_DECIM_SHIFT);
    ap_uint<24> next_wr  = can_wr ? (ap_uint<24>)(wr + 1u) : wr;
    ap_uint<24> next_drp = (fire && !can_wr) ? (ap_uint<24>)(drp + 1u) : drp;
    uint8_t     next_dct = active ? ((dct == 0u) ? decim : (uint8_t)(dct - 1u)) : dct;

    s_wr_idx   = next_wr;
    s_dropped  = next_drp;
    s_decim_ct = next_dct;

    TraceReadout out;
    out.wr_idx  = (uint32_t)next_wr;
    out.dropped = (uint32_t)next_drp;
    return out;
}

template <typename T>
static inline int32_t to_q16_16_fast(T val) {
#pragma HLS INLINE
    ap_fixed<32, 16> q = (ap_fixed<32, 16>)val;
    return (int32_t)q.range(31, 0);
}

template <typename T>
static inline int32_t to_q23_8_fast(T val) {
#pragma HLS INLINE
    ap_fixed<32, 24> q = (ap_fixed<32, 24>)val;
    return (int32_t)q.range(31, 0);
}

static uint32_t theta_m_to_e_u32(ap_uint<36> tm_q36, ap_uint<5> p) {
#pragma HLS INLINE off
    ap_uint<32> tm32 = (ap_uint<32>)(tm_q36 >> 4);
    return (uint32_t)(tm32 * (ap_uint<32>)p);
}

} /* namespace */

/* ============================================================================
 * Top-Level Synthesizable Vitis HLS IP: ode_hil_plant
 * ============================================================================ */
void ode_hil_plant(
    ap_uint<128>        *trace_mem,
    uint32_t             trace_capacity,
    uint32_t             trace_ctrl,
    uint32_t            *trace_wr_idx,
    uint32_t            *trace_dropped,

    uint32_t             cfg_ctrl[16],
    uint32_t             cfg_motor[16],
    uint32_t             fault_cfg[8],
    uint32_t             stat_ro[8],
    uint32_t             telem_ro[32],
    uint32_t             ext_cfg[4],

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
) {
    /* -------------------- AXI4-Master Trace DMA (128-bit, 2-beat burst) -------------------- */
#pragma HLS INTERFACE m_axi port=trace_mem offset=slave bundle=trace depth=2048 max_write_burst_length=2 num_write_outstanding=1 latency=1

    /* -------------------- AXI4-Lite Control & Telemetry (100% Bit-Exact ode_regs.h!) -------------------- */
#pragma HLS INTERFACE s_axilite port=return                                   bundle=control
#pragma HLS INTERFACE s_axilite port=trace_mem        offset=0x0010           bundle=control
#pragma HLS INTERFACE s_axilite port=trace_capacity   offset=0x001C           bundle=control
#pragma HLS INTERFACE s_axilite port=trace_ctrl       offset=0x0024           bundle=control
#pragma HLS INTERFACE s_axilite port=trace_wr_idx     offset=0x002C           bundle=control
#pragma HLS INTERFACE s_axilite port=trace_dropped    offset=0x0034           bundle=control

#pragma HLS INTERFACE s_axilite port=cfg_ctrl         offset=0x0040           bundle=control storage_impl=bram
#pragma HLS INTERFACE s_axilite port=cfg_motor        offset=0x0080           bundle=control storage_impl=bram
#pragma HLS INTERFACE s_axilite port=fault_cfg        offset=0x00C0           bundle=control storage_impl=bram
#pragma HLS INTERFACE s_axilite port=stat_ro          offset=0x00E0           bundle=control storage_impl=bram
#pragma HLS INTERFACE s_axilite port=telem_ro         offset=0x0100           bundle=control storage_impl=bram
#pragma HLS INTERFACE s_axilite port=ext_cfg          offset=0x0180           bundle=control storage_impl=bram

    /* -------------------- Direct Synchronous PL Wires -------------------- */
#pragma HLS INTERFACE ap_none port=time64_in
#pragma HLS INTERFACE ap_none port=pwm_duty_a_in
#pragma HLS INTERFACE ap_none port=pwm_duty_b_in
#pragma HLS INTERFACE ap_none port=pwm_duty_c_in
#pragma HLS INTERFACE ap_none port=pwm_gate_en_in
#pragma HLS INTERFACE ap_none port=nn_t_mag_in
#pragma HLS INTERFACE ap_none port=theta_est_in

#pragma HLS INTERFACE ap_none port=pwm_irq_out
#pragma HLS INTERFACE ap_none port=pwm_reload_out
#pragma HLS INTERFACE ap_none port=ocp_trip_out
#pragma HLS INTERFACE ap_none port=hil_miss_out
#pragma HLS INTERFACE ap_none port=hil_running_out
#pragma HLS INTERFACE ap_none port=adc_ia_out
#pragma HLS INTERFACE ap_none port=adc_ib_out
#pragma HLS INTERFACE ap_none port=adc_ic_out
#pragma HLS INTERFACE ap_none port=adc_vdc_out
#pragma HLS INTERFACE ap_none port=enc_theta_m_out
#pragma HLS INTERFACE ap_none port=enc_theta_e_out
#pragma HLS INTERFACE ap_none port=enc_index_out
#pragma HLS INTERFACE ap_none port=enc_omega_out
#pragma HLS INTERFACE ap_none port=pwm_carrier_out
#pragma HLS INTERFACE ap_none port=pwm_period_out
#pragma HLS INTERFACE ap_vld  port=hil_step_cycles_out
#pragma HLS INTERFACE ap_vld  port=hil_step_done_out

    /* -------------------- ROM Storage & Single-Instance Function Sharing -------------------- */
#pragma HLS BIND_STORAGE variable=ODE_SIN_Q22_LUT    type=rom_2p impl=bram
#pragma HLS BIND_STORAGE variable=ODE_POW09_Q12_LUT  type=rom_1p impl=bram
#pragma HLS BIND_STORAGE variable=ODE_PCT_INV_Q14    type=rom_1p impl=lutram
#pragma HLS BIND_STORAGE variable=ODE_SAT_PACKED_Q15 type=rom_1p impl=lutram

#pragma HLS ALLOCATION function instances=eval_ode_rhs            limit=1
#pragma HLS ALLOCATION function instances=sincos_lut              limit=1
#pragma HLS ALLOCATION function instances=dq_to_abc               limit=1
#pragma HLS ALLOCATION function instances=theta_m_to_e_u32        limit=1
#pragma HLS ALLOCATION function instances=is_overcurrent          limit=1
#pragma HLS ALLOCATION function instances=schedule_pwm_3ph        limit=1
#pragma HLS ALLOCATION function instances=lookup_sat_once         limit=1
#pragma HLS ALLOCATION function instances=apply_param_mismatch    limit=1
#pragma HLS ALLOCATION function instances=latch_motor_params      limit=1
#pragma HLS ALLOCATION function instances=calc_stored_energy_uj   limit=1
#pragma HLS ALLOCATION function instances=manage_energy_balance   limit=1
#pragma HLS ALLOCATION function instances=manage_thermal_4node    limit=1
#pragma HLS ALLOCATION function instances=sample_midpoint_sensors limit=1
#pragma HLS ALLOCATION function instances=write_telem_batch       limit=1
#pragma HLS ALLOCATION function instances=emit_trace_dma          limit=1

    /* -------------------- Persistent Plant State Registers -------------------- */
    static fp_curr_state_t  s_id = 0;
    static fp_curr_state_t  s_iq = 0;
    static fp_omega_state_t s_omega_m = 0;
    static ap_uint<36>      s_theta_m_q36 = 0;
    static uint16_t         s_last_te_q16u = 0u;

    static uint32_t    s_step_count   = 0u;
    static ap_uint<6>  s_step_in_pwm  = 0u;
    static bool        s_ocp_latched  = false;
    static ap_uint<37> s_lfsr_state   = ap_uint<37>(0x1A539C6B5ULL);
    static uint16_t    s_last_elapsed = 0u;
    static uint16_t    s_last_carrier = 0u;
    static uint64_t    s_next_tick_cyc = 0ULL;
    static bool        s_paced_armed   = false;

    static ap_uint<12> s_adc_ia      = 2048u;
    static ap_uint<12> s_adc_ib      = 2048u;
    static ap_uint<12> s_adc_ic      = 2048u;
    static ap_uint<12> s_adc_vdc     = 2730u;
    static ap_uint<12> s_enc_theta_m = 0u;
    static ap_uint<12> s_enc_theta_e = 0u;
    static bool        s_enc_index   = true;
    static int32_t     s_enc_omega   = 0;

    static fp_curr_t   s_last_ia = 0, s_last_ib = 0, s_last_ic = 0;
    static fp_volt_t   s_last_vdc = fp_volt_t(400.0);
    static fp_torque_t s_last_te = 0;
    static fp_power_t  s_last_p_dc = 0, s_last_p_mech = 0, s_last_p_loss = 0;

    /* Latched motor nameplate parameters (power-on initialized to P1; refreshed on RESET_STATE) */
    static fp_res_t          s_rs_20c        = fp_res_t(0.010);
    static fp_ind_t          s_ld_nom        = fp_ind_t(0.0002);
    static fp_ind_t          s_lq_nom        = fp_ind_t(0.0005);
    static fp_flux_t         s_psi_20c       = fp_flux_t(0.070);
    static fp_res_t          s_b_nms         = fp_res_t(0.0005);
    static ap_ufixed<17, 1>  s_j_kgm2        = ap_ufixed<17, 1>(0.025);
    static fp_invl_dt_t      s_inv_ld_dt_1us = fp_invl_dt_t(0.005);
    static fp_invl_dt_t      s_inv_lq_dt_1us = fp_invl_dt_t(0.002);
    static fp_invj_dt_t      s_inv_j_dt_1us  = fp_invj_dt_t(0.00004);
    static ap_uint<5>        s_eff_p         = ap_uint<5>(4u);
    static ap_ufixed<17, 0>  s_kh_scale      = K_KH_SCALE_P4;
    static ap_ufixed<17, -9> s_ke_scale      = K_KE_SCALE_P4;
    static uint16_t          s_eff_step_cyc  = ODE_HIL_DEFAULT_STEP_CYCLES;
    static uint16_t          s_eff_pwm_p     = ODE_PWM_DEFAULT_PERIOD_CYCLES;
    static ap_fixed<18, 3>   s_f_rs_cache    = ap_fixed<18, 3>(1.0);
    static ap_fixed<18, 3>   s_f_psi_cache   = ap_fixed<18, 3>(1.0);

#pragma HLS RESET variable=s_id
#pragma HLS RESET variable=s_iq
#pragma HLS RESET variable=s_omega_m
#pragma HLS RESET variable=s_theta_m_q36
#pragma HLS RESET variable=s_last_te_q16u
#pragma HLS RESET variable=s_step_count
#pragma HLS RESET variable=s_step_in_pwm
#pragma HLS RESET variable=s_ocp_latched
#pragma HLS RESET variable=s_lfsr_state
#pragma HLS RESET variable=s_rs_20c
#pragma HLS RESET variable=s_ld_nom
#pragma HLS RESET variable=s_lq_nom
#pragma HLS RESET variable=s_psi_20c
#pragma HLS RESET variable=s_b_nms
#pragma HLS RESET variable=s_j_kgm2
#pragma HLS RESET variable=s_inv_ld_dt_1us
#pragma HLS RESET variable=s_inv_lq_dt_1us
#pragma HLS RESET variable=s_inv_j_dt_1us
#pragma HLS RESET variable=s_eff_p
#pragma HLS RESET variable=s_kh_scale
#pragma HLS RESET variable=s_ke_scale
#pragma HLS RESET variable=s_eff_step_cyc
#pragma HLS RESET variable=s_eff_pwm_p
#pragma HLS RESET variable=s_f_rs_cache
#pragma HLS RESET variable=s_f_psi_cache
#pragma HLS RESET variable=s_next_tick_cyc
#pragma HLS RESET variable=s_paced_armed
#pragma HLS RESET variable=s_last_carrier

    const uint64_t t_entry = *time64_in;

    /* -------------------- Parallel BRAM Config Reads (4 cycles across 4 BRAMs!) -------------------- */
    const uint32_t ctrl            = cfg_ctrl[ODE_HIL_CC_CTRL];
    const uint32_t deadtime_cyc    = cfg_ctrl[ODE_HIL_CC_DEADTIME_CYC];
    const int32_t  ocp_limit       = (int32_t)cfg_ctrl[ODE_HIL_CC_OCP_LIMIT];
    const int32_t  vdc_nom         = (int32_t)cfg_ctrl[ODE_HIL_CC_VDC_NOM];

    const int32_t  load_torque     = (int32_t)cfg_motor[ODE_HIL_CM_LOAD_TORQUE];
    const int32_t  amb_temp        = (int32_t)cfg_motor[ODE_HIL_CM_AMB_TEMP];
    const uint32_t fault_mask      = cfg_motor[ODE_HIL_CM_FAULT_MASK];

    const int32_t  fault_i_offset  = (int32_t)fault_cfg[ODE_HIL_FC_I_OFFSET];
    const int32_t  fault_i_gain    = (int32_t)fault_cfg[ODE_HIL_FC_I_GAIN];
    const int32_t  fault_vdc_scale = (int32_t)fault_cfg[ODE_HIL_FC_VDC_SCALE];
    const uint32_t fault_param_pct = fault_cfg[ODE_HIL_FC_PARAM_PCT];

    const uint32_t cfg_ext         = ext_cfg[ODE_HIL_EXT_CFG_FLAGS];
    const int32_t  init_omega_r    = (int32_t)ext_cfg[ODE_HIL_EXT_CFG_INIT_OMEGA];

    const bool run_en       = (ctrl & ODE_HIL_CTRL_RUN) != 0u;
    const bool reset_state  = (ctrl & ODE_HIL_CTRL_RESET_STATE) != 0u;
    const bool ocp_reset_rq = (ctrl & ODE_HIL_CTRL_OCP_RESET) != 0u;
    const bool deadtime_en  = (ctrl & ODE_HIL_CTRL_DEADTIME_EN) != 0u;
    const bool sat_en       = (ctrl & ODE_HIL_CTRL_SAT_EN) != 0u;
    const bool thermal_en   = (ctrl & ODE_HIL_CTRL_THERMAL_EN) != 0u;
    const bool noise_en     = (ctrl & ODE_HIL_CTRL_NOISE_EN) != 0u;

    const bool ideal_mode   = ((cfg_ext & ODE_HIL_EXT_IDEAL_INVERTER) != 0u) || (!deadtime_en);
    const bool hold_speed   = (cfg_ext & ODE_HIL_EXT_HOLD_SPEED) != 0u;
    const bool enc_no_quant = (cfg_ext & ODE_HIL_EXT_ENC_QUANT_OFF) != 0u;
    const bool energy_rst   = (cfg_ext & ODE_HIL_EXT_ENERGY_RESET) != 0u;
    const bool load_init    = (cfg_ext & ODE_HIL_EXT_LOAD_INIT) != 0u;
    const bool paced_rt     = (cfg_ext & ODE_HIL_EXT_PACED_RT) != 0u;

    /* Crystal-locked 1.000 us / 20.000 kHz hardware real-time pacer (SIM-04, NFR-01).
     * When ODE_HIL_EXT_PACED_RT=1 and AP_AUTO_RESTART=1, steps fire every 142/143 PL cycles
     * (7*142 + 43*143 = 7143 cycles = 50.001 us = 20.000 kHz) without drifting. */
    bool sched_miss = false;
    if (reset_state || !run_en || !paced_rt) {
        s_paced_armed = false;
    } else {
        if (!s_paced_armed) {
            s_next_tick_cyc = t_entry;
            s_paced_armed   = true;
        }
        int64_t dt_due = (int64_t)(t_entry - s_next_tick_cyc);
        if (dt_due < 0) {
            *pwm_irq_out         = false;
            *pwm_reload_out      = false;
            *ocp_trip_out        = s_ocp_latched;
            *hil_miss_out        = false;
            *hil_running_out     = true;
            *adc_ia_out          = s_adc_ia;
            *adc_ib_out          = s_adc_ib;
            *adc_ic_out          = s_adc_ic;
            *adc_vdc_out         = s_adc_vdc;
            *enc_theta_m_out     = s_enc_theta_m;
            *enc_theta_e_out     = s_enc_theta_e;
            *enc_index_out       = s_enc_index;
            *enc_omega_out       = s_enc_omega;
            *pwm_carrier_out     = s_last_carrier;
            *pwm_period_out      = s_eff_pwm_p;
            *hil_step_cycles_out = (uint32_t)s_last_elapsed;
            *hil_step_done_out   = false;
            return;
        }
        uint16_t step_adv = (s_eff_step_cyc == 143u && s_step_in_pwm < 7u)
                          ? (uint16_t)142u : s_eff_step_cyc;
        if (dt_due >= (int64_t)step_adv) {
            sched_miss      = true;
            s_next_tick_cyc = t_entry + (uint64_t)step_adv;
        } else {
            s_next_tick_cyc = s_next_tick_cyc + (uint64_t)step_adv;
        }
    }

    ap_uint<7> th_tl = (ap_uint<7>)(cfg_ext & ODE_HIL_EXT_TIMELAPSE_MASK);
    if (th_tl == 0u)   th_tl = 1u;
    if (th_tl > 100u)  th_tl = 100u;

    ap_uint<10> dt_raw     = (ap_uint<10>)deadtime_cyc;
    ap_uint<9>  eff_dt_cyc = (dt_raw > 286u) ? ap_uint<9>(286u) : (ap_uint<9>)dt_raw;

    bool vdc_pos = ((int16_t)(vdc_nom   >> 16) > 0);
    bool ocp_pos = ((int16_t)(ocp_limit >> 16) > 0);
    fp_volt_t   vdc_eff; vdc_eff.range(17, 0) = (ap_int<18>)(vdc_pos ? (vdc_nom   >> 9) : (400 << 7));
    fp_curr_t   i_ocp;   i_ocp.range(17, 0)   = (ap_int<18>)(ocp_pos ? (ocp_limit >> 8) : (400 << 8));
    fp_torque_t tl_fp;   tl_fp.range(17, 0)   = (ap_int<18>)(load_torque >> 8);

    ap_fixed<18, 10> ta_fp;
    if ((amb_temp & 0xFFFF) == 0) {
        ta_fp = ap_fixed<18, 10>(25.0);
    } else {
        ta_fp.range(17, 0) = (ap_int<18>)amb_temp;
    }

    if ((fault_mask & ODE_FAULT_VDC_SAG) != 0u) {
        ap_fixed<18, 2> vsc_fp;
        ap_int<18> vsc18 = (ap_int<18>)fault_vdc_scale;
        vsc_fp.range(17, 0) = (vsc18 > 0) ? vsc18 : ap_int<18>(0x0000C000);
        vdc_eff = (fp_volt_t)(vdc_eff * vsc_fp);
        if (vdc_eff < K_VDC_MIN) vdc_eff = K_VDC_MIN;
    }

    bool        pwm_irq_pulse    = false;
    bool        pwm_reload_pulse = false;
    bool        ocp_pre          = is_overcurrent((ocp_c_t)s_last_ia, (ocp_c_t)s_last_ib, (ocp_c_t)s_last_ic, (ocp_c_t)i_ocp);
    bool        ocp_live         = false;
    uint8_t     gate_bits_byte   = 0u;
    uint16_t    carrier_cnt      = 0u;

    bool        do_post_abc = false;
    bool        do_mid_adc  = false;
    bool        eb_do_step  = (!reset_state) && run_en;
    ap_uint<2>  th_mode     = reset_state ? ap_uint<2>(1u) : ap_uint<2>(0u);
    fp_trig_t   c_post      = fp_trig_t(1.0);
    fp_trig_t   s_post      = fp_trig_t(0.0);
    fp_ind_t    ld_post     = s_ld_nom;
    fp_ind_t    lq_post     = s_lq_nom;
    fp_power_t  p_sh_step   = 0;
    fp_power_t  p_cu_step   = 0;
    fp_power_t  p_iron_step = 0;

    /* ==================== BRANCH 1: STATE RESET & PARAMETER CALIBRATION ==================== */
    if (reset_state) {
        LatchedMotorParams mp = latch_motor_params(cfg_ctrl, cfg_motor);
        s_rs_20c        = mp.rs_20c;
        s_ld_nom        = mp.ld_nom;
        s_lq_nom        = mp.lq_nom;
        s_psi_20c       = mp.psi_20c;
        s_b_nms         = mp.b_nms;
        s_j_kgm2        = mp.j_kgm2;
        s_inv_ld_dt_1us = mp.inv_ld_dt;
        s_inv_lq_dt_1us = mp.inv_lq_dt;
        s_inv_j_dt_1us  = mp.inv_j_dt;
        s_eff_p         = mp.eff_p;
        s_kh_scale      = mp.kh_scale;
        s_ke_scale      = mp.ke_scale;
        s_eff_step_cyc  = mp.eff_step_cyc;
        s_eff_pwm_p     = mp.eff_pwm_p;

        if (load_init) {
            uint32_t init_id_iq   = ext_cfg[ODE_HIL_EXT_CFG_INIT_ID_IQ];
            uint32_t init_theta_m = ext_cfg[ODE_HIL_EXT_CFG_INIT_THETA_M];
            ap_fixed<32, 16> iw;
            ap_fixed<16, 10> iid, iiq;
            iw.range(31, 0)  = init_omega_r;
            iid.range(15, 0) = (ap_int<16>)(init_id_iq & 0xFFFFu);
            iiq.range(15, 0) = (ap_int<16>)((init_id_iq >> 16) & 0xFFFFu);
            s_omega_m     = (fp_omega_state_t)iw;
            s_id          = (fp_curr_state_t)iid;
            s_iq          = (fp_curr_state_t)iiq;
            s_theta_m_q36 = ((ap_uint<36>)init_theta_m) << 4;
        } else {
            s_id = 0; s_iq = 0; s_omega_m = 0; s_theta_m_q36 = 0u;
        }

        s_step_count = 0u; s_step_in_pwm = 0u;
        s_ocp_latched = false;
        s_lfsr_state  = ap_uint<37>(0x1A539C6B5ULL);

        uint32_t te_u32 = theta_m_to_e_u32(s_theta_m_q36, mp.eff_p);
        s_last_te_q16u = (uint16_t)(te_u32 >> 16);
        sincos_lut(te_u32, c_post, s_post);

        s_last_vdc = vdc_eff; s_last_te = 0;
        s_last_p_dc = 0; s_last_p_mech = 0; s_last_p_loss = 0;

        s_adc_ia = 2048u; s_adc_ib = 2048u; s_adc_ic = 2048u; s_adc_vdc = 2730u;
        s_enc_theta_m = (ap_uint<12>)(s_theta_m_q36 >> 24);
        s_enc_theta_e = enc_no_quant ? (ap_uint<12>)(te_u32 >> 20)
                                     : (ap_uint<12>)((s_enc_theta_m * mp.eff_p) & 0xFFFu);
        s_enc_index   = (s_enc_theta_m < 4u);
        s_enc_omega   = to_q16_16_fast(s_omega_m);

        do_post_abc = true;
        ld_post     = mp.ld_nom;
        lq_post     = mp.lq_nom;

    /* ==================== BRANCH 2: REAL-TIME 1.0 us PHYSICS STEP ==================== */
    } else if (run_en) {
        ocp_live = ocp_pre;
        if (ocp_live) {
            s_ocp_latched = true;
        } else if (ocp_reset_rq) {
            s_ocp_latched = false;
        }
        bool gates_off = s_ocp_latched || (!pwm_gate_en_in);
        bool pm_en     = (fault_mask & ODE_FAULT_PARAM_MISMATCH) != 0u;

        /* SINGLE BASIC BLOCK PARALLEL FRONT-END (~11 cycles total!):
         *   sincos_lut(te0) || lookup_sat_once || apply_param_mismatch || schedule_pwm_3ph */
        uint32_t te0_u32 = theta_m_to_e_u32(s_theta_m_q36, s_eff_p);
        fp_trig_t c_s1, s_s1;
        sincos_lut(te0_u32, c_s1, s_s1);

        SatRatios sr = lookup_sat_once(sat_en, (ap_int<10>)s_id.range(25, 16), (ap_int<10>)s_iq.range(25, 16));

        fp_res_t     rs_20c_run = s_rs_20c;
        fp_ind_t     ld_run     = s_ld_nom;
        fp_ind_t     lq_run     = s_lq_nom;
        fp_flux_t    psi_20c_r  = s_psi_20c;
        fp_invl_dt_t inv_ld_run = s_inv_ld_dt_1us;
        fp_invl_dt_t inv_lq_run = s_inv_lq_dt_1us;
        apply_param_mismatch(pm_en, fault_param_pct, rs_20c_run, ld_run, lq_run,
                             psi_20c_r, inv_ld_run, inv_lq_run);

        const ap_uint<16> tau0_ns = (ap_uint<16>)((ap_uint<16>)s_step_in_pwm * 1000u);
        const ap_uint<16> td_ns   = (ap_uint<16>)(((ap_uint<16>)eff_dt_cyc << 3) - (ap_uint<16>)eff_dt_cyc);
        PwmLegFrac fracs[3];
#pragma HLS ARRAY_PARTITION variable=fracs complete
        schedule_pwm_3ph(pwm_duty_a_in, pwm_duty_b_in, pwm_duty_c_in,
                         tau0_ns, td_ns, gates_off, ideal_mode, fracs);

        ap_fixed<32, 16> iw_live;
        iw_live.range(31, 0) = init_omega_r;
        fp_omega_state_t wm0 = (hold_speed && load_init) ? (fp_omega_state_t)iw_live : s_omega_m;

        fp_res_t  rs_eff  = thermal_en ? (fp_res_t)(rs_20c_run * s_f_rs_cache)  : rs_20c_run;
        fp_flux_t psi_eff = thermal_en ? (fp_flux_t)(psi_20c_r * s_f_psi_cache) : psi_20c_r;

        ap_fixed<11, 10>  id11 = (ap_fixed<11, 10>)s_id;
        ap_fixed<11, 10>  iq11 = (ap_fixed<11, 10>)s_iq;
        ap_fixed<12, 12>  wm12 = (ap_fixed<12, 12>)wm0;
        ap_ufixed<10, 9>  aid_c = (id11 >= 0) ? (ap_ufixed<10, 9>)id11 : (ap_ufixed<10, 9>)(-id11);
        ap_ufixed<10, 9>  aiq_c = (iq11 >= 0) ? (ap_ufixed<10, 9>)iq11 : (ap_ufixed<10, 9>)(-iq11);
        ap_ufixed<11, 11> awm_c = (wm12 >= 0) ? (ap_ufixed<11, 11>)wm12 : (ap_ufixed<11, 11>)(-wm12);
        ap_ufixed<10, 9>  i_thr = (ap_ufixed<10, 9>)(vdc_eff >> 7);
        if (i_thr < ap_ufixed<10, 9>(0.5)) i_thr = ap_ufixed<10, 9>(0.5);
        ap_ufixed<11, 11> v_emf = (ap_ufixed<11, 11>)((ap_ufixed<15, 15>)(awm_c * s_eff_p) * psi_eff);
        ap_ufixed<11, 11> v_lim = (ap_ufixed<11, 11>)(vdc_eff >> 1) + (ap_ufixed<11, 11>)(vdc_eff >> 4);
        bool diode_blocked = gates_off && ((ap_ufixed<11, 10>(aid_c) + ap_ufixed<11, 10>(aiq_c)) < i_thr)
                                       && (v_emf < v_lim);

        fp_curr_state_t id0 = diode_blocked ? fp_curr_state_t(0) : s_id;
        fp_curr_state_t iq0 = diode_blocked ? fp_curr_state_t(0) : s_iq;
        ap_uint<36>     tm0 = s_theta_m_q36;

        fp_ind_t     ld_eff     = sat_en ? (fp_ind_t)(ld_run * sr.rd)         : ld_run;
        fp_ind_t     lq_eff     = sat_en ? (fp_ind_t)(lq_run * sr.rq)         : lq_run;
        fp_invl_dt_t inv_ld_eff = sat_en ? (fp_invl_dt_t)(inv_ld_run * sr.ird) : inv_ld_run;
        fp_invl_dt_t inv_lq_eff = sat_en ? (fp_invl_dt_t)(inv_lq_run * sr.irq) : inv_lq_run;

        gate_bits_byte =
            (fracs[0].gate_hi ? 0x01u : 0u) | (fracs[0].gate_lo ? 0x02u : 0u) |
            (fracs[1].gate_hi ? 0x04u : 0u) | (fracs[1].gate_lo ? 0x08u : 0u) |
            (fracs[2].gate_hi ? 0x10u : 0u) | (fracs[2].gate_lo ? 0x20u : 0u) |
            (pwm_gate_en_in   ? 0x40u : 0u) | (s_ocp_latched    ? 0x80u : 0u);

        ap_uint<6> tri_step = (s_step_in_pwm < 25u) ? s_step_in_pwm : (ap_uint<6>)(50u - s_step_in_pwm);
        ap_uint<14> c_prod  = (ap_uint<14>)tri_step * ap_uint<14>(143u);
#pragma HLS BIND_OP variable=c_prod op=mul impl=dsp
        carrier_cnt = (uint16_t)c_prod;
        if (carrier_cnt > (uint16_t)(s_eff_pwm_p >> 1)) carrier_cnt = (uint16_t)(s_eff_pwm_p >> 1);

        OdeParams par;
        par.rs_ohm = rs_eff; par.ld_eff = ld_eff; par.lq_eff = lq_eff;
        par.inv_ld_eff = inv_ld_eff; par.inv_lq_eff = inv_lq_eff;
        par.psi_pm = psi_eff; par.inv_j_dt = s_inv_j_dt_1us;
        par.b_nms = s_b_nms; par.vdc = vdc_eff; par.t_load_cmd = tl_fp;
        par.pole_pairs = s_eff_p; par.kh_scale = s_kh_scale; par.ke_scale = s_ke_scale;
        par.ideal_mode = ideal_mode; par.hold_speed = hold_speed; par.diode_blocked = diode_blocked;
        par.open_u[0] = (fault_mask & ODE_FAULT_OPEN_SW_A) != 0u;
        par.open_u[1] = (fault_mask & ODE_FAULT_OPEN_SW_B) != 0u;
        par.open_u[2] = (fault_mask & ODE_FAULT_OPEN_SW_C) != 0u;
        par.open_l[0] = (cfg_ext & (1u << (ODE_HIL_EXT_OPEN_SW_LO_SHIFT + 0u))) != 0u;
        par.open_l[1] = (cfg_ext & (1u << (ODE_HIL_EXT_OPEN_SW_LO_SHIFT + 1u))) != 0u;
        par.open_l[2] = (cfg_ext & (1u << (ODE_HIL_EXT_OPEN_SW_LO_SHIFT + 2u))) != 0u;

        /* -------------------- Unrolled 2-Stage Heun (RK2) Integration (2 x 12 cyc!) -------------------- */
        fp_curr_t  id0_18 = (fp_curr_t)id0;
        fp_curr_t  iq0_18 = (fp_curr_t)iq0;
        fp_omega_t wm0_18 = (fp_omega_t)wm0;
        OdeRhsOut k1 = eval_ode_rhs(id0_18, iq0_18, wm0_18, c_s1, s_s1, par, fracs);

        fp_curr_t   id_p = id0_18 + (fp_curr_t)k1.did_step;
        fp_curr_t   iq_p = iq0_18 + (fp_curr_t)k1.diq_step;
        fp_omega_t  wm_p = wm0_18 + (fp_omega_t)k1.dwm_step;
        ap_uint<36> tm_p = (ap_uint<36>)((ap_int<37>)tm0 + (ap_int<37>)k1.dtm_turns_q36);

        uint32_t tep_u32 = theta_m_to_e_u32(tm_p, s_eff_p);
        fp_trig_t c_s2, s_s2;
        sincos_lut(tep_u32, c_s2, s_s2);

        OdeRhsOut k2 = eval_ode_rhs(id_p, iq_p, wm_p, c_s2, s_s2, par, fracs);

        s_id           = id0 + (fp_curr_state_t)(((fp_curr_state_t)k1.did_step + (fp_curr_state_t)k2.did_step) >> 1);
        s_iq           = iq0 + (fp_curr_state_t)(((fp_curr_state_t)k1.diq_step + (fp_curr_state_t)k2.diq_step) >> 1);
        s_omega_m      = wm0 + (fp_omega_state_t)(((fp_omega_state_t)k1.dwm_step + (fp_omega_state_t)k2.dwm_step) >> 1);
        ap_int<29> dtm_avg = ((ap_int<29>)k1.dtm_turns_q36 + (ap_int<29>)k2.dtm_turns_q36) >> 1;
        s_theta_m_q36  = (ap_uint<36>)((ap_int<37>)tm0 + (ap_int<37>)dtm_avg);
        s_last_te_q16u = (uint16_t)(tep_u32 >> 16);

        s_last_p_dc   = (k1.p_dc   + k2.p_dc)   >> 1;
        s_last_p_loss = (k1.p_loss + k2.p_loss) >> 1;
        s_last_p_mech = k2.p_mech;
        s_last_vdc    = vdc_eff;
        s_last_te     = (k1.te + k2.te) >> 1;

        p_sh_step   = (k1.p_shaft + k2.p_shaft) >> 1;
        p_cu_step   = k2.p_cu;
        p_iron_step = k2.p_iron;

        s_step_count++;
        ap_uint<6> next_in_pwm = s_step_in_pwm + 1u;
        bool is_mid  = (next_in_pwm == 25u);
        bool is_wrap = (next_in_pwm >= 50u);
        s_step_in_pwm    = is_wrap ? ap_uint<6>(0u) : next_in_pwm;
        pwm_irq_pulse    = is_mid;
        pwm_reload_pulse = is_wrap;

        if (is_mid && ((fault_mask & ODE_FAULT_ENC_LOSS) == 0u)) {
            ap_uint<12> tm12 = (ap_uint<12>)(s_theta_m_q36 >> 24);
            s_enc_theta_m = tm12;
            s_enc_theta_e = enc_no_quant
                          ? (ap_uint<12>)(tep_u32 >> 20)
                          : (ap_uint<12>)((tm12 * s_eff_p) & 0xFFFu);
            s_enc_index = (tm12 < 4u);
            s_enc_omega = to_q16_16_fast(s_omega_m);
        }

        do_post_abc = true;
        do_mid_adc  = is_mid;
        th_mode     = is_wrap ? ap_uint<2>(3u) : ap_uint<2>(2u);
        c_post      = c_s2;
        s_post      = s_s2;
        ld_post     = ld_eff;
        lq_post     = lq_eff;
    } else {
        ocp_live = ocp_pre;
        if (ocp_reset_rq && !ocp_live) s_ocp_latched = false;
    }

    /* ==================== UNIFIED 2-WAVE PARALLEL POST-STEP (~28 cyc total!) ====================
     * Wave 1 (~15 cyc): manage_thermal_4node (15) || write_telem_batch(early, 13)
     *                   || manage_energy_balance (11) || dq_to_abc (1)
     * Wave 2 (~13 cyc): sample_midpoint_sensors (11) || emit_trace_dma (8) || write_telem_batch(late, 13) */
    int32_t  vdc_q16   = to_q16_16_fast(s_last_vdc);
    int32_t  id_q16    = to_q16_16_fast(s_id);
    int32_t  iq_q16    = to_q16_16_fast(s_iq);
    int32_t  te_q16    = to_q16_16_fast(s_last_te);
    int32_t  omega_q16 = to_q16_16_fast(s_omega_m);
    int32_t  loss_q16  = to_q16_16_fast(s_last_p_loss);
    uint16_t te_q16u   = s_last_te_q16u;

    write_telem_batch(
        telem_ro, false,
        (uint32_t)vdc_q16, (uint32_t)id_q16, (uint32_t)iq_q16,
        (uint32_t)te_q16,  (uint32_t)omega_q16, (uint32_t)te_q16u,
        (uint32_t)loss_q16,
        (uint32_t)to_q23_8_fast(s_last_p_dc),
        (uint32_t)to_q23_8_fast(s_last_p_mech),
        (uint32_t)((t_entry >> 48) & 0xFFFFULL));

    ThermalReadout th_out = manage_thermal_4node(th_mode, thermal_en, p_cu_step, p_iron_step, ta_fp, th_tl);
    s_f_rs_cache  = th_out.f_rs;
    s_f_psi_cache = th_out.f_psi;

    EnergyReadout eb_out = manage_energy_balance(
        reset_state, eb_do_step, energy_rst,
        (fp_curr_t)s_id, (fp_curr_t)s_iq, (fp_omega_t)s_omega_m,
        ld_post, lq_post, s_j_kgm2,
        s_last_p_dc, s_last_p_loss, p_sh_step);

    fp_curr_t ia_n, ib_n, ic_n;
    dq_to_abc((fp_curr_t)s_id, (fp_curr_t)s_iq, c_post, s_post, ia_n, ib_n, ic_n);

    fp_curr_t ia_cur = do_post_abc ? ia_n : s_last_ia;
    fp_curr_t ib_cur = do_post_abc ? ib_n : s_last_ib;
    fp_curr_t ic_cur = do_post_abc ? ic_n : s_last_ic;
    s_last_ia = ia_cur;
    s_last_ib = ib_cur;
    s_last_ic = ic_cur;

    bool ocp_post  = eb_do_step && is_overcurrent((ocp_c_t)ia_cur, (ocp_c_t)ib_cur, (ocp_c_t)ic_cur, (ocp_c_t)i_ocp);
    s_ocp_latched  = ocp_post ? true : s_ocp_latched;
    ocp_live       = ocp_live || ocp_post;
    gate_bits_byte = ocp_post ? (uint8_t)(gate_bits_byte | 0x80u) : gate_bits_byte;

    int32_t ia_q16 = to_q16_16_fast(ia_cur);
    int32_t ib_q16 = to_q16_16_fast(ib_cur);
    int32_t ic_q16 = to_q16_16_fast(ic_cur);

    stat_ro[ODE_HIL_SR_STEP_COUNT] = s_step_count;
    stat_ro[ODE_HIL_SR_TRUE_IA]    = (uint32_t)ia_q16;

    sample_midpoint_sensors(
        do_mid_adc, ia_cur, ib_cur, ic_cur, vdc_eff, fault_mask, fault_i_offset,
        fault_i_gain, noise_en, s_lfsr_state, s_adc_ia, s_adc_ib, s_adc_ic, s_adc_vdc);

    uint16_t t_mag_q87 = (uint16_t)th_out.t_mag_q88.range(16, 1);
    TraceReadout tr_out = emit_trace_dma(
        trace_mem, eb_do_step, trace_capacity, trace_ctrl, t_entry,
        gate_bits_byte, (uint8_t)(fault_mask & 0xFFu),
        ia_q16, ib_q16, ic_q16, vdc_q16, te_q16u, theta_est_in, carrier_cnt,
        id_q16, iq_q16, te_q16, t_mag_q87, nn_t_mag_in);

    write_telem_batch(
        telem_ro, true,
        (uint32_t)ib_q16, (uint32_t)ic_q16,
        (uint32_t)(int32_t)th_out.t_mag_q88, (uint32_t)(int32_t)th_out.t_wnd_q88,
        (uint32_t)eb_out.e_resid_mj_q8, (uint32_t)eb_out.e_dc_j_q8,
        (uint32_t)eb_out.p_dc_1s_q8,    (uint32_t)eb_out.p_resid_1s_q8,
        th_out.aux_q87, th_out.filt_q87);

    uint16_t dep_tok = (uint16_t)(((uint32_t)ia_q16 ^ (uint32_t)iq_q16 ^ s_step_count) & 0u);
    uint16_t elapsed = (uint16_t)((uint16_t)((*time64_in) & 0xFFFFULL) ^ dep_tok) - (uint16_t)(t_entry & 0xFFFFULL);
    s_last_elapsed = elapsed;
    s_last_carrier = carrier_cnt;
    bool hil_miss = run_en && ((elapsed > s_eff_step_cyc) || sched_miss);

    uint32_t st_word =
        (s_ocp_latched ? ODE_STAT_OCP_TRIP    : 0u) |
        (hil_miss      ? ODE_STAT_HIL_MISS    : 0u) |
        ((pwm_gate_en_in && !s_ocp_latched) ? ODE_STAT_GATE_ENABLED : 0u) |
        (ocp_live      ? ODE_STAT_OCP_LIVE    : 0u) |
        (run_en        ? ODE_STAT_HIL_RUN     : 0u) |
        ((fault_mask & 0xFFu) << 16);

    stat_ro[ODE_HIL_SR_LAST_STEP_CYC] = (uint32_t)s_last_elapsed;
    stat_ro[ODE_HIL_SR_STATUS]        = st_word;

    *trace_wr_idx        = tr_out.wr_idx;
    *trace_dropped       = tr_out.dropped;

    *pwm_irq_out         = pwm_irq_pulse;
    *pwm_reload_out      = pwm_reload_pulse;
    *ocp_trip_out        = s_ocp_latched;
    *hil_miss_out        = hil_miss;
    *hil_running_out     = run_en;
    *adc_ia_out          = s_adc_ia;
    *adc_ib_out          = s_adc_ib;
    *adc_ic_out          = s_adc_ic;
    *adc_vdc_out         = s_adc_vdc;
    *enc_theta_m_out     = s_enc_theta_m;
    *enc_theta_e_out     = s_enc_theta_e;
    *enc_index_out       = s_enc_index;
    *enc_omega_out       = s_enc_omega;
    *pwm_carrier_out     = carrier_cnt;
    *pwm_period_out      = s_eff_pwm_p;
    *hil_step_cycles_out = (uint32_t)s_last_elapsed;
    *hil_step_done_out   = run_en;
}
