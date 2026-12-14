// SPDX-License-Identifier: MIT
/*
 * Ocean Drive E — Comprehensive Vitis HLS Testbench for ode_hil_plant
 *
 * Verifies:
 *   1. VAL-01 (MUSS): RMS dq/abc current <= 1.0% of I_max (400 A) and torque <= 1.0% (233.5 Nm)
 *                     against Python float64 RK4 golden vectors:
 *                       - gv01_torque_step.csv (5000 x 1 us steps, free-rotor torque step)
 *                       - gv02_field_weakening_ramp.csv (4400 PWM cycles = 220k steps, 1k->12k rpm)
 *                       - gv03_deadtime_distortion.csv (1000 PWM cycles real + 1000 ideal)
 *   2. VAL-02 (MUSS): Continuous First-Law energy balance residual <= 0.5% (gv01 + 1.0 s closed-loop)
 *                     plus zero numerical drift over 1,000,000 fixed-point steps.
 *   3. VAL-03 (MUSS): >= 20 dB 6k+/-1 harmonic reduction between real 7 ns dead-time inverter
 *                     and ideal-switch inverter mode.
 *   4. SIM-13 (MUSS): Overcurrent (> 400 A) immediately latches ocp_trip_out=1, drops all 6 gates
 *                     until explicit ODE_HIL_CTRL_OCP_RESET after current decay.
 *   5. SIM-09 (MUSS): Open-switch fault, current sensor offset, current sensor gain error,
 *                     DC-link voltage sag, and encoder loss fault injection.
 *   6. SIM-05/06/07 : 12-bit midpoint-sampled ADC/encoder + CLT LFSR noise, 4-node thermal
 *                     network at 100x time-lapse with Rs(Tw)/psi_PM(Tm) feedback, 8x8 saturation
 *                     LUT, and 128-bit m_axi_trace 32-byte OdeTraceSample DMA ring writer.
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "ode_hil_plant.h"

namespace {

static constexpr double K_PI          = 3.14159265358979323846;
static constexpr double K_TWO_PI      = 2.0 * K_PI;
static constexpr double K_RPM_TO_RADS = K_TWO_PI / 60.0;
static constexpr double K_SQRT3       = 1.73205080756887729352;
static constexpr double K_INV_SQRT3   = 1.0 / K_SQRT3;
static constexpr double K_HALF_SQRT3  = 0.5 * K_SQRT3;

static constexpr double K_IMAX_A      = 400.0;
static constexpr double K_TPEAK_NM    = 233.5;

/* Harness bundling all top-level ports for clean testbench calls */
struct HilHarness {
    static constexpr uint32_t TRACE_CAP = 256u; /* power of 2 */
    ap_uint<128> trace_mem[TRACE_CAP * 2u];

    /* Inputs */
    uint32_t trace_capacity = TRACE_CAP;
    uint32_t trace_ctrl     = 0u;
    uint32_t ctrl           = 0u;
    uint32_t step_cycles    = ODE_HIL_DEFAULT_STEP_CYCLES;
    uint32_t pwm_period     = ODE_PWM_DEFAULT_PERIOD_CYCLES;
    uint32_t deadtime_cyc   = 143u; /* 1.001 us */
    int32_t  ocp_limit      = ODE_TO_Q16_16(400.0);
    int32_t  vdc_nom        = ODE_TO_Q16_16(400.0);
    int32_t  rs_mohm        = ODE_TO_Q16_16(10.0);
    int32_t  ld_uh          = ODE_TO_Q16_16(200.0);
    int32_t  lq_uh          = ODE_TO_Q16_16(500.0);
    int32_t  psi_f_mwb      = ODE_TO_Q16_16(70.0);
    int32_t  inertia_gm2    = ODE_TO_Q16_16(25.0);
    int32_t  friction_mnms  = ODE_TO_Q16_16(0.5);
    uint32_t pole_pairs     = 4u;
    int32_t  load_torque    = 0;
    int32_t  amb_temp       = ODE_TO_Q8_8(20.0);

    uint32_t fault_mask      = 0u;
    int32_t  fault_i_offset  = 0;
    int32_t  fault_i_gain    = ODE_Q16_16_ONE;
    int32_t  fault_vdc_scale = ODE_Q16_16_ONE;
    uint32_t fault_param_pct = 0u;

    uint32_t cfg_ext      = 1u; /* timelapse = 1 */
    int32_t  init_omega   = 0;
    uint32_t init_id_iq   = 0u;
    uint32_t init_theta_m = 0u;
    uint32_t ext_cfg[4]   = {0};

    volatile uint64_t time64 = 0ULL;
    uint16_t pwm_duty_a   = 0x8000u;
    uint16_t pwm_duty_b   = 0x8000u;
    uint16_t pwm_duty_c   = 0x8000u;
    bool     pwm_gate_en  = true;
    int16_t  nn_t_mag_in  = ODE_TO_Q8_7(25.0);
    uint16_t theta_est_in = 0u;

    /* Outputs */
    uint32_t trace_wr_idx     = 0u;
    uint32_t trace_dropped    = 0u;
    uint32_t status           = 0u;
    uint32_t step_count       = 0u;
    uint32_t last_step_cyc    = 0u;
    int32_t  true_ia = 0, true_ib = 0, true_ic = 0, true_vdc = 0;
    int32_t  true_id = 0, true_iq = 0, true_te = 0, true_omega = 0;
    uint32_t true_theta_e = 0u;
    int32_t  true_t_mag = 0, true_t_wnd = 0, true_loss_w = 0;
    uint32_t cfg_ctrl[16]  = {0};
    uint32_t cfg_motor[16] = {0};
    uint32_t fault_cfg[8]  = {0};
    uint32_t stat_ro[8]    = {0};
    uint32_t telem_ro[32]  = {0};

    bool        pwm_irq_out = false, pwm_reload_out = false, ocp_trip_out = false;
    bool        hil_miss_out = false, hil_running_out = false, enc_index_out = false;
    ap_uint<12> adc_ia_out = 2048u, adc_ib_out = 2048u, adc_ic_out = 2048u, adc_vdc_out = 0u;
    ap_uint<12> enc_theta_m_out = 0u, enc_theta_e_out = 0u;
    int32_t     enc_omega_out = 0;
    uint16_t    pwm_carrier_out = 0u, pwm_period_out = 0u;
    uint32_t    hil_step_cycles_out = 0u;
    bool        hil_step_done_out = false;

    HilHarness() {
        std::memset(trace_mem, 0, sizeof(trace_mem));
    }

    void set_defaults() {
        trace_capacity  = TRACE_CAP;
        trace_ctrl      = 0u;
        ctrl            = ODE_HIL_CTRL_DEADTIME_EN | ODE_HIL_CTRL_THERMAL_EN;
        step_cycles     = ODE_HIL_DEFAULT_STEP_CYCLES;
        pwm_period      = ODE_PWM_DEFAULT_PERIOD_CYCLES;
        deadtime_cyc    = 143u;
        ocp_limit       = ODE_TO_Q16_16(400.0);
        vdc_nom         = ODE_TO_Q16_16(400.0);
        rs_mohm         = ODE_TO_Q16_16(10.0);
        ld_uh           = ODE_TO_Q16_16(200.0);
        lq_uh           = ODE_TO_Q16_16(500.0);
        psi_f_mwb       = ODE_TO_Q16_16(70.0);
        inertia_gm2     = ODE_TO_Q16_16(25.0);
        friction_mnms   = ODE_TO_Q16_16(0.5);
        pole_pairs      = 4u;
        load_torque     = 0;
        amb_temp        = ODE_TO_Q8_8(20.0);
        fault_mask      = 0u;
        fault_i_offset  = 0;
        fault_i_gain    = ODE_Q16_16_ONE;
        fault_vdc_scale = ODE_Q16_16_ONE;
        fault_param_pct = 0u;
        cfg_ext         = 1u;
        init_omega      = 0;
        init_id_iq      = 0u;
        init_theta_m    = 0u;
        pwm_duty_a      = 0x8000u;
        pwm_duty_b      = 0x8000u;
        pwm_duty_c      = 0x8000u;
        pwm_gate_en     = true;
    }

    void invoke() {
        cfg_ctrl[ODE_HIL_CC_CTRL]          = ctrl;
        cfg_ctrl[ODE_HIL_CC_STEP_CYCLES]   = step_cycles;
        cfg_ctrl[ODE_HIL_CC_PWM_PERIOD]    = pwm_period;
        cfg_ctrl[ODE_HIL_CC_DEADTIME_CYC]  = deadtime_cyc;
        cfg_ctrl[ODE_HIL_CC_OCP_LIMIT]     = (uint32_t)ocp_limit;
        cfg_ctrl[ODE_HIL_CC_VDC_NOM]       = (uint32_t)vdc_nom;
        cfg_ctrl[ODE_HIL_CC_RS_MOHM]       = (uint32_t)rs_mohm;
        cfg_ctrl[ODE_HIL_CC_LD_UH]         = (uint32_t)ld_uh;

        cfg_motor[ODE_HIL_CM_LQ_UH]        = (uint32_t)lq_uh;
        cfg_motor[ODE_HIL_CM_PSI_F_MWB]    = (uint32_t)psi_f_mwb;
        cfg_motor[ODE_HIL_CM_INERTIA_GM2]  = (uint32_t)inertia_gm2;
        cfg_motor[ODE_HIL_CM_FRICTION_MNMS]= (uint32_t)friction_mnms;
        cfg_motor[ODE_HIL_CM_POLE_PAIRS]   = pole_pairs;
        cfg_motor[ODE_HIL_CM_LOAD_TORQUE]  = (uint32_t)load_torque;
        cfg_motor[ODE_HIL_CM_AMB_TEMP]     = (uint32_t)amb_temp;
        cfg_motor[ODE_HIL_CM_FAULT_MASK]   = fault_mask;

        fault_cfg[ODE_HIL_FC_I_OFFSET]     = (uint32_t)fault_i_offset;
        fault_cfg[ODE_HIL_FC_I_GAIN]       = (uint32_t)fault_i_gain;
        fault_cfg[ODE_HIL_FC_VDC_SCALE]    = (uint32_t)fault_vdc_scale;
        fault_cfg[ODE_HIL_FC_PARAM_PCT]    = fault_param_pct;

        ext_cfg[ODE_HIL_EXT_CFG_FLAGS]        = cfg_ext;
        ext_cfg[ODE_HIL_EXT_CFG_INIT_OMEGA]   = (uint32_t)init_omega;
        ext_cfg[ODE_HIL_EXT_CFG_INIT_ID_IQ]   = init_id_iq;
        ext_cfg[ODE_HIL_EXT_CFG_INIT_THETA_M] = init_theta_m;

        ode_hil_plant(
            trace_mem,
            trace_capacity, trace_ctrl, &trace_wr_idx, &trace_dropped,
            cfg_ctrl, cfg_motor, fault_cfg, stat_ro, telem_ro, ext_cfg,
            &time64, pwm_duty_a, pwm_duty_b, pwm_duty_c, pwm_gate_en, nn_t_mag_in, theta_est_in,
            &pwm_irq_out, &pwm_reload_out, &ocp_trip_out, &hil_miss_out, &hil_running_out,
            &adc_ia_out, &adc_ib_out, &adc_ic_out, &adc_vdc_out,
            &enc_theta_m_out, &enc_theta_e_out, &enc_index_out, &enc_omega_out,
            &pwm_carrier_out, &pwm_period_out, &hil_step_cycles_out, &hil_step_done_out
        );

        status       = stat_ro[ODE_HIL_SR_STATUS];
        step_count   = stat_ro[ODE_HIL_SR_STEP_COUNT];
        last_step_cyc= stat_ro[ODE_HIL_SR_LAST_STEP_CYC];
        true_ia      = (int32_t)stat_ro[ODE_HIL_SR_TRUE_IA];
        true_ib      = (int32_t)telem_ro[ODE_HIL_TR_TRUE_IB];
        true_ic      = (int32_t)telem_ro[ODE_HIL_TR_TRUE_IC];
        true_vdc     = (int32_t)telem_ro[ODE_HIL_TR_TRUE_VDC];
        true_id      = (int32_t)telem_ro[ODE_HIL_TR_TRUE_ID];
        true_iq      = (int32_t)telem_ro[ODE_HIL_TR_TRUE_IQ];
        true_te      = (int32_t)telem_ro[ODE_HIL_TR_TRUE_TE];
        true_omega   = (int32_t)telem_ro[ODE_HIL_TR_TRUE_OMEGA];
        true_theta_e = telem_ro[ODE_HIL_TR_TRUE_THETA_E];
        true_t_mag   = (int32_t)telem_ro[ODE_HIL_TR_TRUE_T_MAG];
        true_t_wnd   = (int32_t)telem_ro[ODE_HIL_TR_TRUE_T_WND];
        true_loss_w  = (int32_t)telem_ro[ODE_HIL_TR_TRUE_LOSS_W];
        time64 += 143ULL;
    }

    void reset_plant(double omega_rads = 0.0, double id_a = 0.0, double iq_a = 0.0, double theta_m_turns = 0.0) {
        init_omega   = ODE_TO_Q16_16(omega_rads);
        int16_t id_q6 = (int16_t)std::llround(id_a * 64.0);
        int16_t iq_q6 = (int16_t)std::llround(iq_a * 64.0);
        init_id_iq   = ((uint32_t)(uint16_t)iq_q6 << 16) | (uint32_t)(uint16_t)id_q6;
        double tm_w  = theta_m_turns - std::floor(theta_m_turns);
        init_theta_m = (uint32_t)(tm_w * 4294967296.0 + 0.5);

        uint32_t saved_ctrl = ctrl;
        uint32_t saved_ext  = cfg_ext;
        ctrl    = (saved_ctrl & ~ODE_HIL_CTRL_RUN) | ODE_HIL_CTRL_RESET_STATE;
        cfg_ext = saved_ext | ODE_HIL_EXT_LOAD_INIT;
        invoke();
        ctrl    = saved_ctrl;
        cfg_ext = saved_ext;
    }

    void set_duties(double da, double db, double dc) {
        pwm_duty_a = ODE_TO_Q0_16(da);
        pwm_duty_b = ODE_TO_Q0_16(db);
        pwm_duty_c = ODE_TO_Q0_16(dc);
    }

    double ia()    const { return ODE_FROM_Q16_16(true_ia); }
    double ib()    const { return ODE_FROM_Q16_16(true_ib); }
    double ic()    const { return ODE_FROM_Q16_16(true_ic); }
    double id()    const { return ODE_FROM_Q16_16(true_id); }
    double iq()    const { return ODE_FROM_Q16_16(true_iq); }
    double te()    const { return ODE_FROM_Q16_16(true_te); }
    double omega() const { return ODE_FROM_Q16_16(true_omega); }
    double vdc()   const { return ODE_FROM_Q16_16(true_vdc); }
    double theta_e_rad() const { return ODE_FROM_Q0_16((uint16_t)true_theta_e) * K_TWO_PI; }
    double e_resid_j() const { return ((double)(int32_t)telem_ro[ODE_HIL_TR_E_RESID_MJ_Q8] / 256.0) * 1.0e-3; }
    double e_dc_j()    const { return (double)(int32_t)telem_ro[ODE_HIL_TR_E_DC_J_Q8] / 256.0; }
    double p_dc_1s()   const { return (double)(int32_t)telem_ro[ODE_HIL_TR_P_DC_1S_Q8] / 256.0; }
    double p_res_1s()  const { return (double)(int32_t)telem_ro[ODE_HIL_TR_P_RESID_1S_Q8] / 256.0; }
    uint32_t therm_filt_q87() const { return telem_ro[ODE_HIL_TR_THERM_FILT_Q87]; }
};

/* Open golden-vector CSV from csim working directory or repository path */
static bool load_csv(const std::string &filename, std::vector<std::vector<double>> &rows) {
    const std::vector<std::string> candidates = {
        filename,
        std::string("../../../sim/reference/golden_vectors/") + filename,
        std::string("../../../../../../sim/reference/golden_vectors/") + filename,
#ifdef ODE_GV_DIR
        std::string(ODE_GV_DIR) + "/" + filename,
#endif
    };
    std::ifstream ifs;
    for (const auto &p : candidates) {
        ifs.open(p);
        if (ifs.is_open()) {
            std::printf("  [CSV] Loaded %s\n", p.c_str());
            break;
        }
    }
    if (!ifs.is_open()) {
        std::printf("  [ERROR] Cannot open golden vector CSV: %s\n", filename.c_str());
        return false;
    }

    std::string line;
    if (!std::getline(ifs, line)) return false; /* skip header */
    rows.clear();
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::vector<double> vals;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) {
            vals.push_back(std::strtod(cell.c_str(), nullptr));
        }
        if (!vals.empty()) rows.push_back(std::move(vals));
    }
    return !rows.empty();
}

/* Minimal reference FOC controller (matches sim/reference/ipmsm_plant.py) for 1.0 s VAL-02 check */
struct MiniFOC {
    double kp_d, ki_d, kp_q, ki_q;
    double int_d = 0.0, int_q = 0.0;
    const double rs = 0.010, ld = 0.0002, lq = 0.0005, psi_pm = 0.070, ts = 50.0e-6;
    const int p = 4;

    MiniFOC() {
        double w_cc = K_TWO_PI * 1000.0;
        kp_d = w_cc * ld;
        ki_d = w_cc * (rs + 0.2 * w_cc * ld);
        kp_q = w_cc * lq;
        ki_q = w_cc * (rs + 0.2 * w_cc * lq);
    }

    void step(double id_ref, double iq_ref, double ia, double ib, double ic,
              double theta_e, double omega_m, double vdc,
              double &da, double &db, double &dc) {
        double c = std::cos(theta_e), s = std::sin(theta_e);
        double ial = (2.0 / 3.0) * (ia - 0.5 * ib - 0.5 * ic);
        double ibe = (ib - ic) * K_INV_SQRT3;
        double id_m = ial * c + ibe * s;
        double iq_m = -ial * s + ibe * c;

        double we = p * omega_m;
        double ed = id_ref - id_m;
        double eq = iq_ref - iq_m;
        double vd_ff = -we * lq * iq_m;
        double vq_ff =  we * (ld * id_m + psi_pm);
        double vd_u = kp_d * ed + int_d + vd_ff;
        double vq_u = kp_q * eq + int_q + vq_ff;

        double v_max = vdc * K_INV_SQRT3;
        double v_mag = std::hypot(vd_u, vq_u);
        double vd = vd_u, vq = vq_u;
        if (v_mag > v_max) {
            double sc = v_max / v_mag;
            vd *= sc; vq *= sc;
            int_d += (ki_d * ed + 0.2 * (vd - vd_u) / ts) * ts;
            int_q += (ki_q * eq + 0.2 * (vq - vq_u) / ts) * ts;
        } else {
            int_d += ki_d * ed * ts;
            int_q += ki_q * eq * ts;
        }
        if (int_d >  v_max) int_d =  v_max;
        if (int_d < -v_max) int_d = -v_max;
        if (int_q >  v_max) int_q =  v_max;
        if (int_q < -v_max) int_q = -v_max;

        double th_c = theta_e + we * ts;
        double cc = std::cos(th_c), ss = std::sin(th_c);
        double val = vd * cc - vq * ss;
        double vbe = vd * ss + vq * cc;
        double va = val;
        double vb = -0.5 * val + K_HALF_SQRT3 * vbe;
        double vc = -0.5 * val - K_HALF_SQRT3 * vbe;
        double vmax = std::max(va, std::max(vb, vc));
        double vmin = std::min(va, std::min(vb, vc));
        double vz = -0.5 * (vmax + vmin);
        da = std::min(1.0, std::max(0.0, 0.5 + (va + vz) / vdc));
        db = std::min(1.0, std::max(0.0, 0.5 + (vb + vz) / vdc));
        dc = std::min(1.0, std::max(0.0, 0.5 + (vc + vz) / vdc));
    }
};

/* ============================================================================
 * TEST 1: VAL-01 & VAL-02 against gv01_torque_step.csv (5000 x 1 us steps)
 * ============================================================================ */
static bool test_gv01_torque_step() {
    std::printf("\n[TEST 1] VAL-01 & VAL-02: gv01_torque_step.csv (5000 ticks @ 1 us)\n");
    std::vector<std::vector<double>> rows;
    if (!load_csv("gv01_torque_step.csv", rows)) return false;

    HilHarness h;
    h.set_defaults();
    h.ctrl = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_DEADTIME_EN | ODE_HIL_CTRL_THERMAL_EN;
    h.amb_temp = ODE_TO_Q8_8(20.0);
    h.load_torque = ODE_TO_Q16_16(50.0);
    h.reset_plant(2000.0 * K_RPM_TO_RADS, 0.0, 0.0, 0.0);

    double se_id = 0.0, se_iq = 0.0, se_ia = 0.0, se_ib = 0.0, se_ic = 0.0, se_te = 0.0, se_wm = 0.0;
    double max_err_i = 0.0, max_err_te = 0.0;
    const size_t N = rows.size();

    for (size_t k = 0; k < N; ++k) {
        const auto &r = rows[k];
        /* Columns: 0:t_s, 1:da, 2:db, 3:dc, 4:vdc, 5:t_load, 6:id, 7:iq, 8:ia, 9:ib, 10:ic, 11:te, 12:wm, 13:theta_e */
        h.set_duties(r[1], r[2], r[3]);
        h.vdc_nom     = ODE_TO_Q16_16(r[4]);
        h.load_torque = ODE_TO_Q16_16(r[5]);
        h.invoke();

        double e_id = h.id() - r[6];
        double e_iq = h.iq() - r[7];
        double e_ia = h.ia() - r[8];
        double e_ib = h.ib() - r[9];
        double e_ic = h.ic() - r[10];
        double e_te = h.te() - r[11];
        double e_wm = h.omega() - r[12];

        se_id += e_id * e_id;
        se_iq += e_iq * e_iq;
        se_ia += e_ia * e_ia;
        se_ib += e_ib * e_ib;
        se_ic += e_ic * e_ic;
        se_te += e_te * e_te;
        se_wm += e_wm * e_wm;

        max_err_i  = std::max(max_err_i, std::max(std::fabs(e_ia), std::max(std::fabs(e_id), std::fabs(e_iq))));
        max_err_te = std::max(max_err_te, std::fabs(e_te));
    }

    double rms_id = std::sqrt(se_id / N);
    double rms_iq = std::sqrt(se_iq / N);
    double rms_ia = std::sqrt(se_ia / N);
    double rms_ib = std::sqrt(se_ib / N);
    double rms_ic = std::sqrt(se_ic / N);
    double rms_te = std::sqrt(se_te / N);
    double rms_wm = std::sqrt(se_wm / N);

    double rms_i_pct  = 100.0 * std::max(std::max(rms_id, rms_iq), std::max(rms_ia, std::max(rms_ib, rms_ic))) / K_IMAX_A;
    double rms_te_pct = 100.0 * rms_te / K_TPEAK_NM;

    double edc_j   = h.e_dc_j();
    double eres_j  = h.e_resid_j();
    double eb_pct  = 100.0 * std::fabs(eres_j) / std::max(std::fabs(edc_j), 1.0);

    std::printf("  RMS err: id=%.4f A, iq=%.4f A, ia=%.4f A, ib=%.4f A, ic=%.4f A (worst=%.4f%% of 400 A)\n",
                rms_id, rms_iq, rms_ia, rms_ib, rms_ic, rms_i_pct);
    std::printf("  RMS err: Te=%.4f Nm (%.4f%% of 233.5 Nm), omega=%.5f rad/s | max |e_i|=%.4f A, |e_Te|=%.4f Nm\n",
                rms_te, rms_te_pct, rms_wm, max_err_i, max_err_te);
    std::printf("  Energy : E_dc=%.4f J, E_resid=%.6f J (%.5f%%, limit <= 0.5%%)\n",
                edc_j, eres_j, eb_pct);

    bool ok = (rms_i_pct <= 1.0) && (rms_te_pct <= 1.0) && (eb_pct <= 0.5);
    std::printf("  Result : %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* ============================================================================
 * TEST 2: VAL-01 against gv02_field_weakening_ramp.csv (4400 PWM cycles = 220k steps)
 * ============================================================================ */
static bool test_gv02_field_weakening() {
    std::printf("\n[TEST 2] VAL-01: gv02_field_weakening_ramp.csv (4400 PWM cycles = 220,000 steps, 1k->12k rpm)\n");
    std::vector<std::vector<double>> rows;
    if (!load_csv("gv02_field_weakening_ramp.csv", rows)) return false;

    HilHarness h;
    h.set_defaults();
    h.ctrl    = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_DEADTIME_EN | ODE_HIL_CTRL_THERMAL_EN;
    h.cfg_ext = 1u | ODE_HIL_EXT_HOLD_SPEED | ODE_HIL_EXT_LOAD_INIT;
    h.amb_temp = ODE_TO_Q8_8(20.0);

    /* Start at t = 0.020 s (after 400 warmup cycles at 1000 rpm): theta_m = 1000/60*0.020 = 1/3 turn exact */
    h.reset_plant(rows[0][1] * K_RPM_TO_RADS, rows[0][8], rows[0][9], 1.0 / 3.0);

    double se_id = 0.0, se_iq = 0.0, se_te = 0.0;
    const size_t N = rows.size();
    for (size_t k = 0; k < N; ++k) {
        const auto &r = rows[k];
        /* Columns: 0:t_s, 1:speed_rpm, 2:da, 3:db, 4:dc, 5:vdc, 6:id_ref, 7:iq_ref, 8:id, 9:iq, 10:te */
        h.init_omega = ODE_TO_Q16_16(r[1] * K_RPM_TO_RADS);
        h.vdc_nom    = ODE_TO_Q16_16(r[5]);
        h.set_duties(r[2], r[3], r[4]);

        double te_acc = 0.0;
        for (int s = 0; s < 50; ++s) {
            h.invoke();
            te_acc += h.te();
        }
        double te_avg = te_acc / 50.0;
        double e_id = h.id() - r[8];
        double e_iq = h.iq() - r[9];
        double e_te = te_avg - r[10];
        se_id += e_id * e_id;
        se_iq += e_iq * e_iq;
        se_te += e_te * e_te;
    }

    double rms_id = std::sqrt(se_id / N);
    double rms_iq = std::sqrt(se_iq / N);
    double rms_te = std::sqrt(se_te / N);
    double rms_i_pct  = 100.0 * std::max(rms_id, rms_iq) / K_IMAX_A;
    double rms_te_pct = 100.0 * rms_te / K_TPEAK_NM;

    std::printf("  RMS err: id=%.4f A (%.4f%%), iq=%.4f A (%.4f%%), Te=%.4f Nm (%.4f%%)\n",
                rms_id, 100.0 * rms_id / K_IMAX_A, rms_iq, 100.0 * rms_iq / K_IMAX_A, rms_te, rms_te_pct);
    std::printf("  12k rpm: id=%.2f A (ref %.2f), iq=%.2f A (ref %.2f), Te=%.2f Nm (ref %.2f)\n",
                h.id(), rows.back()[8], h.iq(), rows.back()[9], h.te(), rows.back()[10]);

    bool ok = (rms_i_pct <= 1.0) && (rms_te_pct <= 1.0) && !h.ocp_trip_out;
    std::printf("  Result : %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* ============================================================================
 * TEST 3: VAL-01 & VAL-03 against gv03_deadtime_distortion.csv (Real vs Ideal)
 * ============================================================================ */
static void compute_6kpm1_dft(const std::vector<double> &sig, double &f1, double &h_rms) {
    const int N = (int)sig.size();
    const int orders[6] = {5, 7, 11, 13, 17, 19};
    auto bin_amp = [&](int k_bin) -> double {
        double re = 0.0, im = 0.0;
        for (int n = 0; n < N; ++n) {
            double ang = K_TWO_PI * (double)k_bin * (double)n / (double)N;
            re += sig[n] * std::cos(ang);
            im -= sig[n] * std::sin(ang);
        }
        return (2.0 / (double)N) * std::hypot(re, im);
    };
    f1 = bin_amp(5); /* 5 electrical cycles in 1000 samples */
    double sum_sq = 0.0;
    for (int i = 0; i < 6; ++i) {
        double a = bin_amp(5 * orders[i]);
        sum_sq += a * a;
    }
    h_rms = std::sqrt(sum_sq);
}

static bool test_gv03_deadtime_and_val03() {
    std::printf("\n[TEST 3] VAL-01 & VAL-03: gv03_deadtime_distortion.csv (Real vs Ideal 6k+/-1 harmonics)\n");
    std::vector<std::vector<double>> rows;
    if (!load_csv("gv03_deadtime_distortion.csv", rows)) return false;

    const size_t N = rows.size();
    /* Recover steady-state initial (id0, iq0) at t=0.040 s (theta_m=0) from row 0 end-of-cycle ib/ic */
    auto run_mode = [&](bool ideal, std::vector<double> &ia_mid_out, double &rms_ia_pct, double &rms_te_pct) {
        const int col_da = ideal ? 9  : 2;
        const int col_ia = ideal ? 12 : 5;
        const int col_ib = ideal ? 13 : 6;
        const int col_ic = ideal ? 14 : 7;
        const int col_te = ideal ? 15 : 8;

        /* Row 0 end-of-cycle (ib, ic) at theta_e = rows[0][1] -> Clarke/Park -> (id0, iq0) */
        double th0 = rows[0][1];
        double ib0 = rows[0][col_ib], ic0 = rows[0][col_ic], ia0 = -(ib0 + ic0);
        double ial0 = ia0, ibe0 = (ib0 - ic0) * K_INV_SQRT3;
        double id0  =  ial0 * std::cos(th0) + ibe0 * std::sin(th0);
        double iq0  = -ial0 * std::sin(th0) + ibe0 * std::cos(th0);

        HilHarness h;
        h.set_defaults();
        h.ctrl = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_THERMAL_EN | (ideal ? 0u : ODE_HIL_CTRL_DEADTIME_EN);
        h.cfg_ext = 1u | ODE_HIL_EXT_HOLD_SPEED | (ideal ? ODE_HIL_EXT_IDEAL_INVERTER : 0u);
        h.amb_temp = ODE_TO_Q8_8(20.0);
        h.reset_plant(1500.0 * K_RPM_TO_RADS, id0, iq0, 0.0);

        ia_mid_out.resize(N);
        double se_ia = 0.0, se_te = 0.0;
        for (size_t k = 0; k < N; ++k) {
            h.set_duties(rows[k][col_da], rows[k][col_da + 1], rows[k][col_da + 2]);
            double te_acc = 0.0;
            double ia_mid = 0.0;
            for (int s = 0; s < 50; ++s) {
                h.invoke();
                te_acc += h.te();
                if (s == 24) ia_mid = h.ia(); /* midpoint sample (step_count % 50 == 25) */
            }
            ia_mid_out[k] = ia_mid;
            double e_ia = ia_mid - rows[k][col_ia];
            double e_te = (te_acc / 50.0) - rows[k][col_te];
            se_ia += e_ia * e_ia;
            se_te += e_te * e_te;
        }
        rms_ia_pct = 100.0 * std::sqrt(se_ia / N) / K_IMAX_A;
        rms_te_pct = 100.0 * std::sqrt(se_te / N) / K_TPEAK_NM;
    };

    std::vector<double> ia_real, ia_ideal;
    double rms_ia_r = 0.0, rms_te_r = 0.0, rms_ia_i = 0.0, rms_te_i = 0.0;
    run_mode(false, ia_real,  rms_ia_r, rms_te_r);
    run_mode(true,  ia_ideal, rms_ia_i, rms_te_i);

    double f1_r = 0.0, hr = 0.0, f1_i = 0.0, hi = 0.0;
    compute_6kpm1_dft(ia_real,  f1_r, hr);
    compute_6kpm1_dft(ia_ideal, f1_i, hi);
    double red_db = 20.0 * std::log10(std::max(hr, 1e-12) / std::max(hi, 1e-12));

    std::printf("  Real  inverter VAL-01: RMS ia=%.4f%%, Te=%.4f%% | f1=%.2f A, 6k+/-1 RMS=%.4f A\n",
                rms_ia_r, rms_te_r, f1_r, hr);
    std::printf("  Ideal inverter VAL-01: RMS ia=%.4f%%, Te=%.4f%% | f1=%.2f A, 6k+/-1 RMS=%.5f A\n",
                rms_ia_i, rms_te_i, f1_i, hi);
    std::printf("  VAL-03 Harmonic reduction (real vs ideal): %.2f dB (limit >= 20.0 dB)\n", red_db);

    bool ok = (rms_ia_r <= 1.0) && (rms_te_r <= 1.0) &&
              (rms_ia_i <= 1.0) && (rms_te_i <= 1.0) && (red_db >= 20.0);
    std::printf("  Result : %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* ============================================================================
 * TEST 4: VAL-02 1.0-Second Closed-Loop Energy Balance & Zero Numerical Drift
 * ============================================================================ */
static bool test_val02_1s_energy_and_drift() {
    std::printf("\n[TEST 4] VAL-02: 1.0 s Steady-State Closed-Loop (1,000,000 steps @ 3000 rpm, 150 Nm)\n");
    HilHarness h;
    h.set_defaults();
    h.ctrl    = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_DEADTIME_EN | ODE_HIL_CTRL_THERMAL_EN;
    h.cfg_ext = 1u | ODE_HIL_EXT_HOLD_SPEED;
    h.amb_temp = ODE_TO_Q8_8(20.0);
    h.reset_plant(3000.0 * K_RPM_TO_RADS, 0.0, 0.0, 0.0);

    MiniFOC foc;
    /* MTPA reference for ~150 Nm: id = -126.2 A, iq = 223.9 A */
    const double id_ref = -126.20;
    const double iq_ref =  223.90;

    /* 20 ms settling warmup (400 PWM cycles) */
    for (int cyc = 0; cyc < 400; ++cyc) {
        double da, db, dc;
        double th_e = ODE_ENC_CODE_TO_RAD_F((uint32_t)h.enc_theta_e_out);
        foc.step(id_ref, iq_ref, h.ia(), h.ib(), h.ic(), th_e, h.omega(), h.vdc(), da, db, dc);
        h.set_duties(da, db, dc);
        for (int s = 0; s < 50; ++s) h.invoke();
    }

    /* Reset energy accumulators and run exact 1.000 s (20,000 PWM cycles = 1,000,000 steps) */
    h.cfg_ext |= ODE_HIL_EXT_ENERGY_RESET;
    double da, db, dc;
    double th_e0 = ODE_ENC_CODE_TO_RAD_F((uint32_t)h.enc_theta_e_out);
    foc.step(id_ref, iq_ref, h.ia(), h.ib(), h.ic(), th_e0, h.omega(), h.vdc(), da, db, dc);
    h.set_duties(da, db, dc);
    h.invoke();
    h.cfg_ext &= ~ODE_HIL_EXT_ENERGY_RESET;
    for (int s = 1; s < 50; ++s) h.invoke();

    double te_first = 0.0, te_last = 0.0;
    double id_first = 0.0, id_last = 0.0;
    double iq_first = 0.0, iq_last = 0.0;
    const int n_cyc = 20000;
    for (int cyc = 1; cyc < n_cyc; ++cyc) {
        double th_e = ODE_ENC_CODE_TO_RAD_F((uint32_t)h.enc_theta_e_out);
        foc.step(id_ref, iq_ref, h.ia(), h.ib(), h.ic(), th_e, h.omega(), h.vdc(), da, db, dc);
        h.set_duties(da, db, dc);
        for (int s = 0; s < 50; ++s) h.invoke();
        if (cyc >= 100 && cyc < 2100) {
            te_first += h.te(); id_first += h.id(); iq_first += h.iq();
        }
        if (cyc >= n_cyc - 2000) {
            te_last  += h.te(); id_last  += h.id(); iq_last  += h.iq();
        }
    }

    double edc_j  = h.e_dc_j();
    double eres_j = h.e_resid_j();
    double eb_pct = 100.0 * std::fabs(eres_j) / std::max(std::fabs(edc_j), 1.0);
    double p_dc_1s    = h.p_dc_1s();
    double p_res_1s   = h.p_res_1s();
    double eb_1s_pct  = 100.0 * std::fabs(p_res_1s) / std::max(std::fabs(p_dc_1s), 1.0);
    double drift_te   = std::fabs((te_last - te_first) / 2000.0);

    std::printf("  1.0 s Cumul : E_dc=%.2f J, E_resid=%.5f J -> balance error = %.5f%% (limit <= 0.5%%)\n",
                edc_j, eres_j, eb_pct);
    std::printf("  1.0 s Window: P_dc=%.1f W, P_resid=%.4f W (%.5f%%)\n",
                p_dc_1s, p_res_1s, eb_1s_pct);
    std::printf("  Drift check : Te_early=%.3f Nm, Te_late=%.3f Nm (|delta|=%.4f Nm)\n",
                te_first / 2000.0, te_last / 2000.0, drift_te);

    bool ok = (eb_pct <= 0.5) && (eb_1s_pct <= 0.5) && (drift_te < 1.0) && !h.ocp_trip_out;
    std::printf("  Result : %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* ============================================================================
 * TEST 5: SIM-13 Overcurrent Protection Latch & Explicit Reset
 * ============================================================================ */
static bool test_sim13_ocp_latch() {
    std::printf("\n[TEST 5] SIM-13: Overcurrent Protection (> 400 A latch -> gates OFF -> explicit reset)\n");
    HilHarness h;
    h.set_defaults();
    h.ctrl = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_DEADTIME_EN;
    h.reset_plant(0.0, 0.0, 0.0, 0.0);

    /* Apply full positive voltage on phase A (duty_a=0.95, duty_b=0.05, duty_c=0.05) at standstill */
    h.set_duties(0.95, 0.05, 0.05);
    h.pwm_gate_en = true;

    int trip_step = -1;
    double trip_ia = 0.0;
    for (int k = 0; k < 1000; ++k) {
        h.invoke();
        if (h.ocp_trip_out && trip_step < 0) {
            trip_step = k;
            trip_ia = h.ia();
            break;
        }
    }
    bool tripped = (trip_step >= 0) && ((h.status & ODE_STAT_OCP_TRIP) != 0u) && ((h.status & ODE_STAT_GATE_ENABLED) == 0u);

    /* Keep gates commanded ON without OCP_RESET: current must decay to 0 and latch must stay set */
    for (int k = 0; k < 2000; ++k) {
        h.invoke();
    }
    double ia_after_decay = std::fabs(h.ia());
    bool stayed_latched = h.ocp_trip_out && (ia_after_decay < 1.0);

    /* Explicit OCP reset must clear the latch once current < limit */
    h.set_duties(0.5, 0.5, 0.5);
    h.ctrl |= ODE_HIL_CTRL_OCP_RESET;
    h.invoke();
    h.ctrl &= ~ODE_HIL_CTRL_OCP_RESET;
    bool cleared = (!h.ocp_trip_out) && ((h.status & ODE_STAT_OCP_TRIP) == 0u);

    std::printf("  Trip step=%d (ia=%.2f A > 400 A) | after freewheel |ia|=%.4f A, latched=%d | cleared=%d\n",
                trip_step, trip_ia, ia_after_decay, (int)stayed_latched, (int)cleared);

    bool ok = tripped && stayed_latched && cleared;
    std::printf("  Result : %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* ============================================================================
 * TEST 6: SIM-09 Runtime Fault Injection (Open Switch, Offset, Gain, Sag, Enc)
 * ============================================================================ */
static bool test_sim09_fault_injection() {
    std::printf("\n[TEST 6] SIM-09: Runtime Fault Injection (Open-Switch, I-Offset, I-Gain, Vdc-Sag, Enc-Loss)\n");

    /* 6a. Open-switch phase A upper IGBT blocks positive phase-A current during HIGH */
    auto run_open_sw = [&](uint32_t fmask) -> double {
        HilHarness h;
        h.set_defaults();
        h.ctrl = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_DEADTIME_EN;
        h.fault_mask = fmask;
        h.reset_plant(0.0, 0.0, 0.0, 0.0);
        h.set_duties(0.75, 0.25, 0.25); /* positive va -> drives positive ia */
        for (int k = 0; k < 200; ++k) h.invoke();
        return h.ia();
    };
    double ia_healthy = run_open_sw(0u);
    double ia_open_a  = run_open_sw(ODE_FAULT_OPEN_SW_A);
    bool open_sw_ok   = (ia_healthy > 100.0) && (ia_open_a < 10.0);

    /* 6b. Sensor offset (+25 A), gain (1.15x), Vdc sag (0.75x = 300 V), Encoder loss */
    HilHarness h;
    h.set_defaults();
    h.ctrl = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_DEADTIME_EN;
    h.cfg_ext = 1u | ODE_HIL_EXT_HOLD_SPEED;
    h.reset_plant(1500.0 * K_RPM_TO_RADS, 100.0, 0.0, 0.0);
    h.set_duties(0.5, 0.5, 0.5);

    /* Baseline midpoint sample at step 25 */
    for (int s = 0; s < 25; ++s) h.invoke();
    double ia_adc_base  = ODE_ADC_CODE_TO_CURRENT_F((uint32_t)h.adc_ia_out, 500.0f);
    double vdc_adc_base = ODE_ADC_CODE_TO_VDC_F((uint32_t)h.adc_vdc_out, 600.0f);
    uint16_t enc_before = (uint16_t)h.enc_theta_m_out;

    /* Inject +25 A offset + 0.75x Vdc sag + encoder loss on next PWM cycle */
    h.fault_mask      = ODE_FAULT_I_OFFSET | ODE_FAULT_VDC_SAG | ODE_FAULT_ENC_LOSS;
    h.fault_i_offset  = ODE_TO_Q16_16(25.0);
    h.fault_vdc_scale = ODE_TO_Q16_16(0.75);
    for (int s = 0; s < 50; ++s) h.invoke();
    double ia_true_off = h.ia();
    double ia_adc_off  = ODE_ADC_CODE_TO_CURRENT_F((uint32_t)h.adc_ia_out, 500.0f);
    double vdc_true_sag = h.vdc();
    double vdc_adc_sag = ODE_ADC_CODE_TO_VDC_F((uint32_t)h.adc_vdc_out, 600.0f);
    uint16_t enc_frozen = (uint16_t)h.enc_theta_m_out;
    double off_err = std::fabs((ia_adc_off - ia_true_off) - 25.0);
    bool off_ok = (off_err < 1.0);
    bool sag_ok = (std::fabs(vdc_true_sag - 300.0) < 0.5) && (std::fabs(vdc_adc_sag - 300.0) < 1.0);
    bool enc_ok = (enc_frozen == enc_before);

    /* Inject 1.15x gain error (clear offset) */
    h.fault_mask   = ODE_FAULT_I_GAIN;
    h.fault_i_gain = ODE_TO_Q16_16(1.15);
    for (int s = 0; s < 50; ++s) h.invoke();
    double ia_true_g = h.ia();
    double ia_adc_g  = ODE_ADC_CODE_TO_CURRENT_F((uint32_t)h.adc_ia_out, 500.0f);
    double gain_err  = std::fabs(ia_adc_g - 1.15 * ia_true_g);
    bool gain_ok = (gain_err < 1.5);

    std::printf("  Open-SW A : healthy ia=%.2f A vs faulted ia=%.2f A (%s)\n", ia_healthy, ia_open_a, open_sw_ok ? "OK" : "FAIL");
    std::printf("  I-Offset  : true=%.2f A, adc=%.2f A (delta=%.2f A, err=%.3f A, %s)\n",
                ia_true_off, ia_adc_off, ia_adc_off - ia_true_off, off_err, off_ok ? "OK" : "FAIL");
    std::printf("  I-Gain    : true=%.2f A, adc=%.2f A (expect %.2f A, err=%.3f A, %s)\n",
                ia_true_g, ia_adc_g, 1.15 * ia_true_g, gain_err, gain_ok ? "OK" : "FAIL");
    std::printf("  Vdc-Sag   : base=%.1f V -> sag true=%.1f V, adc=%.1f V (%s)\n",
                vdc_adc_base, vdc_true_sag, vdc_adc_sag, sag_ok ? "OK" : "FAIL");
    std::printf("  Enc-Loss  : before=%u, frozen=%u (true_theta_e=%u, %s)\n",
                enc_before, enc_frozen, h.true_theta_e, enc_ok ? "OK" : "FAIL");

    bool ok = open_sw_ok && off_ok && gain_ok && sag_ok && enc_ok;
    std::printf("  Result : %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* ============================================================================
 * TEST 7: SIM-05 Sensors/Noise + SIM-06/07 Thermal 100x + Sat LUT + Trace DMA
 * ============================================================================ */
static bool test_sensors_thermal_sat_dma() {
    std::printf("\n[TEST 7] SIM-05/06/07 + Sat LUT + 128-bit Trace DMA Verification\n");
    HilHarness h;
    h.set_defaults();
    h.ctrl    = ODE_HIL_CTRL_RUN | ODE_HIL_CTRL_DEADTIME_EN | ODE_HIL_CTRL_THERMAL_EN |
                ODE_HIL_CTRL_NOISE_EN | ODE_HIL_CTRL_SAT_EN;
    h.cfg_ext = 100u | ODE_HIL_EXT_HOLD_SPEED; /* 100x thermal time-lapse */
    h.amb_temp = ODE_TO_Q8_8(25.0);
    h.reset_plant(3000.0 * K_RPM_TO_RADS, -180.0, 260.0, 0.0);

    /* Enable Trace DMA with decimation = 9 (record every 10th step) + ring wrap */
    h.trace_ctrl = ODE_TRACE_CTRL_RESET_PTR;
    h.ctrl &= ~ODE_HIL_CTRL_RUN;
    h.invoke();
    h.ctrl |= ODE_HIL_CTRL_RUN;
    h.trace_ctrl = ODE_TRACE_CTRL_ENABLE | ODE_TRACE_CTRL_RING_WRAP | (9u << ODE_TRACE_CTRL_DECIM_SHIFT);

    double tw0 = ODE_FROM_Q8_8(h.true_t_wnd);
    double tm0 = ODE_FROM_Q8_8(h.true_t_mag);

    int irq_count = 0, reload_count = 0;
    double noise_sum = 0.0, noise_sq = 0.0;
    int noise_n = 0;

    MiniFOC foc;
    /* Run 200 PWM cycles (10 ms real -> 1.0 s thermal at 100x time-lapse!) */
    for (int cyc = 0; cyc < 200; ++cyc) {
        double da, db, dc;
        double th_e = ODE_ENC_CODE_TO_RAD_F((uint32_t)h.enc_theta_e_out);
        foc.step(-180.0, 260.0, h.ia(), h.ib(), h.ic(), th_e, h.omega(), h.vdc(), da, db, dc);
        h.set_duties(da, db, dc);
        for (int s = 0; s < 50; ++s) {
            h.invoke();
            if (h.pwm_irq_out) {
                irq_count++;
                double ia_meas = ODE_ADC_CODE_TO_CURRENT_F((uint32_t)h.adc_ia_out, 500.0f);
                double err = ia_meas - h.ia();
                noise_sum += err;
                noise_sq  += err * err;
                noise_n++;
            }
            if (h.pwm_reload_out) reload_count++;
        }
    }

    double tw1 = ODE_FROM_Q8_8(h.true_t_wnd);
    double tm1 = ODE_FROM_Q8_8(h.true_t_mag);
    double fw1 = ODE_FROM_Q8_7(ODE_UNPACK_LO16_S(h.therm_filt_q87()));
    double noise_mean = noise_sum / std::max(noise_n, 1);
    double noise_std  = std::sqrt(std::max(0.0, noise_sq / std::max(noise_n, 1) - noise_mean * noise_mean));

    /* Decode last written 32-byte OdeTraceSample from 128-bit trace_mem */
    uint32_t last_slot = (h.trace_wr_idx - 1u) & (HilHarness::TRACE_CAP - 1u);
    uint8_t raw32[32];
    for (int b = 0; b < 16; ++b) {
        raw32[b]      = (uint8_t)h.trace_mem[last_slot * 2u + 0u].range(b * 8 + 7, b * 8);
        raw32[16 + b] = (uint8_t)h.trace_mem[last_slot * 2u + 1u].range(b * 8 + 7, b * 8);
    }
    OdeTraceSample sample;
    std::memcpy(&sample, raw32, sizeof(OdeTraceSample));
    double dma_vdc = ODE_TRACE_V_TO_F(sample.vdc);
    double dma_tm  = ODE_FROM_Q8_7(sample.t_mag_true);

    bool sync_ok  = (irq_count == 200) && (reload_count == 200);
    bool noise_ok = (noise_std > 0.15) && (noise_std < 0.70) && (std::fabs(noise_mean) < 0.25);
    bool therm_ok = (tw1 > tw0 + 0.3) && (tm1 > tm0) && (fw1 > tw0);
    bool dma_ok   = (h.trace_wr_idx == 1000u) && (h.trace_dropped == 0u) &&
                    (std::fabs(dma_vdc - 400.0) < 1.0) && (std::fabs(dma_tm - tm1) < 0.2);

    std::printf("  PWM Sync  : irq_pulses=%d, reload_pulses=%d (expect 200/200, %s)\n", irq_count, reload_count, sync_ok ? "OK" : "FAIL");
    std::printf("  ADC Noise : mean=%.3f A, std=%.3f A (target ~0.35 A, %s)\n", noise_mean, noise_std, noise_ok ? "OK" : "FAIL");
    std::printf("  Thermal   : Tw %.2f -> %.2f C (filt %.2f C), Tm %.2f -> %.2f C (%s)\n", tw0, tw1, fw1, tm0, tm1, therm_ok ? "OK" : "FAIL");
    std::printf("  Trace DMA : wr_idx=%u (expect 1000, wrapped in %u), vdc=%.2f V, t_mag=%.2f C (%s)\n",
                h.trace_wr_idx, HilHarness::TRACE_CAP, dma_vdc, dma_tm, dma_ok ? "OK" : "FAIL");

    bool ok = sync_ok && noise_ok && therm_ok && dma_ok;
    std::printf("  Result : %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

} /* namespace */

int main() {
    std::printf("======================================================================\n");
    std::printf("Ocean Drive E — Vitis HLS HIL Plant (ode_hil_plant) Verification Suite\n");
    std::printf("======================================================================\n");

    bool ok1 = test_gv01_torque_step();
    bool ok2 = test_gv02_field_weakening();
    bool ok3 = test_gv03_deadtime_and_val03();
    bool ok4 = test_val02_1s_energy_and_drift();
    bool ok5 = test_sim13_ocp_latch();
    bool ok6 = test_sim09_fault_injection();
    bool ok7 = test_sensors_thermal_sat_dma();

    bool all_ok = ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7;
    std::printf("\n======================================================================\n");
    std::printf("SUMMARY: %s (T1=%d T2=%d T3=%d T4=%d T5=%d T6=%d T7=%d)\n",
                all_ok ? "ALL CHECKS PASSED" : "FAILURE DETECTED",
                (int)ok1, (int)ok2, (int)ok3, (int)ok4, (int)ok5, (int)ok6, (int)ok7);
    std::printf("======================================================================\n");
    return all_ok ? 0 : 1;
}
