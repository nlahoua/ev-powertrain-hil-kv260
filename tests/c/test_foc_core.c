/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Standalone C99 Unit & Closed-Loop SIL Verification Suite
 *
 * Verifies firmware/r5f/foc_core.c (CTL-01..08, NN-08, VAL-04, VAL-05, VAL-08)
 * both standalone and closed-loop against firmware/r5f/sil/sil_plant.c.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "foc_core.h"
#include "sil_plant.h"

#define T_PI          3.14159265358979323846
#define T_RAD2DEG     (180.0 / T_PI)
#define T_RPM_PER_RAD (60.0 / (2.0 * T_PI))

static int g_failures = 0;

#define ASSERT_TRUE(cond) do {                                                \
    if (!(cond)) {                                                            \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
        g_failures++;                                                         \
    }                                                                         \
} while (0)

#define ASSERT_NEAR(a, b, eps) do {                                           \
    double _a = (double)(a);                                                  \
    double _b = (double)(b);                                                  \
    if (fabs(_a - _b) > (double)(eps) || !isfinite(_a) || !isfinite(_b)) {    \
        fprintf(stderr, "FAIL %s:%d: |%s (%.6f) - %s (%.6f)| > %.6f\n",       \
                __FILE__, __LINE__, #a, _a, #b, _b, (double)(eps));           \
        g_failures++;                                                         \
    }                                                                         \
} while (0)

static double angle_err_deg(float a, float b) {
    double d = (double)a - (double)b;
    while (d > T_PI) {
        d -= 2.0 * T_PI;
    }
    while (d < -T_PI) {
        d += 2.0 * T_PI;
    }
    return d * T_RAD2DEG;
}

/* --------------------------------------------------------------------------
 * 1. Math primitives, Clarke, Park, and Inverse Park roundtrip (< 1e-5)
 * -------------------------------------------------------------------------- */
static void test_math_and_transforms(void) {
    double max_sin_err = 0.0;
    double max_cos_err = 0.0;
    double max_rt_err  = 0.0;

    for (int i = -720; i <= 720; ++i) {
        float th = (float)((double)i * T_PI / 180.0);
        float s = 0.0f, c = 0.0f;
        foc_sincosf(th, &s, &c);
        double es = fabs((double)s - sin((double)th));
        double ec = fabs((double)c - cos((double)th));
        if (es > max_sin_err) max_sin_err = es;
        if (ec > max_cos_err) max_cos_err = ec;

        /* Balanced 3-phase vector of amplitude 100 A at phase angle th */
        float ia = 100.0f * cosf(th);
        float ib = 100.0f * cosf(th - (float)(2.0 * T_PI / 3.0));
        float ic = 100.0f * cosf(th + (float)(2.0 * T_PI / 3.0));

        float alpha = 0.0f, beta = 0.0f;
        foc_clarke(ia, ib, ic, &alpha, &beta);
        /* Compare against exact 2-phase formula alpha=ia, beta=(ia+2*ib)/sqrt(3) */
        ASSERT_NEAR(alpha, ia, 1e-4);
        ASSERT_NEAR(beta, (ia + 2.0f * ib) / sqrtf(3.0f), 1e-4);

        /* Common-mode offset rejection (+5 A on all three phases) */
        float alpha_cm = 0.0f, beta_cm = 0.0f;
        foc_clarke(ia + 5.0f, ib + 5.0f, ic + 5.0f, &alpha_cm, &beta_cm);
        ASSERT_NEAR(alpha_cm, alpha, 1e-4);
        ASSERT_NEAR(beta_cm, beta, 1e-4);

        /* Park <-> Inverse Park roundtrip on arbitrary angle phi */
        float phi = th * 0.73f + 0.41f;
        float sp = 0.0f, cp = 0.0f;
        foc_sincosf(phi, &sp, &cp);
        float d = 0.0f, q = 0.0f;
        float a2 = 0.0f, b2 = 0.0f;
        foc_park(alpha, beta, sp, cp, &d, &q);
        foc_inv_park(d, q, sp, cp, &a2, &b2);

        double ea = fabs((double)a2 - (double)alpha) / 100.0;
        double eb = fabs((double)b2 - (double)beta) / 100.0;
        if (ea > max_rt_err) max_rt_err = ea;
        if (eb > max_rt_err) max_rt_err = eb;
    }

    ASSERT_TRUE(max_sin_err < 1.0e-6);
    ASSERT_TRUE(max_cos_err < 1.0e-6);
    ASSERT_TRUE(max_rt_err  < 1.0e-5);

    /* sqrtf checks */
    ASSERT_NEAR(foc_sqrtf(0.0f), 0.0f, 1e-7);
    ASSERT_NEAR(foc_sqrtf(-1.0f), 0.0f, 1e-7);
    ASSERT_NEAR(foc_sqrtf(2.0f), sqrt(2.0), 1e-6);
    ASSERT_NEAR(foc_sqrtf(160000.0f), 400.0, 1e-4);

    printf("[TEST 1] PASS math & Clarke/Park roundtrip: max_sin_err=%.2e "
           "max_cos_err=%.2e max_rt_rel=%.2e\n",
           max_sin_err, max_cos_err, max_rt_err);
}

/* --------------------------------------------------------------------------
 * 2. SVPWM duty bounds [0,1] & fundamental phase-to-neutral fidelity
 * -------------------------------------------------------------------------- */
static void test_svpwm_fidelity(void) {
    const float vdc = 400.0f;
    const float v_lin_max = vdc / sqrtf(3.0f);
    double max_fund_err_v = 0.0;

    /* Zero vector -> 50% duty on all phases */
    float d0a = 0.0f, d0b = 0.0f, d0c = 0.0f;
    foc_svpwm(0.0f, 0.0f, vdc, &d0a, &d0b, &d0c);
    ASSERT_NEAR(d0a, 0.5f, 1e-6);
    ASSERT_NEAR(d0b, 0.5f, 1e-6);
    ASSERT_NEAR(d0c, 0.5f, 1e-6);

    /* Sweep magnitude up to 1.0x Vdc/sqrt(3) (linear) and 1.3x (over-mod clamp) */
    const float mags[4] = {0.25f, 0.70f, 0.9999f, 1.30f};
    for (int m = 0; m < 4; ++m) {
        float vm = mags[m] * v_lin_max;
        for (int deg = 0; deg < 360; deg += 3) {
            float rad = (float)((double)deg * T_PI / 180.0);
            float va_cmd = vm * cosf(rad);
            float vb_cmd = vm * sinf(rad);
            float da = 0.0f, db = 0.0f, dc = 0.0f;
            foc_svpwm(va_cmd, vb_cmd, vdc, &da, &db, &dc);

            ASSERT_TRUE(da >= 0.0f && da <= 1.0f);
            ASSERT_TRUE(db >= 0.0f && db <= 1.0f);
            ASSERT_TRUE(dc >= 0.0f && dc <= 1.0f);

            if (m < 3) {
                /* Reconstruct wye phase-to-neutral voltages -> Clarke */
                float van = da * vdc, vbn = db * vdc, vcn = dc * vdc;
                float vn = (van + vbn + vcn) / 3.0f;
                float a_rec = 0.0f, b_rec = 0.0f;
                foc_clarke(van - vn, vbn - vn, vcn - vn, &a_rec, &b_rec);
                double err = hypot((double)a_rec - (double)va_cmd,
                                   (double)b_rec - (double)vb_cmd);
                if (err > max_fund_err_v) {
                    max_fund_err_v = err;
                }
            }
        }
    }

    ASSERT_TRUE(max_fund_err_v < 1.0e-3);
    printf("[TEST 2] PASS SVPWM bounds & fundamental fidelity: max_err=%.2e V (Vdc=%.0f V)\n",
           max_fund_err_v, (double)vdc);
}

/* --------------------------------------------------------------------------
 * 3. Analytical PI Gain Recomputation (CTL-04, CTL-07, DEM-05)
 * -------------------------------------------------------------------------- */
static void test_analytical_gains_live(void) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    OdeFocState st;
    foc_core_init(&st, &p);

    double w_ci = 2.0 * T_PI * 1000.0;
    ASSERT_NEAR(st.gains.kp_d, w_ci * 0.0002, 1e-4);
    ASSERT_NEAR(st.gains.ki_d, w_ci * 0.010,  1e-3);
    ASSERT_NEAR(st.gains.kp_q, w_ci * 0.0005, 1e-4);
    ASSERT_NEAR(st.gains.ki_q, w_ci * 0.010,  1e-3);

    /* Live bandwidth & inductance update (DEM-05) */
    p.bw_i_hz = 500.0f;
    p.ld_h    = 0.00025f;
    p.rs_ohm  = 0.015f;
    foc_update_params(&st, &p);

    double w_ci2 = 2.0 * T_PI * 500.0;
    ASSERT_NEAR(st.gains.kp_d, w_ci2 * 0.00025, 1e-4);
    ASSERT_NEAR(st.gains.ki_d, w_ci2 * 0.015,   1e-3);
    ASSERT_NEAR(st.gains.kp_q, w_ci2 * 0.0005,  1e-4);
    ASSERT_NEAR(st.gains.ki_q, w_ci2 * 0.015,   1e-3);

    printf("[TEST 3] PASS analytical PI gains live recompute: "
           "kp_d=%.4f kp_q=%.4f ki=%.2f\n",
           (double)st.gains.kp_d, (double)st.gains.kp_q, (double)st.gains.ki_d);
}

/* --------------------------------------------------------------------------
 * 4. MTPA Optimality + Field-Weakening Corner Speed (VAL-04 within +/- 2%)
 * -------------------------------------------------------------------------- */
static void test_mtpa_and_fw_val04(void) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    float t_max = foc_calc_mtpa_max_torque(&p);
    ASSERT_NEAR(t_max, 272.93f, 0.5f);

    /* Static MTPA optimality & torque exactness check across positive/negative torque */
    const float t_tests[4] = {40.0f, 120.0f, 220.0f, -150.0f};
    for (int i = 0; i < 4; ++i) {
        float id = 0.0f, iq = 0.0f;
        uint8_t fw = 0u;
        foc_calc_mtpa_fw(&p, t_tests[i], 0.0f, p.v_dc_nom_v, &id, &iq, &fw);
        ASSERT_TRUE(fw == 0u);
        ASSERT_TRUE(id <= 0.0f); /* IPMSM reluctance torque uses negative id */

        float te = 1.5f * (float)p.pole_pairs *
                   (p.psi_pm_wb * iq + (p.ld_h - p.lq_h) * id * iq);
        ASSERT_NEAR(te, t_tests[i], 0.05f);

        /* Perturb id by +/- 2 A along constant torque curve -> current magnitude must grow */
        float i_sq_opt = id * id + iq * iq;
        for (int dir = -1; dir <= 1; dir += 2) {
            float id_p = id + (float)dir * 2.0f;
            float iq_p = t_tests[i] /
                         (1.5f * (float)p.pole_pairs *
                          (p.psi_pm_wb + (p.ld_h - p.lq_h) * id_p));
            ASSERT_TRUE(id_p * id_p + iq_p * iq_p > i_sq_opt);
        }
    }

    /* Static voltage ellipse + current circle compliance up to 15,000 rpm */
    float v_max_eff = p.v_max_margin * p.v_dc_nom_v / sqrtf(3.0f);
    for (int rpm = 0; rpm <= 15000; rpm += 500) {
        float w_el = (float)((double)rpm / T_RPM_PER_RAD * (double)p.pole_pairs);
        float id = 0.0f, iq = 0.0f;
        uint8_t fw = 0u;
        foc_calc_mtpa_fw(&p, t_max, w_el, p.v_dc_nom_v, &id, &iq, &fw);
        float i_mag = hypotf(id, iq);
        float v_mag = w_el * hypotf(p.ld_h * id + p.psi_pm_wb, p.lq_h * iq);
        ASSERT_TRUE(i_mag <= p.i_max_a + 0.05f);
        ASSERT_TRUE(v_mag <= v_max_eff + 0.05f);
    }

    /* Closed-loop SIL full-torque ramp 0 -> 12,000 rpm (VAL-04) */
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_FREE;
    pp.j_rotor_kgm2 = 0.12f;
    pp.b_viscous_nms = 0.002f;
    p.j_inertia_kgm2 = pp.j_rotor_kgm2;

    OdeFocState foc;
    foc_core_init(&foc, &p);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0xA004u);

    /* Ideal unmargined analytical corner speed (Vdc/sqrt(3) / |psi_mtpa|) */
    float id_m = 0.0f, iq_m = 0.0f;
    uint8_t fw_dummy = 0u;
    foc_calc_mtpa_fw(&p, t_max, 0.0f, p.v_dc_nom_v, &id_m, &iq_m, &fw_dummy);
    float psi_mtpa = hypotf(p.ld_h * id_m + p.psi_pm_wb, p.lq_h * iq_m);
    double rpm_ideal_lossless = ((double)(p.v_dc_nom_v / sqrtf(3.0f)) / (double)psi_mtpa) /
                                (double)p.pole_pairs * T_RPM_PER_RAD;
    double rpm_ctrl_pred = ((double)foc_calc_fw_corner_omega_el(&p, t_max, p.v_dc_nom_v) /
                            (double)p.pole_pairs) * T_RPM_PER_RAD;

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.torque_ref_nm = t_max;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;

    double rpm_fw_onset = -1.0;
    double rpm_reached = 0.0;
    double torque_12k = 0.0;
    uint32_t max_steps = (uint32_t)(2.0 * (double)p.f_pwm_hz);
    for (uint32_t k = 0u; k < max_steps; ++k) {
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        double rpm = (double)plant.omega_mech_true * T_RPM_PER_RAD;
        if (rpm_fw_onset < 0.0 && out.fw_active) {
            rpm_fw_onset = rpm;
        }
        if (rpm >= 12000.0) {
            rpm_reached = rpm;
            torque_12k = (double)plant.torque_true_nm;
            break;
        }
    }

    double err_vs_ctrl_pct   = 100.0 * (rpm_fw_onset - rpm_ctrl_pred) / rpm_ctrl_pred;
    double err_vs_ideal_pct  = 100.0 * (rpm_fw_onset - rpm_ideal_lossless) / rpm_ideal_lossless;

    ASSERT_TRUE(rpm_fw_onset > 0.0);
    ASSERT_TRUE(fabs(err_vs_ctrl_pct)  <= 2.0);
    ASSERT_TRUE(fabs(err_vs_ideal_pct) <= 2.0);
    ASSERT_TRUE(rpm_reached >= 12000.0);
    ASSERT_TRUE(torque_12k > 80.0); /* Strong power maintained at 12k rpm */
    ASSERT_TRUE(foc.fault_latched == ODE_FAULT_NONE);

    printf("[TEST 4] PASS VAL-04 MTPA+FW: T_max=%.2f Nm | corner_obs=%.1f rpm "
           "(vs ctrl=%.1f rpm [%+.2f%%], vs ideal=%.1f rpm [%+.2f%%]) | "
           "@12krpm Te=%.1f Nm\n",
           (double)t_max, rpm_fw_onset, rpm_ctrl_pred, err_vs_ctrl_pct,
           rpm_ideal_lossless, err_vs_ideal_pct, torque_12k);
}

/* --------------------------------------------------------------------------
 * 5. Closed-Loop Current Step Tracking & Cross-Coupling Decoupling Effect
 * -------------------------------------------------------------------------- */
static void run_decoupling_trial(uint8_t decoup_en,
                                 double *iq_final_out,
                                 double *iq_ref_out,
                                 double *id_peak_err_out) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_SPEED_LOCK;
    pp.omega_lock_rad_s = 180.0f; /* ~1719 rpm -> strong w*Lq*iq cross-coupling */
    pp.sensor_noise_en = 0u;
    pp.quantize_12bit_en = 0u;

    OdeFocState foc;
    foc_core_init(&foc, &p);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0xB005u);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = decoup_en;

    double id_sq_err = 0.0;
    uint32_t id_n = 0u;
    double iq_final = 0.0;
    double iq_ref_final = 0.0;

    /* 10 ms at 0 Nm (settle back-EMF), then 15 ms step to 100 Nm */
    for (uint32_t k = 0u; k < 500u; ++k) {
        cmd.torque_ref_nm = (k >= 200u) ? 100.0f : 0.0f;
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        /* Measure d-axis cross-coupling tracking error after 1.5 ms rise time */
        if (k >= 230u && k < 500u) {
            double dev = (double)plant.id_true - (double)out.id_ref;
            id_sq_err += dev * dev;
            id_n++;
        }
        if (k == 499u) {
            iq_final = (double)plant.iq_true;
            iq_ref_final = (double)out.iq_ref;
        }
    }

    *iq_final_out = iq_final;
    *iq_ref_out = iq_ref_final;
    *id_peak_err_out = sqrt(id_sq_err / (double)id_n);
}

static void test_current_step_and_decoupling(void) {
    double iq_on = 0.0, iq_ref_on = 0.0, id_rms_on = 0.0;
    double iq_off = 0.0, iq_ref_off = 0.0, id_rms_off = 0.0;

    run_decoupling_trial(1u, &iq_on, &iq_ref_on, &id_rms_on);
    run_decoupling_trial(0u, &iq_off, &iq_ref_off, &id_rms_off);

    ASSERT_NEAR(iq_on, iq_ref_on, 1.5);
    /* Decoupling must dramatically cut d-axis cross-coupling disturbance */
    ASSERT_TRUE(id_rms_on < id_rms_off * 0.25);

    printf("[TEST 5] PASS current step & decoupling: iq=%.2f/%.2f A | "
           "id_err_rms(decoup=ON)=%.2f A vs (decoup=OFF)=%.2f A\n",
           iq_on, iq_ref_on, id_rms_on, id_rms_off);
}

/* --------------------------------------------------------------------------
 * 6. Speed Control Mode Tracking & Open-Loop V/f Mode (CTL-05)
 * -------------------------------------------------------------------------- */
static void test_speed_control_and_vf(void) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_FREE;
    pp.j_rotor_kgm2 = 0.15f;
    pp.b_viscous_nms = 0.01f;
    pp.t_load_ext_nm = 25.0f; /* Constant load disturbance */
    p.j_inertia_kgm2 = pp.j_rotor_kgm2;

    OdeFocState foc;
    foc_core_init(&foc, &p);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0xC006u);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_SPEED;
    cmd.omega_ref_rad_s = 200.0f; /* ~1910 rpm */
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;

    /* Run 0.50 s */
    uint32_t steps = (uint32_t)(0.50 * (double)p.f_pwm_hz);
    for (uint32_t k = 0u; k < steps; ++k) {
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);
    }

    float speed_tracked = plant.omega_mech_true;
    ASSERT_NEAR(speed_tracked, 200.0f, 1.5f);
    ASSERT_TRUE(foc.fault_latched == ODE_FAULT_NONE);

    /* Verify Open-Loop V/f spins rotor positively with valid duties */
    foc_core_init(&foc, &p);
    pp.t_load_ext_nm = 0.0f;
    sil_plant_init(&plant, &pp, 0xC007u);
    cmd.mode = ODE_MODE_OPEN_LOOP_VF;
    cmd.omega_ref_rad_s = 40.0f;
    for (uint32_t k = 0u; k < 5000u; ++k) {
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);
        ASSERT_TRUE(out.da >= 0.0f && out.da <= 1.0f);
        ASSERT_TRUE(out.pwm_enable == 1u);
    }
    ASSERT_TRUE(plant.omega_mech_true > 10.0f);

    printf("[TEST 6] PASS speed PI & V/f mode: speed_track=%.2f/200.0 rad/s "
           "(load=25 Nm) | V/f_speed=%.1f rad/s\n",
           (double)speed_tracked, (double)plant.omega_mech_true);
}

/* --------------------------------------------------------------------------
 * 7. NN Magnet-Temperature Derating above 140 C (NN-08, VIS-06)
 * -------------------------------------------------------------------------- */
static void test_nn_thermal_derating_nn08(void) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_SPEED_LOCK;
    pp.omega_lock_rad_s = 50.0f;
    pp.sensor_noise_en = 0u;

    OdeFocState foc;
    foc_core_init(&foc, &p);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0xD007u);
    plant.override_t_mag_nn_en = 1u;

    float t_max = foc_calc_mtpa_max_torque(&p);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.torque_ref_nm = t_max;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;

    const float temps[5]     = {135.0f, 140.0f, 150.0f, 160.0f, 170.0f};
    const float exp_fac[5]   = {1.00f,  1.00f,  0.60f,  0.20f,  0.20f};
    const uint8_t exp_act[5] = {0u,     0u,     1u,     1u,     1u};
    double te_at_160 = 0.0;

    for (int i = 0; i < 5; ++i) {
        plant.override_t_mag_nn_c = temps[i];
        OdeFocOutputs out;
        memset(&out, 0, sizeof(out));
        /* Run 15 ms at each temperature so closed-loop torque settles */
        for (uint32_t k = 0u; k < 300u; ++k) {
            OdeFocSensors sens;
            sil_plant_read_sensors(&plant, &sens);
            foc_core_step(&foc, &sens, &cmd, &out);
            sil_plant_step(&plant, &out);
        }
        ASSERT_TRUE(out.derating_active == exp_act[i]);
        ASSERT_NEAR(out.derate_factor, exp_fac[i], 1e-4);
        ASSERT_NEAR(out.torque_lim_nm, t_max * exp_fac[i], 0.1);
        ASSERT_NEAR(plant.torque_true_nm, t_max * exp_fac[i], 2.0);
        if (i == 3) {
            te_at_160 = (double)plant.torque_true_nm;
        }
    }

    printf("[TEST 7] PASS NN-08 magnet derating: 140C->100%%, 150C->60%%, "
           "160C->20%% (closed-loop Te=%.2f Nm vs %.2f Nm limit)\n",
           te_at_160, (double)(t_max * 0.20f));
}

/* --------------------------------------------------------------------------
 * 8. Sensorless HFI Lock-In + PLL Convergence (VAL-08 RMS <= 5 deg el)
 * -------------------------------------------------------------------------- */
static void test_sensorless_hfi_val08(void) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_FREE;
    pp.j_rotor_kgm2 = 0.08f;
    pp.b_viscous_nms = 0.01f;
    p.j_inertia_kgm2 = pp.j_rotor_kgm2;

    OdeFocState foc;
    foc_core_init(&foc, &p);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0xE008u);

    /* True rotor starts at +25 deg electrical; controller initializes at 0 deg (CTL-01!) */
    float init_el_rad = (float)(25.0 * T_PI / 180.0);
    sil_plant_set_mech_state(&plant, init_el_rad / (float)pp.pole_pairs, 0.0f);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_SPEED;
    cmd.enc_enabled = 0u; /* Pure sensorless */
    cmd.decoupling_enabled = 1u;

    uint32_t total_steps = (uint32_t)(1.25 * (double)p.f_pwm_hz);
    double standstill_err = 999.0;
    double hfi_sq_sum = 0.0;
    double hfi_max_abs = 0.0;
    uint32_t hfi_n = 0u;
    double af_sq_sum = 0.0;
    uint32_t af_n = 0u;
    uint8_t saw_hfi_carrier = 0u;
    uint8_t saw_blend_complete = 0u;

    for (uint32_t k = 0u; k < total_steps; ++k) {
        double t = (double)k / (double)p.f_pwm_hz;
        if (t < 0.15) {
            cmd.omega_ref_rad_s = 0.0f;
        } else if (t < 0.65) {
            cmd.omega_ref_rad_s = (float)(180.0 / T_RPM_PER_RAD); /* 180 rpm (~75 rad/s el, 100% HFI) */
        } else {
            cmd.omega_ref_rad_s = (float)(900.0 / T_RPM_PER_RAD); /* 900 rpm (~377 rad/s el, 100% AF) */
        }

        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        /* Scrub encoder angle to 0 to prove sensorless path NEVER reads theta_enc_rad */
        sens.theta_enc_rad = 0.0f;
        sens.enc_valid = 0u;

        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        if (fabsf(out.hfi_carrier) > 10.0f) {
            saw_hfi_carrier = 1u;
        }
        if (out.hfi_blend > 0.99f) {
            saw_blend_complete = 1u;
        }

        double err_deg = angle_err_deg(plant.theta_el_true, out.theta_est);
        if (k == 2900u) { /* t = 0.145 s standstill converged */
            standstill_err = fabs(err_deg);
        }
        if (t >= 0.30 && t < 0.65) {
            hfi_sq_sum += err_deg * err_deg;
            if (fabs(err_deg) > hfi_max_abs) {
                hfi_max_abs = fabs(err_deg);
            }
            hfi_n++;
        } else if (t >= 0.95 && t < 1.25) {
            af_sq_sum += err_deg * err_deg;
            af_n++;
        }
    }

    double hfi_rms = sqrt(hfi_sq_sum / (double)hfi_n);
    double af_rms  = sqrt(af_sq_sum / (double)af_n);
    double final_rpm = (double)plant.omega_mech_true * T_RPM_PER_RAD;

    ASSERT_TRUE(saw_hfi_carrier == 1u);
    ASSERT_TRUE(saw_blend_complete == 1u);
    ASSERT_TRUE(standstill_err <= 2.5);
    ASSERT_TRUE(hfi_rms <= 5.0);  /* VAL-08 strict gate: <= 5 deg electrical RMS! */
    ASSERT_TRUE(af_rms  <= 5.0);
    ASSERT_NEAR(final_rpm, 900.0, 15.0);
    ASSERT_TRUE(foc.fault_latched == ODE_FAULT_NONE);

    printf("[TEST 8] PASS VAL-08 sensorless HFI+AF: standstill_err=%.2f deg_el | "
           "HFI@180rpm RMS=%.2f deg_el (max=%.2f) | AF@900rpm RMS=%.2f deg_el "
           "(speed=%.1f rpm)\n",
           standstill_err, hfi_rms, hfi_max_abs, af_rms, final_rpm);
}

/* --------------------------------------------------------------------------
 * 9. Extra Dead-Time Ringing (Act 2) & Synchronized Excitation (CTL-08)
 * -------------------------------------------------------------------------- */
static void measure_delay_step(uint8_t extra_delay, double *peak_out, double *tail_rms_out) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_SPEED_LOCK;
    pp.omega_lock_rad_s = 100.0f;
    pp.sensor_noise_en = 0u;

    OdeFocState foc;
    foc_core_init(&foc, &p);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0xF009u);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;
    cmd.extra_delay_steps = extra_delay;

    double peak = 0.0;
    double sq_err = 0.0;
    uint32_t n_err = 0u;
    for (uint32_t k = 0u; k < 400u; ++k) {
        cmd.torque_ref_nm = (k >= 20u) ? 100.0f : 0.0f;
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        if (k >= 20u && (double)plant.iq_true > peak) {
            peak = (double)plant.iq_true;
        }
        if (k >= 80u) {
            double e = (double)plant.iq_true - (double)out.iq_ref;
            sq_err += e * e;
            n_err++;
        }
    }
    *peak_out = peak;
    *tail_rms_out = sqrt(sq_err / (double)n_err);
}

static void test_extra_delay_act2_and_excitation(void) {
    double p0 = 0.0, r0 = 0.0;
    double p3 = 0.0, r3 = 0.0;
    measure_delay_step(0u, &p0, &r0);
    measure_delay_step(3u, &p3, &r3);

    /* Adding 3 extra delay samples (-54 deg PM at 1 kHz) must increase overshoot & ringing */
    ASSERT_TRUE(p3 > p0 + 15.0);
    ASSERT_TRUE(r3 > r0 * 3.0);

    /* Verify linear chirp, log chirp, and multisine excitation (CTL-08) */
    const OdeExciteMode modes[3] = {
        ODE_EXCITE_CHIRP_LINEAR,
        ODE_EXCITE_CHIRP_LOG,
        ODE_EXCITE_MULTISINE
    };
    for (int m = 0; m < 3; ++m) {
        OdeFocParams p;
        foc_params_default_p1(&p);
        OdeFocState foc;
        foc_core_init(&foc, &p);

        OdeExciteCfg cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.mode = modes[m];
        cfg.amplitude_a = 15.0f;
        cfg.f_start_hz = 50.0f;
        cfg.f_end_hz = 1500.0f;
        cfg.duration_s = 0.05f;
        cfg.repeat = 0u;
        foc_configure_excitation(&foc, &cfg);

        OdeFocSensors sens;
        memset(&sens, 0, sizeof(sens));
        sens.vdc_v = 400.0f;
        sens.enc_valid = 1u;
        OdeFocCmd cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.mode = ODE_MODE_TORQUE;
        cmd.torque_ref_nm = 50.0f;
        cmd.enc_enabled = 1u;

        double max_abs = 0.0;
        double sum_sq = 0.0;
        uint32_t active_steps = 0u;
        for (uint32_t k = 0u; k < 1100u; ++k) {
            OdeFocOutputs out;
            foc_core_step(&foc, &sens, &cmd, &out);
            if (out.excite_active) {
                active_steps++;
                double a = fabs((double)out.excite_signal);
                if (a > max_abs) max_abs = a;
                sum_sq += a * a;
            }
        }
        ASSERT_TRUE(active_steps == 1000u);
        ASSERT_TRUE(max_abs > 5.0 && max_abs <= 15.01);
        ASSERT_TRUE(sqrt(sum_sq / (double)active_steps) > 2.0);
    }

    printf("[TEST 9] PASS Act2 delay ringing & CTL-08 excitation: "
           "delay0(peak=%.1f A, rms=%.2f A) vs delay3(peak=%.1f A, rms=%.2f A)\n",
           p0, r0, p3, r3);
}

/* --------------------------------------------------------------------------
 * 10. Fault Latch, SAFE_OFF, and Bumpless Encoder Fault Fallback (Act 5)
 * -------------------------------------------------------------------------- */
static void test_faults_and_encoder_fallback(void) {
    OdeFocParams p;
    foc_params_default_p1(&p);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_FREE;
    pp.j_rotor_kgm2 = 0.10f;
    p.j_inertia_kgm2 = pp.j_rotor_kgm2;

    OdeFocState foc;
    foc_core_init(&foc, &p);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0x1010u);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_SPEED;
    cmd.omega_ref_rad_s = 120.0f; /* ~1146 rpm -> Active-Flux region */
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;
    cmd.sensorless_fallback = 1u;

    /* 1. Spin up with healthy encoder for 0.30 s */
    for (uint32_t k = 0u; k < 6000u; ++k) {
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);
    }
    ASSERT_NEAR(plant.omega_mech_true, 120.0f, 3.0f);

    /* 2. Drop encoder for 0.20 s -> bumpless sensorless fallback keeps running */
    plant.inject_enc_invalid = 1u;
    uint8_t used_sl = 0u;
    for (uint32_t k = 0u; k < 4000u; ++k) {
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);
        if (out.using_sensorless && out.pwm_enable) {
            used_sl = 1u;
        }
    }
    ASSERT_TRUE(used_sl == 1u);
    ASSERT_TRUE(foc.fault_latched == ODE_FAULT_NONE);
    ASSERT_NEAR(plant.omega_mech_true, 120.0f, 8.0f);

    /* 3. Inject external HW fault -> immediate SAFE_OFF & current decay */
    plant.inject_fault_flags = ODE_FAULT_EXTERNAL_HW;
    OdeFocOutputs out_f;
    memset(&out_f, 0, sizeof(out_f));
    for (uint32_t k = 0u; k < 200u; ++k) {
        OdeFocSensors sens;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out_f);
        sil_plant_step(&plant, &out_f);
        ASSERT_TRUE(out_f.pwm_enable == 0u);
        ASSERT_NEAR(out_f.da, 0.5f, 1e-6);
    }
    ASSERT_TRUE((out_f.fault_latched & ODE_FAULT_EXTERNAL_HW) != 0u);
    ASSERT_TRUE(hypotf(plant.id_true, plant.iq_true) < 1.0f);

    /* Clear fault and verify recovery */
    plant.inject_fault_flags = ODE_FAULT_NONE;
    plant.inject_enc_invalid = 0u;
    foc_clear_faults(&foc);
    ASSERT_TRUE(foc.fault_latched == ODE_FAULT_NONE);

    printf("[TEST 10] PASS Act5 encoder fallback & HW fault SAFE_OFF: "
           "fallback_speed=%.1f rad/s | post_fault_I=%.3f A\n",
           (double)plant.omega_mech_true,
           (double)hypotf(plant.id_true, plant.iq_true));
}

int main(void) {
    printf("=== Ocean Drive E FOC Core & SIL Verification Suite ===\n");
    printf("sizeof(OdeFocState) = %lu bytes, sizeof(OdeFocParams) = %lu bytes\n",
           (unsigned long)sizeof(OdeFocState),
           (unsigned long)sizeof(OdeFocParams));

    test_math_and_transforms();
    test_svpwm_fidelity();
    test_analytical_gains_live();
    test_mtpa_and_fw_val04();
    test_current_step_and_decoupling();
    test_speed_control_and_vf();
    test_nn_thermal_derating_nn08();
    test_sensorless_hfi_val08();
    test_extra_delay_act2_and_excitation();
    test_faults_and_encoder_fallback();

    if (g_failures != 0) {
        fprintf(stderr, "\n[test_foc_core] FAILED: %d assertion(s) failed\n", g_failures);
        return 1;
    }
    printf("\n[test_foc_core] ALL 10 TEST GROUPS PASSED (0 failures)\n");
    return 0;
}
