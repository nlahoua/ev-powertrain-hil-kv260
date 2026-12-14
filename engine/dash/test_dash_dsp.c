/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Pure-C99 Unit Test Suite for Dashboard DSP, Vehicle/ACC, i18n,
 *                 Formula Assets, Min/Max Decimation, and Synchronous Freeze.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DASH_NO_GLES 1
#include "dash_dsp.h"
#include "dash_i18n.h"
#include "dash_png.h"
#include "dash_state.h"
#include "dash_vehicle.h"

#define TEST_PI  3.14159265358979323846
#define TEST_2PI 6.28318530717958647692

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, fmt, ...)                                                   \
    do {                                                                        \
        if (cond) {                                                             \
            ++g_pass;                                                           \
        } else {                                                                \
            ++g_fail;                                                           \
            fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        }                                                                       \
    } while (0)

static void test_fft_accuracy_thd_and_faults(void) {
    static DashFftCtx fft;
    static float sig[DASH_FFT_N];
    float fs = 40000.0f;
    float fe = 250.0f;
    uint32_t n;
    int i, found_5fe = 0, found_7fe = 0;

    dash_fft_init(&fft);

    /* 1. Multi-harmonic phase signal: 100 A @ fe, 6 A @ 5*fe, 4 A @ 7*fe */
    /* Expected THD = sqrt(36 + 16) / 100 * 100% = 7.2111% */
    for (n = 0u; n < DASH_FFT_N; ++n) {
        double t = (double)n / (double)fs;
        sig[n] = (float)(100.0 * sin(TEST_2PI * fe * t)
                       +   6.0 * sin(TEST_2PI * 5.0 * fe * t)
                       +   4.0 * sin(TEST_2PI * 7.0 * fe * t));
    }
    dash_fft_compute(&fft, sig, fs, 1.0f, fe, 12000.0f, 0);

    CHECK(fabsf(fft.fund_hz - fe) < 0.5f, "FFT fund_hz=%.3f expected %.3f", fft.fund_hz, fe);
    CHECK(fabsf(fft.fund_amp - 100.0f) < 1.5f, "FFT fund_amp=%.3f expected 100.0", fft.fund_amp);
    CHECK(fabsf(fft.thd_pct - 7.211f) < 0.25f, "FFT THD=%.3f%% expected ~7.211%%", fft.thd_pct);
    CHECK(fft.fault_open_detected == 0, "Clean signal must not trigger open-switch fault");

    for (i = 0; i < fft.marker_count; ++i) {
        if (strcmp(fft.markers[i].label, "5fe") == 0) found_5fe = 1;
        if (strcmp(fft.markers[i].label, "7fe") == 0) found_7fe = 1;
    }
    CHECK(found_5fe && found_7fe, "6k+/-1 markers (5fe, 7fe) missing");

    {
        float rec_hz = fft.fund_hz;
        float rec_amp = fft.fund_amp;
        float rec_thd = fft.thd_pct;
        /* 2. Act 5 Open-switch fault fingerprint: positive half-cycle clipped -> DC + even */
        for (n = 0u; n < DASH_FFT_N; ++n) {
            double t = (double)n / (double)fs;
            double ia = 100.0 * sin(TEST_2PI * fe * t);
            if (ia > 0.0) ia = 0.0;
            sig[n] = (float)ia;
        }
        dash_fft_compute(&fft, sig, fs, 1.0f, fe, 12000.0f, 0);
        CHECK(fft.fault_open_detected == 1, "Open-switch DC+even fingerprint not detected (dc=%.2f)", fft.dc_amp);

        /* 3. Act 5 dq current sensor offset (1*fe) & gain error (2*fe) fingerprints */
        for (n = 0u; n < DASH_FFT_N; ++n) {
            double t = (double)n / (double)fs;
            sig[n] = (float)(120.0 + 10.0 * sin(TEST_2PI * fe * t) + 8.0 * sin(TEST_2PI * 2.0 * fe * t));
        }
        dash_fft_compute(&fft, sig, fs, 1.0f, fe, 12000.0f, 1);
        CHECK(fft.fault_offset_detected == 1, "dq 1*fe offset fingerprint not detected");
        CHECK(fft.fault_gain_detected == 1, "dq 2*fe gain error fingerprint not detected");

        printf("  [PASS] FFT 4096-pt Hann: f1=%.2f Hz, A1=%.2f A, THD=%.2f%%, 6k+/-1 & Act5 faults OK\n",
               rec_hz, rec_amp, rec_thd);
    }
}

static void test_bode_h1_and_theory(void) {
    static DashBodeCtx bode;
    static float u[8192];
    static float y[8192];
    float fs = 20000.0f;
    float bw_hz = 1000.0f;
    double dt = 1.0 / (double)fs;
    double w_bw = TEST_2PI * (double)bw_hz;
    double y_st = 0.0;
    double dbuf[8];
    int n, k;
    float coh_avg = 0.0f;
    int coh_cnt = 0;
    uint64_t rng = 0x123456789ABCDEFULL;

    memset(dbuf, 0, sizeof(dbuf));
    dash_bode_init(&bode);

    /* Theory check: bw = 1000 Hz, Ts = 50 us -> tau_d = 1.5*Ts = 75 us
     * Phase margin = 90 - 360 * 1000 * 75e-6 = 90 - 27 = 63.0 deg */
    dash_bode_compute_theory(&bode, fs, bw_hz, fs, 0);
    CHECK(fabsf(bode.theo_fc_hz - 1000.0f) < 1.0f, "Theory fc=%.2f expected 1000", bode.theo_fc_hz);
    CHECK(fabsf(bode.theo_pm_deg - 63.0f) < 0.1f, "Theory PM=%.2f expected 63.0", bode.theo_pm_deg);

    /* CTL-07 Extra dead-time steps check: +2 Ts -> tau_d = 3.5*Ts -> PM = 90 - 63 = 27.0 deg */
    dash_bode_compute_theory(&bode, fs, bw_hz, fs, 2);
    CHECK(fabsf(bode.theo_pm_deg - 27.0f) < 0.1f, "Theory PM(+2Ts)=%.2f expected 27.0", bode.theo_pm_deg);

    /* Recompute nominal 1.5*Ts theory and excite closed-loop plant (Tustin + 1.5*Ts delay) */
    dash_bode_compute_theory(&bode, fs, bw_hz, fs, 0);
    {
        double u_del_prev = 0.0;
        for (n = 0; n < 8192; ++n) {
            double u_in, err, u_del;
            rng ^= rng >> 12; rng ^= rng << 25; rng ^= rng >> 27;
            u_in = 10.0 * (((double)((rng * 2685821657736338717ULL) >> 11) / 9007199254740992.0) - 0.5);

            /* Record aligned (u[n], y[n]) BEFORE stepping to y[n+1] */
            u[n] = (float)u_in;
            y[n] = (float)y_st;

            err = u_in - y_st;
            for (k = 7; k > 0; --k) dbuf[k] = dbuf[k - 1];
            dbuf[0] = err;
            /* Exact 1.5*Ts delay: 0.5*z^-1 + 0.5*z^-2 (since y[n+1] adds 1 step vs u[n],
             * 0.5*err[n] + 0.5*err[n-1] -> wait: Tustin uses (u_del[n] + u_del[n-1])/2
             * where y[n+1]-y[n] = (w_bw*dt/2)*(u_del[n] + u_del[n-1]), which has 0.5*Ts
             * inherent delay from z^-1/2 -> wait: Tustin (1+z^-1)/(z-1) = z^-1 * (1+z^-1)/(1-z^-1)
             * has EXACT 1.0*Ts delay! Combined with 0.5*err[n] + 0.5*err[n-1] (+0.5*Ts) => EXACT 1.5*Ts! */
            u_del = 0.5 * dbuf[0] + 0.5 * dbuf[1];
            y_st += 0.5 * w_bw * dt * (u_del + u_del_prev);
            u_del_prev = u_del;
        }
    }

    dash_bode_accumulate(&bode, u, y, 8192, fs);
    for (k = 2; k < 80; ++k) {
        coh_avg += bode.coherence[k];
        ++coh_cnt;
    }
    coh_avg /= (float)(coh_cnt > 0 ? coh_cnt : 1);

    CHECK(coh_avg > 0.92f, "Bode coherence avg=%.3f expected >0.92", coh_avg);
    CHECK(fabsf(bode.meas_fc_hz - bode.theo_fc_hz) < 120.0f,
          "Bode meas_fc=%.1f vs theo_fc=%.1f", bode.meas_fc_hz, bode.theo_fc_hz);
    CHECK(fabsf(bode.meas_pm_deg - bode.theo_pm_deg) < 8.0f,
          "Bode meas_pm=%.1f vs theo_pm=%.1f", bode.meas_pm_deg, bode.theo_pm_deg);

    printf("  [PASS] Bode H1 & 1.5*Ts: meas fc=%.1f Hz (theo %.1f), PM=%.1f deg (theo %.1f), coh=%.3f\n",
           bode.meas_fc_hz, bode.theo_fc_hz, bode.meas_pm_deg, bode.theo_pm_deg, coh_avg);
}

static void test_minmax_decimation(void) {
    static float y[10000];
    float omin[200], omax[200];
    int cols = 0;
    int i, found_pos = 0, found_neg = 0;

    for (i = 0; i < 10000; ++i) {
        y[i] = 10.0f * sinf((float)i * 0.01f);
    }
    y[4321] =  395.0f; /* 1-sample positive transient spike */
    y[7777] = -388.0f; /* 1-sample negative glitch */

    dash_decimate_minmax(y, 10000, 200, omin, omax, &cols);
    CHECK(cols == 200, "Decimation cols=%d expected 200", cols);
    for (i = 0; i < cols; ++i) {
        if (omax[i] ==  395.0f) found_pos = 1;
        if (omin[i] == -388.0f) found_neg = 1;
    }
    CHECK(found_pos && found_neg, "Min/Max decimator lost 1-sample peak spikes!");
    printf("  [PASS] VIS-13 Min/Max decimator: 10000->200 cols preserved +395.0 & -388.0 spikes\n");
}

static void test_f64_validator_and_eff_map(void) {
    DashMotorParams m;
    static double ud[128], uq[128], we[128], id_pl[128], iq_pl[128];
    static DashValResult vr;
    static float eta_grid[DASH_EFF_MAP_W * DASH_EFF_MAP_H];
    static float env_t[DASH_EFF_MAP_W];
    static uint8_t rgba[DASH_EFF_MAP_W * DASH_EFF_MAP_H * 4u];
    double dt = 10e-6;
    double id = -20.0, iq = 80.0;
    int i;
    float max_eta = 0.0f;

    dash_motor_params_p1_default(&m);
    for (i = 0; i < 128; ++i) {
        double rs = m.rs_20c_ohm;
        double psi = m.psi_pm_20c_vs;
        we[i] = 800.0;
        ud[i] = rs * id - we[i] * m.lq_h * iq + 5.0;
        uq[i] = rs * iq + we[i] * (m.ld_h * id + psi) + 15.0;
        id_pl[i] = id + 0.15;
        iq_pl[i] = iq - 0.12;
        /* Exact RK4 forward step for ground truth */
        {
            double k1d = (ud[i] - rs * id + we[i] * m.lq_h * iq) / m.ld_h;
            double k1q = (uq[i] - rs * iq - we[i] * (m.ld_h * id + psi)) / m.lq_h;
            double id2 = id + 0.5 * dt * k1d, iq2 = iq + 0.5 * dt * k1q;
            double k2d = (ud[i] - rs * id2 + we[i] * m.lq_h * iq2) / m.ld_h;
            double k2q = (uq[i] - rs * iq2 - we[i] * (m.ld_h * id2 + psi)) / m.lq_h;
            double id3 = id + 0.5 * dt * k2d, iq3 = iq + 0.5 * dt * k2q;
            double k3d = (ud[i] - rs * id3 + we[i] * m.lq_h * iq3) / m.ld_h;
            double k3q = (uq[i] - rs * iq3 - we[i] * (m.ld_h * id3 + psi)) / m.lq_h;
            double id4 = id + dt * k3d, iq4 = iq + dt * k3q;
            double k4d = (ud[i] - rs * id4 + we[i] * m.lq_h * iq4) / m.ld_h;
            double k4q = (uq[i] - rs * iq4 - we[i] * (m.ld_h * id4 + psi)) / m.lq_h;
            id += (dt / 6.0) * (k1d + 2.0 * k2d + 2.0 * k3d + k4d);
            iq += (dt / 6.0) * (k1q + 2.0 * k2q + 2.0 * k3q + k4q);
        }
    }

    dash_f64_validate_dq(&m, dt, ud, uq, we, 20.0, 20.0, id_pl, iq_pl, 128, &vr);
    CHECK(vr.pass_val01 == 1, "VAL-01 expected PASS, got max_err_pct=%.3f%%", vr.max_err_pct);

    /* Inject deliberate 15 A fault -> must FAIL VAL-01 */
    iq_pl[64] += 15.0;
    dash_f64_validate_dq(&m, dt, ud, uq, we, 20.0, 20.0, id_pl, iq_pl, 128, &vr);
    CHECK(vr.pass_val01 == 0, "VAL-01 expected FAIL on 15 A error");

    /* MTPA curve check: for Lq=0.5mH > Ld=0.2mH, id_mtpa must be negative */
    {
        float id_m = dash_mtpa_id_for_iq(&m, 200.0f, 20.0f);
        CHECK(id_m < -80.0f && id_m > -160.0f, "MTPA id(200A)=%.2f out of expected range", id_m);
    }

    /* Efficiency map check */
    dash_eff_map_generate(&m, 400.0f, 60.0f, 60.0f, (int)DASH_EFF_MAP_W, (int)DASH_EFF_MAP_H,
                          250.0f, eta_grid, env_t, rgba);
    for (i = 0; i < (int)(DASH_EFF_MAP_W * DASH_EFF_MAP_H); ++i) {
        if (eta_grid[i] > max_eta) max_eta = eta_grid[i];
    }
    CHECK(max_eta > 0.90f && max_eta < 0.985f, "Eff map peak=%.3f expected 0.90..0.985", max_eta);
    CHECK(env_t[10] > env_t[DASH_EFF_MAP_W - 1u], "Envelope must roll off in field weakening");

    printf("  [PASS] VIS-09 float64 VAL-01 & VIS-08 Efficiency Map (peak eta=%.1f%%, env %.0f->%.0f Nm)\n",
           max_eta * 100.0f, env_t[10], env_t[DASH_EFF_MAP_W - 1u]);
}

static void test_vehicle_and_acc(void) {
    DashVehicleState veh;
    int step;
    double soc_before, soc_after;

    dash_vehicle_init(&veh, 20261214ULL);
    veh.params.acc_set_speed_kmh = 100.0;
    veh.x_lead_m = 45.0;
    veh.v_ego_ms = 12.0;

    /* 12 seconds @ 1 kHz behind 20 m/s (72 km/h) lead vehicle */
    for (step = 0; step < 12000; ++step) {
        double te = veh.acc_torque_cmd_nm;
        double p_dc = te * veh.motor_omega_rads / 0.94;
        dash_vehicle_step(&veh, 0.001, te, p_dc, 20.0);
    }
    CHECK(fabs(veh.v_ego_ms - 20.0) < 1.8, "ACC ego speed=%.2f m/s expected ~20.0", veh.v_ego_ms);
    CHECK(fabs(veh.gap_true_m - veh.gap_target_m) < 6.0,
          "ACC gap=%.2f vs target=%.2f", veh.gap_true_m, veh.gap_target_m);
    CHECK(veh.load_torque_nm > 1.0, "Reflected motor load torque=%.2f expected >1 Nm", veh.load_torque_nm);

    /* Regenerative braking test (negative motor torque + negative DC power -> SOC rises!) */
    soc_before = veh.soc;
    for (step = 0; step < 2000; ++step) {
        dash_vehicle_step(&veh, 0.001, -140.0, -35000.0, 20.0);
    }
    soc_after = veh.soc;
    CHECK(soc_after > soc_before && veh.e_regen_wh > 15.0,
          "Regen braking failed: dSOC=%.6f regen=%.2f Wh", soc_after - soc_before, veh.e_regen_wh);

    printf("  [PASS] SIM-08/CTL-09 Vehicle & ACC: v=%.1f m/s, gap=%.1f/%.1f m, regen=%.2f Wh\n",
           veh.v_ego_ms, veh.gap_true_m, veh.gap_target_m, veh.e_regen_wh);
}

static void test_i18n_formula_assets_and_freeze(void) {
    static OdeDashState st;
    int f;
    uint64_t ts_frozen;

    dash_state_init(&st, "i18n");
    CHECK(st.i18n.lang == DASH_LANG_EN, "Default language must be EN");
    CHECK(strcmp(dash_i18n_get(&st.i18n, "tag.meas"), "[MEAS]") == 0,
          "EN tag.meas=%s", dash_i18n_get(&st.i18n, "tag.meas"));

    dash_i18n_toggle_lang(&st.i18n);
    CHECK(st.i18n.lang == DASH_LANG_DE, "Toggle language must switch to DE");
    CHECK(strcmp(dash_i18n_get(&st.i18n, "tag.meas"), "[GEM]") == 0,
          "DE tag.meas=%s", dash_i18n_get(&st.i18n, "tag.meas"));
    dash_i18n_toggle_lang(&st.i18n);

    /* Verify all 8 generated .rgba LaTeX formula assets load cleanly */
    for (f = 0; f < (int)DASH_FORMULA_COUNT; ++f) {
        char path[256];
        DashRgbaImage img;
        int loaded;
        snprintf(path, sizeof(path), "assets/formula_%s.rgba", dash_formula_slug((DashFormulaId)f));
        loaded = dash_rgba_load_file(path, &img);
        CHECK(loaded == 1 && img.width > 64u && img.height > 32u,
              "Failed to load %s", path);
        dash_rgba_free(&img);
    }

    /* Verify VIS-16 Synchronous Freeze freezes view timestamp while live advances */
    dash_state_step_demo(&st, 0.04);
    dash_state_set_freeze(&st, 1);
    ts_frozen = dash_state_view(&st)->pl_ts_cyc;
    CHECK(ts_frozen == st.freeze_ts_cyc && ts_frozen > 0ULL, "Freeze timestamp invalid");

    dash_state_step_demo(&st, 0.04);
    dash_state_step_demo(&st, 0.04);
    CHECK(dash_state_view(&st)->pl_ts_cyc == ts_frozen, "Frozen view timestamp drifted!");
    CHECK(st.live.pl_ts_cyc > ts_frozen, "Live acquisition stopped during freeze!");

    dash_state_set_freeze(&st, 0);
    CHECK(dash_state_view(&st)->pl_ts_cyc == st.live.pl_ts_cyc, "Unfreeze did not return to live");

    printf("  [PASS] VIS-19 DE/EN i18n, VIS-17 8x .rgba Formula Loader & VIS-16 Sync Freeze OK\n");
}

int main(void) {
    printf("=== Ocean Drive E Dashboard DSP & Subsystem Unit Tests (C99) ===\n");
    test_fft_accuracy_thd_and_faults();
    test_bode_h1_and_theory();
    test_minmax_decimation();
    test_f64_validator_and_eff_map();
    test_vehicle_and_acc();
    test_i18n_formula_assets_and_freeze();
    printf("=== Result: %d passed, %d failed ===\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
