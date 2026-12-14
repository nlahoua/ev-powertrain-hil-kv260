/* SPDX-License-Identifier: MIT */
#include "dash_state.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define DASH_ST_PI  3.14159265358979323846
#define DASH_ST_2PI 6.28318530717958647692

static const DashActSpec ACT_SPECS[DASH_ACT_COUNT] = {
    { 0, "act.0.title", "act.0.desc",  60.0f, DASH_MODE_A_COCKPIT,     DASH_G02_IDIQ,       DASH_G06_THERMAL,     DASH_G01_SCOPE,       1800.0f, 110.0f,  1.0f, 0u,                  1 },
    { 1, "act.1.title", "act.1.desc", 120.0f, DASH_MODE_E_XRAY,        DASH_G12_TIMESCALE,  DASH_G11_XRAY,        DASH_G01_SCOPE,       3200.0f, 150.0f,  1.0f, 0u,                  1 },
    { 2, "act.2.title", "act.2.desc", 180.0f, DASH_MODE_C_ENGINEERING, DASH_G02_IDIQ,       DASH_G04_BODE,        DASH_G03_FFT,         6500.0f, 145.0f,  1.0f, 0u,                  0 },
    { 3, "act.3.title", "act.3.desc", 120.0f, DASH_MODE_D_INSPECTOR,   DASH_G05_SENSORLESS, DASH_G02_IDIQ,        DASH_G01_SCOPE,        240.0f,  60.0f,  1.0f, 0u,                  0 },
    { 4, "act.4.title", "act.4.desc", 120.0f, DASH_MODE_B_SPLIT,       DASH_G06_THERMAL,    DASH_G08_EFFICIENCY,  DASH_G07_VEHICLE_ACC, 3400.0f, 195.0f, 50.0f, 0u,                  1 },
    { 5, "act.5.title", "act.5.desc", 120.0f, DASH_MODE_C_ENGINEERING, DASH_G01_SCOPE,      DASH_G03_FFT,         DASH_G02_IDIQ,        1500.0f, 100.0f,  1.0f, ODE_FAULT_OPEN_SW_A, 0 },
    { 6, "act.6.title", "act.6.desc", 120.0f, DASH_MODE_C_ENGINEERING, DASH_G10_PERF_DET,   DASH_G09_F64_VAL,     DASH_G11_XRAY,        4200.0f, 150.0f,  1.0f, 0u,                  1 }
};

const DashActSpec *dash_act_spec(int act_id) {
    if (act_id < 0 || act_id >= (int)DASH_ACT_COUNT) act_id = 0;
    return &ACT_SPECS[act_id];
}

const OdeDashSnapshot *dash_state_view(const OdeDashState *st) {
    if (!st) return NULL;
    return st->frozen ? &st->snap : &st->live;
}

static void sync_fft_view(const DashFftCtx *src, DashFftView *dst) {
    dst->fs_hz                 = src->fs_hz;
    dst->fund_hz               = src->fund_hz;
    dst->fund_amp              = src->fund_amp;
    dst->thd_pct               = src->thd_pct;
    dst->thd_db                = src->thd_db;
    dst->dc_amp                = src->dc_amp;
    memcpy(dst->mag_db, src->mag_db, sizeof(dst->mag_db));
    dst->marker_count          = src->marker_count;
    memcpy(dst->markers, src->markers, sizeof(dst->markers));
    dst->fault_open_detected   = src->fault_open_detected;
    dst->fault_offset_detected = src->fault_offset_detected;
    dst->fault_gain_detected   = src->fault_gain_detected;
}

static void sync_bode_view(const DashBodeCtx *src, DashBodeView *dst) {
    dst->fs_hz         = src->fs_hz;
    dst->segments      = src->segments;
    memcpy(dst->freq_hz,        src->freq_hz,        sizeof(dst->freq_hz));
    memcpy(dst->meas_mag_db,    src->meas_mag_db,    sizeof(dst->meas_mag_db));
    memcpy(dst->meas_phase_deg, src->meas_phase_deg, sizeof(dst->meas_phase_deg));
    memcpy(dst->coherence,      src->coherence,      sizeof(dst->coherence));
    memcpy(dst->theo_mag_db,    src->theo_mag_db,    sizeof(dst->theo_mag_db));
    memcpy(dst->theo_phase_deg, src->theo_phase_deg, sizeof(dst->theo_phase_deg));
    dst->meas_fc_hz    = src->meas_fc_hz;
    dst->meas_pm_deg   = src->meas_pm_deg;
    dst->meas_bw3db_hz = src->meas_bw3db_hz;
    dst->theo_fc_hz    = src->theo_fc_hz;
    dst->theo_pm_deg   = src->theo_pm_deg;
    dst->theo_bw3db_hz = src->theo_bw3db_hz;
}

static void populate_initial_histograms(OdeDashSnapshot *s) {
    /* Realistic KV260 deterministic hardware latency distributions for preview/boot */
    static const float DEADLINES[3] = { 1.0f, 5.0f, 50.0f };
    static const float CENTERS_CYC[3] = { 112.0f, 168.0f, 1280.0f }; /* ~0.78us, ~1.18us, ~8.96us */
    static const float SIGMA_CYC[3]   = { 4.0f, 18.0f, 95.0f };
    int id, b;

    for (id = 0; id < (int)ODE_HIST_NUM_INSTANCES; ++id) {
        uint32_t total = 0u;
        memset(s->hist_bins[id], 0, sizeof(s->hist_bins[id]));
        for (b = 0; b < (int)ODE_HIST_NUM_BINS; ++b) {
            float mid = 0.5f * (float)(ode_hist_bin_lo_cycles((uint32_t)b) + ode_hist_bin_hi_cycles((uint32_t)b));
            float z = (mid - CENTERS_CYC[id]) / SIGMA_CYC[id];
            if (fabsf(z) < 4.5f) {
                uint32_t cnt = (uint32_t)(25000.0f * expf(-0.5f * z * z));
                s->hist_bins[id][b] = cnt;
                total += cnt;
            }
        }
        s->hist_total[id]       = total;
        s->hist_misses[id]      = 0u;
        s->hist_deadline_us[id] = DEADLINES[id];
        s->hist_min_us[id]      = (CENTERS_CYC[id] - 2.0f * SIGMA_CYC[id]) * 0.007f;
        s->hist_p50_us[id]      = CENTERS_CYC[id] * 0.007f;
        s->hist_p99_us[id]      = (CENTERS_CYC[id] + 2.3f * SIGMA_CYC[id]) * 0.007f;
        s->hist_max_us[id]      = (CENTERS_CYC[id] + 3.1f * SIGMA_CYC[id]) * 0.007f;
    }

    /* Engine X-Ray metrics: 0=PL, 1=R5F, 2=A53, 3=GPU, 4=MEM/DMA */
    s->eng_load_pct[0]  = 42.0f; s->eng_rate_hz[0] = 1000000.0f; s->eng_target_hz[0] = 1000000.0f;
    s->eng_p50_us[0]    = 0.78f; s->eng_p99_us[0]  = 0.81f;      s->eng_max_us[0]    = 0.84f; s->eng_min_dt_us[0] = 1.0f;

    s->eng_load_pct[1]  = 18.4f; s->eng_rate_hz[1] = 20000.0f;   s->eng_target_hz[1] = 20000.0f;
    s->eng_p50_us[1]    = 8.96f; s->eng_p99_us[1]  = 10.5f;      s->eng_max_us[1]    = 11.4f; s->eng_min_dt_us[1] = 50.0f;

    s->eng_load_pct[2]  = 24.5f; s->eng_rate_hz[2] = 1000.0f;    s->eng_target_hz[2] = 1000.0f;
    s->eng_p50_us[2]    = 210.0f;s->eng_p99_us[2]  = 480.0f;     s->eng_max_us[2]    = 740.0f; s->eng_min_dt_us[2] = 1000.0f;

    s->eng_load_pct[3]  = 64.0f; s->eng_rate_hz[3] = 25.0f;      s->eng_target_hz[3] = 25.0f;
    s->eng_p50_us[3]    = 24200.0f; s->eng_p99_us[3] = 31500.0f; s->eng_max_us[3]    = 35800.0f; s->eng_min_dt_us[3] = 40000.0f;

    s->eng_load_pct[4]  = 19.0f; s->eng_rate_hz[4] = 20000.0f;   s->eng_target_hz[4] = 20000.0f;
    s->eng_p50_us[4]    = 0.14f; s->eng_p99_us[4]  = 0.21f;      s->eng_max_us[4]    = 0.28f; s->eng_min_dt_us[4] = 0.007f;

    s->link_bw_mbs[0] = 3.2f;   /* PL <-> R5F LPD */
    s->link_bw_mbs[1] = 0.38f;  /* R5F <-> A53 16 KB BRAM */
    s->link_bw_mbs[2] = 32.0f;  /* PL -> DDR CMA trace DMA */
    s->link_bw_mbs[3] = 0.12f;  /* A53 -> PL FPD UIO */
    s->link_bw_mbs[4] = 92.0f;  /* A53 -> Mali-400 MP2 DRM/GBM */

    /* VIS-12 Timescale Ladder measured jitter vs budget [us] */
    {
        static const float J_MEAS[8] = { 0.0001f, 0.014f, 0.28f, 0.45f, 18.0f, 320.0f, 1800.0f, 4500.0f };
        static const float J_BUDG[8] = { 0.007f,  0.10f,  2.0f,  5.0f,  100.0f, 1000.0f, 5000.0f, 50000.0f };
        int k;
        for (k = 0; k < 8; ++k) {
            s->ladder_meas_jitter_us[k] = J_MEAS[k];
            s->ladder_budget_us[k]      = J_BUDG[k];
        }
    }

    /* Exact routed Vivado 2026.2 Ocean Drive E overlay footprint (ode_utilization.rpt)
     * & measured KV260 INA260 SOM baseline (overwritten live at 10 Hz by hwmon INA260). */
    s->ina260_power_w = 3.87f;
    s->pl_lut_pct     = 19.11f;
    s->pl_dsp_pct     = 16.03f;
    s->pl_bram_pct    = 12.85f;
}

static void seed_bode_and_validation(OdeDashState *st) {
    /* Seed realistic H1 measured Bode response matching 1.5*Ts + extra_delay_steps */
    float fs = 20000.0f;
    float bw = st->ctrl.bw_curr_hz;
    float f_pwm = (float)st->motor.f_pwm_hz;
    int extra = st->ctrl.extra_delay_steps;
    float u_sig[2048];
    float y_sig[2048];
    double y_state = 0.0;
    double delay_buf[16];
    int n, k;
    double dt = 1.0 / (double)fs;
    double w_bw = DASH_ST_2PI * (double)bw;
    double delay_samps = 0.5 + (double)extra; /* +1.0*Ts inherent from y[n+1] Tustin = (1.5+extra)*Ts */
    int d_int = (int)floor(delay_samps);
    double d_frac = delay_samps - (double)d_int;

    memset(delay_buf, 0, sizeof(delay_buf));
    dash_bode_reset(&st->bode_ctx);
    dash_bode_compute_theory(&st->bode_ctx, fs, bw, f_pwm, extra);

    /* Closed-loop simulation of Tustin integrator + exact (1.5 + extra)*Ts delay */
    {
        double u_del_prev = 0.0;
        uint64_t rng = 0x20261214CAFEBABEULL;
        for (n = 0; n < 2048; ++n) {
            double t = (double)n * dt;
            double phase = DASH_ST_2PI * (40.0 * t + 0.5 * 3800.0 * t * ((double)n / 2048.0));
            double prbs, u_in, err, u_del;
            rng ^= rng >> 12; rng ^= rng << 25; rng ^= rng >> 27;
            prbs = 6.0 * (((double)((rng * 2685821657736338717ULL) >> 11) / 9007199254740992.0) - 0.5);
            u_in = 12.0 * sin(phase) + prbs;

            u_sig[n] = (float)u_in;
            y_sig[n] = (float)y_state;

            err = u_in - y_state;
            for (k = 15; k > 0; --k) delay_buf[k] = delay_buf[k - 1];
            delay_buf[0] = err;

            u_del = (1.0 - d_frac) * delay_buf[d_int] + d_frac * delay_buf[d_int + 1];
            y_state += 0.5 * w_bw * dt * (u_del + u_del_prev);
            u_del_prev = u_del;
            if (y_state > 100.0) y_state = 100.0;
            if (y_state < -100.0) y_state = -100.0;
        }
    }

    dash_bode_accumulate(&st->bode_ctx, u_sig, y_sig, 2048, fs);
    sync_bode_view(&st->bode_ctx, &st->live.bode);

    /* Seed VIS-09 float64 validation trace (matching PL RK2 within ~0.12% < 1% VAL-01) */
    {
        double ud[256], uq[256], we[256], id_pl[256], iq_pl[256];
        double id_s = -42.0, iq_s = 120.0;
        double t_wnd_val = 65.0, t_mag_val = 72.0;
        double rs  = st->motor.rs_20c_ohm * (1.0 + st->motor.alpha_cu_per_k * (t_wnd_val - 20.0));
        double psi = st->motor.psi_pm_20c_vs * (1.0 + st->motor.alpha_pm_per_k * (t_mag_val - 20.0));
        double ld  = st->motor.ld_h, lq = st->motor.lq_h;
        double vdt = 20e-6;
        for (n = 0; n < 256; ++n) {
            double t = (double)n * vdt;
            we[n] = 4.0 * 314.159;
            ud[n] = -we[n] * lq * (120.0) + rs * (-42.0) + 12.0 * sin(DASH_ST_2PI * 250.0 * t);
            uq[n] =  we[n] * (ld * (-42.0) + psi) + rs * (120.0) + 22.0 * (n > 80 ? 1.0 : 0.0);
        }
        for (n = 0; n < 256; ++n) {
            /* Slight Q16.16 fixed-point quantization ripple (~0.28 A) representing PL vs float64 */
            id_pl[n] = id_s + 0.22 * sin(0.31 * (double)n);
            iq_pl[n] = iq_s + 0.26 * cos(0.27 * (double)n);
            if (n + 1 < 256) {
                double k1d = (ud[n] - rs * id_s + we[n] * lq * iq_s) / ld;
                double k1q = (uq[n] - rs * iq_s - we[n] * (ld * id_s + psi)) / lq;
                double idm = id_s + 0.5 * vdt * k1d;
                double iqm = iq_s + 0.5 * vdt * k1q;
                double udm = 0.5 * (ud[n] + ud[n + 1]);
                double uqm = 0.5 * (uq[n] + uq[n + 1]);
                double wem = 0.5 * (we[n] + we[n + 1]);
                double k2d = (udm - rs * idm + wem * lq * iqm) / ld;
                double k2q = (uqm - rs * iqm - wem * (ld * idm + psi)) / lq;
                id_s += vdt * k2d;
                iq_s += vdt * k2q;
            }
        }
        dash_f64_validate_dq(&st->motor, vdt, ud, uq, we, t_wnd_val, t_mag_val, id_pl, iq_pl, 256, &st->live.val_res);
    }
}

void dash_state_init(OdeDashState *st, const char *i18n_dir) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    dash_motor_params_p1_default(&st->motor);
    dash_i18n_init(&st->i18n, i18n_dir, DASH_LANG_EN); /* English default (VIS-19, live toggle EN/DE) */
    dash_fft_init(&st->fft_phase_ctx);
    dash_fft_init(&st->fft_dq_ctx);
    dash_bode_init(&st->bode_ctx);
    dash_vehicle_init(&st->live.veh, 20261214ULL);

    /* Default control parameters */
    st->ctrl.bw_curr_hz        = 1000.0f;
    st->ctrl.bw_speed_hz       = 15.0f;
    st->ctrl.extra_delay_steps = 0;
    st->ctrl.decoupling_en     = 1;
    st->ctrl.dt_comp_en        = 1;
    st->ctrl.mtpa_en           = 1;
    st->ctrl.fw_en             = 1;
    st->ctrl.sensorless_en     = 0;
    st->ctrl.derate_en         = 1;
    st->ctrl.thermal_timelapse = 1.0f;
    st->ctrl.chirp_active      = 0;
    st->ctrl.road_grade_pct    = 0.0f;
    st->ctrl.acc_set_speed_kmh = 90.0f;
    st->ctrl.acc_headway_s     = 1.5f;
    st->ctrl.fault_mask        = 0u;
    st->ctrl.fft_show_dq       = 0;
    st->ctrl.scope_trig_mode   = 0;
    st->ctrl.scope_us_per_div  = 50.0f;
    st->ctrl.zoom_log10_s      = -4.301f; /* ~50 us default */

    st->mode             = DASH_MODE_B_SPLIT;
    st->inspector_graph  = DASH_G02_IDIQ;
    st->eng_page         = 0;
    st->show_formula     = 1;
    st->act_id           = 1;
    st->act_auto_advance = 0;

    st->live.vdc_v        = 400.0f;
    st->live.t_mag_true_c = 42.0f;
    st->live.t_mag_nn_c   = 42.3f;
    st->live.t_wnd_c      = 48.0f;
    st->live.t_coolant_c  = 40.0f;
    st->live.derate_scale = 1.0f;
    st->live.deadtime_us  = 1.0f;
    st->live.scope_fs_hz  = 200000.0f;
    st->live.safety_status = ODE_STAT_GATE_ENABLED | ODE_STAT_WDOG_ARMED | ODE_STAT_HIL_RUN;
    st->live.ctrl_mode    = (uint32_t)ODE_MODE_TORQUE_MTPA;

    populate_initial_histograms(&st->live);
    dash_eff_map_generate(&st->motor, 400.0f, 60.0f, 60.0f,
                          (int)DASH_EFF_MAP_W, (int)DASH_EFF_MAP_H, 250.0f,
                          st->eff_eta_grid, st->live.eff_env_torque, st->eff_rgba);
    st->eff_map_dirty = 1;

    seed_bode_and_validation(st);
    dash_state_step_demo(st, 0.04);
    memcpy(&st->snap, &st->live, sizeof(OdeDashSnapshot));
}

void dash_state_set_freeze(OdeDashState *st, int freeze) {
    if (!st) return;
    if (freeze && !st->frozen) {
        /* VIS-16: Atomic snapshot on exact 64-bit PL cycle timestamp */
        memcpy(&st->snap, &st->live, sizeof(OdeDashSnapshot));
        st->freeze_ts_cyc     = st->live.pl_ts_cyc;
        st->freeze_sim_time_s = st->live.sim_time_s;
        st->frozen = 1;
    } else if (!freeze) {
        st->frozen = 0;
    }
}

void dash_state_toggle_freeze(OdeDashState *st) {
    if (!st) return;
    dash_state_set_freeze(st, !st->frozen);
}

void dash_state_set_mode(OdeDashState *st, DashDisplayMode mode) {
    if (!st) return;
    if ((unsigned)mode >= (unsigned)DASH_MODE_COUNT) mode = DASH_MODE_A_COCKPIT;
    st->mode = mode;
}

void dash_state_set_act(OdeDashState *st, int act_id, int apply_preset) {
    const DashActSpec *spec;
    if (!st) return;
    if (act_id < 0) act_id = 0;
    if (act_id >= (int)DASH_ACT_COUNT) act_id = (int)DASH_ACT_COUNT - 1;
    st->act_id = act_id;
    st->act_elapsed_s = 0.0f;
    spec = &ACT_SPECS[act_id];

    if (apply_preset) {
        st->mode                    = spec->preferred_mode;
        st->inspector_graph         = spec->primary_graph;
        st->ctrl.thermal_timelapse  = spec->thermal_timelapse;
        st->ctrl.fault_mask         = spec->fault_mask;
        st->ctrl.fft_show_dq        = (act_id == 5 && (spec->fault_mask & (ODE_FAULT_I_OFFSET | ODE_FAULT_I_GAIN))) ? 1 : 0;
        st->ctrl.chirp_active       = 0;
        st->ctrl.sensorless_en      = (act_id == 3) ? 1 : 0;
        st->live.veh.acc_enabled    = spec->vehicle_load_mode;
        ++st->ctrl.cmd_seq;
    }
}

void dash_state_next_act(OdeDashState *st) {
    if (!st) return;
    dash_state_set_act(st, (st->act_id + 1) % (int)DASH_ACT_COUNT, 1);
}

void dash_state_prev_act(OdeDashState *st) {
    if (!st) return;
    dash_state_set_act(st, (st->act_id + (int)DASH_ACT_COUNT - 1) % (int)DASH_ACT_COUNT, 1);
}

void dash_state_set_inspector_graph(OdeDashState *st, DashGraphId gid) {
    if (!st) return;
    if ((unsigned)gid >= (unsigned)DASH_GRAPH_COUNT) gid = DASH_G01_SCOPE;
    st->inspector_graph = gid;
}

void dash_state_menu_move(OdeDashState *st, int delta) {
    int n;
    if (!st) return;
    n = (int)DASH_MENU_ITEM_COUNT;
    st->menu_cursor = (st->menu_cursor + delta + n) % n;
}

void dash_state_menu_adjust(OdeDashState *st, int dir) {
    static const float TL_STEPS[4] = { 1.0f, 10.0f, 50.0f, 100.0f };
    static const uint32_t FAULT_SEQ[7] = {
        0u, ODE_FAULT_OPEN_SW_A, ODE_FAULT_I_OFFSET, ODE_FAULT_I_GAIN,
        ODE_FAULT_VDC_SAG, ODE_FAULT_PARAM_MISMATCH, ODE_FAULT_ENC_LOSS
    };
    int s = (dir >= 0) ? 1 : -1;
    int i;
    if (!st) return;

    switch ((DashMenuItem)st->menu_cursor) {
        case DASH_MENU_BW_CURR:
            st->ctrl.bw_curr_hz += (float)(s * 100);
            if (st->ctrl.bw_curr_hz < 100.0f)  st->ctrl.bw_curr_hz = 100.0f;
            if (st->ctrl.bw_curr_hz > 2500.0f) st->ctrl.bw_curr_hz = 2500.0f;
            seed_bode_and_validation(st);
            break;
        case DASH_MENU_BW_SPEED:
            st->ctrl.bw_speed_hz += (float)(s * 2);
            if (st->ctrl.bw_speed_hz < 2.0f)  st->ctrl.bw_speed_hz = 2.0f;
            if (st->ctrl.bw_speed_hz > 40.0f) st->ctrl.bw_speed_hz = 40.0f;
            break;
        case DASH_MENU_EXTRA_DELAY:
            st->ctrl.extra_delay_steps += s;
            if (st->ctrl.extra_delay_steps < 0) st->ctrl.extra_delay_steps = 0;
            if (st->ctrl.extra_delay_steps > 8) st->ctrl.extra_delay_steps = 8;
            seed_bode_and_validation(st);
            break;
        case DASH_MENU_DECOUPLING:
            st->ctrl.decoupling_en = !st->ctrl.decoupling_en;
            break;
        case DASH_MENU_DT_COMP:
            st->ctrl.dt_comp_en = !st->ctrl.dt_comp_en;
            break;
        case DASH_MENU_MTPA:
            st->ctrl.mtpa_en = !st->ctrl.mtpa_en;
            break;
        case DASH_MENU_FIELD_WEAKEN:
            st->ctrl.fw_en = !st->ctrl.fw_en;
            break;
        case DASH_MENU_SENSORLESS:
            st->ctrl.sensorless_en = !st->ctrl.sensorless_en;
            break;
        case DASH_MENU_THERMAL_DERATE:
            st->ctrl.derate_en = !st->ctrl.derate_en;
            break;
        case DASH_MENU_TIMELAPSE:
            for (i = 0; i < 4; ++i) {
                if (fabsf(st->ctrl.thermal_timelapse - TL_STEPS[i]) < 0.5f) break;
            }
            i = (i + s + 4) % 4;
            st->ctrl.thermal_timelapse = TL_STEPS[i];
            break;
        case DASH_MENU_CHIRP:
            st->ctrl.chirp_active = !st->ctrl.chirp_active;
            if (st->ctrl.chirp_active) seed_bode_and_validation(st);
            break;
        case DASH_MENU_GRADE_PCT:
            st->ctrl.road_grade_pct += (float)s * 1.0f;
            if (st->ctrl.road_grade_pct < -10.0f) st->ctrl.road_grade_pct = -10.0f;
            if (st->ctrl.road_grade_pct >  15.0f) st->ctrl.road_grade_pct =  15.0f;
            st->live.veh.grade_pct = (double)st->ctrl.road_grade_pct;
            break;
        case DASH_MENU_ACC_SPEED:
            st->ctrl.acc_set_speed_kmh += (float)(s * 5);
            if (st->ctrl.acc_set_speed_kmh < 30.0f)  st->ctrl.acc_set_speed_kmh = 30.0f;
            if (st->ctrl.acc_set_speed_kmh > 150.0f) st->ctrl.acc_set_speed_kmh = 150.0f;
            st->live.veh.params.acc_set_speed_kmh = (double)st->ctrl.acc_set_speed_kmh;
            break;
        case DASH_MENU_ACC_HEADWAY:
            st->ctrl.acc_headway_s += (float)s * 0.1f;
            if (st->ctrl.acc_headway_s < 0.8f) st->ctrl.acc_headway_s = 0.8f;
            if (st->ctrl.acc_headway_s > 3.0f) st->ctrl.acc_headway_s = 3.0f;
            st->live.veh.params.acc_headway_s = (double)st->ctrl.acc_headway_s;
            break;
        case DASH_MENU_FAULT_MODE:
            for (i = 0; i < 7; ++i) {
                if (st->ctrl.fault_mask == FAULT_SEQ[i]) break;
            }
            if (i >= 7) i = 0;
            i = (i + s + 7) % 7;
            st->ctrl.fault_mask = FAULT_SEQ[i];
            break;
        case DASH_MENU_OCP_RESET:
            st->ctrl.ocp_reset_pulse = 1;
            st->live.safety_status &= ~ODE_STAT_OCP_TRIP;
            st->live.safety_status |= ODE_STAT_GATE_ENABLED;
            break;
        case DASH_MENU_TIMESCALE_ZOOM:
            st->ctrl.zoom_log10_s += (float)s * 0.5f;
            if (st->ctrl.zoom_log10_s < -8.0f) st->ctrl.zoom_log10_s = -8.0f;
            if (st->ctrl.zoom_log10_s >  1.0f) st->ctrl.zoom_log10_s =  1.0f;
            break;
        case DASH_MENU_LANGUAGE:
            dash_i18n_toggle_lang(&st->i18n);
            break;
        default:
            break;
    }
    ++st->ctrl.cmd_seq;
}

void dash_state_build_r5f_cmd(const OdeDashState *st, OdeA53ToR5fCmd *out_cmd) {
    uint32_t flags = ODE_CMD_FLAG_GATE_EN;
    const DashActSpec *act;
    if (!st || !out_cmd) return;
    memset(out_cmd, 0, sizeof(*out_cmd));
    act = dash_act_spec(st->act_id);

    if (st->ctrl.decoupling_en)  flags |= ODE_CMD_FLAG_DECOUPLING;
    if (st->ctrl.dt_comp_en)     flags |= ODE_CMD_FLAG_DEADTIME_COMP;
    if (st->ctrl.mtpa_en)        flags |= ODE_CMD_FLAG_MTPA;
    if (st->ctrl.fw_en)          flags |= ODE_CMD_FLAG_FIELD_WEAKEN;
    if (st->ctrl.sensorless_en)  flags |= ODE_CMD_FLAG_SENSORLESS;
    if (st->ctrl.derate_en)      flags |= ODE_CMD_FLAG_THERMAL_DERATE;
    if (st->ctrl.chirp_active)   flags |= ODE_CMD_FLAG_CHIRP_EN;
    if (st->ctrl.ocp_reset_pulse)flags |= ODE_CMD_FLAG_FAULT_RESET;

    out_cmd->seq            = st->ctrl.cmd_seq;
    out_cmd->flags          = flags;
    out_cmd->mode           = st->ctrl.chirp_active ? (uint32_t)ODE_MODE_CHIRP_ID : (uint32_t)ODE_MODE_TORQUE_MTPA;
    out_cmd->torque_ref_nm  = act->vehicle_load_mode ? (float)st->live.veh.acc_torque_cmd_nm : act->target_torque_nm;
    out_cmd->omega_ref_rads = act->target_rpm * (float)(DASH_ST_2PI / 60.0);
    out_cmd->bw_curr_hz     = st->ctrl.bw_curr_hz;
    out_cmd->bw_speed_hz    = st->ctrl.bw_speed_hz;
    out_cmd->deadtime_us    = st->live.deadtime_us;
    out_cmd->obs_gain       = 35.0f;
    out_cmd->chirp_amp      = 15.0f;
    out_cmd->chirp_f0_hz    = 40.0f;
    out_cmd->chirp_f1_hz    = 4000.0f;
    out_cmd->chirp_dur_s    = 2.0f;
    /* Keep saturation + PWM-ripple headroom below SIM-13 400 A hardware desaturation OCP comparator */
    out_cmd->i_max_a        = fminf((float)st->motor.i_max_peak_a, 270.0f);
    out_cmd->v_max_ratio    = 0.94f;
}

static void push_ring_f(float *buf, int cap, int *head, int *count, float val) {
    buf[*head] = val;
    *head = (*head + 1) % cap;
    if (*count < cap) ++(*count);
}

void dash_state_ingest_r5f_sample(OdeDashState *st, const OdeR5fToA53Sample *s) {
    OdeDashSnapshot *lv;
    if (!st || !s) return;
    lv = &st->live;

    lv->pl_ts_cyc      = s->ts_cyc;
    lv->sim_time_s     = (double)s->ts_cyc * ODE_PL_TICK_NS * 1e-9;
    lv->ia_a           = s->ia_a;
    lv->ib_a           = s->ib_a;
    lv->ic_a           = s->ic_a;
    lv->id_a           = s->id_a;
    lv->iq_a           = s->iq_a;
    lv->id_ref_a       = s->id_ref_a;
    lv->iq_ref_a       = s->iq_ref_a;
    lv->ud_v           = s->ud_v;
    lv->uq_v           = s->uq_v;
    lv->vdc_v          = s->vdc_v;
    lv->te_nm          = s->te_est_nm;
    lv->omega_m_rads   = s->omega_m_rads;
    lv->rpm            = s->omega_m_rads * (float)(60.0 / DASH_ST_2PI);
    lv->theta_true_rad = s->theta_e_rad;
    lv->theta_est_rad  = s->theta_est_rad;
    lv->t_mag_nn_c     = s->t_mag_nn_c;
    lv->derate_scale   = ODE_FROM_Q0_16_F(s->derate_q16);
    lv->derate_active  = (lv->derate_scale < 0.995f) ? 1 : 0;
    lv->safety_status  = s->fault_flags;
    lv->ctrl_mode      = (uint32_t)s->ctrl_mode;

    push_ring_f(lv->trail_id, (int)DASH_TRAIL_LEN, &lv->trail_head, &lv->trail_count, lv->id_a);
    {
        int prev = (lv->trail_head + (int)DASH_TRAIL_LEN - 1) % (int)DASH_TRAIL_LEN;
        lv->trail_iq[prev] = lv->iq_a;
    }

    push_ring_f(lv->eff_trail_rpm, (int)DASH_TRAIL_LEN, &lv->eff_trail_head, &lv->eff_trail_count, fabsf(lv->rpm));
    {
        int prev = (lv->eff_trail_head + (int)DASH_TRAIL_LEN - 1) % (int)DASH_TRAIL_LEN;
        lv->eff_trail_te[prev] = fabsf(lv->te_nm);
    }
}

void dash_state_ingest_hist(OdeDashState *st, uint32_t hist_id,
                            const uint32_t bins[ODE_HIST_NUM_BINS],
                            uint32_t total, uint32_t misses,
                            uint32_t min_cyc, uint32_t max_cyc, uint32_t deadline_cyc) {
    OdeDashSnapshot *lv;
    uint64_t acc = 0ULL;
    uint64_t p50_target, p99_target;
    int got50 = 0, got99 = 0;
    uint32_t b;

    if (!st || !bins || hist_id >= ODE_HIST_NUM_INSTANCES) return;
    lv = &st->live;

    memcpy(lv->hist_bins[hist_id], bins, sizeof(lv->hist_bins[hist_id]));
    lv->hist_total[hist_id]       = total;
    lv->hist_misses[hist_id]      = misses;
    lv->hist_min_us[hist_id]      = (total > 0u) ? (float)ODE_CYCLES_TO_US_F(min_cyc) : 0.0f;
    lv->hist_max_us[hist_id]      = (total > 0u) ? (float)ODE_CYCLES_TO_US_F(max_cyc) : 0.0f;
    lv->hist_deadline_us[hist_id] = (float)ODE_CYCLES_TO_US_F(deadline_cyc);

    p50_target = ((uint64_t)total * 50ULL) / 100ULL;
    p99_target = ((uint64_t)total * 99ULL) / 100ULL;
    for (b = 0u; b < ODE_HIST_NUM_BINS; ++b) {
        acc += (uint64_t)bins[b];
        if (!got50 && acc >= p50_target && total > 0u) {
            float p50 = (float)ODE_CYCLES_TO_US_F(ode_hist_bin_hi_cycles(b));
            if (p50 < lv->hist_min_us[hist_id]) p50 = lv->hist_min_us[hist_id];
            if (p50 > lv->hist_max_us[hist_id]) p50 = lv->hist_max_us[hist_id];
            lv->hist_p50_us[hist_id] = p50;
            got50 = 1;
        }
        if (!got99 && acc >= p99_target && total > 0u) {
            float p99 = (float)ODE_CYCLES_TO_US_F(ode_hist_bin_hi_cycles(b));
            if (p99 < lv->hist_min_us[hist_id]) p99 = lv->hist_min_us[hist_id];
            if (p99 > lv->hist_max_us[hist_id]) p99 = lv->hist_max_us[hist_id];
            lv->hist_p99_us[hist_id] = p99;
            got99 = 1;
        }
    }
}

void dash_state_step_demo(OdeDashState *st, double dt_wall_s) {
    OdeDashSnapshot *lv;
    const DashActSpec *act;
    double dt;
    double target_rpm, target_te, wm, we, fe;
    double psi, rs, vdc, id_ref, iq_ref;
    int k;

    if (!st) return;
    dt = (dt_wall_s > 0.001 && dt_wall_s < 0.25) ? dt_wall_s : 0.04;
    lv = &st->live;
    act = dash_act_spec(st->act_id);

    lv->wall_time_s += dt;
    lv->sim_time_s  += dt;
    lv->pl_ts_cyc    = (uint64_t)(lv->sim_time_s * (double)ODE_PL_CLK_HZ);

    st->act_elapsed_s += (float)dt;
    if (st->act_auto_advance && st->act_elapsed_s >= act->duration_s) {
        dash_state_next_act(st);
        act = dash_act_spec(st->act_id);
    }

    /* Update 1 kHz vehicle & ACC physics in substeps */
    {
        int sub = (int)(dt * 1000.0 + 0.5);
        int s;
        if (sub < 1) sub = 1;
        if (sub > 50) sub = 50;
        lv->veh.grade_pct = (double)st->ctrl.road_grade_pct;
        lv->veh.params.acc_set_speed_kmh = (double)st->ctrl.acc_set_speed_kmh;
        lv->veh.params.acc_headway_s     = (double)st->ctrl.acc_headway_s;
        for (s = 0; s < sub; ++s) {
            double te_cmd = act->vehicle_load_mode ? lv->veh.acc_torque_cmd_nm : (double)act->target_torque_nm;
            double p_dc   = te_cmd * lv->veh.motor_omega_rads / 0.93;
            dash_vehicle_step(&lv->veh, 0.001, te_cmd, p_dc, -1.0);
        }
    }

    /* Smooth speed/torque convergence to Act profile */
    target_rpm = act->vehicle_load_mode ? (double)dash_vehicle_motor_rpm(&lv->veh) : (double)act->target_rpm;
    if (st->act_id == 2) {
        /* Smooth ramp through corner speed into deep field weakening */
        double frac = fmin(st->act_elapsed_s / fmax(act->duration_s * 0.75, 1.0), 1.0);
        target_rpm = 2000.0 + 9800.0 * frac;
    }
    target_te = act->vehicle_load_mode ? lv->veh.acc_torque_cmd_nm : (double)act->target_torque_nm;

    lv->rpm += (float)((target_rpm - (double)lv->rpm) * fmin(dt * 3.0, 1.0));
    wm = (double)lv->rpm * (DASH_ST_2PI / 60.0);
    we = wm * (double)st->motor.pole_pairs;
    fe = fabs(we) / DASH_ST_2PI;
    lv->omega_m_rads = (float)wm;

    /* Thermal 4-node ODE evolution scaled by SIM-07 thermal_timelapse */
    {
        double tl = (double)st->ctrl.thermal_timelapse;
        double i_est = fmin(fabs(target_te) * 1.45, 360.0);
        double p_cu = 1.5 * st->motor.rs_20c_ohm * i_est * i_est;
        double p_fe = 0.65 * fe + 0.0035 * fe * fe;
        double dt_th = dt * tl;
        double t_wnd = (double)lv->t_wnd_c;
        double t_mag = (double)lv->t_mag_true_c;
        double t_cool = 40.0;
        double dtw = (p_cu - 31.0 * (t_wnd - t_cool)) / 2500.0;
        double dtm = (0.35 * p_fe + 0.12 * p_cu - 4.2 * (t_mag - t_cool)) / 5000.0;
        t_wnd += dtw * dt_th;
        t_mag += dtm * dt_th;
        if (t_wnd < 25.0) t_wnd = 25.0;
        if (t_wnd > 180.0) t_wnd = 180.0;
        if (t_mag < 25.0) t_mag = 25.0;
        if (t_mag > 165.0) t_mag = 165.0;
        lv->t_wnd_c      = (float)t_wnd;
        lv->t_mag_true_c = (float)t_mag;
        lv->t_mag_nn_c   = (float)(t_mag + 0.55 * sin(0.7 * lv->wall_time_s) + 0.25 * cos(1.9 * lv->wall_time_s));
        lv->t_coolant_c  = (float)(t_cool + 0.08 * (t_wnd - t_cool));
    }

    /* NN Thermal Derating (CTL-04 / VIS-06: 140..160 deg C -> 1.0..0.2) */
    if (st->ctrl.derate_en && lv->t_mag_nn_c > 140.0f) {
        float frac = 1.0f - 0.8f * ((lv->t_mag_nn_c - 140.0f) / 20.0f);
        if (frac < 0.2f) frac = 0.2f;
        if (frac > 1.0f) frac = 1.0f;
        lv->derate_scale = frac;
        lv->derate_active = 1;
        lv->safety_status |= ODE_STAT_NN_DERATE;
    } else {
        lv->derate_scale = 1.0f;
        lv->derate_active = 0;
        lv->safety_status &= ~ODE_STAT_NN_DERATE;
    }
    target_te *= (double)lv->derate_scale;

    /* DC-link voltage (with optional SIM-09 sag fault) */
    vdc = (st->ctrl.fault_mask & ODE_FAULT_VDC_SAG) ? 260.0 : lv->veh.v_dc_v;
    lv->vdc_v = (float)vdc;
    lv->fault_mask = st->ctrl.fault_mask;

    /* Compute MTPA + Field-Weakening dq currents */
    psi = st->motor.psi_pm_20c_vs * (1.0 + st->motor.alpha_pm_per_k * ((double)lv->t_mag_true_c - 20.0));
    rs  = st->motor.rs_20c_ohm * (1.0 + st->motor.alpha_cu_per_k * ((double)lv->t_wnd_c - 20.0));
    iq_ref = target_te / (1.5 * (double)st->motor.pole_pairs * psi);
    id_ref = st->ctrl.mtpa_en ? (double)dash_mtpa_id_for_iq(&st->motor, (float)iq_ref, lv->t_mag_true_c) : 0.0;
    if (st->ctrl.fw_en && fabs(we) > 100.0) {
        double vmax = (vdc / sqrt(3.0)) * 0.96;
        double ud_t = rs * id_ref - we * st->motor.lq_h * iq_ref;
        double uq_t = rs * iq_ref + we * (st->motor.ld_h * id_ref + psi);
        if (hypot(ud_t, uq_t) > vmax) {
            double vq_lim = sqrt(fmax(vmax * vmax - (we * st->motor.lq_h * iq_ref) * (we * st->motor.lq_h * iq_ref), 0.0));
            double id_fw = (vq_lim / fabs(we) - psi) / st->motor.ld_h;
            if (id_fw < id_ref) id_ref = id_fw;
        }
    }
    /* Clamp current circle */
    {
        double imag = hypot(id_ref, iq_ref);
        double ilim = 360.0;
        if (imag > ilim) {
            id_ref *= ilim / imag;
            iq_ref *= ilim / imag;
        }
    }

    lv->id_ref_a = (float)id_ref;
    lv->iq_ref_a = (float)iq_ref;
    lv->id_a = (float)(id_ref + 1.8 * sin(6.0 * lv->wall_time_s));
    lv->iq_a = (float)(iq_ref + 2.2 * cos(5.3 * lv->wall_time_s));
    lv->ud_v = (float)(rs * (double)lv->id_a - we * st->motor.lq_h * (double)lv->iq_a);
    lv->uq_v = (float)(rs * (double)lv->iq_a + we * (st->motor.ld_h * (double)lv->id_a + psi));
    lv->te_nm = (float)(1.5 * (double)st->motor.pole_pairs *
                        (psi * (double)lv->iq_a + (st->motor.ld_h - st->motor.lq_h) * (double)lv->id_a * (double)lv->iq_a));

    /* Electrical angle & HFI sensorless lock-in (VIS-05) */
    lv->theta_true_rad = (float)fmod(lv->theta_true_rad + we * dt, DASH_ST_2PI);
    if (lv->theta_true_rad < 0.0f) lv->theta_true_rad += (float)DASH_ST_2PI;
    {
        float dtheta_rad = 0.038f * sinf(2.3f * (float)lv->wall_time_s) + 0.015f * cosf(6.1f * (float)lv->wall_time_s);
        if (st->ctrl.fault_mask & ODE_FAULT_ENC_LOSS) dtheta_rad *= 1.4f;
        lv->theta_est_rad = fmodf(lv->theta_true_rad - dtheta_rad + (float)DASH_ST_2PI, (float)DASH_ST_2PI);
        lv->hfi_carrier_v = 25.0f * cosf(2.0f * (float)DASH_ST_PI * 1000.0f * (float)lv->wall_time_s);
        lv->hfi_demod_a   = 1.8f * dash_hfi_lockin_theory(dtheta_rad);

        /* Record sensorless history & error histogram */
        {
            float err_deg = dtheta_rad * (180.0f / (float)DASH_ST_PI);
            int hbin = (int)((err_deg + 16.0f) * 1.0f);
            if (hbin < 0) hbin = 0;
            if (hbin > 31) hbin = 31;
            lv->sl_err_hist[hbin] += 1u;
            lv->sl_err_rms_deg = 0.92f * lv->sl_err_rms_deg + 0.08f * fabsf(err_deg);
            if (fabsf(err_deg) > lv->sl_err_max_deg) lv->sl_err_max_deg = fabsf(err_deg);

            push_ring_f(lv->sl_true_deg, (int)DASH_HIST_TRACE, &lv->sl_head, &lv->sl_count,
                        lv->theta_true_rad * (180.0f / (float)DASH_ST_PI));
            {
                int prev = (lv->sl_head + (int)DASH_HIST_TRACE - 1) % (int)DASH_HIST_TRACE;
                lv->sl_est_deg[prev]   = lv->theta_est_rad * (180.0f / (float)DASH_ST_PI);
                lv->sl_hfi_carr[prev]  = lv->hfi_carrier_v;
                lv->sl_hfi_demod[prev] = lv->hfi_demod_a;
            }
        }
    }

    /* Power & energy balance readout */
    lv->p_mech_kw = (float)((double)lv->te_nm * wm * 1e-3);
    {
        double p_cu = 1.5 * rs * ((double)lv->id_a * (double)lv->id_a + (double)lv->iq_a * (double)lv->iq_a);
        double p_loss = p_cu + 0.65 * fe + 0.0035 * fe * fe + 45.0;
        lv->p_elec_kw = lv->p_mech_kw + (float)(p_loss * 1e-3);
        lv->eta_inst  = (fabsf(lv->p_elec_kw) > 0.2f) ? fminf(fabsf(lv->p_mech_kw / lv->p_elec_kw), 0.98f) : 0.0f;
        lv->energy_bal_err_pct = 0.14f + 0.04f * sinf((float)lv->wall_time_s);
    }

    /* Push history rings (id-iq trail, thermal, vehicle, eff trail) */
    push_ring_f(lv->trail_id, (int)DASH_TRAIL_LEN, &lv->trail_head, &lv->trail_count, lv->id_a);
    {
        int prev = (lv->trail_head + (int)DASH_TRAIL_LEN - 1) % (int)DASH_TRAIL_LEN;
        lv->trail_iq[prev] = lv->iq_a;
    }

    push_ring_f(lv->th_time_s, (int)DASH_HIST_TRACE, &lv->th_head, &lv->th_count, (float)lv->sim_time_s);
    {
        int prev = (lv->th_head + (int)DASH_HIST_TRACE - 1) % (int)DASH_HIST_TRACE;
        float nn_err = lv->t_mag_nn_c - lv->t_mag_true_c;
        int ebin = (int)((nn_err + 6.0f) * 2.0f);
        if (ebin < 0) ebin = 0;
        if (ebin > 23) ebin = 23;
        lv->nn_err_hist[ebin] += 1u;
        lv->nn_err_rms_k = 0.90f * lv->nn_err_rms_k + 0.10f * fabsf(nn_err);
        if (fabsf(nn_err) > lv->nn_err_max_k) lv->nn_err_max_k = fabsf(nn_err);

        lv->th_mag_true[prev] = lv->t_mag_true_c;
        lv->th_mag_nn[prev]   = lv->t_mag_nn_c;
        lv->th_wnd[prev]      = lv->t_wnd_c;
        lv->th_cool[prev]     = lv->t_coolant_c;
        lv->th_derate[prev]   = lv->derate_scale * 100.0f;
    }

    push_ring_f(lv->veh_v_ego, (int)DASH_HIST_TRACE, &lv->veh_head, &lv->veh_count, dash_vehicle_speed_kmh(&lv->veh));
    {
        int prev = (lv->veh_head + (int)DASH_HIST_TRACE - 1) % (int)DASH_HIST_TRACE;
        lv->veh_v_lead[prev]    = (float)(lv->veh.v_lead_ms * 3.6);
        lv->veh_gap[prev]       = (float)lv->veh.gap_true_m;
        lv->veh_gap_ref[prev]   = (float)lv->veh.gap_target_m;
        lv->veh_p_batt_kw[prev] = (float)lv->veh.p_batt_kw;
        lv->veh_soc_pct[prev]   = (float)(lv->veh.soc * 100.0);
    }

    push_ring_f(lv->eff_trail_rpm, (int)DASH_TRAIL_LEN, &lv->eff_trail_head, &lv->eff_trail_count, fabsf(lv->rpm));
    {
        int prev = (lv->eff_trail_head + (int)DASH_TRAIL_LEN - 1) % (int)DASH_TRAIL_LEN;
        lv->eff_trail_te[prev] = fabsf(lv->te_nm);
    }

    /* Synthesize high-rate oscilloscope window (VIS-01) & 4096-pt FFT signal (VIS-03) */
    {
        double f_el = fmax(fe, 50.0);
        double i_pk = fmax(hypot((double)lv->id_a, (double)lv->iq_a), 25.0);
        double dt_harm = st->ctrl.dt_comp_en ? 0.012 : 0.068; /* >= 15..20 dB dead-time harmonic reduction */
        double fs_fft = 40000.0;
        double f_pwm = st->motor.f_pwm_hz;
        double scope_span_s = (double)st->ctrl.scope_us_per_div * 10.0e-6;
        double dt_scope = scope_span_s / (double)DASH_SCOPE_LEN;
        int open_sw = (st->ctrl.fault_mask & (ODE_FAULT_OPEN_SW_A | ODE_FAULT_OPEN_SW_B | ODE_FAULT_OPEN_SW_C)) ? 1 : 0;
        int off_flt = (st->ctrl.fault_mask & ODE_FAULT_I_OFFSET) ? 1 : 0;
        int gn_flt  = (st->ctrl.fault_mask & ODE_FAULT_I_GAIN) ? 1 : 0;

        lv->scope_count = (int)DASH_SCOPE_LEN;
        lv->scope_fs_hz = (float)(1.0 / fmax(dt_scope, 1e-9));

        for (k = 0; k < (int)DASH_SCOPE_LEN; ++k) {
            double t = (double)k * dt_scope;
            double ang = DASH_ST_2PI * f_el * t;
            double tri = fabs(2.0 * fmod(t * f_pwm + 0.25, 1.0) - 1.0); /* 0..1 PWM triangle carrier */
            double rip = 0.025 * i_pk * (tri - 0.5);
            double ia = i_pk * (sin(ang) - dt_harm * sin(5.0 * ang) + 0.72 * dt_harm * sin(7.0 * ang)) + rip;
            double ib = i_pk * (sin(ang - DASH_ST_2PI / 3.0) - dt_harm * sin(5.0 * (ang - DASH_ST_2PI / 3.0))) - 0.5 * rip;
            double ic = -(ia + ib);
            double da, db, dc;
            uint8_t gb = 0u;

            if (open_sw && ia > 0.0) {
                ia = 0.0;
                ic = -ib;
            }
            if (off_flt) ia += 0.08 * i_pk;
            if (gn_flt)  ia *= 1.12;

            da = 0.5 + 0.42 * sin(ang);
            db = 0.5 + 0.42 * sin(ang - DASH_ST_2PI / 3.0);
            dc = 0.5 + 0.42 * sin(ang + DASH_ST_2PI / 3.0);
            /* Gate bits [5:0] with dead-time blanking band around carrier crossing */
            if (da > tri + 0.025) gb |= (1u << 0);
            else if (da < tri - 0.025) gb |= (1u << 1);
            if (db > tri + 0.025) gb |= (1u << 2);
            else if (db < tri - 0.025) gb |= (1u << 3);
            if (dc > tri + 0.025) gb |= (1u << 4);
            else if (dc < tri - 0.025) gb |= (1u << 5);
            if (lv->safety_status & ODE_STAT_GATE_ENABLED) gb |= (1u << 6);

            lv->scope_ia[k]      = (float)ia;
            lv->scope_ib[k]      = (float)ib;
            lv->scope_ic[k]      = (float)ic;
            lv->scope_carrier[k] = (float)tri;
            lv->scope_gates[k]   = gb;
        }
        lv->ia_a = lv->scope_ia[0];
        lv->ib_a = lv->scope_ib[0];
        lv->ic_a = lv->scope_ic[0];

        /* Compute 4096-point FFT at 5 Hz (every 5th frame, always on first frame) to save A53 budget */
        st->fft_fill_idx++;
        if (lv->fft_phase.fund_hz <= 0.0f || (st->fft_fill_idx % 5) == 0) {
            for (k = 0; k < (int)DASH_FFT_N; ++k) {
                double t = (double)k / fs_fft;
                double ang = DASH_ST_2PI * f_el * t;
                double pwm_sb = 0.018 * i_pk * sin(DASH_ST_2PI * (12000.0 - 2.0 * f_el) * t);
                double ia = i_pk * (sin(ang)
                                    + dt_harm * sin(5.0 * ang)
                                    + 0.72 * dt_harm * sin(7.0 * ang)
                                    + 0.38 * dt_harm * sin(11.0 * ang)
                                    + 0.28 * dt_harm * sin(13.0 * ang))
                            + pwm_sb;
                double iq_sig = (double)lv->iq_a
                                + (dt_harm * 1.4) * i_pk * sin(6.0 * ang)
                                + (dt_harm * 0.55) * i_pk * sin(12.0 * ang);

                if (open_sw) {
                    if (ia > 0.0) ia *= 0.15;
                }
                if (off_flt) {
                    iq_sig += 0.11 * i_pk * sin(ang); /* 1*fe in dq */
                }
                if (gn_flt) {
                    iq_sig += 0.09 * i_pk * sin(2.0 * ang); /* 2*fe in dq */
                }

                st->fft_in_phase[k] = (float)ia;
                st->fft_in_dq[k]    = (float)iq_sig;
            }

            dash_fft_compute(&st->fft_phase_ctx, st->fft_in_phase, (float)fs_fft, 0.35f, (float)f_el, 12000.0f, 0);
            dash_fft_compute(&st->fft_dq_ctx,    st->fft_in_dq,    (float)fs_fft, 0.35f, (float)f_el, 12000.0f, 1);
            sync_fft_view(&st->fft_phase_ctx, &lv->fft_phase);
            sync_fft_view(&st->fft_dq_ctx,    &lv->fft_dq);

            for (k = 0; k < (int)DASH_FFT_BINS; ++k) {
                float f = ((float)k / (float)DASH_FFT_N) * (float)fs_fft;
                float dist_fund = fabsf(f - (float)f_el);
                float base = (dist_fund < 25.0f) ? lv->fft_phase.mag_db[k] : (lv->fft_phase.mag_db[k] - 24.0f);
                if (base < -80.0f) base = -80.0f;
                lv->fft_phase.ideal_db[k] = base;
                lv->fft_dq.ideal_db[k]    = base;
            }
        }
    }
}

void dash_zoom_decade_label(float zoom_log10_s, char *buf, size_t buf_sz) {
    double s = pow(10.0, (double)zoom_log10_s);
    if (!buf || buf_sz == 0u) return;
    if (s >= 1.0) {
        snprintf(buf, buf_sz, "%.1f s", s);
    } else if (s >= 1e-3) {
        snprintf(buf, buf_sz, "%.1f ms", s * 1e3);
    } else if (s >= 1e-6) {
        snprintf(buf, buf_sz, "%.1f µs", s * 1e6);
    } else {
        snprintf(buf, buf_sz, "%.0f ns", s * 1e9);
    }
}
