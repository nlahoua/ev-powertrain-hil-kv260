/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Dashboard State, Synchronous Freeze (VIS-16), Modes A-E (VIS-14),
 *                 7-Act Sequencer (DEM-01/03/07) & Live Parameter Menu (DEM-05, CTL-07, SIM-09)
 */
#ifndef DASH_STATE_H
#define DASH_STATE_H

#include <stdint.h>
#include "dash_dsp.h"
#include "dash_i18n.h"
#include "dash_vehicle.h"
#include "../../hardware/common/ode_regs.h"
#include "../../hardware/common/ode_ipc_shm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DASH_SCOPE_LEN       1024u
#define DASH_TRAIL_LEN       256u
#define DASH_HIST_TRACE      256u
#define DASH_EFF_MAP_W       64u
#define DASH_EFF_MAP_H       64u
#define DASH_ACT_COUNT       7u
#define DASH_GRAPH_COUNT     12u

/* VIS-14 Display Modes A-E */
typedef enum {
    DASH_MODE_A_COCKPIT     = 0,
    DASH_MODE_B_SPLIT       = 1,
    DASH_MODE_C_ENGINEERING = 2,
    DASH_MODE_D_INSPECTOR   = 3,
    DASH_MODE_E_XRAY        = 4,
    DASH_MODE_COUNT         = 5
} DashDisplayMode;

/* VIS-01..VIS-12 Graph Identifiers */
typedef enum {
    DASH_G01_SCOPE       = 0,
    DASH_G02_IDIQ        = 1,
    DASH_G03_FFT         = 2,
    DASH_G04_BODE        = 3,
    DASH_G05_SENSORLESS  = 4,
    DASH_G06_THERMAL     = 5,
    DASH_G07_VEHICLE_ACC = 6,
    DASH_G08_EFFICIENCY  = 7,
    DASH_G09_F64_VAL     = 8,
    DASH_G10_PERF_DET    = 9,
    DASH_G11_XRAY        = 10,
    DASH_G12_TIMESCALE   = 11
} DashGraphId;

/* DEM-05 Interactive Menu Item IDs */
typedef enum {
    DASH_MENU_BW_CURR = 0,
    DASH_MENU_BW_SPEED,
    DASH_MENU_EXTRA_DELAY,
    DASH_MENU_DECOUPLING,
    DASH_MENU_DT_COMP,
    DASH_MENU_MTPA,
    DASH_MENU_FIELD_WEAKEN,
    DASH_MENU_SENSORLESS,
    DASH_MENU_THERMAL_DERATE,
    DASH_MENU_TIMELAPSE,
    DASH_MENU_CHIRP,
    DASH_MENU_GRADE_PCT,
    DASH_MENU_ACC_SPEED,
    DASH_MENU_ACC_HEADWAY,
    DASH_MENU_FAULT_MODE,
    DASH_MENU_OCP_RESET,
    DASH_MENU_TIMESCALE_ZOOM,
    DASH_MENU_LANGUAGE,
    DASH_MENU_ITEM_COUNT
} DashMenuItem;

/* Lightweight display copy of FFT spectrum for atomic Freeze (VIS-16) */
typedef struct {
    float         fs_hz;
    float         fund_hz;
    float         fund_amp;
    float         thd_pct;
    float         thd_db;
    float         dc_amp;
    float         mag_db[DASH_FFT_BINS];
    float         ideal_db[DASH_FFT_BINS];
    DashFftMarker markers[DASH_FFT_MAX_MARKERS];
    int           marker_count;
    int           fault_open_detected;
    int           fault_offset_detected;
    int           fault_gain_detected;
} DashFftView;

/* Lightweight display copy of Bode plot for atomic Freeze */
typedef struct {
    float    fs_hz;
    uint32_t segments;
    float    freq_hz[DASH_BODE_BINS];
    float    meas_mag_db[DASH_BODE_BINS];
    float    meas_phase_deg[DASH_BODE_BINS];
    float    coherence[DASH_BODE_BINS];
    float    theo_mag_db[DASH_BODE_BINS];
    float    theo_phase_deg[DASH_BODE_BINS];
    float    meas_fc_hz;
    float    meas_pm_deg;
    float    meas_bw3db_hz;
    float    theo_fc_hz;
    float    theo_pm_deg;
    float    theo_bw3db_hz;
} DashBodeView;

/* Interactive live control/fault settings (DEM-05, CTL-07, SIM-09, SIM-07) */
typedef struct {
    float    bw_curr_hz;
    float    bw_speed_hz;
    int      extra_delay_steps;     /* 0..8 PWM cycles (CTL-07) */
    int      decoupling_en;
    int      dt_comp_en;
    int      mtpa_en;
    int      fw_en;
    int      sensorless_en;
    int      derate_en;
    float    thermal_timelapse;     /* 1.0, 10.0, 50.0, 100.0 (SIM-07) */
    int      chirp_active;
    float    road_grade_pct;
    float    acc_set_speed_kmh;
    float    acc_headway_s;
    uint32_t fault_mask;            /* ODE_FAULT_* bitmask (SIM-09) */
    int      ocp_reset_pulse;
    int      fft_show_dq;           /* 0 = phase ia, 1 = dq iq */
    int      scope_trig_mode;       /* 0 = PWM midpoint, 1 = zero-crossing */
    float    scope_us_per_div;      /* 1.0 .. 100000.0 us/div */
    float    zoom_log10_s;          /* VIS-20 continuous zoom: -8.0 (10 ns) .. +1.0 (10 s) */
    uint32_t cmd_seq;
} DashControlParams;

/* Snapshotable Telemetry & Plot Data Block (VIS-16 Synchronous Freeze) */
typedef struct {
    uint64_t pl_ts_cyc;
    double   sim_time_s;
    double   wall_time_s;

    /* Instantaneous telemetry scalars */
    float    ia_a, ib_a, ic_a;
    float    id_a, iq_a, id_ref_a, iq_ref_a;
    float    ud_v, uq_v, vdc_v;
    float    te_nm, omega_m_rads, rpm;
    float    theta_true_rad, theta_est_rad;
    float    hfi_carrier_v, hfi_demod_a;
    float    t_mag_true_c, t_mag_nn_c, t_wnd_c, t_coolant_c;
    float    derate_scale;
    int      derate_active;
    uint32_t safety_status;         /* ODE_STAT_* */
    uint32_t fault_mask;            /* ODE_FAULT_* */
    uint32_t ctrl_mode;             /* OdeCtrlMode */
    float    p_elec_kw, p_mech_kw, eta_inst;
    float    energy_bal_err_pct;
    float    ina260_power_w;
    float    pl_lut_pct, pl_dsp_pct, pl_bram_pct;
    int      hw_mode;               /* 1 = Live KV260 5-engine silicon, 0 = C99 SIL/demo */
    float    load_torque_nm;        /* Reflected motor shaft load torque [Nm] fed to PL HIL */
    float    nn_latency_us;         /* Last measured PL NN inference latency [us] */
    uint32_t hil_step_count;        /* Live ode_hil_plant step counter */
    float    p_dc_1s_kw;            /* 1-second average DC power from PL HIL [kW] */
    float    p_resid_1s_w;          /* 1-second energy balance residual from PL HIL [W] */

    /* VIS-01 Oscilloscope window */
    float    scope_ia[DASH_SCOPE_LEN];
    float    scope_ib[DASH_SCOPE_LEN];
    float    scope_ic[DASH_SCOPE_LEN];
    float    scope_carrier[DASH_SCOPE_LEN];
    uint8_t  scope_gates[DASH_SCOPE_LEN];
    int      scope_count;
    float    scope_fs_hz;
    float    deadtime_us;

    /* VIS-02 id-iq trajectory trail */
    float    trail_id[DASH_TRAIL_LEN];
    float    trail_iq[DASH_TRAIL_LEN];
    int      trail_count;
    int      trail_head;

    /* VIS-03 FFT spectrum views (phase + dq) */
    DashFftView fft_phase;
    DashFftView fft_dq;

    /* VIS-04 Bode view */
    DashBodeView bode;

    /* VIS-05 Sensorless lock-in history & error histogram */
    float    sl_true_deg[DASH_HIST_TRACE];
    float    sl_est_deg[DASH_HIST_TRACE];
    float    sl_hfi_carr[DASH_HIST_TRACE];
    float    sl_hfi_demod[DASH_HIST_TRACE];
    int      sl_count;
    int      sl_head;
    uint32_t sl_err_hist[32];
    float    sl_err_rms_deg;
    float    sl_err_max_deg;

    /* VIS-06 Thermal history & NN error histogram */
    float    th_time_s[DASH_HIST_TRACE];
    float    th_mag_true[DASH_HIST_TRACE];
    float    th_mag_nn[DASH_HIST_TRACE];
    float    th_wnd[DASH_HIST_TRACE];
    float    th_cool[DASH_HIST_TRACE];
    float    th_derate[DASH_HIST_TRACE];
    int      th_count;
    int      th_head;
    uint32_t nn_err_hist[24];
    float    nn_err_rms_k;
    float    nn_err_max_k;

    /* VIS-07 Vehicle & ACC history */
    float    veh_v_ego[DASH_HIST_TRACE];
    float    veh_v_lead[DASH_HIST_TRACE];
    float    veh_gap[DASH_HIST_TRACE];
    float    veh_gap_ref[DASH_HIST_TRACE];
    float    veh_p_batt_kw[DASH_HIST_TRACE];
    float    veh_soc_pct[DASH_HIST_TRACE];
    int      veh_count;
    int      veh_head;
    DashVehicleState veh;

    /* VIS-08 Efficiency map operating point trail & envelope */
    float    eff_trail_rpm[DASH_TRAIL_LEN];
    float    eff_trail_te[DASH_TRAIL_LEN];
    int      eff_trail_count;
    int      eff_trail_head;
    float    eff_env_torque[DASH_EFF_MAP_W];

    /* VIS-09 Live float64 validation result */
    DashValResult val_res;

    /* VIS-10 Hardware 64-bin BRAM latency histograms (0=HIL, 1=ISR_LAT, 2=ISR_EXEC) */
    uint32_t hist_bins[ODE_HIST_NUM_INSTANCES][ODE_HIST_NUM_BINS];
    uint32_t hist_total[ODE_HIST_NUM_INSTANCES];
    uint32_t hist_misses[ODE_HIST_NUM_INSTANCES];
    float    hist_min_us[ODE_HIST_NUM_INSTANCES];
    float    hist_p50_us[ODE_HIST_NUM_INSTANCES];
    float    hist_p99_us[ODE_HIST_NUM_INSTANCES];
    float    hist_max_us[ODE_HIST_NUM_INSTANCES];
    float    hist_deadline_us[ODE_HIST_NUM_INSTANCES];

    /* VIS-11 Architecture X-Ray 5-engine telemetry (0=PL, 1=R5F, 2=A53, 3=GPU, 4=MEM/DMA) */
    float    eng_load_pct[5];
    float    eng_rate_hz[5];
    float    eng_target_hz[5];
    float    eng_p50_us[5];
    float    eng_p99_us[5];
    float    eng_max_us[5];
    float    eng_min_dt_us[5];
    float    link_bw_mbs[5]; /* 0:PL->R5F, 1:R5F<->A53 BRAM, 2:PL->DDR DMA, 3:A53->PL FPD, 4:A53->GPU */

    /* VIS-12 Timescale Ladder measured jitter vs budget [us] for 8 key loops */
    float    ladder_meas_jitter_us[8];
    float    ladder_budget_us[8];
} OdeDashSnapshot;

/* 7-Act Sequencer Metadata (DEM-01, DEM-03, DEM-07) */
typedef struct {
    int             act_id;
    const char     *title_key;
    const char     *desc_key;
    float           duration_s;
    DashDisplayMode preferred_mode;
    DashGraphId     primary_graph;
    DashGraphId     secondary_graph;
    DashGraphId     tertiary_graph;
    float           target_rpm;
    float           target_torque_nm;
    float           thermal_timelapse;
    uint32_t        fault_mask;
    int             vehicle_load_mode;
} DashActSpec;

/* Top-Level Dashboard State Container */
typedef struct {
    DashMotorParams   motor;
    DashI18n          i18n;
    DashControlParams ctrl;

    /* Display layout & navigation */
    DashDisplayMode   mode;
    DashGraphId       inspector_graph;
    int               eng_page;           /* 0..2 for Mode C paging across all 12 graphs */
    int               menu_open;
    int               menu_cursor;
    int               show_formula;       /* VIS-17 formula card toggle */

    /* VIS-16 Synchronous Freeze */
    int               frozen;
    uint64_t          freeze_ts_cyc;
    double            freeze_sim_time_s;

    /* 7-Act Sequencer */
    int               act_id;             /* 0..6 */
    int               act_auto_advance;
    float             act_elapsed_s;

    /* Working DSP engines (live acquisition continues even while frozen!) */
    DashFftCtx        fft_phase_ctx;
    DashFftCtx        fft_dq_ctx;
    DashBodeCtx       bode_ctx;
    float             fft_in_phase[DASH_FFT_N];
    float             fft_in_dq[DASH_FFT_N];
    int               fft_fill_idx;

    /* Efficiency map RGBA buffer (uploaded to GL texture by dash_plots) */
    float             eff_eta_grid[DASH_EFF_MAP_W * DASH_EFF_MAP_H];
    uint8_t           eff_rgba[DASH_EFF_MAP_W * DASH_EFF_MAP_H * 4u];
    int               eff_map_dirty;

    /* Live vs Snapshot views (VIS-16) */
    OdeDashSnapshot   live;
    OdeDashSnapshot   snap;
} OdeDashState;

void dash_state_init(OdeDashState *st, const char *i18n_dir);
const DashActSpec *dash_act_spec(int act_id);
const OdeDashSnapshot *dash_state_view(const OdeDashState *st);

/* Synchronous Freeze (VIS-16): snapshots exact PL timestamp while live buffers keep filling */
void dash_state_set_freeze(OdeDashState *st, int freeze);
void dash_state_toggle_freeze(OdeDashState *st);

/* Mode A-E & 7-Act Sequencer navigation */
void dash_state_set_mode(OdeDashState *st, DashDisplayMode mode);
void dash_state_set_act(OdeDashState *st, int act_id, int apply_preset);
void dash_state_next_act(OdeDashState *st);
void dash_state_prev_act(OdeDashState *st);
void dash_state_set_inspector_graph(OdeDashState *st, DashGraphId gid);

/* Interactive Live Parameter Menu actions (DEM-05) */
void dash_state_menu_move(OdeDashState *st, int delta);
void dash_state_menu_adjust(OdeDashState *st, int dir); /* dir = -1 or +1 */
void dash_state_build_r5f_cmd(const OdeDashState *st, OdeA53ToR5fCmd *out_cmd);

/* Hardware / SIL telemetry ingestion */
void dash_state_ingest_r5f_sample(OdeDashState *st, const OdeR5fToA53Sample *s);
void dash_state_ingest_hist(OdeDashState *st, uint32_t hist_id,
                            const uint32_t bins[ODE_HIST_NUM_BINS],
                            uint32_t total, uint32_t misses,
                            uint32_t min_cyc, uint32_t max_cyc, uint32_t deadline_cyc);

/* Self-contained physics-consistent live demo step (used when hardware/SIL stream is idle) */
void dash_state_step_demo(OdeDashState *st, double dt_wall_s);

/* Helper: format VIS-20 active decade label from zoom_log10_s */
void dash_zoom_decade_label(float zoom_log10_s, char *buf, size_t buf_sz);

#ifdef __cplusplus
}
#endif

#endif /* DASH_STATE_H */
