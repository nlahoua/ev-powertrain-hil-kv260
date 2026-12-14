/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Live Hardware UIO / Dual-Port BRAM & C99 SIL Bridge Implementation
 *
 * When running on KV260 with the Ocean Drive E PL overlay + Cortex-R5F_0 firmware:
 *   - Engine 1 (PL HIL Plant):   initialized in ODE_HIL_EXT_PACED_RT + AP_AUTO_RESTART,
 *                                fed live vehicle load torque, fault mask, deadtime & timelapse,
 *                                readback of ground-truth thermal, loss & 1 s energy balance.
 *   - Engine 2 (PL Virtual NN):  triggered at 10 Hz in raw-sensor EWMA mode with live
 *                                measured electrical/coolant telemetry -> feeds live T_mag_nn
 *                                & NN-08 derating scale back to ode_timebase64 / R5F & GUI.
 *   - Engine 3 (PL Timebase64):  atomic 64-bit PL clock, hardware safety status, 3x 64-bin
 *                                100%-coverage BRAM latency histograms (HIL, IRQ lat, FOC exec).
 *   - Engine 4 (Cortex-R5F TCM): lock-free 16 KB dual-port BRAM SPSC command & 1 kHz telemetry.
 *   - Engine 5 (Cortex-A53/GPU): 1 kHz vehicle/ACC model, real-sample FFT/Bode/scope views.
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "ode_hw_bridge.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define ODE_BR_PI  3.14159265358979323846f
#define ODE_BR_2PI 6.28318530717958647692f

/* ============================================================================
 * Extended Verified HLS AXI-Lite Offsets (ode_hil_plant.h / ode_nn_temp.h)
 * ============================================================================ */
#ifndef ODE_HIL_REG_P_DC_Q8
#  define ODE_HIL_REG_P_DC_Q8            0x0158u
#  define ODE_HIL_REG_P_MECH_Q8          0x015Cu
#  define ODE_HIL_REG_E_RESID_MJ_Q8      0x0160u
#  define ODE_HIL_REG_E_DC_J_Q8          0x0164u
#  define ODE_HIL_REG_P_DC_1S_Q8         0x0168u
#  define ODE_HIL_REG_P_RESID_1S_Q8      0x016Cu
#  define ODE_HIL_REG_TS_HI16            0x0170u
#  define ODE_HIL_REG_THERM_AUX_Q87      0x0174u
#  define ODE_HIL_REG_THERM_FILT_Q87     0x0178u
#  define ODE_HIL_REG_EXT_FLAGS          0x0180u
#  define ODE_HIL_REG_INIT_OMEGA         0x0184u
#  define ODE_HIL_REG_INIT_ID_IQ         0x0188u
#  define ODE_HIL_REG_INIT_THETA_M       0x018Cu
#  define ODE_HIL_EXT_TIMELAPSE_MASK     0x000000FFu
#  define ODE_HIL_EXT_LOAD_INIT          (1u << 12)
#  define ODE_HIL_EXT_PACED_RT           (1u << 13)
#endif

#ifndef ODE_NN_REG_IN_T_COOLANT
#  define ODE_NN_REG_IN_T_COOLANT        0x00B8u
#  define ODE_NN_DEFAULT_T_WARN_MAG      (140 << 8)
#  define ODE_NN_DEFAULT_T_CRIT_MAG      (160 << 8)
#  define ODE_NN_DEFAULT_T_WARN_WND      (160 << 8)
#  define ODE_NN_DEFAULT_T_CRIT_WND      (180 << 8)
#endif

/* ============================================================================
 * Strict 32-Bit Aligned MMIO & UIO Helpers
 * ============================================================================ */
static inline uint32_t hw_r32(volatile uint32_t *base, uint32_t byte_off) {
    return base[byte_off >> 2];
}

static inline void hw_w32(volatile uint32_t *base, uint32_t byte_off, uint32_t val) {
    base[byte_off >> 2] = val;
}

static uint64_t hw_read_time64(volatile uint32_t *mm_tb) {
    uint32_t lo = hw_r32(mm_tb, ODE_TB_REG_TIME_LO);
    ODE_IPC_DMB();
    uint32_t hi = hw_r32(mm_tb, ODE_TB_REG_TIME_HI);
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

static int hw_hls_wait_flag(volatile uint32_t *mm_ip, uint32_t mask, uint32_t max_polls) {
    for (uint32_t i = 0u; i < max_polls; ++i) {
        if ((hw_r32(mm_ip, ODE_HLS_REG_AP_CTRL) & mask) != 0u) return 0;
    }
    return -1;
}

static void hw_sleep_us(uint32_t us) {
    struct timespec req;
    req.tv_sec  = (time_t)(us / 1000000u);
    req.tv_nsec = (long)((us % 1000000u) * 1000u);
    (void)nanosleep(&req, NULL);
}

static int uio_name_matches(const char *actual, const char *target) {
    size_t tlen = strlen(target);
    if (strncmp(actual, target, tlen) != 0) return 0;
    return (actual[tlen] == '\0' || actual[tlen] == '@') ? 1 : 0;
}

static int open_uio_by_name(const char *target_name, size_t map_size,
                            int *fd_out, volatile void **mm_out) {
    char path[128], name_buf[128];
    for (int idx = 0; idx < 32; ++idx) {
        snprintf(path, sizeof(path), "/sys/class/uio/uio%d/name", idx);
        FILE *fp = fopen(path, "r");
        if (!fp) continue;
        int ok = (fgets(name_buf, sizeof(name_buf), fp) != NULL);
        fclose(fp);
        if (!ok) continue;
        size_t len = strlen(name_buf);
        while (len > 0 && (name_buf[len - 1] == '\n' || name_buf[len - 1] == '\r')) {
            name_buf[--len] = '\0';
        }
        if (uio_name_matches(name_buf, target_name)) {
            char dev[64];
            snprintf(dev, sizeof(dev), "/dev/uio%d", idx);
            int fd = open(dev, O_RDWR | O_SYNC | O_CLOEXEC);
            if (fd < 0) return -1;
            void *mm = mmap(NULL, map_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
            if (mm == MAP_FAILED) {
                close(fd);
                return -1;
            }
            *fd_out = fd;
            *mm_out = (volatile void *)mm;
            return 0;
        }
    }
    return -1;
}

static void push_ring_f(float *buf, int cap, int *head, int *count, float val) {
    buf[*head] = val;
    *head = (*head + 1) % cap;
    if (*count < cap) ++(*count);
}

static void sync_fft_view_hw(const DashFftCtx *src, DashFftView *dst) {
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

static void sync_bode_view_hw(const DashBodeCtx *src, DashBodeView *dst) {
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

/* ============================================================================
 * PL Hardware Initializers (ode_hil_plant & ode_nn_temp)
 * ============================================================================ */
static void hw_hil_configure_and_start(OdeBackend *b, uint32_t timelapse,
                                       uint32_t fault_mask, uint32_t deadtime_cyc,
                                       int deadtime_en, float init_omega_rads,
                                       float init_load_torque_nm) {
    if (!b || !b->mm_hil) return;
    volatile uint32_t *hil = b->mm_hil;

    if (timelapse < 1u) timelapse = 1u;
    if (timelapse > 100u) timelapse = 100u;
    if (deadtime_cyc < 14u) deadtime_cyc = 14u;
    if (deadtime_cyc > 286u) deadtime_cyc = 286u;

    /* Stop any active auto-restart loop cleanly */
    hw_w32(hil, ODE_HLS_REG_AP_CTRL, 0u);
    ODE_IPC_DSB();
    (void)hw_hls_wait_flag(hil, ODE_HLS_AP_IDLE, 200000u);

    /* Program exact P1 IPMSM + inverter defaults */
    hw_w32(hil, ODE_HIL_REG_TRACE_CTRL,      0u);
    hw_w32(hil, ODE_HIL_REG_STEP_CYCLES,     ODE_HIL_DEFAULT_STEP_CYCLES);
    hw_w32(hil, ODE_HIL_REG_PWM_PERIOD,      ODE_PWM_DEFAULT_PERIOD_CYCLES);
    hw_w32(hil, ODE_HIL_REG_DEADTIME_CYC,    deadtime_cyc);
    hw_w32(hil, ODE_HIL_REG_OCP_LIMIT,       (uint32_t)ODE_TO_Q16_16(400.0));
    hw_w32(hil, ODE_HIL_REG_VDC_NOM,         (uint32_t)ODE_TO_Q16_16(400.0));
    hw_w32(hil, ODE_HIL_REG_RS_MOHM,         (uint32_t)ODE_TO_Q16_16(10.0));
    hw_w32(hil, ODE_HIL_REG_LD_UH,           (uint32_t)ODE_TO_Q16_16(200.0));
    hw_w32(hil, ODE_HIL_REG_LQ_UH,           (uint32_t)ODE_TO_Q16_16(500.0));
    hw_w32(hil, ODE_HIL_REG_PSI_F_MWB,       (uint32_t)ODE_TO_Q16_16(70.0));
    hw_w32(hil, ODE_HIL_REG_INERTIA_GM2,     (uint32_t)ODE_TO_Q16_16(55.0));
    hw_w32(hil, ODE_HIL_REG_FRICTION_MNMS,   (uint32_t)ODE_TO_Q16_16(1.5));
    hw_w32(hil, ODE_HIL_REG_POLE_PAIRS,      4u);
    hw_w32(hil, ODE_HIL_REG_LOAD_TORQUE,     (uint32_t)ODE_TO_Q16_16(init_load_torque_nm));
    hw_w32(hil, ODE_HIL_REG_AMB_TEMP,        (uint32_t)ODE_TO_Q8_8(25.0));
    hw_w32(hil, ODE_HIL_REG_FAULT_MASK,      fault_mask);
    hw_w32(hil, ODE_HIL_REG_FAULT_I_OFFSET,  (uint32_t)ODE_TO_Q16_16(18.0));
    hw_w32(hil, ODE_HIL_REG_FAULT_I_GAIN,    (uint32_t)ODE_TO_Q16_16(1.15));
    hw_w32(hil, ODE_HIL_REG_FAULT_VDC_SCALE, (uint32_t)ODE_TO_Q16_16(0.72));
    hw_w32(hil, ODE_HIL_REG_FAULT_PARAM_PCT, 0xF014EC14u);

    uint32_t ext_flags = (timelapse & ODE_HIL_EXT_TIMELAPSE_MASK) | ODE_HIL_EXT_PACED_RT;
    if (fabsf(init_omega_rads) > 1.0f) {
        ext_flags |= ODE_HIL_EXT_LOAD_INIT;
        hw_w32(hil, ODE_HIL_REG_INIT_OMEGA,   (uint32_t)ODE_TO_Q16_16(init_omega_rads));
        hw_w32(hil, ODE_HIL_REG_INIT_ID_IQ,   0u);
        hw_w32(hil, ODE_HIL_REG_INIT_THETA_M, 0u);
    } else {
        hw_w32(hil, ODE_HIL_REG_INIT_OMEGA,   0u);
        hw_w32(hil, ODE_HIL_REG_INIT_ID_IQ,   0u);
        hw_w32(hil, ODE_HIL_REG_INIT_THETA_M, 0u);
    }
    hw_w32(hil, ODE_HIL_REG_EXT_FLAGS, ext_flags);

    uint32_t run_flags = ODE_HIL_CTRL_SAT_EN | ODE_HIL_CTRL_THERMAL_EN | ODE_HIL_CTRL_NOISE_EN;
    if (deadtime_en) run_flags |= ODE_HIL_CTRL_DEADTIME_EN;

    /* Single-shot RESET_STATE to latch P1 parameters and initialize state */
    hw_w32(hil, ODE_HIL_REG_CTRL, ODE_HIL_CTRL_RESET_STATE | run_flags);
    ODE_IPC_DSB();
    hw_w32(hil, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START);
    (void)hw_hls_wait_flag(hil, ODE_HLS_AP_DONE, 200000u);

    /* Clear LOAD_INIT after reset, enable crystal-locked 1 us PACED_RT + RUN + AUTO_RESTART */
    hw_w32(hil, ODE_HIL_REG_EXT_FLAGS, (timelapse & ODE_HIL_EXT_TIMELAPSE_MASK) | ODE_HIL_EXT_PACED_RT);
    hw_w32(hil, ODE_HIL_REG_CTRL,      ODE_HIL_CTRL_RUN | run_flags);
    ODE_IPC_DSB();

    if (b->mm_tb) {
        hw_w32(b->mm_tb, ODE_TB_REG_STATUS_CLR, ODE_STAT_FAULT_MASK);
        hw_w32(b->mm_tb, ODE_TB_REG_HIST_CTRL,  ODE_HIST_CLR_ALL);
        ODE_IPC_DSB();
    }

    hw_w32(hil, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START | ODE_HLS_AP_AUTO_RESTART);
    ODE_IPC_DSB();

    b->hil_inited        = 1;
    b->last_fault_mask   = fault_mask;
    b->last_deadtime_cyc = deadtime_cyc;
    b->last_timelapse    = timelapse;
    b->last_dt_en        = deadtime_en ? 1 : 0;
}

static void hw_nn_step_raw_ewma(OdeBackend *b, OdeDashState *st, int reset_state) {
    if (!b || !b->mm_nn || !st) return;
    volatile uint32_t *nn = b->mm_nn;
    if (hw_hls_wait_flag(nn, ODE_HLS_AP_IDLE, 256u) != 0) return;

    OdeDashSnapshot *lv = &st->live;
    uint32_t ctrl = ODE_NN_CTRL_ENABLE | ODE_NN_CTRL_HOST_INPUT;
    if (st->ctrl.derate_en) ctrl |= ODE_NN_CTRL_DERATE_EN;
    if (reset_state)        ctrl |= ODE_NN_CTRL_RESET_STATE;

    float t_cool = (lv->t_coolant_c >= 10.0f && lv->t_coolant_c <= 120.0f) ? lv->t_coolant_c : 40.0f;

    hw_w32(nn, ODE_NN_REG_CTRL,         ctrl);
    hw_w32(nn, ODE_NN_REG_T_WARN_MAG,   (uint32_t)ODE_NN_DEFAULT_T_WARN_MAG);
    hw_w32(nn, ODE_NN_REG_T_CRIT_MAG,   (uint32_t)ODE_NN_DEFAULT_T_CRIT_MAG);
    hw_w32(nn, ODE_NN_REG_T_WARN_WND,   (uint32_t)ODE_NN_DEFAULT_T_WARN_WND);
    hw_w32(nn, ODE_NN_REG_T_CRIT_WND,   (uint32_t)ODE_NN_DEFAULT_T_CRIT_WND);
    hw_w32(nn, ODE_NN_REG_IN_ID,        (uint32_t)ODE_TO_Q16_16(lv->id_a));
    hw_w32(nn, ODE_NN_REG_IN_IQ,        (uint32_t)ODE_TO_Q16_16(lv->iq_a));
    hw_w32(nn, ODE_NN_REG_IN_UD,        (uint32_t)ODE_TO_Q16_16(lv->ud_v));
    hw_w32(nn, ODE_NN_REG_IN_UQ,        (uint32_t)ODE_TO_Q16_16(lv->uq_v));
    hw_w32(nn, ODE_NN_REG_IN_OMEGA,     (uint32_t)ODE_TO_Q16_16(lv->omega_m_rads));
    hw_w32(nn, ODE_NN_REG_IN_VDC,       (uint32_t)ODE_TO_Q16_16(lv->vdc_v));
    hw_w32(nn, ODE_NN_REG_IN_T_AMB,     (uint32_t)ODE_TO_Q8_8(25.0));
    hw_w32(nn, ODE_NN_REG_IN_T_COOLANT, (uint32_t)ODE_TO_Q8_8(t_cool));
    ODE_IPC_DSB();
    hw_w32(nn, ODE_HLS_REG_AP_CTRL,     ODE_HLS_AP_START);

    /* ode_nn_temp finishes in 74 PL cycles (0.518 us); poll AP_DONE|AP_IDLE bounded to 256 reads */
    if (hw_hls_wait_flag(nn, ODE_HLS_AP_DONE | ODE_HLS_AP_IDLE, 256u) != 0) return;

    int32_t  t_mag_q8 = (int32_t)hw_r32(nn, ODE_NN_REG_T_MAG_EST);
    int32_t  t_wnd_q8 = (int32_t)hw_r32(nn, ODE_NN_REG_T_WND_EST);
    uint32_t dscale   = hw_r32(nn, ODE_NN_REG_DERATE_SCALE);
    uint32_t dstat    = hw_r32(nn, ODE_NN_REG_DERATE_STATUS);
    uint32_t lat_cyc  = hw_r32(nn, ODE_NN_REG_LATENCY_CYC);

    lv->t_mag_nn_c    = ODE_FROM_Q8_8_F(t_mag_q8);
    if (!b->mm_hil) {
        lv->t_wnd_c = ODE_FROM_Q8_8_F(t_wnd_q8);
    }
    lv->derate_scale  = ODE_FROM_Q0_16_F(dscale & 0xFFFFu);
    lv->derate_active = ((dstat & ODE_NN_STAT_DERATING) != 0u) ? 1 : 0;
    lv->nn_latency_us = (float)ODE_CYCLES_TO_US_F(lat_cyc);
    b->nn_inited      = 1;
    b->last_derate_en = st->ctrl.derate_en ? 1 : 0;

    /* Update VIS-06 thermal history & real NN error histogram */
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
}

/* ============================================================================
 * Public Lifecycle: ode_backend_init / ode_backend_cleanup
 * ============================================================================ */
int ode_backend_init(OdeBackend *b, int force_sil) {
    if (!b) return -1;
    memset(b, 0, sizeof(*b));
    b->fd_tb = b->fd_hil = b->fd_nn = b->fd_ipc = -1;
    b->force_sil = force_sil ? 1 : 0;
    b->last_act_id = -1;
    b->sil_hist_min_cyc = 0xFFFFFFFFu;
    b->last_deadtime_cyc = ODE_HIL_DEFAULT_STEP_CYCLES;
    b->last_timelapse = 1u;
    b->last_dt_en = 1;
    b->last_derate_en = 1;

    if (!b->force_sil) {
        volatile void *mtb = NULL, *mhil = NULL, *mnn = NULL, *mipc = NULL;
        int ok_tb  = open_uio_by_name(ODE_UIO_TIMEBASE_NAME, ODE_FPD_TIMEBASE_SIZE, &b->fd_tb, &mtb);
        int ok_ipc = open_uio_by_name(ODE_UIO_IPC_NAME, ODE_FPD_IPC_SIZE, &b->fd_ipc, &mipc);
        (void)open_uio_by_name(ODE_UIO_HIL_NAME, ODE_FPD_HIL_SIZE, &b->fd_hil, &mhil);
        (void)open_uio_by_name(ODE_UIO_NN_NAME, ODE_FPD_NN_SIZE, &b->fd_nn, &mnn);
        if (ok_tb == 0 && ok_ipc == 0) {
            b->mm_tb  = (volatile uint32_t *)mtb;
            b->mm_hil = (volatile uint32_t *)mhil;
            b->mm_nn  = (volatile uint32_t *)mnn;
            b->mm_ipc = (volatile OdeIpcShm *)mipc;
            if (hw_r32(b->mm_tb, ODE_TB_REG_MAGIC) == ODE_TB_MAGIC_VALUE) {
                b->hw_available = 1;

                /* Initialize A53 IPC header in dual-port BRAM (resyncing live R5F indices!) */
                b->mm_ipc->a53.abi_version    = ODE_IPC_ABI_VERSION;
                b->mm_ipc->a53.shm_size_bytes = (uint32_t)sizeof(OdeIpcShm);
                b->mm_ipc->a53.cmd_ring_cap   = ODE_IPC_CMD_RING_SIZE;
                b->mm_ipc->a53.telem_ring_cap = ODE_IPC_TELEM_RING_SIZE;
                b->mm_ipc->a53.telem_decim    = 20u; /* 1 kHz telemetry */
                if (b->mm_ipc->r5f.r5f_magic == ODE_IPC_R5F_MAGIC) {
                    b->mm_ipc->a53.cmd_wr_idx   = b->mm_ipc->r5f.cmd_rd_idx;
                    b->mm_ipc->a53.telem_rd_idx = b->mm_ipc->r5f.telem_wr_idx;
                } else {
                    b->mm_ipc->a53.cmd_wr_idx   = 0u;
                    b->mm_ipc->a53.telem_rd_idx = 0u;
                }
                b->mm_ipc->a53.a53_flags      = ODE_IPC_A53_READY | ODE_IPC_A53_CONFIG_VALID;
                ODE_IPC_DMB();
                b->mm_ipc->a53.magic          = ODE_IPC_MAGIC;
                ODE_IPC_DSB();

                /* Start ode_hil_plant in crystal-locked PACED_RT mode if not already running */
                if (b->mm_hil) {
                    uint32_t ap_ctrl  = hw_r32(b->mm_hil, ODE_HLS_REG_AP_CTRL);
                    uint32_t hil_stat = hw_r32(b->mm_hil, ODE_HIL_REG_STATUS);
                    int hil_running   = ((hil_stat & ODE_STAT_HIL_RUN) != 0u) &&
                                        ((ap_ctrl & ODE_HLS_AP_IDLE) == 0u);
                    if (!hil_running) {
                        hw_hil_configure_and_start(b, 1u, 0u, ODE_HIL_DEFAULT_STEP_CYCLES, 1, 0.0f, 0.0f);
                    } else {
                        b->hil_inited = 1;
                    }
                }

                /* Initialize ode_nn_temp thresholds & EWMA state on boot */
                if ( b->mm_nn && hw_hls_wait_flag(b->mm_nn, ODE_HLS_AP_IDLE, 512u) == 0) {
                    hw_w32(b->mm_nn, ODE_NN_REG_T_WARN_MAG,   (uint32_t)ODE_NN_DEFAULT_T_WARN_MAG);
                    hw_w32(b->mm_nn, ODE_NN_REG_T_CRIT_MAG,   (uint32_t)ODE_NN_DEFAULT_T_CRIT_MAG);
                    hw_w32(b->mm_nn, ODE_NN_REG_T_WARN_WND,   (uint32_t)ODE_NN_DEFAULT_T_WARN_WND);
                    hw_w32(b->mm_nn, ODE_NN_REG_T_CRIT_WND,   (uint32_t)ODE_NN_DEFAULT_T_CRIT_WND);
                    hw_w32(b->mm_nn, ODE_NN_REG_IN_T_AMB,     (uint32_t)ODE_TO_Q8_8(25.0));
                    hw_w32(b->mm_nn, ODE_NN_REG_IN_T_COOLANT, (uint32_t)ODE_TO_Q8_8(40.0));
                    hw_w32(b->mm_nn, ODE_NN_REG_CTRL,
                           ODE_NN_CTRL_ENABLE | ODE_NN_CTRL_RESET_STATE |
                           ODE_NN_CTRL_DERATE_EN | ODE_NN_CTRL_HOST_INPUT);
                    ODE_IPC_DSB();
                    hw_w32(b->mm_nn, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START);
                    (void)hw_hls_wait_flag(b->mm_nn, ODE_HLS_AP_DONE | ODE_HLS_AP_IDLE, 512u);
                    b->nn_inited = 1;
                }

                printf("[ode-backend] LIVE KV260 5-engine PL + Cortex-R5F UIO/BRAM attached (HIL=%s, NN=%s)\n",
                       b->mm_hil ? "OK" : "NONE", b->mm_nn ? "OK" : "NONE");
                return 0;
            }
        }
    }

    b->sil = ode_sil_create();
    if (!b->sil) return -1;
    printf("[ode-backend] Running C99 closed-loop 20 kHz SIL engine (exact foc_core.c + sil_plant.c)\n");
    return 0;
}

void ode_backend_cleanup(OdeBackend *b) {
    if (!b) return;
    if (b->sil) {
        ode_sil_destroy(b->sil);
        b->sil = NULL;
    }
    if (b->mm_tb)  munmap((void *)b->mm_tb, ODE_FPD_TIMEBASE_SIZE);
    if (b->mm_hil) munmap((void *)b->mm_hil, ODE_FPD_HIL_SIZE);
    if (b->mm_nn)  munmap((void *)b->mm_nn, ODE_FPD_NN_SIZE);
    if (b->mm_ipc) munmap((void *)b->mm_ipc, ODE_FPD_IPC_SIZE);
    if (b->fd_tb >= 0)  close(b->fd_tb);
    if (b->fd_hil >= 0) close(b->fd_hil);
    if (b->fd_nn >= 0)  close(b->fd_nn);
    if (b->fd_ipc >= 0) close(b->fd_ipc);
    memset(b, 0, sizeof(*b));
    b->fd_tb = b->fd_hil = b->fd_nn = b->fd_ipc = -1;
}

/* ============================================================================
 * Hardware Histograms & Real-Telemetry Derived Views
 * ============================================================================ */
static void poll_hw_histograms(OdeBackend *b, OdeDashState *st, double dt_s) {
    if (!b->mm_tb) return;
    for (uint32_t hid = 0u; hid < ODE_HIST_NUM_INSTANCES; ++hid) {
        uint32_t total  = hw_r32(b->mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_TOTAL_CNT));
        uint32_t min_c  = hw_r32(b->mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_MIN_CYCLES));
        uint32_t max_c  = hw_r32(b->mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_MAX_CYCLES));
        uint32_t misses = hw_r32(b->mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_MISS_CNT));
        uint32_t dline  = hw_r32(b->mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_DEADLINE));
        uint32_t bins[ODE_HIST_NUM_BINS];
        for (uint32_t k = 0u; k < ODE_HIST_NUM_BINS; ++k) {
            bins[k] = hw_r32(b->mm_tb, ODE_TB_HIST_BIN(hid, k));
        }
        dash_state_ingest_hist(st, hid, bins, total, misses, min_c, max_c, dline);
    }

    /* Update VIS-11 X-Ray 5-engine telemetry from real BRAM histograms */
    OdeDashSnapshot *lv = &st->live;
    if (lv->hist_total[ODE_HIST_ID_HIL_STEP] > 0u) {
        lv->eng_p50_us[0]    = lv->hist_p50_us[ODE_HIST_ID_HIL_STEP];
        lv->eng_p99_us[0]    = lv->hist_p99_us[ODE_HIST_ID_HIL_STEP];
        lv->eng_max_us[0]    = lv->hist_max_us[ODE_HIST_ID_HIL_STEP];
        lv->eng_load_pct[0]  = fminf(100.0f, lv->eng_p50_us[0] * 100.0f); /* % of 1.0 us budget */
        lv->ladder_meas_jitter_us[1] = fmaxf(0.007f, lv->hist_max_us[ODE_HIST_ID_HIL_STEP] - lv->hist_min_us[ODE_HIST_ID_HIL_STEP]);
    }
    lv->ladder_meas_jitter_us[2] = 0.007f; /* Deterministic 74-cycle PL NN inference (0-cycle jitter) */
    if (lv->hist_total[ODE_HIST_ID_ISR_EXEC] > 0u) {
        lv->eng_p50_us[1]    = lv->hist_p50_us[ODE_HIST_ID_ISR_EXEC];
        lv->eng_p99_us[1]    = lv->hist_p99_us[ODE_HIST_ID_ISR_EXEC];
        lv->eng_max_us[1]    = lv->hist_max_us[ODE_HIST_ID_ISR_EXEC];
        lv->eng_load_pct[1]  = fminf(100.0f, (lv->eng_p50_us[1] / 50.0f) * 100.0f);
    }
    if (lv->hist_total[ODE_HIST_ID_ISR_LAT] > 0u) {
        lv->ladder_meas_jitter_us[3] = fmaxf(0.007f, lv->hist_max_us[ODE_HIST_ID_ISR_LAT] - lv->hist_min_us[ODE_HIST_ID_ISR_LAT]);
    }
    if (dt_s > 0.001) {
        float frame_us = (float)(dt_s * 1e6);
        lv->eng_rate_hz[3]  = 1.0f / (float)dt_s;
        lv->eng_p50_us[3]   = 0.9f * lv->eng_p50_us[3] + 0.1f * frame_us;
        lv->eng_load_pct[3] = fminf(100.0f, (lv->eng_p50_us[3] / 40000.0f) * 100.0f);
        if (frame_us > lv->eng_max_us[3]) lv->eng_max_us[3] = frame_us;
    }
}

static void hw_ingest_sample_derived(OdeBackend *b, OdeDashState *st, const OdeR5fToA53Sample *s) {
    OdeDashSnapshot *lv = &st->live;

    /* 1. Feed VIS-01 Oscilloscope from real R5F/PL current & duty stream */
    int sp = b->hw_scope_head;
    lv->scope_ia[sp] = s->ia_a;
    lv->scope_ib[sp] = s->ib_a;
    lv->scope_ic[sp] = s->ic_a;
    lv->scope_carrier[sp] = (float)(sp & 1);
    {
        uint8_t gb = 0u;
        float da = ODE_FROM_Q0_16_F(s->duty_a_q16);
        float db = ODE_FROM_Q0_16_F(s->duty_b_q16);
        float dc = ODE_FROM_Q0_16_F(s->duty_c_q16);
        gb |= (da >= 0.5f) ? (1u << 0) : (1u << 1);
        gb |= (db >= 0.5f) ? (1u << 2) : (1u << 3);
        gb |= (dc >= 0.5f) ? (1u << 4) : (1u << 5);
        if (s->fault_flags & ODE_STAT_GATE_ENABLED) gb |= (1u << 6);
        if (s->fault_flags & ODE_STAT_OCP_TRIP)     gb |= (1u << 7);
        lv->scope_gates[sp] = gb;
    }
    b->hw_scope_head = (sp + 1) % (int)DASH_SCOPE_LEN;
    if (lv->scope_count < (int)DASH_SCOPE_LEN) lv->scope_count++;

    /* 2. Feed VIS-03 4096-point FFT rolling window from real phase & dq currents */
    if (b->hw_fft_fill < (int)DASH_FFT_N) {
        st->fft_in_phase[b->hw_fft_fill] = s->ia_a;
        st->fft_in_dq[b->hw_fft_fill]    = s->iq_a;
        b->hw_fft_fill++;
    } else {
        /* Slide in chunks when full via ring write + unwrap during compute:
         * shift-1 is avoided by using st->fft_fill_idx as circular write cursor */
        int idx = st->fft_fill_idx % (int)DASH_FFT_N;
        st->fft_in_phase[idx] = s->ia_a;
        st->fft_in_dq[idx]    = s->iq_a;
        st->fft_fill_idx = (idx + 1) % (int)DASH_FFT_N;
    }

    /* 3. Feed VIS-04 Bode H1 estimator when chirp excitation is active at full 20 kHz (decim=1) */
    if (st->ctrl.chirp_active && b->mm_ipc && b->mm_ipc->a53.telem_decim == 1u) {
        b->hw_bode_u[b->hw_bode_fill] = s->iq_ref_a;
        b->hw_bode_y[b->hw_bode_fill] = s->iq_a;
        b->hw_bode_fill++;
        if (b->hw_bode_fill >= (int)ODE_HW_BODE_BUF_LEN) {
            dash_bode_accumulate(&st->bode_ctx, b->hw_bode_u, b->hw_bode_y,
                                 (int)ODE_HW_BODE_BUF_LEN, 20000.0f);
            sync_bode_view_hw(&st->bode_ctx, &lv->bode);
            b->hw_bode_fill = 0;
        }
    }

    /* 4. Feed VIS-05 Sensorless history & real wrapped angle error histogram */
    {
        float dtheta = s->theta_e_rad - s->theta_est_rad;
        while (dtheta >  ODE_BR_PI) dtheta -= ODE_BR_2PI;
        while (dtheta < -ODE_BR_PI) dtheta += ODE_BR_2PI;
        float err_deg = dtheta * (180.0f / ODE_BR_PI);
        int hbin = (int)(err_deg + 16.0f);
        if (hbin < 0) hbin = 0;
        if (hbin > 31) hbin = 31;
        lv->sl_err_hist[hbin] += 1u;
        lv->sl_err_rms_deg = 0.94f * lv->sl_err_rms_deg + 0.06f * fabsf(err_deg);
        if (fabsf(err_deg) > lv->sl_err_max_deg) lv->sl_err_max_deg = fabsf(err_deg);

        push_ring_f(lv->sl_true_deg, (int)DASH_HIST_TRACE, &lv->sl_head, &lv->sl_count,
                    s->theta_e_rad * (180.0f / ODE_BR_PI));
        {
            int prev = (lv->sl_head + (int)DASH_HIST_TRACE - 1) % (int)DASH_HIST_TRACE;
            lv->sl_est_deg[prev]   = s->theta_est_rad * (180.0f / ODE_BR_PI);
            lv->sl_hfi_carr[prev]  = lv->hfi_carrier_v;
            lv->sl_hfi_demod[prev] = dash_hfi_lockin_theory(dtheta);
        }
    }
}

/* ============================================================================
 * Per-Frame Backend Update (Real 5-Engine KV260 Hardware OR C99 SIL Fallback)
 * ============================================================================ */
void ode_backend_update(OdeBackend *b, OdeDashState *st, double dt_wall_s,
                        float user_throttle, int user_brake, float ina260_power_w) {
    if (!b || !st) return;

    if (ina260_power_w > 0.1f) {
        st->live.ina260_power_w = ina260_power_w;
    }

    if (b->hw_available && b->mm_ipc) {
        double dt = (dt_wall_s > 0.001 && dt_wall_s < 0.25) ? dt_wall_s : 0.04;
        OdeDashSnapshot *lv = &st->live;
        const DashActSpec *act = dash_act_spec(st->act_id);

        lv->hw_mode = 1;
        lv->wall_time_s += dt;
        st->act_elapsed_s += (float)dt;
        if (st->act_auto_advance && act && st->act_elapsed_s >= act->duration_s) {
            dash_state_next_act(st);
            act = dash_act_spec(st->act_id);
        }

        /* 1. Handle Act transitions (reset PL HIL first, then clear R5F fault latch!) */
        if (st->act_id != b->last_act_id) {
            if (b->mm_hil) {
                uint32_t tl = (uint32_t)(st->ctrl.thermal_timelapse + 0.5f);
                uint32_t dt_cyc = ODE_US_TO_CYCLES((uint32_t)(lv->deadtime_us > 0.1f ? lv->deadtime_us : 1.0f));
                OdeA53ToR5fCmd icmd;

                hw_hil_configure_and_start(b, tl, st->ctrl.fault_mask, dt_cyc, st->ctrl.dt_comp_en, 0.0f, 0.0f);
                hw_sleep_us(200u);
                if (b->mm_tb) {
                    hw_w32(b->mm_tb, ODE_TB_REG_STATUS_CLR, ODE_STAT_FAULT_MASK);
                    ODE_IPC_DSB();
                }

                dash_state_build_r5f_cmd(st, &icmd);
                icmd.seq           = ++st->ctrl.cmd_seq;
                icmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
                icmd.torque_ref_nm = (st->act_id == 3) ? 25.0f : 95.0f;
                icmd.flags        |= ODE_CMD_FLAG_FAULT_RESET;
                (void)ode_ipc_cmd_push(b->mm_ipc, &icmd);

                hw_nn_step_raw_ewma(b, st, 1);
                b->hw_fft_fill  = 0;
                b->hw_bode_fill = 0;
                st->fft_fill_idx = 0;
                dash_fft_reset_avg(&st->fft_phase_ctx);
                dash_fft_reset_avg(&st->fft_dq_ctx);
                dash_bode_compute_theory(&st->bode_ctx, 20000.0f, st->ctrl.bw_curr_hz,
                                         (float)st->motor.f_pwm_hz, st->ctrl.extra_delay_steps);
                sync_bode_view_hw(&st->bode_ctx, &lv->bode);
            }
            b->last_act_id = st->act_id;
        }

        /* 2. Step 1 kHz vehicle/battery/ACC dynamics driven by REAL silicon torque & DC power */
        {
            int sub = (int)(dt * 1000.0 + 0.5);
            if (sub < 1) sub = 1;
            if (sub > 50) sub = 50;
            lv->veh.grade_pct                = (double)st->ctrl.road_grade_pct;
            lv->veh.params.acc_set_speed_kmh = (double)st->ctrl.acc_set_speed_kmh;
            lv->veh.params.acc_headway_s     = (double)st->ctrl.acc_headway_s;
            for (int k = 0; k < sub; ++k) {
                dash_vehicle_step(&lv->veh, 0.001, (double)lv->te_nm, (double)lv->p_elec_kw * 1000.0, -1.0);
            }
            if (act) {
                /* Passive directional dyno load torque ramped smoothly above 15 rad/s & capped to 58 kW FW power */
                float w_abs = fabsf(lv->omega_m_rads);
                float w_sign = (lv->omega_m_rads >= 0.0f) ? 1.0f : -1.0f;
                float w_ref = fmaxf(act->target_rpm * (ODE_BR_2PI / 60.0f), 25.0f);
                float w_rat = (w_abs > 10.0f) ? ((w_abs - 10.0f) / w_ref) : 0.0f;
                float t_cap = (w_abs > 260.0f) ? (58000.0f / w_abs) : 145.0f;
                float t_tgt = fminf(act->target_torque_nm, t_cap);
                if (w_rat > 1.0f) w_rat = 1.0f;
                lv->load_torque_nm = w_sign * t_tgt * (0.30f + 0.70f * w_rat);
                if (w_abs <= 10.0f) lv->load_torque_nm = 0.0f;
            } else {
                float w_norm = fabsf(lv->omega_m_rads) / 314.16f;
                lv->load_torque_nm = 15.0f + 45.0f * fminf(w_norm, 2.5f);
            }
            push_ring_f(lv->veh_v_ego, (int)DASH_HIST_TRACE, &lv->veh_head, &lv->veh_count,
                        dash_vehicle_speed_kmh(&lv->veh));
            {
                int prev = (lv->veh_head + (int)DASH_HIST_TRACE - 1) % (int)DASH_HIST_TRACE;
                lv->veh_v_lead[prev]    = (float)(lv->veh.v_lead_ms * 3.6);
                lv->veh_gap[prev]       = (float)lv->veh.gap_true_m;
                lv->veh_gap_ref[prev]   = (float)lv->veh.gap_target_m;
                lv->veh_p_batt_kw[prev] = (float)lv->veh.p_batt_kw;
                lv->veh_soc_pct[prev]   = (float)(lv->veh.soc * 100.0);
            }
        }

        /* 3. Write live load torque & changed user parameters to ode_hil_plant */
        int ocp_reset_req = st->ctrl.ocp_reset_pulse;
        if (b->mm_hil) {
            hw_w32(b->mm_hil, ODE_HIL_REG_LOAD_TORQUE, (uint32_t)ODE_TO_Q16_16(lv->load_torque_nm));

            if (st->ctrl.fault_mask != b->last_fault_mask) {
                hw_w32(b->mm_hil, ODE_HIL_REG_FAULT_MASK,      st->ctrl.fault_mask);
                hw_w32(b->mm_hil, ODE_HIL_REG_FAULT_I_OFFSET,  (uint32_t)ODE_TO_Q16_16(18.0));
                hw_w32(b->mm_hil, ODE_HIL_REG_FAULT_I_GAIN,    (uint32_t)ODE_TO_Q16_16(1.15));
                hw_w32(b->mm_hil, ODE_HIL_REG_FAULT_VDC_SCALE, (uint32_t)ODE_TO_Q16_16(0.72));
                hw_w32(b->mm_hil, ODE_HIL_REG_FAULT_PARAM_PCT, 0xF014EC14u);
                b->last_fault_mask = st->ctrl.fault_mask;
            }
            lv->fault_mask = st->ctrl.fault_mask;

            uint32_t dt_cyc = (uint32_t)lround((double)(lv->deadtime_us > 0.05f ? lv->deadtime_us : 1.0f) *
                                               (double)ODE_PL_CLK_HZ * 1e-6);
            if (dt_cyc < 14u) dt_cyc = 14u;
            if (dt_cyc > 286u) dt_cyc = 286u;
            if (dt_cyc != b->last_deadtime_cyc || st->ctrl.dt_comp_en != b->last_dt_en) {
                hw_w32(b->mm_hil, ODE_HIL_REG_DEADTIME_CYC, dt_cyc);
                uint32_t hctrl = hw_r32(b->mm_hil, ODE_HIL_REG_CTRL);
                if (st->ctrl.dt_comp_en) hctrl |= ODE_HIL_CTRL_DEADTIME_EN;
                else                     hctrl &= ~ODE_HIL_CTRL_DEADTIME_EN;
                hw_w32(b->mm_hil, ODE_HIL_REG_CTRL, hctrl);
                b->last_deadtime_cyc = dt_cyc;
                b->last_dt_en        = st->ctrl.dt_comp_en;
            }

            uint32_t tl = (uint32_t)(st->ctrl.thermal_timelapse + 0.5f);
            if (tl < 1u) tl = 1u;
            if (tl > 100u) tl = 100u;
            if (tl != b->last_timelapse) {
                hw_w32(b->mm_hil, ODE_HIL_REG_EXT_FLAGS, (tl & ODE_HIL_EXT_TIMELAPSE_MASK) | ODE_HIL_EXT_PACED_RT);
                b->last_timelapse = tl;
            }

            if (ocp_reset_req) {
                uint32_t hctrl = hw_r32(b->mm_hil, ODE_HIL_REG_CTRL);
                hw_w32(b->mm_hil, ODE_HIL_REG_CTRL, hctrl | ODE_HIL_CTRL_OCP_RESET);
                ODE_IPC_DSB();
                hw_sleep_us(200u);
                hw_w32(b->mm_hil, ODE_HIL_REG_CTRL, hctrl & ~ODE_HIL_CTRL_OCP_RESET);
                ODE_IPC_DSB();
                if (b->mm_tb) {
                    hw_w32(b->mm_tb, ODE_TB_REG_STATUS_CLR, ODE_STAT_FAULT_MASK);
                    ODE_IPC_DSB();
                }
            }
        }

        /* 4. Push latest command from A53 -> R5F over dual-port BRAM */
        {
            b->mm_ipc->a53.telem_decim = st->ctrl.chirp_active ? 1u : 20u;
            uint32_t wr = b->mm_ipc->a53.cmd_wr_idx;
            uint32_t rd = b->mm_ipc->r5f.cmd_rd_idx;
            if ((uint32_t)(wr - rd) > ODE_IPC_CMD_RING_SIZE) {
                /* R5F restarted underneath us: resync ring indices */
                b->mm_ipc->a53.cmd_wr_idx   = rd;
                b->mm_ipc->a53.telem_rd_idx = b->mm_ipc->r5f.telem_wr_idx;
                ODE_IPC_DMB();
            }

            OdeA53ToR5fCmd cmd;
            dash_state_build_r5f_cmd(st, &cmd);
            cmd.seq     = ++st->ctrl.cmd_seq;
            cmd.i_max_a = 235.0f;
            {
                /* Smooth outer dyno speed governor feeding ODE_MODE_TORQUE_MTPA (zero step-OCP spikes!) */
                float w_tgt = (act ? act->target_rpm : 1800.0f) * (ODE_BR_2PI / 60.0f);
                float w_err = w_tgt - lv->omega_m_rads;
                float t_gov = lv->load_torque_nm + 0.85f * w_err;
                if (t_gov >  155.0f) t_gov =  155.0f;
                if (t_gov < -120.0f) t_gov = -120.0f;
                cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
                cmd.torque_ref_nm = t_gov;
            }
            if (st->ctrl.fault_mask == 0u && b->mm_ipc->r5f.active_faults != 0u && b->mm_tb) {
                uint32_t tbst = hw_r32(b->mm_tb, ODE_TB_REG_STATUS);
                if ((tbst & ODE_STAT_OCP_LIVE) == 0u) {
                    hw_w32(b->mm_tb, ODE_TB_REG_STATUS_CLR, ODE_STAT_FAULT_MASK);
                    ODE_IPC_DSB();
                    cmd.flags |= ODE_CMD_FLAG_FAULT_RESET;
                }
            }
            if (st->ctrl.extra_delay_steps > 0) {
                /* Encoded per firmware/r5f/r5f_foc_main.c: >=100.0 us carries extra_delay_steps */
                cmd.deadtime_us = 100.0f + (float)st->ctrl.extra_delay_steps;
            }
            if (ocp_reset_req) {
                cmd.flags |= ODE_CMD_FLAG_FAULT_RESET;
                st->ctrl.ocp_reset_pulse = 0;
            }
            if (user_throttle > 0.05f) {
                cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
                cmd.torque_ref_nm = 220.0f * user_throttle;
            } else if (user_brake) {
                cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
                cmd.torque_ref_nm = -120.0f;
            }
            (void)ode_ipc_cmd_push(b->mm_ipc, &cmd);
            b->mm_ipc->a53.a53_heartbeat = b->mm_ipc->a53.a53_heartbeat + 1u;
        }

        /* 5. Drain all pending R5F -> A53 telemetry samples & feed real-data DSP views */
        OdeR5fToA53Sample s;
        int drained = 0;
        while (drained < 128 && ode_ipc_telem_pop(b->mm_ipc, &s)) {
            dash_state_ingest_r5f_sample(st, &s);
            hw_ingest_sample_derived(b, st, &s);
            drained++;
        }

        /* Compute real-sample 4096-pt FFT at ~5 Hz once buffer has samples */
        b->hw_fft_frames++;
        if (b->hw_fft_fill >= 256 && (b->hw_fft_frames % 5) == 0) {
            uint32_t decim = b->mm_ipc->a53.telem_decim;
            if (decim == 0u) decim = 20u;
            float fs_telem = 20000.0f / (float)decim;
            float fe_hz = fabsf(lv->omega_m_rads) * (float)st->motor.pole_pairs / ODE_BR_2PI;
            lv->scope_fs_hz = fs_telem;

            /* Unwrap circular FFT window into contiguous temporary arrays when wrapped */
            if (b->hw_fft_fill >= (int)DASH_FFT_N) {
                float tmp_p[DASH_FFT_N], tmp_d[DASH_FFT_N];
                int cur = st->fft_fill_idx % (int)DASH_FFT_N;
                for (int k = 0; k < (int)DASH_FFT_N; ++k) {
                    int idx = (cur + k) % (int)DASH_FFT_N;
                    tmp_p[k] = st->fft_in_phase[idx];
                    tmp_d[k] = st->fft_in_dq[idx];
                }
                dash_fft_compute(&st->fft_phase_ctx, tmp_p, fs_telem, 0.35f, fe_hz, (float)st->motor.f_pwm_hz, 0);
                dash_fft_compute(&st->fft_dq_ctx,    tmp_d, fs_telem, 0.35f, fe_hz, (float)st->motor.f_pwm_hz, 1);
                sync_fft_view_hw(&st->fft_phase_ctx, &lv->fft_phase);
                sync_fft_view_hw(&st->fft_dq_ctx,    &lv->fft_dq);
            }
        }

        /* 6. Read live ode_hil_plant ground-truth telemetry (thermal, power, energy balance) */
        if (b->mm_hil) {
            uint32_t hil_stat = hw_r32(b->mm_hil, ODE_HIL_REG_STATUS);
            uint32_t hil_step = hw_r32(b->mm_hil, ODE_HIL_REG_STEP_COUNT);
            int32_t  t_mag_q8 = (int32_t)hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_T_MAG);
            int32_t  t_wnd_q8 = (int32_t)hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_T_WND);
            int32_t  loss_q16 = (int32_t)hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_LOSS_W);
            int32_t  p_dc_q8  = (int32_t)hw_r32(b->mm_hil, ODE_HIL_REG_P_DC_Q8);
            int32_t  p_mc_q8  = (int32_t)hw_r32(b->mm_hil, ODE_HIL_REG_P_MECH_Q8);
            int32_t  pdc1s_q8 = (int32_t)hw_r32(b->mm_hil, ODE_HIL_REG_P_DC_1S_Q8);
            int32_t  res1s_q8 = (int32_t)hw_r32(b->mm_hil, ODE_HIL_REG_P_RESID_1S_Q8);
            uint32_t th_aux   = hw_r32(b->mm_hil, ODE_HIL_REG_THERM_AUX_Q87);

            lv->hil_step_count = hil_step;
            lv->t_mag_true_c   = ODE_FROM_Q8_8_F(t_mag_q8);
            lv->t_wnd_c        = ODE_FROM_Q8_8_F(t_wnd_q8);
            {
                float tc = ODE_FROM_Q8_7_F(ODE_UNPACK_HI16_S(th_aux));
                lv->t_coolant_c = (tc >= 10.0f && tc <= 120.0f) ? tc : 40.0f;
            }
            lv->p_elec_kw    = ODE_FROM_Q8_8_F(p_dc_q8) * 1e-3f;
            lv->p_mech_kw    = ODE_FROM_Q8_8_F(p_mc_q8) * 1e-3f;
            lv->p_dc_1s_kw   = ODE_FROM_Q8_8_F(pdc1s_q8) * 1e-3f;
            lv->p_resid_1s_w = ODE_FROM_Q8_8_F(res1s_q8);
            (void)loss_q16;

            lv->eta_inst = (fabsf(lv->p_elec_kw) > 0.2f)
                         ? fminf(fabsf(lv->p_mech_kw / lv->p_elec_kw), 0.99f)
                         : 0.0f;
            {
                float denom = fmaxf(fabsf(lv->p_dc_1s_kw * 1000.0f), 100.0f);
                lv->energy_bal_err_pct = 100.0f * fabsf(lv->p_resid_1s_w) / denom;
            }

            /* Read ground-truth dyno speed & shaft torque directly from PL HIL testbench sensors */
            lv->te_nm          = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_TE));
            lv->omega_m_rads   = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_OMEGA));
            lv->rpm            = lv->omega_m_rads * (60.0f / ODE_BR_2PI);
            lv->theta_true_rad = ODE_FROM_Q0_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_THETA_E) & 0xFFFFu) * ODE_BR_2PI;

            /* If R5F delivered no telemetry samples this frame, populate live electricals from PL HIL */
            if (drained == 0) {
                lv->ia_a           = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_IA));
                lv->ib_a           = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_IB));
                lv->ic_a           = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_IC));
                lv->vdc_v          = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_VDC));
                lv->id_a           = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_ID));
                lv->iq_a           = ODE_FROM_Q16_16_F(hw_r32(b->mm_hil, ODE_HIL_REG_TRUE_IQ));
            }
            lv->safety_status = (lv->safety_status & ~ODE_STAT_HIL_RUN) | (hil_stat & ODE_STAT_HIL_RUN);
        }

        /* 7. Trigger PL Virtual Temperature NN at 10 Hz (raw-sensor EWMA -> live PL wires to R5F) */
        b->nn_accum_s += dt;
        if (b->mm_nn && (b->nn_accum_s >= 0.1 || !b->nn_inited || st->ctrl.derate_en != b->last_derate_en)) {
            b->nn_accum_s = 0.0;
            hw_nn_step_raw_ewma(b, st, 0);
        }

        /* 8. Read atomic 64-bit PL timebase, hardware safety status & 3x BRAM histograms */
        if (b->mm_tb) {
            lv->pl_ts_cyc     = hw_read_time64(b->mm_tb);
            lv->sim_time_s    = (double)lv->pl_ts_cyc * ODE_PL_TICK_NS * 1e-9;
            lv->safety_status = hw_r32(b->mm_tb, ODE_TB_REG_STATUS);
            poll_hw_histograms(b, st, dt);
        }

        /* Track live HIL & R5F rates for X-Ray */
        if (dt > 0.001) {
            uint32_t d_hil = lv->hil_step_count - b->last_hil_steps;
            uint32_t isr_now = b->mm_ipc->r5f.isr_count;
            uint32_t d_isr = isr_now - b->last_r5f_isrs;
            if (b->last_hil_steps != 0u && d_hil < 5000000u) {
                lv->eng_rate_hz[0] = (float)d_hil / (float)dt;
            }
            if (b->last_r5f_isrs != 0u && d_isr < 500000u) {
                lv->eng_rate_hz[1] = (float)d_isr / (float)dt;
            }
            b->last_hil_steps = lv->hil_step_count;
            b->last_r5f_isrs  = isr_now;
        }
        return;
    }

    /* SIL Mode (ARC-07): run exact production foc_core.c + sil_plant.c + full DSP demo update */
    st->live.hw_mode = 0;
    if (b->sil) {
        if (st->act_id != b->last_act_id) {
            const DashActSpec *act = dash_act_spec(st->act_id);
            float init_t_mag = (st->act_id == 4) ? 105.0f : 52.0f;
            ode_sil_reset_act(b->sil, st->act_id, act ? act->target_rpm * 0.4f : 1200.0f, init_t_mag);
            b->last_act_id = st->act_id;
        }

        const DashActSpec *act = dash_act_spec(st->act_id);
        OdeSilCmdIn scmd;
        memset(&scmd, 0, sizeof(scmd));
        scmd.ctrl_mode         = (st->act_id == 3 || st->act_id == 5) ? 4 : 3;
        scmd.torque_ref_nm     = act ? act->target_torque_nm : 120.0f;
        if (user_throttle > 0.05f) scmd.torque_ref_nm = 225.0f * user_throttle;
        if (user_brake)            scmd.torque_ref_nm = -110.0f;
        scmd.omega_ref_rads    = (act ? act->target_rpm : 1500.0f) * (ODE_BR_2PI / 60.0f);
        scmd.bw_curr_hz        = st->ctrl.bw_curr_hz;
        scmd.bw_speed_hz       = st->ctrl.bw_speed_hz;
        scmd.extra_delay_steps = st->ctrl.extra_delay_steps;
        scmd.decoupling_en     = st->ctrl.decoupling_en;
        scmd.sensorless_en     = st->ctrl.sensorless_en;
        scmd.chirp_active      = st->ctrl.chirp_active;
        scmd.road_grade_pct    = st->ctrl.road_grade_pct;
        scmd.thermal_timelapse = st->ctrl.thermal_timelapse;
        scmd.fault_mask        = st->ctrl.fault_mask;
        scmd.reset_fault       = st->ctrl.ocp_reset_pulse;

        /* Advance real 20 kHz SIL loop (40 substeps/frame = 1 kHz closed-loop while keeping Mode A p99 <= 50 ms) */
        int n_sub = (st->mode == DASH_MODE_A_COCKPIT || st->mode == DASH_MODE_B_SPLIT) ? 40 : 80;

        OdeSilSampleOut sout;
        memset(&sout, 0, sizeof(sout));
        for (int k = 0; k < n_sub; ++k) {
            ode_sil_step_20khz(b->sil, &scmd, &sout);
            scmd.reset_fault = 0;
            uint32_t exec_pl_cyc = (uint32_t)(sout.foc_exec_us * 142.857143f);
            uint32_t bin = ode_hist_cycles_to_bin(exec_pl_cyc);
            b->sil_hist_bins[bin]++;
            b->sil_hist_total++;
            if (exec_pl_cyc < b->sil_hist_min_cyc) b->sil_hist_min_cyc = exec_pl_cyc;
            if (exec_pl_cyc > b->sil_hist_max_cyc) b->sil_hist_max_cyc = exec_pl_cyc;
            if (exec_pl_cyc > ODE_ISR_EXEC_DEFAULT_DEADLINE) b->sil_hist_misses++;

            /* Decimate 1:5 into OdeDashState R5F ingestion pipeline (FFT, Bode, scope, trails) */
            if ((k % 5) == 0) {
                OdeR5fToA53Sample rs;
                memset(&rs, 0, sizeof(rs));
                rs.ts_cyc        = sout.ts_cyc;
                rs.seq           = ++b->sil_step_cnt;
                rs.fault_flags   = sout.fault_flags;
                rs.id_a          = sout.id_a;
                rs.iq_a          = sout.iq_a;
                rs.id_ref_a      = sout.id_ref_a;
                rs.iq_ref_a      = sout.iq_ref_a;
                rs.ud_v          = sout.ud_v;
                rs.uq_v          = sout.uq_v;
                rs.ia_a          = sout.ia_a;
                rs.ib_a          = sout.ib_a;
                rs.ic_a          = sout.ic_a;
                rs.vdc_v         = sout.vdc_v;
                rs.omega_m_rads  = sout.omega_m_rads;
                rs.theta_e_rad   = sout.theta_true_rad;
                rs.theta_est_rad = sout.theta_est_rad;
                rs.te_est_nm     = sout.te_nm;
                rs.t_mag_nn_c    = sout.t_mag_nn_c;
                rs.duty_a_q16    = ODE_TO_Q0_16(sout.da);
                rs.duty_b_q16    = ODE_TO_Q0_16(sout.db);
                rs.duty_c_q16    = ODE_TO_Q0_16(sout.dc);
                rs.derate_q16    = ODE_TO_Q0_16(sout.derate_factor);
                rs.isr_lat_cyc   = 48u;
                rs.isr_exec_cyc  = exec_pl_cyc;
                rs.ctrl_mode     = (uint16_t)scmd.ctrl_mode;
                dash_state_ingest_r5f_sample(st, &rs);
            }
        }

        /* Also step vehicle/ACC, validation & X-ray views cleanly */
        dash_state_step_demo(st, dt_wall_s);
        /* Overlay real SIL ground-truth + measured histogram onto live snapshot */
        st->live.hw_mode       = 0;
        st->live.load_torque_nm = (float)st->live.veh.load_torque_nm;
        st->live.t_mag_true_c  = sout.t_mag_true_c;
        st->live.t_mag_nn_c    = sout.t_mag_nn_c;
        st->live.t_wnd_c       = sout.t_wnd_c;
        st->live.t_coolant_c   = sout.t_coolant_c;
        st->live.derate_scale  = sout.derate_factor;
        st->live.derate_active = sout.derate_active;
        st->live.hfi_carrier_v = sout.hfi_carrier_v;
        st->live.hfi_demod_a   = sout.hfi_demod_a;
        dash_state_ingest_hist(st, ODE_HIST_ID_ISR_EXEC, b->sil_hist_bins,
                               b->sil_hist_total, b->sil_hist_misses,
                               b->sil_hist_min_cyc, b->sil_hist_max_cyc,
                               ODE_ISR_EXEC_DEFAULT_DEADLINE);
    } else {
        dash_state_step_demo(st, dt_wall_s);
    }
}
