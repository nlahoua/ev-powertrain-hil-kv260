/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Production Cortex-R5F_0 20 kHz FOC TCM Firmware (ARC-03, CTL-01..12)
 *
 * Runs 100% inside ATCM + BTCM with hardware VFPv3-D16 FPU:
 *   - Live PL Mode (default when ODE_LPD_R5F_CTRL_BASE magic == "ODER"):
 *       Triggered by PL PWM-midpoint IRQ (pl_ps_irq0[1] -> GIC ID 122) at 20 kHz.
 *       Reads ADC/encoder sensors -> executes foc_core_step() -> commits double-buffered
 *       SVPWM duties + feeds PL watchdog -> logs exact ISR latency & exec cycles to PL BRAM
 *       histograms -> exchanges commands & decimated >=1 kHz telemetry via 16 KB dual-port BRAM.
 *   - Silicon Benchmark Mode (-DODE_R5F_BENCH_MODE):
 *       Measures exact PMU cycle distributions of foc_core_step() in TCM silicon across
 *       encoder MTPA+FW and sensorless HFI+PLL+Chirp workloads and publishes to BTCM mailbox.
 */

#include "foc_core.h"
#include "r5f_hw.h"

#include <stdint.h>

/* ADC full-scale matching P1 default config (sim/reference/configs/p1_default.json) */
#define ODE_P1_ADC_I_FS_A   500.0f
#define ODE_P1_ADC_V_FS_V   600.0f

/* IPC bitmasks mirrored from ode_ipc_shm.h (avoiding enum conflict with foc_core.h) */
#define IPC_FLAG_GATE_EN        (1u << 0)
#define IPC_FLAG_DECOUPLING     (1u << 1)
#define IPC_FLAG_SENSORLESS     (1u << 5)
#define IPC_FLAG_CHIRP_EN       (1u << 7)
#define IPC_FLAG_FAULT_RESET    (1u << 9)

__attribute__((section(".ode_r5f_mbox")))
static OdeR5fDiagMbox g_diag;

static OdeFocParams  g_params;
static OdeFocState   g_foc;
static OdeFocCmd     g_cmd;
static OdeFocOutputs g_out;

static volatile uint32_t g_isr_count      = 0u;
static volatile uint32_t g_telem_seq      = 0u;
static volatile uint32_t g_last_cmd_seq   = 0u;
static volatile uint32_t g_last_cmd_flags = 0u;
static volatile uint32_t g_last_lat_pl    = 0u;
static volatile uint32_t g_last_exec_pl   = 0u;
static volatile uint32_t g_min_exec_pl    = 0xFFFFFFFFu;
static volatile uint32_t g_max_exec_pl    = 0u;
static volatile uint32_t g_foc_misses     = 0u;

static void apply_ipc_cmd(const OdeR5fIpcCmd *c) {
    g_last_cmd_seq   = c->seq;
    g_last_cmd_flags = c->flags;

    if (c->flags & IPC_FLAG_FAULT_RESET) {
        foc_clear_faults(&g_foc);
    }

    int params_changed = 0;
    if (c->bw_curr_hz >= 50.0f && c->bw_curr_hz <= 4000.0f && c->bw_curr_hz != g_params.bw_i_hz) {
        g_params.bw_i_hz = c->bw_curr_hz;
        params_changed = 1;
    }
    if (c->bw_speed_hz >= 1.0f && c->bw_speed_hz <= 200.0f && c->bw_speed_hz != g_params.bw_w_hz) {
        g_params.bw_w_hz = c->bw_speed_hz;
        params_changed = 1;
    }
    if (c->i_max_a >= 10.0f && c->i_max_a <= 500.0f && c->i_max_a != g_params.i_max_a) {
        g_params.i_max_a = c->i_max_a;
        params_changed = 1;
    }
    if (c->v_max_ratio >= 0.5f && c->v_max_ratio <= 1.0f && c->v_max_ratio != g_params.v_max_margin) {
        g_params.v_max_margin = c->v_max_ratio;
        params_changed = 1;
    }
    if (params_changed) {
        foc_update_params(&g_foc, &g_params);
    }

    if (!(c->flags & IPC_FLAG_GATE_EN) || c->ipc_mode == 0u) {
        g_cmd.mode = ODE_MODE_SAFE_OFF;
    } else if (c->ipc_mode == 1u) {
        g_cmd.mode = ODE_MODE_OPEN_LOOP_VF;
    } else if (c->ipc_mode == 4u) {
        g_cmd.mode = ODE_MODE_SPEED;
    } else {
        g_cmd.mode = ODE_MODE_TORQUE;
    }

    g_cmd.torque_ref_nm      = c->torque_ref_nm;
    g_cmd.omega_ref_rad_s    = c->omega_ref_rads;
    g_cmd.decoupling_enabled = (uint8_t)((c->flags & IPC_FLAG_DECOUPLING) ? 1u : 0u);
    g_cmd.enc_enabled        = (uint8_t)((c->flags & IPC_FLAG_SENSORLESS) ? 0u : 1u);
    g_cmd.sensorless_fallback = 1u;

    /* Encode extra integer sample delay (0..8) in integer floor of deadtime_us if >= 100 us marker,
     * otherwise keep 0. */
    if (c->deadtime_us >= 100.0f && c->deadtime_us <= 108.5f) {
        g_cmd.extra_delay_steps = (uint8_t)(c->deadtime_us - 100.0f);
    } else {
        g_cmd.extra_delay_steps = 0u;
    }

    if (c->flags & IPC_FLAG_CHIRP_EN) {
        OdeExciteCfg exc;
        exc.mode        = ODE_EXCITE_CHIRP_LOG;
        exc.amplitude_a = (c->chirp_amp > 0.1f) ? c->chirp_amp : 10.0f;
        exc.f_start_hz  = (c->chirp_f0_hz > 1.0f) ? c->chirp_f0_hz : 20.0f;
        exc.f_end_hz    = (c->chirp_f1_hz > exc.f_start_hz) ? c->chirp_f1_hz : 3500.0f;
        exc.duration_s  = (c->chirp_dur_s > 0.05f) ? c->chirp_dur_s : 1.0f;
        exc.repeat      = 1u;
        foc_configure_excitation(&g_foc, &exc);
    } else if (g_foc.excite_cfg.mode != ODE_EXCITE_OFF) {
        OdeExciteCfg exc = { ODE_EXCITE_OFF, 0.0f, 0.0f, 0.0f, 1.0f, 0u };
        foc_configure_excitation(&g_foc, &exc);
    }
}

/* 20 kHz PWM-Midpoint Hardware Interrupt Service Routine (100% TCM) */
void r5f_irq_handler_c(void) {
    uint32_t iar = r5f_hw_gic_ack();
    uint32_t irq_id = iar & 0x3FFu;

    if (irq_id == ODE_PL_IRQ_PWM_MID) {
        r5f_hw_isr_mark_enter();

        /* 1. Read coherently latched ADC/encoder/NN sensors (CTL-01) */
        OdePlSensorSnap snap;
        r5f_hw_read_sensors(&snap, ODE_P1_ADC_I_FS_A, ODE_P1_ADC_V_FS_V);

        /* 2. Drain any pending A53 command from dual-port BRAM */
        OdeR5fIpcCmd ipc_cmd;
        while (r5f_hw_ipc_pop_cmd(&ipc_cmd)) {
            apply_ipc_cmd(&ipc_cmd);
        }

        /* 3. Populate sensor-only struct and run deterministic FOC (CTL-02) */
        OdeFocSensors sens;
        sens.ia             = snap.ia_a;
        sens.ib             = snap.ib_a;
        sens.ic             = snap.ic_a;
        sens.theta_enc_rad  = snap.theta_enc_rad;
        sens.enc_valid      = snap.enc_valid;
        sens.vdc_v          = (snap.vdc_v > 10.0f) ? snap.vdc_v : 400.0f;
        sens.t_coolant_c    = 40.0f;
        sens.t_winding_c    = snap.t_wnd_nn_c;
        sens.t_mag_nn_est_c = snap.t_mag_nn_c;
        sens.fault_flags    = (snap.hw_status & 0x03u) ? ODE_FAULT_EXTERNAL_HW : ODE_FAULT_NONE;

        foc_core_step(&g_foc, &sens, &g_cmd, &g_out);

        /* 4. Commit double-buffered SVPWM duties + feed hardware watchdog (CTL-12) */
        r5f_hw_write_pwm(g_out.da, g_out.db, g_out.dc, g_out.pwm_enable);
        r5f_hw_ack_pwm_irq();

        /* 5. Close PL hardware ISR latency/exec histogram measurement (CTL-11) */
        uint32_t lat_pl = 0u, exec_pl = 0u;
        r5f_hw_isr_mark_exit(&lat_pl, &exec_pl);

        uint32_t cnt = ++g_isr_count;
        g_last_lat_pl  = lat_pl;
        g_last_exec_pl = exec_pl;
        if (exec_pl < g_min_exec_pl) g_min_exec_pl = exec_pl;
        if (exec_pl > g_max_exec_pl) g_max_exec_pl = exec_pl;
        if (exec_pl > 7143u) g_foc_misses++;

        /* 6. Push decimated telemetry (>=1 kHz) to A53 dual-port BRAM */
        uint32_t decim = r5f_hw_ipc_get_decim();
        if ((cnt % decim) == 0u) {
            OdeR5fIpcTelem t;
            t.ts_cyc        = snap.ts_cyc;
            t.seq           = ++g_telem_seq;
            t.fault_flags   = g_out.fault_latched | (snap.hw_status & 0x0Fu);
            t.id_a          = g_out.id_meas;
            t.iq_a          = g_out.iq_meas;
            t.id_ref_a      = g_out.id_ref;
            t.iq_ref_a      = g_out.iq_ref;
            t.ud_v          = g_out.vd_cmd;
            t.uq_v          = g_out.vq_cmd;
            t.ia_a          = sens.ia;
            t.ib_a          = sens.ib;
            t.ic_a          = sens.ic;
            t.vdc_v         = sens.vdc_v;
            t.omega_m_rads  = g_out.omega_mech_est;
            t.theta_e_rad   = g_out.theta_ctrl;
            t.theta_est_rad = g_out.theta_est;
            t.te_est_nm     = g_out.torque_est_nm;
            t.t_mag_nn_c    = sens.t_mag_nn_est_c;
            t.da            = g_out.da;
            t.db            = g_out.db;
            t.dc            = g_out.dc;
            t.derate_factor = g_out.derate_factor;
            t.isr_lat_cyc   = lat_pl;
            t.isr_exec_cyc  = exec_pl;
            t.ctrl_mode     = (uint16_t)g_cmd.mode;
            t.ctrl_flags    = (uint16_t)(g_last_cmd_flags & 0xFFFFu);
            r5f_hw_ipc_push_telem(&t);
        }

        /* Update BTCM diag + BRAM status every 200 ISRs (100 Hz) */
        if ((cnt % 200u) == 0u) {
            uint32_t st = (g_out.fault_latched != 0u) ? 4u : (g_out.pwm_enable ? 3u : 1u);
            r5f_hw_ipc_update_status(st, cnt / 200u, cnt, lat_pl, exec_pl,
                                     g_min_exec_pl, g_max_exec_pl, g_foc_misses,
                                     r5f_read_pmccntr(), g_out.fault_latched, g_last_cmd_seq);
            g_diag.heartbeat       = cnt / 200u;
            g_diag.isr_count       = cnt;
            g_diag.isr_lat_last_pl = lat_pl;
            g_diag.isr_exec_last_pl = exec_pl;
            g_diag.isr_exec_max_pl = g_max_exec_pl;
            g_diag.foc_misses      = g_foc_misses;
            g_diag.active_faults   = g_out.fault_latched;
            g_diag.last_te_q16     = (uint32_t)(int32_t)(g_out.torque_est_nm * 65536.0f);
        }
    }

    r5f_hw_gic_eoi(iar);
}

#ifdef ODE_R5F_BENCH_MODE
/* Run exact real silicon TCM benchmark of foc_core_step() without PL overlay */
static void run_tcm_silicon_benchmark(void) {
    const uint32_t N_ITERS = 16384u; /* Power-of-2 for shift division; ~0.82 s @ 20 kHz */
    OdeFocSensors sens;
    OdeFocCmd cmd;
    OdeFocOutputs out;

    g_diag.mode_active = 2u;
    g_diag.bench_iters = N_ITERS;

    /* Workload 1: Encoder MTPA + Field Weakening (high speed 6000 rpm, 180 Nm) */
    foc_params_default_p1(&g_params);
    foc_core_init(&g_foc, &g_params);
    cmd.mode                = ODE_MODE_TORQUE;
    cmd.torque_ref_nm       = 180.0f;
    cmd.omega_ref_rad_s     = 0.0f;
    cmd.enc_enabled         = 1u;
    cmd.decoupling_enabled  = 1u;
    cmd.sensorless_fallback = 1u;
    cmd.extra_delay_steps   = 0u;

    uint32_t c_min = 0xFFFFFFFFu, c_max = 0u;
    uint64_t c_sum = 0ULL;
    float theta = 0.0f;
    for (uint32_t i = 0u; i < N_ITERS; ++i) {
        theta += 0.0314159f; /* ~6000 rpm mech */
        if (theta >= 6.2831853f) theta -= 6.2831853f;
        sens.ia = 120.0f;
        sens.ib = -80.0f;
        sens.ic = -40.0f;
        sens.theta_enc_rad = theta;
        sens.enc_valid = 1u;
        sens.vdc_v = 400.0f;
        sens.t_coolant_c = 45.0f;
        sens.t_winding_c = 85.0f;
        sens.t_mag_nn_est_c = 148.0f; /* triggers NN-08 derating too */
        sens.fault_flags = ODE_FAULT_NONE;

        uint32_t t0 = r5f_read_pmccntr();
        foc_core_step(&g_foc, &sens, &cmd, &out);
        uint32_t dt = r5f_read_pmccntr() - t0;

        if (dt < c_min) c_min = dt;
        if (dt > c_max) c_max = dt;
        c_sum += (uint64_t)dt;
    }
    g_diag.bench_enc_min_cyc = c_min;
    g_diag.bench_enc_avg_cyc = (uint32_t)(c_sum >> 14);
    g_diag.bench_enc_max_cyc = c_max;

    /* Workload 2: Worst-case Sensorless HFI Lock-In + PLL + Chirp + Delay */
    foc_core_init(&g_foc, &g_params);
    OdeExciteCfg exc = { ODE_EXCITE_CHIRP_LOG, 12.0f, 20.0f, 3500.0f, 1.0f, 1u };
    foc_configure_excitation(&g_foc, &exc);
    cmd.enc_enabled       = 0u; /* pure sensorless HFI + PLL */
    cmd.extra_delay_steps = 2u;

    c_min = 0xFFFFFFFFu;
    c_max = 0u;
    c_sum = 0ULL;
    for (uint32_t i = 0u; i < N_ITERS; ++i) {
        sens.ia = 95.0f + (float)(i & 15u) * 0.5f;
        sens.ib = -55.0f;
        sens.ic = -40.0f - (float)(i & 15u) * 0.5f;
        sens.theta_enc_rad = 0.0f;
        sens.enc_valid = 0u;
        sens.vdc_v = 395.0f;
        sens.t_coolant_c = 45.0f;
        sens.t_winding_c = 95.0f;
        sens.t_mag_nn_est_c = 152.0f;
        sens.fault_flags = ODE_FAULT_NONE;

        uint32_t t0 = r5f_read_pmccntr();
        foc_core_step(&g_foc, &sens, &cmd, &out);
        uint32_t dt = r5f_read_pmccntr() - t0;

        if (dt < c_min) c_min = dt;
        if (dt > c_max) c_max = dt;
        c_sum += (uint64_t)dt;
    }
    g_diag.bench_hfi_min_cyc = c_min;
    g_diag.bench_hfi_avg_cyc = (uint32_t)(c_sum >> 14);
    g_diag.bench_hfi_max_cyc = c_max;
    g_diag.last_te_q16       = (uint32_t)(int32_t)(out.torque_est_nm * 65536.0f);
    g_diag.isr_count         = N_ITERS * 2u;

    /* Continuous heartbeat so host can verify live clock & completion */
    uint32_t hb = 0u;
    for (;;) {
        g_diag.heartbeat = ++hb;
        uint32_t s = r5f_read_pmccntr();
        while ((r5f_read_pmccntr() - s) < 381000u) {
            __asm__ volatile("nop");
        }
    }
}
#endif

int main(void) {
    g_diag.magic       = ODE_R5F_DIAG_MAGIC;
    g_diag.mode_active = 0u;
    g_diag.heartbeat   = 0u;
    g_diag.isr_count   = 0u;

    foc_params_default_p1(&g_params);
    foc_core_init(&g_foc, &g_params);
    g_cmd.mode                = ODE_MODE_SAFE_OFF;
    g_cmd.torque_ref_nm       = 0.0f;
    g_cmd.omega_ref_rad_s     = 0.0f;
    g_cmd.enc_enabled         = 1u;
    g_cmd.decoupling_enabled  = 1u;
    g_cmd.sensorless_fallback = 1u;
    g_cmd.extra_delay_steps   = 0u;

#ifdef ODE_R5F_BENCH_MODE
    run_tcm_silicon_benchmark();
#else
    if (r5f_hw_pl_present()) {
        g_diag.mode_active = 1u;
        r5f_hw_ipc_init();
        r5f_hw_gic_init_pwm_irq();
        r5f_enable_irq();
        for (;;) {
            __asm__ volatile("wfi");
        }
    } else {
        /* Safe idle heartbeat if PL overlay is not loaded */
        g_diag.mode_active = 3u;
        uint32_t hb = 0u;
        for (;;) {
            g_diag.heartbeat = ++hb;
            uint32_t s = r5f_read_pmccntr();
            while ((r5f_read_pmccntr() - s) < 381000u) {
                __asm__ volatile("nop");
            }
        }
    }
#endif
    return 0;
}
