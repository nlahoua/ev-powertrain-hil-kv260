/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Cortex-R5F_0 Hardware Abstraction (GIC PL390, LPD PL Ctrl, IPC BRAM)
 * Separated cleanly from foc_core.h to avoid any enum namespace clash.
 */

#ifndef ODE_R5F_HW_H
#define ODE_R5F_HW_H

#include <stdint.h>

/* ZynqMP RPU PL390 GIC (verified from Vitis 2026.2 ZynqMP xparameters_ps.h) */
#define ODE_RPU_GICD_BASE       0xF9000000u
#define ODE_RPU_GICC_BASE       0xF9001000u
#define ODE_PL_IRQ_PWM_MID      122u /* pl_ps_irq0[1] = GIC SPI 90 (ID 122) */

/* BTCM diagnostic/benchmark mailbox at 0x0002F000 (A53 phys 0xFFE2F000) */
#define ODE_R5F_DIAG_MAGIC      0x0DE0F0C1u /* "ODE FOC1" */

typedef struct {
    volatile uint32_t magic;
    volatile uint32_t mode_active;      /* 0=boot, 1=PL_IRQ_LIVE, 2=TCM_BENCH */
    volatile uint32_t heartbeat;
    volatile uint32_t isr_count;
    volatile uint32_t bench_enc_min_cyc;
    volatile uint32_t bench_enc_avg_cyc;
    volatile uint32_t bench_enc_max_cyc;
    volatile uint32_t bench_hfi_min_cyc;
    volatile uint32_t bench_hfi_avg_cyc;
    volatile uint32_t bench_hfi_max_cyc;
    volatile uint32_t bench_iters;
    volatile uint32_t r5f_clk_est_hz;
    volatile uint32_t isr_lat_last_pl;
    volatile uint32_t isr_exec_last_pl;
    volatile uint32_t isr_exec_max_pl;
    volatile uint32_t foc_misses;
    volatile uint32_t active_faults;
    volatile uint32_t last_te_q16;
} OdeR5fDiagMbox;

/* Snapshot of PL LPD sensor registers read in 20 kHz ISR */
typedef struct {
    uint64_t ts_cyc;
    float    ia_a;
    float    ib_a;
    float    ic_a;
    float    vdc_v;
    float    theta_enc_rad;
    uint8_t  enc_valid;
    float    t_mag_nn_c;
    float    t_wnd_nn_c;
    uint32_t hw_status;
} OdePlSensorSnap;

/* Decoded A53 -> R5F IPC command */
typedef struct {
    uint32_t seq;
    uint32_t flags;
    uint32_t ipc_mode; /* OdeCtrlMode from ode_ipc_shm.h */
    float    torque_ref_nm;
    float    omega_ref_rads;
    float    bw_curr_hz;
    float    bw_speed_hz;
    float    deadtime_us;
    float    chirp_amp;
    float    chirp_f0_hz;
    float    chirp_f1_hz;
    float    chirp_dur_s;
    float    i_max_a;
    float    v_max_ratio;
} OdeR5fIpcCmd;

/* Telemetry sample pushed R5F -> A53 via dual-port BRAM */
typedef struct {
    uint64_t ts_cyc;
    uint32_t seq;
    uint32_t fault_flags;
    float    id_a, iq_a, id_ref_a, iq_ref_a;
    float    ud_v, uq_v;
    float    ia_a, ib_a, ic_a, vdc_v;
    float    omega_m_rads, theta_e_rad, theta_est_rad;
    float    te_est_nm, t_mag_nn_c;
    float    da, db, dc, derate_factor;
    uint32_t isr_lat_cyc, isr_exec_cyc;
    uint16_t ctrl_mode, ctrl_flags;
} OdeR5fIpcTelem;

static inline uint32_t r5f_read_pmccntr(void) {
    uint32_t v;
    __asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(v));
    return v;
}

extern void r5f_enable_irq(void);
extern void r5f_disable_irq(void);

int      r5f_hw_pl_present(void);
void     r5f_hw_gic_init_pwm_irq(void);
uint32_t r5f_hw_gic_ack(void);
void     r5f_hw_gic_eoi(uint32_t iar);

void     r5f_hw_isr_mark_enter(void);
void     r5f_hw_isr_mark_exit(uint32_t *lat_pl_out, uint32_t *exec_pl_out);
void     r5f_hw_read_sensors(OdePlSensorSnap *snap, float i_fs_a, float v_fs_v);
void     r5f_hw_write_pwm(float da, float db, float dc, uint8_t gate_en);
void     r5f_hw_ack_pwm_irq(void);

void     r5f_hw_ipc_init(void);
void     r5f_hw_ipc_update_status(uint32_t state, uint32_t heartbeat, uint32_t isr_cnt,
                                  uint32_t lat_pl, uint32_t exec_pl, uint32_t exec_min_pl,
                                  uint32_t exec_max_pl, uint32_t misses, uint32_t pmu_ccnt,
                                  uint32_t faults, uint32_t cmd_seq);
int      r5f_hw_ipc_pop_cmd(OdeR5fIpcCmd *cmd_out);
void     r5f_hw_ipc_push_telem(const OdeR5fIpcTelem *t);
uint32_t r5f_hw_ipc_get_decim(void);

#endif /* ODE_R5F_HW_H */
