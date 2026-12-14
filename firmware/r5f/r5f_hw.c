/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Cortex-R5F_0 Hardware Driver & Bare-Metal Runtime Helpers
 * Implements ZynqMP PL390 GIC setup, M_AXI_HPM0_LPD MMIO, Dual-Port BRAM IPC,
 * and minimal freestanding memcpy/memset (zero libc dependency).
 */

#include "r5f_hw.h"
#include "../../hardware/common/ode_regs.h"
#include "../../hardware/common/ode_ipc_shm.h"

#include <stddef.h>

/* Freestanding memcpy/memset required by GCC struct copy/zeroing in foc_core.c */
void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) {
        *d++ = *s++;
    }
    return dst;
}

void *memset(void *dst, int c, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    uint8_t v = (uint8_t)c;
    while (n--) {
        *d++ = v;
    }
    return dst;
}

static inline uint32_t mmio_r32(uint32_t addr) {
    return *(volatile uint32_t *)addr;
}

static inline void mmio_w32(uint32_t addr, uint32_t val) {
    *(volatile uint32_t *)addr = val;
}

static inline volatile OdeIpcShm *ipc_shm(void) {
    return (volatile OdeIpcShm *)ODE_LPD_IPC_BASE;
}

int r5f_hw_pl_present(void) {
    return (mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_MAGIC) == ODE_R5F_MAGIC_VALUE) ? 1 : 0;
}

/* ============================================================================
 * ZynqMP RPU PL390 GIC (GICD @ 0xF9000000, GICC @ 0xF9001000)
 * ============================================================================ */
void r5f_hw_gic_init_pwm_irq(void) {
    const uint32_t irq = ODE_PL_IRQ_PWM_MID; /* 122 = pl_ps_irq0[1] */
    const uint32_t reg_idx = irq >> 5;       /* / 32 */
    const uint32_t bit_pos = irq & 31u;

    /* Disable distributor & CPU interface during configuration */
    mmio_w32(ODE_RPU_GICD_BASE + 0x000u, 0u);
    mmio_w32(ODE_RPU_GICC_BASE + 0x000u, 0u);

    /* Configure IRQ 122 as active-high level-sensitive (ICFGR[irq/16], 2 bits per IRQ = 0b00) */
    uint32_t icfgr_addr = ODE_RPU_GICD_BASE + 0xC00u + ((irq >> 4) * 4u);
    uint32_t icfgr_shift = (irq & 15u) * 2u;
    uint32_t icfgr = mmio_r32(icfgr_addr);
    icfgr &= ~(3u << icfgr_shift);
    mmio_w32(icfgr_addr, icfgr);

    /* Set highest real-time priority (0x10) for IRQ 122 */
    uint32_t ipr_addr = ODE_RPU_GICD_BASE + 0x400u + (irq & ~3u);
    uint32_t ipr_shift = (irq & 3u) * 8u;
    uint32_t ipr = mmio_r32(ipr_addr);
    ipr = (ipr & ~(0xFFu << ipr_shift)) | (0x10u << ipr_shift);
    mmio_w32(ipr_addr, ipr);

    /* Target CPU0 (R5F_0, mask 0x01) */
    uint32_t itr_addr = ODE_RPU_GICD_BASE + 0x800u + (irq & ~3u);
    uint32_t itr_shift = (irq & 3u) * 8u;
    uint32_t itr = mmio_r32(itr_addr);
    itr = (itr & ~(0xFFu << itr_shift)) | (0x01u << itr_shift);
    mmio_w32(itr_addr, itr);

    /* Enable IRQ 122 in ISENABLER */
    mmio_w32(ODE_RPU_GICD_BASE + 0x100u + (reg_idx * 4u), (1u << bit_pos));

    /* Allow all priorities in CPU interface (PMR = 0xFF) and enable GICC + GICD */
    mmio_w32(ODE_RPU_GICC_BASE + 0x004u, 0xFFu);
    mmio_w32(ODE_RPU_GICC_BASE + 0x000u, 1u);
    mmio_w32(ODE_RPU_GICD_BASE + 0x000u, 1u);
    ODE_IPC_DSB();
}

uint32_t r5f_hw_gic_ack(void) {
    return mmio_r32(ODE_RPU_GICC_BASE + 0x00Cu); /* GICC_IAR */
}

void r5f_hw_gic_eoi(uint32_t iar) {
    mmio_w32(ODE_RPU_GICC_BASE + 0x010u, iar); /* GICC_EOIR */
}

/* ============================================================================
 * LPD Real-Time PL Interface (0x80000000)
 * ============================================================================ */
void r5f_hw_isr_mark_enter(void) {
    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_ISR_MARK, ODE_ISR_MARK_ENTER);
}

void r5f_hw_isr_mark_exit(uint32_t *lat_pl_out, uint32_t *exec_pl_out) {
    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_ISR_MARK, ODE_ISR_MARK_EXIT);
    if (lat_pl_out)  *lat_pl_out  = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_LAST_ISR_LAT);
    if (exec_pl_out) *exec_pl_out = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_LAST_ISR_EXEC);
}

void r5f_hw_read_sensors(OdePlSensorSnap *snap, float i_fs_a, float v_fs_v) {
    uint32_t tlo    = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_TIME_LO);
    uint32_t thi    = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_TIME_HI);
    uint32_t ia_ib  = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_ADC_IA_IB);
    uint32_t ic_vdc = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_ADC_IC_VDC);
    uint32_t enc    = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_ENC_THETA);
    uint32_t nnt    = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_NN_TEMP);
    uint32_t stat   = mmio_r32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_STATUS);

    snap->ts_cyc        = ((uint64_t)thi << 32) | (uint64_t)tlo;
    snap->ia_a          = ODE_ADC_CODE_TO_CURRENT_F(ODE_UNPACK_LO12(ia_ib), i_fs_a);
    snap->ib_a          = ODE_ADC_CODE_TO_CURRENT_F(ODE_UNPACK_HI12(ia_ib), i_fs_a);
    snap->ic_a          = ODE_ADC_CODE_TO_CURRENT_F(ODE_UNPACK_LO12(ic_vdc), i_fs_a);
    snap->vdc_v         = ODE_ADC_CODE_TO_VDC_F(ODE_UNPACK_HI12(ic_vdc), v_fs_v);
    snap->theta_enc_rad = ODE_ENC_CODE_TO_RAD_F(ODE_UNPACK_LO12(enc));
    snap->enc_valid     = (uint8_t)((enc >> 31) & 1u);
    snap->t_mag_nn_c    = ODE_FROM_Q8_7_F(ODE_UNPACK_LO16_S(nnt));
    snap->t_wnd_nn_c    = ODE_FROM_Q8_7_F(ODE_UNPACK_HI16_S(nnt));
    snap->hw_status     = stat;
}

void r5f_hw_write_pwm(float da, float db, float dc, uint8_t gate_en) {
    uint32_t qa = (uint32_t)ODE_TO_Q0_16(da);
    uint32_t qb = (uint32_t)ODE_TO_Q0_16(db);
    uint32_t qc = (uint32_t)ODE_TO_Q0_16(dc);
    uint32_t ctrl = gate_en ? (ODE_PWM_CTRL_GATE_EN | ODE_PWM_CTRL_WDOG_ARM) : 0u;

    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_PWM_DUTY_A, qa);
    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_PWM_DUTY_B, qb);
    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_PWM_DUTY_C, qc);
    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_PWM_CTRL, ctrl);
    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_PWM_COMMIT, ODE_PWM_COMMIT_APPLY);
}

void r5f_hw_ack_pwm_irq(void) {
    mmio_w32(ODE_LPD_R5F_CTRL_BASE + ODE_R5F_REG_IRQ_ACK, 1u);
}

/* ============================================================================
 * Dual-Port PL BRAM IPC (0x80010000)
 * ============================================================================ */
void r5f_hw_ipc_init(void) {
    volatile OdeIpcShm *s = ipc_shm();
    s->r5f.r5f_abi_version  = ODE_IPC_ABI_VERSION;
    s->r5f.r5f_heartbeat    = 0u;
    s->r5f.r5f_state        = (uint32_t)ODE_R5F_STATE_IDLE;
    s->r5f.cmd_rd_idx       = 0u;
    s->r5f.telem_wr_idx     = 0u;
    s->r5f.telem_dropped    = 0u;
    s->r5f.cmd_applied_seq  = 0u;
    s->r5f.config_epoch_ack = 0u;
    s->r5f.isr_count        = 0u;
    s->r5f.isr_lat_last_cyc = 0u;
    s->r5f.isr_lat_max_cyc  = 0u;
    s->r5f.isr_exec_last_cyc = 0u;
    s->r5f.isr_exec_min_cyc  = 0xFFFFFFFFu;
    s->r5f.isr_exec_max_cyc  = 0u;
    s->r5f.foc_miss_count   = 0u;
    s->r5f.active_faults    = 0u;
    ODE_IPC_DMB();
    s->r5f.r5f_magic        = ODE_IPC_R5F_MAGIC;
    ODE_IPC_DSB();
}

void r5f_hw_ipc_update_status(uint32_t state, uint32_t heartbeat, uint32_t isr_cnt,
                              uint32_t lat_pl, uint32_t exec_pl, uint32_t exec_min_pl,
                              uint32_t exec_max_pl, uint32_t misses, uint32_t pmu_ccnt,
                              uint32_t faults, uint32_t cmd_seq) {
    volatile OdeIpcShm *s = ipc_shm();
    s->r5f.r5f_state        = state;
    s->r5f.r5f_heartbeat    = heartbeat;
    s->r5f.isr_count        = isr_cnt;
    s->r5f.isr_lat_last_cyc = lat_pl;
    if (lat_pl > s->r5f.isr_lat_max_cyc) s->r5f.isr_lat_max_cyc = lat_pl;
    s->r5f.isr_exec_last_cyc = exec_pl;
    s->r5f.isr_exec_min_cyc  = exec_min_pl;
    s->r5f.isr_exec_max_cyc  = exec_max_pl;
    s->r5f.foc_miss_count   = misses;
    s->r5f.pmu_ccnt_last    = pmu_ccnt;
    s->r5f.active_faults    = faults;
    s->r5f.cmd_applied_seq  = cmd_seq;
    s->r5f.config_epoch_ack = s->a53.config_epoch;
}

int r5f_hw_ipc_pop_cmd(OdeR5fIpcCmd *cmd_out) {
    OdeA53ToR5fCmd raw;
    if (!ode_ipc_cmd_pop(ipc_shm(), &raw)) {
        return 0;
    }
    cmd_out->seq           = raw.seq;
    cmd_out->flags         = raw.flags;
    cmd_out->ipc_mode      = raw.mode;
    cmd_out->torque_ref_nm = raw.torque_ref_nm;
    cmd_out->omega_ref_rads = raw.omega_ref_rads;
    cmd_out->bw_curr_hz    = raw.bw_curr_hz;
    cmd_out->bw_speed_hz   = raw.bw_speed_hz;
    cmd_out->deadtime_us   = raw.deadtime_us;
    cmd_out->chirp_amp     = raw.chirp_amp;
    cmd_out->chirp_f0_hz   = raw.chirp_f0_hz;
    cmd_out->chirp_f1_hz   = raw.chirp_f1_hz;
    cmd_out->chirp_dur_s   = raw.chirp_dur_s;
    cmd_out->i_max_a       = raw.i_max_a;
    cmd_out->v_max_ratio   = raw.v_max_ratio;
    return 1;
}

void r5f_hw_ipc_push_telem(const OdeR5fIpcTelem *t) {
    OdeR5fToA53Sample s;
    s.ts_cyc        = t->ts_cyc;
    s.seq           = t->seq;
    s.fault_flags   = t->fault_flags;
    s.id_a          = t->id_a;
    s.iq_a          = t->iq_a;
    s.id_ref_a      = t->id_ref_a;
    s.iq_ref_a      = t->iq_ref_a;
    s.ud_v          = t->ud_v;
    s.uq_v          = t->uq_v;
    s.ia_a          = t->ia_a;
    s.ib_a          = t->ib_a;
    s.vdc_v         = t->vdc_v;
    s.omega_m_rads  = t->omega_m_rads;
    s.theta_e_rad   = t->theta_e_rad;
    s.theta_est_rad = t->theta_est_rad;
    s.te_est_nm     = t->te_est_nm;
    s.t_mag_nn_c    = t->t_mag_nn_c;
    s.duty_a_q16    = ODE_TO_Q0_16(t->da);
    s.duty_b_q16    = ODE_TO_Q0_16(t->db);
    s.duty_c_q16    = ODE_TO_Q0_16(t->dc);
    s.derate_q16    = ODE_TO_Q0_16(t->derate_factor);
    s.isr_lat_cyc   = t->isr_lat_cyc;
    s.isr_exec_cyc  = t->isr_exec_cyc;
    s.ctrl_mode     = t->ctrl_mode;
    s.ctrl_flags    = t->ctrl_flags;
    s.ic_a          = t->ic_a;
    (void)ode_ipc_telem_push(ipc_shm(), &s);
}

uint32_t r5f_hw_ipc_get_decim(void) {
    uint32_t d = ipc_shm()->a53.telem_decim;
    return (d == 0u || d > 1000u) ? 20u : d; /* default 20 kHz / 20 = 1 kHz */
}
