/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — C99 SIL Bridge (ARC-07)
 * Wraps the exact Cortex-R5F foc_core.c + sil_plant.c in a clean translation unit
 * isolated from ode_ipc_shm.h enum names, feeding live closed-loop 20 kHz telemetry.
 */
#ifndef ODE_SIL_BRIDGE_H
#define ODE_SIL_BRIDGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int      ctrl_mode;          /* 0=OFF, 1=VF, 2=DQ, 3=TORQUE, 4=SPEED, 5=CHIRP */
    float    torque_ref_nm;
    float    omega_ref_rads;
    float    bw_curr_hz;
    float    bw_speed_hz;
    int      extra_delay_steps;
    int      decoupling_en;
    int      sensorless_en;
    int      chirp_active;
    float    road_grade_pct;
    float    thermal_timelapse;  /* 1..100 (SIM-07) */
    uint32_t fault_mask;         /* ODE_FAULT_* */
    int      reset_fault;
} OdeSilCmdIn;

typedef struct {
    uint64_t ts_cyc;
    float    ia_a, ib_a, ic_a;
    float    id_a, iq_a, id_ref_a, iq_ref_a;
    float    ud_v, uq_v, vdc_v;
    float    te_nm, omega_m_rads, veh_speed_mps;
    float    theta_true_rad, theta_est_rad;
    float    hfi_carrier_v, hfi_demod_a;
    float    t_mag_true_c, t_mag_nn_c, t_wnd_c, t_coolant_c;
    float    da, db, dc;
    float    derate_factor;
    int      derate_active;
    uint32_t fault_flags;
    float    foc_exec_us;
} OdeSilSampleOut;

typedef struct OdeSilCtx OdeSilCtx;

OdeSilCtx *ode_sil_create(void);
void       ode_sil_destroy(OdeSilCtx *ctx);
void       ode_sil_reset_act(OdeSilCtx *ctx, int act_id, float init_rpm, float init_t_mag_c);
void       ode_sil_step_20khz(OdeSilCtx *ctx, const OdeSilCmdIn *cmd, OdeSilSampleOut *out);

#ifdef __cplusplus
}
#endif

#endif /* ODE_SIL_BRIDGE_H */
