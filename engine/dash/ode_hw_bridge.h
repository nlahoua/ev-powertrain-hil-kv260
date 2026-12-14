/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Live Hardware UIO / Dual-Port BRAM / SIL Backend Bridge
 * Automatically attaches to PL UIO apertures ("ode_timebase", "ode_hil_plant",
 * "ode_nn_temp", "ode_ipc_bram") when present on KV260, or seamlessly runs the
 * exact C99 foc_core.c + sil_plant.c 20 kHz closed-loop SIL engine (ARC-07).
 */
#ifndef ODE_HW_BRIDGE_H
#define ODE_HW_BRIDGE_H

#include "dash_state.h"
#include "ode_sil_bridge.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ODE_HW_BODE_BUF_LEN 512u

typedef struct {
    int       hw_available;       /* 1 = Live PL + Cortex-R5F UIO/BRAM active */
    int       force_sil;          /* 1 = Force C99 SIL mode (--ode-sil) */

    int       fd_tb;
    int       fd_hil;
    int       fd_nn;
    int       fd_ipc;
    volatile uint32_t *mm_tb;
    volatile uint32_t *mm_hil;
    volatile uint32_t *mm_nn;
    volatile OdeIpcShm *mm_ipc;

    /* Live PL hardware tracking & change detection */
    int        hil_inited;
    int        nn_inited;
    double     nn_accum_s;
    uint32_t   last_fault_mask;
    uint32_t   last_deadtime_cyc;
    uint32_t   last_timelapse;
    int        last_dt_en;
    int        last_derate_en;
    uint32_t   last_hil_steps;
    uint32_t   last_r5f_isrs;
    int        hw_fft_fill;
    int        hw_fft_frames;
    int        hw_bode_fill;
    int        hw_scope_head;
    float      hw_bode_u[ODE_HW_BODE_BUF_LEN];
    float      hw_bode_y[ODE_HW_BODE_BUF_LEN];

    OdeSilCtx *sil;
    int        last_act_id;
    uint32_t   sil_step_cnt;
    uint32_t   sil_hist_bins[ODE_HIST_NUM_BINS];
    uint32_t   sil_hist_total;
    uint32_t   sil_hist_misses;
    uint32_t   sil_hist_min_cyc;
    uint32_t   sil_hist_max_cyc;
} OdeBackend;

int  ode_backend_init(OdeBackend *b, int force_sil);
void ode_backend_cleanup(OdeBackend *b);

/* Advance live HW polling or 20 kHz SIL physics and feed OdeDashState */
void ode_backend_update(OdeBackend *b, OdeDashState *st, double dt_wall_s,
                        float user_throttle, int user_brake, float ina260_power_w);

#ifdef __cplusplus
}
#endif

#endif /* ODE_HW_BRIDGE_H */
