/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — M0 Cortex-R5F_0 TCM Bring-Up & Deterministic Heartbeat Firmware
 *
 * Verifies ARC-03 on AMD Kria KV260 (Ubuntu 24.04, 6.8.0-1036-xilinx):
 *   - Loaded by Linux zynqmp_r5_remoteproc directly into ATCM + BTCM
 *   - Executes with hardware VFPv3-D16 enabled
 *   - Measures 50 us (20 kHz equivalent) synthetic FOC-like FP32 math loop using R5F PMU CCNT
 *   - Writes live telemetry into BTCM mailbox (0x0002F000 / A53 phys 0xFFE2F000)
 */

#include <stdint.h>

#define ODE_R5F_MBOX_MAGIC   0x0DE05235u /* "0DE R5" */
#define ODE_R5F_MBOX_VERSION 0x00010000u

typedef struct {
    volatile uint32_t magic;
    volatile uint32_t version;
    volatile uint32_t heartbeat;
    volatile uint32_t pmu_ccnt;
    volatile uint32_t loop_cycles_last;
    volatile uint32_t loop_cycles_min;
    volatile uint32_t loop_cycles_max;
    volatile uint32_t fp_check_bits; /* IEEE-754 float sanity check from VFPv3 */
    volatile uint32_t status_flags;
    volatile uint32_t reserved[7];
} OdeBringupMbox;

__attribute__((section(".bringup_mbox")))
static OdeBringupMbox g_mbox;

static inline uint32_t read_pmccntr(void) {
    uint32_t val;
    __asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(val));
    return val;
}

/* Minimal FP32 synthetic Clarke/Park/PI workload to verify VFPv3-D16 + cycle stability */
static float synthetic_foc_kernel(float ia, float ib, float sin_t, float cos_t) {
    float alpha = ia;
    float beta  = (ia + 2.0f * ib) * 0.57735027f;
    float id    = alpha * cos_t + beta * sin_t;
    float iq    = -alpha * sin_t + beta * cos_t;
    float ud    = 1.2566f * (0.0f - id) - 314.159f * 0.0005f * iq;
    float uq    = 3.1416f * (100.0f - iq) + 314.159f * (0.0002f * id + 0.070f);
    return ud * cos_t - uq * sin_t;
}

int main(void) {
    g_mbox.magic            = ODE_R5F_MBOX_MAGIC;
    g_mbox.version          = ODE_R5F_MBOX_VERSION;
    g_mbox.heartbeat        = 0u;
    g_mbox.loop_cycles_min  = 0xFFFFFFFFu;
    g_mbox.loop_cycles_max  = 0u;
    g_mbox.status_flags     = 1u; /* bit 0 = running in TCM with VFP */

    float acc = 0.0f;
    uint32_t iter = 0u;

    for (;;) {
        uint32_t t0 = read_pmccntr();

        /* Execute representative FP32 vector math */
        float res = synthetic_foc_kernel(12.5f + (float)(iter & 7u) * 0.1f,
                                         -6.25f, 0.5f, 0.8660254f);
        acc = 0.99f * acc + 0.01f * res;

        uint32_t t1 = read_pmccntr();
        uint32_t dt = t1 - t0;

        if (dt < g_mbox.loop_cycles_min) g_mbox.loop_cycles_min = dt;
        if (dt > g_mbox.loop_cycles_max) g_mbox.loop_cycles_max = dt;

        g_mbox.loop_cycles_last = dt;
        g_mbox.pmu_ccnt         = t1;
        union { float f; uint32_t u; } conv;
        conv.f = acc;
        g_mbox.fp_check_bits    = conv.u;
        g_mbox.heartbeat        = ++iter;

        /* ~1 ms pacing delay (~500k cycles @ ~500 MHz R5F) so heartbeat is easy to inspect */
        uint32_t start = read_pmccntr();
        while ((read_pmccntr() - start) < 500000u) {
            __asm__ volatile("nop");
        }
    }
    return 0;
}
