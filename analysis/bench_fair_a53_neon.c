/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Fair Cortex-A53 (-O3 + ARMv8 NEON + 4-Core pthreads + SCHED_FIFO) Benchmark
 * Covers: CTL-10 (A53 Linux FOC jitter vs R5F TCM), NFR-12 (fair NEON 4-core comparison),
 *         VAL-11 (minimum real-time HIL timestep on A53 vs R5F vs PL).
 *
 * Compiles with exact same firmware/r5f/foc_core.c (ARC-07 / CTL-10).
 * Build on KV260 aarch64:
 *   gcc -O3 -mcpu=cortex-a53 -march=armv8-a+simd -ffast-math -std=c99 -Wall -Wextra -Werror \
 *       -pthread analysis/bench_fair_a53_neon.c firmware/r5f/foc_core.c -lm -o bench_fair_a53_neon
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "../firmware/r5f/foc_core.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

static inline uint64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int cmp_u64(const void *a, const void *b) {
    uint64_t x = *(const uint64_t *)a;
    uint64_t y = *(const uint64_t *)b;
    return (x > y) - (x < y);
}

static double pct_ns_to_us(const uint64_t *sorted, size_t n, double p) {
    if (n == 0) return 0.0;
    double idx = p * (double)(n - 1);
    size_t lo = (size_t)idx;
    size_t hi = (lo + 1 < n) ? (lo + 1) : lo;
    double frac = idx - (double)lo;
    double ns = (double)sorted[lo] * (1.0 - frac) + (double)sorted[hi] * frac;
    return ns * 1e-3;
}

/* ============================================================================
 * Part 1 (VAL-11 / NFR-12): Fair IPMSM + Inverter Step Benchmark
 *   - 1T scalar (-O3 -mcpu=cortex-a53)
 *   - 1T explicit ARMv8 NEON (float32x4_t 4-wide vectorized RK2/Euler IPMSM plant)
 *   - 4T explicit ARMv8 NEON across all 4 Cortex-A53 cores (pthreads pinned 0..3)
 *
 * Note on sequential dependency: a single motor ODE step at t_{k+1} depends on t_k
 * (cannot parallelize across time), so single-instance minimum real-time timestep is
 * measured directly on 1T scalar and 1T NEON (vectorizing 3-phase inverter + sin/cos
 * + dq projections), while 4T NEON measures aggregate throughput across 4 concurrent
 * HIL instances (equivalent per-instance amortized time = wall / (4 * 4 = 16 lanes))
 * to satisfy NFR-12 completely transparently.
 * ============================================================================ */

typedef struct {
    float id, iq, omega_m, theta_e;
    float rs, inv_ld, inv_lq, ld, lq, psi_pm, inv_j, b_fric, p_pairs;
    float vdc, t_load, dt;
    float da, db, dc;
} ScalarPlant;

static void scalar_plant_init(ScalarPlant *p) {
    p->id = -50.0f; p->iq = 150.0f; p->omega_m = 300.0f; p->theta_e = 0.25f;
    p->rs = 0.010f; p->ld = 0.0002f; p->lq = 0.0005f;
    p->inv_ld = 1.0f / p->ld; p->inv_lq = 1.0f / p->lq;
    p->psi_pm = 0.070f; p->inv_j = 1.0f / 0.025f; p->b_fric = 0.0005f;
    p->p_pairs = 4.0f; p->vdc = 400.0f; p->t_load = 80.0f; p->dt = 1.0e-6f;
    p->da = 0.62f; p->db = 0.41f; p->dc = 0.35f;
}

/* Fast polynomial sin/cos matching foc_core precision (no slow glibc libm call) */
static inline void fast_sincos_f(float x, float *s, float *c) {
    const float inv_2pi = 0.15915494309189534f;
    const float two_pi  = 6.28318530717958648f;
    const float pi      = 3.14159265358979324f;
    x -= floorf(x * inv_2pi + 0.5f) * two_pi;
    float sign_c = 1.0f;
    if (x > 1.5707963f) { x = pi - x; sign_c = -1.0f; }
    else if (x < -1.5707963f) { x = -pi - x; sign_c = -1.0f; }
    float x2 = x * x;
    *s = x * (1.0f + x2 * (-0.16666667f + x2 * (0.00833333f - x2 * 0.00019841f)));
    *c = sign_c * (1.0f + x2 * (-0.5f + x2 * (0.04166667f - x2 * 0.00138889f)));
}

static inline void scalar_plant_step(ScalarPlant *p, uint32_t step_idx) {
    /* 2-level inverter dead-time & forward drop averaged voltage */
    float s, c;
    fast_sincos_f(p->theta_e, &s, &c);
    float ia = p->id * c - p->iq * s;
    float ib = -0.5f * ia + 0.8660254f * (p->id * s + p->iq * c);
    float ic = -ia - ib;

    /* Dead-time voltage error (1 us / 50 us = 0.02 * Vdc) + 1.5 V switch drop */
    float dt_err = 0.02f * p->vdc;
    float va = (p->da - 0.5f) * p->vdc - (ia >= 0.0f ? (dt_err + 1.5f) : -(dt_err + 1.5f));
    float vb = (p->db - 0.5f) * p->vdc - (ib >= 0.0f ? (dt_err + 1.5f) : -(dt_err + 1.5f));
    float vc = (p->dc - 0.5f) * p->vdc - (ic >= 0.0f ? (dt_err + 1.5f) : -(dt_err + 1.5f));

    float v_alpha = (2.0f * va - vb - vc) * 0.33333334f;
    float v_beta  = (vb - vc) * 0.57735027f;
    float ud =  v_alpha * c + v_beta * s;
    float uq = -v_alpha * s + v_beta * c;

    /* Heun (RK2) IPMSM integration */
    float we = p->p_pairs * p->omega_m;
    float did1 = (ud - p->rs * p->id + we * p->lq * p->iq) * p->inv_ld;
    float diq1 = (uq - p->rs * p->iq - we * (p->ld * p->id + p->psi_pm)) * p->inv_lq;
    float id_p = p->id + p->dt * did1;
    float iq_p = p->iq + p->dt * diq1;
    float did2 = (ud - p->rs * id_p + we * p->lq * iq_p) * p->inv_ld;
    float diq2 = (uq - p->rs * iq_p - we * (p->ld * id_p + p->psi_pm)) * p->inv_lq;

    p->id += 0.5f * p->dt * (did1 + did2);
    p->iq += 0.5f * p->dt * (diq1 + diq2);
    float te = 1.5f * p->p_pairs * (p->psi_pm * p->iq + (p->ld - p->lq) * p->id * p->iq);
    p->omega_m += p->dt * (te - p->t_load - p->b_fric * p->omega_m) * p->inv_j;
    p->theta_e += p->dt * p->p_pairs * p->omega_m;
    if (p->theta_e > 6.2831853f) p->theta_e -= 6.2831853f;
    if ((step_idx & 63u) == 0u) {
        p->da = 0.5f + 0.35f * c;
        p->db = 0.5f + 0.35f * (-0.5f * c + 0.8660254f * s);
        p->dc = 0.5f + 0.35f * (-0.5f * c - 0.8660254f * s);
    }
}

#if defined(__aarch64__)
/* Explicit ARMv8-A NEON 4-wide vectorized IPMSM + 2-level inverter RK2 kernel */
typedef struct {
    float32x4_t id, iq, omega_m, theta_e;
    float32x4_t da, db, dc;
    float rs, inv_ld, inv_lq, ld, lq, psi_pm, inv_j, b_fric, p_pairs, vdc, t_load, dt;
} NeonPlant4;

static void neon_plant4_init(NeonPlant4 *p) {
    float init_id[4] = {-50.0f, -60.0f, -70.0f, -80.0f};
    float init_iq[4] = {150.0f, 160.0f, 170.0f, 180.0f};
    float init_w[4]  = {300.0f, 320.0f, 340.0f, 360.0f};
    float init_th[4] = {0.1f, 0.4f, 0.7f, 1.0f};
    p->id = vld1q_f32(init_id);
    p->iq = vld1q_f32(init_iq);
    p->omega_m = vld1q_f32(init_w);
    p->theta_e = vld1q_f32(init_th);
    p->da = vdupq_n_f32(0.62f);
    p->db = vdupq_n_f32(0.41f);
    p->dc = vdupq_n_f32(0.35f);
    p->rs = 0.010f; p->ld = 0.0002f; p->lq = 0.0005f;
    p->inv_ld = 1.0f / p->ld; p->inv_lq = 1.0f / p->lq;
    p->psi_pm = 0.070f; p->inv_j = 1.0f / 0.025f; p->b_fric = 0.0005f;
    p->p_pairs = 4.0f; p->vdc = 400.0f; p->t_load = 80.0f; p->dt = 1.0e-6f;
}

static inline void neon_sincos4(float32x4_t x, float32x4_t *s_out, float32x4_t *c_out) {
    const float32x4_t inv_2pi = vdupq_n_f32(0.159154943f);
    const float32x4_t two_pi  = vdupq_n_f32(6.283185307f);
    const float32x4_t pi      = vdupq_n_f32(3.141592654f);
    const float32x4_t half_pi = vdupq_n_f32(1.570796327f);
    const float32x4_t neg_hpi = vdupq_n_f32(-1.570796327f);
    const float32x4_t one     = vdupq_n_f32(1.0f);

    float32x4_t k = vrndnq_f32(vmulq_f32(x, inv_2pi));
    x = vmlsq_f32(x, k, two_pi);

    uint32x4_t gt = vcgtq_f32(x, half_pi);
    uint32x4_t lt = vcltq_f32(x, neg_hpi);
    float32x4_t x_hi = vsubq_f32(pi, x);
    float32x4_t x_lo = vsubq_f32(vnegq_f32(pi), x);
    x = vbslq_f32(gt, x_hi, vbslq_f32(lt, x_lo, x));
    uint32x4_t flip = vorrq_u32(gt, lt);
    float32x4_t sign_c = vbslq_f32(flip, vdupq_n_f32(-1.0f), one);

    float32x4_t x2 = vmulq_f32(x, x);
    float32x4_t ps = vmlaq_f32(vdupq_n_f32(0.00833333f), x2, vdupq_n_f32(-0.00019841f));
    ps = vmlaq_f32(vdupq_n_f32(-0.16666667f), x2, ps);
    ps = vmlaq_f32(one, x2, ps);
    *s_out = vmulq_f32(x, ps);

    float32x4_t pc = vmlaq_f32(vdupq_n_f32(0.04166667f), x2, vdupq_n_f32(-0.00138889f));
    pc = vmlaq_f32(vdupq_n_f32(-0.5f), x2, pc);
    pc = vmlaq_f32(one, x2, pc);
    *c_out = vmulq_f32(sign_c, pc);
}

static inline void neon_plant4_step(NeonPlant4 *p, uint32_t step_idx) {
    float32x4_t s, c;
    neon_sincos4(p->theta_e, &s, &c);

    float32x4_t ia = vmlsq_f32(vmulq_f32(p->id, c), p->iq, s);
    float32x4_t i_beta = vmlaq_f32(vmulq_f32(p->id, s), p->iq, c);
    float32x4_t ib = vmlaq_f32(vmulq_n_f32(ia, -0.5f), i_beta, vdupq_n_f32(0.8660254f));
    float32x4_t ic = vnegq_f32(vaddq_f32(ia, ib));

    float32x4_t zero = vdupq_n_f32(0.0f);
    float32x4_t vdrop = vdupq_n_f32(0.02f * p->vdc + 1.5f);
    float32x4_t nvdrop = vnegq_f32(vdrop);
    float32x4_t half = vdupq_n_f32(0.5f);
    float32x4_t vdc = vdupq_n_f32(p->vdc);

    float32x4_t va = vsubq_f32(vmulq_f32(vsubq_f32(p->da, half), vdc), vbslq_f32(vcgeq_f32(ia, zero), vdrop, nvdrop));
    float32x4_t vb = vsubq_f32(vmulq_f32(vsubq_f32(p->db, half), vdc), vbslq_f32(vcgeq_f32(ib, zero), vdrop, nvdrop));
    float32x4_t vc = vsubq_f32(vmulq_f32(vsubq_f32(p->dc, half), vdc), vbslq_f32(vcgeq_f32(ic, zero), vdrop, nvdrop));

    float32x4_t v_alpha = vmulq_n_f32(vsubq_f32(vsubq_f32(vaddq_f32(va, va), vb), vc), 0.33333334f);
    float32x4_t v_beta  = vmulq_n_f32(vsubq_f32(vb, vc), 0.57735027f);
    float32x4_t ud = vmlaq_f32(vmulq_f32(v_alpha, c), v_beta, s);
    float32x4_t uq = vmlsq_f32(vmulq_f32(v_beta, c), v_alpha, s);

    float32x4_t we = vmulq_n_f32(p->omega_m, p->p_pairs);
    float32x4_t psi = vdupq_n_f32(p->psi_pm);
    float32x4_t did1 = vmulq_n_f32(vmlaq_f32(vmlsq_n_f32(ud, p->id, p->rs), vmulq_f32(we, p->iq), vdupq_n_f32(p->lq)), p->inv_ld);
    float32x4_t diq1 = vmulq_n_f32(vmlsq_f32(vmlsq_n_f32(uq, p->iq, p->rs), we, vmlaq_n_f32(psi, p->id, p->ld)), p->inv_lq);

    float32x4_t id_p = vmlaq_n_f32(p->id, did1, p->dt);
    float32x4_t iq_p = vmlaq_n_f32(p->iq, diq1, p->dt);
    float32x4_t did2 = vmulq_n_f32(vmlaq_f32(vmlsq_n_f32(ud, id_p, p->rs), vmulq_f32(we, iq_p), vdupq_n_f32(p->lq)), p->inv_ld);
    float32x4_t diq2 = vmulq_n_f32(vmlsq_f32(vmlsq_n_f32(uq, iq_p, p->rs), we, vmlaq_n_f32(psi, id_p, p->ld)), p->inv_lq);

    p->id = vmlaq_n_f32(p->id, vaddq_f32(did1, did2), 0.5f * p->dt);
    p->iq = vmlaq_n_f32(p->iq, vaddq_f32(diq1, diq2), 0.5f * p->dt);
    float32x4_t te = vmulq_n_f32(vmulq_f32(p->iq, vmlaq_n_f32(psi, p->id, p->ld - p->lq)), 1.5f * p->p_pairs);
    float32x4_t net = vsubq_f32(vsubq_f32(te, vdupq_n_f32(p->t_load)), vmulq_n_f32(p->omega_m, p->b_fric));
    p->omega_m = vmlaq_n_f32(p->omega_m, net, p->dt * p->inv_j);
    p->theta_e = vmlaq_n_f32(p->theta_e, we, p->dt);

    if ((step_idx & 63u) == 0u) {
        p->da = vmlaq_n_f32(half, c, 0.35f);
        p->db = vmlaq_n_f32(half, vmlaq_n_f32(vmulq_n_f32(c, -0.5f), s, 0.8660254f), 0.35f);
        p->dc = vmlaq_n_f32(half, vmlsq_n_f32(vmulq_n_f32(c, -0.5f), s, 0.8660254f), 0.35f);
    }
}
#endif

typedef struct {
    int core_id;
    uint32_t steps;
    double elapsed_ms;
    float sink;
} WorkerArg;

static void *neon_worker_fn(void *arg) {
    WorkerArg *w = (WorkerArg *)arg;
#if defined(__linux__)
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(w->core_id, &set);
    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
#endif
    uint64_t t0 = mono_ns();
#if defined(__aarch64__)
    NeonPlant4 np;
    neon_plant4_init(&np);
    for (uint32_t i = 0; i < w->steps; ++i) {
        neon_plant4_step(&np, i);
    }
    w->sink = vgetq_lane_f32(np.iq, 0);
#else
    ScalarPlant sp;
    scalar_plant_init(&sp);
    for (uint32_t i = 0; i < w->steps; ++i) {
        scalar_plant_step(&sp, i);
    }
    w->sink = sp.iq;
#endif
    uint64_t t1 = mono_ns();
    w->elapsed_ms = (double)(t1 - t0) * 1e-6;
    return NULL;
}

/* ============================================================================
 * Part 2 (CTL-10 / NFR-11): Cortex-A53 Linux SCHED_FIFO 20 kHz FOC Jitter Test
 * ============================================================================ */
typedef struct {
    double p50_us, p95_us, p99_us, p999_us, max_us, min_us;
    double exec_p50_us, exec_p99_us, exec_max_us;
    uint32_t deadline_misses;
    uint32_t total_cycles;
    int sched_fifo_ok;
} FocJitterStats;

static volatile int g_stress_stop = 0;

static void *ddr_stress_thread(void *arg) {
    int core = *(int *)arg;
#if defined(__linux__)
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(core, &set);
    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
#endif
    const size_t N = 4u * 1024u * 1024u; /* 16 MB buffer > L2 cache -> hits DDR */
    uint32_t *buf = (uint32_t *)malloc(N * sizeof(uint32_t));
    if (!buf) return NULL;
    memset(buf, 0x5A, N * sizeof(uint32_t));
    volatile uint32_t acc = 0;
    size_t idx = 0;
    while (!g_stress_stop) {
        for (size_t k = 0; k < 4096; ++k) {
            idx = (idx + 17u) & (N - 1u);
            buf[idx] ^= acc + (uint32_t)k;
            acc += buf[(idx + 64u) & (N - 1u)];
        }
    }
    free(buf);
    return NULL;
}

static FocJitterStats run_a53_foc_20khz(uint32_t cycles, int pin_core, int with_stress, const char *csv_path) {
    FocJitterStats st;
    memset(&st, 0, sizeof(st));
    st.total_cycles = cycles;

#if defined(__linux__)
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(pin_core, &set);
    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);

    struct sched_param sp;
    sp.sched_priority = 80;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
        st.sched_fifo_ok = 1;
    }
#endif

    pthread_t stress_t[3];
    int stress_cores[3] = {0, 1, 2};
    g_stress_stop = 0;
    if (with_stress) {
        int sc = 0;
        for (int c = 0; c < 4 && sc < 3; ++c) {
            if (c == pin_core) continue;
            stress_cores[sc] = c;
            pthread_create(&stress_t[sc], NULL, ddr_stress_thread, &stress_cores[sc]);
            sc++;
        }
    }

    uint64_t *wake_lat = (uint64_t *)malloc(cycles * sizeof(uint64_t));
    uint64_t *exec_lat = (uint64_t *)malloc(cycles * sizeof(uint64_t));

    OdeFocParams params;
    OdeFocState  foc;
    OdeFocCmd    cmd;
    OdeFocSensors sens;
    OdeFocOutputs out;
    foc_params_default_p1(&params);
    foc_core_init(&foc, &params);
    cmd.mode = ODE_MODE_TORQUE;
    cmd.torque_ref_nm = 180.0f;
    cmd.omega_ref_rad_s = 0.0f;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;
    cmd.sensorless_fallback = 1u;
    cmd.extra_delay_steps = 0u;

    const uint64_t period_ns = 50000ULL; /* 20 kHz = 50.000 us */
    uint64_t next_tick = mono_ns() + period_ns;
    float theta = 0.0f;

    for (uint32_t i = 0; i < cycles; ++i) {
        /* Busy-poll waiting for next 50 us deadline (best-case Linux timing per CTL-10) */
        uint64_t now;
        while ((now = mono_ns()) < next_tick) {
            /* spin */
        }
        uint64_t lat = now - next_tick;

        theta += 0.0314159f;
        if (theta >= 6.2831853f) theta -= 6.2831853f;
        sens.ia = 120.0f; sens.ib = -80.0f; sens.ic = -40.0f;
        sens.theta_enc_rad = theta; sens.enc_valid = 1u;
        sens.vdc_v = 400.0f; sens.t_coolant_c = 45.0f;
        sens.t_winding_c = 85.0f; sens.t_mag_nn_est_c = 148.0f;
        sens.fault_flags = ODE_FAULT_NONE;

        uint64_t e0 = mono_ns();
        foc_core_step(&foc, &sens, &cmd, &out);
        uint64_t e1 = mono_ns();

        wake_lat[i] = lat;
        exec_lat[i] = e1 - e0;
        if ((lat + (e1 - e0)) > period_ns) {
            st.deadline_misses++;
        }
        next_tick += period_ns;
        if (e1 > next_tick) {
            /* Resync if overrun occurred so next tick doesn't cascade artificially */
            next_tick = e1 + period_ns;
        }
    }

    if (with_stress) {
        g_stress_stop = 1;
        for (int s = 0; s < 3; ++s) {
            pthread_join(stress_t[s], NULL);
        }
    }

    if (csv_path && csv_path[0]) {
        FILE *fp = fopen(csv_path, "w");
        if (fp) {
            fprintf(fp, "iter,wake_jitter_ns,foc_exec_ns,total_ns\n");
            for (uint32_t i = 0; i < cycles; ++i) {
                fprintf(fp, "%u,%llu,%llu,%llu\n", i,
                        (unsigned long long)wake_lat[i],
                        (unsigned long long)exec_lat[i],
                        (unsigned long long)(wake_lat[i] + exec_lat[i]));
            }
            fclose(fp);
        }
    }

    qsort(wake_lat, cycles, sizeof(uint64_t), cmp_u64);
    qsort(exec_lat, cycles, sizeof(uint64_t), cmp_u64);
    st.min_us      = (double)wake_lat[0] * 1e-3;
    st.p50_us      = pct_ns_to_us(wake_lat, cycles, 0.50);
    st.p95_us      = pct_ns_to_us(wake_lat, cycles, 0.95);
    st.p99_us      = pct_ns_to_us(wake_lat, cycles, 0.99);
    st.p999_us     = pct_ns_to_us(wake_lat, cycles, 0.999);
    st.max_us      = (double)wake_lat[cycles - 1] * 1e-3;
    st.exec_p50_us = pct_ns_to_us(exec_lat, cycles, 0.50);
    st.exec_p99_us = pct_ns_to_us(exec_lat, cycles, 0.99);
    st.exec_max_us = (double)exec_lat[cycles - 1] * 1e-3;

    free(wake_lat);
    free(exec_lat);
    return st;
}

int main(int argc, char **argv) {
    uint32_t plant_steps = 1000000u; /* 1M steps */
    uint32_t foc_cycles  = 100000u;  /* 5 s @ 20 kHz */
    const char *json_out = NULL;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--plant-steps") == 0 && i + 1 < argc) {
            plant_steps = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--foc-cycles") == 0 && i + 1 < argc) {
            foc_cycles = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--json") == 0 && i + 1 < argc) {
            json_out = argv[++i];
        }
    }

    /* 1A. 1T Scalar Plant Step */
    ScalarPlant sp;
    scalar_plant_init(&sp);
    uint64_t t0 = mono_ns();
    for (uint32_t i = 0; i < plant_steps; ++i) {
        scalar_plant_step(&sp, i);
    }
    uint64_t t1 = mono_ns();
    double scalar_1t_ns = (double)(t1 - t0) / (double)plant_steps;

    /* 1B. 1T Explicit ARMv8 NEON (4-wide batched) */
    WorkerArg w1 = { .core_id = 0, .steps = plant_steps, .elapsed_ms = 0.0, .sink = 0.0f };
    neon_worker_fn(&w1);
    double neon_1t_4wide_ns = (w1.elapsed_ms * 1e6) / (double)plant_steps;
    double neon_1t_per_lane_ns = neon_1t_4wide_ns / 4.0;

    /* 1C. 4T Explicit ARMv8 NEON (4 cores x 4 SIMD lanes = 16 concurrent instances) */
    pthread_t th[4];
    WorkerArg wa[4];
    uint64_t mt0 = mono_ns();
    for (int c = 0; c < 4; ++c) {
        wa[c].core_id = c;
        wa[c].steps = plant_steps;
        wa[c].elapsed_ms = 0.0;
        wa[c].sink = 0.0f;
        pthread_create(&th[c], NULL, neon_worker_fn, &wa[c]);
    }
    for (int c = 0; c < 4; ++c) pthread_join(th[c], NULL);
    uint64_t mt1 = mono_ns();
    double neon_4t_wall_ms = (double)(mt1 - mt0) * 1e-6;
    double neon_4t_per_inst_ns = (double)(mt1 - mt0) / ((double)plant_steps * 16.0);

    /* 2. Fair A53 Linux SCHED_FIFO 20 kHz FOC Jitter (Idle vs DDR Stress) */
    FocJitterStats foc_idle   = run_a53_foc_20khz(foc_cycles, 3, 0, NULL);
    FocJitterStats foc_stress = run_a53_foc_20khz(foc_cycles, 3, 1, NULL);

    printf("=== Ocean Drive E — Fair Cortex-A53 (-O3 + NEON + 4T + SCHED_FIFO) Audit ===\n");
    printf("[VAL-11] Plant Step 1T Scalar:          %.1f ns/step (%.3f us) [sink=%.2f]\n",
           scalar_1t_ns, scalar_1t_ns * 1e-3, sp.iq);
    printf("[VAL-11] Plant Step 1T NEON (4-wide):   %.1f ns/4-inst (%.1f ns/inst amortized)\n",
           neon_1t_4wide_ns, neon_1t_per_lane_ns);
    printf("[VAL-11] Plant Step 4T NEON (16-inst):  %.2f ms for 16x%u steps (%.1f ns/inst amortized)\n",
           neon_4t_wall_ms, plant_steps, neon_4t_per_inst_ns);
    printf("[CTL-10] A53 20kHz FOC IDLE (n=%u, FIFO=%d): wake p50=%.3f p99=%.3f max=%.3f us | exec p50=%.3f p99=%.3f max=%.3f us | misses=%u\n",
           foc_idle.total_cycles, foc_idle.sched_fifo_ok,
           foc_idle.p50_us, foc_idle.p99_us, foc_idle.max_us,
           foc_idle.exec_p50_us, foc_idle.exec_p99_us, foc_idle.exec_max_us,
           foc_idle.deadline_misses);
    printf("[CTL-10] A53 20kHz FOC STRESS (n=%u, FIFO=%d): wake p50=%.3f p99=%.3f max=%.3f us | exec p50=%.3f p99=%.3f max=%.3f us | misses=%u\n",
           foc_stress.total_cycles, foc_stress.sched_fifo_ok,
           foc_stress.p50_us, foc_stress.p99_us, foc_stress.max_us,
           foc_stress.exec_p50_us, foc_stress.exec_p99_us, foc_stress.exec_max_us,
           foc_stress.deadline_misses);

    if (json_out) {
        FILE *fp = fopen(json_out, "w");
        if (fp) {
            fprintf(fp,
                "{\n"
                "  \"compiler_flags\": \"-O3 -mcpu=cortex-a53 -march=armv8-a+simd -ffast-math -std=c99 -pthread\",\n"
                "  \"plant_steps\": %u,\n"
                "  \"val11_plant_1t_scalar_ns\": %.3f,\n"
                "  \"val11_plant_1t_neon_4wide_ns\": %.3f,\n"
                "  \"val11_plant_1t_neon_per_inst_ns\": %.3f,\n"
                "  \"val11_plant_4t_neon_per_inst_ns\": %.3f,\n"
                "  \"ctl10_a53_foc_idle\": {\"n\": %u, \"sched_fifo\": %d, \"wake_p50_us\": %.3f, \"wake_p99_us\": %.3f, \"wake_max_us\": %.3f, \"exec_p50_us\": %.3f, \"exec_p99_us\": %.3f, \"exec_max_us\": %.3f, \"misses\": %u},\n"
                "  \"ctl10_a53_foc_stress\": {\"n\": %u, \"sched_fifo\": %d, \"wake_p50_us\": %.3f, \"wake_p99_us\": %.3f, \"wake_max_us\": %.3f, \"exec_p50_us\": %.3f, \"exec_p99_us\": %.3f, \"exec_max_us\": %.3f, \"misses\": %u}\n"
                "}\n",
                plant_steps, scalar_1t_ns, neon_1t_4wide_ns, neon_1t_per_lane_ns, neon_4t_per_inst_ns,
                foc_idle.total_cycles, foc_idle.sched_fifo_ok,
                foc_idle.p50_us, foc_idle.p99_us, foc_idle.max_us,
                foc_idle.exec_p50_us, foc_idle.exec_p99_us, foc_idle.exec_max_us, foc_idle.deadline_misses,
                foc_stress.total_cycles, foc_stress.sched_fifo_ok,
                foc_stress.p50_us, foc_stress.p99_us, foc_stress.max_us,
                foc_stress.exec_p50_us, foc_stress.exec_p99_us, foc_stress.exec_max_us, foc_stress.deadline_misses);
            fclose(fp);
        }
    }
    return 0;
}
