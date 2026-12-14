/* SPDX-License-Identifier: MIT */
#ifndef ODE_IPC_SHM_H
#define ODE_IPC_SHM_H

/*
 * Ocean Drive E — Dual-Port PL BRAM Lock-Free SPSC Shared Memory ABI (16 KB)
 *
 * Mapped simultaneously into both ZynqMP masters via True Dual-Port PL BRAM:
 *   - Cortex-A53 Linux UIO ("ode_ipc_bram"):  ODE_FPD_IPC_BASE = 0xA0040000 (16 KB)
 *   - Cortex-R5F bare-metal direct LPD MMIO:  ODE_LPD_IPC_BASE = 0x80010000 (16 KB)
 *
 * Concurrency & Memory Model:
 *   - Single-Producer / Single-Consumer (SPSC) lock-free ring buffers with
 *     strictly partitioned writer ownership:
 *       * OdeIpcA53Block (0x0000..0x007F): written ONLY by Cortex-A53
 *       * OdeIpcR5fBlock (0x0080..0x00FF): written ONLY by Cortex-R5F
 *       * cmd_ring[32]   (0x0100..0x0CFF): entries written by A53, read by R5F
 *       * telem_ring[128](0x0D00..0x3CFF): entries written by R5F, read by A53
 *   - Free-running unsigned 32-bit wrapping indices (modulo power-of-2 size);
 *     ring occupancy is (wr_idx - rd_idx), empty when wr_idx == rd_idx, full
 *     when (wr_idx - rd_idx) >= RING_SIZE.
 *   - All BRAM accesses use explicit 32-bit aligned volatile MMIO transfers and
 *     hardware data memory barriers (dmb) to remain trap-free on AArch64 Linux
 *     UIO Device-nGnRE mappings and bare-metal Cortex-R5F (-nostdlib).
 *
 * Total footprint: 15,616 bytes (0x3D00) <= 16,384 bytes (768 B spare headroom).
 * Compatible with C99, C11, and C++17.
 */

#include <stddef.h>
#include <stdint.h>
#include "ode_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * IPC Identity, Versioning & Ring Capacities
 * ============================================================================ */
#define ODE_IPC_MAGIC                   0x4F444531u /* "ODE1" */
#define ODE_IPC_R5F_MAGIC               0x52354631u /* "R5F1" */
#define ODE_IPC_ABI_VERSION             0x00010000u /* v1.0.0 */
#define ODE_IPC_BRAM_SIZE               16384u      /* 16 KB dual-port BRAM */
#define ODE_IPC_CONFIG_SHA256_LEN       32u         /* ARC-06 SHA-256 digest */

#define ODE_IPC_CMD_RING_SIZE           32u
#define ODE_IPC_CMD_RING_MASK           (ODE_IPC_CMD_RING_SIZE - 1u)

#define ODE_IPC_TELEM_RING_SIZE         128u
#define ODE_IPC_TELEM_RING_MASK         (ODE_IPC_TELEM_RING_SIZE - 1u)

/* ============================================================================
 * Portable Hardware Memory Barriers (AArch64, ARMv7-R/R5F, Host Fallback)
 * ============================================================================ */
#if defined(__aarch64__)
#  define ODE_IPC_DMB() __asm__ volatile("dmb sy" ::: "memory")
#  define ODE_IPC_DSB() __asm__ volatile("dsb sy" ::: "memory")
#elif defined(__arm__)
#  define ODE_IPC_DMB() __asm__ volatile("dmb" ::: "memory")
#  define ODE_IPC_DSB() __asm__ volatile("dsb" ::: "memory")
#elif defined(__GNUC__) || defined(__clang__)
#  define ODE_IPC_DMB() __sync_synchronize()
#  define ODE_IPC_DSB() __sync_synchronize()
#else
#  define ODE_IPC_DMB() do { } while (0)
#  define ODE_IPC_DSB() do { } while (0)
#endif

/* ============================================================================
 * Control Modes, Live Feature Flags & R5F Lifecycle States
 * ============================================================================ */
typedef enum {
    ODE_MODE_OFF          = 0u, /* Inverter gates disabled (safe Hi-Z) */
    ODE_MODE_OPEN_LOOP_VF = 1u, /* Open-loop V/f or fixed voltage vector */
    ODE_MODE_CURRENT_DQ   = 2u, /* Direct d/q current regulation (id_ref, iq_ref) */
    ODE_MODE_TORQUE_MTPA  = 3u, /* Torque regulation with MTPA / field weakening */
    ODE_MODE_SPEED_FOC    = 4u, /* Outer speed loop + inner d/q current FOC */
    ODE_MODE_CHIRP_ID     = 5u  /* System identification chirp / frequency sweep */
} OdeCtrlMode;

typedef enum {
    ODE_R5F_STATE_BOOT    = 0u, /* Firmware initializing TCM/VFP/LPD */
    ODE_R5F_STATE_IDLE    = 1u, /* Ready, gates off, waiting for A53 command */
    ODE_R5F_STATE_ARMED   = 2u, /* Watchdog armed, sensors synced, pre-charge */
    ODE_R5F_STATE_RUN     = 3u, /* Active 20 kHz FOC ISR driving inverter */
    ODE_R5F_STATE_FAULT   = 4u  /* Latched fault (OCP/WDOG/FOC_MISS/SW limit) */
} OdeR5fState;

/* A53 supervisor handshake flags (OdeIpcA53Block.a53_flags) */
#define ODE_IPC_A53_READY               (1u << 0) /* Header & SHA-256 initialized */
#define ODE_IPC_A53_CONFIG_VALID        (1u << 1) /* Active config_sha256 verified */
#define ODE_IPC_A53_TRACE_ARMED         (1u << 2) /* HIL DMA trace recording active */

/* Live FOC command feature bitmask (OdeA53ToR5fCmd.flags) */
#define ODE_CMD_FLAG_GATE_EN            (1u << 0) /* Request inverter gate enable */
#define ODE_CMD_FLAG_DECOUPLING         (1u << 1) /* Enable cross-coupling + back-EMF FF */
#define ODE_CMD_FLAG_DEADTIME_COMP      (1u << 2) /* Enable inverter dead-time compensation */
#define ODE_CMD_FLAG_MTPA               (1u << 3) /* Enable MTPA d-axis current trajectory */
#define ODE_CMD_FLAG_FIELD_WEAKEN       (1u << 4) /* Enable voltage-ellipse field weakening */
#define ODE_CMD_FLAG_SENSORLESS         (1u << 5) /* Switch feedback angle to observer est */
#define ODE_CMD_FLAG_THERMAL_DERATE     (1u << 6) /* Apply ode_nn_temp derating scale */
#define ODE_CMD_FLAG_CHIRP_EN           (1u << 7) /* Superimpose chirp excitation */
#define ODE_CMD_FLAG_EXPLICIT_PI        (1u << 8) /* Use explicit kp/ki instead of bw_*_hz */
#define ODE_CMD_FLAG_FAULT_RESET        (1u << 9) /* Request R5F fault latch clear */

/* ============================================================================
 * Block 0: A53-Owned Control, ARC-06 Config Digest & Ring Pointers (128 bytes)
 * ============================================================================ */
typedef struct {
    uint32_t          magic;                                /* [0x00] ODE_IPC_MAGIC */
    uint32_t          abi_version;                          /* [0x04] ODE_IPC_ABI_VERSION */
    uint32_t          shm_size_bytes;                       /* [0x08] sizeof(OdeIpcShm) */
    uint32_t          cmd_ring_cap;                         /* [0x0C] ODE_IPC_CMD_RING_SIZE (32) */
    uint32_t          telem_ring_cap;                       /* [0x10] ODE_IPC_TELEM_RING_SIZE (128) */
    uint32_t          config_epoch;                         /* [0x14] Monotonic config revision */
    uint32_t          a53_heartbeat;                        /* [0x18] A53 supervisor counter */
    uint32_t          telem_decim;                          /* [0x1C] 20 kHz / decim (e.g. 20 -> 1 kHz) */
    uint8_t           config_sha256[ODE_IPC_CONFIG_SHA256_LEN]; /* [0x20..0x3F] ARC-06 digest */
    volatile uint32_t cmd_wr_idx;                           /* [0x40] SPSC producer index (A53 only) */
    volatile uint32_t telem_rd_idx;                         /* [0x44] SPSC consumer index (A53 only) */
    uint32_t          a53_flags;                            /* [0x48] ODE_IPC_A53_* */
    uint32_t          a53_reserved[13];                     /* [0x4C..0x7F] Zero-initialized padding */
} OdeIpcA53Block;

/* ============================================================================
 * Block 1: R5F-Owned Heartbeat, Cycle Telemetry & Ring Pointers (128 bytes)
 * ============================================================================ */
typedef struct {
    volatile uint32_t r5f_magic;         /* [0x00] ODE_IPC_R5F_MAGIC */
    volatile uint32_t r5f_abi_version;   /* [0x04] ODE_IPC_ABI_VERSION */
    volatile uint32_t r5f_heartbeat;     /* [0x08] Incremented periodically by R5F */
    volatile uint32_t r5f_state;         /* [0x0C] OdeR5fState */
    volatile uint32_t cmd_rd_idx;        /* [0x10] SPSC consumer index (R5F only) */
    volatile uint32_t telem_wr_idx;      /* [0x14] SPSC producer index (R5F only) */
    volatile uint32_t telem_dropped;     /* [0x18] Telemetry samples dropped on ring full */
    volatile uint32_t cmd_applied_seq;   /* [0x1C] Last OdeA53ToR5fCmd.seq applied */
    volatile uint32_t config_epoch_ack;  /* [0x20] Last config_epoch acknowledged */
    volatile uint32_t isr_count;         /* [0x24] Total 20 kHz FOC ISRs executed */
    volatile uint32_t isr_lat_last_cyc;  /* [0x28] Latest ISR entry latency [PL cycles] */
    volatile uint32_t isr_lat_max_cyc;   /* [0x2C] Peak ISR entry latency [PL cycles] */
    volatile uint32_t isr_exec_last_cyc; /* [0x30] Latest ISR execution time [PL cycles] */
    volatile uint32_t isr_exec_min_cyc;  /* [0x34] Minimum ISR execution time [PL cycles] */
    volatile uint32_t isr_exec_max_cyc;  /* [0x38] Peak ISR execution time [PL cycles] */
    volatile uint32_t foc_miss_count;    /* [0x3C] FOC deadline misses (> 7143 PL cycles) */
    volatile uint32_t pmu_ccnt_last;     /* [0x40] R5F PMU CCNT snapshot */
    volatile uint32_t active_faults;     /* [0x44] Active ODE_STAT_* + SW fault mask */
    volatile uint32_t r5f_reserved[14];  /* [0x48..0x7F] Zero-initialized padding */
} OdeIpcR5fBlock;

/* ============================================================================
 * Block 2 Entry: A53 -> R5F Command Record (96 bytes, 32 slots = 3,072 bytes)
 * ============================================================================ */
typedef struct {
    uint32_t seq;            /* [0x00] Monotonic command sequence number */
    uint32_t flags;          /* [0x04] ODE_CMD_FLAG_* feature bitmask */
    uint32_t mode;           /* [0x08] OdeCtrlMode */
    uint32_t reserved0;      /* [0x0C] Reserved (must be 0) */
    float    torque_ref_nm;  /* [0x10] Electromagnetic torque setpoint [N*m] */
    float    omega_ref_rads; /* [0x14] Mechanical speed setpoint [rad/s] */
    float    id_ref_a;       /* [0x18] Direct d-axis current setpoint [A] */
    float    iq_ref_a;       /* [0x1C] Direct q-axis current setpoint [A] */
    float    bw_curr_hz;     /* [0x20] Target current-loop bandwidth [Hz] */
    float    bw_speed_hz;    /* [0x24] Target speed-loop bandwidth [Hz] */
    float    kp_d;           /* [0x28] Explicit d-axis proportional gain [V/A] */
    float    ki_d;           /* [0x2C] Explicit d-axis integral gain [V/(A*s)] */
    float    kp_q;           /* [0x30] Explicit q-axis proportional gain [V/A] */
    float    ki_q;           /* [0x34] Explicit q-axis integral gain [V/(A*s)] */
    float    kp_spd;         /* [0x38] Explicit speed proportional gain [N*m/(rad/s)] */
    float    ki_spd;         /* [0x3C] Explicit speed integral gain [N*m/rad] */
    float    deadtime_us;    /* [0x40] Dead-time compensation duration [us] */
    float    obs_gain;       /* [0x44] Sensorless observer / PLL gain [Hz or rad/s] */
    float    chirp_amp;      /* [0x48] Chirp excitation amplitude ([A] or [V]) */
    float    chirp_f0_hz;    /* [0x4C] Chirp start frequency [Hz] */
    float    chirp_f1_hz;    /* [0x50] Chirp stop frequency [Hz] */
    float    chirp_dur_s;    /* [0x54] Chirp sweep duration [s] */
    float    i_max_a;        /* [0x58] Software phase current limit [A] */
    float    v_max_ratio;    /* [0x5C] SVPWM modulation limit (e.g. 0.95) */
} OdeA53ToR5fCmd;

/* ============================================================================
 * Block 3 Entry: R5F -> A53 Telemetry Record (96 bytes, 128 slots = 12,288 bytes)
 * ============================================================================ */
typedef struct {
    uint64_t ts_cyc;        /* [0x00..0x07] 64-bit PL cycle timestamp (7.000 ns/tick) */
    uint32_t seq;           /* [0x08..0x0B] Monotonic telemetry sample sequence */
    uint32_t fault_flags;   /* [0x0C..0x0F] Active ODE_STAT_* and controller faults */
    float    id_a;          /* [0x10..0x13] Measured d-axis current [A] */
    float    iq_a;          /* [0x14..0x17] Measured q-axis current [A] */
    float    id_ref_a;      /* [0x18..0x1B] Active d-axis current reference [A] */
    float    iq_ref_a;      /* [0x1C..0x1F] Active q-axis current reference [A] */
    float    ud_v;          /* [0x20..0x23] Commanded d-axis voltage [V] */
    float    uq_v;          /* [0x24..0x27] Commanded q-axis voltage [V] */
    float    ia_a;          /* [0x28..0x2B] Measured phase-A current [A] */
    float    ib_a;          /* [0x2C..0x2F] Measured phase-B current [A] */
    float    vdc_v;         /* [0x30..0x33] Measured DC-link voltage [V] */
    float    omega_m_rads;  /* [0x34..0x37] Mechanical angular velocity [rad/s] */
    float    theta_e_rad;   /* [0x38..0x3B] Encoder electrical angle [rad] */
    float    theta_est_rad; /* [0x3C..0x3F] Sensorless observer angle [rad] */
    float    te_est_nm;     /* [0x40..0x43] Controller-estimated torque [N*m] */
    float    t_mag_nn_c;    /* [0x44..0x47] Virtual NN magnet temperature [deg C] */
    uint16_t duty_a_q16;    /* [0x48..0x49] Applied phase-A duty (Q0.16) */
    uint16_t duty_b_q16;    /* [0x4A..0x4B] Applied phase-B duty (Q0.16) */
    uint16_t duty_c_q16;    /* [0x4C..0x4D] Applied phase-C duty (Q0.16) */
    uint16_t derate_q16;    /* [0x4E..0x4F] Active thermal derating scale (Q0.16) */
    uint32_t isr_lat_cyc;   /* [0x50..0x53] ISR dispatch latency [PL cycles] */
    uint32_t isr_exec_cyc;  /* [0x54..0x57] ISR execution duration [PL cycles] */
    uint16_t ctrl_mode;     /* [0x58..0x59] Active OdeCtrlMode */
    uint16_t ctrl_flags;    /* [0x5A..0x5B] Active ODE_CMD_FLAG_* low 16 bits */
    float    ic_a;          /* [0x5C..0x5F] Measured phase-C current [A] */
} OdeR5fToA53Sample;

/* ============================================================================
 * Top-Level Dual-Port BRAM Image (15,616 bytes <= 16,384 bytes)
 * ============================================================================ */
typedef struct {
    OdeIpcA53Block    a53;                              /* 0x0000..0x007F (128 B) */
    OdeIpcR5fBlock    r5f;                              /* 0x0080..0x00FF (128 B) */
    OdeA53ToR5fCmd    cmd_ring[ODE_IPC_CMD_RING_SIZE];  /* 0x0100..0x0CFF (3,072 B) */
    OdeR5fToA53Sample telem_ring[ODE_IPC_TELEM_RING_SIZE]; /* 0x0D00..0x3CFF (12,288 B) */
} OdeIpcShm;

/* Compile-Time Layout & Footprint Verification */
ODE_STATIC_ASSERT(sizeof(OdeIpcA53Block) == 128u, OdeIpcA53Block_must_be_128_bytes);
ODE_STATIC_ASSERT(sizeof(OdeIpcR5fBlock) == 128u, OdeIpcR5fBlock_must_be_128_bytes);
ODE_STATIC_ASSERT(sizeof(OdeA53ToR5fCmd) == 96u, OdeA53ToR5fCmd_must_be_96_bytes);
ODE_STATIC_ASSERT(sizeof(OdeR5fToA53Sample) == 96u, OdeR5fToA53Sample_must_be_96_bytes);
ODE_STATIC_ASSERT(offsetof(OdeIpcShm, r5f) == 128u, OdeIpcShm_r5f_offset_128);
ODE_STATIC_ASSERT(offsetof(OdeIpcShm, cmd_ring) == 256u, OdeIpcShm_cmd_ring_offset_256);
ODE_STATIC_ASSERT(offsetof(OdeIpcShm, telem_ring) == 3328u, OdeIpcShm_telem_ring_offset_3328);
ODE_STATIC_ASSERT(sizeof(OdeIpcShm) == 15616u, OdeIpcShm_exact_size_15616);
ODE_STATIC_ASSERT(sizeof(OdeIpcShm) <= ODE_IPC_BRAM_SIZE, OdeIpcShm_must_fit_in_16KB_BRAM);
ODE_STATIC_ASSERT((ODE_IPC_CMD_RING_SIZE & ODE_IPC_CMD_RING_MASK) == 0u, cmd_ring_power_of_2);
ODE_STATIC_ASSERT((ODE_IPC_TELEM_RING_SIZE & ODE_IPC_TELEM_RING_MASK) == 0u, telem_ring_power_of_2);

/* ============================================================================
 * Trap-Free 32-Bit Aligned MMIO Copy Helpers (No libc / No Unaligned Access)
 * ============================================================================ */
static inline void ode_ipc_mmio_write_words(volatile void *dst_mmio, const void *src_ram, size_t nbytes) {
    volatile uint32_t *d = (volatile uint32_t *)dst_mmio;
    const uint8_t     *s = (const uint8_t *)src_ram;
    size_t nwords = nbytes >> 2;
    size_t i;
    for (i = 0u; i < nwords; ++i) {
        size_t off = i << 2;
        uint32_t w = ((uint32_t)s[off + 0u])
                   | ((uint32_t)s[off + 1u] << 8)
                   | ((uint32_t)s[off + 2u] << 16)
                   | ((uint32_t)s[off + 3u] << 24);
        d[i] = w;
    }
}

static inline void ode_ipc_mmio_read_words(void *dst_ram, const volatile void *src_mmio, size_t nbytes) {
    uint8_t                 *d = (uint8_t *)dst_ram;
    const volatile uint32_t *s = (const volatile uint32_t *)src_mmio;
    size_t nwords = nbytes >> 2;
    size_t i;
    for (i = 0u; i < nwords; ++i) {
        uint32_t w = s[i];
        size_t off = i << 2;
        d[off + 0u] = (uint8_t)(w & 0xFFu);
        d[off + 1u] = (uint8_t)((w >> 8) & 0xFFu);
        d[off + 2u] = (uint8_t)((w >> 16) & 0xFFu);
        d[off + 3u] = (uint8_t)((w >> 24) & 0xFFu);
    }
}

/* ============================================================================
 * Lock-Free SPSC Ring Operations (Return 1 on success, 0 on full / empty)
 * ============================================================================ */

/* Called ONLY by Cortex-A53 producer */
static inline int ode_ipc_cmd_push(volatile OdeIpcShm *shm, const OdeA53ToR5fCmd *cmd) {
    uint32_t wr = shm->a53.cmd_wr_idx;
    uint32_t rd = shm->r5f.cmd_rd_idx;
    ODE_IPC_DMB();
    if ((uint32_t)(wr - rd) >= ODE_IPC_CMD_RING_SIZE) {
        return 0; /* Ring full */
    }
    ode_ipc_mmio_write_words(&shm->cmd_ring[wr & ODE_IPC_CMD_RING_MASK], cmd, sizeof(*cmd));
    ODE_IPC_DMB();
    shm->a53.cmd_wr_idx = wr + 1u;
    ODE_IPC_DSB();
    return 1;
}

/* Called ONLY by Cortex-R5F consumer */
static inline int ode_ipc_cmd_pop(volatile OdeIpcShm *shm, OdeA53ToR5fCmd *out) {
    uint32_t rd = shm->r5f.cmd_rd_idx;
    uint32_t wr = shm->a53.cmd_wr_idx;
    ODE_IPC_DMB();
    if (wr == rd) {
        return 0; /* Ring empty */
    }
    ode_ipc_mmio_read_words(out, &shm->cmd_ring[rd & ODE_IPC_CMD_RING_MASK], sizeof(*out));
    ODE_IPC_DMB();
    shm->r5f.cmd_rd_idx = rd + 1u;
    ODE_IPC_DSB();
    return 1;
}

/* Called ONLY by Cortex-R5F producer */
static inline int ode_ipc_telem_push(volatile OdeIpcShm *shm, const OdeR5fToA53Sample *sample) {
    uint32_t wr = shm->r5f.telem_wr_idx;
    uint32_t rd = shm->a53.telem_rd_idx;
    ODE_IPC_DMB();
    if ((uint32_t)(wr - rd) >= ODE_IPC_TELEM_RING_SIZE) {
        shm->r5f.telem_dropped = shm->r5f.telem_dropped + 1u;
        return 0; /* Ring full */
    }
    ode_ipc_mmio_write_words(&shm->telem_ring[wr & ODE_IPC_TELEM_RING_MASK], sample, sizeof(*sample));
    ODE_IPC_DMB();
    shm->r5f.telem_wr_idx = wr + 1u;
    ODE_IPC_DSB();
    return 1;
}

/* Called ONLY by Cortex-A53 consumer */
static inline int ode_ipc_telem_pop(volatile OdeIpcShm *shm, OdeR5fToA53Sample *out) {
    uint32_t rd = shm->a53.telem_rd_idx;
    uint32_t wr = shm->r5f.telem_wr_idx;
    ODE_IPC_DMB();
    if (wr == rd) {
        return 0; /* Ring empty */
    }
    ode_ipc_mmio_read_words(out, &shm->telem_ring[rd & ODE_IPC_TELEM_RING_MASK], sizeof(*out));
    ODE_IPC_DMB();
    shm->a53.telem_rd_idx = rd + 1u;
    ODE_IPC_DSB();
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* ODE_IPC_SHM_H */
