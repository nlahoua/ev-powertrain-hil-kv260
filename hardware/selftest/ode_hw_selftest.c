/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Live Hardware Verification, Silicon NN-06 Audit & Closed-Loop Soak Utility
 * Target: AMD Kria KV260 (Cortex-A53 Linux aarch64 + Cortex-R5F_0 TCM + PL 142.857 MHz)
 *
 * Subcommands:
 *   --probe                                     Verify all 5 UIO apertures, 64-bit timebase,
 *                                               NN model hash, IPC BRAM RW, and /dev/od_cma.
 *   --nn-verify <csv_path>                      Bit-exact 0-LSB NN-06 audit across all golden
 *                                               vectors + NN-08 derating curve (130..170 C).
 *   --closed-loop <seconds> [--stress]          Full 5-engine closed-loop silicon soak with
 *       [--out-dir <dir>] [--timelapse <1..100>] 100%-coverage BRAM histograms, energy balance,
 *                                               live NN updates, INA260/AMS logging & DDR/DMA stress.
 *   --safety-test [--stop-r5f]                  Verify CTL-12 hardware watchdog + SIM-13 OCP latch.
 *
 * Optional:
 *   --out-json <path>                           Write structured JSON summary report.
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "../common/fpga_filter_regs.h"
#include "../common/ode_ipc_shm.h"
#include "../common/ode_regs.h"
#include "../driver/od_cma.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

/* ============================================================================
 * Extended Verified HLS AXI-Lite Register Offsets & Constants
 * Sources:
 *   - hardware/hls/hil/ode_hil_plant.h & xode_hil_plant_hw.h
 *   - hardware/hls/nn/ode_nn_temp.h, ode_nn_weights.h & xode_nn_temp_hw.h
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
#  define ODE_HIL_EXT_IDEAL_INVERTER     (1u << 8)
#  define ODE_HIL_EXT_HOLD_SPEED         (1u << 9)
#  define ODE_HIL_EXT_ENC_QUANT_OFF      (1u << 10)
#  define ODE_HIL_EXT_ENERGY_RESET       (1u << 11)
#  define ODE_HIL_EXT_LOAD_INIT          (1u << 12)
#  define ODE_HIL_EXT_PACED_RT           (1u << 13)
#endif

#ifndef ODE_NN_CTRL_FEAT_DIRECT
#  define ODE_NN_CTRL_FEAT_DIRECT        (1u << 4)
#  define ODE_NN_REG_IN_T_COOLANT        0x00B8u
#  define ODE_NN_REG_FEAT_PAIR0          0x00C0u
#  define ODE_NN_MODEL_HASH_LO_VAL       0x9688D15Au
#  define ODE_NN_MODEL_HASH_HI_VAL       0xBA1AAA04u
#  define ODE_NN_DEFAULT_T_WARN_MAG      (140 << 8)
#  define ODE_NN_DEFAULT_T_CRIT_MAG      (160 << 8)
#  define ODE_NN_DEFAULT_T_WARN_WND      (160 << 8)
#  define ODE_NN_DEFAULT_T_CRIT_WND      (180 << 8)
#  define ODE_NN_DEFAULT_T_COOLANT       (40 << 8)
#  define ODE_NN_DERATE_FULL_Q0_16       0xFFFFu
#  define ODE_NN_DERATE_FLOOR_Q0_16      13107u
#endif

/* Spare BRAM test window strictly above sizeof(OdeIpcShm) = 15616 (0x3D00) within 16 KB */
#define ODE_IPC_SPARE_TEST_OFF           0x3E00u
#define ODE_IPC_SPARE_TEST_WORDS         64u

static volatile sig_atomic_t g_stop_requested = 0;

static void handle_sigint(int sig) {
    (void)sig;
    g_stop_requested = 1;
}

/* ============================================================================
 * Strict 32-Bit Aligned MMIO Helpers & Monotonic Time Utilities
 * ============================================================================ */
static inline uint32_t mmio_r32(volatile uint32_t *base, uint32_t byte_off) {
    return base[byte_off >> 2];
}

static inline void mmio_w32(volatile uint32_t *base, uint32_t byte_off, uint32_t val) {
    base[byte_off >> 2] = val;
}

static uint64_t tb_read_time64(volatile uint32_t *mm_tb) {
    uint32_t lo = mmio_r32(mm_tb, ODE_TB_REG_TIME_LO);
    ODE_IPC_DMB();
    uint32_t hi = mmio_r32(mm_tb, ODE_TB_REG_TIME_HI);
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

static double mono_now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static void sleep_us(uint64_t us) {
    struct timespec req;
    req.tv_sec  = (time_t)(us / 1000000ULL);
    req.tv_nsec = (long)((us % 1000000ULL) * 1000ULL);
    while (nanosleep(&req, &req) != 0 && errno == EINTR) {
        if (g_stop_requested) break;
    }
}

static void sleep_ms(uint32_t ms) {
    sleep_us((uint64_t)ms * 1000ULL);
}

static int ensure_dir(const char *dir) {
    if (!dir || dir[0] == '\0') return -1;
    if (mkdir(dir, 0755) == 0 || errno == EEXIST) return 0;
    return -1;
}

/* ============================================================================
 * UIO Device Mapping & CMA Helper
 * ============================================================================ */
typedef struct {
    int                fd;
    volatile uint32_t *mm;
    size_t             size;
    char               dev_path[32];
    char               uio_name[64];
} UioMap;

typedef struct {
    UioMap filters;
    UioMap tb;
    UioMap hil;
    UioMap nn;
    UioMap ipc;
} OdeHwCtx;

static void uio_init_empty(UioMap *u) {
    memset(u, 0, sizeof(*u));
    u->fd = -1;
}

static int uio_name_matches(const char *actual, const char *target) {
    size_t tlen = strlen(target);
    if (strncmp(actual, target, tlen) != 0) return 0;
    return (actual[tlen] == '\0' || actual[tlen] == '@') ? 1 : 0;
}

static int uio_open_by_name(const char *target_name, size_t map_size, UioMap *out) {
    uio_init_empty(out);
    for (int idx = 0; idx < 32; ++idx) {
        char sys_path[128];
        char name_buf[128];
        snprintf(sys_path, sizeof(sys_path), "/sys/class/uio/uio%d/name", idx);
        FILE *fp = fopen(sys_path, "r");
        if (!fp) continue;
        int ok = (fgets(name_buf, sizeof(name_buf), fp) != NULL);
        fclose(fp);
        if (!ok) continue;
        size_t len = strlen(name_buf);
        while (len > 0 && (name_buf[len - 1] == '\n' || name_buf[len - 1] == '\r')) {
            name_buf[--len] = '\0';
        }
        if (uio_name_matches(name_buf, target_name)) {
            char dev[32];
            snprintf(dev, sizeof(dev), "/dev/uio%d", idx);
            int fd = open(dev, O_RDWR | O_SYNC | O_CLOEXEC);
            if (fd < 0) {
                fprintf(stderr, "[ERROR] Found %s at %s but open failed: %s\n",
                        target_name, dev, strerror(errno));
                return -1;
            }
            void *mm = mmap(NULL, map_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
            if (mm == MAP_FAILED) {
                fprintf(stderr, "[ERROR] mmap(%s, %zu) failed: %s\n",
                        dev, map_size, strerror(errno));
                close(fd);
                return -1;
            }
            out->fd   = fd;
            out->mm   = (volatile uint32_t *)mm;
            out->size = map_size;
            snprintf(out->dev_path, sizeof(out->dev_path), "%s", dev);
            snprintf(out->uio_name, sizeof(out->uio_name), "%s", name_buf);
            return 0;
        }
    }
    return -1;
}

static void uio_close(UioMap *u) {
    if (!u) return;
    if (u->mm) {
        munmap((void *)u->mm, u->size);
        u->mm = NULL;
    }
    if (u->fd >= 0) {
        close(u->fd);
        u->fd = -1;
    }
}

static void hw_ctx_init(OdeHwCtx *ctx) {
    uio_init_empty(&ctx->filters);
    uio_init_empty(&ctx->tb);
    uio_init_empty(&ctx->hil);
    uio_init_empty(&ctx->nn);
    uio_init_empty(&ctx->ipc);
}

static void hw_ctx_close(OdeHwCtx *ctx) {
    uio_close(&ctx->filters);
    uio_close(&ctx->tb);
    uio_close(&ctx->hil);
    uio_close(&ctx->nn);
    uio_close(&ctx->ipc);
}

typedef struct {
    int      fd;
    void    *virt;
    size_t   size;
    uint64_t phys;
} CmaBuf;

static int cma_buf_alloc(CmaBuf *b, size_t size) {
    memset(b, 0, sizeof(*b));
    b->fd = -1;
    int fd = open(OD_CMA_DEV_PATH, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;

    struct od_cma_alloc req;
    memset(&req, 0, sizeof(req));
    req.size = (uint64_t)size;
    if (ioctl(fd, OD_CMA_IOC_ALLOC, &req) < 0) {
        close(fd);
        return -1;
    }
    void *virt = mmap(NULL, (size_t)req.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (virt == MAP_FAILED) {
        close(fd);
        return -1;
    }
    b->fd   = fd;
    b->virt = virt;
    b->size = (size_t)req.size;
    b->phys = req.phys_addr;
    return 0;
}

static void cma_buf_free(CmaBuf *b) {
    if (!b) return;
    if (b->virt) {
        munmap(b->virt, b->size);
        b->virt = NULL;
    }
    if (b->fd >= 0) {
        close(b->fd);
        b->fd = -1;
    }
}

/* ============================================================================
 * Sysfs Sensors: INA260 Power & Xilinx AMS Temperatures
 * ============================================================================ */
typedef struct {
    char ina260_dir[128];
    char ams_dir[128];
} HwmonPaths;

typedef struct {
    int    ina_valid;
    double power_w;
    double voltage_v;
    double current_a;
    int    ams_valid;
    double temp_lpd_c;
    double temp_fpd_c;
    double temp_pl_c;
} SysEnvSample;

static int read_sysfs_double(const char *path, double *out) {
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;
    double v = 0.0;
    int ok = (fscanf(fp, "%lf", &v) == 1);
    fclose(fp);
    if (!ok) return -1;
    *out = v;
    return 0;
}

static void hwmon_discover(HwmonPaths *hp) {
    memset(hp, 0, sizeof(*hp));
    for (int i = 0; i < 32; ++i) {
        char path[128], name[64];
        snprintf(path, sizeof(path), "/sys/class/hwmon/hwmon%d/name", i);
        FILE *fp = fopen(path, "r");
        if (!fp) continue;
        int ok = (fgets(name, sizeof(name), fp) != NULL);
        fclose(fp);
        if (!ok) continue;
        size_t len = strlen(name);
        while (len > 0 && (name[len - 1] == '\n' || name[len - 1] == '\r')) name[--len] = '\0';

        if (hp->ina260_dir[0] == '\0' && strstr(name, "ina260") != NULL) {
            snprintf(hp->ina260_dir, sizeof(hp->ina260_dir), "/sys/class/hwmon/hwmon%d", i);
        }
        if (hp->ams_dir[0] == '\0' && (strcmp(name, "ams") == 0 || strstr(name, "ams") != NULL)) {
            snprintf(hp->ams_dir, sizeof(hp->ams_dir), "/sys/class/hwmon/hwmon%d", i);
        }
    }
}

static void hwmon_sample(const HwmonPaths *hp, SysEnvSample *s) {
    memset(s, 0, sizeof(*s));
    if (hp->ina260_dir[0] != '\0') {
        char p[192];
        double raw = 0.0;
        snprintf(p, sizeof(p), "%s/power1_input", hp->ina260_dir);
        if (read_sysfs_double(p, &raw) == 0) {
            s->power_w   = raw * 1e-6; /* uW -> W */
            s->ina_valid = 1;
        }
        snprintf(p, sizeof(p), "%s/in1_input", hp->ina260_dir);
        if (read_sysfs_double(p, &raw) == 0) {
            s->voltage_v = raw * 1e-3; /* mV -> V */
        }
        snprintf(p, sizeof(p), "%s/curr1_input", hp->ina260_dir);
        if (read_sysfs_double(p, &raw) == 0) {
            s->current_a = raw * 1e-3; /* mA -> A */
        }
    }
    if (hp->ams_dir[0] != '\0') {
        char p[192];
        double raw = 0.0;
        snprintf(p, sizeof(p), "%s/temp1_input", hp->ams_dir);
        if (read_sysfs_double(p, &raw) == 0) {
            s->temp_lpd_c = raw * 1e-3;
            s->ams_valid  = 1;
        }
        snprintf(p, sizeof(p), "%s/temp2_input", hp->ams_dir);
        if (read_sysfs_double(p, &raw) == 0) {
            s->temp_fpd_c = raw * 1e-3;
        }
        snprintf(p, sizeof(p), "%s/temp3_input", hp->ams_dir);
        if (read_sysfs_double(p, &raw) == 0) {
            s->temp_pl_c = raw * 1e-3;
        }
    }
}

/* ============================================================================
 * Hardware Histogram Snapshot & Exact Percentile Calculator
 * ============================================================================ */
typedef struct {
    uint32_t hist_id;
    uint32_t total;
    uint32_t min_cyc;
    uint32_t max_cyc;
    uint32_t overflow;
    uint32_t misses;
    uint32_t deadline;
    uint32_t bins[ODE_HIST_NUM_BINS];
    uint32_t p50_cyc;
    uint32_t p99_cyc;
    uint32_t p999_cyc;
} HistSnap;

static uint32_t hist_quantile_cyc(const HistSnap *h, double q) {
    if (h->total == 0u) return 0u;
    uint64_t target = (uint64_t)ceil((double)h->total * q);
    if (target == 0ULL) target = 1ULL;
    uint64_t acc = 0ULL;
    for (uint32_t b = 0u; b < ODE_HIST_NUM_BINS; ++b) {
        acc += (uint64_t)h->bins[b];
        if (acc >= target) {
            uint32_t hi = ode_hist_bin_hi_cycles(b);
            if (h->max_cyc > 0u && hi > h->max_cyc && b < 63u) {
                return h->max_cyc;
            }
            return hi;
        }
    }
    return h->max_cyc;
}

static void hist_read(volatile uint32_t *mm_tb, uint32_t hid, HistSnap *out) {
    memset(out, 0, sizeof(*out));
    out->hist_id  = hid;
    out->total    = mmio_r32(mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_TOTAL_CNT));
    out->min_cyc  = mmio_r32(mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_MIN_CYCLES));
    out->max_cyc  = mmio_r32(mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_MAX_CYCLES));
    out->overflow = mmio_r32(mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_OVERFLOW_CNT));
    out->misses   = mmio_r32(mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_MISS_CNT));
    out->deadline = mmio_r32(mm_tb, ODE_TB_HIST_REG(hid, ODE_HIST_OFF_DEADLINE));
    for (uint32_t b = 0u; b < ODE_HIST_NUM_BINS; ++b) {
        out->bins[b] = mmio_r32(mm_tb, ODE_TB_HIST_BIN(hid, b));
    }
    if (out->total == 0u) {
        out->min_cyc = 0u;
    }
    out->p50_cyc  = hist_quantile_cyc(out, 0.50);
    out->p99_cyc  = hist_quantile_cyc(out, 0.99);
    out->p999_cyc = hist_quantile_cyc(out, 0.999);
}

static const char *hist_name(uint32_t hid) {
    switch (hid) {
        case ODE_HIST_ID_HIL_STEP: return "hist_hil_step";
        case ODE_HIST_ID_ISR_LAT:  return "hist_isr_lat";
        case ODE_HIST_ID_ISR_EXEC: return "hist_isr_exec";
        default:                   return "hist_unknown";
    }
}

/* ============================================================================
 * PL IP Control Helpers: ode_hil_plant & ode_nn_temp
 * ============================================================================ */
static int hls_wait_done(volatile uint32_t *mm_ip, uint32_t max_polls) {
    for (uint32_t i = 0u; i < max_polls; ++i) {
        uint32_t ctrl = mmio_r32(mm_ip, ODE_HLS_REG_AP_CTRL);
        if ((ctrl & ODE_HLS_AP_DONE) != 0u) return 0;
    }
    return -1;
}

static int hls_wait_idle(volatile uint32_t *mm_ip, uint32_t max_polls) {
    for (uint32_t i = 0u; i < max_polls; ++i) {
        uint32_t ctrl = mmio_r32(mm_ip, ODE_HLS_REG_AP_CTRL);
        if ((ctrl & ODE_HLS_AP_IDLE) != 0u) return 0;
    }
    return -1;
}

static int hil_stop(volatile uint32_t *mm_hil) {
    mmio_w32(mm_hil, ODE_HLS_REG_AP_CTRL, 0u);
    ODE_IPC_DSB();
    return hls_wait_idle(mm_hil, 200000u);
}

static int hil_reset_and_start_p1(volatile uint32_t *mm_hil, volatile uint32_t *mm_tb,
                                  uint32_t timelapse, int start_auto) {
    if (hil_stop(mm_hil) != 0) {
        fprintf(stderr, "[ERROR] ode_hil_plant failed to enter AP_IDLE before reset\n");
        return -1;
    }
    if (timelapse < 1u) timelapse = 1u;
    if (timelapse > 100u) timelapse = 100u;

    /* Disable trace DMA during selftest unless explicitly armed */
    mmio_w32(mm_hil, ODE_HIL_REG_TRACE_CTRL, 0u);

    /* Program exact Parameter Set P1 defaults */
    mmio_w32(mm_hil, ODE_HIL_REG_STEP_CYCLES,   ODE_HIL_DEFAULT_STEP_CYCLES);
    mmio_w32(mm_hil, ODE_HIL_REG_PWM_PERIOD,    ODE_PWM_DEFAULT_PERIOD_CYCLES);
    mmio_w32(mm_hil, ODE_HIL_REG_DEADTIME_CYC,  ODE_HIL_DEFAULT_STEP_CYCLES); /* 143 cyc = 1.001 us */
    mmio_w32(mm_hil, ODE_HIL_REG_OCP_LIMIT,     (uint32_t)ODE_TO_Q16_16(400.0));
    mmio_w32(mm_hil, ODE_HIL_REG_VDC_NOM,       (uint32_t)ODE_TO_Q16_16(400.0));
    mmio_w32(mm_hil, ODE_HIL_REG_RS_MOHM,       (uint32_t)ODE_TO_Q16_16(10.0));
    mmio_w32(mm_hil, ODE_HIL_REG_LD_UH,         (uint32_t)ODE_TO_Q16_16(200.0));
    mmio_w32(mm_hil, ODE_HIL_REG_LQ_UH,         (uint32_t)ODE_TO_Q16_16(500.0));
    mmio_w32(mm_hil, ODE_HIL_REG_PSI_F_MWB,     (uint32_t)ODE_TO_Q16_16(70.0));
    mmio_w32(mm_hil, ODE_HIL_REG_INERTIA_GM2,   (uint32_t)ODE_TO_Q16_16(25.0));
    mmio_w32(mm_hil, ODE_HIL_REG_FRICTION_MNMS, (uint32_t)ODE_TO_Q16_16(0.5));
    mmio_w32(mm_hil, ODE_HIL_REG_POLE_PAIRS,    4u);
    mmio_w32(mm_hil, ODE_HIL_REG_LOAD_TORQUE,   0u);
    mmio_w32(mm_hil, ODE_HIL_REG_AMB_TEMP,      (uint32_t)ODE_TO_Q8_8(25.0));
    mmio_w32(mm_hil, ODE_HIL_REG_FAULT_MASK,    0u);
    mmio_w32(mm_hil, ODE_HIL_REG_FAULT_I_OFFSET, 0u);
    mmio_w32(mm_hil, ODE_HIL_REG_FAULT_I_GAIN,   (uint32_t)ODE_Q16_16_ONE);
    mmio_w32(mm_hil, ODE_HIL_REG_FAULT_VDC_SCALE,(uint32_t)ODE_Q16_16_ONE);
    mmio_w32(mm_hil, ODE_HIL_REG_FAULT_PARAM_PCT, 0u);

    /* Configure crystal-locked 1.0 us real-time pacer (ODE_HIL_EXT_PACED_RT) + timelapse */
    mmio_w32(mm_hil, ODE_HIL_REG_EXT_FLAGS, (timelapse & ODE_HIL_EXT_TIMELAPSE_MASK) | ODE_HIL_EXT_PACED_RT);
    mmio_w32(mm_hil, ODE_HIL_REG_INIT_OMEGA,   0u);
    mmio_w32(mm_hil, ODE_HIL_REG_INIT_ID_IQ,   0u);
    mmio_w32(mm_hil, ODE_HIL_REG_INIT_THETA_M, 0u);

    /* Execute single RESET_STATE invocation to latch P1 parameters and zero all plant states */
    const uint32_t base_flags = ODE_HIL_CTRL_DEADTIME_EN | ODE_HIL_CTRL_SAT_EN |
                                ODE_HIL_CTRL_THERMAL_EN  | ODE_HIL_CTRL_NOISE_EN;
    mmio_w32(mm_hil, ODE_HIL_REG_CTRL, ODE_HIL_CTRL_RESET_STATE | base_flags);
    ODE_IPC_DSB();
    mmio_w32(mm_hil, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START);
    if (hls_wait_done(mm_hil, 200000u) != 0) {
        fprintf(stderr, "[ERROR] ode_hil_plant RESET_STATE timed out\n");
        return -1;
    }

    /* Switch to RUN mode */
    mmio_w32(mm_hil, ODE_HIL_REG_CTRL, ODE_HIL_CTRL_RUN | base_flags);
    ODE_IPC_DSB();

    if (mm_tb) {
        mmio_w32(mm_tb, ODE_TB_REG_STATUS_CLR, ODE_STAT_FAULT_MASK);
        mmio_w32(mm_tb, ODE_TB_REG_HIST_CTRL,  ODE_HIST_CLR_ALL);
        ODE_IPC_DSB();
    }

    if (start_auto) {
        mmio_w32(mm_hil, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START | ODE_HLS_AP_AUTO_RESTART);
        ODE_IPC_DSB();
    }
    return 0;
}

static int nn_trigger_raw_ewma(volatile uint32_t *mm_nn,
                               float id_a, float iq_a, float ud_v, float uq_v,
                               float omega_rads, float vdc_v, float t_amb_c, float t_cool_c,
                               int reset_state, int derate_en,
                               float *t_mag_out, float *t_wnd_out,
                               float *derate_out, uint32_t *stat_out, uint32_t *lat_cyc_out) {
    if (!mm_nn) return -1;
    if (hls_wait_idle(mm_nn, 50000u) != 0) return -1;

    uint32_t ctrl = ODE_NN_CTRL_ENABLE | ODE_NN_CTRL_HOST_INPUT;
    if (derate_en)   ctrl |= ODE_NN_CTRL_DERATE_EN;
    if (reset_state) ctrl |= ODE_NN_CTRL_RESET_STATE;

    mmio_w32(mm_nn, ODE_NN_REG_CTRL,         ctrl);
    mmio_w32(mm_nn, ODE_NN_REG_T_WARN_MAG,   (uint32_t)ODE_NN_DEFAULT_T_WARN_MAG);
    mmio_w32(mm_nn, ODE_NN_REG_T_CRIT_MAG,   (uint32_t)ODE_NN_DEFAULT_T_CRIT_MAG);
    mmio_w32(mm_nn, ODE_NN_REG_T_WARN_WND,   (uint32_t)ODE_NN_DEFAULT_T_WARN_WND);
    mmio_w32(mm_nn, ODE_NN_REG_T_CRIT_WND,   (uint32_t)ODE_NN_DEFAULT_T_CRIT_WND);
    mmio_w32(mm_nn, ODE_NN_REG_IN_ID,        (uint32_t)ODE_TO_Q16_16(id_a));
    mmio_w32(mm_nn, ODE_NN_REG_IN_IQ,        (uint32_t)ODE_TO_Q16_16(iq_a));
    mmio_w32(mm_nn, ODE_NN_REG_IN_UD,        (uint32_t)ODE_TO_Q16_16(ud_v));
    mmio_w32(mm_nn, ODE_NN_REG_IN_UQ,        (uint32_t)ODE_TO_Q16_16(uq_v));
    mmio_w32(mm_nn, ODE_NN_REG_IN_OMEGA,     (uint32_t)ODE_TO_Q16_16(omega_rads));
    mmio_w32(mm_nn, ODE_NN_REG_IN_VDC,       (uint32_t)ODE_TO_Q16_16(vdc_v));
    mmio_w32(mm_nn, ODE_NN_REG_IN_T_AMB,     (uint32_t)ODE_TO_Q8_8(t_amb_c));
    mmio_w32(mm_nn, ODE_NN_REG_IN_T_COOLANT, (uint32_t)ODE_TO_Q8_8(t_cool_c));
    ODE_IPC_DSB();
    mmio_w32(mm_nn, ODE_HLS_REG_AP_CTRL,     ODE_HLS_AP_START);

    if (hls_wait_done(mm_nn, 100000u) != 0) return -1;

    int32_t  t_mag_q8 = (int32_t)mmio_r32(mm_nn, ODE_NN_REG_T_MAG_EST);
    int32_t  t_wnd_q8 = (int32_t)mmio_r32(mm_nn, ODE_NN_REG_T_WND_EST);
    uint32_t dscale   = mmio_r32(mm_nn, ODE_NN_REG_DERATE_SCALE);
    uint32_t dstat    = mmio_r32(mm_nn, ODE_NN_REG_DERATE_STATUS);
    uint32_t lcyc     = mmio_r32(mm_nn, ODE_NN_REG_LATENCY_CYC);

    if (t_mag_out)   *t_mag_out   = ODE_FROM_Q8_8_F(t_mag_q8);
    if (t_wnd_out)   *t_wnd_out   = ODE_FROM_Q8_8_F(t_wnd_q8);
    if (derate_out)  *derate_out  = ODE_FROM_Q0_16_F(dscale & 0xFFFFu);
    if (stat_out)    *stat_out    = dstat;
    if (lat_cyc_out) *lat_cyc_out = lcyc;
    return 0;
}

static void ipc_init_a53(volatile OdeIpcShm *shm) {
    shm->a53.abi_version    = ODE_IPC_ABI_VERSION;
    shm->a53.shm_size_bytes = (uint32_t)sizeof(OdeIpcShm);
    shm->a53.cmd_ring_cap   = ODE_IPC_CMD_RING_SIZE;
    shm->a53.telem_ring_cap = ODE_IPC_TELEM_RING_SIZE;
    shm->a53.telem_decim    = 20u; /* 20 kHz / 20 = 1 kHz */
    if (shm->r5f.r5f_magic == ODE_IPC_R5F_MAGIC) {
        /* Resync ring indices cleanly if R5F was already running */
        shm->a53.cmd_wr_idx   = shm->r5f.cmd_rd_idx;
        shm->a53.telem_rd_idx = shm->r5f.telem_wr_idx;
    } else {
        shm->a53.cmd_wr_idx   = 0u;
        shm->a53.telem_rd_idx = 0u;
    }
    shm->a53.a53_flags      = ODE_IPC_A53_READY | ODE_IPC_A53_CONFIG_VALID;
    ODE_IPC_DMB();
    shm->a53.magic          = ODE_IPC_MAGIC;
    ODE_IPC_DSB();
}

static void ipc_send_safe_off(volatile OdeIpcShm *shm, uint32_t *seq_io) {
    OdeA53ToR5fCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.seq         = ++(*seq_io);
    cmd.flags       = 0u; /* GATE_EN = 0 */
    cmd.mode        = (uint32_t)ODE_MODE_OFF;
    cmd.bw_curr_hz  = 1000.0f;
    cmd.bw_speed_hz = 15.0f;
    cmd.i_max_a     = 360.0f;
    cmd.v_max_ratio = 0.96f;
    (void)ode_ipc_cmd_push(shm, &cmd);
}

/* ============================================================================
 * NFR-11 DDR / CPU / PL-DMA Interference Stress Workers
 * ============================================================================ */
typedef struct {
    volatile int       stop;
    volatile uint32_t *mm_filters; /* Optional ocean_drive_filters UIO */
    uint64_t           ddr_bytes_copied;
    uint64_t           cpu_iters;
    uint64_t           dma_frames;
    uint64_t           dma_cycles_total;
    int                dma_active;
} StressCtx;

static void *stress_cpu_ddr_thread(void *arg) {
    StressCtx *sc = (StressCtx *)arg;
    const size_t BUF_BYTES = 16u * 1024u * 1024u;
    uint8_t *buf_a = (uint8_t *)malloc(BUF_BYTES);
    uint8_t *buf_b = (uint8_t *)malloc(BUF_BYTES);
    if (!buf_a || !buf_b) {
        free(buf_a);
        free(buf_b);
        return NULL;
    }
    memset(buf_a, 0x5A, BUF_BYTES);
    memset(buf_b, 0xA5, BUF_BYTES);

    float vec_a[1024], vec_b[1024], vec_c[1024];
    for (int i = 0; i < 1024; ++i) {
        vec_a[i] = 1.001f + (float)i * 0.0005f;
        vec_b[i] = 0.997f - (float)i * 0.0003f;
        vec_c[i] = 0.1f;
    }
    volatile float sink = 0.0f;

    while (!sc->stop) {
        memcpy(buf_b, buf_a, BUF_BYTES);
        buf_a[0] = (uint8_t)(buf_b[BUF_BYTES - 1u] ^ 0x3Cu);
        sc->ddr_bytes_copied += (uint64_t)BUF_BYTES;

        /* Vectorizable float FMA workload (compiled to NEON on aarch64 -O2) */
        for (int rep = 0; rep < 32; ++rep) {
            for (int i = 0; i < 1024; ++i) {
                vec_c[i] = vec_c[i] * vec_a[i] + vec_b[i];
            }
            vec_c[0] *= 0.25f;
        }
        sink = vec_c[511];
        sc->cpu_iters++;
    }
    (void)sink;
    free(buf_a);
    free(buf_b);
    return NULL;
}

static void *stress_pl_dma_thread(void *arg) {
    StressCtx *sc = (StressCtx *)arg;
    if (!sc->mm_filters) return NULL;

    CmaBuf src, dst;
    const size_t SRC_SZ = 1280u * 720u * 4u;
    const size_t DST_SZ = 640u  * 360u * 4u;
    if (cma_buf_alloc(&src, SRC_SZ) != 0) {
        return NULL;
    }
    if (cma_buf_alloc(&dst, DST_SZ) != 0) {
        cma_buf_free(&src);
        return NULL;
    }
    memset(src.virt, 0x77, SRC_SZ);
    memset(dst.virt, 0x00, DST_SZ);
    sc->dma_active = 1;

    volatile uint32_t *mm = sc->mm_filters;
    while (!sc->stop) {
        if (hls_wait_idle(mm, 200000u) != 0) {
            sleep_us(200u);
            continue;
        }
        mmio_w32(mm, OD_REG_SRC_ADDR_LO, (uint32_t)(src.phys & 0xFFFFFFFFULL));
        mmio_w32(mm, OD_REG_SRC_ADDR_HI, (uint32_t)(src.phys >> 32));
        mmio_w32(mm, OD_REG_DST_ADDR_LO, (uint32_t)(dst.phys & 0xFFFFFFFFULL));
        mmio_w32(mm, OD_REG_DST_ADDR_HI, (uint32_t)(dst.phys >> 32));
        mmio_w32(mm, OD_REG_SRC_W,       1280u);
        mmio_w32(mm, OD_REG_SRC_H,       720u);
        mmio_w32(mm, OD_REG_SRC_STRIDE,  1280u * 4u);
        mmio_w32(mm, OD_REG_DST_STRIDE,  640u * 4u);
        mmio_w32(mm, OD_REG_MODE,        OD_MODE_DOWNSCALE_4X);
        mmio_w32(mm, OD_REG_SOBEL_CFG,   OD_DEFAULT_SOBEL_CFG);
        mmio_w32(mm, OD_REG_CONV_CFG,    OD_DEFAULT_CONV_CFG);
        mmio_w32(mm, OD_REG_NV_CFG,      OD_DEFAULT_NV_CFG);
        ODE_IPC_DSB();
        mmio_w32(mm, OD_REG_AP_CTRL,     OD_AP_START);

        if (hls_wait_done(mm, 2000000u) == 0) {
            uint32_t cyc = mmio_r32(mm, OD_REG_CYCLE_COUNT);
            sc->dma_frames++;
            sc->dma_cycles_total += (uint64_t)cyc;
        } else {
            sleep_us(500u);
        }
    }

    cma_buf_free(&dst);
    cma_buf_free(&src);
    return NULL;
}

/* ============================================================================
 * Subcommand 1: --probe
 * ============================================================================ */
static int cmd_probe(const char *out_json) {
    OdeHwCtx hw;
    hw_ctx_init(&hw);

    int ok_filt = (uio_open_by_name(ODE_UIO_FILTERS_NAME,  ODE_FPD_FILTERS_SIZE,  &hw.filters) == 0);
    int ok_tb   = (uio_open_by_name(ODE_UIO_TIMEBASE_NAME, ODE_FPD_TIMEBASE_SIZE, &hw.tb)      == 0);
    int ok_hil  = (uio_open_by_name(ODE_UIO_HIL_NAME,      ODE_FPD_HIL_SIZE,      &hw.hil)     == 0);
    int ok_nn   = (uio_open_by_name(ODE_UIO_NN_NAME,       ODE_FPD_NN_SIZE,       &hw.nn)      == 0);
    int ok_ipc  = (uio_open_by_name(ODE_UIO_IPC_NAME,      ODE_FPD_IPC_SIZE,      &hw.ipc)     == 0);

    printf("=== Ocean Drive E Hardware Probe (KV260 5-Aperture Check) ===\n");
    printf("  UIO %-22s: %s (%s)\n", ODE_UIO_FILTERS_NAME,  ok_filt ? "OK" : "MISSING", ok_filt ? hw.filters.dev_path : "-");
    printf("  UIO %-22s: %s (%s)\n", ODE_UIO_TIMEBASE_NAME, ok_tb   ? "OK" : "MISSING", ok_tb   ? hw.tb.dev_path      : "-");
    printf("  UIO %-22s: %s (%s)\n", ODE_UIO_HIL_NAME,      ok_hil  ? "OK" : "MISSING", ok_hil  ? hw.hil.dev_path     : "-");
    printf("  UIO %-22s: %s (%s)\n", ODE_UIO_NN_NAME,       ok_nn   ? "OK" : "MISSING", ok_nn   ? hw.nn.dev_path      : "-");
    printf("  UIO %-22s: %s (%s)\n", ODE_UIO_IPC_NAME,      ok_ipc  ? "OK" : "MISSING", ok_ipc  ? hw.ipc.dev_path     : "-");

    int all_pass = ok_filt && ok_tb && ok_hil && ok_nn && ok_ipc;

    /* 1. Verify ode_timebase64 magic, monotonicity & 142.857 MHz clock rate over 100 ms */
    uint32_t tb_magic = 0u, tb_ver = 0u, tb_clk_reg = 0u, tb_caps = 0u, tb_stat = 0u;
    int tb_magic_ok = 0, tb_mono_ok = 0, tb_freq_ok = 0;
    double tb_meas_mhz = 0.0;
    if (ok_tb) {
        tb_magic   = mmio_r32(hw.tb.mm, ODE_TB_REG_MAGIC);
        tb_ver     = mmio_r32(hw.tb.mm, ODE_TB_REG_VERSION);
        tb_clk_reg = mmio_r32(hw.tb.mm, ODE_TB_REG_CLK_HZ);
        tb_caps    = mmio_r32(hw.tb.mm, ODE_TB_REG_CAPABILITIES);
        tb_stat    = mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS);
        tb_magic_ok = (tb_magic == ODE_TB_MAGIC_VALUE);

        /* Monotonicity burst (1000 consecutive atomic 64-bit reads) */
        tb_mono_ok = 1;
        uint64_t prev = tb_read_time64(hw.tb.mm);
        uint64_t first = prev;
        for (int i = 0; i < 1000; ++i) {
            uint64_t cur = tb_read_time64(hw.tb.mm);
            if (cur < prev) {
                tb_mono_ok = 0;
                break;
            }
            prev = cur;
        }
        if (prev <= first) tb_mono_ok = 0;

        /* 100 ms frequency measurement */
        double   w0 = mono_now_s();
        uint64_t c0 = tb_read_time64(hw.tb.mm);
        sleep_ms(100u);
        uint64_t c1 = tb_read_time64(hw.tb.mm);
        double   w1 = mono_now_s();
        double   dt = w1 - w0;
        if (dt > 0.01 && c1 > c0) {
            tb_meas_mhz = ((double)(c1 - c0) / dt) * 1e-6;
        }
        tb_freq_ok = (fabs(tb_meas_mhz - 142.857143) < 1.5);

        printf("  Timebase magic=0x%08" PRIX32 " (%s) ver=0x%08" PRIX32 " clk_reg=%" PRIu32 " Hz caps=0x%08" PRIX32 " stat=0x%08" PRIX32 "\n",
               tb_magic, tb_magic_ok ? "OK" : "FAIL", tb_ver, tb_clk_reg, tb_caps, tb_stat);
        printf("  Timebase 64-bit monotonic=%s | measured=%.4f MHz (exp 142.8571 MHz -> %s)\n",
               tb_mono_ok ? "OK" : "FAIL", tb_meas_mhz, tb_freq_ok ? "OK" : "FAIL");
        all_pass = all_pass && tb_magic_ok && tb_mono_ok && tb_freq_ok;
    }

    /* 2. Verify ode_nn_temp model hash registers (ARC-06) */
    uint32_t nn_hash_lo = 0u, nn_hash_hi = 0u;
    int nn_hash_ok = 0;
    if (ok_nn) {
        nn_hash_lo = mmio_r32(hw.nn.mm, ODE_NN_REG_MODEL_HASH_LO);
        nn_hash_hi = mmio_r32(hw.nn.mm, ODE_NN_REG_MODEL_HASH_HI);
        if (nn_hash_lo == 0u && nn_hash_hi == 0u) {
            /* Cold bitstream load: trigger 1 non-mutating ctrl=0 pass so HLS outputs hash */
            if (hls_wait_idle(hw.nn.mm, 50000u) == 0) {
                mmio_w32(hw.nn.mm, ODE_NN_REG_CTRL, 0u);
                ODE_IPC_DSB();
                mmio_w32(hw.nn.mm, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START);
                (void)hls_wait_done(hw.nn.mm, 100000u);
                nn_hash_lo = mmio_r32(hw.nn.mm, ODE_NN_REG_MODEL_HASH_LO);
                nn_hash_hi = mmio_r32(hw.nn.mm, ODE_NN_REG_MODEL_HASH_HI);
            }
        }
        nn_hash_ok = (nn_hash_lo == ODE_NN_MODEL_HASH_LO_VAL &&
                      nn_hash_hi == ODE_NN_MODEL_HASH_HI_VAL);
        printf("  NN model hash=0x%08" PRIX32 "_%08" PRIX32 " (exp 0x%08X_%08X -> %s)\n",
               nn_hash_hi, nn_hash_lo, ODE_NN_MODEL_HASH_HI_VAL, ODE_NN_MODEL_HASH_LO_VAL,
               nn_hash_ok ? "OK" : "FAIL");
        all_pass = all_pass && nn_hash_ok;
    }

    /* 3. Verify ode_ipc_bram 32-bit RW test in spare region (non-destructive to live R5F!) */
    int ipc_rw_ok = 0;
    uint32_t r5f_magic = 0u, r5f_state = 0u, r5f_hb = 0u, r5f_isr = 0u;
    if (ok_ipc) {
        volatile OdeIpcShm *shm = (volatile OdeIpcShm *)hw.ipc.mm;
        r5f_magic = shm->r5f.r5f_magic;
        r5f_state = shm->r5f.r5f_state;
        r5f_hb    = shm->r5f.r5f_heartbeat;
        r5f_isr   = shm->r5f.isr_count;

        uint32_t saved[ODE_IPC_SPARE_TEST_WORDS];
        uint32_t base_w = ODE_IPC_SPARE_TEST_OFF >> 2;
        for (uint32_t i = 0u; i < ODE_IPC_SPARE_TEST_WORDS; ++i) {
            saved[i] = hw.ipc.mm[base_w + i];
        }
        ipc_rw_ok = 1;
        for (uint32_t pass = 0u; pass < 2u && ipc_rw_ok; ++pass) {
            for (uint32_t i = 0u; i < ODE_IPC_SPARE_TEST_WORDS; ++i) {
                uint32_t pat = (pass == 0u) ? (0xA5A55A5Au ^ (i * 0x01010101u))
                                            : ~(0xA5A55A5Au ^ (i * 0x01010101u));
                hw.ipc.mm[base_w + i] = pat;
            }
            ODE_IPC_DSB();
            for (uint32_t i = 0u; i < ODE_IPC_SPARE_TEST_WORDS; ++i) {
                uint32_t exp = (pass == 0u) ? (0xA5A55A5Au ^ (i * 0x01010101u))
                                            : ~(0xA5A55A5Au ^ (i * 0x01010101u));
                uint32_t got = hw.ipc.mm[base_w + i];
                if (got != exp) {
                    ipc_rw_ok = 0;
                    break;
                }
            }
        }
        for (uint32_t i = 0u; i < ODE_IPC_SPARE_TEST_WORDS; ++i) {
            hw.ipc.mm[base_w + i] = saved[i];
        }
        ODE_IPC_DSB();
        printf("  IPC BRAM 32-bit RW (spare 0x%04X..0x%04X): %s | R5F magic=0x%08" PRIX32 " (%s) state=%" PRIu32 " hb=%" PRIu32 " isr=%" PRIu32 "\n",
               ODE_IPC_SPARE_TEST_OFF, ODE_IPC_SPARE_TEST_OFF + ODE_IPC_SPARE_TEST_WORDS * 4u - 4u,
               ipc_rw_ok ? "OK" : "FAIL",
               r5f_magic, (r5f_magic == ODE_IPC_R5F_MAGIC) ? "LIVE" : "IDLE/UNLOADED",
               r5f_state, r5f_hb, r5f_isr);
        all_pass = all_pass && ipc_rw_ok;
    }

    /* 4. Check /dev/od_cma ioctl if available */
    int cma_present = (access(OD_CMA_DEV_PATH, F_OK) == 0);
    int cma_ok = 0;
    uint64_t cma_phys = 0ULL;
    if (cma_present) {
        CmaBuf cb;
        if (cma_buf_alloc(&cb, 65536u) == 0) {
            volatile uint32_t *p = (volatile uint32_t *)cb.virt;
            p[0] = 0xCAFEBABEu;
            p[1] = 0x12345678u;
            ODE_IPC_DSB();
            cma_phys = cb.phys;
            cma_ok = (cb.phys != 0ULL && (cb.phys & 0xFFFULL) == 0ULL &&
                      p[0] == 0xCAFEBABEu && p[1] == 0x12345678u);
            cma_buf_free(&cb);
        }
        printf("  CMA %s: %s (phys=0x%" PRIX64 ")\n", OD_CMA_DEV_PATH, cma_ok ? "OK" : "FAIL", cma_phys);
    } else {
        printf("  CMA %s: SKIP (not loaded)\n", OD_CMA_DEV_PATH);
    }

    /* 5. Sample INA260 & AMS if available */
    HwmonPaths hp;
    SysEnvSample env;
    hwmon_discover(&hp);
    hwmon_sample(&hp, &env);
    if (env.ina_valid) {
        printf("  INA260: %.3f W (%.3f V, %.3f A)\n", env.power_w, env.voltage_v, env.current_a);
    }
    if (env.ams_valid) {
        printf("  Xilinx AMS: LPD=%.1f C FPD=%.1f C PL=%.1f C\n", env.temp_lpd_c, env.temp_fpd_c, env.temp_pl_c);
    }

    printf("=== PROBE RESULT: %s ===\n", all_pass ? "PASS" : "FAIL");

    if (out_json) {
        FILE *jf = fopen(out_json, "w");
        if (jf) {
            fprintf(jf,
                    "{\n"
                    "  \"command\": \"probe\",\n"
                    "  \"pass\": %s,\n"
                    "  \"uio\": {\n"
                    "    \"ocean_drive_filters\": {\"ok\": %s, \"dev\": \"%s\"},\n"
                    "    \"ode_timebase\": {\"ok\": %s, \"dev\": \"%s\"},\n"
                    "    \"ode_hil_plant\": {\"ok\": %s, \"dev\": \"%s\"},\n"
                    "    \"ode_nn_temp\": {\"ok\": %s, \"dev\": \"%s\"},\n"
                    "    \"ode_ipc_bram\": {\"ok\": %s, \"dev\": \"%s\"}\n"
                    "  },\n"
                    "  \"timebase\": {\n"
                    "    \"magic\": \"0x%08" PRIX32 "\",\n"
                    "    \"magic_ok\": %s,\n"
                    "    \"version\": \"0x%08" PRIX32 "\",\n"
                    "    \"clk_hz_reg\": %" PRIu32 ",\n"
                    "    \"monotonic_ok\": %s,\n"
                    "    \"measured_mhz\": %.6f,\n"
                    "    \"freq_ok\": %s\n"
                    "  },\n"
                    "  \"nn_temp\": {\n"
                    "    \"model_hash_hi\": \"0x%08" PRIX32 "\",\n"
                    "    \"model_hash_lo\": \"0x%08" PRIX32 "\",\n"
                    "    \"model_hash_ok\": %s\n"
                    "  },\n"
                    "  \"ipc_bram\": {\n"
                    "    \"spare_rw_ok\": %s,\n"
                    "    \"r5f_magic\": \"0x%08" PRIX32 "\",\n"
                    "    \"r5f_live\": %s,\n"
                    "    \"r5f_state\": %" PRIu32 ",\n"
                    "    \"r5f_heartbeat\": %" PRIu32 ",\n"
                    "    \"r5f_isr_count\": %" PRIu32 "\n"
                    "  },\n"
                    "  \"cma\": {\"present\": %s, \"ok\": %s, \"phys_hex\": \"0x%" PRIX64 "\"},\n"
                    "  \"ina260\": {\"valid\": %s, \"power_w\": %.4f, \"voltage_v\": %.4f, \"current_a\": %.4f},\n"
                    "  \"ams\": {\"valid\": %s, \"temp_lpd_c\": %.2f, \"temp_fpd_c\": %.2f, \"temp_pl_c\": %.2f}\n"
                    "}\n",
                    all_pass ? "true" : "false",
                    ok_filt ? "true" : "false", ok_filt ? hw.filters.dev_path : "",
                    ok_tb   ? "true" : "false", ok_tb   ? hw.tb.dev_path      : "",
                    ok_hil  ? "true" : "false", ok_hil  ? hw.hil.dev_path     : "",
                    ok_nn   ? "true" : "false", ok_nn   ? hw.nn.dev_path      : "",
                    ok_ipc  ? "true" : "false", ok_ipc  ? hw.ipc.dev_path     : "",
                    tb_magic, tb_magic_ok ? "true" : "false", tb_ver, tb_clk_reg,
                    tb_mono_ok ? "true" : "false", tb_meas_mhz, tb_freq_ok ? "true" : "false",
                    nn_hash_hi, nn_hash_lo, nn_hash_ok ? "true" : "false",
                    ipc_rw_ok ? "true" : "false", r5f_magic,
                    (r5f_magic == ODE_IPC_R5F_MAGIC) ? "true" : "false", r5f_state, r5f_hb, r5f_isr,
                    cma_present ? "true" : "false", cma_ok ? "true" : "false", cma_phys,
                    env.ina_valid ? "true" : "false", env.power_w, env.voltage_v, env.current_a,
                    env.ams_valid ? "true" : "false", env.temp_lpd_c, env.temp_fpd_c, env.temp_pl_c);
            fclose(jf);
        }
    }

    hw_ctx_close(&hw);
    return all_pass ? 0 : 1;
}

/* ============================================================================
 * Subcommand 2: --nn-verify <csv_path> [--out-json <path>]
 * ============================================================================ */
typedef struct {
    int     vec_id;
    int     profile_id;
    double  t_therm_s;
    int16_t x_q10[16];
    int32_t exp_t_mag_q8_8;
    int32_t exp_t_wnd_q8_8;
    int16_t exp_t_mag_q8_7;
    int16_t exp_t_wnd_q8_7;
    double  true_t_mag_c;
    double  true_t_wnd_c;
} NnGoldenVec;

static inline uint32_t pack_feat_pair(int16_t lo, int16_t hi) {
    return ((uint32_t)(uint16_t)lo) | (((uint32_t)(uint16_t)hi) << 16);
}

static int parse_nn_csv_row(char *line, NnGoldenVec *v) {
    char *toks[26];
    int n = 0;
    char *p = line;
    while (n < 26) {
        toks[n++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = '\0';
        p = comma + 1;
    }
    if (n < 25) return -1;
    v->vec_id     = (int)strtol(toks[0], NULL, 10);
    v->profile_id = (int)strtol(toks[1], NULL, 10);
    v->t_therm_s  = strtod(toks[2], NULL);
    for (int i = 0; i < 16; ++i) {
        v->x_q10[i] = (int16_t)strtol(toks[3 + i], NULL, 10);
    }
    v->exp_t_mag_q8_8 = (int32_t)strtol(toks[19], NULL, 10);
    v->exp_t_wnd_q8_8 = (int32_t)strtol(toks[20], NULL, 10);
    v->exp_t_mag_q8_7 = (int16_t)strtol(toks[21], NULL, 10);
    v->exp_t_wnd_q8_7 = (int16_t)strtol(toks[22], NULL, 10);
    v->true_t_mag_c   = strtod(toks[23], NULL);
    v->true_t_wnd_c   = strtod(toks[24], NULL);
    return 0;
}

static int run_nn_direct_vec(volatile uint32_t *mm_nn, const int16_t x_q10[16],
                             uint32_t ctrl,
                             int32_t t_warn_mag, int32_t t_crit_mag,
                             int32_t t_warn_wnd, int32_t t_crit_wnd,
                             int32_t *t_mag_q8_out, int32_t *t_wnd_q8_out,
                             uint32_t *scale_out, uint32_t *stat_out,
                             uint32_t *lat_cyc_out, uint32_t *lat_max_out, uint32_t *infer_cnt_out) {
    if (hls_wait_idle(mm_nn, 50000u) != 0) return -1;

    mmio_w32(mm_nn, ODE_NN_REG_CTRL,       ctrl);
    mmio_w32(mm_nn, ODE_NN_REG_T_WARN_MAG, (uint32_t)t_warn_mag);
    mmio_w32(mm_nn, ODE_NN_REG_T_CRIT_MAG, (uint32_t)t_crit_mag);
    mmio_w32(mm_nn, ODE_NN_REG_T_WARN_WND, (uint32_t)t_warn_wnd);
    mmio_w32(mm_nn, ODE_NN_REG_T_CRIT_WND, (uint32_t)t_crit_wnd);
    for (uint32_t i = 0u; i < 8u; ++i) {
        mmio_w32(mm_nn, ODE_NN_REG_FEAT_PAIR0 + i * 8u,
                 pack_feat_pair(x_q10[2u * i], x_q10[2u * i + 1u]));
    }
    ODE_IPC_DSB();
    mmio_w32(mm_nn, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START);

    if (hls_wait_done(mm_nn, 100000u) != 0) return -1;

    *t_mag_q8_out  = (int32_t)mmio_r32(mm_nn, ODE_NN_REG_T_MAG_EST);
    *t_wnd_q8_out  = (int32_t)mmio_r32(mm_nn, ODE_NN_REG_T_WND_EST);
    *scale_out     = mmio_r32(mm_nn, ODE_NN_REG_DERATE_SCALE);
    *stat_out      = mmio_r32(mm_nn, ODE_NN_REG_DERATE_STATUS);
    *lat_cyc_out   = mmio_r32(mm_nn, ODE_NN_REG_LATENCY_CYC);
    *lat_max_out   = mmio_r32(mm_nn, ODE_NN_REG_LATENCY_MAX);
    *infer_cnt_out = mmio_r32(mm_nn, ODE_NN_REG_INFER_COUNT);
    return 0;
}

static int cmd_nn_verify(const char *csv_path, const char *out_json) {
    OdeHwCtx hw;
    hw_ctx_init(&hw);
    if (uio_open_by_name(ODE_UIO_NN_NAME, ODE_FPD_NN_SIZE, &hw.nn) != 0) {
        fprintf(stderr, "[ERROR] Failed to open UIO '%s'\n", ODE_UIO_NN_NAME);
        return 1;
    }

    FILE *fp = fopen(csv_path, "r");
    if (!fp) {
        fprintf(stderr, "[ERROR] Cannot open CSV '%s': %s\n", csv_path, strerror(errno));
        hw_ctx_close(&hw);
        return 1;
    }

    /* Reset NN state & counters, read ARC-06 model hash */
    mmio_w32(hw.nn.mm, ODE_NN_REG_CTRL, ODE_NN_CTRL_RESET_STATE);
    ODE_IPC_DSB();
    mmio_w32(hw.nn.mm, ODE_HLS_REG_AP_CTRL, ODE_HLS_AP_START);
    if (hls_wait_done(hw.nn.mm, 100000u) != 0) {
        fprintf(stderr, "[ERROR] ode_nn_temp reset timed out\n");
        fclose(fp);
        hw_ctx_close(&hw);
        return 1;
    }
    uint32_t hash_lo = mmio_r32(hw.nn.mm, ODE_NN_REG_MODEL_HASH_LO);
    uint32_t hash_hi = mmio_r32(hw.nn.mm, ODE_NN_REG_MODEL_HASH_HI);
    int hash_ok = (hash_lo == ODE_NN_MODEL_HASH_LO_VAL && hash_hi == ODE_NN_MODEL_HASH_HI_VAL);

    printf("=== Ocean Drive E Live Silicon NN-06 / NN-08 Verification ===\n");
    printf("  CSV          : %s\n", csv_path);
    printf("  Model Hash   : 0x%08" PRIX32 "_%08" PRIX32 " (%s)\n", hash_hi, hash_lo, hash_ok ? "OK" : "MISMATCH");

    char line[1024];
    if (!fgets(line, sizeof(line), fp)) {
        fprintf(stderr, "[ERROR] Empty CSV file\n");
        fclose(fp);
        hw_ctx_close(&hw);
        return 1;
    }

    uint32_t total_vecs = 0u, exact_vecs = 0u, mismatches = 0u;
    uint32_t lat_min = 0xFFFFFFFFu, lat_max_sw = 0u, lat_max_hw = 0u, infer_cnt = 0u;
    uint64_t lat_sum = 0ULL;
    double   sum_err_mag = 0.0, max_err_mag = 0.0;
    double   sum_err_wnd = 0.0, max_err_wnd = 0.0;

    NnGoldenVec ref_hot_vec;
    int         has_hot_vec = 0;
    memset(&ref_hot_vec, 0, sizeof(ref_hot_vec));

    const uint32_t ctrl_direct = ODE_NN_CTRL_ENABLE | ODE_NN_CTRL_DERATE_EN | ODE_NN_CTRL_FEAT_DIRECT;

    while (fgets(line, sizeof(line), fp)) {
        if (line[0] == '\n' || line[0] == '\r' || line[0] == '\0') continue;
        NnGoldenVec gv;
        if (parse_nn_csv_row(line, &gv) != 0) continue;

        int32_t  t_mag_q8 = 0, t_wnd_q8 = 0;
        uint32_t dscale = 0u, dstat = 0u, lcyc = 0u, lmax = 0u, icnt = 0u;
        if (run_nn_direct_vec(hw.nn.mm, gv.x_q10, ctrl_direct,
                              ODE_NN_DEFAULT_T_WARN_MAG, ODE_NN_DEFAULT_T_CRIT_MAG,
                              ODE_NN_DEFAULT_T_WARN_WND, ODE_NN_DEFAULT_T_CRIT_WND,
                              &t_mag_q8, &t_wnd_q8, &dscale, &dstat, &lcyc, &lmax, &icnt) != 0) {
            fprintf(stderr, "[ERROR] ode_nn_temp timed out on vec_id=%d\n", gv.vec_id);
            fclose(fp);
            hw_ctx_close(&hw);
            return 1;
        }

        total_vecs++;
        if (lcyc < lat_min)    lat_min    = lcyc;
        if (lcyc > lat_max_sw) lat_max_sw = lcyc;
        lat_sum   += (uint64_t)lcyc;
        lat_max_hw = lmax;
        infer_cnt  = icnt;

        if (!has_hot_vec || gv.exp_t_mag_q8_8 > ref_hot_vec.exp_t_mag_q8_8) {
            ref_hot_vec = gv;
            has_hot_vec = 1;
        }

        int32_t m7 = t_mag_q8 >> 1;
        int32_t w7 = t_wnd_q8 >> 1;
        int16_t t_mag_q7 = (int16_t)(m7 > 32767 ? 32767 : (m7 < -32768 ? -32768 : m7));
        int16_t t_wnd_q7 = (int16_t)(w7 > 32767 ? 32767 : (w7 < -32768 ? -32768 : w7));
        int exact = (t_mag_q8 == gv.exp_t_mag_q8_8) &&
                    (t_wnd_q8 == gv.exp_t_wnd_q8_8) &&
                    (t_mag_q7 == gv.exp_t_mag_q8_7) &&
                    (t_wnd_q7 == gv.exp_t_wnd_q8_7);
        if (exact) {
            exact_vecs++;
        } else {
            if (mismatches < 10u) {
                fprintf(stderr, "  [MISMATCH] vec=%d: mag_q8=%" PRId32 "(exp %" PRId32 ") wnd_q8=%" PRId32 "(exp %" PRId32 ")\n",
                        gv.vec_id, t_mag_q8, gv.exp_t_mag_q8_8, t_wnd_q8, gv.exp_t_wnd_q8_8);
            }
            mismatches++;
        }

        double em = fabs(ODE_FROM_Q8_8(t_mag_q8) - gv.true_t_mag_c);
        double ew = fabs(ODE_FROM_Q8_8(t_wnd_q8) - gv.true_t_wnd_c);
        sum_err_mag += em;
        sum_err_wnd += ew;
        if (em > max_err_mag) max_err_mag = em;
        if (ew > max_err_wnd) max_err_wnd = ew;
    }
    fclose(fp);

    double lat_avg_cyc = (total_vecs > 0u) ? ((double)lat_sum / (double)total_vecs) : 0.0;
    double mae_mag     = (total_vecs > 0u) ? (sum_err_mag / (double)total_vecs) : 0.0;
    double mae_wnd     = (total_vecs > 0u) ? (sum_err_wnd / (double)total_vecs) : 0.0;
    int    nn06_ok     = (total_vecs > 0u && mismatches == 0u && infer_cnt == total_vecs);
    int    nn05_ok     = (lat_max_hw > 0u && lat_max_hw <= ODE_HIL_DEFAULT_STEP_CYCLES);

    printf("  NN-06 0-LSB  : %" PRIu32 " / %" PRIu32 " exact (mismatches=%" PRIu32 ", infer_count=%" PRIu32 ") -> %s\n",
           exact_vecs, total_vecs, mismatches, infer_cnt, nn06_ok ? "PASS" : "FAIL");
    printf("  Accuracy     : T_mag MAE=%.4f K (max %.4f K) | T_wnd MAE=%.4f K (max %.4f K)\n",
           mae_mag, max_err_mag, mae_wnd, max_err_wnd);
    printf("  NN-05 Latency: min=%" PRIu32 " cyc (%.3f us) avg=%.1f cyc (%.3f us) max_hw=%" PRIu32 " cyc (%.3f us) -> %s\n",
           (total_vecs > 0u) ? lat_min : 0u, ODE_CYCLES_TO_US_F((total_vecs > 0u) ? lat_min : 0u),
           lat_avg_cyc, ODE_CYCLES_TO_US_F(lat_avg_cyc),
           lat_max_hw, ODE_CYCLES_TO_US_F(lat_max_hw),
           nn05_ok ? "PASS" : "FAIL");

    /* NN-08 Hardware Linear Thermal Derating Audit at 130, 140, 150, 160, 170 C
     * Uses programmable T_warn_mag/T_crit_mag (20 C span) relative to hot golden vector T0
     * with T_warn_wnd/T_crit_wnd raised to 400/420 C (within ap_int<18> Q8.8) so magnet channel dominates. */
    struct {
        double   t_eq_c;
        uint32_t exp_scale;
        int      tol_lsb;
        int      exp_warn;
        int      exp_crit;
        int      exp_der;
        uint32_t got_scale;
        uint32_t got_stat;
        int      ok;
    } der_pts[5] = {
        { 130.0, 65535u, 0, 0, 0, 0, 0u, 0u, 0 },
        { 140.0, 65535u, 0, 1, 0, 0, 0u, 0u, 0 },
        { 150.0, 39321u, 1, 1, 0, 1, 0u, 0u, 0 },
        { 160.0, 13107u, 0, 1, 1, 1, 0u, 0u, 0 },
        { 170.0, 13107u, 0, 1, 1, 1, 0u, 0u, 0 }
    };

    int nn08_ok = has_hot_vec ? 1 : 0;
    printf("  NN-08 Derating Curve (20 C span on silicon, ref vec=%d T0=%.2f C):\n",
           ref_hot_vec.vec_id, ODE_FROM_Q8_8(ref_hot_vec.exp_t_mag_q8_8));

    if (has_hot_vec) {
        int32_t t0_q8 = ref_hot_vec.exp_t_mag_q8_8;
        int32_t tw_w  = ODE_TO_Q8_8(400.0);
        int32_t tc_w  = ODE_TO_Q8_8(420.0);
        for (int i = 0; i < 5; ++i) {
            int32_t  delta_q8 = ODE_TO_Q8_8(der_pts[i].t_eq_c - 140.0);
            int32_t  tw_m     = t0_q8 - delta_q8;
            int32_t  tc_m     = tw_m + ODE_TO_Q8_8(20.0);
            int32_t  tm_q8 = 0, twnd_q8 = 0;
            uint32_t sc = 0u, st = 0u, lc = 0u, lm = 0u, ic = 0u;
            if (run_nn_direct_vec(hw.nn.mm, ref_hot_vec.x_q10, ctrl_direct,
                                  tw_m, tc_m, tw_w, tc_w,
                                  &tm_q8, &twnd_q8, &sc, &st, &lc, &lm, &ic) != 0) {
                nn08_ok = 0;
                break;
            }
            der_pts[i].got_scale = sc & 0xFFFFu;
            der_pts[i].got_stat  = st;
            int diff = abs((int)der_pts[i].got_scale - (int)der_pts[i].exp_scale);
            int gw = ((st & ODE_NN_STAT_MAG_WARN) != 0u);
            int gc = ((st & ODE_NN_STAT_MAG_CRIT) != 0u);
            int gd = ((st & ODE_NN_STAT_DERATING) != 0u);
            der_pts[i].ok = (diff <= der_pts[i].tol_lsb) &&
                            (gw == der_pts[i].exp_warn) &&
                            (gc == der_pts[i].exp_crit) &&
                            (gd == der_pts[i].exp_der);
            if (!der_pts[i].ok) nn08_ok = 0;
            printf("    T_eq=%5.1f C -> scale=%5" PRIu32 " (%.4f, exp %5" PRIu32 ") warn=%d crit=%d derate=%d [%s]\n",
                   der_pts[i].t_eq_c, der_pts[i].got_scale,
                   (double)der_pts[i].got_scale / 65536.0, der_pts[i].exp_scale,
                   gw, gc, gd, der_pts[i].ok ? "PASS" : "FAIL");
        }

        /* Also verify derate_en = 0 keeps scale=65535 at 170 C while asserting MAG_CRIT */
        int32_t  tw_m170 = t0_q8 - ODE_TO_Q8_8(30.0);
        int32_t  tc_m170 = tw_m170 + ODE_TO_Q8_8(20.0);
        int32_t  tm_q8 = 0, twnd_q8 = 0;
        uint32_t sc = 0u, st = 0u, lc = 0u, lm = 0u, ic = 0u;
        if (run_nn_direct_vec(hw.nn.mm, ref_hot_vec.x_q10,
                              ODE_NN_CTRL_ENABLE | ODE_NN_CTRL_FEAT_DIRECT,
                              tw_m170, tc_m170, tw_w, tc_w,
                              &tm_q8, &twnd_q8, &sc, &st, &lc, &lm, &ic) != 0 ||
            (sc & 0xFFFFu) != ODE_NN_DERATE_FULL_Q0_16 ||
            (st & ODE_NN_STAT_DERATING) != 0u ||
            (st & ODE_NN_STAT_MAG_CRIT) == 0u) {
            fprintf(stderr, "  [FAIL] NN-08 derate_en=0 override check failed (scale=%" PRIu32 " stat=0x%" PRIX32 ")\n", sc, st);
            nn08_ok = 0;
        }

        /* Restore default thresholds */
        mmio_w32(hw.nn.mm, ODE_NN_REG_T_WARN_MAG, (uint32_t)ODE_NN_DEFAULT_T_WARN_MAG);
        mmio_w32(hw.nn.mm, ODE_NN_REG_T_CRIT_MAG, (uint32_t)ODE_NN_DEFAULT_T_CRIT_MAG);
        mmio_w32(hw.nn.mm, ODE_NN_REG_T_WARN_WND, (uint32_t)ODE_NN_DEFAULT_T_WARN_WND);
        mmio_w32(hw.nn.mm, ODE_NN_REG_T_CRIT_WND, (uint32_t)ODE_NN_DEFAULT_T_CRIT_WND);
    }

    int all_pass = hash_ok && nn06_ok && nn05_ok && nn08_ok;
    printf("=== NN-VERIFY RESULT: %s ===\n", all_pass ? "PASS" : "FAIL");

    if (out_json) {
        FILE *jf = fopen(out_json, "w");
        if (jf) {
            fprintf(jf,
                    "{\n"
                    "  \"command\": \"nn-verify\",\n"
                    "  \"pass\": %s,\n"
                    "  \"csv_path\": \"%s\",\n"
                    "  \"model_hash_hi\": \"0x%08" PRIX32 "\",\n"
                    "  \"model_hash_lo\": \"0x%08" PRIX32 "\",\n"
                    "  \"model_hash_ok\": %s,\n"
                    "  \"vectors_total\": %" PRIu32 ",\n"
                    "  \"vectors_exact_0lsb\": %" PRIu32 ",\n"
                    "  \"mismatches\": %" PRIu32 ",\n"
                    "  \"infer_count\": %" PRIu32 ",\n"
                    "  \"nn06_pass\": %s,\n"
                    "  \"nn05_pass\": %s,\n"
                    "  \"nn08_pass\": %s,\n"
                    "  \"mae_t_mag_k\": %.6f,\n"
                    "  \"max_err_t_mag_k\": %.6f,\n"
                    "  \"mae_t_wnd_k\": %.6f,\n"
                    "  \"max_err_t_wnd_k\": %.6f,\n"
                    "  \"latency_min_cyc\": %" PRIu32 ",\n"
                    "  \"latency_avg_cyc\": %.3f,\n"
                    "  \"latency_max_sw_cyc\": %" PRIu32 ",\n"
                    "  \"latency_max_hw_cyc\": %" PRIu32 ",\n"
                    "  \"latency_max_hw_us\": %.4f,\n"
                    "  \"derating_points\": [\n",
                    all_pass ? "true" : "false", csv_path,
                    hash_hi, hash_lo, hash_ok ? "true" : "false",
                    total_vecs, exact_vecs, mismatches, infer_cnt,
                    nn06_ok ? "true" : "false", nn05_ok ? "true" : "false", nn08_ok ? "true" : "false",
                    mae_mag, max_err_mag, mae_wnd, max_err_wnd,
                    (total_vecs > 0u) ? lat_min : 0u, lat_avg_cyc,
                    lat_max_sw, lat_max_hw, ODE_CYCLES_TO_US_F(lat_max_hw));
            for (int i = 0; i < 5; ++i) {
                fprintf(jf,
                        "    {\"t_eq_c\": %.1f, \"scale_q0_16\": %" PRIu32 ", \"scale_f\": %.5f, \"exp_q0_16\": %" PRIu32 ", \"status\": \"0x%04" PRIX32 "\", \"ok\": %s}%s\n",
                        der_pts[i].t_eq_c, der_pts[i].got_scale,
                        (double)der_pts[i].got_scale / 65536.0, der_pts[i].exp_scale,
                        der_pts[i].got_stat, der_pts[i].ok ? "true" : "false",
                        (i < 4) ? "," : "");
            }
            fprintf(jf, "  ]\n}\n");
            fclose(jf);
        }
    }

    hw_ctx_close(&hw);
    return all_pass ? 0 : 1;
}

/* ============================================================================
 * Subcommand 3: --closed-loop <seconds> [--stress] [--out-dir <dir>]
 * ============================================================================ */
static void write_hist_json(FILE *jf, const HistSnap *h, int trailing_comma) {
    fprintf(jf,
            "    \"%s\": {\n"
            "      \"total\": %" PRIu32 ",\n"
            "      \"min_cyc\": %" PRIu32 ", \"min_us\": %.4f,\n"
            "      \"p50_cyc\": %" PRIu32 ", \"p50_us\": %.4f,\n"
            "      \"p99_cyc\": %" PRIu32 ", \"p99_us\": %.4f,\n"
            "      \"p999_cyc\": %" PRIu32 ", \"p999_us\": %.4f,\n"
            "      \"max_cyc\": %" PRIu32 ", \"max_us\": %.4f,\n"
            "      \"deadline_cyc\": %" PRIu32 ", \"deadline_us\": %.4f,\n"
            "      \"overflow\": %" PRIu32 ",\n"
            "      \"misses\": %" PRIu32 ",\n"
            "      \"bins\": [",
            hist_name(h->hist_id),
            h->total,
            h->min_cyc,  ODE_CYCLES_TO_US_F(h->min_cyc),
            h->p50_cyc,  ODE_CYCLES_TO_US_F(h->p50_cyc),
            h->p99_cyc,  ODE_CYCLES_TO_US_F(h->p99_cyc),
            h->p999_cyc, ODE_CYCLES_TO_US_F(h->p999_cyc),
            h->max_cyc,  ODE_CYCLES_TO_US_F(h->max_cyc),
            h->deadline, ODE_CYCLES_TO_US_F(h->deadline),
            h->overflow, h->misses);
    for (uint32_t b = 0u; b < ODE_HIST_NUM_BINS; ++b) {
        fprintf(jf, "%" PRIu32 "%s", h->bins[b], (b + 1u < ODE_HIST_NUM_BINS) ? "," : "");
    }
    fprintf(jf, "]\n    }%s\n", trailing_comma ? "," : "");
}

static int cmd_closed_loop(double duration_s, int enable_stress, const char *out_dir,
                           uint32_t timelapse, const char *out_json) {
    if (duration_s < 0.5) duration_s = 0.5;
    OdeHwCtx hw;
    hw_ctx_init(&hw);

    if (uio_open_by_name(ODE_UIO_TIMEBASE_NAME, ODE_FPD_TIMEBASE_SIZE, &hw.tb) != 0 ||
        uio_open_by_name(ODE_UIO_HIL_NAME,      ODE_FPD_HIL_SIZE,      &hw.hil) != 0 ||
        uio_open_by_name(ODE_UIO_NN_NAME,       ODE_FPD_NN_SIZE,       &hw.nn) != 0 ||
        uio_open_by_name(ODE_UIO_IPC_NAME,      ODE_FPD_IPC_SIZE,      &hw.ipc) != 0) {
        fprintf(stderr, "[ERROR] Failed to open required UIO apertures (tb/hil/nn/ipc)\n");
        hw_ctx_close(&hw);
        return 1;
    }
    if (enable_stress) {
        (void)uio_open_by_name(ODE_UIO_FILTERS_NAME, ODE_FPD_FILTERS_SIZE, &hw.filters);
    }

    if (mmio_r32(hw.tb.mm, ODE_TB_REG_MAGIC) != ODE_TB_MAGIC_VALUE) {
        fprintf(stderr, "[ERROR] ode_timebase64 magic mismatch\n");
        hw_ctx_close(&hw);
        return 1;
    }

    volatile OdeIpcShm *shm = (volatile OdeIpcShm *)hw.ipc.mm;
    if (shm->r5f.r5f_magic != ODE_IPC_R5F_MAGIC) {
        fprintf(stderr, "[ERROR] Cortex-R5F_0 firmware not live (r5f_magic=0x%08" PRIX32 ", exp 0x%08X).\n"
                        "        Load ode_r5f_foc.elf via /sys/class/remoteproc/remoteproc0 first!\n",
                shm->r5f.r5f_magic, ODE_IPC_R5F_MAGIC);
        hw_ctx_close(&hw);
        return 1;
    }

    if (out_dir && out_dir[0] != '\0') {
        if (ensure_dir(out_dir) != 0) {
            fprintf(stderr, "[ERROR] Cannot create out-dir '%s': %s\n", out_dir, strerror(errno));
            hw_ctx_close(&hw);
            return 1;
        }
    }

    ipc_init_a53(shm);
    if (hil_reset_and_start_p1(hw.hil.mm, hw.tb.mm, timelapse, 1) != 0) {
        hw_ctx_close(&hw);
        return 1;
    }

    /* Reset NN EWMA cleanly before closed-loop acquisition */
    (void)nn_trigger_raw_ewma(hw.nn.mm, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 400.0f, 25.0f, 40.0f,
                              1, 1, NULL, NULL, NULL, NULL, NULL);

    /* Verify R5F heartbeat is actively incrementing under 20 kHz PL PWM IRQ */
    uint32_t hb0 = shm->r5f.r5f_heartbeat;
    uint32_t isr0 = shm->r5f.isr_count;
    int r5f_hb_ok = 0;
    for (int wait = 0; wait < 25; ++wait) {
        sleep_ms(10u);
        if (shm->r5f.r5f_heartbeat != hb0 && shm->r5f.isr_count > isr0 + 50u) {
            r5f_hb_ok = 1;
            break;
        }
    }
    if (!r5f_hb_ok) {
        fprintf(stderr, "[ERROR] Cortex-R5F_0 heartbeat did not advance after starting ode_hil_plant!\n"
                        "        hb=%" PRIu32 " isr_count=%" PRIu32 " tb_status=0x%08" PRIX32 "\n",
                shm->r5f.r5f_heartbeat, shm->r5f.isr_count, mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS));
        (void)hil_stop(hw.hil.mm);
        hw_ctx_close(&hw);
        return 1;
    }

    /* Send initial RUN torque command so gates enable before resetting measurement histograms */
    uint32_t cmd_seq = 0u;
    {
        OdeA53ToR5fCmd cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.seq           = ++cmd_seq;
        cmd.flags         = ODE_CMD_FLAG_GATE_EN | ODE_CMD_FLAG_DECOUPLING | ODE_CMD_FLAG_DEADTIME_COMP |
                            ODE_CMD_FLAG_MTPA | ODE_CMD_FLAG_FIELD_WEAKEN | ODE_CMD_FLAG_THERMAL_DERATE |
                            ODE_CMD_FLAG_FAULT_RESET;
        cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
        cmd.torque_ref_nm = 80.0f;
        cmd.omega_ref_rads = 200.0f;
        cmd.bw_curr_hz    = 1000.0f;
        cmd.bw_speed_hz   = 15.0f;
        cmd.deadtime_us   = 1.0f;
        cmd.i_max_a       = 360.0f;
        cmd.v_max_ratio   = 0.96f;
        (void)ode_ipc_cmd_push(shm, &cmd);
    }
    sleep_ms(20u);

    /* Clear histograms & latched fault counters for clean measurement epoch */
    mmio_w32(hw.tb.mm, ODE_TB_REG_STATUS_CLR, ODE_STAT_FAULT_MASK);
    mmio_w32(hw.tb.mm, ODE_TB_REG_HIST_CTRL,  ODE_HIST_CLR_ALL);
    ODE_IPC_DSB();

    uint32_t wdog_trips_start = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_TRIPS);
    uint32_t wdog_feeds_start = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_FEEDS);
    uint32_t telem_drop_start = shm->r5f.telem_dropped;

    /* Start optional NFR-11 interference stress threads */
    StressCtx stress;
    memset(&stress, 0, sizeof(stress));
    stress.mm_filters = hw.filters.mm;
    pthread_t th_cpu, th_dma;
    int th_cpu_ok = 0, th_dma_ok = 0;
    if (enable_stress) {
        if (pthread_create(&th_cpu, NULL, stress_cpu_ddr_thread, &stress) == 0) th_cpu_ok = 1;
        if (hw.filters.mm && pthread_create(&th_dma, NULL, stress_pl_dma_thread, &stress) == 0) th_dma_ok = 1;
    }

    FILE *csv_fp = NULL;
    char csv_path[512] = {0};
    if (out_dir && out_dir[0] != '\0') {
        snprintf(csv_path, sizeof(csv_path), "%.440s/closed_loop_10hz.csv", out_dir);
        csv_fp = fopen(csv_path, "w");
        if (csv_fp) {
            fprintf(csv_fp,
                    "t_s,pl_ts_cyc,phase,r5f_hb,r5f_isr,id_a,iq_a,ud_v,uq_v,vdc_v,te_est_nm,omega_est_rads,"
                    "true_id_a,true_iq_a,true_te_nm,true_omega_rads,true_t_mag_c,true_t_wnd_c,true_loss_w,"
                    "p_dc_1s_w,p_resid_1s_w,nn_t_mag_c,nn_t_wnd_c,nn_derate_scale,nn_lat_cyc,"
                    "tb_status,ina_power_w,ina_volt_v,ina_curr_a,ams_lpd_c,ams_fpd_c,ams_pl_c\n");
        }
    }

    HwmonPaths hp;
    hwmon_discover(&hp);

    printf("=== Ocean Drive E Closed-Loop 5-Engine Silicon Run ===\n");
    printf("  Duration  : %.1f s | Stress=%s (CPU/DDR=%d PL-DMA=%d) | Timelapse=%" PRIu32 "x\n",
           duration_s, enable_stress ? "ON" : "OFF", th_cpu_ok, th_dma_ok, timelapse);

    double t_start = mono_now_s();
    double t_next_10hz = t_start;
    double ina_pwr_sum = 0.0, ina_pwr_max = 0.0, ina_pwr_min = 1e9;
    uint32_t ina_cnt = 0u;
    double ams_pl_max = -1e9;
    uint64_t total_telem_samples = 0ULL;
    OdeR5fToA53Sample last_s;
    memset(&last_s, 0, sizeof(last_s));
    last_s.vdc_v = 400.0f;

    float nn_t_mag = 25.0f, nn_t_wnd = 25.0f, nn_derate = 1.0f;
    uint32_t nn_stat = 0u, nn_lat_cyc = 0u, nn_lat_max_run = 0u, nn_runs = 0u;
    double p_dc_1s_last = 0.0, p_resid_1s_last = 0.0;

    while (!g_stop_requested) {
        double now = mono_now_s();
        double elapsed = now - t_start;
        if (elapsed >= duration_s) break;

        /* Drain 1 kHz R5F telemetry ring every 10 ms to prevent ring overflow */
        OdeR5fToA53Sample tmp;
        int burst = 0;
        while (burst < 128 && ode_ipc_telem_pop(shm, &tmp)) {
            last_s = tmp;
            total_telem_samples++;
            burst++;
        }

        if (now >= t_next_10hz) {
            t_next_10hz += 0.1;
            if (t_next_10hz < now) t_next_10hz = now + 0.1;

            /* Deterministic cyclic multi-regime EV drive profile */
            double cyc_len = (duration_s < 30.0) ? duration_s : 30.0;
            double frac = fmod(elapsed, cyc_len) / cyc_len;
            int phase = 0;
            float t_load_nm = 35.0f;
            OdeA53ToR5fCmd cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.seq         = ++cmd_seq;
            cmd.flags       = ODE_CMD_FLAG_GATE_EN | ODE_CMD_FLAG_DECOUPLING | ODE_CMD_FLAG_DEADTIME_COMP |
                              ODE_CMD_FLAG_MTPA | ODE_CMD_FLAG_FIELD_WEAKEN | ODE_CMD_FLAG_THERMAL_DERATE;
            cmd.bw_curr_hz  = 1000.0f;
            cmd.bw_speed_hz = 15.0f;
            cmd.deadtime_us = 1.0f;
            cmd.i_max_a     = 270.0f;
            cmd.v_max_ratio = 0.94f;

            if (frac < 0.20) {
                phase = 0;
                cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
                cmd.torque_ref_nm = 110.0f;
                t_load_nm         = 40.0f;
            } else if (frac < 0.45) {
                phase = 1;
                cmd.mode           = (uint32_t)ODE_MODE_SPEED_FOC;
                cmd.omega_ref_rads = 314.159f; /* 3000 rpm */
                t_load_nm          = 60.0f;
            } else if (frac < 0.70) {
                phase = 2;
                cmd.mode           = (uint32_t)ODE_MODE_SPEED_FOC;
                cmd.omega_ref_rads = 628.318f; /* 6000 rpm field weakening */
                t_load_nm          = 50.0f;
            } else if (frac < 0.85) {
                phase = 3;
                cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
                cmd.torque_ref_nm = (last_s.omega_m_rads > 80.0f) ? -80.0f : 60.0f;
                t_load_nm         = 20.0f;
            } else {
                phase = 4;
                cmd.mode           = (uint32_t)ODE_MODE_SPEED_FOC;
                cmd.flags         |= ODE_CMD_FLAG_SENSORLESS;
                cmd.omega_ref_rads = 209.44f; /* 2000 rpm sensorless */
                t_load_nm          = 30.0f;
            }

            mmio_w32(hw.hil.mm, ODE_HIL_REG_LOAD_TORQUE, (uint32_t)ODE_TO_Q16_16(t_load_nm));
            (void)ode_ipc_cmd_push(shm, &cmd);
            shm->a53.a53_heartbeat = shm->a53.a53_heartbeat + 1u;

            /* Read ground-truth HIL plant telemetry */
            float true_id    = ODE_FROM_Q16_16_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_ID));
            float true_iq    = ODE_FROM_Q16_16_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_IQ));
            float true_te    = ODE_FROM_Q16_16_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_TE));
            float true_omega = ODE_FROM_Q16_16_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_OMEGA));
            float true_t_mag = ODE_FROM_Q8_8_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_T_MAG));
            float true_t_wnd = ODE_FROM_Q8_8_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_T_WND));
            float true_loss  = ODE_FROM_Q16_16_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_LOSS_W));
            p_dc_1s_last     = ODE_FROM_Q8_8((int32_t)mmio_r32(hw.hil.mm, ODE_HIL_REG_P_DC_1S_Q8));
            p_resid_1s_last  = ODE_FROM_Q8_8((int32_t)mmio_r32(hw.hil.mm, ODE_HIL_REG_P_RESID_1S_Q8));
            uint32_t th_aux  = mmio_r32(hw.hil.mm, ODE_HIL_REG_THERM_AUX_Q87);
            float t_cool_c   = ODE_FROM_Q8_7_F(ODE_UNPACK_HI16_S(th_aux));
            if (t_cool_c < 10.0f || t_cool_c > 120.0f) t_cool_c = 40.0f;

            /* Trigger PL Virtual Temperature NN at 10 Hz so live nn_t_mag_out & derate feed R5F */
            if (nn_trigger_raw_ewma(hw.nn.mm,
                                    last_s.id_a, last_s.iq_a, last_s.ud_v, last_s.uq_v,
                                    last_s.omega_m_rads, last_s.vdc_v, 25.0f, t_cool_c,
                                    0, 1,
                                    &nn_t_mag, &nn_t_wnd, &nn_derate, &nn_stat, &nn_lat_cyc) == 0) {
                nn_runs++;
                if (nn_lat_cyc > nn_lat_max_run) nn_lat_max_run = nn_lat_cyc;
            }

            /* Sample INA260 & AMS */
            SysEnvSample env;
            hwmon_sample(&hp, &env);
            if (env.ina_valid) {
                ina_pwr_sum += env.power_w;
                if (env.power_w > ina_pwr_max) ina_pwr_max = env.power_w;
                if (env.power_w < ina_pwr_min) ina_pwr_min = env.power_w;
                ina_cnt++;
            }
            if (env.ams_valid && env.temp_pl_c > ams_pl_max) {
                ams_pl_max = env.temp_pl_c;
            }

            uint64_t pl_ts   = tb_read_time64(hw.tb.mm);
            uint32_t tb_stat = mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS);

            if (csv_fp) {
                fprintf(csv_fp,
                        "%.3f,%" PRIu64 ",%d,%" PRIu32 ",%" PRIu32 ","
                        "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                        "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                        "%.3f,%.3f,%.3f,%.3f,%.4f,%" PRIu32 ","
                        "0x%08" PRIX32 ",%.4f,%.4f,%.4f,%.2f,%.2f,%.2f\n",
                        elapsed, pl_ts, phase, shm->r5f.r5f_heartbeat, shm->r5f.isr_count,
                        last_s.id_a, last_s.iq_a, last_s.ud_v, last_s.uq_v, last_s.vdc_v,
                        last_s.te_est_nm, last_s.omega_m_rads,
                        true_id, true_iq, true_te, true_omega, true_t_mag, true_t_wnd, true_loss,
                        p_dc_1s_last, p_resid_1s_last, nn_t_mag, nn_t_wnd, nn_derate, nn_lat_cyc,
                        tb_stat, env.power_w, env.voltage_v, env.current_a,
                        env.temp_lpd_c, env.temp_fpd_c, env.temp_pl_c);
            }
        }
        sleep_ms(10u);
    }

    double actual_dur_s = mono_now_s() - t_start;

    /* Snapshot 100%-coverage BRAM histograms & final telemetry BEFORE stopping plant */
    HistSnap h_hil, h_lat, h_exec;
    hist_read(hw.tb.mm, ODE_HIST_ID_HIL_STEP, &h_hil);
    hist_read(hw.tb.mm, ODE_HIST_ID_ISR_LAT,  &h_lat);
    hist_read(hw.tb.mm, ODE_HIST_ID_ISR_EXEC, &h_exec);

    uint32_t wdog_trips_end = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_TRIPS);
    uint32_t wdog_feeds_end = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_FEEDS);
    uint32_t tb_status_end  = mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS);
    uint32_t hil_steps_end  = mmio_r32(hw.hil.mm, ODE_HIL_REG_STEP_COUNT);
    double   p_dc_1s_end    = ODE_FROM_Q8_8((int32_t)mmio_r32(hw.hil.mm, ODE_HIL_REG_P_DC_1S_Q8));
    double   p_resid_1s_end = ODE_FROM_Q8_8((int32_t)mmio_r32(hw.hil.mm, ODE_HIL_REG_P_RESID_1S_Q8));
    double   e_dc_j_end     = ODE_FROM_Q8_8((int32_t)mmio_r32(hw.hil.mm, ODE_HIL_REG_E_DC_J_Q8));
    double   e_resid_mj_end = ODE_FROM_Q8_8((int32_t)mmio_r32(hw.hil.mm, ODE_HIL_REG_E_RESID_MJ_Q8));
    uint32_t telem_dropped  = shm->r5f.telem_dropped - telem_drop_start;
    uint32_t wdog_trips_run = wdog_trips_end - wdog_trips_start;
    uint32_t wdog_feeds_run = wdog_feeds_end - wdog_feeds_start;

    /* Stop stress threads & put motor cleanly into SAFE_OFF */
    stress.stop = 1;
    if (th_cpu_ok) pthread_join(th_cpu, NULL);
    if (th_dma_ok) pthread_join(th_dma, NULL);

    ipc_send_safe_off(shm, &cmd_seq);
    sleep_ms(10u);
    (void)hil_stop(hw.hil.mm);

    if (csv_fp) fclose(csv_fp);

    /* Dump full 64-bin histograms CSV if out_dir provided */
    if (out_dir && out_dir[0] != '\0') {
        char hpath[512];
        snprintf(hpath, sizeof(hpath), "%.440s/histograms.csv", out_dir);
        FILE *hf = fopen(hpath, "w");
        if (hf) {
            const HistSnap *hs[3] = { &h_hil, &h_lat, &h_exec };
            fprintf(hf, "hist_name,bin,lo_cyc,hi_cyc,lo_us,hi_us,count\n");
            for (int hi = 0; hi < 3; ++hi) {
                for (uint32_t b = 0u; b < ODE_HIST_NUM_BINS; ++b) {
                    uint32_t lo = ode_hist_bin_lo_cycles(b);
                    uint32_t up = ode_hist_bin_hi_cycles(b);
                    fprintf(hf, "%s,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%.4f,%.4f,%" PRIu32 "\n",
                            hist_name(hs[hi]->hist_id), b, lo, up,
                            ODE_CYCLES_TO_US_F(lo), ODE_CYCLES_TO_US_F(up), hs[hi]->bins[b]);
                }
            }
            fclose(hf);
        }
    }

    double ina_avg_w = (ina_cnt > 0u) ? (ina_pwr_sum / (double)ina_cnt) : 0.0;
    double energy_err_pct = (fabs(p_dc_1s_end) > 50.0)
                          ? (100.0 * fabs(p_resid_1s_end) / fabs(p_dc_1s_end))
                          : 0.0;

    int nfr01_ok = (h_hil.total > 0u && h_hil.misses == 0u);
    int nfr02_ok = (h_exec.total > 0u && h_exec.misses == 0u);
    int ctl11_ok = (h_lat.total > 0u && h_lat.misses == 0u);
    int ctl12_ok = (wdog_trips_run == 0u && wdog_feeds_run > 0u);
    int all_pass = nfr01_ok && nfr02_ok && ctl11_ok && ctl12_ok;

    printf("  Completed : %.2f s | HIL steps=%" PRIu32 " | R5F telem=%" PRIu64 " (dropped=%" PRIu32 ") | NN runs=%" PRIu32 " (max=%" PRIu32 " cyc)\n",
           actual_dur_s, hil_steps_end, total_telem_samples, telem_dropped, nn_runs, nn_lat_max_run);
    const HistSnap *hs[3] = { &h_hil, &h_lat, &h_exec };
    for (int i = 0; i < 3; ++i) {
        printf("  %-14s: n=%10" PRIu32 " min=%5" PRIu32 " p50=%5" PRIu32 " p99=%5" PRIu32 " p99.9=%5" PRIu32 " max=%5" PRIu32 " cyc "
               "(p99=%.3f us, max=%.3f us, misses=%" PRIu32 ")\n",
               hist_name(hs[i]->hist_id), hs[i]->total,
               hs[i]->min_cyc, hs[i]->p50_cyc, hs[i]->p99_cyc, hs[i]->p999_cyc, hs[i]->max_cyc,
               ODE_CYCLES_TO_US_F(hs[i]->p99_cyc), ODE_CYCLES_TO_US_F(hs[i]->max_cyc), hs[i]->misses);
    }
    printf("  Energy 1s : P_dc=%.2f W | P_resid=%.2f W (%.3f%%) | E_dc=%.2f J | E_resid=%.2f mJ\n",
           p_dc_1s_end, p_resid_1s_end, energy_err_pct, e_dc_j_end, e_resid_mj_end);
    printf("  Watchdog  : feeds=%" PRIu32 " | trips=%" PRIu32 " | tb_status=0x%08" PRIX32 "\n",
           wdog_feeds_run, wdog_trips_run, tb_status_end);
    if (ina_cnt > 0u) {
        printf("  INA260    : avg=%.3f W min=%.3f W max=%.3f W (n=%" PRIu32 ") | AMS PL max=%.1f C\n",
               ina_avg_w, ina_pwr_min, ina_pwr_max, ina_cnt, ams_pl_max);
    }
    if (enable_stress) {
        double ddr_mbs = (actual_dur_s > 0.0) ? ((double)stress.ddr_bytes_copied / (1048576.0 * actual_dur_s)) : 0.0;
        printf("  Stress    : DDR=%.1f MB/s (%" PRIu64 " iters) | PL Filter DMA=%" PRIu64 " frames (active=%d)\n",
               ddr_mbs, stress.cpu_iters, stress.dma_frames, stress.dma_active);
    }
    printf("=== CLOSED-LOOP RESULT: %s ===\n", all_pass ? "PASS" : "FAIL");

    /* Write summary JSON to --out-json and/or <out-dir>/summary.json */
    char default_json[512] = {0};
    const char *json_targets[2] = { NULL, NULL };
    int n_json = 0;
    if (out_dir && out_dir[0] != '\0') {
        snprintf(default_json, sizeof(default_json), "%.440s/summary.json", out_dir);
        json_targets[n_json++] = default_json;
    }
    if (out_json && out_json[0] != '\0' && (!default_json[0] || strcmp(out_json, default_json) != 0)) {
        json_targets[n_json++] = out_json;
    }
    for (int ji = 0; ji < n_json; ++ji) {
        FILE *jf = fopen(json_targets[ji], "w");
        if (!jf) continue;
        double ddr_mbs = (actual_dur_s > 0.0) ? ((double)stress.ddr_bytes_copied / (1048576.0 * actual_dur_s)) : 0.0;
        fprintf(jf,
                "{\n"
                "  \"command\": \"closed-loop\",\n"
                "  \"pass\": %s,\n"
                "  \"nfr01_hil_pass\": %s,\n"
                "  \"nfr02_foc_pass\": %s,\n"
                "  \"ctl11_lat_pass\": %s,\n"
                "  \"ctl12_wdog_pass\": %s,\n"
                "  \"duration_requested_s\": %.3f,\n"
                "  \"duration_actual_s\": %.3f,\n"
                "  \"timelapse\": %" PRIu32 ",\n"
                "  \"stress_enabled\": %s,\n"
                "  \"stress\": {\n"
                "    \"ddr_mb_per_s\": %.2f,\n"
                "    \"cpu_iters\": %" PRIu64 ",\n"
                "    \"pl_filter_dma_active\": %s,\n"
                "    \"pl_filter_dma_frames\": %" PRIu64 "\n"
                "  },\n"
                "  \"hil_step_count\": %" PRIu32 ",\n"
                "  \"r5f_telem_samples\": %" PRIu64 ",\n"
                "  \"r5f_telem_dropped\": %" PRIu32 ",\n"
                "  \"nn_inferences\": %" PRIu32 ",\n"
                "  \"nn_max_lat_cyc\": %" PRIu32 ",\n"
                "  \"wdog_feeds\": %" PRIu32 ",\n"
                "  \"wdog_trips\": %" PRIu32 ",\n"
                "  \"tb_status_end\": \"0x%08" PRIX32 "\",\n"
                "  \"energy_balance\": {\n"
                "    \"p_dc_1s_w\": %.3f,\n"
                "    \"p_resid_1s_w\": %.3f,\n"
                "    \"err_pct\": %.4f,\n"
                "    \"e_dc_j\": %.3f,\n"
                "    \"e_resid_mj\": %.3f\n"
                "  },\n"
                "  \"ina260\": {\n"
                "    \"samples\": %" PRIu32 ",\n"
                "    \"avg_w\": %.4f,\n"
                "    \"min_w\": %.4f,\n"
                "    \"max_w\": %.4f\n"
                "  },\n"
                "  \"ams_pl_max_c\": %.2f,\n"
                "  \"histograms\": {\n",
                all_pass ? "true" : "false",
                nfr01_ok ? "true" : "false",
                nfr02_ok ? "true" : "false",
                ctl11_ok ? "true" : "false",
                ctl12_ok ? "true" : "false",
                duration_s, actual_dur_s, timelapse,
                enable_stress ? "true" : "false",
                ddr_mbs, stress.cpu_iters,
                stress.dma_active ? "true" : "false", stress.dma_frames,
                hil_steps_end, total_telem_samples, telem_dropped,
                nn_runs, nn_lat_max_run,
                wdog_feeds_run, wdog_trips_run, tb_status_end,
                p_dc_1s_end, p_resid_1s_end, energy_err_pct, e_dc_j_end, e_resid_mj_end,
                ina_cnt, ina_avg_w, (ina_cnt > 0u) ? ina_pwr_min : 0.0, ina_pwr_max,
                (ams_pl_max > -1e8) ? ams_pl_max : 0.0);
        write_hist_json(jf, &h_hil,  1);
        write_hist_json(jf, &h_lat,  1);
        write_hist_json(jf, &h_exec, 0);
        fprintf(jf, "  }\n}\n");
        fclose(jf);
    }

    hw_ctx_close(&hw);
    return all_pass ? 0 : 1;
}

/* ============================================================================
 * Subcommand 4: --safety-test [--stop-r5f] [--out-json <path>]
 * ============================================================================ */
static int write_sysfs_str(const char *path, const char *val) {
    FILE *fp = fopen(path, "w");
    if (!fp) return -1;
    int rc = (fputs(val, fp) >= 0) ? 0 : -1;
    if (fclose(fp) != 0) rc = -1;
    return rc;
}

static int cmd_safety_test(int stop_r5f, const char *out_json) {
    OdeHwCtx hw;
    hw_ctx_init(&hw);

    if (uio_open_by_name(ODE_UIO_TIMEBASE_NAME, ODE_FPD_TIMEBASE_SIZE, &hw.tb) != 0 ||
        uio_open_by_name(ODE_UIO_HIL_NAME,      ODE_FPD_HIL_SIZE,      &hw.hil) != 0 ||
        uio_open_by_name(ODE_UIO_IPC_NAME,      ODE_FPD_IPC_SIZE,      &hw.ipc) != 0) {
        fprintf(stderr, "[ERROR] Failed to open UIO apertures (tb/hil/ipc)\n");
        hw_ctx_close(&hw);
        return 1;
    }

    volatile OdeIpcShm *shm = (volatile OdeIpcShm *)hw.ipc.mm;
    if (shm->r5f.r5f_magic != ODE_IPC_R5F_MAGIC) {
        fprintf(stderr, "[ERROR] Cortex-R5F_0 not live (r5f_magic=0x%08" PRIX32 ")\n", shm->r5f.r5f_magic);
        hw_ctx_close(&hw);
        return 1;
    }

    ipc_init_a53(shm);
    if (hil_reset_and_start_p1(hw.hil.mm, hw.tb.mm, 1u, 1) != 0) {
        hw_ctx_close(&hw);
        return 1;
    }

    printf("=== Ocean Drive E Hardware Safety Interlock Audit (CTL-12 + SIM-13) ===\n");

    uint32_t cmd_seq = 0u;
    OdeA53ToR5fCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.seq           = ++cmd_seq;
    cmd.flags         = ODE_CMD_FLAG_GATE_EN | ODE_CMD_FLAG_DECOUPLING | ODE_CMD_FLAG_MTPA |
                        ODE_CMD_FLAG_FAULT_RESET;
    cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
    cmd.torque_ref_nm = 60.0f;
    cmd.bw_curr_hz    = 1000.0f;
    cmd.bw_speed_hz   = 15.0f;
    cmd.i_max_a       = 360.0f;
    cmd.v_max_ratio   = 0.96f;
    (void)ode_ipc_cmd_push(shm, &cmd);
    sleep_ms(50u);

    /* ---- Test 1: CTL-12 Hardware Watchdog ---- */
    uint32_t wdog_timeout = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_TIMEOUT);
    uint32_t feeds0       = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_FEEDS);
    uint32_t stat_live    = mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS);
    sleep_ms(50u);
    uint32_t feeds1       = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_FEEDS);
    uint32_t d_feeds      = feeds1 - feeds0;

    int wdog_feed_ok = ((stat_live & ODE_STAT_GATE_ENABLED) != 0u) &&
                       ((stat_live & ODE_STAT_WDOG_ARMED)   != 0u) &&
                       ((stat_live & ODE_STAT_WDOG_TRIP)    == 0u) &&
                       (d_feeds >= 500u);

    printf("  [CTL-12] Watchdog timeout=%" PRIu32 " cyc (%.3f us) | feeds/50ms=%" PRIu32 " | stat=0x%08" PRIX32 " -> %s\n",
           wdog_timeout, ODE_CYCLES_TO_US_F(wdog_timeout), d_feeds, stat_live,
           wdog_feed_ok ? "FEED OK" : "FEED FAIL");

    int wdog_trip_tested = 0;
    int wdog_trip_ok     = 1;
    uint32_t wdog_trip_elapsed = 0u;
    if (stop_r5f) {
        const char *rp_state = "/sys/class/remoteproc/remoteproc0/state";
        uint32_t trips_before = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_TRIPS);
        if (write_sysfs_str(rp_state, "stop") == 0) {
            wdog_trip_tested = 1;
            int tripped = 0;
            for (int i = 0; i < 50; ++i) {
                uint32_t st = mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS);
                if ((st & ODE_STAT_WDOG_TRIP) != 0u && (st & ODE_STAT_GATE_ENABLED) == 0u) {
                    tripped = 1;
                    wdog_trip_elapsed = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_ELAPSED);
                    break;
                }
                sleep_ms(1u);
            }
            uint32_t trips_after = mmio_r32(hw.tb.mm, ODE_TB_REG_WDOG_TRIPS);
            int trip_latched = tripped && (trips_after > trips_before);

            /* Restart remoteproc0 and verify clean recovery after W1C fault clear */
            int restarted = (write_sysfs_str(rp_state, "start") == 0);
            int recovered = 0;
            if (restarted) {
                for (int i = 0; i < 50; ++i) {
                    sleep_ms(10u);
                    if (shm->r5f.r5f_magic == ODE_IPC_R5F_MAGIC) break;
                }
                ipc_init_a53(shm);
                mmio_w32(hw.tb.mm, ODE_TB_REG_STATUS_CLR, ODE_STAT_WDOG_TRIP | ODE_STAT_FAULT_MASK);
                ODE_IPC_DSB();
                cmd.seq   = ++cmd_seq;
                cmd.flags = ODE_CMD_FLAG_GATE_EN | ODE_CMD_FLAG_DECOUPLING | ODE_CMD_FLAG_MTPA |
                            ODE_CMD_FLAG_FAULT_RESET;
                (void)ode_ipc_cmd_push(shm, &cmd);
                sleep_ms(50u);
                uint32_t st_rec = mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS);
                recovered = ((st_rec & ODE_STAT_WDOG_TRIP) == 0u) &&
                            ((st_rec & ODE_STAT_GATE_ENABLED) != 0u);
            }
            wdog_trip_ok = trip_latched && recovered;
            printf("  [CTL-12] Live remoteproc0 stop -> trip=%d (elapsed=%" PRIu32 " cyc = %.3f us) | recover=%d -> %s\n",
                   trip_latched, wdog_trip_elapsed, ODE_CYCLES_TO_US_F(wdog_trip_elapsed),
                   recovered, wdog_trip_ok ? "PASS" : "FAIL");
        } else {
            fprintf(stderr, "  [WARN] --stop-r5f requested but cannot write %s (%s); run as root.\n",
                    rp_state, strerror(errno));
            wdog_trip_ok = 0;
        }
    } else {
        printf("  [CTL-12] Note: pass --stop-r5f (as root) to halt remoteproc0 and verify live 150 us watchdog trip.\n");
    }

    /* ---- Test 2: SIM-13 Hardware Overcurrent Protection (OCP) Latch & Recovery ---- */
    /* Drive 140 Nm torque (~190 A phase current) with dyno load, then lower OCP limit to 50 A */
    mmio_w32(hw.hil.mm, ODE_HIL_REG_LOAD_TORQUE, (uint32_t)ODE_TO_Q16_16(120.0));
    cmd.seq           = ++cmd_seq;
    cmd.flags         = ODE_CMD_FLAG_GATE_EN | ODE_CMD_FLAG_DECOUPLING | ODE_CMD_FLAG_MTPA |
                        ODE_CMD_FLAG_FAULT_RESET;
    cmd.mode          = (uint32_t)ODE_MODE_TORQUE_MTPA;
    cmd.torque_ref_nm = 140.0f;
    (void)ode_ipc_cmd_push(shm, &cmd);
    sleep_ms(80u);

    float ia_pre = ODE_FROM_Q16_16_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_IA));
    float iq_pre = ODE_FROM_Q16_16_F(mmio_r32(hw.hil.mm, ODE_HIL_REG_TRUE_IQ));

    /* Trigger hardware OCP by lowering OCP_LIMIT to 50 A (< active phase current) */
    mmio_w32(hw.hil.mm, ODE_HIL_REG_OCP_LIMIT, (uint32_t)ODE_TO_Q16_16(50.0));
    ODE_IPC_DSB();

    int ocp_tripped = 0;
    uint32_t hil_stat_trip = 0u, tb_stat_trip = 0u;
    for (int i = 0; i < 40; ++i) {
        hil_stat_trip = mmio_r32(hw.hil.mm, ODE_HIL_REG_STATUS);
        tb_stat_trip  = mmio_r32(hw.tb.mm,  ODE_TB_REG_STATUS);
        if ((hil_stat_trip & ODE_STAT_OCP_TRIP) != 0u &&
            (tb_stat_trip  & ODE_STAT_OCP_TRIP) != 0u &&
            (tb_stat_trip  & ODE_STAT_GATE_ENABLED) == 0u) {
            ocp_tripped = 1;
            break;
        }
        sleep_ms(1u);
    }

    /* Restore nominal 400 A OCP limit WITHOUT reset -> verify latch holds gates OFF! */
    mmio_w32(hw.hil.mm, ODE_HIL_REG_OCP_LIMIT, (uint32_t)ODE_TO_Q16_16(400.0));
    ODE_IPC_DSB();
    sleep_ms(20u);
    uint32_t tb_stat_latch = mmio_r32(hw.tb.mm, ODE_TB_REG_STATUS);
    int ocp_held_latch = ((tb_stat_latch & ODE_STAT_OCP_TRIP) != 0u) &&
                         ((tb_stat_latch & ODE_STAT_GATE_ENABLED) == 0u);

    /* Explicit recovery sequence:
     *   1) Pulse ODE_HIL_CTRL_OCP_RESET on ode_hil_plant so ocp_trip_out drops to 0
     *   2) W1C ODE_TB_REG_STATUS_CLR on ode_timebase64
     *   3) Send ODE_CMD_FLAG_FAULT_RESET + ODE_CMD_FLAG_GATE_EN to R5F */
    uint32_t hil_ctrl_cur = mmio_r32(hw.hil.mm, ODE_HIL_REG_CTRL);
    mmio_w32(hw.hil.mm, ODE_HIL_REG_CTRL, hil_ctrl_cur | ODE_HIL_CTRL_OCP_RESET);
    ODE_IPC_DSB();
    sleep_ms(2u);
    mmio_w32(hw.hil.mm, ODE_HIL_REG_CTRL, hil_ctrl_cur & ~ODE_HIL_CTRL_OCP_RESET);
    ODE_IPC_DSB();
    sleep_ms(1u);
    mmio_w32(hw.tb.mm, ODE_TB_REG_STATUS_CLR, ODE_STAT_FAULT_MASK);
    ODE_IPC_DSB();
    sleep_ms(2u);

    mmio_w32(hw.hil.mm, ODE_HIL_REG_LOAD_TORQUE, (uint32_t)ODE_TO_Q16_16(20.0));
    cmd.seq           = ++cmd_seq;
    cmd.flags         = ODE_CMD_FLAG_GATE_EN | ODE_CMD_FLAG_DECOUPLING | ODE_CMD_FLAG_MTPA |
                        ODE_CMD_FLAG_FAULT_RESET;
    cmd.torque_ref_nm = 40.0f;
    (void)ode_ipc_cmd_push(shm, &cmd);
    sleep_ms(50u);

    uint32_t hil_stat_rec = mmio_r32(hw.hil.mm, ODE_HIL_REG_STATUS);
    uint32_t tb_stat_rec  = mmio_r32(hw.tb.mm,  ODE_TB_REG_STATUS);
    int ocp_recovered = ((hil_stat_rec & ODE_STAT_OCP_TRIP) == 0u) &&
                        ((tb_stat_rec  & ODE_STAT_OCP_TRIP) == 0u) &&
                        ((tb_stat_rec  & ODE_STAT_GATE_ENABLED) != 0u);
    int ocp_ok = ocp_tripped && ocp_held_latch && ocp_recovered;

    printf("  [SIM-13] Pre-trip ia=%.1f A iq=%.1f A | trip=%d (hil=0x%08" PRIX32 " tb=0x%08" PRIX32 ") | latch_hold=%d | recover=%d -> %s\n",
           ia_pre, iq_pre, ocp_tripped, hil_stat_trip, tb_stat_trip,
           ocp_held_latch, ocp_recovered, ocp_ok ? "PASS" : "FAIL");

    /* Leave system cleanly in SAFE_OFF */
    ipc_send_safe_off(shm, &cmd_seq);
    sleep_ms(10u);
    (void)hil_stop(hw.hil.mm);

    int all_pass = wdog_feed_ok && wdog_trip_ok && ocp_ok;
    printf("=== SAFETY-TEST RESULT: %s ===\n", all_pass ? "PASS" : "FAIL");

    if (out_json) {
        FILE *jf = fopen(out_json, "w");
        if (jf) {
            fprintf(jf,
                    "{\n"
                    "  \"command\": \"safety-test\",\n"
                    "  \"pass\": %s,\n"
                    "  \"ctl12_watchdog\": {\n"
                    "    \"timeout_cyc\": %" PRIu32 ",\n"
                    "    \"timeout_us\": %.4f,\n"
                    "    \"feeds_per_50ms\": %" PRIu32 ",\n"
                    "    \"feed_ok\": %s,\n"
                    "    \"stop_r5f_tested\": %s,\n"
                    "    \"trip_elapsed_cyc\": %" PRIu32 ",\n"
                    "    \"trip_and_recover_ok\": %s\n"
                    "  },\n"
                    "  \"sim13_ocp\": {\n"
                    "    \"pre_trip_ia_a\": %.3f,\n"
                    "    \"pre_trip_iq_a\": %.3f,\n"
                    "    \"tripped\": %s,\n"
                    "    \"latch_held\": %s,\n"
                    "    \"recovered\": %s,\n"
                    "    \"pass\": %s\n"
                    "  }\n"
                    "}\n",
                    all_pass ? "true" : "false",
                    wdog_timeout, ODE_CYCLES_TO_US_F(wdog_timeout), d_feeds,
                    wdog_feed_ok ? "true" : "false",
                    wdog_trip_tested ? "true" : "false", wdog_trip_elapsed,
                    wdog_trip_ok ? "true" : "false",
                    ia_pre, iq_pre,
                    ocp_tripped ? "true" : "false",
                    ocp_held_latch ? "true" : "false",
                    ocp_recovered ? "true" : "false",
                    ocp_ok ? "true" : "false");
            fclose(jf);
        }
    }

    hw_ctx_close(&hw);
    return all_pass ? 0 : 1;
}

/* ============================================================================
 * CLI Dispatch
 * ============================================================================ */
static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s <subcommand> [options]\n"
            "Subcommands:\n"
            "  --probe                                        Check all 5 UIO apertures, timebase, NN hash, IPC BRAM, CMA\n"
            "  --nn-verify <csv_path>                         0-LSB silicon NN-06 audit + NN-08 derating (130..170 C)\n"
            "  --closed-loop <seconds> [--stress]             Run 5-engine closed-loop silicon soak & dump histograms\n"
            "      [--out-dir <dir>] [--timelapse <1..100>]\n"
            "  --safety-test [--stop-r5f]                     Verify CTL-12 watchdog & SIM-13 OCP hardware interlocks\n"
            "Common options:\n"
            "  --out-json <path>                              Write JSON report\n",
            prog);
}

int main(int argc, char **argv) {
    enum { MODE_NONE = 0, MODE_PROBE, MODE_NN_VERIFY, MODE_CLOSED_LOOP, MODE_SAFETY } mode = MODE_NONE;
    const char *csv_path = NULL;
    const char *out_dir  = NULL;
    const char *out_json = NULL;
    double      duration_s = 10.0;
    uint32_t    timelapse  = 1u;
    int         stress     = 0;
    int         stop_r5f   = 0;

    signal(SIGINT,  handle_sigint);
    signal(SIGTERM, handle_sigint);

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--probe") == 0) {
            mode = MODE_PROBE;
        } else if (strcmp(argv[i], "--nn-verify") == 0 && i + 1 < argc) {
            mode     = MODE_NN_VERIFY;
            csv_path = argv[++i];
        } else if (strcmp(argv[i], "--closed-loop") == 0 && i + 1 < argc) {
            mode       = MODE_CLOSED_LOOP;
            duration_s = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--safety-test") == 0) {
            mode = MODE_SAFETY;
        } else if (strcmp(argv[i], "--stress") == 0) {
            stress = 1;
        } else if (strcmp(argv[i], "--stop-r5f") == 0) {
            stop_r5f = 1;
        } else if (strcmp(argv[i], "--out-dir") == 0 && i + 1 < argc) {
            out_dir = argv[++i];
        } else if (strcmp(argv[i], "--out-json") == 0 && i + 1 < argc) {
            out_json = argv[++i];
        } else if (strcmp(argv[i], "--timelapse") == 0 && i + 1 < argc) {
            long tl = strtol(argv[++i], NULL, 10);
            timelapse = (tl < 1) ? 1u : ((tl > 100) ? 100u : (uint32_t)tl);
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown or incomplete argument: %s\n", argv[i]);
            print_usage(argv[0]);
            return 2;
        }
    }

    switch (mode) {
        case MODE_PROBE:       return cmd_probe(out_json);
        case MODE_NN_VERIFY:   return cmd_nn_verify(csv_path, out_json);
        case MODE_CLOSED_LOOP: return cmd_closed_loop(duration_s, stress, out_dir, timelapse, out_json);
        case MODE_SAFETY:      return cmd_safety_test(stop_r5f, out_json);
        default:
            print_usage(argv[0]);
            return 2;
    }
}
