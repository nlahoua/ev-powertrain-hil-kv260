/* SPDX-License-Identifier: MIT */
#ifndef ODE_REGS_H
#define ODE_REGS_H

/*
 * Ocean Drive E — Single-Source-of-Truth PL Hardware Register ABI
 * Target: AMD Kria KV260 (xck26-sfvc784-2LV-c), Vivado / Vitis HLS 2026.2
 *
 * Single PL Clock Domain (ARC-02, ARC-05):
 *   clk_pl_0 routed at 142.857143 MHz (1000 MHz / 7, exact 7.000 ns period).
 *
 * Dual-Master ZynqMP Address Map:
 *   M_AXI_HPM0_FPD (Cortex-A53 Linux generic-uio):
 *     0xA0000000  64 KB  "ocean_drive_filters"  (existing video filter IP; see fpga_filter_regs.h)
 *     0xA0010000  64 KB  "ode_timebase"         (ode_timebase64 s_axi_fpd: 64-bit timebase,
 *                                                3x 64-bin BRAM latency histograms, watchdog/safety)
 *     0xA0020000  64 KB  "ode_hil_plant"        (PMSM + inverter + thermal HIL plant, fault
 *                                                injection, OCP reset, true telemetry, trace DMA)
 *     0xA0030000  64 KB  "ode_nn_temp"          (quantized magnet/winding temperature NN + derating)
 *     0xA0040000  16 KB  "ode_ipc_bram"         (dual-port PL BRAM shared with Cortex-R5F)
 *
 *   M_AXI_HPM0_LPD (Cortex-R5F_0 bare-metal direct MMIO):
 *     0x80000000  64 KB  R5F real-time control  (ode_timebase64 s_axi_lpd: atomic 64-bit timebase,
 *                                                coherently latched ADC/encoder sensors, double-
 *                                                buffered PWM duties + commit/watchdog feed, ISR
 *                                                latency/exec histogram writer, safety status)
 *     0x80010000  16 KB  R5F shared IPC BRAM    (Port B of same dual-port PL BRAM as 0xA0040000)
 *
 * Compatible with C99, C11, and C++17 (ARM Cortex-R5F, AArch64 Linux, and x86 host tests).
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Portable Compile-Time Static Assertion Helper (C99 / C11 / C++17)
 * ============================================================================ */
#if defined(__cplusplus) && (__cplusplus >= 201103L)
#  define ODE_STATIC_ASSERT(cond, name) static_assert((cond), #name)
#elif defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#  define ODE_STATIC_ASSERT(cond, name) _Static_assert((cond), #name)
#else
#  define ODE_STATIC_ASSERT(cond, name) \
       typedef char ode_static_assert_##name[(cond) ? 1 : -1]
#endif

/* ============================================================================
 * Single PL Clock Domain Constants (ARC-02, ARC-05)
 * ============================================================================ */
#define ODE_PL_CLK_HZ                   142857143ULL
#define ODE_PL_TICK_NS                  7.0
#define ODE_PL_TICK_NS_INT              7ULL

/* Canonical timing budgets derived from 142.857143 MHz (7.000 ns/cycle) */
#define ODE_HIL_DEFAULT_STEP_CYCLES     143u     /* 1.001 us (~1 MHz HIL step, NFR-01) */
#define ODE_PWM_DEFAULT_PERIOD_CYCLES   7143u    /* 50.001 us (20 kHz PWM period, NFR-02) */
#define ODE_WDOG_DEFAULT_TIMEOUT_CYCLES 21429u   /* 3 x 7143 = 150.003 us (3 PWM periods, CTL-12) */
#define ODE_ISR_LAT_DEFAULT_DEADLINE    714u     /* 4.998 us IRQ-to-ISR latency budget (CTL-11) */
#define ODE_ISR_EXEC_DEFAULT_DEADLINE   7143u    /* 50.001 us FOC ISR execution deadline (CTL-11) */

#define ODE_CYCLES_TO_NS(cyc)           ((uint64_t)(cyc) * ODE_PL_TICK_NS_INT)
#define ODE_CYCLES_TO_US_F(cyc)         ((double)(cyc) * (ODE_PL_TICK_NS * 1e-3))
#define ODE_US_TO_CYCLES(us) \
    ((uint32_t)((((uint64_t)(us) * ODE_PL_CLK_HZ) + 500000ULL) / 1000000ULL))

/* ============================================================================
 * System Physical Address Map & UIO Device Names
 * ============================================================================ */
/* Cortex-A53 FPD Aperture (M_AXI_HPM0_FPD) */
#define ODE_FPD_FILTERS_BASE            0xA0000000UL
#define ODE_FPD_FILTERS_SIZE            0x00010000UL /* 64 KB */
#define ODE_UIO_FILTERS_NAME            "ocean_drive_filters"

#define ODE_FPD_TIMEBASE_BASE           0xA0010000UL
#define ODE_FPD_TIMEBASE_SIZE           0x00010000UL /* 64 KB */
#define ODE_UIO_TIMEBASE_NAME           "ode_timebase"

#define ODE_FPD_HIL_BASE                0xA0020000UL
#define ODE_FPD_HIL_SIZE                0x00010000UL /* 64 KB */
#define ODE_UIO_HIL_NAME                "ode_hil_plant"

#define ODE_FPD_NN_BASE                 0xA0030000UL
#define ODE_FPD_NN_SIZE                 0x00010000UL /* 64 KB */
#define ODE_UIO_NN_NAME                 "ode_nn_temp"

#define ODE_FPD_IPC_BASE                0xA0040000UL
#define ODE_FPD_IPC_SIZE                0x00004000UL /* 16 KB */
#define ODE_UIO_IPC_NAME                "ode_ipc_bram"

/* Cortex-R5F LPD Aperture (M_AXI_HPM0_LPD) */
#define ODE_LPD_R5F_CTRL_BASE           0x80000000UL
#define ODE_LPD_R5F_CTRL_SIZE           0x00010000UL /* 64 KB */

#define ODE_LPD_IPC_BASE                0x80010000UL
#define ODE_LPD_IPC_SIZE                0x00004000UL /* 16 KB */

/* ============================================================================
 * Fixed-Point Q-Format & 12-Bit ADC / Encoder Conversion Macros
 * ============================================================================ */
/* Q16.16 signed (32-bit): range [-32768.0, +32767.99998], LSB = 1.52588e-5
 * Used for currents [A], voltages [V], torque [N*m], omega [rad/s], and
 * scaled plant parameters (R_s [mOhm], L_d/L_q [uH], psi_f [mWb], J [g*m^2]). */
#define ODE_Q16_16_SHIFT                16
#define ODE_Q16_16_SCALE                65536.0
#define ODE_Q16_16_ONE                  ((int32_t)0x00010000)
#define ODE_TO_Q16_16(x) \
    ((int32_t)((double)(x) * ODE_Q16_16_SCALE + (((double)(x) >= 0.0) ? 0.5 : -0.5)))
#define ODE_FROM_Q16_16(q)              ((double)((int32_t)(q)) / ODE_Q16_16_SCALE)
#define ODE_FROM_Q16_16_F(q)            ((float)((int32_t)(q)) / 65536.0f)

/* Q0.16 unsigned (16-bit): range [0.0, 0.999985] (duties, derating, turns [0, 2*pi)) */
#define ODE_Q0_16_SHIFT                 16
#define ODE_Q0_16_SCALE                 65536.0
#define ODE_Q0_16_MAX                   0xFFFFu
#define ODE_Q0_16_HALF                  0x8000u
#define ODE_TO_Q0_16(x) \
    ((uint16_t)((double)(x) <= 0.0 ? 0u : \
               ((double)(x) >= (65535.0 / 65536.0) ? 65535u : \
               (uint32_t)((double)(x) * ODE_Q0_16_SCALE + 0.5))))
#define ODE_FROM_Q0_16(q)               ((double)((uint16_t)(q)) / ODE_Q0_16_SCALE)
#define ODE_FROM_Q0_16_F(q)             ((float)((uint16_t)(q)) / 65536.0f)

/* Q8.8 temperature representation (LSB = 1/256 deg C = 0.00390625 deg C):
 * - In 32-bit AXI registers: signed int32_t Q23.8 (safe across [-40, +255] deg C).
 * - In 16-bit unsigned contexts: uint16_t Q8.8 covers [0.0, +255.996] deg C. */
#define ODE_Q8_8_SHIFT                  8
#define ODE_Q8_8_SCALE                  256.0
#define ODE_TO_Q8_8(deg_c) \
    ((int32_t)((double)(deg_c) * ODE_Q8_8_SCALE + (((double)(deg_c) >= 0.0) ? 0.5 : -0.5)))
#define ODE_FROM_Q8_8(q)                ((double)((int32_t)(q)) / ODE_Q8_8_SCALE)
#define ODE_FROM_Q8_8_F(q)              ((float)((int32_t)(q)) / 256.0f)

/* Q8.7 signed 16-bit temperature representation (for compact 16-bit wire/trace fields):
 * Range [-256.0, +255.992] deg C, LSB = 1/128 deg C = 0.0078125 deg C (no 128 C wrap!). */
#define ODE_Q8_7_SHIFT                  7
#define ODE_Q8_7_SCALE                  128.0
#define ODE_TO_Q8_7(deg_c) \
    ((int16_t)((double)(deg_c) * ODE_Q8_7_SCALE + (((double)(deg_c) >= 0.0) ? 0.5 : -0.5)))
#define ODE_FROM_Q8_7(q)                ((double)((int16_t)(q)) / ODE_Q8_7_SCALE)
#define ODE_FROM_Q8_7_F(q)              ((float)((int16_t)(q)) / 128.0f)

/* Compact 16-bit signed fixed-point formats used in 32-byte OdeTraceSample (zero-mul shifts from Q16.16) */
#define ODE_TRACE_I_Q9_6_SCALE          64.0     /* +/-512.0 A, LSB = 15.625 mA (Q16.16 >> 10) */
#define ODE_TRACE_V_Q10_5_SCALE         32.0     /* +/-1024.0 V, LSB = 31.25 mV (Q16.16 >> 11) */
#define ODE_TRACE_TE_Q9_6_SCALE         64.0     /* +/-512.0 N*m, LSB = 15.625 mN*m (Q16.16 >> 10) */
#define ODE_Q16_16_TO_TRACE_I(q)        ((int16_t)((int32_t)(q) >> 10))
#define ODE_Q16_16_TO_TRACE_V(q)        ((int16_t)((int32_t)(q) >> 11))
#define ODE_Q16_16_TO_TRACE_TE(q)       ((int16_t)((int32_t)(q) >> 10))
#define ODE_TRACE_I_TO_F(s16)           ((float)((int16_t)(s16)) / 64.0f)
#define ODE_TRACE_V_TO_F(s16)           ((float)((int16_t)(s16)) / 32.0f)
#define ODE_TRACE_TE_TO_F(s16)          ((float)((int16_t)(s16)) / 64.0f)

/* 12-bit ADC & Encoder Codes (0 .. 4095) */
#define ODE_ADC_BITS                    12u
#define ODE_ADC_MAX_CODE                4095u
#define ODE_ADC_MID_CODE                2048u    /* Offset-binary 0 A midpoint */
#define ODE_ADC_MASK                    0x0FFFu
#define ODE_ENC_BITS                    12u
#define ODE_ENC_CPR                     4096u    /* Counts per electrical/mechanical revolution */
#define ODE_ENC_MASK                    0x0FFFu

/* Bipolar current ADC conversion (default full-scale +/-i_fs_a across codes [0..4095]) */
#define ODE_ADC_CODE_TO_CURRENT_F(code, i_fs_a) \
    (((float)((int32_t)((uint32_t)(code) & ODE_ADC_MASK) - (int32_t)ODE_ADC_MID_CODE) / 2048.0f) * (float)(i_fs_a))
/* Unipolar DC-link voltage ADC conversion ([0..v_fs_v] across codes [0..4095]) */
#define ODE_ADC_CODE_TO_VDC_F(code, v_fs_v) \
    (((float)((uint32_t)(code) & ODE_ADC_MASK) / 4095.0f) * (float)(v_fs_v))
/* 12-bit encoder code [0..4095] <-> radians [0, 2*pi) */
#define ODE_TWO_PI_F                    6.28318530717958647692f
#define ODE_ENC_CODE_TO_RAD_F(code) \
    (((float)((uint32_t)(code) & ODE_ENC_MASK) / 4096.0f) * ODE_TWO_PI_F)

/* ============================================================================
 * Common Safety Status & Fault Injection Bitmasks
 * ============================================================================ */
/* Hardware / Real-Time Safety Status Bits (ODE_TB_REG_STATUS & ODE_R5F_REG_STATUS) */
#define ODE_STAT_OCP_TRIP               (1u << 0) /* Overcurrent protection trip latched */
#define ODE_STAT_WDOG_TRIP              (1u << 1) /* R5F PWM watchdog timeout tripped (CTL-12) */
#define ODE_STAT_HIL_MISS               (1u << 2) /* HIL step deadline miss latched (NFR-01) */
#define ODE_STAT_FOC_MISS               (1u << 3) /* R5F FOC ISR deadline miss latched (NFR-02/CTL-11) */
#define ODE_STAT_GATE_ENABLED           (1u << 4) /* Effective inverter gate enable output active */
#define ODE_STAT_WDOG_ARMED             (1u << 5) /* Watchdog monitor currently armed */
#define ODE_STAT_PWM_STAGED             (1u << 6) /* Shadow PWM duty staged for next reload sync */
#define ODE_STAT_NN_DERATE              (1u << 7) /* Thermal NN derating actively limiting torque */
#define ODE_STAT_OCP_LIVE               (1u << 8) /* Live (unlatched) HIL overcurrent comparator */
#define ODE_STAT_HIL_RUN                (1u << 9) /* HIL plant physics stepping active */
#define ODE_STAT_IRQ_PENDING            (1u << 10)/* Unacknowledged PWM IRQ pending to R5F */

#define ODE_STAT_FAULT_MASK             (ODE_STAT_OCP_TRIP | ODE_STAT_WDOG_TRIP | \
                                         ODE_STAT_HIL_MISS | ODE_STAT_FOC_MISS)

/* Fault Injection Bitmask (ODE_HIL_REG_FAULT_MASK & OdeTraceSample.fault_bits) */
#define ODE_FAULT_OPEN_SW_A             (1u << 0) /* Inverter leg A open-switch fault */
#define ODE_FAULT_OPEN_SW_B             (1u << 1) /* Inverter leg B open-switch fault */
#define ODE_FAULT_OPEN_SW_C             (1u << 2) /* Inverter leg C open-switch fault */
#define ODE_FAULT_I_OFFSET              (1u << 3) /* Current sensor DC offset injection */
#define ODE_FAULT_I_GAIN                (1u << 4) /* Current sensor gain drift injection */
#define ODE_FAULT_VDC_SAG               (1u << 5) /* DC-link voltage sag / brownout */
#define ODE_FAULT_PARAM_MISMATCH        (1u << 6) /* Stator/rotor plant parameter perturbation */
#define ODE_FAULT_ENC_LOSS              (1u << 7) /* Encoder signal loss / frozen angle */

/* ============================================================================
 * 64-Bin Log2 + 3-Bit Sub-Bin Hardware Histogram Specification (VAL-06)
 * ============================================================================
 * Implemented in hardware/rtl/ode_hist_bram.v (ram_style = "block", 32-bit
 * saturating counters). Maps 32-bit cycle count v into bin b in [0..63]:
 *
 *   Band  Bins     Cycle Range         Bin Width   Time @ 142.857 MHz     Width [us]
 *   ----  -------  ------------------  ----------  ---------------------  ----------
 *     0    0.. 7       0 ..    127       16 cyc     0.000 ..   0.889 us    0.112 us
 *     1    8..15     128 ..    255       16 cyc     0.896 ..   1.785 us    0.112 us
 *     2   16..23     256 ..    511       32 cyc     1.792 ..   3.577 us    0.224 us
 *     3   24..31     512 ..  1,023       64 cyc     3.584 ..   7.161 us    0.448 us
 *     4   32..39   1,024 ..  2,047      128 cyc     7.168 ..  14.329 us    0.896 us
 *     5   40..47   2,048 ..  4,095      256 cyc    14.336 ..  28.665 us    1.792 us
 *     6   48..55   4,096 ..  8,191      512 cyc    28.672 ..  57.337 us    3.584 us
 *     7   56..63   8,192 .. 16,383     1024 cyc    57.344 .. 114.681 us    7.168 us
 *   OVF   bin 63  >= 16,384            clamped     >= 114.688 us (+ overflow_cnt++)
 */
#define ODE_HIST_NUM_BINS               64u
#define ODE_HIST_NUM_INSTANCES          3u
#define ODE_HIST_OVERFLOW_CYCLES        16384u   /* 114.688 us @ 142.857 MHz */

#define ODE_HIST_ID_HIL_STEP            0u       /* HIL plant step latency (NFR-01) */
#define ODE_HIST_ID_ISR_LAT             1u       /* PWM IRQ -> R5F ISR entry latency (CTL-11) */
#define ODE_HIST_ID_ISR_EXEC            2u       /* R5F FOC ISR execution duration (NFR-02/CTL-11) */

static inline uint32_t ode_hist_bin_lo_cycles(uint32_t bin) {
    uint32_t b = (bin < ODE_HIST_NUM_BINS) ? bin : (ODE_HIST_NUM_BINS - 1u);
    uint32_t band = b >> 3;
    uint32_t sub  = b & 7u;
    if (band == 0u) {
        return sub * 16u;
    }
    return (128u << (band - 1u)) + (sub * (16u << (band - 1u)));
}

static inline uint32_t ode_hist_bin_width_cycles(uint32_t bin) {
    uint32_t b = (bin < ODE_HIST_NUM_BINS) ? bin : (ODE_HIST_NUM_BINS - 1u);
    uint32_t band = b >> 3;
    return (band == 0u) ? 16u : (16u << (band - 1u));
}

static inline uint32_t ode_hist_bin_hi_cycles(uint32_t bin) {
    return ode_hist_bin_lo_cycles(bin) + ode_hist_bin_width_cycles(bin) - 1u;
}

static inline uint32_t ode_hist_cycles_to_bin(uint32_t cycles) {
    if (cycles >= ODE_HIST_OVERFLOW_CYCLES) return 63u;
    if (cycles >= 8192u) return (7u << 3) | ((cycles >> 10) & 7u);
    if (cycles >= 4096u) return (6u << 3) | ((cycles >>  9) & 7u);
    if (cycles >= 2048u) return (5u << 3) | ((cycles >>  8) & 7u);
    if (cycles >= 1024u) return (4u << 3) | ((cycles >>  7) & 7u);
    if (cycles >=  512u) return (3u << 3) | ((cycles >>  6) & 7u);
    if (cycles >=  256u) return (2u << 3) | ((cycles >>  5) & 7u);
    if (cycles >=  128u) return (1u << 3) | ((cycles >>  4) & 7u);
    return (cycles >> 4) & 7u;
}

/* ============================================================================
 * Aperture 1: ODE_FPD_TIMEBASE_BASE (0xA0010000, ode_timebase64 s_axi_fpd)
 * ============================================================================ */
#define ODE_TB_MAGIC_VALUE              0x4F444554u /* "ODET" */
#define ODE_TB_VERSION_VALUE            0x00010000u /* v1.0.0 */

#define ODE_TB_REG_MAGIC                0x0000u /* RO: ODE_TB_MAGIC_VALUE */
#define ODE_TB_REG_VERSION              0x0004u /* RO: ODE_TB_VERSION_VALUE */
#define ODE_TB_REG_CLK_HZ               0x0008u /* RO: 142857143 */
#define ODE_TB_REG_CAPABILITIES         0x000Cu /* RO: [7:0]=features, [15:8]=64 bins, [23:16]=3 hists */
#define ODE_TB_REG_TIME_LO              0x0010u /* RO: cnt_64[31:0]; reading latches TIME_HI shadow */
#define ODE_TB_REG_TIME_HI              0x0014u /* RO: FPD-private shadow cnt_64[63:32] */
#define ODE_TB_REG_TIME_LIVE_HI         0x0018u /* RO: Live unlatched cnt_64[63:32] */
#define ODE_TB_REG_STATUS               0x0020u /* RO: ODE_STAT_* bitmask */
#define ODE_TB_REG_STATUS_CLR           0x0024u /* WO: W1C for ODE_STAT_OCP/WDOG/HIL_MISS/FOC_MISS */
#define ODE_TB_REG_WDOG_TIMEOUT         0x0028u /* RW: Watchdog timeout [PL cycles], reset 21429 */
#define ODE_TB_REG_WDOG_ELAPSED         0x002Cu /* RO: Cycles since last R5F watchdog feed */
#define ODE_TB_REG_WDOG_TRIPS           0x0030u /* RO: Saturating total watchdog trip count */
#define ODE_TB_REG_WDOG_FEEDS           0x0034u /* RO: Wrapping total R5F watchdog feed count */
#define ODE_TB_REG_PWM_COMMIT_SEQ       0x0038u /* RO: Mirror of R5F PWM commit sequence counter */
#define ODE_TB_REG_HIST_CTRL            0x003Cu /* WO: Atomic clear bits [2:0] */

#define ODE_HIST_CLR_HIL_STEP           (1u << 0)
#define ODE_HIST_CLR_ISR_LAT            (1u << 1)
#define ODE_HIST_CLR_ISR_EXEC           (1u << 2)
#define ODE_HIST_CLR_ALL                (ODE_HIST_CLR_HIL_STEP | ODE_HIST_CLR_ISR_LAT | ODE_HIST_CLR_ISR_EXEC)

/* Per-histogram 512-byte register blocks on s_axi_fpd:
 *   id=0 (hist_hil_step): stats 0x0100..0x011C, bins[0..63] 0x0200..0x02FC
 *   id=1 (hist_isr_lat):  stats 0x0300..0x031C, bins[0..63] 0x0400..0x04FC
 *   id=2 (hist_isr_exec): stats 0x0500..0x051C, bins[0..63] 0x0600..0x06FC */
#define ODE_TB_HIST_STRIDE              0x0200u
#define ODE_TB_HIST_BASE(id)            (0x0100u + ((uint32_t)(id) * ODE_TB_HIST_STRIDE))
#define ODE_HIST_OFF_TOTAL_CNT          0x0000u /* RO: Total samples (32-bit saturating) */
#define ODE_HIST_OFF_MIN_CYCLES         0x0004u /* RO: Min cycles (0xFFFFFFFF when empty) */
#define ODE_HIST_OFF_MAX_CYCLES         0x0008u /* RO: Max cycles (0 when empty) */
#define ODE_HIST_OFF_OVERFLOW_CNT       0x000Cu /* RO: Samples >= 16384 cycles (saturating) */
#define ODE_HIST_OFF_MISS_CNT           0x0010u /* RO: Samples > DEADLINE (saturating) */
#define ODE_HIST_OFF_DEADLINE           0x0014u /* RW: Deadline threshold [PL cycles] (0=disabled) */
#define ODE_HIST_OFF_CTRL               0x0018u /* WO: bit 0 = 1-cycle atomic clear */
#define ODE_HIST_OFF_BINS_BASE          0x0100u /* RO: 64 x uint32_t BRAM bin counters */

#define ODE_TB_HIST_REG(id, off)        (ODE_TB_HIST_BASE(id) + (uint32_t)(off))
#define ODE_TB_HIST_BIN(id, bin)        (ODE_TB_HIST_BASE(id) + ODE_HIST_OFF_BINS_BASE + ((uint32_t)(bin) * 4u))

/* ============================================================================
 * Aperture 2: ODE_LPD_R5F_CTRL_BASE (0x80000000, ode_timebase64 s_axi_lpd)
 * ============================================================================ */
#define ODE_R5F_MAGIC_VALUE             0x4F444552u /* "ODER" */
#define ODE_WDOG_FEED_KEY               0x57444F47u /* "WDOG" */

#define ODE_R5F_REG_MAGIC               0x0000u /* RO: ODE_R5F_MAGIC_VALUE */
#define ODE_R5F_REG_VERSION             0x0004u /* RO: ODE_TB_VERSION_VALUE */
#define ODE_R5F_REG_TIME_LO             0x0008u /* RO: cnt_64[31:0]; latches LPD-private TIME_HI */
#define ODE_R5F_REG_TIME_HI             0x000Cu /* RO: LPD-private shadow cnt_64[63:32] */
#define ODE_R5F_REG_IRQ_TS_LO           0x0010u /* RO: cnt_64[31:0] latched on pwm_irq_in rising edge */
#define ODE_R5F_REG_IRQ_TS_HI           0x0014u /* RO: cnt_64[63:32] latched on pwm_irq_in rising edge */
#define ODE_R5F_REG_STATUS              0x0018u /* RO: ODE_STAT_* bitmask */
#define ODE_R5F_REG_IRQ_ACK             0x001Cu /* WO: bit 0 = clear latched r5f_pwm_irq_out */

/* Coherently latched ADC / encoder / NN thermal inputs (snapshot on pwm_irq_in) */
#define ODE_R5F_REG_ADC_IA_IB           0x0020u /* RO: [11:0]=ia, [27:16]=ib, [31]=valid, [30]=latched */
#define ODE_R5F_REG_ADC_IC_VDC          0x0024u /* RO: [11:0]=ic, [27:16]=vdc */
#define ODE_R5F_REG_ENC_THETA           0x0028u /* RO: [11:0]=theta_m, [27:16]=theta_e, [30]=idx, [31]=valid */
#define ODE_R5F_REG_ENC_OMEGA           0x002Cu /* RO: Signed Q16.16 mechanical speed [rad/s] */
#define ODE_R5F_REG_SENSOR_SEQ          0x0030u /* RO: Monotonic sensor snapshot sequence count */
#define ODE_R5F_REG_PWM_CARRIER         0x0034u /* RO: [15:0]=carrier count, [31:16]=period cycles */
#define ODE_R5F_REG_NN_TEMP             0x0038u /* RO: [15:0]=T_mag_nn (Q8.7), [31:16]=T_wnd_nn (Q8.7) */
#define ODE_R5F_REG_NN_DERATE           0x003Cu /* RO: [15:0]=derate scale (Q0.16), [31:16]=NN status */

/* Double-buffered PWM duties, safety gate control, and watchdog feed */
#define ODE_R5F_REG_PWM_DUTY_A          0x0040u /* RW: [15:0] Q0.16 phase-A shadow duty */
#define ODE_R5F_REG_PWM_DUTY_B          0x0044u /* RW: [15:0] Q0.16 phase-B shadow duty */
#define ODE_R5F_REG_PWM_DUTY_C          0x0048u /* RW: [15:0] Q0.16 phase-C shadow duty */
#define ODE_R5F_REG_PWM_CTRL            0x004Cu /* RW: ODE_PWM_CTRL_* */
#define ODE_R5F_REG_PWM_COMMIT          0x0050u /* WO: ODE_PWM_COMMIT_* (stages duties + feeds WDOG) */
#define ODE_R5F_REG_WDOG_FEED           0x0054u /* WO: Non-zero write feeds watchdog (rec: ODE_WDOG_FEED_KEY) */
#define ODE_R5F_REG_PWM_ACTIVE_AB       0x0058u /* RO: [15:0]=active duty A, [31:16]=active duty B */
#define ODE_R5F_REG_FAULT_CLR           0x005Cu /* WO: W1C for ODE_STAT_OCP/WDOG/FOC_MISS */

#define ODE_PWM_CTRL_GATE_EN            (1u << 0) /* Shadow inverter gate enable (forces WDOG armed) */
#define ODE_PWM_CTRL_IMMEDIATE          (1u << 1) /* Apply shadow immediately on COMMIT (bypass reload sync) */
#define ODE_PWM_CTRL_WDOG_ARM           (1u << 2) /* Explicitly arm watchdog */
#define ODE_PWM_CTRL_SNAP_LIVE          (1u << 3) /* Bypass pwm_irq_in snapshot latch (live wires) */

#define ODE_PWM_COMMIT_APPLY            (1u << 0) /* Stage shadow PWM duties + gate_en AND feed WDOG */
#define ODE_PWM_COMMIT_WDOG_FEED        (1u << 1) /* Feed watchdog without modifying staged duties */

/* ISR Latency & Execution Histogram Writers */
#define ODE_R5F_REG_HIST_ISR_LAT        0x0060u /* WO: Push explicit cycle count into hist_isr_lat */
#define ODE_R5F_REG_HIST_ISR_EXEC       0x0064u /* WO: Push explicit cycle count into hist_isr_exec */
#define ODE_R5F_REG_ISR_MARK            0x0068u /* WO: bit 0=ENTER (auto lat), bit 1=EXIT (auto exec) */
#define ODE_R5F_REG_LAST_ISR_LAT        0x006Cu /* RO: Last recorded hist_isr_lat sample [PL cycles] */
#define ODE_R5F_REG_LAST_ISR_EXEC       0x0070u /* RO: Last recorded hist_isr_exec sample [PL cycles] */
#define ODE_R5F_REG_PWM_COMMIT_CNT      0x0074u /* RO: Monotonic committed PWM frame count */
#define ODE_R5F_REG_PWM_ACTIVE_C        0x0078u /* RO: [15:0]=active duty C, [16]=effective gate_en */

#define ODE_ISR_MARK_ENTER              (1u << 0)
#define ODE_ISR_MARK_EXIT               (1u << 1)

/* Packed sensor field extraction helpers */
#define ODE_UNPACK_LO12(reg)            ((uint16_t)((uint32_t)(reg) & 0x0FFFu))
#define ODE_UNPACK_HI12(reg)            ((uint16_t)(((uint32_t)(reg) >> 16) & 0x0FFFu))
#define ODE_UNPACK_LO16_S(reg)          ((int16_t)((uint32_t)(reg) & 0xFFFFu))
#define ODE_UNPACK_HI16_S(reg)          ((int16_t)(((uint32_t)(reg) >> 16) & 0xFFFFu))
#define ODE_UNPACK_LO16_U(reg)          ((uint16_t)((uint32_t)(reg) & 0xFFFFu))
#define ODE_UNPACK_HI16_U(reg)          ((uint16_t)(((uint32_t)(reg) >> 16) & 0xFFFFu))

/* ============================================================================
 * Standard Vitis HLS s_axilite Control Block (Shared by HIL & NN Cores)
 * ============================================================================ */
#define ODE_HLS_REG_AP_CTRL             0x0000u
#define ODE_HLS_REG_GIE                 0x0004u
#define ODE_HLS_REG_IER                 0x0008u
#define ODE_HLS_REG_ISR                 0x000Cu

#define ODE_HLS_AP_START                (1u << 0)
#define ODE_HLS_AP_DONE                 (1u << 1)
#define ODE_HLS_AP_IDLE                 (1u << 2)
#define ODE_HLS_AP_READY                (1u << 3)
#define ODE_HLS_AP_AUTO_RESTART         (1u << 7)

/* ============================================================================
 * Aperture 3: ODE_FPD_HIL_BASE (0xA0020000, Vitis HLS ode_hil_plant)
 * ============================================================================ */
/* Trace DMA Ring Control (128-bit HP AXI burst writer for 32-byte OdeTraceSample) */
#define ODE_HIL_REG_TRACE_ADDR_LO       0x0010u /* RW: 64-bit CMA DDR physical base low (32B aligned) */
#define ODE_HIL_REG_TRACE_ADDR_HI       0x0014u /* RW: 64-bit CMA DDR physical base high */
#define ODE_HIL_REG_TRACE_CAPACITY      0x001Cu /* RW: Ring capacity [OdeTraceSample records, power of 2] */
#define ODE_HIL_REG_TRACE_CTRL          0x0024u /* RW: ODE_TRACE_CTRL_* */
#define ODE_HIL_REG_TRACE_WR_IDX        0x002Cu /* RO: Monotonic DMA records written to DDR */
#define ODE_HIL_REG_TRACE_DROPPED       0x0034u /* RO: Dropped DMA trace records counter */
#define ODE_HIL_REG_TRACE_TS_HI16       0x003Cu /* RO: [15:0] top 16 bits of time64_out[63:48] */

#define ODE_TRACE_CTRL_ENABLE           (1u << 0)
#define ODE_TRACE_CTRL_RING_WRAP        (1u << 1)
#define ODE_TRACE_CTRL_RESET_PTR        (1u << 2)
#define ODE_TRACE_CTRL_DECIM_SHIFT      8u
#define ODE_TRACE_CTRL_DECIM_MASK       (0xFFu << ODE_TRACE_CTRL_DECIM_SHIFT)
#define ODE_TRACE_CTRL_TRIG_SHIFT       16u
#define ODE_TRACE_CTRL_TRIG_MASK        (0x0Fu << ODE_TRACE_CTRL_TRIG_SHIFT)

/* HIL Plant Configuration, Load Torque, Safety & OCP Reset */
#define ODE_HIL_REG_CTRL                0x0040u /* RW: ODE_HIL_CTRL_* */
#define ODE_HIL_REG_STEP_CYCLES         0x0048u /* RW: PL cycles per HIL step (default 143) */
#define ODE_HIL_REG_PWM_PERIOD          0x0050u /* RW: PL cycles per PWM period (default 7143) */
#define ODE_HIL_REG_DEADTIME_CYC        0x0058u /* RW: Inverter dead-time [PL cycles] */
#define ODE_HIL_REG_OCP_LIMIT           0x0060u /* RW: Hardware OCP phase current limit (Q16.16 [A]) */
#define ODE_HIL_REG_VDC_NOM             0x0068u /* RW: Nominal DC-link voltage (Q16.16 [V]) */
#define ODE_HIL_REG_RS_MOHM             0x0070u /* RW: Stator resistance R_s(T_ref) (Q16.16 [mOhm]) */
#define ODE_HIL_REG_LD_UH               0x0078u /* RW: d-axis inductance L_d (Q16.16 [uH]) */
#define ODE_HIL_REG_LQ_UH               0x0080u /* RW: q-axis inductance L_q (Q16.16 [uH]) */
#define ODE_HIL_REG_PSI_F_MWB           0x0088u /* RW: Magnet flux linkage psi_f(T_ref) (Q16.16 [mWb]) */
#define ODE_HIL_REG_INERTIA_GM2         0x0090u /* RW: Rotor inertia J (Q16.16 [g*m^2 = 1e-3 kg*m^2]) */
#define ODE_HIL_REG_FRICTION_MNMS       0x0098u /* RW: Viscous damping B (Q16.16 [mN*m*s/rad]) */
#define ODE_HIL_REG_POLE_PAIRS          0x00A0u /* RW: Magnetic pole pairs p (uint32_t) */
#define ODE_HIL_REG_LOAD_TORQUE         0x00A8u /* RW: External mechanical load torque T_L (Q16.16 [N*m]) */
#define ODE_HIL_REG_AMB_TEMP            0x00B0u /* RW: Ambient/coolant temperature T_amb (Q8.8 [deg C]) */

#define ODE_HIL_CTRL_RUN                (1u << 0) /* Enable HIL physics stepping */
#define ODE_HIL_CTRL_RESET_STATE        (1u << 1) /* Reset electrical/mechanical/thermal states */
#define ODE_HIL_CTRL_OCP_RESET          (1u << 2) /* Clear latched hardware OCP trip (when |i| < limit) */
#define ODE_HIL_CTRL_DEADTIME_EN        (1u << 3) /* Enable inverter dead-time + freewheel nonlinearity */
#define ODE_HIL_CTRL_SAT_EN             (1u << 4) /* Enable magnetic saturation / cross-coupling LUT */
#define ODE_HIL_CTRL_THERMAL_EN         (1u << 5) /* Enable coupled rotor/stator thermal network */
#define ODE_HIL_CTRL_NOISE_EN           (1u << 6) /* Enable 12-bit ADC quantization + LFSR noise */

/* Fault Injection Parameters */
#define ODE_HIL_REG_FAULT_MASK          0x00B8u /* RW: ODE_FAULT_* bitmask */
#define ODE_HIL_REG_FAULT_I_OFFSET      0x00C0u /* RW: Injected current sensor offset (Q16.16 [A]) */
#define ODE_HIL_REG_FAULT_I_GAIN        0x00C8u /* RW: Injected current sensor gain (Q16.16, 1.0=0x10000) */
#define ODE_HIL_REG_FAULT_VDC_SCALE     0x00D0u /* RW: Injected V_dc sag multiplier (Q16.16) */
#define ODE_HIL_REG_FAULT_PARAM_PCT     0x00D8u /* RW: Packed signed int8 % deltas: [7:0]Rs [15:8]Ld [23:16]Lq [31:24]Psi */

/* Ground-Truth Plant Telemetry Readback (RO) */
#define ODE_HIL_REG_STATUS              0x00E0u /* RO: ODE_STAT_* + active fault mask in [23:16] */
#define ODE_HIL_REG_STEP_COUNT          0x00E8u /* RO: Wrapping count of completed HIL steps */
#define ODE_HIL_REG_LAST_STEP_CYC       0x00F0u /* RO: Measured PL cycle duration of last HIL step */
#define ODE_HIL_REG_TRUE_IA             0x00F8u /* RO: True phase-A current (Q16.16 [A]) */
#define ODE_HIL_REG_TRUE_IB             0x0100u /* RO: True phase-B current (Q16.16 [A]) */
#define ODE_HIL_REG_TRUE_IC             0x0108u /* RO: True phase-C current (Q16.16 [A]) */
#define ODE_HIL_REG_TRUE_VDC            0x0110u /* RO: True DC-link voltage (Q16.16 [V]) */
#define ODE_HIL_REG_TRUE_ID             0x0118u /* RO: True d-axis current (Q16.16 [A]) */
#define ODE_HIL_REG_TRUE_IQ             0x0120u /* RO: True q-axis current (Q16.16 [A]) */
#define ODE_HIL_REG_TRUE_TE             0x0128u /* RO: True electromagnetic torque (Q16.16 [N*m]) */
#define ODE_HIL_REG_TRUE_OMEGA          0x0130u /* RO: True mechanical speed (Q16.16 [rad/s]) */
#define ODE_HIL_REG_TRUE_THETA_E        0x0138u /* RO: [15:0] True electrical angle (Q0.16 turns) */
#define ODE_HIL_REG_TRUE_T_MAG          0x0140u /* RO: True rotor magnet temperature (signed Q8.8 [deg C]) */
#define ODE_HIL_REG_TRUE_T_WND          0x0148u /* RO: True stator winding temperature (signed Q8.8 [deg C]) */
#define ODE_HIL_REG_TRUE_LOSS_W         0x0150u /* RO: True total electrical/switching loss (Q16.16 [W]) */

/* ============================================================================
 * Aperture 4: ODE_FPD_NN_BASE (0xA0030000, Vitis HLS ode_nn_temp)
 * ============================================================================ */
#define ODE_NN_REG_CTRL                 0x0010u /* RW: ODE_NN_CTRL_* */
#define ODE_NN_REG_T_WARN_MAG           0x0018u /* RW: Magnet derate onset temp (signed Q8.8 [deg C]) */
#define ODE_NN_REG_T_CRIT_MAG           0x0020u /* RW: Magnet cutoff temp (signed Q8.8 [deg C]) */
#define ODE_NN_REG_T_WARN_WND           0x0028u /* RW: Winding derate onset temp (signed Q8.8 [deg C]) */
#define ODE_NN_REG_T_CRIT_WND           0x0030u /* RW: Winding cutoff temp (signed Q8.8 [deg C]) */
#define ODE_NN_REG_MODEL_HASH_LO        0x0038u /* RO: Model/weights SHA-256 fingerprint bits [31:0] */
#define ODE_NN_REG_MODEL_HASH_HI        0x0040u /* RO: Model/weights SHA-256 fingerprint bits [63:32] */

/* Host-Driven Feature Inputs (when ODE_NN_CTRL_HOST_INPUT=1 for golden vector tests) */
#define ODE_NN_REG_IN_ID                0x0048u /* RW: Feature input i_d (Q16.16 [A]) */
#define ODE_NN_REG_IN_IQ                0x0050u /* RW: Feature input i_q (Q16.16 [A]) */
#define ODE_NN_REG_IN_UD                0x0058u /* RW: Feature input u_d (Q16.16 [V]) */
#define ODE_NN_REG_IN_UQ                0x0060u /* RW: Feature input u_q (Q16.16 [V]) */
#define ODE_NN_REG_IN_OMEGA             0x0068u /* RW: Feature input omega_m (Q16.16 [rad/s]) */
#define ODE_NN_REG_IN_VDC               0x0070u /* RW: Feature input V_dc (Q16.16 [V]) */
#define ODE_NN_REG_IN_T_AMB             0x0078u /* RW: Feature input T_amb (signed Q8.8 [deg C]) */

/* Inference Outputs, Latency & Thermal Derating Status */
#define ODE_NN_REG_T_MAG_EST            0x0080u /* RO: Estimated magnet temp (signed Q8.8 [deg C]) */
#define ODE_NN_REG_T_WND_EST            0x0088u /* RO: Estimated winding temp (signed Q8.8 [deg C]) */
#define ODE_NN_REG_DERATE_SCALE         0x0090u /* RO: [15:0] Q0.16 torque/current limit scale */
#define ODE_NN_REG_DERATE_STATUS        0x0098u /* RO: ODE_NN_STAT_* bitmask */
#define ODE_NN_REG_LATENCY_CYC          0x00A0u /* RO: Last NN inference latency [PL cycles] */
#define ODE_NN_REG_LATENCY_MAX          0x00A8u /* RO: Peak NN inference latency [PL cycles] */
#define ODE_NN_REG_INFER_COUNT          0x00B0u /* RO: Wrapping total NN inference counter */

#define ODE_NN_CTRL_ENABLE              (1u << 0)
#define ODE_NN_CTRL_RESET_STATE         (1u << 1)
#define ODE_NN_CTRL_DERATE_EN           (1u << 2)
#define ODE_NN_CTRL_HOST_INPUT          (1u << 3)

#define ODE_NN_STAT_READY               (1u << 0)
#define ODE_NN_STAT_MAG_WARN            (1u << 1)
#define ODE_NN_STAT_MAG_CRIT            (1u << 2)
#define ODE_NN_STAT_WND_WARN            (1u << 3)
#define ODE_NN_STAT_WND_CRIT            (1u << 4)
#define ODE_NN_STAT_DERATING            (1u << 5)

/* ============================================================================
 * 32-Byte Trace DMA Record (Exact 2 x 128-Bit HP AXI Beats)
 * ============================================================================
 * Note on packing: A 48-bit PL cycle counter (ts_cyc_lo + ts_cyc_hi = 6 bytes,
 * 22.8 days continuous span at 142.857 MHz; combine with ODE_HIL_REG_TRACE_TS_HI16
 * for full 64-bit 4,090-year epoch) preserves all 12 physical channels at full
 * 16-bit resolution plus gate_bits and fault_bits inside exact 32 bytes with
 * natural field alignment (zero padding, zero unaligned accesses).
 */
typedef struct {
    /* 128-bit HP AXI Beat 0 (bytes 0..15) */
    uint32_t ts_cyc_lo;   /* [0..3]   PL cycle counter bits [31:0]  (7.000 ns/tick) */
    uint16_t ts_cyc_hi;   /* [4..5]   PL cycle counter bits [47:32] (22.8-day span) */
    uint8_t  gate_bits;   /* [6]      [5:0]=inverter 6-switch gates, [6]=gate_en, [7]=ocp */
    uint8_t  fault_bits;  /* [7]      Active ODE_FAULT_* bitmask */
    int16_t  ia;          /* [8..9]   True phase-A current (Q9.6 [A], +/-512 A) */
    int16_t  ib;          /* [10..11] True phase-B current (Q9.6 [A], +/-512 A) */
    int16_t  ic;          /* [12..13] True phase-C current (Q9.6 [A], +/-512 A) */
    int16_t  vdc;         /* [14..15] True DC-link voltage (Q10.5 [V], +/-1024 V) */

    /* 128-bit HP AXI Beat 1 (bytes 16..31) */
    uint16_t theta_true;  /* [16..17] True electrical angle (Q0.16 turns, 0..2*pi) */
    uint16_t theta_est;   /* [18..19] Estimated electrical angle (Q0.16 turns) */
    uint16_t pwm_carrier; /* [20..21] Active PWM triangle carrier count [PL cycles] */
    int16_t  id;          /* [22..23] True d-axis current (Q9.6 [A]) */
    int16_t  iq;          /* [24..25] True q-axis current (Q9.6 [A]) */
    int16_t  te;          /* [26..27] True electromagnetic torque (Q9.6 [N*m]) */
    int16_t  t_mag_true;  /* [28..29] True magnet temperature (Q8.7 [deg C], -256..+255.99 C) */
    int16_t  t_mag_nn;    /* [30..31] NN-estimated magnet temp (Q8.7 [deg C]) */
} OdeTraceSample;

ODE_STATIC_ASSERT(sizeof(OdeTraceSample) == 32u, OdeTraceSample_must_be_32_bytes);

static inline uint64_t ode_trace_sample_ts64(const OdeTraceSample *s, uint16_t epoch_hi16) {
    return ((uint64_t)epoch_hi16 << 48) | ((uint64_t)s->ts_cyc_hi << 32) | (uint64_t)s->ts_cyc_lo;
}

#ifdef __cplusplus
}
#endif

#endif /* ODE_REGS_H */
