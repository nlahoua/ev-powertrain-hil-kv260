// SPDX-License-Identifier: MIT
#ifndef FPGA_FILTER_REGS_H
#define FPGA_FILTER_REGS_H

/*
 * Exact AXI-Lite Register Map for ocean_drive_filters (KV260 PL Overlay)
 * Base Address on M_AXI_HPM0_FPD: 0xA0000000 (64 KB aperture, UIO name: "ocean_drive_filters")
 * Clock Domain: Routed clk_pl_0 = 142.857 MHz (7.000 ns period, ZynqMP PS PLL divider)
 *               vs. nominal 150 MHz (6.667 ns) Vitis HLS synthesis target.
 */

#define OD_FPGA_UIO_NAME        "ocean_drive_filters"
#define OD_FPGA_AXI_BASE        0xA0000000UL
#define OD_FPGA_AXI_SIZE        0x00010000UL
#define OD_FPGA_PL_CLK_HZ       142857143ULL

/* Standard Vitis HLS s_axilite control block (bundle=control) */
#define OD_REG_AP_CTRL          0x00u
#define OD_REG_GIE              0x04u
#define OD_REG_IER              0x08u
#define OD_REG_ISR              0x0Cu

#define OD_AP_START             (1u << 0)
#define OD_AP_DONE              (1u << 1)
#define OD_AP_IDLE              (1u << 2)
#define OD_AP_READY             (1u << 3)
#define OD_AP_AUTO_RESTART      (1u << 7)

/* Explicit offset=0x.. locked s_axilite scalar registers */
#define OD_REG_SRC_ADDR_LO      0x10u
#define OD_REG_SRC_ADDR_HI      0x14u
#define OD_REG_DST_ADDR_LO      0x1Cu
#define OD_REG_DST_ADDR_HI      0x20u
#define OD_REG_SRC_W            0x28u
#define OD_REG_SRC_H            0x30u
#define OD_REG_SRC_STRIDE       0x38u
#define OD_REG_DST_STRIDE       0x40u
#define OD_REG_MODE             0x48u
#define OD_REG_SOBEL_CFG        0x50u
#define OD_REG_CONV_CFG         0x58u
#define OD_REG_CONV_K0          0x60u
#define OD_REG_CONV_K1          0x68u
#define OD_REG_CONV_K2          0x70u
#define OD_REG_NV_CFG           0x78u
#define OD_REG_CYCLE_COUNT      0x80u
#define OD_REG_CYCLE_COUNT_CTRL 0x84u /* bit 0: ap_vld */

/* Image geometry & mode flags */
#define OD_TILE_W               320u
#define OD_TILE_H               180u
#define OD_ATLAS_W              640u
#define OD_ATLAS_H              360u

#define OD_MODE_DOWNSCALE_4X    (1u << 0) /* 1280x720 -> 320x180 4x4 hardware box filter */
#define OD_MODE_BGRA_SWAP       (1u << 1) /* Swap R/B bytes (BGRA/ARGB8888 <-> RGBA) */
#define OD_MODE_STRIP_1X4       (1u << 2) /* 0: 640x360 2x2 atlas, 1: 1280x180 1x4 strip */
#define OD_MODE_FLIP_Y          (1u << 3) /* Read source rows bottom-up (OpenGL origin) */

/* Parameter bitfield helpers */
#define OD_PACK_SOBEL(thresh, gain_q4, neon) \
    (((uint32_t)(thresh) & 0xFFu) | (((uint32_t)(gain_q4) & 0xFFu) << 8) | (((uint32_t)((neon) != 0)) << 16))

#define OD_PACK_CONV(preset, offset, rshift) \
    (((uint32_t)(preset) & 0x3u) | (((uint32_t)(offset) & 0xFFu) << 8) | (((uint32_t)(rshift) & 0xFu) << 16))

#define OD_PACK_NV(scan_amt, qshift, synth_mode) \
    (((uint32_t)(scan_amt) & 0xFFu) | (((uint32_t)(qshift) & 0x7u) << 8) | (((uint32_t)((synth_mode) != 0)) << 16))

#define OD_DEFAULT_SOBEL_CFG    OD_PACK_SOBEL(36, 24, 1)  /* 0x00011824: Ocean-Drive Neon */
#define OD_DEFAULT_CONV_CFG     OD_PACK_CONV(0, 128, 0)   /* 0x00008000: Emboss Relief */
#define OD_DEFAULT_NV_CFG       OD_PACK_NV(40, 2, 0)      /* 0x00000228: Phosphor Night-Vision */

#endif /* FPGA_FILTER_REGS_H */
