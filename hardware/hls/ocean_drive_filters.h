// SPDX-License-Identifier: MIT
#ifndef OCEAN_DRIVE_FILTERS_H
#define OCEAN_DRIVE_FILTERS_H

#include <ap_int.h>
#include <hls_stream.h>
#include <stdint.h>

#define OD_TILE_W          320u
#define OD_TILE_H          180u
#define OD_MAX_SRC_W       1280u
#define OD_MAX_SRC_H       720u
#define OD_TILE_ROW_BEATS  80u   /* 320 pixels / 4 pixels per 128-bit beat */

/* Mode register bitflags */
#define OD_MODE_DOWNSCALE_4X  (1u << 0) /* 1280x720 -> 320x180 via 4x4 box filter */
#define OD_MODE_BGRA_SWAP     (1u << 1) /* Swap R and B channels (BGRA <-> RGBA) */
#define OD_MODE_STRIP_1X4     (1u << 2) /* 0: 640x360 2x2 atlas, 1: 1280x180 1x4 strip */
#define OD_MODE_FLIP_Y        (1u << 3) /* Read source rows bottom-up (OpenGL origin) */

/* Default filter parameter packings */
#define OD_DEFAULT_SOBEL_CFG  0x00011824u /* thresh=36 (0x24), gain_q4=24 (0x18), neon=1 */
#define OD_DEFAULT_CONV_CFG   0x00008000u /* preset=0 (Emboss), offset=128 (0x80), rshift=0 */
#define OD_DEFAULT_NV_CFG     0x00000228u /* scanline=40 (0x28), qshift=2, mode=0 (NV) */

struct RgbPix {
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

void ocean_drive_filters(
    const ap_uint<128> *src_mem,
    ap_uint<128>       *dst_mem,
    uint32_t            src_w,
    uint32_t            src_h,
    uint32_t            src_stride,
    uint32_t            dst_stride,
    uint32_t            mode,
    uint32_t            sobel_cfg,
    uint32_t            conv_cfg,
    uint32_t            conv_k0,
    uint32_t            conv_k1,
    uint32_t            conv_k2,
    uint32_t            nv_cfg,
    volatile uint32_t  *hw_timer,
    uint32_t           *cycle_count
);

#endif /* OCEAN_DRIVE_FILTERS_H */
