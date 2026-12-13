// SPDX-License-Identifier: MIT
#ifndef OD_CPU_FILTERS_H
#define OD_CPU_FILTERS_H

#include <stdint.h>
#ifndef OCEAN_DRIVE_FILTERS_H
#include "../common/fpga_filter_regs.h"
#endif

#ifndef OD_MAX_SRC_W
#define OD_MAX_SRC_W       1280u
#endif
#ifndef OD_MAX_SRC_H
#define OD_MAX_SRC_H       720u
#endif
#ifndef OD_TILE_ROW_BEATS
#define OD_TILE_ROW_BEATS  80u
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Bit-exact C99 CPU reference model for hardware/hls/ocean_drive_filters.cpp.
 *
 * Parameters mirror the AXI-Lite registers and m_axi buffers of ocean_drive_filters:
 *   src_mem     - input RGBA/BGRA pixel buffer (uint32_t per pixel)
 *   dst_mem     - output 640x360 (2x2 atlas) or 1280x180 (1x4 strip) buffer
 *   src_w/h     - source frame dimensions in pixels
 *   src_stride  - source row stride in bytes (0 uses default width * 4)
 *   dst_stride  - destination row stride in bytes (0 uses default atlas/strip * 4)
 *   mode        - bitmask of OD_MODE_* flags
 *   sobel_cfg   - Sobel threshold, Q4 gain, neon enable (OD_PACK_SOBEL)
 *   conv_cfg    - 3x3 convolution preset, offset, rshift (OD_PACK_CONV)
 *   conv_k0..k2 - custom 3x3 signed 8-bit kernel weights when preset == 3
 *   nv_cfg      - night-vision / synthwave scanline, qshift, mode (OD_PACK_NV)
 *   num_threads - worker thread count (<=1 single-threaded, >1 POSIX pthreads)
 *
 * Returns 0 on success, -1 on invalid arguments or allocation/thread error.
 */
int od_cpu_filters_run(
    const uint32_t *src_mem,
    uint32_t       *dst_mem,
    uint32_t        src_w,
    uint32_t        src_h,
    uint32_t        src_stride,
    uint32_t        dst_stride,
    uint32_t        mode,
    uint32_t        sobel_cfg,
    uint32_t        conv_cfg,
    uint32_t        conv_k0,
    uint32_t        conv_k1,
    uint32_t        conv_k2,
    uint32_t        nv_cfg,
    int             num_threads
);

#ifdef __cplusplus
}
#endif

#endif /* OD_CPU_FILTERS_H */
