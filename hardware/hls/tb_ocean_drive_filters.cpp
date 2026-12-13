// SPDX-License-Identifier: MIT
#include "ocean_drive_filters.h"
#ifdef OD_WITH_CPU_REF
#include "cpu_filters.h"
#endif
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static int load_ppm(const char *path, int *out_w, int *out_h, std::vector<uint8_t> &rgb) {
    FILE *fp = std::fopen(path, "rb");
    if (!fp) return -1;
    char magic[4] = {0};
    if (std::fscanf(fp, "%2s", magic) != 1 || std::strcmp(magic, "P6") != 0) {
        std::fclose(fp);
        return -1;
    }
    int c = std::fgetc(fp);
    while (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '#') {
        if (c == '#') {
            while ((c = std::fgetc(fp)) != '\n' && c != EOF) {}
        } else {
            c = std::fgetc(fp);
        }
    }
    if (c != EOF) std::ungetc(c, fp);

    int w = 0, h = 0, maxv = 0;
    if (std::fscanf(fp, "%d %d %d", &w, &h, &maxv) != 3 || w <= 0 || h <= 0 || maxv != 255) {
        std::fclose(fp);
        return -1;
    }
    std::fgetc(fp); /* single whitespace byte before binary payload */
    rgb.resize((size_t)w * (size_t)h * 3u);
    if (std::fread(rgb.data(), 1, rgb.size(), fp) != rgb.size()) {
        std::fclose(fp);
        return -1;
    }
    std::fclose(fp);
    *out_w = w;
    *out_h = h;
    return 0;
}

static int save_atlas_ppm(const char *path, int w, int h, const ap_uint<128> *beats) {
    FILE *fp = std::fopen(path, "wb");
    if (!fp) return -1;
    std::fprintf(fp, "P6\n%d %d\n255\n", w, h);
    int row_beats = w / 4;
    std::vector<uint8_t> row((size_t)w * 3u);
    for (int y = 0; y < h; ++y) {
        for (int b = 0; b < row_beats; ++b) {
            ap_uint<128> word = beats[(size_t)y * (size_t)row_beats + (size_t)b];
            for (int k = 0; k < 4; ++k) {
                uint32_t px = (uint32_t)word.range(k * 32 + 31, k * 32);
                int x = b * 4 + k;
                row[(size_t)x * 3u + 0u] = (uint8_t)(px & 0xFFu);
                row[(size_t)x * 3u + 1u] = (uint8_t)((px >> 8) & 0xFFu);
                row[(size_t)x * 3u + 2u] = (uint8_t)((px >> 16) & 0xFFu);
            }
        }
        std::fwrite(row.data(), 1, row.size(), fp);
    }
    std::fclose(fp);
    return 0;
}

static int check_tile_active(const ap_uint<128> *atlas, int atlas_beats, int tx, int ty, const char *name) {
    int bx0 = tx / 4;
    uint32_t first_px = 0;
    int diffs = 0;
    uint64_t sum = 0;
    for (int y = 0; y < (int)OD_TILE_H; ++y) {
        for (int b = 0; b < (int)OD_TILE_ROW_BEATS; ++b) {
            ap_uint<128> w = atlas[(size_t)(ty + y) * (size_t)atlas_beats + (size_t)(bx0 + b)];
            for (int k = 0; k < 4; ++k) {
                uint32_t px = (uint32_t)w.range(k * 32 + 31, k * 32) & 0x00FFFFFFu;
                if (y == 0 && b == 0 && k == 0) first_px = px;
                if (px != first_px) diffs++;
                sum += (px & 0xFFu) + ((px >> 8) & 0xFFu) + ((px >> 16) & 0xFFu);
            }
        }
    }
    std::printf("[csim] Tile %-14s unique_diffs=%d luma_sum=%llu\n",
                name, diffs, (unsigned long long)sum);
    return (diffs > 100 && sum > 10000ULL) ? 0 : -1;
}

#ifdef OD_WITH_CPU_REF
static std::vector<uint32_t> beats_to_u32(const std::vector<ap_uint<128>> &beats) {
    std::vector<uint32_t> out(beats.size() * 4u, 0u);
    for (size_t b = 0; b < beats.size(); ++b) {
        for (int k = 0; k < 4; ++k) {
            out[b * 4u + (size_t)k] = (uint32_t)beats[b].range(k * 32 + 31, k * 32);
        }
    }
    return out;
}

static int verify_cpu_ref(
    const char *label,
    const std::vector<ap_uint<128>> &src_beats,
    const std::vector<ap_uint<128>> &hls_dst_beats,
    uint32_t src_w,
    uint32_t src_h,
    uint32_t src_stride,
    uint32_t dst_stride,
    uint32_t mode,
    uint32_t sobel_cfg,
    uint32_t conv_cfg,
    uint32_t conv_k0,
    uint32_t conv_k1,
    uint32_t conv_k2,
    uint32_t nv_cfg
) {
    std::vector<uint32_t> cpu_src = beats_to_u32(src_beats);
    std::vector<uint32_t> hls_dst = beats_to_u32(hls_dst_beats);
    std::vector<uint32_t> cpu_dst_1t(hls_dst.size(), 0u);
    std::vector<uint32_t> cpu_dst_4t(hls_dst.size(), 0u);

    if (od_cpu_filters_run(cpu_src.data(), cpu_dst_1t.data(),
                           src_w, src_h, src_stride, dst_stride, mode,
                           sobel_cfg, conv_cfg, conv_k0, conv_k1, conv_k2, nv_cfg, 1) != 0) {
        std::fprintf(stderr, "[csim] CPU ref 1T failed to run for %s\n", label);
        return -1;
    }
    if (od_cpu_filters_run(cpu_src.data(), cpu_dst_4t.data(),
                           src_w, src_h, src_stride, dst_stride, mode,
                           sobel_cfg, conv_cfg, conv_k0, conv_k1, conv_k2, nv_cfg, 4) != 0) {
        std::fprintf(stderr, "[csim] CPU ref 4T failed to run for %s\n", label);
        return -1;
    }

    const size_t nbytes = hls_dst.size() * sizeof(uint32_t);
    if (std::memcmp(hls_dst.data(), cpu_dst_1t.data(), nbytes) != 0) {
        for (size_t i = 0; i < hls_dst.size(); ++i) {
            if (hls_dst[i] != cpu_dst_1t[i]) {
                std::fprintf(stderr,
                             "[csim] BIT-EXACT MISMATCH %s (HLS vs CPU 1T) at px %zu: hls=0x%08x cpu1t=0x%08x\n",
                             label, i, hls_dst[i], cpu_dst_1t[i]);
                break;
            }
        }
        return -1;
    }
    if (std::memcmp(hls_dst.data(), cpu_dst_4t.data(), nbytes) != 0) {
        for (size_t i = 0; i < hls_dst.size(); ++i) {
            if (hls_dst[i] != cpu_dst_4t[i]) {
                std::fprintf(stderr,
                             "[csim] BIT-EXACT MISMATCH %s (HLS vs CPU 4T) at px %zu: hls=0x%08x cpu4t=0x%08x\n",
                             label, i, hls_dst[i], cpu_dst_4t[i]);
                break;
            }
        }
        return -1;
    }
    std::printf("[csim] CPU ref %-14s HLS == CPU(1T) == CPU(4T) bit-exact (memcmp=0, %zu bytes)\n",
                label, nbytes);
    return 0;
}
#endif

int main() {
    int w = 0, h = 0;
    std::vector<uint8_t> rgb;
    if (load_ppm("test_frame_1280x720.ppm", &w, &h, rgb) != 0 ||
        w != (int)OD_MAX_SRC_W || h != (int)OD_MAX_SRC_H) {
        std::fprintf(stderr, "Failed to load test_frame_1280x720.ppm (1280x720 P6)\n");
        return 1;
    }

    const size_t src_beats = (OD_MAX_SRC_W * OD_MAX_SRC_H) / 4u;
    const size_t dst_beats = (640u * 360u) / 4u;
    std::vector<ap_uint<128>> src_mem(src_beats, 0);
    std::vector<ap_uint<128>> dst_mem(dst_beats, 0);

    for (size_t b = 0; b < src_beats; ++b) {
        ap_uint<128> word = 0;
        for (int k = 0; k < 4; ++k) {
            size_t pi = (b * 4u + (size_t)k) * 3u;
            uint32_t px = 0xFF000000u
                        | ((uint32_t)rgb[pi + 2u] << 16)
                        | ((uint32_t)rgb[pi + 1u] << 8)
                        | (uint32_t)rgb[pi + 0u];
            word.range(k * 32 + 31, k * 32) = px;
        }
        src_mem[b] = word;
    }

    volatile uint32_t hw_timer = 1000u;
    uint32_t cycle_count = 0u;

    /* Test 1: 1280x720 -> 320x180 4x4 downscale + 4 parallel filters -> 640x360 atlas */
    ocean_drive_filters(
        src_mem.data(), dst_mem.data(),
        OD_MAX_SRC_W, OD_MAX_SRC_H, OD_MAX_SRC_W * 4u, 640u * 4u,
        OD_MODE_DOWNSCALE_4X,
        OD_DEFAULT_SOBEL_CFG, OD_DEFAULT_CONV_CFG, 0u, 0u, 0u, OD_DEFAULT_NV_CFG,
        &hw_timer, &cycle_count
    );

    if (save_atlas_ppm("csim_atlas_640x360.ppm", 640, 360, dst_mem.data()) != 0) {
        std::fprintf(stderr, "Failed to save csim_atlas_640x360.ppm\n");
        return 1;
    }

    int err = 0;
    err |= check_tile_active(dst_mem.data(), 160,   0,   0, "Sobel Neon");
    err |= check_tile_active(dst_mem.data(), 160, 320,   0, "Thermal LUT");
    err |= check_tile_active(dst_mem.data(), 160,   0, 180, "Emboss 3x3");
    err |= check_tile_active(dst_mem.data(), 160, 320, 180, "NightVision");
#ifdef OD_WITH_CPU_REF
    err |= verify_cpu_ref(
        "Test1_1280x720", src_mem, dst_mem,
        OD_MAX_SRC_W, OD_MAX_SRC_H, OD_MAX_SRC_W * 4u, 640u * 4u,
        OD_MODE_DOWNSCALE_4X,
        OD_DEFAULT_SOBEL_CFG, OD_DEFAULT_CONV_CFG, 0u, 0u, 0u, OD_DEFAULT_NV_CFG
    );
#endif

    /* Test 2: Direct 320x180 input mode with BGRA swap + FLIP_Y */
    std::vector<ap_uint<128>> src_320((OD_TILE_W * OD_TILE_H) / 4u, 0);
    for (uint32_t y = 0; y < OD_TILE_H; ++y) {
        for (uint32_t b = 0; b < OD_TILE_ROW_BEATS; ++b) {
            ap_uint<128> word = 0;
            for (int k = 0; k < 4; ++k) {
                uint32_t sx = (b * 4u + (uint32_t)k) * 4u;
                uint32_t sy = y * 4u;
                size_t pi = ((size_t)sy * OD_MAX_SRC_W + (size_t)sx) * 3u;
                uint32_t px = 0xFF000000u
                            | ((uint32_t)rgb[pi + 0u] << 16) /* B in BGRA byte 2 = R */
                            | ((uint32_t)rgb[pi + 1u] << 8)
                            | (uint32_t)rgb[pi + 2u];
                word.range(k * 32 + 31, k * 32) = px;
            }
            src_320[y * OD_TILE_ROW_BEATS + b] = word;
        }
    }
    std::fill(dst_mem.begin(), dst_mem.end(), 0);
    ocean_drive_filters(
        src_320.data(), dst_mem.data(),
        OD_TILE_W, OD_TILE_H, OD_TILE_W * 4u, 640u * 4u,
        OD_MODE_BGRA_SWAP | OD_MODE_FLIP_Y,
        OD_DEFAULT_SOBEL_CFG, 0x00000001u /* Sharpen */, 0u, 0u, 0u,
        0x00010220u /* Synthwave retro */,
        &hw_timer, &cycle_count
    );
    err |= check_tile_active(dst_mem.data(), 160,   0,   0, "Direct Sobel");
    err |= check_tile_active(dst_mem.data(), 160, 320, 180, "Retro Synth");
#ifdef OD_WITH_CPU_REF
    err |= verify_cpu_ref(
        "Test2_320x180", src_320, dst_mem,
        OD_TILE_W, OD_TILE_H, OD_TILE_W * 4u, 640u * 4u,
        OD_MODE_BGRA_SWAP | OD_MODE_FLIP_Y,
        OD_DEFAULT_SOBEL_CFG, 0x00000001u, 0u, 0u, 0u, 0x00010220u
    );
#endif

    if (err != 0) {
        std::fprintf(stderr, "C-SIM tile verification FAILED!\n");
        return 1;
    }
    std::printf("[csim] ALL TESTS PASSED!\n");
    return 0;
}
