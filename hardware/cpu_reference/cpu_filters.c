// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "cpu_filters.h"

#include <pthread.h>
#include <stdlib.h>

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} OdRgbPix;

typedef struct {
    OdRgbPix base_img[OD_TILE_H][OD_TILE_W];
    uint8_t  luma_img[OD_TILE_H][OD_TILE_W];
} OdFilterScratch;

typedef struct {
    pthread_mutex_t mutex;
    pthread_cond_t  cond;
    int             count;
    int             trip_count;
    unsigned int    generation;
} OdBarrier;

typedef struct {
    /* Read/downscale config */
    const uint32_t *src_mem;
    uint32_t       *dst_mem;
    uint32_t        eff_h;
    uint32_t        src_stride_words;
    uint32_t        direct_beats;
    uint32_t        dst_words;
    int             downscale4x;
    int             bgra_swap;
    int             flip_y;
    int             strip_1x4;

    /* Filter configs */
    uint32_t        sobel_thresh;
    uint32_t        sobel_gain_q4;
    int             sobel_neon;

    uint32_t        thermal_lut[256];

    int8_t          conv_k[9];
    int32_t         conv_offset;
    uint32_t        conv_rshift;

    uint8_t         nv_scan_amt;
    uint8_t         nv_qmask;
    int             nv_synth_mode;

    OdFilterScratch *scratch;
    OdBarrier       *barrier;
} OdRunCtx;

typedef struct {
    const OdRunCtx *ctx;
    uint32_t        y_start;
    uint32_t        y_end;
} OdWorkerArg;

static inline uint8_t clamp_u8_i(int32_t v) {
    if (v < 0) return 0u;
    if (v > 255) return 255u;
    return (uint8_t)v;
}

/* ITU-R BT.601 fixed-point luma: (77*R + 150*G + 29*B + 128) >> 8 */
static inline uint8_t rgb_luma(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t y = (uint16_t)((uint16_t)r * 77u + (uint16_t)g * 150u + (uint16_t)b * 29u + 128u);
    return (uint8_t)(y >> 8);
}

static inline int8_t u8_to_i8(uint32_t v) {
    uint8_t u = (uint8_t)(v & 0xFFu);
    return (u < 128u) ? (int8_t)u : (int8_t)((int32_t)u - 256);
}

static inline uint32_t pack_rgba(OdRgbPix p) {
    return 0xFF000000u | ((uint32_t)p.b << 16) | ((uint32_t)p.g << 8) | (uint32_t)p.r;
}

/* Compute smooth 256-entry Ironbow / Inferno thermal heatmap entry */
static uint32_t ironbow_lut_entry(int i) {
    int r, g, b;
    if (i < 64) {
        r = 8   + ((96 - 8)   * i) / 64;
        g = 4   + ((14 - 4)   * i) / 64;
        b = 28  + ((128 - 28) * i) / 64;
    } else if (i < 128) {
        int t = i - 64;
        r = 96  + ((208 - 96) * t) / 64;
        g = 14  + ((52 - 14)  * t) / 64;
        b = 128 + ((52 - 128) * t) / 64;
    } else if (i < 192) {
        int t = i - 128;
        r = 208 + ((252 - 208) * t) / 64;
        g = 52  + ((168 - 52)  * t) / 64;
        b = 52  + ((20 - 52)   * t) / 64;
    } else {
        int t = i - 192;
        r = 252 + ((255 - 252) * t) / 63;
        g = 168 + ((252 - 168) * t) / 63;
        b = 20  + ((214 - 20)  * t) / 63;
    }
    return ((uint32_t)(r & 0xFF) << 16) | ((uint32_t)(g & 0xFF) << 8) | (uint32_t)(b & 0xFF);
}

static int od_barrier_init(OdBarrier *b, int trip_count) {
    if (pthread_mutex_init(&b->mutex, NULL) != 0) {
        return -1;
    }
    if (pthread_cond_init(&b->cond, NULL) != 0) {
        pthread_mutex_destroy(&b->mutex);
        return -1;
    }
    b->count = 0;
    b->trip_count = trip_count;
    b->generation = 0u;
    return 0;
}

static void od_barrier_destroy(OdBarrier *b) {
    pthread_cond_destroy(&b->cond);
    pthread_mutex_destroy(&b->mutex);
}

static void od_barrier_wait(OdBarrier *b) {
    pthread_mutex_lock(&b->mutex);
    unsigned int gen = b->generation;
    b->count++;
    if (b->count >= b->trip_count) {
        b->count = 0;
        b->generation++;
        pthread_cond_broadcast(&b->cond);
    } else {
        while (gen == b->generation) {
            pthread_cond_wait(&b->cond, &b->mutex);
        }
    }
    pthread_mutex_unlock(&b->mutex);
}

static void stage_read_downscale_rows(const OdRunCtx *ctx, uint32_t y_start, uint32_t y_end) {
    OdFilterScratch *sc = ctx->scratch;
    const uint32_t eff_h = ctx->eff_h;
    const uint32_t stride_words = ctx->src_stride_words;
    const int bgra_swap = ctx->bgra_swap;
    const int flip_y = ctx->flip_y;

    if (ctx->downscale4x) {
        for (uint32_t yo = y_start; yo < y_end; ++yo) {
            for (uint32_t bx = 0u; bx < OD_TILE_W; ++bx) {
                uint16_t tot_r = 0u, tot_g = 0u, tot_b = 0u;
                for (uint32_t sub_y = 0u; sub_y < 4u; ++sub_y) {
                    uint32_t y = yo * 4u + sub_y;
                    uint32_t yc = (y < eff_h) ? y : (eff_h - 1u);
                    uint32_t sy = flip_y ? (eff_h - 1u - yc) : yc;
                    uint32_t row_base = sy * stride_words + bx * 4u;

                    for (uint32_t k = 0u; k < 4u; ++k) {
                        uint32_t px = ctx->src_mem[row_base + k];
                        uint8_t c0 = (uint8_t)(px & 0xFFu);
                        uint8_t c1 = (uint8_t)((px >> 8) & 0xFFu);
                        uint8_t c2 = (uint8_t)((px >> 16) & 0xFFu);
                        uint8_t r  = bgra_swap ? c2 : c0;
                        uint8_t g  = c1;
                        uint8_t bl = bgra_swap ? c0 : c2;
                        tot_r = (uint16_t)(tot_r + r);
                        tot_g = (uint16_t)(tot_g + g);
                        tot_b = (uint16_t)(tot_b + bl);
                    }
                }
                OdRgbPix out;
                out.r = (uint8_t)(tot_r >> 4);
                out.g = (uint8_t)(tot_g >> 4);
                out.b = (uint8_t)(tot_b >> 4);
                sc->base_img[yo][bx] = out;
                sc->luma_img[yo][bx] = rgb_luma(out.r, out.g, out.b);
            }
        }
    } else {
        const uint32_t max_x = ctx->direct_beats * 4u;
        for (uint32_t y = y_start; y < y_end; ++y) {
            uint32_t yc = (y < eff_h) ? y : (eff_h - 1u);
            uint32_t sy = flip_y ? (eff_h - 1u - yc) : yc;
            uint32_t row_base = sy * stride_words;

            for (uint32_t x = 0u; x < OD_TILE_W; ++x) {
                uint32_t px = (x < max_x) ? ctx->src_mem[row_base + x] : 0u;
                uint8_t c0 = (uint8_t)(px & 0xFFu);
                uint8_t c1 = (uint8_t)((px >> 8) & 0xFFu);
                uint8_t c2 = (uint8_t)((px >> 16) & 0xFFu);
                OdRgbPix out;
                out.r = bgra_swap ? c2 : c0;
                out.g = c1;
                out.b = bgra_swap ? c0 : c2;
                sc->base_img[y][x] = out;
                sc->luma_img[y][x] = rgb_luma(out.r, out.g, out.b);
            }
        }
    }
}

static inline OdRgbPix eval_sobel_neon(const OdRunCtx *ctx, uint32_t y, uint32_t x) {
    const OdFilterScratch *sc = ctx->scratch;
    const OdRgbPix p = sc->base_img[y][x];
    OdRgbPix out;

    if (y < 2u || x < 2u) {
        out.r = ctx->sobel_neon ? (uint8_t)(p.r >> 3) : 0u;
        out.g = ctx->sobel_neon ? (uint8_t)(p.g >> 3) : 0u;
        out.b = ctx->sobel_neon ? (uint8_t)(p.b >> 2) : 0u;
        return out;
    }

    uint8_t w00 = sc->luma_img[y - 2u][x - 2u];
    uint8_t w01 = sc->luma_img[y - 2u][x - 1u];
    uint8_t w02 = sc->luma_img[y - 2u][x];
    uint8_t w10 = sc->luma_img[y - 1u][x - 2u];
    uint8_t w12 = sc->luma_img[y - 1u][x];
    uint8_t w20 = sc->luma_img[y][x - 2u];
    uint8_t w21 = sc->luma_img[y][x - 1u];
    uint8_t w22 = sc->luma_img[y][x];

    int32_t gx = (int32_t)w02 + 2 * (int32_t)w12 + (int32_t)w22
               - (int32_t)w00 - 2 * (int32_t)w10 - (int32_t)w20;
    int32_t gy = (int32_t)w20 + 2 * (int32_t)w21 + (int32_t)w22
               - (int32_t)w00 - 2 * (int32_t)w01 - (int32_t)w02;
    int32_t ax = gx < 0 ? -gx : gx;
    int32_t ay = gy < 0 ? -gy : gy;
    int32_t mag = ((ax + ay) * (int32_t)ctx->sobel_gain_q4) >> 4;
    if (mag < (int32_t)ctx->sobel_thresh) {
        mag = 0;
    }
    uint8_t e = clamp_u8_i(mag);

    if (ctx->sobel_neon) {
        uint8_t base_r = (uint8_t)(p.r >> 3);
        uint8_t base_g = (uint8_t)(p.g >> 3);
        uint8_t base_b = clamp_u8_i((int32_t)(p.b >> 2) + 12);
        uint8_t cx = clamp_u8_i((ax * (int32_t)ctx->sobel_gain_q4) >> 4);
        uint8_t cy = clamp_u8_i((ay * (int32_t)ctx->sobel_gain_q4) >> 4);
        if (e == 0u) {
            out.r = base_r;
            out.g = base_g;
            out.b = base_b;
        } else {
            out.r = clamp_u8_i((int32_t)base_r + (int32_t)cx);
            out.g = clamp_u8_i((int32_t)base_g + (int32_t)cy);
            out.b = clamp_u8_i((int32_t)base_b + (int32_t)((e * 3) >> 2) + (int32_t)e);
        }
    } else {
        out.r = e;
        out.g = e;
        out.b = e;
    }
    return out;
}

static inline OdRgbPix eval_thermal_lut(const OdRunCtx *ctx, uint32_t y, uint32_t x) {
    uint8_t luma = ctx->scratch->luma_img[y][x];
    int32_t boosted = (((int32_t)luma - 16) * 290) >> 8;
    uint8_t idx = clamp_u8_i(boosted);
    uint32_t c = ctx->thermal_lut[idx];
    OdRgbPix out;
    out.r = (uint8_t)((c >> 16) & 0xFFu);
    out.g = (uint8_t)((c >> 8) & 0xFFu);
    out.b = (uint8_t)(c & 0xFFu);
    return out;
}

static inline OdRgbPix eval_conv3x3(const OdRunCtx *ctx, uint32_t y, uint32_t x) {
    const OdFilterScratch *sc = ctx->scratch;
    if (y < 2u || x < 2u) {
        return sc->base_img[y][x];
    }

    int32_t sr = 0, sg = 0, sb = 0;
    for (uint32_t ri = 0u; ri < 3u; ++ri) {
        for (uint32_t ci = 0u; ci < 3u; ++ci) {
            OdRgbPix wp = sc->base_img[y - 2u + ri][x - 2u + ci];
            int32_t kv = (int32_t)ctx->conv_k[ri * 3u + ci];
            sr += kv * (int32_t)wp.r;
            sg += kv * (int32_t)wp.g;
            sb += kv * (int32_t)wp.b;
        }
    }

    OdRgbPix out;
    out.r = clamp_u8_i((sr >> ctx->conv_rshift) + ctx->conv_offset);
    out.g = clamp_u8_i((sg >> ctx->conv_rshift) + ctx->conv_offset);
    out.b = clamp_u8_i((sb >> ctx->conv_rshift) + ctx->conv_offset);
    return out;
}

static inline OdRgbPix eval_nightvision_retro(const OdRunCtx *ctx, uint32_t y, uint32_t x) {
    const OdFilterScratch *sc = ctx->scratch;
    const OdRgbPix p = sc->base_img[y][x];
    const uint8_t luma = sc->luma_img[y][x];
    const uint16_t scan_scale = ((y & 1u) != 0u) ? (uint16_t)(255u - ctx->nv_scan_amt) : 255u;

    OdRgbPix out;
    if (!ctx->nv_synth_mode) {
        int32_t gain_y = (((int32_t)luma * 220) >> 7) + 14;
        uint8_t amp = clamp_u8_i(gain_y);
        uint8_t nv_r = (uint8_t)(amp >> 3);
        uint8_t nv_g = amp;
        uint8_t nv_b = (uint8_t)((amp * 5u) >> 4);

        int32_t dx = (int32_t)x - 160;
        int32_t dy = (int32_t)y - 90;
        int cross = ((dy == 0 && ((dx >= -14 && dx <= -4) || (dx >= 4 && dx <= 14))) ||
                     (dx == 0 && ((dy >= -14 && dy <= -4) || (dy >= 4 && dy <= 14))));
        if (cross) {
            nv_r = 160u;
            nv_g = 255u;
            nv_b = 180u;
        }
        out.r = (uint8_t)(((uint16_t)nv_r * scan_scale) >> 8);
        out.g = (uint8_t)(((uint16_t)nv_g * scan_scale) >> 8);
        out.b = (uint8_t)(((uint16_t)nv_b * scan_scale) >> 8);
    } else {
        uint8_t qr = p.r & ctx->nv_qmask;
        uint8_t qg = p.g & ctx->nv_qmask;
        uint8_t qb = p.b & ctx->nv_qmask;
        uint8_t cr = clamp_u8_i((int32_t)qr + (int32_t)(luma >> 2));
        uint8_t cg = clamp_u8_i((int32_t)(qg >> 1) + (int32_t)(qb >> 2));
        uint8_t cb = clamp_u8_i((int32_t)qb + 48);
        out.r = (uint8_t)(((uint16_t)cr * scan_scale) >> 8);
        out.g = (uint8_t)(((uint16_t)cg * scan_scale) >> 8);
        out.b = (uint8_t)(((uint16_t)cb * scan_scale) >> 8);
    }
    return out;
}

static void stage_filters_and_write_rows(const OdRunCtx *ctx, uint32_t y_start, uint32_t y_end) {
    const uint32_t dst_words = ctx->dst_words;
    const int strip_1x4 = ctx->strip_1x4;

    for (uint32_t y = y_start; y < y_end; ++y) {
        uint32_t base0 = y * dst_words;
        uint32_t base1 = y * dst_words + OD_TILE_W;
        uint32_t base2 = strip_1x4 ? (y * dst_words + OD_TILE_W * 2u)
                                   : ((y + OD_TILE_H) * dst_words);
        uint32_t base3 = strip_1x4 ? (y * dst_words + OD_TILE_W * 3u)
                                   : ((y + OD_TILE_H) * dst_words + OD_TILE_W);

        uint32_t *row0 = ctx->dst_mem + base0;
        uint32_t *row1 = ctx->dst_mem + base1;
        uint32_t *row2 = ctx->dst_mem + base2;
        uint32_t *row3 = ctx->dst_mem + base3;

        for (uint32_t x = 0u; x < OD_TILE_W; ++x) {
            row0[x] = pack_rgba(eval_sobel_neon(ctx, y, x));
            row1[x] = pack_rgba(eval_thermal_lut(ctx, y, x));
            row2[x] = pack_rgba(eval_conv3x3(ctx, y, x));
            row3[x] = pack_rgba(eval_nightvision_retro(ctx, y, x));
        }
    }
}

static void *worker_entry(void *arg) {
    const OdWorkerArg *w = (const OdWorkerArg *)arg;
    stage_read_downscale_rows(w->ctx, w->y_start, w->y_end);
    od_barrier_wait(w->ctx->barrier);
    stage_filters_and_write_rows(w->ctx, w->y_start, w->y_end);
    return NULL;
}

static void init_run_ctx(
    OdRunCtx       *ctx,
    OdFilterScratch *scratch,
    OdBarrier      *barrier,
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
    uint32_t        nv_cfg
) {
    ctx->src_mem = src_mem;
    ctx->dst_mem = dst_mem;
    ctx->downscale4x = (mode & OD_MODE_DOWNSCALE_4X) != 0u;
    ctx->bgra_swap   = (mode & OD_MODE_BGRA_SWAP) != 0u;
    ctx->strip_1x4   = (mode & OD_MODE_STRIP_1X4) != 0u;
    ctx->flip_y      = (mode & OD_MODE_FLIP_Y) != 0u;

    uint32_t eff_h = ctx->downscale4x ? (OD_TILE_H * 4u) : OD_TILE_H;
    if (src_h > 0u && src_h < eff_h) {
        eff_h = src_h;
    }
    ctx->eff_h = eff_h;

    uint32_t src_beats = (src_stride >= 16u)
                       ? (src_stride >> 4)
                       : (ctx->downscale4x ? (OD_MAX_SRC_W >> 2) : OD_TILE_ROW_BEATS);
    ctx->src_stride_words = src_beats * 4u;

    ctx->direct_beats = (src_w >= 4u && (src_w >> 2) <= OD_TILE_ROW_BEATS)
                      ? (src_w >> 2)
                      : OD_TILE_ROW_BEATS;

    uint32_t default_dst_beats = ctx->strip_1x4 ? (OD_TILE_ROW_BEATS * 4u)
                                                : (OD_TILE_ROW_BEATS * 2u);
    uint32_t dst_beats = (dst_stride >= 16u) ? (dst_stride >> 4) : default_dst_beats;
    ctx->dst_words = dst_beats * 4u;

    ctx->sobel_thresh = sobel_cfg & 0xFFu;
    ctx->sobel_gain_q4 = (sobel_cfg >> 8) & 0xFFu;
    if (ctx->sobel_gain_q4 == 0u) {
        ctx->sobel_gain_q4 = 24u;
    }
    ctx->sobel_neon = ((sobel_cfg >> 16) & 1u) != 0u;

    for (int i = 0; i < 256; ++i) {
        ctx->thermal_lut[i] = ironbow_lut_entry(i);
    }

    uint32_t preset = conv_cfg & 0x3u;
    ctx->conv_offset = (int32_t)((conv_cfg >> 8) & 0xFFu);
    ctx->conv_rshift = (conv_cfg >> 16) & 0xFu;

    if (preset == 0u) {
        ctx->conv_k[0] = -2; ctx->conv_k[1] = -1; ctx->conv_k[2] = 0;
        ctx->conv_k[3] = -1; ctx->conv_k[4] =  0; ctx->conv_k[5] = 1;
        ctx->conv_k[6] =  0; ctx->conv_k[7] =  1; ctx->conv_k[8] = 2;
        if ((conv_cfg & 0xFF00u) == 0u) {
            ctx->conv_offset = 128;
        }
        ctx->conv_rshift = 0u;
    } else if (preset == 1u) {
        ctx->conv_k[0] =  0; ctx->conv_k[1] = -1; ctx->conv_k[2] =  0;
        ctx->conv_k[3] = -1; ctx->conv_k[4] =  5; ctx->conv_k[5] = -1;
        ctx->conv_k[6] =  0; ctx->conv_k[7] = -1; ctx->conv_k[8] =  0;
        ctx->conv_offset = 0;
        ctx->conv_rshift = 0u;
    } else if (preset == 2u) {
        ctx->conv_k[0] = 1; ctx->conv_k[1] = 2; ctx->conv_k[2] = 1;
        ctx->conv_k[3] = 2; ctx->conv_k[4] = 4; ctx->conv_k[5] = 2;
        ctx->conv_k[6] = 1; ctx->conv_k[7] = 2; ctx->conv_k[8] = 1;
        ctx->conv_offset = 0;
        ctx->conv_rshift = 4u;
    } else {
        ctx->conv_k[0] = u8_to_i8(conv_k0);
        ctx->conv_k[1] = u8_to_i8(conv_k0 >> 8);
        ctx->conv_k[2] = u8_to_i8(conv_k0 >> 16);
        ctx->conv_k[3] = u8_to_i8(conv_k0 >> 24);
        ctx->conv_k[4] = u8_to_i8(conv_k1);
        ctx->conv_k[5] = u8_to_i8(conv_k1 >> 8);
        ctx->conv_k[6] = u8_to_i8(conv_k1 >> 16);
        ctx->conv_k[7] = u8_to_i8(conv_k1 >> 24);
        ctx->conv_k[8] = u8_to_i8(conv_k2);
    }

    ctx->nv_scan_amt = (uint8_t)(nv_cfg & 0xFFu);
    uint8_t qshift = (uint8_t)((nv_cfg >> 8) & 0x7u);
    if (qshift > 6u) {
        qshift = 6u;
    }
    ctx->nv_qmask = (uint8_t)(0xFFu << qshift);
    ctx->nv_synth_mode = ((nv_cfg >> 16) & 1u) != 0u;

    ctx->scratch = scratch;
    ctx->barrier = barrier;
}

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
) {
    if (!src_mem || !dst_mem) {
        return -1;
    }

    OdFilterScratch *scratch = (OdFilterScratch *)malloc(sizeof(*scratch));
    if (!scratch) {
        return -1;
    }

    int nthreads = (num_threads <= 1) ? 1 : num_threads;
    if (nthreads > (int)OD_TILE_H) {
        nthreads = (int)OD_TILE_H;
    }

    OdRunCtx ctx;
    if (nthreads == 1) {
        init_run_ctx(&ctx, scratch, NULL, src_mem, dst_mem,
                     src_w, src_h, src_stride, dst_stride,
                     mode, sobel_cfg, conv_cfg, conv_k0, conv_k1, conv_k2, nv_cfg);
        stage_read_downscale_rows(&ctx, 0u, OD_TILE_H);
        stage_filters_and_write_rows(&ctx, 0u, OD_TILE_H);
        free(scratch);
        return 0;
    }

    OdBarrier barrier;
    if (od_barrier_init(&barrier, nthreads) != 0) {
        free(scratch);
        return -1;
    }

    init_run_ctx(&ctx, scratch, &barrier, src_mem, dst_mem,
                 src_w, src_h, src_stride, dst_stride,
                 mode, sobel_cfg, conv_cfg, conv_k0, conv_k1, conv_k2, nv_cfg);

    pthread_t *threads = (pthread_t *)malloc((size_t)(nthreads - 1) * sizeof(*threads));
    OdWorkerArg *args = (OdWorkerArg *)malloc((size_t)nthreads * sizeof(*args));
    if (!threads || !args) {
        free(threads);
        free(args);
        od_barrier_destroy(&barrier);
        free(scratch);
        return -1;
    }

    uint32_t base_rows = OD_TILE_H / (uint32_t)nthreads;
    uint32_t rem_rows  = OD_TILE_H % (uint32_t)nthreads;
    uint32_t cur_y = 0u;

    for (int t = 0; t < nthreads; ++t) {
        uint32_t span = base_rows + ((uint32_t)t < rem_rows ? 1u : 0u);
        args[t].ctx = &ctx;
        args[t].y_start = cur_y;
        args[t].y_end = cur_y + span;
        cur_y += span;
    }

    int spawned = 0;
    int err = 0;
    for (int t = 1; t < nthreads; ++t) {
        if (pthread_create(&threads[t - 1], NULL, worker_entry, &args[t]) != 0) {
            err = -1;
            break;
        }
        spawned++;
    }

    if (err == 0) {
        worker_entry(&args[0]);
    } else {
        /* Unblock any already-created threads waiting at the barrier? Not safely possible
           if fewer than nthreads spawned, so fall back by adjusting barrier trip count. */
        pthread_mutex_lock(&barrier.mutex);
        barrier.trip_count = spawned + 1;
        pthread_mutex_unlock(&barrier.mutex);
        worker_entry(&args[0]);
    }

    for (int t = 0; t < spawned; ++t) {
        pthread_join(threads[t], NULL);
    }

    free(threads);
    free(args);
    od_barrier_destroy(&barrier);
    free(scratch);
    return err;
}
