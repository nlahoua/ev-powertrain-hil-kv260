// SPDX-License-Identifier: MIT
#include "ocean_drive_filters.h"

static inline uint8_t clamp_u8_i(int32_t v) {
#pragma HLS INLINE
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

/* ITU-R BT.601 fixed-point luma: (77*R + 150*G + 29*B + 128) >> 8 */
static inline uint8_t rgb_luma(uint8_t r, uint8_t g, uint8_t b) {
#pragma HLS INLINE
    uint16_t y = (uint16_t)r * 77u + (uint16_t)g * 150u + (uint16_t)b * 29u + 128u;
    return (uint8_t)(y >> 8);
}

static void stage_read_downscale(
    const ap_uint<128> *src_mem,
    uint32_t src_w,
    uint32_t src_h,
    uint32_t src_stride,
    uint32_t mode,
    hls::stream<RgbPix> &s_base
) {
    const bool downscale4x = (mode & OD_MODE_DOWNSCALE_4X) != 0u;
    const bool bgra_swap   = (mode & OD_MODE_BGRA_SWAP) != 0u;
    const bool flip_y      = (mode & OD_MODE_FLIP_Y) != 0u;

    uint32_t eff_h = downscale4x ? (OD_TILE_H * 4u) : OD_TILE_H;
    if (src_h > 0u && src_h < eff_h) {
        eff_h = src_h;
    }
    uint32_t stride_beats = (src_stride >= 16u)
                          ? (src_stride >> 4)
                          : (downscale4x ? (OD_MAX_SRC_W >> 2) : OD_TILE_ROW_BEATS);

    if (downscale4x) {
        uint16_t acc_r[OD_TILE_W];
        uint16_t acc_g[OD_TILE_W];
        uint16_t acc_b[OD_TILE_W];
#pragma HLS BIND_STORAGE variable=acc_r type=ram_s2p impl=lutram
#pragma HLS BIND_STORAGE variable=acc_g type=ram_s2p impl=lutram
#pragma HLS BIND_STORAGE variable=acc_b type=ram_s2p impl=lutram

        for (uint32_t y = 0; y < (OD_TILE_H * 4u); ++y) {
            uint32_t sy = flip_y ? (eff_h - 1u - (y < eff_h ? y : (eff_h - 1u))) : (y < eff_h ? y : (eff_h - 1u));
            uint32_t row_base = sy * stride_beats;
            uint32_t sub_y = y & 3u;

            for (uint32_t b = 0; b < OD_TILE_W; ++b) {
#pragma HLS PIPELINE II=1
#pragma HLS DEPENDENCE variable=acc_r inter false
#pragma HLS DEPENDENCE variable=acc_g inter false
#pragma HLS DEPENDENCE variable=acc_b inter false
                ap_uint<128> w = src_mem[row_base + b];
                uint16_t sr = 0, sg = 0, sb = 0;
                for (int k = 0; k < 4; ++k) {
#pragma HLS UNROLL
                    uint32_t px = (uint32_t)w.range(k * 32 + 31, k * 32);
                    uint8_t c0 = (uint8_t)(px & 0xFFu);
                    uint8_t c1 = (uint8_t)((px >> 8) & 0xFFu);
                    uint8_t c2 = (uint8_t)((px >> 16) & 0xFFu);
                    uint8_t r = bgra_swap ? c2 : c0;
                    uint8_t g = c1;
                    uint8_t bl = bgra_swap ? c0 : c2;
                    sr += r;
                    sg += g;
                    sb += bl;
                }
                uint16_t tot_r = (sub_y == 0u ? (uint16_t)0 : acc_r[b]) + sr;
                uint16_t tot_g = (sub_y == 0u ? (uint16_t)0 : acc_g[b]) + sg;
                uint16_t tot_b = (sub_y == 0u ? (uint16_t)0 : acc_b[b]) + sb;
                if (sub_y == 3u) {
                    RgbPix out;
                    out.r = (uint8_t)(tot_r >> 4);
                    out.g = (uint8_t)(tot_g >> 4);
                    out.b = (uint8_t)(tot_b >> 4);
                    s_base.write(out);
                } else {
                    acc_r[b] = tot_r;
                    acc_g[b] = tot_g;
                    acc_b[b] = tot_b;
                }
            }
        }
    } else {
        ap_uint<128> row_buf[OD_TILE_ROW_BEATS];
        uint32_t beats = (src_w >= 4u && (src_w >> 2) <= OD_TILE_ROW_BEATS)
                       ? (src_w >> 2)
                       : OD_TILE_ROW_BEATS;

        for (uint32_t y = 0; y < OD_TILE_H; ++y) {
            uint32_t sy = flip_y ? (eff_h - 1u - (y < eff_h ? y : (eff_h - 1u))) : (y < eff_h ? y : (eff_h - 1u));
            uint32_t row_base = sy * stride_beats;

            for (uint32_t b = 0; b < beats; ++b) {
#pragma HLS PIPELINE II=1
                row_buf[b] = src_mem[row_base + b];
            }
            for (uint32_t x = 0; x < OD_TILE_W; ++x) {
#pragma HLS PIPELINE II=1
                ap_uint<128> w = row_buf[x >> 2];
                int lane = (int)(x & 3u);
                uint32_t px = (uint32_t)w.range(lane * 32 + 31, lane * 32);
                uint8_t c0 = (uint8_t)(px & 0xFFu);
                uint8_t c1 = (uint8_t)((px >> 8) & 0xFFu);
                uint8_t c2 = (uint8_t)((px >> 16) & 0xFFu);
                RgbPix out;
                out.r = bgra_swap ? c2 : c0;
                out.g = c1;
                out.b = bgra_swap ? c0 : c2;
                s_base.write(out);
            }
        }
    }
}

static void stage_broadcast(
    hls::stream<RgbPix> &s_base,
    hls::stream<RgbPix> &s_out0,
    hls::stream<RgbPix> &s_out1,
    hls::stream<RgbPix> &s_out2,
    hls::stream<RgbPix> &s_out3
) {
    for (uint32_t i = 0; i < OD_TILE_W * OD_TILE_H; ++i) {
#pragma HLS PIPELINE II=1
        RgbPix p = s_base.read();
        s_out0.write(p);
        s_out1.write(p);
        s_out2.write(p);
        s_out3.write(p);
    }
}

/* Filter 1: Sobel Edge Detection + Ocean Drive Neon Colorizer */
static void filter_sobel_neon(
    hls::stream<RgbPix> &s_in,
    hls::stream<RgbPix> &s_out,
    uint32_t sobel_cfg
) {
    uint8_t line0[OD_TILE_W];
    uint8_t line1[OD_TILE_W];
#pragma HLS BIND_STORAGE variable=line0 type=ram_s2p impl=bram
#pragma HLS BIND_STORAGE variable=line1 type=ram_s2p impl=bram

    uint8_t w[3][3] = {{0}};
#pragma HLS ARRAY_PARTITION variable=w complete dim=0

    uint32_t thresh = (sobel_cfg & 0xFFu);
    uint32_t gain_q4 = ((sobel_cfg >> 8) & 0xFFu);
    if (gain_q4 == 0u) gain_q4 = 24u;
    bool neon = ((sobel_cfg >> 16) & 1u) != 0u;

    for (uint32_t y = 0; y < OD_TILE_H; ++y) {
        for (uint32_t x = 0; x < OD_TILE_W; ++x) {
#pragma HLS PIPELINE II=1
#pragma HLS DEPENDENCE variable=line0 inter false
#pragma HLS DEPENDENCE variable=line1 inter false
            RgbPix p = s_in.read();
            uint8_t luma = rgb_luma(p.r, p.g, p.b);

            uint8_t top2 = (y >= 2u) ? line0[x] : luma;
            uint8_t top1 = (y >= 1u) ? line1[x] : luma;
            line0[x] = top1;
            line1[x] = luma;

            w[0][0] = w[0][1]; w[0][1] = w[0][2]; w[0][2] = top2;
            w[1][0] = w[1][1]; w[1][1] = w[1][2]; w[1][2] = top1;
            w[2][0] = w[2][1]; w[2][1] = w[2][2]; w[2][2] = luma;

            RgbPix out;
            if (y < 2u || x < 2u) {
                out.r = neon ? (uint8_t)(p.r >> 3) : 0u;
                out.g = neon ? (uint8_t)(p.g >> 3) : 0u;
                out.b = neon ? (uint8_t)(p.b >> 2) : 0u;
            } else {
                int32_t gx = (int32_t)w[0][2] + 2 * (int32_t)w[1][2] + (int32_t)w[2][2]
                           - (int32_t)w[0][0] - 2 * (int32_t)w[1][0] - (int32_t)w[2][0];
                int32_t gy = (int32_t)w[2][0] + 2 * (int32_t)w[2][1] + (int32_t)w[2][2]
                           - (int32_t)w[0][0] - 2 * (int32_t)w[0][1] - (int32_t)w[0][2];
                int32_t ax = gx < 0 ? -gx : gx;
                int32_t ay = gy < 0 ? -gy : gy;
                int32_t mag = ((ax + ay) * (int32_t)gain_q4) >> 4;
                if (mag < (int32_t)thresh) mag = 0;
                uint8_t e = clamp_u8_i(mag);

                if (neon) {
                    /* Cyan for horizontal edges, magenta-pink for vertical edges */
                    uint8_t base_r = p.r >> 3;
                    uint8_t base_g = p.g >> 3;
                    uint8_t base_b = clamp_u8_i((int32_t)(p.b >> 2) + 12);
                    uint8_t cx = clamp_u8_i((ax * (int32_t)gain_q4) >> 4);
                    uint8_t cy = clamp_u8_i((ay * (int32_t)gain_q4) >> 4);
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
            }
            s_out.write(out);
        }
    }
}

/* Compute smooth 256-entry Ironbow / Inferno thermal heatmap entry */
static uint32_t ironbow_lut_entry(int i) {
    /* Anchors:
       0:   (  8,   4,  28)
       64:  ( 96,  14, 128)
       128: (208,  52,  52)
       192: (252, 168,  20)
       255: (255, 252, 214) */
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

/* Filter 2: Thermal / Infrared False-Color LUT */
static void filter_thermal_lut(
    hls::stream<RgbPix> &s_in,
    hls::stream<RgbPix> &s_out
) {
    uint32_t lut[256];
#pragma HLS BIND_STORAGE variable=lut type=ram_1p impl=bram
    for (int i = 0; i < 256; ++i) {
#pragma HLS PIPELINE II=1
        lut[i] = ironbow_lut_entry(i);
    }

    for (uint32_t i = 0; i < OD_TILE_W * OD_TILE_H; ++i) {
#pragma HLS PIPELINE II=1
        RgbPix p = s_in.read();
        uint8_t y = rgb_luma(p.r, p.g, p.b);
        /* Gentle contrast stretch centered around midtones */
        int32_t boosted = (((int32_t)y - 16) * 290) >> 8;
        uint8_t idx = clamp_u8_i(boosted);
        uint32_t c = lut[idx];
        RgbPix out;
        out.r = (uint8_t)((c >> 16) & 0xFFu);
        out.g = (uint8_t)((c >> 8) & 0xFFu);
        out.b = (uint8_t)(c & 0xFFu);
        s_out.write(out);
    }
}

/* Filter 3: Programmable 3x3 Convolution (Emboss / Sharpen / Gaussian / Custom) */
static void filter_conv3x3(
    hls::stream<RgbPix> &s_in,
    hls::stream<RgbPix> &s_out,
    uint32_t conv_cfg,
    uint32_t conv_k0,
    uint32_t conv_k1,
    uint32_t conv_k2
) {
    uint32_t line0[OD_TILE_W];
    uint32_t line1[OD_TILE_W];
#pragma HLS BIND_STORAGE variable=line0 type=ram_s2p impl=bram
#pragma HLS BIND_STORAGE variable=line1 type=ram_s2p impl=bram

    uint32_t wr[3][3] = {{0}};
#pragma HLS ARRAY_PARTITION variable=wr complete dim=0

    uint32_t preset = conv_cfg & 0x3u;
    int32_t offset = (int32_t)((conv_cfg >> 8) & 0xFFu);
    uint32_t rshift = (conv_cfg >> 16) & 0xFu;

    int8_t k[9];
#pragma HLS ARRAY_PARTITION variable=k complete dim=1
    if (preset == 0u) {
        /* 3D Bas-Relief Emboss (zero-sum kernel + 128 bias) */
        k[0] = -2; k[1] = -1; k[2] = 0;
        k[3] = -1; k[4] =  0; k[5] = 1;
        k[6] =  0; k[7] =  1; k[8] = 2;
        if ((conv_cfg & 0xFF00u) == 0u) offset = 128;
        rshift = 0u;
    } else if (preset == 1u) {
        /* Crisp Sharpen */
        k[0] =  0; k[1] = -1; k[2] =  0;
        k[3] = -1; k[4] =  5; k[5] = -1;
        k[6] =  0; k[7] = -1; k[8] =  0;
        offset = 0;
        rshift = 0u;
    } else if (preset == 2u) {
        /* 3x3 Gaussian Blur */
        k[0] = 1; k[1] = 2; k[2] = 1;
        k[3] = 2; k[4] = 4; k[5] = 2;
        k[6] = 1; k[7] = 2; k[8] = 1;
        offset = 0;
        rshift = 4u;
    } else {
        k[0] = (int8_t)(conv_k0 & 0xFFu);
        k[1] = (int8_t)((conv_k0 >> 8) & 0xFFu);
        k[2] = (int8_t)((conv_k0 >> 16) & 0xFFu);
        k[3] = (int8_t)((conv_k0 >> 24) & 0xFFu);
        k[4] = (int8_t)(conv_k1 & 0xFFu);
        k[5] = (int8_t)((conv_k1 >> 8) & 0xFFu);
        k[6] = (int8_t)((conv_k1 >> 16) & 0xFFu);
        k[7] = (int8_t)((conv_k1 >> 24) & 0xFFu);
        k[8] = (int8_t)(conv_k2 & 0xFFu);
    }

    for (uint32_t y = 0; y < OD_TILE_H; ++y) {
        for (uint32_t x = 0; x < OD_TILE_W; ++x) {
#pragma HLS PIPELINE II=1
#pragma HLS DEPENDENCE variable=line0 inter false
#pragma HLS DEPENDENCE variable=line1 inter false
            RgbPix p = s_in.read();
            uint32_t ppack = ((uint32_t)p.r << 16) | ((uint32_t)p.g << 8) | (uint32_t)p.b;

            uint32_t top2 = (y >= 2u) ? line0[x] : ppack;
            uint32_t top1 = (y >= 1u) ? line1[x] : ppack;
            line0[x] = top1;
            line1[x] = ppack;

            wr[0][0] = wr[0][1]; wr[0][1] = wr[0][2]; wr[0][2] = top2;
            wr[1][0] = wr[1][1]; wr[1][1] = wr[1][2]; wr[1][2] = top1;
            wr[2][0] = wr[2][1]; wr[2][1] = wr[2][2]; wr[2][2] = ppack;

            RgbPix out;
            if (y < 2u || x < 2u) {
                out = p;
            } else {
                int32_t sr = 0, sg = 0, sb = 0;
                for (int r_i = 0; r_i < 3; ++r_i) {
#pragma HLS UNROLL
                    for (int c_i = 0; c_i < 3; ++c_i) {
#pragma HLS UNROLL
                        uint32_t wp = wr[r_i][c_i];
                        int32_t kv = (int32_t)k[r_i * 3 + c_i];
                        sr += kv * (int32_t)((wp >> 16) & 0xFFu);
                        sg += kv * (int32_t)((wp >> 8) & 0xFFu);
                        sb += kv * (int32_t)(wp & 0xFFu);
                    }
                }
                out.r = clamp_u8_i((sr >> rshift) + offset);
                out.g = clamp_u8_i((sg >> rshift) + offset);
                out.b = clamp_u8_i((sb >> rshift) + offset);
            }
            s_out.write(out);
        }
    }
}

/* Filter 4: Phosphor Night-Vision / Retro Synthwave Posterize + Scanlines */
static void filter_nightvision_retro(
    hls::stream<RgbPix> &s_in,
    hls::stream<RgbPix> &s_out,
    uint32_t nv_cfg
) {
    uint8_t scan_amt = (uint8_t)(nv_cfg & 0xFFu);
    uint8_t qshift = (uint8_t)((nv_cfg >> 8) & 0x7u);
    bool synth_mode = ((nv_cfg >> 16) & 1u) != 0u;
    if (qshift > 6u) qshift = 6u;
    uint8_t qmask = (uint8_t)(0xFFu << qshift);

    for (uint32_t y = 0; y < OD_TILE_H; ++y) {
        for (uint32_t x = 0; x < OD_TILE_W; ++x) {
#pragma HLS PIPELINE II=1
            RgbPix p = s_in.read();
            uint8_t luma = rgb_luma(p.r, p.g, p.b);
            uint16_t scan_scale = ((y & 1u) != 0u) ? (uint16_t)(255u - scan_amt) : 255u;

            RgbPix out;
            if (!synth_mode) {
                /* Amplified military phosphor green night vision + subtle crosshair */
                int32_t gain_y = (((int32_t)luma * 220) >> 7) + 14;
                uint8_t amp = clamp_u8_i(gain_y);
                uint8_t nv_r = (uint8_t)(amp >> 3);
                uint8_t nv_g = amp;
                uint8_t nv_b = (uint8_t)((amp * 5u) >> 4);

                /* Subtle reticle near center (160, 90) */
                int32_t dx = (int32_t)x - 160;
                int32_t dy = (int32_t)y - 90;
                bool cross = ((dy == 0 && ((dx >= -14 && dx <= -4) || (dx >= 4 && dx <= 14))) ||
                              (dx == 0 && ((dy >= -14 && dy <= -4) || (dy >= 4 && dy <= 14))));
                if (cross) {
                    nv_r = 160;
                    nv_g = 255;
                    nv_b = 180;
                }
                out.r = (uint8_t)(((uint16_t)nv_r * scan_scale) >> 8);
                out.g = (uint8_t)(((uint16_t)nv_g * scan_scale) >> 8);
                out.b = (uint8_t)(((uint16_t)nv_b * scan_scale) >> 8);
            } else {
                /* Retro Ocean-Drive Posterize + Magenta/Cyan Duotone */
                uint8_t qr = p.r & qmask;
                uint8_t qg = p.g & qmask;
                uint8_t qb = p.b & qmask;
                uint8_t cr = clamp_u8_i((int32_t)qr + (int32_t)(luma >> 2));
                uint8_t cg = clamp_u8_i((int32_t)(qg >> 1) + (int32_t)(qb >> 2));
                uint8_t cb = clamp_u8_i((int32_t)qb + 48);
                out.r = (uint8_t)(((uint16_t)cr * scan_scale) >> 8);
                out.g = (uint8_t)(((uint16_t)cg * scan_scale) >> 8);
                out.b = (uint8_t)(((uint16_t)cb * scan_scale) >> 8);
            }
            s_out.write(out);
        }
    }
}

static uint32_t stage_tile_writer(
    hls::stream<RgbPix> &s_in0,
    hls::stream<RgbPix> &s_in1,
    hls::stream<RgbPix> &s_in2,
    hls::stream<RgbPix> &s_in3,
    ap_uint<128>        *dst_mem,
    uint32_t             dst_stride,
    uint32_t             mode
) {
    const bool strip_1x4 = (mode & OD_MODE_STRIP_1X4) != 0u;
    uint32_t default_beats = strip_1x4 ? (OD_TILE_ROW_BEATS * 4u) : (OD_TILE_ROW_BEATS * 2u);
    uint32_t dst_beats = (dst_stride >= 16u) ? (dst_stride >> 4) : default_beats;

    ap_uint<128> row0[OD_TILE_ROW_BEATS];
    ap_uint<128> row1[OD_TILE_ROW_BEATS];
    ap_uint<128> row2[OD_TILE_ROW_BEATS];
    ap_uint<128> row3[OD_TILE_ROW_BEATS];

    for (uint32_t y = 0; y < OD_TILE_H; ++y) {
        ap_uint<128> w0 = 0, w1 = 0, w2 = 0, w3 = 0;
        for (uint32_t x = 0; x < OD_TILE_W; ++x) {
#pragma HLS PIPELINE II=1
            RgbPix p0 = s_in0.read();
            RgbPix p1 = s_in1.read();
            RgbPix p2 = s_in2.read();
            RgbPix p3 = s_in3.read();

            uint32_t u0 = 0xFF000000u | ((uint32_t)p0.b << 16) | ((uint32_t)p0.g << 8) | (uint32_t)p0.r;
            uint32_t u1 = 0xFF000000u | ((uint32_t)p1.b << 16) | ((uint32_t)p1.g << 8) | (uint32_t)p1.r;
            uint32_t u2 = 0xFF000000u | ((uint32_t)p2.b << 16) | ((uint32_t)p2.g << 8) | (uint32_t)p2.r;
            uint32_t u3 = 0xFF000000u | ((uint32_t)p3.b << 16) | ((uint32_t)p3.g << 8) | (uint32_t)p3.r;

            int lane = (int)(x & 3u);
            int lo = lane * 32;
            int hi = lo + 31;
            w0.range(hi, lo) = u0;
            w1.range(hi, lo) = u1;
            w2.range(hi, lo) = u2;
            w3.range(hi, lo) = u3;

            if (lane == 3) {
                uint32_t b = x >> 2;
                row0[b] = w0;
                row1[b] = w1;
                row2[b] = w2;
                row3[b] = w3;
            }
        }

        uint32_t base0 = y * dst_beats;
        uint32_t base1 = y * dst_beats + OD_TILE_ROW_BEATS;
        uint32_t base2 = strip_1x4 ? (y * dst_beats + OD_TILE_ROW_BEATS * 2u)
                                   : ((y + OD_TILE_H) * dst_beats);
        uint32_t base3 = strip_1x4 ? (y * dst_beats + OD_TILE_ROW_BEATS * 3u)
                                   : ((y + OD_TILE_H) * dst_beats + OD_TILE_ROW_BEATS);

        for (uint32_t b = 0; b < OD_TILE_ROW_BEATS; ++b) {
#pragma HLS PIPELINE II=1
            dst_mem[base0 + b] = row0[b];
        }
        for (uint32_t b = 0; b < OD_TILE_ROW_BEATS; ++b) {
#pragma HLS PIPELINE II=1
            dst_mem[base1 + b] = row1[b];
        }
        for (uint32_t b = 0; b < OD_TILE_ROW_BEATS; ++b) {
#pragma HLS PIPELINE II=1
            dst_mem[base2 + b] = row2[b];
        }
        for (uint32_t b = 0; b < OD_TILE_ROW_BEATS; ++b) {
#pragma HLS PIPELINE II=1
            dst_mem[base3 + b] = row3[b];
        }
    }
    return 1u;
}

static uint32_t run_filter_pipeline(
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
    uint32_t            nv_cfg
) {
#pragma HLS DATAFLOW
    hls::stream<RgbPix> s_base("s_base");
    hls::stream<RgbPix> s_in0("s_in0"), s_in1("s_in1"), s_in2("s_in2"), s_in3("s_in3");
    hls::stream<RgbPix> s_out0("s_out0"), s_out1("s_out1"), s_out2("s_out2"), s_out3("s_out3");

#pragma HLS STREAM variable=s_base depth=32
#pragma HLS STREAM variable=s_in0  depth=16
#pragma HLS STREAM variable=s_in1  depth=16
#pragma HLS STREAM variable=s_in2  depth=16
#pragma HLS STREAM variable=s_in3  depth=16
#pragma HLS STREAM variable=s_out0 depth=16
#pragma HLS STREAM variable=s_out1 depth=16
#pragma HLS STREAM variable=s_out2 depth=16
#pragma HLS STREAM variable=s_out3 depth=16

    stage_read_downscale(src_mem, src_w, src_h, src_stride, mode, s_base);
    stage_broadcast(s_base, s_in0, s_in1, s_in2, s_in3);

    filter_sobel_neon(s_in0, s_out0, sobel_cfg);
    filter_thermal_lut(s_in1, s_out1);
    filter_conv3x3(s_in2, s_out2, conv_cfg, conv_k0, conv_k1, conv_k2);
    filter_nightvision_retro(s_in3, s_out3, nv_cfg);

    return stage_tile_writer(s_out0, s_out1, s_out2, s_out3, dst_mem, dst_stride, mode);
}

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
) {
#pragma HLS INTERFACE m_axi port=src_mem offset=slave bundle=gmem_in depth=230400 max_read_burst_length=64 num_read_outstanding=4 latency=64
#pragma HLS INTERFACE m_axi port=dst_mem offset=slave bundle=gmem_out depth=57600 max_write_burst_length=64 num_write_outstanding=4 latency=64

#pragma HLS INTERFACE s_axilite port=return                    bundle=control
#pragma HLS INTERFACE s_axilite port=src_mem     offset=0x10   bundle=control
#pragma HLS INTERFACE s_axilite port=dst_mem     offset=0x1c   bundle=control
#pragma HLS INTERFACE s_axilite port=src_w       offset=0x28   bundle=control
#pragma HLS INTERFACE s_axilite port=src_h       offset=0x30   bundle=control
#pragma HLS INTERFACE s_axilite port=src_stride  offset=0x38   bundle=control
#pragma HLS INTERFACE s_axilite port=dst_stride  offset=0x40   bundle=control
#pragma HLS INTERFACE s_axilite port=mode        offset=0x48   bundle=control
#pragma HLS INTERFACE s_axilite port=sobel_cfg   offset=0x50   bundle=control
#pragma HLS INTERFACE s_axilite port=conv_cfg    offset=0x58   bundle=control
#pragma HLS INTERFACE s_axilite port=conv_k0     offset=0x60   bundle=control
#pragma HLS INTERFACE s_axilite port=conv_k1     offset=0x68   bundle=control
#pragma HLS INTERFACE s_axilite port=conv_k2     offset=0x70   bundle=control
#pragma HLS INTERFACE s_axilite port=nv_cfg      offset=0x78   bundle=control
#pragma HLS INTERFACE s_axilite port=cycle_count offset=0x80   bundle=control
#pragma HLS INTERFACE ap_none   port=hw_timer

    uint32_t t0 = *hw_timer;
    uint32_t done_tok = run_filter_pipeline(
        src_mem, dst_mem,
        src_w, src_h, src_stride, dst_stride,
        mode, sobel_cfg, conv_cfg, conv_k0, conv_k1, conv_k2, nv_cfg
    );
    uint32_t t1 = (*hw_timer) ^ (done_tok & 0u);
    *cycle_count = t1 - t0;
}
