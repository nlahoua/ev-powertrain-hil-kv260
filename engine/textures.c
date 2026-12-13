// SPDX-License-Identifier: MIT
#include "textures.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static uint32_t hash2d(uint32_t x, uint32_t y, uint32_t seed) {
    uint32_t h = x * 374761393u + y * 668265263u + seed * 1442695041u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

static float hash2d_f(int x, int y, uint32_t seed) {
    return (float)(hash2d((uint32_t)x, (uint32_t)y, seed) & 0xFFFFu) / 65535.0f;
}

static float tile_noise(float u, float v, int period, uint32_t seed) {
    float fx = u * (float)period;
    float fy = v * (float)period;
    int ix = (int)floorf(fx);
    int iy = (int)floorf(fy);
    float tx = fx - (float)ix;
    float ty = fy - (float)iy;
    tx = tx * tx * (3.0f - 2.0f * tx);
    ty = ty * ty * (3.0f - 2.0f * ty);

    int x0 = ((ix % period) + period) % period;
    int y0 = ((iy % period) + period) % period;
    int x1 = (x0 + 1) % period;
    int y1 = (y0 + 1) % period;

    float c00 = hash2d_f(x0, y0, seed);
    float c10 = hash2d_f(x1, y0, seed);
    float c01 = hash2d_f(x0, y1, seed);
    float c11 = hash2d_f(x1, y1, seed);

    float nx0 = c00 + (c10 - c00) * tx;
    float nx1 = c01 + (c11 - c01) * tx;
    return nx0 + (nx1 - nx0) * ty;
}

static float tile_fbm(float u, float v, int base_period, int octaves, uint32_t seed) {
    float sum = 0.0f;
    float amp = 0.5f;
    float norm = 0.0f;
    int p = base_period;
    for (int i = 0; i < octaves; ++i) {
        sum += tile_noise(u, v, p, seed + (uint32_t)(i * 97)) * amp;
        norm += amp;
        amp *= 0.5f;
        p *= 2;
    }
    return sum / (norm > 1e-5f ? norm : 1.0f);
}

static unsigned char clamp_u8(int v) {
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (unsigned char)v;
}

static unsigned char clamp_u8_f(float v) {
    return clamp_u8((int)(v + 0.5f));
}

static GLuint upload_rgba_tex_mode(int w, int h, const unsigned char *rgba, GLenum wrap_s, GLenum wrap_t) {
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, (GLint)wrap_s);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, (GLint)wrap_t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glGenerateMipmap(GL_TEXTURE_2D);
    return tex;
}

static GLuint upload_rgba_tex(int w, int h, const unsigned char *rgba) {
    return upload_rgba_tex_mode(w, h, rgba, GL_REPEAT, GL_REPEAT);
}

static GLuint build_white_tex(void) {
    unsigned char buf[4 * 4 * 4];
    for (int i = 0; i < 16; ++i) {
        buf[i * 4 + 0] = 255;
        buf[i * 4 + 1] = 255;
        buf[i * 4 + 2] = 255;
        buf[i * 4 + 3] = 0;
    }
    return upload_rgba_tex(4, 4, buf);
}

static void build_road_textures(GLuint *out_albedo, GLuint *out_norm) {
    const int W = 512, H = 512;
    const int NW = 128, NH = 128;
    unsigned char *albedo = (unsigned char *)malloc((size_t)(W * H * 4));
    unsigned char *norm   = (unsigned char *)malloc((size_t)(NW * NH * 4));
    float *height_f       = (float *)malloc((size_t)(W * H) * sizeof(float));
    float *puddle_f       = (float *)malloc((size_t)(W * H) * sizeof(float));
    float *rut_f          = (float *)malloc((size_t)(W * H) * sizeof(float));
    if (!albedo || !norm || !height_f || !puddle_f || !rut_f) {
        free(albedo); free(norm); free(height_f); free(puddle_f); free(rut_f);
        *out_albedo = 0;
        *out_norm = 0;
        return;
    }

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int idx = y * W + x;

            /* Multi-scale granite asphalt aggregate */
            float fine_grain = hash2d_f(x, y, 17u);
            float med_grain  = tile_noise(u, v, 64, 31u);
            float coarse_bit = tile_fbm(u, v, 6, 3, 53u);

            /* Longitudinal tire-wear tracks in 4 lanes (u ~ 0.14, 0.36, 0.64, 0.86) */
            float track_w = 0.0f;
            static const float lane_centers[4] = { 0.15f, 0.36f, 0.64f, 0.85f };
            for (int l = 0; l < 4; ++l) {
                float d1 = fabsf((u - (lane_centers[l] - 0.035f)) * 22.0f);
                float d2 = fabsf((u - (lane_centers[l] + 0.035f)) * 22.0f);
                float t1 = clampf(1.0f - d1, 0.0f, 1.0f);
                float t2 = clampf(1.0f - d2, 0.0f, 1.0f);
                track_w = fmaxf(track_w, fmaxf(t1 * t1, t2 * t2));
            }
            rut_f[idx] = track_w;

            /* Subtle longitudinal/meandering sealed tar crack lines */
            float crack_wave = tile_noise(u * 0.5f + 0.2f, v, 5, 409u) * 0.05f;
            float cd1 = fabsf(u - (0.28f + crack_wave));
            float cd2 = fabsf(u - (0.73f - crack_wave * 0.8f));
            float crack = clampf(1.0f - fminf(cd1, cd2) * 320.0f, 0.0f, 1.0f);
            float crack_mask = smoothstepf(0.45f, 0.72f, tile_noise(u, v, 4, 881u));
            crack *= crack_mask;

            /* Organic rainwater puddle distribution (localized crisp puddles in wheel ruts & gutters) */
            float wet_macro = tile_fbm(u, v, 3, 3, 101u);
            float gutter_wet = clampf(1.0f - fabsf(u - 0.05f) * 14.0f, 0.0f, 1.0f) * 0.12f
                             + clampf(1.0f - fabsf(u - 0.95f) * 14.0f, 0.0f, 1.0f) * 0.12f;
            float wet_score = wet_macro + track_w * 0.10f + gutter_wet;
            float puddle = smoothstepf(0.59f, 0.70f, wet_score);
            puddle_f[idx] = puddle;

            /*
             * Height field for the normal map: only the aggregate relief and
             * the cracks. The per-pixel grain is micro-roughness (blurrier
             * reflections), not tilted normals - tilting by the grain made
             * dry asphalt mirror the city like rippled water.
             */
            float h = med_grain * 0.55f + coarse_bit * 0.45f;
            h = lerpf(h, 0.5f, track_w * 0.35f);
            h -= crack * 0.60f;
            height_f[idx] = h;

            /*
             * Mineral asphalt base. Sampled as sRGB-ish and squared in the
             * shaders: 60 -> linear albedo ~0.055 (aged asphalt 0.05..0.12).
             * Puddles live only in the alpha mask: the shader darkens and
             * smooths them when the mood makes the road wet.
             */
            float speckle = (fine_grain - 0.5f) * 21.0f + (med_grain - 0.5f) * 17.0f;
            float bit_var = (coarse_bit - 0.5f) * 19.0f;
            float base_luma = 60.0f + speckle + bit_var - track_w * 7.0f;
            float r = base_luma;
            float g = base_luma + 1.0f;
            float b = base_luma + 4.5f;

            /* Dark glossy tar seal along crack */
            r = lerpf(r, 24.0f, crack * 0.75f);
            g = lerpf(g, 24.0f, crack * 0.75f);
            b = lerpf(b, 27.0f, crack * 0.75f);

            int alpha = (int)(38.0f + track_w * 48.0f + puddle * 212.0f);
            if (alpha > 255) alpha = 255;

            /* Road paint markings with subtle aggregate wear */
            float paint_wear = smoothstepf(0.22f, 0.85f, med_grain * 0.6f + fine_grain * 0.4f);
            float paint_blend = 0.0f;
            float pr = 228.0f, pg = 228.0f, pb = 226.0f;

            /* Outer white edge lines */
            if ((x >= 13 && x <= 19) || (x >= W - 20 && x <= W - 14)) {
                paint_blend = 0.78f + 0.18f * paint_wear;
            }
            /* Dashed lane dividers at 1/4 and 3/4 width */
            if (((x >= 124 && x <= 130) || (x >= 382 && x <= 388)) && ((y % 128) < 66)) {
                paint_blend = 0.74f + 0.20f * paint_wear;
            }
            /* Double warm traffic-yellow center stripes */
            if ((x >= 242 && x <= 248) || (x >= 264 && x <= 270)) {
                paint_blend = 0.82f + 0.16f * paint_wear;
                pr = 232.0f; pg = 172.0f; pb = 42.0f;
            }

            if (paint_blend > 0.0f) {
                r = lerpf(r, pr, paint_blend);
                g = lerpf(g, pg, paint_blend);
                b = lerpf(b, pb, paint_blend);
                /* paint sheds water a little faster than the open asphalt */
                alpha = (int)lerpf((float)alpha, 30.0f + puddle * 190.0f, paint_blend);
            }

            int p4 = idx * 4;
            albedo[p4 + 0] = clamp_u8_f(r);
            albedo[p4 + 1] = clamp_u8_f(g);
            albedo[p4 + 2] = clamp_u8_f(b);
            albedo[p4 + 3] = clamp_u8(alpha);
        }
    }

    /* Compute 128x128 tangent normal map via 4x4 box-averaged height & custom mip chain */
    float *h128 = (float *)malloc((size_t)(NW * NH) * sizeof(float));
    float *r128 = (float *)malloc((size_t)(NW * NH) * sizeof(float));
    float *nx_f = (float *)malloc((size_t)(NW * NH) * sizeof(float));
    float *ny_f = (float *)malloc((size_t)(NW * NH) * sizeof(float));
    float *rg_f = (float *)malloc((size_t)(NW * NH) * sizeof(float));
    float *ao_f = (float *)malloc((size_t)(NW * NH) * sizeof(float));
    if (h128 && r128 && nx_f && ny_f && rg_f && ao_f) {
        for (int ny_i = 0; ny_i < NH; ++ny_i) {
            int y0 = ny_i * 4;
            for (int nx_i = 0; nx_i < NW; ++nx_i) {
                int x0 = nx_i * 4;
                float hs = 0.0f, rs = 0.0f;
                for (int dy = 0; dy < 4; ++dy) {
                    for (int dx = 0; dx < 4; ++dx) {
                        int idx = (y0 + dy) * W + (x0 + dx);
                        hs += height_f[idx];
                        rs += rut_f[idx];
                    }
                }
                h128[ny_i * NW + nx_i] = hs * (1.0f / 16.0f);
                r128[ny_i * NW + nx_i] = rs * (1.0f / 16.0f);
            }
        }
        for (int ny_i = 0; ny_i < NH; ++ny_i) {
            int ym = (ny_i - 1 + NH) % NH;
            int yp = (ny_i + 1) % NH;
            for (int nx_i = 0; nx_i < NW; ++nx_i) {
                int xm = (nx_i - 1 + NW) % NW;
                int xp = (nx_i + 1) % NW;
                int idx = ny_i * NW + nx_i;

                /* gentle relief: typically 2..5 degrees, cracks up to ~12 */
                float dx = (h128[ny_i * NW + xp] - h128[ny_i * NW + xm]) * 0.35f;
                float dy = (h128[yp * NW + nx_i] - h128[ym * NW + nx_i]) * 0.35f;
                float track = r128[idx];

                float nx = -dx;
                float ny = -dy;
                float nz = 1.0f;
                float inv_l = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz);
                nx_f[idx] = nx * inv_l;
                ny_f[idx] = ny * inv_l;
                rg_f[idx] = lerpf(0.84f, 0.52f, track);

                float u = ((float)nx_i + 0.5f) / (float)NW;
                ao_f[idx] = 0.74f + 0.26f * smoothstepf(0.0f, 0.06f, fminf(u, 1.0f - u));
            }
        }

        *out_albedo = upload_rgba_tex(W, H, albedo);

        GLuint ntex = 0;
        glGenTextures(1, &ntex);
        glBindTexture(GL_TEXTURE_2D, ntex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);

        int lw = NW, lh = NH, level = 0;
        for (;;) {
            int n = lw * lh;
            for (int i = 0; i < n; ++i) {
                int p4 = i * 4;
                norm[p4 + 0] = clamp_u8_f((nx_f[i] * 0.5f + 0.5f) * 255.0f);
                norm[p4 + 1] = clamp_u8_f((ny_f[i] * 0.5f + 0.5f) * 255.0f);
                norm[p4 + 2] = clamp_u8_f(rg_f[i] * 255.0f);
                norm[p4 + 3] = clamp_u8_f(ao_f[i] * 255.0f);
            }
            glTexImage2D(GL_TEXTURE_2D, level, GL_RGBA, lw, lh, 0, GL_RGBA, GL_UNSIGNED_BYTE, norm);
            if (lw == 1 && lh == 1) break;

            int nw = lw > 1 ? lw / 2 : 1;
            int nh = lh > 1 ? lh / 2 : 1;
            for (int y = 0; y < nh; ++y) {
                int y0 = 2 * y < lh ? 2 * y : lh - 1;
                int y1 = 2 * y + 1 < lh ? 2 * y + 1 : lh - 1;
                for (int x = 0; x < nw; ++x) {
                    int x0 = 2 * x < lw ? 2 * x : lw - 1;
                    int x1 = 2 * x + 1 < lw ? 2 * x + 1 : lw - 1;
                    int idx4[4] = { y0 * lw + x0, y0 * lw + x1, y1 * lw + x0, y1 * lw + x1 };
                    float anx = 0.0f, any = 0.0f, anz = 0.0f, arg = 0.0f, aao = 0.0f;
                    for (int k = 0; k < 4; ++k) {
                        float xk = nx_f[idx4[k]];
                        float yk = ny_f[idx4[k]];
                        float zk = sqrtf(fmaxf(1.0f - xk * xk - yk * yk, 0.0f));
                        anx += xk; any += yk; anz += zk;
                        arg += rg_f[idx4[k]];
                        aao += ao_f[idx4[k]];
                    }
                    anx *= 0.25f; any *= 0.25f; anz *= 0.25f;
                    float len = sqrtf(anx * anx + any * any + anz * anz);
                    float toksvig = 1.0f - clampf(len, 0.0f, 1.0f);
                    anx *= 0.72f;
                    any *= 0.72f;
                    float inv_m = 1.0f / fmaxf(sqrtf(anx * anx + any * any + anz * anz), 1e-5f);
                    int dst = y * nw + x;
                    nx_f[dst] = anx * inv_m;
                    ny_f[dst] = any * inv_m;
                    rg_f[dst] = clampf(arg * 0.25f + toksvig * 0.60f + 0.045f, 0.0f, 0.96f);
                    ao_f[dst] = aao * 0.25f;
                }
            }
            lw = nw;
            lh = nh;
            level++;
        }
        *out_norm = ntex;
    } else {
        *out_albedo = 0;
        *out_norm = 0;
    }
    free(h128); free(r128); free(nx_f); free(ny_f); free(rg_f); free(ao_f);
    free(albedo);
    free(norm);
    free(height_f);
    free(puddle_f);
    free(rut_f);
}

/*
 * Architectural facade material encoding in alpha:
 *   0           = matte stucco / concrete / stone / metal frames
 *   25 .. 120   = unlit reflective glass (intensity scales cubemap Fresnel reflection)
 *   135 .. 255  = warm interior illuminated window (scales emission + subtle outer glass reflection)
 */
static GLuint build_hotel_a_tex(void) {
    const int W = 512, H = 512;
    const int COLS = 6;
    const int CW = W / COLS;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int idx = (y * W + x) * 4;
            int col = x / CW;
            if (col >= COLS) col = COLS - 1;
            int lx = x - col * CW;

            /* Detailed weathered Art Deco stucco plaster */
            float plaster_m = tile_fbm(u, v, 8, 3, 505u);
            float plaster_f = hash2d_f(x, y, 509u);
            float grime = 1.0f - 0.14f * (1.0f - smoothstepf(0.0f, 0.12f, v));
            float pilaster_shadow = (lx < 7 || lx >= CW - 7) ? 0.93f : 1.0f;
            float pilaster_edge   = (lx == 7 || lx == CW - 8) ? 1.05f : 1.0f;

            float r = (228.0f + (plaster_m - 0.5f) * 18.0f + (plaster_f - 0.5f) * 9.0f) * grime * pilaster_shadow * pilaster_edge;
            float g = (220.0f + (plaster_m - 0.5f) * 16.0f + (plaster_f - 0.5f) * 8.0f) * grime * pilaster_shadow * pilaster_edge;
            float b = (212.0f + (plaster_m - 0.5f) * 14.0f + (plaster_f - 0.5f) * 7.0f) * grime * pilaster_shadow * pilaster_edge;
            int a = 0;

            /* Subtle horizontal Art Deco stone relief bands */
            if ((y >= 74 && y <= 84) || (y >= H - 22 && y <= H - 10)) {
                float band_shade = (y == 74 || y == H - 22) ? 0.78f : 1.06f;
                r = 212.0f * band_shade;
                g = 204.0f * band_shade;
                b = 196.0f * band_shade;
            } else if (y < 72) {
                /* Ground-floor boutique hotel lobby glazing + limestone base */
                if (y < 6) {
                    /* Dark granite plinth */
                    r = 68.0f + (plaster_f - 0.5f) * 10.0f;
                    g = 64.0f + (plaster_f - 0.5f) * 10.0f;
                    b = 62.0f + (plaster_f - 0.5f) * 10.0f;
                } else if (lx >= 9 && lx <= CW - 10 && y >= 8 && y <= 64) {
                    if (lx < 12 || lx > CW - 13 || y < 11 || y > 61 || lx == CW / 2) {
                        /* Dark bronze architectural frame */
                        r = 46.0f; g = 40.0f; b = 38.0f; a = 0;
                    } else {
                        /* Warm welcoming lobby interior with vertical depth shading */
                        float h_shade = 0.75f + 0.25f * smoothstepf(12.0f, 52.0f, (float)y);
                        float curtain = 0.90f + 0.10f * sinf((float)lx * 0.35f);
                        r = 250.0f * h_shade * curtain;
                        g = 192.0f * h_shade * curtain;
                        b = 128.0f * h_shade * curtain;
                        a = 225;
                    }
                } else {
                    r *= 0.94f; g *= 0.95f; b *= 0.96f;
                }
            } else if (y >= 92 && y < H - 28) {
                /* 4 upper hotel room stories */
                int fy = (y - 92) % 98;
                int floor_idx = (y - 92) / 98;

                /* Subtle floor cornice ledge shadow */
                if (fy < 7) {
                    float sh = 0.78f + 0.03f * (float)fy;
                    r *= sh; g *= sh; b *= sh;
                }

                /* Recessed arched / chamfered hotel room window */
                int win_x0 = 15, win_x1 = CW - 16;
                int win_y0 = 15, win_y1 = 80;
                int cx = (win_x0 + win_x1) / 2;
                int arch_cy = win_y1 - 14;
                int rad = (win_x1 - win_x0) / 2;
                int dx = lx - cx;
                int dy = fy - arch_cy;

                int in_win = (lx >= win_x0 && lx <= win_x1 && fy >= win_y0 &&
                              (fy <= arch_cy || (dx * dx + dy * dy <= rad * rad)));
                int in_frame = (lx >= win_x0 - 4 && lx <= win_x1 + 4 && fy >= win_y0 - 4 &&
                                (fy <= arch_cy || (dx * dx + dy * dy <= (rad + 4) * (rad + 4))));

                if (in_win) {
                    /* Interior sash mullions */
                    if (lx == cx || fy == win_y0 + 28) {
                        r = 42.0f; g = 40.0f; b = 46.0f; a = 0;
                    } else {
                        uint32_t rh = hash2d((uint32_t)col, (uint32_t)floor_idx, 1234u);
                        int lit_roll = (int)(rh % 100u);
                        float wy_t = (float)(fy - win_y0) / (float)(win_y1 - win_y0);

                        if (lit_roll < 36) {
                            /* Warm tungsten-lit hotel interior with curtains, blinds & ceiling gradient */
                            float lamp = 0.65f + 0.35f * (1.0f - fabsf(wy_t - 0.58f) * 1.5f);
                            float blind = ((fy % 3) == 0) ? 0.80f : 1.0f;
                            float drape = (lx < win_x0 + 8 || lx > win_x1 - 8) ? 0.42f : 1.0f;
                            float shade = clampf(lamp * blind * drape, 0.20f, 0.95f);
                            int temp = (int)(rh % 4u);
                            if (temp == 0) {
                                r = 248.0f * shade; g = 192.0f * shade; b = 122.0f * shade;
                            } else if (temp == 1) {
                                r = 245.0f * shade; g = 168.0f * shade; b = 98.0f * shade;
                            } else if (temp == 2) {
                                r = 228.0f * shade; g = 206.0f * shade; b = 174.0f * shade;
                            } else {
                                r = 242.0f * shade; g = 178.0f * shade; b = 134.0f * shade;
                            }
                            a = (int)(155.0f + 70.0f * shade);
                        } else {
                            /* Dark reflective architectural glass pane */
                            float sky_g = 0.72f + 0.28f * wy_t;
                            r = 26.0f * sky_g;
                            g = 38.0f * sky_g;
                            b = 54.0f * sky_g;
                            a = 88 + (int)(rh % 28u);
                        }
                    }
                } else if (in_frame) {
                    /* Deep recessed stucco/bronze window reveal shadow */
                    r = 68.0f; g = 64.0f; b = 68.0f; a = 0;
                }
            }

            buf[idx + 0] = clamp_u8_f(r);
            buf[idx + 1] = clamp_u8_f(g);
            buf[idx + 2] = clamp_u8_f(b);
            buf[idx + 3] = clamp_u8(a);
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_hotel_b_tex(void) {
    const int W = 512, H = 512;
    const int COLS = 5;
    const int CW = W / COLS;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int idx = (y * W + x) * 4;
            int col = x / CW;
            if (col >= COLS) col = COLS - 1;
            int lx = x - col * CW;

            float plaster_m = tile_fbm(u, v, 6, 3, 617u);
            float plaster_f = hash2d_f(x, y, 619u);
            float flute = 0.96f + 0.04f * sinf((float)lx * 0.45f);
            float r = (224.0f + (plaster_m - 0.5f) * 16.0f + (plaster_f - 0.5f) * 8.0f) * flute;
            float g = (218.0f + (plaster_m - 0.5f) * 15.0f + (plaster_f - 0.5f) * 8.0f) * flute;
            float b = (210.0f + (plaster_m - 0.5f) * 14.0f + (plaster_f - 0.5f) * 8.0f) * flute;
            int a = 0;

            /* Ground floor stone rustication + warm cafe storefront */
            if (y < 76) {
                int stone_seam = ((y % 18) < 2) ? 1 : 0;
                if (lx >= 10 && lx <= CW - 11 && y >= 10 && y <= 66) {
                    if (lx < 13 || lx > CW - 14 || y < 13 || y > 63) {
                        r = 42.0f; g = 38.0f; b = 36.0f; a = 0;
                    } else {
                        float warm = 0.80f + 0.20f * sinf((float)x * 0.08f);
                        r = 248.0f * warm; g = 186.0f * warm; b = 118.0f * warm;
                        a = 215;
                    }
                } else if (stone_seam) {
                    r *= 0.72f; g *= 0.72f; b *= 0.74f;
                } else {
                    r *= 0.88f; g *= 0.87f; b *= 0.84f;
                }
            } else if (y >= 88 && y < H - 24) {
                int fy = (y - 88) % 100;
                int floor_idx = (y - 88) / 100;

                /* Horizontal streamlined Art Deco spandrel groove */
                if (fy < 12) {
                    float groove = (fy == 4 || fy == 8) ? 0.76f : 1.04f;
                    r *= groove; g *= groove; b *= groove;
                }

                /* Tall rectangular French balcony windows with iron railing bars */
                int win_x0 = 14, win_x1 = CW - 15;
                int win_y0 = 14, win_y1 = 86;
                int in_win = (lx >= win_x0 && lx <= win_x1 && fy >= win_y0 && fy <= win_y1);
                int in_frame = (lx >= win_x0 - 3 && lx <= win_x1 + 3 && fy >= win_y0 - 3 && fy <= win_y1 + 3);

                if (in_win) {
                    int railing = (fy >= win_y0 && fy <= win_y0 + 18 &&
                                   (fy == win_y0 + 18 || ((lx - win_x0) % 8 == 0)));
                    if (railing || lx == (win_x0 + win_x1) / 2) {
                        r = 36.0f; g = 38.0f; b = 44.0f; a = 0;
                    } else {
                        uint32_t rh = hash2d((uint32_t)col, (uint32_t)floor_idx, 2267u);
                        float wy_t = (float)(fy - win_y0) / (float)(win_y1 - win_y0);
                        if ((rh % 100u) < 38u) {
                            float shade = 0.65f + 0.35f * (1.0f - fabsf(wy_t - 0.55f));
                            if (((fy % 3) == 0)) shade *= 0.88f;
                            r = 252.0f * shade;
                            g = 204.0f * shade;
                            b = 142.0f * shade;
                            a = (int)(160.0f + 80.0f * shade);
                        } else {
                            float g_t = 0.65f + 0.35f * wy_t;
                            r = 20.0f * g_t;
                            g = 30.0f * g_t;
                            b = 44.0f * g_t;
                            a = 78 + (int)(rh % 25u);
                        }
                    }
                } else if (in_frame) {
                    r = 62.0f; g = 60.0f; b = 64.0f; a = 0;
                }
            }

            buf[idx + 0] = clamp_u8_f(r);
            buf[idx + 1] = clamp_u8_f(g);
            buf[idx + 2] = clamp_u8_f(b);
            buf[idx + 3] = clamp_u8(a);
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_skyscraper_a_tex(void) {
    /* Modern sleek reflective coastal glass curtain wall */
    const int W = 512, H = 512;
    const int COLS = 8, ROWS = 16;
    const int CW = W / COLS;
    const int CH = H / ROWS;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        int row = y / CH;
        int ly = y % CH;
        for (int x = 0; x < W; ++x) {
            int col = x / CW;
            int lx = x % CW;
            int idx = (y * W + x) * 4;

            /* Anodized dark aluminum mullions + floor spandrel beam */
            if (lx < 4 || lx >= CW - 4 || ly < 4 || ly >= CH - 3) {
                int bevel = (lx == 4 || ly == CH - 3) ? 10 : 0;
                buf[idx + 0] = clamp_u8(28 + bevel);
                buf[idx + 1] = clamp_u8(32 + bevel);
                buf[idx + 2] = clamp_u8(40 + bevel);
                buf[idx + 3] = 0;
                continue;
            }
            if (lx == CW / 2 || lx == CW / 2 - 1) {
                buf[idx + 0] = 32;
                buf[idx + 1] = 36;
                buf[idx + 2] = 44;
                buf[idx + 3] = 0;
                continue;
            }

            /* Opaque dark glass spandrel band along lower floor edge */
            if (ly < 9) {
                buf[idx + 0] = 22;
                buf[idx + 1] = 30;
                buf[idx + 2] = 42;
                buf[idx + 3] = 48; /* lightly reflective spandrel glass */
                continue;
            }

            uint32_t cell_h = hash2d((uint32_t)col, (uint32_t)row, 919u);
            uint32_t floor_h = hash2d(0u, (uint32_t)row, 777u);
            int lit_chance = ((floor_h % 5u) == 0u) ? 58 : 30;
            int is_lit = ((int)(cell_h % 100u) < lit_chance);

            if (!is_lit) {
                /* Unlit reflective architectural curtain-wall pane with subtle per-pane warpage tint */
                float sky_g = (float)ly / (float)CH;
                int tint = (int)(cell_h & 7u) - 3;
                buf[idx + 0] = clamp_u8(24 + (int)(sky_g * 14.0f) + tint);
                buf[idx + 1] = clamp_u8(36 + (int)(sky_g * 18.0f) + tint);
                buf[idx + 2] = clamp_u8(50 + (int)(sky_g * 22.0f) + tint * 2);
                buf[idx + 3] = clamp_u8(86 + (int)(cell_h % 30u)); /* high Fresnel reflection! */
            } else {
                float r, g, b;
                switch (cell_h % 4u) {
                    case 0: r = 255.0f; g = 216.0f; b = 152.0f; break;
                    case 1: r = 255.0f; g = 198.0f; b = 128.0f; break;
                    case 2: r = 236.0f; g = 232.0f; b = 216.0f; break;
                    default: r = 248.0f; g = 210.0f; b = 172.0f; break;
                }
                float vy = (float)ly / (float)CH;
                float ceiling_strip = 0.75f + 0.30f * smoothstepf(0.45f, 0.92f, vy);
                float blind = ((ly % 3) == 0) ? 0.85f : 1.0f;
                float edge = (lx < 7 || lx >= CW - 7) ? 0.84f : 1.0f;
                float shade = clampf(ceiling_strip * blind * edge, 0.35f, 1.05f);

                buf[idx + 0] = clamp_u8_f(r * shade);
                buf[idx + 1] = clamp_u8_f(g * shade);
                buf[idx + 2] = clamp_u8_f(b * shade);
                buf[idx + 3] = clamp_u8_f(165.0f + 75.0f * clampf(shade, 0.0f, 1.0f));
            }
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_skyscraper_b_tex(void) {
    /* Luxury coastal condo tower: horizontal architectural concrete slabs + recessed glass sliders */
    const int W = 512, H = 512;
    const int COLS = 6, ROWS = 14;
    const int CW = W / COLS;
    const int CH = H / ROWS;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        int row = y / CH;
        int ly = y % CH;
        for (int x = 0; x < W; ++x) {
            int col = x / CW;
            int lx = x % CW;
            int idx = (y * W + x) * 4;
            float grain = (hash2d_f(x, y, 1301u) - 0.5f) * 10.0f;

            /* Concrete balcony floor slab & parapet rail */
            if (ly < 10) {
                float slab_ao = (ly < 3) ? 0.72f : (ly >= 8 ? 0.86f : 1.0f);
                buf[idx + 0] = clamp_u8_f((210.0f + grain) * slab_ao);
                buf[idx + 1] = clamp_u8_f((206.0f + grain) * slab_ao);
                buf[idx + 2] = clamp_u8_f((200.0f + grain) * slab_ao);
                buf[idx + 3] = 0;
                continue;
            }
            /* Concrete column piers */
            if (lx < 7 || lx >= CW - 7) {
                float col_ao = (ly > CH - 5) ? 0.78f : 0.96f;
                buf[idx + 0] = clamp_u8_f((198.0f + grain) * col_ao);
                buf[idx + 1] = clamp_u8_f((194.0f + grain) * col_ao);
                buf[idx + 2] = clamp_u8_f((188.0f + grain) * col_ao);
                buf[idx + 3] = 0;
                continue;
            }
            /* Glass balcony balustrade + window slider mullions */
            if (ly == 16 || lx == CW / 2) {
                buf[idx + 0] = 44; buf[idx + 1] = 48; buf[idx + 2] = 56; buf[idx + 3] = 0;
                continue;
            }

            uint32_t ch = hash2d((uint32_t)col, (uint32_t)row, 2111u);
            if ((ch % 100u) < 34u) {
                float warm = (ly < 16) ? 0.62f : 0.92f;
                buf[idx + 0] = clamp_u8_f(250.0f * warm);
                buf[idx + 1] = clamp_u8_f(198.0f * warm);
                buf[idx + 2] = clamp_u8_f(134.0f * warm);
                buf[idx + 3] = (ly < 16) ? 140 : 210;
            } else {
                float vy = (float)ly / (float)CH;
                buf[idx + 0] = clamp_u8_f(22.0f + vy * 14.0f);
                buf[idx + 1] = clamp_u8_f(34.0f + vy * 18.0f);
                buf[idx + 2] = clamp_u8_f(48.0f + vy * 22.0f);
                buf[idx + 3] = 88;
            }
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_sidewalk_tex(void) {
    /* Coastal warm coral-stone / travertine boardwalk pavers (256x256 for L2 cache) */
    const int W = 256, H = 256;
    const int TILE = 32;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        int ty = y / TILE;
        int ly = y % TILE;
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            int tx = x / TILE;
            int lx = x % TILE;
            float u = (float)x / (float)W;
            int idx = (y * W + x) * 4;

            uint32_t th = hash2d((uint32_t)tx, (uint32_t)ty, 333u);
            float tile_var = ((float)(th % 20u) - 10.0f) * 1.1f;
            float pore = (tile_fbm(u, v, 24, 2, 444u) - 0.5f) * 20.0f
                       + (hash2d_f(x, y, 449u) - 0.5f) * 10.0f;

            float r = 198.0f + tile_var + pore;
            float g = 184.0f + tile_var + pore;
            float b = 166.0f + tile_var + pore * 0.9f;

            /* Subtle diamond inlay & chamfered grout joints */
            int dx = abs(lx - TILE / 2);
            int dy = abs(ly - TILE / 2);
            if (abs((dx + dy) - 12) <= 1) {
                r -= 14.0f; g -= 14.0f; b -= 12.0f;
            }
            if (lx < 1 || lx >= TILE - 1 || ly < 1 || ly >= TILE - 1) {
                r -= 48.0f; g -= 45.0f; b -= 40.0f;
            } else if (lx == 1 || ly == 1) {
                r += 10.0f; g += 10.0f; b += 8.0f;
            }

            /* Subtle coastal stone sheen in alpha */
            int alpha = (lx < 1 || ly < 1) ? 8 : 38;
            buf[idx + 0] = clamp_u8_f(r);
            buf[idx + 1] = clamp_u8_f(g);
            buf[idx + 2] = clamp_u8_f(b);
            buf[idx + 3] = clamp_u8(alpha);
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_sand_tex(void) {
    const int W = 128, H = 128;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int idx = (y * W + x) * 4;
            float macro = tile_fbm(u, v, 4, 3, 701u);
            float warp  = tile_noise(u, v, 6, 709u) * 0.55f;
            float ripple = sinf((u * 14.0f + v * 3.0f + warp) * 2.0f * (float)M_PI);
            float grain = (hash2d_f(x, y, 719u) - 0.5f) * 18.0f;

            float shade = (macro - 0.5f) * 22.0f + ripple * 8.0f + grain;
            buf[idx + 0] = clamp_u8_f(218.0f + shade);
            buf[idx + 1] = clamp_u8_f(192.0f + shade * 0.92f);
            buf[idx + 2] = clamp_u8_f(154.0f + shade * 0.80f);
            buf[idx + 3] = 0;
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_roof_tex(void) {
    const int W = 128, H = 128;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int idx = (y * W + x) * 4;
            /*
             * Light "cool roof" membrane (linear albedo ~0.35) with weathered
             * patches, water stains and the seams of the membrane sheets.
             */
            float patch = tile_fbm(u, v, 4, 3, 811u);
            float fine  = tile_noise(u, v, 32, 817u);
            float stain = tile_fbm(u, v, 3, 4, 823u);
            float gravel = (hash2d_f(x, y, 821u) - 0.5f) * 14.0f;
            float seam = ((x % 32) == 0 || (x % 32) == 31) ? 0.86f : 1.0f;

            float base = 150.0f + (patch - 0.5f) * 34.0f + (fine - 0.5f) * 12.0f + gravel;
            base -= smoothstepf(0.55f, 0.80f, stain) * 38.0f;
            base *= seam;
            buf[idx + 0] = clamp_u8_f(base + 2.0f);
            buf[idx + 1] = clamp_u8_f(base);
            buf[idx + 2] = clamp_u8_f(base - 3.0f);
            buf[idx + 3] = 0;
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_palm_bark_tex(void) {
    const int W = 128, H = 128;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        int ring_y = y % 10;
        float ring_ao = (ring_y < 2) ? 0.56f : (ring_y < 3 ? 0.80f : 1.0f);
        float ring_lip = (ring_y == 3) ? 1.12f : 1.0f;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int idx = (y * W + x) * 4;
            float fiber = tile_noise(u * 4.0f, v * 0.5f, 16, 907u);
            float grain = (hash2d_f(x, y, 911u) - 0.5f) * 18.0f;
            float s = ((fiber - 0.5f) * 26.0f + grain) * ring_ao;

            /* weathered grey-brown palm bark, linear albedo ~0.3 */
            buf[idx + 0] = clamp_u8_f((148.0f * ring_ao * ring_lip) + s);
            buf[idx + 1] = clamp_u8_f((134.0f * ring_ao * ring_lip) + s * 0.88f);
            buf[idx + 2] = clamp_u8_f((116.0f * ring_ao * ring_lip) + s * 0.76f);
            buf[idx + 3] = 0;
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_palm_frond_tex(TextureSet *ts) {
    /*
     * Pinnate palm frond texture (128x256, CLAMP_TO_EDGE):
     *   v = 0..1 along frond length (base at v=0 -> tip at v=1)
     *   u = 0..1 across frond width  (rachis spine at u=0.5)
     */
    const int W = 128, H = 256;
    unsigned char *buf = (unsigned char *)calloc((size_t)(W * H * 4), 1u);
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)(H - 1); /* 0=base, 1=tip */
        /* Frond width envelope: tapers smoothly near base and tip */
        float env = sinf(powf(clampf(v, 0.0f, 1.0f), 0.72f) * (float)M_PI);
        float max_span = 0.05f + 0.44f * env;

        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)(W - 1);
            float dx = u - 0.5f;
            float adx = fabsf(dx);
            int idx = (y * W + x) * 4;

            float rachis_half = lerpf(0.032f, 0.006f, v);
            float r = 0.0f, g = 0.0f, b = 0.0f;
            float alpha = 0.0f;

            if (adx <= rachis_half && v < 0.985f) {
                /* Central woody green-brown stem rachis */
                float ridge = 1.0f - (adx / rachis_half) * 0.35f;
                r = lerpf(126.0f, 92.0f, v) * ridge;
                g = lerpf(118.0f, 132.0f, v) * ridge;
                b = lerpf(56.0f,  46.0f, v) * ridge;
                alpha = 255.0f;
            } else if (adx <= max_span && v > 0.03f && v < 0.99f) {
                /* ~38 pairs of gracefully angled leaflets radiating outward */
                float side_sign = (dx >= 0.0f) ? 1.0f : -1.0f;
                float t_out = (adx - rachis_half) / fmaxf(max_span - rachis_half, 0.01f);
                /* Angle leaflets forward toward frond tip */
                float v_swept = v - t_out * (0.095f + 0.035f * v);
                if (v_swept > 0.02f && v_swept < 0.96f) {
                    float leaf_freq = 38.0f;
                    float leaf_id_f = v_swept * leaf_freq + side_sign * 0.25f;
                    int leaf_id = (int)floorf(leaf_id_f);
                    float lf = leaf_id_f - (float)leaf_id;
                    float dist_mid = fabsf(lf - 0.5f) * 2.0f; /* 0 at leaflet center, 1 at gap */

                    /* Tapering leaflet width from base toward sharp tip */
                    float leaf_w = (1.0f - powf(t_out, 1.35f)) * 0.78f;
                    /* Deterministic subtle leaflet variation & wind split */
                    uint32_t lh = hash2d((uint32_t)leaf_id, (uint32_t)(side_sign > 0 ? 1 : 2), 991u);
                    float len_jit = 0.86f + 0.14f * ((float)(lh & 255u) / 255.0f);

                    if (t_out <= len_jit && dist_mid < leaf_w) {
                        float edge_aa = smoothstepf(leaf_w, leaf_w - 0.16f, dist_mid)
                                      * smoothstepf(len_jit, len_jit - 0.08f, t_out);
                        float midrib = 1.0f - 0.14f * (1.0f - dist_mid);
                        float sun_tip = t_out * 0.55f + v * 0.45f;
                        float var = ((float)((lh >> 8) & 31u) - 16.0f) * 0.8f;

                        r = (48.0f + 54.0f * sun_tip + var) * midrib;
                        g = (96.0f + 52.0f * sun_tip + var) * midrib;
                        b = (32.0f + 18.0f * sun_tip) * midrib;
                        alpha = 255.0f * edge_aa;
                    }
                }
            }

            buf[idx + 0] = clamp_u8_f(r);
            buf[idx + 1] = clamp_u8_f(g);
            buf[idx + 2] = clamp_u8_f(b);
            buf[idx + 3] = clamp_u8_f(alpha);
        }
    }

    /* CPU alpha copy for the shadow bake (translucent frond shadows) */
    ts->frond_alpha = (unsigned char *)malloc((size_t)(W * H));
    if (ts->frond_alpha) {
        for (int i = 0; i < W * H; ++i) ts->frond_alpha[i] = buf[i * 4 + 3];
        ts->frond_w = W;
        ts->frond_h = H;
    }

    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, buf);

    /*
     * Manual mip chain: colour averaged with alpha weights (no dark fringes
     * from transparent texels), alpha boosted per level so thin leaflets keep
     * their alpha-test coverage in the distance instead of vanishing.
     */
    {
        int lw = W, lh = H, level = 0;
        unsigned char *src = buf;
        while (lw > 1 || lh > 1) {
            int nw = lw > 1 ? lw / 2 : 1;
            int nh = lh > 1 ? lh / 2 : 1;
            unsigned char *dst = (unsigned char *)malloc((size_t)(nw * nh * 4));
            if (!dst) break;
            ++level;
            float boost = 1.0f + 0.22f * (float)level;
            for (int y = 0; y < nh; ++y) {
                for (int x = 0; x < nw; ++x) {
                    float sr = 0, sg = 0, sb = 0, sa = 0;
                    for (int k = 0; k < 4; ++k) {
                        int sx = x * 2 + (k & 1), sy = y * 2 + (k >> 1);
                        if (sx >= lw) sx = lw - 1;
                        if (sy >= lh) sy = lh - 1;
                        const unsigned char *s = &src[(sy * lw + sx) * 4];
                        float a = (float)s[3];
                        sr += (float)s[0] * a; sg += (float)s[1] * a; sb += (float)s[2] * a;
                        sa += a;
                    }
                    unsigned char *d = &dst[(y * nw + x) * 4];
                    if (sa > 0.0f) {
                        d[0] = clamp_u8_f(sr / sa);
                        d[1] = clamp_u8_f(sg / sa);
                        d[2] = clamp_u8_f(sb / sa);
                    } else {
                        d[0] = 60; d[1] = 90; d[2] = 40;
                    }
                    d[3] = clamp_u8_f(sa * 0.25f * boost);
                }
            }
            glTexImage2D(GL_TEXTURE_2D, level, GL_RGBA, nw, nh, 0, GL_RGBA, GL_UNSIGNED_BYTE, dst);
            if (src != buf) free(src);
            src = dst;
            lw = nw;
            lh = nh;
        }
        if (src != buf) free(src);
    }
    free(buf);
    return tex;
}

static GLuint build_water_norm_tex(void) {
    /* Seamless tileable multi-octave organic ocean swell & capillary normal map */
    const int W = 256, H = 256;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    float *hf = (float *)malloc((size_t)(W * H) * sizeof(float));
    if (!buf || !hf) {
        free(buf);
        free(hf);
        return 0;
    }

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            float swell  = tile_fbm(u, v, 4, 4, 1409u) * 0.65f;
            float ripple = tile_fbm(u, v, 12, 3, 1451u) * 0.28f;
            float cap    = tile_noise(u, v, 48, 1489u) * 0.07f;
            hf[y * W + x] = swell + ripple + cap;
        }
    }

    for (int y = 0; y < H; ++y) {
        int ym = (y - 1 + H) % H;
        int yp = (y + 1) % H;
        for (int x = 0; x < W; ++x) {
            int xm = (x - 1 + W) % W;
            int xp = (x + 1) % W;
            int idx = y * W + x;

            float dx = (hf[y * W + xp] - hf[y * W + xm]) * 12.0f;
            float dy = (hf[yp * W + x] - hf[ym * W + x]) * 12.0f;
            float nx = -dx;
            float ny = -dy;
            float nz = 1.0f;
            float inv = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz);
            nx *= inv;
            ny *= inv;

            float crest = clampf(0.5f + (hf[idx] - 0.5f) * 2.2f, 0.0f, 1.0f);
            int p4 = idx * 4;
            buf[p4 + 0] = clamp_u8_f((nx * 0.5f + 0.5f) * 255.0f);
            buf[p4 + 1] = clamp_u8_f((ny * 0.5f + 0.5f) * 255.0f);
            buf[p4 + 2] = clamp_u8_f(crest * 255.0f);
            buf[p4 + 3] = 255;
        }
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(hf);
    free(buf);
    return tex;
}

static GLuint build_clouds_tex(TextureSet *ts) {
    /*
     * R = cumulus density
     * G = density sampled towards the light (self shadowing / silver lining)
     * B = high-altitude wispy cirrus streaks
     * A = sparse crisp night stars
     */
    const int W = 512, H = 512;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int idx = (y * W + x) * 4;

            /* domain-warped fbm gives billowy cumulus shapes */
            float warp_u = u + (tile_fbm(u, v, 4, 2, 1501u) - 0.5f) * 0.10f;
            float warp_v = v + (tile_fbm(u, v, 4, 2, 1511u) - 0.5f) * 0.10f;

            float f1 = tile_fbm(warp_u, warp_v, 4, 6, 1601u);
            float f2 = tile_fbm(warp_u + 0.020f, warp_v + 0.014f, 4, 6, 1601u);
            float detail = tile_fbm(u, v, 32, 2, 1621u);
            float cum = smoothstepf(0.47f, 0.74f, f1 + (detail - 0.5f) * 0.10f);
            float shd = smoothstepf(0.43f, 0.74f, f2);

            float cirrus_raw = tile_fbm(u * 2.0f + v * 0.5f, v * 0.5f, 6, 4, 1709u);
            float streak = tile_noise(u * 3.0f, v * 0.25f + u * 0.1f, 16, 1733u);
            float cirrus = smoothstepf(0.52f, 0.84f, cirrus_raw) * (0.55f + 0.45f * streak);

            uint32_t sh = hash2d((uint32_t)x, (uint32_t)y, 1801u);
            int star = ((sh % 520u) == 0u) ? (120 + (int)(sh & 127u)) : 0;

            buf[idx + 0] = clamp_u8_f(cum * 255.0f);
            buf[idx + 1] = clamp_u8_f(shd * 255.0f);
            buf[idx + 2] = clamp_u8_f(cirrus * 255.0f);
            buf[idx + 3] = clamp_u8(star);
        }
    }

    ts->cloud_r = (unsigned char *)malloc((size_t)(W * H));
    if (ts->cloud_r) {
        for (int i = 0; i < W * H; ++i) ts->cloud_r[i] = buf[i * 4];
        ts->cloud_w = W;
        ts->cloud_h = H;
    }

    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

static GLuint build_glow_tex(void) {
    /* Smooth Gaussian radial optical halo + subtle core glint */
    const int W = 64, H = 64;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;

    for (int y = 0; y < H; ++y) {
        float ny = ((float)y + 0.5f) / (float)H * 2.0f - 1.0f;
        for (int x = 0; x < W; ++x) {
            float nx = ((float)x + 0.5f) / (float)W * 2.0f - 1.0f;
            float r = sqrtf(nx * nx + ny * ny);
            float fall = clampf(1.0f - r, 0.0f, 1.0f);
            float g = expf(-r * r * 5.2f) * fall * fall;
            float core = expf(-r * r * 24.0f) * 0.55f;
            float val = clampf(g + core, 0.0f, 1.0f);
            unsigned char v8 = clamp_u8_f(val * 255.0f);

            int idx = (y * W + x) * 4;
            buf[idx + 0] = 255;
            buf[idx + 1] = 255;
            buf[idx + 2] = 255;
            buf[idx + 3] = v8;
        }
    }

    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, buf);
    free(buf);
    return tex;
}

static GLuint build_sun_tex(void) {
    /* Sun disc sprite: limb-darkened disc (r < 0.22) + tight aureole */
    const int W = 128, H = 128;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;
    for (int y = 0; y < H; ++y) {
        float ny = ((float)y + 0.5f) / (float)H * 2.0f - 1.0f;
        for (int x = 0; x < W; ++x) {
            float nx = ((float)x + 0.5f) / (float)W * 2.0f - 1.0f;
            float r = sqrtf(nx * nx + ny * ny);
            float rd = r / 0.22f;
            float disc = clampf((1.0f - rd) * 14.0f, 0.0f, 1.0f);
            float limb = 0.78f + 0.22f * sqrtf(fmaxf(1.0f - rd * rd, 0.0f));
            float aura = expf(-r * r * 22.0f) * 0.42f + expf(-r * 6.0f) * 0.10f;
            float fall = clampf((1.0f - r) * 3.0f, 0.0f, 1.0f);
            float val = clampf(disc * limb + aura * fall, 0.0f, 1.0f);
            int idx = (y * W + x) * 4;
            /* slightly warmer outer glow, white-hot core */
            buf[idx + 0] = 255;
            buf[idx + 1] = clamp_u8_f(255.0f * (0.86f + 0.14f * disc));
            buf[idx + 2] = clamp_u8_f(255.0f * (0.66f + 0.34f * disc));
            buf[idx + 3] = clamp_u8_f(val * 255.0f);
        }
    }
    GLuint tex = upload_rgba_tex_mode(W, H, buf, GL_CLAMP_TO_EDGE, GL_CLAMP_TO_EDGE);
    free(buf);
    return tex;
}

static GLuint build_plaza_tex(void) {
    /* Large concrete paving slabs for the city blocks behind Ocean Drive */
    const int W = 256, H = 256;
    const int TILE = 64;
    unsigned char *buf = (unsigned char *)malloc((size_t)(W * H * 4));
    if (!buf) return 0;
    for (int y = 0; y < H; ++y) {
        float v = (float)y / (float)H;
        int ty = y / TILE, ly = y % TILE;
        for (int x = 0; x < W; ++x) {
            float u = (float)x / (float)W;
            int tx = x / TILE, lx = x % TILE;
            uint32_t th = hash2d((uint32_t)tx, (uint32_t)ty, 2203u);
            float slab = ((float)(th % 24u) - 12.0f) * 0.9f;
            float stain = (tile_fbm(u, v, 8, 4, 2207u) - 0.5f) * 34.0f;
            float grain = (hash2d_f(x, y, 2213u) - 0.5f) * 12.0f;
            float base = 150.0f + slab + stain + grain;
            if (lx < 2 || ly < 2) base *= 0.62f;
            int idx = (y * W + x) * 4;
            buf[idx + 0] = clamp_u8_f(base);
            buf[idx + 1] = clamp_u8_f(base * 0.98f);
            buf[idx + 2] = clamp_u8_f(base * 0.95f);
            buf[idx + 3] = clamp_u8_f((lx < 2 || ly < 2) ? 6.0f : 22.0f);
        }
    }
    GLuint tex = upload_rgba_tex(W, H, buf);
    free(buf);
    return tex;
}

void textures_init(TextureSet *ts) {
    if (!ts) return;
    memset(ts, 0, sizeof(*ts));
    ts->id[TEX_WHITE]        = build_white_tex();
    build_road_textures(&ts->id[TEX_ROAD], &ts->id[TEX_ROAD_NORM]);
    ts->id[TEX_HOTEL_A]      = build_hotel_a_tex();
    ts->id[TEX_HOTEL_B]      = build_hotel_b_tex();
    ts->id[TEX_SKYSCRAPER_A] = build_skyscraper_a_tex();
    ts->id[TEX_SKYSCRAPER_B] = build_skyscraper_b_tex();
    ts->id[TEX_SIDEWALK]     = build_sidewalk_tex();
    ts->id[TEX_SAND]         = build_sand_tex();
    ts->id[TEX_ROOF]         = build_roof_tex();
    ts->id[TEX_PALM_BARK]    = build_palm_bark_tex();
    ts->id[TEX_PALM_FROND]   = build_palm_frond_tex(ts);
    ts->id[TEX_WATER_NORM]   = build_water_norm_tex();
    ts->id[TEX_CLOUDS]       = build_clouds_tex(ts);
    ts->id[TEX_GLOW]         = build_glow_tex();
    ts->id[TEX_SUN]          = build_sun_tex();
    ts->id[TEX_PLAZA]        = build_plaza_tex();
}

void textures_cleanup(TextureSet *ts) {
    if (!ts) return;
    for (int i = 0; i < TEX_COUNT; ++i) {
        if (ts->id[i]) {
            glDeleteTextures(1, &ts->id[i]);
            ts->id[i] = 0;
        }
    }
    free(ts->frond_alpha);
    free(ts->cloud_r);
    ts->frond_alpha = NULL;
    ts->cloud_r = NULL;
}
