// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "cpu_filters.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* ---------------- Standalone FIPS 180-4 SHA-256 ---------------- */

typedef struct {
    uint32_t state[8];
    uint64_t bitlen;
    uint8_t  data[64];
    size_t   datalen;
} Sha256Ctx;

static inline uint32_t rotr32(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32u - n));
}

static void sha256_transform(Sha256Ctx *ctx, const uint8_t data[64]) {
    static const uint32_t k[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
        0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
        0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
        0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
        0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
        0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
        0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
        0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
        0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
    };

    uint32_t m[64];
    for (int i = 0, j = 0; i < 16; ++i, j += 4) {
        m[i] = ((uint32_t)data[j] << 24)
             | ((uint32_t)data[j + 1] << 16)
             | ((uint32_t)data[j + 2] << 8)
             | ((uint32_t)data[j + 3]);
    }
    for (int i = 16; i < 64; ++i) {
        uint32_t s0 = rotr32(m[i - 15], 7u) ^ rotr32(m[i - 15], 18u) ^ (m[i - 15] >> 3);
        uint32_t s1 = rotr32(m[i - 2], 17u) ^ rotr32(m[i - 2], 19u) ^ (m[i - 2] >> 10);
        m[i] = m[i - 16] + s0 + m[i - 7] + s1;
    }

    uint32_t a = ctx->state[0];
    uint32_t b = ctx->state[1];
    uint32_t c = ctx->state[2];
    uint32_t d = ctx->state[3];
    uint32_t e = ctx->state[4];
    uint32_t f = ctx->state[5];
    uint32_t g = ctx->state[6];
    uint32_t h = ctx->state[7];

    for (int i = 0; i < 64; ++i) {
        uint32_t s1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + s1 + ch + k[i] + m[i];
        uint32_t s0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = s0 + maj;

        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }

    ctx->state[0] += a; ctx->state[1] += b; ctx->state[2] += c; ctx->state[3] += d;
    ctx->state[4] += e; ctx->state[5] += f; ctx->state[6] += g; ctx->state[7] += h;
}

static void sha256_init(Sha256Ctx *ctx) {
    ctx->datalen = 0u;
    ctx->bitlen = 0u;
    ctx->state[0] = 0x6a09e667u; ctx->state[1] = 0xbb67ae85u;
    ctx->state[2] = 0x3c6ef372u; ctx->state[3] = 0xa54ff53au;
    ctx->state[4] = 0x510e527fu; ctx->state[5] = 0x9b05688cu;
    ctx->state[6] = 0x1f83d9abu; ctx->state[7] = 0x5be0cd19u;
}

static void sha256_update(Sha256Ctx *ctx, const uint8_t *data, size_t len) {
    for (size_t i = 0u; i < len; ++i) {
        ctx->data[ctx->datalen] = data[i];
        ctx->datalen++;
        if (ctx->datalen == 64u) {
            sha256_transform(ctx, ctx->data);
            ctx->bitlen += 512u;
            ctx->datalen = 0u;
        }
    }
}

static void sha256_final(Sha256Ctx *ctx, uint8_t hash[32]) {
    size_t i = ctx->datalen;
    if (ctx->datalen < 56u) {
        ctx->data[i++] = 0x80u;
        while (i < 56u) {
            ctx->data[i++] = 0x00u;
        }
    } else {
        ctx->data[i++] = 0x80u;
        while (i < 64u) {
            ctx->data[i++] = 0x00u;
        }
        sha256_transform(ctx, ctx->data);
        memset(ctx->data, 0, 56u);
    }
    ctx->bitlen += (uint64_t)ctx->datalen * 8u;
    for (int b = 0; b < 8; ++b) {
        ctx->data[63 - b] = (uint8_t)((ctx->bitlen >> (b * 8)) & 0xFFu);
    }
    sha256_transform(ctx, ctx->data);
    for (int w = 0; w < 8; ++w) {
        hash[w * 4 + 0] = (uint8_t)((ctx->state[w] >> 24) & 0xFFu);
        hash[w * 4 + 1] = (uint8_t)((ctx->state[w] >> 16) & 0xFFu);
        hash[w * 4 + 2] = (uint8_t)((ctx->state[w] >> 8) & 0xFFu);
        hash[w * 4 + 3] = (uint8_t)(ctx->state[w] & 0xFFu);
    }
}

static void sha256_hex(const void *buf, size_t len, char out_hex[65]) {
    static const char hex[] = "0123456789abcdef";
    uint8_t digest[32];
    Sha256Ctx ctx;
    sha256_init(&ctx);
    sha256_update(&ctx, (const uint8_t *)buf, len);
    sha256_final(&ctx, digest);
    for (int i = 0; i < 32; ++i) {
        out_hex[i * 2]     = hex[(digest[i] >> 4) & 0xFu];
        out_hex[i * 2 + 1] = hex[digest[i] & 0xFu];
    }
    out_hex[64] = '\0';
}

/* ---------------- Input Pattern & PPM Loader ---------------- */

static int load_ppm_rgba32(const char *path, uint32_t *dst, uint32_t expect_w, uint32_t expect_h) {
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        return -1;
    }
    char magic[4] = {0};
    if (fscanf(fp, "%2s", magic) != 1 || strcmp(magic, "P6") != 0) {
        fclose(fp);
        return -1;
    }
    int c = fgetc(fp);
    while (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '#') {
        if (c == '#') {
            while ((c = fgetc(fp)) != '\n' && c != EOF) {}
        } else {
            c = fgetc(fp);
        }
    }
    if (c != EOF) {
        ungetc(c, fp);
    }
    int w = 0, h = 0, maxv = 0;
    if (fscanf(fp, "%d %d %d", &w, &h, &maxv) != 3 ||
        w != (int)expect_w || h != (int)expect_h || maxv != 255) {
        fclose(fp);
        return -1;
    }
    fgetc(fp);

    size_t npix = (size_t)w * (size_t)h;
    uint8_t *rgb = (uint8_t *)malloc(npix * 3u);
    if (!rgb) {
        fclose(fp);
        return -1;
    }
    if (fread(rgb, 1u, npix * 3u, fp) != npix * 3u) {
        free(rgb);
        fclose(fp);
        return -1;
    }
    fclose(fp);

    for (size_t i = 0u; i < npix; ++i) {
        dst[i] = 0xFF000000u
               | ((uint32_t)rgb[i * 3u + 2u] << 16)
               | ((uint32_t)rgb[i * 3u + 1u] << 8)
               | (uint32_t)rgb[i * 3u + 0u];
    }
    free(rgb);
    return 0;
}

static void generate_selftest_pattern(uint32_t *dst, uint32_t w, uint32_t h) {
    for (uint32_t y = 0u; y < h; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            uint8_t checker = (((x / 32u) ^ (y / 32u)) & 1u) ? 40u : 0u;
            uint8_t r = (uint8_t)((x * 255u) / w);
            uint8_t g = (uint8_t)((y * 255u) / h);
            uint8_t b = (uint8_t)(128u + checker);
            dst[(size_t)y * (size_t)w + (size_t)x] =
                0xFF000000u | ((uint32_t)b << 16) | ((uint32_t)g << 8) | (uint32_t)r;
        }
    }
}

/* ---------------- Timing & Statistics ---------------- */

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec * 1e-6;
}

static int cmp_double(const void *a, const void *b) {
    double da = *(const double *)a;
    double db = *(const double *)b;
    if (da < db) return -1;
    if (da > db) return 1;
    return 0;
}

typedef struct {
    const char *name;
    uint32_t    src_w;
    uint32_t    src_h;
    uint32_t    mode;
    double      min_ms;
    double      median_ms;
    double      mean_ms;
    double      p95_ms;
    double      max_ms;
    double      in_mp_s;
    double      out_mp_s;
    char        sha256[65];
} BenchResult;

static int run_benchmark_case(
    const char     *name,
    const uint32_t *src,
    uint32_t        src_w,
    uint32_t        src_h,
    uint32_t        mode,
    uint32_t        sobel_cfg,
    uint32_t        conv_cfg,
    uint32_t        nv_cfg,
    int             iters,
    int             threads,
    BenchResult    *out
) {
    const size_t dst_words = (size_t)OD_ATLAS_W * (size_t)OD_ATLAS_H;
    const size_t dst_bytes = dst_words * sizeof(uint32_t);
    uint32_t *dst = (uint32_t *)calloc(dst_words, sizeof(uint32_t));
    double *samples = (double *)calloc((size_t)iters, sizeof(double));
    if (!dst || !samples) {
        free(dst);
        free(samples);
        return -1;
    }

    /* Warmup */
    for (int w = 0; w < 2; ++w) {
        if (od_cpu_filters_run(src, dst, src_w, src_h, src_w * 4u, OD_ATLAS_W * 4u,
                               mode, sobel_cfg, conv_cfg, 0u, 0u, 0u, nv_cfg, threads) != 0) {
            free(dst);
            free(samples);
            return -1;
        }
    }

    double sum = 0.0;
    for (int i = 0; i < iters; ++i) {
        double t0 = now_ms();
        int rc = od_cpu_filters_run(src, dst, src_w, src_h, src_w * 4u, OD_ATLAS_W * 4u,
                                    mode, sobel_cfg, conv_cfg, 0u, 0u, 0u, nv_cfg, threads);
        double t1 = now_ms();
        if (rc != 0) {
            free(dst);
            free(samples);
            return -1;
        }
        samples[i] = t1 - t0;
        sum += samples[i];
    }

    qsort(samples, (size_t)iters, sizeof(double), cmp_double);
    size_t n = (size_t)iters;
    size_t p95_idx = (95u * n + 99u) / 100u;
    if (p95_idx > 0u) {
        p95_idx--;
    }
    if (p95_idx >= n) {
        p95_idx = n - 1u;
    }

    out->name = name;
    out->src_w = src_w;
    out->src_h = src_h;
    out->mode = mode;
    out->min_ms = samples[0];
    out->max_ms = samples[n - 1u];
    out->median_ms = (n % 2u == 1u)
                   ? samples[n / 2u]
                   : 0.5 * (samples[n / 2u - 1u] + samples[n / 2u]);
    out->mean_ms = sum / (double)n;
    out->p95_ms = samples[p95_idx];

    double in_mp = ((double)src_w * (double)src_h) / 1e6;
    double out_mp = ((double)OD_ATLAS_W * (double)OD_ATLAS_H) / 1e6;
    out->in_mp_s = (out->mean_ms > 0.0) ? (in_mp / (out->mean_ms / 1000.0)) : 0.0;
    out->out_mp_s = (out->mean_ms > 0.0) ? (out_mp / (out->mean_ms / 1000.0)) : 0.0;

    sha256_hex(dst, dst_bytes, out->sha256);

    printf("[bench] %-10s (%ux%u, %dT, %d iters): "
           "min=%.3f median=%.3f mean=%.3f p95=%.3f max=%.3f ms | "
           "in=%.2f MP/s out=%.2f MP/s | sha256=%s\n",
           out->name, src_w, src_h, threads, iters,
           out->min_ms, out->median_ms, out->mean_ms, out->p95_ms, out->max_ms,
           out->in_mp_s, out->out_mp_s, out->sha256);

    free(dst);
    free(samples);
    return 0;
}

static int verify_1t_vs_4t(
    const char     *label,
    const uint32_t *src,
    uint32_t        src_w,
    uint32_t        src_h,
    uint32_t        mode,
    uint32_t        sobel_cfg,
    uint32_t        conv_cfg,
    uint32_t        nv_cfg
) {
    const size_t dst_words = (size_t)OD_ATLAS_W * (size_t)OD_ATLAS_H;
    const size_t dst_bytes = dst_words * sizeof(uint32_t);
    uint32_t *dst1 = (uint32_t *)calloc(dst_words, sizeof(uint32_t));
    uint32_t *dst4 = (uint32_t *)calloc(dst_words, sizeof(uint32_t));
    if (!dst1 || !dst4) {
        free(dst1);
        free(dst4);
        return -1;
    }

    uint32_t dst_stride = (mode & OD_MODE_STRIP_1X4) ? (OD_TILE_W * 4u * 4u) : (OD_ATLAS_W * 4u);
    int rc1 = od_cpu_filters_run(src, dst1, src_w, src_h, src_w * 4u, dst_stride,
                                 mode, sobel_cfg, conv_cfg, 0u, 0u, 0u, nv_cfg, 1);
    int rc4 = od_cpu_filters_run(src, dst4, src_w, src_h, src_w * 4u, dst_stride,
                                 mode, sobel_cfg, conv_cfg, 0u, 0u, 0u, nv_cfg, 4);
    if (rc1 != 0 || rc4 != 0) {
        fprintf(stderr, "[verify] ERROR: execution failed for %s (rc1=%d rc4=%d)\n",
                label, rc1, rc4);
        free(dst1);
        free(dst4);
        return -1;
    }

    char h1[65], h4[65];
    sha256_hex(dst1, dst_bytes, h1);
    sha256_hex(dst4, dst_bytes, h4);

    if (memcmp(dst1, dst4, dst_bytes) != 0 || strcmp(h1, h4) != 0) {
        for (size_t i = 0u; i < dst_words; ++i) {
            if (dst1[i] != dst4[i]) {
                fprintf(stderr, "[verify] FAIL %s: mismatch at word %zu (1T=0x%08x 4T=0x%08x)\n",
                        label, i, dst1[i], dst4[i]);
                break;
            }
        }
        free(dst1);
        free(dst4);
        return -1;
    }

    printf("[verify] PASS %-22s 1T==4T bit-exact (memcmp=0, sha256=%s)\n", label, h1);
    free(dst1);
    free(dst4);
    return 0;
}

static void print_usage(const char *argv0) {
    printf("Usage: %s [options]\n"
           "  --iters N                  Number of timed iterations (default: 25)\n"
           "  --threads 1|4              Worker thread count (default: 1)\n"
           "  --mode direct|downscale|both  Benchmark mode (default: both)\n"
           "  --ppm <1280x720.ppm>       Optional P6 1280x720 input PPM\n"
           "  --json-out <path>          Write JSON summary to <path>\n"
           "  --verify-threads           Verify 1T vs 4T bit-exact equality\n"
           "  -h, --help                 Show this help\n",
           argv0);
}

int main(int argc, char **argv) {
    int iters = 25;
    int threads = 1;
    const char *mode_str = "both";
    const char *ppm_path = NULL;
    const char *json_path = NULL;
    int verify_threads = 0;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--iters") == 0 && i + 1 < argc) {
            iters = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--threads") == 0 && i + 1 < argc) {
            threads = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            mode_str = argv[++i];
        } else if (strcmp(argv[i], "--ppm") == 0 && i + 1 < argc) {
            ppm_path = argv[++i];
        } else if (strcmp(argv[i], "--json-out") == 0 && i + 1 < argc) {
            json_path = argv[++i];
        } else if (strcmp(argv[i], "--verify-threads") == 0) {
            verify_threads = 1;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown or incomplete option: %s\n", argv[i]);
            print_usage(argv[0]);
            return 2;
        }
    }

    if (iters < 1 || threads < 1) {
        fprintf(stderr, "ERROR: --iters and --threads must be >= 1\n");
        return 2;
    }

    int run_downscale = (strcmp(mode_str, "downscale") == 0 || strcmp(mode_str, "both") == 0);
    int run_direct    = (strcmp(mode_str, "direct") == 0 || strcmp(mode_str, "both") == 0);
    if (!run_downscale && !run_direct) {
        fprintf(stderr, "ERROR: --mode must be direct, downscale, or both (got '%s')\n", mode_str);
        return 2;
    }

    uint32_t *src_1280 = (uint32_t *)malloc((size_t)OD_MAX_SRC_W * (size_t)OD_MAX_SRC_H * sizeof(uint32_t));
    uint32_t *src_320  = (uint32_t *)malloc((size_t)OD_TILE_W * (size_t)OD_TILE_H * sizeof(uint32_t));
    if (!src_1280 || !src_320) {
        fprintf(stderr, "ERROR: out of memory allocating input frames\n");
        free(src_1280);
        free(src_320);
        return 1;
    }

    if (ppm_path != NULL) {
        if (load_ppm_rgba32(ppm_path, src_1280, OD_MAX_SRC_W, OD_MAX_SRC_H) != 0) {
            fprintf(stderr, "ERROR: failed to load 1280x720 P6 PPM: %s\n", ppm_path);
            free(src_1280);
            free(src_320);
            return 1;
        }
        printf("[bench] Loaded 1280x720 PPM: %s\n", ppm_path);
    } else {
        generate_selftest_pattern(src_1280, OD_MAX_SRC_W, OD_MAX_SRC_H);
        printf("[bench] Using deterministic 1280x720 selftest pattern\n");
    }

    for (uint32_t y = 0u; y < OD_TILE_H; ++y) {
        for (uint32_t x = 0u; x < OD_TILE_W; ++x) {
            src_320[(size_t)y * OD_TILE_W + x] =
                src_1280[(size_t)(y * 4u) * OD_MAX_SRC_W + (size_t)(x * 4u)];
        }
    }

    BenchResult results[2];
    int nres = 0;

    if (run_downscale) {
        if (run_benchmark_case("downscale", src_1280, OD_MAX_SRC_W, OD_MAX_SRC_H,
                               OD_MODE_DOWNSCALE_4X,
                               OD_DEFAULT_SOBEL_CFG, OD_DEFAULT_CONV_CFG, OD_DEFAULT_NV_CFG,
                               iters, threads, &results[nres]) != 0) {
            free(src_1280);
            free(src_320);
            return 1;
        }
        nres++;
    }

    if (run_direct) {
        if (run_benchmark_case("direct", src_320, OD_TILE_W, OD_TILE_H,
                               0u,
                               OD_DEFAULT_SOBEL_CFG, OD_DEFAULT_CONV_CFG, OD_DEFAULT_NV_CFG,
                               iters, threads, &results[nres]) != 0) {
            free(src_1280);
            free(src_320);
            return 1;
        }
        nres++;
    }

    int verify_ok = 1;
    if (verify_threads) {
        if (run_downscale) {
            if (verify_1t_vs_4t("downscale_default", src_1280, OD_MAX_SRC_W, OD_MAX_SRC_H,
                                OD_MODE_DOWNSCALE_4X,
                                OD_DEFAULT_SOBEL_CFG, OD_DEFAULT_CONV_CFG, OD_DEFAULT_NV_CFG) != 0) {
                verify_ok = 0;
            }
            if (verify_1t_vs_4t("downscale_bgra_flip", src_1280, OD_MAX_SRC_W, OD_MAX_SRC_H,
                                OD_MODE_DOWNSCALE_4X | OD_MODE_BGRA_SWAP | OD_MODE_FLIP_Y | OD_MODE_STRIP_1X4,
                                OD_DEFAULT_SOBEL_CFG, OD_PACK_CONV(2, 0, 4), OD_PACK_NV(40, 2, 1)) != 0) {
                verify_ok = 0;
            }
        }
        if (run_direct) {
            if (verify_1t_vs_4t("direct_default", src_320, OD_TILE_W, OD_TILE_H,
                                0u,
                                OD_DEFAULT_SOBEL_CFG, OD_DEFAULT_CONV_CFG, OD_DEFAULT_NV_CFG) != 0) {
                verify_ok = 0;
            }
            if (verify_1t_vs_4t("direct_bgra_flip_retro", src_320, OD_TILE_W, OD_TILE_H,
                                OD_MODE_BGRA_SWAP | OD_MODE_FLIP_Y,
                                OD_DEFAULT_SOBEL_CFG, OD_PACK_CONV(1, 0, 0), OD_PACK_NV(32, 2, 1)) != 0) {
                verify_ok = 0;
            }
        }
    }

    if (json_path != NULL) {
        FILE *fp = fopen(json_path, "w");
        if (!fp) {
            fprintf(stderr, "ERROR: failed to open --json-out path: %s\n", json_path);
            free(src_1280);
            free(src_320);
            return 1;
        }
        fprintf(fp, "{\n");
        fprintf(fp, "  \"iters\": %d,\n", iters);
        fprintf(fp, "  \"threads\": %d,\n", threads);
        fprintf(fp, "  \"verify_threads\": %s,\n", verify_threads ? "true" : "false");
        fprintf(fp, "  \"verify_threads_passed\": %s,\n", verify_ok ? "true" : "false");
        fprintf(fp, "  \"results\": [\n");
        for (int i = 0; i < nres; ++i) {
            const BenchResult *r = &results[i];
            fprintf(fp,
                    "    {\n"
                    "      \"mode\": \"%s\",\n"
                    "      \"src_w\": %u,\n"
                    "      \"src_h\": %u,\n"
                    "      \"min_ms\": %.6f,\n"
                    "      \"median_ms\": %.6f,\n"
                    "      \"mean_ms\": %.6f,\n"
                    "      \"p95_ms\": %.6f,\n"
                    "      \"max_ms\": %.6f,\n"
                    "      \"in_mp_s\": %.6f,\n"
                    "      \"out_mp_s\": %.6f,\n"
                    "      \"sha256\": \"%s\"\n"
                    "    }%s\n",
                    r->name, r->src_w, r->src_h,
                    r->min_ms, r->median_ms, r->mean_ms, r->p95_ms, r->max_ms,
                    r->in_mp_s, r->out_mp_s, r->sha256,
                    (i + 1 < nres) ? "," : "");
        }
        fprintf(fp, "  ]\n}\n");
        fclose(fp);
        printf("[bench] Wrote JSON summary: %s\n", json_path);
    }

    free(src_1280);
    free(src_320);
    return verify_ok ? 0 : 1;
}
