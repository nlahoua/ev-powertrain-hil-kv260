// SPDX-License-Identifier: MIT
#include "bake.h"

#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define BAKE_MAX_THREADS 16

void occ_init(OccList *o) {
    o->t = NULL;
    o->count = 0;
    o->cap = 0;
}

void occ_free(OccList *o) {
    free(o->t);
    o->t = NULL;
    o->count = 0;
    o->cap = 0;
}

void occ_add(OccList *o, const OccTri *t) {
    if (o->count >= o->cap) {
        int nc = o->cap ? o->cap * 2 : 8192;
        OccTri *n = (OccTri *)realloc(o->t, (size_t)nc * sizeof(OccTri));
        if (!n) return;
        o->t = n;
        o->cap = nc;
    }
    o->t[o->count++] = *t;
}

int bake_cpu_count(void) {
#ifdef _SC_NPROCESSORS_ONLN
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n >= 1) return n > BAKE_MAX_THREADS ? BAKE_MAX_THREADS : (int)n;
#endif
    return 1;
}

/* ------------------------------------------------------------------ */
/* Row-parallel loops                                                  */
/* ------------------------------------------------------------------ */

/*
 * Every phase writes each texel row from exactly one chunk, and a chunk
 * processes triangles and lamps in list order, so the result is the same
 * bit for bit on any number of threads.
 */
typedef void (*RowFn)(void *ctx, int r0, int r1);

typedef struct {
    RowFn fn;
    void *ctx;
    int rows, chunk, next;
    pthread_mutex_t lock;
} RowJob;

static void *row_worker(void *arg) {
    RowJob *job = (RowJob *)arg;
    for (;;) {
        pthread_mutex_lock(&job->lock);
        int r0 = job->next;
        if (r0 < job->rows) job->next += job->chunk;
        pthread_mutex_unlock(&job->lock);
        if (r0 >= job->rows) break;
        int r1 = r0 + job->chunk < job->rows ? r0 + job->chunk : job->rows;
        job->fn(job->ctx, r0, r1);
    }
    return NULL;
}

static void parallel_rows(int threads, int rows, int chunk, RowFn fn, void *ctx) {
    if (rows <= 0) return;
    if (chunk < 1) chunk = 1;
    int nchunks = (rows + chunk - 1) / chunk;
    if (threads > nchunks) threads = nchunks;
    if (threads > BAKE_MAX_THREADS) threads = BAKE_MAX_THREADS;
    if (threads <= 1) {
        fn(ctx, 0, rows);
        return;
    }
    RowJob job;
    job.fn = fn;
    job.ctx = ctx;
    job.rows = rows;
    job.chunk = chunk;
    job.next = 0;
    if (pthread_mutex_init(&job.lock, NULL) != 0) {
        fn(ctx, 0, rows);
        return;
    }
    pthread_t tid[BAKE_MAX_THREADS];
    int started = 0;
    for (int k = 1; k < threads; ++k) {
        if (pthread_create(&tid[started], NULL, row_worker, &job) != 0) break;
        started++;
    }
    row_worker(&job); /* the calling thread takes chunks as well */
    for (int k = 0; k < started; ++k) pthread_join(tid[k], NULL);
    pthread_mutex_destroy(&job.lock);
}

/* ------------------------------------------------------------------ */
/* Rasterization                                                       */
/* ------------------------------------------------------------------ */

static float sample_alpha(const AlphaMap *am, float u, float v) {
    if (!am || !am->a) return 1.0f;
    u = clampf(u, 0.0f, 1.0f);
    v = clampf(v, 0.0f, 1.0f);
    int x = (int)(u * (float)(am->w - 1) + 0.5f);
    int y = (int)(v * (float)(am->h - 1) + 0.5f);
    return (float)am->a[y * am->w + x] * (1.0f / 255.0f);
}

static inline float edge2(float ax, float az, float bx, float bz, float cx, float cz) {
    return (bx - ax) * (cz - az) - (bz - az) * (cx - ax);
}

/* A triangle projected to texel space, with its clamped texel bounds */
typedef struct {
    float qx[3], qz[3], hy[3];
    float inv; /* 1 / signed area */
    int i0, i1, j0, j1;
    int tri;   /* index into the occluder list */
    int write_entry;
} ProjTri;

/* 0 if the triangle is degenerate or misses the W x H target */
static int project_tri(ProjTri *pt, int W, int H) {
    const float *qx = pt->qx, *qz = pt->qz;
    float area = edge2(qx[0], qz[0], qx[1], qz[1], qx[2], qz[2]);
    if (fabsf(area) < 1e-6f) return 0;
    float minx = fminf(fminf(qx[0], qx[1]), qx[2]);
    float maxx = fmaxf(fmaxf(qx[0], qx[1]), qx[2]);
    float minz = fminf(fminf(qz[0], qz[1]), qz[2]);
    float maxz = fmaxf(fmaxf(qz[0], qz[1]), qz[2]);
    int i0 = (int)floorf(minx), i1 = (int)ceilf(maxx);
    int j0 = (int)floorf(minz), j1 = (int)ceilf(maxz);
    if (i1 < 0 || j1 < 0 || i0 >= W || j0 >= H) return 0;
    pt->inv = 1.0f / area;
    pt->i0 = i0 < 0 ? 0 : i0;
    pt->j0 = j0 < 0 ? 0 : j0;
    pt->i1 = i1 > W - 1 ? W - 1 : i1;
    pt->j1 = j1 > H - 1 ? H - 1 : j1;
    return 1;
}

typedef struct {
    int W, H;
    float *hentry;
    float *hall;
    float *trans;
} ShadowTargets;

/*
 * Rasterize the rows [r0, r1) of one sun-projected occluder triangle.
 * Everything the loop reads is copied to locals first: the stores into the
 * float targets could alias the struct fields and force a reload per texel.
 */
static void raster_shadow_rows(const ShadowTargets *st, const ProjTri *pt, const OccTri *t,
                               const AlphaMap *am, int r0, int r1) {
    const float qx0 = pt->qx[0], qx1 = pt->qx[1], qx2 = pt->qx[2];
    const float qz0 = pt->qz[0], qz1 = pt->qz[1], qz2 = pt->qz[2];
    const float hy0 = pt->hy[0], hy1 = pt->hy[1], hy2 = pt->hy[2];
    const float inv = pt->inv;
    const int i0 = pt->i0, i1 = pt->i1, write_entry = pt->write_entry;
    const int alpha_tested = t->alpha_tested;
    const float tu0 = t->u[0], tu1 = t->u[1], tu2 = t->u[2];
    const float tv0 = t->v[0], tv1 = t->v[1], tv2 = t->v[2];
    const int W = st->W;
    float *const hentry = st->hentry, *const hall = st->hall, *const trans = st->trans;
    int j0 = pt->j0 > r0 ? pt->j0 : r0;
    int j1 = pt->j1 < r1 - 1 ? pt->j1 : r1 - 1;
    for (int j = j0; j <= j1; ++j) {
        float pz = (float)j + 0.5f;
        float *row_he = hentry + (size_t)j * W;
        float *row_ha = hall + (size_t)j * W;
        float *row_tr = trans + (size_t)j * W;
        for (int i = i0; i <= i1; ++i) {
            float px = (float)i + 0.5f;
            float w0 = edge2(qx1, qz1, qx2, qz2, px, pz) * inv;
            float w1 = edge2(qx2, qz2, qx0, qz0, px, pz) * inv;
            float w2 = 1.0f - w0 - w1;
            if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
            float hgt = w0 * hy0 + w1 * hy1 + w2 * hy2;
            float a = 1.0f;
            if (alpha_tested) {
                float u = w0 * tu0 + w1 * tu1 + w2 * tu2;
                float v = w0 * tv0 + w1 * tv1 + w2 * tv2;
                a = sample_alpha(am, u, v);
                if (a < 0.03f) continue;
                a *= 0.93f; /* leaves leak a little light */
            }
            if (a > 0.35f && hgt > row_ha[i]) row_ha[i] = hgt;
            if (!alpha_tested && write_entry && hgt > row_he[i]) row_he[i] = hgt;
            row_tr[i] *= (1.0f - a);
        }
    }
}

typedef struct {
    ShadowTargets st;
    const ProjTri *pt;
    const int *rows; /* j0, j1 per projected triangle: a compact scan list */
    int npt;
    const OccTri *tris;
    const AlphaMap *am;
} ShadowJob;

static void shadow_rows(void *ctx, int r0, int r1) {
    const ShadowJob *job = (const ShadowJob *)ctx;
    for (int k = 0; k < job->npt; ++k) {
        if (job->rows[2 * k + 1] < r0 || job->rows[2 * k] >= r1) continue;
        const ProjTri *pt = &job->pt[k];
        raster_shadow_rows(&job->st, pt, &job->tris[pt->tri], job->am, r0, r1);
    }
}

static void raster_height_topdown(float *hf, int W, int H, const float qx[3],
                                  const float qz[3], const float hy[3]) {
    float area = edge2(qx[0], qz[0], qx[1], qz[1], qx[2], qz[2]);
    if (fabsf(area) < 1e-6f) return;
    float inv = 1.0f / area;
    float minx = fminf(fminf(qx[0], qx[1]), qx[2]);
    float maxx = fmaxf(fmaxf(qx[0], qx[1]), qx[2]);
    float minz = fminf(fminf(qz[0], qz[1]), qz[2]);
    float maxz = fmaxf(fmaxf(qz[0], qz[1]), qz[2]);
    int i0 = (int)floorf(minx), i1 = (int)ceilf(maxx);
    int j0 = (int)floorf(minz), j1 = (int)ceilf(maxz);
    if (i1 < 0 || j1 < 0 || i0 >= W || j0 >= H) return;
    if (i0 < 0) i0 = 0;
    if (j0 < 0) j0 = 0;
    if (i1 > W - 1) i1 = W - 1;
    if (j1 > H - 1) j1 = H - 1;
    for (int j = j0; j <= j1; ++j) {
        float pz = (float)j + 0.5f;
        for (int i = i0; i <= i1; ++i) {
            float px = (float)i + 0.5f;
            float w0 = edge2(qx[1], qz[1], qx[2], qz[2], px, pz) * inv;
            float w1 = edge2(qx[2], qz[2], qx[0], qz[0], px, pz) * inv;
            float w2 = 1.0f - w0 - w1;
            if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
            float hgt = w0 * hy[0] + w1 * hy[1] + w2 * hy[2];
            float *dst = &hf[(size_t)j * W + i];
            if (hgt > *dst) *dst = hgt;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Separable max filter (values are >= 0)                              */
/* ------------------------------------------------------------------ */

typedef struct {
    const float *src;
    float *dst;
    int W, H, r;
} DilateJob;

static void dilate_x_rows(void *ctx, int r0, int r1) {
    const DilateJob *d = (const DilateJob *)ctx;
    for (int j = r0; j < r1; ++j) {
        const float *src = d->src + (size_t)j * d->W;
        float *dst = d->dst + (size_t)j * d->W;
        for (int i = 0; i < d->W; ++i) {
            int a = i - d->r < 0 ? 0 : i - d->r;
            int b = i + d->r > d->W - 1 ? d->W - 1 : i + d->r;
            float m = 0.0f;
            for (int k = a; k <= b; ++k) if (src[k] > m) m = src[k];
            dst[i] = m;
        }
    }
}

/* Along z, a whole row at a time: streams rows instead of striding columns */
static void dilate_z_rows(void *ctx, int r0, int r1) {
    const DilateJob *d = (const DilateJob *)ctx;
    for (int j = r0; j < r1; ++j) {
        int a = j - d->r < 0 ? 0 : j - d->r;
        int b = j + d->r > d->H - 1 ? d->H - 1 : j + d->r;
        float *dst = d->dst + (size_t)j * d->W;
        for (int i = 0; i < d->W; ++i) dst[i] = 0.0f;
        for (int k = a; k <= b; ++k) {
            const float *src = d->src + (size_t)k * d->W;
            for (int i = 0; i < d->W; ++i) if (src[i] > dst[i]) dst[i] = src[i];
        }
    }
}

/* ------------------------------------------------------------------ */
/* Penumbra, ambient occlusion, lamp pools                             */
/* ------------------------------------------------------------------ */

typedef struct {
    const float *hall, *hentry;
    const uint32_t *sat;
    unsigned char *out;
    int w, h;
    float tx, tz, ang, sin_e, hmax;
    vec3 az;
} PenumbraJob;

/* Box filter of the hard visibility, sized by the blocker height */
static void penumbra_rows(void *ctx, int r0, int r1) {
    /* locals: the byte stores into out may alias anything */
    const PenumbraJob *p = (const PenumbraJob *)ctx;
    const int w = p->w, h = p->h, SW = w + 1;
    const vec3 az = p->az;
    const float *const hall = p->hall, *const hentry = p->hentry;
    const uint32_t *const sat = p->sat;
    unsigned char *const out = p->out;
    const float tx = p->tx, tz = p->tz, ang = p->ang, sin_e = p->sin_e, hmax = p->hmax;
    for (int j = r0; j < r1; ++j) {
        for (int i = 0; i < w; ++i) {
            size_t idx = (size_t)j * w + i;
            float hb = hall[idx];
            float lat = 0.04f + hb * ang / sin_e;
            float lon = 0.04f + hb * ang / (sin_e * sin_e);
            float rxm = sqrtf(lon * az.x * lon * az.x + lat * az.z * lat * az.z);
            float rzm = sqrtf(lon * az.z * lon * az.z + lat * az.x * lat * az.x);
            int rx = (int)(rxm / tx + 0.5f);
            int rz = (int)(rzm / tz + 0.5f);
            if (rx > 40) rx = 40;
            if (rz > 40) rz = 40;
            int a0 = i - rx < 0 ? 0 : i - rx;
            int a1 = i + rx > w - 1 ? w - 1 : i + rx;
            int b0 = j - rz < 0 ? 0 : j - rz;
            int b1 = j + rz > h - 1 ? h - 1 : j + rz;
            uint32_t s = sat[(size_t)(b1 + 1) * SW + (a1 + 1)] - sat[(size_t)b0 * SW + (a1 + 1)]
                       - sat[(size_t)(b1 + 1) * SW + a0] + sat[(size_t)b0 * SW + a0];
            float cnt = (float)((a1 - a0 + 1) * (b1 - b0 + 1));
            float vis = (float)s / (cnt * 255.0f);

            float he = clampf(hentry[idx] / hmax, 0.0f, 1.0f);
            out[idx * 4 + 0] = (unsigned char)(sqrtf(he) * 255.0f + 0.5f);
            out[idx * 4 + 1] = (unsigned char)(clampf(vis, 0.0f, 1.0f) * 255.0f + 0.5f);
            out[idx * 4 + 2] = 255;
            out[idx * 4 + 3] = 0;
        }
    }
}

typedef struct {
    const float *hf;
    float *ao;
    int hw, hh;
    float dx0, dz0, htx, htz;
    float dir[8][2];
} AoJob;

/* Horizon-based sky occlusion: 8 directions, 12 geometric steps each */
static void ao_rows(void *ctx, int r0, int r1) {
    const AoJob *a = (const AoJob *)ctx;
    const int hw = a->hw, hh = a->hh;
    const float dx0 = a->dx0, dz0 = a->dz0, htx = a->htx, htz = a->htz;
    const float *const hf = a->hf;
    float *const ao = a->ao;
    float dir[8][2];
    memcpy(dir, a->dir, sizeof(dir));
    for (int j = r0; j < r1; ++j) {
        for (int i = 0; i < hw; ++i) {
            float occl = 0.0f;
            float wx = dx0 + ((float)i + 0.5f) * htx;
            float wz = dz0 + ((float)j + 0.5f) * htz;
            for (int d = 0; d < 8; ++d) {
                float cx = dir[d][0], cz = dir[d][1];
                float best = 0.0f;
                float r = 0.7f;
                for (int sidx = 0; sidx < 12; ++sidx) {
                    float sx = wx + cx * r, sz = wz + cz * r;
                    int ii = (int)((sx - dx0) / htx);
                    int jj = (int)((sz - dz0) / htz);
                    if (ii >= 0 && jj >= 0 && ii < hw && jj < hh) {
                        float tn = hf[(size_t)jj * hw + ii] / r;
                        if (tn > best) best = tn;
                    }
                    r *= 1.38f;
                }
                occl += best / sqrtf(1.0f + best * best);
            }
            float v = 1.0f - 0.80f * occl / 8.0f;
            ao[(size_t)j * hw + i] = clampf(v, 0.22f, 1.0f);
        }
    }
}

typedef struct {
    const float *ao;
    unsigned char *out;
    int w, hw, hh;
} UpsampleJob;

/* Bilinear 4x upsample of the occlusion into the B channel */
static void upsample_rows(void *ctx, int r0, int r1) {
    const UpsampleJob *u = (const UpsampleJob *)ctx;
    const int w = u->w, hw = u->hw, hh = u->hh;
    const float *const ao = u->ao;
    unsigned char *const out = u->out;
    for (int j = r0; j < r1; ++j) {
        float fz = ((float)j + 0.5f) / 4.0f - 0.5f;
        int z0i = (int)floorf(fz);
        float tzf = fz - (float)z0i;
        int z1i = z0i + 1;
        if (z0i < 0) z0i = 0;
        if (z1i > hh - 1) z1i = hh - 1;
        if (z0i > hh - 1) z0i = hh - 1;
        for (int i = 0; i < w; ++i) {
            float fx = ((float)i + 0.5f) / 4.0f - 0.5f;
            int x0i = (int)floorf(fx);
            float txf = fx - (float)x0i;
            int x1i = x0i + 1;
            if (x0i < 0) x0i = 0;
            if (x1i > hw - 1) x1i = hw - 1;
            if (x0i > hw - 1) x0i = hw - 1;
            float a00 = ao[(size_t)z0i * hw + x0i], a10 = ao[(size_t)z0i * hw + x1i];
            float a01 = ao[(size_t)z1i * hw + x0i], a11 = ao[(size_t)z1i * hw + x1i];
            float v = lerpf(lerpf(a00, a10, txf), lerpf(a01, a11, txf), tzf);
            out[((size_t)j * w + i) * 4 + 2] = (unsigned char)(v * 255.0f + 0.5f);
        }
    }
}

typedef struct {
    const BakeLamp *lamps;
    int nlamps;
    float *E;
    int w, h;
    float dx0, dz0, tx, tz;
} LampJob;

/* Ground illuminance of the street lamps (cosine law, smooth range cut) */
static void lamp_rows(void *ctx, int r0, int r1) {
    const LampJob *L = (const LampJob *)ctx;
    const int w = L->w, h = L->h;
    const float dx0 = L->dx0, dz0 = L->dz0, tx = L->tx, tz = L->tz;
    float *const E = L->E;
    for (int l = 0; l < L->nlamps; ++l) {
        const BakeLamp lp = L->lamps[l]; /* a copy: E stores may alias */
        float R = lp.radius;
        int i0 = (int)floorf((lp.pos.x - R - dx0) / tx), i1 = (int)ceilf((lp.pos.x + R - dx0) / tx);
        int j0 = (int)floorf((lp.pos.z - R - dz0) / tz), j1 = (int)ceilf((lp.pos.z + R - dz0) / tz);
        if (i0 < 0) i0 = 0;
        if (j0 < 0) j0 = 0;
        if (i1 > w - 1) i1 = w - 1;
        if (j1 > h - 1) j1 = h - 1;
        if (j0 < r0) j0 = r0;
        if (j1 > r1 - 1) j1 = r1 - 1;
        float ly = fmaxf(lp.pos.y, 0.3f);
        for (int j = j0; j <= j1; ++j) {
            float wz = dz0 + ((float)j + 0.5f) * tz - lp.pos.z;
            for (int i = i0; i <= i1; ++i) {
                float wx = dx0 + ((float)i + 0.5f) * tx - lp.pos.x;
                float r2 = wx * wx + wz * wz;
                if (r2 > R * R) continue;
                float d2 = r2 + ly * ly;
                float d = sqrtf(d2);
                float win = 1.0f - r2 / (R * R);
                win *= win;
                E[(size_t)j * w + i] += lp.intensity * ly / (d2 * d) * win;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Bake                                                                */
/* ------------------------------------------------------------------ */

int bake_ground_map(const OccList *occ, const AlphaMap *alpha,
                    vec3 sun_dir, float sun_ang_radius,
                    const BakeLamp *lamps, int nlamps,
                    float ax0, float az0, float ax1, float az1,
                    float hshift, float hmax, int w, int h,
                    GroundMapInfo *info, unsigned char *rgba_out, int threads) {
    if (!occ || !info || !rgba_out || w < 16 || h < 16) return -1;
    if (threads <= 0) threads = bake_cpu_count();

    vec3 sd = v3_norm(sun_dir);
    float sy = fmaxf(sd.y, 0.035f);
    float kx = sd.x / sy, kz = sd.z / sy;

    float shx = -kx * hshift, shz = -kz * hshift;
    float dx0 = fminf(ax0, ax0 + shx), dx1 = fmaxf(ax1, ax1 + shx);
    float dz0 = fminf(az0, az0 + shz), dz1 = fmaxf(az1, az1 + shz);

    info->x0 = dx0;
    info->z0 = dz0;
    info->sx = dx1 - dx0;
    info->sz = dz1 - dz0;
    info->w = w;
    info->h = h;
    info->kx = kx;
    info->kz = kz;
    info->hmax = hmax;
    info->lamp_emax = 1.0f;

    const float tx = info->sx / (float)w; /* metres per texel */
    const float tz = info->sz / (float)h;
    const size_t N = (size_t)w * (size_t)h;
    const int nt = occ->count > 0 ? occ->count : 1;

    float *hentry = (float *)calloc(N, sizeof(float));
    float *hall = (float *)calloc(N, sizeof(float));
    float *trans = (float *)malloc(N * sizeof(float));
    float *tmp = (float *)malloc(N * sizeof(float));
    uint32_t *sat = (uint32_t *)malloc((N + (size_t)w + (size_t)h + 1) * sizeof(uint32_t));
    ProjTri *pts = (ProjTri *)malloc((size_t)nt * sizeof(ProjTri));
    int *rows = (int *)malloc((size_t)nt * 2 * sizeof(int));
    if (!hentry || !hall || !trans || !tmp || !sat || !pts || !rows) {
        free(hentry); free(hall); free(trans); free(tmp); free(sat); free(pts); free(rows);
        return -1;
    }
    for (size_t i = 0; i < N; ++i) trans[i] = 1.0f;

    /* 1. Sun-projected occluder raster (central sun direction) */
    {
        int npt = 0;
        for (int ti = 0; ti < occ->count; ++ti) {
            const OccTri *t = &occ->t[ti];
            ProjTri *pt = &pts[npt];
            for (int k = 0; k < 3; ++k) {
                pt->hy[k] = t->p[k].y;
                pt->qx[k] = (t->p[k].x - kx * t->p[k].y - dx0) / tx;
                pt->qz[k] = (t->p[k].z - kz * t->p[k].y - dz0) / tz;
            }
            if (!project_tri(pt, w, h)) continue;
            int sun_facing = (!t->two_sided) && (v3_dot(t->n, sd) > 0.02f);
            pt->write_entry = !sun_facing;
            pt->tri = ti;
            rows[2 * npt] = pt->j0;
            rows[2 * npt + 1] = pt->j1;
            npt++;
        }
        ShadowJob job = { { w, h, hentry, hall, trans }, pts, rows, npt, occ->t, alpha };
        parallel_rows(threads, h, 16, shadow_rows, &job);
    }

    /* 2. Penumbra: blocker height near every texel, then variable box filter */
    {
        int rdx = (int)ceilf(2.5f / tx), rdz = (int)ceilf(2.5f / tz);
        if (rdx < 1) rdx = 1;
        if (rdz < 1) rdz = 1;
        DilateJob dx = { hall, tmp, w, h, rdx };
        parallel_rows(threads, h, 32, dilate_x_rows, &dx);
        DilateJob dz = { tmp, hall, w, h, rdz };
        parallel_rows(threads, h, 32, dilate_z_rows, &dz);
    }

    /* SAT over quantized hard visibility */
    {
        const int SW = w + 1;
        for (int i = 0; i <= w; ++i) sat[i] = 0;
        for (int j = 0; j < h; ++j) {
            uint32_t rowsum = 0;
            sat[(size_t)(j + 1) * SW] = 0;
            for (int i = 0; i < w; ++i) {
                float tv = trans[(size_t)j * w + i];
                rowsum += (uint32_t)(clampf(tv, 0.0f, 1.0f) * 255.0f + 0.5f);
                sat[(size_t)(j + 1) * SW + (i + 1)] = sat[(size_t)j * SW + (i + 1)] + rowsum;
            }
        }
    }

    unsigned char *out = rgba_out;
    {
        PenumbraJob job;
        job.hall = hall;
        job.hentry = hentry;
        job.sat = sat;
        job.out = out;
        job.w = w;
        job.h = h;
        job.tx = tx;
        job.tz = tz;
        job.ang = sun_ang_radius;
        job.sin_e = sy;
        job.hmax = hmax;
        job.az = v3_norm(v3(sd.x, 0.0f, sd.z));
        parallel_rows(threads, h, 32, penumbra_rows, &job);
    }

    /* 3. Ambient occlusion from a quarter-res top-down height field */
    {
        int hw = w / 4, hh = h / 4;
        float htx = info->sx / (float)hw, htz = info->sz / (float)hh;
        float *hf = tmp;   /* reuse: hw*hh <= N */
        float *ao = trans; /* reuse */
        memset(hf, 0, (size_t)hw * hh * sizeof(float));
        for (int ti = 0; ti < occ->count; ++ti) {
            const OccTri *t = &occ->t[ti];
            if (t->alpha_tested) continue; /* sparse canopies barely occlude the sky */
            float qx[3], qz[3], hy[3];
            for (int k = 0; k < 3; ++k) {
                hy[k] = t->p[k].y;
                qx[k] = (t->p[k].x - dx0) / htx;
                qz[k] = (t->p[k].z - dz0) / htz;
            }
            raster_height_topdown(hf, hw, hh, qx, qz, hy);
        }
        AoJob aj;
        aj.hf = hf;
        aj.ao = ao;
        aj.hw = hw;
        aj.hh = hh;
        aj.dx0 = dx0;
        aj.dz0 = dz0;
        aj.htx = htx;
        aj.htz = htz;
        for (int d = 0; d < 8; ++d) {
            float a = (float)d * (float)M_PI * 0.25f + 0.39f;
            aj.dir[d][0] = cosf(a);
            aj.dir[d][1] = sinf(a);
        }
        parallel_rows(threads, hh, 8, ao_rows, &aj);

        UpsampleJob uj = { ao, out, w, hw, hh };
        parallel_rows(threads, h, 64, upsample_rows, &uj);
    }

    /* 4. Street lamp light pools (ground illuminance, cosine law) */
    if (lamps && nlamps > 0) {
        float *E = hentry; /* reuse */
        memset(E, 0, N * sizeof(float));
        LampJob lj = { lamps, nlamps, E, w, h, dx0, dz0, tx, tz };
        parallel_rows(threads, h, 32, lamp_rows, &lj);
        float emax = 0.0f;
        for (size_t i = 0; i < N; ++i) if (E[i] > emax) emax = E[i];
        emax = fmaxf(emax * 0.85f, 1e-4f);
        info->lamp_emax = emax;
        for (size_t i = 0; i < N; ++i) {
            float v = clampf(E[i] / emax, 0.0f, 1.0f);
            out[i * 4 + 3] = (unsigned char)(sqrtf(v) * 255.0f + 0.5f);
        }
    }

    /* Unshadowed border so out-of-domain lookups (clamped) read as lit */
    for (int i = 0; i < w; ++i) {
        out[((size_t)0 * w + i) * 4 + 0] = 0;
        out[((size_t)(h - 1) * w + i) * 4 + 0] = 0;
        out[((size_t)0 * w + i) * 4 + 1] = 255;
        out[((size_t)(h - 1) * w + i) * 4 + 1] = 255;
    }
    for (int j = 0; j < h; ++j) {
        out[((size_t)j * w + 0) * 4 + 0] = 0;
        out[((size_t)j * w + (w - 1)) * 4 + 0] = 0;
        out[((size_t)j * w + 0) * 4 + 1] = 255;
        out[((size_t)j * w + (w - 1)) * 4 + 1] = 255;
    }

    free(hentry);
    free(hall);
    free(trans);
    free(tmp);
    free(sat);
    free(pts);
    free(rows);
    return 0;
}
