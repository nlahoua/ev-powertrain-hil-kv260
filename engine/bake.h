// SPDX-License-Identifier: MIT
#ifndef BAKE_H
#define BAKE_H

#include "math3d.h"

/*
 * Static sun-shadow / ground lighting bake.
 *
 * The map is stored in "sun-projected" ground coordinates: a world point P
 * maps to Q = P.xz - (sun.xz / sun.y) * P.y. Every point on one sun ray shares
 * the same Q, so a single 2D texture describes the full 3D shadow volume of
 * the static scene for a fixed sun:
 *   R = sqrt(H / hmax), H = height where the sun ray through Q first enters an
 *       occluder (elevated receivers are shadowed when P.y < H)
 *   G = soft ground sun visibility (area-light penumbra, contact hardening,
 *       translucent palm fronds)
 *   B = ground ambient occlusion (sky visibility next to buildings)
 *   A = sqrt(street lamp illuminance / lamp_emax) for night/dusk light pools
 * Ground receivers (y ~ 0) have Q == world xz, so G/B/A are plain world maps.
 */

typedef struct {
    vec3 p[3];
    float u[3], v[3];
    vec3 n;
    unsigned char alpha_tested; /* palm fronds: sample the alpha map */
    unsigned char two_sided;    /* never skipped as sun-facing */
} OccTri;

typedef struct {
    OccTri *t;
    int count, cap;
} OccList;

typedef struct {
    int w, h;
    const unsigned char *a; /* w*h alpha */
} AlphaMap;

typedef struct {
    vec3 pos;
    float intensity;
    float radius;
} BakeLamp;

typedef struct {
    float x0, z0, sx, sz; /* Q-space domain origin and size (metres) */
    int w, h;             /* texels along x and z */
    float kx, kz;         /* sun.x/sun.y, sun.z/sun.y */
    float hmax;           /* R channel height range */
    float lamp_emax;      /* A channel scale */
} GroundMapInfo;

void occ_init(OccList *o);
void occ_free(OccList *o);
void occ_add(OccList *o, const OccTri *t);

/* Online CPU cores (at least 1, at most the bake's thread limit) */
int bake_cpu_count(void);

/*
 * Receivers live in the world rectangle [ax0,ax1] x [az0,az1]; receivers up
 * to hshift metres above ground get exact elevated shadows (the domain is
 * extended by the sun shift of that height). hmax is the R channel range.
 * rgba_out must hold w*h*4 bytes. The bake runs on `threads` threads (<= 0:
 * one per core); the result does not depend on the thread count. Returns 0
 * on success.
 */
int bake_ground_map(const OccList *occ, const AlphaMap *alpha,
                    vec3 sun_dir, float sun_ang_radius,
                    const BakeLamp *lamps, int nlamps,
                    float ax0, float az0, float ax1, float az1,
                    float hshift, float hmax, int w, int h,
                    GroundMapInfo *info, unsigned char *rgba_out, int threads);

#endif /* BAKE_H */
