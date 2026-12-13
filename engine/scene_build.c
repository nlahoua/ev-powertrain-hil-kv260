// SPDX-License-Identifier: MIT
/*
 * Static world geometry of the Ocean Drive scene: roads, ground, hotels,
 * towers, palms, props, neon, light halos. Every batch is sorted into
 * world grid cells (frustum culling) before upload; the shadow casting
 * triangles and the light sources are kept for the CPU lighting bake.
 */
#include "scene_internal.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

static uint32_t rng_next(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static float rng_range(uint32_t *state, float lo, float hi) {
    float t = (float)(rng_next(state) & 0xFFFFu) / 65535.0f;
    return lo + (hi - lo) * t;
}

static void mb_init(MeshBuilder *mb, int initial_cap) {
    mb->count = 0;
    mb->cap = initial_cap > 64 ? initial_cap : 64;
    mb->data = (Vertex *)malloc((size_t)mb->cap * sizeof(Vertex));
    if (!mb->data) mb->cap = 0;
}

static void mb_release(MeshBuilder *mb) {
    free(mb->data);
    mb->data = NULL;
    mb->count = 0;
    mb->cap = 0;
}

static void mb_push(MeshBuilder *mb, Vertex v) {
    if (mb->count >= mb->cap) {
        int new_cap = mb->cap > 0 ? mb->cap * 2 : 256;
        Vertex *tmp = (Vertex *)realloc(mb->data, (size_t)new_cap * sizeof(Vertex));
        if (!tmp) return;
        mb->data = tmp;
        mb->cap = new_cap;
    }
    mb->data[mb->count++] = v;
}

static Vertex make_v(vec3 p, vec3 n, float u, float v, vec4 c) {
    Vertex out;
    out.px = p.x; out.py = p.y; out.pz = p.z;
    out.nx = n.x; out.ny = n.y; out.nz = n.z;
    out.u = u; out.v = v;
    out.r = c.x; out.g = c.y; out.b = c.z; out.a = c.w;
    return out;
}

static vec4 v4(float r, float g, float b, float a) {
    vec4 c = { r, g, b, a };
    return c;
}

static vec4 scale_rgb(vec4 c, float s) {
    return v4(c.x * s, c.y * s, c.z * s, c.w);
}

static void mb_quad(MeshBuilder *mb, vec3 p0, vec3 p1, vec3 p2, vec3 p3,
                    vec3 n, float u0, float v0, float u1, float v1, vec4 col) {
    Vertex a = make_v(p0, n, u0, v0, col);
    Vertex b = make_v(p1, n, u1, v0, col);
    Vertex c = make_v(p2, n, u1, v1, col);
    Vertex d = make_v(p3, n, u0, v1, col);
    mb_push(mb, a); mb_push(mb, b); mb_push(mb, c);
    mb_push(mb, a); mb_push(mb, c); mb_push(mb, d);
}

static void mb_quad_cols(MeshBuilder *mb, vec3 p0, vec3 p1, vec3 p2, vec3 p3,
                         vec3 n, float u0, float v0, float u1, float v1,
                         vec4 c0, vec4 c1, vec4 c2, vec4 c3) {
    Vertex a = make_v(p0, n, u0, v0, c0);
    Vertex b = make_v(p1, n, u1, v0, c1);
    Vertex c = make_v(p2, n, u1, v1, c2);
    Vertex d = make_v(p3, n, u0, v1, c3);
    mb_push(mb, a); mb_push(mb, b); mb_push(mb, c);
    mb_push(mb, a); mb_push(mb, c); mb_push(mb, d);
}

/* Quad with per-vertex normals */
static void mb_quad_n4(MeshBuilder *mb, const vec3 p[4], const vec3 n[4],
                       const float uv[8], const vec4 c[4]) {
    Vertex v[4];
    for (int i = 0; i < 4; ++i) v[i] = make_v(p[i], n[i], uv[i * 2], uv[i * 2 + 1], c[i]);
    mb_push(mb, v[0]); mb_push(mb, v[1]); mb_push(mb, v[2]);
    mb_push(mb, v[0]); mb_push(mb, v[2]); mb_push(mb, v[3]);
}

/* Up-facing horizontal quad: u follows x, v follows z (swap_uv exchanges them) */
static void mb_hquad(MeshBuilder *mb, float x0, float x1, float z0, float z1, float y,
                     float u0, float u1, float v0, float v1, int swap_uv, vec4 col) {
    vec3 p0 = v3(x0, y, z0);
    vec3 p1 = v3(x0, y, z1);
    vec3 p2 = v3(x1, y, z1);
    vec3 p3 = v3(x1, y, z0);
    vec3 n  = v3(0.0f, 1.0f, 0.0f);
    Vertex a, b, c, d;
    if (!swap_uv) {
        a = make_v(p0, n, u0, v0, col);
        b = make_v(p1, n, u0, v1, col);
        c = make_v(p2, n, u1, v1, col);
        d = make_v(p3, n, u1, v0, col);
    } else {
        a = make_v(p0, n, u0, v0, col);
        b = make_v(p1, n, u1, v0, col);
        c = make_v(p2, n, u1, v1, col);
        d = make_v(p3, n, u0, v1, col);
    }
    mb_push(mb, a); mb_push(mb, b); mb_push(mb, c);
    mb_push(mb, a); mb_push(mb, c); mb_push(mb, d);
}

/*
 * Axis aligned box. bot_ao/top_ao are linear light factors (the shaders
 * square vertex colours, so the factor is stored as its square root).
 */
static void mb_box_ao(MeshBuilder *mb, float x0, float y0, float z0,
                      float x1, float y1, float z1,
                      float u_scale_x, float u_scale_z, float v_min, float v_max,
                      int add_top, int add_bottom, float bot_ao, float top_ao, vec4 col) {
    float wx = x1 - x0;
    float wz = z1 - z0;
    float ux = (u_scale_x > 0.0f) ? floorf(wx * u_scale_x + 0.5f) : 1.0f;
    float uz = (u_scale_z > 0.0f) ? floorf(wz * u_scale_z + 0.5f) : 1.0f;
    if (ux < 1.0f) ux = 1.0f;
    if (uz < 1.0f) uz = 1.0f;

    vec4 cb = scale_rgb(col, sqrtf(bot_ao));
    vec4 ct = scale_rgb(col, sqrtf(top_ao));

    mb_quad_cols(mb, v3(x0, y0, z1), v3(x1, y0, z1), v3(x1, y1, z1), v3(x0, y1, z1),
                 v3(0, 0, 1), 0.0f, v_min, ux, v_max, cb, cb, ct, ct);
    mb_quad_cols(mb, v3(x1, y0, z0), v3(x0, y0, z0), v3(x0, y1, z0), v3(x1, y1, z0),
                 v3(0, 0, -1), 0.0f, v_min, ux, v_max, cb, cb, ct, ct);
    mb_quad_cols(mb, v3(x1, y0, z1), v3(x1, y0, z0), v3(x1, y1, z0), v3(x1, y1, z1),
                 v3(1, 0, 0), 0.0f, v_min, uz, v_max, cb, cb, ct, ct);
    mb_quad_cols(mb, v3(x0, y0, z0), v3(x0, y0, z1), v3(x0, y1, z1), v3(x0, y1, z0),
                 v3(-1, 0, 0), 0.0f, v_min, uz, v_max, cb, cb, ct, ct);
    if (add_top) {
        mb_hquad(mb, x0, x1, z0, z1, y1, 0.0f, ux, 0.0f, uz, 0, ct);
    }
    if (add_bottom) {
        vec3 n = v3(0, -1, 0);
        mb_quad(mb, v3(x0, y0, z1), v3(x0, y0, z0), v3(x1, y0, z0), v3(x1, y0, z1),
                n, 0.0f, 0.0f, 1.0f, 1.0f, scale_rgb(cb, 0.85f));
    }
}

static void mb_box(MeshBuilder *mb, float x0, float y0, float z0,
                   float x1, float y1, float z1,
                   float u_scale_x, float u_scale_z, float v_min, float v_max,
                   int add_top, int add_bottom, vec4 col) {
    mb_box_ao(mb, x0, y0, z0, x1, y1, z1, u_scale_x, u_scale_z,
              v_min, v_max, add_top, add_bottom, 1.0f, 1.0f, col);
}

/*
 * Raised slab (sidewalk, curb, sea wall) with world-space UVs, split into
 * <= 24 m pieces so the cell culling stays effective on long runs.
 */
static void mb_slab(MeshBuilder *mb, float x0, float x1, float z0, float z1,
                    float y0, float y1, float uvs, vec4 col, float bot_ao) {
    int nx = (int)ceilf((x1 - x0) / 24.0f);
    int nz = (int)ceilf((z1 - z0) / 24.0f);
    if (nx < 1) nx = 1;
    if (nz < 1) nz = 1;
    vec4 cb = scale_rgb(col, sqrtf(bot_ao));
    float va = y0 * uvs, vb = y1 * uvs;
    for (int j = 0; j < nz; ++j) {
        float za = lerpf(z0, z1, (float)j / (float)nz);
        float zb = lerpf(z0, z1, (float)(j + 1) / (float)nz);
        for (int i = 0; i < nx; ++i) {
            float xa = lerpf(x0, x1, (float)i / (float)nx);
            float xb = lerpf(x0, x1, (float)(i + 1) / (float)nx);
            mb_hquad(mb, xa, xb, za, zb, y1, xa * uvs, xb * uvs, za * uvs, zb * uvs, 0, col);
            if (i == nx - 1)
                mb_quad_cols(mb, v3(x1, y0, zb), v3(x1, y0, za), v3(x1, y1, za), v3(x1, y1, zb),
                             v3(1, 0, 0), -zb * uvs, va, -za * uvs, vb, cb, cb, col, col);
            if (i == 0)
                mb_quad_cols(mb, v3(x0, y0, za), v3(x0, y0, zb), v3(x0, y1, zb), v3(x0, y1, za),
                             v3(-1, 0, 0), za * uvs, va, zb * uvs, vb, cb, cb, col, col);
            if (j == 0)
                mb_quad_cols(mb, v3(xb, y0, z0), v3(xa, y0, z0), v3(xa, y1, z0), v3(xb, y1, z0),
                             v3(0, 0, -1), -xb * uvs, va, -xa * uvs, vb, cb, cb, col, col);
            if (j == nz - 1)
                mb_quad_cols(mb, v3(xa, y0, z1), v3(xb, y0, z1), v3(xb, y1, z1), v3(xa, y1, z1),
                             v3(0, 0, 1), xa * uvs, va, xb * uvs, vb, cb, cb, col, col);
        }
    }
}

/* Flat tiled ground with world-space UVs */
static void mb_ground_grid(MeshBuilder *mb, float x0, float x1, float z0, float z1, float y,
                           float tile, float uvs, vec4 col) {
    int nx = (int)ceilf((x1 - x0) / tile);
    int nz = (int)ceilf((z1 - z0) / tile);
    if (nx < 1) nx = 1;
    if (nz < 1) nz = 1;
    for (int i = 0; i < nx; ++i) {
        float xa = lerpf(x0, x1, (float)i / (float)nx);
        float xb = lerpf(x0, x1, (float)(i + 1) / (float)nx);
        for (int j = 0; j < nz; ++j) {
            float za = lerpf(z0, z1, (float)j / (float)nz);
            float zb = lerpf(z0, z1, (float)(j + 1) / (float)nz);
            mb_hquad(mb, xa, xb, za, zb, y, xa * uvs, xb * uvs, za * uvs, zb * uvs, 0, col);
        }
    }
}

/* Single camera-facing billboard sprite (center in aPos, radius in aNormal.x) */
static void mb_halo_billboard(MeshBuilder *mb, float cx, float cy, float cz, float radius, vec4 col) {
    vec3 p = v3(cx, cy, cz);
    vec3 n = v3(radius, 0.0f, 0.0f);
    mb_quad(mb, p, p, p, p, n, 0.0f, 0.0f, 1.0f, 1.0f, col);
}

/* Neon tube segment in the xy plane (sign lettering) */
static void add_neon_bar_xy(MeshBuilder *mb, float x0, float y0, float x1, float y1,
                            float z_center, float half_thick, float half_depth, vec4 col) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 1e-4f) return;
    float nx = -dy / len * half_thick;
    float ny =  dx / len * half_thick;

    vec3 a0 = v3(x0 - nx, y0 - ny, z_center + half_depth);
    vec3 b0 = v3(x1 - nx, y1 - ny, z_center + half_depth);
    vec3 c0 = v3(x1 + nx, y1 + ny, z_center + half_depth);
    vec3 d0 = v3(x0 + nx, y0 + ny, z_center + half_depth);

    vec3 a1 = v3(x0 - nx, y0 - ny, z_center - half_depth);
    vec3 b1 = v3(x1 - nx, y1 - ny, z_center - half_depth);
    vec3 c1 = v3(x1 + nx, y1 + ny, z_center - half_depth);
    vec3 d1 = v3(x0 + nx, y0 + ny, z_center - half_depth);

    mb_quad(mb, a0, b0, c0, d0, v3(0, 0, 1), 0, 0, 1, 1, col);
    mb_quad(mb, b1, a1, d1, c1, v3(0, 0, -1), 0, 0, 1, 1, col);
    mb_quad(mb, d0, c0, c1, d1, v3(0, 1, 0), 0, 0, 1, 1, col);
    mb_quad(mb, a1, b1, b0, a0, v3(0, -1, 0), 0, 0, 1, 1, col);
    mb_quad(mb, a1, a0, d0, d1, v3(-1, 0, 0), 0, 0, 1, 1, col);
    mb_quad(mb, b0, b1, c1, c0, v3(1, 0, 0), 0, 0, 1, 1, col);
}

static void add_collider(CityScene *s, float x0, float x1, float z0, float z1) {
    if (s->num_buildings >= MAX_BUILDINGS) return;
    BuildingBox *b = &s->buildings[s->num_buildings++];
    b->min_x = x0;
    b->max_x = x1;
    b->min_z = z0;
    b->max_z = z1;
}

static void add_lamp(SceneGeo *g, vec3 pos, float intensity, float radius) {
    if (g->nlamps >= g->lamps_cap) {
        int nc = g->lamps_cap ? g->lamps_cap * 2 : 64;
        BakeLamp *n = (BakeLamp *)realloc(g->lamps, (size_t)nc * sizeof(BakeLamp));
        if (!n) return;
        g->lamps = n;
        g->lamps_cap = nc;
    }
    BakeLamp *l = &g->lamps[g->nlamps++];
    l->pos = pos;
    l->intensity = intensity;
    l->radius = radius;
}

static void add_street_lamp(CityScene *s, vec3 pos) {
    if (s->n_street_lamps < MAX_STREET_LAMPS) s->street_lamps[s->n_street_lamps++] = pos;
}

/* ------------------------------------------------------------------ */
/* Roads, sidewalks, beach, ocean                                      */
/* ------------------------------------------------------------------ */
static void build_roads_and_ground(SceneGeo *g) {
    MeshBuilder *mb_road  = &g->mb[BK_ROAD];
    MeshBuilder *mb_sw    = &g->mb[BK_SIDEWALK];
    MeshBuilder *mb_sand  = &g->mb[BK_SAND];
    MeshBuilder *mb_plaza = &g->mb[BK_PLAZA];
    MeshBuilder *mb_mark  = &g->mb[BK_MARKINGS];
    MeshBuilder *mb_props = &g->mb[BK_PROPS];
    MeshBuilder *mb_water = &g->mb[BK_WATER];
    MeshBuilder *mb_water_shore = &g->mb[BK_WATER_SHORE];
    MeshBuilder *mb_glow  = &g->mb[BK_GLOW];

    static const float cross_z[5] = { -180.0f, -90.0f, 0.0f, 90.0f, 180.0f };
    static const float ns_segs[6][2] = {
        { -280.0f, -186.0f },
        { -174.0f,  -96.0f },
        {  -84.0f,   -6.0f },
        {    6.0f,   84.0f },
        {   96.0f,  174.0f },
        {  186.0f,  280.0f }
    };
    const vec4 wcol      = v4(1.0f, 1.0f, 1.0f, 1.0f);
    const vec4 sw_col    = v4(0.92f, 0.89f, 0.85f, 1.0f);
    const vec4 curb_col  = v4(0.66f, 0.64f, 0.62f, 1.0f);
    const vec4 plaza_col = v4(0.68f, 0.67f, 0.68f, 1.0f);
    const float sw_uv = 1.0f / 6.0f;

    /* City blocks behind Ocean Drive: concrete paving in 25 m tiles */
    mb_ground_grid(mb_plaza, -260.0f, -9.0f, -850.0f, 850.0f, 0.0f, 25.0f, 1.0f / 8.0f, plaza_col);
    mb_ground_grid(mb_plaza, -9.0f, 17.5f, -850.0f, -280.0f, 0.0f, 25.0f, 1.0f / 8.0f, plaza_col);
    mb_ground_grid(mb_plaza, -9.0f, 17.5f,  280.0f, 850.0f, 0.0f, 25.0f, 1.0f / 8.0f, plaza_col);

    /* Ocean Drive (X=-9..+9) & Downtown Ave (X=-71..-57), ~12 m road segments */
    for (int i = 0; i < 6; ++i) {
        float z0 = ns_segs[i][0];
        float z1 = ns_segs[i][1];
        float len = z1 - z0;
        int sub = (int)ceilf(len / 12.0f);
        if (sub < 1) sub = 1;
        for (int k = 0; k < sub; ++k) {
            float sz0 = lerpf(z0, z1, (float)k / (float)sub);
            float sz1 = lerpf(z0, z1, (float)(k + 1) / (float)sub);
            float v0 = (sz0 - z0) / 18.0f;
            float v1 = (sz1 - z0) / 18.0f;
            mb_hquad(mb_road, -9.0f,   9.0f, sz0, sz1, 0.03f, 0.0f, 1.0f, v0, v1, 0, wcol);
            mb_hquad(mb_road, -71.0f, -57.0f, sz0, sz1, 0.03f, 0.0f, 1.0f, v0, v1, 0, wcol);
        }

        /* Sidewalks */
        mb_slab(mb_sw, -16.0f, -9.0f, z0, z1, 0.0f, 0.14f, sw_uv, sw_col, 0.72f);
        mb_slab(mb_sw, -57.0f, -53.0f, z0, z1, 0.0f, 0.14f, sw_uv, sw_col, 0.72f);
        mb_slab(mb_sw, -75.0f, -71.0f, z0, z1, 0.0f, 0.14f, sw_uv, sw_col, 0.72f);

        /* Granite curb caps */
        mb_slab(mb_sw, -9.25f, -9.0f, z0, z1, 0.03f, 0.15f, sw_uv, curb_col, 0.68f);
        mb_slab(mb_sw, -57.25f, -57.0f, z0, z1, 0.03f, 0.15f, sw_uv, curb_col, 0.68f);
        mb_slab(mb_sw, -71.0f, -70.75f, z0, z1, 0.03f, 0.15f, sw_uv, curb_col, 0.68f);
    }

    /* East-West cross streets (Z = cross_z +/- 6m) & intersections */
    for (int c = 0; c < 5; ++c) {
        float z0 = cross_z[c] - 6.0f;
        float z1 = cross_z[c] + 6.0f;
        for (int k = 0; k < 4; ++k) {
            float xa = lerpf(-57.0f, -9.0f, (float)k / 4.0f);
            float xb = lerpf(-57.0f, -9.0f, (float)(k + 1) / 4.0f);
            mb_hquad(mb_road, xa, xb, z0, z1, 0.03f, 0.0f, 1.0f,
                     (xa + 57.0f) / 18.0f, (xb + 57.0f) / 18.0f, 1, wcol);
        }
        for (int k = 0; k < 8; ++k) {
            float xa = lerpf(-180.0f, -71.0f, (float)k / 8.0f);
            float xb = lerpf(-180.0f, -71.0f, (float)(k + 1) / 8.0f);
            mb_hquad(mb_road, xa, xb, z0, z1, 0.03f, 0.0f, 1.0f,
                     (xa + 180.0f) / 18.0f, (xb + 180.0f) / 18.0f, 1, wcol);
        }

        mb_slab(mb_sw, -57.0f, -16.0f, z0 - 3.0f, z0, 0.0f, 0.14f, sw_uv, curb_col, 0.72f);
        mb_slab(mb_sw, -57.0f, -16.0f, z1, z1 + 3.0f, 0.0f, 0.14f, sw_uv, curb_col, 0.72f);
        mb_slab(mb_sw, -180.0f, -75.0f, z0 - 3.0f, z0, 0.0f, 0.14f, sw_uv, curb_col, 0.72f);
        mb_slab(mb_sw, -180.0f, -75.0f, z1, z1 + 3.0f, 0.0f, 0.14f, sw_uv, curb_col, 0.72f);

        /*
         * Intersection boxes: strips that each map the unmarked part of the
         * road texture (u 0.05..0.235) at close to its native 18 m scale,
         * mirrored every other strip so the seams stay invisible.
         */
        for (int k = 0; k < 4; ++k) {
            float ua = (k & 1) ? 0.235f : 0.05f;
            float ub = (k & 1) ? 0.05f : 0.235f;
            float xa = -9.0f + 4.5f * (float)k;
            float xd = -71.0f + 3.5f * (float)k;
            mb_hquad(mb_road, xa, xa + 4.5f, z0, z1, 0.03f, ua, ub, z0 / 18.0f, z1 / 18.0f, 0, wcol);
            mb_hquad(mb_road, xd, xd + 3.5f, z0, z1, 0.03f, ua, ub, z0 / 18.0f, z1 / 18.0f, 0, wcol);
        }

        /* Zebra crosswalk stripes (decal layer) */
        for (int s = -7; s <= 7; s += 2) {
            float sx0 = (float)s - 0.42f;
            float sx1 = (float)s + 0.42f;
            vec4 cw_col = v4(0.80f, 0.79f, 0.76f, 1.0f);
            mb_hquad(mb_mark, sx0, sx1, z0 + 0.45f, z0 + 2.35f, 0.04f, 0, 1, 0, 1, 0, cw_col);
            mb_hquad(mb_mark, sx0, sx1, z1 - 2.35f, z1 - 0.45f, 0.04f, 0, 1, 0, 1, 0, cw_col);
        }
    }

    /* East boardwalk + curb + stepped sea wall (X=+9..+17.5) */
    mb_slab(mb_sw, 9.0f, 17.5f, -280.0f, 280.0f, 0.0f, 0.14f, sw_uv, sw_col, 0.70f);
    mb_slab(mb_sw, 9.0f, 9.26f, -280.0f, 280.0f, 0.03f, 0.15f, sw_uv, curb_col, 0.68f);

    const vec4 wall_col = v4(0.78f, 0.73f, 0.69f, 1.0f);
    const vec4 wall_cap = v4(0.86f, 0.81f, 0.77f, 1.0f);
    const vec4 wood_col = v4(0.42f, 0.26f, 0.16f, 1.0f);
    const vec4 iron_col = v4(0.14f, 0.15f, 0.18f, 1.0f);
    mb_slab(mb_props, 17.15f, 17.65f, -280.0f, 280.0f, 0.14f, 0.56f, 0.5f, wall_col, 0.70f);
    mb_slab(mb_props, 17.08f, 17.72f, -280.0f, 280.0f, 0.56f, 0.64f, 0.5f, wall_cap, 0.82f);

    for (float pz = -252.0f; pz <= 252.0f; pz += 36.0f) {
        mb_box_ao(mb_props, 17.02f, 0.14f, pz - 0.36f, 17.82f, 0.92f, pz + 0.36f, 1, 1, 0, 1, 1, 0, 0.75f, 1.0f, wall_cap);
        /* Low boardwalk bollard light */
        mb_halo_billboard(mb_glow, 17.42f, 0.96f, pz, 0.55f, v4(1.0f, 0.76f, 0.38f, 0.32f));
        add_lamp(g, v3(17.42f, 0.96f, pz), 0.010f, 5.0f);
        /* Oceanfront park bench every 72m */
        if (((int)(pz + 252.0f) % 72) == 0) {
            float bz = pz + 6.0f;
            mb_box(mb_props, 15.85f, 0.14f, bz - 0.85f, 16.05f, 0.48f, bz - 0.75f, 1, 1, 0, 1, 0, 0, iron_col);
            mb_box(mb_props, 15.85f, 0.14f, bz + 0.75f, 16.05f, 0.48f, bz + 0.85f, 1, 1, 0, 1, 0, 0, iron_col);
            mb_box(mb_props, 15.72f, 0.46f, bz - 0.95f, 16.16f, 0.52f, bz + 0.95f, 1, 1, 0, 1, 1, 0, wood_col);
            mb_box(mb_props, 16.08f, 0.52f, bz - 0.95f, 16.16f, 0.86f, bz + 0.95f, 1, 1, 0, 1, 1, 0, wood_col);
        }
    }

    /* Sand beach (X=+17.5..+44) sloping into the surf */
    static const float bx[5] = { 17.5f, 24.0f, 30.5f, 36.8f, 44.0f };
    static const float by[5] = { 0.13f, 0.09f, 0.01f, -0.14f, -0.38f };
    static const float bc[5][3] = {
        { 1.00f, 0.96f, 0.90f },
        { 0.96f, 0.92f, 0.86f },
        { 0.86f, 0.82f, 0.76f },
        { 0.62f, 0.58f, 0.53f }, /* damp foreshore */
        { 0.44f, 0.41f, 0.38f }
    };
    /* beach and ocean run past the far plane; the far fog hides their ends */
    const int sand_z_segs = 60;
    for (int iz = 0; iz < sand_z_segs; ++iz) {
        float z0 = lerpf(-1500.0f, 1500.0f, (float)iz / (float)sand_z_segs);
        float z1 = lerpf(-1500.0f, 1500.0f, (float)(iz + 1) / (float)sand_z_segs);
        float v0 = z0 / 16.0f;
        float v1 = z1 / 16.0f;
        for (int i = 0; i < 4; ++i) {
            float u0 = (bx[i] - 17.5f) / 14.0f;
            float u1 = (bx[i + 1] - 17.5f) / 14.0f;
            vec3 p0 = v3(bx[i],     by[i],     z0);
            vec3 p1 = v3(bx[i],     by[i],     z1);
            vec3 p2 = v3(bx[i + 1], by[i + 1], z1);
            vec3 p3 = v3(bx[i + 1], by[i + 1], z0);
            vec3 n = v3_norm(v3(by[i] - by[i + 1], bx[i + 1] - bx[i], 0.0f));
            vec4 c0 = v4(bc[i][0], bc[i][1], bc[i][2], 1.0f);
            vec4 c1 = v4(bc[i + 1][0], bc[i + 1][1], bc[i + 1][2], 1.0f);
            mb_quad_cols(mb_sand, p0, p1, p2, p3, n, u0, v0, u1, v1, c0, c0, c1, c1);
        }
    }

    /* Ocean grid: dense strips near the shore for the surf, coarse far out */
    static const float wx_pts[12] = {
        35.5f, 38.5f, 43.0f, 51.0f, 66.0f, 95.0f, 145.0f, 235.0f, 380.0f, 620.0f, 950.0f, 1500.0f
    };
    const int wz_segs = 60;
    for (int iz = 0; iz < wz_segs; ++iz) {
        float z0 = lerpf(-1500.0f, 1500.0f, (float)iz / (float)wz_segs);
        float z1 = lerpf(-1500.0f, 1500.0f, (float)(iz + 1) / (float)wz_segs);
        for (int ix = 0; ix < 11; ++ix) {
            MeshBuilder *mw = (ix < 3) ? mb_water_shore : mb_water;
            mb_hquad(mw, wx_pts[ix], wx_pts[ix + 1], z0, z1, -0.15f, 0, 1, 0, 1, 0, wcol);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Art Deco hotels along Ocean Drive                                   */
/* ------------------------------------------------------------------ */
static void build_hotels(CityScene *s, SceneGeo *g) {
    MeshBuilder *mb_roof    = &g->mb[BK_ROOF];
    MeshBuilder *mb_props   = &g->mb[BK_PROPS];
    MeshBuilder *mb_neon_st = &g->mb[BK_NEON];
    MeshBuilder *mb_neon_pl = &g->mb[BK_NEON_PULSE];
    MeshBuilder *mb_glow    = &g->mb[BK_GLOW];

    static const float pastel[6][3] = {
        { 0.96f, 0.89f, 0.84f }, /* warm ivory stucco */
        { 0.95f, 0.83f, 0.77f }, /* terracotta blush */
        { 0.83f, 0.92f, 0.88f }, /* soft seafoam */
        { 0.95f, 0.91f, 0.80f }, /* sun-bleached sand */
        { 0.90f, 0.86f, 0.92f }, /* pale limestone */
        { 0.82f, 0.90f, 0.93f }  /* muted coastal aqua */
    };
    static const float hotel_z[16] = {
        -163.0f, -143.0f, -124.0f, -106.0f,
         -74.0f,  -54.0f,  -35.0f,  -16.0f,
          16.0f,   35.0f,   54.0f,   74.0f,
         106.0f,  124.0f,  143.0f,  163.0f
    };
    uint32_t rng = 0x19861986u;

    for (int i = 0; i < 16; ++i) {
        float cz = hotel_z[i];
        float depth_z = rng_range(&rng, 14.5f, 16.5f);
        float width_x = rng_range(&rng, 16.0f, 20.0f);
        float height  = rng_range(&rng, 15.0f, 23.5f);

        float x1 = -16.5f;
        float x0 = x1 - width_x;
        float z0 = cz - depth_z * 0.5f;
        float z1 = cz + depth_z * 0.5f;

        const float *p = pastel[i % 6];
        vec4 col = v4(p[0], p[1], p[2], 1.0f);
        vec4 trim_col = v4(p[0] * 0.74f, p[1] * 0.72f, p[2] * 0.70f, 1.0f);
        vec4 hvac_col = v4(0.48f, 0.50f, 0.54f, 1.0f);
        MeshBuilder *mb_h = (i % 2 == 0) ? &g->mb[BK_FACADE_HA] : &g->mb[BK_FACADE_HB];

        /* Main volume, ground-level ambient occlusion in the vertex colours */
        mb_box_ao(mb_h, x0, 0.0f, z0, x1, height, z1, 1.0f / 7.5f, 1.0f / 7.5f,
                  0.0f, 1.0f, 0, 0, 0.62f, 1.0f, col);
        add_collider(s, x0, x1, z0, z1);

        /* Roof deck + parapet walls + HVAC units */
        mb_hquad(mb_roof, x0 + 0.4f, x1 - 0.4f, z0 + 0.4f, z1 - 0.4f, height - 0.25f, 0, 3, 0, 3, 0, v4(1, 1, 1, 1));
        mb_box(mb_props, x0, height - 0.25f, z0, x1, height + 0.55f, z0 + 0.42f, 1, 1, 0, 1, 1, 0, trim_col);
        mb_box(mb_props, x0, height - 0.25f, z1 - 0.42f, x1, height + 0.55f, z1, 1, 1, 0, 1, 1, 0, trim_col);
        mb_box(mb_props, x1 - 0.42f, height - 0.25f, z0, x1, height + 0.55f, z1, 1, 1, 0, 1, 1, 0, trim_col);
        mb_box(mb_props, x0, height - 0.25f, z0, x0 + 0.42f, height + 0.55f, z1, 1, 1, 0, 1, 1, 0, trim_col);
        mb_box_ao(mb_props, x0 + 2.5f, height - 0.25f, cz - 2.6f, x0 + 4.3f, height + 0.95f, cz - 0.8f, 1, 1, 0, 1, 1, 0, 0.72f, 1.0f, hvac_col);
        mb_hquad(mb_props, x0 + 2.75f, x0 + 4.05f, cz - 2.35f, cz - 1.05f, height + 0.96f, 0, 1, 0, 1, 0, v4(0.14f, 0.15f, 0.18f, 1.0f));
        mb_box_ao(mb_props, x0 + 2.5f, height - 0.25f, cz + 0.8f, x0 + 4.3f, height + 0.95f, cz + 2.6f, 1, 1, 0, 1, 1, 0, 0.72f, 1.0f, hvac_col);
        mb_hquad(mb_props, x0 + 2.75f, x0 + 4.05f, cz + 1.05f, cz + 2.35f, height + 0.96f, 0, 1, 0, 1, 0, v4(0.14f, 0.15f, 0.18f, 1.0f));

        /* Horizontal eyebrow window visors on the street facade */
        for (int fl = 1; fl <= 2; ++fl) {
            float ey = 4.2f + (float)fl * (height - 5.0f) * 0.36f;
            if (ey < height - 1.2f) {
                mb_box_ao(mb_props, x1 - 0.05f, ey, z0 + 0.8f, x1 + 0.52f, ey + 0.20f, z1 - 0.8f,
                          1, 1, 0, 1, 1, 1, 0.64f, 1.0f, trim_col);
            }
        }

        /* Stepped upper crown */
        float cw = width_x * 0.58f;
        float cd = depth_z * 0.46f;
        float ch = rng_range(&rng, 2.8f, 4.6f);
        float cx0 = x1 - cw - 1.2f;
        float cz0 = cz - cd * 0.5f;
        float cz1 = cz + cd * 0.5f;
        mb_box_ao(mb_h, cx0, height, cz0, x1 - 0.8f, height + ch, cz1,
                  1.0f / 6.0f, 1.0f / 6.0f, 0.55f, 1.0f, 0, 0, 0.78f, 1.0f, col);
        mb_hquad(mb_roof, cx0, x1 - 0.8f, cz0, cz1, height + ch, 0, 2, 0, 2, 0, v4(1, 1, 1, 1));

        /* Central vertical fin rising through the crown */
        mb_box_ao(mb_props, x1 - 0.2f, 4.2f, cz - 0.35f, x1 + 0.75f, height + ch + 1.2f, cz + 0.35f,
                  1, 1, 0, 1, 1, 0, 0.76f, 1.0f, trim_col);

        /* Entrance marquee canopy + support pillars */
        float mw = 3.2f;
        float md = depth_z * 0.44f;
        mb_box_ao(mb_props, x1, 3.55f, cz - md * 0.5f, x1 + mw, 4.05f, cz + md * 0.5f,
                  1, 1, 0, 1, 1, 1, 0.58f, 1.0f, trim_col);
        mb_box_ao(mb_props, x1 + mw - 0.38f, 0.14f, cz - md * 0.44f, x1 + mw - 0.14f, 3.55f, cz - md * 0.44f + 0.24f,
                  1, 1, 0, 1, 0, 0, 0.70f, 1.0f, col);
        mb_box_ao(mb_props, x1 + mw - 0.38f, 0.14f, cz + md * 0.44f - 0.24f, x1 + mw - 0.14f, 3.55f, cz + md * 0.44f,
                  1, 1, 0, 1, 0, 0, 0.70f, 1.0f, col);

        /* Sidewalk cafe umbrellas with warm lights underneath */
        vec4 umb_col = (i % 2 == 0) ? v4(0.76f, 0.28f, 0.24f, 1.0f) : v4(0.18f, 0.48f, 0.56f, 1.0f);
        for (int u_i = -1; u_i <= 1; u_i += 2) {
            float uz = cz + (float)u_i * (depth_z * 0.33f);
            float ux = x1 + 2.4f;
            mb_box(mb_props, ux - 0.04f, 0.14f, uz - 0.04f, ux + 0.04f, 2.35f, uz + 0.04f, 1, 1, 0, 1, 0, 0, v4(0.24f, 0.20f, 0.18f, 1.0f));
            mb_box_ao(mb_props, ux - 0.95f, 2.25f, uz - 0.95f, ux + 0.95f, 2.45f, uz + 0.95f, 1, 1, 0, 1, 1, 1, 0.65f, 1.0f, umb_col);
            mb_halo_billboard(mb_glow, ux, 1.15f, uz, 0.65f, v4(1.0f, 0.76f, 0.36f, 0.24f));
            add_lamp(g, v3(ux, 2.15f, uz), 0.05f, 6.5f);
        }

        /* Neon tubes */
        vec4 n_coral = v4(1.00f, 0.28f, 0.62f, 1.0f);
        vec4 n_aqua  = v4(0.20f, 0.92f, 1.00f, 1.0f);
        vec4 n_amber = v4(1.00f, 0.78f, 0.30f, 1.0f);
        vec4 n_col1 = (i % 2 == 0) ? n_coral : n_aqua;
        vec4 n_col2 = (i % 3 == 0) ? n_amber : ((i % 2 == 0) ? n_aqua : n_coral);

        mb_box(mb_neon_st, x1 + 0.70f, 4.4f, cz - 0.07f, x1 + 0.80f, height + ch + 1.1f, cz + 0.07f, 1, 1, 0, 1, 1, 0, n_col1);
        mb_box(mb_neon_st, x1 + mw - 0.04f, 3.74f, cz - md * 0.5f, x1 + mw + 0.05f, 3.86f, cz + md * 0.5f, 1, 1, 0, 1, 1, 0, n_col2);
        MeshBuilder *crown_mb = (i % 3 == 0) ? mb_neon_pl : mb_neon_st;
        mb_box(crown_mb, x1 - 0.85f, height + ch - 0.06f, cz0, x1 - 0.74f, height + ch + 0.10f, cz1, 1, 1, 0, 1, 1, 0, n_col2);

        mb_halo_billboard(mb_glow, x1 + 0.82f, height + ch + 0.8f, cz, 1.6f, v4(n_col1.x, n_col1.y, n_col1.z, 0.26f));
        mb_halo_billboard(mb_glow, x1 + mw + 0.06f, 3.80f, cz, 1.8f, v4(n_col2.x, n_col2.y, n_col2.z, 0.22f));
    }
}

/* ------------------------------------------------------------------ */
/* Towers                                                              */
/* ------------------------------------------------------------------ */
static void add_skyscraper(CityScene *s, SceneGeo *g, int style_b,
                           float cx, float cz, float wx, float wz, float h,
                           vec4 tint, vec4 neon_col, int has_spire, int register_col) {
    MeshBuilder *mb_roof    = &g->mb[BK_ROOF];
    MeshBuilder *mb_props   = &g->mb[BK_PROPS];
    MeshBuilder *mb_neon_st = &g->mb[BK_NEON];
    MeshBuilder *mb_neon_pl = &g->mb[BK_NEON_PULSE];
    MeshBuilder *mb_glow    = &g->mb[BK_GLOW];
    MeshBuilder *mb_sky     = style_b ? &g->mb[BK_FACADE_SB] : &g->mb[BK_FACADE_SA];

    float x0 = cx - wx * 0.5f;
    float x1 = cx + wx * 0.5f;
    float z0 = cz - wz * 0.5f;
    float z1 = cz + wz * 0.5f;
    vec4 roof_trim = v4(0.24f, 0.26f, 0.30f, 1.0f);
    vec4 hvac_col  = v4(0.42f, 0.44f, 0.48f, 1.0f);

    if (register_col) {
        add_collider(s, x0, x1, z0, z1);
    }

    /* Tier 1: podium + main curtain-wall shaft */
    float h1 = h * 0.70f;
    float v_tiles1 = floorf(h1 / 28.0f + 0.5f);
    if (v_tiles1 < 1.0f) v_tiles1 = 1.0f;
    mb_box_ao(mb_sky, x0, 0.0f, z0, x1, h1, z1, 1.0f / 18.0f, 1.0f / 18.0f,
              0.0f, v_tiles1, 0, 0, 0.55f, 1.0f, tint);
    mb_hquad(mb_roof, x0, x1, z0, z1, h1, 0, 3, 0, 3, 0, v4(1, 1, 1, 1));

    /* Tier 2: setback upper shaft */
    float swx = wx * 0.72f;
    float swz = wz * 0.72f;
    float sx0 = cx - swx * 0.5f, sx1 = cx + swx * 0.5f;
    float sz0 = cz - swz * 0.5f, sz1 = cz + swz * 0.5f;
    float v_tiles2 = floorf((h - h1) / 28.0f + 0.5f);
    if (v_tiles2 < 1.0f) v_tiles2 = 1.0f;
    mb_box_ao(mb_sky, sx0, h1, sz0, sx1, h, sz1, 1.0f / 16.0f, 1.0f / 16.0f,
              0.0f, v_tiles2, 0, 0, 0.85f, 1.0f, tint);

    /* Roof deck + parapet + mechanical penthouse */
    mb_hquad(mb_roof, sx0, sx1, sz0, sz1, h, 0, 2, 0, 2, 0, v4(1, 1, 1, 1));
    if (register_col) {
        mb_box(mb_props, sx0, h, sz0, sx1, h + 0.65f, sz0 + 0.4f, 1, 1, 0, 1, 1, 0, roof_trim);
        mb_box(mb_props, sx0, h, sz1 - 0.4f, sx1, h + 0.65f, sz1, 1, 1, 0, 1, 1, 0, roof_trim);
        mb_box(mb_props, sx1 - 0.4f, h, sz0, sx1, h + 0.65f, sz1, 1, 1, 0, 1, 1, 0, roof_trim);
        float pw = swx * 0.42f, pz = swz * 0.42f;
        mb_box_ao(mb_props, cx - pw * 0.5f, h, cz - pz * 0.5f, cx + pw * 0.5f, h + 2.5f, cz + pz * 0.5f,
                  1, 1, 0, 1, 1, 0, 0.72f, 1.0f, roof_trim);
        mb_box_ao(mb_props, sx0 + 1.5f, h, sz0 + 1.5f, sx0 + 3.2f, h + 1.0f, sz0 + 3.2f,
                  1, 1, 0, 1, 1, 0, 0.75f, 1.0f, hvac_col);
    }

    /* Rooftop crown accent strip */
    mb_box(mb_neon_st, sx1 - 0.14f, h + 0.55f, sz0 - 0.08f, sx1 + 0.08f, h + 0.78f, sz1 + 0.08f, 1, 1, 0, 1, 1, 0, neon_col);
    if (register_col) {
        mb_box(mb_neon_st, sx0 - 0.08f, h + 0.55f, sz0 - 0.08f, sx1 + 0.08f, h + 0.78f, sz0 + 0.14f, 1, 1, 0, 1, 1, 0, neon_col);
        mb_box(mb_neon_st, sx0 - 0.08f, h + 0.55f, sz1 - 0.14f, sx1 + 0.08f, h + 0.78f, sz1 + 0.08f, 1, 1, 0, 1, 1, 0, neon_col);
    }

    /* Steel spire + pulsing aviation beacon */
    if (has_spire) {
        float sp_h = 8.0f + (h * 0.12f);
        mb_box(mb_props, cx - 0.42f, h + 2.6f, cz - 0.42f, cx + 0.42f, h + 2.6f + sp_h * 0.45f, cz + 0.42f,
               1, 1, 0, 1, 1, 0, v4(0.32f, 0.34f, 0.40f, 1.0f));
        mb_box(mb_props, cx - 0.18f, h + 2.6f + sp_h * 0.45f, cz - 0.18f, cx + 0.18f, h + 2.6f + sp_h, cz + 0.18f,
               1, 1, 0, 1, 1, 0, v4(0.45f, 0.47f, 0.52f, 1.0f));
        float by = h + 2.6f + sp_h;
        mb_box(mb_neon_pl, cx - 0.35f, by, cz - 0.35f, cx + 0.35f, by + 0.65f, cz + 0.35f,
               1, 1, 0, 1, 1, 0, v4(1.0f, 0.12f, 0.12f, 1.0f));
        mb_halo_billboard(mb_glow, cx, by + 0.35f, cz, 2.6f, v4(1.0f, 0.14f, 0.10f, 0.42f));
    }
}

static void build_skyscrapers(CityScene *s, SceneGeo *g) {
    static const float tints[5][3] = {
        { 0.88f, 0.93f, 0.98f }, /* cool sea-glass silver */
        { 0.96f, 0.88f, 0.82f }, /* warm champagne bronze */
        { 0.80f, 0.92f, 0.94f }, /* coastal glass */
        { 0.94f, 0.92f, 0.88f }, /* pearl limestone */
        { 0.84f, 0.87f, 0.94f }  /* steel slate */
    };
    static const float neons[3][3] = {
        { 0.32f, 0.84f, 1.00f },
        { 1.00f, 0.72f, 0.36f },
        { 0.96f, 0.44f, 0.72f }
    };
    static const float block_z[4] = { -135.0f, -45.0f, 45.0f, 135.0f };
    uint32_t rng = 0xCAFEBABEu;
    int idx = 0;

    /* Row 1: mid-rise towers behind the hotels */
    for (int b = 0; b < 4; ++b) {
        for (int k = 0; k < 2; ++k) {
            float cz = block_z[b] + (k == 0 ? -20.0f : 20.0f);
            float h  = rng_range(&rng, 29.0f, 48.0f);
            float wx = rng_range(&rng, 13.5f, 16.5f);
            float wz = rng_range(&rng, 22.0f, 28.0f);
            const float *t = tints[idx % 5];
            const float *n = neons[idx % 3];
            add_skyscraper(s, g, (idx % 2), -45.5f, cz, wx, wz, h,
                           v4(t[0], t[1], t[2], 1), v4(n[0], n[1], n[2], 1),
                           (h > 44.0f), 1);
            idx++;
        }
    }

    /* Rows 2 & 3: downtown skyline */
    static const float dt_x[3] = { -87.0f, -120.0f, -156.0f };
    for (int b = 0; b < 4; ++b) {
        for (int r = 0; r < 3; ++r) {
            for (int k = 0; k < 2; ++k) {
                float cx = dt_x[r] + rng_range(&rng, -3.5f, 3.5f);
                float cz = block_z[b] + (k == 0 ? -19.0f : 19.0f) + rng_range(&rng, -3.0f, 3.0f);
                float base_h = (r == 1) ? 68.0f : 44.0f;
                float h  = base_h + rng_range(&rng, 0.0f, 48.0f);
                float wx = rng_range(&rng, 16.0f, 23.0f);
                float wz = rng_range(&rng, 18.0f, 26.0f);
                const float *t = tints[idx % 5];
                const float *n = neons[(idx + r) % 3];
                add_skyscraper(s, g, ((idx + r) % 3 == 0), cx, cz, wx, wz, h,
                               v4(t[0], t[1], t[2], 1), v4(n[0], n[1], n[2], 1),
                               (h > 78.0f), (r == 0));
                idx++;
            }
        }
    }

    /* North & south skyline backdrop towers */
    for (int side = 0; side < 2; ++side) {
        float z_base = (side == 0) ? -258.0f : 254.0f;
        for (int i = 0; i < 12; ++i) {
            float cx = -28.0f - (float)(i % 6) * 26.0f + rng_range(&rng, -5.0f, 5.0f);
            float cz = z_base + (float)(i / 6) * (side == 0 ? -36.0f : 36.0f) + rng_range(&rng, -6.0f, 6.0f);
            float h  = rng_range(&rng, 36.0f, 102.0f);
            float wx = rng_range(&rng, 16.0f, 22.0f);
            float wz = rng_range(&rng, 16.0f, 24.0f);
            const float *t = tints[idx % 5];
            const float *n = neons[idx % 3];
            add_skyscraper(s, g, (idx % 2), cx, cz, wx, wz, h,
                           v4(t[0], t[1], t[2], 1), v4(n[0], n[1], n[2], 1),
                           (h > 76.0f), 0);
            idx++;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Palms                                                               */
/* ------------------------------------------------------------------ */
static void add_palm_tree(MeshBuilder *mb_trunks, MeshBuilder *mb_fronds,
                          float bx, float by, float bz,
                          float height, float lean_x, float lean_z, float rot0) {
    /* Curved 4-sided trunk with smooth normals */
    const int segs = 3;
    const int sides = 4;
    float r_bot = 0.27f;
    float r_top = 0.11f;

    vec3 prev_ring[4];
    for (int s = 0; s <= segs; ++s) {
        float t = (float)s / (float)segs;
        float curve = t * t;
        vec3 c = v3(bx + lean_x * curve, by + height * t, bz + lean_z * curve);
        float r = lerpf(r_bot, r_top, t);
        float shade = lerpf(0.68f, 1.0f, t);
        vec4 col = v4(shade, shade, shade, 1.0f);

        vec3 ring[4];
        for (int k = 0; k < sides; ++k) {
            float ang = rot0 + ((float)k / (float)sides) * 2.0f * (float)M_PI;
            ring[k] = v3(c.x + cosf(ang) * r, c.y, c.z + sinf(ang) * r);
        }
        if (s > 0) {
            float v0 = ((float)(s - 1) / (float)segs) * (height * 0.45f);
            float v1 = ((float)s / (float)segs) * (height * 0.45f);
            float t_prev = (float)(s - 1) / (float)segs;
            vec3 c_prev = v3(bx + lean_x * t_prev * t_prev, by + height * t_prev, bz + lean_z * t_prev * t_prev);
            for (int k = 0; k < sides; ++k) {
                int kn = (k + 1) % sides;
                float u0 = (float)k / (float)sides;
                float u1 = (float)(k + 1) / (float)sides;
                vec3 p0 = prev_ring[k], p1 = prev_ring[kn];
                vec3 p2 = ring[kn],     p3 = ring[k];
                vec3 n0 = v3_norm(v3_sub(p0, c_prev));
                vec3 n1 = v3_norm(v3_sub(p1, c_prev));
                mb_quad_cols(mb_trunks, p0, p1, p2, p3, v3_norm(v3_add(n0, n1)), u0, v0, u1, v1, col, col, col, col);
            }
        }
        for (int k = 0; k < sides; ++k) prev_ring[k] = ring[k];
    }

    /* Coconut cluster under the crown */
    vec3 top = v3(bx + lean_x, by + height, bz + lean_z);
    mb_box(mb_trunks, top.x - 0.22f, top.y - 0.26f, top.z - 0.22f, top.x + 0.22f, top.y - 0.02f, top.z + 0.22f,
           1, 1, 0, 1, 0, 1, v4(0.45f, 0.34f, 0.20f, 1.0f));

    /*
     * 7 arched fronds, 3 segments each. Normals follow the frond curvature;
     * vertex alpha carries the wind sway weight (0 at the crown, 1 at the tip).
     */
    const int fronds = 7;
    for (int f = 0; f < fronds; ++f) {
        float ang = rot0 + ((float)f / (float)fronds) * 2.0f * (float)M_PI + ((f & 1) ? 0.14f : -0.10f);
        float dx = cosf(ang);
        float dz = sinf(ang);
        float px = -dz;
        float pz = dx;
        int upper_tier = (f % 3 == 0);
        float flen = (upper_tier ? 2.60f : 3.10f) + 0.25f * sinf((float)f * 1.9f);
        float rise = upper_tier ? 1.15f : 0.62f;
        float droop = upper_tier ? 1.25f : 1.85f;
        float half_w = 0.88f;
        float shade = upper_tier ? 1.0f : 0.88f;

        vec3 cc[4], cl[4], cr[4], nn[4];
        float tt[4];
        for (int seg = 0; seg <= 3; ++seg) {
            float t = (float)seg / 3.0f;
            float dist = flen * t;
            float y_off = rise * sinf(t * (float)M_PI * 0.62f) - t * t * droop;
            float w = (seg == 0) ? 0.0f : half_w * (0.45f + 0.55f * sinf(t * (float)M_PI * 0.78f));
            cc[seg] = v3(top.x + dx * dist, top.y + y_off, top.z + dz * dist);
            cl[seg] = v3(cc[seg].x - px * w, cc[seg].y - w * 0.18f, cc[seg].z - pz * w);
            cr[seg] = v3(cc[seg].x + px * w, cc[seg].y - w * 0.18f, cc[seg].z + pz * w);
            tt[seg] = t;
        }
        vec3 side = v3(px, 0.0f, pz);
        for (int k = 0; k <= 3; ++k) {
            int a = k > 0 ? k - 1 : 0;
            int b = k < 3 ? k + 1 : 3;
            vec3 n = v3_norm(v3_cross(side, v3_sub(cc[b], cc[a])));
            if (n.y < 0.0f) n = v3_scale(n, -1.0f);
            nn[k] = n;
        }
        for (int seg = 1; seg <= 3; ++seg) {
            vec3 p[4] = { cl[seg - 1], cr[seg - 1], cr[seg], cl[seg] };
            vec3 n[4] = { nn[seg - 1], nn[seg - 1], nn[seg], nn[seg] };
            float uv[8] = { 0.0f, tt[seg - 1], 1.0f, tt[seg - 1], 1.0f, tt[seg], 0.0f, tt[seg] };
            vec4 c[4] = {
                v4(shade, shade, shade, tt[seg - 1]), v4(shade, shade, shade, tt[seg - 1]),
                v4(shade, shade, shade, tt[seg]),     v4(shade, shade, shade, tt[seg])
            };
            mb_quad_n4(mb_fronds, p, n, uv, c);
        }
    }
}

static void build_palm_trees(SceneGeo *g) {
    MeshBuilder *mb_trunks = &g->mb[BK_TRUNKS];
    MeshBuilder *mb_fronds = &g->mb[BK_FRONDS];
    uint32_t rng = 0x50414C4Du;

    /* East boardwalk inner & outer rows */
    for (int i = 0; i < 20; ++i) {
        float z = -220.0f + (float)i * 23.0f;
        float h1 = rng_range(&rng, 7.2f, 10.4f);
        float h2 = rng_range(&rng, 6.8f, 9.8f);
        add_palm_tree(mb_trunks, mb_fronds, 10.3f, 0.14f, z, h1, rng_range(&rng, 0.2f, 0.8f),
                      rng_range(&rng, -0.4f, 0.4f), rng_range(&rng, 0, 6.28f));
        add_palm_tree(mb_trunks, mb_fronds, 16.3f, 0.14f, z + 11.5f, h2, rng_range(&rng, 0.3f, 1.0f),
                      rng_range(&rng, -0.4f, 0.4f), rng_range(&rng, 0, 6.28f));
    }

    /* West hotel sidewalk palms (skipping cross streets) */
    for (int i = 0; i < 18; ++i) {
        float z = -215.0f + (float)i * 25.0f;
        int skip = 0;
        static const float cz[5] = { -180.0f, -90.0f, 0.0f, 90.0f, 180.0f };
        for (int c = 0; c < 5; ++c) {
            if (fabsf(z - cz[c]) < 11.0f) skip = 1;
        }
        if (skip) continue;
        float h = rng_range(&rng, 7.2f, 10.0f);
        add_palm_tree(mb_trunks, mb_fronds, -10.5f, 0.14f, z, h, rng_range(&rng, -0.7f, -0.1f),
                      rng_range(&rng, -0.4f, 0.4f), rng_range(&rng, 0, 6.28f));
    }

    /* Beach palms */
    for (int i = 0; i < 12; ++i) {
        float z = -205.0f + (float)i * 36.0f + rng_range(&rng, -4.0f, 4.0f);
        float x = rng_range(&rng, 20.5f, 29.0f);
        float h = rng_range(&rng, 6.6f, 9.6f);
        add_palm_tree(mb_trunks, mb_fronds, x, 0.06f, z, h, rng_range(&rng, 0.5f, 1.3f),
                      rng_range(&rng, -0.5f, 0.5f), rng_range(&rng, 0, 6.28f));
    }
}

/* ------------------------------------------------------------------ */
/* Boulevard arch with the OCEAN sign, street lamps, traffic signals   */
/* ------------------------------------------------------------------ */
static void add_sign_letter(MeshBuilder *mb, char ch, float x0, float yc, float z,
                            float th, float dp, vec4 col) {
    const float xl = x0, xr = x0 + 1.0f, yt = yc + 1.0f, yb = yc - 1.0f, c = 0.30f;
    switch (ch) {
        case 'O':
        case 'C': {
            const float px[8] = { xl + c, xr - c, xr, xr, xr - c, xl + c, xl, xl };
            const float py[8] = { yt, yt, yt - c, yb + c, yb, yb, yb + c, yt - c };
            for (int i = 0; i < 8; ++i) {
                if (ch == 'C' && i == 2) continue; /* open right side */
                int j = (i + 1) % 8;
                add_neon_bar_xy(mb, px[i], py[i], px[j], py[j], z, th, dp, col);
            }
        } break;
        case 'E':
            add_neon_bar_xy(mb, xl, yt, xl, yb, z, th, dp, col);
            add_neon_bar_xy(mb, xl, yt, xr, yt, z, th, dp, col);
            add_neon_bar_xy(mb, xl, yc, xr - 0.2f, yc, z, th, dp, col);
            add_neon_bar_xy(mb, xl, yb, xr, yb, z, th, dp, col);
            break;
        case 'A':
            add_neon_bar_xy(mb, xl, yb, xl + 0.5f, yt, z, th, dp, col);
            add_neon_bar_xy(mb, xl + 0.5f, yt, xr, yb, z, th, dp, col);
            add_neon_bar_xy(mb, xl + 0.22f, yc - 0.15f, xr - 0.22f, yc - 0.15f, z, th, dp, col);
            break;
        case 'N':
            add_neon_bar_xy(mb, xl, yb, xl, yt, z, th, dp, col);
            add_neon_bar_xy(mb, xl, yt, xr, yb, z, th, dp, col);
            add_neon_bar_xy(mb, xr, yb, xr, yt, z, th, dp, col);
            break;
        default:
            break;
    }
}

static void build_arch_and_lamps(CityScene *s, SceneGeo *g) {
    MeshBuilder *mb_props   = &g->mb[BK_PROPS];
    MeshBuilder *mb_neon_st = &g->mb[BK_NEON];
    MeshBuilder *mb_neon_pl = &g->mb[BK_NEON_PULSE];
    MeshBuilder *mb_glow    = &g->mb[BK_GLOW];

    const float az = -35.0f;
    vec4 steel   = v4(0.24f, 0.25f, 0.30f, 1.0f);
    vec4 deco_st = v4(0.76f, 0.72f, 0.68f, 1.0f);
    vec4 sign_bg = v4(0.08f, 0.06f, 0.12f, 1.0f);
    vec4 n_pink  = v4(1.00f, 0.22f, 0.64f, 1.0f);
    vec4 n_cyan  = v4(0.20f, 0.92f, 1.00f, 1.0f);
    vec4 n_gold  = v4(1.00f, 0.80f, 0.32f, 1.0f);

    /* Stepped Art Deco columns */
    mb_box_ao(mb_props, -11.0f, 0.0f, az - 0.65f, -9.6f, 1.4f, az + 0.65f, 1, 1, 0, 1, 1, 0, 0.72f, 1.0f, deco_st);
    mb_box_ao(mb_props,   9.6f, 0.0f, az - 0.65f, 11.0f, 1.4f, az + 0.65f, 1, 1, 0, 1, 1, 0, 0.72f, 1.0f, deco_st);
    mb_box_ao(mb_props, -10.75f, 1.4f, az - 0.50f, -9.75f, 11.4f, az + 0.50f, 1, 1, 0, 1, 1, 0, 0.82f, 1.0f, steel);
    mb_box_ao(mb_props,   9.75f, 1.4f, az - 0.50f, 10.75f, 11.4f, az + 0.50f, 1, 1, 0, 1, 1, 0, 0.82f, 1.0f, steel);

    mb_box(mb_neon_st, -9.78f, 1.5f, az - 0.54f, -9.68f, 11.1f, az + 0.54f, 1, 1, 0, 1, 1, 0, n_cyan);
    mb_box(mb_neon_st,  9.68f, 1.5f, az - 0.54f,  9.78f, 11.1f, az + 0.54f, 1, 1, 0, 1, 1, 0, n_cyan);

    /* Span truss + crown */
    mb_box_ao(mb_props, -10.5f, 8.2f, az - 0.42f, 10.5f, 11.3f, az + 0.42f, 1, 1, 0, 1, 1, 1, 0.78f, 1.0f, sign_bg);
    mb_box_ao(mb_props, -5.8f, 11.3f, az - 0.36f, 5.8f, 12.1f, az + 0.36f, 1, 1, 0, 1, 1, 0, 0.85f, 1.0f, deco_st);

    mb_box(mb_neon_st, -10.5f, 8.16f, az - 0.48f, 10.5f, 8.30f, az + 0.48f, 1, 1, 0, 1, 1, 1, n_cyan);
    mb_box(mb_neon_st, -10.5f, 11.20f, az - 0.48f, 10.5f, 11.34f, az + 0.48f, 1, 1, 0, 1, 1, 1, n_cyan);
    mb_box(mb_neon_pl, -5.85f, 12.02f, az - 0.42f, 5.85f, 12.16f, az + 0.42f, 1, 1, 0, 1, 1, 1, n_pink);

    add_neon_bar_xy(mb_neon_st, -9.4f, 8.6f, -6.2f, 10.8f, az, 0.08f, 0.48f, n_gold);
    add_neon_bar_xy(mb_neon_st,  9.4f, 8.6f,  6.2f, 10.8f, az, 0.08f, 0.48f, n_gold);

    /* "OCEAN" lettering */
    {
        static const char word[5] = { 'O', 'C', 'E', 'A', 'N' };
        const float yc = 9.75f, th = 0.11f, dp = 0.49f;
        for (int i = 0; i < 5; ++i) {
            add_sign_letter(mb_neon_st, word[i], -3.5f + 1.5f * (float)i, yc, az, th, dp, n_pink);
        }
        for (float hx = -3.0f; hx <= 3.1f; hx += 2.0f) {
            mb_halo_billboard(mb_glow, hx, yc, az + 0.55f, 2.0f, v4(1.0f, 0.24f, 0.64f, 0.22f));
        }
    }

    /* Double-arm boulevard street lamps */
    static const float cross_z[5] = { -180.0f, -90.0f, 0.0f, 90.0f, 180.0f };
    vec4 pole_col  = v4(0.16f, 0.17f, 0.20f, 1.0f);
    vec4 lamp_warm = v4(1.00f, 0.80f, 0.42f, 1.0f);
    vec4 lamp_soft = v4(1.00f, 0.66f, 0.34f, 1.0f);

    for (float lz = -216.0f; lz <= 216.0f; lz += 36.0f) {
        int skip = (fabsf(lz - az) < 10.0f);
        for (int c = 0; c < 5; ++c) {
            if (fabsf(lz - cross_z[c]) < 10.0f) skip = 1;
        }
        if (skip) continue;

        for (int side = 0; side < 2; ++side) {
            float px = (side == 0) ? -9.45f : 9.45f;
            float dir = (side == 0) ? 1.0f : -1.0f;
            mb_box_ao(mb_props, px - 0.18f, 0.14f, lz - 0.18f, px + 0.18f, 0.95f, lz + 0.18f, 1, 1, 0, 1, 1, 0, 0.72f, 1.0f, pole_col);
            mb_box(mb_props, px - 0.09f, 0.95f, lz - 0.09f, px + 0.09f, 6.85f, lz + 0.09f, 1, 1, 0, 1, 0, 0, pole_col);

            float ax0 = (dir > 0) ? px - 0.8f : px - 2.0f;
            float ax1 = (dir > 0) ? px + 2.0f : px + 0.8f;
            mb_box(mb_props, ax0, 6.72f, lz - 0.06f, ax1, 6.86f, lz + 0.06f, 1, 1, 0, 1, 1, 0, pole_col);

            float rx = px + dir * 1.80f;
            mb_box(mb_props, rx - 0.36f, 6.62f, lz - 0.22f, rx + 0.36f, 6.74f, lz + 0.22f, 1, 1, 0, 1, 1, 0, pole_col);
            mb_box(mb_neon_st, rx - 0.26f, 6.46f, lz - 0.15f, rx + 0.26f, 6.62f, lz + 0.15f, 1, 1, 0, 1, 1, 1, lamp_warm);
            mb_halo_billboard(mb_glow, rx, 6.50f, lz, 1.45f, v4(1.0f, 0.76f, 0.34f, 0.50f));
            add_lamp(g, v3(rx, 6.45f, lz), 1.0f, 18.0f);
            add_street_lamp(s, v3(rx, 6.45f, lz));

            float sx = px - dir * 0.70f;
            mb_box(mb_neon_st, sx - 0.15f, 6.48f, lz - 0.15f, sx + 0.15f, 6.70f, lz + 0.15f, 1, 1, 0, 1, 1, 1, lamp_soft);
            add_lamp(g, v3(sx, 6.45f, lz), 0.30f, 10.0f);
        }
    }

    /* Mast-arm traffic signals at Z = -90, 0, +90 */
    static const float sig_z[3] = { -90.0f, 0.0f, 90.0f };
    for (int i = 0; i < 3; ++i) {
        float sz = sig_z[i] - 6.4f;
        mb_box(mb_props, -9.6f, 0.14f, sz - 0.12f, -9.35f, 6.4f, sz + 0.12f, 1, 1, 0, 1, 1, 0, pole_col);
        mb_box(mb_props, -9.5f, 6.15f, sz - 0.08f, 5.2f, 6.32f, sz + 0.08f, 1, 1, 0, 1, 1, 1, pole_col);

        for (int h = 0; h < 2; ++h) {
            float hx = (h == 0) ? -4.2f : 4.2f;
            mb_box(mb_props, hx - 0.22f, 5.35f, sz - 0.18f, hx + 0.22f, 6.22f, sz + 0.18f, 1, 1, 0, 1, 1, 1, pole_col);
            int is_green = (h == 1);
            vec4 sig_c = is_green ? v4(0.18f, 0.96f, 0.42f, 1.0f) : v4(1.00f, 0.18f, 0.14f, 1.0f);
            float ly = is_green ? 5.52f : 6.02f;
            mb_box(mb_neon_st, hx - 0.11f, ly - 0.10f, sz - 0.20f, hx + 0.11f, ly + 0.10f, sz + 0.20f, 1, 1, 0, 1, 1, 1, sig_c);
            mb_halo_billboard(mb_glow, hx, ly, sz, 0.95f, v4(sig_c.x, sig_c.y, sig_c.z, 0.36f));
        }
    }
}

/* ------------------------------------------------------------------ */
/* Beach props                                                         */
/* ------------------------------------------------------------------ */
static void build_beach_props(SceneGeo *g) {
    MeshBuilder *mb_props = &g->mb[BK_PROPS];
    MeshBuilder *mb_glow  = &g->mb[BK_GLOW];

    /* Pastel wooden lifeguard towers */
    static const float tower_z[3] = { -105.0f, -10.0f, 85.0f };
    static const float tower_cols[3][3] = {
        { 0.34f, 0.80f, 0.84f },
        { 0.96f, 0.56f, 0.52f },
        { 0.98f, 0.84f, 0.42f }
    };
    vec4 wood = v4(0.56f, 0.44f, 0.34f, 1.0f);
    vec4 roof = v4(0.92f, 0.90f, 0.88f, 1.0f);
    vec4 win  = v4(0.10f, 0.14f, 0.20f, 1.0f);

    for (int i = 0; i < 3; ++i) {
        float tx = 27.5f;
        float tz = tower_z[i];
        vec4 body = v4(tower_cols[i][0], tower_cols[i][1], tower_cols[i][2], 1.0f);

        mb_box(mb_props, tx - 1.3f, 0.0f, tz - 1.3f, tx - 1.1f, 2.0f, tz - 1.1f, 1, 1, 0, 1, 0, 0, wood);
        mb_box(mb_props, tx + 1.1f, 0.0f, tz - 1.3f, tx + 1.3f, 2.0f, tz - 1.1f, 1, 1, 0, 1, 0, 0, wood);
        mb_box(mb_props, tx - 1.3f, 0.0f, tz + 1.1f, tx - 1.1f, 2.0f, tz + 1.3f, 1, 1, 0, 1, 0, 0, wood);
        mb_box(mb_props, tx + 1.1f, 0.0f, tz + 1.1f, tx + 1.3f, 2.0f, tz + 1.3f, 1, 1, 0, 1, 0, 0, wood);
        mb_box_ao(mb_props, tx - 1.7f, 1.95f, tz - 1.7f, tx + 1.7f, 2.15f, tz + 1.7f, 1, 1, 0, 1, 1, 1, 0.72f, 1.0f, wood);
        mb_box(mb_props, tx - 2.3f, 0.05f, tz - 0.6f, tx - 1.7f, 1.95f, tz + 0.6f, 1, 1, 0, 1, 1, 0, wood);
        mb_box_ao(mb_props, tx - 1.25f, 2.15f, tz - 1.25f, tx + 1.25f, 3.85f, tz + 1.25f, 1, 1, 0, 1, 1, 0, 0.80f, 1.0f, body);
        mb_box(mb_props, tx - 1.28f, 3.05f, tz - 1.00f, tx + 1.28f, 3.62f, tz + 1.00f, 1, 1, 0, 1, 0, 0, win);
        mb_box_ao(mb_props, tx - 1.65f, 3.85f, tz - 1.65f, tx + 1.65f, 4.18f, tz + 1.65f, 1, 1, 0, 1, 1, 1, 0.72f, 1.0f, roof);
        mb_halo_billboard(mb_glow, tx, 3.45f, tz, 1.2f, v4(1.0f, 0.84f, 0.48f, 0.22f));
        add_lamp(g, v3(tx, 3.3f, tz), 0.05f, 7.0f);
    }

    /* Beach umbrellas & loungers */
    uint32_t rng = 0xBEA02026u;
    static const float umb_palette[4][3] = {
        { 0.90f, 0.34f, 0.30f },
        { 0.22f, 0.68f, 0.80f },
        { 0.96f, 0.80f, 0.30f },
        { 0.92f, 0.92f, 0.94f }
    };
    for (int i = 0; i < 12; ++i) {
        float uz = -185.0f + (float)i * 33.0f + rng_range(&rng, -4.0f, 4.0f);
        float ux = rng_range(&rng, 21.5f, 25.5f);
        const float *uc = umb_palette[i % 4];
        vec4 ucol = v4(uc[0], uc[1], uc[2], 1.0f);
        mb_box(mb_props, ux - 0.04f, 0.04f, uz - 0.04f, ux + 0.04f, 1.95f, uz + 0.04f, 1, 1, 0, 1, 0, 0, wood);
        mb_box_ao(mb_props, ux - 0.95f, 1.85f, uz - 0.95f, ux + 0.95f, 2.02f, uz + 0.95f, 1, 1, 0, 1, 1, 1, 0.65f, 1.0f, ucol);
        mb_box(mb_props, ux - 0.35f, 0.10f, uz - 1.15f, ux + 0.75f, 0.34f, uz - 0.55f, 1, 1, 0, 1, 1, 0, roof);
        mb_box(mb_props, ux - 0.35f, 0.10f, uz + 0.55f, ux + 0.75f, 0.34f, uz + 1.15f, 1, 1, 0, 1, 1, 0, roof);
    }
}

/* ------------------------------------------------------------------ */
/* Public: build / upload / occluders                                  */
/* ------------------------------------------------------------------ */
int scene_geo_build(CityScene *s, SceneGeo *g) {
    static const int caps[BK_COUNT] = {
        4096,  /* road */
        16384, /* sidewalk */
        1024,  /* sand */
        8192,  /* plaza */
        1024,  /* markings */
        2048, 2048, 4096, 4096, /* facades */
        2048,  /* roof */
        32768, /* props */
        16384, /* trunks */
        24576, /* fronds */
        4096,  /* water */
        2048,  /* water shore */
        8192,  /* neon */
        1024,  /* neon pulse */
        4096   /* glow */
    };
    memset(g, 0, sizeof(*g));
    for (int i = 0; i < BK_COUNT; ++i) {
        mb_init(&g->mb[i], caps[i]);
        if (!g->mb[i].data) {
            scene_geo_free(g);
            return -1;
        }
    }
    s->num_buildings = 0;
    s->n_street_lamps = 0;

    build_roads_and_ground(g);
    build_hotels(s, g);
    build_skyscrapers(s, g);
    build_palm_trees(g);
    build_arch_and_lamps(s, g);
    build_beach_props(g);
    return 0;
}

void scene_geo_free(SceneGeo *g) {
    for (int i = 0; i < BK_COUNT; ++i) mb_release(&g->mb[i]);
    free(g->lamps);
    g->lamps = NULL;
    g->nlamps = g->lamps_cap = 0;
}

#define CELL_SIZE 48.0f
#define GRID_X0  (-528.0f)
#define GRID_Z0  (-1008.0f)
#define GRID_NX  34
#define GRID_NZ  42

static int cell_index(float x, float z) {
    int cx = (int)floorf((x - GRID_X0) / CELL_SIZE);
    int cz = (int)floorf((z - GRID_Z0) / CELL_SIZE);
    if (cx < 0) cx = 0;
    if (cx >= GRID_NX) cx = GRID_NX - 1;
    if (cz < 0) cz = 0;
    if (cz >= GRID_NZ) cz = GRID_NZ - 1;
    /* columns along z: a boulevard view merges into long contiguous ranges */
    return cx * GRID_NZ + cz;
}

/* Keep repeating texture coordinates small (FP16 friendly), per triangle */
static void rebase_tri_uv(Vertex *v) {
    float fu = floorf(fminf(fminf(v[0].u, v[1].u), v[2].u));
    float fv = floorf(fminf(fminf(v[0].v, v[1].v), v[2].v));
    for (int k = 0; k < 3; ++k) {
        v[k].u -= fu;
        v[k].v -= fv;
    }
}

static void upload_batch(Batch *b, const MeshBuilder *mb, float pad) {
    memset(b, 0, sizeof(*b));
    int ntri = mb->count / 3;
    if (ntri <= 0 || !mb->data) return;

    const int NC = GRID_NX * GRID_NZ;
    int *key = (int *)malloc((size_t)ntri * sizeof(int));
    int *start = (int *)calloc((size_t)NC + 1, sizeof(int));
    int *fill = (int *)malloc((size_t)NC * sizeof(int));
    Vertex *out = (Vertex *)malloc((size_t)ntri * 3 * sizeof(Vertex));
    if (!key || !start || !fill || !out) {
        free(key); free(start); free(fill); free(out);
        return;
    }

    for (int t = 0; t < ntri; ++t) {
        const Vertex *v = &mb->data[t * 3];
        float cx = (v[0].px + v[1].px + v[2].px) * (1.0f / 3.0f);
        float cz = (v[0].pz + v[1].pz + v[2].pz) * (1.0f / 3.0f);
        key[t] = cell_index(cx, cz);
        start[key[t] + 1]++;
    }
    for (int i = 0; i < NC; ++i) start[i + 1] += start[i];
    memcpy(fill, start, (size_t)NC * sizeof(int));
    for (int t = 0; t < ntri; ++t) {
        int dst = fill[key[t]]++;
        memcpy(&out[dst * 3], &mb->data[t * 3], 3 * sizeof(Vertex));
        rebase_tri_uv(&out[dst * 3]);
    }

    int ncells = 0;
    for (int i = 0; i < NC; ++i) if (start[i + 1] > start[i]) ncells++;
    b->cells = (BatchCell *)malloc((size_t)ncells * sizeof(BatchCell));
    if (b->cells) {
        int ci = 0;
        for (int i = 0; i < NC; ++i) {
            int t0 = start[i], t1 = start[i + 1];
            if (t1 <= t0) continue;
            BatchCell *c = &b->cells[ci++];
            c->first = t0 * 3;
            c->count = (t1 - t0) * 3;
            vec3 mn = v3(1e30f, 1e30f, 1e30f), mx = v3(-1e30f, -1e30f, -1e30f);
            for (int k = c->first; k < c->first + c->count; ++k) {
                const Vertex *v = &out[k];
                mn.x = fminf(mn.x, v->px); mn.y = fminf(mn.y, v->py); mn.z = fminf(mn.z, v->pz);
                mx.x = fmaxf(mx.x, v->px); mx.y = fmaxf(mx.y, v->py); mx.z = fmaxf(mx.z, v->pz);
            }
            c->mn = v3(mn.x - pad, mn.y - pad, mn.z - pad);
            c->mx = v3(mx.x + pad, mx.y + pad, mx.z + pad);
        }
        b->ncells = ncells;
    }

    glGenBuffers(1, &b->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, b->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)ntri * 3 * sizeof(Vertex)), out, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    b->verts = ntri * 3;

    free(key);
    free(start);
    free(fill);
    free(out);
}

void scene_geo_upload(CityScene *s, const SceneGeo *g) {
    int total = 0;
    for (int i = 0; i < BK_COUNT; ++i) {
        float pad = (i == BK_FRONDS) ? 0.6f : (i == BK_GLOW ? 3.0f : 0.05f);
        upload_batch(&s->batch[i], &g->mb[i], pad);
        total += s->batch[i].verts;
    }
    printf("[scene] %d static vertices in %d batches\n", total, BK_COUNT);
}

static void occ_from_builder(OccList *occ, const MeshBuilder *mb, int alpha_tested) {
    for (int t = 0; t + 2 < mb->count; t += 3) {
        const Vertex *v = &mb->data[t];
        float maxy = fmaxf(fmaxf(v[0].py, v[1].py), v[2].py);
        if (maxy < 0.25f) continue;
        OccTri o;
        for (int k = 0; k < 3; ++k) {
            o.p[k] = v3(v[k].px, v[k].py, v[k].pz);
            o.u[k] = v[k].u;
            o.v[k] = v[k].v;
        }
        vec3 n = v3_cross(v3_sub(o.p[1], o.p[0]), v3_sub(o.p[2], o.p[0]));
        float len = v3_len(n);
        if (len < 1e-7f) continue;
        o.n = v3_scale(n, 1.0f / len);
        o.alpha_tested = (unsigned char)alpha_tested;
        o.two_sided = (unsigned char)alpha_tested;
        occ_add(occ, &o);
    }
}

void scene_geo_collect_occluders(const SceneGeo *g, OccList *occ) {
    static const int opaque[] = {
        BK_FACADE_HA, BK_FACADE_HB, BK_FACADE_SA, BK_FACADE_SB, BK_ROOF, BK_PROPS, BK_TRUNKS
    };
    for (size_t i = 0; i < sizeof(opaque) / sizeof(opaque[0]); ++i) {
        occ_from_builder(occ, &g->mb[opaque[i]], 0);
    }
    occ_from_builder(occ, &g->mb[BK_FRONDS], 1);
    printf("[scene] %d shadow casting triangles\n", occ->count);
}

/* ------------------------------------------------------------------ */
/* Sky dome (per mood vertex radiance), rain streaks, sun sprite quad  */
/* ------------------------------------------------------------------ */
/* Same colour as fogTerm() in the shaders: what fully fogged geometry shows */
static vec3 fog_colour(const AtmoDerived *der, vec3 sun_dir, vec3 d) {
    float s = fmaxf(v3_dot(d, sun_dir), 0.0f);
    float s2 = s * s, s4 = s2 * s2, s8 = s4 * s4;
    return v3_add(der->fog_col, v3_scale(der->sun_haze, s8 * s8 * 0.55f + s4 * 0.30f + s * 0.15f));
}

GLuint scene_build_sky_vbo(const AtmoParams *ap, const AtmoDerived *der, int *out_verts) {
    /* dense rings near the horizon where the radiance changes fastest */
    static const float el_deg[] = {
        -40.0f, -10.0f, -3.0f, 0.0f, 1.5f, 3.5f, 6.0f, 9.0f, 13.0f, 18.0f,
        24.0f, 31.0f, 39.0f, 48.0f, 58.0f, 69.0f, 80.0f, 90.0f
    };
    const int NE = (int)(sizeof(el_deg) / sizeof(el_deg[0]));
    const int NS = 48;
    vec3 *dir = (vec3 *)malloc((size_t)NE * (NS + 1) * sizeof(vec3));
    vec3 *col = (vec3 *)malloc((size_t)NE * (NS + 1) * sizeof(vec3));
    Vertex *vb = (Vertex *)malloc((size_t)(NE - 1) * NS * 6 * sizeof(Vertex));
    if (!dir || !col || !vb) {
        free(dir); free(col); free(vb);
        *out_verts = 0;
        return 0;
    }
    for (int e = 0; e < NE; ++e) {
        float el = el_deg[e] * (float)M_PI / 180.0f;
        for (int a = 0; a <= NS; ++a) {
            float az = (float)(a % NS) / (float)NS * 2.0f * (float)M_PI;
            vec3 d = v3(cosf(el) * cosf(az), sinf(el), cosf(el) * sinf(az));
            dir[e * (NS + 1) + a] = d;
            /*
             * Below the horizon the dome stands in for ground and ocean
             * beyond the far plane: give it the far-fog colour so the faded
             * world edge meets it without a seam.
             */
            col[e * (NS + 1) + a] = (el_deg[e] <= 0.0f) ? fog_colour(der, ap->sun_dir, d)
                                                         : atmo_sky_radiance(ap, d);
        }
    }
    int n = 0;
    for (int e = 0; e + 1 < NE; ++e) {
        for (int a = 0; a < NS; ++a) {
            int i00 = e * (NS + 1) + a, i01 = i00 + 1;
            int i10 = (e + 1) * (NS + 1) + a, i11 = i10 + 1;
            const int quad[6] = { i00, i10, i11, i00, i11, i01 };
            for (int k = 0; k < 6; ++k) {
                vec3 d = dir[quad[k]];
                vec3 c = col[quad[k]];
                vb[n++] = make_v(d, v3(0, 1, 0), 0.0f, 0.0f, v4(c.x, c.y, c.z, 1.0f));
            }
        }
    }
    GLuint vbo = 0;
    glGenBuffers(1, &vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)n * sizeof(Vertex)), vb, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    free(dir);
    free(col);
    free(vb);
    *out_verts = n;
    return vbo;
}

GLuint scene_build_rain_vbo(int streaks, int *out_verts) {
    if (streaks <= 0) {
        *out_verts = 0;
        return 0;
    }
    Vertex *vb = (Vertex *)malloc((size_t)streaks * 6 * sizeof(Vertex));
    if (!vb) {
        *out_verts = 0;
        return 0;
    }
    static const float qu[6] = { 0.0f, 1.0f, 1.0f, 0.0f, 1.0f, 0.0f };
    static const float qv[6] = { -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f };
    uint32_t rng = 0x7A1B5EEDu;
    int n = 0;
    for (int i = 0; i < streaks; ++i) {
        vec3 p = v3(rng_range(&rng, 0.0f, 0.999f), rng_range(&rng, 0.0f, 0.999f), rng_range(&rng, 0.0f, 0.999f));
        float a = rng_range(&rng, 0.35f, 1.0f);
        for (int k = 0; k < 6; ++k) {
            vb[n++] = make_v(p, v3(0, 1, 0), qu[k], qv[k], v4(1.0f, 1.0f, 1.0f, a));
        }
    }
    GLuint vbo = 0;
    glGenBuffers(1, &vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)n * sizeof(Vertex)), vb, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    free(vb);
    *out_verts = n;
    return vbo;
}

GLuint scene_build_sun_vbo(int *out_verts) {
    MeshBuilder mb;
    mb_init(&mb, 6);
    mb_quad(&mb, v3(-1, -1, 0), v3(1, -1, 0), v3(1, 1, 0), v3(-1, 1, 0),
            v3(0, 0, 1), 0.0f, 0.0f, 1.0f, 1.0f, v4(1, 1, 1, 1));
    GLuint vbo = 0;
    glGenBuffers(1, &vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)mb.count * sizeof(Vertex)), mb.data, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    *out_verts = mb.count;
    mb_release(&mb);
    return vbo;
}
