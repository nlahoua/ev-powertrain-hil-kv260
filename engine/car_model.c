// SPDX-License-Identifier: MIT
#include "car_model.h"
#include "shaders.h"
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

/* Material UV encoding for CAR_FS: u = metallic/reflectivity, v = glossiness/clearcoat */
#define MAT_PAINT   0.62f, 0.92f
#define MAT_GLASS   0.81f, 0.98f
#define MAT_CHROME  0.96f, 0.96f
#define MAT_CARBON  0.08f, 0.18f
#define MAT_RUBBER  0.04f, 0.10f
#define MAT_ALLOY   0.90f, 0.88f
#define MAT_ROTOR   0.72f, 0.55f
#define MAT_CALIPER 0.35f, 0.78f

#define NEON_HEAD_START  0
#define NEON_HEAD_COUNT  24  /* 2 projector lenses + 2 amber front markers */
#define NEON_TAIL_START  24
#define NEON_TAIL_COUNT  30  /* 3 slatted tail bars + 2 rear markers */

typedef struct {
    Vertex *data;
    int count;
    int cap;
} VertBuf;

static void vb_push_vert(VertBuf *vb, vec3 p, vec3 n, float u, float v, vec4 col) {
    if (vb->count >= vb->cap) {
        int new_cap = vb->cap ? vb->cap * 2 : 512;
        Vertex *pnew = (Vertex *)realloc(vb->data, (size_t)new_cap * sizeof(Vertex));
        if (!pnew) return;
        vb->data = pnew;
        vb->cap = new_cap;
    }
    Vertex *vt = &vb->data[vb->count++];
    vt->px = p.x; vt->py = p.y; vt->pz = p.z;
    vt->nx = n.x; vt->ny = n.y; vt->nz = n.z;
    vt->u  = u;   vt->v  = v;
    vt->r  = col.x; vt->g = col.y; vt->b = col.z; vt->a = col.w;
}

static vec4 v4(float x, float y, float z, float w) {
    vec4 c = { x, y, z, w };
    return c;
}

static void emit_tri_mat(VertBuf *vb, vec3 a, vec3 b, vec3 c,
                         float mu, float mv, vec4 col) {
    vec3 n = v3_norm(v3_cross(v3_sub(b, a), v3_sub(c, a)));
    vb_push_vert(vb, a, n, mu, mv, col);
    vb_push_vert(vb, b, n, mu, mv, col);
    vb_push_vert(vb, c, n, mu, mv, col);
}

static void emit_quad_mat(VertBuf *vb, vec3 p0, vec3 p1, vec3 p2, vec3 p3,
                          float mu, float mv, vec4 col) {
    vec3 n = v3_norm(v3_cross(v3_sub(p1, p0), v3_sub(p2, p0)));
    vb_push_vert(vb, p0, n, mu, mv, col);
    vb_push_vert(vb, p1, n, mu, mv, col);
    vb_push_vert(vb, p2, n, mu, mv, col);
    vb_push_vert(vb, p0, n, mu, mv, col);
    vb_push_vert(vb, p2, n, mu, mv, col);
    vb_push_vert(vb, p3, n, mu, mv, col);
}

static void emit_quad_uv_cols(VertBuf *vb, vec3 p0, vec3 p1, vec3 p2, vec3 p3,
                              vec2 uv0, vec2 uv1, vec2 uv2, vec2 uv3,
                              vec4 c0, vec4 c1, vec4 c2, vec4 c3) {
    vec3 n = v3_norm(v3_cross(v3_sub(p1, p0), v3_sub(p2, p0)));
    vb_push_vert(vb, p0, n, uv0.x, uv0.y, c0);
    vb_push_vert(vb, p1, n, uv1.x, uv1.y, c1);
    vb_push_vert(vb, p2, n, uv2.x, uv2.y, c2);
    vb_push_vert(vb, p0, n, uv0.x, uv0.y, c0);
    vb_push_vert(vb, p2, n, uv2.x, uv2.y, c2);
    vb_push_vert(vb, p3, n, uv3.x, uv3.y, c3);
}

static void emit_hex_mat(VertBuf *vb, const vec3 p[8], float mu, float mv, vec4 col) {
    emit_quad_mat(vb, p[1], p[0], p[3], p[2], mu, mv, col); /* -Z front */
    emit_quad_mat(vb, p[4], p[5], p[6], p[7], mu, mv, col); /* +Z back */
    emit_quad_mat(vb, p[5], p[1], p[2], p[6], mu, mv, col); /* +X right */
    emit_quad_mat(vb, p[0], p[4], p[7], p[3], mu, mv, col); /* -X left */
    emit_quad_mat(vb, p[7], p[6], p[2], p[3], mu, mv, col); /* +Y top */
    emit_quad_mat(vb, p[0], p[1], p[5], p[4], mu, mv, col); /* -Y bottom */
}

static void emit_box_mat(VertBuf *vb, float x0, float y0, float z0,
                         float x1, float y1, float z1,
                         float mu, float mv, vec4 col) {
    vec3 p[8] = {
        v3(x0, y0, z0), v3(x1, y0, z0), v3(x1, y1, z0), v3(x0, y1, z0),
        v3(x0, y0, z1), v3(x1, y0, z1), v3(x1, y1, z1), v3(x0, y1, z1)
    };
    emit_hex_mat(vb, p, mu, mv, col);
}

/*
 * Emit a smooth-normal grid of rows x cols vertices.
 * For grid(r,c):
 *   flip == 0: CCW is (r,c) -> (r+1,c) -> (r+1,c+1) -> (r,c+1)
 *   flip == 1: CCW is (r,c) -> (r,c+1) -> (r+1,c+1) -> (r+1,c)
 */
static void emit_smooth_grid_tilted(VertBuf *vb, const vec3 *pts, const vec4 *vcols,
                                    int rows, int cols, int flip, float mu, float mv,
                                    vec3 row0_bias, vec3 row1_bias,
                                    vec3 col0_bias, vec3 col1_bias) {
    int n_verts = rows * cols;
    vec3 *norms = (vec3 *)calloc((size_t)n_verts, sizeof(vec3));
    if (!norms) return;

    for (int r = 0; r < rows - 1; ++r) {
        for (int c = 0; c < cols - 1; ++c) {
            int i00 = r * cols + c;
            int i01 = r * cols + (c + 1);
            int i10 = (r + 1) * cols + c;
            int i11 = (r + 1) * cols + (c + 1);

            vec3 a = pts[i00], b, d;
            if (!flip) {
                b = pts[i10];
                d = pts[i11];
                vec3 fn1 = v3_cross(v3_sub(b, a), v3_sub(d, a));
                vec3 fn2 = v3_cross(v3_sub(d, a), v3_sub(pts[i01], a));
                norms[i00] = v3_add(norms[i00], v3_add(fn1, fn2));
                norms[i10] = v3_add(norms[i10], fn1);
                norms[i11] = v3_add(norms[i11], v3_add(fn1, fn2));
                norms[i01] = v3_add(norms[i01], fn2);
            } else {
                b = pts[i01];
                d = pts[i11];
                vec3 fn1 = v3_cross(v3_sub(b, a), v3_sub(d, a));
                vec3 fn2 = v3_cross(v3_sub(d, a), v3_sub(pts[i10], a));
                norms[i00] = v3_add(norms[i00], v3_add(fn1, fn2));
                norms[i01] = v3_add(norms[i01], fn1);
                norms[i11] = v3_add(norms[i11], v3_add(fn1, fn2));
                norms[i10] = v3_add(norms[i10], fn2);
            }
        }
    }

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            int i = r * cols + c;
            float l = v3_len(norms[i]);
            vec3 n = (l > 1e-7f) ? v3_scale(norms[i], 1.0f / l) : v3(0.0f, 1.0f, 0.0f);
            if (r == 0)        n = v3_add(n, row0_bias);
            if (r == rows - 1) n = v3_add(n, row1_bias);
            if (c == 0)        n = v3_add(n, col0_bias);
            if (c == cols - 1) n = v3_add(n, col1_bias);
            float nl = v3_len(n);
            norms[i] = (nl > 1e-7f) ? v3_scale(n, 1.0f / nl) : v3(0.0f, 1.0f, 0.0f);
        }
    }

    for (int r = 0; r < rows - 1; ++r) {
        for (int c = 0; c < cols - 1; ++c) {
            int i00 = r * cols + c;
            int i01 = r * cols + (c + 1);
            int i10 = (r + 1) * cols + c;
            int i11 = (r + 1) * cols + (c + 1);

            if (!flip) {
                vb_push_vert(vb, pts[i00], norms[i00], mu, mv, vcols[i00]);
                vb_push_vert(vb, pts[i10], norms[i10], mu, mv, vcols[i10]);
                vb_push_vert(vb, pts[i11], norms[i11], mu, mv, vcols[i11]);
                vb_push_vert(vb, pts[i00], norms[i00], mu, mv, vcols[i00]);
                vb_push_vert(vb, pts[i11], norms[i11], mu, mv, vcols[i11]);
                vb_push_vert(vb, pts[i01], norms[i01], mu, mv, vcols[i01]);
            } else {
                vb_push_vert(vb, pts[i00], norms[i00], mu, mv, vcols[i00]);
                vb_push_vert(vb, pts[i01], norms[i01], mu, mv, vcols[i01]);
                vb_push_vert(vb, pts[i11], norms[i11], mu, mv, vcols[i11]);
                vb_push_vert(vb, pts[i00], norms[i00], mu, mv, vcols[i00]);
                vb_push_vert(vb, pts[i11], norms[i11], mu, mv, vcols[i11]);
                vb_push_vert(vb, pts[i10], norms[i10], mu, mv, vcols[i10]);
            }
        }
    }

    free(norms);
}

static void emit_smooth_grid(VertBuf *vb, const vec3 *pts, const vec4 *vcols,
                             int rows, int cols, int flip, float mu, float mv) {
    vec3 z0 = v3(0.0f, 0.0f, 0.0f);
    emit_smooth_grid_tilted(vb, pts, vcols, rows, cols, flip, mu, mv, z0, z0, z0, z0);
}

/* Framed coastal license plate (teal headers + orange badge) */
static void emit_license_plate(VertBuf *vb, float cy, float z_surface, float facing_z) {
    const vec4 frame_col = v4(0.10f, 0.11f, 0.13f, 0.0f);
    const vec4 plate_col = v4(0.93f, 0.94f, 0.95f, 0.0f);
    const vec4 teal_col  = v4(0.08f, 0.68f, 0.62f, 0.0f);
    const vec4 badge_col = v4(0.96f, 0.54f, 0.14f, 0.0f);
    const vec4 ink_col   = v4(0.08f, 0.14f, 0.30f, 0.0f);

    float z_back = z_surface - facing_z * 0.014f;
    float z_p0   = z_surface;
    float z_p1   = z_surface + facing_z * 0.004f;
    float z_d0   = z_p1;
    float z_d1   = z_surface + facing_z * 0.007f;

    emit_box_mat(vb, -0.225f, cy - 0.052f, fminf(z_back, z_p0),
                      0.225f, cy + 0.052f, fmaxf(z_back, z_p0), MAT_CARBON, frame_col);
    emit_box_mat(vb, -0.205f, cy - 0.042f, fminf(z_p0, z_p1),
                      0.205f, cy + 0.042f, fmaxf(z_p0, z_p1), MAT_PAINT, plate_col);
    /* Top & bottom coastal teal bars */
    emit_box_mat(vb, -0.200f, cy + 0.025f, fminf(z_d0, z_d1),
                      0.200f, cy + 0.039f, fmaxf(z_d0, z_d1), MAT_PAINT, teal_col);
    emit_box_mat(vb, -0.200f, cy - 0.039f, fminf(z_d0, z_d1),
                      0.200f, cy - 0.025f, fmaxf(z_d0, z_d1), MAT_PAINT, teal_col);
    /* Center warm coastal sun badge */
    emit_box_mat(vb, -0.022f, cy - 0.018f, fminf(z_d0, z_d1),
                      0.022f, cy + 0.018f, fmaxf(z_d0, z_d1), MAT_PAINT, badge_col);
    /* Crisp dark registration glyphs ("OD" | "86") */
    emit_box_mat(vb, -0.155f, cy - 0.016f, fminf(z_d0, z_d1),
                     -0.115f, cy + 0.018f, fmaxf(z_d0, z_d1), MAT_CARBON, ink_col);
    emit_box_mat(vb, -0.095f, cy - 0.016f, fminf(z_d0, z_d1),
                     -0.055f, cy + 0.018f, fmaxf(z_d0, z_d1), MAT_CARBON, ink_col);
    emit_box_mat(vb,  0.055f, cy - 0.016f, fminf(z_d0, z_d1),
                      0.095f, cy + 0.018f, fmaxf(z_d0, z_d1), MAT_CARBON, ink_col);
    emit_box_mat(vb,  0.115f, cy - 0.016f, fminf(z_d0, z_d1),
                      0.155f, cy + 0.018f, fmaxf(z_d0, z_d1), MAT_CARBON, ink_col);
}

/* Wheel arch cutout curve (returns arch roof Y at z around axle z_c, or y_sill outside) */
static float wheel_arch_y(float z, float z_c, float r_arch, float y_sill) {
    float dz = fabsf(z - z_c);
    if (dz >= r_arch) return y_sill;
    float h = sqrtf(fmaxf(0.0f, r_arch * r_arch - dz * dz));
    return fmaxf(y_sill, 0.34f + h);
}

/* Shared longitudinal shoulder profile so hood, side flanks, and wheel arches align seamlessly */
static void car_shoulder_profile(float z, float *out_hw, float *out_y_top) {
    float hw;
    if (z < -1.50f)      hw = lerpf(0.84f, 0.97f, smoothstepf(-2.28f, -1.50f, z));
    else if (z < 0.15f)  hw = lerpf(0.97f, 0.95f, smoothstepf(-1.50f,  0.15f, z));
    else if (z < 1.55f)  hw = lerpf(0.95f, 1.04f, smoothstepf( 0.15f,  1.55f, z));
    else                 hw = lerpf(1.04f, 0.98f, smoothstepf( 1.55f,  2.22f, z));

    float yt;
    if (z < -1.36f)      yt = lerpf(0.38f, 0.76f, smoothstepf(-2.28f, -1.48f, z));
    else if (z < -0.66f) yt = lerpf(0.76f, 0.75f, smoothstepf(-1.36f, -0.66f, z));
    else                 yt = lerpf(0.75f, 0.84f, smoothstepf(-0.66f,  2.22f, z));

    *out_hw = hw;
    *out_y_top = yt;
}

/* Build recessed cylindrical dark wheel-well liner tucked cleanly behind the outer fender */
static void build_wheel_arch(VertBuf *vb, float side, float z_c, float r_well,
                             float x_inner, float x_outer, vec4 trim) {
    const int SEG = 10;
    for (int i = 0; i < SEG; ++i) {
        float a0 = (float)i / (float)SEG * (float)M_PI;
        float a1 = (float)(i + 1) / (float)SEG * (float)M_PI;
        float c0 = cosf(a0), s0 = sinf(a0);
        float c1 = cosf(a1), s1 = sinf(a1);

        float z0 = z_c - r_well * c0, y0 = 0.34f + r_well * s0;
        float z1 = z_c - r_well * c1, y1 = 0.34f + r_well * s1;

        vec3 p_in0  = v3(side * x_inner, y0, z0);
        vec3 p_in1  = v3(side * x_inner, y1, z1);
        vec3 p_out0 = v3(side * x_outer, y0, z0);
        vec3 p_out1 = v3(side * x_outer, y1, z1);

        if (side > 0.0f) {
            emit_quad_mat(vb, p_in0, p_out0, p_out1, p_in1, MAT_RUBBER, trim);
        } else {
            emit_quad_mat(vb, p_out0, p_in0, p_in1, p_out1, MAT_RUBBER, trim);
        }
    }
    vec3 w0 = v3(side * x_inner, 0.24f, z_c - r_well);
    vec3 w1 = v3(side * x_inner, 0.24f, z_c + r_well);
    vec3 w2 = v3(side * x_inner, 0.34f + r_well, z_c + r_well);
    vec3 w3 = v3(side * x_inner, 0.34f + r_well, z_c - r_well);
    if (side > 0.0f) emit_quad_mat(vb, w0, w3, w2, w1, MAT_RUBBER, trim);
    else             emit_quad_mat(vb, w0, w1, w2, w3, MAT_RUBBER, trim);
}

static void build_exhaust_pipe(VertBuf *vb, float cx, float cy, float z0, float z1,
                               float r_out, float r_in, vec4 chrome, vec4 dark) {
    const int SEG = 6;
    for (int i = 0; i < SEG; ++i) {
        float a0 = (float)i * (2.0f * (float)M_PI / (float)SEG);
        float a1 = (float)(i + 1) * (2.0f * (float)M_PI / (float)SEG);
        float c0 = cosf(a0), s0 = sinf(a0);
        float c1 = cosf(a1), s1 = sinf(a1);

        vec3 o0a = v3(cx + r_out * c0, cy + r_out * s0, z0);
        vec3 o1a = v3(cx + r_out * c1, cy + r_out * s1, z0);
        vec3 o0b = v3(cx + r_out * c0, cy + r_out * s0, z1);
        vec3 o1b = v3(cx + r_out * c1, cy + r_out * s1, z1);
        vec3 i0b = v3(cx + r_in  * c0, cy + r_in  * s0, z1);
        vec3 i1b = v3(cx + r_in  * c1, cy + r_in  * s1, z1);

        emit_quad_mat(vb, o0a, o1a, o1b, o0b, MAT_CHROME, chrome);
        emit_quad_mat(vb, i0b, o0b, o1b, i1b, MAT_CHROME, chrome);
        emit_tri_mat(vb, v3(cx, cy, z1 - 0.07f), i0b, i1b, MAT_RUBBER, dark);
    }
}

/*
 * lod = 1 leaves out the small parts (grille slats, strakes, louvres, seats,
 * exhaust tips, plate, diffuser fins, floorpan): the mesh for distant cars
 * and for the planar shadows, which keeps the silhouette.
 */
static void build_body_mesh(VertBuf *vbp, int lod) {
#define vb (*vbp)

    /* Paintable panels use alpha = 1.0 (tinted dynamically); trim/glass use alpha = 0.0 */
    const vec4 paint      = v4(1.00f, 1.00f, 1.00f, 1.0f);
    const vec4 paint_hi   = v4(1.00f, 1.00f, 1.00f, 1.0f);
    const vec4 paint_ao   = v4(0.74f, 0.74f, 0.76f, 1.0f);
    const vec4 trim       = v4(0.08f, 0.08f, 0.10f, 0.0f);
    const vec4 trim_mid   = v4(0.14f, 0.14f, 0.17f, 0.0f);
    const vec4 glass      = v4(0.30f, 0.38f, 0.46f, 0.0f);
    const vec4 chrome     = v4(0.84f, 0.86f, 0.90f, 0.0f);
    const vec4 interior   = v4(0.10f, 0.08f, 0.09f, 0.0f);
    const vec4 seat_tan   = v4(0.32f, 0.20f, 0.14f, 0.0f);
    const vec4 v12_red    = v4(0.55f, 0.08f, 0.08f, 0.0f);

    /* 1. Sculpted Aerodynamic Hood & Front Nose Crown (matches side flank shoulder seamlessly) */
    {
        const int NZ = 6, NX = 9;
        static const float z_vals[6] = { -2.28f, -2.04f, -1.70f, -1.34f, -0.96f, -0.66f };
        vec3 pts[6 * 9];
        vec4 cols[6 * 9];

        for (int r = 0; r < NZ; ++r) {
            float z = z_vals[r];
            float hw = 0.0f, y_sh = 0.0f;
            car_shoulder_profile(z, &hw, &y_sh);
            for (int c = 0; c < NX; ++c) {
                float s = ((float)c / (float)(NX - 1)) * 2.0f - 1.0f;
                float ax = fabsf(s);
                float hood_dome   = (1.0f - ax * ax) * 0.055f * smoothstepf(-2.28f, -0.85f, z);
                float fender_arch = expf(-powf((ax - 0.72f) / 0.22f, 2.0f)) * 0.045f * smoothstepf(-2.26f, -1.20f, z);
                float x = s * hw;
                float y = y_sh + hood_dome + fender_arch;
                pts[r * NX + c] = v3(x, y, z);

                float ao = (r == 0) ? 0.85f : (ax > 0.90f ? 0.94f : 1.0f);
                cols[r * NX + c] = v4(ao, ao, ao, 1.0f);
            }
        }
        vec3 z0 = v3(0.0f, 0.0f, 0.0f);
        emit_smooth_grid_tilted(&vb, pts, cols, NZ, NX, 0, MAT_PAINT,
                                z0, z0, v3(-0.42f, 0.0f, 0.0f), v3(0.42f, 0.0f, 0.0f));
    }

    /* Front lower nose bumper wrap + recessed grille air dam + carbon chin splitter */
    emit_box_mat(&vb, -0.84f, 0.22f, -2.30f,  0.84f, 0.37f, -2.18f, MAT_CARBON, trim);
    emit_box_mat(&vb, -0.94f, 0.14f, -2.33f,  0.94f, 0.21f, -1.80f, MAT_CARBON, trim);
    if (!lod) {
        for (int l = 0; l < 3; ++l) {
            float ly = 0.24f + (float)l * 0.034f;
            emit_box_mat(&vb, -0.60f, ly, -2.29f, 0.60f, ly + 0.012f, -2.22f, MAT_CARBON, trim_mid);
        }
        emit_license_plate(&vb, 0.28f, -2.302f, -1.0f);
    }

    /* 2. Smooth Sculpted Left & Right Side Flanks (aligned with car_shoulder_profile + arch cutouts) */
    {
        const int NZ = 15, NY = 5;
        static const float z_vals[15] = {
            -2.28f, -2.00f, -1.75f, -1.58f, -1.36f, -1.14f, -0.97f,
            -0.55f,  0.15f,  0.97f,
             1.14f,  1.36f,  1.58f,  1.86f,  2.22f
        };
        vec3 pts[15 * 5];
        vec4 cols[15 * 5];

        for (int side_i = 0; side_i < 2; ++side_i) {
            float side = (side_i == 0) ? -1.0f : 1.0f;
            for (int r = 0; r < NZ; ++r) {
                float z = z_vals[r];
                float hw = 0.0f, y_top = 0.0f;
                car_shoulder_profile(z, &hw, &y_top);
                float yf = wheel_arch_y(z, -1.36f, 0.39f, 0.21f);
                float yr = wheel_arch_y(z,  1.36f, 0.39f, 0.21f);
                float y_bot = fminf(fmaxf(yf, yr), y_top - 0.03f);

                for (int c = 0; c < NY; ++c) {
                    float t = (float)c / (float)(NY - 1);
                    float y = lerpf(y_bot, y_top, t);
                    /* Mid-body muscular bulge tapering smoothly to exact shoulder width at top */
                    float flare = sinf(t * (float)M_PI) * 0.042f;
                    float x = side * (hw + flare);
                    pts[r * NY + c] = v3(x, y, z);

                    float ao = (c == 0) ? 0.68f : (c == 1 ? 0.88f : 1.0f);
                    cols[r * NY + c] = v4(ao, ao, ao, 1.0f);
                }
            }
            vec3 z0 = v3(0.0f, 0.0f, 0.0f);
            emit_smooth_grid_tilted(&vb, pts, cols, NZ, NY, (side > 0.0f) ? 1 : 0, MAT_PAINT,
                                    z0, z0, z0, v3(0.0f, 0.42f, 0.0f));
        }
    }

    /* Recessed cylindrical dark wheel wells cleanly inside the outer fender skin */
    build_wheel_arch(&vb, -1.0f, -1.36f, 0.385f, 0.70f, 0.94f, trim);
    build_wheel_arch(&vb, +1.0f, -1.36f, 0.385f, 0.70f, 0.94f, trim);
    build_wheel_arch(&vb, -1.0f,  1.36f, 0.385f, 0.70f, 0.99f, trim);
    build_wheel_arch(&vb, +1.0f,  1.36f, 0.385f, 0.70f, 0.99f, trim);

    /* Carbon rocker side skirts + side intake strake cavities & chamfered horizontal strakes */
    emit_box_mat(&vb, -1.02f, 0.15f, -0.94f, -0.84f, 0.22f,  0.94f, MAT_CARBON, trim);
    emit_box_mat(&vb,  0.84f, 0.15f, -0.94f,  1.02f, 0.22f,  0.94f, MAT_CARBON, trim);
    emit_box_mat(&vb, -1.02f, 0.34f, -0.26f, -0.93f, 0.66f,  0.88f, MAT_CARBON, trim);
    emit_box_mat(&vb,  0.93f, 0.34f, -0.26f,  1.02f, 0.66f,  0.88f, MAT_CARBON, trim);
    if (!lod) {
        for (int s = 0; s < 4; ++s) {
            float sy0 = 0.365f + (float)s * 0.072f;
            float sy1 = sy0 + 0.024f;
            emit_box_mat(&vb, -1.055f, sy0, -0.24f, -0.97f, sy1, 0.90f, MAT_PAINT, paint);
            emit_box_mat(&vb,  0.97f,  sy0, -0.24f,  1.055f, sy1, 0.90f, MAT_PAINT, paint);
        }
    }

    /* 3. Greenhouse: Dark Cabin Interior + Curved Windshield + Tinted Side Windows + Sculpted Roof */
    /* Dark cabin floor, dashboard, steering wheel & twin tan sport seats visible through tinted glass */
    emit_box_mat(&vb, -0.78f, 0.20f, -0.72f, 0.78f, 0.72f, 0.60f, MAT_CARBON, interior);
    emit_box_mat(&vb, -0.94f, 0.68f, -0.68f, 0.94f, 0.75f, 0.88f, MAT_PAINT, paint);
    if (!lod) {
        emit_box_mat(&vb, -0.68f, 0.70f, -0.62f, 0.68f, 0.80f, -0.22f, MAT_CARBON, interior);
        emit_box_mat(&vb, -0.52f, 0.68f, -0.05f, -0.14f, 0.94f, 0.32f, MAT_RUBBER, seat_tan);
        emit_box_mat(&vb,  0.14f, 0.68f, -0.05f,  0.52f, 0.94f, 0.32f, MAT_RUBBER, seat_tan);
    }

    /* Curved raked windshield (smooth grid) */
    {
        const int NZ = 4, NX = 5;
        vec3 pts[4 * 5];
        vec4 cols[4 * 5];
        for (int r = 0; r < NZ; ++r) {
            float t = (float)r / (float)(NZ - 1);
            float z = lerpf(-0.72f, -0.06f, t);
            float y_base = lerpf(0.73f, 1.11f, t);
            float hw = lerpf(0.84f, 0.68f, t);
            for (int c = 0; c < NX; ++c) {
                float s = ((float)c / (float)(NX - 1)) * 2.0f - 1.0f;
                float crown = (1.0f - s * s) * 0.045f;
                pts[r * NX + c] = v3(s * hw, y_base + crown * (0.4f + 0.6f * sinf(t * (float)M_PI)), z - crown * 0.5f);
                cols[r * NX + c] = glass;
            }
        }
        emit_smooth_grid(&vb, pts, cols, NZ, NX, 0, MAT_GLASS);
    }

    /* Sculpted curved cabin roof */
    {
        const int NZ = 5, NX = 7;
        vec3 pts[5 * 7];
        vec4 cols[5 * 7];
        for (int r = 0; r < NZ; ++r) {
            float t = (float)r / (float)(NZ - 1);
            float z = lerpf(-0.08f, 0.62f, t);
            float hw = lerpf(0.69f, 0.66f, t);
            float y_edge = lerpf(1.10f, 1.08f, t) + sinf(t * (float)M_PI) * 0.015f;
            for (int c = 0; c < NX; ++c) {
                float s = ((float)c / (float)(NX - 1)) * 2.0f - 1.0f;
                float crown = (1.0f - s * s) * 0.050f;
                pts[r * NX + c] = v3(s * hw, y_edge + crown, z);
                cols[r * NX + c] = paint_hi;
            }
        }
        emit_smooth_grid(&vb, pts, cols, NZ, NX, 0, MAT_PAINT);
    }

    /* Sleek A-pillars & B-pillars */
    vec3 ap_l[8] = {
        v3(-0.87f, 0.72f, -0.71f), v3(-0.81f, 0.72f, -0.71f),
        v3(-0.81f, 0.77f, -0.71f), v3(-0.87f, 0.77f, -0.71f),
        v3(-0.72f, 1.07f, -0.07f), v3(-0.66f, 1.07f, -0.07f),
        v3(-0.66f, 1.13f, -0.07f), v3(-0.72f, 1.13f, -0.07f)
    };
    emit_hex_mat(&vb, ap_l, MAT_PAINT, paint);
    vec3 ap_r[8] = {
        v3( 0.81f, 0.72f, -0.71f), v3( 0.87f, 0.72f, -0.71f),
        v3( 0.87f, 0.77f, -0.71f), v3( 0.81f, 0.77f, -0.71f),
        v3( 0.66f, 1.07f, -0.07f), v3( 0.72f, 1.07f, -0.07f),
        v3( 0.72f, 1.13f, -0.07f), v3( 0.66f, 1.13f, -0.07f)
    };
    emit_hex_mat(&vb, ap_r, MAT_PAINT, paint);

    /* Tinted curved side windows (left & right tumblehome glass) */
    {
        const int NZ = 3, NY = 3;
        vec3 pts[3 * 3];
        vec4 cols[3 * 3];
        for (int side_i = 0; side_i < 2; ++side_i) {
            float side = (side_i == 0) ? -1.0f : 1.0f;
            for (int r = 0; r < NZ; ++r) {
                float tz = (float)r / (float)(NZ - 1);
                float zb = lerpf(-0.62f, 0.56f, tz);
                float zt = lerpf(-0.08f, 0.56f, tz);
                float xb = side * lerpf(0.82f, 0.70f, tz);
                float xt = side * lerpf(0.70f, 0.67f, tz);
                for (int c = 0; c < NY; ++c) {
                    float ty = (float)c / (float)(NY - 1);
                    float y = lerpf(0.73f, 1.07f, ty);
                    float z = lerpf(zb, zt, ty);
                    float bow = side * sinf(ty * (float)M_PI) * 0.016f;
                    pts[r * NY + c] = v3(lerpf(xb, xt, ty) + bow, y, z);
                    cols[r * NY + c] = glass;
                }
            }
            emit_smooth_grid(&vb, pts, cols, NZ, NY, (side > 0.0f) ? 1 : 0, MAT_GLASS);
        }
    }

    /* Aerodynamic side mirrors on slim stalks */
    if (!lod) {
        emit_box_mat(&vb, -0.96f, 0.73f, -0.45f, -0.84f, 0.78f, -0.39f, MAT_CARBON, trim);
        emit_box_mat(&vb,  0.84f, 0.73f, -0.45f,  0.96f, 0.78f, -0.39f, MAT_CARBON, trim);
    }
    emit_box_mat(&vb, -1.11f, 0.76f, -0.52f, -0.91f, 0.85f, -0.35f, MAT_PAINT, paint);
    emit_box_mat(&vb,  0.91f, 0.76f, -0.52f,  1.11f, 0.85f, -0.35f, MAT_PAINT, paint);

    /* 4. Curved Rear Flying Buttresses, Louvered V12 Engine Bay & Sculpted Tail */
    {
        const int NZ = 5;
        for (int side_i = 0; side_i < 2; ++side_i) {
            float side = (side_i == 0) ? -1.0f : 1.0f;
            int flip_out = (side > 0.0f) ? 1 : 0;
            int flip_in  = (side > 0.0f) ? 0 : 1;
            vec3 pts_top[5 * 2], pts_out[5 * 2], pts_in[5 * 2];
            vec4 cols[5 * 2];
            vec3 o_bot[5], o_top[5], i_bot[5], i_top[5];

            for (int r = 0; r < NZ; ++r) {
                float t = (float)r / (float)(NZ - 1);
                float z = lerpf(0.56f, 1.98f, t);
                float xo = side * lerpf(0.72f, 0.96f, t);
                float xi = side * lerpf(0.62f, 0.72f, t);
                float yb = lerpf(0.74f, 0.77f, t);
                /* Smooth fastback arch from roof shoulder into rear haunch */
                float yt = lerpf(1.11f, 0.86f, powf(t, 0.82f)) + sinf(t * (float)M_PI) * 0.018f;
                o_bot[r] = v3(xo, yb, z);
                o_top[r] = v3(xo, yt, z);
                i_bot[r] = v3(xi, yb, z);
                i_top[r] = v3(xi, yt, z);

                pts_top[r * 2 + 0] = o_top[r];
                pts_top[r * 2 + 1] = i_top[r];
                pts_out[r * 2 + 0] = o_bot[r];
                pts_out[r * 2 + 1] = o_top[r];
                pts_in[r * 2 + 0]  = i_bot[r];
                pts_in[r * 2 + 1]  = i_top[r];
                cols[r * 2 + 0] = paint;
                cols[r * 2 + 1] = paint_hi;
            }
            emit_smooth_grid(&vb, pts_top, cols, NZ, 2, flip_out, MAT_PAINT);
            emit_smooth_grid(&vb, pts_out, cols, NZ, 2, flip_out, MAT_PAINT);
            emit_smooth_grid(&vb, pts_in,  cols, NZ, 2, flip_in,  MAT_PAINT);
            if (side < 0.0f) {
                emit_quad_mat(&vb, o_bot[NZ - 1], i_bot[NZ - 1], i_top[NZ - 1], o_top[NZ - 1], MAT_PAINT, paint);
                emit_quad_mat(&vb, i_bot[0], o_bot[0], o_top[0], i_top[0], MAT_PAINT, paint);
            } else {
                emit_quad_mat(&vb, i_bot[NZ - 1], o_bot[NZ - 1], o_top[NZ - 1], i_top[NZ - 1], MAT_PAINT, paint);
                emit_quad_mat(&vb, o_bot[0], i_bot[0], i_top[0], o_top[0], MAT_PAINT, paint);
            }
        }
    }

    /* Rear glass cabin bulkhead + red V12 intake plenum + louvered dark engine deck slats */
    emit_box_mat(&vb, -0.66f, 0.74f, 0.54f, 0.66f, 1.06f, 0.60f, MAT_GLASS, glass);
    emit_box_mat(&vb, -0.66f, 0.74f, 0.60f, 0.66f, 0.80f, 1.94f, MAT_CARBON, trim);
    if (!lod) {
        emit_box_mat(&vb, -0.34f, 0.78f, 0.85f, -0.14f, 0.84f, 1.55f, MAT_CALIPER, v12_red);
        emit_box_mat(&vb,  0.14f, 0.78f, 0.85f,  0.34f, 0.84f, 1.55f, MAT_CALIPER, v12_red);
        for (int l = 0; l < 5; ++l) {
            float lz = 0.68f + (float)l * 0.23f;
            float ly = 1.02f - (float)l * 0.044f;
            emit_box_mat(&vb, -0.63f, ly - 0.025f, lz, 0.63f, ly, lz + 0.14f, MAT_CARBON, trim_mid);
        }
    }

    /* Solid inner tail structure + curved rear deck & softly crowned tail fascia (z <= 2.235f for taillights at 2.238f) */
    emit_box_mat(&vb, -0.96f, 0.36f, 1.88f, 0.96f, 0.81f, 2.205f, MAT_PAINT, paint);
    {
        const int NZ = 3, NX = 7;
        vec3 pts[3 * 7];
        vec4 cols[3 * 7];
        for (int r = 0; r < NZ; ++r) {
            float tz = (float)r / (float)(NZ - 1);
            float z = lerpf(1.88f, 2.22f, tz);
            float hw = 0.0f, y_sh = 0.0f;
            car_shoulder_profile(z, &hw, &y_sh);
            for (int c = 0; c < NX; ++c) {
                float s = ((float)c / (float)(NX - 1)) * 2.0f - 1.0f;
                float crown = (1.0f - s * s) * 0.028f;
                pts[r * NX + c] = v3(s * hw, y_sh + crown, z);
                cols[r * NX + c] = (tz > 0.8f) ? paint : paint_hi;
            }
        }
        emit_smooth_grid(&vb, pts, cols, NZ, NX, 0, MAT_PAINT);
    }
    {
        const int NY = 4, NX = 7;
        vec3 pts[4 * 7];
        vec4 cols[4 * 7];
        for (int r = 0; r < NY; ++r) {
            float ty = (float)r / (float)(NY - 1);
            float y = lerpf(0.36f, 0.84f, ty);
            for (int c = 0; c < NX; ++c) {
                float s = ((float)c / (float)(NX - 1)) * 2.0f - 1.0f;
                float hw = 0.96f;
                float crown = (1.0f - s * s) * 0.025f * (0.5f + 0.5f * sinf(ty * (float)M_PI));
                pts[r * NX + c] = v3(s * hw, y, 2.205f + crown);
                cols[r * NX + c] = (ty < 0.25f) ? paint_ao : paint;
            }
        }
        emit_smooth_grid(&vb, pts, cols, NY, NX, 1, MAT_PAINT);
    }
    emit_box_mat(&vb, -0.94f, 0.48f, 2.18f, 0.94f, 0.69f, 2.235f, MAT_CARBON, trim);
    /* Rear license plate */
    if (!lod)
        emit_license_plate(&vb, 0.41f, 2.242f, 1.0f);

    /* Rear carbon diffuser + 4 vertical aero strakes + 4 hollow chrome exhaust tips */
    emit_box_mat(&vb, -0.97f, 0.16f, 2.06f, 0.97f, 0.36f, 2.27f, MAT_CARBON, trim);
    if (!lod) {
        for (int f = -2; f <= 2; ++f) {
            if (f == 0) continue;
            float fx = (float)f * 0.24f;
            emit_box_mat(&vb, fx - 0.02f, 0.14f, 2.12f, fx + 0.02f, 0.32f, 2.30f, MAT_CARBON, trim_mid);
        }
        build_exhaust_pipe(&vb, -0.74f, 0.24f, 2.22f, 2.36f, 0.052f, 0.040f, chrome, trim);
        build_exhaust_pipe(&vb, -0.61f, 0.24f, 2.22f, 2.36f, 0.052f, 0.040f, chrome, trim);
        build_exhaust_pipe(&vb,  0.61f, 0.24f, 2.22f, 2.36f, 0.052f, 0.040f, chrome, trim);
        build_exhaust_pipe(&vb,  0.74f, 0.24f, 2.22f, 2.36f, 0.052f, 0.040f, chrome, trim);
    }

    /* Twin aerodynamic wing pylons + contoured rear wing airfoil + endplates */
    emit_box_mat(&vb, -0.60f, 0.80f, 1.88f, -0.54f, 1.11f, 2.09f, MAT_CARBON, trim);
    emit_box_mat(&vb,  0.54f, 0.80f, 1.88f,  0.60f, 1.11f, 2.09f, MAT_CARBON, trim);
    {
        const int NZ = 3, NX = 5;
        vec3 pts[3 * 5];
        vec4 cols[3 * 5];
        static const float wz[3] = { 1.80f, 2.00f, 2.21f };
        static const float wy[3] = { 1.125f, 1.155f, 1.145f };
        for (int r = 0; r < NZ; ++r) {
            for (int c = 0; c < NX; ++c) {
                float s = ((float)c / (float)(NX - 1)) * 2.0f - 1.0f;
                pts[r * NX + c] = v3(s * 0.99f, wy[r] + (1.0f - s * s) * 0.015f, wz[r]);
                cols[r * NX + c] = paint_hi;
            }
        }
        emit_smooth_grid(&vb, pts, cols, NZ, NX, 0, MAT_PAINT);
    }
    emit_box_mat(&vb, -0.99f, 1.095f, 1.80f, 0.99f, 1.135f, 2.21f, MAT_PAINT, paint_ao);
    emit_box_mat(&vb, -1.02f, 1.03f, 1.78f, -0.97f, 1.21f, 2.23f, MAT_PAINT, paint);
    emit_box_mat(&vb,  0.97f, 1.03f, 1.78f,  1.02f, 1.21f, 2.23f, MAT_PAINT, paint);

    /* Chassis floorpan */
    if (!lod) emit_box_mat(&vb, -0.76f, 0.17f, -2.05f, 0.76f, 0.25f, 2.08f, MAT_CARBON, trim);
#undef vb
}

static void build_body(CarMesh *cm) {
    for (int lod = 0; lod < 2; ++lod) {
        VertBuf vb = {0};
        build_body_mesh(&vb, lod);
        GLuint vbo = 0;
        glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)vb.count * sizeof(Vertex)), vb.data, GL_STATIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        if (lod) { cm->body_lo_vbo = vbo; cm->body_lo_verts = vb.count; }
        else     { cm->body_vbo = vbo;    cm->body_verts = vb.count; }
        free(vb.data);
    }
}

static void build_wheel(CarMesh *cm) {
    VertBuf vb = {0};
    const int N = 10;
    const float R_TIRE = 0.34f;
    const float R_RIM  = 0.23f;
    const float R_HUB  = 0.068f;
    const float HW     = 0.125f;

    const vec4 rubber  = v4(0.08f, 0.08f, 0.09f, 0.0f);
    const vec4 alloy   = v4(0.82f, 0.84f, 0.88f, 0.0f);
    const vec4 chrome  = v4(0.92f, 0.94f, 0.96f, 0.0f);
    const vec4 rotor   = v4(0.54f, 0.56f, 0.60f, 0.0f);
    const vec4 caliper = v4(0.84f, 0.12f, 0.10f, 0.0f);

    for (int i = 0; i < N; ++i) {
        float a0 = (float)i * (2.0f * (float)M_PI / (float)N);
        float a1 = (float)(i + 1) * (2.0f * (float)M_PI / (float)N);
        float c0 = cosf(a0), s0 = sinf(a0);
        float c1 = cosf(a1), s1 = sinf(a1);

        vec3 tc0_l = v3(-HW * 0.90f, R_TIRE * s0, R_TIRE * c0);
        vec3 tc1_l = v3(-HW * 0.90f, R_TIRE * s1, R_TIRE * c1);
        vec3 tc0_r = v3(+HW * 0.90f, R_TIRE * s0, R_TIRE * c0);
        vec3 tc1_r = v3(+HW * 0.90f, R_TIRE * s1, R_TIRE * c1);

        vec3 m0_l  = v3(-HW, R_RIM * s0, R_RIM * c0);
        vec3 m1_l  = v3(-HW, R_RIM * s1, R_RIM * c1);
        vec3 m0_r  = v3(+HW, R_RIM * s0, R_RIM * c0);
        vec3 m1_r  = v3(+HW, R_RIM * s1, R_RIM * c1);

        emit_quad_mat(&vb, tc0_l, tc0_r, tc1_r, tc1_l, MAT_RUBBER, rubber);
        emit_quad_mat(&vb, m0_l, tc0_l, tc1_l, m1_l, MAT_RUBBER, rubber);
        emit_quad_mat(&vb, m0_r, m1_r, tc1_r, tc0_r, MAT_RUBBER, rubber);

        float r_rot = R_RIM * 0.80f;
        vec3 d0_l = v3(-HW * 0.45f, r_rot * s0, r_rot * c0);
        vec3 d1_l = v3(-HW * 0.45f, r_rot * s1, r_rot * c1);
        vec3 d0_r = v3(+HW * 0.45f, r_rot * s0, r_rot * c0);
        vec3 d1_r = v3(+HW * 0.45f, r_rot * s1, r_rot * c1);
        emit_tri_mat(&vb, v3(-HW * 0.45f, 0.0f, 0.0f), d0_l, d1_l, MAT_ROTOR, rotor);
        emit_tri_mat(&vb, v3(+HW * 0.45f, 0.0f, 0.0f), d1_r, d0_r, MAT_ROTOR, rotor);

        float r_lip = R_RIM * 0.86f;
        vec3 l0_l = v3(-HW * 0.96f, r_lip * s0, r_lip * c0);
        vec3 l1_l = v3(-HW * 0.96f, r_lip * s1, r_lip * c1);
        vec3 l0_r = v3(+HW * 0.96f, r_lip * s0, r_lip * c0);
        vec3 l1_r = v3(+HW * 0.96f, r_lip * s1, r_lip * c1);
        emit_quad_mat(&vb, l0_l, m0_l, m1_l, l1_l, MAT_CHROME, chrome);
        emit_quad_mat(&vb, l0_r, l1_r, m1_r, m0_r, MAT_CHROME, chrome);
    }

    emit_box_mat(&vb, -HW * 0.65f, 0.04f, 0.08f, -HW * 0.35f, 0.17f, 0.18f, MAT_CALIPER, caliper);
    emit_box_mat(&vb, +HW * 0.35f, 0.04f, 0.08f, +HW * 0.65f, 0.17f, 0.18f, MAT_CALIPER, caliper);

    for (int s = 0; s < 5; ++s) {
        float ang = (float)s * (2.0f * (float)M_PI / 5.0f);
        float da = 0.15f;
        float r_in = R_HUB * 0.88f;
        float r_out = R_RIM * 0.88f;
        float y0a = r_in * sinf(ang - da), z0a = r_in * cosf(ang - da);
        float y0b = r_in * sinf(ang + da), z0b = r_in * cosf(ang + da);
        float y1a = r_out * sinf(ang - da * 0.68f), z1a = r_out * cosf(ang - da * 0.68f);
        float y1b = r_out * sinf(ang + da * 0.68f), z1b = r_out * cosf(ang + da * 0.68f);

        emit_quad_mat(&vb, v3(-HW * 0.88f, y0a, z0a), v3(-HW * 0.94f, y1a, z1a),
                      v3(-HW * 0.94f, y1b, z1b), v3(-HW * 0.88f, y0b, z0b), MAT_ALLOY, alloy);
        emit_quad_mat(&vb, v3(+HW * 0.88f, y0a, z0a), v3(+HW * 0.88f, y0b, z0b),
                      v3(+HW * 0.94f, y1b, z1b), v3(+HW * 0.94f, y1a, z1a), MAT_ALLOY, alloy);
    }

    for (int s = 0; s < 5; ++s) {
        float a0 = (float)s * (2.0f * (float)M_PI / 5.0f);
        float a1 = (float)(s + 1) * (2.0f * (float)M_PI / 5.0f);
        emit_tri_mat(&vb, v3(-HW * 0.96f, 0.0f, 0.0f),
                     v3(-HW * 0.92f, R_HUB * sinf(a0), R_HUB * cosf(a0)),
                     v3(-HW * 0.92f, R_HUB * sinf(a1), R_HUB * cosf(a1)), MAT_CHROME, chrome);
        emit_tri_mat(&vb, v3(+HW * 0.96f, 0.0f, 0.0f),
                     v3(+HW * 0.92f, R_HUB * sinf(a1), R_HUB * cosf(a1)),
                     v3(+HW * 0.92f, R_HUB * sinf(a0), R_HUB * cosf(a0)), MAT_CHROME, chrome);
    }

    cm->wheel_verts = vb.count;
    glGenBuffers(1, &cm->wheel_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, cm->wheel_vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)vb.count * sizeof(Vertex)), vb.data, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    free(vb.data);
}

static GLuint upload_vbo(const VertBuf *vb) {
    GLuint vbo = 0;
    glGenBuffers(1, &vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)vb->count * sizeof(Vertex)), vb->data, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    return vbo;
}

static void build_lights_shadows_and_glow(CarMesh *cm) {
    const vec4 head_col  = v4(1.00f, 0.95f, 0.84f, 1.0f);
    const vec4 amber_col = v4(1.00f, 0.52f, 0.10f, 1.0f);
    const vec4 white_col = v4(1.00f, 1.00f, 1.00f, 1.0f);

    /* 1. Opaque Emissive Headlights & Slatted Taillights (neon_vbo) */
    VertBuf nb = {0};
    emit_quad_mat(&nb, v3(-0.56f, 0.37f, -2.28f), v3(-0.82f, 0.37f, -2.24f),
                  v3(-0.82f, 0.44f, -2.24f), v3(-0.56f, 0.44f, -2.28f), 0, 0, head_col);
    emit_quad_mat(&nb, v3( 0.82f, 0.37f, -2.24f), v3( 0.56f, 0.37f, -2.28f),
                  v3( 0.56f, 0.44f, -2.28f), v3( 0.82f, 0.44f, -2.24f), 0, 0, head_col);
    emit_quad_mat(&nb, v3(-0.965f, 0.33f, -1.94f), v3(-0.965f, 0.33f, -1.78f),
                  v3(-0.965f, 0.38f, -1.78f), v3(-0.965f, 0.38f, -1.94f), 0, 0, amber_col);
    emit_quad_mat(&nb, v3( 0.965f, 0.33f, -1.78f), v3( 0.965f, 0.33f, -1.94f),
                  v3( 0.965f, 0.38f, -1.94f), v3( 0.965f, 0.38f, -1.78f), 0, 0, amber_col);

    /* Slatted twin rear taillight cluster bars + rear red side markers */
    emit_quad_mat(&nb, v3(-0.90f, 0.50f, 2.238f), v3( 0.90f, 0.50f, 2.238f),
                  v3( 0.90f, 0.545f, 2.238f), v3(-0.90f, 0.545f, 2.238f), 0, 0, white_col);
    emit_quad_mat(&nb, v3(-0.90f, 0.565f, 2.238f), v3( 0.90f, 0.565f, 2.238f),
                  v3( 0.90f, 0.61f, 2.238f), v3(-0.90f, 0.61f, 2.238f), 0, 0, white_col);
    emit_quad_mat(&nb, v3(-0.90f, 0.63f, 2.238f), v3( 0.90f, 0.63f, 2.238f),
                  v3( 0.90f, 0.665f, 2.238f), v3(-0.90f, 0.665f, 2.238f), 0, 0, white_col);
    emit_quad_mat(&nb, v3(-1.035f, 0.42f, 1.86f), v3(-1.035f, 0.42f, 2.02f),
                  v3(-1.035f, 0.47f, 2.02f), v3(-1.035f, 0.47f, 1.86f), 0, 0, white_col);
    emit_quad_mat(&nb, v3( 1.035f, 0.42f, 2.02f), v3( 1.035f, 0.42f, 1.86f),
                  v3( 1.035f, 0.47f, 1.86f), v3( 1.035f, 0.47f, 2.02f), 0, 0, white_col);

    cm->neon_verts = nb.count;
    cm->neon_vbo = upload_vbo(&nb);
    free(nb.data);

    /* 2. Soft Optical Glow Halos (halo_vbo using TEX_GLOW, white RGB for tail tinting) */
    VertBuf hb = {0};
    const vec2 uv00 = { 0.0f, 0.0f }, uv10 = { 1.0f, 0.0f }, uv11 = { 1.0f, 1.0f }, uv01 = { 0.0f, 1.0f };
    /* Headlight glow sprites (0..11) */
    const vec4 hg_col = v4(1.0f, 0.92f, 0.74f, 0.75f);
    float hx[2] = { -0.69f, 0.69f };
    for (int i = 0; i < 2; ++i) {
        float r = 0.55f;
        emit_quad_uv_cols(&hb,
                          v3(hx[i] + r, 0.40f - r, -2.30f), v3(hx[i] - r, 0.40f - r, -2.30f),
                          v3(hx[i] - r, 0.40f + r, -2.30f), v3(hx[i] + r, 0.40f + r, -2.30f),
                          uv00, uv10, uv11, uv01, hg_col, hg_col, hg_col, hg_col);
    }
    /* Taillight glow sprites (12..23) */
    float tx[2] = { -0.58f, 0.58f };
    for (int i = 0; i < 2; ++i) {
        float rx = 0.62f, ry = 0.34f;
        emit_quad_uv_cols(&hb,
                          v3(tx[i] - rx, 0.58f - ry, 2.26f), v3(tx[i] + rx, 0.58f - ry, 2.26f),
                          v3(tx[i] + rx, 0.58f + ry, 2.26f), v3(tx[i] - rx, 0.58f + ry, 2.26f),
                          uv00, uv10, uv11, uv01, white_col, white_col, white_col, white_col);
    }
    cm->halo_verts = hb.count;
    cm->halo_vbo = upload_vbo(&hb);
    free(hb.data);

    /* 3. Feathered TEX_GLOW Headlight Ground Cones (cone_vbo) */
    VertBuf cb = {0};
    for (int i = 0; i < 2; ++i) {
        float cx = hx[i];
        emit_quad_uv_cols(&cb,
                          v3(cx - 1.6f, 0.055f, -1.8f), v3(cx + 1.6f, 0.055f, -1.8f),
                          v3(cx + 3.4f, 0.055f, -15.5f), v3(cx - 3.4f, 0.055f, -15.5f),
                          uv00, uv10, uv11, uv01,
                          v4(1.0f, 0.94f, 0.78f, 0.38f), v4(1.0f, 0.94f, 0.78f, 0.38f),
                          v4(1.0f, 0.90f, 0.72f, 0.00f), v4(1.0f, 0.90f, 0.72f, 0.00f));
    }
    cm->cone_verts = cb.count;
    cm->cone_vbo = upload_vbo(&cb);
    free(cb.data);

    /* 4. Textured Soft Underglow (under_vbo using TEX_GLOW) */
    VertBuf ub = {0};
    emit_quad_uv_cols(&ub,
                      v3(-1.45f, 0.048f, 2.50f), v3(1.45f, 0.048f, 2.50f),
                      v3( 1.45f, 0.048f, -2.50f), v3(-1.45f, 0.048f, -2.50f),
                      uv00, uv10, uv11, uv01, white_col, white_col, white_col, white_col);
    cm->under_verts = ub.count;
    cm->under_vbo = upload_vbo(&ub);
    free(ub.data);

    /* 5. Soft Ground Contact Shadow + 4 Dark Tire-Contact Ovals (shadow_vbo using TEX_GLOW) */
    VertBuf sb = {0};
    const vec4 sh_body = v4(0.01f, 0.01f, 0.02f, 0.88f);
    emit_quad_uv_cols(&sb,
                      v3(-1.38f, 0.038f, 2.55f), v3(1.38f, 0.038f, 2.55f),
                      v3( 1.38f, 0.038f, -2.55f), v3(-1.38f, 0.038f, -2.55f),
                      uv00, uv10, uv11, uv01, sh_body, sh_body, sh_body, sh_body);
    static const float wx[4] = { -0.92f, 0.92f, -0.93f, 0.93f };
    static const float wz[4] = { -1.36f, -1.36f, 1.36f, 1.36f };
    const vec4 sh_tire = v4(0.0f, 0.0f, 0.0f, 0.92f);
    for (int i = 0; i < 4; ++i) {
        emit_quad_uv_cols(&sb,
                          v3(wx[i] - 0.34f, 0.040f, wz[i] + 0.56f), v3(wx[i] + 0.34f, 0.040f, wz[i] + 0.56f),
                          v3(wx[i] + 0.34f, 0.040f, wz[i] - 0.56f), v3(wx[i] - 0.34f, 0.040f, wz[i] - 0.56f),
                          uv00, uv10, uv11, uv01, sh_tire, sh_tire, sh_tire, sh_tire);
    }
    cm->shadow_verts = sb.count;
    cm->shadow_vbo = upload_vbo(&sb);
    free(sb.data);
}

void car_lit_locs_init(CarLitLocs *locs, GLuint car_prog) {
    if (!locs) return;
    locs->uMVP        = glGetUniformLocation(car_prog, "uMVP");
    locs->uModel      = glGetUniformLocation(car_prog, "uModel");
    locs->uTintColor  = glGetUniformLocation(car_prog, "uTintColor");
    locs->uTintAmount = glGetUniformLocation(car_prog, "uTintAmount");
}

void car_glow_locs_init(CarGlowLocs *locs, GLuint neon_prog, GLuint glow_prog) {
    if (!locs) return;
    locs->n_uMVP        = glGetUniformLocation(neon_prog, "uMVP");
    locs->n_uObjOffset  = glGetUniformLocation(neon_prog, "uObjOffset");
    locs->n_uTintColor  = glGetUniformLocation(neon_prog, "uTintColor");
    locs->n_uTintAmount = glGetUniformLocation(neon_prog, "uTintAmount");

    locs->g_uMVP        = glGetUniformLocation(glow_prog, "uMVP");
    locs->g_uAlpha      = glGetUniformLocation(glow_prog, "uAlpha");
    locs->g_uObjOffset  = glGetUniformLocation(glow_prog, "uObjOffset");
    locs->g_uTintColor  = glGetUniformLocation(glow_prog, "uTintColor");
    locs->g_uTintAmount = glGetUniformLocation(glow_prog, "uTintAmount");
}

void car_mesh_init(CarMesh *cm) {
    if (!cm) return;
    memset(cm, 0, sizeof(*cm));
    build_body(cm);
    build_wheel(cm);
    build_lights_shadows_and_glow(cm);
}

void car_mesh_cleanup(CarMesh *cm) {
    if (!cm) return;
    if (cm->body_vbo)   glDeleteBuffers(1, &cm->body_vbo);
    if (cm->body_lo_vbo) glDeleteBuffers(1, &cm->body_lo_vbo);
    if (cm->wheel_vbo)  glDeleteBuffers(1, &cm->wheel_vbo);
    if (cm->neon_vbo)   glDeleteBuffers(1, &cm->neon_vbo);
    if (cm->under_vbo)  glDeleteBuffers(1, &cm->under_vbo);
    if (cm->halo_vbo)   glDeleteBuffers(1, &cm->halo_vbo);
    if (cm->cone_vbo)   glDeleteBuffers(1, &cm->cone_vbo);
    if (cm->shadow_vbo) glDeleteBuffers(1, &cm->shadow_vbo);
    memset(cm, 0, sizeof(*cm));
}

mat4 car_model_matrix(vec3 pos, float yaw, float roll, float pitch, float scale) {
    mat4 t  = m4_translate(pos.x, pos.y, pos.z);
    mat4 ry = m4_rotate_y(yaw);
    mat4 rx = m4_rotate_x(pitch);
    mat4 rz = m4_rotate_z(roll);
    mat4 s  = m4_scale(scale, scale, scale);
    return m4_mul(t, m4_mul(ry, m4_mul(rx, m4_mul(rz, s))));
}

static void bind_car_attribs(GLuint vbo) {
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, px));
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, nx));
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, u));
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, r));
}

void car_mesh_draw_lit(const CarMesh *cm, GLuint car_prog, const CarLitLocs *locs,
                       const mat4 *vp, vec3 pos, float yaw, float roll, float pitch,
                       float steer_angle, float wheel_spin,
                       vec3 body_tint, float scale, int draw_wheels, int lod) {
    (void)car_prog;
    if (!cm || !locs || !vp) return;

    mat4 car_model = car_model_matrix(pos, yaw, roll, pitch, scale);
    mat4 car_mvp   = m4_mul(*vp, car_model);

    if (locs->uModel >= 0)      glUniformMatrix4fv(locs->uModel, 1, GL_FALSE, car_model.m);
    if (locs->uMVP >= 0)        glUniformMatrix4fv(locs->uMVP, 1, GL_FALSE, car_mvp.m);
    if (locs->uTintColor >= 0)  glUniform3f(locs->uTintColor, body_tint.x, body_tint.y, body_tint.z);
    if (locs->uTintAmount >= 0) glUniform1f(locs->uTintAmount, 1.0f);

    if (lod && cm->body_lo_vbo) {
        bind_car_attribs(cm->body_lo_vbo);
        glDrawArrays(GL_TRIANGLES, 0, cm->body_lo_verts);
    } else {
        bind_car_attribs(cm->body_vbo);
        glDrawArrays(GL_TRIANGLES, 0, cm->body_verts);
    }

    if (draw_wheels) {
        if (locs->uTintAmount >= 0) glUniform1f(locs->uTintAmount, 0.0f);

        static const float wheel_pos[4][3] = {
            { -0.86f, 0.34f, -1.36f },
            {  0.86f, 0.34f, -1.36f },
            { -0.91f, 0.34f,  1.36f },
            {  0.91f, 0.34f,  1.36f }
        };

        bind_car_attribs(cm->wheel_vbo);
        for (int i = 0; i < 4; ++i) {
            float steer = (i < 2) ? steer_angle : 0.0f;
            mat4 wt = m4_translate(wheel_pos[i][0], wheel_pos[i][1], wheel_pos[i][2]);
            mat4 ws = m4_rotate_y(steer);
            mat4 wr = m4_rotate_x(wheel_spin);
            mat4 w_model = m4_mul(car_model, m4_mul(wt, m4_mul(ws, wr)));
            mat4 w_mvp   = m4_mul(*vp, w_model);

            if (locs->uModel >= 0) glUniformMatrix4fv(locs->uModel, 1, GL_FALSE, w_model.m);
            if (locs->uMVP >= 0)   glUniformMatrix4fv(locs->uMVP, 1, GL_FALSE, w_mvp.m);
            glDrawArrays(GL_TRIANGLES, 0, cm->wheel_verts);
        }
    }
}

void car_mesh_draw_shadow(const CarMesh *cm, GLuint glow_prog, const CarGlowLocs *locs,
                          const mat4 *vp, vec3 pos, float yaw, float scale, float alpha) {
    (void)glow_prog;
    if (!cm || !locs || !vp || alpha <= 0.0f) return;

    mat4 smodel = car_model_matrix(v3(pos.x, 0.0f, pos.z), yaw, 0.0f, 0.0f, scale);
    mat4 smvp   = m4_mul(*vp, smodel);

    if (locs->g_uMVP >= 0)        glUniformMatrix4fv(locs->g_uMVP, 1, GL_FALSE, smvp.m);
    if (locs->g_uObjOffset >= 0)  glUniform3f(locs->g_uObjOffset, pos.x, 0.0f, pos.z);
    if (locs->g_uTintAmount >= 0) glUniform1f(locs->g_uTintAmount, 0.0f);
    if (locs->g_uAlpha >= 0)      glUniform1f(locs->g_uAlpha, alpha);

    glBindBuffer(GL_ARRAY_BUFFER, cm->shadow_vbo);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, px));
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, u));
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, r));
    glDrawArrays(GL_TRIANGLES, 0, cm->shadow_verts);
}

static void bind_glow_attribs(GLuint vbo) {
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, px));
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, u));
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, r));
}

void car_mesh_draw_glow(const CarMesh *cm, GLuint neon_prog, GLuint glow_prog,
                        const CarGlowLocs *locs, const mat4 *vp,
                        vec3 pos, float yaw, float roll, float pitch,
                        int braking, vec3 underglow_col, float under_alpha,
                        float halo_alpha, float cone_alpha,
                        float time_sec, float scale) {
    (void)time_sec;
    if (!cm || !locs || !vp) return;

    mat4 car_model = car_model_matrix(pos, yaw, roll, pitch, scale);
    mat4 car_mvp   = m4_mul(*vp, car_model);

    /* 1. Opaque emissive headlights & taillights (NEON program) */
    glUseProgram(neon_prog);
    if (locs->n_uMVP >= 0)       glUniformMatrix4fv(locs->n_uMVP, 1, GL_FALSE, car_mvp.m);
    if (locs->n_uObjOffset >= 0) glUniform3f(locs->n_uObjOffset, pos.x, pos.y, pos.z);

    glBindBuffer(GL_ARRAY_BUFFER, cm->neon_vbo);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, px));
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, r));

    if (locs->n_uTintAmount >= 0) glUniform1f(locs->n_uTintAmount, 0.0f);
    glDrawArrays(GL_TRIANGLES, NEON_HEAD_START, NEON_HEAD_COUNT);

    if (locs->n_uTintColor >= 0) {
        if (braking) glUniform3f(locs->n_uTintColor, 1.50f, 0.16f, 0.10f);
        else         glUniform3f(locs->n_uTintColor, 0.85f, 0.06f, 0.08f);
    }
    if (locs->n_uTintAmount >= 0) glUniform1f(locs->n_uTintAmount, 1.0f);
    glDrawArrays(GL_TRIANGLES, NEON_TAIL_START, NEON_TAIL_COUNT);

    /* 2. Additive Optical Bloom Halos, Headlight Cones & Subtle Underglow (GLOW program) */
    glUseProgram(glow_prog);
    if (locs->g_uMVP >= 0)       glUniformMatrix4fv(locs->g_uMVP, 1, GL_FALSE, car_mvp.m);
    if (locs->g_uObjOffset >= 0) glUniform3f(locs->g_uObjOffset, pos.x, pos.y, pos.z);

    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);

    /* Headlight & taillight optical halos: additive, and they feed the bloom mask */
    if (halo_alpha > 0.001f) {
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ONE, GL_ONE);
        bind_glow_attribs(cm->halo_vbo);
        if (locs->g_uTintAmount >= 0) glUniform1f(locs->g_uTintAmount, 0.0f);
        if (locs->g_uAlpha >= 0)      glUniform1f(locs->g_uAlpha, 0.55f * halo_alpha);
        glDrawArrays(GL_TRIANGLES, 0, 12);

        if (locs->g_uTintColor >= 0) {
            if (braking) glUniform3f(locs->g_uTintColor, 1.25f, 0.14f, 0.10f);
            else         glUniform3f(locs->g_uTintColor, 0.80f, 0.06f, 0.08f);
        }
        if (locs->g_uTintAmount >= 0) glUniform1f(locs->g_uTintAmount, 1.0f);
        if (locs->g_uAlpha >= 0)      glUniform1f(locs->g_uAlpha, (braking ? 0.85f : 0.48f) * halo_alpha);
        glDrawArrays(GL_TRIANGLES, 12, 12);
    }

    /* Ground light (cones, underglow): additive colour, bloom mask untouched */
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ZERO, GL_ONE);
    if (cone_alpha > 0.001f) {
        bind_glow_attribs(cm->cone_vbo);
        if (locs->g_uTintAmount >= 0) glUniform1f(locs->g_uTintAmount, 0.0f);
        if (locs->g_uAlpha >= 0)      glUniform1f(locs->g_uAlpha, cone_alpha);
        glDrawArrays(GL_TRIANGLES, 0, cm->cone_verts);
    }

    if (under_alpha > 0.01f) {
        bind_glow_attribs(cm->under_vbo);
        if (locs->g_uTintColor >= 0)  glUniform3f(locs->g_uTintColor, underglow_col.x, underglow_col.y, underglow_col.z);
        if (locs->g_uTintAmount >= 0) glUniform1f(locs->g_uTintAmount, 1.0f);
        if (locs->g_uAlpha >= 0)      glUniform1f(locs->g_uAlpha, under_alpha);
        glDrawArrays(GL_TRIANGLES, 0, cm->under_verts);
    }

    glDepthMask(GL_TRUE);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_BLEND);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}
