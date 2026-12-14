/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Native 1080p OpenGL ES 2.0 3D Interactive IPMSM Electric Drive,
 *                 3-Phase SiC MOSFET Inverter & HIL Dynamometer Digital Twin Studio
 *
 * Target Hardware: AMD Kria KV260 (Arm Mali-400 MP2, OpenGL ES 2.0 / GLSL ES 1.00).
 * Strict Runtime Rules:
 *   - Pure GLES 2.0 (no VAOs, GL_UNSIGNED_SHORT index buffers only, mediump FS).
 *   - All procedural CAD meshes pre-baked once in dash_3d_twin_create() (0 per-frame malloc/free).
 *   - Leaves OpenGL state clean on exit for 2D DashGfx overlay rendering.
 */

#include "dash_3d_twin.h"

#include <GLES2/gl2.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TWIN_PI     3.14159265358979323846f
#define TWIN_TWO_PI 6.28318530717958647692f
#define TWIN_HALF_PI 1.57079632679489661923f

/* Key world-space X coordinates along the horizontal shaft centerline (y = 0, z = 0) */
#define TWIN_FLOOR_Y       (-0.82f)
#define TWIN_INV_X         (-1.25f)
#define TWIN_ENC_X         (-0.62f)
#define TWIN_VEC_X         (-0.38f)
#define TWIN_MOTOR_X0      (-0.35f)
#define TWIN_MOTOR_X1      ( 0.65f)
#define TWIN_MOTOR_CX      ( 0.15f)
#define TWIN_TORQUE_X      ( 1.05f)
#define TWIN_DYNO_X        ( 1.35f)

/* ============================================================================
 * Basic 3D Math & Column-Major Matrix Helpers
 * ============================================================================ */
typedef struct {
    float x, y, z;
} V3;

static V3 v3(float x, float y, float z) {
    V3 r;
    r.x = x; r.y = y; r.z = z;
    return r;
}

static V3 v3_add(V3 a, V3 b) {
    return v3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static V3 v3_sub(V3 a, V3 b) {
    return v3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static V3 v3_scale(V3 a, float s) {
    return v3(a.x * s, a.y * s, a.z * s);
}

static V3 v3_lerp(V3 a, V3 b, float t) {
    return v3(a.x + (b.x - a.x) * t,
              a.y + (b.y - a.y) * t,
              a.z + (b.z - a.z) * t);
}

static float v3_dot(V3 a, V3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static V3 v3_cross(V3 a, V3 b) {
    return v3(a.y * b.z - a.z * b.y,
              a.z * b.x - a.x * b.z,
              a.x * b.y - a.y * b.x);
}

static float v3_len(V3 a) {
    return sqrtf(v3_dot(a, a));
}

static V3 v3_norm(V3 a) {
    float l = v3_len(a);
    if (l < 1e-7f) return v3(0.0f, 1.0f, 0.0f);
    return v3_scale(a, 1.0f / l);
}

static V3 v3_hex(uint32_t rgb) {
    return v3((float)((rgb >> 16) & 0xFFu) / 255.0f,
              (float)((rgb >>  8) & 0xFFu) / 255.0f,
              (float)( rgb        & 0xFFu) / 255.0f);
}

static float clampf_tw(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void mat4_identity(float m[16]) {
    memset(m, 0, 16u * sizeof(float));
    m[0] = 1.0f; m[5] = 1.0f; m[10] = 1.0f; m[15] = 1.0f;
}

static void mat4_mul(float out[16], const float a[16], const float b[16]) {
    float tmp[16];
    int c, r;
    for (c = 0; c < 4; ++c) {
        for (r = 0; r < 4; ++r) {
            tmp[c * 4 + r] = a[0 * 4 + r] * b[c * 4 + 0]
                           + a[1 * 4 + r] * b[c * 4 + 1]
                           + a[2 * 4 + r] * b[c * 4 + 2]
                           + a[3 * 4 + r] * b[c * 4 + 3];
        }
    }
    memcpy(out, tmp, sizeof(tmp));
}

static void mat4_translate(float m[16], float tx, float ty, float tz) {
    mat4_identity(m);
    m[12] = tx;
    m[13] = ty;
    m[14] = tz;
}

static void mat4_scale(float m[16], float sx, float sy, float sz) {
    mat4_identity(m);
    m[0]  = sx;
    m[5]  = sy;
    m[10] = sz;
}

static void mat4_rot_x(float m[16], float rad) {
    float c = cosf(rad);
    float s = sinf(rad);
    mat4_identity(m);
    m[5]  =  c;
    m[6]  =  s;
    m[9]  = -s;
    m[10] =  c;
}

static void mat4_perspective(float m[16], float fovy_rad, float aspect, float zn, float zf) {
    float f = 1.0f / tanf(0.5f * fovy_rad);
    memset(m, 0, 16u * sizeof(float));
    m[0]  = f / (aspect > 0.1f ? aspect : 0.1f);
    m[5]  = f;
    m[10] = (zf + zn) / (zn - zf);
    m[11] = -1.0f;
    m[14] = (2.0f * zf * zn) / (zn - zf);
}

static void mat4_look_at(float m[16], V3 eye, V3 center, V3 up_hint) {
    V3 fwd = v3_norm(v3_sub(center, eye));
    V3 s   = v3_norm(v3_cross(fwd, up_hint));
    V3 u   = v3_cross(s, fwd);

    mat4_identity(m);
    m[0] =  s.x;   m[4] =  s.y;   m[8]  =  s.z;   m[12] = -v3_dot(s, eye);
    m[1] =  u.x;   m[5] =  u.y;   m[9]  =  u.z;   m[13] = -v3_dot(u, eye);
    m[2] = -fwd.x; m[6] = -fwd.y; m[10] = -fwd.z; m[14] =  v3_dot(fwd, eye);
}

/* Inverse-transpose upper 3x3 normal matrix (handles arbitrary rotation + non-uniform scale) */
static void mat3_normal_from_mat4(float nrm[9], const float m[16]) {
    float a00 = m[0], a01 = m[4], a02 = m[8];
    float a10 = m[1], a11 = m[5], a12 = m[9];
    float a20 = m[2], a21 = m[6], a22 = m[10];

    float c00 =  (a11 * a22 - a12 * a21);
    float c01 = -(a10 * a22 - a12 * a20);
    float c02 =  (a10 * a21 - a11 * a20);

    float c10 = -(a01 * a22 - a02 * a21);
    float c11 =  (a00 * a22 - a02 * a20);
    float c12 = -(a00 * a21 - a01 * a20);

    float c20 =  (a01 * a12 - a02 * a11);
    float c21 = -(a00 * a12 - a02 * a10);
    float c22 =  (a00 * a11 - a01 * a10);

    float det = a00 * c00 + a01 * c01 + a02 * c02;
    float inv = (fabsf(det) > 1e-8f) ? (1.0f / det) : 1.0f;

    /* Column-major (inverse)^T == column-major cofactor / det */
    nrm[0] = c00 * inv; nrm[3] = c01 * inv; nrm[6] = c02 * inv;
    nrm[1] = c10 * inv; nrm[4] = c11 * inv; nrm[7] = c12 * inv;
    nrm[2] = c20 * inv; nrm[5] = c21 * inv; nrm[8] = c22 * inv;
}

/* Orient unit +Z axis along dir_unit around origin */
static void mat4_orient_z(float m[16], V3 origin, V3 dir_unit, float scale_xy, float scale_z) {
    V3 z_ax = v3_norm(dir_unit);
    V3 up   = (fabsf(z_ax.y) < 0.92f) ? v3(0.0f, 1.0f, 0.0f) : v3(1.0f, 0.0f, 0.0f);
    V3 x_ax = v3_norm(v3_cross(up, z_ax));
    V3 y_ax = v3_cross(z_ax, x_ax);

    mat4_identity(m);
    m[0]  = x_ax.x * scale_xy; m[1]  = x_ax.y * scale_xy; m[2]  = x_ax.z * scale_xy;
    m[4]  = y_ax.x * scale_xy; m[5]  = y_ax.y * scale_xy; m[6]  = y_ax.z * scale_xy;
    m[8]  = z_ax.x * scale_z;  m[9]  = z_ax.y * scale_z;  m[10] = z_ax.z * scale_z;
    m[12] = origin.x;          m[13] = origin.y;          m[14] = origin.z;
}

/* Cylindrical helper around +X shaft axis:
 * phi = 0   -> (y = 0,  z = +r) Front horizontal (+Z)
 * phi = 90  -> (y = +r, z =  0) Top vertical (+Y)
 * phi in [0..90 deg] is the open front-upper engineering cutaway quadrant! */
static V3 cyl_x(float x, float r, float phi_rad) {
    return v3(x, r * sinf(phi_rad), r * cosf(phi_rad));
}

/* ============================================================================
 * GLSL ES 1.00 Shaders (Mali-400 MP2 Optimized: highp VS, mediump FP16 FS)
 * ============================================================================ */

/* 1. Studio Radial Backdrop Quad Shader (#05080F outer -> #0E1A2B spotlight center) */
static const char *TWIN_BG_VS =
    "precision highp float;\n"
    "attribute vec2 aPos2;\n"
    "varying vec2 vNDC;\n"
    "void main() {\n"
    "    vNDC = aPos2;\n"
    "    gl_Position = vec4(aPos2, 0.999, 1.0);\n"
    "}\n";

static const char *TWIN_BG_FS =
    "precision mediump float;\n"
    "varying vec2 vNDC;\n"
    "void main() {\n"
    "    vec2 p = vec2(vNDC.x * 0.92, (vNDC.y - 0.06) * 1.05);\n"
    "    float r2 = dot(p, p);\n"
    "    float spot = 1.0 / (1.0 + r2 * 1.05);\n"
    "    float dy = vNDC.y + 0.36;\n"
    "    float floorGlow = (0.20 / (1.0 + dy * dy * 6.5)) * spot;\n"
    "    vec3 cOuter  = vec3(0.0353, 0.0392, 0.0549);\n" /* #090A0E neutral carbon-obsidian */
    "    vec3 cCenter = vec3(0.0863, 0.0980, 0.1294);\n" /* #161921 soft studio titanium spotlight */
    "    vec3 cRim    = vec3(0.055,  0.070,  0.105);\n"
    "    vec3 col = mix(cOuter, cCenter, spot * spot) + cRim * floorGlow;\n"
    "    gl_FragColor = vec4(col, 1.0);\n"
    "}\n";

/* 2. PBR-Inspired Studio Metallic & Emissive CAD Shader
 *    Evaluates 3-point metallic Blinn-Phong + Fresnel on Mali-400's highp FP32 GP
 *    across fine 54-segment CAD vertices so the 2 FP16 PPs run at full 1080p 30 fps! */
static const char *TWIN_PBR_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "attribute vec3 aNrm;\n"
    "attribute vec3 aCol;\n"
    "attribute float aSpec;\n"
    "uniform mat4 uMVP;\n"
    "uniform mat4 uModel;\n"
    "uniform mat3 uNormalMat;\n"
    "uniform vec3 uCamPos;\n"
    "uniform vec3 uTint;\n"
    "varying vec3 vLit;\n"
    "void main() {\n"
    "    vec4 wp = uModel * vec4(aPos, 1.0);\n"
    "    vec3 N = normalize(uNormalMat * aNrm);\n"
    "    vec3 V = normalize(uCamPos - wp.xyz);\n"
    "    if (dot(N, V) < -0.15) { N = -N; }\n"
    "    vec3 base = aCol * uTint;\n"
    "    float metal = clamp((aSpec - 0.45) * 1.8, 0.0, 0.82);\n"
    "    vec3 diffAlb = base * (1.0 - 0.58 * metal);\n"
    "    vec3 specTint = mix(vec3(1.0), base * 1.38 + vec3(0.12), metal);\n"
    "    vec3 L1 = vec3(-0.468, 0.752, 0.464);\n"
    "    vec3 L2 = vec3( 0.684, 0.398,-0.611);\n"
    "    vec3 L3 = vec3( 0.420,-0.220, 0.880);\n"
    "    float ndl1 = max(dot(N, L1), 0.0);\n"
    "    float ndl2 = max(dot(N, L2), 0.0);\n"
    "    float ndl3 = max(dot(N, L3), 0.0);\n"
    "    vec3 amb = mix(vec3(0.085, 0.095, 0.125), vec3(0.235, 0.250, 0.295), clamp(N.y * 0.5 + 0.5, 0.0, 1.0));\n"
    "    vec3 diff = diffAlb * (amb + vec3(1.12, 1.14, 1.20) * ndl1\n"
    "                               + vec3(0.86, 0.58, 0.30) * ndl2\n"
    "                               + vec3(0.22, 0.40, 0.56) * ndl3);\n"
    "    vec3 H1 = normalize(L1 + V);\n"
    "    vec3 H2 = normalize(L2 + V);\n"
    "    float nh1 = max(dot(N, H1), 0.0);\n"
    "    float nh2 = max(dot(N, H2), 0.0);\n"
    "    float s1_2 = nh1 * nh1; float s1_4 = s1_2 * s1_2; float s1_16 = s1_4 * s1_4; float s1_64 = s1_16 * s1_16;\n"
    "    float s2_2 = nh2 * nh2; float s2_4 = s2_2 * s2_2; float s2_16 = s2_4 * s2_4;\n"
    "    float sp1 = mix(s1_16 * 0.35, s1_64 * 1.25 + s1_16 * 0.28, aSpec) * aSpec;\n"
    "    float sp2 = s2_16 * 0.48 * aSpec;\n"
    "    vec3 spec = specTint * (vec3(1.18, 1.22, 1.28) * sp1 + vec3(1.02, 0.72, 0.38) * sp2);\n"
    "    float omv = 1.0 - max(dot(N, V), 0.0);\n"
    "    float fres = omv * omv * omv;\n"
    "    vec3 fresCol = mix(vec3(0.24, 0.62, 0.90), vec3(0.96, 0.68, 0.36), clamp(N.x * 0.5 + 0.5, 0.0, 1.0));\n"
    "    vLit = diff + spec + fresCol * (fres * (0.16 + 0.56 * aSpec));\n"
    "    gl_Position = uMVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *TWIN_PBR_FS =
    "precision mediump float;\n"
    "uniform vec3 uEmissive;\n"
    "uniform float uAlpha;\n"
    "varying vec3 vLit;\n"
    "void main() {\n"
    "    vec3 col = vLit + uEmissive;\n"
    "    col = col / (vec3(1.0) + col * 0.14);\n"
    "    gl_FragColor = vec4(col, uAlpha);\n"
    "}\n";

/* 3. Translucent Studio CAD Grid, Azimuth Dial & Velocity Plasma Ring Shader */
static const char *TWIN_FX_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "attribute vec4 aCol4;\n"
    "uniform mat4 uMVP;\n"
    "varying vec4 vCol4;\n"
    "void main() {\n"
    "    vCol4 = aCol4;\n"
    "    gl_Position = uMVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *TWIN_FX_FS =
    "precision mediump float;\n"
    "uniform vec4 uFxScale;\n"
    "varying vec4 vCol4;\n"
    "void main() {\n"
    "    gl_FragColor = vCol4 * uFxScale;\n"
    "}\n";

/* ============================================================================
 * Vertex Formats & Pre-Baked Static GPU Mesh Containers
 * ============================================================================ */
typedef struct {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b;
    float spec;
} TwinVert;

typedef struct {
    float px, py, pz;
    float r, g, b, a;
} TwinFxVert;

typedef struct {
    GLuint  vbo;
    GLuint  ibo;
    GLsizei index_count;
} TwinGpuMesh;

typedef struct {
    TwinVert *v;
    uint16_t *idx;
    int       v_cnt;
    int       v_cap;
    int       i_cnt;
    int       i_cap;
} MeshBuild;

typedef struct {
    TwinFxVert *v;
    uint16_t   *idx;
    int         v_cnt;
    int         v_cap;
    int         i_cnt;
    int         i_cap;
} FxBuild;

struct Dash3dTwin {
    /* GLSL Programs */
    GLuint prog_bg;
    GLuint prog_pbr;
    GLuint prog_fx;

    /* PBR Uniform Locations */
    GLint u_mvp;
    GLint u_model;
    GLint u_normal_mat;
    GLint u_cam_pos;
    GLint u_tint;
    GLint u_emissive;
    GLint u_alpha;

    /* FX Uniform Locations */
    GLint u_fx_mvp;
    GLint u_fx_scale;

    /* Backdrop Quad VBO */
    GLuint bg_vbo;

    /* Assembly A: Studio Floor Grid & HIL Dyno Bedplate */
    TwinGpuMesh mesh_floor_grid;
    TwinGpuMesh mesh_bench_static;

    /* Assembly B: 270-deg Cutaway IPMSM Stator + Coolant + 3-Phase Hairpins */
    TwinGpuMesh mesh_stator_housing;
    TwinGpuMesh mesh_coolant;
    TwinGpuMesh mesh_stator_core;
    TwinGpuMesh mesh_wind_phase[3]; /* 0 = Phase U, 1 = Phase V, 2 = Phase W */

    /* Assembly C: Spinning 8-Pole Cutaway Rotor + 16 V-Magnets + Encoder + Plasma */
    TwinGpuMesh mesh_rotor_shaft;
    TwinGpuMesh mesh_rotor_core;
    TwinGpuMesh mesh_rotor_magnets;
    TwinGpuMesh mesh_encoder_disc;
    TwinGpuMesh mesh_plasma_ring;

    /* Assembly D: 3D Electromagnetic Space Vectors (unit shaft + proportional cone + dial) */
    TwinGpuMesh mesh_arrow_shaft;
    TwinGpuMesh mesh_arrow_head;
    TwinGpuMesh mesh_arrow_hub;
    TwinGpuMesh mesh_dq_dial;

    /* Assembly E: 3-Phase SiC MOSFET Inverter Power Stage + Busbars + Energy Nodes */
    TwinGpuMesh mesh_inv_base;
    TwinGpuMesh mesh_inv_mod[3];
    TwinGpuMesh mesh_inv_led[3];
    TwinGpuMesh mesh_busbars;
    TwinGpuMesh mesh_pulse_node;

    /* Live Smoothed Animation & Act-Aware Camera State */
    float vis_theta_m;
    float energy_phase;
    int   cam_initialized;
    V3    cam_target;
    float cam_yaw;
    float cam_pitch;
    float cam_dist;
};

/* ============================================================================
 * Shader Compilation & GPU Upload Helpers
 * ============================================================================ */
static GLuint twin_compile_shader(GLenum type, const char *src, const char *tag) {
    GLuint sh = glCreateShader(type);
    GLint ok = GL_FALSE;
    if (!sh) return 0u;
    glShaderSource(sh, 1, &src, NULL);
    glCompileShader(sh);
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        char log_buf[512];
        glGetShaderInfoLog(sh, (GLsizei)sizeof(log_buf), NULL, log_buf);
        fprintf(stderr, "[dash_3d_twin] shader compile error (%s): %s\n", tag, log_buf);
        glDeleteShader(sh);
        return 0u;
    }
    return sh;
}

static GLuint twin_link_program(const char *vs_src, const char *fs_src,
                                int n_attrs, const char * const *attr_names,
                                const char *tag) {
    GLuint vs = twin_compile_shader(GL_VERTEX_SHADER, vs_src, tag);
    GLuint fs;
    GLuint prog;
    GLint ok = GL_FALSE;
    int i;

    if (!vs) return 0u;
    fs = twin_compile_shader(GL_FRAGMENT_SHADER, fs_src, tag);
    if (!fs) {
        glDeleteShader(vs);
        return 0u;
    }
    prog = glCreateProgram();
    if (!prog) {
        glDeleteShader(vs);
        glDeleteShader(fs);
        return 0u;
    }
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    for (i = 0; i < n_attrs; ++i) {
        glBindAttribLocation(prog, (GLuint)i, attr_names[i]);
    }
    glLinkProgram(prog);
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    glDeleteShader(vs);
    glDeleteShader(fs);
    if (ok != GL_TRUE) {
        char log_buf[512];
        glGetProgramInfoLog(prog, (GLsizei)sizeof(log_buf), NULL, log_buf);
        fprintf(stderr, "[dash_3d_twin] program link error (%s): %s\n", tag, log_buf);
        glDeleteProgram(prog);
        return 0u;
    }
    return prog;
}

static void mb_init(MeshBuild *mb) {
    memset(mb, 0, sizeof(*mb));
}

static void mb_free(MeshBuild *mb) {
    free(mb->v);
    free(mb->idx);
    memset(mb, 0, sizeof(*mb));
}

static int mb_reserve(MeshBuild *mb, int add_v, int add_i) {
    if (mb->v_cnt + add_v > 65500) return 0; /* Enforce GL_UNSIGNED_SHORT ceiling */
    if (mb->v_cnt + add_v > mb->v_cap) {
        int nc = mb->v_cap ? mb->v_cap * 2 : 1024;
        TwinVert *nv;
        while (nc < mb->v_cnt + add_v) nc *= 2;
        if (nc > 65520) nc = 65520;
        nv = (TwinVert *)realloc(mb->v, (size_t)nc * sizeof(TwinVert));
        if (!nv) return 0;
        mb->v = nv;
        mb->v_cap = nc;
    }
    if (mb->i_cnt + add_i > mb->i_cap) {
        int nc = mb->i_cap ? mb->i_cap * 2 : 2048;
        uint16_t *ni;
        while (nc < mb->i_cnt + add_i) nc *= 2;
        ni = (uint16_t *)realloc(mb->idx, (size_t)nc * sizeof(uint16_t));
        if (!ni) return 0;
        mb->idx = ni;
        mb->i_cap = nc;
    }
    return 1;
}

static uint16_t mb_push_v(MeshBuild *mb, V3 p, V3 n, V3 col, float spec) {
    TwinVert *tv = &mb->v[mb->v_cnt];
    tv->px = p.x;   tv->py = p.y;   tv->pz = p.z;
    tv->nx = n.x;   tv->ny = n.y;   tv->nz = n.z;
    tv->r  = col.x; tv->g  = col.y; tv->b  = col.z;
    tv->spec = spec;
    return (uint16_t)(mb->v_cnt++);
}

static void mb_push_tri_idx(MeshBuild *mb, uint16_t a, uint16_t b, uint16_t c) {
    mb->idx[mb->i_cnt++] = a;
    mb->idx[mb->i_cnt++] = b;
    mb->idx[mb->i_cnt++] = c;
}

static void mb_push_quad_idx(MeshBuild *mb, uint16_t a, uint16_t b, uint16_t c, uint16_t d) {
    mb_push_tri_idx(mb, a, b, c);
    mb_push_tri_idx(mb, a, c, d);
}

static void mb_add_quad_flat(MeshBuild *mb, V3 p0, V3 p1, V3 p2, V3 p3, V3 col, float spec) {
    V3 n;
    uint16_t i0, i1, i2, i3;
    if (!mb_reserve(mb, 4, 6)) return;
    n = v3_norm(v3_cross(v3_sub(p1, p0), v3_sub(p2, p0)));
    i0 = mb_push_v(mb, p0, n, col, spec);
    i1 = mb_push_v(mb, p1, n, col, spec);
    i2 = mb_push_v(mb, p2, n, col, spec);
    i3 = mb_push_v(mb, p3, n, col, spec);
    mb_push_quad_idx(mb, i0, i1, i2, i3);
}

static void mb_upload(MeshBuild *mb, TwinGpuMesh *out) {
    memset(out, 0, sizeof(*out));
    if (mb->v_cnt <= 0 || mb->i_cnt <= 0) {
        mb_free(mb);
        return;
    }
    glGenBuffers(1, &out->vbo);
    glGenBuffers(1, &out->ibo);
    if (out->vbo && out->ibo) {
        glBindBuffer(GL_ARRAY_BUFFER, out->vbo);
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)mb->v_cnt * sizeof(TwinVert)),
                     mb->v, GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, out->ibo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)((size_t)mb->i_cnt * sizeof(uint16_t)),
                     mb->idx, GL_STATIC_DRAW);
        out->index_count = (GLsizei)mb->i_cnt;
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    mb_free(mb);
}

static void gpu_mesh_destroy(TwinGpuMesh *m) {
    if (m->vbo) glDeleteBuffers(1, &m->vbo);
    if (m->ibo) glDeleteBuffers(1, &m->ibo);
    memset(m, 0, sizeof(*m));
}

/* FX Builder Helpers */
static void fxb_init(FxBuild *fb) {
    memset(fb, 0, sizeof(*fb));
}

static int fxb_reserve(FxBuild *fb, int add_v, int add_i) {
    if (fb->v_cnt + add_v > 65500) return 0;
    if (fb->v_cnt + add_v > fb->v_cap) {
        int nc = fb->v_cap ? fb->v_cap * 2 : 1024;
        TwinFxVert *nv;
        while (nc < fb->v_cnt + add_v) nc *= 2;
        if (nc > 65520) nc = 65520;
        nv = (TwinFxVert *)realloc(fb->v, (size_t)nc * sizeof(TwinFxVert));
        if (!nv) return 0;
        fb->v = nv;
        fb->v_cap = nc;
    }
    if (fb->i_cnt + add_i > fb->i_cap) {
        int nc = fb->i_cap ? fb->i_cap * 2 : 2048;
        uint16_t *ni;
        while (nc < fb->i_cnt + add_i) nc *= 2;
        ni = (uint16_t *)realloc(fb->idx, (size_t)nc * sizeof(uint16_t));
        if (!ni) return 0;
        fb->idx = ni;
        fb->i_cap = nc;
    }
    return 1;
}

static uint16_t fxb_push_v(FxBuild *fb, V3 p, V3 col, float a) {
    TwinFxVert *tv = &fb->v[fb->v_cnt];
    tv->px = p.x; tv->py = p.y; tv->pz = p.z;
    tv->r  = col.x; tv->g = col.y; tv->b = col.z; tv->a = a;
    return (uint16_t)(fb->v_cnt++);
}

static void fxb_upload(FxBuild *fb, TwinGpuMesh *out) {
    memset(out, 0, sizeof(*out));
    if (fb->v_cnt > 0 && fb->i_cnt > 0) {
        glGenBuffers(1, &out->vbo);
        glGenBuffers(1, &out->ibo);
        if (out->vbo && out->ibo) {
            glBindBuffer(GL_ARRAY_BUFFER, out->vbo);
            glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)fb->v_cnt * sizeof(TwinFxVert)),
                         fb->v, GL_STATIC_DRAW);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, out->ibo);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)((size_t)fb->i_cnt * sizeof(uint16_t)),
                         fb->idx, GL_STATIC_DRAW);
            out->index_count = (GLsizei)fb->i_cnt;
        }
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    }
    free(fb->v);
    free(fb->idx);
    memset(fb, 0, sizeof(*fb));
}

/* ============================================================================
 * High-Precision Procedural CAD Geometry Primitives
 * ============================================================================ */

/* CNC Top-Beveled Rectangular Solid (catches studio specular highlights on machined edges) */
static void mb_add_box_beveled(MeshBuild *mb, float cx, float cy, float cz,
                               float hx, float hy, float hz, float bev,
                               V3 col, float spec) {
    float b = fminf(bev, fminf(hx, fminf(hy, hz)) * 0.45f);
    float x0 = cx - hx, x1 = cx + hx;
    float y0 = cy - hy, y1 = cy + hy;
    float z0 = cz - hz, z1 = cz + hz;
    float xi0 = x0 + b, xi1 = x1 - b;
    float yi1 = y1 - b;
    float zi0 = z0 + b, zi1 = z1 - b;

    /* Top machined face */
    mb_add_quad_flat(mb, v3(xi0, y1, zi1), v3(xi1, y1, zi1), v3(xi1, y1, zi0), v3(xi0, y1, zi0), col, spec);
    /* Bottom face */
    mb_add_quad_flat(mb, v3(x0, y0, z0), v3(x1, y0, z0), v3(x1, y0, z1), v3(x0, y0, z1), col, spec);

    /* 4 main vertical walls */
    mb_add_quad_flat(mb, v3(x0, y0, z1), v3(x1, y0, z1), v3(x1, yi1, z1), v3(x0, yi1, z1), col, spec); /* +Z */
    mb_add_quad_flat(mb, v3(x1, y0, z0), v3(x0, y0, z0), v3(x0, yi1, z0), v3(x1, yi1, z0), col, spec); /* -Z */
    mb_add_quad_flat(mb, v3(x1, y0, z1), v3(x1, y0, z0), v3(x1, yi1, z0), v3(x1, yi1, z1), col, spec); /* +X */
    mb_add_quad_flat(mb, v3(x0, y0, z0), v3(x0, y0, z1), v3(x0, yi1, z1), v3(x0, yi1, z0), col, spec); /* -X */

    /* 4 top 45-degree CNC bevel strips */
    if (b > 1e-4f) {
        V3 bcol = v3_scale(col, 1.12f);
        float bspec = fminf(spec + 0.10f, 0.98f);
        mb_add_quad_flat(mb, v3(x0, yi1, z1),  v3(x1, yi1, z1),  v3(xi1, y1, zi1), v3(xi0, y1, zi1), bcol, bspec);
        mb_add_quad_flat(mb, v3(x1, yi1, z0),  v3(x0, yi1, z0),  v3(xi0, y1, zi0), v3(xi1, y1, zi0), bcol, bspec);
        mb_add_quad_flat(mb, v3(x1, yi1, z1),  v3(x1, yi1, z0),  v3(xi1, y1, zi0), v3(xi1, y1, zi1), bcol, bspec);
        mb_add_quad_flat(mb, v3(x0, yi1, z0),  v3(x0, yi1, z1),  v3(xi0, y1, zi1), v3(xi0, y1, zi0), bcol, bspec);
    }
}

/* Oriented 3D Rectangular Bar between p0 and p1 (for V-magnets, cooling fins, teeth, brackets) */
static void mb_add_bar_oriented(MeshBuild *mb, V3 p0, V3 p1, V3 up_hint,
                                float hw, float hh, V3 col, float spec) {
    V3 dir = v3_sub(p1, p0);
    float len = v3_len(dir);
    V3 fwd, side, up;
    V3 c[8];
    if (len < 1e-6f) return;
    fwd  = v3_scale(dir, 1.0f / len);
    side = v3_norm(v3_cross(fwd, up_hint));
    up   = v3_norm(v3_cross(side, fwd));
    side = v3_scale(side, hw);
    up   = v3_scale(up, hh);

    c[0] = v3_add(p0, v3_add(v3_scale(side, -1.0f), v3_scale(up, -1.0f)));
    c[1] = v3_add(p0, v3_add(side,                  v3_scale(up, -1.0f)));
    c[2] = v3_add(p0, v3_add(side,                  up));
    c[3] = v3_add(p0, v3_add(v3_scale(side, -1.0f), up));

    c[4] = v3_add(p1, v3_add(v3_scale(side, -1.0f), v3_scale(up, -1.0f)));
    c[5] = v3_add(p1, v3_add(side,                  v3_scale(up, -1.0f)));
    c[6] = v3_add(p1, v3_add(side,                  up));
    c[7] = v3_add(p1, v3_add(v3_scale(side, -1.0f), up));

    mb_add_quad_flat(mb, c[1], c[0], c[3], c[2], col, spec); /* Start cap */
    mb_add_quad_flat(mb, c[4], c[5], c[6], c[7], col, spec); /* End cap */
    mb_add_quad_flat(mb, c[3], c[7], c[6], c[2], v3_scale(col, 1.08f), spec); /* +up */
    mb_add_quad_flat(mb, c[0], c[1], c[5], c[4], col, spec); /* -up */
    mb_add_quad_flat(mb, c[1], c[2], c[6], c[5], col, spec); /* +side */
    mb_add_quad_flat(mb, c[0], c[4], c[7], c[3], col, spec); /* -side */
}

/* Smooth Cylindrical Annular Sector around X-axis:
 * Spans x in [x0, x1], r in [r_in, r_out], phi in [phi0, phi1].
 * Circumferential normals are smoothly interpolated across `segs` segments;
 * axial end faces (-X, +X) and cutaway cross-section caps (phi0, phi1) have crisp machined normals! */
static void mb_add_hollow_cyl_arc_x(MeshBuild *mb,
                                    float x0, float x1,
                                    float r_in, float r_out,
                                    float phi0, float phi1,
                                    int segs, int close_cutaway_caps,
                                    V3 col_outer, V3 col_inner, V3 col_face, V3 col_cut,
                                    float spec) {
    int i;
    float dphi;
    if (segs < 3 || r_out <= r_in || x1 <= x0) return;
    dphi = (phi1 - phi0) / (float)segs;

    /* 1. Smooth outer cylindrical surface (normal = (0, sin(phi), cos(phi))) */
    if (mb_reserve(mb, (segs + 1) * 2, segs * 6)) {
        uint16_t base = (uint16_t)mb->v_cnt;
        for (i = 0; i <= segs; ++i) {
            float phi = phi0 + (float)i * dphi;
            V3 n = v3(0.0f, sinf(phi), cosf(phi));
            mb_push_v(mb, cyl_x(x0, r_out, phi), n, col_outer, spec);
            mb_push_v(mb, cyl_x(x1, r_out, phi), n, col_outer, spec);
        }
        for (i = 0; i < segs; ++i) {
            uint16_t a = (uint16_t)(base + i * 2);
            uint16_t b = (uint16_t)(a + 1);
            uint16_t c = (uint16_t)(a + 3);
            uint16_t d = (uint16_t)(a + 2);
            mb_push_quad_idx(mb, a, b, c, d);
        }
    }

    /* 2. Smooth inner bore surface (normal = (0, -sin(phi), -cos(phi))) */
    if (r_in > 1e-4f && mb_reserve(mb, (segs + 1) * 2, segs * 6)) {
        uint16_t base = (uint16_t)mb->v_cnt;
        for (i = 0; i <= segs; ++i) {
            float phi = phi0 + (float)i * dphi;
            V3 n = v3(0.0f, -sinf(phi), -cosf(phi));
            mb_push_v(mb, cyl_x(x1, r_in, phi), n, col_inner, spec);
            mb_push_v(mb, cyl_x(x0, r_in, phi), n, col_inner, spec);
        }
        for (i = 0; i < segs; ++i) {
            uint16_t a = (uint16_t)(base + i * 2);
            uint16_t b = (uint16_t)(a + 1);
            uint16_t c = (uint16_t)(a + 3);
            uint16_t d = (uint16_t)(a + 2);
            mb_push_quad_idx(mb, a, b, c, d);
        }
    }

    /* 3. Front (-X) annular disc face (normal = (-1, 0, 0)) */
    if (mb_reserve(mb, (segs + 1) * 2, segs * 6)) {
        uint16_t base = (uint16_t)mb->v_cnt;
        V3 n = v3(-1.0f, 0.0f, 0.0f);
        for (i = 0; i <= segs; ++i) {
            float phi = phi0 + (float)i * dphi;
            mb_push_v(mb, cyl_x(x0, r_in,  phi), n, col_face, spec);
            mb_push_v(mb, cyl_x(x0, r_out, phi), n, col_face, spec);
        }
        for (i = 0; i < segs; ++i) {
            uint16_t a = (uint16_t)(base + i * 2);
            uint16_t b = (uint16_t)(a + 1);
            uint16_t c = (uint16_t)(a + 3);
            uint16_t d = (uint16_t)(a + 2);
            mb_push_quad_idx(mb, a, b, c, d);
        }
    }

    /* 4. Rear (+X) annular disc face (normal = (+1, 0, 0)) */
    if (mb_reserve(mb, (segs + 1) * 2, segs * 6)) {
        uint16_t base = (uint16_t)mb->v_cnt;
        V3 n = v3(1.0f, 0.0f, 0.0f);
        for (i = 0; i <= segs; ++i) {
            float phi = phi0 + (float)i * dphi;
            mb_push_v(mb, cyl_x(x1, r_out, phi), n, col_face, spec);
            mb_push_v(mb, cyl_x(x1, r_in,  phi), n, col_face, spec);
        }
        for (i = 0; i < segs; ++i) {
            uint16_t a = (uint16_t)(base + i * 2);
            uint16_t b = (uint16_t)(a + 1);
            uint16_t c = (uint16_t)(a + 3);
            uint16_t d = (uint16_t)(a + 2);
            mb_push_quad_idx(mb, a, b, c, d);
        }
    }

    /* 5. Machined Cutaway Longitudinal Cross-Section End-Caps at phi0 and phi1 */
    if (close_cutaway_caps) {
        float cspec = fminf(spec + 0.12f, 0.96f);
        /* At phi0: outward normal is -T_phi = (0, -cos(phi0), +sin(phi0)) */
        mb_add_quad_flat(mb,
                         cyl_x(x0, r_out, phi0), cyl_x(x0, r_in,  phi0),
                         cyl_x(x1, r_in,  phi0), cyl_x(x1, r_out, phi0),
                         col_cut, cspec);
        /* At phi1: outward normal is +T_phi = (0, +cos(phi1), -sin(phi1)) */
        mb_add_quad_flat(mb,
                         cyl_x(x0, r_in,  phi1), cyl_x(x0, r_out, phi1),
                         cyl_x(x1, r_out, phi1), cyl_x(x1, r_in,  phi1),
                         col_cut, cspec);
    }
}

/* Solid Smooth Cylinder around arbitrary axis (p0 -> p1) with end caps */
static void mb_add_cylinder_axis(MeshBuild *mb, V3 p0, V3 p1, float r0, float r1,
                                 int segs, int caps, V3 col, float spec) {
    V3 axis = v3_sub(p1, p0);
    float len = v3_len(axis);
    V3 fwd, u_ax, v_ax;
    float slope;
    int i;
    if (len < 1e-6f || segs < 6) return;
    fwd  = v3_scale(axis, 1.0f / len);
    u_ax = v3_norm(v3_cross(fwd, (fabsf(fwd.y) < 0.9f) ? v3(0.0f, 1.0f, 0.0f) : v3(1.0f, 0.0f, 0.0f)));
    v_ax = v3_cross(fwd, u_ax);
    slope = (r0 - r1) / len;

    if (mb_reserve(mb, (segs + 1) * 2, segs * 6)) {
        uint16_t base = (uint16_t)mb->v_cnt;
        for (i = 0; i <= segs; ++i) {
            float a = ((float)i / (float)segs) * TWIN_TWO_PI;
            float ca = cosf(a), sa = sinf(a);
            V3 rad = v3_add(v3_scale(u_ax, ca), v3_scale(v_ax, sa));
            V3 nrm = v3_norm(v3_add(rad, v3_scale(fwd, slope)));
            mb_push_v(mb, v3_add(p0, v3_scale(rad, r0)), nrm, col, spec);
            mb_push_v(mb, v3_add(p1, v3_scale(rad, r1)), nrm, col, spec);
        }
        for (i = 0; i < segs; ++i) {
            uint16_t a = (uint16_t)(base + i * 2);
            mb_push_quad_idx(mb, a, (uint16_t)(a + 2), (uint16_t)(a + 3), (uint16_t)(a + 1));
        }
    }

    if (caps && r0 > 1e-4f && mb_reserve(mb, segs + 2, segs * 3)) {
        V3 n0 = v3_scale(fwd, -1.0f);
        uint16_t c0 = mb_push_v(mb, p0, n0, col, spec);
        uint16_t rim = (uint16_t)mb->v_cnt;
        for (i = 0; i <= segs; ++i) {
            float a = ((float)i / (float)segs) * TWIN_TWO_PI;
            V3 rad = v3_add(v3_scale(u_ax, cosf(a)), v3_scale(v_ax, sinf(a)));
            mb_push_v(mb, v3_add(p0, v3_scale(rad, r0)), n0, col, spec);
        }
        for (i = 0; i < segs; ++i) {
            mb_push_tri_idx(mb, c0, (uint16_t)(rim + i + 1), (uint16_t)(rim + i));
        }
    }
    if (caps && r1 > 1e-4f && mb_reserve(mb, segs + 2, segs * 3)) {
        uint16_t c1 = mb_push_v(mb, p1, fwd, col, spec);
        uint16_t rim = (uint16_t)mb->v_cnt;
        for (i = 0; i <= segs; ++i) {
            float a = ((float)i / (float)segs) * TWIN_TWO_PI;
            V3 rad = v3_add(v3_scale(u_ax, cosf(a)), v3_scale(v_ax, sinf(a)));
            mb_push_v(mb, v3_add(p1, v3_scale(rad, r1)), fwd, col, spec);
        }
        for (i = 0; i < segs; ++i) {
            mb_push_tri_idx(mb, c1, (uint16_t)(rim + i), (uint16_t)(rim + i + 1));
        }
    }
}

/* Smooth Parallel-Transport 3D Swept Tube along Polyline (hairpin crowns, coolant spirals, AC busbars) */
static void mb_add_tube_path(MeshBuild *mb, const V3 *pts, int n_pts,
                             float radius, int sides, int close_ends,
                             V3 col, float spec) {
    V3 tang, nrm_f, bin_f;
    uint16_t base;
    int i, s;
    if (n_pts < 2 || sides < 5) return;
    if (!mb_reserve(mb, n_pts * (sides + 1) + (close_ends ? (sides + 2) * 2 : 0),
                    (n_pts - 1) * sides * 6 + (close_ends ? sides * 6 : 0))) {
        return;
    }

    tang  = v3_norm(v3_sub(pts[1], pts[0]));
    nrm_f = v3_norm(v3_cross(tang, (fabsf(tang.y) < 0.88f) ? v3(0.0f, 1.0f, 0.0f) : v3(1.0f, 0.0f, 0.0f)));
    bin_f = v3_norm(v3_cross(tang, nrm_f));

    base = (uint16_t)mb->v_cnt;
    for (i = 0; i < n_pts; ++i) {
        V3 t_cur;
        if (i == 0) {
            t_cur = v3_norm(v3_sub(pts[1], pts[0]));
        } else if (i == n_pts - 1) {
            t_cur = v3_norm(v3_sub(pts[n_pts - 1], pts[n_pts - 2]));
        } else {
            t_cur = v3_norm(v3_sub(pts[i + 1], pts[i - 1]));
        }
        /* Parallel-transport frame update (eliminates Frenet twist spikes) */
        nrm_f = v3_sub(nrm_f, v3_scale(t_cur, v3_dot(nrm_f, t_cur)));
        if (v3_len(nrm_f) < 1e-5f) {
            nrm_f = v3_norm(v3_cross(t_cur, v3(0.0f, 1.0f, 0.0f)));
        } else {
            nrm_f = v3_norm(nrm_f);
        }
        bin_f = v3_norm(v3_cross(t_cur, nrm_f));

        for (s = 0; s <= sides; ++s) {
            float a = ((float)s / (float)sides) * TWIN_TWO_PI;
            V3 rn = v3_add(v3_scale(nrm_f, cosf(a)), v3_scale(bin_f, sinf(a)));
            mb_push_v(mb, v3_add(pts[i], v3_scale(rn, radius)), rn, col, spec);
        }
    }

    for (i = 0; i < n_pts - 1; ++i) {
        for (s = 0; s < sides; ++s) {
            uint16_t r0 = (uint16_t)(base + i * (sides + 1) + s);
            uint16_t r1 = (uint16_t)(base + (i + 1) * (sides + 1) + s);
            mb_push_quad_idx(mb, r0, (uint16_t)(r0 + 1), (uint16_t)(r1 + 1), r1);
        }
    }

    if (close_ends) {
        /* Start & end caps */
        V3 t0 = v3_scale(v3_norm(v3_sub(pts[1], pts[0])), -1.0f);
        V3 t1 = v3_norm(v3_sub(pts[n_pts - 1], pts[n_pts - 2]));
        uint16_t c0 = mb_push_v(mb, pts[0], t0, col, spec);
        uint16_t rim0 = (uint16_t)mb->v_cnt;
        for (s = 0; s <= sides; ++s) {
            TwinVert src = mb->v[base + s];
            mb_push_v(mb, v3(src.px, src.py, src.pz), t0, col, spec);
        }
        for (s = 0; s < sides; ++s) {
            mb_push_tri_idx(mb, c0, (uint16_t)(rim0 + s + 1), (uint16_t)(rim0 + s));
        }
        {
            uint16_t c1 = mb_push_v(mb, pts[n_pts - 1], t1, col, spec);
            uint16_t rim1 = (uint16_t)mb->v_cnt;
            int last_ring = base + (n_pts - 1) * (sides + 1);
            for (s = 0; s <= sides; ++s) {
                TwinVert src = mb->v[last_ring + s];
                mb_push_v(mb, v3(src.px, src.py, src.pz), t1, col, spec);
            }
            for (s = 0; s < sides; ++s) {
                mb_push_tri_idx(mb, c1, (uint16_t)(rim1 + s), (uint16_t)(rim1 + s + 1));
            }
        }
    }
}

/* Smooth UV Ellipsoid / Sphere (for vector origin hub and glowing energy-flow pulse packets) */
static void mb_add_ellipsoid(MeshBuild *mb, V3 center, float rx, float ry, float rz,
                             int stacks, int slices, V3 col, float spec) {
    uint16_t base;
    int i, j;
    if (!mb_reserve(mb, (stacks + 1) * (slices + 1), stacks * slices * 6)) return;
    base = (uint16_t)mb->v_cnt;

    for (i = 0; i <= stacks; ++i) {
        float v = (float)i / (float)stacks;
        float theta = v * TWIN_PI;
        float st = sinf(theta), ct = cosf(theta);
        for (j = 0; j <= slices; ++j) {
            float u = (float)j / (float)slices;
            float phi = u * TWIN_TWO_PI;
            float nx = st * cosf(phi);
            float ny = ct;
            float nz = st * sinf(phi);
            V3 p = v3(center.x + rx * nx, center.y + ry * ny, center.z + rz * nz);
            V3 n = v3_norm(v3(nx / fmaxf(rx, 1e-4f), ny / fmaxf(ry, 1e-4f), nz / fmaxf(rz, 1e-4f)));
            mb_push_v(mb, p, n, col, spec);
        }
    }
    for (i = 0; i < stacks; ++i) {
        for (j = 0; j < slices; ++j) {
            uint16_t r0 = (uint16_t)(base + i * (slices + 1) + j);
            uint16_t r1 = (uint16_t)(base + (i + 1) * (slices + 1) + j);
            mb_push_quad_idx(mb, r0, r1, (uint16_t)(r1 + 1), (uint16_t)(r0 + 1));
        }
    }
}

/* Shared Parametric 3D Cubic Bezier Path for the 3 AC Busbars (Inverter -> Motor Terminal Box)
 * Used BOTH to extrude the static copper/insulated 3D busbar geometry AND to glide the live
 * bi-directional energy-flow pulse nodes concentrically along each phase busbar! */
static V3 twin_eval_busbar_bezier(int phase, float t, V3 *out_tangent) {
    /* Phase 0 = U (left module), Phase 1 = V (center module), Phase 2 = W (right module) */
    static const float MOD_X[3] = { -1.43f, -1.25f, -1.07f };
    static const float TERM_Y[3] = { -0.34f, -0.43f, -0.52f };
    static const float TERM_Z[3] = {  0.46f,  0.41f,  0.35f };

    V3 p0 = v3(MOD_X[phase], -0.43f, 0.16f);
    V3 p1 = v3(MOD_X[phase] + 0.06f, -0.22f + 0.03f * (float)(2 - phase), 0.28f + 0.04f * (float)(2 - phase));
    V3 p2 = v3(-0.62f, TERM_Y[phase] + 0.08f, TERM_Z[phase] + 0.06f);
    V3 p3 = v3(-0.34f, TERM_Y[phase], TERM_Z[phase]);

    float u  = 1.0f - t;
    float u2 = u * u;
    float t2 = t * t;

    V3 pos = v3_add(v3_add(v3_scale(p0, u2 * u),
                           v3_scale(p1, 3.0f * u2 * t)),
                    v3_add(v3_scale(p2, 3.0f * u * t2),
                           v3_scale(p3, t2 * t)));

    if (out_tangent) {
        V3 d0 = v3_scale(v3_sub(p1, p0), 3.0f * u2);
        V3 d1 = v3_scale(v3_sub(p2, p1), 6.0f * u * t);
        V3 d2 = v3_scale(v3_sub(p3, p2), 3.0f * t2);
        *out_tangent = v3_norm(v3_add(v3_add(d0, d1), d2));
    }
    return pos;
}

/* ============================================================================
 * Assembly Builders (Pre-Built Once in dash_3d_twin_create)
 * ============================================================================ */

/* Assembly A1: Perspective Laser-Etched CAD Floor Grid + Concentric Azimuth Rings (r = 1.2, 2.0, 2.8) */
static float floor_radial_fade(float x, float z) {
    float dx = x - TWIN_MOTOR_CX;
    float r  = sqrtf(dx * dx + z * z);
    float f  = expf(-0.14f * r * r);
    float edge = clampf_tw((3.45f - r) / 1.45f, 0.0f, 1.0f);
    return f * edge * edge;
}

static void fx_add_floor_ribbon(FxBuild *fb, float x0, float z0, float x1, float z1,
                                float y, float half_w, V3 col, float alpha_mul) {
    float dx = x1 - x0, dz = z1 - z0;
    float len = sqrtf(dx * dx + dz * dz);
    float nx, nz, a0, a1;
    uint16_t i0, i1, i2, i3;
    if (len < 1e-5f || !fxb_reserve(fb, 4, 6)) return;
    nx = (-dz / len) * half_w;
    nz = ( dx / len) * half_w;
    a0 = floor_radial_fade(x0, z0) * alpha_mul;
    a1 = floor_radial_fade(x1, z1) * alpha_mul;
    if (a0 < 0.003f && a1 < 0.003f) return;

    i0 = fxb_push_v(fb, v3(x0 - nx, y, z0 - nz), col, a0);
    i1 = fxb_push_v(fb, v3(x0 + nx, y, z0 + nz), col, a0);
    i2 = fxb_push_v(fb, v3(x1 + nx, y, z1 + nz), col, a1);
    i3 = fxb_push_v(fb, v3(x1 - nx, y, z1 - nz), col, a1);
    fb->idx[fb->i_cnt++] = i0; fb->idx[fb->i_cnt++] = i2; fb->idx[fb->i_cnt++] = i1;
    fb->idx[fb->i_cnt++] = i0; fb->idx[fb->i_cnt++] = i3; fb->idx[fb->i_cnt++] = i2;
}

static void build_floor_grid_mesh(TwinGpuMesh *out) {
    FxBuild fb;
    const float y = TWIN_FLOOR_Y - 0.002f;
    const float span = 3.36f;
    const int   segs = 10;
    const float rings[3] = { 1.20f, 2.00f, 2.80f };
    V3 c_grid = v3_hex(0x6E7688u);
    V3 c_axis = v3_hex(0x2997FFu);
    V3 c_ring = v3_hex(0x98A2B3u);
    int k, s, r_idx;

    fxb_init(&fb);

    /* Laser-etched Cartesian CAD grid with smooth radial distance alpha fade (zero horizon edge) */
    for (k = -8; k <= 8; ++k) {
        float coord = (float)k * 0.42f;
        int is_major = (k == 0 || (k % 2) == 0);
        V3 col = (k == 0) ? c_axis : c_grid;
        float w = (k == 0) ? 0.0062f : (is_major ? 0.0044f : 0.0030f);
        float am = (k == 0) ? 0.28f : (is_major ? 0.16f : 0.08f);

        for (s = 0; s < segs; ++s) {
            float t0 = -span + (2.0f * span) * ((float)s / (float)segs);
            float t1 = -span + (2.0f * span) * ((float)(s + 1) / (float)segs);
            fx_add_floor_ribbon(&fb, TWIN_MOTOR_CX + t0, coord, TWIN_MOTOR_CX + t1, coord, y, w, col, am);
            fx_add_floor_ribbon(&fb, TWIN_MOTOR_CX + coord, t0, TWIN_MOTOR_CX + coord, t1, y, w, col, am);
        }
    }

    /* Concentric azimuth rings (r = 1.2, 2.0, 2.8) + 15-degree vernier ticks */
    for (r_idx = 0; r_idx < 3; ++r_idx) {
        float rad = rings[r_idx];
        int r_segs = 64;
        float am = (r_idx == 0) ? 0.30f : ((r_idx == 1) ? 0.20f : 0.12f);
        V3 rc = (r_idx == 0) ? c_ring : c_axis;
        for (s = 0; s < r_segs; ++s) {
            float a0 = ((float)s / (float)r_segs) * TWIN_TWO_PI;
            float a1 = ((float)(s + 1) / (float)r_segs) * TWIN_TWO_PI;
            fx_add_floor_ribbon(&fb,
                                TWIN_MOTOR_CX + rad * cosf(a0), rad * sinf(a0),
                                TWIN_MOTOR_CX + rad * cosf(a1), rad * sinf(a1),
                                y + 0.001f, 0.0065f, rc, am);
        }
        if (r_idx < 2) {
            for (s = 0; s < 24; ++s) {
                float a = ((float)s / 24.0f) * TWIN_TWO_PI;
                float len = ((s % 6) == 0) ? 0.095f : 0.048f;
                fx_add_floor_ribbon(&fb,
                                    TWIN_MOTOR_CX + (rad - len * 0.5f) * cosf(a), (rad - len * 0.5f) * sinf(a),
                                    TWIN_MOTOR_CX + (rad + len * 0.5f) * cosf(a), (rad + len * 0.5f) * sinf(a),
                                    y + 0.0012f, 0.0055f, rc, am * 1.15f);
            }
        }
    }

    fxb_upload(&fb, out);
}

/* Assembly A2: HIL Dyno Machined Bedplate, 3 Pedestals, Load Dynamometer & Sensor Brackets */
static void build_bench_static_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    V3 c_bed    = v3_hex(0x171A22u);
    V3 c_rail   = v3_hex(0x6E7685u);
    V3 c_ped    = v3_hex(0x212530u);
    V3 c_steel  = v3_hex(0x9BA3B0u);
    V3 c_dyno   = v3_hex(0x1E222Cu);
    V3 c_teal   = v3_hex(0x2997FFu);
    int i;

    mb_init(&mb);

    /* Main precision cast-graphite HIL dyno bedplate (y = -0.82 .. -0.73) */
    mb_add_box_beveled(&mb, 0.04f, -0.775f, 0.0f, 1.76f, 0.045f, 0.66f, 0.018f, c_bed, 0.55f);
    /* Precision ground top datum sub-plate */
    mb_add_box_beveled(&mb, 0.04f, -0.724f, 0.0f, 1.68f, 0.008f, 0.58f, 0.004f, v3_hex(0x222D3Eu), 0.72f);

    /* 4 Longitudinal brushed-steel T-slot rails */
    for (i = 0; i < 4; ++i) {
        float rz = -0.42f + (float)i * 0.28f;
        mb_add_box_beveled(&mb, 0.04f, -0.715f, rz, 1.64f, 0.005f, 0.018f, 0.002f, c_rail, 0.88f);
    }

    /* 1. Left Pedestal (x = -1.25): SiC Inverter Liquid-Cooled Coldplate Cabinet Base */
    mb_add_box_beveled(&mb, TWIN_INV_X, -0.665f, 0.0f, 0.34f, 0.055f, 0.44f, 0.014f, c_ped, 0.65f);

    /* 2. Center/Right Motor Saddle Mounting Pedestal (x = +0.15) */
    mb_add_box_beveled(&mb, TWIN_MOTOR_CX, -0.690f, 0.0f, 0.48f, 0.030f, 0.44f, 0.012f, c_ped, 0.68f);
    /* Front & rear CNC motor cradle saddles embracing the R=0.635 motor housing */
    mb_add_box_beveled(&mb, -0.22f, -0.625f, 0.0f, 0.055f, 0.045f, 0.40f, 0.010f, v3_hex(0x2C3A4Eu), 0.78f);
    mb_add_box_beveled(&mb,  0.52f, -0.625f, 0.0f, 0.055f, 0.045f, 0.40f, 0.010f, v3_hex(0x2C3A4Eu), 0.78f);
    /* Angled cradle gusset arms */
    mb_add_bar_oriented(&mb, v3(-0.22f, -0.66f,  0.34f), v3(-0.22f, -0.44f,  0.46f), v3(1.0f, 0.0f, 0.0f), 0.045f, 0.035f, c_rail, 0.82f);
    mb_add_bar_oriented(&mb, v3(-0.22f, -0.66f, -0.34f), v3(-0.22f, -0.44f, -0.46f), v3(1.0f, 0.0f, 0.0f), 0.045f, 0.035f, c_rail, 0.82f);
    mb_add_bar_oriented(&mb, v3( 0.52f, -0.66f,  0.34f), v3( 0.52f, -0.44f,  0.46f), v3(1.0f, 0.0f, 0.0f), 0.045f, 0.035f, c_rail, 0.82f);
    mb_add_bar_oriented(&mb, v3( 0.52f, -0.66f, -0.34f), v3( 0.52f, -0.44f, -0.46f), v3(1.0f, 0.0f, 0.0f), 0.045f, 0.035f, c_rail, 0.82f);

    /* 3. Right Pedestal (x = +1.35): Inline Torque Telemetry Stator Collar & AC Load Dynamometer */
    mb_add_box_beveled(&mb, 1.32f, -0.675f, 0.0f, 0.36f, 0.045f, 0.38f, 0.012f, c_ped, 0.68f);
    mb_add_box_beveled(&mb, 1.42f, -0.500f, 0.0f, 0.22f, 0.140f, 0.28f, 0.014f, v3_hex(0x263346u), 0.72f);

    /* Stationary Inductive Telemetry Ring around Torque Transducer Disc (x = +1.05) */
    mb_add_bar_oriented(&mb, v3(TWIN_TORQUE_X, -0.64f, 0.0f), v3(TWIN_TORQUE_X, -0.29f, 0.0f),
                        v3(0.0f, 0.0f, 1.0f), 0.035f, 0.035f, c_rail, 0.80f);
    mb_add_hollow_cyl_arc_x(&mb, TWIN_TORQUE_X - 0.035f, TWIN_TORQUE_X + 0.035f,
                            0.275f, 0.312f, 0.45f, TWIN_TWO_PI - 0.45f, 44, 1,
                            c_teal, c_ped, c_steel, c_steel, 0.84f);

    /* Cylindrical AC Load Dynamometer Housing (x = +1.22 .. +1.66, R = 0.41, 56 segments) */
    mb_add_hollow_cyl_arc_x(&mb, 1.22f, 1.66f, 0.15f, 0.41f, 0.0f, TWIN_TWO_PI, 56, 0,
                            c_dyno, c_dyno, v3_hex(0x334155u), c_steel, 0.78f);
    mb_add_hollow_cyl_arc_x(&mb, 1.18f, 1.22f, 0.14f, 0.26f, 0.0f, TWIN_TWO_PI, 40, 0,
                            c_steel, c_ped, c_steel, c_steel, 0.90f);
    for (i = 0; i < 5; ++i) {
        float rx = 1.26f + (float)i * 0.085f;
        mb_add_hollow_cyl_arc_x(&mb, rx, rx + 0.022f, 0.0f, 0.435f, 0.0f, TWIN_TWO_PI, 44, 0,
                                v3_hex(0x2D3C52u), c_dyno, c_rail, c_rail, 0.82f);
    }

    /* Optical Encoder Stationary Laser Readhead & Mounting Post (x = -0.62, bottom-front) */
    mb_add_bar_oriented(&mb, v3(TWIN_ENC_X, -0.72f, 0.14f), v3(TWIN_ENC_X, -0.29f, 0.14f),
                        v3(1.0f, 0.0f, 0.0f), 0.024f, 0.024f, c_rail, 0.82f);
    mb_add_box_beveled(&mb, TWIN_ENC_X, -0.265f, 0.155f, 0.042f, 0.038f, 0.055f, 0.008f, v3_hex(0x1E293Bu), 0.75f);
    mb_add_box_beveled(&mb, TWIN_ENC_X, -0.235f, 0.155f, 0.018f, 0.012f, 0.038f, 0.003f, c_teal, 0.90f);

    mb_upload(&mb, out);
}

/* Assembly B1: 270-deg Cutaway Anodized Dark-Titanium Finned Cooling Jacket (14 axial cooling fins) */
static void build_stator_housing_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    const float phi0 = TWIN_HALF_PI; /*  90 deg (Top +Y) */
    const float phi1 = TWIN_TWO_PI;  /* 360 deg (Front +Z) */
    V3 c_tit   = v3_hex(0x22252Eu);
    V3 c_fin   = v3_hex(0x323642u);
    V3 c_face  = v3_hex(0x3E4350u);
    V3 c_cut   = v3_hex(0x98A0ACu); /* Freshly-milled billet aluminum cutaway face */
    V3 c_cu    = v3_hex(0xC87538u);
    int i;

    mb_init(&mb);

    /* Main 270-deg cooling jacket barrel (R = 0.585 .. 0.640) */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_MOTOR_X0 - 0.02f, TWIN_MOTOR_X1 + 0.02f,
                            0.585f, 0.640f, phi0, phi1, 30, 1,
                            c_tit, v3_hex(0x17202Bu), c_face, c_cut, 0.76f);

    /* Rear endbell (x = +0.67 .. +0.73, 270-deg) + bearing boss */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_MOTOR_X1 + 0.02f, TWIN_MOTOR_X1 + 0.075f,
                            0.165f, 0.635f, phi0, phi1, 30, 1,
                            c_tit, c_face, c_face, c_cut, 0.80f);
    mb_add_hollow_cyl_arc_x(&mb, TWIN_MOTOR_X1 + 0.075f, TWIN_MOTOR_X1 + 0.13f,
                            0.148f, 0.235f, 0.0f, TWIN_TWO_PI, 24, 0,
                            c_cut, c_face, c_cut, c_cut, 0.90f);

    /* Front partial end-flange ring (x = -0.40 .. -0.37, keeping front hairpin crown & rotor exposed) */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_MOTOR_X0 - 0.055f, TWIN_MOTOR_X0 - 0.02f,
                            0.555f, 0.635f, phi0, phi1, 30, 1,
                            c_face, c_tit, c_cut, c_cut, 0.82f);

    /* 14 Radial Axial Cooling Fins across 96 deg .. 354 deg out to outer R = 0.685 */
    for (i = 0; i < 14; ++i) {
        float t = (float)i / 13.0f;
        float phi = (97.0f + t * 256.0f) * (TWIN_PI / 180.0f);
        V3 r_dir = v3(0.0f, sinf(phi), cosf(phi));
        V3 p0 = cyl_x(TWIN_MOTOR_X0 - 0.01f, 0.658f, phi);
        V3 p1 = cyl_x(TWIN_MOTOR_X1 + 0.01f, 0.658f, phi);
        mb_add_bar_oriented(&mb, p0, p1, r_dir, 0.011f, 0.028f, c_fin, 0.84f);
    }

    /* High-Voltage 3-Phase Terminal Block on lower-front-left housing (where AC busbars land) */
    mb_add_box_beveled(&mb, -0.30f, -0.43f, 0.45f, 0.065f, 0.145f, 0.105f, 0.012f, v3_hex(0x232E3Eu), 0.74f);
    for (i = 0; i < 3; ++i) {
        float ty = -0.34f - (float)i * 0.09f;
        float tz =  0.46f - (float)i * 0.055f;
        mb_add_cylinder_axis(&mb, v3(-0.375f, ty, tz), v3(-0.315f, ty, tz),
                             0.020f, 0.020f, 16, 1, c_cu, 0.90f);
    }

    mb_upload(&mb, out);
}

/* Assembly B2: Internal Spiral Liquid-Coolant Channels inside the 270-deg Cutaway Jacket */
static void build_coolant_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    V3 c_turq = v3_hex(0x06B6D4u);
    V3 c_bright = v3_hex(0x22D3EEu);
    int k, s;

    mb_init(&mb);

    /* 7 Exposed Cutaway Coolant Passages on BOTH phi = 90 deg (top) and phi = 360 deg (front) faces,
     * plus helical 3D liquid-coolant channel arcs recessed inside the cutaway edge */
    for (k = 0; k < 7; ++k) {
        float xc = (TWIN_MOTOR_X0 + 0.05f) + (float)k * 0.148f;
        V3 path[18];

        /* Top cutaway plane (phi = 90 deg -> y = 0.612, z = +0.002 facing +Z) */
        mb_add_box_beveled(&mb, xc, 0.612f, 0.003f, 0.044f, 0.013f, 0.003f, 0.001f, c_bright, 0.92f);
        /* Front cutaway plane (phi = 360 deg -> y = +0.003 facing +Y, z = 0.612) */
        mb_add_box_beveled(&mb, xc, 0.003f, 0.612f, 0.044f, 0.003f, 0.013f, 0.001f, c_bright, 0.92f);

        /* Partial 3D spiral coolant rib peeking slightly out of cutaway groove */
        for (s = 0; s < 10; ++s) {
            float u = (float)s / 9.0f;
            float phi = TWIN_HALF_PI - 0.10f * (1.0f - u); /* Short 3D exposed cutaway stub at top */
            path[s] = cyl_x(xc - 0.025f + 0.05f * u, 0.612f, phi);
        }
        mb_add_tube_path(&mb, path, 10, 0.0115f, 8, 1, c_turq, 0.88f);
    }

    mb_upload(&mb, out);
}

/* Assembly B3: 24-Slot Laminated Electrical-Steel Stator Core (270-deg arc = 18 distinct teeth) */
static void build_stator_core_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    const float phi0 = TWIN_HALF_PI;
    const float phi1 = TWIN_TWO_PI;
    V3 c_iron = v3_hex(0x3B4759u);
    V3 c_dark = v3_hex(0x242D3Bu);
    V3 c_cut  = v3_hex(0x8FA1B8u);
    int pkt, slot;

    mb_init(&mb);

    /* Continuous 30-segment 270-deg Laminated Silicon-Steel Back-Iron Yoke + 5 packet grooves */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_MOTOR_X0 + 0.003f, TWIN_MOTOR_X1 - 0.003f,
                            0.520f, 0.584f, phi0, phi1, 30, 1,
                            c_iron, c_dark, c_iron, c_cut, 0.70f);
    for (pkt = 1; pkt < 6; ++pkt) {
        float gx = TWIN_MOTOR_X0 + (float)pkt * (1.0f / 6.0f);
        mb_add_hollow_cyl_arc_x(&mb, gx - 0.004f, gx + 0.004f,
                                0.578f, 0.5855f, phi0, phi1, 22, 0,
                                c_dark, c_dark, c_dark, c_dark, 0.45f);
    }

    /* 18 Stator Teeth across 90..360 deg (24-slot pitch = 15 deg per slot; teeth between slots) */
    for (slot = 6; slot < 24; ++slot) {
        float phi_t = ((float)slot * 15.0f + 7.5f) * (TWIN_PI / 180.0f);
        V3 r_dir = v3(0.0f, sinf(phi_t), cosf(phi_t));
        /* Radial tooth stem (R = 0.450 .. 0.522) */
        mb_add_bar_oriented(&mb,
                            cyl_x(TWIN_MOTOR_X0, 0.485f, phi_t),
                            cyl_x(TWIN_MOTOR_X1, 0.485f, phi_t),
                            r_dir, 0.017f, 0.036f, c_iron, 0.76f);
        /* Flared stator tooth tip / shoe facing the R=0.420 airgap (R_bore = 0.440) */
        mb_add_bar_oriented(&mb,
                            cyl_x(TWIN_MOTOR_X0, 0.445f, phi_t),
                            cyl_x(TWIN_MOTOR_X1, 0.445f, phi_t),
                            r_dir, 0.026f, 0.006f, c_cut, 0.84f);
    }

    mb_upload(&mb, out);
}

/* Assembly B4: Phase U / V / W Copper Hairpin End-Windings (3 separate VBOs, 8 coils per phase) */
static void build_phase_winding_mesh(TwinGpuMesh *out, int phase_idx) {
    MeshBuild mb;
    V3 c_cu = v3_hex(0xB86B35u);
    int coil, end_side, s;

    mb_init(&mb);

    /* 24-slot distributed 3-phase hairpin winding: 8 coils per phase.
     * Map all 8 coils cleanly across the 270-deg stator arc [93 deg .. 356 deg] so the
     * front-upper [0..90 deg] cutaway window stays wide open while both stator ends bristle
     * with authentic 3D woven copper hairpin crowns! */
    for (coil = 0; coil < 8; ++coil) {
        float base_deg = 96.0f + ((float)(coil * 3 + phase_idx) / 24.0f) * 232.0f;
        float span_deg = 24.0f;
        float phi_a = base_deg * (TWIN_PI / 180.0f);
        float phi_b = fminf(base_deg + span_deg, 356.5f) * (TWIN_PI / 180.0f);
        V3 r_dir_a  = v3(0.0f, sinf(phi_a), cosf(phi_a));

        /* Straight rectangular hairpin copper slot conductors inside stator slot */
        mb_add_bar_oriented(&mb,
                            cyl_x(TWIN_MOTOR_X0 - 0.015f, 0.474f, phi_a),
                            cyl_x(TWIN_MOTOR_X1 + 0.015f, 0.474f, phi_a),
                            r_dir_a, 0.011f, 0.010f, c_cu, 0.86f);
        mb_add_bar_oriented(&mb,
                            cyl_x(TWIN_MOTOR_X0 - 0.015f, 0.500f, phi_b),
                            cyl_x(TWIN_MOTOR_X1 + 0.015f, 0.500f, phi_b),
                            v3(0.0f, sinf(phi_b), cosf(phi_b)), 0.011f, 0.010f, c_cu, 0.86f);

        /* 3D Woven Hairpin End-Winding Crowns protruding from BOTH ends (front -X and rear +X) */
        for (end_side = 0; end_side < 2; ++end_side) {
            float x_face = (end_side == 0) ? TWIN_MOTOR_X0 : TWIN_MOTOR_X1;
            float x_dir  = (end_side == 0) ? -1.0f : 1.0f;
            float crown_h = 0.095f + 0.014f * (float)phase_idx;
            V3 path[7];

            for (s = 0; s < 7; ++s) {
                float u = (float)s / 6.0f;
                float arch = sinf(u * TWIN_PI);
                /* Sharp hairpin weld apex crease at u = 0.5 */
                float weld_peak = 1.0f - fabsf(2.0f * u - 1.0f);
                float x = x_face + x_dir * (0.012f + crown_h * (0.72f * arch + 0.28f * weld_peak));
                float r = (1.0f - u) * 0.474f + u * 0.500f + 0.012f * arch * (float)(phase_idx - 1);
                float phi = (1.0f - u) * phi_a + u * phi_b;
                path[s] = cyl_x(x, r, phi);
            }
            mb_add_tube_path(&mb, path, 7, 0.0130f, 6, 0, c_cu, 0.90f);
        }
    }

    mb_upload(&mb, out);
}

/* Assembly C1: Spinning Brushed Stainless-Steel Shaft + Dyno Torque Transducer Disc (x = +1.05) */
static void build_rotor_shaft_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    V3 c_shaft  = v3_hex(0xC5D1E0u);
    V3 c_dark   = v3_hex(0x526277u);
    V3 c_flange = v3_hex(0x94A6BCu);
    V3 c_cyan   = v3_hex(0x22D3EEu);
    int k;

    mb_init(&mb);

    /* Main continuous stepped stainless-steel drive shaft (x = -0.74 .. +1.25) */
    mb_add_cylinder_axis(&mb, v3(-0.74f, 0.0f, 0.0f), v3(TWIN_MOTOR_X0, 0.0f, 0.0f),
                         0.078f, 0.078f, 24, 1, c_shaft, 0.94f);
    mb_add_cylinder_axis(&mb, v3(TWIN_MOTOR_X0 - 0.02f, 0.0f, 0.0f), v3(TWIN_MOTOR_X1 + 0.02f, 0.0f, 0.0f),
                         0.136f, 0.136f, 24, 1, c_shaft, 0.92f);
    mb_add_cylinder_axis(&mb, v3(TWIN_MOTOR_X1, 0.0f, 0.0f), v3(1.25f, 0.0f, 0.0f),
                         0.088f, 0.088f, 24, 1, c_shaft, 0.94f);

    /* 4 Axial Machined Spline Keyways along front & rear shaft (makes rotation crisp at low RPM!) */
    for (k = 0; k < 4; ++k) {
        float phi = (float)k * TWIN_HALF_PI;
        V3 r_dir = v3(0.0f, sinf(phi), cosf(phi));
        mb_add_bar_oriented(&mb, cyl_x(-0.70f, 0.079f, phi), cyl_x(-0.37f, 0.079f, phi),
                            r_dir, 0.009f, 0.006f, c_dark, 0.85f);
        mb_add_bar_oriented(&mb, cyl_x( 0.72f, 0.089f, phi), cyl_x( 1.20f, 0.089f, phi),
                            r_dir, 0.010f, 0.006f, c_dark, 0.85f);
    }

    /* Inline Dyno Flange Torque Transducer Disc (x = +1.05, R = 0.25) with 6 radial strain spokes */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_TORQUE_X - 0.022f, TWIN_TORQUE_X + 0.022f,
                            0.088f, 0.135f, 0.0f, TWIN_TWO_PI, 36, 0,
                            c_flange, c_dark, c_shaft, c_shaft, 0.92f);
    mb_add_hollow_cyl_arc_x(&mb, TWIN_TORQUE_X - 0.018f, TWIN_TORQUE_X + 0.018f,
                            0.212f, 0.252f, 0.0f, TWIN_TWO_PI, 48, 0,
                            c_shaft, c_dark, c_flange, c_flange, 0.94f);
    /* Anodized cyan rotor telemetry band on outer rim */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_TORQUE_X - 0.008f, TWIN_TORQUE_X + 0.008f,
                            0.251f, 0.257f, 0.0f, TWIN_TWO_PI, 48, 0,
                            c_cyan, c_cyan, c_cyan, c_cyan, 0.88f);
    for (k = 0; k < 6; ++k) {
        float phi = ((float)k / 6.0f) * TWIN_TWO_PI;
        mb_add_bar_oriented(&mb,
                            cyl_x(TWIN_TORQUE_X, 0.125f, phi),
                            cyl_x(TWIN_TORQUE_X, 0.220f, phi),
                            v3(1.0f, 0.0f, 0.0f), 0.016f, 0.012f, c_flange, 0.90f);
    }

    mb_upload(&mb, out);
}

/* Assembly C2: Spinning 8-Pole Laminated Rotor Iron Core (R = 0.42) with Stepped 3D Cutaway */
static void build_rotor_core_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    const float x_step = 0.04f; /* Stepped 3D cutaway plane exposing 4 V-magnets in 0..90 deg */
    V3 c_lam  = v3_hex(0x4E5D73u);
    V3 c_face = v3_hex(0x64768Eu);
    V3 c_cut  = v3_hex(0x98AAC0u);
    V3 c_slot = v3_hex(0x141B24u);
    int k;

    mb_init(&mb);

    /* Rear full 360-deg rotor stack (x = +0.04 .. +0.65, R = 0.136 .. 0.420, 32 smooth segments) */
    mb_add_hollow_cyl_arc_x(&mb, x_step, TWIN_MOTOR_X1,
                            0.136f, 0.420f, 0.0f, TWIN_TWO_PI, 32, 0,
                            c_lam, c_slot, c_face, c_cut, 0.78f);

    /* Front 270-deg outer rotor stack (x = -0.35 .. +0.04, phi = 90..360 deg, R = 0.136 .. 0.420) */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_MOTOR_X0, x_step,
                            0.136f, 0.420f, TWIN_HALF_PI, TWIN_TWO_PI, 28, 1,
                            c_lam, c_slot, c_face, c_cut, 0.78f);

    /* Front 0..90 deg Stepped Inner Rotor Hub (R = 0.136 .. 0.232, leaving V-magnets at R=0.245..0.392
     * standing completely exposed in 3D relief above the machined step!) */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_MOTOR_X0, x_step,
                            0.136f, 0.232f, 0.0f, TWIN_HALF_PI, 20, 0,
                            c_cut, c_slot, c_face, c_cut, 0.86f);

    /* Subtle rotor axial packet grooves on outer R = 0.420 */
    for (k = 1; k < 5; ++k) {
        float gx = TWIN_MOTOR_X0 + (float)k * 0.20f;
        float p0 = (gx < x_step) ? TWIN_HALF_PI : 0.0f;
        int   sg = (gx < x_step) ? 36 : 48;
        mb_add_hollow_cyl_arc_x(&mb, gx - 0.004f, gx + 0.004f,
                                0.0f, 0.4215f, p0, TWIN_TWO_PI, sg, 0,
                                c_slot, c_slot, c_slot, c_slot, 0.40f);
    }

    /* Dark flux-barrier air pockets & circular rotor mass-reduction holes on the 6 uncut front poles */
    for (k = 2; k < 8; ++k) {
        float pole_phi = ((float)k * 45.0f + 22.5f) * (TWIN_PI / 180.0f);
        /* Circular cooling/mass-reduction hole accent on front rotor face */
        V3 hole_c = cyl_x(TWIN_MOTOR_X0 - 0.0015f, 0.188f, pole_phi);
        mb_add_cylinder_axis(&mb, hole_c, v3(hole_c.x + 0.003f, hole_c.y, hole_c.z),
                             0.022f, 0.022f, 14, 1, c_slot, 0.25f);
        /* Flux-barrier tip air pockets near R = 0.400 */
        {
            V3 tip_l = cyl_x(TWIN_MOTOR_X0 - 0.0015f, 0.398f, pole_phi - 16.0f * (TWIN_PI / 180.0f));
            V3 tip_r = cyl_x(TWIN_MOTOR_X0 - 0.0015f, 0.398f, pole_phi + 16.0f * (TWIN_PI / 180.0f));
            mb_add_cylinder_axis(&mb, tip_l, v3(tip_l.x + 0.003f, tip_l.y, tip_l.z),
                                 0.012f, 0.012f, 10, 1, c_slot, 0.20f);
            mb_add_cylinder_axis(&mb, tip_r, v3(tip_r.x + 0.003f, tip_r.y, tip_r.z),
                                 0.012f, 0.012f, 10, 1, c_slot, 0.20f);
        }
    }

    mb_upload(&mb, out);
}

/* Assembly C3: 16 Embedded V-Shaped NdFeB Permanent Magnet Bars (8 poles, p = 4)
 * Neutral silver-white vertex albedo so uTint + uEmissive map live NN-08 T_mag [25..160 C]! */
static void build_rotor_magnets_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    V3 c_base = v3(0.92f, 0.95f, 1.00f);
    int pole, side;

    mb_init(&mb);

    /* Poles k=0 (22.5 deg) and k=1 (67.5 deg) sit dead-center inside the [0..90 deg] stepped
     * rotor cutaway (standing out in full 3D depth!); poles k=2..7 show crisp V-shaped front
     * cross-sections embedded flush+2mm on the x = -0.35 front rotor lamination face! */
    for (pole = 0; pole < 8; ++pole) {
        float pole_deg = (float)pole * 45.0f + 22.5f;
        for (side = -1; side <= 1; side += 2) {
            float phi_in  = (pole_deg + (float)side *  3.2f) * (TWIN_PI / 180.0f);
            float phi_out = (pole_deg + (float)side * 15.2f) * (TWIN_PI / 180.0f);
            V3 p_in_f  = cyl_x(TWIN_MOTOR_X0 - 0.0025f, 0.252f, phi_in);
            V3 p_out_f = cyl_x(TWIN_MOTOR_X0 - 0.0025f, 0.394f, phi_out);
            V3 v_leg   = v3_sub(p_out_f, p_in_f);
            float leg_len = v3_len(v_leg);
            V3 mid_f   = v3_lerp(p_in_f, p_out_f, 0.5f);
            V3 mid_r   = v3(TWIN_MOTOR_X1 - 0.003f, mid_f.y, mid_f.z);
            /* Normal across V-bar thickness in the (Y, Z) plane */
            V3 leg_u   = v3_norm(v_leg);
            V3 bar_up  = v3(0.0f, -leg_u.z, leg_u.y);

            mb_add_bar_oriented(&mb, mid_f, mid_r, bar_up,
                                leg_len * 0.5f, 0.0155f, c_base, 0.88f);
        }
    }

    mb_upload(&mb, out);
}

/* Assembly C4: Slotted Optical Encoder Wheel (x = -0.62, ghosted translucent in sensorless mode) */
static void build_encoder_disc_mesh(TwinGpuMesh *out) {
    MeshBuild mb;
    V3 c_hub  = v3_hex(0x94A3B8u);
    V3 c_disc = v3_hex(0x88D8F0u);
    int k;

    mb_init(&mb);

    /* Central clamping hub + inner web + outer ring */
    mb_add_hollow_cyl_arc_x(&mb, TWIN_ENC_X - 0.018f, TWIN_ENC_X + 0.018f,
                            0.078f, 0.118f, 0.0f, TWIN_TWO_PI, 32, 0,
                            c_hub, c_hub, c_hub, c_hub, 0.90f);
    mb_add_hollow_cyl_arc_x(&mb, TWIN_ENC_X - 0.005f, TWIN_ENC_X + 0.005f,
                            0.118f, 0.195f, 0.0f, TWIN_TWO_PI, 44, 0,
                            c_disc, c_disc, c_disc, c_disc, 0.86f);
    mb_add_hollow_cyl_arc_x(&mb, TWIN_ENC_X - 0.005f, TWIN_ENC_X + 0.005f,
                            0.252f, 0.272f, 0.0f, TWIN_TWO_PI, 48, 0,
                            c_disc, c_disc, c_disc, c_disc, 0.88f);

    /* 24 Solid Slotted Optical Index Spokes (leaving 24 true see-through optical windows!) */
    for (k = 0; k < 24; ++k) {
        float phi = ((float)k / 24.0f) * TWIN_TWO_PI;
        mb_add_bar_oriented(&mb,
                            cyl_x(TWIN_ENC_X, 0.193f, phi),
                            cyl_x(TWIN_ENC_X, 0.254f, phi),
                            v3(1.0f, 0.0f, 0.0f), 0.005f, 0.009f, c_disc, 0.88f);
    }

    mb_upload(&mb, out);
}

/* Assembly C5: Rotational Velocity Plasma Ring around Shaft/Airgap (scales with |rpm| / 12000) */
static void build_plasma_ring_mesh(TwinGpuMesh *out) {
    FxBuild fb;
    const int segs = 72;
    V3 c_in  = v3_hex(0x38BDF8u);
    V3 c_out = v3_hex(0x818CF8u);
    int i;

    fxb_init(&fb);
    if (fxb_reserve(&fb, (segs + 1) * 3, segs * 12)) {
        for (i = 0; i <= segs; ++i) {
            float a = ((float)i / (float)segs) * TWIN_TWO_PI;
            /* Trailing comet-wave azimuthal modulation (spins with vis_theta_m!) */
            float wave = 0.55f + 0.45f * sinf(4.0f * a);
            fxb_push_v(&fb, cyl_x(0.0f, 0.355f, a), c_out, 0.0f);
            fxb_push_v(&fb, cyl_x(0.0f, 0.425f, a), c_in,  0.85f * wave);
            fxb_push_v(&fb, cyl_x(0.0f, 0.505f, a), c_out, 0.0f);
        }
        for (i = 0; i < segs; ++i) {
            uint16_t b0 = (uint16_t)(i * 3);
            uint16_t b1 = (uint16_t)((i + 1) * 3);
            fb.idx[fb.i_cnt++] = b0;       fb.idx[fb.i_cnt++] = (uint16_t)(b0 + 1); fb.idx[fb.i_cnt++] = (uint16_t)(b1 + 1);
            fb.idx[fb.i_cnt++] = b0;       fb.idx[fb.i_cnt++] = (uint16_t)(b1 + 1); fb.idx[fb.i_cnt++] = b1;
            fb.idx[fb.i_cnt++] = (uint16_t)(b0 + 1); fb.idx[fb.i_cnt++] = (uint16_t)(b0 + 2); fb.idx[fb.i_cnt++] = (uint16_t)(b1 + 2);
            fb.idx[fb.i_cnt++] = (uint16_t)(b0 + 1); fb.idx[fb.i_cnt++] = (uint16_t)(b1 + 2); fb.idx[fb.i_cnt++] = (uint16_t)(b1 + 1);
        }
    }
    fxb_upload(&fb, out);
}

/* Assembly D: Canonical Unit 3D Space-Vector Arrow Parts + Synchronous d/q Reference Dial */
static void build_space_vector_meshes(TwinGpuMesh *out_shaft, TwinGpuMesh *out_head,
                                      TwinGpuMesh *out_hub, TwinGpuMesh *out_dial) {
    MeshBuild mb;
    FxBuild fb;
    V3 white = v3(1.0f, 1.0f, 1.0f);
    int i;

    /* Unit arrow shaft along +Z: z in [0.0 .. 1.0], radius = 1.0 (scaled via mat4_orient_z) */
    mb_init(&mb);
    mb_add_cylinder_axis(&mb, v3(0.0f, 0.0f, 0.0f), v3(0.0f, 0.0f, 1.0f),
                         1.0f, 1.0f, 28, 1, white, 0.82f);
    mb_upload(&mb, out_shaft);

    /* Proportional 3D conical arrowhead along +Z: z in [0.0 .. 1.0], base radius = 1.0 -> tip 0 */
    mb_init(&mb);
    mb_add_cylinder_axis(&mb, v3(0.0f, 0.0f, 0.0f), v3(0.0f, 0.0f, 1.0f),
                         1.0f, 0.001f, 28, 1, white, 0.88f);
    mb_upload(&mb, out_head);

    /* Central airgap vector origin sphere */
    mb_init(&mb);
    mb_add_ellipsoid(&mb, v3(0.0f, 0.0f, 0.0f), 0.036f, 0.036f, 0.036f, 12, 18,
                     v3_hex(0xE2E8F0u), 0.92f);
    mb_upload(&mb, out_hub);

    /* Delicate translucent 3D synchronous current-circle dial at x = 0 (r = 0.55) */
    fxb_init(&fb);
    if (fxb_reserve(&fb, 73 * 2 + 24 * 4, 72 * 6 + 24 * 6)) {
        V3 c_dial = v3_hex(0x38BDF8u);
        for (i = 0; i <= 72; ++i) {
            float a = ((float)i / 72.0f) * TWIN_TWO_PI;
            fxb_push_v(&fb, cyl_x(0.0f, 0.542f, a), c_dial, 0.34f);
            fxb_push_v(&fb, cyl_x(0.0f, 0.556f, a), c_dial, 0.34f);
        }
        for (i = 0; i < 72; ++i) {
            uint16_t a = (uint16_t)(i * 2);
            fb.idx[fb.i_cnt++] = a; fb.idx[fb.i_cnt++] = (uint16_t)(a + 1); fb.idx[fb.i_cnt++] = (uint16_t)(a + 3);
            fb.idx[fb.i_cnt++] = a; fb.idx[fb.i_cnt++] = (uint16_t)(a + 3); fb.idx[fb.i_cnt++] = (uint16_t)(a + 2);
        }
    }
    fxb_upload(&fb, out_dial);
}

/* Assembly E: 3-Phase SiC MOSFET Inverter Power Stage, 3 Half-Bridges, LEDs & Sculpted AC Busbars */
static void build_inverter_meshes(TwinGpuMesh *out_base,
                                  TwinGpuMesh out_mod[3],
                                  TwinGpuMesh out_led[3],
                                  TwinGpuMesh *out_busbars,
                                  TwinGpuMesh *out_pulse) {
    static const float MOD_X[3] = { -1.43f, -1.25f, -1.07f };
    MeshBuild mb;
    V3 c_cold = v3_hex(0x708299u);
    V3 c_cab  = v3_hex(0x18212Fu);
    V3 c_cap  = v3_hex(0x1E3A5Fu);
    V3 c_cu   = v3_hex(0xC87538u);
    V3 c_turq = v3_hex(0x06B6D4u);
    V3 c_pps  = v3_hex(0x1F2937u);
    int p, s;

    /* 1. Liquid-cooled coldplate + DC-link capacitor bank + laminated DC bus plates */
    mb_init(&mb);
    mb_add_box_beveled(&mb, TWIN_INV_X, -0.585f, 0.0f, 0.31f, 0.032f, 0.39f, 0.008f, c_cold, 0.88f);
    /* Coolant inlet/outlet fittings on left face of coldplate */
    mb_add_cylinder_axis(&mb, v3(-1.62f, -0.585f,  0.18f), v3(-1.55f, -0.585f,  0.18f), 0.024f, 0.024f, 18, 1, c_turq, 0.86f);
    mb_add_cylinder_axis(&mb, v3(-1.62f, -0.585f, -0.18f), v3(-1.55f, -0.585f, -0.18f), 0.024f, 0.024f, 18, 1, c_turq, 0.86f);

    /* Rear DC-Link Capacitor Bank Housing + 3 cylindrical film/electrolytic DC capacitors */
    mb_add_box_beveled(&mb, TWIN_INV_X, -0.525f, -0.22f, 0.28f, 0.030f, 0.13f, 0.006f, c_cab, 0.62f);
    for (p = 0; p < 3; ++p) {
        float cx = MOD_X[p];
        mb_add_cylinder_axis(&mb, v3(cx, -0.50f, -0.22f), v3(cx, -0.28f, -0.22f),
                             0.072f, 0.072f, 32, 1, c_cap, 0.78f);
        /* Brushed aluminum capacitor top cap & +VDC/-VDC laminated copper busbar strip */
        mb_add_cylinder_axis(&mb, v3(cx, -0.28f, -0.22f), v3(cx, -0.268f, -0.22f),
                             0.066f, 0.066f, 32, 1, c_cold, 0.92f);
    }
    mb_add_box_beveled(&mb, TWIN_INV_X, -0.355f, -0.11f, 0.27f, 0.007f, 0.045f, 0.002f, c_cu, 0.90f);
    mb_add_box_beveled(&mb, TWIN_INV_X, -0.378f, -0.11f, 0.27f, 0.007f, 0.045f, 0.002f, c_cold, 0.88f);
    mb_upload(&mb, out_base);

    /* 2. Three Discrete Half-Bridge SiC Power Modules (Phase U, V, W) + LED Lightbars */
    for (p = 0; p < 3; ++p) {
        float mx = MOD_X[p];
        mb_init(&mb);
        /* Nickel-plated DBC baseplate + PPS high-voltage half-bridge module body */
        mb_add_box_beveled(&mb, mx, -0.546f, 0.10f, 0.076f, 0.008f, 0.195f, 0.003f, c_cold, 0.92f);
        mb_add_box_beveled(&mb, mx, -0.482f, 0.10f, 0.070f, 0.056f, 0.175f, 0.010f, c_pps,  0.58f);
        /* Gate-driver shield & copper AC output lug */
        mb_add_box_beveled(&mb, mx, -0.420f, 0.04f, 0.054f, 0.008f, 0.085f, 0.003f, v3_hex(0x2D3B4Eu), 0.74f);
        mb_add_box_beveled(&mb, mx, -0.422f, 0.18f, 0.026f, 0.014f, 0.045f, 0.004f, c_cu, 0.90f);
        mb_upload(&mb, &out_mod[p]);

        /* Separate LED Status Lightbar VBO per half-bridge module */
        mb_init(&mb);
        mb_add_box_beveled(&mb, mx, -0.404f, 0.04f, 0.048f, 0.010f, 0.072f, 0.004f,
                           v3(0.95f, 0.98f, 1.00f), 0.70f);
        mb_upload(&mb, &out_led[p]);
    }

    /* 3. Three Sculpted Copper / Insulated 3D AC Busbars (Inverter -> IPMSM Stator) */
    mb_init(&mb);
    for (p = 0; p < 3; ++p) {
        V3 path[16];
        V3 jacket_path[12];
        for (s = 0; s < 16; ++s) {
            path[s] = twin_eval_busbar_bezier(p, (float)s / 15.0f, NULL);
        }
        /* Bare gleaming copper core across full span (exposes copper lugs at both ends) */
        mb_add_tube_path(&mb, path, 16, 0.0165f, 9, 1, c_cu, 0.90f);
        /* Dark automotive HV shielded sleeve over mid-span (t = 0.14 .. 0.86) */
        for (s = 0; s < 12; ++s) {
            float t = 0.14f + 0.72f * ((float)s / 11.0f);
            jacket_path[s] = twin_eval_busbar_bezier(p, t, NULL);
        }
        mb_add_tube_path(&mb, jacket_path, 12, 0.0205f, 9, 1, v3_hex(0x2A3648u), 0.64f);
    }
    mb_upload(&mb, out_busbars);

    /* 4. Reusable Glowing 3D Energy-Flow Pulse Capsule (oriented along busbar tangent at render time) */
    mb_init(&mb);
    mb_add_ellipsoid(&mb, v3(0.0f, 0.0f, 0.0f), 0.028f, 0.028f, 0.052f, 6, 10,
                     v3(1.0f, 1.0f, 1.0f), 0.75f);
    mb_upload(&mb, out_pulse);
}

/* ============================================================================
 * Public Lifecycle API: dash_3d_twin_create / dash_3d_twin_destroy
 * ============================================================================ */
Dash3dTwin *dash_3d_twin_create(void) {
    static const char * const BG_ATTRS[1]  = { "aPos2" };
    static const char * const PBR_ATTRS[4] = { "aPos", "aNrm", "aCol", "aSpec" };
    static const char * const FX_ATTRS[2]  = { "aPos", "aCol4" };
    static const float BG_QUAD[8] = {
        -1.0f, -1.0f,
         1.0f, -1.0f,
        -1.0f,  1.0f,
         1.0f,  1.0f
    };

    Dash3dTwin *tw = (Dash3dTwin *)calloc(1u, sizeof(Dash3dTwin));
    if (!tw) return NULL;

    tw->prog_bg  = twin_link_program(TWIN_BG_VS,  TWIN_BG_FS,  1, BG_ATTRS,  "twin_bg");
    tw->prog_pbr = twin_link_program(TWIN_PBR_VS, TWIN_PBR_FS, 4, PBR_ATTRS, "twin_pbr");
    tw->prog_fx  = twin_link_program(TWIN_FX_VS,  TWIN_FX_FS,  2, FX_ATTRS,  "twin_fx");

    if (!tw->prog_bg || !tw->prog_pbr || !tw->prog_fx) {
        dash_3d_twin_destroy(tw);
        return NULL;
    }

    tw->u_mvp        = glGetUniformLocation(tw->prog_pbr, "uMVP");
    tw->u_model      = glGetUniformLocation(tw->prog_pbr, "uModel");
    tw->u_normal_mat = glGetUniformLocation(tw->prog_pbr, "uNormalMat");
    tw->u_cam_pos    = glGetUniformLocation(tw->prog_pbr, "uCamPos");
    tw->u_tint       = glGetUniformLocation(tw->prog_pbr, "uTint");
    tw->u_emissive   = glGetUniformLocation(tw->prog_pbr, "uEmissive");
    tw->u_alpha      = glGetUniformLocation(tw->prog_pbr, "uAlpha");

    tw->u_fx_mvp     = glGetUniformLocation(tw->prog_fx, "uMVP");
    tw->u_fx_scale   = glGetUniformLocation(tw->prog_fx, "uFxScale");

    glGenBuffers(1, &tw->bg_vbo);
    if (tw->bg_vbo) {
        glBindBuffer(GL_ARRAY_BUFFER, tw->bg_vbo);
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)sizeof(BG_QUAD), BG_QUAD, GL_STATIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }

    /* Pre-bake all 5 3D HIL Digital Twin Assemblies into static VBOs/IBOs */
    build_floor_grid_mesh(&tw->mesh_floor_grid);
    build_bench_static_mesh(&tw->mesh_bench_static);

    build_stator_housing_mesh(&tw->mesh_stator_housing);
    build_coolant_mesh(&tw->mesh_coolant);
    build_stator_core_mesh(&tw->mesh_stator_core);
    build_phase_winding_mesh(&tw->mesh_wind_phase[0], 0);
    build_phase_winding_mesh(&tw->mesh_wind_phase[1], 1);
    build_phase_winding_mesh(&tw->mesh_wind_phase[2], 2);

    build_rotor_shaft_mesh(&tw->mesh_rotor_shaft);
    build_rotor_core_mesh(&tw->mesh_rotor_core);
    build_rotor_magnets_mesh(&tw->mesh_rotor_magnets);
    build_encoder_disc_mesh(&tw->mesh_encoder_disc);
    build_plasma_ring_mesh(&tw->mesh_plasma_ring);

    build_space_vector_meshes(&tw->mesh_arrow_shaft, &tw->mesh_arrow_head,
                              &tw->mesh_arrow_hub,   &tw->mesh_dq_dial);

    build_inverter_meshes(&tw->mesh_inv_base, tw->mesh_inv_mod, tw->mesh_inv_led,
                          &tw->mesh_busbars, &tw->mesh_pulse_node);

    /* Ensure clean GL state after creation */
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glUseProgram(0);

    return tw;
}

void dash_3d_twin_destroy(Dash3dTwin *tw) {
    int i;
    if (!tw) return;

    if (tw->bg_vbo) glDeleteBuffers(1, &tw->bg_vbo);

    gpu_mesh_destroy(&tw->mesh_floor_grid);
    gpu_mesh_destroy(&tw->mesh_bench_static);
    gpu_mesh_destroy(&tw->mesh_stator_housing);
    gpu_mesh_destroy(&tw->mesh_coolant);
    gpu_mesh_destroy(&tw->mesh_stator_core);
    for (i = 0; i < 3; ++i) {
        gpu_mesh_destroy(&tw->mesh_wind_phase[i]);
        gpu_mesh_destroy(&tw->mesh_inv_mod[i]);
        gpu_mesh_destroy(&tw->mesh_inv_led[i]);
    }
    gpu_mesh_destroy(&tw->mesh_rotor_shaft);
    gpu_mesh_destroy(&tw->mesh_rotor_core);
    gpu_mesh_destroy(&tw->mesh_rotor_magnets);
    gpu_mesh_destroy(&tw->mesh_encoder_disc);
    gpu_mesh_destroy(&tw->mesh_plasma_ring);
    gpu_mesh_destroy(&tw->mesh_arrow_shaft);
    gpu_mesh_destroy(&tw->mesh_arrow_head);
    gpu_mesh_destroy(&tw->mesh_arrow_hub);
    gpu_mesh_destroy(&tw->mesh_dq_dial);
    gpu_mesh_destroy(&tw->mesh_inv_base);
    gpu_mesh_destroy(&tw->mesh_busbars);
    gpu_mesh_destroy(&tw->mesh_pulse_node);

    if (tw->prog_bg)  glDeleteProgram(tw->prog_bg);
    if (tw->prog_pbr) glDeleteProgram(tw->prog_pbr);
    if (tw->prog_fx)  glDeleteProgram(tw->prog_fx);

    free(tw);
}

/* ============================================================================
 * Per-Frame Draw Helpers & Live Physics-to-Shader Mappings
 * ============================================================================ */
static void twin_draw_pbr_mesh(const Dash3dTwin *tw, const TwinGpuMesh *m,
                               const float vp_mat[16], const float model_mat[16],
                               V3 tint, V3 emissive, float alpha) {
    float mvp[16];
    float nrm[9];
    const GLsizei stride = (GLsizei)sizeof(TwinVert);

    if (!m->vbo || !m->ibo || m->index_count <= 0) return;

    mat4_mul(mvp, vp_mat, model_mat);
    mat3_normal_from_mat4(nrm, model_mat);

    glUniformMatrix4fv(tw->u_mvp,        1, GL_FALSE, mvp);
    glUniformMatrix4fv(tw->u_model,      1, GL_FALSE, model_mat);
    glUniformMatrix3fv(tw->u_normal_mat, 1, GL_FALSE, nrm);
    glUniform3f(tw->u_tint,     tint.x,     tint.y,     tint.z);
    glUniform3f(tw->u_emissive, emissive.x, emissive.y, emissive.z);
    glUniform1f(tw->u_alpha,    alpha);

    glBindBuffer(GL_ARRAY_BUFFER, m->vbo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m->ibo);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(TwinVert, px));
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(TwinVert, nx));
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(TwinVert, r));
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(TwinVert, spec));

    glDrawElements(GL_TRIANGLES, m->index_count, GL_UNSIGNED_SHORT, (const void *)0);
}

static void twin_draw_fx_mesh(const Dash3dTwin *tw, const TwinGpuMesh *m,
                              const float vp_mat[16], const float model_mat[16],
                              V3 rgb_scale, float alpha_scale) {
    float mvp[16];
    const GLsizei stride = (GLsizei)sizeof(TwinFxVert);

    if (!m->vbo || !m->ibo || m->index_count <= 0) return;
    mat4_mul(mvp, vp_mat, model_mat);

    glUniformMatrix4fv(tw->u_fx_mvp, 1, GL_FALSE, mvp);
    glUniform4f(tw->u_fx_scale, rgb_scale.x, rgb_scale.y, rgb_scale.z, alpha_scale);

    glBindBuffer(GL_ARRAY_BUFFER, m->vbo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m->ibo);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(TwinFxVert, px));
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(TwinFxVert, r));

    glDrawElements(GL_TRIANGLES, m->index_count, GL_UNSIGNED_SHORT, (const void *)0);
}

/* Draw a crisp 3D Space-Vector Arrow (proportional cylinder shaft + unstretched conical head) */
static void twin_draw_arrow_3d(const Dash3dTwin *tw, const float vp_mat[16],
                               float x_plane, float phi_rad, float total_len,
                               float shaft_r, V3 tint, V3 emissive, float alpha) {
    V3 dir       = v3(0.0f, sinf(phi_rad), cosf(phi_rad));
    float h_len  = fminf(shaft_r * 4.4f, total_len * 0.36f);
    float s_len  = fmaxf(total_len - h_len, 0.02f);
    V3 origin    = v3(x_plane, 0.0f, 0.0f);
    V3 head_base = v3_add(origin, v3_scale(dir, s_len));
    float m_shaft[16], m_head[16];

    mat4_orient_z(m_shaft, origin,    dir, shaft_r,        s_len);
    mat4_orient_z(m_head,  head_base, dir, shaft_r * 2.25f, h_len);

    twin_draw_pbr_mesh(tw, &tw->mesh_arrow_shaft, vp_mat, m_shaft, tint, emissive, alpha);
    twin_draw_pbr_mesh(tw, &tw->mesh_arrow_head,  vp_mat, m_head,  tint, emissive, alpha);
}

/* VIS-06 / NN-08 Live 3D NdFeB Magnet Thermal Shader Mapping (25 C .. 160 C) */
static void twin_compute_magnet_thermal(float t_mag_c, int derate_active, float wall_s,
                                        V3 *out_tint, V3 *out_emissive) {
    V3 c_cool = v3_hex(0x7CCEF8u); /* <= 55 C: cool neodymium silver-cyan (#38BDF8 rim) */
    V3 c_warm = v3_hex(0xF59E0Bu); /* ~115 C: warm golden-amber (#F59E0B) */
    V3 c_hot  = v3_hex(0xF43F5Eu); /* >= 155 C: incandescent thermal orange-crimson (#F43F5E) */

    if (t_mag_c <= 55.0f) {
        float u = clampf_tw((t_mag_c - 25.0f) / 30.0f, 0.0f, 1.0f);
        *out_tint     = v3_lerp(v3_hex(0x98B8D0u), c_cool, 0.45f + 0.55f * u);
        *out_emissive = v3_scale(v3_hex(0x38BDF8u), 0.07f + 0.06f * u);
    } else if (t_mag_c <= 115.0f) {
        float u = (t_mag_c - 55.0f) / 60.0f;
        *out_tint     = v3_lerp(c_cool, c_warm, u);
        *out_emissive = v3_lerp(v3_scale(v3_hex(0x38BDF8u), 0.12f),
                                v3_scale(c_warm, 0.34f), u);
    } else {
        float u = clampf_tw((t_mag_c - 115.0f) / 45.0f, 0.0f, 1.0f);
        float glow = 0.36f + 0.78f * u;
        if (derate_active || t_mag_c >= 140.0f) {
            glow += 0.24f + 0.16f * sinf(wall_s * 6.5f);
        }
        *out_tint     = v3_lerp(c_warm, c_hot, u);
        *out_emissive = v3_scale(v3_lerp(v3_hex(0xFB923Cu), c_hot, 0.45f + 0.55f * u), glow);
    }
}

/* Act-Aware Cinematic Engineering Camera Target Presets */
static void twin_camera_preset_for_act(int act_id, V3 *out_target,
                                       float *out_yaw_deg, float *out_pitch_deg, float *out_dist) {
    switch (act_id) {
        case 2:
            /* Act 2: Closer front-quarter cutaway framing (i_d, i_q) swinging into MTPA & FW */
            *out_target    = v3(-0.20f, 0.02f, 0.04f);
            *out_yaw_deg   = -33.0f;
            *out_pitch_deg =  18.5f;
            *out_dist      =   2.02f;
            break;
        case 3:
            /* Act 3: Tight airgap + optical encoder framing showing sensorless HFI Lock-In */
            *out_target    = v3(-0.46f, 0.00f, 0.05f);
            *out_yaw_deg   = -28.0f;
            *out_pitch_deg =  17.0f;
            *out_dist      =   1.78f;
            break;
        case 4:
            /* Act 4: Close cutaway framing on glowing V-shaped NdFeB rotor magnets (140 C derating) */
            *out_target    = v3( 0.04f, 0.09f, 0.10f);
            *out_yaw_deg   = -23.0f;
            *out_pitch_deg =  24.5f;
            *out_dist      =   1.84f;
            break;
        case 5:
            /* Act 5: Centered on 3-phase SiC Inverter half-bridges + AC busbars (crimson fault leg) */
            *out_target    = v3(-0.88f, -0.30f, 0.04f);
            *out_yaw_deg   = -15.0f;
            *out_pitch_deg =  23.5f;
            *out_dist      =   2.18f;
            break;
        case 0:
        case 1:
        case 6:
        default:
            /* Acts 0, 1, 6: Full 3/4 hero view of entire HIL bench (SiC Inverter + IPMSM + Dyno) */
            *out_target    = v3(-0.04f, -0.14f, 0.00f);
            *out_yaw_deg   = -20.5f;
            *out_pitch_deg =  22.0f;
            *out_dist      =   3.38f;
            break;
    }
}

/* ============================================================================
 * Main Real-Time Render Entrypoint
 * ============================================================================ */
void dash_3d_twin_render(Dash3dTwin *tw, const OdeDashState *st,
                         int vp_x, int vp_y, int vp_w, int vp_h,
                         int win_w, int win_h, float dt_s) {
    const OdeDashSnapshot *v;
    int gl_y;
    float dt_c, damp, aspect, aspect_pull, wall_s;
    V3 tgt_goal, cam_pos;
    float yaw_deg_goal, pitch_deg_goal, dist_goal;
    float yaw_eff, pitch_eff, dist_eff;
    float proj[16], view[16], vp_mat[16], m_ident[16], m_rotor[16], m_tmp[16];
    uint32_t fault_mask, safety_stat;
    int sensorless_ghost;
    float phi_d, phi_q, i_mag, i_norm, phi_is, len_is;
    int p;

    if (!tw || !st || vp_w <= 2 || vp_h <= 2 || win_w <= 0 || win_h <= 0) return;
    v = dash_state_view(st);
    if (!v) return;

    dt_c   = clampf_tw(dt_s, 0.0f, 0.12f);
    wall_s = (float)v->wall_time_s;

    /* 1. Advance Smoothed Rotor Angle & Bi-Directional Busbar Energy-Flow Phase
     *    (Freezes deterministically during VIS-16 Synchronous Freeze!) */
    if (!st->frozen) {
        float w_vis = clampf_tw(v->omega_m_rads, -28.0f, 28.0f);
        float p_abs = fabsf(v->p_elec_kw);
        float flow_rate = (0.24f + 1.35f * clampf_tw(p_abs / 85.0f, 0.0f, 1.0f))
                        * ((v->p_elec_kw >= 0.0f) ? 1.0f : -1.0f);

        tw->vis_theta_m = fmodf(tw->vis_theta_m + w_vis * dt_c, TWIN_TWO_PI);
        if (tw->vis_theta_m < 0.0f) tw->vis_theta_m += TWIN_TWO_PI;

        tw->energy_phase = fmodf(tw->energy_phase + flow_rate * dt_c, 1.0f);
        if (tw->energy_phase < 0.0f) tw->energy_phase += 1.0f;
    }

    /* 2. Act-Aware Cinematic Engineering Camera with Exponential Damping & +/-4 deg Breathing Orbit */
    twin_camera_preset_for_act(st->act_id, &tgt_goal, &yaw_deg_goal, &pitch_deg_goal, &dist_goal);
    damp = tw->cam_initialized ? (1.0f - expf(-dt_c * 3.2f)) : 1.0f;
    tw->cam_initialized = 1;

    tw->cam_target = v3_lerp(tw->cam_target, tgt_goal, damp);
    tw->cam_yaw   += (yaw_deg_goal * (TWIN_PI / 180.0f) - tw->cam_yaw) * damp;
    tw->cam_pitch += (pitch_deg_goal * (TWIN_PI / 180.0f) - tw->cam_pitch) * damp;
    tw->cam_dist  += (dist_goal - tw->cam_dist) * damp;

    aspect = (float)vp_w / (float)vp_h;
    /* Smoothly pull back in narrower split-screen viewports (e.g. Mode B 50% split) so nothing crops */
    aspect_pull = (aspect < 1.44f) ? (1.0f + 0.68f * clampf_tw((1.44f - aspect) / 0.62f, 0.0f, 1.0f)) : 1.0f;

    yaw_eff   = tw->cam_yaw   + (4.0f * (TWIN_PI / 180.0f)) * sinf(wall_s * 0.25f);
    pitch_eff = tw->cam_pitch + (1.1f * (TWIN_PI / 180.0f)) * cosf(wall_s * 0.18f);
    dist_eff  = tw->cam_dist  * aspect_pull;

    cam_pos = v3(tw->cam_target.x + dist_eff * cosf(pitch_eff) * sinf(yaw_eff),
                 tw->cam_target.y + dist_eff * sinf(pitch_eff),
                 tw->cam_target.z + dist_eff * cosf(pitch_eff) * cosf(yaw_eff));

    mat4_perspective(proj, 37.0f * (TWIN_PI / 180.0f), aspect, 0.12f, 22.0f);
    mat4_look_at(view, cam_pos, tw->cam_target, v3(0.0f, 1.0f, 0.0f));
    mat4_mul(vp_mat, proj, view);

    mat4_identity(m_ident);
    /* Right-hand rotation around +X: -vis_theta_m advances phi along +Z -> +Y */
    mat4_rot_x(m_rotor, -tw->vis_theta_m);

    /* 3. Scissored Sub-Viewport Setup & Studio Radial Backdrop Quad */
    gl_y = win_h - (vp_y + vp_h);
    glEnable(GL_SCISSOR_TEST);
    glScissor(vp_x, gl_y, vp_w, vp_h);
    glViewport(vp_x, gl_y, vp_w, vp_h);

    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glClear(GL_DEPTH_BUFFER_BIT);

    /* Studio radial gradient backdrop (#05080F -> #0E1A2B) before enabling depth test */
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glUseProgram(tw->prog_bg);
    glBindBuffer(GL_ARRAY_BUFFER, tw->bg_vbo);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * (GLsizei)sizeof(float), (const void *)0);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

    /* 4. Opaque 3D PBR Metallic & Emissive CAD Pass */
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);

    glUseProgram(tw->prog_pbr);
    glUniform3f(tw->u_cam_pos, cam_pos.x, cam_pos.y, cam_pos.z);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glEnableVertexAttribArray(3);

    fault_mask  = st->ctrl.fault_mask | v->fault_mask;
    safety_stat = v->safety_status;
    sensorless_ghost = (st->ctrl.sensorless_en != 0) || ((fault_mask & ODE_FAULT_ENC_LOSS) != 0u);

    /* Assembly A: HIL Dyno Bedplate, Pedestals, Torque Collar & Load Dynamometer */
    twin_draw_pbr_mesh(tw, &tw->mesh_bench_static, vp_mat, m_ident,
                       v3(1.0f, 1.0f, 1.0f), v3(0.0f, 0.0f, 0.0f), 1.0f);

    /* Assembly B: 270-deg Cutaway Finned Stator Jacket, Liquid Coolant, Stator Core & 3-Phase Hairpins */
    twin_draw_pbr_mesh(tw, &tw->mesh_stator_housing, vp_mat, m_ident,
                       v3(1.0f, 1.0f, 1.0f), v3(0.0f, 0.0f, 0.0f), 1.0f);
    {
        float cool_u = clampf_tw((v->t_coolant_c - 35.0f) / 45.0f, 0.0f, 1.0f);
        V3 cool_em = v3_lerp(v3(0.03f, 0.24f, 0.30f), v3(0.06f, 0.36f, 0.38f), cool_u);
        twin_draw_pbr_mesh(tw, &tw->mesh_coolant, vp_mat, m_ident,
                           v3(1.0f, 1.0f, 1.0f), cool_em, 1.0f);
    }
    twin_draw_pbr_mesh(tw, &tw->mesh_stator_core, vp_mat, m_ident,
                       v3(1.0f, 1.0f, 1.0f), v3(0.0f, 0.0f, 0.0f), 1.0f);

    /* Phase U, V, W Copper Hairpins modulated by instantaneous |ia|, |ib|, |ic| & winding temp t_wnd_c */
    {
        float i_phs[3];
        float wnd_th = clampf_tw((v->t_wnd_c - 65.0f) / 95.0f, 0.0f, 1.0f);
        i_phs[0] = clampf_tw(fabsf(v->ia_a) / 310.0f, 0.0f, 1.0f);
        i_phs[1] = clampf_tw(fabsf(v->ib_a) / 310.0f, 0.0f, 1.0f);
        i_phs[2] = clampf_tw(fabsf(v->ic_a) / 310.0f, 0.0f, 1.0f);

        for (p = 0; p < 3; ++p) {
            /* Subtle energetic cyan-copper electromagnetic excitation + thermal copper warmth */
            V3 em_cur = v3_scale(v3(0.18f, 0.46f, 0.56f), i_phs[p] * 0.42f);
            V3 em_th  = v3_scale(v3(0.65f, 0.22f, 0.05f), wnd_th * 0.45f);
            twin_draw_pbr_mesh(tw, &tw->mesh_wind_phase[p], vp_mat, m_ident,
                               v3(1.0f, 1.0f, 1.0f), v3_add(em_cur, em_th), 1.0f);
        }
    }

    /* Assembly C: Spinning 8-Pole Cutaway Rotor, Shaft, Torque Disc & Thermal V-Magnets */
    twin_draw_pbr_mesh(tw, &tw->mesh_rotor_shaft, vp_mat, m_rotor,
                       v3(1.0f, 1.0f, 1.0f), v3(0.0f, 0.0f, 0.0f), 1.0f);
    twin_draw_pbr_mesh(tw, &tw->mesh_rotor_core, vp_mat, m_rotor,
                       v3(1.0f, 1.0f, 1.0f), v3(0.0f, 0.0f, 0.0f), 1.0f);
    {
        V3 mag_tint, mag_em;
        twin_compute_magnet_thermal(v->t_mag_nn_c, v->derate_active, wall_s, &mag_tint, &mag_em);
        twin_draw_pbr_mesh(tw, &tw->mesh_rotor_magnets, vp_mat, m_rotor, mag_tint, mag_em, 1.0f);
    }

    /* Optical Encoder Wheel: opaque crisp emerald/cyan when active; drawn ghosted in blend pass when sensorless */
    if (!sensorless_ghost) {
        float enc_pulse = 0.20f + 0.08f * sinf(wall_s * 5.0f);
        twin_draw_pbr_mesh(tw, &tw->mesh_encoder_disc, vp_mat, m_rotor,
                           v3_hex(0x9EF3E8u), v3_scale(v3_hex(0x2DD4BFu), enc_pulse), 1.0f);
    }

    /* Assembly E: 3-Phase SiC MOSFET Inverter Power Stage, LED Status Lightbars & Bi-Directional Busbars */
    twin_draw_pbr_mesh(tw, &tw->mesh_inv_base, vp_mat, m_ident,
                       v3(1.0f, 1.0f, 1.0f), v3(0.0f, 0.0f, 0.0f), 1.0f);
    twin_draw_pbr_mesh(tw, &tw->mesh_busbars, vp_mat, m_ident,
                       v3(1.0f, 1.0f, 1.0f), v3(0.0f, 0.0f, 0.0f), 1.0f);
    {
        static const uint32_t OPEN_SW_BITS[3] = {
            ODE_FAULT_OPEN_SW_A, ODE_FAULT_OPEN_SW_B, ODE_FAULT_OPEN_SW_C
        };
        float phs_amp[3];
        int global_trip = ((safety_stat & (ODE_STAT_OCP_TRIP | ODE_STAT_WDOG_TRIP)) != 0u);
        int gates_on    = ((safety_stat & ODE_STAT_GATE_ENABLED) != 0u);
        float fast_flash = 0.55f + 0.45f * sinf(wall_s * 11.0f);

        phs_amp[0] = clampf_tw(fabsf(v->ia_a) / 280.0f, 0.0f, 1.0f);
        phs_amp[1] = clampf_tw(fabsf(v->ib_a) / 280.0f, 0.0f, 1.0f);
        phs_amp[2] = clampf_tw(fabsf(v->ic_a) / 280.0f, 0.0f, 1.0f);

        for (p = 0; p < 3; ++p) {
            int leg_open = ((fault_mask & OPEN_SW_BITS[p]) != 0u);
            V3 led_tint, led_em;
            V3 mod_em = v3(0.0f, 0.0f, 0.0f);

            if (global_trip || leg_open) {
                /* Fault Crimson (#F43F5E) pulse on faulted half-bridge leg or OCP/Watchdog trip */
                V3 crim = v3_hex(0xF43F5Eu);
                led_tint = crim;
                led_em   = v3_scale(crim, 0.65f + 0.85f * fast_flash);
                mod_em   = v3_scale(crim, 0.14f * fast_flash);
            } else if (gates_on) {
                /* Healthy & gates enabled: glowing cyan/emerald modulated by phase current amplitude */
                V3 ok_col = v3_lerp(v3_hex(0x2DD4BFu), v3_hex(0x22D3EEu), phs_amp[p]);
                led_tint = ok_col;
                led_em   = v3_scale(ok_col, 0.42f + 0.62f * phs_amp[p]);
            } else {
                /* Clean gate-disabled standby: muted amber */
                V3 stby = v3_hex(0xF59E0Bu);
                led_tint = stby;
                led_em   = v3_scale(stby, 0.22f);
            }

            twin_draw_pbr_mesh(tw, &tw->mesh_inv_mod[p], vp_mat, m_ident,
                               v3(1.0f, 1.0f, 1.0f), mod_em, 1.0f);
            twin_draw_pbr_mesh(tw, &tw->mesh_inv_led[p], vp_mat, m_ident,
                               led_tint, led_em, 1.0f);
        }

        /* Animated 3D Energy-Flow Pulse Nodes gliding along the 3 AC busbars:
         * Motoring (p_elec_kw >= 0): Inverter -> Motor in bright electric cyan (#22D3EE)
         * Regen    (p_elec_kw <  0): Motor -> Inverter in luminous emerald green (#10B981) */
        if (!global_trip && gates_on && fabsf(v->p_elec_kw) > 0.15f) {
            int is_regen = (v->p_elec_kw < 0.0f);
            V3 flow_col  = is_regen ? v3_hex(0x10B981u) : v3_hex(0x22D3EEu);
            float p_str  = 0.48f + 0.72f * clampf_tw(fabsf(v->p_elec_kw) / 80.0f, 0.0f, 1.0f);
            int node;

            for (p = 0; p < 3; ++p) {
                if ((fault_mask & OPEN_SW_BITS[p]) != 0u) continue; /* Open-switch leg carries no AC flow */
                for (node = 0; node < 3; ++node) {
                    float t_bus = fmodf(tw->energy_phase + (float)node / 3.0f + (float)p * 0.11f, 1.0f);
                    float end_fade = sinf(t_bus * TWIN_PI);
                    V3 tang;
                    V3 pos = twin_eval_busbar_bezier(p, t_bus, &tang);
                    float sc = 0.65f + 0.45f * end_fade;
                    mat4_orient_z(m_tmp, pos, tang, sc, sc);
                    twin_draw_pbr_mesh(tw, &tw->mesh_pulse_node, vp_mat, m_tmp,
                                       flow_col, v3_scale(flow_col, p_str * (0.5f + 0.5f * end_fade)), 1.0f);
                }
            }
        }
    }

    /* Assembly D: Live 3D Electromagnetic Space Vectors in the Airgap Plane (x = -0.38)
     * Slow-precessing stroboscopic synchronous d/q frame aligned with front-upper cutaway
     * (+d forward-right, +q upward, -d field-weakening Quadrant II clearly visible in 3D!) */
    {
        float low_spd_blend = expf(-fabsf(v->omega_m_rads) * 0.65f);
        phi_d = (14.0f * (TWIN_PI / 180.0f))
              + (6.0f * (TWIN_PI / 180.0f)) * sinf(wall_s * 0.32f)
              + low_spd_blend * 0.25f * sinf(v->theta_true_rad);
        phi_q = phi_d + TWIN_HALF_PI;

        /* Origin hub at (x = -0.38, y = 0, z = 0) */
        mat4_translate(m_tmp, TWIN_VEC_X, 0.0f, 0.0f);
        twin_draw_pbr_mesh(tw, &tw->mesh_arrow_hub, vp_mat, m_tmp,
                           v3(1.0f, 1.0f, 1.0f), v3(0.08f, 0.16f, 0.24f), 1.0f);

        /* 1. d-Axis Reference Arrow (emerald-teal, length = 0.55) */
        twin_draw_arrow_3d(tw, vp_mat, TWIN_VEC_X, phi_d, 0.55f, 0.0125f,
                           v3_hex(0x2DD4BFu), v3_scale(v3_hex(0x2DD4BFu), 0.36f), 1.0f);

        /* 2. q-Axis Reference Arrow (+90 deg, soft violet-slate, length = 0.55) */
        twin_draw_arrow_3d(tw, vp_mat, TWIN_VEC_X, phi_q, 0.55f, 0.0125f,
                           v3_hex(0xA78BFAu), v3_scale(v3_hex(0xA78BFAu), 0.34f), 1.0f);

        /* 3. Resultant Stator Current Space Vector i_s = (i_d, i_q) in bright electric cyan (#22D3EE) */
        i_mag  = hypotf(v->id_a, v->iq_a);
        i_norm = clampf_tw(i_mag / 360.0f, 0.0f, 1.0f);
        phi_is = phi_d + ((i_mag > 0.25f) ? atan2f(v->iq_a, v->id_a) : TWIN_HALF_PI);
        len_is = 0.18f + 0.58f * i_norm;
        twin_draw_arrow_3d(tw, vp_mat, TWIN_VEC_X - 0.008f, phi_is, len_is, 0.0175f,
                           v3_hex(0x22D3EEu), v3_scale(v3_hex(0x22D3EEu), 0.58f + 0.45f * i_norm), 1.0f);

        /* 4. Sensorless Estimated Rotor Axis theta_est (luminous gold-amber, proves HFI Lock-In!) */
        if (sensorless_ghost || st->act_id == 3) {
            float err_rad = fmodf(v->theta_est_rad - v->theta_true_rad, TWIN_TWO_PI);
            if (err_rad >  TWIN_PI) err_rad -= TWIN_TWO_PI;
            if (err_rad < -TWIN_PI) err_rad += TWIN_TWO_PI;
            twin_draw_arrow_3d(tw, vp_mat, TWIN_VEC_X - 0.016f, phi_d + err_rad, 0.58f, 0.0135f,
                               v3_hex(0xF59E0Bu), v3_scale(v3_hex(0xF59E0Bu), 0.68f), 1.0f);
        }
    }

    /* 5. Translucent & Additive Passes (Depth-tested against solid CAD, depth-write masked) */
    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);

    /* 5a. Ghosted Optical Encoder Wheel when sensorless_en or ODE_FAULT_ENC_LOSS is active (uAlpha = 0.22) */
    if (sensorless_ghost) {
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        twin_draw_pbr_mesh(tw, &tw->mesh_encoder_disc, vp_mat, m_rotor,
                           v3_hex(0x64748Bu), v3(0.03f, 0.07f, 0.11f), 0.22f);
    }

    /* 5b. Switch to FX Shader for Perspective CAD Floor Grid, Azimuth Rings & Velocity Plasma Ring */
    glUseProgram(tw->prog_fx);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);

    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    twin_draw_fx_mesh(tw, &tw->mesh_floor_grid, vp_mat, m_ident, v3(1.0f, 1.0f, 1.0f), 1.0f);

    /* Synchronous d/q current-circle reference dial at x = -0.38 */
    mat4_translate(m_tmp, TWIN_VEC_X + 0.002f, 0.0f, 0.0f);
    twin_draw_fx_mesh(tw, &tw->mesh_dq_dial, vp_mat, m_tmp, v3(1.0f, 1.0f, 1.0f), 0.82f);

    /* Additive Rotational Velocity Plasma Ring around front airgap (scales with |rpm| / 12000) */
    {
        float spd_norm = clampf_tw(fabsf(v->rpm) / 12000.0f, 0.0f, 1.0f);
        if (spd_norm > 0.015f) {
            float m_tr[16], m_sc[16], m_pl[16];
            float r_scale = 0.96f + 0.16f * spd_norm;
            float alpha_p = 0.10f + 0.58f * spd_norm;
            glBlendFunc(GL_SRC_ALPHA, GL_ONE);
            mat4_translate(m_tr, TWIN_MOTOR_X0 - 0.014f, 0.0f, 0.0f);
            mat4_scale(m_sc, 1.0f, r_scale, r_scale);
            mat4_mul(m_tmp, m_tr, m_rotor);
            mat4_mul(m_pl,  m_tmp, m_sc);
            twin_draw_fx_mesh(tw, &tw->mesh_plasma_ring, vp_mat, m_pl,
                              v3(1.0f, 1.0f, 1.0f), alpha_p);
        }
    }

    /* 6. Restore Clean GL State Contract for 2D DashGfx Overlay */
    glDepthMask(GL_TRUE);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glUseProgram(0);
    glViewport(0, 0, win_w, win_h);
}
