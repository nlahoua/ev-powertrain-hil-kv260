// SPDX-License-Identifier: MIT
#ifndef MATH3D_H
#define MATH3D_H
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct { float x, y; } vec2;
typedef struct { float x, y, z; } vec3;
typedef struct { float x, y, z, w; } vec4;
typedef struct { float m[16]; } mat4; /* column-major: m[col*4 + row] */

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

static inline float smoothstepf(float e0, float e1, float x) {
    float d = e1 - e0;
    float t = (fabsf(d) > 1e-8f) ? clampf((x - e0) / d, 0.0f, 1.0f)
                                 : (x >= e1 ? 1.0f : 0.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline vec3 v3(float x, float y, float z) {
    vec3 r = { x, y, z };
    return r;
}

static inline vec3 v3_add(vec3 a, vec3 b) {
    return v3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static inline vec3 v3_sub(vec3 a, vec3 b) {
    return v3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static inline vec3 v3_scale(vec3 a, float s) {
    return v3(a.x * s, a.y * s, a.z * s);
}

static inline float v3_dot(vec3 a, vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline vec3 v3_cross(vec3 a, vec3 b) {
    return v3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

static inline float v3_len(vec3 a) {
    return sqrtf(v3_dot(a, a));
}

static inline vec3 v3_norm(vec3 a) {
    float len = v3_len(a);
    if (len > 1e-8f) {
        return v3_scale(a, 1.0f / len);
    }
    return v3(0.0f, 0.0f, 0.0f);
}

static inline vec3 v3_lerp(vec3 a, vec3 b, float t) {
    return v3(lerpf(a.x, b.x, t), lerpf(a.y, b.y, t), lerpf(a.z, b.z, t));
}

static inline vec3 v3_mul(vec3 a, vec3 b) {
    return v3(a.x * b.x, a.y * b.y, a.z * b.z);
}

static inline vec3 v3_maxs(vec3 a, float s) {
    return v3(a.x > s ? a.x : s, a.y > s ? a.y : s, a.z > s ? a.z : s);
}

static inline float v3_luma(vec3 a) {
    return a.x * 0.2126f + a.y * 0.7152f + a.z * 0.0722f;
}

/* Frustum as 6 planes (a,b,c,d), point inside if a*x+b*y+c*z+d >= 0 */
typedef struct { vec4 p[6]; } Frustum;

static inline mat4 m4_identity(void) {
    mat4 r = {{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    }};
    return r;
}

static inline mat4 m4_mul(mat4 a, mat4 b) {
    mat4 r;
    int col, row, k;
    for (col = 0; col < 4; ++col) {
        for (row = 0; row < 4; ++row) {
            float sum = 0.0f;
            for (k = 0; k < 4; ++k) {
                sum += a.m[k * 4 + row] * b.m[col * 4 + k];
            }
            r.m[col * 4 + row] = sum;
        }
    }
    return r;
}

static inline mat4 m4_perspective(float fov_rad, float aspect, float near_z, float far_z) {
    mat4 r = {{ 0.0f }};
    float half_tan = tanf(fov_rad * 0.5f);
    float f = (fabsf(half_tan) > 1e-8f) ? (1.0f / half_tan) : 1.0f;
    float a = (fabsf(aspect) > 1e-8f) ? aspect : 1.0f;
    float denom = near_z - far_z;
    if (fabsf(denom) < 1e-8f) {
        denom = -1e-8f;
    }
    r.m[0]  = f / a;
    r.m[5]  = f;
    r.m[10] = (far_z + near_z) / denom;
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * far_z * near_z) / denom;
    return r;
}

static inline mat4 m4_lookat(vec3 eye, vec3 center, vec3 up) {
    vec3 f = v3_norm(v3_sub(center, eye));
    vec3 s_raw = v3_cross(f, up);
    if (v3_len(s_raw) < 1e-6f) {
        vec3 alt = (fabsf(f.y) < 0.9f) ? v3(0.0f, 1.0f, 0.0f) : v3(1.0f, 0.0f, 0.0f);
        s_raw = v3_cross(f, alt);
    }
    vec3 s = v3_norm(s_raw);
    vec3 u = v3_cross(s, f);
    mat4 r = m4_identity();
    r.m[0]  = s.x;  r.m[4]  = s.y;  r.m[8]  = s.z;  r.m[12] = -v3_dot(s, eye);
    r.m[1]  = u.x;  r.m[5]  = u.y;  r.m[9]  = u.z;  r.m[13] = -v3_dot(u, eye);
    r.m[2]  = -f.x; r.m[6]  = -f.y; r.m[10] = -f.z; r.m[14] =  v3_dot(f, eye);
    return r;
}

static inline mat4 m4_translate(float x, float y, float z) {
    mat4 r = m4_identity();
    r.m[12] = x;
    r.m[13] = y;
    r.m[14] = z;
    return r;
}

static inline mat4 m4_scale(float x, float y, float z) {
    mat4 r = {{ 0.0f }};
    r.m[0]  = x;
    r.m[5]  = y;
    r.m[10] = z;
    r.m[15] = 1.0f;
    return r;
}

static inline mat4 m4_rotate_x(float a) {
    float c = cosf(a);
    float s = sinf(a);
    mat4 r = m4_identity();
    r.m[5]  =  c;
    r.m[6]  =  s;
    r.m[9]  = -s;
    r.m[10] =  c;
    return r;
}

static inline mat4 m4_rotate_y(float a) {
    float c = cosf(a);
    float s = sinf(a);
    mat4 r = m4_identity();
    r.m[0]  =  c;
    r.m[2]  = -s;
    r.m[8]  =  s;
    r.m[10] =  c;
    return r;
}

static inline mat4 m4_rotate_z(float a) {
    float c = cosf(a);
    float s = sinf(a);
    mat4 r = m4_identity();
    r.m[0] =  c;
    r.m[1] =  s;
    r.m[4] = -s;
    r.m[5] =  c;
    return r;
}

static inline vec3 m4_mul_point(mat4 m, vec3 p) {
    return v3(m.m[0] * p.x + m.m[4] * p.y + m.m[8]  * p.z + m.m[12],
              m.m[1] * p.x + m.m[5] * p.y + m.m[9]  * p.z + m.m[13],
              m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14]);
}

static inline vec4 m4_mul_v4(mat4 m, vec4 p) {
    vec4 r;
    r.x = m.m[0] * p.x + m.m[4] * p.y + m.m[8]  * p.z + m.m[12] * p.w;
    r.y = m.m[1] * p.x + m.m[5] * p.y + m.m[9]  * p.z + m.m[13] * p.w;
    r.z = m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14] * p.w;
    r.w = m.m[3] * p.x + m.m[7] * p.y + m.m[11] * p.z + m.m[15] * p.w;
    return r;
}

/* Gribb/Hartmann plane extraction from a column-major view-projection matrix */
static inline Frustum frustum_from_vp(mat4 vp) {
    Frustum f;
    const float *m = vp.m;
    float rows[4][4];
    int i, k;
    for (i = 0; i < 4; ++i) {
        for (k = 0; k < 4; ++k) rows[i][k] = m[k * 4 + i];
    }
    for (i = 0; i < 3; ++i) {
        f.p[i * 2 + 0].x = rows[3][0] + rows[i][0];
        f.p[i * 2 + 0].y = rows[3][1] + rows[i][1];
        f.p[i * 2 + 0].z = rows[3][2] + rows[i][2];
        f.p[i * 2 + 0].w = rows[3][3] + rows[i][3];
        f.p[i * 2 + 1].x = rows[3][0] - rows[i][0];
        f.p[i * 2 + 1].y = rows[3][1] - rows[i][1];
        f.p[i * 2 + 1].z = rows[3][2] - rows[i][2];
        f.p[i * 2 + 1].w = rows[3][3] - rows[i][3];
    }
    return f;
}

static inline int frustum_test_aabb(const Frustum *f, vec3 mn, vec3 mx) {
    int i;
    for (i = 0; i < 6; ++i) {
        const vec4 *pl = &f->p[i];
        float px = pl->x >= 0.0f ? mx.x : mn.x;
        float py = pl->y >= 0.0f ? mx.y : mn.y;
        float pz = pl->z >= 0.0f ? mx.z : mn.z;
        if (pl->x * px + pl->y * py + pl->z * pz + pl->w < 0.0f) return 0;
    }
    return 1;
}

#endif
