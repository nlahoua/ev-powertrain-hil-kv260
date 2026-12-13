// SPDX-License-Identifier: MIT
#ifndef CAR_MODEL_H
#define CAR_MODEL_H

#include <GLES2/gl2.h>
#include "math3d.h"

typedef struct {
    GLint uMVP;
    GLint uModel;
    GLint uTintColor;
    GLint uTintAmount;
} CarLitLocs;

typedef struct {
    GLint n_uMVP;
    GLint n_uObjOffset;
    GLint n_uTintColor;
    GLint n_uTintAmount;

    GLint g_uMVP;
    GLint g_uAlpha;
    GLint g_uObjOffset;
    GLint g_uTintColor;
    GLint g_uTintAmount;
} CarGlowLocs;

typedef struct {
    GLuint body_vbo;   int body_verts;
    GLuint body_lo_vbo; int body_lo_verts; /* without small parts: far cars, shadows */
    GLuint wheel_vbo;  int wheel_verts;
    GLuint neon_vbo;   int neon_verts;
    GLuint under_vbo;  int under_verts;
    GLuint halo_vbo;   int halo_verts;
    GLuint cone_vbo;   int cone_verts;
    GLuint shadow_vbo; int shadow_verts;
} CarMesh;

void car_lit_locs_init(CarLitLocs *locs, GLuint car_prog);
void car_glow_locs_init(CarGlowLocs *locs, GLuint neon_prog, GLuint glow_prog);

void car_mesh_init(CarMesh *cm);
void car_mesh_cleanup(CarMesh *cm);

/* Model matrix of a car body: T * Ry(yaw) * Rx(pitch) * Rz(roll) * S */
mat4 car_model_matrix(vec3 pos, float yaw, float roll, float pitch, float scale);

/* The CAR program must be bound with its shared uniforms set. lod: low body. */
void car_mesh_draw_lit(const CarMesh *cm, GLuint car_prog, const CarLitLocs *locs,
                       const mat4 *vp, vec3 pos, float yaw, float roll, float pitch,
                       float steer_angle, float wheel_spin,
                       vec3 body_tint, float scale, int draw_wheels, int lod);

/* Soft contact shadow; the GLOW program and blending must be set up by the caller. */
void car_mesh_draw_shadow(const CarMesh *cm, GLuint glow_prog, const CarGlowLocs *locs,
                          const mat4 *vp, vec3 pos, float yaw, float scale, float alpha);

/*
 * Head/tail lights (EMISSIVE program, uEmis set by the caller) followed by
 * the additive halos, headlight ground cones and underglow (GLOW program,
 * TEX_GLOW bound on unit 0). Halos also raise the bloom mask in the target
 * alpha; cones and underglow leave it untouched. Alphas <= 0 skip a layer.
 */
void car_mesh_draw_glow(const CarMesh *cm, GLuint neon_prog, GLuint glow_prog,
                        const CarGlowLocs *locs, const mat4 *vp,
                        vec3 pos, float yaw, float roll, float pitch,
                        int braking, vec3 underglow_col, float under_alpha,
                        float halo_alpha, float cone_alpha,
                        float time_sec, float scale);

#endif /* CAR_MODEL_H */
