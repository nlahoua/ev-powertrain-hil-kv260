// SPDX-License-Identifier: MIT
#ifndef POST_H
#define POST_H

#include <GLES2/gl2.h>
#include "math3d.h"

/*
 * Render configuration shared by the scene and the post-processing chain.
 * Presets: 0 = low (60 fps target), 1 = medium (default), 2 = high.
 */
typedef struct {
    int   use_post;              /* render the scene into an FBO + post chain */
    int   msaa;                  /* requested scene samples (0 or 4) */
    float scale;                 /* internal resolution scale, 0.5 .. 2.0 */
    int   bloom;
    int   rays;
    int   flare;
    int   probe_size;            /* dynamic reflection probe face size */
    int   probe_faces_per_frame; /* 0 = static probe (only full updates) */
    int   rain;                  /* rain streaks in the rainy mood */
    int   shadow_res;            /* baked ground map: long axis texels */
    int   a2c;                   /* alpha-to-coverage on palm fronds (off by default on Mali) */
    int   quality;               /* preset id, informational */
} RenderConfig;

void render_config_preset(RenderConfig *rc, int quality);

typedef struct {
    vec2  sun_uv;          /* sun position in [0,1]^2 of the screen */
    float sun_on;          /* 0..1: visibility * on-screen factor (rays, flare) */
    vec3  ray_col;
    float ray_strength;
    float ray_decay;
    float bloom_k1, bloom_k2, bloom_strength;
    float sat, contrast, vignette;
    vec3  lift, gain;
    float flare_strength;
    float fade;            /* overall display multiplier (0..1, autopilot loop fade) */
} PostParams;

typedef struct {
    RenderConfig cfg;
    int active;          /* 1 = scene renders into scene_fbo */
    int msaa_samples;    /* samples of the scene FBO (0 = none) */
    int has_stencil;     /* the scene target has a stencil buffer */
    int win_w, win_h;
    int sc_w, sc_h;
    int vp_w, vp_h;      /* active scene viewport inside sc_w x sc_h (dynamic res) */
    int q_w, q_h;
    int e_w, e_h;

    int ext_msaa_rtt, ext_discard, ext_packed_ds;

    GLuint scene_fbo, scene_tex, scene_rb_ds, scene_rb_depth;
    GLuint q_fbo[3], q_tex[3];
    GLuint e_fbo[3], e_tex[3];   /* 1/8: bloom ping-pong + sun shafts */
    GLuint noise_tex, flare_tex, black_tex;
    GLuint vbo_tri, vbo_flare;
    GLuint vbo_grid;             /* composite: screen grid, vignette per vertex */
    int grid_verts;

    GLuint p_bright, p_down, p_blur, p_rays, p_combine, p_composite, p_copy, p_flare;
    struct {
        GLint bright_src, bright_texel, bright_uvscale, bright_sun, bright_aspect;
        GLint down_src, down_texel, down_uvscale;
        GLint blur_src, blur_dir;
        GLint rays_src, rays_sun, rays_p;
        GLint comb_l1, comb_l2, comb_rays, comb_k, comb_raycol, comb_texel, comb_uvscale;
        GLint comp_scene, comp_bloom, comp_noise, comp_colm, comp_colo, comp_vig;
        GLint comp_nscale, comp_nofs, comp_sceneuv;
        GLint copy_scene;
        GLint flare_tex;
    } u;
    unsigned frame;
    int dbg_comp_scissor;        /* profiling (OCEAN_SKIP=comp): composite 1x1 only */
    /* optional: before first window draw (DRM: page-flip / free buffer) */
    void (*acquire_window)(void *ctx);
    void *acquire_ctx;
    /* optional: immediately before binding FB 0 while scene_tex is still current */
    void (*before_window)(void *ctx);
    void *before_window_ctx;
} PostFx;

int  post_init(PostFx *p, const RenderConfig *cfg, int win_w, int win_h);
/* Set active scene sub-viewport inside sc_w x sc_h (rel_scale in 0.5..1.0). */
void post_set_dyn_scale(PostFx *p, float rel_scale);
/* Bind the scene render target (FBO or window) and clear it. */
void post_begin_scene(PostFx *p, float clear_r, float clear_g, float clear_b);
/* Run bloom / shafts / composite into the window framebuffer. */
void post_end_scene(PostFx *p, const PostParams *pp);
void post_cleanup(PostFx *p);

/* Tell the driver the depth/stencil of the bound framebuffer need not be stored. */
void post_discard_depth(PostFx *p, int is_window);
/* Same for a user FBO that only has a depth attachment (reflection probe). */
void post_discard_fbo_depth(PostFx *p);

#endif /* POST_H */
