// SPDX-License-Identifier: MIT
#include "post.h"
#define SHADERS_INCLUDE_POST
#include "shaders.h"

/* gbm.h first: without it libMali's eglplatform.h pulls in the X11 headers */
#include <gbm.h>
#include <EGL/egl.h>
#include <GLES2/gl2ext.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef GL_DEPTH24_STENCIL8_OES
#define GL_DEPTH24_STENCIL8_OES 0x88F0
#endif
#ifndef GL_COLOR_EXT
#define GL_COLOR_EXT   0x1800
#define GL_DEPTH_EXT   0x1801
#define GL_STENCIL_EXT 0x1802
#endif

typedef void (GL_APIENTRY *pfn_fbtex2d_ms)(GLenum, GLenum, GLenum, GLuint, GLint, GLsizei);
typedef void (GL_APIENTRY *pfn_rbstorage_ms)(GLenum, GLsizei, GLenum, GLsizei, GLsizei);
typedef void (GL_APIENTRY *pfn_discard_fb)(GLenum, GLsizei, const GLenum *);

static pfn_fbtex2d_ms   s_fbtex2d_ms;
static pfn_rbstorage_ms s_rbstorage_ms;
static pfn_discard_fb   s_discard_fb;

void render_config_preset(RenderConfig *rc, int quality) {
    memset(rc, 0, sizeof(*rc));
    rc->quality = quality;
    rc->use_post = 1;
    rc->rain = 1;
    rc->bloom = 1;
    /* rc->a2c stays 0 by default (Mali driver renders sparse fronds with A2C) */
    switch (quality) {
        case 0:
            rc->msaa = 0;
            rc->scale = 0.75f;
            rc->rays = 0;
            rc->flare = 0;
            rc->probe_size = 64;
            rc->probe_faces_per_frame = 1;
            rc->shadow_res = 1024;
            break;
        case 2:
            rc->msaa = 4;
            rc->scale = 1.0f;
            rc->rays = 1;
            rc->flare = 1;
            rc->probe_size = 128;
            rc->probe_faces_per_frame = 2;
            rc->shadow_res = 2048;
            break;
        default:
            rc->msaa = 4;
            rc->scale = 1.0f;
            rc->rays = 1;
            rc->flare = 1;
            rc->probe_size = 128;
            rc->probe_faces_per_frame = 1;
            rc->shadow_res = 2048;
            break;
    }
}

static int has_ext(const char *exts, const char *name) {
    if (!exts || !name) return 0;
    size_t n = strlen(name);
    const char *p = exts;
    while ((p = strstr(p, name)) != NULL) {
        if ((p == exts || p[-1] == ' ') && (p[n] == ' ' || p[n] == '\0')) return 1;
        p += n;
    }
    return 0;
}

static GLuint make_tex(int w, int h, GLenum filter, GLenum wrap, const void *data) {
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, (GLint)filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, (GLint)filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, (GLint)wrap);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, (GLint)wrap);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    return t;
}

static GLuint make_color_fbo(GLuint tex) {
    GLuint fbo = 0;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glDeleteFramebuffers(1, &fbo);
        return 0;
    }
    return fbo;
}

static void destroy_scene_target(PostFx *p) {
    if (p->scene_fbo) glDeleteFramebuffers(1, &p->scene_fbo);
    if (p->scene_tex) glDeleteTextures(1, &p->scene_tex);
    if (p->scene_rb_ds) glDeleteRenderbuffers(1, &p->scene_rb_ds);
    if (p->scene_rb_depth) glDeleteRenderbuffers(1, &p->scene_rb_depth);
    p->scene_fbo = p->scene_tex = p->scene_rb_ds = p->scene_rb_depth = 0;
}

static int create_scene_target(PostFx *p, int samples) {
    const int w = p->sc_w, h = p->sc_h;
    p->scene_tex = make_tex(w, h, GL_LINEAR, GL_CLAMP_TO_EDGE, NULL);
    glGenFramebuffers(1, &p->scene_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, p->scene_fbo);
    if (samples > 0) {
        s_fbtex2d_ms(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, p->scene_tex, 0, samples);
    } else {
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, p->scene_tex, 0);
    }

    p->has_stencil = 0;
    if (p->ext_packed_ds) {
        glGenRenderbuffers(1, &p->scene_rb_ds);
        glBindRenderbuffer(GL_RENDERBUFFER, p->scene_rb_ds);
        if (samples > 0) s_rbstorage_ms(GL_RENDERBUFFER, samples, GL_DEPTH24_STENCIL8_OES, w, h);
        else             glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8_OES, w, h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, p->scene_rb_ds);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_STENCIL_ATTACHMENT, GL_RENDERBUFFER, p->scene_rb_ds);
        p->has_stencil = 1;
    } else {
        glGenRenderbuffers(1, &p->scene_rb_depth);
        glBindRenderbuffer(GL_RENDERBUFFER, p->scene_rb_depth);
        if (samples > 0) s_rbstorage_ms(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT16, w, h);
        else             glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT16, w, h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, p->scene_rb_depth);
    }
    glBindRenderbuffer(GL_RENDERBUFFER, 0);

    GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (st != GL_FRAMEBUFFER_COMPLETE) {
        fprintf(stderr, "[post] scene FBO %dx%d (%d samples) incomplete: 0x%04x\n", w, h, samples, st);
        destroy_scene_target(p);
        return -1;
    }
    p->msaa_samples = samples;
    return 0;
}

static GLuint build_noise_tex(void) {
    const int N = 64;
    unsigned char *buf = (unsigned char *)malloc((size_t)N * N * 4);
    if (!buf) return 0;
    uint32_t s = 0x9E3779B9u;
    for (int i = 0; i < N * N * 4; ++i) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        buf[i] = (unsigned char)(s >> 24);
    }
    GLuint t = make_tex(N, N, GL_NEAREST, GL_REPEAT, buf);
    free(buf);
    return t;
}

static GLuint build_flare_tex(void) {
    const int N = 64;
    unsigned char *buf = (unsigned char *)malloc((size_t)N * N * 4);
    if (!buf) return 0;
    for (int y = 0; y < N; ++y) {
        for (int x = 0; x < N; ++x) {
            float fx = ((float)x + 0.5f) / (float)N * 2.0f - 1.0f;
            float fy = ((float)y + 0.5f) / (float)N * 2.0f - 1.0f;
            float r = sqrtf(fx * fx + fy * fy);
            /*
             * Hexagonal aperture ghost: soft-edged, slightly brighter towards
             * the edge, only a faint rim (a strong rim reads as a hollow sun).
             */
            float a = atan2f(fy, fx);
            float hex = cosf((float)M_PI / 6.0f) /
                        cosf(fmodf(a + (float)M_PI * 2.0f, (float)M_PI / 3.0f) - (float)M_PI / 6.0f);
            float rr = r / hex;
            float disc = smoothstepf(1.0f, 0.45f, rr);
            float rim = expf(-(rr - 0.82f) * (rr - 0.82f) * 35.0f) * 0.10f * smoothstepf(1.0f, 0.85f, rr);
            float v = clampf(disc * (0.50f + 0.35f * rr * rr) * 0.65f + rim, 0.0f, 1.0f);
            int i = (y * N + x) * 4;
            buf[i + 0] = buf[i + 1] = buf[i + 2] = 255;
            buf[i + 3] = (unsigned char)(v * 255.0f + 0.5f);
        }
    }
    GLuint t = make_tex(N, N, GL_LINEAR, GL_CLAMP_TO_EDGE, buf);
    free(buf);
    return t;
}

static void bind_tri(PostFx *p) {
    glBindBuffer(GL_ARRAY_BUFFER, p->vbo_tri);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (const void *)0);
}

int post_init(PostFx *p, const RenderConfig *cfg, int win_w, int win_h) {
    memset(p, 0, sizeof(*p));
    p->cfg = *cfg;
    p->win_w = win_w;
    p->win_h = win_h;

    const char *exts = (const char *)glGetString(GL_EXTENSIONS);
    p->ext_msaa_rtt  = has_ext(exts, "GL_EXT_multisampled_render_to_texture");
    p->ext_discard   = has_ext(exts, "GL_EXT_discard_framebuffer");
    p->ext_packed_ds = has_ext(exts, "GL_OES_packed_depth_stencil");
    if (p->ext_msaa_rtt) {
        s_fbtex2d_ms = (pfn_fbtex2d_ms)eglGetProcAddress("glFramebufferTexture2DMultisampleEXT");
        s_rbstorage_ms = (pfn_rbstorage_ms)eglGetProcAddress("glRenderbufferStorageMultisampleEXT");
        if (!s_fbtex2d_ms || !s_rbstorage_ms) p->ext_msaa_rtt = 0;
    }
    if (p->ext_discard) {
        s_discard_fb = (pfn_discard_fb)eglGetProcAddress("glDiscardFramebufferEXT");
        if (!s_discard_fb) p->ext_discard = 0;
    }
    printf("[post] GL_VENDOR=%s GL_RENDERER=%s\n",
           (const char *)glGetString(GL_VENDOR), (const char *)glGetString(GL_RENDERER));
    printf("[post] ext: msaa_rtt=%d discard=%d packed_depth_stencil=%d\n",
           p->ext_msaa_rtt, p->ext_discard, p->ext_packed_ds);

    /* Fullscreen triangle */
    static const float tri[9] = { -1.0f, -1.0f, 0.0f,  3.0f, -1.0f, 0.0f,  -1.0f, 3.0f, 0.0f };
    glGenBuffers(1, &p->vbo_tri);
    glBindBuffer(GL_ARRAY_BUFFER, p->vbo_tri);
    glBufferData(GL_ARRAY_BUFFER, sizeof(tri), tri, GL_STATIC_DRAW);
    glGenBuffers(1, &p->vbo_flare);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    if (!cfg->use_post) {
        p->active = 0;
        p->has_stencil = 1; /* window surface: EGL config has stencil */
        printf("[post] disabled (direct rendering)\n");
        return 0;
    }

    float sc = cfg->scale;
    if (sc < 0.25f) sc = 0.25f;
    if (sc > 2.0f) sc = 2.0f;
    GLint max_rb = 2048, max_tex = 2048;
    glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &max_rb);
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_tex);
    int lim = max_rb < max_tex ? max_rb : max_tex;
    p->sc_w = (int)((float)win_w * sc + 0.5f);
    p->sc_h = (int)((float)win_h * sc + 0.5f);
    if (p->sc_w > lim) p->sc_w = lim;
    if (p->sc_h > lim) p->sc_h = lim;
    if (p->sc_w < 64) p->sc_w = 64;
    if (p->sc_h < 64) p->sc_h = 64;
    p->vp_w = p->sc_w;
    p->vp_h = p->sc_h;

    int samples = (cfg->msaa > 0 && p->ext_msaa_rtt) ? cfg->msaa : 0;
    if (create_scene_target(p, samples) != 0) {
        if (samples == 0 || create_scene_target(p, 0) != 0) {
            fprintf(stderr, "[post] no usable scene FBO - falling back to direct rendering\n");
            p->active = 0;
            p->has_stencil = 1;
            return 0;
        }
    }

    p->q_w = win_w / 4 > 8 ? win_w / 4 : 8;
    p->q_h = win_h / 4 > 8 ? win_h / 4 : 8;
    p->e_w = p->q_w / 2 > 4 ? p->q_w / 2 : 4;
    p->e_h = p->q_h / 2 > 4 ? p->q_h / 2 : 4;
    for (int i = 0; i < 3; ++i) {
        p->q_tex[i] = make_tex(p->q_w, p->q_h, GL_LINEAR, GL_CLAMP_TO_EDGE, NULL);
        p->q_fbo[i] = make_color_fbo(p->q_tex[i]);
    }
    for (int i = 0; i < 3; ++i) {
        p->e_tex[i] = make_tex(p->e_w, p->e_h, GL_LINEAR, GL_CLAMP_TO_EDGE, NULL);
        p->e_fbo[i] = make_color_fbo(p->e_tex[i]);
    }
    p->noise_tex = build_noise_tex();
    p->flare_tex = build_flare_tex();
    {
        static const unsigned char black[4] = { 0, 0, 0, 255 };
        p->black_tex = make_tex(1, 1, GL_NEAREST, GL_CLAMP_TO_EDGE, black);
    }

    /* composite grid: 16 x 9 cells keep the per-vertex vignette within 1/255 */
    {
        enum { GX = 16, GY = 9 };
        float *g = (float *)malloc(sizeof(float) * 3 * 6 * GX * GY);
        if (g) {
            int n = 0;
            for (int y = 0; y < GY; ++y) {
                for (int x = 0; x < GX; ++x) {
                    float x0 = (float)x / GX * 2.0f - 1.0f, x1 = (float)(x + 1) / GX * 2.0f - 1.0f;
                    float y0 = (float)y / GY * 2.0f - 1.0f, y1 = (float)(y + 1) / GY * 2.0f - 1.0f;
                    const float q[6][2] = { { x0, y0 }, { x1, y0 }, { x1, y1 },
                                            { x0, y0 }, { x1, y1 }, { x0, y1 } };
                    for (int k = 0; k < 6; ++k) {
                        g[n * 3 + 0] = q[k][0];
                        g[n * 3 + 1] = q[k][1];
                        g[n * 3 + 2] = 0.0f;
                        ++n;
                    }
                }
            }
            glGenBuffers(1, &p->vbo_grid);
            glBindBuffer(GL_ARRAY_BUFFER, p->vbo_grid);
            glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(float) * 3 * (size_t)n), g, GL_STATIC_DRAW);
            glBindBuffer(GL_ARRAY_BUFFER, 0);
            p->grid_verts = n;
            free(g);
        }
    }

    p->p_bright    = shader_build_program(DOWN_VS, DOWN_BRIGHT_FS, "POST_BRIGHT");
    p->p_down      = shader_build_program(DOWN_VS, DOWN_FS, "POST_DOWN");
    p->p_blur      = shader_build_program(BLUR_VS, BLUR_FS, "POST_BLUR");
    p->p_rays      = shader_build_program(POST_VS, RAYS_FS, "POST_RAYS");
    p->p_combine   = shader_build_program(DOWN_VS, COMBINE_FS, "POST_COMBINE");
    p->p_composite = shader_build_program_defs(COMPOSITE_VS, COMPOSITE_FS,
                                               cfg->quality >= 2 ? "#define GRAIN 1\n" : NULL,
                                               "POST_COMPOSITE");
    p->p_copy      = shader_build_program(POST_VS, COPY_FS, "POST_COPY");
    p->p_flare     = shader_build_program(FLARE_VS, FLARE_FS, "POST_FLARE");

    int bloom_ok = p->p_bright && p->p_down && p->p_blur && p->p_combine && p->p_rays &&
                   p->q_fbo[0] && p->q_fbo[1] && p->q_fbo[2] &&
                   p->e_fbo[0] && p->e_fbo[1] && p->e_fbo[2];
    if (!p->p_composite || !p->p_copy || !p->vbo_grid || !p->black_tex) {
        fprintf(stderr, "[post] composite shader failed - falling back to direct rendering\n");
        post_cleanup(p);
        p->cfg = *cfg;
        p->win_w = win_w;
        p->win_h = win_h;
        glGenBuffers(1, &p->vbo_tri);
        glBindBuffer(GL_ARRAY_BUFFER, p->vbo_tri);
        glBufferData(GL_ARRAY_BUFFER, sizeof(tri), tri, GL_STATIC_DRAW);
        glGenBuffers(1, &p->vbo_flare);
        p->active = 0;
        p->has_stencil = 1;
        return 0;
    }
    if (!bloom_ok) {
        fprintf(stderr, "[post] bloom chain unavailable - grading only\n");
        p->cfg.bloom = 0;
        p->cfg.rays = 0;
    }
    if (!p->p_flare) p->cfg.flare = 0;

    p->u.bright_src    = glGetUniformLocation(p->p_bright, "uSrc");
    p->u.bright_texel  = glGetUniformLocation(p->p_bright, "uTexel");
    p->u.bright_uvscale= glGetUniformLocation(p->p_bright, "uUVScale");
    p->u.bright_sun    = glGetUniformLocation(p->p_bright, "uSunUV");
    p->u.bright_aspect = glGetUniformLocation(p->p_bright, "uAspect");
    p->u.down_src      = glGetUniformLocation(p->p_down, "uSrc");
    p->u.down_texel    = glGetUniformLocation(p->p_down, "uTexel");
    p->u.down_uvscale  = glGetUniformLocation(p->p_down, "uUVScale");
    p->u.blur_src      = glGetUniformLocation(p->p_blur, "uSrc");
    p->u.blur_dir      = glGetUniformLocation(p->p_blur, "uDir");
    p->u.rays_src      = glGetUniformLocation(p->p_rays, "uSrc");
    p->u.rays_sun      = glGetUniformLocation(p->p_rays, "uSunUV");
    p->u.rays_p        = glGetUniformLocation(p->p_rays, "uRayP");
    p->u.comb_l1       = glGetUniformLocation(p->p_combine, "uL1");
    p->u.comb_l2       = glGetUniformLocation(p->p_combine, "uL2");
    p->u.comb_rays     = glGetUniformLocation(p->p_combine, "uRays");
    p->u.comb_k        = glGetUniformLocation(p->p_combine, "uK");
    p->u.comb_raycol   = glGetUniformLocation(p->p_combine, "uRayCol");
    p->u.comb_texel    = glGetUniformLocation(p->p_combine, "uTexel");
    p->u.comb_uvscale  = glGetUniformLocation(p->p_combine, "uUVScale");
    p->u.comp_scene    = glGetUniformLocation(p->p_composite, "uScene");
    p->u.comp_bloom    = glGetUniformLocation(p->p_composite, "uBloom");
    p->u.comp_noise    = glGetUniformLocation(p->p_composite, "uNoise");
    p->u.comp_colm     = glGetUniformLocation(p->p_composite, "uColM");
    p->u.comp_colo     = glGetUniformLocation(p->p_composite, "uColO");
    p->u.comp_vig      = glGetUniformLocation(p->p_composite, "uVig");
    p->u.comp_nscale   = glGetUniformLocation(p->p_composite, "uNoiseScale");
    p->u.comp_nofs     = glGetUniformLocation(p->p_composite, "uNoiseOfs");
    p->u.comp_sceneuv  = glGetUniformLocation(p->p_composite, "uSceneUV");
    p->u.copy_scene    = glGetUniformLocation(p->p_copy, "uScene");
    p->u.flare_tex     = glGetUniformLocation(p->p_flare, "uTex");

    p->active = 1;
    printf("[post] scene target %dx%d, %d samples, stencil=%d, bloom %dx%d / %dx%d\n",
           p->sc_w, p->sc_h, p->msaa_samples, p->has_stencil, p->q_w, p->q_h, p->e_w, p->e_h);
    return 0;
}

void post_set_dyn_scale(PostFx *p, float rel_scale) {
    if (!p || !p->active) return;
    if (rel_scale >= 0.999f) {
        p->vp_w = p->sc_w;
        p->vp_h = p->sc_h;
        return;
    }
    rel_scale = clampf(rel_scale, 0.5f, 1.0f);
    int w = ((int)roundf((float)p->sc_w * rel_scale) + 8) & ~15;
    int h = ((int)roundf((float)p->sc_h * rel_scale) + 1) & ~1;
    if (w < 64) w = 64;
    if (h < 64) h = 64;
    if (w > p->sc_w) w = p->sc_w;
    if (h > p->sc_h) h = p->sc_h;
    p->vp_w = w;
    p->vp_h = h;
}

void post_discard_depth(PostFx *p, int is_window) {
    if (!p->ext_discard || !s_discard_fb) return;
    if (is_window) {
        static const GLenum att[2] = { GL_DEPTH_EXT, GL_STENCIL_EXT };
        s_discard_fb(GL_FRAMEBUFFER, 2, att);
    } else {
        static const GLenum att[2] = { GL_DEPTH_ATTACHMENT, GL_STENCIL_ATTACHMENT };
        s_discard_fb(GL_FRAMEBUFFER, p->has_stencil ? 2 : 1, att);
    }
}

void post_discard_fbo_depth(PostFx *p) {
    if (!p->ext_discard || !s_discard_fb) return;
    static const GLenum att[1] = { GL_DEPTH_ATTACHMENT };
    s_discard_fb(GL_FRAMEBUFFER, 1, att);
}

static void acquire_window(PostFx *p) {
    if (p->acquire_window) {
        glFlush();   /* FBO work executes on the GPU while waiting for the page-flip */
        p->acquire_window(p->acquire_ctx);
    }
}

void post_begin_scene(PostFx *p, float r, float g, float b) {
    if (p->active) {
        glBindFramebuffer(GL_FRAMEBUFFER, p->scene_fbo);
        glViewport(0, 0, p->sc_w, p->sc_h);
    } else {
        acquire_window(p);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, p->win_w, p->win_h);
    }
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glStencilMask(0xFF);
    glClearColor(r, g, b, p->active ? 0.0f : 1.0f);
    glClearDepthf(1.0f);
    glClearStencil(0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    if (p->active && (p->vp_w != p->sc_w || p->vp_h != p->sc_h)) {
        glViewport(0, 0, p->vp_w, p->vp_h);
    }
    if (!p->active) glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_FALSE);
}

static void pass_target(GLuint fbo, int w, int h) {
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glViewport(0, 0, w, h);
    glClear(GL_COLOR_BUFFER_BIT);
}

static void draw_flares(PostFx *p, const PostParams *pp) {
    /* ghosts along the sun - centre axis; none close to the sun itself */
    static const struct { float t, size, r, g, b, a; } ghosts[7] = {
        { 0.48f, 0.030f, 1.00f, 0.80f, 0.55f, 0.16f },
        { 0.64f, 0.070f, 0.55f, 0.85f, 1.00f, 0.08f },
        { 0.86f, 0.024f, 1.00f, 0.60f, 0.85f, 0.15f },
        { 1.18f, 0.130f, 0.45f, 0.75f, 1.00f, 0.05f },
        { 1.42f, 0.050f, 1.00f, 0.85f, 0.55f, 0.10f },
        { 1.80f, 0.190f, 0.85f, 0.60f, 1.00f, 0.035f },
        { 2.10f, 0.085f, 0.60f, 1.00f, 0.75f, 0.05f }
    };
    float k = pp->flare_strength * pp->sun_on * clampf(pp->fade, 0.0f, 1.0f);
    if (!p->cfg.flare || !p->p_flare || k <= 0.01f) return;

    float sx = pp->sun_uv.x * 2.0f - 1.0f;
    float sy = pp->sun_uv.y * 2.0f - 1.0f;
    float inv_aspect = (float)p->win_h / (float)p->win_w;
    Vertex quads[7 * 6];
    int n = 0;
    for (int i = 0; i < 7; ++i) {
        float cx = sx * (1.0f - ghosts[i].t);
        float cy = sy * (1.0f - ghosts[i].t);
        float hy = ghosts[i].size;
        float hx = hy * inv_aspect;
        float a = ghosts[i].a * k;
        const float px[4] = { cx - hx, cx + hx, cx + hx, cx - hx };
        const float py[4] = { cy - hy, cy - hy, cy + hy, cy + hy };
        const float tu[4] = { 0.0f, 1.0f, 1.0f, 0.0f };
        const float tv[4] = { 0.0f, 0.0f, 1.0f, 1.0f };
        static const int idx[6] = { 0, 1, 2, 0, 2, 3 };
        for (int j = 0; j < 6; ++j) {
            Vertex *v = &quads[n++];
            int c = idx[j];
            v->px = px[c]; v->py = py[c]; v->pz = 0.0f;
            v->nx = 0.0f; v->ny = 0.0f; v->nz = 1.0f;
            v->u = tu[c]; v->v = tv[c];
            v->r = ghosts[i].r; v->g = ghosts[i].g; v->b = ghosts[i].b; v->a = a;
        }
    }
    glUseProgram(p->p_flare);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, p->flare_tex);
    glUniform1i(p->u.flare_tex, 0);
    glBindBuffer(GL_ARRAY_BUFFER, p->vbo_flare);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(Vertex) * (size_t)n), quads, GL_STREAM_DRAW);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, px));
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, u));
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, r));
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glDrawArrays(GL_TRIANGLES, 0, n);
    glDisable(GL_BLEND);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
}

void post_end_scene(PostFx *p, const PostParams *pp) {
    if (!p->active) {
        post_discard_depth(p, 1);
        return;
    }
    post_discard_depth(p, 0);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
    glDepthMask(GL_FALSE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    bind_tri(p);

    int do_bloom = p->cfg.bloom && pp->bloom_strength > 0.001f;
    int do_rays = do_bloom && p->cfg.rays && pp->ray_strength * pp->sun_on > 0.01f;
    GLuint bloom_tex = p->scene_tex;

    if (do_bloom) {
        float u_sc = (float)p->vp_w / (float)p->sc_w;
        float v_sc = (float)p->vp_h / (float)p->sc_h;
        float fx = (float)p->vp_w / (float)p->q_w;
        float fy = (float)p->vp_h / (float)p->q_h;

        /* bright pass scene -> q0 (1/4) */
        pass_target(p->q_fbo[0], p->q_w, p->q_h);
        glUseProgram(p->p_bright);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, p->scene_tex);
        glUniform1i(p->u.bright_src, 0);
        glUniform2f(p->u.bright_texel, fx * 0.25f / (float)p->sc_w, fy * 0.25f / (float)p->sc_h);
        if (p->u.bright_uvscale >= 0) glUniform2f(p->u.bright_uvscale, u_sc, v_sc);
        glUniform2f(p->u.bright_sun, pp->sun_uv.x, pp->sun_uv.y);
        glUniform2f(p->u.bright_aspect, (float)p->win_w / (float)p->win_h, 1.0f);
        glDrawArrays(GL_TRIANGLES, 0, 3);

        /* sun shafts q0.a -> e2 (1/8: the radial blur is soft anyway) */
        if (do_rays) {
            pass_target(p->e_fbo[2], p->e_w, p->e_h);
            glUseProgram(p->p_rays);
            glBindTexture(GL_TEXTURE_2D, p->q_tex[0]);
            glUniform1i(p->u.rays_src, 0);
            glUniform2f(p->u.rays_sun, pp->sun_uv.x, pp->sun_uv.y);
            glUniform4f(p->u.rays_p, 1.0f / 15.0f, pp->ray_decay, pp->ray_strength * pp->sun_on / 14.0f, 0.0f);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }

        /* down to 1/8 (4x4 box) + blur; the 1/4 level is only softened in the
           combine pass, which saves two full passes */
        pass_target(p->e_fbo[0], p->e_w, p->e_h);
        glUseProgram(p->p_down);
        glBindTexture(GL_TEXTURE_2D, p->q_tex[0]);
        glUniform1i(p->u.down_src, 0);
        glUniform2f(p->u.down_texel, 1.0f / (float)p->q_w, 1.0f / (float)p->q_h);
        if (p->u.down_uvscale >= 0) glUniform2f(p->u.down_uvscale, 1.0f, 1.0f);
        glDrawArrays(GL_TRIANGLES, 0, 3);

        glUseProgram(p->p_blur);
        glUniform1i(p->u.blur_src, 0);
        pass_target(p->e_fbo[1], p->e_w, p->e_h);
        glBindTexture(GL_TEXTURE_2D, p->e_tex[0]);
        glUniform2f(p->u.blur_dir, 1.0f / (float)p->e_w, 0.0f);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        pass_target(p->e_fbo[0], p->e_w, p->e_h);
        glBindTexture(GL_TEXTURE_2D, p->e_tex[1]);
        glUniform2f(p->u.blur_dir, 0.0f, 1.0f / (float)p->e_h);
        glDrawArrays(GL_TRIANGLES, 0, 3);

        /* combine -> q1, the bloom strength is applied here (RGBA8 clamps at 1) */
        pass_target(p->q_fbo[1], p->q_w, p->q_h);
        glUseProgram(p->p_combine);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, p->q_tex[0]);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, p->e_tex[0]);
        glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, do_rays ? p->e_tex[2] : p->q_tex[0]);
        glUniform1i(p->u.comb_l1, 0);
        glUniform1i(p->u.comb_l2, 1);
        glUniform1i(p->u.comb_rays, 2);
        glUniform2f(p->u.comb_texel, 0.5f / (float)p->q_w, 0.5f / (float)p->q_h);
        if (p->u.comb_uvscale >= 0) glUniform2f(p->u.comb_uvscale, 1.0f, 1.0f);
        glUniform3f(p->u.comb_k, pp->bloom_k1 * pp->bloom_strength, pp->bloom_k2 * pp->bloom_strength,
                    do_rays ? 1.0f : 0.0f);
        glUniform3f(p->u.comb_raycol, pp->ray_col.x * pp->bloom_strength,
                    pp->ray_col.y * pp->bloom_strength, pp->ray_col.z * pp->bloom_strength);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glActiveTexture(GL_TEXTURE0);
        bloom_tex = p->q_tex[1];
    } else {
        bloom_tex = p->black_tex;
    }

    if (p->before_window) p->before_window(p->before_window_ctx);

    /* composite into the window */
    acquire_window(p);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, p->win_w, p->win_h);
    glDepthMask(GL_TRUE);
    glStencilMask(0xFF);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glDepthMask(GL_FALSE);

    glUseProgram(p->p_composite);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, p->scene_tex);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, bloom_tex);
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, p->noise_tex);
    glUniform1i(p->u.comp_scene, 0);
    glUniform1i(p->u.comp_bloom, 1);
    glUniform1i(p->u.comp_noise, 2);
    {
        /*
         * saturation, contrast, lift / gain are affine: c' = M c + o
         *   s = sat c + (1 - sat) luma(c);  k = contrast
         *   c' = (g - l) (k s + 0.5 (1 - k)) + l
         */
        static const float w[3] = { 0.299f, 0.587f, 0.114f };
        const float g[3] = { pp->gain.x, pp->gain.y, pp->gain.z };
        const float l[3] = { pp->lift.x, pp->lift.y, pp->lift.z };
        const float k = pp->contrast;
        const float fade = clampf(pp->fade, 0.0f, 1.0f);
        float m[9], o[3];
        for (int r = 0; r < 3; ++r) {
            float gl = g[r] - l[r];
            for (int c = 0; c < 3; ++c) {
                float sm = pp->sat * (r == c ? 1.0f : 0.0f) + (1.0f - pp->sat) * w[c];
                m[c * 3 + r] = gl * k * sm * fade; /* column-major */
            }
            o[r] = (gl * 0.5f * (1.0f - k) + l[r]) * fade;
        }
        glUniformMatrix3fv(p->u.comp_colm, 1, GL_FALSE, m);
        glUniform3f(p->u.comp_colo, o[0], o[1], o[2]);
    }
    glUniform1f(p->u.comp_vig, pp->vignette);
    if (p->u.comp_sceneuv >= 0) {
        if (p->vp_w == p->sc_w && p->vp_h == p->sc_h) {
            glUniform4f(p->u.comp_sceneuv, 1.0f, 1.0f, 0.0f, 0.0f);
        } else {
            glUniform4f(p->u.comp_sceneuv,
                        ((float)p->vp_w - 1.0f) / (float)p->sc_w,
                        ((float)p->vp_h - 1.0f) / (float)p->sc_h,
                        0.5f / (float)p->sc_w,
                        0.5f / (float)p->sc_h);
        }
    }
    glUniform2f(p->u.comp_nscale, (float)p->win_w / 64.0f, (float)p->win_h / 64.0f);
    {
        uint32_t h = (p->frame + 1u) * 2654435761u;
        glUniform2f(p->u.comp_nofs, (float)(h & 63u) / 64.0f, (float)((h >> 8) & 63u) / 64.0f);
    }
    glBindBuffer(GL_ARRAY_BUFFER, p->vbo_grid);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (const void *)0);
    if (p->dbg_comp_scissor) {
        glEnable(GL_SCISSOR_TEST);
        glScissor(0, 0, 1, 1);
    }
    glDrawArrays(GL_TRIANGLES, 0, p->grid_verts);
    if (p->dbg_comp_scissor) glDisable(GL_SCISSOR_TEST);
    glActiveTexture(GL_TEXTURE0);

    draw_flares(p, pp);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    post_discard_depth(p, 1);
    p->frame++;
}

void post_cleanup(PostFx *p) {
    destroy_scene_target(p);
    for (int i = 0; i < 3; ++i) {
        if (p->q_fbo[i]) glDeleteFramebuffers(1, &p->q_fbo[i]);
        if (p->q_tex[i]) glDeleteTextures(1, &p->q_tex[i]);
    }
    for (int i = 0; i < 3; ++i) {
        if (p->e_fbo[i]) glDeleteFramebuffers(1, &p->e_fbo[i]);
        if (p->e_tex[i]) glDeleteTextures(1, &p->e_tex[i]);
    }
    if (p->noise_tex) glDeleteTextures(1, &p->noise_tex);
    if (p->flare_tex) glDeleteTextures(1, &p->flare_tex);
    if (p->black_tex) glDeleteTextures(1, &p->black_tex);
    if (p->vbo_tri) glDeleteBuffers(1, &p->vbo_tri);
    if (p->vbo_flare) glDeleteBuffers(1, &p->vbo_flare);
    if (p->vbo_grid) glDeleteBuffers(1, &p->vbo_grid);
    GLuint progs[8] = { p->p_bright, p->p_down, p->p_blur, p->p_rays,
                        p->p_combine, p->p_composite, p->p_copy, p->p_flare };
    for (int i = 0; i < 8; ++i) if (progs[i]) glDeleteProgram(progs[i]);
    memset(p, 0, sizeof(*p));
}
