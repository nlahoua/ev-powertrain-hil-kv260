/* SPDX-License-Identifier: MIT */
#include "dash_gfx.h"
#include "dash_font_atlas.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DASH_GFX_PI      3.14159265358979323846f
#define DASH_GFX_HALF_PI 1.57079632679489661923f

static const char *DASH_VS =
    "precision highp float;\n"
    "attribute vec2 aPos;\n"
    "attribute vec2 aUV;\n"
    "attribute vec4 aCol;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vCol;\n"
    "void main() {\n"
    "    vUV = aUV;\n"
    "    vCol = aCol;\n"
    "    gl_Position = vec4(aPos, 0.0, 1.0);\n"
    "}\n";

static const char *DASH_FS =
    "precision mediump float;\n"
    "uniform sampler2D uTex;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vCol;\n"
    "void main() {\n"
    "    gl_FragColor = texture2D(uTex, vUV) * vCol;\n"
    "}\n";

static GLuint compile_shader(GLenum type, const char *src, const char *tag) {
    GLuint sh = glCreateShader(type);
    GLint ok = GL_FALSE;
    if (!sh) return 0u;
    glShaderSource(sh, 1, &src, NULL);
    glCompileShader(sh);
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        char log[512];
        glGetShaderInfoLog(sh, (GLsizei)sizeof(log), NULL, log);
        fprintf(stderr, "[dash_gfx] shader error (%s): %s\n", tag, log);
        glDeleteShader(sh);
        return 0u;
    }
    return sh;
}

static GLuint create_program(void) {
    GLuint vs = compile_shader(GL_VERTEX_SHADER, DASH_VS, "DASH_VS");
    GLuint fs;
    GLuint prog;
    GLint ok = GL_FALSE;
    if (!vs) return 0u;
    fs = compile_shader(GL_FRAGMENT_SHADER, DASH_FS, "DASH_FS");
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
    glBindAttribLocation(prog, 0, "aPos");
    glBindAttribLocation(prog, 1, "aUV");
    glBindAttribLocation(prog, 2, "aCol");
    glLinkProgram(prog);
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    glDeleteShader(vs);
    glDeleteShader(fs);
    if (ok != GL_TRUE) {
        char log[512];
        glGetProgramInfoLog(prog, (GLsizei)sizeof(log), NULL, log);
        fprintf(stderr, "[dash_gfx] link error: %s\n", log);
        glDeleteProgram(prog);
        return 0u;
    }
    return prog;
}

static GLuint build_font_texture(void) {
    size_t npix = (size_t)DASH_FONT_ATLAS_W * (size_t)DASH_FONT_ATLAS_H;
    uint8_t *rgba = (uint8_t *)malloc(npix * 4u);
    GLuint tex = 0u;
    size_t i;

    if (!rgba) return 0u;
    for (i = 0u; i < npix; ++i) {
        rgba[i * 4u + 0u] = 255u;
        rgba[i * 4u + 1u] = 255u;
        rgba[i * 4u + 2u] = 255u;
        rgba[i * 4u + 3u] = DASH_FONT_ATLAS_ALPHA[i];
    }

    glGenTextures(1, &tex);
    if (tex) {
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA,
                     (GLsizei)DASH_FONT_ATLAS_W, (GLsizei)DASH_FONT_ATLAS_H, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, rgba);
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    free(rgba);
    return tex;
}

int dash_gfx_init(DashGfx *g) {
    if (!g) return 0;
    memset(g, 0, sizeof(*g));
    g->prog = create_program();
    if (!g->prog) return 0;
    g->u_tex = glGetUniformLocation(g->prog, "uTex");
    g->font_tex = build_font_texture();
    if (!g->font_tex) {
        dash_gfx_cleanup(g);
        return 0;
    }
    glGenBuffers(DASH_GFX_VBO_RING, g->vbo_ring);
    g->vbo_ring_idx = 0;
    g->vert_cap = DASH_GFX_BATCH_VERTS;
    g->verts = (DashVert *)malloc((size_t)g->vert_cap * sizeof(DashVert));
    if (!g->vbo_ring[0] || !g->verts) {
        dash_gfx_cleanup(g);
        return 0;
    }
    g->initialized = 1;
    return 1;
}

void dash_gfx_cleanup(DashGfx *g) {
    if (!g) return;
    if (g->vbo_ring[0]) {
        glDeleteBuffers(DASH_GFX_VBO_RING, g->vbo_ring);
        memset(g->vbo_ring, 0, sizeof(g->vbo_ring));
    }
    if (g->font_tex) { glDeleteTextures(1, &g->font_tex); g->font_tex = 0u; }
    if (g->prog)     { glDeleteProgram(g->prog); g->prog = 0u; }
    free(g->verts);
    g->verts = NULL;
    g->initialized = 0;
}

void dash_gfx_begin(DashGfx *g, int win_w, int win_h) {
    float s;
    if (!g || !g->initialized) return;
    g->win_w = (win_w > 1) ? win_w : 1280;
    g->win_h = (win_h > 1) ? win_h : 720;
    s = (float)g->win_h / 1080.0f;
    if (s < 0.66f) s = 0.66f;
    if (s > 1.50f) s = 1.50f;
    g->ui_scale = s;
    g->vert_count = 0;
    g->draw_calls = 0;
    g->bound_tex = g->font_tex;
    g->scissor_active = 0;

    glViewport(0, 0, g->win_w, g->win_h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    glUseProgram(g->prog);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, g->font_tex);
    glUniform1i(g->u_tex, 0);
}

void dash_gfx_flush(DashGfx *g) {
    GLuint cur_vbo;
    if (!g || !g->initialized || g->vert_count <= 0) return;
    cur_vbo = g->vbo_ring[g->vbo_ring_idx];
    g->vbo_ring_idx = (g->vbo_ring_idx + 1) & (DASH_GFX_VBO_RING - 1);

    glBindTexture(GL_TEXTURE_2D, g->bound_tex);
    glBindBuffer(GL_ARRAY_BUFFER, cur_vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 (GLsizeiptr)((size_t)g->vert_count * sizeof(DashVert)),
                 g->verts, GL_STREAM_DRAW);

    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(DashVert), (const void *)(uintptr_t)0u);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(DashVert), (const void *)(uintptr_t)(2u * sizeof(float)));
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(DashVert), (const void *)(uintptr_t)(4u * sizeof(float)));

    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)g->vert_count);
    ++g->draw_calls;
    g->vert_count = 0;
}

void dash_gfx_end(DashGfx *g) {
    if (!g || !g->initialized) return;
    dash_gfx_flush(g);
    if (g->scissor_active) {
        glDisable(GL_SCISSOR_TEST);
        g->scissor_active = 0;
    }
    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glUseProgram(0);
    glDisable(GL_BLEND);
}

void dash_gfx_clip_push(DashGfx *g, DashRect r) {
    int sx, sy, sw, sh;
    if (!g || !g->initialized) return;
    dash_gfx_flush(g);
    sx = (int)floorf(r.x);
    sw = (int)ceilf(r.w);
    sh = (int)ceilf(r.h);
    sy = g->win_h - (int)ceilf(r.y + r.h);
    if (sx < 0) { sw += sx; sx = 0; }
    if (sy < 0) { sh += sy; sy = 0; }
    if (sw < 0) sw = 0;
    if (sh < 0) sh = 0;
    glEnable(GL_SCISSOR_TEST);
    glScissor(sx, sy, sw, sh);
    g->scissor_active = 1;
}

void dash_gfx_clip_pop(DashGfx *g) {
    if (!g || !g->initialized) return;
    dash_gfx_flush(g);
    glDisable(GL_SCISSOR_TEST);
    g->scissor_active = 0;
}

float dash_gfx_px(const DashGfx *g, float px_at_1080p) {
    float s = g ? g->ui_scale : 1.0f;
    return px_at_1080p * s;
}

static inline float px_to_ndc_x(const DashGfx *g, float x) {
    return (x / (float)g->win_w) * 2.0f - 1.0f;
}

static inline float px_to_ndc_y(const DashGfx *g, float y) {
    return 1.0f - (y / (float)g->win_h) * 2.0f;
}

static inline DashColor lerp_color(DashColor a, DashColor b, float t) {
    DashColor c;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    c.r = a.r + (b.r - a.r) * t;
    c.g = a.g + (b.g - a.g) * t;
    c.b = a.b + (b.b - a.b) * t;
    c.a = a.a + (b.a - a.a) * t;
    return c;
}

static void ensure_tex_and_space(DashGfx *g, GLuint tex, int needed_verts) {
    if (g->bound_tex != tex) {
        dash_gfx_flush(g);
        g->bound_tex = tex;
    }
    if (g->vert_count + needed_verts > g->vert_cap) {
        dash_gfx_flush(g);
    }
}

static void push_vert(DashGfx *g, float px, float py, float u, float v, DashColor c) {
    DashVert *dv = &g->verts[g->vert_count++];
    dv->x = px_to_ndc_x(g, px);
    dv->y = px_to_ndc_y(g, py);
    dv->u = u;
    dv->v = v;
    dv->r = c.r;
    dv->g = c.g;
    dv->b = c.b;
    dv->a = c.a;
}

static void push_quad_cols(DashGfx *g,
                           float x0, float y0, float u0, float v0, DashColor c0,
                           float x1, float y1, float u1, float v1, DashColor c1,
                           float x2, float y2, float u2, float v2, DashColor c2,
                           float x3, float y3, float u3, float v3, DashColor c3) {
    push_vert(g, x0, y0, u0, v0, c0);
    push_vert(g, x1, y1, u1, v1, c1);
    push_vert(g, x2, y2, u2, v2, c2);
    push_vert(g, x0, y0, u0, v0, c0);
    push_vert(g, x2, y2, u2, v2, c2);
    push_vert(g, x3, y3, u3, v3, c3);
}

void dash_draw_rect(DashGfx *g, float x, float y, float w, float h, DashColor col) {
    if (!g || !g->initialized || w <= 0.0f || h <= 0.0f || col.a <= 0.0f) return;
    ensure_tex_and_space(g, g->font_tex, 6);
    push_quad_cols(g,
                   x,     y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x + w, y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x + w, y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x,     y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
}

void dash_draw_rect_grad_h(DashGfx *g, float x, float y, float w, float h, DashColor left, DashColor right) {
    if (!g || !g->initialized || w <= 0.0f || h <= 0.0f) return;
    if (left.a <= 0.0f && right.a <= 0.0f) return;
    ensure_tex_and_space(g, g->font_tex, 6);
    push_quad_cols(g,
                   x,     y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, left,
                   x + w, y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, right,
                   x + w, y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, right,
                   x,     y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, left);
}

void dash_draw_rect_grad_v(DashGfx *g, float x, float y, float w, float h, DashColor top, DashColor bot) {
    if (!g || !g->initialized || w <= 0.0f || h <= 0.0f) return;
    if (top.a <= 0.0f && bot.a <= 0.0f) return;
    ensure_tex_and_space(g, g->font_tex, 6);
    push_quad_cols(g,
                   x,     y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, top,
                   x + w, y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, top,
                   x + w, y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, bot,
                   x,     y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, bot);
}

void dash_draw_rect_outline(DashGfx *g, float x, float y, float w, float h, float thick_px, DashColor col) {
    if (thick_px < 1.0f) thick_px = 1.0f;
    dash_draw_rect(g, x, y, w, thick_px, col);
    dash_draw_rect(g, x, y + h - thick_px, w, thick_px, col);
    dash_draw_rect(g, x, y + thick_px, thick_px, h - 2.0f * thick_px, col);
    dash_draw_rect(g, x + w - thick_px, y + thick_px, thick_px, h - 2.0f * thick_px, col);
}

/* ============================================================================
 * Crisp 9-Slice Rounded Rectangles & Watertight Mitered AA Rounded Outlines
 * ============================================================================ */
void dash_draw_round_rect_grad_v(DashGfx *g, float x, float y, float w, float h,
                                 float radius_px, DashColor top, DashColor bot) {
    float max_r, r;
    float x0, x1, x2, x3;
    float y0, y1, y2, y3;
    float du0, du1, dum, dv0, dv1, dvm, wu, wv;
    DashColor c0, c1, c2, c3;

    if (!g || !g->initialized || w <= 0.0f || h <= 0.0f) return;
    if (top.a <= 0.0f && bot.a <= 0.0f) return;

    max_r = 0.5f * ((w < h) ? w : h);
    r = radius_px;
    if (r < 0.0f) r = 0.0f;
    if (r > max_r) r = max_r;
    if (r < 0.5f) {
        dash_draw_rect_grad_v(g, x, y, w, h, top, bot);
        return;
    }

    x0 = x;
    x1 = x + r;
    x2 = x + w - r;
    x3 = x + w;

    y0 = y;
    y1 = y + r;
    y2 = y + h - r;
    y3 = y + h;

    c0 = top;
    c1 = lerp_color(top, bot, r / h);
    c2 = lerp_color(top, bot, (h - r) / h);
    c3 = bot;

    du0 = DASH_FONT_DISC_U0;
    du1 = DASH_FONT_DISC_U1;
    dum = 0.5f * (du0 + du1);
    dv0 = DASH_FONT_DISC_V0;
    dv1 = DASH_FONT_DISC_V1;
    dvm = 0.5f * (dv0 + dv1);
    wu  = DASH_FONT_WHITE_U;
    wv  = DASH_FONT_WHITE_V;

    ensure_tex_and_space(g, g->font_tex, 42);

    /* 4 analytical supersampled circular corner quadrants */
    push_quad_cols(g,
                   x0, y0, du0, dv0, c0,
                   x1, y0, dum, dv0, c0,
                   x1, y1, dum, dvm, c1,
                   x0, y1, du0, dvm, c1);
    push_quad_cols(g,
                   x2, y0, dum, dv0, c0,
                   x3, y0, du1, dv0, c0,
                   x3, y1, du1, dvm, c1,
                   x2, y1, dum, dvm, c1);
    push_quad_cols(g,
                   x0, y2, du0, dvm, c2,
                   x1, y2, dum, dvm, c2,
                   x1, y3, dum, dv1, c3,
                   x0, y3, du0, dv1, c3);
    push_quad_cols(g,
                   x2, y2, dum, dvm, c2,
                   x3, y2, du1, dvm, c2,
                   x3, y3, du1, dv1, c3,
                   x2, y3, dum, dv1, c3);

    /* Top and bottom center strips */
    if (x2 - x1 > 1e-3f) {
        push_quad_cols(g,
                       x1, y0, wu, wv, c0,
                       x2, y0, wu, wv, c0,
                       x2, y1, wu, wv, c1,
                       x1, y1, wu, wv, c1);
        push_quad_cols(g,
                       x1, y2, wu, wv, c2,
                       x2, y2, wu, wv, c2,
                       x2, y3, wu, wv, c3,
                       x1, y3, wu, wv, c3);
    }

    /* Full-width middle band */
    if (y2 - y1 > 1e-3f) {
        push_quad_cols(g,
                       x0, y1, wu, wv, c1,
                       x3, y1, wu, wv, c1,
                       x3, y2, wu, wv, c2,
                       x0, y2, wu, wv, c2);
    }
}

void dash_draw_round_rect(DashGfx *g, float x, float y, float w, float h,
                          float radius_px, DashColor col) {
    dash_draw_round_rect_grad_v(g, x, y, w, h, radius_px, col, col);
}

static void draw_closed_aa_loop(DashGfx *g, const float *px, const float *py,
                                int n, float thick_px, DashColor col) {
    float enx[32], eny[32];
    float mx[32], my[32];
    float core_half, feather, outer_half;
    DashColor col_zero;
    int i;

    if (!g || !g->initialized || n < 3 || n > 32 || col.a <= 0.0f) return;

    for (i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        float dx = px[j] - px[i];
        float dy = py[j] - py[i];
        float len = hypotf(dx, dy);
        if (len < 1e-4f) {
            enx[i] = 0.0f;
            eny[i] = -1.0f;
        } else {
            /* Clockwise screen-space outward normal */
            enx[i] =  dy / len;
            eny[i] = -dx / len;
        }
    }

    for (i = 0; i < n; ++i) {
        int prev = (i + n - 1) % n;
        float bx = enx[prev] + enx[i];
        float by = eny[prev] + eny[i];
        float blen = hypotf(bx, by);
        float dot, sc;
        if (blen < 1e-4f) {
            bx = enx[i];
            by = eny[i];
        } else {
            bx /= blen;
            by /= blen;
        }
        dot = bx * enx[i] + by * eny[i];
        sc = (dot > 0.35f) ? (1.0f / dot) : 2.0f;
        if (sc > 2.0f) sc = 2.0f;
        mx[i] = bx * sc;
        my[i] = by * sc;
    }

    core_half  = fmaxf(0.5f * thick_px - 0.35f, 0.22f);
    feather    = 0.95f;
    outer_half = core_half + feather;
    col_zero   = dash_rgba_f(col.r, col.g, col.b, 0.0f);

    ensure_tex_and_space(g, g->font_tex, n * 18);
    for (i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        float x0 = px[i], y0 = py[i];
        float x1 = px[j], y1 = py[j];
        float c0x = mx[i] * core_half,  c0y = my[i] * core_half;
        float c1x = mx[j] * core_half,  c1y = my[j] * core_half;
        float o0x = mx[i] * outer_half, o0y = my[i] * outer_half;
        float o1x = mx[j] * outer_half, o1y = my[j] * outer_half;

        /* Outward AA feather */
        push_quad_cols(g,
                       x0 + o0x, y0 + o0y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero,
                       x1 + o1x, y1 + o1y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero,
                       x1 + c1x, y1 + c1y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       x0 + c0x, y0 + c0y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
        /* Solid core */
        push_quad_cols(g,
                       x0 + c0x, y0 + c0y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       x1 + c1x, y1 + c1y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       x1 - c1x, y1 - c1y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       x0 - c0x, y0 - c0y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
        /* Inward AA feather */
        push_quad_cols(g,
                       x0 - c0x, y0 - c0y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       x1 - c1x, y1 - c1y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       x1 - o1x, y1 - o1y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero,
                       x0 - o0x, y0 - o0y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero);
    }
}

void dash_draw_round_rect_outline(DashGfx *g, float x, float y, float w, float h,
                                  float radius_px, float thick_px, DashColor col) {
    float max_r, r, inset, rc;
    float cx_l, cx_r, cy_t, cy_b;
    float raw_x[32], raw_y[32];
    float pts_x[32], pts_y[32];
    int raw_n = 0, n = 0;
    int corner, k;
    const int arc_segs = 6;

    if (!g || !g->initialized || w <= 1.0f || h <= 1.0f || col.a <= 0.0f) return;
    if (thick_px < 1.0f) thick_px = 1.0f;

    max_r = 0.5f * ((w < h) ? w : h);
    r = radius_px;
    if (r < 0.0f) r = 0.0f;
    if (r > max_r) r = max_r;
    if (r < 0.5f) {
        dash_draw_rect_outline(g, x, y, w, h, thick_px, col);
        return;
    }

    inset = 0.5f * thick_px;
    rc = fmaxf(r - inset, 0.0f);
    cx_l = x + inset + rc;
    cx_r = x + w - inset - rc;
    cy_t = y + inset + rc;
    cy_b = y + h - inset - rc;
    if (cx_r < cx_l) { cx_l = cx_r = x + 0.5f * w; }
    if (cy_b < cy_t) { cy_t = cy_b = y + 0.5f * h; }

    for (corner = 0; corner < 4; ++corner) {
        float ccx = (corner == 0 || corner == 1) ? cx_r : cx_l;
        float ccy = (corner == 0 || corner == 3) ? cy_t : cy_b;
        float a_start = -DASH_GFX_HALF_PI + (float)corner * DASH_GFX_HALF_PI;
        if (rc < 0.25f) {
            raw_x[raw_n] = ccx;
            raw_y[raw_n] = ccy;
            ++raw_n;
        } else {
            for (k = 0; k <= arc_segs; ++k) {
                float a = a_start + ((float)k / (float)arc_segs) * DASH_GFX_HALF_PI;
                raw_x[raw_n] = ccx + cosf(a) * rc;
                raw_y[raw_n] = ccy + sinf(a) * rc;
                ++raw_n;
            }
        }
    }

    for (k = 0; k < raw_n; ++k) {
        if (n == 0 || hypotf(raw_x[k] - pts_x[n - 1], raw_y[k] - pts_y[n - 1]) > 0.08f) {
            pts_x[n] = raw_x[k];
            pts_y[n] = raw_y[k];
            ++n;
        }
    }
    while (n > 3 && hypotf(pts_x[n - 1] - pts_x[0], pts_y[n - 1] - pts_y[0]) <= 0.08f) {
        --n;
    }

    draw_closed_aa_loop(g, pts_x, pts_y, n, thick_px, col);
}

/* ============================================================================
 * True 3-Quad GPU-Feathered Anti-Aliased Lines, Polylines & Phosphor Glow
 * ============================================================================ */
void dash_draw_line(DashGfx *g, float x0, float y0, float x1, float y1, float thick_px, DashColor col) {
    float dx, dy, len, ux, uy, unx, uny;
    float core_half, outer_half;
    float cnx, cny, onx, ony, ex, ey;
    DashColor col_zero;

    if (!g || !g->initialized || col.a <= 0.0f) return;
    if (thick_px < 1.0f) thick_px = 1.0f;
    dx = x1 - x0;
    dy = y1 - y0;
    len = hypotf(dx, dy);
    if (len < 1e-3f) return;

    ux = dx / len;
    uy = dy / len;
    unx = -uy;
    uny =  ux;

    core_half  = fmaxf(0.5f * thick_px - 0.45f, 0.35f);
    outer_half = core_half + 1.15f;

    cnx = unx * core_half;
    cny = uny * core_half;
    onx = unx * outer_half;
    ony = uny * outer_half;

    /* Subtle end-cap extension prevents hairline cracks at polyline joints */
    ex = ux * (0.35f * core_half);
    ey = uy * (0.35f * core_half);

    col_zero = dash_rgba_f(col.r, col.g, col.b, 0.0f);

    ensure_tex_and_space(g, g->font_tex, 18);

    /* Upper 1.15 px AA feather strip (col_zero -> col) */
    push_quad_cols(g,
                   x0 - ex + onx, y0 - ey + ony, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero,
                   x1 + ex + onx, y1 + ey + ony, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero,
                   x1 + ex + cnx, y1 + ey + cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x0 - ex + cnx, y0 - ey + cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);

    /* Center solid core (col) */
    push_quad_cols(g,
                   x0 - ex + cnx, y0 - ey + cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x1 + ex + cnx, y1 + ey + cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x1 + ex - cnx, y1 + ey - cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x0 - ex - cnx, y0 - ey - cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);

    /* Lower 1.15 px AA feather strip (col -> col_zero) */
    push_quad_cols(g,
                   x0 - ex - cnx, y0 - ey - cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x1 + ex - cnx, y1 + ey - cny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x1 + ex - onx, y1 + ey - ony, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero,
                   x0 - ex - onx, y0 - ey - ony, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_zero);
}

void dash_draw_line_dashed(DashGfx *g, float x0, float y0, float x1, float y1,
                           float thick_px, float dash_px, float gap_px, DashColor col) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = hypotf(dx, dy);
    float pos = 0.0f;
    float ux, uy;

    if (len < 1e-3f || dash_px <= 0.5f) return;
    if (gap_px < 1.0f) gap_px = 4.0f;
    ux = dx / len;
    uy = dy / len;

    while (pos < len) {
        float seg_end = pos + dash_px;
        if (seg_end > len) seg_end = len;
        dash_draw_line(g,
                       x0 + ux * pos,     y0 + uy * pos,
                       x0 + ux * seg_end, y0 + uy * seg_end,
                       thick_px, col);
        pos += dash_px + gap_px;
    }
}

void dash_draw_polyline(DashGfx *g, const float *xs, const float *ys, int count,
                        float thick_px, DashColor col) {
    int i, prev;
    if (!xs || !ys || count < 2) return;
    if (thick_px < 1.5f) thick_px = 1.5f;
    prev = 0;
    for (i = 1; i < count; ++i) {
        float manhattan = fabsf(xs[i] - xs[prev]) + fabsf(ys[i] - ys[prev]);
        if (manhattan >= 1.25f || i == count - 1) {
            dash_draw_line(g, xs[prev], ys[prev], xs[i], ys[i], thick_px, col);
            prev = i;
        }
    }
}

void dash_draw_polyline_glow(DashGfx *g, const float *xs, const float *ys, int count,
                             float thick_px, DashColor col) {
    DashColor glow_col;
    int i, prev;
    if (!g || !g->initialized || !xs || !ys || count < 2 || col.a <= 0.0f) return;
    if (thick_px < 1.5f) thick_px = 1.5f;
    glow_col = dash_rgba_f(col.r, col.g, col.b, col.a * 0.16f);
    prev = 0;
    for (i = 1; i < count; ++i) {
        float dx = xs[i] - xs[prev];
        float dy = ys[i] - ys[prev];
        if (fabsf(dx) + fabsf(dy) >= 2.0f || i == count - 1) {
            float len = hypotf(dx, dy);
            if (len > 1e-3f) {
                float hw = thick_px * 1.45f;
                float nx = (-dy / len) * hw;
                float ny = ( dx / len) * hw;
                ensure_tex_and_space(g, g->font_tex, 6);
                push_quad_cols(g,
                               xs[prev] + nx, ys[prev] + ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, glow_col,
                               xs[i]    + nx, ys[i]    + ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, glow_col,
                               xs[i]    - nx, ys[i]    - ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, glow_col,
                               xs[prev] - nx, ys[prev] - ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, glow_col);
            }
            prev = i;
        }
    }
    dash_draw_polyline(g, xs, ys, count, thick_px, col);
}

void dash_draw_polyline_dashed(DashGfx *g, const float *xs, const float *ys, int count,
                               float thick_px, float dash_px, float gap_px, DashColor col) {
    float period = dash_px + gap_px;
    float phase = 0.0f;
    int i;

    if (!xs || !ys || count < 2 || period <= 1.0f) return;
    if (thick_px < 1.5f) thick_px = 1.5f;

    for (i = 0; i < count - 1; ++i) {
        float x0 = xs[i], y0 = ys[i];
        float x1 = xs[i + 1], y1 = ys[i + 1];
        float dx = x1 - x0;
        float dy = y1 - y0;
        float seg_len = hypotf(dx, dy);
        float t = 0.0f;
        if (seg_len < 1e-3f) continue;

        while (t < seg_len) {
            float in_period = fmodf(phase, period);
            float step;
            if (in_period < dash_px) {
                step = dash_px - in_period;
                if (t + step > seg_len) step = seg_len - t;
                {
                    float u0 = t / seg_len;
                    float u1 = (t + step) / seg_len;
                    dash_draw_line(g,
                                   x0 + dx * u0, y0 + dy * u0,
                                   x0 + dx * u1, y0 + dy * u1,
                                   thick_px, col);
                }
            } else {
                step = period - in_period;
                if (t + step > seg_len) step = seg_len - t;
            }
            t += step;
            phase += step;
        }
    }
}

void dash_draw_area(DashGfx *g, const float *xs, const float *ys, int count,
                    float baseline_y, DashColor col_top, DashColor col_bot) {
    int i;
    if (!g || !g->initialized || !xs || !ys || count < 2) return;
    for (i = 0; i < count - 1; ++i) {
        ensure_tex_and_space(g, g->font_tex, 6);
        push_quad_cols(g,
                       xs[i],     ys[i],      DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_top,
                       xs[i + 1], ys[i + 1],  DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_top,
                       xs[i + 1], baseline_y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_bot,
                       xs[i],     baseline_y, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col_bot);
    }
}

/* VIS-13: Digital Phosphor Min/Max per-pixel-column waveform rendering */
void dash_draw_minmax_trace(DashGfx *g, DashRect plot,
                            const float *y_samples, int n_samples,
                            float y_min, float y_max,
                            float line_px, DashColor col) {
    int cols;
    int col_idx;
    float inv_span;
    float prev_x = 0.0f;
    float prev_y = 0.0f;
    DashColor glow_col, env_col;

    if (!g || !g->initialized || !y_samples || n_samples < 2 || plot.w < 4.0f || plot.h < 4.0f) return;
    if (line_px < 1.6f) line_px = 1.6f;
    inv_span = (fabsf(y_max - y_min) > 1e-9f) ? (1.0f / (y_max - y_min)) : 1.0f;
    cols = (int)plot.w;
    if (cols > 1920) cols = 1920;

    glow_col = dash_rgba_f(col.r, col.g, col.b, col.a * 0.16f);
    env_col  = dash_rgba_f(col.r, col.g, col.b, col.a * 0.78f);

    if (n_samples <= cols) {
        int prev_i = 0;
        for (col_idx = 1; col_idx < n_samples; ++col_idx) {
            float x0 = plot.x + ((float)prev_i / (float)(n_samples - 1)) * plot.w;
            float x1 = plot.x + ((float)col_idx / (float)(n_samples - 1)) * plot.w;
            float y0 = plot.y + plot.h - ((y_samples[prev_i] - y_min) * inv_span) * plot.h;
            float y1 = plot.y + plot.h - ((y_samples[col_idx] - y_min) * inv_span) * plot.h;
            if (fabsf(x1 - x0) + fabsf(y1 - y0) >= 1.35f || col_idx == n_samples - 1) {
                dash_draw_line(g, x0, y0, x1, y1, line_px, col);
                prev_i = col_idx;
            }
        }
        (void)glow_col;
        return;
    }

    for (col_idx = 0; col_idx < cols; ++col_idx) {
        int i0 = (int)(((int64_t)col_idx * (int64_t)n_samples) / (int64_t)cols);
        int i1 = (int)(((int64_t)(col_idx + 1) * (int64_t)n_samples) / (int64_t)cols);
        int i;
        float vmin, vmax;
        float px, py_hi, py_lo, py_mid;
        if (i1 <= i0) i1 = i0 + 1;
        if (i1 > n_samples) i1 = n_samples;
        vmin = y_samples[i0];
        vmax = y_samples[i0];
        for (i = i0 + 1; i < i1; ++i) {
            if (y_samples[i] < vmin) vmin = y_samples[i];
            if (y_samples[i] > vmax) vmax = y_samples[i];
        }
        px = plot.x + (float)col_idx + 0.5f;
        py_hi = plot.y + plot.h - ((vmax - y_min) * inv_span) * plot.h;
        py_lo = plot.y + plot.h - ((vmin - y_min) * inv_span) * plot.h;
        py_mid = 0.5f * (py_hi + py_lo);

        /* Anti-aliased vertical min..max envelope bar preserves transient spikes */
        if (py_lo - py_hi >= 0.8f) {
            dash_draw_line(g, px, py_hi, px, py_lo, line_px, env_col);
        }

        if (col_idx > 0) {
            dash_draw_line(g, prev_x, prev_y, px, py_mid, line_px, col);
        }
        prev_x = px;
        prev_y = py_mid;
    }
}

void dash_draw_marker(DashGfx *g, float cx, float cy, float radius_px,
                      DashGlyphMarker shape, DashColor col) {
    float r = (radius_px > 2.0f) ? radius_px : 3.0f;
    if (!g || !g->initialized || col.a <= 0.0f) return;

    if (shape == DASH_MARKER_SQUARE) {
        dash_draw_round_rect(g, cx - r, cy - r, 2.0f * r, 2.0f * r, r * 0.28f, col);
    } else if (shape == DASH_MARKER_CROSS) {
        dash_draw_line(g, cx - r, cy - r, cx + r, cy + r, 2.0f, col);
        dash_draw_line(g, cx - r, cy + r, cx + r, cy - r, 2.0f, col);
    } else if (shape == DASH_MARKER_DIAMOND) {
        float px[4], py[4];
        ensure_tex_and_space(g, g->font_tex, 6);
        push_quad_cols(g,
                       cx,     cy - r, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       cx + r, cy,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       cx,     cy + r, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       cx - r, cy,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
        px[0] = cx;     py[0] = cy - r;
        px[1] = cx + r; py[1] = cy;
        px[2] = cx;     py[2] = cy + r;
        px[3] = cx - r; py[3] = cy;
        draw_closed_aa_loop(g, px, py, 4, 1.1f, col);
    } else {
        /* Crisp 4x-supersampled analytical circular disc sprite */
        ensure_tex_and_space(g, g->font_tex, 6);
        push_quad_cols(g,
                       cx - r, cy - r, DASH_FONT_DISC_U0, DASH_FONT_DISC_V0, col,
                       cx + r, cy - r, DASH_FONT_DISC_U1, DASH_FONT_DISC_V0, col,
                       cx + r, cy + r, DASH_FONT_DISC_U1, DASH_FONT_DISC_V1, col,
                       cx - r, cy + r, DASH_FONT_DISC_U0, DASH_FONT_DISC_V1, col);
    }
}

void dash_draw_glow_dot(DashGfx *g, float cx, float cy, float core_r, float glow_r, DashColor col) {
    float cr, gr, hr;
    DashColor glow_col, hi_col;

    if (!g || !g->initialized || col.a <= 0.0f) return;
    cr = (core_r > 1.5f) ? core_r : 1.5f;
    gr = (glow_r > cr * 1.4f) ? glow_r : (cr * 2.4f);
    hr = cr * 0.42f;

    glow_col = dash_rgba_f(col.r, col.g, col.b, col.a * 0.55f);
    hi_col   = dash_rgba_f(1.0f, 1.0f, 1.0f, col.a * 0.82f);

    ensure_tex_and_space(g, g->font_tex, 18);
    /* Outer Gaussian radial glow */
    push_quad_cols(g,
                   cx - gr, cy - gr, DASH_FONT_GLOW_U0, DASH_FONT_GLOW_V0, glow_col,
                   cx + gr, cy - gr, DASH_FONT_GLOW_U1, DASH_FONT_GLOW_V0, glow_col,
                   cx + gr, cy + gr, DASH_FONT_GLOW_U1, DASH_FONT_GLOW_V1, glow_col,
                   cx - gr, cy + gr, DASH_FONT_GLOW_U0, DASH_FONT_GLOW_V1, glow_col);
    /* Crisp AA core disc */
    push_quad_cols(g,
                   cx - cr, cy - cr, DASH_FONT_DISC_U0, DASH_FONT_DISC_V0, col,
                   cx + cr, cy - cr, DASH_FONT_DISC_U1, DASH_FONT_DISC_V0, col,
                   cx + cr, cy + cr, DASH_FONT_DISC_U1, DASH_FONT_DISC_V1, col,
                   cx - cr, cy + cr, DASH_FONT_DISC_U0, DASH_FONT_DISC_V1, col);
    /* Specular white center highlight */
    push_quad_cols(g,
                   cx - hr, cy - hr, DASH_FONT_DISC_U0, DASH_FONT_DISC_V0, hi_col,
                   cx + hr, cy - hr, DASH_FONT_DISC_U1, DASH_FONT_DISC_V0, hi_col,
                   cx + hr, cy + hr, DASH_FONT_DISC_U1, DASH_FONT_DISC_V1, hi_col,
                   cx - hr, cy + hr, DASH_FONT_DISC_U0, DASH_FONT_DISC_V1, hi_col);
}

void dash_draw_arrow(DashGfx *g, float x0, float y0, float x1, float y1,
                     float thick_px, float head_px, DashColor col) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = hypotf(dx, dy);
    float ux, uy, nx, ny, bx, by, lx, ly, rx, ry;
    if (!g || !g->initialized || len < 2.0f || col.a <= 0.0f) return;
    ux = dx / len;
    uy = dy / len;
    nx = -uy;
    ny = ux;
    if (head_px > len * 0.45f) head_px = len * 0.45f;
    bx = x1 - ux * head_px;
    by = y1 - uy * head_px;
    lx = bx + nx * (0.52f * head_px);
    ly = by + ny * (0.52f * head_px);
    rx = bx - nx * (0.52f * head_px);
    ry = by - ny * (0.52f * head_px);

    dash_draw_line(g, x0, y0, bx + ux * 0.5f, by + uy * 0.5f, thick_px, col);

    ensure_tex_and_space(g, g->font_tex, 3);
    push_vert(g, x1, y1, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
    push_vert(g, lx, ly, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
    push_vert(g, rx, ry, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);

    /* AA feather along arrowhead edges for crisp diagonal rendering */
    dash_draw_line(g, lx, ly, x1, y1, 1.2f, col);
    dash_draw_line(g, rx, ry, x1, y1, 1.2f, col);
    dash_draw_line(g, lx, ly, rx, ry, 1.1f, col);
}

void dash_draw_texture(DashGfx *g, GLuint tex, float x, float y, float w, float h,
                       int flip_v, DashColor tint) {
    float v_top = flip_v ? 1.0f : 0.0f;
    float v_bot = flip_v ? 0.0f : 1.0f;
    if (!g || !g->initialized || !tex || w <= 0.0f || h <= 0.0f) return;
    ensure_tex_and_space(g, tex, 6);
    push_quad_cols(g,
                   x,     y,     0.0f, v_top, tint,
                   x + w, y,     1.0f, v_top, tint,
                   x + w, y + h, 1.0f, v_bot, tint,
                   x,     y + h, 0.0f, v_bot, tint);
    dash_gfx_flush(g);
    g->bound_tex = g->font_tex;
}

/* ============================================================================
 * UTF-8 Decoder & 2x-Supersampled Modern Sans-Serif + Tabular-Numeral Text
 * ============================================================================ */
static uint32_t utf8_next(const char **p) {
    const unsigned char *s = (const unsigned char *)(*p);
    uint32_t cp;
    if (s[0] == 0u) return 0u;
    if ((s[0] & 0x80u) == 0u) {
        *p += 1;
        return (uint32_t)s[0];
    }
    if ((s[0] & 0xE0u) == 0xC0u && (s[1] & 0xC0u) == 0x80u) {
        cp = (((uint32_t)s[0] & 0x1Fu) << 6) | ((uint32_t)s[1] & 0x3Fu);
        *p += 2;
        return cp;
    }
    if ((s[0] & 0xF0u) == 0xE0u && (s[1] & 0xC0u) == 0x80u && (s[2] & 0xC0u) == 0x80u) {
        cp = (((uint32_t)s[0] & 0x0Fu) << 12) | (((uint32_t)s[1] & 0x3Fu) << 6) | ((uint32_t)s[2] & 0x3Fu);
        *p += 3;
        return cp;
    }
    if ((s[0] & 0xF8u) == 0xF0u && (s[1] & 0xC0u) == 0x80u &&
        (s[2] & 0xC0u) == 0x80u && (s[3] & 0xC0u) == 0x80u) {
        cp = (((uint32_t)s[0] & 0x07u) << 18) | (((uint32_t)s[1] & 0x3Fu) << 12) |
             (((uint32_t)s[2] & 0x3Fu) <<  6) |  ((uint32_t)s[3] & 0x3Fu);
        *p += 4;
        return cp;
    }
    *p += 1;
    return '?';
}

static const DashGlyphInfo *lookup_glyph(uint32_t cp) {
    uint32_t i;
    if (cp >= 32u && cp <= 126u) {
        return &DASH_FONT_GLYPHS[cp - 32u];
    }
    for (i = 95u; i < DASH_FONT_GLYPH_COUNT; ++i) {
        if (DASH_FONT_GLYPHS[i].codepoint == cp) {
            return &DASH_FONT_GLYPHS[i];
        }
    }
    return &DASH_FONT_GLYPHS['?' - 32];
}

float dash_text_width(const DashGfx *g, const char *utf8, float height_px) {
    const char *p = utf8;
    float scale;
    float total = 0.0f;
    (void)g;
    if (!utf8 || height_px <= 0.0f) return 0.0f;
    scale = height_px / DASH_FONT_BASE_PX;
    while (*p != '\0') {
        uint32_t cp = utf8_next(&p);
        const DashGlyphInfo *gi = lookup_glyph(cp);
        total += gi->advance * scale;
    }
    return total;
}

void dash_draw_text(DashGfx *g, float x, float y, float height_px, DashColor col, const char *utf8) {
    const char *p = utf8;
    float scale;
    float pen_x = x;
    float inv_aw = 1.0f / (float)DASH_FONT_ATLAS_W;
    float inv_ah = 1.0f / (float)DASH_FONT_ATLAS_H;

    if (!g || !g->initialized || !utf8 || height_px <= 0.0f || col.a <= 0.0f) return;
    scale = height_px / DASH_FONT_BASE_PX;

    while (*p != '\0') {
        uint32_t cp = utf8_next(&p);
        const DashGlyphInfo *gi = lookup_glyph(cp);
        float gw = (float)gi->w * scale;
        float gh = (float)gi->h * scale;
        float gx = pen_x - DASH_FONT_X_OFF * scale;
        float gy = y - DASH_FONT_Y_OFF * scale;

        if (cp != ' ') {
            float u0 = (float)gi->x * inv_aw;
            float v0 = (float)gi->y * inv_ah;
            float u1 = (float)(gi->x + gi->w) * inv_aw;
            float v1 = (float)(gi->y + gi->h) * inv_ah;
            ensure_tex_and_space(g, g->font_tex, 6);
            push_quad_cols(g,
                           gx,      gy,      u0, v0, col,
                           gx + gw, gy,      u1, v0, col,
                           gx + gw, gy + gh, u1, v1, col,
                           gx,      gy + gh, u0, v1, col);
        }
        pen_x += gi->advance * scale;
    }
}

void dash_draw_text_right(DashGfx *g, float x_right, float y, float height_px, DashColor col, const char *utf8) {
    float w = dash_text_width(g, utf8, height_px);
    dash_draw_text(g, x_right - w, y, height_px, col, utf8);
}

void dash_draw_text_center(DashGfx *g, float cx, float y, float height_px, DashColor col, const char *utf8) {
    float w = dash_text_width(g, utf8, height_px);
    dash_draw_text(g, cx - 0.5f * w, y, height_px, col, utf8);
}

/* ============================================================================
 * High-Level Instrumentation Widgets (Capsule Pill Badges, Glass Cards, Grids)
 * ============================================================================ */
static void strip_badge_brackets(const char *utf8, char *out, size_t out_cap) {
    size_t len;
    const char *start;
    const char *end;
    size_t n;

    if (!out || out_cap == 0u) return;
    if (!utf8 || utf8[0] == '\0') {
        out[0] = '\0';
        return;
    }
    len = strlen(utf8);
    start = utf8;
    end = utf8 + len;
    if (len >= 2u && start[0] == '[' && end[-1] == ']') {
        ++start;
        --end;
        while (start < end && *start == ' ') ++start;
        while (end > start && end[-1] == ' ') --end;
    }
    n = (size_t)(end - start);
    if (n >= out_cap) n = out_cap - 1u;
    memcpy(out, start, n);
    out[n] = '\0';
}

void dash_draw_badge(DashGfx *g, float x, float y, float height_px,
                     DashColor accent, DashColor bg, const char *utf8) {
    char clean[96];
    float pad_x, pad_y, tw, bw, bh, radius;
    DashColor border_col;

    if (!g || !g->initialized || !utf8 || height_px <= 0.0f) return;
    strip_badge_brackets(utf8, clean, sizeof(clean));
    if (clean[0] == '\0') return;

    pad_x  = height_px * 0.56f;
    pad_y  = height_px * 0.17f;
    tw     = dash_text_width(g, clean, height_px);
    bw     = tw + 2.0f * pad_x;
    bh     = height_px + 2.0f * pad_y;
    radius = bh * 0.50f;

    border_col = dash_rgba_f(accent.r, accent.g, accent.b, accent.a * 0.28f);
    dash_draw_round_rect(g, x, y, bw, bh, radius, bg);
    dash_draw_round_rect_outline(g, x, y, bw, bh, radius, 1.0f, border_col);
    dash_draw_text_center(g, x + 0.5f * bw, y + pad_y, height_px, accent, clean);
}

float dash_draw_badge_right(DashGfx *g, float x_right, float y, float height_px,
                            DashColor accent, DashColor bg, const char *utf8) {
    char clean[96];
    float pad_x, tw, bw;

    if (!utf8 || height_px <= 0.0f) return 0.0f;
    strip_badge_brackets(utf8, clean, sizeof(clean));
    if (clean[0] == '\0') return 0.0f;

    pad_x = height_px * 0.56f;
    tw    = dash_text_width(g, clean, height_px);
    bw    = tw + 2.0f * pad_x;
    dash_draw_badge(g, x_right - bw, y, height_px, accent, bg, utf8);
    return bw;
}

DashRect dash_draw_card(DashGfx *g, DashRect outer, DashColor accent,
                        const char *title, const char *prov_tag, const char *right_metric) {
    float r_card = dash_gfx_px(g, 14.0f);
    float hdr_h  = dash_gfx_px(g, 36.0f);
    float pad    = dash_gfx_px(g, 11.0f);
    float f_hdr  = dash_gfx_px(g, 19.5f);
    float f_tag  = dash_gfx_px(g, 15.0f);
    float pill_x, pill_y, pill_w, pill_h;
    float title_x, right_cursor, title_max_x;
    DashRect inner;

    /* 1. Zero-overdraw bottom ambient elevation shadow strip (5 px under card base) */
    dash_draw_rect_grad_v(g,
                          outer.x + r_card * 0.65f,
                          outer.y + outer.h,
                          outer.w - r_card * 1.30f,
                          dash_gfx_px(g, 5.0f),
                          dash_rgba_f(0.0f, 0.0f, 0.0f, 0.38f),
                          dash_rgba_f(0.0f, 0.0f, 0.0f, 0.00f));

    /* 2. Frosted dark-graphite vertical glass gradient (#181B23 @ 0.93 -> #111319 @ 0.95) */
    dash_draw_round_rect_grad_v(g, outer.x, outer.y, outer.w, outer.h, r_card,
                                dash_hex(0x181B23u, 0.93f),
                                dash_hex(0x111319u, 0.95f));

    /* 3. Whisper-thin 1 px header divider */
    dash_draw_rect(g, outer.x + 1.5f, outer.y + hdr_h, outer.w - 3.0f, 1.0f,
                   dash_rgba_f(1.0f, 1.0f, 1.0f, 0.06f));

    /* 4. Whisper-thin 1 px translucent white outer glass rim outline */
    dash_draw_round_rect_outline(g, outer.x, outer.y, outer.w, outer.h, r_card, 1.0f,
                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f));

    /* 5. Minimalist 3.5 px x 14 px rounded accent pill indicator beside the title */
    pill_w = dash_gfx_px(g, 3.5f);
    pill_h = dash_gfx_px(g, 14.0f);
    pill_x = outer.x + dash_gfx_px(g, 12.0f);
    pill_y = outer.y + (hdr_h - pill_h) * 0.5f;
    dash_draw_round_rect(g, pill_x, pill_y, pill_w, pill_h, pill_w * 0.5f, accent);

    title_x = pill_x + pill_w + dash_gfx_px(g, 8.5f);
    right_cursor = outer.x + outer.w - pad;

    /* 6. Frosted provenance capsule pill on far right */
    if (prov_tag && prov_tag[0] != '\0') {
        DashColor tag_bg = dash_rgba_f(accent.r, accent.g, accent.b, 0.11f);
        float bh = f_tag * 1.34f;
        float bw = dash_draw_badge_right(g, right_cursor,
                                         outer.y + (hdr_h - bh) * 0.5f,
                                         f_tag, accent, tag_bg, prov_tag);
        right_cursor -= bw + pad * 0.8f;
    }

    /* 7. Smart title + metric fit: shrink right_metric down to 13.5 px before ever clipping title */
    title_max_x = right_cursor;
    if (right_metric && right_metric[0] != '\0') {
        float title_w = (title && title[0] != '\0') ? dash_text_width(g, title, f_hdr) : 0.0f;
        float gap = pad * 0.7f;
        float avail_for_metric = right_cursor - (title_x + title_w + gap);
        float f_min_metric = dash_gfx_px(g, 13.5f);
        float mw_full = dash_text_width(g, right_metric, f_tag);

        if (mw_full <= avail_for_metric) {
            dash_draw_text_right(g, right_cursor, outer.y + (hdr_h - f_tag) * 0.5f,
                                 f_tag, DASH_COL_MUTED, right_metric);
            title_max_x = right_cursor - mw_full - gap * 0.5f;
        } else if (avail_for_metric > 12.0f && mw_full > 1.0f) {
            float f_fit = f_tag * (avail_for_metric / mw_full);
            float mw_min;
            if (f_fit >= f_min_metric) {
                float mw_fit = dash_text_width(g, right_metric, f_fit);
                dash_draw_text_right(g, right_cursor, outer.y + (hdr_h - f_fit) * 0.5f,
                                     f_fit, DASH_COL_MUTED, right_metric);
                title_max_x = right_cursor - mw_fit - gap * 0.5f;
            } else {
                mw_min = dash_text_width(g, right_metric, f_min_metric);
                if (title_x + title_w * 0.90f + gap <= right_cursor - mw_min) {
                    dash_draw_text_right(g, right_cursor, outer.y + (hdr_h - f_min_metric) * 0.5f,
                                         f_min_metric, DASH_COL_MUTED, right_metric);
                    title_max_x = right_cursor - mw_min - gap * 0.5f;
                }
            }
        }
    }

    if (title && title[0] != '\0') {
        float avail_title = title_max_x - title_x;
        if (avail_title > 12.0f) {
            float tw = dash_text_width(g, title, f_hdr);
            float f_draw = f_hdr;
            float f_min_hdr = dash_gfx_px(g, 14.5f);
            DashRect tclip;
            if (tw > avail_title && tw > 1.0f) {
                f_draw = f_hdr * (avail_title / tw);
                if (f_draw < f_min_hdr) f_draw = f_min_hdr;
            }
            if (tw * (f_draw / f_hdr) > avail_title + 2.0f) {
                tclip.x = title_x - dash_gfx_px(g, 3.0f);
                tclip.y = outer.y;
                tclip.w = avail_title + dash_gfx_px(g, 5.0f);
                tclip.h = hdr_h;
                dash_gfx_clip_push(g, tclip);
                dash_draw_text(g, title_x, outer.y + (hdr_h - f_draw) * 0.5f,
                               f_draw, DASH_COL_TEXT, title);
                dash_gfx_clip_pop(g);
            } else {
                (void)tclip;
                dash_draw_text(g, title_x, outer.y + (hdr_h - f_draw) * 0.5f,
                               f_draw, DASH_COL_TEXT, title);
            }
        }
    }

    inner.x = outer.x + pad;
    inner.y = outer.y + hdr_h + pad * 0.6f;
    inner.w = outer.w - 2.0f * pad;
    inner.h = outer.h - hdr_h - pad * 1.4f;
    if (inner.w < 4.0f) inner.w = 4.0f;
    if (inner.h < 4.0f) inner.h = 4.0f;
    return inner;
}

void dash_draw_plot_grid(DashGfx *g, DashRect plot,
                         float x_min, float x_max, int x_divs,
                         float y_min, float y_max, int y_divs,
                         const char *x_label, const char *y_label,
                         int x_log) {
    float f_tick = dash_gfx_px(g, 14.5f);
    float r_well = dash_gfx_px(g, 8.0f);
    float tick_len = dash_gfx_px(g, 4.0f);
    DashColor tick_col;
    int i;
    char buf[32];

    if (!g || !g->initialized || plot.w <= 2.0f || plot.h <= 2.0f) return;
    if (x_divs < 2) x_divs = 2;
    if (y_divs < 2) y_divs = 2;

    /* Recessed carbon-graphite inner plot surface (r = 8 px) */
    dash_draw_round_rect(g, plot.x, plot.y, plot.w, plot.h, r_well,
                         dash_rgba_f(0.035f, 0.039f, 0.052f, 0.72f));
    tick_col = dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f);

    /* Horizontal grid lines & Y tick labels (with top/bottom vertical inset so stacked plots never collide) */
    for (i = 0; i <= y_divs; ++i) {
        float frac = (float)i / (float)y_divs;
        float py = plot.y + plot.h - frac * plot.h;
        float val = y_min + frac * (y_max - y_min);
        int is_zero = (fabsf(val) < (y_max - y_min) * 0.018f);
        float ty;

        if (i > 0 && i < y_divs) {
            if (is_zero) {
                dash_draw_rect(g, plot.x + 1.0f, py - 0.5f, plot.w - 2.0f, 1.2f, DASH_COL_GRID_AXIS);
            } else {
                dash_draw_rect(g, plot.x + 1.0f, py, plot.w - 2.0f, 1.0f, DASH_COL_GRID);
                dash_draw_rect(g, plot.x + 1.0f, py, tick_len, 1.0f, tick_col);
                dash_draw_rect(g, plot.x + plot.w - 1.0f - tick_len, py, tick_len, 1.0f, tick_col);
            }
        }

        if (fabsf(y_max - y_min) >= 20.0f) {
            snprintf(buf, sizeof(buf), "%.0f", val);
        } else if (fabsf(y_max - y_min) >= 2.0f) {
            snprintf(buf, sizeof(buf), "%.1f", val);
        } else {
            snprintf(buf, sizeof(buf), "%.2f", val);
        }

        ty = py - f_tick * 0.5f;
        if (i == y_divs) {
            ty += dash_gfx_px(g, 4.0f); /* Top tick inset downward */
        } else if (i == 0) {
            ty -= dash_gfx_px(g, 4.0f); /* Bottom tick inset upward */
        }
        dash_draw_text_right(g, plot.x - dash_gfx_px(g, 6.0f), ty,
                             f_tick, DASH_COL_MUTED, buf);
    }

    /* Vertical grid lines & X tick labels */
    for (i = 0; i <= x_divs; ++i) {
        float frac = (float)i / (float)x_divs;
        float px = plot.x + frac * plot.w;
        float val;
        int is_zero;

        if (x_log && x_min > 0.0f && x_max > x_min) {
            val = x_min * powf(x_max / x_min, frac);
            is_zero = 0;
        } else {
            val = x_min + frac * (x_max - x_min);
            is_zero = (fabsf(val) < (x_max - x_min) * 0.018f);
        }

        if (i > 0 && i < x_divs) {
            if (is_zero) {
                dash_draw_rect(g, px - 0.5f, plot.y + 1.0f, 1.2f, plot.h - 2.0f, DASH_COL_GRID_AXIS);
            } else {
                dash_draw_rect(g, px, plot.y + 1.0f, 1.0f, plot.h - 2.0f, DASH_COL_GRID);
                dash_draw_rect(g, px, plot.y + 1.0f, 1.0f, tick_len, tick_col);
                dash_draw_rect(g, px, plot.y + plot.h - 1.0f - tick_len, 1.0f, tick_len, tick_col);
            }
        }

        if (fabsf(val) >= 1000.0f) {
            snprintf(buf, sizeof(buf), "%.1fk", val * 1e-3f);
        } else if (fabsf(x_max - x_min) >= 10.0f) {
            snprintf(buf, sizeof(buf), "%.0f", val);
        } else {
            snprintf(buf, sizeof(buf), "%.2f", val);
        }
        if (x_label != NULL) {
            dash_draw_text_center(g, px, plot.y + plot.h + dash_gfx_px(g, 3.5f),
                                  f_tick, DASH_COL_MUTED, buf);
        }
    }

    /* Whisper-subtle translucent white specular rim around plot well */
    dash_draw_round_rect_outline(g, plot.x, plot.y, plot.w, plot.h, r_well, 1.0f,
                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.07f));

    if (x_label && x_label[0] != '\0') {
        dash_draw_text_right(g, plot.x + plot.w, plot.y + plot.h + f_tick + dash_gfx_px(g, 4.5f),
                             f_tick, DASH_COL_TEXT, x_label);
    }
    if (y_label && y_label[0] != '\0') {
        dash_draw_text(g, plot.x + dash_gfx_px(g, 6.0f), plot.y + dash_gfx_px(g, 4.0f),
                       f_tick, DASH_COL_MUTED, y_label);
    }
}
