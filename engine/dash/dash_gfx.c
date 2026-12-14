/* SPDX-License-Identifier: MIT */
#include "dash_gfx.h"
#include "dash_font_atlas.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
    glGenBuffers(1, &g->vbo);
    g->vert_cap = DASH_GFX_BATCH_VERTS;
    g->verts = (DashVert *)malloc((size_t)g->vert_cap * sizeof(DashVert));
    if (!g->vbo || !g->verts) {
        dash_gfx_cleanup(g);
        return 0;
    }
    glBindBuffer(GL_ARRAY_BUFFER, g->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)g->vert_cap * sizeof(DashVert)), NULL, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    g->initialized = 1;
    return 1;
}

void dash_gfx_cleanup(DashGfx *g) {
    if (!g) return;
    if (g->vbo)      { glDeleteBuffers(1, &g->vbo); g->vbo = 0u; }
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
    if (!g || !g->initialized || g->vert_count <= 0) return;
    glBindTexture(GL_TEXTURE_2D, g->bound_tex);
    glBindBuffer(GL_ARRAY_BUFFER, g->vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0,
                    (GLsizeiptr)((size_t)g->vert_count * sizeof(DashVert)),
                    g->verts);

    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(DashVert), (const void *)0);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(DashVert), (const void *)(2u * sizeof(float)));
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(DashVert), (const void *)(4u * sizeof(float)));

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
    ensure_tex_and_space(g, g->font_tex, 6);
    push_quad_cols(g,
                   x,     y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, left,
                   x + w, y,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, right,
                   x + w, y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, right,
                   x,     y + h, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, left);
}

void dash_draw_rect_grad_v(DashGfx *g, float x, float y, float w, float h, DashColor top, DashColor bot) {
    if (!g || !g->initialized || w <= 0.0f || h <= 0.0f) return;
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

void dash_draw_line(DashGfx *g, float x0, float y0, float x1, float y1, float thick_px, DashColor col) {
    float dx, dy, len, nx, ny, half, ex, ey;
    if (!g || !g->initialized || col.a <= 0.0f) return;
    if (thick_px < 1.0f) thick_px = 1.0f;
    dx = x1 - x0;
    dy = y1 - y0;
    len = hypotf(dx, dy);
    if (len < 1e-3f) return;

    half = 0.5f * thick_px;
    nx = (-dy / len) * half;
    ny = ( dx / len) * half;
    /* Subtle 0.35*half end-cap extension prevents hairline cracks at polyline joints */
    ex = (dx / len) * (0.35f * half);
    ey = (dy / len) * (0.35f * half);

    ensure_tex_and_space(g, g->font_tex, 6);
    push_quad_cols(g,
                   x0 - ex + nx, y0 - ey + ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x1 + ex + nx, y1 + ey + ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x1 + ex - nx, y1 + ey - ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                   x0 - ex - nx, y0 - ey - ny, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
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
    int i;
    if (!xs || !ys || count < 2) return;
    if (thick_px < 2.0f) thick_px = 2.0f;
    for (i = 0; i < count - 1; ++i) {
        dash_draw_line(g, xs[i], ys[i], xs[i + 1], ys[i + 1], thick_px, col);
    }
}

void dash_draw_polyline_dashed(DashGfx *g, const float *xs, const float *ys, int count,
                               float thick_px, float dash_px, float gap_px, DashColor col) {
    float period = dash_px + gap_px;
    float phase = 0.0f;
    int i;

    if (!xs || !ys || count < 2 || period <= 1.0f) return;
    if (thick_px < 2.0f) thick_px = 2.0f;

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

/* VIS-13: Min/Max per-pixel-column waveform rendering (zero peak aliasing!) */
void dash_draw_minmax_trace(DashGfx *g, DashRect plot,
                            const float *y_samples, int n_samples,
                            float y_min, float y_max,
                            float line_px, DashColor col) {
    int cols;
    int col_idx;
    float inv_span;
    float prev_x = 0.0f;
    float prev_y = 0.0f;

    if (!g || !g->initialized || !y_samples || n_samples < 2 || plot.w < 4.0f || plot.h < 4.0f) return;
    if (line_px < 2.0f) line_px = 2.0f;
    inv_span = (fabsf(y_max - y_min) > 1e-9f) ? (1.0f / (y_max - y_min)) : 1.0f;
    cols = (int)plot.w;
    if (cols > 1920) cols = 1920;

    if (n_samples <= cols) {
        for (col_idx = 0; col_idx < n_samples - 1; ++col_idx) {
            float x0 = plot.x + ((float)col_idx / (float)(n_samples - 1)) * plot.w;
            float x1 = plot.x + ((float)(col_idx + 1) / (float)(n_samples - 1)) * plot.w;
            float y0 = plot.y + plot.h - ((y_samples[col_idx] - y_min) * inv_span) * plot.h;
            float y1 = plot.y + plot.h - ((y_samples[col_idx + 1] - y_min) * inv_span) * plot.h;
            dash_draw_line(g, x0, y0, x1, y1, line_px, col);
        }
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

        /* Vertical min..max envelope bar ensures every spike/ripple is drawn */
        if (py_lo - py_hi < line_px) {
            dash_draw_rect(g, px - 0.5f * line_px, py_mid - 0.5f * line_px, line_px, line_px, col);
        } else {
            dash_draw_rect(g, px - 0.5f * line_px, py_hi, line_px, py_lo - py_hi, col);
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
    if (!g || !g->initialized) return;

    if (shape == DASH_MARKER_SQUARE) {
        dash_draw_rect(g, cx - r, cy - r, 2.0f * r, 2.0f * r, col);
    } else if (shape == DASH_MARKER_CROSS) {
        dash_draw_line(g, cx - r, cy - r, cx + r, cy + r, 2.2f, col);
        dash_draw_line(g, cx - r, cy + r, cx + r, cy - r, 2.2f, col);
    } else if (shape == DASH_MARKER_DIAMOND) {
        ensure_tex_and_space(g, g->font_tex, 6);
        push_quad_cols(g,
                       cx,     cy - r, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       cx + r, cy,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       cx,     cy + r, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col,
                       cx - r, cy,     DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
    } else {
        /* 8-sided octagon approximation of filled circle */
        int k;
        for (k = 0; k < 8; ++k) {
            float a0 = (float)k * (6.2831853f / 8.0f);
            float a1 = (float)(k + 1) * (6.2831853f / 8.0f);
            ensure_tex_and_space(g, g->font_tex, 3);
            push_vert(g, cx, cy, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
            push_vert(g, cx + cosf(a0) * r, cy + sinf(a0) * r, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
            push_vert(g, cx + cosf(a1) * r, cy + sinf(a1) * r, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
        }
    }
}

void dash_draw_arrow(DashGfx *g, float x0, float y0, float x1, float y1,
                     float thick_px, float head_px, DashColor col) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = hypotf(dx, dy);
    float ux, uy, nx, ny, bx, by;
    if (len < 2.0f) return;
    ux = dx / len;
    uy = dy / len;
    nx = -uy;
    ny = ux;
    if (head_px > len * 0.45f) head_px = len * 0.45f;
    bx = x1 - ux * head_px;
    by = y1 - uy * head_px;
    dash_draw_line(g, x0, y0, bx, by, thick_px, col);

    ensure_tex_and_space(g, g->font_tex, 3);
    push_vert(g, x1, y1, DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
    push_vert(g, bx + nx * (0.55f * head_px), by + ny * (0.55f * head_px), DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
    push_vert(g, bx - nx * (0.55f * head_px), by - ny * (0.55f * head_px), DASH_FONT_WHITE_U, DASH_FONT_WHITE_V, col);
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
 * UTF-8 Decoder & Anti-Aliased Glyph Atlas Text Rendering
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
    scale = height_px / (float)(DASH_FONT_CELL_H - 2u);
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
    scale = height_px / (float)(DASH_FONT_CELL_H - 2u);

    while (*p != '\0') {
        uint32_t cp = utf8_next(&p);
        const DashGlyphInfo *gi = lookup_glyph(cp);
        float gw = (float)gi->w * scale;
        float gh = (float)gi->h * scale;
        float gx = pen_x - 1.5f * scale;
        float gy = y;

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
 * High-Level Instrumentation Widgets (Cards, Badges, Scientific Grid)
 * ============================================================================ */
void dash_draw_badge(DashGfx *g, float x, float y, float height_px,
                     DashColor accent, DashColor bg, const char *utf8) {
    float pad_x = height_px * 0.40f;
    float pad_y = height_px * 0.14f;
    float tw = dash_text_width(g, utf8, height_px);
    float bw = tw + 2.0f * pad_x;
    float bh = height_px + 2.0f * pad_y;

    dash_draw_rect(g, x, y, bw, bh, bg);
    dash_draw_rect_outline(g, x, y, bw, bh, 1.0f, accent);
    dash_draw_text(g, x + pad_x, y + pad_y, height_px, accent, utf8);
}

float dash_draw_badge_right(DashGfx *g, float x_right, float y, float height_px,
                            DashColor accent, DashColor bg, const char *utf8) {
    float pad_x = height_px * 0.40f;
    float tw = dash_text_width(g, utf8, height_px);
    float bw = tw + 2.0f * pad_x;
    dash_draw_badge(g, x_right - bw, y, height_px, accent, bg, utf8);
    return bw;
}

DashRect dash_draw_card(DashGfx *g, DashRect outer, DashColor accent,
                        const char *title, const char *prov_tag, const char *right_metric) {
    float hdr_h = dash_gfx_px(g, 34.0f);
    float pad   = dash_gfx_px(g, 10.0f);
    float f_hdr = dash_gfx_px(g, 20.0f);
    float f_tag = dash_gfx_px(g, 16.0f);
    float right_cursor = outer.x + outer.w - pad;
    DashRect inner;

    dash_draw_rect(g, outer.x, outer.y, outer.w, outer.h, DASH_COL_CARD);
    dash_draw_rect(g, outer.x, outer.y, outer.w, hdr_h, DASH_COL_CARD_HDR);
    /* Crisp top accent gradient bar */
    dash_draw_rect_grad_h(g, outer.x, outer.y, outer.w, dash_gfx_px(g, 3.0f),
                          accent, dash_rgba_f(accent.r, accent.g, accent.b, 0.25f));
    dash_draw_rect_outline(g, outer.x, outer.y, outer.w, outer.h, 1.0f, DASH_COL_BORDER);
    dash_draw_rect(g, outer.x + 1.0f, outer.y + hdr_h, outer.w - 2.0f, 1.0f, DASH_COL_BORDER);

    if (prov_tag && prov_tag[0] != '\0') {
        DashColor tag_bg = dash_rgba_f(accent.r, accent.g, accent.b, 0.16f);
        float bw = dash_draw_badge_right(g, right_cursor,
                                         outer.y + (hdr_h - f_tag * 1.28f) * 0.5f,
                                         f_tag, accent, tag_bg, prov_tag);
        right_cursor -= bw + pad;
    }

    float title_max_x = right_cursor;
    if (right_metric && right_metric[0] != '\0') {
        float mw = dash_text_width(g, right_metric, f_tag);
        float title_w = (title && title[0] != '\0') ? dash_text_width(g, title, f_hdr) : 0.0f;
        if (outer.x + pad + title_w + pad <= right_cursor - mw) {
            dash_draw_text_right(g, right_cursor, outer.y + (hdr_h - f_tag) * 0.5f + 1.0f,
                                 f_tag, DASH_COL_MUTED, right_metric);
            title_max_x = right_cursor - mw - pad * 0.5f;
        }
    }

    if (title && title[0] != '\0') {
        DashRect tclip = { outer.x + pad, outer.y, title_max_x - (outer.x + pad), hdr_h };
        if (tclip.w > 8.0f) {
            dash_gfx_clip_push(g, tclip);
            dash_draw_text(g, outer.x + pad, outer.y + (hdr_h - f_hdr) * 0.5f + 1.0f,
                           f_hdr, DASH_COL_TEXT, title);
            dash_gfx_clip_pop(g);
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
    float f_tick = dash_gfx_px(g, 15.0f);
    int i;
    char buf[32];

    if (x_divs < 2) x_divs = 2;
    if (y_divs < 2) y_divs = 2;

    dash_draw_rect(g, plot.x, plot.y, plot.w, plot.h, dash_hex(0x0D1420u, 0.88f));

    /* Horizontal grid lines & Y tick labels */
    for (i = 0; i <= y_divs; ++i) {
        float frac = (float)i / (float)y_divs;
        float py = plot.y + plot.h - frac * plot.h;
        float val = y_min + frac * (y_max - y_min);
        DashColor lc = (fabsf(val) < (y_max - y_min) * 0.02f) ? DASH_COL_GRID_AXIS : DASH_COL_GRID;
        dash_draw_rect(g, plot.x, py, plot.w, 1.0f, lc);

        if (fabsf(y_max - y_min) >= 20.0f) {
            snprintf(buf, sizeof(buf), "%.0f", val);
        } else if (fabsf(y_max - y_min) >= 2.0f) {
            snprintf(buf, sizeof(buf), "%.1f", val);
        } else {
            snprintf(buf, sizeof(buf), "%.2f", val);
        }
        dash_draw_text_right(g, plot.x - dash_gfx_px(g, 5.0f), py - f_tick * 0.5f,
                             f_tick, DASH_COL_MUTED, buf);
    }

    /* Vertical grid lines & X tick labels */
    for (i = 0; i <= x_divs; ++i) {
        float frac = (float)i / (float)x_divs;
        float px = plot.x + frac * plot.w;
        float val;
        dash_draw_rect(g, px, plot.y, 1.0f, plot.h, DASH_COL_GRID);
        if (x_log && x_min > 0.0f && x_max > x_min) {
            val = x_min * powf(x_max / x_min, frac);
        } else {
            val = x_min + frac * (x_max - x_min);
        }
        if (fabsf(val) >= 1000.0f) {
            snprintf(buf, sizeof(buf), "%.1fk", val * 1e-3f);
        } else if (fabsf(x_max - x_min) >= 10.0f) {
            snprintf(buf, sizeof(buf), "%.0f", val);
        } else {
            snprintf(buf, sizeof(buf), "%.2f", val);
        }
        if (x_label != NULL) {
            dash_draw_text_center(g, px, plot.y + plot.h + dash_gfx_px(g, 3.0f),
                                  f_tick, DASH_COL_MUTED, buf);
        }
    }

    dash_draw_rect_outline(g, plot.x, plot.y, plot.w, plot.h, 1.0f, DASH_COL_BORDER);

    if (x_label && x_label[0] != '\0') {
        dash_draw_text_right(g, plot.x + plot.w, plot.y + plot.h + f_tick + dash_gfx_px(g, 4.0f),
                             f_tick, DASH_COL_TEXT, x_label);
    }
    if (y_label && y_label[0] != '\0') {
        dash_draw_text(g, plot.x + dash_gfx_px(g, 4.0f), plot.y + dash_gfx_px(g, 3.0f),
                       f_tick, DASH_COL_MUTED, y_label);
    }
}
