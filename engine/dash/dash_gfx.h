/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Mali-400 MP2 OpenGL ES 2.0 Batched Instrumentation Renderer
 * Constraints: GLES 2.0 / GLSL ES 1.00 ONLY, mediump FS, zero glLineWidth reliance,
 *              quad-extruded >=2px polylines, anti-aliased UTF-8 font atlas, Okabe-Ito theme.
 */
#ifndef DASH_GFX_H
#define DASH_GFX_H

#include <stdint.h>
#include <GLES2/gl2.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float r, g, b, a;
} DashColor;

typedef struct {
    float x, y, w, h;
} DashRect;

typedef enum {
    DASH_MARKER_CIRCLE  = 0,
    DASH_MARKER_DIAMOND = 1,
    DASH_MARKER_SQUARE  = 2,
    DASH_MARKER_CROSS   = 3
} DashGlyphMarker;

/* ============================================================================
 * VIS-18 Beamer & Okabe-Ito Color-Blind-Safe Palette
 * ============================================================================ */
static inline DashColor dash_rgba_f(float r, float g, float b, float a) {
    DashColor c = { r, g, b, a };
    return c;
}

static inline DashColor dash_hex(uint32_t rgb, float a) {
    DashColor c;
    c.r = (float)((rgb >> 16) & 0xFFu) / 255.0f;
    c.g = (float)((rgb >>  8) & 0xFFu) / 255.0f;
    c.b = (float)((rgb      ) & 0xFFu) / 255.0f;
    c.a = a;
    return c;
}

#define DASH_COL_BG          dash_hex(0x0B1018u, 0.96f)
#define DASH_COL_BG_SOLID    dash_hex(0x0B1018u, 1.00f)
#define DASH_COL_CARD        dash_hex(0x121A26u, 0.94f)
#define DASH_COL_CARD_HDR    dash_hex(0x172233u, 0.96f)
#define DASH_COL_BORDER      dash_hex(0x24364Eu, 1.00f)
#define DASH_COL_GRID        dash_hex(0x1E2D42u, 0.85f)
#define DASH_COL_GRID_AXIS   dash_hex(0x334B6Bu, 1.00f)
#define DASH_COL_TEXT        dash_hex(0xE2E8F0u, 1.00f)
#define DASH_COL_MUTED       dash_hex(0x94A3B8u, 1.00f)

/* Okabe-Ito color-blind-safe series colors */
#define DASH_COL_CYAN        dash_hex(0x38BDF8u, 1.00f) /* Measured primary */
#define DASH_COL_AMBER       dash_hex(0xF59E0Bu, 1.00f) /* Theory overlay / dashed */
#define DASH_COL_VIOLET      dash_hex(0xA78BFAu, 1.00f) /* Secondary measured */
#define DASH_COL_TEAL        dash_hex(0x2DD4BFu, 1.00f) /* Reference / setpoint / pass */
#define DASH_COL_CORAL       dash_hex(0xFB7185u, 1.00f) /* Warning / derating */
#define DASH_COL_CRIMSON     dash_hex(0xF43F5Eu, 1.00f) /* Trip / fault / deadline */

#define DASH_GFX_BATCH_VERTS 16384

typedef struct {
    float x, y, u, v;
    float r, g, b, a;
} DashVert;

typedef struct {
    GLuint    prog;
    GLuint    font_tex;
    GLuint    vbo;
    GLint     u_tex;

    GLuint    bound_tex;
    DashVert *verts;
    int       vert_count;
    int       vert_cap;
    int       draw_calls;

    int       win_w;
    int       win_h;
    float     ui_scale;
    int       scissor_active;
    int       initialized;
} DashGfx;

int   dash_gfx_init(DashGfx *g);
void  dash_gfx_cleanup(DashGfx *g);

void  dash_gfx_begin(DashGfx *g, int win_w, int win_h);
void  dash_gfx_flush(DashGfx *g);
void  dash_gfx_end(DashGfx *g);

void  dash_gfx_clip_push(DashGfx *g, DashRect r);
void  dash_gfx_clip_pop(DashGfx *g);

/* Responsive font sizing helpers (1080p: >=20 px body; 720p: crisp proportional) */
float dash_gfx_px(const DashGfx *g, float px_at_1080p);

/* Primitive drawing (batched, quad-extruded, zero glLineWidth) */
void  dash_draw_rect(DashGfx *g, float x, float y, float w, float h, DashColor col);
void  dash_draw_rect_grad_h(DashGfx *g, float x, float y, float w, float h, DashColor left, DashColor right);
void  dash_draw_rect_grad_v(DashGfx *g, float x, float y, float w, float h, DashColor top, DashColor bot);
void  dash_draw_rect_outline(DashGfx *g, float x, float y, float w, float h, float thick_px, DashColor col);
void  dash_draw_line(DashGfx *g, float x0, float y0, float x1, float y1, float thick_px, DashColor col);
void  dash_draw_line_dashed(DashGfx *g, float x0, float y0, float x1, float y1,
                            float thick_px, float dash_px, float gap_px, DashColor col);
void  dash_draw_polyline(DashGfx *g, const float *xs, const float *ys, int count,
                         float thick_px, DashColor col);
void  dash_draw_polyline_dashed(DashGfx *g, const float *xs, const float *ys, int count,
                                float thick_px, float dash_px, float gap_px, DashColor col);
void  dash_draw_area(DashGfx *g, const float *xs, const float *ys, int count,
                     float baseline_y, DashColor col_top, DashColor col_bot);

/* VIS-13 Min/Max per-pixel-column waveform renderer */
void  dash_draw_minmax_trace(DashGfx *g, DashRect plot,
                             const float *y_samples, int n_samples,
                             float y_min, float y_max,
                             float line_px, DashColor col);

void  dash_draw_marker(DashGfx *g, float cx, float cy, float radius_px,
                       DashGlyphMarker shape, DashColor col);
void  dash_draw_arrow(DashGfx *g, float x0, float y0, float x1, float y1,
                      float thick_px, float head_px, DashColor col);

/* Textured RGBA quad (LaTeX formulas VIS-17, Efficiency Map heatmap VIS-08) */
void  dash_draw_texture(DashGfx *g, GLuint tex, float x, float y, float w, float h,
                        int flip_v, DashColor tint);

/* Anti-aliased UTF-8 monospace text (ASCII + DE Umlauts + scientific symbols) */
float dash_text_width(const DashGfx *g, const char *utf8, float height_px);
void  dash_draw_text(DashGfx *g, float x, float y, float height_px, DashColor col, const char *utf8);
void  dash_draw_text_right(DashGfx *g, float x_right, float y, float height_px, DashColor col, const char *utf8);
void  dash_draw_text_center(DashGfx *g, float cx, float y, float height_px, DashColor col, const char *utf8);

/* High-level instrumentation widgets */
void  dash_draw_badge(DashGfx *g, float x, float y, float height_px,
                      DashColor accent, DashColor bg, const char *utf8);
float dash_draw_badge_right(DashGfx *g, float x_right, float y, float height_px,
                            DashColor accent, DashColor bg, const char *utf8);

/* Returns inner content DashRect inside a dark slate instrumentation card */
DashRect dash_draw_card(DashGfx *g, DashRect outer, DashColor accent,
                        const char *title, const char *prov_tag, const char *right_metric);

/* Standard scientific plot grid with major lines & formatted tick labels */
void  dash_draw_plot_grid(DashGfx *g, DashRect plot,
                          float x_min, float x_max, int x_divs,
                          float y_min, float y_max, int y_divs,
                          const char *x_label, const char *y_label,
                          int x_log);

#ifdef __cplusplus
}
#endif

#endif /* DASH_GFX_H */
