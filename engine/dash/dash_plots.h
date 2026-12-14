/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E – Complete 12-Graph Scientific Dashboard Renderer (VIS-01..VIS-20)
 * Renders Modes A-E, all 12 graphs with side-by-side theory overlays, LaTeX formulas,
 * provenance tags, persistent SIM-07 thermal time-lapse banner, 7-Act bar & Live Menu.
 */
#ifndef DASH_PLOTS_H
#define DASH_PLOTS_H

#include "dash_gfx.h"
#include "dash_png.h"
#include "dash_state.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    DashGfx         gfx;
    DashFormulaBank formulas;
    GLuint          eff_tex;
    int             view_3d_road;   /* 0 = 3D IPMSM Digital Twin Studio, 1 = 3D Road Test */
    int             initialized;
} DashRenderer;

int  dash_renderer_init(DashRenderer *r, const char *assets_dir);
void dash_renderer_cleanup(DashRenderer *r);

/* Render full Mode A..E dashboard overlay for current viewport (1280x720 / 1920x1080) */
void dash_renderer_draw(DashRenderer *r, OdeDashState *st, int win_w, int win_h);

/* Render an individual scientific plot (VIS-01 .. VIS-12) inside rect */
void dash_plot_render_graph(DashRenderer *r, const OdeDashState *st,
                            DashGraphId gid, DashRect rect);

/* Map graph ID to its corresponding LaTeX formula texture ID (VIS-17) */
DashFormulaId dash_graph_formula_id(DashGraphId gid);

#ifdef __cplusplus
}
#endif

#endif /* DASH_PLOTS_H */
