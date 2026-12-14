/* SPDX-License-Identifier: MIT */
#ifndef DASH_3D_TWIN_H
#define DASH_3D_TWIN_H

#include "dash_state.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Dash3dTwin Dash3dTwin;

Dash3dTwin *dash_3d_twin_create(void);
void        dash_3d_twin_destroy(Dash3dTwin *tw);

/* Render the live 3D IPMSM + SiC Inverter + Dyno Digital Twin into sub-viewport
 * (vp_x, vp_y from top-left in pixels, vp_w x vp_h) inside window (win_w x win_h).
 * Leaves GL state clean (depth test off, cull off, scissor off, program 0, VBO 0)
 * so 2D DashGfx overlay renders cleanly afterwards. */
void        dash_3d_twin_render(Dash3dTwin *tw, const OdeDashState *st,
                                int vp_x, int vp_y, int vp_w, int vp_h,
                                int win_w, int win_h, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* DASH_3D_TWIN_H */
