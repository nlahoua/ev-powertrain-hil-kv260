// SPDX-License-Identifier: MIT
#ifndef PRESENTATION_H
#define PRESENTATION_H

#include "city_scene.h"
#include "fpga_filters.h"
#include "hud.h"
#include "input.h"

#define PRES_NUM_CHAPTERS 8
#define PRES_TOTAL_SEC    96.0f

typedef struct {
    int active;
    int loop;
    float time_sec;
    int chapter;
    int wp_idx;
    int prev_chapter;
    int last_fpga_step;
    const char *title;
    const char *subtitle;
} Presentation;

void presentation_init(Presentation *p, int active, int loop);
void presentation_toggle(Presentation *p, CityScene *scene, FpgaFilters *fpga);
void presentation_seek(Presentation *p, CityScene *scene, FpgaFilters *fpga, float t_sec);
int  presentation_update(Presentation *p, CityScene *scene, FpgaFilters *fpga,
                         InputState *in, float dt);
void presentation_fill_hud(const Presentation *p, HudMetrics *m);

#endif /* PRESENTATION_H */
