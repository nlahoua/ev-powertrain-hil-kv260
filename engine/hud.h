// SPDX-License-Identifier: MIT
#ifndef HUD_H
#define HUD_H

#include <GLES2/gl2.h>
#include <stdint.h>

typedef struct {
    /* Rendering / Display pacing */
    float fps;
    float frame_ms;
    float worst_ms;
    int win_w;
    int win_h;
    int vp_w;
    int vp_h;
    int dyn_tier;
    int msaa;
    unsigned draws;
    unsigned verts_main;
    unsigned verts_cars;
    int recording_offline;

    /* FPGA Programmable Logic accelerator */
    int fpga_available;
    int fpga_visible;
    int fpga_preset;
    int fpga_fullres;
    int fpga_hw_fault;
    float fpga_ms;
    uint32_t fpga_cycles;
    uint64_t fpga_frames;

    /* Vehicle & scene state */
    float speed_kmh;
    int braking;
    int boosting;
    const char *mode_name;
    const char *cam_name;
    const char *mood_name;

    /* Presentation director banner */
    int pres_active;
    int pres_chapter;
    int pres_chapters_total;
    float pres_progress;
    const char *pres_title;
    const char *pres_subtitle;
} HudMetrics;

#define HUD_HIST_LEN 48

typedef struct {
    GLuint prog;
    GLuint atlas_tex;
    GLuint vbo;
    GLint u_tex;
    void *vert_buf;

    int visible;
    float hist_ms[HUD_HIST_LEN];
    int hist_idx;
    int hist_count;

    float cpu_pct;
    float ps_temp_c;
    float pl_temp_c;
    float power_w;
    float rss_mb;
    int has_cpu;
    int has_ps_temp;
    int has_pl_temp;
    int has_power;
    int hwmon_scanned;
    char path_ps_temp[128];
    char path_pl_temp[128];
    char path_power[128];
    double last_sys_t;
    unsigned long long prev_idle;
    unsigned long long prev_total;
} HudOverlay;

int  hud_init(HudOverlay *h, int visible);
void hud_toggle(HudOverlay *h);
void hud_push_frametime(HudOverlay *h, float ms);
void hud_render(HudOverlay *h, const HudMetrics *m);
void hud_get_sys_stats(const HudOverlay *h, float *cpu_pct, float *rss_mb,
                       float *power_w, float *ps_temp_c, float *pl_temp_c);
void hud_cleanup(HudOverlay *h);

#endif /* HUD_H */
