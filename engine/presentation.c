// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "presentation.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    float t_start;
    float t_end;
    SceneMode mode;
    DriveCamMode cam;
    int mood;
    int fpga_vis;
    int fpga_preset;
    const char *title;
    const char *subtitle;
} PresChapter;

static const PresChapter K_CHAPTERS[PRES_NUM_CHAPTERS] = {
    {  0.0f, 12.0f, MODE_DRIVE,    CAM_CHASE, 0, 1, 0,
       "GOLDEN HOUR CRUISE",
       "GLES2 PBR | Baked Sun + FPGA 2x2 PiP" },
    { 12.0f, 23.0f, MODE_DRIVE,    CAM_HOOD,  0, 1, 0,
       "TURBO SPRINT & HOOD CAM",
       "Specular Road & Dynamic Resolution" },
    { 23.0f, 35.0f, MODE_DRIVE,    CAM_CHASE, 0, 1, 1,
       "DOWNTOWN TURN & 1x4 STRIP",
       "FPGA P1: Sharpen + Retro Synthwave" },
    { 35.0f, 49.0f, MODE_DRIVE,    CAM_CHASE, 1, 1, 1,
       "RAINY NEON MIDNIGHT",
       "Wet Asphalt, Rain & Live Cubemap" },
    { 49.0f, 60.0f, MODE_DRIVE,    CAM_ORBIT, 1, 1, 2,
       "HERO CAR 360 PBR ORBIT",
       "Smooth Mesh + Gray Sobel / NV PiP" },
    { 60.0f, 72.0f, MODE_DRIVE,    CAM_CHASE, 2, 0, 0,
       "TROPICAL AFTERNOON",
       "Clean Full-Screen Post-FX -> PiP" },
    { 72.0f, 84.0f, MODE_FREEWALK, CAM_CHASE, 2, 1, 0,
       "AERIAL SKYLINE SURVEY",
       "Freewalk Pan: Boulevard & Skyline" },
    { 84.0f, 96.0f, MODE_AUTOPILOT,CAM_CHASE, 0, 1, 0,
       "AUTOPILOT CINEMA FINALE",
       "Full KV260 PS+PL Showcase Loop" }
};

/* Closed clockwise-west city block loop (WP 0=launch, WPs 1..11 = closed loop) */
static const vec3 K_CIRCUIT[] = {
    {   3.0f, 0.0f,  145.0f }, /*  0: Start South Ocean Drive */
    {   3.0f, 0.0f,   80.0f }, /*  1: Rejoin Ocean Drive Northbound (after loop turn) */
    {   3.0f, 0.0f,   12.0f }, /*  2: Mid Ocean Drive */
    {   3.0f, 0.0f,  -48.0f }, /*  3: North Ocean Drive approach */
    {   1.5f, 0.0f,  -84.0f }, /*  4: Corner into Z=-90 Westbound */
    { -16.0f, 0.0f,  -90.0f }, /*  5: Cross street Z=-90 Westbound */
    { -50.0f, 0.0f,  -90.0f }, /*  6: Approaching Downtown Ave */
    { -63.5f, 0.0f,  -82.0f }, /*  7: Turn South onto Downtown Ave */
    { -64.0f, 0.0f,  -12.0f }, /*  8: Downtown Ave Southbound */
    { -64.0f, 0.0f,   76.0f }, /*  9: Downtown approaching Z=+90 */
    { -55.0f, 0.0f,   90.0f }, /* 10: Corner into Z=+90 Eastbound */
    { -12.0f, 0.0f,   90.0f }  /* 11: Approaching Ocean Drive Eastbound -> wraps to 1 */
};
#define K_CIRCUIT_N ((int)(sizeof(K_CIRCUIT) / sizeof(K_CIRCUIT[0])))

static float wrap_angle(float a) {
    while (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

static int find_chapter(float t) {
    for (int i = 0; i < PRES_NUM_CHAPTERS; ++i) {
        if (t >= K_CHAPTERS[i].t_start && t < K_CHAPTERS[i].t_end) return i;
    }
    return PRES_NUM_CHAPTERS - 1;
}

static void apply_chapter_state(Presentation *p, CityScene *scene, FpgaFilters *fpga,
                                  int ch, float ch_local_t) {
    const PresChapter *c = &K_CHAPTERS[ch];
    if (scene->mood != c->mood) {
        city_scene_set_mood(scene, c->mood);
    }

    if (ch != p->prev_chapter) {
        scene->mode = c->mode;
        scene->drive_cam = c->cam;
        if (c->mode == MODE_DRIVE && p->prev_chapter == 7) {
            /* Clean reset on loop restart after autopilot finale */
            scene->player_pos = v3(3.0f, 0.0f, 145.0f);
            scene->player_yaw = 0.0f;
            scene->player_speed = 14.0f;
            p->wp_idx = 1;
        } else if (c->mode == MODE_FREEWALK) {
            scene->free_yaw = 0.45f;
            scene->free_pitch = -0.22f;
            scene->cam_pos = v3(22.0f, 18.0f, 58.0f);
        } else if (c->mode == MODE_AUTOPILOT) {
            scene->autopilot_t = 0.0f;
        }
        p->last_fpga_step = -1;
        p->prev_chapter = ch;
    }

    /* Fine sub-chapter transitions showcase extra presets & clean toggle */
    int want_vis = c->fpga_vis;
    int want_pre = c->fpga_preset;
    if (ch == 3 && ch_local_t >= 7.0f) {
        want_vis = 1;
        want_pre = 0; /* Switch back to 2x2 neon/thermal/emboss/nv at midnight */
    } else if (ch == 5 && ch_local_t >= 7.0f) {
        want_vis = 1;
        want_pre = 0; /* Restore FPGA PiP after clean fullscreen view */
    }

    if (fpga && fpga->available) {
        int step_key = (want_vis << 4) | (want_pre & 0xF);
        if (p->last_fpga_step != step_key) {
            fpga->visible = want_vis;
            fpga->preset = want_pre;
            p->last_fpga_step = step_key;
        }
    }
}

static void drive_pure_pursuit(Presentation *p, const CityScene *scene,
                               InputState *in, float target_speed, int want_boost) {
    vec3 pos = scene->player_pos;
    vec3 wp = K_CIRCUIT[p->wp_idx];
    float dx = wp.x - pos.x;
    float dz = wp.z - pos.z;
    float dist = sqrtf(dx * dx + dz * dz);

    /* Advance waypoint when close, wrapping 11 -> 1 for seamless loop */
    if (dist < 13.0f) {
        p->wp_idx++;
        if (p->wp_idx >= K_CIRCUIT_N) p->wp_idx = 1;
        wp = K_CIRCUIT[p->wp_idx];
    }

    int next_idx = p->wp_idx + 1;
    if (next_idx >= K_CIRCUIT_N) next_idx = 1;
    vec3 wp_next = K_CIRCUIT[next_idx];

    /* Blend lookahead onto next segment when approaching a corner */
    float lookahead = 10.0f + 0.30f * fabsf(scene->player_speed);
    if (lookahead > 22.0f) lookahead = 22.0f;
    float corner_blend = (dist < lookahead) ? (1.0f - dist / lookahead) * 0.55f : 0.0f;
    vec3 aim = v3(wp.x + (wp_next.x - wp.x) * corner_blend,
                  0.0f,
                  wp.z + (wp_next.z - wp.z) * corner_blend);

    /* Traffic avoidance: shift lateral target if an AI car is directly ahead */
    vec3 fwd = v3(-sinf(scene->player_yaw), 0.0f, -cosf(scene->player_yaw));
    vec3 right = v3(cosf(scene->player_yaw), 0.0f, -sinf(scene->player_yaw));
    float avoid_lat = 0.0f;
    for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
        vec3 d = v3_sub(scene->traffic[i].pos, pos);
        float along = d.x * fwd.x + d.z * fwd.z;
        float lat   = d.x * right.x + d.z * right.z;
        if (along > 1.5f && along < 26.0f && fabsf(lat) < 3.4f) {
            float push = (lat >= 0.0f) ? -3.8f : 3.8f;
            float w = (26.0f - along) / 24.5f;
            avoid_lat += push * w;
            if (along < 12.0f && target_speed > 13.0f) target_speed = 13.0f;
        }
    }
    if (avoid_lat >  4.2f) avoid_lat =  4.2f;
    if (avoid_lat < -4.2f) avoid_lat = -4.2f;
    aim.x += right.x * avoid_lat;
    aim.z += right.z * avoid_lat;

    /* Steering error: positive angle_err = target to right = positive in->steer */
    vec3 to_aim = v3_sub(aim, pos);
    float dot_fwd = to_aim.x * fwd.x + to_aim.z * fwd.z;
    float dot_right = to_aim.x * right.x + to_aim.z * right.z;
    float angle_err = wrap_angle(atan2f(dot_right, dot_fwd));

    float steer_cmd = angle_err * 1.45f;
    if (steer_cmd >  1.0f) steer_cmd =  1.0f;
    if (steer_cmd < -1.0f) steer_cmd = -1.0f;
    in->steer = steer_cmd;

    /* Slow down gracefully before sharp turns */
    float corner_speed = target_speed;
    if (fabsf(angle_err) > 0.35f && corner_speed > 13.0f) {
        corner_speed = 13.0f;
    } else if (fabsf(angle_err) > 0.18f && corner_speed > 18.0f) {
        corner_speed = 18.0f;
    }

    in->boost = (want_boost && fabsf(angle_err) < 0.16f) ? 1 : 0;
    if (scene->player_speed > corner_speed + 2.5f) {
        in->brake = 1;
        in->throttle = 0.0f;
    } else {
        float err = corner_speed - scene->player_speed;
        float th = err * 0.28f + 0.14f;
        if (th < 0.0f) th = 0.0f;
        if (th > 1.0f) th = 1.0f;
        in->throttle = th;
    }
}

void presentation_init(Presentation *p, int active, int loop) {
    if (!p) return;
    memset(p, 0, sizeof(*p));
    p->active = active ? 1 : 0;
    p->loop = loop ? 1 : 0;
    p->wp_idx = 1;
    p->prev_chapter = -1;
    p->last_fpga_step = -1;
    p->title = K_CHAPTERS[0].title;
    p->subtitle = K_CHAPTERS[0].subtitle;
}

void presentation_toggle(Presentation *p, CityScene *scene, FpgaFilters *fpga) {
    if (!p) return;
    p->active = !p->active;
    printf("[presentation] Tour mode: %s\n", p->active ? "ON" : "OFF");
    if (p->active && scene) {
        presentation_seek(p, scene, fpga, 0.0f);
    }
}

void presentation_seek(Presentation *p, CityScene *scene, FpgaFilters *fpga, float t_sec) {
    if (!p || !scene) return;
    if (t_sec < 0.0f) t_sec = 0.0f;
    if (p->loop && t_sec >= PRES_TOTAL_SEC) {
        t_sec = fmodf(t_sec, PRES_TOTAL_SEC);
    } else if (t_sec > PRES_TOTAL_SEC) {
        t_sec = PRES_TOTAL_SEC;
    }

    city_scene_reset(scene);
    p->time_sec = 0.0f;
    p->wp_idx = 1;
    p->prev_chapter = -1;
    p->last_fpga_step = -1;
    scene->player_speed = 14.0f;

    /* Fast-forward CPU simulation in fixed 40 ms steps for exact circuit state */
    const float step_dt = 0.04f;
    int steps = (int)(t_sec / step_dt);
    int was_active = p->active;
    p->active = 1;
    for (int i = 0; i < steps; ++i) {
        InputState sim_in;
        memset(&sim_in, 0, sizeof(sim_in));
        sim_in.mood_req = -1;
        presentation_update(p, scene, fpga, &sim_in, step_dt);
        city_scene_update(scene, &sim_in, step_dt);
    }
    float rem = t_sec - (float)steps * step_dt;
    if (rem > 0.001f) {
        InputState sim_in;
        memset(&sim_in, 0, sizeof(sim_in));
        sim_in.mood_req = -1;
        presentation_update(p, scene, fpga, &sim_in, rem);
        city_scene_update(scene, &sim_in, rem);
    }
    p->active = was_active;
}

int presentation_update(Presentation *p, CityScene *scene, FpgaFilters *fpga,
                        InputState *in, float dt) {
    if (!p || !p->active || !scene || !in) return 0;

    p->time_sec += dt;
    if (p->time_sec >= PRES_TOTAL_SEC) {
        if (!p->loop) {
            p->time_sec = PRES_TOTAL_SEC;
            p->chapter = PRES_NUM_CHAPTERS - 1;
            p->title = K_CHAPTERS[p->chapter].title;
            p->subtitle = K_CHAPTERS[p->chapter].subtitle;
            return 1;
        }
        p->time_sec = fmodf(p->time_sec, PRES_TOTAL_SEC);
    }

    int ch = find_chapter(p->time_sec);
    float ch_local = p->time_sec - K_CHAPTERS[ch].t_start;
    p->chapter = ch;
    p->title = K_CHAPTERS[ch].title;
    p->subtitle = K_CHAPTERS[ch].subtitle;

    apply_chapter_state(p, scene, fpga, ch, ch_local);

    /* Clear driver axes while preserving non-driving hotkeys (quit/hud/fpga) */
    in->throttle = 0.0f;
    in->steer = 0.0f;
    in->vertical = 0.0f;
    in->look_yaw = 0.0f;
    in->look_pitch = 0.0f;
    in->boost = 0;
    in->brake = 0;

    if (K_CHAPTERS[ch].mode == MODE_DRIVE) {
        float target_spd = 21.0f;
        int want_boost = 0;
        if (ch == 1) {
            /* Ch 2: Turbo sprint up to ~135 km/h then controlled braking */
            if (ch_local < 8.5f) {
                target_spd = 38.0f;
                want_boost = 1;
            } else {
                target_spd = 17.0f;
            }
        } else if (ch == 4) {
            target_spd = 16.5f;
            in->look_yaw = 0.58f * dt;
            in->look_pitch = -0.06f * sinf(ch_local * 0.55f) * dt;
        }
        drive_pure_pursuit(p, scene, in, target_spd, want_boost);
    } else if (K_CHAPTERS[ch].mode == MODE_FREEWALK) {
        /* Smooth elevated aerial flyover above Ocean Drive & towers */
        in->vertical = (ch_local < 5.5f) ? 0.24f : -0.06f;
        in->throttle = 0.58f;
        in->look_yaw = -0.14f * cosf(ch_local * 0.35f) * dt;
    }

    return 0;
}

void presentation_fill_hud(const Presentation *p, HudMetrics *m) {
    if (!p || !m) return;
    m->pres_active = p->active;
    if (!p->active) return;

    const PresChapter *c = &K_CHAPTERS[p->chapter];
    float dur = c->t_end - c->t_start;
    float prog = (dur > 0.0f) ? ((p->time_sec - c->t_start) / dur) : 0.0f;
    if (prog < 0.0f) prog = 0.0f;
    if (prog > 1.0f) prog = 1.0f;

    m->pres_chapter = p->chapter + 1;
    m->pres_chapters_total = PRES_NUM_CHAPTERS;
    m->pres_progress = prog;
    m->pres_title = p->title;
    m->pres_subtitle = p->subtitle;
}
