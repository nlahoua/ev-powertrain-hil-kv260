// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "drm_kms.h"
#include "egl_ctx.h"
#include "input.h"
#include "city_scene.h"
#include "fpga_filters.h"
#include "hud.h"
#include "presentation.h"

#ifdef ODE_ENABLE_DASH
#include "dash/dash_plots.h"
#include "dash/dash_3d_twin.h"
#include "dash/ode_hw_bridge.h"
#endif

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* Process CPU time across all threads (including driver threads) */
static double cpu_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

typedef struct {
    int frame;
    double t_mono_s;
    float sim_t;
    int chapter;
    int vp_w;
    int vp_h;
    int dyn_tier;
    double raw_frame_ms;
    float ema_frame_ms;
    double build_ms;
    double flip_wait_ms;
    double swap_ms;
    double present_ms;
    unsigned late_delta;
    unsigned draws;
    unsigned verts;
    int fpga_on;
    int fpga_preset;
    int fpga_fullres;
    uint32_t fpga_cycles;
    double fpga_ms;
    float power_w;
    float ps_temp_c;
    float pl_temp_c;
    float cpu_pct;
} RawFrameLog;

static void print_usage(const char *prog) {
    printf(
        "Ocean Drive KV260 - photoreal driving demo for the Mali-400 MP (OpenGL ES 2.0)\n"
        "Usage: %s [options]\n"
        "  --device <path>          DRM device path (default: auto /dev/dri/card0)\n"
        "  --offscreen              Render to offscreen EGL PBuffer (no DRM master needed)\n"
        "  --width <W>              Requested width\n"
        "  --height <H>             Requested height\n"
        "  --mode <WxH>             Requested mode, e.g. 1920x1080 or 1280x720\n"
        "  --refresh <Hz>           Preferred refresh rate (default 50)\n"
        "  --vsync <n>              Show each frame for n VBlanks (default 2: 25 fps at 50 Hz)\n"
        "  --frames <N>             Exit after N frames\n"
        "  --time <sec>             Exit after <sec> seconds\n"
        "  --screenshot <path.ppm>  Save PPM screenshot during run\n"
        "  --screenshots-tour <dir> Render 4 showcase autopilot shots into <dir> and exit\n"
        "  --mood <0|1|2>           0=Golden Hour, 1=Rainy Neon Midnight, 2=Tropical Afternoon\n"
        "\n"
        "Rendering quality:\n"
        "  --quality <0|1|2>        0=low (60 fps target), 1=medium (default), 2=high\n"
        "  --scale <f>              Internal resolution scale 0.5..2.0 (2.0 = supersampling)\n"
        "  --dyn-res, --no-dyn-res  Dynamic sub-viewport resolution in DRM mode (default on)\n"
        "  --dyn-tier <0..3>        Fix sub-viewport tier (0=960x540 .. 3=768x432)\n"
        "  --msaa <0|4>             Scene MSAA samples (overrides the preset)\n"
        "  --probe <0|64|128|256>   Reflection probe face size, 0 = static sky reflections\n"
        "  --probe-faces <0..6>     Probe faces refreshed per frame (0 = only on big moves)\n"
        "  --shadow-res <1024|2048> Baked sun shadow / ground light map resolution\n"
        "  --a2c                    Use alpha-to-coverage on palm fronds (MSAA)\n"
        "  --no-post                Render straight to the screen (no bloom, shafts, grading)\n"
        "  --no-bloom, --no-rays, --no-flare, --no-rain\n"
        "  --fpga-tiles             Enable 4 live FPGA PiP hardware filter tiles (KV260 overlay)\n"
        "  --fpga-fullres           Use 1280x720 source + FPGA 4x4 HW downscaler instead of 320x180 FBO\n"
        "  --hud, --no-hud          Show/hide live hardware telemetry HUD (default on in --presentation)\n"
        "  --presentation           Guided active-driving tour across all features (96s loop)\n"
        "  --presentation-once      Run presentation tour once (96s) and exit\n"
        "  --presentation-seek <s>  Start presentation tour at timestamp <s> seconds\n"
        "  --record-raw <path|->    Stream raw RGB24 WxH frames (use '-' for stdout pipe)\n"
        "  --record-fps <N>         Fixed simulation framerate for --record-raw (default 25)\n"
        "  --log-csv <path>         Write per-frame performance & sensor telemetry CSV\n"
        "  --log-raw-csv <path>     Buffer raw per-frame telemetry in RAM and flush CSV on exit\n"
        "  --live-shots <dir>       Save 4 presentation HUD PPMs into <dir> at key timestamps\n"
        "  --ode-e                  Enable Ocean Drive E HIL/SIL EV testbench dashboard (VIS-01..20)\n"
        "  --act <0..6>             Starting Act for Ocean Drive E (default 0)\n"
        "  --ode-mode <A|B|C|D|E>   Starting display mode (A=Drive, B=Lab/Split, C=Grid, D=Focus, E=X-Ray)\n"
        "  --lang <en|de>           Dashboard language (default: en, live toggle with U/F6)\n"
        "  --sil                    Force C99 SIL closed-loop engine (foc_core.c + sil_plant.c)\n"
        "  --ode-auto               Auto-loop Acts 0..6 (booth mode, DEM-07)\n"
        "  --ode-shots <dir>        Capture live Mali-400 PPMs of all 5 Ocean Drive E modes and exit\n"
        "  (baked ground maps are cached in ~/.cache/ocean_drive, or $XDG_CACHE_HOME/ocean_drive)\n"
        "  --probe-drm              Probe DRM/KMS device and exit\n"
        "  --help, -h               Show this help\n"
        "\n"
        "Controls:\n"
        "  WASD / Arrows  Drive / Fly      Space      Brake\n"
        "  Shift          Turbo / Fast     Q / E      Down / Up (Freewalk)\n"
        "  I/J/K/L, Mouse Look / Orbit     C / Tab    Cycle Mode (Auto/Drive/Free)\n"
        "  V              Cycle Drive Cam  1 / 2 / 3  Mood\n"
        "  R              Reset Car        P          Save PPM Screenshot\n"
        "  F              Toggle FPGA PiP  G          Cycle FPGA Filter Presets/Layout\n"
        "  H              Toggle HUD       T          Toggle Presentation Tour\n"
        "  Esc / X / ^C   Quit\n",
        prog
    );
}

static void print_drm_busy_msg(const char *nl) {
    fprintf(stderr,
            "%s[ocean_drive] DRM master is busy (EACCES/EPERM) - likely gdm3 is holding /dev/dri/card0.%s"
            "Please stop gdm3 before running on HDMI:%s"
            "  sudo systemctl stop gdm3%s"
            "  ./run.sh%s"
            "And restart it afterwards:%s"
            "  sudo systemctl start gdm3%s",
            nl, nl, nl, nl, nl, nl, nl);
}

static int parse_mode_str(const char *s, int *w, int *h) {
    int pw = 0, ph = 0;
    char trailing = 0;
    if (!s) return -1;
    if (sscanf(s, "%dx%d%c", &pw, &ph, &trailing) != 2 &&
        sscanf(s, "%dX%d%c", &pw, &ph, &trailing) != 2) {
        return -1;
    }
    if (pw <= 0 || ph <= 0) return -1;
    *w = pw;
    *h = ph;
    return 0;
}

/* Hook from post.c: release/acquire scanout buffer before first draw into window */
static void acquire_window_cb(void *ctx) {
    drm_kms_acquire((DrmKms *)ctx);
}

typedef struct {
    FpgaFilters *fpga;
    const PostFx *post;
} FpgaCapCtx;

/* Hook from post.c: draw into cap_fbo right before binding window FB 0 (avoids glReadPixels stall) */
static void fpga_capture_cb(void *ctx) {
    FpgaCapCtx *c = (FpgaCapCtx *)ctx;
    if (!c || !c->fpga || !c->fpga->available) return;
    if (c->post && c->post->active && c->post->sc_w > 0 && c->post->sc_h > 0) {
        fpga_filters_set_scene_uv(c->fpga,
                                  (float)c->post->vp_w / (float)c->post->sc_w,
                                  (float)c->post->vp_h / (float)c->post->sc_h);
    } else {
        fpga_filters_set_scene_uv(c->fpga, 1.0f, 1.0f);
    }
    fpga_filters_capture_scene(c->fpga, c->post ? c->post->scene_tex : 0);
}

/* Swap + queue frame for display. 0 ok, -2 DRM master busy, -1 error */
static int swap_and_present(DrmKms *kms, EglCtx *egl, int offscreen) {
    if (!offscreen) {
        /* Paths without window hook: buffer must be free before swap */
        int ar = drm_kms_acquire(kms);
        if (ar != 0) return ar;
    }
    if (egl_ctx_swap(egl) != 0) return -1;
    return offscreen ? 0 : drm_kms_present(kms);
}

static int run_tour(CityScene *scene, DrmKms *kms, EglCtx *egl,
                    int offscreen, const char *tour_dir) {
    static const struct {
        float t;
        const char *name;
    } shots[4] = {
        {  3.0f, "01_boulevard_chase.ppm" },
        { 12.5f, "02_hero_hotels.ppm" },
        { 20.5f, "03_aerial_skyline.ppm" },
        { 28.0f, "04_cruise.ppm" }
    };

    if (mkdir(tour_dir, 0755) != 0 && errno != EEXIST) {
        fprintf(stderr, "Failed to create tour directory '%s': %s\n",
                tour_dir, strerror(errno));
        return -1;
    }

    for (int i = 0; i < 4; ++i) {
        char path[1024];
        snprintf(path, sizeof(path), "%s/%s", tour_dir, shots[i].name);

        city_scene_set_autopilot_time(scene, shots[i].t);

        /* warm-up frames: the reflection probe refreshes and the buffers settle */
        for (int w = 0; w < 6; ++w) {
            city_scene_render(scene);
            int pr = swap_and_present(kms, egl, offscreen);
            if (pr == -2) { print_drm_busy_msg("\n"); return -2; }
            if (pr != 0) return -1;
        }

        city_scene_render(scene);
        if (egl_save_screenshot_ppm(path, egl->width, egl->height) != 0) {
            fprintf(stderr, "Failed to save tour screenshot: %s\n", path);
            return -1;
        }
        printf("[tour] Saved %s (t=%.1fs)\n", path, shots[i].t);

        int pr = swap_and_present(kms, egl, offscreen);
        if (pr == -2) { print_drm_busy_msg("\n"); return -2; }
        if (pr != 0) return -1;
    }
    return 0;
}

int main(int argc, char **argv) {
    const char *dev_path = NULL;
    const char *screenshot_path = NULL;
    const char *tour_dir = NULL;
    int offscreen = 0;
    int req_w = 0;
    int req_h = 0;
    int max_frames = 0;
    double max_time = 0.0;
    int mood = 0;
    int probe_drm = 0;

    /* quality options; < 0 / -1 = take the value from the preset */
    int quality = 1;
    int msaa = -1;
    float scale = -1.0f;
    int dyn_res = -1;      /* -1 = auto (on in DRM without explicit --scale) */
    int dyn_tier_fixed = -1;
    int probe_size = -1;
    int probe_faces = -1;
    int shadow_res = -1;
    int a2c = 0;
    int no_post = 0, no_bloom = 0, no_rays = 0, no_flare = 0, no_rain = 0;
    int fpga_tiles = 0, fpga_fullres = 0;
    int hud_enable = -1;
    int pres_enable = 0, pres_loop = 1;
    float pres_seek = -1.0f;
    const char *record_raw_path = NULL;
    int record_fps = 25;
    const char *log_csv_path = NULL;
    const char *log_raw_csv_path = NULL;
    const char *live_shots_dir = NULL;
    int ode_enable = 0;
    int ode_act = 0;
    int ode_mode_init = -1;
    int ode_lang_en = 1;
    int ode_force_sil = 0;
    int ode_auto = 0;
    const char *ode_shots_dir = NULL;
    int rec_fd = -1;
    unsigned char *rec_rgba = NULL;
    unsigned char *rec_rgb = NULL;
    FILE *csv_fp = NULL;
    RawFrameLog *raw_log = NULL;
    size_t raw_log_count = 0;
    size_t raw_log_cap = 0;
    unsigned live_shots_mask = 0;
    /*
     * Display pacing: by default 50 Hz with every frame shown for two VBlanks,
     * an even 25 fps (the demo needs 35..39 ms a frame at 720p); --refresh 60
     * --vsync 1 shows each frame as soon as it is done.
     */
    int refresh = 50, vsync = 2;

    for (int i = 1; i < argc; ++i) {
        const char *a = argv[i];
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else if (strcmp(a, "--probe-drm") == 0) {
            probe_drm = 1;
        } else if (strcmp(a, "--offscreen") == 0) {
            offscreen = 1;
        } else if (strcmp(a, "--device") == 0 && i + 1 < argc) {
            dev_path = argv[++i];
        } else if (strcmp(a, "--width") == 0 && i + 1 < argc) {
            req_w = atoi(argv[++i]);
        } else if (strcmp(a, "--height") == 0 && i + 1 < argc) {
            req_h = atoi(argv[++i]);
        } else if (strcmp(a, "--mode") == 0 && i + 1 < argc) {
            if (parse_mode_str(argv[++i], &req_w, &req_h) != 0) {
                fprintf(stderr, "Invalid --mode value (expected WxH)\n");
                return 1;
            }
        } else if (strcmp(a, "--frames") == 0 && i + 1 < argc) {
            max_frames = atoi(argv[++i]);
        } else if (strcmp(a, "--time") == 0 && i + 1 < argc) {
            max_time = atof(argv[++i]);
        } else if (strcmp(a, "--screenshot") == 0 && i + 1 < argc) {
            screenshot_path = argv[++i];
        } else if (strcmp(a, "--screenshots-tour") == 0 && i + 1 < argc) {
            tour_dir = argv[++i];
        } else if (strcmp(a, "--refresh") == 0 && i + 1 < argc) {
            refresh = atoi(argv[++i]);
        } else if (strcmp(a, "--vsync") == 0 && i + 1 < argc) {
            vsync = atoi(argv[++i]);
        } else if (strcmp(a, "--mood") == 0 && i + 1 < argc) {
            mood = atoi(argv[++i]);
        } else if (strcmp(a, "--quality") == 0 && i + 1 < argc) {
            quality = atoi(argv[++i]);
        } else if (strcmp(a, "--msaa") == 0 && i + 1 < argc) {
            msaa = atoi(argv[++i]);
        } else if (strcmp(a, "--scale") == 0 && i + 1 < argc) {
            scale = (float)atof(argv[++i]);
        } else if (strcmp(a, "--dyn-res") == 0) {
            dyn_res = 1;
        } else if (strcmp(a, "--no-dyn-res") == 0) {
            dyn_res = 0;
        } else if (strcmp(a, "--dyn-tier") == 0 && i + 1 < argc) {
            dyn_tier_fixed = atoi(argv[++i]);
            if (dyn_tier_fixed < 0) dyn_tier_fixed = 0;
            if (dyn_tier_fixed > 3) dyn_tier_fixed = 3;
        } else if (strcmp(a, "--probe") == 0 && i + 1 < argc) {
            probe_size = atoi(argv[++i]);
        } else if (strcmp(a, "--probe-faces") == 0 && i + 1 < argc) {
            probe_faces = atoi(argv[++i]);
        } else if (strcmp(a, "--shadow-res") == 0 && i + 1 < argc) {
            shadow_res = atoi(argv[++i]);
        } else if (strcmp(a, "--a2c") == 0) {
            a2c = 1;
        } else if (strcmp(a, "--no-post") == 0) {
            no_post = 1;
        } else if (strcmp(a, "--no-bloom") == 0) {
            no_bloom = 1;
        } else if (strcmp(a, "--no-rays") == 0) {
            no_rays = 1;
        } else if (strcmp(a, "--no-flare") == 0) {
            no_flare = 1;
        } else if (strcmp(a, "--no-rain") == 0) {
            no_rain = 1;
        } else if (strcmp(a, "--fpga-tiles") == 0) {
            fpga_tiles = 1;
        } else if (strcmp(a, "--fpga-fullres") == 0) {
            fpga_tiles = 1;
            fpga_fullres = 1;
        } else if (strcmp(a, "--hud") == 0) {
            hud_enable = 1;
        } else if (strcmp(a, "--no-hud") == 0) {
            hud_enable = 0;
        } else if (strcmp(a, "--presentation") == 0) {
            pres_enable = 1;
            pres_loop = 1;
        } else if (strcmp(a, "--presentation-once") == 0) {
            pres_enable = 1;
            pres_loop = 0;
        } else if (strcmp(a, "--presentation-seek") == 0 && i + 1 < argc) {
            pres_seek = (float)atof(argv[++i]);
        } else if (strcmp(a, "--record-raw") == 0 && i + 1 < argc) {
            record_raw_path = argv[++i];
        } else if (strcmp(a, "--record-fps") == 0 && i + 1 < argc) {
            record_fps = atoi(argv[++i]);
            if (record_fps < 5) record_fps = 5;
            if (record_fps > 60) record_fps = 60;
        } else if (strcmp(a, "--log-csv") == 0 && i + 1 < argc) {
            log_csv_path = argv[++i];
        } else if (strcmp(a, "--log-raw-csv") == 0 && i + 1 < argc) {
            log_raw_csv_path = argv[++i];
        } else if (strcmp(a, "--live-shots") == 0 && i + 1 < argc) {
            live_shots_dir = argv[++i];
        } else if (strcmp(a, "--ode-e") == 0) {
            ode_enable = 1;
        } else if (strcmp(a, "--act") == 0 && i + 1 < argc) {
            ode_act = atoi(argv[++i]);
            if (ode_act < 0) ode_act = 0;
            if (ode_act > 6) ode_act = 6;
        } else if (strcmp(a, "--ode-mode") == 0 && i + 1 < argc) {
            const char *ms = argv[++i];
            if (ms[0] == 'A' || ms[0] == 'a') ode_mode_init = 0;
            else if (ms[0] == 'B' || ms[0] == 'b') ode_mode_init = 1;
            else if (ms[0] == 'C' || ms[0] == 'c') ode_mode_init = 2;
            else if (ms[0] == 'D' || ms[0] == 'd') ode_mode_init = 3;
            else if (ms[0] == 'E' || ms[0] == 'e') ode_mode_init = 4;
        } else if (strcmp(a, "--lang") == 0 && i + 1 < argc) {
            const char *ls = argv[++i];
            ode_lang_en = (ls[0] == 'e' || ls[0] == 'E') ? 1 : 0;
        } else if (strcmp(a, "--sil") == 0 || strcmp(a, "--ode-sil") == 0) {
            ode_force_sil = 1;
        } else if (strcmp(a, "--ode-auto") == 0 || strcmp(a, "--auto") == 0) {
            ode_auto = 1;
        } else if (strcmp(a, "--ode-shots") == 0 && i + 1 < argc) {
            ode_shots_dir = argv[++i];
            ode_enable = 1;
        } else {
            fprintf(stderr, "Unknown or incomplete option: %s\n", a);
            print_usage(argv[0]);
            return 1;
        }
    }

    if (record_raw_path) {
        if (strcmp(record_raw_path, "-") == 0) {
            rec_fd = dup(STDOUT_FILENO);
            if (rec_fd < 0) {
                perror("dup(stdout)");
                return 1;
            }
            fflush(stdout);
            if (dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
                perror("dup2(stderr, stdout)");
                close(rec_fd);
                return 1;
            }
        } else {
            rec_fd = open(record_raw_path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
            if (rec_fd < 0) {
                fprintf(stderr, "Failed to open --record-raw '%s': %s\n",
                        record_raw_path, strerror(errno));
                return 1;
            }
        }
    }

    if (probe_drm) {
        return drm_kms_probe(dev_path) == 0 ? 0 : 1;
    }

    if (offscreen) {
        if (req_w <= 0) req_w = 1280;
        if (req_h <= 0) req_h = 720;
    }

    RenderConfig rc;
    if (quality < 0) quality = 0;
    if (quality > 2) quality = 2;
    render_config_preset(&rc, quality);
    if (msaa >= 0)        rc.msaa = msaa > 0 ? 4 : 0;
    if (scale > 0.0f)     rc.scale = scale < 0.5f ? 0.5f : (scale > 2.0f ? 2.0f : scale);
    if (probe_size >= 0)  rc.probe_size = probe_size;
    if (probe_faces >= 0) rc.probe_faces_per_frame = probe_faces > 6 ? 6 : probe_faces;
    if (shadow_res > 0)   rc.shadow_res = shadow_res;
    if (a2c)              rc.a2c = 1;
    if (no_post)  rc.use_post = 0;
    if (no_bloom) rc.bloom = 0;
    if (no_rays)  rc.rays = 0;
    if (no_flare) rc.flare = 0;
    if (no_rain)  rc.rain = 0;

    DrmKms kms;
    EglCtx egl;
    CityScene scene;
    FpgaFilters fpga;
    HudOverlay hud;
    Presentation pres;
    int kms_ok = 0, egl_ok = 0, input_ok = 0, scene_ok = 0, fpga_ok = 0, hud_ok = 0;
    int exit_code = 0;
#ifdef ODE_ENABLE_DASH
    OdeDashState *ode_st   = NULL;
    DashRenderer *ode_ren  = NULL;
    Dash3dTwin   *ode_twin = NULL;
    OdeBackend   *ode_be   = NULL;
    int           ode_ok   = 0;
#else
    (void)ode_enable; (void)ode_act; (void)ode_mode_init;
    (void)ode_lang_en; (void)ode_force_sil; (void)ode_auto; (void)ode_shots_dir;
#endif
    memset(&fpga, 0, sizeof(fpga));
    memset(&hud, 0, sizeof(hud));
    if (hud_enable < 0) hud_enable = pres_enable ? 1 : 0;

    drm_kms_set_refresh(refresh);
    if (drm_kms_init(&kms, dev_path, req_w, req_h, offscreen) != 0) {
        fprintf(stderr, "drm_kms_init failed.\n");
        return 1;
    }
    kms_ok = 1;
    if (!offscreen) {
        drm_kms_set_swap_interval(&kms, vsync);
        printf("[drm] %ux%u@%u Hz, each frame shown for %d VBlank(s)\n",
               kms.width, kms.height, (unsigned)kms.mode.vrefresh, kms.swap_interval);
    }

    /* with the post chain the scene FBO carries the MSAA, the window needs none;
     * in Ocean Drive E native 1080p Digital Twin mode, analytical shader/quad AA keeps
     * Mali-400 MP2 at 30 fps (NFR-04 <= 50 ms) while still honoring explicit --msaa 4. */
    int win_msaa = rc.use_post ? 0 : rc.msaa;
#ifdef ODE_ENABLE_DASH
    if (ode_enable) win_msaa = (msaa >= 0) ? msaa : 0;
#endif
    if (egl_ctx_init(&egl, kms.gbm, kms.gbm_surf,
                     (int)kms.width, (int)kms.height, offscreen,
                     win_msaa) != 0) {
        fprintf(stderr, "egl_ctx_init failed.\n");
        exit_code = 1;
        goto cleanup;
    }
    egl_ok = 1;

    /*
     * Without --scale the scene renders at a fixed height per quality level
     * (480 / 540 / 720 lines) and the composite pass upscales to the output:
     * 540 lines (960x540 at 720p, 4x MSAA) is what the Mali-400 MP2 fills in
     * the 40 ms of a frame at an even 25 fps.
     */
    if (scale <= 0.0f && rc.use_post) {
        static const int target_h[3] = { 480, 540, 720 };
        float s = (float)target_h[rc.quality] / (float)egl.height;
        rc.scale = s < 1.0f ? (s < 0.5f ? 0.5f : s) : 1.0f;
    }

    int enable_tty = (tour_dir == NULL && screenshot_path == NULL &&
                      record_raw_path == NULL &&
                      max_frames <= 0 && max_time <= 0.0);
    int raw_tty = enable_tty && isatty(STDIN_FILENO);
    const char *nl = raw_tty ? "\r\n" : "\n";

    if (input_init(enable_tty) != 0) {
        fprintf(stderr, "input_init warning: continuing without full input.\n");
    } else {
        input_ok = 1;
    }

    if (city_scene_init(&scene, egl.width, egl.height, mood, &rc) != 0) {
        fprintf(stderr, "city_scene_init failed.\n");
        exit_code = 1;
        goto cleanup;
    }
    scene_ok = 1;
    if (!offscreen) {
        scene.post.acquire_window = acquire_window_cb;
        scene.post.acquire_ctx = &kms;
    }
    static const float k_dyn_scales[4] = { 1.0f, 896.0f / 960.0f, 832.0f / 960.0f, 768.0f / 960.0f };
    if (dyn_res < 0) dyn_res = (!offscreen && rc.use_post && scale <= 0.0f && dyn_tier_fixed < 0);
    int dyn_tier = (dyn_tier_fixed >= 0) ? dyn_tier_fixed : 0;
    if (dyn_tier_fixed >= 0 && scene.post.active) {
        post_set_dyn_scale(&scene.post, k_dyn_scales[dyn_tier]);
        printf("[dynres] fixed tier %d -> %dx%d\n", dyn_tier, scene.post.vp_w, scene.post.vp_h);
    }
    FpgaCapCtx fpga_cap_ctx = { &fpga, &scene.post };
    if (fpga_tiles) {
        fpga_filters_init(&fpga, fpga_fullres);
        fpga_ok = 1;
        if (fpga.available) {
            scene.post.before_window = fpga_capture_cb;
            scene.post.before_window_ctx = &fpga_cap_ctx;
        }
    }
    if (hud_init(&hud, hud_enable) == 0) {
        hud_ok = 1;
    }
    presentation_init(&pres, pres_enable, pres_loop);
    if (pres.active && pres_seek >= 0.0f) {
        presentation_seek(&pres, &scene, fpga_ok ? &fpga : NULL, pres_seek);
    }

#ifdef ODE_ENABLE_DASH
    if (ode_enable) {
        const char *i18n_dir   = (access("dash/i18n/en.txt", R_OK) == 0) ? "dash/i18n" : "engine/dash/i18n";
        const char *assets_dir = (access("dash/assets/formula_ipmsm_dq.rgba", R_OK) == 0)
                                 ? "dash/assets" : "engine/dash/assets";
        ode_st  = (OdeDashState *)calloc(1u, sizeof(OdeDashState));
        ode_ren = (DashRenderer *)calloc(1u, sizeof(DashRenderer));
        ode_be  = (OdeBackend *)calloc(1u, sizeof(OdeBackend));
        if (!ode_st || !ode_ren || !ode_be) {
            fprintf(stderr, "Failed to allocate Ocean Drive E dashboard state.\n");
            exit_code = 1;
            goto cleanup;
        }
        dash_state_init(ode_st, i18n_dir);
        dash_i18n_set_lang(&ode_st->i18n, ode_lang_en ? DASH_LANG_EN : DASH_LANG_DE);
        ode_st->act_auto_advance = ode_auto;
        dash_state_set_act(ode_st, ode_act, 1);
        if (ode_mode_init >= 0 && ode_mode_init < DASH_MODE_COUNT) {
            dash_state_set_mode(ode_st, (DashDisplayMode)ode_mode_init);
        }
        if (!dash_renderer_init(ode_ren, assets_dir)) {
            fprintf(stderr, "dash_renderer_init failed.\n");
            exit_code = 1;
            goto cleanup;
        }
        ode_twin = dash_3d_twin_create();
        if (!ode_twin) {
            fprintf(stderr, "dash_3d_twin_create warning: falling back to 3D road view.\n");
            ode_ren->view_3d_road = 1;
        }
        if (ode_backend_init(ode_be, ode_force_sil) != 0) {
            fprintf(stderr, "ode_backend_init failed.\n");
            exit_code = 1;
            goto cleanup;
        }
        if (ode_shots_dir) {
            if (mkdir(ode_shots_dir, 0755) != 0 && errno != EEXIST) {
                fprintf(stderr, "Failed to create --ode-shots dir '%s': %s\n",
                        ode_shots_dir, strerror(errno));
                exit_code = 1;
                goto cleanup;
            }
        }
        hud.visible = 0; /* Ocean Drive E replaces the v1.0.0 HUD */
        ode_ok = 1;
        printf("[ode-e] Ocean Drive E active (act=%d, mode=%d, lang=%s, backend=%s)%s",
               ode_st->act_id, (int)ode_st->mode, ode_lang_en ? "EN" : "DE",
               ode_be->hw_available ? "HW_PL_R5F" : "C99_SIL", nl);
    }
#endif

    if (rec_fd >= 0) {
        size_t npx = (size_t)egl.width * (size_t)egl.height;
        rec_rgba = (unsigned char *)malloc(npx * 4u);
        rec_rgb  = (unsigned char *)malloc(npx * 3u);
        if (!rec_rgba || !rec_rgb) {
            fprintf(stderr, "Failed to allocate raw recording buffers.\n");
            exit_code = 1;
            goto cleanup;
        }
    }
    if (log_csv_path) {
        csv_fp = fopen(log_csv_path, "w");
        if (!csv_fp) {
            fprintf(stderr, "Failed to open --log-csv '%s': %s\n",
                    log_csv_path, strerror(errno));
            exit_code = 1;
            goto cleanup;
        }
        fprintf(csv_fp,
                "frame,sim_t,chapter,mode,mood,vp_w,vp_h,dyn_tier,fps,frame_ms,"
                "draws,verts,speed_kmh,fpga_on,fpga_preset,fpga_ms,fpga_cycles,"
                "cpu_pct,rss_mb,power_w,ps_temp_c,pl_temp_c\n");
    }
    if (log_raw_csv_path) {
        raw_log_cap = 16384u;
        raw_log = (RawFrameLog *)calloc(raw_log_cap, sizeof(RawFrameLog));
        if (!raw_log) {
            fprintf(stderr, "Failed to allocate raw frame log buffer.\n");
            exit_code = 1;
            goto cleanup;
        }
    }
    if (live_shots_dir) {
        if (mkdir(live_shots_dir, 0755) != 0 && errno != EEXIST) {
            fprintf(stderr, "Failed to create --live-shots directory '%s': %s\n",
                    live_shots_dir, strerror(errno));
            exit_code = 1;
            goto cleanup;
        }
    }

    if (tour_dir) {
        int tr = run_tour(&scene, &kms, &egl, offscreen, tour_dir);
        if (tr != 0) exit_code = 1;
        goto cleanup;
    }

    int frame = 0;
    int shot_counter = 1;
    int cli_shot_done = 0;
    int target_shot_frame = (max_frames > 0) ? max_frames : 3;

    double t_start = now_sec();
    double t_prev = t_start;
    double fps_t0 = t_start;
    int fps_frames = 0;
    double worst_dt = 0.0;
    unsigned dyn_prev_late = kms.total_late;
    int dyn_win_frames = 0;
    int dyn_clean_wins = 0;
    /* OCEAN_STATS: breakdown of frame time (CPU build, swap, page-flip wait) */
    const char *stats_env = getenv("OCEAN_STATS");
    int loop_stats = stats_env && atoi(stats_env) > 0;
    double acc_cpu = 0.0, acc_swap = 0.0, acc_present = 0.0;
    double prev_stat_wait = kms.stat_wait;
    unsigned prev_total_late = kms.total_late;
    double cpu_t0 = cpu_sec();
    float hud_ema_ms = 40.0f;
    float hud_win_worst = 0.0f;

    printf("Running Ocean Drive KV260 (%dx%d %s, mood=%s, quality=%d)%s",
           egl.width, egl.height, offscreen ? "offscreen" : "DRM/KMS",
           city_scene_mood_name(scene.mood), rc.quality, nl);
    fflush(stdout);

    while (1) {
        double t_now = now_sec();
        double raw_dt_ms = (t_now - t_prev) * 1000.0;
        float dt = (float)(raw_dt_ms * 0.001);
        t_prev = t_now;
        if ((double)dt > worst_dt) worst_dt = dt;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.1f)   dt = 0.1f;

        /* Deterministic step in raw video capture or pure offscreen fixed-frame capture */
        float sim_dt = (rec_fd >= 0)
            ? (1.0f / (float)record_fps)
            : ((offscreen && (screenshot_path != NULL || max_frames > 0)) ? (1.0f / 60.0f) : dt);
        /*
         * Paced display: each frame is on screen for a whole number of VBlanks,
         * so step the simulation by exactly that (the loop's own timing jitters
         * by a few ms, which would show as uneven motion).
         */
        if (!offscreen && kms.swap_interval > 1 && kms.period > 0.0) {
            double n = floor((double)dt / kms.period + 0.5);
            if (n < (double)kms.swap_interval) n = (double)kms.swap_interval;
            sim_dt = (float)(n * kms.period);
            if (sim_dt > 0.1f) sim_dt = 0.1f;
        }

        InputState in;
        input_poll(&in, sim_dt);
        if (in.quit) {
            break;
        }
        if (in.toggle_fpga_tiles) fpga_filters_toggle_visible(&fpga);
        if (in.cycle_fpga_preset) fpga_filters_cycle_preset(&fpga);
        if (in.toggle_hud && hud_ok) hud_toggle(&hud);
        if (in.toggle_presentation) presentation_toggle(&pres, &scene, fpga_ok ? &fpga : NULL);

#ifdef ODE_ENABLE_DASH
        if (ode_ok) {
            if (in.ode_next_act)       dash_state_next_act(ode_st);
            if (in.ode_prev_act)       dash_state_prev_act(ode_st);
            if (in.ode_restart_act)    dash_state_set_act(ode_st, ode_st->act_id, 1);
            if (in.ode_mode_req >= 0 && in.ode_mode_req < DASH_MODE_COUNT) {
                dash_state_set_mode(ode_st, (DashDisplayMode)in.ode_mode_req);
            }
            if (in.ode_toggle_freeze)  dash_state_toggle_freeze(ode_st);
            if (in.ode_toggle_menu)    ode_st->menu_open = !ode_st->menu_open;
            if (in.ode_toggle_lang)    dash_i18n_toggle_lang(&ode_st->i18n);
            if (in.ode_toggle_auto)    ode_st->act_auto_advance = !ode_st->act_auto_advance;
            if (in.ode_toggle_formula) ode_st->show_formula = !ode_st->show_formula;
            if (in.toggle_cam && ode_twin) {
                ode_ren->view_3d_road = !ode_ren->view_3d_road;
            }
            if (ode_st->menu_open) {
                if (in.ode_menu_up)    dash_state_menu_move(ode_st, -1);
                if (in.ode_menu_down)  dash_state_menu_move(ode_st, +1);
                if (in.ode_menu_left)  dash_state_menu_adjust(ode_st, -1);
                if (in.ode_menu_right) dash_state_menu_adjust(ode_st, +1);
            }
            /* Automated capture of all 5 CTO display modes + Menu + English view */
            if (ode_shots_dir) {
                static const struct {
                    int frame_at;
                    int act;
                    int mode;
                    int graph;
                    int menu;
                    int lang_en;
                    const char *fname;
                } ode_shots[6] = {
                    { 18, 0, DASH_MODE_A_COCKPIT,     DASH_G02_IDIQ,      0, 1, "01_modeA_twin_en.ppm" },
                    { 36, 2, DASH_MODE_B_SPLIT,       DASH_G04_BODE,      0, 1, "02_modeB_split_en.ppm" },
                    { 54, 2, DASH_MODE_C_ENGINEERING, DASH_G03_FFT,       0, 1, "03_modeC_labgrid_en.ppm" },
                    { 72, 3, DASH_MODE_D_INSPECTOR,   DASH_G05_SENSORLESS,0, 1, "04_modeD_focus_latex_en.ppm" },
                    { 90, 1, DASH_MODE_E_XRAY,        DASH_G11_XRAY,      0, 1, "05_modeE_xray_zoom_en.ppm" },
                    {108, 4, DASH_MODE_C_ENGINEERING, DASH_G06_THERMAL,   1, 1, "06_act4_thermal_menu_en.ppm" }
                };
                for (int s = 0; s < 6; ++s) {
                    if (frame == ode_shots[s].frame_at - 14) {
                        dash_i18n_set_lang(&ode_st->i18n, ode_shots[s].lang_en ? DASH_LANG_EN : DASH_LANG_DE);
                        dash_state_set_act(ode_st, ode_shots[s].act, 1);
                        dash_state_set_mode(ode_st, (DashDisplayMode)ode_shots[s].mode);
                        dash_state_set_inspector_graph(ode_st, (DashGraphId)ode_shots[s].graph);
                        ode_st->menu_open = ode_shots[s].menu;
                        ode_st->show_formula = 1;
                    }
                }
            }
        }
#endif

        int pres_done = 0;
        if (pres.active) {
            pres_done = presentation_update(&pres, &scene, fpga_ok ? &fpga : NULL, &in, sim_dt);
        }

        if (fpga_ok && fpga.available) {
            fpga_filters_begin_frame(&fpga);
        }

#ifdef ODE_ENABLE_DASH
        if (ode_ok) {
            float live_pwr = 0.0f, dummy_c, dummy_r, dummy_ps, dummy_pl;
            if (hud_ok) {
                hud_get_sys_stats(&hud, &dummy_c, &dummy_r, &live_pwr, &dummy_ps, &dummy_pl);
            }
            ode_backend_update(ode_be, ode_st, (double)sim_dt, in.throttle, in.brake, live_pwr);
            /* Couple 3D car speed directly to electric-drive simulation (SIM-08) */
            float ev_mps = ode_st->live.veh.v_ego_ms;
            if (ev_mps < 2.0f) {
                ev_mps = fabsf(ode_st->live.omega_m_rads) * 0.32f / 9.0f;
            }
            if (ev_mps > 55.0f) ev_mps = 55.0f;
            scene.player_speed = ev_mps;

            int need_3d = (ode_st->mode == DASH_MODE_A_COCKPIT ||
                           ode_st->mode == DASH_MODE_B_SPLIT);
            if (need_3d && ode_ren->view_3d_road == 0 && ode_twin != NULL) {
                float uis = (float)egl.height / 1080.0f;
                if (uis < 0.66f) uis = 0.66f;
                if (uis > 1.50f) uis = 1.50f;
                int top_px = (int)(54.0f * uis);
                int bot_px = (int)(60.0f * uis);
                int vp_w = (ode_st->mode == DASH_MODE_A_COCKPIT)
                         ? (int)((float)egl.width * 0.70f)
                         : (int)((float)egl.width * 0.47f);
                int vp_h = egl.height - top_px - bot_px;
                if (vp_h < 64) vp_h = 64;
                if (!offscreen) (void)drm_kms_acquire(&kms);
                glBindFramebuffer(GL_FRAMEBUFFER, 0);
                glViewport(0, 0, egl.width, egl.height);
                glDisable(GL_SCISSOR_TEST);
                glClearColor(0.035f, 0.039f, 0.055f, 1.0f);
                glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                dash_3d_twin_render(ode_twin, ode_st, 0, top_px, vp_w, vp_h,
                                    egl.width, egl.height, sim_dt);
            } else if (need_3d) {
                city_scene_update(&scene, &in, sim_dt);
                city_scene_render(&scene);
                if (fpga_ok && fpga.available) {
                    fpga_filters_composite(&fpga, egl.width, egl.height, scene.post.active);
                }
            } else {
                if (!offscreen) (void)drm_kms_acquire(&kms);
                glBindFramebuffer(GL_FRAMEBUFFER, 0);
                glViewport(0, 0, egl.width, egl.height);
                glClearColor(0.035f, 0.039f, 0.055f, 1.0f);
                glClear(GL_COLOR_BUFFER_BIT);
            }
            dash_renderer_draw(ode_ren, ode_st, egl.width, egl.height);
        } else
#endif
        {
            city_scene_update(&scene, &in, sim_dt);
            city_scene_render(&scene);
            if (fpga_ok && fpga.available) {
                fpga_filters_composite(&fpga, egl.width, egl.height, scene.post.active);
            }
        }

        if (frame > 0) {
            float raw_ms = dt * 1000.0f;
            hud_ema_ms = (frame == 1) ? raw_ms : (0.85f * hud_ema_ms + 0.15f * raw_ms);
            if (raw_ms > hud_win_worst) hud_win_worst = raw_ms;
            if (hud_ok) hud_push_frametime(&hud, raw_ms);
        }
        if (hud_ok && hud.visible) {
            HudMetrics hm;
            memset(&hm, 0, sizeof(hm));
            hm.fps = (hud_ema_ms > 0.1f) ? (1000.0f / hud_ema_ms) : 0.0f;
            hm.frame_ms = hud_ema_ms;
            hm.worst_ms = (hud_win_worst > 0.0f) ? hud_win_worst : hud_ema_ms;
            hm.win_w = egl.width;
            hm.win_h = egl.height;
            hm.vp_w = scene.post.active ? scene.post.vp_w : egl.width;
            hm.vp_h = scene.post.active ? scene.post.vp_h : egl.height;
            hm.dyn_tier = dyn_tier;
            hm.msaa = scene.post.active ? scene.post.msaa_samples : scene.window_samples;
            hm.draws = scene.frame_draws;
            hm.verts_main = scene.frame_verts_main;
            hm.verts_cars = scene.frame_verts_dyn;
            hm.recording_offline = (rec_fd >= 0) ? 1 : 0;

            hm.fpga_available = (fpga_ok && fpga.available) ? 1 : 0;
            hm.fpga_visible = fpga.visible;
            hm.fpga_preset = fpga.preset;
            hm.fpga_fullres = fpga.fullres_mode;
            hm.fpga_hw_fault = fpga.hw_fault;
            hm.fpga_ms = (float)fpga.last_ms;
            hm.fpga_cycles = fpga.last_cycles;
            hm.fpga_frames = fpga.frames_done;

            hm.speed_kmh = fabsf(scene.player_speed) * 3.6f;
            hm.braking = scene.player_braking;
            hm.boosting = in.boost;
            hm.mode_name = city_scene_mode_name(scene.mode);
            hm.cam_name = city_scene_cam_name(scene.drive_cam);
            hm.mood_name = city_scene_mood_name(scene.mood);
            presentation_fill_hud(&pres, &hm);
            hud_render(&hud, &hm);
        }

        float log_sim_t = pres.active ? pres.time_sec : scene.time_sec;
        int log_chapter = pres.active ? (pres.chapter + 1) : 0;
        float s_cpu = -1.0f, s_rss = -1.0f, s_pwr = -1.0f, s_pst = -1.0f, s_plt = -1.0f;
        if ((csv_fp || raw_log) && hud_ok) {
            hud_get_sys_stats(&hud, &s_cpu, &s_rss, &s_pwr, &s_pst, &s_plt);
        }

        if (csv_fp) {
            float live_fps = (hud_ema_ms > 0.1f) ? (1000.0f / hud_ema_ms) : 0.0f;
            fprintf(csv_fp,
                    "%d,%.3f,%d,%s,%d,%d,%d,%d,%.2f,%.2f,%u,%u,%.2f,%d,%d,%.3f,%u,%.1f,%.1f,%.3f,%.2f,%.2f\n",
                    frame + 1,
                    log_sim_t,
                    log_chapter,
                    city_scene_mode_name(scene.mode),
                    scene.mood,
                    scene.post.active ? scene.post.vp_w : egl.width,
                    scene.post.active ? scene.post.vp_h : egl.height,
                    dyn_tier,
                    live_fps,
                    hud_ema_ms,
                    scene.frame_draws,
                    scene.frame_verts_main + scene.frame_verts_dyn,
                    fabsf(scene.player_speed) * 3.6f,
                    (fpga_ok && fpga.available && fpga.visible) ? 1 : 0,
                    fpga.preset,
                    (fpga_ok && fpga.available) ? fpga.last_ms : 0.0,
                    (fpga_ok && fpga.available) ? fpga.last_cycles : 0u,
                    s_cpu, s_rss, s_pwr, s_pst, s_plt);
        }

        if (rec_fd >= 0) {
            double t_rec0 = now_sec();
            if (egl_write_raw_rgb24(rec_fd, egl.width, egl.height, rec_rgba, rec_rgb) != 0) {
                fprintf(stderr, "Failed writing raw video frame %d.\n", frame + 1);
                exit_code = 1;
                break;
            }
            double t_rec1 = now_sec();
            double io_dt = t_rec1 - t_rec0;
            t_prev += io_dt;
            fps_t0 += io_dt;
        }
        double t_rendered = now_sec();

        frame++;
        fps_frames++;

        if (screenshot_path && !cli_shot_done && frame >= target_shot_frame) {
            if (egl_save_screenshot_ppm(screenshot_path, egl.width, egl.height) == 0) {
                printf("Saved screenshot: %s%s", screenshot_path, nl);
            } else {
                fprintf(stderr, "Failed to save screenshot: %s%s", screenshot_path, nl);
                exit_code = 1;
            }
            cli_shot_done = 1;
        }

        if (in.screenshot_req) {
            char name[128];
            snprintf(name, sizeof(name), "ocean_drive_shot_%03d.ppm", shot_counter++);
            if (egl_save_screenshot_ppm(name, egl.width, egl.height) == 0) {
                printf("Saved screenshot: %s%s", name, nl);
            }
        }

#ifdef ODE_ENABLE_DASH
        if (ode_ok && ode_shots_dir) {
            static const struct {
                int frame_at;
                const char *fname;
            } cap_tab[6] = {
                { 18, "01_modeA_twin_en.ppm" },
                { 36, "02_modeB_split_en.ppm" },
                { 54, "03_modeC_labgrid_en.ppm" },
                { 72, "04_modeD_focus_latex_en.ppm" },
                { 90, "05_modeE_xray_zoom_en.ppm" },
                {108, "06_act4_thermal_menu_en.ppm" }
            };
            for (int s = 0; s < 6; ++s) {
                if (frame == cap_tab[s].frame_at) {
                    char spath[1024];
                    snprintf(spath, sizeof(spath), "%s/%s", ode_shots_dir, cap_tab[s].fname);
                    if (egl_save_screenshot_ppm(spath, egl.width, egl.height) == 0) {
                        printf("[ode-shots] Saved %s%s", spath, nl);
                    } else {
                        fprintf(stderr, "[ode-shots] Failed to save %s%s", spath, nl);
                        exit_code = 1;
                    }
                    t_prev = now_sec();
                    if (s == 5) {
                        max_frames = frame; /* exit cleanly after last shot */
                    }
                }
            }
        }
#endif

        if (live_shots_dir && pres.active) {
            static const struct {
                float t;
                const char *name;
            } live_shots[4] = {
                {  6.0f, "01_golden_hour_hud.ppm" },
                { 39.0f, "02_rainy_neon_hud.ppm" },
                { 54.0f, "03_hero_orbit_hud.ppm" },
                { 78.0f, "04_aerial_skyline_hud.ppm" }
            };
            for (int s = 0; s < 4; ++s) {
                if (!(live_shots_mask & (1u << s)) && pres.time_sec >= live_shots[s].t) {
                    char spath[1024];
                    snprintf(spath, sizeof(spath), "%s/%s", live_shots_dir, live_shots[s].name);
                    if (egl_save_screenshot_ppm(spath, egl.width, egl.height) == 0) {
                        printf("[live-shots] Saved %s (pres_t=%.2fs)%s", spath, pres.time_sec, nl);
                    } else {
                        fprintf(stderr, "[live-shots] Failed to save %s%s", spath, nl);
                        exit_code = 1;
                    }
                    live_shots_mask |= (1u << s);
                    t_prev = now_sec();
                    break;
                }
            }
        }

        double t_swap0 = now_sec();
        int ar = offscreen ? 0 : drm_kms_acquire(&kms);  /* no-op if hook already ran */
        if (ar == 0 && egl_ctx_swap(&egl) != 0) {
            exit_code = 1;
            break;
        }
        double t_swap1 = now_sec();
        double frame_build_ms = (t_rendered - t_now) * 1000.0;
        double frame_swap_ms  = (t_swap1 - t_swap0) * 1000.0;
        double frame_pres_ms  = 0.0;
        acc_cpu  += t_rendered - t_now;
        acc_swap += t_swap1 - t_swap0;

        if (!offscreen) {
            int pr = ar != 0 ? ar : drm_kms_present(&kms);
            double t_pres1 = now_sec();
            frame_pres_ms = (t_pres1 - t_swap1) * 1000.0;
            acc_present += t_pres1 - t_swap1;
            if (pr == -2) {
                print_drm_busy_msg(nl);
                exit_code = 1;
                break;
            }
            if (pr != 0) {
                fprintf(stderr, "drm_kms_present failed.%s", nl);
                exit_code = 1;
                break;
            }
        }

        if (raw_log) {
            double flip_wait_ms = (kms.stat_wait - prev_stat_wait) * 1000.0;
            if (flip_wait_ms < 0.0) flip_wait_ms = 0.0;
            prev_stat_wait = kms.stat_wait;
            unsigned late_delta = kms.total_late - prev_total_late;
            prev_total_late = kms.total_late;

            if (raw_log_count >= raw_log_cap) {
                size_t new_cap = raw_log_cap ? raw_log_cap * 2u : 16384u;
                RawFrameLog *tmp = (RawFrameLog *)realloc(raw_log, new_cap * sizeof(RawFrameLog));
                if (tmp) {
                    raw_log = tmp;
                    raw_log_cap = new_cap;
                }
            }
            if (raw_log_count < raw_log_cap) {
                RawFrameLog *r = &raw_log[raw_log_count++];
                r->frame = frame;
                r->t_mono_s = t_now;
                r->sim_t = log_sim_t;
                r->chapter = log_chapter;
                r->vp_w = scene.post.active ? scene.post.vp_w : egl.width;
                r->vp_h = scene.post.active ? scene.post.vp_h : egl.height;
                r->dyn_tier = dyn_tier;
                r->raw_frame_ms = raw_dt_ms;
                r->ema_frame_ms = hud_ema_ms;
                r->build_ms = frame_build_ms;
                r->flip_wait_ms = flip_wait_ms;
                r->swap_ms = frame_swap_ms;
                r->present_ms = frame_pres_ms;
                r->late_delta = late_delta;
                r->draws = scene.frame_draws;
                r->verts = scene.frame_verts_main + scene.frame_verts_dyn;
                r->fpga_on = (fpga_ok && fpga.available && fpga.visible) ? 1 : 0;
                r->fpga_preset = fpga.preset;
                r->fpga_fullres = fpga.fullres_mode;
                r->fpga_cycles = (fpga_ok && fpga.available) ? fpga.last_cycles : 0u;
                r->fpga_ms = (fpga_ok && fpga.available) ? fpga.last_ms : 0.0;
                r->power_w = s_pwr;
                r->ps_temp_c = s_pst;
                r->pl_temp_c = s_plt;
                r->cpu_pct = s_cpu;
            }
        }

        if (t_now - fps_t0 >= 2.0) {
            double fps = (double)fps_frames / (t_now - fps_t0);
            printf("[%.1f FPS, %.1f ms avg, %.1f ms worst] mode=%-9s mood=%-19s pos=(%.1f, %.1f, %.1f) spd=%.1f m/s",
                   fps, 1000.0 / (fps > 0.0 ? fps : 1.0), worst_dt * 1000.0,
                   city_scene_mode_name(scene.mode),
                   city_scene_mood_name(scene.mood),
                   scene.cam_pos.x, scene.cam_pos.y, scene.cam_pos.z,
                   scene.player_speed);
            if (fpga.available) {
                printf(" | FPGA: %.2f ms (%u cyc)", fpga.last_ms, fpga.last_cycles);
            }
            printf("%s", nl);
            if (loop_stats && fps_frames > 0) {
                /* build includes waiting for the page-flip inside the window hook */
                double cpu_t1 = cpu_sec();
                printf("[loop] per frame: build %.1f ms (incl. flip-wait %.1f), swap %.1f ms,"
                       " present %.1f ms, cpu-time %.1f ms | scanout buffers %u, flip waits %u,"
                       " late frames %u%s",
                       acc_cpu * 1000.0 / fps_frames, kms.stat_wait * 1000.0 / fps_frames,
                       acc_swap * 1000.0 / fps_frames, acc_present * 1000.0 / fps_frames,
                       (cpu_t1 - cpu_t0) * 1000.0 / fps_frames,
                       kms.stat_bos, kms.stat_nofree, kms.stat_late, nl);
                cpu_t0 = cpu_t1;
                kms.stat_nofree = 0;
                kms.stat_wait = 0.0;
                prev_stat_wait = 0.0;
                kms.stat_late = 0;
            }
            fflush(stdout);
            fps_t0 = t_now;
            fps_frames = 0;
            worst_dt = 0.0;
            hud_win_worst = 0.0f;
            acc_cpu = acc_swap = acc_present = 0.0;
        }

        if (pres_done) {
            break;
        }

        if (max_frames > 0 && frame >= max_frames) {
            break;
        }
        if (max_time > 0.0 && (t_now - t_start) >= max_time) {
            break;
        }

        if (dyn_res && !offscreen && scene.post.active && dyn_tier_fixed < 0) {
            if (++dyn_win_frames >= 10) {
                unsigned late = kms.total_late - dyn_prev_late;
                dyn_prev_late = kms.total_late;
                dyn_win_frames = 0;
                if (late >= 2u && dyn_tier < 3) {
                    dyn_tier++;
                    dyn_clean_wins = 0;
                    post_set_dyn_scale(&scene.post, k_dyn_scales[dyn_tier]);
                    printf("[dynres] %dx%d (tier %d, late=%u)%s",
                           scene.post.vp_w, scene.post.vp_h, dyn_tier, late, nl);
                    fflush(stdout);
                } else if (late == 0u && dyn_tier > 0) {
                    if (++dyn_clean_wins >= 12) {
                        dyn_tier--;
                        dyn_clean_wins = 0;
                        post_set_dyn_scale(&scene.post, k_dyn_scales[dyn_tier]);
                        printf("[dynres] %dx%d (tier %d, recovered)%s",
                               scene.post.vp_w, scene.post.vp_h, dyn_tier, nl);
                        fflush(stdout);
                    }
                } else if (late > 0u) {
                    dyn_clean_wins = 0;
                }
            }
        }
    }

cleanup:
    if (raw_log && log_raw_csv_path) {
        FILE *rfp = fopen(log_raw_csv_path, "w");
        if (!rfp) {
            fprintf(stderr, "Failed to open --log-raw-csv '%s': %s\n",
                    log_raw_csv_path, strerror(errno));
            if (exit_code == 0) exit_code = 1;
        } else {
            fprintf(rfp,
                    "frame,t_mono_s,sim_t,chapter,vp_w,vp_h,dyn_tier,"
                    "raw_frame_ms,ema_frame_ms,build_ms,flip_wait_ms,swap_ms,present_ms,"
                    "late_delta,draws,verts,fpga_on,fpga_preset,fpga_fullres,"
                    "fpga_cycles,fpga_ms,power_w,ps_temp_c,pl_temp_c,cpu_pct\n");
            for (size_t i = 0; i < raw_log_count; ++i) {
                const RawFrameLog *r = &raw_log[i];
                fprintf(rfp,
                        "%d,%.6f,%.3f,%d,%d,%d,%d,"
                        "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                        "%u,%u,%u,%d,%d,%d,"
                        "%u,%.3f,%.3f,%.2f,%.2f,%.1f\n",
                        r->frame, r->t_mono_s, r->sim_t, r->chapter,
                        r->vp_w, r->vp_h, r->dyn_tier,
                        r->raw_frame_ms, r->ema_frame_ms, r->build_ms,
                        r->flip_wait_ms, r->swap_ms, r->present_ms,
                        r->late_delta, r->draws, r->verts,
                        r->fpga_on, r->fpga_preset, r->fpga_fullres,
                        r->fpga_cycles, r->fpga_ms,
                        r->power_w, r->ps_temp_c, r->pl_temp_c, r->cpu_pct);
            }
            fclose(rfp);
            printf("[log] Wrote %zu raw frames to %s\n", raw_log_count, log_raw_csv_path);
        }
    }
    free(raw_log);
    if (csv_fp)   fclose(csv_fp);
    if (rec_fd >= 0) close(rec_fd);
    free(rec_rgba);
    free(rec_rgb);
#ifdef ODE_ENABLE_DASH
    if (ode_be)   { ode_backend_cleanup(ode_be); free(ode_be); }
    if (ode_twin) { dash_3d_twin_destroy(ode_twin); ode_twin = NULL; }
    if (ode_ren)  { dash_renderer_cleanup(ode_ren); free(ode_ren); }
    free(ode_st);
#endif
    if (hud_ok)   hud_cleanup(&hud);
    if (fpga_ok)  fpga_filters_cleanup(&fpga);
    if (scene_ok) city_scene_cleanup(&scene);
    if (input_ok) input_cleanup();
    if (egl_ok)   egl_ctx_cleanup(&egl);
    if (kms_ok)   drm_kms_cleanup(&kms);
    return exit_code;
}
