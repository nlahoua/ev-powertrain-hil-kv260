// SPDX-License-Identifier: MIT
#ifndef CITY_SCENE_H
#define CITY_SCENE_H

#include <GLES2/gl2.h>
#include <pthread.h>
#include "math3d.h"
#include "textures.h"
#include "car_model.h"
#include "input.h"
#include "post.h"
#include "atmosphere.h"
#include "bake.h"

typedef enum {
    MODE_AUTOPILOT = 0,
    MODE_DRIVE,
    MODE_FREEWALK
} SceneMode;

typedef enum {
    CAM_CHASE = 0,
    CAM_HOOD,
    CAM_ORBIT,
    CAM_COUNT
} DriveCamMode;

#define MAX_BUILDINGS     128
#define NUM_TRAFFIC_CARS  8
#define NUM_MOODS         3
#define MAX_STREET_LAMPS  64

typedef struct {
    float min_x, max_x;
    float min_z, max_z;
} BuildingBox;

typedef struct {
    vec3 pos;
    float yaw;
    float speed;
    float wheel_spin;
    float lane_x;
    int dir_z; /* -1 = North (-Z), +1 = South (+Z) */
    vec3 body_tint;
    vec3 underglow_col;
} TrafficCar;

/* Shader programs */
typedef enum {
    PR_SKY = 0,
    PR_ROAD,
    PR_GROUND,
    PR_FACADE,
    PR_PROP,
    PR_WATER,
    PR_FROND,
    PR_CAR,
    PR_EMISSIVE,
    PR_GLOW,
    PR_PSHADOW,
    PR_RAIN,
    PR_ROAD_WET, /* ROAD_FS with WET: three streak taps, overcast (no sun terms) */
    PR_SKYBOX,   /* probe faces: sky copied from the sky cube */
    PR_SKY_NOSUN,/* SKY_FS without sun / cloud glow (moods with sun_glow_k = 0) */
    PR_ROAD_NOLIGHT, /* ROAD_FS without CARLIGHT (day moods without headlights) */
    PR_FACADE_NOGLINT, /* FACADE_FS without sun glint */
    PR_WATER_SHORE,    /* WATER_FS with FOAM */
    PR_HALO,     /* camera-facing billboard halos */
    PR_COUNT
} ProgId;

/* One uniform table for every program (-1 where a program lacks a uniform) */
typedef struct {
    GLuint id;
    unsigned serial; /* render pass of the last shared-uniform upload */
    /* shared lighting / fog / tonemap */
    GLint uVP, uCamPos, uSunDir, uSH, uUpLight, uFogCol, uSunHaze, uFogP, uShXf, uSunK;
    GLint uSunCol, uTM, uTME, uShP;
    /* samplers */
    GLint uTex, uNorm, uNormTex, uEnv, uShadow, uCloudTex, uLightTex;
    /* per object / material */
    GLint uMVP, uModel, uObjOffset, uTintColor, uTintAmount, uAlpha, uFogDensity;
    GLint uLampCol, uHeadCol, uTailCol, uRoadP, uCarPos, uCarFwd, uSheen, uFacadeP;
    GLint uWaterScroll, uWaterSnap, uDeepCol, uShallowCol, uFoamCol, uTime, uAlphaRef;
    GLint uLampPos, uEnvBoost, uEmis, uEmisMask, uDesat, uCarVis;
    GLint uCamRight, uCamUp;
    GLint uPrbPos, uPrbMin, uPrbMax;
    GLint uSunGlow, uCloudLit, uCloudShade, uStarCol, uCloudP, uCloudScroll;
    GLint uPlaneY, uBox, uFall, uVel, uWidth, uRainCol;
} Prog;

/* Static geometry batches (one material each) */
typedef enum {
    BK_ROAD = 0,
    BK_SIDEWALK,
    BK_SAND,
    BK_PLAZA,
    BK_MARKINGS,
    BK_FACADE_HA,
    BK_FACADE_HB,
    BK_FACADE_SA,
    BK_FACADE_SB,
    BK_ROOF,
    BK_PROPS,
    BK_TRUNKS,
    BK_FRONDS,
    BK_WATER,
    BK_WATER_SHORE,
    BK_NEON,
    BK_NEON_PULSE,
    BK_GLOW,
    BK_COUNT
} BatchId;

/* Triangles of a batch are sorted into world grid cells for frustum culling */
typedef struct {
    int first, count; /* vertex range */
    vec3 mn, mx;      /* bounds */
} BatchCell;

typedef struct {
    GLuint vbo;
    int verts;
    BatchCell *cells;
    int ncells;
} Batch;

/* Per-mood lighting state (sky, derived light colours, baked ground map) */
typedef struct {
    int ready;
    AtmoParams atmo;
    AtmoDerived der;
    vec3 sun_dir;
    vec3 sky_up;           /* SH ambient towards the zenith */
    GLuint sky_vbo;
    int sky_verts;
    GLuint sky_cube;       /* small CPU-built environment (probe fallback) */
    int baked;
    GLuint ground_tex;
    GroundMapInfo gm;
    unsigned char *gm_r;   /* CPU copy of the sun-projected occluder heights */
} MoodRuntime;

/* Dynamic reflection probe (double-buffered cube map) */
typedef struct {
    int size;
    GLuint cube[2];
    GLuint fbo, depth_rb;
    int front;
    vec3 pos;       /* capture position of the front cube */
    vec3 box_min;   /* street box around pos (relative to it): parallax */
    vec3 box_max;   /* correction of the road reflections */
    vec3 next_pos;  /* capture position of the cube being rendered */
    int next_face;  /* faces of the back cube done (6 = idle) */
    int valid;
    int mood;
    /* sky-only cube (clouds, sun glow): reflected by the open ocean, and the
       environment while the probe has no capture of the current mood */
    GLuint sky;
    int sky_mood;   /* mood shown by the sky cube, -1 = none */
    int sky_face;   /* next face to refresh */
    unsigned tick;  /* frames: the sky cube refreshes every other one */
} Probe;

/*
 * Ground maps of the moods that are not on screen yet are baked in the
 * background (on the cores the render thread leaves free); the render thread
 * uploads a finished bake when its mood is shown. Finished bakes are cached
 * on disk (~/.cache/ocean_drive), so later starts skip the bake.
 */
typedef struct {
    pthread_t thread;
    pthread_mutex_t lock;
    int running;                    /* worker thread was started */
    int queued[NUM_MOODS];          /* still to be baked by the worker */
    int done[NUM_MOODS];            /* 1 = result waiting, -1 = failed */
    unsigned char *mips[NUM_MOODS]; /* RGBA mip chain of a finished bake */
    GroundMapInfo info[NUM_MOODS];
} BakeWorker;

/* Shared values of the render pass being recorded */
typedef struct {
    mat4 vp;
    Frustum fr;
    vec3 cam;
    vec3 cam_right, cam_up;
    int probe;       /* 1 = reflection probe face (Reinhard, reduced content) */
    float dist_scale;/* multiplies the per-batch draw distances */
    float tm[4];
    float tme[3];
} PassCtx;

typedef struct {
    RenderConfig cfg;
    PostFx post;

    Prog pr[PR_COUNT];
    unsigned pass_serial;
    PassCtx pc;

    TextureSet textures;
    CarMesh car_mesh;
    CarLitLocs loc_car_lit;
    CarGlowLocs loc_car_glow;

    Batch batch[BK_COUNT];
    GLuint rain_vbo; int rain_verts;
    GLuint sun_vbo;  int sun_verts;
    GLuint streak_vbo;     /* per-frame wet-road reflections of the lamps */

    MoodRuntime moods[NUM_MOODS];
    Probe probe;
    BakeWorker bake;
    GLuint neutral_tex;    /* ground map stand-in while a bake is running */
    GLuint carlight_tex;   /* player's head pool (R) and tail glow (G) on the road */
    GLuint skybox_vbo;     /* unit cube for PR_SKYBOX */

    /* static data for the shadow bakes and the car lighting */
    OccList occ;
    BakeLamp *lamps;
    int nlamps;
    vec3 street_lamps[MAX_STREET_LAMPS];
    int n_street_lamps;

    /* Colliders */
    BuildingBox buildings[MAX_BUILDINGS];
    int num_buildings;

    /* Viewport & timing */
    int width, height;
    float aspect;
    int window_samples;    /* MSAA samples of the window surface */
    float time_sec;
    float autopilot_t;
    float last_render_time;
    float sun_vis;         /* smoothed sun visibility (shafts, flare) */
    float sun_cloud;       /* sun transmittance through the cloud layer */
    vec2 sun_uv;           /* last on-screen sun position */

    /* Modes & mood */
    SceneMode mode;
    DriveCamMode drive_cam;
    int mood;

    /* Player car state */
    vec3 player_pos;
    float player_yaw;
    float player_speed;
    float player_steer;
    float player_roll;
    float player_pitch;
    float player_wheel_spin;
    int player_braking;

    /* Camera state */
    vec3 cam_pos;
    vec3 cam_target;
    float free_yaw;
    float free_pitch;
    float orbit_yaw;
    float orbit_pitch;

    /* AI Traffic */
    TrafficCar traffic[NUM_TRAFFIC_CARS];

    /* per-frame draw statistics, printed when OCEAN_STATS is set */
    int stats_on;
    unsigned stat_frames, stat_draws;
    unsigned stat_verts_main, stat_verts_probe, stat_verts_dyn;
    unsigned frame_draws, frame_verts_main, frame_verts_dyn;
    unsigned stat_batch[BK_COUNT]; /* main-pass vertices per batch */
    double stat_t_probe, stat_t_scene, stat_t_post; /* OCEAN_STATS=2 */
    unsigned prof_skip; /* OCEAN_SKIP: parts left out of the main view */
    int prof_hold;      /* OCEAN_HOLD: the autopilot camera stays at OCEAN_T0 */
} CityScene;

/* cfg may be NULL (medium preset) */
int city_scene_init(CityScene *s, int width, int height, int initial_mood, const RenderConfig *cfg);
void city_scene_resize(CityScene *s, int width, int height);
void city_scene_set_mood(CityScene *s, int mood);
void city_scene_set_autopilot_time(CityScene *s, float t_sec);
void city_scene_reset(CityScene *s);
void city_scene_update(CityScene *s, const InputState *in, float dt);
void city_scene_render(CityScene *s);
void city_scene_cleanup(CityScene *s);

const char *city_scene_mode_name(SceneMode m);
const char *city_scene_cam_name(DriveCamMode c);
const char *city_scene_mood_name(int mood);

#endif /* CITY_SCENE_H */
