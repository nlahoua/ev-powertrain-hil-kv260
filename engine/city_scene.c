// SPDX-License-Identifier: MIT
/*
 * Ocean Drive scene runtime: mood lighting (sky, fog, baked ground map),
 * dynamic reflection probe, culled render passes, post-processing
 * parameters and the driving / camera simulation.
 */
#define SHADERS_INCLUDE_SOURCES
#include "scene_internal.h"

#include <dirent.h>
#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

/* ------------------------------------------------------------------ */
/* Moods                                                               */
/* ------------------------------------------------------------------ */

/*
 * Sky values are physical (single scattering, see atmosphere.c). Light and
 * material values below "lights" are final linear radiance scales with the
 * exposure already applied; colours of sprites/rain are display space.
 */
typedef struct {
    const char *name;
    /* sky / sun */
    vec3  sun_dir;
    float sun_intensity, sun_direct; /* sun_direct < 0: direct light = moon_col */
    vec3  moon_col;                  /* before exposure */
    float rayleigh, mie, mie_g;
    vec3  tint_h, tint_z;
    float exposure;
    vec3  city_glow;
    float overcast;
    vec3  overcast_col;
    vec3  ground_albedo;
    /* fog and near-ground bounce light */
    float fog_density, fog_falloff, fog_max;
    vec3  up_light;
    float up_falloff;
    /* clouds */
    float cloud_density, cloud_glow, cirrus;
    float cloud_sun_k, cloud_amb_k, cloud_shade_k;
    vec3  cloud_add, shade_add, star_col;
    float sun_glow_k;
    vec2  cloud_speed;
    /* lights & materials */
    vec3  lamp_col;
    float wet_scale, wet_bias, env_scale, sheen;
    float window_emis, glint, neon_emis, car_light_emis;
    float neon_mask, car_light_mask, neon_desat;
    float car_halo, halo_alpha, under_alpha, cone_alpha;
    vec3  head_col, tail_col;
    vec3  water_deep, water_shallow; /* albedos, lit by sky + sun */
    float foam;
    int   rain;
    vec3  rain_col;
    vec3  sun_sprite;
    float sun_size;
    float car_shadow, contact_shadow;
    /* post */
    float bloom_scale, bloom_bias;
    float bloom_k1, bloom_k2, bloom_strength;
    float ray_strength, ray_decay;
    vec3  ray_col;
    float sat, contrast, vignette;
    vec3  lift, gain;
    float flare;
} MoodDef;

static const MoodDef k_moods[NUM_MOODS] = {
    {
        .name = "Golden Hour",
        .sun_dir = { 0.45f, 0.12f, -0.885f },
        .sun_intensity = 20.0f, .sun_direct = 6.37f,
        .moon_col = { 0.0f, 0.0f, 0.0f },
        .rayleigh = 1.0f, .mie = 1.4f, .mie_g = 0.70f,
        .tint_h = { 1.00f, 0.97f, 1.00f }, .tint_z = { 0.92f, 1.15f, 1.85f },
        .exposure = 0.50f,
        /* bluish horizon light that single scattering misses (anti-solar side) */
        .city_glow = { 0.030f, 0.050f, 0.105f }, .overcast = 0.0f, .overcast_col = { 0.0f, 0.0f, 0.0f },
        .ground_albedo = { 0.22f, 0.20f, 0.18f },
        .fog_density = 0.0012f, .fog_falloff = 0.015f, .fog_max = 0.80f,
        .up_light = { 0.030f, 0.030f, 0.036f }, .up_falloff = 0.15f,
        .cloud_density = 1.15f, .cloud_glow = 0.55f, .cirrus = 0.75f,
        .cloud_sun_k = 0.30f, .cloud_amb_k = 0.55f, .cloud_shade_k = 0.75f,
        .cloud_add = { 0.0f, 0.0f, 0.0f }, .shade_add = { 0.020f, 0.012f, 0.020f },
        .star_col = { 0.0f, 0.0f, 0.0f },
        .sun_glow_k = 2.6f, .cloud_speed = { 0.0030f, 0.0011f },
        .lamp_col = { 0.55f, 0.36f, 0.16f },
        .wet_scale = 1.0f, .wet_bias = -0.85f, .env_scale = 1.0f, .sheen = 0.35f,
        .window_emis = 0.8f, .glint = 1.0f, .neon_emis = 1.8f, .car_light_emis = 3.0f,
        .neon_mask = 0.55f, .car_light_mask = 0.70f, .neon_desat = 0.15f,
        .car_halo = 0.6f, .halo_alpha = 0.22f, .under_alpha = 0.10f, .cone_alpha = 0.0f,
        .head_col = { 0.20f, 0.19f, 0.16f }, .tail_col = { 0.030f, 0.002f, 0.002f },
        .water_deep = { 0.02f, 0.06f, 0.09f }, .water_shallow = { 0.05f, 0.20f, 0.21f }, .foam = 0.75f,
        .rain = 0, .rain_col = { 0.0f, 0.0f, 0.0f },
        .sun_sprite = { 1.0f, 0.74f, 0.42f }, .sun_size = 1.0f,
        .car_shadow = 0.70f, .contact_shadow = 0.85f,
        .bloom_scale = 0.50f, .bloom_bias = -0.65f,
        .bloom_k1 = 0.75f, .bloom_k2 = 0.55f, .bloom_strength = 0.75f,
        .ray_strength = 0.9f, .ray_decay = 0.94f, .ray_col = { 1.0f, 0.72f, 0.42f },
        .sat = 1.00f, .contrast = 1.03f, .vignette = 0.18f,
        .lift = { 0.010f, 0.016f, 0.032f }, .gain = { 1.02f, 1.0f, 0.96f },
        .flare = 0.40f
    },
    {
        .name = "Rainy Neon Midnight",
        .sun_dir = { 0.08f, 0.16f, -0.984f },
        .sun_intensity = 0.08f, .sun_direct = -1.0f,
        .moon_col = { 0.012f, 0.016f, 0.030f },
        .rayleigh = 1.0f, .mie = 3.0f, .mie_g = 0.60f,
        .tint_h = { 1.0f, 1.0f, 1.0f }, .tint_z = { 1.0f, 1.0f, 1.0f },
        .exposure = 1.0f,
        .city_glow = { 0.075f, 0.040f, 0.032f }, .overcast = 0.88f, .overcast_col = { 0.034f, 0.028f, 0.044f },
        .ground_albedo = { 0.10f, 0.10f, 0.11f },
        .fog_density = 0.0042f, .fog_falloff = 0.018f, .fog_max = 0.96f,
        .up_light = { 0.060f, 0.034f, 0.050f }, .up_falloff = 0.09f,
        .cloud_density = 1.3f, .cloud_glow = 0.0f, .cirrus = 0.3f,
        .cloud_sun_k = 0.30f, .cloud_amb_k = 0.50f, .cloud_shade_k = 0.60f,
        .cloud_add = { 0.060f, 0.042f, 0.060f }, .shade_add = { 0.020f, 0.017f, 0.028f },
        .star_col = { 0.0f, 0.0f, 0.0f },
        .sun_glow_k = 0.0f, .cloud_speed = { 0.0060f, 0.0024f },
        .lamp_col = { 2.4f, 1.55f, 0.75f },
        .wet_scale = 0.6f, .wet_bias = 0.72f, .env_scale = 1.25f, .sheen = 1.2f,
        .window_emis = 2.2f, .glint = 0.0f, .neon_emis = 4.5f, .car_light_emis = 7.0f,
        .neon_mask = 0.85f, .car_light_mask = 0.95f, .neon_desat = 0.0f,
        .car_halo = 1.0f, .halo_alpha = 1.0f, .under_alpha = 0.45f, .cone_alpha = 0.30f,
        .head_col = { 1.8f, 1.7f, 1.45f }, .tail_col = { 0.045f, 0.0025f, 0.0018f },
        .water_deep = { 0.02f, 0.05f, 0.08f }, .water_shallow = { 0.04f, 0.10f, 0.12f }, .foam = 0.4f,
        .rain = 1, .rain_col = { 0.20f, 0.20f, 0.23f },
        .sun_sprite = { 0.0f, 0.0f, 0.0f }, .sun_size = 0.0f,
        .car_shadow = 0.0f, .contact_shadow = 0.9f,
        .bloom_scale = 0.65f, .bloom_bias = -0.45f,
        .bloom_k1 = 0.8f, .bloom_k2 = 0.7f, .bloom_strength = 1.0f,
        .ray_strength = 0.0f, .ray_decay = 0.92f, .ray_col = { 0.0f, 0.0f, 0.0f },
        .sat = 1.12f, .contrast = 1.08f, .vignette = 0.38f,
        .lift = { 0.0f, 0.006f, 0.020f }, .gain = { 1.0f, 0.98f, 1.03f },
        .flare = 0.0f
    },
    {
        .name = "Tropical Afternoon",
        .sun_dir = { 0.45f, 0.62f, 0.64f },
        .sun_intensity = 20.0f, .sun_direct = 6.37f,
        .moon_col = { 0.0f, 0.0f, 0.0f },
        .rayleigh = 1.0f, .mie = 0.9f, .mie_g = 0.65f,
        /* > 1: stands in for the multiple scattering a single-scatter sky lacks */
        .tint_h = { 1.30f, 1.50f, 2.90f }, .tint_z = { 1.40f, 1.62f, 2.05f },
        .exposure = 0.34f,
        .city_glow = { 0.0f, 0.0f, 0.0f }, .overcast = 0.0f, .overcast_col = { 0.0f, 0.0f, 0.0f },
        .ground_albedo = { 0.30f, 0.28f, 0.25f },
        .fog_density = 0.00065f, .fog_falloff = 0.010f, .fog_max = 0.85f,
        /* sunlit pavement bounce: albedo * (sky + sun * sun.y) / 2 */
        .up_light = { 0.16f, 0.15f, 0.13f }, .up_falloff = 0.12f,
        .cloud_density = 1.0f, .cloud_glow = 0.25f, .cirrus = 0.5f,
        .cloud_sun_k = 0.32f, .cloud_amb_k = 0.9f, .cloud_shade_k = 0.85f,
        .cloud_add = { 0.0f, 0.0f, 0.0f }, .shade_add = { 0.0f, 0.0f, 0.0f },
        .star_col = { 0.0f, 0.0f, 0.0f },
        .sun_glow_k = 2.0f, .cloud_speed = { 0.0040f, 0.0015f },
        .lamp_col = { 0.0f, 0.0f, 0.0f },
        .wet_scale = 1.0f, .wet_bias = -0.85f, .env_scale = 1.0f, .sheen = 0.25f,
        .window_emis = 0.0f, .glint = 1.2f, .neon_emis = 0.5f, .car_light_emis = 1.2f,
        .neon_mask = 0.15f, .car_light_mask = 0.35f, .neon_desat = 0.40f,
        .car_halo = 0.15f, .halo_alpha = 0.0f, .under_alpha = 0.0f, .cone_alpha = 0.0f,
        .head_col = { 0.0f, 0.0f, 0.0f }, .tail_col = { 0.010f, 0.001f, 0.001f },
        .water_deep = { 0.015f, 0.07f, 0.11f }, .water_shallow = { 0.06f, 0.30f, 0.30f }, .foam = 0.8f,
        .rain = 0, .rain_col = { 0.0f, 0.0f, 0.0f },
        .sun_sprite = { 1.0f, 0.97f, 0.90f }, .sun_size = 0.8f,
        .car_shadow = 0.75f, .contact_shadow = 0.85f,
        .bloom_scale = 0.40f, .bloom_bias = -0.70f,
        .bloom_k1 = 0.7f, .bloom_k2 = 0.5f, .bloom_strength = 0.35f,
        .ray_strength = 0.5f, .ray_decay = 0.92f, .ray_col = { 1.0f, 0.95f, 0.85f },
        .sat = 1.06f, .contrast = 1.04f, .vignette = 0.25f,
        .lift = { 0.0f, 0.004f, 0.010f }, .gain = { 1.0f, 1.0f, 0.99f },
        .flare = 0.25f
    }
};

/* Ground map bake: receiver rectangle, elevated receivers, sun disc */
#define BAKE_X0        (-215.0f)
#define BAKE_Z0        (-300.0f)
#define BAKE_X1        (50.0f)
#define BAKE_Z1        (300.0f)
#define BAKE_HSHIFT    45.0f
#define BAKE_HMAX      150.0f
#define SUN_ANG_RADIUS 0.0085f

/* Camera */
#define CAM_FOV_DEG 58.0f
#define CAM_NEAR    0.4f
#define CAM_FAR     1200.0f
#define SUN_DIST    900.0f

/* Per-batch draw distance in metres: 0 = unlimited, < 0 = not drawn */
static const float k_dist_main[BK_COUNT] = {
    0.0f,                   /* road */
    600.0f,                 /* sidewalk */
    0.0f,                   /* sand */
    0.0f,                   /* plaza */
    220.0f,                 /* markings */
    0.0f, 0.0f, 0.0f, 0.0f, /* facades */
    700.0f,                 /* roof */
    300.0f,                 /* props */
    450.0f,                 /* trunks */
    380.0f,                 /* fronds */
    0.0f,                   /* water */
    0.0f,                   /* water shore */
    0.0f, 0.0f,             /* neon */
    500.0f                  /* halos */
};
static const float k_dist_probe[BK_COUNT] = {
    320.0f,                 /* road */
    160.0f,                 /* sidewalk */
    400.0f,                 /* sand */
    220.0f,                 /* plaza */
    -1.0f,                  /* markings */
    0.0f, 0.0f, 0.0f, 0.0f, /* facades (skyline matters in reflections) */
    500.0f,                 /* roof */
    -1.0f,                  /* props */
    120.0f,                 /* trunks */
    120.0f,                 /* fronds */
    0.0f,                   /* water */
    0.0f,                   /* water shore */
    600.0f, 600.0f,         /* neon */
    -1.0f                   /* halos */
};

static const GroundMapInfo k_neutral_gm = {
    0.0f, 0.0f, 1.0f, 1.0f, 1, 1, 0.0f, 0.0f, 1.0f, 1.0f
};

/* ------------------------------------------------------------------ */
/* Small helpers                                                       */
/* ------------------------------------------------------------------ */

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static float wrapf(float x, float period) {
    float r = fmodf(x, period);
    return (r < 0.0f) ? r + period : r;
}

static float tm_hejl(float x) {
    x = clampf(x, 0.0f, 60.0f);
    return (x * (6.2f * x + 0.5f)) / (x * (6.2f * x + 1.7f) + 0.06f);
}

static vec3 tonemap_hejl(vec3 c) {
    return v3(tm_hejl(c.x), tm_hejl(c.y), tm_hejl(c.z));
}

static vec3 tonemap_reinhard(vec3 c) {
    c = v3_maxs(c, 0.0f);
    return v3(c.x / (1.0f + c.x), c.y / (1.0f + c.y), c.z / (1.0f + c.z));
}

static void bind_world_vbo(GLuint vbo) {
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, px));
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, nx));
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, u));
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, r));
}

static void bind_pos_only(GLuint vbo) {
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(Vertex), (const void *)offsetof(Vertex, px));
}

static void bind_tex(int unit, GLuint tex) {
    glActiveTexture((GLenum)(GL_TEXTURE0 + unit));
    glBindTexture(GL_TEXTURE_2D, tex);
    if (unit != 0) glActiveTexture(GL_TEXTURE0);
}

static vec3 player_fwd(const CityScene *s) {
    return v3(-sinf(s->player_yaw), 0.0f, -cosf(s->player_yaw));
}

/* Samples of the colour target the scene pass renders into */
static int target_samples(const CityScene *s) {
    return s->post.active ? s->post.msaa_samples : s->window_samples;
}

/* ------------------------------------------------------------------ */
/* Programs and per-pass uniforms                                      */
/* ------------------------------------------------------------------ */

static void prog_locs(Prog *p) {
    const GLuint id = p->id;
#define LOC(n) p->n = glGetUniformLocation(id, #n)
    LOC(uVP); LOC(uCamPos); LOC(uSunDir); LOC(uUpLight); LOC(uFogCol); LOC(uSunHaze);
    LOC(uFogP); LOC(uShXf); LOC(uSunK); LOC(uSunCol); LOC(uTM); LOC(uTME); LOC(uShP);
    LOC(uTex); LOC(uNorm); LOC(uNormTex); LOC(uEnv); LOC(uShadow); LOC(uCloudTex); LOC(uLightTex);
    LOC(uMVP); LOC(uModel); LOC(uObjOffset); LOC(uTintColor); LOC(uTintAmount);
    LOC(uAlpha); LOC(uFogDensity);
    LOC(uLampCol); LOC(uHeadCol); LOC(uTailCol); LOC(uRoadP); LOC(uCarPos); LOC(uCarFwd);
    LOC(uSheen); LOC(uFacadeP);
    LOC(uWaterScroll); LOC(uWaterSnap); LOC(uDeepCol); LOC(uShallowCol); LOC(uFoamCol);
    LOC(uTime); LOC(uAlphaRef); LOC(uEnvBoost); LOC(uEmis); LOC(uEmisMask); LOC(uDesat); LOC(uCarVis);
    LOC(uCamRight); LOC(uCamUp);
    LOC(uSunGlow); LOC(uCloudLit); LOC(uCloudShade); LOC(uStarCol); LOC(uCloudP); LOC(uCloudScroll);
    LOC(uPlaneY); LOC(uBox); LOC(uFall); LOC(uVel); LOC(uWidth); LOC(uRainCol);
    LOC(uPrbPos); LOC(uPrbMin); LOC(uPrbMax);
#undef LOC
    p->uSH = glGetUniformLocation(id, "uSH[0]");
    p->uLampPos = glGetUniformLocation(id, "uLampPos[0]");

    /* Fixed texture units: 0 material, 1 normal map, 2 env cube, 3 ground map,
       4 clouds, 5 car lights */
    glUseProgram(id);
    if (p->uTex >= 0)      glUniform1i(p->uTex, 0);
    if (p->uNorm >= 0)     glUniform1i(p->uNorm, 1);
    if (p->uNormTex >= 0)  glUniform1i(p->uNormTex, 1);
    if (p->uEnv >= 0)      glUniform1i(p->uEnv, 2);
    if (p->uShadow >= 0)   glUniform1i(p->uShadow, 3);
    if (p->uCloudTex >= 0) glUniform1i(p->uCloudTex, 4);
    if (p->uLightTex >= 0) glUniform1i(p->uLightTex, 5);
    p->serial = 0;
}

static int build_programs(CityScene *s) {
    const char *vs[PR_COUNT] = {
        SKY_VS, ROAD_VS, GROUND_VS, FACADE_VS, PROP_VS, WATER_VS,
        FROND_VS, CAR_VS, EMISSIVE_VS, GLOW_VS, PSHADOW_VS, RAIN_VS, ROAD_VS, SKYBOX_VS,
        SKY_VS, ROAD_VS, FACADE_VS, WATER_VS, HALO_VS
    };
    const char *fs[PR_COUNT] = {
        SKY_FS, ROAD_FS, GROUND_FS, FACADE_FS, PROP_FS, WATER_FS,
        FROND_FS, CAR_FS, EMISSIVE_FS, GLOW_FS, PSHADOW_FS, RAIN_FS, ROAD_FS, SKYBOX_FS,
        SKY_FS, ROAD_FS, FACADE_FS, WATER_FS, GLOW_FS
    };
    static const char *defs[PR_COUNT] = {
        [PR_ROAD] = "#define CARLIGHT 1\n",
        [PR_ROAD_WET] = "#define WET 1\n#define CARLIGHT 1\n",
        [PR_SKY_NOSUN] = "#define NOSUN 1\n",
        [PR_FACADE] = "#define GLINT 1\n",
        [PR_WATER_SHORE] = "#define FOAM 1\n"
    };
    static const char *names[PR_COUNT] = {
        "SKY", "ROAD", "GROUND", "FACADE", "PROP", "WATER",
        "FROND", "CAR", "EMISSIVE", "GLOW", "PSHADOW", "RAIN", "ROAD_WET", "SKYBOX",
        "SKY_NOSUN", "ROAD_NOLIGHT", "FACADE_NOGLINT", "WATER_SHORE", "HALO"
    };
    for (int i = 0; i < PR_COUNT; ++i) {
        s->pr[i].id = shader_build_program_defs(vs[i], fs[i], defs[i], names[i]);
        if (!s->pr[i].id) return -1;
        prog_locs(&s->pr[i]);
    }
    return 0;
}

/*
 * The player's own lights on the road, over x in [-20, 20] m (right of the
 * car) and z in [-16, 64] m (ahead): R = headlight pool, G = tail-light
 * glow (scaled by the wetness in ROAD_FS). Zero on the border, so clamping
 * ends both outside the map.
 */
static GLuint build_carlight_tex(void) {
    enum { W = 128, H = 256 };
    unsigned char *buf = (unsigned char *)calloc((size_t)W * H * 4, 1);
    if (!buf) return 0;
    for (int j = 1; j < H - 1; ++j) {
        float z = ((float)j + 0.5f) / (float)H * 80.0f - 16.0f;
        for (int i = 1; i < W - 1; ++i) {
            float x = fabsf((((float)i + 0.5f) / (float)W - 0.5f) * 40.0f);
            float hz = z - 2.3f;
            float hcone = fmaxf(1.0f - x / (1.1f + fmaxf(hz, 0.0f) * 0.30f), 0.0f);
            float hl = hcone * clampf(hz * 0.6f, 0.0f, 1.0f) / (1.0f + hz * hz * 0.010f);
            hl *= 1.0f - smoothstepf(50.0f, 61.0f, hz);
            float tx = fmaxf(1.0f - x * 0.45f, 0.0f);
            float tz = clampf((-z - 2.2f) * 0.65f, 0.0f, 1.0f) * clampf((15.0f + z) * 0.085f, 0.0f, 1.0f);
            unsigned char *px = buf + ((size_t)j * W + (size_t)i) * 4;
            px[0] = (unsigned char)(clampf(hl, 0.0f, 1.0f) * 255.0f + 0.5f);
            px[1] = (unsigned char)(clampf(tx * tx * tz, 0.0f, 1.0f) * 255.0f + 0.5f);
            px[3] = 255;
        }
    }
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, buf);
    glBindTexture(GL_TEXTURE_2D, 0);
    free(buf);
    return t;
}

static const GroundMapInfo *ground_info(const CityScene *s) {
    const MoodRuntime *mr = &s->moods[s->mood];
    return (mr->baked > 0) ? &mr->gm : &k_neutral_gm;
}

static GLuint ground_map_tex(const CityScene *s) {
    const MoodRuntime *mr = &s->moods[s->mood];
    return (mr->baked > 0 && mr->ground_tex) ? mr->ground_tex : s->neutral_tex;
}

/* Sky without the city: GPU sky cube when rendered, else the small CPU cube */
static GLuint sky_env(const CityScene *s) {
    const Probe *pb = &s->probe;
    if (pb->sky && pb->sky_mood == s->mood) return pb->sky;
    return s->moods[s->mood].sky_cube;
}

static GLuint env_cube(const CityScene *s) {
    const Probe *pb = &s->probe;
    if (pb->size > 0 && pb->valid && pb->mood == s->mood) return pb->cube[pb->front];
    return sky_env(s);
}

static void bind_env(GLuint cube) {
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cube);
    glActiveTexture(GL_TEXTURE0);
}

/* Everything that is constant during one render pass */
static void upload_shared(CityScene *s, ProgId id) {
    const Prog *p = &s->pr[id];
    const MoodDef *md = &k_moods[s->mood];
    const MoodRuntime *mr = &s->moods[s->mood];
    const AtmoDerived *der = &mr->der;
    const GroundMapInfo *gm = ground_info(s);
    const PassCtx *pc = &s->pc;
    const float t = s->time_sec;
    const vec3 sd = mr->sun_dir;
    const vec3 lit = v3_add(mr->sky_up, v3_scale(der->sun_col, fmaxf(sd.y, 0.0f)));

    if (p->uVP >= 0)      glUniformMatrix4fv(p->uVP, 1, GL_FALSE, pc->vp.m);
    if (p->uCamPos >= 0)  glUniform3f(p->uCamPos, pc->cam.x, pc->cam.y, pc->cam.z);
    if (p->uSunDir >= 0)  glUniform3f(p->uSunDir, sd.x, sd.y, sd.z);
    if (p->uSH >= 0)      glUniform3fv(p->uSH, 4, &der->sh[0].x);
    if (p->uUpLight >= 0) glUniform4f(p->uUpLight, md->up_light.x, md->up_light.y, md->up_light.z, md->up_falloff);
    if (p->uFogCol >= 0)  glUniform3f(p->uFogCol, der->fog_col.x, der->fog_col.y, der->fog_col.z);
    if (p->uSunHaze >= 0) glUniform3f(p->uSunHaze, der->sun_haze.x, der->sun_haze.y, der->sun_haze.z);
    if (p->uFogP >= 0)    glUniform4f(p->uFogP, md->fog_density, md->fog_falloff, md->fog_max, 0.0f);
    if (p->uShXf >= 0)    glUniform4f(p->uShXf, gm->x0, gm->z0, 1.0f / gm->sx, 1.0f / gm->sz);
    if (p->uSunK >= 0)    glUniform2f(p->uSunK, gm->kx, gm->kz);
    if (p->uShP >= 0)     glUniform4f(p->uShP, gm->hmax, 1.5f, 0.0f, 0.0f);
    if (p->uSunCol >= 0)  glUniform3f(p->uSunCol, der->sun_col.x, der->sun_col.y, der->sun_col.z);
    if (p->uTM >= 0)      glUniform4fv(p->uTM, 1, pc->tm);
    if (p->uTME >= 0)     glUniform3fv(p->uTME, 1, pc->tme);

    /* lights & materials */
    if (p->uLampCol >= 0) glUniform3f(p->uLampCol, md->lamp_col.x, md->lamp_col.y, md->lamp_col.z);
    if (p->uHeadCol >= 0) {
        vec3 h = pc->probe ? v3(0.0f, 0.0f, 0.0f) : md->head_col;
        glUniform3f(p->uHeadCol, h.x, h.y, h.z);
    }
    if (p->uTailCol >= 0) {
        vec3 tc = pc->probe ? v3(0.0f, 0.0f, 0.0f) : v3_scale(md->tail_col, s->player_braking ? 2.2f : 1.0f);
        glUniform3f(p->uTailCol, tc.x, tc.y, tc.z);
    }
    if (p->uRoadP >= 0)   glUniform4f(p->uRoadP, md->wet_scale, md->wet_bias, 0.0f, md->env_scale);
    if (p->uPrbPos >= 0) {
        /* the box the road intersects its reflected rays with (see ROAD_FS);
           a sky-only environment is distant: a huge box leaves R unchanged */
        const Probe *pb = &s->probe;
        int box = pb->size > 0 && pb->valid && pb->mood == s->mood;
        vec3 o = box ? pb->pos : pc->cam;
        vec3 mn = box ? pb->box_min : v3(-500.0f, -500.0f, -500.0f);
        vec3 mx = box ? pb->box_max : v3(500.0f, 500.0f, 500.0f);
        glUniform3f(p->uPrbPos, o.x, o.y, o.z);
        if (p->uPrbMin >= 0) glUniform3f(p->uPrbMin, mn.x, mn.y, mn.z);
        if (p->uPrbMax >= 0) glUniform3f(p->uPrbMax, mx.x, mx.y, mx.z);
    }
    if (p->uCarPos >= 0)  glUniform3f(p->uCarPos, s->player_pos.x, s->player_pos.y, s->player_pos.z);
    if (p->uCarFwd >= 0) {
        vec3 f = player_fwd(s);
        glUniform2f(p->uCarFwd, f.x, f.z);
    }
    if (p->uSheen >= 0)   glUniform1f(p->uSheen, md->sheen);
    if (p->uFacadeP >= 0) glUniform3f(p->uFacadeP, md->window_emis, md->glint, md->env_scale);
    if (p->uEnvBoost >= 0) glUniform1f(p->uEnvBoost, 1.0f);
    if (p->uCarVis >= 0)   glUniform1f(p->uCarVis, 1.0f);
    if (p->uDesat >= 0)    glUniform1f(p->uDesat, 0.0f);
    if (p->uEmisMask >= 0) glUniform1f(p->uEmisMask, 0.0f);
    if (p->uCamRight >= 0) glUniform3f(p->uCamRight, pc->cam_right.x, pc->cam_right.y, pc->cam_right.z);
    if (p->uCamUp >= 0)    glUniform3f(p->uCamUp, pc->cam_up.x, pc->cam_up.y, pc->cam_up.z);
    if (p->uAlphaRef >= 0) {
        int a2c = s->cfg.a2c && !pc->probe && target_samples(s) > 0;
        glUniform1f(p->uAlphaRef, a2c ? 0.2f : 0.5f);
    }

    /* ocean */
    if (p->uWaterScroll >= 0)
        glUniform4f(p->uWaterScroll, wrapf(t * 0.020f, 1.0f), wrapf(t * 0.012f, 1.0f),
                    wrapf(-t * 0.014f, 1.0f), wrapf(t * 0.022f, 1.0f));
    if (p->uWaterSnap >= 0) {
        const vec3 c = pc->cam;
        glUniform4f(p->uWaterSnap,
                    floorf(c.x * 0.045f), floorf(c.z * 0.045f),
                    floorf(c.x * 0.08161f + c.z * 0.05300f),
                    floorf(c.x * -0.06452f + c.z * 0.09936f));
    }
    if (p->uDeepCol >= 0) {
        vec3 c = v3_mul(md->water_deep, lit);
        glUniform3f(p->uDeepCol, c.x, c.y, c.z);
    }
    if (p->uShallowCol >= 0) {
        vec3 c = v3_mul(md->water_shallow, lit);
        glUniform3f(p->uShallowCol, c.x, c.y, c.z);
    }
    if (p->uFoamCol >= 0) {
        vec3 c = v3_scale(lit, md->foam);
        glUniform3f(p->uFoamCol, c.x, c.y, c.z);
    }

    /* animation clocks wrapped to a common period of their sines (FP16 safe) */
    if (p->uTime >= 0) {
        float period = 2.0f * (float)M_PI;
        if (id == PR_WATER || id == PR_WATER_SHORE) period = 2.0f * (float)M_PI / 1.3f;
        if (id == PR_FROND)                         period = 2.0f * (float)M_PI / 0.45f; /* 1.35 and 1.8 rad/s */
        glUniform1f(p->uTime, wrapf(t, period));
    }

    /* sky */
    if (p->uSunGlow >= 0) {
        vec3 g = v3_scale(der->sun_col, md->sun_glow_k);
        glUniform3f(p->uSunGlow, g.x, g.y, g.z);
    }
    if (p->uCloudLit >= 0) {
        vec3 c = v3_add(v3_add(v3_scale(der->sun_col, md->cloud_sun_k),
                               v3_scale(mr->sky_up, md->cloud_amb_k)), md->cloud_add);
        glUniform3f(p->uCloudLit, c.x, c.y, c.z);
    }
    if (p->uCloudShade >= 0) {
        vec3 c = v3_add(v3_scale(mr->sky_up, md->cloud_shade_k), md->shade_add);
        glUniform3f(p->uCloudShade, c.x, c.y, c.z);
    }
    if (p->uStarCol >= 0) glUniform3f(p->uStarCol, md->star_col.x, md->star_col.y, md->star_col.z);
    if (p->uCloudP >= 0)  glUniform4f(p->uCloudP, md->cloud_density, 0.0f, md->cloud_glow, md->cirrus);
    if (p->uCloudScroll >= 0)
        glUniform2f(p->uCloudScroll, wrapf(t * md->cloud_speed.x, 1.0f), wrapf(t * md->cloud_speed.y, 1.0f));

    /* sprites, shadows, rain */
    if (p->uFogDensity >= 0) glUniform1f(p->uFogDensity, md->fog_density * 1.5f);
    if (p->uPlaneY >= 0)     glUniform1f(p->uPlaneY, 0.035f);
    if (p->uBox >= 0)        glUniform3f(p->uBox, 40.0f, 22.0f, 40.0f);
    if (p->uFall >= 0)       glUniform3f(p->uFall, wrapf(1.2f * t, 40.0f), wrapf(9.0f * t, 22.0f), wrapf(0.4f * t, 40.0f));
    if (p->uVel >= 0) {
        vec3 v = v3_scale(v3_norm(v3(-1.2f, -9.0f, -0.4f)), 0.9f);
        glUniform3f(p->uVel, v.x, v.y, v.z);
    }
    if (p->uWidth >= 0)      glUniform1f(p->uWidth, 0.012f);
    if (p->uRainCol >= 0)    glUniform3f(p->uRainCol, md->rain_col.x, md->rain_col.y, md->rain_col.z);
}

static Prog *use_prog(CityScene *s, ProgId id) {
    Prog *p = &s->pr[id];
    glUseProgram(p->id);
    if (p->serial != s->pass_serial) {
        upload_shared(s, id);
        p->serial = s->pass_serial;
    }
    return p;
}

static void begin_pass(CityScene *s, mat4 vp, vec3 cam, int probe) {
    const MoodDef *md = &k_moods[s->mood];
    PassCtx *pc = &s->pc;
    if (++s->pass_serial == 0) s->pass_serial = 1;
    pc->vp = vp;
    pc->fr = frustum_from_vp(vp);
    pc->cam = cam;
    pc->cam_right = v3(1.0f, 0.0f, 0.0f);
    pc->cam_up = v3(0.0f, 1.0f, 0.0f);
    pc->probe = probe;
    pc->dist_scale = (!probe && s->cfg.quality == 0) ? 0.8f : 1.0f;
    if (probe) {
        /* Reinhard: probe texels decode back to HDR with decodeEnv() */
        pc->tm[0] = 0.0f; pc->tm[1] = 1.0f; pc->tm[2] = 0.0f; pc->tm[3] = 1.0f;
        pc->tme[0] = 1.0f; pc->tme[1] = 0.0f; pc->tme[2] = 0.0f;
    } else {
        /* Hejl-Burgess-Dawson filmic curve (gamma included) */
        pc->tm[0] = 6.2f; pc->tm[1] = 0.5f; pc->tm[2] = 6.2f; pc->tm[3] = 1.7f;
        pc->tme[0] = 0.06f; pc->tme[1] = md->bloom_scale; pc->tme[2] = md->bloom_bias;
    }
    bind_env(env_cube(s));
    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, ground_map_tex(s));
    glActiveTexture(GL_TEXTURE4);
    glBindTexture(GL_TEXTURE_2D, s->textures.id[TEX_CLOUDS]);
    glActiveTexture(GL_TEXTURE0);
}

/* Draw statistics (OCEAN_STATS): world vertices go by pass, cars are "dyn" */
static void stat_world(CityScene *s, BatchId id, int verts) {
    s->stat_draws++;
    if (s->pc.probe) s->stat_verts_probe += (unsigned)verts;
    else {
        s->stat_verts_main += (unsigned)verts;
        s->stat_batch[id] += (unsigned)verts;
    }
}

static void stat_dyn(CityScene *s, int verts) {
    s->stat_draws++;
    s->stat_verts_dyn += (unsigned)verts;
}

static void draw_world_range(CityScene *s, BatchId id, int first, int count) {
    glDrawArrays(GL_TRIANGLES, first, count);
    stat_world(s, id, count);
}

/* Draw the visible cells of a batch, merging neighbouring ranges */
static void draw_batch(CityScene *s, BatchId id) {
    const Batch *b = &s->batch[id];
    float maxd = s->pc.probe ? k_dist_probe[id] : k_dist_main[id];
    if (maxd < 0.0f || !b->vbo || b->ncells <= 0) return;
    maxd *= s->pc.dist_scale;
    const float maxd2 = maxd * maxd;
    const vec3 cam = s->pc.cam;

    bind_world_vbo(b->vbo);
    int run_first = 0, run_count = 0;
    for (int i = 0; i < b->ncells; ++i) {
        const BatchCell *c = &b->cells[i];
        int vis = 1;
        if (maxd > 0.0f) {
            float dx = fmaxf(fmaxf(c->mn.x - cam.x, cam.x - c->mx.x), 0.0f);
            float dy = fmaxf(fmaxf(c->mn.y - cam.y, cam.y - c->mx.y), 0.0f);
            float dz = fmaxf(fmaxf(c->mn.z - cam.z, cam.z - c->mx.z), 0.0f);
            vis = (dx * dx + dy * dy + dz * dz) <= maxd2;
        }
        if (vis) vis = frustum_test_aabb(&s->pc.fr, c->mn, c->mx);
        if (vis) {
            if (run_count > 0 && run_first + run_count == c->first) {
                run_count += c->count;
                continue;
            }
            if (run_count > 0) draw_world_range(s, id, run_first, run_count);
            run_first = c->first;
            run_count = c->count;
        } else if (run_count > 0) {
            draw_world_range(s, id, run_first, run_count);
            run_count = 0;
        }
    }
    if (run_count > 0) draw_world_range(s, id, run_first, run_count);
}

/* ------------------------------------------------------------------ */
/* Mood preparation: sky dome, light colours, fallback environment     */
/* ------------------------------------------------------------------ */

/* 16x16 per face, Reinhard encoded like the dynamic probe */
static GLuint build_sky_cube(const AtmoParams *ap, const AtmoDerived *der, vec3 sky_up, vec3 albedo) {
    enum { N = 16 };
    unsigned char buf[N * N * 4];
    const vec3 sd = ap->sun_dir;
    const vec3 ground = v3_mul(albedo, v3_add(sky_up, v3_scale(der->sun_col, fmaxf(sd.y, 0.0f))));
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_CUBE_MAP, tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    for (int f = 0; f < 6; ++f) {
        for (int j = 0; j < N; ++j) {
            float tc = ((float)j + 0.5f) / (float)N * 2.0f - 1.0f;
            for (int i = 0; i < N; ++i) {
                float sc = ((float)i + 0.5f) / (float)N * 2.0f - 1.0f;
                vec3 d;
                switch (f) {
                    case 0:  d = v3(1.0f, -tc, -sc); break;
                    case 1:  d = v3(-1.0f, -tc, sc); break;
                    case 2:  d = v3(sc, 1.0f, tc); break;
                    case 3:  d = v3(sc, -1.0f, -tc); break;
                    case 4:  d = v3(sc, -tc, 1.0f); break;
                    default: d = v3(-sc, -tc, -1.0f); break;
                }
                d = v3_norm(d);
                vec3 L;
                if (d.y >= 0.0f) {
                    L = atmo_sky_radiance(ap, d);
                } else {
                    L = v3_lerp(der->fog_col, ground, smoothstepf(0.0f, -0.12f, d.y));
                }
                vec3 e = tonemap_reinhard(L);
                unsigned char *px = &buf[(j * N + i) * 4];
                px[0] = (unsigned char)(clampf(e.x, 0.0f, 1.0f) * 255.0f + 0.5f);
                px[1] = (unsigned char)(clampf(e.y, 0.0f, 1.0f) * 255.0f + 0.5f);
                px[2] = (unsigned char)(clampf(e.z, 0.0f, 1.0f) * 255.0f + 0.5f);
                px[3] = 255;
            }
        }
        glTexImage2D((GLenum)(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f), 0, GL_RGBA, N, N, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, buf);
    }
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
    return tex;
}

static void mood_prepare(CityScene *s, int m) {
    const MoodDef *md = &k_moods[m];
    MoodRuntime *mr = &s->moods[m];
    AtmoParams *ap = &mr->atmo;

    memset(ap, 0, sizeof(*ap));
    ap->sun_dir        = v3_norm(md->sun_dir);
    ap->sun_intensity  = md->sun_intensity;
    ap->sun_direct     = md->sun_direct > 0.0f ? md->sun_direct : 0.0f;
    ap->rayleigh_scale = md->rayleigh;
    ap->mie_scale      = md->mie;
    ap->mie_g          = md->mie_g;
    ap->tint_horizon   = md->tint_h;
    ap->tint_zenith    = md->tint_z;
    ap->exposure       = md->exposure;
    ap->city_glow      = md->city_glow;
    ap->overcast       = md->overcast;
    ap->overcast_col   = md->overcast_col;

    atmo_derive(ap, md->ground_albedo, &mr->der);
    if (md->sun_direct < 0.0f) mr->der.sun_col = v3_scale(md->moon_col, md->exposure);

    mr->sun_dir = ap->sun_dir;
    mr->sky_up = atmo_eval_sh(mr->der.sh, v3(0.0f, 1.0f, 0.0f));
    mr->sky_vbo = scene_build_sky_vbo(ap, &mr->der, &mr->sky_verts);
    mr->sky_cube = build_sky_cube(ap, &mr->der, mr->sky_up, md->ground_albedo);
    mr->ready = 1;
}

/* ------------------------------------------------------------------ */
/* Ground map bake (synchronous or on the worker thread)               */
/* ------------------------------------------------------------------ */

static void bake_dims(const RenderConfig *cfg, int *w, int *h) {
    if (cfg->shadow_res >= 2048) {
        *w = 1024;
        *h = 2048;
    } else {
        *w = 512;
        *h = 1024;
    }
}

static size_t mip_chain_bytes(int w, int h) {
    size_t total = 0;
    for (;;) {
        total += (size_t)w * (size_t)h * 4u;
        if (w == 1 && h == 1) break;
        w = w > 1 ? w / 2 : 1;
        h = h > 1 ? h / 2 : 1;
    }
    return total;
}

/* Level 0 at the start of base; the smaller levels follow (max for R, 2x2 box for G/B/A) */
static void build_mip_chain(unsigned char *base, int w, int h) {
    unsigned char *src = base;
    while (!(w == 1 && h == 1)) {
        int nw = w > 1 ? w / 2 : 1;
        int nh = h > 1 ? h / 2 : 1;
        unsigned char *dst = src + (size_t)w * (size_t)h * 4u;
        for (int y = 0; y < nh; ++y) {
            int y0 = 2 * y < h ? 2 * y : h - 1;
            int y1 = 2 * y + 1 < h ? 2 * y + 1 : h - 1;
            for (int x = 0; x < nw; ++x) {
                int x0 = 2 * x < w ? 2 * x : w - 1;
                int x1 = 2 * x + 1 < w ? 2 * x + 1 : w - 1;
                const unsigned char *a = src + ((size_t)y0 * w + x0) * 4u;
                const unsigned char *b = src + ((size_t)y0 * w + x1) * 4u;
                const unsigned char *c = src + ((size_t)y1 * w + x0) * 4u;
                const unsigned char *d = src + ((size_t)y1 * w + x1) * 4u;
                unsigned char *o = dst + ((size_t)y * nw + x) * 4u;
                unsigned rmax = a[0];
                if (b[0] > rmax) rmax = b[0];
                if (c[0] > rmax) rmax = c[0];
                if (d[0] > rmax) rmax = d[0];
                o[0] = (unsigned char)rmax;
                for (int k = 1; k < 4; ++k) {
                    o[k] = (unsigned char)(((unsigned)a[k] + b[k] + c[k] + d[k] + 2u) >> 2);
                }
            }
        }
        src = dst;
        w = nw;
        h = nh;
    }
}

/*
 * Disk cache of finished bakes. A bake depends only on the static scene, the
 * sun direction and the bake settings, all of which go into the key: on the
 * board's A53 cores a bake takes seconds, a cache hit a few milliseconds.
 * Bump BAKE_CACHE_VERSION when bake.c changes its output.
 */
#define BAKE_CACHE_VERSION 2u
#ifndef BAKE_SRC_HASH
#define BAKE_SRC_HASH 0u
#endif
static const char k_cache_magic[8] = { 'O', 'D', 'G', 'M', 'A', 'P', '0', '1' };

static uint64_t fnv1a(uint64_t k, const void *data, size_t n) {
    const unsigned char *p = (const unsigned char *)data;
    for (size_t i = 0; i < n; ++i) {
        k ^= p[i];
        k *= 1099511628211ull;
    }
    return k;
}

static uint64_t bake_key(const CityScene *s, int m, int w, int h) {
    const float params[7] = { BAKE_X0, BAKE_Z0, BAKE_X1, BAKE_Z1, BAKE_HSHIFT, BAKE_HMAX, SUN_ANG_RADIUS };
    const unsigned version = BAKE_CACHE_VERSION;
    const unsigned bake_hash = (unsigned)BAKE_SRC_HASH;
    uint64_t k = 1469598103934665603ull;
    k = fnv1a(k, &version, sizeof(version));
    k = fnv1a(k, &bake_hash, sizeof(bake_hash));
    k = fnv1a(k, params, sizeof(params));
    k = fnv1a(k, &s->moods[m].sun_dir, sizeof(vec3));
    k = fnv1a(k, &w, sizeof(w));
    k = fnv1a(k, &h, sizeof(h));
    for (int i = 0; i < s->occ.count; ++i) {
        /* field by field: the struct has padding bytes */
        const OccTri *t = &s->occ.t[i];
        k = fnv1a(k, t->p, sizeof(t->p));
        k = fnv1a(k, t->u, sizeof(t->u));
        k = fnv1a(k, t->v, sizeof(t->v));
        k = fnv1a(k, &t->n, sizeof(t->n));
        k = fnv1a(k, &t->alpha_tested, 1);
        k = fnv1a(k, &t->two_sided, 1);
    }
    for (int i = 0; i < s->nlamps; ++i) {
        k = fnv1a(k, &s->lamps[i].pos, sizeof(vec3));
        k = fnv1a(k, &s->lamps[i].intensity, sizeof(float));
        k = fnv1a(k, &s->lamps[i].radius, sizeof(float));
    }
    if (s->textures.frond_alpha) {
        k = fnv1a(k, s->textures.frond_alpha, (size_t)s->textures.frond_w * (size_t)s->textures.frond_h);
    }
    return k;
}

static int cache_dir(char *dir, size_t n) {
    const char *xdg = getenv("XDG_CACHE_HOME");
    const char *home = getenv("HOME");
    char base[512];
    if (xdg && xdg[0]) {
        snprintf(base, sizeof(base), "%s", xdg);
        mkdir(base, 0755);
    } else if (home && home[0]) {
        snprintf(base, sizeof(base), "%s/.cache", home);
        if (mkdir(base, 0755) != 0 && errno != EEXIST) return -1;
    } else {
        return -1;
    }
    if (snprintf(dir, n, "%s/ocean_drive", base) >= (int)n) return -1;
    if (mkdir(dir, 0755) != 0 && errno != EEXIST) return -1;
    return 0;
}

static int cache_path(char *out, size_t n, uint64_t key) {
    char dir[512];
    if (cache_dir(dir, sizeof(dir)) != 0) return -1;
    snprintf(out, n, "%s/groundmap_%016llx.bin", dir, (unsigned long long)key);
    return 0;
}

typedef struct {
    char path[640];
    time_t mtime;
} CacheEntry;

static int cmp_cache_desc(const void *a, const void *b) {
    const CacheEntry *ea = (const CacheEntry *)a;
    const CacheEntry *eb = (const CacheEntry *)b;
    if (eb->mtime > ea->mtime) return 1;
    if (eb->mtime < ea->mtime) return -1;
    return 0;
}

static void cache_prune(const char *dir, int keep) {
    DIR *dp = opendir(dir);
    if (!dp) return;
    CacheEntry ents[64];
    int n = 0;
    struct dirent *de;
    while ((de = readdir(dp)) != NULL && n < 64) {
        size_t len = strlen(de->d_name);
        if (strncmp(de->d_name, "groundmap_", 10) != 0) continue;
        if (len < 14 || strcmp(de->d_name + len - 4, ".bin") != 0) continue;
        snprintf(ents[n].path, sizeof(ents[n].path), "%s/%s", dir, de->d_name);
        struct stat st;
        if (stat(ents[n].path, &st) == 0 && S_ISREG(st.st_mode)) {
            ents[n].mtime = st.st_mtime;
            n++;
        }
    }
    closedir(dp);
    if (n <= keep) return;
    qsort(ents, (size_t)n, sizeof(ents[0]), cmp_cache_desc);
    for (int i = keep; i < n; ++i) {
        remove(ents[i].path);
    }
}

static unsigned char *cache_load(uint64_t key, int w, int h, GroundMapInfo *info) {
    char path[640];
    if (cache_path(path, sizeof(path), key) != 0) return NULL;
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    char magic[8];
    uint64_t fkey = 0;
    GroundMapInfo fi;
    size_t bytes = mip_chain_bytes(w, h);
    unsigned char *buf = NULL;
    if (fread(magic, sizeof(magic), 1, f) == 1 && memcmp(magic, k_cache_magic, sizeof(magic)) == 0 &&
        fread(&fkey, sizeof(fkey), 1, f) == 1 && fkey == key &&
        fread(&fi, sizeof(fi), 1, f) == 1 && fi.w == w && fi.h == h) {
        buf = (unsigned char *)malloc(bytes);
        if (buf && fread(buf, 1, bytes, f) != bytes) {
            free(buf);
            buf = NULL;
        }
    }
    fclose(f);
    if (buf) *info = fi;
    return buf;
}

static void cache_store(uint64_t key, const GroundMapInfo *info, const unsigned char *mips) {
    char path[640], tmp[660];
    if (cache_path(path, sizeof(path), key) != 0) return;
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "wb");
    if (!f) return;
    size_t bytes = mip_chain_bytes(info->w, info->h);
    int ok = fwrite(k_cache_magic, sizeof(k_cache_magic), 1, f) == 1 &&
             fwrite(&key, sizeof(key), 1, f) == 1 &&
             fwrite(info, sizeof(*info), 1, f) == 1 &&
             fwrite(mips, 1, bytes, f) == bytes;
    if (fclose(f) != 0) ok = 0;
    if (ok) ok = rename(tmp, path) == 0; /* never leave a torn file under the real name */
    if (!ok) remove(tmp);
    else {
        char dir[512];
        if (cache_dir(dir, sizeof(dir)) == 0) cache_prune(dir, 6);
    }
}

/* Thread safe: reads only data that is immutable after init. threads <= 0:
   every core (the caller waits for the result) */
static unsigned char *bake_mood_cpu(const CityScene *s, int m, GroundMapInfo *info, int threads) {
    int w, h;
    bake_dims(&s->cfg, &w, &h);
    double t0 = now_sec();
    uint64_t key = bake_key(s, m, w, h);
    unsigned char *buf = cache_load(key, w, h, info);
    if (buf) {
        printf("[bake] %s: %dx%d ground map loaded from cache in %.0f ms\n",
               k_moods[m].name, w, h, (now_sec() - t0) * 1000.0);
        fflush(stdout);
        return buf;
    }
    buf = (unsigned char *)malloc(mip_chain_bytes(w, h));
    if (!buf) return NULL;
    AlphaMap am = { s->textures.frond_w, s->textures.frond_h, s->textures.frond_alpha };
    if (bake_ground_map(&s->occ, &am, s->moods[m].sun_dir, SUN_ANG_RADIUS, s->lamps, s->nlamps,
                        BAKE_X0, BAKE_Z0, BAKE_X1, BAKE_Z1, BAKE_HSHIFT, BAKE_HMAX,
                        w, h, info, buf, threads) != 0) {
        free(buf);
        return NULL;
    }
    build_mip_chain(buf, w, h);
    printf("[bake] %s: %dx%d ground map in %.0f ms (%.2f x %.2f m per texel)\n",
           k_moods[m].name, w, h, (now_sec() - t0) * 1000.0,
           info->sx / (float)w, info->sz / (float)h);
    fflush(stdout);
    cache_store(key, info, buf);
    return buf;
}

static void upload_ground_map(CityScene *s, int m, const unsigned char *mips, const GroundMapInfo *info) {
    MoodRuntime *mr = &s->moods[m];
    int w = info->w, h = info->h, level = 0;
    const unsigned char *p = mips;

    glGenTextures(1, &mr->ground_tex);
    glBindTexture(GL_TEXTURE_2D, mr->ground_tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    for (;;) {
        glTexImage2D(GL_TEXTURE_2D, level, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, p);
        if (w == 1 && h == 1) break;
        p += (size_t)w * (size_t)h * 4u;
        w = w > 1 ? w / 2 : 1;
        h = h > 1 ? h / 2 : 1;
        level++;
    }
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);

    mr->gm = *info;
    free(mr->gm_r);
    mr->gm_r = (unsigned char *)malloc((size_t)info->w * (size_t)info->h);
    if (mr->gm_r) {
        size_t n = (size_t)info->w * (size_t)info->h;
        for (size_t i = 0; i < n; ++i) mr->gm_r[i] = mips[i * 4u];
    }
    mr->baked = 1;
}

static void *bake_worker_main(void *arg) {
    CityScene *s = (CityScene *)arg;
    BakeWorker *bw = &s->bake;
    /* bakes while the demo runs: leave cores to the render thread and the
       GPU driver (2 of the 4 A53 cores on the KV260) */
    int ncpu = bake_cpu_count();
    int threads = ncpu > 2 ? ncpu - 2 : 1;
    for (int m = 0; m < NUM_MOODS; ++m) {
        pthread_mutex_lock(&bw->lock);
        int todo = bw->queued[m];
        pthread_mutex_unlock(&bw->lock);
        if (!todo) continue;

        GroundMapInfo info;
        memset(&info, 0, sizeof(info));
        unsigned char *mips = bake_mood_cpu(s, m, &info, threads);

        pthread_mutex_lock(&bw->lock);
        bw->queued[m] = 0;
        bw->mips[m] = mips;
        bw->info[m] = info;
        bw->done[m] = mips ? 1 : -1;
        pthread_mutex_unlock(&bw->lock);
    }
    return NULL;
}

static void bake_worker_start(CityScene *s) {
    BakeWorker *bw = &s->bake;
    int any = 0;
    for (int m = 0; m < NUM_MOODS; ++m) {
        bw->queued[m] = (s->moods[m].baked == 0);
        any |= bw->queued[m];
    }
    if (!any) return;
    if (pthread_mutex_init(&bw->lock, NULL) != 0) {
        memset(bw->queued, 0, sizeof(bw->queued));
        return;
    }
    if (pthread_create(&bw->thread, NULL, bake_worker_main, s) != 0) {
        pthread_mutex_destroy(&bw->lock);
        memset(bw->queued, 0, sizeof(bw->queued));
        return;
    }
    bw->running = 1;
}

static void bake_worker_stop(CityScene *s) {
    BakeWorker *bw = &s->bake;
    if (!bw->running) return;
    pthread_join(bw->thread, NULL);
    pthread_mutex_destroy(&bw->lock);
    for (int m = 0; m < NUM_MOODS; ++m) {
        free(bw->mips[m]);
        bw->mips[m] = NULL;
    }
    bw->running = 0;
}

/* Make sure the ground map of mood m is on the GPU (or being baked) */
static void mood_ensure_baked(CityScene *s, int m) {
    MoodRuntime *mr = &s->moods[m];
    if (mr->baked) return;

    if (s->bake.running) {
        unsigned char *mips = NULL;
        GroundMapInfo info;
        int state, queued;
        memset(&info, 0, sizeof(info));
        pthread_mutex_lock(&s->bake.lock);
        state = s->bake.done[m];
        queued = s->bake.queued[m];
        if (state == 1) {
            mips = s->bake.mips[m];
            info = s->bake.info[m];
            s->bake.mips[m] = NULL;
            s->bake.done[m] = 2;
        }
        pthread_mutex_unlock(&s->bake.lock);
        if (mips) {
            upload_ground_map(s, m, mips, &info);
            free(mips);
            return;
        }
        if (state == 0 && queued) return; /* still baking: neutral map meanwhile */
    }

    GroundMapInfo info;
    memset(&info, 0, sizeof(info));
    unsigned char *mips = bake_mood_cpu(s, m, &info, 0);
    if (mips) {
        upload_ground_map(s, m, mips, &info);
        free(mips);
    } else {
        fprintf(stderr, "[bake] %s: ground map bake failed, rendering without baked shadows\n",
                k_moods[m].name);
        mr->baked = -1;
    }
}

static GLuint build_neutral_ground_tex(void) {
    /* no elevated occluder, fully lit, no occlusion, no lamp light */
    static const unsigned char px[4] = { 0, 255, 255, 0 };
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    return t;
}

/* ------------------------------------------------------------------ */
/* Sun visibility (light shafts, lens flare)                           */
/* ------------------------------------------------------------------ */

/* Is the point inside the static shadow volume? (5 taps of the R channel) */
static float static_sun_vis(const CityScene *s, vec3 p) {
    const MoodRuntime *mr = &s->moods[s->mood];
    if (mr->baked <= 0 || !mr->gm_r) return 1.0f;
    const GroundMapInfo *gm = &mr->gm;
    static const float ofs[5][2] = {
        { 0.0f, 0.0f }, { 0.8f, 0.0f }, { -0.8f, 0.0f }, { 0.0f, 0.8f }, { 0.0f, -0.8f }
    };
    float acc = 0.0f;
    for (int k = 0; k < 5; ++k) {
        float qx = p.x + ofs[k][0] - gm->kx * p.y;
        float qz = p.z + ofs[k][1] - gm->kz * p.y;
        int i = (int)floorf((qx - gm->x0) / gm->sx * (float)gm->w);
        int j = (int)floorf((qz - gm->z0) / gm->sz * (float)gm->h);
        if (i < 0 || j < 0 || i >= gm->w || j >= gm->h) {
            acc += 1.0f;
            continue;
        }
        float r = (float)mr->gm_r[(size_t)j * gm->w + i] * (1.0f / 255.0f);
        float H = r * r * gm->hmax;
        acc += clampf((p.y - H) / (0.4f + r * 1.5f) + 1.0f, 0.0f, 1.0f);
    }
    return acc * 0.2f;
}

static float car_sun_vis(const CityScene *s, vec3 pos, float yaw) {
    const MoodRuntime *mr = &s->moods[s->mood];
    if (mr->baked <= 0 || !mr->gm_r) return 1.0f;
    const GroundMapInfo *gm = &mr->gm;
    static const float pts[4][2] = {
        { 0.75f, 1.4f }, { -0.75f, 1.4f }, { 0.75f, -1.4f }, { -0.75f, -1.4f }
    };
    const float c = cosf(yaw), sn = sinf(yaw);
    const float py = pos.y + 0.85f;
    float acc = 0.0f;
    for (int k = 0; k < 4; ++k) {
        float wx = pos.x + pts[k][0] * c + pts[k][1] * sn;
        float wz = pos.z - pts[k][0] * sn + pts[k][1] * c;
        float qx = wx - gm->kx * py;
        float qz = wz - gm->kz * py;
        int i = (int)floorf((qx - gm->x0) / gm->sx * (float)gm->w);
        int j = (int)floorf((qz - gm->z0) / gm->sz * (float)gm->h);
        if (i < 0 || j < 0 || i >= gm->w || j >= gm->h) {
            acc += 1.0f;
            continue;
        }
        float r = (float)mr->gm_r[(size_t)j * gm->w + i] * (1.0f / 255.0f);
        float H = r * r * gm->hmax;
        acc += clampf((py - H) / (0.4f + r * 1.5f) + 1.0f, 0.0f, 1.0f);
    }
    return acc * 0.25f;
}

/* Same cloud lookup as SKY_FS, on the CPU copy of the density channel */
static float sun_cloud_vis(const CityScene *s) {
    const MoodDef *md = &k_moods[s->mood];
    const MoodRuntime *mr = &s->moods[s->mood];
    const unsigned char *cr = s->textures.cloud_r;
    const int W = s->textures.cloud_w, H = s->textures.cloud_h;
    if (!cr || W <= 0 || H <= 0) return 1.0f;
    vec3 n = mr->sun_dir;
    float h = fmaxf(n.y, 0.0f);
    float k = 0.24f / (h + 0.085f);
    float u = n.x * k + wrapf(s->time_sec * md->cloud_speed.x, 1.0f);
    float v = n.z * k + wrapf(s->time_sec * md->cloud_speed.y, 1.0f);
    float fx = u * (float)W - 0.5f, fy = v * (float)H - 0.5f;
    float x0f = floorf(fx), y0f = floorf(fy);
    float tx = fx - x0f, ty = fy - y0f;
    int x0 = (((int)x0f % W) + W) % W, y0 = (((int)y0f % H) + H) % H;
    int x1 = (x0 + 1) % W, y1 = (y0 + 1) % H;
    float a = cr[y0 * W + x0], b = cr[y0 * W + x1], c = cr[y1 * W + x0], d = cr[y1 * W + x1];
    float r = lerpf(lerpf(a, b, tx), lerpf(c, d, tx), ty) * (1.0f / 255.0f);
    float dens = clampf(r * md->cloud_density, 0.0f, 1.0f) * smoothstepf(0.0f, 0.10f, h);
    return 1.0f - 0.9f * dens;
}

static void update_sun_vis(CityScene *s, const mat4 *vp) {
    const MoodDef *md = &k_moods[s->mood];
    const vec3 sd = s->moods[s->mood].sun_dir;
    float target = 0.0f;

    s->sun_cloud = sun_cloud_vis(s);
    if (md->sun_size > 0.0f && sd.y > -0.02f) {
        vec3 sp = v3_add(s->cam_pos, v3_scale(sd, SUN_DIST));
        vec4 c = m4_mul_v4(*vp, (vec4){ sp.x, sp.y, sp.z, 1.0f });
        if (c.w > 1e-3f) {
            float nx = c.x / c.w, ny = c.y / c.w;
            s->sun_uv.x = nx * 0.5f + 0.5f;
            s->sun_uv.y = ny * 0.5f + 0.5f;
            float edge = fmaxf(fabsf(nx), fabsf(ny));
            target = (1.0f - smoothstepf(0.92f, 1.15f, edge)) * s->sun_cloud *
                     static_sun_vis(s, s->cam_pos);
        }
    }
    float dt = s->time_sec - s->last_render_time;
    if (dt <= 0.0f || dt > 0.5f) s->sun_vis = target; /* first frame or teleport */
    else s->sun_vis += (target - s->sun_vis) * (1.0f - expf(-dt * 10.0f));
    s->last_render_time = s->time_sec;
}

/* ------------------------------------------------------------------ */
/* Reflection probe                                                    */
/* ------------------------------------------------------------------ */

static const vec3 k_face_dir[6] = {
    { 1.0f, 0.0f, 0.0f }, { -1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f },
    { 0.0f, -1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 0.0f, 0.0f, -1.0f }
};
static const vec3 k_face_up[6] = {
    { 0.0f, -1.0f, 0.0f }, { 0.0f, -1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f },
    { 0.0f, 0.0f, -1.0f }, { 0.0f, -1.0f, 0.0f }, { 0.0f, -1.0f, 0.0f }
};

static void probe_destroy(Probe *pb) {
    if (pb->cube[0]) glDeleteTextures(1, &pb->cube[0]);
    if (pb->cube[1]) glDeleteTextures(1, &pb->cube[1]);
    if (pb->sky) glDeleteTextures(1, &pb->sky);
    if (pb->fbo) glDeleteFramebuffers(1, &pb->fbo);
    if (pb->depth_rb) glDeleteRenderbuffers(1, &pb->depth_rb);
    memset(pb, 0, sizeof(*pb));
    pb->mood = -1;
    pb->sky_mood = -1;
}

static GLuint make_render_cube(int size) {
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_CUBE_MAP, t);
    for (int f = 0; f < 6; ++f) {
        glTexImage2D((GLenum)(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f), 0, GL_RGBA, size, size, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    }
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_NEAREST);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
    return t;
}

static void probe_init(CityScene *s) {
    Probe *pb = &s->probe;
    memset(pb, 0, sizeof(*pb));
    pb->mood = -1;
    pb->sky_mood = -1;
    pb->size = s->cfg.probe_size;
    if (pb->size <= 0) return;

    pb->cube[0] = make_render_cube(pb->size);
    pb->cube[1] = make_render_cube(pb->size);
    pb->sky = make_render_cube(pb->size);

    glGenRenderbuffers(1, &pb->depth_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, pb->depth_rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT16, pb->size, pb->size);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);

    glGenFramebuffers(1, &pb->fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, pb->fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X, pb->cube[0], 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, pb->depth_rb);
    GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (st != GL_FRAMEBUFFER_COMPLETE) {
        fprintf(stderr, "[probe] cube FBO incomplete (0x%04x): static sky reflections only\n", st);
        probe_destroy(pb);
    }
}

static vec3 probe_target(const CityScene *s) {
    if (s->mode == MODE_FREEWALK) return s->cam_pos;
    return v3(s->player_pos.x, s->player_pos.y + 1.4f, s->player_pos.z);
}

static void render_scene(CityScene *s);
static void draw_sky(CityScene *s);

static void cube_face_target(const Probe *pb, GLuint cube, int face, vec3 clear_col) {
    glBindFramebuffer(GL_FRAMEBUFFER, pb->fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                           (GLenum)(GL_TEXTURE_CUBE_MAP_POSITIVE_X + face), cube, 0);
    glViewport(0, 0, pb->size, pb->size);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glClearColor(clear_col.x, clear_col.y, clear_col.z, 1.0f);
    glClearDepthf(1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

static mat4 cube_face_vp(vec3 pos, int face) {
    mat4 proj = m4_perspective((float)M_PI * 0.5f, 1.0f, 0.5f, 1000.0f);
    mat4 view = m4_lookat(pos, v3_add(pos, k_face_dir[face]), k_face_up[face]);
    return m4_mul(proj, view);
}

static void gen_cube_mips(GLuint cube) {
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cube);
    glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    glActiveTexture(GL_TEXTURE0);
}

static void sky_render_face(CityScene *s, int face) {
    Probe *pb = &s->probe;
    const vec3 origin = v3(0.0f, 0.0f, 0.0f);
    cube_face_target(pb, pb->sky, face, tonemap_reinhard(s->moods[s->mood].der.fog_col));
    begin_pass(s, cube_face_vp(origin, face), origin, 1);
    bind_env(s->moods[s->mood].sky_cube); /* never the cube being rendered */
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_STENCIL_TEST);
    draw_sky(s);
    post_discard_fbo_depth(&s->post);
}

/*
 * The sky cube is redrawn completely on a mood change; afterwards one face
 * per frame keeps the reflected clouds moving with the real ones.
 */
static void sky_update(CityScene *s) {
    Probe *pb = &s->probe;
    if (pb->size <= 0 || !pb->sky) return;
    if (pb->sky_mood != s->mood) {
        pb->sky_mood = -1;
        for (int f = 0; f < 6; ++f) sky_render_face(s, f);
        gen_cube_mips(pb->sky);
        pb->sky_mood = s->mood;
        pb->sky_face = 0;
        return;
    }
    sky_render_face(s, pb->sky_face);
    if (++pb->sky_face >= 6) {
        gen_cube_mips(pb->sky);
        pb->sky_face = 0;
    }
}

static void probe_render_face(CityScene *s, int cube, int face, vec3 pos) {
    Probe *pb = &s->probe;
    cube_face_target(pb, pb->cube[cube], face, tonemap_reinhard(s->moods[s->mood].der.fog_col));
    begin_pass(s, cube_face_vp(pos, face), pos, 1);
    render_scene(s);
    post_discard_fbo_depth(&s->post);
}

/*
 * Street canyon around a capture point, from the building footprints: the
 * facades nearest to p on either side (a little in front of them, where the
 * marquees and neon tubes are) and the next buildings along the street.
 * Open sides (beach, ocean) stay far away, so the sky there reflects as if
 * at infinity. Returned relative to p.
 */
static void probe_box(const CityScene *s, vec3 p, vec3 *bmin, vec3 *bmax) {
    float xl = p.x - 400.0f, xr = p.x + 400.0f;
    float zn = p.z - 400.0f, zf = p.z + 400.0f;
    for (int i = 0; i < s->num_buildings; ++i) {
        const BuildingBox *b = &s->buildings[i];
        if (b->max_z > p.z - 40.0f && b->min_z < p.z + 40.0f) {
            if (b->max_x <= p.x && b->max_x > xl) xl = b->max_x;
            if (b->min_x >= p.x && b->min_x < xr) xr = b->min_x;
        }
        if (b->max_x > p.x - 8.0f && b->min_x < p.x + 8.0f) {
            if (b->max_z <= p.z && b->max_z > zn) zn = b->max_z;
            if (b->min_z >= p.z && b->min_z < zf) zf = b->min_z;
        }
    }
    xl = fminf(xl + 1.5f, p.x - 3.0f);
    xr = fmaxf(xr - 1.5f, p.x + 3.0f);
    zn = fminf(zn + 1.5f, p.z - 3.0f);
    zf = fmaxf(zf - 1.5f, p.z + 3.0f);
    *bmin = v3(xl - p.x, -p.y - 1.0f, zn - p.z);
    *bmax = v3(xr - p.x, 70.0f - p.y, zf - p.z);
}

static void probe_finish_cube(CityScene *s) {
    Probe *pb = &s->probe;
    int back = 1 - pb->front;
    gen_cube_mips(pb->cube[back]);
    pb->front = back;
    pb->pos = pb->next_pos;
    probe_box(s, pb->pos, &pb->box_min, &pb->box_max);
    pb->next_face = 0;
}

/*
 * The back cube is rendered while the front cube is sampled; finished cubes
 * swap. A full capture happens at start-up, on a mood change and after a
 * jump of the camera target.
 */
static void probe_update(CityScene *s) {
    Probe *pb = &s->probe;
    if (pb->size <= 0) return;
    /*
     * Spread over frames: a capture face every other frame (12 frames a cube,
     * the box projection hides most of the lag), a sky face every fourth (the
     * clouds drift slowly), never both in the same frame.
     */
    const unsigned tick = ++pb->tick;
    if (pb->sky_mood != s->mood || (tick & 3u) == 1u) sky_update(s);
    vec3 target = probe_target(s);
    vec3 d = v3_sub(target, pb->pos);
    int full = !pb->valid || pb->mood != s->mood || v3_dot(d, d) > 40.0f * 40.0f;

    if (full) {
        pb->valid = 0; /* this capture reflects the mood's static sky cube */
        pb->next_pos = target;
        int back = 1 - pb->front;
        for (int f = 0; f < 6; ++f) probe_render_face(s, back, f, target);
        probe_finish_cube(s);
        pb->valid = 1;
        pb->mood = s->mood;
        return;
    }
    if (tick & 1u) return;
    for (int k = 0; k < s->cfg.probe_faces_per_frame; ++k) {
        if (pb->next_face == 0) pb->next_pos = target;
        probe_render_face(s, 1 - pb->front, pb->next_face, pb->next_pos);
        if (++pb->next_face >= 6) probe_finish_cube(s);
    }
}

/* ------------------------------------------------------------------ */
/* Cars                                                                */
/* ------------------------------------------------------------------ */

static int car_visible(const CityScene *s, vec3 pos, float max_dist, float radius) {
    vec3 d = v3_sub(pos, s->pc.cam);
    if (v3_dot(d, d) > max_dist * max_dist) return 0;
    return frustum_test_aabb(&s->pc.fr,
                             v3(pos.x - radius, pos.y - 0.3f, pos.z - radius),
                             v3(pos.x + radius, pos.y + 1.8f, pos.z + radius));
}

/*
 * The 4 street lamps nearest to a car light its body (CAR_VS); lit = 0 (far
 * cars) or lamps off leave the first slot empty, which skips the lamp loop.
 */
static void set_car_lamps(const CityScene *s, const Prog *p, vec3 pos, int lit) {
    if (p->uLampPos < 0) return;
    float lp[16];
    int idx[4] = { -1, -1, -1, -1 };
    float best[4] = { 1e30f, 1e30f, 1e30f, 1e30f };
    const MoodDef *md = &k_moods[s->mood];
    if (lit && v3_luma(md->lamp_col) > 0.0f) {
        for (int i = 0; i < s->n_street_lamps; ++i) {
            float dx = s->street_lamps[i].x - pos.x;
            float dz = s->street_lamps[i].z - pos.z;
            float d2 = dx * dx + dz * dz;
            if (d2 >= best[3]) continue;
            int k = 3;
            while (k > 0 && best[k - 1] > d2) {
                best[k] = best[k - 1];
                idx[k] = idx[k - 1];
                --k;
            }
            best[k] = d2;
            idx[k] = i;
        }
    }
    for (int k = 0; k < 4; ++k) {
        if (idx[k] >= 0) {
            vec3 l = s->street_lamps[idx[k]];
            lp[k * 4 + 0] = l.x;
            lp[k * 4 + 1] = l.y;
            lp[k * 4 + 2] = l.z;
            lp[k * 4 + 3] = 1.0f;
        } else {
            lp[k * 4 + 0] = 0.0f;
            lp[k * 4 + 1] = -100.0f;
            lp[k * 4 + 2] = 0.0f;
            lp[k * 4 + 3] = 0.0f;
        }
    }
    glUniform4fv(p->uLampPos, 4, lp);
}

/*
 * Car detail by distance (vertex work is a large share on Mali-400): full
 * body up close, the body without small parts beyond 15 m, no wheels beyond
 * 45 m, no street-lamp lighting beyond 80 m.
 */
#define CAR_LOD_FULL   15.0f
#define CAR_LOD_WHEELS 45.0f
#define CAR_LOD_LAMPS  80.0f

static void draw_cars(CityScene *s) {
    const CarMesh *cm = &s->car_mesh;
    Prog *p = use_prog(s, PR_CAR);
    set_car_lamps(s, p, s->player_pos, 1);
    if (p->uCarVis >= 0) glUniform1f(p->uCarVis, car_sun_vis(s, s->player_pos, s->player_yaw));
    car_mesh_draw_lit(cm, p->id, &s->loc_car_lit, &s->pc.vp,
                      s->player_pos, s->player_yaw, s->player_roll, s->player_pitch,
                      s->player_steer, s->player_wheel_spin,
                      v3(0.62f, 0.05f, 0.07f), 1.0f, 1, 0); /* deep metallic red */
    stat_dyn(s, cm->body_verts + 4 * cm->wheel_verts);
    for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
        const TrafficCar *tc = &s->traffic[i];
        if (!car_visible(s, tc->pos, 170.0f, 2.6f)) continue;
        vec3 d = v3_sub(tc->pos, s->pc.cam);
        float d2 = v3_dot(d, d);
        int lod = d2 > CAR_LOD_FULL * CAR_LOD_FULL;
        int wheels = d2 < CAR_LOD_WHEELS * CAR_LOD_WHEELS;
        set_car_lamps(s, p, tc->pos, d2 < CAR_LOD_LAMPS * CAR_LOD_LAMPS);
        if (p->uCarVis >= 0) glUniform1f(p->uCarVis, car_sun_vis(s, tc->pos, tc->yaw));
        car_mesh_draw_lit(cm, p->id, &s->loc_car_lit, &s->pc.vp,
                          tc->pos, tc->yaw, 0.0f, 0.0f, 0.0f, tc->wheel_spin,
                          tc->body_tint, 1.0f, wheels, lod);
        stat_dyn(s, (lod ? cm->body_lo_verts : cm->body_verts) + (wheels ? 4 * cm->wheel_verts : 0));
    }
}

/* the low body: the small parts hardly change the silhouette */
static void draw_planar_shadow(CityScene *s, const Prog *p, vec3 pos, float yaw, float roll, float pitch) {
    mat4 m = car_model_matrix(pos, yaw, roll, pitch, 1.0f);
    if (p->uModel >= 0) glUniformMatrix4fv(p->uModel, 1, GL_FALSE, m.m);
    glDrawArrays(GL_TRIANGLES, 0, s->car_mesh.body_lo_verts);
    stat_dyn(s, s->car_mesh.body_lo_verts);
}

/* Sun-projected planar shadows (stencil: one blend per pixel) + contact shadows */
static void draw_car_shadows(CityScene *s) {
    const MoodDef *md = &k_moods[s->mood];
    const vec3 sd = s->moods[s->mood].sun_dir;

    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    if (md->car_shadow > 0.0f && sd.y > 0.03f) {
        Prog *p = use_prog(s, PR_PSHADOW);
        if (p->uAlpha >= 0) glUniform1f(p->uAlpha, md->car_shadow);
        if (s->post.has_stencil) {
            glEnable(GL_STENCIL_TEST);
            glStencilMask(0xFF);
            glStencilFunc(GL_EQUAL, 0, 0xFF);
            glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
        }
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-1.0f, -2.0f);
        bind_pos_only(s->car_mesh.body_lo_vbo);
        draw_planar_shadow(s, p, s->player_pos, s->player_yaw, s->player_roll, s->player_pitch);
        for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
            const TrafficCar *tc = &s->traffic[i];
            if (!car_visible(s, tc->pos, 110.0f, 9.0f)) continue;
            draw_planar_shadow(s, p, tc->pos, tc->yaw, 0.0f, 0.0f);
        }
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDisable(GL_STENCIL_TEST);
    }

    if (md->contact_shadow > 0.0f) {
        use_prog(s, PR_GLOW);
        bind_tex(0, s->textures.id[TEX_GLOW]);
        car_mesh_draw_shadow(&s->car_mesh, s->pr[PR_GLOW].id, &s->loc_car_glow, &s->pc.vp,
                             s->player_pos, s->player_yaw, 1.0f, md->contact_shadow);
        for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
            const TrafficCar *tc = &s->traffic[i];
            if (!car_visible(s, tc->pos, 100.0f, 3.0f)) continue;
            car_mesh_draw_shadow(&s->car_mesh, s->pr[PR_GLOW].id, &s->loc_car_glow, &s->pc.vp,
                                 tc->pos, tc->yaw, 1.0f, md->contact_shadow);
        }
    }

    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

static void draw_car_lights(CityScene *s) {
    const MoodDef *md = &k_moods[s->mood];
    const float et = wrapf(s->time_sec, 0.5f * (float)M_PI);
    const float mixv = 0.5f + 0.5f * sinf(wrapf(s->time_sec, 2.0f * (float)M_PI / 1.4f) * 1.4f);
    const vec3 player_glow = v3_lerp(v3(0.18f, 0.88f, 1.00f), v3(1.00f, 0.28f, 0.68f), mixv);

    Prog *pe = use_prog(s, PR_EMISSIVE);
    if (pe->uEmis >= 0)     glUniform1f(pe->uEmis, md->car_light_emis);
    if (pe->uEmisMask >= 0) glUniform1f(pe->uEmisMask, s->pc.probe ? 0.0f : md->car_light_mask);
    if (pe->uDesat >= 0)    glUniform1f(pe->uDesat, 0.0f);
    use_prog(s, PR_GLOW);
    bind_tex(0, s->textures.id[TEX_GLOW]);

    /* the player's own headlight pool is lit in ROAD_FS (uHeadCol) */
    car_mesh_draw_glow(&s->car_mesh, s->pr[PR_EMISSIVE].id, s->pr[PR_GLOW].id, &s->loc_car_glow, &s->pc.vp,
                       s->player_pos, s->player_yaw, s->player_roll, s->player_pitch,
                       s->player_braking, player_glow, md->under_alpha,
                       md->car_halo, 0.0f, et, 1.0f);
    for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
        const TrafficCar *tc = &s->traffic[i];
        if (!car_visible(s, tc->pos, 150.0f, 16.0f)) continue;
        car_mesh_draw_glow(&s->car_mesh, s->pr[PR_EMISSIVE].id, s->pr[PR_GLOW].id, &s->loc_car_glow, &s->pc.vp,
                           tc->pos, tc->yaw, 0.0f, 0.0f, 0, tc->underglow_col, md->under_alpha * 0.85f,
                           md->car_halo, md->cone_alpha, et, 1.0f);
    }
}

/* ------------------------------------------------------------------ */
/* World passes                                                        */
/* ------------------------------------------------------------------ */

static void draw_fronds(CityScene *s, GLboolean alpha_write) {
    int a2c = s->cfg.a2c && !s->pc.probe && target_samples(s) > 0;
    use_prog(s, PR_FROND);
    bind_tex(0, s->textures.id[TEX_PALM_FROND]);
    glDisable(GL_CULL_FACE);
    /* coverage alpha must not end up in the bloom mask */
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_FALSE);
    if (a2c) glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
    draw_batch(s, BK_FRONDS);
    if (a2c) glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, alpha_write);
    glEnable(GL_CULL_FACE);
}

static void draw_sky(CityScene *s) {
    const MoodRuntime *mr = &s->moods[s->mood];
    const MoodDef *md = &k_moods[s->mood];
    if (!mr->sky_vbo) return;
    /* no sun glow and no cloud glow (overcast night): the cheaper variant */
    Prog *p = use_prog(s, (md->sun_glow_k > 0.0f || md->cloud_glow > 0.0f) ? PR_SKY : PR_SKY_NOSUN);
    mat4 mvp = m4_mul(s->pc.vp, m4_translate(s->pc.cam.x, s->pc.cam.y, s->pc.cam.z));
    if (p->uMVP >= 0) glUniformMatrix4fv(p->uMVP, 1, GL_FALSE, mvp.m);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    bind_world_vbo(mr->sky_vbo);
    glDrawArrays(GL_TRIANGLES, 0, mr->sky_verts);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
}

/* Probe faces: the sky is at infinity, so copy it from the sky cube */
static void draw_sky_probe(CityScene *s) {
    const Probe *pb = &s->probe;
    if (!s->skybox_vbo || !pb->sky || pb->sky_mood != s->mood) {
        draw_sky(s);
        return;
    }
    Prog *p = use_prog(s, PR_SKYBOX);
    mat4 mvp = m4_mul(s->pc.vp, m4_translate(s->pc.cam.x, s->pc.cam.y, s->pc.cam.z));
    if (p->uMVP >= 0) glUniformMatrix4fv(p->uMVP, 1, GL_FALSE, mvp.m);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    bind_env(pb->sky);
    bind_pos_only(s->skybox_vbo);
    glDrawArrays(GL_TRIANGLES, 0, 36);
    bind_env(env_cube(s));
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
}

static GLuint build_skybox_vbo(void) {
    static const int quads[6][4] = {
        { 1, 3, 7, 5 }, { 0, 4, 6, 2 }, { 2, 6, 7, 3 },
        { 0, 1, 5, 4 }, { 4, 5, 7, 6 }, { 0, 2, 3, 1 }
    };
    Vertex v[36];
    memset(v, 0, sizeof(v));
    int n = 0;
    for (int f = 0; f < 6; ++f) {
        static const int tri[6] = { 0, 1, 2, 0, 2, 3 };
        for (int k = 0; k < 6; ++k) {
            int c = quads[f][tri[k]];
            v[n].px = (c & 1) ? 1.0f : -1.0f;
            v[n].py = (c & 2) ? 1.0f : -1.0f;
            v[n].pz = (c & 4) ? 1.0f : -1.0f;
            ++n;
        }
    }
    GLuint vbo = 0;
    glGenBuffers(1, &vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)sizeof(v), v, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    return vbo;
}

static void draw_sun_sprite(CityScene *s) {
    const MoodDef *md = &k_moods[s->mood];
    const vec3 sd = s->moods[s->mood].sun_dir;
    if (md->sun_size <= 0.0f || sd.y < -0.02f || !s->sun_vbo) return;
    float alpha = s->sun_cloud;
    if (alpha <= 0.01f) return;

    vec3 c = v3_add(s->pc.cam, v3_scale(sd, SUN_DIST));
    vec3 up_ref = fabsf(sd.y) > 0.95f ? v3(1.0f, 0.0f, 0.0f) : v3(0.0f, 1.0f, 0.0f);
    vec3 right = v3_norm(v3_cross(up_ref, sd));
    vec3 up = v3_cross(sd, right);
    /* disc radius is 0.22 of the sprite; apparent radius 0.45 deg (a bit larger than real) */
    float R = SUN_DIST * tanf(0.45f * (float)M_PI / 180.0f) / 0.22f * md->sun_size;
    mat4 m = m4_identity();
    m.m[0] = right.x * R; m.m[1] = right.y * R; m.m[2]  = right.z * R;
    m.m[4] = up.x * R;    m.m[5] = up.y * R;    m.m[6]  = up.z * R;
    m.m[8] = sd.x;        m.m[9] = sd.y;        m.m[10] = sd.z;
    m.m[12] = c.x;        m.m[13] = c.y;        m.m[14] = c.z;
    mat4 mvp = m4_mul(s->pc.vp, m);

    Prog *p = use_prog(s, PR_GLOW);
    bind_tex(0, s->textures.id[TEX_SUN]);
    if (p->uMVP >= 0)        glUniformMatrix4fv(p->uMVP, 1, GL_FALSE, mvp.m);
    if (p->uObjOffset >= 0)  glUniform3f(p->uObjOffset, c.x, c.y, c.z);
    if (p->uFogDensity >= 0) glUniform1f(p->uFogDensity, 0.0f);
    if (p->uTintColor >= 0)  glUniform3f(p->uTintColor, md->sun_sprite.x, md->sun_sprite.y, md->sun_sprite.z);
    if (p->uTintAmount >= 0) glUniform1f(p->uTintAmount, 1.0f);
    if (p->uAlpha >= 0)      glUniform1f(p->uAlpha, alpha);

    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ONE, GL_ONE); /* also feeds the bloom mask */
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    bind_world_vbo(s->sun_vbo);
    glDrawArrays(GL_TRIANGLES, 0, s->sun_verts);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    /* restore the shared fog value for later GLOW draws of this pass */
    if (p->uFogDensity >= 0) glUniform1f(p->uFogDensity, md->fog_density * 1.5f);
}

static void draw_halos(CityScene *s) {
    const MoodDef *md = &k_moods[s->mood];
    if (md->halo_alpha <= 0.001f) return;
    Prog *p = use_prog(s, PR_HALO);
    bind_tex(0, s->textures.id[TEX_GLOW]);
    if (p->uMVP >= 0)   glUniformMatrix4fv(p->uMVP, 1, GL_FALSE, s->pc.vp.m);
    if (p->uAlpha >= 0) glUniform1f(p->uAlpha, md->halo_alpha);
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ZERO, GL_ONE);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    draw_batch(s, BK_GLOW);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

/*
 * Wet-road reflections of the street lamps (the probe cube is too coarse for
 * these small, bright sources, and it holds no sprites). Along the ground
 * line from the camera foot to a lamp foot (distance D), a point at distance
 * s sees the camera at elevation phi = atan(hc / s) and the lamp at
 * psi = atan(hL / (D - s)); it reflects the lamp where psi - phi lies within
 * the lobe of wet asphalt. psi - phi grows with s, so the streak is the
 * interval between the two roots, around the mirror point (psi = phi). A
 * microfacet lobe is round in half-vector space; mapped to reflected
 * directions it keeps its width in elevation but shrinks by cos(incidence)
 * sideways, which is why the streaks of grazing reflections are long and
 * thin. Each is drawn as two soft quads that meet at the mirror point, the
 * brightest spot. Sidewalks lie above the streak and hide it there.
 */
#define MAX_STREAKS 32
#define STREAK_LOBE 0.20f /* elevation half width of the wet-asphalt lobe (radians) */

static float streak_delta(float s, float D, float hc, float hL) {
    return atanf(hL / (D - s)) - atanf(hc / s);
}

static float streak_root(float lo, float hi, float D, float hc, float hL, float target) {
    for (int it = 0; it < 20; ++it) {
        float mid = 0.5f * (lo + hi);
        if (streak_delta(mid, D, hc, hL) < target) lo = mid; else hi = mid;
    }
    return 0.5f * (lo + hi);
}

static void push_ground_quad(Vertex *v, vec3 a, vec3 b, vec3 c, vec3 d,
                             float v0, float v1, vec4 col) {
    const vec3 p[6] = { a, b, c, a, c, d };
    const float uv[6][2] = { { 0, v0 }, { 1, v0 }, { 1, v1 }, { 0, v0 }, { 1, v1 }, { 0, v1 } };
    for (int k = 0; k < 6; ++k) {
        v[k].px = p[k].x; v[k].py = p[k].y; v[k].pz = p[k].z;
        v[k].nx = 0.0f; v[k].ny = 1.0f; v[k].nz = 0.0f;
        v[k].u = uv[k][0]; v[k].v = uv[k][1];
        v[k].r = col.x; v[k].g = col.y; v[k].b = col.z; v[k].a = col.w;
    }
}

static void draw_lamp_reflections(CityScene *s) {
    const MoodDef *md = &k_moods[s->mood];
    if (md->wet_bias <= 0.0f || v3_luma(md->lamp_col) <= 0.0f || !s->streak_vbo) return;
    const vec3 C = s->pc.cam;
    const float hc = C.y;
    if (hc < 0.3f) return;
    float fx = s->cam_target.x - C.x, fz = s->cam_target.z - C.z;
    float fl = sqrtf(fx * fx + fz * fz);
    if (fl < 1e-3f) return;
    fx /= fl;
    fz /= fl;

    Vertex v[MAX_STREAKS * 12];
    int nv = 0;
    for (int i = 0; i < s->n_street_lamps && nv < MAX_STREAKS * 12; ++i) {
        const vec3 L = s->street_lamps[i];
        float dx = L.x - C.x, dz = L.z - C.z;
        float D = sqrtf(dx * dx + dz * dz);
        if (D < 3.0f || D > 150.0f) continue;
        float ux = dx / D, uz = dz / D;
        if (ux * fx + uz * fz < 0.3f) continue; /* streak behind or beside the camera */
        const float hL = L.y, eps = 0.05f;
        float sm = D * hc / (hc + hL);
        float s0 = streak_delta(eps, D, hc, hL) > -STREAK_LOBE
                 ? eps : streak_root(eps, sm, D, hc, hL, -STREAK_LOBE);
        float s1 = streak_delta(D - eps, D, hc, hL) < STREAK_LOBE
                 ? D - eps : streak_root(sm, D - eps, D, hc, hL, STREAK_LOBE);
        s0 = fmaxf(s0, 0.8f);
        if (sm < s0 + 0.05f || s1 < sm + 0.05f) continue;
        /* cos(incidence) at the mirror point: Fresnel and the lateral lobe */
        float ci = hc / sqrtf(hc * hc + sm * sm);
        float f1 = 1.0f - ci, f2 = f1 * f1;
        float fres = 0.02f + 0.98f * f2 * f2 * f1;
        /* sideways, an angle a spans a * s (D - s) / D metres of ground */
        float hw = clampf(STREAK_LOBE * ci * sm * (D - sm) / D, 0.12f, 1.0f);
        const vec4 col = { 1.0f, 0.72f, 0.36f, clampf(fres * 2.0f, 0.0f, 0.85f) };

        /* 3 cm above the asphalt (y 0.03), below the sidewalks (0.14) */
        const float nx = -uz * hw, nz = ux * hw, y = 0.06f;
        const float ss[3] = { s0, sm, s1 };
        vec3 l[3], r[3];
        for (int k = 0; k < 3; ++k) {
            float px = C.x + ux * ss[k], pz = C.z + uz * ss[k];
            l[k] = v3(px - nx, y, pz - nz);
            r[k] = v3(px + nx, y, pz + nz);
        }
        /* the glow texture peaks at v = 0.5: put that on the mirror point */
        push_ground_quad(&v[nv], l[0], r[0], r[1], l[1], 0.0f, 0.5f, col);
        push_ground_quad(&v[nv + 6], l[1], r[1], r[2], l[2], 0.5f, 1.0f, col);
        nv += 12;
    }
    if (nv == 0) return;

    glBindBuffer(GL_ARRAY_BUFFER, s->streak_vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)nv * sizeof(Vertex)), v, GL_STREAM_DRAW);
    Prog *p = use_prog(s, PR_GLOW);
    bind_tex(0, s->textures.id[TEX_GLOW]);
    if (p->uMVP >= 0)        glUniformMatrix4fv(p->uMVP, 1, GL_FALSE, s->pc.vp.m);
    if (p->uObjOffset >= 0)  glUniform3f(p->uObjOffset, 0.0f, 0.0f, 0.0f);
    if (p->uTintAmount >= 0) glUniform1f(p->uTintAmount, 0.0f);
    if (p->uAlpha >= 0)      glUniform1f(p->uAlpha, 1.0f);
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ONE, GL_ONE); /* bright: feeds the bloom */
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    bind_world_vbo(s->streak_vbo);
    glDrawArrays(GL_TRIANGLES, 0, nv);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

static void draw_rain(CityScene *s) {
    use_prog(s, PR_RAIN);
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_ONE, GL_ONE, GL_ZERO, GL_ONE);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    bind_world_vbo(s->rain_vbo);
    glDrawArrays(GL_TRIANGLES, 0, s->rain_verts);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

/*
 * One pass of the world. Probe faces get the static world only (no cars,
 * decals, props, sprites); the main view adds cars, shadows and effects.
 * Opaque surfaces go roughly front to back for early-Z, the sky last.
 */
/* OCEAN_SKIP=road,sky,... leaves parts of the main view out (profiling only) */
enum {
    PS_CARS = 1 << 0, PS_ROAD = 1 << 1, PS_FACADE = 1 << 2, PS_GROUND = 1 << 3,
    PS_PROP = 1 << 4, PS_WATER = 1 << 5, PS_NEON = 1 << 6, PS_FROND = 1 << 7,
    PS_SKY = 1 << 8, PS_SHADOW = 1 << 9, PS_HALO = 1 << 10, PS_LIGHTS = 1 << 11,
    PS_RAIN = 1 << 12, PS_SUN = 1 << 13, PS_STREAK = 1 << 14,
    PS_FRAG = 1 << 15, /* 1x1 scissor: geometry cost only */
    PS_COMP = 1 << 16  /* composite pass with a 1x1 scissor */
};

static unsigned parse_skip(const char *str) {
    static const struct { const char *name; unsigned bit; } k[] = {
        { "cars", PS_CARS }, { "road", PS_ROAD }, { "facade", PS_FACADE },
        { "ground", PS_GROUND }, { "prop", PS_PROP }, { "water", PS_WATER },
        { "neon", PS_NEON }, { "frond", PS_FROND }, { "sky", PS_SKY },
        { "shadow", PS_SHADOW }, { "halo", PS_HALO }, { "lights", PS_LIGHTS },
        { "rain", PS_RAIN }, { "sun", PS_SUN }, { "streak", PS_STREAK },
        { "frag", PS_FRAG }, { "comp", PS_COMP }
    };
    unsigned m = 0;
    if (!str) return 0;
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); ++i) {
        const char *f = strstr(str, k[i].name);
        if (f) m |= k[i].bit;
    }
    return m;
}

static void render_scene(CityScene *s) {
    const MoodDef *md = &k_moods[s->mood];
    const TextureSet *tx = &s->textures;
    const int probe = s->pc.probe;
    const GLboolean alpha_write = (probe || s->post.active) ? GL_TRUE : GL_FALSE;
    const unsigned skip = probe ? 0u : s->prof_skip;
    Prog *p;

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glDisable(GL_BLEND);
    glDisable(GL_STENCIL_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, alpha_write);
    if (skip & PS_FRAG) {
        glEnable(GL_SCISSOR_TEST);
        glScissor(0, 0, 1, 1);
    }

    if (!probe && !(skip & PS_CARS)) draw_cars(s);

    if (!(skip & PS_ROAD)) {
        ProgId rpid = md->wet_bias > 0.0f ? PR_ROAD_WET
                    : ((!probe && v3_luma(md->head_col) > 0.0f) ? PR_ROAD : PR_ROAD_NOLIGHT);
        use_prog(s, rpid);
        bind_tex(0, tx->id[TEX_ROAD]);
        bind_tex(1, tx->id[TEX_ROAD_NORM]);
        if (rpid != PR_ROAD_NOLIGHT) bind_tex(5, s->carlight_tex);
        draw_batch(s, BK_ROAD);
    }

    if (!(skip & PS_FACADE)) {
        use_prog(s, md->glint > 0.0f ? PR_FACADE : PR_FACADE_NOGLINT);
        bind_tex(0, tx->id[TEX_HOTEL_A]);
        draw_batch(s, BK_FACADE_HA);
        bind_tex(0, tx->id[TEX_HOTEL_B]);
        draw_batch(s, BK_FACADE_HB);
        /* distant towers reflect the sky rather than the street probe */
        bind_env(sky_env(s));
        bind_tex(0, tx->id[TEX_SKYSCRAPER_A]);
        draw_batch(s, BK_FACADE_SA);
        bind_tex(0, tx->id[TEX_SKYSCRAPER_B]);
        draw_batch(s, BK_FACADE_SB);
        bind_env(env_cube(s));
    }

    if (!(skip & PS_GROUND)) {
        use_prog(s, PR_GROUND);
        bind_tex(0, tx->id[TEX_SIDEWALK]);
        draw_batch(s, BK_SIDEWALK);
        bind_tex(0, tx->id[TEX_SAND]);
        draw_batch(s, BK_SAND);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.0f, 2.0f);        /* city paving lies under the roads */
        bind_tex(0, tx->id[TEX_PLAZA]);
        draw_batch(s, BK_PLAZA);
        glPolygonOffset(-1.0f, -2.0f);      /* zebra stripes on top of the asphalt */
        bind_tex(0, tx->id[TEX_WHITE]);
        draw_batch(s, BK_MARKINGS);
        glDisable(GL_POLYGON_OFFSET_FILL);
    }

    if (!(skip & PS_PROP)) {
        use_prog(s, PR_PROP);
        bind_tex(0, tx->id[TEX_ROOF]);
        draw_batch(s, BK_ROOF);
        bind_tex(0, tx->id[TEX_WHITE]);
        draw_batch(s, BK_PROPS);
        if (!probe || s->cfg.quality > 0) {
            bind_tex(0, tx->id[TEX_PALM_BARK]);
            draw_batch(s, BK_TRUNKS);
        }
    }

    /*
     * The open ocean reflects the sky cube: the probe sits on the boulevard
     * and would mirror the palms next to it far out on the water.
     */
    if (!(skip & PS_WATER)) {
        bind_tex(1, tx->id[TEX_WATER_NORM]);
        bind_env(sky_env(s));
        use_prog(s, PR_WATER_SHORE);
        draw_batch(s, BK_WATER_SHORE);
        use_prog(s, PR_WATER);
        draw_batch(s, BK_WATER);
        bind_env(env_cube(s));
    }

    if (!(skip & PS_NEON)) {
        p = use_prog(s, PR_EMISSIVE);
        if (p->uMVP >= 0)        glUniformMatrix4fv(p->uMVP, 1, GL_FALSE, s->pc.vp.m);
        if (p->uObjOffset >= 0)  glUniform3f(p->uObjOffset, 0.0f, 0.0f, 0.0f);
        if (p->uTintColor >= 0)  glUniform3f(p->uTintColor, 1.0f, 1.0f, 1.0f);
        if (p->uTintAmount >= 0) glUniform1f(p->uTintAmount, 0.0f);
        if (p->uDesat >= 0)      glUniform1f(p->uDesat, md->neon_desat);
        if (p->uEmisMask >= 0)   glUniform1f(p->uEmisMask, probe ? 0.0f : md->neon_mask);
        if (p->uEmis >= 0)       glUniform1f(p->uEmis, md->neon_emis);
        draw_batch(s, BK_NEON);
        float pulse = 1.0f + 0.48f * sinf(wrapf(s->time_sec, 0.5f * (float)M_PI) * 4.0f);
        if (p->uEmis >= 0)       glUniform1f(p->uEmis, md->neon_emis * pulse);
        draw_batch(s, BK_NEON_PULSE);
    }

    if ((!probe || s->cfg.quality > 0) && !(skip & PS_FROND)) draw_fronds(s, alpha_write);

    if (!(skip & PS_SKY)) {
        if (probe) draw_sky_probe(s);
        else draw_sky(s);
    }

    if (!probe) {
        if (!(skip & PS_SUN)) draw_sun_sprite(s);
        if (!(skip & PS_SHADOW)) draw_car_shadows(s);
        if (!(skip & PS_STREAK)) draw_lamp_reflections(s);
        if (!(skip & PS_HALO)) draw_halos(s);
        if (!(skip & PS_LIGHTS)) draw_car_lights(s);
        if (md->rain && s->rain_vbo && !(skip & PS_RAIN)) draw_rain(s);
    }
    if (skip & PS_FRAG) glDisable(GL_SCISSOR_TEST);

    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

static void fill_post_params(const CityScene *s, PostParams *pp) {
    const MoodDef *md = &k_moods[s->mood];
    memset(pp, 0, sizeof(*pp));
    pp->sun_uv = s->sun_uv;
    pp->sun_on = s->sun_vis;
    pp->ray_col = md->ray_col;
    pp->ray_strength = md->ray_strength;
    pp->ray_decay = md->ray_decay;
    pp->bloom_k1 = md->bloom_k1;
    pp->bloom_k2 = md->bloom_k2;
    pp->bloom_strength = md->bloom_strength;
    pp->sat = md->sat;
    pp->contrast = md->contrast;
    pp->vignette = md->vignette;
    pp->lift = md->lift;
    pp->gain = md->gain;
    pp->flare_strength = md->flare;
    pp->fade = 1.0f;
    if (s->mode == MODE_AUTOPILOT && s->time_sec > 0.5f) {
        if (s->autopilot_t < 0.15f) pp->fade = s->autopilot_t / 0.15f;
        else if (s->autopilot_t > 31.85f) pp->fade = (32.0f - s->autopilot_t) / 0.15f;
    }
}

/* ------------------------------------------------------------------ */
/* Simulation (traffic, autopilot, driving, cameras)                   */
/* ------------------------------------------------------------------ */

static void init_traffic(CityScene *s) {
    static const float lane_x[NUM_TRAFFIC_CARS] = {
        6.3f, 6.3f, 6.3f,
        -2.5f, -6.3f,
        -62.0f, -59.1f,
        -66.0f
    };
    static const int dir_z[NUM_TRAFFIC_CARS] = {
        -1, -1, -1,
         1,  1,
        -1, -1,
         1
    };
    static const float init_z[NUM_TRAFFIC_CARS] = {
        40.0f, -65.0f, -185.0f,
        -130.0f, 55.0f,
        90.0f, -110.0f,
        -40.0f
    };
    static const float speeds[NUM_TRAFFIC_CARS] = {
        6.5f, 6.5f, 6.5f,
        15.0f, 16.5f,
        16.0f, 18.0f,
        15.5f
    };
    /* metallic paint palette */
    static const float tints[NUM_TRAFFIC_CARS][3] = {
        { 0.92f, 0.92f, 0.94f }, /* pearl white */
        { 0.76f, 0.80f, 0.85f }, /* titanium silver */
        { 0.12f, 0.24f, 0.48f }, /* midnight sapphire */
        { 0.90f, 0.68f, 0.18f }, /* gold */
        { 0.14f, 0.54f, 0.56f }, /* ocean teal */
        { 0.16f, 0.17f, 0.20f }, /* obsidian */
        { 0.88f, 0.34f, 0.16f }, /* sunset copper */
        { 0.16f, 0.38f, 0.26f }  /* racing green */
    };
    static const float glows[NUM_TRAFFIC_CARS][3] = {
        { 1.00f, 0.22f, 0.24f },
        { 0.35f, 0.82f, 1.00f },
        { 0.28f, 0.65f, 1.00f },
        { 1.00f, 0.75f, 0.24f },
        { 0.24f, 0.92f, 0.96f },
        { 1.00f, 0.28f, 0.68f },
        { 1.00f, 0.50f, 0.22f },
        { 0.30f, 0.92f, 0.58f }
    };

    for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
        TrafficCar *tc = &s->traffic[i];
        tc->lane_x = lane_x[i];
        tc->dir_z = dir_z[i];
        tc->pos = v3(lane_x[i], 0.0f, init_z[i]);
        tc->yaw = (dir_z[i] < 0) ? 0.0f : (float)M_PI;
        tc->speed = speeds[i];
        tc->wheel_spin = 0.0f;
        tc->body_tint = v3(tints[i][0], tints[i][1], tints[i][2]);
        tc->underglow_col = v3(glows[i][0], glows[i][1], glows[i][2]);
    }
}

static void update_autopilot_pose(CityScene *s) {
    float t = fmodf(s->autopilot_t, 32.0f);
    if (t < 0.0f) t += 32.0f;
    s->autopilot_t = t;

    float weave_phase = t * 0.45f;
    float car_x = 2.5f + 0.30f * sinf(weave_phase);
    float car_z = 112.0f - t * 9.0f;
    float dx_dt = 0.30f * 0.45f * cosf(weave_phase);
    float dz_dt = -9.0f;

    s->player_pos = v3(car_x, 0.0f, car_z);
    s->player_yaw = atan2f(-dx_dt, -dz_dt);
    s->player_speed = 9.0f;
    s->player_steer = clampf(-dx_dt * 0.35f, -0.25f, 0.25f);
    s->player_roll = -s->player_steer * 0.04f;
    s->player_pitch = -0.008f;
    s->player_wheel_spin = -t * (9.0f / 0.34f);
    s->player_braking = 0;

    if (t < 9.0f) {
        float u = smoothstepf(0.0f, 9.0f, t);
        s->cam_pos = v3(car_x + lerpf(3.0f, 1.8f, u),
                        lerpf(2.05f, 1.65f, u),
                        car_z + lerpf(7.4f, 6.0f, u));
        s->cam_target = v3(car_x - lerpf(1.0f, 1.5f, u), 1.85f, car_z - 28.0f);
    } else if (t < 17.0f) {
        float u = smoothstepf(9.0f, 17.0f, t);
        s->cam_pos = v3(car_x - lerpf(3.4f, 4.4f, u),
                        lerpf(1.55f, 1.75f, u),
                        car_z - lerpf(6.8f, 5.8f, u));
        s->cam_target = v3(car_x - lerpf(1.5f, 2.2f, u), 1.75f, car_z + 15.0f);
    } else if (t < 25.0f) {
        float u = smoothstepf(17.0f, 25.0f, t);
        s->cam_pos = v3(lerpf(2.0f, 16.0f, u),
                        lerpf(36.0f, 28.0f, u),
                        car_z + lerpf(28.0f, 18.0f, u));
        s->cam_target = v3(lerpf(-10.0f, 4.0f, u), 7.0f, car_z - 48.0f);
    } else {
        float u = smoothstepf(25.0f, 32.0f, t);
        s->cam_pos = v3(car_x + lerpf(2.8f, 0.9f, u),
                        lerpf(2.25f, 1.60f, u),
                        car_z + lerpf(8.5f, 6.0f, u));
        s->cam_target = v3(car_x - 0.8f, 1.65f, car_z - 26.0f);
    }
}

static void resolve_car_collisions(CityScene *s) {
    const float car_r = 1.65f;
    for (int i = 0; i < s->num_buildings; ++i) {
        const BuildingBox *b = &s->buildings[i];
        float cx = clampf(s->player_pos.x, b->min_x, b->max_x);
        float cz = clampf(s->player_pos.z, b->min_z, b->max_z);
        float dx = s->player_pos.x - cx;
        float dz = s->player_pos.z - cz;
        float d2 = dx * dx + dz * dz;
        if (d2 < car_r * car_r) {
            if (d2 > 1e-6f) {
                float d = sqrtf(d2);
                float push = car_r - d;
                s->player_pos.x += (dx / d) * push;
                s->player_pos.z += (dz / d) * push;
            } else {
                float dl = fabsf(s->player_pos.x - b->min_x);
                float dr = fabsf(b->max_x - s->player_pos.x);
                float db = fabsf(s->player_pos.z - b->min_z);
                float dt = fabsf(b->max_z - s->player_pos.z);
                if (dl <= dr && dl <= db && dl <= dt) s->player_pos.x = b->min_x - car_r;
                else if (dr <= db && dr <= dt)       s->player_pos.x = b->max_x + car_r;
                else if (db <= dt)                   s->player_pos.z = b->min_z - car_r;
                else                                 s->player_pos.z = b->max_z + car_r;
            }
            s->player_speed *= 0.55f;
        }
    }

    if (s->player_pos.x > 26.0f)   { s->player_pos.x = 26.0f;   s->player_speed *= 0.7f; }
    if (s->player_pos.x < -210.0f) { s->player_pos.x = -210.0f; s->player_speed *= 0.7f; }
    if (s->player_pos.z > 270.0f)  { s->player_pos.z = 270.0f;  s->player_speed *= 0.7f; }
    if (s->player_pos.z < -270.0f) { s->player_pos.z = -270.0f; s->player_speed *= 0.7f; }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

int city_scene_init(CityScene *s, int width, int height, int initial_mood, const RenderConfig *cfg) {
    if (!s) return -1;
    memset(s, 0, sizeof(*s));
    if (cfg) s->cfg = *cfg;
    else render_config_preset(&s->cfg, 1);

    s->width = width > 0 ? width : 1920;
    s->height = height > 0 ? height : 1080;
    s->aspect = (float)s->width / (float)s->height;
    s->mood = (initial_mood >= 0 && initial_mood < NUM_MOODS) ? initial_mood : 0;
    s->mode = MODE_AUTOPILOT;
    s->drive_cam = CAM_CHASE;
    s->sun_cloud = 1.0f;

    GLint win_samples = 0;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glGetIntegerv(GL_SAMPLES, &win_samples);
    s->window_samples = win_samples;

    double t0 = now_sec();
    if (build_programs(s) != 0) {
        fprintf(stderr, "[scene] shader program build failed\n");
        city_scene_cleanup(s);
        return -1;
    }
    car_lit_locs_init(&s->loc_car_lit, s->pr[PR_CAR].id);
    car_glow_locs_init(&s->loc_car_glow, s->pr[PR_EMISSIVE].id, s->pr[PR_GLOW].id);

    textures_init(&s->textures);
    car_mesh_init(&s->car_mesh);

    SceneGeo geo;
    if (scene_geo_build(s, &geo) != 0) {
        fprintf(stderr, "[scene] out of memory while building the world\n");
        city_scene_cleanup(s);
        return -1;
    }
    scene_geo_upload(s, &geo);
    occ_init(&s->occ);
    scene_geo_collect_occluders(&geo, &s->occ);
    s->lamps = geo.lamps;    /* keep the bake lamps */
    s->nlamps = geo.nlamps;
    geo.lamps = NULL;
    geo.nlamps = geo.lamps_cap = 0;
    scene_geo_free(&geo);

    s->sun_vbo = scene_build_sun_vbo(&s->sun_verts);
    if (s->cfg.rain) {
        s->rain_vbo = scene_build_rain_vbo(s->cfg.quality == 0 ? 800 : 2000, &s->rain_verts);
    }
    glGenBuffers(1, &s->streak_vbo);

    for (int m = 0; m < NUM_MOODS; ++m) mood_prepare(s, m);
    s->neutral_tex = build_neutral_ground_tex();
    s->carlight_tex = build_carlight_tex();
    s->skybox_vbo = build_skybox_vbo();

    post_init(&s->post, &s->cfg, s->width, s->height);
    probe_init(s);

    {
        int bw, bh;
        bake_dims(&s->cfg, &bw, &bh);
        printf("[scene] quality %d: scale %.2f, msaa %d (scene target %d, window %d), probe %d (%d faces/frame), ground map %dx%d, %d lamps\n",
               s->cfg.quality, s->cfg.scale, s->cfg.msaa, s->post.msaa_samples, s->window_samples,
               s->probe.size, s->cfg.probe_faces_per_frame, bw, bh, s->nlamps);
    }

    /* the first mood is needed now, the others are baked in the background */
    mood_ensure_baked(s, s->mood);
    bake_worker_start(s);

    city_scene_reset(s);
    printf("[scene] ready in %.0f ms\n", (now_sec() - t0) * 1000.0);

    {
        const char *st = getenv("OCEAN_STATS");
        s->stats_on = st ? atoi(st) : 0;
        s->prof_skip = parse_skip(getenv("OCEAN_SKIP"));
        if (s->prof_skip) printf("[stats] OCEAN_SKIP mask 0x%x\n", s->prof_skip);
        s->post.dbg_comp_scissor = (s->prof_skip & PS_COMP) != 0;
        /* OCEAN_T0=<s> starts the autopilot tour there, OCEAN_HOLD=1 freezes it (profiling) */
        const char *t0e = getenv("OCEAN_T0");
        if (t0e) city_scene_set_autopilot_time(s, (float)atof(t0e));
        const char *he = getenv("OCEAN_HOLD");
        s->prof_hold = he ? atoi(he) : 0;
    }
    if (s->stats_on) {
        static const char *names[BK_COUNT] = {
            "road", "sidewalk", "sand", "plaza", "markings", "facade_ha", "facade_hb",
            "facade_sa", "facade_sb", "roof", "props", "trunks", "fronds", "water", "water_shore",
            "neon", "neon_pulse", "glow"
        };
        int total = 0;
        printf("[stats] batches (vertices / cells):");
        for (int i = 0; i < BK_COUNT; ++i) {
            printf(" %s=%d/%d", names[i], s->batch[i].verts, s->batch[i].ncells);
            total += s->batch[i].verts;
        }
        printf("\n[stats] world %d vertices; car body %d (low %d), wheel %d vertices; rain %d, sun %d\n",
               total, s->car_mesh.body_verts, s->car_mesh.body_lo_verts, s->car_mesh.wheel_verts,
               s->rain_verts, s->sun_verts);
    }
    fflush(stdout);
    return 0;
}

void city_scene_resize(CityScene *s, int width, int height) {
    if (!s || width <= 0 || height <= 0) return;
    if (width == s->width && height == s->height) return;
    s->width = width;
    s->height = height;
    s->aspect = (float)width / (float)height;
    post_cleanup(&s->post);
    post_init(&s->post, &s->cfg, width, height);
}

void city_scene_set_mood(CityScene *s, int mood) {
    if (!s) return;
    if (mood < 0) mood = 0;
    if (mood >= NUM_MOODS) mood = NUM_MOODS - 1;
    s->mood = mood;
}

void city_scene_set_autopilot_time(CityScene *s, float t_sec) {
    if (!s) return;
    s->mode = MODE_AUTOPILOT;
    s->autopilot_t = t_sec;
    s->time_sec = t_sec;
    init_traffic(s);
    for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
        TrafficCar *tc = &s->traffic[i];
        float z = tc->pos.z + (float)tc->dir_z * tc->speed * t_sec;
        while (z < -250.0f) z += 500.0f;
        while (z >  250.0f) z -= 500.0f;
        tc->pos.z = z;
        tc->wheel_spin = -tc->speed * t_sec / 0.34f;
    }
    update_autopilot_pose(s);
}

void city_scene_reset(CityScene *s) {
    if (!s) return;
    s->time_sec = 0.0f;
    s->autopilot_t = 0.0f;
    s->last_render_time = 0.0f;
    s->player_pos = v3(2.5f, 0.0f, 145.0f);
    s->player_yaw = 0.0f;
    s->player_speed = 0.0f;
    s->player_steer = 0.0f;
    s->player_roll = 0.0f;
    s->player_pitch = 0.0f;
    s->player_wheel_spin = 0.0f;
    s->player_braking = 0;
    s->free_yaw = 0.0f;
    s->free_pitch = -0.06f;
    s->orbit_yaw = 0.45f;
    s->orbit_pitch = 0.22f;
    init_traffic(s);
    if (s->mode == MODE_AUTOPILOT) {
        update_autopilot_pose(s);
    } else {
        s->cam_pos = v3(2.5f, 2.2f, 152.0f);
        s->cam_target = v3(2.5f, 1.2f, 130.0f);
    }
}

void city_scene_update(CityScene *s, const InputState *in, float dt) {
    if (!s) return;
    if (dt < 0.0f) dt = 0.0f;
    if (dt > 0.1f) dt = 0.1f;

    s->time_sec += dt;

    if (in) {
        if (in->mood_req >= 0) city_scene_set_mood(s, in->mood_req);
        if (in->reset_req)     city_scene_reset(s);
        if (in->toggle_mode) {
            s->mode = (SceneMode)(((int)s->mode + 1) % 3);
            if (s->mode == MODE_FREEWALK) {
                s->free_yaw = s->player_yaw;
                s->free_pitch = -0.05f;
                if (s->cam_pos.y < 2.0f) s->cam_pos.y = 2.5f;
            }
        }
        if (in->toggle_cam && s->mode == MODE_DRIVE) {
            s->drive_cam = (DriveCamMode)(((int)s->drive_cam + 1) % CAM_COUNT);
        }
        if (s->mode == MODE_AUTOPILOT && in->any_move_key) {
            s->mode = MODE_DRIVE;
        }
    }

    for (int i = 0; i < NUM_TRAFFIC_CARS; ++i) {
        TrafficCar *tc = &s->traffic[i];
        tc->pos.z += (float)tc->dir_z * tc->speed * dt;
        if (tc->pos.z < -250.0f) tc->pos.z += 500.0f;
        if (tc->pos.z >  250.0f) tc->pos.z -= 500.0f;
        tc->wheel_spin -= (tc->speed / 0.34f) * dt;
    }

    if (s->mode == MODE_AUTOPILOT) {
        if (!s->prof_hold) s->autopilot_t += dt;
        update_autopilot_pose(s);
    } else if (s->mode == MODE_DRIVE) {
        float throttle = in ? in->throttle : 0.0f;
        float steer_in = in ? in->steer : 0.0f;
        int boost = in ? in->boost : 0;
        int brake = in ? in->brake : 0;

        float max_fwd = boost ? 42.0f : 28.0f;
        float max_rev = -12.0f;
        float accel = boost ? 26.0f : 17.0f;

        if (brake) {
            float decel = 30.0f * dt;
            if (fabsf(s->player_speed) <= decel) s->player_speed = 0.0f;
            else s->player_speed -= (s->player_speed > 0 ? decel : -decel);
        } else if (throttle > 0.0f) {
            s->player_speed += accel * throttle * dt;
        } else if (throttle < 0.0f) {
            float rev_acc = (s->player_speed > 1.0f) ? 28.0f : 13.0f;
            s->player_speed += rev_acc * throttle * dt;
        } else {
            s->player_speed *= expf(-1.2f * dt);
            if (fabsf(s->player_speed) < 0.05f) s->player_speed = 0.0f;
        }
        s->player_speed = clampf(s->player_speed, max_rev, max_fwd);
        s->player_braking = (brake || (throttle < -0.1f && s->player_speed > 1.0f)) ? 1 : 0;

        float target_steer = -steer_in * 0.42f;
        s->player_steer = lerpf(s->player_steer, target_steer, clampf(10.0f * dt, 0.0f, 1.0f));

        float speed_factor = clampf(fabsf(s->player_speed) / 8.0f, 0.0f, 1.0f);
        float steer_sign = (s->player_speed >= -0.1f) ? 1.0f : -1.0f;
        float yaw_rate = -steer_in * 1.95f * speed_factor * steer_sign;
        s->player_yaw += yaw_rate * dt;

        vec3 fwd = player_fwd(s);
        s->player_pos = v3_add(s->player_pos, v3_scale(fwd, s->player_speed * dt));
        resolve_car_collisions(s);

        s->player_wheel_spin -= (s->player_speed / 0.34f) * dt;
        float target_roll = -steer_in * speed_factor * 0.055f;
        float target_pitch = (s->player_braking ? 0.032f : (throttle > 0.1f ? -0.022f : 0.0f));
        s->player_roll = lerpf(s->player_roll, target_roll, clampf(8.0f * dt, 0.0f, 1.0f));
        s->player_pitch = lerpf(s->player_pitch, target_pitch, clampf(8.0f * dt, 0.0f, 1.0f));

        if (in) {
            s->orbit_yaw -= in->look_yaw;
            s->orbit_pitch = clampf(s->orbit_pitch - in->look_pitch, -0.15f, 1.15f);
        }

        if (s->drive_cam == CAM_CHASE) {
            vec3 desired_pos = v3(s->player_pos.x - fwd.x * 6.8f, s->player_pos.y + 2.25f, s->player_pos.z - fwd.z * 6.8f);
            s->cam_pos = v3_lerp(s->cam_pos, desired_pos, clampf(9.0f * dt, 0.0f, 1.0f));
            s->cam_target = v3(s->player_pos.x + fwd.x * 8.0f, s->player_pos.y + 1.15f, s->player_pos.z + fwd.z * 8.0f);
        } else if (s->drive_cam == CAM_HOOD) {
            s->cam_pos = v3(s->player_pos.x + fwd.x * 0.45f, s->player_pos.y + 1.28f, s->player_pos.z + fwd.z * 0.45f);
            s->cam_target = v3(s->player_pos.x + fwd.x * 24.0f, s->player_pos.y + 1.10f, s->player_pos.z + fwd.z * 24.0f);
        } else {
            float ang = s->player_yaw + s->orbit_yaw;
            float dist = 7.4f;
            float cp = cosf(s->orbit_pitch);
            s->cam_pos = v3(s->player_pos.x + sinf(ang) * cp * dist,
                            s->player_pos.y + 1.2f + sinf(s->orbit_pitch) * dist,
                            s->player_pos.z + cosf(ang) * cp * dist);
            s->cam_target = v3(s->player_pos.x, s->player_pos.y + 1.0f, s->player_pos.z);
        }
    } else {
        if (in) {
            s->free_yaw -= in->look_yaw;
            s->free_pitch = clampf(s->free_pitch + in->look_pitch, -1.35f, 1.35f);
            float spd = in->boost ? 45.0f : 16.0f;
            vec3 fwd = v3(-sinf(s->free_yaw) * cosf(s->free_pitch),
                          sinf(s->free_pitch),
                          -cosf(s->free_yaw) * cosf(s->free_pitch));
            vec3 right = v3(cosf(s->free_yaw), 0.0f, -sinf(s->free_yaw));
            s->cam_pos = v3_add(s->cam_pos, v3_scale(fwd, in->throttle * spd * dt));
            s->cam_pos = v3_add(s->cam_pos, v3_scale(right, in->steer * spd * dt));
            s->cam_pos.y += in->vertical * spd * dt;
        }
        if (s->cam_pos.y < 1.2f) s->cam_pos.y = 1.2f;
        if (s->cam_pos.y > 180.0f) s->cam_pos.y = 180.0f;
        vec3 look = v3(-sinf(s->free_yaw) * cosf(s->free_pitch),
                       sinf(s->free_pitch),
                       -cosf(s->free_yaw) * cosf(s->free_pitch));
        s->cam_target = v3_add(s->cam_pos, look);
    }
}

void city_scene_render(CityScene *s) {
    if (!s) return;
    unsigned d0 = s->stat_draws;
    unsigned m0 = s->stat_verts_main;
    unsigned c0 = s->stat_verts_dyn;
    mood_ensure_baked(s, s->mood);

    const MoodRuntime *mr = &s->moods[s->mood];
    mat4 proj = m4_perspective(CAM_FOV_DEG * (float)M_PI / 180.0f, s->aspect, CAM_NEAR, CAM_FAR);
    mat4 view = m4_lookat(s->cam_pos, s->cam_target, v3(0.0f, 1.0f, 0.0f));
    mat4 vp = m4_mul(proj, view);

    /* OCEAN_STATS=2 serialises the passes with glFinish to time each one */
    const int timed = s->stats_on >= 2;
    double t0 = 0.0, t1 = 0.0, t2 = 0.0;
    if (timed) { glFinish(); t0 = now_sec(); }

    update_sun_vis(s, &vp);
    probe_update(s);
    if (timed) { glFinish(); t1 = now_sec(); }

    vec3 cc = tonemap_hejl(mr->der.fog_col);
    post_begin_scene(&s->post, cc.x, cc.y, cc.z);
    begin_pass(s, vp, s->cam_pos, 0);
    s->pc.cam_right = v3(view.m[0], view.m[4], view.m[8]);
    s->pc.cam_up = v3(view.m[1], view.m[5], view.m[9]);
    render_scene(s);

    PostParams pp;
    fill_post_params(s, &pp);
    if (timed) {
        /* the scene target is only flushed by the next bind; force it */
        glFinish();
        t2 = now_sec();
    }
    post_end_scene(&s->post, &pp);
    if (timed) {
        glFinish();
        double t3 = now_sec();
        s->stat_t_probe += t1 - t0;
        s->stat_t_scene += t2 - t1;
        s->stat_t_post += t3 - t2;
    }

    s->frame_draws = s->stat_draws - d0;
    s->frame_verts_main = s->stat_verts_main - m0;
    s->frame_verts_dyn = s->stat_verts_dyn - c0;

    if (s->stats_on && ++s->stat_frames == 60) {
        static const char *names[BK_COUNT] = {
            "road", "side", "sand", "plaza", "mark", "fHA", "fHB", "fSA", "fSB",
            "roof", "props", "trunk", "frond", "water", "wshore", "neon", "pulse", "glow"
        };
        const float n = (float)s->stat_frames;
        printf("[stats] per frame: %.0f draws, main %.0f, probe %.0f, cars %.0f vertices |",
               s->stat_draws / n, s->stat_verts_main / n, s->stat_verts_probe / n, s->stat_verts_dyn / n);
        for (int i = 0; i < BK_COUNT; ++i) {
            if (s->stat_batch[i]) printf(" %s=%.0f", names[i], s->stat_batch[i] / n);
            s->stat_batch[i] = 0;
        }
        printf("\n");
        if (timed) {
            printf("[stats] pass times: probe+sky %.1f ms, scene %.1f ms, post %.1f ms\n",
                   s->stat_t_probe * 1000.0 / n, s->stat_t_scene * 1000.0 / n,
                   s->stat_t_post * 1000.0 / n);
            s->stat_t_probe = s->stat_t_scene = s->stat_t_post = 0.0;
        }
        fflush(stdout);
        s->stat_frames = s->stat_draws = 0;
        s->stat_verts_main = s->stat_verts_probe = s->stat_verts_dyn = 0;
    }
}

void city_scene_cleanup(CityScene *s) {
    if (!s) return;
    bake_worker_stop(s);

    for (int i = 0; i < BK_COUNT; ++i) {
        if (s->batch[i].vbo) glDeleteBuffers(1, &s->batch[i].vbo);
        free(s->batch[i].cells);
    }
    if (s->rain_vbo) glDeleteBuffers(1, &s->rain_vbo);
    if (s->sun_vbo) glDeleteBuffers(1, &s->sun_vbo);
    if (s->streak_vbo) glDeleteBuffers(1, &s->streak_vbo);
    for (int m = 0; m < NUM_MOODS; ++m) {
        MoodRuntime *mr = &s->moods[m];
        if (mr->sky_vbo) glDeleteBuffers(1, &mr->sky_vbo);
        if (mr->sky_cube) glDeleteTextures(1, &mr->sky_cube);
        if (mr->ground_tex) glDeleteTextures(1, &mr->ground_tex);
        free(mr->gm_r);
    }
    if (s->neutral_tex) glDeleteTextures(1, &s->neutral_tex);
    if (s->carlight_tex) glDeleteTextures(1, &s->carlight_tex);
    if (s->skybox_vbo) glDeleteBuffers(1, &s->skybox_vbo);
    probe_destroy(&s->probe);
    post_cleanup(&s->post);
    car_mesh_cleanup(&s->car_mesh);
    textures_cleanup(&s->textures);
    for (int i = 0; i < PR_COUNT; ++i) {
        if (s->pr[i].id) glDeleteProgram(s->pr[i].id);
    }
    occ_free(&s->occ);
    free(s->lamps);
    memset(s, 0, sizeof(*s));
}

const char *city_scene_mode_name(SceneMode m) {
    switch (m) {
        case MODE_AUTOPILOT: return "AUTOPILOT";
        case MODE_DRIVE:     return "DRIVE";
        case MODE_FREEWALK:  return "FREEWALK";
        default:             return "UNKNOWN";
    }
}

const char *city_scene_cam_name(DriveCamMode c) {
    switch (c) {
        case CAM_CHASE: return "CHASE";
        case CAM_HOOD:  return "HOOD";
        case CAM_ORBIT: return "ORBIT";
        default:        return "CAM";
    }
}

const char *city_scene_mood_name(int mood) {
    if (mood < 0 || mood >= NUM_MOODS) return "Unknown";
    return k_moods[mood].name;
}
