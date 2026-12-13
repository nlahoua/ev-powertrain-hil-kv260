// SPDX-License-Identifier: MIT
#ifndef TEXTURES_H
#define TEXTURES_H

#include <GLES2/gl2.h>
#include "math3d.h"

typedef enum {
    TEX_WHITE = 0,
    TEX_ROAD,
    TEX_ROAD_NORM,
    TEX_HOTEL_A,
    TEX_HOTEL_B,
    TEX_SKYSCRAPER_A,
    TEX_SKYSCRAPER_B,
    TEX_SIDEWALK,
    TEX_SAND,
    TEX_ROOF,
    TEX_PALM_BARK,
    TEX_PALM_FROND,
    TEX_WATER_NORM,
    TEX_CLOUDS,
    TEX_GLOW,
    TEX_SUN,
    TEX_PLAZA,
    TEX_COUNT
} TexId;

typedef struct {
    GLuint id[TEX_COUNT];
    /* CPU copies used by the shadow bake and the sun/cloud occlusion test */
    unsigned char *frond_alpha;
    int frond_w, frond_h;
    unsigned char *cloud_r;
    int cloud_w, cloud_h;
} TextureSet;

void textures_init(TextureSet *ts);
void textures_cleanup(TextureSet *ts);

#endif /* TEXTURES_H */
