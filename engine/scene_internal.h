// SPDX-License-Identifier: MIT
#ifndef SCENE_INTERNAL_H
#define SCENE_INTERNAL_H

/* Shared between the geometry builder (scene_build.c) and city_scene.c */

#include "city_scene.h"
#include "shaders.h"

typedef struct {
    Vertex *data;
    int count;
    int cap;
} MeshBuilder;

typedef struct {
    MeshBuilder mb[BK_COUNT];
    BakeLamp *lamps;
    int nlamps, lamps_cap;
} SceneGeo;

/* Builds all static geometry, colliders, street lamps and bake lamps. */
int  scene_geo_build(CityScene *s, SceneGeo *g);
/* Sorts every batch into grid cells and uploads it. */
void scene_geo_upload(CityScene *s, const SceneGeo *g);
/* Copies the shadow casting triangles into occ. */
void scene_geo_collect_occluders(const SceneGeo *g, OccList *occ);
void scene_geo_free(SceneGeo *g);

GLuint scene_build_sky_vbo(const AtmoParams *ap, const AtmoDerived *der, int *out_verts);
GLuint scene_build_rain_vbo(int streaks, int *out_verts);
GLuint scene_build_sun_vbo(int *out_verts);

#endif /* SCENE_INTERNAL_H */
