// SPDX-License-Identifier: MIT
#ifndef ATMOSPHERE_H
#define ATMOSPHERE_H

#include "math3d.h"

/*
 * Single-scattering Rayleigh/Mie sky model (Nishita style), evaluated on the
 * CPU once per mood. Everything returned is linear HDR radiance with the mood
 * exposure already applied, ready to be tonemapped by the scene shaders.
 */
typedef struct {
    vec3  sun_dir;         /* normalized, pointing towards the sun (or moon) */
    float sun_intensity;   /* radiance scale of the scattering integral */
    float sun_direct;      /* scale of the direct (attenuated) sun irradiance */
    float rayleigh_scale;  /* 1 = clear standard atmosphere */
    float mie_scale;       /* aerosol / haze amount (turbidity) */
    float mie_g;           /* Mie anisotropy used for the dome vertex colours */
    vec3  tint_horizon;    /* artistic multiplier near the horizon */
    vec3  tint_zenith;     /* artistic multiplier towards the zenith */
    float exposure;
    vec3  city_glow;       /* additive light-pollution glow near the horizon */
    float overcast;        /* 0..1: flatten and grey the sky (rain) */
    vec3  overcast_col;    /* colour of the cloud deck when overcast */
} AtmoParams;

typedef struct {
    vec3 sun_col;          /* direct sun irradiance colour (exposure applied) */
    vec3 sh[4];            /* L1 SH irradiance / pi: c0, cx, cy, cz */
    vec3 fog_col;          /* horizon in-scatter colour, azimuth averaged */
    vec3 sun_haze;         /* extra horizon in-scatter towards the sun */
    vec3 zenith_col;
    vec3 horizon_sun_col;  /* horizon radiance in the sun azimuth */
} AtmoDerived;

vec3 atmo_sky_radiance(const AtmoParams *p, vec3 dir);
vec3 atmo_sky_radiance_g(const AtmoParams *p, vec3 dir, float mie_g);
vec3 atmo_sun_transmittance(const AtmoParams *p);
void atmo_derive(const AtmoParams *p, vec3 ground_albedo, AtmoDerived *out);
vec3 atmo_eval_sh(const vec3 sh[4], vec3 n);

#endif /* ATMOSPHERE_H */
