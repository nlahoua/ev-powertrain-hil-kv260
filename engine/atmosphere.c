// SPDX-License-Identifier: MIT
#include "atmosphere.h"
#include <math.h>

#define ATMO_RE 6360.0e3
#define ATMO_RA 6420.0e3
#define ATMO_HR 7994.0
#define ATMO_HM 1200.0

static const double k_beta_r[3] = { 5.8e-6, 13.5e-6, 33.1e-6 };
static const double k_beta_m = 21.0e-6;

static int sphere_exit(const double o[3], const double d[3], double R, double *t) {
    double b = o[0] * d[0] + o[1] * d[1] + o[2] * d[2];
    double c = o[0] * o[0] + o[1] * o[1] + o[2] * o[2] - R * R;
    double disc = b * b - c;
    if (disc < 0.0) return 0;
    *t = -b + sqrt(disc);
    return 1;
}

static void optical_depth_to_sun(const double p[3], const double s[3],
                                 double *od_r, double *od_m, int *blocked) {
    double tl = 0.0;
    *od_r = 0.0;
    *od_m = 0.0;
    *blocked = 0;
    if (!sphere_exit(p, s, ATMO_RA, &tl)) return;
    const int NL = 8;
    double seg = tl / NL;
    for (int j = 0; j < NL; ++j) {
        double t = seg * (j + 0.5);
        double q[3] = { p[0] + s[0] * t, p[1] + s[1] * t, p[2] + s[2] * t };
        double h = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]) - ATMO_RE;
        if (h < 0.0) {
            *blocked = 1;
            return;
        }
        *od_r += exp(-h / ATMO_HR) * seg;
        *od_m += exp(-h / ATMO_HM) * seg;
    }
}

static vec3 scatter(const AtmoParams *p, vec3 dir, float g) {
    double d[3] = { dir.x, dir.y, dir.z };
    double len;
    /* Below-horizon directions: evaluate at the horizon (ground/ocean hides them) */
    if (d[1] < 0.0) d[1] = 0.0;
    len = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (len < 1e-9) { d[0] = 1.0; d[1] = 0.0; d[2] = 0.0; len = 1.0; }
    d[0] /= len; d[1] /= len; d[2] /= len;

    double s[3] = { p->sun_dir.x, p->sun_dir.y, p->sun_dir.z };
    double o[3] = { 0.0, ATMO_RE + 2.0, 0.0 };
    double tmax = 0.0;
    sphere_exit(o, d, ATMO_RA, &tmax);

    const int N = 16;
    double seg = tmax / N;
    double od_r = 0.0, od_m = 0.0;
    double sum_r[3] = { 0, 0, 0 }, sum_m[3] = { 0, 0, 0 };
    double rs = p->rayleigh_scale, ms = p->mie_scale;

    for (int i = 0; i < N; ++i) {
        double t = seg * (i + 0.5);
        double q[3] = { o[0] + d[0] * t, o[1] + d[1] * t, o[2] + d[2] * t };
        double h = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]) - ATMO_RE;
        double hr = exp(-h / ATMO_HR) * seg;
        double hm = exp(-h / ATMO_HM) * seg;
        od_r += hr;
        od_m += hm;
        double lr, lm;
        int blocked;
        optical_depth_to_sun(q, s, &lr, &lm, &blocked);
        if (blocked) continue;
        for (int c = 0; c < 3; ++c) {
            double tau = k_beta_r[c] * rs * (od_r + lr) + k_beta_m * ms * 1.1 * (od_m + lm);
            double att = exp(-tau);
            sum_r[c] += att * hr;
            sum_m[c] += att * hm;
        }
    }

    double mu = d[0] * s[0] + d[1] * s[1] + d[2] * s[2];
    double phase_r = 3.0 / (16.0 * M_PI) * (1.0 + mu * mu);
    double gg = (double)g;
    double phase_m = 3.0 / (8.0 * M_PI) * ((1.0 - gg * gg) * (1.0 + mu * mu)) /
                     ((2.0 + gg * gg) * pow(1.0 + gg * gg - 2.0 * gg * mu, 1.5));
    double L[3];
    for (int c = 0; c < 3; ++c) {
        L[c] = p->sun_intensity * (sum_r[c] * k_beta_r[c] * rs * phase_r +
                                   sum_m[c] * k_beta_m * ms * phase_m);
    }

    /* Artistic grading: horizon/zenith tints blended by elevation */
    double el = d[1];
    double tz = el < 0.0 ? 0.0 : (el > 1.0 ? 1.0 : el);
    tz = sqrt(tz);
    vec3 tint = v3_lerp(p->tint_horizon, p->tint_zenith, (float)tz);
    vec3 out = v3((float)L[0] * tint.x, (float)L[1] * tint.y, (float)L[2] * tint.z);

    /* City light pollution: strongest at the horizon, fades with elevation */
    float glow = expf(-(float)el * 9.0f);
    out = v3_add(out, v3_scale(p->city_glow, glow));

    if (p->overcast > 0.0f) {
        float flat_h = 0.55f + 0.45f * (float)tz;
        vec3 deck = v3_scale(p->overcast_col, flat_h);
        deck = v3_add(deck, v3_scale(p->city_glow, glow * 0.6f));
        out = v3_lerp(out, deck, p->overcast);
    }
    return v3_scale(out, p->exposure);
}

vec3 atmo_sky_radiance(const AtmoParams *p, vec3 dir) {
    return scatter(p, dir, p->mie_g);
}

vec3 atmo_sky_radiance_g(const AtmoParams *p, vec3 dir, float mie_g) {
    return scatter(p, dir, mie_g);
}

vec3 atmo_sun_transmittance(const AtmoParams *p) {
    double s[3] = { p->sun_dir.x, p->sun_dir.y, p->sun_dir.z };
    double o[3] = { 0.0, ATMO_RE + 2.0, 0.0 };
    double od_r, od_m;
    int blocked;
    optical_depth_to_sun(o, s, &od_r, &od_m, &blocked);
    if (blocked) return v3(0.0f, 0.0f, 0.0f);
    vec3 t;
    t.x = (float)exp(-(k_beta_r[0] * p->rayleigh_scale * od_r + k_beta_m * p->mie_scale * 1.1 * od_m));
    t.y = (float)exp(-(k_beta_r[1] * p->rayleigh_scale * od_r + k_beta_m * p->mie_scale * 1.1 * od_m));
    t.z = (float)exp(-(k_beta_r[2] * p->rayleigh_scale * od_r + k_beta_m * p->mie_scale * 1.1 * od_m));
    return t;
}

vec3 atmo_eval_sh(const vec3 sh[4], vec3 n) {
    vec3 r = sh[0];
    r = v3_add(r, v3_scale(sh[1], n.x));
    r = v3_add(r, v3_scale(sh[2], n.y));
    r = v3_add(r, v3_scale(sh[3], n.z));
    return v3_maxs(r, 0.0f);
}

void atmo_derive(const AtmoParams *p, vec3 ground_albedo, AtmoDerived *out) {
    vec3 trans = atmo_sun_transmittance(p);
    float overcast_dim = 1.0f - 0.85f * p->overcast;
    out->sun_col = v3_scale(trans, p->sun_direct * p->exposure * overcast_dim);

    /* Project sky radiance (upper hemisphere) to L1 SH */
    const int NT = 24, NP = 48;
    vec3 c0 = v3(0, 0, 0), cx = v3(0, 0, 0), cy = v3(0, 0, 0), cz = v3(0, 0, 0);
    vec3 sky_up_irr = v3(0, 0, 0);
    for (int it = 0; it < NT; ++it) {
        float th0 = (float)it / NT * (float)M_PI * 0.5f;
        float th1 = (float)(it + 1) / NT * (float)M_PI * 0.5f;
        float th = 0.5f * (th0 + th1);
        float dw_t = (cosf(th0) - cosf(th1));
        for (int ip = 0; ip < NP; ++ip) {
            float ph = ((float)ip + 0.5f) / NP * 2.0f * (float)M_PI;
            float dw = dw_t * (2.0f * (float)M_PI / NP);
            vec3 d = v3(sinf(th) * cosf(ph), cosf(th), sinf(th) * sinf(ph));
            vec3 L = atmo_sky_radiance_g(p, d, 0.55f);
            c0 = v3_add(c0, v3_scale(L, 0.282095f * dw));
            cx = v3_add(cx, v3_scale(L, 0.488603f * d.x * dw));
            cy = v3_add(cy, v3_scale(L, 0.488603f * d.y * dw));
            cz = v3_add(cz, v3_scale(L, 0.488603f * d.z * dw));
            sky_up_irr = v3_add(sky_up_irr, v3_scale(L, d.y * dw));
        }
    }

    /* Lower hemisphere: diffuse ground bounce, uniform radiance */
    vec3 e_ground = v3_add(v3_scale(out->sun_col, fmaxf(p->sun_dir.y, 0.0f)), sky_up_irr);
    vec3 Lg = v3_scale(v3_mul(ground_albedo, e_ground), 1.0f / (float)M_PI);
    /* Integrals of Y00 and Y1y over the lower hemisphere */
    c0 = v3_add(c0, v3_scale(Lg, 0.282095f * 2.0f * (float)M_PI));
    cy = v3_add(cy, v3_scale(Lg, -0.488603f * (float)M_PI));

    /* Irradiance/pi = Y00*c0 + (2/3) * 0.488603 * c1 . n */
    out->sh[0] = v3_scale(c0, 0.282095f);
    out->sh[1] = v3_scale(cx, (2.0f / 3.0f) * 0.488603f);
    out->sh[2] = v3_scale(cy, (2.0f / 3.0f) * 0.488603f);
    out->sh[3] = v3_scale(cz, (2.0f / 3.0f) * 0.488603f);

    /* Fog / horizon colours */
    vec3 sum = v3(0, 0, 0);
    vec3 sxz = v3_norm(v3(p->sun_dir.x, 0.0f, p->sun_dir.z));
    const int NA = 32;
    for (int i = 0; i < NA; ++i) {
        float a = ((float)i + 0.5f) / NA * 2.0f * (float)M_PI;
        vec3 d = v3_norm(v3(cosf(a), 0.035f, sinf(a)));
        sum = v3_add(sum, atmo_sky_radiance_g(p, d, 0.55f));
    }
    out->fog_col = v3_scale(sum, 1.0f / NA);
    out->horizon_sun_col = atmo_sky_radiance_g(p, v3_norm(v3(sxz.x, 0.035f, sxz.z)), 0.55f);
    out->sun_haze = v3_maxs(v3_sub(out->horizon_sun_col, out->fog_col), 0.0f);
    out->zenith_col = atmo_sky_radiance(p, v3(0.0f, 1.0f, 0.0f));
}
