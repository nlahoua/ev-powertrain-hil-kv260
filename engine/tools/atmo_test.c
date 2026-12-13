// SPDX-License-Identifier: MIT
/* Calibration helper: prints the derived lighting values of the atmosphere
 * model with the mood parameters of city_scene.c, as linear radiance and as
 * displayed (Hejl filmic, 0..255). Build inside the preview container:
 *   gcc -O2 -I.. atmo_test.c ../atmosphere.c -lm -o atmo_test */
#include "../atmosphere.h"
#include <stdio.h>

static float hejl(float x) {
    if (x < 0.0f) x = 0.0f;
    return (x * (6.2f * x + 0.5f)) / (x * (6.2f * x + 1.7f) + 0.06f);
}

static void show(const char *label, vec3 c) {
    printf(" %-10s %7.4f %7.4f %7.4f  -> display %3d %3d %3d\n", label, c.x, c.y, c.z,
           (int)(hejl(c.x) * 255.0f), (int)(hejl(c.y) * 255.0f), (int)(hejl(c.z) * 255.0f));
}

static void dump(const char *name, vec3 sun, float intensity, float direct, float mie, float g,
                 vec3 th, vec3 tz, float exposure, vec3 albedo) {
    AtmoParams p = {0};
    p.sun_dir = v3_norm(sun);
    p.sun_intensity = intensity;
    p.sun_direct = direct;
    p.rayleigh_scale = 1.0f;
    p.mie_scale = mie;
    p.mie_g = g;
    p.tint_horizon = th;
    p.tint_zenith = tz;
    p.exposure = exposure;
    AtmoDerived d;
    atmo_derive(&p, albedo, &d);
    vec3 up = atmo_eval_sh(d.sh, v3(0, 1, 0));
    vec3 tosun = atmo_eval_sh(d.sh, v3_norm(v3(sun.x, 0, sun.z)));
    vec3 away = atmo_eval_sh(d.sh, v3_norm(v3(-sun.x, 0, -sun.z)));
    printf("== %s (elev %.1f deg) ==\n", name, asinf(p.sun_dir.y) * 57.2958f);
    show("sun_col", d.sun_col);
    show("amb up", up);
    show("amb tosun", tosun);
    show("amb away", away);
    show("fog", d.fog_col);
    show("sun_haze", d.sun_haze);
    show("zenith", d.zenith_col);
    show("hor_sun", d.horizon_sun_col);
    float lit = fmaxf(p.sun_dir.y, 0.0f);
    vec3 ground = v3_mul(albedo, v3_add(up, v3_scale(d.sun_col, lit)));
    show("ground", ground);
    for (int i = 0; i <= 6; ++i) {
        float el = (float)i * 15.0f / 57.2958f;
        if (i == 0) el = 0.02f;
        vec3 sxz = v3_norm(v3(sun.x, 0.0f, sun.z));
        vec3 dir_s = v3_norm(v3(sxz.x * cosf(el), sinf(el), sxz.z * cosf(el)));
        vec3 dir_a = v3_norm(v3(-sxz.x * cosf(el), sinf(el), -sxz.z * cosf(el)));
        vec3 ls = atmo_sky_radiance(&p, dir_s);
        vec3 la = atmo_sky_radiance(&p, dir_a);
        printf("  el %2d  tosun %3d %3d %3d   away %3d %3d %3d\n", i * 15,
               (int)(hejl(ls.x) * 255), (int)(hejl(ls.y) * 255), (int)(hejl(ls.z) * 255),
               (int)(hejl(la.x) * 255), (int)(hejl(la.y) * 255), (int)(hejl(la.z) * 255));
    }
}

int main(void) {
    dump("golden", v3(0.16f, 0.12f, -0.98f), 20.0f, 6.37f, 1.6f, 0.70f,
         v3(1.0f, 0.97f, 1.00f), v3(1.0f, 1.12f, 1.55f), 0.50f, v3(0.22f, 0.20f, 0.18f));
    dump("tropical", v3(0.45f, 0.62f, 0.64f), 20.0f, 6.37f, 0.9f, 0.65f,
         v3(1.30f, 1.50f, 2.90f), v3(1.40f, 1.62f, 2.05f), 0.34f, v3(0.30f, 0.28f, 0.25f));
    return 0;
}
