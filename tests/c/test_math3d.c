// SPDX-License-Identifier: MIT
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "atmosphere.h"
#include "math3d.h"

#ifdef HAVE_FPGA_FILTER_REGS
#include "fpga_filter_regs.h"
#endif

static int g_failures = 0;

#define ASSERT_TRUE(cond) do {                                                \
    if (!(cond)) {                                                            \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
        g_failures++;                                                         \
    }                                                                         \
} while (0)

#define ASSERT_NEAR(a, b, eps) do {                                           \
    float _a = (float)(a);                                                    \
    float _b = (float)(b);                                                    \
    if (fabsf(_a - _b) > (eps) || !isfinite(_a) || !isfinite(_b)) {           \
        fprintf(stderr, "FAIL %s:%d: |%s (%.6f) - %s (%.6f)| > %.6f\n",       \
                __FILE__, __LINE__, #a, _a, #b, _b, (double)(eps));           \
        g_failures++;                                                         \
    }                                                                         \
} while (0)

static void test_scalar_and_vec3(void) {
    ASSERT_NEAR(clampf(-2.5f, 0.0f, 1.0f), 0.0f, 1e-6f);
    ASSERT_NEAR(clampf(0.4f, 0.0f, 1.0f), 0.4f, 1e-6f);
    ASSERT_NEAR(clampf(5.0f, 0.0f, 1.0f), 1.0f, 1e-6f);

    ASSERT_NEAR(lerpf(10.0f, 20.0f, 0.25f), 12.5f, 1e-6f);
    ASSERT_NEAR(smoothstepf(0.0f, 1.0f, 0.0f), 0.0f, 1e-6f);
    ASSERT_NEAR(smoothstepf(0.0f, 1.0f, 0.5f), 0.5f, 1e-6f);
    ASSERT_NEAR(smoothstepf(0.0f, 1.0f, 1.0f), 1.0f, 1e-6f);
    /* Degenerate equal edges must not divide by zero or yield NaN */
    ASSERT_NEAR(smoothstepf(2.0f, 2.0f, 1.5f), 0.0f, 1e-6f);
    ASSERT_NEAR(smoothstepf(2.0f, 2.0f, 2.5f), 1.0f, 1e-6f);

    vec3 a = v3(1.0f, 2.0f, 3.0f);
    vec3 b = v3(4.0f, -5.0f, 6.0f);
    vec3 s = v3_add(a, b);
    ASSERT_NEAR(s.x, 5.0f, 1e-6f);
    ASSERT_NEAR(s.y, -3.0f, 1e-6f);
    ASSERT_NEAR(s.z, 9.0f, 1e-6f);

    vec3 d = v3_sub(b, a);
    ASSERT_NEAR(d.x, 3.0f, 1e-6f);
    ASSERT_NEAR(d.y, -7.0f, 1e-6f);
    ASSERT_NEAR(d.z, 3.0f, 1e-6f);

    ASSERT_NEAR(v3_dot(a, b), 1.0f * 4.0f + 2.0f * -5.0f + 3.0f * 6.0f, 1e-6f);

    vec3 x = v3(1.0f, 0.0f, 0.0f);
    vec3 y = v3(0.0f, 1.0f, 0.0f);
    vec3 z = v3_cross(x, y);
    ASSERT_NEAR(z.x, 0.0f, 1e-6f);
    ASSERT_NEAR(z.y, 0.0f, 1e-6f);
    ASSERT_NEAR(z.z, 1.0f, 1e-6f);

    vec3 n = v3_norm(v3(3.0f, 4.0f, 0.0f));
    ASSERT_NEAR(v3_len(n), 1.0f, 1e-6f);
    ASSERT_NEAR(n.x, 0.6f, 1e-6f);
    ASSERT_NEAR(n.y, 0.8f, 1e-6f);

    /* Zero vector normalization returns zero cleanly */
    vec3 zn = v3_norm(v3(0.0f, 0.0f, 0.0f));
    ASSERT_NEAR(zn.x, 0.0f, 1e-6f);
    ASSERT_NEAR(zn.y, 0.0f, 1e-6f);
    ASSERT_NEAR(zn.z, 0.0f, 1e-6f);

    ASSERT_NEAR(v3_luma(v3(1.0f, 1.0f, 1.0f)), 1.0f, 1e-5f);
    vec3 mx = v3_maxs(v3(-1.0f, 0.5f, 2.0f), 0.0f);
    ASSERT_NEAR(mx.x, 0.0f, 1e-6f);
    ASSERT_NEAR(mx.y, 0.5f, 1e-6f);
    ASSERT_NEAR(mx.z, 2.0f, 1e-6f);
}

static void test_matrices_and_frustum(void) {
    mat4 id = m4_identity();
    vec3 p = v3(2.0f, -3.0f, 5.0f);
    vec3 tp = m4_mul_point(id, p);
    ASSERT_NEAR(tp.x, p.x, 1e-6f);
    ASSERT_NEAR(tp.y, p.y, 1e-6f);
    ASSERT_NEAR(tp.z, p.z, 1e-6f);

    /* Translation + Scale composition */
    mat4 tr = m4_translate(10.0f, -4.0f, 2.0f);
    mat4 sc = m4_scale(2.0f, 3.0f, 4.0f);
    mat4 m = m4_mul(tr, sc);
    vec3 r = m4_mul_point(m, v3(1.0f, 1.0f, 1.0f));
    ASSERT_NEAR(r.x, 12.0f, 1e-5f);
    ASSERT_NEAR(r.y, -1.0f, 1e-5f);
    ASSERT_NEAR(r.z, 6.0f, 1e-5f);

    /* Right-handed rotations by 90 degrees */
    float half_pi = (float)(M_PI * 0.5);
    vec3 rx = m4_mul_point(m4_rotate_x(half_pi), v3(0.0f, 1.0f, 0.0f));
    ASSERT_NEAR(rx.x, 0.0f, 1e-5f);
    ASSERT_NEAR(rx.y, 0.0f, 1e-5f);
    ASSERT_NEAR(rx.z, 1.0f, 1e-5f);

    vec3 ry = m4_mul_point(m4_rotate_y(half_pi), v3(0.0f, 0.0f, 1.0f));
    ASSERT_NEAR(ry.x, 1.0f, 1e-5f);
    ASSERT_NEAR(ry.y, 0.0f, 1e-5f);
    ASSERT_NEAR(ry.z, 0.0f, 1e-5f);

    vec3 rz = m4_mul_point(m4_rotate_z(half_pi), v3(1.0f, 0.0f, 0.0f));
    ASSERT_NEAR(rz.x, 0.0f, 1e-5f);
    ASSERT_NEAR(rz.y, 1.0f, 1e-5f);
    ASSERT_NEAR(rz.z, 0.0f, 1e-5f);

    /* 4x 90-deg rotation equals identity */
    mat4 ry4 = m4_rotate_y(half_pi);
    mat4 full = m4_mul(m4_mul(ry4, ry4), m4_mul(ry4, ry4));
    for (int i = 0; i < 16; ++i) {
        ASSERT_NEAR(full.m[i], id.m[i], 1e-5f);
    }

    /* Perspective + LookAt + Frustum culling */
    mat4 proj = m4_perspective((float)(M_PI / 3.0), 16.0f / 9.0f, 0.5f, 200.0f);
    mat4 view = m4_lookat(v3(0.0f, 2.0f, 10.0f), v3(0.0f, 2.0f, 0.0f), v3(0.0f, 1.0f, 0.0f));
    mat4 vp = m4_mul(proj, view);

    /* Point directly in front of camera at z=0 -> clip z/w in [-1, 1] */
    vec4 pt4 = { 0.0f, 2.0f, 0.0f, 1.0f };
    vec4 clip = m4_mul_v4(vp, pt4);
    ASSERT_TRUE(clip.w > 0.0f);
    float ndc_x = clip.x / clip.w;
    float ndc_y = clip.y / clip.w;
    float ndc_z = clip.z / clip.w;
    ASSERT_NEAR(ndc_x, 0.0f, 1e-5f);
    ASSERT_NEAR(ndc_y, 0.0f, 1e-5f);
    ASSERT_TRUE(ndc_z >= -1.0f && ndc_z <= 1.0f);

    /* Degenerate lookat where view direction is parallel to up vector */
    mat4 deg_view = m4_lookat(v3(0.0f, 0.0f, 0.0f), v3(0.0f, 1.0f, 0.0f), v3(0.0f, 1.0f, 0.0f));
    for (int i = 0; i < 16; ++i) {
        ASSERT_TRUE(isfinite(deg_view.m[i]));
    }

    Frustum fr = frustum_from_vp(vp);
    ASSERT_TRUE(frustum_test_aabb(&fr, v3(-1.0f, 1.0f, -1.0f), v3(1.0f, 3.0f, 1.0f)) == 1);
    ASSERT_TRUE(frustum_test_aabb(&fr, v3(-1.0f, 1.0f, 20.0f), v3(1.0f, 3.0f, 25.0f)) == 0);
    ASSERT_TRUE(frustum_test_aabb(&fr, v3(500.0f, 1.0f, -5.0f), v3(510.0f, 3.0f, 0.0f)) == 0);
}

static void test_atmosphere(void) {
    AtmoParams p = {0};
    p.sun_dir = v3_norm(v3(0.16f, 0.12f, -0.98f));
    p.sun_intensity = 20.0f;
    p.sun_direct = 6.37f;
    p.rayleigh_scale = 1.0f;
    p.mie_scale = 1.6f;
    p.mie_g = 0.70f;
    p.tint_horizon = v3(1.0f, 0.97f, 1.00f);
    p.tint_zenith = v3(1.0f, 1.12f, 1.55f);
    p.exposure = 0.50f;

    AtmoDerived d;
    atmo_derive(&p, v3(0.22f, 0.20f, 0.18f), &d);
    vec3 amb_up = atmo_eval_sh(d.sh, v3(0.0f, 1.0f, 0.0f));
    vec3 sky_up = atmo_sky_radiance(&p, v3(0.0f, 1.0f, 0.0f));
    vec3 trans = atmo_sun_transmittance(&p);

    ASSERT_TRUE(d.sun_col.x > 0.0f && isfinite(d.sun_col.x));
    ASSERT_TRUE(amb_up.z > 0.0f && isfinite(amb_up.z));
    ASSERT_TRUE(sky_up.z > 0.0f && isfinite(sky_up.z));
    ASSERT_TRUE(trans.x >= 0.0f && trans.x <= 1.0f);
}

#ifdef HAVE_FPGA_FILTER_REGS
static void test_fpga_filter_regs(void) {
    /* Verify AXI-Lite register ABI offsets, geometry bounds, and bitpacking macros */
#ifdef VC_REG_AP_CTRL
    ASSERT_TRUE(VC_REG_AP_CTRL == 0x00u);
    ASSERT_TRUE(VC_REG_SRC_ADDR_LO == 0x10u);
    ASSERT_TRUE(VC_REG_DST_ADDR_LO == 0x1Cu);
    ASSERT_TRUE(VC_REG_CYCLE_COUNT == 0x80u);
    ASSERT_TRUE(VC_REG_CYCLE_COUNT_CTRL == 0x84u);
    ASSERT_TRUE(VC_REG_CYCLE_COUNT_CTRL < VC_FPGA_AXI_SIZE);
    ASSERT_TRUE(VC_TILE_W * 2u == VC_ATLAS_W);
    ASSERT_TRUE(VC_TILE_H * 2u == VC_ATLAS_H);

    ASSERT_TRUE(VC_PACK_SOBEL(36, 24, 1) == VC_DEFAULT_SOBEL_CFG);
    ASSERT_TRUE(VC_PACK_CONV(0, 128, 0) == VC_DEFAULT_CONV_CFG);
    ASSERT_TRUE(VC_PACK_NV(40, 2, 0) == VC_DEFAULT_NV_CFG);

    /* Bitfield masking must prevent overflow into neighboring fields */
    uint32_t sobel_ovf = VC_PACK_SOBEL(0x1FFu, 0x1FFu, 5);
    ASSERT_TRUE((sobel_ovf & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((sobel_ovf >> 8) & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((sobel_ovf >> 16) & 0x1u) == 1u);

    uint32_t conv_ovf = VC_PACK_CONV(0xFu, 0x1FFu, 0xFFu);
    ASSERT_TRUE((conv_ovf & 0x3u) == 0x3u);
    ASSERT_TRUE(((conv_ovf >> 8) & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((conv_ovf >> 16) & 0xFu) == 0xFu);

    uint32_t nv_ovf = VC_PACK_NV(0x1FFu, 0xFFu, 9);
    ASSERT_TRUE((nv_ovf & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((nv_ovf >> 8) & 0x7u) == 0x7u);
    ASSERT_TRUE(((nv_ovf >> 16) & 0x1u) == 1u);
#elif defined(OD_REG_AP_CTRL)
    ASSERT_TRUE(OD_REG_AP_CTRL == 0x00u);
    ASSERT_TRUE(OD_REG_SRC_ADDR_LO == 0x10u);
    ASSERT_TRUE(OD_REG_DST_ADDR_LO == 0x1Cu);
    ASSERT_TRUE(OD_REG_CYCLE_COUNT == 0x80u);
    ASSERT_TRUE(OD_REG_CYCLE_COUNT_CTRL == 0x84u);
    ASSERT_TRUE(OD_REG_CYCLE_COUNT_CTRL < OD_FPGA_AXI_SIZE);
    ASSERT_TRUE(OD_TILE_W * 2u == OD_ATLAS_W);
    ASSERT_TRUE(OD_TILE_H * 2u == OD_ATLAS_H);

    ASSERT_TRUE(OD_PACK_SOBEL(36, 24, 1) == OD_DEFAULT_SOBEL_CFG);
    ASSERT_TRUE(OD_PACK_CONV(0, 128, 0) == OD_DEFAULT_CONV_CFG);
    ASSERT_TRUE(OD_PACK_NV(40, 2, 0) == OD_DEFAULT_NV_CFG);

    /* Bitfield masking must prevent overflow into neighboring fields */
    uint32_t sobel_ovf = OD_PACK_SOBEL(0x1FFu, 0x1FFu, 5);
    ASSERT_TRUE((sobel_ovf & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((sobel_ovf >> 8) & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((sobel_ovf >> 16) & 0x1u) == 1u);

    uint32_t conv_ovf = OD_PACK_CONV(0xFu, 0x1FFu, 0xFFu);
    ASSERT_TRUE((conv_ovf & 0x3u) == 0x3u);
    ASSERT_TRUE(((conv_ovf >> 8) & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((conv_ovf >> 16) & 0xFu) == 0xFu);

    uint32_t nv_ovf = OD_PACK_NV(0x1FFu, 0xFFu, 9);
    ASSERT_TRUE((nv_ovf & 0xFFu) == 0xFFu);
    ASSERT_TRUE(((nv_ovf >> 8) & 0x7u) == 0x7u);
    ASSERT_TRUE(((nv_ovf >> 16) & 0x1u) == 1u);
#else
#error "fpga_filter_regs.h found but neither VC_REG_AP_CTRL nor OD_REG_AP_CTRL defined"
#endif
}
#endif

int main(void) {
    test_scalar_and_vec3();
    test_matrices_and_frustum();
    test_atmosphere();
#ifdef HAVE_FPGA_FILTER_REGS
    test_fpga_filter_regs();
#else
#error "fpga_filter_regs.h header directory was not detected"
#endif

    if (g_failures != 0) {
        fprintf(stderr, "[tests/c] FAILED: %d assertion(s) failed\n", g_failures);
        return 1;
    }
    printf("[tests/c] PASS: all math3d, atmosphere, and fpga_filter_regs checks green\n");
    return 0;
}
