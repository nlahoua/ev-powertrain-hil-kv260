/* SPDX-License-Identifier: MIT */
#include "dash_plots.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define DASH_PLT_PI  3.14159265358979323846f
#define DASH_PLT_2PI 6.28318530717958647692f

static float clampf_p(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float map_x(DashRect r, float x, float xmin, float xmax) {
    float t = (xmax > xmin) ? ((x - xmin) / (xmax - xmin)) : 0.0f;
    return r.x + clampf_p(t, 0.0f, 1.0f) * r.w;
}

static float map_x_log(DashRect r, float x, float xmin, float xmax) {
    float lx, l0, l1, t;
    if (xmin <= 0.0f || xmax <= xmin || x <= 0.0f) return r.x;
    lx = log10f(x);
    l0 = log10f(xmin);
    l1 = log10f(xmax);
    t = (lx - l0) / (l1 - l0);
    return r.x + clampf_p(t, 0.0f, 1.0f) * r.w;
}

static float map_y(DashRect r, float y, float ymin, float ymax) {
    float t = (ymax > ymin) ? ((y - ymin) / (ymax - ymin)) : 0.0f;
    return r.y + r.h - clampf_p(t, 0.0f, 1.0f) * r.h;
}

static DashRect inset_plot(const DashGfx *g, DashRect inner, float ml, float mt, float mr, float mb) {
    DashRect p;
    p.x = inner.x + dash_gfx_px(g, ml);
    p.y = inner.y + dash_gfx_px(g, mt);
    p.w = inner.w - dash_gfx_px(g, ml + mr);
    p.h = inner.h - dash_gfx_px(g, mt + mb);
    if (p.w < 16.0f) p.w = 16.0f;
    if (p.h < 16.0f) p.h = 16.0f;
    return p;
}

static void unpack_ring(const float *ring, int cap, int head, int count, float *dst) {
    int start = (count < cap) ? 0 : head;
    int i;
    for (i = 0; i < count; ++i) {
        dst[i] = ring[(start + i) % cap];
    }
}

/* Chronological min/max peak-preserving trace builder for glowing AA polylines */
static int build_trace_pts(DashRect plot, const float *samples, int n_samples,
                           float y_min, float y_max, float *xs, float *ys, int max_pts) {
    int i, b, buckets, cnt = 0;
    if (!samples || n_samples < 2 || max_pts < 4) return 0;

    if (n_samples <= max_pts) {
        for (i = 0; i < n_samples; ++i) {
            xs[i] = plot.x + ((float)i / (float)(n_samples - 1)) * plot.w;
            ys[i] = map_y(plot, samples[i], y_min, y_max);
        }
        return n_samples;
    }

    buckets = max_pts / 2;
    for (b = 0; b < buckets; ++b) {
        int i0 = (b * n_samples) / buckets;
        int i1 = ((b + 1) * n_samples) / buckets;
        int idx_lo, idx_hi;
        float v_lo, v_hi;
        if (i1 <= i0) i1 = i0 + 1;
        if (i1 > n_samples) i1 = n_samples;
        idx_lo = i0;
        idx_hi = i0;
        v_lo = samples[i0];
        v_hi = samples[i0];
        for (i = i0 + 1; i < i1; ++i) {
            if (samples[i] < v_lo) { v_lo = samples[i]; idx_lo = i; }
            if (samples[i] > v_hi) { v_hi = samples[i]; idx_hi = i; }
        }
        if (idx_lo == idx_hi) {
            xs[cnt] = plot.x + ((float)idx_lo / (float)(n_samples - 1)) * plot.w;
            ys[cnt] = map_y(plot, v_lo, y_min, y_max);
            ++cnt;
        } else if (idx_lo < idx_hi) {
            xs[cnt] = plot.x + ((float)idx_lo / (float)(n_samples - 1)) * plot.w;
            ys[cnt] = map_y(plot, v_lo, y_min, y_max);
            ++cnt;
            xs[cnt] = plot.x + ((float)idx_hi / (float)(n_samples - 1)) * plot.w;
            ys[cnt] = map_y(plot, v_hi, y_min, y_max);
            ++cnt;
        } else {
            xs[cnt] = plot.x + ((float)idx_hi / (float)(n_samples - 1)) * plot.w;
            ys[cnt] = map_y(plot, v_hi, y_min, y_max);
            ++cnt;
            xs[cnt] = plot.x + ((float)idx_lo / (float)(n_samples - 1)) * plot.w;
            ys[cnt] = map_y(plot, v_lo, y_min, y_max);
            ++cnt;
        }
    }
    return cnt;
}

static void fmt_rpm_thousands(float rpm, char *buf, size_t buf_sz) {
    int iv = (int)floorf(fabsf(rpm) + 0.5f);
    const char *sgn = (rpm < -0.5f) ? "-" : "";
    if (iv >= 1000) {
        snprintf(buf, buf_sz, "%s%d,%03d", sgn, iv / 1000, iv % 1000);
    } else {
        snprintf(buf, buf_sz, "%s%d", sgn, iv);
    }
}

static float measure_capsule_w(const DashGfx *g, float f_txt, int with_dot, const char *utf8) {
    float pad_x = f_txt * 0.62f;
    float dot_adv = with_dot ? (f_txt * 0.80f) : 0.0f;
    return 2.0f * pad_x + dot_adv + dash_text_width(g, utf8, f_txt);
}

static float draw_capsule(DashGfx *g, float x, float y, float h, float f_txt,
                          DashColor fill, DashColor border, DashColor txt_col,
                          int with_dot, DashColor dot_col, const char *utf8) {
    float pad_x = f_txt * 0.62f;
    float dot_adv = with_dot ? (f_txt * 0.80f) : 0.0f;
    float w = 2.0f * pad_x + dot_adv + dash_text_width(g, utf8, f_txt);
    float rad = h * 0.5f;

    dash_draw_round_rect(g, x, y, w, h, rad, fill);
    dash_draw_round_rect_outline(g, x, y, w, h, rad, 1.0f, border);
    if (with_dot) {
        float cx = x + pad_x + f_txt * 0.24f;
        float cy = y + h * 0.5f;
        dash_draw_glow_dot(g, cx, cy, dash_gfx_px(g, 3.2f), dash_gfx_px(g, 8.5f), dot_col);
    }
    dash_draw_text(g, x + pad_x + dot_adv, y + (h - f_txt) * 0.5f + 0.5f, f_txt, txt_col, utf8);
    return w;
}

static float draw_capsule_right(DashGfx *g, float x_right, float y, float h, float f_txt,
                                DashColor fill, DashColor border, DashColor txt_col,
                                int with_dot, DashColor dot_col, const char *utf8) {
    float w = measure_capsule_w(g, f_txt, with_dot, utf8);
    draw_capsule(g, x_right - w, y, h, f_txt, fill, border, txt_col, with_dot, dot_col, utf8);
    return w;
}

DashFormulaId dash_graph_formula_id(DashGraphId gid) {
    switch (gid) {
        case DASH_G01_SCOPE:       return DASH_FORMULA_IPMSM_DQ;
        case DASH_G02_IDIQ:        return DASH_FORMULA_MTPA_FW;
        case DASH_G03_FFT:         return DASH_FORMULA_HARMONICS;
        case DASH_G04_BODE:        return DASH_FORMULA_BODE_DELAY;
        case DASH_G05_SENSORLESS:  return DASH_FORMULA_HFI_LOCKIN;
        case DASH_G06_THERMAL:     return DASH_FORMULA_THERMAL_ODE;
        case DASH_G07_VEHICLE_ACC: return DASH_FORMULA_VEHICLE_ACC;
        case DASH_G08_EFFICIENCY:  return DASH_FORMULA_ENERGY_BAL;
        case DASH_G09_F64_VAL:     return DASH_FORMULA_IPMSM_DQ;
        case DASH_G10_PERF_DET:    return DASH_FORMULA_BODE_DELAY;
        case DASH_G11_XRAY:        return DASH_FORMULA_ENERGY_BAL;
        case DASH_G12_TIMESCALE:   return DASH_FORMULA_HARMONICS;
        default:                   return DASH_FORMULA_IPMSM_DQ;
    }
}

static void sync_eff_texture(DashRenderer *r, OdeDashState *st) {
    if (!r || !st || !st->eff_map_dirty) return;
    if (!r->eff_tex) {
        glGenTextures(1, &r->eff_tex);
    }
    if (r->eff_tex) {
        glBindTexture(GL_TEXTURE_2D, r->eff_tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA,
                     (GLsizei)DASH_EFF_MAP_W, (GLsizei)DASH_EFF_MAP_H, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, st->eff_rgba);
        glBindTexture(GL_TEXTURE_2D, 0);
        st->eff_map_dirty = 0;
    }
}

int dash_renderer_init(DashRenderer *r, const char *assets_dir) {
    if (!r) return 0;
    memset(r, 0, sizeof(*r));
    if (!dash_gfx_init(&r->gfx)) return 0;
    dash_formula_bank_init(&r->formulas, assets_dir);
    r->view_3d_road = 0;
    r->initialized = 1;
    return 1;
}

void dash_renderer_cleanup(DashRenderer *r) {
    if (!r) return;
    if (r->eff_tex) {
        glDeleteTextures(1, &r->eff_tex);
        r->eff_tex = 0u;
    }
    dash_formula_bank_cleanup(&r->formulas);
    dash_gfx_cleanup(&r->gfx);
    r->initialized = 0;
}

/* ============================================================================
 * VIS-01: Oscilloscope (ia, ib, ic Phosphor Glow + MSO Gate Logic Analyzer)
 * ============================================================================ */
static void render_g01_scope(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    char metric[96];
    DashRect inner, p_curr, p_gate;
    float span_us = st->ctrl.scope_us_per_div * 10.0f;
    float f_lbl = dash_gfx_px(g, 14.0f);
    float f_hdr = dash_gfx_px(g, 12.5f);
    float gate_hdr_y;
    int n = v->scope_count;
    int i;

    snprintf(metric, sizeof(metric), "%.0f µs/div • %s",
             st->ctrl.scope_us_per_div,
             st->ctrl.scope_trig_mode ? dash_i18n_get(&st->i18n, "g01.trig_zc")
                                      : dash_i18n_get(&st->i18n, "g01.trig_pwm"));
    inner = dash_draw_card(g, outer, DASH_COL_CYAN,
                           dash_i18n_get(&st->i18n, "g01.title"),
                           dash_i18n_get(&st->i18n, "tag.meas"), metric);

    /* Top ~61%: 3-phase currents; clean 16 px header band above bottom digital gate strip */
    p_curr = inset_plot(g, inner, 52.0f, 18.0f, 10.0f, inner.h * 0.37f / g->ui_scale);
    gate_hdr_y = p_curr.y + p_curr.h + dash_gfx_px(g, 5.0f);
    p_gate.x = p_curr.x;
    p_gate.w = p_curr.w;
    p_gate.y = gate_hdr_y + dash_gfx_px(g, 16.0f);
    p_gate.h = (inner.y + inner.h) - p_gate.y - dash_gfx_px(g, 6.0f);
    if (p_gate.h < 22.0f) p_gate.h = 22.0f;

    dash_draw_plot_grid(g, p_curr, 0.0f, span_us, 5, -400.0f, 400.0f, 4,
                        NULL, dash_i18n_get(&st->i18n, "g01.y"), 0);

    if (n >= 2) {
        float xs[256], ys[256];
        int cnt;
        dash_gfx_clip_push(g, p_curr);
        cnt = build_trace_pts(p_curr, v->scope_ic, n, -400.0f, 400.0f, xs, ys, 256);
        if (cnt >= 2) dash_draw_polyline_glow(g, xs, ys, cnt, dash_gfx_px(g, 2.0f), DASH_COL_VIOLET);
        cnt = build_trace_pts(p_curr, v->scope_ib, n, -400.0f, 400.0f, xs, ys, 256);
        if (cnt >= 2) dash_draw_polyline_glow(g, xs, ys, cnt, dash_gfx_px(g, 2.0f), DASH_COL_TEAL);
        cnt = build_trace_pts(p_curr, v->scope_ia, n, -400.0f, 400.0f, xs, ys, 256);
        if (cnt >= 2) dash_draw_polyline_glow(g, xs, ys, cnt, dash_gfx_px(g, 2.4f), DASH_COL_CYAN);
        dash_gfx_clip_pop(g);
    }

    /* Top trace legend strip */
    dash_draw_text(g, p_curr.x + dash_gfx_px(g, 88.0f),  inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_CYAN,   "● ia");
    dash_draw_text(g, p_curr.x + dash_gfx_px(g, 134.0f), inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_TEAL,   "● ib");
    dash_draw_text(g, p_curr.x + dash_gfx_px(g, 180.0f), inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_VIOLET, "● ic");
    {
        char dt_txt[64];
        snprintf(dt_txt, sizeof(dt_txt), "%s: %.2f µs",
                 dash_i18n_get(&st->i18n, "g01.deadtime"), v->deadtime_us);
        dash_draw_text_right(g, p_curr.x + p_curr.w, inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_AMBER, dt_txt);
    }

    /* Small crisp header ABOVE the digital gate strip (14+ px clear of gate traces) */
    dash_draw_text(g, p_gate.x + dash_gfx_px(g, 2.0f), gate_hdr_y,
                   f_hdr, DASH_COL_MUTED, dash_i18n_get(&st->i18n, "g01.gates"));
    dash_draw_text_right(g, p_gate.x + p_gate.w, gate_hdr_y,
                         f_hdr, dash_hex(0x64748Bu, 1.0f), "GA · GB · GC · PWM");

    /* Bottom rounded MSO logic analyzer strip (zero overlapping text inside!) */
    dash_draw_round_rect(g, p_gate.x, p_gate.y, p_gate.w, p_gate.h, dash_gfx_px(g, 6.0f), dash_hex(0x0E1016u, 0.92f));
    dash_draw_round_rect_outline(g, p_gate.x, p_gate.y, p_gate.w, p_gate.h, dash_gfx_px(g, 6.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));

    if (n >= 2) {
        float xs[256], ys[256];
        int step = (n > 256) ? (n / 256) : 1;
        int cnt = 0;
        dash_gfx_clip_push(g, p_gate);

        /* Dead-time blanking gap shading + PWM carrier triangle */
        for (i = 0; i < n && cnt < 256; i += step) {
            float px = p_gate.x + ((float)i / (float)(n - 1)) * p_gate.w;
            xs[cnt] = px;
            ys[cnt] = map_y(p_gate, v->scope_carrier[i], -0.12f, 1.15f);
            if ((v->scope_gates[i] & 0x03u) == 0u) {
                dash_draw_rect(g, px, p_gate.y + 1.0f, 3.0f, p_gate.h - 2.0f,
                               dash_hex(0xF59E0Bu, 0.22f));
            }
            ++cnt;
        }
        dash_draw_polyline_dashed(g, xs, ys, cnt, 1.8f, 5.0f, 4.0f, dash_hex(0xF59E0Bu, 0.80f));

        /* 3-phase high-side digital gate lanes (GA, GB, GC) with vertical logic transitions */
        for (i = 0; i < cnt - 1; ++i) {
            int idx0 = i * step;
            int idx1 = (i + 1) * step;
            float ya0 = p_gate.y + p_gate.h * ((v->scope_gates[idx0] & 0x01u) ? 0.12f : 0.31f);
            float ya1 = p_gate.y + p_gate.h * ((v->scope_gates[idx1] & 0x01u) ? 0.12f : 0.31f);
            float yb0 = p_gate.y + p_gate.h * ((v->scope_gates[idx0] & 0x04u) ? 0.40f : 0.59f);
            float yb1 = p_gate.y + p_gate.h * ((v->scope_gates[idx1] & 0x04u) ? 0.40f : 0.59f);
            float yc0 = p_gate.y + p_gate.h * ((v->scope_gates[idx0] & 0x10u) ? 0.68f : 0.87f);
            float yc1 = p_gate.y + p_gate.h * ((v->scope_gates[idx1] & 0x10u) ? 0.68f : 0.87f);

            dash_draw_line(g, xs[i], ya0, xs[i + 1], ya0, 2.0f, DASH_COL_CYAN);
            if (fabsf(ya1 - ya0) > 1.0f) dash_draw_line(g, xs[i + 1], ya0, xs[i + 1], ya1, 1.8f, DASH_COL_CYAN);

            dash_draw_line(g, xs[i], yb0, xs[i + 1], yb0, 2.0f, DASH_COL_TEAL);
            if (fabsf(yb1 - yb0) > 1.0f) dash_draw_line(g, xs[i + 1], yb0, xs[i + 1], yb1, 1.8f, DASH_COL_TEAL);

            dash_draw_line(g, xs[i], yc0, xs[i + 1], yc0, 2.0f, DASH_COL_VIOLET);
            if (fabsf(yc1 - yc0) > 1.0f) dash_draw_line(g, xs[i + 1], yc0, xs[i + 1], yc1, 1.8f, DASH_COL_VIOLET);
        }
        dash_gfx_clip_pop(g);
    }
}

/* ============================================================================
 * VIS-02: id-iq Current Plane (72-Pt Smooth AA Circle/Ellipse + Glow Trail)
 * ============================================================================ */
static void render_g02_idiq(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    char metric[96];
    DashRect inner, plot;
    float id_min = -420.0f, id_max = 60.0f;
    float iq_min = -320.0f, iq_max = 420.0f;
    float xs[80], ys[80];
    float we = fabsf(v->omega_m_rads) * (float)st->motor.pole_pairs;
    int k;
    float f_lbl = dash_gfx_px(g, 14.0f);

    snprintf(metric, sizeof(metric), "id=%.0fA iq=%.0fA • %.0f rpm", v->id_a, v->iq_a, v->rpm);
    inner = dash_draw_card(g, outer, DASH_COL_CYAN,
                           dash_i18n_get(&st->i18n, "g02.title"),
                           dash_i18n_get(&st->i18n, "tag.meas"), metric);
    plot = inset_plot(g, inner, 54.0f, 16.0f, 14.0f, 36.0f);

    dash_draw_plot_grid(g, plot, id_min, id_max, 4, iq_min, iq_max, 4,
                        dash_i18n_get(&st->i18n, "g02.x"),
                        dash_i18n_get(&st->i18n, "g02.y"), 0);

    dash_gfx_clip_push(g, plot);

    /* 1. Current limit circle (72 segments -> 73 AA points, I_max = 400 A) */
    for (k = 0; k <= 72; ++k) {
        float ang = ((float)k / 72.0f) * DASH_PLT_2PI;
        float cid = (float)st->motor.i_max_peak_a * cosf(ang);
        float ciq = (float)st->motor.i_max_peak_a * sinf(ang);
        xs[k] = map_x(plot, cid, id_min, id_max);
        ys[k] = map_y(plot, ciq, iq_min, iq_max);
    }
    dash_draw_polyline_dashed(g, xs, ys, 73, 2.0f, 8.0f, 6.0f, DASH_COL_CORAL);

    /* 2. Live speed-shrinking voltage ellipse (72 segments -> 73 AA points) */
    if (we > 20.0f) {
        for (k = 0; k <= 72; ++k) {
            float ang = ((float)k / 72.0f) * DASH_PLT_2PI;
            float eid, eiq;
            dash_voltage_ellipse_point(&st->motor, we, v->vdc_v, v->t_mag_true_c, ang, &eid, &eiq);
            xs[k] = map_x(plot, eid, id_min, id_max);
            ys[k] = map_y(plot, eiq, iq_min, iq_max);
        }
        dash_draw_polyline_glow(g, xs, ys, 73, 2.1f, DASH_COL_VIOLET);
    }

    /* 3. Constant-torque hyperbolas (50, 100, 150, 200 Nm, 72 sample steps) */
    {
        static const float T_LEVELS[4] = { 50.0f, 100.0f, 150.0f, 200.0f };
        int lv;
        for (lv = 0; lv < 4; ++lv) {
            int cnt = 0;
            for (k = 0; k < 72; ++k) {
                float id_v = id_min + ((float)k / 71.0f) * (id_max - id_min);
                float iq_v = dash_torque_hyperbola_iq(&st->motor, T_LEVELS[lv], id_v, v->t_mag_true_c);
                if (iq_v >= iq_min && iq_v <= iq_max) {
                    xs[cnt] = map_x(plot, id_v, id_min, id_max);
                    ys[cnt] = map_y(plot, iq_v, iq_min, iq_max);
                    ++cnt;
                }
            }
            if (cnt >= 2) {
                dash_draw_polyline(g, xs, ys, cnt, 1.5f, dash_hex(0x334B6Bu, 0.78f));
            }
        }
    }

    /* 4. MTPA trajectory curve (72 points, Amber dashed theory) */
    for (k = 0; k < 72; ++k) {
        float iq_v = -280.0f + ((float)k / 71.0f) * 660.0f;
        float id_v = dash_mtpa_id_for_iq(&st->motor, iq_v, v->t_mag_true_c);
        xs[k] = map_x(plot, id_v, id_min, id_max);
        ys[k] = map_y(plot, iq_v, iq_min, iq_max);
    }
    dash_draw_polyline_dashed(g, xs, ys, 72, 2.4f, 8.0f, 5.0f, DASH_COL_AMBER);

    /* 5. Live glowing id-iq trajectory trail */
    if (v->trail_count >= 2) {
        float tid[DASH_TRAIL_LEN], tiq[DASH_TRAIL_LEN];
        float txs[DASH_TRAIL_LEN], tys[DASH_TRAIL_LEN];
        int n = v->trail_count;
        int i;
        unpack_ring(v->trail_id, (int)DASH_TRAIL_LEN, v->trail_head, n, tid);
        unpack_ring(v->trail_iq, (int)DASH_TRAIL_LEN, v->trail_head, n, tiq);
        for (i = 0; i < n; ++i) {
            txs[i] = map_x(plot, tid[i], id_min, id_max);
            tys[i] = map_y(plot, tiq[i], iq_min, iq_max);
        }
        dash_draw_polyline_glow(g, txs, tys, n, dash_gfx_px(g, 2.4f), DASH_COL_CYAN);
    }

    /* Setpoint crosshair + glowing live operating point */
    dash_draw_marker(g, map_x(plot, v->id_ref_a, id_min, id_max),
                        map_y(plot, v->iq_ref_a, iq_min, iq_max),
                        dash_gfx_px(g, 6.5f), DASH_MARKER_CROSS, DASH_COL_TEAL);
    {
        float ox = map_x(plot, v->id_a, id_min, id_max);
        float oy = map_y(plot, v->iq_a, iq_min, iq_max);
        dash_draw_glow_dot(g, ox, oy, dash_gfx_px(g, 5.0f), dash_gfx_px(g, 14.0f), DASH_COL_CYAN);
        dash_draw_glow_dot(g, ox, oy, dash_gfx_px(g, 2.2f), dash_gfx_px(g, 4.0f), dash_hex(0xFFFFFFu, 0.95f));
    }

    dash_gfx_clip_pop(g);

    /* Compact color+style legend */
    dash_draw_text(g, plot.x + dash_gfx_px(g, 6.0f),   inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_AMBER,  "– MTPA");
    dash_draw_text(g, plot.x + dash_gfx_px(g, 88.0f),  inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_VIOLET, "● V-ELL");
    dash_draw_text(g, plot.x + dash_gfx_px(g, 168.0f), inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_CORAL,  "– Imax");
}

/* ============================================================================
 * VIS-03: 4096-Pt Hann FFT Spectrum (Area Fill + Glowing Harmonic Markers)
 * ============================================================================ */
static void render_g03_fft(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    const DashFftView *fv = st->ctrl.fft_show_dq ? &v->fft_dq : &v->fft_phase;
    char metric[96];
    DashRect inner, plot;
    float f_max = (fv->fs_hz > 100.0f) ? fminf(fv->fs_hz * 0.45f, 14000.0f) : 10000.0f;
    float db_min = -65.0f, db_max = 55.0f;
    float f_lbl = dash_gfx_px(g, 13.5f);
    int k, max_bin;

    snprintf(metric, sizeof(metric), "%s • f1=%.0fHz • THD=%.2f%%",
             st->ctrl.fft_show_dq ? dash_i18n_get(&st->i18n, "g03.dq")
                                  : dash_i18n_get(&st->i18n, "g03.phase"),
             fv->fund_hz, fv->thd_pct);
    inner = dash_draw_card(g, outer, DASH_COL_CYAN,
                           dash_i18n_get(&st->i18n, "g03.title"),
                           dash_i18n_get(&st->i18n, "tag.calc"), metric);
    plot = inset_plot(g, inner, 52.0f, 18.0f, 12.0f, 36.0f);

    dash_draw_plot_grid(g, plot, 0.0f, f_max, 5, db_min, db_max, 4,
                        dash_i18n_get(&st->i18n, "g03.x"),
                        dash_i18n_get(&st->i18n, "g03.y"), 0);

    max_bin = (fv->fs_hz > 1.0f) ? (int)((f_max / fv->fs_hz) * (float)DASH_FFT_N) : 512;
    if (max_bin > (int)DASH_FFT_BINS) max_bin = (int)DASH_FFT_BINS;
    if (max_bin < 8) max_bin = 8;

    dash_gfx_clip_push(g, plot);
    /* Translucent cyan area fill under measured spectrum + dashed Amber ideal reference */
    {
        float xs[256], ys[256], yi[256];
        int buckets = 220;
        int b, cnt = 0;
        if (max_bin < buckets) buckets = max_bin;
        for (b = 0; b < buckets; ++b) {
            int i0 = (b * max_bin) / buckets;
            int i1 = ((b + 1) * max_bin) / buckets;
            float pk = fv->mag_db[i0];
            float id_pk = fv->ideal_db[i0];
            int pk_idx = i0;
            if (i1 <= i0) i1 = i0 + 1;
            for (k = i0 + 1; k < i1; ++k) {
                if (fv->mag_db[k] > pk) { pk = fv->mag_db[k]; pk_idx = k; }
                if (fv->ideal_db[k] > id_pk) id_pk = fv->ideal_db[k];
            }
            xs[cnt] = map_x(plot, ((float)pk_idx / (float)DASH_FFT_N) * fv->fs_hz, 0.0f, f_max);
            ys[cnt] = map_y(plot, pk, db_min, db_max);
            yi[cnt] = map_y(plot, id_pk, db_min, db_max);
            ++cnt;
        }
        if (cnt >= 2) {
            dash_draw_area(g, xs, ys, cnt, plot.y + plot.h,
                           dash_hex(0x38BDF8u, 0.18f), dash_hex(0x38BDF8u, 0.02f));
            dash_draw_polyline_dashed(g, xs, yi, cnt, 1.8f, 6.0f, 5.0f, dash_hex(0xF59E0Bu, 0.72f));
        }
    }

    /* Live measured spectrum via Min/Max decimation (preserves narrow spectral needles) */
    dash_draw_minmax_trace(g, plot, fv->mag_db, max_bin, db_min, db_max, 2.2f, DASH_COL_CYAN);

    /* Glowing Harmonic & Fault-Fingerprint Peak Markers */
    for (k = 0; k < fv->marker_count; ++k) {
        const DashFftMarker *mk = &fv->markers[k];
        float px, py, ly;
        DashColor mc = DASH_COL_AMBER;
        if (mk->freq_hz > f_max) continue;
        px = map_x(plot, mk->freq_hz, 0.0f, f_max);
        py = map_y(plot, mk->mag_db, db_min, db_max);

        if (mk->kind == DASH_MARK_FUNDAMENTAL) {
            mc = DASH_COL_TEAL;
        } else if (mk->kind == DASH_MARK_PWM_SB) {
            mc = DASH_COL_VIOLET;
        } else if (mk->kind >= DASH_MARK_FAULT_OPEN) {
            mc = DASH_COL_CRIMSON;
        }
        dash_draw_glow_dot(g, px, py, dash_gfx_px(g, 4.0f), dash_gfx_px(g, 11.5f), mc);
        if (k < 10) {
            ly = py - dash_gfx_px(g, 18.0f);
            if (ly < plot.y + dash_gfx_px(g, 3.0f)) ly = py + dash_gfx_px(g, 7.0f);
            dash_draw_text_center(g, px, ly, f_lbl, mc, mk->label);
        }
    }
    dash_gfx_clip_pop(g);

    /* Active Act 5 Fault-Fingerprint Alert Badge */
    if (fv->fault_open_detected) {
        dash_draw_badge(g, plot.x + dash_gfx_px(g, 8.0f), plot.y + dash_gfx_px(g, 20.0f),
                        f_lbl, DASH_COL_CRIMSON, dash_hex(0xF43F5Eu, 0.20f),
                        dash_i18n_get(&st->i18n, "g03.fp_open"));
    } else if (fv->fault_offset_detected) {
        dash_draw_badge(g, plot.x + dash_gfx_px(g, 8.0f), plot.y + dash_gfx_px(g, 20.0f),
                        f_lbl, DASH_COL_CORAL, dash_hex(0xFB7185u, 0.20f),
                        dash_i18n_get(&st->i18n, "g03.fp_off"));
    } else if (fv->fault_gain_detected) {
        dash_draw_badge(g, plot.x + dash_gfx_px(g, 8.0f), plot.y + dash_gfx_px(g, 20.0f),
                        f_lbl, DASH_COL_CORAL, dash_hex(0xFB7185u, 0.20f),
                        dash_i18n_get(&st->i18n, "g03.fp_gain"));
    }
}

/* ============================================================================
 * VIS-04: Bode Magnitude + Phase + Coherence (16 px Gap, Glow Traces)
 * ============================================================================ */
static void render_g04_bode(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    const DashBodeView *b = &v->bode;
    char metric[96];
    DashRect inner, p_mag, p_ph, p_coh;
    float f_min = 40.0f, f_max = 8000.0f;
    float xs[DASH_BODE_BINS], ym[DASH_BODE_BINS], yt[DASH_BODE_BINS];
    int k, cnt = 0;
    float f_lbl = dash_gfx_px(g, 14.0f);

    snprintf(metric, sizeof(metric), "fc=%.0f/%.0fHz • φm=%.1f°/%.1f°",
             b->meas_fc_hz, b->theo_fc_hz, b->meas_pm_deg, b->theo_pm_deg);
    inner = dash_draw_card(g, outer, DASH_COL_AMBER,
                           dash_i18n_get(&st->i18n, "g04.title"),
                           dash_i18n_get(&st->i18n, "tag.calc"), metric);

    /* Three stacked subplots with clean 16 px separation so Y ticks never touch */
    {
        float left = dash_gfx_px(g, 52.0f);
        float right = dash_gfx_px(g, 10.0f);
        float top = dash_gfx_px(g, 18.0f);
        float bot = dash_gfx_px(g, 32.0f);
        float gap = dash_gfx_px(g, 16.0f);
        float avail = inner.h - top - bot - 2.0f * gap;
        if (avail < 60.0f) avail = 60.0f;

        p_mag.x = inner.x + left; p_mag.w = inner.w - left - right;
        p_mag.y = inner.y + top;  p_mag.h = avail * 0.40f;

        p_ph.x  = p_mag.x; p_ph.w  = p_mag.w;
        p_ph.y  = p_mag.y + p_mag.h + gap; p_ph.h = avail * 0.36f;

        p_coh.x = p_mag.x; p_coh.w = p_mag.w;
        p_coh.y = p_ph.y + p_ph.h + gap;   p_coh.h = avail * 0.24f;
    }

    dash_draw_plot_grid(g, p_mag, f_min, f_max, 4, -24.0f, 12.0f, 3, NULL, dash_i18n_get(&st->i18n, "g04.y_mag"), 1);
    dash_draw_plot_grid(g, p_ph,  f_min, f_max, 4, -225.0f, 45.0f, 3, NULL, dash_i18n_get(&st->i18n, "g04.y_ph"), 1);
    dash_draw_plot_grid(g, p_coh, f_min, f_max, 4, 0.0f, 1.2f, 2,
                        dash_i18n_get(&st->i18n, "g04.x"), dash_i18n_get(&st->i18n, "g04.y_coh"), 1);

    /* Magnitude subplot */
    cnt = 0;
    for (k = 1; k < (int)DASH_BODE_BINS; ++k) {
        if (b->freq_hz[k] < f_min || b->freq_hz[k] > f_max) continue;
        xs[cnt] = map_x_log(p_mag, b->freq_hz[k], f_min, f_max);
        ym[cnt] = map_y(p_mag, b->meas_mag_db[k], -24.0f, 12.0f);
        yt[cnt] = map_y(p_mag, b->theo_mag_db[k], -24.0f, 12.0f);
        ++cnt;
    }
    dash_gfx_clip_push(g, p_mag);
    dash_draw_line_dashed(g, p_mag.x, map_y(p_mag, -3.0f, -24.0f, 12.0f),
                          p_mag.x + p_mag.w, map_y(p_mag, -3.0f, -24.0f, 12.0f),
                          1.2f, 5.0f, 5.0f, DASH_COL_MUTED);
    dash_draw_polyline_dashed(g, xs, yt, cnt, 2.1f, 8.0f, 5.0f, DASH_COL_AMBER);
    dash_draw_polyline_glow(g, xs, ym, cnt, dash_gfx_px(g, 2.3f), DASH_COL_CYAN);
    if (b->meas_fc_hz >= f_min && b->meas_fc_hz <= f_max) {
        dash_draw_glow_dot(g, map_x_log(p_mag, b->meas_fc_hz, f_min, f_max),
                           map_y(p_mag, 0.0f, -24.0f, 12.0f),
                           dash_gfx_px(g, 3.8f), dash_gfx_px(g, 10.0f), DASH_COL_CYAN);
    }
    dash_gfx_clip_pop(g);

    /* Phase subplot */
    cnt = 0;
    for (k = 1; k < (int)DASH_BODE_BINS; ++k) {
        if (b->freq_hz[k] < f_min || b->freq_hz[k] > f_max) continue;
        xs[cnt] = map_x_log(p_ph, b->freq_hz[k], f_min, f_max);
        ym[cnt] = map_y(p_ph, b->meas_phase_deg[k], -225.0f, 45.0f);
        yt[cnt] = map_y(p_ph, b->theo_phase_deg[k], -225.0f, 45.0f);
        ++cnt;
    }
    dash_gfx_clip_push(g, p_ph);
    dash_draw_line_dashed(g, p_ph.x, map_y(p_ph, -180.0f, -225.0f, 45.0f),
                          p_ph.x + p_ph.w, map_y(p_ph, -180.0f, -225.0f, 45.0f),
                          1.4f, 6.0f, 4.0f, DASH_COL_CRIMSON);
    dash_draw_polyline_dashed(g, xs, yt, cnt, 2.1f, 8.0f, 5.0f, DASH_COL_AMBER);
    dash_draw_polyline_glow(g, xs, ym, cnt, dash_gfx_px(g, 2.3f), DASH_COL_CYAN);
    dash_gfx_clip_pop(g);

    /* Coherence subplot */
    cnt = 0;
    for (k = 1; k < (int)DASH_BODE_BINS; ++k) {
        if (b->freq_hz[k] < f_min || b->freq_hz[k] > f_max) continue;
        xs[cnt] = map_x_log(p_coh, b->freq_hz[k], f_min, f_max);
        ym[cnt] = map_y(p_coh, b->coherence[k], 0.0f, 1.2f);
        ++cnt;
    }
    dash_gfx_clip_push(g, p_coh);
    dash_draw_area(g, xs, ym, cnt, p_coh.y + p_coh.h,
                   dash_hex(0x2DD4BFu, 0.28f), dash_hex(0x2DD4BFu, 0.03f));
    dash_draw_polyline_glow(g, xs, ym, cnt, dash_gfx_px(g, 2.0f), DASH_COL_TEAL);
    dash_draw_line_dashed(g, p_coh.x, map_y(p_coh, 0.8f, 0.0f, 1.2f),
                          p_coh.x + p_coh.w, map_y(p_coh, 0.8f, 0.0f, 1.2f),
                          1.2f, 4.0f, 4.0f, DASH_COL_AMBER);
    dash_gfx_clip_pop(g);

    dash_draw_text(g, p_mag.x + dash_gfx_px(g, 76.0f), inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_CYAN,
                   dash_i18n_get(&st->i18n, "g04.meas"));
    dash_draw_text(g, p_mag.x + dash_gfx_px(g, 206.0f), inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_AMBER,
                   dash_i18n_get(&st->i18n, "g04.theory"));
}

/* ============================================================================
 * VIS-05: Sensorless Lock-In (Smooth AA Discriminator + Rounded Histogram)
 * ============================================================================ */
static void render_g05_sensorless(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    char metric[96];
    DashRect inner, p_ang, p_hist, p_hfi;
    float xs[DASH_HIST_TRACE], y1[DASH_HIST_TRACE], y2[DASH_HIST_TRACE];
    int i;
    float f_lbl = dash_gfx_px(g, 13.5f);

    snprintf(metric, sizeof(metric), "RMS=%.2f° • Max=%.2f°", v->sl_err_rms_deg, v->sl_err_max_deg);
    inner = dash_draw_card(g, outer, DASH_COL_VIOLET,
                           dash_i18n_get(&st->i18n, "g05.title"),
                           dash_i18n_get(&st->i18n, "tag.est"), metric);

    {
        float pad = dash_gfx_px(g, 8.0f);
        float top_h = inner.h * 0.50f;
        p_ang.x  = inner.x + dash_gfx_px(g, 48.0f);
        p_ang.y  = inner.y + dash_gfx_px(g, 16.0f);
        p_ang.w  = inner.w * 0.63f - dash_gfx_px(g, 52.0f);
        p_ang.h  = top_h - dash_gfx_px(g, 24.0f);

        p_hist.x = p_ang.x + p_ang.w + pad * 2.0f;
        p_hist.y = p_ang.y;
        p_hist.w = (inner.x + inner.w) - p_hist.x - pad;
        p_hist.h = p_ang.h;

        p_hfi.x  = p_ang.x;
        p_hfi.y  = inner.y + top_h + dash_gfx_px(g, 14.0f);
        p_hfi.w  = (inner.x + inner.w) - p_hfi.x - pad;
        p_hfi.h  = (inner.y + inner.h) - p_hfi.y - dash_gfx_px(g, 28.0f);
    }

    dash_draw_plot_grid(g, p_ang, 0.0f, 10.0f, 4, 0.0f, 360.0f, 4, NULL, dash_i18n_get(&st->i18n, "g05.y_ang"), 0);
    if (v->sl_count >= 2) {
        float t_arr[DASH_HIST_TRACE], e_arr[DASH_HIST_TRACE];
        int n = v->sl_count;
        unpack_ring(v->sl_true_deg, (int)DASH_HIST_TRACE, v->sl_head, n, t_arr);
        unpack_ring(v->sl_est_deg,  (int)DASH_HIST_TRACE, v->sl_head, n, e_arr);
        for (i = 0; i < n; ++i) {
            xs[i] = p_ang.x + ((float)i / (float)(n - 1)) * p_ang.w;
            y1[i] = map_y(p_ang, t_arr[i], 0.0f, 360.0f);
            y2[i] = map_y(p_ang, e_arr[i], 0.0f, 360.0f);
        }
        dash_gfx_clip_push(g, p_ang);
        dash_draw_polyline_glow(g, xs, y1, n, dash_gfx_px(g, 2.2f), DASH_COL_CYAN);
        dash_draw_polyline_dashed(g, xs, y2, n, 2.1f, 6.0f, 4.0f, DASH_COL_AMBER);
        dash_gfx_clip_pop(g);
    }

    /* Angle Error Histogram (-16 .. +16 deg) with rounded bars */
    dash_draw_round_rect(g, p_hist.x, p_hist.y, p_hist.w, p_hist.h, dash_gfx_px(g, 8.0f), dash_hex(0x0E1016u, 0.92f));
    dash_draw_round_rect_outline(g, p_hist.x, p_hist.y, p_hist.w, p_hist.h, dash_gfx_px(g, 8.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
    dash_draw_text(g, p_hist.x + dash_gfx_px(g, 6.0f), p_hist.y + dash_gfx_px(g, 3.0f),
                   f_lbl, DASH_COL_MUTED, dash_i18n_get(&st->i18n, "g05.hist"));
    {
        uint32_t max_c = 1u;
        float pad_x = dash_gfx_px(g, 6.0f);
        float bw = (p_hist.w - 2.0f * pad_x) / 32.0f;
        for (i = 0; i < 32; ++i) if (v->sl_err_hist[i] > max_c) max_c = v->sl_err_hist[i];
        for (i = 0; i < 32; ++i) {
            float bh = ((float)v->sl_err_hist[i] / (float)max_c) * (p_hist.h - dash_gfx_px(g, 22.0f));
            if (bh > 1.5f) {
                float bx = p_hist.x + pad_x + (float)i * bw;
                float w_bar = fmaxf(bw - 1.5f, 1.5f);
                dash_draw_round_rect(g, bx, p_hist.y + p_hist.h - bh - 2.0f,
                                     w_bar, bh, fminf(w_bar * 0.45f, 3.0f), DASH_COL_VIOLET);
            }
        }
    }

    /* Bottom: Smooth 121-pt HFI Lock-In sin(2*dtheta) Discriminator + Glowing Operating Point */
    dash_draw_plot_grid(g, p_hfi, -90.0f, 90.0f, 6, -1.2f, 1.2f, 4,
                        dash_i18n_get(&st->i18n, "g05.x"), dash_i18n_get(&st->i18n, "g05.y_demod"), 0);
    dash_gfx_clip_push(g, p_hfi);
    for (i = 0; i <= 120; ++i) {
        float deg = -90.0f + (float)i * 1.5f;
        float rad = deg * (DASH_PLT_PI / 180.0f);
        xs[i] = map_x(p_hfi, deg, -90.0f, 90.0f);
        y1[i] = map_y(p_hfi, dash_hfi_lockin_theory(rad), -1.2f, 1.2f);
        y2[i] = map_y(p_hfi, 0.25f * sinf(12.0f * rad), -1.2f, 1.2f);
    }
    dash_draw_area(g, xs, y1, 121, map_y(p_hfi, 0.0f, -1.2f, 1.2f),
                   dash_hex(0xF59E0Bu, 0.14f), dash_hex(0xF59E0Bu, 0.01f));
    dash_draw_polyline(g, xs, y2, 121, 1.4f, dash_hex(0x38BDF8u, 0.35f));
    dash_draw_polyline_glow(g, xs, y1, 121, dash_gfx_px(g, 2.3f), DASH_COL_AMBER);
    {
        float dth = v->theta_true_rad - v->theta_est_rad;
        float deg, ox, oy;
        while (dth >  DASH_PLT_PI) dth -= DASH_PLT_2PI;
        while (dth < -DASH_PLT_PI) dth += DASH_PLT_2PI;
        deg = clampf_p(dth * (180.0f / DASH_PLT_PI), -90.0f, 90.0f);
        ox = map_x(p_hfi, deg, -90.0f, 90.0f);
        oy = map_y(p_hfi, dash_hfi_lockin_theory(dth), -1.2f, 1.2f);
        dash_draw_glow_dot(g, ox, oy, dash_gfx_px(g, 5.0f), dash_gfx_px(g, 14.0f), DASH_COL_CYAN);
        dash_draw_glow_dot(g, ox, oy, dash_gfx_px(g, 2.0f), dash_gfx_px(g, 3.5f), dash_hex(0xFFFFFFu, 0.95f));
    }
    dash_gfx_clip_pop(g);
}

/* ============================================================================
 * VIS-06: Magnet & Winding Temp, NN Estimate, Area Fill & Rounded NN Bars
 * ============================================================================ */
static void render_g06_thermal(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    char metric[96];
    DashRect inner, p_temp, p_hist;
    float xs[DASH_HIST_TRACE], ym[DASH_HIST_TRACE], ynn[DASH_HIST_TRACE], yw[DASH_HIST_TRACE], yc[DASH_HIST_TRACE];
    int i;
    float f_lbl = dash_gfx_px(g, 13.5f);

    snprintf(metric, sizeof(metric), "Tmag=%.1f°C • NN=%.1f°C • Derate=%.0f%%",
             v->t_mag_true_c, v->t_mag_nn_c, v->derate_scale * 100.0f);
    inner = dash_draw_card(g, outer, v->derate_active ? DASH_COL_CORAL : DASH_COL_TEAL,
                           dash_i18n_get(&st->i18n, "g06.title"),
                           dash_i18n_get(&st->i18n, "tag.est"), metric);

    p_temp.x = inner.x + dash_gfx_px(g, 48.0f);
    p_temp.y = inner.y + dash_gfx_px(g, 18.0f);
    p_temp.w = inner.w * 0.71f - dash_gfx_px(g, 52.0f);
    p_temp.h = inner.h - dash_gfx_px(g, 46.0f);

    p_hist.x = p_temp.x + p_temp.w + dash_gfx_px(g, 14.0f);
    p_hist.y = p_temp.y;
    p_hist.w = (inner.x + inner.w) - p_hist.x - dash_gfx_px(g, 4.0f);
    p_hist.h = p_temp.h;

    dash_draw_plot_grid(g, p_temp, 0.0f, 25.0f, 5, 20.0f, 180.0f, 4,
                        dash_i18n_get(&st->i18n, "g06.x"), dash_i18n_get(&st->i18n, "g06.y"), 0);

    dash_gfx_clip_push(g, p_temp);
    /* 140 C Derating threshold zone */
    {
        float y140 = map_y(p_temp, 140.0f, 20.0f, 180.0f);
        dash_draw_rect(g, p_temp.x, p_temp.y, p_temp.w, y140 - p_temp.y, dash_hex(0xFB7185u, 0.10f));
        dash_draw_line_dashed(g, p_temp.x, y140, p_temp.x + p_temp.w, y140, 2.0f, 8.0f, 5.0f, DASH_COL_CORAL);
        dash_draw_text_right(g, p_temp.x + p_temp.w - dash_gfx_px(g, 6.0f), y140 + dash_gfx_px(g, 3.0f),
                             f_lbl, DASH_COL_CORAL, dash_i18n_get(&st->i18n, "g06.derate_lim"));
    }

    if (v->th_count >= 2) {
        float m_arr[DASH_HIST_TRACE], nn_arr[DASH_HIST_TRACE], w_arr[DASH_HIST_TRACE], c_arr[DASH_HIST_TRACE];
        int n = v->th_count;
        unpack_ring(v->th_mag_true, (int)DASH_HIST_TRACE, v->th_head, n, m_arr);
        unpack_ring(v->th_mag_nn,   (int)DASH_HIST_TRACE, v->th_head, n, nn_arr);
        unpack_ring(v->th_wnd,      (int)DASH_HIST_TRACE, v->th_head, n, w_arr);
        unpack_ring(v->th_cool,     (int)DASH_HIST_TRACE, v->th_head, n, c_arr);
        for (i = 0; i < n; ++i) {
            xs[i]  = p_temp.x + ((float)i / (float)(n - 1)) * p_temp.w;
            ym[i]  = map_y(p_temp, m_arr[i],  20.0f, 180.0f);
            ynn[i] = map_y(p_temp, nn_arr[i], 20.0f, 180.0f);
            yw[i]  = map_y(p_temp, w_arr[i],  20.0f, 180.0f);
            yc[i]  = map_y(p_temp, c_arr[i],  20.0f, 180.0f);
        }
        /* Translucent area fill under magnet temperature trace */
        dash_draw_area(g, xs, ym, n, p_temp.y + p_temp.h,
                       dash_hex(0x38BDF8u, 0.18f), dash_hex(0x38BDF8u, 0.02f));
        /* +/-3 K NN uncertainty band around T_mag_true */
        for (i = 0; i < n - 1; ++i) {
            float dy = (3.0f / 160.0f) * p_temp.h;
            dash_draw_rect(g, xs[i], ym[i] - dy, xs[i + 1] - xs[i] + 1.0f, 2.0f * dy,
                           dash_hex(0x38BDF8u, 0.12f));
        }
        dash_draw_polyline(g, xs, yc, n, 1.8f, DASH_COL_TEAL);
        dash_draw_polyline(g, xs, yw, n, 2.0f, DASH_COL_VIOLET);
        dash_draw_polyline_glow(g, xs, ym, n, dash_gfx_px(g, 2.4f), DASH_COL_CYAN);
        dash_draw_polyline_dashed(g, xs, ynn, n, 2.4f, 7.0f, 4.0f, DASH_COL_AMBER);
    }
    dash_gfx_clip_pop(g);

    /* Right rounded panel: NN Error Histogram + Active Rounded Derating Gauge */
    dash_draw_round_rect(g, p_hist.x, p_hist.y, p_hist.w, p_hist.h, dash_gfx_px(g, 8.0f), dash_hex(0x0E1016u, 0.92f));
    dash_draw_round_rect_outline(g, p_hist.x, p_hist.y, p_hist.w, p_hist.h, dash_gfx_px(g, 8.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
    dash_draw_text(g, p_hist.x + dash_gfx_px(g, 7.0f), p_hist.y + dash_gfx_px(g, 4.0f),
                   f_lbl, DASH_COL_MUTED, dash_i18n_get(&st->i18n, "g06.err_hist"));
    {
        uint32_t max_c = 1u;
        float pad_x = dash_gfx_px(g, 7.0f);
        float hist_h = p_hist.h * 0.54f;
        float bw = (p_hist.w - 2.0f * pad_x) / 24.0f;
        char err_s[64];
        for (i = 0; i < 24; ++i) if (v->nn_err_hist[i] > max_c) max_c = v->nn_err_hist[i];
        for (i = 0; i < 24; ++i) {
            float bh = ((float)v->nn_err_hist[i] / (float)max_c) * (hist_h - dash_gfx_px(g, 24.0f));
            if (bh > 1.5f) {
                float w_bar = fmaxf(bw - 1.5f, 1.5f);
                dash_draw_round_rect(g, p_hist.x + pad_x + (float)i * bw,
                                     p_hist.y + hist_h - bh, w_bar, bh,
                                     fminf(w_bar * 0.45f, 3.0f), DASH_COL_AMBER);
            }
        }
        snprintf(err_s, sizeof(err_s), "RMS %.2f K", v->nn_err_rms_k);
        dash_draw_text(g, p_hist.x + pad_x, p_hist.y + hist_h + dash_gfx_px(g, 8.0f), f_lbl, DASH_COL_TEXT, err_s);

        /* Rounded Torque Derating Gauge Bar */
        {
            float gy = p_hist.y + hist_h + dash_gfx_px(g, 32.0f);
            float gh = dash_gfx_px(g, 12.0f);
            float gw = p_hist.w - 2.0f * pad_x;
            float fill_w = gw * clampf_p(v->derate_scale, 0.0f, 1.0f);
            DashColor dc = v->derate_active ? DASH_COL_CORAL : DASH_COL_TEAL;
            dash_draw_round_rect(g, p_hist.x + pad_x, gy, gw, gh, gh * 0.5f, DASH_COL_GRID);
            if (fill_w > 2.0f) {
                dash_draw_round_rect(g, p_hist.x + pad_x, gy, fill_w, gh, gh * 0.5f, dc);
            }
            dash_draw_round_rect_outline(g, p_hist.x + pad_x, gy, gw, gh, gh * 0.5f, 1.0f, DASH_COL_BORDER);
            if (v->derate_active) {
                dash_draw_badge(g, p_hist.x + pad_x, gy + gh + dash_gfx_px(g, 8.0f), f_lbl,
                                DASH_COL_CORAL, dash_hex(0xFB7185u, 0.20f),
                                dash_i18n_get(&st->i18n, "g06.derate_act"));
            }
        }
    }
}

/* ============================================================================
 * VIS-07: Vehicle & ACC (Speed Area Fill, Rounded P/I/D & SOC/Power Bars)
 * ============================================================================ */
static void render_g07_vehicle_acc(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    char metric[96];
    DashRect inner, p_spd, p_pid, p_batt;
    float xs[DASH_HIST_TRACE], y1[DASH_HIST_TRACE], y2[DASH_HIST_TRACE];
    int i;
    float f_lbl = dash_gfx_px(g, 13.5f);

    snprintf(metric, sizeof(metric), "v=%.1fkm/h • Gap=%.1f/%.1fm • h=%.2fs",
             dash_vehicle_speed_kmh(&v->veh), v->veh.gap_true_m, v->veh.gap_target_m, v->veh.time_headway_s);
    inner = dash_draw_card(g, outer, DASH_COL_TEAL,
                           dash_i18n_get(&st->i18n, "g07.title"),
                           dash_i18n_get(&st->i18n, "tag.meas"), metric);

    {
        float top_h = inner.h * 0.55f;
        p_spd.x = inner.x + dash_gfx_px(g, 48.0f);
        p_spd.y = inner.y + dash_gfx_px(g, 16.0f);
        p_spd.w = inner.w - dash_gfx_px(g, 58.0f);
        p_spd.h = top_h - dash_gfx_px(g, 28.0f);

        p_pid.x = p_spd.x;
        p_pid.y = inner.y + top_h + dash_gfx_px(g, 4.0f);
        p_pid.w = p_spd.w * 0.50f - dash_gfx_px(g, 6.0f);
        p_pid.h = (inner.y + inner.h) - p_pid.y - dash_gfx_px(g, 6.0f);

        p_batt.x = p_pid.x + p_pid.w + dash_gfx_px(g, 12.0f);
        p_batt.y = p_pid.y;
        p_batt.w = (p_spd.x + p_spd.w) - p_batt.x;
        p_batt.h = p_pid.h;
    }

    /* Top: Speed & Gap traces with subtle translucent area fill */
    dash_draw_plot_grid(g, p_spd, 0.0f, 20.0f, 4, 0.0f, 140.0f, 4, NULL, dash_i18n_get(&st->i18n, "g07.y_spd"), 0);
    if (v->veh_count >= 2) {
        float ve[DASH_HIST_TRACE], vl[DASH_HIST_TRACE], gp[DASH_HIST_TRACE], gr[DASH_HIST_TRACE];
        int n = v->veh_count;
        unpack_ring(v->veh_v_ego,   (int)DASH_HIST_TRACE, v->veh_head, n, ve);
        unpack_ring(v->veh_v_lead,  (int)DASH_HIST_TRACE, v->veh_head, n, vl);
        unpack_ring(v->veh_gap,     (int)DASH_HIST_TRACE, v->veh_head, n, gp);
        unpack_ring(v->veh_gap_ref, (int)DASH_HIST_TRACE, v->veh_head, n, gr);
        dash_gfx_clip_push(g, p_spd);
        for (i = 0; i < n; ++i) {
            xs[i] = p_spd.x + ((float)i / (float)(n - 1)) * p_spd.w;
            y1[i] = map_y(p_spd, ve[i], 0.0f, 140.0f);
            y2[i] = map_y(p_spd, vl[i], 0.0f, 140.0f);
        }
        dash_draw_area(g, xs, y1, n, p_spd.y + p_spd.h,
                       dash_hex(0x38BDF8u, 0.18f), dash_hex(0x38BDF8u, 0.02f));
        dash_draw_polyline_glow(g, xs, y1, n, dash_gfx_px(g, 2.4f), DASH_COL_CYAN);
        dash_draw_polyline_dashed(g, xs, y2, n, 2.0f, 7.0f, 4.0f, DASH_COL_AMBER);
        for (i = 0; i < n; ++i) {
            y1[i] = map_y(p_spd, gp[i] * 1.4f, 0.0f, 140.0f);
            y2[i] = map_y(p_spd, gr[i] * 1.4f, 0.0f, 140.0f);
        }
        dash_draw_polyline(g, xs, y1, n, 2.0f, DASH_COL_TEAL);
        dash_draw_polyline_dashed(g, xs, y2, n, 1.8f, 4.0f, 4.0f, DASH_COL_VIOLET);
        dash_gfx_clip_pop(g);
    }

    /* Bottom-Left: Rounded ACC P / I / D effort bars (CTL-09) */
    dash_draw_round_rect(g, p_pid.x, p_pid.y, p_pid.w, p_pid.h, dash_gfx_px(g, 8.0f), dash_hex(0x0E1016u, 0.92f));
    dash_draw_round_rect_outline(g, p_pid.x, p_pid.y, p_pid.w, p_pid.h, dash_gfx_px(g, 8.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
    dash_draw_text(g, p_pid.x + dash_gfx_px(g, 7.0f), p_pid.y + dash_gfx_px(g, 4.0f),
                   f_lbl, DASH_COL_MUTED, dash_i18n_get(&st->i18n, "g07.pid"));
    {
        float vals[3];
        const char *lbls[3] = { "P", "I", "D" };
        DashColor cols[3] = { DASH_COL_CYAN, DASH_COL_AMBER, DASH_COL_VIOLET };
        float cx = p_pid.x + p_pid.w * 0.56f;
        float half_w = p_pid.w * 0.36f;
        float row_h = (p_pid.h - dash_gfx_px(g, 24.0f)) / 3.0f;
        vals[0] = (float)v->veh.pid_p_term;
        vals[1] = (float)v->veh.pid_i_term;
        vals[2] = (float)v->veh.pid_d_term;

        for (i = 0; i < 3; ++i) {
            float ry = p_pid.y + dash_gfx_px(g, 22.0f) + (float)i * row_h;
            float bh = fmaxf(row_h * 0.50f, dash_gfx_px(g, 7.0f));
            float by = ry + (row_h - bh) * 0.35f;
            float bw = clampf_p(vals[i] / 4.0f, -1.0f, 1.0f) * half_w;
            char vs[32];
            snprintf(vs, sizeof(vs), "%s %+.2f", lbls[i], vals[i]);
            dash_draw_text(g, p_pid.x + dash_gfx_px(g, 7.0f), ry, f_lbl, cols[i], vs);
            dash_draw_round_rect(g, cx - half_w, by, 2.0f * half_w, bh, bh * 0.5f, DASH_COL_GRID);
            if (bw >= 1.0f) {
                dash_draw_round_rect(g, cx, by, bw, bh, bh * 0.5f, cols[i]);
            } else if (bw <= -1.0f) {
                dash_draw_round_rect(g, cx + bw, by, -bw, bh, bh * 0.5f, cols[i]);
            }
        }
        dash_draw_rect(g, cx, p_pid.y + dash_gfx_px(g, 20.0f), 1.0f, p_pid.h - dash_gfx_px(g, 24.0f), DASH_COL_TEXT);
    }

    /* Bottom-Right: Rounded Battery Power (Motoring vs Regen) & SOC */
    dash_draw_round_rect(g, p_batt.x, p_batt.y, p_batt.w, p_batt.h, dash_gfx_px(g, 8.0f), dash_hex(0x0E1016u, 0.92f));
    dash_draw_round_rect_outline(g, p_batt.x, p_batt.y, p_batt.w, p_batt.h, dash_gfx_px(g, 8.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
    dash_draw_text(g, p_batt.x + dash_gfx_px(g, 7.0f), p_batt.y + dash_gfx_px(g, 4.0f),
                   f_lbl, DASH_COL_MUTED, dash_i18n_get(&st->i18n, "g07.batt"));
    {
        char btxt[80];
        float soc = clampf_p((float)v->veh.soc, 0.0f, 1.0f);
        float p_kw = (float)v->veh.p_batt_kw;
        float bx = p_batt.x + dash_gfx_px(g, 8.0f);
        float bw = p_batt.w - dash_gfx_px(g, 16.0f);
        float by1 = p_batt.y + dash_gfx_px(g, 23.0f);
        float by2 = p_batt.y + p_batt.h * 0.58f;
        float bh  = dash_gfx_px(g, 10.0f);
        DashColor pcol = (p_kw < 0.0f) ? DASH_COL_TEAL : DASH_COL_AMBER;

        snprintf(btxt, sizeof(btxt), "SOC %.1f%% • Vdc %.0fV", soc * 100.0f, v->veh.v_dc_v);
        dash_draw_text(g, bx, by1, f_lbl, DASH_COL_TEXT, btxt);
        dash_draw_round_rect(g, bx, by1 + dash_gfx_px(g, 17.0f), bw, bh, bh * 0.5f, DASH_COL_GRID);
        if (bw * soc > 2.0f) {
            dash_draw_round_rect(g, bx, by1 + dash_gfx_px(g, 17.0f), bw * soc, bh, bh * 0.5f, DASH_COL_TEAL);
        }

        snprintf(btxt, sizeof(btxt), "P %+.1fkW (Regen %.2fWh)", p_kw, v->veh.e_regen_wh);
        dash_draw_text(g, bx, by2, f_lbl, pcol, btxt);
        dash_draw_round_rect(g, bx, by2 + dash_gfx_px(g, 17.0f), bw, bh, bh * 0.5f, DASH_COL_GRID);
        {
            float pw = bw * clampf_p(fabsf(p_kw) / 100.0f, 0.0f, 1.0f);
            if (pw > 2.0f) {
                dash_draw_round_rect(g, bx, by2 + dash_gfx_px(g, 17.0f), pw, bh, bh * 0.5f, pcol);
            }
        }
    }
}

/* ============================================================================
 * VIS-08: Efficiency Map (RGBA Heatmap + Glowing Operating Reticle)
 * ============================================================================ */
static void render_g08_efficiency(DashRenderer *r, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    DashGfx *g = &r->gfx;
    char metric[96];
    DashRect inner, plot;
    float n_max = (float)st->motor.n_max_rpm;
    float t_max = 250.0f;
    float xs[DASH_EFF_MAP_W], ys[DASH_EFF_MAP_W];
    int k;

    snprintf(metric, sizeof(metric), "η=%.1f%% • %.0f rpm • %.1f N·m",
             v->eta_inst * 100.0f, fabsf(v->rpm), fabsf(v->te_nm));
    inner = dash_draw_card(g, outer, DASH_COL_TEAL,
                           dash_i18n_get(&st->i18n, "g08.title"),
                           dash_i18n_get(&st->i18n, "tag.calc"), metric);
    plot = inset_plot(g, inner, 52.0f, 16.0f, 28.0f, 36.0f);

    if (r->eff_tex) {
        dash_draw_texture(g, r->eff_tex, plot.x, plot.y, plot.w, plot.h, 1, dash_rgba_f(1.0f, 1.0f, 1.0f, 1.0f));
    }
    dash_draw_plot_grid(g, plot, 0.0f, n_max, 4, 0.0f, t_max, 5,
                        dash_i18n_get(&st->i18n, "g08.x"), dash_i18n_get(&st->i18n, "g08.y"), 0);

    dash_gfx_clip_push(g, plot);
    /* Analytical full-load torque envelope (Amber dashed) */
    for (k = 0; k < (int)DASH_EFF_MAP_W; ++k) {
        float rpm = ((float)k / (float)(DASH_EFF_MAP_W - 1)) * n_max;
        xs[k] = map_x(plot, rpm, 0.0f, n_max);
        ys[k] = map_y(plot, v->eff_env_torque[k], 0.0f, t_max);
    }
    dash_draw_polyline_dashed(g, xs, ys, (int)DASH_EFF_MAP_W, 2.4f, 8.0f, 4.0f, DASH_COL_AMBER);

    /* Glowing live operating point trail */
    if (v->eff_trail_count >= 2) {
        float tr[DASH_TRAIL_LEN], tt[DASH_TRAIL_LEN];
        float txs[DASH_TRAIL_LEN], tys[DASH_TRAIL_LEN];
        int n = v->eff_trail_count;
        unpack_ring(v->eff_trail_rpm, (int)DASH_TRAIL_LEN, v->eff_trail_head, n, tr);
        unpack_ring(v->eff_trail_te,  (int)DASH_TRAIL_LEN, v->eff_trail_head, n, tt);
        for (k = 0; k < n; ++k) {
            txs[k] = map_x(plot, tr[k], 0.0f, n_max);
            tys[k] = map_y(plot, tt[k], 0.0f, t_max);
        }
        dash_draw_polyline_glow(g, txs, tys, n, dash_gfx_px(g, 2.2f), DASH_COL_CYAN);
    }

    /* Crisp glowing reticle + white AA ring on live (rpm, Te) point */
    {
        float ox = map_x(plot, fabsf(v->rpm), 0.0f, n_max);
        float oy = map_y(plot, fabsf(v->te_nm), 0.0f, t_max);
        float rr = dash_gfx_px(g, 8.5f);
        float rx[25], ry[25];
        dash_draw_glow_dot(g, ox, oy, dash_gfx_px(g, 4.8f), dash_gfx_px(g, 15.0f), DASH_COL_CYAN);
        for (k = 0; k <= 24; ++k) {
            float ang = ((float)k / 24.0f) * DASH_PLT_2PI;
            rx[k] = ox + rr * cosf(ang);
            ry[k] = oy + rr * sinf(ang);
        }
        dash_draw_polyline(g, rx, ry, 25, 1.8f, dash_hex(0xFFFFFFu, 0.95f));
        dash_draw_glow_dot(g, ox, oy, dash_gfx_px(g, 2.2f), dash_gfx_px(g, 4.0f), dash_hex(0xFFFFFFu, 1.0f));
    }
    dash_gfx_clip_pop(g);

    /* Right color legend bar (60% .. 97%) */
    {
        float bx = plot.x + plot.w + dash_gfx_px(g, 6.0f);
        float bw = dash_gfx_px(g, 12.0f);
        dash_draw_rect_grad_v(g, bx, plot.y, bw, plot.h * 0.5f, DASH_COL_AMBER, DASH_COL_TEAL);
        dash_draw_rect_grad_v(g, bx, plot.y + plot.h * 0.5f, bw, plot.h * 0.5f, DASH_COL_TEAL, dash_hex(0x1E3A8Au, 1.0f));
        dash_draw_round_rect_outline(g, bx, plot.y, bw, plot.h, dash_gfx_px(g, 3.0f), 1.0f, DASH_COL_BORDER);
    }
}

/* ============================================================================
 * VIS-09: Live float64 Validation (16 px Subplot Gap + Glowing PL Trace)
 * ============================================================================ */
static void render_g09_f64_val(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    const DashValResult *vr = &v->val_res;
    char metric[96];
    DashRect inner, p_tr, p_res;
    float xs[DASH_VAL_MAX_SAMPLES], y1[DASH_VAL_MAX_SAMPLES], y2[DASH_VAL_MAX_SAMPLES];
    int i, n = vr->count;
    float f_lbl = dash_gfx_px(g, 14.0f);
    float tmax = (n > 1) ? vr->t_ms[n - 1] : 5.0f;

    snprintf(metric, sizeof(metric), "RMS=%.2fA • Max=%.2f%% • %s",
             vr->rms_err_a, vr->max_err_pct,
             vr->pass_val01 ? dash_i18n_get(&st->i18n, "g09.pass")
                            : dash_i18n_get(&st->i18n, "g09.fail"));
    inner = dash_draw_card(g, outer, vr->pass_val01 ? DASH_COL_TEAL : DASH_COL_CRIMSON,
                           dash_i18n_get(&st->i18n, "g09.title"),
                           dash_i18n_get(&st->i18n, "tag.calc"), metric);

    {
        float left = dash_gfx_px(g, 50.0f);
        float right = dash_gfx_px(g, 10.0f);
        float top = dash_gfx_px(g, 18.0f);
        float bot = dash_gfx_px(g, 32.0f);
        float gap = dash_gfx_px(g, 16.0f);
        float avail = inner.h - top - bot - gap;
        if (avail < 40.0f) avail = 40.0f;
        p_tr.x = inner.x + left; p_tr.w = inner.w - left - right;
        p_tr.y = inner.y + top;  p_tr.h = avail * 0.60f;
        p_res.x = p_tr.x; p_res.w = p_tr.w;
        p_res.y = p_tr.y + p_tr.h + gap; p_res.h = avail * 0.40f;
    }

    dash_draw_plot_grid(g, p_tr,  0.0f, tmax, 4, -100.0f, 300.0f, 4, NULL, dash_i18n_get(&st->i18n, "g09.y"), 0);
    dash_draw_plot_grid(g, p_res, 0.0f, tmax, 4, -6.0f, 6.0f, 2,
                        dash_i18n_get(&st->i18n, "g09.x"), dash_i18n_get(&st->i18n, "g09.y_res"), 0);

    if (n >= 2) {
        for (i = 0; i < n; ++i) {
            xs[i] = map_x(p_tr, vr->t_ms[i], 0.0f, tmax);
            y1[i] = map_y(p_tr, vr->iq_pl[i],  -100.0f, 300.0f);
            y2[i] = map_y(p_tr, vr->iq_f64[i], -100.0f, 300.0f);
        }
        dash_gfx_clip_push(g, p_tr);
        dash_draw_polyline_glow(g, xs, y1, n, dash_gfx_px(g, 2.4f), DASH_COL_CYAN);
        dash_draw_polyline_dashed(g, xs, y2, n, 2.2f, 7.0f, 4.0f, DASH_COL_AMBER);
        dash_gfx_clip_pop(g);

        /* VAL-01 +/-1% shaded tolerance band + glowing residual curve */
        dash_gfx_clip_push(g, p_res);
        {
            float y_hi = map_y(p_res,  vr->tol_band_a, -6.0f, 6.0f);
            float y_lo = map_y(p_res, -vr->tol_band_a, -6.0f, 6.0f);
            dash_draw_rect(g, p_res.x, y_hi, p_res.w, y_lo - y_hi, dash_hex(0x2DD4BFu, 0.14f));
            dash_draw_line_dashed(g, p_res.x, y_hi, p_res.x + p_res.w, y_hi, 1.5f, 6.0f, 4.0f, DASH_COL_TEAL);
            dash_draw_line_dashed(g, p_res.x, y_lo, p_res.x + p_res.w, y_lo, 1.5f, 6.0f, 4.0f, DASH_COL_TEAL);
        }
        for (i = 0; i < n; ++i) {
            y1[i] = map_y(p_res, vr->res_iq[i], -6.0f, 6.0f);
        }
        dash_draw_polyline_glow(g, xs, y1, n, dash_gfx_px(g, 2.2f),
                                vr->pass_val01 ? DASH_COL_CYAN : DASH_COL_CRIMSON);
        dash_gfx_clip_pop(g);
    }

    dash_draw_text(g, p_tr.x + dash_gfx_px(g, 80.0f), inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_CYAN,
                   dash_i18n_get(&st->i18n, "g09.pl"));
    dash_draw_text(g, p_tr.x + dash_gfx_px(g, 175.0f), inner.y + dash_gfx_px(g, 1.0f), f_lbl, DASH_COL_AMBER,
                   dash_i18n_get(&st->i18n, "g09.f64"));
}

/* ============================================================================
 * VIS-10: Performance & Determinism (Rounded PL Util Bars + 40% NFR-07 Mark)
 * ============================================================================ */
static void render_g10_perf_det(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    char metric[96];
    DashRect inner, p_hist, p_side;
    float f_lbl = dash_gfx_px(g, 13.5f);
    uint32_t total_misses = v->hist_misses[0] + v->hist_misses[1] + v->hist_misses[2];
    int id, b;

    snprintf(metric, sizeof(metric), "INA260=%.2fW • %s=%u",
             v->ina260_power_w, dash_i18n_get(&st->i18n, "g10.misses"), (unsigned)total_misses);
    inner = dash_draw_card(g, outer, total_misses == 0u ? DASH_COL_TEAL : DASH_COL_CRIMSON,
                           dash_i18n_get(&st->i18n, "g10.title"),
                           dash_i18n_get(&st->i18n, "tag.meas"), metric);

    p_hist.x = inner.x + dash_gfx_px(g, 48.0f);
    p_hist.y = inner.y + dash_gfx_px(g, 16.0f);
    p_hist.w = inner.w * 0.64f - dash_gfx_px(g, 52.0f);
    p_hist.h = inner.h - dash_gfx_px(g, 46.0f);

    p_side.x = p_hist.x + p_hist.w + dash_gfx_px(g, 14.0f);
    p_side.y = p_hist.y;
    p_side.w = (inner.x + inner.w) - p_side.x - dash_gfx_px(g, 4.0f);
    p_side.h = p_hist.h;

    /* Log-axis hardware latency histograms (0.1 us .. 120 us) */
    dash_draw_plot_grid(g, p_hist, 0.1f, 120.0f, 4, 0.0f, 100.0f, 4,
                        dash_i18n_get(&st->i18n, "g10.x"), dash_i18n_get(&st->i18n, "g10.y"), 1);

    dash_gfx_clip_push(g, p_hist);
    {
        DashColor hcols[3] = { DASH_COL_TEAL, DASH_COL_AMBER, DASH_COL_CYAN };
        for (id = 0; id < 3; ++id) {
            uint32_t max_bin = 1u;
            float dl_x;
            for (b = 0; b < (int)ODE_HIST_NUM_BINS; ++b) {
                if (v->hist_bins[id][b] > max_bin) max_bin = v->hist_bins[id][b];
            }
            for (b = 0; b < (int)ODE_HIST_NUM_BINS; ++b) {
                float t0, t1, x0, x1, bh, w_bar;
                DashColor bc;
                if (v->hist_bins[id][b] == 0u) continue;
                t0 = fmaxf((float)ODE_CYCLES_TO_US_F(ode_hist_bin_lo_cycles((uint32_t)b)), 0.1f);
                t1 = fmaxf((float)ODE_CYCLES_TO_US_F(ode_hist_bin_hi_cycles((uint32_t)b) + 1u), 0.12f);
                x0 = map_x_log(p_hist, t0, 0.1f, 120.0f);
                x1 = map_x_log(p_hist, t1, 0.1f, 120.0f);
                bh = ((float)v->hist_bins[id][b] / (float)max_bin) * (p_hist.h * 0.90f);
                w_bar = fmaxf(x1 - x0 - 1.0f, 2.5f);
                bc = dash_rgba_f(hcols[id].r, hcols[id].g, hcols[id].b, 0.78f);
                dash_draw_round_rect(g, x0, p_hist.y + p_hist.h - bh, w_bar, bh,
                                     fminf(w_bar * 0.45f, 3.0f), bc);
            }
            dl_x = map_x_log(p_hist, v->hist_deadline_us[id], 0.1f, 120.0f);
            dash_draw_line_dashed(g, dl_x, p_hist.y, dl_x, p_hist.y + p_hist.h, 2.0f, 6.0f, 4.0f, DASH_COL_CRIMSON);
        }
    }
    dash_gfx_clip_pop(g);

    /* Right panel: Rounded PL LUT/DSP/BRAM utilization bars with 40% NFR-07 budget tick */
    dash_draw_round_rect(g, p_side.x, p_side.y, p_side.w, p_side.h, dash_gfx_px(g, 8.0f), dash_hex(0x0E1016u, 0.92f));
    dash_draw_round_rect_outline(g, p_side.x, p_side.y, p_side.w, p_side.h, dash_gfx_px(g, 8.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
    {
        float pad = dash_gfx_px(g, 8.0f);
        float y = p_side.y + pad;
        float bw = p_side.w - 2.0f * pad;
        float bh = dash_gfx_px(g, 9.0f);
        const char *u_lbl[3] = { "PL CLB LUT", "PL DSP48E2", "PL BRAM36" };
        float u_val[3];
        DashColor u_col[3] = { DASH_COL_CYAN, DASH_COL_AMBER, DASH_COL_VIOLET };
        char line[80];
        u_val[0] = v->pl_lut_pct;
        u_val[1] = v->pl_dsp_pct;
        u_val[2] = v->pl_bram_pct;

        dash_draw_text(g, p_side.x + pad, y, f_lbl, DASH_COL_MUTED, dash_i18n_get(&st->i18n, "g10.util"));
        dash_draw_text_right(g, p_side.x + p_side.w - pad, y, dash_gfx_px(g, 11.5f), DASH_COL_AMBER, "40% NFR-07");
        y += dash_gfx_px(g, 18.0f);

        for (id = 0; id < 3; ++id) {
            float fill_w = bw * clampf_p(u_val[id] * 0.01f, 0.0f, 1.0f);
            float tick40 = p_side.x + pad + bw * 0.40f;
            snprintf(line, sizeof(line), "%.1f%%", u_val[id]);
            dash_draw_text(g, p_side.x + pad, y, f_lbl, u_col[id], u_lbl[id]);
            dash_draw_text_right(g, p_side.x + p_side.w - pad, y, f_lbl, DASH_COL_TEXT, line);
            y += dash_gfx_px(g, 16.0f);

            dash_draw_round_rect(g, p_side.x + pad, y, bw, bh, bh * 0.5f, DASH_COL_GRID);
            if (fill_w > 2.0f) {
                dash_draw_round_rect(g, p_side.x + pad, y, fill_w, bh, bh * 0.5f, u_col[id]);
            }
            /* 40% NFR-07 utilization budget tick mark */
            dash_draw_rect(g, tick40, y - dash_gfx_px(g, 2.0f), dash_gfx_px(g, 2.0f),
                           bh + dash_gfx_px(g, 4.0f), DASH_COL_AMBER);
            y += bh + dash_gfx_px(g, 8.0f);
        }

        /* Crisp p50 / p99 / miss summary cards */
        y += dash_gfx_px(g, 3.0f);
        snprintf(line, sizeof(line), "● HIL p99 %.2f µs (≤1 µs)", v->hist_p99_us[0]);
        dash_draw_text(g, p_side.x + pad, y, f_lbl, DASH_COL_TEAL, line);
        y += dash_gfx_px(g, 17.0f);
        snprintf(line, sizeof(line), "● IRQ p99 %.2f µs (R5F)", v->hist_p99_us[1]);
        dash_draw_text(g, p_side.x + pad, y, f_lbl, DASH_COL_AMBER, line);
        y += dash_gfx_px(g, 17.0f);
        snprintf(line, sizeof(line), "● FOC p99 %.2f µs (≤50 µs)", v->hist_p99_us[2]);
        dash_draw_text(g, p_side.x + pad, y, f_lbl, DASH_COL_CYAN, line);
    }
}

/* ============================================================================
 * VIS-11: Zynq UltraScale+ XCK26 SoC Silicon Die Floorplan & Live Interconnect
 * ============================================================================ */
static void draw_soc_subengine(DashGfx *g, DashRect c, DashColor accent,
                               const char *name, const char *pill_txt,
                               const char *arch_line, float bar_frac,
                               const char *live_line) {
    float rad    = dash_gfx_px(g, 10.0f);
    float pad    = dash_gfx_px(g, 10.0f);
    float f_name = dash_gfx_px(g, 15.0f);
    float f_pill = dash_gfx_px(g, 11.5f);
    float f_sub  = dash_gfx_px(g, 12.5f);
    float pill_h = dash_gfx_px(g, 19.0f);
    float bar_h  = dash_gfx_px(g, 4.0f);

    /* Sleek frosted space-gray silicon tile with 1 px specular glass hairline */
    dash_draw_round_rect_grad_v(g, c.x, c.y, c.w, c.h, rad,
                                dash_hex(0x161922u, 0.95f), dash_hex(0x11131Au, 0.97f));
    dash_draw_round_rect_outline(g, c.x, c.y, c.w, c.h, rad, 1.0f,
                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f));

    dash_gfx_clip_push(g, c);
    {
        float lx = c.x + pad;
        float rx = c.x + c.w - pad;
        float y_top = c.y + dash_gfx_px(g, 6.0f);
        float dot_cx = lx + dash_gfx_px(g, 4.0f);
        float dot_cy = y_top + pill_h * 0.5f;

        /* Subtle glowing accent LED dot + pure white IP block title */
        dash_draw_glow_dot(g, dot_cx, dot_cy, dash_gfx_px(g, 3.0f), dash_gfx_px(g, 8.5f), accent);
        dash_draw_text(g, lx + dash_gfx_px(g, 13.0f), y_top + (pill_h - f_name) * 0.5f,
                       f_name, dash_hex(0xF5F5F7u, 1.0f), name);

        /* Minimal monochrome frosted spec capsule */
        draw_capsule_right(g, rx, y_top, pill_h, f_pill,
                           dash_rgba_f(1.0f, 1.0f, 1.0f, 0.06f),
                           dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f),
                           dash_hex(0xA1A1AAu, 1.0f), 0, accent, pill_txt);

        if (c.h >= dash_gfx_px(g, 68.0f)) {
            float y_arch = y_top + pill_h + dash_gfx_px(g, 4.0f);
            float y_bar  = c.y + c.h - dash_gfx_px(g, 24.0f);
            float y_live = c.y + c.h - dash_gfx_px(g, 16.5f);
            float bw = rx - lx;
            float fw = bw * clampf_p(bar_frac, 0.02f, 1.0f);

            if (c.h >= dash_gfx_px(g, 82.0f)) {
                dash_draw_text(g, lx, y_arch, f_sub, dash_hex(0x8E8E98u, 1.0f), arch_line);
            }
            dash_draw_round_rect(g, lx, y_bar, bw, bar_h, bar_h * 0.5f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
            dash_draw_round_rect(g, lx, y_bar, fw, bar_h, bar_h * 0.5f, accent);
            dash_draw_text(g, lx, y_live, f_sub, dash_hex(0xD1D1D6u, 1.0f), live_line);
        } else {
            dash_draw_text(g, lx, c.y + c.h - f_sub - dash_gfx_px(g, 4.0f),
                           f_sub, dash_hex(0xD1D1D6u, 1.0f), live_line);
        }
    }
    dash_gfx_clip_pop(g);
}

static void render_g11_xray(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    char hdr_metric[96];
    DashRect inner, pl_die, bus_sp, ps_die;
    float die_rad   = dash_gfx_px(g, 12.0f);
    float die_hdr_h = dash_gfx_px(g, 28.0f);
    float pad       = dash_gfx_px(g, 8.0f);
    float f_die     = dash_gfx_px(g, 14.0f);
    float f_spec    = dash_gfx_px(g, 12.0f);
    float t_anim    = (float)(st->frozen ? v->sim_time_s : v->wall_time_s);
    DashColor azure = dash_hex(0x2997FFu, 1.0f);
    int i;

    snprintf(hdr_metric, sizeof(hdr_metric), "XCK26-SFVC784-2LV-C • INA260 %.2f W", v->ina260_power_w);
    inner = dash_draw_card(g, outer, azure,
                           dash_i18n_get(&st->i18n, "g11.title"),
                           dash_i18n_get(&st->i18n, "tag.meas"), hdr_metric);

    /* Whisper-subtle silicon wafer vertical grid hairlines */
    for (i = 1; i < 12; ++i) {
        float gx = inner.x + ((float)i / 12.0f) * inner.w;
        dash_draw_rect(g, gx, inner.y, 1.0f, inner.h, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.025f));
    }

    /* Floorplan split: Left 44% PL FPGA Fabric | Center 12% AXI Spine | Right 44% PS MPSoC */
    pl_die.x = inner.x;
    pl_die.y = inner.y + dash_gfx_px(g, 2.0f);
    pl_die.w = inner.w * 0.44f;
    pl_die.h = inner.h - dash_gfx_px(g, 4.0f);

    bus_sp.x = pl_die.x + pl_die.w;
    bus_sp.y = pl_die.y;
    bus_sp.w = inner.w * 0.12f;
    bus_sp.h = pl_die.h;

    ps_die.x = bus_sp.x + bus_sp.w;
    ps_die.y = pl_die.y;
    ps_die.w = (inner.x + inner.w) - ps_die.x;
    ps_die.h = pl_die.h;

    /* ---------------- LEFT DIE: PL · FPGA FABRIC ---------------- */
    dash_draw_round_rect_grad_v(g, pl_die.x, pl_die.y, pl_die.w, pl_die.h, die_rad,
                                dash_hex(0x11131Au, 0.94f), dash_hex(0x0B0D12u, 0.96f));
    dash_draw_round_rect_outline(g, pl_die.x, pl_die.y, pl_die.w, pl_die.h, die_rad, 1.0f,
                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f));
    dash_gfx_clip_push(g, pl_die);
    {
        char pl_spec[128];
        float cy0 = pl_die.y + die_hdr_h + dash_gfx_px(g, 5.0f);
        float ch  = (pl_die.h - die_hdr_h - 3.0f * pad - dash_gfx_px(g, 5.0f)) / 3.0f;
        float cw  = pl_die.w - 2.0f * pad;
        char live_s[128];
        float nn_us = (v->nn_latency_us > 0.05f) ? v->nn_latency_us : 0.518f;

        dash_draw_glow_dot(g, pl_die.x + pad + dash_gfx_px(g, 5.0f), pl_die.y + die_hdr_h * 0.5f,
                           dash_gfx_px(g, 3.0f), dash_gfx_px(g, 8.5f), DASH_COL_TEAL);
        dash_draw_text(g, pl_die.x + pad + dash_gfx_px(g, 15.0f), pl_die.y + (die_hdr_h - f_die) * 0.5f,
                       f_die, dash_hex(0xF5F5F7u, 1.0f), dash_i18n_get(&st->i18n, "g11.die_pl"));
        snprintf(pl_spec, sizeof(pl_spec), "142.857 MHz · %.1f%% LUT · %.1f%% DSP · +0.087 ns",
                 v->pl_lut_pct, v->pl_dsp_pct);
        if (pl_die.w > dash_gfx_px(g, 520.0f)) {
            dash_draw_text_right(g, pl_die.x + pl_die.w - pad, pl_die.y + (die_hdr_h - f_spec) * 0.5f,
                                 f_spec, dash_hex(0x9898A2u, 1.0f), pl_spec);
        }
        dash_draw_rect(g, pl_die.x + pad, pl_die.y + die_hdr_h, cw, 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.07f));

        /* 1. ode_hil_plant */
        snprintf(live_s, sizeof(live_s), "p50/p99/max %.2f/%.2f/%.2f µs · %u Miss · #%u",
                 v->hist_p50_us[0], v->hist_p99_us[0], v->hist_max_us[0],
                 (unsigned)v->hist_misses[0], (unsigned)v->hil_step_count);
        draw_soc_subengine(g, (DashRect){ pl_die.x + pad, cy0, cw, ch }, DASH_COL_TEAL,
                           "ode_hil_plant", "1.000 MHz · 7 ns PWM",
                           "RK2 IPMSM HIL + 6-Sw SiC Inverter + SIM-13 Fast-OCP",
                           v->eng_load_pct[0] * 0.01f, live_s);

        /* 2. ode_nn_temp */
        snprintf(live_s, sizeof(live_s), "T_mag %.1f °C · Derate %.0f%% · %.3f µs (74–97 cyc)",
                 v->t_mag_nn_c, v->derate_scale * 100.0f, nn_us);
        draw_soc_subengine(g, (DashRect){ pl_die.x + pad, cy0 + ch + pad, cw, ch },
                           v->derate_active ? DASH_COL_CORAL : DASH_COL_AMBER,
                           "ode_nn_temp", "518 ns · 16→24→16→2",
                           "Fixed-Point Q16.16 Rotor Magnet MLP + NN-08 Derate",
                           clampf_p((v->t_mag_nn_c - 20.0f) / 150.0f, 0.05f, 1.0f), live_s);

        /* 3. ode_timebase64 + 16 KB Dual-Port BRAM */
        snprintf(live_s, sizeof(live_s), "BRAM %.1f%% · 3×64-bin Hist · 150 µs WDG · 0 B DDR Jitter",
                 v->pl_bram_pct);
        draw_soc_subengine(g, (DashRect){ pl_die.x + pad, cy0 + 2.0f * (ch + pad), cw, ch }, azure,
                           "ode_timebase64 + 16 KB BRAM", "7 ns Clock · 0 B DDR",
                           "64-bit Master Counter · True Dual-Port Lock-Free SPSC",
                           v->pl_bram_pct * 0.01f, live_s);
    }
    dash_gfx_clip_pop(g);

    /* ---------------- RIGHT DIE: PS · PROCESSING SYSTEM ---------------- */
    dash_draw_round_rect_grad_v(g, ps_die.x, ps_die.y, ps_die.w, ps_die.h, die_rad,
                                dash_hex(0x11131Au, 0.94f), dash_hex(0x0B0D12u, 0.96f));
    dash_draw_round_rect_outline(g, ps_die.x, ps_die.y, ps_die.w, ps_die.h, die_rad, 1.0f,
                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f));
    dash_gfx_clip_push(g, ps_die);
    {
        float cy0 = ps_die.y + die_hdr_h + dash_gfx_px(g, 5.0f);
        float ch  = (ps_die.h - die_hdr_h - 3.0f * pad - dash_gfx_px(g, 5.0f)) / 3.0f;
        float cw  = ps_die.w - 2.0f * pad;
        char live_s[128];
        uint32_t r5_miss = v->hist_misses[1] + v->hist_misses[2];

        dash_draw_glow_dot(g, ps_die.x + pad + dash_gfx_px(g, 5.0f), ps_die.y + die_hdr_h * 0.5f,
                           dash_gfx_px(g, 3.0f), dash_gfx_px(g, 8.5f), azure);
        dash_draw_text(g, ps_die.x + pad + dash_gfx_px(g, 15.0f), ps_die.y + (die_hdr_h - f_die) * 0.5f,
                       f_die, dash_hex(0xF5F5F7u, 1.0f), dash_i18n_get(&st->i18n, "g11.die_ps"));
        if (ps_die.w > dash_gfx_px(g, 500.0f)) {
            dash_draw_text_right(g, ps_die.x + ps_die.w - pad, ps_die.y + (die_hdr_h - f_spec) * 0.5f,
                                 f_spec, dash_hex(0x9898A2u, 1.0f), "Zynq UltraScale+ MPSoC · LPD + FPD");
        }
        dash_draw_rect(g, ps_die.x + pad, ps_die.y + die_hdr_h, cw, 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.07f));

        /* 1. RPU Cortex-R5F_0 */
        snprintf(live_s, sizeof(live_s), "Load %.1f%% · p50/p99/max %.1f/%.1f/%.1f µs · %u Miss",
                 v->eng_load_pct[1], v->hist_p50_us[2], v->hist_p99_us[2], v->hist_max_us[2], (unsigned)r5_miss);
        draw_soc_subengine(g, (DashRect){ ps_die.x + pad, cy0, cw, ch }, azure,
                           "RPU Cortex-R5F_0", "381.1 MHz · ATCM/BTCM",
                           "20.000 kHz Bare-Metal FOC + HFI Lock-In PLL · 0 B DDR",
                           v->eng_load_pct[1] * 0.01f, live_s);

        /* 2. APU Quad Cortex-A53 */
        snprintf(live_s, sizeof(live_s), "Load %.1f%% · p50/p99 %.0f/%.0f µs · f64 Err %.2f%%",
                 v->eng_load_pct[2], v->eng_p50_us[2], v->eng_p99_us[2], v->val_res.max_err_pct);
        draw_soc_subengine(g, (DashRect){ ps_die.x + pad, cy0 + ch + pad, cw, ch }, DASH_COL_AMBER,
                           "APU Quad Cortex-A53", "1.333 GHz · SMP Linux",
                           "1 kHz Vehicle/ACC · 4096-pt Hann FFT · Welch H1 · f64 Val",
                           v->eng_load_pct[2] * 0.01f, live_s);

        /* 3. GPU Arm Mali-400 MP2 */
        snprintf(live_s, sizeof(live_s), "Load %.0f%% · %.1f ms/frm · INA260 %.2f W",
                 v->eng_load_pct[3], v->eng_p50_us[3] * 0.001f, v->ina260_power_w);
        draw_soc_subengine(g, (DashRect){ ps_die.x + pad, cy0 + 2.0f * (ch + pad), cw, ch }, DASH_COL_VIOLET,
                           "GPU Arm Mali-400 MP2", "OpenGL ES 2.0 · DRM/KMS",
                           "1080p/720p 3D Digital Twin + 12 Live Instruments · GBM",
                           v->eng_load_pct[3] * 0.01f, live_s);
    }
    dash_gfx_clip_pop(g);

    /* ---------------- CENTER SPINE: SUBTLE ORTHOGONAL AXI INTERCONNECT ---------------- */
    {
        static const char *CH_NAMES[4] = {
            "LPD 20k IRQ",
            "16K BRAM SPSC",
            "128b HP2 DMA",
            "FPD UIO / GBM"
        };
        DashColor ch_cols[4] = { azure, DASH_COL_AMBER, DASH_COL_TEAL, DASH_COL_VIOLET };
        float bws[4];
        int dirs[4] = { 1, 0, 1, -1 }; /* +1: PL->PS, 0: bidir, -1: PS->PL/GPU */
        float x0 = bus_sp.x + dash_gfx_px(g, 2.0f);
        float x1 = bus_sp.x + bus_sp.w - dash_gfx_px(g, 2.0f);
        float cx = bus_sp.x + bus_sp.w * 0.5f;
        float spine_w = dash_gfx_px(g, 4.0f);
        float f_bus = dash_gfx_px(g, 11.0f);
        int c;

        bws[0] = v->link_bw_mbs[0];
        bws[1] = v->link_bw_mbs[1];
        bws[2] = v->link_bw_mbs[2];
        bws[3] = v->link_bw_mbs[4];

        /* Subtle frosted vertical AXI crossbar spine */
        dash_draw_round_rect(g, cx - spine_w * 0.5f, bus_sp.y + die_hdr_h,
                             spine_w, bus_sp.h - die_hdr_h - dash_gfx_px(g, 6.0f),
                             spine_w * 0.5f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.05f));
        dash_draw_text_center(g, cx, bus_sp.y + (die_hdr_h - f_bus) * 0.5f,
                              f_bus, dash_hex(0x8E8E98u, 1.0f), "AXI4 BUS");

        for (c = 0; c < 4; ++c) {
            float frac_y = 0.21f + (float)c * 0.23f;
            float y = bus_sp.y + die_hdr_h + (bus_sp.h - die_hdr_h) * frac_y;
            float pill_h = dash_gfx_px(g, 16.0f);
            char bw_s[48];
            int p;

            /* Subtle rgba(255,255,255,0.14) orthogonal interconnect trace + terminal pads */
            dash_draw_line(g, x0, y, x1, y, 2.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.14f));
            dash_draw_glow_dot(g, x0, y, dash_gfx_px(g, 2.0f), dash_gfx_px(g, 4.5f), dash_rgba_f(1.0f, 1.0f, 1.0f, 0.35f));
            dash_draw_glow_dot(g, x1, y, dash_gfx_px(g, 2.0f), dash_gfx_px(g, 4.5f), dash_rgba_f(1.0f, 1.0f, 1.0f, 0.35f));

            /* Animated glowing data-packet dots traveling along bus */
            for (p = 0; p < 2; ++p) {
                float u = fmodf(t_anim * (1.15f + 0.25f * (float)c) + (float)p * 0.5f, 1.0f);
                float px;
                if (u < 0.0f) u += 1.0f;
                if (dirs[c] < 0 || (dirs[c] == 0 && p == 1)) u = 1.0f - u;
                px = x0 + u * (x1 - x0);
                dash_draw_glow_dot(g, px, y, dash_gfx_px(g, 3.0f), dash_gfx_px(g, 9.0f), ch_cols[c]);
            }

            /* Channel micro-label above + frosted MB/s capsule below */
            dash_draw_text_center(g, cx, y - f_bus - dash_gfx_px(g, 4.0f),
                                  f_bus, dash_hex(0x9898A2u, 1.0f), CH_NAMES[c]);
            if (bws[c] >= 10.0f) snprintf(bw_s, sizeof(bw_s), "%.0f MB/s", bws[c]);
            else snprintf(bw_s, sizeof(bw_s), "%.2f MB/s", bws[c]);

            {
                float pw = measure_capsule_w(g, f_bus, 0, bw_s);
                draw_capsule(g, cx - pw * 0.5f, y + dash_gfx_px(g, 4.0f), pill_h, f_bus,
                             dash_hex(0x14171Fu, 0.92f),
                             dash_rgba_f(1.0f, 1.0f, 1.0f, 0.10f),
                             dash_hex(0xE5E5EAu, 1.0f), 0, ch_cols[c], bw_s);
            }
        }
    }
}

/* ============================================================================
 * VIS-12 Timescale Ladder + VIS-20 Continuous 10 s -> 10 ns Timescale Zoom
 * ============================================================================ */
static void render_g12_timescale(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, DashRect outer) {
    static const char *RUNG_NAMES[8] = {
        "PL PWM Edge (7 ns)",
        "PL HIL Step (1 µs)",
        "PL NN Infer (1 µs)",
        "R5F FOC ISR (50 µs)",
        "A53 Vehicle (1 ms)",
        "ACC Radar (50 ms)",
        "Mali GPU (40 ms)",
        "Thermal Tau (10 s)"
    };
    static const float RUNG_LOG10_S[8] = { -8.155f, -6.0f, -6.0f, -4.301f, -3.0f, -1.301f, -1.398f, 1.0f };
    char decade_buf[48];
    char metric[96];
    DashRect inner, p_lad, p_zoom;
    float f_lbl = dash_gfx_px(g, 13.5f);
    int i;

    dash_zoom_decade_label(st->ctrl.zoom_log10_s, decade_buf, sizeof(decade_buf));
    snprintf(metric, sizeof(metric), "%s: %s", dash_i18n_get(&st->i18n, "g12.decade"), decade_buf);
    inner = dash_draw_card(g, outer, DASH_COL_AMBER,
                           dash_i18n_get(&st->i18n, "g12.title"),
                           dash_i18n_get(&st->i18n, "tag.meas"), metric);

    p_lad.x = inner.x + dash_gfx_px(g, 175.0f);
    p_lad.y = inner.y + dash_gfx_px(g, 12.0f);
    p_lad.w = inner.w - dash_gfx_px(g, 185.0f);
    p_lad.h = inner.h * 0.72f - dash_gfx_px(g, 16.0f);

    p_zoom.x = inner.x + dash_gfx_px(g, 10.0f);
    p_zoom.y = p_lad.y + p_lad.h + dash_gfx_px(g, 24.0f);
    p_zoom.w = inner.w - dash_gfx_px(g, 20.0f);
    p_zoom.h = (inner.y + inner.h) - p_zoom.y - dash_gfx_px(g, 6.0f);

    /* Logarithmic 11-decade rounded background (-8.5 .. +1.5 -> 3 ns .. 30 s) */
    dash_draw_round_rect(g, p_lad.x, p_lad.y, p_lad.w, p_lad.h, dash_gfx_px(g, 8.0f), dash_hex(0x0E1016u, 0.92f));
    dash_draw_round_rect_outline(g, p_lad.x, p_lad.y, p_lad.w, p_lad.h, dash_gfx_px(g, 8.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
    for (i = -8; i <= 1; ++i) {
        float px = map_x(p_lad, (float)i, -8.5f, 1.5f);
        char dec[24];
        dash_draw_rect(g, px, p_lad.y, 1.0f, p_lad.h, DASH_COL_GRID);
        if (i >= 0) snprintf(dec, sizeof(dec), "%ds", (i == 0) ? 1 : 10);
        else if (i >= -3) snprintf(dec, sizeof(dec), "%dms", (int)powf(10.0f, (float)(i + 3)));
        else if (i >= -6) snprintf(dec, sizeof(dec), "%dµs", (int)powf(10.0f, (float)(i + 6)));
        else snprintf(dec, sizeof(dec), "%dns", (int)powf(10.0f, (float)(i + 9)));
        dash_draw_text_center(g, px, p_lad.y + p_lad.h + 2.0f, f_lbl, DASH_COL_MUTED, dec);
    }

    /* Active VIS-20 Zoom Cursor Band */
    {
        float zx = map_x(p_lad, st->ctrl.zoom_log10_s, -8.5f, 1.5f);
        float zw = p_lad.w * 0.08f;
        dash_draw_rect(g, zx - 0.5f * zw, p_lad.y + 1.0f, zw, p_lad.h - 2.0f, dash_hex(0xF59E0Bu, 0.14f));
        dash_draw_line(g, zx, p_lad.y, zx, p_lad.y + p_lad.h, 2.0f, DASH_COL_AMBER);
    }

    /* Ladder rungs: glowing anchor + rounded budget/jitter bar */
    {
        float rh = p_lad.h / 8.0f;
        for (i = 0; i < 8; ++i) {
            float ry = p_lad.y + (float)i * rh + rh * 0.24f;
            float rx = map_x(p_lad, RUNG_LOG10_S[i], -8.5f, 1.5f);
            float ratio = clampf_p(v->ladder_meas_jitter_us[i] / fmaxf(v->ladder_budget_us[i], 1e-6f), 0.04f, 1.0f);
            float bar_w = dash_gfx_px(g, 84.0f);
            float bar_h = fmaxf(rh * 0.44f, dash_gfx_px(g, 5.0f));
            dash_draw_text_right(g, p_lad.x - dash_gfx_px(g, 8.0f), ry - 2.0f, f_lbl, DASH_COL_TEXT, RUNG_NAMES[i]);
            dash_draw_glow_dot(g, rx, ry + bar_h * 0.5f, dash_gfx_px(g, 3.4f), dash_gfx_px(g, 8.0f), DASH_COL_CYAN);
            dash_draw_round_rect(g, rx + 8.0f, ry, bar_w, bar_h, bar_h * 0.5f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
            dash_draw_round_rect(g, rx + 8.0f, ry, bar_w * ratio, bar_h, bar_h * 0.5f,
                                 ratio < 0.7f ? DASH_COL_TEAL : DASH_COL_CORAL);
        }
    }

    /* VIS-20 Continuous Rounded Zoom Slider & Active Decade Capsule */
    dash_draw_round_rect(g, p_zoom.x, p_zoom.y, p_zoom.w, p_zoom.h, dash_gfx_px(g, 8.0f), dash_hex(0x12141Cu, 0.94f));
    dash_draw_round_rect_outline(g, p_zoom.x, p_zoom.y, p_zoom.w, p_zoom.h, dash_gfx_px(g, 8.0f), 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f));
    {
        float sy = p_zoom.y + p_zoom.h * 0.5f;
        float sx0 = p_zoom.x + dash_gfx_px(g, 190.0f);
        float sx1 = p_zoom.x + p_zoom.w - dash_gfx_px(g, 140.0f);
        float frac = (st->ctrl.zoom_log10_s - (-8.0f)) / (1.0f - (-8.0f));
        float kx = sx0 + clampf_p(frac, 0.0f, 1.0f) * fmaxf(sx1 - sx0, 20.0f);
        float th = dash_gfx_px(g, 4.5f);

        dash_draw_text(g, p_zoom.x + dash_gfx_px(g, 12.0f), sy - f_lbl * 0.5f,
                       f_lbl, dash_hex(0xE5E5EAu, 1.0f), "VIS-20 ZOOM (10ns ↔ 10s)");
        if (sx1 > sx0 + 10.0f) {
            dash_draw_round_rect(g, sx0, sy - th * 0.5f, sx1 - sx0, th, th * 0.5f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f));
            if (kx - sx0 > 2.0f) {
                dash_draw_round_rect(g, sx0, sy - th * 0.5f, kx - sx0, th, th * 0.5f, DASH_COL_AMBER);
            }
            dash_draw_glow_dot(g, kx, sy, dash_gfx_px(g, 4.8f), dash_gfx_px(g, 12.0f), DASH_COL_AMBER);
        }
        draw_capsule_right(g, p_zoom.x + p_zoom.w - dash_gfx_px(g, 10.0f), sy - dash_gfx_px(g, 11.0f),
                           dash_gfx_px(g, 22.0f), dash_gfx_px(g, 13.0f),
                           dash_rgba_f(1.0f, 1.0f, 1.0f, 0.07f),
                           dash_rgba_f(1.0f, 1.0f, 1.0f, 0.12f),
                           DASH_COL_AMBER, 0, DASH_COL_AMBER, decade_buf);
    }
}

/* Dispatch individual graph renderer */
void dash_plot_render_graph(DashRenderer *r, const OdeDashState *st,
                            DashGraphId gid, DashRect rect) {
    const OdeDashSnapshot *v = dash_state_view(st);
    if (!r || !r->initialized || !st || !v) return;

    switch (gid) {
        case DASH_G01_SCOPE:       render_g01_scope(&r->gfx, st, v, rect); break;
        case DASH_G02_IDIQ:        render_g02_idiq(&r->gfx, st, v, rect); break;
        case DASH_G03_FFT:         render_g03_fft(&r->gfx, st, v, rect); break;
        case DASH_G04_BODE:        render_g04_bode(&r->gfx, st, v, rect); break;
        case DASH_G05_SENSORLESS:  render_g05_sensorless(&r->gfx, st, v, rect); break;
        case DASH_G06_THERMAL:     render_g06_thermal(&r->gfx, st, v, rect); break;
        case DASH_G07_VEHICLE_ACC: render_g07_vehicle_acc(&r->gfx, st, v, rect); break;
        case DASH_G08_EFFICIENCY:  render_g08_efficiency(r, st, v, rect); break;
        case DASH_G09_F64_VAL:     render_g09_f64_val(&r->gfx, st, v, rect); break;
        case DASH_G10_PERF_DET:    render_g10_perf_det(&r->gfx, st, v, rect); break;
        case DASH_G11_XRAY:        render_g11_xray(&r->gfx, st, v, rect); break;
        case DASH_G12_TIMESCALE:   render_g12_timescale(&r->gfx, st, v, rect); break;
        default: break;
    }
}

/* ============================================================================
 * VIS-17 LaTeX Formula Card Overlay
 * ============================================================================ */
static void render_formula_card(DashRenderer *r, const OdeDashState *st, DashGraphId gid, DashRect rect) {
    DashGfx *g = &r->gfx;
    DashFormulaId fid = dash_graph_formula_id(gid);
    DashRect inner = dash_draw_card(g, rect, DASH_COL_AMBER,
                                    dash_i18n_get(&st->i18n, "g17.title"),
                                    dash_i18n_get(&st->i18n, "tag.ref"),
                                    dash_formula_slug(fid));
    if (r->formulas.loaded[fid] && r->formulas.tex[fid]) {
        float iw = (float)r->formulas.width[fid];
        float ih = (float)r->formulas.height[fid];
        float sc = fminf(inner.w / fmaxf(iw, 1.0f), inner.h / fmaxf(ih, 1.0f));
        float dw = iw * sc;
        float dh = ih * sc;
        float dx = inner.x + (inner.w - dw) * 0.5f;
        float dy = inner.y + (inner.h - dh) * 0.5f;
        dash_draw_texture(g, r->formulas.tex[fid], dx, dy, dw, dh, 0, dash_rgba_f(1.0f, 1.0f, 1.0f, 1.0f));
    }
}

/* ============================================================================
 * DEM-05 Interactive Live Parameter Sheet (560x640 Frosted Dark-Graphite Modal)
 * ============================================================================ */
static void render_param_menu(DashGfx *g, const OdeDashState *st, int win_w, int win_h) {
    static const char *ITEM_KEYS[DASH_MENU_ITEM_COUNT] = {
        "menu.bw_i", "menu.bw_w", "menu.extra_delay", "menu.decoupling",
        "menu.dt_comp", "menu.mtpa", "menu.fw", "menu.sensorless",
        "menu.derate", "menu.timelapse", "menu.chirp", "menu.grade",
        "menu.acc_spd", "menu.acc_hw", "menu.fault_mode", "menu.ocp_reset",
        "menu.zoom", "menu.lang"
    };
    float mw      = dash_gfx_px(g, 560.0f);
    float mh      = dash_gfx_px(g, 640.0f);
    float sheet_r = dash_gfx_px(g, 16.0f);
    float hdr_h   = dash_gfx_px(g, 46.0f);
    float pad     = dash_gfx_px(g, 14.0f);
    DashRect outer = { ((float)win_w - mw) * 0.5f, ((float)win_h - mh) * 0.5f, mw, mh };
    DashRect inner;
    float row_h;
    float f_hdr  = dash_gfx_px(g, 18.0f);
    float f_row  = dash_gfx_px(g, 16.0f);
    float f_pill = dash_gfx_px(g, 14.0f);
    int i;

    /* 0.72f neutral carbon backdrop dim + soft ambient shadow */
    dash_draw_rect(g, 0.0f, 0.0f, (float)win_w, (float)win_h, dash_hex(0x040507u, 0.72f));
    dash_draw_round_rect(g, outer.x - dash_gfx_px(g, 6.0f), outer.y - dash_gfx_px(g, 6.0f),
                         outer.w + dash_gfx_px(g, 12.0f), outer.h + dash_gfx_px(g, 12.0f),
                         sheet_r + dash_gfx_px(g, 4.0f), dash_rgba_f(0.0f, 0.0f, 0.0f, 0.45f));

    /* Frosted translucent dark-graphite sheet (r = 16 px) */
    dash_draw_round_rect_grad_v(g, outer.x, outer.y, outer.w, outer.h, sheet_r,
                                dash_hex(0x161820u, 0.95f), dash_hex(0x111319u, 0.97f));
    dash_draw_round_rect_outline(g, outer.x, outer.y, outer.w, outer.h, sheet_r, 1.0f,
                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.12f));

    /* Minimal sheet header + specular hairline divider */
    dash_draw_text(g, outer.x + pad, outer.y + (hdr_h - f_hdr) * 0.5f,
                   f_hdr, dash_hex(0xF5F5F7u, 1.0f), dash_i18n_get(&st->i18n, "menu.title"));
    draw_capsule_right(g, outer.x + outer.w - pad, outer.y + (hdr_h - dash_gfx_px(g, 24.0f)) * 0.5f,
                       dash_gfx_px(g, 24.0f), dash_gfx_px(g, 12.5f),
                       dash_rgba_f(1.0f, 1.0f, 1.0f, 0.06f),
                       dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f),
                       dash_hex(0xA1A1AAu, 1.0f), 0, DASH_COL_MUTED, "↑/↓  ←/→  [M]");
    dash_draw_rect(g, outer.x + pad, outer.y + hdr_h, outer.w - 2.0f * pad, 1.0f,
                   dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));

    inner.x = outer.x + pad;
    inner.y = outer.y + hdr_h + dash_gfx_px(g, 6.0f);
    inner.w = outer.w - 2.0f * pad;
    inner.h = outer.h - hdr_h - dash_gfx_px(g, 14.0f);
    row_h = inner.h / (float)DASH_MENU_ITEM_COUNT;

    for (i = 0; i < (int)DASH_MENU_ITEM_COUNT; ++i) {
        float ry = inner.y + (float)i * row_h;
        char val[80];
        DashColor vc = dash_hex(0xF5F5F7u, 1.0f);
        const char *on_s  = dash_i18n_get(&st->i18n, "menu.on");
        const char *off_s = dash_i18n_get(&st->i18n, "menu.off");

        if (i == st->menu_cursor) {
            float rrad = dash_gfx_px(g, 8.0f);
            dash_draw_round_rect(g, inner.x, ry + 1.0f, inner.w, row_h - 2.0f, rrad,
                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.11f));
            dash_draw_round_rect_outline(g, inner.x, ry + 1.0f, inner.w, row_h - 2.0f, rrad, 1.0f,
                                         dash_rgba_f(1.0f, 1.0f, 1.0f, 0.15f));
        }

        switch ((DashMenuItem)i) {
            case DASH_MENU_BW_CURR:      snprintf(val, sizeof(val), "%.0f Hz", st->ctrl.bw_curr_hz); break;
            case DASH_MENU_BW_SPEED:     snprintf(val, sizeof(val), "%.0f Hz", st->ctrl.bw_speed_hz); break;
            case DASH_MENU_EXTRA_DELAY:
                snprintf(val, sizeof(val), "+%d Ts", st->ctrl.extra_delay_steps);
                if (st->ctrl.extra_delay_steps > 0) vc = DASH_COL_AMBER;
                break;
            case DASH_MENU_DECOUPLING:
                snprintf(val, sizeof(val), "%s", st->ctrl.decoupling_en ? on_s : off_s);
                vc = st->ctrl.decoupling_en ? DASH_COL_TEAL : dash_hex(0x8E8E98u, 1.0f);
                break;
            case DASH_MENU_DT_COMP:
                snprintf(val, sizeof(val), "%s", st->ctrl.dt_comp_en ? on_s : off_s);
                vc = st->ctrl.dt_comp_en ? DASH_COL_TEAL : dash_hex(0x8E8E98u, 1.0f);
                break;
            case DASH_MENU_MTPA:
                snprintf(val, sizeof(val), "%s", st->ctrl.mtpa_en ? on_s : off_s);
                vc = st->ctrl.mtpa_en ? DASH_COL_TEAL : dash_hex(0x8E8E98u, 1.0f);
                break;
            case DASH_MENU_FIELD_WEAKEN:
                snprintf(val, sizeof(val), "%s", st->ctrl.fw_en ? on_s : off_s);
                vc = st->ctrl.fw_en ? DASH_COL_TEAL : dash_hex(0x8E8E98u, 1.0f);
                break;
            case DASH_MENU_SENSORLESS:
                snprintf(val, sizeof(val), "%s", st->ctrl.sensorless_en ? on_s : off_s);
                vc = st->ctrl.sensorless_en ? DASH_COL_VIOLET : dash_hex(0x8E8E98u, 1.0f);
                break;
            case DASH_MENU_THERMAL_DERATE:
                snprintf(val, sizeof(val), "%s", st->ctrl.derate_en ? on_s : off_s);
                vc = st->ctrl.derate_en ? DASH_COL_TEAL : dash_hex(0x8E8E98u, 1.0f);
                break;
            case DASH_MENU_TIMELAPSE:
                snprintf(val, sizeof(val), "%.0fx", st->ctrl.thermal_timelapse);
                if (st->ctrl.thermal_timelapse > 1.5f) vc = DASH_COL_AMBER;
                break;
            case DASH_MENU_CHIRP:
                snprintf(val, sizeof(val), "%s", st->ctrl.chirp_active ? on_s : off_s);
                vc = st->ctrl.chirp_active ? DASH_COL_AMBER : dash_hex(0x8E8E98u, 1.0f);
                break;
            case DASH_MENU_GRADE_PCT:    snprintf(val, sizeof(val), "%+.0f%%", st->ctrl.road_grade_pct); break;
            case DASH_MENU_ACC_SPEED:    snprintf(val, sizeof(val), "%.0f km/h", st->ctrl.acc_set_speed_kmh); break;
            case DASH_MENU_ACC_HEADWAY:  snprintf(val, sizeof(val), "%.1f s", st->ctrl.acc_headway_s); break;
            case DASH_MENU_FAULT_MODE:
                if (st->ctrl.fault_mask == 0u) { snprintf(val, sizeof(val), "%s", dash_i18n_get(&st->i18n, "fault.none")); vc = DASH_COL_TEAL; }
                else if (st->ctrl.fault_mask & ODE_FAULT_OPEN_SW_A) { snprintf(val, sizeof(val), "%s", dash_i18n_get(&st->i18n, "fault.open_a")); vc = DASH_COL_CRIMSON; }
                else if (st->ctrl.fault_mask & ODE_FAULT_I_OFFSET)  { snprintf(val, sizeof(val), "%s", dash_i18n_get(&st->i18n, "fault.i_offset")); vc = DASH_COL_CORAL; }
                else if (st->ctrl.fault_mask & ODE_FAULT_I_GAIN)    { snprintf(val, sizeof(val), "%s", dash_i18n_get(&st->i18n, "fault.i_gain")); vc = DASH_COL_CORAL; }
                else if (st->ctrl.fault_mask & ODE_FAULT_VDC_SAG)   { snprintf(val, sizeof(val), "%s", dash_i18n_get(&st->i18n, "fault.vdc_sag")); vc = DASH_COL_CORAL; }
                else if (st->ctrl.fault_mask & ODE_FAULT_ENC_LOSS)  { snprintf(val, sizeof(val), "%s", dash_i18n_get(&st->i18n, "fault.enc_loss")); vc = DASH_COL_CORAL; }
                else { snprintf(val, sizeof(val), "%s", dash_i18n_get(&st->i18n, "fault.param")); vc = DASH_COL_CORAL; }
                break;
            case DASH_MENU_OCP_RESET:
                snprintf(val, sizeof(val), "▶ %s", dash_i18n_get(&st->i18n, "menu.trigger"));
                vc = DASH_COL_TEAL;
                break;
            case DASH_MENU_TIMESCALE_ZOOM:
                dash_zoom_decade_label(st->ctrl.zoom_log10_s, val, sizeof(val));
                vc = DASH_COL_AMBER;
                break;
            case DASH_MENU_LANGUAGE:
                snprintf(val, sizeof(val), "%s", dash_i18n_lang_code(&st->i18n));
                break;
            default:
                val[0] = '\0';
                break;
        }

        dash_draw_text(g, inner.x + dash_gfx_px(g, 12.0f), ry + (row_h - f_row) * 0.5f,
                       f_row,
                       (i == st->menu_cursor) ? dash_hex(0xF5F5F7u, 1.0f) : dash_hex(0x9898A2u, 1.0f),
                       dash_i18n_get(&st->i18n, ITEM_KEYS[i]));
        {
            float ph = fminf(row_h - dash_gfx_px(g, 5.0f), dash_gfx_px(g, 24.0f));
            draw_capsule_right(g, inner.x + inner.w - dash_gfx_px(g, 8.0f),
                               ry + (row_h - ph) * 0.5f, ph, f_pill,
                               dash_rgba_f(1.0f, 1.0f, 1.0f, (i == st->menu_cursor) ? 0.12f : 0.06f),
                               dash_rgba_f(1.0f, 1.0f, 1.0f, 0.10f),
                               vc, 0, vc, val);
        }
    }
}

/* ============================================================================
 * Frosted Dark-Glass Top Navigation Bar (54 px @ 1080p) + SIM-07 Ribbon
 * ============================================================================ */
static float render_top_chrome(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v, int win_w) {
    static const char *TAB_KEYS[DASH_MODE_COUNT] = {
        "nav.tab.a", "nav.tab.b", "nav.tab.c", "nav.tab.d", "nav.tab.e"
    };
    float top_h   = dash_gfx_px(g, 54.0f);
    float pad     = dash_gfx_px(g, 16.0f);
    float f_brand = dash_gfx_px(g, 20.0f);
    float f_sub   = dash_gfx_px(g, 12.5f);
    float f_tab   = dash_gfx_px(g, 14.0f);
    float f_pill  = dash_gfx_px(g, 13.5f);
    float pill_h  = dash_gfx_px(g, 28.0f);
    float pill_y  = (top_h - pill_h) * 0.5f;
    float p_gap   = dash_gfx_px(g, 7.0f);
    float left_x  = pad;
    float right_x = (float)win_w - pad;
    float y_out   = top_h;
    DashColor glass_fill = dash_hex(0x171922u, 0.88f);
    DashColor glass_rim  = dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f);
    int i;

    /* Clean frosted dark bar (#0D0F14 @ 0.94f) + 1 px rgba(255,255,255,0.08) bottom glass hairline */
    dash_draw_rect(g, 0.0f, 0.0f, (float)win_w, top_h, dash_hex(0x0D0F14u, 0.94f));
    dash_draw_rect(g, 0.0f, top_h - 1.0f, (float)win_w, 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));

    /* LEFT: Subtle glowing status dot + crisp pure-white OCEAN DRIVE E + frosted KV260 HIL pill */
    dash_draw_glow_dot(g, left_x + dash_gfx_px(g, 4.0f), top_h * 0.5f,
                       dash_gfx_px(g, 3.2f), dash_gfx_px(g, 9.0f), dash_hex(0x2997FFu, 1.0f));
    left_x += dash_gfx_px(g, 15.0f);
    {
        const char *brand = dash_i18n_get(&st->i18n, "banner.app");
        const char *sub   = dash_i18n_get(&st->i18n, "nav.sub");
        float sub_h = dash_gfx_px(g, 23.0f);
        dash_draw_text(g, left_x, (top_h - f_brand) * 0.5f, f_brand, dash_hex(0xF5F5F7u, 1.0f), brand);
        left_x += dash_text_width(g, brand, f_brand) + dash_gfx_px(g, 10.0f);
        left_x += draw_capsule(g, left_x, (top_h - sub_h) * 0.5f, sub_h, f_sub,
                               dash_rgba_f(1.0f, 1.0f, 1.0f, 0.06f),
                               dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f),
                               dash_hex(0x9898A2u, 1.0f), 0, DASH_COL_MUTED, sub);
    }

    /* RIGHT: Frosted dark-glass telemetry capsules with subtle LED dots (zero colored outlines) */
    right_x -= draw_capsule_right(g, right_x, pill_y, pill_h, f_pill,
                                  dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f),
                                  dash_rgba_f(1.0f, 1.0f, 1.0f, 0.12f),
                                  dash_hex(0xF5F5F7u, 1.0f), 0, DASH_COL_MUTED,
                                  dash_i18n_lang_code(&st->i18n)) + p_gap;

    {
        char clk[96];
        snprintf(clk, sizeof(clk), "%s %.1fs · %s %.1fs",
                 dash_i18n_get(&st->i18n, "banner.sim_clock"), v->sim_time_s,
                 dash_i18n_get(&st->i18n, "banner.wall_clock"), v->wall_time_s);
        right_x -= draw_capsule_right(g, right_x, pill_y, pill_h, f_pill,
                                      glass_fill, glass_rim,
                                      dash_hex(0x9898A2u, 1.0f), 0, DASH_COL_MUTED, clk) + p_gap;
    }

    if (st->frozen) {
        char fz[96];
        snprintf(fz, sizeof(fz), "%s @ %.2fs", dash_i18n_get(&st->i18n, "banner.freeze"), st->freeze_sim_time_s);
        right_x -= draw_capsule_right(g, right_x, pill_y, pill_h, f_pill,
                                      glass_fill, glass_rim,
                                      DASH_COL_AMBER, 1, DASH_COL_AMBER, fz) + p_gap;
    } else {
        right_x -= draw_capsule_right(g, right_x, pill_y, pill_h, f_pill,
                                      glass_fill, glass_rim,
                                      dash_hex(0xE5E5EAu, 1.0f), 1, DASH_COL_TEAL,
                                      dash_i18n_get(&st->i18n, "banner.live")) + p_gap;
    }

    {
        DashColor hw_c = v->hw_mode ? DASH_COL_TEAL : DASH_COL_AMBER;
        right_x -= draw_capsule_right(g, right_x, pill_y, pill_h, f_pill,
                                      glass_fill, glass_rim,
                                      dash_hex(0xE5E5EAu, 1.0f), 1, hw_c,
                                      v->hw_mode ? "HW PL+R5F" : "C99 SIL") + p_gap;
    }

    {
        char pwr[64];
        DashColor pc = (v->ina260_power_w < 6.5f) ? DASH_COL_TEAL : DASH_COL_AMBER;
        snprintf(pwr, sizeof(pwr), "INA260 %.2f W", v->ina260_power_w);
        right_x -= draw_capsule_right(g, right_x, pill_y, pill_h, f_pill,
                                      glass_fill, glass_rim,
                                      dash_hex(0xE5E5EAu, 1.0f), 1, pc, pwr) + p_gap;
    }

    /* CENTER: Single Unified Dark-Graphite Capsule Segmented Control */
    {
        float tr_pad  = dash_gfx_px(g, 3.0f);
        float track_h = dash_gfx_px(g, 34.0f);
        float track_r = dash_gfx_px(g, 13.0f);
        float seg_h   = track_h - 2.0f * tr_pad;
        float seg_r   = dash_gfx_px(g, 10.0f);
        float seg_pad = dash_gfx_px(g, 14.0f);
        float track_y = (top_h - track_h) * 0.5f;
        float seg_w[DASH_MODE_COUNT];
        float inner_w = 0.0f;
        float track_w, track_x, sx;

        for (i = 0; i < (int)DASH_MODE_COUNT; ++i) {
            const char *lbl = dash_i18n_get(&st->i18n, TAB_KEYS[i]);
            seg_w[i] = dash_text_width(g, lbl, f_tab) + 2.0f * seg_pad;
            inner_w += seg_w[i];
        }
        track_w = inner_w + 2.0f * tr_pad;
        track_x = left_x + ((right_x - left_x) - track_w) * 0.5f;
        if (track_x < left_x + dash_gfx_px(g, 10.0f)) track_x = left_x + dash_gfx_px(g, 10.0f);

        if (track_x + track_w <= right_x + dash_gfx_px(g, 4.0f)) {
            /* Unified dark-graphite capsule track */
            dash_draw_round_rect(g, track_x, track_y, track_w, track_h, track_r,
                                 dash_hex(0x1D2029u, 0.92f));
            dash_draw_round_rect_outline(g, track_x, track_y, track_w, track_h, track_r, 1.0f,
                                         dash_rgba_f(1.0f, 1.0f, 1.0f, 0.07f));

            sx = track_x + tr_pad;
            for (i = 0; i < (int)DASH_MODE_COUNT; ++i) {
                const char *lbl = dash_i18n_get(&st->i18n, TAB_KEYS[i]);
                float sy = track_y + tr_pad;
                if (i == (int)st->mode) {
                    /* Active mode: clean elevated frosted-silver/white pill */
                    dash_draw_round_rect(g, sx, sy, seg_w[i], seg_h, seg_r,
                                         dash_rgba_f(1.0f, 1.0f, 1.0f, 0.16f));
                    dash_draw_round_rect_outline(g, sx, sy, seg_w[i], seg_h, seg_r, 1.0f,
                                                 dash_rgba_f(1.0f, 1.0f, 1.0f, 0.22f));
                    dash_draw_text_center(g, sx + seg_w[i] * 0.5f, sy + (seg_h - f_tab) * 0.5f + 0.5f,
                                          f_tab, dash_hex(0xF5F5F7u, 1.0f), lbl);
                } else {
                    /* Inactive mode: clean muted #9898A2 text without separate outlines */
                    if (i > 0 && (i - 1) != (int)st->mode) {
                        dash_draw_rect(g, sx, sy + dash_gfx_px(g, 6.0f), 1.0f,
                                       seg_h - dash_gfx_px(g, 12.0f), dash_rgba_f(1.0f, 1.0f, 1.0f, 0.06f));
                    }
                    dash_draw_text_center(g, sx + seg_w[i] * 0.5f, sy + (seg_h - f_tab) * 0.5f + 0.5f,
                                          f_tab, dash_hex(0x9898A2u, 1.0f), lbl);
                }
                sx += seg_w[i];
            }
        }
    }

    /* Persistent SIM-07 Thermal Time-Lapse Warning Ribbon right underneath */
    if (st->ctrl.thermal_timelapse > 1.05f) {
        float bh = dash_gfx_px(g, 28.0f);
        float f_tl = dash_gfx_px(g, 14.0f);
        char tl[224];
        dash_draw_rect(g, 0.0f, y_out, (float)win_w, bh, dash_hex(0x18140Cu, 0.93f));
        dash_draw_rect(g, 0.0f, y_out + bh - 1.0f, (float)win_w, 1.0f, dash_rgba_f(0.96f, 0.62f, 0.04f, 0.28f));
        snprintf(tl, sizeof(tl), "●  %.0fx %s", st->ctrl.thermal_timelapse,
                 dash_i18n_get(&st->i18n, "banner.timelapse"));
        dash_draw_text_center(g, (float)win_w * 0.5f, y_out + (bh - f_tl) * 0.5f,
                              f_tl, DASH_COL_AMBER, tl);
        y_out += bh;
    }

    return y_out;
}

/* ============================================================================
 * Minimalist Segmented 7-Act Timeline Footer (60 px @ 1080p)
 * ============================================================================ */
static float render_bottom_act_bar(DashGfx *g, const OdeDashState *st, int win_w, int win_h) {
    static const char *ACT_PILL_KEYS[DASH_ACT_COUNT] = {
        "act.pill.0", "act.pill.1", "act.pill.2", "act.pill.3",
        "act.pill.4", "act.pill.5", "act.pill.6"
    };
    static const char *KEYCAPS[6] = {
        "PgUp/Dn", "F1-F5", "V 3D", "Space", "M", "L"
    };
    const DashActSpec *act = dash_act_spec(st->act_id);
    float bar_h   = dash_gfx_px(g, 60.0f);
    float y0      = (float)win_h - bar_h;
    float pad     = dash_gfx_px(g, 16.0f);
    float p_gap   = dash_gfx_px(g, 8.0f);
    float py      = y0 + dash_gfx_px(g, 7.0f);
    float ph      = dash_gfx_px(g, 22.0f);
    float pr      = ph * 0.5f;
    float pw      = ((float)win_w - 2.0f * pad - 6.0f * p_gap) / 7.0f;
    float f_p     = dash_gfx_px(g, 13.5f);
    float f_d     = dash_gfx_px(g, 14.5f);
    float f_k     = dash_gfx_px(g, 12.5f);
    float prog    = clampf_p(st->act_elapsed_s / fmaxf(act->duration_s, 1.0f), 0.0f, 1.0f);
    float right_x = (float)win_w - pad;
    int i;

    /* Frosted dark footer (#0D0F14 @ 0.94f) + 1 px rgba(255,255,255,0.08) top glass hairline */
    dash_draw_rect(g, 0.0f, y0, (float)win_w, bar_h, dash_hex(0x0D0F14u, 0.94f));
    dash_draw_rect(g, 0.0f, y0, (float)win_w, 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));

    /* Top Row: 7 Minimalist Frosted Act Pills */
    for (i = 0; i < (int)DASH_ACT_COUNT; ++i) {
        float px = pad + (float)i * (pw + p_gap);
        const char *lbl = dash_i18n_get(&st->i18n, ACT_PILL_KEYS[i]);
        float ty = py + (ph - f_p) * 0.5f + 0.5f;

        if (i < st->act_id) {
            /* Past act: subtle frosted-white 0.07f with small mint checkmark */
            float cw_chk = dash_text_width(g, "✓ ", f_p);
            float lw     = dash_text_width(g, lbl, f_p);
            float tx0    = px + (pw - (cw_chk + lw)) * 0.5f;
            dash_draw_round_rect(g, px, py, pw, ph, pr, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.07f));
            dash_draw_round_rect_outline(g, px, py, pw, ph, pr, 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
            dash_draw_text(g, tx0, ty, f_p, DASH_COL_TEAL, "✓ ");
            dash_draw_text(g, tx0 + cw_chk, ty, f_p, dash_hex(0xD1D1D6u, 1.0f), lbl);
        } else if (i == st->act_id) {
            /* Active act: frosted elevated pill + smooth azure #2997FF progress fill @ 0.30f + #F5F5F7 text */
            dash_draw_round_rect(g, px, py, pw, ph, pr, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.15f));
            if (prog > 0.01f) {
                DashRect pclip = { px, py, pw * prog, ph };
                dash_gfx_clip_push(g, pclip);
                dash_draw_round_rect(g, px, py, pw, ph, pr, dash_hex(0x2997FFu, 0.30f));
                dash_gfx_clip_pop(g);
            }
            dash_draw_round_rect_outline(g, px, py, pw, ph, pr, 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.22f));
            dash_draw_text_center(g, px + pw * 0.5f, ty, f_p, dash_hex(0xF5F5F7u, 1.0f), lbl);
        } else {
            /* Upcoming act: subtle rgba(255,255,255,0.035) with #8E8E98 text */
            dash_draw_round_rect(g, px, py, pw, ph, pr, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.035f));
            dash_draw_text_center(g, px + pw * 0.5f, ty, f_p, dash_hex(0x8E8E98u, 1.0f), lbl);
        }
    }

    /* Bottom Row: Subtle monochrome dark-glass shortcut keycap pills on right */
    {
        float ky = y0 + dash_gfx_px(g, 34.0f);
        float kh = dash_gfx_px(g, 20.0f);
        float kg = dash_gfx_px(g, 6.0f);
        for (i = 5; i >= 0; --i) {
            float kw = dash_text_width(g, KEYCAPS[i], f_k) + dash_gfx_px(g, 16.0f);
            float kx = right_x - kw;
            dash_draw_round_rect(g, kx, ky, kw, kh, dash_gfx_px(g, 6.0f), dash_rgba_f(1.0f, 1.0f, 1.0f, 0.06f));
            dash_draw_text_center(g, kx + kw * 0.5f, ky + (kh - f_k) * 0.5f + 0.5f,
                                  f_k, dash_hex(0xA1A1AAu, 1.0f), KEYCAPS[i]);
            right_x = kx - kg;
        }
    }

    /* Bottom-Left: Minimal frosted Act pill + crisp physics takeaway */
    {
        char act_tag[64];
        float lx = pad;
        float tag_h = dash_gfx_px(g, 20.0f);
        float ty = y0 + dash_gfx_px(g, 34.0f);
        snprintf(act_tag, sizeof(act_tag), "%s %d", dash_i18n_get(&st->i18n, "banner.act"), st->act_id);
        lx += draw_capsule(g, lx, ty, tag_h, f_k,
                           dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f),
                           dash_rgba_f(1.0f, 1.0f, 1.0f, 0.12f),
                           dash_hex(0xF5F5F7u, 1.0f), 0, DASH_COL_MUTED, act_tag) + dash_gfx_px(g, 10.0f);
        if (right_x > lx + dash_gfx_px(g, 40.0f)) {
            DashRect dclip = { lx, ty, right_x - lx - dash_gfx_px(g, 8.0f), tag_h + 4.0f };
            dash_gfx_clip_push(g, dclip);
            dash_draw_text(g, lx, y0 + dash_gfx_px(g, 36.0f), f_d, dash_hex(0xD1D1D6u, 1.0f),
                           dash_i18n_get(&st->i18n, act->desc_key));
            dash_gfx_clip_pop(g);
        }
    }

    return bar_h;
}

/* ============================================================================
 * Mode A & Mode B Minimalist Frosted 3D Overlays & EV Cockpit Hero KPI Cards
 * ============================================================================ */
static void render_3d_viewport_header(DashGfx *g, const OdeDashState *st, int view_3d_road,
                                      float x, float y, float max_w, int compact) {
    float hdr_h = dash_gfx_px(g, 32.0f);
    float f_hdr = dash_gfx_px(g, compact ? 13.5f : 14.0f);
    float f_leg = dash_gfx_px(g, 12.5f);
    const char *hdr_txt;

    if (view_3d_road) {
        hdr_txt = dash_i18n_get(&st->i18n, "twin.hdr.road");
    } else {
        hdr_txt = dash_i18n_get(&st->i18n, compact ? "twin.hdr.motor_short" : "twin.hdr.motor");
    }

    /* Single refined frosted dark-glass capsule + small glowing status dot */
    draw_capsule(g, x, y, hdr_h, f_hdr,
                 dash_hex(0x14171Fu, 0.84f), dash_rgba_f(1.0f, 1.0f, 1.0f, 0.10f),
                 dash_hex(0xF5F5F7u, 1.0f), 1, DASH_COL_TEAL, hdr_txt);

    /* Compact subtle frosted legend pills underneath when 3D IPMSM Digital Twin is active */
    if (!view_3d_road) {
        static const char *LEG_KEYS[5] = {
            "twin.leg.is", "twin.leg.d", "twin.leg.th", "twin.leg.tmag", "twin.leg.road"
        };
        DashColor leg_cols[5] = {
            DASH_COL_CYAN, DASH_COL_TEAL, DASH_COL_AMBER, DASH_COL_CORAL, DASH_COL_MUTED
        };
        int has_dot[5] = { 1, 1, 1, 1, 0 };
        float ly   = y + hdr_h + dash_gfx_px(g, 6.0f);
        float lh   = dash_gfx_px(g, 23.0f);
        float lx   = x;
        float lgap = dash_gfx_px(g, 6.0f);
        int i;

        for (i = 0; i < 5; ++i) {
            const char *lt = dash_i18n_get(&st->i18n, LEG_KEYS[i]);
            float pw = measure_capsule_w(g, f_leg, has_dot[i], lt);
            if (lx + pw > x + max_w) break;
            lx += draw_capsule(g, lx, ly, lh, f_leg,
                               dash_hex(0x14171Fu, 0.78f),
                               dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f),
                               (i == 4) ? dash_hex(0xA1A1AAu, 1.0f) : dash_hex(0xD1D1D6u, 1.0f),
                               has_dot[i], leg_cols[i], lt) + lgap;
        }
    }
}

static void draw_hero_kpi_card(DashGfx *g, DashRect c, DashColor accent,
                               const char *label, const char *val_big, const char *unit_txt,
                               const char *sub_txt, float bar_val, int bidir, float tick_frac,
                               int compact) {
    float rad   = dash_gfx_px(g, 14.0f);
    float pad   = dash_gfx_px(g, compact ? 11.0f : 14.0f);
    float f_lbl = dash_gfx_px(g, compact ? 11.5f : 13.5f);
    float f_big = dash_gfx_px(g, compact ? 25.0f : 34.0f);
    float f_uni = dash_gfx_px(g, compact ? 13.5f : 16.0f);
    float f_sub = dash_gfx_px(g, compact ? 11.5f : 12.5f);
    float bar_h = dash_gfx_px(g, 4.0f);

    /* Frosted dark-graphite rounded card (r = 14 px, 1 px specular rim, zero loud colored borders) */
    dash_draw_round_rect(g, c.x, c.y, c.w, c.h, rad, dash_hex(0x14171Fu, 0.88f));
    dash_draw_round_rect_outline(g, c.x, c.y, c.w, c.h, rad, 1.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.09f));

    dash_gfx_clip_push(g, c);

    /* Uppercase muted micro-label */
    dash_draw_text(g, c.x + pad, c.y + dash_gfx_px(g, compact ? 8.0f : 10.0f),
                   f_lbl, dash_hex(0x9898A2u, 1.0f), label);

    /* Huge crisp 34 px primary pure-white #F5F5F7 tabular number + clean 16 px muted unit */
    {
        float vy = c.y + dash_gfx_px(g, compact ? 23.0f : 27.0f);
        float vw = dash_text_width(g, val_big, f_big);
        dash_draw_text(g, c.x + pad, vy, f_big, dash_hex(0xF5F5F7u, 1.0f), val_big);
        dash_draw_text(g, c.x + pad + vw + dash_gfx_px(g, 6.0f),
                       vy + (f_big - f_uni) - dash_gfx_px(g, 3.0f),
                       f_uni, dash_hex(0x9898A2u, 1.0f), unit_txt);
    }

    /* Secondary muted detail line */
    dash_draw_text(g, c.x + pad, c.y + c.h - dash_gfx_px(g, compact ? 26.0f : 31.0f),
                   f_sub, dash_hex(0x8E8E98u, 1.0f), sub_txt);

    /* Sleek ultra-thin 4 px rounded accent progress bar at bottom */
    {
        float bx = c.x + pad;
        float bw = c.w - 2.0f * pad;
        float by = c.y + c.h - dash_gfx_px(g, compact ? 10.0f : 12.0f);
        dash_draw_round_rect(g, bx, by, bw, bar_h, bar_h * 0.5f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));
        if (bidir) {
            float mid = bx + bw * 0.5f;
            float span = clampf_p(bar_val, -1.0f, 1.0f) * (bw * 0.5f);
            if (span >= 1.5f) {
                dash_draw_round_rect(g, mid, by, span, bar_h, bar_h * 0.5f, accent);
            } else if (span <= -1.5f) {
                dash_draw_round_rect(g, mid + span, by, -span, bar_h, bar_h * 0.5f, DASH_COL_TEAL);
            }
            dash_draw_rect(g, mid - 0.5f, by - 1.5f, 1.0f, bar_h + 3.0f, dash_rgba_f(1.0f, 1.0f, 1.0f, 0.35f));
        } else {
            float fw = bw * clampf_p(bar_val, 0.02f, 1.0f);
            dash_draw_round_rect(g, bx, by, fw, bar_h, bar_h * 0.5f, accent);
        }
        if (tick_frac > 0.0f && tick_frac < 1.0f) {
            dash_draw_rect(g, bx + bw * tick_frac, by - 2.0f, dash_gfx_px(g, 1.5f),
                           bar_h + 4.0f, DASH_COL_CORAL);
        }
    }
    dash_gfx_clip_pop(g);
}

static void render_hero_kpi_strip(DashGfx *g, const OdeDashState *st, const OdeDashSnapshot *v,
                                  float x, float y, float total_w, float h, int compact) {
    float k_gap = dash_gfx_px(g, compact ? 8.0f : 12.0f);
    float cw = (total_w - 3.0f * k_gap) / 4.0f;
    uint32_t misses = v->hist_misses[0] + v->hist_misses[1] + v->hist_misses[2];
    DashColor azure = dash_hex(0x2997FFu, 1.0f);
    char val_s[48], sub_s[96];

    /* 1. DREHZAHL / SPEED */
    fmt_rpm_thousands(v->rpm, val_s, sizeof(val_s));
    snprintf(sub_s, sizeof(sub_s), "%.1f km/h · FOC 20 kHz", dash_vehicle_speed_kmh(&v->veh));
    draw_hero_kpi_card(g, (DashRect){ x, y, cw, h }, azure,
                       dash_i18n_get(&st->i18n, "kpi.speed"), val_s, "rpm", sub_s,
                       fabsf(v->rpm) / fmaxf((float)st->motor.n_max_rpm, 12000.0f), 0, -1.0f, compact);

    /* 2. DREHMOMENT / TORQUE */
    snprintf(val_s, sizeof(val_s), "%+.1f", v->te_nm);
    snprintf(sub_s, sizeof(sub_s), "id=%.0fA  iq=%+.0fA", v->id_a, v->iq_a);
    draw_hero_kpi_card(g, (DashRect){ x + (cw + k_gap), y, cw, h },
                       (v->te_nm >= 0.0f) ? DASH_COL_AMBER : DASH_COL_TEAL,
                       dash_i18n_get(&st->i18n, "kpi.torque"), val_s, "N·m", sub_s,
                       v->te_nm / 250.0f, 1, -1.0f, compact);

    /* 3. LEISTUNG / POWER */
    snprintf(val_s, sizeof(val_s), "%+.1f", v->p_elec_kw);
    snprintf(sub_s, sizeof(sub_s), "η = %.1f%% · Vdc %.0fV", v->eta_inst * 100.0f, v->vdc_v);
    draw_hero_kpi_card(g, (DashRect){ x + 2.0f * (cw + k_gap), y, cw, h },
                       (v->p_elec_kw >= 0.0f) ? azure : DASH_COL_TEAL,
                       dash_i18n_get(&st->i18n, "kpi.power"), val_s, "kW", sub_s,
                       v->p_elec_kw / 100.0f, 1, -1.0f, compact);

    /* 4. ROTOR-MAGNET (PL-NN) */
    snprintf(val_s, sizeof(val_s), "%.1f", v->t_mag_nn_c);
    snprintf(sub_s, sizeof(sub_s), "INA260 %.2f W · %u Miss", v->ina260_power_w, (unsigned)misses);
    draw_hero_kpi_card(g, (DashRect){ x + 3.0f * (cw + k_gap), y, cw, h },
                       (v->derate_active || v->t_mag_nn_c >= 132.0f) ? DASH_COL_CORAL : DASH_COL_TEAL,
                       dash_i18n_get(&st->i18n, "kpi.magnet"), val_s, "°C", sub_s,
                       (v->t_mag_nn_c - 20.0f) / 160.0f, 0, (140.0f - 20.0f) / 160.0f, compact);
}

/* ============================================================================
 * Main Mode A-E Workstation Layout Composer (VIS-14)
 * ============================================================================ */
void dash_renderer_draw(DashRenderer *r, OdeDashState *st, int win_w, int win_h) {
    DashGfx *g;
    const OdeDashSnapshot *v;
    const DashActSpec *act;
    float top_y, bot_h, gap;
    DashRect work;

    if (!r || !r->initialized || !st) return;
    sync_eff_texture(r, st);

    g = &r->gfx;
    v = dash_state_view(st);
    act = dash_act_spec(st->act_id);

    dash_gfx_begin(g, win_w, win_h);

    /* Full opaque backdrop in Modes C, D, E; transparent over 3D scene in Modes A & B */
    if (st->mode >= DASH_MODE_C_ENGINEERING) {
        dash_draw_rect(g, 0.0f, 0.0f, (float)win_w, (float)win_h, DASH_COL_BG_SOLID);
    }

    top_y = render_top_chrome(g, st, v, win_w);
    bot_h = render_bottom_act_bar(g, st, win_w, win_h);
    gap   = dash_gfx_px(g, 10.0f);

    work.x = gap;
    work.y = top_y + gap;
    work.w = (float)win_w - 2.0f * gap;
    work.h = (float)win_h - top_y - bot_h - 2.0f * gap;

    if (st->mode == DASH_MODE_A_COCKPIT) {
        /* Mode A: Left 70% 3D Digital Twin Studio + Hero KPIs | Right 30% 3 Stacked Instruments */
        float col_w = (float)win_w * 0.30f - gap;
        float mx    = (float)win_w - col_w - gap;
        float mh    = (work.h - 2.0f * gap) / 3.0f;
        float vp_w  = mx - work.x - gap;
        float kpi_h = dash_gfx_px(g, 104.0f);

        dash_plot_render_graph(r, st, DASH_G02_IDIQ,    (DashRect){ mx, work.y,                    col_w, mh });
        dash_plot_render_graph(r, st, DASH_G06_THERMAL, (DashRect){ mx, work.y + mh + gap,         col_w, mh });
        dash_plot_render_graph(r, st, DASH_G01_SCOPE,   (DashRect){ mx, work.y + 2.0f * (mh + gap), col_w, mh });

        render_3d_viewport_header(g, st, r->view_3d_road, work.x, work.y, vp_w, 0);
        render_hero_kpi_strip(g, st, v, work.x, work.y + work.h - kpi_h, vp_w, kpi_h, 0);
    } else if (st->mode == DASH_MODE_B_SPLIT) {
        /* Mode B: Left 47% 3D Twin Viewport + Compact KPI Strip | Right 53% 2 Large Stacked Plots */
        float split_x = (float)win_w * 0.47f;
        float rx      = split_x + gap;
        float rw      = (float)win_w - rx - gap;
        float rh      = (work.h - gap) * 0.5f;
        float vp_w    = split_x - work.x - gap;
        float kpi_h   = dash_gfx_px(g, 84.0f);

        dash_draw_rect(g, split_x, top_y, (float)win_w - split_x,
                       (float)win_h - top_y - bot_h, dash_hex(0x090A0Eu, 0.94f));
        dash_draw_rect(g, split_x, top_y, 1.0f, (float)win_h - top_y - bot_h,
                       dash_rgba_f(1.0f, 1.0f, 1.0f, 0.08f));

        dash_plot_render_graph(r, st, act->primary_graph,   (DashRect){ rx, work.y,            rw, rh });
        dash_plot_render_graph(r, st, act->secondary_graph, (DashRect){ rx, work.y + rh + gap, rw, rh });

        render_3d_viewport_header(g, st, r->view_3d_road, work.x, work.y, vp_w, 1);
        render_hero_kpi_strip(g, st, v, work.x, work.y + work.h - kpi_h, vp_w, kpi_h, 1);
    } else if (st->mode == DASH_MODE_C_ENGINEERING) {
        /* Mode C: Full-screen 2x2 Engineering Multi-Graph Lab */
        float cw = (work.w - gap) * 0.5f;
        float ch = (work.h - gap) * 0.5f;
        DashGraphId gids[4];
        if (st->eng_page == 0) {
            gids[0] = act->primary_graph;
            gids[1] = act->secondary_graph;
            gids[2] = act->tertiary_graph;
            gids[3] = DASH_G10_PERF_DET;
        } else if (st->eng_page == 1) {
            gids[0] = DASH_G01_SCOPE;
            gids[1] = DASH_G02_IDIQ;
            gids[2] = DASH_G03_FFT;
            gids[3] = DASH_G04_BODE;
        } else {
            gids[0] = DASH_G05_SENSORLESS;
            gids[1] = DASH_G06_THERMAL;
            gids[2] = DASH_G07_VEHICLE_ACC;
            gids[3] = DASH_G08_EFFICIENCY;
        }
        dash_plot_render_graph(r, st, gids[0], (DashRect){ work.x,            work.y,            cw, ch });
        dash_plot_render_graph(r, st, gids[1], (DashRect){ work.x + cw + gap, work.y,            cw, ch });
        dash_plot_render_graph(r, st, gids[2], (DashRect){ work.x,            work.y + ch + gap, cw, ch });
        dash_plot_render_graph(r, st, gids[3], (DashRect){ work.x + cw + gap, work.y + ch + gap, cw, ch });
    } else if (st->mode == DASH_MODE_D_INSPECTOR) {
        /* Mode D: Full-screen Single Graph Deep Focus + LaTeX Formula Sidebar (VIS-17) */
        if (st->show_formula) {
            float fw = work.w * 0.30f;
            float gw = work.w - fw - gap;
            dash_plot_render_graph(r, st, st->inspector_graph, (DashRect){ work.x, work.y, gw, work.h });
            render_formula_card(r, st, st->inspector_graph,    (DashRect){ work.x + gw + gap, work.y, fw, work.h * 0.45f });
            dash_plot_render_graph(r, st, DASH_G09_F64_VAL,    (DashRect){ work.x + gw + gap, work.y + work.h * 0.45f + gap,
                                                                           fw, work.h * 0.55f - gap });
        } else {
            dash_plot_render_graph(r, st, st->inspector_graph, work);
        }
    } else {
        /* Mode E: SoC Silicon Floorplan X-Ray (VIS-11) + Determinism (VIS-10) + Timescale Zoom (VIS-12/20) */
        float top_h = work.h * 0.54f;
        float bot_h2 = work.h - top_h - gap;
        float half_w = (work.w - gap) * 0.5f;
        dash_plot_render_graph(r, st, DASH_G11_XRAY,      (DashRect){ work.x, work.y, work.w, top_h });
        dash_plot_render_graph(r, st, DASH_G10_PERF_DET,  (DashRect){ work.x, work.y + top_h + gap, half_w, bot_h2 });
        dash_plot_render_graph(r, st, DASH_G12_TIMESCALE, (DashRect){ work.x + half_w + gap, work.y + top_h + gap, half_w, bot_h2 });
    }

    if (st->menu_open) {
        render_param_menu(g, st, win_w, win_h);
    }

    dash_gfx_end(g);
}
