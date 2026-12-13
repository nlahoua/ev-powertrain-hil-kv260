// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "hud.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define HUD_MAX_VERTS 6144

#define ATLAS_W 128
#define ATLAS_H 64
#define CELL_W  8
#define CELL_H  10
#define ATLAS_COLS 16

typedef struct {
    float x, y, u, v;
    float r, g, b, a;
} HudVert;

typedef struct {
    HudVert *verts;
    int count;
    int cap;
    int win_w;
    int win_h;
} HudBatch;

static const char *HUD_VS =
    "precision highp float;\n"
    "attribute vec2 aPos;\n"
    "attribute vec2 aUV;\n"
    "attribute vec4 aCol;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vCol;\n"
    "void main() {\n"
    "    vUV = aUV;\n"
    "    vCol = aCol;\n"
    "    gl_Position = vec4(aPos, 0.0, 1.0);\n"
    "}\n";

static const char *HUD_FS =
    "precision mediump float;\n"
    "uniform sampler2D uTex;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vCol;\n"
    "void main() {\n"
    "    gl_FragColor = texture2D(uTex, vUV) * vCol;\n"
    "}\n";

/* Standard 5x7 column-major bitmap font for ASCII 32..126 (bit 0 = top row) */
static const unsigned char FONT5X7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* $ */
    {0x23,0x13,0x08,0x64,0x62}, /* % */
    {0x36,0x49,0x55,0x22,0x50}, /* & */
    {0x00,0x05,0x03,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14}, /* * */
    {0x08,0x08,0x3E,0x08,0x08}, /* + */
    {0x00,0x50,0x30,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08}, /* - */
    {0x00,0x60,0x60,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14}, /* = */
    {0x00,0x41,0x22,0x14,0x08}, /* > */
    {0x02,0x01,0x51,0x09,0x06}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E}, /* @ */
    {0x7E,0x11,0x11,0x11,0x7E}, /* A */
    {0x7F,0x49,0x49,0x49,0x36}, /* B */
    {0x3E,0x41,0x41,0x41,0x22}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C}, /* D */
    {0x7F,0x49,0x49,0x49,0x41}, /* E */
    {0x7F,0x09,0x09,0x09,0x01}, /* F */
    {0x3E,0x41,0x49,0x49,0x7A}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F}, /* H */
    {0x00,0x41,0x7F,0x41,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01}, /* J */
    {0x7F,0x08,0x14,0x22,0x41}, /* K */
    {0x7F,0x40,0x40,0x40,0x40}, /* L */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E}, /* O */
    {0x7F,0x09,0x09,0x09,0x06}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46}, /* R */
    {0x46,0x49,0x49,0x49,0x31}, /* S */
    {0x01,0x01,0x7F,0x01,0x01}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F}, /* V */
    {0x3F,0x40,0x38,0x40,0x3F}, /* W */
    {0x63,0x14,0x08,0x14,0x63}, /* X */
    {0x07,0x08,0x70,0x08,0x07}, /* Y */
    {0x61,0x51,0x49,0x45,0x43}, /* Z */
    {0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20}, /* \ */
    {0x00,0x41,0x41,0x7F,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04}, /* ^ */
    {0x40,0x40,0x40,0x40,0x40}, /* _ */
    {0x00,0x01,0x02,0x04,0x00}, /* ` */
    {0x20,0x54,0x54,0x54,0x78}, /* a */
    {0x7F,0x48,0x44,0x44,0x38}, /* b */
    {0x38,0x44,0x44,0x44,0x20}, /* c */
    {0x38,0x44,0x44,0x48,0x7F}, /* d */
    {0x38,0x54,0x54,0x54,0x18}, /* e */
    {0x08,0x7E,0x09,0x01,0x02}, /* f */
    {0x0C,0x52,0x52,0x52,0x3E}, /* g */
    {0x7F,0x08,0x04,0x04,0x78}, /* h */
    {0x00,0x44,0x7D,0x40,0x00}, /* i */
    {0x20,0x40,0x44,0x3D,0x00}, /* j */
    {0x7F,0x10,0x28,0x44,0x00}, /* k */
    {0x00,0x41,0x7F,0x40,0x00}, /* l */
    {0x7C,0x04,0x18,0x04,0x78}, /* m */
    {0x7C,0x08,0x04,0x04,0x78}, /* n */
    {0x38,0x44,0x44,0x44,0x38}, /* o */
    {0x7C,0x14,0x14,0x14,0x08}, /* p */
    {0x08,0x14,0x14,0x18,0x7C}, /* q */
    {0x7C,0x08,0x04,0x04,0x08}, /* r */
    {0x48,0x54,0x54,0x54,0x20}, /* s */
    {0x04,0x3F,0x44,0x40,0x20}, /* t */
    {0x3C,0x40,0x40,0x20,0x7C}, /* u */
    {0x1C,0x20,0x40,0x20,0x1C}, /* v */
    {0x3C,0x40,0x30,0x40,0x3C}, /* w */
    {0x44,0x28,0x10,0x28,0x44}, /* x */
    {0x0C,0x50,0x50,0x50,0x3C}, /* y */
    {0x44,0x64,0x54,0x4C,0x44}, /* z */
    {0x00,0x08,0x36,0x41,0x00}, /* { */
    {0x00,0x00,0x7F,0x00,0x00}, /* | */
    {0x00,0x41,0x36,0x08,0x00}, /* } */
    {0x10,0x08,0x08,0x10,0x08}  /* ~ */
};

static double hud_now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static GLuint compile_sh(GLenum type, const char *src, const char *tag) {
    GLuint sh = glCreateShader(type);
    if (!sh) return 0;
    glShaderSource(sh, 1, &src, NULL);
    glCompileShader(sh);
    GLint ok = GL_FALSE;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        char log[512];
        glGetShaderInfoLog(sh, (GLsizei)sizeof(log), NULL, log);
        fprintf(stderr, "[hud] shader compile error (%s): %s\n", tag, log);
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

static GLuint build_hud_prog(void) {
    GLuint vs = compile_sh(GL_VERTEX_SHADER, HUD_VS, "HUD_VS");
    if (!vs) return 0;
    GLuint fs = compile_sh(GL_FRAGMENT_SHADER, HUD_FS, "HUD_FS");
    if (!fs) {
        glDeleteShader(vs);
        return 0;
    }
    GLuint prog = glCreateProgram();
    if (!prog) {
        glDeleteShader(vs);
        glDeleteShader(fs);
        return 0;
    }
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glBindAttribLocation(prog, 0, "aPos");
    glBindAttribLocation(prog, 1, "aUV");
    glBindAttribLocation(prog, 2, "aCol");
    glLinkProgram(prog);
    GLint ok = GL_FALSE;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    glDeleteShader(vs);
    glDeleteShader(fs);
    if (ok != GL_TRUE) {
        char log[512];
        glGetProgramInfoLog(prog, (GLsizei)sizeof(log), NULL, log);
        fprintf(stderr, "[hud] shader link error: %s\n", log);
        glDeleteProgram(prog);
        return 0;
    }
    return prog;
}

static void build_font_atlas(GLuint *out_tex) {
    unsigned char px[ATLAS_W * ATLAS_H * 4];
    for (int i = 0; i < ATLAS_W * ATLAS_H; ++i) {
        px[i * 4 + 0] = 255;
        px[i * 4 + 1] = 255;
        px[i * 4 + 2] = 255;
        px[i * 4 + 3] = 0;
    }

    for (int c = 0; c < 95; ++c) {
        int gx = (c % ATLAS_COLS) * CELL_W + 1;
        int gy = (c / ATLAS_COLS) * CELL_H + 1;
        for (int col = 0; col < 5; ++col) {
            unsigned char bits = FONT5X7[c][col];
            for (int row = 0; row < 7; ++row) {
                if (bits & (1u << row)) {
                    int idx = ((gy + row) * ATLAS_W + (gx + col)) * 4;
                    px[idx + 3] = 255;
                }
            }
        }
    }

    /* 2x2 solid white texel block at (126..127, 62..63) for panels & bars */
    for (int y = 62; y < 64; ++y) {
        for (int x = 126; x < 128; ++x) {
            int idx = (y * ATLAS_W + x) * 4;
            px[idx + 3] = 255;
        }
    }

    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, ATLAS_W, ATLAS_H, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    *out_tex = tex;
}

static int read_sysfs_long(const char *path, long *out_val) {
    FILE *fp = fopen(path, "r");
    if (!fp) return 0;
    int ok = (fscanf(fp, "%ld", out_val) == 1);
    fclose(fp);
    return ok;
}

static void scan_hwmon_sensors(HudOverlay *h) {
    if (h->hwmon_scanned) return;
    h->hwmon_scanned = 1;

    for (int i = 0; i < 8; ++i) {
        char npath[128], name[64];
        snprintf(npath, sizeof(npath), "/sys/class/hwmon/hwmon%d/name", i);
        FILE *fp = fopen(npath, "r");
        if (!fp) continue;
        int got = (fgets(name, (int)sizeof(name), fp) != NULL);
        fclose(fp);
        if (!got) continue;

        if (strncmp(name, "ams", 3) == 0) {
            char p2[128], p1[128], p3[128];
            long dummy = 0;
            snprintf(p2, sizeof(p2), "/sys/class/hwmon/hwmon%d/temp2_input", i);
            snprintf(p1, sizeof(p1), "/sys/class/hwmon/hwmon%d/temp1_input", i);
            snprintf(p3, sizeof(p3), "/sys/class/hwmon/hwmon%d/temp3_input", i);
            if (read_sysfs_long(p2, &dummy)) {
                snprintf(h->path_ps_temp, sizeof(h->path_ps_temp), "%s", p2);
            } else if (read_sysfs_long(p1, &dummy)) {
                snprintf(h->path_ps_temp, sizeof(h->path_ps_temp), "%s", p1);
            }
            if (read_sysfs_long(p3, &dummy)) {
                snprintf(h->path_pl_temp, sizeof(h->path_pl_temp), "%s", p3);
            }
        } else if (strncmp(name, "ina260", 6) == 0) {
            char pp[128];
            long dummy = 0;
            snprintf(pp, sizeof(pp), "/sys/class/hwmon/hwmon%d/power1_input", i);
            if (read_sysfs_long(pp, &dummy)) {
                snprintf(h->path_power, sizeof(h->path_power), "%s", pp);
            }
        }
    }

    if (!h->path_ps_temp[0]) {
        long dummy = 0;
        if (read_sysfs_long("/sys/class/thermal/thermal_zone0/temp", &dummy)) {
            snprintf(h->path_ps_temp, sizeof(h->path_ps_temp), "%s",
                     "/sys/class/thermal/thermal_zone0/temp");
        }
    }
}

static void poll_sys_telemetry(HudOverlay *h) {
    double now = hud_now_sec();
    double min_iv = h->has_cpu ? 1.0 : 0.2;
    if (h->last_sys_t > 0.0 && (now - h->last_sys_t) < min_iv) return;
    h->last_sys_t = now;
    scan_hwmon_sensors(h);

    /* CPU utilization from /proc/stat */
    FILE *fp = fopen("/proc/stat", "r");
    if (fp) {
        unsigned long long u = 0, n = 0, s = 0, id = 0, io = 0, irq = 0, sirq = 0, st = 0;
        if (fscanf(fp, "cpu %llu %llu %llu %llu %llu %llu %llu %llu",
                   &u, &n, &s, &id, &io, &irq, &sirq, &st) >= 4) {
            unsigned long long idle = id + io;
            unsigned long long total = u + n + s + idle + irq + sirq + st;
            if (h->prev_total > 0 && total > h->prev_total) {
                unsigned long long dt_total = total - h->prev_total;
                unsigned long long dt_idle  = idle  - h->prev_idle;
                h->cpu_pct = 100.0f * (float)(dt_total - dt_idle) / (float)dt_total;
                if (h->cpu_pct < 0.0f) h->cpu_pct = 0.0f;
                if (h->cpu_pct > 100.0f) h->cpu_pct = 100.0f;
                h->has_cpu = 1;
            }
            h->prev_idle = idle;
            h->prev_total = total;
        }
        fclose(fp);
    }

    /* Resident memory (RSS MB) from /proc/self/statm */
    fp = fopen("/proc/self/statm", "r");
    if (fp) {
        unsigned long size_pages = 0, rss_pages = 0;
        if (fscanf(fp, "%lu %lu", &size_pages, &rss_pages) == 2) {
            long page_sz = sysconf(_SC_PAGESIZE);
            if (page_sz <= 0) page_sz = 4096;
            h->rss_mb = (float)((double)rss_pages * (double)page_sz / (1024.0 * 1024.0));
        }
        fclose(fp);
    }

    /* KV260 AMS PS/PL temperatures & INA260 board power */
    long raw = 0;
    h->has_ps_temp = 0;
    h->has_pl_temp = 0;
    h->has_power = 0;
    if (h->path_ps_temp[0] && read_sysfs_long(h->path_ps_temp, &raw) && raw > 0 && raw < 150000) {
        h->ps_temp_c = (float)raw * 0.001f;
        h->has_ps_temp = 1;
    }
    if (h->path_pl_temp[0] && read_sysfs_long(h->path_pl_temp, &raw) && raw > 0 && raw < 150000) {
        h->pl_temp_c = (float)raw * 0.001f;
        h->has_pl_temp = 1;
    }
    if (h->path_power[0] && read_sysfs_long(h->path_power, &raw) && raw > 0 && raw < 50000000L) {
        h->power_w = (float)raw * 1e-6f;
        h->has_power = 1;
    }
}

static void push_quad(HudBatch *b, float x0, float y0, float x1, float y1,
                      float u0, float v0, float u1, float v1,
                      float r, float g, float bl, float a) {
    if (b->count + 6 > b->cap) return;
    float nx0 = (x0 / (float)b->win_w) * 2.0f - 1.0f;
    float nx1 = (x1 / (float)b->win_w) * 2.0f - 1.0f;
    float ny0 = 1.0f - (y0 / (float)b->win_h) * 2.0f;
    float ny1 = 1.0f - (y1 / (float)b->win_h) * 2.0f;

    HudVert *v = b->verts + b->count;
    v[0] = (HudVert){ nx0, ny0, u0, v0, r, g, bl, a };
    v[1] = (HudVert){ nx0, ny1, u0, v1, r, g, bl, a };
    v[2] = (HudVert){ nx1, ny1, u1, v1, r, g, bl, a };
    v[3] = (HudVert){ nx0, ny0, u0, v0, r, g, bl, a };
    v[4] = (HudVert){ nx1, ny1, u1, v1, r, g, bl, a };
    v[5] = (HudVert){ nx1, ny0, u1, v0, r, g, bl, a };
    b->count += 6;
}

static void draw_rect(HudBatch *b, float x, float y, float w, float h,
                      float r, float g, float bl, float a) {
    const float u = 126.5f / (float)ATLAS_W;
    const float v = 62.5f / (float)ATLAS_H;
    push_quad(b, x, y, x + w, y + h, u, v, u, v, r, g, bl, a);
}

static void draw_panel(HudBatch *b, float x, float y, float w, float h,
                       float br, float bg, float bb, float ba,
                       float ar, float ag, float ab) {
    draw_rect(b, x, y, w, h, br, bg, bb, ba);
    /* Crisp top accent bar + subtle border */
    draw_rect(b, x, y, w, 2.0f, ar, ag, ab, 0.92f);
    draw_rect(b, x, y + h - 1.0f, w, 1.0f, ar, ag, ab, 0.38f);
    draw_rect(b, x, y + 2.0f, 1.0f, h - 3.0f, ar, ag, ab, 0.38f);
    draw_rect(b, x + w - 1.0f, y + 2.0f, 1.0f, h - 3.0f, ar, ag, ab, 0.38f);
}

static void draw_text(HudBatch *b, float x, float y, float scale,
                      float r, float g, float bl, float a, const char *s) {
    if (!s) return;
    float cx = x;
    float gw = 5.0f * scale;
    float gh = 7.0f * scale;
    float adv = 6.0f * scale;
    for (const char *p = s; *p; ++p) {
        unsigned char uc = (unsigned char)*p;
        if (uc < 32 || uc > 126) uc = ' ';
        if (uc != ' ') {
            int idx = (int)uc - 32;
            int gx = (idx % ATLAS_COLS) * CELL_W + 1;
            int gy = (idx / ATLAS_COLS) * CELL_H + 1;
            float u0 = (float)gx / (float)ATLAS_W;
            float v0 = (float)gy / (float)ATLAS_H;
            float u1 = (float)(gx + 5) / (float)ATLAS_W;
            float v1 = (float)(gy + 7) / (float)ATLAS_H;
            /* Subtle drop shadow + foreground glyph */
            push_quad(b, cx + 1.0f, y + 1.0f, cx + gw + 1.0f, y + gh + 1.0f,
                      u0, v0, u1, v1, 0.0f, 0.0f, 0.0f, a * 0.70f);
            push_quad(b, cx, y, cx + gw, y + gh, u0, v0, u1, v1, r, g, bl, a);
        }
        cx += adv;
    }
}

static const char *fpga_preset_short(int preset) {
    switch (preset % 3) {
        case 1:  return "P1 SHARP/SYNTH 1x4";
        case 2:  return "P2 GAUSS/NV 2x2";
        default: return "P0 EMBOS/NEON 2x2";
    }
}

int hud_init(HudOverlay *h, int visible) {
    if (!h) return -1;
    memset(h, 0, sizeof(*h));
    h->visible = visible ? 1 : 0;

    h->prog = build_hud_prog();
    if (!h->prog) return -1;
    h->u_tex = glGetUniformLocation(h->prog, "uTex");
    build_font_atlas(&h->atlas_tex);

    glGenBuffers(1, &h->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, h->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(HUD_MAX_VERTS * sizeof(HudVert)), NULL, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    h->vert_buf = malloc((size_t)HUD_MAX_VERTS * sizeof(HudVert));
    if (!h->vert_buf) return -1;

    poll_sys_telemetry(h);
    return 0;
}

void hud_toggle(HudOverlay *h) {
    if (!h) return;
    h->visible = !h->visible;
    printf("[hud] Telemetry overlay: %s\n", h->visible ? "ON" : "OFF");
}

void hud_push_frametime(HudOverlay *h, float ms) {
    if (!h) return;
    if (ms < 0.0f) ms = 0.0f;
    if (ms > 200.0f) ms = 200.0f;
    h->hist_ms[h->hist_idx] = ms;
    h->hist_idx = (h->hist_idx + 1) % HUD_HIST_LEN;
    if (h->hist_count < HUD_HIST_LEN) h->hist_count++;
}

void hud_render(HudOverlay *h, const HudMetrics *m) {
    if (!h || !h->visible || !m || m->win_w <= 0 || m->win_h <= 0 || !h->prog || !h->vert_buf) return;

    poll_sys_telemetry(h);

    HudVert *buf = (HudVert *)h->vert_buf;

    HudBatch b = { buf, 0, HUD_MAX_VERTS, m->win_w, m->win_h };
    float sc = (float)m->win_h / 720.0f;
    if (sc < 0.85f) sc = 0.85f;
    if (sc > 1.50f) sc = 1.50f;
    float ts = 2.0f * sc;       /* standard 10x14 glyph */
    float pad = 12.0f * sc;
    float mx = 16.0f * sc;
    float my = 16.0f * sc;

    /* ------------------------------------------------------------------ */
    /* 1. Top-Left Hardware & Render Telemetry Panel                      */
    /* ------------------------------------------------------------------ */
    int has_hwmon = (h->has_power || h->has_ps_temp || h->has_pl_temp);
    int show_ip = m->fpga_available ? 1 : 0;

    const char *hdr_line = "KV260 HETEROGENEOUS TELEMETRY";
    char fps_line[128] = "";
    float fps_r = 0.30f, fps_g = 0.96f, fps_b = 0.54f;
    if (m->recording_offline) {
        snprintf(fps_line, sizeof(fps_line), "REC - offline, fixed 25 fps timestep");
        fps_r = 1.00f; fps_g = 0.78f; fps_b = 0.30f;
    } else {
        fps_r = (m->fps >= 24.0f) ? 0.30f : 1.00f;
        fps_g = (m->fps >= 24.0f) ? 0.96f : ((m->fps >= 18.0f) ? 0.78f : 0.35f);
        fps_b = (m->fps >= 24.0f) ? 0.54f : ((m->fps >= 18.0f) ? 0.25f : 0.35f);
        float show_max = (m->worst_ms > m->frame_ms) ? m->worst_ms : m->frame_ms;
        snprintf(fps_line, sizeof(fps_line), "FPS %4.1f | %4.1f ms (MAX %4.1f)",
                 m->fps, m->frame_ms, show_max);
    }

    char gpu_line[128];
    snprintf(gpu_line, sizeof(gpu_line), "GPU: %dx%d->%dx%d T%d %dxMSAA",
             m->vp_w, m->vp_h, m->win_w, m->win_h, m->dyn_tier, m->msaa);

    char geo_line[128];
    unsigned total_v = m->verts_main + m->verts_cars;
    snprintf(geo_line, sizeof(geo_line), "GEO: %u DRAWS | %.1fK VERTS",
             m->draws, (float)total_v / 1000.0f);

    char pl_line[128];
    float pl_r = 0.32f, pl_g = 1.00f, pl_b = 0.56f;
    if (m->fpga_hw_fault) {
        snprintf(pl_line, sizeof(pl_line), "PL : HW TIMEOUT - DMA SAFE HALT");
        pl_r = 1.0f; pl_g = 0.35f; pl_b = 0.35f;
    } else if (!m->fpga_available) {
        snprintf(pl_line, sizeof(pl_line), "PL : SW MODE (NO UIO OVERLAY)");
        pl_r = 0.68f; pl_g = 0.72f; pl_b = 0.78f;
    } else if (!m->fpga_visible) {
        snprintf(pl_line, sizeof(pl_line), "PL : STANDBY | %s (KEY F)",
                 fpga_preset_short(m->fpga_preset));
        pl_r = 0.98f; pl_g = 0.76f; pl_b = 0.28f;
    } else {
        float px_per_sec = (m->fpga_ms > 0.01f)
            ? ((m->fpga_fullres ? (1280.0f * 720.0f) : (320.0f * 180.0f)) / (m->fpga_ms * 1000.0f))
            : 0.0f;
        snprintf(pl_line, sizeof(pl_line), "PL : %.2fms %ukCY %.0fMP/s %s",
                 m->fpga_ms, (unsigned)((m->fpga_cycles + 500u) / 1000u), px_per_sec,
                 fpga_preset_short(m->fpga_preset));
    }

    const char *ip_line = "IP (synth): 6.9%LUT 4.5%BRAM 3.9%DSP";
    char sys_line[128];
    snprintf(sys_line, sizeof(sys_line), "SYS: CPU %4.1f%% | %.0f MB RSS",
             h->has_cpu ? h->cpu_pct : 0.0f, h->rss_mb);

    char pwr_line[128] = "";
    if (has_hwmon) {
        if (h->has_power && h->has_ps_temp && h->has_pl_temp) {
            snprintf(pwr_line, sizeof(pwr_line), "PWR: %4.2fW | PS %4.1fC | PL %4.1fC",
                     h->power_w, h->ps_temp_c, h->pl_temp_c);
        } else if (h->has_power && h->has_ps_temp) {
            snprintf(pwr_line, sizeof(pwr_line), "PWR: %4.2fW | SoC %4.1fC",
                     h->power_w, h->ps_temp_c);
        } else if (h->has_power) {
            snprintf(pwr_line, sizeof(pwr_line), "PWR: %4.2fW (INA260 SOM)", h->power_w);
        } else if (h->has_ps_temp && h->has_pl_temp) {
            snprintf(pwr_line, sizeof(pwr_line), "TMP: PS %4.1fC | PL %4.1fC (AMS)",
                     h->ps_temp_c, h->pl_temp_c);
        } else {
            snprintf(pwr_line, sizeof(pwr_line), "TMP: SoC %4.1fC",
                     h->has_ps_temp ? h->ps_temp_c : h->pl_temp_c);
        }
    }

    size_t max_chars = strlen(hdr_line);
    const char *p1_lines[7] = {
        fps_line, gpu_line, geo_line, pl_line,
        show_ip ? ip_line : "", sys_line, pwr_line
    };
    for (int i = 0; i < 7; ++i) {
        size_t n = strlen(p1_lines[i]);
        if (n > max_chars) max_chars = n;
    }

    float pw = 576.0f * sc;
    float needed_pw = 2.0f * pad + (float)max_chars * 6.0f * ts;
    if (needed_pw > pw) pw = needed_pw;
    float ph = ((has_hwmon ? 208.0f : 188.0f) - (show_ip ? 0.0f : 20.0f)) * sc;
    draw_panel(&b, mx, my, pw, ph, 0.04f, 0.06f, 0.11f, 0.80f, 0.16f, 0.88f, 0.96f);

    draw_text(&b, mx + pad, my + 10.0f * sc, ts, 0.22f, 0.94f, 1.00f, 1.0f, hdr_line);

    /* Live FPS + frametime + sparkline (or offline capture banner) */
    float gx = mx + pad;
    float gy = my + 52.0f * sc;
    float gw = pw - 2.0f * pad;
    float gh = 24.0f * sc;
    draw_text(&b, mx + pad, my + 32.0f * sc, ts, fps_r, fps_g, fps_b, 1.0f, fps_line);
    if (m->recording_offline) {
        draw_rect(&b, gx, gy, gw, gh, 0.02f, 0.03f, 0.06f, 0.75f);
        const char *off_lbl = "OFFLINE CAPTURE (NOT REAL-TIME)";
        float off_w = (float)strlen(off_lbl) * 6.0f * ts - ts;
        float off_x = gx + (gw - off_w) * 0.5f;
        float off_y = gy + (gh - 7.0f * ts) * 0.5f;
        draw_text(&b, off_x, off_y, ts, 0.62f, 0.74f, 0.84f, 0.92f, off_lbl);
    } else {
        /* 48-sample frametime sparkline bar chart */
        draw_rect(&b, gx, gy, gw, gh, 0.02f, 0.03f, 0.06f, 0.75f);
        /* 40 ms target guideline (25 FPS DRM pacing) */
        float target_y = gy + gh * (1.0f - 40.0f / 70.0f);
        draw_rect(&b, gx, target_y, gw, 1.0f, 0.95f, 0.75f, 0.20f, 0.45f);
        if (h->hist_count > 0) {
            float bw = gw / (float)HUD_HIST_LEN;
            for (int i = 0; i < HUD_HIST_LEN; ++i) {
                int idx = (h->hist_idx + i) % HUD_HIST_LEN;
                float v = h->hist_ms[idx];
                if (v <= 0.0f) continue;
                float frac = v / 70.0f;
                if (frac > 1.0f) frac = 1.0f;
                float bh = frac * (gh - 2.0f);
                float br = (v <= 42.0f) ? 0.22f : 1.00f;
                float bg = (v <= 42.0f) ? 0.90f : ((v <= 52.0f) ? 0.68f : 0.28f);
                float bb = (v <= 42.0f) ? 0.88f : ((v <= 52.0f) ? 0.18f : 0.28f);
                draw_rect(&b, gx + (float)i * bw + 1.0f, gy + gh - 1.0f - bh,
                          bw > 2.0f ? bw - 1.5f : bw, bh, br, bg, bb, 0.92f);
            }
        }
    }

    draw_text(&b, mx + pad, my + 84.0f * sc, ts, 0.90f, 0.94f, 0.98f, 1.0f, gpu_line);
    draw_text(&b, mx + pad, my + 104.0f * sc, ts, 0.78f, 0.84f, 0.92f, 1.0f, geo_line);
    draw_text(&b, mx + pad, my + 124.0f * sc, ts, pl_r, pl_g, pl_b, 1.0f, pl_line);

    float next_y = my + 144.0f * sc;
    if (show_ip) {
        draw_text(&b, mx + pad, next_y, ts, 0.64f, 0.84f, 0.96f, 1.0f, ip_line);
        next_y += 20.0f * sc;
    }

    draw_text(&b, mx + pad, next_y, ts, 0.82f, 0.86f, 0.92f, 1.0f, sys_line);
    next_y += 20.0f * sc;

    if (has_hwmon) {
        draw_text(&b, mx + pad, next_y, ts, 1.00f, 0.78f, 0.34f, 1.0f, pwr_line);
    }

    char line[128];

    /* ------------------------------------------------------------------ */
    /* 2. Presentation Chapter Banner (below Top-Left panel)              */
    /* ------------------------------------------------------------------ */
    if (m->pres_active) {
        float by = my + ph + 10.0f * sc;
        float bh = 74.0f * sc;
        snprintf(line, sizeof(line), "DEMO %02d/%02d  %s",
                 m->pres_chapter, m->pres_chapters_total,
                 m->pres_title ? m->pres_title : "");
        size_t title_len = strlen(line);
        size_t sub_len = m->pres_subtitle ? strlen(m->pres_subtitle) : 0u;
        size_t max_banner = (title_len > sub_len) ? title_len : sub_len;
        float needed_w = 2.0f * pad + (float)max_banner * 6.0f * ts;
        float bw_pan = (needed_w > pw) ? needed_w : pw;
        draw_panel(&b, mx, by, bw_pan, bh, 0.05f, 0.04f, 0.12f, 0.84f, 1.00f, 0.28f, 0.68f);

        draw_text(&b, mx + pad, by + 10.0f * sc, ts, 1.00f, 0.56f, 0.84f, 1.0f, line);

        if (m->pres_subtitle) {
            draw_text(&b, mx + pad, by + 32.0f * sc, ts, 0.92f, 0.95f, 0.98f, 1.0f,
                      m->pres_subtitle);
        }

        float pbx = mx + pad;
        float pby = by + bh - 14.0f * sc;
        float pbw = bw_pan - 2.0f * pad;
        float prog = m->pres_progress;
        if (prog < 0.0f) prog = 0.0f;
        if (prog > 1.0f) prog = 1.0f;
        draw_rect(&b, pbx, pby, pbw, 5.0f * sc, 0.14f, 0.12f, 0.24f, 0.90f);
        draw_rect(&b, pbx, pby, pbw * prog, 5.0f * sc, 0.18f, 0.92f, 0.96f, 0.96f);
    }

    /* ------------------------------------------------------------------ */
    /* 3. Bottom-Left Vehicle & Scene Telemetry Pill                      */
    /* ------------------------------------------------------------------ */
    int bottom_strip = (m->fpga_available && m->fpga_visible && (m->fpga_preset % 3) == 1);
    float vh = 68.0f * sc;
    char veh_line[128];
    snprintf(veh_line, sizeof(veh_line), "%s (%s) | %s",
             m->mode_name ? m->mode_name : "DRIVE",
             m->cam_name ? m->cam_name : "CHASE",
             m->mood_name ? m->mood_name : "");
    float vw = 496.0f * sc;
    float needed_vw = 2.0f * pad + (float)strlen(veh_line) * 6.0f * ts;
    if (needed_vw > vw) vw = needed_vw;
    float vy = bottom_strip ? ((float)m->win_h - 246.0f * sc) : ((float)m->win_h - my - vh);
    draw_panel(&b, mx, vy, vw, vh, 0.04f, 0.06f, 0.11f, 0.80f, 1.00f, 0.62f, 0.22f);

    const char *state_tag = "CRUISE";
    float sr = 0.24f, sg = 0.94f, sb = 0.86f;
    if (m->braking) {
        state_tag = "BRAKE";
        sr = 1.00f; sg = 0.30f; sb = 0.30f;
    } else if (m->boosting) {
        state_tag = "TURBO";
        sr = 1.00f; sg = 0.72f; sb = 0.16f;
    } else if (m->mode_name && strcmp(m->mode_name, "FREEWALK") == 0) {
        state_tag = "AERIAL";
        sr = 0.72f; sg = 0.64f; sb = 1.00f;
    } else if (m->mode_name && strcmp(m->mode_name, "AUTOPILOT") == 0) {
        state_tag = "CINEMA";
        sr = 1.00f; sg = 0.56f; sb = 0.84f;
    }

    snprintf(line, sizeof(line), "%3.0f KM/H", m->speed_kmh);
    draw_text(&b, mx + pad, vy + 11.0f * sc, 2.5f * sc, 1.0f, 0.96f, 0.88f, 1.0f, line);
    draw_text(&b, mx + 158.0f * sc, vy + 13.0f * sc, ts, sr, sg, sb, 1.0f, state_tag);
    draw_text(&b, mx + pad, vy + 41.0f * sc, ts, 0.86f, 0.90f, 0.96f, 1.0f, veh_line);

    /* ------------------------------------------------------------------ */
    /* Flush single GLES 2.0 draw call                                    */
    /* ------------------------------------------------------------------ */
    if (b.count > 0) {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, m->win_w, m->win_h);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glDisable(GL_STENCIL_TEST);
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        glUseProgram(h->prog);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, h->atlas_tex);
        if (h->u_tex >= 0) glUniform1i(h->u_tex, 0);

        glBindBuffer(GL_ARRAY_BUFFER, h->vbo);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)((size_t)b.count * sizeof(HudVert)), buf);
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glEnableVertexAttribArray(2);
        glDisableVertexAttribArray(3);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(HudVert), (const void *)0);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(HudVert), (const void *)(2 * sizeof(float)));
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(HudVert), (const void *)(4 * sizeof(float)));
        glDrawArrays(GL_TRIANGLES, 0, b.count);

        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glDisable(GL_BLEND);
        glDepthMask(GL_TRUE);
    }
}

void hud_get_sys_stats(const HudOverlay *h, float *cpu_pct, float *rss_mb,
                       float *power_w, float *ps_temp_c, float *pl_temp_c) {
    if (cpu_pct)   *cpu_pct   = (h && h->has_cpu)     ? h->cpu_pct   : -1.0f;
    if (rss_mb)    *rss_mb    = h                     ? h->rss_mb    : -1.0f;
    if (power_w)   *power_w   = (h && h->has_power)   ? h->power_w   : -1.0f;
    if (ps_temp_c) *ps_temp_c = (h && h->has_ps_temp) ? h->ps_temp_c : -1.0f;
    if (pl_temp_c) *pl_temp_c = (h && h->has_pl_temp) ? h->pl_temp_c : -1.0f;
}

void hud_cleanup(HudOverlay *h) {
    if (!h) return;
    free(h->vert_buf);
    h->vert_buf = NULL;
    if (h->vbo)       { glDeleteBuffers(1, &h->vbo); h->vbo = 0; }
    if (h->atlas_tex) { glDeleteTextures(1, &h->atlas_tex); h->atlas_tex = 0; }
    if (h->prog)      { glDeleteProgram(h->prog); h->prog = 0; }
}
