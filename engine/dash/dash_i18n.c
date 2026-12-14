/* SPDX-License-Identifier: MIT */
#include "dash_i18n.h"

#include <stdio.h>
#include <string.h>

typedef struct {
    const char *key;
    const char *de;
    const char *en;
} DashI18nFallback;

static const DashI18nFallback FALLBACK_TABLE[] = {
    { "tag.meas",        "[GEM]",    "[MEAS]" },
    { "tag.calc",        "[BER]",    "[CALC]" },
    { "tag.ref",         "[SOLL]",   "[REF]" },
    { "tag.est",         "[SCHÄTZ]", "[EST]" },
    { "banner.app",      "OCEAN DRIVE E • KV260 HIL-PRÜFSTAND", "OCEAN DRIVE E • KV260 HIL TESTBENCH" },
    { "banner.live",     "LIVE", "LIVE" },
    { "banner.freeze",   "EINGEFROREN", "FROZEN" },
    { "banner.timelapse","ZEITRAFFER THERMIK – NUR THERMISCHE ZEITACHSE SKALIERT",
                         "THERMAL TIME-LAPSE – THERMAL TIME AXIS SCALED ONLY" },
    { "banner.sim_clock","SIM-ZEIT", "SIM TIME" },
    { "banner.wall_clock","ECHTZEIT", "WALL TIME" },
    { "banner.lang",     "DE", "EN" },
    { "banner.mode",     "MODUS", "MODE" },
    { "banner.act",      "AKT", "ACT" },
    { "mode.a",          "A: COCKPIT (3D + TELEMETRIE)", "A: COCKPIT (3D + TELEMETRY)" },
    { "mode.b",          "B: SPLIT (3D + LIVE-GRAPHEN)", "B: SPLIT (3D + LIVE PLOTS)" },
    { "mode.c",          "C: ENGINEERING (MULTI-GRAPH)", "C: ENGINEERING (MULTI-PLOT)" },
    { "mode.d",          "D: INSPEKTOR (DETAIL + FORMEL)", "D: INSPECTOR (DETAIL + FORMULA)" },
    { "mode.e",          "E: X-RAY (ARCHITEKTUR + LATENZ)", "E: X-RAY (ARCHITECTURE + LATENCY)" },
    { "g01.title",       "VIS-01 • OSZILLOSKOP (ia, ib, ic & PWM)", "VIS-01 • OSCILLOSCOPE (ia, ib, ic & PWM)" },
    { "g02.title",       "VIS-02 • id-iq STROMEBENE (MTPA & FELDSCHWÄCHUNG)", "VIS-02 • id-iq CURRENT PLANE (MTPA & FW)" },
    { "g03.title",       "VIS-03 • 4096-PKT HANN-FFT SPEKTRUM", "VIS-03 • 4096-PT HANN FFT SPECTRUM" },
    { "g04.title",       "VIS-04 • STROMREGELKREIS BODE (H1 & 1,5·Ts)", "VIS-04 • CURRENT-LOOP BODE (H1 & 1.5·Ts)" },
    { "g05.title",       "VIS-05 • GEBERLOS HFI LOCK-IN & WINKELFEHLER", "VIS-05 • SENSORLESS HFI LOCK-IN & ANGLE ERR" },
    { "g06.title",       "VIS-06 • MAGNET- & WICKLUNGSTEMPERATUR (NN)", "VIS-06 • MAGNET & WINDING TEMP (NN DERATE)" },
    { "g07.title",       "VIS-07 • FAHRZEUGDYNAMIK, ACC-PID & BATTERIE", "VIS-07 • VEHICLE DYNAMICS, ACC PID & BATTERY" },
    { "g08.title",       "VIS-08 • WIRKUNGSGRADKENNFELD η(n, Te)", "VIS-08 • EFFICIENCY MAP η(n, Te)" },
    { "g09.title",       "VIS-09 • LIVE FLOAT64-VALIDIERUNG (VAL-01)", "VIS-09 • LIVE FLOAT64 VALIDATION (VAL-01)" },
    { "g10.title",       "VIS-10 • ECHTZEIT-DETERMINISMUS & HARDWARE-BUDGET", "VIS-10 • REAL-TIME DETERMINISM & HW BUDGET" },
    { "g11.title",       "VIS-11 • K26C ARCHITEKTUR X-RAY (5 ENGINES)", "VIS-11 • K26C ARCHITECTURE X-RAY (5 ENGINES)" },
    { "g12.title",       "VIS-12/20 • ZEITSKALEN-LEITER & KONTINUIERLICHER ZOOM", "VIS-12/20 • TIMESCALE LADDER & CONTINUOUS ZOOM" },
    { "menu.on",         "EIN", "ON" },
    { "menu.off",        "AUS", "OFF" },
    { NULL, NULL, NULL }
};

static void copy_str(char *dst, size_t dst_sz, const char *src) {
    size_t n;
    if (!dst || dst_sz == 0u) return;
    if (!src) {
        dst[0] = '\0';
        return;
    }
    n = strlen(src);
    if (n >= dst_sz) n = dst_sz - 1u;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static void trim_crlf(char *s) {
    size_t n = strlen(s);
    while (n > 0u && (s[n - 1u] == '\n' || s[n - 1u] == '\r' || s[n - 1u] == ' ' || s[n - 1u] == '\t')) {
        s[--n] = '\0';
    }
}

static int parse_file(DashI18n *ctx, const char *path) {
    FILE *fp = fopen(path, "rb");
    char line[256];
    if (!fp) return 0;

    ctx->count = 0u;
    while (fgets(line, (int)sizeof(line), fp) != NULL) {
        char *p = line;
        char *eq;
        trim_crlf(p);
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '\0' || *p == '#') continue;
        /* Skip UTF-8 BOM if present */
        if ((unsigned char)p[0] == 0xEFu && (unsigned char)p[1] == 0xBBu && (unsigned char)p[2] == 0xBFu) {
            p += 3;
        }
        eq = strchr(p, '=');
        if (!eq) continue;
        *eq = '\0';
        trim_crlf(p);
        if (*p == '\0') continue;
        if (ctx->count < DASH_I18N_MAX_ENTRIES) {
            DashI18nEntry *e = &ctx->entries[ctx->count++];
            copy_str(e->key, sizeof(e->key), p);
            copy_str(e->val, sizeof(e->val), eq + 1);
        }
    }
    fclose(fp);
    ctx->loaded_from_file = 1;
    return 1;
}

static int try_load_lang_file(DashI18n *ctx, DashLang lang) {
    const char *fname = (lang == DASH_LANG_EN) ? "en.txt" : "de.txt";
    const char *candidates[4];
    char path[384];
    int i;

    candidates[0] = ctx->base_dir[0] ? ctx->base_dir : NULL;
    candidates[1] = "dash/i18n";
    candidates[2] = "engine/dash/i18n";
    candidates[3] = "./i18n";

    ctx->count = 0u;
    ctx->loaded_from_file = 0;

    for (i = 0; i < 4; ++i) {
        if (!candidates[i]) continue;
        snprintf(path, sizeof(path), "%s/%s", candidates[i], fname);
        if (parse_file(ctx, path)) {
            return 1;
        }
    }
    return 0;
}

int dash_i18n_init(DashI18n *ctx, const char *base_dir, DashLang lang) {
    if (!ctx) return 0;
    memset(ctx, 0, sizeof(*ctx));
    if (base_dir && base_dir[0] != '\0') {
        copy_str(ctx->base_dir, sizeof(ctx->base_dir), base_dir);
    } else {
        copy_str(ctx->base_dir, sizeof(ctx->base_dir), "dash/i18n");
    }
    ctx->lang = (lang == DASH_LANG_EN) ? DASH_LANG_EN : DASH_LANG_DE;
    return try_load_lang_file(ctx, ctx->lang);
}

int dash_i18n_set_lang(DashI18n *ctx, DashLang lang) {
    if (!ctx) return 0;
    ctx->lang = (lang == DASH_LANG_EN) ? DASH_LANG_EN : DASH_LANG_DE;
    return try_load_lang_file(ctx, ctx->lang);
}

int dash_i18n_toggle_lang(DashI18n *ctx) {
    if (!ctx) return 0;
    return dash_i18n_set_lang(ctx, (ctx->lang == DASH_LANG_DE) ? DASH_LANG_EN : DASH_LANG_DE);
}

const char *dash_i18n_get(const DashI18n *ctx, const char *key) {
    size_t i;
    if (!key) return "";
    if (ctx) {
        for (i = 0u; i < ctx->count; ++i) {
            if (strcmp(ctx->entries[i].key, key) == 0) {
                return ctx->entries[i].val;
            }
        }
    }
    for (i = 0u; FALLBACK_TABLE[i].key != NULL; ++i) {
        if (strcmp(FALLBACK_TABLE[i].key, key) == 0) {
            if (ctx && ctx->lang == DASH_LANG_EN) {
                return FALLBACK_TABLE[i].en;
            }
            return FALLBACK_TABLE[i].de;
        }
    }
    return key;
}

const char *dash_i18n_lang_code(const DashI18n *ctx) {
    if (ctx && ctx->lang == DASH_LANG_EN) return "EN";
    return "DE";
}
