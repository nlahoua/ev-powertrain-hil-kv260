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
    { "tag.meas",            "[GEM]",    "[MEAS]" },
    { "tag.calc",            "[BER]",    "[CALC]" },
    { "tag.ref",             "[SOLL]",   "[REF]" },
    { "tag.est",             "[SCHÄTZ]", "[EST]" },
    { "banner.app",          "OCEAN DRIVE E", "OCEAN DRIVE E" },
    { "banner.live",         "LIVE", "LIVE" },
    { "banner.freeze",       "FROZEN", "FROZEN" },
    { "banner.timelapse",    "ZEITRAFFER THERMIK (SIM-07) – NUR THERMISCHE ZEITACHSE SKALIERT",
                             "THERMAL TIME-LAPSE (SIM-07) – THERMAL TIME AXIS SCALED ONLY" },
    { "banner.sim_clock",    "SIM", "SIM" },
    { "banner.wall_clock",   "RT", "RT" },
    { "banner.lang",         "DE", "EN" },
    { "banner.mode",         "MODUS", "MODE" },
    { "banner.act",          "AKT", "ACT" },
    { "nav.sub",             "KV260 HIL", "KV260 HIL" },
    { "nav.tab.a",           "A · TWIN", "A · TWIN" },
    { "nav.tab.b",           "B · SPLIT", "B · SPLIT" },
    { "nav.tab.c",           "C · LABOR", "C · LAB" },
    { "nav.tab.d",           "D · FOKUS", "D · FOCUS" },
    { "nav.tab.e",           "E · RÖNTGEN", "E · X-RAY" },
    { "twin.hdr.motor",      "3D IPMSM & SiC-INVERTER DIGITAL TWIN  |  8-POL NdFeB · 20 kHz LIVE",
                             "3D IPMSM & SiC-INVERTER DIGITAL TWIN  |  8-POLE NdFeB · 20 kHz LIVE" },
    { "twin.hdr.motor_short","3D IPMSM & SiC DIGITAL TWIN  |  8-POL · 20 kHz",
                             "3D IPMSM & SiC DIGITAL TWIN  |  8-POLE · 20 kHz" },
    { "twin.hdr.road",       "3D FAHRZEUG-STRECKENSIMULATION (SIM-08)  |  [V] 3D-Motor-Twin",
                             "3D VEHICLE ROAD SIMULATION (SIM-08)  |  [V] 3D Motor Twin" },
    { "twin.leg.is",         "Cyan: i_s Vektor", "Cyan: i_s Vector" },
    { "twin.leg.d",          "Grün: d-Achse", "Green: d-Axis" },
    { "twin.leg.th",         "Amber: θ_est", "Amber: θ_est" },
    { "twin.leg.tmag",       "Magnet: T_mag NN", "Magnet: T_mag NN" },
    { "twin.leg.road",       "[V] Straße", "[V] Road" },
    { "kpi.speed",           "DREHZAHL / SPEED", "SPEED / VELOCITY" },
    { "kpi.torque",          "DREHMOMENT / TORQUE", "TORQUE / CURRENT" },
    { "kpi.power",           "LEISTUNG / POWER", "POWER / EFFICIENCY" },
    { "kpi.magnet",          "ROTOR-MAGNET (PL-NN)", "ROTOR MAGNET (PL-NN)" },
    { "act.pill.0",          "0 Auftakt", "0 Prologue" },
    { "act.pill.1",          "1 Zeitskalen", "1 Timescales" },
    { "act.pill.2",          "2 Regelung", "2 Control" },
    { "act.pill.3",          "3 Sensorlos", "3 Sensorless" },
    { "act.pill.4",          "4 Thermik-NN", "4 Thermal NN" },
    { "act.pill.5",          "5 Fehler", "5 Faults" },
    { "act.pill.6",          "6 Determinismus", "6 Determinism" },
    { "mode.a",              "A: COCKPIT (3D + TELEMETRIE)", "A: COCKPIT (3D + TELEMETRY)" },
    { "mode.b",              "B: SPLIT (3D + LIVE-GRAPHEN)", "B: SPLIT (3D + LIVE PLOTS)" },
    { "mode.c",              "C: ENGINEERING (MULTI-GRAPH)", "C: ENGINEERING (MULTI-PLOT)" },
    { "mode.d",              "D: INSPEKTOR (DETAIL + FORMEL)", "D: INSPECTOR (DETAIL + FORMULA)" },
    { "mode.e",              "E: X-RAY (ARCHITEKTUR + LATENZ)", "E: X-RAY (ARCHITECTURE + LATENCY)" },
    { "g01.title",           "VIS-01 • OSZILLOSKOP (ia, ib, ic & PWM)", "VIS-01 • OSCILLOSCOPE (ia, ib, ic & PWM)" },
    { "g01.gates",           "GATES A/B/C & PWM", "GATES A/B/C & PWM" },
    { "g02.title",           "VIS-02 • id-iq STROMEBENE (MTPA & FELDSCHWÄCHUNG)", "VIS-02 • id-iq CURRENT PLANE (MTPA & FW)" },
    { "g03.title",           "VIS-03 • 4096-PKT HANN-FFT SPEKTRUM", "VIS-03 • 4096-PT HANN FFT SPECTRUM" },
    { "g04.title",           "VIS-04 • STROMREGELKREIS BODE (H1 & 1,5·Ts)", "VIS-04 • CURRENT-LOOP BODE (H1 & 1.5·Ts)" },
    { "g05.title",           "VIS-05 • GEBERLOS HFI LOCK-IN & WINKELFEHLER", "VIS-05 • SENSORLESS HFI LOCK-IN & ANGLE ERR" },
    { "g06.title",           "VIS-06 • MAGNET- & WICKLUNGSTEMPERATUR (NN)", "VIS-06 • MAGNET & WINDING TEMP (NN DERATE)" },
    { "g07.title",           "VIS-07 • FAHRZEUGDYNAMIK, ACC-PID & BATTERIE", "VIS-07 • VEHICLE DYNAMICS, ACC PID & BATTERY" },
    { "g08.title",           "VIS-08 • WIRKUNGSGRADKENNFELD η(n, Te)", "VIS-08 • EFFICIENCY MAP η(n, Te)" },
    { "g09.title",           "VIS-09 • LIVE FLOAT64-VALIDIERUNG (VAL-01)", "VIS-09 • LIVE FLOAT64 VALIDATION (VAL-01)" },
    { "g10.title",           "VIS-10 • ECHTZEIT-DETERMINISMUS & HARDWARE-BUDGET", "VIS-10 • REAL-TIME DETERMINISM & HW BUDGET" },
    { "g11.title",           "VIS-11 • ZYNQ ULTRASCALE+ XCK26 SoC-FLOORPLAN & INTERCONNECT",
                             "VIS-11 • ZYNQ ULTRASCALE+ XCK26 SoC FLOORPLAN & INTERCONNECT" },
    { "g11.die_pl",          "PL · FPGA FABRIC", "PL · FPGA FABRIC" },
    { "g11.die_ps",          "PS · PROCESSING SYSTEM", "PS · PROCESSING SYSTEM" },
    { "g12.title",           "VIS-12/20 • ZEITSKALEN-LEITER & KONTINUIERLICHER ZOOM", "VIS-12/20 • TIMESCALE LADDER & CONTINUOUS ZOOM" },
    { "g17.title",           "VIS-17 • MATHEMATIK / THEORIE", "VIS-17 • ANALYTICAL MODEL / THEORY" },
    { "menu.on",             "EIN", "ON" },
    { "menu.off",            "AUS", "OFF" },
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
            if (ctx && ctx->lang == DASH_LANG_DE) {
                return FALLBACK_TABLE[i].de;
            }
            return FALLBACK_TABLE[i].en;
        }
    }
    return key;
}

const char *dash_i18n_lang_code(const DashI18n *ctx) {
    if (ctx && ctx->lang == DASH_LANG_DE) return "DE";
    return "EN";
}
