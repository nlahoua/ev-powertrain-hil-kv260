/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Bilingual Dashboard Internationalization (VIS-19)
 * Loads external key=value UTF-8 files (de.txt default, en.txt) with embedded fallback.
 */
#ifndef DASH_I18N_H
#define DASH_I18N_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DASH_I18N_MAX_ENTRIES 256u
#define DASH_I18N_KEY_MAX     48u
#define DASH_I18N_VAL_MAX     160u

typedef enum {
    DASH_LANG_DE = 0,
    DASH_LANG_EN = 1
} DashLang;

typedef struct {
    char key[DASH_I18N_KEY_MAX];
    char val[DASH_I18N_VAL_MAX];
} DashI18nEntry;

typedef struct {
    DashLang      lang;
    char          base_dir[256];
    DashI18nEntry entries[DASH_I18N_MAX_ENTRIES];
    size_t        count;
    int           loaded_from_file;
} DashI18n;

/* Initialize with base directory (e.g. "dash/i18n" or "engine/dash/i18n") and default DE */
int         dash_i18n_init(DashI18n *ctx, const char *base_dir, DashLang lang);
int         dash_i18n_set_lang(DashI18n *ctx, DashLang lang);
int         dash_i18n_toggle_lang(DashI18n *ctx);
const char *dash_i18n_get(const DashI18n *ctx, const char *key);
const char *dash_i18n_lang_code(const DashI18n *ctx);

#ifdef __cplusplus
}
#endif

#endif /* DASH_I18N_H */
