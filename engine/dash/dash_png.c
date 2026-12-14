/* SPDX-License-Identifier: MIT */
#include "dash_png.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *FORMULA_SLUGS[DASH_FORMULA_COUNT] = {
    "ipmsm_dq",
    "mtpa_fw",
    "harmonics",
    "bode_delay",
    "hfi_lockin",
    "thermal_ode",
    "vehicle_acc",
    "energy_bal"
};

const char *dash_formula_slug(DashFormulaId id) {
    if ((unsigned)id >= (unsigned)DASH_FORMULA_COUNT) return "ipmsm_dq";
    return FORMULA_SLUGS[id];
}

static uint32_t read_u32_le(const uint8_t b[4]) {
    return ((uint32_t)b[0])
         | ((uint32_t)b[1] << 8)
         | ((uint32_t)b[2] << 16)
         | ((uint32_t)b[3] << 24);
}

int dash_rgba_load_file(const char *path, DashRgbaImage *out) {
    FILE *fp;
    uint8_t hdr[8];
    uint32_t w, h;
    size_t nbytes;
    uint8_t *buf;

    if (!path || !out) return 0;
    memset(out, 0, sizeof(*out));

    fp = fopen(path, "rb");
    if (!fp) return 0;

    if (fread(hdr, 1u, 8u, fp) != 8u) {
        fclose(fp);
        return 0;
    }

    w = read_u32_le(hdr + 0);
    h = read_u32_le(hdr + 4);
    if (w == 0u || h == 0u || w > 4096u || h > 4096u) {
        fclose(fp);
        return 0;
    }

    nbytes = (size_t)w * (size_t)h * 4u;
    buf = (uint8_t *)malloc(nbytes);
    if (!buf) {
        fclose(fp);
        return 0;
    }

    if (fread(buf, 1u, nbytes, fp) != nbytes) {
        free(buf);
        fclose(fp);
        return 0;
    }

    fclose(fp);
    out->width = w;
    out->height = h;
    out->pixels = buf;
    return 1;
}

void dash_rgba_free(DashRgbaImage *img) {
    if (!img) return;
    free(img->pixels);
    img->pixels = NULL;
    img->width = 0u;
    img->height = 0u;
}

#ifndef DASH_NO_GLES
static int load_formula_try_dirs(const char *assets_dir, const char *slug, DashRgbaImage *out) {
    const char *dirs[4];
    char path[384];
    int i;

    dirs[0] = (assets_dir && assets_dir[0] != '\0') ? assets_dir : NULL;
    dirs[1] = "dash/assets";
    dirs[2] = "engine/dash/assets";
    dirs[3] = "./assets";

    for (i = 0; i < 4; ++i) {
        if (!dirs[i]) continue;
        snprintf(path, sizeof(path), "%s/formula_%s.rgba", dirs[i], slug);
        if (dash_rgba_load_file(path, out)) {
            return 1;
        }
    }
    return 0;
}

int dash_formula_bank_init(DashFormulaBank *bank, const char *assets_dir) {
    int i;
    int ok_count = 0;

    if (!bank) return 0;
    memset(bank, 0, sizeof(*bank));

    for (i = 0; i < (int)DASH_FORMULA_COUNT; ++i) {
        DashRgbaImage img;
        GLuint tex = 0u;
        if (!load_formula_try_dirs(assets_dir, FORMULA_SLUGS[i], &img)) {
            continue;
        }
        glGenTextures(1, &tex);
        if (!tex) {
            dash_rgba_free(&img);
            continue;
        }
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA,
                     (GLsizei)img.width, (GLsizei)img.height, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, img.pixels);

        bank->tex[i] = tex;
        bank->width[i] = (int)img.width;
        bank->height[i] = (int)img.height;
        bank->loaded[i] = 1;
        dash_rgba_free(&img);
        ++ok_count;
    }

    glBindTexture(GL_TEXTURE_2D, 0);
    return ok_count;
}

void dash_formula_bank_cleanup(DashFormulaBank *bank) {
    int i;
    if (!bank) return;
    for (i = 0; i < (int)DASH_FORMULA_COUNT; ++i) {
        if (bank->tex[i]) {
            glDeleteTextures(1, &bank->tex[i]);
            bank->tex[i] = 0u;
        }
        bank->loaded[i] = 0;
    }
}
#endif /* DASH_NO_GLES */
