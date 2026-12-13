// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "egl_ctx.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifndef EGL_PLATFORM_GBM_KHR
#define EGL_PLATFORM_GBM_KHR 0x31D7
#endif
#define EGL_PLATFORM_SURFACELESS_MESA_ID 0x31DD

static int find_matching_config(EGLDisplay dpy, const EGLConfig *configs,
                                EGLint num_configs, int offscreen,
                                int target_samples, EGLConfig *out_cfg) {
    EGLint i;
    EGLint req_surf = offscreen ? EGL_PBUFFER_BIT : EGL_WINDOW_BIT;

    for (i = 0; i < num_configs; ++i) {
        EGLint surf_type = 0, rend_type = 0;
        EGLint r = 0, g = 0, b = 0, a = 0;
        EGLint depth = 0, stencil = 0, samples = 0, vis_id = 0;

        if (!eglGetConfigAttrib(dpy, configs[i], EGL_SURFACE_TYPE, &surf_type) ||
            (surf_type & req_surf) != req_surf) {
            continue;
        }
        if (!eglGetConfigAttrib(dpy, configs[i], EGL_RENDERABLE_TYPE, &rend_type) ||
            (rend_type & EGL_OPENGL_ES2_BIT) != EGL_OPENGL_ES2_BIT) {
            continue;
        }
        if (!offscreen) {
            if (!eglGetConfigAttrib(dpy, configs[i], EGL_NATIVE_VISUAL_ID, &vis_id) ||
                vis_id != (EGLint)GBM_FORMAT_ARGB8888) {
                continue;
            }
        }
        if (!eglGetConfigAttrib(dpy, configs[i], EGL_RED_SIZE, &r) ||
            !eglGetConfigAttrib(dpy, configs[i], EGL_GREEN_SIZE, &g) ||
            !eglGetConfigAttrib(dpy, configs[i], EGL_BLUE_SIZE, &b) ||
            !eglGetConfigAttrib(dpy, configs[i], EGL_ALPHA_SIZE, &a)) {
            continue;
        }
        if (r != 8 || g != 8 || b != 8 || a != 8) {
            continue;
        }
        if (!eglGetConfigAttrib(dpy, configs[i], EGL_DEPTH_SIZE, &depth) ||
            !eglGetConfigAttrib(dpy, configs[i], EGL_STENCIL_SIZE, &stencil)) {
            continue;
        }
        if (depth < 24 || stencil < 8) {
            continue;
        }
        if (!eglGetConfigAttrib(dpy, configs[i], EGL_SAMPLES, &samples) ||
            samples != target_samples) {
            continue;
        }

        *out_cfg = configs[i];
        return 0;
    }

    return -1;
}

int egl_ctx_init(EglCtx *e, struct gbm_device *gbm, struct gbm_surface *gbm_surf,
                 int width, int height, int offscreen, int msaa_samples) {
    PFNEGLGETPLATFORMDISPLAYEXTPROC get_platform_display;
    EGLint major = 0, minor = 0;
    EGLint num_configs = 0;
    EGLConfig *configs = NULL;
    EGLint ctx_attribs[] = {
        EGL_CONTEXT_CLIENT_VERSION, 2,
        EGL_NONE
    };
    int cfg_ok = -1;
    int chosen_samples = msaa_samples > 0 ? msaa_samples : 0;

    if (!e || width <= 0 || height <= 0 || (!offscreen && (!gbm || !gbm_surf))) {
        return -1;
    }

    memset(e, 0, sizeof(*e));
    e->dpy = EGL_NO_DISPLAY;
    e->ctx = EGL_NO_CONTEXT;
    e->surf = EGL_NO_SURFACE;
    e->width = width;
    e->height = height;
    e->offscreen = offscreen ? 1 : 0;

    get_platform_display =
        (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
    if (gbm) {
        if (get_platform_display) {
            e->dpy = get_platform_display(EGL_PLATFORM_GBM_KHR, (void *)gbm, NULL);
        }
        if (e->dpy == EGL_NO_DISPLAY) {
            e->dpy = eglGetDisplay((EGLNativeDisplayType)gbm);
        }
    } else {
        /* Headless host build without DRM: Mesa surfaceless platform. */
        if (get_platform_display) {
            e->dpy = get_platform_display(EGL_PLATFORM_SURFACELESS_MESA_ID, EGL_DEFAULT_DISPLAY, NULL);
        }
        if (e->dpy == EGL_NO_DISPLAY) {
            e->dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
        }
    }
    if (e->dpy == EGL_NO_DISPLAY) {
        fprintf(stderr, "egl_ctx_init: eglGetDisplay failed (0x%04x)\n",
                (unsigned)eglGetError());
        return -1;
    }

    if (!eglInitialize(e->dpy, &major, &minor)) {
        fprintf(stderr, "egl_ctx_init: eglInitialize failed (0x%04x)\n",
                (unsigned)eglGetError());
        egl_ctx_cleanup(e);
        return -1;
    }

    if (!eglBindAPI(EGL_OPENGL_ES_API)) {
        fprintf(stderr, "egl_ctx_init: eglBindAPI(EGL_OPENGL_ES_API) failed (0x%04x)\n",
                (unsigned)eglGetError());
        egl_ctx_cleanup(e);
        return -1;
    }

    if (!eglGetConfigs(e->dpy, NULL, 0, &num_configs) || num_configs <= 0) {
        fprintf(stderr, "egl_ctx_init: eglGetConfigs count failed (0x%04x)\n",
                (unsigned)eglGetError());
        egl_ctx_cleanup(e);
        return -1;
    }

    configs = (EGLConfig *)calloc((size_t)num_configs, sizeof(EGLConfig));
    if (!configs) {
        egl_ctx_cleanup(e);
        return -1;
    }

    if (!eglGetConfigs(e->dpy, configs, num_configs, &num_configs)) {
        fprintf(stderr, "egl_ctx_init: eglGetConfigs list failed (0x%04x)\n",
                (unsigned)eglGetError());
        free(configs);
        egl_ctx_cleanup(e);
        return -1;
    }

    if (chosen_samples > 0) {
        cfg_ok = find_matching_config(e->dpy, configs, num_configs, e->offscreen,
                                      chosen_samples, &e->cfg);
        if (cfg_ok != 0) {
            fprintf(stderr, "egl_ctx_init: MSAA %dx config unavailable, falling back to 0x\n",
                    chosen_samples);
            chosen_samples = 0;
        }
    }
    if (cfg_ok != 0) {
        cfg_ok = find_matching_config(e->dpy, configs, num_configs, e->offscreen,
                                      0, &e->cfg);
    }
    free(configs);

    if (cfg_ok != 0) {
        fprintf(stderr,
                "egl_ctx_init: no matching %s RGBA8888 D24 S8 ES2 EGLConfig found\n",
                e->offscreen ? "PBuffer" : "Window(AR24)");
        egl_ctx_cleanup(e);
        return -1;
    }

    if (!e->offscreen) {
        e->surf = eglCreateWindowSurface(e->dpy, e->cfg,
                                         (EGLNativeWindowType)gbm_surf, NULL);
    } else {
        EGLint pbuf_attribs[] = {
            EGL_WIDTH, width,
            EGL_HEIGHT, height,
            EGL_NONE
        };
        e->surf = eglCreatePbufferSurface(e->dpy, e->cfg, pbuf_attribs);
    }

    if (e->surf == EGL_NO_SURFACE) {
        fprintf(stderr, "egl_ctx_init: surface creation failed (0x%04x)\n",
                (unsigned)eglGetError());
        egl_ctx_cleanup(e);
        return -1;
    }

    e->ctx = eglCreateContext(e->dpy, e->cfg, EGL_NO_CONTEXT, ctx_attribs);
    if (e->ctx == EGL_NO_CONTEXT) {
        fprintf(stderr, "egl_ctx_init: eglCreateContext failed (0x%04x)\n",
                (unsigned)eglGetError());
        egl_ctx_cleanup(e);
        return -1;
    }

    if (!eglMakeCurrent(e->dpy, e->surf, e->surf, e->ctx)) {
        fprintf(stderr, "egl_ctx_init: eglMakeCurrent failed (0x%04x)\n",
                (unsigned)eglGetError());
        egl_ctx_cleanup(e);
        return -1;
    }

    {
        GLint max_varying = 0;
        GLint max_tex = 0;
        const GLubyte *vendor = glGetString(GL_VENDOR);
        const GLubyte *renderer = glGetString(GL_RENDERER);
        const GLubyte *version = glGetString(GL_VERSION);
        const GLubyte *glsl = glGetString(GL_SHADING_LANGUAGE_VERSION);

        glGetIntegerv(GL_MAX_VARYING_VECTORS, &max_varying);
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_tex);

        printf("EGL %d.%d (%s, %dx%d, MSAA=%dx)\n",
               (int)major, (int)minor,
               e->offscreen ? "offscreen PBuffer" : "DRM/GBM window",
               e->width, e->height, chosen_samples);
        printf("GL_VENDOR: %s\n", vendor ? (const char *)vendor : "(null)");
        printf("GL_RENDERER: %s\n", renderer ? (const char *)renderer : "(null)");
        printf("GL_VERSION: %s\n", version ? (const char *)version : "(null)");
        printf("GL_SHADING_LANGUAGE_VERSION: %s\n", glsl ? (const char *)glsl : "(null)");
        printf("GL_MAX_VARYING_VECTORS: %d, GL_MAX_TEXTURE_SIZE: %d\n",
               (int)max_varying, (int)max_tex);

        if (!e->offscreen && renderer &&
            (strstr((const char *)renderer, "llvmpipe") != NULL ||
             strstr((const char *)renderer, "softpipe") != NULL) &&
            !getenv("OCEAN_ALLOW_SW")) {
            fprintf(stderr,
                    "egl_ctx_init: refusing software GL renderer (%s) for DRM/KMS output.\n"
                    "  Set LD_LIBRARY_PATH=~/mali-test/lib (or use ./run.sh), pass --offscreen, or set OCEAN_ALLOW_SW=1.\n",
                    (const char *)renderer);
            egl_ctx_cleanup(e);
            return -1;
        }
    }

    return 0;
}

int egl_ctx_swap(EglCtx *e) {
    if (!e || e->dpy == EGL_NO_DISPLAY) {
        return -1;
    }
    if (!e->offscreen) {
        if (!eglSwapBuffers(e->dpy, e->surf)) {
            fprintf(stderr, "egl_ctx_swap: eglSwapBuffers failed (0x%04x)\n",
                    (unsigned)eglGetError());
            return -1;
        }
    } else {
        glFinish();
    }
    return 0;
}

int egl_save_screenshot_ppm(const char *path, int width, int height) {
    unsigned char *rgba;
    unsigned char *row_rgb;
    FILE *fp;
    int y;

    if (!path || width <= 0 || height <= 0) {
        return -1;
    }

    rgba = (unsigned char *)malloc((size_t)width * (size_t)height * 4u);
    row_rgb = (unsigned char *)malloc((size_t)width * 3u);
    if (!rgba || !row_rgb) {
        free(rgba);
        free(row_rgb);
        return -1;
    }

    glFinish();
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, rgba);

    fp = fopen(path, "wb");
    if (!fp) {
        fprintf(stderr, "egl_save_screenshot_ppm: cannot open %s\n", path);
        free(rgba);
        free(row_rgb);
        return -1;
    }

    if (fprintf(fp, "P6\n%d %d\n255\n", width, height) < 0) {
        fclose(fp);
        free(rgba);
        free(row_rgb);
        return -1;
    }

    for (y = height - 1; y >= 0; --y) {
        const unsigned char *src = rgba + ((size_t)y * (size_t)width * 4u);
        int x;
        for (x = 0; x < width; ++x) {
            row_rgb[x * 3 + 0] = src[x * 4 + 0];
            row_rgb[x * 3 + 1] = src[x * 4 + 1];
            row_rgb[x * 3 + 2] = src[x * 4 + 2];
        }
        if (fwrite(row_rgb, 1, (size_t)width * 3u, fp) != (size_t)width * 3u) {
            fclose(fp);
            free(rgba);
            free(row_rgb);
            return -1;
        }
    }

    if (fclose(fp) != 0) {
        free(rgba);
        free(row_rgb);
        return -1;
    }

    free(rgba);
    free(row_rgb);
    return 0;
}

int egl_write_raw_rgb24(int fd, int width, int height,
                        unsigned char *rgba_scratch, unsigned char *rgb_scratch) {
    if (fd < 0 || width <= 0 || height <= 0 || !rgba_scratch || !rgb_scratch) {
        return -1;
    }

    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, rgba_scratch);

    /* glReadPixels returns bottom-up rows; emit top-down RGB24 for rawvideo pipes. */
    unsigned char *dst = rgb_scratch;
    for (int y = height - 1; y >= 0; --y) {
        const unsigned char *src = rgba_scratch + ((size_t)y * (size_t)width * 4u);
        for (int x = 0; x < width; ++x) {
            dst[0] = src[0];
            dst[1] = src[1];
            dst[2] = src[2];
            src += 4;
            dst += 3;
        }
    }

    size_t total = (size_t)width * (size_t)height * 3u;
    size_t off = 0u;
    while (off < total) {
        ssize_t n = write(fd, rgb_scratch + off, total - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (n == 0) return -1;
        off += (size_t)n;
    }
    return 0;
}

void egl_ctx_cleanup(EglCtx *e) {
    if (!e) {
        return;
    }
    if (e->dpy != EGL_NO_DISPLAY) {
        eglMakeCurrent(e->dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (e->surf != EGL_NO_SURFACE) {
            eglDestroySurface(e->dpy, e->surf);
            e->surf = EGL_NO_SURFACE;
        }
        if (e->ctx != EGL_NO_CONTEXT) {
            eglDestroyContext(e->dpy, e->ctx);
            e->ctx = EGL_NO_CONTEXT;
        }
        eglTerminate(e->dpy);
        e->dpy = EGL_NO_DISPLAY;
    }
}
