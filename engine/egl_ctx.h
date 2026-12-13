// SPDX-License-Identifier: MIT
#ifndef EGL_CTX_H
#define EGL_CTX_H
#include <gbm.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>

typedef struct {
    EGLDisplay dpy;
    EGLConfig cfg;
    EGLContext ctx;
    EGLSurface surf;
    int width, height;
    int offscreen;
} EglCtx;

int egl_ctx_init(EglCtx *e, struct gbm_device *gbm, struct gbm_surface *gbm_surf, int width, int height, int offscreen, int msaa_samples);
int egl_ctx_swap(EglCtx *e);
int egl_save_screenshot_ppm(const char *path, int width, int height);
int egl_write_raw_rgb24(int fd, int width, int height,
                        unsigned char *rgba_scratch, unsigned char *rgb_scratch);
void egl_ctx_cleanup(EglCtx *e);
#endif
