// SPDX-License-Identifier: MIT
#ifndef DRM_KMS_H
#define DRM_KMS_H
#include <stdint.h>
#include <drm/drm.h>
#include <drm/drm_mode.h>
#include <gbm.h>

typedef struct {
    int fd;
    uint32_t conn_id;
    uint32_t crtc_id;
    uint32_t saved_fb_id;
    int saved_crtc_valid;
    struct drm_mode_crtc saved_crtc;
    struct drm_mode_modeinfo mode;
    uint32_t width, height;
    struct gbm_device *gbm;
    struct gbm_surface *gbm_surf;
    struct gbm_bo *prev_bo;
    struct gbm_bo *pending_bo;
    int flip_pending;
    int mode_set;
    int drm_master_busy;
    int swap_interval;     /* >= 1: each frame stays presented for at least this many VBlanks */
    double period;         /* seconds per VBlank of the active mode */
    double last_flip_t;    /* CLOCK_MONOTONIC timestamp of the last flip (0 = none) */
    unsigned stat_late;    /* frames held longer than swap_interval VBlanks */
    unsigned total_late;   /* monotonic counter for dynamic resolution */
    int frame_ready;       /* a swapped frame is waiting for lock + flip */
    int acquired;          /* this frame's window buffer is already free */
    int err;               /* sticky error from drm_kms_acquire (-1 / -2) */
    unsigned stat_nofree;  /* acquire had to wait for the page-flip */
    unsigned stat_bos;     /* number of distinct scanout buffers on the GBM surface */
    double stat_wait;      /* seconds acquire waited for the page-flip */
} DrmKms;

/*
 * Per-frame flow (libMali's GBM surface has only 2 buffers):
 *   render FBO passes -> drm_kms_acquire -> draw into window -> eglSwapBuffers
 *   -> drm_kms_present.
 * acquire flips the previous frame and only waits for VSync if no buffer is
 * free; until then the GPU is already executing the new frame's FBO passes.
 */
int drm_kms_probe(const char *dev_path);
void drm_kms_set_refresh(int hz); /* before drm_kms_init: prefer mode with this refresh rate */
/* Frame pacing: n VBlanks per frame (2 at 50 Hz = steady 25 fps) */
void drm_kms_set_swap_interval(DrmKms *kms, int n);
int drm_kms_init(DrmKms *kms, const char *dev_path, int req_w, int req_h, int offscreen_only);
int drm_kms_acquire(DrmKms *kms); /* 0 ok, -2 EACCES/EPERM (DRM master busy), -1 error */
int drm_kms_present(DrmKms *kms); /* after eglSwapBuffers: queue frame for display; return as above */
void drm_kms_cleanup(DrmKms *kms);
#endif
