// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "drm_kms.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    uint32_t fb_id;
    int drm_fd;
} BoFb;

static int drm_ioctl(int fd, unsigned long req, void *arg) {
    int ret;
    do {
        ret = ioctl(fd, req, arg);
    } while (ret < 0 && (errno == EINTR || errno == EAGAIN));
    return ret;
}

static void bo_destroy_cb(struct gbm_bo *bo, void *data) {
    (void)bo;
    BoFb *bf = (BoFb *)data;
    if (bf) {
        if (bf->fb_id != 0 && bf->drm_fd >= 0) {
            uint32_t id = bf->fb_id;
            drm_ioctl(bf->drm_fd, DRM_IOCTL_MODE_RMFB, &id);
        }
        free(bf);
    }
}

static int s_list_modes;      /* drm_kms_probe: print all available modes */
static int s_req_refresh;     /* requested refresh rate in Hz (0 = any) */

void drm_kms_set_refresh(int hz) {
    s_req_refresh = hz;
}

static int select_mode(const struct drm_mode_modeinfo *modes, uint32_t count,
                       int req_w, int req_h, struct drm_mode_modeinfo *out_mode) {
    uint32_t i;
    if (!modes || count == 0) {
        return -1;
    }
    if (s_list_modes) {
        for (i = 0; i < count; ++i) {
            printf("  mode %2u: %ux%u@%u%s (clock %u kHz)\n", i,
                   (unsigned)modes[i].hdisplay, (unsigned)modes[i].vdisplay,
                   (unsigned)modes[i].vrefresh,
                   (modes[i].type & DRM_MODE_TYPE_PREFERRED) ? " preferred" : "",
                   (unsigned)modes[i].clock);
        }
    }
    if (req_w > 0 && req_h > 0) {
        int best = -1;
        for (i = 0; i < count; ++i) {
            if ((int)modes[i].hdisplay != req_w || (int)modes[i].vdisplay != req_h ||
                (modes[i].flags & DRM_MODE_FLAG_INTERLACE)) {
                continue;
            }
            if (best < 0) best = (int)i;
            if (s_req_refresh > 0 && (int)modes[i].vrefresh == s_req_refresh) {
                best = (int)i;
                break;
            }
        }
        if (best >= 0) {
            if (s_req_refresh > 0 && (int)modes[best].vrefresh != s_req_refresh) {
                fprintf(stderr, "drm_kms: no %dx%d@%d mode, using %u Hz\n",
                        req_w, req_h, s_req_refresh, (unsigned)modes[best].vrefresh);
            }
            *out_mode = modes[best];
            return 0;
        }
    }
    for (i = 0; i < count; ++i) {
        if (modes[i].type & DRM_MODE_TYPE_PREFERRED) {
            *out_mode = modes[i];
            return 0;
        }
    }
    *out_mode = modes[0];
    return 0;
}

static int find_display_pipeline(int fd, int req_w, int req_h,
                                 uint32_t *out_conn_id,
                                 uint32_t *out_enc_id,
                                 uint32_t *out_crtc_id,
                                 struct drm_mode_modeinfo *out_mode) {
    struct drm_mode_card_res res;
    uint32_t *fbs = NULL;
    uint32_t *crtcs = NULL;
    uint32_t *conns = NULL;
    uint32_t *encs = NULL;
    uint32_t i, j;
    int found = 0;

    memset(&res, 0, sizeof(res));
    if (drm_ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0) {
        fprintf(stderr, "drm_kms: DRM_IOCTL_MODE_GETRESOURCES (pass 1) failed: %s\n",
                strerror(errno));
        return -1;
    }

    if (res.count_fbs > 0) {
        fbs = (uint32_t *)calloc(res.count_fbs, sizeof(uint32_t));
        if (!fbs) goto err;
        res.fb_id_ptr = (uint64_t)(uintptr_t)fbs;
    }
    if (res.count_crtcs > 0) {
        crtcs = (uint32_t *)calloc(res.count_crtcs, sizeof(uint32_t));
        if (!crtcs) goto err;
        res.crtc_id_ptr = (uint64_t)(uintptr_t)crtcs;
    }
    if (res.count_connectors > 0) {
        conns = (uint32_t *)calloc(res.count_connectors, sizeof(uint32_t));
        if (!conns) goto err;
        res.connector_id_ptr = (uint64_t)(uintptr_t)conns;
    }
    if (res.count_encoders > 0) {
        encs = (uint32_t *)calloc(res.count_encoders, sizeof(uint32_t));
        if (!encs) goto err;
        res.encoder_id_ptr = (uint64_t)(uintptr_t)encs;
    }

    if (drm_ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0) {
        fprintf(stderr, "drm_kms: DRM_IOCTL_MODE_GETRESOURCES (pass 2) failed: %s\n",
                strerror(errno));
        goto err;
    }

    if (res.count_connectors == 0 || !conns) {
        fprintf(stderr, "drm_kms: no connectors found\n");
        goto err;
    }

    for (i = 0; i < res.count_connectors && !found; ++i) {
        struct drm_mode_get_connector conn;
        struct drm_mode_modeinfo *modes = NULL;
        uint32_t *conn_encs = NULL;
        uint32_t enc_id = 0;
        uint32_t crtc_id = 0;
        struct drm_mode_get_encoder enc;

        memset(&conn, 0, sizeof(conn));
        conn.connector_id = conns[i];
        if (drm_ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) < 0) {
            continue;
        }

        if (conn.connection != 1 || conn.count_modes == 0) {
            continue;
        }

        modes = (struct drm_mode_modeinfo *)calloc(conn.count_modes,
                                                   sizeof(struct drm_mode_modeinfo));
        if (!modes) {
            goto err;
        }
        if (conn.count_encoders > 0) {
            conn_encs = (uint32_t *)calloc(conn.count_encoders, sizeof(uint32_t));
            if (!conn_encs) {
                free(modes);
                goto err;
            }
        }

        conn.modes_ptr = (uint64_t)(uintptr_t)modes;
        conn.encoders_ptr = (uint64_t)(uintptr_t)conn_encs;
        /* Avoid kernel EFAULT by zeroing property count and pointers on pass 2 */
        conn.count_props = 0;
        conn.props_ptr = 0;
        conn.prop_values_ptr = 0;

        if (drm_ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) < 0) {
            free(modes);
            free(conn_encs);
            continue;
        }

        if (conn.connection != 1 || conn.count_modes == 0) {
            free(modes);
            free(conn_encs);
            continue;
        }

        if (conn.encoder_id != 0) {
            enc_id = conn.encoder_id;
        } else if (conn.count_encoders > 0 && conn_encs) {
            enc_id = conn_encs[0];
        }

        if (enc_id == 0) {
            free(modes);
            free(conn_encs);
            continue;
        }

        memset(&enc, 0, sizeof(enc));
        enc.encoder_id = enc_id;
        if (drm_ioctl(fd, DRM_IOCTL_MODE_GETENCODER, &enc) < 0) {
            free(modes);
            free(conn_encs);
            continue;
        }

        if (enc.crtc_id != 0) {
            crtc_id = enc.crtc_id;
        } else if (crtcs) {
            for (j = 0; j < res.count_crtcs && j < 32u; ++j) {
                if (enc.possible_crtcs & (1u << j)) {
                    crtc_id = crtcs[j];
                    break;
                }
            }
        }

        if (crtc_id != 0 &&
            select_mode(modes, conn.count_modes, req_w, req_h, out_mode) == 0) {
            *out_conn_id = conn.connector_id;
            *out_enc_id = enc_id;
            *out_crtc_id = crtc_id;
            found = 1;
        }

        free(modes);
        free(conn_encs);
    }

    free(fbs);
    free(crtcs);
    free(conns);
    free(encs);
    return found ? 0 : -1;

err:
    free(fbs);
    free(crtcs);
    free(conns);
    free(encs);
    return -1;
}

int drm_kms_probe(const char *dev_path) {
    const char *path = dev_path ? dev_path : "/dev/dri/card0";
    int fd = open(path, O_RDWR | O_CLOEXEC);
    uint32_t conn_id = 0, enc_id = 0, crtc_id = 0;
    struct drm_mode_modeinfo mode;
    struct drm_mode_crtc saved_crtc;

    if (fd < 0) {
        fprintf(stderr, "drm_kms_probe: open(%s) failed: %s\n", path, strerror(errno));
        return -1;
    }

    memset(&mode, 0, sizeof(mode));
    s_list_modes = 1;
    int found = find_display_pipeline(fd, 0, 0, &conn_id, &enc_id, &crtc_id, &mode);
    s_list_modes = 0;
    if (found < 0) {
        fprintf(stderr, "drm_kms_probe: no active connected display found on %s\n", path);
        close(fd);
        return -1;
    }

    memset(&saved_crtc, 0, sizeof(saved_crtc));
    saved_crtc.crtc_id = crtc_id;
    if (drm_ioctl(fd, DRM_IOCTL_MODE_GETCRTC, &saved_crtc) < 0) {
        fprintf(stderr, "drm_kms_probe: GETCRTC(%u) failed: %s\n", crtc_id, strerror(errno));
    }

    printf("DRM probe (%s): connector=%u mode=%ux%u@%uHz encoder=%u crtc=%u (saved_fb=%u)\n",
           path, conn_id, (unsigned)mode.hdisplay, (unsigned)mode.vdisplay,
           (unsigned)mode.vrefresh, enc_id, crtc_id, saved_crtc.fb_id);

    close(fd);
    return 0;
}

int drm_kms_init(DrmKms *kms, const char *dev_path, int req_w, int req_h, int offscreen_only) {
    const char *path = dev_path ? dev_path : "/dev/dri/card0";
    uint32_t enc_id = 0;
    int pipe_ok = 0;

    if (!kms) {
        return -1;
    }
    memset(kms, 0, sizeof(*kms));
    kms->fd = -1;

    kms->fd = open(path, O_RDWR | O_CLOEXEC);
    if (kms->fd < 0) {
        if (offscreen_only) {
            /* Headless host build (e.g. Mesa surfaceless in a container):
             * no DRM device needed, EGL picks a platform without GBM. */
            fprintf(stderr, "drm_kms_init: %s unavailable (%s) - headless offscreen mode\n",
                    path, strerror(errno));
            kms->width  = (uint32_t)(req_w > 0 ? req_w : 1280);
            kms->height = (uint32_t)(req_h > 0 ? req_h : 720);
            return 0;
        }
        fprintf(stderr, "drm_kms_init: open(%s) failed: %s\n", path, strerror(errno));
        return -1;
    }

    pipe_ok = (find_display_pipeline(kms->fd, req_w, req_h,
                                     &kms->conn_id, &enc_id, &kms->crtc_id, &kms->mode) == 0);
    kms->swap_interval = 1;
    if (pipe_ok && kms->mode.clock > 0 && kms->mode.htotal > 0 && kms->mode.vtotal > 0) {
        kms->period = (double)kms->mode.htotal * (double)kms->mode.vtotal /
                      ((double)kms->mode.clock * 1000.0);
    }
    if (!pipe_ok && !offscreen_only) {
        fprintf(stderr, "drm_kms_init: failed to find connected display mode on %s\n", path);
        drm_kms_cleanup(kms);
        return -1;
    }

    if (pipe_ok) {
        memset(&kms->saved_crtc, 0, sizeof(kms->saved_crtc));
        kms->saved_crtc.crtc_id = kms->crtc_id;
        if (drm_ioctl(kms->fd, DRM_IOCTL_MODE_GETCRTC, &kms->saved_crtc) == 0) {
            kms->saved_crtc_valid = 1;
            kms->saved_fb_id = kms->saved_crtc.fb_id;
        }
    }

    kms->gbm = gbm_create_device(kms->fd);
    if (!kms->gbm) {
        fprintf(stderr, "drm_kms_init: gbm_create_device failed\n");
        drm_kms_cleanup(kms);
        return -1;
    }

    if (!offscreen_only) {
        kms->width = kms->mode.hdisplay;
        kms->height = kms->mode.vdisplay;
        kms->gbm_surf = gbm_surface_create(kms->gbm, kms->width, kms->height,
                                           GBM_FORMAT_ARGB8888,
                                           GBM_BO_USE_SCANOUT | GBM_BO_USE_RENDERING);
        if (!kms->gbm_surf) {
            fprintf(stderr, "drm_kms_init: gbm_surface_create(%ux%u, ARGB8888) failed\n",
                    kms->width, kms->height);
            drm_kms_cleanup(kms);
            return -1;
        }
    } else {
        if (req_w > 0) {
            kms->width = (uint32_t)req_w;
        } else if (pipe_ok && kms->mode.hdisplay > 0) {
            kms->width = kms->mode.hdisplay;
        } else {
            kms->width = 1280u;
        }
        if (req_h > 0) {
            kms->height = (uint32_t)req_h;
        } else if (pipe_ok && kms->mode.vdisplay > 0) {
            kms->height = kms->mode.vdisplay;
        } else {
            kms->height = 720u;
        }
    }

    return 0;
}

static int drm_kms_wait_flip(DrmKms *kms) {
    int flip_done = 0;

    if (!kms || !kms->flip_pending) {
        return 0;
    }

    while (!flip_done) {
        struct pollfd pfd;
        int pr;

        pfd.fd = kms->fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        pr = poll(&pfd, 1, 2000);
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            fprintf(stderr, "drm_kms_present: poll failed: %s\n", strerror(errno));
            break;
        }
        if (pr == 0) {
            fprintf(stderr, "drm_kms_present: page flip poll timed out\n");
            break;
        }
        if (pfd.revents & POLLIN) {
            char buf[1024];
            ssize_t len = read(kms->fd, buf, sizeof(buf));
            ssize_t off = 0;

            if (len < 0) {
                if (errno == EINTR || errno == EAGAIN) {
                    continue;
                }
                fprintf(stderr, "drm_kms_present: read event failed: %s\n", strerror(errno));
                break;
            }

            while (off + (ssize_t)sizeof(struct drm_event) <= len) {
                struct drm_event ev;
                memcpy(&ev, buf + off, sizeof(ev));
                if (ev.length < sizeof(struct drm_event) ||
                    off + (ssize_t)ev.length > len) {
                    break;
                }
                if (ev.type == DRM_EVENT_FLIP_COMPLETE) {
                    flip_done = 1;
                    /*
                     * The ZynqMP DP driver bumps the VBlank sequence once more on
                     * every flip, so pace by the event's timestamp (CLOCK_MONOTONIC)
                     */
                    if (ev.length >= sizeof(struct drm_event_vblank)) {
                        struct drm_event_vblank vb;
                        memcpy(&vb, buf + off, sizeof(vb));
                        double t = (double)vb.tv_sec + (double)vb.tv_usec * 1e-6;
                        if (kms->last_flip_t > 0.0 && kms->period > 0.0 &&
                            t - kms->last_flip_t > ((double)kms->swap_interval + 0.5) * kms->period) {
                            kms->stat_late++;
                            kms->total_late++;
                        }
                        kms->last_flip_t = t;
                    }
                }
                off += (ssize_t)ev.length;
            }
        }
    }

    if (kms->prev_bo && kms->gbm_surf) {
        gbm_surface_release_buffer(kms->gbm_surf, kms->prev_bo);
    }
    kms->prev_bo = kms->pending_bo;
    kms->pending_bo = NULL;
    kms->flip_pending = 0;
    return flip_done ? 0 : -1;
}

/* Lock and display the most recently swapped buffer (SETCRTC on first frame,
 * otherwise page-flip). Only waits on an outstanding flip, not for a free buffer. */
static int flip_front(DrmKms *kms) {
    struct gbm_bo *bo;
    BoFb *bf;
    uint32_t fb_id;

    if (kms->flip_pending) {
        if (drm_kms_wait_flip(kms) != 0) {
            return -1;
        }
    }

    bo = gbm_surface_lock_front_buffer(kms->gbm_surf);
    if (!bo) {
        fprintf(stderr, "drm_kms_present: gbm_surface_lock_front_buffer failed\n");
        return -1;
    }

    bf = (BoFb *)gbm_bo_get_user_data(bo);
    if (!bf) {
        /* Use ADDFB2 with the actual GBM pixel format (libMali: ARGB8888). Legacy ADDFB
         * (depth 24 / bpp 32) implies XRGB8888, which the ZynqMP DisplayPort graphics
         * plane rejects -> SETCRTC fails with EINVAL. */
        uint32_t new_fb_id = 0;
        struct drm_mode_fb_cmd2 fb2;
        memset(&fb2, 0, sizeof(fb2));
        fb2.width = kms->width;
        fb2.height = kms->height;
        fb2.pixel_format = gbm_bo_get_format(bo);
        fb2.handles[0] = gbm_bo_get_handle(bo).u32;
        fb2.pitches[0] = gbm_bo_get_stride(bo);
        fb2.offsets[0] = 0;

        if (drm_ioctl(kms->fd, DRM_IOCTL_MODE_ADDFB2, &fb2) == 0) {
            new_fb_id = fb2.fb_id;
        } else {
            struct drm_mode_fb_cmd fb_cmd;
            fprintf(stderr, "drm_kms_present: DRM_IOCTL_MODE_ADDFB2 failed (%s), "
                            "falling back to legacy ADDFB\n", strerror(errno));
            memset(&fb_cmd, 0, sizeof(fb_cmd));
            fb_cmd.width = kms->width;
            fb_cmd.height = kms->height;
            fb_cmd.pitch = gbm_bo_get_stride(bo);
            fb_cmd.bpp = 32;
            fb_cmd.depth = 24;
            fb_cmd.handle = gbm_bo_get_handle(bo).u32;
            if (drm_ioctl(kms->fd, DRM_IOCTL_MODE_ADDFB, &fb_cmd) < 0) {
                fprintf(stderr, "drm_kms_present: DRM_IOCTL_MODE_ADDFB failed: %s\n",
                        strerror(errno));
                gbm_surface_release_buffer(kms->gbm_surf, bo);
                return -1;
            }
            new_fb_id = fb_cmd.fb_id;
        }

        bf = (BoFb *)malloc(sizeof(BoFb));
        if (!bf) {
            uint32_t id = new_fb_id;
            drm_ioctl(kms->fd, DRM_IOCTL_MODE_RMFB, &id);
            gbm_surface_release_buffer(kms->gbm_surf, bo);
            return -1;
        }
        bf->fb_id = new_fb_id;
        bf->drm_fd = kms->fd;
        gbm_bo_set_user_data(bo, bf, bo_destroy_cb);
        kms->stat_bos++;
    }
    fb_id = bf->fb_id;

    if (!kms->mode_set) {
        struct drm_mode_crtc crtc;
        memset(&crtc, 0, sizeof(crtc));
        crtc.crtc_id = kms->crtc_id;
        crtc.fb_id = fb_id;
        crtc.x = 0;
        crtc.y = 0;
        crtc.set_connectors_ptr = (uint64_t)(uintptr_t)&kms->conn_id;
        crtc.count_connectors = 1;
        crtc.mode = kms->mode;
        crtc.mode_valid = 1;

        if (drm_ioctl(kms->fd, DRM_IOCTL_MODE_SETCRTC, &crtc) < 0) {
            if (errno == EACCES || errno == EPERM) {
                kms->drm_master_busy = 1;
                fprintf(stderr,
                        "drm_kms_present: DRM_IOCTL_MODE_SETCRTC failed (%s).\n"
                        "Another DRM master (such as gdm3/GNOME) owns the display.\n"
                        "Stop it before running: sudo systemctl stop gdm3\n",
                        strerror(errno));
                gbm_surface_release_buffer(kms->gbm_surf, bo);
                return -2;
            }
            fprintf(stderr, "drm_kms_present: DRM_IOCTL_MODE_SETCRTC failed: %s\n",
                    strerror(errno));
            gbm_surface_release_buffer(kms->gbm_surf, bo);
            return -1;
        }
        kms->mode_set = 1;
        kms->prev_bo = bo;
        return 0;
    }

    /*
     * Frame pacing: the last frame went on screen at time T; a flip queued a
     * quarter period after the VBlank at T + (n - 1) * period lands on the one
     * at T + n * period at the earliest, so every frame stays up for n VBlanks
     * (an even 25 fps at 50 Hz with n = 2).
     */
    if (kms->swap_interval > 1 && kms->last_flip_t > 0.0 && kms->period > 0.0) {
        double target = kms->last_flip_t + ((double)kms->swap_interval - 0.75) * kms->period;
        struct timespec ts;
        ts.tv_sec = (time_t)target;
        ts.tv_nsec = (long)((target - (double)ts.tv_sec) * 1e9);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
        }
    }

    {
        struct drm_mode_crtc_page_flip flip;

        memset(&flip, 0, sizeof(flip));
        flip.crtc_id = kms->crtc_id;
        flip.fb_id = fb_id;
        flip.flags = DRM_MODE_PAGE_FLIP_EVENT;
        flip.user_data = 1;

        if (drm_ioctl(kms->fd, DRM_IOCTL_MODE_PAGE_FLIP, &flip) < 0) {
            if (errno == EACCES || errno == EPERM) {
                kms->drm_master_busy = 1;
                fprintf(stderr,
                        "drm_kms_present: DRM_IOCTL_MODE_PAGE_FLIP failed (%s). "
                        "Stop gdm3: sudo systemctl stop gdm3\n",
                        strerror(errno));
                gbm_surface_release_buffer(kms->gbm_surf, bo);
                return -2;
            }
            fprintf(stderr, "drm_kms_present: DRM_IOCTL_MODE_PAGE_FLIP failed: %s\n",
                    strerror(errno));
            gbm_surface_release_buffer(kms->gbm_surf, bo);
            return -1;
        }

        kms->pending_bo = bo;
        kms->flip_pending = 1;
        return 0;
    }
}

void drm_kms_set_swap_interval(DrmKms *kms, int n) {
    if (kms) kms->swap_interval = n < 1 ? 1 : (n > 4 ? 4 : n);
}

static double mono_now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

int drm_kms_acquire(DrmKms *kms) {
    int r = 0;

    if (!kms || kms->fd < 0 || !kms->gbm_surf) {
        return -1;
    }
    if (kms->acquired || kms->err) {
        return kms->err;
    }
    kms->acquired = 1;

    if (kms->frame_ready) {
        kms->frame_ready = 0;
        r = flip_front(kms);
        if (r != 0) {
            kms->err = r;
            return r;
        }
    }
    if (kms->flip_pending && !gbm_surface_has_free_buffers(kms->gbm_surf)) {
        double t0 = mono_now();
        kms->stat_nofree++;
        r = drm_kms_wait_flip(kms);
        kms->stat_wait += mono_now() - t0;
        if (r != 0) {
            kms->err = r;
        }
    }
    return r;
}

int drm_kms_present(DrmKms *kms) {
    if (!kms || kms->fd < 0 || !kms->gbm_surf) {
        return -1;
    }
    if (kms->err) {
        return kms->err;
    }
    kms->frame_ready = 1;
    kms->acquired = 0;
    return 0;
}

void drm_kms_cleanup(DrmKms *kms) {
    if (!kms) {
        return;
    }

    if (kms->flip_pending && kms->fd >= 0 && kms->gbm_surf) {
        drm_kms_wait_flip(kms);
    }

    if (kms->prev_bo && kms->gbm_surf) {
        gbm_surface_release_buffer(kms->gbm_surf, kms->prev_bo);
        kms->prev_bo = NULL;
    }

    if (kms->mode_set && kms->saved_crtc_valid && kms->saved_crtc.mode_valid && kms->fd >= 0) {
        struct drm_mode_crtc restore = kms->saved_crtc;
        restore.set_connectors_ptr = (uint64_t)(uintptr_t)&kms->conn_id;
        restore.count_connectors = 1;
        drm_ioctl(kms->fd, DRM_IOCTL_MODE_SETCRTC, &restore);
        kms->mode_set = 0;
    }

    if (kms->gbm_surf) {
        gbm_surface_destroy(kms->gbm_surf);
        kms->gbm_surf = NULL;
    }
    if (kms->gbm) {
        gbm_device_destroy(kms->gbm);
        kms->gbm = NULL;
    }
    if (kms->fd >= 0) {
        close(kms->fd);
        kms->fd = -1;
    }
}
