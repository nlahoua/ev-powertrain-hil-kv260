// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "fpga_filters.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    float x, y, u, v;
} QuadVert;

static const char *PIP_VS =
    "precision highp float;\n"
    "attribute vec2 aPos;\n"
    "attribute vec2 aUV;\n"
    "varying vec2 vUV;\n"
    "void main() {\n"
    "    vUV = aUV;\n"
    "    gl_Position = vec4(aPos, 0.0, 1.0);\n"
    "}\n";

static const char *PIP_FS =
    "precision mediump float;\n"
    "uniform sampler2D uTex;\n"
    "uniform vec4 uColor;\n"
    "varying vec2 vUV;\n"
    "void main() {\n"
    "    gl_FragColor = texture2D(uTex, vUV) * uColor;\n"
    "}\n";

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
        fprintf(stderr, "[fpga] shader compile error (%s): %s\n", tag, log);
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

static GLuint build_quad_prog(void) {
    GLuint vs = compile_sh(GL_VERTEX_SHADER, PIP_VS, "PIP_VS");
    if (!vs) return 0;
    GLuint fs = compile_sh(GL_FRAGMENT_SHADER, PIP_FS, "PIP_FS");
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
    glBindAttribLocation(prog, 2, "aUV");
    glLinkProgram(prog);
    GLint ok = GL_FALSE;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    glDeleteShader(vs);
    glDeleteShader(fs);
    if (ok != GL_TRUE) {
        char log[512];
        glGetProgramInfoLog(prog, (GLsizei)sizeof(log), NULL, log);
        fprintf(stderr, "[fpga] shader link error: %s\n", log);
        glDeleteProgram(prog);
        return 0;
    }
    return prog;
}

static int cma_alloc(FpgaCmaBuf *b, size_t size) {
    memset(b, 0, sizeof(*b));
    b->dmabuf_fd = -1;

    int fd = open(OD_CMA_DEV_PATH, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        fprintf(stderr, "[fpga] Cannot open %s (%s) - run install_on_kv260.sh first.\n",
                OD_CMA_DEV_PATH, strerror(errno));
        return -1;
    }
    struct od_cma_alloc req;
    memset(&req, 0, sizeof(req));
    req.size = (uint64_t)size;
    req.phys_addr = 0;
    if (ioctl(fd, OD_CMA_IOC_ALLOC, &req) < 0) {
        fprintf(stderr, "[fpga] OD_CMA_IOC_ALLOC failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }

    b->virt = mmap(NULL, (size_t)req.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (b->virt == MAP_FAILED) {
        fprintf(stderr, "[fpga] mmap(%s) failed: %s\n", OD_CMA_DEV_PATH, strerror(errno));
        b->virt = NULL;
        close(fd);
        return -1;
    }

    b->dmabuf_fd = fd;
    b->size = (size_t)req.size;
    b->phys = req.phys_addr;
    memset(b->virt, 0, size);
    return 0;
}

static void cma_free(FpgaCmaBuf *b) {
    if (!b) return;
    if (b->virt) {
        munmap(b->virt, b->size);
        b->virt = NULL;
    }
    if (b->dmabuf_fd >= 0) {
        close(b->dmabuf_fd);
        b->dmabuf_fd = -1;
    }
}

static int find_uio_device(char *out_dev, size_t out_sz) {
    for (int i = 0; i < 32; ++i) {
        char sys_path[128], name_buf[128];
        snprintf(sys_path, sizeof(sys_path), "/sys/class/uio/uio%d/name", i);
        FILE *fp = fopen(sys_path, "r");
        if (!fp) continue;
        if (fgets(name_buf, sizeof(name_buf), fp) != NULL) {
            if (strstr(name_buf, OD_FPGA_UIO_NAME) != NULL ||
                strstr(name_buf, "ocean-drive-filters") != NULL) {
                fclose(fp);
                snprintf(out_dev, out_sz, "/dev/uio%d", i);
                return 0;
            }
        }
        fclose(fp);
    }
    return -1;
}

static inline void reg_w32(volatile uint8_t *base, uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(base + off) = v;
}

static inline uint32_t reg_r32(volatile uint8_t *base, uint32_t off) {
    return *(volatile uint32_t *)(base + off);
}

static void draw_quad_ndc(const FpgaFilters *f, float x0, float y0, float x1, float y1,
                          float u0, float v0, float u1, float v1,
                          GLuint tex, float cr, float cg, float cb, float ca) {
    const QuadVert v[4] = {
        { x0, y0, u0, v1 },
        { x1, y0, u1, v1 },
        { x0, y1, u0, v0 },
        { x1, y1, u1, v0 }
    };
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, tex);
    if (f->u_tex >= 0)   glUniform1i(f->u_tex, 0);
    if (f->u_color >= 0) glUniform4f(f->u_color, cr, cg, cb, ca);
    glBindBuffer(GL_ARRAY_BUFFER, f->vbo_quad);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)sizeof(v), v);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(QuadVert), (const void *)0);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(QuadVert), (const void *)(2 * sizeof(float)));
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
}

static void preset_params(int preset, uint32_t *sobel, uint32_t *conv, uint32_t *nv) {
    switch (preset % 3) {
        case 1:
            /* Neon Sobel + Thermal + Sharpen + Retro Synthwave Posterize */
            *sobel = 0x00011820u;
            *conv  = 0x00000001u; /* Sharpen */
            *nv    = 0x00010220u; /* Synthwave mode */
            break;
        case 2:
            /* Crisp Grayscale Sobel + Thermal + Gaussian + Military Night-Vision */
            *sobel = 0x00001C22u;
            *conv  = 0x00000002u; /* Gaussian blur */
            *nv    = 0x00000228u; /* Green Night-Vision */
            break;
        default:
            /* Preset 0: Neon Sobel + Thermal + 3D Emboss + Military Night-Vision */
            *sobel = 0x00011824u;
            *conv  = 0x00008000u; /* Emboss +128 */
            *nv    = 0x00000228u;
            break;
    }
}

static int wait_hw_idle(FpgaFilters *f, int max_wait_us) {
    if (!f->busy || !f->regs) return 0;
    int left = max_wait_us;
    uint32_t st = 0u;
    while (left > 0) {
        st = reg_r32(f->regs, OD_REG_AP_CTRL);
        if (st & (OD_AP_DONE | OD_AP_IDLE)) {
            f->last_cycles = reg_r32(f->regs, OD_REG_CYCLE_COUNT);
            f->last_ms = (double)f->last_cycles * 1000.0 / (double)OD_FPGA_PL_CLK_HZ;
            f->busy = 0;
            f->frames_done++;
            return 0;
        }
        struct timespec ts = { 0, 25000L };
        nanosleep(&ts, NULL);
        left -= 25;
    }
    f->hw_fault = 1;
    fprintf(stderr, "[fpga] HW timeout after %d us (ap_ctrl=0x%02x) - FPGA tiles disabled.\n",
            max_wait_us, (unsigned)st);
    return -1;
}

int fpga_filters_init(FpgaFilters *f, int fullres_mode) {
    char uio_dev[64];
    if (!f) return -1;
    memset(f, 0, sizeof(*f));
    f->uio_fd = -1;
    f->src_buf.dmabuf_fd = -1;
    f->dst_buf.dmabuf_fd = -1;
    f->fullres_mode = fullres_mode ? 1 : 0;
    f->visible = 1;
    f->scene_u_max = 1.0f;
    f->scene_v_max = 1.0f;

    if (find_uio_device(uio_dev, sizeof(uio_dev)) != 0) {
        fprintf(stderr,
                "[fpga] Overlay '%s' not loaded (no UIO device found) - continuing without FPGA tiles.\n"
                "[fpga] Load on KV260 with: sudo ~/ocean_drive_pkg/install_on_kv260.sh\n",
                OD_FPGA_UIO_NAME);
        return 0; /* non-fatal fallback */
    }

    f->uio_fd = open(uio_dev, O_RDWR | O_SYNC | O_CLOEXEC);
    if (f->uio_fd < 0) {
        fprintf(stderr, "[fpga] open(%s) failed (%s) - continuing without FPGA tiles.\n",
                uio_dev, strerror(errno));
        return 0;
    }

    f->regs = (volatile uint8_t *)mmap(NULL, OD_FPGA_AXI_SIZE, PROT_READ | PROT_WRITE,
                                       MAP_SHARED, f->uio_fd, 0);
    if (f->regs == MAP_FAILED) {
        fprintf(stderr, "[fpga] mmap(%s) failed (%s) - continuing without FPGA tiles.\n",
                uio_dev, strerror(errno));
        f->regs = NULL;
        fpga_filters_cleanup(f);
        return 0;
    }

    size_t src_bytes = f->fullres_mode ? (1280u * 720u * 4u) : (OD_TILE_W * OD_TILE_H * 4u);
    size_t dst_bytes = OD_ATLAS_W * OD_ATLAS_H * 4u;
    if (cma_alloc(&f->src_buf, src_bytes) != 0 || cma_alloc(&f->dst_buf, dst_bytes) != 0) {
        fpga_filters_cleanup(f);
        return 0;
    }

    f->prog_quad = build_quad_prog();
    if (!f->prog_quad) {
        fpga_filters_cleanup(f);
        return 0;
    }
    f->u_tex = glGetUniformLocation(f->prog_quad, "uTex");
    f->u_color = glGetUniformLocation(f->prog_quad, "uColor");

    glGenBuffers(1, &f->vbo_quad);
    glBindBuffer(GL_ARRAY_BUFFER, f->vbo_quad);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(4u * sizeof(QuadVert)), NULL, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    static const unsigned char white_px[16] = {
        255, 255, 255, 255, 255, 255, 255, 255,
        255, 255, 255, 255, 255, 255, 255, 255
    };
    glGenTextures(1, &f->white_tex);
    glBindTexture(GL_TEXTURE_2D, f->white_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, white_px);

    glGenTextures(1, &f->atlas_tex);
    glBindTexture(GL_TEXTURE_2D, f->atlas_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, (GLsizei)OD_ATLAS_W, (GLsizei)OD_ATLAS_H,
                 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);

    glGenTextures(1, &f->cap_tex);
    glBindTexture(GL_TEXTURE_2D, f->cap_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, (GLsizei)OD_TILE_W, (GLsizei)OD_TILE_H,
                 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);

    glGenFramebuffers(1, &f->cap_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, f->cap_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, f->cap_tex, 0);
    GLenum fb_st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (fb_st != GL_FRAMEBUFFER_COMPLETE) {
        fprintf(stderr, "[fpga] cap_fbo incomplete (0x%x) - continuing without FPGA tiles.\n", (unsigned)fb_st);
        fpga_filters_cleanup(f);
        return 0;
    }

    f->available = 1;
    printf("[fpga] Active on %s (src_phys=0x%llx dst_phys=0x%llx, mode=%s)\n",
           uio_dev,
           (unsigned long long)f->src_buf.phys,
           (unsigned long long)f->dst_buf.phys,
           f->fullres_mode ? "1280x720 4x-HW-downscale" : "320x180 direct");
    return 0;
}

void fpga_filters_set_scene_uv(FpgaFilters *f, float u_max, float v_max) {
    if (!f) return;
    if (u_max <= 0.0f || u_max > 1.0f) u_max = 1.0f;
    if (v_max <= 0.0f || v_max > 1.0f) v_max = 1.0f;
    f->scene_u_max = u_max;
    f->scene_v_max = v_max;
}

static void kick_fpga_hw(FpgaFilters *f, uint32_t src_w, uint32_t src_h, uint32_t mode) {
    uint32_t sobel = 0u, conv = 0u, nv = 0u;
    preset_params(f->preset, &sobel, &conv, &nv);
    __sync_synchronize();

    reg_w32(f->regs, OD_REG_SRC_ADDR_LO, (uint32_t)(f->src_buf.phys & 0xFFFFFFFFULL));
    reg_w32(f->regs, OD_REG_SRC_ADDR_HI, (uint32_t)(f->src_buf.phys >> 32));
    reg_w32(f->regs, OD_REG_DST_ADDR_LO, (uint32_t)(f->dst_buf.phys & 0xFFFFFFFFULL));
    reg_w32(f->regs, OD_REG_DST_ADDR_HI, (uint32_t)(f->dst_buf.phys >> 32));
    reg_w32(f->regs, OD_REG_SRC_W, src_w);
    reg_w32(f->regs, OD_REG_SRC_H, src_h);
    reg_w32(f->regs, OD_REG_SRC_STRIDE, src_w * 4u);
    reg_w32(f->regs, OD_REG_DST_STRIDE, OD_ATLAS_W * 4u);
    reg_w32(f->regs, OD_REG_MODE, mode);
    reg_w32(f->regs, OD_REG_SOBEL_CFG, sobel);
    reg_w32(f->regs, OD_REG_CONV_CFG, conv);
    reg_w32(f->regs, OD_REG_CONV_K0, 0u);
    reg_w32(f->regs, OD_REG_CONV_K1, 0u);
    reg_w32(f->regs, OD_REG_CONV_K2, 0u);
    reg_w32(f->regs, OD_REG_NV_CFG, nv);
    reg_w32(f->regs, OD_REG_AP_CTRL, OD_AP_START);
    f->busy = 1;
}

void fpga_filters_begin_frame(FpgaFilters *f) {
    if (!f || !f->available || f->hw_fault || !f->cap_pending) return;
    if (f->busy) {
        if (wait_hw_idle(f, 50000) != 0) {
            f->visible = 0;
            f->cap_pending = 0;
            return;
        }
    }

    /* Read previous frame's completed 320x180 FBO before Window FB 0 is bound (zero GPU stall) */
    glBindFramebuffer(GL_FRAMEBUFFER, f->cap_fbo);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadPixels(0, 0, (GLsizei)OD_TILE_W, (GLsizei)OD_TILE_H,
                 GL_RGBA, GL_UNSIGNED_BYTE, f->src_buf.virt);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    f->cap_pending = 0;

    /* Launch PL DMA accelerator asynchronously during 3D scene rendering */
    kick_fpga_hw(f, OD_TILE_W, OD_TILE_H, OD_MODE_FLIP_Y);
}

void fpga_filters_capture_scene(FpgaFilters *f, GLuint scene_tex) {
    if (!f || !f->available || f->hw_fault || f->fullres_mode) return;
    unsigned idx = f->frame_idx;
    int kick_now = ((idx % 3u) == 0u) || !f->has_atlas;
    if (!f->visible || f->cap_pending || scene_tex == 0 || !kick_now) return;

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_BLEND);
    glDepthMask(GL_FALSE);

    glBindFramebuffer(GL_FRAMEBUFFER, f->cap_fbo);
    glViewport(0, 0, (GLsizei)OD_TILE_W, (GLsizei)OD_TILE_H);
    glUseProgram(f->prog_quad);
    draw_quad_ndc(f, -1.0f, -1.0f, 1.0f, 1.0f,
                  0.0f, f->scene_v_max, f->scene_u_max, 0.0f,
                  scene_tex, 1.0f, 1.0f, 1.0f, 1.0f);

    /* Restore attrib/buffer state cleanly for post_end_scene() composite pass */
    glDisableVertexAttribArray(2);
    glEnableVertexAttribArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glActiveTexture(GL_TEXTURE0);
    f->cap_pending = 1;
}

void fpga_filters_composite(FpgaFilters *f, int win_w, int win_h, int use_post) {
    if (!f || !f->available) return;

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_BLEND);
    glDepthMask(GL_FALSE);
    glUseProgram(f->prog_quad);

    /* 1. Harvest completed async FPGA job (AP_DONE already ready after 3D frame) */
    if (f->busy) {
        if (wait_hw_idle(f, 50000) == 0) {
            __sync_synchronize();
            glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
            glBindTexture(GL_TEXTURE_2D, f->atlas_tex);
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, (GLsizei)OD_ATLAS_W, (GLsizei)OD_ATLAS_H,
                            GL_RGBA, GL_UNSIGNED_BYTE, f->dst_buf.virt);
            f->has_atlas = 1;
        } else {
            f->visible = 0;
        }
    }

    /* 2. Fallback readback only for --fpga-fullres or --no-post (direct mode) */
    unsigned idx = f->frame_idx++;
    if ((f->fullres_mode || !use_post) && f->visible && !f->busy && !f->hw_fault) {
        int kick_full = ((idx % 4u) == 0u) || !f->has_atlas;
        if (kick_full && win_w == 1280 && win_h == 720 && f->src_buf.size >= 1280u * 720u * 4u) {
            glPixelStorei(GL_PACK_ALIGNMENT, 4);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            glReadPixels(0, 0, 1280, 720, GL_RGBA, GL_UNSIGNED_BYTE, f->src_buf.virt);
            kick_fpga_hw(f, 1280u, 720u, OD_MODE_FLIP_Y | OD_MODE_DOWNSCALE_4X);
        }
    }

    /* 3. Composite the 4 framed Picture-in-Picture FPGA tiles onto window FB 0 */
    if (f->has_atlas && f->visible && win_w > 0 && win_h > 0) {
        static const float bcol[4][3] = {
            { 0.16f, 0.92f, 1.00f }, /* Tile 0: Sobel Neon (Cyan) */
            { 1.00f, 0.55f, 0.14f }, /* Tile 1: Thermal LUT (Amber/Orange) */
            { 0.85f, 0.90f, 0.96f }, /* Tile 2: Conv 3x3 (Silver) */
            { 0.22f, 1.00f, 0.38f }  /* Tile 3: Night-Vision / Retro (Phosphor Green) */
        };
        static const float uv_rect[4][4] = {
            { 0.0f, 0.0f, 0.5f, 0.5f },
            { 0.5f, 0.0f, 1.0f, 0.5f },
            { 0.0f, 0.5f, 0.5f, 1.0f },
            { 0.5f, 0.5f, 1.0f, 1.0f }
        };

        glViewport(0, 0, win_w, win_h);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        int bottom_strip = (f->preset % 3) == 1;
        float bw = 2.0f * 2.0f / (float)win_w;
        float bh = 2.0f * 2.0f / (float)win_h;
        float pad_x = 2.0f * 10.0f / (float)win_w;
        float pad_y = 2.0f * 10.0f / (float)win_h;

        for (int t = 0; t < 4; ++t) {
            float tx0, ty0, tx1, ty1;
            if (!bottom_strip) {
                /* Right vertical column of 4 stacked 16:9 tiles */
                float tw = 2.0f * 0.205f;
                float th = tw * ((float)win_w / (float)win_h) * (9.0f / 16.0f);
                float gap = 2.0f * 8.0f / (float)win_h;
                float total_h = 4.0f * th + 3.0f * gap;
                float top_y = 0.5f * total_h;
                tx1 = 1.0f - pad_x;
                tx0 = tx1 - tw;
                ty1 = top_y - (float)t * (th + gap);
                ty0 = ty1 - th;
            } else {
                /* Bottom horizontal 1x4 strip */
                float tw = 2.0f * 0.220f;
                float th = tw * ((float)win_w / (float)win_h) * (9.0f / 16.0f);
                float gap = 2.0f * 10.0f / (float)win_w;
                float total_w = 4.0f * tw + 3.0f * gap;
                float start_x = -0.5f * total_w;
                tx0 = start_x + (float)t * (tw + gap);
                tx1 = tx0 + tw;
                ty0 = -1.0f + pad_y;
                ty1 = ty0 + th;
            }

            /* Outer translucent shadow + colored neon frame */
            draw_quad_ndc(f, tx0 - bw * 1.5f, ty0 - bh * 1.5f, tx1 + bw * 1.5f, ty1 + bh * 1.5f,
                          0, 0, 1, 1, f->white_tex, 0.03f, 0.04f, 0.07f, 0.72f);
            draw_quad_ndc(f, tx0 - bw, ty0 - bh, tx1 + bw, ty1 + bh,
                          0, 0, 1, 1, f->white_tex, bcol[t][0], bcol[t][1], bcol[t][2], 0.92f);

            /* Tile image */
            glDisable(GL_BLEND);
            draw_quad_ndc(f, tx0, ty0, tx1, ty1,
                          uv_rect[t][0], uv_rect[t][1], uv_rect[t][2], uv_rect[t][3],
                          f->atlas_tex, 1.0f, 1.0f, 1.0f, 1.0f);
            glEnable(GL_BLEND);
        }
        glDisable(GL_BLEND);
    }

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glDepthMask(GL_TRUE);
}

void fpga_filters_process_and_draw(FpgaFilters *f, GLuint scene_tex,
                                   int win_w, int win_h, int use_post) {
    if (!f || !f->available) return;
    if (use_post && !f->fullres_mode && scene_tex != 0) {
        fpga_filters_capture_scene(f, scene_tex);
    }
    fpga_filters_composite(f, win_w, win_h, use_post);
}

void fpga_filters_toggle_visible(FpgaFilters *f) {
    if (!f || !f->available) return;
    f->visible = !f->visible;
    printf("[fpga] 4-Tile PiP overlay: %s\n", f->visible ? "ON" : "OFF");
}

void fpga_filters_cycle_preset(FpgaFilters *f) {
    if (!f || !f->available) return;
    f->preset = (f->preset + 1) % 3;
    static const char *names[3] = {
        "Right Column (Sobel Neon / Thermal / Emboss / NightVision)",
        "Bottom Strip (Sobel Neon / Thermal / Sharpen / Retro Synthwave)",
        "Right Column (Sobel Gray / Thermal / Gaussian / NightVision)"
    };
    printf("[fpga] Filter preset -> %s\n", names[f->preset]);
}

void fpga_filters_cleanup(FpgaFilters *f) {
    if (!f) return;
    if (f->busy && f->regs) {
        (void)wait_hw_idle(f, 200000);
    }
    if (f->cap_fbo)   { glDeleteFramebuffers(1, &f->cap_fbo); f->cap_fbo = 0; }
    if (f->cap_tex)   { glDeleteTextures(1, &f->cap_tex); f->cap_tex = 0; }
    if (f->atlas_tex) { glDeleteTextures(1, &f->atlas_tex); f->atlas_tex = 0; }
    if (f->white_tex) { glDeleteTextures(1, &f->white_tex); f->white_tex = 0; }
    if (f->vbo_quad)  { glDeleteBuffers(1, &f->vbo_quad); f->vbo_quad = 0; }
    if (f->prog_quad) { glDeleteProgram(f->prog_quad); f->prog_quad = 0; }

    if (f->busy) {
        fprintf(stderr, "[fpga] WARNING: HW still active during cleanup - skipping CMA buffer free for safety.\n");
    } else {
        cma_free(&f->src_buf);
        cma_free(&f->dst_buf);
    }

    if (f->regs) {
        munmap((void *)(uintptr_t)f->regs, OD_FPGA_AXI_SIZE);
        f->regs = NULL;
    }
    if (f->uio_fd >= 0) {
        close(f->uio_fd);
        f->uio_fd = -1;
    }
    f->available = 0;
}
