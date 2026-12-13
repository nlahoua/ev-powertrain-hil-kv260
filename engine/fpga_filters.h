// SPDX-License-Identifier: MIT
#ifndef FPGA_FILTERS_H
#define FPGA_FILTERS_H

#include <GLES2/gl2.h>
#include <stddef.h>
#include <stdint.h>

#include "../hardware/common/fpga_filter_regs.h"
#include "../hardware/driver/od_cma.h"

typedef struct {
    int      dmabuf_fd;
    void    *virt;
    size_t   size;
    uint64_t phys;
} FpgaCmaBuf;

typedef struct {
    int available;
    int visible;
    int fullres_mode;
    int preset; /* 0 = Right column (Emboss/Neon/NV), 1 = Bottom strip (Sharpen/Retro), 2 = Right col (Gaussian/GraySobel) */
    int busy;
    int hw_fault;
    int has_atlas;
    int cap_pending;
    unsigned frame_idx;
    float scene_u_max;
    float scene_v_max;

    int uio_fd;
    volatile uint8_t *regs;

    FpgaCmaBuf src_buf;
    FpgaCmaBuf dst_buf;

    GLuint cap_fbo;
    GLuint cap_tex;
    GLuint atlas_tex;
    GLuint white_tex;
    GLuint prog_quad;
    GLuint vbo_quad;
    GLint  u_tex;
    GLint  u_color;

    uint32_t last_cycles;
    double   last_ms;
    uint64_t frames_done;
} FpgaFilters;

/* Non-fatal: sets f->available=0 with diagnostic message if overlay is not loaded. */
int  fpga_filters_init(FpgaFilters *f, int fullres_mode);
void fpga_filters_set_scene_uv(FpgaFilters *f, float u_max, float v_max);
void fpga_filters_begin_frame(FpgaFilters *f);
void fpga_filters_capture_scene(FpgaFilters *f, GLuint scene_tex);
void fpga_filters_composite(FpgaFilters *f, int win_w, int win_h, int use_post);
void fpga_filters_process_and_draw(FpgaFilters *f, GLuint scene_tex,
                                   int win_w, int win_h, int use_post);
void fpga_filters_toggle_visible(FpgaFilters *f);
void fpga_filters_cycle_preset(FpgaFilters *f);
void fpga_filters_cleanup(FpgaFilters *f);

#endif /* FPGA_FILTERS_H */
