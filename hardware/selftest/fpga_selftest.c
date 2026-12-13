// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "../common/fpga_filter_regs.h"
#include "../driver/od_cma.h"

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    int      fd;
    void    *virt;
    size_t   size;
    uint64_t phys;
} CmaBuffer;

static int cma_alloc(CmaBuffer *buf, size_t size) {
    memset(buf, 0, sizeof(*buf));
    buf->fd = -1;

    int fd = open(OD_CMA_DEV_PATH, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        perror("open(/dev/od_cma)");
        return -1;
    }

    struct od_cma_alloc req;
    memset(&req, 0, sizeof(req));
    req.size = (uint64_t)size;
    req.phys_addr = 0;

    if (ioctl(fd, OD_CMA_IOC_ALLOC, &req) < 0) {
        perror("OD_CMA_IOC_ALLOC");
        close(fd);
        return -1;
    }

    buf->virt = mmap(NULL, (size_t)req.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (buf->virt == MAP_FAILED) {
        perror("mmap(/dev/od_cma)");
        buf->virt = NULL;
        close(fd);
        return -1;
    }

    buf->fd = fd;
    buf->size = (size_t)req.size;
    buf->phys = req.phys_addr;
    memset(buf->virt, 0, size);
    return 0;
}

static void cma_free(CmaBuffer *buf) {
    if (!buf) return;
    if (buf->virt) {
        munmap(buf->virt, buf->size);
        buf->virt = NULL;
    }
    if (buf->fd >= 0) {
        close(buf->fd);
        buf->fd = -1;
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

static inline void reg_write32(volatile uint8_t *base, uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(base + off) = v;
}

static inline uint32_t reg_read32(volatile uint8_t *base, uint32_t off) {
    return *(volatile uint32_t *)(base + off);
}

static int load_ppm_rgba(const char *path, uint8_t *dst_rgba, int expect_w, int expect_h) {
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;
    char magic[4] = {0};
    if (fscanf(fp, "%2s", magic) != 1 || strcmp(magic, "P6") != 0) {
        fclose(fp);
        return -1;
    }
    int c = fgetc(fp);
    while (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '#') {
        if (c == '#') {
            while ((c = fgetc(fp)) != '\n' && c != EOF) {}
        } else {
            c = fgetc(fp);
        }
    }
    if (c != EOF) ungetc(c, fp);

    int w = 0, h = 0, maxv = 0;
    if (fscanf(fp, "%d %d %d", &w, &h, &maxv) != 3 || w != expect_w || h != expect_h || maxv != 255) {
        fclose(fp);
        return -1;
    }
    fgetc(fp);
    size_t npix = (size_t)w * (size_t)h;
    uint8_t *rgb = (uint8_t *)malloc(npix * 3u);
    if (!rgb) { fclose(fp); return -1; }
    if (fread(rgb, 1, npix * 3u, fp) != npix * 3u) {
        free(rgb);
        fclose(fp);
        return -1;
    }
    fclose(fp);

    for (size_t i = 0; i < npix; ++i) {
        dst_rgba[i * 4u + 0u] = rgb[i * 3u + 0u];
        dst_rgba[i * 4u + 1u] = rgb[i * 3u + 1u];
        dst_rgba[i * 4u + 2u] = rgb[i * 3u + 2u];
        dst_rgba[i * 4u + 3u] = 255u;
    }
    free(rgb);
    return 0;
}

static void generate_test_pattern(uint8_t *dst_rgba, int w, int h) {
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * 4u;
            uint8_t checker = (((x / 32) ^ (y / 32)) & 1) ? 40 : 0;
            dst_rgba[i + 0] = (uint8_t)((x * 255) / w);
            dst_rgba[i + 1] = (uint8_t)((y * 255) / h);
            dst_rgba[i + 2] = (uint8_t)(128 + checker);
            dst_rgba[i + 3] = 255;
        }
    }
}

static int save_rgba_ppm(const char *path, const uint8_t *rgba, int w, int h, int stride_bytes,
                         int x0, int y0, int sub_w, int sub_h) {
    (void)w;
    (void)h;
    FILE *fp = fopen(path, "wb");
    if (!fp) return -1;
    fprintf(fp, "P6\n%d %d\n255\n", sub_w, sub_h);
    uint8_t *row = (uint8_t *)malloc((size_t)sub_w * 3u);
    if (!row) { fclose(fp); return -1; }
    for (int y = 0; y < sub_h; ++y) {
        const uint8_t *src_row = rgba + (size_t)(y0 + y) * (size_t)stride_bytes + (size_t)x0 * 4u;
        for (int x = 0; x < sub_w; ++x) {
            row[x * 3 + 0] = src_row[x * 4 + 0];
            row[x * 3 + 1] = src_row[x * 4 + 1];
            row[x * 3 + 2] = src_row[x * 4 + 2];
        }
        fwrite(row, 1, (size_t)sub_w * 3u, fp);
    }
    free(row);
    fclose(fp);
    return 0;
}

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec * 1e-6;
}

static int run_hw_job(volatile uint8_t *regs, CmaBuffer *src, CmaBuffer *dst,
                      uint32_t src_w, uint32_t src_h, uint32_t mode) {
    reg_write32(regs, OD_REG_SRC_ADDR_LO, (uint32_t)(src->phys & 0xFFFFFFFFULL));
    reg_write32(regs, OD_REG_SRC_ADDR_HI, (uint32_t)(src->phys >> 32));
    reg_write32(regs, OD_REG_DST_ADDR_LO, (uint32_t)(dst->phys & 0xFFFFFFFFULL));
    reg_write32(regs, OD_REG_DST_ADDR_HI, (uint32_t)(dst->phys >> 32));
    reg_write32(regs, OD_REG_SRC_W, src_w);
    reg_write32(regs, OD_REG_SRC_H, src_h);
    reg_write32(regs, OD_REG_SRC_STRIDE, src_w * 4u);
    reg_write32(regs, OD_REG_DST_STRIDE, OD_ATLAS_W * 4u);
    reg_write32(regs, OD_REG_MODE, mode);
    reg_write32(regs, OD_REG_SOBEL_CFG, OD_DEFAULT_SOBEL_CFG);
    reg_write32(regs, OD_REG_CONV_CFG, OD_DEFAULT_CONV_CFG);
    reg_write32(regs, OD_REG_CONV_K0, 0u);
    reg_write32(regs, OD_REG_CONV_K1, 0u);
    reg_write32(regs, OD_REG_CONV_K2, 0u);
    reg_write32(regs, OD_REG_NV_CFG, OD_DEFAULT_NV_CFG);

    (void)src;
    (void)dst;
    __sync_synchronize();

    double t0 = now_ms();
    reg_write32(regs, OD_REG_AP_CTRL, OD_AP_START);

    int timeout_us = 200000;
    while (timeout_us > 0) {
        uint32_t st = reg_read32(regs, OD_REG_AP_CTRL);
        if (st & (OD_AP_DONE | OD_AP_IDLE)) {
            break;
        }
        struct timespec ts = { 0, 50000L };
        nanosleep(&ts, NULL);
        timeout_us -= 50;
    }
    double t1 = now_ms();

    if (timeout_us <= 0) {
        fprintf(stderr, "ERROR: FPGA timeout! AP_CTRL=0x%08x\n", reg_read32(regs, OD_REG_AP_CTRL));
        return -1;
    }

    __sync_synchronize();

    uint32_t cycles = reg_read32(regs, OD_REG_CYCLE_COUNT);
    double hw_ms = (double)cycles * 1000.0 / (double)OD_FPGA_PL_CLK_HZ;
    double bytes = (double)(src_w * src_h * 4u + OD_ATLAS_W * OD_ATLAS_H * 4u);
    double mbps = (hw_ms > 0.0) ? (bytes / (hw_ms * 1000.0)) : 0.0;
    printf("[selftest] mode=0x%x src=%ux%u -> HW %u cycles (%.3f ms @ %.3fMHz, wall=%.3f ms, %.1f MB/s)\n",
           mode, src_w, src_h, cycles, hw_ms, (double)OD_FPGA_PL_CLK_HZ / 1e6, t1 - t0, mbps);
    return 0;
}

int main(int argc, char **argv) {
    const char *ppm_path = (argc > 1) ? argv[1] : NULL;
    char uio_dev[64];

    if (find_uio_device(uio_dev, sizeof(uio_dev)) != 0) {
        fprintf(stderr, "ERROR: UIO device '%s' not found in /sys/class/uio/uio*/name.\n"
                        "Load the overlay first: sudo ~/ocean_drive_pkg/install_on_kv260.sh\n",
                OD_FPGA_UIO_NAME);
        return 1;
    }
    printf("[selftest] Found UIO device: %s\n", uio_dev);

    int uio_fd = open(uio_dev, O_RDWR | O_SYNC | O_CLOEXEC);
    if (uio_fd < 0) {
        perror("open(uio)");
        return 1;
    }
    volatile uint8_t *regs = (volatile uint8_t *)mmap(NULL, OD_FPGA_AXI_SIZE, PROT_READ | PROT_WRITE,
                                                      MAP_SHARED, uio_fd, 0);
    if (regs == MAP_FAILED) {
        perror("mmap(uio)");
        close(uio_fd);
        return 1;
    }
    printf("[selftest] Initial AP_CTRL=0x%08x\n", reg_read32(regs, OD_REG_AP_CTRL));

    CmaBuffer src_buf, dst_buf;
    if (cma_alloc(&src_buf, 1280u * 720u * 4u) != 0 ||
        cma_alloc(&dst_buf, OD_ATLAS_W * OD_ATLAS_H * 4u) != 0) {
        cma_free(&src_buf);
        cma_free(&dst_buf);
        munmap((void *)(uintptr_t)regs, OD_FPGA_AXI_SIZE);
        close(uio_fd);
        return 1;
    }
    printf("[selftest] CMA src phys=0x%llx dst phys=0x%llx\n",
           (unsigned long long)src_buf.phys, (unsigned long long)dst_buf.phys);

    if (ppm_path && load_ppm_rgba(ppm_path, (uint8_t *)src_buf.virt, 1280, 720) == 0) {
        printf("[selftest] Loaded 1280x720 PPM: %s\n", ppm_path);
    } else {
        printf("[selftest] Using generated 1280x720 test pattern\n");
        generate_test_pattern((uint8_t *)src_buf.virt, 1280, 720);
    }

    /* Test 1: Full 1280x720 4x4 hardware downscale -> 640x360 atlas */
    if (run_hw_job(regs, &src_buf, &dst_buf, 1280u, 720u, OD_MODE_DOWNSCALE_4X) != 0) {
        cma_free(&src_buf);
        cma_free(&dst_buf);
        munmap((void *)(uintptr_t)regs, OD_FPGA_AXI_SIZE);
        close(uio_fd);
        return 1;
    }

    save_rgba_ppm("fpga_out_atlas_640x360.ppm", (const uint8_t *)dst_buf.virt, 640, 360, 640 * 4, 0, 0, 640, 360);
    save_rgba_ppm("fpga_tile0_sobel.ppm",       (const uint8_t *)dst_buf.virt, 640, 360, 640 * 4, 0, 0, 320, 180);
    save_rgba_ppm("fpga_tile1_thermal.ppm",     (const uint8_t *)dst_buf.virt, 640, 360, 640 * 4, 320, 0, 320, 180);
    save_rgba_ppm("fpga_tile2_emboss.ppm",      (const uint8_t *)dst_buf.virt, 640, 360, 640 * 4, 0, 180, 320, 180);
    save_rgba_ppm("fpga_tile3_nightvision.ppm", (const uint8_t *)dst_buf.virt, 640, 360, 640 * 4, 320, 180, 320, 180);
    printf("[selftest] Saved fpga_out_atlas_640x360.ppm and 4 individual tile PPMs.\n");

    /* Test 2: Direct 320x180 mode */
    if (run_hw_job(regs, &src_buf, &dst_buf, 320u, 180u, 0u) != 0) {
        cma_free(&src_buf);
        cma_free(&dst_buf);
        munmap((void *)(uintptr_t)regs, OD_FPGA_AXI_SIZE);
        close(uio_fd);
        return 1;
    }

    cma_free(&src_buf);
    cma_free(&dst_buf);
    munmap((void *)(uintptr_t)regs, OD_FPGA_AXI_SIZE);
    close(uio_fd);
    printf("[selftest] PASSED.\n");
    return 0;
}
