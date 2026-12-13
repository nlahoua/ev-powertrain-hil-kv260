/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef OD_CMA_H
#define OD_CMA_H

#ifdef __KERNEL__
#include <linux/ioctl.h>
#include <linux/types.h>
typedef __u64 od_cma_u64;
#else
#include <stdint.h>
#include <sys/ioctl.h>
typedef uint64_t od_cma_u64;
#endif

#define OD_CMA_DEV_PATH "/dev/od_cma"

struct od_cma_alloc {
    od_cma_u64 size;
    od_cma_u64 phys_addr;
};

#define OD_CMA_IOC_ALLOC _IOWR('O', 0x01, struct od_cma_alloc)

#endif /* OD_CMA_H */
