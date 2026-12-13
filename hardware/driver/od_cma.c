// SPDX-License-Identifier: GPL-2.0-only
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "od_cma.h"

#define OD_CMA_MAX_BYTES (64UL << 20)

struct od_cma_ctx {
    struct mutex lock;
    void        *cpu_addr;
    dma_addr_t   dma_addr;
    size_t       size;
};

static struct miscdevice od_cma_misc;

static int od_cma_open(struct inode *inode, struct file *file) {
    struct od_cma_ctx *ctx;

    (void)inode;
    ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
    if (!ctx) {
        return -ENOMEM;
    }
    mutex_init(&ctx->lock);
    file->private_data = ctx;
    return 0;
}

static long od_cma_ioctl(struct file *file, unsigned int cmd, unsigned long arg) {
    struct od_cma_ctx *ctx = file->private_data;
    struct od_cma_alloc req;
    size_t alloc_sz;
    void *cpu;
    dma_addr_t dma = 0;

    if (cmd != OD_CMA_IOC_ALLOC) {
        return -ENOTTY;
    }
    if (copy_from_user(&req, (void __user *)arg, sizeof(req))) {
        return -EFAULT;
    }
    if (req.size == 0 || req.size > OD_CMA_MAX_BYTES) {
        return -EINVAL;
    }
    alloc_sz = PAGE_ALIGN((size_t)req.size);

    mutex_lock(&ctx->lock);
    if (ctx->cpu_addr) {
        mutex_unlock(&ctx->lock);
        return -EBUSY;
    }

    cpu = dma_alloc_coherent(od_cma_misc.this_device, alloc_sz, &dma, GFP_KERNEL);
    if (!cpu) {
        mutex_unlock(&ctx->lock);
        return -ENOMEM;
    }
    ctx->cpu_addr = cpu;
    ctx->dma_addr = dma;
    ctx->size = alloc_sz;
    mutex_unlock(&ctx->lock);

    req.size = (od_cma_u64)alloc_sz;
    req.phys_addr = (od_cma_u64)dma;
    if (copy_to_user((void __user *)arg, &req, sizeof(req))) {
        return -EFAULT;
    }
    return 0;
}

static int od_cma_mmap(struct file *file, struct vm_area_struct *vma) {
    struct od_cma_ctx *ctx = file->private_data;
    unsigned long req_len = vma->vm_end - vma->vm_start;
    int ret;

    mutex_lock(&ctx->lock);
    if (!ctx->cpu_addr) {
        mutex_unlock(&ctx->lock);
        return -EINVAL;
    }
    if (vma->vm_pgoff != 0 || req_len > ctx->size) {
        mutex_unlock(&ctx->lock);
        return -EINVAL;
    }
    ret = dma_mmap_coherent(od_cma_misc.this_device, vma, ctx->cpu_addr, ctx->dma_addr, ctx->size);
    mutex_unlock(&ctx->lock);
    return ret;
}

static int od_cma_release(struct inode *inode, struct file *file) {
    struct od_cma_ctx *ctx = file->private_data;

    (void)inode;
    if (ctx) {
        if (ctx->cpu_addr) {
            dma_free_coherent(od_cma_misc.this_device, ctx->size, ctx->cpu_addr, ctx->dma_addr);
        }
        kfree(ctx);
    }
    return 0;
}

static const struct file_operations od_cma_fops = {
    .owner          = THIS_MODULE,
    .open           = od_cma_open,
    .unlocked_ioctl = od_cma_ioctl,
    .mmap           = od_cma_mmap,
    .release        = od_cma_release,
};

static struct miscdevice od_cma_misc = {
    .minor = MISC_DYNAMIC_MINOR,
    .name  = "od_cma",
    .fops  = &od_cma_fops,
    .mode  = 0666,
};

static int __init od_cma_init(void) {
    int ret = misc_register(&od_cma_misc);
    if (ret) {
        pr_err("od_cma: misc_register failed (%d)\n", ret);
        return ret;
    }
    ret = dma_coerce_mask_and_coherent(od_cma_misc.this_device, DMA_BIT_MASK(32));
    if (ret) {
        pr_err("od_cma: dma_coerce_mask_and_coherent failed (%d)\n", ret);
        misc_deregister(&od_cma_misc);
        return ret;
    }
    pr_info("od_cma: loaded (/dev/od_cma, 32-bit coherent CMA)\n");
    return 0;
}

static void __exit od_cma_exit(void) {
    misc_deregister(&od_cma_misc);
    pr_info("od_cma: unloaded\n");
}

module_init(od_cma_init);
module_exit(od_cma_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Lahouague Nizar");
MODULE_DESCRIPTION("Coherent CMA buffer allocator with phys_addr ioctl for KV260 PL DMA");
