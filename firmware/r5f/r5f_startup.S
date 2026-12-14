/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Production Cortex-R5F_0 Startup, PMSAv7 MPU, VFPv3-D16 & FPU-Safe IRQ
 * Target: AMD Kria KV260 (Zynq UltraScale+ R5F_0, Split Mode, 100% ATCM/BTCM)
 */
    .syntax unified
    .cpu cortex-r5
    .arm

    .section .vectors, "ax"
    .global _boot
_boot:
    ldr pc, =_reset_handler
    ldr pc, =_undef_handler
    ldr pc, =_svc_handler
    ldr pc, =_pabt_handler
    ldr pc, =_dabt_handler
    nop
    ldr pc, =_irq_handler
    ldr pc, =_fiq_handler

    .section .boot, "ax"
_reset_handler:
    cpsid if

    /* SCTLR: low vectors in ATCM (V=0), branch prediction (Z=1), MPU off during setup */
    mrc p15, 0, r0, c1, c0, 0
    bic r0, r0, #(1 << 13)      /* V = 0 */
    bic r0, r0, #(1 << 0)       /* M = 0 (MPU off while programming regions) */
    orr r0, r0, #(1 << 11)      /* Z = 1 (branch prediction) */
    mcr p15, 0, r0, c1, c0, 0
    isb

    /* Enable VFPv3-D16 FPU (CP10 + CP11 full access) */
    mrc p15, 0, r0, c1, c0, 2
    orr r0, r0, #(0xF << 20)
    mcr p15, 0, r0, c1, c0, 2
    isb
    mov r0, #(1 << 30)          /* FPEXC.EN = 1 */
    vmsr fpexc, r0
    /* Flush-to-zero + default-NaN for deterministic cycle-exact FP32 timing */
    mov r0, #(0x03 << 24)       /* DN=1, FZ=1 */
    vmsr fpscr, r0

    /* Configure PMSAv7 MPU regions:
     *   R0: 0x00000000 4 GB background — Strongly-Ordered, RW (safe default for any MMIO)
     *   R1: 0x00000000 64 KB ATCM      — Normal Non-Cacheable (zero-wait TCM), RX+RW
     *   R2: 0x00020000 64 KB BTCM      — Normal Non-Cacheable (zero-wait TCM), RW, XN
     *   R3: 0x80000000 128 KB PL LPD   — Device Non-Shareable, RW, XN
     *   R4: 0xF9000000 64 KB RPU GIC   — Strongly-Ordered, RW, XN
     */
    /* Region 0: 4 GB background (size=31 -> (31<<1)|1 = 0x3F), AP=RW(0x3<<8), TEX=0,C=0,B=0 (SO), XN=1 */
    mov r0, #0
    mcr p15, 0, r0, c6, c2, 0
    mov r0, #0x00000000
    mcr p15, 0, r0, c6, c1, 0
    ldr r0, =0x00001300         /* XN=1, AP=011 (RW), SO */
    mcr p15, 0, r0, c6, c1, 4
    mov r0, #0x3F               /* 4 GB, Enable */
    mcr p15, 0, r0, c6, c1, 2

    /* Region 1: ATCM 0x00000000, 64 KB (size=15 -> (15<<1)|1 = 0x1F), Normal NC (TEX=1,C=0,B=0), AP=RW, X=0 */
    mov r0, #1
    mcr p15, 0, r0, c6, c2, 0
    mov r0, #0x00000000
    mcr p15, 0, r0, c6, c1, 0
    ldr r0, =0x00000308         /* XN=0, AP=011, TEX=001, C=0, B=0 */
    mcr p15, 0, r0, c6, c1, 4
    mov r0, #0x1F               /* 64 KB, Enable */
    mcr p15, 0, r0, c6, c1, 2

    /* Region 2: BTCM 0x00020000, 64 KB, Normal NC, AP=RW, XN=1 */
    mov r0, #2
    mcr p15, 0, r0, c6, c2, 0
    ldr r0, =0x00020000
    mcr p15, 0, r0, c6, c1, 0
    ldr r0, =0x00001308         /* XN=1, AP=011, TEX=001 */
    mcr p15, 0, r0, c6, c1, 4
    mov r0, #0x1F               /* 64 KB, Enable */
    mcr p15, 0, r0, c6, c1, 2

    /* Region 3: PL M_AXI_HPM0_LPD 0x80000000, 128 KB (size=16 -> 0x21), Device (TEX=2,C=0,B=0), AP=RW, XN=1 */
    mov r0, #3
    mcr p15, 0, r0, c6, c2, 0
    ldr r0, =0x80000000
    mcr p15, 0, r0, c6, c1, 0
    ldr r0, =0x00001310         /* XN=1, AP=011, TEX=010 (non-shareable device) */
    mcr p15, 0, r0, c6, c1, 4
    mov r0, #0x21               /* 128 KB, Enable */
    mcr p15, 0, r0, c6, c1, 2

    /* Region 4: RPU GIC PL390 0xF9000000, 64 KB (0x1F), Strongly-Ordered, AP=RW, XN=1 */
    mov r0, #4
    mcr p15, 0, r0, c6, c2, 0
    ldr r0, =0xF9000000
    mcr p15, 0, r0, c6, c1, 0
    ldr r0, =0x00001300         /* XN=1, AP=011, Strongly-Ordered */
    mcr p15, 0, r0, c6, c1, 4
    mov r0, #0x1F               /* 64 KB, Enable */
    mcr p15, 0, r0, c6, c1, 2

    /* Enable MPU (SCTLR.M = 1) */
    dsb
    mrc p15, 0, r0, c1, c0, 0
    orr r0, r0, #(1 << 0)
    mcr p15, 0, r0, c1, c0, 0
    isb

    /* Setup IRQ & SYS stacks in BTCM */
    cps #0x12
    ldr sp, =_irq_stack_top
    cps #0x1F
    ldr sp, =_stack_top

    /* Zero .bss in BTCM */
    ldr r0, =_sbss
    ldr r1, =_ebss
    mov r2, #0
1:
    cmp r0, r1
    bge 2f
    str r2, [r0], #4
    b 1b
2:
    /* Enable PMU cycle counter (PMCR.E=1, PMCR.C=1, PMCNTENSET.C=1) */
    mrc p15, 0, r0, c9, c12, 0
    orr r0, r0, #0x05
    mcr p15, 0, r0, c9, c12, 0
    mov r0, #(1 << 31)
    mcr p15, 0, r0, c9, c12, 1
    isb

    bl main

_halt:
    wfi
    b _halt

_undef_handler:
_svc_handler:
_pabt_handler:
_dabt_handler:
_fiq_handler:
    b _halt

    .global r5f_enable_irq
r5f_enable_irq:
    cpsie i
    bx lr

    .global r5f_disable_irq
r5f_disable_irq:
    cpsid i
    bx lr

    .weak r5f_irq_handler_c
_irq_handler:
    sub lr, lr, #4
    stmfd sp!, {r0-r3, r12, lr}
    vmrs r0, fpscr
    stmfd sp!, {r0}
    vpush {d0-d7}
    bl r5f_irq_handler_c
    vpop {d0-d7}
    ldmfd sp!, {r0}
    vmsr fpscr, r0
    ldmfd sp!, {r0-r3, r12, pc}^

r5f_irq_handler_c:
    bx lr
