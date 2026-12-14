/* SPDX-License-Identifier: MIT */
/*
 * Minimal Cortex-R5F_0 bare-metal startup vector table in ATCM (0x00000000).
 * Enables VFPv3-D16 FPU, initializes BTCM .data/.bss, sets stacks, calls main().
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
    /* Disable IRQ & FIQ, enter SYS mode */
    cpsid if

    /* Clear SCTLR.V (hivecs=0 so vectors are at 0x00000000 ATCM), enable branch prediction */
    mrc p15, 0, r0, c1, c0, 0
    bic r0, r0, #(1 << 13)      /* V = 0 (low vectors in ATCM) */
    orr r0, r0, #(1 << 11)      /* Z = 1 (branch prediction) */
    mcr p15, 0, r0, c1, c0, 0
    isb

    /* Enable VFPv3-D16 FPU (CP10 & CP11 full access in CPACR) */
    mrc p15, 0, r0, c1, c0, 2
    orr r0, r0, #(0xF << 20)
    mcr p15, 0, r0, c1, c0, 2
    isb
    mov r0, #(1 << 30)          /* FPEXC.EN = 1 */
    vmsr fpexc, r0

    /* Set IRQ mode stack */
    cps #0x12                   /* IRQ mode */
    ldr sp, =_irq_stack_top

    /* Set SYS mode stack */
    cps #0x1F                   /* SYS mode */
    ldr sp, =_stack_top

    /* Copy .data from ATCM LMA to BTCM VMA */
    ldr r0, =_sdata
    ldr r1, =_edata
    ldr r2, =_sidata
1:
    cmp r0, r1
    bge 2f
    ldr r3, [r2], #4
    str r3, [r0], #4
    b 1b
2:
    /* Zero .bss in BTCM */
    ldr r0, =_sbss
    ldr r1, =_ebss
    mov r2, #0
3:
    cmp r0, r1
    bge 4f
    str r2, [r0], #4
    b 3b
4:
    /* Enable PMU cycle counter (PMCR.E=1, PMCR.C=1, PMCNTENSET.C=1) */
    mrc p15, 0, r0, c9, c12, 0
    orr r0, r0, #0x05           /* E | C (enable + reset CCNT) */
    mcr p15, 0, r0, c9, c12, 0
    mov r0, #(1 << 31)
    mcr p15, 0, r0, c9, c12, 1  /* PMCNTENSET: enable CCNT */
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

    .weak r5f_irq_dispatch
_irq_handler:
    sub lr, lr, #4
    stmfd sp!, {r0-r3, r12, lr}
    bl r5f_irq_dispatch
    ldmfd sp!, {r0-r3, r12, pc}^

r5f_irq_dispatch:
    bx lr
