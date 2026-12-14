/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Production Cortex-R5F_0 TCM Linker Script (ARC-03)
 *
 * 100% resident in zero-wait-state Tightly Coupled Memory (split mode):
 *   ATCM: 0x00000000 .. 0x0000FFFF (64 KB)  [A53 phys: 0xFFE00000]
 *   BTCM: 0x00020000 .. 0x0002EFFF (60 KB)  [A53 phys: 0xFFE20000]
 *   MBOX: 0x0002F000 .. 0x0002FFFF ( 4 KB)  [A53 phys: 0xFFE2F000, status/diag]
 */

ENTRY(_boot)

MEMORY
{
    ATCM (rx)  : ORIGIN = 0x00000000, LENGTH = 64K
    BTCM (rwx) : ORIGIN = 0x00020000, LENGTH = 60K
    MBOX (rw)  : ORIGIN = 0x0002F000, LENGTH = 4K
}

PHDRS
{
    atcm PT_LOAD FLAGS(5); /* R | X */
    btcm PT_LOAD FLAGS(6); /* R | W */
}

SECTIONS
{
    .vectors 0x00000000 : {
        KEEP(*(.vectors))
    } > ATCM :atcm

    .text : {
        *(.boot)
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(8);
    } > ATCM :atcm

    .data : {
        . = ALIGN(8);
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(8);
        _edata = .;
    } > BTCM :btcm

    .bss (NOLOAD) : {
        . = ALIGN(8);
        _sbss = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(8);
        _ebss = .;
    } > BTCM :btcm

    .stack (NOLOAD) : {
        . = ALIGN(16);
        _stack_bottom = .;
        . += 8K;
        _stack_top = .;
        . += 4K;
        _irq_stack_top = .;
    } > BTCM :btcm

    .ode_r5f_mbox 0x0002F000 (NOLOAD) : {
        KEEP(*(.ode_r5f_mbox))
    } > MBOX :NONE

    /DISCARD/ : {
        *(.comment)
        *(.ARM.exidx*)
        *(.ARM.extab*)
    }
}
