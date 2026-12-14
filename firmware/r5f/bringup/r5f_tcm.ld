/* SPDX-License-Identifier: MIT */
/*
 * Cortex-R5F_0 M0 Bring-Up Linker Script — 100% TCM Resident (ATCM + BTCM)
 *
 * Zynq UltraScale+ R5F_0 Split-Mode Memory Map (from R5F perspective):
 *   ATCM: 0x00000000 - 0x0000FFFF (64 KB)  [A53 physical: 0xFFE00000]
 *   BTCM: 0x00020000 - 0x0002FFFF (64 KB)  [A53 physical: 0xFFE20000]
 *
 * The top 4 KB of BTCM (0x0002F000 / A53 0xFFE2F000) is reserved as a
 * deterministic bring-up status mailbox readable directly from Linux.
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
    _sidata = LOADADDR(.data);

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
        . += 4K;
        _stack_top = .;
        . += 2K;
        _irq_stack_top = .;
    } > BTCM :btcm

    .bringup_mbox 0x0002F000 (NOLOAD) : {
        KEEP(*(.bringup_mbox))
    } > MBOX :NONE

    .resource_table : {
        KEEP(*(.resource_table))
    } > BTCM :btcm

    /DISCARD/ : {
        *(.comment)
        *(.ARM.exidx*)
        *(.ARM.extab*)
    }
}
