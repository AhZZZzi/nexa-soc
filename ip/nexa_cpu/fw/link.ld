/* ============================================================================
 *  NEXA-SoC | UAV AI System-on-Chip
 * ----------------------------------------------------------------------------
 *  File        : link.ld
 *  Description : CPU test linker script. ROM 16 KB @ 0x0, SRAM 128 KB @
 *                0x10000000. The test uses no globals (SRAM word 0/1 are the
 *                result/stage mailbox).
 *  Version     : 1.0
 * ========================================================================== */
ENTRY(_start)
MEMORY {
    ROM (rx) : ORIGIN = 0x00000000, LENGTH = 16K
    RAM (rw) : ORIGIN = 0x10000000, LENGTH = 128K
}
SECTIONS {
    .text : { KEEP(*(.init)) *(.text*) *(.rodata*) } > ROM
    .bss  : { *(.bss*) *(COMMON) } > RAM
    /DISCARD/ : { *(.eh_frame) *(.comment) }
}
