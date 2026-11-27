/* ============================================================================
 *  NEXA-SoC | UAV AI System-on-Chip
 * ----------------------------------------------------------------------------
 *  File        : link.ld
 *  Description : Shared linker script. ROM 16 KB @ 0x0, SRAM 128 KB @
 *                0x10000000. Code and read-only data live in ROM, .bss in SRAM.
 *                There is no startup copy of .data (the image is the ROM
 *                itself), so a global or static variable with an initial value
 *                would end up in the read-only ROM and every write to it would
 *                get a bus error. The ASSERT below makes the build fail instead:
 *                declare such variables without an initialiser and set them in
 *                main().
 *  Version     : 2.1
 * ========================================================================== */
ENTRY(_start)

MEMORY {
    ROM (rx) : ORIGIN = 0x00000000, LENGTH = 16K
    RAM (rw) : ORIGIN = 0x10000000, LENGTH = 128K
}

SECTIONS {
    .text : { KEEP(*(.init)) *(.text*) *(.rodata*) *(.srodata*) } > ROM
    .data : { *(.data*) *(.sdata*) } > RAM
    .bss  : { *(.bss*) *(.sbss*) *(COMMON) } > RAM
    /DISCARD/ : { *(.eh_frame) *(.comment) }
}

ASSERT(SIZEOF(.data) == 0,
       "initialised writable globals/statics are not supported (no .data copy): set them in main()")