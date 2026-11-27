# ==============================================================================
#  NEXA-SoC | UAV AI System-on-Chip
# ------------------------------------------------------------------------------
#  File        : start.S
#  Module      : (CPU testbench firmware entry)
#  Description : Reset vector at 0x00, PicoRV32 IRQ vector at 0x10. Sets the
#                stack to the top of 128 KB SRAM and calls main().
#  Version     : 1.0
# ==============================================================================
    .section .init
    .globl  _start
_start:
    j       reset_handler
    .org    0x10
irq_vector:
    j       irq_vector              # IRQ is not used by this test
reset_handler:
    li      sp, 0x10020000          # top of 128 KB SRAM
    call    main
1:  j       1b
