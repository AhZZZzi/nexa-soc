# ==============================================================================
#  NEXA-SoC | UAV AI System-on-Chip
# ------------------------------------------------------------------------------
#  File        : start.S
#  Module      : (firmware entry, shared by boot / tests / app)
#  Description : Reset vector at 0x00, PicoRV32 IRQ vector at 0x10. Sets the
#                stack to the top of the 128 KB SRAM and calls main().
#  Version     : 2.0
# ==============================================================================
    .section .init
    .globl  _start
_start:
    j       reset_handler
    .org    0x10
irq_vector:
    j       irq_vector              # no IRQ used yet
reset_handler:
    li      sp, 0x10020000          # top of 128 KB SRAM
    call    main
1:  j       1b