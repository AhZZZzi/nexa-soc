# ==============================================================================
#  NEXA-SoC | UAV AI System-on-Chip
# ------------------------------------------------------------------------------
#  File        : start.S
#  Module      : (firmware entry, shared by boot / tests / app)
#  Description : Reset vector at 0x00, PicoRV32 IRQ vector at 0x10. Sets the
#                stack to the top of the 128 KB SRAM and calls main().
#                Interrupts: the vector jumps to irq_entry, which saves the
#                caller-saved registers, calls  void irq_handler(uint32_t pending)
#                (pending = bit mask of the IRQ lines, from q1) and returns with
#                retirq. A weak empty irq_handler is provided, so programs that do
#                not use interrupts need nothing. All IRQs are masked at reset;
#                irq_setmask(m) writes the mask (bit = 1 masks the line) and
#                returns the old mask, e.g. irq_setmask(~(1u << 7)) enables IRQ 7.
#  Version     : 3.0
# ==============================================================================

# ---- PicoRV32 custom instructions (opcode custom0 = 0x0B), same encoding as
#      picorv32/firmware/custom_ops.S. Only the registers used here are named.
    .equ regnum_q0, 0
    .equ regnum_q1, 1
    .equ regnum_a0, 10

    .macro r_type_insn f7, rs2, rs1, f3, rd, opc
    .word (((\f7) << 25) | ((\rs2) << 20) | ((\rs1) << 15) | ((\f3) << 12) | ((\rd) << 7) | ((\opc) << 0))
    .endm

    .macro getq rd, qs
    r_type_insn 0, 0, regnum_\qs, 4, regnum_\rd, 0x0B
    .endm

    .macro maskirq rd, rs
    r_type_insn 3, 0, regnum_\rs, 6, regnum_\rd, 0x0B
    .endm

    .macro retirq
    r_type_insn 2, 0, 0, 0, 0, 0x0B
    .endm

    .section .init
    .globl  _start
_start:
    j       reset_handler
    .org    0x10
irq_vector:
    j       irq_entry
reset_handler:
    li      sp, 0x10020000          # top of 128 KB SRAM
    call    main
1:  j       1b

# ---- interrupt entry: save caller-saved registers, call the C handler, retirq ----
irq_entry:
    addi    sp, sp, -64
    sw      ra,  0(sp)
    sw      t0,  4(sp)
    sw      t1,  8(sp)
    sw      t2, 12(sp)
    sw      a0, 16(sp)
    sw      a1, 20(sp)
    sw      a2, 24(sp)
    sw      a3, 28(sp)
    sw      a4, 32(sp)
    sw      a5, 36(sp)
    sw      a6, 40(sp)
    sw      a7, 44(sp)
    sw      t3, 48(sp)
    sw      t4, 52(sp)
    sw      t5, 56(sp)
    sw      t6, 60(sp)
    getq    a0, q1                  # a0 = mask of the pending IRQ lines
    call    irq_handler
    lw      ra,  0(sp)
    lw      t0,  4(sp)
    lw      t1,  8(sp)
    lw      t2, 12(sp)
    lw      a0, 16(sp)
    lw      a1, 20(sp)
    lw      a2, 24(sp)
    lw      a3, 28(sp)
    lw      a4, 32(sp)
    lw      a5, 36(sp)
    lw      a6, 40(sp)
    lw      a7, 44(sp)
    lw      t3, 48(sp)
    lw      t4, 52(sp)
    lw      t5, 56(sp)
    lw      t6, 60(sp)
    addi    sp, sp, 64
    retirq                          # PC = q0, interrupts enabled again

# ---- helpers (discarded by the linker when a program does not use them) ----
    .section .text
    .weak   irq_handler
irq_handler:
    ret

    .globl  irq_setmask
irq_setmask:                        # a0 = new mask, returns the old mask in a0
    maskirq a0, a0
    ret