/* NEXA-SoC | test_bus.c | bus + DMA smoke test; progress on LEDs, result on HEX.
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

/* returns STATUS at completion (2 = done OK, 6 = done + error), 0xFFFFFFFF = timeout */
static uint32_t dma_copy(uint32_t src, uint32_t dst, uint32_t len)
{
    uint32_t t = 100000u, st;
    DMA_SRC = src; DMA_DST = dst; DMA_LEN = len;
    DMA_CTRL = 1u;                              /* START */
    while (!(DMA_STATUS & 2u) && --t);          /* wait DONE */
    st = DMA_STATUS;
    DMA_STATUS = 6u;                            /* clear DONE + ERR */
    return t ? st : 0xFFFFFFFFu;
}

int main(void)
{
    uint32_t i, t;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    /* 1-4: APB + SYSCTRL through the AXI-APB bridge */
    if (SYS_ID  != 0x4E455841u) fail(1);
    if (SYS_VER != 0x00010000u) fail(2);
    SYS_SCR = 0xA5A5A5A5u; if (SYS_SCR != 0xA5A5A5A5u) fail(3);
    SYS_SCR = 0x5A5A5A5Au; if (SYS_SCR != 0x5A5A5A5Au) fail(4);
    DBG_LED = 0x003u;

    /* 5: SRAM word write/read */
    for (i = 0; i < 16; i++) REG32(SRAM_BASE + 0x1000u + 4u * i) = 0x12340000u + i;
    for (i = 0; i < 16; i++)
        if (REG32(SRAM_BASE + 0x1000u + 4u * i) != 0x12340000u + i) fail(5);
    DBG_LED = 0x007u;

    /* 6-7: byte and halfword strobes */
    t = SRAM_BASE + 0x2000u;
    REG32(t) = 0x11223344u;
    REG8(t + 1) = 0xAA;      if (REG32(t) != 0x1122AA44u) fail(6);
    REG16(t + 2) = 0xBEEF;   if (REG32(t) != 0xBEEFAA44u) fail(7);
    DBG_LED = 0x00Fu;

    /* 8: ROM readable */
    if (REG32(ROM_PROBE) == 0) fail(8);

    /* 10: external APB slot (debug I/O) read-back */
    DBG_HEX = 0x12345678u; if (DBG_HEX != 0x12345678u) fail(10);
    DBG_LED = 0x01Fu;

    /* 11-12: DMA copy 256 bytes SRAM -> SRAM (4 bursts of 16 beats) */
    for (i = 0; i < 64; i++) REG32(SRAM_BASE + 0x4000u + 4u * i) = 0xC0DE0000u + i;
    if (dma_copy(SRAM_BASE + 0x4000u, SRAM_BASE + 0x5000u, 256u) != 2u) fail(11);
    for (i = 0; i < 64; i++)
        if (REG32(SRAM_BASE + 0x5000u + 4u * i) != 0xC0DE0000u + i) fail(12);

    /* 13-14: DMA copy whose source crosses a 4 KB boundary (burst is split) */
    for (i = 0; i < 32; i++) REG32(SRAM_BASE + 0x8FE0u + 4u * i) = 0xBEEF0000u + i;
    if (dma_copy(SRAM_BASE + 0x8FE0u, SRAM_BASE + 0xA040u, 128u) != 2u) fail(13);
    for (i = 0; i < 32; i++)
        if (REG32(SRAM_BASE + 0xA040u + 4u * i) != 0xBEEF0000u + i) fail(14);

    /* 15: bad length (not a multiple of 4) -> DONE + ERR, nothing is copied */
    if (dma_copy(SRAM_BASE + 0x4000u, SRAM_BASE + 0xB000u, 3u) != 6u) fail(15);
    DBG_LED = 0x03Fu;

    /* 6 deliberate error accesses; software cannot see them,
       bus_err_o pulses 4 times (testbench counts, LEDR[7] latches). */
    SYS_ID = 0;                          /* SLVERR: write to RO register     */
    (void)REG32(APB_BASE + 0xF000u);     /* SLVERR: unpopulated APB slot 15  */
    (void)REG32(0x50000000u);            /* DECERR: unmapped AXI address     */
    REG32(ROM_PROBE) = 0;                /* SLVERR: write to Boot ROM        */
    (void)REG32(ROM_BASE + 0x4000u);     /* SLVERR: beyond the 16 KB ROM (used to alias) */
    (void)REG32(SRAM_BASE + SRAM_SIZE);  /* SLVERR: beyond the 128 KB SRAM (used to alias) */

    /* 9: bus still alive after the errors */
    if (SYS_SCR != 0x5A5A5A5Au) fail(9);

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x07Fu;
    for (;;);
}