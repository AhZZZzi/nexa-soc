/* NEXA-SoC | test_timer_plic.c | Timer + PLIC register, interrupt, and
   claim/complete integration test inside nexa_soc_min.
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

int main(void)
{
    uint32_t t, id;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    /* 1-2: capability registers */
    if (TIMER_CAP != 0x544D2004u) fail(1);
    if (PLIC_CAP  != 0x504C3110u) fail(2);
    DBG_LED = 0x003u;

    /* 3-5: Timer channel 0 one-shot + prescaler */
    TIMER_CTRL(0)      = 0u;
    TIMER_STATUS(0)    = TIMER_ST_TC;
    TIMER_PRESCALER(0) = 3u;     /* divide by 4 */
    TIMER_COMPARE(0)   = 5u;
    TIMER_COUNTER(0)   = 0u;
    TIMER_CTRL(0)      = TIMER_CTRL_EN | TIMER_CTRL_IRQ;

    t = 10000u;
    while (!(TIMER_STATUS(0) & TIMER_ST_TC) && --t);
    if (t == 0u) fail(3);
    if ((TIMER_IRQ_AGG & 1u) == 0u) fail(4);
    if (TIMER_COUNTER(0) != 5u) fail(5);
    DBG_LED = 0x007u;

    /* 6-10: PLIC routes Timer ch0 (ID 1) and ch1 (ID 2) by priority */
    TIMER_CTRL(1)      = 0u;
    TIMER_STATUS(1)    = TIMER_ST_TC;
    TIMER_PRESCALER(1) = 0u;
    TIMER_COMPARE(1)   = 4u;
    TIMER_COUNTER(1)   = 0u;
    TIMER_CTRL(1)      = TIMER_CTRL_EN | TIMER_CTRL_IRQ;

    t = 10000u;
    while (!(TIMER_STATUS(1) & TIMER_ST_TC) && --t);
    if (t == 0u) fail(6);

    PLIC_PRIORITY(PLIC_SRC_TIMER0) = 2u;
    PLIC_PRIORITY(PLIC_SRC_TIMER1) = 5u;
    PLIC_THRESHOLD(0) = 0u;
    PLIC_IE0(0)       = (1u << PLIC_SRC_TIMER0) | (1u << PLIC_SRC_TIMER1);

    /* wait briefly for PLIC pending to reflect both timer channels */
    for (t = 0; t < 10u; t++) __asm__ volatile ("nop");

    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_TIMER1) fail(7);
    TIMER_STATUS(1) = TIMER_ST_TC;
    PLIC_COMPLETE(0) = id;

    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_TIMER0) fail(8);
    TIMER_STATUS(0) = TIMER_ST_TC;
    PLIC_COMPLETE(0) = id;

    if (PLIC_CLAIM(0) != 0u) fail(9);
    TIMER_CTRL(0) = 0u;
    TIMER_CTRL(1) = 0u;
    DBG_LED = 0x01Fu;

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x07Fu;
    for (;;);
}
