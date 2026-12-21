/* NEXA-SoC | test_periph.c | Integration test for all flight-control and
   board peripherals wired inside nexa_soc_min: IMU, Prefilter, PID, Mixer,
   PWM, RC, Failsafe, UART0/1/GPS (TX->RX loopback), CRC, ADC, and PLIC IRQs. */
#include "nexa_map.h"

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

static void uart_loop_test(uint32_t base, uint32_t plic_src, uint8_t ch, uint32_t fail_base)
{
    uint32_t t, id;

    if ((UART_CAP(base) >> 16) != 0x5541u) fail(fail_base);
    if (UART_VER(base) != 0x01010000u)    fail(fail_base + 1u);

    /* Fast baud: DIV=1 -> total=16 clocks/bit (6.25 Mbaud @ 100 MHz), TX|RX|RTS */
    UART_BAUD(base)   = 1u;
    UART_FRAME(base)  = 3u;
    UART_INT_ST(base) = 0x1FFu;
    UART_INT_EN(base) = 0x1u;                   /* RX_THR = 1 */
    UART_CTRL(base)   = UART_CTRL_TX_EN | UART_CTRL_RX_EN;

    PLIC_PRIORITY(plic_src) = 3u;
    PLIC_IE0(0)             = (1u << plic_src);

    UART_DATA(base) = (uint32_t)ch;

    t = 10000u;
    while ((UART_STATUS(base) & UART_ST_RX_EMPTY) && --t);
    if (t == 0u) fail(fail_base + 2u);

    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    id = PLIC_CLAIM(0);
    if (id != plic_src) fail(fail_base + 3u);
    if ((UART_DATA(base) & 0xFFu) != (uint8_t)ch) fail(fail_base + 4u);
    PLIC_COMPLETE(0)  = id;
    UART_INT_EN(base) = 0u;
    PLIC_IE0(0)       = 0u;
}

int main(void)
{
    uint32_t t, id;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    /* 1. Flight-loop IP capability + register RW check */
    if (IMU_INFO != 0x00000301u) fail(1);
    if (PF_INFO  != 0x00020301u) fail(2);
    if (PID_INFO != 0x00000301u) fail(3);
    if (PWM_INFO != 0x00000401u) fail(4);
    if (MIX_INFO != 0x00000401u) fail(5);
    if (RC_CAP   != 0x52430C08u) fail(6);
    if (RC_ID    != 0x00005243u) fail(7);

    PID_SP(0) = 0x00000123u;
    if (PID_SP(0) != 0x00000123u) fail(8);
    PID_CTRL = 1u;
    MIX_CTRL = 1u;
    PWM_MODE(0) = 1u;
    if (PWM_MODE(0) != 1u) fail(9);
    DBG_LED = 0x003u;

    /* 2. Failsafe CAP, arm/disarm, and PLIC IRQ (ID 15) */
    if (FS_CAP != 0x46530403u) fail(10);
    PLIC_THRESHOLD(0) = 0u;
    PLIC_PRIORITY(PLIC_SRC_FAILSAFE) = 4u;
    PLIC_IE0(0) = (1u << PLIC_SRC_FAILSAFE);

    FS_CTRL     = 0u;                           /* clear reset THR_REQ=1 for testbench arm */
    FS_PRE_MASK = 0u;
    FS_IRQ_STAT = 0x3Fu;
    FS_IRQ_EN   = 0x10u;                        /* ARM_CHG */
    FS_ARM_CMD  = 0xA5A50001u;                  /* ARM */
    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    if ((FS_STATUS & (1u << 3)) == 0u) fail(11); /* MOTOR_EN == 1 */

    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_FAILSAFE) fail(12);
    FS_IRQ_STAT      = 0x10u;
    PLIC_COMPLETE(0) = id;

    FS_ARM_CMD = 0xA5A50000u;                   /* DISARM */
    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    if ((FS_STATUS & (1u << 3)) != 0u) fail(13);
    FS_IRQ_EN   = 0u;
    FS_IRQ_STAT = 0x3Fu;
    PLIC_IE0(0) = 0u;
    DBG_LED = 0x007u;

    /* 3. CRC-32 ("123456789" -> 0xCBF43926) */
    if (CRC_ID != 0x43522001u) fail(20);
    CRC_CTRL  = 1u;                             /* INIT */
    CRC_DATA  = 0x34333231u;                    /* "1234" */
    CRC_DATA  = 0x38373635u;                    /* "5678" */
    CRC_DATA8 = (uint8_t)'9';                   /* "9"    */
    t = 10000u;
    while ((CRC_STATUS & 1u) && --t);
    if (t == 0u) fail(21);
    if (CRC_RESULT != 0xCBF43926u) fail(22);
    DBG_LED = 0x00Fu;

    /* 4. SAR ADC digital self-test + PLIC IRQ (ID 16) */
    if (ADC_ID != 0x41440C04u) fail(30);
    PLIC_PRIORITY(PLIC_SRC_ADC) = 4u;
    PLIC_IE0(0) = (1u << PLIC_SRC_ADC);

    ADC_CLKCFG   = 0x00010002u;                 /* DIV=2, SMP=0, STARTUP=1 */
    ADC_CHEN     = 0x00000001u;
    ADC_TESTCODE = 0x000005A5u;
    ADC_TESTCFG  = 1u;
    ADC_STATUS   = 0xFu;
    ADC_IRQ_EN   = 1u;                          /* EOS IRQ */
    ADC_CTRL     = 0x9u;                        /* EN | START */

    t = 20000u;
    while (!(ADC_STATUS & 1u) && --t);
    if (t == 0u) fail(31);
    if ((ADC_DATA(0) & 0xFFFu) != 0x5A5u) fail(32);

    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_ADC) fail(33);
    ADC_STATUS       = 1u;
    PLIC_COMPLETE(0) = id;
    ADC_IRQ_EN       = 0u;
    ADC_CTRL         = 0u;
    PLIC_IE0(0)      = 0u;
    DBG_LED = 0x01Fu;

    /* 5. UART0, UART1, UART-GPS loopback + PLIC IRQ (IDs 12, 13, 14) */
    uart_loop_test(UART0_BASE,    PLIC_SRC_UART0,    (uint8_t)0x5Au, 40u);
    uart_loop_test(UART1_BASE,    PLIC_SRC_UART1,    (uint8_t)0xA5u, 50u);
    uart_loop_test(UART_GPS_BASE, PLIC_SRC_UART_GPS, (uint8_t)0x3Cu, 60u);
    DBG_LED = 0x03Fu;

    /* 6. Fusion (slot 16) + Position (slot 17) SW step & PLIC IRQs */
    if (FUS_INFO != 0x00030301u) fail(70);
    if (POS_INFO != 0x00230301u) fail(71);

    FUS_CFG_FLOW = 0xFF000100u;                 /* K_FLOW=1.0, K_GYRO=0, ALPHA_FLOW=255 */
    FUS_CFG_ALT  = 0x01004080u;                 /* H_MIN=256, ALPHA_VZ=64, ALPHA_Z=128 */
    FUS_FLOW_IN  = 0x00000100u;                 /* dx = +256 */
    FUS_ALT_IN   = 0x00000100u;                 /* alt = 256 */
    PLIC_PRIORITY(PLIC_SRC_FUSION) = 4u;
    PLIC_IE0(0) = (1u << PLIC_SRC_FUSION);
    FUS_CTRL = 0x29u;                           /* EN=1, HW_TRIG=0, STEP=1, IRQ_EN=1 */
    t = 10000u;
    while ((FUS_STATUS & 1u) && --t);
    if (t == 0u) fail(72);
    if ((int16_t)FUS_VEL(0) < 200) fail(73);
    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_FUSION) fail(74);
    FUS_STATUS       = 0x12u;                   /* clear DONE/OVR */
    PLIC_COMPLETE(0) = id;
    FUS_CTRL         = 0u;
    PLIC_IE0(0)      = 0u;

    POS_SP(2)     = 1000u;                      /* Z setpoint = 1000 */
    POS_POS_IN(2) = 800u;                       /* Z = 800 -> climb thrust > HOVER */
    PLIC_PRIORITY(PLIC_SRC_POSITION) = 4u;
    PLIC_IE0(0) = (1u << PLIC_SRC_POSITION);
    POS_CTRL = 0x155u;                          /* EN=1, HW_TRIG=0, MODE=ALT_HOLD(1), FS_OVR=1, STEP=1, IRQ_EN=1 */
    t = 10000u;
    while ((POS_STATUS & 1u) && --t);
    if (t == 0u) fail(75);
    if (POS_THR_OUT <= 1000u) fail(76);
    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_POSITION) fail(77);
    POS_STATUS       = 0x06u;
    PLIC_COMPLETE(0) = id;
    POS_CTRL         = 0u;
    PLIC_IE0(0)      = 0u;
    DBG_LED = 0x07Fu;

    /* 7. External SDRAM (0x8000_0000): 32b + byte strobe + DMA SRAM<->SDRAM burst */
    REG32(SDRAM_BASE + 0x0100u) = 0xDEAD1234u;
    REG8(SDRAM_BASE + 0x0101u)  = 0x56u;
    if (REG32(SDRAM_BASE + 0x0100u) != 0xDEAD5634u) fail(80);
    for (t = 0; t < 8u; t++) REG32(SRAM_BASE + 0x2000u + 4u * t) = 0xABC00000u + t;
    DMA_SRC = SRAM_BASE + 0x2000u;
    DMA_DST = SDRAM_BASE + 0x0800u;
    DMA_LEN = 32u;
    DMA_CTRL = 1u;
    t = 20000u;
    while (!(DMA_STATUS & 2u) && --t);
    if (t == 0u || (DMA_STATUS & 4u)) fail(81);
    DMA_STATUS = 6u;
    for (t = 0; t < 8u; t++)
        if (REG32(SDRAM_BASE + 0x0800u + 4u * t) != (0xABC00000u + t)) fail(82);

    /* 8. Peripheral I2C (slot 21, 0x4001_5000): ID/CAP, burst W/R to 0x76 + PLIC IRQ 14 */
    if (I2C_ID != 0x49320101u) fail(90);
    if ((I2C_CAP & 0xFFu) != 3u) fail(91);

    I2C_CLK_DIV = 3u;                           /* fast sim clock (16 clks/bit) */
    I2C_STATUS  = 0x1F00u;
    I2C_CTRL    = I2C_CTRL_EN | I2C_CTRL_ASTOP;

    /* Write 2 bytes (0x5A, 0xA5) to reg 0x20..0x21 of I2C slave 0x76 */
    I2C_CMD_DATA = I2C_CMD_START | (0x76u << 1);
    I2C_CMD_DATA = 0x20u;
    I2C_CMD_DATA = 0x5Au;
    I2C_CMD_DATA = I2C_CMD_STOP | 0xA5u;
    t = 20000u;
    while ((I2C_STATUS & I2C_ST_BUSY) && --t);
    if (t == 0u || (I2C_STATUS & I2C_ST_NACK)) fail(92);
    I2C_STATUS = I2C_ST_DONE;

    /* Repeated-START single-command 2-byte burst read at 0x20..0x21 via PLIC IRQ */
    PLIC_PRIORITY(PLIC_SRC_I2C) = 4u;
    PLIC_IE0(0) = (1u << PLIC_SRC_I2C);
    I2C_IRQ_EN  = 1u;                           /* DONE IRQ */

    I2C_CMD_DATA = I2C_CMD_START | (0x76u << 1);
    I2C_CMD_DATA = 0x20u;
    I2C_CMD_DATA = I2C_CMD_START | (0x76u << 1) | 1u;
    I2C_CMD_DATA = I2C_CMD_RD | I2C_CMD_STOP | 1u; /* 2 bytes from 1 command */
    t = 20000u;
    while ((I2C_STATUS & I2C_ST_BUSY) && --t);
    if (t == 0u || (I2C_STATUS & I2C_ST_NACK)) fail(93);

    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_I2C) fail(94);
    I2C_STATUS       = I2C_ST_DONE;
    PLIC_COMPLETE(0) = id;
    I2C_IRQ_EN       = 0u;
    PLIC_IE0(0)      = 0u;

    if ((I2C_CMD_DATA & 0xFFu) != 0x5Au) fail(95);
    if ((I2C_CMD_DATA & 0xFFu) != 0xA5u) fail(96);

    /* NACK test on non-existent address 0x33 */
    I2C_CMD_DATA = I2C_CMD_START | (0x33u << 1);
    t = 20000u;
    while ((I2C_STATUS & I2C_ST_BUSY) && --t);
    if (t == 0u || !(I2C_STATUS & I2C_ST_NACK)) fail(97);
    I2C_STATUS = 0x1F00u;

    /* 9. Power/Clock/Reset (slot 23, 0x4001_7000): ID/CAP, CLK_EN, PD seq + PLIC IRQ 13 */
    if (PWR_ID != 0x50430101u) fail(100);
    if ((PWR_CAP & 0xFFFFu) != 0x0410u) fail(101);
    if ((PWR_RST_CAUSE & 1u) == 0u) fail(102);  /* POR cause bit */

    PWR_CLK_EN = 0xFFFEu;                       /* gate NPU clk enable bit */
    if (PWR_CLK_STAT != 0xFFFEu) fail(103);
    PWR_CLK_EN = 0xFFFFu;

    PWR_PD_DLY   = 2u;
    PWR_IRQ_STAT = 0xFu;
    PWR_IRQ_EN   = 4u;                          /* PWR_DONE IRQ */
    PLIC_PRIORITY(PLIC_SRC_PWRCLK) = 4u;
    PLIC_IE0(0)  = (1u << PLIC_SRC_PWRCLK);

    /* Power down domain 0 (NPU) with retention, then restore */
    PWR_PD_CTRL = 0x0001000Eu;
    t = 10000u;
    while ((PWR_STATUS & 8u) && --t);
    if (t == 0u || ((PWR_STATUS >> 4) & 0xFu) != 0xEu) fail(104);

    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_PWRCLK) fail(105);
    PWR_IRQ_STAT     = 4u;
    PLIC_COMPLETE(0) = id;

    PWR_PD_CTRL = 0x0001000Fu;
    t = 10000u;
    while ((PWR_STATUS & 8u) && --t);
    if (t == 0u || ((PWR_STATUS >> 4) & 0xFu) != 0xFu) fail(106);

    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_PWRCLK) fail(107);
    PWR_IRQ_STAT     = 0xFu;
    PWR_IRQ_EN       = 0u;
    PLIC_COMPLETE(0) = id;
    PLIC_IE0(0)      = 0u;

    /* 10. SPI Flash controller (slot 13, 0x4000_D000): ID/CAP, RDID, seed read, PP+READ + PLIC IRQ 12 */
    if (FLASH_ID != 0x464C0101u) fail(110);
    if ((FLASH_CAP & 0x1FFFu) != 0x1202u) fail(111); /* FIFO_AW=2, NUM_CS=2, HAS_LOOP=1 */

    FLASH_CLK_DIV = 3u;
    FLASH_STATUS  = 0x700u;                     /* clear sticky */
    FLASH_IRQ_EN  = 1u;                         /* DONE IRQ */
    FLASH_CTRL    = FLASH_CTRL_EN;
    PLIC_PRIORITY(PLIC_SRC_FLASH) = 4u;
    PLIC_IE0(0)   = (1u << PLIC_SRC_FLASH);

    /* Read JEDEC ID (0x9F -> EF 40 16) */
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_START | 0x9Fu;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_STOP  | FLASH_CMD_RD | 2u;
    t = 20000u;
    while (!(FLASH_STATUS & FLASH_ST_TX_DONE) && --t);
    if (t == 0u) fail(112);

    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_FLASH) fail(113);
    FLASH_STATUS     = FLASH_ST_DONE;
    PLIC_COMPLETE(0) = id;
    FLASH_IRQ_EN     = 0u;
    PLIC_IE0(0)      = 0u;

    if ((FLASH_CMD_DATA & 0xFFu) != 0xEFu) fail(114);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x40u) fail(115);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x16u) fail(116);

    /* Read pre-seeded signature 'N','E','X','A' at 0x000000 */
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_START | 0x03u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x00u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x00u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x00u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_STOP | FLASH_CMD_RD | 3u;
    t = 20000u;
    while (!(FLASH_STATUS & FLASH_ST_TX_DONE) && --t);
    if (t == 0u) fail(117);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x4Eu) fail(118);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x45u) fail(119);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x58u) fail(120);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x41u) fail(121);

    /* WREN (0x06) + Page Program (0x02 @ 0x000100: A5 5A) + Read back verify */
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_START | FLASH_CMD_STOP | 0x06u;
    t = 20000u;
    while (!(FLASH_STATUS & FLASH_ST_TX_DONE) && --t);
    if (t == 0u) fail(122);

    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_START | 0x02u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x00u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x01u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x00u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0xA5u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_STOP | 0x5Au;
    t = 20000u;
    while (!(FLASH_STATUS & FLASH_ST_TX_DONE) && --t);
    if (t == 0u) fail(123);

    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_START | 0x03u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x00u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x01u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = 0x00u;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_STOP | FLASH_CMD_RD | 1u;
    t = 20000u;
    while (!(FLASH_STATUS & FLASH_ST_TX_DONE) && --t);
    if (t == 0u) fail(124);
    if ((FLASH_CMD_DATA & 0xFFu) != 0xA5u) fail(125);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x5Au) fail(126);

    /* 11. Loop Sync / DRDY Trigger (slot 18, 0x4001_2000): ID/CAP, SW_TRIG loopback, INT timer + PLIC IRQ 11 */
    if (LSYNC_ID != 0x4C530101u) fail(130);
    if ((LSYNC_CAP & 0x07FFFFFFu) != 0x07101402u) fail(131); /* NUM_SRC=2, CNT_W=20, LAT_W=16, flags=111 */

    LSYNC_CTRL   = LSYNC_CTRL_CLR;
    LSYNC_STATUS = 0x1F00u;
    LSYNC_CTRL   = LSYNC_CTRL_EN | LSYNC_CTRL_EXT | LSYNC_CTRL_LOOP | LSYNC_CTRL_TRIG;
    for (t = 0; t < 8u; t++) __asm__ volatile ("nop");
    if (LSYNC_LOOP_CNT != 1u) fail(132);
    if ((LSYNC_LAT_STAT & 0xFFFFu) != 2u) fail(133);

    LSYNC_CTRL    = LSYNC_CTRL_CLR;
    LSYNC_STATUS  = 0x1F00u;
    LSYNC_PERIOD  = 7u;                         /* 8 clks per loop trigger */
    LSYNC_HOLDOFF = (2u << 16);                 /* SUB_DIV=2 -> 3:1 sub-trigger */
    LSYNC_IRQ_EN  = 4u;                         /* SUB_EVT IRQ */
    PLIC_PRIORITY(PLIC_SRC_LOOPSYNC) = 4u;
    PLIC_IE0(0)   = (1u << PLIC_SRC_LOOPSYNC);
    LSYNC_CTRL    = LSYNC_CTRL_EN | LSYNC_CTRL_LOOP;

    t = 1000u;
    while (!(LSYNC_STATUS & LSYNC_ST_SUB) && --t);
    if (t == 0u) fail(134);
    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    id = PLIC_CLAIM(0);
    if (id != PLIC_SRC_LOOPSYNC) fail(135);
    LSYNC_STATUS     = 0x1F00u;
    LSYNC_IRQ_EN     = 0u;
    LSYNC_CTRL       = 0u;
    PLIC_COMPLETE(0) = id;
    PLIC_IE0(0)      = 0u;

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x0FFu;
    for (;;);
}
