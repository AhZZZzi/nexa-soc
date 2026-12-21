/* NEXA-SoC | test_full_soc.c | End-to-end SoC integration test covering every IP:
 * SYSCTRL, Boot ROM, SRAM, DMA, SDRAM, Timer+PLIC, GPIO+BootMode, Cam0/Cam1+ISP,
 * NPU, Vision (Flow+Marker), IMU/Prefilter/PID/Mixer/PWM/RC/Failsafe/Fusion/
 * Position/LoopSync, UART0/1/GPS, CRC32, I2C, SAR ADC, PWRCLK, SPI Flash, DBGIO.
 * (Paired with DBG_CHECK=1 in tb_nexa_soc_min to verify UART->AXI Debug Bridge.) */
#include "nexa_map.h"
#include "nexa_isp.h"

#define DMA_BUF0   (SRAM_BASE + 0x2000u)
#define DMA_BUF1   (SRAM_BASE + 0x2800u)
#define CAM_BUF    (SRAM_BASE + 0x3000u)
#define VIS_PREV   (SRAM_BASE + 0x4000u)
#define VIS_CUR    (SRAM_BASE + 0x5000u)
#define NPU_IN     (SRAM_BASE + 0x6000u)
#define NPU_WGT    (SRAM_BASE + 0x6200u)
#define NPU_BIAS   (SRAM_BASE + 0x6400u)
#define NPU_OUT    (SRAM_BASE + 0x6500u)

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

static uint32_t plic_claim_wait(uint32_t src, uint32_t err_id)
{
    uint32_t t, id;
    for (t = 0; t < 8u; t++) __asm__ volatile ("nop");
    id = PLIC_CLAIM(0);
    if (id != src) fail(err_id);
    return id;
}

static void uart_loop(uint32_t base, uint32_t src, uint8_t ch, uint32_t eid)
{
    uint32_t t, id;
    if ((UART_CAP(base) >> 16) != 0x5541u) fail(eid);
    UART_BAUD(base)   = 1u;
    UART_FRAME(base)  = 3u;
    UART_INT_ST(base) = 0x1FFu;
    UART_INT_EN(base) = 1u;
    UART_CTRL(base)   = UART_CTRL_TX_EN | UART_CTRL_RX_EN;

    PLIC_PRIORITY(src) = 3u;
    PLIC_IE0(0)        = (1u << src);
    UART_DATA(base)    = (uint32_t)ch;

    t = 10000u;
    while ((UART_STATUS(base) & UART_ST_RX_EMPTY) && --t);
    if (t == 0u) fail(eid + 1u);
    id = plic_claim_wait(src, eid + 2u);
    if ((UART_DATA(base) & 0xFFu) != ch) fail(eid + 3u);
    PLIC_COMPLETE(0)  = id;
    UART_INT_EN(base) = 0u;
    PLIC_IE0(0)       = 0u;
}

static uint8_t tex(int32_t x, int32_t y)
{
    uint32_t v = ((uint32_t)(x * 29) ^ (uint32_t)(y * 53)) +
                 (uint32_t)(x * y * 7) + (uint32_t)(x * x * 3);
    return (uint8_t)(v & 0x7Fu);
}

int main(void)
{
    uint32_t i, t, id, x, y;
    int16_t dx, dy;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    /* 1. SYSCTRL, SRAM, Boot ROM, DMA (slot 0 + AXI slaves) */
    if (SYS_ID  != 0x4E455841u) fail(1);
    if (SYS_VER != 0x00010000u) fail(2);
    SYS_SCR = 0xA55A1234u;
    if (SYS_SCR != 0xA55A1234u) fail(3);
    if (REG32(ROM_PROBE) == 0u) fail(4);

    REG32(DMA_BUF0) = 0x11223344u;
    REG8(DMA_BUF0 + 1u) = 0xAAu;
    if (REG32(DMA_BUF0) != 0x1122AA44u) fail(5);

    for (i = 0; i < 16u; i++) REG32(DMA_BUF0 + 4u * i) = 0xBEEF0000u + i;
    DMA_SRC  = DMA_BUF0;
    DMA_DST  = DMA_BUF1;
    DMA_LEN  = 64u;
    DMA_CTRL = DMA_CTRL_START;
    t = 50000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    if (t == 0u || (DMA_STATUS & DMA_ST_ERR)) fail(6);
    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    for (i = 0; i < 16u; i++)
        if (REG32(DMA_BUF1 + 4u * i) != 0xBEEF0000u + i) fail(7);
    DBG_LED = 0x003u;

    /* 2. External SDRAM (0x8000_0000) + DMA burst */
    REG32(SDRAM_BASE + 0x0200u) = 0xDEAD1234u;
    REG8(SDRAM_BASE + 0x0201u)  = 0x56u;
    if (REG32(SDRAM_BASE + 0x0200u) != 0xDEAD5634u) fail(10);
    DMA_SRC  = DMA_BUF0;
    DMA_DST  = SDRAM_BASE + 0x0800u;
    DMA_LEN  = 32u;
    DMA_CTRL = DMA_CTRL_START;
    t = 50000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    if (t == 0u || (DMA_STATUS & DMA_ST_ERR)) fail(11);
    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    for (i = 0; i < 8u; i++)
        if (REG32(SDRAM_BASE + 0x0800u + 4u * i) != 0xBEEF0000u + i) fail(12);
    DBG_LED = 0x007u;

    /* 3. Timer + PLIC (slots 1, 2) */
    if (TIMER_CAP != 0x544D2004u) fail(20);
    if (PLIC_CAP  != 0x504C3110u) fail(21);
    PLIC_THRESHOLD(0) = 0u;
    TIMER_CTRL(0) = 0u; TIMER_STATUS(0) = TIMER_ST_TC; TIMER_PRESCALER(0) = 0u;
    TIMER_COMPARE(0) = 4u; TIMER_COUNTER(0) = 0u;
    TIMER_CTRL(0) = TIMER_CTRL_EN | TIMER_CTRL_IRQ;
    t = 10000u;
    while (!(TIMER_STATUS(0) & TIMER_ST_TC) && --t);
    if (t == 0u) fail(22);
    PLIC_PRIORITY(PLIC_SRC_TIMER0) = 3u;
    PLIC_IE0(0) = (1u << PLIC_SRC_TIMER0);
    id = plic_claim_wait(PLIC_SRC_TIMER0, 23u);
    TIMER_STATUS(0)  = TIMER_ST_TC;
    TIMER_CTRL(0)    = 0u;
    PLIC_COMPLETE(0) = id;
    PLIC_IE0(0)      = 0u;
    DBG_LED = 0x00Fu;

    /* 4. GPIO + Boot Pins (slot 25): CAP, BootMode latch, pad loopback + PLIC IRQ 16 */
    if (GPIO_CAP != 0x47500210u) fail(30);
    t = 1000u;
    while (!(GPIO_BOOT_STAT & 1u) && --t);
    if (t == 0u || GPIO_BOOT_MODE != (SYS_BOOT_MODE & 0x3u)) fail(31);

    GPIO_DIR      = 0x000Fu;
    GPIO_DATA_OUT = 0x0000u;
    GPIO_INT_TYPE = 0x0001u; /* pin 0 edge */
    GPIO_INT_POL  = 0x0001u; /* rising */
    GPIO_INT_STAT = 0xFFFFu;
    GPIO_INT_EN   = 0x0001u;
    PLIC_PRIORITY(PLIC_SRC_GPIO) = 4u;
    PLIC_IE0(0)   = (1u << PLIC_SRC_GPIO);
    GPIO_DATA_SET = 0x0005u; /* triggers rising edge on pin 0 via loopback */
    for (t = 0; t < 8u; t++) __asm__ volatile ("nop");
    if ((GPIO_DATA_IN & 0x000Fu) != 0x0005u) fail(32);
    id = plic_claim_wait(PLIC_SRC_GPIO, 33u);
    GPIO_INT_STAT    = 0xFFFFu;
    GPIO_INT_EN      = 0u;
    PLIC_COMPLETE(0) = id;
    PLIC_IE0(0)      = 0u;
    GPIO_DATA_CLR    = 0x0001u;
    GPIO_DATA_TOG    = 0x0002u;
    for (t = 0; t < 6u; t++) __asm__ volatile ("nop");
    if ((GPIO_DATA_IN & 0x000Fu) != 0x0006u) fail(34);
    DBG_LED = 0x01Fu;

    /* 5. Cam0 (front 16x12) & Cam1 (down 8x6) -> ISP -> DMA -> SRAM */
    if ((CAM_INFO & 0xFFFFu) != 0x0006u || (CAM1_INFO & 0xFFFFu) != 0x0006u) fail(40);
    if (!isp_setup(16u, 12u, 0u, 0u, 16u, 12u, 1u, 1u, 0u)) fail(41);
    DMA_DST = CAM_BUF; DMA_LEN = 192u;
    DMA_CTRL = DMA_CTRL_STREAM | DMA_CTRL_START;
    CAM_CTRL = CAM_CTRL_EN | CAM_CTRL_SRC;
    t = 400000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    if (t == 0u || (DMA_STATUS & DMA_ST_ERR) || DMA_XFER != 192u) fail(42);
    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    if (REG32(CAM_BUF) != 0x03020100u) fail(43);

    if (!isp_setup(8u, 6u, 0u, 0u, 8u, 6u, 1u, 1u, ISP_CTRL_SEL)) fail(44);
    DMA_DST = CAM_BUF; DMA_LEN = 48u;
    DMA_CTRL = DMA_CTRL_STREAM | DMA_CTRL_START;
    CAM1_CTRL = CAM_CTRL_EN | CAM_CTRL_SRC;
    t = 400000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    if (t == 0u || (DMA_STATUS & DMA_ST_ERR) || DMA_XFER != 48u) fail(45);
    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    if (REG32(CAM_BUF) != 0x03020100u) fail(46);
    DBG_LED = 0x03Fu;

    /* 6. NPU: 3x3 INT8 single-layer 3x3x1 -> 1x1x8 sanity check */
    if ((NPU_INFO & 0xFFu) != NPU_LANES) fail(50);
    for (i = 0; i < 12u; i++) ((volatile int8_t *)NPU_IN)[i] = (i < 9u) ? (int8_t)(i + 1) : 0;
    for (i = 0; i < 9u * 8u; i++) ((volatile int8_t *)NPU_WGT)[i] = ((i % 8u) == 0u) ? 2 : 1;
    for (i = 0; i < 8u; i++) ((volatile int32_t *)NPU_BIAS)[i] = (int32_t)(10u * i);
    NPU_IN_ADDR   = NPU_IN;
    NPU_WGT_ADDR  = NPU_WGT;
    NPU_BIAS_ADDR = NPU_BIAS;
    NPU_OUT_ADDR  = NPU_OUT;
    NPU_DIM       = NPU_DIMS(3u, 3u, 1u, 8u);
    NPU_QUANT     = 0u | NPU_QUANT_RELU; /* sum(1..9)=45; lane0: 90+0=90, lane1: 45+10=55 */
    NPU_CTRL      = NPU_CTRL_START;
    t = 200000u;
    while (!(NPU_STATUS & NPU_ST_DONE) && --t);
    if (t == 0u || (NPU_STATUS & NPU_ST_ERR)) fail(51);
    NPU_STATUS = NPU_ST_DONE | NPU_ST_ERR;
    if (((volatile int8_t *)NPU_OUT)[0] != 90 || ((volatile int8_t *)NPU_OUT)[1] != 55) fail(52);
    DBG_LED = 0x07Fu;

    /* 7. Vision Accelerator (Flow + Marker + PLIC IRQ 11) */
    if (VISION_INFO != 0x2F061010u) fail(60);
    for (y = 0; y < 16u; y++) {
        for (x = 0; x < 20u; x++) {
            REG8(VIS_PREV + y * 20u + x) = tex((int32_t)x, (int32_t)y);
            REG8(VIS_CUR  + y * 20u + x) = tex((int32_t)x + 2, (int32_t)y - 2);
        }
    }
    for (y = 11u; y <= 14u; y++)
        for (x = 2u; x <= 5u; x++)
            REG8(VIS_CUR + y * 20u + x) = 250u;

    VISION_PREV_ADDR  = VIS_PREV;
    VISION_CUR_ADDR   = VIS_CUR;
    VISION_FRAME_DIM  = VISION_DIMS(20u, 16u);
    VISION_FLOW_ROI   = VISION_ROI(7u, 5u);
    VISION_FLOW_CFG   = VISION_FCFG(6u, 6u, 3u);
    VISION_MARKER_CFG = VISION_MCFG(240u, 1u, 10u);
    VISION_MARKER_ROI_WH = 0u;
    PLIC_PRIORITY(PLIC_SRC_VISION) = 4u;
    PLIC_IE0(0)       = (1u << PLIC_SRC_VISION);
    VISION_CTRL       = VISION_MODE_BOTH | VISION_CTRL_IRQ | VISION_CTRL_START;
    t = 500000u;
    while (!(VISION_STATUS & VISION_ST_DONE) && --t);
    if (t == 0u || (VISION_STATUS & VISION_ST_ERR)) fail(61);
    dx = (int16_t)(VISION_FLOW_RES & 0xFFFFu);
    dy = (int16_t)(VISION_FLOW_RES >> 16);
    if (dx != 2 || dy != -2 || VISION_MARKER_AREA != 16u) fail(62);
    id = plic_claim_wait(PLIC_SRC_VISION, 63u);
    VISION_STATUS    = VISION_ST_DONE | VISION_ST_ERR;
    PLIC_COMPLETE(0) = id;
    PLIC_IE0(0)      = 0u;
    DBG_LED = 0x0FFu;

    /* 8. Flight Control Pipeline (IMU, Prefilter, PID, Mixer, PWM, RC, Failsafe, Fusion, Position, LoopSync) */
    if (IMU_INFO != 0x00000301u || PF_INFO != 0x00020301u) fail(70);
    if (PID_INFO != 0x00000301u || PWM_INFO != 0x00000401u || MIX_INFO != 0x00000401u) fail(71);
    if (RC_CAP   != 0x52430C08u || FS_CAP  != 0x46530403u) fail(72);
    if (FUS_INFO != 0x00030301u || POS_INFO != 0x00230301u || LSYNC_ID != 0x4C530101u) fail(73);

    PID_CTRL = 1u; MIX_CTRL = 1u; PWM_MODE(0) = 1u;
    FS_CTRL = 0u; FS_PRE_MASK = 0u; FS_IRQ_STAT = 0x3Fu; FS_IRQ_EN = 0x10u;
    PLIC_PRIORITY(PLIC_SRC_FAILSAFE) = 4u;
    PLIC_IE0(0) = (1u << PLIC_SRC_FAILSAFE);
    FS_ARM_CMD = 0xA5A50001u;
    for (t = 0; t < 4u; t++) __asm__ volatile ("nop");
    if ((FS_STATUS & (1u << 3)) == 0u) fail(74);
    id = plic_claim_wait(PLIC_SRC_FAILSAFE, 75u);
    FS_IRQ_STAT = 0x3Fu; FS_IRQ_EN = 0u; PLIC_COMPLETE(0) = id; PLIC_IE0(0) = 0u;
    FS_ARM_CMD = 0xA5A50000u;

    FUS_CFG_FLOW = 0xFF000100u; FUS_CFG_ALT = 0x01004080u;
    FUS_FLOW_IN = 0x00000100u; FUS_ALT_IN = 0x00000100u;
    FUS_CTRL = 0x09u;
    t = 10000u; while ((FUS_STATUS & 1u) && --t);
    if (t == 0u || (int16_t)FUS_VEL(0) < 200) fail(76);
    FUS_CTRL = 0u;

    POS_SP(2) = 1000u; POS_POS_IN(2) = 800u;
    PLIC_PRIORITY(PLIC_SRC_POSITION) = 4u;
    PLIC_IE0(0) = (1u << PLIC_SRC_POSITION);
    POS_CTRL = 0x155u; /* EN=1, MODE=ALT_HOLD(1), FS_OVR=1, STEP=1, IRQ_EN=1 */
    t = 10000u; while ((POS_STATUS & 1u) && --t);
    if (t == 0u || POS_THR_OUT <= 1000u) fail(77);
    id = plic_claim_wait(PLIC_SRC_POSITION, 79u);
    POS_STATUS = 0x06u; PLIC_COMPLETE(0) = id; PLIC_IE0(0) = 0u;
    POS_CTRL = 0u;

    LSYNC_CTRL = LSYNC_CTRL_CLR; LSYNC_STATUS = 0x1F00u;
    LSYNC_CTRL = LSYNC_CTRL_EN | LSYNC_CTRL_EXT | LSYNC_CTRL_LOOP | LSYNC_CTRL_TRIG;
    for (t = 0; t < 8u; t++) __asm__ volatile ("nop");
    if (LSYNC_LOOP_CNT != 1u || (LSYNC_LAT_STAT & 0xFFFFu) != 2u) fail(78);
    LSYNC_CTRL = 0u;
    DBG_LED = 0x1FFu;

    /* 9. Peripherals: UART0/1/GPS, CRC32, I2C, ADC, PWRCLK, SPI Flash */
    uart_loop(UART0_BASE,    PLIC_SRC_UART0,    0x5Au, 80u);
    uart_loop(UART1_BASE,    PLIC_SRC_UART1,    0xA5u, 85u);
    uart_loop(UART_GPS_BASE, PLIC_SRC_UART_GPS, 0x3Cu, 90u);

    if (CRC_ID != 0x43522001u) fail(95);
    CRC_CTRL = 1u;
    CRC_DATA = 0x34333231u; CRC_DATA = 0x38373635u; CRC_DATA8 = (uint8_t)'9';
    t = 10000u; while ((CRC_STATUS & 1u) && --t);
    if (t == 0u || CRC_RESULT != 0xCBF43926u) fail(96);

    if (I2C_ID != 0x49320101u) fail(100);
    I2C_CLK_DIV = 3u; I2C_STATUS = 0x1F00u; I2C_CTRL = I2C_CTRL_EN | I2C_CTRL_ASTOP;
    I2C_CMD_DATA = I2C_CMD_START | (0x76u << 1);
    I2C_CMD_DATA = 0x10u; I2C_CMD_DATA = I2C_CMD_STOP | 0xA5u;
    t = 20000u; while ((I2C_STATUS & I2C_ST_BUSY) && --t);
    if (t == 0u || (I2C_STATUS & I2C_ST_NACK)) fail(101);
    I2C_CMD_DATA = I2C_CMD_START | (0x76u << 1);
    I2C_CMD_DATA = 0x10u;
    I2C_CMD_DATA = I2C_CMD_START | (0x76u << 1) | 1u;
    I2C_CMD_DATA = I2C_CMD_RD | I2C_CMD_STOP | 0u;
    t = 20000u; while ((I2C_STATUS & I2C_ST_BUSY) && --t);
    if (t == 0u || (I2C_CMD_DATA & 0xFFu) != 0xA5u) fail(102);

    if (ADC_ID != 0x41440C04u) fail(105);
    ADC_CLKCFG = 0x00010002u; ADC_CHEN = 1u;
    ADC_TESTCODE = 0x5A5u; ADC_TESTCFG = 1u; ADC_STATUS = 0xFu;
    ADC_CTRL = 0x9u;
    t = 20000u; while (!(ADC_STATUS & 1u) && --t);
    if (t == 0u || (ADC_DATA(0) & 0xFFFu) != 0x5A5u) fail(106);
    ADC_CTRL = 0u;

    if (PWR_ID != 0x50430101u || (PWR_RST_CAUSE & 1u) == 0u) fail(110);
    PWR_PD_DLY = 2u; PWR_IRQ_STAT = 0xFu;
    PWR_PD_CTRL = 0x0001000Eu;
    t = 10000u; while ((PWR_STATUS & 8u) && --t);
    if (t == 0u || ((PWR_STATUS >> 4) & 0xFu) != 0xEu) fail(111);
    PWR_PD_CTRL = 0x0001000Fu;
    t = 10000u; while ((PWR_STATUS & 8u) && --t);
    if (t == 0u || ((PWR_STATUS >> 4) & 0xFu) != 0xFu) fail(112);

    if (FLASH_ID != 0x464C0101u) fail(115);
    FLASH_CLK_DIV = 3u; FLASH_STATUS = 0x700u; FLASH_CTRL = FLASH_CTRL_EN;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_START | 0x9Fu;
    while (FLASH_STATUS & FLASH_ST_TX_F); FLASH_CMD_DATA = FLASH_CMD_STOP | FLASH_CMD_RD | 2u;
    t = 20000u; while (!(FLASH_STATUS & FLASH_ST_TX_DONE) && --t);
    if (t == 0u) fail(116);
    if ((FLASH_CMD_DATA & 0xFFu) != 0xEFu) fail(117);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x40u) fail(118);
    if ((FLASH_CMD_DATA & 0xFFu) != 0x16u) fail(119);

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x3FFu;
    for (;;);
}
