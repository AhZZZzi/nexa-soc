/* ============================================================================
 * NEXA-SoC | nexa_pwrclk_map_snippet.h
 * Register definitions for nexa_apb_pwrclk (APB slot 23 = 0x4001_7000).
 * Already merged into soc/fw/common/nexa_map.h.
 * ========================================================================== */
#ifndef PWRCLK_BASE
#define PWRCLK_BASE        APB_SLOT(23)
#endif

#define PWR_CTRL           REG32(PWRCLK_BASE + 0x000u)
#define PWR_STATUS         REG32(PWRCLK_BASE + 0x004u)
#define PWR_CLK_EN         REG32(PWRCLK_BASE + 0x008u)
#define PWR_CLK_STAT       REG32(PWRCLK_BASE + 0x00Cu)
#define PWR_PLL_CFG        REG32(PWRCLK_BASE + 0x010u)
#define PWR_PD_CTRL        REG32(PWRCLK_BASE + 0x014u)
#define PWR_PD_DLY         REG32(PWRCLK_BASE + 0x018u)
#define PWR_RST_CTRL       REG32(PWRCLK_BASE + 0x01Cu)
#define PWR_RST_CAUSE      REG32(PWRCLK_BASE + 0x020u)
#define PWR_SUB_RST        REG32(PWRCLK_BASE + 0x024u)
#define PWR_IRQ_EN         REG32(PWRCLK_BASE + 0x028u)
#define PWR_IRQ_STAT       REG32(PWRCLK_BASE + 0x02Cu)
#define PWR_IRQ_MASKED     REG32(PWRCLK_BASE + 0x030u)
#define PWR_ID             REG32(PWRCLK_BASE + 0xF00u)
#define PWR_CAP            REG32(PWRCLK_BASE + 0xF04u)

#define PWR_CTRL_PLL_EN    (1u << 0)
#define PWR_CTRL_BYPASS    (1u << 1)
#define PWR_CTRL_CLK_PLL   (1u << 2)
#define PWR_CTRL_SLEEP     (1u << 3)
#define PWR_CTRL_SCAN      (1u << 4)
#define PWR_CTRL_WDT_RST   (1u << 5)

#define PWR_ST_LOCK_RAW    (1u << 0)
#define PWR_ST_LOCKED      (1u << 1)
#define PWR_ST_ACT_PLL     (1u << 2)
#define PWR_ST_BUSY        (1u << 3)

#define PWR_CLK_NPU        (1u << 0)
#define PWR_CLK_VISION     (1u << 1)
#define PWR_CLK_ISP        (1u << 2)
#define PWR_CLK_CAM0       (1u << 3)
#define PWR_CLK_CAM1       (1u << 4)
#define PWR_CLK_DMA        (1u << 5)
#define PWR_CLK_SDRAM      (1u << 6)
#define PWR_CLK_I2C        (1u << 7)
#define PWR_CLK_ADC        (1u << 8)
#define PWR_CLK_CRC        (1u << 9)
#define PWR_CLK_UART       (1u << 10)
#define PWR_CLK_IMU        (1u << 11)
#define PWR_CLK_FLIGHT     (1u << 12)
#define PWR_CLK_RC         (1u << 13)
#define PWR_CLK_DEBUG      (1u << 14)

#define PWR_PD_NPU         (1u << 0)
#define PWR_PD_VISION      (1u << 1)
#define PWR_PD_CAM0        (1u << 2)
#define PWR_PD_CAM1        (1u << 3)

#define PWR_RST_KEY        0xA55A0001u
#define PWR_CAUSE_POR      (1u << 0)
#define PWR_CAUSE_WDT      (1u << 1)
#define PWR_CAUSE_SW       (1u << 2)
#define PWR_CAUSE_DBG      (1u << 3)
#define PWR_CAUSE_LOL      (1u << 4)
