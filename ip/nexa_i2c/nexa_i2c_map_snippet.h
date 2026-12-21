/* ============================================================================
 * NEXA-SoC | nexa_i2c_map_snippet.h
 * Register definitions for nexa_apb_i2c (APB slot 21 = 0x4001_5000).
 * Already merged into soc/fw/common/nexa_map.h.
 * ========================================================================== */
#ifndef I2C_BASE
#define I2C_BASE         APB_SLOT(21)
#endif

#define I2C_CTRL         REG32(I2C_BASE + 0x000u)
#define I2C_STATUS       REG32(I2C_BASE + 0x004u)
#define I2C_IRQ_EN       REG32(I2C_BASE + 0x008u)
#define I2C_IRQ_MASKED   REG32(I2C_BASE + 0x00Cu)
#define I2C_CMD_DATA     REG32(I2C_BASE + 0x010u)
#define I2C_RX_PEEK      REG32(I2C_BASE + 0x014u)
#define I2C_CLK_DIV      REG32(I2C_BASE + 0x018u)
#define I2C_TMO_CFG      REG32(I2C_BASE + 0x01Cu)
#define I2C_FIFO_CTRL    REG32(I2C_BASE + 0x020u)
#define I2C_FIFO_LVL     REG32(I2C_BASE + 0x024u)
#define I2C_ID           REG32(I2C_BASE + 0xF00u)
#define I2C_CAP          REG32(I2C_BASE + 0xF04u)

#define I2C_CTRL_EN      (1u << 0)
#define I2C_CTRL_ASTOP   (1u << 1)
#define I2C_CTRL_LOOP    (1u << 2)
#define I2C_CTRL_BUSREC  (1u << 3)
#define I2C_CTRL_FLUSHTX (1u << 4)
#define I2C_CTRL_FLUSHRX (1u << 5)

#define I2C_ST_BUSY      (1u << 0)
#define I2C_ST_ACTIVE    (1u << 1)
#define I2C_ST_TX_EMPTY  (1u << 2)
#define I2C_ST_TX_FULL   (1u << 3)
#define I2C_ST_RX_EMPTY  (1u << 4)
#define I2C_ST_RX_FULL   (1u << 5)
#define I2C_ST_SCL_LINE  (1u << 6)
#define I2C_ST_SDA_LINE  (1u << 7)
#define I2C_ST_DONE      (1u << 8)
#define I2C_ST_NACK_ERR  (1u << 9)
#define I2C_ST_TMO_ERR   (1u << 10)
#define I2C_ST_TX_OVR    (1u << 11)
#define I2C_ST_RX_OVR    (1u << 12)
#define I2C_ST_TX_DONE   (1u << 13)

#define I2C_IRQ_DONE     (1u << 0)
#define I2C_IRQ_NACK     (1u << 1)
#define I2C_IRQ_TMO      (1u << 2)
#define I2C_IRQ_RX_THR   (1u << 3)
#define I2C_IRQ_TX_THR   (1u << 4)
#define I2C_IRQ_TX_OVR   (1u << 5)
#define I2C_IRQ_RX_OVR   (1u << 6)

#define I2C_CMD_RD       (1u << 8)
#define I2C_CMD_START    (1u << 9)
#define I2C_CMD_STOP     (1u << 10)
#define I2C_CMD_NACK     (1u << 11)
#define I2C_TX_WR(b, fl)     (((uint32_t)(b) & 0xFFu) | (uint32_t)(fl))
#define I2C_TX_RD(cnt_m1,fl) (I2C_CMD_RD | ((uint32_t)(cnt_m1) & 0xFFu) | (uint32_t)(fl))
