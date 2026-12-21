/* nexa_flash register definitions for soc/fw/common/nexa_map.h
 * Base address: FLASH_BASE = APB_SLOT(13) = 0x4000D000u
 */
#ifndef FLASH_BASE
#define FLASH_BASE               APB_SLOT(13)
#endif

#define FLASH_CTRL               REG32(FLASH_BASE + 0x000u)
#define FLASH_STATUS             REG32(FLASH_BASE + 0x004u)
#define FLASH_IRQ_EN             REG32(FLASH_BASE + 0x008u)
#define FLASH_IRQ_MASKED         REG32(FLASH_BASE + 0x00Cu)
#define FLASH_CMD_DATA           REG32(FLASH_BASE + 0x010u)
#define FLASH_RX_PEEK            REG32(FLASH_BASE + 0x014u)
#define FLASH_CLK_DIV            REG32(FLASH_BASE + 0x018u)
#define FLASH_FIFO_CTRL          REG32(FLASH_BASE + 0x01Cu)
#define FLASH_FIFO_LVL           REG32(FLASH_BASE + 0x020u)
#define FLASH_ID                 REG32(FLASH_BASE + 0xF00u)
#define FLASH_CAP                REG32(FLASH_BASE + 0xF04u)

/* FLASH_CTRL bits */
#define FLASH_CTRL_EN            (1u << 0)
#define FLASH_CTRL_CPOL          (1u << 1)
#define FLASH_CTRL_CPHA          (1u << 2)
#define FLASH_CTRL_LOOP          (1u << 3)
#define FLASH_CTRL_CS_REL        (1u << 4)   /* W1P */
#define FLASH_CTRL_FLUSH_TX      (1u << 5)   /* W1P */
#define FLASH_CTRL_FLUSH_RX      (1u << 6)   /* W1P */
#define FLASH_CTRL_CS_SEL(n)     (((uint32_t)(n) & 0x3u) << 8)
#define FLASH_CTRL_CS_FLASH      FLASH_CTRL_CS_SEL(0)
#define FLASH_CTRL_CS_SD         FLASH_CTRL_CS_SEL(1)

/* FLASH_STATUS bits */
#define FLASH_ST_BUSY            (1u << 0)
#define FLASH_ST_CS_ACTIVE       (1u << 1)
#define FLASH_ST_TX_EMPTY        (1u << 2)
#define FLASH_ST_TX_FULL         (1u << 3)
#define FLASH_ST_RX_EMPTY        (1u << 4)
#define FLASH_ST_RX_FULL         (1u << 5)
#define FLASH_ST_MISO_LINE       (1u << 6)
#define FLASH_ST_TX_DONE_LVL     (1u << 7)
#define FLASH_ST_DONE            (1u << 8)   /* W1C */
#define FLASH_ST_TX_OVR          (1u << 9)   /* W1C */
#define FLASH_ST_RX_OVR          (1u << 10)  /* W1C */

/* FLASH_IRQ_EN / FLASH_IRQ_MASKED bits */
#define FLASH_IRQ_DONE           (1u << 0)
#define FLASH_IRQ_RX_THR         (1u << 1)
#define FLASH_IRQ_TX_THR         (1u << 2)
#define FLASH_IRQ_TX_OVR         (1u << 3)
#define FLASH_IRQ_RX_OVR         (1u << 4)

/* FLASH_CMD_DATA write flags (TX command entry) */
#define FLASH_CMD_DATA_MSK       0x00FFu
#define FLASH_CMD_RD             (1u << 8)   /* DATA[7:0] = read count - 1 (1..256) */
#define FLASH_CMD_START          (1u << 9)
#define FLASH_CMD_STOP           (1u << 10)
#define FLASH_CMD_CAPTURE        (1u << 11)  /* full-duplex RX capture on write */

/* FLASH_CMD_DATA / FLASH_RX_PEEK read bits */
#define FLASH_RX_DATA_MSK        0x00FFu
#define FLASH_RX_EMPTY_BIT       (1u << 31)
