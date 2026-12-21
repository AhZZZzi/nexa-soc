/* nexa_loopsync register definitions for soc/fw/common/nexa_map.h
 * Base address: LOOPSYNC_BASE = APB_SLOT(18) = 0x40012000u
 */
#ifndef LOOPSYNC_BASE
#define LOOPSYNC_BASE            APB_SLOT(18)
#endif

#define LSYNC_CTRL               REG32(LOOPSYNC_BASE + 0x000u)
#define LSYNC_STATUS             REG32(LOOPSYNC_BASE + 0x004u)
#define LSYNC_IRQ_EN             REG32(LOOPSYNC_BASE + 0x008u)
#define LSYNC_IRQ_MASKED         REG32(LOOPSYNC_BASE + 0x00Cu)
#define LSYNC_PERIOD             REG32(LOOPSYNC_BASE + 0x010u)
#define LSYNC_TMO_CFG            REG32(LOOPSYNC_BASE + 0x014u)
#define LSYNC_HOLDOFF_CFG        REG32(LOOPSYNC_BASE + 0x018u)
#define LSYNC_LOOP_CNT           REG32(LOOPSYNC_BASE + 0x01Cu)
#define LSYNC_LAT_STAT           REG32(LOOPSYNC_BASE + 0x020u)
#define LSYNC_OVR_CNT            REG32(LOOPSYNC_BASE + 0x024u)
#define LSYNC_ID                 REG32(LOOPSYNC_BASE + 0xF00u)
#define LSYNC_CAP                REG32(LOOPSYNC_BASE + 0xF04u)

#define LSYNC_CTRL_EN            (1u << 0)
#define LSYNC_CTRL_MODE_INT      (0u << 1)
#define LSYNC_CTRL_MODE_EXT      (1u << 1)
#define LSYNC_CTRL_MODE_FAILOVER (2u << 1)
#define LSYNC_CTRL_SRC(n)        (((uint32_t)(n) & 0x3u) << 4)
#define LSYNC_CTRL_POL_FALL      (1u << 6)
#define LSYNC_CTRL_LOOPBACK      (1u << 7)
#define LSYNC_CTRL_SW_TRIG       (1u << 8)   /* W1P */
#define LSYNC_CTRL_CLR_STATS     (1u << 9)   /* W1P */

#define LSYNC_ST_EN              (1u << 0)
#define LSYNC_ST_INFLIGHT        (1u << 1)
#define LSYNC_ST_FAILOVER_ACT    (1u << 2)
#define LSYNC_ST_TRIG_EVT        (1u << 8)   /* W1C */
#define LSYNC_ST_DONE_EVT        (1u << 9)   /* W1C */
#define LSYNC_ST_SUB_EVT         (1u << 10)  /* W1C */
#define LSYNC_ST_OVR_ERR         (1u << 11)  /* W1C */
#define LSYNC_ST_TMO_ERR         (1u << 12)  /* W1C */

#define LSYNC_IRQ_TRIG           (1u << 0)
#define LSYNC_IRQ_DONE           (1u << 1)
#define LSYNC_IRQ_SUB            (1u << 2)
#define LSYNC_IRQ_OVR            (1u << 3)
#define LSYNC_IRQ_TMO            (1u << 4)
