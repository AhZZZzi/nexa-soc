/* ---- FAILSAFE (APB slot 19, 0x4001_3000) -- paste into soc/fw/common/nexa_map.h ---- */
#define FAILSAFE_BASE       APB_SLOT(19)
#define FS_CTRL             REG32(FAILSAFE_BASE + 0x000u)  /* [0] MON_EN [1] RC_ARM_EN [2] THR_REQ [3] KILL_DISARM */
#define FS_TICK_DIV         REG32(FAILSAFE_BASE + 0x004u)  /* tick = (DIV+1) clks; RAZ/WI if TICK_EXT */
#define FS_STATUS           REG32(FAILSAFE_BASE + 0x008u)  /* RO */
#define FS_ARM_CMD          REG32(FAILSAFE_BASE + 0x00Cu)  /* WO, key in [31:16] */
#define FS_ARM_FAIL         REG32(FAILSAFE_BASE + 0x010u)  /* W1C */
#define FS_PRE_MASK         REG32(FAILSAFE_BASE + 0x014u)
#define FS_PRE_STAT         REG32(FAILSAFE_BASE + 0x018u)  /* RO */
#define FS_AUTO_DIS         REG32(FAILSAFE_BASE + 0x01Cu)
#define FS_SRC_EN           REG32(FAILSAFE_BASE + 0x020u)
#define FS_SRC_LATCH        REG32(FAILSAFE_BASE + 0x024u)
#define FS_SRC_LIVE         REG32(FAILSAFE_BASE + 0x028u)  /* RO */
#define FS_SRC_STAT         REG32(FAILSAFE_BASE + 0x02Cu)  /* W1C */
#define FS_SRC_ACT0         REG32(FAILSAFE_BASE + 0x030u)  /* 2 bits per source 0..15  */
#define FS_SRC_ACT1         REG32(FAILSAFE_BASE + 0x034u)  /* 2 bits per source 16..30 */
#define FS_FLT_DEB          REG32(FAILSAFE_BASE + 0x038u)
#define FS_IRQ_EN           REG32(FAILSAFE_BASE + 0x03Cu)
#define FS_IRQ_STAT         REG32(FAILSAFE_BASE + 0x040u)  /* W1C */
#define FS_WDT_CTRL         REG32(FAILSAFE_BASE + 0x080u)  /* [0] EN [1] RST_EN [2] WIN_EN [3] HWKICK_EN [4] HALT_EN [5] LOCK */
#define FS_WDT_T1           REG32(FAILSAFE_BASE + 0x084u)
#define FS_WDT_T2           REG32(FAILSAFE_BASE + 0x088u)
#define FS_WDT_WIN          REG32(FAILSAFE_BASE + 0x08Cu)  /* kick accepted while REMAINING <= WIN; RAZ/WI if no window */
#define FS_WDT_KICK         REG32(FAILSAFE_BASE + 0x090u)  /* WO */
#define FS_WDT_CNT          REG32(FAILSAFE_BASE + 0x094u)  /* RO, remaining ticks */
#define FS_WDT_STAT         REG32(FAILSAFE_BASE + 0x098u)
#define FS_RST_CAUSE        REG32(FAILSAFE_BASE + 0x09Cu)  /* W1C, [0] POR [1] WDT */
#define FS_HB_TMO(i)        REG32(FAILSAFE_BASE + 0x100u + ((uint32_t)(i) << 2))
#define FS_CAP              REG32(FAILSAFE_BASE + 0xF00u)
#define FS_CAP2             REG32(FAILSAFE_BASE + 0xF04u)
#define FS_CAP3             REG32(FAILSAFE_BASE + 0xF0Cu)  /* [7:0] HB_W [8] HAS_WIN [9] HAS_AUTODIS [10] TICK_EXT [11] APB_LIGHT [12] HB_SHARED [13] HAS_DIAG [14] FIXED_LATCH [15] HAS_T2 [16] TICK_FIXED */

#define FS_KEY_KICK         0x5AFEC0DEu
#define FS_CMD_DISARM       0xA5A50000u
#define FS_CMD_ARM          0xA5A50001u
#define FS_CMD_KILL         0xA5A50002u
#define FS_CMD_CLEAR        0xA5A50003u

#define FS_ACT_NONE 0u
#define FS_ACT_HOLD 1u
#define FS_ACT_LAND 2u
#define FS_ACT_KILL 3u
#define FS_ACT(src, a)      ((uint32_t)(a) << ((src) * 2))   /* for SRC_ACT0 (src 0..15) */

/* example: 1 ms tick, link loss = HOLD, battery critical = LAND, WDT on, 200 ms / 100 ms */
static inline void failsafe_init(void)
{
    FS_TICK_DIV = 99999u;                       /* 100 MHz -> 1 ms */
    FS_HB_TMO(0) = 500u;                        /* RC frames: 500 ms */
    FS_SRC_ACT0  = FS_ACT(0, FS_ACT_HOLD) | FS_ACT(3, FS_ACT_LAND);
    FS_SRC_EN    = (1u << 0) | (1u << 3);
    FS_WDT_T1    = 200u;
    FS_WDT_T2    = 100u;
    FS_WDT_CTRL  = 0x03u;                       /* EN | RST_EN (add 0x20 to LOCK) */
    FS_CTRL      = 0x0Du;                       /* MON_EN */
}
static inline void failsafe_kick(void) { FS_WDT_KICK = FS_KEY_KICK; }
