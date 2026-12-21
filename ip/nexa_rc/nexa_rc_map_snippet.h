/* ---- RC input, SBUS / PPM (APB slot 14, 0x4000E000) : paste into soc/fw/common/nexa_map.h ----
 * Channel value: SBUS = raw 11 bit (172..1811, centre 992), PPM = interval in us (1000..2000).
 * Registers of a feature that was removed with a parameter read 0 and ignore writes; read
 * RC_CAP / RC_CAP2 / RC_CAP3 to see what exists in this build.
 * With PPM_SHIFT = n the PPM channel is (us >> n); with TH_W < CH_W the arm / throttle thresholds are
 * (threshold >> (CH_W - TH_W)).
 */
#define RC_BASE         APB_SLOT(14)
#define RC_CTRL         REG32(RC_BASE + 0x000u)   /* [0] EN [1] MODE (0 SBUS, 1 PPM) [2] INV (reset 1) [3] CLR (W1) */
#define RC_STATUS       REG32(RC_BASE + 0x004u)   /* RO [0] FRESH [1] FAILSAFE [2] LOST [3] CH17 [4] CH18 [7] ARM [8] THR_LOW; W1C [5] NEW [6] ERRSEEN */
#define RC_FRAMES       REG32(RC_BASE + 0x008u)   /* good frames (saturating) */
#define RC_ERRORS       REG32(RC_BASE + 0x00Cu)   /* bad frames (saturating) */
#define RC_AGE_MS       REG32(RC_BASE + 0x010u)   /* ms since the last good frame */
#define RC_TIMEOUT_MS   REG32(RC_BASE + 0x014u)   /* link-lost timeout, reset 100 */
#define RC_BAUD_DIV     REG32(RC_BASE + 0x018u)   /* clocks per SBUS bit (RW only if CAP2.BAUD_REG) */
#define RC_SYNC_MIN_US  REG32(RC_BASE + 0x01Cu)   /* PPM sync gap threshold, reset 3000 */
#define RC_SW_CTRL      REG32(RC_BASE + 0x020u)   /* [3:0] ARM_CH [4] ARM_INV [11:8] THR_CH [12] THR_INV */
#define RC_ARM_TH       REG32(RC_BASE + 0x024u)   /* arm      = (CH[ARM_CH] >= ARM_TH) ^ ARM_INV */
#define RC_THR_TH       REG32(RC_BASE + 0x028u)   /* thr_low  = (CH[THR_CH] <  THR_TH) ^ THR_INV */
#define RC_CH(c)        REG32(RC_BASE + 0x040u + 4u * (c))
#define RC_CAP          REG32(RC_BASE + 0xF00u)   /* [7:0] NCH [15:8] CH_W [31:16] 0x5243 */
#define RC_CAP2         REG32(RC_BASE + 0xF04u)   /* [7:0] AGE_W [15:8] CNT_W [16] SBUS [17] PPM [18] DIAG [19] SW [20] BAUD_REG [21] MS_EXT [22] APB_LIGHT */
#define RC_VERSION      REG32(RC_BASE + 0xF08u)   /* 0x00010000 */
#define RC_ID           REG32(RC_BASE + 0xF0Cu)   /* [15:0] 0x5243 */
#define RC_CAP3         REG32(RC_BASE + 0xF10u)   /* [6:0] SBUS PPM DIAG SW BAUD_REG MS_EXT APB_LIGHT, [7] RD16, [8] SYNC_REG, [10:9] PPM_SHIFT, [15:11] TH_W */

#define RC_CTRL_EN      0x1u
#define RC_CTRL_PPM     0x2u
#define RC_CTRL_INV     0x4u
#define RC_CTRL_CLR     0x8u
#define RC_ST_FRESH     0x001u
#define RC_ST_FAILSAFE  0x002u
#define RC_ST_LOST      0x004u
#define RC_ST_CH17      0x008u
#define RC_ST_CH18      0x010u
#define RC_ST_NEW       0x020u
#define RC_ST_ERRSEEN   0x040u
#define RC_ST_ARM       0x080u
#define RC_ST_THR_LOW   0x100u

/* Example: SBUS, 100 ms link timeout, arm on channel 4 above 1500, throttle low on channel 2 below 300
 *   RC_TIMEOUT_MS = 100u;
 *   RC_SW_CTRL    = 4u | (2u << 8);
 *   RC_ARM_TH     = 1500u;
 *   RC_THR_TH     = 300u;
 *   RC_CTRL       = RC_CTRL_EN | RC_CTRL_INV | RC_CTRL_CLR;
 *   ... if (RC_STATUS & RC_ST_NEW) { ch0 = RC_CH(0); RC_STATUS = RC_ST_NEW; }
 */
