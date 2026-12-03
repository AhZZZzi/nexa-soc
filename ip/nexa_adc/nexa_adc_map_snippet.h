/* ---- ADC (APB slot 22, 0x40016000) : paste into soc/fw/common/nexa_map.h ---- */
#define ADC_BASE        APB_SLOT(22)
#define ADC_CTRL        REG32(ADC_BASE + 0x000u)   /* [0] EN [1] CONT [2] EXT_TRIG_EN [3] START(W) [4] FIFO_EN */
#define ADC_STATUS      REG32(ADC_BASE + 0x004u)   /* W1C [0] EOS [1] OVR [2] WD_LO [3] WD_HI; RO [8] BUSY [9] FIFO_EMPTY [10] READY */
#define ADC_IRQ_EN      REG32(ADC_BASE + 0x008u)   /* [0] EOS [1] OVR [2] WD_LO [3] WD_HI [4] FIFO_NE */
#define ADC_CLKCFG      REG32(ADC_BASE + 0x00Cu)   /* [7:0] DIV [11:8] SMP [23:16] STARTUP */
#define ADC_CHEN        REG32(ADC_BASE + 0x010u)   /* channel enable mask */
#define ADC_WDCTRL      REG32(ADC_BASE + 0x014u)   /* [0] EN [10:8] CH */
#define ADC_WD_LO       REG32(ADC_BASE + 0x018u)
#define ADC_WD_HI       REG32(ADC_BASE + 0x01Cu)
#define ADC_DATA(n)     REG32(ADC_BASE + 0x020u + 4u * (n))   /* [15:0] data, [31] NEW (clear on read) */
#define ADC_FIFO        REG32(ADC_BASE + 0x040u)   /* [15:0] data [18:16] ch [31] EMPTY; read pops */
#define ADC_FSTAT       REG32(ADC_BASE + 0x044u)   /* entries in FIFO */
#define ADC_TRIGCFG     REG32(ADC_BASE + 0x050u)   /* [2:0] SRC  [5:4] EDGE (bit0 rising, bit1 falling); reset 0x10 */
#define ADC_OVSCFG      REG32(ADC_BASE + 0x054u)   /* [2:0] log2 of conversions averaged per channel (clamped to OVS_MAX) */
#define ADC_TESTCFG     REG32(ADC_BASE + 0x058u)   /* [0] TEST_EN: comparator replaced by (TESTCODE >= DAC) */
#define ADC_TESTCODE    REG32(ADC_BASE + 0x05Cu)
#define ADC_ID          REG32(ADC_BASE + 0xF00u)   /* 0x4144 | RES<<8 | NUM_CH */
#define ADC_CAP         REG32(ADC_BASE + 0xF04u)   /* [7:0] FIFO_AW [8] CMP_SYNC [9] HAS_FIFO [10] HAS_TEST [11] RES_PIPE [14:12] OVS_MAX [19:16] NUM_TRIG */

#define ADC_CTRL_EN         0x01u
#define ADC_CTRL_CONT       0x02u
#define ADC_CTRL_EXT        0x04u
#define ADC_CTRL_START      0x08u
#define ADC_CTRL_FIFO       0x10u
#define ADC_ST_EOS          0x01u
#define ADC_ST_OVR          0x02u
#define ADC_ST_WD_LO        0x04u
#define ADC_ST_WD_HI        0x08u
#define ADC_ST_BUSY         0x100u
#define ADC_ST_EMPTY        0x200u
#define ADC_ST_READY        0x400u
#define ADC_DATA_NEW        0x80000000u
#define ADC_FIFO_EMPTY      0x80000000u
#define ADC_TRIG_RISE       0x10u
#define ADC_TRIG_FALL       0x20u
#define ADC_TRIG_BOTH       0x30u

/* example: one sweep, polling
 *   ADC_CHEN = 0x3; ADC_CTRL = ADC_CTRL_EN | ADC_CTRL_START;
 *   while (!(ADC_STATUS & ADC_ST_EOS)) ;
 *   ADC_STATUS = ADC_ST_EOS;
 *   v0 = ADC_DATA(0) & 0xFFFF;
 */
