/*==============================================================================
 *  NEXA-SoC | UAV AI System-on-Chip
 *------------------------------------------------------------------------------
 *  File        : nexa_map.h
 *  Module      : (firmware header, shared by boot / tests / app)
 *  Description : One place for the address map, peripheral registers and the
 *                test-result convention. Mirrors ip/nexa_common/rtl/
 *                nexa_addr_map.vh and the register tables of each block.
 *  Version     : 2.0
 *  Notes       : Add the registers of every new peripheral here, so no
 *                firmware file needs its own address definitions.
 *============================================================================*/
#ifndef NEXA_MAP_H
#define NEXA_MAP_H

#include <stdint.h>

/* ---- register access ----------------------------------------------------- */
#define REG32(a)        (*(volatile uint32_t *)(a))
#define REG16(a)        (*(volatile uint16_t *)(a))
#define REG8(a)         (*(volatile uint8_t  *)(a))

/* ---- AXI regions ----------------------------------------------------------- */
#define ROM_BASE        0x00000000u            /* boot ROM, 16 KB            */
#define ROM_PROBE       (ROM_BASE + 0x10u)     /* non-null: GCC may drop accesses to address 0 */
#define SRAM_BASE       0x10000000u            /* on-chip SRAM               */
#define SRAM_SIZE       0x00020000u            /* 128 KB                     */
#define DMA_BASE        0x20000000u
#define CAM_BASE        0x20020000u
#define CAM1_BASE       0x20030000u            /* second camera interface (down) */
#define VISION_BASE     0x20040000u            /* vision accelerator (flow, marker) */
#define NPU_BASE        0x20010000u
#define SDRAM_BASE      0x80000000u            /* external SDR SDRAM (up to 64 MB) */
#define SDRAM_SIZE      0x04000000u
#define APB_BASE        0x40000000u            /* 32 slots x 4 KB            */
#define APB_SLOT(n)     (APB_BASE + ((uint32_t)(n) << 12))

/* ---- APB slots --------------------------------------------------------------- */
#define SYSCTRL_BASE    APB_SLOT(0)
#define TIMER_BASE      APB_SLOT(1)            /* inside nexa_soc_min, 0x40001000 */
#define PLIC_BASE       APB_SLOT(2)            /* inside nexa_soc_min, 0x40002000 */
#define DBG_BASE        APB_SLOT(4)            /* board debug I/O (GPIO slot) */
#define UART0_BASE      APB_SLOT(5)
#define UART1_BASE      APB_SLOT(6)
#define UART_GPS_BASE   APB_SLOT(7)
#define IMU_BASE        APB_SLOT(8)
#define PREFILTER_BASE  APB_SLOT(10)
#define PID_BASE        APB_SLOT(11)
#define PWM_BASE        APB_SLOT(12)
#define FLASH_BASE      APB_SLOT(13)
#define RC_BASE         APB_SLOT(14)
#define MIXER_BASE      APB_SLOT(15)
#define FUSION_BASE     APB_SLOT(16)
#define POSITION_BASE   APB_SLOT(17)
#define LOOPSYNC_BASE   APB_SLOT(18)
#define FAILSAFE_BASE   APB_SLOT(19)
#define CRC_BASE        APB_SLOT(20)
#define I2C_BASE        APB_SLOT(21)
#define ADC_BASE        APB_SLOT(22)
#define PWRCLK_BASE     APB_SLOT(23)
#define ISP_BASE        APB_SLOT(24)           /* inside nexa_soc_min, 0x40018000 */
#define GPIO_BASE       APB_SLOT(25)           /* inside nexa_soc_min, 0x40019000 */

/* ---- SYSCTRL ------------------------------------------------------------------ */
#define SYS_ID          REG32(SYSCTRL_BASE + 0x00u)   /* RO, 0x4E455841 "NEXA" */
#define SYS_VER         REG32(SYSCTRL_BASE + 0x04u)   /* RO                    */
#define SYS_SCR         REG32(SYSCTRL_BASE + 0x08u)   /* RW scratch            */
#define SYS_BOOT_MODE   REG32(SYSCTRL_BASE + 0x0Cu)   /* RO, [1:0] boot pins   */

/* ---- TIMER (multi-channel, stride 0x20 per channel c) ---------------------- */
#define TIMER_CTRL(c)       REG32(TIMER_BASE + ((uint32_t)(c) << 5) + 0x00u)
#define TIMER_STATUS(c)     REG32(TIMER_BASE + ((uint32_t)(c) << 5) + 0x04u)
#define TIMER_PRESCALER(c)  REG32(TIMER_BASE + ((uint32_t)(c) << 5) + 0x08u)
#define TIMER_COMPARE(c)    REG32(TIMER_BASE + ((uint32_t)(c) << 5) + 0x0Cu)
#define TIMER_RELOAD(c)     REG32(TIMER_BASE + ((uint32_t)(c) << 5) + 0x10u)
#define TIMER_COUNTER(c)    REG32(TIMER_BASE + ((uint32_t)(c) << 5) + 0x14u)
#define TIMER_IRQ_AGG       REG32(TIMER_BASE + 0xF00u)
#define TIMER_CAP           REG32(TIMER_BASE + 0xF04u)
#define TIMER_CAP2          REG32(TIMER_BASE + 0xF08u)
#define TIMER_CTRL_EN       0x01u
#define TIMER_CTRL_CONT     0x02u
#define TIMER_CTRL_IRQ      0x04u
#define TIMER_ST_TC         0x01u

/* ---- PLIC (Platform-Level Interrupt Controller) ---------------------------- */
#define PLIC_PRIORITY(s)    REG32(PLIC_BASE + ((uint32_t)(s) << 2))
#define PLIC_IP0            REG32(PLIC_BASE + 0x100u)
#define PLIC_IP1            REG32(PLIC_BASE + 0x104u)
#define PLIC_TRIG0          REG32(PLIC_BASE + 0x180u)
#define PLIC_TRIG1          REG32(PLIC_BASE + 0x184u)
#define PLIC_IE0(t)         REG32(PLIC_BASE + 0x200u + ((uint32_t)(t) << 7))
#define PLIC_IE1(t)         REG32(PLIC_BASE + 0x204u + ((uint32_t)(t) << 7))
#define PLIC_THRESHOLD(t)   REG32(PLIC_BASE + 0x800u + ((uint32_t)(t) << 3))
#define PLIC_CLAIM(t)       REG32(PLIC_BASE + 0x804u + ((uint32_t)(t) << 3))
#define PLIC_COMPLETE(t)    REG32(PLIC_BASE + 0x804u + ((uint32_t)(t) << 3))
#define PLIC_CAP            REG32(PLIC_BASE + 0xFFCu)
/* PLIC source IDs in nexa_soc_min */
#define PLIC_SRC_TIMER0     1u
#define PLIC_SRC_TIMER1     2u
#define PLIC_SRC_TIMER2     3u
#define PLIC_SRC_TIMER3     4u
#define PLIC_SRC_DMA        5u
#define PLIC_SRC_CAM0       6u
#define PLIC_SRC_NPU        7u
#define PLIC_SRC_CAM1       8u
#define PLIC_SRC_ISP        9u
#define PLIC_SRC_BUS_ERR    10u
#define PLIC_SRC_VISION     11u
#define PLIC_SRC_LOOPSYNC   11u                 /* shared with VISION (OR'd) */
#define PLIC_SRC_UART0      12u
#define PLIC_SRC_FLASH      12u                 /* shared with UART0 (OR'd) */
#define PLIC_SRC_UART1      13u
#define PLIC_SRC_PWRCLK     13u                 /* shared with UART1 (OR'd) */
#define PLIC_SRC_UART_GPS   14u
#define PLIC_SRC_I2C        14u                 /* shared with UART_GPS (OR'd) */
#define PLIC_SRC_FAILSAFE   15u
#define PLIC_SRC_FUSION     15u                 /* shared with FAILSAFE (OR'd) */
#define PLIC_SRC_ADC        16u
#define PLIC_SRC_POSITION   16u                 /* shared with ADC (OR'd) */
#define PLIC_SRC_GPIO       16u                 /* shared with ADC/POSITION (OR'd) */

/* ---- board debug I/O (de10) ------------------------------------------------ */
#define DBG_LED         REG32(DBG_BASE + 0x00u)       /* LEDR progress         */
#define DBG_HEX         REG32(DBG_BASE + 0x08u)       /* HEX5..0 = [23:0]      */

/* ---- camera interface ---------------------------------------------------------- */
#define CAM_CTRL        REG32(CAM_BASE + 0x00u)
#define CAM_STATUS      REG32(CAM_BASE + 0x04u)
#define CAM_LAST        REG32(CAM_BASE + 0x08u)
#define CAM_EXP         REG32(CAM_BASE + 0x0Cu)
#define CAM_FCNT        REG32(CAM_BASE + 0x10u)
#define CAM_DATA        REG32(CAM_BASE + 0x14u)
#define CAM_INFO        REG32(CAM_BASE + 0x18u)
#define CAM_CTRL_EN     0x01u
#define CAM_CTRL_CONT   0x02u
#define CAM_CTRL_SRC    0x04u
#define CAM_CTRL_IRQ    0x08u
#define CAM_ST_BUSY     0x01u
#define CAM_ST_DONE     0x02u
#define CAM_ST_OVF      0x04u
#define CAM_ST_SIZE     0x08u
#define CAM_ST_VALID    0x10u
#define CAM_ST_LAST     0x20u

/* ---- camera interface 1 (down): same register layout as camera 0, at CAM1_BASE ---- */
#define CAM1_CTRL       REG32(CAM1_BASE + 0x00u)
#define CAM1_STATUS     REG32(CAM1_BASE + 0x04u)
#define CAM1_LAST       REG32(CAM1_BASE + 0x08u)
#define CAM1_EXP        REG32(CAM1_BASE + 0x0Cu)
#define CAM1_FCNT       REG32(CAM1_BASE + 0x10u)
#define CAM1_DATA       REG32(CAM1_BASE + 0x14u)
#define CAM1_INFO       REG32(CAM1_BASE + 0x18u)

/* ---- ISP (grey, crop, box downscale; between the cameras and the DMA) ----- */
#define ISP_CTRL        REG32(ISP_BASE + 0x00u)       /* [0] EN [1] SEL [2] IRQ_EN [3] OUT_SIGNED [4] FMT */
#define ISP_STATUS      REG32(ISP_BASE + 0x04u)       /* [0] BUSY [1] DONE [2] CFG_ERR [3] SHORT (W1C) [4] CFG_READY */
#define ISP_IN_DIM      REG32(ISP_BASE + 0x08u)       /* [11:0] W_IN  [27:16] H_IN  */
#define ISP_CROP        REG32(ISP_BASE + 0x0Cu)       /* [11:0] X0    [27:16] Y0    */
#define ISP_OUT_DIM     REG32(ISP_BASE + 0x10u)       /* [8:0]  W_OUT [27:16] H_OUT */
#define ISP_SCALE       REG32(ISP_BASE + 0x14u)       /* [4:0]  SX    [12:8]  SY    */
#define ISP_FRAMES      REG32(ISP_BASE + 0x18u)       /* RO: frames completed */
#define ISP_INFO        REG32(ISP_BASE + 0x1Cu)       /* RO: [7:0] version [15:8] LB_AW */
#define ISP_CTRL_EN     0x01u
#define ISP_CTRL_SEL    0x02u                         /* 0 = camera 0 (front), 1 = camera 1 (down) */
#define ISP_CTRL_IRQ    0x04u
#define ISP_CTRL_SIGNED 0x08u                         /* output pixel XOR 0x80 (INT8 for the NPU) */
#define ISP_CTRL_RGB    0x10u                         /* input is RGB565 (default Y8) */
#define ISP_ST_BUSY     0x01u
#define ISP_ST_DONE     0x02u
#define ISP_ST_CFGERR   0x04u
#define ISP_ST_SHORT    0x08u
#define ISP_ST_READY    0x10u

/* ---- NPU (3x3 INT8 convolution layer) ------------------------------------ */
#define NPU_CTRL        REG32(NPU_BASE + 0x00u)       /* [0] START, [1] IRQ_EN */
#define NPU_STATUS      REG32(NPU_BASE + 0x04u)       /* [0] BUSY, [1] DONE, [2] ERR (W1C) */
#define NPU_IN_ADDR     REG32(NPU_BASE + 0x08u)       /* NHWC input, word aligned */
#define NPU_WGT_ADDR    REG32(NPU_BASE + 0x0Cu)       /* weights [group][tap][lane], word aligned */
#define NPU_BIAS_ADDR   REG32(NPU_BASE + 0x10u)       /* INT32 bias [cout], word aligned */
#define NPU_OUT_ADDR    REG32(NPU_BASE + 0x14u)       /* NHWC output, LANES-byte aligned */
#define NPU_DIM         REG32(NPU_BASE + 0x18u)       /* [7:0] W [15:8] H [23:16] CIN [31:24] COUT */
#define NPU_QUANT       REG32(NPU_BASE + 0x1Cu)       /* [4:0] SHIFT, [8] RELU */
#define NPU_INFO        REG32(NPU_BASE + 0x20u)       /* [7:0] LANES [15:8] MAX_GROUPS [23:16] FIFO */
#define NPU_CYCLES      REG32(NPU_BASE + 0x24u)       /* clocks of the last run */
#define NPU_CTRL_START  0x01u
#define NPU_CTRL_IRQ    0x02u
#define NPU_ST_BUSY     0x01u
#define NPU_ST_DONE     0x02u
#define NPU_ST_ERR      0x04u
#define NPU_LANES       8u
#define NPU_DIMS(w,h,cin,cout) ((uint32_t)(w) | ((uint32_t)(h) << 8) | ((uint32_t)(cin) << 16) | ((uint32_t)(cout) << 24))
#define NPU_QUANT_RELU  (1u << 8)
#define NPU_QUANT_POOL  (1u << 9)     /* fused 2x2 max-pool, after ReLU */
#define NPU_QUANT_K1    (1u << 10)    /* 1x1 kernel (with W = H = 1: fully-connected) */

/* ---- Vision accelerator (optical flow + landing marker detector) --------- */
#define VISION_CTRL          REG32(VISION_BASE + 0x00u) /* [0] START, [1] IRQ_EN, [3:2] MODE */
#define VISION_STATUS        REG32(VISION_BASE + 0x04u) /* [0] BUSY [1] DONE [2] ERR [3] FLOW_OK [4] FOUND [5] SUBX [6] SUBY */
#define VISION_PREV_ADDR     REG32(VISION_BASE + 0x08u)
#define VISION_CUR_ADDR      REG32(VISION_BASE + 0x0Cu)
#define VISION_FRAME_DIM     REG32(VISION_BASE + 0x10u) /* [11:0] W [27:16] H */
#define VISION_FLOW_ROI      REG32(VISION_BASE + 0x14u) /* [11:0] ROI_X [27:16] ROI_Y */
#define VISION_FLOW_CFG      REG32(VISION_BASE + 0x18u) /* [5:0] PW [13:8] PH [19:16] SR */
#define VISION_MARKER_CFG    REG32(VISION_BASE + 0x1Cu) /* [7:0] THRESH [8] POL [9] BAND_EN [31:16] MIN_AREA */
#define VISION_FLOW_RES      REG32(VISION_BASE + 0x20u) /* [15:0] DX (s16) [31:16] DY (s16) */
#define VISION_FLOW_SAD      REG32(VISION_BASE + 0x24u)
#define VISION_MARKER_CENT   REG32(VISION_BASE + 0x28u) /* [11:0] CX [27:16] CY */
#define VISION_MARKER_AREA   REG32(VISION_BASE + 0x2Cu)
#define VISION_MARKER_BBOX_X REG32(VISION_BASE + 0x30u) /* [11:0] XMIN [27:16] XMAX */
#define VISION_MARKER_BBOX_Y REG32(VISION_BASE + 0x34u) /* [11:0] YMIN [27:16] YMAX */
#define VISION_INFO          REG32(VISION_BASE + 0x38u) /* [7:0] MAX_PW [15:8] MAX_PH [23:16] MAX_SR [27:24] CAPS [31:28] VER */
#define VISION_CYCLES        REG32(VISION_BASE + 0x3Cu)
#define VISION_FLOW_SUB      REG32(VISION_BASE + 0x40u) /* [15:0] DX_Q8_4 (s16) [31:16] DY_Q8_4 (s16) */
#define VISION_MARKER_ROI_XY REG32(VISION_BASE + 0x44u) /* [11:0] ROI_X [27:16] ROI_Y */
#define VISION_MARKER_ROI_WH REG32(VISION_BASE + 0x48u) /* [11:0] ROI_W [27:16] ROI_H (0=full) */
#define VISION_MARKER_CFG2   REG32(VISION_BASE + 0x4Cu) /* [7:0] THRESH2 (upper bound if BAND_EN=1) */
#define VISION_MARKER_STAT   REG32(VISION_BASE + 0x50u) /* [7:0] MIN_PIX [15:8] MAX_PIX */
#define VISION_CTRL_START    0x01u
#define VISION_CTRL_IRQ      0x02u
#define VISION_MODE_FLOW     (0u << 2)
#define VISION_MODE_MARKER   (1u << 2)
#define VISION_MODE_BOTH     (2u << 2)
#define VISION_ST_BUSY       0x01u
#define VISION_ST_DONE       0x02u
#define VISION_ST_ERR        0x04u
#define VISION_ST_FLOW_OK    0x08u
#define VISION_ST_MRK_FOUND  0x10u
#define VISION_ST_SUBX_OK    0x20u
#define VISION_ST_SUBY_OK    0x40u
#define VISION_DIMS(w,h)     (((uint32_t)(h) << 16) | (uint32_t)(w))
#define VISION_ROI(x,y)      (((uint32_t)(y) << 16) | (uint32_t)(x))
#define VISION_FCFG(pw,ph,sr) (((uint32_t)(sr) << 16) | ((uint32_t)(ph) << 8) | (uint32_t)(pw))
#define VISION_MCFG(thr,pol,mina) (((uint32_t)(mina) << 16) | ((uint32_t)(pol) << 8) | (uint32_t)(thr))
#define VISION_MCFG_BAND(thr,mina) (((uint32_t)(mina) << 16) | (1u << 9) | (uint32_t)(thr))

/* ---- DMA (memory to memory, or camera stream to memory) ------------------ */
#define DMA_CTRL        REG32(DMA_BASE + 0x00u)
#define DMA_STATUS      REG32(DMA_BASE + 0x04u)       /* [0] BUSY, [1] DONE, [2] ERR (W1C) */
#define DMA_SRC         REG32(DMA_BASE + 0x08u)       /* ignored in stream mode */
#define DMA_DST         REG32(DMA_BASE + 0x0Cu)
#define DMA_LEN         REG32(DMA_BASE + 0x10u)       /* bytes, multiple of 4  */
#define DMA_XFER        REG32(DMA_BASE + 0x18u)       /* RO: bytes written by the last transfer */
#define DMA_CTRL_START  0x01u
#define DMA_CTRL_IRQ    0x02u
#define DMA_CTRL_STREAM 0x04u                         /* source = camera stream */
#define DMA_ST_BUSY     0x01u
#define DMA_ST_DONE     0x02u
#define DMA_ST_ERR      0x04u

/* ---- UART0 / UART1 / UART-GPS (APB slots 5..7) --------------------------- */
#define UART_DATA(b)    REG32((b) + 0x00u)
#define UART_STATUS(b)  REG32((b) + 0x04u)
#define UART_CTRL(b)    REG32((b) + 0x08u)
#define UART_FRAME(b)   REG32((b) + 0x0Cu)
#define UART_BAUD(b)    REG32((b) + 0x10u)
#define UART_INT_EN(b)  REG32((b) + 0x14u)
#define UART_INT_ST(b)  REG32((b) + 0x18u)
#define UART_CAP(b)     REG32((b) + 0x30u)
#define UART_VER(b)     REG32((b) + 0x34u)
#define UART_TXDATA     UART_DATA(UART0_BASE)
#define UART_RXDATA     UART_DATA(UART0_BASE)
#define UART_ST         UART_STATUS(UART0_BASE)
#define UART_ST_TX_FULL  (1u << 0)
#define UART_ST_RX_EMPTY (1u << 3)
#define UART_CTRL_TX_EN  (1u << 0)
#define UART_CTRL_RX_EN  (1u << 1)
#define UART_CTRL_RTS_EN (1u << 4)

/* ---- IMU (slot 8), Prefilter (10), PID (11), PWM (12), Mixer (15) -------- */
#define IMU_CTRL        REG32(IMU_BASE + 0x00u)
#define IMU_STATUS      REG32(IMU_BASE + 0x04u)
#define IMU_INFO        REG32(IMU_BASE + 0x34u)
#define PF_CTRL         REG32(PREFILTER_BASE + 0x00u)
#define PF_INFO         REG32(PREFILTER_BASE + 0x10u)
#define PID_CTRL        REG32(PID_BASE + 0x00u)
#define PID_SP(a)       REG32(PID_BASE + 0x10u + 4u * (a))
#define PID_AX(a, off)  REG32(PID_BASE + 0x20u + 0x20u * (a) + (off))
#define PID_INFO        REG32(PID_BASE + 0x120u)
#define PWM_CTRL        REG32(PWM_BASE + 0x00u)
#define PWM_STATUS      REG32(PWM_BASE + 0x04u)
#define PWM_INFO        REG32(PWM_BASE + 0x30u)
#define PWM_MODE(c)     REG32(PWM_BASE + 0x40u + 4u * (c))
#define PWM_CMD(c)      REG32(PWM_BASE + 0x80u + 4u * (c))
#define MIX_CTRL        REG32(MIXER_BASE + 0x00u)
#define MIX_STATUS      REG32(MIXER_BASE + 0x04u)
#define MIX_INFO        REG32(MIXER_BASE + 0x1Cu)

/* ---- Fusion (slot 16) & Position (slot 17) ------------------------------- */
#define FUS_CTRL        REG32(FUSION_BASE + 0x000u)
#define FUS_STATUS      REG32(FUSION_BASE + 0x004u)
#define FUS_SAMPLES     REG32(FUSION_BASE + 0x008u)
#define FUS_INFO        REG32(FUSION_BASE + 0x010u)
#define FUS_CFG_DT      REG32(FUSION_BASE + 0x014u)
#define FUS_CFG_FLOW    REG32(FUSION_BASE + 0x018u)
#define FUS_CFG_ALT     REG32(FUSION_BASE + 0x01Cu)
#define FUS_FLOW_IN     REG32(FUSION_BASE + 0x020u)
#define FUS_ALT_IN      REG32(FUSION_BASE + 0x024u)
#define FUS_GYRO_IN(a)  REG32(FUSION_BASE + 0x030u + 4u * (a))
#define FUS_ACC_IN(a)   REG32(FUSION_BASE + 0x040u + 4u * (a))
#define FUS_GBIAS(a)    REG32(FUSION_BASE + 0x050u + 4u * (a))
#define FUS_VEL(a)      REG32(FUSION_BASE + 0x100u + 4u * (a))
#define FUS_POS(a)      REG32(FUSION_BASE + 0x110u + 4u * (a))
#define FUS_ATT(k)      REG32(FUSION_BASE + 0x120u + 4u * (k))

#define POS_CTRL        REG32(POSITION_BASE + 0x000u)
#define POS_STATUS      REG32(POSITION_BASE + 0x004u)
#define POS_SAMPLES     REG32(POSITION_BASE + 0x008u)
#define POS_INFO        REG32(POSITION_BASE + 0x010u)
#define POS_CFG_LIM     REG32(POSITION_BASE + 0x014u)
#define POS_CFG_THR     REG32(POSITION_BASE + 0x018u)
#define POS_CFG_LAND    REG32(POSITION_BASE + 0x01Cu)
#define POS_SP(a)       REG32(POSITION_BASE + 0x040u + 4u * (a))
#define POS_POS_IN(a)   REG32(POSITION_BASE + 0x050u + 4u * (a))
#define POS_VEL_IN(a)   REG32(POSITION_BASE + 0x060u + 4u * (a))
#define POS_ATT_IN(k)   REG32(POSITION_BASE + 0x070u + 4u * (k))
#define POS_RC_CH(j)    REG32(POSITION_BASE + 0x080u + 4u * (j))
#define POS_RATE_SP(a)  REG32(POSITION_BASE + 0x100u + 4u * (a))
#define POS_THR_OUT     REG32(POSITION_BASE + 0x110u)

/* ---- RC (slot 14) & Failsafe (slot 19) ----------------------------------- */
#define RC_CTRL         REG32(RC_BASE + 0x000u)
#define RC_STATUS       REG32(RC_BASE + 0x004u)
#define RC_CAP          REG32(RC_BASE + 0xF00u)
#define RC_ID           REG32(RC_BASE + 0xF0Cu)
#define FS_CTRL         REG32(FAILSAFE_BASE + 0x000u)
#define FS_STATUS       REG32(FAILSAFE_BASE + 0x008u)
#define FS_ARM_CMD      REG32(FAILSAFE_BASE + 0x00Cu)
#define FS_PRE_MASK     REG32(FAILSAFE_BASE + 0x014u)
#define FS_IRQ_EN       REG32(FAILSAFE_BASE + 0x03Cu)
#define FS_IRQ_STAT     REG32(FAILSAFE_BASE + 0x040u)
#define FS_CAP          REG32(FAILSAFE_BASE + 0xF00u)

/* ---- CRC (slot 20), I2C (slot 21) & ADC (slot 22) ------------------------ */
#define CRC_CFG         REG32(CRC_BASE + 0x000u)
#define CRC_DATA        REG32(CRC_BASE + 0x010u)
#define CRC_DATA8       (*(volatile uint8_t *)(CRC_BASE + 0x010u))
#define CRC_RESULT      REG32(CRC_BASE + 0x014u)
#define CRC_CTRL        REG32(CRC_BASE + 0x018u)
#define CRC_STATUS      REG32(CRC_BASE + 0x01Cu)
#define CRC_ID          REG32(CRC_BASE + 0xF00u)

#define I2C_CTRL        REG32(I2C_BASE + 0x000u)
#define I2C_STATUS      REG32(I2C_BASE + 0x004u)
#define I2C_IRQ_EN      REG32(I2C_BASE + 0x008u)
#define I2C_IRQ_MASKED  REG32(I2C_BASE + 0x00Cu)
#define I2C_CMD_DATA    REG32(I2C_BASE + 0x010u)
#define I2C_RX_PEEK     REG32(I2C_BASE + 0x014u)
#define I2C_CLK_DIV     REG32(I2C_BASE + 0x018u)
#define I2C_TMO_CFG     REG32(I2C_BASE + 0x01Cu)
#define I2C_FIFO_CTRL   REG32(I2C_BASE + 0x020u)
#define I2C_FIFO_LVL    REG32(I2C_BASE + 0x024u)
#define I2C_ID          REG32(I2C_BASE + 0xF00u)
#define I2C_CAP         REG32(I2C_BASE + 0xF04u)
#define I2C_CTRL_EN     (1u << 0)
#define I2C_CTRL_ASTOP  (1u << 1)
#define I2C_CTRL_LOOP   (1u << 2)
#define I2C_CTRL_BUSREC (1u << 3)
#define I2C_ST_BUSY     (1u << 0)
#define I2C_ST_DONE     (1u << 8)
#define I2C_ST_NACK     (1u << 9)
#define I2C_CMD_RD      (1u << 8)
#define I2C_CMD_START   (1u << 9)
#define I2C_CMD_STOP    (1u << 10)
#define I2C_CMD_NACK    (1u << 11)
#define ADC_CTRL        REG32(ADC_BASE + 0x000u)
#define ADC_STATUS      REG32(ADC_BASE + 0x004u)
#define ADC_IRQ_EN      REG32(ADC_BASE + 0x008u)
#define ADC_CLKCFG      REG32(ADC_BASE + 0x00Cu)
#define ADC_CHEN        REG32(ADC_BASE + 0x010u)
#define ADC_DATA(n)     REG32(ADC_BASE + 0x020u + 4u * (n))
#define ADC_TESTCFG     REG32(ADC_BASE + 0x058u)
#define ADC_TESTCODE    REG32(ADC_BASE + 0x05Cu)
#define ADC_ID          REG32(ADC_BASE + 0xF00u)

#define PWR_CTRL        REG32(PWRCLK_BASE + 0x000u)
#define PWR_STATUS      REG32(PWRCLK_BASE + 0x004u)
#define PWR_CLK_EN      REG32(PWRCLK_BASE + 0x008u)
#define PWR_CLK_STAT    REG32(PWRCLK_BASE + 0x00Cu)
#define PWR_PLL_CFG     REG32(PWRCLK_BASE + 0x010u)
#define PWR_PD_CTRL     REG32(PWRCLK_BASE + 0x014u)
#define PWR_PD_DLY      REG32(PWRCLK_BASE + 0x018u)
#define PWR_RST_CTRL    REG32(PWRCLK_BASE + 0x01Cu)
#define PWR_RST_CAUSE   REG32(PWRCLK_BASE + 0x020u)
#define PWR_SUB_RST     REG32(PWRCLK_BASE + 0x024u)
#define PWR_IRQ_EN      REG32(PWRCLK_BASE + 0x028u)
#define PWR_IRQ_STAT    REG32(PWRCLK_BASE + 0x02Cu)
#define PWR_ID          REG32(PWRCLK_BASE + 0xF00u)
#define PWR_CAP         REG32(PWRCLK_BASE + 0xF04u)

/* ---- SPI Flash / SD Controller (slot 13, 0x4000_D000) -------------------- */
#define FLASH_CTRL      REG32(FLASH_BASE + 0x000u)
#define FLASH_STATUS    REG32(FLASH_BASE + 0x004u)
#define FLASH_IRQ_EN    REG32(FLASH_BASE + 0x008u)
#define FLASH_IRQ_MASK  REG32(FLASH_BASE + 0x00Cu)
#define FLASH_CMD_DATA  REG32(FLASH_BASE + 0x010u)
#define FLASH_RX_PEEK   REG32(FLASH_BASE + 0x014u)
#define FLASH_CLK_DIV   REG32(FLASH_BASE + 0x018u)
#define FLASH_FIFO_CTRL REG32(FLASH_BASE + 0x01Cu)
#define FLASH_FIFO_LVL  REG32(FLASH_BASE + 0x020u)
#define FLASH_ID        REG32(FLASH_BASE + 0xF00u)
#define FLASH_CAP       REG32(FLASH_BASE + 0xF04u)
#define FLASH_CTRL_EN   (1u << 0)
#define FLASH_CTRL_LOOP (1u << 3)
#define FLASH_CTRL_CS_REL   (1u << 4)
#define FLASH_CTRL_FLUSH_TX (1u << 5)
#define FLASH_CTRL_FLUSH_RX (1u << 6)
#define FLASH_ST_BUSY   (1u << 0)
#define FLASH_ST_TX_E   (1u << 2)
#define FLASH_ST_TX_F   (1u << 3)
#define FLASH_ST_RX_E   (1u << 4)
#define FLASH_ST_TX_DONE (1u << 7)
#define FLASH_ST_DONE   (1u << 8)
#define FLASH_CMD_RD    (1u << 8)
#define FLASH_CMD_START (1u << 9)
#define FLASH_CMD_STOP  (1u << 10)

/* ---- Loop Sync / DRDY Trigger (slot 18, 0x4001_2000) --------------------- */
#define LSYNC_CTRL      REG32(LOOPSYNC_BASE + 0x000u)
#define LSYNC_STATUS    REG32(LOOPSYNC_BASE + 0x004u)
#define LSYNC_IRQ_EN    REG32(LOOPSYNC_BASE + 0x008u)
#define LSYNC_IRQ_MASK  REG32(LOOPSYNC_BASE + 0x00Cu)
#define LSYNC_PERIOD    REG32(LOOPSYNC_BASE + 0x010u)
#define LSYNC_TMO_CFG   REG32(LOOPSYNC_BASE + 0x014u)
#define LSYNC_HOLDOFF   REG32(LOOPSYNC_BASE + 0x018u)
#define LSYNC_LOOP_CNT  REG32(LOOPSYNC_BASE + 0x01Cu)
#define LSYNC_LAT_STAT  REG32(LOOPSYNC_BASE + 0x020u)
#define LSYNC_OVR_CNT   REG32(LOOPSYNC_BASE + 0x024u)
#define LSYNC_ID        REG32(LOOPSYNC_BASE + 0xF00u)
#define LSYNC_CAP       REG32(LOOPSYNC_BASE + 0xF04u)
#define LSYNC_CTRL_EN   (1u << 0)
#define LSYNC_CTRL_EXT  (1u << 1)
#define LSYNC_CTRL_LOOP (1u << 7)
#define LSYNC_CTRL_TRIG (1u << 8)
#define LSYNC_CTRL_CLR  (1u << 9)
#define LSYNC_ST_SUB    (1u << 10)

/* ---- Programmable GPIO & Boot Pins (slot 25, 0x4001_9000) ----------------- */
#define GPIO_DATA_IN    REG32(GPIO_BASE + 0x000u)
#define GPIO_DATA_OUT   REG32(GPIO_BASE + 0x004u)
#define GPIO_DATA_SET   REG32(GPIO_BASE + 0x008u)
#define GPIO_DATA_CLR   REG32(GPIO_BASE + 0x00Cu)
#define GPIO_DATA_TOG   REG32(GPIO_BASE + 0x010u)
#define GPIO_DIR        REG32(GPIO_BASE + 0x014u)
#define GPIO_INT_EN     REG32(GPIO_BASE + 0x020u)
#define GPIO_INT_TYPE   REG32(GPIO_BASE + 0x024u)
#define GPIO_INT_POL    REG32(GPIO_BASE + 0x028u)
#define GPIO_INT_STAT   REG32(GPIO_BASE + 0x030u)
#define GPIO_INT_MASKED REG32(GPIO_BASE + 0x034u)
#define GPIO_BOOT_MODE  REG32(GPIO_BASE + 0x040u)
#define GPIO_BOOT_RAW   REG32(GPIO_BASE + 0x044u)
#define GPIO_BOOT_STAT  REG32(GPIO_BASE + 0x048u)
#define GPIO_CAP        REG32(GPIO_BASE + 0x04Cu)

/* ---- test result convention ------------------------------------------------ */
/* SRAM word 0 is reserved for the result; the testbench watches it.           */
#define RESULT          REG32(SRAM_BASE)
#define PASS_CODE       0x600D600Du            /* FAIL = 0xDEAD0000 | test id   */

/* ---- boot image format (boot.c) ------------------------------------------- */
/* [magic][len_bytes][payload ...][checksum], little-endian words,
   checksum = 32-bit sum of the payload words                                  */
#define BOOT_MAGIC      0x4E455841u            /* "NEXA" */
#define APP_BASE        (SRAM_BASE + 0x100u)   /* application load address    */
#define APP_MAX_BYTES   (SRAM_SIZE - 0x100u - 0x1000u)  /* keep 4 KB stack  */

#endif /* NEXA_MAP_H */