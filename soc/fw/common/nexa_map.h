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
#define NPU_BASE        0x20010000u
#define APB_BASE        0x40000000u            /* 32 slots x 4 KB            */
#define APB_SLOT(n)     (APB_BASE + ((uint32_t)(n) << 12))

/* ---- APB slots --------------------------------------------------------------- */
#define SYSCTRL_BASE    APB_SLOT(0)
#define DBG_BASE        APB_SLOT(4)            /* board debug I/O (GPIO slot) */
#define UART0_BASE      APB_SLOT(5)
#define FLASH_BASE      APB_SLOT(13)

/* ---- SYSCTRL ------------------------------------------------------------------ */
#define SYS_ID          REG32(SYSCTRL_BASE + 0x00u)   /* RO, 0x4E455841 "NEXA" */
#define SYS_VER         REG32(SYSCTRL_BASE + 0x04u)   /* RO                    */
#define SYS_SCR         REG32(SYSCTRL_BASE + 0x08u)   /* RW scratch            */
#define SYS_BOOT_MODE   REG32(SYSCTRL_BASE + 0x0Cu)   /* RO, [1:0] boot pins   */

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

/* ---- UART0 (edit offsets when the UART0 RTL is finalised) ---------------- */
#define UART_TXDATA     REG32(UART0_BASE + 0x0u)
#define UART_RXDATA     REG32(UART0_BASE + 0x4u)
#define UART_STATUS     REG32(UART0_BASE + 0x8u)
#define UART_RX_VALID   (1u << 0)
#define UART_TX_FULL    (1u << 1)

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