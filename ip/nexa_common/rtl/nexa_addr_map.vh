//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_addr_map.vh
//  Module      : (header only, no module)
//  Description : Single source of truth for the NEXA-SoC address map.
//  Clock/Reset : n/a
//  Version     : 1.4
//  Notes       : All regions are power-of-two sized and aligned to their size,
//                so decode = ((addr & MASK) == BASE). APB slots are 4 KB each.
//                v1.4: PID slot (11) enabled in NEXA_APB_SLOT_EN; PID software
//                usage example added at the end of this file (comments only).
//------------------------------------------------------------------------------
`ifndef NEXA_ADDR_MAP_VH
`define NEXA_ADDR_MAP_VH

// ---------------- AXI regions: BASE / MASK ----------------
`define NEXA_BOOTROM_BASE  32'h0000_0000   // 64 KB
`define NEXA_BOOTROM_MASK  32'hFFFF_0000

`define NEXA_SRAM_BASE     32'h1000_0000   // 512 KB window
`define NEXA_SRAM_MASK     32'hFFF8_0000

`define NEXA_DMA_BASE      32'h2000_0000   // 64 KB cfg
`define NEXA_DMA_MASK      32'hFFFF_0000

`define NEXA_NPU_BASE      32'h2001_0000   // 64 KB cfg
`define NEXA_NPU_MASK      32'hFFFF_0000

`define NEXA_CAM_BASE      32'h2002_0000   // 64 KB cfg, camera 0 = front (tracking)
`define NEXA_CAM_MASK      32'hFFFF_0000

`define NEXA_CAM1_BASE     32'h2003_0000   // 64 KB cfg, camera 1 = down (landing, flow)
`define NEXA_CAM1_MASK     32'hFFFF_0000

`define NEXA_VISION_BASE   32'h2004_0000   // 64 KB cfg, vision acc (flow, marker)
`define NEXA_VISION_MASK   32'hFFFF_0000

`define NEXA_APB_BASE      32'h4000_0000   // 1 MB, 32 slots x 4 KB
`define NEXA_APB_MASK      32'hFFF0_0000

`define NEXA_DDR_BASE      32'h8000_0000   // 1 GB window
`define NEXA_DDR_MASK      32'hC000_0000

// ---------------- AXI masters: index = field position in the bus vectors ----------------
`define NEXA_M_CPU         0
`define NEXA_M_DMA         1
`define NEXA_M_NPU         2
`define NEXA_M_VISION      3
`define NEXA_M_DEBUG       4
`define NEXA_AXI_NUM_M     5

// ---------------- AXI slaves: crossbar order ----------------
`define NEXA_S_ROM         0
`define NEXA_S_SRAM        1
`define NEXA_S_DMA         2
`define NEXA_S_NPU         3
`define NEXA_S_CAM         4               // camera 0 (front)
`define NEXA_S_APB         5
`define NEXA_S_DDR         6
`define NEXA_S_CAM1        7               // camera 1 (down)
`define NEXA_S_VISION      8               // vision acc (flow, marker)
`define NEXA_AXI_NUM_S     9

// Slaves that leave nexa_bus_top as ext_* AXI ports: ext index e -> slave index
// (field e of the list, LSB first).
`define NEXA_AXI_NUM_EXT   6
`define NEXA_AXI_EXT_MAP   {32'd0 + `NEXA_S_VISION, 32'd0 + `NEXA_S_CAM1, 32'd0 + `NEXA_S_DDR, \
                            32'd0 + `NEXA_S_CAM,    32'd0 + `NEXA_S_NPU,  32'd0 + `NEXA_S_DMA}

// Crossbar tables (field s = slave s, LSB first)
`define NEXA_AXI_SLV_BASE  {`NEXA_VISION_BASE, `NEXA_CAM1_BASE, `NEXA_DDR_BASE, `NEXA_APB_BASE, \
                            `NEXA_CAM_BASE, `NEXA_NPU_BASE, `NEXA_DMA_BASE, `NEXA_SRAM_BASE, `NEXA_BOOTROM_BASE}
`define NEXA_AXI_SLV_MASK  {`NEXA_VISION_MASK, `NEXA_CAM1_MASK, `NEXA_DDR_MASK, `NEXA_APB_MASK, \
                            `NEXA_CAM_MASK, `NEXA_NPU_MASK, `NEXA_DMA_MASK, `NEXA_SRAM_MASK, `NEXA_BOOTROM_MASK}

// Connectivity: one row per master, bit s = master may reach slave s
//                          VIS CAM1 DDR APB CAM NPU DMA SRAM ROM
`define NEXA_CONN_CPU      9'b1_1_1_1_1_1_1_1_1
`define NEXA_CONN_DMA      9'b0_0_1_0_0_0_0_1_0
`define NEXA_CONN_NPU      9'b0_0_1_0_0_0_0_1_0
`define NEXA_CONN_VISION   9'b0_0_1_0_0_0_0_1_0
`define NEXA_CONN_DEBUG    9'b1_1_1_1_1_1_1_1_1
// rows listed highest master first (master 0 = least significant row)
`define NEXA_AXI_CONN      {`NEXA_CONN_DEBUG, `NEXA_CONN_VISION, `NEXA_CONN_NPU, `NEXA_CONN_DMA, `NEXA_CONN_CPU}

// ---------------- physical memory sizes (2**ADDR_BITS words x 4 B) ----------------
`define NEXA_ROM_ADDR_BITS  12             // 16 KB boot ROM
`define NEXA_ROM_WINDOW_BITS  16           // 64 KB decoded window (log2 bytes)
`define NEXA_SRAM_ADDR_BITS 15             // 128 KB on-chip SRAM
`define NEXA_SRAM_WINDOW_BITS 19           // 512 KB decoded window (log2 bytes)
`define NEXA_SRAM_BYTES     32'h0002_0000  // must equal 4 * 2**NEXA_SRAM_ADDR_BITS

// ---------------- APB slot geometry ----------------
`define NEXA_APB_SLOT_W    12              // 4 KB per slot -> PADDR[11:0]
`define NEXA_APB_NUM_SLOTS 32              // PADDR[16:12] selects the slot
// bit i = slot i has real RTL behind it. A slot that is not listed answers
// PSLVERR (bridge) instead of silently reading 0. Add one term per new block.
`define NEXA_APB_SLOT_EN   ( (32'd1 << `NEXA_APB_SYSCTRL)   \
                           | (32'd1 << `NEXA_APB_TIMER)     \
                           | (32'd1 << `NEXA_APB_PLIC)      \
                           | (32'd1 << `NEXA_APB_GPIO)      \
                           | (32'd1 << `NEXA_APB_UART0)     \
                           | (32'd1 << `NEXA_APB_UART1)     \
                           | (32'd1 << `NEXA_APB_UART_GPS)  \
                           | (32'd1 << `NEXA_APB_SENSOR0)   \
                           | (32'd1 << `NEXA_APB_PREFILTER) \
                           | (32'd1 << `NEXA_APB_PID)       \
                           | (32'd1 << `NEXA_APB_PWM)       \
                           | (32'd1 << `NEXA_APB_FLASH)     \
                           | (32'd1 << `NEXA_APB_RC)        \
                           | (32'd1 << `NEXA_APB_MIXER)     \
                           | (32'd1 << `NEXA_APB_FUSION)    \
                           | (32'd1 << `NEXA_APB_POSITION)  \
                           | (32'd1 << `NEXA_APB_LOOPSYNC)  \
                           | (32'd1 << `NEXA_APB_FAILSAFE)  \
                           | (32'd1 << `NEXA_APB_CRC)       \
                           | (32'd1 << `NEXA_APB_I2C)       \
                           | (32'd1 << `NEXA_APB_ADC)       \
                           | (32'd1 << `NEXA_APB_PWRCLK)    \
                           | (32'd1 << `NEXA_APB_ISP)       \
                           | (32'd1 << `NEXA_APB_GPIOC) )

// ---------------- APB slot indices ----------------
`define NEXA_APB_SYSCTRL   0
`define NEXA_APB_TIMER     1
`define NEXA_APB_PLIC      2
`define NEXA_APB_WDT       3
`define NEXA_APB_GPIO      4
`define NEXA_APB_UART0     5
`define NEXA_APB_UART1     6
`define NEXA_APB_UART_GPS  7
`define NEXA_APB_SENSOR0   8
`define NEXA_APB_SENSOR1   9
`define NEXA_APB_PREFILTER 10
`define NEXA_APB_PID       11              // 0x4000_B000
`define NEXA_APB_PWM       12
`define NEXA_APB_FLASH     13
`define NEXA_APB_RC        14
`define NEXA_APB_MIXER     15
// implemented inside nexa_soc_min (not exported to the board top)
`define NEXA_APB_FUSION    16
`define NEXA_APB_POSITION  17
// reserved for blocks without RTL yet (not in SLOT_EN)
`define NEXA_APB_LOOPSYNC  18
`define NEXA_APB_FAILSAFE  19
`define NEXA_APB_CRC       20
`define NEXA_APB_I2C       21
`define NEXA_APB_ADC       22
`define NEXA_APB_PWRCLK    23
// implemented inside nexa_soc_min (not exported to the board top)
`define NEXA_APB_ISP       24              // 0x4001_8000
`define NEXA_APB_GPIOC     25              // 0x4001_9000 (16-bit GPIO + boot pins)
// slots 26..31 free (PSLVERR)

//------------------------------------------------------------------------------
// Software usage example: PID (APB slot 11, base 0x4000_B000)
// Illustrative only, not compiled. APB_SLOT(n) = NEXA_APB_BASE + n*0x1000.
// Register layout: CTRL @ +0x00, SP[a] @ +0x10 + 4*a,
//                  AXIS a @ +0x20 + 0x20*a (KP, KI, KD, KFF, DALPHA, ILIM, OLIM).
//
//   #define PID_BASE        APB_SLOT(11)
//   #define PID_CTRL        REG32(PID_BASE + 0x00u)
//   #define PID_SP(a)       REG32(PID_BASE + 0x10u + 4u*(a))
//   #define PID_AX(a, off)  REG32(PID_BASE + 0x20u + 0x20u*(a) + (off))
//
//   static void pid_axis(uint32_t a, int32_t kp, int32_t ki, int32_t kd, int32_t kff,
//                        uint32_t dalpha, uint32_t ilim, uint32_t olim)
//   {
//       PID_AX(a, 0x00) = (uint32_t)kp;   PID_AX(a, 0x04) = (uint32_t)ki;
//       PID_AX(a, 0x08) = (uint32_t)kd;   PID_AX(a, 0x0C) = (uint32_t)kff;
//       PID_AX(a, 0x10) = dalpha;         PID_AX(a, 0x14) = ilim;   PID_AX(a, 0x18) = olim;
//   }
//   // e.g. Kp = 2.73 -> 700 (0x2BC). Write all gains first, then enable:
//   //      PID_CTRL = 1u;   // EN
//------------------------------------------------------------------------------

`endif
