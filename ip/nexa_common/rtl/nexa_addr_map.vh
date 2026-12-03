//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_addr_map.vh
//  Module      : (header only, no module)
//  Description : Single source of truth for the NEXA-SoC address map.
//  Clock/Reset : n/a
//  Version     : 1.3
//  Notes       : All regions are power-of-two sized and aligned to their size,
//                so decode = ((addr & MASK) == BASE). APB slots are 4 KB each.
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

`define NEXA_APB_BASE      32'h4000_0000   // 1 MB, 32 slots x 4 KB
`define NEXA_APB_MASK      32'hFFF0_0000

`define NEXA_DDR_BASE      32'h8000_0000   // 1 GB window
`define NEXA_DDR_MASK      32'hC000_0000

// ---------------- AXI masters: index = field position in the bus vectors ----------------
`define NEXA_M_CPU         0
`define NEXA_M_DMA         1
`define NEXA_M_NPU         2
`define NEXA_AXI_NUM_M     3

// ---------------- AXI slaves: crossbar order ----------------
`define NEXA_S_ROM         0
`define NEXA_S_SRAM        1
`define NEXA_S_DMA         2
`define NEXA_S_NPU         3
`define NEXA_S_CAM         4               // camera 0 (front)
`define NEXA_S_APB         5
`define NEXA_S_DDR         6
`define NEXA_S_CAM1        7               // camera 1 (down)
`define NEXA_AXI_NUM_S     8

// Slaves that leave nexa_bus_top as ext_* AXI ports: ext index e -> slave index
// (field e of the list, LSB first).
`define NEXA_AXI_NUM_EXT   5
`define NEXA_AXI_EXT_MAP   {32'd0 + `NEXA_S_CAM1, 32'd0 + `NEXA_S_DDR, 32'd0 + `NEXA_S_CAM, \
                            32'd0 + `NEXA_S_NPU,  32'd0 + `NEXA_S_DMA}

// Crossbar tables (field s = slave s, LSB first)
`define NEXA_AXI_SLV_BASE  {`NEXA_CAM1_BASE, `NEXA_DDR_BASE, `NEXA_APB_BASE, `NEXA_CAM_BASE, \
                            `NEXA_NPU_BASE, `NEXA_DMA_BASE, `NEXA_SRAM_BASE, `NEXA_BOOTROM_BASE}
`define NEXA_AXI_SLV_MASK  {`NEXA_CAM1_MASK, `NEXA_DDR_MASK, `NEXA_APB_MASK, `NEXA_CAM_MASK, \
                            `NEXA_NPU_MASK, `NEXA_DMA_MASK, `NEXA_SRAM_MASK, `NEXA_BOOTROM_MASK}

// Connectivity: one row per master, bit s = master may reach slave s
//                          CAM1 DDR APB CAM NPU DMA SRAM ROM
`define NEXA_CONN_CPU      8'b1_1_1_1_1_1_1_1
`define NEXA_CONN_DMA      8'b0_1_0_0_0_0_1_0
`define NEXA_CONN_NPU      8'b0_1_0_0_0_0_1_0
// rows listed highest master first (master 0 = least significant row)
`define NEXA_AXI_CONN      {`NEXA_CONN_NPU, `NEXA_CONN_DMA, `NEXA_CONN_CPU}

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
`define NEXA_APB_SLOT_EN   ( (32'd1 << `NEXA_APB_SYSCTRL) \
                           | (32'd1 << `NEXA_APB_TIMER)   \
                           | (32'd1 << `NEXA_APB_PLIC)    \
                           | (32'd1 << `NEXA_APB_GPIO)    \
                           | (32'd1 << `NEXA_APB_ISP) )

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
`define NEXA_APB_PID       11
`define NEXA_APB_PWM       12
`define NEXA_APB_FLASH     13
`define NEXA_APB_RC        14
// reserved for the blocks of the block diagram (no RTL yet, so not in SLOT_EN)
`define NEXA_APB_MIXER     15
`define NEXA_APB_FUSION    16
`define NEXA_APB_POSITION  17
`define NEXA_APB_LOOPSYNC  18
`define NEXA_APB_FAILSAFE  19
`define NEXA_APB_CRC       20
`define NEXA_APB_I2C       21
`define NEXA_APB_ADC       22
`define NEXA_APB_PWRCLK    23
// implemented inside nexa_soc_min (not exported to the board top)
`define NEXA_APB_ISP       24              // 0x4001_8000
// slots 25..31 free (PSLVERR)

`endif
