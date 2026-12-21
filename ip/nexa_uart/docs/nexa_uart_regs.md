# nexa_uart register map (IP version 1.1)

_Generated from `regs/uart_regs.json` by `regs/gen_regs.py`. Do not edit by hand._

Base addresses: UART0 = 0x40005000, UART1 = 0x40006000, UART_GPS = 0x40007000. 32-bit registers, byte strobes honoured. A write to a read-only register or an access to an unmapped offset answers PSLVERR.

| Offset | Name | Access | Reset |
|---|---|---|---|
| 0x00 | DATA | RW | 0x0 |
| 0x04 | STATUS | RO | 0x0 |
| 0x08 | CTRL | RW | CTRL_RESET |
| 0x0C | FRAME | RW | 0x3 |
| 0x10 | BAUD | RW | BAUD_RESET |
| 0x14 | INT_EN | RW | 0x0 |
| 0x18 | INT_STAT | R/W1C | 0x2 |
| 0x1C | INT_MASKED | RO | 0x0 |
| 0x20 | FIFO_CTRL | RW | 0x1 |
| 0x24 | FIFO_LVL | RO | 0x0 |
| 0x28 | CMD | WO | 0x0 |
| 0x2C | RX_TMO | RW | 0x0 |
| 0x30 | CAP | RO | build |
| 0x34 | VERSION | RO | 0x01010000 |

## DATA (0x00, RW)

Write: push one byte into the TX FIFO (dropped and TX_OVF set if full). Read: pop one character from the RX FIFO (0 when empty).

| Bits | Field | Description |
|---|---|---|
| 7:0 | DATA | character |
| 8 | PE | read only: parity error of this character |
| 9 | FE | read only: framing error of this character |
| 10 | BRK | read only: break (all bits low) of this character |

## STATUS (0x04, RO)

Live status.

| Bits | Field | Description |
|---|---|---|
| 0 | TX_FULL | TX FIFO full |
| 1 | TX_EMPTY | TX FIFO empty |
| 2 | TX_BUSY | shifter is sending a frame |
| 3 | RX_EMPTY | RX FIFO empty |
| 4 | RX_FULL | RX FIFO full |
| 5 | RX_BUSY | a frame is being received |
| 6 | CTS | 1 = clear to send (synchronised pin) |
| 7 | RTS | 1 = RTS asserted, we can receive (0 without flow control) |

## CTRL (0x08, RW)

Enables. Reset value is a wrapper parameter (0 = safe).

| Bits | Field | Description |
|---|---|---|
| 0 | TX_EN | transmitter enable (a running frame is always finished) |
| 1 | RX_EN | receiver enable |
| 2 | LOOP | internal loopback, TXD pin held high |
| 3 | CTS_EN | CTS gates the start of a new frame |
| 4 | RTS_EN | RTS follows RX FIFO space |
| 5 | BREAK | hold TXD low |

## FRAME (0x0C, RW)

Frame format. Captured at the start of each frame (TX and RX).

| Bits | Field | Description |
|---|---|---|
| 1:0 | DATA_BITS | 0 = 5, 1 = 6, 2 = 7, 3 = 8 data bits |
| 2 | STOP2 | 2 stop bits |
| 3 | PAR_EN | parity enable |
| 4 | PAR_ODD | odd parity (with PAR_STICK: parity bit value) |
| 5 | PAR_STICK | stick parity: bit forced to PAR_ODD |

## BAUD (0x10, RW)

baud = fclk / (16 * (DIV + FRAC/16)); DIV = 0 stops the generator. Reset value comes from CLK_HZ / BAUD wrapper parameters.

| Bits | Field | Description |
|---|---|---|
| 15:0 | DIV | integer divisor (upper bits ignored when DIV_W < 16) |
| 19:16 | FRAC | fractional divisor, 1/16 steps |

## INT_EN (0x14, RW)

Interrupt enable, same bit layout as INT_STAT.

| Bits | Field | Description |
|---|---|---|
| 0 | RX_THR |  |
| 1 | TX_THR |  |
| 2 | RX_TMO |  |
| 3 | OVR |  |
| 4 | FE |  |
| 5 | PE |  |
| 6 | BRK |  |
| 7 | TX_DONE |  |
| 8 | TX_OVF |  |

## INT_STAT (0x18, R/W1C)

Raw interrupt status. Bits 0 and 1 are levels that follow the FIFOs (write ignored); the others are sticky, write 1 to clear.

| Bits | Field | Description |
|---|---|---|
| 0 | RX_THR | level: RX level >= RX_TRIG |
| 1 | TX_THR | level: TX level <= TX_TRIG |
| 2 | RX_TMO | RX data waited RX_TMO bit times with no activity |
| 3 | OVR | character lost, RX FIFO full |
| 4 | FE | framing error on a received character |
| 5 | PE | parity error on a received character |
| 6 | BRK | break received |
| 7 | TX_DONE | last frame sent and TX FIFO empty |
| 8 | TX_OVF | write to a full TX FIFO |

## INT_MASKED (0x1C, RO)

INT_STAT & INT_EN. irq_o is high while this is non-zero.

## FIFO_CTRL (0x20, RW)

Thresholds for the level interrupts and the DMA request hooks.

| Bits | Field | Description |
|---|---|---|
| 7:0 | RX_TRIG | RX_THR when level >= RX_TRIG (and not empty) |
| 15:8 | TX_TRIG | TX_THR when level <= TX_TRIG |

## FIFO_LVL (0x24, RO)

FIFO fill levels.

| Bits | Field | Description |
|---|---|---|
| 8:0 | TX_LVL |  |
| 24:16 | RX_LVL |  |

## CMD (0x28, WO)

Write 1 to flush. Reads 0. A flush drains the FIFO in a few cycles; pushes are ignored meanwhile.

| Bits | Field | Description |
|---|---|---|
| 0 | TX_FLUSH |  |
| 1 | RX_FLUSH |  |

## RX_TMO (0x2C, RW)

Receive timeout in bit times, 0 = off. Use it to detect the end of a packet or sentence.

| Bits | Field | Description |
|---|---|---|
| 15:0 | TMO |  |

## CAP (0x30, RO)

Capabilities of this instance.

| Bits | Field | Description |
|---|---|---|
| 0 | HAS_FLOW | RTS/CTS present |
| 1 | RX_MAJORITY | 3-sample majority filter present |
| 15:8 | FIFO_ADDR_W | FIFO depth = 2**FIFO_ADDR_W |
| 31:16 | ID | 0x5541 ('UA') |

## VERSION (0x34, RO)

IP version: firmware checks it before using newer features.

| Bits | Field | Description |
|---|---|---|
| 23:16 | MINOR |  |
| 31:24 | MAJOR |  |
