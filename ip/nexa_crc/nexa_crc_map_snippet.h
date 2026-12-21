/* ---- CRC (APB slot 20, 0x40014000) : paste into soc/fw/common/nexa_map.h ----
 * Sizes are chosen by the store width: sb -> 1 byte, sh -> 2 bytes, sw -> 4 bytes
 * (PSTRB 0001 / 0011 / 1111). Byte 0 (lowest address / bits 7:0) is processed first.
 */
#define CRC_BASE        APB_SLOT(20)
#define CRC_CFG         REG32(CRC_BASE + 0x000u)   /* [1:0] WSEL (width = 8*(WSEL+1)) [2] REFIN [3] REFOUT; reset 0xF */
#define CRC_POLY        REG32(CRC_BASE + 0x004u)   /* normal form, right-aligned; reset 0x04C11DB7 */
#define CRC_INIT        REG32(CRC_BASE + 0x008u)   /* reset 0xFFFFFFFF */
#define CRC_XOROUT      REG32(CRC_BASE + 0x00Cu)   /* reset 0xFFFFFFFF */
#define CRC_DATA        REG32(CRC_BASE + 0x010u)   /* W: feed (size from store width)   R: result */
#define CRC_DATA8       (*(volatile uint8_t  *)(CRC_BASE + 0x010u))
#define CRC_DATA16      (*(volatile uint16_t *)(CRC_BASE + 0x010u))
#define CRC_RESULT      REG32(CRC_BASE + 0x014u)   /* valid when BUSY = 0 */
#define CRC_CTRL        REG32(CRC_BASE + 0x018u)   /* [0] INIT (queued in program order) */
#define CRC_STATUS      REG32(CRC_BASE + 0x01Cu)   /* RO [0] BUSY [1] EMPTY [2] FULL; W1C [8] OVR [9] CFGERR [10] BADSTRB */
#define CRC_FSTAT       REG32(CRC_BASE + 0x020u)   /* commands queued */
#define CRC_ID          REG32(CRC_BASE + 0xF00u)   /* 0x43522001 */
#define CRC_CAP         REG32(CRC_BASE + 0xF04u)   /* [7:0] FIFO_AW [15:8] UNROLL */

#define CRC_WSEL(bits)      (((bits) / 8u) - 1u)   /* 8, 16, 24, 32 -> 0..3 */
#define CRC_CFG_REFIN       0x4u
#define CRC_CFG_REFOUT      0x8u
#define CRC_CTRL_INIT       0x1u
#define CRC_ST_BUSY         0x001u
#define CRC_ST_EMPTY        0x002u
#define CRC_ST_FULL         0x004u
#define CRC_ST_OVR          0x100u
#define CRC_ST_CFGERR       0x200u
#define CRC_ST_BADSTRB      0x400u

/* example 1: CRC-32 (Ethernet / zlib) of a buffer, reset configuration
 *   CRC_CTRL = CRC_CTRL_INIT;
 *   for (i = 0; i + 4 <= n; i += 4) CRC_DATA = *(uint32_t *)(buf + i);   // little-endian words
 *   for (; i < n; i++)               CRC_DATA8 = buf[i];
 *   while (CRC_STATUS & CRC_ST_BUSY) ;
 *   crc = CRC_RESULT;
 *
 * example 2: MAVLink (CRC-16/MCRF4XX): once at start-up
 *   CRC_CFG = CRC_WSEL(16) | CRC_CFG_REFIN | CRC_CFG_REFOUT;
 *   CRC_POLY = 0x1021; CRC_INIT = 0xFFFF; CRC_XOROUT = 0x0000;
 *   per frame: CRC_CTRL = CRC_CTRL_INIT; feed header+payload bytes, then the CRC_EXTRA byte;
 *   wait BUSY = 0; crc = CRC_RESULT & 0xFFFF;
 *
 * example 3: CRSF / MSP v2 (CRC-8 poly 0xD5, no reflection)
 *   CRC_CFG = CRC_WSEL(8); CRC_POLY = 0xD5; CRC_INIT = 0; CRC_XOROUT = 0;
 *
 * Reconfigure only when BUSY = 0 (a write while busy is ignored and sets CFGERR).
 */
