/* NEXA-SoC | test_isp.c | camera -> ISP -> DMA -> SRAM, four ISP configurations.
   The camera is the on-chip DVP pattern generator (camera 0), 16 x 12, RAW8,
   pixel(x, y) = (x + y) & 0xFF. The CPU computes the expected output of the ISP
   (crop + box average, optional signed output) and compares every word in SRAM.
   Progress on LEDs, result on HEX (PASS -> 0D600D, FAIL -> DEAD00xx, where the
   two low digits are case * 10 + step).
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"
#include "nexa_isp.h"

#define FRAME_W   16u
#define FRAME_H   12u
#define BUF       (SRAM_BASE + 0x6000u)

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

/* expected output pixel (i, j): box average, same arithmetic as the ISP */
static uint32_t exp_pix(uint32_t x0, uint32_t y0, uint32_t i, uint32_t j,
                        uint32_t sx, uint32_t sy, uint32_t sgn)
{
    uint32_t n = sx * sy, recip = (65536u + n / 2u) / n, sum = 0, xx, yy, avg;
    for (yy = 0; yy < sy; yy++)
        for (xx = 0; xx < sx; xx++)
            sum += ((x0 + i * sx + xx) + (y0 + j * sy + yy)) & 0xFFu;
    avg = (sum * recip + 32768u) >> 16;
    if (avg > 255u) avg = 255u;
    return sgn ? (avg ^ 0x80u) : avg;
}

/* one camera frame through the ISP into SRAM; returns 0 when everything matched,
   otherwise the failing step (1..7) */
static uint32_t run_case(uint32_t x0, uint32_t y0, uint32_t wo, uint32_t ho,
                         uint32_t sx, uint32_t sy, uint32_t sgn)
{
    uint32_t npx = wo * ho, nw = (npx + 3u) / 4u, w, k, t, word, i, j;

    if (!isp_setup(FRAME_W, FRAME_H, x0, y0, wo, ho, sx, sy, sgn ? ISP_CTRL_SIGNED : 0u))
        return 1;

    DMA_DST  = BUF;
    DMA_LEN  = nw * 4u;
    DMA_CTRL = DMA_CTRL_STREAM | DMA_CTRL_START;       /* DMA waits for the ISP words */
    CAM_CTRL = CAM_CTRL_EN | CAM_CTRL_SRC;             /* one camera frame -> ISP stream */

    t = 800000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    if (t == 0u)                          return 2;
    if (DMA_STATUS & DMA_ST_ERR)          return 3;
    if (DMA_XFER != nw * 4u)              return 4;
    t = 20000u;
    while (!(ISP_STATUS & ISP_ST_DONE) && --t);
    if (t == 0u)                          return 5;
    if (ISP_STATUS & (ISP_ST_CFGERR | ISP_ST_SHORT)) return 6;

    for (w = 0; w < nw; w++) {
        word = 0;
        for (k = 0; k < 4u; k++) {
            uint32_t p = 4u * w + k;
            if (p < npx) {
                i = p % wo; j = p / wo;
                word |= exp_pix(x0, y0, i, j, sx, sy, sgn) << (8u * k);
            }
        }
        if (REG32(BUF + 4u * w) != word)  return 7;
    }

    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;             /* clean up for the next case */
    ISP_STATUS = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;
    CAM_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    return 0;
}

int main(void)
{
    uint32_t r;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    if ((ISP_INFO & 0xFFu) != 1u)        fail(1);
    if ((CAM_INFO & 0xFFFFu) != 0x0006u) fail(2);
    DBG_LED = 0x003u;

    /* case 1: identity (1:1, whole frame): the ISP must not change a pixel */
    r = run_case(0u, 0u, 16u, 12u, 1u, 1u, 0u);
    if (r) fail(10u + r);
    DBG_LED = 0x007u;

    /* case 2: 4x4 box average, 16x12 -> 4x3, signed output (what the NPU wants) */
    r = run_case(0u, 0u, 4u, 3u, 4u, 4u, 1u);
    if (r) fail(20u + r);
    DBG_LED = 0x00Fu;

    /* case 3: crop (1,2) with a 3x2 box -> 5x4 = 20 pixels (5 words) */
    r = run_case(1u, 2u, 5u, 4u, 3u, 2u, 0u);
    if (r) fail(30u + r);
    DBG_LED = 0x01Fu;

    /* case 4: odd pixel count: 3x3 output = 9 pixels, the last word is padded */
    r = run_case(0u, 0u, 3u, 3u, 5u, 4u, 0u);
    if (r) fail(40u + r);
    DBG_LED = 0x03Fu;

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x07Fu;
    for (;;);
}