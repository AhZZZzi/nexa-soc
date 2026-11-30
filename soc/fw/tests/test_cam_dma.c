/* NEXA-SoC | test_cam_dma.c | camera -> DMA stream -> SRAM, no CPU in the data path.
   Frame 16 x 12, RAW8 (pixel = (x + row) & 0xFF) from the on-chip DVP pattern generator.
   Progress on LEDs, result on HEX (PASS -> 0D600D, FAIL -> DEAD00xx).
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"
#include "nexa_isp.h"

#define FRAME_W_LOG2  4u        /* 16 pixels per line: keep in sync with de10_top.v / tb */
#define FRAME_W       (1u << FRAME_W_LOG2)
#define FRAME_H       12u
#define NPIX          (FRAME_W * FRAME_H)
#define NWORDS        (NPIX / 4u)
#define NBYTES        (NPIX)    /* RAW8: one byte per pixel */

#define BUF_A         (SRAM_BASE + 0x6000u)
#define BUF_B         (SRAM_BASE + 0x7000u)

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

/* expected word w of the frame */
static uint32_t exp_word(uint32_t w)
{
    uint32_t j, p, v, acc = 0;
    for (j = 0; j < 4u; j++) {
        p   = 4u * w + j;
        v   = ((p & (FRAME_W - 1u)) + (p >> FRAME_W_LOG2)) & 0xFFu;
        acc |= v << (8u * j);
    }
    return acc;
}

/* arm the DMA (stream source), then let the camera capture one frame */
static void capture(uint32_t dst, uint32_t len)
{
    DMA_DST  = dst;
    DMA_LEN  = len;
    DMA_CTRL = DMA_CTRL_STREAM | DMA_CTRL_START;      /* DMA waits for pixels  */
    CAM_CTRL = CAM_CTRL_EN | CAM_CTRL_SRC;            /* camera -> stream, one frame */
}

static uint32_t wait_dma(void)
{
    uint32_t t = 600000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    return t;                                         /* 0 = timeout */
}

int main(void)
{
    uint32_t w, t;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    /* 1-2: camera is there and the DMA reports a stream-capable register map */
    if ((CAM_INFO & 0xFFFFu) != 0x0006u) fail(1);
    if (DMA_XFER != 0u)                  fail(2);
    /* the DMA stream comes from the ISP: enable it as an identity stage (1:1) */
    if (!isp_setup(FRAME_W, FRAME_H, 0u, 0u, FRAME_W, FRAME_H, 1u, 1u, 0u)) fail(20);
    DBG_LED = 0x003u;

    /* 3-8: frame exactly as long as LEN, DMA ends on LEN and on tlast together */
    capture(BUF_A, NBYTES);
    if (!wait_dma())                          fail(3);
    if (DMA_STATUS & DMA_ST_ERR)              fail(4);
    if (DMA_XFER != NBYTES)                   fail(5);
    t = 100000u;
    while (!(CAM_STATUS & CAM_ST_DONE) && --t);
    if (t == 0u)                              fail(6);
    if (CAM_STATUS & (CAM_ST_OVF | CAM_ST_SIZE)) fail(7);
    if (CAM_LAST != NPIX)                     fail(8);
    DBG_LED = 0x007u;

    /* 9: every word of the frame landed in SRAM */
    for (w = 0; w < NWORDS; w++)
        if (REG32(BUF_A + 4u * w) != exp_word(w)) fail(9);
    DBG_LED = 0x00Fu;

    /* clear the sticky flags of both blocks */
    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    CAM_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    if (DMA_STATUS & (DMA_ST_DONE | DMA_ST_ERR)) fail(10);

    /* 11-15: LEN larger than the frame: tlast ends the transfer early.
       Two guard words right after the frame prove nothing is written past it
       (they are written first: never read memory that was not written). */
    REG32(BUF_B + NBYTES)      = 0xA5A5A5A5u;
    REG32(BUF_B + NBYTES + 4u) = 0x5A5A5A5Au;
    capture(BUF_B, 256u);
    if (!wait_dma())                          fail(11);
    if (DMA_STATUS & DMA_ST_ERR)              fail(12);
    if (DMA_XFER != NBYTES)                   fail(13);
    for (w = 0; w < NWORDS; w++)
        if (REG32(BUF_B + 4u * w) != exp_word(w)) fail(14);
    if (REG32(BUF_B + NBYTES)      != 0xA5A5A5A5u) fail(15);   /* nothing past the frame */
    if (REG32(BUF_B + NBYTES + 4u) != 0x5A5A5A5Au) fail(15);
    DBG_LED = 0x01Fu;

    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    CAM_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;

    /* 16-17: memory-mode DMA still works afterwards (STREAM bit off) */
    DMA_CTRL = 0u;
    DMA_SRC  = BUF_A;
    DMA_DST  = BUF_A + 0x800u;
    DMA_LEN  = NBYTES;
    DMA_CTRL = DMA_CTRL_START;
    if (!wait_dma())                          fail(16);
    for (w = 0; w < NWORDS; w++)
        if (REG32(BUF_A + 0x800u + 4u * w) != exp_word(w)) fail(17);
    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    DBG_LED = 0x03Fu;

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x07Fu;
    for (;;);
}