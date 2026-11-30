/* NEXA-SoC | test_cam1.c | second camera interface (down) with the on-chip DVP generator.
   Frame 8 x 6, RAW8 (pixel = (x + row) & 0xFF), read through the CAM1 DATA register.
   Also proves that camera 0 (front, 16 x 12) is a separate block: its window answers
   with its own frame size and it still captures its own frame after camera 1.
   Progress on LEDs, result on HEX (PASS -> 0D600D, FAIL -> DEAD00xx).
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"

#define F1_W_LOG2     3u        /* camera 1: 8 pixels per line: keep in sync with de10_top.v / tb */
#define F1_W          (1u << F1_W_LOG2)
#define F1_H          6u
#define NPIX1         (F1_W * F1_H)
#define NWORDS1       (NPIX1 / 4u)
#define NPIX0         192u      /* camera 0: 16 x 12 */

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

/* expected word w of camera 1: pixel p = 4w + j, row = p / 8, x = p % 8, value = (x + row) & 0xFF */
static uint32_t exp_word1(uint32_t w)
{
    uint32_t j, p, v, acc = 0;
    for (j = 0; j < 4u; j++) {
        p   = 4u * w + j;
        v   = ((p & (F1_W - 1u)) + (p >> F1_W_LOG2)) & 0xFFu;
        acc |= v << (8u * j);
    }
    return acc;
}

int main(void)
{
    uint32_t t, w, st;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    /* 1-3: both camera windows answer, each with its own default frame size */
    if ((CAM1_INFO & 0xFFFFu) != 0x0006u) fail(1);
    if (CAM1_EXP != NPIX1)                fail(2);
    if ((CAM_INFO & 0xFFFFu) != 0x0006u)  fail(3);
    if (CAM_EXP != NPIX0)                 fail(4);
    DBG_LED = 0x003u;

    /* 5: camera 1 captures one frame (single shot) */
    CAM1_CTRL = CAM_CTRL_EN;
    t = 400000u;
    while (!(CAM1_STATUS & CAM_ST_DONE) && --t);
    if (t == 0u) fail(5);
    DBG_LED = 0x007u;

    /* 6-9: flags, pixel count, frame counter, EN self-clear */
    st = CAM1_STATUS;
    if (st & (CAM_ST_OVF | CAM_ST_SIZE)) fail(6);
    if (CAM1_LAST != NPIX1)              fail(7);
    if (CAM1_FCNT == 0u)                 fail(8);
    if (CAM1_CTRL & CAM_CTRL_EN)         fail(9);
    DBG_LED = 0x00Fu;

    /* 10-12: read the whole frame and check every word */
    for (w = 0; w < NWORDS1; w++) {
        t = 1000u;
        while (!(CAM1_STATUS & CAM_ST_VALID) && --t);
        if (t == 0u) fail(10);
        if (w == NWORDS1 - 1u && !(CAM1_STATUS & CAM_ST_LAST)) fail(11);
        if (CAM1_DATA != exp_word1(w)) fail(12);
    }
    DBG_LED = 0x01Fu;

    /* 13-14: FIFO empty again, then clear the sticky flags */
    if (CAM1_STATUS & CAM_ST_VALID) fail(13);
    CAM1_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    if (CAM1_STATUS & (CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE)) fail(14);
    DBG_LED = 0x03Fu;

    /* 15-16: camera 0 is independent: it captures its own 192-pixel frame afterwards */
    CAM_CTRL = CAM_CTRL_EN;
    t = 400000u;
    while (!(CAM_STATUS & CAM_ST_DONE) && --t);
    if (t == 0u) fail(15);
    if (CAM_LAST != NPIX0) fail(16);
    CAM_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x07Fu;
    for (;;);
}