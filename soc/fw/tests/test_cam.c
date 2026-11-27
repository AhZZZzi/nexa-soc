/* NEXA-SoC | test_cam.c | camera IF test with the on-chip DVP pattern generator.
   Frame 16 x 12, RAW8 (pixel = (x + row) & 0xFF), read through the DATA register.
   Progress on LEDs, result on HEX (PASS -> 0D600D, FAIL -> DEAD00xx).
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"

#define FRAME_W_LOG2  4u        /* 16 pixels per line: keep in sync with de10_top.v / tb */
#define FRAME_W       (1u << FRAME_W_LOG2)
#define FRAME_H       12u
#define NPIX          (FRAME_W * FRAME_H)
#define NWORDS        (NPIX / 4u)

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

/* expected word w: pixel p = 4w + j, row = p / W, x = p % W, value = (x + row) & 0xFF */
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

int main(void)
{
    uint32_t t, w, st;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    /* 1-2: identification and default frame size */
    if ((CAM_INFO & 0xFFFFu) != 0x0006u) fail(1);
    if (CAM_EXP != NPIX)                 fail(2);
    DBG_LED = 0x003u;

    /* 3: capture one frame (single shot) */
    CAM_CTRL = CAM_CTRL_EN;
    t = 400000u;
    while (!(CAM_STATUS & CAM_ST_DONE) && --t);
    if (t == 0u) fail(3);
    DBG_LED = 0x007u;

    /* 4-7: flags, pixel count, frame counter, EN self-clear */
    st = CAM_STATUS;
    if (st & (CAM_ST_OVF | CAM_ST_SIZE)) fail(4);
    if (CAM_LAST != NPIX)                fail(5);
    if (CAM_FCNT == 0u)                  fail(6);
    if (CAM_CTRL & CAM_CTRL_EN)          fail(7);
    DBG_LED = 0x00Fu;

    /* 8-10: read the whole frame and check every word */
    for (w = 0; w < NWORDS; w++) {
        t = 1000u;
        while (!(CAM_STATUS & CAM_ST_VALID) && --t);
        if (t == 0u) fail(8);
        if (w == NWORDS - 1u && !(CAM_STATUS & CAM_ST_LAST)) fail(9);
        if (CAM_DATA != exp_word(w)) fail(10);
    }
    DBG_LED = 0x01Fu;

    /* 11-12: FIFO empty again, then clear the sticky flags */
    if (CAM_STATUS & CAM_ST_VALID) fail(11);
    CAM_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    if (CAM_STATUS & (CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE)) fail(12);
    DBG_LED = 0x03Fu;

    /* 13-15: second frame, to prove it repeats */
    CAM_CTRL = CAM_CTRL_EN;
    t = 400000u;
    while (!(CAM_STATUS & CAM_ST_DONE) && --t);
    if (t == 0u) fail(13);
    for (w = 0; w < NWORDS; w++) {
        t = 1000u;
        while (!(CAM_STATUS & CAM_ST_VALID) && --t);
        if (t == 0u) fail(14);
        if (CAM_DATA != exp_word(w)) fail(15);
    }
    CAM_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x07Fu;
    for (;;);
}