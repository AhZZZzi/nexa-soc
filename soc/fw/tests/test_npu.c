/* NEXA-SoC | test_npu.c | NPU test: two chained 3x3 INT8 convolution layers.
   Layer 1: 6x6x1 -> 4x4x8 (shift 7, ReLU)    Layer 2: 4x4x8 -> 2x2x8 (shift 8)
   The output of layer 1 is the NHWC input of layer 2 (no copy). Every output byte
   is checked against a reference computed by the CPU. Also checks a rejected
   configuration and that nothing is written past the output.
   Progress on LEDs, result on HEX (PASS -> 0D600D, FAIL -> DEAD00xx).
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"

#define IN1    (SRAM_BASE + 0x8000u)      /* 6*6*1 = 36 bytes (padded to 40)       */
#define W1     (SRAM_BASE + 0x8100u)      /* 1 group * 9 taps * 8 lanes = 72 bytes */
#define B1     (SRAM_BASE + 0x8200u)      /* 8 x INT32                             */
#define OUT1   (SRAM_BASE + 0x8300u)      /* 4*4*8 = 128 bytes (also layer 2 input) */
#define W2     (SRAM_BASE + 0x8800u)      /* 1 group * 72 taps * 8 lanes = 576 bytes */
#define B2     (SRAM_BASE + 0x8C00u)
#define OUT2   (SRAM_BASE + 0x9000u)      /* 2*2*8 = 32 bytes                      */
#define GUARD  (SRAM_BASE + 0x9020u)      /* two words right after OUT2            */

static void fail(uint32_t id)
{
    RESULT  = 0xDEAD0000u | id;
    DBG_HEX = 0xDEAD0000u | id;
    DBG_LED = 0x2AAu;
    for (;;);
}

static uint32_t seed;                           /* no initialiser: it would land in the ROM */
static int32_t rnd(int32_t range)               /* 0 .. range-1 */
{
    seed = seed * 1103515245u + 12345u;
    return (int32_t)((seed >> 16) % (uint32_t)range);
}

/* reference requantisation: round half up, arithmetic shift, optional ReLU, saturate */
static int32_t quant(int32_t acc, uint32_t shift, uint32_t relu)
{
    int32_t r = shift ? (1 << (shift - 1)) : 0;
    int32_t y = (acc + r) >> shift;
    if (relu) { if (y < 0) y = 0; if (y > 127) y = 127; }
    else      { if (y < -128) y = -128; if (y > 127) y = 127; }
    return y;
}

/* returns the number of output bytes that differ from the CPU reference */
static uint32_t check_layer(uint32_t in, uint32_t wgt, uint32_t bias, uint32_t out,
                            uint32_t w, uint32_t h, uint32_t cin, uint32_t cout,
                            uint32_t shift, uint32_t relu)
{
    volatile int8_t  *pin = (volatile int8_t  *)in;
    volatile int8_t  *pw  = (volatile int8_t  *)wgt;
    volatile int32_t *pb  = (volatile int32_t *)bias;
    volatile int8_t  *po  = (volatile int8_t  *)out;
    uint32_t ow = w - 2u, oh = h - 2u, taps = 9u * cin;
    uint32_t oy, ox, co, ky, kx, ci, bad = 0;

    for (oy = 0; oy < oh; oy++)
        for (ox = 0; ox < ow; ox++)
            for (co = 0; co < cout; co++) {
                int32_t acc = pb[co];
                for (ky = 0; ky < 3u; ky++)
                    for (kx = 0; kx < 3u; kx++)
                        for (ci = 0; ci < cin; ci++) {
                            uint32_t t = (ky * 3u + kx) * cin + ci;
                            int32_t  a = pin[((oy + ky) * w + ox + kx) * cin + ci];
                            int32_t  k = pw[((co / NPU_LANES) * taps + t) * NPU_LANES + (co % NPU_LANES)];
                            acc += a * k;
                        }
                if (po[(oy * ow + ox) * cout + co] != quant(acc, shift, relu)) bad++;
            }
    return bad;
}

/* program one layer, start it, wait for DONE; returns STATUS (0xFFFFFFFF = timeout) */
static uint32_t npu_run(uint32_t in, uint32_t wgt, uint32_t bias, uint32_t out,
                        uint32_t w, uint32_t h, uint32_t cin, uint32_t cout,
                        uint32_t shift, uint32_t relu)
{
    uint32_t t = 4000000u, st;
    NPU_IN_ADDR   = in;
    NPU_WGT_ADDR  = wgt;
    NPU_BIAS_ADDR = bias;
    NPU_OUT_ADDR  = out;
    NPU_DIM       = NPU_DIMS(w, h, cin, cout);
    NPU_QUANT     = shift | (relu << 8);
    NPU_CTRL      = NPU_CTRL_START;
    while (!(NPU_STATUS & NPU_ST_DONE) && --t);
    if (t == 0u) return 0xFFFFFFFFu;
    st = NPU_STATUS;
    NPU_STATUS = NPU_ST_DONE | NPU_ST_ERR;
    return st;
}

int main(void)
{
    uint32_t i, st;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;
    seed    = 12345u;

    /* 1: identification */
    if ((NPU_INFO & 0xFFu) != NPU_LANES) fail(1);
    DBG_LED = 0x003u;

    /* ---- data for layer 1 and layer 2 ---- */
    for (i = 0; i < 40u; i++)                                   /* 36 pixels + word padding */
        ((volatile int8_t *)IN1)[i] = (int8_t)(rnd(256) - 128);
    for (i = 0; i < 72u; i++)                                   /* [tap][lane] */
        ((volatile int8_t *)W1)[i] = (int8_t)(rnd(64) - 32);
    for (i = 0; i < 8u; i++)
        ((volatile int32_t *)B1)[i] = rnd(2001) - 1000;
    for (i = 0; i < 576u; i++)
        ((volatile int8_t *)W2)[i] = (int8_t)(rnd(32) - 16);
    for (i = 0; i < 8u; i++)
        ((volatile int32_t *)B2)[i] = rnd(2001) - 1000;
    ((volatile uint32_t *)GUARD)[0] = 0xC3C3C3C3u;
    ((volatile uint32_t *)GUARD)[1] = 0x3C3C3C3Cu;
    DBG_LED = 0x007u;

    /* 2-4: layer 1 */
    st = npu_run(IN1, W1, B1, OUT1, 6u, 6u, 1u, 8u, 7u, 1u);
    if (st == 0xFFFFFFFFu) fail(2);
    if (st != NPU_ST_DONE)  fail(3);
    if (check_layer(IN1, W1, B1, OUT1, 6u, 6u, 1u, 8u, 7u, 1u) != 0u) fail(4);
    DBG_LED = 0x00Fu;

    /* 5-8: layer 2 reads the layer 1 output directly (NHWC chaining) */
    st = npu_run(OUT1, W2, B2, OUT2, 4u, 4u, 8u, 8u, 8u, 0u);
    if (st == 0xFFFFFFFFu) fail(5);
    if (st != NPU_ST_DONE)  fail(6);
    if (check_layer(OUT1, W2, B2, OUT2, 4u, 4u, 8u, 8u, 8u, 0u) != 0u) fail(7);
    if (((volatile uint32_t *)GUARD)[0] != 0xC3C3C3C3u) fail(8);
    if (((volatile uint32_t *)GUARD)[1] != 0x3C3C3C3Cu) fail(8);
    DBG_LED = 0x01Fu;

    /* 9: the cycle counter is plausible: at least one clock per tap */
    if (NPU_CYCLES < 2u * 2u * 72u) fail(9);
    DBG_LED = 0x03Fu;

    /* 10: a bad configuration (cout not a multiple of the lanes) is rejected */
    st = npu_run(IN1, W1, B1, OUT1, 6u, 6u, 1u, 4u, 7u, 1u);
    if (st != (NPU_ST_DONE | NPU_ST_ERR)) fail(10);

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x07Fu;
    for (;;);
}