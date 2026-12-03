/* NEXA-SoC | test_isp.c | cameras -> ISP -> DMA -> SRAM, seven ISP cases + interrupt.
   Cameras are the on-chip DVP pattern generators: camera 0 (front) 16 x 12, camera 1
   (down) 8 x 6, RAW8, pixel(x, y) = (x + y) & 0xFF. The CPU computes the expected output
   of the ISP (crop + box average, optional signed output) and compares every word in SRAM.
     case 1-4 : camera 0 : identity / 4x4 box signed / crop + 3x2 box / odd pixel count
     case 5-6 : camera 1 selected with ISP_CTRL_SEL (the camera 0 stream must be drained)
     case 7   : camera 0 again, but the end of the frame is signalled by the ISP interrupt
                (PicoRV32 IRQ 7): the handler clears the ISP flags, and a long computation
                running in the main program must give the same result with and without the
                interrupt (registers saved and restored correctly)
   Progress on LEDs, result on HEX (PASS -> 0D600D, FAIL -> DEAD00xx, xx = case * 10 + step;
   steps: 1 ISP setup, 2 DMA timeout, 3 DMA error, 4 DMA byte count, 5 ISP DONE timeout (case 7:
   no interrupt), 6 ISP CFG_ERR/SHORT (case 7: never), 7 data differs, 8 interrupt count != 1,
   9 main-program result changed by the interrupt).
   Registers and addresses come from common/nexa_map.h. */
#include "nexa_map.h"
#include "nexa_isp.h"

#define BUF       (SRAM_BASE + 0x6000u)
#define IRQ_ISP   7u

extern uint32_t irq_setmask(uint32_t mask);     /* start.S: 1 = masked, returns the old mask */

static volatile uint32_t irq_count;             /* interrupts that found an ISP flag set (real events) */
static volatile uint32_t irq_calls;             /* every entry into the handler (diagnostic); no initialiser */

/* called by irq_entry in start.S with the bit mask of the pending IRQ lines.
   PicoRV32 latches the IRQ lines and the ISP line is still high when the handler
   starts, so a stale second interrupt can follow: only count it when a flag is set. */
void irq_handler(uint32_t pending)
{
    irq_calls++;
    if (pending & (1u << IRQ_ISP)) {
        if (ISP_STATUS & (ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT)) {   /* a real event */
            ISP_STATUS = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;       /* clear the source */
            irq_count++;
        }
    }
}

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

/* a computation whose result depends on every register being preserved */
static uint32_t work(uint32_t n)
{
    uint32_t x = 12345u, acc = 0u, i;
    for (i = 0; i < n; i++) {
        x   = x * 1664525u + 1013904223u;
        acc = (acc ^ (x >> 11)) + (acc << 3) + i;
    }
    return acc;
}

/* one camera frame through the ISP into SRAM; returns 0 when everything matched,
   otherwise the failing step (1..9).
   cam : 0 front (16 x 12), 1 down (8 x 6)      irq : 1 = use the ISP interrupt */
static uint32_t run_case(uint32_t cam, uint32_t x0, uint32_t y0, uint32_t wo, uint32_t ho,
                         uint32_t sx, uint32_t sy, uint32_t sgn, uint32_t irq)
{
    uint32_t fw = cam ? 8u : 16u, fh = cam ? 6u : 12u;
    uint32_t npx = wo * ho, nw = (npx + 3u) / 4u, w, k, t, word, i, j, c1 = 0u, c2 = 0u;
    uint32_t flags = (sgn ? ISP_CTRL_SIGNED : 0u) | (cam ? ISP_CTRL_SEL : 0u)
                   | (irq ? ISP_CTRL_IRQ : 0u);

    irq_count = 0u;
    irq_calls = 0u;
    if (irq) irq_setmask(~(1u << IRQ_ISP));                 /* unmask IRQ 7 only */

    if (!isp_setup(fw, fh, x0, y0, wo, ho, sx, sy, flags)) { irq_setmask(~0u); return 1; }

    DMA_DST  = BUF;
    DMA_LEN  = nw * 4u;
    DMA_CTRL = DMA_CTRL_STREAM | DMA_CTRL_START;            /* DMA waits for the ISP words */
    if (cam) CAM1_CTRL = CAM_CTRL_EN | CAM_CTRL_SRC;        /* one camera frame -> ISP */
    else     CAM_CTRL  = CAM_CTRL_EN | CAM_CTRL_SRC;

    if (irq) c1 = work(2000u);                              /* the interrupt arrives in here */

    t = 800000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    if (t == 0u)                          { irq_setmask(~0u); return 2; }
    if (DMA_STATUS & DMA_ST_ERR)          { irq_setmask(~0u); return 3; }
    if (DMA_XFER != nw * 4u)              { irq_setmask(~0u); return 4; }

    if (irq) {
        t = 20000u;
        while (irq_count == 0u && --t);
        if (irq_count == 0u)              { irq_setmask(~0u); return 5; }
        c2 = work(2000u);                                   /* same work, no interrupt now */
        if (irq_count != 1u)              { irq_setmask(~0u); return 8; }
        if (c1 != c2)                     { irq_setmask(~0u); return 9; }
        irq_setmask(~0u);                                   /* all IRQs masked again */
    } else {
        t = 20000u;
        while (!(ISP_STATUS & ISP_ST_DONE) && --t);
        if (t == 0u)                      return 5;
        if (ISP_STATUS & (ISP_ST_CFGERR | ISP_ST_SHORT)) return 6;
    }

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

    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;                  /* clean up for the next case */
    ISP_STATUS = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;
    CAM_STATUS  = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    CAM1_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    return 0;
}

int main(void)
{
    uint32_t r;

    irq_count = 0u;
    irq_calls = 0u;
    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;

    if ((ISP_INFO & 0xFFu) != 1u)         fail(1);
    if ((CAM_INFO  & 0xFFFFu) != 0x0006u) fail(2);
    if ((CAM1_INFO & 0xFFFFu) != 0x0006u) fail(3);
    DBG_LED = 0x003u;

    /* cases 1-4: camera 0 (front) */
    r = run_case(0u, 0u, 0u, 16u, 12u, 1u, 1u, 0u, 0u);     /* identity: no pixel may change */
    if (r) fail(10u + r);
    DBG_LED = 0x007u;
    r = run_case(0u, 0u, 0u, 4u, 3u, 4u, 4u, 1u, 0u);       /* 4x4 box, signed (for the NPU) */
    if (r) fail(20u + r);
    DBG_LED = 0x00Fu;
    r = run_case(0u, 1u, 2u, 5u, 4u, 3u, 2u, 0u, 0u);       /* crop (1,2), 3x2 box -> 5x4 */
    if (r) fail(30u + r);
    DBG_LED = 0x01Fu;
    r = run_case(0u, 0u, 0u, 3u, 3u, 5u, 4u, 0u, 0u);       /* 9 pixels: last word padded */
    if (r) fail(40u + r);
    DBG_LED = 0x03Fu;

    /* cases 5-6: camera 1 (down) selected through the ISP */
    r = run_case(1u, 0u, 0u, 4u, 3u, 2u, 2u, 0u, 0u);       /* 8x6 -> 4x3, 2x2 box */
    if (r) fail(50u + r);
    DBG_LED = 0x07Fu;
    r = run_case(1u, 1u, 0u, 3u, 3u, 2u, 2u, 1u, 0u);       /* crop x=1, 3x3 signed (odd count) */
    if (r) fail(60u + r);
    DBG_LED = 0x0FFu;

    /* case 7: camera 0 with the end of the frame signalled by IRQ 7 */
    r = run_case(0u, 0u, 0u, 4u, 3u, 4u, 4u, 0u, 1u);
    if (r) fail(((irq_calls & 0xFu) << 8) | (70u + r));
    DBG_LED = 0x1FFu;

    RESULT  = PASS_CODE;
    DBG_HEX = PASS_CODE;
    DBG_LED = 0x3FFu;
    for (;;);
}