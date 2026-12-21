/* NEXA-SoC | test_vision.c | Vision accelerator integration test:
   1) Identification (VISION_INFO) & bad-config rejection (no bus_err).
   2) Optical Flow (SAD block matching) on synthetic 20x16 frames in SRAM.
   3) Combined Flow + Marker (MODE=2) + PLIC source 11 claim/complete.
   4) Direct PicoRV32 IRQ 10 interrupt handler test.
   5) End-to-end Cam down (cam1) -> ISP -> DMA -> SRAM -> Vision Marker detector.
   PASS -> 0x600D600D, FAIL -> 0xDEAD00xx. */
#include "nexa_map.h"
#include "nexa_vision_drv.h"

#define PREV_BUF  (SRAM_BASE + 0x5000u)
#define CUR_BUF   (SRAM_BASE + 0x6000u)
#define CAM1_BUF  (SRAM_BASE + 0x7000u)
#define IRQ_VIS   10u

extern uint32_t irq_setmask(uint32_t mask);

static volatile uint32_t vis_irq_cnt;

void irq_handler(uint32_t pending)
{
    if (pending & (1u << IRQ_VIS)) {
        if (VISION_STATUS & (VISION_ST_DONE | VISION_ST_ERR)) {
            VISION_STATUS = VISION_ST_DONE | VISION_ST_ERR;
            vis_irq_cnt++;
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

static uint8_t tex(int32_t x, int32_t y)
{
    uint32_t v = ((uint32_t)(x * 29) ^ (uint32_t)(y * 53)) +
                 (uint32_t)(x * y * 7) + (uint32_t)(x * x * 3);
    return (uint8_t)(v & 0x7Fu);
}

static uint32_t vision_wait(void)
{
    uint32_t t = 500000u, st;
    while (!(VISION_STATUS & VISION_ST_DONE) && --t);
    if (t == 0u) return 0xFFFFFFFFu;
    st = VISION_STATUS;
    VISION_STATUS = VISION_ST_DONE | VISION_ST_ERR;
    return st;
}

int main(void)
{
    uint32_t st, x, y, t, old_mask;
    int16_t dx, dy;

    DBG_HEX = 0x00000000u;
    DBG_LED = 0x001u;
    vis_irq_cnt = 0u;

    /* 1: identification (v2.0: caps=0xF, MAX_SR=6, MAX_PH=16, MAX_PW=16) */
    if (VISION_INFO != 0x2F061010u) fail(1);
    DBG_LED = 0x003u;

    /* 2: bad config rejected cleanly (zero bus errors) */
    VISION_PREV_ADDR = PREV_BUF;
    VISION_CUR_ADDR  = CUR_BUF + 1u; /* unaligned */
    VISION_FRAME_DIM = VISION_DIMS(16u, 16u);
    VISION_FLOW_ROI  = VISION_ROI(4u, 4u);
    VISION_FLOW_CFG  = VISION_FCFG(6u, 6u, 2u);
    VISION_CTRL      = VISION_MODE_FLOW | VISION_CTRL_START;
    st = vision_wait();
    if ((st & (VISION_ST_DONE | VISION_ST_ERR)) != (VISION_ST_DONE | VISION_ST_ERR)) fail(2);
    DBG_LED = 0x007u;

    /* 3: optical flow on shifted textured frames (dx = +2, dy = -2, interior to SR=3) */
    for (y = 0; y < 16u; y++) {
        for (x = 0; x < 20u; x++) {
            REG8(PREV_BUF + y * 20u + x) = tex((int32_t)x, (int32_t)y);
            REG8(CUR_BUF  + y * 20u + x) = tex((int32_t)x + 2, (int32_t)y - 2);
        }
    }
    VISION_PREV_ADDR = PREV_BUF;
    VISION_CUR_ADDR  = CUR_BUF;
    VISION_FRAME_DIM = VISION_DIMS(20u, 16u);
    VISION_FLOW_ROI  = VISION_ROI(7u, 5u);  /* unaligned X=7 tests byte unpacker */
    VISION_FLOW_CFG  = VISION_FCFG(6u, 6u, 3u);
    VISION_CTRL      = VISION_MODE_FLOW | VISION_CTRL_START;
    st = vision_wait();
    if ((st & 0x7Fu) != (VISION_ST_DONE | VISION_ST_FLOW_OK | VISION_ST_SUBX_OK | VISION_ST_SUBY_OK)) fail(3);
    dx = (int16_t)(VISION_FLOW_RES & 0xFFFFu);
    dy = (int16_t)(VISION_FLOW_RES >> 16);
    if (dx != 2 || dy != -2 || VISION_FLOW_SAD != 0u) fail(4);
    {
        int16_t sdx = (int16_t)(VISION_FLOW_SUB & 0xFFFFu);
        int16_t sdy = (int16_t)(VISION_FLOW_SUB >> 16);
        if (sdx < 24 || sdx > 40 || sdy < -40 || sdy > -24) fail(21);
    }
    DBG_LED = 0x00Fu;

    /* 4: combined MODE=2 (Flow + Marker) + PLIC source 11 verification */
    /* Place bright beacon 4x4 at x=[2..5], y=[11..14] (outside flow ROI) -> cent (3, 12), area 16 */
    for (y = 11u; y <= 14u; y++)
        for (x = 2u; x <= 5u; x++)
            REG8(CUR_BUF + y * 20u + x) = 250u;

    PLIC_PRIORITY(PLIC_SRC_VISION) = 4u;
    PLIC_THRESHOLD(0) = 0u;
    PLIC_IE0(0)       = (1u << PLIC_SRC_VISION);

    VISION_MARKER_CFG = VISION_MCFG(240u, 1u, 10u);
    VISION_CTRL       = VISION_MODE_BOTH | VISION_CTRL_IRQ | VISION_CTRL_START;
    t = 500000u;
    while (!(VISION_STATUS & VISION_ST_DONE) && --t);
    if (t == 0u) fail(5);
    if ((VISION_STATUS & 0x1Fu) != (VISION_ST_DONE | VISION_ST_FLOW_OK | VISION_ST_MRK_FOUND)) fail(6);
    if (PLIC_CLAIM(0) != PLIC_SRC_VISION) fail(7);
    VISION_STATUS = VISION_ST_DONE | VISION_ST_ERR;
    PLIC_COMPLETE(0) = PLIC_SRC_VISION;
    if (PLIC_CLAIM(0) != 0u) fail(8);
    if (VISION_MARKER_AREA != 16u) fail(9);
    if (VISION_MARKER_CENT != ((12u << 16) | 3u)) fail(10);
    if (VISION_MARKER_BBOX_X != ((5u << 16) | 2u)) fail(11);
    if (VISION_MARKER_BBOX_Y != ((14u << 16) | 11u)) fail(12);
    DBG_LED = 0x01Fu;

    /* 5: direct PicoRV32 IRQ 10 delivery */
    PLIC_IE0(0) = 0u;
    old_mask = irq_setmask(~(1u << IRQ_VIS));
    VISION_CTRL = VISION_MODE_MARKER | VISION_CTRL_IRQ | VISION_CTRL_START;
    t = 500000u;
    while (vis_irq_cnt == 0u && --t);
    irq_setmask(old_mask);
    if (t == 0u || vis_irq_cnt != 1u) fail(13);
    DBG_LED = 0x03Fu;

    /* 6: End-to-end Cam down (cam1, 8x6) -> ISP (1:1) -> DMA -> SRAM -> Vision Marker */
    CAM1_CTRL  = 0u;
    CAM1_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    ISP_CTRL   = 0u;
    ISP_STATUS = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;
    ISP_IN_DIM = (6u << 16) | 8u;
    ISP_CROP   = 0u;
    ISP_OUT_DIM = (6u << 16) | 8u;
    ISP_SCALE  = (1u << 8) | 1u;
    ISP_CTRL   = ISP_CTRL_EN | ISP_CTRL_SEL; /* select camera 1 (down) */
    t = 10000u;
    while (!(ISP_STATUS & ISP_ST_READY) && --t);
    if (t == 0u) fail(14);

    DMA_DST  = CAM1_BUF;
    DMA_LEN  = 48u;
    DMA_CTRL = DMA_CTRL_STREAM | DMA_CTRL_START;
    CAM1_CTRL = CAM_CTRL_EN | CAM_CTRL_SRC;

    t = 500000u;
    while (!(DMA_STATUS & DMA_ST_DONE) && --t);
    if (t == 0u || (DMA_STATUS & DMA_ST_ERR)) fail(15);
    DMA_STATUS  = DMA_ST_DONE | DMA_ST_ERR;
    ISP_STATUS  = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;
    CAM1_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;

    /* cam1 pattern: pix(x,y) = x + y. Dark threshold <= 3 matches 10 pixels, cent (1,1), bbox [0..3]x[0..3] */
    VISION_CUR_ADDR   = CAM1_BUF;
    VISION_FRAME_DIM  = VISION_DIMS(8u, 6u);
    VISION_MARKER_CFG = VISION_MCFG(3u, 0u, 8u);
    VISION_CTRL       = VISION_MODE_MARKER | VISION_CTRL_START;
    st = vision_wait();
    if ((st & 0x1Fu) != (VISION_ST_DONE | VISION_ST_MRK_FOUND)) fail(16);
    if (VISION_MARKER_AREA != 10u) fail(17);
    if (VISION_MARKER_CENT != ((1u << 16) | 1u)) fail(18);
    if (VISION_MARKER_BBOX_X != ((3u << 16) | 0u)) fail(19);
    if (VISION_MARKER_BBOX_Y != ((3u << 16) | 0u)) fail(20);
    if (VISION_MARKER_STAT != ((3u << 8) | 0u)) fail(22);

    /* 7: Marker ROI window + band-pass threshold on cam1 frame */
    VISION_MARKER_ROI_XY = VISION_ROI(1u, 1u);
    VISION_MARKER_ROI_WH = VISION_DIMS(4u, 3u);
    VISION_MARKER_CFG2   = 4u;
    VISION_MARKER_CFG    = VISION_MCFG_BAND(2u, 4u); /* pix in [2..4] inside x=[1..4], y=[1..3] */
    VISION_CTRL          = VISION_MODE_MARKER | VISION_CTRL_START;
    st = vision_wait();
    if ((st & 0x1Fu) != (VISION_ST_DONE | VISION_ST_MRK_FOUND)) fail(23);
    if (VISION_MARKER_AREA != 6u) fail(24);
    if (VISION_MARKER_STAT != ((4u << 8) | 2u)) fail(25);

    /* 8: Phase-switched UAV pipeline driver test (CRUISE cam0 -> switch -> LANDING cam1) */
    {
        uav_vis_ctx_t vctx;
        uint32_t f_addr;
        int rc;

        uav_vis_init(&vctx, PREV_BUF, CAM1_BUF);

        /* Phase A: CRUISE (Cam front 16x12 -> ISP 2x2 INT8 -> 8x6 -> DMA, Cam1 off) */
        if (!uav_enter_cruise(&vctx, 16u, 12u, 0u, 0u, 8u, 6u, 2u, 2u, 0u)) fail(26);
        f_addr = uav_capture_kick(&vctx, 0u);
        if (CAM1_CTRL & CAM_CTRL_EN) fail(27); /* Cam down remains disabled */
        t = 500000u;
        do { rc = uav_capture_poll(&vctx); } while (rc == 0 && --t);
        if (rc != 1 || REG8(f_addr) == 0u) fail(28); /* pixel(0,0) avg signed -> 0x81 != 0 */

        /* Phase B: LANDING (quiesces Cam front, enables Cam down 8x6 -> ping-pong -> Vision BOTH) */
        VISION_MARKER_ROI_XY = 0u;
        VISION_MARKER_ROI_WH = 0u;
        VISION_MARKER_CFG2   = 0u;
        if (!uav_enter_landing(&vctx, 8u, 6u, 0u, 0u, 8u, 6u, 1u, 1u, 0u)) fail(29);
        if (CAM_CTRL & CAM_CTRL_EN) fail(30); /* Cam front disabled */

        /* Capture 2 frames from Cam1 into ping-pong buffers while CPU stays free */
        uav_capture_kick(&vctx, 0u);
        t = 500000u;
        do { rc = uav_capture_poll(&vctx); } while (rc == 0 && --t);
        if (rc != 1) fail(31);

        uav_capture_kick(&vctx, 0u);
        t = 500000u;
        do { rc = uav_capture_poll(&vctx); } while (rc == 0 && --t);
        if (rc != 1) fail(32);

        uav_landing_vision_kick(&vctx, 8u, 6u, VISION_ROI(2u, 1u),
                                VISION_FCFG(4u, 4u, 1u), VISION_MCFG(3u, 0u, 8u), 0u);
        st = vision_wait();
        if ((st & 0x1Fu) != (VISION_ST_DONE | VISION_ST_FLOW_OK | VISION_ST_MRK_FOUND)) fail(33);
        if (VISION_FLOW_RES != 0u || VISION_MARKER_AREA != 10u) fail(34);
    }

    DBG_HEX = 0x0D600Du;
    DBG_LED = 0x3FFu;
    RESULT  = PASS_CODE;
    for (;;);
}
