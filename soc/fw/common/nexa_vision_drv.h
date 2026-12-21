/*==============================================================================
 *  NEXA-SoC | UAV AI System-on-Chip
 *------------------------------------------------------------------------------
 *  File        : nexa_vision_drv.h
 *  Module      : (firmware task/phase driver for Cam0/Cam1 + ISP + DMA + Acc)
 *  Description : Lightweight, non-blocking UAV vision pipeline driver tailored
 *                for phase-switched scheduling:
 *                  - UAV_PHASE_CRUISE  : Cam0 (front) -> ISP (INT8) -> DMA -> NPU
 *                                        (Cam1 disabled / quiesced)
 *                  - UAV_PHASE_LANDING : Cam1 (down)  -> ISP (U8)   -> DMA ->
 *                                        Vision acc (Flow + Marker)
 *                                        (Cam0 disabled / quiesced)
 *                Also provides non-blocking kick/poll helpers and ping-pong
 *                buffer management so an RTOS or cooperative scheduler can
 *                run flight-control tasks (PID / Mixer) while hardware runs.
 *  Version     : 1.0
 *============================================================================*/
#ifndef NEXA_VISION_DRV_H
#define NEXA_VISION_DRV_H

#include "nexa_map.h"
#include "nexa_isp.h"

#define UAV_PHASE_NONE      0u
#define UAV_PHASE_CRUISE    1u   /* Cam front (cam0) -> ISP (INT8) -> NPU */
#define UAV_PHASE_LANDING   2u   /* Cam down  (cam1) -> ISP (U8)   -> Vision acc */

typedef struct {
    uint32_t phase;              /* active UAV_PHASE_* */
    uint32_t buf[2];             /* ping-pong frame buffers in SRAM/DDR */
    uint32_t cur_idx;            /* index of latest captured frame (0 or 1) */
    uint32_t frame_bytes;        /* expected DMA bytes per ISP output frame */
    uint32_t has_prev;           /* 1 once >= 2 frames captured in LANDING */
} uav_vis_ctx_t;

static inline void uav_vis_init(uav_vis_ctx_t *ctx, uint32_t buf0, uint32_t buf1)
{
    ctx->phase       = UAV_PHASE_NONE;
    ctx->buf[0]      = buf0;
    ctx->buf[1]      = buf1;
    ctx->cur_idx     = 0u;
    ctx->frame_bytes = 0u;
    ctx->has_prev    = 0u;
}

/* Quiesce one camera interface cleanly: clear EN, wait idle, drain FIFO, clear flags. */
static inline int uav_cam_quiesce(uint32_t cam_id)
{
    volatile uint32_t *ctrl   = (cam_id == 0u) ? &CAM_CTRL   : &CAM1_CTRL;
    volatile uint32_t *status = (cam_id == 0u) ? &CAM_STATUS : &CAM1_STATUS;
    volatile uint32_t *data   = (cam_id == 0u) ? &CAM_DATA   : &CAM1_DATA;
    uint32_t t = 100000u;

    *ctrl = 0u; /* EN=0, SRC=0 */
    while ((*status & CAM_ST_BUSY) && --t);
    if (t == 0u) return 0;

    t = 1024u;
    while ((*status & CAM_ST_VALID) && --t) {
        (void)*data;
    }
    *status = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    return 1;
}

/* Wait for any in-flight ISP/DMA transfer to finish cleanly before switching phases. */
static inline int uav_pipeline_quiesce(void)
{
    uint32_t t = 200000u;
    while (((ISP_STATUS & 0x01u) || (DMA_STATUS & DMA_ST_BUSY)) && --t);
    if (t == 0u) return 0;
    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    ISP_STATUS = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;
    return 1;
}

/* Enter CRUISE phase: quiesce Cam1, configure ISP for Cam0 (front -> INT8 for NPU). */
static inline int uav_enter_cruise(uav_vis_ctx_t *ctx,
                                   uint32_t w_in, uint32_t h_in,
                                   uint32_t x0, uint32_t y0,
                                   uint32_t w_out, uint32_t h_out,
                                   uint32_t sx, uint32_t sy,
                                   uint32_t extra_isp_flags)
{
    if (!uav_pipeline_quiesce()) return 0;
    if (!uav_cam_quiesce(1u))    return 0; /* shut down down-cam */
    if (!uav_cam_quiesce(0u))    return 0;

    if (!isp_setup(w_in, h_in, x0, y0, w_out, h_out, sx, sy,
                   ISP_CTRL_SIGNED | extra_isp_flags)) {
        return 0;
    }
    ctx->phase       = UAV_PHASE_CRUISE;
    ctx->frame_bytes = w_out * h_out;
    ctx->has_prev    = 0u;
    return 1;
}

/* Enter LANDING phase: shut down Cam0 (front), configure ISP for Cam1 (down -> U8). */
static inline int uav_enter_landing(uav_vis_ctx_t *ctx,
                                    uint32_t w_in, uint32_t h_in,
                                    uint32_t x0, uint32_t y0,
                                    uint32_t w_out, uint32_t h_out,
                                    uint32_t sx, uint32_t sy,
                                    uint32_t extra_isp_flags)
{
    if (!uav_pipeline_quiesce()) return 0;
    if (!uav_cam_quiesce(0u))    return 0; /* shut down front-cam */
    if (!uav_cam_quiesce(1u))    return 0;

    if (!isp_setup(w_in, h_in, x0, y0, w_out, h_out, sx, sy,
                   ISP_CTRL_SEL | extra_isp_flags)) {
        return 0;
    }
    ctx->phase       = UAV_PHASE_LANDING;
    ctx->frame_bytes = w_out * h_out;
    ctx->cur_idx     = 0u;
    ctx->has_prev    = 0u;
    return 1;
}

/* Non-blocking kick: arms DMA stream + single-shot capture on active phase camera.
   Returns destination SRAM address where the frame will land. */
static inline uint32_t uav_capture_kick(uav_vis_ctx_t *ctx, uint32_t irq_en)
{
    uint32_t next_idx = ctx->cur_idx ^ 1u;
    uint32_t dst      = ctx->buf[next_idx];
    uint32_t dma_irq  = irq_en ? DMA_CTRL_IRQ : 0u;

    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    ISP_STATUS = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;
    DMA_DST    = dst;
    DMA_LEN    = ctx->frame_bytes;
    DMA_CTRL   = DMA_CTRL_STREAM | dma_irq | DMA_CTRL_START;

    if (ctx->phase == UAV_PHASE_LANDING) {
        CAM1_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
        CAM1_CTRL   = CAM_CTRL_EN | CAM_CTRL_SRC;
    } else {
        CAM_STATUS  = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
        CAM_CTRL    = CAM_CTRL_EN | CAM_CTRL_SRC;
    }
    ctx->cur_idx = next_idx;
    return dst;
}

/* Non-blocking completion check for DMA + ISP frame transfer.
   Returns: 0 = still busy, 1 = complete OK, -1 = DMA/ISP error. */
static inline int uav_capture_poll(uav_vis_ctx_t *ctx)
{
    uint32_t dst = DMA_STATUS;
    uint32_t ist = ISP_STATUS;
    if (!(dst & DMA_ST_DONE)) return 0;
    if (!(ist & ISP_ST_DONE)) return 0;

    DMA_STATUS = DMA_ST_DONE | DMA_ST_ERR;
    ISP_STATUS = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;
    if (ctx->phase == UAV_PHASE_LANDING) CAM1_STATUS = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;
    else                                 CAM_STATUS  = CAM_ST_DONE | CAM_ST_OVF | CAM_ST_SIZE;

    if ((dst & DMA_ST_ERR) || (ist & (ISP_ST_CFGERR | ISP_ST_SHORT))) return -1;
    if (ctx->phase == UAV_PHASE_LANDING && ctx->has_prev < 2u) ctx->has_prev++;
    return 1;
}

static inline uint32_t uav_cur_frame(const uav_vis_ctx_t *ctx)
{
    return ctx->buf[ctx->cur_idx];
}

static inline uint32_t uav_prev_frame(const uav_vis_ctx_t *ctx)
{
    return ctx->buf[ctx->cur_idx ^ 1u];
}

/* Non-blocking kick of Vision acc in LANDING phase:
   uses MODE_BOTH once >= 2 frames exist in ping-pong buffers, else MODE_MARKER. */
static inline void uav_landing_vision_kick(const uav_vis_ctx_t *ctx,
                                           uint32_t w, uint32_t h,
                                           uint32_t flow_roi, uint32_t flow_cfg,
                                           uint32_t marker_cfg, uint32_t irq_en)
{
    uint32_t mode = (ctx->has_prev >= 2u) ? VISION_MODE_BOTH : VISION_MODE_MARKER;
    uint32_t irq  = irq_en ? VISION_CTRL_IRQ : 0u;

    VISION_STATUS     = VISION_ST_DONE | VISION_ST_ERR;
    VISION_PREV_ADDR  = uav_prev_frame(ctx);
    VISION_CUR_ADDR   = uav_cur_frame(ctx);
    VISION_FRAME_DIM  = VISION_DIMS(w, h);
    VISION_FLOW_ROI   = flow_roi;
    VISION_FLOW_CFG   = flow_cfg;
    VISION_MARKER_CFG = marker_cfg;
    VISION_CTRL       = mode | irq | VISION_CTRL_START;
}

#endif /* NEXA_VISION_DRV_H */
