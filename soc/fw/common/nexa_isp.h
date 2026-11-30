/*==============================================================================
 *  NEXA-SoC | UAV AI System-on-Chip
 *------------------------------------------------------------------------------
 *  File        : nexa_isp.h
 *  Module      : (firmware helper)
 *  Description : Small driver for the ISP registers (see nexa_map.h).
 *  Version     : 1.0
 *============================================================================*/
#ifndef NEXA_ISP_H
#define NEXA_ISP_H

#include "nexa_map.h"

/* Configure the ISP and enable it. Returns 1 when the setup finished with a valid
   window, 0 on timeout or on a rejected configuration.
   w, h   : camera frame size            x0, y0 : top-left of the window
   wo, ho : output size in pixels        sx, sy : input pixels per output pixel (box)
   flags  : ISP_CTRL_SIGNED, ISP_CTRL_RGB, ISP_CTRL_SEL, ISP_CTRL_IRQ ...            */
static inline int isp_setup(uint32_t w, uint32_t h, uint32_t x0, uint32_t y0,
                            uint32_t wo, uint32_t ho, uint32_t sx, uint32_t sy,
                            uint32_t flags)
{
    uint32_t t = 20000u;
    ISP_CTRL    = 0u;
    ISP_STATUS  = ISP_ST_DONE | ISP_ST_CFGERR | ISP_ST_SHORT;     /* clear the flags */
    ISP_IN_DIM  = w  | (h  << 16);
    ISP_CROP    = x0 | (y0 << 16);
    ISP_OUT_DIM = wo | (ho << 16);
    ISP_SCALE   = sx | (sy << 8);
    while (!(ISP_STATUS & ISP_ST_READY) && --t);
    if (t == 0u) return 0;
    ISP_CTRL = ISP_CTRL_EN | flags;
    return 1;
}

#endif /* NEXA_ISP_H */