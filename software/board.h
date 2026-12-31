/* SPDX-License-Identifier: MIT */
#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>
#include <stddef.h>
#include "io.h"
#include "system.h"
#define JTAG_UART_BASE 0x00040000u
#define LED_BASE      0x00041000u
#define I2C_BASE      0x00042000u
#define STATUS_BASE   0x00043000u
#define FB_CTRL_BASE  0x00044000u
#define CAM_I2C_BASE  0x00046000u
#define CAM_CTRL_BASE 0x00047000u
#define LPDDR2_BASE   0x10000000u
#define LPDDR2_SIZE   (128u * 1024u * 1024u)
#define FB0_BASE      LPDDR2_BASE
#define FB1_BASE      (LPDDR2_BASE + 0x00200000u)
#define FB2_BASE      (LPDDR2_BASE + 0x00400000u)
#define N_SURF 3
#define SURF_STRIDE 0x00200000u
static inline uint32_t surf_base(int idx)
{
    return LPDDR2_BASE + (uint32_t)idx * SURF_STRIDE;
}
static inline int base_idx(uint32_t base)
{
    return (int)((base - LPDDR2_BASE) / SURF_STRIDE);
}

/* Capture frame rate selected at build time (30 or 60); runtime
 * switching over JTAG UART ('3'/'6'/'t') overrides it.  Display
 * stays HDMI 720p60 either way.  See README. */
#ifndef CAPTURE_FPS_DEFAULT
#define CAPTURE_FPS_DEFAULT 60
#endif

#define H_ACTIVE 1280
#define V_ACTIVE 720
#define STRIDE_PIX H_ACTIVE

/* cam_capture register offsets (bytes) */
#define CAM_CTRL        0
#define CAM_BUF0        4
#define CAM_BUF1        8
#define CAM_STATUS      12
#define CAM_FRAME_CNT   16
#define CAM_LINES_LOW   20
#define CAM_LINES_HIGH  24
#define CAM_BYTES_LINE  28
#define CAM_PIX_LINE    32
#define CAM_PCLK_FRAME  36
#define CAM_SYS_CYCLES  40
#define CAM_COMPLETED   44
#define CAM_FIFO_MAX    48
/* v2 cam_capture registers */
#define CAM_BUF2        64
#define CAM_WR_SHADOW   68
#define CAM_WR_ACTIVE   72
#define CAM_IRQ_STATUS  76
#define CAM_IRQ_ENABLE  80
#define CAM_CONFLICT    84
#define CAM_WR_STATUS   88
#define CAM_IRQ_CNT     92
#define CAM_SHADOW_APPLY 96
#define CAM_SHADOW_LATE 100
#define CAM_REUSE_FB    104
/* RAW8 color pipeline + frame statistics (cam_capture regs 27-35) */
#define CAM_WB          108
#define CAM_CCM0        112
#define CAM_CCM1        116
#define CAM_CCM2        120
#define CAM_COLOR_CTRL  124
#define CAM_PCLK_FRAME2 128
#define CAM_PIX_FRAME   132
#define CAM_BYTES_FRAME 136
#define CAM_LINES_FRAME 140
/* v2 fb_reader registers */
#define FB_CTRL         0
#define FB_RD_SHADOW    4
#define FB_FRAME_CNT    8
#define FB_UNDERFLOW    12
#define FB_STRIDE       16
#define FB_ACTIVE_BASE  20
#define FB_IRQ_STATUS   24
#define FB_IRQ_ENABLE   28
#define FB_CONFLICT     32
#define FB_SWAP_CNT     36
#define FB_REPEAT_CNT   40
#define FB_WR_STATUS    44
#define FB_VSYNC_IRQS   56
#define FB_RD_STATUS    64
#define FB_OSD_CTRL     104  /* reg26 [0]=enable */
#define FB_OSD_CAM_X10  108  /* reg27 sensor fps x10 */
#define FB_OSD_EFF_X10  112  /* reg28 effective fps x10 */
#define FB_FETCH_STATE  116  /* reg29 cancel/req/discard/inflight/fifo */
#define FB_FETCH_DIAG   120  /* reg30 watchdog/stray/drop counters */
#define FB_DISCARD_STAT 124  /* reg31 max discard / discard frames */

#define IRQ_FB_VSYNC    3   /* create_qsys.tcl */
#define IRQ_CAM_CAPTURE 4

#endif
