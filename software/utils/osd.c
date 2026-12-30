/* SPDX-License-Identifier: MIT */
#include "osd.h"
#include "../board.h"

/* FPS OSD update (display-side overlay in fb_reader).
 * CAM: sensor fps from CAM_SYS_CYCLES (100 MHz cycles per frame).
 * EFF: effective display-update fps = swap delta over the interval,
 * normalised by display frame delta (59.93 Hz), so it reflects
 * quality-gate drops.  Called about once per second from main loop. */
static uint32_t osd_pack_bcd(uint32_t x10)
{
    if (x10 > 999) x10 = 999;
    return ((x10 / 100) << 8) | (((x10 / 10) % 10) << 4) | (x10 % 10);
}
void osd_update(void)
{
    static uint32_t prev_swap, prev_frames;
    static int primed;
    uint32_t sys_cycles = IORD_32DIRECT(CAM_CTRL_BASE, CAM_SYS_CYCLES);
    uint32_t cam_x10 = sys_cycles ?
        (uint32_t)(1000000000ull / sys_cycles) : 0;
    uint32_t swap = IORD_32DIRECT(FB_CTRL_BASE, FB_SWAP_CNT);
    uint32_t frames = IORD_32DIRECT(FB_CTRL_BASE, FB_FRAME_CNT);
    uint32_t eff_x10 = 0;
    if (primed && frames != prev_frames)
        eff_x10 = (uint32_t)(((uint64_t)(swap - prev_swap) * 5993u) /
                             ((frames - prev_frames) * 10u));
    prev_swap = swap; prev_frames = frames; primed = 1;
    IOWR_32DIRECT(FB_CTRL_BASE, FB_OSD_CAM_X10, osd_pack_bcd(cam_x10));
    IOWR_32DIRECT(FB_CTRL_BASE, FB_OSD_EFF_X10, osd_pack_bcd(eff_x10));
    IOWR_32DIRECT(FB_CTRL_BASE, FB_OSD_CTRL, 0x1u);
}

