/* SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This file contains the OV5640 sensor initialization register table
 * derived from the Linux kernel driver drivers/media/i2c/ov5640.c
 * (GPL-2.0-or-later). See NOTICE and LICENSES/GPL-2.0-or-later.txt.
 * The rest of this repository is MIT-licensed; see LICENSE.
 */
/*
 * OV5640 (DVP) -> LPDDR2 triple-buffer framebuffer -> HDMI 480p v2
 * on EK-10M50F484 (MAX 10 + Nios V/m)
 *
 * v1 used a HW double buffer: cam_capture swapped the write surface
 * and published completed_base, which fb_reader latched at frame
 * start. While the display repeated the previous surface, the writer
 * could come back around to the surface still being displayed.
 * v2 uses three surfaces (2 MiB stride) managed by Nios V interrupt
 * handlers:
 *
 *   FREE -> WRITING -> READY -> DISPLAYING -> FREE ...
 *
 *  - Capture-complete IRQ (cam_capture, IRQ4): handler marks the
 *    completed surface READY, queues the oldest READY surface into
 *    the fb_reader read shadow, and assigns a FREE surface to the
 *    capture writer via the cam_capture write shadow (latched by HW
 *    at the capture frame boundary).
 *  - Display VSYNC IRQ (fb_reader, IRQ3): handler reconciles
 *    DISPLAYING with HW ACTIVE_BASE (read shadow was latched at the
 *    frame boundary), frees the previous displayed surface, queues
 *    READY if any, and assigns a writer surface if none.
 *
 * Fallbacks: no READY at VSYNC -> frame repeat (shadow unchanged).
 * No FREE for the writer -> reuse the newest READY surface that is
 * not queued for display (that frame is dropped, counted). Capture
 * IRQ too late (next frame already overwriting the completed
 * surface) -> completed frame dropped, display repeats, counted.
 * First two completed frames after enable are dropped (warm-up:
 * sensor/HREF-gap sync may start mid-frame).
 *
 * Sensor/display settings are the 480p30 stable configuration from
 * ov5640-hdmi-480p (640x480 RGB565, PCLK ~56 MHz, 0x3036=0x46,
 * HTS=1896, VTS=984, display 480p60). Register tables unchanged.
 */
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include "io.h"
#include "system.h"
#include "altera_avalon_i2c.h"
#include "sys/alt_irq.h"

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
static uint32_t surf_base(int idx)
{
    return LPDDR2_BASE + (uint32_t)idx * SURF_STRIDE;
}
static int base_idx(uint32_t base)
{
    return (int)((base - LPDDR2_BASE) / SURF_STRIDE);
}

#define H_ACTIVE 640
#define V_ACTIVE 480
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

#define IRQ_FB_VSYNC    3   /* create_qsys.tcl */
#define IRQ_CAM_CAPTURE 4

static void delay_us(uint32_t us)
{
    volatile uint32_t n = us * 3u;
    while (n--) { }
}

/* Non-blocking log output to the JTAG UART.
 *
 * The HAL printf() blocks when the JTAG UART TX FIFO fills, which
 * happens as soon as no juart-terminal is connected on the host.
 * That froze the main loop in hdmi-test-v2 once run.sh juart-
 * terminal timed out.  log_printf() drops the rest of a message
 * instead of blocking when the FIFO stays full, so capture and
 * buffer management continue with or without a host terminal.
 * The spin budget is shared across the whole message (2000 CSR
 * reads worst case, well under one display frame); a large
 * per-character budget made the loop visibly stall periodically
 * at each statistics print in hdmi-test-v2. */
/* Tiny formatter instead of vsnprintf: the full libc formatter cost
 * several KB of the 128 KB on-chip RAM and left <1.3 KB for stack+heap
 * once the color experiment code was added. Supports the formats used
 * in this file: %d %u %lu %x %lx with optional 0-width, %s, %%. */
static void log_putc(char c, uint32_t *budget)
{
    while ((IORD_32DIRECT(JTAG_UART_BASE, 4) >> 16) == 0) {
        if ((*budget)-- == 0) return;
    }
    IOWR_32DIRECT(JTAG_UART_BASE, 0, (uint8_t)c);
}
static void log_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    uint32_t budget = 2000u;
    for (const char *f = fmt; *f; f++) {
        if (*f != '%') { log_putc(*f, &budget); continue; }
        f++;
        if (*f == '%') { log_putc('%', &budget); continue; }
        int zero = 0, width = 0;
        if (*f == '0') { zero = 1; f++; }
        while (*f >= '0' && *f <= '9') width = width * 10 + (*f++ - '0');
        int islong = 0;
        if (*f == 'l') { islong = 1; f++; }
        char spec = *f;
        if (spec == 's') {
            const char *str = va_arg(ap, const char *);
            while (*str) log_putc(*str++, &budget);
            continue;
        }
        uint32_t val;
        int neg = 0;
        if (spec == 'd') {
            int32_t sv = islong ? (int32_t)va_arg(ap, long)
                                : (int32_t)va_arg(ap, int);
            if (sv < 0) { neg = 1; val = (uint32_t)-sv; }
            else val = (uint32_t)sv;
        } else {
            val = islong ? (uint32_t)va_arg(ap, unsigned long)
                         : (uint32_t)va_arg(ap, unsigned int);
        }
        char digits[12];
        int nd = 0;
        uint32_t base = (spec == 'x') ? 16u : 10u;
        if (val == 0) digits[nd++] = '0';
        while (val) {
            uint32_t d = val % base;
            digits[nd++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
            val /= base;
        }
        int len = nd + neg;
        if (neg && zero) log_putc('-', &budget);
        for (int i = len; i < width; i++)
            log_putc(zero ? '0' : ' ', &budget);
        if (neg && !zero) log_putc('-', &budget);
        while (nd > 0) log_putc(digits[--nd], &budget);
        if (budget == 0) break;
    }
    va_end(ap);
}

/* ---------------- ADV7513 I2C ---------------- */
static ALT_AVALON_I2C_DEV_t *i2c_dev;

static int adv_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {reg, val};
    return alt_avalon_i2c_master_tx(i2c_dev, tx, 2,
                                    ALT_AVALON_I2C_NO_INTERRUPTS) == 0;
}
static int adv_read(uint8_t reg, uint8_t *val)
{
    uint8_t tx[1] = {reg};
    return alt_avalon_i2c_master_tx_rx(i2c_dev, tx, 1, val, 1,
                                       ALT_AVALON_I2C_NO_INTERRUPTS) == 0;
}

/* ---------------- OV5640 SCCB ---------------- */
static ALT_AVALON_I2C_DEV_t *cam_i2c_dev;

static int cam_write(uint16_t reg, uint8_t val)
{
    uint8_t tx[3] = {(uint8_t)(reg >> 8), (uint8_t)reg, val};
    return alt_avalon_i2c_master_tx(cam_i2c_dev, tx, 3,
                                    ALT_AVALON_I2C_NO_INTERRUPTS) == 0;
}
static int cam_read(uint16_t reg, uint8_t *val)
{
    uint8_t tx[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    if (alt_avalon_i2c_master_tx_rx(cam_i2c_dev, tx, 2, val, 1,
                                    ALT_AVALON_I2C_NO_INTERRUPTS) == 0)
        return 1;
    /* SCCB two-phase read fallback: write address, then read */
    if (alt_avalon_i2c_master_tx(cam_i2c_dev, tx, 2,
                                 ALT_AVALON_I2C_NO_INTERRUPTS) != 0)
        return 0;
    return alt_avalon_i2c_master_rx(cam_i2c_dev, val, 1,
                                    ALT_AVALON_I2C_NO_INTERRUPTS) == 0;
}

struct reg_val { uint16_t reg; uint8_t val; };

/* Linux ov5640.c ov5640_init_setting_30fps_VGA (ISP/AE/AWB/gamma/LENC) */
static const struct reg_val ov5640_init_tbl[] = {
    {0x3103,0x11},{0x3008,0x82},{0x3008,0x42},{0x3103,0x03},
    {0x3630,0x36},{0x3631,0x0e},{0x3632,0xe2},{0x3633,0x12},
    {0x3621,0xe0},{0x3704,0xa0},{0x3703,0x5a},{0x3715,0x78},
    {0x3717,0x01},{0x370b,0x60},{0x3705,0x1a},{0x3905,0x02},
    {0x3906,0x10},{0x3901,0x0a},{0x3731,0x12},{0x3600,0x08},
    {0x3601,0x33},{0x302d,0x60},{0x3620,0x52},{0x371b,0x20},
    {0x471c,0x50},{0x3a13,0x43},{0x3a18,0x00},{0x3a19,0xf8},
    {0x3635,0x13},{0x3636,0x03},{0x3634,0x40},{0x3622,0x01},
    {0x3c01,0xa4},{0x3c04,0x28},{0x3c05,0x98},{0x3c06,0x00},
    {0x3c07,0x08},{0x3c08,0x00},{0x3c09,0x1c},{0x3c0a,0x9c},
    {0x3c0b,0x40},{0x3820,0x41},{0x3821,0x07},{0x3814,0x31},
    {0x3815,0x31},{0x3800,0x00},{0x3801,0x00},{0x3802,0x00},
    {0x3803,0x04},{0x3804,0x0a},{0x3805,0x3f},{0x3806,0x07},
    {0x3807,0x9b},{0x3810,0x00},{0x3811,0x10},{0x3812,0x00},
    {0x3813,0x06},{0x3618,0x00},{0x3612,0x29},{0x3708,0x64},
    {0x3709,0x52},{0x370c,0x03},{0x3a02,0x03},{0x3a03,0xd8},
    {0x3a08,0x01},{0x3a09,0x27},{0x3a0a,0x00},{0x3a0b,0xf6},
    {0x3a0e,0x03},{0x3a0d,0x04},{0x3a14,0x03},{0x3a15,0xd8},
    {0x4001,0x02},{0x4004,0x02},{0x3000,0x00},{0x3002,0x1c},
    {0x3004,0xff},{0x3006,0xc3},{0x302e,0x08},{0x4300,0x3f},
    {0x501f,0x00},{0x4407,0x04},{0x440e,0x00},{0x460b,0x35},
    {0x460c,0x22},{0x4837,0x0a},{0x3824,0x02},{0x5000,0xa7},
    {0x5001,0xa3},{0x5180,0xff},{0x5181,0xf2},{0x5182,0x00},
    {0x5183,0x14},{0x5184,0x25},{0x5185,0x24},{0x5186,0x09},
    {0x5187,0x09},{0x5188,0x09},{0x5189,0x88},{0x518a,0x54},
    {0x518b,0xee},{0x518c,0xb2},{0x518d,0x50},{0x518e,0x34},
    {0x518f,0x6b},{0x5190,0x46},{0x5191,0xf8},{0x5192,0x04},
    {0x5193,0x70},{0x5194,0xf0},{0x5195,0xf0},{0x5196,0x03},
    {0x5197,0x01},{0x5198,0x04},{0x5199,0x6c},{0x519a,0x04},
    {0x519b,0x00},{0x519c,0x09},{0x519d,0x2b},{0x519e,0x38},
    {0x5381,0x1e},{0x5382,0x5b},{0x5383,0x08},{0x5384,0x0a},
    {0x5385,0x7e},{0x5386,0x88},{0x5387,0x7c},{0x5388,0x6c},
    {0x5389,0x10},{0x538a,0x01},{0x538b,0x98},{0x5300,0x08},
    {0x5301,0x30},{0x5302,0x10},{0x5303,0x00},{0x5304,0x08},
    {0x5305,0x30},{0x5306,0x08},{0x5307,0x16},{0x5309,0x08},
    {0x530a,0x30},{0x530b,0x04},{0x530c,0x06},{0x5480,0x01},
    {0x5481,0x08},{0x5482,0x14},{0x5483,0x28},{0x5484,0x51},
    {0x5485,0x65},{0x5486,0x71},{0x5487,0x7d},{0x5488,0x87},
    {0x5489,0x91},{0x548a,0x9a},{0x548b,0xaa},{0x548c,0xb8},
    {0x548d,0xcd},{0x548e,0xdd},{0x548f,0xea},{0x5490,0x1d},
    {0x5580,0x02},{0x5583,0x40},{0x5584,0x10},{0x5589,0x10},
    {0x558a,0x00},{0x558b,0xf8},{0x5800,0x23},{0x5801,0x14},
    {0x5802,0x0f},{0x5803,0x0f},{0x5804,0x12},{0x5805,0x26},
    {0x5806,0x0c},{0x5807,0x08},{0x5808,0x05},{0x5809,0x05},
    {0x580a,0x08},{0x580b,0x0d},{0x580c,0x08},{0x580d,0x03},
    {0x580e,0x00},{0x580f,0x00},{0x5810,0x03},{0x5811,0x09},
    {0x5812,0x07},{0x5813,0x03},{0x5814,0x00},{0x5815,0x01},
    {0x5816,0x03},{0x5817,0x08},{0x5818,0x0d},{0x5819,0x08},
    {0x581a,0x05},{0x581b,0x06},{0x581c,0x08},{0x581d,0x0e},
    {0x581e,0x29},{0x581f,0x17},{0x5820,0x11},{0x5821,0x11},
    {0x5822,0x15},{0x5823,0x28},{0x5824,0x46},{0x5825,0x26},
    {0x5826,0x08},{0x5827,0x26},{0x5828,0x64},{0x5829,0x26},
    {0x582a,0x24},{0x582b,0x22},{0x582c,0x24},{0x582d,0x24},
    {0x582e,0x06},{0x582f,0x22},{0x5830,0x40},{0x5831,0x42},
    {0x5832,0x24},{0x5833,0x26},{0x5834,0x24},{0x5835,0x22},
    {0x5836,0x22},{0x5837,0x26},{0x5838,0x44},{0x5839,0x24},
    {0x583a,0x26},{0x583b,0x28},{0x583c,0x42},{0x583d,0xce},
    {0x5025,0x00},{0x3a0f,0x30},{0x3a10,0x28},{0x3a1b,0x30},
    {0x3a1e,0x26},{0x3a11,0x60},{0x3a1f,0x14},
};

/* Linux ov5640.c ov5640_setting_VGA_640_480 */
static const struct reg_val ov5640_vga_tbl[] = {
    {0x3c07,0x08},{0x3c09,0x1c},{0x3c0a,0x9c},{0x3c0b,0x40},
    {0x3814,0x31},{0x3815,0x31},{0x3800,0x00},{0x3801,0x00},
    {0x3802,0x00},{0x3803,0x04},{0x3804,0x0a},{0x3805,0x3f},
    {0x3806,0x07},{0x3807,0x9b},{0x3810,0x00},{0x3811,0x10},
    {0x3812,0x00},{0x3813,0x06},{0x3618,0x00},{0x3612,0x29},
    {0x3708,0x64},{0x3709,0x52},{0x370c,0x03},{0x3a02,0x03},
    {0x3a03,0xd8},{0x3a08,0x01},{0x3a09,0x27},{0x3a0a,0x00},
    {0x3a0b,0xf6},{0x3a0e,0x03},{0x3a0d,0x04},{0x3a14,0x03},
    {0x3a15,0xd8},{0x4001,0x02},{0x4004,0x02},{0x4407,0x04},
    {0x460b,0x35},{0x460c,0x22},{0x3824,0x02},{0x5001,0xa3},
};

/* DVP + RGB565 VGA30 stable overrides (applied last).
 * OmniVision app note VGA30: PCLK ~56MHz @ XCLK24MHz
 * (0x3035=0x11, 0x3036=0x46, HTS=1896, VTS=984, 0x3824=0x02,
 * 0x4837=0x22) -> 640x480@30fps, overflow=0 confirmed.
 * 60fps attempt (0x3036=0x6a, HTS=1440, PCLK ~84.8MHz) lost
 * words with the real sensor although dummy DVP at 85MHz was
 * clean; see README isolation notes. Display stays 480p60 with
 * frame repeat. */
static const struct reg_val ov5640_dvp_tbl[] = {
    {0x3017,0x7f},{0x3018,0xfc},   /* DVP pad output enable */
    {0x3034,0x1a},{0x3035,0x11},{0x3036,0x46},{0x3037,0x13}, /* PLL: VGA30 stable */
    {0x3108,0x01},
    {0x300e,0x58},                 /* MIPI powerdown, DVP enable (app note) */
    {0x302e,0x00},{0x4005,0x1a},{0x3c01,0x34},{0x5580,0x06},{0x501d,0x40},
    {0x4300,0x61},{0x501f,0x01},   /* RGB565 big-endian, ISP RGB */
    {0x4740,0x00},                 /* PCLK rising, VSYNC active low */
    {0x460b,0x35},{0x460c,0x22},{0x3824,0x02},{0x4837,0x22}, /* DVP PCLK divider (app note VGA) */
    {0x3808,0x02},{0x3809,0x80},   /* DVPHO = 640 */
    {0x380a,0x01},{0x380b,0xe0},   /* DVPVO = 480 */
    {0x380c,0x07},{0x380d,0x68},   /* HTS = 1896 */
    {0x380e,0x03},{0x380f,0xd8},   /* VTS = 984 */
    {0x503d,0x00},                 /* test pattern off */
    {0x3820,0x46},{0x3821,0x00},   /* vflip on, mirror off: rotate 180 */
};

static int write_table(const struct reg_val *tbl, size_t n, const char *name)
{
    int nack = 0;
    for (size_t i = 0; i < n; i++) {
        if (!cam_write(tbl[i].reg, tbl[i].val)) {
            if (nack < 5)
                log_printf("  OV5640 NACK reg 0x%04x val 0x%02x\n",
                       tbl[i].reg, tbl[i].val);
            nack++;
        }
        if (tbl[i].reg == 0x3008 && tbl[i].val == 0x82)
            delay_us(10000);       /* software reset settle */
    }
    log_printf("OV5640 %s: %u regs, %d NACK\n", name, (unsigned)n, nack);
    return nack;
}

static int ov5640_probe(void)
{
    uint8_t id_hi = 0, id_lo = 0;
    int ok_hi = cam_read(0x300a, &id_hi);
    int ok_lo = cam_read(0x300b, &id_lo);
    log_printf("OV5640 probe SCCB 0x3c: ID 0x300a=%s 0x%02x, 0x300b=%s 0x%02x\n",
           ok_hi ? "ACK" : "NACK", id_hi, ok_lo ? "ACK" : "NACK", id_lo);
    return ok_hi && ok_lo && id_hi == 0x56 && id_lo == 0x40;
}

static int ov5640_init(void)
{
    int nack = 0;
    nack += write_table(ov5640_init_tbl,
                        sizeof(ov5640_init_tbl) / sizeof(ov5640_init_tbl[0]),
                        "init table");
    cam_write(0x3008, 0x42);       /* standby while switching mode */
    nack += write_table(ov5640_vga_tbl,
                        sizeof(ov5640_vga_tbl) / sizeof(ov5640_vga_tbl[0]),
                        "VGA table");
    nack += write_table(ov5640_dvp_tbl,
                        sizeof(ov5640_dvp_tbl) / sizeof(ov5640_dvp_tbl[0]),
                        "DVP/RGB565 overrides");
    /* Color candidate A (v3-color, adopted 2026-12-28):
     * manual AWB gains R=1262 G=1024 B=1373 (x1024) neutralized the
     * bright white-wall mean (158,157,158 vs baseline 174,145,176);
     * esp32-camera CIP values. LENC on (0x5000=0xa7).
     * CMX/gamma/AWB-tuning stay at the Linux baseline
     * (0x5183=0x14, not simple AWB). AEC/AGC automatic.
     * User selected candidate A over simple AWB auto after
     * ON/OFF lighting comparison (simple AWB converged greenish). */
    {
        static const struct reg_val color_final_tbl[] = {
            {0x5000,0xa7},                 /* LENC on */
            {0x5183,0x14},                 /* Linux AWB tuning baseline */
            {0x3406,0x01},                 /* manual AWB gain */
            {0x3400,0x04},{0x3401,0x6e},   /* R gain 1134 adopted */
            {0x3402,0x04},{0x3403,0x00},   /* G gain 1024 */
            {0x3404,0x05},{0x3405,0xd8},   /* B gain 1496 adopted */
            {0x5302,0x30},{0x5303,0x10},{0x5306,0x1c},
            {0x5307,0x2c},{0x5308,0x25},   /* esp CIP */
            /* Midtone-magenta improvement (2026-12-28): gamma lift2.5 (shadow tuning 2026-12-28 eve)
             * (mid points raised vs Linux curve) + SDE saturation
             * down U/V 0x30/0x08 (from 0x40/0x10). Frozen-AEC
             * comparison: Y60-100 magenta 37.7%->19.2%,
             * Y100-140 36.5%->21.5%, grain clip|dG| 4.96->4.43. */
            {0x5480,0x01},{0x5481,0x14},{0x5482,0x2d},{0x5483,0x4c},
            {0x5484,0x71},{0x5485,0x83},{0x5486,0x8d},{0x5487,0x93},
            {0x5488,0x9b},{0x5489,0xa3},{0x548a,0xab},{0x548b,0xb8},
            {0x548c,0xc3},{0x548d,0xd0},{0x548e,0xdd},{0x548f,0xea},
            {0x5490,0x1d},
            {0x5583,0x30},{0x5584,0x18},   /* SDE sat adopted 2026-12-28 (was 28/06) */
        };
        nack += write_table(color_final_tbl,
                            sizeof(color_final_tbl)/sizeof(color_final_tbl[0]),
                            "color candidate A");
    }
    cam_write(0x3008, 0x02);       /* stream on */
    delay_us(300000);
    static const uint16_t rb[] = {0x3035,0x3036,0x380c,0x380e,0x3820,0x4300,0x5000,0x5001,0x300e};
    log_printf("OV5640 readbacks:");
    for (size_t i = 0; i < sizeof(rb)/sizeof(rb[0]); i++) {
        uint8_t v = 0;
        if (cam_read(rb[i], &v)) log_printf(" %04x=%02x", rb[i], v);
        else log_printf(" %04x=NAK", rb[i]);
    }
    log_printf("\n");
    log_printf("OV5640 init done (total NACK=%d)\n", nack);
    return 1;
}

/* ---------------- Test pattern (fallback) ---------------- */
static void draw_pattern(volatile uint16_t *fb)
{
    static const uint16_t bars[8] = {
        0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000
    };
    for (int y = 0; y < V_ACTIVE; y++) {
        volatile uint16_t *row = fb + (size_t)y * STRIDE_PIX;
        for (int x = 0; x < H_ACTIVE; x++)
            row[x] = bars[(x * 8) / H_ACTIVE];
    }
}

/* ---------------- Triple-buffer manager (IRQ context) ---------------- */
enum surf_state { SURF_FREE = 0, SURF_WRITING, SURF_READY, SURF_DISPLAYING };
static volatile int      surf_state[N_SURF];
static volatile uint32_t ready_seq[N_SURF];
static volatile uint32_t seq_counter;
static volatile int      displaying_idx = -1;
static volatile int      queued_idx = -1;
static volatile int      writing_idx = -1;
static volatile uint32_t vsync_isr_cnt, capture_isr_cnt;
static volatile uint32_t queue_cnt, assign_cnt, drop_ready_cnt;
static volatile uint32_t late_drop_cnt, missed_capture_cnt;
static volatile uint32_t warmup_drop_cnt, mgr_error_cnt, repeat_sw_cnt;
static volatile uint32_t bad_word_drop_cnt, ovf_drop_cnt, good_frame_cnt;
static volatile uint32_t last_cam_frame_cnt;
static volatile int      warmup_remaining = 2;

static void queue_ready_locked(void)
{
    if (queued_idx >= 0)
        return;
    int best = -1;
    for (int i = 0; i < N_SURF; i++) {
        if (surf_state[i] == SURF_READY &&
            (best < 0 || ready_seq[i] < ready_seq[best]))
            best = i;
    }
    if (best >= 0) {
        IOWR_32DIRECT(FB_CTRL_BASE, FB_RD_SHADOW, surf_base(best));
        queued_idx = best;
        queue_cnt++;
    }
}

static void assign_writer_locked(void)
{
    if (writing_idx >= 0)
        return;
    int pick = -1;
    for (int i = 0; i < N_SURF; i++) {
        if (surf_state[i] == SURF_FREE) { pick = i; break; }
    }
    if (pick < 0) {
        /* Fallback: reuse newest READY not queued for display
           (drop that frame). Never reuse DISPLAYING or queued. */
        for (int i = 0; i < N_SURF; i++) {
            if (surf_state[i] == SURF_READY && i != queued_idx &&
                (pick < 0 || ready_seq[i] > ready_seq[pick]))
                pick = i;
        }
        if (pick >= 0)
            drop_ready_cnt++;
    }
    if (pick < 0) {
        mgr_error_cnt++;    /* should not happen with 3 surfaces */
        return;
    }
    surf_state[pick] = SURF_WRITING;
    writing_idx = pick;
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_WR_SHADOW, surf_base(pick));
    assign_cnt++;
}

static void vsync_isr(void *context)
{
    (void)context;
    IOWR_32DIRECT(FB_CTRL_BASE, FB_IRQ_STATUS, 0x1u);
    vsync_isr_cnt++;
    int active = base_idx(IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE));
    if (active < 0 || active >= N_SURF) {
        mgr_error_cnt++;
        return;
    }
    if (queued_idx == active)
        queued_idx = -1;
    for (int i = 0; i < N_SURF; i++) {
        if (surf_state[i] == SURF_DISPLAYING && i != active)
            surf_state[i] = SURF_FREE;
    }
    if (surf_state[active] == SURF_DISPLAYING && displaying_idx == active)
        repeat_sw_cnt++;
    surf_state[active] = SURF_DISPLAYING;
    displaying_idx = active;
    queue_ready_locked();
    assign_writer_locked();
}

static void capture_isr(void *context)
{
    (void)context;
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_IRQ_STATUS, 0x1u);
    capture_isr_cnt++;
    uint32_t wr_status = IORD_32DIRECT(CAM_CTRL_BASE, CAM_WR_STATUS);
    int completed = (int)((wr_status >> 4) & 3u);
    int active_wr = (int)(wr_status & 3u);
    int in_progress = (int)((wr_status >> 7) & 1u);
    uint32_t frames = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FRAME_CNT);
    if (last_cam_frame_cnt != 0 && frames > last_cam_frame_cnt + 1)
        missed_capture_cnt += frames - last_cam_frame_cnt - 1;
    last_cam_frame_cnt = frames;
    if (completed >= N_SURF) {
        mgr_error_cnt++;
        return;
    }
    if (warmup_remaining > 0) {
        warmup_remaining--;
        warmup_drop_cnt++;
        if (surf_state[completed] == SURF_WRITING) {
            surf_state[completed] = SURF_FREE;
            if (writing_idx == completed)
                writing_idx = -1;
        }
        assign_writer_locked();
        return;
    }
    if (in_progress && active_wr == completed) {
        /* IRQ arrived after the next frame already started writing
           into the completed surface (HW reuse fallback): that frame
           is being overwritten, drop it and keep writing here. The
           display repeats its current surface. */
        late_drop_cnt++;
        surf_state[completed] = SURF_WRITING;
        writing_idx = completed;
        return;
    }
    if (surf_state[completed] != SURF_WRITING) {
        mgr_error_cnt++;
        assign_writer_locked();
        return;
    }
    /* Quality gate: only queue frames with the exact expected word
       count and no FIFO overflow in that frame. A short/long frame
       (sensor DVP disturbance) would shear on display; dropping it
       and repeating the previous good frame is strictly better. */
    {
        uint32_t pops = IORD_32DIRECT(CAM_CTRL_BASE, 56);
        uint32_t ovf  = IORD_32DIRECT(CAM_CTRL_BASE, 36) >> 16;
        if (pops != 76800u || ovf != 0) {
            if (pops != 76800u) bad_word_drop_cnt++;
            if (ovf != 0) ovf_drop_cnt++;
            surf_state[completed] = SURF_FREE;
            if (writing_idx == completed)
                writing_idx = -1;
            assign_writer_locked();
            return;
        }
        good_frame_cnt++;
    }
    surf_state[completed] = SURF_READY;
    ready_seq[completed] = ++seq_counter;
    if (writing_idx == completed)
        writing_idx = -1;
    queue_ready_locked();
    assign_writer_locked();
}

static uint32_t last_under;
/* Statistics are emitted as short lines with a brief pause between
 * them: with the shared 2000-spin budget in log_printf(), a long
 * line is truncated once the 64-byte JTAG UART TX FIFO fills
 * before the host terminal drains it.  Short lines plus pauses
 * (main loop only; capture/display are interrupt-driven) keep the
 * full statistics readable when a terminal is attached, and are
 * simply dropped when none is. */
static void print_stats(void)
{
    uint32_t under = IORD_32DIRECT(FB_CTRL_BASE, FB_UNDERFLOW);
    uint32_t sys_cycles = IORD_32DIRECT(CAM_CTRL_BASE, CAM_SYS_CYCLES);
    uint32_t fps_x100 = sys_cycles ? (uint32_t)(10000000000ull / sys_cycles) : 0;
    log_printf("cam frames=%lu fps=%lu.%02lu ovf=%lu pops=%lu fifo_max=%lu\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_FRAME_CNT),
           (unsigned long)(fps_x100/100), (unsigned long)(fps_x100%100),
           (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE, 36) >> 16),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 56),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_FIFO_MAX));
    delay_us(120000);
    log_printf("fb frames=%lu under=%lu(+%lu) conflict=%lu/%lu swap=%lu repeat=%lu\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_FRAME_CNT),
           (unsigned long)under, (unsigned long)(under - last_under),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_CONFLICT),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_CONFLICT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_SWAP_CNT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_REPEAT_CNT));
    last_under = under;
    delay_us(120000);
    log_printf("mgr good=%lu bad=%lu ovf_drop=%lu late=%lu missed=%lu err=%lu reuse=%lu\n",
           (unsigned long)good_frame_cnt, (unsigned long)bad_word_drop_cnt,
           (unsigned long)ovf_drop_cnt, (unsigned long)late_drop_cnt,
           (unsigned long)missed_capture_cnt, (unsigned long)mgr_error_cnt,
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_REUSE_FB));
    delay_us(120000);
}

/* ---------------- Color tuning experiment (v3-color) ----------------
 * One boot applies a sequence of ISP/AWB profiles via SCCB while
 * streaming, dumping framebuffer pixel statistics + sensor register
 * readbacks after each profile settles. Same lighting/scene for all
 * profiles, so comparisons are relative and boot variance cancels.
 * Register meanings (datasheet / app note / Linux ov5640.c):
 *  0x5000 ISP ctrl00 (LENC/gamma/BPC/WPC/CIP), 0x5001 ISP ctrl01
 *    (bit7 SDE, bit5 scale, bit1 CMX, bit0 AWB) = 0xa3 in baseline.
 *  0x5180-0x519e AWB control, 0x5380-0x538b CMX (color matrix),
 *  0x5300-0x530c CIP (color interpolation / denoise),
 *  0x5480-0x5490 gamma, 0x5580-0x558b SDE (saturation etc).
 *  0x3400/01 R gain, 0x3402/03 G gain, 0x3404/05 B gain (value/1024),
 *  0x3406 = 0 auto AWB gain, 1 manual (app note light-mode tables).
 *  0x3500-02 exposure (shutter = (r3500<<12)+(r3501<<4)+(r3502>>4)),
 *  0x3503 AEC/AGC manual control (0 = auto), 0x350a/0b gain
 *    (10-bit, value/16 = real gain), 0x3a18/19 AGC gain limit (/16).
 * Profile tables: "baseline" = Linux ov5640_init_setting_30fps_VGA
 * values already in ov5640_init_tbl; "esp" = esp32-camera
 * ov5640_settings.h sensor_default_regs values (same sensor, widely
 * used tuning). No invented register values. */
static int color_write_table(const struct reg_val *tbl, size_t n)
{
    int nack = 0;
    for (size_t i = 0; i < n; i++)
        if (!cam_write(tbl[i].reg, tbl[i].val)) nack++;
    return nack;
}
#define COLOR_TBL(name) color_write_table(name, sizeof(name)/sizeof(name[0]))

static const struct reg_val awb_linux_tbl[] = {
    {0x5180,0xff},{0x5181,0xf2},{0x5182,0x00},{0x5183,0x14},
    {0x5184,0x25},{0x5185,0x24},{0x5186,0x09},{0x5187,0x09},
    {0x5188,0x09},{0x5189,0x88},{0x518a,0x54},{0x518b,0xee},
    {0x518c,0xb2},{0x518d,0x50},{0x518e,0x34},{0x518f,0x6b},
    {0x5190,0x46},{0x5191,0xf8},{0x5192,0x04},{0x5193,0x70},
    {0x5194,0xf0},{0x5195,0xf0},{0x5196,0x03},{0x5197,0x01},
    {0x5198,0x04},{0x5199,0x6c},{0x519a,0x04},{0x519b,0x00},
    {0x519c,0x09},{0x519d,0x2b},{0x519e,0x38},
};
static const struct reg_val awb_esp_tbl[] = { /* differing regs only */
    {0x5186,0x16},{0x5187,0x16},{0x5188,0x16},{0x5189,0x6e},
    {0x518a,0x68},{0x518b,0xe0},{0x518d,0x42},{0x518e,0x3e},
    {0x518f,0x4c},{0x5190,0x56},{0x5199,0x12},{0x519c,0x06},
    {0x519d,0x82},
};
static const struct reg_val cmx_linux_tbl[] = {
    {0x5381,0x1e},{0x5382,0x5b},{0x5383,0x08},{0x5384,0x0a},
    {0x5385,0x7e},{0x5386,0x88},{0x5387,0x7c},{0x5388,0x6c},
    {0x5389,0x10},{0x538a,0x01},{0x538b,0x98},
};
static const struct reg_val cmx_esp_tbl[] = {
    {0x5383,0x14},{0x5384,0x05},{0x5385,0x77},{0x5386,0x7c},
    {0x5387,0x72},{0x5388,0x58},{0x5389,0x1a},
};
static const struct reg_val cip_linux_tbl[] = {
    {0x5300,0x08},{0x5301,0x30},{0x5302,0x10},{0x5303,0x00},
    {0x5304,0x08},{0x5305,0x30},{0x5306,0x08},{0x5307,0x16},
    {0x5309,0x08},{0x530a,0x30},{0x530b,0x04},{0x530c,0x06},
};
static const struct reg_val cip_esp_tbl[] = {
    {0x5302,0x30},{0x5303,0x10},{0x5306,0x1c},{0x5307,0x2c},
    {0x5308,0x25},
};
static const struct reg_val gamma_linux_tbl[] = {
    {0x5480,0x01},{0x5481,0x08},{0x5482,0x14},{0x5483,0x28},
    {0x5484,0x51},{0x5485,0x65},{0x5486,0x71},{0x5487,0x7d},
    {0x5488,0x87},{0x5489,0x91},{0x548a,0x9a},{0x548b,0xaa},
    {0x548c,0xb8},{0x548d,0xcd},{0x548e,0xdd},{0x548f,0xea},
    {0x5490,0x1d},
};
static const struct reg_val gamma_esp_tbl[] = {
    {0x5481,0x06},{0x5482,0x12},{0x5483,0x1e},{0x5484,0x4a},
    {0x5485,0x58},{0x5486,0x65},{0x5487,0x72},{0x5488,0x7d},
    {0x5489,0x88},{0x548a,0x92},{0x548b,0xa3},{0x548c,0xb2},
    {0x548d,0xc8},{0x548e,0xdd},{0x548f,0xf0},{0x5490,0x15},
};


static const struct reg_val lenc_esp_tbl[] = {
    {0x5800,0x15},{0x5801,0x10},{0x5802,0x0d},{0x5803,0x0d},
    {0x5804,0x0f},{0x5805,0x15},{0x5806,0x0a},{0x5807,0x07},
    {0x5808,0x05},{0x5809,0x05},{0x580a,0x07},{0x580b,0x0b},
    {0x580c,0x07},{0x580d,0x03},{0x580e,0x01},{0x580f,0x01},
    {0x5810,0x03},{0x5811,0x07},{0x5812,0x07},{0x5813,0x03},
    {0x5814,0x01},{0x5815,0x01},{0x5816,0x03},{0x5817,0x06},
    {0x5818,0x0d},{0x5819,0x08},{0x581a,0x06},{0x581b,0x06},
    {0x581c,0x07},{0x581d,0x0b},{0x581e,0x14},{0x581f,0x13},
    {0x5820,0x0e},{0x5821,0x0e},{0x5822,0x12},{0x5823,0x12},
    {0x5824,0x46},{0x5825,0x26},{0x5826,0x06},{0x5827,0x46},
    {0x5828,0x44},{0x5829,0x26},{0x582a,0x24},{0x582b,0x42},
    {0x582c,0x24},{0x582d,0x46},{0x582e,0x24},{0x582f,0x42},
    {0x5830,0x60},{0x5831,0x42},{0x5832,0x24},{0x5833,0x26},
    {0x5834,0x24},{0x5835,0x24},{0x5836,0x24},{0x5837,0x46},
    {0x5838,0x44},{0x5839,0x46},{0x583a,0x26},{0x583b,0x48},
    {0x583c,0x44},{0x583d,0xbf},
};

static uint8_t cip5308_initial;
static int cip5308_saved;
static uint32_t last_bright_r, last_bright_g, last_bright_b, last_bright_n;

static uint32_t cam_read16_gain(uint16_t reg_hi)
{
    uint8_t hi = 0, lo = 0;
    cam_read(reg_hi, &hi);
    cam_read(reg_hi + 1, &lo);
    return ((uint32_t)hi << 8) | lo;
}

/* Dump sensor color/exposure state + framebuffer pixel statistics.
 * Scene is static, so a surface swap mid-sample does not bias means. */
__attribute__((optimize("Os"))) static void dump_color_stats(const char *tag)
{
    static const uint16_t regs[] = {
        0x3406,0x3503,0x3a18,0x3a19,0x3a13,0x5000,0x5001,0x501d,
        0x5181,0x5183,0x5186,0x5189,0x5199,0x519d,0x5308,0x5383,
        0x5580,0x5583,0x5584,0x5588,0x5589,0x3a0f,0x3a10,0x3a11,
    };
    log_printf("COLOR %s regs:", tag);
    for (size_t i = 0; i < sizeof(regs)/sizeof(regs[0]); i++) {
        uint8_t v = 0;
        if (cam_read(regs[i], &v)) log_printf(" %04x=%02x", regs[i], v);
        else log_printf(" %04x=NAK", regs[i]);
        if (i == 11) { log_printf("\n"); delay_us(250000); log_printf("COLOR %s regs2:", tag); }
        if (regs[i] == 0x5308 && !cip5308_saved) {
            cip5308_initial = v; cip5308_saved = 1;
        }
    }
    log_printf("\n");
    delay_us(250000);
    uint32_t rg = cam_read16_gain(0x3400);
    uint32_t gg = cam_read16_gain(0x3402);
    uint32_t bg = cam_read16_gain(0x3404);
    uint8_t e0=0,e1=0,e2=0,ga=0,gb=0;
    cam_read(0x3500,&e0); cam_read(0x3501,&e1); cam_read(0x3502,&e2);
    cam_read(0x350a,&ga); cam_read(0x350b,&gb);
    uint32_t shutter = ((uint32_t)e0<<12)|((uint32_t)e1<<4)|(e2>>4);
    uint32_t gain10 = (((uint32_t)ga&3u)<<8)|gb;
    log_printf("COLOR %s awb_gain R=%lu G=%lu B=%lu (x1024) shutter=%lu gain10=%lu (x16)\n",
               tag,(unsigned long)rg,(unsigned long)gg,(unsigned long)bg,
               (unsigned long)shutter,(unsigned long)gain10);
    delay_us(250000);

    int disp = displaying_idx;
    if (disp < 0 || disp >= N_SURF) disp = 0;
    volatile uint16_t *fb = (volatile uint16_t *)surf_base(disp);
    uint64_t sr=0,sg=0,sb=0,n=0;
    uint64_t br=0,bgc=0,bb=0,bn=0;
    uint64_t br2=0,bg2=0,bb2=0,mag_n=0; /* bright sumsq + magenta px */
    uint64_t dr=0,dg=0,db=0,dn=0;   /* dark pixels Y<60 */
    uint64_t dnr=0,dng=0,dnb=0,dnn=0; /* neutral dark 15<=Y<60, chroma<40 */
    uint64_t mnr=0,mng=0,mnb=0,mnn=0; /* neutral mid 60<=Y<140, chroma<60 */
    uint64_t diff_g=0,diff_n=0;
    uint64_t lr=0,lg=0,lb=0,ln=0, rr=0,rgc=0,rb=0,rn=0;
    uint64_t cdiff=0,cdn=0;
    uint64_t chroma_sum=0, vivid_n=0, all_mag=0; /* vividness + overall magenta */
    /* luminance-band magenta stats (midtone magenta experiment) */
    uint64_t band_n[5]={0,0,0,0,0}, band_mag[5]={0,0,0,0,0};
    uint64_t band_r[5]={0,0,0,0,0}, band_g[5]={0,0,0,0,0}, band_b[5]={0,0,0,0,0};
    static uint32_t cell_r[48],cell_g[48],cell_b[48];
    for (int i=0;i<48;i++) cell_r[i]=cell_g[i]=cell_b[i]=0;
    for (int y = 0; y < V_ACTIVE; y += 2) {
        volatile uint16_t *row = fb + (size_t)y * STRIDE_PIX;
        int prev_g = -1;
        for (int x = 0; x < H_ACTIVE; x += 2) {
            uint16_t px = row[x];
            int r = ((px >> 11) & 0x1f) << 3;
            int g = ((px >> 5) & 0x3f) << 2;
            int b = (px & 0x1f) << 3;
            sr+=r; sg+=g; sb+=b; n++;
            { int mx0=r>g?(r>b?r:b):(g>b?g:b); int mn0=r<g?(r<b?r:b):(g<b?g:b);
              chroma_sum += (uint64_t)(mx0-mn0); if (mx0-mn0>80) vivid_n++;
              if ((r+b)/2 - g > 30) all_mag++; }
            int lum = (r+g+b)/3;
            int mx = r>g?(r>b?r:b):(g>b?g:b);
            int mn = r<g?(r<b?r:b):(g<b?g:b);
            if (lum >= 140 && lum <= 245 && (mx-mn) < 90) {
                br+=r; bgc+=g; bb+=b; bn++;
                br2+=(uint64_t)r*r; bg2+=(uint64_t)g*g; bb2+=(uint64_t)b*b;
                if ((r+b)/2 - g > 30) mag_n++;
                if (x < 213) { lr+=r; lg+=g; lb+=b; ln++; }
                if (x > 426) { rr+=r; rgc+=g; rb+=b; rn++; }
            }
            if (lum < 60) { dr+=r; dg+=g; db+=b; dn++; }
            {
                int bi = lum<60?0 : lum<100?1 : lum<140?2 : lum<180?3 : 4;
                band_n[bi]++; band_r[bi]+=r; band_g[bi]+=g; band_b[bi]+=b;
                if ((r+b)/2 - g > 30) band_mag[bi]++;
            }
            if (lum >= 15 && lum < 60 && (mx-mn) < 40) {
                dnr+=r; dng+=g; dnb+=b; dnn++;
            }
            if (lum >= 60 && lum < 140 && (mx-mn) < 60) {
                mnr+=r; mng+=g; mnb+=b; mnn++;
            }
            if (prev_g >= 0) {
                int d = g - prev_g; if (d<0) d=-d;
                diff_g += (uint64_t)d; diff_n++;
                if (lum >= 80 && lum <= 220 && d < 40) {
                    cdiff += (uint64_t)d; cdn++;
                }
            }
            prev_g = g;
            int cell = (y/80)*8 + (x/80);
            cell_r[cell]+=r; cell_g[cell]+=g; cell_b[cell]+=b;
        }
    }
    if (bn) {
        last_bright_r = (uint32_t)(br/bn);
        last_bright_g = (uint32_t)(bgc/bn);
        last_bright_b = (uint32_t)(bb/bn);
        last_bright_n = (uint32_t)bn;
    }
    log_printf("COLOR %s mean RGB=%lu,%lu,%lu bright n=%lu RGB=%lu,%lu,%lu\n",
               tag,(unsigned long)(sr/n),(unsigned long)(sg/n),
               (unsigned long)(sb/n),(unsigned long)bn,
               (unsigned long)(bn?br/bn:0),(unsigned long)(bn?bgc/bn:0),
               (unsigned long)(bn?bb/bn:0));
    delay_us(250000);
    {
        /* bright stddev via integer sqrt approx (Newton) */
        uint64_t var[3]; uint32_t sd[3];
        uint64_t sums[3]={br,bgc,bb}, sq[3]={br2,bg2,bb2};
        for (int i=0;i<3;i++) {
            var[i] = bn ? (sq[i]/bn - (sums[i]/bn)*(sums[i]/bn)) : 0;
            uint64_t x = var[i], y = (x+1)/2;
            if (x==0) { sd[i]=0; continue; }
            while (y < x) { x=y; y=(x+var[i]/x)/2; }
            sd[i]=(uint32_t)x;
        }
        log_printf("COLOR %s bright_sd RGB=%lu,%lu,%lu magfrac_x1000=%lu\n",
                   tag,(unsigned long)sd[0],(unsigned long)sd[1],
                   (unsigned long)sd[2],
                   (unsigned long)(bn?mag_n*1000/bn:0));
        delay_us(200000);
    }
    log_printf("COLOR %s dark n=%lu RGB=%lu,%lu,%lu neigh|dG|x100=%lu\n",
               tag,(unsigned long)dn,
               (unsigned long)(dn?dr/dn:0),(unsigned long)(dn?dg/dn:0),
               (unsigned long)(dn?db/dn:0),
               (unsigned long)(diff_n?diff_g*100/diff_n:0));
    delay_us(200000);
    log_printf("COLOR %s darkN n=%lu RGB=%lu,%lu,%lu\n",
               tag,(unsigned long)dnn,
               (unsigned long)(dnn?dnr/dnn:0),(unsigned long)(dnn?dng/dnn:0),
               (unsigned long)(dnn?dnb/dnn:0));
    delay_us(200000);
    log_printf("COLOR %s midN n=%lu RGB=%lu,%lu,%lu\n",
               tag,(unsigned long)mnn,
               (unsigned long)(mnn?mnr/mnn:0),(unsigned long)(mnn?mng/mnn:0),
               (unsigned long)(mnn?mnb/mnn:0));
    delay_us(200000);
    log_printf("COLOR %s brightL %lu,%lu,%lu R %lu,%lu,%lu\n", tag,
               (unsigned long)(ln?lr/ln:0),(unsigned long)(ln?lg/ln:0),
               (unsigned long)(ln?lb/ln:0),(unsigned long)(rn?rr/rn:0),
               (unsigned long)(rn?rgc/rn:0),(unsigned long)(rn?rb/rn:0));
    delay_us(200000);
    for (int bi=0; bi<5; bi++) {
        static const char *bn_[5]={"Y<60","Y60-100","Y100-140","Y140-180","Y180+"};
        log_printf("COLOR %s band %s n=%lu %lu,%lu,%lu m=%lu\n", tag, bn_[bi],
                   (unsigned long)band_n[bi],
                   (unsigned long)(band_n[bi]?band_r[bi]/band_n[bi]:0),
                   (unsigned long)(band_n[bi]?band_g[bi]/band_n[bi]:0),
                   (unsigned long)(band_n[bi]?band_b[bi]/band_n[bi]:0),
                   (unsigned long)(band_n[bi]?band_mag[bi]*1000/band_n[bi]:0));
        delay_us(200000);
    }
    log_printf("COLOR %s chr=%lu viv=%lu amag=%lu mmag=%lu\n", tag,
               (unsigned long)(n?chroma_sum/n:0),
               (unsigned long)(n?vivid_n*1000/n:0),
               (unsigned long)(n?all_mag*1000/n:0),
               (unsigned long)((band_n[1]+band_n[2])?(band_mag[1]+band_mag[2])*1000/(band_n[1]+band_n[2]):0));
    delay_us(250000);
    log_printf("COLOR %s clip|dG|x100=%lu n=%lu\n", tag,
               (unsigned long)(cdn?cdiff*100/cdn:0),(unsigned long)cdn);
    delay_us(200000);
    for (int cy = 0; cy < 6; cy++) {
        log_printf("COLOR %s grid%d:", tag, cy);
        for (int cx = 0; cx < 8; cx++) {
            int c = cy*8+cx;
            uint32_t cn = 1600;
            log_printf(" %02lx%02lx%02lx",
                       (unsigned long)(cell_r[c]/cn),
                       (unsigned long)(cell_g[c]/cn),
                       (unsigned long)(cell_b[c]/cn));
        }
        log_printf("\n");
        delay_us(250000);
    }
}

/* Closed-loop manual AWB: scale R/B gains so the measured bright
 * (white-wall) mean becomes neutral w.r.t. G. One iteration per call;
 * caller repeats after settling. Gains clamped to [256, 4095]. */
static void apply_manual_awb_correction(const char *tag)
{
    uint32_t rg = cam_read16_gain(0x3400);
    uint32_t gg = cam_read16_gain(0x3402);
    uint32_t bg = cam_read16_gain(0x3404);
    if (!last_bright_n || !last_bright_r || !last_bright_b) {
        log_printf("COLOR %s manual AWB skipped (no bright stats)\n", tag);
        return;
    }
    uint32_t nrg = rg * last_bright_g / last_bright_r;
    uint32_t nbg = bg * last_bright_g / last_bright_b;
    if (nrg < 256) nrg = 256; if (nrg > 4095) nrg = 4095;
    if (nbg < 256) nbg = 256; if (nbg > 4095) nbg = 4095;
    cam_write(0x3406, 0x01);              /* manual AWB gain */
    cam_write(0x3400, (uint8_t)(nrg >> 8));
    cam_write(0x3401, (uint8_t)nrg);
    cam_write(0x3402, (uint8_t)(gg >> 8));
    cam_write(0x3403, (uint8_t)gg);
    cam_write(0x3404, (uint8_t)(nbg >> 8));
    cam_write(0x3405, (uint8_t)nbg);
    log_printf("COLOR %s manual AWB: R %lu->%lu G=%lu B %lu->%lu (bright %lu,%lu,%lu)\n",
               tag,(unsigned long)rg,(unsigned long)nrg,(unsigned long)gg,
               (unsigned long)bg,(unsigned long)nbg,
               (unsigned long)last_bright_r,(unsigned long)last_bright_g,
               (unsigned long)last_bright_b);
}


/* ---------------- Framebuffer dump (fbdump variant) ----------------
 * Freeze capture + buffer manager, then stream the displaying
 * surface (640x480 RGB565, little-endian uint16) as base64 over
 * JTAG UART between FBDUMP_BEGIN/FBDUMP_END markers, with CRC32
 * of the raw bytes in the footer. Blocking TX: host terminal must
 * be attached (run_dump.sh). Display keeps scanning the frozen
 * surface during the dump. */
static int dump_putc(char c)
{
    uint32_t spin = 0;
    while ((IORD_32DIRECT(JTAG_UART_BASE, 4) >> 16) == 0) {
        if (++spin > 200000000u) return 0;  /* no host: abort */
    }
    IOWR_32DIRECT(JTAG_UART_BASE, 0, (uint8_t)c);
    return 1;
}
static int dump_puts(const char *str)
{
    while (*str) if (!dump_putc(*str++)) return 0;
    return 1;
}
static uint32_t crc32_update(uint32_t crc, uint8_t b)
{
    crc ^= b;
    for (int i = 0; i < 8; i++)
        crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    return crc;
}

/* Color-bar calibration (2026-12-28, user proposal): upper half =
 * OV5640 internal color bar (0x503d=0x80) as captured through the
 * adopted ISP config, frozen; lower half = CPU-drawn reference bars
 * with nominal RGB values, same order (white yellow cyan green
 * magenta red blue black, 80 px each). Lighting/scene independent. */
static void calib_compose(volatile uint16_t *fb)
{
    static const uint16_t ref[8] = {
        0xFFFF, /* white   255,255,255 */
        0xFFE0, /* yellow  255,255,0   */
        0x07FF, /* cyan    0,255,255   */
        0x07E0, /* green   0,255,0     */
        0xF81F, /* magenta 255,0,255   */
        0xF800, /* red     255,0,0     */
        0x001F, /* blue    0,0,255     */
        0x0000, /* black   0,0,0       */
    };
    for (int y = 240; y < 242; y++)
        for (int x = 0; x < H_ACTIVE; x++)
            fb[y * H_ACTIVE + x] = 0x7BEF; /* gray separator */
    /* Boundaries measured from sensor bar transitions. */
    static const int edge[9] = {0,74,157,239,320,402,483,566,640};
    for (int y = 242; y < V_ACTIVE; y++)
        for (int b = 0; b < 8; b++)
            for (int x = edge[b]; x < edge[b+1]; x++)
                fb[y * H_ACTIVE + x] = ref[b];
}
static void dump_framebuffer(void)
{
    static const char b64[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    /* Freeze: stop capture writer and both manager IRQs. The
     * displaying surface is never written by capture, and with
     * VSYNC IRQ off the read shadow cannot change. */
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_IRQ_ENABLE, 0u);
    IOWR_32DIRECT(FB_CTRL_BASE, FB_IRQ_ENABLE, 0u);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Au);  /* enable=0 */
    delay_us(200000);
    int disp = displaying_idx;
    uint32_t active = IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE);
    int act_idx = base_idx(active);
    if (act_idx >= 0 && act_idx < N_SURF) disp = act_idx;
    if (disp < 0 || disp >= N_SURF) disp = 0;
    volatile uint16_t *fb = (volatile uint16_t *)surf_base(disp);
    calib_compose(fb);  /* lower half = reference bars */
    uint32_t total = (uint32_t)H_ACTIVE * V_ACTIVE * 2u;
    log_printf("FBDUMP_META surf=%d base=0x%lx w=%d h=%d fmt=rgb565le bytes=%lu good=%lu bad=%lu\n",
               disp, (unsigned long)surf_base(disp), H_ACTIVE, V_ACTIVE,
               (unsigned long)total, (unsigned long)good_frame_cnt,
               (unsigned long)bad_word_drop_cnt);
    delay_us(200000);
    if (!dump_puts("\nFBDUMP_BEGIN\n")) goto abort;
    uint32_t crc = 0xFFFFFFFFu;
    uint8_t trio[3];
    int tn = 0, col = 0;
    for (uint32_t i = 0; i < H_ACTIVE * V_ACTIVE; i++) {
        uint16_t px = fb[i];
        uint8_t bytes[2] = {(uint8_t)px, (uint8_t)(px >> 8)};
        for (int k = 0; k < 2; k++) {
            crc = crc32_update(crc, bytes[k]);
            trio[tn++] = bytes[k];
            if (tn == 3) {
                char out[4];
                out[0] = b64[trio[0] >> 2];
                out[1] = b64[((trio[0] & 3) << 4) | (trio[1] >> 4)];
                out[2] = b64[((trio[1] & 15) << 2) | (trio[2] >> 6)];
                out[3] = b64[trio[2] & 63];
                for (int j = 0; j < 4; j++) {
                    if (!dump_putc(out[j])) goto abort;
                    if (++col >= 76) { if (!dump_putc('\n')) goto abort; col = 0; }
                }
                tn = 0;
            }
        }
    }
    if (tn) {  /* total is multiple of 2; 614400 % 3 == 0, so unused */
        char out[4] = {'=','=','=','='};
        out[0] = b64[trio[0] >> 2];
        out[1] = b64[((trio[0] & 3) << 4) | (tn > 1 ? trio[1] >> 4 : 0)];
        if (tn > 1) out[2] = b64[(trio[1] & 15) << 2];
        for (int j = 0; j < 4; j++) if (!dump_putc(out[j])) goto abort;
    }
    crc ^= 0xFFFFFFFFu;
    if (!dump_puts("\nFBDUMP_END crc32=0x")) goto abort;
    for (int sh = 28; sh >= 0; sh -= 4) {
        int d = (int)((crc >> sh) & 0xfu);
        if (!dump_putc((char)(d < 10 ? '0' + d : 'a' + d - 10))) goto abort;
    }
    if (!dump_puts("\n")) goto abort;
    /* Calibration display: keep surface frozen (capture stopped,
     * manager IRQs off) so split screen stays on monitor. */
    log_printf("CALIB frozen split-screen displayed\n");
    return;
abort:
    log_printf("\nFBDUMP_ABORT no host terminal\n");
}

/* ISP isolation experiment (2026-12-28): disable one ISP module at
 * a time from candidate A baseline, AEC/AGC frozen at baseline
 * values so brightness/gain do not confound the comparison.
 * 0x5000: b7 LENC, b5 raw gamma, b2 BPC, b1 WPC, b0 CIP (0xa7)
 * 0x5001: b7 SDE, b5 scale, b2 UVA, b1 CMX, b0 AWB (0xa3)
 * (datasheet table 5-1 / app note / Linux ov5640.c)
 * 0x3503: b1 AGC manual, b0 AEC manual. */
static void isp_set(uint8_t v5000, uint8_t v5001, const char *tag)
{
    cam_write(0x5000, v5000);
    cam_write(0x5001, v5001);
    log_printf("ISPSET %s 5000=%02x 5001=%02x good=%lu bad=%lu\n",
               tag, v5000, v5001,
               (unsigned long)good_frame_cnt,
               (unsigned long)bad_word_drop_cnt);
    delay_us(200000);
}
static void freeze_aec_agc(void)
{
    uint8_t e0=0,e1=0,e2=0,ga=0,gb=0;
    cam_read(0x3500,&e0); cam_read(0x3501,&e1); cam_read(0x3502,&e2);
    cam_read(0x350a,&ga); cam_read(0x350b,&gb);
    cam_write(0x3503, 0x03);              /* AEC+AGC manual */
    cam_write(0x3500,e0); cam_write(0x3501,e1); cam_write(0x3502,e2);
    cam_write(0x350a,ga); cam_write(0x350b,gb);
    log_printf("ISPSET freeze AEC/AGC exp=%02x%02x%02x gain=%02x%02x\n",
               e0,e1,e2,ga,gb);
    delay_us(200000);
}
/* CIP tuning experiment (2026-12-28): candidate A baseline (esp CIP),
 * AEC/AGC frozen, then CIP variants in one boot.
 * CIP regs (app note): 0x5300/01 sharpen MT th1/th2, 0x5302/03 sharpen
 * MT offset1/2, 0x5304/05 DNS th1/th2, 0x5306/07 DNS offset1/2,
 * 0x5309/0a sharpen TH th1/th2, 0x530b/0c sharpen TH offset1/2.
 * Linux/app-note values: 08,30,10,00,08,30,08,16,-,08,30,04,06.
 * esp32-camera overwrites 5302=30,5303=10,5306=1c,5307=2c,5308=25
 * (stronger sharpen MT + DNS offsets). 0x5308 kept at 0x25 for all. */
static void cip_set(const char *tag, uint8_t v5302, uint8_t v5303,
                    uint8_t v5306, uint8_t v5307)
{
    cam_write(0x5000, 0xa7);              /* CIP on */
    cam_write(0x5300, 0x08); cam_write(0x5301, 0x30);
    cam_write(0x5302, v5302); cam_write(0x5303, v5303);
    cam_write(0x5304, 0x08); cam_write(0x5305, 0x30);
    cam_write(0x5306, v5306); cam_write(0x5307, v5307);
    cam_write(0x5308, 0x25);
    cam_write(0x5309, 0x08); cam_write(0x530a, 0x30);
    cam_write(0x530b, 0x04); cam_write(0x530c, 0x06);
    log_printf("CIPSET %s 5302=%02x 5303=%02x 5306=%02x 5307=%02x good=%lu bad=%lu\n",
               tag, v5302, v5303, v5306, v5307,
               (unsigned long)good_frame_cnt,
               (unsigned long)bad_word_drop_cnt);
    delay_us(200000);
}
/* Midtone-magenta improvement experiment (2026-12-28).
 * Baseline adopted config, AEC/AGC frozen after settle, then one
 * candidate at a time (register basis: datasheet/app note/Linux):
 *  SATV40   SDE sat V 0x5584 0x10->0x40 (sat U already 0x40 neutral)
 *  SAT30    SDE sat U/V 0x30/0x30 (saturation -1, app note table)
 *  CMX_ESP  esp32-camera color matrix coefficients
 *  GAM_ESP  esp32-camera gamma curve
 *  GAM_LIFT linux gamma with mid points raised (5483-5486 +0x10/0x0d/0x0d/0x0d)
 *  AWB_MID  manual AWB R x0.88, B x0.90 (midtone-targeted)
 *  GAIN_UP  manual gain x1.5 (equivalent brightness of AEC target up;
 *           shutter already at max, AEC target regs 0x3a0f/10/1b/1e)
 * Each candidate restored before the next; BASE2 re-measured at end. */
static uint32_t frozen_gain10;
static void mid_set(const char *tag, const struct reg_val *tbl, size_t n)
{
    int nack = color_write_table(tbl, n);
    log_printf("MIDSET %s nack=%d good=%lu bad=%lu\n", tag, nack,
               (unsigned long)good_frame_cnt,
               (unsigned long)bad_word_drop_cnt);
    delay_us(200000);
}
#define MID_TBL(tag, tbl) mid_set(tag, tbl, sizeof(tbl)/sizeof(tbl[0]))
static const struct reg_val sat_base_tbl[] = {{0x5583,0x40},{0x5584,0x10}};
static const struct reg_val satv40_tbl[]   = {{0x5583,0x40},{0x5584,0x40}};
static const struct reg_val sat30_tbl[]    = {{0x5583,0x30},{0x5584,0x30}};
static const struct reg_val gamma_lift_tbl[] = {
    {0x5480,0x01},{0x5481,0x0c},{0x5482,0x1e},{0x5483,0x38},
    {0x5484,0x5e},{0x5485,0x72},{0x5486,0x7e},{0x5487,0x84},
    {0x5488,0x8d},{0x5489,0x96},{0x548a,0x9f},{0x548b,0xad},
    {0x548c,0xba},{0x548d,0xcd},{0x548e,0xdd},{0x548f,0xea},
    {0x5490,0x1d},
};
static const struct reg_val gamma_lift2_tbl[] = {
    {0x5480,0x01},{0x5481,0x10},{0x5482,0x26},{0x5483,0x44},
    {0x5484,0x6a},{0x5485,0x7e},{0x5486,0x88},{0x5487,0x8e},
    {0x5488,0x96},{0x5489,0x9e},{0x548a,0xa6},{0x548b,0xb4},
    {0x548c,0xc0},{0x548d,0xcd},{0x548e,0xdd},{0x548f,0xea},
    {0x5490,0x1d},
};
static const struct reg_val satv00_tbl[] = {{0x5583,0x40},{0x5584,0x00}};
static const struct reg_val satdown_tbl[]  = {{0x5583,0x30},{0x5584,0x08}};
static const struct reg_val satdown2_tbl[] = {{0x5583,0x20},{0x5584,0x05}};
static const struct reg_val gamma_lift3_tbl[] = {
    {0x5480,0x01},{0x5481,0x18},{0x5482,0x34},{0x5483,0x54},
    {0x5484,0x78},{0x5485,0x88},{0x5486,0x92},{0x5487,0x98},
    {0x5488,0xa0},{0x5489,0xa8},{0x548a,0xb0},{0x548b,0xbc},
    {0x548c,0xc6},{0x548d,0xd2},{0x548e,0xdd},{0x548f,0xea},
    {0x5490,0x1d},
};
static void awb_set(uint32_t r, uint32_t b, const char *tag)
{
    cam_write(0x3406, 0x01);
    cam_write(0x3400, (uint8_t)(r>>8)); cam_write(0x3401, (uint8_t)r);
    cam_write(0x3402, 0x04);            cam_write(0x3403, 0x00);
    cam_write(0x3404, (uint8_t)(b>>8)); cam_write(0x3405, (uint8_t)b);
    log_printf("MIDSET %s AWB R=%lu G=1024 B=%lu\n", tag,
               (unsigned long)r, (unsigned long)b);
    delay_us(200000);
}
static void gain_set(uint32_t gain10, const char *tag)
{
    cam_write(0x350a, (uint8_t)((gain10>>8)&3));
    cam_write(0x350b, (uint8_t)gain10);
    log_printf("MIDSET %s gain10=%lu\n", tag, (unsigned long)gain10);
    delay_us(200000);
}
/* Shadow-magenta additional tuning (2026-12-28 evening).
 * Adopted baseline: gamma lift2 + sat 30/08. Candidates target the
 * Y60-140 band that a shadow falls into:
 *  LIFTLO    gamma low-mid points raised further (5481-84), upper
 *            curve = lift2 (shadow lift without washing bright)
 *  LIFT25    halfway between lift2 and lift3 (lift3 alone washed)
 *  SAT20     SDE sat 20/05, SAT10 = 10/03 (stronger desaturation)
 *  CMXHALF   CMX coefficients halfway Linux->esp
 * AEC/AGC frozen after BASE so brightness does not confound. */
static const struct reg_val gamma_liftlo_tbl[] = {
    {0x5480,0x01},{0x5481,0x18},{0x5482,0x34},{0x5483,0x54},
    {0x5484,0x78},{0x5485,0x7e},{0x5486,0x88},{0x5487,0x8e},
    {0x5488,0x96},{0x5489,0x9e},{0x548a,0xa6},{0x548b,0xb4},
    {0x548c,0xc0},{0x548d,0xcd},{0x548e,0xdd},{0x548f,0xea},
    {0x5490,0x1d},
};
static const struct reg_val gamma_lift25_tbl[] = {
    {0x5480,0x01},{0x5481,0x14},{0x5482,0x2d},{0x5483,0x4c},
    {0x5484,0x71},{0x5485,0x83},{0x5486,0x8d},{0x5487,0x93},
    {0x5488,0x9b},{0x5489,0xa3},{0x548a,0xab},{0x548b,0xb8},
    {0x548c,0xc3},{0x548d,0xd0},{0x548e,0xdd},{0x548f,0xea},
    {0x5490,0x1d},
};
static const struct reg_val sat10_tbl[] = {{0x5583,0x10},{0x5584,0x03}};
static const struct reg_val sat25_tbl[] = {{0x5583,0x30},{0x5584,0x18}}; /* adopted SDE */
static const struct reg_val cmx_half_tbl[] = {
    {0x5381,0x1e},{0x5382,0x5b},{0x5383,0x0e},{0x5384,0x08},
    {0x5385,0x7a},{0x5386,0x82},{0x5387,0x77},{0x5388,0x62},
    {0x5389,0x15},{0x538a,0x01},{0x538b,0x98},
};

/* ISP stage isolation on color-bar calibration (2026-12-28 eve).
 * One stage at a time returned to plain/Linux state from adopted
 * config, AEC/AGC frozen, bars measured from displaying surface.
 * Stripe metric: cyan G / magenta B mean range over (x-y)%7 classes
 * and fraction above 180 (permille). */
static void calib_measure(const char *tag)
{
    static const int edge[9] = {0,74,157,239,320,402,483,566,640};
    static const char *names[8] = {"W","Y","C","G","M","R","B","K"};
    int disp = displaying_idx;
    uint32_t active = IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE);
    int act_idx = base_idx(active);
    if (act_idx >= 0 && act_idx < N_SURF) disp = act_idx;
    if (disp < 0 || disp >= N_SURF) disp = 0;
    volatile uint16_t *fb = (volatile uint16_t *)surf_base(disp);
    uint8_t v5000=0, v5001=0;
    cam_read(0x5000,&v5000); cam_read(0x5001,&v5001);
    log_printf("BAR %s 5000=%02x 5001=%02x gains R=%lu G=%lu B=%lu good=%lu bad=%lu\n",
        tag, v5000, v5001,
        (unsigned long)cam_read16_gain(0x3400),
        (unsigned long)cam_read16_gain(0x3402),
        (unsigned long)cam_read16_gain(0x3404),
        (unsigned long)good_frame_cnt,
        (unsigned long)bad_word_drop_cnt);
    delay_us(300000);
    for (int b = 0; b < 8; b++) {
        uint32_t sr=0, sg=0, sb=0, n=0;
        uint32_t cls_sum[7]={0}, cls_n[7]={0}, hi=0;
        for (int y = 30; y < 210; y++)
            for (int x = edge[b]+6; x < edge[b+1]-6; x++) {
                uint16_t px = fb[y*H_ACTIVE+x];
                uint32_t r=((px>>11)&31u)*255u/31u;
                uint32_t g=((px>>5)&63u)*255u/63u;
                uint32_t bl=(px&31u)*255u/31u;
                sr+=r; sg+=g; sb+=bl; n++;
                int c = (x-y)%7; if (c<0) c+=7;
                if (b==2) { cls_sum[c]+=g; cls_n[c]++; if (g>180) hi++; }
                if (b==4) { cls_sum[c]+=bl; cls_n[c]++; if (bl>180) hi++; }
            }
        log_printf("BAR %s %s %lu,%lu,%lu", tag, names[b],
            (unsigned long)(sr/n),(unsigned long)(sg/n),(unsigned long)(sb/n));
        if (b==2 || b==4) {
            uint32_t mn=999, mx=0;
            for (int c=0;c<7;c++) { uint32_t m=cls_n[c]?cls_sum[c]/cls_n[c]:0;
                if (m<mn) mn=m; if (m>mx) mx=m; }
            log_printf(" stripe_rng=%lu-%lu hi_pm=%lu",
                (unsigned long)mn,(unsigned long)mx,
                (unsigned long)(hi*1000/n));
        }
        log_printf("\n");
        delay_us(300000);
    }
}
static void calib_restore_adopted(void)
{
    cam_write(0x5000,0xa7); cam_write(0x5001,0xa3);
    cam_write(0x3406,0x01);
    cam_write(0x3400,0x04); cam_write(0x3401,0x6e);
    cam_write(0x3402,0x04); cam_write(0x3403,0x00);
    cam_write(0x3404,0x05); cam_write(0x3405,0xd8);
    COLOR_TBL(cip_esp_tbl);
    COLOR_TBL(gamma_lift25_tbl);
    COLOR_TBL(sat25_tbl);
    COLOR_TBL(cmx_linux_tbl);
    log_printf("BAR restore adopted\n");
    delay_us(200000);
}
__attribute__((optimize("Os"))) static void color_experiment_tick(int tick)
{
    switch (tick) {
    case 8: cam_write(0x503d,0x80); break;
    case 11: freeze_aec_agc(); break;
    case 14: calib_measure("SDE_ADOPT30_18"); break;
    case 20: dump_framebuffer(); break;
    default: break;
    }
}
int main(void)
{
    log_printf("\n=== OV5640 -> LPDDR2 triple-buffer -> HDMI 480p v3-color (experiment) "
           "(EK-10M50F484) ===\n");

    uint32_t status = 0;
    for (int i = 0; i < 500; i++) {
        status = IORD_32DIRECT(STATUS_BASE, 0);
        if (status & 1u) break;
        delay_us(10000);
    }
    log_printf("LPDDR2 status=0x%lx init_done=%d cal_success=%d cal_fail=%d\n",
           (unsigned long)status, (int)(status & 1u),
           (int)((status >> 1) & 1u), (int)((status >> 2) & 1u));
    if (!(status & 2u)) {
        log_printf("ERROR: LPDDR2 calibration not successful\n");
        return 1;
    }

    volatile uint32_t *mem = (volatile uint32_t *)LPDDR2_BASE;
    int errors = 0;
    for (uint32_t off = 0; off < LPDDR2_SIZE; off += 1024u * 1024u)
        mem[off / 4] = 0xA5A50000u | (off >> 16);
    for (uint32_t off = 0; off < LPDDR2_SIZE; off += 1024u * 1024u)
        if (mem[off / 4] != (0xA5A50000u | (off >> 16))) errors++;
    log_printf("LPDDR2 memtest (scattered): %s (errors=%d)\n",
           errors ? "FAIL" : "PASS", errors);
    if (errors) return 1;

    for (int i = 0; i < N_SURF; i++)
        draw_pattern((volatile uint16_t *)surf_base(i));
    log_printf("Test pattern written to 3 framebuffer surfaces\n");

    /* Manager initial state: 0 displaying (pattern), 1 writing, 2 free. */
    surf_state[0] = SURF_DISPLAYING; displaying_idx = 0;
    surf_state[1] = SURF_WRITING;    writing_idx = 1;
    surf_state[2] = SURF_FREE;
    queued_idx = -1;

    /* cam_capture: triple mode, href-gap sync, posedge, disabled. */
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_BUF0, FB0_BASE);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_BUF1, FB1_BASE);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_BUF2, FB2_BASE);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_WR_SHADOW, FB1_BASE);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Au);

    int rc1 = alt_ic_isr_register(0, IRQ_FB_VSYNC, vsync_isr, NULL, NULL);
    int rc2 = alt_ic_isr_register(0, IRQ_CAM_CAPTURE, capture_isr,
                                  NULL, NULL);
    log_printf("alt_ic_isr_register vsync(IRQ%d)=%d capture(IRQ%d)=%d\n",
           IRQ_FB_VSYNC, rc1, IRQ_CAM_CAPTURE, rc2);
    alt_irq_cpu_enable_interrupts();

    /* fb_reader: SW-managed read shadow (not legacy hw base). */
    IOWR_32DIRECT(FB_CTRL_BASE, FB_RD_SHADOW, FB0_BASE);
    IOWR_32DIRECT(FB_CTRL_BASE, FB_STRIDE, STRIDE_PIX * 2);
    IOWR_32DIRECT(FB_CTRL_BASE, FB_IRQ_STATUS, 0x3u);
    IOWR_32DIRECT(FB_CTRL_BASE, FB_IRQ_ENABLE, 0x1u);  /* vsync only */
    IOWR_32DIRECT(FB_CTRL_BASE, FB_CTRL, 0x1u);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_IRQ_STATUS, 0x1u);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_IRQ_ENABLE, 0x1u);
    log_printf("fb_reader enabled (triple buffer, vsync+capture IRQs on)\n");

    /* ADV7513 init */
    i2c_dev = alt_avalon_i2c_open(ADV7513_I2C_NAME);
    if (!i2c_dev) { log_printf("ERROR: ADV7513 I2C open failed\n"); return 1; }
    alt_avalon_i2c_master_target_set(i2c_dev, 0x72 >> 1);
    uint8_t v = 0;
    int ack = 0;
    for (int retry = 0; retry < 30 && !ack; retry++) {
        ack = adv_read(0x42, &v);
        if (!ack) delay_us(1000000);
    }
    log_printf("ADV7513 probe: %s reg0x42=0x%02x\n", ack ? "ACK" : "NACK", v);
    if (ack) {
        static const uint8_t init_seq[][2] = {
            {0xD6, 0xC0}, {0x41, 0x10},
            {0x98, 0x03}, {0x9A, 0xE0}, {0x9C, 0x30}, {0x9D, 0x61},
            {0xA2, 0xA4}, {0xA3, 0xA4}, {0xE0, 0xD0}, {0xF9, 0x00},
            {0x15, 0x00}, {0x16, 0x38}, {0x17, 0x02}, {0x18, 0x46},
            {0xAF, 0x04}, {0x97, 0x00},
        };
        int ok = 1;
        for (size_t i = 0; i < sizeof(init_seq) / sizeof(init_seq[0]); i++)
            ok = adv_write(init_seq[i][0], init_seq[i][1]) && ok;
        log_printf("ADV7513 init: %s\n", ok ? "all ACK" : "some NACK");
    }

    /* OV5640 probe + init (480p30 stable settings, unchanged) */
    cam_i2c_dev = alt_avalon_i2c_open(CAM_I2C_NAME);
    if (!cam_i2c_dev) { log_printf("ERROR: CAM I2C open failed\n"); return 1; }
    alt_avalon_i2c_master_target_set(cam_i2c_dev, 0x3c);
    delay_us(50000);
    int cam_ok = 0;
    for (int retry = 0; retry < 10 && !cam_ok; retry++) {
        cam_ok = ov5640_probe();
        if (!cam_ok) delay_us(200000);
    }
    int cam_streaming = 0;
    if (cam_ok) {
        cam_streaming = ov5640_init();
    } else {
        log_printf("ERROR: OV5640 not responding on SCCB\n");
    }

    if (cam_streaming) {
        delay_us(600000);
        log_printf("frame sync: HREF vertical-blank gap, triple mode\n");
        IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Bu);
        log_printf("cam_capture enabled (triple buffer)\n");
    }

    int tick = 0;
    while (1) {
        IOWR_32DIRECT(LED_BASE, 0, (uint32_t)~(tick & 7) & 0x1Fu);
        delay_us(1000000);
        tick++;
        if (cam_streaming)
            color_experiment_tick(tick);
        if ((tick % 5) == 0)
            print_stats();
        if (!cam_streaming && (tick % 10) == 0) {
            if (ov5640_probe()) {
                cam_streaming = ov5640_init();
                if (cam_streaming) {
                    warmup_remaining = 2;
                    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Bu);
                    log_printf("cam_capture enabled (retry path)\n");
                }
            }
        }
    }
    return 0;
}
