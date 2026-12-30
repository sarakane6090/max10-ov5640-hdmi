/* SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This file contains the OV5640 sensor initialization register table
 * derived from the Linux kernel driver drivers/media/i2c/ov5640.c
 * (GPL-2.0-or-later). See NOTICE and LICENSES/GPL-2.0-or-later.txt.
 * The rest of this repository is MIT-licensed; see LICENSE.
 */
/*
 * OV5640 (DVP) -> LPDDR2 triple-buffer framebuffer -> HDMI 720p v2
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
 * Sensor settings are the 720p15 configuration from ov5640-hdmi
 * (1280x720 RGB565, display 720p60). Buffer management is the
 * interrupt + triple-buffer scheme from ov5640-hdmi-480p-v2.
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
#define CAM_PCLK_FRAME2 108  /* word27, 3824exp */
#define EXP_INIT_S2 0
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
static void log_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    uint32_t spin_budget = 2000u;
    for (const char *c = buf; *c; c++) {
        while ((IORD_32DIRECT(JTAG_UART_BASE, 4) >> 16) == 0) {
            if (spin_budget-- == 0)
                return;  /* no host terminal: drop, never block */
        }
        IOWR_32DIRECT(JTAG_UART_BASE, 0, (uint8_t)*c);
    }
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

/* Linux ov5640.c ov5640_setting_720P_1280_720 */
static const struct reg_val ov5640_720p_tbl[] = {
    {0x3c07,0x07},{0x3c09,0x1c},{0x3c0a,0x9c},{0x3c0b,0x40},
    {0x3814,0x31},{0x3815,0x31},{0x3800,0x00},{0x3801,0x00},
    {0x3802,0x00},{0x3803,0xfa},{0x3804,0x0a},{0x3805,0x3f},
    {0x3806,0x06},{0x3807,0xa9},{0x3810,0x00},{0x3811,0x10},
    {0x3812,0x00},{0x3813,0x04},{0x3618,0x00},{0x3612,0x29},
    {0x3708,0x64},{0x3709,0x52},{0x370c,0x03},{0x3a02,0x02},
    {0x3a03,0xe4},{0x3a08,0x01},{0x3a09,0xbc},{0x3a0a,0x01},
    {0x3a0b,0x72},{0x3a0e,0x01},{0x3a0d,0x02},{0x3a14,0x02},
    {0x3a15,0xe4},{0x4001,0x02},{0x4004,0x02},{0x4407,0x04},
    {0x460b,0x37},{0x460c,0x20},{0x460c,0x22},{0x3824,0x01},{0x4837,0x16}, /* PCLK manual div1 */{0x5001,0x83},
};

/* DVP + RGB565 720p30 overrides (applied last) */
static const struct reg_val ov5640_dvp_tbl[] = {
    {0x3017,0x7f},{0x3018,0xfc},   /* DVP pad output enable */
    #if EXP_INIT_S2
    {0x3034,0x1a},{0x3035,0x41},{0x3036,0xd2},{0x3037,0x13}, /* S2: SCLK42 */
#else
    {0x3034,0x1a},{0x3035,0x41},{0x3036,0x69},{0x3037,0x13}, /* baseline SCLK21 */
#endif
    {0x3108,0x01},                 /* PLL: PCLK 84 MHz @ XCLK 24 MHz */
    {0x300e,0x58},                 /* MIPI powerdown, DVP enable (app note) */
    {0x302e,0x00},{0x4005,0x1a},{0x3c01,0x34},{0x5580,0x06},{0x501d,0x40},
    {0x4300,0x61},{0x501f,0x01},   /* RGB565 big-endian, ISP RGB */
    {0x4740,0x00},                 /* PCLK rising, VSYNC active low */
    #if EXP_INIT_S2
    {0x460c,0x22},{0x3824,0x02},{0x4837,0x16}, /* PCLK=SCLK=42 */
#else
    {0x460c,0x22},{0x3824,0x01},{0x4837,0x16}, /* PCLK=2*SCLK=42 */
#endif
    {0x3808,0x05},{0x3809,0x00},   /* DVPHO = 1280 */
    {0x380a,0x02},{0x380b,0xd0},   /* DVPVO = 720 */
    #if EXP_INIT_S2
    {0x380c,0x0e},{0x380d,0xc4},   /* HTS = 3784 */
#else
    {0x380c,0x07},{0x380d,0x64},   /* HTS = 1892 */
#endif
    {0x380e,0x02},{0x380f,0xe4},   /* VTS = 740 */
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
    nack += write_table(ov5640_720p_tbl,
                        sizeof(ov5640_720p_tbl) / sizeof(ov5640_720p_tbl[0]),
                        "720p table");
    nack += write_table(ov5640_dvp_tbl,
                        sizeof(ov5640_dvp_tbl) / sizeof(ov5640_dvp_tbl[0]),
                        "DVP/RGB565 overrides");
    cam_write(0x3008, 0x02);       /* stream on */
    delay_us(300000);
    static const uint16_t rb[] = {0x3034,0x3035,0x3036,0x3037,0x3108,
        0x3824,0x3808,0x3809,0x380a,0x380b,0x380c,0x380d,0x380e,0x380f,
        0x3814,0x3815,0x3820,0x3821,0x4300,0x501f,0x5001,0x460b,0x460c,
        0x4837,0x300e,0x4740,0x3017,0x3018,0x4600,0x4601,0x4602,0x4603,0x4604,0x4605,0x4606,0x4607,0x4608,0x4609,0x460a,0x3818,0x3819,0x5000,0x503d,0x4741,0x3103,0x3008};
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
static uint16_t rgb565(int r, int g, int b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | ((b & 0xF8) >> 3));
}
static void draw_pattern(volatile uint16_t *fb)
{
    static const uint16_t bars[8] = {
        0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000
    };
    for (int y = 0; y < V_ACTIVE; y++) {
        volatile uint16_t *row = fb + (size_t)y * STRIDE_PIX;
        for (int x = 0; x < H_ACTIVE; x++) {
            uint16_t c;
            if (x < 4 || x >= H_ACTIVE - 4 || y < 4 || y >= V_ACTIVE - 4)
                c = 0xFFFF;
            else if (y < 480)
                c = bars[(x * 8) / H_ACTIVE];
            else if (y < 600)
                c = rgb565((x * 255) / H_ACTIVE, 0, 255 - (x * 255) / H_ACTIVE);
            else
                c = rgb565(0, (x * 255) / H_ACTIVE, ((y - 600) * 255) / 120);
            row[x] = c;
        }
    }
}

static void print_cam_stats(const char *tag)
{
    uint32_t lines_low  = IORD_32DIRECT(CAM_CTRL_BASE, CAM_LINES_LOW);
    uint32_t lines_high = IORD_32DIRECT(CAM_CTRL_BASE, CAM_LINES_HIGH);
    uint32_t bytes_line = IORD_32DIRECT(CAM_CTRL_BASE, CAM_BYTES_LINE);
    uint32_t pix_line   = IORD_32DIRECT(CAM_CTRL_BASE, CAM_PIX_LINE);
    uint32_t pclk_frame = IORD_32DIRECT(CAM_CTRL_BASE, CAM_PCLK_FRAME);
    uint32_t sys_cycles = IORD_32DIRECT(CAM_CTRL_BASE, CAM_SYS_CYCLES);
    uint32_t fps_x100 = sys_cycles ? (uint32_t)(10000000000ull / sys_cycles) : 0;
    uint32_t pclk_khz = sys_cycles ?
        (uint32_t)(((uint64_t)pclk_frame * 50000ull) / sys_cycles) : 0;
    log_printf("%s lines=%lu/%lu bytes/line=%lu pix/line=%lu\n",
           tag, (unsigned long)lines_low, (unsigned long)lines_high,
           (unsigned long)bytes_line, (unsigned long)pix_line);
    delay_us(300000);
    log_printf("%s pclk/frame=%lu fps=%lu.%02lu pclk=%lu.%03luMHz\n",
           tag, (unsigned long)pclk_frame,
           (unsigned long)(fps_x100 / 100), (unsigned long)(fps_x100 % 100),
           (unsigned long)(pclk_khz / 1000), (unsigned long)(pclk_khz % 1000));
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
        if (pops != 230400u || ovf != 0) {
            if (pops != 230400u) bad_word_drop_cnt++;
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

static const char *state_name(int s)
{
    switch (s) {
    case SURF_FREE:       return "FREE";
    case SURF_WRITING:    return "WRIT";
    case SURF_READY:      return "READY";
    case SURF_DISPLAYING: return "DISP";
    default:              return "?";
    }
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
    uint32_t cam_frames = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FRAME_CNT);
    uint32_t cam_status = IORD_32DIRECT(CAM_CTRL_BASE, CAM_STATUS);
    uint32_t wr_status  = IORD_32DIRECT(CAM_CTRL_BASE, CAM_WR_STATUS);
    uint32_t under      = IORD_32DIRECT(FB_CTRL_BASE, FB_UNDERFLOW);
    log_printf("cam frames=%lu overflow=%lu ovf_frame=%lu\n",
           (unsigned long)cam_frames,
           (unsigned long)(cam_status & 1u),
           (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE, 36) >> 16));
    delay_us(300000);
    log_printf("cam words/line=%lu pops=%lu pushes=%lu\n",
           (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE, 36) & 0xffffu),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 56),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 60));
    delay_us(300000);
    log_printf("cam fifo_max=%lu frame_bytes=%lu\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_FIFO_MAX),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 52));
    delay_us(300000);
    print_cam_stats("cam stats:");
    delay_us(300000);
    log_printf("fb frames=%lu underflow=%lu (+%lu)\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_FRAME_CNT),
           (unsigned long)under, (unsigned long)(under - last_under));
    last_under = under;
    delay_us(300000);
    log_printf("fb conflict_fb=%lu conflict_cam=%lu swap=%lu\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_CONFLICT),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_CONFLICT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_SWAP_CNT));
    delay_us(300000);
    log_printf("fb repeat=%lu vsync_isr=%lu capture_isr=%lu\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_REPEAT_CNT),
           (unsigned long)vsync_isr_cnt, (unsigned long)capture_isr_cnt);
    delay_us(300000);
    log_printf("mgr disp=%d queued=%d writing=%d %s/%s/%s\n",
           displaying_idx, queued_idx, writing_idx,
           state_name(surf_state[0]), state_name(surf_state[1]),
           state_name(surf_state[2]));
    delay_us(300000);
    log_printf("mgr active=0x%08lx shadow=0x%08lx\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_RD_SHADOW));
    delay_us(300000);
    log_printf("mgr wr_active=0x%08lx wr_status=0x%lx\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_WR_ACTIVE),
           (unsigned long)wr_status);
    delay_us(300000);
    log_printf("mgr queue=%lu assign=%lu drop_ready=%lu\n",
           (unsigned long)queue_cnt, (unsigned long)assign_cnt,
           (unsigned long)drop_ready_cnt);
    delay_us(300000);
    log_printf("mgr late_drop=%lu missed=%lu warmup=%lu\n",
           (unsigned long)late_drop_cnt,
           (unsigned long)missed_capture_cnt,
           (unsigned long)warmup_drop_cnt);
    delay_us(300000);
    log_printf("mgr repeat_sw=%lu err=%lu good=%lu\n",
           (unsigned long)repeat_sw_cnt,
           (unsigned long)mgr_error_cnt,
           (unsigned long)good_frame_cnt);
    delay_us(300000);
    log_printf("mgr bad_word_drop=%lu ovf_drop=%lu\n",
           (unsigned long)bad_word_drop_cnt,
           (unsigned long)ovf_drop_cnt);
    delay_us(300000);
    log_printf("hw shadow_apply=%lu shadow_late=%lu\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_SHADOW_APPLY),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_SHADOW_LATE));
    delay_us(300000);
    log_printf("hw reuse=%lu cap_irq=%lu vsync_irq=%lu\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_REUSE_FB),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_IRQ_CNT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_VSYNC_IRQS));
}

/* ---- 0x3824 experiment stages (2026-12-29) ----
 * S0 baseline v2: mult105 SCLK21, 3824=01 PCLK=2*SCLK=42, HTS1892, 15fps
 * S1 3824=02 only: PCLK=SCLK=21 (byte rate halved, truncation expected)
 * S2 equiv15: mult210 SCLK42, HTS3784, 3824=02 PCLK42, 15fps
 * S3 rgb30 old: mult210 SCLK42, HTS1892, 3824=01 PCLK84, 30fps
 * Color/ISP settings are untouched in all stages. */
static void exp_apply(const char *name, const struct reg_val *t, size_t n)
{
    int nack = 0;
    cam_write(0x3008, 0x42);
    for (size_t i = 0; i < n; i++)
        if (!cam_write(t[i].reg, t[i].val)) nack++;
    cam_write(0x3008, 0x02);
    warmup_remaining = 2;
    log_printf("EXP %s applied nack=%d\n", name, nack);
    delay_us(2000000);
}
static uint32_t exp_measure(const char *name, int secs)
{
    uint32_t g0=good_frame_cnt,b0=bad_word_drop_cnt,o0=ovf_drop_cnt;
    uint32_t l0=late_drop_cnt,m0=missed_capture_cnt;
    uint32_t cf0=IORD_32DIRECT(FB_CTRL_BASE,FB_CONFLICT);
    uint32_t cc0=IORD_32DIRECT(CAM_CTRL_BASE,CAM_CONFLICT);
    uint32_t u0=IORD_32DIRECT(FB_CTRL_BASE,FB_UNDERFLOW);
    uint32_t sw0=IORD_32DIRECT(FB_CTRL_BASE,FB_SWAP_CNT);
    uint32_t f0=IORD_32DIRECT(CAM_CTRL_BASE,CAM_FRAME_CNT);
    for (int i=0;i<secs;i++) delay_us(1000000);
    uint32_t sys=IORD_32DIRECT(CAM_CTRL_BASE,CAM_SYS_CYCLES);
    uint32_t ppf=IORD_32DIRECT(CAM_CTRL_BASE,CAM_PCLK_FRAME2);
    uint32_t fps100=sys?(uint32_t)(10000000000ull/sys):0;
    uint32_t pclk_khz=sys?(uint32_t)(((uint64_t)ppf*100000ull)/sys):0;
    uint8_t gain=0,e1=0,e2=0,r3824=0;
    cam_read(0x350b,&gain); cam_read(0x3501,&e1); cam_read(0x3502,&e2);
    cam_read(0x3824,&r3824);
    log_printf("EXP %s fps=%lu.%02lu pclk=%lu.%03luMHz ppf=%lu 3824=%02x\n",
        name,(unsigned long)(fps100/100),(unsigned long)(fps100%100),
        (unsigned long)(pclk_khz/1000),(unsigned long)(pclk_khz%1000),
        (unsigned long)ppf,r3824);
    delay_us(300000);
    log_printf("EXP %s fr+=%lu good+=%lu bad+=%lu ovf+=%lu\n",
        name,(unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE,CAM_FRAME_CNT)-f0),
        (unsigned long)(good_frame_cnt-g0),(unsigned long)(bad_word_drop_cnt-b0),
        (unsigned long)(ovf_drop_cnt-o0));
    delay_us(300000);
    log_printf("EXP %s pops=%lu wl=%lu bl=%lu pl=%lu ln=%lu\n",
        name,(unsigned long)IORD_32DIRECT(CAM_CTRL_BASE,56),
        (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE,36)&0xffffu),
        (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE,CAM_BYTES_LINE),
        (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE,CAM_PIX_LINE),
        (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE,CAM_LINES_LOW));
    delay_us(300000);
    log_printf("EXP %s fifo=%lu conf+=%lu/%lu und+=%lu sw+=%lu g=%02x e=%02x%02x\n",
        name,(unsigned long)IORD_32DIRECT(CAM_CTRL_BASE,CAM_FIFO_MAX),
        (unsigned long)(IORD_32DIRECT(FB_CTRL_BASE,FB_CONFLICT)-cf0),
        (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE,CAM_CONFLICT)-cc0),
        (unsigned long)(IORD_32DIRECT(FB_CTRL_BASE,FB_UNDERFLOW)-u0),
        (unsigned long)(IORD_32DIRECT(FB_CTRL_BASE,FB_SWAP_CNT)-sw0),
        gain,e1,e2);
    delay_us(300000);
    /* FB average over displaying surface (grid sample) */
    int disp=displaying_idx;
    if (disp>=0 && disp<N_SURF) {
        uint32_t sr=0,sg=0,sb=0,cnt=0;
        volatile uint16_t *fb=(volatile uint16_t*)surf_base(disp);
        for (int y=20;y<720;y+=20) for (int x=20;x<1280;x+=20) {
            uint16_t v=fb[y*1280+x];
            sr+=((v>>11)&31)*255/31; sg+=((v>>5)&63)*255/63; sb+=(v&31)*255/31; cnt++;
        }
        log_printf("EXP %s fbavg=%lu,%lu,%lu disp=%d\n",name,
            (unsigned long)(sr/cnt),(unsigned long)(sg/cnt),
            (unsigned long)(sb/cnt),disp);
        delay_us(300000);
    }
    return good_frame_cnt - g0;
}
static const struct reg_val exp_s1[]={{0x3036,0x69},{0x380c,0x07},{0x380d,0x64},{0x3824,0x02}};
static const struct reg_val exp_s2[]={{0x3035,0x41},{0x3036,0xd2},{0x380c,0x0e},{0x380d,0xc4},{0x3824,0x02}};
static const struct reg_val exp_s3[]={{0x3036,0xd2},{0x380c,0x07},{0x380d,0x64},{0x3824,0x01}};
static const struct reg_val exp_s4[]={{0x3035,0x21},{0x3036,0x54},{0x380c,0x0b},{0x380d,0xd0},{0x3824,0x02}};
static const struct reg_val exp_s4b[]={{0x3035,0x41},{0x3036,0x54},{0x380c,0x05},{0x380d,0xe8},{0x3824,0x01}};
static const struct reg_val exp_base[]={{0x3036,0x69},{0x380c,0x07},{0x380d,0x64},{0x3824,0x01}};

int main(void)
{
    log_printf("\n=== OV5640 -> LPDDR2 triple-buffer -> HDMI 720p v2 "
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
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Eu);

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

    /* OV5640 probe + init (720p15 settings from ov5640-hdmi) */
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
        for (int i = 0; i < 3; i++) {
            delay_us(200000);
            print_cam_stats("cam stats (pre-enable):");
        }
        log_printf("frame sync: HREF vertical-blank gap, triple mode\n");
        IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Fu);
        log_printf("cam_capture enabled (triple buffer)\n");
    }

    if (cam_streaming) {
        delay_us(5000000);
#if EXP_INIT_S2
        exp_measure("INIT-S2", 12);
        exp_apply("S4-pclk33", exp_s4, sizeof(exp_s4)/sizeof(exp_s4[0]));
        exp_measure("S4-pclk33", 12);
        exp_apply("S4b-pclk33", exp_s4b, sizeof(exp_s4b)/sizeof(exp_s4b[0]));
        exp_measure("S4b-pclk33", 12);
        exp_apply("S2-again", exp_s2, sizeof(exp_s2)/sizeof(exp_s2[0]));
        exp_measure("S2-again", 12);
#else
        exp_measure("INIT-BASE", 25);
#endif
        log_printf("EXP done init-ab\n");
    }
    int tick = 0;
    while (1) {
        IOWR_32DIRECT(LED_BASE, 0, (uint32_t)~(tick & 7) & 0x1Fu);
        delay_us(1000000);
        tick++;
        if ((tick % 5) == 0)
            print_stats();
        if (cam_streaming && (tick % 10) == 0) {
            int disp = displaying_idx;
            if (disp >= 0 && disp < N_SURF) {
                static const int rows[5] = {10, 100, 200, 300, 470};
                log_printf("fb sample disp=%d base=0x%08lx:",
                       disp, (unsigned long)surf_base(disp));
                for (int i = 0; i < 5; i++) {
                    volatile uint16_t *pp = (volatile uint16_t *)
                        (surf_base(disp) + rows[i] * 1280 + 320 * 2);
                    log_printf(" r%d=%04x/%04x", rows[i], pp[0], pp[100]);
                }
                log_printf("\n");
            }
        }
        if (!cam_streaming && (tick % 10) == 0) {
            if (ov5640_probe()) {
                cam_streaming = ov5640_init();
                if (cam_streaming) {
                    warmup_remaining = 2;
                    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Fu);
                    log_printf("cam_capture enabled (retry path)\n");
                }
            }
        }
    }
    return 0;
}
