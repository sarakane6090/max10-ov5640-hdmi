/* SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This file contains the OV5640 sensor initialization register table
 * derived from the Linux kernel driver drivers/media/i2c/ov5640.c
 * (GPL-2.0-or-later). See NOTICE and LICENSES/GPL-2.0-or-later.txt.
 * The rest of this repository is MIT-licensed; see LICENSE.
 */
/*
 * OV5640 (DVP) -> LPDDR2 double-buffer framebuffer -> HDMI 480p
 * on EK-10M50F484 (MAX 10 + Nios V/m)
 *
 *  - LPDDR2 calibration check + memory test
 *  - Test pattern drawn to both framebuffers (fallback image)
 *  - ADV7513 initialization over altera_avalon_i2c IP
 *  - OV5640 SCCB probe (chip ID) + register initialization
 *    (RGB565 640x480@30fps stable, DVP 8-bit)
 *  - cam_capture RTL writes camera frames to LPDDR2 double buffer;
 *    fb_reader displays the last completed buffer at 480p60
 *
 * OV5640 register tables: Linux kernel drivers/media/i2c/ov5640.c
 * (ov5640_init_setting_30fps_VGA + ov5640_setting_720P_1280_720,
 *  HTS=1892/VTS=740), with DVP/RGB565 overrides:
 *  pad output enable 0x3017/0x3018=0xff, PLL for PCLK 84 MHz
 *  (0x3034=0x1a, 0x3035=0x21, 0x3036=0x69, 0x3037=0x13, 0x3108=0x01,
 *   per OmniVision OV5640 AF Camera Module Application Notes DVP
 *   720p30 section), MIPI off 0x300e=0x00, RGB565 BE 0x4300=0x61,
 *  ISP RGB mux 0x501f=0x01.
 */
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include "io.h"
#include "system.h"
#include "altera_avalon_i2c.h"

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

static void delay_us(uint32_t us)
{
    volatile uint32_t n = us * 3u;
    while (n--) { }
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
                printf("  OV5640 NACK reg 0x%04x val 0x%02x\n",
                       tbl[i].reg, tbl[i].val);
            nack++;
        }
        if (tbl[i].reg == 0x3008 && tbl[i].val == 0x82)
            delay_us(10000);       /* software reset settle */
    }
    printf("OV5640 %s: %u regs, %d NACK\n", name, (unsigned)n, nack);
    return nack;
}

static int ov5640_probe(void)
{
    uint8_t id_hi = 0, id_lo = 0;
    int ok_hi = cam_read(0x300a, &id_hi);
    int ok_lo = cam_read(0x300b, &id_lo);
    printf("OV5640 probe SCCB 0x3c: ID 0x300a=%s 0x%02x, 0x300b=%s 0x%02x\n",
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
    cam_write(0x3008, 0x02);       /* stream on */
    delay_us(300000);
    static const uint16_t rb[] = {0x3034,0x3035,0x3036,0x3037,0x3108,
        0x3824,0x3808,0x3809,0x380a,0x380b,0x380c,0x380d,0x380e,0x380f,
        0x3814,0x3815,0x3820,0x3821,0x4300,0x501f,0x5001,0x460b,0x460c,
        0x4837,0x300e,0x4740,0x3017,0x3018,0x4600,0x4601,0x4602,0x4603,0x4604,0x4605,0x4606,0x4607,0x4608,0x4609,0x460a,0x3818,0x3819,0x5000,0x503d,0x4741,0x3103,0x3008};
    printf("OV5640 readbacks:");
    for (size_t i = 0; i < sizeof(rb)/sizeof(rb[0]); i++) {
        uint8_t v = 0;
        if (cam_read(rb[i], &v)) printf(" %04x=%02x", rb[i], v);
        else printf(" %04x=NAK", rb[i]);
    }
    printf("\n");
    printf("OV5640 init done (total NACK=%d)\n", nack);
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
            else if (y < 320)
                c = bars[(x * 8) / H_ACTIVE];
            else if (y < 400)
                c = rgb565((x * 255) / H_ACTIVE, 0, 255 - (x * 255) / H_ACTIVE);
            else
                c = rgb565(0, (x * 255) / H_ACTIVE, ((y - 400) * 255) / 80);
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
    printf("%s lines_low=%lu lines_frame=%lu bytes/line=%lu pix/line=%lu "
           "pclk/frame=%lu fps=%lu.%02lu pclk=%lu.%03lu MHz\n",
           tag, (unsigned long)lines_low, (unsigned long)lines_high,
           (unsigned long)bytes_line, (unsigned long)pix_line,
           (unsigned long)pclk_frame,
           (unsigned long)(fps_x100 / 100), (unsigned long)(fps_x100 % 100),
           (unsigned long)(pclk_khz / 1000), (unsigned long)(pclk_khz % 1000));
}

int main(void)
{
    printf("\n=== OV5640 -> LPDDR2 -> HDMI 480p (EK-10M50F484) ===\n");

    uint32_t status = 0;
    for (int i = 0; i < 500; i++) {
        status = IORD_32DIRECT(STATUS_BASE, 0);
        if (status & 1u) break;
        delay_us(10000);
    }
    printf("LPDDR2 status=0x%lx init_done=%d cal_success=%d cal_fail=%d\n",
           (unsigned long)status, (int)(status & 1u),
           (int)((status >> 1) & 1u), (int)((status >> 2) & 1u));
    if (!(status & 2u)) {
        printf("ERROR: LPDDR2 calibration not successful\n");
        return 1;
    }

    volatile uint32_t *mem = (volatile uint32_t *)LPDDR2_BASE;
    int errors = 0;
    for (uint32_t off = 0; off < LPDDR2_SIZE; off += 1024u * 1024u)
        mem[off / 4] = 0xA5A50000u | (off >> 16);
    for (uint32_t off = 0; off < LPDDR2_SIZE; off += 1024u * 1024u)
        if (mem[off / 4] != (0xA5A50000u | (off >> 16))) errors++;
    printf("LPDDR2 memtest (scattered): %s (errors=%d)\n",
           errors ? "FAIL" : "PASS", errors);
    if (errors) return 1;

    draw_pattern((volatile uint16_t *)FB0_BASE);
    draw_pattern((volatile uint16_t *)FB1_BASE);
    printf("Test pattern written to both framebuffers\n");

    /* cam_capture buffer bases, capture disabled for now */
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_BUF0, FB0_BASE);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_BUF1, FB1_BASE);
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0xAu);  /* href_sync, off */ /* vsync blank high */

    /* fb_reader: hardware double-buffer base mode */
    IOWR_32DIRECT(FB_CTRL_BASE, 4, FB0_BASE);
    IOWR_32DIRECT(FB_CTRL_BASE, 16, STRIDE_PIX * 2);
    IOWR_32DIRECT(FB_CTRL_BASE, 0, 0x3u); /* enable + hw base */
    printf("fb_reader enabled (hw double-buffer mode)\n");

    /* ADV7513 init */
    i2c_dev = alt_avalon_i2c_open(ADV7513_I2C_NAME);
    if (!i2c_dev) { printf("ERROR: ADV7513 I2C open failed\n"); return 1; }
    alt_avalon_i2c_master_target_set(i2c_dev, 0x72 >> 1);
    uint8_t v = 0;
    int ack = 0;
    for (int retry = 0; retry < 30 && !ack; retry++) {
        ack = adv_read(0x42, &v);
        if (!ack) delay_us(1000000);
    }
    printf("ADV7513 probe: %s reg0x42=0x%02x\n", ack ? "ACK" : "NACK", v);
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
        printf("ADV7513 init: %s\n", ok ? "all ACK" : "some NACK");
    }

    /* OV5640 probe + init */
    cam_i2c_dev = alt_avalon_i2c_open(CAM_I2C_NAME);
    if (!cam_i2c_dev) { printf("ERROR: CAM I2C open failed\n"); return 1; }
    alt_avalon_i2c_master_target_set(cam_i2c_dev, 0x3c);
    delay_us(50000);               /* XCLK stable */
    int cam_ok = 0;
    for (int retry = 0; retry < 10 && !cam_ok; retry++) {
        cam_ok = ov5640_probe();
        if (!cam_ok) delay_us(200000);
    }
    int cam_streaming = 0;
    if (cam_ok) {
        cam_streaming = ov5640_init();
    } else {
        printf("ERROR: OV5640 not responding on SCCB "
               "(PWDN/RESET/power/XCLK check needed)\n");
    }

    if (cam_streaming) {
        for (int i = 0; i < 5; i++) {
            delay_us(200000);
            printf("write_busy_cyc=%lu overflow_cnt_frame=%lu words/line=%lu\n",
                   (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 24),
                   (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE, 36) >> 16),
                   (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE, 36) & 0xffffu));
            print_cam_stats("cam stats:");
        }
        /* VSYNC did not toggle on this module; sync on HREF gap */
        printf("frame sync: HREF vertical-blank gap\n");
        IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0xBu);  /* en+href_sync+posedge */
        printf("cam_capture enabled\n");
    }

    int tick = 0;
    while (1) {
        IOWR_32DIRECT(LED_BASE, 0, (uint32_t)~(tick & 7) & 0x1Fu);
        if ((tick % 10) == 0) {
            uint32_t cam_frames = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FRAME_CNT);
            uint32_t cam_status = IORD_32DIRECT(CAM_CTRL_BASE, CAM_STATUS);
            uint32_t completed  = IORD_32DIRECT(CAM_CTRL_BASE, CAM_COMPLETED);
            uint32_t fifo_max   = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FIFO_MAX);
            printf("cam_frames=%lu completed=0x%08lx overflow=%lu "
                   "fifo_level=%lu fifo_max=%lu fb_frames=%lu underflow=%lu\n",
                   (unsigned long)cam_frames, (unsigned long)completed,
                   (unsigned long)(cam_status & 1u),
                   (unsigned long)((cam_status >> 2) & 0x7ffu),
                   (unsigned long)fifo_max,
                   (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 8),
                   (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 12));
            print_cam_stats("cam stats:");
            if (cam_streaming && (tick % 50) == 0) {
                /* sample completed framebuffer rows (RGB565) */
                static const int rows[5] = {10, 100, 200, 300, 470};
                printf("fb sample completed=0x%08lx frame_bytes=%lu offset=%lu:",
                       (unsigned long)completed,
                       (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 52),
                       (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 56));
                printf(" pops=%lu pushes=%lu", (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 56), (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 60));
                for (int i = 0; i < 5; i++) {
                    volatile uint16_t *p = (volatile uint16_t *)
                        (completed + rows[i] * 1280 + 320 * 2);
                    printf(" r%d=%04x/%04x", rows[i], p[0], p[100]);
                }
                printf("\n");
                for (int r = 0; r < 8; r++) {
                    volatile uint16_t *p = (volatile uint16_t *)
                        (completed + r * 1280);
                    uint32_t sum = 0;
                    for (int x = 0; x < 640; x += 16) sum += p[x];
                    printf("row%d mean=%04lx px=%04x %04x %04x %04x\n", r,
                           (unsigned long)(sum / 40), p[0], p[160], p[320], p[480]);
                }
            }
            if (!cam_streaming && (tick % 50) == 0 && tick > 0) {
                if (ov5640_probe()) {
                    cam_streaming = ov5640_init();
                    if (cam_streaming) {
                        delay_us(500000);
                        print_cam_stats("cam stats:");
                        uint32_t ll = IORD_32DIRECT(CAM_CTRL_BASE, CAM_LINES_LOW);
                        uint32_t lh = IORD_32DIRECT(CAM_CTRL_BASE, CAM_LINES_HIGH);
                        uint32_t pol = (ll >= lh) ? 0x2u : 0x0u;
                        (void)ll; (void)lh;
                        IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0xBu);
                        printf("cam_capture enabled (retry path)\n");
                    }
                }
            }
        }
        tick++;
        delay_us(100000);
    }
    return 0;
}
