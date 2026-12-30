/* SPDX-License-Identifier: MIT */
#include "ov5640.h"
#include "ov5640_tables.h"
#include "../board.h"
#include "../utils/log.h"
#include "altera_avalon_i2c.h"
#include "buffer_manager.h"

static ALT_AVALON_I2C_DEV_t *cam_i2c_dev;

int ov5640_write(uint16_t reg, uint8_t val)
{
    uint8_t tx[3] = {(uint8_t)(reg >> 8), (uint8_t)reg, val};
    return alt_avalon_i2c_master_tx(cam_i2c_dev, tx, 3,
                                    ALT_AVALON_I2C_NO_INTERRUPTS) == 0;
}
int ov5640_read(uint16_t reg, uint8_t *val)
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


/* Linux ov5640.c ov5640_init_setting_30fps_VGA (ISP/AE/AWB/gamma/LENC) */

static int write_table(const struct reg_val *tbl, size_t n, const char *name)
{
    int nack = 0;
    for (size_t i = 0; i < n; i++) {
        if (!ov5640_write(tbl[i].reg, tbl[i].val)) {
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

int ov5640_probe(void)
{
    uint8_t id_hi = 0, id_lo = 0;
    int ok_hi = ov5640_read(0x300a, &id_hi);
    int ok_lo = ov5640_read(0x300b, &id_lo);
    log_printf("OV5640 probe SCCB 0x3c: ID 0x300a=%s 0x%02x, 0x300b=%s 0x%02x\n",
           ok_hi ? "ACK" : "NACK", id_hi, ok_lo ? "ACK" : "NACK", id_lo);
    return ok_hi && ok_lo && id_hi == 0x56 && id_lo == 0x40;
}

int ov5640_init(void)
{
    int nack = 0;
    nack += write_table(ov5640_init_tbl,
                        sizeof(ov5640_init_tbl) / sizeof(ov5640_init_tbl[0]),
                        "init table");
    ov5640_write(0x3008, 0x42);       /* standby while switching mode */
    nack += write_table(ov5640_720p_tbl,
                        sizeof(ov5640_720p_tbl) / sizeof(ov5640_720p_tbl[0]),
                        "720p table");
    nack += write_table(ov5640_dvp_tbl,
                        sizeof(ov5640_dvp_tbl) / sizeof(ov5640_dvp_tbl[0]),
                        "DVP/RGB565 overrides");
    ov5640_write(0x3008, 0x02);       /* stream on */
    delay_us(300000);
    static const uint16_t rb[] = {0x3034,0x3035,0x3036,0x3037,0x3108,
        0x3824,0x3808,0x3809,0x380a,0x380b,0x380c,0x380d,0x380e,0x380f,
        0x3814,0x3815,0x3820,0x3821,0x4300,0x501f,0x5001,0x460b,0x460c,
        0x4837,0x300e,0x4740,0x3017,0x3018,0x302c,0x4600,0x4601,0x4602,0x4603,0x4604,0x4605,0x4606,0x4607,0x4608,0x4609,0x460a,0x3818,0x3819,0x5000,0x503d,0x4741,0x3103,0x3008};
    log_printf("OV5640 readbacks:");
    for (size_t i = 0; i < sizeof(rb)/sizeof(rb[0]); i++) {
        uint8_t v = 0;
        if (ov5640_read(rb[i], &v)) log_printf(" %04x=%02x", rb[i], v);
        else log_printf(" %04x=NAK", rb[i]);
    }
    log_printf("\n");
    log_printf("OV5640 init done (total NACK=%d)\n", nack);
    return 1;
}


/* Write the ZYBO-calibrated color configuration into cam_capture.
 * Quasi-static registers: set while capture is disabled. */
void ov5640_set_color_config(void)
{
    static const int ccm[9] = {62,-9,-16, -16,31,15, -14,-31,79};
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_WB,
                  123u | (128u << 8) | (121u << 16));
    for (int r = 0; r < 3; r++)
        IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CCM0 + r * 4,
                      (uint32_t)(ccm[r*3] & 0xFF) |
                      ((uint32_t)(ccm[r*3+1] & 0xFF) << 8) |
                      ((uint32_t)(ccm[r*3+2] & 0xFF) << 16));
    /* saturation 144, black 16, bayer phase 1, gamma on */
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_COLOR_CTRL,
                  144u | (16u << 8) | (1u << 16) | (1u << 18));
    log_printf("color cfg readback wb=%08lx ccm=%08lx/%08lx/%08lx ctrl=%08lx\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_WB),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_CCM0),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_CCM1),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_CCM2),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_COLOR_CTRL));
}


int ov5640_set_sensor_timing(const char *tag,
                             const struct reg_val *tbl, int n)
{
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Eu); /* capture off */
    delay_us(100000);
    int nack = 0;
    if (!ov5640_write(0x3008, 0x42)) nack++;
    delay_us(50000);
    for (int i = 0; i < n; i++)
        if (!ov5640_write(tbl[i].reg, tbl[i].val)) nack++;
    if (!ov5640_write(0x3008, 0x02)) nack++;          /* stream on */
    delay_us(300000);
    warmup_remaining = 2;
    last_cam_frame_cnt = 0;
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Fu); /* capture on */
    log_printf("sensor timing %s applied, NACK=%d\n", tag, nack);
    delay_us(2000000);                             /* settle (AEC) */
    {
        uint8_t e0=0,e1=0,e2=0,g0=0,g1=0,h0=0,h1=0,v0=0,v1=0;
        ov5640_read(0x3500,&e0); ov5640_read(0x3501,&e1); ov5640_read(0x3502,&e2);
        ov5640_read(0x350a,&g0); ov5640_read(0x350b,&g1);
        ov5640_read(0x380c,&h0); ov5640_read(0x380d,&h1);
        ov5640_read(0x380e,&v0); ov5640_read(0x380f,&v1);
        delay_us(300000);
        log_printf("  rb HTS=%d VTS=%d exp=%02x%02x%02x gain=%02x%02x\n",
                   (h0<<8)|h1, (v0<<8)|v1, e0, e1, e2, g0, g1);
        delay_us(300000);
    }
    return nack == 0;
}

/* RAW8 720p30: ZYBO-proven raw30 (mult210, sys4, 3824=02).
 * SCLK/PCLK 42 MHz, HTS1892/VTS740 unchanged. */


#define TIMING_WRAPPER(name, tbl)     int ov5640_set_timing_##name(const char *tag)     { return ov5640_set_sensor_timing(tag, tbl,               (int)(sizeof(tbl) / sizeof(tbl[0]))); }
TIMING_WRAPPER(raw30, ov5640_raw30_tbl)
TIMING_WRAPPER(raw67low, ov5640_raw67low_tbl)
TIMING_WRAPPER(raw67mid, ov5640_raw67mid_tbl)
TIMING_WRAPPER(raw60, ov5640_raw60_tbl)

int ov5640_open(const char *name)
{
    cam_i2c_dev = alt_avalon_i2c_open(name);
    if (!cam_i2c_dev) return 0;
    alt_avalon_i2c_master_target_set(cam_i2c_dev, 0x3c);
    return 1;
}
