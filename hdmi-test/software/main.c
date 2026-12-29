/*
 * HDMI test pattern on EK-10M50F484
 *  - LPDDR2 calibration check + memory test
 *  - Draw 1280x720 RGB565 test pattern into LPDDR2 framebuffer
 *  - ADV7513 initialization over altera_avalon_i2c IP (as in past EK-10M50F484_HDMI project)
 *  - Enable fb_reader RTL, monitor frame/underflow counters
 */
#include <stdio.h>
#include <stdint.h>
#include "io.h"
#include "system.h"
#include "altera_avalon_i2c.h"

#define LED_BASE      0x00041000u
#define I2C_BASE      0x00042000u
#define STATUS_BASE   0x00043000u
#define FB_CTRL_BASE  0x00044000u
#define LPDDR2_BASE   0x10000000u
#define LPDDR2_SIZE   (128u * 1024u * 1024u)

#define H_ACTIVE 1280
#define V_ACTIVE 720
#define STRIDE_PIX H_ACTIVE

/* Busy-wait delay (approx, 50 MHz CPU). HAL usleep() and cycle CSR
   are avoided: both can block/trap on this configuration. */
static void delay_us(uint32_t us)
{
    volatile uint32_t n = us * 3u;
    while (n--) { }
}

static volatile uint16_t *const fb = (volatile uint16_t *)LPDDR2_BASE;

/* ---------------- ADV7513 I2C (altera_avalon_i2c IP) ---------------- */
/* Same approach as past EK-10M50F484_HDMI project: Avalon I2C master IP,
   target address 0x72>>1 = 0x39. Bitbang PIO version got no ACK. */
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

/* ---------------- Test pattern ---------------- */
static uint16_t rgb565(int r, int g, int b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | ((b & 0xF8) >> 3));
}
static void draw_pattern(void)
{
    static const uint16_t bars[8] = {
        0xFFFF, /* white   */
        0xFFE0, /* yellow  */
        0x07FF, /* cyan    */
        0x07E0, /* green   */
        0xF81F, /* magenta */
        0xF800, /* red     */
        0x001F, /* blue    */
        0x0000, /* black   */
    };
    for (int y = 0; y < V_ACTIVE; y++) {
        volatile uint16_t *row = fb + (size_t)y * STRIDE_PIX;
        for (int x = 0; x < H_ACTIVE; x++) {
            uint16_t c;
            if (x < 4 || x >= H_ACTIVE - 4 || y < 4 || y >= V_ACTIVE - 4)
                c = 0xFFFF;                                   /* white border */
            else if (y < 480)
                c = bars[(x * 8) / H_ACTIVE];                 /* color bars */
            else if (y < 600)
                c = rgb565((x * 255) / H_ACTIVE, 0, 255 - (x * 255) / H_ACTIVE);
            else
                c = rgb565(0, (x * 255) / H_ACTIVE, ((y - 600) * 255) / 120);
            row[x] = c;
        }
    }
}
/* moving white box (dynamic element proving live framebuffer updates) */
static void draw_box(int bx, int by, uint16_t color)
{
    for (int y = by; y < by + 40 && y < V_ACTIVE; y++)
        for (int x = bx; x < bx + 40 && x < H_ACTIVE; x++)
            fb[(size_t)y * STRIDE_PIX + x] = color;
}

int main(void)
{
    printf("\n=== HDMI test pattern (EK-10M50F484) ===\n");
    printf("polling LPDDR2 status...\n");

    /* LPDDR2 calibration status: bit0 init_done, bit1 cal_success, bit2 cal_fail */
    uint32_t status = 0;
    for (int i = 0; i < 500; i++) {
        status = IORD_32DIRECT(STATUS_BASE, 0);
        if (status & 1u) break;
        delay_us(10000);
    }
    printf("LPDDR2 status=0x%lx init_done=%d cal_success=%d cal_fail=%d hdmi_intr=%d\n",
           (unsigned long)status, (int)(status & 1u),
           (int)((status >> 1) & 1u), (int)((status >> 2) & 1u),
           (int)((status >> 3) & 1u));
    if (!(status & 2u)) {
        printf("ERROR: LPDDR2 calibration not successful\n");
        return 1;
    }

    /* Memory test: scattered addresses over whole 128 MB + 1 MB block */
    volatile uint32_t *mem = (volatile uint32_t *)LPDDR2_BASE;
    int errors = 0;
    for (uint32_t off = 0; off < LPDDR2_SIZE; off += 1024u * 1024u)
        mem[off / 4] = 0xA5A50000u | (off >> 16);
    for (uint32_t off = 0; off < LPDDR2_SIZE; off += 1024u * 1024u)
        if (mem[off / 4] != (0xA5A50000u | (off >> 16))) errors++;
    for (uint32_t i = 0; i < 256u * 1024u; i++)
        mem[i] = i * 2654435761u;
    for (uint32_t i = 0; i < 256u * 1024u; i++)
        if (mem[i] != i * 2654435761u) errors++;
    printf("LPDDR2 memtest: %s (errors=%d)\n", errors ? "FAIL" : "PASS", errors);
    if (errors) return 1;

    /* Draw test pattern */
    draw_pattern();
    printf("Test pattern written to framebuffer @0x%08lx (%dx%d RGB565)\n",
           (unsigned long)LPDDR2_BASE, H_ACTIVE, V_ACTIVE);

    /* Enable framebuffer reader first so video timing is already running
       when the ADV7513 comes up (e.g. after HDMI cable/monitor connect) */
    IOWR_32DIRECT(FB_CTRL_BASE, 4, LPDDR2_BASE);   /* FB_BASE */
    IOWR_32DIRECT(FB_CTRL_BASE, 16, STRIDE_PIX * 2); /* STRIDE bytes */
    IOWR_32DIRECT(FB_CTRL_BASE, 0, 1);             /* CTRL enable */
    printf("fb_reader enabled (frame_cnt=%lu underflow=%lu)\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 8),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 12));

    /* ADV7513 probe + init (register sequence from past project) */
    i2c_dev = alt_avalon_i2c_open(ADV7513_I2C_NAME);
    if (!i2c_dev) {
        printf("ERROR: I2C device open failed\n");
        return 1;
    }
    alt_avalon_i2c_master_target_set(i2c_dev, 0x72 >> 1);
    uint8_t v = 0;
    int ack = 0;
    for (int retry = 0; retry < 30 && !ack; retry++) {
        ack = adv_read(0x42, &v);
        printf("ADV7513 probe 0x72 reg0x42: %s val=0x%02x (retry %d, intr=%d)\n",
               ack ? "ACK" : "NACK", v, retry,
               (int)((IORD_32DIRECT(STATUS_BASE, 0) >> 3) & 1u));
        if (!ack) delay_us(1000000);
    }
    if (!ack) {
        printf("ERROR: ADV7513 not responding on I2C\n");
        return 1;
    }
    /* Init sequence exactly as past EK-10M50F484_HDMI project */
    static const uint8_t init_seq[][2] = {
        {0xD6, 0xC0}, /* HPD always high */
        {0x41, 0x10}, /* power up */
        {0x98, 0x03}, {0x9A, 0xE0}, {0x9C, 0x30}, {0x9D, 0x61},
        {0xA2, 0xA4}, {0xA3, 0xA4}, {0xE0, 0xD0}, {0xF9, 0x00},
        {0x15, 0x00}, /* Input ID 0: RGB 4:4:4 24-bit separate syncs */
        {0x16, 0x38},
        {0x17, 0x02}, /* 16:9 */
        {0x18, 0x46}, /* CSC disabled */
        {0xAF, 0x04},
        {0x97, 0x00},
    };
    int ok = 1;
    for (size_t i = 0; i < sizeof(init_seq) / sizeof(init_seq[0]); i++)
        ok = adv_write(init_seq[i][0], init_seq[i][1]) && ok;
    printf("ADV7513 init: %s\n", ok ? "all ACK" : "some NACK");
    if (adv_read(0x42, &v))
        printf("ADV7513 reg 0x42 after init = 0x%02x\n", v);
    if (adv_read(0x15, &v))
        printf("ADV7513 reg 0x15 readback = 0x%02x\n", v);
    IOWR_32DIRECT(LED_BASE, 0, 0x1Bu); /* LED heartbeat base pattern */

    /* Main loop: moving box + status print + LED heartbeat */
    int bx = 100, dir = 8, tick = 0;
    while (1) {
        draw_box(bx, 500, 0x0000);
        bx += dir;
        if (bx > H_ACTIVE - 140 || bx < 100) dir = -dir;
        draw_box(bx, 500, 0xFFFF);
        IOWR_32DIRECT(LED_BASE, 0, (uint32_t)~(tick & 7) & 0x1Fu);
        if ((tick % 10) == 0) {
            uint32_t frames = IORD_32DIRECT(FB_CTRL_BASE, 8);
            uint32_t under  = IORD_32DIRECT(FB_CTRL_BASE, 12);
            printf("frame_cnt=%lu underflow=%lu\n",
                   (unsigned long)frames, (unsigned long)under);
        }
        tick++;
        delay_us(100000);
    }
    return 0;
}
