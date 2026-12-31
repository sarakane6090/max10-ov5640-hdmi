/* SPDX-License-Identifier: MIT */
/*
 * OV5640 (DVP RAW8 + PL demosaic) -> LPDDR2 triple-buffer
 * framebuffer -> HDMI 720p60, on EK-10M50F484 (MAX 10 + Nios V/m)
 *
 * Final version, based on experiments/ov5640-hdmi-raw8-60exp.
 * Sensor RAW8 1280x720@60 (SCLK=PCLK 67.2 MHz, HTS1520/VTS735,
 * 0x3824=0x02); cam_capture does bilinear demosaic (Bayer phase 1)
 * + black/WB/gamma/CCM/saturation (sensor AWB off, WB 123/128/121
 * calibrated with a paper color bar, CCM x32
 * [62,-9,-16;-16,31,15;-14,-31,79], saturation 144/128,
 * black 16, PL gamma on).  DVP pad drive 2x (0x302c=0x42) fixes
 * the boot-to-boot bad-frame rate.  Display HDMI 720p60 with
 * FPS OSD overlay (CAM/EFF).  Capture defaults to 720p30
 * (42 MHz, HTS1892/VTS740) and can switch to 720p60 at build
 * time (CAPTURE_FPS=60) or at runtime via JTAG UART keys
 * '3'/'6'/'t'; display stays
 * 720p60.  See README.
 *
 * Triple-buffer management (FREE -> WRITING -> READY ->
 * DISPLAYING) is interrupt-driven; see driver/buffer_manager.c.
 * OV5640 register tables are isolated in driver/ov5640_tables.h
 * (GPL-2.0-or-later); everything else here is MIT.
 */
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <unistd.h>
#include <fcntl.h>
#include "io.h"
#include "system.h"
#include "altera_avalon_i2c.h"
#include "sys/alt_irq.h"
#include "board.h"
#include "driver/adv7513.h"
#include "driver/buffer_manager.h"
#include "driver/ov5640.h"
#include "utils/log.h"
#include "utils/osd.h"

static uint32_t last_under;
static int capture_fps_mode = CAPTURE_FPS_DEFAULT;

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
    uint32_t pclk_frame = IORD_32DIRECT(CAM_CTRL_BASE, CAM_PCLK_FRAME2);
    uint32_t sys_cycles = IORD_32DIRECT(CAM_CTRL_BASE, CAM_SYS_CYCLES);
    /* cam_capture sys clock is 100 MHz (clk_memref) */
    uint32_t fps_x100 = sys_cycles ? (uint32_t)(10000000000ull / sys_cycles) : 0;
    uint32_t pclk_khz = sys_cycles ?
        (uint32_t)(((uint64_t)pclk_frame * 100000ull) / sys_cycles) : 0;
    log_printf("%s lines=%lu/%lu bytes/line=%lu pix/line=%lu\n",
           tag, (unsigned long)lines_low, (unsigned long)lines_high,
           (unsigned long)bytes_line, (unsigned long)pix_line);
    delay_us(120000);
    log_printf("%s pclk/frame=%lu fps=%lu.%02lu pclk=%lu.%03luMHz\n",
           tag, (unsigned long)pclk_frame,
           (unsigned long)(fps_x100 / 100), (unsigned long)(fps_x100 % 100),
           (unsigned long)(pclk_khz / 1000), (unsigned long)(pclk_khz % 1000));
    delay_us(120000);
    log_printf("%s pix/frame=%lu bytes/frame=%lu lines/frame=%lu\n",
           tag,
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_PIX_FRAME),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_BYTES_FRAME),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_LINES_FRAME));
}



static void print_sensor_ae(void);
static void print_fb_noise(void);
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
    delay_us(120000);
    log_printf("cam words/line=%lu pops=%lu pushes=%lu\n",
           (unsigned long)(IORD_32DIRECT(CAM_CTRL_BASE, 36) & 0xffffu),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 56),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 60));
    delay_us(120000);
    log_printf("cam fifo_max=%lu frame_bytes=%lu\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_FIFO_MAX),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, 52));
    delay_us(120000);
    print_cam_stats("cam stats:");
    delay_us(120000);
    log_printf("fb frames=%lu underflow=%lu (+%lu)\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_FRAME_CNT),
           (unsigned long)under, (unsigned long)(under - last_under));
    last_under = under;
    delay_us(120000);
    log_printf("fb conflict_fb=%lu conflict_cam=%lu swap=%lu\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_CONFLICT),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_CONFLICT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_SWAP_CNT));
    delay_us(120000);
    log_printf("fb repeat=%lu buffer_manager_vsync_isr=%lu buffer_manager_capture_isr=%lu\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_REPEAT_CNT),
           (unsigned long)vsync_isr_cnt, (unsigned long)capture_isr_cnt);
    delay_us(120000);
    log_printf("mgr disp=%d queued=%d writing=%d %s/%s/%s\n",
           displaying_idx, queued_idx, writing_idx,
           buffer_manager_state_name(surf_state[0]), buffer_manager_state_name(surf_state[1]),
           buffer_manager_state_name(surf_state[2]));
    delay_us(120000);
    log_printf("mgr active=0x%08lx shadow=0x%08lx\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_RD_SHADOW));
    delay_us(120000);
    log_printf("mgr wr_active=0x%08lx wr_status=0x%lx\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_WR_ACTIVE),
           (unsigned long)wr_status);
    delay_us(120000);
    log_printf("mgr queue=%lu assign=%lu drop_ready=%lu\n",
           (unsigned long)queue_cnt, (unsigned long)assign_cnt,
           (unsigned long)drop_ready_cnt);
    delay_us(120000);
    log_printf("mgr late_drop=%lu missed=%lu warmup=%lu\n",
           (unsigned long)late_drop_cnt,
           (unsigned long)missed_capture_cnt,
           (unsigned long)warmup_drop_cnt);
    delay_us(120000);
    log_printf("mgr repeat_sw=%lu err=%lu good=%lu\n",
           (unsigned long)repeat_sw_cnt,
           (unsigned long)mgr_error_cnt,
           (unsigned long)good_frame_cnt);
    delay_us(120000);
    log_printf("mgr bad_word_drop=%lu ovf_drop=%lu\n",
           (unsigned long)bad_word_drop_cnt,
           (unsigned long)ovf_drop_cnt);
    delay_us(120000);
    log_printf("fb bw beats=%lu wait=%lu bursts=%lu\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 72),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 76),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 80));
    delay_us(120000);
    log_printf("fb req=%lu fifo=%lu fmax=%lu imax=%lu\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 84),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 100),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 92),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 96));
    delay_us(120000);
    log_printf("fb ctrl=%lu stride=%lu rd_st=0x%lx\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_CTRL),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_STRIDE),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_RD_STATUS));
    delay_us(120000);
    log_printf("fb fetch_st=0x%08lx diag=0x%08lx\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_FETCH_STATE),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_FETCH_DIAG));
    delay_us(120000);
    log_printf("fb discard_stat=0x%08lx\n",
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_DISCARD_STAT));
    delay_us(120000);
    log_printf("hw shadow_apply=%lu shadow_late=%lu\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_SHADOW_APPLY),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_SHADOW_LATE));
    delay_us(120000);
    log_printf("hw reuse=%lu cap_irq=%lu vsync_irq=%lu\n",
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_REUSE_FB),
           (unsigned long)IORD_32DIRECT(CAM_CTRL_BASE, CAM_IRQ_CNT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_VSYNC_IRQS));
    delay_us(120000);
    print_sensor_ae();
    delay_us(120000);
    print_fb_noise();
}


/* Sensor AEC state + framebuffer noise metrics, printed with the
 * periodic stats so 30/60 fps can be compared under the same
 * lighting.  Exposure raw is 0x3500..0x3502 (20 bit, lines<<4);
 * gain is 0x350a/b in 1/16 steps.  Noise metrics use the green
 * channel of the displayed buffer: mean level, mean horizontal
 * neighbour difference (adjacent pixels), and mean absolute
 * difference of a centre thumbnail between two consecutive
 * displayed frames (temporal noise; assumes a static scene). */
static void print_sensor_ae(void)
{
    uint8_t e0=0,e1=0,e2=0,g0=0,g1=0;
    ov5640_read(0x3500,&e0); ov5640_read(0x3501,&e1);
    ov5640_read(0x3502,&e2);
    ov5640_read(0x350a,&g0); ov5640_read(0x350b,&g1);
    uint32_t exp_raw = ((uint32_t)e0 << 12) | ((uint32_t)e1 << 4) |
                       ((uint32_t)(e2 >> 4));
    uint32_t gain_x100 = ((((uint32_t)(g0 & 3u) << 8) | g1) * 100u) / 16u;
    log_printf("ae%d exp=0x%05lx gain=%lu.%02lux\n",
           capture_fps_mode, (unsigned long)exp_raw,
           (unsigned long)(gain_x100 / 100),
           (unsigned long)(gain_x100 % 100));
}

#define NOISE_W 80
#define NOISE_H 45
static uint8_t noise_thumb[NOISE_W * NOISE_H];
static void noise_snapshot(volatile uint16_t *fb)
{
    for (int j = 0; j < NOISE_H; j++)
        for (int i = 0; i < NOISE_W; i++) {
            uint16_t c = fb[(180 + j * 8) * H_ACTIVE + 320 + i * 8];
            noise_thumb[j * NOISE_W + i] =
                (uint8_t)(((c >> 5) & 0x3F) * 255 / 63);
        }
}
static void print_fb_noise(void)
{
    uint32_t base = IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE);
    volatile uint16_t *fb = (volatile uint16_t *)base;
    uint32_t sum = 0, hdiff = 0, n = 0;
    for (int y = 180; y < 540; y += 4)
        for (int x = 320; x < 960; x += 2) {
            int g0 = ((fb[y * H_ACTIVE + x] >> 5) & 0x3F) * 255 / 63;
            int g1 = ((fb[y * H_ACTIVE + x + 1] >> 5) & 0x3F) * 255 / 63;
            sum += (uint32_t)g0;
            hdiff += (uint32_t)(g0 > g1 ? g0 - g1 : g1 - g0);
            n++;
        }
    noise_snapshot(fb);
    /* Wait for a different buffer to become active (at 30 fps
     * capture the display repeats frames, so a swap alone does
     * not guarantee a new capture), then compare thumbnails. */
    for (int i = 0; i < 500; i++) {
        if (IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE) != base) break;
        delay_us(1000);
    }
    uint32_t base2 = IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE);
    volatile uint16_t *fb2 = (volatile uint16_t *)base2;
    uint32_t tdiff = 0;
    for (int j = 0; j < NOISE_H; j++)
        for (int i = 0; i < NOISE_W; i++) {
            uint16_t c = fb2[(180 + j * 8) * H_ACTIVE + 320 + i * 8];
            int g = ((c >> 5) & 0x3F) * 255 / 63;
            int d = g - noise_thumb[j * NOISE_W + i];
            tdiff += (uint32_t)(d > 0 ? d : -d);
        }
    log_printf("noise%d mean=%lu.%02lu hdiff=%lu.%02lu tdiff=%lu.%02lu\n",
           capture_fps_mode,
           (unsigned long)(sum / n),
           (unsigned long)((sum % n) * 100 / n),
           (unsigned long)(hdiff / n),
           (unsigned long)((hdiff % n) * 100 / n),
           (unsigned long)(tdiff / (NOISE_W * NOISE_H)),
           (unsigned long)((tdiff % (NOISE_W * NOISE_H)) * 100 /
                           (NOISE_W * NOISE_H)));
}

/* 8 vertical patch averages of the displayed FB (RGB 0..255).
 * Used with the sensor internal color bar to judge Bayer phase /
 * color order from framebuffer data, not a webcam snapshot. */

static void fb_patches(const char *tag)
{
    uint32_t base = IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE);
    volatile uint16_t *fb = (volatile uint16_t *)base;
    for (int i = 0; i < 8; i++) {
        uint32_t sr = 0, sg = 0, sb = 0; uint32_t n = 0;
        for (int y = 200; y < 520; y += 4)
            for (int x = i * 160 + 40; x < i * 160 + 120; x += 2) {
                uint16_t c = fb[y * H_ACTIVE + x];
                sr += ((c >> 11) & 0x1F) * 255 / 31;
                sg += ((c >> 5) & 0x3F) * 255 / 63;
                sb += (c & 0x1F) * 255 / 31; n++;
            }
        log_printf("%s patch%d [%lu,%lu,%lu]\n", tag, i,
               (unsigned long)(sr / n), (unsigned long)(sg / n),
               (unsigned long)(sb / n));
        delay_us(120000);
    }
}

/* Whole-frame FB average (sampled), RGB 0..255. */
static void fb_average(const char *tag)
{
    uint32_t base = IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE);
    volatile uint16_t *fb = (volatile uint16_t *)base;
    uint32_t sr = 0, sg = 0, sb = 0; uint32_t n = 0;
    for (int y = 0; y < V_ACTIVE; y += 4)
        for (int x = 0; x < H_ACTIVE; x += 4) {
            uint16_t c = fb[y * H_ACTIVE + x];
            sr += ((c >> 11) & 0x1F) * 255 / 31;
            sg += ((c >> 5) & 0x3F) * 255 / 63;
            sb += (c & 0x1F) * 255 / 31; n++;
        }
    log_printf("%s FB avg [%lu,%lu,%lu] base=0x%08lx\n", tag,
           (unsigned long)(sr / n), (unsigned long)(sg / n),
           (unsigned long)(sb / n), (unsigned long)base);
}

struct stage_result {
    uint32_t frames, good, bad, ovf_drop;
    uint32_t fps_x10, bad_permille;
    uint32_t pix, lines, bytes, pclk_frame;
    uint32_t conflict_delta, underflow_delta, fifo_max;
};

/* Measure capture for `secs` seconds (delay_us busy loop is
 * approximate; fps is cross-checked with CAM_SYS_CYCLES). */

static void measure_stage(const char *tag, int secs,
                          struct stage_result *r)
{
    uint32_t f0 = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FRAME_CNT);
    uint32_t g0 = good_frame_cnt, b0 = bad_word_drop_cnt;
    uint32_t o0 = ovf_drop_cnt;
    uint32_t c0 = IORD_32DIRECT(CAM_CTRL_BASE, CAM_CONFLICT) +
                  IORD_32DIRECT(FB_CTRL_BASE, FB_CONFLICT);
    uint32_t u0 = IORD_32DIRECT(FB_CTRL_BASE, FB_UNDERFLOW);
    /* bandwidth counters: cam words 36-43, fb words 18-24 (byte off) */
    uint32_t bw0[8], bw1[8];
    for (int i = 0; i < 8; i++) {
        bw0[i] = IORD_32DIRECT(CAM_CTRL_BASE, 144 + i * 4);
        bw1[i] = IORD_32DIRECT(FB_CTRL_BASE, 72 + i * 4);
    }
    for (int i = 0; i < secs; i++)
        delay_us(1000000);
    r->frames = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FRAME_CNT) - f0;
    r->good = good_frame_cnt - g0;
    r->bad = bad_word_drop_cnt - b0;
    r->ovf_drop = ovf_drop_cnt - o0;
    r->fps_x10 = (r->frames * 10u) / (uint32_t)secs;
    uint32_t tot = r->good + r->bad;
    r->bad_permille = tot ? (r->bad * 1000u) / tot : 1000u;
    r->pix = IORD_32DIRECT(CAM_CTRL_BASE, CAM_PIX_FRAME);
    r->lines = IORD_32DIRECT(CAM_CTRL_BASE, CAM_LINES_FRAME);
    r->bytes = IORD_32DIRECT(CAM_CTRL_BASE, CAM_BYTES_FRAME);
    r->pclk_frame = IORD_32DIRECT(CAM_CTRL_BASE, CAM_PCLK_FRAME2);
    r->conflict_delta = IORD_32DIRECT(CAM_CTRL_BASE, CAM_CONFLICT) +
                        IORD_32DIRECT(FB_CTRL_BASE, FB_CONFLICT) - c0;
    r->underflow_delta = IORD_32DIRECT(FB_CTRL_BASE, FB_UNDERFLOW) - u0;
    r->fifo_max = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FIFO_MAX);
    log_printf("%s: fps=%lu.%lu frames=%lu good=%lu bad=%lu ovf_drop=%lu\n",
           tag, (unsigned long)(r->fps_x10 / 10),
           (unsigned long)(r->fps_x10 % 10),
           (unsigned long)r->frames, (unsigned long)r->good,
           (unsigned long)r->bad, (unsigned long)r->ovf_drop);
    delay_us(400000);
    log_printf("%s: bad_rate=%lu.%lu%% pix=%lu lines=%lu bytes=%lu\n",
           tag, (unsigned long)(r->bad_permille / 10),
           (unsigned long)(r->bad_permille % 10),
           (unsigned long)r->pix, (unsigned long)r->lines,
           (unsigned long)r->bytes);
    delay_us(400000);
    log_printf("%s uf+=%lu conflict+=%lu fifo_max=%lu\n",
           tag, (unsigned long)r->underflow_delta,
           (unsigned long)r->conflict_delta,
           (unsigned long)r->fifo_max);
    delay_us(400000);
    {
        uint32_t d[8], e[8];
        for (int i = 0; i < 8; i++) {
            d[i] = IORD_32DIRECT(CAM_CTRL_BASE, 144 + i * 4) - bw0[i];
            e[i] = IORD_32DIRECT(FB_CTRL_BASE, 72 + i * 4) - bw1[i];
        }
        /* cam sys clk 100MHz: beats*8B; wait% of sys cycles */
        log_printf("%s bw cam: %lu MB/s wait=%lu%% busy=%lu%% bursts=%lu full=%lu short=%lu gap=%lu\n",
               tag,
               (unsigned long)((uint64_t)d[0] * 8 / (uint32_t)secs / 1000000u),
               (unsigned long)(d[5] ? (uint64_t)d[1] * 100 / d[5] : 0),
               (unsigned long)(d[5] ? (uint64_t)d[6] * 100 / d[5] : 0),
               (unsigned long)d[2], (unsigned long)d[3],
               (unsigned long)d[4], (unsigned long)d[7]);
        delay_us(400000);
        /* fb pix clk 74.17MHz */
        log_printf("%s bw fb: %lu MB/s wait=%lu%% req=%lu%% bursts=%lu fifo_max=%lu inflight_max=%lu\n",
               tag,
               (unsigned long)((uint64_t)e[0] * 8 / (uint32_t)secs / 1000000u),
               (unsigned long)(e[4] ? (uint64_t)e[1] * 100 / e[4] : 0),
               (unsigned long)(e[4] ? (uint64_t)e[3] * 100 / e[4] : 0),
               (unsigned long)e[2],
               (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 92),
               (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, 96));
        delay_us(400000);
    }
    print_cam_stats(tag);
}

/* Switch sensor timing while capture is stopped, then re-enable.
 * tbl is applied in standby; stream is restarted afterwards. */


/* Runtime capture fps switching (display stays 720p60).
 * 30 fps: raw30 table (SCLK=PCLK 42 MHz, HTS1892/VTS740); the
 * longer line time (45 us vs 22.6 us) lets AEC expose about
 * twice as long, lowering gain and analog/row noise.
 * 60 fps: raw60 table (67.2 MHz, HTS1520/VTS735).  A direct
 * 30->60 jump is tried first; if the bad rate stays high, fall
 * back to the proven staged path (67low -> 67mid -> 60) and
 * finally to 30 fps.  Judged on steady-state increments. */
static int stage_ok(const struct stage_result *r)
{
    return r->pix == 921600u && r->lines == 720u && r->good > 0 &&
           r->bad_permille <= 20 && r->conflict_delta == 0 &&
           r->underflow_delta == 0;
}
static int switch_capture_fps(int fps)
{
    if (fps == capture_fps_mode) {
        log_printf("capture already %d fps\n", fps);
        return 1;
    }
    struct stage_result r;
    int ok = 0;
    if (fps == 30) {
        for (int attempt = 1; attempt <= 3 && !ok; attempt++) {
            ov5640_set_timing_raw30("runtime raw8-30");
            delay_us(1000000);
            measure_stage("runtime30", 5, &r);
            ok = stage_ok(&r);
            log_printf("switch to 30fps attempt%d: %s bad=%lu.%lu%% uf+=%lu\n",
                   attempt, ok ? "OK" : "retry",
                   (unsigned long)(r.bad_permille / 10),
                   (unsigned long)(r.bad_permille % 10),
                   (unsigned long)r.underflow_delta);
            delay_us(200000);
        }
        if (ok) capture_fps_mode = 30;
    } else {
        ov5640_set_timing_raw60("runtime raw60 direct");
        delay_us(3000000);
        measure_stage("runtime60 direct", 5, &r);
        ok = stage_ok(&r);
        log_printf("switch to 60fps direct: %s bad=%lu.%lu%% uf+=%lu\n",
               ok ? "OK" : "staged fallback",
               (unsigned long)(r.bad_permille / 10),
               (unsigned long)(r.bad_permille % 10),
               (unsigned long)r.underflow_delta);
        delay_us(200000);
        for (int attempt = 1; attempt <= 3 && !ok; attempt++) {
            ov5640_set_timing_raw67low("runtime via raw67low");
            ov5640_set_timing_raw67mid("runtime via raw67mid");
            ov5640_set_timing_raw60("runtime raw60 staged");
            delay_us(3000000);
            measure_stage("runtime60 staged", 5, &r);
            ok = stage_ok(&r);
            log_printf("switch to 60fps staged attempt%d: %s bad=%lu.%lu%% uf+=%lu\n",
                   attempt, ok ? "OK" : "retry",
                   (unsigned long)(r.bad_permille / 10),
                   (unsigned long)(r.bad_permille % 10),
                   (unsigned long)r.underflow_delta);
            delay_us(200000);
        }
        if (ok) {
            capture_fps_mode = 60;
        } else {
            log_printf("60fps switch failed; restoring 30fps\n");
            capture_fps_mode = 60; /* force the 30 path below */
            return switch_capture_fps(30);
        }
    }
    log_printf("capture mode now %d fps (display 720p60)\n",
           capture_fps_mode);
    return ok;
}

/* Poll JTAG UART RX: '3' = 30 fps, '6' = 60 fps, 't' = toggle.
 * The HAL JTAG UART ISR already drains the RX FIFO into its
 * buffer, so read stdin non-blocking instead of the data
 * register directly (verified 2026-12-31: direct poll saw
 * nothing). */
static void poll_uart_switch(void)
{
    static int init;
    if (!init) {
        fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
        init = 1;
    }
    char c;
    while (read(STDIN_FILENO, &c, 1) == 1) {
        if (c == '3') switch_capture_fps(30);
        else if (c == '6') switch_capture_fps(60);
        else if (c == 't')
            switch_capture_fps(capture_fps_mode == 30 ? 60 : 30);
    }
}

int main(void)
{
    log_printf("\n=== OV5640 RAW8+demosaic -> LPDDR2 triple-buffer "
           "-> HDMI 720p (EK-10M50F484) ===\n");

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
    ov5640_set_color_config();

    int rc1 = alt_ic_isr_register(0, IRQ_FB_VSYNC, buffer_manager_vsync_isr, NULL, NULL);
    int rc2 = alt_ic_isr_register(0, IRQ_CAM_CAPTURE, buffer_manager_capture_isr,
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
    if (!adv7513_open(ADV7513_I2C_NAME)) { log_printf("ERROR: ADV7513 I2C open failed\n"); return 1; }
    uint8_t v = 0;
    int ack = 0;
    for (int retry = 0; retry < 30 && !ack; retry++) {
        ack = adv7513_read(0x42, &v);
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
            ok = adv7513_write(init_seq[i][0], init_seq[i][1]) && ok;
        log_printf("ADV7513 init: %s\n", ok ? "all ACK" : "some NACK");
    }

    /* OV5640 probe + init (RAW8 720p15 stage A settings) */
    if (!ov5640_open(CAM_I2C_NAME)) { log_printf("ERROR: CAM I2C open failed\n"); return 1; }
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
        log_printf("cam_capture enabled (RAW8 720p15 stage A)\n");
        delay_us(1000000);
        struct stage_result ra, rb, rc, rd;
        measure_stage("stageA raw8-15", 5, &ra);
        int a_ok = (ra.pix == 921600u && ra.lines == 720u && ra.good > 0);
        log_printf("stageA verdict: %s (bad_rate %lu.%lu%%)\n",
                   a_ok ? "PASS" : "FAIL",
                   (unsigned long)(ra.bad_permille / 10),
                   (unsigned long)(ra.bad_permille % 10));
        delay_us(500000);
        ov5640_set_timing_raw30("raw8-30 mult210 3824=02");
        measure_stage("stageB raw8-30", 5, &rb);
        int b_ok = (rb.pix == 921600u && rb.lines == 720u && rb.good > 0);
        log_printf("stageB verdict: %s (bad_rate %lu.%lu%%)\n",
                   b_ok ? "PASS" : "FAIL",
                   (unsigned long)(rb.bad_permille / 10),
                   (unsigned long)(rb.bad_permille % 10));
        delay_us(500000);
        if (CAPTURE_FPS_DEFAULT == 30) {
            /* Boot default 30 fps: stageB already applied raw30.
             * Re-apply if the bad rate is high (bimodal redraw). */
            capture_fps_mode = 30;
            for (int attempt = 1; attempt <= 3 &&
                 !(rb.pix == 921600u && rb.lines == 720u &&
                   rb.bad_permille <= 20); attempt++) {
                ov5640_set_timing_raw30("raw8-30 boot retry");
                delay_us(1000000);
                measure_stage("stageB2 raw8-30", 5, &rb);
                log_printf("stageB2 attempt%d bad=%lu.%lu%% uf+=%lu\n",
                       attempt,
                       (unsigned long)(rb.bad_permille / 10),
                       (unsigned long)(rb.bad_permille % 10),
                       (unsigned long)rb.underflow_delta);
                delay_us(200000);
            }
            log_printf("boot capture mode 30fps (UART '6' for 60fps)\n");
        } else {
        capture_fps_mode = 60;
        /* Stage C: PCLK 67.2 MHz, long blanking, ~15 fps. */
        ov5640_set_timing_raw67low("raw67low pclk67.2 HTS1892 VTS2368");
        measure_stage("stageC raw67low-15", 10, &rc);
        int c_ok = (rc.pix == 921600u && rc.lines == 720u &&
                    rc.good >= 50 && rc.conflict_delta == 0);
        log_printf("stageC verdict: %s (bad_rate %lu.%lu%%)\n",
                   c_ok ? "PASS" : "FAIL",
                   (unsigned long)(rc.bad_permille / 10),
                   (unsigned long)(rc.bad_permille % 10));
        delay_us(500000);
        ov5640_set_timing_raw67mid("raw67mid pclk67.2 HTS1520 VTS1470");
        struct stage_result rc2;
        measure_stage("stageC2 raw67mid-30", 5, &rc2);
        log_printf("stageC2 verdict: %s (bad_rate %lu.%lu%%)\n",
                   (rc2.pix == 921600u && rc2.lines == 720u && rc2.good > 0)
                       ? "PASS" : "FAIL",
                   (unsigned long)(rc2.bad_permille / 10),
                   (unsigned long)(rc2.bad_permille % 10));
        delay_us(500000);
        int keep60 = 0;
        if (rc.frames > 0) {
            /* Stage D: PCLK 67.2 MHz, HTS1520/VTS735, ~60 fps. */
            ov5640_set_timing_raw60("raw60 pclk67.2 HTS1520 VTS735");
            /* Let AEC/FIFO settle after the timing switch: bad
             * frames concentrate in the first seconds after stage
             * transitions and then stop (observed 2026-12-30), so
             * judge the steady state, not the transition. */
            delay_us(3000000);
            measure_stage("stageD raw60", 10, &rd);
            keep60 = (rd.pix == 921600u && rd.lines == 720u &&
                      rd.good >= 400 && rd.bad_permille <= 200 &&
                      rd.conflict_delta == 0 && rd.fps_x10 >= 500 &&
                      rd.underflow_delta <= 921600u);
            log_printf("stageD verdict: %s (bad_rate %lu.%lu%%)\n",
                       keep60 ? "PASS (keep 60fps)" : "FAIL (fallback 30fps)",
                       (unsigned long)(rd.bad_permille / 10),
                       (unsigned long)(rd.bad_permille % 10));
        } else {
            log_printf("stageC no frames; skipping stageD\n");
        }
        /* ---- Bad-rate isolation + retry (2026-12-30) ----
         * StageD bad rate is bimodal across boots (0% or
         * 19-87%); re-applying the timing table redraws it
         * (exp60_1: 51%->0%, exp60_3: 19%->71%->via30 0%).
         * Probes are therefore run IN THE BAD STATE first:
         * E0 no-change re-measure (time decay control),
         * E3 FPGA sample-edge flip, E4 sensor PCLK polarity
         * flip, E5 DVP drive strength.  Then a measure-and-
         * reapply retry loop (the candidate countermeasure):
         * re-apply raw60 (alternating via raw30) and measure
         * 3 s until bad_rate <= 2%, at most 6 retries. */
        {
            struct stage_result rx;
            buffer_manager_print_bad_hist("badhist stageD");
            measure_stage("expE0 nochange", 3, &rx);
            if (rx.bad_permille > 20) {
                warmup_remaining = 5; last_cam_frame_cnt = 0;
                IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Bu);
                delay_us(500000);
                measure_stage("expE3 posedge", 3, &rx);
                warmup_remaining = 5; last_cam_frame_cnt = 0;
                IOWR_32DIRECT(CAM_CTRL_BASE, CAM_CTRL, 0x1Fu);
                delay_us(500000);
                measure_stage("expE3b negedge", 3, &rx);
                ov5640_write(0x4740, 0x20);
                warmup_remaining = 5; last_cam_frame_cnt = 0;
                delay_us(500000);
                measure_stage("expE4 pclkpol20", 3, &rx);
                ov5640_write(0x4740, 0x00);
                warmup_remaining = 5; last_cam_frame_cnt = 0;
                delay_us(500000);
                measure_stage("expE4b pclkpol00", 3, &rx);
                {
                    uint8_t drv = 0;
                    ov5640_read(0x302c, &drv);
                    log_printf("expE5 drive reg 0x302c=%02x\n", drv);
                    delay_us(200000);
                    ov5640_write(0x302c, (uint8_t)(0xC0 | (drv & 0x3F)));
                    warmup_remaining = 5; last_cam_frame_cnt = 0;
                    delay_us(500000);
                    measure_stage("expE5 drive4x", 3, &rx);
                    ov5640_write(0x302c, drv);
                    warmup_remaining = 5; last_cam_frame_cnt = 0;
                    delay_us(500000);
                    measure_stage("expE5b driveorig", 3, &rx);
                }
            }
            for (int attempt = 1; attempt <= 6 && rx.bad_permille > 20;
                 attempt++) {
                if (attempt % 2 == 0)
                    ov5640_set_timing_raw30("raw30 via");
                ov5640_set_timing_raw60("raw60 retry");
                delay_us(1000000);
                char tag[24];
                tag[0] = 'r'; tag[1] = 'e'; tag[2] = 't'; tag[3] = 'r';
                tag[4] = 'y'; tag[5] = (char)('0' + attempt);
                tag[6] = ' '; tag[7] = 'r'; tag[8] = 'a'; tag[9] = 'w';
                tag[10] = '6'; tag[11] = '0'; tag[12] = 0;
                measure_stage(tag, 3, &rx);
                log_printf("retry%d bad=%lu.%lu%%\n", attempt,
                       (unsigned long)(rx.bad_permille / 10),
                       (unsigned long)(rx.bad_permille % 10));
                delay_us(200000);
            }
            buffer_manager_print_bad_hist("badhist exp-end");
            keep60 = (rx.bad_permille <= 200 && rx.good > 0);
            log_printf("exp verdict keep60=%d last_bad=%lu.%lu%%\n",
                   keep60, (unsigned long)(rx.bad_permille / 10),
                   (unsigned long)(rx.bad_permille % 10));
            delay_us(300000);
        }
        if (!keep60) {
            delay_us(500000);
            ov5640_set_timing_raw30("raw8-30 restore");
            struct stage_result re;
            measure_stage("stageE raw8-30 restored", 5, &re);
            capture_fps_mode = 30;
            log_printf("fallback verdict: pix=%lu lines=%lu good=%lu bad=%lu\n",
                       (unsigned long)re.pix, (unsigned long)re.lines,
                       (unsigned long)re.good, (unsigned long)re.bad);
        }
        } /* CAPTURE_FPS_DEFAULT == 60 staged bring-up */
        log_printf("steady state RAW8 capture=%dfps display=720p60, "
                   "stats every 5s, UART '3'/'6'/'t' switches fps\n",
                   capture_fps_mode);
    }

    int tick = 0;
    while (1) {
        IOWR_32DIRECT(LED_BASE, 0, (uint32_t)~(tick & 7) & 0x1Fu);
        delay_us(1000000);
        tick++;
        poll_uart_switch();
        osd_update();
        if ((tick % 5) == 0)
            print_stats();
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
