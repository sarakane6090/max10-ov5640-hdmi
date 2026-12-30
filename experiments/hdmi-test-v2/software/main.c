/*
 * HDMI test pattern v2 (triple buffer, interrupt-managed) on EK-10M50F484
 *
 * v1 drew the moving box directly into the single displayed surface,
 * so the scan-out crossed the drawing and the box flickered/teared.
 * v2 uses three surfaces in LPDDR2 (2 MiB stride) managed by Nios V
 * interrupt handlers:
 *
 *   FREE -> WRITING -> READY -> DISPLAYING -> FREE ...
 *
 *  - Display VSYNC IRQ (fb_reader, IRQ2): the read shadow has just
 *    been latched by HW at the frame boundary. The handler reconciles
 *    DISPLAYING with the HW ACTIVE_BASE, queues the oldest READY
 *    surface into the read shadow (latched at the *next* frame
 *    boundary), and assigns a FREE surface to the writer.
 *  - Draw-done IRQ (fb_reader DRAW_DONE register, IRQ3): the main
 *    loop finished drawing; the handler marks the surface READY,
 *    queues it for display if nothing is queued, and assigns the
 *    next FREE surface to the writer.
 *  - The main loop only ever draws the surface assigned to it
 *    (WRITING), bracketed by DRAW_BEGIN/DRAW_DONE so HW conflict
 *    detection knows which surface is being written.
 *
 * Fallback: if no READY surface exists at VSYNC, the shadow keeps
 * pointing at the displayed surface (frame repeat). If no FREE
 * surface exists after a draw, the writer simply waits until the
 * next VSYNC frees one (draw rate limiting, no overwrite).
 */
#include <stdio.h>
#include <stdint.h>
#include <stdarg.h>
#include "io.h"
#include "system.h"
#include "sys/alt_irq.h"
#include "altera_avalon_i2c.h"

#define LED_BASE      0x00041000u
#define STATUS_BASE   0x00043000u
#define FB_CTRL_BASE  0x00044000u
#define LPDDR2_BASE   0x10000000u
#define LPDDR2_SIZE   (128u * 1024u * 1024u)

#define H_ACTIVE 1280
#define V_ACTIVE 720
#define STRIDE_PIX H_ACTIVE

/* fb_reader register offsets (bytes, v2) */
#define FB_CTRL        0
#define FB_RD_SHADOW   4
#define FB_FRAME_CNT   8
#define FB_UNDERFLOW   12
#define FB_STRIDE      16
#define FB_ACTIVE_BASE 20
#define FB_IRQ_STATUS  24
#define FB_IRQ_ENABLE  28
#define FB_CONFLICT    32
#define FB_SWAP_CNT    36
#define FB_REPEAT_CNT  40
#define FB_WR_STATUS   44
#define FB_DRAW_BEGIN  48
#define FB_DRAW_DONE   52
#define FB_VSYNC_IRQS  56
#define FB_DRAW_IRQS   60
#define FB_RD_STATUS   64
#define FB_SHADOW_WR   68

#define IRQ_FB_VSYNC 2   /* create_qsys.tcl */
#define IRQ_FB_DRAW  3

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

static void delay_us(uint32_t us)
{
    volatile uint32_t n = us * 3u;
    while (n--) { }
}

/* Non-blocking JTAG UART log.
 *
 * The HAL printf() blocks when the JTAG UART TX FIFO fills, which
 * happens as soon as no juart-terminal is connected on the host.
 * That froze the main loop (and the moving box) once run.sh's
 * juart-terminal timed out, even though scan-out kept repeating
 * the last surface.  log_printf() drops the rest of a message
 * instead of blocking when the FIFO stays full, so drawing
 * continues with or without a host terminal attached. */
static void log_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    /* Total spin budget for the whole message.  The previous
       per-character 500000-spin limit meant that, with no host
       terminal attached, each log_printf() call burned ~500k CSR
       reads before dropping the message.  print_stats() runs two
       calls every 20 draws, so the box visibly froze for a few
       display frames every 20 draws (20 x 8 px = one colour bar).
       A small shared budget keeps the worst case well under one
       display frame while still letting a connected terminal
       drain a momentarily full FIFO. */
    uint32_t spin_budget = 2000u;
    for (const char *c = buf; *c; c++) {
        while ((IORD_32DIRECT(JTAG_UART_BASE, 4) >> 16) == 0) {
            if (spin_budget-- == 0)
                return;  /* no host terminal: drop, never block */
        }
        IOWR_32DIRECT(JTAG_UART_BASE, 0, (uint8_t)*c);
    }
}

/* ---------------- ADV7513 I2C (altera_avalon_i2c IP) ---------------- */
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
/* Gradient tables, shared by draw_pattern() and erase_box().
   erase_box() must not recompute the gradient per pixel: the
   software division/multiplication per pixel made one diff draw
   take longer than a display frame, quantising box updates to
   every second VSYNC (30/s).  Table lookup keeps a diff draw
   well inside one frame period. */
static uint16_t grad_rb[H_ACTIVE];
static uint8_t  grad_g[H_ACTIVE];
static void grad_init(void)
{
    static int grad_ready = 0;
    if (grad_ready) return;
    for (int x = 0; x < H_ACTIVE; x++) {
        grad_rb[x] = rgb565((x * 255) / H_ACTIVE, 0,
                            255 - (x * 255) / H_ACTIVE);
        grad_g[x] = (uint8_t)((x * 255) / H_ACTIVE);
    }
    grad_ready = 1;
}
static void draw_pattern(volatile uint16_t *fb)
{
    static const uint16_t bars[8] = {
        0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000
    };
    grad_init();
    for (int y = 0; y < V_ACTIVE; y++) {
        volatile uint16_t *row = fb + (size_t)y * STRIDE_PIX;
        for (int x = 0; x < H_ACTIVE; x++) {
            uint16_t c;
            if (x < 4 || x >= H_ACTIVE - 4 || y < 4 || y >= V_ACTIVE - 4)
                c = 0xFFFF;
            else if (y < 480)
                c = bars[(x * 8) / H_ACTIVE];
            else if (y < 600)
                c = grad_rb[x];
            else
                c = rgb565(0, grad_g[x], ((y - 600) * 255) / 120);
            row[x] = c;
        }
    }
}
static void draw_box(volatile uint16_t *fb, int bx, int by, uint16_t color)
{
    for (int y = by; y < by + 40 && y < V_ACTIVE; y++)
        for (int x = bx; x < bx + 40 && x < H_ACTIVE; x++)
            fb[(size_t)y * STRIDE_PIX + x] = color;
}
/* Restore the gradient under a box so each surface can erase its own
   previous box without a full redraw. */
static void erase_box(volatile uint16_t *fb, int bx, int by)
{
    for (int y = by; y < by + 40 && y < V_ACTIVE; y++)
        for (int x = bx; x < bx + 40 && x < H_ACTIVE; x++)
            fb[(size_t)y * STRIDE_PIX + x] = grad_rb[x];
}

/* ---------------- Triple-buffer manager (IRQ context) ---------------- */
enum surf_state { SURF_FREE = 0, SURF_WRITING, SURF_READY, SURF_DISPLAYING };
static volatile int      surf_state[N_SURF];
static volatile uint32_t ready_seq[N_SURF];
static volatile uint32_t seq_counter;
static volatile int      displaying_idx = -1;
static volatile int      queued_idx = -1;   /* READY, in read shadow */
static volatile int      writing_idx = -1;
static volatile int      writer_assigned = -1;
static volatile int      writer_ready_flag = 0;
static volatile uint32_t vsync_isr_cnt, draw_isr_cnt;
static volatile uint32_t draw_done_cnt, queue_cnt, assign_cnt;
static volatile uint32_t mgr_error_cnt, repeat_sw_cnt;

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
    for (int i = 0; i < N_SURF; i++) {
        if (surf_state[i] == SURF_FREE) {
            surf_state[i] = SURF_WRITING;
            writing_idx = i;
            writer_assigned = i;
            writer_ready_flag = 1;
            assign_cnt++;
            return;
        }
    }
    /* No FREE surface: writer waits for the next VSYNC (fallback). */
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
        repeat_sw_cnt++;            /* frame repeat: nothing new queued */
    surf_state[active] = SURF_DISPLAYING;
    displaying_idx = active;
    queue_ready_locked();
    assign_writer_locked();
}

static void draw_isr(void *context)
{
    (void)context;
    IOWR_32DIRECT(FB_CTRL_BASE, FB_IRQ_STATUS, 0x2u);
    draw_isr_cnt++;
    int done = (int)(IORD_32DIRECT(FB_CTRL_BASE, FB_DRAW_DONE) & 3u);
    if (done >= N_SURF || surf_state[done] != SURF_WRITING) {
        mgr_error_cnt++;
        return;
    }
    surf_state[done] = SURF_READY;
    ready_seq[done] = ++seq_counter;
    if (writing_idx == done)
        writing_idx = -1;
    draw_done_cnt++;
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
static void print_stats(int bx)
{
    uint32_t frames = IORD_32DIRECT(FB_CTRL_BASE, FB_FRAME_CNT);
    uint32_t under  = IORD_32DIRECT(FB_CTRL_BASE, FB_UNDERFLOW);
    uint32_t active = IORD_32DIRECT(FB_CTRL_BASE, FB_ACTIVE_BASE);
    uint32_t shadow = IORD_32DIRECT(FB_CTRL_BASE, FB_RD_SHADOW);
    log_printf("fb frames=%lu underflow=%lu (+%lu) conflict=%lu "
           "swap=%lu repeat=%lu vsync_isr=%lu draw_isr=%lu\n",
           (unsigned long)frames, (unsigned long)under,
           (unsigned long)(under - last_under),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_CONFLICT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_SWAP_CNT),
           (unsigned long)IORD_32DIRECT(FB_CTRL_BASE, FB_REPEAT_CNT),
           (unsigned long)vsync_isr_cnt, (unsigned long)draw_isr_cnt);
    last_under = under;
    log_printf("mgr disp=%d queued=%d writing=%d states=%s/%s/%s "
           "active=0x%08lx shadow=0x%08lx draw_done=%lu queue=%lu "
           "assign=%lu repeat_sw=%lu err=%lu box_x=%d\n",
           displaying_idx, queued_idx, writing_idx,
           state_name(surf_state[0]), state_name(surf_state[1]),
           state_name(surf_state[2]),
           (unsigned long)active, (unsigned long)shadow,
           (unsigned long)draw_done_cnt, (unsigned long)queue_cnt,
           (unsigned long)assign_cnt, (unsigned long)repeat_sw_cnt,
           (unsigned long)mgr_error_cnt, bx);
}

int main(void)
{
    log_printf("\n=== HDMI test pattern v2 triple-buffer (EK-10M50F484) ===\n");
    log_printf("polling LPDDR2 status...\n");

    uint32_t status = 0;
    for (int i = 0; i < 500; i++) {
        status = IORD_32DIRECT(STATUS_BASE, 0);
        if (status & 1u) break;
        delay_us(10000);
    }
    log_printf("LPDDR2 status=0x%lx init_done=%d cal_success=%d cal_fail=%d hdmi_intr=%d\n",
           (unsigned long)status, (int)(status & 1u),
           (int)((status >> 1) & 1u), (int)((status >> 2) & 1u),
           (int)((status >> 3) & 1u));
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
    for (uint32_t i = 0; i < 256u * 1024u; i++)
        mem[i] = i * 2654435761u;
    for (uint32_t i = 0; i < 256u * 1024u; i++)
        if (mem[i] != i * 2654435761u) errors++;
    log_printf("LPDDR2 memtest: %s (errors=%d)\n", errors ? "FAIL" : "PASS", errors);
    if (errors) return 1;

    /* Pattern + initial box on all three surfaces. */
    int box_x[N_SURF];
    for (int i = 0; i < N_SURF; i++) {
        volatile uint16_t *fb = (volatile uint16_t *)surf_base(i);
        draw_pattern(fb);
        box_x[i] = 100;
        draw_box(fb, box_x[i], 500, 0xFFFF);
    }
    log_printf("Test pattern written to 3 surfaces @0x%08lx stride 0x%lx\n",
           (unsigned long)surf_base(0), (unsigned long)SURF_STRIDE);

    /* Manager initial state: 0 displaying, 1 writing, 2 free. */
    surf_state[0] = SURF_DISPLAYING; displaying_idx = 0;
    surf_state[1] = SURF_WRITING;    writing_idx = 1;
    writer_assigned = 1;             writer_ready_flag = 1;
    surf_state[2] = SURF_FREE;
    queued_idx = -1;

    int rc1 = alt_ic_isr_register(0, IRQ_FB_VSYNC, vsync_isr, NULL, NULL);
    int rc2 = alt_ic_isr_register(0, IRQ_FB_DRAW, draw_isr, NULL, NULL);
    log_printf("alt_ic_isr_register vsync(IRQ%d)=%d draw(IRQ%d)=%d\n",
           IRQ_FB_VSYNC, rc1, IRQ_FB_DRAW, rc2);
    alt_irq_cpu_enable_interrupts();

    IOWR_32DIRECT(FB_CTRL_BASE, FB_RD_SHADOW, surf_base(0));
    IOWR_32DIRECT(FB_CTRL_BASE, FB_STRIDE, STRIDE_PIX * 2);
    IOWR_32DIRECT(FB_CTRL_BASE, FB_IRQ_STATUS, 0x3u);
    IOWR_32DIRECT(FB_CTRL_BASE, FB_IRQ_ENABLE, 0x3u);
    IOWR_32DIRECT(FB_CTRL_BASE, FB_CTRL, 1);   /* enable, SW shadow mode */
    log_printf("fb_reader enabled (triple buffer, vsync+draw IRQs on)\n");

    i2c_dev = alt_avalon_i2c_open(ADV7513_I2C_NAME);
    if (!i2c_dev) {
        log_printf("ERROR: I2C device open failed\n");
        return 1;
    }
    alt_avalon_i2c_master_target_set(i2c_dev, 0x72 >> 1);
    uint8_t v = 0;
    int ack = 0;
    for (int retry = 0; retry < 30 && !ack; retry++) {
        ack = adv_read(0x42, &v);
        log_printf("ADV7513 probe 0x72 reg0x42: %s val=0x%02x (retry %d, intr=%d)\n",
               ack ? "ACK" : "NACK", v, retry,
               (int)((IORD_32DIRECT(STATUS_BASE, 0) >> 3) & 1u));
        if (!ack) delay_us(1000000);
    }
    if (!ack) {
        log_printf("ERROR: ADV7513 not responding on I2C\n");
        return 1;
    }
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
    if (adv_read(0x42, &v))
        log_printf("ADV7513 reg 0x42 after init = 0x%02x\n", v);
    IOWR_32DIRECT(LED_BASE, 0, 0x1Bu);

    /* Main loop: draw only the assigned WRITING surface.
       No artificial pacing delay: the triple-buffer manager only
       assigns a new WRITING surface when one is FREE, which in
       steady state happens once per display VSYNC, so drawing is
       naturally VSYNC-paced at ~60 fps.  Moving 1 px per draw
       gives the same ~60 px/s as the old 8 px per ~136 ms, but
       smooth instead of stepping 8 px at ~7.4 updates/s.  The
       diff draw (erase + draw a 40x40 box) is only 3200 pixel
       writes, well inside one frame period. */
    int bx = 100, dir = 1, tick = 0;
    while (1) {
        int waited = 0;
        while (!writer_ready_flag) {
            delay_us(200);
            if (++waited >= 10000) {   /* ~2 s without assignment */
                waited = 0;
                print_stats(bx);
            }
        }
        alt_irq_context ctx = alt_irq_disable_all();
        int idx = writer_assigned;
        writer_ready_flag = 0;
        alt_irq_enable_all(ctx);
        if (idx < 0 || idx >= N_SURF) {
            mgr_error_cnt++;
            continue;
        }
        volatile uint16_t *fb = (volatile uint16_t *)surf_base(idx);
        IOWR_32DIRECT(FB_CTRL_BASE, FB_DRAW_BEGIN, (uint32_t)idx);
        erase_box(fb, box_x[idx], 500);
        bx += dir;
        if (bx > H_ACTIVE - 140 || bx < 100) dir = -dir;
        draw_box(fb, bx, 500, 0xFFFF);
        box_x[idx] = bx;
        IOWR_32DIRECT(FB_CTRL_BASE, FB_DRAW_DONE, (uint32_t)idx);
        /* draw_isr marks READY, queues shadow, assigns next FREE */
        IOWR_32DIRECT(LED_BASE, 0, (uint32_t)~((tick >> 3) & 7) & 0x1Fu);
        if ((++tick % 300) == 0)
            print_stats(bx);
    }
    return 0;
}
