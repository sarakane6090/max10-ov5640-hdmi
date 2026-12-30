/* SPDX-License-Identifier: MIT
 *
 * LPDDR2 effective-bandwidth benchmark firmware (EK-10M50F484).
 *
 * Sweeps the runtime axes for whichever hardware configuration is
 * loaded (CROSS=FIFO|HANDSHAKE, WIDTH=32|64|128 are build-time axes
 * selected in create_qsys.tcl; DATA_W is read back from the engine):
 *   burst length 4/8/16/32 beats
 *   pattern      write-only (engine A, 100 MHz),
 *                read-only  (engine A, 100 MHz),
 *                read+write (A writes, engine B reads at 74.1667 MHz,
 *                            mirroring cam writer + fb reader clocks)
 * Each condition runs ~2 s; MB/s and wait% are derived from the
 * hardware counters (beats / engine-clock cycles), not host timing.
 * Theoretical peak: LPDDR2 x16, 200 MHz DDR = 800 MB/s.
 */
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include "io.h"

#define JTAG_UART_BASE 0x00040000u
#define LED_BASE       0x00041000u
#define STATUS_BASE    0x00043000u
#define ENG_A_BASE     0x00044000u
#define ENG_B_BASE     0x00045000u
#define LPDDR2_BASE    0x10000000u

#define ENG_A_CLK_HZ   100000000u
#define ENG_B_CLK_HZ   74166667u
#define THEORETICAL_MBPS 800u

/* Engine CTRL registers (word offsets, see bench_engine.sv) */
#define R_CTRL     0
#define R_MODE     1
#define R_BURST    2
#define R_BASE     3
#define R_SPANMASK 4
#define R_PENDING  5
#define R_STATUS   6
#define R_DATA_W   7
#define R_CYCLES   8
#define R_BEATS    10
#define R_WAIT     12
#define R_REQ      14
#define R_BURSTS   16
#define R_CHECKSUM 18

#define MODE_WRITE 0u
#define MODE_READ  1u
#define SPAN_BYTES (4u * 1024u * 1024u)
#define PENDING    8u
#define RUN_MS     2000u

static void delay_us(uint32_t us)
{
    volatile uint32_t n = us * 3u;
    while (n--) { }
}
static void delay_ms(uint32_t ms)
{
    while (ms--)
        delay_us(1000);
}

/* JTAG UART log with a very large shared spin budget: unlike the
 * HDMI projects (where dropping log text is preferable to stalling
 * buffer management), the benchmark must not lose RESULT lines, and
 * run.sh always connects juart-terminal before downloading the ELF.
 * The JTAG UART FIFO is only ~64 bytes, so a 140-char RESULT line
 * needs several host-side drains. */
static int mini_vsnprintf(char *buf, int size, const char *fmt, va_list ap)
{
    int n = 0;
    for (const char *f = fmt; *f; f++) {
        if (*f != '%') {
            if (n < size - 1) buf[n] = *f;
            n++;
            continue;
        }
        f++;
        if (*f == '%') {
            if (n < size - 1) buf[n] = '%';
            n++;
            continue;
        }
        int zero = 0, width = 0;
        if (*f == '0') { zero = 1; f++; }
        while (*f >= '0' && *f <= '9') {
            width = width * 10 + (*f - '0');
            f++;
        }
        if (*f == 'l') f++;
        char tmp[24];
        int tlen = 0, neg = 0;
        if (*f == 's') {
            const char *str = va_arg(ap, const char *);
            if (!str) str = "(null)";
            int slen = 0;
            while (str[slen]) slen++;
            for (int i = slen; i < width; i++) {
                if (n < size - 1) buf[n] = ' ';
                n++;
            }
            for (int i = 0; i < slen; i++) {
                if (n < size - 1) buf[n] = str[i];
                n++;
            }
            continue;
        } else if (*f == 'c') {
            tmp[tlen++] = (char)va_arg(ap, int);
        } else if (*f == 'd' || *f == 'i') {
            int v = va_arg(ap, int);
            uint32_t uv;
            if (v < 0) { neg = 1; uv = (uint32_t)(-v); }
            else uv = (uint32_t)v;
            char rev[12]; int r = 0;
            do { rev[r++] = (char)('0' + uv % 10); uv /= 10; } while (uv);
            while (r) tmp[tlen++] = rev[--r];
        } else if (*f == 'u' || *f == 'x' || *f == 'X') {
            uint32_t uv = va_arg(ap, uint32_t);
            uint32_t base = (*f == 'u') ? 10u : 16u;
            char rev[12]; int r = 0;
            do {
                uint32_t d = uv % base;
                rev[r++] = (char)(d < 10 ? '0' + d
                                         : (*f == 'X' ? 'A' : 'a') + d - 10);
                uv /= base;
            } while (uv);
            while (r) tmp[tlen++] = rev[--r];
        } else {
            tmp[tlen++] = '?';
        }
        int pad = width - tlen - neg;
        if (neg && zero) {
            if (n < size - 1) buf[n] = '-';
            n++;
            neg = 0;
        }
        while (pad-- > 0) {
            if (n < size - 1) buf[n] = zero ? '0' : ' ';
            n++;
        }
        if (neg) {
            if (n < size - 1) buf[n] = '-';
            n++;
        }
        for (int i = 0; i < tlen; i++) {
            if (n < size - 1) buf[n] = tmp[i];
            n++;
        }
    }
    if (size > 0) buf[n < size ? n : size - 1] = '\0';
    return n;
}

static void log_printf(const char *fmt, ...)
{
    static char buf[256];
    va_list ap;
    va_start(ap, fmt);
    mini_vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    uint32_t spin_budget = 50000000u;
    for (const char *c = buf; *c; c++) {
        while ((IORD_32DIRECT(JTAG_UART_BASE, 4) >> 16) == 0) {
            if (spin_budget-- == 0)
                return;
        }
        IOWR_32DIRECT(JTAG_UART_BASE, 0, (uint8_t)*c);
    }
}

static uint32_t eng_read(uint32_t base, uint32_t reg)
{
    return IORD_32DIRECT(base, reg * 4u);
}
static void eng_write(uint32_t base, uint32_t reg, uint32_t val)
{
    IOWR_32DIRECT(base, reg * 4u, val);
}
static uint64_t eng_read64(uint32_t base, uint32_t reg)
{
    uint32_t lo = eng_read(base, reg);
    uint32_t hi = eng_read(base, reg + 1);
    return ((uint64_t)hi << 32) | lo;
}

typedef struct {
    uint64_t cycles, beats, wait, req, bursts;
    uint32_t checksum;
} result_t;

static void eng_config(uint32_t base, uint32_t mode, uint32_t burst,
                       uint32_t addr_base)
{
    eng_write(base, R_CTRL, 0);
    eng_write(base, R_MODE, mode);
    eng_write(base, R_BURST, burst);
    eng_write(base, R_BASE, addr_base);
    eng_write(base, R_SPANMASK, SPAN_BYTES - 1u);
    eng_write(base, R_PENDING, PENDING);
    eng_write(base, R_CTRL, 2u); /* clear counters + offset */
}

static void eng_wait_idle(uint32_t base)
{
    uint32_t timeout = 1000000u;
    while ((eng_read(base, R_STATUS) & 1u) && timeout--)
        delay_us(10);
}

static void eng_collect(uint32_t base, result_t *r)
{
    r->cycles = eng_read64(base, R_CYCLES);
    r->beats = eng_read64(base, R_BEATS);
    r->wait = eng_read64(base, R_WAIT);
    r->req = eng_read64(base, R_REQ);
    r->bursts = eng_read64(base, R_BURSTS);
    r->checksum = eng_read(base, R_CHECKSUM);
}

/* MB/s x10 from hardware counters. */
static uint32_t mbps_x10(const result_t *r, uint32_t bytes_per_beat,
                         uint32_t clk_hz)
{
    if (r->cycles == 0)
        return 0;
    uint64_t bytes = r->beats * bytes_per_beat;
    return (uint32_t)((bytes * clk_hz / r->cycles) / 100000u);
}
static uint32_t wait_pct_x10(const result_t *r)
{
    if (r->req == 0)
        return 0;
    return (uint32_t)(r->wait * 1000u / r->req);
}

static void print_result(const char *pattern, const char *eng,
                         uint32_t width, uint32_t burst,
                         const result_t *r, uint32_t clk_hz)
{
    uint32_t m = mbps_x10(r, width / 8u, clk_hz);
    uint32_t w = wait_pct_x10(r);
    uint32_t eff = m / 8u; /* %x10 of 800 MB/s */
    log_printf("RESULT width=%u burst=%u pattern=%s eng=%s "
               "mbps=%u.%u wait_pct=%u.%u eff_pct=%u.%u "
               "beats=%u cycles=%u bursts=%u cksum=%08x\n",
               width, burst, pattern, eng,
               m / 10u, m % 10u, w / 10u, w % 10u,
               eff / 10u, eff % 10u,
               (uint32_t)r->beats, (uint32_t)r->cycles,
               (uint32_t)r->bursts, r->checksum);
}

int main(void)
{
    log_printf("\nLPDDR2 BENCH start\n");

    /* Wait for UniPHY calibration (status bit0 init_done,
     * bit1 cal_success, bit2 cal_fail). */
    uint32_t status = 0;
    for (int i = 0; i < 500; i++) {
        status = IORD_32DIRECT(STATUS_BASE, 0);
        if (status & 1u)
            break;
        delay_ms(10);
    }
    log_printf("mem status=%u init_done=%u cal_success=%u cal_fail=%u\n",
               status, status & 1u, (status >> 1) & 1u,
               (status >> 2) & 1u);
    if (!(status & 2u)) {
        log_printf("BENCH DONE (calibration failed)\n");
        for (;;) { }
    }

    uint32_t width_a = eng_read(ENG_A_BASE, R_DATA_W);
    uint32_t width_b = eng_read(ENG_B_BASE, R_DATA_W);
    log_printf("engine A width=%u clk=%u, engine B width=%u clk=%u, "
               "span=%u pending=%u run_ms=%u theoretical=%u MB/s\n",
               width_a, ENG_A_CLK_HZ, width_b, ENG_B_CLK_HZ,
               SPAN_BYTES, PENDING, RUN_MS, THEORETICAL_MBPS);

    /* CPU sanity access before saturating the bus. */
    volatile uint32_t *mem = (volatile uint32_t *)LPDDR2_BASE;
    mem[0] = 0x12345678u;
    mem[1024] = 0x9abcdef0u;
    log_printf("cpu sanity mem[0]=%08x mem[1024]=%08x\n",
               mem[0], mem[1024]);

    static const uint32_t bursts[] = {4, 8, 16, 32};
    uint32_t led = 0;
    for (unsigned bi = 0; bi < sizeof(bursts) / sizeof(bursts[0]); bi++) {
        uint32_t burst = bursts[bi];
        result_t ra, rb;

        /* Write only (engine A) */
        eng_config(ENG_A_BASE, MODE_WRITE, burst, 0);
        eng_write(ENG_A_BASE, R_CTRL, 1u);
        delay_ms(RUN_MS);
        eng_write(ENG_A_BASE, R_CTRL, 0);
        eng_wait_idle(ENG_A_BASE);
        eng_collect(ENG_A_BASE, &ra);
        print_result("W", "A", width_a, burst, &ra, ENG_A_CLK_HZ);
        IOWR_32DIRECT(LED_BASE, 0, ~(++led & 7u));

        /* Read only (engine A) */
        eng_config(ENG_A_BASE, MODE_READ, burst, 0);
        eng_write(ENG_A_BASE, R_CTRL, 1u);
        delay_ms(RUN_MS);
        eng_write(ENG_A_BASE, R_CTRL, 0);
        eng_wait_idle(ENG_A_BASE);
        eng_collect(ENG_A_BASE, &ra);
        print_result("R", "A", width_a, burst, &ra, ENG_A_CLK_HZ);
        IOWR_32DIRECT(LED_BASE, 0, ~(++led & 7u));

        /* Read + write (A writes span 0, B reads span 1) */
        eng_config(ENG_A_BASE, MODE_WRITE, burst, 0);
        eng_config(ENG_B_BASE, MODE_READ, burst, SPAN_BYTES);
        eng_write(ENG_A_BASE, R_CTRL, 1u);
        eng_write(ENG_B_BASE, R_CTRL, 1u);
        delay_ms(RUN_MS);
        eng_write(ENG_A_BASE, R_CTRL, 0);
        eng_write(ENG_B_BASE, R_CTRL, 0);
        eng_wait_idle(ENG_A_BASE);
        eng_wait_idle(ENG_B_BASE);
        eng_collect(ENG_A_BASE, &ra);
        eng_collect(ENG_B_BASE, &rb);
        print_result("RW", "A", width_a, burst, &ra, ENG_A_CLK_HZ);
        print_result("RW", "B", width_b, burst, &rb, ENG_B_CLK_HZ);
        {
            uint32_t ma = mbps_x10(&ra, width_a / 8u, ENG_A_CLK_HZ);
            uint32_t mb = mbps_x10(&rb, width_b / 8u, ENG_B_CLK_HZ);
            uint32_t tot = ma + mb;
            log_printf("RESULT width=%u burst=%u pattern=RW_TOTAL "
                       "eng=AB mbps=%u.%u wait_pct=0.0 eff_pct=%u.%u\n",
                       width_a, burst, tot / 10u, tot % 10u,
                       (tot / 8u) / 10u, (tot / 8u) % 10u);
        }
        IOWR_32DIRECT(LED_BASE, 0, ~(++led & 7u));
    }

    log_printf("BENCH DONE\n");
    for (;;)
        delay_ms(1000);
    return 0;
}
