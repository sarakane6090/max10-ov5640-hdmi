/* SPDX-License-Identifier: MIT */
#include "log.h"
#include "../board.h"
#include <stdarg.h>

void delay_us(uint32_t us)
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
/* Minimal integer-only formatter for log_printf.
 * The newlib/picolibc vsnprintf pulls in floating-point printf
 * (~30 KB), which left <100 bytes of stack in the 128 KB on-chip
 * RAM once the RAW8 stage code was added (stack smashing on
 * hardware).  Supported: %d %i %u %x %X %s %c %%, optional 'l',
 * zero-pad and field width (e.g. %08lx, %02x). */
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
        if (*f == 'l') f++;          /* long == int on RV32 */
        char tmp[16];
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

void log_printf(const char *fmt, ...)
{
    static char buf[256]; /* static: main-loop only, saves stack */
    va_list ap;
    va_start(ap, fmt);
    mini_vsnprintf(buf, sizeof(buf), fmt, ap);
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

