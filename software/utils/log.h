/* SPDX-License-Identifier: MIT */
#ifndef LOG_H
#define LOG_H
#include <stdint.h>
void delay_us(uint32_t us);
void log_printf(const char *fmt, ...);
#endif
