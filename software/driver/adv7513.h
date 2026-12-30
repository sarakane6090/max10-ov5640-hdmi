/* SPDX-License-Identifier: MIT */
#ifndef ADV7513_H
#define ADV7513_H
#include <stdint.h>
int adv7513_open(const char *name);
int adv7513_write(uint8_t reg, uint8_t val);
int adv7513_read(uint8_t reg, uint8_t *val);
#endif
