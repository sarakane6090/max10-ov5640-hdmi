/* SPDX-License-Identifier: MIT */
#ifndef OV5640_H
#define OV5640_H
#include <stdint.h>
int ov5640_open(const char *name);
int ov5640_write(uint16_t reg, uint8_t val);
int ov5640_read(uint16_t reg, uint8_t *val);
int ov5640_probe(void);
int ov5640_init(void);
void ov5640_set_color_config(void);
int ov5640_set_timing_raw30(const char *tag);
int ov5640_set_timing_raw67low(const char *tag);
int ov5640_set_timing_raw67mid(const char *tag);
int ov5640_set_timing_raw60(const char *tag);
#endif
