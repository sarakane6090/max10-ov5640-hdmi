/* SPDX-License-Identifier: MIT */
#ifndef BUFFER_MANAGER_H
#define BUFFER_MANAGER_H
#include <stdint.h>
#include "../board.h"
enum surf_state { SURF_FREE = 0, SURF_WRITING, SURF_READY, SURF_DISPLAYING };
extern volatile int surf_state[N_SURF];
extern volatile uint32_t ready_seq[N_SURF];
extern volatile uint32_t seq_counter;
extern volatile int displaying_idx;
extern volatile int queued_idx;
extern volatile int writing_idx;
extern volatile uint32_t vsync_isr_cnt;
extern volatile uint32_t capture_isr_cnt;
extern volatile uint32_t queue_cnt;
extern volatile uint32_t assign_cnt;
extern volatile uint32_t drop_ready_cnt;
extern volatile uint32_t late_drop_cnt;
extern volatile uint32_t missed_capture_cnt;
extern volatile uint32_t warmup_drop_cnt;
extern volatile uint32_t mgr_error_cnt;
extern volatile uint32_t repeat_sw_cnt;
extern volatile uint32_t bad_word_drop_cnt;
extern volatile uint32_t ovf_drop_cnt;
extern volatile uint32_t good_frame_cnt;
extern volatile uint32_t bad_cond_pix;
extern volatile uint32_t bad_cond_pops;
extern volatile uint32_t bad_cond_lines;
extern volatile uint32_t last_bad_pix;
extern volatile uint32_t last_bad_bytes;
extern volatile uint32_t last_bad_pops;
extern volatile uint32_t last_bad_lines;
extern volatile uint32_t last_bad_ovf;
extern volatile uint32_t last_cam_frame_cnt;
extern volatile int warmup_remaining;
extern volatile uint32_t bad_hist_pix[10];
extern volatile uint32_t bad_hist_bytes[10];
extern volatile uint32_t bad_hist_pops[10];
extern volatile uint32_t bad_hist_lines[10];
void buffer_manager_vsync_isr(void *context);
void buffer_manager_capture_isr(void *context);
const char *buffer_manager_state_name(int s);
void buffer_manager_print_bad_hist(const char *tag);
#endif
