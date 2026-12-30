/* SPDX-License-Identifier: MIT */
#include "buffer_manager.h"
#include "../board.h"
#include "../utils/log.h"

volatile int      surf_state[N_SURF];
volatile uint32_t ready_seq[N_SURF];
volatile uint32_t seq_counter;
volatile int      displaying_idx = -1;
volatile int      queued_idx = -1;
volatile int      writing_idx = -1;
volatile uint32_t vsync_isr_cnt, capture_isr_cnt;
volatile uint32_t queue_cnt, assign_cnt, drop_ready_cnt;
volatile uint32_t late_drop_cnt, missed_capture_cnt;
volatile uint32_t warmup_drop_cnt, mgr_error_cnt, repeat_sw_cnt;
volatile uint32_t bad_word_drop_cnt, ovf_drop_cnt, good_frame_cnt;
/* Bad-frame forensics (2026-12-30): which quality-gate condition
 * fired, and by how much.  Deltas are expected-actual, so a missing
 * pixel/byte/word is positive.  Buckets: [0]=delta<=0 (but bad for
 * another reason, or over-long), [1..4]=delta 1..4, [5]=5..8,
 * [6]=9..16, [7]=17..64, [8]=65..320, [9]=>320. */
volatile uint32_t bad_cond_pix, bad_cond_pops, bad_cond_lines;
volatile uint32_t bad_hist_pix[10], bad_hist_bytes[10];
volatile uint32_t bad_hist_pops[10], bad_hist_lines[10];
volatile uint32_t last_bad_pix, last_bad_bytes;
volatile uint32_t last_bad_pops, last_bad_lines, last_bad_ovf;
static int bad_bucket(int32_t d)
{
    if (d <= 0) return 0;
    if (d <= 4) return (int)d;
    if (d <= 8) return 5;
    if (d <= 16) return 6;
    if (d <= 64) return 7;
    if (d <= 320) return 8;
    return 9;
}
volatile uint32_t last_cam_frame_cnt;
volatile int      warmup_remaining = 2;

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
    int pick = -1;
    for (int i = 0; i < N_SURF; i++) {
        if (surf_state[i] == SURF_FREE) { pick = i; break; }
    }
    if (pick < 0) {
        /* Fallback: reuse newest READY not queued for display
           (drop that frame). Never reuse DISPLAYING or queued. */
        for (int i = 0; i < N_SURF; i++) {
            if (surf_state[i] == SURF_READY && i != queued_idx &&
                (pick < 0 || ready_seq[i] > ready_seq[pick]))
                pick = i;
        }
        if (pick >= 0)
            drop_ready_cnt++;
    }
    if (pick < 0) {
        mgr_error_cnt++;    /* should not happen with 3 surfaces */
        return;
    }
    surf_state[pick] = SURF_WRITING;
    writing_idx = pick;
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_WR_SHADOW, surf_base(pick));
    assign_cnt++;
}

void buffer_manager_vsync_isr(void *context)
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
        repeat_sw_cnt++;
    surf_state[active] = SURF_DISPLAYING;
    displaying_idx = active;
    queue_ready_locked();
    assign_writer_locked();
}

void buffer_manager_capture_isr(void *context)
{
    (void)context;
    IOWR_32DIRECT(CAM_CTRL_BASE, CAM_IRQ_STATUS, 0x1u);
    capture_isr_cnt++;
    uint32_t wr_status = IORD_32DIRECT(CAM_CTRL_BASE, CAM_WR_STATUS);
    int completed = (int)((wr_status >> 4) & 3u);
    int active_wr = (int)(wr_status & 3u);
    int in_progress = (int)((wr_status >> 7) & 1u);
    uint32_t frames = IORD_32DIRECT(CAM_CTRL_BASE, CAM_FRAME_CNT);
    if (last_cam_frame_cnt != 0 && frames > last_cam_frame_cnt + 1)
        missed_capture_cnt += frames - last_cam_frame_cnt - 1;
    last_cam_frame_cnt = frames;
    if (completed >= N_SURF) {
        mgr_error_cnt++;
        return;
    }
    if (warmup_remaining > 0) {
        warmup_remaining--;
        warmup_drop_cnt++;
        if (surf_state[completed] == SURF_WRITING) {
            surf_state[completed] = SURF_FREE;
            if (writing_idx == completed)
                writing_idx = -1;
        }
        assign_writer_locked();
        return;
    }
    if (in_progress && active_wr == completed) {
        /* IRQ arrived after the next frame already started writing
           into the completed surface (HW reuse fallback): that frame
           is being overwritten, drop it and keep writing here. The
           display repeats its current surface. */
        late_drop_cnt++;
        surf_state[completed] = SURF_WRITING;
        writing_idx = completed;
        return;
    }
    if (surf_state[completed] != SURF_WRITING) {
        mgr_error_cnt++;
        assign_writer_locked();
        return;
    }
    /* Quality gate: only queue frames with the exact expected word
       count and no FIFO overflow in that frame. A short/long frame
       (sensor DVP disturbance) would shear on display; dropping it
       and repeating the previous good frame is strictly better. */
    {
        uint32_t pops = IORD_32DIRECT(CAM_CTRL_BASE, 56);
        uint32_t ovf  = IORD_32DIRECT(CAM_CTRL_BASE, 36) >> 16;
        uint32_t pix  = IORD_32DIRECT(CAM_CTRL_BASE, CAM_PIX_FRAME);
        uint32_t lns  = IORD_32DIRECT(CAM_CTRL_BASE, CAM_LINES_FRAME);
        if (pops != 230400u || ovf != 0 || pix != 921600u || lns != 720u) {
            uint32_t byt = IORD_32DIRECT(CAM_CTRL_BASE, CAM_BYTES_FRAME);
            if (pix != 921600u) bad_cond_pix++;
            if (pops != 230400u) bad_cond_pops++;
            if (lns != 720u) bad_cond_lines++;
            bad_hist_pix[bad_bucket(921600 - (int32_t)pix)]++;
            bad_hist_bytes[bad_bucket(921600 - (int32_t)byt)]++;
            bad_hist_pops[bad_bucket(230400 - (int32_t)pops)]++;
            bad_hist_lines[bad_bucket(720 - (int32_t)lns)]++;
            last_bad_pix = pix; last_bad_bytes = byt;
            last_bad_pops = pops; last_bad_lines = lns; last_bad_ovf = ovf;
            if (pops != 230400u || pix != 921600u || lns != 720u)
                bad_word_drop_cnt++;
            if (ovf != 0) ovf_drop_cnt++;
            surf_state[completed] = SURF_FREE;
            if (writing_idx == completed)
                writing_idx = -1;
            assign_writer_locked();
            return;
        }
        good_frame_cnt++;
    }
    surf_state[completed] = SURF_READY;
    ready_seq[completed] = ++seq_counter;
    if (writing_idx == completed)
        writing_idx = -1;
    queue_ready_locked();
    assign_writer_locked();
}

const char *buffer_manager_state_name(int s)
{
    switch (s) {
    case SURF_FREE:       return "FREE";
    case SURF_WRITING:    return "WRIT";
    case SURF_READY:      return "READY";
    case SURF_DISPLAYING: return "DISP";
    default:              return "?";
    }
}

/* Statistics are emitted as short lines with a brief pause between
 * them: with the shared 2000-spin budget in log_printf(), a long
 * line is truncated once the 64-byte JTAG UART TX FIFO fills
 * before the host terminal drains it.  Short lines plus pauses
 * (main loop only; capture/display are interrupt-driven) keep the
 * full statistics readable when a terminal is attached, and are
 * simply dropped when none is. */
void buffer_manager_print_bad_hist(const char *tag)
{
    log_printf("%s cond pix=%lu pops=%lu lines=%lu\n", tag,
           (unsigned long)bad_cond_pix, (unsigned long)bad_cond_pops,
           (unsigned long)bad_cond_lines);
    delay_us(200000);
    log_printf("%s dpix 0=%lu 1=%lu 2=%lu 3=%lu 4=%lu\n", tag,
           (unsigned long)bad_hist_pix[0], (unsigned long)bad_hist_pix[1],
           (unsigned long)bad_hist_pix[2], (unsigned long)bad_hist_pix[3],
           (unsigned long)bad_hist_pix[4]);
    delay_us(200000);
    log_printf("%s dpix 5-8=%lu 9-16=%lu 17-64=%lu 65p=%lu\n", tag,
           (unsigned long)bad_hist_pix[5], (unsigned long)bad_hist_pix[6],
           (unsigned long)bad_hist_pix[7],
           (unsigned long)(bad_hist_pix[8] + bad_hist_pix[9]));
    delay_us(200000);
    log_printf("%s dbyt 0=%lu 1=%lu 2=%lu 3=%lu 4=%lu\n", tag,
           (unsigned long)bad_hist_bytes[0], (unsigned long)bad_hist_bytes[1],
           (unsigned long)bad_hist_bytes[2], (unsigned long)bad_hist_bytes[3],
           (unsigned long)bad_hist_bytes[4]);
    delay_us(200000);
    log_printf("%s dbyt 5-8=%lu 9-16=%lu 17-64=%lu 65p=%lu\n", tag,
           (unsigned long)bad_hist_bytes[5], (unsigned long)bad_hist_bytes[6],
           (unsigned long)bad_hist_bytes[7],
           (unsigned long)(bad_hist_bytes[8] + bad_hist_bytes[9]));
    delay_us(200000);
    log_printf("%s dpops 0=%lu 1=%lu 2p=%lu dlines0=%lu 1p=%lu\n", tag,
           (unsigned long)bad_hist_pops[0], (unsigned long)bad_hist_pops[1],
           (unsigned long)(bad_hist_pops[2] + bad_hist_pops[3] +
                           bad_hist_pops[4] + bad_hist_pops[5] +
                           bad_hist_pops[6] + bad_hist_pops[7] +
                           bad_hist_pops[8] + bad_hist_pops[9]),
           (unsigned long)bad_hist_lines[0],
           (unsigned long)(bad_hist_lines[1] + bad_hist_lines[2] +
                           bad_hist_lines[3] + bad_hist_lines[4] +
                           bad_hist_lines[5] + bad_hist_lines[6] +
                           bad_hist_lines[7] + bad_hist_lines[8] +
                           bad_hist_lines[9]));
    delay_us(200000);
    log_printf("%s lastbad pix=%lu byt=%lu pops=%lu lns=%lu ovf=%lu\n", tag,
           (unsigned long)last_bad_pix, (unsigned long)last_bad_bytes,
           (unsigned long)last_bad_pops, (unsigned long)last_bad_lines,
           (unsigned long)last_bad_ovf);
    delay_us(200000);
}

