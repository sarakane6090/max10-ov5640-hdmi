// Framebuffer reader + 720p video timing generator (v2 triple buffer)
// - Reads RGB565 pixels from LPDDR2 via Avalon-MM burst master (64-bit data)
// - Synchronous FIFO RAM (M9K) + 8-pixel shift register for unpacking;
//   reader runs in pixel clock domain, Platform Designer interconnect
//   inserts clock crossing to the UniPHY AFI clock domain
// - Outputs 24-bit RGB + DE/HSYNC/VSYNC for ADV7513 (Input ID 0, RGB 4:4:4)
// Control registers (Avalon slave, word addressed, v2 triple buffer):
//   0: CTRL      [0]=enable [1]=use hw_fb_base input (legacy double buf)
//   1: RD_SHADOW read-side shadow base (latched to ACTIVE at frame start)
//   2: FRAME_CNT  3: UNDERFLOW  4: STRIDE (bytes)
//   5: ACTIVE_BASE (currently displayed surface base, read only)
//   6: IRQ_STATUS [0]=vsync [1]=draw_done (write 1 to clear)
//   7: IRQ_ENABLE [0]=vsync [1]=draw_done
//   8: CONFLICT_CNT (write==display surface events; write clears)
//   9: SWAP_CNT (write clears)  10: REPEAT_CNT (write clears)
//  11: WR_STATUS [0]=wr_valid [2:1]=wr_idx [3]=draw_valid
//      [5:4]=draw_idx [6]=ext_wr_valid_sync [9:7]=ext_wr_onehot_sync
//      [11:10]=draw_done_idx
//  12: DRAW_BEGIN (write surface index; SW writer declares surface)
//  13: DRAW_DONE  (write surface index; raises irq_draw)
//  14: VSYNC_IRQ_CNT  15: DRAW_IRQ_CNT
//  16: RD_STATUS [3:2]=active_idx [5:4]=shadow_idx [6]=active_valid
//      [7]=shadow_pending (shadow != active)
//  17: SHADOW_WRITE_CNT
//  18: BW_RD_BEATS 19: BW_RD_WAIT 20: BW_RD_BURSTS 21: BW_RD_REQ_CYC
//  22: BW_PIX_CYCLES 23: BW_FIFO_MAX 24: BW_INFLIGHT_MAX 25: BW_FIFO_LEVEL
//      (bandwidth counters, free-running, wrap at 32 bits)
//  26: OSD_CTRL [0]=enable (default 1)  27: OSD_CAM_X10  28: OSD_EFF_X10
//      (FPS OSD overlay, display-side; values are fps x10)
//  29: FETCH_STATE {cancel_pending, req_active, discard[9:0],
//      beats_inflight[9:0], fifo_level[9:0]}
//  30: FETCH_DIAG {watchdog_cnt[7:0], stray_cnt[7:0], drop_cnt[15:0]}
//  31: DISCARD_STAT {max_discard[9:0], discard_frames[21:0]}
module fb_reader (
    input  logic        clk,
    input  logic        reset_n,
    // Avalon-MM slave (control)
    input  logic [4:0]  ctrl_address,
    input  logic        ctrl_write,
    input  logic [31:0] ctrl_writedata,
    input  logic        ctrl_read,
    output logic [31:0] ctrl_readdata,
    output logic        ctrl_waitrequest,
    // Avalon-MM master (framebuffer read)
    output logic [31:0] mem_address,
    output logic [6:0]  mem_burstcount,
    output logic        mem_read,
    input  logic [63:0] mem_readdata,
    input  logic        mem_readdatavalid,
    input  logic        mem_waitrequest,
    output logic [7:0]  mem_byteenable,
    // Hardware framebuffer base (cam_capture completed_base), latched
    // at frame start when CTRL[1]=1
    input  logic [31:0] hw_fb_base,
    // Writer surface report (cam_capture) for conflict detection
    input  logic [2:0]  wr_active_onehot,
    input  logic        wr_valid_in,
    // Displayed surface report + interrupts (v2)
    output logic [2:0]  rd_active_onehot,
    output logic        rd_valid_out,
    output logic        irq_vsync,
    output logic        irq_draw,
    // Video conduit out
    output logic [23:0] vid_data,
    output logic        vid_de,
    output logic        vid_hsync,
    output logic        vid_vsync
);
    // 1280x720@60 timing (pixel clock 74.1667 MHz -> 59.93 Hz)
    localparam int H_ACTIVE = 1280;
    localparam int H_FRONT  = 44;
    localparam int H_SYNC   = 40;
    localparam int H_BACK   = 220;
    localparam int H_TOTAL  = H_ACTIVE + H_FRONT + H_SYNC + H_BACK; // 1650
    localparam int V_ACTIVE = 720;
    localparam int V_FRONT  = 5;
    localparam int V_SYNC   = 5;
    localparam int V_BACK   = 20;
    localparam int V_TOTAL  = V_ACTIVE + V_FRONT + V_SYNC + V_BACK; // 750

    localparam int BURST_BEATS = 32;              // 16 x 64-bit = 64 pixels
    localparam int FIFO_DEPTH  = 512;             // 64-bit words
    localparam int FIFO_AW     = 9;


    // ---------------- Control registers ----------------
    // v2 triple-buffer management:
    //  - fb_base is the read-side SHADOW base. Software may write it at
    //    any time; hardware latches it into active_base (and the fetch
    //    engine) only at frame_start (start of vertical blank), so the
    //    displayed surface can never change mid-frame.
    //  - irq_vsync pulses (level, held until cleared) at frame_start.
    //  - DRAW_BEGIN/DRAW_DONE let a software writer (test pattern)
    //    declare which surface it is drawing; DRAW_DONE raises irq_draw.
    //  - An external writer (cam_capture) reports its in-progress
    //    surface as one-hot + valid; conflict_cnt counts frame starts
    //    (and DRAW_BEGINs) where writing surface == displaying surface.
    // Surface index is base[22:21] with the 2 MiB surface stride used
    // by software (FB0 +0x000000, FB1 +0x200000, FB2 +0x400000).
    logic        ctrl_enable, ctrl_hw_base;
    logic [31:0] fb_base;          // read shadow base
    logic [31:0] active_base;      // latched at frame_start
    logic        active_valid;
    logic [31:0] stride_bytes;
    logic [31:0] frame_cnt;
    logic [31:0] underflow_cnt;
    logic [1:0]  irq_pending;      // [0]=vsync [1]=draw_done
    logic [1:0]  irq_enable;
    logic [31:0] conflict_cnt, swap_cnt, repeat_cnt;
    logic [31:0] vsync_irq_cnt, draw_irq_cnt, shadow_write_cnt;
    logic [1:0]  draw_idx, draw_done_idx;
    logic [31:0] bw_rd_beats, bw_rd_wait, bw_rd_bursts, bw_rd_req_cyc;
    logic [31:0] bw_pix_cycles, bw_fifo_max, bw_inflight_max;
    logic [9:0]  fifo_level;  // FIFO_DEPTH=512, declared early for ctrl mux
    // Fetch-engine state, declared early for the ctrl read mux.
    // discard_remaining counts beats already requested from a
    // previous frame that must be thrown away when they arrive;
    // beats_inflight counts beats requested for the current frame
    // that will enter the FIFO.  Keeping the two counts separate
    // (and never letting either underflow) is what prevents the
    // boot-dependent permanent-magenta trap seen 2026-12-30:
    // the old 8-bit discard count could wrap to 255 at a frame
    // boundary, after which every new burst was discarded and
    // beats_inflight never drained, so the reader issued only a
    // few bursts per frame forever (fb bandwidth ~0, capture
    // normal, full-screen magenta until reconfiguration).
    logic [9:0]  beats_inflight;
    logic [9:0]  discard_remaining;
    logic        req_active;       // mem_read asserted, awaiting acceptance
    logic        cancel_pending;   // frame ended with a request still
                                   // waitrequested; hold mem_read until
                                   // accepted (Avalon protocol), then
                                   // discard its beats
    logic [31:0] diag_stray_cnt, diag_drop_cnt;
    logic [31:0] diag_discard_frames, diag_watchdog_cnt;
    logic [9:0]  diag_max_discard;
    logic        draw_valid;

    function automatic logic [1:0] idx_of(input logic [31:0] base);
        return base[22:21];
    endfunction
    function automatic logic [2:0] onehot_of(input logic [1:0] idx);
        return (idx == 2'd0) ? 3'b001 :
               (idx == 2'd1) ? 3'b010 :
               (idx == 2'd2) ? 3'b100 : 3'b000;
    endfunction

    // External writer surface: 2-flop synchronizer (one-hot encoding so
    // a torn sample is recognisable as "not exactly one bit set").
    logic [2:0] wr_oh_s1, wr_oh_s2;
    logic       wr_valid_s1, wr_valid_s2;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            wr_oh_s1 <= '0; wr_oh_s2 <= '0;
            wr_valid_s1 <= 1'b0; wr_valid_s2 <= 1'b0;
        end else begin
            wr_oh_s1 <= wr_active_onehot; wr_oh_s2 <= wr_oh_s1;
            wr_valid_s1 <= wr_valid_in;   wr_valid_s2 <= wr_valid_s1;
        end
    end
    wire ext_wr_valid = wr_valid_s2 &&
        ((wr_oh_s2 == 3'b001) || (wr_oh_s2 == 3'b010) ||
         (wr_oh_s2 == 3'b100));
    wire [1:0] ext_wr_idx = (wr_oh_s2 == 3'b010) ? 2'd1 :
                            (wr_oh_s2 == 3'b100) ? 2'd2 : 2'd0;
    wire       eff_wr_valid = draw_valid || ext_wr_valid;
    wire [1:0] eff_wr_idx   = draw_valid ? draw_idx : ext_wr_idx;

    assign irq_vsync = irq_pending[0] & irq_enable[0];
    assign irq_draw  = irq_pending[1] & irq_enable[1];
    assign rd_active_onehot = active_valid ? onehot_of(idx_of(active_base))
                                           : 3'b000;
    assign rd_valid_out = active_valid & ctrl_enable;

    assign ctrl_waitrequest = 1'b0;
    always_comb begin
        case (ctrl_address)
            5'd0:    ctrl_readdata = {30'd0, ctrl_hw_base, ctrl_enable};
            5'd1:    ctrl_readdata = fb_base;
            5'd2:    ctrl_readdata = frame_cnt;
            5'd3:    ctrl_readdata = underflow_cnt;
            5'd4:    ctrl_readdata = stride_bytes;
            5'd5:    ctrl_readdata = active_base;
            5'd6:    ctrl_readdata = {30'd0, irq_pending};
            5'd7:    ctrl_readdata = {30'd0, irq_enable};
            5'd8:    ctrl_readdata = conflict_cnt;
            5'd9:    ctrl_readdata = swap_cnt;
            5'd10:   ctrl_readdata = repeat_cnt;
            5'd11:   ctrl_readdata = {20'd0, draw_done_idx, wr_oh_s2,
                                      wr_valid_s2, draw_idx, draw_valid,
                                      eff_wr_idx, eff_wr_valid};
            5'd12:   ctrl_readdata = {29'd0, draw_valid, draw_idx};
            5'd13:   ctrl_readdata = {30'd0, draw_done_idx};
            5'd14:   ctrl_readdata = vsync_irq_cnt;
            5'd15:   ctrl_readdata = draw_irq_cnt;
            5'd16:   ctrl_readdata = {24'd0, (fb_base != active_base),
                                      active_valid, idx_of(fb_base),
                                      idx_of(active_base), 2'b00};
            5'd17:   ctrl_readdata = shadow_write_cnt;
            5'd18:   ctrl_readdata = bw_rd_beats;
            5'd19:   ctrl_readdata = bw_rd_wait;
            5'd20:   ctrl_readdata = bw_rd_bursts;
            5'd21:   ctrl_readdata = bw_rd_req_cyc;
            5'd22:   ctrl_readdata = bw_pix_cycles;
            5'd23:   ctrl_readdata = bw_fifo_max;
            5'd24:   ctrl_readdata = bw_inflight_max;
            5'd25:   ctrl_readdata = {21'd0, fifo_level};
            5'd26:   ctrl_readdata = {31'd0, osd_enable};
            5'd27:   ctrl_readdata = {20'd0, osd_cam_x10};
            5'd28:   ctrl_readdata = {20'd0, osd_eff_x10};
            5'd29:   ctrl_readdata = {cancel_pending, req_active,
                                      discard_remaining, beats_inflight,
                                      fifo_level};
            5'd30:   ctrl_readdata = {diag_watchdog_cnt[7:0],
                                      diag_stray_cnt[7:0],
                                      diag_drop_cnt[15:0]};
            5'd31:   ctrl_readdata = {diag_max_discard,
                                      diag_discard_frames[21:0]};
            default: ctrl_readdata = 32'hDEAD_BEEF;
        endcase
    end

    // ---------------- Video timing ----------------
    logic [11:0] h_cnt;
    logic [10:0] v_cnt;
    // Pulse at start of vertical blank: prefetch next frame into FIFO
    wire frame_start = (h_cnt == 0) && (v_cnt == V_ACTIVE);
    wire de_int = (h_cnt < H_ACTIVE) && (v_cnt < V_ACTIVE);

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            h_cnt <= '0;
            v_cnt <= '0;
        end else begin
            if (h_cnt == H_TOTAL - 1) begin
                h_cnt <= '0;
                v_cnt <= (v_cnt == V_TOTAL - 1) ? '0 : v_cnt + 11'd1;
            end else begin
                h_cnt <= h_cnt + 12'd1;
            end
        end
    end


    // ---- Shadow latch / IRQ / conflict detection (frame boundary) ----
    wire [31:0] next_base = ctrl_hw_base ? hw_fb_base : fb_base;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            ctrl_enable      <= 1'b0;
            ctrl_hw_base     <= 1'b0;
            fb_base          <= 32'h1000_0000;
            active_base      <= 32'h1000_0000;
            active_valid     <= 1'b0;
            stride_bytes     <= 32'd2560;
            irq_pending      <= 2'b00;
            irq_enable       <= 2'b00;
            conflict_cnt     <= '0;
            swap_cnt         <= '0;
            repeat_cnt       <= '0;
            vsync_irq_cnt    <= '0;
            draw_irq_cnt     <= '0;
            shadow_write_cnt <= '0;
            draw_idx         <= '0;
            draw_done_idx    <= '0;
            draw_valid       <= 1'b0;
            osd_enable       <= 1'b1;
            osd_cam_x10      <= '0;
            osd_eff_x10      <= '0;
        end else begin
            // Software writes first; a frame_start in the same cycle
            // still latches the previous shadow (fetch engine does the
            // same), and its IRQ set below wins over a coincident clear.
            if (ctrl_write) begin
                case (ctrl_address)
                    5'd0: begin
                        ctrl_enable  <= ctrl_writedata[0];
                        ctrl_hw_base <= ctrl_writedata[1];
                    end
                    5'd1: begin
                        fb_base          <= ctrl_writedata;
                        shadow_write_cnt <= shadow_write_cnt + 32'd1;
                    end
                    5'd4: stride_bytes <= ctrl_writedata;
                    5'd6: irq_pending  <= irq_pending & ~ctrl_writedata[1:0];
                    5'd7: irq_enable   <= ctrl_writedata[1:0];
                    5'd8: conflict_cnt <= '0;
                    5'd9: swap_cnt     <= '0;
                    5'd10: repeat_cnt  <= '0;
                    5'd12: begin  // DRAW_BEGIN (index in [1:0])
                        draw_idx   <= ctrl_writedata[1:0];
                        draw_valid <= 1'b1;
                        if (!frame_start && active_valid && ctrl_enable &&
                            ctrl_writedata[1:0] == idx_of(active_base))
                            conflict_cnt <= conflict_cnt + 32'd1;
                    end
                    5'd13: begin  // DRAW_DONE (index in [1:0])
                        draw_done_idx <= ctrl_writedata[1:0];
                        draw_valid    <= 1'b0;
                        irq_pending[1] <= 1'b1;
                        draw_irq_cnt  <= draw_irq_cnt + 32'd1;
                    end
                    5'd26: osd_enable  <= ctrl_writedata[0];
                    5'd27: osd_cam_x10 <= ctrl_writedata[11:0];
                    5'd28: osd_eff_x10 <= ctrl_writedata[11:0];
                    default: ;
                endcase
            end
            if (frame_start && ctrl_enable) begin
                active_base   <= next_base;
                active_valid  <= 1'b1;
                irq_pending[0] <= 1'b1;
                vsync_irq_cnt <= vsync_irq_cnt + 32'd1;
                if (active_valid) begin
                    if (idx_of(next_base) != idx_of(active_base))
                        swap_cnt <= swap_cnt + 32'd1;
                    else
                        repeat_cnt <= repeat_cnt + 32'd1;
                end
                if (eff_wr_valid && eff_wr_idx == idx_of(next_base))
                    conflict_cnt <= conflict_cnt + 32'd1;
            end
        end
    end

    // ---------------- FIFO RAM (64-bit x 512, synchronous read) ----------------
    logic [63:0] fifo_mem [FIFO_DEPTH];
    logic [FIFO_AW-1:0] fifo_wr_ptr, fifo_rd_ptr;
    logic [63:0] fifo_rd_data;
    wire fifo_empty = (fifo_level == 0);
    wire fifo_full  = (fifo_level == FIFO_DEPTH);

    // Two-word pixel buffer (current + next), 4 pixels per word
    logic [63:0] cur_word, nxt_word;
    logic [1:0]  cur_idx;
    logic        cur_valid, nxt_valid;
    logic        rd_pending;   // FIFO read issued, data arrives this cycle
    wire fifo_rd = ctrl_enable && !frame_start && !rd_pending && !fifo_empty &&
                   !nxt_valid;

    always_ff @(posedge clk) begin
        if (fifo_rd)
            fifo_rd_data <= fifo_mem[fifo_rd_ptr];
    end

    // ---------------- Fetch engine ----------------
    // Up to 2 outstanding Avalon burst reads to hide clock-crossing and
    // LPDDR2 latency (multiple outstanding bursts).
    logic [31:0] fetch_addr;
    logic [31:0] fetch_remaining;  // bytes remaining in frame
    logic [19:0] no_valid_cnt;     // watchdog: cycles since last beat

    wire [31:0] frame_bytes_w;
    logic [31:0] frame_bytes;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            frame_bytes <= 32'd2560 * V_ACTIVE;
        else
            frame_bytes <= stride_bytes * V_ACTIVE;
    end
    assign frame_bytes_w = frame_bytes;
    wire req_accept = req_active && !mem_waitrequest;
    wire beat_is_discard = mem_readdatavalid && (discard_remaining != 0);
    wire beat_is_data = mem_readdatavalid && (discard_remaining == 0) &&
                        (beats_inflight != 0);
    wire beat_is_stray = mem_readdatavalid && (discard_remaining == 0) &&
                         (beats_inflight == 0);
    // Stray beats (arriving after a watchdog clear, or from a
    // request the old code dropped at a frame boundary) are
    // suppressed instead of shifting the picture.
    wire fifo_wr = beat_is_data && !frame_start && ctrl_enable;
    wire [10:0] fifo_occupancy = {1'b0, fifo_level} +
                                 {1'b0, beats_inflight};
    // Issue gates account for the burst being accepted in the
    // same cycle (can_issue_next): the old gate let inflight
    // reach 160 beats and fifo_level reach full (512), dropping
    // beats.  New bursts are also held while discard beats are
    // still draining, so a frame fetch always starts clean;
    // the drain is at most ~160 beats, far inside vertical blank.
    wire can_issue = ctrl_enable && !frame_start && !cancel_pending &&
                     discard_remaining == 0 && fetch_remaining != 0 &&
                     (fifo_occupancy + BURST_BEATS <= FIFO_DEPTH) &&
                     (beats_inflight + BURST_BEATS <= 128);
    wire can_issue_next = ctrl_enable && !frame_start && !cancel_pending &&
                     discard_remaining == 0 && fetch_remaining != 0 &&
                     (fifo_occupancy + (BURST_BEATS * 2) <= FIFO_DEPTH) &&
                     (beats_inflight + (BURST_BEATS * 2) <= 128);

    // Watchdog: if beats stop arriving while some are owed
    // (discard, inflight, or a waitrequested cancel), clear the
    // accounting after ~6.7 ms so the next frame can fetch again
    // instead of staying magenta until reconfiguration.  Beats
    // that arrive afterwards are suppressed as stray.  A cancel
    // request still waitrequested at that point is dropped as a
    // last resort (the interconnect is presumed wedged).
    localparam int NO_VALID_TIMEOUT = 500000;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            fetch_addr        <= '0;
            fetch_remaining   <= '0;
            beats_inflight    <= '0;
            discard_remaining <= '0;
            req_active        <= 1'b0;
            cancel_pending    <= 1'b0;
            no_valid_cnt      <= '0;
            mem_read          <= 1'b0;
            mem_address       <= '0;
            mem_burstcount    <= '0;
            mem_byteenable    <= 8'hFF;
            diag_stray_cnt    <= '0;
            diag_drop_cnt     <= '0;
            diag_discard_frames <= '0;
            diag_watchdog_cnt <= '0;
            diag_max_discard  <= '0;
        end else if (frame_start) begin
            // Every beat still owed after this edge belongs to a
            // previous frame and must be discarded: previous
            // discard beats + current-frame inflight beats + a
            // request accepted on this very edge.  A beat arriving
            // on this edge is one of them (fifo_wr is gated off),
            // hence the -1, floored at zero so the count can
            // never wrap.  A request still waitrequested is NOT
            // dropped (Avalon masters must hold read/address/
            // burstcount while waitrequest is asserted; dropping
            // it can corrupt the clock-crossing FIFO adapter):
            // it becomes cancel_pending and its beats join the
            // discard count when it is finally accepted.
            logic [10:0] discard_sum;
            discard_sum = {1'b0, discard_remaining} +
                          {1'b0, beats_inflight} +
                          (req_accept ? 11'(BURST_BEATS) : 11'd0);
            if (mem_readdatavalid && discard_sum != 0)
                discard_sum = discard_sum - 11'd1;
            discard_remaining <= discard_sum[9:0];
            if (discard_sum != 0) begin
                diag_discard_frames <= diag_discard_frames + 32'd1;
                if (discard_sum[9:0] > diag_max_discard)
                    diag_max_discard <= discard_sum[9:0];
            end
            if (beat_is_stray && discard_sum == 0)
                diag_stray_cnt <= diag_stray_cnt + 32'd1;
            beats_inflight  <= '0;
            fetch_addr      <= ctrl_hw_base ? hw_fb_base : fb_base;
            fetch_remaining <= ctrl_enable ? frame_bytes_w : 32'd0;
            no_valid_cnt    <= '0;
            if (req_active && mem_waitrequest) begin
                cancel_pending <= 1'b1;
                req_active     <= 1'b1;
                mem_read       <= 1'b1;
            end else begin
                cancel_pending <= 1'b0;
                req_active     <= 1'b0;
                mem_read       <= 1'b0;
            end
        end else begin
            logic [9:0] discard_next;
            discard_next = discard_remaining;
            if (beat_is_discard)
                discard_next = discard_next - 10'd1;
            if (cancel_pending && req_accept)
                discard_next = discard_next + 10'(BURST_BEATS);

            if (beat_is_stray)
                diag_stray_cnt <= diag_stray_cnt + 32'd1;
            if (fifo_wr && fifo_full)
                diag_drop_cnt <= diag_drop_cnt + 32'd1;

            if (mem_readdatavalid)
                no_valid_cnt <= '0;
            else if (discard_remaining != 0 || beats_inflight != 0 ||
                     cancel_pending)
                no_valid_cnt <= no_valid_cnt + 20'd1;
            else
                no_valid_cnt <= '0;

            if (no_valid_cnt >= 20'(NO_VALID_TIMEOUT) &&
                (discard_remaining != 0 || beats_inflight != 0 ||
                 cancel_pending)) begin
                discard_remaining <= '0;
                beats_inflight    <= '0;
                cancel_pending    <= 1'b0;
                req_active        <= 1'b0;
                mem_read          <= 1'b0;
                no_valid_cnt      <= '0;
                diag_watchdog_cnt <= diag_watchdog_cnt + 32'd1;
            end else begin
                discard_remaining <= discard_next;

                // Beat accounting: only data beats drain inflight;
                // discard beats drain discard_remaining above.
                case ({req_accept && !cancel_pending, beat_is_data})
                    2'b10: beats_inflight <= beats_inflight +
                                             10'(BURST_BEATS);
                    2'b01: beats_inflight <= beats_inflight - 10'd1;
                    2'b11: beats_inflight <= beats_inflight +
                                             10'(BURST_BEATS) - 10'd1;
                    default: beats_inflight <= beats_inflight;
                endcase

                // Request issue / acceptance
                if (cancel_pending) begin
                    if (req_accept) begin
                        cancel_pending <= 1'b0;
                        req_active     <= 1'b0;
                        mem_read       <= 1'b0;
                    end
                    // else hold mem_read/address/burstcount
                end else if (req_active) begin
                    if (!mem_waitrequest) begin
                        fetch_addr      <= fetch_addr + (BURST_BEATS * 8);
                        fetch_remaining <= fetch_remaining -
                                           (BURST_BEATS * 8);
                        if (can_issue_next &&
                            fetch_remaining > (BURST_BEATS * 8)) begin
                            mem_address    <= fetch_addr +
                                              (BURST_BEATS * 8);
                            mem_burstcount <= BURST_BEATS[6:0];
                            mem_read       <= 1'b1;
                            req_active     <= 1'b1;
                        end else begin
                            mem_read   <= 1'b0;
                            req_active <= 1'b0;
                        end
                    end
                end else if (can_issue) begin
                    mem_address    <= fetch_addr;
                    mem_burstcount <= BURST_BEATS[6:0];
                    mem_read       <= 1'b1;
                    req_active     <= 1'b1;
                end else begin
                    mem_read <= 1'b0;
                end
            end
        end
    end

    // FIFO pointers / level
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            fifo_wr_ptr <= '0;
            fifo_rd_ptr <= '0;
            fifo_level  <= '0;
        end else if (frame_start) begin
            fifo_wr_ptr <= '0;
            fifo_rd_ptr <= '0;
            fifo_level  <= '0;
        end else begin
            if (fifo_wr && !fifo_full) begin
                fifo_mem[fifo_wr_ptr] <= mem_readdata;
                fifo_wr_ptr <= fifo_wr_ptr + 1'b1;
            end
            if (fifo_rd)
                fifo_rd_ptr <= fifo_rd_ptr + 1'b1;
            case ({fifo_wr && !fifo_full, fifo_rd})
                2'b10:   fifo_level <= fifo_level + 1'b1;
                2'b01:   fifo_level <= fifo_level - 1'b1;
                default: fifo_level <= fifo_level;
            endcase
        end
    end

    // Bandwidth counters (pixel clock domain)
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            bw_rd_beats <= '0; bw_rd_wait <= '0; bw_rd_bursts <= '0;
            bw_rd_req_cyc <= '0; bw_pix_cycles <= '0;
            bw_fifo_max <= '0; bw_inflight_max <= '0;
        end else begin
            bw_pix_cycles <= bw_pix_cycles + 32'd1;
            if (mem_readdatavalid)
                bw_rd_beats <= bw_rd_beats + 32'd1;
            if (mem_read && mem_waitrequest)
                bw_rd_wait <= bw_rd_wait + 32'd1;
            if (mem_read)
                bw_rd_req_cyc <= bw_rd_req_cyc + 32'd1;
            if (req_active && !mem_waitrequest && !frame_start)
                bw_rd_bursts <= bw_rd_bursts + 32'd1;
            if ({21'd0, fifo_level} > bw_fifo_max)
                bw_fifo_max <= {21'd0, fifo_level};
            if ({22'd0, beats_inflight} > bw_inflight_max)
                bw_inflight_max <= {22'd0, beats_inflight};
        end
    end


    // ---------------- FPS OSD (display-side overlay) ----------------
    // Two lines at top-left, 8x16 font scaled x2 (16x32 per char):
    //   "CAM dd.d FPS" / "EFF dd.d FPS"
    // CAM = sensor fps, EFF = effective display-update fps (quality-
    // gate-passing frames actually swapped in).  Values are fps x10,
    // written by software about once per second.  The framebuffer is
    // never touched; pixels are substituted on the way to ADV7513.
    // Regs: 26 OSD_CTRL [0]=enable (default 1)
    //       27 OSD_CAM_X10  28 OSD_EFF_X10
    logic        osd_enable;
    logic [11:0] osd_cam_x10, osd_eff_x10;
    localparam int OSD_X = 16, OSD_Y = 16;      // box top-left
    localparam int OSD_W = 208, OSD_H = 88;     // 12 chars*16 + pad
    wire osd_in_box = osd_enable &&
        (h_cnt >= OSD_X) && (h_cnt < OSD_X + OSD_W) &&
        (v_cnt >= OSD_Y) && (v_cnt < OSD_Y + OSD_H);
    wire [11:0] osd_ox = h_cnt - (OSD_X + 8);   // text origin offset
    wire [10:0] osd_oy = v_cnt - (OSD_Y + 8);
    wire osd_line = (osd_oy >= 40);             // line0: 0-31, gap, line1: 40-71
    wire [10:0] osd_ly = osd_line ? (osd_oy - 40) : osd_oy;
    wire osd_in_text = osd_in_box && (osd_ox < 192) &&
                       (osd_ly < 32) && (osd_oy < 72);
    wire [3:0] osd_char_idx = osd_ox[7:4];      // 0..11
    wire [2:0] osd_col = osd_ox[3:1];
    wire [3:0] osd_row = osd_ly[4:1];
    // Values arrive as packed BCD digits {tens, ones, tenths}
    // in osd_cam_x10[11:0] / osd_eff_x10[11:0] (software converts),
    // keeping the pixel-clock path short.
    wire [11:0] osd_digits = osd_line ? osd_eff_x10[11:0]
                                      : osd_cam_x10[11:0];
    logic [4:0] osd_code;
    always_comb begin
        case (osd_char_idx)
            4'd0: osd_code = osd_line ? 5'd17 : 5'd14;  // E / C
            4'd1: osd_code = osd_line ? 5'd11 : 5'd15;  // F / A
            4'd2: osd_code = osd_line ? 5'd11 : 5'd16;  // F / M
            4'd3: osd_code = 5'd18;
            4'd4: osd_code = {1'b0, osd_digits[11:8]};
            4'd5: osd_code = {1'b0, osd_digits[7:4]};
            4'd6: osd_code = 5'd10;
            4'd7: osd_code = {1'b0, osd_digits[3:0]};
            4'd8: osd_code = 5'd18;
            4'd9: osd_code = 5'd11;   // F
            4'd10: osd_code = 5'd12;  // P
            default: osd_code = 5'd13; // S
        endcase
    end
    wire osd_border = osd_in_box &&
        ((h_cnt < OSD_X + 2) || (h_cnt >= OSD_X + OSD_W - 2) ||
         (v_cnt < OSD_Y + 2) || (v_cnt >= OSD_Y + OSD_H - 2));
    // 8x16 font ROM (M9K, synchronous read): codes 0-9 digits,
    // 10='.', 11=F 12=P 13=S 14=C 15=A 16=M 17=E 18=space
    logic [7:0] font_mem [0:303];
    initial begin
        font_mem[0] = 8'h3C;
        font_mem[1] = 8'h66;
        font_mem[2] = 8'hC3;
        font_mem[3] = 8'hC7;
        font_mem[4] = 8'hCB;
        font_mem[5] = 8'hD3;
        font_mem[6] = 8'hE3;
        font_mem[7] = 8'hC3;
        font_mem[8] = 8'hC3;
        font_mem[9] = 8'hC3;
        font_mem[10] = 8'hC3;
        font_mem[11] = 8'hC3;
        font_mem[12] = 8'hC3;
        font_mem[13] = 8'h66;
        font_mem[14] = 8'h3C;
        font_mem[15] = 8'h00;
        font_mem[16] = 8'h18;
        font_mem[17] = 8'h38;
        font_mem[18] = 8'h78;
        font_mem[19] = 8'h18;
        font_mem[20] = 8'h18;
        font_mem[21] = 8'h18;
        font_mem[22] = 8'h18;
        font_mem[23] = 8'h18;
        font_mem[24] = 8'h18;
        font_mem[25] = 8'h18;
        font_mem[26] = 8'h18;
        font_mem[27] = 8'h18;
        font_mem[28] = 8'h18;
        font_mem[29] = 8'h18;
        font_mem[30] = 8'h7E;
        font_mem[31] = 8'h00;
        font_mem[32] = 8'h3C;
        font_mem[33] = 8'h66;
        font_mem[34] = 8'hC3;
        font_mem[35] = 8'h03;
        font_mem[36] = 8'h06;
        font_mem[37] = 8'h0C;
        font_mem[38] = 8'h18;
        font_mem[39] = 8'h30;
        font_mem[40] = 8'h60;
        font_mem[41] = 8'hC0;
        font_mem[42] = 8'hC0;
        font_mem[43] = 8'hC0;
        font_mem[44] = 8'hC0;
        font_mem[45] = 8'hC0;
        font_mem[46] = 8'hFF;
        font_mem[47] = 8'h00;
        font_mem[48] = 8'h3C;
        font_mem[49] = 8'h66;
        font_mem[50] = 8'hC3;
        font_mem[51] = 8'h03;
        font_mem[52] = 8'h03;
        font_mem[53] = 8'h1C;
        font_mem[54] = 8'h03;
        font_mem[55] = 8'h03;
        font_mem[56] = 8'h03;
        font_mem[57] = 8'h03;
        font_mem[58] = 8'h03;
        font_mem[59] = 8'hC3;
        font_mem[60] = 8'hC3;
        font_mem[61] = 8'h66;
        font_mem[62] = 8'h3C;
        font_mem[63] = 8'h00;
        font_mem[64] = 8'h0C;
        font_mem[65] = 8'h1C;
        font_mem[66] = 8'h3C;
        font_mem[67] = 8'h6C;
        font_mem[68] = 8'hCC;
        font_mem[69] = 8'hCC;
        font_mem[70] = 8'hCC;
        font_mem[71] = 8'hFF;
        font_mem[72] = 8'h0C;
        font_mem[73] = 8'h0C;
        font_mem[74] = 8'h0C;
        font_mem[75] = 8'h0C;
        font_mem[76] = 8'h0C;
        font_mem[77] = 8'h0C;
        font_mem[78] = 8'h0C;
        font_mem[79] = 8'h00;
        font_mem[80] = 8'hFF;
        font_mem[81] = 8'hC0;
        font_mem[82] = 8'hC0;
        font_mem[83] = 8'hC0;
        font_mem[84] = 8'hFE;
        font_mem[85] = 8'h03;
        font_mem[86] = 8'h03;
        font_mem[87] = 8'h03;
        font_mem[88] = 8'h03;
        font_mem[89] = 8'h03;
        font_mem[90] = 8'h03;
        font_mem[91] = 8'hC3;
        font_mem[92] = 8'hC3;
        font_mem[93] = 8'h66;
        font_mem[94] = 8'h3C;
        font_mem[95] = 8'h00;
        font_mem[96] = 8'h3C;
        font_mem[97] = 8'h66;
        font_mem[98] = 8'hC0;
        font_mem[99] = 8'hC0;
        font_mem[100] = 8'hC0;
        font_mem[101] = 8'hFE;
        font_mem[102] = 8'hC3;
        font_mem[103] = 8'hC3;
        font_mem[104] = 8'hC3;
        font_mem[105] = 8'hC3;
        font_mem[106] = 8'hC3;
        font_mem[107] = 8'hC3;
        font_mem[108] = 8'hC3;
        font_mem[109] = 8'h66;
        font_mem[110] = 8'h3C;
        font_mem[111] = 8'h00;
        font_mem[112] = 8'hFF;
        font_mem[113] = 8'h03;
        font_mem[114] = 8'h03;
        font_mem[115] = 8'h06;
        font_mem[116] = 8'h06;
        font_mem[117] = 8'h0C;
        font_mem[118] = 8'h0C;
        font_mem[119] = 8'h18;
        font_mem[120] = 8'h18;
        font_mem[121] = 8'h18;
        font_mem[122] = 8'h30;
        font_mem[123] = 8'h30;
        font_mem[124] = 8'h30;
        font_mem[125] = 8'h30;
        font_mem[126] = 8'h30;
        font_mem[127] = 8'h00;
        font_mem[128] = 8'h3C;
        font_mem[129] = 8'h66;
        font_mem[130] = 8'hC3;
        font_mem[131] = 8'hC3;
        font_mem[132] = 8'hC3;
        font_mem[133] = 8'h3C;
        font_mem[134] = 8'h66;
        font_mem[135] = 8'hC3;
        font_mem[136] = 8'hC3;
        font_mem[137] = 8'hC3;
        font_mem[138] = 8'hC3;
        font_mem[139] = 8'hC3;
        font_mem[140] = 8'hC3;
        font_mem[141] = 8'h66;
        font_mem[142] = 8'h3C;
        font_mem[143] = 8'h00;
        font_mem[144] = 8'h3C;
        font_mem[145] = 8'h66;
        font_mem[146] = 8'hC3;
        font_mem[147] = 8'hC3;
        font_mem[148] = 8'hC3;
        font_mem[149] = 8'hC3;
        font_mem[150] = 8'h67;
        font_mem[151] = 8'h3E;
        font_mem[152] = 8'h03;
        font_mem[153] = 8'h03;
        font_mem[154] = 8'h03;
        font_mem[155] = 8'h03;
        font_mem[156] = 8'h03;
        font_mem[157] = 8'h66;
        font_mem[158] = 8'h3C;
        font_mem[159] = 8'h00;
        font_mem[160] = 8'h00;
        font_mem[161] = 8'h00;
        font_mem[162] = 8'h00;
        font_mem[163] = 8'h00;
        font_mem[164] = 8'h00;
        font_mem[165] = 8'h00;
        font_mem[166] = 8'h00;
        font_mem[167] = 8'h00;
        font_mem[168] = 8'h00;
        font_mem[169] = 8'h00;
        font_mem[170] = 8'h00;
        font_mem[171] = 8'h00;
        font_mem[172] = 8'h00;
        font_mem[173] = 8'h3C;
        font_mem[174] = 8'h3C;
        font_mem[175] = 8'h00;
        font_mem[176] = 8'hFF;
        font_mem[177] = 8'hC0;
        font_mem[178] = 8'hC0;
        font_mem[179] = 8'hC0;
        font_mem[180] = 8'hC0;
        font_mem[181] = 8'hFE;
        font_mem[182] = 8'hC0;
        font_mem[183] = 8'hC0;
        font_mem[184] = 8'hC0;
        font_mem[185] = 8'hC0;
        font_mem[186] = 8'hC0;
        font_mem[187] = 8'hC0;
        font_mem[188] = 8'hC0;
        font_mem[189] = 8'hC0;
        font_mem[190] = 8'hC0;
        font_mem[191] = 8'h00;
        font_mem[192] = 8'hFE;
        font_mem[193] = 8'hC3;
        font_mem[194] = 8'hC3;
        font_mem[195] = 8'hC3;
        font_mem[196] = 8'hC3;
        font_mem[197] = 8'hC3;
        font_mem[198] = 8'hFE;
        font_mem[199] = 8'hC0;
        font_mem[200] = 8'hC0;
        font_mem[201] = 8'hC0;
        font_mem[202] = 8'hC0;
        font_mem[203] = 8'hC0;
        font_mem[204] = 8'hC0;
        font_mem[205] = 8'hC0;
        font_mem[206] = 8'hC0;
        font_mem[207] = 8'h00;
        font_mem[208] = 8'h3E;
        font_mem[209] = 8'h60;
        font_mem[210] = 8'hC0;
        font_mem[211] = 8'hC0;
        font_mem[212] = 8'hC0;
        font_mem[213] = 8'h7C;
        font_mem[214] = 8'h03;
        font_mem[215] = 8'h03;
        font_mem[216] = 8'h03;
        font_mem[217] = 8'h03;
        font_mem[218] = 8'h03;
        font_mem[219] = 8'h03;
        font_mem[220] = 8'h03;
        font_mem[221] = 8'h06;
        font_mem[222] = 8'h7C;
        font_mem[223] = 8'h00;
        font_mem[224] = 8'h3C;
        font_mem[225] = 8'h66;
        font_mem[226] = 8'hC3;
        font_mem[227] = 8'hC0;
        font_mem[228] = 8'hC0;
        font_mem[229] = 8'hC0;
        font_mem[230] = 8'hC0;
        font_mem[231] = 8'hC0;
        font_mem[232] = 8'hC0;
        font_mem[233] = 8'hC0;
        font_mem[234] = 8'hC0;
        font_mem[235] = 8'hC0;
        font_mem[236] = 8'hC3;
        font_mem[237] = 8'h66;
        font_mem[238] = 8'h3C;
        font_mem[239] = 8'h00;
        font_mem[240] = 8'h3C;
        font_mem[241] = 8'h66;
        font_mem[242] = 8'hC3;
        font_mem[243] = 8'hC3;
        font_mem[244] = 8'hC3;
        font_mem[245] = 8'hC3;
        font_mem[246] = 8'hFF;
        font_mem[247] = 8'hC3;
        font_mem[248] = 8'hC3;
        font_mem[249] = 8'hC3;
        font_mem[250] = 8'hC3;
        font_mem[251] = 8'hC3;
        font_mem[252] = 8'hC3;
        font_mem[253] = 8'hC3;
        font_mem[254] = 8'hC3;
        font_mem[255] = 8'h00;
        font_mem[256] = 8'hC3;
        font_mem[257] = 8'hE7;
        font_mem[258] = 8'hFF;
        font_mem[259] = 8'hDB;
        font_mem[260] = 8'hDB;
        font_mem[261] = 8'hC3;
        font_mem[262] = 8'hC3;
        font_mem[263] = 8'hC3;
        font_mem[264] = 8'hC3;
        font_mem[265] = 8'hC3;
        font_mem[266] = 8'hC3;
        font_mem[267] = 8'hC3;
        font_mem[268] = 8'hC3;
        font_mem[269] = 8'hC3;
        font_mem[270] = 8'hC3;
        font_mem[271] = 8'h00;
        font_mem[272] = 8'hFF;
        font_mem[273] = 8'hC0;
        font_mem[274] = 8'hC0;
        font_mem[275] = 8'hC0;
        font_mem[276] = 8'hC0;
        font_mem[277] = 8'hFE;
        font_mem[278] = 8'hC0;
        font_mem[279] = 8'hC0;
        font_mem[280] = 8'hC0;
        font_mem[281] = 8'hC0;
        font_mem[282] = 8'hC0;
        font_mem[283] = 8'hC0;
        font_mem[284] = 8'hC0;
        font_mem[285] = 8'hC0;
        font_mem[286] = 8'hFF;
        font_mem[287] = 8'h00;
        font_mem[288] = 8'h00;
        font_mem[289] = 8'h00;
        font_mem[290] = 8'h00;
        font_mem[291] = 8'h00;
        font_mem[292] = 8'h00;
        font_mem[293] = 8'h00;
        font_mem[294] = 8'h00;
        font_mem[295] = 8'h00;
        font_mem[296] = 8'h00;
        font_mem[297] = 8'h00;
        font_mem[298] = 8'h00;
        font_mem[299] = 8'h00;
        font_mem[300] = 8'h00;
        font_mem[301] = 8'h00;
        font_mem[302] = 8'h00;
        font_mem[303] = 8'h00;
    end
    // Two-stage pipeline (code/row/col register, then synchronous
    // font ROM read): the combinational font+BCD path did not meet
    // pixel-clock timing.  OSD shifts right by two pixels.
    logic [4:0] osd_code_q;
    logic [3:0] osd_row_q;
    logic [2:0] osd_col_q, osd_col_q2;
    logic osd_in_box_a, osd_border_a, osd_in_text_a;
    logic osd_in_box_q, osd_border_q, osd_in_text_q;
    logic [7:0] osd_bits_q;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            osd_code_q <= '0; osd_row_q <= '0;
            osd_col_q <= '0; osd_col_q2 <= '0;
            osd_in_box_a <= 1'b0; osd_border_a <= 1'b0;
            osd_in_text_a <= 1'b0;
            osd_in_box_q <= 1'b0; osd_border_q <= 1'b0;
            osd_in_text_q <= 1'b0; osd_bits_q <= '0;
        end else begin
            osd_code_q <= osd_code; osd_row_q <= osd_row;
            osd_col_q <= osd_col;
            osd_in_box_a <= osd_in_box; osd_border_a <= osd_border;
            osd_in_text_a <= osd_in_text;
            osd_bits_q <= font_mem[{osd_code_q, osd_row_q}];
            osd_col_q2 <= osd_col_q;
            osd_in_box_q <= osd_in_box_a; osd_border_q <= osd_border_a;
            osd_in_text_q <= osd_in_text_a;
        end
    end
    wire osd_glyph = osd_in_text_q && osd_bits_q[3'd7 - osd_col_q2];
    wire [23:0] osd_rgb_q = osd_glyph  ? 24'hFFFFFF :
                            osd_border_q ? 24'h808080 : 24'h101018;

    // ---------------- Pixel output ----------------
    logic [15:0] cur_pixel;
    always_comb begin
        case (cur_idx)
            2'd0: cur_pixel = cur_word[15:0];
            2'd1: cur_pixel = cur_word[31:16];
            2'd2: cur_pixel = cur_word[47:32];
            2'd3: cur_pixel = cur_word[63:48];
        endcase
    end
    // RGB565 -> RGB888 (bit replication)
    wire [23:0] cur_rgb = {{cur_pixel[15:11], cur_pixel[15:13]},
                           {cur_pixel[10:5],  cur_pixel[10:9]},
                           {cur_pixel[4:0],   cur_pixel[4:2]}};

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            cur_word      <= '0;
            nxt_word      <= '0;
            cur_idx       <= '0;
            cur_valid     <= 1'b0;
            nxt_valid     <= 1'b0;
            rd_pending    <= 1'b0;
            vid_data      <= '0;
            vid_de        <= 1'b0;
            vid_hsync     <= 1'b0;
            vid_vsync     <= 1'b0;
            frame_cnt     <= '0;
            underflow_cnt <= '0;
        end else begin
            // 720p60 syncs are active-high
            vid_hsync <= ((h_cnt >= H_ACTIVE + H_FRONT) &&
                         (h_cnt <  H_ACTIVE + H_FRONT + H_SYNC));
            vid_vsync <= ((v_cnt >= V_ACTIVE + V_FRONT) &&
                         (v_cnt <  V_ACTIVE + V_FRONT + V_SYNC));
            vid_de    <= de_int && ctrl_enable;

            if (frame_start) begin
                frame_cnt  <= frame_cnt + 32'd1;
                cur_valid  <= 1'b0;
                nxt_valid  <= 1'b0;
                cur_idx    <= '0;
                rd_pending <= 1'b0;
                vid_data   <= '0;
            end else begin
                rd_pending <= fifo_rd;

                // FIFO word arrival: fill next buffer (or current if empty)
                if (rd_pending) begin
                    if (!cur_valid && !nxt_valid) begin
                        cur_word  <= fifo_rd_data;
                        cur_valid <= 1'b1;
                        cur_idx   <= '0;
                    end else begin
                        nxt_word  <= fifo_rd_data;
                        nxt_valid <= 1'b1;
                    end
                end

                if (de_int && ctrl_enable) begin
                    if (cur_valid) begin
                        vid_data <= osd_in_box_q ? osd_rgb_q : cur_rgb;
                        if (cur_idx == 2'd3) begin
                            cur_idx <= '0;
                            if (nxt_valid) begin
                                cur_word  <= nxt_word;
                                nxt_valid <= 1'b0;
                            end else if (rd_pending) begin
                                // Word arriving this cycle goes straight
                                // to current (override arrival handling)
                                cur_word  <= fifo_rd_data;
                                nxt_valid <= 1'b0;
                            end else begin
                                cur_valid <= 1'b0;
                            end
                        end else begin
                            cur_idx <= cur_idx + 2'd1;
                        end
                    end else begin
                        vid_data      <= osd_in_box_q ? osd_rgb_q : 24'hFF00FF; // magenta = underflow
                        underflow_cnt <= underflow_cnt + 32'd1;
                    end
                end else begin
                    vid_data <= '0;
                end
            end
        end
    end
endmodule
