// OV5640 DVP capture -> LPDDR2 framebuffer (double buffered)
// - cam_pclk domain: assemble RGB565 pixels from 8-bit DVP byte stream,
//   pack 4 pixels into 64-bit words, push into async FIFO.
//   Frame-end marker entry (flag bit) is pushed after the last line.
// - sys clk domain: pop FIFO, collect up to 16 words, Avalon-MM burst
//   write to LPDDR2. On frame marker, publish completed_base and swap
//   the write buffer (fb_reader latches completed_base at its frame
//   start, so display never reads the buffer being written).
// Control registers (Avalon slave, word addressed, v2 triple buffer):
//   0: CTRL   [0]=enable [1]=vsync_blank_high [2]=sample_on_negedge
//             [3]=href_gap_sync [4]=triple_mode (SW-managed write shadow)
//   1: BUF0_BASE  2: BUF1_BASE  16: BUF2_BASE
//   3: STATUS [0]=overflow_sticky [1]=cur_buf_sel(legacy) [12:2]=fifo_level
//   4: FRAME_CNT (completed frames written)
//   5: LINES_VSYNC_LOW  6: WRITE_BUSY_CYC_LAST  7: BYTES_LAST_LINE
//   8: PIXELS_LAST_LINE 9: [31:16]=overflow_cnt_last [15:0]=words_line
//  10: FRAME_SYS_CYCLES 11: COMPLETED_BASE 12: FIFO_MAX_LEVEL
//  13: write=FRAME_BYTES_LIMIT / read=FRAME_BYTES_WRITTEN
//  14: POP_CNT_LAST 15: PUSH_CNT_LAST
//  17: WR_SHADOW_BASE (write: next write surface; latched to WR_ACTIVE
//      at the capture frame boundary -- immediately if the writer is
//      between frames, otherwise held pending until frame completion)
//  18: WR_ACTIVE_BASE (surface currently assigned for writing)
//  19: IRQ_STATUS [0]=capture_done (write 1 to clear)
//  20: IRQ_ENABLE [0]=capture_done
//  21: CONFLICT_CNT (write surface == display surface at capture frame
//      start; write clears)
//  22: WR_STATUS [1:0]=active_idx [3:2]=shadow_idx [5:4]=completed_idx
//      [6]=shadow_pending [7]=wr_in_progress [8]=triple_mode
//      [9]=shadow_updated_since_complete [11:10]=rd_idx_sync
//      [12]=rd_valid_sync
//  23: CAPTURE_IRQ_CNT 24: SHADOW_APPLY_CNT 25: SHADOW_LATE_CNT
//      (shadow written mid-frame, applied at completion)
//  26: REUSE_FALLBACK_CNT (frame started with no shadow update since
//      previous completion: previous surface overwritten, frame dropped)
module cam_capture (
    input  logic        clk,
    input  logic        reset_n,
    // Avalon-MM slave (control)
    input  logic [4:0]  ctrl_address,
    input  logic        ctrl_write,
    input  logic [31:0] ctrl_writedata,
    input  logic        ctrl_read,
    output logic [31:0] ctrl_readdata,
    output logic        ctrl_waitrequest,
    // Avalon-MM master (framebuffer write)
    output logic [31:0] mem_address,
    output logic [7:0]  mem_burstcount,
    output logic        mem_write,
    output logic [63:0] mem_writedata,
    input  logic        mem_waitrequest,
    output logic [7:0]  mem_byteenable,
    // Camera conduit
    input  logic        cam_pclk,
    input  logic        cam_vsync,
    input  logic        cam_href,
    input  logic [7:0]  cam_data,
    output logic [31:0] completed_base,
    // v2 triple-buffer management
    input  logic [2:0]  rd_active_onehot,
    input  logic        rd_valid_in,
    output logic [2:0]  wr_active_onehot,
    output logic        wr_valid_out,
    output logic        irq_capture
);
    localparam int FIFO_DEPTH = 1024;
    localparam int FIFO_AW    = 10;
    localparam int BURST_MAX  = 64;

    // ---------------- Control registers (sys domain) ----------------
    logic        ctrl_enable, ctrl_vsync_blank_high, ctrl_sample_negedge, ctrl_href_sync;
    logic        ctrl_triple_mode;
    logic [31:0] buf0_base, buf1_base, buf2_base, frame_bytes_limit;
    // v2 write-shadow management (driven by writer block below)
    logic [31:0] wr_shadow_base, wr_active_base;
    logic        wr_pending, wr_in_progress, shadow_updated;
    logic [1:0]  completed_idx;
    logic        cam_irq_pending, cam_irq_enable;
    logic [31:0] cam_conflict_cnt, capture_irq_cnt;
    logic [31:0] shadow_apply_cnt, shadow_late_cnt, reuse_fallback_cnt;
    function automatic logic [1:0] idx_of(input logic [31:0] base);
        return base[22:21];
    endfunction
    function automatic logic [2:0] onehot_of(input logic [1:0] idx);
        return (idx == 2'd0) ? 3'b001 :
               (idx == 2'd1) ? 3'b010 :
               (idx == 2'd2) ? 3'b100 : 3'b000;
    endfunction
    // Displayed surface report: 2-flop synchronizer (one-hot).
    logic [2:0] rd_oh_s1, rd_oh_s2;
    logic       rd_valid_s1, rd_valid_s2;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            rd_oh_s1 <= '0; rd_oh_s2 <= '0;
            rd_valid_s1 <= 1'b0; rd_valid_s2 <= 1'b0;
        end else begin
            rd_oh_s1 <= rd_active_onehot; rd_oh_s2 <= rd_oh_s1;
            rd_valid_s1 <= rd_valid_in;   rd_valid_s2 <= rd_valid_s1;
        end
    end
    wire rd_sync_valid = rd_valid_s2 &&
        ((rd_oh_s2 == 3'b001) || (rd_oh_s2 == 3'b010) ||
         (rd_oh_s2 == 3'b100));
    wire [1:0] rd_sync_idx = (rd_oh_s2 == 3'b010) ? 2'd1 :
                             (rd_oh_s2 == 3'b100) ? 2'd2 : 2'd0;
    assign irq_capture = cam_irq_pending & cam_irq_enable;

    // stats (declared early for ctrl read mux)
    logic [31:0] frame_cnt_sys;
    logic [15:0] lines_low_sys, lines_high_sys, bytes_line_sys, pix_line_sys;
    logic [31:0] pclk_per_frame_sys, frame_sys_cycles;
    logic [15:0] overflow_cnt_sys, words_line_sys;
    logic [FIFO_AW:0] fifo_level_sys, fifo_max_level;
    logic        overflow_sys;
    logic        cur_buf_sel;
    logic [31:0] frame_offset;
    logic [31:0] frame_bytes_written;
    logic [31:0] push_cnt_s1, push_cnt_sys, pop_cnt, pop_cnt_last;
    logic [31:0] frame_cyc_cnt;

    assign ctrl_waitrequest = 1'b0;
    always_comb begin
        case (ctrl_address)
            5'd0:    ctrl_readdata = {27'd0, ctrl_triple_mode, ctrl_href_sync,
                                      ctrl_sample_negedge,
                                      ctrl_vsync_blank_high, ctrl_enable};
            5'd1:    ctrl_readdata = buf0_base;
            5'd2:    ctrl_readdata = buf1_base;
            5'd3:    ctrl_readdata = {19'd0, fifo_level_sys,
                                      cur_buf_sel, overflow_sys};
            5'd4:    ctrl_readdata = frame_cnt_sys;
            5'd5:    ctrl_readdata = {16'd0, lines_low_sys};
            5'd6:    ctrl_readdata = stall_last;
            5'd7:    ctrl_readdata = {16'd0, bytes_line_sys};
            5'd8:    ctrl_readdata = {16'd0, pix_line_sys};
            5'd9:    ctrl_readdata = {overflow_cnt_sys, words_line_sys};
            5'd10:   ctrl_readdata = frame_sys_cycles;
            5'd11:   ctrl_readdata = completed_base;
            5'd12:   ctrl_readdata = {{(31-FIFO_AW){1'b0}}, fifo_max_level};
            5'd13:   ctrl_readdata = frame_bytes_written;
            5'd14:   ctrl_readdata = pop_cnt_last;
            5'd15:   ctrl_readdata = push_cnt_sys;
            5'd16:   ctrl_readdata = buf2_base;
            5'd17:   ctrl_readdata = wr_shadow_base;
            5'd18:   ctrl_readdata = wr_active_base;
            5'd19:   ctrl_readdata = {31'd0, cam_irq_pending};
            5'd20:   ctrl_readdata = {31'd0, cam_irq_enable};
            5'd21:   ctrl_readdata = cam_conflict_cnt;
            5'd22:   ctrl_readdata = {19'd0, rd_sync_valid, rd_sync_idx,
                                      shadow_updated, ctrl_triple_mode,
                                      wr_in_progress, wr_pending,
                                      completed_idx, idx_of(wr_shadow_base),
                                      idx_of(wr_active_base)};
            5'd23:   ctrl_readdata = capture_irq_cnt;
            5'd24:   ctrl_readdata = shadow_apply_cnt;
            5'd25:   ctrl_readdata = shadow_late_cnt;
            5'd26:   ctrl_readdata = reuse_fallback_cnt;
            5'd27:   ctrl_readdata = pclk_per_frame_sys;  /* 3824exp */
            default: ctrl_readdata = 32'hCAFE_5640;
        endcase
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            ctrl_enable           <= 1'b0;
            ctrl_vsync_blank_high <= 1'b1;
            ctrl_sample_negedge   <= 1'b0;
            ctrl_href_sync        <= 1'b0;
            ctrl_triple_mode      <= 1'b0;
            buf0_base             <= 32'h1000_0000;
            buf1_base             <= 32'h1020_0000;
            buf2_base             <= 32'h1040_0000;
            frame_bytes_limit     <= 32'd1280 * 32'd720 * 32'd2;
        end else if (ctrl_write) begin
            case (ctrl_address)
                5'd0: begin
                    ctrl_enable           <= ctrl_writedata[0];
                    ctrl_vsync_blank_high <= ctrl_writedata[1];
                    ctrl_sample_negedge   <= ctrl_writedata[2];
                    ctrl_href_sync        <= ctrl_writedata[3];
                    ctrl_triple_mode      <= ctrl_writedata[4];
                end
                5'd1:  buf0_base         <= ctrl_writedata;
                5'd2:  buf1_base         <= ctrl_writedata;
                5'd13: frame_bytes_limit <= ctrl_writedata;
                5'd16: buf2_base         <= ctrl_writedata;
                default: ;
            endcase
        end
    end

    // config sync to pclk domain
    logic [3:0] cfg_sync1, cfg_sync2;
    always_ff @(posedge cam_pclk) begin
        cfg_sync1 <= {ctrl_href_sync, ctrl_sample_negedge, ctrl_vsync_blank_high, ctrl_enable};
        cfg_sync2 <= cfg_sync1;
    end
    wire href_sync_p = cfg_sync2[3];
    wire sample_negedge_p = cfg_sync2[2];
    wire vsync_blank_high_p = cfg_sync2[1];
    wire enable_p = cfg_sync2[0];

    wire frame_end_pulse;  // defined in PCLK section below
    // ---------------- Async FIFO 65-bit x 512 ----------------
    logic [64:0] fifo_mem [FIFO_DEPTH];
    logic [FIFO_AW:0] wr_bin, wr_gray, rd_bin, rd_gray;
    logic [FIFO_AW:0] wr_gray_sync1, wr_gray_sync2;   // to sys
    logic [FIFO_AW:0] rd_gray_sync1, rd_gray_sync2;   // to pclk

    function automatic logic [FIFO_AW:0] bin2gray(input logic [FIFO_AW:0] b);
        return b ^ (b >> 1);
    endfunction
    function automatic logic [FIFO_AW:0] gray2bin(input logic [FIFO_AW:0] g);
        logic [FIFO_AW:0] b;
        b[FIFO_AW] = g[FIFO_AW];
        for (int i = FIFO_AW - 1; i >= 0; i--)
            b[i] = b[i+1] ^ g[i];
        return b;
    endfunction

    wire fifo_full_p = (bin2gray(wr_bin + 1'b1) ==
                        {~rd_gray_sync2[FIFO_AW:FIFO_AW-1],
                         rd_gray_sync2[FIFO_AW-2:0]});
    wire fifo_empty_s = (rd_gray == wr_gray_sync2);

    // pclk-domain push interface
    logic        fifo_push;
    logic [64:0] fifo_push_data;
    logic        overflow_p;
    logic [15:0] overflow_cnt_p;
    logic [15:0] overflow_cnt_last_p;

    always_ff @(posedge cam_pclk or negedge reset_n) begin
        if (!reset_n) begin
            wr_bin <= '0;
            wr_gray <= '0;
            rd_gray_sync1 <= '0;
            rd_gray_sync2 <= '0;
            overflow_p <= 1'b0;
            overflow_cnt_p <= '0;
            overflow_cnt_last_p <= '0;
        end else begin
            rd_gray_sync1 <= rd_gray;
            rd_gray_sync2 <= rd_gray_sync1;
            if (frame_end_pulse) begin
                overflow_cnt_last_p <= overflow_cnt_p;
                overflow_cnt_p <= '0;
            end
            if (fifo_push) begin
                if (!fifo_full_p) begin
                    fifo_mem[wr_bin[FIFO_AW-1:0]] <= fifo_push_data;
                    wr_bin  <= wr_bin + 1'b1;
                    wr_gray <= bin2gray(wr_bin + 1'b1);
                end else begin
                    overflow_p <= 1'b1;
                    if (!frame_end_pulse)
                        overflow_cnt_p <= overflow_cnt_p + 16'd1;
                end
            end
        end
    end

    // sys-domain pop interface (synchronous read, data next cycle)
    logic        fifo_rd_en;
    logic [64:0] fifo_rd_data;
    logic        fifo_rd_valid;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            rd_bin <= '0;
            rd_gray <= '0;
            wr_gray_sync1 <= '0;
            wr_gray_sync2 <= '0;
            fifo_rd_valid <= 1'b0;
            fifo_rd_data <= '0;
        end else begin
            wr_gray_sync1 <= wr_gray;
            wr_gray_sync2 <= wr_gray_sync1;
            fifo_rd_valid <= fifo_rd_en && !fifo_empty_s;
            if (fifo_rd_en && !fifo_empty_s) begin
                fifo_rd_data <= fifo_mem[rd_bin[FIFO_AW-1:0]];
                rd_bin  <= rd_bin + 1'b1;
                rd_gray <= bin2gray(rd_bin + 1'b1);
            end
        end
    end
    wire [FIFO_AW:0] fifo_level_raw = gray2bin(wr_gray_sync2) - rd_bin;
    assign fifo_level_sys = (fifo_level_raw > FIFO_DEPTH[FIFO_AW:0])
                            ? {(FIFO_AW+1){1'b0}} : fifo_level_raw;

    // ---------------- PCLK domain: DVP assembly + stats ----------------
    logic        vsync_n, href_n;
    logic [7:0]  data_n;
    always_ff @(negedge cam_pclk) begin
        vsync_n <= cam_vsync;
        href_n  <= cam_href;
        data_n  <= cam_data;
    end
    logic        vsync_q, href_q, vsync_prev, href_prev;
    logic [7:0]  data_q;
    always_ff @(posedge cam_pclk or negedge reset_n) begin
        if (!reset_n) begin
            vsync_q <= 1'b0; href_q <= 1'b0; data_q <= '0;
            vsync_prev <= 1'b0; href_prev <= 1'b0;
        end else begin
            if (sample_negedge_p) begin
                vsync_q <= vsync_n; href_q <= href_n; data_q <= data_n;
            end else begin
                vsync_q <= cam_vsync; href_q <= cam_href; data_q <= cam_data;
            end
            vsync_prev <= vsync_q;
            href_prev  <= href_q;
        end
    end

    wire blank_q    = vsync_blank_high_p ? vsync_q : ~vsync_q;
    wire blank_prev = vsync_blank_high_p ? vsync_prev : ~vsync_prev;
    wire line_active = href_q && (href_sync_p || !blank_q);

    logic [7:0]  hi_byte;
    logic        byte_phase;          // 0 = first byte of pixel
    logic [1:0]  pix_phase;           // pixel position in 64-bit word
    logic [63:0] word_buf;
    logic [15:0] bytes_line_cnt, pix_line_cnt;
    logic [15:0] lines_low_cnt, lines_high_cnt;
    logic [15:0] lines_low_last, lines_high_last;
    logic [15:0] bytes_line_last, pix_line_last;
    logic [31:0] pclk_cnt, pclk_per_frame_p;
    logic        frame_had_lines;
    logic        pending_flush, pending_marker, pending_line_marker;
    logic [9:0]  words_line_cnt, pad_remaining;
    logic [31:0] push_cnt, push_cnt_last;
    logic [15:0] words_line_last;
    logic [63:0] flush_word;
    // HREF-gap frame sync: vertical blanking gap (~20 lines) is far
    // longer than horizontal blanking (~1224 pclk). Used when the
    // sensor VSYNC output does not toggle (observed on this module).
    logic [15:0] href_gap_cnt;
    logic [15:0] lines_frame_cnt, lines_frame_last;
    wire gap_frame_end = href_sync_p && frame_had_lines &&
                         (href_gap_cnt == 16'd8192);
    assign frame_end_pulse = gap_frame_end ||
                           (!href_sync_p && blank_q && !blank_prev);

    always_ff @(posedge cam_pclk or negedge reset_n) begin
        if (!reset_n) begin
            hi_byte <= '0; byte_phase <= 1'b0; pix_phase <= '0;
            word_buf <= '0; flush_word <= '0;
            bytes_line_cnt <= '0; pix_line_cnt <= '0;
            lines_low_cnt <= '0; lines_high_cnt <= '0;
            lines_low_last <= '0; lines_high_last <= '0;
            bytes_line_last <= '0; pix_line_last <= '0;
            pclk_cnt <= '0; pclk_per_frame_p <= '0;
            frame_had_lines <= 1'b0;
            pending_flush <= 1'b0; pending_marker <= 1'b0; pending_line_marker <= 1'b0;
            words_line_cnt <= '0; pad_remaining <= '0;
            push_cnt <= '0; push_cnt_last <= '0;
            words_line_last <= '0;
            href_gap_cnt <= '0; lines_frame_cnt <= '0; lines_frame_last <= '0;
            fifo_push <= 1'b0; fifo_push_data <= '0;
        end else begin
            fifo_push <= 1'b0;
            if (fifo_push) push_cnt <= push_cnt + 32'd1;
            href_gap_cnt <= href_q ? 16'd0 :
                            (href_gap_cnt == 16'hFFFF ? 16'hFFFF
                                                      : href_gap_cnt + 16'd1);

            // ---- stats ----
            pclk_cnt <= pclk_cnt + 32'd1;
            if (vsync_q && !vsync_prev) begin
                lines_low_last  <= lines_low_cnt;
                lines_high_last <= lines_high_cnt;
                lines_low_cnt   <= '0;
                lines_high_cnt  <= '0;
                pclk_per_frame_p <= pclk_cnt;
                pclk_cnt <= '0;
            end
            if (!href_q && href_prev) begin
                if (enable_p && href_sync_p) begin
                    if (pix_phase != 2'd0 || byte_phase) begin
                        flush_word    <= word_buf;
                        pending_flush <= 1'b1;
                        pad_remaining <= (words_line_cnt >= 10'd319) ? 10'd0
                                         : 10'd319 - words_line_cnt;
                    end else begin
                        pad_remaining <= (words_line_cnt >= 10'd320) ? 10'd0
                                         : 10'd320 - words_line_cnt;
                    end
                end
                words_line_last <= {6'd0, words_line_cnt};
                lines_frame_cnt <= lines_frame_cnt + 16'd1;
                bytes_line_last <= bytes_line_cnt;
                pix_line_last   <= pix_line_cnt;
                if (vsync_q) lines_high_cnt <= lines_high_cnt + 16'd1;
                else         lines_low_cnt  <= lines_low_cnt + 16'd1;
            end
            if (href_q && !href_prev) begin
                bytes_line_cnt <= line_active ? 16'd1 : 16'd0;
                pix_line_cnt   <= '0;
                byte_phase     <= 1'b0;
                pix_phase      <= '0;
                word_buf       <= '0;
                words_line_cnt <= '0;
            end

            // ---- pending flush / marker (blanking time) ----
            if (pending_flush) begin
                fifo_push      <= enable_p;
                fifo_push_data <= {1'b0, flush_word};
                pending_flush  <= 1'b0;
            end else if (pad_remaining != 10'd0) begin
                fifo_push      <= enable_p;
                fifo_push_data <= {1'b0, 64'd0};
                pad_remaining  <= pad_remaining - 10'd1;
            end else if (pending_marker) begin
                fifo_push      <= enable_p;
                fifo_push_data <= {1'b1, 1'b1, 63'd0};
                pending_marker <= 1'b0;
            end

            // ---- frame end ----
            if (frame_end_pulse) begin
                if (frame_had_lines) begin
                    if (pix_phase != 2'd0 || byte_phase) begin
                        flush_word    <= word_buf;
                        pending_flush <= 1'b1;
                    end
                    pending_marker <= 1'b1;
                end
                frame_had_lines <= 1'b0;
                lines_frame_last <= lines_frame_cnt;
                lines_frame_cnt  <= '0;
                push_cnt_last    <= push_cnt;
                push_cnt         <= '0;
                pclk_per_frame_p <= pclk_cnt;
                pclk_cnt         <= '0;
                pix_phase  <= '0;
                byte_phase <= 1'b0;
                word_buf   <= '0;
            end

            // ---- pixel assembly ----
            if (line_active) begin
                frame_had_lines <= 1'b1;
                bytes_line_cnt  <= (href_q && !href_prev) ? 16'd1
                                   : bytes_line_cnt + 16'd1;
                if (!byte_phase) begin
                    hi_byte    <= data_q;
                    byte_phase <= 1'b1;
                end else begin
                    byte_phase   <= 1'b0;
                    pix_line_cnt <= pix_line_cnt + 16'd1;
                    word_buf[pix_phase*16 +: 16] <= {hi_byte, data_q};
                    if (pix_phase == 2'd3) begin
                        pix_phase <= '0;
                        if (words_line_cnt < 10'd320) begin
                            words_line_cnt <= words_line_cnt + 10'd1;
                            fifo_push <= enable_p;
                            fifo_push_data <= {1'b0, {hi_byte, data_q},
                                               word_buf[47:0]};
                        end
                    end else begin
                        pix_phase <= pix_phase + 2'd1;
                    end
                end
            end
        end
    end

    // ---------------- Sys domain: stats sync + frame period ----------------
    logic [15:0] lines_low_s1, lines_high_s1, bytes_line_s1, pix_line_s1;
    logic [31:0] pclk_pf_s1;
    logic        overflow_s1;
    logic [2:0]  vsync_sys_sync;
    logic [31:0] sys_cycle_cnt;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            lines_low_s1 <= '0; lines_high_s1 <= '0;
            bytes_line_s1 <= '0; pix_line_s1 <= '0; pclk_pf_s1 <= '0;
            lines_low_sys <= '0; lines_high_sys <= '0;
            bytes_line_sys <= '0; pix_line_sys <= '0;
            pclk_per_frame_sys <= '0;
            overflow_s1 <= 1'b0; overflow_sys <= 1'b0;
            push_cnt_s1 <= '0; push_cnt_sys <= '0;
            vsync_sys_sync <= '0;
            sys_cycle_cnt <= '0;
            fifo_max_level <= '0;
        end else begin
            lines_low_s1  <= lines_low_last;  lines_low_sys  <= lines_low_s1;
            lines_high_s1 <= lines_frame_last; lines_high_sys <= lines_high_s1;
            bytes_line_s1 <= bytes_line_last; bytes_line_sys <= bytes_line_s1;
            pix_line_s1   <= pix_line_last;   pix_line_sys   <= pix_line_s1;
            pclk_pf_s1    <= pclk_per_frame_p;
            pclk_per_frame_sys <= pclk_pf_s1;
            overflow_cnt_sys <= overflow_cnt_last_p;
            words_line_sys <= words_line_last;
            overflow_s1 <= overflow_p; overflow_sys <= overflow_s1;
            push_cnt_s1 <= push_cnt_last; push_cnt_sys <= push_cnt_s1;

            vsync_sys_sync <= {vsync_sys_sync[1:0], cam_vsync};
            sys_cycle_cnt  <= sys_cycle_cnt + 32'd1;
            if (!ctrl_enable)
                fifo_max_level <= '0;
            else if (fifo_level_sys > fifo_max_level)
                fifo_max_level <= fifo_level_sys;
        end
    end

    // ---------------- Sys domain: ping-pong burst writer ----------------
    // Collect FIFO words into one 64-word buffer while bursting the
    // other to LPDDR2, so collect time does not idle the Avalon bus.
    // Stream is data words (320/line, 230400/frame) + frame-end marker.
    logic [63:0] collect_buf [2][64];
    logic [7:0]  buf_len [2];
    logic        buf_ready [2];
    logic        buf_frame_end [2];
    logic        collect_sel, write_sel;
    logic [7:0]  collect_cnt;
    logic        frame_end_pending;
    // skid queue from FIFO
    logic [64:0] q0, q1;
    logic        q0_valid, q1_valid, rd_inflight;
    logic [1:0]  rd_pipe_cnt;  // reads issued but not yet valid
    // write engine
    logic        writing;
    logic [7:0]  write_idx, write_len;
    logic        write_frame_end;
    logic [31:0] line_base;
    logic [31:0] stall_cnt, stall_last;

    wire [31:0] cur_buf_base = ctrl_triple_mode ? wr_active_base
                             : (cur_buf_sel ? buf1_base : buf0_base);
    wire [1:0]  cur_buf_idx  = idx_of(cur_buf_base);
    assign wr_active_onehot = onehot_of(cur_buf_idx);
    assign wr_valid_out     = wr_in_progress & ctrl_enable;
    wire [1:0]  q_count = {1'b0, q0_valid} + {1'b0, q1_valid};
    wire        collect_free = !buf_ready[collect_sel] &&
                               !(writing && write_sel == collect_sel);
    wire        collect_accept = ctrl_enable && q0_valid && collect_free;
    wire        q_room = ({1'b0, q_count} + {1'b0, rd_pipe_cnt} -
                          (collect_accept ? 3'd1 : 3'd0)) < 3'd2;
    wire        rd_issue = ctrl_enable && q_room && !fifo_empty_s;
    wire        any_ready = buf_ready[0] || buf_ready[1] || writing;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            collect_buf <= '{default: '0};
            buf_len[0] <= '0; buf_len[1] <= '0;
            buf_ready[0] <= 1'b0; buf_ready[1] <= 1'b0;
            buf_frame_end[0] <= 1'b0; buf_frame_end[1] <= 1'b0;
            collect_sel <= 1'b0; write_sel <= 1'b0;
            collect_cnt <= '0;
            frame_end_pending <= 1'b0;
            q0 <= '0; q1 <= '0; q0_valid <= 1'b0; q1_valid <= 1'b0;
            rd_inflight <= 1'b0; rd_pipe_cnt <= '0;
            writing <= 1'b0; write_idx <= '0; write_len <= '0;
            write_frame_end <= 1'b0;
            frame_offset <= '0; line_base <= '0;
            stall_cnt <= '0; stall_last <= '0;
            fifo_rd_en <= 1'b0;
            mem_address <= '0; mem_burstcount <= '0;
            mem_write <= 1'b0; mem_writedata <= '0;
            mem_byteenable <= 8'hFF;
            cur_buf_sel <= 1'b0;
            completed_base <= 32'h1000_0000;
            wr_shadow_base <= 32'h1020_0000;
            wr_active_base <= 32'h1020_0000;
            wr_pending <= 1'b0;
            wr_in_progress <= 1'b0;
            shadow_updated <= 1'b0;
            completed_idx <= 2'd0;
            cam_irq_pending <= 1'b0;
            cam_irq_enable <= 1'b0;
            cam_conflict_cnt <= '0;
            capture_irq_cnt <= '0;
            shadow_apply_cnt <= '0;
            shadow_late_cnt <= '0;
            reuse_fallback_cnt <= '0;
            frame_cnt_sys <= '0;
            frame_cyc_cnt <= '0; frame_sys_cycles <= '0;
            frame_bytes_written <= '0;
            pop_cnt <= '0; pop_cnt_last <= '0;
        end else begin
            fifo_rd_en <= 1'b0;
            frame_cyc_cnt <= frame_cyc_cnt + 32'd1;
            // v2 management register writes. A frame completion later in
            // this block wins over a coincident IRQ clear / shadow write.
            if (ctrl_write) begin
                case (ctrl_address)
                    5'd17: begin  // WR_SHADOW_BASE
                        wr_shadow_base <= ctrl_writedata;
                        shadow_updated <= 1'b1;
                        if (!wr_in_progress) begin
                            // Between frames: this is the frame boundary
                            // window, apply before next frame's data.
                            wr_active_base   <= ctrl_writedata;
                            wr_pending       <= 1'b0;
                            shadow_apply_cnt <= shadow_apply_cnt + 32'd1;
                        end else begin
                            // Mid-frame: hold pending, latch at completion.
                            wr_pending      <= 1'b1;
                            shadow_late_cnt <= shadow_late_cnt + 32'd1;
                        end
                    end
                    5'd19: if (ctrl_writedata[0]) cam_irq_pending <= 1'b0;
                    5'd20: cam_irq_enable <= ctrl_writedata[0];
                    5'd21: cam_conflict_cnt <= '0;
                    default: ;
                endcase
            end
            if (writing)
                stall_cnt <= stall_cnt + 32'd1;  // write-busy cycles/frame

            // ---- skid queue ----
            if (fifo_rd_valid) begin
                rd_inflight <= 1'b0;
                if (!q0_valid || (collect_accept && !q1_valid)) begin
                    q0 <= fifo_rd_data;
                    q0_valid <= 1'b1;
                end else if (!q1_valid || collect_accept) begin
                    q1 <= fifo_rd_data;
                    q1_valid <= 1'b1;
                end
            end
            if (collect_accept) begin
                if (q1_valid && !fifo_rd_valid) begin
                    q0 <= q1; q0_valid <= 1'b1; q1_valid <= 1'b0;
                end else if (q1_valid && fifo_rd_valid) begin
                    q0 <= q1; q0_valid <= 1'b1;
                end else if (!fifo_rd_valid) begin
                    q0_valid <= 1'b0;
                end
            end
            if (rd_issue) begin
                fifo_rd_en <= 1'b1;
                rd_inflight <= 1'b1;
            end
            case ({rd_issue, fifo_rd_valid})
                2'b10: rd_pipe_cnt <= rd_pipe_cnt + 2'd1;
                2'b01: rd_pipe_cnt <= rd_pipe_cnt - 2'd1;
                default: ;
            endcase

            if (!ctrl_enable) begin
                wr_in_progress <= 1'b0;
                wr_pending <= 1'b0;
                buf_ready[0] <= 1'b0; buf_ready[1] <= 1'b0;
                buf_frame_end[0] <= 1'b0; buf_frame_end[1] <= 1'b0;
                collect_sel <= 1'b0; write_sel <= 1'b0;
                collect_cnt <= '0;
                frame_end_pending <= 1'b0;
                q0_valid <= 1'b0; q1_valid <= 1'b0;
                writing <= 1'b0;
                mem_write <= 1'b0;
                frame_offset <= '0; line_base <= '0;
                if (!fifo_empty_s && !rd_inflight) begin
                    fifo_rd_en <= 1'b1;
                    rd_inflight <= 1'b1;
                end
            end else begin
                // ---- collect ----
                if (collect_accept) begin
                    if (q0[64]) begin
                        if (collect_cnt != 0) begin
                            buf_len[collect_sel] <= collect_cnt;
                            buf_ready[collect_sel] <= 1'b1;
                            buf_frame_end[collect_sel] <= q0[63];
                            collect_sel <= ~collect_sel;
                            collect_cnt <= '0;
                        end else if (q0[63]) begin
                            frame_end_pending <= 1'b1;
                        end
                    end else begin
                        if (!wr_in_progress) begin
                            // First data word of a new capture frame.
                            wr_in_progress <= 1'b1;
                            if (rd_sync_valid &&
                                rd_sync_idx == cur_buf_idx)
                                cam_conflict_cnt <= cam_conflict_cnt + 32'd1;
                            if (ctrl_triple_mode && !shadow_updated &&
                                frame_cnt_sys != 0)
                                reuse_fallback_cnt <=
                                    reuse_fallback_cnt + 32'd1;
                        end
                        pop_cnt <= pop_cnt + 32'd1;
                        collect_buf[collect_sel][collect_cnt[5:0]] <= q0[63:0];
                        if (collect_cnt == 8'd63) begin
                            buf_len[collect_sel] <= 8'd64;
                            buf_ready[collect_sel] <= 1'b1;
                            buf_frame_end[collect_sel] <= 1'b0;
                            collect_sel <= ~collect_sel;
                            collect_cnt <= '0;
                        end else begin
                            collect_cnt <= collect_cnt + 8'd1;
                        end
                    end
                end

                // ---- write engine ----
                if (!writing) begin
                    mem_write <= 1'b0;
                    if (buf_ready[write_sel]) begin
                        write_len <= buf_len[write_sel];
                        write_frame_end <= buf_frame_end[write_sel];
                        write_idx <= '0;
                        buf_ready[write_sel] <= 1'b0;
                        buf_frame_end[write_sel] <= 1'b0;
                        if (frame_offset >= frame_bytes_limit) begin
                            // discard: complete immediately next cycle
                            writing <= 1'b1;
                            write_len <= 8'd0;
                        end else begin
                            mem_address <= cur_buf_base + frame_offset;
                            mem_burstcount <= buf_len[write_sel];
                            mem_writedata <= collect_buf[write_sel][0];
                            mem_byteenable <= 8'hFF;
                            mem_write <= 1'b1;
                            writing <= 1'b1;
                        end
                    end else if (frame_end_pending && !any_ready) begin
                        frame_end_pending <= 1'b0;
                        completed_base <= cur_buf_base;
                        completed_idx <= cur_buf_idx;
                        cam_irq_pending <= 1'b1;
                        capture_irq_cnt <= capture_irq_cnt + 32'd1;
                        wr_in_progress <= 1'b0;
                        if (ctrl_triple_mode) begin
                            if (wr_pending) begin
                                wr_active_base <= wr_shadow_base;
                                wr_pending <= 1'b0;
                                shadow_apply_cnt <= shadow_apply_cnt + 32'd1;
                                shadow_updated <= 1'b1;
                            end else begin
                                // SW applies the next surface in the boundary
                                // window after the capture IRQ; if it does not,
                                // the same surface is reused (frame dropped).
                                shadow_updated <= 1'b0;
                            end
                        end else begin
                            cur_buf_sel <= ~cur_buf_sel;
                        end
                        frame_offset <= '0;
                        line_base <= '0;
                        frame_cnt_sys <= frame_cnt_sys + 32'd1;
                        frame_bytes_written <= frame_offset;
                        pop_cnt_last <= pop_cnt;
                        pop_cnt <= '0;
                        frame_sys_cycles <= frame_cyc_cnt;
                        stall_last <= stall_cnt;
                        stall_cnt <= '0;
                        frame_cyc_cnt <= '0;
                    end
                end else if (write_len == 0) begin
                    // discarded buffer
                    writing <= 1'b0;
                    write_sel <= ~write_sel;
                    frame_offset <= frame_offset + {21'b0, buf_len[write_sel], 3'b0};
                    if (write_frame_end) begin
                        completed_base <= cur_buf_base;
                        completed_idx <= cur_buf_idx;
                        cam_irq_pending <= 1'b1;
                        capture_irq_cnt <= capture_irq_cnt + 32'd1;
                        wr_in_progress <= 1'b0;
                        if (ctrl_triple_mode) begin
                            if (wr_pending) begin
                                wr_active_base <= wr_shadow_base;
                                wr_pending <= 1'b0;
                                shadow_apply_cnt <= shadow_apply_cnt + 32'd1;
                                shadow_updated <= 1'b1;
                            end else begin
                                // SW applies the next surface in the boundary
                                // window after the capture IRQ; if it does not,
                                // the same surface is reused (frame dropped).
                                shadow_updated <= 1'b0;
                            end
                        end else begin
                            cur_buf_sel <= ~cur_buf_sel;
                        end
                        frame_offset <= '0;
                        line_base <= '0;
                        frame_cnt_sys <= frame_cnt_sys + 32'd1;
                        frame_bytes_written <= frame_offset;
                        pop_cnt_last <= pop_cnt;
                        pop_cnt <= '0;
                        frame_sys_cycles <= frame_cyc_cnt;
                        stall_last <= stall_cnt;
                        stall_cnt <= '0;
                        frame_cyc_cnt <= '0;
                    end
                end else if (!mem_waitrequest) begin
                    if (write_idx == write_len - 8'd1) begin
                        mem_write <= 1'b0;
                        writing <= 1'b0;
                        write_sel <= ~write_sel;
                        frame_offset <= frame_offset + {21'b0, write_len, 3'b0};
                        if (write_frame_end) begin
                            completed_base <= cur_buf_base;
                            completed_idx <= cur_buf_idx;
                            cam_irq_pending <= 1'b1;
                            capture_irq_cnt <= capture_irq_cnt + 32'd1;
                            wr_in_progress <= 1'b0;
                            if (ctrl_triple_mode) begin
                                if (wr_pending) begin
                                    wr_active_base <= wr_shadow_base;
                                    wr_pending <= 1'b0;
                                    shadow_apply_cnt <= shadow_apply_cnt + 32'd1;
                                    shadow_updated <= 1'b1;
                                end else begin
                                    // SW applies the next surface in the boundary
                                    // window after the capture IRQ; if it does not,
                                    // the same surface is reused (frame dropped).
                                    shadow_updated <= 1'b0;
                                end
                            end else begin
                                cur_buf_sel <= ~cur_buf_sel;
                            end
                            frame_offset <= '0;
                            line_base <= '0;
                            frame_cnt_sys <= frame_cnt_sys + 32'd1;
                            frame_bytes_written <= frame_offset;
                            pop_cnt_last <= pop_cnt;
                            pop_cnt <= '0;
                            frame_sys_cycles <= frame_cyc_cnt;
                        stall_last <= stall_cnt;
                        stall_cnt <= '0;
                            frame_cyc_cnt <= '0;
                        end
                    end else begin
                        write_idx <= write_idx + 8'd1;
                        mem_writedata <= collect_buf[write_sel][write_idx[5:0] + 6'd1];
                    end
                end
            end
        end
    end
endmodule
