// OV5640 DVP RAW8 capture -> LPDDR2 framebuffer (triple buffered)
// - cam_pclk domain: RAW8 (1 byte/pixel) bilinear demosaic (Bayer
//   phase selectable, default 1 as calibrated on ZYBO Z7-20) +
//   black level / WB / gamma / CCM 3x3 / saturation pipeline,
//   pack 4 RGB565 pixels into 64-bit words, push into async FIFO.
//   Three rotating line buffers (1280x8 each) avoid same-buffer
//   read-during-write ambiguity on MAX 10 M9K (ZYBO used two).
//   Short lines are NOT padded: a short/long line makes the frame
//   word/pixel count inexact and the SW quality gate drops it.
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
//  27: WB_GAINS  [7:0]=R [15:8]=G [23:16]=B (128 = 1.0x)
//  28: CCM0  29: CCM1  30: CCM2 (3x signed 8-bit per reg, scale 1/32)
//  31: COLOR_CTRL [7:0]=saturation (128=1.0x) [15:8]=black_level
//      [17:16]=bayer_phase [18]=gamma_en
//      Color regs are quasi-static: set before enabling capture;
//      they are 2-flop synchronized into the pclk domain.
//  32: PCLK_PER_FRAME  33: PIXELS_LAST_FRAME (demosaic output count)
//  34: BYTES_LAST_FRAME (DVP bytes)  35: LINES_LAST_FRAME
//  36: BW_WR_BEATS 37: BW_WR_WAIT 38: BW_WR_BURSTS 39: BW_BURST_FULL
//  40: BW_BURST_SHORT 41: BW_SYS_CYCLES 42: BW_WR_BUSY 43: BW_WR_GAP
//      (bandwidth counters, free-running, wrap at 32 bits)
module cam_capture (
    input  logic        clk,
    input  logic        reset_n,
    // Avalon-MM slave (control)
    input  logic [5:0]  ctrl_address,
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
    // RAW8 color pipeline configuration (defaults: ZYBO final values)
    logic [23:0] color_wb;      // {B,G,R}
    logic [71:0] color_ccm;     // 9x signed 8-bit, m00 in [7:0]
    logic [18:0] color_ctrl;    // gamma, phase, black, saturation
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
    logic [31:0] pix_frame_s1, pix_frame_sys;
    logic [31:0] bytes_frame_s1, bytes_frame_sys;
    logic [31:0] frame_cyc_cnt;
    // bandwidth measurement counters (sys domain)
    logic [31:0] bw_wr_beats, bw_wr_wait, bw_wr_bursts;
    logic [31:0] bw_burst_full, bw_burst_short;
    logic [31:0] bw_sys_cycles, bw_wr_busy, bw_wr_gap;

    assign ctrl_waitrequest = 1'b0;
    always_comb begin
        case (ctrl_address)
            6'd0:    ctrl_readdata = {27'd0, ctrl_triple_mode, ctrl_href_sync,
                                      ctrl_sample_negedge,
                                      ctrl_vsync_blank_high, ctrl_enable};
            6'd1:    ctrl_readdata = buf0_base;
            6'd2:    ctrl_readdata = buf1_base;
            6'd3:    ctrl_readdata = {19'd0, fifo_level_sys,
                                      cur_buf_sel, overflow_sys};
            6'd4:    ctrl_readdata = frame_cnt_sys;
            6'd5:    ctrl_readdata = {16'd0, lines_low_sys};
            6'd6:    ctrl_readdata = stall_last;
            6'd7:    ctrl_readdata = {16'd0, bytes_line_sys};
            6'd8:    ctrl_readdata = {16'd0, pix_line_sys};
            6'd9:    ctrl_readdata = {overflow_cnt_sys, words_line_sys};
            6'd10:   ctrl_readdata = frame_sys_cycles;
            6'd11:   ctrl_readdata = completed_base;
            6'd12:   ctrl_readdata = {{(31-FIFO_AW){1'b0}}, fifo_max_level};
            6'd13:   ctrl_readdata = frame_bytes_written;
            6'd14:   ctrl_readdata = pop_cnt_last;
            6'd15:   ctrl_readdata = push_cnt_sys;
            6'd16:   ctrl_readdata = buf2_base;
            6'd17:   ctrl_readdata = wr_shadow_base;
            6'd18:   ctrl_readdata = wr_active_base;
            6'd19:   ctrl_readdata = {31'd0, cam_irq_pending};
            6'd20:   ctrl_readdata = {31'd0, cam_irq_enable};
            6'd21:   ctrl_readdata = cam_conflict_cnt;
            6'd22:   ctrl_readdata = {19'd0, rd_sync_valid, rd_sync_idx,
                                      shadow_updated, ctrl_triple_mode,
                                      wr_in_progress, wr_pending,
                                      completed_idx, idx_of(wr_shadow_base),
                                      idx_of(wr_active_base)};
            6'd23:   ctrl_readdata = capture_irq_cnt;
            6'd24:   ctrl_readdata = shadow_apply_cnt;
            6'd25:   ctrl_readdata = shadow_late_cnt;
            6'd26:   ctrl_readdata = reuse_fallback_cnt;
            6'd27:   ctrl_readdata = {8'd0, color_wb};
            6'd28:   ctrl_readdata = {8'd0, color_ccm[23:0]};
            6'd29:   ctrl_readdata = {8'd0, color_ccm[47:24]};
            6'd30:   ctrl_readdata = {8'd0, color_ccm[71:48]};
            6'd31:   ctrl_readdata = {13'd0, color_ctrl};
            6'd32:   ctrl_readdata = pclk_per_frame_sys;
            6'd33:   ctrl_readdata = pix_frame_sys;
            6'd34:   ctrl_readdata = bytes_frame_sys;
            6'd35:   ctrl_readdata = {16'd0, lines_high_sys};
            6'd36:   ctrl_readdata = bw_wr_beats;
            6'd37:   ctrl_readdata = bw_wr_wait;
            6'd38:   ctrl_readdata = bw_wr_bursts;
            6'd39:   ctrl_readdata = bw_burst_full;
            6'd40:   ctrl_readdata = bw_burst_short;
            6'd41:   ctrl_readdata = bw_sys_cycles;
            6'd42:   ctrl_readdata = bw_wr_busy;
            6'd43:   ctrl_readdata = bw_wr_gap;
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
            color_wb              <= {8'd124, 8'd128, 8'd116};
            color_ccm             <= {8'sd79, -8'sd31, -8'sd14,
                                      8'sd15, 8'sd31, -8'sd16,
                                      -8'sd16, -8'sd9, 8'sd62};
            color_ctrl            <= {1'b1, 2'd1, 8'd16, 8'd144};
        end else if (ctrl_write) begin
            case (ctrl_address)
                6'd0: begin
                    ctrl_enable           <= ctrl_writedata[0];
                    ctrl_vsync_blank_high <= ctrl_writedata[1];
                    ctrl_sample_negedge   <= ctrl_writedata[2];
                    ctrl_href_sync        <= ctrl_writedata[3];
                    ctrl_triple_mode      <= ctrl_writedata[4];
                end
                6'd1:  buf0_base         <= ctrl_writedata;
                6'd2:  buf1_base         <= ctrl_writedata;
                6'd13: frame_bytes_limit <= ctrl_writedata;
                6'd16: buf2_base         <= ctrl_writedata;
                6'd27: color_wb          <= ctrl_writedata[23:0];
                6'd28: color_ccm[23:0]   <= ctrl_writedata[23:0];
                6'd29: color_ccm[47:24]  <= ctrl_writedata[23:0];
                6'd30: color_ccm[71:48]  <= ctrl_writedata[23:0];
                6'd31: color_ctrl        <= ctrl_writedata[18:0];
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
    // color config sync to pclk (quasi-static, set before enable)
    logic [23:0] wb_s1, wb_p;
    logic [71:0] ccm_s1, ccm_p;
    logic [18:0] cctrl_s1, cctrl_p;
    always_ff @(posedge cam_pclk) begin
        wb_s1 <= color_wb;    wb_p <= wb_s1;
        ccm_s1 <= color_ccm;  ccm_p <= ccm_s1;
        cctrl_s1 <= color_ctrl; cctrl_p <= cctrl_s1;
    end
    wire [7:0] wb_r_p = wb_p[7:0];
    wire [7:0] wb_g_p = wb_p[15:8];
    wire [7:0] wb_b_p = wb_p[23:16];
    wire [7:0] sat_p = cctrl_p[7:0];
    wire [7:0] black_p = cctrl_p[15:8];
    wire [1:0] phase_p = cctrl_p[17:16];
    wire gamma_p = cctrl_p[18];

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

    logic [1:0]  pix_phase;           // pixel position in 64-bit word
    // RAW8 input coordinates + demosaic state
    logic [10:0] in_x;
    logic [9:0]  in_y;
    logic [1:0]  lb_sel;              // in_y mod 3, line buffer rotation
    // Depth 2048 (11-bit address) for clean M9K inference; only
    // columns 0..1279 are written.  Each buffer has exactly one
    // read port (registered output lb*_rd) and one write port,
    // never both in the same cycle for the buffer being read:
    // the buffer written this line is not selected as row_m1/m2.
    logic [7:0]  lb0 [2048];
    logic [7:0]  lb1 [2048];
    logic [7:0]  lb2 [2048];
    logic [7:0]  lb0_rd, lb1_rd, lb2_rd;
    // lb*_rd hold column (in_x-1) of rows y / y-1 / y-2 in rotation;
    // select the two previous rows for the window shift.
    wire [7:0] row_m1 = (lb_sel == 2'd0) ? lb2_rd :
                        (lb_sel == 2'd1) ? lb0_rd : lb1_rd;
    wire [7:0] row_m2 = (lb_sel == 2'd0) ? lb1_rd :
                        (lb_sel == 2'd1) ? lb2_rd : lb0_rd;
    always_ff @(posedge cam_pclk) begin
        if (line_active && in_x < 11'd1280 && lb_sel == 2'd0)
            lb0[in_x] <= data_q;
        lb0_rd <= lb0[in_x];
    end
    always_ff @(posedge cam_pclk) begin
        if (line_active && in_x < 11'd1280 && lb_sel == 2'd1)
            lb1[in_x] <= data_q;
        lb1_rd <= lb1[in_x];
    end
    always_ff @(posedge cam_pclk) begin
        if (line_active && in_x < 11'd1280 && lb_sel == 2'd2)
            lb2[in_x] <= data_q;
        lb2_rd <= lb2[in_x];
    end
    logic [7:0]  w00,w01,w02, w10,w11,w12, w20,w21,w22;
    logic        pipe_valid, pipe2_valid, pipe3_valid;
    logic        pipe3b_valid, pipe4_valid, pipe5_valid;
    logic [10:0] pipe_x;
    logic [9:0]  pipe_y;
    logic [7:0]  pipe_d;
    logic [7:0]  pipe2_r, pipe2_g, pipe2_b;
    logic [7:0]  pipe3_r, pipe3_g, pipe3_b;
    logic signed [15:0] ccm_prod [9];
    logic [7:0]  pipe4_r, pipe4_g, pipe4_b;
    logic signed [11:0] pipe5_y, pipe5_dr, pipe5_dg, pipe5_db;
    logic [10:0] out_pix_line;
    logic [31:0] out_pix_frame, out_pix_frame_last;
    logic [31:0] in_bytes_frame, in_bytes_frame_last;
    logic [3:0]  drain_cnt;           // pipeline drain after HREF fall

    function automatic logic [7:0] apply_wb(input logic [7:0] v,
                                            input logic [7:0] gain);
        logic [15:0] t;
        logic signed [9:0] sv;
        sv = $signed({2'b00, v}) - $signed({2'b00, black_p});
        if (sv < 0) sv = 0;
        t = (sv[7:0] * gain) >> 7;
        if (t > 255) t = 255;
        if (gamma_p) begin
            if (t < 128) t = t + (t >> 2);
            else t = t + 32 - ((t - 128) >> 3);
            if (t > 255) t = 255;
        end
        return t[7:0];
    endfunction
    function automatic logic [7:0] clamp255(input logic signed [17:0] v);
        if (v < 0) return 0;
        if (v > 255) return 255;
        return v[7:0];
    endfunction
    // combinational demosaic from window (center w11 at (x-1,y-1));
    // identical parity mapping to the ZYBO implementation
    logic [7:0] dm_r, dm_g, dm_b;
    always_comb begin
        logic [9:0] cross_avg, diag_avg, h_avg, v_avg;
        cross_avg = (w01 + w10 + w12 + w21) >> 2;
        diag_avg  = (w00 + w02 + w20 + w22) >> 2;
        h_avg = (w10 + w12) >> 1;
        v_avg = (w01 + w21) >> 1;
        case ({(pipe_y[0] ^ 1'b1) ^ phase_p[1],
               (pipe_x[0] ^ 1'b1) ^ phase_p[0]})
            2'b00: begin dm_b=w11; dm_g=cross_avg[7:0]; dm_r=diag_avg[7:0]; end
            2'b11: begin dm_r=w11; dm_g=cross_avg[7:0]; dm_b=diag_avg[7:0]; end
            2'b01: begin dm_g=w11; dm_b=h_avg[7:0]; dm_r=v_avg[7:0]; end
            default: begin dm_g=w11; dm_r=h_avg[7:0]; dm_b=v_avg[7:0]; end
        endcase
    end
    logic [63:0] word_buf;
    logic [15:0] bytes_line_cnt, pix_line_cnt;
    logic [15:0] lines_low_cnt, lines_high_cnt;
    logic [15:0] lines_low_last, lines_high_last;
    logic [15:0] bytes_line_last, pix_line_last;
    logic [31:0] pclk_cnt, pclk_per_frame_p;
    logic        frame_had_lines;
    logic        pending_flush, pending_marker;
    logic [9:0]  words_line_cnt;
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
            pix_phase <= '0;
            word_buf <= '0; flush_word <= '0;
            bytes_line_cnt <= '0; pix_line_cnt <= '0;
            lines_low_cnt <= '0; lines_high_cnt <= '0;
            lines_low_last <= '0; lines_high_last <= '0;
            bytes_line_last <= '0; pix_line_last <= '0;
            pclk_cnt <= '0; pclk_per_frame_p <= '0;
            frame_had_lines <= 1'b0;
            pending_flush <= 1'b0; pending_marker <= 1'b0;
            words_line_cnt <= '0;
            push_cnt <= '0; push_cnt_last <= '0;
            words_line_last <= '0;
            href_gap_cnt <= '0; lines_frame_cnt <= '0; lines_frame_last <= '0;
            fifo_push <= 1'b0; fifo_push_data <= '0;
            in_x <= '0; in_y <= '0; lb_sel <= '0;
            w00<='0; w01<='0; w02<='0; w10<='0; w11<='0; w12<='0;
            w20<='0; w21<='0; w22<='0;
            pipe_valid<=1'b0; pipe2_valid<=1'b0; pipe3_valid<=1'b0;
            pipe3b_valid<=1'b0; pipe4_valid<=1'b0; pipe5_valid<=1'b0;
            pipe_x<='0; pipe_y<='0; pipe_d<='0;
            out_pix_line<='0; out_pix_frame<='0; out_pix_frame_last<='0;
            in_bytes_frame<='0; in_bytes_frame_last<='0;
            drain_cnt<='0;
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
            end
            if (!href_q && href_prev) begin
                // line end: pipeline drains in ~7 cycles, finalize then
                drain_cnt <= 4'd12;
                bytes_line_last <= bytes_line_cnt;
                lines_frame_cnt <= lines_frame_cnt + 16'd1;
                in_y <= in_y + 10'd1;
                lb_sel <= (lb_sel == 2'd2) ? 2'd0 : lb_sel + 2'd1;
                if (vsync_q) lines_high_cnt <= lines_high_cnt + 16'd1;
                else         lines_low_cnt  <= lines_low_cnt + 16'd1;
            end
            if (href_q && !href_prev) begin
                bytes_line_cnt <= line_active ? 16'd1 : 16'd0;
            end

            // ---- pending flush / marker (blanking time) ----
            if (pending_flush) begin
                fifo_push      <= enable_p;
                fifo_push_data <= {1'b0, flush_word};
                pending_flush  <= 1'b0;
            end else if (pending_marker) begin
                fifo_push      <= enable_p;
                fifo_push_data <= {1'b1, 1'b1, 63'd0};
                pending_marker <= 1'b0;
            end

            // ---- frame end ----
            if (frame_end_pulse) begin
                if (frame_had_lines) begin
                    if (pix_phase != 2'd0) begin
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
                out_pix_frame_last <= out_pix_frame;
                out_pix_frame <= '0;
                in_bytes_frame_last <= in_bytes_frame;
                in_bytes_frame <= '0;
                pix_phase  <= '0;
                word_buf   <= '0;
                in_x <= '0; in_y <= '0; lb_sel <= '0;
            end

            // ---- RAW8 input + line buffers + window ----
            pipe_valid <= 1'b0;
            if (line_active) begin
                frame_had_lines <= 1'b1;
                bytes_line_cnt  <= (href_q && !href_prev) ? 16'd1
                                   : bytes_line_cnt + 16'd1;
                in_bytes_frame <= in_bytes_frame + 32'd1;
                // line buffer read/write: see lb*_rd blocks above
                w02 <= w01; w01 <= w00; w00 <= row_m2;
                w12 <= w11; w11 <= w10; w10 <= row_m1;
                w22 <= w21; w21 <= w20; w20 <= data_q;
                pipe_valid <= 1'b1;
                pipe_x <= in_x;
                pipe_y <= in_y;
                pipe_d <= data_q;
                if (in_x != 11'h7FF) in_x <= in_x + 11'd1;
            end

            // ---- pipeline stage 1: demosaic averages ----
            pipe2_valid <= pipe_valid;
            if (pipe_valid) begin
                if (pipe_x < 2 || pipe_y < 2) begin
                    pipe2_r <= pipe_d; pipe2_g <= pipe_d; pipe2_b <= pipe_d;
                end else begin
                    pipe2_r <= dm_r; pipe2_g <= dm_g; pipe2_b <= dm_b;
                end
            end
            // ---- stage 2: black/WB/gamma ----
            pipe3_valid <= pipe2_valid;
            if (pipe2_valid) begin
                pipe3_r <= apply_wb(pipe2_r, wb_r_p);
                pipe3_g <= apply_wb(pipe2_g, wb_g_p);
                pipe3_b <= apply_wb(pipe2_b, wb_b_p);
            end
            // ---- stage 3: CCM products ----
            pipe3b_valid <= pipe3_valid;
            if (pipe3_valid) begin
                ccm_prod[0] <= $signed(ccm_p[7:0])   * $signed({1'b0,pipe3_r});
                ccm_prod[1] <= $signed(ccm_p[15:8])  * $signed({1'b0,pipe3_g});
                ccm_prod[2] <= $signed(ccm_p[23:16]) * $signed({1'b0,pipe3_b});
                ccm_prod[3] <= $signed(ccm_p[31:24]) * $signed({1'b0,pipe3_r});
                ccm_prod[4] <= $signed(ccm_p[39:32]) * $signed({1'b0,pipe3_g});
                ccm_prod[5] <= $signed(ccm_p[47:40]) * $signed({1'b0,pipe3_b});
                ccm_prod[6] <= $signed(ccm_p[55:48]) * $signed({1'b0,pipe3_r});
                ccm_prod[7] <= $signed(ccm_p[63:56]) * $signed({1'b0,pipe3_g});
                ccm_prod[8] <= $signed(ccm_p[71:64]) * $signed({1'b0,pipe3_b});
            end
            // ---- stage 3b: CCM sum/clamp ----
            pipe4_valid <= pipe3b_valid;
            if (pipe3b_valid) begin
                pipe4_r <= clamp255((ccm_prod[0]+ccm_prod[1]+ccm_prod[2]) >>> 5);
                pipe4_g <= clamp255((ccm_prod[3]+ccm_prod[4]+ccm_prod[5]) >>> 5);
                pipe4_b <= clamp255((ccm_prod[6]+ccm_prod[7]+ccm_prod[8]) >>> 5);
            end
            // ---- stage 4: luma/diffs for saturation ----
            pipe5_valid <= pipe4_valid;
            if (pipe4_valid) begin
                logic signed [11:0] yv;
                yv = ($signed({1'b0,pipe4_r}) +
                      ($signed({1'b0,pipe4_g}) <<< 1) +
                      $signed({1'b0,pipe4_b})) >>> 2;
                pipe5_y  <= yv;
                pipe5_dr <= $signed({1'b0,pipe4_r}) - yv;
                pipe5_dg <= $signed({1'b0,pipe4_g}) - yv;
                pipe5_db <= $signed({1'b0,pipe4_b}) - yv;
            end
            // ---- stage 5: saturation -> pack 4 pixels/word ----
            if (pipe5_valid) begin
                logic signed [17:0] sr, sg, sb;
                logic [7:0] r8, g8, b8;
                logic [15:0] pix565;
                sr = pipe5_y + (($signed({1'b0,sat_p}) * pipe5_dr) >>> 7);
                sg = pipe5_y + (($signed({1'b0,sat_p}) * pipe5_dg) >>> 7);
                sb = pipe5_y + (($signed({1'b0,sat_p}) * pipe5_db) >>> 7);
                r8 = clamp255(sr); g8 = clamp255(sg); b8 = clamp255(sb);
                pix565 = {r8[7:3], g8[7:2], b8[7:3]};
                out_pix_frame <= out_pix_frame + 32'd1;
                out_pix_line <= out_pix_line + 11'd1;
                pix_line_cnt <= pix_line_cnt + 16'd1;
                word_buf[pix_phase*16 +: 16] <= pix565;
                if (pix_phase == 2'd3) begin
                    pix_phase <= '0;
                    if (words_line_cnt < 10'd512) begin
                        words_line_cnt <= words_line_cnt + 10'd1;
                        fifo_push <= enable_p;
                        fifo_push_data <= {1'b0, pix565, word_buf[47:0]};
                    end
                end else begin
                    pix_phase <= pix_phase + 2'd1;
                end
            end

            // ---- line finalize after pipeline drain ----
            if (drain_cnt != 4'd0) begin
                drain_cnt <= drain_cnt - 4'd1;
                if (drain_cnt == 4'd1) begin
                    words_line_last <= {6'd0, words_line_cnt} +
                        ((pix_phase != 2'd0) ? 16'd1 : 16'd0);
                    pix_line_last <= {5'd0, out_pix_line};
                    if (pix_phase != 2'd0) begin
                        flush_word <= word_buf;
                        pending_flush <= 1'b1;
                    end
                    pix_phase <= '0;
                    word_buf <= '0;
                    words_line_cnt <= '0;
                    out_pix_line <= '0;
                    pix_line_cnt <= '0;
                    in_x <= '0;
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
            pix_frame_s1 <= '0; pix_frame_sys <= '0;
            bytes_frame_s1 <= '0; bytes_frame_sys <= '0;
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
            pix_frame_s1 <= out_pix_frame_last; pix_frame_sys <= pix_frame_s1;
            bytes_frame_s1 <= in_bytes_frame_last;
            bytes_frame_sys <= bytes_frame_s1;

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

    // Bandwidth counters: accepted beats, waitrequest stall cycles,
    // burst starts by length class, writer busy/gap cycles.
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            bw_wr_beats <= '0; bw_wr_wait <= '0; bw_wr_bursts <= '0;
            bw_burst_full <= '0; bw_burst_short <= '0;
            bw_sys_cycles <= '0; bw_wr_busy <= '0; bw_wr_gap <= '0;
        end else begin
            bw_sys_cycles <= bw_sys_cycles + 32'd1;
            if (mem_write && !mem_waitrequest)
                bw_wr_beats <= bw_wr_beats + 32'd1;
            if (mem_write && mem_waitrequest)
                bw_wr_wait <= bw_wr_wait + 32'd1;
            if (writing)
                bw_wr_busy <= bw_wr_busy + 32'd1;
            if (!writing && (buf_ready[0] || buf_ready[1]))
                bw_wr_gap <= bw_wr_gap + 32'd1;
            if (!writing && ctrl_enable && buf_ready[write_sel] &&
                frame_offset < frame_bytes_limit) begin
                bw_wr_bursts <= bw_wr_bursts + 32'd1;
                if (buf_len[write_sel] == 8'd64)
                    bw_burst_full <= bw_burst_full + 32'd1;
                else
                    bw_burst_short <= bw_burst_short + 32'd1;
            end
        end
    end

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
                    6'd17: begin  // WR_SHADOW_BASE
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
                    6'd19: if (ctrl_writedata[0]) cam_irq_pending <= 1'b0;
                    6'd20: cam_irq_enable <= ctrl_writedata[0];
                    6'd21: cam_conflict_cnt <= '0;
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
