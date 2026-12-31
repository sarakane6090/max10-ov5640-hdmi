// cam_capture control/status registers (Avalon-MM slave).
// Owns the register map decode, the configuration registers and
// the read mux; stateful management registers (write shadow,
// IRQ, conflict counter) stay in cam_capture next to the writer
// engine and are driven through the decoded write strobes below.
// Register map is unchanged from the original inline CSR:
//   0: CTRL   [0]=enable [1]=vsync_blank_high [2]=sample_on_negedge
//             [3]=href_gap_sync [4]=triple_mode
//   1: BUF0_BASE  2: BUF1_BASE  16: BUF2_BASE
//   3: STATUS [0]=overflow_sticky [1]=cur_buf_sel(legacy) [12:2]=fifo_level
//   4: FRAME_CNT  5: LINES_VSYNC_LOW  6: WRITE_BUSY_CYC_LAST
//   7: BYTES_LAST_LINE  8: PIXELS_LAST_LINE
//   9: [31:16]=overflow_cnt_last [15:0]=words_line
//  10: FRAME_SYS_CYCLES 11: COMPLETED_BASE 12: FIFO_MAX_LEVEL
//  13: write=FRAME_BYTES_LIMIT / read=FRAME_BYTES_WRITTEN
//  14: POP_CNT_LAST 15: PUSH_CNT_LAST
//  17: WR_SHADOW_BASE  18: WR_ACTIVE_BASE
//  19: IRQ_STATUS [0]=capture_done (write 1 to clear)
//  20: IRQ_ENABLE [0]=capture_done
//  21: CONFLICT_CNT (write clears)
//  22: WR_STATUS (see cam_capture header)
//  23: CAPTURE_IRQ_CNT 24: SHADOW_APPLY_CNT 25: SHADOW_LATE_CNT
//  26: REUSE_FALLBACK_CNT
//  27: WB_GAINS  28: CCM0  29: CCM1  30: CCM2  31: COLOR_CTRL
//  32: PCLK_PER_FRAME 33: PIXELS_LAST_FRAME 34: BYTES_LAST_FRAME
//  35: LINES_LAST_FRAME
//  36..43: bandwidth counters
module cam_csr (
    input  logic        clk,
    input  logic        reset_n,
    // Avalon-MM slave (control)
    input  logic [5:0]  ctrl_address,
    input  logic        ctrl_write,
    input  logic [31:0] ctrl_writedata,
    output logic [31:0] ctrl_readdata,
    output logic        ctrl_waitrequest,
    // Configuration registers (owned here)
    output logic        ctrl_enable,
    output logic        ctrl_vsync_blank_high,
    output logic        ctrl_sample_negedge,
    output logic        ctrl_href_sync,
    output logic        ctrl_triple_mode,
    output logic [31:0] buf0_base,
    output logic [31:0] buf1_base,
    output logic [31:0] buf2_base,
    output logic [31:0] frame_bytes_limit,
    output logic [23:0] color_wb,      // {B,G,R}
    output logic [71:0] color_ccm,     // 9x signed 8-bit, m00 in [7:0]
    output logic [18:0] color_ctrl,    // gamma, phase, black, saturation
    // Decoded write strobes for stateful registers in cam_capture
    output logic        wr_shadow_write,   // reg 17
    output logic        irq_clear_write,   // reg 19
    output logic        irq_enable_write,  // reg 20
    output logic        conflict_clear,    // reg 21
    // Status inputs for the read mux
    input  logic [10:0] fifo_level_sys,
    input  logic        cur_buf_sel,
    input  logic        overflow_sys,
    input  logic [31:0] frame_cnt_sys,
    input  logic [15:0] lines_low_sys,
    input  logic [31:0] stall_last,
    input  logic [15:0] bytes_line_sys,
    input  logic [15:0] pix_line_sys,
    input  logic [15:0] overflow_cnt_sys,
    input  logic [15:0] words_line_sys,
    input  logic [31:0] frame_sys_cycles,
    input  logic [31:0] completed_base,
    input  logic [10:0] fifo_max_level,
    input  logic [31:0] frame_bytes_written,
    input  logic [31:0] pop_cnt_last,
    input  logic [31:0] push_cnt_sys,
    input  logic [31:0] wr_shadow_base,
    input  logic [31:0] wr_active_base,
    input  logic        cam_irq_pending,
    input  logic        cam_irq_enable,
    input  logic [31:0] cam_conflict_cnt,
    input  logic        rd_sync_valid,
    input  logic [1:0]  rd_sync_idx,
    input  logic        shadow_updated,
    input  logic        wr_in_progress,
    input  logic        wr_pending,
    input  logic [1:0]  completed_idx,
    input  logic [31:0] capture_irq_cnt,
    input  logic [31:0] shadow_apply_cnt,
    input  logic [31:0] shadow_late_cnt,
    input  logic [31:0] reuse_fallback_cnt,
    input  logic [31:0] pclk_per_frame_sys,
    input  logic [31:0] pix_frame_sys,
    input  logic [31:0] bytes_frame_sys,
    input  logic [15:0] lines_high_sys,
    input  logic [31:0] bw_wr_beats,
    input  logic [31:0] bw_wr_wait,
    input  logic [31:0] bw_wr_bursts,
    input  logic [31:0] bw_burst_full,
    input  logic [31:0] bw_burst_short,
    input  logic [31:0] bw_sys_cycles,
    input  logic [31:0] bw_wr_busy,
    input  logic [31:0] bw_wr_gap
);
    function automatic logic [1:0] idx_of(input logic [31:0] base);
        return base[22:21];
    endfunction

    assign wr_shadow_write  = ctrl_write && (ctrl_address == 6'd17);
    assign irq_clear_write  = ctrl_write && (ctrl_address == 6'd19);
    assign irq_enable_write = ctrl_write && (ctrl_address == 6'd20);
    assign conflict_clear   = ctrl_write && (ctrl_address == 6'd21);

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
            6'd12:   ctrl_readdata = {21'd0, fifo_max_level};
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
endmodule
