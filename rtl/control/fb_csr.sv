// fb_reader control/status registers (Avalon-MM slave).
// Owns the register map decode, the configuration registers and
// the read mux; frame-boundary state (active/shadow latch, IRQ
// pending, swap/repeat/conflict counters, draw declaration) stays
// in fb_reader next to the timing/fetch logic and is driven
// through the decoded write strobes below.
// Register map is unchanged from the original inline CSR:
//   0: CTRL [0]=enable [1]=use hw_fb_base input (legacy double buf)
//   1: RD_SHADOW  2: FRAME_CNT  3: UNDERFLOW  4: STRIDE (bytes)
//   5: ACTIVE_BASE  6: IRQ_STATUS  7: IRQ_ENABLE
//   8: CONFLICT_CNT  9: SWAP_CNT  10: REPEAT_CNT  11: WR_STATUS
//  12: DRAW_BEGIN  13: DRAW_DONE  14: VSYNC_IRQ_CNT 15: DRAW_IRQ_CNT
//  16: RD_STATUS  17: SHADOW_WRITE_CNT
//  18..25: bandwidth counters / FIFO level
//  26: OSD_CTRL  27: OSD_CAM_X10  28: OSD_EFF_X10
//  29: FETCH_STATE  30: FETCH_DIAG  31: DISCARD_STAT
module fb_csr (
    input  logic        clk,
    input  logic        reset_n,
    // Avalon-MM slave (control)
    input  logic [4:0]  ctrl_address,
    input  logic        ctrl_write,
    input  logic [31:0] ctrl_writedata,
    output logic [31:0] ctrl_readdata,
    output logic        ctrl_waitrequest,
    // Configuration registers (owned here)
    output logic        ctrl_enable,
    output logic        ctrl_hw_base,
    output logic [31:0] fb_base,          // read shadow base
    output logic [31:0] stride_bytes,
    output logic [1:0]  irq_enable,
    output logic        osd_enable,
    output logic [11:0] osd_cam_x10,
    output logic [11:0] osd_eff_x10,
    // Decoded write strobes for frame-boundary state in fb_reader
    output logic        irq_clear_write,     // reg 6
    output logic        conflict_clear,      // reg 8
    output logic        swap_clear,          // reg 9
    output logic        repeat_clear,        // reg 10
    output logic        draw_begin_write,    // reg 12
    output logic        draw_done_write,     // reg 13
    // Status inputs for the read mux
    input  logic [31:0] frame_cnt,
    input  logic [31:0] underflow_cnt,
    input  logic [31:0] active_base,
    input  logic [1:0]  irq_pending,
    input  logic [31:0] conflict_cnt,
    input  logic [31:0] swap_cnt,
    input  logic [31:0] repeat_cnt,
    input  logic [1:0]  draw_done_idx,
    input  logic [2:0]  wr_oh_s2,
    input  logic        wr_valid_s2,
    input  logic [1:0]  draw_idx,
    input  logic        draw_valid,
    input  logic [1:0]  eff_wr_idx,
    input  logic        eff_wr_valid,
    input  logic [31:0] vsync_irq_cnt,
    input  logic [31:0] draw_irq_cnt,
    input  logic        active_valid,
    input  logic [31:0] bw_rd_beats,
    input  logic [31:0] bw_rd_wait,
    input  logic [31:0] bw_rd_bursts,
    input  logic [31:0] bw_rd_req_cyc,
    input  logic [31:0] bw_pix_cycles,
    input  logic [31:0] bw_fifo_max,
    input  logic [31:0] bw_inflight_max,
    input  logic [9:0]  fifo_level,
    input  logic        cancel_pending,
    input  logic        req_active,
    input  logic [9:0]  discard_remaining,
    input  logic [9:0]  beats_inflight,
    input  logic [31:0] diag_watchdog_cnt,
    input  logic [31:0] diag_stray_cnt,
    input  logic [31:0] diag_drop_cnt,
    input  logic [9:0]  diag_max_discard,
    input  logic [31:0] diag_discard_frames
);
    logic [31:0] shadow_write_cnt;

    function automatic logic [1:0] idx_of(input logic [31:0] base);
        return base[22:21];
    endfunction

    assign irq_clear_write  = ctrl_write && (ctrl_address == 5'd6);
    assign conflict_clear   = ctrl_write && (ctrl_address == 5'd8);
    assign swap_clear       = ctrl_write && (ctrl_address == 5'd9);
    assign repeat_clear     = ctrl_write && (ctrl_address == 5'd10);
    assign draw_begin_write = ctrl_write && (ctrl_address == 5'd12);
    assign draw_done_write  = ctrl_write && (ctrl_address == 5'd13);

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

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            ctrl_enable      <= 1'b0;
            ctrl_hw_base     <= 1'b0;
            fb_base          <= 32'h1000_0000;
            stride_bytes     <= 32'd2560;
            irq_enable       <= 2'b00;
            shadow_write_cnt <= '0;
            osd_enable       <= 1'b1;
            osd_cam_x10      <= '0;
            osd_eff_x10      <= '0;
        end else if (ctrl_write) begin
            case (ctrl_address)
                5'd0: begin
                    ctrl_enable  <= ctrl_writedata[0];
                    ctrl_hw_base <= ctrl_writedata[1];
                end
                5'd1: begin
                    fb_base          <= ctrl_writedata;
                    shadow_write_cnt <= shadow_write_cnt + 32'd1;
                end
                5'd4:  stride_bytes <= ctrl_writedata;
                5'd7:  irq_enable   <= ctrl_writedata[1:0];
                5'd26: osd_enable   <= ctrl_writedata[0];
                5'd27: osd_cam_x10  <= ctrl_writedata[11:0];
                5'd28: osd_eff_x10  <= ctrl_writedata[11:0];
                default: ;
            endcase
        end
    end
endmodule
