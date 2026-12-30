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
    logic [7:0]  beats_inflight;   // beats requested but not yet received
    logic [7:0]  discard_remaining;
    logic        req_active;       // mem_read asserted, awaiting acceptance

    wire [31:0] frame_bytes_w;
    logic [31:0] frame_bytes;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            frame_bytes <= 32'd2560 * V_ACTIVE;
        else
            frame_bytes <= stride_bytes * V_ACTIVE;
    end
    assign frame_bytes_w = frame_bytes;
    wire fifo_wr = mem_readdatavalid && (discard_remaining == 0) && !frame_start;
    wire [10:0] fifo_occupancy = {1'b0, fifo_level} + {3'b0, beats_inflight};
    wire can_issue = ctrl_enable && !frame_start && fetch_remaining != 0 &&
                     fifo_occupancy < (FIFO_DEPTH - BURST_BEATS - 4) &&
                     beats_inflight <= (BURST_BEATS * 3);

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            fetch_addr        <= '0;
            fetch_remaining   <= '0;
            beats_inflight    <= '0;
            discard_remaining <= '0;
            req_active        <= 1'b0;
            mem_read          <= 1'b0;
            mem_address       <= '0;
            mem_burstcount    <= '0;
            mem_byteenable    <= 8'hFF;
        end else if (frame_start) begin
            // Discard beats still in flight from previous frame
            discard_remaining <= beats_inflight -
                                 (mem_readdatavalid ? 8'd1 : 8'd0) +
                                 ((req_active && !mem_waitrequest) ?
                                  BURST_BEATS[7:0] : 8'd0);
            beats_inflight  <= '0;
            fetch_addr      <= ctrl_hw_base ? hw_fb_base : fb_base;
            fetch_remaining <= ctrl_enable ? frame_bytes_w : 32'd0;
            req_active      <= 1'b0;
            mem_read        <= 1'b0;
        end else begin
            if (mem_readdatavalid && discard_remaining != 0)
                discard_remaining <= discard_remaining - 8'd1;

            // Beat accounting
            case ({req_active && !mem_waitrequest,
                   mem_readdatavalid && discard_remaining == 0})
                2'b10: beats_inflight <= beats_inflight + BURST_BEATS[7:0];
                2'b01: beats_inflight <= beats_inflight - 8'd1;
                2'b11: beats_inflight <= beats_inflight + BURST_BEATS[7:0] - 8'd1;
                default: beats_inflight <= beats_inflight;
            endcase

            // Request issue / acceptance
            if (req_active) begin
                if (!mem_waitrequest) begin
                    fetch_addr      <= fetch_addr + (BURST_BEATS * 8);
                    fetch_remaining <= fetch_remaining - (BURST_BEATS * 8);
                    if (can_issue && fetch_remaining > (BURST_BEATS * 8)) begin
                        mem_address    <= fetch_addr + (BURST_BEATS * 8);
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
            if ({24'd0, beats_inflight} > bw_inflight_max)
                bw_inflight_max <= {24'd0, beats_inflight};
        end
    end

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
                        vid_data <= cur_rgb;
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
                        vid_data      <= 24'hFF00FF; // magenta = underflow
                        underflow_cnt <= underflow_cnt + 32'd1;
                    end
                end else begin
                    vid_data <= '0;
                end
            end
        end
    end
endmodule
