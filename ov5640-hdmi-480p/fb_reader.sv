// Framebuffer reader + 480p video timing generator
// - Reads RGB565 pixels from LPDDR2 via Avalon-MM burst master (64-bit data)
// - Synchronous FIFO RAM (M9K) + 8-pixel shift register for unpacking;
//   reader runs in pixel clock domain, Platform Designer interconnect
//   inserts clock crossing to the UniPHY AFI clock domain
// - Outputs 24-bit RGB + DE/HSYNC/VSYNC for ADV7513 (Input ID 0, RGB 4:4:4)
// Control registers (Avalon slave, word addressed):
//   0: CTRL      [0]=enable [1]=use hw_fb_base input (double buffer)
//   1: FB_BASE   byte address of framebuffer (in CPU address map)
//   2: FRAME_CNT frame counter (read only)
//   3: UNDERFLOW underflow pixel counter (read only)
//   4: STRIDE    line stride in bytes (default 1280)
module fb_reader (
    input  logic        clk,
    input  logic        reset_n,
    // Avalon-MM slave (control)
    input  logic [3:0]  ctrl_address,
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
    // Video conduit out
    output logic [23:0] vid_data,
    output logic        vid_de,
    output logic        vid_hsync,
    output logic        vid_vsync
);
    // 640x480@60 timing (pixel clock 25.1736 MHz -> 59.94 Hz, CEA VIC1)
    localparam int H_ACTIVE = 640;
    localparam int H_FRONT  = 16;
    localparam int H_SYNC   = 96;
    localparam int H_BACK   = 48;
    localparam int H_TOTAL  = H_ACTIVE + H_FRONT + H_SYNC + H_BACK; // 800
    localparam int V_ACTIVE = 480;
    localparam int V_FRONT  = 10;
    localparam int V_SYNC   = 2;
    localparam int V_BACK   = 33;
    localparam int V_TOTAL  = V_ACTIVE + V_FRONT + V_SYNC + V_BACK; // 525

    localparam int BURST_BEATS = 16;              // 16 x 64-bit = 64 pixels
    localparam int FIFO_DEPTH  = 512;             // 64-bit words
    localparam int FIFO_AW     = 9;

    // ---------------- Control registers ----------------
    logic        ctrl_enable, ctrl_hw_base;
    logic [31:0] fb_base;
    logic [31:0] stride_bytes;
    logic [31:0] frame_cnt;
    logic [31:0] underflow_cnt;

    assign ctrl_waitrequest = 1'b0;
    always_comb begin
        case (ctrl_address)
            4'd0:    ctrl_readdata = {30'd0, ctrl_hw_base, ctrl_enable};
            4'd1:    ctrl_readdata = fb_base;
            4'd2:    ctrl_readdata = frame_cnt;
            4'd3:    ctrl_readdata = underflow_cnt;
            4'd4:    ctrl_readdata = stride_bytes;
            default: ctrl_readdata = 32'hDEAD_BEEF;
        endcase
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            ctrl_enable  <= 1'b0;
            ctrl_hw_base <= 1'b0;
            fb_base      <= 32'h1000_0000;
            stride_bytes <= 32'd1280;
        end else if (ctrl_write) begin
            case (ctrl_address)
                4'd0: begin
                    ctrl_enable  <= ctrl_writedata[0];
                    ctrl_hw_base <= ctrl_writedata[1];
                end
                4'd1: fb_base      <= ctrl_writedata;
                4'd4: stride_bytes <= ctrl_writedata;
                default: ;
            endcase
        end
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

    // ---------------- FIFO RAM (64-bit x 512, synchronous read) ----------------
    logic [63:0] fifo_mem [FIFO_DEPTH];
    logic [FIFO_AW-1:0] fifo_wr_ptr, fifo_rd_ptr;
    logic [FIFO_AW:0]   fifo_level;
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
            frame_bytes <= 32'd1280 * V_ACTIVE;
        else
            frame_bytes <= stride_bytes * V_ACTIVE;
    end
    assign frame_bytes_w = frame_bytes;
    wire fifo_wr = mem_readdatavalid && (discard_remaining == 0) && !frame_start;
    wire [10:0] fifo_occupancy = {1'b0, fifo_level} + {3'b0, beats_inflight};
    wire can_issue = ctrl_enable && !frame_start && fetch_remaining != 0 &&
                     fifo_occupancy < (FIFO_DEPTH - BURST_BEATS - 4) &&
                     beats_inflight == 0;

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
            vid_hsync     <= 1'b1;
            vid_vsync     <= 1'b1;
            frame_cnt     <= '0;
            underflow_cnt <= '0;
        end else begin
            // 480p60 syncs are active-low (CEA VIC1)
            vid_hsync <= !((h_cnt >= H_ACTIVE + H_FRONT) &&
                         (h_cnt <  H_ACTIVE + H_FRONT + H_SYNC));
            vid_vsync <= !((v_cnt >= V_ACTIVE + V_FRONT) &&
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
