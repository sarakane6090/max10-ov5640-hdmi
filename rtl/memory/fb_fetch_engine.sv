// Avalon-MM burst reader + synchronous FIFO RAM for the
// framebuffer: up to 2 outstanding 32-beat bursts, frame-boundary
// discard-beat accounting, cancel_pending hold, watchdog, and
// bandwidth counters.  Extracted verbatim from fb_reader.sv
// (2026-12-31 DMA split); the discard accounting that fixed the
// boot-dependent permanent-magenta trap is unchanged.
module fb_fetch_engine #(
    parameter int BURST_BEATS = 32,
    parameter int FIFO_DEPTH  = 512,
    parameter int FIFO_AW     = 9,
    parameter int V_ACTIVE    = 720
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        ctrl_enable,
    input  logic        frame_start,
    input  logic [31:0] frame_base,
    input  logic [31:0] stride_bytes,
    // Avalon-MM master (framebuffer read)
    output logic [31:0] mem_address,
    output logic [6:0]  mem_burstcount,
    output logic        mem_read,
    input  logic [63:0] mem_readdata,
    input  logic        mem_readdatavalid,
    input  logic        mem_waitrequest,
    output logic [7:0]  mem_byteenable,
    // FIFO pop side (pixel output in fb_reader)
    input  logic        fifo_rd,
    output logic [63:0] fifo_rd_data,
    output logic        fifo_empty,
    output logic [9:0]  fifo_level,
    // fetch state read back through fb_csr
    output logic [9:0]  beats_inflight,
    output logic [9:0]  discard_remaining,
    output logic        req_active,
    output logic        cancel_pending,
    output logic [31:0] diag_stray_cnt,
    output logic [31:0] diag_drop_cnt,
    output logic [31:0] diag_discard_frames,
    output logic [31:0] diag_watchdog_cnt,
    output logic [9:0]  diag_max_discard,
    output logic [31:0] bw_rd_beats,
    output logic [31:0] bw_rd_wait,
    output logic [31:0] bw_rd_bursts,
    output logic [31:0] bw_rd_req_cyc,
    output logic [31:0] bw_pix_cycles,
    output logic [31:0] bw_fifo_max,
    output logic [31:0] bw_inflight_max
);
    // ---------------- FIFO RAM (64-bit x 512, synchronous read) ----------------
    logic [63:0] fifo_mem [FIFO_DEPTH];
    logic [FIFO_AW-1:0] fifo_wr_ptr, fifo_rd_ptr;
    assign fifo_empty = (fifo_level == 0);
    wire fifo_full  = (fifo_level == FIFO_DEPTH);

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
            fetch_addr      <= frame_base;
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


endmodule
