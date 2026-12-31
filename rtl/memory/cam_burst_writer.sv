// Avalon-MM ping-pong burst writer: collects async-FIFO words into
// one 64-word buffer while bursting the other to LPDDR2, publishes
// completed_base at the frame marker, and owns the stateful v2
// write-shadow / IRQ / conflict management registers (driven by
// cam_csr's decoded write strobes; register map unchanged).
// Extracted verbatim from cam_capture.sv (2026-12-31 DMA split).
module cam_burst_writer (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        ctrl_enable,
    input  logic        ctrl_triple_mode,
    input  logic [31:0] buf0_base,
    input  logic [31:0] buf1_base,
    input  logic [31:0] frame_bytes_limit,
    // decoded CSR write strobes (cam_csr.sv)
    input  logic        csr_wr_shadow_write,
    input  logic        csr_irq_clear_write,
    input  logic        csr_irq_enable_write,
    input  logic        csr_conflict_clear,
    input  logic [31:0] ctrl_writedata,
    // displayed-surface report, synchronized by cam_capture
    input  logic        rd_sync_valid,
    input  logic [1:0]  rd_sync_idx,
    // async FIFO pop side
    input  logic        fifo_empty_s,
    input  logic [64:0] fifo_rd_data,
    input  logic        fifo_rd_valid,
    output logic        fifo_rd_en,
    // Avalon-MM master (framebuffer write)
    output logic [31:0] mem_address,
    output logic [7:0]  mem_burstcount,
    output logic        mem_write,
    output logic [63:0] mem_writedata,
    input  logic        mem_waitrequest,
    output logic [7:0]  mem_byteenable,
    // status / management state read back through cam_csr
    output logic [31:0] completed_base,
    output logic [2:0]  wr_active_onehot,
    output logic        wr_valid_out,
    output logic [31:0] wr_shadow_base,
    output logic [31:0] wr_active_base,
    output logic        wr_pending,
    output logic        wr_in_progress,
    output logic        shadow_updated,
    output logic [1:0]  completed_idx,
    output logic        cam_irq_pending,
    output logic        cam_irq_enable,
    output logic [31:0] cam_conflict_cnt,
    output logic [31:0] capture_irq_cnt,
    output logic [31:0] shadow_apply_cnt,
    output logic [31:0] shadow_late_cnt,
    output logic [31:0] reuse_fallback_cnt,
    output logic [31:0] frame_cnt_sys,
    output logic [31:0] frame_sys_cycles,
    output logic [31:0] stall_last,
    output logic [31:0] frame_bytes_written,
    output logic [31:0] pop_cnt_last,
    output logic        cur_buf_sel,
    output logic [31:0] bw_wr_beats,
    output logic [31:0] bw_wr_wait,
    output logic [31:0] bw_wr_bursts,
    output logic [31:0] bw_burst_full,
    output logic [31:0] bw_burst_short,
    output logic [31:0] bw_sys_cycles,
    output logic [31:0] bw_wr_busy,
    output logic [31:0] bw_wr_gap
);
    function automatic logic [1:0] idx_of(input logic [31:0] base);
        return base[22:21];
    endfunction
    function automatic logic [2:0] onehot_of(input logic [1:0] idx);
        return (idx == 2'd0) ? 3'b001 :
               (idx == 2'd1) ? 3'b010 :
               (idx == 2'd2) ? 3'b100 : 3'b000;
    endfunction
    logic [31:0] frame_offset;
    logic [31:0] pop_cnt;
    logic [31:0] frame_cyc_cnt;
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
    logic [31:0] stall_cnt;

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
            // v2 management register writes (decoded by cam_csr).
            // A frame completion later in this block wins over a
            // coincident IRQ clear / shadow write.
            if (csr_wr_shadow_write) begin  // WR_SHADOW_BASE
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
            if (csr_irq_clear_write && ctrl_writedata[0])
                cam_irq_pending <= 1'b0;
            if (csr_irq_enable_write)
                cam_irq_enable <= ctrl_writedata[0];
            if (csr_conflict_clear)
                cam_conflict_cnt <= '0;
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
