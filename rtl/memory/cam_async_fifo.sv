// Async FIFO between the OV5640 PCLK domain and the system clock
// domain: 65-bit entries (frame-end marker flag + 64-bit word),
// gray-code pointers, overflow accounting in the push domain.
// Extracted verbatim from cam_capture.sv (2026-12-31 DMA split);
// CDC structure and timing are unchanged.
module cam_async_fifo #(
    parameter int FIFO_DEPTH = 1024,
    parameter int FIFO_AW    = 10
) (
    input  logic              reset_n,
    // push side (cam_pclk domain)
    input  logic              cam_pclk,
    input  logic              fifo_push,
    input  logic [64:0]       fifo_push_data,
    input  logic              frame_end_pulse,
    output logic              overflow_p,
    output logic [15:0]       overflow_cnt_last_p,
    // pop side (sys clk domain, synchronous read, data next cycle)
    input  logic              clk,
    input  logic              fifo_rd_en,
    output logic [64:0]       fifo_rd_data,
    output logic              fifo_rd_valid,
    output logic              fifo_empty_s,
    output logic [FIFO_AW:0]  fifo_level_sys
);
    // ---------------- Async FIFO 65-bit x 512 ----------------
    logic [64:0] fifo_mem [FIFO_DEPTH];
    logic [15:0] overflow_cnt_p;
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
    assign fifo_empty_s = (rd_gray == wr_gray_sync2);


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

endmodule
