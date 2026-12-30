// Saturating Avalon-MM burst master for LPDDR2 effective-bandwidth
// measurement (EK-10M50F484, MAX 10 + UniPHY LPDDR2).
//
// One engine either writes or reads continuously (back-to-back bursts,
// no bubble between write bursts; pipelined read bursts up to
// PENDING_MAX outstanding) over a power-of-two address span, wrapping
// at the span boundary.  Counters (gated by CTRL.run) follow the
// ov5640-hdmi-raw8-60exp bandwidth counters: accepted/valid beats,
// waitrequest stall cycles, request-asserted cycles, burst commands,
// and total cycles in the engine clock domain, so software can derive
// MB/s and wait% without trusting host-side timing.
//
// CTRL slave (32-bit, word addresses):
//   0 CTRL      rw  bit0 run, bit1 clear counters (write-1 pulse)
//   1 MODE      rw  0 = write, 1 = read
//   2 BURST     rw  beats per burst (4/8/16/32)
//   3 BASE      rw  byte offset of span within the LPDDR2 window
//   4 SPAN_MASK rw  span_bytes - 1 (span must be a power of two)
//   5 PENDING   rw  max outstanding read bursts (default 4)
//   6 STATUS    ro  bit0 busy (request active or read data outstanding)
//   7 DATA_W    ro  Avalon data width in bits
//   8/9   CYCLES  lo/hi   engine-clock cycles while run=1
//  10/11  BEATS   lo/hi   accepted write beats / valid read beats
//  12/13  WAIT    lo/hi   cycles with request && waitrequest
//  14/15  REQ     lo/hi   cycles with read|write asserted
//  16/17  BURSTS  lo/hi   accepted burst commands
//  18     CHECKSUM ro     XOR fold of read data (anti-optimisation)
module bench_engine #(
    parameter int DATA_W = 64
) (
    input  logic                  clk,
    input  logic                  reset_n,
    // CTRL slave
    input  logic [4:0]            ctrl_address,
    input  logic                  ctrl_write,
    input  logic [31:0]           ctrl_writedata,
    input  logic                  ctrl_read,
    output logic [31:0]           ctrl_readdata,
    output logic                  ctrl_waitrequest,
    // Avalon-MM master to LPDDR2 (byte addresses, burstOnBurstBoundariesOnly)
    output logic [31:0]           mem_address,
    output logic [7:0]            mem_burstcount,
    output logic                  mem_read,
    output logic                  mem_write,
    output logic [DATA_W-1:0]     mem_writedata,
    output logic [DATA_W/8-1:0]   mem_byteenable,
    input  logic [DATA_W-1:0]     mem_readdata,
    input  logic                  mem_readdatavalid,
    input  logic                  mem_waitrequest
);
    localparam int BYTES = DATA_W / 8;

    assign ctrl_waitrequest = 1'b0;
    assign mem_byteenable   = '1;

    logic        cfg_run;
    logic        cfg_mode_read;
    logic [7:0]  cfg_burst;
    logic [31:0] cfg_base;
    logic [31:0] cfg_span_mask;
    logic [7:0]  cfg_pending;

    logic [31:0] offset;          // next burst offset within span
    logic [7:0]  wr_remain;       // write beats left incl. presented one
    logic        wr_first;        // presented write beat starts a burst
    logic [15:0] rd_outstanding;  // read beats requested, not yet valid

    logic [63:0] cnt_cycles, cnt_beats, cnt_wait, cnt_req, cnt_bursts;
    logic [31:0] checksum;

    wire busy = mem_write | mem_read | (rd_outstanding != 16'd0)
              | (wr_remain != 8'd0);

    // ---- CTRL readback ----
    always_comb begin
        case (ctrl_address)
            5'd0:    ctrl_readdata = {31'd0, cfg_run};
            5'd1:    ctrl_readdata = {31'd0, cfg_mode_read};
            5'd2:    ctrl_readdata = {24'd0, cfg_burst};
            5'd3:    ctrl_readdata = cfg_base;
            5'd4:    ctrl_readdata = cfg_span_mask;
            5'd5:    ctrl_readdata = {24'd0, cfg_pending};
            5'd6:    ctrl_readdata = {31'd0, busy};
            5'd7:    ctrl_readdata = DATA_W[31:0];
            5'd8:    ctrl_readdata = cnt_cycles[31:0];
            5'd9:    ctrl_readdata = cnt_cycles[63:32];
            5'd10:   ctrl_readdata = cnt_beats[31:0];
            5'd11:   ctrl_readdata = cnt_beats[63:32];
            5'd12:   ctrl_readdata = cnt_wait[31:0];
            5'd13:   ctrl_readdata = cnt_wait[63:32];
            5'd14:   ctrl_readdata = cnt_req[31:0];
            5'd15:   ctrl_readdata = cnt_req[63:32];
            5'd16:   ctrl_readdata = cnt_bursts[31:0];
            5'd17:   ctrl_readdata = cnt_bursts[63:32];
            5'd18:   ctrl_readdata = checksum;
            default: ctrl_readdata = 32'd0;
        endcase
    end

    wire [31:0] burst_bytes = {24'd0, cfg_burst} * BYTES[31:0];
    wire [31:0] offset_next = (offset + burst_bytes) & cfg_span_mask;
    // Read issue allowed while outstanding bursts stay below PENDING.
    wire rd_can_issue = (rd_outstanding + {8'd0, cfg_burst})
                        <= ({8'd0, cfg_pending} * {8'd0, cfg_burst});

    function automatic [DATA_W-1:0] pattern(input [31:0] seed);
        pattern = {(DATA_W/32){32'hA5A5_0000 ^ seed}};
    endfunction

    function automatic [31:0] fold32(input [DATA_W-1:0] d);
        fold32 = 32'd0;
        for (int i = 0; i < DATA_W/32; i++)
            fold32 = fold32 ^ d[i*32 +: 32];
    endfunction

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            cfg_run <= 1'b0; cfg_mode_read <= 1'b0; cfg_burst <= 8'd16;
            cfg_base <= 32'd0; cfg_span_mask <= 32'h003F_FFFF;
            cfg_pending <= 8'd4;
            offset <= 32'd0; wr_remain <= 8'd0; wr_first <= 1'b0;
            rd_outstanding <= 16'd0;
            mem_address <= 32'd0; mem_burstcount <= 8'd0;
            mem_read <= 1'b0; mem_write <= 1'b0; mem_writedata <= '0;
            cnt_cycles <= '0; cnt_beats <= '0; cnt_wait <= '0;
            cnt_req <= '0; cnt_bursts <= '0; checksum <= 32'd0;
        end else begin
            // ---- CTRL writes ----
            if (ctrl_write) begin
                case (ctrl_address)
                    5'd0: begin
                        cfg_run <= ctrl_writedata[0];
                        if (ctrl_writedata[1]) begin
                            cnt_cycles <= '0; cnt_beats <= '0;
                            cnt_wait <= '0; cnt_req <= '0;
                            cnt_bursts <= '0; checksum <= 32'd0;
                            offset <= 32'd0;
                        end
                    end
                    5'd1: cfg_mode_read <= ctrl_writedata[0];
                    5'd2: cfg_burst <= ctrl_writedata[7:0];
                    5'd3: cfg_base <= ctrl_writedata;
                    5'd4: cfg_span_mask <= ctrl_writedata;
                    5'd5: cfg_pending <= ctrl_writedata[7:0];
                    default: ;
                endcase
            end

            // ---- counters (gated by run) ----
            if (cfg_run) begin
                cnt_cycles <= cnt_cycles + 64'd1;
                if (mem_read | mem_write) begin
                    cnt_req <= cnt_req + 64'd1;
                    if (mem_waitrequest)
                        cnt_wait <= cnt_wait + 64'd1;
                end
            end

            if (!cfg_mode_read) begin
                // ---------- write engine ----------
                mem_read <= 1'b0;
                if (mem_write && !mem_waitrequest) begin
                    if (cfg_run) begin
                        cnt_beats <= cnt_beats + 64'd1;
                        if (wr_first)
                            cnt_bursts <= cnt_bursts + 64'd1;
                    end
                    if (wr_remain == 8'd1) begin
                        if (cfg_run) begin
                            // Back-to-back: present next burst at once.
                            mem_address    <= cfg_base + offset;
                            mem_burstcount <= cfg_burst;
                            mem_writedata  <= pattern(offset);
                            wr_remain      <= cfg_burst;
                            wr_first       <= 1'b1;
                            offset         <= offset_next;
                        end else begin
                            mem_write <= 1'b0;
                            wr_remain <= 8'd0;
                            wr_first  <= 1'b0;
                        end
                    end else begin
                        wr_remain     <= wr_remain - 8'd1;
                        wr_first      <= 1'b0;
                        mem_writedata <= pattern({24'd0, wr_remain}
                                                 ^ mem_address);
                    end
                end else if (!mem_write && cfg_run) begin
                    mem_address    <= cfg_base + offset;
                    mem_burstcount <= cfg_burst;
                    mem_writedata  <= pattern(offset);
                    mem_write      <= 1'b1;
                    wr_remain      <= cfg_burst;
                    wr_first       <= 1'b1;
                    offset         <= offset_next;
                end
            end else begin
                // ---------- read engine ----------
                mem_write <= 1'b0;
                // Outstanding-beat accounting: +burst on accepted
                // command, -1 per valid beat (both may coincide).
                case ({(mem_read && !mem_waitrequest), mem_readdatavalid})
                    2'b10: rd_outstanding <= rd_outstanding
                                             + {8'd0, cfg_burst};
                    2'b01: rd_outstanding <= rd_outstanding - 16'd1;
                    2'b11: rd_outstanding <= rd_outstanding
                                             + {8'd0, cfg_burst} - 16'd1;
                    default: ;
                endcase
                if (mem_readdatavalid) begin
                    if (cfg_run)
                        cnt_beats <= cnt_beats + 64'd1;
                    checksum <= checksum ^ fold32(mem_readdata);
                end
                if (mem_read && !mem_waitrequest) begin
                    if (cfg_run)
                        cnt_bursts <= cnt_bursts + 64'd1;
                    // Present the next burst immediately if the
                    // pipeline has room (accounting for the burst
                    // just accepted and a possibly coincident beat).
                    if (cfg_run && ((rd_outstanding + {8'd0, cfg_burst}
                                     - (mem_readdatavalid ? 16'd1 : 16'd0)
                                     + {8'd0, cfg_burst})
                                    <= ({8'd0, cfg_pending}
                                        * {8'd0, cfg_burst}))) begin
                        mem_address    <= cfg_base + offset;
                        mem_burstcount <= cfg_burst;
                        offset         <= offset_next;
                        // mem_read stays asserted
                    end else begin
                        mem_read <= 1'b0;
                    end
                end else if (!mem_read && cfg_run && rd_can_issue) begin
                    mem_address    <= cfg_base + offset;
                    mem_burstcount <= cfg_burst;
                    mem_read       <= 1'b1;
                    offset         <= offset_next;
                end
            end
        end
    end

    wire unused = &{1'b0, ctrl_read};
endmodule
