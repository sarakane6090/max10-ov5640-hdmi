// Fixed-width wrappers so Platform Designer sees one component per
// Avalon data width (WIDTH build axis); logic lives in bench_engine.
`define BENCH_WRAPPER(NAME, W) \
module NAME ( \
    input  logic            clk, \
    input  logic            reset_n, \
    input  logic [4:0]      ctrl_address, \
    input  logic            ctrl_write, \
    input  logic [31:0]     ctrl_writedata, \
    input  logic            ctrl_read, \
    output logic [31:0]     ctrl_readdata, \
    output logic            ctrl_waitrequest, \
    output logic [31:0]     mem_address, \
    output logic [7:0]      mem_burstcount, \
    output logic            mem_read, \
    output logic            mem_write, \
    output logic [W-1:0]    mem_writedata, \
    output logic [W/8-1:0]  mem_byteenable, \
    input  logic [W-1:0]    mem_readdata, \
    input  logic            mem_readdatavalid, \
    input  logic            mem_waitrequest \
); \
    bench_engine #(.DATA_W(W)) u (.*); \
endmodule

`BENCH_WRAPPER(bench_engine32, 32)
`BENCH_WRAPPER(bench_engine64, 64)
`BENCH_WRAPPER(bench_engine128, 128)
