// EK-10M50F484 Nios V/m Hello World top level
// 50 MHz clock (J10), user LEDs active-low (same pins as max10-blink)
module top (
    input  logic       clk_50m,
    output logic [4:0] led_n
);
    // Power-on reset: hold reset_n low for ~2^20 cycles (~21 ms)
    logic [19:0] por_cnt = '0;
    logic        reset_n;
    always_ff @(posedge clk_50m) begin
        if (!por_cnt[19])
            por_cnt <= por_cnt + 20'd1;
    end
    assign reset_n = por_cnt[19];

    niosv_system u_system (
        .clk_clk       (clk_50m),
        .reset_n_reset_n (reset_n),
        .led_n_export  (led_n)
    );
endmodule
