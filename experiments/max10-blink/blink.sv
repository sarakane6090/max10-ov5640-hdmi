// EK-10M50F484 smoke test: 50 MHz clock (J10), user LEDs D3-D7 active-low
module blink (
    input  logic       clk_50m,
    output logic [4:0] led_n
);
    logic [25:0] cnt = '0;
    always_ff @(posedge clk_50m) cnt <= cnt + 26'd1;
    // ~0.75 Hz blink on LED0, others show counter bits (active low)
    assign led_n = ~{cnt[25], cnt[24], cnt[23], cnt[22], cnt[21]};
endmodule
