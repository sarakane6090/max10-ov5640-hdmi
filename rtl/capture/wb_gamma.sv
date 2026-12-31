// Black-level subtraction + white-balance gain + gamma lift,
// one registered stage.  Gains are 128 = 1.0x.  Extracted verbatim
// from the cam_capture color pipeline (apply_wb).
module wb_gamma (
    input  logic       clk,
    input  logic       reset_n,
    input  logic       valid_in,
    input  logic [7:0] r_in, g_in, b_in,
    input  logic [7:0] wb_r, wb_g, wb_b,
    input  logic [7:0] black_level,
    input  logic       gamma_en,
    output logic        valid_out,
    output logic [7:0]  r, g, b
);
    function automatic logic [7:0] apply_wb(input logic [7:0] v,
                                            input logic [7:0] gain);
        logic [15:0] t;
        logic signed [9:0] sv;
        sv = $signed({2'b00, v}) - $signed({2'b00, black_level});
        if (sv < 0) sv = 0;
        t = (sv[7:0] * gain) >> 7;
        if (t > 255) t = 255;
        if (gamma_en) begin
            if (t < 128) t = t + (t >> 2);
            else t = t + 32 - ((t - 128) >> 3);
            if (t > 255) t = 255;
        end
        return t[7:0];
    endfunction

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            valid_out <= 1'b0;
        end else begin
            valid_out <= valid_in;
            if (valid_in) begin
                r <= apply_wb(r_in, wb_r);
                g <= apply_wb(g_in, wb_g);
                b <= apply_wb(b_in, wb_b);
            end
        end
    end
endmodule
