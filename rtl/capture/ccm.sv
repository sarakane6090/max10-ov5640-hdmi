// 3x3 color correction matrix, two registered stages (products,
// then sum/clamp).  Coefficients are signed 8-bit, scale 1/32,
// packed m00 in ccm[7:0] .. m22 in ccm[71:64].  Extracted verbatim
// from the cam_capture color pipeline.
module ccm (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        valid_in,
    input  logic [7:0]  r_in, g_in, b_in,
    input  logic [71:0] ccm,
    output logic        valid_out,
    output logic [7:0]  r, g, b
);
    logic signed [15:0] prod [9];
    logic               prod_valid;

    function automatic logic [7:0] clamp255(input logic signed [17:0] v);
        if (v < 0) return 0;
        if (v > 255) return 255;
        return v[7:0];
    endfunction

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            prod_valid <= 1'b0;
            valid_out  <= 1'b0;
        end else begin
            prod_valid <= valid_in;
            if (valid_in) begin
                prod[0] <= $signed(ccm[7:0])   * $signed({1'b0,r_in});
                prod[1] <= $signed(ccm[15:8])  * $signed({1'b0,g_in});
                prod[2] <= $signed(ccm[23:16]) * $signed({1'b0,b_in});
                prod[3] <= $signed(ccm[31:24]) * $signed({1'b0,r_in});
                prod[4] <= $signed(ccm[39:32]) * $signed({1'b0,g_in});
                prod[5] <= $signed(ccm[47:40]) * $signed({1'b0,b_in});
                prod[6] <= $signed(ccm[55:48]) * $signed({1'b0,r_in});
                prod[7] <= $signed(ccm[63:56]) * $signed({1'b0,g_in});
                prod[8] <= $signed(ccm[71:64]) * $signed({1'b0,b_in});
            end
            valid_out <= prod_valid;
            if (prod_valid) begin
                r <= clamp255((prod[0]+prod[1]+prod[2]) >>> 5);
                g <= clamp255((prod[3]+prod[4]+prod[5]) >>> 5);
                b <= clamp255((prod[6]+prod[7]+prod[8]) >>> 5);
            end
        end
    end
endmodule
