// Saturation scaling + RGB565 conversion.  One registered stage
// (luma/differences); the saturation/clamp/pack itself is
// combinational from those registers, exactly as in the original
// cam_capture pipeline, so valid_out/pix565 timing is unchanged.
// Saturation gain is 128 = 1.0x.  Word packing (4 pixels per
// 64-bit word) stays in cam_capture next to the FIFO push logic.
module saturation_rgb565 (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        valid_in,
    input  logic [7:0]  r_in, g_in, b_in,
    input  logic [7:0]  saturation,
    output logic        valid_out,
    output logic [15:0] pix565
);
    logic signed [11:0] y_q, dr_q, dg_q, db_q;
    logic               diff_valid;

    function automatic logic [7:0] clamp255(input logic signed [17:0] v);
        if (v < 0) return 0;
        if (v > 255) return 255;
        return v[7:0];
    endfunction

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            diff_valid <= 1'b0;
        end else begin
            diff_valid <= valid_in;
            if (valid_in) begin
                logic signed [11:0] yv;
                yv = ($signed({1'b0,r_in}) +
                      ($signed({1'b0,g_in}) <<< 1) +
                      $signed({1'b0,b_in})) >>> 2;
                y_q  <= yv;
                dr_q <= $signed({1'b0,r_in}) - yv;
                dg_q <= $signed({1'b0,g_in}) - yv;
                db_q <= $signed({1'b0,b_in}) - yv;
            end
        end
    end

    assign valid_out = diff_valid;
    always_comb begin
        logic signed [17:0] sr, sg, sb;
        logic [7:0] r8, g8, b8;
        sr = y_q + (($signed({1'b0,saturation}) * dr_q) >>> 7);
        sg = y_q + (($signed({1'b0,saturation}) * dg_q) >>> 7);
        sb = y_q + (($signed({1'b0,saturation}) * db_q) >>> 7);
        r8 = clamp255(sr); g8 = clamp255(sg); b8 = clamp255(sb);
        pix565 = {r8[7:3], g8[7:2], b8[7:3]};
    end
endmodule
