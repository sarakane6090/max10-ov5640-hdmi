// Bilinear Bayer demosaic (RAW8 -> RGB888), one registered stage.
// Window w00..w22 is the 3x3 neighbourhood whose centre w11 sits at
// (x-1, y-1) when valid_in is asserted; x/y are the coordinates of
// the newest input pixel (bottom-right of the window).  Border
// pixels (x<2 or y<2) pass through as grey, matching the original
// cam_capture pipeline.  Parity mapping is identical to the ZYBO
// Z7-20 implementation; phase selects the Bayer phase (default 1).
module demosaic (
    input  logic       clk,
    input  logic       reset_n,
    input  logic       valid_in,
    input  logic [10:0] x,
    input  logic [9:0]  y,
    input  logic [7:0]  center_d,   // newest input pixel (grey bypass)
    input  logic [1:0]  phase,
    input  logic [7:0]  w00, w01, w02,
    input  logic [7:0]  w10, w11, w12,
    input  logic [7:0]  w20, w21, w22,
    output logic        valid_out,
    output logic [7:0]  r, g, b
);
    logic [7:0] dm_r, dm_g, dm_b;
    always_comb begin
        logic [9:0] cross_avg, diag_avg, h_avg, v_avg;
        cross_avg = (w01 + w10 + w12 + w21) >> 2;
        diag_avg  = (w00 + w02 + w20 + w22) >> 2;
        h_avg = (w10 + w12) >> 1;
        v_avg = (w01 + w21) >> 1;
        case ({(y[0] ^ 1'b1) ^ phase[1],
               (x[0] ^ 1'b1) ^ phase[0]})
            2'b00: begin dm_b=w11; dm_g=cross_avg[7:0]; dm_r=diag_avg[7:0]; end
            2'b11: begin dm_r=w11; dm_g=cross_avg[7:0]; dm_b=diag_avg[7:0]; end
            2'b01: begin dm_g=w11; dm_b=h_avg[7:0]; dm_r=v_avg[7:0]; end
            default: begin dm_g=w11; dm_r=h_avg[7:0]; dm_b=v_avg[7:0]; end
        endcase
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            valid_out <= 1'b0;
        end else begin
            valid_out <= valid_in;
            if (valid_in) begin
                if (x < 2 || y < 2) begin
                    r <= center_d; g <= center_d; b <= center_d;
                end else begin
                    r <= dm_r; g <= dm_g; b <= dm_b;
                end
            end
        end
    end
endmodule
