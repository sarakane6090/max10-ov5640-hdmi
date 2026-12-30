// Dummy OV5640 DVP source for isolating cam_capture/FIFO/writer issues
// from sensor configuration. Outputs RGB565 (big-endian byte order)
// 640x480 with programmable total timing (HTS in byte clocks).
// Pattern: upper half = 8 color bars (80px each), lower half =
// x/y gradient; first 16 pixels of each line encode line number
// as black/white bits (MSB first) so shear/drop is visible.
module dummy_dvp #(
    parameter int HTS  = 1440,   // byte clocks per line
    parameter int VTS  = 984,    // lines per frame
    parameter int HACT = 1280,   // active bytes per line (640px)
    parameter int VACT = 480
) (
    input  logic       clk,
    output logic       pclk,
    output logic       vsync,
    output logic       href,
    output logic [7:0] data
);
    assign pclk = clk;
    logic [11:0] h;
    logic [10:0] v;
    always_ff @(posedge clk) begin
        if (h == HTS - 1) begin
            h <= '0;
            v <= (v == VTS - 1) ? '0 : v + 1'b1;
        end else begin
            h <= h + 1'b1;
        end
    end
    wire active = (v < VACT) && (h < HACT);
    assign href  = active;
    assign vsync = (v >= VACT);

    wire [9:0] x = h[10:1];
    logic [15:0] pix;
    always_comb begin
        if (x < 16) begin
            // line-number marker: x<7 white sync, then v[8:0] MSB first
            pix = (x < 7) ? 16'hFFFF :
                  (v[15 - x[3:0]] ? 16'hFFFF : 16'h0000);
        end else if (v < 240) begin
            case (x / 80)
                0: pix = 16'hFFFF; // white
                1: pix = 16'hFFE0; // yellow
                2: pix = 16'h07FF; // cyan
                3: pix = 16'h07E0; // green
                4: pix = 16'hF81F; // magenta
                5: pix = 16'hF800; // red
                6: pix = 16'h001F; // blue
                default: pix = 16'h0000; // black
            endcase
        end else begin
            pix = {v[7:3], x[9:4], v[4:0]};
        end
    end
    assign data = active ? (h[0] ? pix[7:0] : pix[15:8]) : 8'h00;
endmodule
