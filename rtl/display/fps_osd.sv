// FPS OSD overlay (display-side): two lines at top-left,
// "CAM dd.d FPS" / "EFF dd.d FPS", 8x16 font scaled x2.
// Values arrive as packed BCD digits {tens, ones, tenths}
// (software converts fps x10).  The framebuffer is never touched;
// fb_reader substitutes these pixels on the way to ADV7513.
// in_box_q/rgb_q are delayed two pixel clocks from h_cnt/v_cnt
// (code/row/col register + synchronous font ROM read), exactly as
// in the original fb_reader implementation.
module fps_osd (
    input  logic        clk,
    input  logic        reset_n,
    input  logic [11:0] h_cnt,
    input  logic [10:0] v_cnt,
    input  logic        osd_enable,
    input  logic [11:0] osd_cam_x10,
    input  logic [11:0] osd_eff_x10,
    output logic        in_box_q,
    output logic [23:0] rgb_q
);
    localparam int OSD_X = 16, OSD_Y = 16;      // box top-left
    localparam int OSD_W = 208, OSD_H = 88;     // 12 chars*16 + pad
    wire osd_in_box = osd_enable &&
        (h_cnt >= OSD_X) && (h_cnt < OSD_X + OSD_W) &&
        (v_cnt >= OSD_Y) && (v_cnt < OSD_Y + OSD_H);
    wire [11:0] osd_ox = h_cnt - (OSD_X + 8);   // text origin offset
    wire [10:0] osd_oy = v_cnt - (OSD_Y + 8);
    wire osd_line = (osd_oy >= 40);             // line0: 0-31, gap, line1: 40-71
    wire [10:0] osd_ly = osd_line ? (osd_oy - 40) : osd_oy;
    wire osd_in_text = osd_in_box && (osd_ox < 192) &&
                       (osd_ly < 32) && (osd_oy < 72);
    wire [3:0] osd_char_idx = osd_ox[7:4];      // 0..11
    wire [2:0] osd_col = osd_ox[3:1];
    wire [3:0] osd_row = osd_ly[4:1];
    // Values arrive as packed BCD digits {tens, ones, tenths}
    // in osd_cam_x10[11:0] / osd_eff_x10[11:0] (software converts),
    // keeping the pixel-clock path short.
    wire [11:0] osd_digits = osd_line ? osd_eff_x10[11:0]
                                      : osd_cam_x10[11:0];
    logic [4:0] osd_code;
    always_comb begin
        case (osd_char_idx)
            4'd0: osd_code = osd_line ? 5'd17 : 5'd14;  // E / C
            4'd1: osd_code = osd_line ? 5'd11 : 5'd15;  // F / A
            4'd2: osd_code = osd_line ? 5'd11 : 5'd16;  // F / M
            4'd3: osd_code = 5'd18;
            4'd4: osd_code = {1'b0, osd_digits[11:8]};
            4'd5: osd_code = {1'b0, osd_digits[7:4]};
            4'd6: osd_code = 5'd10;
            4'd7: osd_code = {1'b0, osd_digits[3:0]};
            4'd8: osd_code = 5'd18;
            4'd9: osd_code = 5'd11;   // F
            4'd10: osd_code = 5'd12;  // P
            default: osd_code = 5'd13; // S
        endcase
    end
    wire osd_border = osd_in_box &&
        ((h_cnt < OSD_X + 2) || (h_cnt >= OSD_X + OSD_W - 2) ||
         (v_cnt < OSD_Y + 2) || (v_cnt >= OSD_Y + OSD_H - 2));
    // 8x16 font ROM (M9K, synchronous read): codes 0-9 digits,
    // 10='.', 11=F 12=P 13=S 14=C 15=A 16=M 17=E 18=space
    logic [7:0] font_mem [0:303];
    initial begin
        font_mem[0] = 8'h3C;
        font_mem[1] = 8'h66;
        font_mem[2] = 8'hC3;
        font_mem[3] = 8'hC7;
        font_mem[4] = 8'hCB;
        font_mem[5] = 8'hD3;
        font_mem[6] = 8'hE3;
        font_mem[7] = 8'hC3;
        font_mem[8] = 8'hC3;
        font_mem[9] = 8'hC3;
        font_mem[10] = 8'hC3;
        font_mem[11] = 8'hC3;
        font_mem[12] = 8'hC3;
        font_mem[13] = 8'h66;
        font_mem[14] = 8'h3C;
        font_mem[15] = 8'h00;
        font_mem[16] = 8'h18;
        font_mem[17] = 8'h38;
        font_mem[18] = 8'h78;
        font_mem[19] = 8'h18;
        font_mem[20] = 8'h18;
        font_mem[21] = 8'h18;
        font_mem[22] = 8'h18;
        font_mem[23] = 8'h18;
        font_mem[24] = 8'h18;
        font_mem[25] = 8'h18;
        font_mem[26] = 8'h18;
        font_mem[27] = 8'h18;
        font_mem[28] = 8'h18;
        font_mem[29] = 8'h18;
        font_mem[30] = 8'h7E;
        font_mem[31] = 8'h00;
        font_mem[32] = 8'h3C;
        font_mem[33] = 8'h66;
        font_mem[34] = 8'hC3;
        font_mem[35] = 8'h03;
        font_mem[36] = 8'h06;
        font_mem[37] = 8'h0C;
        font_mem[38] = 8'h18;
        font_mem[39] = 8'h30;
        font_mem[40] = 8'h60;
        font_mem[41] = 8'hC0;
        font_mem[42] = 8'hC0;
        font_mem[43] = 8'hC0;
        font_mem[44] = 8'hC0;
        font_mem[45] = 8'hC0;
        font_mem[46] = 8'hFF;
        font_mem[47] = 8'h00;
        font_mem[48] = 8'h3C;
        font_mem[49] = 8'h66;
        font_mem[50] = 8'hC3;
        font_mem[51] = 8'h03;
        font_mem[52] = 8'h03;
        font_mem[53] = 8'h1C;
        font_mem[54] = 8'h03;
        font_mem[55] = 8'h03;
        font_mem[56] = 8'h03;
        font_mem[57] = 8'h03;
        font_mem[58] = 8'h03;
        font_mem[59] = 8'hC3;
        font_mem[60] = 8'hC3;
        font_mem[61] = 8'h66;
        font_mem[62] = 8'h3C;
        font_mem[63] = 8'h00;
        font_mem[64] = 8'h0C;
        font_mem[65] = 8'h1C;
        font_mem[66] = 8'h3C;
        font_mem[67] = 8'h6C;
        font_mem[68] = 8'hCC;
        font_mem[69] = 8'hCC;
        font_mem[70] = 8'hCC;
        font_mem[71] = 8'hFF;
        font_mem[72] = 8'h0C;
        font_mem[73] = 8'h0C;
        font_mem[74] = 8'h0C;
        font_mem[75] = 8'h0C;
        font_mem[76] = 8'h0C;
        font_mem[77] = 8'h0C;
        font_mem[78] = 8'h0C;
        font_mem[79] = 8'h00;
        font_mem[80] = 8'hFF;
        font_mem[81] = 8'hC0;
        font_mem[82] = 8'hC0;
        font_mem[83] = 8'hC0;
        font_mem[84] = 8'hFE;
        font_mem[85] = 8'h03;
        font_mem[86] = 8'h03;
        font_mem[87] = 8'h03;
        font_mem[88] = 8'h03;
        font_mem[89] = 8'h03;
        font_mem[90] = 8'h03;
        font_mem[91] = 8'hC3;
        font_mem[92] = 8'hC3;
        font_mem[93] = 8'h66;
        font_mem[94] = 8'h3C;
        font_mem[95] = 8'h00;
        font_mem[96] = 8'h3C;
        font_mem[97] = 8'h66;
        font_mem[98] = 8'hC0;
        font_mem[99] = 8'hC0;
        font_mem[100] = 8'hC0;
        font_mem[101] = 8'hFE;
        font_mem[102] = 8'hC3;
        font_mem[103] = 8'hC3;
        font_mem[104] = 8'hC3;
        font_mem[105] = 8'hC3;
        font_mem[106] = 8'hC3;
        font_mem[107] = 8'hC3;
        font_mem[108] = 8'hC3;
        font_mem[109] = 8'h66;
        font_mem[110] = 8'h3C;
        font_mem[111] = 8'h00;
        font_mem[112] = 8'hFF;
        font_mem[113] = 8'h03;
        font_mem[114] = 8'h03;
        font_mem[115] = 8'h06;
        font_mem[116] = 8'h06;
        font_mem[117] = 8'h0C;
        font_mem[118] = 8'h0C;
        font_mem[119] = 8'h18;
        font_mem[120] = 8'h18;
        font_mem[121] = 8'h18;
        font_mem[122] = 8'h30;
        font_mem[123] = 8'h30;
        font_mem[124] = 8'h30;
        font_mem[125] = 8'h30;
        font_mem[126] = 8'h30;
        font_mem[127] = 8'h00;
        font_mem[128] = 8'h3C;
        font_mem[129] = 8'h66;
        font_mem[130] = 8'hC3;
        font_mem[131] = 8'hC3;
        font_mem[132] = 8'hC3;
        font_mem[133] = 8'h3C;
        font_mem[134] = 8'h66;
        font_mem[135] = 8'hC3;
        font_mem[136] = 8'hC3;
        font_mem[137] = 8'hC3;
        font_mem[138] = 8'hC3;
        font_mem[139] = 8'hC3;
        font_mem[140] = 8'hC3;
        font_mem[141] = 8'h66;
        font_mem[142] = 8'h3C;
        font_mem[143] = 8'h00;
        font_mem[144] = 8'h3C;
        font_mem[145] = 8'h66;
        font_mem[146] = 8'hC3;
        font_mem[147] = 8'hC3;
        font_mem[148] = 8'hC3;
        font_mem[149] = 8'hC3;
        font_mem[150] = 8'h67;
        font_mem[151] = 8'h3E;
        font_mem[152] = 8'h03;
        font_mem[153] = 8'h03;
        font_mem[154] = 8'h03;
        font_mem[155] = 8'h03;
        font_mem[156] = 8'h03;
        font_mem[157] = 8'h66;
        font_mem[158] = 8'h3C;
        font_mem[159] = 8'h00;
        font_mem[160] = 8'h00;
        font_mem[161] = 8'h00;
        font_mem[162] = 8'h00;
        font_mem[163] = 8'h00;
        font_mem[164] = 8'h00;
        font_mem[165] = 8'h00;
        font_mem[166] = 8'h00;
        font_mem[167] = 8'h00;
        font_mem[168] = 8'h00;
        font_mem[169] = 8'h00;
        font_mem[170] = 8'h00;
        font_mem[171] = 8'h00;
        font_mem[172] = 8'h00;
        font_mem[173] = 8'h3C;
        font_mem[174] = 8'h3C;
        font_mem[175] = 8'h00;
        font_mem[176] = 8'hFF;
        font_mem[177] = 8'hC0;
        font_mem[178] = 8'hC0;
        font_mem[179] = 8'hC0;
        font_mem[180] = 8'hC0;
        font_mem[181] = 8'hFE;
        font_mem[182] = 8'hC0;
        font_mem[183] = 8'hC0;
        font_mem[184] = 8'hC0;
        font_mem[185] = 8'hC0;
        font_mem[186] = 8'hC0;
        font_mem[187] = 8'hC0;
        font_mem[188] = 8'hC0;
        font_mem[189] = 8'hC0;
        font_mem[190] = 8'hC0;
        font_mem[191] = 8'h00;
        font_mem[192] = 8'hFE;
        font_mem[193] = 8'hC3;
        font_mem[194] = 8'hC3;
        font_mem[195] = 8'hC3;
        font_mem[196] = 8'hC3;
        font_mem[197] = 8'hC3;
        font_mem[198] = 8'hFE;
        font_mem[199] = 8'hC0;
        font_mem[200] = 8'hC0;
        font_mem[201] = 8'hC0;
        font_mem[202] = 8'hC0;
        font_mem[203] = 8'hC0;
        font_mem[204] = 8'hC0;
        font_mem[205] = 8'hC0;
        font_mem[206] = 8'hC0;
        font_mem[207] = 8'h00;
        font_mem[208] = 8'h3E;
        font_mem[209] = 8'h60;
        font_mem[210] = 8'hC0;
        font_mem[211] = 8'hC0;
        font_mem[212] = 8'hC0;
        font_mem[213] = 8'h7C;
        font_mem[214] = 8'h03;
        font_mem[215] = 8'h03;
        font_mem[216] = 8'h03;
        font_mem[217] = 8'h03;
        font_mem[218] = 8'h03;
        font_mem[219] = 8'h03;
        font_mem[220] = 8'h03;
        font_mem[221] = 8'h06;
        font_mem[222] = 8'h7C;
        font_mem[223] = 8'h00;
        font_mem[224] = 8'h3C;
        font_mem[225] = 8'h66;
        font_mem[226] = 8'hC3;
        font_mem[227] = 8'hC0;
        font_mem[228] = 8'hC0;
        font_mem[229] = 8'hC0;
        font_mem[230] = 8'hC0;
        font_mem[231] = 8'hC0;
        font_mem[232] = 8'hC0;
        font_mem[233] = 8'hC0;
        font_mem[234] = 8'hC0;
        font_mem[235] = 8'hC0;
        font_mem[236] = 8'hC3;
        font_mem[237] = 8'h66;
        font_mem[238] = 8'h3C;
        font_mem[239] = 8'h00;
        font_mem[240] = 8'h3C;
        font_mem[241] = 8'h66;
        font_mem[242] = 8'hC3;
        font_mem[243] = 8'hC3;
        font_mem[244] = 8'hC3;
        font_mem[245] = 8'hC3;
        font_mem[246] = 8'hFF;
        font_mem[247] = 8'hC3;
        font_mem[248] = 8'hC3;
        font_mem[249] = 8'hC3;
        font_mem[250] = 8'hC3;
        font_mem[251] = 8'hC3;
        font_mem[252] = 8'hC3;
        font_mem[253] = 8'hC3;
        font_mem[254] = 8'hC3;
        font_mem[255] = 8'h00;
        font_mem[256] = 8'hC3;
        font_mem[257] = 8'hE7;
        font_mem[258] = 8'hFF;
        font_mem[259] = 8'hDB;
        font_mem[260] = 8'hDB;
        font_mem[261] = 8'hC3;
        font_mem[262] = 8'hC3;
        font_mem[263] = 8'hC3;
        font_mem[264] = 8'hC3;
        font_mem[265] = 8'hC3;
        font_mem[266] = 8'hC3;
        font_mem[267] = 8'hC3;
        font_mem[268] = 8'hC3;
        font_mem[269] = 8'hC3;
        font_mem[270] = 8'hC3;
        font_mem[271] = 8'h00;
        font_mem[272] = 8'hFF;
        font_mem[273] = 8'hC0;
        font_mem[274] = 8'hC0;
        font_mem[275] = 8'hC0;
        font_mem[276] = 8'hC0;
        font_mem[277] = 8'hFE;
        font_mem[278] = 8'hC0;
        font_mem[279] = 8'hC0;
        font_mem[280] = 8'hC0;
        font_mem[281] = 8'hC0;
        font_mem[282] = 8'hC0;
        font_mem[283] = 8'hC0;
        font_mem[284] = 8'hC0;
        font_mem[285] = 8'hC0;
        font_mem[286] = 8'hFF;
        font_mem[287] = 8'h00;
        font_mem[288] = 8'h00;
        font_mem[289] = 8'h00;
        font_mem[290] = 8'h00;
        font_mem[291] = 8'h00;
        font_mem[292] = 8'h00;
        font_mem[293] = 8'h00;
        font_mem[294] = 8'h00;
        font_mem[295] = 8'h00;
        font_mem[296] = 8'h00;
        font_mem[297] = 8'h00;
        font_mem[298] = 8'h00;
        font_mem[299] = 8'h00;
        font_mem[300] = 8'h00;
        font_mem[301] = 8'h00;
        font_mem[302] = 8'h00;
        font_mem[303] = 8'h00;
    end
    // Two-stage pipeline (code/row/col register, then synchronous
    // font ROM read): the combinational font+BCD path did not meet
    // pixel-clock timing.  OSD shifts right by two pixels.
    logic [4:0] osd_code_q;
    logic [3:0] osd_row_q;
    logic [2:0] osd_col_q, osd_col_q2;
    logic osd_in_box_a, osd_border_a, osd_in_text_a;
    logic osd_border_q, osd_in_text_q;
    logic [7:0] osd_bits_q;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            osd_code_q <= '0; osd_row_q <= '0;
            osd_col_q <= '0; osd_col_q2 <= '0;
            osd_in_box_a <= 1'b0; osd_border_a <= 1'b0;
            osd_in_text_a <= 1'b0;
            in_box_q <= 1'b0; osd_border_q <= 1'b0;
            osd_in_text_q <= 1'b0; osd_bits_q <= '0;
        end else begin
            osd_code_q <= osd_code; osd_row_q <= osd_row;
            osd_col_q <= osd_col;
            osd_in_box_a <= osd_in_box; osd_border_a <= osd_border;
            osd_in_text_a <= osd_in_text;
            osd_bits_q <= font_mem[{osd_code_q, osd_row_q}];
            osd_col_q2 <= osd_col_q;
            in_box_q <= osd_in_box_a; osd_border_q <= osd_border_a;
            osd_in_text_q <= osd_in_text_a;
        end
    end
    wire osd_glyph = osd_in_text_q && osd_bits_q[3'd7 - osd_col_q2];
    assign rgb_q = osd_glyph  ? 24'hFFFFFF :
                            osd_border_q ? 24'h808080 : 24'h101018;
endmodule
