// Top level: EK-10M50F484 HDMI test pattern (LPDDR2 framebuffer)
// Pin assignments are in build.tcl (from board user guide tables).
module top (
    input  logic        clk_50m,        // PIN_J10
    input  logic        clk_100m_lpddr2,// PIN_E10
    input  logic        clk_125m,       // PIN_K22
    output logic [4:0]  led_n,
    // ADV7513 HDMI transmitter
    output logic [23:0] hdmi_data,
    output logic        hdmi_clk,
    output logic        hdmi_de,
    output logic        hdmi_hsync,
    output logic        hdmi_vsync,
    inout  wire         hdmi_scl,
    inout  wire         hdmi_sda,
    input  logic        hdmi_intr,
    // OV5640 camera (DVP)
    output logic        cam_xclk,
    inout  wire         cam_scl,
    inout  wire         cam_sda,
    input  logic        cam_pclk,
    input  logic        cam_vsync,
    input  logic        cam_href,
    input  logic [7:0]  cam_data,
    // LPDDR2
    output logic [9:0]  lpddr2_ca,
    output logic        lpddr2_cke,
    output logic        lpddr2_cs_n,
    inout  wire         lpddr2_ck,
    inout  wire         lpddr2_ck_n,
    output logic [1:0]  lpddr2_dm,
    inout  wire  [15:0] lpddr2_dq,
    inout  wire  [1:0]  lpddr2_dqs,
    inout  wire  [1:0]  lpddr2_dqs_n
);
    // Power-on reset: hold ~1.3 ms after configuration
    logic [15:0] por_cnt = '0;
    logic        reset_n = 1'b0;
    always_ff @(posedge clk_50m) begin
        if (por_cnt != 16'hFFFF)
            por_cnt <= por_cnt + 16'd1;
        reset_n <= (por_cnt == 16'hFFFF);
    end

    logic [4:0] pio_led_n;
    logic       mem_init_done, mem_cal_success, mem_cal_fail;
    logic       pix_clk;
    logic       pll_locked;
    // ADV7513 I2C: explicit open-drain (same as EK-10M50F484_HDMI sample)
    logic i2c_scl_in, i2c_sda_in, i2c_scl_oe, i2c_sda_oe;
    assign hdmi_scl   = i2c_scl_oe ? 1'b0 : 1'bz;
    assign hdmi_sda   = i2c_sda_oe ? 1'b0 : 1'bz;
    assign i2c_scl_in = hdmi_scl;
    assign i2c_sda_in = hdmi_sda;
    // OV5640 SCCB: explicit open-drain (same lesson as ADV7513)
    logic cam_scl_in, cam_sda_in, cam_scl_oe, cam_sda_oe;
    assign cam_scl    = cam_scl_oe ? 1'b0 : 1'bz;
    assign cam_sda    = cam_sda_oe ? 1'b0 : 1'bz;
    assign cam_scl_in = cam_scl;
    assign cam_sda_in = cam_sda;
    // cam_capture completed buffer -> fb_reader hardware base (legacy)
    logic [31:0] completed_base;
    // v2 triple buffer: writer/displayed surface reports (one-hot)
    logic [2:0] wr_active_onehot, rd_active_onehot;
    logic       wr_valid, rd_valid;

    // Pixel clock PLL: 125 MHz * 29 / 144 = 25.1736 MHz (480p59.94)
    altpll #(
        .intended_device_family ("MAX 10"),
        .lpm_type               ("altpll"),
        .operation_mode         ("NORMAL"),
        .pll_type               ("AUTO"),
        .inclk0_input_frequency (8000),   // ps (125 MHz)
        .clk0_multiply_by       (29),
        .clk0_divide_by         (144),
        .clk0_duty_cycle        (50),
        .clk0_phase_shift       ("0"),
        .width_clock            (5),
        .port_areset            ("PORT_USED"),
        .port_inclk0            ("PORT_USED"),
        .port_inclk1            ("PORT_UNUSED"),
        .port_clk0              ("PORT_USED"),
        .port_locked            ("PORT_USED"),
        .port_activeclock       ("PORT_UNUSED"),
        .port_clk1              ("PORT_UNUSED"),
        .port_clk2              ("PORT_UNUSED"),
        .port_clk3              ("PORT_UNUSED"),
        .port_clk4              ("PORT_UNUSED"),
        .port_clkena0           ("PORT_UNUSED"),
        .port_clkena1           ("PORT_UNUSED"),
        .port_clkena2           ("PORT_UNUSED"),
        .port_clkena3           ("PORT_UNUSED"),
        .port_clkena4           ("PORT_UNUSED"),
        .port_extclkena0        ("PORT_UNUSED"),
        .port_extclkena1        ("PORT_UNUSED"),
        .port_extclkena2        ("PORT_UNUSED"),
        .port_extclkena3        ("PORT_UNUSED"),
        .port_extclkena4        ("PORT_UNUSED"),
        .port_fbin              ("PORT_UNUSED"),
        .port_fbout             ("PORT_UNUSED"),
        .port_pfdena            ("PORT_UNUSED"),
        .port_phasecounterselect("PORT_UNUSED"),
        .port_phasedone         ("PORT_UNUSED"),
        .port_phasestep         ("PORT_UNUSED"),
        .port_phaseupdown       ("PORT_UNUSED"),
        .port_pllena            ("PORT_UNUSED"),
        .port_scanaclr          ("PORT_UNUSED"),
        .port_scanclk           ("PORT_UNUSED"),
        .port_scanclkena        ("PORT_UNUSED"),
        .port_scandata          ("PORT_UNUSED"),
        .port_scandataout       ("PORT_UNUSED"),
        .port_scandone          ("PORT_UNUSED"),
        .port_scanread          ("PORT_UNUSED"),
        .port_scanwrite         ("PORT_UNUSED"),
        .port_clkbad0           ("PORT_UNUSED"),
        .port_clkbad1           ("PORT_UNUSED"),
        .port_enable0           ("PORT_UNUSED"),
        .port_enable1           ("PORT_UNUSED"),
        .port_extclk0           ("PORT_UNUSED"),
        .port_extclk1           ("PORT_UNUSED"),
        .port_extclk2           ("PORT_UNUSED"),
        .port_extclk3           ("PORT_UNUSED"),
        .port_sclkout0          ("PORT_UNUSED"),
        .port_sclkout1          ("PORT_UNUSED"),
        .port_vcooverrange      ("PORT_UNUSED"),
        .port_vcounderrange     ("PORT_UNUSED")
    ) u_pll_pix (
        .areset (~reset_n),
        .inclk  ({1'b0, clk_125m}),
        .clk    ({4'b0, pix_clk}),
        .locked (pll_locked)
    );

    // Camera XCLK PLL: 50 MHz * 12 / 25 = 24 MHz
    altpll #(
        .intended_device_family ("MAX 10"),
        .lpm_type               ("altpll"),
        .operation_mode         ("NORMAL"),
        .pll_type               ("AUTO"),
        .inclk0_input_frequency (20000),  // ps (50 MHz)
        .clk0_multiply_by       (12),
        .clk0_divide_by         (25),
        .clk0_duty_cycle        (50),
        .clk0_phase_shift       ("0"),
        .width_clock            (5),
        .port_areset            ("PORT_USED"),
        .port_inclk0            ("PORT_USED"),
        .port_inclk1            ("PORT_UNUSED"),
        .port_clk0              ("PORT_USED"),
        .port_locked            ("PORT_UNUSED"),
        .port_activeclock       ("PORT_UNUSED"),
        .port_clk1              ("PORT_UNUSED"),
        .port_clk2              ("PORT_UNUSED"),
        .port_clk3              ("PORT_UNUSED"),
        .port_clk4              ("PORT_UNUSED"),
        .port_clkena0           ("PORT_UNUSED"),
        .port_clkena1           ("PORT_UNUSED"),
        .port_clkena2           ("PORT_UNUSED"),
        .port_clkena3           ("PORT_UNUSED"),
        .port_clkena4           ("PORT_UNUSED"),
        .port_extclkena0        ("PORT_UNUSED"),
        .port_extclkena1        ("PORT_UNUSED"),
        .port_extclkena2        ("PORT_UNUSED"),
        .port_extclkena3        ("PORT_UNUSED"),
        .port_extclkena4        ("PORT_UNUSED"),
        .port_fbin              ("PORT_UNUSED"),
        .port_fbout             ("PORT_UNUSED"),
        .port_pfdena            ("PORT_UNUSED"),
        .port_phasecounterselect("PORT_UNUSED"),
        .port_phasedone         ("PORT_UNUSED"),
        .port_phasestep         ("PORT_UNUSED"),
        .port_phaseupdown       ("PORT_UNUSED"),
        .port_pllena            ("PORT_UNUSED"),
        .port_scanaclr          ("PORT_UNUSED"),
        .port_scanclk           ("PORT_UNUSED"),
        .port_scanclkena        ("PORT_UNUSED"),
        .port_scandata          ("PORT_UNUSED"),
        .port_scandataout       ("PORT_UNUSED"),
        .port_scandone          ("PORT_UNUSED"),
        .port_scanread          ("PORT_UNUSED"),
        .port_scanwrite         ("PORT_UNUSED"),
        .port_clkbad0           ("PORT_UNUSED"),
        .port_clkbad1           ("PORT_UNUSED"),
        .port_enable0           ("PORT_UNUSED"),
        .port_enable1           ("PORT_UNUSED"),
        .port_extclk0           ("PORT_UNUSED"),
        .port_extclk1           ("PORT_UNUSED"),
        .port_extclk2           ("PORT_UNUSED"),
        .port_extclk3           ("PORT_UNUSED"),
        .port_sclkout0          ("PORT_UNUSED"),
        .port_sclkout1          ("PORT_UNUSED"),
        .port_vcooverrange      ("PORT_UNUSED"),
        .port_vcounderrange     ("PORT_UNUSED")
    ) u_pll_xclk (
        .areset (~reset_n),
        .inclk  ({1'b0, clk_50m}),
        .clk    ({4'b0, cam_xclk})
    );

    // ADV7513 latches on rising edge of hdmi_clk; invert pixel clock so
    // data/DE/syncs (registered on pix_clk rising edge) are stable.
    assign hdmi_clk = ~pix_clk;

    // LED[4]=cal_success, LED[3]=cal_fail (hardware), LED[2:0]=software PIO
    assign led_n = {~mem_cal_success, ~mem_cal_fail, pio_led_n[2:0]};


    // ---- Dummy DVP source (isolation test; USE_DUMMY=0 for sensor) ----
    localparam bit USE_DUMMY  = 1'b0;
    localparam bit DUMMY_SLOW = 1'b0;  // 1: PCLK/2 (42.5MHz, 30fps)
    logic dummy_clk85, dummy_clk_div, dummy_pclk_i, dummy_vsync, dummy_href;
    logic [7:0] dummy_data;
    altpll #(
        .intended_device_family ("MAX 10"),
        .lpm_type               ("altpll"),
        .operation_mode         ("NORMAL"),
        .pll_type               ("AUTO"),
        .inclk0_input_frequency (8000),
        .clk0_multiply_by       (17),
        .clk0_divide_by         (25),
        .clk0_duty_cycle        (50),
        .clk0_phase_shift       ("0"),
        .width_clock            (5),
        .port_areset            ("PORT_USED"),
        .port_inclk0            ("PORT_USED"),
        .port_inclk1            ("PORT_UNUSED"),
        .port_clk0              ("PORT_USED"),
        .port_locked            ("PORT_UNUSED"),
        .port_activeclock       ("PORT_UNUSED"),
        .port_clk1              ("PORT_UNUSED"),
        .port_clk2              ("PORT_UNUSED"),
        .port_clk3              ("PORT_UNUSED"),
        .port_clk4              ("PORT_UNUSED"),
        .port_clkena0           ("PORT_UNUSED"),
        .port_clkena1           ("PORT_UNUSED"),
        .port_clkena2           ("PORT_UNUSED"),
        .port_clkena3           ("PORT_UNUSED"),
        .port_clkena4           ("PORT_UNUSED"),
        .port_extclkena0        ("PORT_UNUSED"),
        .port_extclkena1        ("PORT_UNUSED"),
        .port_extclkena2        ("PORT_UNUSED"),
        .port_extclkena3        ("PORT_UNUSED"),
        .port_extclkena4        ("PORT_UNUSED"),
        .port_fbin              ("PORT_UNUSED"),
        .port_fbout             ("PORT_UNUSED"),
        .port_pfdena            ("PORT_UNUSED"),
        .port_phasecounterselect("PORT_UNUSED"),
        .port_phasedone         ("PORT_UNUSED"),
        .port_phasestep         ("PORT_UNUSED"),
        .port_phaseupdown       ("PORT_UNUSED"),
        .port_pllena            ("PORT_UNUSED"),
        .port_scanaclr          ("PORT_UNUSED"),
        .port_scanclk           ("PORT_UNUSED"),
        .port_scanclkena        ("PORT_UNUSED"),
        .port_scandata          ("PORT_UNUSED"),
        .port_scandataout       ("PORT_UNUSED"),
        .port_scandone          ("PORT_UNUSED"),
        .port_scanread          ("PORT_UNUSED"),
        .port_scanwrite         ("PORT_UNUSED"),
        .port_clkbad0           ("PORT_UNUSED"),
        .port_clkbad1           ("PORT_UNUSED"),
        .port_enable0           ("PORT_UNUSED"),
        .port_enable1           ("PORT_UNUSED"),
        .port_extclk0           ("PORT_UNUSED"),
        .port_extclk1           ("PORT_UNUSED"),
        .port_extclk2           ("PORT_UNUSED"),
        .port_extclk3           ("PORT_UNUSED"),
        .port_sclkout0          ("PORT_UNUSED"),
        .port_sclkout1          ("PORT_UNUSED"),
        .port_vcooverrange      ("PORT_UNUSED"),
        .port_vcounderrange     ("PORT_UNUSED")
    ) u_pll_dummy (
        .areset (~reset_n),
        .inclk  ({1'b0, clk_125m}),
        .clk    ({4'b0, dummy_clk85})
    );
    always_ff @(posedge dummy_clk85) dummy_clk_div <= ~dummy_clk_div;
    dummy_dvp #(.HTS(1440), .VTS(984)) u_dummy (
        .clk   (DUMMY_SLOW ? dummy_clk_div : dummy_clk85),
        .pclk  (dummy_pclk_i),
        .vsync (dummy_vsync),
        .href  (dummy_href),
        .data  (dummy_data)
    );
    wire        cap_pclk  = USE_DUMMY ? dummy_pclk_i : cam_pclk;
    wire        cap_vsync = USE_DUMMY ? dummy_vsync  : cam_vsync;
    wire        cap_href  = USE_DUMMY ? dummy_href   : cam_href;
    wire [7:0]  cap_data  = USE_DUMMY ? dummy_data   : cam_data;

    hdmi_system u_system (
        .clk_sys_clk                (clk_50m),
        .clk_memref_clk             (clk_100m_lpddr2),
        .reset_n_reset_n            (reset_n),
        .led_n_export               (pio_led_n),
        .status_in_export           ({hdmi_intr, mem_cal_fail, mem_cal_success, mem_init_done}),
        .adv7513_i2c_scl_in         (i2c_scl_in),
        .adv7513_i2c_sda_in         (i2c_sda_in),
        .adv7513_i2c_scl_oe         (i2c_scl_oe),
        .adv7513_i2c_sda_oe         (i2c_sda_oe),
        .memory_mem_ca              (lpddr2_ca),
        .memory_mem_ck              (lpddr2_ck),
        .memory_mem_ck_n            (lpddr2_ck_n),
        .memory_mem_cke             (lpddr2_cke),
        .memory_mem_cs_n            (lpddr2_cs_n),
        .memory_mem_dm              (lpddr2_dm),
        .memory_mem_dq              (lpddr2_dq),
        .memory_mem_dqs             (lpddr2_dqs),
        .memory_mem_dqs_n           (lpddr2_dqs_n),
        .mem_status_local_init_done (mem_init_done),
        .mem_status_local_cal_success(mem_cal_success),
        .mem_status_local_cal_fail  (mem_cal_fail),
        .video_vid_data             (hdmi_data),
        .video_vid_de               (hdmi_de),
        .video_vid_hsync            (hdmi_hsync),
        .video_vid_vsync            (hdmi_vsync),
        .fb_hwbase_hw_fb_base       (completed_base),
        .fb_wrstatus_wr_active_onehot (wr_active_onehot),
        .fb_wrstatus_wr_valid_in    (wr_valid),
        .fb_rdstatus_rd_active_onehot (rd_active_onehot),
        .fb_rdstatus_rd_valid_out   (rd_valid),
        .cam_i2c_scl_in             (cam_scl_in),
        .cam_i2c_sda_in             (cam_sda_in),
        .cam_i2c_scl_oe             (cam_scl_oe),
        .cam_i2c_sda_oe             (cam_sda_oe),
        .cam_cam_pclk               (cap_pclk),
        .cam_cam_vsync              (cap_vsync),
        .cam_cam_href               (cap_href),
        .cam_cam_data               (cap_data),
        .cam_completed_base         (completed_base),
        .cam_rd_active_onehot       (rd_active_onehot),
        .cam_rd_valid_in            (rd_valid),
        .cam_wr_active_onehot       (wr_active_onehot),
        .cam_wr_valid_out           (wr_valid),
        .pix_clk_clk                (pix_clk),
        .reset_pix_n_reset_n        (reset_n),
        .pll_sharing_pll_mem_clk    (),
        .pll_sharing_pll_write_clk  (),
        .pll_sharing_pll_locked     (),
        .pll_sharing_pll_capture0_clk(),
        .pll_sharing_pll_capture1_clk()
    );

    // hdmi_intr / pll_locked currently unused (status via JTAG UART)
    wire unused = &{1'b0, pll_locked};
endmodule
