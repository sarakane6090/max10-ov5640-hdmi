// Top level: EK-10M50F484 LPDDR2 bandwidth benchmark.
// Pin assignments are in build.tcl (same proven pins as
// ov5640-hdmi-raw8-60exp for clocks / LEDs / LPDDR2 / OV5640 PWDN+RST).
// No HDMI/camera data path: the monitor shows no signal while the
// benchmark SOF is loaded.  Restore the display afterwards with the
// ov5640-hdmi-raw8-60exp run.sh.
module top (
    input  logic        clk_50m,        // PIN_J10
    input  logic        clk_100m_lpddr2,// PIN_E10
    input  logic        clk_125m,       // PIN_K22
    output logic [4:0]  led_n,
    output logic        cam_pwdn,       // PIN_A5, active high
    output logic        cam_rst,        // PIN_B5, active low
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
    // Keep the OV5640 module in its safe running state (static drive,
    // as in ov5640-hdmi-raw8-60exp).
    assign cam_pwdn = 1'b0;
    assign cam_rst  = 1'b1;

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

    // Pixel clock PLL: 125 MHz * 89 / 150 = 74.1667 MHz (engine B
    // domain, same as fb_reader in the HDMI projects).
    altpll #(
        .intended_device_family ("MAX 10"),
        .lpm_type               ("altpll"),
        .operation_mode         ("NORMAL"),
        .pll_type               ("AUTO"),
        .inclk0_input_frequency (8000),   // ps (125 MHz)
        .clk0_multiply_by       (89),
        .clk0_divide_by         (150),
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

    // LED[4]=cal_success, LED[3]=cal_fail (hardware), LED[2:0]=software PIO
    assign led_n = {~mem_cal_success, ~mem_cal_fail, pio_led_n[2:0]};

    bench_system u_system (
        .clk_sys_clk                (clk_50m),
        .clk_memref_clk             (clk_100m_lpddr2),
        .reset_n_reset_n            (reset_n),
        .led_n_export               (pio_led_n),
        .status_in_export           ({1'b0, mem_cal_fail, mem_cal_success, mem_init_done}),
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
        .pix_clk_clk                (pix_clk),
        .reset_pix_n_reset_n        (reset_n),
        .pll_sharing_pll_mem_clk    (),
        .pll_sharing_pll_write_clk  (),
        .pll_sharing_pll_locked     (),
        .pll_sharing_pll_capture0_clk(),
        .pll_sharing_pll_capture1_clk()
    );

    wire unused = &{1'b0, pll_locked};
endmodule
