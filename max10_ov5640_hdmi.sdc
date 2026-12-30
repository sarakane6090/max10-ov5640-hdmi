# Clock constraints for max10_ov5640_hdmi
# UniPHY-generated SDC (hdmi_system_mem_p0.sdc) is pulled in via the .qip file.
create_clock -name clk_50m -period 20.000 [get_ports clk_50m]
create_clock -name clk_100m_lpddr2 -period 10.000 [get_ports clk_100m_lpddr2]
create_clock -name clk_125m -period 8.000 [get_ports clk_125m]
# OV5640 PCLK: RAW8 720p15 = 21 MHz, 720p30 = 42 MHz (1 byte/pixel).
# Constrained at 71.4 MHz (14.0 ns, same as ZYBO) to prove headroom
# for a possible 67.2 MHz / 720p60 stretch; operating point is 42 MHz.
create_clock -name cam_pclk -period 14.000 [get_ports cam_pclk]
derive_pll_clocks
derive_clock_uncertainty

# Asynchronous clock domains: system (50 MHz), LPDDR2 UniPHY (100 MHz ref),
# pixel clock (125 MHz ref). Crossings go through Avalon interconnect
# clock-crossing FIFOs / synchronizers.
set_clock_groups -asynchronous \
    -group [get_clocks {clk_50m}] \
    -group [get_clocks {clk_100m_lpddr2 *mem* lpddr2_*}] \
    -group [get_clocks {clk_125m *pll_pix*}] \
    -group [get_clocks {cam_pclk}]
