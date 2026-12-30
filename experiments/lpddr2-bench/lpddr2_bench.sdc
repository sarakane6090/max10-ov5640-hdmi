# Clock constraints for lpddr2_bench
# UniPHY-generated SDC is pulled in via the .qip file.
create_clock -name clk_50m -period 20.000 [get_ports clk_50m]
create_clock -name clk_100m_lpddr2 -period 10.000 [get_ports clk_100m_lpddr2]
create_clock -name clk_125m -period 8.000 [get_ports clk_125m]
derive_pll_clocks
derive_clock_uncertainty

set_clock_groups -asynchronous \
    -group [get_clocks {clk_50m}] \
    -group [get_clocks {clk_100m_lpddr2 *mem* lpddr2_*}] \
    -group [get_clocks {clk_125m *pll_pix*}]
