# The detector top with weights in DDR2 (scripts/build.tcl -wmem 1). The MIG constrains its own
# pins and clocks; this is the crossing between the SoC clock and the MIG's ui_clk (81.25 MHz).
#
# Both clocks come from CLK100MHZ (ui_clk through the MIG's MMCM, fed by the board MMCM's
# 200 MHz), so Vivado would time them as related and find no common period. Every path between
# them goes through rtl/ddr/async_fifo.sv (Gray pointers into two-flop synchronizers, data read
# only once the pointer says it's settled) or a two-flop synchronizer in rtl/ddr/ddr_bridge.sv,
# so a datapath-only limit of one destination period is enough; the bus skew limit keeps each
# Gray pointer's bits arriving within one period of each other.
set cpu_clk [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *u_bridge/c_rst_sr_reg[0]/C}]]
set ui_clk  [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *u_bridge/u_rst_sr_reg[0]/C}]]
set_max_delay -datapath_only -from $cpu_clk -to $ui_clk  [get_property PERIOD $ui_clk]
set_max_delay -datapath_only -from $ui_clk  -to $cpu_clk [get_property PERIOD $cpu_clk]
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_bridge/*wg_reg[*]}] -to [get_cells -hier -filter {NAME =~ *u_bridge/*wg_r1_reg[*]}] [get_property PERIOD $cpu_clk]
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_bridge/*rg_reg[*]}] -to [get_cells -hier -filter {NAME =~ *u_bridge/*rg_w1_reg[*]}] [get_property PERIOD $cpu_clk]
