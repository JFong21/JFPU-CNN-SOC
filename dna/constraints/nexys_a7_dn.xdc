## Nexys A7-100T (xc7a100tcsg324-1) pins for dna/board/nexys_a7_dn_top: netstack's board
## constraints (netstack/constraints/nexys_a7_net.xdc, same clocking and RMII timing) + VGA,
## Pins from the Digilent master XDC.

set_property -dict { PACKAGE_PIN E3  IOSTANDARD LVCMOS33 } [get_ports CLK100MHZ]
create_clock -name sys_clk -period 10.000 [get_ports CLK100MHZ]
set_property -dict { PACKAGE_PIN C12 IOSTANDARD LVCMOS33 } [get_ports CPU_RESETN]
set_property -dict { PACKAGE_PIN J15 IOSTANDARD LVCMOS33 } [get_ports {SW[0]}]
set_property -dict { PACKAGE_PIN L16 IOSTANDARD LVCMOS33 } [get_ports {SW[1]}]
set_property -dict { PACKAGE_PIN M13 IOSTANDARD LVCMOS33 } [get_ports {SW[2]}]
set_property -dict { PACKAGE_PIN R15 IOSTANDARD LVCMOS33 } [get_ports {SW[3]}]
set_property -dict { PACKAGE_PIN R17 IOSTANDARD LVCMOS33 } [get_ports {SW[4]}]
set_property -dict { PACKAGE_PIN T18 IOSTANDARD LVCMOS33 } [get_ports {SW[5]}]
set_property -dict { PACKAGE_PIN U18 IOSTANDARD LVCMOS33 } [get_ports {SW[6]}]
set_property -dict { PACKAGE_PIN R13 IOSTANDARD LVCMOS33 } [get_ports {SW[7]}]
set_property -dict { PACKAGE_PIN T8  IOSTANDARD LVCMOS18 } [get_ports {SW[8]}]
set_property -dict { PACKAGE_PIN U8  IOSTANDARD LVCMOS18 } [get_ports {SW[9]}]
set_property -dict { PACKAGE_PIN R16 IOSTANDARD LVCMOS33 } [get_ports {SW[10]}]
set_property -dict { PACKAGE_PIN T13 IOSTANDARD LVCMOS33 } [get_ports {SW[11]}]
set_property -dict { PACKAGE_PIN H6  IOSTANDARD LVCMOS33 } [get_ports {SW[12]}]
set_property -dict { PACKAGE_PIN U12 IOSTANDARD LVCMOS33 } [get_ports {SW[13]}]
set_property -dict { PACKAGE_PIN U11 IOSTANDARD LVCMOS33 } [get_ports {SW[14]}]
set_property -dict { PACKAGE_PIN V10 IOSTANDARD LVCMOS33 } [get_ports {SW[15]}]
set_property -dict { PACKAGE_PIN H17 IOSTANDARD LVCMOS33 } [get_ports {LED[0]}]
set_property -dict { PACKAGE_PIN K15 IOSTANDARD LVCMOS33 } [get_ports {LED[1]}]
set_property -dict { PACKAGE_PIN J13 IOSTANDARD LVCMOS33 } [get_ports {LED[2]}]
set_property -dict { PACKAGE_PIN N14 IOSTANDARD LVCMOS33 } [get_ports {LED[3]}]
set_property -dict { PACKAGE_PIN R18 IOSTANDARD LVCMOS33 } [get_ports {LED[4]}]
set_property -dict { PACKAGE_PIN V17 IOSTANDARD LVCMOS33 } [get_ports {LED[5]}]
set_property -dict { PACKAGE_PIN U17 IOSTANDARD LVCMOS33 } [get_ports {LED[6]}]
set_property -dict { PACKAGE_PIN U16 IOSTANDARD LVCMOS33 } [get_ports {LED[7]}]
set_property -dict { PACKAGE_PIN V16 IOSTANDARD LVCMOS33 } [get_ports {LED[8]}]
set_property -dict { PACKAGE_PIN T15 IOSTANDARD LVCMOS33 } [get_ports {LED[9]}]
set_property -dict { PACKAGE_PIN U14 IOSTANDARD LVCMOS33 } [get_ports {LED[10]}]
set_property -dict { PACKAGE_PIN T16 IOSTANDARD LVCMOS33 } [get_ports {LED[11]}]
set_property -dict { PACKAGE_PIN V15 IOSTANDARD LVCMOS33 } [get_ports {LED[12]}]
set_property -dict { PACKAGE_PIN V14 IOSTANDARD LVCMOS33 } [get_ports {LED[13]}]
set_property -dict { PACKAGE_PIN V12 IOSTANDARD LVCMOS33 } [get_ports {LED[14]}]
set_property -dict { PACKAGE_PIN V11 IOSTANDARD LVCMOS33 } [get_ports {LED[15]}]
set_property -dict { PACKAGE_PIN T10 IOSTANDARD LVCMOS33 } [get_ports CA]
set_property -dict { PACKAGE_PIN R10 IOSTANDARD LVCMOS33 } [get_ports CB]
set_property -dict { PACKAGE_PIN K16 IOSTANDARD LVCMOS33 } [get_ports CC]
set_property -dict { PACKAGE_PIN K13 IOSTANDARD LVCMOS33 } [get_ports CD]
set_property -dict { PACKAGE_PIN P15 IOSTANDARD LVCMOS33 } [get_ports CE]
set_property -dict { PACKAGE_PIN T11 IOSTANDARD LVCMOS33 } [get_ports CF]
set_property -dict { PACKAGE_PIN L18 IOSTANDARD LVCMOS33 } [get_ports CG]
set_property -dict { PACKAGE_PIN H15 IOSTANDARD LVCMOS33 } [get_ports DP]
set_property -dict { PACKAGE_PIN J17 IOSTANDARD LVCMOS33 } [get_ports {AN[0]}]
set_property -dict { PACKAGE_PIN J18 IOSTANDARD LVCMOS33 } [get_ports {AN[1]}]
set_property -dict { PACKAGE_PIN T9  IOSTANDARD LVCMOS33 } [get_ports {AN[2]}]
set_property -dict { PACKAGE_PIN J14 IOSTANDARD LVCMOS33 } [get_ports {AN[3]}]
set_property -dict { PACKAGE_PIN P14 IOSTANDARD LVCMOS33 } [get_ports {AN[4]}]
set_property -dict { PACKAGE_PIN T14 IOSTANDARD LVCMOS33 } [get_ports {AN[5]}]
set_property -dict { PACKAGE_PIN K2  IOSTANDARD LVCMOS33 } [get_ports {AN[6]}]
set_property -dict { PACKAGE_PIN U13 IOSTANDARD LVCMOS33 } [get_ports {AN[7]}]
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_false_path -from [get_ports {CPU_RESETN SW[*]}]
set_false_path -to   [get_ports {LED[*] CA CB CC CD CE CF CG DP AN[*] VGA_R[*] VGA_G[*] VGA_B[*] VGA_HS VGA_VS}]

## VGA (12-bit resistor DAC), as spectro/constraints/nexys_a7_spec.xdc. The pins come straight
## from flip-flops; a monitor doesn't care about a few ns, so they aren't timed.
set_property -dict { PACKAGE_PIN A3  IOSTANDARD LVCMOS33 } [get_ports {VGA_R[0]}]
set_property -dict { PACKAGE_PIN B4  IOSTANDARD LVCMOS33 } [get_ports {VGA_R[1]}]
set_property -dict { PACKAGE_PIN C5  IOSTANDARD LVCMOS33 } [get_ports {VGA_R[2]}]
set_property -dict { PACKAGE_PIN A4  IOSTANDARD LVCMOS33 } [get_ports {VGA_R[3]}]
set_property -dict { PACKAGE_PIN C6  IOSTANDARD LVCMOS33 } [get_ports {VGA_G[0]}]
set_property -dict { PACKAGE_PIN A5  IOSTANDARD LVCMOS33 } [get_ports {VGA_G[1]}]
set_property -dict { PACKAGE_PIN B6  IOSTANDARD LVCMOS33 } [get_ports {VGA_G[2]}]
set_property -dict { PACKAGE_PIN A6  IOSTANDARD LVCMOS33 } [get_ports {VGA_G[3]}]
set_property -dict { PACKAGE_PIN B7  IOSTANDARD LVCMOS33 } [get_ports {VGA_B[0]}]
set_property -dict { PACKAGE_PIN C7  IOSTANDARD LVCMOS33 } [get_ports {VGA_B[1]}]
set_property -dict { PACKAGE_PIN D7  IOSTANDARD LVCMOS33 } [get_ports {VGA_B[2]}]
set_property -dict { PACKAGE_PIN D8  IOSTANDARD LVCMOS33 } [get_ports {VGA_B[3]}]
set_property -dict { PACKAGE_PIN B11 IOSTANDARD LVCMOS33 } [get_ports VGA_HS]
set_property -dict { PACKAGE_PIN B12 IOSTANDARD LVCMOS33 } [get_ports VGA_VS]

## LAN8720A RMII. Pins from the Digilent master XDC.
set_property -dict { PACKAGE_PIN C9  IOSTANDARD LVCMOS33 } [get_ports ETH_MDC]
set_property -dict { PACKAGE_PIN A9  IOSTANDARD LVCMOS33 } [get_ports ETH_MDIO]
set_property -dict { PACKAGE_PIN B3  IOSTANDARD LVCMOS33 } [get_ports ETH_RSTN]
set_property -dict { PACKAGE_PIN D9  IOSTANDARD LVCMOS33 } [get_ports ETH_CRSDV]
set_property -dict { PACKAGE_PIN C11 IOSTANDARD LVCMOS33 } [get_ports {ETH_RXD[0]}]
set_property -dict { PACKAGE_PIN D10 IOSTANDARD LVCMOS33 } [get_ports {ETH_RXD[1]}]
set_property -dict { PACKAGE_PIN B9  IOSTANDARD LVCMOS33 } [get_ports ETH_TXEN]
set_property -dict { PACKAGE_PIN A10 IOSTANDARD LVCMOS33 } [get_ports {ETH_TXD[0]}]
set_property -dict { PACKAGE_PIN A8  IOSTANDARD LVCMOS33 } [get_ports {ETH_TXD[1]}]
set_property -dict { PACKAGE_PIN D5  IOSTANDARD LVCMOS33 } [get_ports ETH_REFCLK]

## RMII data timed against the forwarded REF_CLK (ODDR u_ref_pin, MMCM CLKOUT2 at 306 deg).
## LAN8720A REF_CLK-in mode: RXD/CRS_DV valid 3..14 ns after REF_CLK rises; TXD/TXEN need
## 4 ns setup and 1.5 ns hold. Board traces (<0.5 ns, matched) are folded into those margins.
create_generated_clock -name eth_refclk_pin -source [get_pins u_ref_pin/C] -multiply_by 1 [get_ports ETH_REFCLK]
set_input_delay  -clock eth_refclk_pin -max 14.0 [get_ports {ETH_CRSDV ETH_RXD[*]}]
set_input_delay  -clock eth_refclk_pin -min  3.0 [get_ports {ETH_CRSDV ETH_RXD[*]}]
set_output_delay -clock eth_refclk_pin -max  4.0 [get_ports {ETH_TXEN ETH_TXD[*]}]
set_output_delay -clock eth_refclk_pin -min -1.5 [get_ports {ETH_TXEN ETH_TXD[*]}]
## RX launched on REF_CLK at 17 ns is captured at 40 ns, not the eth_clk edge 3 ns after launch.
## Hold stays on that 20 ns edge (no -hold 1): the next REF_CLK's data must not reach it.
## (Vivado's methodology check XDCH-1 flags the missing -hold 1; that is on purpose.)
set_multicycle_path -setup 2 -from [get_ports {ETH_CRSDV ETH_RXD[*]}]
## MDIO is released, MDC held low, and the PHY reset is a 1 ms pulse: none of them are timed
set_false_path -from [get_ports ETH_MDIO]
set_false_path -to   [get_ports {ETH_MDC ETH_MDIO ETH_RSTN}]

## The LAN8720A reads its mode and address straps from RXD0/RXD1/CRS_DV/RXER when ETH_RSTN
## rises. Keep Vivado from pulling unused pins down (RXER is one), which could override them.
set_property BITSTREAM.CONFIG.UNUSEDPIN PULLNONE [current_design]

## BTNC held: the 7-segment display shows the engine's clocks for the last frame; sampled
## through two flops
set_property -dict { PACKAGE_PIN N17 IOSTANDARD LVCMOS33 } [get_ports BTNC]
set_false_path -from [get_ports BTNC]

## The engine's 100 MHz (MMCM CLKOUT0) and the stack's 50 MHz (CLKOUT1) meet only in dn_udp's two
## FIFOs (Gray pointers through two-flop synchronizers, rtl/ddr/async_fifo.sv) and its Gray-coded
## counters. Those paths need no clock relation, only to arrive within a destination period
## (so a pointer's bits stay close together), as constraints/nexys_a7_ddr.xdc does for the MIG.
set eng_clk [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]]
set eth_clk [get_clocks -of_objects [get_pins u_mmcm/CLKOUT1]]
set_max_delay -datapath_only -from $eng_clk -to $eth_clk [get_property PERIOD $eth_clk]
set_max_delay -datapath_only -from $eth_clk -to $eng_clk [get_property PERIOD $eng_clk]
## A Gray pointer's bits must also arrive within one period of the clock that moves it, or the
## far side can catch two steps half done (a code that is neither): the 100 MHz pointers (rxf's
## read pointer, txf's write pointer) may change every 10 ns, which the 20 ns bound above doesn't
## keep apart. Bus skew holds every Gray bus to the 100 MHz period, as nexys_a7_ddr.xdc does.
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_udp/u_rxf/rg_reg[*]}] -to [get_cells -hier -filter {NAME =~ *u_udp/u_rxf/rg_w1_reg[*]}] [get_property PERIOD $eng_clk]
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_udp/u_rxf/wg_reg[*]}] -to [get_cells -hier -filter {NAME =~ *u_udp/u_rxf/wg_r1_reg[*]}] [get_property PERIOD $eng_clk]
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_udp/u_txf/wg_reg[*]}] -to [get_cells -hier -filter {NAME =~ *u_udp/u_txf/wg_r1_reg[*]}] [get_property PERIOD $eng_clk]
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_udp/u_txf/rg_reg[*]}] -to [get_cells -hier -filter {NAME =~ *u_udp/u_txf/rg_w1_reg[*]}] [get_property PERIOD $eng_clk]
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_udp/u_g*/g_reg[*]}] -to [get_cells -hier -filter {NAME =~ *u_udp/u_g*/g1_reg[*]}] [get_property PERIOD $eng_clk]
