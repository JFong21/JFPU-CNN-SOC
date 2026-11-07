## Nexys A7-100T LAN8720 RMII, added for nexys_a7_det_top. Pins from the Digilent master XDC.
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

## RMII data timed against the forwarded REF_CLK (ODDR u_ref_pin, 45 deg after eth_clk).
## LAN8720A REF_CLK-in mode: RXD/CRS_DV valid 3..14 ns after REF_CLK rises; TXD/TXEN need
## 4 ns setup and 1.5 ns hold. Board traces (<0.5 ns, matched) are folded into those margins.
create_generated_clock -name eth_refclk_pin -source [get_pins u_ref_pin/C] -multiply_by 1 [get_ports ETH_REFCLK]
set_input_delay  -clock eth_refclk_pin -max 14.0 [get_ports {ETH_CRSDV ETH_RXD[*]}]
set_input_delay  -clock eth_refclk_pin -min  3.0 [get_ports {ETH_CRSDV ETH_RXD[*]}]
set_output_delay -clock eth_refclk_pin -max  4.0 [get_ports {ETH_TXEN ETH_TXD[*]}]
set_output_delay -clock eth_refclk_pin -min -1.5 [get_ports {ETH_TXEN ETH_TXD[*]}]
## TX launches on eth_clk at 0 ns; the PHY samples it on the REF_CLK edge a full cycle later
## (22.5 ns), not the one 2.5 ns after launch, so it gets one extra cycle and hold stays on 2.5 ns.
set_multicycle_path -setup 2 -to [get_ports {ETH_TXEN ETH_TXD[*]}]
set_multicycle_path -hold  1 -to [get_ports {ETH_TXEN ETH_TXD[*]}]
## MDIO/MDC/reset are kHz-rate and handshake in firmware
set_false_path -from [get_ports ETH_MDIO]
set_false_path -to   [get_ports {ETH_MDC ETH_MDIO ETH_RSTN}]
