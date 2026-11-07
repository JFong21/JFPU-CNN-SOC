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

## shortcut: the RMII data pins go through IOB flops, whose pad timing is fixed, so these aren't
## constrained against the forwarded clock; add set_input/output_delay if the link proves marginal
set_false_path -from [get_ports {ETH_CRSDV ETH_RXD[*] ETH_MDIO}]
set_false_path -to   [get_ports {ETH_TXEN ETH_TXD[*] ETH_MDC ETH_MDIO ETH_RSTN ETH_REFCLK}]
