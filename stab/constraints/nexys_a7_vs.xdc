## Nexys A7-100T (xc7a100tcsg324-1) pins for stab/board/nexys_a7_vs_top: netstack's board
## constraints (netstack/constraints/nexys_a7_net.xdc, same clocking and RMII timing) + VGA,
## BTNU and the OV7670 camera on Pmods JC/JD (as jpeg/constraints/nexys_a7_jpeg.xdc).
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

## BTNU: the video source (Ethernet / camera), sampled through flops
set_property -dict { PACKAGE_PIN M18 IOSTANDARD LVCMOS33 } [get_ports BTNU]
set_false_path -from [get_ports BTNU]

## OV7670: pixel data on JC (pins 1-4, 7-10 = D0..D7)
set_property -dict { PACKAGE_PIN K1  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[0]}]
set_property -dict { PACKAGE_PIN F6  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[1]}]
set_property -dict { PACKAGE_PIN J2  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[2]}]
set_property -dict { PACKAGE_PIN G6  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[3]}]
set_property -dict { PACKAGE_PIN E7  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[4]}]
set_property -dict { PACKAGE_PIN J3  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[5]}]
set_property -dict { PACKAGE_PIN J4  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[6]}]
set_property -dict { PACKAGE_PIN E6  IOSTANDARD LVCMOS33 } [get_ports {CAM_D[7]}]
## control on JD: 1 PCLK, 2 HREF, 3 VSYNC, 4 XCLK, 7 SIOC, 8 SIOD, 9 RESET, 10 PWDN
set_property -dict { PACKAGE_PIN H4  IOSTANDARD LVCMOS33 } [get_ports CAM_PCLK]
set_property -dict { PACKAGE_PIN H1  IOSTANDARD LVCMOS33 } [get_ports CAM_HREF]
set_property -dict { PACKAGE_PIN G1  IOSTANDARD LVCMOS33 } [get_ports CAM_VSYNC]
set_property -dict { PACKAGE_PIN G3  IOSTANDARD LVCMOS33 } [get_ports CAM_XCLK]
set_property -dict { PACKAGE_PIN H2  IOSTANDARD LVCMOS33 PULLUP TRUE } [get_ports CAM_SIOC]
set_property -dict { PACKAGE_PIN G4  IOSTANDARD LVCMOS33 PULLUP TRUE } [get_ports CAM_SIOD]
set_property -dict { PACKAGE_PIN G2  IOSTANDARD LVCMOS33 } [get_ports CAM_RESET]
set_property -dict { PACKAGE_PIN F3  IOSTANDARD LVCMOS33 } [get_ports CAM_PWDN]
## The camera's pins are sampled on eth_clk through two flops (jpeg_cam.sv), not clocked by
## PCLK, so they have no timing relationship to constrain. XCLK is a free-running 25 MHz clock
## to the sensor whose phase doesn't matter; SCCB, reset and power-down are paced by counters.
set_false_path -from [get_ports {CAM_D[*] CAM_PCLK CAM_HREF CAM_VSYNC CAM_SIOD}]
set_false_path -to   [get_ports {CAM_XCLK CAM_SIOC CAM_SIOD CAM_RESET CAM_PWDN}]
