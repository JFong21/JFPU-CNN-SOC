## Nexys A7-100T: VGA port, OV7670 camera on Pmods JC/JD, alarm on JB pin 1, for nexys_a7_det_top.
## Pins from the Digilent Nexys A7 master XDC.

## VGA (12-bit resistor DAC on the board)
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

## alarm: JB pin 1
set_property -dict { PACKAGE_PIN D14 IOSTANDARD LVCMOS33 } [get_ports ALARM]

## The camera's pins are sampled on eth_clk through two flops (cam_dvp.sv), not clocked by PCLK,
## so they have no timing relationship to constrain. The VGA pins drive a resistor DAC and a
## monitor that locks to HSYNC/VSYNC: nanoseconds of skew don't matter. SCCB, reset and the
## alarm are firmware-paced.
set_false_path -from [get_ports {CAM_D[*] CAM_PCLK CAM_HREF CAM_VSYNC CAM_SIOD}]
set_false_path -to   [get_ports {VGA_R[*] VGA_G[*] VGA_B[*] VGA_HS VGA_VS}]
set_false_path -to   [get_ports {CAM_XCLK CAM_SIOC CAM_SIOD CAM_RESET CAM_PWDN ALARM}]
