## microSD slot of the Nexys A7 (SD=1 builds, sd/rtl/sd_spi.sv, guide 44), SPI mode:
##   SD_SCK = SCK, SD_CMD = MOSI, SD_DAT0 = MISO, SD_DAT3 = CS (active low), DAT1/DAT2 unused
##   (held high), SD_RESET low = slot powered (sd_pwr_n), SD_CD low = card in.
## Pins from the Nexys A7 reference manual / master XDC. First used by nexys_a7_xv6_top (guide 67).
set_property -dict { PACKAGE_PIN E2 IOSTANDARD LVCMOS33 } [get_ports sd_pwr_n]
set_property -dict { PACKAGE_PIN A1 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_cd_n]
set_property -dict { PACKAGE_PIN B1 IOSTANDARD LVCMOS33 } [get_ports sd_sck]
set_property -dict { PACKAGE_PIN C1 IOSTANDARD LVCMOS33 } [get_ports sd_mosi]
set_property -dict { PACKAGE_PIN C2 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_miso]
set_property -dict { PACKAGE_PIN D2 IOSTANDARD LVCMOS33 } [get_ports sd_cs_n]
set_property -dict { PACKAGE_PIN E1 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_dat1]
set_property -dict { PACKAGE_PIN F1 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_dat2]
## SCK is at most clk/4 (sd_spi CLKDIV >= 1: 12.5 MHz at a 50 MHz SoC clock, 25 MHz at 100) and
## every pin goes through a flop (sck_q, mosi_q, cs_q, miso_q). The card changes MISO after SCK
## falls; sd_spi samples it into miso_q one clk before the next internal falling edge, i.e. 3 clks
## (>= 30 ns at 100 MHz, 60 ns at 50) after the one that launched it: the SCK pad, the card's
## output delay (14 ns at most, default speed) and the MISO pad fit with room, and the next bit
## can't arrive before that sample (it waits for the next falling edge to leave the FPGA).
## Card detect and power are static.
set_false_path -to   [get_ports {sd_sck sd_cs_n sd_mosi sd_pwr_n}]
set_false_path -from [get_ports {sd_miso sd_cd_n sd_dat1 sd_dat2}]
