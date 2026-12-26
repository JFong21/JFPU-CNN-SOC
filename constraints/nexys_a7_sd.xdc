## microSD slot of the Nexys A7 (SD=1 builds, sd/rtl/sd_spi.sv, guide 44), SPI mode:
##   SD_SCK = SCK, SD_CMD = MOSI, SD_DAT0 = MISO, SD_DAT3 = CS (active low), DAT1/DAT2 unused
##   (held high), SD_RESET low = slot powered (sd_pwr_n), SD_CD low = card in.
## Pins from the Nexys A7 reference manual / master XDC. Not built in Vivado yet.
set_property -dict { PACKAGE_PIN E2 IOSTANDARD LVCMOS33 } [get_ports sd_pwr_n]
set_property -dict { PACKAGE_PIN A1 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_cd_n]
set_property -dict { PACKAGE_PIN B1 IOSTANDARD LVCMOS33 } [get_ports sd_sck]
set_property -dict { PACKAGE_PIN C1 IOSTANDARD LVCMOS33 } [get_ports sd_mosi]
set_property -dict { PACKAGE_PIN C2 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_miso]
set_property -dict { PACKAGE_PIN D2 IOSTANDARD LVCMOS33 } [get_ports sd_cs_n]
set_property -dict { PACKAGE_PIN E1 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_dat1]
set_property -dict { PACKAGE_PIN F1 IOSTANDARD LVCMOS33 PULLUP true } [get_ports sd_dat2]
