# Search-and-rescue payload on the detector build (board/nexys_a7_det_top.sv, rtl/sar_io.sv),
# on Pmod JXADC used as ordinary 3.3 V digital pins (the XADC isn't used):
#   JXADC 1  LEP_SCK    Lepton breakout SPI clock     JXADC 7   LEP_MISO  Lepton breakout MISO
#   JXADC 2  LEP_CS_N   Lepton breakout CS            JXADC 8   MAV_RX    from the flight controller's TELEM TX
#   JXADC 3  MAV_TX     to the flight controller's TELEM RX
#   JXADC 4  DROP_PWM   release servo signal          JXADC 9   STROBE    to a MOSFET / LED driver
#                                                     JXADC 10  SIREN     to a small audio amplifier
# Everything is slow (SPI 12.5 MHz, UART 115200, servo 50 Hz), so no timing on these pins matters
# beyond the clock that makes them. The Lepton's I2C control port isn't used: the 3.5 powers up
# radiometric with TLinear on, which is what rtl/thermal_stats.sv and fw/sarcore.h expect.
set_property -dict { PACKAGE_PIN A13 IOSTANDARD LVCMOS33 } [get_ports LEP_SCK]
set_property -dict { PACKAGE_PIN A15 IOSTANDARD LVCMOS33 } [get_ports LEP_CS_N]
set_property -dict { PACKAGE_PIN B16 IOSTANDARD LVCMOS33 } [get_ports MAV_TX]
set_property -dict { PACKAGE_PIN B18 IOSTANDARD LVCMOS33 } [get_ports DROP_PWM]
set_property -dict { PACKAGE_PIN A14 IOSTANDARD LVCMOS33 } [get_ports LEP_MISO]
set_property -dict { PACKAGE_PIN A16 IOSTANDARD LVCMOS33 } [get_ports MAV_RX]
set_property -dict { PACKAGE_PIN B17 IOSTANDARD LVCMOS33 } [get_ports STROBE]
set_property -dict { PACKAGE_PIN A18 IOSTANDARD LVCMOS33 } [get_ports SIREN]
# an unplugged flight controller reads as an idle line, not a break
set_property PULLUP TRUE [get_ports MAV_RX]
set_false_path -from [get_ports {LEP_MISO MAV_RX}]
set_false_path -to   [get_ports {LEP_SCK LEP_CS_N MAV_TX DROP_PWM STROBE SIREN}]
