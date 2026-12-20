# Sound-tracking pan head on the detector build (board/nexys_a7_det_top.sv):
# eight PDM mics on Pmod JA, wired as in beamformer/ (docs/learn/18), the pan servo on Pmod JB pin 2,
# the stepper driver (STEP/DIR/EN) on JB pins 3/4/7 and its home switch on JB pin 8 (docs/learn/19).
# The servo's own 5 V supply is separate; only its signal and ground go to the board.
set_property -dict { PACKAGE_PIN C17 IOSTANDARD LVCMOS33 } [get_ports PDM_CLK0]
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS33 } [get_ports {PDM_DAT[0]}]
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS33 } [get_ports {PDM_DAT[1]}]
set_property -dict { PACKAGE_PIN D17 IOSTANDARD LVCMOS33 } [get_ports PDM_CLK1]
set_property -dict { PACKAGE_PIN E17 IOSTANDARD LVCMOS33 } [get_ports {PDM_DAT[2]}]
set_property -dict { PACKAGE_PIN F18 IOSTANDARD LVCMOS33 } [get_ports {PDM_DAT[3]}]
set_property PULLDOWN TRUE [get_ports {PDM_DAT[*]}]
set_false_path -from [get_ports {PDM_DAT[*]}]
set_false_path -to   [get_ports {PDM_CLK0 PDM_CLK1}]
set_property -dict { PACKAGE_PIN F16 IOSTANDARD LVCMOS33 } [get_ports SERVO]
set_false_path -to [get_ports SERVO]
set_property -dict { PACKAGE_PIN G16 IOSTANDARD LVCMOS33 } [get_ports STP_STEP]
set_property -dict { PACKAGE_PIN H14 IOSTANDARD LVCMOS33 } [get_ports STP_DIR]
set_property -dict { PACKAGE_PIN E16 IOSTANDARD LVCMOS33 } [get_ports STP_EN_N]
set_property -dict { PACKAGE_PIN F13 IOSTANDARD LVCMOS33 } [get_ports STP_HOME]
# A hall switch (DRV5032 / open-collector A3144-style) pulls its output low at the magnet;
# STP_CTRL[3] (reset 1) says the switch is active low. Pulled up, so a missing sensor reads
# "not home" and homing fails instead of passing.
set_property PULLUP TRUE [get_ports STP_HOME]
set_false_path -from [get_ports STP_HOME]
set_false_path -to   [get_ports {STP_STEP STP_DIR STP_EN_N}]
