# Sound-tracking pan head on the detector build (board/nexys_a7_det_top.sv):
# eight PDM mics on Pmod JA, wired as in beamformer/ (docs/learn/18), the pan servo on Pmod JB pin 2.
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
