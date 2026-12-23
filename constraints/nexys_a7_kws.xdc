## Keyword-spotting build (board/nexys_a7_kws_top.sv): the board's own PDM microphone
## (Digilent master XDC: M_CLK, M_DATA, M_LRSEL). Added to constraints/nexys_a7.xdc by
## scripts/build.tcl -top nexys_a7_kws_top.
set_property -dict { PACKAGE_PIN J5  IOSTANDARD LVCMOS33 } [get_ports M_CLK]
set_property -dict { PACKAGE_PIN H5  IOSTANDARD LVCMOS33 } [get_ports M_DATA]
set_property -dict { PACKAGE_PIN F5  IOSTANDARD LVCMOS33 } [get_ports M_LRSEL]

## M_DATA answers a clock we made from a counter (pdm_rx), through two pads and the mic; it goes
## through a 2-flop synchronizer and is sampled 150 ns into each half: no I/O timing to meet.
## M_CLK comes straight from a flop; M_LRSEL is a constant.
set_false_path -from [get_ports M_DATA]
set_false_path -to   [get_ports {M_CLK M_LRSEL}]
