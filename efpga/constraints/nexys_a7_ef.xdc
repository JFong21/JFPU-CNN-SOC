## Nexys A7-100T (xc7a100tcsg324-1) pins for nexys_a7_ef_top (the FPGA inside the FPGA). From the
## Digilent master XDC, by way of constraints/nexys_a7.xdc.
set_property -dict { PACKAGE_PIN E3  IOSTANDARD LVCMOS33 } [get_ports CLK100MHZ]
create_clock -name sys_clk -period 10.000 [get_ports CLK100MHZ]
set_property -dict { PACKAGE_PIN C12 IOSTANDARD LVCMOS33 } [get_ports CPU_RESETN]
set_property -dict { PACKAGE_PIN N17 IOSTANDARD LVCMOS33 } [get_ports BTNC]
set_property -dict { PACKAGE_PIN M18 IOSTANDARD LVCMOS33 } [get_ports BTNU]
set_property -dict { PACKAGE_PIN P17 IOSTANDARD LVCMOS33 } [get_ports BTNL]
set_property -dict { PACKAGE_PIN M17 IOSTANDARD LVCMOS33 } [get_ports BTNR]
set_property -dict { PACKAGE_PIN P18 IOSTANDARD LVCMOS33 } [get_ports BTND]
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
set_property -dict { PACKAGE_PIN C4  IOSTANDARD LVCMOS33 } [get_ports UART_TXD_IN]
set_property -dict { PACKAGE_PIN D4  IOSTANDARD LVCMOS33 } [get_ports UART_RXD_OUT]
## LED16: green = configured (DONE), red = the last bitstream was refused
set_property -dict { PACKAGE_PIN M16 IOSTANDARD LVCMOS33 } [get_ports LED16_G]
set_property -dict { PACKAGE_PIN N15 IOSTANDARD LVCMOS33 } [get_ports LED16_R]

set_false_path -from [get_ports {CPU_RESETN SW[*] BTNC BTNU BTNL BTNR BTND UART_TXD_IN}]
set_false_path -to   [get_ports {LED[*] LED16_G LED16_R CA CB CC CD CE CF CG DP AN[*] UART_RXD_OUT}]

## ---------------------------------------------------------------------------------------------
## The fabric. Its routing is made of muxes whose selects come from the configuration, so the
## netlist Vivado sees is full of combinational loops (a wire mux can select a wire that, through
## other muxes, leads back to itself). Only the bitstream decides which paths exist, and Vivado
## never sees the bitstream: it cannot time a design inside the fabric. The fabric's own flow
## does that (efpga/flow/sta.py, with delays fitted to scripts/fabric_sta.tcl runs) and chooses the loader's
## clock divider, which is never below 4 (ef_loader DIV_MIN). So here:
##  - every path that starts and ends at a fabric clock edge is not setup-timed here: the BLE
##    flip-flops (g_ble[*].q) and the input register in_q load only when ce is high, once every
##    div clocks, and the fabric's flow picks div from its own timing of the loaded design (ghigh
##    too: after it falls the loader waits SETTLE clocks before the divider starts). A 4-clock
##    multicycle was tried: through the unbroken mux graph Vivado finds 5,600-LUT paths (-3,600 ns)
##    that no bitstream can make, and phys_opt_design crashed chasing them. Hold stays timed at
##    the default edge, which holds for any div. So this run's WNS says nothing about a design
##    loaded into the fabric: scripts/fabric_sta.tcl times one bitstream with Vivado's delays;
##  - the configuration chain only changes while the design is held (gsr) and every wire is held
##    at 0 (ghigh), so paths from it into the design are false (the chain to itself is timed);
##  - the pins' output registers sample the pads every clock (and hold while ghigh is high, during
##    readback) but only drive LEDs and the display: a transition caught a few nanoseconds early
##    or late is invisible.
## Vivado still breaks the loops somewhere to time what remains, and warns about them
## (scripts/build.tcl downgrades the loop DRC to a warning).
## XDC accepts only a few Tcl commands (set, list, expr, ...; not concat, if or llength: Vivado
## drops such a line with [Designutils 20-1307]), so the source and target sets that span several
## groups are one get_cells each, with the patterns of the groups or'ed together.
set fab_q   [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ u_fab/*g_ble*q_reg*}]
set fab_cfg [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ u_fab/cfg_reg*}]
set pin_out [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ LED_reg* || NAME =~ AN_reg* || NAME =~ CA_reg* || NAME =~ CB_reg* || NAME =~ CC_reg* || NAME =~ CD_reg* || NAME =~ CE_reg* || NAME =~ CF_reg* || NAME =~ CG_reg* || NAME =~ DP_reg*)}]
# fab_q + the input register in_q + u_loader/ghigh
set fab_src [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ u_fab/*g_ble*q_reg* || NAME =~ in_q_reg* || NAME =~ u_loader/ghigh_reg*)}]
# fab_q + pin_out
set cfg_dst [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ u_fab/*g_ble*q_reg* || NAME =~ LED_reg* || NAME =~ AN_reg* || NAME =~ CA_reg* || NAME =~ CB_reg* || NAME =~ CC_reg* || NAME =~ CD_reg* || NAME =~ CE_reg* || NAME =~ CF_reg* || NAME =~ CG_reg* || NAME =~ DP_reg*)}]
set_false_path -setup -from $fab_src -to $fab_q
set_false_path -from $fab_cfg -to $cfg_dst
set_false_path -from $fab_src -to $pin_out
