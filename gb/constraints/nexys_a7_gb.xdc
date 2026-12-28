## Nexys A7-100T (xc7a100tcsg324-1) pins for nexys_a7_gb_top (handheld console). From the Digilent master XDC
## (github.com/Digilent/digilent-xdc, Nexys-A7-100T-Master.xdc), by way of modem/ and spectro/.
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
## 7-segment display (common anode: segments and anodes active low)
set_property -dict { PACKAGE_PIN J17 IOSTANDARD LVCMOS33 } [get_ports {AN[0]}]
set_property -dict { PACKAGE_PIN J18 IOSTANDARD LVCMOS33 } [get_ports {AN[1]}]
set_property -dict { PACKAGE_PIN T9  IOSTANDARD LVCMOS33 } [get_ports {AN[2]}]
set_property -dict { PACKAGE_PIN J14 IOSTANDARD LVCMOS33 } [get_ports {AN[3]}]
set_property -dict { PACKAGE_PIN P14 IOSTANDARD LVCMOS33 } [get_ports {AN[4]}]
set_property -dict { PACKAGE_PIN T14 IOSTANDARD LVCMOS33 } [get_ports {AN[5]}]
set_property -dict { PACKAGE_PIN K2  IOSTANDARD LVCMOS33 } [get_ports {AN[6]}]
set_property -dict { PACKAGE_PIN U13 IOSTANDARD LVCMOS33 } [get_ports {AN[7]}]
set_property -dict { PACKAGE_PIN T10 IOSTANDARD LVCMOS33 } [get_ports CA]
set_property -dict { PACKAGE_PIN R10 IOSTANDARD LVCMOS33 } [get_ports CB]
set_property -dict { PACKAGE_PIN K16 IOSTANDARD LVCMOS33 } [get_ports CC]
set_property -dict { PACKAGE_PIN K13 IOSTANDARD LVCMOS33 } [get_ports CD]
set_property -dict { PACKAGE_PIN P15 IOSTANDARD LVCMOS33 } [get_ports CE]
set_property -dict { PACKAGE_PIN T11 IOSTANDARD LVCMOS33 } [get_ports CF]
set_property -dict { PACKAGE_PIN L18 IOSTANDARD LVCMOS33 } [get_ports CG]
set_property -dict { PACKAGE_PIN H15 IOSTANDARD LVCMOS33 } [get_ports DP]
## USB HID host (PIC24) PS/2 emulation, open drain: the FPGA's pull-ups must be on
set_property -dict { PACKAGE_PIN F4  IOSTANDARD LVCMOS33 PULLUP true } [get_ports PS2_CLK]
set_property -dict { PACKAGE_PIN B2  IOSTANDARD LVCMOS33 PULLUP true } [get_ports PS2_DATA]
## Mono audio out (Digilent master XDC: AUD_PWM A11, AUD_SD D12). AUD_PWM is driven open drain.
set_property -dict { PACKAGE_PIN A11 IOSTANDARD LVCMOS33 } [get_ports AUD_PWM]
set_property -dict { PACKAGE_PIN D12 IOSTANDARD LVCMOS33 } [get_ports AUD_SD]
## VGA (12-bit resistor DAC), as spectro/constraints/nexys_a7_spec.xdc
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
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
## Buttons (Digilent master XDC) and the USB-UART (UART_TXD_IN is the PC's transmit, into the FPGA)
set_property -dict { PACKAGE_PIN N17 IOSTANDARD LVCMOS33 } [get_ports BTNC]
set_property -dict { PACKAGE_PIN M18 IOSTANDARD LVCMOS33 } [get_ports BTNU]
set_property -dict { PACKAGE_PIN P17 IOSTANDARD LVCMOS33 } [get_ports BTNL]
set_property -dict { PACKAGE_PIN M17 IOSTANDARD LVCMOS33 } [get_ports BTNR]
set_property -dict { PACKAGE_PIN P18 IOSTANDARD LVCMOS33 } [get_ports BTND]
set_property -dict { PACKAGE_PIN C4  IOSTANDARD LVCMOS33 } [get_ports UART_TXD_IN]
set_property -dict { PACKAGE_PIN D4  IOSTANDARD LVCMOS33 } [get_ports UART_RXD_OUT]
## Inputs are synchronized (2 flops) or quasi-static; outputs are slow next to the clock
## (LEDs, display, VGA at 25 MHz, UART at 1 Mbaud, audio bit stream at 1.56 MHz).
set_false_path -from [get_ports {CPU_RESETN SW[*] BTNC BTNU BTND BTNL BTNR PS2_CLK PS2_DATA UART_TXD_IN}]
set_false_path -to   [get_ports {LED[*] CA CB CC CD CE CF CG DP AN[*] AUD_PWM AUD_SD VGA_R[*] VGA_G[*] VGA_B[*] VGA_HS VGA_VS UART_RXD_OUT}]


# ---------------------------------------------------------------------------------------------
# The console runs on a clock enable: ce (nexys_a7_gb_top) is high for one 100 MHz clock in every
# 23 or 24 (4.194304 MHz on average). Every register inside u_gb loads only when ce is high, and
# its RAMs write only when mce (= ce on every 4th T-cycle) is high, so data launched at one ce
# edge isn't captured before the next one, at least 23 clocks later. The CPU's single-cycle
# M-cycle logic (~20 ns estimated) therefore gets 4 clocks here. Hold stays at the launch edge.
# The block RAM read registers do load every clock, from addresses that change only at ce: a
# read in the first clocks after a change may return garbage, but its result is next used at the
# following ce edge, ~19 clocks after the address settled; writes happen only at a ce edge.
# Not covered (and single cycle): ce itself, the loader writing the ROM, the joypad synchronizer
# (joy_s1), and every path out of the console into the video and audio blocks.
# Checked in simulation by dv/test_gb.py::test_board_ce: on a trace of the board top, no signal
# in u_gb or u_rom changes except at the edge where ce rises, the edge that samples it, or the
# next one (the block RAM read registers). A register stepping every clock fails that test.
# Source edges are therefore >= 20 clocks apart, so 4 clocks is safe for setup; hold is checked
# at the launch edge as for any single-cycle path.
set gb_seq [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ u_gb/* || NAME =~ u_rom/*) && NAME !~ *joy_s1*}]
set_multicycle_path 4 -setup -from $gb_seq -to $gb_seq
set_multicycle_path 3 -hold  -from $gb_seq -to $gb_seq

# ---------------------------------------------------------------------------------------------
# Logic analyzer (build with LA=1). Its stage-1 sample registers (s1, x1 in la_core) load only
# on a sample tick, which is ce here, so like the console's own registers they capture console
# signals at most once per T-cycle, >= 23 clocks after those changed: the same 4 clocks apply.
# The rest of the analyzer runs on this one clock, so it needs nothing else (la/constraints/la.xdc
# is for designs whose capture clock differs from the link clock). -quiet: absent when LA=0.
set la_s1 [get_cells -quiet -hier -filter {IS_SEQUENTIAL && (NAME =~ *u_la/u_core/s1_reg* || NAME =~ *u_la/u_core/x1_reg*)}]
if {[llength $la_s1]} {
    set_multicycle_path 4 -setup -from $gb_seq -to $la_s1
    set_multicycle_path 3 -hold  -from $gb_seq -to $la_s1
}
