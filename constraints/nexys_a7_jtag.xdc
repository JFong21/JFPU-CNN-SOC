## RISC-V JTAG debug (soc_top DEBUG, docs/learn/36) on Pmod JA, for nexys_a7_top and
## nexys_a7_kws_top. Any OpenOCD JTAG adapter at 3.3 V (an FT232H/FT2232H breakout, a
## Digilent HS2, a J-Link): JA1 TCK, JA2 TMS, JA3 TDI, JA4 TDO, JA5 GND, JA6 VCC (3.3 V ref).
## The debug transport samples these pins with the system clock (rv32i_dtm), so they are
## plain asynchronous inputs: keep the adapter's TCK at or below clk/16 (6 MHz at 100 MHz: TDO changes ~3 clk after TCK falls;
## guide 36 uses 4 MHz). Pull-down on TCK and pull-up on TMS keep the TAP in reset
## with nothing plugged in.
set_property -dict { PACKAGE_PIN C17 IOSTANDARD LVCMOS33 PULLDOWN TRUE } [get_ports JA_TCK]
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS33 PULLUP   TRUE } [get_ports JA_TMS]
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS33 PULLUP   TRUE } [get_ports JA_TDI]
set_property -dict { PACKAGE_PIN G17 IOSTANDARD LVCMOS33 } [get_ports JA_TDO]
set_false_path -from [get_ports {JA_TCK JA_TMS JA_TDI}]
set_false_path -to   [get_ports JA_TDO]
## the debug transport's synchronizer flops on these pins (rv32i_dtm in the core: tck_s, tms_s,
## tdi_s): keep each chain's flops together, as RTL ASYNC_REG would (the core repo is untouched)
set_property ASYNC_REG TRUE [get_cells -quiet -hier -filter {NAME =~ *u_dtm/tck_s_reg* || NAME =~ *u_dtm/tms_s_reg* || NAME =~ *u_dtm/tdi_s_reg*}]
