## Clock-crossing constraints for the logic analyzer (la.sv) when its capture clock (clk_s) and
## link clock (clk_h) differ. Read it after the design's own clocks are defined, e.g.
##   read_xdc la/constraints/la.xdc        (scoped to every instance named u_la)
## Why each crossing is safe is in la/rtl/la_core.sv: the toggles go through two-flop
## synchronizers (ASYNC_REG), the configuration and the results are static whenever the other
## side reads them, and the ring is a two-clock block RAM. Not yet run through Vivado.
##
## Toggles: keep the wire short (one capture-clock period is plenty; 10 ns at 100 MHz).
set_max_delay -datapath_only 10.0 \
    -from [get_cells -quiet -hier -filter {NAME =~ *u_la/u_link/*_t_reg}] \
    -to   [get_cells -quiet -hier -filter {NAME =~ *u_la/u_core/*_s_reg[0]}]
set_max_delay -datapath_only 10.0 \
    -from [get_cells -quiet -hier -filter {NAME =~ *u_la/u_core/*_t_reg}] \
    -to   [get_cells -quiet -hier -filter {NAME =~ *u_la/u_link/*_s_reg[0]}]
## Configuration: written only while no capture runs, and at least one UART byte (10 us at
## 1 Mbaud) before the arm that starts the capture using it, so it is static when read.
set_false_path \
    -from [get_cells -quiet -hier -filter {NAME =~ *u_la/u_link/cfg_* || NAME =~ *u_la/u_link/r_*_reg*}] \
    -to   [get_cells -quiet -hier -filter {NAME =~ *u_la/u_core/*}]
## Results: written one capture clock before done_t moves, and read by la_link from the clock
## its done synchronizer sees that. Their wires must not be much slower than done_t's, so they
## get the same bound rather than a false path (static while read, but only by that margin).
set_max_delay -datapath_only 10.0 \
    -from [get_cells -quiet -hier -filter {NAME =~ *u_la/u_core/res_*}] \
    -to   [get_cells -quiet -hier -filter {NAME =~ *u_la/u_link/*}]
## Reset synchronizers (la.sv: asynchronous assert, synchronous release)
set_false_path -to [get_pins -quiet -hier -filter {NAME =~ *u_la/rs_*_reg*/CLR || NAME =~ *u_la/rs_*_reg*/PRE}]
