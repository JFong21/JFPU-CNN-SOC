# Non-project Vivado build of the memcached key-value store bitstream for the Nexys A7-100T.
#
#   cd kvs
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#
# Outputs in kvs/build/: nexys_a7_kv.bit, utilization.rpt, utilization_hier.rpt, timing.rpt,
# drc.rpt, ram.rpt (how every memory was mapped), timing_summary.txt (one line: WNS / WHS).
# The logic and the RMII pins run at 50 MHz (20 ns), as in netstack/scripts/build.tcl; DDR2 is
# the Xilinx MIG (ui_clk 81.25 MHz) behind rtl/ddr/ddr_bridge.sv, generated once into the
# repository's build/ip by scripts/mig/mig_ddr2.tcl and added the way scripts/build.tcl does it:
# synthesis sees the MIG's stub, its out-of-context checkpoint is dropped into the black box.
# Vivado 2023.2, 2026-12-30 (commit 5854332): 50 MHz met (WNS +1.316 ns inside the MIG, WHS
# +0.032 ns), 12,457 LUT (MIG 3,389), 11,147 FF, 12 RAMB36, 0 DSP. Engine's worst path: kv_cmd's
# number value through a 64-bit compare to the flush time register's enable (+5.4 ns).
set part      xc7a100tcsg324-1
set top       nexys_a7_kv_top
set synth_xdc 0
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set kvs    [file normalize [file dirname [info script]]/..]
set repo   [file normalize $kvs/..]
set net    $repo/netstack
set outdir $kvs/build
file mkdir $outdir

# the stack's files that the top uses (TCP and PTP are off), the engine, the DDR2 bridge
foreach f {net_pkg.sv rmii_rx.sv rmii_tx.sv net_rx.sv net_engine.sv net_ram.sv net_stack.sv} {
    read_verilog -sv $net/rtl/$f
}
set fh [open $kvs/rtl/kvs.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $kvs/rtl/[string trim $f] }
}
close $fh
read_verilog -sv $repo/rtl/ddr/async_fifo.sv $repo/rtl/ddr/ddr_bridge.sv
read_verilog -sv $kvs/board/$top.sv

# the MIG (scripts/mig/mig_ddr2.tcl sets its own "root": keep ours apart)
set ::mig_part $part
source $repo/scripts/mig/mig_ddr2.tcl
set mig_base [file rootname [get_property IP_FILE [get_ips mig_ddr2]]]
set mig_xdc  [file dirname $mig_base]/mig_ddr2/user_design/constraints/mig_ddr2.xdc
remove_files [get_files -quiet $mig_base.xci]
read_verilog ${mig_base}_stub.v

# Synthesis with a clock constraint crashed Vivado 2023.2 on the MIG builds (scripts/build.tcl),
# so by default the XDC comes in after synthesis; -synth_xdc 1 tries it the other way.
set xdcs [list $kvs/constraints/nexys_a7_kv.xdc $repo/constraints/nexys_a7_ddr.xdc]
if {$synth_xdc} { read_xdc $xdcs }
synth_design -top $top -part $part

# the black box's output buffers out, the MIG's netlist in, its pin constraints at the top
# (the same steps and reasons as scripts/build.tcl)
set mig_cell [get_cells -hierarchical -filter {REF_NAME == mig_ddr2}]
foreach buf [get_cells -quiet -filter {REF_NAME == OBUF} -of [get_nets -of [get_ports ddr2_*]]] {
    set port_net [get_nets -of [get_pins $buf/O]]
    set mig_net  [get_nets -of [get_pins $buf/I]]
    set mig_pin  [get_pins -of $mig_net -filter {DIRECTION == OUT}]
    remove_cell $buf
    disconnect_net -net $mig_net -objects $mig_pin
    connect_net -hierarchical -net $port_net -objects $mig_pin
}
read_checkpoint -cell $mig_cell $mig_base.dcp
set fh [open $mig_xdc r]
set lines {}
foreach c [split [read $fh] "\n"] {
    if {[regexp {get_ports \{?([A-Za-z0-9_]+(\[[0-9]+\])?)\}?\]} $c -> port]
        && [llength [set p [get_ports -quiet -filter "NAME == $port"]]]
        && [get_property PACKAGE_PIN $p] eq ""} { lappend lines $c }
}
close $fh
set fh [open $outdir/mig_pins.xdc w]; puts $fh [join $lines "\n"]; close $fh
puts "MIG: [llength $lines] port constraints added at the top"
read_xdc $outdir/mig_pins.xdc
if {!$synth_xdc} { read_xdc $xdcs }
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt
catch {report_ram_utilization -detail -file $outdir/ram.rpt}

opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force $outdir/post_route.dcp

report_utilization -file $outdir/utilization.rpt
report_utilization -hierarchical -hierarchical_depth 4 -file $outdir/utilization_hier.rpt
report_timing_summary -max_paths 20 -file $outdir/timing.rpt
report_timing -from [all_inputs] -max_paths 5 -file $outdir/timing_rmii_in.rpt
report_timing -to [all_outputs] -max_paths 5 -file $outdir/timing_rmii_out.rpt
report_drc -file $outdir/drc.rpt
report_methodology -file $outdir/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns"
set fh [open $outdir/timing_summary.txt w]
puts $fh "kvs WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_kv.bit
puts "BITSTREAM: $outdir/nexys_a7_kv.bit"
