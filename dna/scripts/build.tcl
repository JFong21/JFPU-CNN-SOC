# Non-project Vivado build of the DNA search engine bitstream for the Nexys A7-100T.
#
#   cd dna
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#
# Outputs in dna/build/: nexys_a7_dn.bit, utilization.rpt, timing.rpt, drc.rpt,
# bus_skew.rpt (the Gray pointers across the clocks), timing_summary.txt (one line: WNS / WHS). The stack and the RMII pins run at 50 MHz, as in
# netstack/scripts/build.tcl (same RMII constraints); the engine and VGA at 100 MHz.
# The font and screen tables are dna/rtl/dn_font.svh and dn_screen.svh (include path rtl).
set part      xc7a100tcsg324-1
set top       nexys_a7_dn_top
set synth_xdc 1
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set net    [file normalize $root/../netstack]
set outdir $root/build
file mkdir $outdir

# the stack's files that the top uses (TCP and PTP are off), the clock-crossing FIFO, the core (dna.f)
foreach f {net_pkg.sv rmii_rx.sv rmii_tx.sv net_rx.sv net_engine.sv net_ram.sv net_stack.sv} {
    read_verilog -sv $net/rtl/$f
}
read_verilog -sv $root/../rtl/ddr/async_fifo.sv
set fh [open $root/rtl/dna.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $root/rtl/[string trim $f] }
}
close $fh
# the Ethernet side and the two clock crossings
read_verilog -sv $root/rtl/dn_udp.sv
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_dn.xdc
if {$synth_xdc} { read_xdc $xdc }
synth_design -top $top -part $part -include_dirs [list $root/rtl]
if {!$synth_xdc} { read_xdc $xdc }
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt

opt_design
place_design
phys_opt_design
route_design
# a post-route pass when a few picoseconds are missing (it only runs when setup fails)
if {[get_property SLACK [get_timing_paths -delay_type max]] < 0} { phys_opt_design }
write_checkpoint -force $outdir/post_route.dcp

report_utilization -file $outdir/utilization.rpt
report_utilization -hierarchical -hierarchical_depth 4 -file $outdir/utilization_hier.rpt
report_timing_summary -max_paths 20 -file $outdir/timing.rpt
report_timing -from [all_inputs] -max_paths 5 -file $outdir/timing_rmii_in.rpt
report_timing -to [all_outputs] -max_paths 5 -file $outdir/timing_rmii_out.rpt
report_timing -from [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]] -to [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]] -max_paths 10 -file $outdir/timing_engine.rpt
report_bus_skew -file $outdir/bus_skew.rpt
report_drc -file $outdir/drc.rpt
report_methodology -file $outdir/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns"
set fh [open $outdir/timing_summary.txt w]
puts $fh "dna WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_dn.bit
