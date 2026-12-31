# Non-project Vivado build of the galaxy simulator bitstream for the Nexys A7-100T.
#
#   cd gx
#   mkdir build          (vivado opens the log before this script makes the folder)
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#   (options after -tclargs: -p <pipelines> (default 32), -synth_xdc 0|1, -part <part>)
#
# Outputs in gx/build/: nexys_a7_gx.bit, utilization.rpt, utilization_hier.rpt, timing.rpt, drc.rpt,
# timing_summary.txt (one line: WNS / WHS). Two clocks from one MMCM: 100 MHz (the simulator, VGA,
# keyboard) and 50 MHz (the RMII pins and netstack, with netstack/scripts/build.tcl's RMII
# constraints); Vivado times the paths between them (edge-aligned, related).
# The tables are gx/rtl/gx_tables.svh (include path).
set part      xc7a100tcsg324-1
set top       nexys_a7_gx_top
set synth_xdc 1
set pipes     32
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        -p         { set pipes     [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set net    [file normalize $root/../netstack]
set outdir $root/build
file mkdir $outdir

# the stack's files that the top uses (TCP and PTP are off), the keyboard receiver, then the
# simulator (gx.f) and its network side
foreach f {net_pkg.sv rmii_rx.sv rmii_tx.sv net_rx.sv net_engine.sv net_ram.sv net_stack.sv} {
    read_verilog -sv $net/rtl/$f
}
read_verilog -sv $root/../synth/rtl/sy_ps2.sv
set fh [open $root/rtl/gx.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $root/rtl/[string trim $f] }
}
close $fh
read_verilog -sv $root/rtl/gx_udp.sv
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_gx.xdc
if {$synth_xdc} { read_xdc $xdc }
synth_design -top $top -part $part -include_dirs [list $root/rtl] -generic P=$pipes
if {!$synth_xdc} { read_xdc $xdc }
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt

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
report_timing -from [get_clocks -of_objects [get_pins u_mmcm/CLKOUT1]] -to [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]] \
    -max_paths 5 -file $outdir/timing_50_to_100.rpt
report_timing -from [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]] -to [get_clocks -of_objects [get_pins u_mmcm/CLKOUT1]] \
    -max_paths 5 -file $outdir/timing_100_to_50.rpt
report_clock_interaction -file $outdir/clock_interaction.rpt
report_drc -file $outdir/drc.rpt
report_methodology -file $outdir/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns"
set fh [open $outdir/timing_summary.txt w]
puts $fh "gx P=$pipes WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_gx.bit
