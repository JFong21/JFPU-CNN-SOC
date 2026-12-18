# Non-project Vivado build of the UDP/IP stack bitstream for the Nexys A7-100T.
#
#   cd netstack
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#
# Outputs in netstack/build/: nexys_a7_net.bit, utilization.rpt, timing.rpt, drc.rpt,
# timing_summary.txt (one line: WNS / WHS). Everything is clocked at 50 MHz (20 ns), so the
# only tight paths are the RMII pins, which nexys_a7_net.xdc times against the PHY's REF_CLK.
set part      xc7a100tcsg324-1
set top       nexys_a7_net_top
set synth_xdc 1
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set outdir $root/build
file mkdir $outdir

set fh [open $root/rtl/net.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $root/$f }
}
close $fh
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_net.xdc
if {$synth_xdc} { read_xdc $xdc }
synth_design -top $top -part $part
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
report_drc -file $outdir/drc.rpt
report_methodology -file $outdir/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns"
set fh [open $outdir/timing_summary.txt w]
puts $fh "netstack WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_net.bit
