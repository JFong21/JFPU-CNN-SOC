# Non-project Vivado build of the talking keyboard's bitstream for the Nexys A7-100T.
#
#   cd tts
#   vivado -mode batch -source scripts/build.tcl [-tclargs -synth_xdc 0]
#
# Outputs in tts/build/: post_route.dcp, utilization.rpt, timing.rpt,
# timing_summary.txt (one line with WNS/WHS), nexys_a7_tts.bit.
# The PS/2 receiver and the audio out are synth's (../synth/rtl). The ROM images (mem/*.hex) are read
# by $readmemh with plain file names, so synthesis runs with mem/ as the working directory.
# Not run yet (written without Vivado; see docs/learn/94).

set part      xc7a100tcsg324-1
set top       nexys_a7_tts_top
set synth_xdc 1
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set syroot [file normalize $root/../synth]
set outdir $root/build
file mkdir $outdir

read_verilog -sv $syroot/rtl/sy_pkg.sv
set fh [open $root/rtl/tt.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv [file normalize $root/rtl/$f] }
}
close $fh
read_verilog -sv $syroot/rtl/sy_ps2.sv
read_verilog -sv $syroot/rtl/sy_out.sv
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_tts.xdc
if {$synth_xdc} { read_xdc $xdc }
set here [pwd]
cd $root/mem
synth_design -top $top -part $part -include_dirs [list $root/rtl $syroot/rtl]
cd $here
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
report_drc -file $outdir/drc.rpt
report_methodology -file $outdir/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns at 100 MHz"
set fh [open $outdir/timing_summary.txt w]
puts $fh "tts WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_tts.bit
puts "BITSTREAM: $outdir/nexys_a7_tts.bit"
