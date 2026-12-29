# Non-project Vivado build of the hardware chess computer bitstream for the Nexys A7-100T.
#
#   cd chesshw
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#
# Outputs in chesshw/build/: nexys_a7_chess.bit, utilization.rpt, timing.rpt, drc.rpt,
# timing_summary.txt (one line: WNS / WHS). Everything runs on the board's 100 MHz clock.
# Not yet built in Vivado: the open-source estimate (scripts/est.sh) is in docs/learn/70.
set part      xc7a100tcsg324-1
set top       nexys_a7_chess_top
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set outdir $root/build
file mkdir $outdir

set fh [open $root/rtl/board.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv [file normalize $root/rtl/[string trim $f]] }
}
close $fh
read_verilog -sv $root/board/$top.sv
read_xdc $root/constraints/nexys_a7_chess.xdc

synth_design -top $top -part $part -include_dirs $root/rtl
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt
report_timing_summary -max_paths 10 -file $outdir/timing_synth.rpt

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
puts "TIMING: WNS $wns ns, WHS $whs ns"
set fh [open $outdir/timing_summary.txt w]
puts $fh "chess WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_chess.bit
