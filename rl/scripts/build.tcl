# Non-project Vivado build of the self-teaching game player for the Nexys A7-100T.
#
#   cd rl
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#
# Outputs in rl/build/: nexys_a7_rl.bit, utilization.rpt, timing.rpt, drc.rpt,
# timing_summary.txt (one line: WNS / WHS). One clock, 50 MHz from an MMCM (board top's CLK_HZ).
#
#   -effort <dir>   place_design directive (e.g. ExtraTimingOpt, Explore); with it opt_design
#                   Explore, phys_opt AggressiveExplore, route AggressiveExplore
#
# Vivado: not run yet (open-source estimate in docs/learn/92 section 92.10).
set part      xc7a100tcsg324-1
set top       nexys_a7_rl_top
set effort    default
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        -effort    { set effort    [lindex $argv [expr {$i + 1}]] }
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
read_xdc $root/constraints/nexys_a7_rl.xdc

synth_design -top $top -part $part -include_dirs [list $root/rtl [file normalize $root/../chesshw/rtl]]
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt
report_timing_summary -max_paths 10 -file $outdir/timing_synth.rpt

if {$effort ne "default"} {
    opt_design -directive Explore
    place_design -directive $effort
    phys_opt_design -directive AggressiveExplore
    route_design -directive AggressiveExplore
} else {
    opt_design
    place_design
    phys_opt_design
    route_design
}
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
puts $fh "rl 50 MHz effort $effort WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_rl.bit
