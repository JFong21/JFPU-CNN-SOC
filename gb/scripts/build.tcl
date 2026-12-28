# Non-project Vivado build of the handheld console bitstream for the Nexys A7-100T.
#
#   cd gb
#   vivado -mode batch -source scripts/build.tcl [-tclargs -rom demo/catcher.hex]
#
# Outputs in gb/build/: post_route.dcp, utilization.rpt, timing.rpt,
# timing_summary.txt (one line with WNS/WHS), nexys_a7_gb.bit.
# -rom: the cartridge in the bitstream (one hex byte per line, at most 256 KiB); any other
# cartridge can be loaded over the USB-UART afterwards with host/gb_load.py.
# Uses the synthesizer's PS/2 receiver and audio output (../synth/rtl).
# -la 1: with the on-chip logic analyzer on the USB-UART (../la, docs/learn/60); bitstream
# nexys_a7_gb_la.bit, outputs in gb/build/la/.
# -synth_xdc 0 applies the XDC only after synthesis: Vivado 2023.2 on the build PC crashes in
# synth_design (EXCEPTION_ACCESS_VIOLATION after RTL Optimization Phase 1) with it read first.

set part xc7a100tcsg324-1
set top  nexys_a7_gb_top
set root [file normalize [file dirname [info script]]/..]
set rom  $root/demo/catcher.hex
set la   0
set synth_xdc 1
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -rom    { set rom  [file normalize [lindex $argv [expr {$i + 1}]]] }
        -part   { set part [lindex $argv [expr {$i + 1}]] }
        -la     { set la   [lindex $argv [expr {$i + 1}]] }
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        default { puts "ignoring unknown option [lindex $argv $i]" }
    }
}
set outdir [expr {$la ? "$root/build/la" : "$root/build"}]
set bitname [expr {$la ? "nexys_a7_gb_la" : "nexys_a7_gb"}]
file mkdir $outdir

foreach list {gb.f gb_board.f} {
    set fh [open $root/rtl/$list r]
    foreach f [split [string trim [read $fh]] "\n"] {
        if {[string trim $f] ne ""} { read_verilog -sv [file normalize $root/rtl/$f] }
    }
    close $fh
}
read_verilog -sv $root/board/$top.sv
set xdcs [list $root/constraints/nexys_a7_gb.xdc]
if {$la} { lappend xdcs $root/constraints/nexys_a7_gb_la.xdc }
if {$synth_xdc} { foreach x $xdcs { read_xdc $x } }
synth_design -top $top -part $part -include_dirs [list $root/rtl $root/../synth/rtl] \
    -generic "ROM_INIT=\"$rom\"" -generic LA=$la
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt
if {!$synth_xdc} { foreach x $xdcs { read_xdc $x } }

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
puts $fh "gb[expr {$la ? "_la" : ""}] WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/$bitname.bit
puts "BITSTREAM: $outdir/$bitname.bit"
