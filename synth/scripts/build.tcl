# Non-project Vivado build of the synthesizer bitstream for the Nexys A7-100T.
#
#   cd synth
#   vivado -mode batch -source scripts/build.tcl [-tclargs -synth_xdc 0]
#
# Outputs in synth/build/: post_route.dcp, utilization.rpt, timing.rpt,
# timing_summary.txt (one line with WNS/WHS), nexys_a7_synth.bit.
# The spectrogram engine is spectro's (../spectro/rtl). ROM images are passed as absolute paths.
# -synth_xdc 0 applies the XDC only after synthesis (the detector build's workaround for a
# Vivado 2023.2 crash); not needed so far.

set part      xc7a100tcsg324-1
set top       nexys_a7_synth_top
set synth_xdc 1
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set sproot [file normalize $root/../spectro]
set outdir $root/build
file mkdir $outdir

set fh [open $root/rtl/sy.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv [file normalize $root/$f] }
}
close $fh
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_synth.xdc
if {$synth_xdc} { read_xdc $xdc }
synth_design -top $top -part $part -include_dirs [list $root/rtl $sproot/rtl] \
    -generic "NOTE_INIT=\"$root/mem/sy_note.hex\"" \
    -generic "SINE_INIT=\"$root/mem/sy_sine.hex\"" \
    -generic "SCAN_INIT=\"$root/mem/sy_scan.hex\"" \
    -generic "KOFS_INIT=\"$root/mem/sy_kofs.hex\"" \
    -generic "HANN_INIT=\"$sproot/mem/sp_hann.hex\"" \
    -generic "TW_INIT=\"$sproot/mem/sp_twiddle.hex\"" \
    -generic "CMAP_INIT=\"$sproot/mem/sp_cmap.hex\""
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
puts $fh "synth WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_synth.bit
puts "BITSTREAM: $outdir/nexys_a7_synth.bit"
