# Non-project Vivado build of the acoustic modem bitstream for the Nexys A7-100T.
#
#   cd modem
#   vivado -mode batch -source scripts/build.tcl [-tclargs -synth_xdc 0]
#
# Outputs in modem/build/: post_route.dcp, utilization.rpt, timing.rpt,
# timing_summary.txt (one line with WNS/WHS), nexys_a7_modem.bit.
# The front end is the beamformer's (../beamformer/rtl), built for 2 channels by the
# BF_NMIC_OVERRIDE define; the FFT is the spectrogram's (../spectro/rtl). ROM images are passed
# as absolute paths.
# -synth_xdc 0 applies the XDC only after synthesis (the detector build's workaround for a
# Vivado 2023.2 crash); not needed so far.

set part      xc7a100tcsg324-1
set top       nexys_a7_modem_top
set synth_xdc 1
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set bfroot [file normalize $root/../beamformer]
set sproot [file normalize $root/../spectro]
set outdir $root/build
file mkdir $outdir

set fh [open $root/rtl/am.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv [file normalize $root/$f] }
}
close $fh
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_modem.xdc
if {$synth_xdc} { read_xdc $xdc }
synth_design -top $top -part $part -include_dirs [list $root/rtl $bfroot/rtl $sproot/rtl] \
    -verilog_define BF_NMIC_OVERRIDE=2 \
    -generic "COEF_INIT=\"$bfroot/mem/fir_coef.hex\"" \
    -generic "TW_INIT=\"$sproot/mem/sp_twiddle.hex\"" \
    -generic "COMB_INIT=\"$root/mem/am_comb.hex\"" \
    -generic "VDL_INIT=\"$root/mem/am_vdl.hex\"" \
    -generic "COS_INIT=\"$root/mem/am_cos.hex\"" \
    -generic "PRE_INIT=\"$root/mem/am_pre.hex\"" \
    -generic "REF_INIT=\"$root/mem/am_ref.hex\"" \
    -generic "ILV_INIT=\"$root/mem/am_ilv.hex\""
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
puts $fh "modem WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_modem.bit
puts "BITSTREAM: $outdir/nexys_a7_modem.bit"
