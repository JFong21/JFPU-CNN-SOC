# Non-project Vivado build of the ML-KEM bitstream for the Nexys A7-100T.
#
#   cd mlkem
#   mkdir build          (vivado opens the log before this script makes the folder)
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#
# Outputs in mlkem/build/: nexys_a7_mk.bit, utilization.rpt, timing.rpt, drc.rpt,
# timing_summary.txt (one line: WNS / WHS). Everything is clocked at 50 MHz (20 ns), as in
# netstack/scripts/build.tcl (whose stack this uses, with the same RMII constraints).
# The microcode and tables are mlkem/rtl/mk_prog.svh and mk_tables.svh, the font
# chesshw/rtl/ch_art.svh (include paths). The TRNG's ring oscillators are real here (SYNTHESIS
# is defined by Vivado), with their loop and false-path constraints in the XDC.
set part      xc7a100tcsg324-1
set top       nexys_a7_mk_top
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

# the stack's files that the top uses (TCP and PTP are off), then the ML-KEM core (mk.f, mk_udp included)
foreach f {net_pkg.sv rmii_rx.sv rmii_tx.sv net_rx.sv net_engine.sv net_ram.sv net_stack.sv} {
    read_verilog -sv $net/rtl/$f
}
set fh [open $root/rtl/mk.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $root/rtl/[string trim $f] }
}
close $fh
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_mk.xdc
if {$synth_xdc} { read_xdc $xdc }
synth_design -top $top -part $part -include_dirs [list $root/rtl $root/../chesshw/rtl]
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
report_timing -from [get_cells -hierarchical -filter {NAME =~ *u_core/u_eng*}] -max_paths 10 -file $outdir/timing_engine.rpt
report_methodology -file $outdir/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns"
set fh [open $outdir/timing_summary.txt w]
puts $fh "mlkem WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_mk.bit
