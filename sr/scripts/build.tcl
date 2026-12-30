# Non-project Vivado build of the neural-network video upscaler bitstream for the Nexys A7-100T.
#
#   cd sr
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
#
# Outputs in sr/build/: nexys_a7_sr.bit, utilization.rpt, timing.rpt, drc.rpt,
# timing_summary.txt (one line: WNS / WHS). Everything is clocked at 50 MHz (20 ns), as in
# netstack/scripts/build.tcl (whose stack this uses, with the same RMII constraints).
# The network's weights are read from sr/mem/*.hex ($readmemh, path passed as the MEM generic) and
# the requant shifts from sr/mem/sr_shifts.svh (include path).
# Vivado 2023.2 (f046f46): 50 MHz met, WNS +3.197 ns (RMII input), worst internal +5.929 ns (frame buffer -> display bank), WHS +0.023 ns, 24,199 LUT, 21,287 FF, 106.5 BRAM tiles, 12 DSP.
set part      xc7a100tcsg324-1
set top       nexys_a7_sr_top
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

# the stack's files that the top uses (TCP and PTP are off), then the upscaler core (sr.f, which
# also names the stabilizer's vs_pkg and vs_bufctl)
foreach f {net_pkg.sv rmii_rx.sv rmii_tx.sv net_rx.sv net_engine.sv net_ram.sv net_stack.sv} {
    read_verilog -sv $net/rtl/$f
}
set fh [open $root/rtl/sr.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $root/rtl/[string trim $f] }
}
close $fh
# the Ethernet input: the stabilizer's vs_udp with the upscaler's port, magic and pair size
read_verilog -sv $root/../stab/rtl/vs_udp.sv
read_verilog -sv $root/board/$top.sv

set xdc $root/constraints/nexys_a7_sr.xdc
if {$synth_xdc} { read_xdc $xdc }
synth_design -top $top -part $part -include_dirs [list $root/rtl $root/mem $root/../stab/rtl] \
    -generic "MEM=\"$root/mem/\""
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
puts $fh "sr WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_sr.bit
