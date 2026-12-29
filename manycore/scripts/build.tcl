# Non-project Vivado build of the many-core chip for the Nexys A7-100T (guide 66).
#
#   make -C manycore fw
#   cd manycore
#   vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl [-tclargs -clk_mhz 50]
#
# Outputs in manycore/build/: nexys_a7_mc.bit, utilization.rpt, timing.rpt, drc.rpt,
# timing_summary.txt (one line: WNS / WHS). The logic runs at -clk_mhz (default 50) from the MMCM.
# NEVER RUN YET: the open-source estimate (make -C manycore est) is ~63k Yosys LUTs (Yosys counts
# ~20% high, so maybe ~50k of the part's 63.4k), 104 RAMB36-equivalents of 135, 64 DSPs,
# worst path ~11.5 ns. If it doesn't fit, build a 4 x 3 grid: -tclargs -h 3.
set part      xc7a100tcsg324-1
set top       nexys_a7_mc_top
set clk_mhz   50
set w         4
set h         4
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -clk_mhz { set clk_mhz [lindex $argv [expr {$i + 1}]] }
        -w       { set w       [lindex $argv [expr {$i + 1}]] }
        -h       { set h       [lindex $argv [expr {$i + 1}]] }
        -part    { set part    [lindex $argv [expr {$i + 1}]] }
        default  { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set core   [file normalize $root/../ip/riscv-core]
set outdir $root/build
file mkdir $outdir

set fh [open $core/rv32i_core.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $core/[string trim $f] }
}
close $fh
read_verilog -sv $root/../rtl/uart.sv
set fh [open $root/rtl/manycore.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $root/rtl/[string trim $f] }
}
close $fh
read_verilog -sv $root/board/$top.sv
read_xdc $root/constraints/nexys_a7_mc.xdc

synth_design -top $top -part $part -generic CLK_MHZ=$clk_mhz -generic W=$w -generic H=$h \
    -generic HEX=$root/fw/build/demo.hex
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
puts "TIMING: WNS $wns ns, WHS $whs ns"
set fh [open $outdir/timing_summary.txt w]
puts $fh "manycore WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_mc.bit
