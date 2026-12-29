# Non-project Vivado build of the FPGA inside the FPGA (the fabric, its loader, the board pins)
# for the Nexys A7-100T. This is the bitstream for the *real* FPGA; designs for the fabric are
# built by efpga/flow/efflow.py and loaded over the USB-UART with efpga/host/efprog.py.
#
#   cd efpga
#   vivado -mode batch -source scripts/build.tcl
#
# Outputs in efpga/build/: post_route.dcp, utilization.rpt, timing.rpt, timing_summary.txt
# (one line with WNS/WHS), nexys_a7_ef.bit.

set part xc7a100tcsg324-1
set top  nexys_a7_ef_top
set root [file normalize [file dirname [info script]]/..]
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -part   { set part [lindex $argv [expr {$i + 1}]] }
        default { puts "ignoring unknown option [lindex $argv $i]" }
    }
}
set outdir $root/build
file mkdir $outdir

read_verilog -sv [file normalize $root/../la/rtl/la_uart.sv]
foreach f {rtl/ef_loader.sv rtl/ef_tile.sv rtl/ef_fabric.sv board/nexys_a7_ef_top.sv} {
    read_verilog -sv $root/$f
}
# The XDC goes in after synthesis and synthesis is not timing driven: with the constraints in,
# Vivado 2023.2's synthesis timing optimizer walks the fabric's routing loops (thousands of
# [Synth 8-295] timing loops) for 10 minutes and then dies in Tcl (TclStackFree).
synth_design -top $top -part $part -no_timing_driven
read_xdc $root/constraints/nexys_a7_ef.xdc
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt

# The fabric's routing muxes form combinational loops on purpose (see the XDC): the loop check
# is an error by default and would stop write_bitstream.
set_property SEVERITY {Warning} [get_drc_checks LUTLP-1]
set_property ALLOW_COMBINATORIAL_LOOPS TRUE [get_nets -hier -filter {NAME =~ u_fab/*}]

opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force $outdir/post_route.dcp
report_utilization -file $outdir/utilization.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $outdir/utilization_hier.rpt
report_timing_summary -max_paths 20 -file $outdir/timing.rpt
report_drc -file $outdir/drc.rpt
report_methodology -file $outdir/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns at 100 MHz"
set fh [open $outdir/timing_summary.txt w]
puts $fh "efpga WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_ef.bit
puts "BITSTREAM: $outdir/nexys_a7_ef.bit"
