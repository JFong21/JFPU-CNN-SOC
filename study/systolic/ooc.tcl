# Out-of-context implementation of one systolic study variant, 100 MHz.
#
#   vivado -mode batch -source study/systolic/ooc.tcl -tclargs DF R C [PART]
#
# Synthesizes rtl/systolic/sa_gemm (DF 0 os, 1 os_pipe, 2 ws; R x C array) on its own,
# places and routes it against a 10 ns clock, and appends one line to
# study/systolic/results/ooc.csv:
#   df,R,C,part,lut,ff,bram,dsp,wns_ns,status
# Reports go to build/systolic/df<DF>_<R>x<C>_<PART>/. PART defaults to the Nexys A7's
# xc7a100tcsg324-1. A variant that does not fit says so in status (no_fit) instead
# of failing the batch.
#
# Memories are sa_gemm's defaults: A 16 KB, W 16 KB, OUT 8K int32 (32 KB), each RAM as wide
# as the array edge it feeds. The test ports (ld_*, rd_*) are left as top-level I/O.
#
# Like scripts/build.tcl, the clock constraint is applied after synthesis (Vivado 2023.2
# crashed in timing-driven synthesis of the SoC); placement and routing are still
# timing driven.
set here [file dirname [file normalize [info script]]]
set root [file normalize $here/../..]
lassign $argv DF R C PART
if {$PART eq ""} { set PART xc7a100tcsg324-1 }
set out $root/build/systolic/df${DF}_${R}x${C}_$PART
file mkdir $out $here/results
set csv $here/results/ooc.csv

set srcs [list $root/rtl/accel/pe.sv $root/rtl/accel/pe_array.sv]
foreach f {sa_ram os_pipe_array ws_array gemm_os gemm_ws sa_gemm} {
    lappend srcs $root/rtl/systolic/$f.sv
}
read_verilog -sv $srcs

proc result {status} {
    global csv DF R C PART out
    set lut 0; set ff 0; set bram 0; set dsp 0; set wns NA
    catch { report_utilization -file $out/utilization.rpt }
    if {[file exists $out/utilization.rpt]} {
        set fh [open $out/utilization.rpt]; set txt [read $fh]; close $fh
        regexp {\|\s*Slice LUTs\*?\s*\|\s*(\d+)} $txt -> lut
        regexp {\|\s*Slice Registers\s*\|\s*(\d+)} $txt -> ff
        regexp {\|\s*Block RAM Tile\s*\|\s*([\d.]+)} $txt -> bram
        regexp {\|\s*DSPs\s*\|\s*(\d+)} $txt -> dsp
    }
    if {$status eq "ok"} {
        report_timing_summary -max_paths 5 -file $out/timing.rpt
        report_timing -max_paths 1 -path_type full -file $out/worst_path.rpt
        set wns [format %.3f [get_property SLACK [get_timing_paths -max_paths 1 -setup]]]
    }
    set fh [open $csv a]
    puts $fh "$DF,$R,$C,$PART,$lut,$ff,$bram,$dsp,$wns,$status"
    close $fh
    puts "RESULT df=$DF ${R}x${C} $PART lut=$lut ff=$ff bram=$bram dsp=$dsp wns=$wns $status"
}

synth_design -mode out_of_context -top sa_gemm -part $PART -flatten_hierarchy rebuilt \
    -generic DF=$DF -generic R=$R -generic C=$C
create_clock -name clk -period 10.0 [get_ports clk]
report_utilization -file $out/utilization_synth.rpt
opt_design
if {[catch {place_design} err]} {
    puts "place_design failed: $err"
    result no_fit
    exit 0
}
phys_opt_design
if {[catch {route_design} err]} {
    puts "route_design failed: $err"
    result no_route
    exit 0
}
result ok
write_checkpoint -force $out/routed.dcp
