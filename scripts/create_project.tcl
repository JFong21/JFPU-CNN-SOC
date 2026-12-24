# Create a Vivado project (.xpr) of the same design, for working in the GUI with the
# Flow Navigator and run reports. The batch flow (scripts/build.tcl) is unaffected;
# both read the same file lists, XDC and memory images.
#
#   vivado -mode batch -source scripts/create_project.tcl -tclargs [-prog infer] [-run 1]
#   then open build/vivado_project/jfpu_cnn_soc.xpr
#
# -run 1 also runs synthesis, implementation and the bitstream inside the project.
# Same Vivado 2023.2 workaround as build.tcl: the XDC is marked not used in synthesis,
# because timing-driven synthesis of this design crashes Vivado. It still drives
# implementation, timing reports and the bitstream.

set part xc7a100tcsg324-1
set prog infer
set run  0
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -prog { set prog [lindex $argv [expr {$i + 1}]] }
        -run  { set run  [lindex $argv [expr {$i + 1}]] }
        -part { set part [lindex $argv [expr {$i + 1}]] }
        default { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root [file normalize [file dirname [info script]]/..]
set pdir $root/build/vivado_project
create_project jfpu_cnn_soc $pdir -part $part -force

proc read_list {list base} {
    set fh [open $list r]
    set out {}
    foreach f [split [string trim [read $fh]] "\n"] {
        if {[string trim $f] ne "" && ![string match "#*" $f]} { lappend out [file join $base $f] }
    }
    close $fh
    return $out
}
set srcs [concat [read_list $root/ip/riscv-core/rv32i_core.f $root/ip/riscv-core] \
                 [read_list $root/rtl/soc.f $root] [list $root/board/nexys_a7_top.sv]]
add_files -norecurse $srcs
set_property file_type SystemVerilog [get_files *.sv]
set_property top nexys_a7_top [current_fileset]
set_property include_dirs [list $root/beamformer/rtl] [current_fileset]   ;# bf_cfg.svh (soc.f)

add_files -fileset constrs_1 -norecurse $root/constraints/nexys_a7.xdc
set_property used_in_synthesis false [get_files nexys_a7.xdc]
add_files -fileset constrs_1 -norecurse $root/constraints/nexys_a7_jtag.xdc
set_property used_in_synthesis false [get_files nexys_a7_jtag.xdc]

set fw $root/fw/hex/$prog.hex
set_property generic [list "FW_HEX=\"$fw\"" "WEIGHT_INIT=\"$root/mem/weights.hex\"" \
    "BIAS_INIT=\"$root/mem/bias.hex\"" "IMAGE_INIT=\"$root/mem/images.hex\"" CLK_MHZ=100] \
    [current_fileset]

puts "PROJECT: $pdir/jfpu_cnn_soc.xpr"

if {$run} {
    launch_runs impl_1 -to_step write_bitstream -jobs 4
    wait_on_run impl_1
    puts "RUN: synth [get_property STATUS [get_runs synth_1]], impl [get_property STATUS [get_runs impl_1]]"
    open_run impl_1
    puts "TIMING: WNS [get_property SLACK [get_timing_paths -max_paths 1 -setup]] ns"
}
close_project
