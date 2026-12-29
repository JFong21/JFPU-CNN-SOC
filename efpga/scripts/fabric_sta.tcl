# Vivado sign-off of ONE design inside the fabric, on the routed board (build/post_route.dcp).
#
# The board's XDC can't time designs inside the fabric: without the bitstream the routing muxes
# are combinational loops, so setup on fabric-to-fabric paths is a false path there and the
# board's WNS says nothing about them. The fabric flow picks the clock divider from its own
# delay estimates (flow/sta.py, device.Delays), which are not Vivado's post-route delays. This
# script closes that gap for one bitstream: every configuration flip-flop becomes a constant
# (set_case_analysis), which leaves exactly the routed design, and its paths are timed against
# `div` host clocks with Vivado's own delays.
#
#   cd efpga
#   make bit                                              # build/post_route.dcp
#   make examples                                         # build/<name>.jfb, .rpt
#   python3 flow/casefile.py build/hexcount.jfb           # -> build/hexcount.case.tcl
#   vivado -mode batch -nojournal -source scripts/fabric_sta.tcl -tclargs build/hexcount.case.tcl
#   (make fabric-sta runs the last two for every example)
#
# Prints and writes build/<name>.fabric_sta.txt:
#   FABRIC STA <name>: PASS|FAIL|INCONCLUSIVE slack <ns> div <d> vivado <ns> estimate <ns> loops <n>
# PASS: no timing loops are left (so case analysis really reduced the mux graph to the design)
# and the worst fabric flip-flop to fabric flip-flop path fits in div host clocks with Vivado's
# delays. INCONCLUSIVE: loops are left (some configuration bits not found as constants) or no
# path was found where the flow's estimate has one. The ratio vivado/estimate calibrates
# device.Delays. Not run yet on Vivado 2023.2 (written in review of PR #86, no Vivado there).

set root [file normalize [file dirname [info script]]/..]
if {[llength $argv] < 1} { error "usage: -tclargs <name>.case.tcl \[post_route.dcp\]" }
set case_file [file normalize [lindex $argv 0]]
set dcp [expr {[llength $argv] > 1 ? [file normalize [lindex $argv 1]] : "$root/build/post_route.dcp"}]
source $case_file          ;# ef_name ef_dims ef_div ef_nbits ef_period ef_bits
if {[string length $ef_bits] != $ef_nbits} { error "$case_file: $ef_nbits bits declared, [string length $ef_bits] given" }

open_checkpoint $dcp

# Start from no constraints: the board XDC's fabric false path has priority over any multicycle.
reset_timing
create_clock -name sys_clk -period 10.000 [get_ports CLK100MHZ]
set host_ns 10.0
set_false_path -from [get_ports {CPU_RESETN SW[*] BTNC BTNU BTNL BTNR BTND UART_TXD_IN}]
set_false_path -to   [get_ports {LED[*] LED16_G LED16_R CA CB CC CD CE CF CG DP AN[*] UART_RXD_OUT}]
# the same cell groups as constraints/nexys_a7_ef.xdc
set fab_q   [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ u_fab/*g_ble*q_reg*}]
set fab_src [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ u_fab/*g_ble*q_reg* || NAME =~ in_q_reg* || NAME =~ u_loader/ghigh_reg*)}]
set pin_out [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ LED_reg* || NAME =~ AN_reg* || NAME =~ CA_reg* || NAME =~ CB_reg* || NAME =~ CC_reg* || NAME =~ CD_reg* || NAME =~ CE_reg* || NAME =~ CF_reg* || NAME =~ CG_reg* || NAME =~ DP_reg*)}]
set_false_path -from $fab_src -to $pin_out
# the fabric's flip-flops load once every div host clocks (ef_loader: ce; ghigh falls with the
# divider counter at 0, so the first load after it is div clocks later too)
set_multicycle_path $ef_div -setup -from $fab_src -to $fab_q
set_multicycle_path [expr {$ef_div - 1}] -hold -from $fab_src -to $fab_q

# Configuration bits -> constants. A chain bit is a flip-flop u_fab/cfg_reg[i]; where Vivado put
# a run of chain bits into a shift-register LUT, only the run's last bit has a pin (the SRL's Q),
# found through the net u_fab/cfg[i]. A bit with neither has no pin at all, so it drives nothing.
set pins0 {}
set pins1 {}
set seen [dict create]
foreach c [get_cells -hier -filter {NAME =~ u_fab/cfg_reg*}] {
    if {[regexp {^u_fab/cfg_reg\[([0-9]+)\]$} [get_property NAME $c] -> i]} {
        dict set seen $i 1
        lappend [expr {[string index $ef_bits $i] eq "1" ? "pins1" : "pins0"}] [get_pins $c/Q]
    }
}
set by_net 0
set no_pin 0
for {set i 0} {$i < $ef_nbits} {incr i} {
    if {[dict exists $seen $i]} { continue }
    set net [get_nets -quiet "u_fab/cfg\[$i\]"]
    set drv {}
    if {[llength $net]} { set drv [get_pins -quiet -leaf -of_objects $net -filter {DIRECTION == OUT}] }
    if {[llength $drv] == 1} {
        lappend [expr {[string index $ef_bits $i] eq "1" ? "pins1" : "pins0"}] $drv
        incr by_net
    } else {
        incr no_pin
    }
}
puts "fabric_sta: [dict size $seen] chain flip-flops, $by_net bits through their nets, $no_pin bits without a pin"
if {[llength $pins0]} { set_case_analysis 0 $pins0 }
if {[llength $pins1]} { set_case_analysis 1 $pins1 }

set outdir [file dirname $case_file]
set loops_txt [check_timing -override_defaults {loops} -return_string]
set loops -1
# (the count's wording isn't pinned down; if neither form matches, loops stays -1 = INCONCLUSIVE
# and build/<name>.fabric_loops.txt shows what Vivado said)
if {[regexp {There (?:is|are) ([0-9]+) combinational loop} $loops_txt -> n]} {
    set loops $n
} elseif {[regexp {checking loops \(([0-9]+)\)} $loops_txt -> n]} {
    set loops $n
}
set fh [open $outdir/$ef_name.fabric_loops.txt w]; puts $fh $loops_txt; close $fh

report_timing -from $fab_src -to $fab_q -max_paths 10 -nworst 1 -file $outdir/$ef_name.fabric_sta.rpt
set paths [get_timing_paths -quiet -from $fab_src -to $fab_q -max_paths 1 -nworst 1 -setup]
set hold  [get_timing_paths -quiet -from $fab_src -to $fab_q -max_paths 1 -nworst 1 -hold]
if {[llength $paths]} {
    set slack [get_property SLACK $paths]
    set dly   [get_property DATAPATH_DELAY $paths]
} else {
    set slack "none"
    set dly   0
}
set hslack [expr {[llength $hold] ? [get_property SLACK $hold] : "none"}]
if {$loops != 0} {
    set verdict INCONCLUSIVE
} elseif {$slack eq "none"} {
    set verdict [expr {$ef_period > 0 ? "INCONCLUSIVE" : "PASS"}]
} elseif {$slack >= 0 && ($hslack eq "none" || $hslack >= 0)} {
    set verdict PASS
} else {
    set verdict FAIL
}
set line "FABRIC STA $ef_name: $verdict slack $slack hold $hslack div $ef_div ([expr {$ef_div * $host_ns}] ns) vivado $dly estimate $ef_period loops $loops"
puts $line
set fh [open $outdir/$ef_name.fabric_sta.txt w]; puts $fh $line; close $fh
