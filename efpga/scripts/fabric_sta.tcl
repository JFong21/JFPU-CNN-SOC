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
#   FABRIC STA <name>: PASS|FAIL|INCONCLUSIVE slack <ns> hold <ns> ghigh <ns> div <d> (<ns>) vivado <ns> estimate <ns> loops <n>
# and build/<name>.fabric_ends.csv, one row per used BLE (x,y,k,ff,est_ns,vivado_ns,slack,levels,
# ghigh_ns,ghigh_slack), which flow/calibrate.py fits device.Delays to.
#
# What is timed:
#  - design paths: from the fabric's flip-flops and the input register in_q to the D of every BLE
#    whose flip-flop the bitstream enables (ef_ends rows with ff 1), against div host clocks. A
#    BLE used as a plain LUT also has a flip-flop that loads its LUT, but nothing reads it (its
#    output select picks the LUT), so it is no endpoint; its arrival is still written, ff 0, for
#    calibration. Unused BLEs' inputs are constants under case analysis and have no paths.
#  - paths from ghigh (u_loader/ghigh_reg, which gates every wire): it falls only at the end of
#    configuration or readback, and the loader then waits SETTLE host clocks before the divider
#    starts (ef_loader SETTLE, a restart too), so they get settle + div clocks, reported apart.
#  - not timed: paths to output pins (the pin registers load every host clock while ghigh is
#    low; LEDs and the display are slow, so a pin settles a few host clocks late, also for
#    ~ghigh-path time after a readback ends), and the loader's own ce/gsr/ghigh into control
#    pins, which the board run times at 10 ns. A design with no flip-flops (adder, mult) has
#    nothing timed and says so.
# PASS: no timing loops are left (so case analysis really reduced the mux graph to the design),
# every enabled flip-flop's setup and hold are met with Vivado's delays, and so are the ghigh
# paths. INCONCLUSIVE: loops are left, an endpoint cell was not found, or no path was found where
# the flow's estimate has one. First run (PR #86 version, Vivado 2023.2, 2026-12-28): every
# endpoint came out 1.29x to 1.65x the flow's old estimate; device.Delays is refitted from it.

set root [file normalize [file dirname [info script]]/..]
if {[llength $argv] < 1} { error "usage: -tclargs <name>.case.tcl \[post_route.dcp\]" }
set case_file [file normalize [lindex $argv 0]]
set dcp [expr {[llength $argv] > 1 ? [file normalize [lindex $argv 1]] : "$root/build/post_route.dcp"}]
source $case_file          ;# ef_name ef_dims ef_div ef_nbits ef_period ef_settle ef_ends ef_bits
if {[string length $ef_bits] != $ef_nbits} { error "$case_file: $ef_nbits bits declared, [string length $ef_bits] given" }

open_checkpoint $dcp

# Start from no constraints: the board XDC's fabric false path has priority over any multicycle.
reset_timing
create_clock -name sys_clk -period 10.000 [get_ports CLK100MHZ]
set host_ns 10.0
set_false_path -from [get_ports {CPU_RESETN SW[*] BTNC BTNU BTNL BTNR BTND UART_TXD_IN}]
set_false_path -to   [get_ports {LED[*] LED16_G LED16_R CA CB CC CD CE CF CG DP AN[*] UART_RXD_OUT}]
# the same cell groups as constraints/nexys_a7_ef.xdc, ghigh apart
set fab_q   [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ u_fab/*g_ble*q_reg*}]
set fab_d   [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ u_fab/*g_ble*q_reg* || NAME =~ in_q_reg*)}]
set ghigh   [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ u_loader/ghigh_reg*}]
set pin_out [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ LED_reg* || NAME =~ AN_reg* || NAME =~ CA_reg* || NAME =~ CB_reg* || NAME =~ CC_reg* || NAME =~ CD_reg* || NAME =~ CE_reg* || NAME =~ CF_reg* || NAME =~ CG_reg* || NAME =~ DP_reg*)}]
set_false_path -from [concat $fab_d $ghigh] -to $pin_out
# the fabric's flip-flops load once every div host clocks (ef_loader: ce)
set_multicycle_path $ef_div -setup -from $fab_d -to $fab_q
set_multicycle_path [expr {$ef_div - 1}] -hold -from $fab_d -to $fab_q
# ghigh falls with the divider held; the first load is settle + div clocks later
set gh_clks [expr {$ef_settle + $ef_div}]
set_multicycle_path $gh_clks -setup -from $ghigh -to $fab_q
set_multicycle_path [expr {$gh_clks - 1}] -hold -from $ghigh -to $fab_q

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

# Endpoints: every used BLE (casefile.py, from the bits and the flow's ends.csv)
set ends {}
set missing 0
foreach e $ef_ends {
    lassign $e x y k ff est
    set c [get_cells -quiet "u_fab/g_y\[$y\].g_x\[$x\].u_tile/g_ble\[$k\].q_reg"]
    if {[llength $c] != 1} { incr missing; continue }
    # every data/control input, not only D: if Vivado moved part of the BLE's logic onto the
    # flip-flop's CE, R or S pin, paths into it still count (sources are fabric cells only, so
    # the loader's ce and gsr into those pins stay out of this check; the board run times them)
    lappend ends [list $x $y $k $ff $est [get_pins -of_objects $c -filter {DIRECTION == IN && !IS_CLOCK}]]
}
set used_d {}
set nff 0
foreach e $ends { if {[lindex $e 3]} { set used_d [concat $used_d [lindex $e 5]]; incr nff } }
puts "fabric_sta: [llength $ends] used BLEs, $nff with their flip-flop, $missing not found"

set fh [open $outdir/$ef_name.fabric_ends.csv w]
puts $fh "x,y,k,ff,est_ns,vivado_ns,slack,levels,ghigh_ns,ghigh_slack"
set worst ""; set wdly 0; set wgh ""; set no_path 0
foreach e $ends {
    lassign $e x y k ff est d
    set p [get_timing_paths -quiet -from $fab_d -to $d -max_paths 1 -nworst 1 -setup]
    set g [get_timing_paths -quiet -from $ghigh -to $d -max_paths 1 -nworst 1 -setup]
    set dly -1; set sl ""; set lv -1; set gdly -1; set gsl ""
    if {[llength $p]} {
        set dly [get_property DATAPATH_DELAY $p]; set sl [get_property SLACK $p]; set lv [get_property LOGIC_LEVELS $p]
    } elseif {$est > 3.0} {             ;# more than a LUT with constant inputs
        if {$ff} { incr no_path }
    }
    if {[llength $g]} { set gdly [get_property DATAPATH_DELAY $g]; set gsl [get_property SLACK $g] }
    puts $fh "$x,$y,$k,$ff,$est,$dly,$sl,$lv,$gdly,$gsl"
    if {$ff && $sl ne "" && ($worst eq "" || $sl < $worst)} { set worst $sl; set wdly $dly }
    if {$ff && $gsl ne "" && ($wgh eq "" || $gsl < $wgh)} { set wgh $gsl }
}
close $fh

if {[llength $used_d]} {
    report_timing -from $fab_d -to $used_d -max_paths 10 -nworst 1 -file $outdir/$ef_name.fabric_sta.rpt
    report_timing -from $ghigh -to $used_d -max_paths 3 -nworst 1 -file $outdir/$ef_name.fabric_ghigh.rpt
    set hold [get_timing_paths -quiet -from [concat $fab_d $ghigh] -to $used_d -max_paths 1 -nworst 1 -hold]
} else {
    set hold {}
}
set slack [expr {$worst eq "" ? "none" : $worst}]
set gslack [expr {$wgh eq "" ? "none" : $wgh}]
set hslack [expr {[llength $hold] ? [get_property SLACK $hold] : "none"}]
if {$loops != 0 || $missing || $no_path} {
    set verdict INCONCLUSIVE
} elseif {$slack eq "none" && $ef_period > 0} {
    set verdict INCONCLUSIVE
} elseif {($slack eq "none" || $slack >= 0) && ($hslack eq "none" || $hslack >= 0) && ($gslack eq "none" || $gslack >= 0)} {
    set verdict PASS
} else {
    set verdict FAIL
}
set line "FABRIC STA $ef_name: $verdict slack $slack hold $hslack ghigh $gslack div $ef_div ([expr {$ef_div * $host_ns}] ns) vivado $wdly estimate $ef_period loops $loops"
if {$missing || $no_path} { append line " (missing endpoints $missing, enabled flip-flops without a path $no_path)" }
if {![llength $used_d]} { append line " (no enabled flip-flops: nothing timed; paths to output pins are never checked here)" }
puts $line
set fh [open $outdir/$ef_name.fabric_sta.txt w]; puts $fh $line; close $fh
