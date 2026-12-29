# Non-project Vivado build of the Nexys A7 bitstream.
#
#   vivado -mode batch -source scripts/build.tcl -tclargs [-prog infer] [-clk_mhz 100]
#
# -prog sar (the search drone, on -top nexys_a7_det_top) doubles the CPU's memories to 32 KiB
# (MEM_WORDS 8192: fw/sar.c with the voice detector doesn't fit 16 KiB). That is +8 BRAM36 and
# the voice detector ~+7 on a build that was at 123 of 135: it needs the weights in DDR2
# (-wmem, JFPU-CNN-SOC PR #27) to fit; check build/sar/utilization.rpt.
# -prog rtos (FreeRTOS, docs/learn/33-freertos.md) on the default MNIST top also gets 32 KiB.
#
# The keyword spotter (docs/learn/29): -top nexys_a7_kws_top -prog kws -mem mem/kws. The MNIST-size
# SoC with kws_io in slot 8 and the board's own PDM mic; its front end is built for 2 channels
# (BF_NMIC_OVERRIDE=2, as in spectro/).
#
# The 3D graphics demo (guide 39): -top nexys_a7_gfx_top -prog gfx. The MNIST-size SoC with the
# graphics unit in slot 8, the VGA port, and its framebuffers in DDR2 behind the MIG (generated as
# for -wmem 1); the top's own MEM_WORDS is 8192 (fw/gfx.c links for 32 KiB).
# The tiny language model (guides 46-47): -top nexys_a7_llm_top -prog llmchat. The MNIST-size SoC
# with the matrix-vector engine in slot 8, 4 KiB + 4 KiB CPU caches, 64 KiB of on-chip memory (the
# top's own MEM_WORDS), and the model in DDR2 behind the MIG (generated as for -wmem 1). DDR2
# starts empty: after programming, python host/llm_chat.py loads the model and asks for prompts.
# xv6 on the board (guide 67): -top nexys_a7_xv6_top -prog sdboot. The MNIST-size SoC with the
# MMU core (S/U modes, Sv32, atomics), 4 KiB caches, DDR2 behind the MIG, the microSD slot and the
# Ethernet controller. 50 MHz unless -clk_mhz 100 is given. The boot loader reads the kernel from
# the card (os/xv6/build/sd_board.img, written with Etcher / Win32 Disk Imager), see
# docs/learn/67-xv6-on-the-board.md. Outputs: build/sdboot/nexys_a7_sdboot.bit.
# The learning build (guides 50-51): -top nexys_a7_learn_top -prog learn. The MNIST-size SoC with
# the on-device learning engine in slot 8, 32 KiB of CPU memory, and the 130-image ROM of
# mem/learn/images.hex (picked automatically; the weights and biases are mem/'s). No DDR2. After
# programming: python host/draw_digit.py (draw, teach with 0-9, L learns, S/R save and restore).
# The GPS receiver (guide 56): -top nexys_a7_gps_top -prog gps. The MNIST-size SoC with the GPS
# unit in slot 8 (acquisition, 12 tracking channels, and a UDP input on the Ethernet port), 64 KiB of
# CPU memory. No DDR2. After programming: python gps/host/gps_stream.py rec.bin plays a recording
# to 192.168.7.20:1575; the fixes come out on the USB-UART.
# The WireGuard endpoint (guide 62): -top nexys_a7_wg_top -prog wg -clk_mhz 50 (100 MHz misses by
# 3.4 ns in X25519); at 50 MHz it loads fw/hex/wg50.hex, the firmware built for that clock. The
# MNIST-size SoC with wg_unit in slot 8.
# The detector top's microphones: -mics ring (default: circular array, 72 beams, for the
# 360-degree stepper pan head) or -mics line (straight array, 37 beams, for the servo).
#
# Detector weights (docs/learn/22-weights-in-ddr2.md): -wmem 1 keeps them in the board's DDR2
# behind the Xilinx MIG (generated once into build/ip by scripts/mig/mig_ddr2.tcl), -wmem 0 in
# block RAM as before. Default: 1 for -prog detect on the detector top, 0 for everything else.
# After programming a -wmem 1 bitstream, run python host/load_weights.py (DDR2 starts empty).
#
# Firmware and memory images are committed (fw/hex/, mem/), so no RISC-V toolchain
# is needed here. After changing firmware, run make fw first.
# $readmemh paths are passed as absolute paths, so the memories can't come up
# empty because synthesis ran in another directory. Outputs land in build/<prog>/.

set part    xc7a100tcsg324-1
set prog    infer
set clk_mhz ""
set synth_xdc 0
set top     nexys_a7_top
set mem     mem
set effort  default
set baud    ""
set tag     ""
set mics    ring
set wmem    ""
for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -prog    { set prog    [lindex $argv [expr {$i + 1}]] }
        -clk_mhz { set clk_mhz [lindex $argv [expr {$i + 1}]] }
        -part    { set part    [lindex $argv [expr {$i + 1}]] }
        -top     { set top     [lindex $argv [expr {$i + 1}]] }
        -mem     { set mem     [lindex $argv [expr {$i + 1}]] }
        -effort  { set effort  [lindex $argv [expr {$i + 1}]] }
        -baud    { set baud    [lindex $argv [expr {$i + 1}]] }
        -tag     { set tag     [lindex $argv [expr {$i + 1}]] }
        -synth_xdc { set synth_xdc [lindex $argv [expr {$i + 1}]] }
        -mics    { set mics    [lindex $argv [expr {$i + 1}]] }
        -wmem    { set wmem    [lindex $argv [expr {$i + 1}]] }
        default  { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set root   [file normalize [file dirname [info script]]/..]
set xv6_top [expr {$top eq "nexys_a7_xv6_top"}]
if {$clk_mhz eq ""} { set clk_mhz [expr {$xv6_top ? 50 : 100}] }
if {$xv6_top != ($prog eq "sdboot")} { error "-top nexys_a7_xv6_top and -prog sdboot go together" }
if {$xv6_top && $clk_mhz != 50 && $clk_mhz != 100} { error "nexys_a7_xv6_top runs at 50 or 100 MHz" }
set outdir $root/build/$prog$tag
file mkdir $outdir

set fw_hex $root/fw/hex/$prog.hex
set learn_top [expr {$top eq "nexys_a7_learn_top"}]
if {$learn_top && $prog ne "learn"} { error "-top nexys_a7_learn_top runs the learning program: add -prog learn" }
if {!$learn_top && $prog eq "learn"} { error "-prog learn needs -top nexys_a7_learn_top (the engine and the 130-image ROM)" }
set gps_top [expr {$top eq "nexys_a7_gps_top"}]
if {$gps_top != ($prog eq "gps")} { error "-top nexys_a7_gps_top and -prog gps go together" }
if {$gps_top && $clk_mhz != 100} { error "nexys_a7_gps_top runs at 100 MHz only (its MMCM also makes the Ethernet clocks)" }
set wg_top [expr {$top eq "nexys_a7_wg_top"}]
if {$wg_top != ($prog eq "wg")} { error "-top nexys_a7_wg_top and -prog wg go together" }
if {$wg_top && $clk_mhz ni {100 50}} { error "nexys_a7_wg_top runs at 100 or 50 MHz (its MMCM also makes the 50 MHz Ethernet clocks)" }
# fw/wg.c's timers and handshake timestamps count CPU clocks: at 50 MHz it gets the copy built for
# 50 MHz (fw/hex/wg50.hex, committed), so the committed hex/ needs no rebuild
if {$wg_top && $clk_mhz == 50} { set fw_hex $root/fw/hex/wg50.hex }
# the GPS and WireGuard tops: the MNIST-size SoC, JTAG on Pmod JA and the Ethernet PHY
set eth_top [expr {$gps_top || $wg_top}]
# the learning build's image ROM has the 30 rehearsal digits after the 100 test images
set img_hex [expr {$learn_top ? "$root/mem/learn/images.hex" : "$root/$mem/images.hex"}]
foreach f [list $fw_hex $root/$mem/weights.hex $root/$mem/bias.hex $img_hex] {
    if {![file exists $f]} { error "missing $f - run make fw / make export first" }
}

source $root/ip/riscv-core/rv32i_core.tcl
set fh [open $root/rtl/soc.f r]
foreach f [split [string trim [read $fh]] "\n"] {
    if {[string trim $f] ne ""} { read_verilog -sv $root/$f }
}
close $fh
read_verilog -sv $root/board/$top.sv

set det_top [expr {$top eq "nexys_a7_det_top"}]
if {$wmem eq ""} { set wmem [expr {$det_top && $prog eq "detect"}] }
if {$wmem && !$det_top} { error "-wmem 1 needs -top nexys_a7_det_top" }
set gfx_top [expr {$top eq "nexys_a7_gfx_top"}]
set llm_top [expr {$top eq "nexys_a7_llm_top"}]
if {$llm_top && $prog ne "llmchat"} { error "-top nexys_a7_llm_top runs the chat program: add -prog llmchat" }
set use_mig [expr {$wmem || $gfx_top || $llm_top || $xv6_top}]
if {$use_mig} {
    set ::mig_part $part
    source $root/scripts/mig/mig_ddr2.tcl
    # Vivado 2023.2 crashes in synth_design (EXCEPTION_ACCESS_VIOLATION right after "Finished RTL
    # Optimization Phase 1", the same spot as the clock-constraint crash below) when the MIG IP is
    # part of the synthesis run. So synthesize against its stub and drop its out-of-context
    # netlist into the black box afterwards, with the MIG's own pin and placement constraints.
    set mig_base [file rootname [get_property IP_FILE [get_ips mig_ddr2]]]
    set mig_xdc  [file dirname $mig_base]/mig_ddr2/user_design/constraints/mig_ddr2.xdc
    remove_files [get_files -quiet $mig_base.xci]
    read_verilog ${mig_base}_stub.v
}

# Vivado 2023.2 crashes (EXCEPTION_ACCESS_VIOLATION after "Finished RTL Optimization
# Phase 1") when this design is synthesized with a clock constraint, even with only
# the create_clock line. So by default synthesis runs unconstrained and the XDC is
# applied before opt/place/route. Timing still closes at 100 MHz (WNS +0.214 ns on
# 2026-11-05). -synth_xdc 1 brings back timing-driven synthesis, to retry the crash.
set xdcs [list $root/constraints/nexys_a7.xdc]
set kws_top [expr {$top eq "nexys_a7_kws_top"}]
if {$kws_top} { lappend xdcs $root/constraints/nexys_a7_kws.xdc }
if {$gfx_top} { lappend xdcs $root/constraints/nexys_a7_gfx.xdc $root/constraints/nexys_a7_ddr.xdc }
if {$llm_top} { lappend xdcs $root/constraints/nexys_a7_ddr.xdc }
if {$xv6_top} { lappend xdcs $root/constraints/nexys_a7_ddr.xdc $root/constraints/nexys_a7_eth.xdc $root/constraints/nexys_a7_sd.xdc }
# JTAG debug on Pmod JA (the detector top uses JA for its microphones and builds without it)
if {$top eq "nexys_a7_top" || $kws_top || $gfx_top || $llm_top || $learn_top || $eth_top || $xv6_top} { lappend xdcs $root/constraints/nexys_a7_jtag.xdc }
if {$eth_top} { lappend xdcs $root/constraints/nexys_a7_eth.xdc }
if {$top ne "nexys_a7_top" && !$kws_top && !$gfx_top && !$llm_top && !$learn_top && !$eth_top && !$xv6_top} { lappend xdcs $root/constraints/nexys_a7_eth.xdc $root/constraints/nexys_a7_cam.xdc $root/constraints/nexys_a7_track.xdc $root/constraints/nexys_a7_sar.xdc }
# DDR2: the clock crossing into the MIG's ui_clk, or the idle pins when there's no MIG
if {$det_top} { lappend xdcs $root/constraints/[expr {$wmem ? "nexys_a7_ddr.xdc" : "nexys_a7_ddr_idle.xdc"}] }
if {$synth_xdc} { read_xdc $xdcs }

# the detector top also has the sound tracker (rtl/snd_track.sv), built from beamformer/rtl
set snd_generics {}
set defines {}
if {$kws_top} {
    set snd_generics [list -generic "SND_COEF=\"$root/beamformer/mem/fir_coef.hex\"" \
                           -generic "KWS_HANN=\"$root/spectro/mem/sp_hann.hex\"" \
                           -generic "KWS_TW=\"$root/spectro/mem/sp_twiddle.hex\"" \
                           -generic "KWS_MEL=\"$root/kws/mem/kws_mel.hex\""]
    set defines [list -verilog_define BF_NMIC_OVERRIDE=2]
} elseif {$top ne "nexys_a7_top" && !$gfx_top && !$llm_top && !$learn_top && !$eth_top && !$xv6_top} {
    set ring [expr {$mics eq "ring"}]
    set dtab [expr {$ring ? "delay_tab_ring.hex" : "delay_tab.hex"}]
    set snd_generics [list -generic "SND_COEF=\"$root/beamformer/mem/fir_coef.hex\"" \
                           -generic "SND_DELAY=\"$root/beamformer/mem/$dtab\"" \
                           -generic SND_RING=$ring]
}
synth_design -top $top -part $part \
    -include_dirs [list $root/beamformer/rtl $root/spectro/rtl $root/kws/rtl] {*}$snd_generics {*}$defines \
    -generic "FW_HEX=\"$fw_hex\"" \
    -generic "WEIGHT_INIT=\"$root/$mem/weights.hex\"" \
    -generic "BIAS_INIT=\"$root/$mem/bias.hex\"" \
    -generic "IMAGE_INIT=\"$img_hex\"" \
    -generic CLK_MHZ=$clk_mhz \
    {*}[expr {$det_top ? [list -generic WMEM=$wmem] : {}}] \
    {*}[expr {$baud ne "" ? [list -generic UART_BAUD=$baud] : {}}] \
    {*}[expr {$prog in {sar rtos} ? [list -generic MEM_WORDS=8192] : {}}]
if {$use_mig} {
    set mig_cell [get_cells -hierarchical -filter {REF_NAME == mig_ddr2}]
    # The MIG has its own I/O buffers, but synthesis saw a black box and put an OBUF on each of
    # its output ports too. opt_design merges most of them away, not the clock pair's (its
    # OBUFDS output stays unrouted), and an IO_BUFFER_TYPE constraint can't be given to synthesis
    # (any XDC there crashes it). So take those OBUFs out here and wire the MIG to the ports.
    foreach buf [get_cells -quiet -filter {REF_NAME == OBUF} -of [get_nets -of [get_ports ddr2_*]]] {
        set port_net [get_nets -of [get_pins $buf/O]]
        set mig_net  [get_nets -of [get_pins $buf/I]]
        set mig_pin  [get_pins -of $mig_net -filter {DIRECTION == OUT}]
        remove_cell $buf
        disconnect_net -net $mig_net -objects $mig_pin
        connect_net -hierarchical -net $port_net -objects $mig_pin
    }
    read_checkpoint -cell $mig_cell $mig_base.dcp
    # The checkpoint brings the MIG's XDC along, scoped to the cell. Scoped, its lines for the
    # output-only pins (address, bank, command, clock, ...) land on the cell's pins instead of the
    # top's ports and are lost, so set those ports again here, unscoped (the names match). Ports
    # that already have their constraints are left alone: setting their LOC twice crashes Vivado.
    set fh [open $mig_xdc r]
    set lines {}
    foreach c [split [read $fh] "\n"] {
        if {[regexp {get_ports \{?([A-Za-z0-9_]+(\[[0-9]+\])?)\}?\]} $c -> port]
            && [llength [set p [get_ports -quiet -filter "NAME == $port"]]]
            && [get_property PACKAGE_PIN $p] eq ""} { lappend lines $c }
    }
    close $fh
    set fh [open $outdir/mig_pins.xdc w]; puts $fh [join $lines "\n"]; close $fh
    puts "MIG: [llength $lines] port constraints added at the top"
    read_xdc $outdir/mig_pins.xdc
}
# apply the XDC before writing the checkpoint, so post_synth.dcp opens with its clock
# and pins (otherwise the GUI reports "no timing constraints")
if {!$synth_xdc} { read_xdc $xdcs }
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/utilization_synth.rpt
report_timing_summary -max_paths 10 -file $outdir/timing_synth.rpt

if {$effort ne "default"} {
    # -effort <place directive>. No phys_opt after routing: it crashes Vivado 2023.2 on this design
    opt_design -directive Explore
    place_design -directive $effort
    phys_opt_design -directive AggressiveExplore
    route_design -directive AggressiveExplore
} else {
    opt_design
    place_design
    phys_opt_design
    route_design
}
write_checkpoint -force $outdir/post_route.dcp

report_utilization -file $outdir/utilization.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $outdir/utilization_hier.rpt
report_timing_summary -max_paths 20 -file $outdir/timing.rpt
report_drc -file $outdir/drc.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "TIMING: WNS $wns ns, WHS $whs ns at $clk_mhz MHz"
set fh [open $outdir/timing_summary.txt w]
puts $fh "prog $prog clk_mhz $clk_mhz wmem $wmem WNS $wns WHS $whs"
close $fh

write_bitstream -force $outdir/nexys_a7_$prog.bit
puts "BITSTREAM: $outdir/nexys_a7_$prog.bit"
