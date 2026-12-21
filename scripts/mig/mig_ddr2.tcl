# Generate and synthesize the DDR2 memory controller (Xilinx MIG 7 series) for the detector top.
#
#   vivado -mode batch -source scripts/mig/mig_ddr2.tcl
#
# scripts/build.tcl runs this itself when the IP isn't there yet (-wmem 1). The output, an IP
# with its own out-of-context checkpoint, lands in build/ip/mig_ddr2/ and is reused by every
# later build. Delete build/ip to regenerate it (after changing mig_ddr2.prj or Vivado).
#
# Settings (mig_ddr2.prj): Digilent's Nexys A7 pinout and DDR2 timing (MT47H64M16HR-25E, 128 MB,
# 16 bits), 325 MHz memory clock, 4:1 PHY so ui_clk is 81.25 MHz, native user interface with
# 128-bit words, strict ordering (reads and writes leave in the order the bridge sent them),
# 200 MHz "No Buffer" system clock that is also the IDELAY reference, active-low sys_rst.

set part [expr {[info exists ::mig_part] ? $::mig_part : "xc7a100tcsg324-1"}]
set root [file normalize [file dirname [info script]]/../..]
set ipdir $root/build/ip
file mkdir $ipdir

set own_project 0
if {[catch {current_project}]} {
    create_project -in_memory -part $part
    set own_project 1
}
set_part $part

if {[llength [get_ips -quiet mig_ddr2]] == 0} {
    if {[file exists $ipdir/mig_ddr2/mig_ddr2.xci]} {
        read_ip $ipdir/mig_ddr2/mig_ddr2.xci
    } else {
        create_ip -name mig_7series -vendor xilinx.com -library ip -module_name mig_ddr2 -dir $ipdir
        # the MIG reads its settings from a project file inside the IP's own folder
        set ip_folder [get_property IP_DIR [get_ips mig_ddr2]]
        file copy -force $root/scripts/mig/mig_ddr2.prj $ip_folder/mig_a.prj
        set_property -dict [list CONFIG.XML_INPUT_FILE {mig_a.prj} \
                                 CONFIG.RESET_BOARD_INTERFACE {Custom} \
                                 CONFIG.MIG_DONT_TOUCH_PARAM {Custom} \
                                 CONFIG.BOARD_MIG_PARAM {Custom}] [get_ips mig_ddr2]
    }
}
set ip [get_ips mig_ddr2]
generate_target all $ip
# out-of-context synthesis once; build.tcl's synth_design then sees a black box with a netlist
if {![file exists [file rootname [get_property IP_FILE $ip]].dcp]} {
    synth_ip $ip
}
puts "MIG: [get_property IP_FILE $ip]"
