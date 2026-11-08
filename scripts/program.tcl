# Program the Nexys A7 over JTAG.
#   vivado -mode batch -source scripts/program.tcl -tclargs build/infer/nexys_a7_infer.bit
set bit [file normalize [lindex $argv 0]]
open_hw_manager
connect_hw_server
open_hw_target
set dev [lindex [get_hw_devices xc7a100t*] 0]
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
puts "PROGRAMMED: $bit"
close_hw_manager
