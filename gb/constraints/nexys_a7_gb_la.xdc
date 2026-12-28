# ---------------------------------------------------------------------------------------------
# Logic analyzer (build with LA=1). Its stage-1 sample registers (s1, x1 in la_core) load only
# on a sample tick, which is ce here, so like the console's own registers they capture console
# signals at most once per T-cycle, >= 23 clocks after those changed: the same 4 clocks apply.
# The rest of the analyzer runs on this one clock, so it needs nothing else (la/constraints/la.xdc
# is for designs whose capture clock differs from the link clock). scripts/build.tcl reads this
# file only for -la 1 (XDC has no if), after nexys_a7_gb.xdc; gb_seq is the same set as there.
# Not true while the loader owns the ROM (probe rom_own = 1): the ROM's read register then steps
# every clock and cpu_din can follow it, so samples taken during a load may be wrong. The console
# is held in reset then, so this only affects what the analyzer shows, as it does for u_gb.
set gb_seq [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ u_gb/* || NAME =~ u_rom/*) && NAME !~ *joy_s1*}]
set la_s1 [get_cells -hier -filter {IS_SEQUENTIAL && (NAME =~ *u_la/u_core/s1_reg* || NAME =~ *u_la/u_core/x1_reg*)}]
set_multicycle_path 4 -setup -from $gb_seq -to $la_s1
set_multicycle_path 3 -hold  -from $gb_seq -to $la_s1
