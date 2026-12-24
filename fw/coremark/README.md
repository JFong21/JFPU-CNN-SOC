# CoreMark on the jfpu SoC

EEMBC CoreMark (https://github.com/eembc/coremark, commit 96a71e4, Apache 2.0 with the EEMBC
acceptable-use terms in LICENSE.md). `core_list_join.c core_main.c core_matrix.c core_state.c
core_util.c coremark.h` are unmodified. `core_portme.c core_portme.h ee_printf.c` are the
barebones port, changed only where it says "jfpu": time comes from the GPIO cycle counter
(`CYCLES`, `CLK_HZ` ticks a second), no floating point, no `argc`, and characters go to
`cm_putc` in `cm_main.c`, which prints them on the simulation console and watches for
the three checksums of the standard performance run to decide SIM PASS or FAIL.

Two builds of the same sources (fw/Makefile), for guide 37's cache study:

- `coremark`: from the on-chip memory (32 KiB, `link32.ld`), the baseline with no caches
- `ddrcoremark`: from DDR2 through the CPU's caches (`link_ddr.ld`, started by `ddrboot`)

Both run `ITERATIONS` (default 10) iterations. That is far short of the 10 seconds CoreMark asks
for, so the numbers are cycles per iteration for comparing builds, not CoreMark scores.
