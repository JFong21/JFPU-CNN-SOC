# Cache size and write-policy study (guide 37)

`sweep.sh` runs the two programs that live in DDR2, `fw/ddrcoremark` (CoreMark, 10 iterations)
and `fw/ddrmnist` (software MNIST, 3 images), in the full-chip simulation for each cache shape
(`CFGS`, as `icache_lines:dcache_lines:write_back`) and collects the firmware's cycle count and
the GPIO cache counters into `results.csv`. Lines are 16 bytes. The run logs go to `logs/` (not
kept). About 30 minutes.

On-chip reference: `make run PROG=coremark` takes 4,207,918 cycles for the same CoreMark.
