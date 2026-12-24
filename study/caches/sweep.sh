#!/usr/bin/env bash
# Cache size / write-policy sweep: runs the DDR2 programs (fw/ddrcoremark, fw/ddrmnist) in the
# full-chip simulation for each cache shape and collects the cycle and cache counters into
# study/caches/results.csv. ./study/caches/sweep.sh   (about 15 minutes)
cd "$(dirname "$0")/../.."
CFGS=${CFGS:-"16:16:1 64:64:1 256:256:1 1024:1024:1 256:256:0 64:1024:1 1024:64:1"}
out=study/caches/results.csv
echo "prog,icache_lines,dcache_lines,policy,cycles,ifetch,imiss,daccess,dmiss,dwb" > $out
for prog in ddrcoremark ddrmnist; do
  for c in $CFGS; do
    IFS=: read i d w <<< "$c"
    pol=$([ "$w" = 1 ] && echo wb || echo wt)
    log=study/caches/logs/${prog}_${i}x${d}${pol}.txt
    mkdir -p study/caches/logs
    make run PROG=$prog ICACHE_SETS=$i DCACHE_SETS=$d DC_WB=$w RUN_ARGS=+cycles=400000000 > $log 2>&1
    grep -q "SIM PASS" $log || { echo "$prog $c: no SIM PASS, see $log"; continue; }
    # ddrcoremark prints one line; ddrmnist one per image: add them up
    awk -v p=$prog -v i=$i -v d=$d -v pol=$pol '
      { for (k = 1; k < NF; k++) if ($k ~ /^(cycles|ifetch|imiss|daccess|dmiss|dwb)$/) s[$k] += $(k+1) }
      END { printf "%s,%d,%d,%s,%d,%d,%d,%d,%d,%d\n", p, i, d, pol, s["cycles"], s["ifetch"],
            s["imiss"], s["daccess"], s["dmiss"], s["dwb"] }' $log >> $out
    tail -1 $out
  done
done
