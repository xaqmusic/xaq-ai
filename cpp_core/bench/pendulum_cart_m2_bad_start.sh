#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# The meta loop's bad-start study (docs/plans-and-designs/pendulum_cart_bench_plan.md §11.23): the loop against the same
# start left fixed, from four starting multipliers, on 0.30 m with and without a tap every 10 s, on 0.50 m with taps, and
# with the bad multiplier handed over at 120 s.  30 runs of 20 seeds x 600 s, about 45 minutes on 16 cores.
#
#   cpp_core/bench/pendulum_cart_m2_bad_start.sh <path to pendulum_cart_m2> <out dir>
# The table of 2026-12-18 is docs/plans-and-designs/data/pendulum_cart_m2_bad_start.tsv.
set -uo pipefail
B=${1:?path to the pendulum_cart_m2 binary}
O=${2:?output directory}
mkdir -p "$O"
K="--tap 10 --relearn 0.02"
one() { name=$1; shift; "$B" --seconds 600 "$@" > "$O/$name.txt" 2>&1; echo "done $name rc=$?" >> "$O/progress.log"; }
for S in 0.0625 0.25 1 4; do
  one p30_knock_loop_$S  --arm loop --forget 0.97 --start $S $K
  one p30_knock_fixed_$S --arm own  --start $S $K
  one p30_quiet_loop_$S  --arm loop --forget 0.97 --start $S
  one p30_quiet_fixed_$S --arm own  --start $S
  one p50_knock_loop_$S  --arm loop --forget 0.97 --start $S $K --length0 0.50
  one p50_knock_fixed_$S --arm own  --start $S $K --length0 0.50
done
for S in 0.0625 0.25 4; do
  one mid30_knock_loop_$S  --arm loop --forget 0.97 --start $S --start-at 120 $K
  one mid30_knock_fixed_$S --arm own  --start $S --start-at 120 $K
done
echo ALL_DONE >> "$O/progress.log"
