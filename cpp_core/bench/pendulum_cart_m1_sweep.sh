#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# The meta loop's truth reading (docs/plans-and-designs/pendulum_cart_bench_plan.md §11.20, stage M1): the rate term's
# scale handed over at fixed values (the angle's and the cart's scales at the brain's own, 1 and 0.2), on four poles,
# with and without a tap every 10 s.  One tab-separated line per cell; n = 20 seeds each, about 17 minutes on 16 cores.
#
#   cpp_core/bench/pendulum_cart_m1_sweep.sh <path to pendulum_cart_p8> [out.tsv]
# The table of 2026-12-17 is docs/plans-and-designs/data/pendulum_cart_m1_rate_scale_sweep.tsv.
set -euo pipefail
bin=${1:?path to the pendulum_cart_p8 binary}
out=${2:-pendulum_cart_m1_rate_scale_sweep.tsv}
echo -e "pole\ttap\trate_scale\tfirst_med\tfirst_worst\tnever\tlast120\tlost\teffort_120_180\teffort_180p\tband_180p" > "$out"
for L in 0.20 0.30 0.40 0.50; do for TAP in 0 10; do for R in 5 10 20 40 80 160 320 640; do
  if [ "$TAP" = 0 ]; then X=""; else X="--tap 10 --relearn 0.02"; fi
  o=$("$bin" --babble none --explore 0 --length0 $L $X --given-values 1,$R,0.2 | grep 'explore x 0')
  a=$(echo "$o" | sed -n 1p); b=$(echo "$o" | sed -n 2p)
  echo -e "$L\t$TAP\t$R\t$(echo "$a" | awk -F'|' '{split($2,f," "); split($4,h," "); print f[1]"\t"f[2]"\t"f[3]"\t"h[1]"\t"h[2]"\t"}')$(echo "$b" | awk -F'|' '{split($2,e," "); print e[5]"\t"e[6]}')\t$(echo "$a" | awk -F'|' '{split($3,g," "); print g[6]}')" >> "$out"
done; done; done
