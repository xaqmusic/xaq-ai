#!/bin/sh
# The two-link rig's prediction reading (plan §12.2).  Usage: pendulum_cart2_d1_prediction.sh <bench binary> > table.tsv
B=${1:-cpp_core/build/pendulum_cart2_d1}
$B --header --seeds 2 --seconds 2 | head -1
for d in 0.3 0; do for tr in falls tumble hold; do for te in falls hold tumble; do $B --train $tr --test $te --disturbance $d; done; done; done
for s in 6 60; do for te in falls hold; do $B --train falls --test $te --seconds $s; done; done
