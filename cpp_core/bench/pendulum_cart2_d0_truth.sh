#!/bin/sh
# The two-link rig's truth reading (plan §12.1).  Usage: pendulum_cart2_d0_truth.sh <bench binary> > table.tsv
B=${1:-cpp_core/build/pendulum_cart2_bench}
$B --truth | grep -v '^#'
row() { "$B" --row "$@" | tail -1; }
for c in lqr_truth lqr_enc; do for sd in 2 5 10 15 20; do row --controller $c --disturbance 0.3 --start_deg $sd; done; done
for c in lqr_truth lqr_enc; do for tap in 0.1 0.2 0.3 0.5 0.7 1 3; do row --controller $c --disturbance 0.3 --tap $tap --tap_every 10 --seconds 240; done; done
for d in 0.5 1.0; do row --controller lqr_enc --disturbance $d --seconds 240; done
for g in "0.3 0.15" "0.15 0.3" "0.2 0.2" "0.5 0.5"; do set -- $g; for c in none one_link lqr_enc; do row --controller $c --disturbance 0.3 --l1 $1 --l2 $2; done; done
