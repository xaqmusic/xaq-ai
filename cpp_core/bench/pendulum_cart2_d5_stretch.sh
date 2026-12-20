#!/bin/sh
# The two-link rig, credit by the stretch (plan §12.6).  Usage: pendulum_cart2_d5_stretch.sh <bench binary> > table.txt 2>&1
B=${1:-cpp_core/build/pendulum_cart2_d2}
A="--seeds 20 --seconds 1860 --curve 6 --recall --recall_credit 1"
$B --header --driver rest --seeds 1 --seconds 2 | head -1
$B $A --label step_0 --recall_step 0
$B $A --label step_0.03 --recall_step 0.03
$B $A --label step_0.3 --recall_step 0.3
$B $A --label step_minus_0.3_wrong_sign --recall_step -0.3
