#!/bin/sh
# The two-link rig, a memory of what was done (plan §12.5).  Usage: pendulum_cart2_d4_recall.sh <bench binary> > table.txt 2>&1
# Each arm prints its learning curve (stretches by when they ended) and then its one-row summary.
B=${1:-cpp_core/build/pendulum_cart2_d2}
A="--seeds 20 --seconds 1860 --curve 6"
$B --header --driver rest --seeds 1 --seconds 2 | head -1
$B $A --label brain
$B $A --label recall --recall
$B $A --label recall_always --recall --recall_use 1 --recall_adjust 0.3
$B $A --label teacher_always --recall --recall_teacher --recall_use 1
$B $A --label teacher_candidate --recall --recall_teacher
$B $A --label teacher_always_one_situation --recall --recall_teacher --recall_use 1 --recall_mie 100
