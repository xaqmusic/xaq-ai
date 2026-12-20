#!/bin/sh
# The two-link rig, the brain (plan §12.3).  Usage: pendulum_cart2_d2_brain.sh <bench binary> > table.tsv
B=${1:-cpp_core/build/pendulum_cart2_d2}
$B --header --driver rest --seeds 1 --seconds 2 | head -1
# The brain and its controls, n = 20.
$B --label brain
$B --label brain_no_coupling --no_coupling
$B --label rest --driver rest
$B --label one_link --driver one_link
$B --label reference_encoder --driver reference_encoder
$B --label model_search_h16 --driver model_search --seconds 60
# What limits it: n = 8 seeds, 240 s (signals).
r() { l=$1; shift; "$B" --seeds 8 --seconds 240 --label "$l" "$@"; }
r base8
r horizon8 --horizon 8
r horizon25 --horizon 25
r horizon40 --horizon 40
r horizon32_block4 --horizon 32 --block 4
r horizon40_candidates2000 --horizon 40 --candidates 2000
r candidates2000 --candidates 2000
r block1 --block 1
r rate_x0.25 --rate_mult 0.25
r rate_x4 --rate_mult 4
r rate_x16 --rate_mult 16
r refine4 --refine 4
r sent_accel --sent_accel
r freeze --freeze
r babble120 --babble 120
r quiet --disturbance 0
r quiet_start0.2 --disturbance 0 --start_deg 0.2
"$B" --seeds 8 --seconds 60 --driver model_search --label model_search_h25 --horizon 25
"$B" --seeds 8 --seconds 60 --driver model_search --label model_search_h40 --horizon 40
