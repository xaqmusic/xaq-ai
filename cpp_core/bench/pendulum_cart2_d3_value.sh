#!/bin/sh
# The two-link rig, the brain's longer view (plan §12.4).  Usage: pendulum_cart2_d3_value.sh <bench binary> > table.tsv
B=${1:-cpp_core/build/pendulum_cart2_d2}
$B --header --driver rest --seeds 1 --seconds 2 | head -1
$B --label brain
$B --label handed_h8_x1/30 --value_oracle 0.0333 --horizon 8
$B --label handed_h8_x1/120 --value_oracle 0.00833 --horizon 8
$B --label handed_h16_x1/30 --value_oracle 0.0333
$B --label handed_h4_x1/30 --value_oracle 0.0333 --horizon 4
$B --label followed --value
$B --label followed_doubt10_keep0.9999 --value --value_doubt 10 --value_keep 0.9999
$B --label plans_h16 --value --value_from 1
$B --label plans_h8 --value --value_from 1 --horizon 8
$B --label horizon8 --horizon 8
