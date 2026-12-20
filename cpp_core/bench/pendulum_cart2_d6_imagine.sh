#!/bin/sh
# The two-link rig, attempts in imagination (plan §12.7).  Usage: pendulum_cart2_d6_imagine.sh <bench binary> > table.txt 2>&1
B=${1:-cpp_core/build/pendulum_cart2_d2}
A="--seeds 20 --seconds 1860 --curve 6 --recall --recall_credit 2"
$B --header --driver rest --seeds 1 --seconds 2 | head -1
$B $A --label imagine_1s
$B $A --label imagine_1s_rules_do_not_move --recall_step 0
$B $A --label imagine_1s_wrong_sign --recall_step -0.3
$B $A --label imagine_0.3s --imagine_ticks 16
$B --seeds 20 --seconds 5460 --curve 9 --recall --recall_credit 2 --label imagine_1s_90_minutes
