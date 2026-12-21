#!/bin/sh
# The two-link rig, what the imagined attempts get wrong and two corrections (plan §12.8).
# Usage: pendulum_cart2_d7_imagination_probe.sh <bench binary> > table.txt 2>&1
B=${1:-cpp_core/build/pendulum_cart2_d2}
A="--seeds 8 --seconds 960 --curve 3 --recall --recall_credit 2 --imagine_probe 7"
L="--seeds 20 --seconds 5460 --curve 9 --recall --recall_credit 2 --imagine_probe 7"
$B --header --driver rest --seeds 1 --seconds 2 | head -1
$B $A --label base
$B $A --label every_tick --imagine_block 1
$B $A --label edge --imagine_edge 1
$B $A --label both --imagine_block 1 --imagine_edge 1
$B --seeds 8 --seconds 960 --recall --recall_credit 2 --imagine_probe 7 --disturbance 0 --label no_disturbance
$B $L --label every_tick_90 --imagine_block 1
$B $L --label edge_90 --imagine_edge 1
$B $L --label both_90 --imagine_block 1 --imagine_edge 1
