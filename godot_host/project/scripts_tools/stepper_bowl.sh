#!/bin/bash
# stepper_bowl.sh — the bowl bench (2026-12-06): each arm x 6 starts set down on the terrain gym's bowl edge (r 14.2 m, spread
# x = -5..5 m, facing +Z = outward, up the bowl), 40 000 ticks.  Progress up the bowl is easy -> roughest terrain (operator's method).
#   usage: stepper_bowl.sh [arm ...]     arm bX runs config sim60_tof8ab_bowl_X; default: bem be b0 bnx (stage 1, stepper alone).
#          stage 2 (the stack with the walker selection): stepper_bowl.sh bsel
#   env: OUT (default ~/xaq_runs/stepper/bowl_<date>), STEPS (40000), JOBS (15), START_R (14.2; the stall wall with the selection
#        sits at ~19.6-20.2 m, ledger 2026-12-06 bowl addendum).
#   Gates per run: WORLD_READY seed == the seed set, diag rows >= ticks/5, exactly one 'test spawn', the arm's levers landed
#   (stepper_expect.py on OGMA_DUMP_PARAMS).  Score with stepper_bowl_score.py <OUT>.
#   Moved from a session scratchpad 2026-12-10 (was bat/bowl.sh + bowl_sel.sh in the 8x8 worktree session).
ROOT=/home/xaqmusic/xaq-ai; TOOLS=$ROOT/godot_host/project/scripts_tools
OUT=${OUT:-$HOME/xaq_runs/stepper/bowl_$(date +%Y%m%d)}; STEPS=${STEPS:-40000}; START_R=${START_R:-14.2}; mkdir -p $OUT
ARMS=("$@"); [ ${#ARMS[@]} -gt 0 ] || ARMS=(bem be b0 bnx)
declare -A EXP=(
  [bem]="pose_sequencer.escape=1,pose_sequencer.escape_model=1,pose_sequencer.explore=1,pose_sequencer.margin_min_m=0.01"
  [be]="pose_sequencer.escape=1,pose_sequencer.escape_model=0,pose_sequencer.explore=1,pose_sequencer.margin_min_m=0.01"
  [b0]="pose_sequencer.escape=0,pose_sequencer.explore=1,pose_sequencer.margin_min_m=0.01"
  [bnx]="pose_sequencer.escape=1,pose_sequencer.escape_model=1,pose_sequencer.explore=0,pose_sequencer.margin_min_m=0.01"
  [bsel]="pose_sequencer.escape=1,pose_sequencer.escape_model=1,pose_sequencer.explore=1,pose_sequencer.margin_min_m=0.01" )
one() { read -r arm i x exp <<< "$1"; port=$(( 8400 + $2 ))
  z=$(python3 -c "print('%.3f'%(($START_R**2-($x)**2)**0.5))"); f=$OUT/${arm}_s$i.jsonl.gz
  env OGMA_PICRAWLER_LOAD_LOG=1 OGMA_PICRAWLER_DIAG_INTERVAL=5 OGMA_DUMP_PARAMS=1 OGMA_PICRAWLER_GYM=terrain OGMA_SEED=$i STEPS=$STEPS \
      OGMA_PICRAWLER_TERRAIN_SPAWN="$x,$z" $TOOLS/run_gain0.sh sim60_tof8ab_bowl_${arm#b} $port $f > /dev/null
  got=$(zcat $f | grep -a -o '"event":"WORLD_READY"[^}]*"seed":"[0-9]*"' | grep -o '[0-9]*"$' | tr -d '"')
  rows=$(zcat $f | grep -a -c '"fwd_v"'); sp=$(zcat $f | grep -a -c 'test spawn'); ok=OK
  [ "$got" = "$i" ] || ok="SEED MISMATCH"; [ $rows -ge $(( STEPS/5 - 2 )) ] || ok="$ok SHORT($rows)"; [ "$sp" = 1 ] || ok="$ok NOSPAWN"
  if [ -n "$exp" ]; then ex=$(python3 $TOOLS/stepper_expect.py $f ${exp//,/ }) || ok="$ok $ex"; fi
  echo "$arm s$i spawn $x,$z rows $rows $ok"; }
export -f one; export TOOLS OUT STEPS START_R
for a in "${ARMS[@]}"; do i=0; for x in -5 -3 -1 1 3 5; do i=$((i+1)); echo "$a $i $x ${EXP[$a]:-}"; done; done \
 | awk '{print NR-1 "\t" $0}' | xargs -P ${JOBS:-15} -I{} bash -c 'l="{}"; one "${l#*	}" "${l%%	*}"' | sort | tee -a $OUT/runs.txt
echo "bowl: $(wc -l < $OUT/runs.txt) runs in $OUT, $(grep -vc ' OK$' $OUT/runs.txt) failed a gate"
