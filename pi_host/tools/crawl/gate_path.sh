#!/usr/bin/env bash
# gate_path.sh SPEC NAME TRIGGER_CMD...  -- fire one stop path of the missions gate (plan §10.8/§10.9).
#   Starts SPEC (a 40 s hold run, e.g. specs/gate_hold_box.json) through the running mission, waits until the robot is
#   running + 4.2 s (the stepper has the legs), runs TRIGGER_CMD, waits for the run to end, prints why it ended.
#   The 2026-11-24 triggers: `crawl.sh exp abort "gate"`; `ssh picrawler.local touch ~/xaq-ai/pi_host/log/crawl_end_run`;
#   `crawl.sh mark "gate"` (the spec lists `mark` in abort); set_param pose_sequencer engage 0 on picrawler.local:7400;
#   benchd {"verb":"stop"} on picrawler.local:5590 (expect "stopped from outside", end pose frozen);
#   `kill -STOP <mission pid>; sleep 2.5; kill -CONT <mission pid>` (the lease). The link path is a kill -9 of the mission.
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; C="$here/../crawl.sh"
spec=$1; name=$2; shift 2
hyp=$(mktemp); echo "Stop path '$name': the run ends on the trigger within ~1 s, then stand." > "$hyp"
n0=$($C exp status | python3 -c "import json,sys; print(len(json.load(sys.stdin)['done']))")
$C exp run "$spec" --hypothesis "$hyp" --no-wait | head -1
for i in $(seq 200); do
  r=$($C exp status | python3 -c "import json,sys; c=json.load(sys.stdin)['current']; print(1 if c and c.get('running') else 0)")
  [ "$r" = 1 ] && break; sleep 0.1
done
sleep 4.2
echo "trigger: $*"; eval "$@"
for i in $(seq 900); do
  n=$($C exp status | python3 -c "import json,sys; print(len(json.load(sys.stdin)['done']))")
  [ "$n" -gt "$n0" ] && break; sleep 0.1
done
$C exp status | python3 -c "import json,sys; d=json.load(sys.stdin)['done'][-1]; print('ended:', d['why'], '| end pose', d['end'], '|', d.get('card'))"
rm -f "$hyp"
