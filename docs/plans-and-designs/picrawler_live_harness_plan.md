# The live harness — an experimenter in the loop on the real robot

*Plan, 2026-11-23 (operator + Claude). Design stage: nothing here is built. The operator's ask: replace the slow
cycle of "build a condition in the simulator, run it on the robot, refactor from what the robot did" with a harness
in which a model watches the robot's sensors as they stream, sees a leg jam when the current spikes, looks at the
block through the camera, palpates it with a toe, and tries poses and mechanisms to find out what the problem is
while it is happening. Smaller models (Haiku, Sonnet, or a local model) watch the telemetry and report to a larger
one (Opus or Fable) that makes the decisions.*

*Operator's decisions, 2026-11-23 (later the same day): the remote control is to be as robust and detailed as
possible; the probe window is opened from a dash command; the harness may STOP the robot when set criteria are met.
The HAT cannot relax a servo, so the resting actions are **freeze in place** (the current pause) or **return to the
stand pose**; the rescue pose is for stowing the robot at the end of a session. The camera's cost to the tick is
small (earlier tests and the Godot dash integration); the camera has not worked in recent runs and is debugged as part
of stage 0 (§4.1).*

---

## 0. What the harness is for, and what it is not

The simulator-first cycle produces one verdict per round trip, on a question chosen before the run. The robot's
problems of the last two weeks (silent front pads, the creep, jams at a block that begin with a support that is not
there) were each found only after a run had ended, by reading its logs. A live harness moves the *diagnosis* step
onto the robot, at the moment the event happens, while the evidence is still in the body's pose.

**It is an experimenter, not a controller.** A session ends in one of four products:

1. **A diagnosis stated as an error or a missing observation**, which becomes a gain-0 lever in the ordinary A/B
   (CLAUDE.md §1, §3). "The jam begins when the stepper shifts onto a corner whose pad has been silent since the
   lift" is a product. "When stuck, raise the knee 200 µs and re-step" is not.
2. **A disturbance fact for the simulator** ("the sim is clean in specific ways"): a measured property of the robot
   that the simulator lacks, such as a pad's dead zone under a given load or a block edge that catches the knee.
3. **An instrument script**: a probe that worked once, rewritten as a repeatable tool with marks, the way
   `pi_host/tools/palpate.py` turned hand palpation into an instrument.
4. **A refuted hypothesis**, recorded in the ledger with its context.

The poses the model tries to free a stuck leg are probes that collect evidence. They are never promoted as
behaviour. Two stall reflexes were built and refuted on 2026-11-23 for exactly this reason: a reflex keyed on the
symptom returns the body to the cause. The harness's job is to read what stuck states share at onset.

**Claims stay scaled to the evidence.** A live session is n = 1 in a hand-picked scenario. Its findings are
hypotheses and disturbance facts; promotion still goes through the seed-averaged A/B in the simulator and repeated
runs on the robot (CLAUDE.md §3 rule 7).

## 1. What already exists

Most of the parts are built. The harness is mostly a layer that reads and acts through them.

| part | where | what it gives the harness |
|---|---|---|
| benchd telemetry frame | `tcp://<pi>:5591`, topic `bench`, 10 Hz | mode, `stopped`, `hat_resets`, `vbat`, per-servo `at_limit_s`, `brain.clamped_mask`, `brain.blocked` |
| benchd state feed | `tcp://<pi>:5592`, topic `state`, 50 Hz (`--state-pub`, binds all interfaces) | `us[12]`, `out[12]`, `i_a` (servo current, INA219 ~68 ms average), `fsr[4]`, `tof_m`, `stopped` |
| benchd verbs | `tcp://<pi>:5590`, REQ/REP | `stop`, `resume`, `mark`, `pose.get`; `servo.set` / `pose.set` in `bench` mode only |
| benchd control | `tcp://127.0.0.1:5593`, loopback only | `mode.set`, `pose.recall` (a STOPPED brain-mode robot to a saved pose), `recover.pose` |
| inspector control and diag | ogma_host, TCP 7400 (all interfaces) and ZMQ PUB 7401 | `module_snapshot`, `module_subscribe_diag` (topic `lite` for the EPMs' `last_tle`, `ema_tle`, `nodes`, `baked`) |
| camera preview | ogma_host `--camera --video --listen 0.0.0.0`, ZMQ PUB on 7402 | two planes per frame: the brain's 32×32 input and the camera's native frame; conflated, costs the tick nothing |
| `brain_diag.jsonl` | `dash_run.py` polls the inspector at 5 Hz into `pi_host/log/dashrun_<stamp>/` | `pose_sequencer` (landings, creep, missed, `stall`, `stall_by`, `sag_*`), `terrain_memory`, `touch_memory`, `support_model`, `walker_select` |
| off-robot recorder | `pi_host/tools/tele_record.py` | the frame stream onto the laptop, with explicit `gap` records when `seq` jumps |
| probes | `palpate.py`, `palpate_face.py`, `stall_probe.py`, `pose_hold.py`, `touch_session.py` | palpation with a current guard, free versus blocked current and audio, held poses |

Two properties of benchd matter more than any new code:

- **STOP pauses the brain.** In a brain mode, `stop` freezes every servo at its current pulse, and `ogma_host`
  stops ticking the graph while the state feed says `stopped`. The brain neither learns that its actions do
  nothing nor winds its regulators. `stop` and `resume` work from the calibration channel in every mode.
- **Holding is nearly free, and the body is stable with three feet down.** Geared servos hold harder than they drive,
  so a freeze turns a 300 ms event into a still scene the model can take its time over. The exception is a servo
  frozen *against* a load: it keeps drawing current (PROTOCOL.md "quiet-cook"), so a freeze needs a time limit.

## 2. Architecture: four tiers by timescale

A jam develops in a few hundred milliseconds. A model takes seconds. The tiers are arranged so that no model's
latency ever sits between a stall and the servo's release.

```
  timescale    tier                         runs on        made of
  ─────────    ─────────────────────────    ───────────    ─────────────────────────────────────
  < 20 ms      0  safety                    Pi (benchd)    envelope, slew, rail guard, HAT recovery,
                                                           low battery, operator's SPACE. Unchanged.
  20–200 ms    1  watchers                  laptop         code: thresholds and running medians on the
                                                           50 Hz feed and the diag; emits one line per event;
                                                           may STOP the robot (stage 1)
  1–10 s       2  digesters                 laptop / API   small models: a camera frame described, an
                                                           event window summarised into an event card
  10 s – min   3  experimenter              Claude Code    the large model: hypothesis, next probe, the
                                                           session note
```

**Tier 1 is code, not language models.** A current spike is a threshold; models read 50 Hz numeric streams badly
and at a cost per call. The brain already carries a principled surprise detector, the EPMs' TLE, and the watchers
use it. Small models are used where language or vision helps: describing a camera frame ("a block about one body
length ahead, roughly 4 cm tall, its left edge in line with the front-left toe"), and turning a ten-second window of
forty fields into a short event card before the experimenter reads it.

**Tier 3 runs inside a Claude Code session, with no new agent framework.** The watchers' event stream is followed with
Claude Code's Monitor tool, which wakes the session when a line appears. Digesters are subagents (the Agent tool
with `model: haiku` or `sonnet`). Probes are shell commands. A standalone build on the Agent SDK is a later option,
once the session protocol has settled.

**Digesters get raw windows, never the experimenter's hypothesis.** A subagent handed a hypothesis tends to return
it confirmed. The event card is written from the data alone; the experimenter compares it with the hypothesis.

## 3. The laptop side: `crawl`

One Python package under `pi_host/tools/crawl/`, run on the laptop.

**`crawl tap`, the recording daemon.** Subscribes to the bench frame (5591), the state feed (5592), the
inspector's `lite` diag for the EPMs, and the camera PUB (7402, decimated to 1–2 Hz on disk). Polls
`module_diag` for the stepper's modules at 5 Hz (the rate `dash_run.py` already uses). Holds a ring buffer of the
last 10 minutes in memory and writes everything to `~/xaq_robot_runs/live_<stamp>/` as gzipped JSONL, one file per
source, every row stamped with both the source clock (`t_mono_ms`, `seq`) and the laptop's receive time. Gaps in
`seq` are written as `gap` records, as `tele_record.py` does. Nothing on the robot changes, and nothing is written
to the Pi's SD card (which filled on 2026-11-21).

> ⚠ A second poller on ogma_host's control port shares the host's control thread with `dash_run.py`. With 33
> modules the tick time on the robot is still unmeasured, so stage 0's gate includes reading the tick time with and
> without `crawl tap` attached. If it moves, the tap reads the dash's `brain_diag.jsonl` over ssh instead.

**`crawl` CLI, the query surface the experimenter uses.**

| command | returns |
|---|---|
| `crawl now` | one compact frame: mode, stopped, per-leg pad counts and contact, `i_a`, the stepper's phase and leg, `sag_now`, the latest event |
| `crawl window <t0> <t1> [--fields …]` | rows from the ring buffer, raw, as a table |
| `crawl events [--follow]` | the watchers' event lines (tier 1); `--follow` is what Monitor watches |
| `crawl cam [--at <t>]` | writes the camera's native frame nearest `t` to a PNG and prints its path |
| `crawl mark "<text>"` | benchd `mark` plus a line in the session record |
| `crawl stop` / `crawl resume` | benchd's `stop` / `resume` on the calibration channel (stage 1) |
| `crawl stand` | `remote.recall stand`, guarded (stage 1, §5.2) |
| `crawl policy <event> stop\|note\|off` | the automatic STOP's policy for an event, this session (§5.2) |
| `crawl param <module> <name> [<value>]` | read or set a brain parameter live, with a mark and a read-back (§5.2) |
| `crawl probe begin\|servo\|step\|pose\|lower\|raise\|recall\|end …` | the probe window (stage 2, §5.3) |
| `crawl toe <leg> <dx> <dy> <dz>` | a leg-space toe move, solved on the laptop from the leg model, sent as `probe.pose` |

Every command that acts reads back what the robot did: the command, the realised pulses or state from the next frames,
and the difference. A harness must prove it acted; in one earlier session eight clean-looking results were the
instrument and not the robot.

A Model Context Protocol server wrapping the same calls is a later convenience. The CLI first, because the
Bash tool already reaches it and the commands stay usable by hand.

## 4. The watchers' events (stage 0)

Each event is one line: time, name, leg if any, the values that tripped it, and the window to read
(`crawl window` arguments). Rules use running medians and multiples of the signal's own spread, not constants
tuned to its scale (CLAUDE.md §5 rule 5); the multiples below are starting points to read against the first
recording, not settings.

| event | source | rule (starting point) | why it is on the list |
|---|---|---|---|
| `stall_on` / `stall_off` | state feed `i_a`, 50 Hz | filtered current ≥ 2× its running median over moving ticks, held 3 ticks; off under 1× | the jam's first witness; computed independently of the stepper's shadow stall sense so the two can be compared |
| `stall_shadow` | `pose_sequencer.stall[0]` increments | — | the stepper's own stall count; agreement with `stall_on` is a stage 0 gate |
| `at_limit` | bench frame `servos[].at_limit_s` | > 1 s on any channel | a joint pinned at its envelope |
| `clamped` | `brain.clamped_mask` | nonzero for ≥ 5 frames | the brain asking for a pose the envelope refuses |
| `sag` | `pose_sequencer.sag_now` | ≥ 10 mm | a planted corner falling while another leg is up: a missing support |
| `pad_silent` | state feed `fsr[]` against the stepper's planted set | a planted toe under 20 counts for ≥ 1 s | the creep's precondition (front-left read on 22 % of its planted time, 2026-11-22) |
| `creep` / `missed` | `pose_sequencer.creep`, `missed` increments | — | the stepper's own account of a toe it lost |
| `no_landing` | `pose_sequencer.landings` | no increment for 5 s while the stepper holds the legs | stuck, whatever the cause |
| `surprise` | EPM `lite` diag | `last_tle` ≥ 3× `ema_tle` | the brain's own prediction error spiking; contact with a block should show here |
| `hat_reset` | bench frame `hat_resets` increments | — | brownout |
| `vbat_dip` | bench frame `vbat`, `low_battery` | below 6.6 V or `low_battery` | supply strain that confounds every other channel |
| `gap` | any source's `seq` | a jump | the harness's own loss, which must never read as a still robot |
| `cam_dead` | ogma_host `host_cost.cam_frames`, video PUB | no new frame for 2 s while the config carries the camera | the camera failed silently for eight runs (§4.1) |

Each event also carries a **STOP policy** for the session (§5.2): `stop` (freeze at once), `note` (event line only),
or `off`.

### 4.1 The camera, 2026-11-23: not detected since 2026-11-22

Read from the pulled run logs (`~/xaq_robot_runs/pi_log_*`) and on the robot over ssh:

- Every dash run from 2026-10-27 to 2026-10-31 delivered frames (`host_cost.cam_frames` 964–7 491 by the run's end).
  Every run from 2026-11-22 on delivered **none** (`cam_frames` 0 for the whole run, eight runs), and each logged
  `CameraCapture: geometry probe failed` at start.
- The capture code is unchanged since before 2026-10-31. The probe is a one-frame `rpicam-vid` run of its own, and it
  fails too, so the fault is below ogma_host.
- On the robot now: `rpicam-hello --list-cameras` says **"No cameras available!"**; no process holds the camera (the
  only `rpicam-vid` is the senses-only service's child, exited and unreaped); the kernel log has **no sensor probe at
  boot**, so `camera_auto_detect=1` found nothing on the camera port. `/boot/firmware/config.txt` is dated 2026-08-30
  and the kernel 2026-06-18: nothing in the software stack moved.
- **Most likely the ribbon cable or its connector** (the dates bracket the toe-pad and front-pad work of 2026-11-21/22),
  or the module itself. Next: power off, reseat the ribbon at both ends (the Pi 5's narrow 22-pin connector; contacts
  toward the board's connector contacts), boot, `rpicam-hello --list-cameras`. If it still lists none, swap the
  cable, then the module.
- **Resolved the same night:** the operator found the connector loose and reseated it; after a reboot (detection is
  at boot only) `rpicam-hello --list-cameras` lists the `ov5647`, ogma_host's `host_sensors` verb on 7400 reports
  14.7 fps with 0 dropped, and the video PUB on 7402 delivered 60 frames in 4 s with consecutive `seq` and a correct
  YUV420 preview. `host_sensors` is a live camera check that works on the `--quiet` service and in a run; `crawl
  tap` polls it for `cam_dead`.
- **The host hid it.** ogma_host prints `camera=up` once `fork()` succeeds, before `rpicam-vid` has produced a frame,
  and the child's death is only recorded in an error string nobody prints. The fix, in stage 0: report the camera
  `up` only after the first frame (or `FAILED` with the reader's error after 3 s), print the error string in the
  periodic `host_cost` line, and add `cam_frames > 0` to the dash's preflight checks for a config that carries the
  camera. "A channel that never moves is a dead instrument."

## 5. The remote control: benchd and dash changes

The operator's brief is a remote control as robust and detailed as possible. It has three layers, each opened by the
one before it: **arming** (a dash command on the robot), **run control** (stop, resume, stand, marks, the brain's live
parameters, the harness's automatic STOP), and the **probe window** (servo-level commands while the brain is paused).

The servo HAT cannot relax a servo (PROTOCOL.md, `limp` is a pose). Every resting action is therefore one of:

| action | when | wire |
|---|---|---|
| **freeze** | the default response to any event; "do no more harm this instant" | `stop`: every target becomes the pulse it is at |
| **stand** | a freeze that will last, a freeze against a load, the start of a probe session, the hand-back | `pose.recall stand` (or the run's start pose): staggered, gentle |
| **rescue** | stowing the robot at the end of a session, and nothing else | `limp` |

### 5.1 Arming (dash command)

- **The dash on the robot arms the remote** for the current run: key `p`, with a confirmation line naming what it
  grants. The dash sends `remote.arm {grants, max_s}` on benchd's loopback control socket. Nothing on the network can
  arm it. SPEC §1.1's line holds (nothing on the network starts a brain or sets the mode) and is amended: once the
  operator arms the remote at the robot, the network may move the robot within benchd's guards.
- `grants` is a set the dash chooses with the operator: `run` (§5.2) and `probe` (§5.3). Default on `p`: both.
- **Disarm:** `p` again, the run's end, benchd restarting, a return to `bench` mode, or `max_s` (default: the run).
  Disarming never moves the robot; any open probe window closes as in §5.3.
- **The operator's SPACE and the dash's keys always win.** A dash `stop` or `resume` is never refused because of the
  remote, and an operator's `stop` closes any open probe window.
- Telemetry: `remote {armed, grants, armed_s, client, last_verb, last_verb_age_ms, probe_open, probe_s, refusals}` in
  the bench frame; every remote verb and its reply is in benchd's local record and in `crawl`'s session record.

### 5.2 Run control (grant `run`)

While the remote is armed with `run`, the calibration channel accepts, in a brain mode:

| verb | args | effect |
|---|---|---|
| `stop` / `resume` | — | as today (both already work from the calibration channel in every mode) |
| `remote.recall` | `name` in the allowlist (`stand`, the run's start pose) | `pose.recall` from the network: refused unless STOPPED; staggered and gentle as today; **with a current guard** (below); leaves the robot STOPPED |
| `remote.hold_limit` | `s` | the freeze's hold limit for this run (default 8 s) |
| `mark` | `text` | as today |

**The current guard on every pose move made from the network.** benchd records the bus current before the move;
a rise of more than `move_i_guard` amps over it (or `at_limit_s` on the moving channel) freezes the move where it is
and records `move_guard`. A stand recall is a motion, and PROTOCOL.md warns that a pose move can catch a leg on
whatever caused the stop; the guard bounds that.

**The hold limit, on the robot.** A freeze held past `hold_limit` with the bus current above its quiescent level, or
with any channel's `at_limit_s` rising, is a servo cooking against a load. benchd then recalls `stand` itself (guarded
as above) and records `hold_limit`. A freeze with a quiet current is held until the operator or the harness acts. The
limit lives in benchd, so it holds if the laptop or the wifi does not.

**The brain's live parameters.** ogma_host's inspector control port (7400) already takes `set_param` on any
`HotMutable` parameter (the dash's tempo, `engage` and `engage_follow` rows use it). `crawl param <module> <name>
<value>` uses the same verb, writes a mark first and reads the value back after. A parameter changed in a run is a
lever changed mid-run; the session note lists every change with its time ("parameters are handles for higher loops").

**The harness's automatic STOP.** `crawl tap` evaluates the §4 events at 50 Hz and sends `stop` on every event whose
session policy is `stop`. It is a freeze only: the harness never resumes on its own and never moves the robot without
the experimenter's command. Targets: under 150 ms from the current rise to the freeze, measured in benchd's own record
(the INA219's ~68 ms average is most of it). Defaults for a block session: `stop` on `stall_on`, `at_limit`, `sag` ≥
15 mm, `no_landing`; `note` on the rest. benchd's own guards are unchanged and do not depend on the harness.

### 5.3 The probe window (grant `probe`)

The probes need the servos while the brain is paused. Today benchd refuses `servo.set` and `pose.set` in a brain
mode, and that refusal stays correct for a brain-rate stream. The window is a narrow, time-limited exception.

**Opening.** `probe.begin {max_s}` from the calibration channel, accepted only with the remote armed with `probe`
and the robot STOPPED in `dev`. The brain stays paused for the whole window (the graph does not tick, so nothing
learns and nothing winds). The pulses at the moment of opening are stored as the **frozen pose**.

**Verbs while it is open** (all under the driver's envelope and slew, the 30 commands/s guard, and the per-move
current guard of §5.2):

| verb | args | effect |
|---|---|---|
| `probe.servo` | `ch`, `us` | one channel to a pulse, at the pose slew |
| `probe.step` | `ch`, `dus` | one channel by a signed step from where it is |
| `probe.pose` | `us[12]` (`null` = leave) | several channels, staggered as `pose.set` |
| `probe.lower` | `ch`, `step_us`, `dt_ms`, `until_fsr` (leg, counts), `until_di_a`, `max_travel_us` | **closed loop on the robot**: steps one joint until the leg's pad crosses `until_fsr`, or the current rises by `until_di_a`, or the travel runs out; replies with the end condition, the travel, and the pad and current trace. Palpation without the wifi in the loop |
| `probe.raise` | `ch`, `dus` | the reverse move after a `probe.lower`, at the pose slew |
| `probe.recall` | `name` (`stand`, the start pose, `frozen`) | a saved pose, guarded |
| `probe.end` | `return` | closes the window (below) |

`probe.lower` runs in benchd at the 50 Hz tick, so a touch or a stall ends the descent within one tick of the
reading, wherever the experimenter is. Leg-space moves ("the front-left toe 10 mm up and 15 mm forward") are computed
on the laptop from the leg model and the servo map (`ogma/hw/LegModel.hpp`, `calib/servo_map.json`, as
`palpate.py`'s planar FK does) and sent as `probe.pose`. benchd never trusts the client's kinematics, only its own
envelope.

**Time limit.** The window closes itself after `max_s` (default 90 s) or 15 s with no probe verb. A self-closing window
returns to the frozen pose (if that move trips the current guard, to `stand`) and leaves the robot STOPPED.

**Closing,** `probe.end {return}`:

- `frozen` (default): ramp back to the frozen pose, then STOPPED. The brain resumes (SPACE or `crawl resume`) on the
  body it paused on, so its efference copy, its phase and its terrain memory are true again.
- `stand`: recall the stand pose, then STOPPED. The brain resumes from a known-good body, as after the dash's R
  ("a recovery that restores state restores the fault": recover to a known-good pose).
- `here`: leave the robot where the probe put it. The brain resumes on a body that moved without it, which is an
  experiment ("does the stepper recover from this pose?") and is named as one in the session note.

Returning to the frozen pose may reproduce the jam. That is information: a jam that recurs from its own pose is a
jam of the pose, and one that does not depended on the motion into it.

**Why the brain does not run in shadow during a probe.** If the graph kept ticking while its commands were blocked, its
regulators would wind on motion it did not command, and the damage would show at the hand-back as the brain's fault
("a muted controller keeps integrating"). Shadow during a probe is allowed only as a named experiment about that
winding.

### 5.4 Tests (in `pi_host/tests/`, and on the stand before the floor)

- Every remote verb refused while disarmed, after disarm, in `bench` mode, and (for the probe verbs) while not
  STOPPED or with the window closed or timed out.
- The operator's dash `stop` closes an open probe window, and `resume` from the dash is never refused by the remote.
- The move guard freezes a recall and a probe move on an injected current rise.
- The hold limit recalls `stand` on a frozen robot with a high current, and leaves a quiet one alone.
- `probe.lower` ends on the pad threshold, on the current rise, and on the travel bound, each within one tick of the
  reading (injected feed values), and its reply's trace matches the record.
- `probe.end frozen` lands within the slew's tolerance of the frozen pulses before `resume` is accepted.
- The brain's tick count is unchanged across a probe window.
- On the stand: one blocked joint (`stall_probe.py`'s method) trips the move guard; one `probe.lower` onto a block
  ends on the pad.

## 6. The session protocol

**Before.** The config and its commit (the dash on the robot and the brain on the same commit), the scenario (the
block, its height, where the robot starts), the one hypothesis under test if there is one, and the session
directory. The operator is at the robot with SPACE under a finger for every stage after 0.

**During.** Every probe is preceded by a `mark`. Every claim made live quotes raw rows (`crawl window`), not a
summary. When the experimenter reads a camera frame through a digester, the frame's path goes in the note so the
operator can check it.

**After.** A session note in the run directory, written the same day:

- the events, in order, with the windows read;
- each probe: what was commanded, what was realised, what it showed;
- the diagnosis, as an error or a missing observation, with the evidence for and against;
- products, sorted into the four kinds of §0: a proposed lever (with its gain-0 guard), a disturbance fact for the
  simulator, an instrument script, a refuted hypothesis;
- what the session could not tell apart.

The ledger gets the verdicts; the note stays as the evidence.

## 7. Stages and their gates

Each stage is promoted only when its gate passes, in the order the robot's safety needs.

**Stage 0: observe.** `crawl tap`, the CLI's read commands, the watchers, `crawl cam`. No command authority.
The experimenter watches a stepper run over blocks and annotates it live; the operator compares the annotations with
what they saw.

- Gate: one full run over blocks recorded with no unexplained gap; every event line traceable to its rows;
  `stall_on` agrees with the stepper's shadow stall count (onsets within 200 ms, or the disagreement explained);
  the robot's tick time unchanged with the tap attached; the camera frame at a `stall_on` shows the leg and the
  block.
- Robot changes: the camera back (§4.1: the ribbon, then the host's honest status and the dash preflight check). The
  dash already starts ogma_host with `--camera --video --listen 0.0.0.0` for every config whose `body_env` carries
  `OGMA_PICRAWLER_CAMERA_ROBOT=1`, which every `__2w` config does.
- The camera's tick cost is expected to be small (operator: earlier tests and the Godot dash); stage 0 confirms it
  from `host_cost` once frames flow, since the recent runs' cost lines were taken with a dead camera.

**Stage 0 status, 2026-11-23: built, not yet gated.**

- **`pi_host/tools/crawl/`** (`pi_host/tools/crawl.sh <command>`): `wire.py` (the wire formats, the video decode, a
  numpy-only PNG writer, the leg mirror), `events.py` (the watchers, one `Watchers` object for live and replay),
  `tap.py` (the recorder and query server), `cli.py`, `replay.py`. Tests: `pi_host/tools/tests/test_crawl.py`
  (17, including the tap end to end against fake publishers on localhost); the dash's suite still passes (39).
- **Event levels.** Replaying the runs of 2026-11-22/23 put `creep` at up to 560 and `pad_silent` at ~100 per
  seven-minute run, so the live stream (`events.log`, `crawl events --follow`) carries alerts and context line by
  line and the counts as a digest every 10 s; `events.jsonl` keeps everything.
- **Replay evidence (stall watcher against the stepper's shadow count).** The one run with the shadow stall sense on
  (`dashrun_20261123_162832`, `__ths`): 2 watcher onsets, 2 shadow onsets, both matched, same leg and phase (sim fl =
  phys FR in a lowering; sim fr = phys FL in a shift), the shadow count seen 86 and 183 ms later (the diag's 5 Hz).
  The `__2w__fc20` run (no shadow sense) has 32 watcher onsets: jams the stepper did not count.
- **Live check (robot idle, senses service):** state 50 Hz, bench 10 Hz, video 15 fps, the three EPMs' lite diag,
  host 1 Hz, the diag tail following the newest dash run; `cam`, `window`, `events`, `now` answer; SIGINT gzips the
  record and the remote tail exits. Two fixes came out of it: lite subscriptions are made once per host process
  (a reconnect had doubled them), and `surprise` also needs the EPM's own `novelty_threshold_now`.
- **The host's camera status** (§4.1): `camera=up` only after the first frame (4 s wait, the reader's error printed
  otherwise), `cam_up` in `host_cost`, `CameraCapture::frames()` read under its lock; the dash's preflight warns
  (not blocking) when the senses service's camera delivers no frames. Syntax-checked here; needs a build on the
  robot.
- **First live run, `blocks1` (2026-11-23 night, `__ths`, 947 s, battery):** started from the harness through
  `dash_run.RunController` on the Pi (the USR button's path: the last dash run, its preflight, countdown and guards);
  rhythm walker 142 s (headed under a table, moved by hand), then the legs handed to the stepper by the harness
  (`pose_sequencer.engage` 1 through the inspector's `set_param`, marked, read back), 788 s at a cardboard packing
  segment fixed on a cardboard sheet; ended for a low battery. Records: `~/xaq_robot_runs/live_20261123_182613_blocks1`
  and `pi_log_20261123c/dashrun_20261123_232928`.
  - **Completeness: passes.** The live events equal the replay of the dash's own record for every type both see; the
    diag tail lost 3 of 4 669 rows at the switch to the new run. The 4 584 "missing" bench frames were phantom:
    benchd numbers its `status` replies with the frame counter and the run controller polls it (9.6 Hz received, no
    interval over 150 ms). Bench loss is now judged by the frame's own clock.
  - **Stall watcher against the shadow count: 1 of 3 live; 3 of 3 after a fix.** The watcher's median had learned over
    the walker's strained minutes (1.05 A) and was 0.34 A fifty seconds after the hand-over, against the stepper's
    0.24 A, so two stalls peaking near 1.5 A crossed the stepper's threshold (1.22 A) and not the watcher's (1.70 A).
    The median now relearns when the legs change hands; the replay matches all three, the watcher 169–232 ms ahead of
    the diag. Both earlier runs still match.
  - **The camera at a stall cannot show the leg.** The camera looks forward and the legs are out of its view; the
    gate item "the frame shows the leg and the block" was wrong for this mount. What the frame gives is where the
    robot is (the wall, the cardboard sheet, a block edge), and the 32x32 the brain sees barely carries the block.
  - **Tick time: confounded.** `host_cost` median 8.5 % of budget against 6.2–6.3 % in the two earlier `__2w__fc20__lts`
    runs, no overruns, a lower worst case; but the camera delivered frames in this run and in neither earlier one, so
    the tap's eight lite subscriptions and the camera are not separated. One run with the camera and without the tap
    separates them.
  - **Other fixes:** video bursts only around jam-type alerts (a phantom gap every 0.2 s had kept the burst open, 276 MB);
    `vbat_dip` under 6.45 V with re-arming above 6.7 V (6.6 V fired 32 times: the pack sags there on every strained
    stride). 21 tests now.
  - **What the run showed (n = 1, hypotheses):** servo current under the rhythm walker median 0.99 A, over 2 A 15 %
    of the time (one HAT reset 11 s in; the pack at 6.4–6.6 V), under the stepper median 0.31 A, over 2 A 0.1 % (the
    pack back to 7.7 V); the stretches differ (rug and a table versus the blocks). `sag` fired 76 times and
    `no_landing` 7 in 788 s of stepping, so their proposed STOP policies (§5.2) would have frozen the robot about every
    10 s: the stage 1 defaults need revising.
  - **The operator's account, and what it corrected.** The stepper cleared the blocks and, having no turning reflex,
    walked straight into the wall; a front leg stepping into it is the likely cause of the 665 s stall (the body
    pushing for 0.8 s at up to 2 A with one pad reading, released when the leg lifted). Read without that context, the
    stall looked like the simulator's "support that is not there" pattern; with it, it is a wall contact. The frames
    at 661 s and 665 s do show the wall close (a baseboard filling the frame); I read them as "at the blocks", having
    been told the robot had been placed there. Then the operator placed it before the blocks again, and saw what looked
    like a brownout leaving the servos in a bad state. **The record shows no second HAT reset** (the count stays 1, A4
    never shows the reset reading, the outputs equal the commands): from 1146 s to 1188 s **the stepper froze**. All
    twelve commands exactly constant while the brain ticked at 50 Hz, the stepper in its `shift` phase with no landing
    after #350, a diagonal pair bearing (phys FR and RL, the two constant pads); on every tick the planner found no
    plan (`plan_none` +2 131), every leg was skipped for no margin (`skip_nomargin` +2 120 each), and the shift was
    refused (`shift_blocked` +2 131), the support model at 2 legs and a margin of −0.1 m. The stepper's own
    `deadlock_ticks` stayed 0. (Operator, on reading this: the frozen stepper was taken for a HAT issue at the time.)
    The careful stepper's "freeze" on stairs was traced in the simulator to Godot sleeping
    the bodies (2026-11-17); this one is in the commands, on the robot.
  - **The harness was blind for the last 14 minutes.** The live watch was narrowed at ~350 s through `| awk`, and mawk
    buffers a pipe's input: no alert reached the experimenter after that, and "no stalls so far" at 661 s was answered
    from `now` snapshots while two shadow stalls had already happened. `crawl events --follow --no-digest` now filters
    itself; never put a shell filter after it.
- **Gate verdict for stage 0: not yet passed.** Passed: completeness, the stall watcher against the stepper (after the
  relearn fix, on replay). Failed in this run and fixed: the live stream reaching the experimenter. Not separated: the
  tick time. Corrected: the camera item. Next: one more run over the blocks with the fixed tap, the live stream read
  unfiltered, and the camera on without the tap for the tick-time comparison.

**Superseded 2026-11-23 by §10.7 (missions): the stages below are kept for their content, in the new order there.**

**Stage 1: arming and run control** (§5.1, §5.2). The dash's `p`, `remote.arm`, `remote.recall` with the move guard,
the hold limit in benchd, the remote telemetry block, and in `crawl`: `stop`, `resume`, `stand`, `mark`, `param`, and
the automatic STOP with per-event policies.

- Gate: the §5.4 tests for arming, run control, the move guard and the hold limit pass; from current rise to the
  harness's freeze under 150 ms in benchd's record; resume after a harness freeze shows no transient beyond an
  operator's SPACE; one floor run over blocks with the automatic STOP on `stall_on`, every freeze followed by the
  experimenter's `stand` or `resume`, and the operator's SPACE never refused.
- Robot changes: benchd (arming, `remote.recall`, the guard, the hold limit) and the dash (`p`).

**Stage 2: the probe window** (§5.3). Palpation of the obstacle in place, single-joint moves, leg-space toe moves,
pose changes, all with the brain paused.

- Gate: the §5.4 probe tests pass, on the bench and then on the stand; one probe window on a blocked joint trips the
  move guard and returns to the frozen pose; one `probe.lower` onto a block ends on the pad.
- Robot changes: benchd (the window and its verbs).

**Stage 3: hand-back experiments.** The experimenter tests a diagnosis live: freezes at onset, probes, returns
`freeze` or `here`, resumes, and checks whether the diagnosed cause predicts the next jam. A diagnosis that predicts
the next jams is ready to become a lever in the simulator; one that does not goes back to stage 0's question.

The first target, once stage 0 stands: the open question of 2026-11-23, what the jams at a block share at onset.
Stage 0 alone reads that from live events and frames, sooner than another simulator battery.

## 8. Decisions

**Decided (operator, 2026-11-23):**

1. **The remote is opened from a dash command on the robot** (§5.1), which amends SPEC §1.1 as stated there. The
   amendment goes into the port doc's SPEC §1.1 and PROTOCOL.md with the stage 1 build.
2. **The harness may STOP the robot** on set criteria (§5.2). It freezes only; it never resumes or moves the robot by
   itself.
3. **Resting actions:** freeze, or return to stand. Rescue is for stowing. The hold limit returns to stand (§5.2).
4. **The camera's cost is small**; the camera is repaired in stage 0 (§4.1).
5. **Missions (§10):** short (30–60 s) experiments set up by the harness from start to finish, in stepper-start configs, on a
   bench supply with a slack suspension and a webcam over the zone; the agents get authority inside an envelope enforced on the
   robot, widening on evidence.

**Open:**

6. **The hold limit's numbers**: 8 s by default, and the current that counts as "against a load" (the quiescent
   stand current read from the first stage 1 run).
7. **The default STOP policies** for a block session (§5.2 proposes them), to be revised after the first stage 0
   recording shows each event's rate.
8. **Which models.** Haiku for camera frames and event cards is the starting proposal; a local model is possible for
   the digester tier if the session must run without the network, and not otherwise needed.

## 9. Risks

| risk | guard |
|---|---|
| a model misreads numbers | live claims quote raw rows; digesters summarise, the experimenter reads rows before a claim |
| confirmation | digesters never see the hypothesis (§2); the session note lists the evidence against |
| the harness reports what it sent, not what happened | every acting command reads back realised state (§3) |
| wifi loss read as a still robot | `gap` records; a STOP on the robot is unaffected by the link |
| a frozen servo cooking against a load | benchd's window timeout and the hold limit; `at_limit` event |
| tuning to one block | products are hypotheses; promotion needs the simulator A/B and repeated robot runs |
| recovery moves drifting into behaviour | §0: probes are evidence; only an error or a sensor becomes a lever |
| extra load on the robot | stage 0 gate measures tick time with the tap attached |

## 10. Missions: short experiments under the harness's authority (operator, 2026-11-23)

**The operator's frame: control the robot as if it were on Mars.** The robot does not roam until far more of its
autonomy is built. Each test is short and set up by the harness from start to finish. The agents get control
authority at the timescales they can work at, and enough confidence in the system to run experiments without the
operator watching every moment. The operator helps with observations and resets.

blocks1 showed why. The stack's configs start the run in LPG walker mode, which covers a lot of ground fast: it
headed under a table before the stepper was engaged. Then the stepper ran for minutes with no turning reflex and
walked into the wall. A model that reads a record in 1–3 minutes cannot supervise that.

### 10.1 The unit is an experiment, a bounded command sequence

An **experiment** is a spec the experimenter writes and the harness executes:

| field | meaning |
|---|---|
| `config` | a **stepper-start** config (10.4): the stepper owns the legs from the first tick |
| `start` | the start pose (`stand`) and the scene (`flat`, `block@20cm`, …, and the operator's placement note) |
| `duration_s` | 30–60 s to start with; **benchd caps it** (10.2), whatever the spec says |
| `schedule` | optional timed steps the harness sends during the run (`t=20 s: set_param pose_sequencer tempo 1`) |
| `abort` | the watcher events that freeze this experiment (on top of the robot's own envelope) |
| `end` | `stand` (default) or `frozen` |
| `brain` | `fresh` (default: a new brain per experiment, so each run is a seed) or `continue` (resume the paused brain of the last experiment, for learning across runs) |
| `hypothesis` | kept in a separate file; the digesters never see it (§2) |

`crawl exp run SPEC` runs **preflight → start the brain paused → resume → T seconds → freeze → stand → report**,
and exits when the robot is STOPPED in a known pose. The experimenter does not steer during a run: an LLM's
latency is seconds, a footfall is a fraction of one. The live actions are aborts, and code makes them. Anything
the experimenter wants to change mid-run goes into the `schedule` before the run, like a command sequence uplinked
to a rover. The experimenter's loop runs at its own timescale between runs: read the report, decide, write the next
spec. That is 2–4 minutes per experiment.

### 10.2 The envelope lives on the robot

Every limit that keeps the robot safe holds if the laptop, the wifi or the model stops. benchd enforces them; the
harness only asks.

- **Session grant.** The operator arms a session at the robot (the dash's `p`, §5.1; or a long press on the USR
  button when the dash is closed) for a number of minutes and a set of grants (`exp`, later `probe`). Nothing on the
  network can extend it.
- **The run deadline.** `exp.begin {max_s}` is refused above the operator's cap (default 60 s). At the deadline
  benchd freezes and recalls `stand` itself, whether or not the laptop is still there.
- **The lease (dead man's switch).** During a run the harness sends `exp.alive` at 5 Hz. With no `exp.alive` for
  1 s, benchd freezes. A rover that loses its link goes to a safe state; so does this robot.
- **The walker never takes over in an experiment.** The stepper hands the legs back to the rhythm on a tilt
  (`tilt_disengage`), and the walker selection may want them back. In a stepper experiment either would let the LPG
  walk off. benchd (from the brain command stream) and the harness (from `engage` in the diag) freeze when the
  stepper's `engage` drops below 0.99.
- **Unchanged from §5.2:** the current guard on every pose move, the hold limit back to `stand`, benchd's own guards.
- **The operator always wins.** The USR button becomes STOP/resume for every brain-mode run, not only for runs it
  started (blocks1 had no SPACE key with the dash closed); the dash's SPACE as before. Neither is ever refused.
- **The zone.** The webcam (10.5) tracks the robot in the test zone. Leaving it freezes the run. This is the
  operator's eye moved into code: a safety stop for the experimenter, **never an input to the brain** (§5.2 of
  CLAUDE.md, no oracle).

### 10.3 Confidence: the harness proves itself before it gets authority

Each session starts with a preflight the harness runs on itself, and it gets the grant only if every item passes:

| proof | how |
|---|---|
| the watch delivers | a `crawl mark` comes back through the live event stream within 1 s, and a heartbeat line has arrived (blocks1: blind for 14 min) |
| STOP lands | `stop` on a stood robot: `stopped` and constant `us` in the feed within 150 ms |
| the lease bites | the harness stops sending `exp.alive` on a stood robot; benchd records `lease_lost` and freezes within 1.2 s |
| both cameras live | the robot's frame and the webcam frame each younger than 1 s, and they differ from 1 s earlier |
| supply in band | the rail and pack voltage within the bench supply's band |
| the robot is where the spec says | in the zone, in `stand`, STOPPED |

**Autonomy widens on evidence.** Three steps, each promoted by its own record:

1. **Supervised**: the operator watches every experiment and confirms each start with a key.
2. **Batched**: the operator approves a list of specs; the harness runs them back to back and calls the operator only
   for resets and aborts it cannot recover from.
3. **Unattended**: the harness runs within the session grant; the operator is called by notification.

The step from 1 to 2 needs every abort path to have fired on the robot at least once and ended in `stand` with no
help (deadline, lease, STOP, current guard, `engage` drop, zone), and 10 experiments in a row with no operator
intervention.

### 10.4 Stepper-start configs

A stepper-start config is the stack of record with one change: `pose_sequencer.engage` 1 from tick 0
(`engage_follow` 0, so the walker selection stays in shadow). The LPG still runs underneath, blended out. Before the
robot: a 60 s simulator run from `stand` on flat ground and before a block, to show that the stepper starts walking
from a stood body without the walker having run first, and what distance a minute covers. That distance sets the zone
and how many experiments fit between resets.

### 10.5 The test zone

- **Power: the bench supply on a long lead, carried by the suspension.** It takes the battery out of every run: no
  brownout at the end of a session, no voltage drift across experiments. Set it to the pack's working voltage (7.4–7.6
  V; the pack was 7.7 V full, 6.4 V low) with a current limit above the walker's spikes. On the supply, the brownout
  model and the walker selection see no outages, which stepper experiments do not need.
- **The suspension must be slack.** It catches a fall and carries the lead's weight; it must never carry the robot. A
  line that takes load unloads the legs, and the pads publish touch at 20 counts. **Neutrality check, once per setup:**
  pad readings and stand current with the line attached against detached, on the floor in `stand`
  ("contact reporting is not free": an instrument that changes the physics shows only in this kind of check).
- **The webcam over the zone,** recorded by the tap on the laptop clock and mapped to the Pi's. It shows what the
  robot's camera cannot: the legs, the body against the block, the line. A marker on the robot's back gives a
  position track, so "did it cross the block" and "did it leave the zone" are numbers. **Built 2026-11-24**
  (`crawl/zone.py`, below §10.8): a Logitech (`/dev/v4l/by-id/usb-046d_0825_*`) looking straight down on the robot and
  blocks 2 and 3; `/dev/video0` is the laptop's own camera and is never picked. The marker and the track are not built.
- **The rig as set up on 2026-11-24:** the bench supply on a long lead hanging from above; **no suspension**. For the
  first session the chassis rests on a 70 mm box, so the legs swing free of the box and the toes' reach to the floor
  can be tested; the operator changes the box as needed. The box does the suspension's job for the abort-path tests
  (a robot that cannot walk off cannot fall), and it is not neutral either: the robot is not carried by its legs.
- **Resets.** The stepper is slow, so several experiments can run from where the last one ended. When a reset is
  needed (out of the zone, fallen, the next spec needs the start mark), the harness asks the operator by
  notification and waits STOPPED in `stand`.

### 10.6 The report card, after every experiment

`crawl exp` writes one card per run, in code, from the record: the spec, the preflight, the events, distance
and heading from the webcam track, current and supply, the stepper's counters (plans, skips, `shift_blocked`, stalls,
sags), and frames from both cameras at the start, at each alert and at the end. A digester (Haiku or Sonnet) is given
the card's raw data and frames, **not the hypothesis**, and writes what it sees. The experimenter reads the card,
then the digester's account, then decides.

Two watchers come with it, both tested by replaying blocks1:

- **`cmd_frozen`**: the brain ticking with its commands exactly constant for 3 s, the stepper engaged, not STOPPED.
  It names the freeze of blocks1 (1146–1188 s) live; the operator took that freeze for the HAT.
- **`heartbeat`**: one line every 30 s with walker, landings, current and supply, so silence on the stream means a
  broken watch, never a quiet robot.

### 10.7 Revised stages (replace §7's stages 1–3)

- **Stage 1: missions.** benchd: the session grant, `exp.begin`/`exp.alive`/`exp.end`, the deadline, the lease, the
  `engage` freeze, `remote.recall stand` with the move guard, the hold limit, the USR button as STOP for every run.
  Laptop: `crawl exp`, the preflight proofs, `cmd_frozen` and `heartbeat`, the webcam in the tap, the report card,
  the stepper-start config (simulator-checked first). **Gate:** every abort path fired on the robot held by the
  slack suspension, each ending in `stand`; then five supervised floor experiments of 30–60 s.
- **Stage 2: batched and then unattended missions** (10.3's steps 2 and 3).
- **Stage 3: the probe window** (§5.3), inside an experiment: `freeze` at an alert, probe, return, resume.
- **Stage 4: hand-back experiments** (§7's old stage 3).

### 10.8 Status, 2026-11-23 (late night): the laptop side built, not yet run on the robot

**Built and tested** (78 tests in `pi_host/tools/tests/`; `test_exp_session.py`, `test_mission.py` new):

- **`crawl mission`** (`crawl/mission.py`): holds the ssh link to the robot and the lease (a line every 0.2 s); runs
  the preflight on the laptop (a mark must come back on the tap's stream, the state feed younger than 1 s); turns the
  tap's watcher events named in the spec's `abort` list into aborts; copies the robot's record back after each run and
  builds the card. `crawl exp run SPEC [--hypothesis FILE]`, `crawl exp status|abort`, `crawl stand`, `crawl stow`.
- **`exp_session.py`** on the robot (plain `python3`, no build): one process per session. Opens with the dash's
  preflight, the start pose and benchd in `dev`; each experiment gets a fresh brain, the spec's parameters set while
  STOPPED (a stepper run sets `pose_sequencer.engage` 1 and `engage_follow` 0, so no new config is needed), then
  resume; ends with a freeze, the brain stopped, and `stand` recalled with a current guard. Between experiments the
  robot stands in `dev`, STOPPED, with no brain (benchd has no calibration deadman in a brain mode). Stow: bench mode,
  rescue pose, the senses-only service back.
- **The envelope, held in `exp_session` until benchd carries it:** the robot's cap (60 s, `pi_host/calib/mission.json`
  may lower it), the lease (1 s), the link (EOF or SIGHUP ends the run, then stows), `engage` below 0.99, tilt past the
  spec's limit (default 45°), a bus current held past the spec's limit (default 3 A for 0.5 s), a HAT reset, the brain
  exiting, and a STOP from anyone else (ends the run without moving the robot). `touch pi_host/log/crawl_end_run` ends a
  run from the robot. **The brain dies with the session process** (`PR_SET_PDEATHSIG`, a `die_with_parent` option on
  `dash_run.RobotIo.spawn_host`, off for the dash), and benchd in `dev` freezes 200 ms after the brain goes quiet, so a
  killed session cannot leave a brain driving.
- **Two watchers:** `cmd_frozen` (fires once on blocks1, at 1148.96 s, 3 s into the 42 s freeze, and nowhere else in
  the run) and `heartbeat` (every 30 s, streams with `--no-digest`).
- **The card** (`crawl/card.py`): the watchers replayed over the robot's own record (complete whatever the wifi did),
  the live events only the tap has, the current, the pads, the stepper's counters and phases, its own odometry (named as
  dead reckoning), the robot camera's frames at start, alerts, stop and end. Read on blocks1's freeze window it shows
  84 % of the minute in `shift`, 2367 blocked shifts and 7 landings.
- **Example specs** in `crawl/specs/`. The tap now notices a new run directory within 1 s (it was 5 s).

**The simulator's answer for the stepper from stand** (the `__ths` robot config with `engage` 1 from tick 0, stack body,
4 seeds each, 3600 ticks): walks in every run, first landing ~6 s, no resets; flat 0.51 ± 0.04 m a minute; a 35 mm block
0.3 m ahead is reached within the minute and not crossed (0.37–0.43 m). A 60 s block experiment therefore starts with
the block ~15 cm ahead.

**Not built (robot side):** the benchd session grant, deadline and lease (the same rules, in benchd); the USR button as
STOP for every run; the dash's `p`. The webcam's position track (the marker).

**The webcam in the tap (built 2026-11-24, `crawl/zone.py`; OpenCV 5.1 headless in the venv).** `crawl tap` opens the
zone camera by default (`--zone auto|off|DEVICE`, `$CRAWL_ZONE_CAM`): 1280x720 MJPG, a frame every 0.1 s into a 120 s
ring (about 7.5 fps in room light, where the camera itself runs at 15), 1 frame a second to `zone/`, every frame inside
a record window. A mission opens the window from 2 s before each experiment to 25 s past its duration; a burst alert
opens one 3 s either side. The card gets `zone/sheet.jpg` (12 frames over the run, each stamped with its time from
resume: one image a model reads), `zone/clip.mp4`, and the overhead frames at start, each alert, stop and end. `zone_dead`
(an alert, in the default abort list) fires once the camera has been silent 2 s, `zone_back` when it returns; a
mission refuses to start an experiment while a configured zone camera is more than 1 s old. `crawl zone` prints the
latest frame's path (or reads one straight from the device when no tap is running). Checked on the real camera
through the real tap: a 6 s window gave 44 frames, the sheet and the mp4 (no robot connected).

**The first session (the stage 1 gate, supervised):** robot on the bench supply, the chassis on the 70 mm box (no
suspension, §10.5), the webcam recording. `crawl tap`, then `crawl mission`, then one experiment per abort path, each ending in `stand`:
deadline, lease (stop the mission's alive loop), `crawl exp abort`, the end file, the operator's SPACE/button (expect a
freeze and no move), `engage` (the spec refuses a hand-over, so `set_param pose_sequencer engage 0` straight to ogma_host's
inspector port, 7400), a watcher (a spec whose `abort` list holds `mark`, then `crawl mark`), and the link (kill the mission: expect stand, then stow). On the box, the stepper's toes
reaching for a floor 70 mm down is itself the first stepper experiment. Then on the floor: the lead's neutrality
check (§10.5, pads and stand current with the lead lifted against resting), and the two example specs, the operator
confirming each start.

### 10.9 The gate session on the robot, 2026-11-24: every stop path fired

Deployed `681ba3f7` → `aa0858cb`. The rig: bench supply on a lead from above, the chassis on a 70 mm box, the overhead
webcam recording. Missions `~/xaq_robot_runs/mission_20261124_121524_gate1` (e01) and `…_121904_gate1b` (e01–e10).

| path | run | how it was fired | ended | end pose |
|---|---|---|---|---|
| engage (never taken) | gate1 e01, gate1b e02 | the stepper idle on the box / still in its warm-up | `engage_drop`, then (after the fix) `engage_timeout` | stand |
| watcher on a real event | gate1b e01 | the supply sagging to 6.30 V | `vbat_dip` | stand |
| deadline | e03 | 10 s | `deadline` | stand |
| abort op | e04 | `crawl exp abort` | the abort's text | stand |
| end file | e05 | `touch pi_host/log/crawl_end_run` on the Pi | `operator end file` | stand |
| watcher | e06 | `crawl mark` with `mark` in the spec's abort list | `watcher: … mark`; frozen 0.16 s after the mark | stand |
| engage (let go) | e07 | `set_param pose_sequencer engage 0` on port 7400 | `engage_drop (0.70)` | stand |
| outside STOP | e08 | benchd's `stop` on 5590 (what the Godot dash's SPACE sends) | `stopped from outside` | **frozen, no move** |
| lease | e09 | the mission process SIGSTOPped 2.5 s | `lease (1.0 s without a line…)` | stand |
| link | e10 | the mission `kill -9`ed mid-run | `link lost`, stand landed, then stow; ogma-host service back | stow |

Three things the robot taught, fixed during the session:
- **The stepper takes the legs only from a body it judges standing**, its leg model arriving ~0.2–0.4 s after resume
  (`model` is false while STOPPED). The first check read its blend 1 s after resume and called that a drop. Now
  (`e74fa369`) the stepper has ENGAGE_TAKE_S = 4 s to reach full engage (`engage_timeout` with phase, model and toes
  bearing otherwise); after that, letting go is `engage_drop`.
- **`engage_min_tick` 200 is counted in ticks that advance only while the brain actuates**: 4 s of the rhythm walking
  after every resume. A stepper spec now sets it to 0 (`aa0858cb`); the stepper then has the legs 1.05 s after resume
  (its own 1 s ramp).
- **The supply lead has ~1.6 Ω** (fit of the 1 kHz INA capture, V ≈ 8.1 − 1.6·I; the Pi's current, the shunt and the Pi's
  own supply share it). A 1.1 A burst took the HAT to 6.05 V. The operator: understood and healthy; box runs drop
  `vbat_dip` from their abort list (a brownout still ends a run as `hat_reset` or a lost link).

On the box the stepper engages only with `engage_min_contacts` 0 (a probe for the box, in the spec, not the config). Its
toes barely find the floor 70 mm down: pads over 20 counts in 0–8 % of frames, FL never; one landing per 4–5 s run.
Current on the box: mean 0.18–0.21 A, max ≤ 1.0 A.

Open from the session: `exp_end` reaches the laptop up to ~10 s after the stand (probably `os.sync()` on the SD card;
the freeze itself is not delayed); the operator's own SPACE and the USR button are not yet fired by a person (the
same verb was); e10's card was not built (its mission was the one killed; the record is on the Pi). Next: the floor —
the lead's neutrality check and the two example specs, the operator confirming each start.

**The floor, 2026-11-24 afternoon.** Missions `…_124017_floor1`, `…_125315_floor2`; taps `live_…_121424_gate1`,
`live_…_125207_floor1`.
- floor1 e01 (30 s, the stack's start): **the Pi browned out 2.5 s after resume.** The rhythm's first commands swing all
  four hip1 servos together at the slew cap (460–690 µs in 300 ms, measured on the box run e03), and at engage the
  stepper took its stance from the rhythm's command. Fixed (`95412655`): PoseSequencer `engage_stance` 1 (the stance
  from the body's own toes, `feet_xz`; default 0, byte-identical; unit test; simulator 4/4 seeds engaged from the
  first row, ~0.45 m a minute, no resets), and a stepper spec sets `engage_stance` 1, `engage_ramp_ticks` 1,
  `engage_min_contacts` 0. Operator: the robot begins life as a stepper and goes to the walker only when confident.
- floor2 e01 (30 s): **the stepper's start is clean** — commands within 87 µs of stand over the first 300 ms, the
  stepper's legs at full level 0.17 s after resume; 12 landings, ~0.14 m toward the blocks (webcam and its own
  odometry agree), current mean 0.32 A, max 0.79 A, deadline, stand.
- floor2 e02 (60 s, block 2's face ~3 cm ahead): **the Pi browned out 44 s in**, at the block (a 19 mm sag on the front
  left, `i_max` 1.78 A, the HAT at 5.54 V). The operator: the Pi rebooted, **the HAT never reset**. The Pi's own
  regulator shares the ~1.6 Ω lead upstream of the shunt; fast current steps take its input below dropout while the HAT
  holds its last PWM. Not a harness or brain fault; the power path is the blocker for block work.
- Two tap bugs found and fixed: its SUB sockets stayed on a dead TCP connection after the Pi rebooted (now ZMTP
  heartbeats + TCP keepalive), and a `mark` sent while the Pi was down blocked the query thread for good (a REQ send
  with no peer; now SNDTIMEO + IMMEDIATE). The robot side: after a brownout the session dies with the Pi and the HAT
  holds the pose it had; the next session must fold to `rescue` before standing (done by hand here, via 5590).
- floor3 e01 (60 s, block 2's face ~8–10 cm ahead; **the Pi on its own supply**, the open now through the fold,
  `05b35ec2`): **no brownout** (HAT idles at 8.63 V, current max 1.36 A, mean 0.36 A); the stepper at full level 0.11 s
  after resume, reached the face in ~20 s and worked at it for 40 s without crossing: 24 landings, 6 obstacle hits,
  4 shift_blocked, 3 edge_stuck, 4 hangs, 7 sags (rear right 15–21 mm, front left to 24 mm), one 5 s no_landing on the
  rear right; **no freeze** (cf. blocks1). Its odometry claims 0.28 m, the webcam ~0.1 m: legs against the block, not
  the body advancing. Deadline, stand. Mission `…_132907_floor3`.
- floor3 e02 (repeat 1): the same pattern — the sheet's ledge crossed, block 2's face at ~35 s (placed ~5 cm further
  back), worked without crossing; 27 landings, 6 obstacle hits, 4 shift_blocked, 3 retreats, sag to 34 mm, current
  max 1.49 A; deadline, stand.
- floor3 e03 (repeat 2): at 50 s a leg jammed at the face (2.3 A, then ~1.7 A held for a second); the lead's sag held
  the HAT at ~6.0 V and **benchd's low-battery rule** stopped the run ("stopped from outside: low battery"). Then
  benchd's `rescue()` — STOP latched, then **a fold to the rescue pose, even in a brain mode** — dragged the jammed leg
  (2.27 A, at_limit ch 9); the session's stand recall overlapped it and its move guard froze. **Two design gaps**: (1)
  the operator's design is stand as the in-run rescue and the fold only for storage and start-up, but benchd's rescue
  folds in every mode; proposed: in a brain mode a benchd rescue only freezes and the session recalls stand under its
  move guard (a benchd rebuild + service restart, the operator's). (2) A freeze from outside holds whatever the servos
  were doing, a stall included; it eased on its own here, but an unload path that does not drag the leg across the
  block is needed. Also: VBAT_LIMP_V/sustain are battery rules and trip on the bench lead's sag under a stall.
- floor4 r3 (repeat 3; 3 × 2200 µF on the HAT supply upstream of the shunt, supply ~8.2 V idle, the Pi on its own
  supply, webcam re-seated): the same pattern — the ledge crossed, block 2's face at ~24 s, worked for 35 s; the
  front-right toe reaches onto the block's top, the body never follows (**the operator, watching: once the front left
  found the top of the block, the front right stepped onto it confidently** — two front toes up, the body not yet;
  the stepper's own landing heights scatter −54…+32 mm even on the 4 mm sheet, too noisy to show it); 26 landings, 7 obstacle hits, 6 retreats,
  2 shift_blocked, sag to 22 mm, current max 1.40 A; deadline, stand. **The lead now fits at 0.56–0.62 Ω** (1 kHz INA
  capture, open and run agree; 1.6 Ω this morning with the Pi sharing it), the HAT's minimum 7.27 V in the run.
- **The block runs so far (4, same spec):** every one reaches the face (20–35 s after resume, by placement) and none
  crosses in the minute; one (e03) ended on benchd's low-battery stop from a stall under the old lead. The stepper keeps
  working at the face (no `cmd_frozen` in any). A signal at n=4, as §3 scales it: the stepper as built does not cross
  block 2 in 60 s from this start.
- floor4 c1 (60 s, **continuation from r3's end**: both front toes on block 2's top after the stand recall, the body
  ~15° clockwise to the block): **the body climbed onto block 2** — over the face by ~42 s, on top by the end with the
  front toes reaching toward block 3 (webcam sheet). 24 landings, 8 obstacle hits, 6 phase timeouts, 4 hangs,
  2 shift_blocked, sag to 24 mm, current max 1.92 A, no reset; deadline, stand. So the stepper as built *does* cross
  block 2 from this start given about two minutes (r3 + c1): the front toes find the top in the first minute, the body
  follows in the second. n = 1 for the crossing — a signal, to be repeated as a 120 s run from the start mark.
- **run120 b120a (one 120 s run from the start mark; the cap raised to 120 s by the operator, `b90efe9a`)**: **the body
  crossed onto block 2 in one brain** — the face at ~25–35 s, the front toes up by ~45–57 s, the body over the face by
  ~68 s; a yaw wander on top around 90 s, settled; the front toes reaching toward block 3 at the end. 51 landings,
  18 obstacle hits, 9 shift_blocked, 7 hangs, 5 edge_stuck, 4 phase timeouts, 2 missed, sag to 45 mm (the day's
  deepest), current max 1.97 A, no reset; deadline, stand. With c1 that is two crossings: given ~70–120 s from this
  start the stepper as built climbs block 2. Still a signal (n = 2); repeats from the mark make it one.

### 10.10 The loop: the robot puts itself back (2026-11-26)

**Why.** Every run so far ended with the operator carrying the robot back to the start mark. A robot that returns by
itself turns one run per reset into as many as the battery allows, and the walk back is flat-ground practice that the
body-motion filter needs first (`stepper_body_motion_filter_plan.md`): any commanded toe path is training data for it,
whoever commanded the path.

**The course (the operator, 2026-11-26).** A square loop with four right turns: from the start mark over blocks 2 and 3,
turn right, walk, turn right, walk, turn right, walk back to the start, turn right. The platform moves so that there is
flat floor beyond block 3 to turn on. Room the robot needs (toe span ~30 cm): a clear square of ~40 cm at each corner,
legs ~35 cm wide; the flat legs may cross the sheet. One crossing and three flat legs per lap.

**The reset is a harness job, not a brain behaviour.** It stands in for the operator's hands. The harness may use the
overhead camera (a god's-eye scaffold, named as one) to check the robot's place; **the brain never subscribes to it**,
and every experiment of a lap is tagged by its role (crossing, flat leg, turn) so a digest can keep them apart.

**The unit stays the experiment** (fresh brain, the 200 s cap, the envelope of §10.2). A lap is a sequence of them:

| role | spec | ends |
|---|---|---|
| crossing / flat leg | the stepper spec of the day | `until: {"odom_m": L}` (its own odometry from where the leg began) or the deadline |
| turn | `advance_m` 0, `heading_room` 1, `heading_offset` −π/2 (negative turns right, sim 2026-11-26) | `until: {"heading_deg": 8, "hold_s": 1.5}`, or the deadline (a failed turn) |

**The loop stops** and leaves the robot standing on: any end that is not `arrived:` (a watcher, tilt, current, HAT reset,
engage drop, lease, or a deadline); a leg whose odometry fell short; the camera losing the robot or it leaving the
loop's corridor; the battery. The operator is notified on each stop.

**Built (2026-11-26, simulator and harness, not on the robot):**
- PoseSequencer `heading_offset` (rad, HotMutable, default 0, byte-identical): the heading hold keeps the reference
  plus this. Its diag `heading` = [target, yaw, reference, room skips], present once a target was set.
- PoseSequencer `heading_room` (default 0, byte-identical): the hold turns the planted toes only on ticks the turn leaves
  every toe inside its sector and carries none outward within 1 cm of its reach. Without it a turn in place can stall
  for good: the turn carries the rear toes out to 7–20 mm of slack, the shift is blocked every tick, no leg has the
  margin to lift, and the stepper stands. Simulator, flat arena, `zz_arm_esc`, a −90° turn with `advance_m` 0:
  **off 10 of 12 seeds arrive (median ~20 s), 2 stall for good; on 12 of 12 arrive (median ~26 s), one after a 40 s
  pause.** A sector-only form left 1 of 8 stalled. A signal at n = 12. A 180° target is ambiguous (±π; one seed of two
  went each way, and one stalled at 107°): the loop turns in 90° steps.
- The spec's `until` ({"heading_deg", "hold_s"} and/or {"odom_m"}): the session ends the experiment as `arrived: …` on
  the stepper's own readbacks.

**Stages.** L0 simulator: 90° right turns, `heading_room` A/B. L1 robot: one turn on the flat floor, watched. L2 one lap,
watched, the camera overhead. L3 laps with the stops above, the operator nearby. L4 learned state kept across a lap's
experiments (the host's module snapshot), so the learned parts accumulate.

**Open:** the arena's real dimensions and the leg length L; an overhead mount for the zone camera and a marker on the
robot's nose for heading; whether block 1 joins the loop as a second crossing; the operator's rule that resets are
theirs, which the loop changes and which needs their explicit sanction before L3.

### 10.11 The reset navigator and its monitor (2026-11-26 evening)

The operator's goal: a fast model (Haiku or Sonnet) can watch the robot while it walks itself back to the start mark.
The operator sanctioned unattended use for this work ("the robot is yours to use", bench power), which settles the L3
question above for the reset walk.

**Built (laptop side, nothing on the robot):**

- `crawl/locate.py`: the zone camera, now on a taped tripod looking down on the whole arena, calibrated to the floor
  (`~/xaq_robot_runs/zone_calib/oh/zone_oh.json`: the sheet's corners fitted from its edges, 26.0 × 24.5 one-inch squares
  counted from the rectified grid, 66 × 62 cm, not yet taped); a safe-floor polygon, the keep-out strip under the bar
  (operator: never enter), blocks 2 and 3 as obstacles. The robot is found as the difference from an empty-floor
  background (the median of frames with the robot in different places). Heading from two coloured markers on the robot's
  top (tail → nose) when configured.
- `crawl/reset.py` + `crawl reset`: one experiment per step, a turn in place (`heading_offset`, until heading) or a straight
  leg (`walk_leg_flat`, until odometry, scaled by the camera's measured odometry scale); every leg is checked along its
  length for the safe floor and a 13 cm clearance from the blocks before it runs, and refused otherwise (`--via`
  waypoints route around them); it stops on any step that does not arrive, a lost robot, or the safe floor left;
  `crawl reset stop` stops it between steps. State in `nav_state.json`, lines in `nav.log`.
- `crawl look`: ONE image for a monitor (the overhead frame with the safe floor, keep-out, obstacles' clearance, the
  target, the robot's place, heading and path) plus the navigator's last lines.
- `crawl/MONITOR.md`: the brief a monitor works from (each look, the stop list, how to stop, what is normal, the report).

**Learned on the robot today (ledger):** turns deadlock near their end (the room's slack fixes it in the simulator,
0.1 rad); a stand unwinds whatever a turn left wound, so heading must come from the camera, not the readback; the
odometry over-reads ~1.25× on this floor; the planner's landings creep the body ~10 cm toward its new front per turn.

**Done 2026-11-27 (ledger "The reset navigator on the robot, and a Haiku monitor watching it"):** the markers (a bar
along the body, an arrow at its front), the background and start mark, the camera's pose (positions at body height), the
creep model, and a whole reset from the top-left of the floor to 10 cm from the mark, watched by a Haiku monitor that
followed MONITOR.md without a false stop. Sonnet has not been needed.

**Done 2026-11-27 (day):** the experiment-then-reset loop, run seven times in mission `20261127_084919_loop4` with a
Haiku monitor on every phase (ledger, "Seven experiment-then-reset loops"). The navigator now resets from wherever an
experiment ends: at a block face (a turn whose creep keeps 2 cm off the block), on top of a block (forward off it, over
the next one if the gap is narrower than a turn's creep, then the route chosen again), inside a block's margin (the
shortest leg out), outside the safe floor (back in), and below the blocks (a waypoint under block 3). The start: aimed
10 cm left of the mark (the stepper drifts right; the desk leg is on the right), squared to 6°, one re-plan if the final
turns creep it more than tol + 2 cm off.

**Next:** the stepper's rightward crab (body slides right while the heading holds: e07, e14, e31, e54) is the lever with
the most effect on the loop -- it, not the navigator, ends most experiments early; the in-place stall on flat floor
(e19 at the sheet edge, e46 on the left lane: lowering ~60 %, toes searching); the turn creep that grows the learned
model (0.03 -> 0.08 cm/deg in a day) and lifts the aim toward the wall; one monitor per phase (a watcher that outlives
its walk watches the next one too).
