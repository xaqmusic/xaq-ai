# PiCrawler on the robot — ▶ Resume here (2026-10-27)

The working state of the real robot's brain, for a session starting fresh. The evidence for every claim
is in [`picrawler_lever_ledger.md`](../reports/picrawler_lever_ledger.md), entries dated 2026-10-26 and
2026-10-27. This page says where things stand and what to do next.

> **Status 2026-12-10: the robot is down.** Its rear-right hip2 servo (channel 7) burned out on 2026-12-05 after a
> jam held it at ~2.9 A between autonomous runs; new servos are on order. The power manager under Open items is the
> answer to that failure and is not deployed yet. Work continues in the simulator from
> [`learned_stepper_plan.md` §9.14](learned_stepper_plan.md). The robot's most recent work is the circuit round the blocks
> (`pi_host/tools/crawl/circuit.py`, lineages circuit4 and circuit5 on configs lc3 and lc4). The sections below are the
> October state of the walker stack and are kept as the record.

## The goal now

**Converge on a slow, steady pace** (operator, 2026-10-27). The robot walks, every leg pushes, and nothing
saturates. But the pace is not steady: the body's path speed is roughly constant, while its net progress
swings with heading wander and loose leg coordination. Per CLAUDE.md §1, "steady pace" has to become an error
the brain minimizes, not a schedule it follows.

## The deployed stack

Config: `…__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0.json` (launcher and picrawler-dash). Each
suffix is one lever on the one before it:

| suffix | lever | what it fixed | verdict |
|---|---|---|---|
| `robot_p1` | the promoted robot stack (LoadPhaseGait, running-attitude gate, corner integrator) | — | `BASELINE` |
| `presskin` | MotorEPMv2 `press_kin`: the learned stance press pushes along each leg's lift direction (`feet_jac`) | a fixed hip2+knee press folded a leg under | `WORKING` |
| `_lz` | `level_int_zero_mean`: the corner integrator's offsets held zero-mean | it ran all legs to −0.30 against the press at +0.30; belly 48 → 62 mm | `WORKING` (2 runs) |
| `_sg` | LoadPhaseGait `support_gate`: a leg waits at the end of stance until the CoG is within a learned allowance of the feet that stay down (toe positions `feet_xz` from the commanded FK) | sim dips 29 → 18 % of lift-offs | `WORKING` sim / robot unclear (holds ~65 % of lift-offs) |
| `k` | MotorEPMv2 `kin_route`: the stance reach and the integrator also push along the lift direction | a rear leg folded under, knee pinned at the keep-out cap | `WORKING` (no fold since) |
| `_hk0` | `ctrl_lr` 0, `bias_lr` 0: the HK controller frozen at its start (its output remains, ~14 % of the command) | one leg at a time slid into saturated chatter after minutes (FR 82 %, stroke reversed, body moved backward) | `WORKING`; operator: HK off is right for the robot now |
| `_cs` | LoadPhaseGait `load_topic` empty: the Tegotae rule's load share from the contact flags (1/n touching), not the FSR force through the shared curve | the legs never locked (diagonal phase lock ~0.3 vs the sim's 0.88; per-leg rates 30–45 % apart); with contact shares 0.51 and 0.89, touchdown CV 0.38, the support gate's dips at target, no "swim" marks | `WORKING` (2 runs, 2026-10-28) — **the operator's best stepping so far**; circles right (below) |
| `_cs_pf` | **lever A, fourth form**: ProxMemory `pinged_range_floor` 1 — a remembered sonar point comes nearer only by a new ping, never by dead reckoning | `_cs` circled right at 4–6°/s: the stride odometry (2–3× over-read on slip) dragged far pings into the body through the proximity memory | `WORKING` (signal, 1 flat run, 2026-10-29: −0.8°/s, the hold alone −0.2°/s, avoid active 11 %, stepping held). `_cs_rv` (BearingToIntent `ref_value_min` 0.3) also removed it (+0.1°/s, 1 run). Refuted in the sim room: `ref_attack_s` |
| `_cs_pf_sl0` | LoadPhaseGait `support_learn_rate` 0: the support gate's allowance fixed at its 30 mm start | the learned allowance collapsed to its 5 mm floor at every obstacle contact and never recovered (the late-run swimming); with it fixed, 376 s through ten obstacle turns at a diagonal lock of 0.86 (0.94 in the last minute) | `WORKING` (robot n = 1 long run, 2026-10-31; sim corridor n = 6 ties or improves) — **the base now** |

On the shelf, not deployed: `_sgkc` (ProxMemory corroboration, below), `_sg0` (the gate watching only).

## The two walkers on the robot (2026-11-21) — built, not yet run

The stepper, the footfall terrain memory and the walker selection are on the robot as one config,
`…_cs_pf_sl0__2w.json` ("TWO WALKERS BASE" on the dash; the five after it lead with "PADS AT 20", "LIFT TOUCH SHADOW", "TOUCH HOLD · FLAT FLOOR ONLY", "STALL + SAG SHADOW" and "TOUCH HOLD + STALL/SAG SHADOW"). Plan and gates: [`learned_stepper_plan.md`](learned_stepper_plan.md)
§9.11–9.12; evidence: ledger 2026-11-21 (afternoon).

- **It opens as the deployed walker.** Every walker module and param is `_cs_pf_sl0`'s; the stepper side rides in shadow
  (`engage` 0, `engage_follow` 0, tempo 1). In the simulator the body log matches the deployed config field for field while
  the stepper stays disengaged.
- **Dash keys during a run:** `t` hands the legs to the other walker (by hand); `a` gives the choice to the selection or takes
  it back; `u` / `i` move the stepper tempo by 0.1 (0.5–3.0).
- **The host:** `ogma_host --leg-model` (the dash passes it from `body_env`) publishes the leg model the stepper's kinematics
  are built from. Built on the robot at `022f5e2b`; its calibration and leg-model tests pass there.
- **Not done on the robot:** `ogma-benchd` has not been restarted, so the brownout count (`sense.hat_reset`) does not reach
  the brain yet and the outage veto sees nothing; the tick time of 33 modules is unmeasured; which feet pass
  `TerrainMemory datum_min_load` (0.15 of body weight) is unread.
- **Order of the first runs** (the operator's): a shadow run on the flat floor (the deployed gait, read the tick time and the
  shadow selection); `t` on the flat floor for the stepper alone at tempo 1; hand-overs by hand, flat then one obstacle; `a`
  on carpet or mulch.

## The first stepper run, and the contact count (2026-11-22)

The stepper drove the robot for 7 min at tempo 1 with no HAT reset (`dashrun_20261122_154110`). Read from the pads
(ledger 2026-11-22): the front pads read unloaded for most of the run (front-left under 10 counts 78 % of it), at any
contact count; the count itself, 200, hid 55 light touches of the front-left foot and 23 of the front-right.

- **Next run:** `…__2w__fc20` (contact at 20 counts, one lever against `__2w`). It needs the host rebuilt on the robot
  (`--fsr-contact`); the dash on the robot must be the same commit (it records the stepper's state from now on).
- **Read first in that run's `brain_diag.jsonl`:** `pose_sequencer` `bear`, `creep`, `missed`, `landings`,
  `miss_count`; `terrain_memory`'s datum and `recent` rows. They say whether the stepper believed the front toes were down.
- **Open:** whether the front toes rested under the pad's dead zone or carried weight past the pad. A bench check that
  separates them: the stepper's stance, a hand pressing the nose down, the two front counts on the dashboard.
- **Deferred lever:** `TerrainMemory datum_min_load` 0.15 passed 7–9 % of the front feet's touches on the robot (the
  pads report a fifth to two fifths of the weight). After the contact count has been run alone.
- Bench dashboard: `[F]` switches the purple legs between 200 and 20 counts.
- **The lift touch, in shadow on the robot (2026-11-22):** `…__2w__fc20__lts` = `__2w__fc20` plus PoseSequencer
  `lift_touch_m 0.003`, `lift_touch_act 0`. It moves nothing. While a toe is lowered, the rise of the body above that toe is
  read from the up vector; 3 mm held for 2 ticks would have ended the lowering. Read in `brain_diag.jsonl`, `pose_sequencer`
  `lift_touch` = [landings it ended, creeps it ended, landings the pad ended first, shadow lowerings, of those the pad then
  ended, of those that ran to the bound, shadow creeps]. The question for the run: of the lowerings it would have ended, how
  many did the pad confirm, and how many then ran to the bound with a silent pad. In the simulator with the front pads blind
  it restores the walk (ledger, to be written when the stairs battery is read); the rule that ends a creep is not yet
  separated (`lift_touch_creep 0` turns it off).
- **The second stepper run (2026-11-22 evening, `dashrun_20261122_224045`, ledger):** landings register at 20 counts
  (252, 2 missed) and the lift touch in shadow was confirmed by the pad 83 times of 83. The presses the operator saw are
  the creep: a planted front toe whose pad goes silent (front-left reads on 22 % of its planted time, front-right 37 %) is
  pressed to the 20 mm bound and re-stepped. **Next run: `…__2w__fc20__lts__th`** (`touch_hold 1`, one lever): a landed toe
  is held as bearing until it lifts. Flat floor or carpet only. Read in `brain_diag.jsonl` (`pose_sequencer`): `creep`
  (front toes near 0), `steps` (even), `touch_hold_silent` (ticks each held toe's pad said "not bearing"), `lift_touch`;
  in the feed, the front pads' share of planted time at 20 counts or more (reader: `~/xaq_robot_runs/analysis_20261122/lts_read.py`).
  After it: the lift touch active on lowerings (`lift_touch_act 1`, `lift_touch_creep 0`), then a release of the hold on
  evidence of loss (the corner sagging when a neighbour lifts).
- **The third stepper run, over 35 mm blocks (2026-11-22 night, `dashrun_20261123_021120`, ledger):** the config was
  `…__2w__fc20`, so the `__lts__th` run above is still to be done, on flat floor. The front legs climbed; the rear-left
  leg jammed on a ledge seven times. Each jam reads 2–3 A on the servo branch against 0.3 A for a free leg (99th
  percentile under 1 A in every phase), 4.5 % of the stepper's time and a quarter of its charge; the pad is silent in
  six of the seven and the IMU is as quiet as at an ordinary swing. **Proposed next, awaiting the operator:** the
  stepper reads `sense.servo_current` in shadow (ticks above a level while one leg moves, per leg and phase), then one
  lever that stops driving the toe and writes the place to the terrain memory. Readers: `~/xaq_robot_runs/analysis_20261123/`.
- **The touch-hold run (2026-11-22 late night, `dashrun_20261123_031132`, flat floor, ledger):** front creep 0 mm
  (16.6 / 12.9 mm before), steps even (35 / 38 / 33 / 35), 6.8 crawl cycles a minute against 5.2, no landing missed, one
  timeout against twenty, less tilt. The front pads still read on only 21 % and 27 % of their planted time: the silence
  is the pads' own. Lift touch in shadow 28 of 28 (111 of 111 with the second run). **`…__lts__th` is the flat-floor
  config of record for the stepper on the robot.** Open, in the operator's order: the lift touch active on lowerings;
  a hold released on evidence of loss (for blocks and stairs); the stall count from the servo current.
  One reader for every run: `~/xaq_robot_runs/analysis_20261123/run_read.py <run dir> <host log> <ina csv>`.
- **The stall and sag shadows (2026-11-23, ledger):** two instruments in the stepper that count and move nothing, on the robot
  in two configs: `…__lts__ss` ("STALL + SAG SHADOW", no hold, any ground) and `…__lts__ths` ("TOUCH HOLD + STALL/SAG SHADOW":
  the hold is proven on the flat floor only, and on blocks this config is the test of it). The stall sense books one stall per
  episode of the servo current at 5 times its own running median, by leg and phase (`stall`, `stall_by`, `stall_shift` in
  `brain_diag`); replayed on the logs it gives the blocks run's 6 stalls (5 on the rear-left) and none on the flat floor. The sag
  books how far each planted corner falls while another leg lifts and swings, by that toe's pad (`sag_*`, with histograms); the
  robot's own rocking was put at 5–10 mm from the replay (a third of that when run live, see below). Read a run with
  `~/xaq_robot_runs/analysis_20261123/run_read.py` (it prints both). **Open, in the operator's order:** a run over blocks on
  each config; then the levers the counts are for (stop driving a stalled toe and re-lift; release a hold whose corner falls).
  **First runs over blocks (2026-11-23 afternoon, ledger):** the sag separates on the robot (a reading pad's corner falls 10 mm
  or more in about 1 % of steps, a silent pad's in 5.5 % without the hold and 16 % with it); the stall count at ratio 5 marks the
  strain that needs a hand (the body's forward shift pressing the rear legs into a block's face: 2 in the hold run, none in the
  other) and misses catches that draw under 1.6 A; the hold is not promoted beyond the flat floor. Next, none built: take the
  body's shift back at a stall before the lift is retried; release the hold when its corner falls 10 mm; start a reach for a
  lower floor under the hip.
  **The first of those, built and measured (2026-11-23 evening, ledger):** `stall_back` (default 0; the body returns along
  its last shift at a stall, then the turn is retried with the margin's shift alone) is `NULL` in the simulator and stays
  off; it is in the code on this branch and not on the robot. Two facts to carry: the stack's simulated body cannot jam a
  leg (its servo has no torque limit), so jam work runs with `OGMA_PICRAWLER_HONEST_TORQUE_CAP=0.25 _HOLD_CAP=0.6` on the
  one-block bench (`~/xaq_runs/stepper/sb1/sb_run.sh`, bench `blk35`), graded against the joints (commanded against real);
  and the jams that hold the body longest begin in a swing, so the next form acts on the toe (stop, return to where it
  last moved freely, lift again, remember the place), not on the body.
  **That form, built and measured (2026-11-23 night, ledger):** `stall_toe` (default 0) is a `REGRESSION` in the simulator
  (the block: 0.94 → 0.67 m, n = 12 paired) and stays off; not on the robot. The sense is already on when a loaded lift
  begins, so the toe has no free pose to return to and the lever cancels lifts. What the jams share at their onset: a toe
  the stepper counts as planted with its pad off (a step at the block begun that way jams in 26 %, against 5 % with every
  planted pad on). Next, none built: no leg goes while a planted toe is not bearing (simulator, truthful pads); on the
  robot the same lever is the hold released when its corner falls 10 mm.
- **Archived for later (operator, 2026-11-22):** a piezo disc on the leg as a third touch channel, beside the pads
  and the chassis lift. The concept, its risks and the first bench step are register item O74.

## Read before the next session (2026-10-28)

- **Leg names in brain_diag are the sim's order and the sim is mirrored:** sim `fl` = physical FR (ADC A1), `fr` = FL (A0), `rl` = RR (A3), `rr` = RL (A2).
- **The stride odometry over-reads 2–3× on this floor** (sonar closing rate vs the stride estimate); the brain's progress sense cannot see slip. `progress_commit_gain` is fed by it (`_pc0` = off, `NULL` on coordination, n = 1).
- **A severed FSR wire (physical FR) broke the gait** on two runs of the 28th morning; check the four channels' duty in the feed before trusting a run.
- **The operator's mark key** (`g` / `w` on the dash) and the per-tick IMU rows in the host log exist since 2026-10-27.
- **The late-run swimming is solved for now (2026-10-31):** the support gate's learner collapsed its allowance at obstacle contact and could not recover; with the allowance fixed at 30 mm (`_cs_pf_sl0`) a 376 s run with placed obstacles held a diagonal lock of 0.86 and finished at 0.94. The learner is `REGRESSION` with contact shares (its 10 % dip target is below the clean rate); re-use context in the ledger.
- **Next:** the carpet → vinyl crossing on `_cs_pf_sl0` (one video, obstacles optional); `_pc0` on top of `_cs_pf_sl0`; a second long `_cs_pf_sl0` run to make the n = 2; in the sim, the slip-sheet gate for lever A, the robot-measured disturbance layer and the contact belief for the gait's shares (`generator_and_belief_filter.md` G2). Readers: `prox_replay`, `sag_from_log`, the 20 s / per-minute scratch readers; the videos align at the dash's "STARTING IN" frame (~27 s). **Handles:** the dash's `o`/`p` keys and the sim panel's first slider are the PACE meta-control (LPG period 90 → 30 ticks with the stroke scaled from the config's point; `dash_run.pace_targets`); `_cs_pf_sl0_sim60` is the robot base with ideal servos for sim gating; the launcher allowlist holds only promoted configs and baselines (add a config there only while it is under test on the robot).

## What the last run says about pace (run 185039, 336 s)

- **Path speed is steady** (144–227 cm per 30 s, dead-reckoned); **net progress is not** (−25 to +182 cm per 30 s).
  The difference is heading wander: summed |Δyaw| 60–306° per 30 s.
- **The per-sample stride velocity is a blind metric.** Its sd is ~11 cm/s around a mean of −2 to +3 cm/s, so pace
  must be read per stride or per window, not per sample.
- **Coordination is loose**: touchdown-phase PLV 0.15–0.35, inter-leg PLV 0.25–0.45.
- **The support gate holds ~65 % of lift-offs**, and 26–51 % of lift-offs are still followed by a belly dip.
  The gate may be fighting the rhythm on the robot; it has never had a robot A/B.
- The LPG period is fixed at 50 ticks, and the level gate shortens the stroke to 0.4–0.65 of its nominal value.
- **Speed is set by period and stroke together** (sim speed map, 2026-10-26): with the stroke at 1.0, the period alone
  sweeps 4.9 → 7.0 cm/s without a fall. Short strides slip.

**Directions to consider** (none built). Check the ledger before building any:
1. **A pace error.** A per-stride speed estimate (odometry over each stride, not per sample) against an intended
   slow pace. The descent direction should go to ONE handle (the LPG period, with the stroke at 1.0) as a meta-control,
   rather than to several knobs.
2. **Heading.** Net progress is lost to yaw wander. Check what the heading hold sees on the robot (intent `err`
   runs ±0.5 rad) and whether its correction rides the stroke differential.
3. **The support gate on the robot.** One A/B run, `_sgk_hk0` with `support_gate` 0, to see whether the 65 % hold rate
   costs regularity.
4. **Instruments first.** Stride-period CV per leg, per-stride displacement, and per-stride heading change, so a pace
   lever has a full metric set (CLAUDE.md §3 rule 4).

## Open items

- **The power manager (2026-12-05), built, not deployed.** A Shelly plug on the bench supply's mains cuts the whole
  robot on a held stall current while stopped (stand, then rescue, then the cut), on idle (clean shutdown first), and
  on a dead-man; benchd carries the fast watchdog behind `--power-cut-url`. Everything is off until configured. Setup,
  thresholds and the deploy steps: [`pi_host/tools/crawl/POWER.md`](../../pi_host/tools/crawl/POWER.md).

- **Range false readings.** About half are a front toe in the beam (44 % vs 10.9 % base rate). ProxMemory
  `support_n` / `too_close_pings` are built and unit-tested. Replay picked 6 / 6 in-sample (0 false). Out of sample
  it left 56 false ticks and may have delayed a real approach by 13 s. Needs a better truth criterion (the camera)
  or the toe-in-beam gate (the toes' FK plus the sensor's mount and beam width) before it drives the robot. The
  234 s cluster in run 164309 was a real reflex turn.
- **FSR scale.** Rear-left (sim RL) reads ~680 g while planted, others 30–56 g. LoadPhaseGait self-normalises, so the
  gait is fine, but any load-magnitude use (the CoG at stand, `support_cog`) needs a per-foot calibration first.
- **Not deployed yet:** the dash's second sync after "SAFE TO POWER OFF" (that line was lost twice), and
  `hk_cnorm` / `hk_hnorm` in the brain_diag snapshot.
- **Sim fidelity:** the sim does not sink on low friction (the slip sheet `OGMA_PICRAWLER_TERRAIN_SLIP` loses traction
  only), never tucks a leg, and its ultrasonic does not see the legs. The chassis friction and the per-foot slick
  ablation were inert (Godot's rough-material rule; a separate task is open for the chassis).
- **Sim start-up flip** with the support gate (3 flips at tick ~300 across 12 gate runs). Operator: not an issue on
  the robot.

## Tools

- `pi_host/tools/leg_jac_from_log.cpp` — per frame, per leg: depth, lift gains (hip2, knee), reach, hip2, knee,
  femur and shin tilt, toe x/z (chassis frame), plus grams per foot. Build: `g++ -std=c++20 -O2 -I cpp_core/include
  -I pi_host/include -I pi_host/build_local/_deps/json-src/single_include pi_host/tools/leg_jac_from_log.cpp`.
  Run from the repo root.
- `cpp_core/build/prox_replay <run.log> [k tc]...` — a run's pings and odometry through the real ProxMemory.
- **Propulsion:** the commanded toe's fore-aft speed while planted (negative = pushing forward), from the leg tool.
  It found the reversed FR stroke.
- **Saturation:** the run log's `{"kind":"actions"}` rows (u leg-major: leg × 3 + [hip1, hip2, knee]); % of ticks
  at |u| ≥ 0.99 per leg per window.
- **Pace:** `brain_inputs` rows every 50 ticks carry `odom` [x, y, yaw] and `stride_v`; brain_diag carries
  `load_phase`, `motor_epm`, `intent`, `avoid` at ~5 Hz. The run log carries every range ping
  (`{"kind":"range"}`).
- **Long sims:** run past the slowest integrator. The one-leg saturation only appears after ~9000 ticks; use 24 000.

- **The cloud of touches and the MIDI controller (2026-11-01, palpation stage 0).** `TouchMemory` (in `_cs_pf_sl0` and
  its sim twin; an instrument, gait byte-identical) stores every contact onset's commanded-FK toe position in the odom
  frame and lists them in its diag; the sim draws them body-locked (purple = the body's own, lavender = the brain's,
  `[X]` hides). The Godot bench dashboard draws the TWIN's FK toe at each FSR onset (purple) beside the brain's cloud
  from ogma_host (lavender), so the two FKs can disagree visibly, and takes the AKAI MIDI Mix on the twelve servos:
  LEARN per row, no ARM step (a slider or a fader is the servo's command, after pickup), the map in
  `godot_host/project/local/midi_map.json` (`midi_map.example.json` committed). `pi_host/PROTOCOL.md` §"MIDI".

- **Palpation session 1 (2026-11-01, ledger):** the toe's FSR registers every floor tap; the FK floor height repeats to
  2.5 mm when the tap is slow; the pose record was the limit (10 Hz telemetry) — fixed: `adc_fast` now carries the twelve
  pulses (rebuild benchd on the Pi before session 2). Reader: `python3 pi_host/tools/touch_session.py <benchd_*.jsonl>`.
  **The scripted probe** (`pi_host/tools/palpate.py --cond <label>`, run with the venv) replaces hand taps: 20/20 floor
  contacts, 0.3–1.6 mm repeatability; the biases are measured (FL 14–17 mm lower than FR; knee 3–4 mm; hip1 3 mm/120°).
  Box pass (2026-11-02): the 60 mm box reads 57.5 ± 4.6 mm above each leg's own floor; a face push shows as current
  (0.6–0.8 A) before the sole; knee B needs `--lift`. **The per-leg floor calibration is done** (`toe_floor_calib.py`
  → `pi_host/calib/toe_height_calib.json`, from `toes_up` with all four legs): one floor at −29 ± 1 mm on every leg,
  the box 61.7 ± 2.6 mm; applied in the reader, the bench twin and, since the encounter EPM, in ogma_host's `toe_y`
  channel (the TouchMemory offsets it was first written into were in the wrong frame — below). Pillow pass: 10/10 contacts at 62 ± 7 mm (box 62 ± 3), no current step; compliance over 120 µs separates on FL only —
  `PARTIAL` as a sole measurement; the deep press (400 µs ≈ 70 mm) settled it: compliance is in the BODY's response —
  current per commanded mm 0.045 A (box) vs 0.004 (pillow), lift 0.65 vs 0.15 mm/mm — `WORKING`; the sole is blind to it;
  `palpate.py` now has a lean guard (12°). **The horizontal probe** (`palpate_face.py --cond wall`): the sole FINDS a
  wall face on a forward advance (4/4 probes at 150–154 mm reach, 4–15 mm before the sonar's wall); it floor-touches
  at the start for its own height and reads the sonar for its travel. **The encounter EPM** (ledger 2026-11-02, last
  entry): `EncounterFeatures` (ten features per contact: height over the floor, position, sole load, the current's
  rise before and after, belly and lean rise, sonar, vertical fraction) → `EPM` (touch/encounter) → `BeliefFilter`,
  in `_cs_pf_sl0` and `_sim60`, consumed by nothing yet; replayed offline over the week's records
  (`cpp_core/bench/encounter_replay servo_map body_calib toe_height_calib benchd.jsonl...`): six nodes, condition
  separation NMI 0.35 vs 0.05 chance; the pillows on one node, the wall on one, the box tops NOT split from the floor
  (the conditioning lever next). **A frame defect fixed with it:** the brain's touch height had been the gait's parity
  foot (up to 43 mm below the toe tip); the new channel `reality.proprio.toe_y` (ogma_host `--toe-y`, the floor
  calibration applied in the host; the sim under `OGMA_PICRAWLER_TOE_Y`) is what both touch modules read now, and the
  TouchMemory offsets are gone. **The Pi's ogma_host must be rebuilt** before the next robot run of `_cs_pf_sl0`
  (the config now asks for `--toe-y` and the three new modules). **The terrain plan in the sim (2026-11-02 pm, ledger's last three entries):** step 1 done (position centring
  promoted, NMI 0.35 → 0.44); step 2 running (`_sim60_terrain`, `enc_events` in the body log, `stall_events.py` in the
  session scratch reads stall-vs-free; the 9000-tick battery met no stall below 38 mm, the 24 000-tick varied-world
  battery is the one that counts); step 3 built and first-measured (LiftDescent per encounter situation, G4b; configs `_sim60_terrain_g4a`
  control and `_sim60_terrain_g4b` lever, all three in the launcher): the three arms TIE at n = 4 and the descent
  never stepped in either form — `NULL` in context (ledger 2026-11-04). **The forward 8x8 field** (ledger 2026-11-04/05/06): `scripts/tof8.gd` in the sim (rays `[Y]`, mount `[7]`–`[0]`,
  30° / 70 mm chosen for now), its own cloud (green floor / yellow thing), every cloud's voxel living 30 s;
  `Tof8Range` reduces it to the nearest feature in the sonar's contract and **StuckSense's stall sense is ADMITTED
  through it** (battery 3: a mean score > 0.5 flags 92 % of stalled windows and 7 % of walking ones; the stride
  channel alone, with its commanded-turn gate and command scaling, 92 % / 0 %). The swing-lift dose response at 6 rad/s (ledger 2026-11-06): ×0.75 to ×2.0 all tie, the lift is NOT a handle on
  this course at either servo speed. The stride period (ledger 2026-11-07): short periods halve the stalled windows, a weak signal, not a handle. **The
  careful stepper** (operator, 2026-11-06: predictive, not stall-driven — "if I place my foot on these voxels my FSRs
  will report x and my IMU y"): the STAIRCASE gym and `TerrainMemory` with the per-leg foothold prediction are built
  (ledger 2026-11-07; `_sim60_stairs` in the launcher). The datum tracks the climb to ±2.4 cm; the prediction's error
  is 2.5 cm RMS at first contact and the same at re-contact because the frame slides under a hung body. Registration by
  re-observation is built and measured (ledger 2026-11-07, PARTIAL): first contact 2.6 → 2.3 cm at 50 mm, re-contact
  2.5 → 2.1, the 1 cm bar missed by two; the residual is the 3 cm voxel on a riser's edge: 1.5 cm voxels and a flat-ground gate on the datum take the
  error beyond 3 cm from 22 % to 13–16 % at 50 mm but the RMS floors near 2 cm, and the field cannot be the datum's
  second source (ledger, same day). Step 2 built and measured (ledger 2026-11-07, two forms): the prediction carries its spread; MotorEPMv2 has a
  per-leg `swing_target_topic` ([lift_mult, reach_m] × 4); `FootholdShaper` lifts the leg whose toe must rise and reaches
  past an up-edge — PARTIAL: a weak gain at 38 mm, a loss at 50, a scaled swing lift is not a step up; on the graded
  flight it FLIPS the body backward at the 64 mm riser (ledger 2026-11-07, the mechanism reproduced). **The pose
  evaluator** `SupportModel` (ledger 2026-11-08; `TerrainMemory patch_topic` feeds it; `sm_*` in the log of both
  stairs configs): bearing toes, static load shares, the support margin and each toe's LIFT margin from the commanded
  FK, the up vector and the terrain memory — the shares track the FSR shares at r ≈ 0.7, and the model shows the
  gait is a TROT with no static margin anywhere (two or three toes bearing in 87 % of rows, 55–75 % of lifts unsafe
  in both configs), so the flip is the trot's unsupported phase stretched by the policy's lift. **The stance depth
  handle** (`MotorEPMv2 stance_depth_topic`, ledger 2026-11-08; arms `sim60_stairs_shift*` with the `ConstantSource`
  scaffold) pitches the body as asked, byte-identical when off, and does NOT move the FSR share — a pitch is not a
  weight shift, as the model predicted; the shift a crawl needs is the body's translation over the planted toes, which
  the stance stroke already makes. **The crawl as a GATE on the lift** (`LoadPhaseGait margin_topic`, ledger 2026-11-08; arms
  `sim60_stairs_crawl` / `_cap`) was measured: the trot relaxes HALFWAY — static support doubles on the flat at a 10–20 %
  speed cost, no deadlock there; on the stairs support rises a third, tilt falls, the climb is unchanged (every arm stops
  at the 64 mm riser) and 20–29 % of the run is spent with every bearing leg held, because the held legs sit at the end
  of their stroke and nothing translates the body — a gate cannot CREATE support. **The sequencer** (`PoseSequencer` → `MotorEPMv2 pose_topic`, ledger 2026-11-08; `sim60_stairs_seq` in the
  launcher; the body publishes its leg model under `OGMA_PICRAWLER_LEG_MODEL`) is built: a pose-level controller
  with IK on the body's own FK, a load-seeking stance, and a crawl of SHIFT / LIFT / SWING / LOWER gated by the support
  model. The controller works (static support 89–98 % of rows, never flipped in eight runs, landings 2–6 mm from the
  predicted ground on the flat) and the planner does not yet walk (0.1 m per minute; the rear legs starved by the
  greedy leg choice; the stairs reached, one 12 mm riser climbed once). Second form (same day): the FSR filtered
  (operator), the fixed wave order, the standing sector ±0.9 rad — a balanced four-legged crawl on the corridor at
  0.2 m/min, statically supported 96–98 % of rows; on the staircase's approach it misses landings and times out swings
  because the terrain memory's frame rides the STRIDE odometry, which the crawl does not drive. Third form (same day, the operator's
  observation that the rear legs never lifted): a SETTLE phase on engage, body-frame lift heights, the blocked-toe rule
  tightened, the levelling extend-only, the patch's elevation off — with zero-mean levelling, on all 4 traces every leg lifts
  2.7–4.6 cm in turn, no missed landing, tilt 0.01–0.08, 0.35–0.45 m per run; the first riser reached. A heading hold (the toes rotated during
  SHIFT against the odometry's yaw, referenced to the frame's zero) ends the yaw drift (±0.02 rad); the sequencer
  publishes its own odometry (`odom_seq`) for the memories, which over-reads the real travel by a third as the stride
  odometry did (the toes slip in the shift). The slip measured (ledger 2026-11-08): the body realises 82 % of the
  commanded shift, `shift_realised` 0.82 puts `odom_seq` within 3–7 % of the true travel. The memory's datum tried
  four ways and measured; the sequencer configs carry `datum_source fused` (the belly's levelled change tick by tick,
  the touch rule's innovations as a slow offset at gain 0.3): the 3–9 cm drifts are gone, a positive bias near 1 cm
  remains in every source (the toe lands a centimetre below the ground it recorded — the toe height at the contact
  edge is the next measurement). The UI starts with the field's rays and the touch clouds hidden ([Y] / [X] show
  them). **Lever 1 of the memory-as-prior series shipped** (ledger 2026-11-08): the lowering descends fast to a standoff
  above the predicted ground (5 mm + the larger of the memory's sigma and the running landing error) and a landing on a
  riser's edge is moved to flat remembered ground — the step 1.90 → 1.72 s on the corridor, −4 % on the stairs, no new
  misses, the field lesion still lands every toe. **The bottleneck is a STALL on the flat approach** (ledger, same day):
  2 of 8 seeds (11, 17) stop before the first riser, one leg stepping in place while a rear toe at its reach limit blocks
  every shift that would make its own lift safe (a symmetric stance has both rear legs at zero static margin); three
  local rules (creep on load, advance yield, relief step) refuted, kept as knobs at 0. **Lever 2a, the POSE SEARCH, shipped as `plan 1`**
  (ledger 2026-11-09): leg, landing and body shift chosen together one step ahead with the wave's next leg kept
  liftable — no stall in 8 of 8 seeds (the controller 6 of 8), a tie on distance, the step 0.5 s slower, 0–4 sunk
  landings a run. **The sim's toe-height channel was the rest pose** (ledger 2026-11-09): `toe_y` under brain mode
  read zero servo targets, so every touch height, the datum series and the landing errors of 2026-11-07/08 were a
  constant tilted by the IMU; fixed by `OGMA_PICRAWLER_CMD_FK_SOURCE=1` in the sequencer and stairs-instrument configs
  (the robot's host was never affected); on the live channel the sequencer's climb regresses on 4 seeds (0.58–0.73 →
  0.30–0.65 m) — the memory's consumers were tuned on a lucky flat prior. **The freeze the operator saw** (ledger
  2026-11-09): the stepping leg's IK pinned at both joint stops in the folded-up branch for a target below, the real leg
  wedged against the chassis; fixed by the IK RE-SEED (`ik_reseed_ticks` 25, shipped): no freeze in 8 of 8, misses 0–1,
  two graded seeds climb three risers from 0.3 m. The landed-height stance and the crouch measured REGRESSION / NULL,
  kept at 0. **The hung toe** (operator; ledger 2026-11-09): a toe asked up whose contact flag never clears is caught on
  the riser's face; it is dragged 2 cm along the ground toward the hip, then lifted 2 cm higher (`hang_ticks` 20,
  shipped): no fall in 8 of 8, 4 of 4 graded seeds climb; the operator's weight-shift-back form fell 8 times and walked
  backward; the IMU-integrated backward-surge sign is noise at the centimetre (refuted as a detector). **2026-11-12, three levers in the operator's order** (ledger): A, the solver tries the other signs
  (`ik_multistart 1`, WORKING: the 50 mm bench climbed by 4 of 4, misses and re-seeds to zero, hangs 13–38 → 0–1 —
  most "hangs" were the solver's wrong branch); B, the hung toe form 3 (unload by the margin shift, full lift, outward
  arc, noise on the retry; PARTIAL, shipped); C, landings penalised for a face ahead (NULL at 3 cm / 2 cm, off).
  **`sim60_stairs_seq2.json` is the OBSERVATION config** (launcher), frozen at this date. **Lever 3, the FRONT DROP, shipped** (`front_drop_gain` 0.2; ledger 2026-11-12): the front toes held
  shallower by the nose-up pitch so the chassis front comes down and the centre of mass forward — WORKING on the 38 mm
  bench (no freeze, no miss, 0.47–0.72 m against 0.36–0.41), PARTIAL at 64 mm; the operator's fourth-step freeze is a
  POLE LOCK (the real knee carried past straight at full extension, invisible without joint or current feedback — the
  servo rail's current is the sensor to fit); the depth cap measured PARTIAL and kept at 0. Clip-and-re-acquire built and measured (PARTIAL / REGRESSION, kept at 0: the clip
  turns the locked leg's slow freeze into a fast loop in place). The lock forms against the STEP, not the chassis
  (collider-off experiment), the toe in the air with no load: invisible to the FSR. **2026-11-13:** the front drop FILTERED (`front_drop_tau_ticks` 50; unfiltered it bobbed the planted front legs),
  and the LANDING RADIUS (`land_r_min_m` 0.07: a stance collapsed inward looped one leg in place; the search must carry
  the base's width); clip / re-acquire and the unloaded-toe shift measured and kept at 0. On the launcher's layout (seed
  42, 13 000 ticks) the stack reaches the fourth tread with no missed landing. **2026-11-14:** the rear legs walked to a
  STRAIGHT KNEE by the search (`reach_max_m` 0.14 horizontal is a straight leg at the stance depth); the EXTENSION MARGIN
  (`ext_margin_m`, default 0) measured PARTIAL — the 64 mm bench's rear legs no longer straighten, frozen windows and the step
  down, the launcher layout a riser further, the 38 mm bench mixed — kept at 0; the lifting leg's own pre-lift shift is the residual. **2026-11-14 (later): the sequencer is FROZEN as a scaffold** — the overdue leg, the blocker, next-leg-liftable
  and the plan drift (the plan is right, its own reflexes move the landing ~6 cm) are in the ledger; the work now follows
  [`learned_stepper_plan.md`](learned_stepper_plan.md): de-scaffold onto the generator and belief filter. **Next:** the 64 mm riser (the pole lock:
  a per-servo stall instrument, then a body-level escape), the memory's touch taken when the toe bears, the rear landing
  short of a face; benches: the launcher layout, the graded flight from 0.3 m and `OGMA_PICRAWLER_STAIRS_H_MM=38|50|64
  _N=3 _START_M=0.3`. To read an operator's UI run, turn on the launcher's verbose log first. IN_FLIGHT. Then the robot: the
  VL53L5CX driver and the staircase from lumber. Configs in the launcher: `_sim60_stairs` (instrument) and `_sim60_stairs_step2` (the policy). On the robot: step 2, the VL53L5CX
  driver and mount (it shares the belly ToF's default I²C address), then the admission run at the box, wall, pillow
  and the 38 mm step; the stride channel's two gates are a bench lever for `_cs_pf_sl0` as they are. The robot's next session: the sonar through
  ogma_host, the brain's cloud against the twin's at the toe height, whether the six nodes reappear. The
  front hip2 origin shifts (+49 µs P4, −62 µs P10) are a servo-map lever for a gait A/B, not applied. `touch_ready` leaves the FR toe on the floor (~300 g).
- **Before climbing: the belly ToF's pitch compensation** ([register O73](open_items_register.md)). The brain reads the
  uncompensated clearance; a pitched chassis reads as a changed height to the stance press and the learned stance
  height. The compensated channel exists in benchd at gain 0; switch and A/B it on slopes before any climb work.

## Procedures

- **Deploy:** `ssh picrawler 'cd ~/xaq-ai && git fetch -q origin && git merge --ff-only -q origin/picrawler-dev'`,
  then `cmake --build pi_host/build --target ogma_host -j3` on the Pi (~1 min). No service restart: the dash
  starts the new binary on the next run. Deploys need the operator's go-ahead.
  **Read `df -h /` on the Pi first** (2026-11-21: the card was full of `benchd` day logs and nothing could be fetched or
  built; copy the logs home, verify, ask before deleting). When `origin` has not been pushed, the commits can go straight to
  the robot: `git push ssh://picrawler/home/xaqmusic/xaq-ai HEAD:refs/heads/deploy-<date>`, then
  `git merge --ff-only deploy-<date>` there (done 2026-11-21). A new `ogma_benchd` takes effect only at a service restart,
  which is the operator's.
- **After a boot** the Pi answers on `10.0.0.114` before `picrawler.local` resolves.
- **Runs land in** `~/xaq-ai/pi_host/log/dashrun_<stamp>/` (feed, brain_diag, events, meta) plus the host log
  `dashrun_<stamp>_…__<config>.log`. Copy them to `~/xaq_runs/robot_<date>/`.
- **The operator powers off after every run** (bench supply). The dash flushes to the SD card and says SAFE TO
  POWER OFF. A red light on power-up was cleared by reseating the power (2026-10-27).
