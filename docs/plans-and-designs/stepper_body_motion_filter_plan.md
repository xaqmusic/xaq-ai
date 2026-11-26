# The stepper's body-motion filter — predicting the acceleration a step will cause

*Plan, 2026-11-26 (operator + Claude). A sub-plan of the [learned careful stepper](learned_stepper_plan.md): it supplies
the fast prediction that plan's step model lacks, and an outcome the operator named. Nothing here is built yet. The
companion explainer (all stepper components, scaffold versus learned, with block diagrams) is published as an Artifact (https://claude.ai/artifact/LZ6ZeTeTzkLZQzCMoboy1A, private to the operator) and
is updated as these stages land; its source is [`docs/reports/stepper_architecture.html`](../reports/stepper_architecture.html).*

---

## 0. Why

**The operator's error (2026-11-26).** After labelling seven yanks on the IMU overlay video of 200 s run 2
(`mission_20261126_073651_m200` e03): *"the error our stepper needs to reduce is the energy in this acceleration."* The
operator's readings of the robot's low-passed forward acceleration: good forward movement is always positive; a perfect
rear step is almost noise-free; a yank is a rear leg failing to clear during its swing; a backward tilt with a large
upward pitch swing is the weight not far enough forward before a rear lift (loud, not a yank); a front leg dropping off a
block is its own shake. **Pitch alone is not the sign**: normal traversal pitches the same.

**What the measurements say** (ledger 2026-11-26, the three entries after the 200 s runs; scripts in
`~/xaq_robot_runs/analysis_20261126/`):

- Low-band (< 3 Hz) mean-square forward acceleration over lift→touch + 0.5 s ranks the perfect step at 0.011 (a weight
  shift scores 0.013) against 0.15–0.38 for the worst tilts and yanks (70 steps, one run).
- A yank is a jolt, not a clean backward surge: swing peak-to-peak 4.1 m/s² against 1.8 (other rear) and 1.9 (front);
  the integrated velocity's sign does not separate (AUC 0.57). On rear swings only, peak-to-peak > 2.5 m/s² caught 6 of 7
  with 5 other alarms; the pitch dip > 4° caught 6 of 7 with 10, several of them clean climbs.
- The stepper registered none of the body's motion: its odometry adds only realised shifts; its IMU drag sign
  (`drag_back_m`, 2026-11-09) is off and on the robot reads 0, because **the robot publishes no accelerometer topic**
  (`reality.proprio.imu` is the 4-D legacy token; the simulator publishes `reality.proprio.imu6`, the robot does not) and
  the robot config points the stepper's `imu_topic` at the legacy token. `YankSense` (2026-11-24, off) reads attitude
  change during a swing, which is the pitch confound above.

**The gap in the learned stepper plan.** Its step model (§1 there) predicts touchdown error, corrections, hangs, load
shares and room. Nothing predicts the body's motion from what the legs were commanded to do, so the loudest failures on
the robot (tilt-back, yank) are invisible to it.

## 1. The design: two time scales, one generative model

```
 commanded toe paths (executor)          IMU (imu6), up, contacts, loads          stance features
            │                                         │                                  │
            ▼                                         ▼                                  ▼
 ┌──────────────────────────── FAST: BodyMotionFilter (every 50 Hz tick) ────┐   stance EPM ─► BeliefFilter
 │ predict: body accel = − mean stance-toe accel (body frame) + learned       │        │  (situation b)
 │          residual for this situation and phase                             │        │
 │ correct: accelerometer − g·up, gyro, up                                    │        │
 │ out: innovation, NIS, free/caught belief of the swinging leg               │        │
 └──────────────────────────────────┬─────────────────────────────────────────┘        │
                                    │ per-step summary (into StepOutcome)               │
                                    ▼                                                   ▼
 ┌──────────────────────────── SLOW: StepGenerator (once per step) ──────────────────────────────┐
 │ per (stance node, leg): RLS from the step's action values (lift height, shift before lift,   │
 │ landing offset) to the outcome vector (innovation energy by phase, accel extremes,           │
 │ unpredicted pitch, touchdown error, hang, corrections, progress)                             │
 │ choice: expected free energy over candidates the SupportFloor admits                          │
 └──────────────────────────────────┬───────────────────────────────────────────────────────────┘
                                    ▼  one owned value of the StepIntent (gain-guarded)
                         ScaffoldPlanner intent ─► SupportFloor ─► StepExecutor ─► body
```

### 1.1 Fast level — `BodyMotionFilter` (new, in-process stepper component)

- **The prior comes from the command, not from learning.** The executor moves the body by moving the stance toes in the
  body frame. With planted feet, the body's acceleration is the negative of the stance toes' commanded acceleration (their
  mean, weighted by load once the load shares are trusted). In lift, swing and lower the commanded body motion is zero by
  construction. This is the control input B of a Kalman filter, and it is the scaffold's kinematics, named as such.
- **State:** body forward and vertical velocity, pitch, pitch rate. **Measurements:** linear acceleration
  `a_imu − g·up` (body frame, from `imu6`), gyro pitch rate, pitch from `up`.
- **Noise from the system, never tuned** (CLAUDE.md §5.5): R from the running variance of the measured high band (servo
  vibration), Q from the innovation sequence (adaptive, as the Kalman charter's Stage 4). The filter's gain replaces a fixed
  low-pass cutoff. Note: the simulator's `imu6` accelerometer is already low-passed (`_accel_lp`, `picrawler_body.gd`); the
  robot's is raw. The adaptive R absorbs the difference; the offline stage measures it.
- **The learned residual:** per (stance belief node, executor phase), a local RLS (`DescendingPredictor`'s true RLS, Kalman
  charter K6) of how the measured acceleration departs from the command's prediction:
  `a ≈ A_k · a_cmd + b_k`. In free air A ≈ 1, b ≈ 0 with small spread; where a leg catches, it is not.
- **Outputs:** per tick the innovation and its normalised square (NIS, ~1 when honest); per swing a belief over
  {free, caught} for the swinging leg, from the innovation, the leg's current and its contact flag (the `BeliefFilter`'s
  two-mode switching case, bench S7, where a single-Gaussian filter fails); per step a summary written into the step's
  outcome record.
- **The operator's pitch concern, answered:** climbing pitch is predicted from the toes' commanded heights and costs
  nothing; a tilt-back or a yank is unpredicted and is all error.

### 1.2 Slow level — the step model (`StepGenerator`, learned stepper plan §3)

- **Context:** the stance EPM and its belief (built, Phase 3). The toe positions enter here as support geometry: where the
  weight sits relative to the remaining toes (the tilt-back's cause).
- **Action:** the step's continuous values — the swing's lift height and path, the weight shift before the lift, the
  landing offset (`LandingOffset`, built, gain 0). The toe positions enter here as the planned path (the yank's cause).
- **Outcome vector, extended:** innovation energy in lift, swing and lower separately; the filtered acceleration's
  extremes; unpredicted pitch; the free/caught belief's peak; plus the existing touchdown error, hang, corrections, bearing
  (`AfterTouch`), and **progress** (the missing entry behind Phase 4's regression).
- **Model and choice:** per (node, leg) RLS from action values to outcome, graded by its own error and NIS; the choice by
  expected free energy over the candidates the `SupportFloor` admits — risk is the predicted divergence from the outcome
  priors (a step as quiet as a free swing, touchdown on the predicted ground, no hang), scaled by those outcomes' running
  spread; epistemic value is the model's own uncertainty.
- **A vocabulary of step outcomes:** an EPM over each step's innovation signature (quiet, tilt-back, yank, front drop,
  impact). Its nodes give credit assignment its handle (a tilt-back blames the shift; a yank blames the lift); its TLE says
  how unfamiliar a step's outcome was. The operator's labels are **evaluation only** (NMI), never targets.
- **No clusterer for phase:** the executor's phase is the stepper's own state (an action, not a percept); within-phase
  progress is a smooth basis.

### 1.3 The chicken-and-egg problem, per level

- **Fast:** none. The prior is the command's kinematics; learning fills the residual only.
- **Slow:** under a frozen scaffold the step is a near-deterministic function of the stance, so an action-conditioned model
  cannot separate the action's effect from the situation (the learned stepper plan's Phase 4 lesson). The resolution is that
  plan's: the learned layer owns one value and varies it through its epistemic term while ungraded, exploiting once graded.
  The scaffold remains the experience generator and the fallback.

## 2. Stages and gates

| Stage | Build | Gate (measured) |
|---|---|---|
| F0 | **The robot publishes `reality.proprio.imu6`** (`ogma_host`: body-frame accelerometer in m/s², gyro in rad/s, the simulator's axes and units); the robot config's `imu_topic` → `imu6` | a still and a tilt test read back against `host.log`; the stepper's `swing_d_fwd` moves on the robot; `YankSense` and `drag_back_m` stay off (diag-only change) |
| F1 | **Offline filter** (Python) on recorded robot logs: commanded toe paths from `host.log` actions through FK, IMU at 50 Hz, contacts from the state feed | per-step innovation energy beats raw energy and the pitch dip on the operator's labels (held out); NIS ≈ 1; beats the per-leg mean and persistence baselines; ordinary climbs not flagged; fitted on one run, evaluated frozen on another |
| F2 | **Simulator parity** on the block bench with the honest torque cap (`HONEST_TORQUE_CAP 0.25 / HOLD 0.6`, memory *sim servo cannot stall without the cap*) | the sim's `imu6` shows the same signatures (quiet free swing, yank, tilt-back) — if not, development of the levers is robot-side |
| F3 | **`BodyMotionFilter` in C++, shadow**: in-process component, its summary appended to `StepOutcome` | off byte-identical on the golden traces; on, field-identical except the new diag/outcome fields; its F1 metrics reproduced on sim and robot logs |
| F4 | **Step-outcome EPM and the free/caught belief**, instruments | the outcome EPM bakes and separates the labelled kinds (NMI against labels); the belief is consistent and flags the labelled yanks earlier than `hang_ticks` |
| F5 | **Lever: lift height owned by the learned layer** (rear legs first), outcome extended per §1.2 | learned stepper plan Phase 4/5 form: gain 0 byte-identical; corridor no-harm; block bench (sim, torque cap) — innovation energy per step falls with practice at no cost in progress per step, loops or falls; then the robot |
| F6 | **Lever: the weight shift before a rear lift** | as F5; the `SupportFloor`'s veto rate reported (this value touches support) |
| F7 | **The caught belief replaces the hang/obstacle thresholds** as the freeing move's trigger | as F5; fewer hangs and phase timeouts per crossing |

One lever at a time; every stage defaults off; seed-averaged in the sim; on the robot, runs are signals and are paired with
their controls.

## 3. Evaluation protocol for this paradigm

- **The unit is the step**, scored when it completes (memory *a dwell is one observation*).
- **Baselines** for every prediction: the global mean, the per-leg mean, the same leg's previous step.
- **Consistency:** NIS ≈ 1 per dimension, per node where counts allow.
- **Operator labels are held out:** yank / tilt / quiet from the overlay videos, used for AUC and NMI only.
- **Learning and transfer:** practice curves (error per doubling of steps); a frozen-model evaluation on a run not seen.
- **Blind-metric pair:** innovation energy per step is always read with progress per step (standing still scores zero
  energy), plus loops, falls, hangs, current.
- **Sim → real:** each stage states which world it was measured in; the robot's own logs are replayed through the C++
  component before any robot run (memory *dead reckoning carries the sensor's error*: replay the log through the module
  first).

## 4. Doctrine checks

- **Rewrite rule:** no behaviour is implemented; the stepper descends the error of its own prediction of the body's motion.
- **EPM first:** the context is the stance EPM; the outcome kinds are an EPM; no hand-made binner, confidence scalar or
  clusterer. The fast filter is a Kalman filter on a continuous state the scaffold's kinematics already define — the one
  place a literal filter drops in (Kalman charter).
- **No reward:** every outcome is a prediction error or a sensed quantity.
- **Markov blanket:** IMU, commanded toes, contacts, loads, current — all egocentric. The zone camera is a harness
  instrument and never an input.
- **Scaffold named:** the command's kinematic prior and the frozen planner are scaffolds; the residual model, the beliefs
  and the step model are learned.

## 5. Open decisions

1. **Which value first** — lift height (the yank; does not touch support) or the shift before a lift (the tilt-back).
   Recommended: lift height.
2. **Placement** — in-process (no tick of latency, as the Phase 2 split chose) or a bus module. Recommended: in-process.
3. **The command's acceleration** — differentiate the executor's commanded toe targets, or its commanded joint angles
   through FK (what the servos were sent). F1 compares both.
4. **Outcome record size** — appending to `StepOutcome` changes the `step.outcome` token length; its readers
  (`stepper_outcomes.py`, `LandingOffset`) must be checked.

## 6. Status

| Stage | State | Date |
|---|---|---|
| F0–F7 | not started; plan written | 2026-11-26 |
