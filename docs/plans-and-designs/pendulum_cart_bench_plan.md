# The pendulum cart — a small bench for the growing Bayesian filter as a driver

*Plan, 2026-12-10 (operator + Claude). Nothing here is built. The companion explainer for an outside reader is
[`docs/reports/pendulum_cart_bench.html`](../reports/pendulum_cart_bench.html), published as an Artifact and updated as
stages land. Parent threads: [`generator_and_belief_filter.md`](generator_and_belief_filter.md) (the filter's primitives, G1–G5),
[`stepper_body_motion_filter_plan.md`](stepper_body_motion_filter_plan.md) (the same idea on the picrawler's stepper), the
[Kalman charter](epm_kalman_lessons_plan.md). The first two live on `picrawler-dev`.*

---

## 0. Why

**The operator, 2026-12-10:** progress with the growing Bayesian filter on the picrawler's stepping is slow, and the stepper is
too complex a paradigm to verify that the approach works. Go back to a cart and pole with the filter as the driver. Not the
Gym task (which resets when the pole passes 12°): the continuous embodiment, a cart on a belt with a pole that rotates freely
about one end and carries a weight at the other. The brain's error is the time the pole is not vertical. Sensory inputs mimic
a real rig as closely as possible and pose a useful robotics problem.

**What the stepper bench cannot give and this one can:**

| | picrawler stepper | pendulum cart |
|---|---|---|
| true state | 18 joints, contacts, terrain; unknown on the robot | 4 numbers, known exactly in the simulator |
| optimum | none known | closed form: an extended Kalman filter with the true model (estimation), LQR plus energy pumping (control) |
| a fatal event | falls, jams, a burned servo | none: a fallen pole is another state |
| run cost | ~52 ticks/s in Godot | an ODE: thousands of ticks/s headless |
| scaffold under the learner | a frozen hand-written planner | none |
| what the filter must supply | a residual on a kinematic prior | everything: state, velocity, the effect of action, a plan |

**What it tests that is still missing in the substrate.** The generator note's table lists the Kalman elements: the measurement
model (Generator, `WORKING`), the belief (BeliefFilter, `WORKING` on the bench, an instrument on the body), and **control B —
the effect of an action — `not built`** (its G4). The BeliefFilter's transitions are `T(i → j)`: they carry no action, and
nothing consumes its output. The pendulum cart cannot be driven without both. It is the smallest body on which the filter has to
close the loop.

## 1. The rig being mimicked

The common hobby and teaching build. Every number below is a default for the simulator and a parameter, not a tuned constant.

| Part | Real rig | Simulator default |
|---|---|---|
| Rail | linear rail or V-slot, 0.8–1.0 m | travel ±0.40 m between the limit switches, hard stops 2 cm beyond |
| Drive | toothed belt looped over two pulleys, the cart clamped to it, a stepper on one pulley | the cart is moved **kinematically**: the action is a commanded acceleration |
| Stepper limits | torque falls with speed; beyond the envelope it skips steps | `|a| ≤ 15 m/s²`, `|v| ≤ 1.5 m/s`; skipped steps are a later perturbation, off at first |
| Cart position | the step count (200 steps × 16 microsteps on a 40 mm/rev pulley = 12.5 µm) | exact unless steps are skipped; homed on a limit switch at start |
| Limit switches | one at each end, also used for homing | two binary channels |
| Pole | a rod on a bearing, a weight at the free end, rotates through 360° | effective length `L` = 0.30 m, small viscous and Coulomb pivot friction |
| Pole angle | incremental optical encoder on the pivot shaft, 600 lines → 2400 counts/rev (0.15°) | counts, zeroed where the pole hangs at rest at power-on; no absolute reference, no velocity |
| Loop rate | 200 Hz–1 kHz on a microcontroller | the brain at 50 Hz (the repo's tick), physics at 1 kHz with the command held between ticks |

**Dynamics** (θ from upright, positive toward +x; the cart's acceleration `u` is the command after the stepper's limits):

```
L · θ̈ = g · sin θ − u · cos θ − friction(θ̇)        ẍ = u
```

One free degree of freedom. Hanging period 2π√(L/g) = 1.10 s; time constant of the fall from upright √(L/g) = 0.175 s, or
8.7 brain ticks. At 1 rad/s the encoder moves 7.6 counts a tick, so a velocity taken by differencing has a resolution of
0.13 rad/s: velocity must be inferred.

**The existing Gym body stays as it is.** `cart_body.gd` and its configs are the pre-doctrine CartPole-v1 bridge (bang-bang
force, the angle divided by 12°, `hit`/`miss` reward events into a dopamine and Q-table path). It is an interesting artifact and
a possible baseline; the new body is a new script and scene.

## 2. The error (rewrite rule)

The behaviour wanted is "swing the pole up and hold it there". The error it minimises:

- **A prior over what the brain senses, not a reward.** The brain expects to sense the weight above the pivot and still, and
  the cart away from the rail's ends. In encoder terms the reference is the one the rig gives for free: the pole hangs at rest
  at power-on, and upright is half a turn from there.
- **Per tick:** the surprise of the current observation under that prior. With the encoder: `1 − cos θ`, the inferred angular
  rate, and the limit switches. Each term is scaled by its own running spread (CLAUDE.md §5.5), never by a constant.
- **Channel check (rewrite rule step 2):** the encoder carries θ directly; the rate is not sensed and is the filter's to infer;
  the rail's ends are sensed only at the switches, and the step count carries position between them. No hidden state is without a
  channel.
- **"Time vertical" is the metric the operator reads, not the signal the brain descends** (§6).

## 3. Sensor progression (agreed 2026-12-10)

| Order | Channel | Robotics problem | Notes |
|---|---|---|---|
| 1 | step count, limit switches, pivot encoder | quantisation; no velocity; an incremental zero | the base, cheapest to grade against the simulator's truth |
| 2 | IMU on the pole (gyro + accelerometer) | gyro bias and drift; an accelerometer that mixes gravity with motion | how a balancing robot or a legged trunk senses tilt; fusion with channel 1; then lesion the encoder |
| 3 | camera on the frame | pose from pixels, a frame or two of latency, blur on a fast swing | the visual EPM path; fusion; lesion test |

**A property of the pole IMU that the build must respect.** For an accelerometer at distance `r` from the pivot of a freely
pivoting pole, the dynamics above give

```
tangential:  f_t = (r/L − 1) · (g · sin θ − u · cos θ)
radial:      f_r = g · cos θ + u · sin θ − r · θ̇²
```

- Mounted at the weight (`r = L`, the centre of percussion), the tangential axis reads **zero at every angle**: the pole falls
  as fast as gravity pulls that point, so the sensor feels no tilt. Only pivot friction shows.
- The radial axis carries `cos θ`, which is flat at upright (insensitive exactly where balance happens) and mixed with the
  centripetal term.
- Mounted near the pivot (`r` small) the tangential axis reads `−(g sin θ − u cos θ)`: tilt, mixed with the cart's own commanded
  acceleration, which the brain knows.
- So the mount position is a design choice of the channel (open decision 4), the gyro is the workhorse, and the tilt reference
  has to come from the model: this is a harder and more useful fusion problem than a trunk IMU, where the body is held against
  gravity by its legs.

## 4. The architecture under test

```
 step count, switches, encoder counts            last command u
              │                                        │
              ▼                                        │
   observation (sin, cos, x, switches)                 │
              │                                        │
              ▼                                        │
   EPM  ─── nodes earned over the pole's states ───┐   │
              │ winner, TLE                        │   │
              ▼                                    ▼   ▼
   BeliefFilter: belief over path states  action-conditioned model, per node:
   (predict, correct, NIS)                next observation ≈ A_k · o + B_k · u   (RLS, graded by its own error)
              │                                    │
              └──────────────┬─────────────────────┘
                             ▼
        selection: expected free energy over a short horizon of candidate commands
        (risk = predicted surprise under the prior of §2; epistemic = the model's own uncertainty)
                             │
                             ▼
                 commanded cart acceleration → stepper limits → belt → cart → pole
```

Parts, with their state today:

1. **Observation and conditioning.** `(sin θ, cos θ)` from the counts, the step count scaled by the rail, the switches. The
   common mode is small here, but rule 2 of CLAUDE.md §0 still applies: the cart's position and the pole's angle have different
   scales and rates. The hidden velocity enters through the path (§4.1).
2. **EPM** (built). Its vocabulary grows over the cylinder of pole states. Diagnostics as on any body: nodes, baked, TLE.
3. **BeliefFilter** (built on `picrawler-dev`, instrument). Used unchanged first; its consistency statistic (NIS ≈ 1) is the
   first gate.
4. **Action-conditioned model** (not built; generator note §3.3, G3/G4). Per node, a local linear model from the observation and
   the command to the next observation, by the DescendingPredictor's true RLS (charter K6). Near upright this is a linear system
   and the per-node model is exactly what a Kalman filter's F and B are; across the swing the nodes tile a nonlinear one.
5. **Selection** (not built). Expected free energy over candidate command sequences rolled through 3 and 4. Balance needs a
   horizon of a few ticks. **Swing-up needs about a second**, because from hanging the one-step change in the error is zero for
   every command: this bench does not pass with the arbiter's one-step horizon
   ([loop recipe](loop_and_arbitration_recipe.md)). How the horizon is reached is open decision 3.
6. **Growth from generative failure** (generator note §3.4, G5, not built). Where the per-node model's error stays high after
   baking, the node should split. The swing's fast region is where this would show.

No reward, no teacher, no clusterer besides the EPM, no scripted swing-up. The reference controller of §5 is an instrument and
never an input.

### 4.1 Velocity from the path (agreed 2026-12-10, operator's proposal)

The encoder reports angle and nothing else. The rate is read from **the path the winner takes through the EPM's graph**, not
from differencing the encoder and not, at first, from a history in the EPM's input. The operator's earlier use of the path was
a supervised classifier for audio events and binaural direction (private `ami-awen` repo; path plus nodes beat a kNN control).
That result motivates the arm; the design below is derived for this problem, which differs in four ways: the estimate is needed
now and not after the sequence ends, the brain's own command bends the path, the target is the next token and not a label, and
the resolution needed changes across the state space.

**What the path measures.** Entering node `j` from node `i` after `d` ticks in `i` is a measurement of latent velocity:
`(c_j − c_i) / (d · dt)`, with `c` the node centres. Three pieces of evidence, all already in the RealityToken stream:

1. *Came-from*: the last different winner. It gives the sign of the rate.
2. *Pace*: the ticks the last crossing took. It gives the size of the rate, to the resolution of the node's width.
3. *Not having left yet*: staying in `j` longer than the last crossing took means the pole has slowed. Absence of a crossing is
   an observation, and it arrives every tick.

**The state the filter believes over.** `s = (j, i, p)`: the current node, the came-from node, and a pace bucket
`p = bucket(max(d_prev, d_now))` on a log scale (1, 2, 3–4, 5–8, 9–16, 17+ ticks). Only pairs `(i, j)` that have occurred
exist, so the table is sparse; on this pole's ring it is about nodes × 2 directions × 6 paces. A fast pole that jumps a node per
tick appears as a pair that is not a graph edge, and the hop is its pace.

**What is learned.** Per tick, counted with the BeliefFilter's Dirichlet smoothing: `P(s' | s, u)`, where `s'` is either "still
in `j`" with the pace advanced, or "entered `k` from `j`". This is a duration model per node (a semi-Markov chain) made
tick-level so the command can act inside a dwell. A node entered counts once however long the dwell
(memory: *a dwell is one observation*); the per-tick stay/leave counts are the hazard, not repeated sightings.

**Reversals and flicker.** A pole at the top of its swing enters `j` from `i`, slows, and returns to `i`: that reversal is real
and is the most informative event on the path. A pole resting on a node boundary dithers between two winners with the encoder's
last count: that is not. The winner changes only when the challenger wins by a margin of one encoder count.

**The cart.** The pole's motion depends on the command and not on where the cart is or how fast it moves, so the path is taken
over a pole-only vocabulary. The cart's position is the step count and enters selection through the rail term of the prior.
Whether the cart gets its own EPM or stays a raw term is open decision 8.

**Where it is expected to be enough, and where not.**

- *Swing-up*: the energy-pumping reference needs only the sign of `θ̇ · cos θ`, which is (node, came-from). Expected sufficient.
- *Balance*: at 0.2 rad/s a 5° node takes ~22 ticks to cross and the fall's time constant is 8.7 ticks. Reading that rate
  within two ticks needs nodes of ~0.5° (three encoder counts) near upright. The vocabulary must be fine there and coarse
  elsewhere, which is growth where prediction keeps failing (G5, stage P9) and not a hand-set grid.
- *Risk*: slow passes near upright are rare under random commands, so those states fill slowly until swing-up starts
  delivering the pole there with little energy left.

**How it is settled (stage P2).** Three arms on the same recorded runs, graded on 1-, 5- and 25-tick prediction against the EKF
floor: node only (control, expected to fail); path state (primary); two-reading history in the EPM's input (comparison). First,
before any learning, an instrument reading from the simulator's truth: the spread of the true rate within each node, within
each path state, and the floor's, swept over node width. It says what node width the path needs near upright.

**Result of the truth reading (2026-12-10, §11.3):** the path state carries the direction and a coarse speed, as predicted
for the swing-up, and is too coarse for balance at any node width tried. The proposal that follows from it is in §11.3.

**Guard.** A `state` option on the BeliefFilter (`node` default, `path`); with `node` the module is byte-identical.

## 5. Instruments and references

Built in stage P1, before any learner is graded:

- **Estimation floor:** an extended Kalman filter given the true model and noise, on the same observations. Every prediction
  the learned filter makes is read against it and against persistence.
- **Control ceiling:** energy pumping for the swing-up handing to LQR near upright, with the true state. It answers "what does
  a solved rig score on this metric with these stepper limits".
- **Control floors:** zero command, random commands, and a one-step greedy descent of §2's error (expected to fail the
  swing-up; it is the control that shows the horizon matters).
- **Truth** (θ, θ̇ from the simulator) is used for grading only and is never published to the brain.

## 6. Metrics

| Metric | Blind to | Read with |
|---|---|---|
| **upright share**: ticks with the pole within ±10° of upright **and** below a rate threshold | a slow drift through the band | longest hold |
| raw share within the band (no rate condition) | a spinning pole, which crosses upright every turn | reported only to show the gap |
| **longest continuous hold**, and the distribution of holds | one lucky hold | upright share, count of holds |
| **time to first hold** from hanging, and after each fall | a rig that never falls | catches per fall |
| cart: RMS position, limit-switch hits, time against a stop | — | a hold that pins the cart at an end is not a hold |
| command: RMS acceleration, share of ticks at the stepper's limit | — | the same balance bought with a saturated drive is worse |
| filter: NIS, k-step prediction error against the floor and persistence, inferred-rate error against truth | — | per node where counts allow |
| vocabulary: nodes, baked, TLE, growth after a perturbation | — | liveness, as on the Cell |

The unit for a rare outcome is the event (a fall, a catch), not the run (memory: *a rare outcome needs events, not runs*). A
hold counts once however long it lasts (*a dwell is one observation*).

## 7. Stages and gates

One lever at a time, every stage off by default, seed-averaged. n = 6 is a signal; a finding needs n ≥ 20 varied seeds and the
perturbation stage.

| Stage | Build | Gate (measured) |
|---|---|---|
| P0 | **The rig**: the dynamics, stepper limits, encoder counts, switches, as one small C++ body used by a headless bench and by a Godot scene for watching | zero command and zero friction conserve energy to 1e-4 over 10 min; hanging period within 1 % of 1.10 s; the same command sequence gives the same trace in the bench and in Godot; hitting a stop does not blow up |
| P1 | **Instruments and references** (§5) and the metric script (§6) | the EKF's NIS ≈ 1; the reference controller swings up and holds within the stepper's limits, or the limits are wrong for this pole and are revisited; the floors score as predicted |
| P2 | **The filter as an instrument** under random commands: EPM + BeliefFilter over channel 1, in three arms (§4.1): node only, path state, two-reading history | first the truth reading of rate spread per state against node width; then: the vocabulary bakes and stops growing; NIS in 0.7–1.4; the path arm's inferred rate beats differencing and the node-only arm; 1-, 5- and 25-tick prediction beats persistence and is read against the EKF floor |
| P3 | **The action-conditioned model**, instrument | prediction given the command beats the same model blind to it at every horizon; its error concentrates in nameable nodes (the fast swing); frozen, it predicts a held-out run |
| P4 | **Balance**: selection on, the pole placed near upright at start (as a hand does on a real rig), no reset when it falls | upright share and longest hold against the floors and the ceiling; a loud result is minutes of hold within the first minutes, on every seed |
| P5 | **Swing-up** from hanging | time to first hold; catches per fall; the one-step greedy floor fails where the horizon succeeds |
| P6 | **Perturbation (d)**: a tap on the pole, a weight added to the end mid-run, skipped steps, an encoder dropout | the belief's surprise spikes, the vocabulary or the local models adapt, the hold returns; recovery time reported |
| P7 | **Pole IMU** as a second channel, then the encoder lesioned mid-run | fusion beats either channel; the hold survives the lesion |
| P7b | **the look-ahead from the reach, knocks left out: WORKING under taps every 10 s** (signal, n = 20; §11.18). Two levers, off by default, on in `brain_p7`: `reach_spike` (4) and `reach_fresh`. Holds what the fixed look-ahead holds under knocks and keeps the reach's gain on 0.50 m; 0.40 m under knocks is 8 points under the fixed look-ahead | 2026-12-14 |
| P8 | **Camera** as a third channel | the visual vocabulary separates pole angles (conditioning first); the hold survives on vision alone at some stated cost |
| P9 | **Growth from generative failure** (G5), if P3 shows persistent local error | split nodes lower the model's error where they split |

A real rig (a stepper, a belt, an encoder, a microcontroller) is within reach if the simulator stages pass; it is not planned
here.

## 8. Where it lives

- `cpp_core`: the rig body and the references in a bench beside `epm_kalman_bench` (the fast path, n = 20 in seconds).
- `godot_host`: a new scene and body script that step the same C++ body and publish the same topics, for watching in the
  inspector. The Gym cart-pole scene is untouched.
- **Run it** (from the repo root; the scene needs the extension built and, in a fresh checkout, one
  `godot4 --headless --path godot_host/project --import`):

  ```sh
  cmake --build godot_host/build --target ami_ogma_host -j8
  g++ -std=c++17 -O2 -Icpp_core/include cpp_core/bench/pendulum_cart_bench.cpp -o /tmp/pcb   # or the CMake target
  /tmp/pcb --gate            # P0 gates
  /tmp/pcb --p1              # P1 tables, n = 20
  cd godot_host/project && godot4 --path . res://scenes/the_pendulum_cart.tscn
  #   keys: 1 rest  2 random  3 greedy  4 reference (true state)  5 reference (encoder)   H hang  P place  T tap  R restart metrics
  #   OGMA_PCART_CONTROLLER=greedy OGMA_PCART_PLACED=1 ... to start in another arm; OGMA_PCART_MAX_TICKS=N prints the trace hash
  #   or from the launcher (godot4 --path .): environment "Pendulum cart", with mode, start, disturbance, tick rate and seed
  #   OGMA_PCART_DISTURBANCE=0.3 OGMA_PCART_SEED=7 for a noisy rig on a chosen seed; the bench takes --disturbance 0.3
  ```
- Topics: `reality.proprio.*` for the step count, switches and encoder; `action.out` for the command.
- **Branch base:** the BeliefFilter, the Generator and the bench scenarios S7–S10 are on `picrawler-dev`, not on `master`. The
  work branches from `picrawler-dev` (open decision 1).

## 9. Doctrine checks

- **Rewrite rule:** §2. No swing-up or balance behaviour is written; both are the descent of one prior's surprise.
- **EPM first:** the only vocabulary is the EPM's. The filter and the local models read its nodes.
- **No reward:** the reward events of the Gym body are not used. The prior is a homeostatic set point on sensed quantities.
- **Markov blanket:** counts, switches, the brain's own command; later a gyro, an accelerometer, a camera on the frame. The
  simulator's θ and θ̇ are grading only.
- **No oracle:** the reference controller and the EKF with the true model are instruments.
- **Scaffolds named:** the `(sin, cos)` reduction of the counts; the homing move at start; placing the pole near upright in P4.
- **Never tune to a scale:** every term of the surprise and every noise level comes from running statistics.

## 10. Open decisions

1. **Branch base.** *Settled 2026-12-10:* the work is cut from `picrawler-dev`, which has the filter.
2. **How the hidden velocity enters the vocabulary.** *Settled 2026-12-10 (operator, after §11.3; measured in §11.4):* the
   EPM's nodes name the regime, and each carries a small linear head over the last change and the command, outside the EPM
   and keyed by its winner. The rate lives in the head as a continuous number. The path and the history states were kept as
   measured arms and lost.
3. **How the planning horizon is reached.** Tick-level rollouts of ~50 steps through the local models, or planning over node
   visits (a few steps, each a dwell). Recommended: tick-level first (simple, cheap on this body), node-level as the arm that
   would transfer to the picrawler.
4. **The command set.** A handful of fixed accelerations, or a continuous value. Recommended: a small symmetric set first.
5. **The pole IMU's mount** (§3): near the pivot (tilt readable), at the weight (tilt unreadable from the accelerometer, gyro
   only), or both as arms. Recommended: mid-pole, with the weight-mounted case as the hard arm.
6. **Loop rate.** 50 Hz as the rest of the repo, or 100 Hz as an arm if P1's reference controller is marginal at 50.
7. **The rate threshold and band of "upright"** in §6: fixed by P1 from what the reference controller holds, before any learner
   is scored.
8. **The cart's vocabulary** (§4.1): its own EPM over the step count, or the raw step count in the prior's rail term.
   Recommended: raw first; the cart's state is commanded and counted, so there is nothing hidden to infer.
9. **A disturbance on the simulated rig.** *Settled 2026-12-10:* built as a seeded rig parameter, default 0 (§11.2). P2 runs
   at 0 and at 0.3.
10. *Settled:* decision 6 (50 Hz) and decision 7 (±10°, 1.0 rad/s), by P1.

## 11. Status

| Stage | State | Date |
|---|---|---|
| P0, bench half | **built, gates pass.** The rig is `cpp_core/include/ogma/body/PendulumCart.hpp` (header-only); the bench is `cpp_core/bench/pendulum_cart_bench.cpp` (`--gate`, `--run`). 14 gates: energy to 2e-10 over 10 min (limit 1e-4), hanging period 1.0989 s (0.02 %), fall time constant 0.1749 s, command sign, speed limit, clipping, hard stop, limit switch, encoder and step count to half a count, determinism, friction only removes energy. Compiled standalone with g++; the CMake target is added and not yet built through CMake | 2026-12-10 |
| P0, Godot half | **built**: `godot_host/src/PendulumCart.{hpp,cpp}` binds the session, `scenes/the_pendulum_cart.tscn` and `scripts/pendulum_cart_body.gd` draw it. The bench and the scene step one C++ session (`PendulumCartSession`), and their observation-trace hashes are compared (`pendulum_cart_bench --hash` against the scene's `RUN_END` line) | 2026-12-10 |
| P1 | **built, gates pass** (§11.1). 50 Hz is enough; the drive's limits are enough; "upright" is fixed at ±10° and 1.0 rad/s | 2026-12-10 |
| P2, truth reading | **done; it changed the design** (§11.3) | 2026-12-10 |
| P2 (merged with P3) | **built, instrument only** (§11.4): a real EPM, the BeliefFilter and five readers under random commands. Node + linear head: 0.15° one tick ahead against a floor of 0.08°, rate 0.086 rad/s against 0.042 (differencing 0.26). Path and history arms lose to constant-rate extrapolation. The BeliefFilter's NIS is 0.49, outside its gate | 2026-12-10 |
| P2, long horizon | **fixed** (§11.5): one rule over the whole circle, given the last command and its own prior, predicts at the true-model floor to one second on the disturbed rig (17.4° against 17.1°). Per-node heads are worse and unstable in long rolls; the nodes do not earn a place in prediction on this channel | 2026-12-10 |
| P2, raw angle | **run** (§11.6): given the raw angle, one rule fails (74° at half a second) and per-node rules recover it (3.4° with 17 nodes; one rule in `(sin, cos)` 1.9°). More nodes make it worse, and a few rolls blow up; the cause of that tail is not established | 2026-12-11 |
| P2, the tail | **explained** (§11.7, operator's hypothesis): the EPM's health sweep was pruning earned nodes, orphaning their rules. With `health_death_spares_baked` on, raw node rules read 4.55 ± 0.55° at half a second (floor 3.9°) at 17 and at 31 nodes | 2026-12-11 |
| P4 | **built, a signal** (§11.8): from a placed start the brain holds the pole 99.0 % of three minutes on its own learned rules, against 1–3 % for the one-tick floors and 100 % for the reference. In the Godot scene and the launcher from 2026-12-11 (key 6; bench and scene traces match) | 2026-12-11 |
| P5 | **swing-up from hanging at rest: WORKING** (signal, n = 20). Two changes to the P4 brain, both needed: stillness asked only as far as the pole is up, and a 32-tick horizon. First hold 3.3 ± 3.8 s (median 2.3 s; reference 2.3 ± 0.5 s), every seed | §11.10 |
| P6 | **perturbation: WORKING for the tap, skipped steps, a silent encoder and a weight within the look-ahead's reach** (signal, n = 20, about 390 events per row; §11.11). Every fall made was caught, in about 1 s. One lever, off by default: told a reading is missing, the brain carries the angle on its own rule. Open: lost encoder counts, a look-ahead that does not follow the pole. Slow re-learning: §11.12 | 2026-12-14 |
| P6b | **re-learning: WORKING for getting back up on a changed pole** (signal, n = 20; §11.12). One lever, off by default (`relearn`, measured at 0.02). Cost: balance on the shortest pole, 94 % to 87 % | 2026-12-14 |
| P7 | **a second EPM over the first level's own outputs: an instrument, built** (§11.17). The pole rule's own surprise marks every tap, and a reach taken from spike-free windows does not collapse under knocks (signal, n = 20). The second EPM's vocabulary bakes; PARTIAL as the source of the look-ahead | 2026-12-14 |
| P8 | **no random phase: WORKING** (signal, n = 20; §11.19). The brain has the cart from the first second and first holds the pole about 3 s after power-on (63 s with the random phase), on 0.20 to 0.50 m, with and without knocks. What the random phase supplied was the error's three scales, not the rules; the scales now come from the brain's own rule (`scale_self`). The lever first built, exploration by drawing the rules from their own uncertainty (`explore`), is NULL here. Scene mode `brain_p8` | 2026-12-15 |
| M1 | **the meta loop, truth reading: a lever exists on the rate scale** (signal, n = 20; §11.20). Fixed rate scales of 20 to 40 hold what the brain's own scale holds for 20 to 45 % less effort on 0.20 to 0.40 m, and hold more for less on 0.50 m. One fixed value near 30 takes most of it, so a vocabulary of situations has little to earn on this handle. The design of the loop is in §11.20; nothing of it is built | 2026-12-17 |
| M0 | **the meta loop's sensor and its first handle: built, instruments** (§11.21). `PendulumCartEpisode` cuts the life into episodes at one setting and reports effort, share of time up and time down after each knock; against the bench's truth the effort is exact, 98.5 to 100 % of taps on a held pole are found, and the time down agrees to 0.003 s. The rate scale has a live multiplier (default 1, traces unchanged; `[` and `]` in the scene). Graph `pendulum_cart_m0.json`, loaded by `brain_p8` | 2026-12-17 |
| D0 | **the two-link rig: built, gates pass, truth reading done** (§12). A regulator given the true model holds both links at 50 Hz on what the brain may read; with no command they fall in 0.55 s; the single rig's regulator on the lower link alone adds 0.1 s. Knocks above 0.2 rad/s and a start beyond about 5° are outside what the true model can hold on this rail and drive | 2026-12-19 |
| D1 | **two links, a truth reading of prediction: one linear rule predicts both links near upright** (signal, n = 20; §12.2). Learned from one minute of falls from a placed start, it is within about twice the disturbance's own floor at 5 and 12 ticks, and it carries over to a held rig. It needs the angle between the links among its inputs. No linear rule here predicts the links going round, and data gathered under a hold does not teach a usable rule | 2026-12-19 |
| D2 | **two links, the brain: PARTIAL** (signal, n = 20; §12.3). On its own rule it keeps both links up a median 1.50 s where no command gives 0.52 s, on every seed, and never past 5 s. The limit is the selection and not the rule: the same search on the true model also gives 1.5 s. In the launcher and the scene, one entry per stage (D0, D1, D2) | 2026-12-19 |
| D3 | **two links, the brain's longer view: the idea confirmed with an instrument, the learned form not yet working** (signal, n = 20; §12.4). Handed the value of where its plan ends, the brain's own rule and search hold both links to the 60 s cap on every seed. A second rule learning that value from what followed makes most lives worse and a few hold 30 to 60 s; taught on the brain's own plans it changes nothing. `IN_FLIGHT` | 2026-12-19 |
| D4 | **two links, a memory of what was done: the form works, the brain's own teaching of it does not yet** (signal, n = 20; §12.5). A situation EPM with a rule for the command per situation, filled with the reference regulator's commands, lengthens stretches steadily on every seed (1.34 to 4.60 s over 30 minutes, still rising); with one situation it does nothing. Filled with the brain's own commands weighted by what followed, it is flat. `IN_FLIGHT` | 2026-12-20 |
| D5 | **two links, the memory adjusted by whole attempts: no gain; the rules wander more than they learn** (signal, n = 20; §12.6). Right-sign and wrong-sign arms both shorten the stretches (0.92 s and 0.80 s at 30 minutes against 1.17 s with no moves); the gap between them is the signal, and it is small. `NULL` in this context | 2026-12-20 |
| D6 | **two links, the memory adjusted by imagined attempts: stretches lengthen steadily on every seed** (n = 20; §12.7). The brain imagines the memory driving one second ahead through its own prediction rule, a hundred times per tick with small adjustments to the present situation's rule, and the rule moves toward what held less error. Median stretch 1.46 to 2.14 s over 30 minutes and 3.06 s over 90, rising in every bin; flat with the rules held still (1.42 s) and worse with the sign reversed (0.86 s). Over four hours (16 seeds) the median reaches 4.34 s, still rising in every half hour but slowing in the last; one stretch reached the cap. `WORKING`, short of a finding (fixed start conditions, no perturbation test) | 2026-12-20 |
| D7 | **two links, the imagined attempts probed and corrected: renewing the imagined command every tick lifts the learning rate** (n = 20; §12.8). A read-only probe grades the imagined second tick by tick against what happened: the two agree for about 0.3 s, then a minority of imagined attempts run into states the brain has never read and swamp the sum. Renewing the imagined memory's command every tick, as the real memory does: median 4.76 s at 90 minutes against 3.06 s, at twice the cart effort; over four hours (16 seeds) 9.54 s against 4.34 s, with 111 stretches at the 60 s cap (`WORKING`). Ending an imagined attempt at the edge of experience makes the forecast accurate (imagined 1.4 times the real sum, from 14) and the learning slower, 2.76 s (`REGRESSION`, in this context) | 2026-12-21 |
| D8 | **two links, old brains against new on a changed rig: an old brain does not adapt to a change in the rig's own motion and is worse than starting again** (signal, n = 16, loud; §12.9; `IN_FLIGHT`). Sixteen four-hour brains resumed for two hours: unchanged rig 9.1 to 8.7 s (flat); heavier upper weight 0.56 to 0.70 s where newborns reach 2.0 s; taps 6.3 to 6.4 s; rougher disturbance 2.7 to 3.1 s, rising in 13 of 16. The newborn arms for the taps and the disturbance are running | 2026-12-24 |
| E | **the questions before the microduck** (§13; readings are signals at n = 8 to 16). E2: no single learned part holds an old brain back; a renewed old brain given a minute of random commands on the new rig matches a newborn. E4: lives started at 2°, 5° and 10° tie on a common test (`NULL`). E10: from hanging the brain raises the links and catches nothing, with or without its memory (`NULL`); the true-model swing-up holds 16 of 20 within five plans. E3, E5 (the brain's side), E6 and E7 are open | 2026-12-24 |
| P9 | not started | |

Decisions taken at the start of the build (2026-12-10): the session branch was moved onto `picrawler-dev` (decision 1); the
velocity reading is the path state (decision 2, §4.1). Rig choices made in P0 that the plan had left unsaid: the drive clips a
command to its envelope and does not skip steps (skipped steps are a P6 perturbation); the hard stop is inelastic and its
impulse reaches the pole; pivot friction defaults to viscous 0.05 /s with dry friction off.

### 11.1 P1 results (2026-12-10; n = 20 seeds × 120 s, 50 Hz)

`pendulum_cart_bench --p1 --seeds 20 --seconds 120 --ekf_q 0.15`. Every run starts from the power-on hang and a one-second
random jostle drawn from the seed; "placed" runs start with the pole set within ±0.08 rad of upright.

**Estimation floor** (extended Kalman filter with the true model, reading the encoder and its own command, under random
commands):

| Reading | Filter | Persistence | Constant rate from differencing |
|---|---|---|---|
| NIS | 0.906 ± 0.009 (gate 0.7–1.4) | | |
| rate error, RMS | 0.0034 rad/s | | 0.255 rad/s |
| angle 20 ms ahead (1 tick), RMS | 0.025° | 9.9° | 0.58° |
| angle 100 ms ahead (5 ticks) | 0.039° | 49° | 8.3° |
| angle 500 ms ahead (25 ticks) | 0.16° | 233° | 126° |

The floor is this low because the simulated rig has **no disturbance**: its only uncertainty is the encoder's quantisation.
A real rig has belt vibration and air. Whether the rig gets a small random torque is open decision 9; it changes what
"reads against the floor" means at P2.

**Control** (upright = within 10° and below 1.0 rad/s; a hold is one second of it):

| Controller | Upright share | Longest hold | Runs that held | First hold | Stop hits | Command RMS |
|---|---|---|---|---|---|---|
| cart at rest | 0.0 % | 0 s | 0/20 | never | 0 | 0.07 m/s² |
| random commands | 0.3 ± 0.3 % | 0.2 s | 0/20 | never | 0 | 4.2 |
| one-tick greedy, true model | 0.04 % | 0.1 s | 0/20 | never | 108 | 9.6 (40 % of ticks at the limit) |
| reference, true state | 98.3 ± 0.4 % | 117.0 ± 0.5 s | 20/20 | 2.0 s | 0 | 0.79 |
| reference, encoder only | 98.3 ± 0.4 % | 117.0 ± 0.5 s | 20/20 | 2.0 s | 0 | 0.80 |
| placed: cart at rest | 0.4 % | 0.5 s | 0/20 | never | 0 | 0 |
| placed: one-tick greedy | 2.0 ± 1.0 % | 2.4 ± 1.2 s | 18/20 | 0 s | 107 | 9.5 |
| placed: reference, either state | 100 % | 120 s | 20/20 | 0 s | 0 | 0.05–0.13 |

Raw share inside the band without the rate condition, random commands: 4.1 % against 0.3 % with it. That gap is the
spinning pole the rate condition exists to exclude.

What P1 settles:

- **The rig is solvable with this drive at 50 Hz.** The reference swings up in 2.0 s and never falls, using 0.8 m/s² RMS of a
  15 m/s² drive and 2 cm RMS of a ±40 cm rail. At 100 Hz it scores the same (98.25 %, first hold 2.1 s), so decision 6 is
  settled at 50 Hz.
- **The encoder alone is enough for a model-based controller.** Feeding the reference the filter's state costs nothing.
- **One-tick descent fails as predicted**, both ways: from hanging it never raises the pole and drives the cart into the
  stops; placed upright it holds 2.4 s and then loses the cart to the rail. The horizon is the missing piece, not the model:
  this floor was given the true model.
- **Decision 7 is settled:** ±10° and 1.0 rad/s. Inside a reference hold the worst rate is 0.04 rad/s and the worst angle
  0.6°, so the threshold has wide room for a learner's rougher hold while still excluding a pass-through.
- **The band a learner has to land in:** above 2 % upright share and 2.4 s of hold is beyond every floor; 98 % and a
  two-second swing-up is the ceiling.

### 11.2 The disturbance (2026-12-10)

`PendulumCartParams::disturbance`, in rad/s per √s: each physics step adds `disturbance · √h · n`, `n ~ N(0,1)`, to the
pole's rate, from a generator seeded per run (`seed_disturbance`). After one second the rate has wandered by `disturbance`
rad/s. At 0 the rig is bit-identical to before (P0 gates, P1 tables and the trace hashes unchanged). The same seed repeats
the same trace, in the bench and in Godot, and the two agree with it on. The reference estimator is told the level, as it is
told the rest of the true model; the floors and the reference predict with the disturbance left out.

n = 20 × 120 s, 50 Hz (`--p1 --disturbance D`):

| Disturbance | NIS | Filter rate error | Filter, 500 ms ahead | Reference (encoder): upright share | its longest hold | Command RMS |
|---|---|---|---|---|---|---|
| 0 | 0.91 | 0.003 rad/s | 0.16° | 98.3 % | 117 s | 0.80 m/s² |
| 0.1 | 1.00 | 0.020 | 1.4° | 98.2 % | 117 s | 0.89 |
| 0.3 | 1.03 | 0.042 | 3.9° | 98.2 % | 117 s | 1.25 |
| 1.0 | 1.17 | 0.100 | 12.8° | 97.7 % | 20 ± 8 s | 3.22 |

Differencing's rate error stays near 0.26 rad/s throughout, and the floors do not move. **0.3 is the working "on" level:** the
estimation problem is no longer quantisation alone (a tenfold larger floor), and the reference still holds every run. At 1.0
the reference keeps the pole inside the band 98 % of the time but the rate condition breaks its holds about every 6 s, so at
that level the hold metric is measuring the disturbance and not the controller.

### 11.3 P2 truth reading: what pins down the unsensed rate (2026-12-10)

`pendulum_cart_bench --p2_truth [--disturbance D]`. No learner and no EPM: a uniform grid over the encoder's angle stands in
for nodes, as a ruler for one question. For each kind of state, the state's mean true rate is learned on 10 seeds and read
on the other 10 (20 × 120 s, 50 Hz, random commands from hanging; disturbance 0.3). The error is what a reader of that
state alone makes about the pole's rate. "Upright" rows are ticks within 10° and below 1 rad/s.

| Reader | States | Rate error, all ticks | Rate error, upright |
|---|---|---|---|
| reference estimator (floor) | | 0.042 rad/s | 0.043 |
| differencing two readings | | 0.257 | 0.128 |
| node alone, any width | 18–720 | 8.8 | 0.66–1.08 |
| **path** (node, came-from, pace), 20° nodes | 240 | 2.02 | 1.76 |
| path, 5° nodes | 1 319 | 1.52 | 0.90 |
| path, 1° nodes | 15 919 | 3.42 | 0.62 |
| **history** (node, last change binned), 20° nodes | 492 | 0.53 | 0.53 |
| history, 5° nodes | 6 651 | 2.15 | 0.18 |
| **linear** (node selects `rate ≈ a + b·change + c·command`), 20° nodes | 18 | **0.065** | **0.070** |
| linear, 5° nodes | 72 | 0.060 | 0.061 |

With twenty times the data (80 seeds × 600 s) the discrete readers improve and keep their order: path 0.76 rad/s at its
best (1–2° nodes, 7 000–22 000 states), history 0.34 (10° nodes, 2 000 states). On the quiet rig the picture is the same
(linear 0.054–0.060; path 1.4–1.9 at its best widths). Under the reference's hold the pole moves less than one encoder
count a tick, the path crosses no node, and it reads no better than the node alone (0.120 against 0.123 rad/s); the
linear read gives 0.052 against a floor of 0.042.

**What it says.**

- *The path works as predicted for the swing-up:* 8.8 → 2.0 rad/s is 95 % of the rate's variance, from the node and the
  direction of travel, at 20° nodes. That is the sign the energy-pumping law needs.
- *It is too coarse for balance.* 0.6–0.9 rad/s of rate error near upright is, through the pole's unstable mode
  (`θ + θ̇/w`, `w` = 5.7 /s), the same as not knowing the angle to 6–9°. The balance band is ±10°.
- *Why:* the path reports the rate only at a crossing, and the brain's own command changes the rate by up to 1 rad/s a tick
  in between. Finer nodes report sooner and need states faster than data fills them (16 000 states at 1°).
- *Discretising the rate is the bottleneck, whichever discrete state is used.* Raw differencing of two readings beats
  every discrete reader near upright. A node that only names the regime and carries the rate as a **continuous number**
  (three coefficients on the last change and the command) is within 1.5× of the true-model floor with 18 nodes.

**Verdict.** Path state as the carrier of rate for balance: **refuted in this context** (truth reading on a uniform angle
grid; the state's mean rate as the read; no use of the command inside the state; random commands; up to 13 h of rig time).
§3.2 checks: the path states formed and were used (state counts above); the control (node alone) reads nothing, as it
should; the read is a **slice** of the full proposal of §4.1, which conditions transitions on the command, so this is not
a verdict on a command-conditioned path filter's *prediction*, only on the path as a *read of rate*. **Re-use context:**
the path as the direction and regime signal for the swing-up (working here); the path for patterns longer than a window
(the operator's audio use); a path whose nodes are a few encoder counts wide, which is period timing of the encoder and a
different design.

**Proposal for the P2 filter build** (operator's call; this replaces "path primary" in decision 2):

1. The EPM's nodes over the pole's angle name the regime. Coarse is enough: tens of nodes.
2. Each node carries a small linear model over the last two readings and the command, learned by the
   DescendingPredictor's RLS and graded by its own error. This is decision 2's option (b) and is the same object as P3's
   action-conditioned model, so P2 and P3 merge: one per-node model predicts the next reading and, in doing so, holds the
   rate.
3. The BeliefFilter runs over the nodes as built. The came-from node is kept as a cheap second arm for the regime
   (direction of travel), where the truth reading says it earns its place.
4. The three-arm comparison stays, with the arms now: node + linear model (primary), path state, history state.

### 11.4 P2 results: the readers on a real EPM (2026-12-10; n = 20 × 600 s, graded on the last 120 s)

`pendulum_cart_p2 [--disturbance D] [--min_insertion_error E]` (`cpp_core/bench/pendulum_cart_p2.cpp`). The rig is moved by
random commands. A real EPM (identity encoder, `(sin θ, cos θ)` of the encoder reading, defaults) earns its nodes; five
readers learn online, from the encoder and the command only, to predict the next reading. A reader is a key that picks a
head each tick and the head's form; the heads sit outside the EPM, keyed by its winner, as the BeliefFilter's do. Multi-tick
predictions roll the reader forward through the vocabulary (nearest prototype) under the commands in fact held, as the
true-model filter is given them. Seeds: jostle 500+s, commands 700+s, disturbance 1100+s, s = 0..19.

**Vocabulary** (disturbance 0.3): 31.7 ± 3.2 nodes, 30.8 baked, the winner changing 28 times a second. The second EPM, over
the angle and the last change, grows 124 nodes and bakes 42.

**Prediction of the angle, RMS degrees** (disturbance 0.3):

| Reader | Heads | 1 tick | 5 ticks | 25 ticks | NIS | 1 tick, first minute |
|---|---|---|---|---|---|---|
| true-model filter (floor) | | 0.080 | 0.40 | 3.9 | | |
| **node + linear** (primary) | 53 | **0.152 ± 0.044** | **1.03 ± 0.65** | **10.4 ± 5.6** | 0.93 | 0.48 |
| node, came-from + linear | 292 | 0.195 | 1.40 | 16.2 | 0.81 | 0.81 |
| history state, constant head | 2 461 | 1.80 | 12.0 | 118 | 1.02 | 4.30 |
| path state, constant head | 2 957 | 2.34 | 12.6 | 122 | 1.03 | 2.20 |
| node, constant head (control) | 235 | 9.82 | 48.6 | 229 | 1.00 | 9.04 |
| constant rate from two readings | | 0.58 | 8.3 | 127 | | |
| persistence | | 9.80 | 48.8 | 231 | | |

**Inferred rate, RMS rad/s** (the reader's `(this change + predicted next change) / 2 ticks` against the truth):

| Reader | All ticks | Upright |
|---|---|---|
| true-model filter (floor) | 0.042 | 0.032 |
| **node + linear** | **0.086 ± 0.016** | 0.083 |
| node, came-from + linear | 0.102 | 0.081 |
| history state | 0.79 | 0.60 |
| path state | 1.02 | 0.47 |
| differencing two readings | 0.258 | 0.165 |

Quiet rig (disturbance 0): node + linear 0.134° / 0.85° / 9.5° and 0.077 rad/s; floor 0.025° / 0.039° / 0.15° and 0.003 rad/s.
Vocabulary width (disturbance 0.3): 17 nodes (`min_insertion_error` 0.08) give 0.147° / 0.91° / 10.3°; 57 nodes (0.005) give
0.162° / 1.36° / 13.7°. The primary reader is flat across a threefold change in node count.

**Gates** (§7, P2 and P3 merged):

- *The vocabulary bakes:* yes, 31 of 32 nodes. That it stops growing was not measured separately.
- *The inferred rate beats differencing:* yes, threefold (0.086 against 0.258), and it is twice the true-model floor.
- *Prediction beats persistence at 1, 5 and 25 ticks and is read against the floor:* yes for node + linear, at 1.9×, 2.5×
  and 2.6× the floor on the disturbed rig. Loud: it is 4× better than constant-rate extrapolation at one tick and 12× at 25,
  and most of it is learned inside the first minute.
- *Prediction given the command beats the same model blind to it* (P3's gate): not run as its own arm. The control (node,
  constant head) is given the command bin and reads nothing; the linear head's command coefficient was not ablated.
- *NIS in 0.7–1.4:* the primary reader's own, 0.93, passes. **The BeliefFilter's fails: 0.49** (its heads alone 0.48),
  and its MAP node agrees with the EPM's winner 84 % of the time. Its Gaussian heads over a node's arc of the circle state
  more spread than the readings have. Nothing consumes it yet; it is recorded as failing here and not tuned.

**Verdicts.**

- *Node + linear head:* **WORKING** as an instrument, in this context (random commands, the encoder channel, 20 seeds).
  Not yet a finding: no perturbation stage, and nothing acts on it.
- *Path state and history state as the carrier of the next reading:* **REFUTED in this context** (real EPM nodes,
  command-binned constant heads, 10 minutes of learning). Both are worse than extrapolating the last change, at every
  horizon. This is the full arm of §4.1 as a predictor, command included, so it stands beside §11.3's reading. Re-use
  context as in §11.3.
- *Came-from as a second key for the linear head:* **REFUTED in this context.** Five times the heads and a worse
  prediction; the direction of travel is already in the head's own input (the last change).

**What was not good enough:** the half-second prediction, 10° off. Diagnosed and fixed in §11.5.

### 11.5 The long horizon (2026-12-10; same runs as §11.4, n = 20 × 600 s)

§11.4's primary reader was 10° off at half a second. Three diagnostics, then the fix. All rolls are now also scored at
50 ticks, the swing-up's horizon.

**Diagnosis.**

1. *Start or rule?* The same roll started from the true angle and change is barely better (9.35° → 9.10° at 25 ticks, quiet
   rig). The error was in the rule, not in the starting estimate.
2. *A few bad rolls or all of them?* Median 2.4°, 99th percentile 22°, maximum 223°. Heavy-tailed; worse starting near
   upright (9.6°) than near hanging (5.5°), and worse when the drive's limits altered a command (9.3° against 6.3°).
3. *What the rule was missing:* **the command held over the tick that just ended.** The last change of the reading is the
   pole's average rate over that tick; how far the rate at its end differs from that average depends on what the cart did
   during it. Without it, every tick on which the command changes is mispredicted by up to 0.7°. This is general: with a
   two-reading state, the previous action is part of the state.

**Readers added** (`pendulum_cart_p2`): each linear head may also read the reading's offset inside its node and that
offset times the command (so the rule bends across the node), the last command, and its own earlier prediction of the
change it has just measured (the innovation form: it learns how far to trust one quantised reading against its running
estimate). And one reader with **no nodes**: a single rule over `(sin θ, cos θ)`, the last change, both commands, and the
commands times `(sin θ, cos θ)`. The command input is now the acceleration the drive produced (`--commanded` restores the
one asked for; the difference is small, 6.18° against 6.41°).

**Result, RMS degrees** (disturbance 0.3 / quiet rig):

| Reader | 1 tick | 5 ticks | 25 ticks | 50 ticks (1 s) |
|---|---|---|---|---|
| true-model filter (floor) | 0.080 / 0.025 | 0.40 / 0.039 | 3.9 / 0.15 | 17.1 / 0.56 |
| **one rule + its own prior** | **0.099 / 0.085** | **0.43 / 0.22** | **4.0 / 1.19** | **17.4 ± 2.9 / 4.8 ± 2.4** |
| one rule, no nodes | 0.113 / 0.106 | 0.48 / 0.34 | 4.2 / 1.90 | 18.0 / 7.5 |
| node + linear (§11.4's primary) | 0.151 / 0.133 | 1.01 / 0.84 | 10.2 / 9.4 | 39.8 ± 16.7 / 36.8 |
| node + linear + offsets + last command | 0.154 / 0.143 | 0.99 / 0.85 | 9.6 / 8.6 | 32.5 ± 32.8 / 26.5 |

Rate, RMS rad/s: one rule + prior 0.058 / 0.049, against the floor's 0.042 / 0.003 and differencing's 0.258 / 0.256.
Started from the true angle and change, the one rule reaches 0.41° at 25 ticks and 1.6° at 50 on the quiet rig, so what is
left there is the starting estimate from quantised readings, which the prior halves.

**What it says.**

- **The long horizon is fixed on the disturbed rig**: the learned rule is within 2 % of the true-model filter at one second.
  On the quiet rig it is 4.8° against 0.56°, limited by the starting estimate and not by the rule.
- **On this channel the nodes do not earn a place in prediction.** In `(sin θ, cos θ)` the pole's dynamics are one smooth
  rule, bilinear in the reading and the command, and a single head learns it from all the data. Splitting the data across
  32 nodes gives each head a thirtieth of it and, with the richer inputs, ill-conditioned fits (the two commands are
  nearly equal most ticks): median roll error 0.9° but a maximum of 1 577°. Node corrections on top of the one rule were
  tried two ways: free, they hurt (6.1° at 25 ticks against 1.9°); held near zero, they stay at zero and change nothing.
  That second arm is a no-op by construction and is not evidence either way.
- This is the order CLAUDE.md §0 describes: a predictor first, and the EPM topologises what the predictor leaves. Here the
  predictor leaves nothing structured, so there is nothing to topologise. `(sin, cos)` is a named scaffold that happens
  to be the coordinate in which the physics is linear.

**Verdict.** Per-node linear heads as the predictor on the encoder channel: **REFUTED in this context** (identity-encoded
`(sin, cos)` input, random commands, free RLS per node, 10 minutes). The §11.4 "WORKING" verdict for node + linear stands
for one tick and is superseded for the horizon. **Re-use context:** an input in which the dynamics are not one linear rule
(the raw wrapped angle, the pole IMU of P7, the camera of P8), where a local rule per node is the only linear option; and
node corrections with a proper prior strength, which was not tuned here.

**The test that would show where nodes earn their place** (run in §11.6): feed the readers the raw wrapped angle instead of
`(sin, cos)`. One global linear rule cannot fit a sine; per-node rules can. If the per-node reader then matches what the
one rule does here, the EPM's role on this body is to find the coordinates the scaffold handed over.

**Carried into P4.** The predictor is "one rule + its own prior". Its stated variance is too wide (NIS 0.41–0.57, because
the running variance still holds the first minute's errors); a consumer that weighs by it needs a variance that forgets.

### 11.6 The raw-angle test (2026-12-11; n = 20 × 600 s unless stated)

§11.5 left one question: do the nodes earn a place when the input is not already the coordinate in which the physics is
linear? Three readers were added whose heads never see `(sin θ, cos θ)`. "RAW angle: one rule" reads the wrapped angle;
"RAW angle: node rules" reads, per node, the angle's distance from that node's own angle (and that distance times each
command); the third adds the head's own prior. The EPM and its nodes are unchanged, so the only thing varied is what the
heads read. Vocabulary width is varied with `--min_insertion_error` (0.08 / 0.02 / 0.005 → 17 / 31 / 57 nodes).

**Angle error at 25 ticks (half a second), RMS degrees, quiet rig / disturbance 0.3:**

| Reader | 17 nodes | 31 nodes | 57 nodes |
|---|---|---|---|
| true-model filter (floor) | 0.15 / 3.9 | | |
| one rule in `(sin, cos)` (§11.5) | 1.90 / 4.17 | (no nodes) | |
| **RAW angle: one rule** | **74.2 / 75.9** | (no nodes) | |
| **RAW angle: node rules** | **3.4 ± 5.0 / 6.0 ± 5.7** | 7.6 ± 10.7 / 9.8 ± 11.2 | 16.2 / 18.1 |
| RAW angle: node rules + prior | 2.8 / 5.9 | 7.8 / 9.7 | 16.2 / 18.5 |
| node rules in `(sin, cos)` offsets + last command | 3.3 / 6.4 | 8.6 / 9.6 | 16.6 / 20.1 |

At one tick, 17 nodes: raw one rule 0.41°, raw node rules 0.110°, one rule in `(sin, cos)` 0.106° (quiet rig). At one
second: 220° / 11.9° / 7.5°. Rate, RMS rad/s: 0.185 / 0.062 / 0.060.

**What it says.**

- **Without the scaffold, one rule cannot do it and the nodes can.** In the raw angle a single linear rule is 74° off at
  half a second, worse than a rule that ignores the angle altogether. Rules keyed by the EPM's nodes bring that to 3.4°,
  a twentyfold gain, and to parity with the scaffolded rule at one tick. This is the role §11.5 predicted: on this body the
  vocabulary is what makes a linear predictor possible when nobody hands over the right coordinates. Loud, and seen at
  every width.
- **It does not yet match the scaffolded rule, and the gap is a tail, not the typical roll.** With 17 nodes the median
  roll error is 0.86° and the 99th percentile 8.0°, but the worst roll is 547°. On the first 10 seeds, which have no such
  roll, node rules read 2.05° against the one rule's 1.90° (worst roll 16.5°).
- **More nodes make it worse**, in both coordinates and on both rigs. This is the opposite of what a piecewise fit of a
  curve would give, so the limit is not the approximation.

**What was checked about the tail, and what was not established.**

- *More data* (40 minutes against 10, 10 seeds): with 17 nodes 2.05° → 1.94°; with 31 nodes 3.90° → 5.00°, worst roll
  232° → 476°. More data does not cure it at 31 nodes, so it is not simply too few readings per head.
- *Ignoring heads with fewer than 300 readings* (they fall back to "the rate carries on"): much worse, 3.9° → 18.9°,
  median roll 0.9° → 2.5°. So a large share of rolls pass through heads that young, and a young fit is still better than
  no fit. There are 52 heads for 31 nodes: the EPM prunes and re-grows nodes, and each re-grown node starts a head from
  nothing.
- *Not established:* whether the blow-ups come from that churn, from the free least-squares fit of nearly collinear
  inputs (the two commands are equal most ticks) meeting a stop's impulse, or both. No head prior, forgetting or
  inheritance was tried.

**Verdicts.**

- *The EPM's nodes as the selector of a local rule, on a raw input:* **WORKING as an instrument, in this context** (the
  wrapped encoder angle, random commands, 17 nodes, 20 seeds). A signal, not a finding. It refines §11.5's refutation,
  which stands for the `(sin, cos)` input only.
- *The default vocabulary width for this use:* the 17-node setting beats the default 31. Not adopted as a setting; the
  cause is not understood (CLAUDE.md §5.5: do not tune a constant to a symptom).

**Open lever, one, for a later stage:** a head that is not born from nothing. A re-grown or new node's head would start
from its neighbour's (the GNG already has the edges), and learn from there. It addresses both suspects of the tail. It
belongs with growth (P9), where nodes are born on purpose.

**For P4.** The predictor of record stays "one rule + its own prior" in `(sin, cos)`: it is at the floor and has no tail.
The per-node raw reader runs beside it as a measured arm.

### 11.7 The tail explained: the EPM was pruning earned nodes (2026-12-11; operator's hypothesis)

The operator's reading of §11.6: the node count may be right, and the damage is nodes being pruned and re-grown without
their context. Measured (`pendulum_cart_p2` now counts births and prunes, and `--epm key=value` passes a parameter to the
EPMs). Disturbance 0.3, n = 20 × 600 s:

| EPM setting | Nodes | Ever born | Pruned | Pruned having won 50+ ticks | Raw node rules, 25 ticks | Worst roll | 50 ticks |
|---|---|---|---|---|---|---|---|
| default, 31 nodes | 31.7 | 53.1 | 27.2 | **8.7** | 9.75 ± 11.2° | 999° | 30.9 ± 28.6° |
| `health_death_spares_baked=true` | 36.6 | 49.2 | 17.9 | 0.7 | **4.55 ± 0.55°** | 99° | 19.2 ± 3.5° |
| `stale_prune_enabled=false` | 31.7 | 53.1 | 27.2 | 8.7 | 9.75° | 999° | (identical to default) |
| default, 17 nodes | 16.8 | 21.4 | 5.0 | 1.8 | 6.03 ± 5.7° | 534° | 23.7° |
| spares baked, 17 nodes | 18.1 | 20.9 | 3.2 | 0.1 | 4.58 ± 1.1° | 110° | 19.7° |

For scale: the true-model floor is 3.9° and 17.1°; the one scaffolded rule 4.17° and 18.0°.

- **Confirmed.** By default the health sweep removes about nine earned nodes per ten-minute run, most of them after the
  first minute, and each re-grown node starts its rule from nothing. Sparing baked nodes (an existing switch, default
  off, added 2026-09-01 for the same cascade on the picrawler and the duck) closes the gap to the scaffolded rule and
  removes the seed spread (± 11.2° → ± 0.55°).
- **"More nodes are worse" was this, not the fit.** With baked nodes spared, 17 and 31 nodes read the same.
- The stale prune is not the path here; the health sweep is.
- Still open: unbaked nodes are pruned and re-grown (17.9 per run), and their rules still start from nothing. The
  inheritance lever of §11.6 remains the candidate for that.

**Verdict.** Raw node rules with baked nodes spared: **WORKING as an instrument**, at the scaffolded rule's level, in this
context. §11.6's "not established" is resolved for the earned-node part.

**Why this matters beyond this bench.** A consumer keyed on `winner_id` loses its context whenever the node is pruned.
Any stage in which the brain holds one regime for minutes (balance) starves the nodes of every other regime (the swing),
which is the condition under which the health sweep kills them. The operator's proposal is that baking should be a
global influence, like a neuromodulator, and how is undecided. One form to measure: forgetting gated by the brain's
overall surprise, so that an absence under good prediction costs a node nothing and pruning needs evidence that the node
is wrong, not that it is unvisited. Recorded as a proposal; nothing built.

### 11.8 P4 results: balance from a placed start (2026-12-11; n = 20, 60 s of babble then 180 s acting)

`pendulum_cart_p4` (`cpp_core/bench/pendulum_cart_p4.cpp`, no dependencies). Per seed: the pole hangs and the brain moves
the cart at random for a minute, learning from the step count and the encoder only; a hand sets the pole near upright
(named scaffold); the brain then chooses its own commands for three minutes. Nothing resets the rig.

**The brain's parts.** The pole rule of §11.5 ("one rule + its own prior", `(sin, cos)` scaffold). A learned cart rule
(next change of the step count from the last change and the command). The error of §2: `1 − cos θ`, the squared rate
and `(x / travel)⁴`, each divided by its own running mean over the babble, then frozen. Selection: 400 candidate command
sequences, 25 ticks long in blocks of 2, rolled through the brain's own rules; the lowest summed error wins and its first
command is sent. The brain is given the tick length, the two sensors' resolutions, the rail's length (homing) and the
drive's largest command. It is not given the pole's length, gravity, friction or the drive's limits. No epistemic term.
No EPM is in this loop (§11.5: on this input one rule suffices).

**Result, disturbance 0.3:**

| Controller | Upright % | Within 10° % | Longest hold s | Tips per run | RMS cart m | Stop hits | RMS accel | Runs with no tip |
|---|---|---|---|---|---|---|---|---|
| **brain (learned rules, 25-tick horizon)** | **99.0 ± 1.1** | 99.7 | 32.4 ± 11.5 | 0.4 ± 0.9 | 0.047 | 0 | 2.12 | 15 / 20 |
| brain, one-tick horizon | 3.0 | 5.6 | 1.5 | 43.8 | 0.150 | 0 | 9.24 | 0 / 20 |
| reference (true model and state) | 100.0 | 100.0 | 180.0 | 0 | 0.028 | 0 | 0.86 | 20 / 20 |
| greedy one tick (true model) | 1.0 | 1.0 | 1.8 | 1.0 | 0.244 | 159 | 9.51 | 0 / 20 |
| cart at rest | 0.3 | 0.3 | 0.5 | 1.6 | 0 | 0 | 0 | 0 / 20 |

A tip is the pole passing 45° after being upright. The brain's holds are shorter than the run because the disturbance
pushes the rate past 1 rad/s for a tick or two (19.6 holds per run at 99.0 % upright), as it does to the reference at
disturbance 1.0. After a tip the brain brings the pole back up by itself: over 600 s it is upright 97.6 % of the time with
2.5 tips per run. That is stage P5's behaviour appearing unasked and is not yet measured from hanging.

**Arms, one change each** (brain's row only; upright %, tips per run, runs with no tip):

| Arm | Upright % | Tips | No tip |
|---|---|---|---|
| quiet rig | 99.8 ± 0.2 | 0 | 20 / 20 |
| disturbance 1.0 (reference: 99.7 %, 0 tips) | 65.2 ± 16.5 | 28.4 | 0 / 20 |
| babble 5 s / 10 s / 20 s | 89.7 / 91.2 / 96.7 | 2.4 / 2.9 / 0.8 | 12 / 11 / 14 |
| learning frozen at the placement | 98.7 | 0.4 | 13 / 20 |
| the same, re-measured 2026-12-14 with the frozen brain fed its own prediction (§11.11, harness note) | 99.1 | 0.2 | 17 / 20 |
| error terms not scaled by their spread | 1.5 | 1.0 | 0 / 20 |
| horizon 15 ticks | 5.4 | 22.0 | 0 / 20 |
| horizon 40 ticks | 86.2 (within 10°: 98.2) | 0 | 20 / 20 |
| cart term `(x / travel)²` | 97.4 | 0 | 20 / 20 |
| 96 candidates in blocks of 5 (first build) | 57.2 ± 28.3 | | 0 / 20 |
| 200 candidates, blocks of 2 | 92.1 | 4.2 | 4 / 20 |

**What it says.**

- **Loud, on every seed, within the first minute of experience.** Five seconds of babble already gives 90 %.
- **The horizon is the capability.** One tick fails with the learned rules and with the true model alike; 15 ticks
  fails; 25 holds. The pole's own time constant is 9 ticks.
- **The spread scaling is load-bearing.** Unscaled, the cart term is negligible beside the pole's and the cart is lost to
  the rail. This is CLAUDE.md §5.5 measured.
- **The search, not the model, sets the quality.** 96 coarse candidates gave 57 %; 400 fine ones 99 %. Freezing learning
  at the placement changes nothing.
- **Against the ceiling:** the reference moves the cart less (0.028 m against 0.047 m RMS), drives 2.5 times more gently,
  and survives disturbance 1.0, where the brain holds 65 %.

**Blind-metric check.** Upright share could be bought by pinning the cart to a stop or saturating the drive: stop hits
are 0, RMS cart position 0.047 m of ± 0.40 m, the drive at its limit 0.0 % of ticks.

**Verdict.** Balance by descent of the prior's error through learned rules: **WORKING**, a signal (n = 20 fixed seeds).
For a finding it needs the perturbation stage (P6) and the operator's observation in the scene.

**Watching it.** The brain and its run live in `cpp_core/include/ogma/body/PendulumCartBrain.hpp`; the bench and the
Godot scene step the same code. Launcher → "Pendulum cart" → mode "THE BRAIN", start "Placed", disturbance 0.3: it moves
the cart at random for the chosen seconds, the pole is placed, and it acts. In the scene key 6 hands the cart to the
brain at any time (it babbles first if it never has), 7 is its random motion, 1–5 the instruments; P, H and T place,
hang and tap. Headless: `OGMA_PCART_CONTROLLER=brain OGMA_PCART_PLACED=1 OGMA_PCART_BABBLE=60
OGMA_PCART_DISTURBANCE=0.3 OGMA_PCART_MAX_TICKS=12050`. Seed 0 gives trace hash `5cbba30da33ac3ab` in the scene and in
the bench; the instruments' hashes are unchanged (`b83ed4f54b98e4e5` for `reference_encoder`, seed 0, 6000 ticks). Seed 0
is one of the weaker seeds (94.7 % upright, it tips); seed 1 onward are more typical.

**Named scaffolds and gaps.** The placed start; `(sin, cos)`; the rail's length from homing; the search is random
shooting with fixed counts (400, blocks of 2, 25 ticks: three constants not adapted from anything); no epistemic term;
no EPM in the loop. The raw-angle node rules (§11.7) are the arm that would put the EPM in it.

### 11.9 The experiment in the inspector (2026-12-11)

The scene now carries the experiment's parts on a bus (`addons/ami_ogma/configs/pendulum_cart_p4.json`), ticked once per
rig tick, so `tools/run_inspector.sh` shows them live. Start the scene, then the inspector.

| Module | Type | What the inspector shows |
|---|---|---|
| `sense` | `PendulumCartSense` (new) | the raw counts and the `(sin, cos)` reading it publishes |
| `epm_pole` | `EPM` | the nodes growing around the circle of pole angles, the winner, TLE, nodes and baked over time |
| `bf_pole` | `BeliefFilter` | **new view:** the belief drawn over the vocabulary (each node at its head's mean, area = probability, the head's spread as a cross), the most probable node against the EPM's winner, the observation and the estimate; the belief as bars; NIS, entropy and the top probability over time |
| `brain` | `PendulumCartBrain` (new) | **new view:** the pole rule as a belief over its weights (mean and 2 sd, closing as it learns); the plan it chose (the angle its own rules predict, the commands, the cart); its one-tick error against the spread it has seen; the prior's three scaled error terms |

- **The brain shown is the brain that acts.** The `brain` module owns the object; the scene's run looks it up and steps
  it. With the graph attached the brain's trace hash is unchanged (`5cbba30da33ac3ab`, seed 0) and so are the
  instruments'. `OGMA_PCART_GRAPH=0` runs the scene without the graph.
- **The EPM and the belief filter watch; they are not in the control loop** (§11.5). The config turns
  `health_death_spares_baked` on for `epm_pole` (§11.7).
- **`BeliefFilter` gained `diag_detail`** (default false, byte-identical): with it the diagnostics carry the belief and
  the heads per node. The host writes a module's diagnostics to the body log, so it is for watching, not for batteries.
  The new view serves any BeliefFilter; without `diag_detail` it shows the scalars and says so.
- Not done: the readers of P2 (per-node rules) are still bench structs and are not in the graph.

### 11.10 P5 results: swing-up from hanging (2026-12-11; n = 20, 60 s of babble, then 180 s acting, disturbance 0.3)

Same bench (`pendulum_cart_p4 --start hanging`). After the babble a hand stills the pole where it hangs (named scaffold:
without it the pole is still swinging from the babble, and that start is the easier `--start swinging`). The brain then
chooses its own commands. Nothing resets the rig.

**Baseline: the P4 brain unchanged.** It swings the pole up and holds it on 17 of 20 seeds; 14 of them within 12 s. Three
seeds never leave hanging and three take over a minute.

**Diagnosis (read on the stuck seeds before changing anything).**

1. *The models are not the cause.* All 20 seeds learn the same pole rule to two digits.
2. *The three stuck seeds are the three with the quietest babble* (rate spread 37 to 46 (rad/s)²; the others 54 to 183).
   The prior's error asks for stillness everywhere. With a small rate spread that term is expensive, and at hanging no
   sequence within the horizon lowers the summed error: every pump costs more in rate than it gains in angle. The summed
   error sits at exactly 25 · 2 / spread and the brain sends almost nothing.
3. *A longer horizon alone does not free them*: the same three seeds sit at 40 and at 60 ticks.

**Lever 1: stillness asked only as far as the pole is up** (`rate_up_only`, default off, default trace unchanged). The
rate term becomes `rate² · (1 + cos θ) / 2`, with its spread taken the same way. The prior is one state, up and still;
ungated it also asked for stillness where the pole hangs, which is rule 4 of the rewrite rule (gate the bias by the state
it exploits) violated by the prior itself.

**Lever 2: the horizon.** With lever 1 the stuck seeds pump hard but two still never catch: the pole arrives near upright
and slow 11 times in three minutes with the cart moving too fast to stay on the rail's term. Half a second is less than
the time from the bottom to the top, so the arrival is not planned. 32 ticks (0.64 s) is enough.

| Brain, from hanging at rest | Never held | First hold s (holders) | Median | Upright % | Within 10° % | Tips | Runs with no tip |
|---|---|---|---|---|---|---|---|
| P4 setting (25 ticks, stillness everywhere) | 3 / 20 | 22.3 ± 38.0 | 8.1 | 73.8 ± 37.1 | 74.4 | 0.6 | 11 / 20 |
| lever 1 only (25 ticks) | 2 / 20 | 9.9 ± 21.9 | 4.1 | 84.1 ± 30.9 | 84.7 | 1.6 | 9 / 20 |
| lever 2 only (32 ticks) | 1 / 20 | 5.2 ± 4.0 | 3.9 | 88.3 ± 20.9 | 92.6 | 0 | 20 / 20 |
| **both (32 ticks, stillness where up)** | **0 / 20** | **3.3 ± 3.8** | **2.3** | **94.4 ± 1.8** | 98.1 | 0.1 | 19 / 20 |
| both, 28 ticks | 0 / 20 | 3.9 ± 5.6 | 2.5 | 96.6 ± 3.0 | 98.0 | 0 | 20 / 20 |
| both, 40 ticks | 0 / 20 | 5.1 ± 6.1 | 3.8 | 85.3 ± 3.1 | 95.7 | 0 | 20 / 20 |
| both, 32 ticks, 600 candidates | 0 / 20 | 3.1 ± 2.1 | 2.6 | 96.3 ± 1.3 | 98.4 | 0 | 20 / 20 |
| reference (true model, true state) | 0 / 20 | 2.3 ± 0.5 | | 98.7 ± 0.3 | 98.8 | 0.1 | 18 / 20 |
| brain, one-tick horizon (with lever 1) | 17 / 20 | | | 1.3 | 3.1 | 25.9 | |
| greedy one tick (true model) | 20 / 20 | | | 0 | 0 | | |

Upright share includes the seconds spent swinging up. One seed (17) is the slow one in every row: 19.2 s at the chosen
setting, 11.8 s with 600 candidates.

**Arms of the chosen setting** (both levers, 32 ticks):

| Arm | Result |
|---|---|
| quiet rig | first hold 2.6 ± 0.5 s on every seed (reference 3.2 s); upright 96.5 % |
| disturbance 1.0 | holds on every seed, first hold 13.9 ± 10.1 s; within 10° 93.1 %, 1.2 tips per run (the P4 brain placed: 65 % upright, 28 tips; reference 98.8 %) |
| placed start (the P4 test) | within 10° 99.9 %, 0 tips, 20 / 20 with no tip; upright 96.2 % (P4 setting: 99.0 %, 0.4 tips, 15 / 20) |
| cart term `(x / travel)²`, 25 ticks | 2 / 20 never held, first hold 14.4 s: the quartic term matters here, unlike at P4 |
| 50 ticks in blocks of 5 | every seed holds; 71.9 % upright, 2.5 tips: too coarse to balance |

**What it says.**

- **Swing-up was mostly already there.** The P4 brain was never told to swing up and does it on most seeds, because
  `1 − cos θ` falls as the pole rises. What stopped the rest was the prior asking for stillness in the wrong place.
- **The same setting balances with fewer tips** (0 against 0.4 placed; 1.2 against 28 at disturbance 1.0) but is busier
  while holding: RMS command 2.7 against 2.1 m/s², and the rate passes 1 rad/s more often, which is why upright share
  reads 96 % while within-10° reads 99.9 %. That is the cost of the longer horizon with the same 400 candidates.
- **The plan's gate is met**: the one-tick floors fail where the horizon succeeds.

**Not measured.** Catches per fall: at 0.1 tips per run there are two events in 20 runs, which is not a rate. It needs
the perturbation stage, where falls are made.

**Open.** The horizon, the candidate count and the block are still constants chosen by measurement (CLAUDE.md §5.5).
The gate's form, `(1 + cos θ) / 2`, is a choice; a learned version would be the rate's spread taken per region of the
angle, which is what an EPM over the reading provides.

**Verdict.** Swing-up from hanging at rest by descent of the prior's error: **WORKING**, a signal (n = 20 fixed seeds).
The P4 default is unchanged (trace hash `5cbba30da33ac3ab`).

**Watching it.** Launcher → "Pendulum cart" → mode "THE BRAIN, swing-up (stage P5)", start "Hanging". Headless:
`OGMA_PCART_CONTROLLER=brain_swingup OGMA_PCART_PLACED=0`. Scene and bench agree (seed 0: hash `f33d9cef736e4720`, first
hold 3.3 s).

### 11.11 P6 results: perturbation (2026-12-14; n = 20 seeds, about 390 events per row, disturbance 0.3)

Bench: `cpp_core/bench/pendulum_cart_p6.cpp`. Each run is the P5 run (60 s of babble, a hand stills the pole where it hangs,
the swing-up setting of §11.10). From 20 s after the brain takes the cart, an event is made every 8 s while the pole is up
(within 10° for the last second), up to 20 per run. Nothing tells the brain an event happened. Per event: whether the pole
left the 10° band, whether it fell (passed 45°), and the time until it was back within 10° to stay for a second.
"Surprise" is the largest one-tick prediction error of the brain's pole rule in the half second after the event, over its
mean level in the two seconds before.

**Base rate (a sham event, nothing done).** The pole leaves the band on its own after 2.1 % of events and never falls;
surprise reads 2.6. Every row below is read against that.

**The perturbations, as built on the rig.**

| Perturbation | What happens on the rig | What the brain's readings show |
|---|---|---|
| tap | the pole's rate jumps | the next encoder change is not the one predicted |
| skipped steps | the cart falls behind by a length of belt over one tick, as a dip in its speed that the pole feels | the step count stays ahead of the cart by that length from then on |
| silent encoder | no reading arrives for a stretch; the counter itself keeps counting, so the first reading back is right | the last reading repeated, unless the brain is told |
| lost counts | the same, and the motion during the gap is never counted | every later reading is wrong by that motion |
| weight | a second weight on a point-mass pole changes where the combined weight sits, so the effective length changes | the pole rule's predictions are off until it re-learns |

**Taps.** Size is the jump in the pole's rate.

| Tap (rad/s) | Brain: left the band | Brain: fell | Brain: back in, median (90th pct) | Reference: fell | Reference: back in, median (90th pct) | Surprise |
|---|---|---|---|---|---|---|
| 0.5 | 11 % | 0 % | 0 s (0.2) | 0 % | 0 s | 7 |
| 1 | 50 % | 0.5 % | 0.2 s (0.4) | 0 % | 0 s | 15 |
| 2 | 99 % | 67 % | 1.1 s (1.3) | 0 % | 0.3 s (0.4) | 29 |
| 3 | 100 % | 100 % | 1.1 s (1.2) | 35 % | 0.6 s (2.2) | 41 |
| 4 | 100 % | 100 % | 1.0 s (1.1) | 100 % | 1.6 s (2.9) | 54 |
| 8 | 100 % | 100 % | 0.9 s (1.0) | 100 % | 1.2 s (2.6) | 103 |

- **Catches per fall.** Over the five tap sizes from 2 rad/s up the pole fell about 1 790 times and the brain brought it back
  every time, in about one second, without touching a rail end. This is the number §11.10 could not give.
- **The reference holds through larger taps** (no falls at 2 rad/s, where the brain falls on two in three). Once the pole
  does fall, the brain is the faster and tidier of the two: the reference takes 1.2 to 1.6 s and runs the cart into a rail
  end 8 to 37 times a run, because its swing-up does not look at the rail.
- **Why the brain falls at 2 rad/s is open.** Four times the candidates (1 600) moves it from 67 % to 58 %, so the search
  budget is not the main cause.
- **Surprise scales with the tap** (7 to 103 against 2.6), as it must: the error is the jump times the tick.

**Skipped steps.** Up to 2 cm lost at once: no falls (12 % leave the band, back at once). 5 cm: every event is a fall, for
the reference as well, caught in 1.0 s. The step count ends each run 3 to 150 mm wrong and nothing corrects it. With
random signs that did not reach a rail end here; one-sided skips would. The channel that carries the truth is the limit
switches, which the brain does not yet use to re-home (open).

**A silent encoder: the lever of this stage.** Three arms. *Not told*: the brain is handed the last reading again, as a bus
that repeats a stale value does. *Told*: it knows the reading is missing, keeps the last one, and does not learn the pole
rule from a tick it did not see. *Coasts*: told, and it carries the angle forward on its own rule's prediction, which is
the filter's predict step with no correction (option `missing`, 0 / 1 / 2, default 0).

| Silent for | Not told: fell | whole-run upright | Told: fell | whole-run upright | Coasts: fell | whole-run upright |
|---|---|---|---|---|---|---|
| 0.06 s | 0.8 % | 93.6 % | 0.8 % | 93.5 % | 0 % | 94.6 % |
| 0.1 s | 7 % | 90.8 % | 10 % | 90.3 % | 0 % | 94.3 % |
| 0.2 s | 51 % | 83.9 % | 65 % | 82.5 % | 0 % | 94.3 % |
| 0.4 s | 89 % | 66.3 % | 96 % | 78.5 % | 12.5 % | 91.0 % |
| 1.0 s | 100 % | 14.3 % | 100 % | 73.7 % | 96 % | 80.4 % |

- **Two separate effects, and the middle arm separates them.** Learning from a reading that did not arrive is what wrecks a
  run: at 1.0 s the untold brain is upright 14 % of the whole run and 13 events never recover, while the told brain, which
  falls just as often, comes back in 1.9 s and is upright 74 %. Riding through the gap is the prediction's doing: at 0.2 s
  the told brain falls on 65 % of events and the coasting brain on none.
- **The coast's reach is about 0.2 s without a fall and 0.4 s with one fall in eight.** At a full second it falls like the
  others and recovers (1.7 s).
- **Off, or on with no reading missing, nothing changes**: the three arms give identical tables under taps, and the scene's
  trace hash is the swing-up one.

**Lost counts (harder than the plan asked; open).** If the counter itself was off, the brain's upright moves by whatever
the pole did during the gap, and stays moved: after 20 gaps of 0.06 s the reading is 6 to 7° wrong, of 0.1 s 10 to 18°.
Whole-run upright falls to 83 % and 50 % (not told), 85 % and 76 % (coasting), and collapses beyond. Coasting helps only
by making the gaps quieter. The prior's reference is the encoder's zero, and nothing re-anchors it. The channel exists:
gravity. Upright is where the brain's own rule says a still pole on a still cart stays still, and that can be read from
the rule's weights. Not built.

**A weight added: the re-inference test.** The pole's effective length changes once, 20 s after the brain takes the cart.
The control is the same brain with learning switched off after the babble.

| New length (from 0.30 m) | Within 10°, first 10 s after: learning / off | Within 10°, last 30 s of 120: learning / off | Prediction error (counts): before, first 10 s, late, learning | the same, learning off |
|---|---|---|---|---|
| 0.15 | 99.8 % / 94.9 % | 94.4 % / 94.9 % | 0.54, 1.37, 0.68 | 0.54, 2.47, 2.57 |
| 0.20 | 100 % / 95.0 % | 98.5 % / 95.0 % | 0.54, 0.81, 0.57 | 0.54, 0.99, 0.97 |
| 0.40 | 92.0 % / 66.1 % | **99.9 % / 40.0 %** | 0.54, 0.71, 0.53 | 0.54, 1.13, 1.49 |
| 0.50 | 31.8 % / 17.8 % | 45.0 % / 9.4 % | 0.54, 1.53, 0.68 | 0.54, 2.60, 2.75 |
| 0.60 | 13.1 % / 14.4 % | 12.5 % / 7.8 % | 0.54, 1.99, 0.86 | 0.54, 3.13, 3.39 |

- **At 0.40 m the plan's gate is met in full**: the prediction error rises, the rule re-learns (the error returns to its
  old level), and the hold returns, while the brain that cannot re-learn decays to 40 %. A shorter pole is held by either
  brain; only the learner's error comes back down.
- **At 0.50 m and beyond two limits show, and they are different limits.**
  1. *The look-ahead is tuned to the pole.* A brain that babbles on a 0.50 m pole from the start, with nothing changed
     mid-run, is within 10° only 43 % of the time at 32 ticks and 93 % at 40. The 32 ticks of §11.10 are about 3.7 of the
     0.30 m pole's own time constants (√(L/g) = 0.175 s); the same multiple for 0.50 m is 41 ticks. The brain could read
     that time constant from its own rule. Not built.
  2. *Re-learning is slow.* With 40 ticks and 400 s after the change, every seed comes back and the last 30 s read 99.5 %,
     but the median time back is 100 s. The rule weighs each new reading against everything it has seen, so 20 s of a new
     pole count for little against 80 s of the old one. Opening the rule to new readings when its own error stays high
     is the lever. Not built.
- **The reference is not told the new length either**, and holds to 0.50 m on the true state; at 0.60 m it fails too.

**Harness notes.**
- *The "learning off" control was not a faithful copy before today.* A tick without learning fed the measured change into
  the rule's "own earlier prediction" input, which no learning run ever did. The rule now predicts on every tick. This
  moves the frozen row of §11.8 (re-measured there) and nothing else: the default P4 hash `5cbba30da33ac3ab` and the
  swing-up hash `f33d9cef736e4720` are unchanged, in the bench and in the scene.
- *The first battery made events only during strict holds* and so skipped 40 % of them, because the swing-up setting
  breaks the 1 rad/s condition often while holding (§11.10). Events and recovery are now read on the 10° band.

**Verdict.** Perturbation, with re-inference shown against a brain that cannot re-learn: **WORKING** for taps, skipped
steps, a silent encoder up to 0.4 s with the coast, and a weight that keeps the pole within the look-ahead's reach.
**PARTIAL** for larger weights (re-learning works and is slow; the look-ahead does not follow the pole). **Open** for lost
counts. A signal at 20 fixed seeds; the event counts (about 390 per row, 1 790 falls) are enough for the rates quoted.
The operator watched it on 2026-12-14: the keys and the display work; the observation that followed is §11.12.

**Watching it.** Launcher → "Pendulum cart" → mode "THE BRAIN, perturbations (stage P6)", start "Hanging". Keys: `[T]` tap
3 rad/s, `[W]` pole length 0.40 / 0.20 / 0.30 m, `[K]` the motor skips 2 cm, `[E]` the encoder silent for 0.4 s. The HUD
shows the pole's length, how far the step count is from the cart, and how many ticks the brain carried on its own
prediction. Headless: `OGMA_PCART_CONTROLLER=brain_p6`.

### 11.12 Re-learning after a change (2026-12-14; n = 20 seeds, disturbance 0.3; operator's observation)

**The observation.** In the scene the operator changed the pole's length with `[W]`, saw the pole stay up, tapped it with
`[T]`, and saw the brain unable to get it back up. §11.11's length table had graded only "stays balanced through the
change".

**Reproduced.** New bench option `--length1 L`: the length changes once, half way through the settle time, before the
events. One 3 rad/s tap 10 s after the change, then 120 s:

| pole | recovery median | p90 | never back |
|---|---|---|---|
| 0.30 m, unchanged | 1.04 s | 1.20 s | 0 of 19 |
| changed to 0.40 m | 8.6 s | 16.9 s | 0 of 16 |
| changed to 0.20 m | 28 s | 64 s | 1 of 18 |
| 0.40 m, learning off | | | only 2 of 20 runs were balanced to be tapped; 1 of those never back |
| 0.20 m, learning off | | | 18 of 19 never back |

**Why.** While the pole is balanced the rule sees only motion within a few degrees of upright and re-learns there. Its
picture of the rest of the swing is the old pole's, and the first fall is the first data on it. The rule weighs every tick
it has seen equally, so after a minute a new tick barely moves it. A longer look-ahead does not help (40 ticks: 9.6 s and
25 s).

**The lever.** `PendulumCartBrainOptions::relearn` (0 = off, byte-identical: both seed-0 hashes unchanged in bench and
scene). The rule keeps a recent mean (25 ticks) of its squared error over its long-run mean (500 ticks), each tick counted
for at most 9 so one knock is not read as a new pole. While that ratio z is above 1 the rule forgets: its uncertainty is
divided by keep = 1 / (1 + relearn (z - 1)), never below 0.9 a tick, and never above the uncertainty it was born with.
The signal is the rule's own error against its own history; the gain and the floor are constants.

Gain, on the one-tap test (recovery median, s):

| relearn | after 0.40 m | after 0.20 m | unchanged pole |
|---|---|---|---|
| 0 | 8.6 | 28 | 1.04 |
| 0.02 | 2.4 | 2.4 | 1.08 |
| 0.1 | 2.0 | 1.0 | 1.12 |
| 0.5 | 2.0 | 1.6 | 1.34 |

0.02 is the setting measured below: the smallest that gives the effect, and the one with no cost on the unchanged pole.

**The full set at 0.02, against 0.**

| test | off | on |
|---|---|---|
| swing-up (§11.10): upright % / first hold s / longest hold s | 94.4 / 3.3 / 9.4 | 95.2 / 2.9 / 11.7 |
| taps on the unchanged pole, 3 rad/s: recovery median / mean | 1.08 / 1.19 | 1.08 / 1.38 |
| taps, 2 rad/s: fell % | 66.9 | 70.0 |
| 20 taps after 0.40 m: recovery median / mean / p90; events not ready | 1.42 / 3.15 / 6.74; 52 | 1.22 / 1.52 / 2.40; 8 |
| 20 taps after 0.20 m: the same | 1.34 / 5.15 / 7.36; 147 | 0.94 / 1.22 / 2.22; 113 |
| silent encoder, coast, 0.4 s: fell % | 12.5 | 14.1 |
| length to 0.15 m, within 10 deg: first 10 s / last 30 s | 99.8 / 94.4 | 90.5 / 86.7 |
| length to 0.20 m | 100 / 98.5 | 99.0 / 96.4 |
| length to 0.40 m | 92.0 / 99.9 | 98.8 / 95.7 |
| length to 0.50 m | 31.8 / 45.0 | 80.9 / 53.2 |
| length to 0.60 m | 13.1 / 12.5 | 47.1 / 29.9 |
| prediction error after a length change, counts, first 10 s (before: 0.52-0.54) | 0.71 to 1.99 | 0.58 to 0.81 |

**Reading.** Getting back up on a changed pole goes from many seconds to about the unchanged pole's time, and the
unchanged pole is not moved. Two things it does not do. On the shortest pole balance late in the run is worse (94.4 to
86.7 %; 0.40 m: 99.9 to 95.7 %): not diagnosed. On 0.50 and 0.60 m the rule's error returns to its level before the change
within 10 s and balance still does not hold late, so what is missing there is not the rule: it is the look-ahead that
does not follow the pole (§11.11).

**Verdict.** WORKING for recovery from a fall on a changed pole, 0.20 and 0.40 m, 3 rad/s tap. Signal: 20 fixed seeds.
PARTIAL as a general setting, for the cost on the 0.15 m pole. Off by default. Re-use context for the cost: read which
weights move while the short pole is balanced and the rule forgets.

**Watched** (operator, 2026-12-14, `OGMA_PCART_RELEARN=0.02`, the stage P6 mode): the length changed by hand during the
random motion and again under the brain, then taps; the pole came back "in a reasonable amount of time". That run's brain
had seen three lengths before it acted, which the bench has not measured.

**The demo mode** (2026-12-14). Launcher mode "THE BRAIN, demo" (`OGMA_PCART_CONTROLLER=brain_demo`): the stage P6 brain
with re-learning at 0.02, and no hand on the rig when the random motion ends: the brain takes the cart with the pole
wherever it is. The start option is not used. `[L]` switches re-learning off and on in any mode (the gain is now live);
the HUD's "re-learning" line shows the rule's squared error against its usual level and when it is forgetting. Headless,
seeds 0, 1, 2, 3, 42: first hold 3.2, 1.8, 3.1, 1.1, 1.0 s after the hand-over, 99.4 to 99.6 % within 10 degrees over
180 s, no stop hits. The two default hashes are unchanged. `[L]` has not been pressed in a window.

### 11.13 The look-ahead: what the brain can measure about it (2026-12-14; n = 20 seeds; an instrument, no behaviour changed)

The operator's requirement: the look-ahead is to be learned, not set by hand. Before building, two quantities the brain can
measure about itself were logged against the look-ahead each pole in fact needs.

**The answer key.** Brain born on each pole, swing-up from hanging, upright % over the run by look-ahead (ticks):

| pole | 16 | 20 | 24 | 28 | 32 | 36 | 40 | 44 | 48 | 52 | 56 | 64 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.20 m | 7.9 | 91.6 | 94.7 | 88.9 | 80.0 | | 57.8 | | 38.5 | | | 17.2 |
| 0.30 m | | | 61.0 | 95.1 | 93.2 | 88.9 | 83.7 | | 68.8 | | | 29.6 |
| 0.40 m | | | 4.1 | | 91.4 | 91.2 | 85.2 | | 83.4 | | | 46.2 |
| 0.50 m | | | 5.7 | | 39.7 | | 86.7 | 86.6 | 84.9 | | | 62.9 |
| 0.60 m | | | 1.8 | | 9.6 | | 48.5 | 59.0 | 61.0 | 60.0 | 58.3 | 51.2 |

Each pole has a best look-ahead. Too short fails at a sharp edge; too long decays slowly (0.20 m: 95 % at 24, 17 % at 64).
The 0.60 m pole is flat near 60 % from 44 to 56 ticks: there the look-ahead is not what limits it (§11.11 had said it
was; that holds for 0.50 m only).

**Two self-measured quantities** (`pendulum_cart_reach`; option `reach`, off by default, hashes unchanged):

- *The rule's own time constant*: ticks for a small lean to grow e-fold with the cart at rest, rolled through the learned
  weights.
- *The rule's reach*: each tick the rule is rolled forward from where the pole was K ticks ago, along what the cart then
  did, and compared with the angle then read. Rms error by K, reference driving with a 3 rad/s tap every 8 s; windows
  that began away from upright.

| pole | best look-ahead | e-fold, ticks | 2.1 x e-fold | error at K = 16 / 32 / 48, deg | K where error passes 10 deg | passes 17 deg |
|---|---|---|---|---|---|---|
| 0.20 m | 20-28 | 11.9 | 25 | 3.3 / 30 / 165 | 24 | 27 |
| 0.30 m | 28-32 | 14.4 | 30 | 2.7 / 17 / 84 | 28 | 32 |
| 0.40 m | 32-36 | 16.6 | 35 | 2.2 / 11 / 46 | 32 | 36 |
| 0.50 m | 40-44 | 21.9 | 46 | 2.3 / 8.1 / 29 | 35 | 41 |
| 0.60 m | 44-56, flat | 26.2 | 55 | 2.2 / 7.1 / 22 | 37 | 44 |

**Reading.** Both quantities move with the pole and either lands inside the best range on 0.20 to 0.50 m. Neither is free of
a constant: the time constant needs a multiplier (2.1 here) and the reach needs an error level (17 degrees here), each
fitted on these five poles. The data do not separate them. The brain at its working setting plans through an uncorrected
error of about 17 degrees at the end of its look-ahead; re-planning every tick is what makes that usable.

**Verdict.** No lever yet. IN_FLIGHT: which constant, and where it comes from, is open. 0.60 m needs its own diagnosis.

### 11.14 The look-ahead from the rule's reach (2026-12-14; n = 20 seeds; operator's choice of §11.13's two)

**The lever.** `PendulumCartBrainOptions::reach_level` (degrees; 0 = off, both seed-0 hashes unchanged). The reach probe of
§11.13 runs on every tick over 64 ticks and keeps a running mean square of the rule's rolled-forward error at each distance
(last 1000 windows, 20 s). The look-ahead is the first distance at which that error reaches the level. It starts at
`horizon` until the probe has 100 windows, which the random motion supplies. Comparison arm, built to grade the choice:
`efold_mult`, the look-ahead as a multiple of the rule's own time constant. Bench: `--reach-level`, `--efold`.

**Born on each pole**, swing-up from hanging, upright % (look-ahead the lever settled at, ticks):

| pole | fixed 32 | best fixed (§11.13) | reach 8 deg | 12 | 17 | 24 | time constant x 1.8 | x 2.1 |
|---|---|---|---|---|---|---|---|---|
| 0.20 m | 80.0 | 94.7 | 95.1 | 90.7 | 86.2 (28) | 80.7 | 92.9 (20) | 95.0 (24) |
| 0.30 m | 93.2 | 95.1 | 96.4 | 94.6 | 91.5 (32) | 89.0 | 70.5 (24) | 93.9 (29) |
| 0.40 m | 91.4 | 91.4 | 60.7 | 87.9 | 93.0 | 87.0 | 52.1 (28) | 83.3 (34) |
| 0.50 m | 39.7 | 86.7 | 35.9 | 71.1 | 83.7 (38) | 85.1 | 44.8 (32) | 81.6 (38) |
| 0.60 m | 9.6 | 61.0 | 15.3 | 34.4 | 49.2 | 55.3 | 24.9 (37) | 48.2 (43) |

**The length changed mid-run** (§11.11's battery, re-learning 0.02), within 10 degrees in the last 30 s, %:

| new length | fixed 32 | reach 17 deg | time constant x 2.1 |
|---|---|---|---|
| 0.15 m | 86.7 | 96.4 | 98.9 |
| 0.20 m | 96.4 | 98.8 | 99.5 |
| 0.40 m | 95.7 | 97.1 | 92.9 |
| 0.50 m | 53.2 | 88.5 | 78.9 |
| 0.60 m | 29.9 | 69.7 | 62.2 |

The look-ahead followed the pole: 26, 28, 35, 37, 40 ticks at the end of the run for 0.15 to 0.60 m. The cost §11.12 found
on the short pole (87 %) is gone with it.

**One tap after a length change** (§11.12's test), recovery median / p90, s:

| new length | fixed 32 | reach 17 deg | time constant x 2.1 |
|---|---|---|---|
| 0.20 m | 2.4 / 5.6 | 4.3 / 9.0 | 4.2 / 16.6 |
| 0.40 m | 2.4 / 5.0 | 2.8 / 7.2 | 4.5 / 13.0 |
| 0.50 m | 3.8 / 5.6 | 3.6 / 24.8 | 2.7 / 33.9 |

**Reading.** At one level, 17 degrees, the reach lever holds every pole from 0.15 to 0.50 m where the fixed look-ahead holds
0.20 to 0.40 m, and it doubles 0.60 m. It does not reach the best fixed look-ahead on every pole: the level each pole would
like differs (short poles 8, long poles 24), so the level is a real constant, with a broad middle (12 to 24 holds 0.20 to
0.40 m above 80 %). The time constant arm is as good at 2.1 and collapses at 1.8, so its constant is the touchier of the
two. Cost of the reach lever: getting back up after a change is slower than with the fixed look-ahead on the 0.20 m pole,
and its slowest cases are slower on 0.50 m.

**Verdict.** WORKING for balance across poles and through a length change, at 17 degrees. Signal: 20 fixed seeds. PARTIAL:
the level is a fitted constant, recovery after a change is slower in places, and 0.60 m is not held. Off by default. Open:
a level taken from the brain's own quantities; why 0.60 m stops near 60 to 70 %.

### 11.15 The look-ahead and its error band in the inspector, and what the hand-over showed (2026-12-14; 5 seeds, a signal)

**Built.** The scene's brain runs the reach probe as an instrument in every brain mode (it reads; both default traces are
unchanged with it running). The brain's panel in the inspector draws three things from it:

- on the plan, a band round the predicted angle: the rms error of the rule's own forecasts that far ahead over recent
  windows. It is measured, from forecasts the rule made and what the encoder then read; it is not a spread propagated
  through the rule.
- a new plot, the error against the distance ahead out to 64 ticks, with the level at which the look-ahead ends (red) and
  the look-ahead in use (white).
- the look-ahead in the readout, and whether it is fixed or set from the reach.

The scene has `OGMA_PCART_REACH` (degrees, default 0) and `[F]`, which switches between the fixed look-ahead and the reach
at 17 degrees on a live brain; the HUD carries a look-ahead line. `PendulumCartBrain::set_reach_level` is the live setter.

**Found: the reach lever is slower at the hand-over from a hanging pole.** Demo mode (no hand on the rig), headless, seeds
0, 1, 2, 3, 42, 60 s after the hand-over:

| Random phase | Look-ahead | Seconds to the first hold, by seed | Within 10 degrees |
|---|---|---|---|
| 12 s | fixed 32 | 1.1, 0.7, 1.3, 0.4, 0.7 | 98.3 to 99.7 % |
| 12 s | reach 17 | 5.2, 5.2, 5.3, never, 5.1 | 94.7 to 98.2 %, and 0.6 % on the seed that never rose |
| 60 s | fixed 32 | 3.2, 1.8, 3.1, 1.1, 1.0 | 98.5 to 99.0 % |
| 60 s | reach 17 | 2.3, 4.0, 3.0, 5.6, 1.0 | 95.0 to 99.0 % |

At the hand-over after 12 s the look-ahead read 54 ticks. The error curve is then made of windows from the random phase,
where the pole hangs and swings, and those the rule forecasts well a long way ahead; §11.13 showed that a look-ahead that
is too long costs as much as one that is too short. This reading is a hypothesis: it is not tested (the test is the
error curve kept separately for windows that start near upright, which the probe already takes).

**Consequence.** The demo mode keeps the fixed look-ahead; the reach is on `[F]`. §11.14's verdict stands for balance
across poles and gains a context: REGRESSION at the hand-over from hanging with a short random phase (signal, 5 seeds).
Re-use context: a reach curve that is taken where the pole is, or that starts when the brain takes the cart.

### 11.16 The reach look-ahead under repeated knocks (2026-12-14; n = 20 seeds; operator's observation)

**Observed (operator, in the scene).** With the look-ahead from the reach, it drops to about 22 ticks and does not come
back once the pole has fallen; re-learning helps a little.

**Reproduced.** Demo setting, 60 s of random motion, then 240 s with a 3 rad/s tap every 10 s, alternating sides. Mean
look-ahead and share within 10 degrees over the last 120 s; "lost" is the number of runs under 50 %.

| Pole | Re-learning | Look-ahead | Taps | Look-ahead, ticks | Within 10 degrees | Lost |
|---|---|---|---|---|---|---|
| 0.30 m | off | fixed 32 | none | 32 | 99.9 % | 0 |
| 0.30 m | off | fixed 32 | every 10 s | 32 | 87.3 % | 1 |
| 0.30 m | off | reach 17 | none | 31.4 | 99.9 % | 0 |
| 0.30 m | off | reach 17 | every 10 s | 23.7 | 33.7 % | 16 |
| 0.30 m | off | reach 17 | every 30 s | 26.4 | 90.4 % | 0 |
| 0.30 m | 0.02 | reach 17 | every 10 s | 23.7 | 35.8 % | 16 |
| 0.30 m | off | reach 17, windows holding a tap left out | every 10 s | 31.6 | 87.6 % | 1 |
| 0.40 m from 60 s | 0.02 | fixed 32 | every 10 s | 32 | 85.5 % | 0 |
| 0.40 m from 60 s | 0.02 | reach 17 | every 10 s | 23.4 | 24.8 % | 17 |
| 0.40 m from 60 s | 0.02 | reach 17, windows holding a tap left out | every 10 s | 28.9 | 78.0 % | 2 |

**Cause.** The reach is a mean of squared forecast errors. A knock is not in the rule's world, so every window that holds
one carries an error of tens of degrees, and a few such windows set the mean: one tap every 10 s moves the error at 22
ticks from 6 to about 23 degrees among windows that start upright. The look-ahead then falls to 23 ticks, which §11.13
measured as too short for this pole (24 ticks: 61 % upright), the pole falls, and a falling or turning pole makes large
forecast errors of its own, which keep the look-ahead short. The state holds itself. Leaving out the windows that hold a
tap (the brain is told of the tap; a diagnostic, since the brain may not be told) brings the 0.30 m pole back to the
fixed look-ahead's figures, which confirms the trigger. On the 0.40 m pole the same control still ends 3 ticks short of
the fixed look-ahead and 7 points under it, so the second half of the loop (failure shortens the look-ahead) acts
without the taps too.

**Why §11.14 did not show it.** Its batteries had one tap or none after the change; this needs knocks closer together
than the curve's memory (1000 windows, 20 s).

**Verdict.** §11.14's lever: REGRESSION under knocks every 10 s (signal, n = 20), WORKING without them. Two defects in the
measure, not in the idea of a look-ahead that ends where the rule stops seeing: a mean of squares is set by rare events
from outside, and the error is in degrees, so it grows with how hard the pole is moving, which is largest exactly when a
longer look-ahead is needed. Re-use context: a reach taken from the typical window (a median or a quantile, which 13 % of
windows cannot move), and an error scaled by the motion in the window.

### 11.17 Stage P7: a second EPM over the first level's own outputs, as an instrument (2026-12-14; n = 20 seeds; operator's design)

**The question.** §11.16 left the reach with two defects. The operator's proposal: a second EPM whose observation is what
the first level already publishes about its own knowing, so that the brain has a vocabulary of situations, each with its
own forecast-error curve and its own confidence. Built as an instrument first: the brain's commands are those of stage P6.

**Built** (`configs/pendulum_cart_p7.json`, scene mode `brain_p7`, launcher entry "THE BRAIN, stage P7"):

| Module | Type | What it does |
|---|---|---|
| `meta` | `PendulumCartMeta` (new) | one vector a tick: the pole EPM's latent (sin, cos), the brain's rate, the pole rule's one-tick error over its usual size, the pole EPM's TLE over its expected TLE, the belief filter's surprise and entropy. Each scalar is centred and scaled by its own running spread and held within 4 spreads |
| `epm_meta` | `EPM`, identity encoder, 7 inputs | earns its nodes over that vector. The first live EPM stacked on another's outputs (register O5) |
| `reach_by_node` | `PendulumCartReachByNode` (new) | files each finished forecast window under the `epm_meta` node it began in; keeps the curve from every window and from the windows with no spike of the pole rule's surprise; reports the look-ahead each would give |

`brain_p7` runs the stage P6 brain unchanged: seed 0's trace is the stage P6 trace (`f33d9cef736e4720`) with the P7 graph
attached, and both default traces are unchanged. The inspector has a panel for `meta` and one for `reach_by_node`.
`OGMA_PCART_TAP_EVERY` taps the pole on a timer in any mode. Bench: `pendulum_cart_p7` (one process per seed).

**Measured.** 60 s of random motion, 240 s acting on the fixed 32-tick look-ahead, 3 rad/s taps every 10 s.

*Which signal marks a tap* (share of taps marked at one false alarm in a hundred; the bench knows the tap times, the
brain does not):

| Signal | 0.30 m | 0.40 m from 60 s, re-learning | 0.50 m from 60 s, re-learning |
|---|---|---|---|
| the pole rule's one-tick surprise | 100 % | 100 % | 100 % |
| `epm_meta`'s TLE | 55 % | 61 % | 65 % |
| the pole EPM's TLE | 29 % | 30 % | 23 % |
| the belief filter's surprise | 22 % | 20 % | 19 % |

`epm_meta` calls a tick novel within 3 ticks of every tap, and within 3 ticks of 22 % of places with no tap.

*The look-ahead a set of windows gives at 17 degrees* (ticks; "spike-free" leaves out windows in which the rule's
surprise reached its clip, 13 % of windows; "no tap" uses the bench's truth):

| Windows | 0.30 m, no taps | 0.30 m | 0.40 m | 0.50 m |
|---|---|---|---|---|
| pooled, all | 31.5 | 22.1 | 21.9 | 23.2 |
| pooled, no tap (truth) | 31.5 | 31.8 | 27.8 | 30.6 |
| pooled, spike-free | 31.5 | 31.8 | 27.7 | 30.6 |
| the node with most windows, all | 31.6 | 21.9 | 22.8 | 23.3 |
| the node with most windows, spike-free | 31.6 | 31.6 | 31.1 | 32.9 |
| by node, spike-free: least / median / most | 30 / 31 / 33 | 30 / 32 / 42 | 18 / 31 / 36 | 19 / 34 / 46 |

*Is a node's error its own?* Correlation, across nodes, of a node's error at 32 ticks between alternate 10 s blocks:
`epm_meta` -0.03 (no taps), 0.22, -0.02, 0.37; the pole EPM's nodes -0.12, -0.35, -0.69, -0.19.

*Where a tap lands.* About 4 to 6 distinct `epm_meta` nodes a run take all 23 taps; each has 140 to 215 visits, 91 to
98 % are alive at the end and 70 to 85 % baked. They are the "rule was surprised" nodes, shared with ordinary ticks.

The 0.50 m column was repeated with the scalar weight at 0.25, 0.5 and 1.0 and `min_insertion_error` at 0.15, 0.3 and 0.6
(63 to 166 nodes): the same figures to within a tick.

**Reading.**

1. *The knock defect is answered by one signal, with no vocabulary.* The pole rule's own one-tick surprise marks every
   tap, and leaving out the windows that hold such a spike gives the look-ahead that the bench's truth gives (31.8
   against 22.1). This is the legitimate form of §11.16's diagnostic: the brain is not told, it notices. The pole EPM's
   TLE does not carry it, as predicted (a tap changes the rate, and to an EPM over the angle the next tick is a step to a
   neighbour).
2. *The second EPM earns a vocabulary, and on these runs it adds little to the look-ahead.* Its nodes bake, the nodes a
   tap lands on survive, and nodes away from upright give look-aheads from 18 to 46 ticks. But the pole spends its time
   on upright nodes that all give 30 to 33, a node's error is weakly its own (0.2 to 0.4 with taps, none without), and
   the per-node figure differs from the pooled one only on the 0.40 m pole (31.1 against 27.7).
3. *No set of windows gives the longer look-ahead a longer pole needs* (§11.13: about 36 ticks at 0.40 m, 44 at 0.50 m).
   Confound: these curves span the whole acting phase, the first 60 s of it on the 0.30 m pole.

**Verdict.** The instrument: WORKING (it runs beside the P6 brain without moving its trace; its panels are live). The
second EPM as the source of the look-ahead: PARTIAL, a signal at n = 20: a vocabulary that bakes and separates the
regimes away from upright, not yet shown to carry what the look-ahead needs. Not refuted: no lever was built on it, and
the case it is for (a look-ahead chosen per situation on the brain's own error, stage 3 of the proposal) is not what was
measured. Re-use context: a selection per node on the brain's own error; a scenario that spends time away from upright
(the hand-over, the long poles).

**Next lever, proposed:** the reach of §11.14 from spike-free windows only, pooled. One change, and it is the one this
instrument measured as sufficient for the collapse of §11.16.

### 11.18 The stage P7 look-ahead: the reach from spike-free windows, taken afresh at the hand-over (2026-12-14; n = 20 seeds)

Two levers on §11.14's reach, each off by default (both default traces unchanged), graded one at a time.

**Lever 1, `reach_spike`** (measured at 4). The pole rule's one-tick surprise is `log(1 + |error| / usual error)`. A tick
is a spike when that exceeds its own running mean by 4 of its own running spreads. A forecast window that holds a spike
is left out of the reach's error curve. The brain is told nothing: it is its own rule's surprise (§11.17).

**Lever 2, `reach_fresh`.** The reach's curve starts again when the brain takes the cart; until 100 new windows the
look-ahead is the fixed one. It tests §11.15's hypothesis, that the slow hand-over came from a curve built while the
pole hung.

**Lever 1.** Demo setting, re-learning 0.02, 60 s of random motion, 240 s acting; the pole's length changes 60 s in.
Share within 10 degrees over the last 120 s; in brackets the runs of 20 that ended under 50 %; then the mean look-ahead.

| Pole | Taps | Fixed 32 | Reach 17 (§11.14) | Reach 17, spike-free |
|---|---|---|---|---|
| 0.30 m | every 10 s | 87.1 % (1) | 35.8 % (16), 23.7 ticks | 87.0 % (1), 31.7 ticks |
| 0.40 m | every 10 s | 85.5 % (0) | 24.8 % (17), 23.4 | 77.4 % (2), 29.1 |
| 0.50 m | every 10 s | 64.6 % (3) | 18.3 % (20), 26.4 | 73.3 % (1), 34.7 |
| 0.20 m | every 10 s | 83.6 % (2) | 67.8 % (4), 22.7 | 84.9 % (2), 29.2 |
| 0.30 m | none | 99.8 % (0) | 99.8 % (0), 32.7 | 99.8 % (0), 32.8 |
| 0.40 m | none | 95.8 % (0) | 98.3 % (0), 35.4 | 98.3 % (0), 35.4 |
| 0.50 m | none | 57.6 % (4) | 91.9 % (0), 37.5 | 91.0 % (0), 37.5 |
| 0.20 m | none | 96.8 % (0) | 98.9 % (0), 28.4 | 98.8 % (0), 28.4 |

About 11.5 % of windows are left out with taps and 2 % without.

**Lever 2.** Seconds from the hand-over to the first hold, 0.30 m, taps every 10 s (median, worst of 20):

| Random phase | Fixed 32 | Reach 17, spike-free | and taken afresh |
|---|---|---|---|
| 60 s | 1.3, 3.4 | 4.3, 17.0 | 1.3, 4.0 |
| 12 s | 1.4 (6 runs never held their place: under 50 %) | 5.2 (7) | 1.4 (6) |

With both levers the last 120 s read: 0.30 m 87.8 % (0 lost), 0.40 m 79.0 % (1), 0.50 m 72.8 % (1), 0.20 m 87.4 % (1)
under taps, and 98.3 %, 90.4 %, 98.9 % with none on the three changed poles: lever 2 moves nothing but the hand-over.

**In the scene** (`brain_p7`, seeds 0, 1, 2, 3, 42, taps every 10 s, 180 s): stage P6 88.4 to 89.5 % within 10 degrees;
stage P6 with §11.14's reach 21 to 83 %; stage P7 88.4 to 89.4 %. With its three settings off, `brain_p7`'s trace is
stage P6's.

**Reading.** Lever 1 removes §11.16's collapse: under knocks the reach now holds what the fixed look-ahead holds on the
0.30 and 0.20 m poles and more on 0.50 m, and with no knocks it is §11.14's lever unchanged. It does not reach the fixed
look-ahead on 0.40 m under knocks (77 against 86 %): the look-ahead there is 29 ticks where the pole wants about 36, so
§11.16's second defect (failure shortens the look-ahead) still acts. Lever 2 confirms §11.15's hypothesis: the slow
hand-over was the curve from the random phase.

**Verdict.** `reach_spike`: WORKING under knocks every 10 s (signal, n = 20 fixed seeds); PARTIAL on 0.40 m under knocks.
`reach_fresh`: WORKING for the hand-over (signal). Constants that remain fitted: the 17 degree level, and the 4 spreads
(one value tried). Open: the second defect; the level; a 12 s random phase is too short for any of the three under taps
with re-learning on (6 or 7 runs of 20 lost).

### 11.19 Stage P8: no random phase (2026-12-15; n = 20 seeds, a life of 240 s from power-on; operator's proposal)

**The proposal.** Borrowing from homeokinesis: the action generator should be the source of the random motion, which
fades as knowledge accumulates, so that the 60 s of random motion set by hand is no longer a separate phase.

**The lever built first: `explore`.** Each tick the brain draws one set of weights for each of its two rules from that
rule's own posterior (its weights, its covariance times its usual error) and scores its candidates by the drawn rules. A
brain that knows nothing draws wild rules and moves at random; as the covariance shrinks the choice closes on the best.
The usual error is floored at the sensor's resolution, and one tick counts for at most 9 times it, so a knock is not
read as not knowing. Off by default; the two default trace hashes are unchanged.

**What it showed.** The random motion lasts under a second. The rig's one-second jostle at power-on is enough for the
rules' covariance to collapse, and the measured distance of the choice from the best is 0.01 over the first 15 s and
0.000 after. The brain then never raised the pole, in 20 lives of 20, and the reason was not the rules.

**The cause: the error's scales.** The error's three terms (angle, rate, cart place) are each divided by a scale, which
stages P4 to P7 take as the term's mean during the random phase and then freeze. Without that phase:

| scales | first hold, median | held in the last 120 s |
|---|---|---|
| handed over (1.2, 15, 0.05: a random phase's values) | 3.2 s | 99.8 %, 0 of 20 lost |
| none (each 1) | never | 20 of 20 lost |
| each term's running mean over the life so far | never | 20 of 20 lost |

With the scales handed over and `explore` at 0, the brain holds the pole 3 s after power-on. So the random phase was
never needed for the rules: one second of jostle and learning while acting are enough. The running mean fails in the
way a still room does: taken from a nearly still cart the rate's and the cart's scales collapse (0.01 and 0.0001), any
movement then costs too much, and the brain stays still, which keeps the scales where they are.

**The scales from the brain's own rule (`scale_self` 0).** Each scale is the term's mean were the state anywhere at
random: any angle (1), anywhere on the rail (1/5 for the fourth power), and the rate of a pole carrying the energy that
reaches upright, which is 3 w² for the up-gated term, w being the pole's own time constant. The brain reads w from its
pole rule once a second (the time a small lean takes to grow). No number in it is fitted, and it follows a changed
pole. The handed-over arm is insensitive to the values: rate scales of 15, 49 and 150 all hold; 5 does not.

**Results, fixed look-ahead of 32, `explore` 0 unless said.** First hold counted from power-on; share of the last 120 s
within 10 degrees, runs lost in brackets; mean squared command over the last 60 s.

| pole | knocks | random phase 60 s | no random phase | with `explore` 1 |
|---|---|---|---|---|
| 0.30 m | none | 63.2 s; 99.8 % (0); 7.2 | 2.9 s; 99.8 % (0); 9.4 | 3.3 s; 99.8 % (0); 9.9 |
| 0.20 m | none | 62.6 s; 96.9 % (0); 12.8 | 2.7 s; 96.8 % (0); 15.9 | 2.5 s; 96.8 % (0); 16.9 |
| 0.40 m | none | 65.1 s; 99.0 % (0); 7.2 | 3.2 s; 100.0 % (0); 8.3 | 4.0 s; 100.0 % (0); 8.6 |
| 0.50 m | none | 67.2 s; 41.3 % (11); 27.4 | 4.5 s; 89.9 % (0); 15.1 | 6.2 s; 90.8 % (0); 14.3 |
| 0.30 m | every 10 s, re-learning 0.02 | 63.2 s; 86.5 % (1); 13.7 | 2.7 s; 90.0 % (0); 17.6 | 3.2 s; 90.0 % (0); 17.9 |
| 0.40 m | every 10 s, re-learning 0.02 | 65.1 s; 80.0 % (1); 17.7 | 3.2 s; 88.1 % (0); 17.3 | 3.7 s; 88.3 % (0); 18.3 |
| 0.50 m | every 10 s, re-learning 0.02 | 67.3 s; 33.7 % (14); 32.8 | 4.4 s; 75.0 % (0); 24.5 | 6.2 s; 76.9 % (0); 25.0 |

A pole lengthened from 0.30 to 0.45 m at 150 s of a 360 s life, re-learning 0.02: 83.9 % of the last 120 s with the
random phase, 96.8 % without (none lost in either). With the stage P7 look-ahead on (reach 17, spike 4) under knocks:
0.30 m 87.8 % against 89.9 %; 0.50 m 75.4 % (1 lost) against 86.4 % (0). The cart reached an end of the rail in no arm.
In the scene (seed 0, 12050 ticks): `brain_p6` trace unchanged; `brain_p8` first holds at 3.5 s, 99.0 % within 10
degrees.

**Reading.** Two things are confounded in the "no random phase" column: where the scales come from, and their values
(rate about 3 times and cart about 4 times the random phase's). The gain on 0.50 m may be the values and not the source;
the handed-over arm at other values was run only on 0.30 m. The cost is effort on the short poles: 9.4 against 7.2 at
0.30 m with no knocks. The rate scale sets that cost (handed over at 15, 49, 150: 6.1, 7.7, 11.5 with the same hold),
which makes it the first parameter a tester of settings could descend effort with.

**Verdicts** (signal, n = 20 fixed seeds).
- No random phase with `scale_self` 0: WORKING. Re-use context for the random phase: none found on this rig; it stays
  the default so stages P4 to P7 reproduce.
- `explore`: NULL at 0.3 to 3 on every row, with a first hold 0.4 to 1.7 s later on 0.30 m and longer, and more effort
  in the first 15 s. Not a verdict on exploration: this rule is linear in features that hold everywhere and is learned
  in a second, so there is nothing left to explore. Retry where the model cannot be learned from the jostle: a rule
  whose form differs by region, a rig with no jostle, or a setting searched over (the look-ahead, the scales).
- Scales as each term's running mean over the life: REGRESSION (the still state absorbs). Scales weighted by how random
  the choice was: the same, since the choice is random for under a second.

**Not done.** The (d) test from power-on under an encoder dropout or skipped steps; varied rig seeds; 0.60 m; the
handed-over control on poles other than 0.30 m; whether the jostle itself is needed (it is the session's, not the
brain's). Bench: `cpp_core/bench/pendulum_cart_p8.cpp` (`--scale given|none|life`, `--given-values a,b,c`).

### 11.20 The meta loop: design, and the truth reading of its first handle (2026-12-17; n = 20 seeds; operator's direction)

**The aim.** A second loop that watches the first level's own state and moves the first level's settings, so that the
brain spends less and is up for more of the time after a knock. Stage P7 built its observation (`meta`, `epm_meta`) as
an instrument. This section fixes the design agreed with the operator and measures whether the first handle is worth a
loop at all.

**Design (agreed 2026-12-17; not built).**

| Part | Choice | Why |
|---|---|---|
| The error | Two predictions the slow level holds about its first level: the pole is up, and little is spent. They are ordered, not summed: effort is descended only among settings whose predicted hold is no worse than the best, within the prediction's own uncertainty | A sum needs a weight between the two. Effort alone is also met by a brain that does not hold the pole |
| The sensor | The brain's own squared command joins the `meta` vector. The time from a spike of the pole rule's surprise back to a hold needs no new channel (§11.17) | The slow level cannot see effort today: the command is not in its observation |
| The clock | An episode: a stretch at one setting, its length a multiple of the pole's own time constant, read from the pole rule as `scale_self` reads it | A setting's outcome is one observation per stretch, not one per tick |
| The model | A learned rule from the setting to the episode's outcomes (effort, share of time up, time down after a spike), quadratic in the log of the setting, by the recursive least squares the brain's two rules use | A continuous handle wants a continuous rule (§11.4, §11.5); a quadratic has a minimum to find |
| The hypothesis | Each episode one rule is drawn from the model's posterior and the brain runs at the drawn rule's best setting | §11.19's `explore`, in the re-use context its verdict named (a setting searched over). Wide when nothing is known, closing with evidence, no schedule |
| The situations | One model for all situations first; one model per `epm_meta` node as the measured arm | §11.17: the nodes add little near upright |
| The handles | The rate scale first, as a live multiplier on the brain's own value (1 = today's trace). The look-ahead second, graded on time down after a knock in place of the fitted 17 degree level | §11.19 named the rate scale; §11.16's second defect is a look-ahead graded on the wrong error |

*Where it lives.* The model is a new bus module on the generator side of the filter: the `Generator`'s contract (it
reads an EPM's partition and owns none, and is graded by its own error against baselines) with the action as an input,
which is the action-conditioned model the generator note lists as not built (G3/G4). It is written for any EPM, target
and action topic, not for this rig; the one-model arm is the same module with the node ignored. The draw and the write
to the handle are a second, small module, so the model runs as an instrument before any lever is on.

*Stages.* M1 the truth reading (below). M0 the instrument: effort in `meta`, the episode reader, the live handle;
default traces unchanged. M2 the lever on the rate scale, one model, against the brain's own scale, the best fixed
setting of M1, and a control that ascends effort. M3 the perturbation: the pole lengthened or the knocks changed in
mid-life. M4 the look-ahead as the second handle, and the per-node arm.

**M1, the truth reading.** A life of 240 s from power-on with no random phase (§11.19's run), fixed look-ahead of 32,
disturbance 0.3. The rate scale is handed over at a fixed value; the angle's and the cart's scales stay at the brain's
own (1 and 0.2). "Own" is §11.19's `scale_self` 0, whose rate scale is 157, 101, 75 and 61 on the four poles. Each cell:
share of the last 120 s within 10 degrees, then the mean squared command over the last 60 s; in brackets the runs of 20
under 50 %.

*No knocks.*

| Rate scale | 0.20 m | 0.30 m | 0.40 m | 0.50 m |
|---|---|---|---|---|
| 5 | 0.0 %; 38.4 (20) | 0.0 %; 44.8 (20) | 15.2 %; 41.0 (17) | 0.0 %; 51.5 (20) |
| 10 | 91.7 %; 9.9 | 99.4 %; 5.8 | 100.0 %; 5.2 | 67.4 %; 19.7 (5) |
| 20 | 93.8 %; 10.2 | 99.7 %; 6.3 | 100.0 %; 5.5 | 91.9 %; 10.8 |
| 40 | 95.8 %; 11.1 | 99.7 %; 7.2 | 100.0 %; 6.8 | 92.2 %; 11.8 |
| 80 | 96.1 %; 13.7 | 99.8 %; 8.5 | 99.9 %; 8.8 | 88.5 %; 16.8 |
| 160 | 96.3 %; 17.0 | 99.8 %; 11.5 | 100.0 %; 10.8 | 79.8 %; 27.2 |
| 320 | 96.3 %; 19.2 | 99.8 %; 15.2 | 99.9 %; 13.7 | 75.9 %; 34.2 |
| 640 | 96.2 %; 21.3 | 99.8 %; 16.7 | 100.0 %; 16.3 | 68.8 %; 46.1 (1) |
| own | 96.8 %; 15.9 | 99.8 %; 9.4 | 100.0 %; 8.3 | 89.9 %; 15.1 |

*A 3 rad/s tap every 10 s from 70 s, re-learning 0.02.*

| Rate scale | 0.20 m | 0.30 m | 0.40 m | 0.50 m |
|---|---|---|---|---|
| 5 | 0.0 %; 38.4 (20) | 0.8 %; 45.5 (20) | 3.5 %; 47.6 (20) | 0.5 %; 52.5 (20) |
| 10 | 80.9 %; 16.4 | 87.4 %; 14.2 | 82.3 %; 17.7 | 27.5 %; 39.7 (19) |
| 20 | 89.1 %; 14.5 | 89.2 %; 12.1 | 88.5 %; 12.1 | 75.5 %; 18.6 |
| 40 | 91.3 %; 15.3 | 89.9 %; 13.7 | 88.6 %; 14.3 | 82.6 %; 18.2 |
| 80 | 92.2 %; 17.9 | 90.0 %; 15.5 | 87.9 %; 18.2 | 74.9 %; 28.1 |
| 160 | 91.9 %; 21.2 | 89.7 %; 19.6 | 87.0 %; 21.8 | 59.8 %; 45.3 (1) |
| 320 | 91.5 %; 23.4 | 89.2 %; 22.2 | 85.5 %; 27.0 | 51.1 %; 60.7 (8) |
| 640 | 91.7 %; 25.2 | 89.3 %; 25.3 | 83.9 %; 31.6 | 42.4 %; 69.0 (18) |
| own (§11.19) | not run | 90.0 %; 17.6 | 88.1 %; 17.3 | 75.0 %; 24.5 |

The first hold from power-on is 2.3 to 5.1 s (median) in every cell from 20 upward. The rail-end counts were not read.

**Reading.**

1. *There is a lever.* Above a cliff, effort rises with the rate scale on every pole while the hold is flat or falls.
   At 20 to 40 the brain holds within a point or two of its own scale's figure for 20 to 45 % less effort on 0.20 to
   0.40 m (0.30 m, no knocks: 6.3 against 9.4), and on 0.50 m it holds more for less (no knocks 92 % against 90 %,
   effort 11 against 15; knocks 83 % against 75 %, 18 against 25).
2. *The two predictions mostly agree.* Where the hold has a best setting (0.50 m; every pole under knocks) it sits at or
   beside effort's best. They part only on the short pole with no knocks, where each octave down from 160 gives up half
   a point to two points of hold for 1 to 3 of effort; the ordered error decides that case.
3. *The best setting moves little.* 10 to 20 with no knocks, 20 to 40 with knocks, 40 on the longest pole. One fixed
   value near 30 takes most of the gain in all eight columns, on this grid of octaves. A model per situation has little
   to earn on this handle; the loop's use here is to find that value from the brain's own start, not to vary it.
4. *The cliff is one octave below the best.* At 5 the brain never holds and spends 40 to 50 (it thrashes; it does not go
   still). At 10 the longest pole is already failing (5 of 20 lost, 19 of 20 under knocks). A descent on effort alone
   walks toward it; the hold falls first, which is what the ordered error reads.
5. *The brain's own scale is 2 to 5 times above the best, and it moves the wrong way with the pole.* 3 w² falls from 157
   to 61 as the pole lengthens, while the best setting, if it moves at all, rises. §11.19's rule gives a scale that
   works; it does not give the cheapest.
6. *§11.19's confound.* The gain of the "no random phase" column on 0.50 m is in good part the values: a random phase's
   rate scale of 15 sits beside this pole's cliff. Not isolated: the cart's scale also differs between those columns
   (0.05 against 0.2), and it was not varied here.

**Verdict.** The rate scale as a handle for the meta loop: a lever exists (signal, n = 20 fixed seeds, one grid of
octaves; a truth reading, no loop built). M2's gate follows from it: from the brain's own scale, the loop reaches 20 to
40 on every pole, with and without knocks, and does not stay below the cliff.

**Not done.** The cart's scale and the look-ahead as second axes; a finer grid between 10 and 40; time down per knock
(the bench reports the share within 10 degrees, not the recovery time); varied rig seeds; the spread across seeds of
the effort figures. Reproduce: `cpp_core/bench/pendulum_cart_m1_sweep.sh <pendulum_cart_p8>` (each cell is
`pendulum_cart_p8 --babble none --explore 0 --length0 L --given-values 1,R,0.2`, with `--tap 10 --relearn 0.02` for the
knocks). Every cell of the run of 2026-12-17, with the first-hold times and the effort of both late stretches, is in
[`data/pendulum_cart_m1_rate_scale_sweep.tsv`](data/pendulum_cart_m1_rate_scale_sweep.tsv).

### 11.21 Stage M0: the meta loop's sensor and its first handle (2026-12-17; n = 20 seeds; instruments, no behaviour changed)

**Built.**

| Part | Where | What it does |
|---|---|---|
| The handle | `PendulumCartBrainOptions::rate_mult`, `set_rate_scale` (live) | multiplies the scale of the error's rate term, whatever its source. 1 leaves every trace as it was. The scene reads `OGMA_PCART_RATE_SCALE`; `[` and `]` halve and double it |
| The sensor | `PendulumCartEpisode` (new module) | while the brain has the cart, cuts its life into episodes: stretches at one setting, 20 times the ticks a small lean takes to grow e-fold by the pole rule's own weights (4.5 s on 0.20 m, 5.5 s on 0.30 m, 7.0 s on 0.50 m). One token an episode on `episode.pcart`: the setting, the mean look-ahead, the mean squared command, the share of ticks within 10 degrees, the spikes, the mean time down of the knocks that ended in it. An episode in which the setting moves is dropped |
| A knock | in the same module | a spike of the pole rule's surprise (`meta`'s fourth number at its clip) while the pole had been within 10 degrees for a full second. Its time down runs to the start of the next full second within 10 degrees; 0 if the pole never left |
| The graph | `configs/pendulum_cart_m0.json` | the stage P7 graph and `episode`. The scene's `brain_p8` mode loads it |
| The bench | `cpp_core/bench/pendulum_cart_m0.cpp` | a stage P8 life with the module beside it, graded against the rig's truth |

The module reads only what the brain has: its own command, its own angle, its own rule's surprise. It publishes; nothing
subscribes.

*A change from §11.20's table.* The squared command does not join the `meta` vector. It is an outcome of an episode, not
a feature of a situation, and adding it would have changed `epm_meta`'s input and so the stage P7 vocabulary. It goes in
when the per-node arm is built (M4), behind its own switch.

**Measured.** A life of 240 s from power-on, disturbance 0.3, re-learning 0.02, a 3 rad/s tap every 10 s from 70 s.

| | 0.20 m | 0.30 m | 0.50 m | 0.30 m, no taps | 0.30 m, multiplier 0.3 |
|---|---|---|---|---|---|
| Episodes a life; share of the life covered | 52.4; 98.5 % | 43.0; 98.3 % | 33.6; 97.8 % | 42.8; 98.2 % | 42.9; 98.2 % |
| Effort, mean difference from the truth over the same ticks | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |
| Share up, difference from the truth, points | 0.05 | 0.01 | 0.02 | 0.01 | 0.02 |
| Taps on a held pole, a life | 12.0 | 16.7 | 13.9 | none | 16.6 |
| of those, found by the module | 98.5 % | 99.4 % | 100.0 % | | 99.4 % |
| Knocks found away from any tap, a minute; their time down | 0.15; 0.09 s | 0.51; 0.02 s | 0.14; 0.00 s | 0.61; 0.01 s | 0.50; 0.02 s |
| Time down after a tap: truth; module; mean difference | 0.85; 0.85; 0.000 s | 1.13; 1.13; 0.001 s | 2.30; 2.31; 0.001 s | | 1.12; 1.12; 0.003 s |
| The run: within 10 degrees, last 120 s; effort, last 60 s | 91.6 %; 20.6 | 90.0 %; 17.6 | 75.0 %; 24.5 | 99.8 %; 8.8 | 89.7 %; 12.4 |

**Reading.**

1. *The sensor reads what the truth reads.* Effort is the brain's own command, so it is exact; the share up differs by
   the encoder's resolution; the taps are found from the rule's surprise alone and timed to within a tick.
2. *The knocks away from a tap cost nothing.* The surprise reaches its clip without a tap once every two to seven
   minutes of held pole, and the pole does not leave the band (time down 0.00 to 0.09 s). They add zeros to the time
   down; a model that reads the mean should read it over knocks that left the band, or read the share up.
3. *The handle acts, and matches M1.* A multiplier of 0.3 on the 0.30 m pole gives a rate scale of 30.1, an effort of
   12.4 and 89.7 % under knocks; M1's fixed scales of 20 and 40 gave 12.1 and 13.7, 89.2 % and 89.9 %.
4. *The time down after a tap did not move with the rate scale* (1.12 s against 1.13 s on 0.30 m). On this pole the
   rate scale buys effort, not recovery. The handle for recovery is more likely the look-ahead (M4), and the time down
   grows with the pole (0.85, 1.13, 2.30 s).

**Gates.** The stage P8 bench's row for 0.30 m is unchanged with the handle at 1 (2.9 s; 99.8 %; 9.4; rate scale
101.32). In the scene (seed 0, disturbance 0.3, 12050 ticks) `brain_p8` with the new graph keeps its trace
(`355c0a6d4817b9ce`), and `brain_p7` under taps every 10 s keeps its trace (`04fcb199515c236f`). With the multiplier at
0.3, `brain_p8` spends less (command rms 3.02 against 3.52 m/s²) and holds the same (98.9 % against 99.0 % within 10
degrees). The two schema tests (`test_schema_defaults_effective`, `test_shipping_config_schema`) fail in
modules and configs this stage does not touch (BeliefFilter, PoseSequencer, two Cell configs); they report nothing for
the new module or graph.

**Not done.** A panel of its own in the inspector (the module shows in the generic one); the launcher has no row for the
multiplier; the constants 20 e-folds and the one-second hold were not varied.

### 11.22 Stage M2: the first lever on the rate scale (2026-12-18; n = 20 seeds, a signal; `IN_FLIGHT`, the gate is not met)

**Built.**

| Part | Where | What it does |
|---|---|---|
| The model | `ActionGenerator` (new, generic; `modules/ActionGenerator.hpp`) | learns each outcome as a quadratic in the log of one setting by recursive least squares, one model for all situations or one per node of an EPM. Each sample is predicted before it is learned from and scored against the outcome's running mean and against persistence. It publishes its weights, their covariance and each outcome's residual variance |
| The selection | `PosteriorSelector` (same file; off by default) | on each model, draws one set of weights from the posterior and takes that hypothesis's best setting on a grid: the primary outcome first, the secondary descended among settings whose drawn primary is within `tolerance` standard deviations of the drawn best. The setting moves at most one octave a choice |
| The write | `PendulumCartBrain`'s `rate_scale_topic` (empty by default) | the brain module writes the first value of that topic to its rate-scale multiplier |
| The bench | `cpp_core/bench/pendulum_cart_m2.cpp` | a stage P8 life with the M0 graph, the model on `episode.pcart` (share up, log effort) and the selection. Arms: `own`, `loop`, `wrong` (ascends effort), `nohold` (effort alone), and `--given-rate` for a fixed scale |

Neither module knows the cart. The multiplier is searched between 1/32 and 4 from 1.

**Gates.** With the selection off the bench repeats stage M0's run (240 s, taps: 90.0 %; 17.6). The stage P8 row for
0.30 m and the stage M0 bench are unchanged (2.9 s; 99.8 %; 9.4; 101.32). Six unit tests pass
(`test_action_generator`). The Godot host was not rebuilt and no config carries the new modules.

**Measured.** A life of 600 s from power-on, disturbance 0.3. Each cell: share of the last 120 s within 10 degrees;
mean squared command over the last 60 s; then the share within 10 degrees from 60 s to the end.

| Arm | 0.30 m, no knocks | 0.30 m, a tap every 10 s | 0.50 m, a tap every 10 s |
|---|---|---|---|
| The brain's own scale | 99.8 %; 9.4 (240 s) | 89.8 %; 17.8; 90.1 % | 76.9 %; 25.4; 76.4 % |
| Fixed scale of 30 | not run | 89.6 %; 12.7; 89.8 % | not run |
| The loop, forgetting 0.97 | 99.3 %; 6.2; 99.3 % | 89.2 %; 14.2; 86.0 % | 58.7 %; 23.3; 46.5 % (5 of 20 lost) |
| The loop, no forgetting | 99.3 %; 6.4; 99.3 % | 89.4 %; 16.0; 82.8 % | not run |
| Effort alone (no hold) | not run | 88.5 %; 13.4; 86.5 % | not run |
| Wrong sign | not run | 89.5 %; 17.1; 88.2 % | not run |

The rate scale each seed ends at (median of its last 60 s), with forgetting 0.97: 3.8 to 318 with no knocks (3 of 20
between 20 and 40, 10 under 10); 14.7 to 235 under knocks (8 of 20 between 20 and 40, none under 10); 0.5 to 118 on
0.50 m (9 of 20, 4 under 10). The wrong-sign arm's median is 91.

**Reading.**

1. *The direction is found.* On 0.30 m the loop takes most of the best fixed setting's saving in effort (14.2 against
   17.8 and 12.7 under knocks; 6.2 against 9.4 with none) at about the same late hold, and the wrong sign moves the
   scale up and saves nothing.
2. *The gate is not met.* The scale does not settle between 20 and 40: seeds end from 4 to 318. Most of the movement is
   in the first sixth of the life, when nothing is known and the draw walks an octave an episode at random; after it the
   posterior has closed around wherever that walk left it.
3. *The search costs hold, and on the long pole it loses the pole.* Over the life under knocks the loop is up 86.0 %
   against 90.1 %. On 0.50 m the early walk crosses the cliff (geometric mean scale 6.3 in the second sixth) and 5 of 20
   seeds end under 50 %: a `REGRESSION` against the brain's own scale on that pole.
4. *The model fails its own grade.* Its error is above the running mean's on both outcomes (share up 0.057 against
   0.037; log effort 0.54 against 0.39, under knocks). The selection acted on a prediction worse than no model.
5. *The ordering earned nothing here.* Effort alone did as well as hold-then-effort (88.5 %; 13.4 against 89.2 %;
   14.2). A quadratic fitted across the cliff gives the hold a hump, so the hold term did not read the cliff as one.
6. *The cliff of §11.20 is a cliff for getting up.* With no knocks, seeds that ended at a scale of 3 to 5 held 97 to
   99 % at an effort of 5 to 6; stage M1's fixed scale of 5 from power-on never held. A brain that is already up stays
   up at a scale it could not have risen with.

**Verdict.** `IN_FLIGHT`. The lever's sign is right and the saving is real on 0.30 m (signal, n = 20 fixed seeds). As
built it is not safe on the long pole and its model does not beat the mean. Not tuned: tolerance, step, range and the
forgetting factor were run at one or two values.

**Next, proposed.** The selection acts only once the model beats both of its baselines, and its step is scaled by
that; until then the setting stays where it is. This is the generator note's own rule (nothing acts on an ungraded
prediction), which this first build did not enforce.

Reproduce: `pendulum_cart_m2 --arm loop --seconds 600 --forget 0.97 [--tap 10 --relearn 0.02] [--length0 0.50]`.

### 11.23 Stage M2 from a bad start (2026-12-18; n = 20 seeds; operator's proposal)

**The question.** §11.22 started the loop at the brain's own scale, which already sits on the flat part of the curve:
little to gain, and the loop's own search the largest disturbance. The operator's proposal: start it at a setting that
is wrong, and ask whether it brings the setting back. The loop is §11.22's, unchanged (forgetting 0.97). Each row is the
loop against the same start left fixed; the multiplier starts at 1/16, 1/4, 1 or 4 times the brain's own scale.

**Measured.** A life of 600 s, disturbance 0.3. Each cell: share of the last 120 s within 10 degrees; effort over the
last 60 s; in brackets the seeds of 20 under 50 %.

*0.30 m, a tap every 10 s (own scale about 106).*

| Start (rate scale) | Left fixed | The loop | The loop's scale at the end: geometric mean; spread across seeds |
|---|---|---|---|
| 1/16 (about 5) | 9.7 %; 39.1 (19) | 89.7 %; 15.7 | 68; 1.1 octaves |
| 1/4 (27) | 89.4 %; 12.5 | 89.6 %; 17.1 | 88; 1.0 |
| 1 (106) | 89.8 %; 17.8 | 89.2 %; 14.2 | 34; 1.1 |
| 4 (425) | 89.4 %; 23.8 | 89.4 %; 14.2 | 45; 1.1 |
| 1/16, handed over at 120 s | 7.7 %; 43.3 (20) | 89.2 %; 15.2 | 50; 0.7 |
| 1/4, at 120 s | 89.6 %; 12.1 | 89.5 %; 14.2 | 43; 0.5 |
| 4, at 120 s | 89.3 %; 24.1 | 89.3 %; 14.1 | 41; 0.5 |

*0.50 m, a tap every 10 s (own scale about 62).*

| Start (rate scale) | Left fixed | The loop | The loop's scale at the end |
|---|---|---|---|
| 1/16 (about 2) | 0.0 %; 35.5 (20) | 77.2 %; 21.1 (1) | 31; 0.8 |
| 1/4 (8 to 14) | 39.5 %; 31.0 (9) | 69.3 %; 23.5 (3) | 30; 1.9 |
| 1 (62) | 76.9 %; 25.4 | 58.7 %; 23.3 (5) | 17; 2.4 |
| 4 (253) | 49.0 %; 59.9 (9) | 55.4 %; 22.7 (6) | 12; 2.6 |

*0.30 m, no knocks (own scale about 103).*

| Start (rate scale) | Left fixed | The loop | The loop's scale at the end |
|---|---|---|---|
| 1/16 (6.5) | 99.0 %; 5.5 | 99.9 %; 9.3 | 76; 1.1 |
| 1/4 (26) | 99.7 %; 6.4 | 99.2 %; 8.8 | 37; 2.6 |
| 1 (103) | 99.8 %; 9.5 | 99.3 %; 6.2 | 14; 1.5 |
| 4 (414) | 99.8 %; 14.9 | 99.6 %; 7.6 | 35; 1.7 |

Within a seed the scale still moves over the last third of the life: 0.5 to 0.9 octaves (sd) under knocks, 0.2 with
none. Left fixed it moves 0.03 to 0.06.

**Reading.**

1. *From a setting that cannot hold, the loop recovers the pole.* On 0.30 m a start of 5 holds 10 % left alone and
   89.7 % with the loop, from power-on and handed over in mid-life alike. On 0.50 m a start of 2 holds nothing left
   alone and 77.2 % with the loop, which is the brain's own figure (76.9 %) for less effort (21.1 against 25.4).
2. *From a setting that wastes, the loop takes the waste out.* A start of 425 on 0.30 m: 23.8 down to 14.2 at the same
   hold; with no knocks 14.9 down to 7.6.
3. *From a setting that is already good, the loop is a cost.* A start of 27 on 0.30 m is the best fixed row in every
   table (12.5; 6.4) and the loop makes it worse (17.1; 8.8). On 0.50 m a start at the brain's own scale loses 5 of 20.
4. *It returns to a region, not to a value.* Handed over at 120 s, three starts 6 octaves apart end within a quarter
   octave of each other in the mean (41 to 50), each seed within about half an octave. From power-on the ends depend on
   the start (34 to 88) and seeds spread an octave. With no knocks nothing pulls the scale together (1 to 2.6 octaves):
   the curve there is flat from 5 to 100.
5. *It does not go quiet.* Under knocks the setting is still moving by half an octave or more late in the life.
6. *The lowest start does best on the long pole.* Its first episodes are below the cliff, so the model has the cliff in
   its data before it has anything to lose. Where the start gave the outcomes something to depend on, the model's error
   for the share up is below the running mean's (0.012 against 0.018 on 0.30 m, 0.049 against 0.059 on 0.50 m); from a
   good start it is not (§11.22 reading 4).

**Verdict.** The lever on the rate scale, from a bad start: `WORKING` as a recovery (signal, n = 20 fixed seeds, loud:
0 % to 77 %, 10 % to 90 %). From a good start: a cost, and on 0.50 m a `REGRESSION` (§11.22). §11.20's gate (settle
between 20 and 40) is met in the mean only in the mid-life rows and by no row seed by seed.

**What it points to.** The search should be as wide as the first level is doing badly. Two readings the brain already
has could carry that with no threshold: the agreement among many draws of the posterior in place of one (little known:
they cancel and the setting stays; known: they agree and it moves), and the model's own gain over its mean baseline.
Not built.

Reproduce: `cpp_core/bench/pendulum_cart_m2_bad_start.sh <pendulum_cart_m2> <out dir>`; every run of 2026-12-18 is in
[`data/pendulum_cart_m2_bad_start.tsv`](data/pendulum_cart_m2_bad_start.tsv).

### 11.24 Stage M2 with many hypotheses: a step by the agreement of the draws (2026-12-18; n = 20 seeds)

**The lever.** §11.23 pointed to a search that is wide only where the first level is doing badly. The first attempt at
it with no threshold: `PosteriorSelector`'s `draws`. At 1 the selector is §11.22's (the row for 0.30 m under knocks
repeats: 89.2 %; 14.2; scale 34.1). Above 1, each hypothesis votes for one step down, none, or one step up, and the
setting moves by the mean vote, so that where little is known the votes cancel and the setting stays. The vote is local:
a first version that averaged each hypothesis's step toward its best on the whole grid pulled, under ignorance, toward
the middle of the search range, which sits beside the answer (a multiplier of 0.35), and was dropped before any run.

**Measured.** §11.23's runs with 16 draws. Each cell: share of the last 120 s within 10 degrees; effort over the last
60 s; in brackets the seeds of 20 under 50 %. Then the scale's movement within a seed over the last third of the life.

| Start | One draw (§11.23) | 16 draws | Late movement, octaves: one; 16 |
|---|---|---|---|
| 0.30 m, knocks, 1/16 | 89.7 %; 15.7 | 62.9 %; 20.8 (6) | 0.48; 0.16 |
| 0.30 m, knocks, 1/4 | 89.6 %; 17.1 | 72.0 %; 21.8 (4) | 0.69; 0.40 |
| 0.30 m, knocks, 1 | 89.2 %; 14.2 | 89.1 %; 19.1 | 0.53; 0.15 |
| 0.30 m, knocks, 4 | 89.4 %; 14.2 | 85.4 %; 15.9 (1) | 0.64; 0.20 |
| 0.50 m, knocks, 1/16 | 77.2 %; 21.1 (1) | 61.0 %; 25.4 (5) | 0.49; 0.35 |
| 0.50 m, knocks, 1/4 | 69.3 %; 23.5 (3) | 67.0 %; 27.8 (2) | 0.85; 0.22 |
| 0.50 m, knocks, 1 | 58.7 %; 23.3 (5) | 55.7 %; 37.3 (4) | 0.89; 0.25 |
| 0.50 m, knocks, 4 | 55.4 %; 22.7 (6) | 66.8 %; 22.8 (3) | 0.79; 0.45 |
| 0.30 m, no knocks, 1 | 99.3 %; 6.2 | 99.8 %; 11.9 | 0.23; 0.04 |

With 64 draws: 0.30 m from 1, 89.6 %; 18.9; 0.50 m from 1, 59.0 %; 40.7 (6); 0.50 m from 1/16, 46.3 %; 26.7 (8).
From the brain's own scale on 0.30 m the scale's median across seeds ends at 282 (one draw: 28).

**Reading.**

1. *It goes quiet, and that is all it gains.* Late movement falls by half to three quarters, and on 0.30 m from the
   brain's own scale the hold over the life is no longer paid for (89.6 % against 86.0 %).
2. *It no longer recovers from below the cliff.* 62.9 % against 89.7 % on 0.30 m, 61.0 % against 77.2 % on 0.50 m, and
   worse with more draws. One step either side of a setting that cannot hold also cannot hold, so the votes cancel and
   the setting stays where the pole is down. One draw's wide walk is what crossed the cliff.
3. *From a good start it agrees on the wrong direction.* From the brain's own scale half the seeds climb to the top of
   the range and effort rises (19.1 against the brain's own 17.8; on 0.50 m, 37.3 against 25.4). The setting barely
   moves, so the model has little to tell the setting's effect from the young brain's own improvement over time; a small
   early drift upward is credited with the fall in effort, the votes agree, and the drift confirms itself.
4. *The two faults are one.* The quiet that was wanted near a good setting removes the movement the model learns from.

**Verdict.** Many hypotheses with a local vote, against one hypothesis followed: `REGRESSION` on recovery and on effort
from a good start; `WORKING` only on quiet (signal, n = 20 fixed seeds; 16 and 64 draws, nothing else varied).
Re-use context: a model that already has the slope from elsewhere (a wide phase first, or a per-node model that has
seen each situation), where only the stepping is wanted quiet. `draws` stays in the selector at its default of 1.

**What it points to.** The width of the search should come from the first level's own error, not from the model's
agreement with itself: a wide walk while the pole is not held (there is nothing to lose and the walk is what finds the
way out), narrowing as it is held. Not built; the operator's call.

### 11.25 Stage M2 with the search as wide as the hold's own error (2026-12-18; n = 20 seeds; operator's direction)

**The lever.** `PosteriorSelector`'s `width_from_primary`, off by default (off, §11.22's row repeats: 89.2 %; 14.2;
scale 34.1). One hypothesis is followed as in §11.22, but the largest step of an episode is one octave times how far
the hold fell short of what is predicted of it in the last episode (the pole is up: 1), and never under a floor
(`min_step_octaves`). A pole that is down gets the whole walk; a pole held 98 % of an episode gets a fiftieth of an
octave or the floor. The floor is a constant chosen here: with none, a held pole stops the setting, and §11.24 showed
what a model learns from a setting that does not move. The generator's token now carries its last sample, which is
where the selector reads the hold.

**Measured.** §11.23's runs, floor 0.125 octaves. Each cell: share of the last 120 s within 10 degrees; effort over the
last 60 s; in brackets the seeds of 20 under 50 %.

| Start | Left fixed | One draw, full step (§11.23) | Width from the hold |
|---|---|---|---|
| 0.30 m, knocks, 1/16 | 9.7 %; 39.1 (19) | 89.7 %; 15.7 | 89.8 %; 14.3 |
| 0.30 m, knocks, 1/4 | 89.4 %; 12.5 | 89.6 %; 17.1 | 89.7 %; 15.1 |
| 0.30 m, knocks, 1 | 89.8 %; 17.8 | 89.2 %; 14.2 | 89.6 %; 15.0 |
| 0.30 m, knocks, 4 | 89.4 %; 23.8 | 89.4 %; 14.2 | 89.7 %; 16.7 |
| 0.50 m, knocks, 1/16 | 0.0 %; 35.5 (20) | 77.2 %; 21.1 (1) | 73.4 %; 21.1 (2) |
| 0.50 m, knocks, 1/4 | 39.5 %; 31.0 (9) | 69.3 %; 23.5 (3) | 79.2 %; 21.8 |
| 0.50 m, knocks, 1 | 76.9 %; 25.4 | 58.7 %; 23.3 (5) | 80.3 %; 19.5 |
| 0.50 m, knocks, 4 | 49.0 %; 59.9 (9) | 55.4 %; 22.7 (6) | 60.5 %; 21.6 (5) |
| 0.30 m, no knocks, 1/16 | 99.0 %; 5.5 | 99.9 %; 9.3 | 99.6 %; 7.5 |
| 0.30 m, no knocks, 1 | 99.8 %; 9.5 | 99.3 %; 6.2 | 99.6 %; 8.2 |
| 0.30 m, no knocks, 4 | 99.8 %; 14.9 | 99.6 %; 7.6 | 99.8 %; 8.8 |

Share up from 60 s to the end, from the brain's own scale: 0.30 m, 89.5 % (one draw 86.0 %; left fixed 90.1 %); 0.50 m,
69.9 % (46.5 %; 76.4 %). Late movement within a seed: 0.17 to 0.51 octaves under knocks (one draw 0.48 to 0.89), 0.07
to 0.10 with none. The scale's geometric mean at the end: 42 to 89 on 0.30 m under knocks, 15 to 45 on 0.50 m; seeds
spread 0.6 to 2.5 octaves. The model's error for the share up is below the running mean's in all twenty runs.

*The floor,* from the brain's own scale unless stated:

| Floor, octaves | 0.30 m | 0.30 m from 4 | 0.50 m |
|---|---|---|---|
| 0 | 89.6 %; 16.1 | 89.9 %; 18.0 | 74.6 %; 21.3 (1) |
| 0.125 | 89.6 %; 15.0 | 89.7 %; 16.7 | 80.3 %; 19.5 |
| 0.25 | 89.4 %; 14.6 | 89.6 %; 15.8 | 70.3 %; 23.2 (2) |

**Reading.**

1. *The recovery is kept.* From a setting that cannot hold: 89.8 % on 0.30 m; 73.4 % and 79.2 % on 0.50 m.
2. *The loss from a good start is gone on the long pole.* From the brain's own scale on 0.50 m no seed is lost, and the
   late hold and effort are both better than the brain's own (80.3 % against 76.9 %; 19.5 against 25.4). On 0.30 m the
   search no longer costs hold over the life (89.5 % against 86.0 %).
3. *What it pays is speed.* From a wasteful setting that holds, the walk is at the floor: effort from a scale of 425
   comes down to 16.7 where the full step reached 14.2. The floor trades that against quiet, a point of effort for each
   doubling on 0.30 m.
4. *Two rows are not repaired.* 0.50 m from a scale of 253 still loses 5 of 20 (left fixed it loses 9). On 0.50 m the
   search still costs hold over the life from the brain's own scale (69.9 % against 76.4 %), paid early and recovered by
   the end.
5. *A good fixed setting is still better left alone* (0.30 m at 27: 12.5 fixed, 15.1 with the loop).
6. *§11.20's gate is not met:* the scale returns to a region one to two octaves wide that contains 20 to 40, not to it.

**Verdict.** Width from the hold's error, against one draw at full step: `PARTIAL` (signal, n = 20 fixed seeds, one
floor and two beside it on three rows). It keeps the recovery, removes the regression on the long pole and makes the
loop no worse than the brain's own scale in every row run from it; it gives up part of the saving from a wasteful
start. Not a finding: fixed seeds, no varied rig, the floor's effect on 0.50 m is inside the spread across seeds
(sd 19 to 25 points where seeds are lost).

**Not done.** 0.20 m and 0.40 m; the wrong-sign and no-hold controls with the width on; the floor read from the
model's own uncertainty in place of a constant; the perturbation of stage M3; a config and the scene.

Reproduce: `pendulum_cart_m2 --arm loop --seconds 600 --forget 0.97 --width 1 --floor 0.125 --start S [--tap 10
--relearn 0.02] [--length0 0.50]`; the rows are in `data/pendulum_cart_m2_bad_start.tsv` (`width_floor_oct`).

### 11.26 Stage M2, width from the hold: the controls, and what they take back from §11.25 (2026-12-18; n = 20 seeds)

All under a tap every 10 s, width from the hold, floor 0.125 octaves. Each cell: share of the last 120 s within 10
degrees; effort over the last 60 s; in brackets the seeds of 20 under 50 %.

**The other two poles.**

| Start | 0.20 m, left fixed | 0.20 m, the loop | 0.40 m, left fixed | 0.40 m, the loop |
|---|---|---|---|---|
| 1/16 | 79.3 %; 16.9 (1) | 91.4 %; 17.0 | 0.0 %; 34.7 (20) | 83.9 %; 16.7 (1) |
| 1 | 91.8 %; 21.2 | 91.4 %; 17.9 | 88.1 %; 17.7 | 83.8 %; 15.1 (1) |
| 4 | 91.7 %; 25.6 | 92.1 %; 21.3 | 85.3 %; 26.8 | 88.0 %; 16.8 |

**The sign, and the range.** On 0.30 m unless stated; then the rate scale at the end (geometric mean over seeds).

| Start | The loop | Wrong sign | Every setting admitted (effort alone) |
|---|---|---|---|
| 1/16 | 89.8 %; 14.3; scale 42 | 89.7 %; 19.3; 142 | 89.6 %; 13.0; 32 |
| 1 | 89.6 %; 15.0; 53 | 89.8 %; 14.7; 51 | 89.5 %; 15.1; 53 |
| 4 | 89.7 %; 16.7; 89 | 89.7 %; 18.8; 131 | 89.7 %; 16.2; 73 |
| 1, the range symmetric about the start (1/32 to 32) | 89.7 %; 17.9; 105 | 89.6 %; 18.4; 152 | not run |
| 0.50 m, 1 | 80.3 %; 19.5; 38 | 66.4 %; 26.8 (3); 44 | 70.2 %; 22.2 (2); 27 |

The brain's own scale left fixed on 0.30 m: 89.8 %; 17.8; scale 106.

**Reading.**

1. *From the brain's own scale the saving of §11.25 was the range, not the model.* The wrong sign saved as much
   (14.7 against 15.0). The range ran five octaves below the start and two above, so a walk that is turned back at the
   top drifts down, and down is where effort is less. With the range symmetric about the start the loop ends where it
   began (scale 105, effort 17.9 against 17.8 left fixed). §11.25's reading 2 stands for the hold; its effort figures
   from a start of 1 and of 4 (the top of the range) do not show a descent of effort.
2. *The sign acts where the walk is wide.* From below the cliff the wrong sign climbs to 142 and spends 19.3 against
   14.3; on 0.50 m it loses 3 seeds where the loop loses none. With the range symmetric the wrong sign drifts up (105 to
   152 over the life) and the right sign does not drift: the model has the direction, and at the floor's step it is not
   followed far in 600 s.
3. *So this loop is a recovery, not yet an economy.* It finds a setting that holds from one that does not, on four
   poles. From a setting that holds and wastes, it does not come down by its own model.
4. *The ordering earns on the long pole and costs on the short one.* On 0.50 m hold-then-effort loses none where effort
   alone loses 2 (inside the spread across seeds: sd 25 points). On 0.30 m from below the cliff, effort alone ends lower
   and tighter (scale 32, 13 of 20 between 20 and 40, effort 13.0 against 14.3).
5. *0.40 m from the brain's own scale loses one seed of 20* (83.8 % against 88.1 %); 0.20 m is as 0.30 m.
6. *A control that did not act.* The `nohold` arm has no primary, so the width switch did nothing and it repeated
   §11.22's full-step row to the digit. It is in the table as such; "every setting admitted" is the control it was
   meant to be.

**Verdict.** Width from the hold's error: `WORKING` as a recovery from a setting that cannot hold (signal, n = 20 fixed
seeds, four poles: 0 to 10 % left fixed against 74 to 91 % with the loop on three of them, 79.3 % against 91.4 % on
0.20 m). As a descent of effort from a setting that holds: `NULL` at this floor and life (the saving reported in §11.25
from the brain's own scale is a `TAUTOLOGY` of the range's shape). Re-use context for the descent: a wider floor, a
longer life, or a range symmetric about the start with the full step, none run.

**Lesson for the bench.** A range that is not symmetric about the start is a drift. Every row from here on carries
either a symmetric range or the wrong-sign arm beside it.

### 11.27 Stage M2: does the loop descend effort from a setting that holds? (2026-12-18; n = 20 seeds; a stopping point)

**The question.** §11.26 left one thing open: from a setting that already holds, does the loop come down in effort by its
own model? Every row here has the search range symmetric about its start (five octaves each way) and the wrong-sign arm
beside it, so a drift of the range cannot pass as a saving. 22 runs of 20 seeds, forget 0.97, one draw; rows `desc_*` in
`data/pendulum_cart_m2_bad_start.tsv`. Each cell: share of the last 120 s within 10 degrees; effort over the last 60 s;
geometric mean across seeds of the rate scale at the end; brackets are seeds of 20 lost.

**0.30 m under knocks, from the brain's own scale (about 105)**

| Life | Step | The loop | Wrong sign | The brain's own scale, fixed |
|---|---|---|---|---|
| 600 s | full | 89.2 %; 16.7; 75 | 89.2 %; 23.0; 382 | 89.8 %; 17.8; 105 |
| 600 s | width, floor 0.25 | 89.6 %; 17.6; 104 | 89.6 %; 19.8; 202 | |
| 600 s | width, floor 0.5 | 89.5 %; 18.1; 110 | 89.4 %; 21.8; 254 | |
| 1800 s | full | 88.8 %; 15.2; 39 | 89.4 %; 24.2; 530 | 90.0 %; 17.4; 105 |
| 1800 s | width, floor 0.125 | 89.8 %; 15.1; 52 | 89.6 %; 19.9; 174 | |

**Other starts and poles, 600 s**

| Case | Step | The loop | Wrong sign | Left fixed |
|---|---|---|---|---|
| 0.30 m, knocks, start 4 (scale about 420) | full | 89.4 %; 19.5; 211 | 89.0 %; 27.3; 2802 | 89.7 %; 23.8 (§11.23) |
| 0.30 m, knocks, start 4 | width, floor 0.125 | 89.8 %; 20.8; 233 | 89.1 %; 28.3; 2026 | |
| 0.30 m, no knocks, start 1 | full | 99.7 %; 10.1; 73 | 99.7 %; 16.0; 742 | 99.8 %; 9.5; 103 |
| 0.50 m, knocks, start 1 (scale about 62) | full | 60.0 %; 24.6; 18 (6) | 69.7 %; 32.1; 78 (1) | 76.9 %; 25.4 (§11.22) |
| 0.50 m, knocks, start 1 | width, floor 0.125 | 74.6 %; 23.5; 43 (1) | 77.9 %; 23.0; 51 (0) | |

**What it shows.**

1. *The model has the direction, everywhere.* In all ten pairs the right sign ends below the wrong sign, by one to four
   octaves on 0.30 m. With the range symmetric this is the model's doing and not the range's.
2. *The descent is real and slow.* On 0.30 m under knocks a life of 600 s saves nothing that clears the spread across
   seeds (16.7 to 18.1 against 17.8, sd 5 across seeds). A life of 1800 s does: effort 15.1 to 15.2 against 17.4 (sd
   about 3, so three standard errors), the scale's geometric mean 39 to 52, 8 of 20 seeds between 20 and 40. The path by
   sixths of the life is 81, 79, 58, 45, 46, 41 with the full step and 105, 104, 102, 81, 72, 56 with the width, the
   second still falling at the end. The saving is 13 %; a scale of 30 held fixed gives 29 % (§11.22).
3. *Why it is slow.* For the first 600 s the mean model's best setting sits near 180, above the start; by 1800 s it is
   36. Early in the life the young brain's effort falls with time whatever the setting, so the model cannot yet tell
   the setting's effect from the brain's own improvement.
4. *From a wasteful start it comes down sooner.* From four times the brain's own scale, 600 s cuts effort from 23.8 to
   19.5 to 20.8 while the wrong sign raises it to 27 to 28. The slope is steeper there.
5. *Without knocks, 600 s saves nothing* (10.1 against 9.5; the spread across seeds is 2.6 octaves and two seeds end
   under a scale of 10). The 6.2 of §11.22 was the range.
6. *On 0.50 m there is no economy, and the full step costs the hold.* The full step walks under the cliff (6 of 20
   lost). With the width the loop holds as well as the fixed scale within the spread (74.6 % against 76.9 %, 1 lost)
   and saves nothing against the wrong sign (23.5 against 23.0). The cheap settings sit one octave from the cliff on
   this pole, and the brain's own scale is already close to them.
7. *The width from the hold is the form to keep.* At 1800 s it reaches the same effort as the full step with the hold
   intact (89.8 % against 88.8 %), and it is the only form that does not lose the long pole.

**Verdict.** The descent of effort from a setting that holds: `PARTIAL` (signal, n = 20 fixed seeds). The direction is
learned on every case run; the saving is 13 % on 0.30 m and needs a life of about 30 minutes; it is absent at 600 s,
absent without knocks at 600 s, and absent on 0.50 m. The gate of §11.20 (a scale of 20 to 40 on every pole, with and
without knocks) is not met: 8 of 20 seeds at best. M2 as a whole: `WORKING` as a recovery from a setting that cannot
hold (§11.26), `PARTIAL` as an economy.

**Stopping point.** `PosteriorSelector` stays default off and no config carries it. The setting of record for any later
run is: width from the hold, floor 0.125 octaves, forget 0.97, one draw, a range symmetric about the start. Re-use
context for the economy: (a) a model that separates the setting's effect from the brain's age (time, or the brain's own
maturity, as a second input to the generator), which is what item 3 points at; (b) lives of 30 minutes or more;
(c) a pole whose own scale is far from the cliff. Not run: 0.20 m and 0.40 m with the symmetric range, the long life
without knocks, M3 (perturbation), M4 (the look-ahead handle).

### 11.28 Stage M2 in the scene and the inspector, and what the symmetric range takes back from the recovery (2026-12-18)

**What was built, for watching.** Operator: "make a config for the launcher that demonstrates the parameter descent best
as possible. I'd like to observe and get ideas."

- `configs/pendulum_cart_m2.json`: the stage M0 graph, `gen_rate` (`ActionGenerator`), `select_rate`
  (`PosteriorSelector`, the setting of record of §11.27: width from the hold, floor 0.125 octaves, forget 0.97, one
  draw), and `brain` taking the setting from `action.select_rate`.
- The scene's `brain_m2` mode (launcher: "THE BRAIN, meta loop (stage M2)"): the stage P8 brain under that graph, a tap
  every 10 s and re-learning 0.02 by default. The launcher gives the starting setting (4, 16, 1, 1/4 or 1/16 times the
  brain's own scale) and the run speed. The scene sets the selector's start and puts its search 5 octaves each side of
  it. Keys: `[M]` loop off / on, `[N]` the wrong sign, `[ ]` knock the setting an octave (the loop carries on from
  there), `[G]` run 1 / 2 / 4 / 8 times the clock. The HUD has four lines for the loop and two charts: the rate scale
  over the life against the 20 to 40 band, and each episode's hold and effort.
- `PosteriorSelector`: `start`, `lo` and `hi` are now live parameters (a live `start` is the setting in force from
  now), and both modules' snapshots carry what the views draw (the generator's covariance and last 240 samples, the
  selector's last 240 choices). Nothing in the choice changed.
- The inspector has a view for each: `ActionGenerator` (each outcome against the setting, the curve and its
  uncertainty, the grade against guessing the usual value) and `PosteriorSelector` (the setting choice by choice
  against the drawn and the mean model's best, the step and the shortfall that sets its width).

**Gates.** The stage P8 scene's trace hash is the same before and after (`db6144fefd856237`, 6000 ticks, seed 3, taps);
`brain_m2` with the loop off gives that same hash; the bench's reference row is unchanged (89.2 %; 14.2; scale 34.1);
`test_action_generator` 8 of 8. The scene and both views were looked at as rendered images; the launcher was loaded
headless without a script error and its new rows were not clicked through.

**What the first run in the scene showed: part of the recovery was the range too.** From 1/16 of the brain's own scale
with the search symmetric about the start, seed 3 walked down to the lower end and never held the pole. §11.23 to
§11.26 ran that start with the lower end only one octave under it (1/32), so the walk could go little but up. On the
bench, 0.30 m under knocks, 600 s, width from the hold, n = 20:

| Start 1/16 of own (scale about 6.5) | Last 120 s within 10 deg | Seeds of 20 lost | Scale, geometric mean |
|---|---|---|---|
| left fixed (§11.23) | 9.7 % | 19 | 6.5 |
| the loop, lower end one octave under the start (as §11.23 to §11.26) | 89.8 % | 0 | 43 |
| the loop, range symmetric about the start (1/512 to 2) | 66.8 % | 6 | 14 |

From 1/4 with a symmetric range: 85.2 %, 1 of 20 lost (89.7 % and none with the old range, §11.25).

*Why.* Below the cliff the pole is never up, so the hold reads zero at every setting nearby and has no slope; the
effort does have one, and it points down, because a brain that is not holding spends less the weaker its rate term.
With nothing to stop it the walk follows the effort down. The wide step from the hold's shortfall is what gets 14 of 20
out; the lower end one octave under the start got the other 6.

**Verdict, replacing §11.26's on the recovery.** `WORKING` with a lower end near the start (0 of 20 lost; that end is a
scaffold: it tells the loop the answer is not below); `PARTIAL` with a symmetric range (14 of 20 recover against 1 of 20
left fixed). Re-use context: an ordering in which a hold of zero admits no descent of effort at all (the loop has no
grounds to prefer cheaper while nothing holds), or a primary with a slope below the cliff (time until the fall, which
is graded where the share up is not).

**What the scene shows by default (start 4, seed 3).** The scale falls from about 420 to about 170 in the first minute,
while the young brain is not yet holding and the step is wide, then sits between 150 and 200: near the brain's own
scale, not in the 20 to 40 band. That is §11.27's row (geometric mean 233 at 600 s) seen in one life.

## 12. A second link (operator's direction, 2026-12-18; started 2026-12-19)

The operator's proposal: add a second link to the pole. "Predicting the motion of two linked elements is significantly
harder. If our system can figure out a solution to balance both even for a few moments it is a big deal."

### 12.1 Stage D0: the two-link rig and its truth reading (2026-12-19; n = 20 seeds; instruments only, no brain)

**The rig.** `cpp_core/include/ogma/body/PendulumCart2.hpp`: the rig of §1 with a second rod hinged freely on the end of
the first, a weight at the joint and a weight at the far end. Defaults: both links 0.30 m, equal weights; the rail, the
drive, the tick and the friction are the single rig's. One motor, two free joints. The brain may read the step count,
the limit switches, the pivot encoder and a **joint encoder that reads the upper link against the lower one**, both
2400 counts a turn and neither carrying a rate. The single rig is untouched.

**Gates** (`pendulum_cart2_bench --gate`, 10 of 10 pass): energy to 2e-9 over ten minutes of swinging and 8e-7 over two
minutes of tumbling; friction never adds energy; with a weightless upper link the lower link is the single rig to the
last bit under the same commands; the two hanging modes have the periods theory gives (1.4356 s and 0.5947 s); the
upright's fast mode grows at the rate theory gives; encoders; determinism; the regulator holds a quiet rig.

**What makes it harder, in numbers.** The upright has two ways of falling instead of one. With the default links they
grow at 10.6 /s and 4.4 /s: time constants of 0.095 s and 0.228 s, that is 4.7 and 11.4 ticks at 50 Hz. The single rig
of 0.30 m grows at 5.7 /s (8.7 ticks). The fast one is the two links folding against each other, and one motor has to
stop both.

**The truth reading** (placed within 1° of upright, a named scaffold; 60 s; "fallen" is either link beyond 45°). Every
controller is given the true model and none is a brain. Table: `docs/plans-and-designs/data/pendulum_cart2_d0_truth.tsv`,
made by `cpp_core/bench/pendulum_cart2_d0_truth.sh`.

| Controller, 50 Hz, disturbance 0.3 | Median time until the fall | Seeds of 20 still up at 60 s |
|---|---|---|
| No command | 0.55 s | 0 |
| The single rig's regulator on the lower link, blind to the upper | 0.63 s | 0 |
| Two-link regulator on the true state | 60 s | 20 |
| Two-link regulator on the encoders and step count, rates by differencing one tick | 60 s | 20 |

- **The rig can be held at the brain's tick with the brain's sensors.** 50 Hz and the drive's envelope are enough, on a
  quiet rig and at disturbances 0.1 and 0.3. Commands are larger from the encoders (RMS 7.1 m/s² against 3.2), because
  a differenced rate is noisy.
- **A faster tick does not help a differenced rate, it hurts:** at 200 Hz the encoder arm loses every seed at
  disturbance 0.3 (median 8.9 s). One count over a shorter tick is a larger rate error. A faster tick is not a free
  improvement for a brain that has to infer its rates.
- **Ignoring the upper link is worth a tenth of a second.** The single rig's regulator, given the true lower link, falls
  at 0.63 to 0.69 s against 0.55 s with no command. This is the stand-in for "the present brain unchanged": the upper
  link has to be sensed and acted on.
- **The bar for "a few moments".** Doing nothing lasts 0.55 s. A brain that holds both links for several seconds from a
  placed start is doing something no blind controller here does.

**The envelope is far smaller than the single rig's** (two-link regulator, disturbance 0.3):

| | True state | Encoders |
|---|---|---|
| Start within 2° | 20 of 20 hold | 20 |
| Start within 5° | 18 | 13 |
| Start within 10° | 9 | 8 |
| Start within 20° | 5 | 4 |
| A tap of 0.2 rad/s on both links every 10 s, 240 s | 20 | 20 |
| A tap of 0.3 rad/s | 18 | 12 |
| A tap of 0.5 rad/s | 1 | 0 |
| A tap of 1 or 3 rad/s (the single rig's knock) | 0, at the first tap | 0 |
| Disturbance 0.5, no taps, 240 s | not run | 0 (median 13.6 s) |

The single rig's knock of 3 rad/s is ten times past what the true model can hold here, and its disturbance of 0.3 is
near the limit: the regulator already uses 0.10 m RMS of a rail that ends at 0.40 m, and the losses come with the cart
at a stop. Tests on this rig start at disturbance 0.3 or below and knocks of 0.2 rad/s or below; a linear regulator is
not the ceiling for large leans, so the start rows are a floor on the true envelope.

**Geometry** (encoder regulator, disturbance 0.3): links of 0.30 + 0.15 m, 0.15 + 0.30 m and 0.20 + 0.20 m all hold 20 of
20. Links of 0.50 + 0.50 m hold 0 (median 10.2 s, 1.5 stop hits a run): slower to fall, but the rail is too short for
them. The default of 0.30 + 0.30 m stays.

**Not done.** The present brain on this rig (it is written against the single rig's type); swing-up of two links, which
is a separate and harder problem and is not proposed; the Godot scene.

**What this fixes for the next stage.**

1. Stage D1 is a truth reading of prediction, as §11.3 was: under random commands near upright and in free fall, what
   the two encoders and the command pin down about the next reading, against the true-model floor and persistence. The
   single rig's one rule over the whole circle will not carry over as it is, because the two links' motion is coupled.
2. The score is the time until the fall from a placed start, by events, with the 0.55 s of no command beside it.
3. The placed start is a scaffold and is named as one; removing it means swinging two links up.

### 12.2 Stage D1: what the two encoders and the command pin down about the next reading (2026-12-19; n = 20 seeds; no brain)

`pendulum_cart2_d1`. §11.5's question asked of two links. No brain and no EPM: linear rules learned by recursive least
squares on what the brain may read (the two encoders' angles, their last changes, the acceleration the drive produced
over the coming tick and over the last one), each rolled forward on its own output. Ten seeds teach, the other ten
grade; 600 s a seed; errors are RMS degrees against the true angles, link 1 / link 2. Table:
`docs/plans-and-designs/data/pendulum_cart2_d1_prediction.tsv`, made by `cpp_core/bench/pendulum_cart2_d1_prediction.sh`.

**Where the data comes from.** *Falls*: placed within 2° of upright, random commands until a link passes 60°, then
placed again (a fall lasts about 16 ticks; this is what a brain with a placed start has before it can hold anything).
*Hold*: the reference regulator plus a dither of ±3 m/s², an instrument, since no brain has this data until it holds.
*Tumble*: from the hang under random commands, both links going round.

**Taught on falls, disturbance 0.3:**

| Reader | Inputs | Graded on falls: 1 tick | 5 ticks | 12 ticks | Graded on the hold: 5 ticks | 12 ticks |
|---|---|---|---|---|---|---|
| persistence | | 4.49 / 1.62 | 21.1 / 7.6 | 36 / 20 | | |
| constant rate | | 0.60 / 0.30 | 8.7 / 3.2 | 30 / 16 | | |
| separate: the single rig's rule on each link, blind to the other | 10 each | 0.15 / 0.24 | 1.39 / 2.37 | 8.1 / 15.4 | | |
| coupled: both links' `(sin, cos)`, changes, commands and products | 17 | 0.13 / 0.19 | 1.15 / 2.13 | 9.3 / 19.0 | | |
| **coupled + the angle between the links** | 23 | 0.12 / 0.14 | 0.74 / 0.74 | 2.5 / 2.8 | 0.57 / 0.77 | 2.3 / 3.4 |
| **the same + its own last error** | 25 | **0.11 / 0.13** | **0.68 / 0.68** | **2.4 / 2.6** | **0.52 / 0.58** | **2.5 / 2.7** |
| true model from the readings and differenced rates | | 0.32 / 0.20 | 1.65 / 0.83 | 4.0 / 2.4 | 0.96 / 0.64 | 3.8 / 2.8 |
| true model from the true state (what the disturbance alone leaves) | | 0.027 | 0.31 / 0.32 | 1.4 / 1.4 | 0.33 / 0.33 | 1.7 / 1.8 |

The last row is a lower bound and not a filter: it is told the true state, which no reader of encoders has. A
true-model filter on the encoders was not built for this rig, so the achievable floor lies between the last two rows.

**What it says.**

- **One linear rule predicts both links near upright.** With the angle between the links among its inputs (its sine and
  cosine, the changes times its cosine, the squared changes times its sine), the rule is at 0.68° at 5 ticks and 2.5° at
  12, against 0.31° and 1.4° for what the disturbance alone leaves. It beats the true model started from differenced
  readings at 5 ticks on both links. On the quiet rig it reads 0.57 / 0.53° at 5 ticks.
- **The coupling is the whole difference.** Without the angle between the links, the upper link is 2.1° off at 5 ticks
  and 19° at 12, no better than each link predicting alone. The fast way of falling is the two links folding, and a
  rule that cannot see the fold cannot follow it.
- **Falls teach what a hold needs.** The rule taught on falls and graded under the regulator's hold (mean lean 2.3°)
  reads 0.52 / 0.58° at 5 ticks. The placed start therefore gives a brain the data it needs before it has held anything.
- **One minute is enough.** Taught on 3 000 ticks of falls (about 190 falls) the rule reads 0.69 / 0.64° at 5 ticks,
  the same as on 300 000. (That row is graded on 2 600 ticks, so it is the noisier of the two.)
- **Data from a hold does not teach a usable rule.** Taught under the regulator, the rule's rolls blow up, graded on
  falls and at times on the hold itself (10^5 degrees at 5 ticks). Under a regulator the command is a fixed function of
  the state, so the rule cannot tell what the command did from what the lean did; the dither of ±3 m/s² was not enough
  to separate them. A brain that holds well stops gathering the data that told it how. The single rig's brain met this
  as slow re-learning (§11.12).
- **No linear rule here predicts the links going round.** Taught and graded on the tumble, the best rule is 11 / 16° off
  at 5 ticks, and the true model from differenced readings is 5 / 7°. Over the whole circle the two-link motion is not
  one rule in these inputs. The single rig's one rule over the whole circle (§11.5) does not carry over. Rules taught on
  the tumble are also worse near upright (5° on the upper link at 5 ticks, graded on falls).

**Verdicts.** One rule with the coupling inputs, near upright: **WORKING** as a predictor (a signal: n = 20, a truth
reading with no brain, random commands, RLS without forgetting). One rule over the whole circle: **refuted in this
context** (these 25 inputs, a linear rule, 100 minutes of tumbling). **Re-use context:** per-node rules over the angle
between the links, where a local linear rule is the only linear option (§11.6's result on the raw angle is the
precedent), if swinging two links up is ever taken on. The coupling inputs are a named scaffold, as `(sin, cos)` was in
§11.5: they are the coordinates in which the physics near upright is close to linear.

**What this fixes for stage D2 (the brain on two links).**

1. The predictor is one rule with the coupling inputs and its own last error, taught from the falls of a placed start.
2. The 12-tick roll is good to 2.5°, and the fast mode's time constant is 4.7 ticks. That is a usable look-ahead for a
   balance that is decided in about ten ticks.
3. The rule must keep learning from what moves it. A brain that holds will need its own dither, or to learn only on
   ticks where the command and the lean are not tied, and this needs a measurement before it is designed.
4. Not answered here: whether the single rig's action selection (descent of the predicted error over the look-ahead)
   finds the command when one motor has to stop two ways of falling. That is D2's question.

### 12.3 Stage D2: the brain on two links (2026-12-19; n = 20 seeds unless stated; PARTIAL)

**What was built.** `cpp_core/include/ogma/body/PendulumCart2Brain.hpp`: the single rig's brain with its one rule
widened to §12.2's (25 inputs, two outputs, both links), the cart rule, and the same selection: 400 candidate command
sequences rolled 16 ticks through the brain's own rules, the lowest summed error wins. The error is, for each link,
`1 - cos(angle)` and the squared rate over a scale read from the brain's own rule (as at stage P8), and the cart's
place on the rail. The brain is given no length, weight, gravity or drive limit. The same header holds the life
(`PendulumCart2Session`): a hand places both links within 2° of upright at the start and after every fall (a named
scaffold), the brain is told only that it was handled, and it learns on every tick. The brain moves the cart at random
for 60 s, then acts for the rest of 600 s. Bench `pendulum_cart2_d2`; table
`docs/plans-and-designs/data/pendulum_cart2_d2_brain.tsv`, made by `cpp_core/bench/pendulum_cart2_d2_brain.sh`.

**The unit is the stretch from a placing to the fall** (either link beyond 45°), counted as events.

| Who drives (disturbance 0.3) | Stretches | Median | 90th percentile | Longest | Median in the last third of the life, worst to best seed |
|---|---|---|---|---|---|
| No command | 22 512 | 0.52 s | 0.66 | 1.24 | 0.50 to 0.52 |
| The single rig's regulator on the lower link (true model) | 18 833 | 0.60 s | 0.82 | 1.72 | 0.60 to 0.62 |
| The brain without the coupling inputs (control) | 24 983 | 0.42 s | 0.50 | 1.10 | 0.38 to 0.44 |
| **The brain** | 6 635 | **1.50 s** | 2.28 | 4.80 | **1.42 to 1.58** |
| The brain's search and error on the true model, true state (60 s lives) | 704 | 1.52 s | 2.42 | 4.52 | 1.40 to 2.07 |
| Two-link regulator on the encoders (true model) | 200 | 60 s (the cap) | | | 199 of 200 reach the cap |

**What it says.**

- **The brain holds both links about three times as long as no command, on every seed.** 1.50 s against 0.52 s, with
  the worst seed at 1.42 s. It is also well past the one-link regulator given the true model (0.60 s). The stretch does
  not lengthen over the life (the last third reads the same as the whole).
- **It does not balance them.** No stretch in 6 635 reached 5 s; the regulator given the true model holds for the full
  minute.
- **The coupling inputs are necessary.** Without the angle between the links the brain does worse than no command
  (0.42 s): it acts on a rule that cannot see the fold.
- **The limit is the selection, not the learned rule.** The same candidates, look-ahead and error, rolled through the
  true model from the true state, give 1.52 s. The learned rule costs nothing against the true model here; a better rule
  would not lengthen the hold.

**What limits the selection** (n = 8 seeds, 240 s: signals; the base at this size is 1.50 s). None of these moves it:

| Changed | Median stretch |
|---|---|
| Look-ahead 8 / 25 / 40 ticks (16 is the base) | 0.78 / 1.44 / 1.32 s |
| Look-ahead 32 ticks in blocks of 4 | 1.40 s |
| 2 000 candidates; and with a 40-tick look-ahead | 1.56 s; 1.78 s |
| A command for every tick (block 1) | 1.56 s |
| The rate term's scale × 0.25 / 4 / 16 | 1.54 / 1.54 / 1.60 s |
| Four rounds of search around the best so far (`refine`, off by default) | 1.54 s |
| The sent command as the rule's acceleration input (`sent_accel`, off by default) | 1.54 s |
| Rules frozen once the brain acts; twice the random motion | 1.62 s; 1.52 s |
| The true model with a look-ahead of 25 / 40 ticks | 1.36 / 1.18 s |
| A quiet rig; and placed within 0.2° | 2.24 s; 3.00 s |

The last row gives the mechanism. On a quiet rig a start ten times closer to upright buys 0.76 s, which is a lean
growing at about 3 /s. With no command the slow way of falling grows at 4.4 /s. The brain stops the fast fall (the
fold) and slows the slow one (both links leaning together) without stopping it.

**Why the slow fall escapes.** The regulator given the true model has gains of +260 on the lower link's lean and −393
on the upper's: with both links leaning the same way it drives the cart *away* from the lean first, which folds the
links, and then catches them. For several ticks that makes the summed error worse. A sum of error over the next 16
ticks does not prefer it, and a longer look-ahead searched by random candidates does not find it, with the true model
either. On one link the right command reduces the lean at once, which is why the same selection balanced one link.

**Verdicts.** The brain on two links: **PARTIAL** (holds three times the floor on every seed; does not balance; n = 20,
placed start, disturbance 0.3). `refine` and `sent_accel`: **NULL** in this context (n = 8, a signal; both stay in the
code, off by default). §3.2 checks: the levers landed (the table's columns echo them); the consumer fired (the brain's
commands differ from zero, mean squared 6 to 13); the control is healthy (the base matches the n = 20 row); the
no-coupling arm shows the selection is reading the rule. **Re-use context** for `refine`: a selection whose cost
separates good plans from bad ones by a small margin. For `sent_accel`: a brain whose commands change faster than its
rule's inputs can follow, once something else no longer limits it.

**In the scene and the launcher.** `scenes/the_pendulum_cart2.tscn` with `scripts/pendulum_cart2_body.gd`, on a new
binding (`godot_host/src/PendulumCart2.*`, `PendulumCart2Node`) that steps the bench's own session. The launcher's
pendulum cart list has one entry per stage, as the operator asked: no command, the one-link regulator and the two
regulators (D0); random commands with the rule's error shown (D1); the brain and its no-coupling control (D2). The
scene draws both links, the brain's forecast of where they will be at the end of its look-ahead, and a chart of every
stretch against the no-command line. Keys 1 to 7 switch between the modes; `[P]` places, `[T]` taps both links
0.2 rad/s, `[G]` runs faster. Checks: every mode runs headless without a script error; the scene's trace hash equals
the bench's for the brain, the encoder regulator and random commands (seed 0, 4 000 ticks); the launcher loads. The
launcher's new rows were not clicked through. The two-link brain is not a bus module, so the inspector shows nothing
for it.

**Open, the operator's call: how the brain gets the longer view.** The measurement says the rule is good enough and
the look-ahead by search is not. Candidates, none built:

1. *A learned prediction of its own future error, added at the end of the look-ahead.* The brain already has the data:
   every fall gives, for each state on the way, how much error followed. A second rule, graded by its own error like
   the first, predicts that sum from the state; the plan's cost becomes the 16 ticks plus the prediction for where it
   ends. This is the "time until the fall" reading that §11.28 also asked for.
2. *The brain's own rule taken to its fixed point.* Near upright the learned rule is linear, so the command that
   minimises the summed error over an unbounded look-ahead can be computed from the rule's own weights, with no search.
   It is exact where the rule is linear and says nothing elsewhere.
3. *A better search of the same sum* (many more candidates, or a search that follows the cost downhill). The true-model
   rows suggest this is the weakest: a longer look-ahead got worse, not better.

### 12.4 Stage D3: the brain's longer view (2026-12-19; n = 20 seeds; operator's choice of §12.3's candidates; `IN_FLIGHT`)

The operator chose candidate 1 of §12.3: a learned prediction of the brain's own future error, added at the end of the
look-ahead. Everything below is off by default; with it off the stage D2 traces are unchanged (scene hash
`77b5d76c44fc6119` before and after). Table: `docs/plans-and-designs/data/pendulum_cart2_d3_value.tsv`, made by
`cpp_core/bench/pendulum_cart2_d3_value.sh`.

**An instrument first: the value handed over.** `--value_oracle`: the plan's cost gets, for the state the plan ends
in, the summed cost the true-model regulator would pay from there (`z' P z`). Everything else is the stage D2 brain:
its own learned rule, its own 400 random candidates. No brain has this number; it answers whether the idea is enough.

| The brain, with | Median stretch | Stretches reaching the 60 s cap | Last third of the life, worst to best seed |
|---|---|---|---|
| nothing after the look-ahead (stage D2, 16 ticks) | 1.50 s | 0 of 6 635 | 1.42 to 1.58 s |
| a look-ahead of 8 ticks and nothing after | 0.78 s | 0 | 0.74 to 0.80 s |
| **the value handed over, 8 ticks** | **60 s** | **151 of 219** | **57.8 to 60 s** |
| the same at a quarter of the weight | 19.2 s | 64 of 413 | 8.3 to 60 s |
| the value handed over, 4 ticks | 60 s | 127 of 219 | 10.6 to 60 s |
| the value handed over, 16 ticks | 3.9 s | 0 of 2 260 | 3.1 to 4.7 s |

- **The idea is enough, and the learned rule is good enough to balance two links.** With the right value of where the
  plan ends, the brain's own rule and its plain search hold both links for the full minute on every seed.
- **A shorter look-ahead is better once the value is right.** 16 ticks with the value gives 3.9 s, 8 ticks gives the
  cap. Sixteen ticks is eight commands to find by random candidates; four commands are found well enough. The search
  was a second limit hiding behind the first.

**The learned forms.** A second rule over the squares and products of the two leans, the two changes and the cart's
place and change (22 inputs, which can express the handed-over value exactly), learned by recursive least squares and
graded by its own error:

| The second rule is taught on | Median stretch | Reaching the cap | Last third, worst to best seed |
|---|---|---|---|
| what in fact followed each state (`--value`) | 0.38 s | 0 | 0.36 to 0.42 s |
| the same, with ten spreads of its own doubt added and slow forgetting | 0.76 s | 2 of 3 007 | 0.54 to 16.2 s |
| the brain's own best plan from the state (`--value_from 1`), 16 ticks | 1.34 s | 0 | 1.08 to 1.56 s |
| the same, 8 ticks | 0.66 s | 0 | 0.44 to 0.90 s |

- **Taught on what followed: worse in most lives, and the first real holds on learned rules alone in a few.** Plain, the
  plan is drawn to states the rule has never seen followed and the brain thrashes (mean squared command 97 against 13).
  Adding the rule's own uncertainty to its prediction stops that; two stretches then reach the cap and one seed's last
  third has a median of 16 s. At 8 seeds the same setting gave holds of 30 to 55 s in two lives. It does not last: the
  brain loses the hold and does not find it again.
- **Why it mostly fails, as far as measured:** what followed a state is what followed *under the brain's behaviour at
  the time*, which was falling. That prediction says how soon a state falls under bad behaviour, and the state the
  regulator deliberately makes (cart moving away, links folding) looks bad under it.
- **Taught on its own plans: no effect.** The value this learns adds nothing to the look-ahead it was taught from
  (8 ticks with it 0.66 s, without it 0.78 s).

**Verdicts.** A value at the end of the look-ahead: **WORKING as an instrument** (handed over from the true model;
n = 20). The second rule taught on what followed: **REGRESSION** in this context, with isolated holds (n = 20; on-policy
data from a falling brain; quadratic inputs). Taught on the brain's own plans: **NULL** in this context (n = 20). §3.2:
the levers landed (the table's columns), the consumer fired (the scene shows the value's share of the plan's cost; the
commands change), the baseline is the healthy stage D2 row, and the form can express the right answer, so the failure
is in the teaching. **Re-use context:** the same second rule taught in a way that reaches what follows under good
behaviour.

**Not yet tried, in the order I would try them.**

1. *The check that separates the form from the teaching:* fit the second rule directly to the handed-over value on the
   states the brain visits, and run the brain on the fit. If that balances, only the teaching is left.
2. *Teach it backwards through the brain's own rule over many states*, not only the one the brain is in: the cost of
   the best command from a state plus the rule's prediction for the next, swept until it settles. This is §12.3's
   candidate 2 reached by learning, and it is what the plan-taught form does too slowly, one state a tick.
3. *Teach it on what followed, but only from the brain's better stretches*, so the data is not all falls.

**In the launcher and the scene.** Three more entries (stage D3): the value handed over (it balances; this is the one
to watch), taught on what followed, and taught on the brain's own plans. Keys 8, 9 and 0 in the scene. All three run
headless without a script error; the launcher loads.

**Additional sensors (operator's question, 2026-12-19).** Measured with the reference regulator, start within 5° and
taps of 0.3 rad/s, 20 lives each (`pendulum_cart2_bench --row --controller lqr_gyro`):

| The regulator reads | Start within 5°: lives held | Taps of 0.3 rad/s: lives held | RMS command |
|---|---|---|---|
| the true state | 18 | 18 | 3.2 m/s² |
| the encoders' angles and the true rates (an ideal rate gyro on each link) | 18 | 18 | 3.3 |
| the encoders alone, rates by differencing | 13 | 12 | 7.1 |

- Nothing sensory limits the brain today: its search on the true model from the true state falls at the same 1.5 s
  (§12.3), and the encoders alone are enough for the regulator to hold a minute.
- A rate gyro on each link is the sensor that would pay later: it closes the whole gap between the encoders and the
  true state in what can be recovered and in the size of the commands. The row is an ideal gyro, so it is an upper
  bound. An accelerometer on a link mostly reads the link's own motion.
- A camera would not help the balance: the fast fall has a time constant of 4.7 ticks, and a camera adds latency and
  reads angles more coarsely than a 0.15° encoder. What it offers is an absolute angle with no power-on zero and a
  harder perception problem for the EPM (the plan's original P8).

### 12.5 Stage D4: a memory of what was done (2026-12-20; n = 20 seeds × 30 minutes of life; operator's design; `IN_FLIGHT`)

The operator's direction after §12.4: the brain should come to its recoveries by attempting them and remembering what
was followed by less error, held in a situation EPM the hypothesis generator can roll over; the gate is steady
improvement over the brain's life, and the mechanism must not be specific to pendulums. Built in
`cpp_core/include/ogma/body/PendulumCart2Recall.hpp`, off by default (`PendulumCart2BrainOptions.recall`); with it off
the stage D2 trace is unchanged (bench hash `5114e65e27f9e3e7`, scene hash `77b5d76c44fc6119`, before and after).
Curves and rows: `docs/plans-and-designs/data/pendulum_cart2_d4_recall.txt`, made by
`cpp_core/bench/pendulum_cart2_d4_recall.sh`. The bench now prints a learning curve (`--curve N`: stretches by when
they ended).

**What was built.**

- *Situations:* a real EPM (identity encoder, six inputs: the lower link's lean, the fold between the links, their
  rates, the cart's place and rate, each over its own spread during the random motion, frozen when the brain starts to
  act; baked nodes are spared from pruning, §11.7). It settles at 150 to 180 situations, nearly all baked; the busiest
  tenth hold about a quarter of the visits.
- *What was done:* per situation, a rule for the command as a function of where the state sits inside the situation,
  fitted to the commands sent there, each weighted by how much less error than usual followed it (the situation's own
  running mean and spread of what follows; what follows is the summed error to the end of the stretch, each later tick
  counted 0.98 times the one before).
- *How it is used:* the memory's proposal, rolled through the brain's own rule block by block, is one more candidate
  for the look-ahead. Its cost is its look-ahead error plus the difference, in that situation, between what followed
  ticks that used the memory and ticks that did not, less one spread over the root of its count.

**Result.**

| Arm | Median stretch, first 5 min | last 5 min | Seed means in the last 5 min, worst to best | Share of time in stretches of 5 s or more, last 5 min |
|---|---|---|---|---|
| The brain as built (stage D2) | 1.50 s | 1.48 s | 1.51 to 1.67 s | 0.000 |
| **The lever: own commands, weighted by what followed, as a candidate** | 1.34 s | 1.34 s | 1.33 to 1.52 s | 0.000 |
| Own commands, the proposal always sent, small adjustments | 1.28 s | 1.28 s | 1.25 to 1.42 s | 0.000 |
| *Instrument:* the reference regulator's commands remembered, the proposal always sent | 1.34 s | **4.60 s** | 4.10 to 12.3 s | **0.77** |
| *Instrument:* the same, the proposal as a candidate | 1.74 s | 2.28 s | 2.24 to 4.20 s | 0.19 |
| *Instrument:* the same, always sent, one situation (`recall_mie 100`) | 0.62 s | 0.62 s | 0.61 to 0.67 s | 0.000 |

- **The lever does not improve.** Flat for 30 minutes on every seed, a little under the brain as built. It landed and
  fired: 150+ situations with a rule, the proposal sent on about four ticks in ten, mean squared command 60 against 14.
- **The memory's form works, and gives exactly the curve asked for.** Filled with the right commands, stretches
  lengthen in every five-minute bin on every seed and are still lengthening at 30 minutes; three quarters of the time
  is then spent in stretches of five seconds or more, and one stretch reached the 60 s cap. The improvement comes from
  the EPM: as the links stay up longer the brain spends more time near upright, and the vocabulary grows there.
- **The situations are what does it.** With one situation the same instrument does nothing (0.62 s). One rule cannot
  fit the regulator's commands, which sit at the drive's limit over most of the states visited.
- **Two separate things fail in the lever.** *Where the commands come from:* weighting a tick's command by the error
  that followed over the next second does not pick out better commands (own commands, always sent: flat). What follows
  a tick is set mostly by where the state already was and by the fifty commands after it. *How the proposal is
  admitted:* even with the right commands in memory, admission as a candidate reaches only 2.28 s against 4.60 s,
  because the look-ahead's error counts against the regulator's first move and a tick-by-tick mix of two controllers
  gives neither a fair trial.

**Verdicts.** The situation memory with per-situation rules for the command: **WORKING as a form** (instrument;
n = 20). The lever as specified (commands weighted by what followed each tick; admission as a look-ahead candidate):
**NULL** in this context (n = 20; credit by tick over a one-second span; admission tick by tick). §3.2: not a tautology
(the instrument arm differs only in which commands are remembered), the path is live (rules, use share, effort), the
baseline is healthy, the consumer fired. One situation: **NULL**, which is the control that the EPM earns its place.
**Re-use context:** the same memory with credit given to a whole attempt and not to a tick.

**What this points to.** The unit of credit is wrong, and it is the unit the operator named: an attempt at a recovery.
A tick cannot be graded; a stretch can. The next lever, in the order I would try it:

1. *Adjust the memory for a whole stretch and keep what did better.* Each stretch runs with a small adjustment to the
   rules of the situations it visits; the stretch's own summed error, against the usual, says whether the adjustment
   is kept. The proposal is sent throughout the stretch, so the trial is fair. This is the many-draws search of §11.25
   on the memory's weights.
2. *Admit the memory by the stretch, not the tick:* a stretch is either the memory's or the look-ahead's, chosen by what
   stretches of each have been followed by.
3. *Let the links fall all the way during the watching phase* (operator, 2026-12-20), once the prediction rule also has
   situations; see below.

**The rule with no command (operator's question, 2026-12-20).** The rule's one-tick error with learning frozen after
the random motion: 0.131° while the brain acts, 0.129° on falls with the cart held still (`--freeze --still`, n = 20).
The random motion teaches the no-command case, because the rule is a part from the angles and rates plus a part
proportional to the cart's acceleration, and every sample teaches both. What the brain never sees is the tumble and the
settle to hanging: a hand re-places the links at 60°. §12.2 found no single rule of this form predicts the tumble, so
that data wants per-situation rules.

**In the launcher and the scene.** Two more entries (stage D4): the memory filled by the reference regulator (the one
that improves; watch the chart of stretches rise) and the brain with its own memory. Keys minus and equals in the scene.
Both run headless without a script error; the launcher loads.

### 12.6 Stage D5: credit by the stretch (2026-12-20; n = 20 seeds × 30 minutes of life; `NULL` in this context)

§12.5 pointed at the unit of credit. Here an attempt is graded whole (`PendulumCart2BrainOptions.recall_credit = 1`,
off by default; with it off the stage D2 and D4 rows are unchanged: bench hash `5114e65e27f9e3e7`, scene hash
`77b5d76c44fc6119`, the D4 lever's first bin 1 092 stretches at 1.36 s before and after). Curves:
`docs/plans-and-designs/data/pendulum_cart2_d5_stretch.txt`, made by `cpp_core/bench/pendulum_cart2_d5_stretch.sh`.

**What was built.** A situation's rule starts as a plain fit to what the look-ahead did there; once it has one, the
memory's proposal is always sent in that situation, so an attempt is the memory's own. Attempts come in pairs: before a
pair every rule gets one adjustment (a draw sized by what the rule leaves unexplained, over the spread of each input);
the first attempt runs with it added, the second with it subtracted. An attempt's worth is its summed error from the
placing on (each later tick counted 0.999 times the one before). After the pair, every rule used in both attempts
moves toward the side followed by less error, by `recall_step` times the difference over the running spread of such
differences.

**Two faults in the grading, found and fixed before the rows below.** As first built an attempt's worth took "the
error at the fall goes on" from that fall's own last tick. That term was a thousand times the tick's error and varied
mostly with how fast and how far a link had swung at the last tick, so attempts were graded on how tidily they fell
(spread of pair differences 500 to 900). First the rate part was dropped from it; then every fall was charged the
brain's own running mean of the pose error at a fall. The spread of pair differences is then about 10, and it follows
when the links fell. The same change to the tick credit of §12.5 (pose only) left its curve where it was (1.34 to
1.38 s).

**Result.**

| `recall_step` | Median stretch, first 5 min | last 5 min | Seed means in the last 5 min, worst to best |
|---|---|---|---|
| 0 (the rules never move: the memory imitating the look-ahead) | 1.12 s | 1.17 s | 1.12 to 1.26 s |
| 0.03 | 1.10 s | 1.18 s | 1.15 to 1.26 s |
| 0.3 | 1.08 s | 0.92 s | 0.87 to 1.04 s |
| −0.3 (the wrong sign: a control) | 1.02 s | 0.80 s | 0.75 to 0.92 s |

- **A step large enough to see makes the brain worse, steadily, on every seed.**
- **So does the wrong sign, by a little more.** Most of the decline is the rules walking at random: about 900 pairs,
  each moving 200 or so weights on one noisy difference. The right sign ends 0.12 s above the wrong sign, so the pairs
  do carry the direction; the signal is real and small.
- **A step small enough not to wander shows nothing in 30 minutes.** From the two arms at ±0.3, the gain at 0.03 would
  be a few thousandths of a second per half hour. That is not the loud effect this project asks of a capability (§3.3
  of the working rules).

**Verdict.** Adjusting the memory's rules by pairs of real attempts: **NULL** in this context (n = 20; every rule of
every situation adjusted at once; one real pair per three seconds of life). §3.2: the move is live (99% of pairs moved
a rule), the sign is right (the wrong-sign control is worse), the baseline (`step 0`) is healthy. **Re-use context:**
far fewer weights adjusted per pair (one situation at a time, the busiest first), or far more attempts per second of
life.

**What this points to.** Real attempts are too few and too noisy to search with. The brain has something that makes
attempts cheap: its own rule, which predicts the links well for a few tenths of a second near upright (§12.2). The
next lever is the one the operator first described, the hypothesis generator rolling over the memory:

1. *Attempts in imagination.* The look-ahead's candidates are no longer random command sequences but the memory's own
   rules with adjustments, rolled through the prediction rule for as long as the rule can be trusted (its own error
   says how long). Hundreds of adjusted attempts are graded per tick, with no noise between them, and the rules move
   toward what the imagined attempts favoured. The real attempt then confirms or contradicts it by its own error.
2. *One situation at a time* for the real pairs, as the re-use context says.

**In the launcher and the scene.** One more entry (stage D5), run headless without a script error.

### 12.7 Stage D6: attempts in imagination (2026-12-20; n = 20 seeds × 30 and 90 minutes of life; `WORKING`)

§12.6 found real attempts too few and too noisy to search with. Here the attempts are rolled through the brain's own
prediction rule (`PendulumCart2BrainOptions.recall_credit = 2`, off by default; with it off the bench hash
`5114e65e27f9e3e7` and the scene hash `77b5d76c44fc6119` are unchanged). Curves and per-seed lines:
`docs/plans-and-designs/data/pendulum_cart2_d6_imagine.txt`, made by `cpp_core/bench/pendulum_cart2_d6_imagine.sh`.

**What was built.** A situation's rule starts as a plain fit to what the look-ahead did there, as at stage D5; once it
has one, the memory drives in that situation and the look-ahead of random command sequences is not run. On each such
tick the brain imagines the memory driving from the present state for `recall_imagine_ticks` ticks (50, one second):
once as it is, then in 50 pairs, the present situation's rule with an adjustment added and with it subtracted, every
other situation's rule as it is. An adjustment is a draw sized by what the rule leaves unexplained over the spread of
each input. The adjustments are averaged, each weighted by how much less summed error its imagined attempt held than
the others, over the spread of those sums. The command sent is the adjusted rule's, and the rule moves toward the
average by `recall_step` (0.3). The error is the brain's own tick error, summed, with nothing added after the last
imagined tick. Nothing reads the rig.

**Result** (median stretch by when the stretch ended; seed means worst to best in the last bin).

| Arm | first 5 min | last 5 min of 30 | Seed means, last 5 min | Share of time in stretches of 5 s or more, last 5 min |
|---|---|---|---|---|
| Imagining 1 s ahead, rules move | 1.46 s | 2.14 s | 1.93 to 3.02 s | 0.09 |
| The same, rules never move (`recall_step 0`; the favoured adjustment is still sent) | 1.30 s | 1.42 s | 1.38 to 1.67 s | 0.00 |
| The same, wrong sign (`recall_step −0.3`) | 0.82 s | 0.86 s | 0.72 to 1.02 s | 0.00 |
| Imagining 0.3 s ahead (16 ticks, the look-ahead's length) | 1.42 s | 1.42 s | 1.48 to 1.61 s | 0.00 |

The main arm over 90 minutes of life, in ten-minute bins: median 1.58, 1.96, 2.12, 2.34, 2.52, 2.68, 2.78, 2.84,
3.06 s; worst seed's mean 1.57 rising to 2.90 s; share of time in stretches of 5 s or more 0.01 rising to 0.42; longest
stretch 23.5 s; none reaches the 60 s cap. Mean squared command 34 (the stage D2 brain: 14; the stage D4 lever: 60).

- **The stretches lengthen in every bin and on every seed,** and the curve has not flattened at 90 minutes.
- **The gain is held in the memory.** With the rules held still the curve is flat at the look-ahead's level; the
  rise is the rules' accumulated moves, not planning done afresh each tick.
- **The direction is the imagined attempts'.** Reversing the sign of the move drops the brain below the look-ahead.
- **The length imagined matters.** At the look-ahead's own 0.3 s nothing accumulates, which agrees with §12.4: what
  is missing is what follows the look-ahead, and a rule for the command can be rolled further than a list of commands
  can be searched. At 2 s (n = 8, 16 minutes) the rise is slower (1.30 to 1.42 s).
- **The imagined second is a poor forecast and still a useful grade.** Over stretches that lasted the second, the
  brain imagined a summed error with median 14 to 18 across seeds where those ticks then held 5 to 6: the imagined
  attempt falls more often than the real one. The comparison between adjustments survives that; the absolute number
  does not, and it is the first thing to look at if the curve stalls.

At n = 8 over 16 minutes: `recall_step 1` gives 1.44 to 1.82 s, adjustments a third the size 1.42 to 1.68 s (the
default: 1.46 to 1.94 s).

**Verdict.** **WORKING** (n = 20 seeds, one arm repeated at 90 minutes; controls for sign, for the memory, and for the
imagined length). §3.2: the lever is live (imagined on about nine acting ticks in ten; about 170 situations with a rule at
90 minutes), the baseline is healthy (the look-ahead's 1.5 s), the wrong sign is worse. Short of a finding: the hand's
placings and the disturbance are the only variation between lives, and no perturbation test has been run. It is also
far from the instruments: the memory filled by the reference regulator reached 4.6 s in 30 minutes (§12.5), and the
value handed over held 60 s (§12.4).

**Open, in the order they would be taken.**
1. *How far the curve goes.* **Run 2026-12-20: four hours of life, 16 seeds**
   (`data/pendulum_cart2_d6_imagine_4h.txt`). Median stretch per half hour: 1.84, 2.52, 2.88, 3.24, 3.76, 4.06,
   4.28, 4.34 s. It rises in every bin and on every seed (worst seed's mean 1.90 → 4.27 s, best 2.20 → 9.54 s), and
   the share of time spent in stretches of 5 s or more goes from 0.05 to 0.70. One stretch in 60 628 reached the
   60 s cap; the links are up 0.91 of the time. The rise slows in the last hour (+0.30, +0.22, +0.06 s per half
   hour), so at this setting the curve is bending toward a level near 4.5 s rather than toward the cap. What sets
   that level is open: items 2 and 3 are the candidates, and the vocabulary's resolution is a third.
2. *Why the imagined second overestimates the error.* **Answered at §12.8 (2026-12-21):** runaway attempts beyond
   the brain's experience, and an imagined memory that acted at half the real one's rate. Correcting the second lifts
   the learning rate; correcting the first does not.
3. *The watching phase:* letting the links fall all the way during the random motion, with prediction rules per
   situation (the operator's suggestion at §12.5), so the imagined attempts are accurate further from upright.
4. *A perturbation test:* a tap mid-stretch, and a change of the rig (a heavier upper link) mid-life.

**In the launcher and the scene.** One more entry (stage D6, `d6_imagined_attempts`), run headless without a script
error.

### 12.8 Stage D7: what the imagined attempts get wrong, and two corrections (2026-12-21; `WORKING` for one, `REGRESSION` for the other)

**The question** (open item 2 of §12.7). The imagined second held about three times the error the same ticks then
held, by a diagnostic that only counted stretches lasting the whole second. Is the imagination wrong, where, and does
correcting it lift the rate of improvement or the level the four-hour curve bends toward (about 4.5 s)?

**The instrument** (`imagine_probe`, `--imagine_probe N`; nothing feeds back, and the trace hash is the same with it
on: `304a27ff240fc1aa`, 8 seeds × 960 s). On every Nth acting tick the brain keeps the attempt it favoured, tick by
tick, and grades it against what then happened: the tick error and each link's angle, k ticks ahead, for probes whose
stretch was still going at k, and separately the imagined error for probes whose stretch had ended by k. Two more
readings ride along: the same attempt with the memory's command renewed every tick, and the brain's prediction rule
replayed over the commands that were in fact sent.

**What it showed** (stage D6 unchanged, 8 seeds × 960 s, 46 088 probes):

| ticks ahead | stretch still going | real tick error | imagined tick error | lower link, mean miss | imagined past 45°, still going | imagined past 45°, stretch ended |
|---|---|---|---|---|---|---|
| 1 | 45 596 | 0.108 | 0.108 | 0.15° | 0.000 | 0.98 |
| 10 | 41 198 | 0.124 | 0.128 | 1.5° | 0.002 | 0.97 |
| 20 | 36 082 | 0.142 | 0.189 | 3.5° | 0.011 | 0.96 |
| 30 | 30 966 | 0.163 | 0.651 | 6.6° | 0.035 | 0.95 |
| 50 | 20 838 | 0.208 | 21.3 | 20.7° | 0.135 | 0.87 |

1. **Imagined and real error agree for about 15 ticks (0.3 s).** Beyond that the imagined mean leaves the real one,
   reaching a hundred times it at 50 ticks, while only one imagined attempt in seven has a link past 45°. The mean is
   carried by a minority of attempts that run into states the brain has never read, where the prediction rule's
   output is clamped at a radian a tick and each tick's rate term scores about 60 against a usual 0.1.
2. **The imagination is a good judge of falls.** Where the stretch ended within the second, nine imagined attempts in
   ten had a link past 45° by then.
3. **The imagined memory acted at half the real one's rate.** It renewed its command every second tick (the block the
   look-ahead's plans are built in); on the rig the memory chooses every tick. Renewed every tick, the imagined sum
   over the same ticks halves (36.2 against 75.6; real 5.4).
4. **More than half of the remaining miss is the rig's disturbance.** With no disturbance the lower link's miss at 50
   ticks is 7.5° (20.7° with it), the real sum 1.8.
5. The rule replayed over the sent commands diverges sooner than the imagined attempt (lower link 25° at 25 ticks).
   That is the expected behaviour of an unstable body driven without feedback, and says nothing against the rule.

**Two corrections, each off by default** (lever-off hash `5114e65e27f9e3e7` unchanged; scene `77b5d76c44fc6119`):

- `recall_imagine_block = 1` (`--imagine_block 1`): the imagined memory renews its command every tick.
- `recall_imagine_edge` (`--imagine_edge 1`): an imagined attempt ends where the brain's experience ends. Once an
  imagined link leans further than any lean the brain has ever read, the rule is rolled no further and that tick's
  error is taken to go on for the ticks that remain, as it is when a real stretch ends.

**Results.** 8 seeds × 960 s (median stretch, first → last 5 minutes; sums per probe over the same ticks):

| arm | median first → last (s) | imagined sum | real sum | effort |
|---|---|---|---|---|
| as before | 1.46 → 1.94 | 75.6 | 5.4 | 25.7 |
| every tick | 1.56 → 2.02 | 35.4 | 6.0 | 39.4 |
| edge | 1.40 → 1.72 | 6.9 | 3.3 | 28.6 |
| both | 1.44 → 1.84 | 6.3 | 3.6 | 40.3 |

20 seeds × 90 minutes of life (ten-minute bins; the first row is §12.7's run):

| arm | median by bin (s) | last bin: mean, worst and best seed mean (s) | share of time in ≥ 5 s stretches, last bin | effort |
|---|---|---|---|---|
| as before | 1.58, 1.96, 2.12, 2.34, 2.52, 2.68, 2.78, 2.84, 3.06 | 3.75, 2.90, 4.53 | 0.42 | 33.8 |
| every tick | 1.66, 2.04, 2.32, 2.64, 2.98, 3.50, 3.82, 4.32, 4.76 | 6.41, 3.51, 11.70 | 0.75 | 63.2 |
| edge | 1.44, 1.78, 2.00, 2.14, 2.28, 2.47, 2.46, 2.66, 2.76 | 3.39, 2.76, 4.67 | 0.36 | 31.8 |
| both | 1.54, 1.94, 2.14, 2.38, 2.56, 2.74, 3.04, 3.32, 3.64 | 4.67, 3.78, 7.39 | 0.59 | 59.5 |

**Verdicts.**

- **Every tick: WORKING** (n = 20, 90 minutes, one run). It reaches at 90 minutes what stage D6 reached at four hours,
  and its gains per bin hold up (+0.34, +0.52, +0.32, +0.50, +0.44 s over the last five) where D6's were shrinking.
  Every seed's mean in the last bin is above D6's worst. The cost is cart effort, about twice D6's. Short of a finding
  for the same reasons as §12.7. Not yet known: where this curve bends (a four-hour life).
- **Edge: REGRESSION, mild, in this context** (2.76 s against 3.06 s at 90 minutes; with every tick, 3.64 s against
  4.76 s). It does what it was built for: the imagined sum is 1.4 times the real one at 90 minutes (5.4 against 4.0),
  from 14 times. And the brain holds the links more quietly while it holds them (real tick error 0.08 against 0.12).
  But the stretches are shorter. The reading: the unbounded score of a runaway attempt was acting as a very heavy
  price on any adjustment that leads toward a fall, and that price did more for the length of a stretch than an
  accurate sum does. *Re-use context:* a task graded on the error held rather than on survival; or with the price of
  an ending learned from what endings cost (the hand's reset, the time lost) in place of the tick error held.
- **The premise is corrected.** The overestimate was real, and is now explained, but it was not what held the
  learning rate down. An accurate forecast and a useful one came apart here.

**Four hours of the every-tick arm** (2026-12-21; 16 seeds; `data/pendulum_cart2_d7_every_tick_4h.txt`). Median
stretch per half hour: 1.92, 2.88, 4.14, 5.38, 6.82, 7.88, 9.04, 9.54 s (stage D6: 1.84 … 4.34 s). Mean 2.22 → 14.14 s;
worst seed's mean 1.97 → 5.71 s, best 2.42 → 21.90 s; the share of time in stretches of 5 s or more reaches 0.94; 111
stretches of 39 813 reached the 60 s cap (D6: one); the links are up 0.94 of the time. It rises in every bin; the
gain in the last half hour is the smallest (+0.50 s after +1.06 and +1.16), and the worst seed's mean has been level
for three bins, so a bend may be starting. Effort 83.6, two and a half times D6's. The memory holds about 262
situations (D6: about 178), and the cost of a tick grows with that count (about 0.7 s of wall time per second of life
at 122 situations on a busy machine), which is what slows a long run in the scene.

**The cost of a tick brought down, every number unchanged** (2026-12-22). Two changes: the nearest-situation search
in the imagined attempts starts from the situation the last imagined state was nearest to and drops a candidate as
soon as its distance so far exceeds the best (the same answer as a full search, the earliest of equals included);
and the imagined attempts of a tick can be spread over threads (`imagine_threads`, `--imagine_threads N`; the draws
are made beforehand in the same order). The scene's host uses up to 8 threads; the bench leaves it off, since it runs
one seed per core. Trace hashes unchanged: lever off `5114e65e27f9e3e7`, stage D6 `304a27ff240fc1aa`, every tick
`4c5cb377da488e86`, both corrections `6825951d63c25180`, and the scene's three. One seed, 600 s of life, every tick,
on an idle machine: 113 s of wall time on one thread, 29 s on eight (hash `297b9d12728bc83b` both ways).

**Open after this stage.** (1) Whether the four-hour curve bends: a longer life. (2) The effort: twice
D6's; whether an effort term belongs in the tick error. (3) The watching phase and (4) the perturbation test, carried
from §12.7.

**In the launcher and the scene.** One more entry (stage D7, `d7_imagined_every_tick`; host recall kind 5), run
headless without a script error. Data: `data/pendulum_cart2_d7_imagination_probe.txt`; script:
`cpp_core/bench/pendulum_cart2_d7_imagination_probe.sh`.

### 12.9 Stage D8: the perturbation test, and old brains against new ones (2026-12-22; `IN_FLIGHT`)

**The questions.** (1) The (d) test that §12.7 and §12.8 left open: change the world under a brain that has learned
to hold the links, and read whether it re-learns. (2) The operator's second endpoint: take the brains that did best
over four hours, save them, and resume them on a changed rig. Does a stable, performant brain adapt to something
new, compared with a newborn brain that has known the change from its first tick?

**The instrument: a brain in a file.** `PendulumCart2Brain::save` / `load` write and read everything the brain has
learned and every running number: the prediction rule and its certainty, the cart rule, the furthest leans read,
the random generator, the situation EPM (its own snapshot), and every situation's rule in the order the run holds
them. Options are not in the file; they are the loading brain's. Bench: `--save DIR` writes `brain_<seed>.bin` at the
end of each life, `--resume DIR` starts each seed from its file with no random commands first and in a world drawn
anew (the disturbance, the hand and the taps use seed + 5000), `--seed_list a,b,c` picks seeds, and
`--mass_share`, `--length2`, `--viscous` change the rig. Check that the file holds everything
(`--through_file_at S`: mid-life the brain is written out and a brain built anew is read back in): the trace hash is
that of the uninterrupted life in all four kinds tried.

| brain | life | hash, uninterrupted | hash, through a file |
|---|---|---|---|
| stage D2 (no memory) | 8 seeds × 240 s | `5114e65e27f9e3e7` | `5114e65e27f9e3e7` |
| with the second rule (§12.4) | 8 × 300 s | `b0ac479f9e89fef1` | `b0ac479f9e89fef1` |
| stage D5 (credit by the stretch) | 8 × 400 s | `c6c6283126326c11` | `c6c6283126326c11` |
| stage D7 (every tick) | 8 × 960 s | `4c5cb377da488e86` | `4c5cb377da488e86` |

A file is read on the kind of machine that wrote it (the bytes are the memory's own).

**Sizing the changes** (a signal, used only to choose sizes: 16 stage D7 brains of 30 minutes, resumed for 300 s;
the ceiling is the regulator built from the true changed model, on the encoders, 8 seeds × 600 s). A change is
usable if the ceiling still holds the links and the brain feels it.

| change | ceiling: mean stretch (s), reaching the 60 s cap | resumed brains: median stretch, last 100 s (s) | one-tick rule error (deg) |
|---|---|---|---|
| none | 59.4, 79 of 80 | 2.69 | 0.110 |
| upper weight 65% of the two (from 50%) | 60.0, 80 of 80 | 2.98 | |
| upper weight 75% | 60.0, 80 of 80 | 2.30 | |
| **upper weight 85%** | 49.7, 71 of 93 | **0.66** | 0.179 |
| upper weight 30% | 58.9, 78 of 80 | 2.25 | 0.112 |
| upper link 20 cm (from 30) | 60.0, 80 of 80 | 4.56 | 0.114 |
| upper link 45 cm | 48.8, 59 of 94 | 2.10 | |
| upper link 60 cm | 18.4, 11 of 255 | 1.92 | 0.114 |
| **disturbance 0.45** (from 0.3) | 34.5, 37 of 134 | **1.86** | 0.127 |
| disturbance 0.6 | 6.0, none | 1.44 | |
| tap of 0.2 rad/s on both links every 2 s | 59.2, 78 of 80 | 2.62 | 0.112 |
| **tap of 0.3 rad/s every 5 s** | 53.1, 71 of 86 | 2.62 | 0.109 |
| tap of 0.5 rad/s every 10 s | 20.0, 6 of 233 | 2.66 | 0.109 |
| tap of 0.5 or 1.0 rad/s every 2 s | 4.6 and 2.3, none | 2.46, 2.34 | |

Two things to note. A shorter upper link and a slightly heavier upper weight make the task easier, and the brains
do better at once. And the taps cannot bite on brains whose stretches last 2.6 s; they are sized for the four-hour
brains, whose stretches last 10 to 20 s. Chosen: **upper weight 85%** (the rig's own motion changes),
**disturbance 0.45** (the same rig, rougher), **a tap of 0.3 rad/s every 5 s** (the same rig, sudden events).

**The design.** One stage D7 life of four hours on the rig as it was, 16 seeds, the life of §12.8 (same seeds, same
length, so the same trace), every brain saved at the end. Then, per change: the 16 saved brains resumed on the
changed rig for two hours (*old brains*), and 16 newborn brains living four hours on the changed rig from their first
tick (*new brains*). The control is the 16 saved brains resumed on the unchanged rig. All 16 are resumed, so the
three best are read against the rest and not only against the newborns; "best" is the mean stretch over the last
half hour of the four.

**A prediction, written before the runs.** The prediction rule is plain least squares with no forgetting: after
720 000 ticks a new reading moves it by about one part in 720 000. On the heavier upper weight an old brain's rule
should therefore stay wrong for hours while a newborn's is right within a minute, and the old brains should recover
slowly or not at all, possibly ending below the newborns. On the two changes that leave the rig's motion alone the
old brains' rule stays right, and they should keep most of their lead. The memory's rules have no such stiffness
(imagined attempts move them every tick by the same step whatever their age).

**Old brains, first results (2026-12-23; 16 saved four-hour brains resumed for two hours; all
newborn brains are still to run).** The four-hour life reproduced §12.8's exactly (hash `8f8c6d778c387f16`,
111 capped). The three best seeds by mean stretch over its last half hour are 6, 10 and 14 (21.9, 21.7, 21.1 s; the
16 together 14.1 s, the worst 5.7 s).

| resumed on | median stretch, first quarter hour (s) | last quarter hour (s) | mean, last quarter hour (s) | best three, mean, last quarter hour (s) | rule error (deg) |
|---|---|---|---|---|---|
| the unchanged rig | 9.08 | 8.74 | 14.59 | 20.1, 28.7, 28.9 | 0.108 |
| upper weight 85% | 0.56 | 0.70 | 0.76 | 0.75, 0.76, 0.80 | 0.154 |
| a tap of 0.3 rad/s every 5 s | 6.32 | 6.42 | 9.19 | 9.7, 7.3, 15.6 | 0.113 |
| disturbance 0.45 | 2.72 | 3.08 | 3.95 | 4.3, 3.7, 5.5 | 0.128 |

- **The unchanged rig.** The brains carry on at the level they left, in a world drawn anew, so the file and the
  resume are sound. They also do not improve over the two hours; §13.2 takes that up.
- **The heavier upper weight.** Every brain collapses to about half a second, the best three with the rest, and
  gains a tenth of a second in two hours (with no command this rig falls in 0.34 s, the old one in 0.50 s;
  8 seeds × 120 s). The prediction rule's error stays half as large again as on the old rig.
  This is the direction predicted; whether it is *worse than a newborn* waits for the newborn brains.
- **Taps.** Stretches shorten by about a third at once and do not move after that, up or down, over two hours.
  The brains keep most of their level and learn nothing about the taps. Seed 10, one of the best three, declines
  (16.6 s to 7.3 s); the other fifteen are level.
- **The rougher disturbance.** Stretches fall to about a third of the unchanged rig's at once (median 2.72 s), and
  this is the one change the old brains then learn on: the median rises to 3.08 s and the mean from 3.42 to 3.95 s
  over the two hours, in 13 of the 16 seeds, with no stretch reaching the 60 s cap. The best three are in the upper
  half and no more (seed 14 is the best of the 16 at 5.5 s; seed 10 declines again, 4.6 to 3.7 s). Thirty-minute
  brains resumed on this rig in the sizing table gave a median of 1.86 s, so four hours on the old rig is worth
  about a second here; the comparison with brains born on this rig waits for the four-hour newborns.
- **Read together.** A change to how hard the rig is shaken is learned on; a sudden event every 5 s is survived and
  not learned; a change to the rig's own motion is neither. What a brain was best at on the old rig says little
  about how it does on a changed one: the best three lead only on the unchanged rig.

**The newborn brains on the heavier upper weight (2026-12-24; 16 newborn brains, four hours on the changed rig from
their first tick; hash `7477a6d3c29a8752`; the taps and the rougher disturbance are still running).**

| half hour of life on the heavier weight | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| newborn brains, median stretch (s) | 1.14 | 1.66 | 1.96 | 2.02 | 2.00 | 1.94 | 1.88 | 1.80 |
| newborn brains, mean stretch, worst to best seed (s) | 1.00 to 1.46 | 1.64 to 2.11 | 1.95 to 2.73 | 1.97 to 2.78 | 1.88 to 2.86 | 2.09 to 2.97 | 1.88 to 2.92 | 1.80 to 2.51 |
| old brains, median stretch (s; two hours only; the mean of each pair of quarter-hour medians) | 0.58 | 0.63 | 0.67 | 0.70 | | | | |

- **An old brain is far worse than a newborn on the changed rig, on every seed.** After two hours on the heavier
  weight the old brains' median stretch is 0.70 s and the newborns' is 2.0 s; the best old seed (mean 0.85 s) is
  below the worst newborn seed in its first half hour (1.00 s). Four hours of skill on the old rig is a cost of
  1.3 s here and not a help. The prediction of this section is confirmed, and it is loud.
- **The three best old brains are not special:** 0.75, 0.76 and 0.80 s, inside the range of the other thirteen.
- **The newborns stop improving after two hours and then lose a little** (median 2.02 s in the fourth half hour,
  1.80 s in the eighth; the mean is lower in the eighth than in the fourth in 14 of 16 seeds). No stretch reaches the cap. On the rig with
  equal weights the same brain was at 5.4 s after two hours and still rising. So this rig is harder for the brain at
  any age, and the brain's learning stops early on it; that is E3's question on a second rig.
- The rule's one-tick error ends at 0.128° for the newborns and 0.154° for the old brains: the old rule is the
  worse of the two after two hours of new readings, as predicted, but the gap in the rule is small beside the gap
  in the stretches. What carries the rest is the second renew probe's question (§13.1).
- Verdict for the heavier weight: **an old brain does not adapt to a change in the rig's own motion, and is
  worse than starting again** (signal: n = 16 fixed seeds, one size of change, loud). Re-use context: this is the
  brain with no forgetting anywhere; the verdict is about that brain.

**The newborn brains under taps (2026-12-24; 16 newborn brains, four hours with a 0.3 rad/s tap on both links every
5 s from their first tick; 5 stretches reached the cap).**

| half hour | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| newborn brains under taps, median stretch (s) | 1.94 | 2.98 | 4.00 | 5.28 | 6.04 | 6.30 | 6.52 | 6.96 |
| mean stretch (s) | 2.23 | 3.54 | 4.63 | 5.78 | 7.32 | 8.47 | 9.24 | 9.86 |

The old brains under the same taps sat at a median of 6.3 to 6.4 s (mean 9.0 to 9.3 s) for two hours, level.

- **Under taps an old brain and a newborn end in the same place: a tie.** After four hours a brain raised under taps
  is at 6.96 s (mean 9.9 s); a brain raised without them and then tapped is at 6.4 s (mean 9.2 s) from its first
  quarter hour. Nothing the old brain learned is lost, and it has what the newborn needs three hours to reach.
- **The newborn's curve is the unchanged rig's curve until its stretches reach the first tap.** A tap comes 5 s
  into a stretch, so a brain that holds for less never meets one: through the fourth half hour the two curves agree
  (1.94, 2.98, 4.00, 5.28 s here; 1.92, 2.88, 4.14, 5.38 s in §12.8). From there the unchanged rig goes on to 9.5 s
  and the tapped one bends to 7.0 s. A newborn under taps therefore has about two hours of tapped experience, not
  four, and what it shows is a slower rise past the tap, not a learned way of taking it.
- The newborns are still rising slowly at four hours (6.52 to 6.96 s over the last half hour), where the old brains
  at hours five and six are level. That is the question of §13.2 (where learning stops), not a difference in kind.
- For the lever of §13.1: under taps starting again would be a loss of about three hours. The rule's error there
  (0.113° old, 0.112° newborn) is the same for both, which is the reading the lever should stay quiet on.

**The newborn brains under the rougher push (2026-12-24; 16 newborn brains, four hours at disturbance 0.45, run on
the second machine, hash `1c295bcc857ac690`; no stretch reached the cap).**

| half hour | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| newborn brains, median stretch (s) | 1.58 | 2.04 | 2.38 | 2.78 | 3.12 | 3.30 | 3.60 | 3.76 |
| mean stretch (s) | 1.76 | 2.33 | 2.79 | 3.31 | 3.83 | 4.15 | 4.46 | 4.82 |
| old brains, median, same time since the change (mean of two quarter hours) | 2.65 | 2.74 | 2.88 | 3.08 | | | | |

- **The old brain starts ahead and learns more slowly.** From its first quarter hour under the rougher push an old
  brain holds what a newborn needs about two hours to reach, and it is still ahead at two hours (3.08 against
  2.78 s). Its gain over those two hours is 0.4 s where the newborn's over the same span is 1.2 s, so on these
  slopes the newborn passes it at about three hours; that crossing is an extrapolation, the old brains were run for
  two hours. **PARTIAL:** adapts, at about a third of a newborn's pace, from a large head start.
- Both are still rising at the end of their runs. The rule's error ends at 0.123° (newborn) and 0.128° (old).

**D8 read together (signals, n = 16 fixed seeds, one size of each change):**

| change | old brain against a newborn on the changed rig | what the old brain should do |
|---|---|---|
| the rig's own motion (heavier upper weight) | far worse, on every seed, and not recovering | start again |
| a tap every 5 s | a tie; the old brain has at once what a newborn needs three hours for | keep everything |
| a rougher random push | ahead for about three hours, learning at a third of the pace | keep everything, learn faster |

The secondary endpoint, the three best brains against the rest: on no changed rig are the best brains on the old rig
better than the others (§12.9 above). Skill on the old rig does not predict adaptation.

## 13. What the cart should still tell us before the microduck (operator's direction, 2026-12-23)

The microduck is the next platform, and it is where this brain will be compared with reinforcement learning (RL)
trained in simulation, the method behind today's best low-level robot control. A run on the duck costs far more
than a run on the cart and has many more ways to mislead. This section lists what is cheap to learn on the cart and
expensive to learn on the duck, in the order it will be done. Each item names the question, why the duck needs the
answer, the experiment, and what the answer decides. Items are levers or instruments under the rules of this plan:
one at a time, off by default, 16 or more seeds, a truth reading before a lever.

**Where the cart brain stands** (two links, stage D7, 16 seeds): a median stretch of 9.5 s after four hours of life,
rising in every half hour; a regulator given the true model holds 60 s. The brain has one motor, starts each
attempt within 2° of upright, and has only ever lived on one rig.

| # | Question | Why the duck needs it | State |
|---|---|---|---|
| E1 | Does a brain that has learned one rig adapt when the rig changes? | The claim against a frozen RL policy is learning on the body | running (§12.9) |
| E2 | Which part of an old brain holds it back on a changed rig? | Decides what must be able to forget | read (§13.1): the rule's stiffness, a little; the old memory helps |
| E3 | Where does learning stop on an unchanged rig, and what stops it? | "Steady improvement" has to hold for days on a robot | next |
| E4 | Do varied starts teach recovery? | The duck is never placed within 2° of anything | planned |
| E5 | How does choosing a command scale from one motor to several? | The duck has 14 joints | planned; the largest unknown |
| E6 | What does standard RL reach on this same rig? | The comparison the duck is for, at a hundredth of the cost | needs an operator decision |
| E7 | Can the brain see a fall coming, and how early? | A robot that steps off in time can run without a tether | planned, instrument |
| E8 | What in the brain's code is specific to this rig? | A port, not a rewrite | planned, a reading of the code |
| E9 | Can many lives feed one brain? | RL's lead is the amount of experience | design only |
| E10 | Can the brain raise the links from hanging and hold them? | A plan of seconds with a move away first; life with no hand | proposed (§13.9), after E4 and E8 |

### 13.1 E1 and E2: adapting, and what holds an old brain back

E1 is stage D8. Its early reading (old brains only; the newborn brains have not run) is in §12.9: on the heavier
upper weight the old brains drop to 0.6 s and gain a tenth of a second in two hours; under taps they drop by a third
and stay there; on their own rig they hold their level.

E2 follows whatever E1 shows on the heavier weight. An old brain has three learned parts: the prediction rule (no
forgetting), the memory's rules for the command (moved every tick by imagined attempts), and the situation
vocabulary with its frozen scaling. The experiment resumes the same saved brains on the heavier weight with one part
at a time replaced by a newborn's: the prediction rule alone, the memory alone, both. Each arm is a thirty-minute
run, since the collapse and any recovery show within minutes. The arm that recovers names the part. Only then one
lever on that part, off by default (for the prediction rule: forgetting at a rate set from the rule's own recent
error, not a constant). The single-pole brain already has such a lever (`relearn`, §11.12), and its cost there was
some balance on the rig it knew; the same cost is to be read here on the unchanged rig.

**E2, the reading (2026-12-23; the 16 saved four-hour brains resumed on the heavier upper weight for 30 minutes,
`--renew`).** Bit 1 returns the prediction rule's certainty to a newborn's and keeps its weights, so new readings move
it as they would a newborn's; bit 2 replaces the memory (situations and command rules) with an empty one.

| renewed | median stretch, first 5 min (s) | last 5 min (s) | best seed's mean, last 5 min (s) | rule error (deg) | cart effort |
|---|---|---|---|---|---|
| nothing (§12.9; first and second quarter hour) | 0.56 | 0.60 | 0.68 | 0.154 | |
| the rule's certainty | 0.60 | **0.72** | 1.04 | 0.140 | 90 |
| the memory | 0.48 | 0.46 | 0.60 | 0.184 | 100 |
| both | 0.52 | 0.62 | 1.14 | 0.139 | 105 |

- **The rule's stiffness is a brake, and a small one.** With its certainty renewed the brain gains in 30 minutes
  what it otherwise gained in two hours, rises in every five minutes, and its rule error falls from 0.154° to 0.140°.
  It is still at 0.72 s.
- **The old memory helps.** A brain with its memory emptied does worse than one that keeps it (0.46 s against 0.60
  s) and does not improve in the half hour; with both renewed the brain sits between. What was learned about
  commands on the old rig is worth keeping on the new one.
- **No arm recovers,** so no single part is "the" one holding the brain back. Whether anything recovers on this rig
  is the newborn brains' question (stage 3 of §12.9, running): if newborns also sit near 0.7 s after 30 minutes, this
  rig is hard for the brain at any age and the lever is elsewhere.
- Verdict: the forgetting lever on the prediction rule is justified as a small gain (PARTIAL, a signal at n = 16);
  it is built after the newborn reading, which sets how much there is to recover.

**E2 after the newborn reading (2026-12-24).** Newborns on the heavier weight have a median stretch of 1.14 s over
their first half hour and 2.0 s after two hours (§12.9). An old brain with its rule's certainty and its memory both
renewed is at 0.62 s after its half hour. So there is 0.5 s to 1.3 s to recover, and renewing the two parts the
first probe named does not recover it: something else an old brain carries is holding it down. Three candidates
remain in what a brain file keeps, and the second probe takes them one at a time (`--renew 7`, `--resume_babble`,
both instruments, off by default, stage D2 hash `5114e65e27f9e3e7` unchanged):

1. the rule's weights themselves (certainty renewed, but starting from the old rig's answer) and the brain's
   reading of its own fall rate, which sets how much stillness is asked for (`--renew 7` renews these too);
2. the minute of random commands a newborn has on the new rig and a resumed brain never gets
   (`--resume_babble 60`), which shows the rule the rig's motion far from upright;
3. both.

Arms (16 seeds, 30 minutes, heavier weight): a newborn at the same bins; renew 7; renew 7 with random commands
first; renew 3 with random commands first; random commands first and nothing renewed.

First two arms read (2026-12-24; median stretch by five minutes of acting life):

| arm | 1 | 2 | 3 | 4 | 5 | 6 | cart effort | rule error (deg) |
|---|---|---|---|---|---|---|---|---|
| newborn | 0.78 | 1.06 | 1.18 | 1.30 | 1.40 | 1.48 | 74 | 0.126 |
| old brain, renew 3, random commands first | 0.86 | 1.10 | 1.24 | 1.34 | 1.38 | 1.46 | 76 | 0.126 |
| old brain, renew 3, no random commands (first probe) | 0.52 | | | | | 0.62 | 105 | 0.139 |
| old brain, nothing renewed, random commands first | 0.54 | 0.54 | 0.56 | 0.57 | 0.58 | 0.60 | 97 | 0.178 |
| old brain, renew 1 (memory kept), random commands first | 0.60 | 0.64 | 0.68 | 0.72 | 0.78 | 0.82 | 91 | 0.139 |
| old brain, renew 7 (everything), no random commands | 0.34 | 0.36 | 0.36 | 0.36 | 0.36 | 0.36 | 17 | 0.128 |
| old brain, renew 7 (everything), random commands first | 0.80 | 1.04 | 1.20 | 1.32 | 1.38 | 1.44 | 78 | 0.127 |

- **With a minute of random commands on the new rig, a renewed old brain is a newborn,** bin for bin. Without it
  the same brain is at 0.62 s. What the old brain lacked is what the random minute gives: readings of the rig far
  from upright and under large commands, which the brain's own careful driving never produces.
- **The random minute alone does nothing** (0.54 to 0.60 s, the un-renewed old brain's own curve; the rule's error
  ends higher, 0.178°). A rule that four hours have made certain is not moved by a minute of new readings however
  wide they are. Neither half works without the other: freedom to move with nothing to learn from gives 0.62 s,
  something to learn from with no freedom gives 0.60 s, both give a newborn's 1.46 s.
- **The old memory holds the brain back as well** (renew 1, read on the second machine): with the rule's certainty
  renewed and the random minute given but the memory kept, the curve rises steadily, 0.60 to 0.82 s, at about a
  third of a newborn's slope and with more cart effort (91 against 74). The old memory's commands were learned on
  the lighter rig; each has to be corrected situation by situation. PARTIAL: it adapts, slower than starting again.
- **A brain with nothing in it and no random minute never starts** (renew 7 without random commands): 0.36 s in
  every bin, about the time the links take to fall unaided, at a cart effort of 17. Its rule's error is as low as
  a newborn's (0.128°), and that number is blind here: the rule predicts well because the cart barely moves, so it
  has never seen what a command does and the look-ahead finds no command worth giving. The random minute is where
  a newborn learns the effect of its own commands.
- **The rule's old weights do not matter once its certainty is renewed** (renew 7 with the random minute: 0.80
  to 1.44 s, the newborn's curve and renew 3's). The old weights are a starting guess that a free rule leaves within
  the random minute; what binds an old rule is its certainty, not its content.
- **For the adaptation lever:** all three parts carry weight. The rule must be allowed to move, the body must be
  driven outside its careful habit so that there is something to learn from, and the memory must be loosened or
  rebuilt. The signal available to the brain for all three is its own prediction error staying above what it was
  (0.154° to 0.178° on the heavier rig against 0.126° for a brain raised there).

#### The lever: starting again when the world has changed (built 2026-12-24, `surprise_z`, off by default)

The probe says what an old brain needs on a changed rig; the lever is the brain deciding by itself that it needs it.

- **The error it reduces:** the brain's own prediction error, when it stays above what the brain's history says it
  should be. No reading from outside the encoders is used.
- **The signal:** the rule's squared error, averaged over each 60 s of acting (`surprise_window`), in logs. The
  history is the running mean and spread of those window means, each new window counted 1/min(k, 30). A window more
  than `surprise_z` spreads above the mean is not folded into the history. The threshold is in the signal's own
  spreads, not in degrees.
- **The act:** after `surprise_k` (2) such windows in a row, and never in the first `surprise_warm` (10) windows of a
  history: the rule's certainty and the memory are renewed (`surprise_renew 3`, the arm of the probe that matched a
  newborn), the body gets `surprise_babble` (60 s) of random commands, and the history starts again.
- **Gate:** with `surprise_z 0` nothing is computed; both identity hashes are unchanged (plain brain 4 seeds × 120 s
  `6aa4c3b75face467` against the committed binary; D7 4 seeds × 180 s `7d9df9af2d32113a`).
- **Bench:** `--change_at S --change_mass_share X --change_disturbance D` change the rig under a living brain S
  seconds into the run (taps, if asked for, start then), so the history is built on the old rig. The detector's
  history is not yet in the brain's file: a resumed brain builds it anew.
- **Predictions, written before the first run.** On the heavier weight the mean-square error doubles (0.108° to
  0.154°), so the lever fires within a few minutes of the change and the brain then follows the newborn's curve
  (0.8 to 1.5 s in 30 minutes against 0.6 s without the lever). On the unchanged rig it must not fire: a false
  start costs a 9 s brain its four hours. Under taps the error barely moves (0.113°) and it should stay quiet;
  under the rougher push (0.128°) it may fire, and whether that is right depends on the newborn arm still running.
- **What it is not:** adaptation of the old skill. It is a brain that notices it is wrong and becomes a newborn
  within a minute. A graded form (the rule's certainty, the width of exploration and the memory's forgetting each
  scaled by the same ratio) is the follow-up if this one works; the memory-kept arm above says a graded form has
  something to keep.

**First look at the reset lever (2026-12-24; 4 old brains, 20 minutes on their own rig, then the upper weight made
heavier under them, 30 minutes more; `surprise_z 3`).** It fired in 4 of 4 brains at 1 320 s, the second window after
the change, once each. Median stretch by five minutes after the change: 0.56 (the two minutes before it fired, and the
first after), 0.86, 1.12, 1.22, 1.34, 1.34 s; a newborn's bins on that rig are 0.78, 1.06, 1.18, 1.30, 1.40, 1.48 s.
As predicted. On the unchanged rig it stayed quiet in 4 of 4 brains for the 50 minutes (about 160 windows read
past the warm-up in all; median stretch 5.5 to 6.6 s throughout, the same as without the lever). The last windows
stood at +0.97, -0.04, +2.38 and -0.16 spreads against a line of 3, so the margin on the quiet side is not wide.
**Verdict: WORKING as a signal** (n = 4, one change, one size, one threshold; loud on the changed rig, quiet on
the unchanged one). Short of a finding: 16 seeds, the taps and the rougher push, and hours on the unchanged rig,
where one false start costs a brain everything, are not run. It is the baseline the model set is read against.

**At 16 seeds on three changed rigs** (old brains, 20 minutes on their own rig, then 40 on the change; the unchanged
arm is still running). Median stretch by five minutes after the change:

| Change at minute 20 | Fired | 20–25 | 25–30 | 30–35 | 35–40 | 40–45 | 45–50 | 50–55 | 55–60 | Old brain left alone (§12.9) |
|---|---|---|---|---|---|---|---|---|---|---|
| Heavier weight | 16 of 16, once each, within 2 windows | 0.58 | 0.92 | 1.12 | 1.22 | 1.30 | 1.38 | 1.46 | 1.54 | 0.56, and 0.70 after 2 h |
| Tap every 5 s | 10 of 16, once each | 1.70 | 1.66 | 1.84 | 2.02 | 2.20 | 2.30 | 2.50 | 2.78 | 6.3 to 6.4, level |
| Rougher push | 16 of 16, once each | 1.32 | 1.40 | 1.50 | 1.58 | 1.64 | 1.76 | 1.80 | 1.87 | 2.65, and 3.08 after 2 h |

- Heavier weight: `WORKING`, now at 16 seeds. Every brain starts again within two minutes and follows the newborn's
  curve; left alone it gains 0.14 s in two hours.
- Taps and the rougher push: `REGRESSION`, as the model set's design predicted. Raw prediction error rises under
  both, the lever reads that as a changed rig, and the brain throws away what §12.9 showed it should keep. Under
  taps the ten brains that started again cost the group more than two thirds of its stretch.
- Unchanged rig, 16 seeds, one hour: it fired in 2 of 16 brains (at 1 380 s and 1 440 s), with nothing changed.
  Each false start costs that brain its four hours; the pooled median falls from 8.4 s to 2.1 s in the next five
  minutes because the two restarted brains supply most of the stretches. The first look's quiet 4 of 4 was the
  thin margin it noted. `REGRESSION` here as well: about one false start in eight brain-hours at `surprise_z 3`.
- So raw prediction error cannot tell a rig that moves differently from a world that shoves harder. Re-use context
  for the reset lever: only as the act taken once a test that can tell them apart has fired. The model set's ratio
  test is the candidate; its 16-seed run on the same rigs decides.

#### The lever's second form: a few models side by side (operator's direction 2026-12-24; `model_set`, off by default)

The reset lever throws the old brain away. The operator's framing is the classic one: the brain holds a few
candidate models of its world and lets prediction weigh them. Built as follows.

- **The challenger.** Beside the rule that drives (which never forgets) a second rule is fitted to the same readings
  and forgets with the window's time constant (60 s). It is the brain's model of the recent world. It costs one more
  rule update a tick.
- **The test.** Each window, the log of the challenger's mean-square error over the driving rule's, against that
  ratio's own history (same line as the reset lever, `surprise_z` spreads, `surprise_k` windows). The ratio removes
  what both models suffer alike, a tap or a rougher push, so the test reads a change in the rig's own motion and not
  a change in how hard the world shoves.
- **The act.** The driving rule and its memory go on a shelf, intact. The challenger drives with an empty memory, and
  the body gets the random minute (the probe above: a new model is not fit to drive without it).
- **The shelf.** A shelved model's prediction is graded on every tick. If it predicts better than the driving one
  for `surprise_k + 1` windows it takes over again with its memory, and no random commands. `model_set` is how many
  are kept, the driving one included.
- **Gate.** `model_set 0`: both identity hashes unchanged (`6aa4c3b75face467`, `7d9df9af2d32113a`). The set is not
  yet in the brain's file, and it is built for the hand-chosen rule only.
- **Predictions, written before the first run** (4 old brains; 20 minutes on their own rig, 20 on the heavier weight,
  and in a third arm 20 back on the old rig; bench `--change_back_at`).
  1. Unchanged rig: no promotion in an hour.
  2. Heavier weight: promotion within about three windows, then the newborn's curve, as the reset lever.
  3. Back on the old rig: the shelved model takes over within about four windows and the stretches return to the
     old brains' level (5 to 6 s at these four seeds) at once, where a reset brain would need hours. This is the
     result the reset lever cannot give.
  4. A risk: just after a promotion the shelved model may still predict better than the new one for a few windows
     and take over again, a flip-flop. The read-out counts both kinds of switch.
- **First look (4 old brains, 60 minutes, `--surprise_z 3 --model_set 3`).** Median stretch by five minutes, from
  the change at minute 20:

  | Arm | 20–25 | 25–30 | 30–35 | 35–40 | 40–45 | 45–50 | 50–55 | 55–60 | Switches |
  |---|---|---|---|---|---|---|---|---|---|
  | Unchanged rig | 5.92 | 5.74 | 6.59 | 5.62 | 6.48 | 6.30 | 5.84 | 5.78 | none in 4 seeds |
  | Heavier weight, kept | 0.56 | 0.98 | 1.22 | 1.36 | 1.50 | 1.48 | 1.58 | 1.60 | challenger at 1320 s, 4 of 4 |
  | Heavier weight, back at minute 40 | 0.56 | 0.98 | 1.22 | 1.36 | 1.60 | 6.32 | 5.69 | 6.80 | challenger at 1320 s, old model back at 2580 s, 4 of 4 |

  1. Held: no switch on the unchanged rig; the challenger's error stays within 2 % of the driving rule's.
  2. Held: the challenger takes over two windows after the change, in every seed, once. The curve after is the
     newborn's and a little above the reset lever's at the same four seeds (0.56, 0.86, 1.12, 1.22, 1.34, 1.34 s),
     which fits a challenger that has already fitted two minutes of the new rig when it takes over; four seeds
     cannot separate the two.
  3. Held: the old model returns three windows after the rig does, in every seed, and the first full five minutes
     after stand at 6.3 s, the level before the change. The mean cart effort and one-tick error return too
     (0.110° against 0.108° on the unchanged rig).
  4. Not seen: no flip-flop in 8 seed-runs with a change.
- **Verdict (first look): `WORKING` as a signal, n = 4, one kind of change.** What the first look does not show:
  whether the ratio test stays quiet under taps and a rougher push, which the design claims and nothing has yet
  measured; the quiet-rig false alarm rate over hours; and a third rig (the shelf holds two old models and has held
  one). In flight at 16 seeds: unchanged, heavier weight and back, taps, rougher push (`ms16_*`). Predictions for
  the two new arms, written before the run: no switch under taps or under the rougher push, and the stretches then
  follow the old brains' curves of §12.9 (level at 6.3 s under taps, 2.7 rising to 3.1 s under the rougher push).
  If that holds the model set differs from the reset lever in kind: the reset lever, reading raw error, is expected
  to fire on both.

**The model set at 16 starts** (2026-12-24; 16 four-hour brains, 60 minutes, the change at 20 minutes;
`--surprise_z 3 --model_set 3`). Against the reset lever's table above, rig by rig:

| Rig after 20 minutes | Reset lever: fired | Model set: took a new model | Median stretch at the end, model set | The old brain left alone |
|---|---|---|---|---|
| Unchanged | 2 of 16, wrongly | 0 of 16 | 8.1 s | 8.1 s (the same runs) |
| Heavier upper weight | 16 of 16 | 16 of 16, all at 1320 s | 1.32 s at 40 minutes | about 0.6 s |
| Heavier, then back at 40 minutes | | old model recalled in 15 of 16 (13 at 2580 s, 2 at 2760 s) | 5.0 s and rising | |
| Taps | 10 of 16, wrongly | 1 of 16 | 5.5 to 6.4 s | 6.3 s |
| Rougher push | 16 of 16, wrongly | 6 of 16 | 2.10 s | 2.65 s |

Against the predictions written before the run:

- No switch under taps: held (1 of 16), and the stretches follow the old brains' level.
- No switch under the rougher push: failed in 6 of 16, and the median ends at 2.10 s against the 2.65 s of old
  brains left alone. The challenger's forgetting lets it fit a rougher world slightly better (its error is 0.90 to
  0.99 of the driving rule's in every seed), and in six seeds that crossed the test. Taking it costs the memory
  that went onto the shelf with the old model.
- The change back: three seeds took a second new model at 2520 s, one window before the old one could be recalled,
  and one of them never recalled it. The shelf should be read before a challenger is promoted.

Verdict: `WORKING` on the unchanged rig, the heavier weight and taps, `PARTIAL` on the rougher push. It is right
where the reset lever was right and wrong on one rig where the reset lever was wrong on three. Two repairs are
named by the run, each its own lever: recall before promotion, and a promotion that keeps the memory when the new
model is only slightly better.

*Repair one, built 2026-12-25: the shelf asked first* (`model_shelf_first`, bench `--model_shelf_first 1`; off by
default). On the window in which the challenger would be promoted, a shelved model that predicted better than the
driving one in that window is recalled in its place. Prediction, written before the run (16 four-hour brains,
heavier weight at 20 minutes, back at 40; control = the same binary with the option off, which must give the hash
of the earlier run, `7e54c9b5dec3787f`): the three brains that took a second challenger at 2520 s recall the old
model at 2520 s; the other thirteen are unchanged to the tick; no recall happens before the change back.

Result (`WORKING`, n = 16 starts, one kind of change): the prediction held in every part. With the option off the
run repeats the earlier one (hash `7e54c9b5dec3787f`, the same switch times). With it on, seeds 5, 10 and 15 recall
the old model at 2520 s and take no second challenger; the other thirteen switch at the same seconds as before;
nothing is recalled before the change back. All 16 now return to the old model, where one never did.

| Typical stretch | 40–45 min | 45–50 | 50–55 | 55–60 min | worst start's mean, 55–60 min |
|---|---|---|---|---|---|
| option off | 1.54 | 3.18 | 4.26 | 5.02 | 2.02 |
| the shelf asked first | 1.60 | 7.46 | 8.22 | 9.44 | 5.92 |

The last five minutes are at the level before any change (8.4 to 9.5 s). The three repaired brains were what held
the typical stretch at 5 s. Not yet run with the option on: the unchanged rig, taps and the rougher push; there
the shelf is empty until a first promotion, so only the six brains that switch under the rougher push can differ.

*Repair two, built 2026-12-25: a small gain keeps the memory* (`model_keep_memory S`, bench `--model_keep_memory`;
off by default; newborn and resumed hashes unchanged with it off). When the challenger is promoted with a window
error above the share `S` of the driving rule's, the new model drives with the old memory and no random commands
are owed. The share at each promotion was measured first (16 brains, shelf asked first):

| Change | Promotions | Challenger's window error as a share of the driving rule's |
|---|---|---|
| heavier weight | 16 of 16 | 0.19 to 0.26 |
| rougher push | 6 of 16 | 0.72 to 0.87 |

The two changes do not overlap, so `S` = 0.5 is used: a model that does not halve the error is the same rig read a
little better. It is a constant, named as one; the two populations it separates are a factor of three apart.

Prediction, written before the run (rougher push, 16 brains, 60 minutes, `S` = 0.5, against the shelf-first arm):
the same six brains promote at the same seconds; they keep their memory and so hold near the level of the ten that
never switched, where before they fell toward a newborn's; the typical stretch over all 16 rises from about 2.1 s
toward the 2.65 s of brains left alone. On the heavier weight no promotion is above 0.5, so that run must repeat to
the hash.

Result (`WORKING`, n = 16 starts, one kind of change): the prediction held. The same six brains promote at the same
seconds and keep their memory. The heavier-weight run repeats to the hash (`3aadb4251e937e5f`, 16 promotions, none
kept).

| Typical stretch under the rougher push | 20–25 min | 25–30 | 40–45 | 55–60 min | worst start's mean, 55–60 min |
|---|---|---|---|---|---|
| model set as first built (§13.1 table) | 2.39 | 1.76 | 1.94 | 2.10 | 1.85 |
| shelf first, and a small gain keeps the memory | 2.82 | 2.48 | 2.66 | 2.88 | 2.54 |
| old brains left alone (§12.9) | about 2.7 | | | about 2.65 | |

The six brains no longer fall toward a newborn's level, and the 16 end slightly above brains left alone, inside
the spread. The direct control (shelf first, memory emptied, same seeds) repeats the first row in every bin of
the curve and in every switch time, so the first row is the control. Shelf first alone also repeats the model set as
first built on the unchanged rig (no switch) and under taps (one switch, seed 5 at 1500 s, recalled at 1740 s and
again at 3300 s): same curve in every bin, same seed-0 hash (`76e3f431c61cc32d`, `b35c301190969b61`,
`5eca3125f9c3970f` for the rougher push). The hash covers seed 0 only; the curve rows cover all 16.

Both repairs together on the other three rigs (16 brains, 60 minutes, same seeds). The unchanged rig repeats in
every bin (no switch). The change-back run repeats the shelf-first run in every bin (16 promotions at shares 0.19 to
0.26, none keeps the memory; all 16 recall the old model; 9.44 s in the last five minutes). Under taps the one brain
that switches (seed 5, 1500 s, share 0.85) now keeps its memory, and it was the brain that set the worst start:

| Taps, 16 brains | 25–30 min | 55–60 min | worst start's mean, 25–30 | worst start's mean, 55–60 |
|---|---|---|---|---|
| model set as first built | 5.74 | 5.46 | 1.73 | 1.70 |
| both repairs | 6.24 | 6.10 | 4.53 | 5.14 |

That brain still moves between its two models (recalled at 1860 s and 3540 s); with one memory under both, the move
costs nothing visible. With both repairs the model set is right or harmless on all four rigs at 16 starts
(`WORKING`, n = 16, one seed set, four rigs; the taps row rests on one brain). Not tested: a change whose share falls
between 0.26 and 0.72, where `S` = 0.5 decides and nothing has measured which side is right.

### 13.2 E3: where learning stops

The control arm of D8 gave a result of its own: resumed on the unchanged rig for two more hours, the 16 brains did
not improve (median 9.1 s in the first quarter hour, 8.7 s in the last). The four-hour curve of §12.8 was still
rising at its end; from hour four to hour six it is flat, at about a seventh of what the true-model regulator
holds. Two readings come before any lever:

1. Is the stop real or a feature of the resume? The resumed world is drawn from another seed. One arm continues the
   same sixteen lives to six hours without a file in between.
2. What limits a six-hour brain? The probes of §12.4 and §12.8 on the saved brains: the memory's commands replaced
   by the reference regulator's (is the memory the limit?), the search run on the true model (is the prediction
   rule?), the imagined second graded against what happened (is the imagination?), and the vocabulary's size over
   the last two hours (has it stopped growing?).

*Started 2026-12-25 (evening). Predictions, written while the runs were in flight and before any reported:*

- *Unbroken six-hour lives* (16 newborns, stage D7, 21600 s, no file in between; `live6h`). The stop is real: the
  typical stretch in the half hours of hours five and six stays between 8.5 and 10.5 s and does not pass 11 s. If
  it keeps rising past 11 s, the flat two hours of D8 were the resume (another world seed, or state the file does
  not carry) and §13.1's old brains were measured at a handicap.
  *Process note (2026-12-26):* the first run of this was lost. Its save directory did not exist, the bench stops
  at the first brain it cannot save, and that is the last line of a life, so four and a half hours of sixteen
  cores printed nothing. The launching command reported success because later commands in the chain succeeded. The
  bench now creates its save directory when it reads `--save`, and the rerun records the bench's own exit status.
  *Result (2026-12-26, the rerun):* the prediction held. The typical stretch in the four half hours of hours five
  and six is 9.00, 9.04, 8.84 and 9.20 s, after 9.46 s at the end of hour four; the mean is 14.8, 14.2, 13.8 and
  14.4 s after 14.1 s, and the worst brain's mean stays near 6 s. The first four hours repeat §12.8's four-hour
  arm bin for bin (9.46 against 9.54 s at four hours; the bins are a few seconds apart in where they end). So the
  stop at four hours is the brain's and not the file's: an unbroken life is flat for two more hours, and §13.1's
  old brains were not measured at a handicap. The best brain's mean keeps rising (21.6 to 35.7 s) while the
  typical one does not, so the spread between brains widens with age.
- *The memory filled by the reference regulator, on the old brains* (`--recall --recall_teacher --recall_use 1
  --resume vet4h`, 16 brains, 45 minutes; the same arm on newborns beside it, which reached 4.6 s at 30 minutes in
  §12.6). The old brains' vocabulary is four hours fine near upright, so with the regulator's commands in it the
  typical stretch passes 20 s inside 45 minutes and is far above the newborn arm at every bin. That would say the
  vocabulary can carry far more than the brain's own commands give it, and the limit at four hours is what the
  brain writes into the memory. If the arm stays at or under 9 s, the memory's form at this resolution is the
  limit and a better teacher would not help. A scaffold arm: the regulator reads the true model.
- *The imagined second on the old brains* (`--imagine_probe 50`, 4 brains, 15 minutes). At four hours the brain
  spends most of its time in long stretches, so imagined error is nearer the real than the newborn's six times;
  between two and four times. A ratio near one with a flat curve would say the imagination has nothing left to
  teach at this level of noise.

*The two probes on the old brains, read (2026-12-25; a signal, one seed set).*

| Memory filled by the reference regulator, always used | 0–5 min | 10–15 | 25–30 | 40–45 min | what the rule leaves, in command ranges |
|---|---|---|---|---|---|
| on the 16 old brains | 3.96 | 2.92 | 2.86 | 2.84 | 20 to 200,000 |
| on 16 newborns | 1.32 | 2.56 | 4.46 | 5.95 | 0.26 |

The prediction failed, and the arm does not answer its question (§3.2, faithfulness). The old brains do worse with
the regulator's commands than with their own (8.7 s) and worse than newborns given the same teacher, and the last
column says why: after 45 minutes of fitting, the old brains' rules still miss the regulator's command by tens to
hundreds of thousands of command ranges, where a newborn's miss by a quarter of one. The fit starts from the rules
the brain grew over four hours, and those rules are enormous. The teacher never gets them back. So this arm
measured the state the rules were left in, not the vocabulary. `NULL` against a broken start; re-use context: the
same arm with each situation's rule and its fit state cleared at the resume and the vocabulary kept.

That state is the finding. The imagination probe on four old brains prints, per brain, the size of the rule's own
command as a multiple of the command range: 120, 152, 2,088 and 354,046. A newborn's rule sits near one. An imagined
adjustment is a draw sized by what the rule leaves unexplained (`imagine_draw`), the rule moves by a share of the
favoured draw (`imagine_move`), and nothing bounds the sum: once a rule's command is past the cart's limit, the
imagined attempt is the same whether the rule doubles or not, so the grade cannot hold the size and the walk goes
outward. The draw is sized by a miss that grows with the rule, so the walk speeds up as it goes. What such a rule
sends is the cart's limit with the sign of a plane through the situation: a switch, not a proportion.

The imagined second on the old brains: the error imagined for a tick matches the error that tick held out to 0.4 s
(0.097 against 0.105 at tick 20) and then runs away (0.23 at 0.6 s, 2.9 at 0.8 s, 28 at 1 s, against 0.10 to 0.12
real). Summed over the second, imagined is 27 times real, where the prediction said two to four. The first 0.4 s is
as accurate as it was on newborns; the tail is larger, which fits rules that swing the imagined cart from limit to
limit.

Next reading, an instrument (`at_limit`, the share of acting ticks on which the sent command is at the cart's
limit; the newborn hash is unchanged with it in, `7d9df9af2d32113a`): that share for brains of 10 minutes, one hour
and four hours, and for the newborn memory filled by the regulator. Prediction: it rises with age, from under a
tenth at 10 minutes to over a third at four hours, and the regulator-filled memory stays under a tenth. If the share
is low at four hours, the rule sizes above are a few situations' and the switch reading is wrong.

*Read (8 newborns at each age, all 16 old brains for 15 minutes; a signal).*

| Brain | Command at the cart's limit, share of ticks | Mean squared command (ceiling 225) | Size of the rule's own command, in command ranges |
|---|---|---|---|
| 10 minutes old | 0.03 to 0.04 | 33 | 0.6 |
| one hour old | 0.06 to 0.09 | 56 | 0.9 to 2.0 |
| four hours old | 0.23 to 0.30 | 109 | 1.8 to 4.3 in ten brains; 100 to 354,000 in six |
| newborn memory filled by the regulator, 30 minutes | 0.05 to 0.07 | 46 | |

The prediction held in direction and missed its figure at four hours (a quarter of ticks at the limit, not over a
third). The share at the limit is the same in the brains with runaway rules and those without (0.23 to 0.30 in
both), so the switch reading is wrong as a description of the whole brain: every old brain works the cart at four
times a newborn's rate of limit commands, and the runaway is in some situations of some brains.

The runaway separates the brains all the same. Typical stretch over the 15 minutes after the resume, per brain:

| Old brains | n | Typical stretch, per brain | Middle of the group |
|---|---|---|---|
| rule size 100 or more (seeds 0, 1, 2, 3, 4, 8) | 6 | 4.95, 5.16, 7.65, 9.01, 10.96, 11.02 | 8.3 s |
| rule size under 5 | 10 | 11.55 to 19.04, and one at 34.46 | 15.5 s |

Nine of the ten brains without the runaway hold longer than every brain with it. This is an association across 16
brains in one 15-minute window; it does not say which way the cause runs (a brain that falls more spends more time
in situations where its rule is past the limit).

**Lever: the miss is taken against the command the rule would send** (`recall_miss_sent 1`, bench
`--recall_miss_sent`; off by default; newborn and resumed hashes unchanged with it off). The feedback in the code:
an adjustment is drawn over what the rule leaves unexplained (`resid`); `resid` is the squared miss between the
command sent and the rule's output, and the output is not clamped where the command is; so a rule past the limit
has a large miss, which widens its draws, which carry it further. With the lever the miss is taken against the
clamped output, which is the command the rule would have sent. The rule can still drift past the limit (the grade
of an imagined attempt is still blind to size there), but it no longer speeds itself up. This corrects what a
quantity measures; it adds no constant.

Prediction, written before the run (16 newborns, four hours, stage D7, the same seeds as §12.8's four-hour arm,
which is the control and must be repeated by the same binary with the lever off for seed 0's hash):

1. No brain ends with a rule size of 100 or more (control: six of 16).
2. The six brains that ran away in the control end higher than they did (their last half hour, per brain).
3. The other ten are within their own spread of the control; the typical stretch over all 16 in the last half hour
   is above the control's 9.5 s.
4. If the six do not move, the runaway is a consequence of holding poorly and not a cause, and the lever is a
   tidiness, not a gain.

Result (2026-12-26; `miss4h`, 16 newborns, four hours; the control is §12.8's `d7_4h` on the same seeds):

| half hour ending | control, typical stretch | lever on | control, worst brain's mean | lever on |
|---|---|---|---|---|
| 0.5 h | 1.92 s | 1.90 s | 1.97 s | 2.07 s |
| 1.0 h | 2.88 | 2.90 | 2.74 | 2.74 |
| 1.5 h | 4.14 | 4.00 | 3.63 | 3.48 |
| 2.0 h | 5.38 | 5.38 | 4.48 | 4.67 |
| 2.5 h | 6.82 | 7.88 | 4.83 | 7.82 |
| 3.0 h | 7.88 | 9.90 | 5.70 | 8.22 |
| 3.5 h | 9.04 | 11.65 | 6.03 | 9.03 |
| 4.0 h | 9.54 | 11.21 | 5.71 | 7.23 |

1. *Held.* The largest rule in any brain is 2.1 command ranges (control: six brains between 100 and 354,000).
   Effort at four hours is 77 to 85 in every brain against 109 in the control, and the share of ticks at the cart's
   limit is 0.13 to 0.17 against 0.23 to 0.30.
2. *Held for four of the six.* Brains 2, 3, 4 and 8 end at 21.1, 19.2, 11.2 and 18.3 s against 4.7, 6.5, 7.0 and
   8.8 s. Brains 0 and 1 end lower (6.3 and 9.4 s against 9.9 and 10.7 s).
3. *Half held.* The typical stretch over all 16 in the last half hour is 11.2 s against 9.5 s. The other ten are
   not within their own spread: three fall by four to nine seconds (brains 6, 9, 10) and two rise by four to six.
   Once the lever acts a life is a different life, so the same seed is no longer the same brain, and a per-brain
   comparison is weaker than it looks. Paired by seed the gain is 1.7 s with a spread of 6.7 s (t about 1).
4. The two arms are equal to within 0.15 s for the first two hours and separate from 2.5 hours on, which is when
   the control's rules begin to run away. The lever's curve still flattens between 3.5 and 4 hours (11.65 to
   11.21 s).

Verdict: `PARTIAL`, at signal strength (16 seeds, one world seed, one arm each). The runaway is a real defect and
the lever removes it; effort and time at the limit fall by a quarter and a half, which is loud. The gain in
holding is 1.7 s in the typical stretch and in every half hour after the second hour, but it is not separate from
the spread between brains, and it does not remove the flattening. So the runaway was a cost on top of the stop,
not the reason for it. Re-use context: keep the lever on for the lives that follow (it corrects what a quantity
measures); a finding needs a second world seed and the control rerun beside it.

**Instrument: the rules cleared, the vocabulary kept** (`--renew 8`, after `--resume`; 2026-12-26). Every situation
of an old brain is given back a newborn's rule and fit state; its place and visit count stay. This is the re-use
context of the teacher arm above, which started from inflated rules and answered nothing. Two arms on the 16
four-hour brains (`vet4h`), 45 minutes each, written before either ran:

- *Arm T, the reference regulator fills the cleared rules and the memory drives* (`--recall --recall_teacher
  --recall_use 1 --resume vet4h --renew 8`). It asks whether a four-hour vocabulary can hold longer than the brain
  that made it, given better rules. The comparison is the same arm on newborns (1.32 to 5.95 s over 45 minutes,
  still rising) and the flat level of the brain's own life (9 to 9.5 s). Prediction: the typical stretch in the
  last 15 minutes is above 15 s, and above 9.5 s within the first 15 minutes, because the regulator is close to
  linear in the state and a situation's rule is linear around its place. If it holds: the vocabulary is enough and
  the rules that practice finds are the limit. If it stays under 9.5 s: the vocabulary, or the form of rule a
  situation can carry, is the limit, and better practice cannot pass it.
- *Arm P, the brain's own practice refills the cleared rules* (stage D7 with `--recall_miss_sent 1 --resume vet4h
  --renew 8`). It asks how much of four hours was spent building the vocabulary. Prediction: the typical stretch
  passes 5 s inside 20 minutes (a newborn needs about two hours) and ends the 45 minutes between 6 and 10 s, under
  arm T. If it is no faster than a newborn, the vocabulary was never the slow part.

*Arm P, result (2026-12-26; `clrP`).* The prediction failed and its last sentence held. The typical stretch goes
1.34, 1.58, 1.98, 2.32, 2.68 s at 5, 15, 25, 35 and 45 minutes, in all 16 brains alike (worst and best brain's
mean 2.6 and 4.8 s at the end). A newborn in the same stage is at 1.9 s at half an hour and 2.9 s at one hour, so
an old brain with its rules cleared relearns them at a newborn's pace. It kept its vocabulary and its four-hour
prediction rule and neither bought any time. Practice sets the pace, from birth and after.

*Arm T, result (2026-12-26; `clrT`).* The prediction failed, and by a wide margin: the typical stretch rises from
1.66 s to 3.92 s over the 45 minutes, under the newborns' 5.95 s in the same arm and far under the 9 s the same
brains held by their own practice. The rules are not at fault in the way the earlier attempt's were: all 16
brains end with about 295 of 310 situations carrying a rule, the memory drives on 0.95 of ticks, effort is 42 to
46 and the rules stay inside the command range. Each rule still leaves 0.29 of the command range unexplained.
Two measurements beside it: the regulator itself holds to the 60 s cap on every stretch of 16 lives, with the
true state (effort 10.5) and with the state taken from the encoders as the teacher takes it (effort 50). So the
teacher is sound and its copy in the memory is not, and the difference of effort (10 against 50) says four
fifths of the teacher's command is the noise of a speed taken from two encoder counts, which no rule can follow.

*Follow-up, predicted before it ran: the vocabulary's resolution under the teacher* (newborns, 15 minutes,
`--recall_mie` 0.3 (the stage's), 1, 3, 10, 100). The regulator is one linear rule over the whole state. A
situation's rule is fitted only from the ticks spent inside it, and inside one small situation the state barely
varies, so the slopes of its rule are set by the teacher's noise and not by its gains. If that is the reason, a
coarser vocabulary holds longer under the teacher, and one situation (`mie` 100) holds to the 60 s cap inside the
15 minutes. If one situation also holds for seconds, the fault is in the fit and not in the partition.

*Result (2026-12-26; 3 newborns per arm).* The prediction failed and its second branch held: the coarser the
vocabulary, the shorter the hold (2.34, 2.66, 1.82 s at `mie` 0.3, 1, 3), and with two situations the pendulum
falls at once (0.60 s) with 0.58 of the command range left by the rule. The fault is in the fit.

*What the fit loses, read from one life replayed offline* (a temporary dump of the six situation quantities, the
teacher's command, the memory's command and the situation, one newborn, 15 minutes of arm T; the dump is not in
the tree). On ticks where the teacher is inside the cart's limit, its command is an exact linear function of the
six quantities: one least-squares rule leaves zero. On the same ticks the memory's command misses the teacher by
0.58 of the teacher's size, and is a shrunk copy of it (0.31 of its slope in the first eighth of the life, 0.66
in the last). The per-situation fit, copied offline and fed the same ticks in order:

| the fit | miss, as a share of the teacher's size |
|---|---|
| per situation, as built | 0.45 |
| per situation, a far weaker prior on the rule | 0.44 |
| per situation, ticks at the limit left out | 0.06 |
| per situation, the miss taken against the clamped output | 0.23 |
| one rule for all, as built | 0.90 |
| one rule for all, ticks at the limit left out | 0.00 |
| one rule for all, the miss taken against the clamped output | 0.00 |

The teacher is at the limit on 0.19 of ticks. A command cut off at the limit is not a point on the line the rule
is fitting, and a least-squares fit that takes it as one flattens every slope. The prior and the size of a
situation are not the cause. Half the situations (169 of 317) had fewer than 30 ticks, which is why the
per-situation fit does not reach zero.

**Lever, level 2: the fit takes the miss against the command the rule would send** (`recall_miss_sent 2`). The
same correction as level 1, carried from the measure of what the rule leaves into the rule's own update. A
command at the limit says only that the rule should be at or past the limit; a rule already there is not moved
and its certainty is not raised. No constant is added. Off repeats the reference hash, level 1 repeats its own
earlier hash, level 2 gives another.

Prediction, written before the runs (arm T with level 2; 16 newborns and the 16 cleared four-hour brains, 45
minutes each; controls `e3_teach_new` 5.95 s and `clrT` 3.92 s at 45 minutes):

1. Both pass their controls inside the first 15 minutes.
2. The newborns end above 15 s typical, the cleared old brains above the newborns (their vocabulary is there).
3. What a rule leaves falls under 0.15 of the command range (controls 0.29 to 0.35).
4. If the hold stays under 9.5 s with the rule's miss small, a close copy of a regulator that holds for 60 s
   falls in seconds, and the limit is what a small miss costs at these gains, not the fit.

This says nothing yet about the brain's own practice, which moves a rule by imagined attempts and uses this fit
on about 2% of ticks. Whether practice has its own form of the same loss at the limit is the next question.

Result (2026-12-26; `m2new`, `m2old`; 16 brains each, typical stretch by five-minute bins):

| minutes | newborns, as built | newborns, level 2 | cleared old brains, as built | cleared old brains, level 2 |
|---|---|---|---|---|
| 5 to 10 | 1.8 s | 3.2 s | 2.3 s | 4.2 s |
| 10 to 15 | 2.3 | 5.6 | 2.7 | 7.4 |
| 25 to 30 | 4.6 | 13.9 | 3.3 | 12.8 |
| 40 to 45 | 5.95 | 23.9 | 3.9 | 21.0 |

1. *Held.* Both pass their controls' 45-minute level inside 15 minutes.
2. *Half held.* The newborns end at 23.9 s and are still rising; the worst brain's mean is 17 s and the best 59 s
   against a 60 s cap. The cleared old brains are ahead for the first 20 minutes and end at 21.0 s, level with
   the newborns and not above them. A vocabulary made over four hours is a head start of a few minutes under a
   good teacher and no more.
3. *Missed narrowly.* A rule leaves 0.16 to 0.19 of the command range in the newborns and 0.20 to 0.22 in the old
   brains (controls 0.29 to 0.35). Most of what is left is the teacher's own noise at the limit and in
   situations with few ticks.

Verdict on level 2 under a teacher: `WORKING`, and loud (four times the hold at 45 minutes, all 16 brains, two
kinds of start). It is a result about fitting a rule to commands that stop at a limit, which every motor has; it
is not yet a result about the brain's own learning.

What this settles for E3. The four-hour brains' vocabulary, with rules a regulator filled in, holds 21 s after 45
minutes and is rising, where the same brains by their own practice stopped at 9 to 9.5 s for two further hours.
So the stop is not in the vocabulary and not in the form of rule a situation can carry. It is in how practice
finds the rules.

*In flight: level 2 in the brain's own life* (`miss2_4h`: 16 newborns, four hours, stage D7 with
`--recall_miss_sent 2`, the seeds of `miss4h` and `d7_4h`). Prediction: it repeats level 1 to within the spread
between brains (11.2 s typical in the last half hour, effort near 80), because in this stage the fit sees about
2% of ticks and imagined attempts move the rules. A clear gain over level 1 would say those 2% matter more than
their share.

**Probe: what practice does with good rules** (2026-12-26; instrument, written before it ran). Sixteen newborns
are taught for 45 minutes (arm T, level 2; `taught45`, 20.3 s typical in the last third) and saved. Six of them are
then resumed for 60 minutes in each of three arms, all with level 2:

- *teacher on* (`--recall_teacher --recall_use 1`): the control; it should go on rising.
- *practice with the rules held* (stage D7, `--recall_step 0`): the brain drives as it does in its own life,
  imagined attempts choose each command, and no rule moves.
- *practice* (stage D7): imagined attempts move the rules.

The question is whether practice is slow or misled. If it is only slow, good rules stay good: the practice arm
holds at 20 s or above. If its grade of an attempt favours something other than holding, it pulls good rules
away. Prediction: misled. The practice arm falls under 15 s within 30 minutes and ends nearer the 9 to 11 s of
the brain's own life than the 20 s it started with; the held arm stays within a few seconds of 20 s. If the held
arm also falls, the loss is in how stage D7 drives and not in how it moves rules, and the two are separated by
the difference between the arms.

Result (2026-12-26; six taught brains per arm, one hour; typical stretch by ten minutes). *Process note:* the
first run of the two practice arms was void. The teacher stage did not keep each situation's spreads, which only
practice reads, so the first draw in every situation was a thousand times too wide and the taught rules were
gone in the first minute (1.9 s in the first ten minutes). The spreads are now kept under a teacher as well; no
arm's hash changes. The numbers below are the rerun (`taught45b`, `gT`, `hH`, `hP`).

| minutes | teacher on | practice, rules held | practice |
|---|---|---|---|
| 0 to 10 | 35.1 s | 18.1 s | 14.2 s |
| 10 to 20 | 33.8 | 9.1 | 14.3 |
| 20 to 30 | 32.3 | 6.2 | 9.4 |
| 30 to 40 | 60.0 | 5.7 | 11.5 |
| 40 to 50 | 60.0 | 4.3 | 9.9 |
| 50 to 60 | 58.8 | 3.5 | 10.6 |

- *Teacher on* reaches the 60 s cap in five of six brains.
- *Rules held* falls by four fifths with no rule moved by practice. What changed is the vocabulary: each brain
  added between 12 and 66 situations in the hour, and the hold at the end follows the number added (added 12:
  25.0 s; 31: 6.3 s; 48: 4.2 s; 55: 3.5 s; 63: 3.1 s; 66: 3.6 s). A new situation takes its ground from a
  neighbour that had a good rule, is given 30 ticks of the look-ahead's commands to fit, and in this arm keeps
  that rule. The prediction that this arm stays near 20 s failed, and its failure is the finding.
- *Practice* does better than held rules, because it goes on moving the new situations' rules, and still slides
  from 14 s to about 10 s, the level at which the brain's own life flattens. Against the yardstick its moves head
  away from the regulator's rule from the tenth minute on (cosine 0.009 falling to -0.014, 49% then 46% of moves
  ending nearer; a random direction stays at 0.000 to 0.005). The prediction (under 15 s within 30 minutes,
  ending near 9 to 11 s) held.

So there are two losses, and they are separate. New situations arrive empty and displace good rules. And
practice has a level of its own, near 10 s on this rig, which it climbs to from below and slides to from above.

**Lever: a new situation inherits** (`recall_inherit`, off by default; hashes unchanged with it off).
Level 1: a new situation starts with the rule of the nearest situation that has one, written about its own
place, with that situation's spreads and a newborn's certainty. Level 2: also, when the vocabulary moves a
situation's place, the rule's constant moves with it, so the rule stays the same rule of the state. Neither adds
a constant. In a world where one linear rule is right everywhere, level 1 is exact.

Prediction, written before the runs (six taught brains per arm, one hour, level 2 of the miss throughout):
1. *Rules held, inherit 1*: no longer falls; the last ten minutes are above 12 s (control 3.5 s).
2. *Rules held, inherit 2*: within a few seconds of inherit 1; a clear gain would mean places move enough to
   matter.
3. *Practice, inherit 1*: ends above its control's 10.6 s but not at the teacher's level, since practice's own
   level is a separate loss.
4. *Teacher, newborns, inherit 1* (16 brains, 45 minutes; control 23.9 s): faster early, since each new
   situation starts from a fitted rule; above 30 s at the end.

Result (2026-12-26; `iH1`, `iH2`, `iP1`, `iT1`, `iT2`; typical stretch):

| minutes | teacher, newborns, as built | inherit 1 | inherit 2 |
|---|---|---|---|
| 5 to 10 | 3.2 s | 4.5 s | 8.4 s |
| 10 to 15 | 5.6 | 9.3 | 26.3 |
| 15 to 20 | 7.3 | 17.0 | 58.7 |
| 25 to 30 | 13.9 | 27.5 | 60.0 (the cap) |
| 40 to 45 | 23.9 | 51.0 | 60.0 |

| minutes | taught brains, rules held, as built | inherit 1 | inherit 2 |
|---|---|---|---|
| 0 to 10 | 18.1 s | 20.1 s | 41.2 s |
| 20 to 30 | 6.2 | 8.9 | 41.1 |
| 50 to 60 | 3.5 | 0.8 | 24.4 |

1. *Failed.* With level 1 alone the held arm splits: three brains hold 18 to 60 s at the end and three fall at
   once (0.6 to 1.9 s), and those three grew to 251 to 279 situations where the others have 149 to 191. An
   inherited rule whose place then moves is a wrong rule, and a wrong rule makes new states, which make new
   situations.
2. *Failed, in the lever's favour.* Level 2 is not a small addition: it is most of the effect. Held rules stay at
   41 s for half an hour and end at 24 s (control 3.5 s), with 150 to 184 situations. Places move enough that a
   rule tied to its place's old position is a different rule.
3. *Held.* Practice with level 1 ends at 10.8 s typical, level with its control (10.6 s), though three of six
   brains end at the cap and the mean is 19 s against 18 s. Practice's own level is a separate loss.
4. *Held and passed.* Under the teacher, newborns with level 1 reach 51 s at 45 minutes, and with level 2 the
   typical stretch is at the 60 s cap from the twentieth minute, where the stage as built is at 7 s.

Verdict: level 2 `WORKING`, loud, under a teacher and with rules held (16 and 6 brains). Level 1 alone is
`REGRESSION` with rules held and is not to be used without level 2. With both corrections of today the memory
learns a regulator that holds to the cap in twenty minutes from birth; this morning it could not learn it in 45.

*In flight, predicted before they ran* (level 2 of both levers): (a) practice on six taught brains for an hour
(`iP2`): ends above 15 s typical, between its control and the held arm, because practice's own level still
pulls; (b) the brain's own life, 14 newborns, four hours (`life_i2`; control `miss4h`, 5.4 s at two hours and
11.2 s at four): above the control from the first hour, at least 10 s at two hours and 20 s at four. If the life
is no better than its control, new situations were not what limited the brain's own practice, only what limited
a taught brain.

Result of (a) (2026-12-26; `iP2`, six taught brains, one hour): the prediction held. The typical stretch is 25.3,
29.1, 24.9, 21.0, 21.3 and 22.9 s by ten minutes (mean 30 s throughout; three brains end at 54 to 60 s, the
others at 11 to 30 s). Its control without inheritance went 14.2 to 10.6 s, so most of the slide that looked like
practice's own level was new situations arriving empty. Practice now neither improves a taught brain nor spoils
it. Against the yardstick it drifts slowly away: the gap between the rule's command and the regulator's at the
present state grows from 0.10 to 0.15 of the command range over the hour and 42 to 48% of moves end nearer.

Result of (b) (2026-12-26; `life_i2`, 14 newborns, four hours, the brain's own practice with no teacher, both
corrections at level 2; brains saved in `d8/life_i2` on the second machine): the prediction held, and loudly.

| Half hour ending at | Typical stretch | Mean | Worst brain's mean | Best brain's mean |
|---|---|---|---|---|
| 0.5 h | 2.0 s | 2.6 | 1.9 | 3.5 |
| 1 h | 4.0 s | 5.7 | 3.2 | 11.3 |
| 1.5 h | 6.1 s | 9.9 | 3.9 | 30.4 |
| 2 h | 9.6 s | 14.7 | 6.0 | 39.1 |
| 2.5 h | 15.4 s | 21.8 | 9.8 | 38.4 |
| 3 h | 20.5 s | 25.9 | 13.3 | 43.4 |
| 3.5 h | 24.7 s | 28.8 | 16.3 | 42.8 |
| 4 h | 26.5 s | 30.5 | 20.3 | 40.8 |

The control (`miss4h`, the first correction at level 1 and no inheritance) was at 5.4 s at two hours and 11.2 s
at four; the stage as built was at 9.5 s at four. At two hours the life is at 9.6 s, a hair under the 10 s
written, and at four it is at 26.5 s against the 20 s written. Every one of the 14 brains improves through the
whole life: the worst brain's mean rises in each half hour and ends at 20.3 s, above the best typical value any
earlier arm of this stage reached. Per brain, the typical stretch of the last half hour runs from 13 to 41 s.
Effort is 52 to 101 (the stage as built: 109) and the command is at its limit on 0.06 to 0.24 of ticks. The
curve has slowed (20.5, 24.7, 26.5 s) and has not stopped at four hours.

Against the yardstick the distance to the regulator's rule falls from 3.7 to 0.84 command ranges and the gap at
the present state from 0.55 to 0.17. The cosine of the moves crosses zero near 85 minutes and is -0.02 after it,
as in every earlier arm, yet the hold triples after that point. So the moves' direction against the regulator's
rule is not what the climb runs on in the later hours: the gap at the visited states keeps closing (0.24 to 0.17)
while the distance over all held states stays at 0.85. The brain is getting the command right where it is, and
that is not the same as being the regulator's rule everywhere.

What this arm does not separate: it differs from its control in two things, level 2 of the fit correction and the
inheritance. `miss2_4h` (level 2 of the fit correction alone, 16 newborns, in flight) is the arm between them.

Result of `miss2_4h` (2026-12-26, 16 newborns, four hours): its prediction held, level 2 of the fit correction
alone repeats level 1. Typical stretch by half hour 1.9, 2.9, 4.0, 5.5, 7.3, 9.6, 12.6, 13.1 s, against level 1's
1.9, 2.9, 4.0, 5.4, 7.9, 9.9, 11.7, 11.2 s; effort 81 against 77 to 85; the brains' last-half-hour typical values
run 8.9 to 25.5 s. The two curves lie on each other to within the spread between brains. So the step from 13 s to
26.5 s at four hours is the inheritance, and it shows from the first hour (4.0 s against 2.9 s) and widens.

Verdict: `WORKING` at signal strength for the brain's own life (14 brains, one world seed). The slow climb and
the flat curve of §13.2 were in large part new situations arriving empty; with them inheriting, the stage's own
practice gives the steady improvement the operator asked for, over four hours, in every brain. Open: where it
stops (a longer life), a second world seed, and whether these brains adapt to a changed rig (stage D8's test).

*In flight, predicted before it ran: hours five to eight of the same 14 lives* (`life_i2b`, resumed from
`d8/life_i2`, same flags, saved to `d8/life_i2b`). The last three half hours added 5.1, 4.2 and 1.8 s to the
typical stretch. Prediction: the climb continues and slows; the typical stretch at eight hours is between 30 and
40 s, the worst brain's mean keeps rising, and no brain's typical stretch falls below its value at four hours by
more than a quarter. A flat or falling curve from hour five would say the stop of §13.2 has only moved; the 60 s
cap reached by most brains would say there is no stop below the rig's own.

Result (2026-12-26; `life_i2b`, the 14 brains resumed in worlds drawn anew, hours five to eight): the number
predicted held (38.2 s typical in the last half hour) and the shape did not. Typical stretch by half hour 30.4,
35.7, 34.6, 35.0, 38.0, 41.6, 36.7, 38.2 s; mean 33.5, 35.7, 35.1, 35.8, 37.1, 38.3, 36.7, 36.7 s; the worst
brain's mean 26 to 31 s throughout. The climb ends in the fifth hour and the brains then hold a level near 36 s,
with the 60 s cap reached on about a third of stretches (1 800 of 5 600). Per brain the typical stretch of the
last two hours is 24 to 60 s: four brains are at the cap, five between 37 and 53 s, five between 24 and 30 s. No
brain falls back. Effort has risen with the hold, from 52 to 101 at four hours to 93 to 121 here (the regulator
on the encoders: 50), and the vocabulary still grows slowly (165 to 255 situations at four hours, 212 to 286 at
eight). Against the yardstick nothing moves in these four hours: distance 0.83 to 0.88, gap at the present state
0.17, cosine -0.025.

Reading: the stop of §13.2 has moved from about 9 s to about 36 s and is still a stop. It matches what the taught
brains showed (`iP2`): practice holds a brain at the place its own imagined grade likes best, 0.15 to 0.17 of the
command range from the regulator's rule, and that place holds for 20 to 60 s on this rig. What is left between
this and the cap is in the grade (one imagined second under the brain's own model), not in the memory's fit or
its vocabulary, and the rising effort says the place the grade likes is a rougher rule than the regulator's.

The second set of worlds repeats it (`life_i2wb`, the six brains of `life_i2w`, hours five to eight, worlds 7000
to 7005): typical stretch by half hour 26.8, 30.6, 38.1, 34.7, 30.6, 30.7, 32.1, 39.1 s, mean 31 to 37 s, effort
104 to 112; per brain 17 to 52 s over the four hours. The same level, reached in the same hour.

*In flight, predicted before it ran: is the level the grade's best place, or the noise of a fixed step around
it?* Practice moves a rule by a fixed step (0.3) along what fifty imagined pairs favour. A search with a fixed
step and a noisy direction does not settle on its optimum; it circles it at a distance set by the step, and at
the plateau 42% of moves end nearer the yardstick, which is what circling looks like. Probe with what exists:
seven eight-hour brains (`d8/life_i2b`, seeds 0 to 6) resumed for two hours in worlds drawn anew
(`--world_seed 9000`) with the step at 0.3 (`st30`, the control), 0.1 (`st10`) and 0 (`st0`, rules held). If
the level is the circling, the smaller step holds longer (typical stretch at least 8 s above the control over
the second hour) at lower effort, and rules held sit between. If the three are level, the plateau is the
grade's own best place and the step is not a lever. If a smaller step helps, the lever is not a smaller
constant but a step that shrinks with what the situation has seen (CLAUDE.md §5.5).

Result (2026-12-26; `st30`, `st10`, `st0`, seven brains each, two hours): the three are level. Typical stretch
over the second hour 38.0 and 36.1 s at step 0.3, 41.7 and 41.2 s at 0.1, 36.3 and 31.2 s with rules held; means
36, 38 and 35 s; effort 103 to 116 in all three; the same two brains are lowest in each arm (20 to 36 s). The
smaller step is 3 to 5 s above the control where 8 s was written, inside the half-hour-to-half-hour spread of
any one arm. Verdict: the size of practice's step is `NULL` on eight-hour brains (seven brains, two hours);
re-use context: a brain whose rules are still far from where its grade wants them, where a larger step early
could buy pace. The level is not the circling of a fixed step. With rules held the level also stays, so in these
hours practice is neither holding the brains up nor holding them down.

One more reading from the same runs: in these self-taught brains the imagined grade ranks the regulator's rule
for the present situation better on 0.34 to 0.36 of ticks, where brains taught by the regulator gave 0.67. That
is not evidence the grade is wrong: the instrument swaps one situation's rule while the brain's other 250 rules
stay its own, and a rule that fits the regulator's neighbours need not fit these.

**What the falls of eight-hour brains share** (2026-12-27; `tr8`: seven eight-hour brains, one hour, every acting
tick recorded with `--trace_dir`; 451 falls, 239 stretches to the cap; read by `falls.py` and `chat.py` in
`d8/` on the second machine). Each quantity is averaged over windows counted back from a fall and compared with
its value everywhere else.

| | elsewhere | 4 to 8 s before | 2 to 4 s | 1 to 2 s | 0.5 to 1 s | last 0.5 s |
|---|---|---|---|---|---|---|
| cart's distance from the middle, share of the rail's half | 0.21 | 0.20 | 0.20 | 0.30 | 0.50 | 0.52 |
| cart moving outward, share of ticks | 0.50 | 0.50 | 0.50 | 0.60 | 0.59 | 0.37 |
| lower link's lean (deg) | 2.3 | 2.3 | 2.3 | 2.5 | 3.3 | 13.4 |
| size of the command, share of its range | 0.61 | 0.62 | 0.62 | 0.59 | 0.54 | 0.56 |
| command at its limit, share of ticks | 0.26 | 0.27 | 0.26 | 0.25 | 0.24 | 0.33 |
| in a situation seen on fewer than 200 ticks | 0.012 | 0.010 | 0.012 | 0.028 | 0.098 | 0.45 |

Two readings. First, nothing announces a fall until two seconds before it, and what comes first is the cart
running outward, with the links still as upright as ever; rare situations come after, not before. Second, and
larger: the column "elsewhere" is not calm. While holding, the mean command is 0.61 of its range, it is at the
limit on a quarter of ticks, it flips sign at more than half range on 12% of ticks, and it changes by 0.46 of
the range from one tick to the next inside a situation and by 0.75 when the situation changes, which it does on
73% of ticks (the typical stay in a situation is one tick). The brains hold by chatter.

The sensor explains much of it. The encoders have 2400 counts a turn, so a rate taken as one tick's difference
moves in steps of 0.13 rad/s, and a rule with the regulator's gain on rate (46 to 51) turns one step into 0.4 of
the command range. The regulator itself pays for this: on the encoders its effort is 50.4, with ten times the
counts 17.5, with a hundred times 17.1, on the true state 10.5 (8 seeds, 600 s each; it holds to the cap in all).
By the rewrite rule (CLAUDE.md §1, step 2) the channel is checked before the policy.

*In flight, predicted before it ran: the brain on finer encoders* (an instrument, `--encoder_counts 24000`; eight
newborns, four hours, both corrections at level 2; `enc10`; control `life_i2`). If the coarse rate is what the
plateau is made of, effort at four hours is well under the control's (below 50 against 52 to 101) and the
typical stretch is at least 10 s above the control's 26.5 s. If hold and effort are unchanged, the chatter is the
memory's own (a rule per situation, changing every tick) and the lever is in how rules are read out, not in the
state they read. A finer encoder is not the lever either way: if the sensor is the limit, the lever is an
estimate of the rate that leans on the brain's own prediction where the reading is coarse.

Result (2026-12-27; `enc10`, `enc100`, eight newborns each, four hours): the prediction held, loudly.

| Half hour ending at | 2400 counts (`life_i2`) | 24 000 | 240 000 |
|---|---|---|---|
| 1 h | 4.0 s | 4.1 s | 5.7 s |
| 2 h | 9.6 s | 21.0 s | 21.9 s |
| 3 h | 20.5 s | 40.7 s | 57.1 s |
| 4 h | 26.5 s | 36.3 s | 60.0 s (the cap) |

With a hundred times the counts six of eight brains have their typical stretch at the 60 s cap over the last
third of the life (the other two 32 and 45 s) and the worst brain's mean in the last half hour is 41 s; effort is
27 to 79. With ten times the counts four of eight are at the cap, three at 38 to 53 s and one at 12 s; effort 31
to 97, six of the eight under 62. The level the stage reaches in eight hours on the rig's encoders it reaches in
two and a half on finer ones, and with fine enough encoders the stop is the rig's own cap. The plateau of the
eight-hour brains is in large part the coarse rate.

**Lever: an estimate of the links' angles and rates** (`rate_filter`, bench `--rate_filter 1`; off by default,
newborn and teacher hashes unchanged with it off: `7d9df9af2d32113a`, `d1c315a6b8c86f4a`). The rig keeps its
2400 counts. Each tick the brain's own prediction rule carries an estimate of each link's angle and one-tick
change forward, and the new encoder reading corrects it. The two gains come from two variances by the usual
recursion: the reading's, which is the encoder's step squared over twelve (the brain is given the resolution),
and the prediction's, which is adapted so that the mean square of the corrections equals what the two variances
say it should be. The estimate is then held within the encoder's step of the reading, where the true angle is
known to lie. The acting side (the memory's situation, its rules, imagined attempts, the look-ahead) reads the
estimate; the prediction rule goes on learning from the readings themselves, so only one thing changes. Nothing
is set to the signal's scale: the only constant is the pace at which the prediction's variance adapts. The form
is general (any body whose rates come from differenced, stepped readings), and it is the correction step of the
filter the model set of §13.1 already leans toward.

First look (four newborns, ten minutes): the corrections' mean square is 1.03 to 1.16 of its expected value, so
the two variances are consistent; the gain on the change settles at 0.46 of an angle correction.

*In flight, predicted before it ran* (`rf1`: 14 newborns, four hours, both corrections at level 2 and the
estimate on; control `life_i2`; the finer-encoder arms are the ceiling for what an estimate could give). If the
estimate recovers a good part of what finer encoders give: typical stretch above 20 s at two hours (control
9.6 s) and above 36 s at four (control 26.5 s), effort under 60 in most brains (control 52 to 101, mean 75). If
it is level with the control, the rule's prediction is not good enough to lean on, and the reading of the
corrections (their size against expected, per brain) says whether that is so.

Result (`rf1`), `REGRESSION` for this form of the lever, with the cause measured below. Typical stretch by half
hour: 1.8, 2.9, 3.6, 4.9, 6.7, 12.6, 13.8, 13.0 s, against the control's 2.0, 4.0, 6.1, 9.6, 15.4, 20.5, 24.7,
26.5 s. The prediction failed at both marks. Every brain still improves (late typical hold 6 to 37 s), effort is
29 to 89 (lower than the control's in half the brains), and the corrections stay consistent in every brain (1.01
to 1.13 of their expected size, gain on the change 0.42 to 0.47). So the estimate ran as designed and the lives
were slower with it.

*Instrument: the rate against the truth* (`--rate_err 1`, four newborns, ten minutes each arm; the rig's true
state is read by the bench only). Two references, because they answer different questions.

| rad/s rms, lower link / upper link | encoder's one-tick change | the estimate |
|---|---|---|
| against the true change over the tick | 0.053 / 0.076 | 0.030 / 0.038 |
| against the true rate at the tick's end | 0.16 to 0.22 / 0.09 to 0.11 | 0.14 to 0.18 / 0.07 to 0.09 |

- Against the change over the tick, the encoder's error is its stepping and nothing else (0.053 is the step's
  theoretical value), and the estimate halves it. Ten times the counts divide it by ten.
- Against the rate at the tick's end the encoder is three times worse than its stepping, and the estimate hardly
  helps. That difference is the half tick by which a one-tick change trails the rate while the cart's command
  chatters. It is not an error for the brain: the prediction rule is fitted from one-tick changes to one-tick
  changes and carries the last command as a feature, so the trailing is inside what it has learned.

So the estimate did what it claimed (half the stepping noise) and the lives got worse. What the first form
displaced is the likely cause. The prediction rule was fitted on raw readings together with its own last
residuals, which is already a filter in another form (the residual terms let the rule discount the stepping in
its inputs). The first form handed that rule cleaned inputs and zero residuals, inputs it was not fitted to, for
the look-ahead and for every imagined attempt. Re-use context for level 1: a prediction rule fitted on the
estimate's own outputs.

**Level 2 of the lever** (`--rate_filter 2`): only the memory reads the estimate. The prediction rule, the
look-ahead and the imagined attempts keep the readings and residuals they were fitted to; the present situation
handed to the memory (which rule to use, what command it gives, and the lessons it takes) is built from the
estimate. This is where the stepping should hurt: a situation's rule multiplies the rate by a gain, and the
later ticks of an imagined attempt already see the smooth states of the prediction rule, so practice tunes rules
on smooth states that are then applied to stepped ones. Identity: off `7d9df9af2d32113a` and level 1
`ab4a61c0ba5b2f77` (the same as the binary that ran `rf1`) are unchanged.

*In flight, predicted before it ran* (`rf2`: 14 newborns, two hours, level 2, control `life_i2`). If the memory
is where the stepping hurts: typical stretch above 6 s in the second half hour and above 15 s in the fourth
(control 4.0 and 9.6 s). If level with the control, halving the stepping is not enough to show and the lever
needs a better prediction to lean on; if below, the estimate's error (smaller, but carried from tick to tick
rather than fresh each tick) is worse for the memory than the stepping, and its makeup is read next.

Result (`rf2`), `NULL` on the length of a stretch at this power. Typical stretch by half hour: 1.9, 3.6, 5.4,
8.2 s against the control's 2.0, 4.0, 6.1, 9.6 s: level, a tenth below at every point, with 13 of 14 brains
improving as the control's do. The cart is worked less (effort 27 to 58 over two hours; `rf1`'s brains, also
quieter, 29 to 89 over four; the control's 52 to 101 over four, so the comparison of effort is by eye until
the control's two-hour figure is read). The estimate's error against the true change over the tick is 0.029 and
0.036 rad/s in every brain, against the encoder's 0.053 and 0.076. The prediction's middle branch held: halving
the stepping in what the memory reads does not show in how long the links stay up. Re-use context: an estimate
several times better than this one, if the probe below says the memory is where the stepping acts.

That leaves a question the finer-encoder runs did not separate. Finer encoders change two things at once: what
the memory reads when it acts, and the readings the prediction rule is fitted on (and so every imagined
attempt). The estimate only touches the first.

*Instrument, in flight, predicted before it ran: the memory reads the true state* (`--truth_z 1`, `tz1`: 14
newborns, two hours; the present situation handed to the memory is built from the rig's true angles and true
changes over the tick; the prediction rule, the look-ahead and the imagined attempts keep the rig's encoders).
This is the estimate's ceiling. If the stepping acts through the memory: typical stretch above 15 s in the
fourth half hour (control 9.6 s; ten times the counts gave 21.0 s). If level with the control, the encoder
limits the brain through the prediction rule and what is imagined with it, and the lever belongs there (what
the rule is fitted on), not in what the memory reads.

Result (2026-12-27; `tz1`, 14 newborns, two hours): level with the control. Typical stretch by half hour 2.04,
3.66, 5.74, 8.68 s against the control's 2.0, 4.0, 6.1, 9.6 s; the 14 last-third typical values are 5.8 to
14.2 s. Effort 25 to 70, at the limit on 0.02 to 0.12 of ticks. Verdict: `NULL` for a perfect reading of the
present situation by the memory, at this power; with `rf2` this closes the memory's reading as the place where
the encoder's stepping acts. The second branch of the prediction is the one to follow: the stepping limits the
brain through the prediction rule and what is imagined with it.

*Instrument, in flight, predicted before it ran: the other half of the split* (`--truth_z N` with N above 1:
the memory's present situation is read through encoders of N counts a turn, whatever the rig's are; `fz1`: 14
newborns, two hours, `--encoder_counts 240000 --truth_z 2400`, so the prediction rule, the look-ahead and the
imagined attempts read a hundred times the counts and the memory reads the standard ones). Check of the
instrument: on the standard rig `--truth_z 2400` gives the newborn identity hash `7d9df9af2d32113a`, bit for
bit, so the coarse reading is exactly the encoder's. Prediction: if the rule is where the stepping acts, the
typical stretch in the fourth half hour is above 15 s (a hundred times the counts everywhere gave 21.9 s at two
hours). If this is also level with the control, neither half carries the effect alone and it needs both: a
finer rule whose imagined states the memory can also read finely.

Result (2026-12-27; `fz1`, 14 newborns, two hours).

| half hour ending at | control | memory reads truth (`tz1`) | rule fine, memory coarse (`fz1`) | all fine, 100x (`enc100`, 8) |
|---|---|---|---|---|
| 0.5 h | 2.0 s | 2.04 s | 1.80 s | 2.18 s |
| 1 h | 4.0 s | 3.66 s | 3.42 s | 5.68 s |
| 1.5 h | 6.1 s | 5.74 s | 6.36 s | 11.82 s |
| 2 h | 9.6 s | 8.68 s | 12.20 s | 21.85 s |

The prediction's mark (above 15 s) was not met and neither was "level": 12.2 s at two hours, a quarter above
the control and a little over half the all-fine level; mean stretch 19.2 s against `tz1`'s 12.3 s. The 14
brains spread widely (last-third typical values 7.2 to 60 s; five above 20 s, six under 11 s). Verdict:
`PARTIAL`. A finer rule alone carries part of the effect, a finer memory alone carries none, and the two
together carry about twice what the rule does alone. So the stepping acts first through the prediction rule,
and the memory's reading matters only once the rule is fine. A lever has to change what both read.

That is what the first form of the estimate tried (`rf1`, `REGRESSION`), with a rule still fitted on the raw
readings. The faithful form is a rule fitted on, predicting and acting in the estimate's own outputs, the
estimate standing where the sensor stands. Before building it, its ceiling: the estimate halves the rate error
(0.030 against 0.053 rad/s), which is what encoders of twice the counts would give.

*Instrument, in flight, predicted before it ran: twice the counts* (`enc2`: 14 newborns, two hours,
`--encoder_counts 4800`). Prediction: 12 to 14 s at two hours (control 9.6 s, ten times the counts 21.0 s). If
it is under 11 s, halving the error everywhere buys too little to be loud, and an estimate has to do much
better than halve it (one that uses the brain's own prediction of the next reading, not only the readings'
history) before it is worth a lever. If it is above 14 s, the faithful form of today's estimate is the next
lever.

Result (2026-12-27; `enc2`, 14 newborns, two hours): typical stretch by half hour 1.96, 4.18, 7.92, 15.52 s
(control 2.0, 4.0, 6.1, 9.6 s; ten times the counts 21.0 s at two hours). Above the upper mark: halving the
stepping everywhere is worth six tenths more stretch at two hours, in all but one brain (last-third typical
values 7.6 to 60 s, twelve above 12 s). Effort 26 to 66. So an estimate that halves the error is worth a lever,
provided the rule, the imagined attempts and the memory all live in it. The faithful form is next.

**Lever: the estimate where the encoder stands** (`--rate_filter 3`, off by default; identity hash
`7d9df9af2d32113a` with it off and level 1's `ab4a61c0ba5b2f77` unchanged). The angle the brain takes as each
link's reading is its own rule's prediction of that reading, corrected by the reading with a gain from two
variances (the encoder's step, and the prediction's, adapted until the corrections are as large as the two
variances say) and held inside the encoder's step. Everything else follows from that angle as it would from a
finer encoder: the one-tick change, the rule's lesson and residuals, the look-ahead, the imagined attempts, the
memory. Nothing reads the rig's truth. First look (four newborns, ten minutes, `--rate_err 1`): error of the
one-tick change against the true one 0.037 and 0.049 rad/s where the encoder's is 0.053 and 0.075; gain on the
reading 0.74 to 0.77; corrections squared over expected 1.03 to 1.08. That is a cut of three tenths, less than
the half the earlier estimate reached (0.030, 0.038), because the angle now carries no separate rate state.

*In flight, predicted before it ran* (`rf3`: 14 newborns, two hours, both corrections). By error this is an
encoder about 1.45 times as fine, so the prediction is between the control and twice the counts: 11 to 13 s at
two hours (control 9.6 s, twice the counts 15.5 s). Level with the control or under it would repeat `rf1`, and
then a learned rule fed its own corrected outputs is what fails, whatever the error says. Above 13 s, the lever
is promoted to the four-hour life.

Result (2026-12-27; `rf3`, 14 newborns, two hours): above the mark and above the prediction.

| half hour ending at | control | the estimate where the encoder stands (`rf3`) | twice the counts (`enc2`, instrument) |
|---|---|---|---|
| 0.5 h | 2.0 s | 2.06 s | 1.96 s |
| 1 h | 4.0 s | 4.78 s | 4.18 s |
| 1.5 h | 6.1 s | 10.05 s | 7.92 s |
| 2 h | 9.6 s | 16.29 s | 15.52 s |

Mean stretch in the last half hour 23.6 s; the 14 brains' last-third typical values are 7.5 to 60 s, eleven
above 13 s and five above 27 s. Effort 33 to 110 (one brain at 110 and at the limit on 0.32 of ticks; the others
0.02 to 0.15). The estimate's error is the same in every brain and through the life: 0.037 and 0.047 to 0.048
rad/s against the encoder's 0.053 and 0.076. The prediction was low: by its error the estimate is worth an
encoder 1.45 times as fine and it gives what twice the counts gives. Verdict: `WORKING` as a signal (14 brains,
one world set, two hours): seven tenths more stretch at two hours from the brain's own readings, with nothing
handed over. What `rf1` lacked was the rule's lesson: there the rule was fitted on raw readings and fed cleaned
ones; here it is fitted on what it is fed. The lever is promoted to the four-hour life (`rf3w` below, and the
first world set continued as `rf3b`: `rf3` resumed for hours three and four; the estimate's two variances are
not in the brain file and settle again within seconds).

*In flight, started before `rf3` reported, on the idle second machine* (`rf3w`: 14 newborns, four hours, the
same flags, `--world_seed 1000`, so worlds no first-set brain met; its control is `life_i2w`, six brains in
worlds 1000 to 1005: 1.9, 3.8, 6.4, 10.8, 16.3, 19.4, 24.7, 25.5 s by half hour). If `rf3` passes its mark this
is the four-hour life in a second world set; if it fails, this run only confirms that in other worlds.
Prediction, conditional on `rf3` passing: above 20 s at three hours and above 35 s at four.

Result (2026-12-27; `rf3w`, 14 newborns, four hours, worlds 1000 to 1013).

| half hour ending at | control (`life_i2w`, 6) | the estimate (`rf3w`, 14) |
|---|---|---|
| 0.5 h | 1.9 s | 1.96 s |
| 1 h | 3.8 s | 4.66 s |
| 1.5 h | 6.4 s | 12.05 s |
| 2 h | 10.8 s | 19.28 s |
| 2.5 h | 16.3 s | 30.04 s |
| 3 h | 19.4 s | 32.47 s |
| 3.5 h | 24.7 s | 29.64 s |
| 4 h | 25.5 s | 19.88 s |

- The first mark held (32.5 s at three hours against 20 s written) and the second failed (19.9 s at four hours
  against 35 s written). The two-hour result repeats in other worlds (19.3 s; `rf3` 16.3 s; controls 9.6 and
  10.8 s), so with 28 brains in two world sets the gain to two hours is a finding short only of its
  perturbation test.
- The estimate brings the brains to the old plateau in half the time (30 s at two and a half hours; the control
  needs more than four) and does not lift it. They hold 30 to 32 s for an hour and then lose ground.
- The loss is not spread evenly. Last-third typical value against the share of ticks with the cart at its
  limit, brain by brain: the four brains at 60 s sit at 0.06 to 0.16; the six at 26 to 43 s at 0.14 to 0.29;
  the three under 19 s at 0.27 to 0.31. A brain that has come to drive the cart into its limit on a quarter of
  ticks falls sooner. That is the pattern of the 85% weight, where the two corrections wound newborns down once
  the cart had no room.

So the plateau has two parts. How fast a brain gets there was the encoder's stepping, and the estimate answers
it. Where it stops, and that it then declines, goes with the cart being driven to its limit, and the
corrections are the first suspect.

*In flight, predicted before it ran: the corrections after four hours* (two arms of ten, the first ten `rf3w`
brains resumed for two hours with the estimate: `rf3w_on` with both corrections as before, `rf3w_off` with both
off). If the corrections are what winds, the off arm's share at the limit falls and its typical stretch in the
second hour is at or above the on arm's. If the off arm is clearly lower, as it was for brains moved to 70%,
the corrections are cleared here too and the drift toward the limit is in the rules themselves (their growth
with practice), to be read next from a trace.

Result (2026-12-28; ten brains each, hours five and six).

| half hour of the continuation | corrections on (`rf3w_on`) | corrections off (`rf3w_off`) |
|---|---|---|
| first | 15.87 s | 3.10 s |
| second | 10.02 s | 1.84 s |
| third | 9.50 s | 3.60 s |
| fourth | 8.15 s | 3.38 s |

The second branch: the off arm is far lower, so the corrections are cleared here as they were at 70%. And the on
arm goes on losing ground, from 30 s at three hours to 8 s at six, with the cart at its limit on 0.20 to 0.46 of
ticks (0.06 to 0.31 two hours earlier). Practice past the third hour makes these brains worse.

*Read from what the runs already print: the size of command the rules ask for.* The bench reports the rules' own
command as a share of what the cart can deliver. Brain by brain, with the last-third typical stretch:

| run | rules' ask, share of the cart's range | typical stretch |
|---|---|---|
| `tz1`, two hours | 1.0 to 2.1 | 6 to 14 s |
| `rf3`, two hours | 1.1 to 2.2 (one at 3.8) | 7 to 60 s (that one 13.7 s) |
| `life_i2w`, four hours, no estimate | 1.9 to 2.1 | 13 to 37 s |
| `rf3w`, four hours: the four brains at 60 s | 2.0 to 2.7 | 60 s |
| `rf3w`, four hours: the three brains under 19 s | 2.9 to 3.5 | 10 to 18 s |
| `rf3w_on`, six hours | 2.4 to 3.5 | 4 to 60 s; every brain above 3.0 is under 9 s |

The ask grows with practice in every brain, the brains that hold longest sit near twice the cart's range, and
past about 2.7 the stretch shortens. The rules are being moved toward ever harder pushes, and beyond the cart's
limit a harder ask changes nothing that is sent except how often the cart slams from one limit to the other.

Why practice does this: an imagined attempt is run on readings without noise. Inside an attempt the brain's
rule predicts each next reading and the memory's rule reads that prediction as if it were the link. On such
readings a harder push is always at least as good, so the favoured adjustment leans that way and nothing ever
charges for it. On the rig the same rule reads a stepped, noisy rate, and a hard push on noise throws the cart
about. The error the brain should be reducing includes its own reading error; the imagined attempt leaves it
out. (The estimate made this show sooner by getting the brains to the plateau sooner.)

**Lever: imagined attempts read what the rig would give** (`--imagine_noise 1`, off by default; identity hash
`7d9df9af2d32113a` with it off). Inside an imagined attempt each reading of a link's change handed to the
memory's rule carries a draw of the brain's own prediction miss (the running mean square of the rule's
residuals, the brain's figure and not a constant); the imagined links themselves move as before. Every attempt
imagined on one tick gets the same draws, so two attempts still differ only by their adjustment.

*In flight, predicted before they ran* (ten brains each, two hours, on the second machine). `rf3w_in`: the
first ten `rf3w` brains continued as `rf3w_on` with the lever. Prediction: the ask stops growing and comes
back under 2.7 in most brains, the share at the limit falls, and the typical stretch in the fourth half hour is
above 20 s where `rf3w_on` has 8.2 s. `rf3n`: ten newborns with the estimate and the lever, against `rf3`
(2.06, 4.78, 10.05, 16.29 s by half hour). Prediction: the early climb is not slower by more than a fifth,
and the ask at two hours is under 2. If the continuation keeps declining, the growth is not the missing noise,
and the next reading is which adjustments are favoured in a brain at 3 times the range.

Result (2026-12-28; `rf3b`, the 14 `rf3` brains through hours three and four, first world set): level. Typical
stretch by half hour 16.9, 18.0, 15.4, 16.9 s (means 25 to 26 s); no climb after the second hour. Brain by
brain the picture is `rf3w`'s: four at 60 s with the ask at 1.9 to 2.8, the three weakest (3.9, 17.6, 18.5 s)
at 2.8 to 3.8 with the cart at its limit on 0.32 to 0.53 of ticks. Every brain's ask is above what it was at
two hours (then 1.1 to 2.2). The first world set stalls an hour sooner than the second did, and at a lower
level; part of that may be the continuation itself (the estimate's two variances start again), which the
second set's unbroken four hours did not have.

Result (2026-12-28; `rf3w_in` and `rf3n`, ten brains each, two hours).

| half hour | four-hour brains continued, control (`rf3w_on`) | with the lever (`rf3w_in`) | newborns, control (`rf3`, 14) | with the lever (`rf3n`) |
|---|---|---|---|---|
| first | 15.87 s | 5.78 s | 2.06 s | 1.92 s |
| second | 10.02 s | 5.40 s | 4.78 s | 3.94 s |
| third | 9.50 s | 5.62 s | 10.05 s | 9.36 s |
| fourth | 8.15 s | 7.52 s | 16.29 s | 16.90 s |

- *The four-hour brains.* The ask came back as predicted: 1.9 to 2.8 at the end against the control's 2.4 to
  3.5, and the cart at its limit on 0.13 to 0.32 of ticks against 0.20 to 0.46. The stretch did not follow in two
  hours: the mark of 20 s was missed (7.5 s). The lever costs a third of the level at once (5.8 s in the first
  half hour where the control has 15.9 s), then holds and rises a little while the control falls to meet it.
  Brain by brain the two arms end alike (three or four above 40 s, four under 10 s in each). `PARTIAL`: the
  lever stops and reverses the growth of the ask; it has not, in two hours, restored a brain that grew past it.
- *Newborns.* The early climb is unharmed (16.9 s at two hours against 16.3 s) and the ask at two hours is 1.1 to
  2.3 with the cart at its limit on 0.02 to 0.14 of ticks, as predicted but no different from the control at
  that age (1.1 to 2.2). Two hours is before the growth bites, so this arm has not yet tested the lever. Its
  test is the next two hours, where the control (`rf3b`) is level at 17 s.

*In flight, predicted before they ran* (second machine, two hours each). `rf3n_b`: the ten `rf3n` newborns
continued through hours three and four with the lever. Prediction: they climb where `rf3b` is level, typical
stretch above 25 s in the fourth half hour, ask under 2.7 in every brain. `rf3w_in2`: the ten `rf3w_in` brains
for two hours more. Prediction: the slow rise continues past the control's level, above 12 s in the last half
hour; level at 6 to 8 s would say a brain that grew past its best does not come back by this lever alone.

*In flight, predicted before it ran* (`rf3b_in`: the same 14 two-hour brains continued for two hours with
`--imagine_noise 1`; the control is `rf3b`). Prediction: a climb through the two hours where the control is
level, a typical stretch above 25 s in the fourth half hour, and no brain's ask above 2.7 at the end.

Result (2026-12-28; `rf3b_in`, the 14 two-hour brains, hours three and four with the lever).

| half hour | control (`rf3b`) | with the lever (`rf3b_in`) |
|---|---|---|
| first | 16.9 s | 17.2 s |
| second | 18.0 s | 14.8 s |
| third | 15.4 s | 24.9 s |
| fourth | 16.9 s | 30.1 s |

The prediction held on the stretch (30.1 s against the mark of 25 s) and on the ask in 13 of 14 brains (1.6 to
2.4; one at 2.9, the brain that came in at 3.8 and holds 5.4 s). Last-third typical values: six brains at the
60 s cap and thirteen above 32 s, where the control has four at the cap and seven under 30 s. The cart is at
its limit on 0.06 to 0.27 of ticks in those thirteen (control 0.10 to 0.53). No cost at the start: the first
half hour is level with the control, where the brains that had already grown past their best (`rf3w_in`) paid
a third at once. Verdict: `WORKING` as a signal (14 brains, one world set, one continuation): where the
control is level, the same brains with imagined readings as noisy as real ones climb, and the rules' ask stays
near twice the cart's range, the place the best brains were found. It is the first lever in this section that
changes where practice stops and not only how fast it gets there. Two things are not shown yet: that it holds
from birth (`rf3n_b`), and that the climb continues (`rf3b_in2`: these 14 for hours five and six; prediction,
typical stretch above 40 s in the last half hour and at least eight brains at the cap).

Result (2026-12-28; `rf3n_b` and `rf3w_in2`, ten brains each, two hours on the second machine).

| half hour | newborns with the lever, hours three and four (`rf3n_b`) | their control (`rf3b`, 14) | four-hour brains, lever hours three and four (`rf3w_in2`) |
|---|---|---|---|
| first | 26.4 s | 16.9 s | 11.2 s |
| second | 35.0 s | 18.0 s | 12.8 s |
| third | 47.4 s | 15.4 s | 13.6 s |
| fourth | 45.5 s | 16.9 s | 15.7 s |

- *From birth.* Both marks held with room: 45 s in the fourth hour against the mark of 25 s and the control's
  17 s, every brain's ask at 1.5 to 2.5. Every one of the ten brains ends with a last-third typical value of
  29 s or more (29, 34, 38, 39, 40, 47, 55 and three at the 60 s cap); the weakest brain's mean stretch is
  29.6 s, the strongest's 49.8 s. The cart is at its limit on 0.06 to 0.27 of ticks. This is the result the
  section was after: a brain with both levers from birth climbs through four hours with no stall, and the
  spread between brains has closed.
- *Brains that had grown past their best.* The mark held (15.7 s against 12 s): a steady rise through all four
  half hours, from 5.8 s when the lever came on to 15.7 s four hours later, asks 1.9 to 2.5. They do come back
  by this lever alone, slowly.

Verdict for `--imagine_noise 1` on top of `--rate_filter 3`: `WORKING`, three arms agreeing (24 brains
switched at two hours or raised with it, two machines, one world set each). Not yet a finding: the unbroken
life from birth in fresh worlds, at 20 brains, is the powered run.

Result (2026-12-28; `rf3b_in2`: the 14 brains of `rf3b_in` for hours five and six, both levers, laptop).
Typical stretch by half hour: 37.3, 39.0, 40.6, 32.3 s (mean stretch 36.2, 36.0, 37.6, 34.1 s; 0.99 of the time
is spent in stretches of 5 s or more). The prediction had two parts. The cap count held: eight of 14 brains end
with a last-third typical value at the 60 s cap (the other six: 7.7, 19.0, 34.2, 36.6, 36.9, 39.4 s). The level
did not: above 40 s in the last half hour was predicted and 32.3 s was measured, after one half hour at 40.6 s.
These brains rose from 17 s to 30 s in hours three and four and are level near 37 s in hours five and six; the
last half hour is a fifth under the one before, inside the spread between half hours seen in every arm here and
not a decline on this evidence. The asks stay at 1.7 to 2.4 in thirteen brains; the one at 2.73 is the brain at
7.7 s, with the cart at its limit on 0.42 of ticks against 0.10 to 0.28 in the rest: the same pairing of a large
ask with short stretches as before, now in one brain of 14 and not in most. Verdict: `PARTIAL` against its
prediction. A brain that received the second lever at two hours levels near 37 s with eight of 14 at the cap;
the brains raised with both levers from birth were at 45 s by hour four (`rf3n_b`), so the level may depend on
what the first two hours without the lever left in memory. The powered run, from birth, is the one that says.

*In flight, predicted before it ran: the powered life* (`best20`: 20 newborns, six hours unbroken, both levers
with both corrections, `--world_seed 2000`, worlds no earlier brain met; second machine). Predictions: typical
stretch above 30 s by three hours and above 40 s in the fourth hour; no half hour after the fourth more than a
fifth under the one before it; at six hours every brain's last-third typical value above 20 s and at least
half the brains at the cap. A decline after hour four in most brains would say the growth of the ask is slowed
by the lever and not stopped.

Result (2026-12-28; `best20`, second machine, 15 h 20 min of wall time for 20 six-hour lives on 20 cores).

| half hour | typical stretch | mean stretch | weakest brain's mean | strongest brain's mean | time in stretches of 5 s or more |
|---|---|---|---|---|---|
| 1 | 1.9 s | 2.4 s | 1.5 s | 3.8 s | 0.22 |
| 2 | 3.9 s | 6.3 s | 2.4 s | 15.5 s | 0.73 |
| 3 | 7.3 s | 13.3 s | 3.4 s | 32.5 s | 0.92 |
| 4 | 15.4 s | 23.1 s | 5.6 s | 41.3 s | 0.97 |
| 5 | 28.5 s | 32.1 s | 10.6 s | 53.4 s | 0.99 |
| 6 | 46.7 s | 39.8 s | 21.3 s | 56.0 s | 0.995 |
| 7 | 45.8 s | 38.7 s | 14.6 s | 54.6 s | 0.99 |
| 8 | 56.7 s | 42.4 s | 20.2 s | 53.8 s | 0.996 |
| 9 to 12 | 60.0 s (the cap) in each | 44.3, 43.5, 43.8, 43.1 s | 28.2, 30.3, 28.7, 23.5 s | 57.6, 55.5, 53.8, 55.2 s | 0.997 |

Every prediction held. The typical stretch is 46.7 s in the sixth half hour (mark: above 30 s by three hours),
45.8 and 56.7 s in hour four (mark: above 40 s), and no later half hour falls a fifth under the one before
(the largest step down is 46.7 to 45.8 s). At six hours every brain's last-third typical value is above 20 s
(the lowest is 24.4 s) and 13 of 20 are at the 60 s cap, a fourteenth at 59.6 s (mark: at least half); the
other six are at 24.4, 32.4, 33.2, 39.4, 43.4 and 45.7 s. The rules' ask ends at 1.4 to 2.2 times the cart's
range in every brain, with the cart at its limit on 0.03 to 0.14 of ticks: the ask does not grow past the
place the best brains were found, through six hours. From hour four on more than half of all stretches end at
the cap and not at a fall, so the typical value reads the cap; the mean stretch, level at 43 to 44 s, and the
weakest brain's mean, 23 to 30 s, are the figures that still move.

Verdict: `WORKING`, at the power of a finding for the claim it tests: 20 newborn brains, 20 worlds none had
met, one unbroken life each, every mark written before the run. A new brain with both levers learns to hold
the two links from scratch, climbs without a stall or a decline, passes a typical stretch of 40 s before three
hours and is at the cap in most brains by five. What it does not yet carry is the (d) test, a perturbation in
mid-life with recovery read; that is the one run left on these saved brains. Not claimed: that every brain
reaches the cap (six of 20 have not at six hours, and their curves are level, not rising).

*In flight, predicted before it ran: the disturbance test on the 20 six-hour brains* (the (d) test owed above;
`best20`'s saved brains resumed for one hour each, same flags, worlds none of them met (seed + 5000), three
arms: `b20_ctl` the unchanged rig; `b20_tap` a tap of 0.3 rad/s on both links every 5 s of a stretch, the tap of
stage D8; `b20_d45` disturbance 0.45 in place of 0.3. The bench prints every stretch with `D2_HOLDS=1`, an
instrument, so a tap's outcome can be read: a stretch that ends within 1.5 s after a multiple of 5 s counts as
lost to that tap, and the unchanged arm gives the rate at which stretches end in the same windows with no tap.)
Predictions. *Unchanged:* mean stretch 38 to 48 s and at least 11 of 20 brains with a last-third typical value
at the cap, as in the last hours of the life. *Taps:* at least four taps in five are survived (the stretch runs
on past 1.5 s after the tap), against fewer than one window in 20 ending a stretch on the unchanged rig; mean
stretch 12 to 25 s from the first quarter hour, the last quarter hour within a fifth of the first, no brain
under 3 s. Stage D8's brains (9 s on the unchanged rig) kept two thirds of their level under this tap and did
not learn from it; the same is expected here. *Disturbance 0.45:* mean stretch 8 to 14 s in the first quarter
hour (the 14 four-hour brains kept a fifth, 6.6 of 33.5 s), the last quarter hour not under the first and less
than a fifth above it. What would count against the hold: fewer than half the taps survived, or a brain that
falls to under 3 s and stays there.

Result (2026-12-28; `b20_ctl`, `b20_tap` on the second machine, `b20_d45` on the first; 20 brains, one hour
each; every stretch read from the `HOLD` lines).

| arm | mean stretch by quarter hour | typical stretch, first and last quarter | last-third typical value per brain | the rules' ask; cart at its limit |
|---|---|---|---|---|
| unchanged | 42.2, 40.7, 39.9, 37.7 s | 58.7, 42.2 s | 9 of 20 at the cap, lowest 12.7 s | 1.5 to 2.2; 0.06 to 0.21 of ticks |
| tap of 0.3 rad/s every 5 s | 14.0, 12.9, 11.9, 12.1 s | 10.6, 10.2 s | 5.6 to 18.4 s | 1.5 to 2.4; 0.07 to 0.22 |
| disturbance 0.45 | 4.3, 3.5, 3.4, 3.4 s | 3.2, 2.3 s | 1.4 to 6.2 s, ten brains under 2.5 s | 1.5 to 3.3; 0.10 to 0.30 |

Taps: of 13 136 taps met, 4 614 ended the stretch within 1.5 s: 0.65 survived. On the unchanged rig 0.02 of the
same windows end a stretch.

Against the predictions.
- *Unchanged: narrowly failed.* The mean is in the range written for three quarters and a hair under it in the
  fourth (37.7 against 38); nine brains are at the cap where at least 11 were predicted. The mean slides
  through the hour; the continuation below asks whether that goes on.
- *Taps: half held.* The level is as written (12 to 14 s, the last quarter within a fifth of the first, no brain
  under 3 s). Survival is not: two taps in three, where four in five were predicted. A tap ends a stretch 17
  times as often as the same window does with no tap, and the brains learn nothing about the taps in an hour,
  as stage D8's brains did not. The brains keep a third of their level (stage D8's kept two thirds of a level
  five times lower: 6.3 of 9 s).
- *Disturbance 0.45: failed, and on the side that counts against the hold.* The brains start at 4.3 s, a tenth
  of the unchanged level where a fifth to a third was written, slide to 3.4 s and half of them end under 2.5 s.
  The lever landed (the estimate's gain moved from 0.73 to 0.81 and stays consistent, the upper link's rate
  error rises from 0.06 to 0.08 rad/s). The four-hour brains without today's second correction kept 6.6 s on
  this rig and climbed to 7.7 s; these, seven times better at 0.3, are worse at 0.45. The ask climbs past the
  2.7 at which stretches shorten in several brains (up to 3.3) and the cart is at its limit on up to 0.30 of
  ticks: the growth of the ask that the second correction stopped at 0.3 returns at 0.45.

Verdict for the (d) test: `PARTIAL`. Recovery from a sudden event is shown at two taps in three, with no
collapse and no learning. The hold is fitted to the roughness it was raised in: half as much again leaves a
tenth of it, and an hour of life there does not win any back. Claimed: 20 newborn brains learn to hold two
links to the cap in the world they are raised in. Not claimed: a margin against a rougher world. Not yet
tried, and what would say whether this is a property of the brain or of its upbringing: 20 newborns raised at
0.45 from birth (the newborns raised under taps in stage D8 ended where tapped veterans did), and a slower
return to 0.3 after the hour at 0.45, to read whether the hour cost anything.

*Predicted before it ran: back to the world they were raised in* (`b20_back`: `b20_d45`'s saved brains, one
hour at disturbance 0.3, worlds seed + 7000; the recovery half of the test). Prediction: the hour at 0.45 cost
little, mean stretch 25 to 40 s in the first quarter hour and at least 35 s in the last; the brains whose ask
passed 2.7 come back slowest. A mean under 20 s in the last quarter would say a rougher hour damages the
memory and does not only exceed it.

Result (2026-12-28; `b20_back`, 20 brains, one hour): mean stretch by quarter hour 23.4, 25.5, 26.8, 28.1 s
(typical 15.8, 18.8, 20.0, 21.8 s); six brains at the cap in the last third, the lowest at 7.4 s; the ask back
to 1.5 to 2.3 in every brain (it had reached 2.1 to 3.3 at 0.45). The prediction failed in size and held in
direction: the first quarter is just under the range written (23.4 against 25) and the last is 28 s where at
least 35 was written, above the 20 s that would have said damage without return. The rough hour cost about a
third of the level (28 against 38 to 42 s on the unchanged arm) and the brains win it back at about 1.6 s a
quarter hour, rising in every quarter. So the (d) test reads: a rougher world exceeds the hold and moves the
memory; returned to their own world the brains recover, slowly, as they learned. Verdict unchanged, `PARTIAL`,
with the recovery half now shown in direction and not yet to the full level (one hour).

*Added while the third arm ran, predicted before it ran: the unchanged arm carried two hours further*
(`b20_ctl2`, from `b20_ctl`'s saved brains, worlds seed + 7000). The unchanged arm's mean stretch read 42.2,
40.7, 39.9, 37.7 s by quarter hour, a slide of about three standard errors after six level half hours in the
life. Prediction: it is the new worlds and chance, and the mean over the next two hours sits between 36 and
44 s with no half hour under 34 s. A mean that goes on down below 34 s would say the brains decline in their
seventh to ninth hour, and the claim of a level curve would stop at six hours.

Result (2026-12-28; `b20_ctl2`, 20 brains, hours eight and nine of their lives): the prediction held. Mean
stretch by half hour 38.3, 39.6, 41.2, 42.0 s, typical 44.5, 48.3, 53.9, 53.4 s; 11 of 20 brains at the cap in
the last third and the lowest at 30.1 s (24.4 s at six hours); the ask 1.6 to 2.2. The slide in the seventh
hour does not go on. Over nine hours the mean sits between 38 and 44 s from hour three and the weakest brain
rises.

*In flight, predicted before it ran: a second world seed* (`life_i2w`: six newborns, four hours, the same flags,
`--world_seed 1000`, so each brain meets a world no first-seed brain met). Prediction: the same shape, every
brain improving through the life and the typical stretch above 15 s at four hours. A brain that stalls below 5 s
would say the first seed's result leaned on its world.

Result (2026-12-26; `life_i2w`, six newborns, four hours, worlds 1000 to 1005): the prediction held. Typical
stretch by half hour 1.9, 3.8, 6.4, 10.8, 16.3, 19.4, 24.7, 25.5 s, the first seed's curve to within a second
and a half at every point (2.0, 4.0, 6.1, 9.6, 15.4, 20.5, 24.7, 26.5). The six brains' last-half-hour typical
values are 34.8, 26.0, 13.2, 37.1, 26.5 and 25.1 s; none stalls. The bench's world seed changes the disturbance,
the hand and the taps; the brains' own random draws are those of seeds 0 to 5 as before. Twenty lives in two
sets of worlds now give the same curve, which meets the count for a finding; the changed-rig test below is the
perturbation half.

*In flight, predicted before it ran: the 14 four-hour brains on a changed rig* (stage D8's test with today's
brains; `d8/life_i2` resumed for two hours with the same flags on the upper weight at 85% (`i2_m85`) and on
disturbance 0.45 (`i2_d45`); the unchanged control is `life_i2b`'s first two hours; the stage's own brains are
the table of stage D8). Predictions. Upper weight 85%: the brains still collapse at first (below 1.5 s in the
first quarter hour), because the prediction rule is plain least squares with four hours behind it and nothing
today touched it; they may climb a little where stage D8's brains gained a tenth of a second, since new
situations now arrive with a neighbour's rule, but they end below 3 s. Disturbance 0.45: they start near a third
of the unchanged level (6 to 10 s) and climb through the two hours by at least a fifth, where stage D8's brains
went 2.72 to 3.08 s. If the heavier weight is recovered from, the stiffness of the prediction rule is not what
held stage D8's brains down.

Result (2026-12-27; `i2_m85`, `i2_d45`, the 14 four-hour brains, two hours each).

| resumed on | typical stretch, first quarter hour | last quarter hour | mean, first and last | stage D8's brains, first and last |
|---|---|---|---|---|
| upper weight 85% | 0.44 s | 0.54 s | 0.49, 0.63 s | 0.56, 0.70 s |
| disturbance 0.45 | 4.98 s | 5.22 s | 6.59, 7.71 s | 2.72, 3.08 s |
| the unchanged rig (`life_i2b`) | 30.4 s | 35 s | 33.5, 35.8 s | 9.08, 8.74 s |

- *The heavier upper weight.* The prediction held and there is nothing more to say for it: every brain collapses
  to under half a second and gains a tenth of a second in two hours, exactly as stage D8's brains did. A brain
  three times as good on the old rig is no better on this one. Today's corrections are in the memory; what
  holds the brains down here is the prediction rule that no longer forgets, as written in stage D8, and the
  model set of §13.1 is the lever built for it (not on in these runs).
- *The rougher disturbance.* The brains start a little under the range written (4.98 s against 6 to 10) and the
  climb is smaller than written: 5% in the typical stretch and 17% in the mean over two hours, where a fifth
  was predicted. In 12 of the 14 the last-third typical value is above the whole run's. They hold twice as long
  as stage D8's brains on the same rig and learn at the same slow pace. A sixth of the unchanged level is what
  survives a disturbance half as large again.

Read with the trace of the falls above: a brain that holds by chatter on a coarse rate has little margin, and a
rougher disturbance takes what there is. Verdict for the perturbation half of the finding: the gain of today's
two corrections carries to a rougher world (twice stage D8's level, 14 brains) and does not carry to a changed
body (level with stage D8). The two open items this names are the ones already open: the margin (the rate the
rules read) and the prediction rule's forgetting (the model set).

*In flight, predicted before it ran: the same 14 brains on the heavier weight with the model set on*
(`i2_m85ms`: `--surprise_z 3 --model_set 3 --model_shelf_first 1 --model_keep_memory 0.5`, two hours). In §13.1
every brain promoted a new model on this change within minutes and started its memory anew. Prediction: the same
here, and from there each brain climbs as a newborn of today's stage does on a harder rig: a typical stretch
above 2 s in the last quarter hour (0.54 s without the set), still rising at the end. If it stays under 1 s, the
model is not what holds a brain down on this rig and the rig itself is the next thing to read (a newborn's life
on it).

Result (`i2_m85ms`): the test did not test the set, because the set never acted. No brain promoted a new model
(0 of 14; surprise stayed at 0.2 to 0.7 against the threshold of 3, although the challenger's error was 0.77 to
0.88 of the driving rule's). The curve is the run without the set: 0.44 → 0.54 s over two hours, at the limit on
0.33 to 0.56 of ticks. This is not a verdict on the set. A four-hour brain of today's stage adapts its
prediction rule fast enough that the change never reads as a surprise, where the D8 brains of §13.1 did promote;
what differs between them (the surprise's baseline after four hours of this practice) is open. The regulator
holds this rig to the cap (effort 8.7 on true state, 62 on the encoders), so the rig is holdable.

*In flight, predicted before it ran: newborns on the heavier weight* (`nb_m85`: 14 newborns, four hours, both
corrections at level 2, `--mass_share 0.85`). Prediction: they climb as on the standard rig but slower, a
typical stretch above 2 s at two hours and above 5 s at four, where the four-hour brains moved here reached
0.54 s. If so, what holds a moved brain down is what it carries (its memory's rules and their situations), and
the lever is how much of the memory to keep after a change. If newborns also stay under 1 s, this weight is
beyond what this brain learns at all and the changed-rig tests need a milder change.

Result (2026-12-27; `nb_m85`, 14 newborns, four hours): the prediction failed, in a way neither branch wrote
down. Typical stretch by half hour: 1.06, 1.72, 2.08, 1.80, 1.66, 1.60, 1.56, 1.52 s. The brains climb for an
hour and a half and then lose ground through every later half hour, in all 14 (last-half-hour typical values
1.38 to 1.80 s; the best brain's mean falls from 4.18 s to 2.12 s). The cart is at its limit on 0.16 to 0.29 of
ticks and effort is 88 to 115, the highest of any run in this section (the regulator holds this rig at 62 on
the same encoders). Two things follow.

- A newborn here holds three times as long as a four-hour brain moved here (1.5 s against 0.54 s), so part of
  what holds a moved brain down is what it carries. That half of the prediction stands as a signal.
- On this rig practice does not give steady improvement: it gives a peak and a slow decline with the cart
  driven harder. This is the first rig on which today's stage gets worse with experience, which makes it the
  bench for whatever winds up. Candidates, none yet tested: the two corrections (both raise how hard the rules
  are pushed after a miss), the spreads the attempts are drawn with, the memory's growth past what the rules
  can follow. `NULL` is not the word; verdict `REGRESSION` over time, on this rig, cause open.

*In flight, predicted before they ran: two one-factor arms from `nb_m85`* (ten newborns each, three hours).
`nb_m85p`: the same weight with both corrections off (plain stage D7). If the corrections are what winds, this
arm is lower early but does not decline after its peak. If it declines the same way, the cause is in the stage
itself and the corrections are cleared. `nb_m70`: both corrections on, upper weight 70%. Prediction: the climb
continues past two hours, typical stretch above 4 s at three hours; a peak and decline here too would say the
decline is general to any rig harder than the standard one and only slower to show there (the standard rig's
plateau at hours 5 to 8 would then be the same thing).

Result (2026-12-27; ten newborns each, three hours).

| half hour ending at | 85%, both corrections (`nb_m85`, 14) | 85%, corrections off (`nb_m85p`) | 70%, both corrections (`nb_m70`) |
|---|---|---|---|
| 0.5 h | 1.06 s | 1.12 s | 1.44 s |
| 1 h | 1.72 s | 1.70 s | 2.44 s |
| 1.5 h | 2.08 s | 1.96 s | 4.94 s |
| 2 h | 1.80 s | 2.04 s | 9.27 s |
| 2.5 h | 1.66 s | 2.00 s | 13.07 s |
| 3 h | 1.60 s | 1.96 s | 13.36 s |

- *Corrections off at 85%.* The arm rises to 2.0 s and stays there: no decline (ten brains' last-third typical
  values 1.74 to 2.30 s; at the limit on 0.18 to 0.20 of ticks against 0.23 to 0.29 with the corrections). The
  first branch held: on this rig the corrections are what winds. They push the rules harder after a miss, and on
  a rig where the cart is already at its limit on a fifth of ticks, harder is worse. Signal (10 against 14
  brains, one world set). Either way this weight has a ceiling near 2 s for today's stage; the regulator holds it
  at effort 62, so the ceiling is the brain's.
- *Weight 70%.* The prediction held: the climb continues, 9.3 s at two hours (the standard rig: 9.6 s) and 13.1 s
  at two and a half, with every brain's last-third typical value between 9.0 and 22.7 s. The last half hour is
  level with the one before it, earlier than on the standard rig (20.5 s at three hours), and effort is 53 to
  109. So 70% is a changed body this brain learns, and is the weight for the changed-rig test.
- Re-use context for the corrections at 85%: a form whose push is scaled by how much room the cart has left (the
  share of ticks at the limit is the brain's own reading) would be the gated version, per the rule that the gate
  is the design.

*In flight, predicted before it ran: the 14 four-hour brains moved to 70%* (`i2_m70`: `life_i2` resumed for two
hours, the same flags, `--mass_share 0.70`). Newborns on this weight reach 9.3 s in the same two hours.
Prediction: the moved brains drop at first (typical stretch below 5 s in the first quarter hour, from 26 s),
climb through the two hours, and end between 3 and 9 s, under the newborns, because at 85% what a moved brain
carried held it to a third of a newborn's level. If they end above the newborns' 9.3 s, four hours on one body
are worth something on a mildly different one, which is the continual-learning case this bench is for.

Result (2026-12-27; `i2_m70`, the 14 four-hour brains, two hours on 70%): the prediction held in each part.
Typical stretch by quarter hour: 3.96, 4.68, 5.24, 5.92, 5.68, 5.77, 5.86, 6.18 s (means 6.1 to 9.2 s).

| time on the 70% weight | moved four-hour brains | newborns (`nb_m70`) |
|---|---|---|
| first half hour | 4.3 s | 1.44 s |
| 1 h | 5.6 s | 2.44 s |
| 1.5 h | 5.7 s | 4.94 s |
| 2 h | 6.0 s | 9.27 s |

- A moved brain is worth something at once: 4 s in its first quarter hour, where a newborn needs an hour and a
  quarter to get there. That is the first changed-body result on this bench where experience carries.
- It then stops. The moved brains climb for an hour and hold near 6 s for the second; the newborns pass them at
  about an hour and a half and are at 13 s by three hours. Twelve of the 14 moved brains end under the
  newborns' two-hour level (last-third typical values 3.4 to 9.7 s; two at 17 s).
- The moved brains drive the cart harder than any newborn: effort 95 to 128, at the limit on 0.19 to 0.37 of
  ticks (newborns on the same weight 53 to 109 and 0.07 to 0.28).

Verdict: `PARTIAL` for carried experience on a mildly changed body: an immediate head start, then a stall under
what a fresh brain reaches. The stall is the thing to remove. The 85% arms above point at one candidate: with
the cart at its limit on a quarter of ticks, the two corrections wound newborns down, and these brains sit at
the same share.

*In flight, predicted before it ran: the same move with the corrections off* (`i2_m70p`: `life_i2` resumed for
two hours on 70%, plain stage D7). If the corrections are what stalls a moved brain, this arm keeps climbing
through the second hour and ends above 9 s with the cart at its limit less often. If it also holds near 6 s,
the stall is in what the brain carries (the prediction rule that no longer forgets and the memory's old rules),
and the lever is the model set or how much of the memory to keep.

Result (2026-12-27; `i2_m70p`, the 14 four-hour brains, two hours on 70%, corrections off): the second branch,
and more. Typical stretch by quarter hour 1.92, 1.88, 2.18, 2.70, 2.98, 3.46, 3.06, 3.24 s, against 3.96 to
6.18 s with the corrections on; at the limit on 0.16 to 0.24 of ticks. The corrections are not what stalls a
moved brain: without them it starts at half the level and ends at half the level. They are cleared here and
remain suspect only at 85%, where the cart has no room. The stall is in what the brain carries. By the
operator's call of 2026-12-27 this line (plasticity after a body change: node decay and baking after a plateau,
the prediction rule's forgetting, how much memory to keep) is parked behind the main endpoint, a new brain
learning the two-link rig from scratch. Bench for when it is taken up: `life_i2` moved to 70%, newborn curve
`nb_m70`, the mark to beat 9.3 s at two hours.

**Instrument: how the imagined grade ranks the regulator's rule** (part of `--yard 1`). On each tick of practice
the present situation's rule is also imagined a tenth of the way to the regulator's and all the way, and both are
compared with the rule as it is, in spreads of that tick's imagined sums. Four taught brains under practice, 15
minutes (holding 31 to 41 s): a tenth of the way is graded better on 0.54, 0.52 and 0.51 of ticks, all the way on
0.49, 0.46 and 0.44, and all the way costs 0.2 to 0.5 spreads on average, while the adjustment the attempts
favour saves 0.4 spreads by the same grade. The grade does not prefer the rule that holds for 60 s to the rule
that holds for 30. Over one imagined second the two look alike, and what separates them happens later.

*Next, predicted before it ran: the length of the imagined attempt* (`--imagine_ticks` 50 (the stage's), 150,
300; two taught brains each, rules held, ten minutes; read from the same instrument). If the grade is blind
because it is short, a longer attempt ranks the regulator's rule better: the share of ticks on which all the way
is better rises above 0.6 at 300 ticks. If it stays near a half, the imagined second and third are not accurate
enough to carry the difference (the probe of §13.2 found the imagined error 27 times the real one by one
second), and a longer look needs something other than a longer imagined run.

Result (2026-12-26; two taught brains per length, rules held, holding 45 to 58 s): the premise was wrong, and
the length does not matter. All the way to the regulator's rule is graded better on 0.67, 0.66 and 0.65 of ticks
at 50, 150 and 300 imagined ticks, and a tenth of the way on 0.68, 0.67 and 0.66. With the rules as the teacher
left them the grade does prefer the regulator's rule, two ticks in three, at the stage's own length. In the
practice arm it did not (0.44 to 0.49) because there practice had already moved the rules to where its own grade
is best, a place 0.15 of the command range from the regulator's that holds about as long. So the grade is not
blind. It has an optimum of its own near the regulator's, and practice sits at it. The reading of the practice
arm above ("does not prefer the rule that holds for 60 s") is corrected by this.

*Next, predicted before it ran: does practice climb faster when situations share a rule?* Under a teacher the
memory reaches the cap in 20 minutes; by practice a newborn is at 3 s after an hour. One difference is that a
teacher's command is evidence for a rule on every tick, while an imagined attempt moves only the present
situation's rule, one of some 150 to 300. A cheap reading with what exists: a coarser vocabulary (`--recall_mie`
3, about 50 situations; 10, two situations) pools the moves. Three newborns each, one hour, both corrections at
level 2; the control is `life_i2`'s first hour at the stage's 0.3. If dilution over situations is what slows
practice, the coarse arms are well ahead at one hour (above 6 s at `mie` 3, above 10 s with two situations). If
they are level or behind, the pace is set by how little one move knows, not by how many rules share the moves.

Result (2026-12-26; `pm3`, `pm10`, three newborns each, one hour). With about 45 situations the typical stretch
is 2.6 s at 20 minutes and 5.2 s at 40, twice the pace of the stage's vocabulary, and then it stops (4.7 and
5.2 s in the last two bins) with the cosine against the yardstick already negative. With two situations the
brain never leaves 1.0 s, and through the whole hour its imagined grade ranks the regulator's rule worse than its
own on 0.66 to 0.73 of ticks. The prediction held in its first half and failed in its second: sharing moves buys
early pace and costs the ceiling, and it is not what sets the pace.

The second arm carries the reading that matters. A brain that falls in a second has a model made of falls, and
that model's imagined second says a rule that holds for a minute is worse than one that falls. Taught brains
that hold for 50 s rank the same rule better on two ticks in three. The grade is as good as the model, and the
model is as good as the holding it has seen. That is a loop a newborn has to climb, and it is slow at the bottom.

*Next, predicted before it ran: a shorter imagined attempt for a newborn* (`--imagine_ticks` 20 and 30, three
newborns each, one hour; the stage's is 50; control `life_i2`'s first hour). The probe of §13.2 found the
imagined error equal to the real one up to tick 20 and 27 times it by tick 50. If the noise of the later ticks is
what misleads a young brain's grade, the short arms climb faster (above 5 s at one hour, the control near 3.3 s)
and rank the regulator's rule better early (above 0.45 in the first 15 minutes, against 0.34). If they are no
faster, the first 20 ticks do not carry enough of what separates rules.

Result (2026-12-26; `it20`, `it30`, three newborns each, one hour): the prediction failed, and its last sentence
understates how. With 20 imagined ticks the brain stays at 1.46 to 1.50 s for the whole hour and its grade ranks
the regulator's rule better on 0.10 of ticks; with 30 ticks it creeps from 1.58 to 1.74 s and the share is 0.19;
the stage's 50 ticks gives 0.34 in a newborn. A short attempt does not merely carry less: it prefers the wrong
rule nine times in ten. The regulator's rule spends error now (it moves the cart hard) to save it later, and a
sum over less than a second sees the spending and not the saving. So the length of the attempt is a real axis
for a young brain, in the direction opposite to the one predicted, even though taught brains showed none between
50 and 300 ticks.

*Next, predicted before it ran: a longer imagined attempt for a newborn* (`--imagine_ticks` 100 and 150, three
newborns each, one hour). Two things pull against each other: a longer sum sees more of the saving, and the
imagined run is less true the longer it goes. If the first wins, the long arms rank the regulator's rule better
early (above 0.45 in the first 15 minutes) and are ahead of the control at one hour. If the second wins they are
level or behind, and the stage's 50 ticks is near the best a plain sum over an imagined run can do.

Result (2026-12-26; `it100`, `it150`, three newborns each, one hour): the second wins. The typical stretch at
one hour is 1.70 s with 100 imagined ticks and 1.30 s with 150, against 4.0 s at the stage's 50 (`life_i2`).
The grade does rank the regulator's rule a little better than at 50 ticks (all the way is better on 0.39 to 0.43
of ticks at 100 and 0.39 to 0.41 at 150, against 0.34), short of the 0.45 written. But the adjustment the
attempts favour now saves 0.13 to 0.19 spreads at 100 ticks and 0.07 to 0.15 at 150, where it saved about 0.4 at
50, and the cosine of the moves against the yardstick is 0.01 against 0.035. A longer imagined run adds more
disagreement between the fifty draws than it adds difference between rules, so each move knows less. With the
short arms (wrong rule preferred) and these (right rule faintly preferred, moves nearly blind) the stage's 50
ticks is near the best a plain sum over an imagined run does for a newborn. Verdict on attempt length as a lever:
`NULL` in both directions at three brains, one hour; re-use context: a brain whose model is good past one second
(a taught or late brain ranks the same at 50 and 300), or a grade that ends the sum with a learned outlook
instead of running longer.

**Instrument: each move of a rule against the regulator's rule** (`--yard 1`; 2026-12-26). The regulator is one
linear rule over the brain's six situation quantities (the session reads its gains: -133.9, -393.5, -46.2, -50.7,
-21.9, -26.6, the same numbers the offline fit of the dump gave, which checks the instrument). In each situation
that rule is a point in the same seven numbers the situation's own rule is. For every move imagined attempts make
the bench records the distance from the situation's rule to the regulator's, the size of the move, the cosine
between the move and the direction of the regulator's rule, whether the move ended nearer, and the cosine of a
random direction as a control (it must average zero). Sizes are in the situation's own measure, the
root-mean-square difference of command over the states it has held, in command ranges. The instrument has its own
random generator and reads nothing back: the newborn hash is unchanged with it on. The regulator is a yardstick
here and not a target; a rule could hold as well and sit elsewhere, so a small cosine is not by itself a fault.

First three minutes of four newborns: distance 3.7 command ranges, move 0.0085, cosine 0.035, 56% of moves end
nearer, 0.00015 closed per move, random direction -0.001.

Prediction for a two-hour life (6 newborns, stage D7, level 2), written before it ran: the cosine stays positive
and under 0.1 and the share of moves that end nearer stays between 0.52 and 0.60; the distance falls over the
life but stays above 1 command range at two hours; and the cosine falls toward zero as the hold flattens. If the
distance does not fall while the hold rises, the brain is finding rules that are not the regulator's and the
yardstick says little.

Result (2026-12-26; `yardnew`, 6 newborns, two hours, by 15-minute slices of holding; the hold rose 1.7 to 6.1 s):

| slice | distance | move | cosine | moves that end nearer | random direction |
|---|---|---|---|---|---|
| 1 | 3.73 | 0.0096 | 0.033 | 0.560 | 0.004 |
| 5 | 2.60 | 0.0115 | 0.035 | 0.557 | 0.001 |
| 9 | 2.05 | 0.0120 | 0.026 | 0.540 | 0.004 |
| 13 | 1.71 | 0.0119 | 0.017 | 0.523 | -0.002 |
| 17 | 1.54 | 0.0123 | 0.008 | 0.504 | -0.001 |
| 21 | 1.34 | 0.0123 | -0.001 | 0.489 | 0.002 |
| 23 | 1.31 | 0.0125 | -0.003 | 0.486 | 0.000 |

The prediction held in each part. Practice does head toward the regulator's rule, weakly (a cosine of 0.03 in
seven numbers, where a random direction gives 0.000 to 0.004), the distance falls by two thirds, and the pull
is gone by about 100 minutes with the rules still 1.3 command ranges away. The distance overstates the gap where
both rules are past the cart's limit, so the instrument now also records the gap between the two commands at the
state the brain is in, both stopped at the limit (0.70 of the command range in a newborn's first three minutes,
55% of moves closing it).

### 13.3 E4: varied starts

Each attempt begins with the hand placing both links within 2° of upright (a scaffold). The brain therefore
practises staying up and rarely practises getting back from far away. The team behind the skateboarding humanoid
(Bhatt et al., 2026) found the same in RL: a policy always started in the ideal stance learned the trick and never
learned to get ready, and varying the start was what taught it. The arm: the hand places the links anywhere within
a wider cone (10°, then 20°), sized first on the true-model regulator as in §12.9. Read on both rigs: stretches from
near starts, the share of far starts recovered, and the tap test of D8. A brain raised on varied starts that
shrugs off taps would be the loud result.

**First reading (2026-12-24; 8 seeds; stage D7 brain; a 30-minute life with the hand placing the links within 2°,
5° or 10°, each brain then saved and resumed for 10 minutes with the hand at 2° and at 5°; `--start_deg`,
`--save`, `--resume`; run directory `~/xaq_pcart_runs/e4`).** The true-model regulator on the encoders holds 13 of
20 starts at 5° and 8 of 20 at 10° (§12.2), so 10° is past what can be held half the time.

| life lived with the hand at | median stretch in that life, first and last 5 min | attempts in the life | tested at 2°: median, mean (s) | tested at 5°: median, mean (s) |
|---|---|---|---|---|
| 2° | 1.56, 2.40 s | 6 444 | 2.56, 3.03 | 1.78, 2.22 |
| 5° | 1.20, 1.84 s | 8 100 | 2.76, 3.40 | 1.90, 2.45 |
| 10° | 0.78, 0.90 s | 13 857 | 2.52, 3.00 | 1.80, 2.30 |

- **A wider start costs nothing later.** A brain raised at 10° has stretches under a second for its whole life and
  twice as many falls, and on the common test it ties the brain raised at 2° at both test angles.
- **5° leads at both test angles, by less than the spread between seeds** (mean 3.40 s against 3.03 s at 2°, seed
  means 2.8 to 5.0 against 2.5 to 3.7). A signal at most at n = 8; it ties until run at 16 or more.
- **No brain is better at the angle it was raised at.** Raising at 5° does not buy more at the 5° test than at the
  2° test. What transfers is the general skill near upright, and the wide starts add no skill of getting back.
- Read with §13.9: the brain does not yet learn recovery from being started further out, at these angles and this
  life length. The graded start as a route to the swing-up is therefore not supported by this reading. The lever
  it leaves is the one §13.9 named first, a plan longer than the look-ahead.
- Verdict: **NULL at this power** (8 seeds, 30 minutes, the test itself goes on learning for its 10 minutes).
  Re-use context: retry with a longer life, with starts given a turning rate as well as an angle, and with the tap
  test of D8 as the reading; and once the brain has a second motor, where the regulator holds from 20°.

### 13.4 E5: more than one motor

Today the brain chooses one number per tick. It draws 400 candidate command sequences and the memory proposes one
command per situation. On the duck a command is 14 numbers, and a search that needs 400 draws for one may need far
more for several. The cart can answer this cheaply with a second motor: a small torque at the joint between the
links. Stages: the rig with the second motor and its truth reading (does the true-model regulator use it, and how
much easier is the task); then the brain unchanged except for the width of its command; then the read-out the duck
needs, which is how hold time falls as the draws are cut from 400 to 100 to 25 with one motor and with two. If the
search does not scale, the memory has to carry more of the choice and the search less, and that is a design
decision better taken on the cart.

**E5, stage 0: the rig with a second motor and its truth reading (2026-12-23; n = 20 seeds × 60 s, disturbance 0.3;
instruments only, no brain).** `PendulumCart2Params::joint_max` (0 = no second motor, the default; the rig's gates
pass with it off) adds a motor at the joint. Its command is the torque over the upper weight's mass and the upper
link's length, in m/s², so that 5 m/s² is the torque that holds the upper link still at a lean of about 30°.
`PendulumCart2Reference2` is the regulator for the two commands, from the true model as before. Bench:
`pendulum_cart2_bench --row --controller lqr2_enc --joint_max 5`.

| the regulator, on the encoders | start within 2°: held 60 s, of 20 | 5° | 10° | 20° | tap 0.5 rad/s every 10 s | tap 1.0 | tap 2.0 | cart command, RMS (m/s²) | joint command, RMS |
|---|---|---|---|---|---|---|---|---|---|
| cart alone | 20 | 13 | 8 | 4 | 1 | 0 | 0 | 7.1 | |
| cart and joint, limit 2 m/s² | 20 | 20 | 20 | 11 | | | | 2.3 | 0.46 |
| cart and joint, limit 5 | 20 | 20 | 20 | 20 | 20 | 20 | 0 | 2.3 | 0.46 |
| cart and joint, limit 15 | 20 | 20 | 20 | 20 | 20 | 20 | 0 | 2.3 | 0.48 |

With the model in hand the second motor turns a narrow task into a wide one: every start within 20° is held, taps
three times the size are survived, and the cart is worked a third as hard. The joint motor itself does little
(under a tenth of its limit). So for the brain the two-motor rig is an easier body with a harder choice: two numbers
per tick instead of one. That is the duck's condition, and it separates the two things one motor confounds, the
difficulty of the task and the width of the command. Next stage: the brain with a command two wide.

### 13.5 E6: the RL reference on the same rig

An instrument, never part of the brain: a standard RL method (PPO) trained on this rig in simulation, given the
same readings the brain gets and a reward for keeping the links up. Two numbers are read against the brain. First,
the experience needed to reach a given hold time. Second, the hold time after each of D8's changes, with the policy
frozen and with it allowed to keep training. This shows, on our own bench, how far ahead RL is in skill and whether
the brain is ahead in adapting. It needs an RL library and PyTorch, which are not installed on this machine;
installing them is the operator's decision.

### 13.6 E7: seeing a fall coming

An instrument, no behaviour changed. From the brain's own numbers (the cost of its best imagined second, the
prediction rule's recent error, the situation's novelty), how long before a fall can the fall be called, at what
rate of false alarms? The truth is the falls themselves. If the fall can be called a few tenths of a second ahead,
the same signal is what a robot would use to step off.

### 13.7 E8 and E9: the port and the scale

E8 is a reading of the code: list what in `PendulumCart2Brain` and `PendulumCart2Recall` is written for this rig
(the 25 features of the prediction rule, the six numbers that make a situation, the single command) and what is
already general, so the duck gets a port and the list of what to make general first.

**E8, the reading (2026-12-23).** The memory is close to general already; the brain around it is written for this rig.

| part | what is written for this rig | what a port needs |
|---|---|---|
| prediction rule (`features`, 25 of them) | hand-chosen terms in the sine and cosine of each link's angle, the angle between the links, and the command, two outputs | a rule whose inputs are found, not chosen: per-situation linear rules over the raw readings (the form §11.6 measured on one pole), so no term is written by hand |
| the error (`tick_error`) | "both links up and still, cart near the middle", as four named terms | the expectation as a vector of preferred readings with a weight each, handed in by the body |
| the situation (`state`, six numbers) | the six are chosen by hand; the number six is a constant of the memory (`Z`) | the width as a parameter; the body hands in the vector |
| the memory's rule per situation | one command (a scalar `u`), seven weights | a command of any width: one row of weights per motor |
| the search | sequences of one number, 400 of them | E5 decides its form |
| the situation EPM, its scaling, the imagined attempts, save and resume | nothing | nothing |

The first row is the deepest. A hand-written feature list is the kind of knowledge of the body this project means
the brain to earn, and on the duck nobody can write it. It is also tied to E2: per-situation prediction rules are one
of the two candidate answers to an old brain that cannot re-learn.

**E8a: a prediction rule nobody wrote (2026-12-23; a signal: 10 seeds teach, 10 grade; instruments, no brain).**
Three readers added to the stage D1 bench (`pendulum_cart2_d1`, §12.2's protocol unchanged): `raw`, one linear rule
over the readings as they come (the two encoders' angles, their last changes, the two commands; no sine, no cosine,
no products); `raw+p`, the same with the rule's own last error; and `raw+p, by situation`, a real EPM over the four
readings with one such rule per situation it earns. RMS error in degrees against the true angles, lower link / upper
link.

| reader | inputs | falls, 1 min each seed: 5 ticks ahead | 12 ticks | falls, 10 min: 5 ticks | 12 ticks | tumbling, 10 min: 5 ticks | 12 ticks |
|---|---|---|---|---|---|---|---|
| the hand-written rule (`coupled_d+p`, the brain's) | 25 | 0.68 / 0.67 | 2.52 / 2.58 | 0.68 / 0.68 | 2.41 / 2.60 | 10.6 / 15.4 | 183 / 455 |
| one raw rule (`raw+p`) | 9 | 1.27 / 2.35 | 9.0 / 19.6 | 1.25 / 2.32 | 8.8 / 19.1 | 21.1 / 27.6 | 63 / 83 |
| **raw, one rule per situation** | 9 each | 0.68 / 0.73 | 2.70 / 2.56 | **0.59 / 0.58** | **2.18 / 2.17** | **9.2 / 13.5** | **30 / 50** |
| the true model from the readings | | 1.65 / 0.83 | 4.06 / 2.33 | 1.65 / 0.83 | 4.03 / 2.38 | 5.3 / 7.3 | 17.5 / 26.9 |
| the true model from the true state (floor) | | 0.31 / 0.32 | 1.37 / 1.41 | 0.31 / 0.32 | 1.38 / 1.42 | 0.31 / 0.34 | 1.29 / 1.58 |

Situations earned: 99 after one minute a seed, 263 after ten, 313 when tumbling.

- After one minute of falls the per-situation raw rules equal the hand-written rule. After ten they are better, and
  better at 12 ticks than the true model started from the encoder readings. The hand-written rule does not improve
  with more data; the per-situation rules do, because the vocabulary keeps growing.
- One raw rule alone is two to seven times worse, so the situations carry the result, not the raw inputs.
- When the links tumble, the hand-written rule rolled 12 ticks ahead runs away (183° and 455°); the per-situation
  rules do not.

This is the form a port needs, and it is §11.6's single-pole result holding on two links. It has not driven a brain:
the next step is the brain's prediction rule replaced by this one, off by default, read against stage D7 at 30
minutes, and then read on the heavier weight, where rules that are local may also re-learn locally (E2).

**E8b: the brain on the rule nobody wrote, first reading (2026-12-23; a signal, 8 seeds × 240 s, no memory, the stage
D2 brain).** `SituationRule.hpp` is the reader of E8a as a class with its widths given at construction (nothing in it
names a pendulum). `PendulumCart2BrainOptions::rule_kind = 1` (bench `--rule_kind 1`) has the brain predict with it;
0, the default, leaves every number as it was (hash `5114e65e27f9e3e7`, the stage D2 life's). A brain with
`rule_kind 1` cannot be written to a file yet.

| the brain's prediction rule | median stretch (s) | mean (s) | cart command, RMS (m/s²) | one-tick rule error (deg) |
|---|---|---|---|---|
| written for the rig, 25 terms | 1.50 | 1.63 | 13.2 | 0.114 |
| nobody's: raw readings, one rule per situation | 1.32 | 1.41 | 32.8 | 0.117 |

The brain acts on it at once, a little below the hand-written rule and working the cart much harder. Why the cart is
worked harder is not yet read (the search may be exploiting a rule that changes at each situation's border). Next:
stage D7 on it for 30 minutes, 16 seeds.

**Stage D7 on the raw rule (2026-12-24; 16 seeds, 30 minutes, imagined attempts with the command renewed every tick;
second machine; hashes raw `024cc41f4ca646aa`, hand `998593f9112eeb9c`). Median stretch by five minutes:**

| the brain's prediction rule | 1 | 2 | 3 | 4 | 5 | 6 | cart effort | one-tick rule error (deg) |
|---|---|---|---|---|---|---|---|---|
| written for the rig, 25 terms | 1.54 | 1.81 | 2.00 | 2.10 | 2.22 | 2.42 | 48 | 0.112 |
| nobody's: raw readings, one rule per situation | 1.24 | 1.42 | 1.50 | 1.58 | 1.66 | 1.76 | 45 | 0.112 |

- **The raw rule learns in every bin and stays behind: PARTIAL.** It ends at about three quarters of the
  hand-written rule's stretch, and the gap widens (0.30 s in the first five minutes, 0.66 s in the last). The worst
  hand-rule seed's last bin (mean 2.42 s) is above the best raw seed's (2.14 s).
- **One-tick error does not separate them** (0.112° both), and under this stage the cart is worked equally hard
  (45 against 48; the harder driving of the look-ahead row above is gone once the memory drives). What separates
  them must be what the imagined attempts use the rule for: rolls of seconds, across the borders between
  situations, where a rule that changes at each border is at its weakest. The many-ticks-ahead error of the raw rule
  near upright is the reading to take before any lever (§13.7's table read it for falls, not for held stretches).
- For the port: the rig-written terms are still worth about a quarter of the stretch on the task they were written
  for. The raw rule is the one that will exist on the duck, so this is the gap a port starts with.
- **That reading, taken** (`--imagine_probe 50`, stage D7, 4 seeds, 15 minutes, about 3000 probes a rule; a signal).
  Miss of the imagined lean against what happened, lower / upper link, in degrees:

  | Ticks ahead (seconds) | Hand rule, memory drives the imagined rig | Raw rule, same | Hand rule replayed over the commands sent | Raw rule, same |
  |---|---|---|---|---|
  | 1 (0.02) | 0.19 / 0.10 | 0.17 / 0.11 | 0.18 / 0.10 | 0.17 / 0.10 |
  | 5 (0.1) | 0.74 / 0.40 | 0.81 / 0.48 | 1.10 / 0.41 | 1.06 / 0.45 |
  | 10 (0.2) | 1.60 / 1.02 | 1.93 / 1.26 | 2.96 / 1.34 | 2.87 / 1.36 |
  | 20 (0.4) | 3.56 / 3.06 | 4.62 / 4.10 | 14.5 / 11.1 | 13.6 / 10.1 |
  | 30 (0.6) | 6.24 / 6.27 | 8.01 / 8.76 | 50 / 43 | 45 / 38 |
  | 50 (1.0) | 16.8 / 16.9 | 24.7 / 29.3 | 231 / 157 | 151 / 104 |

  1. The prediction held: identical at one tick, the raw rule a quarter to a half further off from 10 ticks on when
     the memory drives the imagined rig. One confound: the raw brain's stretches are shorter (838 of 2836 probes still
     going at 50 ticks against 1474 of 3018), so its probes sit nearer a fall, where any rule is worse.
  2. Replayed over the commands that were sent, with nothing correcting it, both rules are useless past about 15
     ticks, and equally so. This is the rig, not the rule: the commands sent were answers to the real readings, and
     an upright two-link rig multiplies a small miss about tenfold every 0.2 s.
  3. **For the planner past the look-ahead:** either rule can be trusted for about 0.3 s (under 2.5° of miss) and for
     neither is a second of open roll meaningful. A swing-up takes about 3 s. So a plan cannot be a command sequence
     rolled once through the rule and then executed. It has to be a few candidate ways of acting, each carrying its
     own correction (the memory's per-situation rules are that form), kept from tick to tick and regraded against the
     readings as they arrive, which is the operator's framing of the search (candidates weighed and updated over
     time), applied to plans as the model set applies it to models.
- **The situation map read as a predictor** (an instrument: `pendulum_cart2_d2 --trace_dir`, read by
  `bench/pendulum_cart2_map_probe.py`; 8 four-hour brains, 40 more minutes on their own rig, about 470 situations
  a brain). The question was where a plan's long view can come from if not from the rolled rule. For each entry
  into a situation (a dwell counts once), what followed that situation in the first two thirds of the 40 minutes
  predicts what follows it in the last third.

  | Ahead (s) | Stretch ended by then | Skill at saying so: the map | Same, from the size of the lean alone | Lean miss, lower link: map | "as now" | "the mean" |
  |---|---|---|---|---|---|---|
  | 0.1 | 0.4 % | +0.28 | +0.06 | 1.98° | 2.09° | 2.71° |
  | 0.2 | 0.8 % | +0.35 | +0.13 | 2.21° | 3.24° | 2.76° |
  | 0.5 | 2.3 % | +0.36 | +0.20 | 2.72° | 4.19° | 2.86° |
  | 1.0 | 5.6 % | +0.36 | +0.12 | 2.96° | 4.03° | 2.96° |
  | 2.0 | 13 % | +0.19 | +0.05 | 3.06° | 3.96° | 3.04° |
  | 3.0 | 21 % | +0.11 | +0.03 | 3.09° | 4.04° | 3.07° |

  (Skill: the share of the base rate's squared error removed, 0 = no better than the base rate. Lean miss is the mean
  absolute miss where the stretch goes on; the rule's rows above come from another probe and may be measured
  differently, so the comparison between the two tables is of size, not of decimals.)

  1. **Where the links will be: the map knows nothing past half a second,** and neither does anything else. From
     0.5 s on its miss is the mean's. A held rig wanders about 3° around upright and forgets where it was within a
     second. Against that, the rolled rule at one second is 17° off, several times worse than saying "about
     upright": past 0.3 s the rule is not a weak predictor of pose but a misleading one.
  2. **Whether the stretch will have ended: the map knows, out to seconds.** It removes a third of the base rate's
     error out to one second and a fifth at two, and at every distance two to four times what the size of the lean
     gives. The situation the brain is in carries a warning of the fall that the lean alone does not (it has the
     rates and the cart in it). Ticks left in the stretch, capped at 5 s: the situation explains 18 % of the
     variance (7 to 25 % by brain).
  3. So the long view exists in the memory in one form only: not where a way of acting leads, but whether what
     followed this situation before was a fall. That is the second term the planner's weight needs (§13.7, 3), and
     it is also E7's first reading: a fall is seen coming from the situation, with skill, a second ahead.
  4. What this does not show. The map was read under the brain's settled behaviour on an unchanged rig; a plan
     that acts differently visits situations whose record was made by other behaviour. And two levers close to
     this have failed here: a value taught on what followed (§12.4, `REGRESSION`) and commands weighted by what
     followed each tick (§12.5, `NULL`). What differs now: the record is per situation the EPM earned and counted
     by entries, it grades the end of an imagined 0.3 s under a way of acting and never a single tick's command,
     and this probe measured its skill before anything was built on it. `WORKING` as an instrument, n = 8; the lever
     is not built.

E9 is a design question recorded here so it is not lost: RL's lead comes largely from thousands of simulated lives
at once. Whether several lives can feed one brain (one memory written by many rigs, or saved brains merged) decides
whether this brain can use simulation at that scale. No experiment is planned until E3 says what limits one life.

**The route into a situation, and the map's links followed forward** (operator's question, 2026-12-24;
`cpp_core/bench/pendulum_cart2_path_probe.py`, the same eight traces, the same teaching and grading split; an
instrument). A situation holds six numbers (the lower link's lean, the fold, both turning rates, the cart's place and
speed), so rates are in it. The map probe asked only what had followed a situation, whatever the way into it. This
probe asks two more things: whether the situation before it improves the forecast, and whether following the map's
own links forward, one tick a step, with "the stretch ended" as a last state, gives the forecast that counting gives.
Skill at "the stretch has ended within H":

| Ahead | Counted, by situation | Counted, by situation and the one before | Links followed, over situations | Links followed, over (one before, situation) |
|---|---|---|---|---|
| 0.1 s | 0.28 | 0.28 | 0.31 | 0.33 |
| 0.2 s | 0.35 | 0.36 | 0.35 | 0.39 |
| 0.5 s | 0.36 | 0.39 | 0.30 | 0.38 |
| 1.0 s | 0.36 | 0.38 | 0.26 | 0.36 |
| 2.0 s | 0.19 | 0.18 | 0.13 | 0.19 |
| 3.0 s | 0.11 | 0.09 | 0.08 | 0.11 |

(470 situations and about 6,400 routes a life; 85% of graded entries came by a route seen five times or more.)

- The route adds a little to the count (0.36 to 0.38 or 0.39 between half a second and a second) and nothing past two
  seconds, where it has too few examples of each route.
- Following links over single situations is as good as counting for 0.2 s and falls behind after that (0.26 against
  0.36 at one second). A situation alone is too coarse a state to be stepped forward 50 times.
- Following links over routes matches the count at every horizon and beats it under 0.5 s. So the operator's reading
  holds on this data: with the way in as part of the state, a walk along the map's links is a simulation that
  forecasts as well as a direct record does, at one second, where the prediction rule is 17° off.
- What the walk offers that the count cannot: its links can be kept by command. That turns it from a forecast into
  something the brain can ask "and if I push the other way?" of, at the scale past the rule's 0.3 s. It is the
  natural form for lever B, and for a hierarchy: the EPM's own transition record, used as the slow model.
- Do the links differ by command? Read the same day, the same traces: each situation's entries split by whether
  the commands of the next five ticks were above or below that situation's usual. The forecast does not improve
  (skill 0.357 to 0.359 at one second), and the two halves of a situation differ by 0.01 in their chance of a fall
  where situations differ from one another by 0.17. `NULL` in this context, and the context is the reason: these
  brains send nearly the same command every time they are in a situation, so their lives hold almost no examples of
  "the other push". A map of links by command has to be taught by a life that varies what it does within a
  situation, and the amount of variation needed is the open design question for lever B.

**A neighbour to steer toward** (operator's proposal, 2026-12-24; design, not built). The by-command reading above
leaves the map with no record of "the other push". The proposal supplies the alternative another way: take the
situations next to the present one, walk the map forward from each, and steer the cart toward the neighbour with
the better outlook. The map says which place is better; the prediction rule, good for 0.3 s, says how to get there.
No link by command is needed. A first reading from the same traces, taking as neighbours the situations that usually
follow the present one (seen 20 times or more): a situation has about 7 of them, and by entries the chance of a
fall within a second is 0.048 after the usual one, 0.015 after the best and 0.112 after the worst. There is a
threefold difference to steer on. This is lever A with its form changed from a penalty on where an imagined attempt
ends to a place to aim at, and the change matters: the penalty is the same for every attempt that ends in the same
situation, so it grades most attempts identically and the rest by a jump, while a place to aim at pulls on every
attempt by its distance. Cautions: the outlook of a neighbour was recorded for bodies that arrived there the usual
way; and the neighbour must be within reach in 0.3 s, which the rule can check.

### 13.8 Order

E1 finishes on its own (about a day of machine time for the newborn brains). E2 and E3's readings are short and run
as soon as cores are free. E4 and E7 are small builds. E5 is the largest build and the most useful for the duck. E6
waits on the operator. The duck opens when E2, E3 and E5 have answers; E4, E6 and E7 can overlap with it.

### 13.9 E10: from hanging (operator's question, 2026-12-23)

Raising the links from hanging and holding them is far harder than holding, and it tests three things the holding
task cannot. No command inside the 0.32 s look-ahead brings hanging links nearer upright, so the cart has to swing
them away first, several times: the move-away-first case of §12.4 at full scale, and a direct test of whether the
memory and the imagined attempts extend the horizon. Hanging is where the rig rests, so a fall resets itself and the
hand of §12 (a scaffold) is gone. And the whole task lives far from upright, where the hand-written prediction rule
runs away and the raw per-situation rule of §13.7 does not.

- **The error.** The one preference the brain already has, upright. The memory credits a situation by how near
  upright the seconds after it came, so a swing that reaches 90° scores above one that reaches 60° from the first
  minute. An energy term added to the cost is the textbook method and is not used: it is the answer written in.
- **Stage 0, a truth reading (instrument).** A planner given the true model: can it raise the links at all inside
  the rail and the 15 m/s² limit, one link and two, cart only and with the joint motor of §13.4? This sizes the task
  before any brain is graded on it.
- **One link is already done.** Stage P5 (§11.10) raised the single pole from hanging by descent of the same
  preference, with a 32-tick look-ahead and stillness asked only as far as the pole is up: WORKING, n = 20, first hold
  3.3 s. So this stage is about two links only, and it starts from P5's two changes.
- **Stage 1.** Two links, cart only: the D2 brain with P5's two changes, then stage D7's memory.
- **Stage 2.** Two links with the joint motor (needs E5's two-wide command).
- **Metrics.** The highest point reached per attempt and the time held upright, read together: height alone is
  satisfied by spinning the links over the top.
- **Expectation, written before the runs.** Two links with the cart alone: a rise without a
  catch, since the brain holds only from within about 2° and the true-model regulator holds 4 of 20 from 20°. Two
  links with the joint motor: open. A failure still reads how far prediction holds off upright, whether credit
  carries a plan of seconds, and whether a life with no hand learns.
- **Depends on** E4 (a wider catch) and E8 (the rule that holds away from upright), so it follows them.

**Stage 0, the truth reading (2026-12-23; `pendulum_cart2_swingup`, an instrument).** A planner given the true model
without its disturbance (the iterative linear-quadratic method on the tick map, from sinusoidal first guesses; the
plan limited to 12 of the drive's 15 m/s²) finds a plan of 4 s that ends within 0.3° of upright and still: peak cart
position 0.31 m of the 0.40 m, peak speed 1.2 of 1.5 m/s, RMS command 4.3 m/s². The plan is then followed from the
true state on the disturbed rig (disturbance 0.3, 20 seeds), re-planned every 5 ticks, and handed to the regulator of
§12.1 within 14° of upright; when a plan runs out with no hand-over a new one is made from where the links are.

| rig | plans allowed | links raised | held through the last 5 s | mean time to the hand-over (s) |
|---|---|---|---|---|
| cart alone, no disturbance (3 seeds) | 1 | 3 of 3 | 3 of 3 | 2.7 |
| cart alone (10 seeds) | 1 | 6 of 10 | 4 of 10 | 3.4 |
| cart alone | 5 | 18 of 20 | **16 of 20** | 10.3 |
| cart and joint motor (limit 5) | 1 | 14 of 20 | 14 of 20 | 3.8 |
| cart and joint motor (limit 5) | 5 | 20 of 20 | **20 of 20** | 5.0 |
| cart alone, upper weight 85% | 5 | 19 of 20 | 14 of 20 | 8.6 |

- **The task is possible on this rig with one motor,** inside the rail and the drive, in about 3 s.
- **Under the bench's disturbance one attempt is a coin's toss even with the true model** (4 of 10), and repeated
  attempts are what make it reliable (16 of 20 within five). A brain graded on this should be graded on a life of
  attempts, not on one.
- **The joint motor makes it dependable** (20 of 20), as it did for varied starts in §13.4.
- The planner is one of many; a better follower could raise these counts. They are a floor on what is possible.

**Stage 1, first reading: the brain from hanging (2026-12-23; 8 seeds, 60 s of random commands from hanging, then
300 s acting; `pendulum_cart2_d2 --hanging`, the links never placed; no memory).** Two options were added, both off
by default and the stage D2 hash `5114e65e27f9e3e7` unchanged with them off: `--hanging` (the session starts hanging
and no hand ever acts) and `--still_gate 1` (stillness weighed by `(1 + cos lean1)(1 + cos lean2) / 4`, stage P5's
change). Height is `(cos lean1 + cos lean2) / 2`: -1 hanging, +1 upright.

| arm | mean height, first and last minute | both links above horizontal | both within 10° of upright | cart effort (mean u², of 225) | rule error (deg) |
|---|---|---|---|---|---|
| as built (look-ahead 16 ticks) | +0.06, -0.05 | 30% | 0.7% | 131 | 0.56 |
| stillness gated | +0.09, +0.05 | 35% | 1.1% | 146 | 1.40 |
| gated, look-ahead 32 | +0.11, +0.10 | 34% | 0.5% | 112 | 0.89 |
| gated, look-ahead 32, raw rule by situation | -0.07, +0.04 | 28% | 0.5% | 98 | 1.24 |
| gated, look-ahead 48 in blocks of 4 | +0.06, +0.09 | 32% | 0.5% | 79 | 0.80 |

- **Raising the links is not the hard part.** Every arm, the unchanged brain included, throws the links over the
  top: every seed reaches a height above 0.9 in every minute, and both links are above horizontal a third of the time.
- **Nothing is caught.** Both links are within 10° for half a percent of the time, in passing. The cart is worked at
  a third to two thirds of its limit throughout, against 13 when the brain holds placed links.
- **None of P5's changes moves it,** and no arm improves over five minutes except the raw rule's mean height, a
  little. The one-pole brain needed a look-ahead as long as its catch; here the catch from a tumble is one the
  true-model regulator itself makes only on some attempts.
- **The rule is asked for more than it learned.** Its one-tick error is 0.6° to 1.4° here against 0.11° near
  upright.
- Verdict: **NULL at this power** for look-ahead alone, as expected. Next arm: the memory of stage D7 in the same
  life, since a catch is a strategy that a third of a second of search cannot find.

**Stage 1, second reading: the memory of stage D7 from hanging (2026-12-24; 8 seeds, 60 s of random commands, then
30 minutes acting; `--hanging --still_gate 1 --recall --recall_credit 2 --imagine_block 1`, look-ahead 16).** A
stretch here is the time both links stay within 45° of upright, with no hand.

| arm | mean height, first and last 5 min | both above horizontal, first and last | both within 10°, first and last | mean stretch within 45°, first and last | cart effort | rule error (deg) |
|---|---|---|---|---|---|---|
| memory, hand-chosen rule | +0.07, +0.08 | 35%, 33% | 1.1%, 0.6% | 0.11 s, 0.13 s | 96 | 1.07 |
| memory, raw rule by situation | +0.00, +0.04 | 32%, 31% | 0.8%, 0.5% | 0.09 s, 0.11 s | 86 | 0.98 |

- **The memory does not find the catch in 30 minutes.** The time within 10° falls a little, the mean stretch within
  45° rises by two hundredths of a second, and no seed holds for a fifth of a second on average in any bin. The
  links pass through upright about 2 000 times in each five minutes (8 seeds), so the brain has thousands of
  near-misses and no catch among them.
- **Why the memory has nothing to climb.** At stage D5 to D7 the memory improved because every attempt began from a
  placed start where the look-ahead already held for a second or more, so some attempts were better than others in
  a graded way. Here every pass ends in about a tenth of a second whatever the brain does, because the links arrive
  with a speed the cart cannot cancel inside its travel. The error has no slope at the place the memory is asked to
  descend it.
- **What stage 0 says the missing piece is.** The true-model swing-up does not tumble and catch. It plans the
  arrival: both links reach upright slowly and together, and the catch is then the ordinary hold. Our brain's
  look-ahead of a third of a second cannot shape an arrival that is decided seconds earlier.
- Verdict: **NULL at this power** for the memory as built (8 seeds, 30 minutes, one start). Re-use context: retry
  once the brain can prefer a slow arrival, which needs either a longer plan made of remembered pieces (the memory
  rolled forward in situations, plan §13's layer above the look-ahead) or a graded start (E4: links placed at
  wider and wider angles and speeds, so the catch region grows from where the brain already holds). The second is
  the cheaper next lever and is a scaffold, named as one.

#### A late hand (operator's proposal 2026-12-24; design, not built)

The two lives run so far are the extremes: a hand that places the links the instant they pass 45°, and no hand at
all. In the first the brain learns to hold and never sees a swing; in the second it sees nothing else and "held
upright" is not in its vocabulary. The operator's proposal joins them: the hand places the links as now, but after a
fall it waits, and the wait grows over the life. During the wait the brain keeps reading and commanding.

- **What it gives the map.** The held situations exist, because the hand still makes them. The fall and the swing
  become situations too, joined to the held ones by transitions the brain has lived: out of the hold through every
  fall, and back toward it on each pass through upright. The planner of §13.7 then has a destination and has routes
  that end near it, some nearer than others, which is the slope the hanging life lacked.
- **The wait is set by the brain, not by a clock** (proposed; CLAUDE.md §5.5). The hand allows a wait in proportion
  to the brain's own typical stretch, so a brain that cannot yet hold is placed at once and a brain that holds for
  seconds is left to swing for seconds. With the factor at 0 the life is the present one, byte for byte.
- **What must be checked before the run.** (1) The hand-written rule cannot predict a tumble (§12.2) and never
  forgets, so swing readings may spoil its fit near upright: read the one-tick error near upright with and without
  the wait, and expect the per-situation rule (`rule_kind 1`) to be the one that suits this life. (2) The vocabulary
  grows with the swing, and the tick cost with it (§12.8). (3) Stretches are still scored from the hand's placing to
  45°, so the present curve stays comparable.
- **Read-outs.** Returns without the hand: the links come back within 45° and stay there, counted by how long they
  stay (a pass through upright at speed also "returns", so a count alone is blind). The stretch curve, against the
  same life with no wait, to price the practice time given up to swinging. The number of situations.
- **Order.** After the map probe (does the situation map predict 1 to 3 s ahead better than the rolled rule), since
  the late hand's value depends on the map being worth planning over. It is a scaffold and is named as one; the
  hanging life with no hand remains the test.

**Built 2026-12-24** (`PendulumCart2Session::set_late_hand`, bench `--late_hand F`, off by default; with it off both
identity hashes are unchanged, `6aa4c3b75face467` and `7d9df9af2d32113a`). After a fall the hand waits F of the
brain's own recent stretches (a running mean over the last 20). The stretch is closed and graded at 45° exactly as
before; the swing that follows is lived, read and commanded, and it is not graded as a stretch. If the links are
within 45° when the wait runs out, the hand stays away until they leave. Read-out `RETURNS`: each time both links
were within 45° while the hand waited, and for how long.

Predictions, written before the first run (stage D7; 6 newborn brains on each rule for 2 h, 8 four-hour brains
resumed for 1 h; F = 0.5):

1. Returns stay passes. A newborn's typical return is the 0.2 s of a link going through, with no trend over two
   hours; the late hand gives the brain the swing to see and gives it nothing to catch with. A return of a second or
   more in a newborn would be a surprise worth stopping for.
2. The four-hour brains, which wait three to four seconds and hold when placed, return longer than newborns do, if
   anyone does. This is the arm where a first catch could appear.
3. The stretch curve pays for the practice given up: about a third of the acting time is swing at F = 0.5, so the
   hand-rule newborn at two hours sits near where the plain life is at 80 minutes (about 3.5 s against 5.4 s). Lower
   than that means the swing has spoiled something, the never-forgetting hand rule being the suspect.
4. The raw per-situation rule loses less than the hand rule, relative to its own plain curve.
5. The situations grow several-fold, and the run slows with them.

**First run, 2026-12-24** (second machine; F = 0.5; the hand waited for 33 to 35% of the acting time in every arm).
Median stretch, by when the stretch ended:

| Arm | first bin | second | last bin | Situations at the end | Prediction error, ° per tick |
|---|---|---|---|---|---|
| Newborn, hand rule, 2 h (6 seeds, 15 min bins) | 1.40 s | 1.44 s | 1.80 s | 267 to 308 | 0.27 |
| Newborn, raw rule, 2 h (6 seeds, 15 min bins) | 1.26 s | 1.48 s | 2.34 s | 297 to 346 | 0.43 |
| Four-hour brains, 1 h (8 seeds, 10 min bins) | 2.32 s | 1.58 s | 1.64 s | 373 to 409 | 0.31 |

The four-hour brains held a median of 5.6 to 6.6 s on this rig without the late hand, with a prediction error of
0.11° per tick (§13.1, the model set's unchanged-rig arm).

Returns (each time both links were within 45° while the hand waited):

| Arm | Median return | Returns of 0.5 s or more, first bin → last | Of 1 s or more, whole run | Longest |
|---|---|---|---|---|
| Newborn, hand rule | 0.20 to 0.22 s | 1 → 7 | 1 | 1.86 s |
| Newborn, raw rule | 0.18 to 0.20 s | 1 → 30 | 21 | 2.12 s |
| Four-hour brains | 0.18 to 0.20 s | 22 → 10 | 9 | 21.8 s (first 10 min) |

Against the predictions:

1. Held for the typical return (0.2 s, no trend) in all three arms. The raw-rule newborn's tail did grow: returns of
   half a second or more went from 1 to 30 to 47 a bin, with a handful past one second. That is a signal at 6 seeds,
   and the only place in this run where the swing taught anything.
2. Held for the first ten minutes only: the old brains produced 22 returns of half a second or more, 5 of a second or
   more, and one of 21.8 s, a catch from a swing by a brain that had only ever been placed. The count then fell to
   the newborns' level, because the old brains themselves fell to the newborns' level (next item).
3. Failed, in the direction the prediction named. The hand-rule newborn reached 1.80 s at two hours against the 3.5 s
   expected. The old brains show it more plainly: 6 s stretches became 1.6 s within twenty minutes, and their
   prediction error near tripled. `REGRESSION` for the late hand as built; the swing spoils something the held rig
   needs.
4. Held: the raw rule ends higher than the hand rule under the late hand (2.34 s against 1.80 s, and still
   climbing), the reverse of their order in the plain life (three quarters of the hand rule at 30 minutes, §13.7).
5. Failed: the situations did not grow several-fold. The old brains ended with fewer than they started with (about
   390 against about 470), so the memory dropped upright situations it was no longer visiting often enough.

**What the swing damages: an instrument** (`--late_learn M`, default 3 = as built; bit 0 lets the prediction rule
learn while the hand waits, bit 1 lets the memory see those ticks; with the memory paused the brain acts by the
look-ahead alone). Three suspects: the never-forgetting hand rule fitted to the swing as well as the hold; the memory
spending its situations on the swing; and the adjustment of the memory's rules by imagined attempts that start in the
swing. Arms 0, 1, 2 on the eight old brains for 30 minutes, to be read against arm 3 above. Written beforehand: with
the rule not learning in the swing (arms 0 and 2) the old brains keep most of their 6 s; pausing the memory alone
(arm 1) does not save them.

Result (8 four-hour brains, 30 minutes, median stretch by 5-minute bins):

| While the hand waits | first bin | third | last bin | Returns of 0.5 s or more, whole run | Longest return |
|---|---|---|---|---|---|
| Rule and memory both learn (as built; 10-minute bins above) | 2.32 s | 1.60 s | 1.64 s | 58 in 60 min | 21.8 s |
| Memory sees the swing, rule does not learn (arm 2) | 6.78 s | 7.54 s | 5.59 s | 16 | 13.5 s |
| Rule learns, memory paused (arm 1) | 5.32 s | 2.08 s | 2.02 s | not read | |
| Neither (arm 0) | 5.76 s | 6.78 s | 6.61 s | 36 | 2.06 s |

The prediction held on both counts. The damage is the prediction rule learning from the swing: one rule with
25 terms and no forgetting cannot fit the held rig and the swinging rig at once, and what it gives up is the fine
detail near upright that holding needs. With the rule kept from the swing the old brains hold their 6 to 7 s under
the late hand, and the memory seeing the swing costs nothing measurable in 30 minutes (arm 2's last bin, 5.59 s, is
within the seeds' spread; a longer run would settle it). Returns stay rare passes either way, with one 13.5 s catch.

What this says beyond the late hand: a single global model is the limit on widening the brain's world, and it is
the second reading to say so (the raw per-situation rule ended above the hand rule in the newborn arms). The
re-use context for the late hand is a prediction rule that is local, either the per-situation rule (`rule_kind 1`)
or the model set of §13.1 extended from "the rig changed" to "the regime changed". Pausing the rule by hand is an
instrument and stays one: the brain is not told when it is in a swing.

### 13.10 A plan past the look-ahead (design 2026-12-24, agreed in outline with the operator; Lever A built and gated, `REGRESSION` in two forms)

What the readings above fix. The rule can be rolled 0.3 s and no further (§13.7). Past that, where the links will be
is not knowable, and whether the stretch ends in a fall is, from the record of the situation (§13.7, the map probe).
A plan is therefore a way of acting, never a list of commands: the memory's rules with a small adjustment, which is
the form the imagined attempts of §12.7 already draw.

Two levers, built and judged one at a time.

**Lever A: the map's warning at the end of the imagined 0.3 s** (`recall_warn`, off by default).
- Each situation keeps, counted by entries, how often a fall followed within a fixed number of entries, and the
  brain's own usual error at a fall (it has that number already, §12.6). An imagined attempt is graded by its
  summed imagined error, as now, plus the warning of the situation it ends in, in the same units.
- The error this descends: the brain's expectation of upright, still links, over a longer stretch than it can roll.
  It is §12.4's idea (a value after the look-ahead) with its source changed from a fitted function, which failed,
  to the EPM's own record, whose skill was measured first.
- Controls: the warning with its sign reversed; the warning of a situation drawn at random (does it matter which
  situation, or only that a term was added?).
- Gate: newborns, 16 seeds, 30 minutes against stage D7's 1.54 to 2.42 s; then the four-hour brains, whose curve is
  flat from hour four to six at 8.7 s (E3): does the warning lift that ceiling?

*Built 2026-12-24* (`recall_warn`, bench `--warn G`, with `--warn_within`, `--warn_tick`, `--warn_mode`; off by
default, and with it off nothing is counted). As built:

- The count. Each time the body enters a situation (the EPM's winner changes), the entry is kept open for 50 ticks,
  the one second at which the map probe measured its best skill. A fall inside that time closes it as 1, the time
  running out closes it as 0, and a hand taking the rig throws it away. A situation's warning is its share of
  entries closed as 1, drawn toward the share over all entries while it has fewer than about ten.
- The grade. An imagined attempt's summed error gains `G` × the warning of the situation the attempt is in at its
  16th imagined tick × the brain's usual pose error at a fall, counted for one more attempt's length. The 16th tick
  is the 0.3 s the rule can be trusted to (§13.7); the attempts themselves still run their 50 ticks.
- Two differences from the design above: the window is in ticks, not entries (it is what the probe measured), and
  the count is not in the brain file, so a resumed brain starts it again.
- Controls: `G` below 0 reverses the sign; `--warn_mode 1` reads the warning of a situation picked by the state's
  bits.

Predictions, written before the first run:

1. Newborns, 30 minutes: a tie within the spread of seeds. While stretches last 1.5 to 2.4 s, a fall follows most
   entries within a second wherever the body is, so the warning says nearly the same thing of every situation and
   moves no choice.
2. The four-hour brains are where it can show: their situations differ in what follows (skill 0.36). A lift of the
   median there, with the reversed sign lowering it and the random situation tying the brain without the lever, is
   the pattern that would count. All three arms tying is a `NULL` for this form, and the next question is whether
   the favoured attempt's grade moved at all (the read-out prints the warning's share of it).
3. A fall in the opposite direction on the old brains (the lever lowering the median) would point at the warning
   teaching the brain to avoid situations it enters often and falls from late, which is a dwell problem in a new
   place.

*First gate, 2026-12-24* (16 seeds, 30 minutes, median stretch in the last five minutes; second machine):

| Arm | Newborns | Four-hour brains |
|---|---|---|
| Lever off | 2.42 s | 8.00 s |
| Warning, `G` = 1 | 1.96 s | 5.62 s |
| Warning, `G` = 0.1 | 2.38 s | not run |
| Sign reversed, `G` = -1 | 1.82 s | 1.82 s (from 4.8 s in the first five minutes, falling throughout) |
| A situation picked at random, `G` = 1 | 1.78 s | 4.82 s |

Against the predictions: (1) failed for `G` = 1, which lowered the newborns, and held at `G` = 0.1, a tie. At
`G` = 1 the warning was about 21 of a grade of 24, so it swamped the imagined error. (2) failed: the warning lowered
the old brains, and no further than a random situation's warning did. (3) is not what happened either, since the
random control shows the same loss. `REGRESSION` for the warning as a penalty at this size; a tie at a tenth of it.

Two things the table does show. The record carries real direction: with the sign reversed, old brains that held 8 s
fell to 1.8 s, so a brain drawn toward warned situations falls from them, which a meaningless number could not do.
And the form is the fault: the right sign costs what a random situation's warning costs, which is the price of
adding a term that is the same for every attempt ending in one situation and jumps between situations. The re-use
context is the form proposed in §13.7, a neighbouring situation with a better outlook to aim at, which pulls on
every attempt by its distance.

Process note: the first build put the fall count inside the saved situation record and made every existing brain
file unreadable, which the identity checks did not see because none of them resumed a brain. The count now sits
beside the record, and the identity check for a change to the memory includes a resumed brain
(`59fef537da0b4477` for the four-hour brains, 4 seeds, 180 s, lever off).

*Second form, built 2026-12-25: a neighbour to aim at* (`recall_aim`, bench `--aim G`, `--aim_mode`; off by
default; with it off the hashes are unchanged, newborn and resumed, and `--warn 1` gives the hash it gave before).
As built:

- The memory counts, by entries, which situation followed which. On each tick the candidates are the situations
  that have followed the present one 20 times or more. The one with the lowest warning is the place to aim at.
- The weight is how much lower its warning is than the usual successor's. With nothing better next door the term is
  zero and the brain is the stage D7 brain.
- An imagined attempt's grade gains `G` × that weight × the share of the distance to the place still left at the
  16th imagined tick × the same fall error the warning used. Distance is in the memory's own scaled quantities.
- The outlook of a neighbour is its own warning, one step. Walking the links further from each neighbour (§13.7) is
  the next refinement and is not in this build.
- Controls: `--aim_mode 2` aims at the successor with the highest warning; `--aim_mode 1` at one picked by the tick.
- The counts are not in the brain file. A 3-minute smoke run found no place to aim at on any tick, so the first ten
  minutes or so of every run are the brain without the lever.

Predictions, written before the first run (16 four-hour brains, 45 minutes, `G` = 1 and 0.3; 16 newborns, `G` = 1):

1. Aiming at the worst neighbour lowers the old brains clearly, as the reversed warning did. If it does not, the
   term is too small to move a choice and nothing else in the table means anything.
2. Aiming at the best neighbour does not cost what the warning cost (5.6 s against 8.0 s): the term is smooth and is
   zero where there is nothing to gain. A tie with the lever off is the expected result at 16 seeds; a lift past
   the best seed-spread of the off arm would be the loud result.
3. The random neighbour sits between the two.
4. Newborns: a tie. Their successors all carry about the same warning.

*Second form, gate (2026-12-25; 16 starts, 45 minutes; typical stretch, median over all stretches ending in the
bin). `REGRESSION` in this context.*

| Arm | 0–5 min | 10–15 min | 25–30 min | 40–45 min | mean stretch, 40–45 min | term in the favoured grade |
|---|---|---|---|---|---|---|
| Four-hour brains, lever off (§13.1, unchanged rig) | 9.14 | 8.71 | 8.00 | 8.75 | 13.45 | none |
| aim at the best successor, `G` = 1 | 8.94 | 7.67 | 4.90 | 4.14 | 6.51 | 4.9 of 82 |
| aim at the best successor, `G` = 0.3 | 8.96 | 10.02 | 7.22 | 7.22 | 11.66 | 0.7 of 30 |
| aim at a successor picked by the tick, `G` = 1 | 8.92 | 7.86 | 4.84 | 4.43 | 6.95 | 4.4 of 92 |
| aim at the worst successor, `G` = 1 | 9.08 | 6.66 | 4.31 | 3.72 | 4.69 | 9.2 of 94 |
| Newborns, lever off (first gate, 30 minutes) | | | 2.42 | | | none |
| Newborns, aim at the best successor, `G` = 1 | 1.50 | 1.82 | 2.00 | 2.20 | 2.51 | 9.1 of 24 |

The lever acted: a place to aim at existed on about 85,000 ticks a start in every arm, which is roughly four acting
ticks in five once the counts had filled. (The printed total includes the ticks of the brain's earlier life; that
line needs the run's own count.) All arms match the lever-off arm for the first five minutes, while the counts are
still below 20, and part from it as the term comes on.

Against the predictions:

1. Held, with a caveat. The worst-successor arm ends lowest (3.7 s, mean 4.7 s, and its best start holds 6.8 s where
   the others' best hold 22 s or more). Its term was also twice the size of the best-successor arm's (the gap
   between the usual successor and the worst is wider than the gap to the best), so the arm does not separate
   direction from size.
2. Failed. Aiming at the best successor cost more than the warning did (4.9 s at 30 minutes against 5.6 s; lever
   off 8.0 s). At `G` = 0.3 the cost is smaller and still a cost (7.2 s against 8.75 s at 45 minutes; seed spread
   of the off arm 5.8 to 39 s, so this one is inside the noise).
3. Failed. The random successor does the same as the best one (4.4 s against 4.1 s, same term size).
4. Failed in the small. Newborns reach 2.0 s at 30 minutes against 2.4 s with the lever off.

Reading. The best successor and a random successor give the same result at the same term size, so which neighbour
the brain is pulled toward does not matter here. The pull is the cost. Three forms of the same move have now been
tried, a penalty on warned situations, a pull to the best neighbour and a pull to a random one, and all three
lower a brain that holds 8 s to 4 to 6 s. What they share is a term added to the grade of each imagined attempt,
of 5 to 10 % of that grade, that does not come from the prediction rule.

Two candidate causes, neither yet tested:

- The place is a situation's centre in six scaled quantities, and the term asks the imagined state at 0.32 s to be
  nearer to it. Nothing says that nearer in those quantities is on the way there. The path probe (§13.7) found the
  same thing from the other side: within a situation, the command the brain sends does not change the outlook
  (0.357 against 0.359), so the map knows where falls come from and does not know what to do about it.
- The command the term favours is credited to the situation's rule (`recall_credit 2`), so the memory learns the
  distorted commands. The decline is gradual over 40 minutes and not a step when the term comes on, which fits a
  memory being rewritten. Check: the same arm with the memory's rule held fixed.

*The second cause, checked (2026-12-25; the same 16 brains, 45 minutes, the memory's rules held fixed with
`--recall_step 0`).* Typical stretch by five minutes:

| Arm | 0–5 | 10–15 | 25–30 | 40–45 min | mean stretch, 40–45 min |
|---|---|---|---|---|---|
| rules fixed, lever off | 7.69 | 7.12 | 4.46 | 3.86 | 6.89 |
| rules fixed, aim at the best successor, `G` = 1 | 7.71 | 7.10 | 5.06 | 4.56 | 7.51 |

With the rules fixed the aim term costs nothing: the arm is level with its control or slightly above it, at the
same term size as before. That fits the second cause, the pull doing its damage through what the memory learns
from the commands it favours. It is a signal and no more, because the control is not healthy: an old brain whose
rules are held fixed falls from 7.7 s to 3.9 s in 45 minutes by itself, where the learning brain holds 8 to 9 s.
That decline is a result of its own. The memory keeps adding and moving situations while the prediction rule keeps
learning, so rules that cannot follow go stale within half an hour. An old brain holds its level only by continuing
to learn.

Verdict: `REGRESSION` for the map's outlook added to the grade of an imagined attempt, in three forms, on brains
whose commands barely vary within a situation. The warning record itself stands: reversed, it collapses an old
brain to 1.8 s, and as a forecast it scores 0.36.

Re-use context:

- a map that has seen different commands in the same situation, so that a successor can be tied to a command and
  not only to a place (Lever B, or deliberate variation, would supply that);
- the route-aware outlook (links walked further from each neighbour), once the first point holds;
- the warning used for something other than the grade: where to spend the look-ahead (more candidates or a longer
  horizon in warned situations). This keeps every grade the prediction rule's own and has not been tried.

**Lever B: plans carried from tick to tick** (`plan_keep K`, off by default).
- Today the adjustments are drawn anew on every tick and the favoured one nudges the rules. With the lever, K of
  them are kept. Each tick every kept plan is graded again from the present readings (imagined 0.3 s plus the
  warning), its weight is its old weight faded plus the new grade, the worst is replaced by a fresh draw, and the
  command sent is the leading plan's. A plan that was good a moment ago keeps its lead through a tick on which it
  looks worse, which is what "move the cart away first" needs and a fresh draw every tick can never give.
- The leader is also graded on its track: what it imagined for this tick against what the readings say. A leader off
  its track loses weight faster than its grade alone would take.
- Not decided: the fade. It is a constant in the first build and is named as one; the adaptive form is to set it
  from how well a plan's grade a few ticks ago predicted its grade now.
- Controls: K = 1 with no carrying (the present brain); carrying with Lever A off.
- Gate: as Lever A, then the late hand's returns (§13.9), which is the read-out this lever exists for.

### 13.11 What the final brain costs to run (measured 2026-12-28; stage D7 with both corrections, `--rate_filter 3 --imagine_noise 1`)

| | newborn, first 5 min | four hours old |
|---|---|---|
| situations in the memory | 53 | 171 (190 to 260 in other brains) |
| CPU per 20 ms tick, one laptop core (i7-12650H) | 6.3 ms | 30.8 ms |
| against the rig's clock, one core | 0.32 of real time | 1.54 times real time |
| resident memory, the bench process with one brain | 6.2 MB | 8.1 MB |
| brain file | | 0.40 MB |

Measured with `/usr/bin/time` on one brain for 300 simulated seconds (`--seeds 1 --jobs 1`); the mature row while
eleven other runs shared the laptop, so it reads slow. Wall time of the long runs, one core per brain, on the
20-core desktop (Core Ultra 7 265F) with all 20 cores busy: ten newborn lives, hours one and two, 1 h 50 min; the
same brains, hours three and four, 2 h 17 min; ten brains already four hours old, two hours, 2 h 38 to 2 h 43 min.
The six-hour run of 20 brains (`best20`) took 15 h 20 min with all 20 cores busy, about 300 core-hours (an estimate of 150 was written here before it finished). Nearly all of a mature tick is the imagined attempts (about a
hundred attempts of 50 ticks, each tick a nearest-situation search and a rule), which run on one thread. The
single-pole brain of phase 1 was not measured here. Not done: any tuning for speed; running the attempts in
parallel; a real-time budget for a physical rig, where a mature brain as built would overrun a 20 ms tick on one
core.

## 14. Phase 3: a plan longer than the look-ahead, as a second loop (operator's direction, 2026-12-28; design, nothing built)

**The three phases.** Phase 1 is the single pole (§1 to §11): a brain told nothing learns the rig and swings the pole
up and holds it. Phase 2 is the two-link rig (§12, §13): the same brain placed upright learns to hold both links,
ending with the two levers of §13.2 (`--rate_filter 3`, `--imagine_noise 1`) and the powered life `best20`. Phase 3
starts here: the brain gets a plan longer than its look-ahead, built as a second, slower loop above the holder, so
that it can raise the links from hanging, hand them to the holder, and do so again after anything drops them. The
operator's bar for phase 2, set 2026-12-28: a steady climb to a typical stretch above 40 s; reaching the 60 s cap is
a bonus, to be stated as achievable.

### 14.1 What phases 1 and 2 fix about the design

| Measured | Where | What it fixes |
|---|---|---|
| The learned rule can be rolled about 0.3 s and no further; a swing-up takes about 3 s | §13.7 | a plan is a route through situations, each with its own local rule, and never a command sequence |
| From hanging, every brain throws the links over the top and catches nothing; the links arrive too fast for the cart's travel | §13.9 | the error has no slope at the catch; the arrival is decided seconds earlier |
| A mature brain that had only ever been placed caught a swing and held 21.8 s | §13.9, late hand | the holder can take a hand-over when the arrival is inside what it knows |
| One prediction rule fitted to swing and hold loses the hold (6 s to 1.6 s in twenty minutes); kept from the swing it keeps 6 to 7 s | §13.9, `late_learn` | the two regimes need separate models; the idle one must not learn from the other's motion |
| The map's record forecasts a fall one second out (a third of the base rate's error removed); the same record added to the grade of an imagined attempt lowers the brain, with a random neighbour doing the same | §13.7, §13.10 | the outlook is real; it failed as a term in the holder's grade, in brains that send one command per situation. It has not been tried as the goal of a separate loop in a life with varied commands |
| Imagined attempts on noise-free readings favour ever harder pushes | §13.2 | any plan is graded on readings as noisy as the brain's own prediction miss |
| Single pole: a 16-tick look-ahead holds and leaves 3 of 20 brains at hanging; 32 ticks with stillness gated swings up in 2.3 s (median) | §11.10 | the single pole has a holder that cannot swing up and a known answer for what a planner should recover |

### 14.2 The structure: two loops and an arbiter

Built to the loop recipe (`loop_and_arbitration_recipe.md`): each loop owns its model, its memory and its command;
the arbiter sets who has the cart and never touches a loop's inside; a loop's learning follows its share of the
command, so a muted loop does not learn from the other's motion.

| | the holder (exists) | the planner (new) |
|---|---|---|
| infers | how to keep upright, still links, a third of a second ahead | a route, over seconds, to a situation the holder knows and rates well |
| sensors | the encoders and the step count, through the estimate of §13.2 | the same readings; its own vocabulary over the whole swing |
| predicts | the next reading (its own rule); the error of an imagined attempt | the next situation on its route; the holder's outlook where the route ends |
| honest signal | its memory's quantisation error and what followed a situation (its outlook) | the miss between the situation it expected next and the one that came |
| hands the arbiter | its outlook for the present state, low where it does not recognise the state | its expected outlook at the end of its route |

- **The planner's error is the holder's own outlook.** The planner is not told to raise the links. Its prior is the
  holder's competence: reach a state the holder's memory recognises and after which little error has followed. A
  fast arrival is a state the holder rates badly or has never met, so a slow arrival is what descent of that error
  produces. No arrival speed is written anywhere.
- **The planner's vocabulary is an EPM** over the same readings on a slower clock, covering hanging, the pumps and
  the approach. Its rules are local to the situation (the per-situation rule of §13.7 is the one that suits the
  swing, §13.9). A plan is a path through this map: the next situation is the look-ahead's target for its third of
  a second, which is the operator's neighbour-node proposal of 2026-12-24 used as a target and not as a grade.
- **A few routes are carried and reweighted each tick** (§13.10's Lever B, not yet built): each is graded again from
  the present readings, the leader is also graded on whether the readings follow its track, the worst is replaced.
- **The arbiter is earned.** Each loop bids its own predicted outlook for the present state; the winner keeps the
  cart until the other leads by a margin taken from the running spread of the difference (the recipe's hysteresis,
  no dwell constant, no angle written). The holder wins when its memory recognises where it is.
- **The hand-over widens by itself.** Each catch at the edge of what the holder knows adds situations to its
  memory, so the set of states the planner may deliver into grows over a life.

Lessons carried from the picrawler's two walkers, each of which cost a run there: the idle loop's learning is scaled
by its share of the command; a hand-over starts from the body's present state and not from the outgoing loop's last
command; an arbiter that is right in shadow can trap itself on one loop once it has the cart, so the first reading
of any run is each loop's share of the time, brain by brain.

Scaffolds, named: the expectation of upright, still links is given (as in phases 1 and 2). In stages that use it,
the late hand of §13.9. Nothing else: no swing-up rule, no energy formula, no arrival speed, no angle at which the
cart changes hands. The true-model swing-up and the regulators are instruments.

### 14.3 Stages and gates

Each stage is one lever, off by default, with the identity hashes unchanged when off; predictions are written here
before each run.

| Stage | What | Gate |
|---|---|---|
| F0 | **Single pole, the bench.** The 16-tick brain as holder; the 32-tick gated brain as the known answer; the three stuck seeds and the rail-end hand-overs of §11.10 as the cases | reproduce §11.10's table from today's source |
| F1 | **The holder's outlook as an instrument** (single pole). From the holder's memory: does the outlook of the state at an arrival forecast whether that arrival is held? | forecast skill against the base rate, as in §13.7, before anything acts on it |
| F2 | **The planner alone, in shadow** (single pole). Its vocabulary over the swing, its routes, its expected outlook; the holder (16 ticks) keeps the cart | its expected outlook rises along pumps the long-look-ahead brain makes; its next-situation miss falls with practice |
| F3 | **The arbiter** (single pole). The planner gets the cart when it outbids the holder | 20 of 20 brains hold from hanging, first hold within twice the known answer's 2.3 s; no brain with either loop above 0.95 of the time while the pole is down |
| F4 | **Perturbation** (single pole). The taps and knock-downs of stage P6 | recovery after every knock-down, as the 32-tick brain does |
| F5 | **Two links, protected hold.** The phase 2 brain as holder, untouched and not learning while muted; late hand; planner in shadow | six-hour brains keep their level under the late hand (the damage of §13.9 does not return); returns counted by how long they last |
| F6 | **Two links, the arbiter with the late hand** | returns of a second or more grow over the life; the stretch curve is not lowered |
| F7 | **Two links, no hand.** From hanging, and after a kick that drops the links | time to first hold; catches per fall; the share of an hour spent held. The true-model swing-up (16 of 20 within five attempts) is the reference |

Metrics and their blind spots: a count of returns is blind to fast passes (read their length); the share of time
upright is blind to a brain that tumbles through upright (read time within 10° and still); time to first hold is
blind to a brain that holds once and never again (read catches per fall and the hour's share); either loop's share
of the time near 0 or 1 is the absorbing state.

### 14.4 Order, and what waits

F0 to F4 on the single pole first, where a run is seconds and the answer is known. Then F5 to F7. Parked behind
this, by the operator's call of 2026-12-27: plasticity after a body change (§13.2, the 70% weight bench). The
perturbation half of phase 2's finding is expected to follow from F7 for anything that drops the links; the margin
of the hold itself against smaller pushes is measured separately on `best20`'s brains.

### 14.5 Stage F0: the single-pole bench reproduced, and the holder chosen (2026-12-28; n = 20, 60 s of babble, 180 s acting, disturbance 0.3)

`pendulum_cart_p4` from today's source (`a4df032a`), runs kept in `~/xaq_pcart_runs/f0`.

| Brain | Start | Upright % | Within 10° % | Never held | First hold s | Tips |
|---|---|---|---|---|---|---|
| 25 ticks, stillness everywhere (the P4 setting) | hanging | 73.8 ± 37.1 | 74.4 | 3 / 20 | 22.3 ± 38.0 | 0.6 |
| 32 ticks, stillness where up (the known answer) | hanging | 94.4 ± 1.8 | 98.1 | 0 / 20 | 3.3 ± 3.8 | 0.1 |
| 16 ticks, stillness everywhere | hanging | 0.3 | 1.0 | 20 / 20 | | 9.6 |
| 16 ticks, stillness everywhere | placed | 7.4 ± 14.6 | 8.4 | 5 / 20 | 2.1 | 25.8 |
| 12 ticks, stillness everywhere | placed | 0.9 | 1.8 | 9 / 20 | | 9.3 |
| 8 ticks, stillness everywhere | placed | 1.8 | 12.2 | 9 / 20 | 1.6 | 194.8 |

- **Reproduced to the digit.** The first two rows are §11.10's (73.8 ± 37.1 with 3 of 20 never holding and 22.3 ± 38.0 s;
  94.4 ± 1.8 with 3.3 ± 3.8 s), and the swing-up trace hash is `f33d9cef736e4720` as recorded. Gate met.
- **The holder is the 25-tick brain, not a shorter one.** §14.3 wrote "the 16-tick brain as holder". That was wrong for
  this rig: at 16 ticks and below the single-pole brain does not hold a placed pole (upright 1 to 7 %), so there is
  nothing to hand over to. The 25-tick brain with stillness asked everywhere is the shortest setting measured that
  holds a placed pole (99.0 % within 10°, §11.10) and it is the one that leaves 3 of 20 brains hanging and takes a mean
  22 s (median 8.1 s) to a first hold.
- **What the planner has to recover on this rig:** the three brains that never leave hanging, and the time to a first
  hold, from 22 s toward the known answer's 3.3 s (F3's gate: within twice 2.3 s, the median). The gap is smaller than
  on two links, where the holder never catches at all, and that is what makes the single pole a proving ground and not
  the result.

### 14.6 Stage F1: the holder's outlook as an instrument (single pole; predicted 2026-12-28 before any run)

What is built (`PendulumCartOutlook.hpp`, bench `pendulum_cart_f1`; nothing in the brain or in `pendulum_cart_p4`
changes, and the instrument sends no command). The single-pole brain has no memory, so the holder is given one:
a real `ogma::EPM` over the state as the brain reads it (sine and cosine of the reading, its rate, the cart's
place and rate, each over its own spread from the babble, frozen when the brain first acts; identity encoder,
the two-link memory's settings). Per situation it keeps what followed an entry: the share of the next 2 s that
the brain read the pole as upright (within 10 degrees, under 1 rad/s). An entry is a change of situation, so a
dwell counts once. This number is the situation's **outlook**, and it is what the holder would bid in stage F3.

What is measured, per entry, with the forecast taken before the entry's own outcome is learned:

- over all entries, the squared error of the outlook against that of the running base rate;
- at **arrivals** (the reading comes within 10 degrees of upright having been beyond 45), the same, with the
  base rate taken over arrivals only; and the outlook of arrivals that were held (0.8 of the next 2 s upright)
  against those that passed through;
- a control memory on the same ticks whose situations see the angle only. The angle alone forecasts "upright"
  over all entries (the blind metric here), and at an arrival every body is at the same angle, so whatever the
  full memory adds there is what the rates and the cart's place carry. That is the part the planner needs: its
  job is to arrive slowly enough.

Runs: the holder of §14.5 (25 ticks, stillness everywhere) and the 16-tick brain (which arrives often and holds
nothing, for arrivals that pass), from hanging, 20 seeds, 60 s of babble, 600 s acting, disturbance 0.3.

Predictions. (1) Over all entries the outlook removes more than half of the base rate's squared error, and the
angle-only memory nearly as much. (2) At arrivals, in the 25-tick brain, the full memory removes at least a
fifth of the arrival base rate's squared error and the angle-only memory less than a twentieth; held arrivals
carry a higher outlook than passed ones in at least 12 of the brains that have five or more of each. (3) In the
16-tick brain almost no arrival is held, so (2) cannot be read there; its outlook at arrivals stays under 0.2.
If (2) fails with enough arrivals of both kinds, the outlook cannot tell a catchable arrival from a pass at this
resolution, and the first things to read are the resolution of the situations and the window, before the idea.

Result (2026-12-28; `~/xaq_pcart_runs/f1`, 20 brains, 600 s acting). Two changes to the run were made after a
two-brain smoke test and before any measured run: a brain that holds stays up, so a life held one arrival, and a
hand now lets the pole hang again after 5 s read as upright (`--knock 5`, a scaffold; the brain is told only that
it was handled); and outcomes that span the hand are dropped unscored (the first measured run counted them, which
lowered every upright situation's outlook; rerun). A third memory was added on the same ticks: the whole state
with a linear rule per situation, the two-link memory's form.

| holder, 25 ticks; window 2 s; 63 situations a brain | all entries: share of the base rate's error removed | arrivals: the same, against the arrival base rate | outlook at held / passed arrivals | held higher, brains with five of each |
|---|---|---|---|---|
| whole state, one number per situation | 0.705 | -0.47 | 0.73 / 0.58 | 14 of 16 |
| whole state, a rule per situation | 0.747 | -0.43 | 0.75 / 0.57 | 14 of 16 |
| angle only (control) | 0.599 | -0.70 | 0.68 / 0.64 | 8 of 16 |

827 arrivals in the 17 brains that leave hanging (three never do, as in §14.5): 642 held, 185 passed. Coarser
and finer situations (49 and 75 a brain) and windows of 1 s and 4 s give the same picture: 0.70 to 0.77 over all
entries, -0.16 to -1.6 at arrivals, held higher in 13 to 16 of 15 or 16 brains.

Against the predictions. (1) Held: over all entries the outlook removes 0.70 of the base rate's error, the
angle-only memory 0.60. (2) Half held. The ordering is there and it is carried by the rates and the cart, as
predicted: held arrivals carry the higher outlook in 14 of 16 brains, against 8 of 16 for the angle alone.
The error removed is not: at arrivals the outlook does worse than the plain share of arrivals held. A
situation's number is learned over every entry into it, most of them a pole already held or one tumbling
through, so at an arrival it is diluted toward 0.7 for both kinds. (3) Held: the 16-tick brain holds none of
642 arrivals and its outlook there is 0.06.

*Read at the event* (every arrival dumped, `F1_DUMP=1`; how well each of the brain's own readings at the
arrival ranks a held arrival over a passed one, 0.5 being chance):

| reading at the arrival | ranks held over passed |
|---|---|
| the cart's rate (slower is better) | 0.91 |
| the cart's distance from the middle (nearer is better) | 0.90 |
| the pole's rate (slower is better) | 0.80 |
| the outlook, a rule per situation | 0.73 |
| the outlook, one number per situation | 0.71 |

Medians, held against passed: pole rate 1.6 against 2.8 rad/s, cart 0.04 against 0.08 m from the middle, cart
rate 0.29 against 1.08 m/s. So the signal is in the channel and plainly: an arrival is caught when the pole and
above all the cart arrive slowly and the cart has rail left. The memory keeps less than half of it. Two reasons
are visible in its construction and neither is a verdict on the outlook: the spreads that size the situations
come from the babble at hanging, where the cart moves fast and far, so differences of 0.04 m and 0.8 m/s sit
inside one situation; and what matters is the size of each reading, the same on both sides of upright, which a
linear rule inside a situation that spans both sides cannot hold.

Verdict: `PARTIAL`. The gate of §14.3 (forecast skill against the base rate before anything acts on it) is
met over all entries and not at arrivals, the place the arbiter and the planner need it. The outlook stays an
instrument. Next, one change at a time, each predicted here first: (a) the situations' spreads taken from the
brain's own acting life and not from the babble; (b) the outcome learned separately for entries from outside
the upright band, so an arrival is forecast from arrivals. The mark for either is the readings' own 0.9. This
also says what the planner's goal looks like in the holder's terms before any planner exists: bring the pole to
upright with the cart slow and near the middle.

**Stage F1, the two changes (2026-12-28, written before the runs).** Both are options of the instrument, off by
default; with both off the bench reproduces the table above to the digit (0.705, -0.472; ranking 0.712). The
bench now prints the ranking itself, and the yardstick beside it: the three readings at the arrival (pole rate,
cart place, cart rate, each over its median) summed rank held over passed at 0.94, the cart's rate alone 0.91.
All four arms below run 660 s acting with the first 60 s unscored (`--warm 60`), so each is scored on the same
ticks.

- *(a) Spreads from the acting life* (`--spread acting`: the spread of each reading over the first 60 acting
  seconds, in place of the babble's). The bench prints both sets of spreads; if the acting spreads of the cart's
  place and rate are within a factor of 1.5 of the babble's the lever changes nothing and the diagnosis above
  was wrong (`TAUTOLOGY`). Prediction: they are at least twice as fine, the ranking at arrivals rises from 0.71
  to at least 0.80, and the error removed at arrivals stays below zero, because a situation's number is still
  learned over every entry.
- *(b) Arrivals learned on their own* (`--arrival_own 1`: a situation keeps a second number, what followed the
  arrivals into it, drawn toward the arrivals' base rate with a prior of 10; an arrival is forecast from it).
  Prediction: the error removed at arrivals turns positive, above 0.1, and the ranking reaches 0.80 in the
  second half of each life. The risk is thin data: about 50 arrivals a brain spread over the situations met at
  an arrival, so most numbers sit near the base rate; the forecast then removes about nothing and ranks no
  better than before.
- *Both.* If each helps, together at least 0.85 and the error removed above 0.2. The mark for the gate stays
  the readings' own 0.9.

Result (2026-12-28; `~/xaq_pcart_runs/f1/g_*.out`; 20 brains, 829 arrivals, 652 held, 177 passed).

| arm | situations a brain | all entries: error removed | arrivals: error removed | ranks held over passed | second half of each life |
|---|---|---|---|---|---|
| neither (same ticks) | 64 | 0.695 | -0.29 | 0.70 | 0.75 |
| (a) spreads from the acting life | 110 | 0.661 | -0.53 | 0.71 | 0.76 |
| (b) arrivals learned on their own | 64 | 0.695 | 0.00 | 0.57 | 0.63 |
| both | 110 | 0.661 | 0.00 | 0.58 | 0.64 |
| yardstick: the three readings summed | | | | 0.94 | 0.93 |

- *(a)* The lever is live and is not a tautology: the acting spreads are 3.5 times finer for the cart's place
  (0.045 against 0.156 m), 2.6 times for its rate (0.23 against 0.60 m/s) and 5 times for the pole's rate, and
  the brain earns 110 situations in place of 64. The prediction failed all the same: the ranking at arrivals
  does not move (0.70 to 0.71). `NULL` in this context (600 s lives, about 50 arrivals a brain). The medians of
  held and passed arrivals now sit one to three spreads apart, so they do fall in different situations; finer
  situations were not what was missing.
- *(b)* The risk written beforehand is what happened. The forecast is the arrival base rate to three places
  (error removed 0.00), and it ranks worse than the diluted number did. With about 50 arrivals a brain spread
  over the situations met at an arrival and a prior of 10, no situation's arrival number leaves the base rate.
  `NULL` in this context, for the same reason: thin data.
- *What the two say together.* The three readings rank at 0.94 with no learning at all because one monotone
  form (slower and nearer is better) is shared by every arrival of every brain. A table with a number per
  situation has to earn each cell from its own visits, and 50 arrivals a life do not fill the cells; making the
  cells finer (a) or giving arrivals cells of their own (b) both spend the same 50 arrivals more thinly.

*Predicted before it runs: a life six times as long* (the same four arms at 3660 s, about 300 arrivals a brain;
`h_*.out`). If thin data is the reason, the second-half ranking rises with the length of the life: arm (b) from
0.63 to above 0.75 and its error removed above 0.05; the diluted number of the first arm moves little (it is not
short of entries, it is diluted). If (b) stays near 0.6 at six times the arrivals, thin data is not the reason
and the per-situation table is the wrong form for this forecast.

Result (2026-12-28; `h_*.out`; 20 brains, an hour each, 5100 arrivals, 3935 held, 1165 passed; second half of
each life).

| arm | arrivals: error removed, one number / a rule per situation | ranks held over passed, one number / a rule |
|---|---|---|
| neither | 0.03 / 0.11 | 0.83 / 0.86 |
| (a) spreads from the acting life | -0.37 / -0.05 | 0.83 / 0.88 |
| (b) arrivals learned on their own | 0.11 / (not built for the rule) | 0.80 |
| both | 0.10 | 0.80 |
| yardstick: the three readings summed | | 0.96 |

The prediction held: arm (b) goes from 0.63 to 0.80 with six times the arrivals and its error removed from 0.00
to 0.11. Thin data was the reason. The part of the prediction that failed is that the first arm would move
little: every arm rises with the length of the life, the diluted number from 0.75 to 0.83 and the rule per
situation from 0.75 to 0.86 (0.88 on the finer situations of (a)). So the outlook is a learned thing with a
slow curve of its own, about 300 arrivals a brain to get from 0.7 to the mid 0.8s, and the levers' first
verdicts were verdicts on ten-minute lives. Where each stands at an hour: (a) gives the best ordering and the
worst sizes (its numbers rank well and sit far from what followed); (b) gives the best sizes and orders a
little worse than the diluted number, which has ten times the entries behind it. None reaches the mark of 0.9.

*Predicted before it runs: (b) with the rule* (`i_*.out`: the situation's rule fitted over its arrivals once it
has 24 of them; an hour, with and without (a)). It joins what each half did best. Prediction: second-half
ranking at least 0.88 and error removed at least 0.2. If it does no better than (b) alone, 24 arrivals a
situation are still too few for six weights and the arrival forecast is left as the number of (b).

Result (2026-12-28; `i_*.out`, the same 5100 arrivals).

| arrivals forecast by the situation's rule over its own arrivals | error removed | ranks held over passed, second half of each life |
|---|---|---|
| (b) with the rule, spreads from the babble | 0.20 | 0.87 |
| (b) with the rule, spreads from the acting life (a) | 0.14 | 0.83 |

The size held (0.20 against a mark of 0.2) and the ordering fell a hair short (0.87 against 0.88). It is the
best forecast of the stage on both counts taken together: the diluted rule orders as well (0.86) and removes
half as much error (0.11). The finer situations of (a) hurt here, because they spread the same arrivals over
more situations and fewer of them reach the 24 a rule needs.

**Verdict for stage F1, revised.** The holder's outlook at an arrival is a learned forecast with a slow curve:
at ten minutes of life it ranks held over passed at 0.7 and removes none of the base rate's error; at an hour,
learned from arrivals with a rule per situation, 0.87 and a fifth of the error. The mark of 0.9 (the brain's own
cart rate, read with no learning) is not reached at an hour and the curve had not levelled. `PARTIAL`, close:
the gate of §14.3 is met in size and nearly in order, in mature brains only. Per lever: (a) spreads from the
acting life, `NULL` at ten minutes and a small cost with (b) at an hour; kept off; retry if a later stage finds
situations near upright too coarse for the planner's goal. (b) arrivals learned on their own, `NULL` at ten
minutes, `WORKING` at an hour with the rule; this is the form the holder's bid takes in stage F3. What this
costs stage F3: a newborn holder's bid says little for its first several hundred arrivals, so the arbiter
needs the planner to deliver arrivals before the holder can rate them, and the first read of F3 is how the bid's
ranking grows over a life. Not tried, and the natural next lever if the bid proves too slow: a rule shared
across neighbouring situations, since the yardstick shows one form serves every arrival.


### 14.7 Stage F2: the planner alone, in shadow (single pole; design and predictions written 2026-12-29 before any run)

What is built (`PendulumCartPlanner.hpp`, bench `pendulum_cart_f2`; nothing in the brain, in `pendulum_cart_f1` or in
`PendulumCartOutlook.hpp` changes, and the planner sends no command). The run is stage F1's: the 25-tick holder from
hanging, `--knock 5 --mie 0.1`, the holder's outlook beside it.

- **Vocabulary.** A real `ogma::EPM` of the planner's own over the same five readings (identity encoder; each
  reading over its spread from the first half of the babble, frozen there).
- **The graph.** A change of situation is one step of the planner's clock. Each travelled edge (from a situation to
  the next) keeps how often it was taken and the mean and spread of the command over the dwell that ended in it.
  This is the planner's model: given a situation and a command, the next situation is forecast as each edge's count
  times the likelihood of that command under the edge's own record (the spread drawn toward the situation's pooled
  spread while an edge is young; no command bins, no width written).
- **The goal.** Per situation the planner keeps the mean of the holder's bid (the outlook with a rule per
  situation, §14.6) read while there. This is the holder's outlook as the planner sees it.
- **Expected outlook.** A situation's value is the larger of the holder's bid there and the best edge's expected
  value: aim the edge's mean command, weigh every edge out of the situation by the forecast above, take the mean of
  the destinations' values, times 0.97 a step (a named constant: without it a route that circles is worth as much
  as one that arrives). Swept over the whole graph once a second.
- **A route** is the chain of best edges from a situation to one where the holder's bid is the value.

Scored, each forecast taken before the step that tests it is learned:

1. **Next-situation miss.** The probability given to the situation that came, with the command and without it
   (edge counts alone), and how often the first choice was right, by quarter of the life.
2. **Expected outlook before an arrival.** The value 3, 2, 1 and 0 s before each arrival (those not straddling a
   knock-down), for held and passed arrivals, and how well each ranks held over passed.
3. **The route from hanging** at the end of the life: its length in situations and seconds and the value at its end.
4. **Agreement.** The share of steps on which the driver took the planner's best edge, in the 2 s before held and
   before passed arrivals.

Arms: the 25-tick holder driving (the stage's subject); the 32-tick gated brain driving (§14.3's gate: its pumps
are the known answer, the planner still only watching); and `--watch_babble 1`, the planner's graph also learning
from the second half of the babble, where commands are varied.

Predictions (hour lives, 20 brains):

- First choice right rises from the first quarter to the last in both drivers; by the last quarter above 0.5.
- The command adds little under either brain as driver (a brain's command is nearly a function of the state, so
  within a situation it hardly varies): probability given to the situation that came up by under 10% relative.
  With the babble watched it adds more. If the command adds nothing anywhere, the planner has no handle and stage
  F3 needs the planner's own varied commands before it can choose; that is the main thing this stage can refute.
- Under the 32-tick driver the mean value rises at each second toward a held arrival (3 s < 2 s < 1 s < 0 s).
- Under the 25-tick holder, the value 1 s before an arrival ranks held over passed above 0.6 in the second half of
  the life, below the value at the arrival itself (the arrival is decided earlier, but the planner's situations are
  coarse); at the arrival, at least 0.75.
- The route from hanging ends at a value above 0.5 in at least 15 of 20 brains under the 32-tick driver, and takes
  between 1.5 and 6 s (the known answer's median is 2.3 s).

**Result (2026-12-29; 20 brains, hour lives, first 60 s unwatched; runs in `~/xaq_pcart_runs/f2`, `a_*.out`).** The
harness check: the holder's arrivals are stage F1's to the count (5100, 3935 held, 1165 passed), so the planner
changed nothing it watched.

| | 25-tick holder drives | 32-tick brain drives | 25-tick, babble watched | 32-tick, babble watched |
|---|---|---|---|---|
| situations / edges a brain | 116 / 1129 | 146 / 1886 | 121 / 1176 | 152 / 1964 |
| first choice right, quarter 1 → 4, with the command | 0.48 → 0.46 | 0.45 → 0.44 | 0.47 → 0.45 | 0.46 → 0.43 |
| the same by counts alone | 0.40 → 0.37 | 0.36 → 0.33 | 0.40 → 0.36 | 0.36 → 0.32 |
| probability given to the situation that came, last quarter: with command / counts | 0.35 / 0.27 | 0.32 / 0.22 | 0.34 / 0.26 | 0.32 / 0.22 |
| value ranks held over passed, second half: 3, 2, 1, 0 s before | 0.54, 0.58, 0.65, 0.80 | 0.68, 0.52, 0.55, 0.66 | 0.57, 0.60, 0.65, 0.81 | 0.64, 0.55, 0.58, 0.64 |
| held arrivals: value rises at every second, brains | 9 of 17 | 8 of 15 | 12 of 17 | 7 of 15 |
| route from hanging: median situations / seconds / bid at its end | 6 / 0.4 / 0.96 | 3 / 0.2 / 0.94 | 7 / 0.4 / 0.62 | 2 / 0.2 / 0.94 |
| driver took the planner's best edge, last quarter | 0.06 | 0.01 | 0.06 | 0.01 |

Against the predictions:

- **The command is a handle: the prediction that it would add little is refuted, in the useful direction.** With the
  command the probability given to the situation that came is 0.35 against 0.27 by counts (a third more), and the
  command raises it in 20 of 20 brains under both drivers. The main risk this stage could find (a planner with no
  handle) is not there. Watching the babble adds nothing to it.
- **The forecast does not improve with practice: refuted.** First choice right starts at 0.48 and ends at 0.46. It
  is not short of data (98% of steps leave a situation that already has edges; each situation has about ten). It is
  the grain: at this size a situation holds states that go to different places, so the next situation is not
  decided by the present one and the command. The gate "its next-situation miss falls with practice" is not met.
- **The value sees an arrival coming, as predicted under the holder** (0.65 a second before, 0.80 at the arrival;
  predicted above 0.6 and at least 0.75). Under the 32-tick driver almost every arrival is held (221 passed of 3440),
  so its ranking says little, and the value rises at every second in only about half the brains: not met.
- **The route is a shortcut: refuted.** The planner's best chain from hanging reaches a situation the holder rates
  0.94 to 0.96 in 0.2 to 0.4 s; a real swing-up takes over 2 s. The chain strings together steps that are each
  possible from somewhere inside a situation and not from where the state is. The driver takes the planner's best
  edge on 1 to 6% of steps, so in shadow the claim is never tested. The value at hanging (0.65) is the planner's
  optimism, not a forecast.

What this says for the design: the handle and the goal work; the graph at this grain is not a model one can chain.
Next, one lever: the grain of the planner's situations (`--plan_mie` 0.03 and 0.3 beside 0.1), with the route started
from hanging and slow (the first runs took the situation most visited beyond 135 degrees at any speed, which can be a
fast pass through the bottom). Prediction: finer situations raise first choice right above 0.55 and lengthen the
route past 1 s; coarser ones lower both.

**The grain (2026-12-29; `b_*.out`; the 25-tick holder drives).** `NULL`, and the knob is not the handle on the
grain: `--plan_mie` 0.03, 0.1 and 0.3 give 118, 116 and 89 situations a brain. First choice right ends at 0.45, 0.46
and 0.50; the route from hanging and slow is 5 to 6 situations and 0.3 to 0.4 s at every setting, and 0 of 20
brains have a route between 1.5 and 6 s. The prediction (finer raises the forecast above 0.55 and lengthens the
route past 1 s) is not tested, because the vocabulary did not get finer. With about 120 situations over five
readings the graph is about five situations across, a step lasts about 3 ticks, and a chain of five steps crosses
it. Re-use: a count graph may serve once situations are fine enough that a step is a fraction of a second of
motion; the EPM setting that would give that grain has not been found.

**The rule per situation, rolled (built 2026-12-29, `set_roll`, bench `--roll S`, off by default; with it off the
bench's output is unchanged).** §14.2 said the planner's rules are local to the situation; the count graph above is
a weakened slice of that. Per situation, a linear rule gives the change of the five readings over S ticks from the
readings and the mean command. It is rolled for 3 s from the state 3 s ago, on the commands that were sent, the
nearest situation's rule taken at each step (a situation with under 30 steps has no rule and the state is held
there), the angle kept on the circle. A step is learned only once it is 3 s old, so no roll is scored by a rule
that has seen its answer. Scored at 0.5, 1, 2 and 3 s: the angle error, the cosine against the state held still
and against the cosine's own spread, and upright called against upright found; for all rolls, and for rolls that
start with the pole above 1 rad/s and find a rule at every step (the all-rolls score is blind: most of a life is
spent held or hanging still, where holding the state still is right).

Prediction (hour lives, rolls that start moving): the rolled rule removes more than half of the cosine's spread at
0.5 s and at 1 s, and less than a quarter at 3 s (the single rule of §13.7 rolled 0.3 s on two links; a rule per
situation on one pole should do better, and a 3 s roll is 30 steps of compounding). The planner needs about 2 s:
above a quarter at 2 s is the mark for building stage F3 on rolled rules.

**Result, the rolled rule (2026-12-29; 20 brains, hour lives; `c_*.out`; second half of each life).**

Rolls that start with the pole above 1 rad/s and find a rule at every step:

| arm | | 0.5 s | 1 s | 2 s | 3 s |
|---|---|---|---|---|---|
| holder drives, 5 ticks a step | rolls | 3554 | 1744 | 544 | 221 |
| | mean angle error, degrees | 3.6 | 5.4 | 7.1 | 12.1 |
| | cosine's spread removed | 0.99 | 0.95 | 0.92 | 0.79 |
| | error removed against the state held still | 0.98 | 0.86 | 0.73 | 0.53 |
| holder drives, 10 ticks a step | angle error / spread removed | 14.8 / 0.92 | 9.4 / 0.89 | 11.9 / 0.85 | 14.4 / 0.79 |
| holder drives, babble watched | angle error / spread removed | 3.8 / 0.99 | 5.2 / 0.97 | 4.0 / 0.99 | 4.8 / 0.98 |
| 32-tick brain drives | angle error / spread removed | 3.5 / 0.99 | 4.8 / 0.99 | 7.8 / 0.97 | 9.8 / 0.96 |

All rolls (about 60,600 per arm and half): a rule is missing somewhere on the way in 0.30, 0.41, 0.54 and 0.61 of
rolls at the four horizons under the holder (0.40 to 0.91 under the 32-tick brain); the cosine's spread removed is
0.85, 0.83, 0.70, 0.56, and against the state held still 0.25, 0.18, 0.26, 0.26.

- **Where the rules exist they roll for seconds: the prediction is exceeded.** Predicted under a quarter of the
  spread removed at 3 s; measured 0.79, with a mean angle error of 12 degrees after 30 chained steps, 7 degrees at
  the 2 s the planner needs. The mark for building stage F3 on rolled rules (a quarter at 2 s) is met by a wide
  margin. Five ticks a step is better than ten. Watching the babble helps at 2 and 3 s (angle error 4 to 5 degrees).
- **Coverage is the limit, and the score above is a selected one.** A roll counts only if every situation it
  passes has a rule (30 steps learned), which is 221 of the 3 s rolls in half a life against 3554 at half a second;
  rolls through well-visited situations are the easier ones, and brains with few of them drop out of the per-brain
  count (the spread removed is above zero in 17 of 20 brains at 0.5 and 1 s, 13 at 2 s, 7 at 3 s). Whether a rule
  rolls as well through rarely-visited situations is not shown.
- Under the 32-tick driver the score against the state held still is low or negative at 2 and 3 s: nearly all its
  rolls end upright and held, where holding still is right, so that comparison says little there.

**Stage F2 verdict: `PARTIAL`.** Of the gate's two clauses: the planner's expected outlook does see an arrival
coming under the holder (0.65 a second before, 0.80 at the arrival); the next-situation miss of the count graph
does not fall with practice. What the stage establishes for F3: the command is a handle (20 of 20 brains); the
count graph cannot be chained (its routes are shortcuts, `REGRESSION` as a model, re-use above); a rule per
situation can be rolled 2 to 3 s where it exists. The planner for F3 is therefore rolled rules graded by the
holder's bid at the roll's end, and not a path of best edges.

Next lever, one: coverage. A situation without a rule borrows the nearest situation's that has one (the two-link
memory's `recall_inherit`, §13.2), scored on the same table with the "rule at every step" condition dropped.
Prediction: the missing share at 3 s falls from 0.61 to under 0.2 and the spread removed over rolls that start
moving stays above 0.5 at 2 s. Then stage F3: the planner rolls a few command tracks from the present state, grades
each by the holder's bid where it ends, and bids the best against the holder.

**Coverage: borrowed rules, and what the replay test can and cannot say (2026-12-29; `d_*.out`, `e_*.out`, `f_*.out`;
`--borrow 1`, off by default; with it off the bench's output is identical to `c_h25_r5.out`).**

First reading, the prediction refuted. With every roll that starts moving counted (12,001 in the second half; a
rule missing on none), the mean angle error is 9.7, 33, 59 and 73 degrees at 0.5, 1, 2 and 3 s. The 7 degrees at
2 s above was the selected set, as its caveat allowed.

The yardstick that explains it (an instrument: the true model without the room's pushes, started from the brain's
own reading 3 s earlier and given the commands that were sent). On the same rolls it is off by 7.7, 42, 66 and 78
degrees. Checked on a rig with no pushes at all: 8, 46, 67, 77. Near upright any replay of recorded commands
diverges, the true model's included, because a reading error of a tenth of a degree grows about three-hundred-fold
in a second there and the commands were steadying the real pole, not the replayed one. The replay score is blind
near upright. (The selected set scored well there because a rule fitted while the holder holds has the holder's
correction folded into it: it forecasts "the holder keeps it", which is the closed loop and not the rig.)

The fair test: rolls that start above 1 rad/s, scored only while the real pole has stayed beyond 45 degrees of
upright, which is the part of the swing the planner would own. Second half of each life, mean angle error in
degrees (rolls):

| | 0.5 s | 1 s | 2 s | 3 s |
|---|---|---|---|---|
| true model without the pushes (the room's floor) | 2.6 (6505) | 4.8 (4626) | 9.8 (2044) | 14.2 (977) |
| planner's rules, borrowed where missing | 6.2 (6472) | 12.1 (4584) | 18.1 (2038) | 24.0 (990) |
| the same, first half of the life | 14.7 | 22.9 | 30.4 | 35.8 |
| the same, babble watched | 6.2 | 11.7 | 19.7 | 23.9 |
| planner's own rules only (a rule at every step) | 2.4 (2749) | 3.7 (1368) | 4.8 (373) | 5.5 (127) |

- **Through the swing the planner's rules roll to 18 degrees at 2 s, about twice the room's own floor** (10
  degrees: the random pushes alone move the pole that far from any forecast). The cosine's spread removed at 2 s is
  0.40 (the mark was 0.5: not met); against the state held still 0.58.
- **The rolled forecast improves with practice**: 30 degrees at 2 s in the first half hour, 18 in the second. This
  is the clause of the gate the count graph failed.
- **Borrowing gives full coverage at a cost**: no roll lacks a rule, and the error is three to four times that of
  rolls through situations with rules of their own. The rules of rarely visited situations are the weak part.
  Watching the babble does not change it.
- Corrected reading of the earlier table: its 3 s figures mixed in time near upright. Away from upright, rules of
  their own are off by 5 degrees at 2 and 3 s, on the few rolls that have them throughout.

**Stage F2, verdict unchanged: `PARTIAL`, and sufficient to build on.** The planner has a handle, a goal it can see
a second ahead, and a model that rolls through the swing to within twice the room's floor and gets better with
practice. Two things carried into F3: a plan is graded on rolls only as far as the edge of the holder's region
(past it the holder's bid is the forecast, not the roll); and the planner's own commands will visit the swing far
more than the holder's do, so the rarely visited situations should fill in once it has the cart.

### 14.8 Stage F3: the planner with the cart, and the arbiter (single pole; design 2026-12-29, written before any build)

What F2 changes in §14.2's design. A plan is not a path of best edges; it is a short list of command tracks, each
rolled forward by the planner's rules from the present state and graded where it ends. Two parts are needed that
F2 did not have.

- **A grade with a slope far from upright.** The holder's bid is near zero over the whole swing, so a 2 s roll
  from hanging ends where every candidate scores alike. The count graph's value had a slope but was the planner's
  optimism (routes of 0.3 s). The replacement is the planner's **worth** of a situation: what the holder's bid
  went on to be after the planner was there, in fact, as a running average over the following seconds (learned
  tick by tick from the situation that came next; the averaging time is the holder's own outlook window, 2 s). It
  is a record, not a chain of best cases, so it cannot invent a shortcut; and it follows whoever is driving, so it
  rises as the plans improve. A track's grade is the worth of the situation nearest its rolled end.
- **The tracks.** A handful of command tracks, each a command per tenth of a second over 2 s, carried from step to
  step, shifted forward, the worst replaced by a varied copy of the best or by a random one. Each is rolled as far
  as the edge of the holder's region or 2 s. The planner sends the first command of the best track and bids its
  grade. The random tracks are also the planner's own varied commands, which the swing's rarely visited situations
  need (§14.7).

The arbiter as in §14.2: each loop bids, the owner keeps the cart until the other leads by a margin taken from the
running spread of the difference. The holder's bid is its outlook (§14.6). The single-pole brain's rule is one rule
over the whole circle and keeps learning from all motion, as it does in phase 1; the protection of an idle
loop's learning is for the two-link holder (F5).

**First, in shadow (one lever, `worth`, read only):** does the worth see an arrival coming better than the count
graph's value did (0.54, 0.58, 0.65, 0.80 at 3, 2, 1, 0 s before, second half of an hour)? Prediction: the worth
ranks held over passed at 0.6 or more at 2 s before and 0.7 or more at 1 s before; and at hanging and slow it is
above the holder's bid there in the brains that swing up and near zero in the three that never leave hanging (a
record cannot promise what has never happened, which is the limit the random tracks are there to break).

**Result, the worth in shadow (2026-12-29; `h_h25.out`; 20 brains, hour lives, the 25-tick holder drives; every
other line of the bench's output identical to the run without it).** Learned at each change of situation from the
mean bid over the stay and the worth of the situation entered. (A first form that learned every tick moved a
hundredth as fast as intended while the pole stayed in one situation and read near zero everywhere; `g_h25.out`.)

| ranks held over passed, second half | 3 s before | 2 s | 1 s | at the arrival |
|---|---|---|---|---|
| count graph's value (§14.7) | 0.54 | 0.58 | 0.65 | 0.80 |
| worth | 0.58 | 0.58 | 0.68 | 0.75 |

- The prediction (0.6 at 2 s, 0.7 at 1 s) is narrowly not met: 0.58 and 0.68. The worth sees an arrival coming
  about as well as the count graph's value did, and not better.
- At hanging and slow it behaves as predicted: 0.05 to 0.18 in the brains that swing up, where the holder's own
  bid is 0.00 to 0.11, and 0.00 to 0.02 in the brains that rarely or never leave hanging. So it has a slope from
  hanging toward upright where the holder's bid has none, and it promises nothing that has not happened.
- Verdict: `PARTIAL`, kept as the grade of a rolled track's end for stage F3. Its limit is on record before the
  build: in a brain that has never been upright the worth is flat, and only the planner's random tracks can
  change that.

**The build (2026-12-29; lever `--arb`, off by default; written before the first run).**

- *Tracks.* The planner carries a handful of command tracks (16), each a command per tenth of a second over 2 s.
  Every tenth of a second each is shifted on by one command and rolled from the present readings by the planner's
  rules (the nearest situation that has a rule). Half are kept; a quarter are replaced by varied copies of the
  leader and a quarter by random tracks.
- *Grade.* A track's grade is the best worth it reaches, lowered by the time it takes to get there at the worth's
  own averaging rate: the largest over its steps of (1 − 1/100)^ticks × the worth of the situation nearest the
  rolled state. This is the worth's own definition carried along the track (while the pole travels the holder's
  bid is near zero), so it adds no constant. It replaces "rolled as far as the edge of the holder's region": no
  edge is written anywhere. The planner's bid is its leader's grade.
- *Arbiter.* The holder's bid is its outlook for the present state. The owner keeps the cart until the other's bid
  leads by one running spread of the difference between the two bids (the recipe's hysteresis; no dwell, no
  angle). The holder owns the cart at the start.
- *What keeps running.* The holder computes its command every tick whoever owns the cart, from the present
  readings. Its one rule learns from all motion, as in phase 1. The planner's rules, map and worth learn from all
  motion too.

Arms on the same 20 brains, hour lives, hung again after 5 s upright: the 25-tick holder alone (`--arb 0`, which
must reproduce stage F1's arrivals to the count); the two loops (`--arb 1`); the 32-tick brain alone as the known
answer.

Metrics: each loop's share of the time the pole is beyond 45° of upright, brain by brain (read first); the time
from a hang to the next hold (upright within 10° and under 1 rad/s for a second), median over the second half of
the life, and the first one; the share of arrivals that pass; the share of the hour held; hand-overs a minute.
Blind spots: a short time to hold is blind to a planner that throws the pole through upright (read the passed
share); the hour's share held is blind to who did the work (read the shares).

Predictions.

1. In the brains that swing up under the holder alone, the planner has the cart for between 0.2 and 0.9 of the
   time the pole is down.
2. In the three brains that rarely or never leave hanging under the holder alone, the planner's worth stays flat,
   its bid ties the holder's at zero, and the holder keeps the cart: the absorbing state of §14.3's blind spot,
   expected here, and the reason for the next lever (a bid for the planner where its rules are unsure).
3. Median time from a hang to the next hold, second half: shorter with the two loops than with the holder alone
   in at least 14 of the brains that swing up.
4. The passed share of arrivals is lower than the holder alone's (0.23 over the hour).

What would make these fail: the rules' forecast is 18° out at 2 s and the grade takes the best point of a noisy
roll, so the grade may be the roll's optimism and not the track's merit. The check is the planner's bid against
what the holder's bid went on to be.

**Result, the two loops (2026-12-29; `~/xaq_pcart_runs/f3/a_*.out`; 20 brains, hour lives, hung again after 5 s
upright; n = 20, same seeds in every arm).** With the lever off the F2 bench's output is identical to before, and
the F3 bench with the arbiter off reproduces stage F1's arrivals to the count (5100, 3935 held, 1165 passed).

| | holder alone (25 ticks) | two loops, arbiter by bids | planner whenever the pole is down (control) | known answer (32 ticks) |
|---|---|---|---|---|
| held (within 10° and under 1 rad/s), share of the hour | 0.371 | 0.422 | 0.066 | 0.826 |
| holds of 5 s (second half) | 3864 (1930) | 4854 (2635) | 620 (403) | 3435 (1751) |
| hang to the next hold of 1 s, median (second half) | 6.8 s (6.9 s) | 4.2 s (3.9 s) | 7.1 s (6.7 s) | 3.6 s (3.6 s) |
| arrivals that pass | 0.228 | 0.296 | 0.985 | 0.064 |
| brains that reach a hold | 17 | 17 | 14 | 20 |

Brain by brain, of the 17 that swing up under the holder alone: the time from a hang to a hold in the second half
is shorter with the two loops in 16, the hour's share held is higher in 15, and the second half has more 5 s holds
in 16. Seven brains reach 3.2 to 3.7 s, the known answer's 3.3 to 3.6 s; the holder alone reaches that in one.

Against the predictions:

1. *The planner's share while the pole is down, 0.2 to 0.9:* not met as written. It is 0.02 to 0.27 in 15 of the
   17, under 0.2 in 11. The planner is given the cart briefly and often (3 to 27 hand-overs a minute), and that is
   enough for the gain.
2. *The three brains that never leave hanging stay stuck with the holder:* met (seeds 0, 10, 17; share 0.00). A
   fourth, seed 11, swings up but its planner never gets the cart, and its numbers equal the holder alone's.
3. *Shorter hang to hold in at least 14:* met, 16 of 17.
4. *Fewer arrivals pass:* not met over all brains, 0.296 against 0.228. One brain carries most of it: in seed 16
   the planner holds the cart 0.73 of the time the pole is down, 86% of its arrivals pass and its share held falls
   from 0.335 to 0.190. Without seed 16 the passed share is 0.220 against 0.226: unchanged.

The control reads the arbiter's part: the planner with the cart whenever the pole is beyond 45° throws the pole
through upright (98.5% of arrivals pass, held 0.066). The gain is the planner's short turns placed by the bids, not
the planner's commands as such. The planner's bid while the pole is down follows what the holder's bid went on to
be (correlation 0.74), and runs under it (0.14 against 0.20).

Gate (§14.3): **not passed.** 17 of 20 hold, not 20; seven brains are within the known answer's time, ten are
slower (4.4 to 29 s); the absorbing state appears once on each side that matters (seed 16 on the planner; seeds 0,
10, 11, 17 with the planner never given the cart).

Verdict: **`WORKING` as a signal** (n = 20, one room, fixed seeds, no perturbation yet): the two loops beat the
holder alone in 16 of 17 brains that swing up, and seven reach the known answer's time. Three things are open, each its own
lever:

- *A brain that has never been upright has nothing to bid.* The worth is a record of the holder's upright share,
  and it is flat until the first hold. Giving the planner the cart is not enough either: under the control, seeds
  0, 10 and 17 still never hold. The planner needs a grade with a slope before the first success.
- *One brain is absorbed by the planner* (seed 16). Its bid is the best point of a noisy roll; where the rules are
  poor the bid is the roll's optimism.
- *Ten brains are slower than the known answer.* In seven of them the planner's share is 0.10 or less.

**A defect in the first build, and the rerun (2026-12-29; `b_arb1.out`, `b_arb2.out`).** With every track's grade
equal, as in a brain whose worth is flat, the sort kept the tracks in their old order and the leader settled on one
constant command: the control arm's stuck brains had 0 arrivals and 8 to 22 situations because their planner hardly
moved the cart. Tracks of equal grade are now drawn at random. The first table's control column is therefore a
measurement of that defect in the brains with a flat worth; the arbiter arm is little changed.

| second build | holder alone | two loops, arbiter by bids | planner whenever the pole is down (control) |
|---|---|---|---|
| brains that reach a hold | 17 | 17 | **20** |
| held, share of the hour | 0.371 | 0.437 | 0.362 |
| holds of 5 s (second half) | 3864 (1930) | 5017 (2750) | 4269 (2461) |
| hang to the next hold of 1 s, median, second half | 6.9 s | 3.9 s | 6.5 s |
| arrivals that pass | 0.228 | 0.344 | 0.909 |

- With the planner driving the whole swing, **all 20 brains reach a hold**, the three that never leave hanging
  under the holder included (first hold after 67 to 72 s; then a hold every 6 to 7 s, held 0.40 to 0.43 of the
  hour). The planner's varied commands break the absorbing state; what is missing under the bids is only that the
  planner is never given the cart there.
- The control is even across brains (5.8 to 7.8 s in 18 of 20) and the bids are not: under the bids the fast
  brains reach 3.1 to 3.6 s, but four slow ones (seeds 5, 9, 11, 13: 12 to 28 s, planner's share 0.02 to 0.04) are
  two to four times slower than under the control. The planner underbids: its bid while the pole is down averages
  0.14 where the holder's bid went on to average 0.22.
- Under the control 91% of arrivals pass and two brains lose the hold they had (seeds 2 and 9), so the control is
  not a design.

**Next lever, `--tie` (off by default; written before its run).** The holder keeps the cart only while its bid
leads: a holder that does not lead by the margin gives the cart up. Where the two bids have never differed (a
brain that has never been upright: both zero, no spread) the planner's varied commands then have the cart; where
they differ the rule is the same as before except at exact equality. Prediction: seeds 0, 10 and 17 reach a hold
within two minutes and then behave like the others; the other 17 change little.

**Result, `--tie` (2026-12-29; `c_tie.out`; off, the bench's output is identical to the second build's).**

| | holder alone | arbiter by bids | bids with `--tie` | control | known answer |
|---|---|---|---|---|---|
| brains that reach a hold | 17 | 17 | **20** | 20 | 20 |
| held, share of the hour | 0.371 | 0.437 | 0.450 | 0.362 | 0.826 |
| holds of 5 s (second half) | 3864 (1930) | 5017 (2750) | 5296 (2787) | 4269 (2461) | 3435 (1751) |
| hang to the next hold of 1 s, median, second half | 6.9 s | 3.9 s | 4.2 s | 6.5 s | 3.6 s |
| arrivals that pass | 0.228 | 0.344 | 0.398 | 0.909 | 0.064 |
| brains with the planner's share while down above 0.95 or below 0.05 | | 8 | 4 (0.03 to 0.05) | | |

- Prediction, the three stuck brains reach a hold within two minutes: met in one, close in two (92, 149 and 188 s).
  All 20 brains now hold. They do not then behave like the others: a hold every 33 to 43 s, held 0.10 to 0.14.
- Prediction, the other 17 change little: partly. The medians and totals are close, but single brains move both
  ways by more than a second (seed 15 from 5.0 to 3.7 s, seed 1 from 4.8 to 8.8 s), and seed 16 is no longer
  absorbed by the planner (its share 0.81 to 0.06, held 0.31 to 0.41). The rule acts at more than exact ties.
- Gate (§14.3): 20 of 20 hold: **met**. First hold within twice 2.3 s of a hang: met in 8 brains (3.1 to 4.3 s),
  not in 12 (4.7 to 43 s). No brain has a loop above 0.95; four have the planner under 0.05. **Not passed.**
- What separates the slow brains: under the control, nine of them (seeds 0, 1, 5, 6, 9, 10, 11, 13, 17) reach a
  hold every 6 to 8 s; under the bids they take 9 to 43 s with the planner's share at 0.03 to 0.10. In those
  brains the bids give the planner too little of the swing. The next step is a reading of the two bids there
  before any lever.

Verdict for `--tie`: `WORKING` as a signal for what it was built for (the absorbing state at hanging is gone in 3
of 3 brains, and in seed 16), kept on. Stage F3 stays `PARTIAL`.

**The two bids at hanging (2026-12-29; `d_tie.out`, the same run as `c_tie.out` with one more line a brain).** While
the pole hangs and is slow (beyond 135°, under 1 rad/s):

| brains | share of the life hanging and slow | holder's bid | planner's bid | arbiter's margin | ticks on which the planner leads by the margin |
|---|---|---|---|---|---|
| the six slowest (seeds 0, 5, 9, 10, 13, 17; 23 to 43 s a hold) | 0.57 to 0.73 | 0.003 to 0.008 | 0.05 to 0.12 | 0.17 to 0.30 | 0.000 to 0.012 |
| the eight within the gate's time | 0.02 to 0.33 | 0.02 to 0.23 | 0.15 to 0.31 | 0.18 to 0.39 | 0.00 to 0.37 |

The planner does lead at hanging, in every brain: its bid is ten times the holder's there. But the lead (about
0.1) is smaller than the margin (0.2 to 0.3), and the margin is mostly the planner's own bid moving from one
replanning to the next (the best of 16 partly random tracks). The arbiter does what it was built to do with a lead
it cannot tell from noise on any one tick. What it lacks is a way for a small lead that persists to count.

**Next lever, `--accrue` (off by default; written before its run).** The lead is accumulated while it keeps its
sign: the challenger takes the cart when the summed lead over those n ticks, divided by √n, exceeds the same
margin (one spread of the difference). With n = 1 this is the rule as built, so a large lead still changes hands
at once; a lead of a third of a spread needs about nine ticks. No constant is added. Predictions: (1) in the six
slowest brains the planner's share while the pole is down rises above 0.2 and the time from a hang to a hold falls
below 12 s; (2) the eight brains inside the gate's time stay inside it; (3) the risk is the planner's capture
(seed 16's case) and more arrivals that pass: read the passed share and each brain's share held against `--tie`.

**Result, `--accrue` with `--tie` (2026-12-29; `e_accrue.out`; off, the bench's output is identical to the build
before it; n = 20, same seeds, hour lives).**

| | holder alone | bids with `--tie` | bids with `--tie --accrue` | control | known answer |
|---|---|---|---|---|---|
| brains that reach a hold | 17 | 20 | 20 | 20 | 20 |
| held, share of the hour | 0.371 | 0.450 | **0.636** | 0.362 | 0.826 |
| holds of 5 s (second half) | 3864 (1930) | 5296 (2787) | **7635 (4086)** | 4269 (2461) | 3435 (1751) |
| hang to the next hold of 1 s, median, second half | 6.9 s | 4.2 s | **3.3 s** | 6.5 s | 3.6 s |
| brains at 4.6 s or less (second half) | 4 | 8 | **17** | 0 | 19 |
| arrivals that pass | 0.228 | 0.398 | 0.343 | 0.909 | 0.064 |
| planner's share while the pole is down, range over brains | 0 | 0.03 to 0.27 | 0.18 to 0.38 | 1 | 0 |

- Prediction 1 (the six slowest: share above 0.2, a hold under 12 s): met in all six. Seeds 5, 9 and 13 go from 23
  to 30 s to 3.6 to 3.9 s, the known answer's own time in those brains; seeds 0, 10 and 17, the three that never
  left hanging under the holder alone, reach 6.1, 4.9 and 9.7 s.
- Prediction 2 (the eight inside the gate's time stay inside): met, all eight are faster (3.0 to 3.4 s).
- Prediction 3 (the risk): no brain is captured. The planner's share is 0.18 to 0.38 in every brain, 21 to 34
  hand-overs a minute. The passed share falls against `--tie` (0.34 from 0.40) and stays above the holder alone's
  (0.23). Every brain's share held is above its value under the holder alone (seed 2 level: 0.760, 0.759).
- Every one of the 20 brains is faster from a hang to a hold than under the holder alone, and 16 are as fast as or
  faster than the known answer in the same brain.
- What the two loops do not match is the share of the hour held, 0.64 against the known answer's 0.83. A third of
  arrivals pass, against 6%. (The count of 5 s holds is higher than the known answer's because the known answer's
  holds are seldom read as still for 5 s on end, so the hand comes less often there; the count compares the arms
  that share a holder.)

Gate (§14.3): 20 of 20 hold: met. Neither loop above 0.95 or stuck near 0: met. The first hold within twice 2.3 s
of a hang: 17 of 20 on the second-half median; the three outside (4.9, 6.1 and 9.7 s) are the brains that had no
hold at all before, and in one of them (seed 17) the known answer itself takes 20.8 s. From birth the first hold
is as late as 204 s in the brains whose record starts empty. **Read as passed on 17 of 20, and named as such.**

Verdict: stage F3 **`WORKING`, a signal** (n = 20, fixed seeds, one room, no perturbation). On the single pole,
where the known answer is a longer look-ahead, a second loop that plans 2 s ahead with rules it learned itself,
graded by a record of the holder's own outlook, and an arbiter with no angle or dwell written, takes the unreliable
holder from 17 brains and 6.9 s to 20 brains and 3.3 s. Not shown: perturbation (F4); varied worlds; whether the
passed third can be brought down (the planner's grade says nothing about how the pole arrives beyond what the worth
records); two links.

Levers of the stage and their state: `--arb 1` on; `--tie 1` on; `--accrue 1` on; all default off in the bench.

### 14.9 Stages F5 and F6: the two loops on two links (design, short tests and predictions written 2026-12-29 before the powered run)

**Order changed by the operator, 2026-12-29.** Stage F4 (taps and knock-downs on the single pole) is skipped as a
gate: stage F3 already let the pole hang after every 5 s hold, so each brain made hundreds of recoveries from
hanging, and the perturbation test belongs on two links (F7).

**What was built** (`pendulum_cart2_f5`; `PendulumCart2Session::set_phase3`, `drive_next`, `hang`;
`PendulumCart2Brain::read`, `resume`; the outlook and the planner made to take any number of readings,
`PendulumCartOutlookT<8>` and `PendulumCartPlannerT<8, 2>`). All of it is off unless called. Checked with it off:
the stage F2 and F3 benches and the two-link bench (`pendulum_cart2_d2` with `best20`'s flags, 4 seeds) give output
identical to the builds before.

- **The holder** is a saved six-hour brain of `best20` (§13.2), resumed in a world it has not met (seed + 7000).
- **The life.** A held stretch runs from a placing or a catch until a link passes 45°, or until it is 5 s old, when
  a hand lets the links hang (`--knock 5`, stage F3's knock). The links then swing until the brain has read both
  links within 10° and under 1 rad/s for half a second (a catch: the held stretch starts again, no hand), or until
  20 s have passed, when the hand places them (`--wait 20`; the late hand of §13.9, a scaffold). `--kick W` replaces
  the hang by a push of W rad/s on both links, so that the swing starts from a fall.
- **The protection of §13.9, an instrument.** While the links swing, the holder acts by its look-ahead alone, its
  memory sees nothing and its rule learns nothing. While the planner has the cart the holder does not choose at all
  and its rule does not learn from that tick; when it gets the cart back, what it had planned or imagined is dropped
  and its estimates, which were kept up, stand (a hand-over starts from the body).
- **The planner and the outlook** read the state as the brain reads it, eight readings: sine and cosine of each
  link's angle, the two rates, the cart's place and rate, each over its own spread from 60 s of random commands
  from hanging (holder muted). "Upright" for the outlook is the catch's own condition.
- **The arbiter** is stage F3's, with `--tie` and `--accrue`. For the first 300 s the holder keeps the cart whatever
  the arbiter says (`--shadow`), so that neither record is empty when it starts to be obeyed: the outlook here is
  newborn although the holder is six hours old, and in a first test without this the planner took the cart during
  the first holds (placed starts held to 5 s: 4 of 12 in the first third of a 4-minute life, 12 of 13 in the last).
- **Arms.** `--arb 0`: the holder has the cart throughout and the planner watches (stage F5). `--arb 1`: by bids
  (stage F6). `--arb 2`: the planner has the cart whenever the links swing (a control).
- **Read-outs.** Placed starts held to the knock (the holder's level; `b20_ctl` had 92% of stretches past 5 s);
  swings ended by a catch; catches held to the knock; returns within 45° by length; arrivals (both links within
  10° having been beyond 45°) and the faster link's rate at each, since a catch needs a slow arrival and a count
  of arrivals is blind to speed; each loop's share of the swing and of the held time; the planner's rolled rule
  against the state held still, at 0.5, 1, 2 and 3 s.

**Short tests before the powered run (4 to 6 brains, 4 to 10 minutes each; signals).**

| arm | arrivals | faster link's rate at an arrival (median, by third) | catches | planner's rule 0.5 s ahead (1 exact, 0 no better than the state held still) |
|---|---|---|---|---|
| holder throughout, hang (4 brains, 4 min) | 0 | none | 0 | 0.37 |
| holder throughout, push of 2 rad/s (4 brains, 10 min) | 14 | 6.3, 4.7, 4.2 rad/s | 0 (2 returns of 1 s, longest 1.6 s) | 0.47 |
| planner whenever the links swing, hang (6 brains, 7 min) | 201 | 22.8, 16.8, 19.6 rad/s | 0 | not read |
| planner whenever the links swing, push (4 brains, 10 min) | 426 | 25.8, 19.8, 14.9 rad/s | 0 | 0.05 |
| by bids, hang (4 brains, 10 min) | 2 | 3.7, 0.9 rad/s | 0 | 0.50 (planner's share of the swing 0.00 to 0.04) |

- **The rate readings are right.** Checked against the rig: under random commands from hanging the links' true
  rates are 9.8 and 12.9 rad/s rms (largest 43 rad/s), and the brain's reading is within 1.2 and 1.5 rad/s rms.
- **The planner's random tracks whirl this rig.** Its arrivals come at 15 to 25 rad/s; the catch asks for under
  1 rad/s. The holder's own look-ahead after a push arrives at 4 to 6 rad/s.
- **The planner's rule does not forecast the motion the planner makes.** On the holder's motion it removes half the
  error of the state held still at 0.5 s (0.47 to 0.50) and nothing at 1 s. On its own motion it removes nothing at
  0.5 s (0.02 to 0.06, 60° off). A link at 20 rad/s turns 2 rad in one 5-tick step, and a rule that is linear in
  the readings inside a situation cannot follow that. So the planner's grades are noise, its leader is a random
  track, and random tracks whirl the links: the planner makes the motion it cannot predict.
- **Four changes to the planner were tried on 4 brains each, with the planner always in the swing, and none moved
  it** (each off by default, single-pole output identical with them off): `--near 1` (a rolled state graded by
  nearness to every situation's worth, the largest of worth / (1 + d²/q²) with q² the map's own quantisation error,
  so that an empty record still has a slope); `--track 5` and `--track 3` (tracks as short as the rule's reach);
  `--rest 1` (one candidate track that sends nothing); `--gentle 1` (no random start, and tracks drawn at the size
  of the holder's own commands while it holds). Arrivals stay at 12 to 26 rad/s and the rule's skill at 0.5 s stays
  under 0.06 in every one. These are signals at n = 4 and 10 minutes, recorded so they are not tried again blind.

**Predictions for the powered run** (`p_arb0`, `p_arb1`, `p_arb2`, `p_arb0_kick`; 20 brains, 30 minutes after the
random start, no added lever; written after the short tests above and before any powered output).

1. *The holder keeps its level in every arm:* placed starts held to 5 s at 0.85 or more in each third, with no
   fall across thirds (stage F5's gate: the damage of §13.9 does not return).
2. *No arm produces catches.* Fewer than 1 swing in 100 ends in a catch in any arm; a brain with five catches
   would be a surprise worth stopping for.
3. *By bids, the planner does not get the cart:* its share of the swing under 0.1 in at least 15 of 20 brains.
   It has earned no worth (no lived route ends in a hold), and the holder's bid in the swing is drawn toward a base
   rate that the hand's placings raise.
4. *The control is worse than the holder alone on the graded measure:* arrivals several times as many and at
   more than twice the rate.
5. *The planner's rule with 30 minutes of the holder's motion (`p_arb0`):* above 0.4 at 0.5 s, under 0.25 at 1 s,
   at or under 0 at 2 s. A value above 0.3 at 2 s would say the rule only needed more life, and would reopen the
   command tracks.
6. *After a push the holder's look-ahead returns more than after a hang:* more returns of half a second in
   `p_arb0_kick` than in `p_arb0`, a handful of a second or more, none held to 5 s.

**Result of the powered run (2026-12-29 to 12-30; 20 saved brains, 30 minutes each, world seed 7000, one world seed:
a signal at full brain count, not a finding).**

| | holder throughout | by bids | planner always in the swing | holder, push of 2 rad/s |
|---|---|---|---|---|
| placed starts held 5 s, by third | 0.91 / 0.81 / 0.72 | 0.91 / 0.79 / 0.67 | 0.91 / 0.81 / 0.62 | 0.90 / 0.86 / 0.67 |
| swings ended by a catch | 0 of 1462 | 4 of 1466 | 0 of 1466 | 3 of 1452 |
| catches held 5 s | 0 | 2 | 0 | 1 |
| returns of 0.5 s / of 1 s | 21 / 0 | 54 / 7 | 8 / 0 | 47 / 9 |
| faster link at an arrival, median by third (rad/s) | 4.5 / 4.7 / 4.1 | 6.2 / 10.1 / 11.7 | 17.9 / 17.1 / 16.9 | 4.3 / 4.2 / 4.6 |
| planner's share of the swing, by brain | 0 | 0.19 to 0.60 | 0.83 | 0 |
| planner's rule at 0.5 / 1 / 2 / 3 s | 0.66 / 0.35 / 0.24 / 0.04 | 0.28 / 0.00 / -0.07 / -0.13 | 0.05 / -0.05 / -0.11 / -0.14 | 0.59 / 0.11 / -0.04 / 0.00 |

Against the predictions:

1. *The holder keeps its level:* **failed, in every arm, including the one where the planner never has the cart.**
   The short tests ran 4 to 10 minutes and could not show a fall that takes 20.
2. *No catches:* met. Seven catches in about 5,800 swings, three held to 5 s.
3. *By bids the planner does not get the cart:* failed. It had 0.19 to 0.60 of the swing in every brain. The
   holder's bid in the swing fell with the holder (below), and the planner's arrivals are faster than the holder's.
4. *The control is worse than the holder alone:* met (17 rad/s at an arrival against 4.5).
5. *The rule on the holder's motion:* 0.66 / 0.35 / 0.24, better than predicted at 0.5 s and 1 s, under the 0.3 at
   2 s that would have reopened the command tracks. On the planner's own motion it stays at nothing.
6. *A push returns more than a hang:* met.

**Why the holder fell: the swing reaches the hold through a running size that was not paused** (controls, holder
throughout, 20 brains, 30 minutes; `--bar 5` counts a placed start as held at 5 s whatever the knock).

| life | placed starts held 5 s, by third |
|---|---|
| 5 s stretches, 20 s swings (`p_arb0`) | 0.91 / 0.81 / 0.72 |
| 5 s stretches, no swing (`--wait 0`) | 0.94 / 0.95 / 0.95 |
| 60 s stretches, no swing (`--knock 60 --wait 0`) | 0.95 / 0.91 / 0.97 |
| 60 s stretches, 20 s swings (`--knock 60`) | 0.82 / 0.57 / 0.41 |

The short stretches are not the cause; the swing is. With the rule not learning and the memory paused, two running
sizes in `PendulumCart2Brain::observe` still follow the swing: the rule's recent error (`err_ms_`, a window of 500
ticks), which sizes the noise of the imagined attempts (`--imagine_noise 1`), and the estimate's two variances
(`fqv_`, `f3P_`), which grow in the swing and come back at 1 % a tick. After each placing the holder imagines for
about 10 s with noise the size of the swing's error, and those imagined attempts are credited to the memory, so the
damage adds up. Lever `--guard` (`set_phase3_guard`; off by default, output identical with it off): both sizes are
kept when a swing begins and put back when it ends. Bit 1 the rule's recent error, bit 2 the estimate's variances.

| guard (holder throughout, 5 s stretches, 20 s swings) | placed starts held 5 s, by third |
|---|---|
| off (`p_arb0`) | 0.91 / 0.81 / 0.72 |
| 1, the rule's recent error | 0.93 / 0.93 / 0.93 |
| 2, the estimate's variances | 0.91 / 0.82 / 0.74 |
| 3, both | 0.96 / 0.95 / 0.95 |

Verdict on the guard: `WORKING` in this context (a signal: 20 brains, one world seed, loud and flat across thirds).
The rule's recent error carries the cumulative damage; the variances alone do nothing to the trend and add two
points of level on top of the first. With both, the level equals the life with no swing. Stage F5's gate is met
with `--guard 3`, and every later two-link run carries it. The principle (for the doctrine): pausing a learner
means pausing every running size its learning reads, not only its weights; the same fault as §13.9's, one layer
down. Whether the §13.9 late-hand numbers carried the same fault is not re-measured here.

**The arbiter arms again with the guard on** (`--guard 3`; 20 brains, 30 minutes; the first run's arbiter arms were
measured on a falling holder).

| `--guard 3` | holder throughout (`g3`) | by bids (`g3_arb1`) | planner always in the swing (`g3_arb2`) |
|---|---|---|---|
| placed starts held 5 s, by third | 0.96 / 0.95 / 0.95 | 0.96 / 0.95 / 0.95 | 0.96 / 0.97 / 0.96 |
| swings ended by a catch | 0 of 1441 | 7 of 1442 (5 brains) | 0 of 1440 |
| catches held 5 s | 0 | 1 | 0 |
| returns of 0.5 s, by third | 0 / 2 / 1 | 16 / 29 / 31 | 2 / 2 / 6 |
| faster link at an arrival, median by third (rad/s) | 4.3 / 4.8 / 4.8 | 4.7 / 9.4 / 10.7 | 20.3 / 17.4 / 17.0 |
| arrivals with both links under 2 rad/s | (65 arrivals in all) | 32 of 997 | 3 of 3613 |
| planner's share of the swing, by brain | 0 | 0.17 to 0.55 | 0.83 |
| planner's rule at 0.5 / 1 / 2 s | | 0.32 / 0.03 / -0.10 | 0.05 / -0.06 / -0.15 |

**Verdicts (context: two links, saved six-hour brains, 30 minutes, hang at 5 s, hand after 20 s, one world seed).**

- **Stage F5, the holder protected through a life of swings: `WORKING` with `--guard 3`.** The level is 0.95 to
  0.97 in every third of every arm, whoever has the cart in the swing.
- **Stage F6, the two loops getting two links up from hanging: `NULL`.** Seven catches in 1,442 swings, one held to
  5 s; nothing a viewer would call swinging up. The arbiter does what it was built to do: by bids the mixture
  returns near upright for half a second 76 times against 3 for the holder alone and 10 for the planner always, so
  the shared cart is better than either loop, and the count rises across thirds. But the arrivals get faster as the
  planner's share grows, and the outlook has no slope to grade them by: 2 arrivals in 846 were followed by a hold.
- **The planner's form of F3 (16 random command tracks rolled through a per-situation linear rule, graded by a worth
  record of lived routes) does not carry to two links.** Not a verdict on a plan longer than the look-ahead. What
  failed, in order of what the measurements say: (1) the rule has no skill on the motion the planner makes (0.05 at
  0.5 s against 0.66 on the holder's motion), because random full-size tracks whirl the links at 17 rad/s and a link
  at that rate turns 2 rad in one step; (2) the worth record is empty, because no lived route ends in a hold, so
  there is nothing for a track to be graded toward; (3) four changes to the tracks and the grading moved neither.
  Re-use context: the form is worth retrying once lived routes into the hold exist (worth has an end to start from)
  and the planner's motion stays inside what its rule can follow.

**What the result says to build next (not built).** The single pole had a route into the hold from the first hour:
the holder's own look-ahead swung it up one time in four, and the worth record grew back from those. Two links have
none. The missing piece is a supply of lived arrivals that end in a hold, and the smallest source is the hold's own
edge:

1. *Size the basin.* `--kick W` at several sizes with `--guard 3`: the share of held stretches still held 1.5 s
   after a push of W. This is an instrument, and it says where the edge is for each brain.
2. *Grow it from the inside.* A life of pushes drawn at the edge the brain survives about half the time (the size
   set from the brain's own survival record, not a constant). Every recovery is a lived route from outside the
   quiet hold back into it, which is what the outlook and the worth record are graded on, and the holder learns
   from recoveries as it does from any held tick. Prediction to write before the run: the push the brain survives
   half the time grows across the life.
3. *Then the planner again,* from where the basin's edge has reached, with its tracks bounded to the motion its rule
   follows. Whether the grown basin ever meets the swing from hanging is the open question; the true model needs
   about 4 s and 4.3 m/s² RMS (§13.9), so the gap is large.

This is the operator's curriculum idea (the hand's help withdrawn in steps) turned to face outward from the hold.

### 14.10 Stage F6b: releases from outside the hold, against a finished holder (design and predictions written 2026-12-30 before any run)

**Why.** Operator, 2026-12-30: in an application the holding skill would be a mature brain that is shipped, and the
slower loop is built on it; a hand-over the holder keeps is the planner's success. §14.9 had that holder and still
gave the planner no success to grade toward, because every swing began at hanging. This stage starts the links
where successes exist and lets the start move outward as they are earned.

**The life (`--release 1`).** No hang and no placing. A hand sets both links at rest at angles drawn normal with
spread L (the *level*, radians; each link drawn separately, so leaning and buckled starts both occur) and lets go.
A release is a success when a held stretch reaches `--success` seconds (3) within `--limit` seconds (8) of the
release; a link past 45° on the way is allowed if the brain itself catches the links again. After a success the
level is multiplied by `--step` (1.1) and after a failure divided by it, so the level settles where the brain
recovers half its releases; it starts at 2°. The level is the measure, and the hand is a named scaffold (stage F7
removes it). The step and the two times are bench constants, not brain constants.

**The holder.** A release inside 45° is a held stretch to the holder: it acts with its memory, as it does on any
placed start. Past 45° it is a swing as in §14.9 (look-ahead alone, nothing learned, `--guard 3`). `--freeze 1`
(lever): the holder's whole brain is read back from its saved file at every release, so nothing it learns in this
life outlasts one release. That is the finished skill of the operator's frame, and it makes the level a property of
the planner and arbiter alone. `--freeze 0` is the same holder learning as it always has.

**Arms** (20 saved brains, 30 minutes, `--guard 3`, the holder keeps the cart for the first 300 s): holder alone
frozen; by bids frozen; holder alone learning; by bids learning.

**Read-outs.** The level by third of the life (median over brains of each brain's median); the share of releases
recovered (0.5 if the staircase has settled); the widest release recovered; recovered releases that went past 45°
and were caught; the planner's share of the ticks. Blind spots: a level can rise by drift if the staircase is
unsettled (read the recovered share beside it); a recovered release that drifts to the rail's end and survives 3 s
is counted (the next release shows it); a brain may recover lean starts and no buckled ones at the same level.

**Predictions.**

1. *Holder alone, frozen:* the level settles in the first third and stays flat (thirds within 10 % of each other),
   between 5° and 25°.
2. *By bids, frozen:* a tie with the holder alone (within 15 % in the last third). The planner's record now has
   ends to work from, but its tracks are still random and its rule still fails on fast motion; a level 1.3 times
   the holder's or more in the last third would be the first sign of the planner adding reach on two links.
3. *Holder alone, learning:* the level rises across thirds (last over first 1.15 or more), because every recovery
   at the edge is practice the holder has never had; the holder's level on easy starts is not read here, so a
   rise is a signal only.
4. *No arm recovers a release past 45°* more than a handful of times in the life.

**Short tests (4 brains, 300 s, shadow 60 s, `--guard 3`; before the powered run).** The level by third was about
4.3 / 5.7 / 5.7° in all four arms tried (holder frozen, holder learning, by bids frozen at 4.3 / 5.7 / 6.3, planner
always frozen); the share recovered 0.69 / 0.54 / 0.52; the widest release recovered 11° to 14°; none past 45°.

**A yardstick for the holder's edge (an instrument; `relyard`, 8 seeds, 600 s, the same staircase).** The linear
regulator given the true model settles at 5.7° to 8.4° (widest recovered 13° to 19°); the same regulator reading
the encoders at 5.7° to 7.6°. The finished holder's edge is the edge of a linear regulator on this rig.

**Result (2026-12-30; 20 six-hour brains, 1800 s, shadow 300 s, `--guard 3`, about 330 releases a brain).**

| arm | level by third (°) | recovered, by third | past 45° and recovered | widest recovered (°) | planner's share: swing / held |
|---|---|---|---|---|---|
| holder alone, frozen | 4.7 / 5.2 / 5.2 | 0.54 / 0.50 / 0.50 | 0 / 2 / 0 | 16 / 15 / 17 | 0 / 0 |
| by bids, frozen | 4.7 / 5.2 / 5.2 | 0.54 / 0.50 / 0.50 | 1 / 0 / 1 | 14 / 14 / 17 | 0.27–0.81 / 0.01–0.03 |
| holder alone, learning | 4.3 / 4.7 / 4.7 | 0.54 / 0.51 / 0.50 | 0 / 0 / 0 | 16 / 16 / 17 | 0 / 0 |
| by bids, learning | 4.3 / 4.7 / 4.7 | 0.53 / 0.51 / 0.51 | 1 / 1 / 0 | 14 / 16 / 14 | 0.19–0.82 / 0.00–0.02 |

The level moves in steps of 1.1, so 4.7 against 5.2 is one step. The planner's rule on the holder's motion scored
0.49 at 0.5 s and 0.15 at 1 s with the holder alone, and 0.20 and 0.02 once the planner drove part of the swing.

Against the predictions: (1) met at its lower bound (flat from the second third, 5.2°); (2) met: a tie, no added
reach; (3) failed: the learning holder rose by one step, as the frozen one did, and settled one step lower; practice
at the edge does not widen a finished holder; (4) met.

**Why the tie says little about the planner.** The staircase settles where half the releases are lost, about 5°.
A release inside 45° is a held stretch, and there the planner had 1 % to 3 % of the ticks. The planner got the
cart only after a link had passed 45°, that is, after the release was already lost. As built, the curriculum
decides its outcome in a zone the planner does not act in; widening the holder's edge and giving the planner
successes are the same event, and the arbiter never let it happen.

**Is there room? A search with the true model (an instrument, never a brain; `relmpc.cpp`, kept in the run
directory; 4 seeds, 600 s, the same staircase).** Each tenth of a second: if the regulator's own roll-out from the
present state ends well, the regulator acts. Otherwise about 100 candidates are rolled 1.5 s through the true
model, each one to ten blocks of free commands followed by the regulator, and graded by the regulator's own
cost-to-go at the end; the first command of the best is sent. This is the holder-and-planner form, with a true
model and a true worth.

| driver | level, second half (°) | recovered | past 45° and recovered | widest recovered (°) |
|---|---|---|---|---|
| regulator alone | 6.9 – 8.4 | 63–64 of 113 | 0–1 | 13 – 16 |
| search + regulator | 22 – 164, still rising at 600 s | 62–78 of 103 | 30–56 | 40 – 180 |

Two seeds recovered a release from the hang within 8 s. The staircase had not settled (two thirds or more of
releases still recovered), so the levels are lower bounds. An earlier form that searched on every decision,
whether or not the regulator's roll-out ended well, did far worse than the regulator alone (level under 2°): a
search that overrides a holder that would have succeeded costs more than it gains. That is a design fact for the
arbiter: the planner should take the cart when the holder's own prospect is bad, and not otherwise.

**Verdicts.** Release curriculum with a frozen holder, as built: `NULL` on the planner (all arms tie at the
regulator's edge), and the null is a statement about the arbiter's hand-over zone, not about the planner (§3.2,
consumer: the planner did not fire where the outcome was decided). Holder learning at its edge: `NULL` (signal,
n = 20, one world). The two-loop form itself: `WORKING` with a true model and a true worth (an instrument's
result, 4 seeds), which bounds what is missing to the learned model, the learned worth, or the hand-over rule.
*Re-use context:* the curriculum is worth re-running once the planner can take the cart inside 45° when the
holder's outlook is low.

**What to build next.** Swap the yardstick's true parts for the brain's one at a time, on the same staircase:
(a) true model, the holder's learned outlook as the worth; (b) the planner's learned rules as the model, true
worth; (c) both learned, with the yardstick's hand-over rule (planner acts only when the holder's prospect is
bad). The first that falls to the regulator's edge names the part to work on.

### 14.11 Stage F6c: the true-model search with its parts swapped for learned ones, one at a time (design and predictions written 2026-12-30 before any run)

§14.10 ended with an instrument that works (a search through the true model that hands the links to a regulator)
and a brain that does not. This stage puts the instrument into the bench beside the finished holder and replaces
one true part at a time. Everything true here is an instrument and a scaffold, named as such; no arm with a true
part is a result about the brain. The purpose is to name the part that is missing.

**The form (`--search 1`, default off; the bench is unchanged without it).** Every 5 ticks, on the release
staircase of §14.10 with the holder frozen:

- *A candidate* is k blocks of free commands (k from 0 to 10, a block 0.1 s), after which the holder has the
  cart. k = 0 is "the holder now".
- *The model* carries the present state through the free blocks to the hand-over state.
  True (`--s_model 0`): the rig's equations without the room's pushes. Learned (`--s_model 1`): the planner's own
  per-situation rules, as §14.7 built them.
- *The grade* is the worth of the hand-over state. True (`--s_grade 0`): the linear regulator rolled from that
  state through the true equations to 1.5 s from now, and its own cost-to-go there (the regulator stands in for
  the holder, which §14.10 found at the regulator's edge). Learned (`--s_grade 1`): the holder's outlook
  (§14.6) for that state, read from the nearest of the outlook's own situations.
- *The step-in rule* says when the search may take the cart. True (`--s_step 0`): only when the regulator rolled
  from the present state ends badly (cost-to-go over 50, the instrument's own constant; 5 to 500 gave the same
  picture in §14.10). Learned (`--s_step 1`): the arbiter of §14.8 with accrual and the tie rule, the holder
  bidding its outlook now and the planner the outlook of its chosen hand-over state.
- The search: the last best plan shifted, the holder-now plan, then two rounds of 48 candidates (random, and
  varied copies of the best).

**Arms** (20 six-hour brains, 1800 s, the holder alone for the first 300 s, `--guard 3 --release 1 --freeze 1`):
all true; learned grade only; learned model only; learned step-in only; all three learned. The reference is the
holder alone at 5.2° (§14.10).

**Read-outs.** The level in the last third; releases recovered after a link passed 45°; the search's share of the
ticks. *Blind spots:* the level can rise by a hand-over the holder then loses after the 3 s bar, so the share of
the life read upright and slow is read beside it; a search that takes the cart all the time and balances by
itself would score with a true model, so its share of the held ticks is read.

**Predictions.**

1. *All true:* the level in the last third is 15° or more (three times the holder alone). If it stays at 5°, the
   finished holder does not take the hand-overs a regulator takes, and the holder is the part to work on.
2. *Learned grade only:* between the holder alone and the all-true arm, nearer the holder (under 10°): the
   outlook is one record per situation and has only seen losses outside 10°.
3. *Learned model only:* at the holder's edge (under 1.5 times it): the rules had no skill on fast motion in
   §14.9.
4. *Learned step-in only:* half the all-true level or more: with a true grade behind it the planner's bid leads
   exactly when the holder is about to lose.
5. *All learned:* at the holder's edge.

**Built (2026-12-30).** `--search 1` with `--s_model`, `--s_grade`, `--s_step` (0 true, 1 learned), and two
further instruments added while reading the first result: `--s_hold 1` (the true regulator in the holder's place
whenever the search does not drive) and `--s_lead T` (the true regulator has the cart for T seconds after each
release, then the holder). Read-only accessors: `PendulumCartPlannerT::rule_step`, `scale`;
`PendulumCartOutlookT::outlook_at` (the outlook keeps each situation's prototype). With `--search 0` the bench
prints the same bytes as before on two arms (arbiter by bids; release with a frozen holder; 2 brains, 120 s).

**Short matrix (4 six-hour brains, 600 s, the holder alone for the first 60 s, `--guard 3 --release 1 --freeze 1`;
a signal).** The level in the last third, median over brains (range):

| holder | model | grade | step-in | level (°) | past 45° and recovered, by third | search's share of held ticks |
|---|---|---|---|---|---|---|
| regulator | true | true | true | 38 (18–75), rising | 44 / 59 / 53 | 0.03–0.05 |
| regulator | learned | true | true | 8.4 (6.3–8.4) | 0 / 0 / 4 | 0.05–0.06 |
| regulator | true | learned | true | 9.2 (5.7–9.2) | 2 / 4 / 5 | 0.04–0.05 |
| regulator | true | true | learned | 6.3 (4.7–6.3) | 1 / 7 / 5 | 0.18–0.23 |
| regulator | learned | learned | learned | 0.5: no release recovered after the first third | 0 | 0.30–0.50 |
| brain | true | true | true | 6.3 (4.7–6.3) | 2 / 1 / 1 | 0.05–0.06 |
| brain | true | learned | true | 5.7 (4.3–6.3) | 0 | 0.05 |
| brain | true | learned | learned | 0.5: none recovered | 0 | 0.32–0.45 |
| brain | learned | learned | learned | 0.5: none recovered | 0 | 0.32–0.44 |

References on the same staircase: the regulator alone 7 to 8°, the brain alone about 5° (§14.10).

**The hand-over itself (`--s_lead`, no search; 4 brains, 600 s).** The regulator drives for T seconds after each
release, then the brain: level 5.2° at T = 0 and 7.6° at T = 0.2, 0.5, 1 and 2 s. One clean hand-over from the
regulator to the brain works, and it lifts the brain to the regulator's own edge.

**Against the predictions** (short matrix only; the powered arms were not run, because the differences are five-
fold): (1) failed: all true with the brain as holder stays at the brain's edge, though the same search with the
regulator as holder reaches 38°; (2) met in kind (learned grade under 10°), with either holder; (3) met; (4)
failed: the learned step-in rule brings the instrument back to the edge; (5) worse than predicted: the all-learned
arm destroys the hold.

**Reading.**

- *The form works in the bench* when all four parts are true (wiring checked by the regulator-holder arm).
- *Each learned part alone is enough to lose the gain.* None of the three can be named as the single missing one.
- *The brain keeps a hand-over from rest and loses the ones the search prepares.* The search's grade is the
  regulator's prospect, so it hands over anywhere inside the regulator's reach; the brain's reach is narrower at
  rest (5° against 7.6°) and has never been measured with the links and cart moving. The true grade used here is
  therefore not true for the brain: it is the worth of the state to another holder.
- *Learned grade with learned step-in is an absorbing fault.* The search maximises the outlook over states it can
  roll to, the outlook's per-situation rule is read outside the states it was fitted on, the bid is high, the
  arbiter gives the search a third to a half of the held ticks, and no release is recovered again. This is the
  arrangement nearest to what the brain runs (§14.9), there with weaker search.

**Verdicts (signals, n = 4, one world).** The two-loop form with true parts in the bench: `WORKING` (instrument).
Planner's rules as the model of free blocks: `NULL` in this form. Holder's outlook as the grade of a hand-over
state: `NULL` with a true step-in, `REGRESSION` with the arbiter. Arbiter by bids as the step-in rule: `NULL`
with a true grade. The finished brain as the taker of prepared hand-overs: `NULL`. *Re-use context:* each was
tested as a single swap against a regulator's worth; the brain-holder rows need a worth that is the brain's own
before they say anything about the planner.

**What to look at next (not built).** (a) Why the rules fail on the free blocks: their error on the commands the
search sends, by how often the situations passed had been visited. (b) The outlook read outside its support: a
grade that falls back to the record's base rate away from the situations it was fitted on, which is also the
fix for the absorbing fault. (c) The brain's reach with motion: releases with rates and a moving cart, to map
where it holds, so a hand-over can be graded by the brain's own prospect.

### 14.12 Three follow-ups to the swap (design and predictions written 2026-12-30 before any run)

The operator agreed the order (2026-12-30). Each is a flag that is off by default; (2) and (3) are instruments.

**(1) A grade that knows where its record ends (`--s_support 1`; `PendulumCartOutlookT::set_support`).** The
outlook of a state that is not the present one is drawn toward the record's base rate by how far the state lies
from the nearest situation: weight 1 / (1 + d² / q²) on the situation's own number, d the distance to its
prototype and q² the outlook map's own running mean squared quantisation error (no new constant; the form the
planner's `set_near` uses). At a situation the grade is unchanged; far from all of them it is the base rate.
*Predictions (4 brains, 600 s, as §14.11):* (i) brain holder, learned grade, arbiter: releases are recovered again
and the level is back at the holder alone or above (4.7° or more), where §14.11 had none; (ii) regulator holder,
learned grade, true step-in: under 15° (was 9.2°): the false highs go, but the record still holds no route from
outside; (iii) regulator holder, learned grade, arbiter: recovered again, at the regulator's edge.

**(2) The rules on the commands the search sends (`--s_probe 1`).** In the all-true arm with the regulator as
holder (the arm that visits wide states), at every decision that ends with free blocks, the planner's rules and
the true equations are both rolled from the present state through the chosen blocks. Read: the mean error of the
two link angles at the hand-over, beside the error of holding the present state still, by the number of blocks
and by the fewest fits any rule on the way had. *Prediction:* the rules beat the still state only at one or two
blocks and only where every rule on the way had 1,000 fits or more; over six blocks or more the error is above
20° everywhere.

**(3) The holder's reach on prepared hand-overs (`--s_lock 2`).** In the all-true arm, whenever the search stops
driving, it is locked out for 2 s and the holder has the cart alone. Read: the share of hand-overs after which
both links stayed within 45° for the 2 s, by the regulator's cost-to-go at the hand-over (half-decades), for the
regulator as holder and for the brain. *Prediction:* the brain's share falls to a half at a cost-to-go several
times smaller than the regulator's, in the same order of bins (a smaller copy of the same reach, not another
shape).

**Built (2026-12-30):** `--s_support`, `--s_probe`, `--s_lock`; with all three off the bench prints the same bytes
as before on three arms (release with a frozen holder; the all-learned search; the all-true search, 8 candidates).

**Results (4 brains, 600 s, the holder alone for the first 60 s; signals).**

*(1) The grade drawn to the base rate outside its record.*

| holder | grade | step-in | level, last third (°) | §14.11, without the lever |
|---|---|---|---|---|
| brain | learned + support | arbiter | 0.5: none recovered after the first third | none recovered |
| brain | learned + support | true | 5.2 | 5.7 |
| regulator | learned + support | true | 8.4 | 9.2 |
| regulator | learned + support | arbiter | 0.5: none recovered | none recovered |

Prediction (i) failed, (ii) met, (iii) failed. `NULL`: the lever changes nothing, so reading the outlook outside
its support was not the cause of the absorbing fault. The search's share of the held ticks is unchanged (0.33 to
0.45). The cause now suspected: the planner's bid is the largest outlook over about 100 candidate hand-over
states, and the largest of 100 noisy readings near the present state is above the holder's reading of the present
state nearly always; with the tie rule and accrual a lead of any size wins the cart, and the search's commands
are at the drive's limits.

*(2) The rules on the search's free blocks (all-true arm, regulator as holder; 11,752 rolls).* Mean error of the
two link angles at the hand-over / the same for the present state held still, degrees:

| blocks | fewest fits on the way under 100 | 100 to 1,000 | 1,000 or more |
|---|---|---|---|
| 1–2 | 43 / 65 (2,012) | 40 / 52 (58) | none |
| 3–5 | 74 / 103 (3,774) | 69 / 102 (42) | none |
| 6–10 | 86 / 88 (5,836) | 85 / 77 (30) | none |

The prediction's second half is met (above 20° everywhere) and its first half could not be tested: no roll passed
only rules with 1,000 fits, and 99 % passed a rule with under 100. The planner is born with each run while its
holder is six hours old, and it fits one step per block: a 600 s life is 6,000 fits spread over about 150
situations, each with a rule of 10 weights for each of 8 readings. The motion is also violent (the state held
still is 65° off after 0.2 s). The rules in these arms are untrained more than they are wrong; §14.9's 30-minute
lives had three times as many fits, still under 200 a situation.

*(3) Hand-overs kept for the 2 s the holder then has alone, by the regulator's cost-to-go at the hand-over.*

| cost-to-go | 100–320 | 320–1,000 | 1,000–3,200 | above 3,200 |
|---|---|---|---|---|
| regulator as holder | 3 of 3 | 5 of 6 | 1 of 13 | 0 of 281 |
| brain as holder | 1 of 3 | 0 of 7 | 0 of 5 | 0 of 229 |

The direction of the prediction is met (the brain loses hand-overs the regulator keeps, below 1,000) and its size
cannot be read from 10 events. Most counted events are the search pausing in a wild state, not a prepared
hand-over. The lock itself costs the regulator arm reach (24° against 38°).

**Second round (predictions written before the runs).**

- *(1b) `--s_disc 1`:* the bid of a hand-over k blocks away is lowered by the outlook's own averaging rate
  ((1 − 1/within) per tick, the planner's rule of §14.8), and the tie rule is off, so "the holder now" wins where
  the outlook is equally high. *Prediction:* brain holder, learned grade, arbiter: releases are recovered again,
  level 4.7° or more, the search's share of the held ticks under 0.15.
- *(2b) `--dense 1` (`PendulumCartPlannerT::set_dense`):* the rules fit every tick's block-long step, five times
  the fits; the probe arm for 1,800 s. *Prediction:* where the fewest fits on the way are 1,000 or more, the error
  at 1–2 blocks is under half the still state's; at 6–10 blocks it stays above 40°.
- *(3b)* the lock arm with the brain on 20 brains, for events. *Prediction:* under a quarter kept below a
  cost-to-go of 1,000, where the regulator keeps most.

**Second-round results (2026-12-30).**

*(1b) The bid lowered for time, the tie rule off (4 brains, 600 s):* none recovered, with either holder; the
search's share of the held ticks 0.31 to 0.41. Prediction failed; `NULL`.

*The cause, read from a tick-by-tick trace of one brain (`OGMA_SDEBUG=1`).* The planner's candidates include "the
holder now", so its bid is never below the holder's. The arbiter's owner returns to the holder only when the
holder leads by the margin, which can never happen: once the planner owns the cart it owns it for the life. The
search then drives at every decision where any candidate reads above the present state by any amount (0.650
against 0.648 in the trace), and one block of a command near the drive's limit from a calm state loses the hold.
Two wrong explanations preceded this one (the outlook read outside its support; the bid as a maximum with the tie
rule); the trace was the instrument that should have been read first. A second fact from the trace: with a short
record the outlook of an unvisited swinging state is the base rate, about 0.8 after a life of holding, so
"unknown" reads as good.

*(2b) The rules fitted at every tick, probe arm for 1,800 s (4 seeds; 40,259 rolls).* Rules' error / still
state's, degrees:

| blocks | fewest fits under 100 | 100 to 1,000 | 1,000 or more |
|---|---|---|---|
| 1–2 | 37 / 71 (2,709) | 24 / 59 (4,364) | 7 / 20 (12) |
| 3–5 | 65 / 102 (8,106) | 56 / 100 (4,946) | none |
| 6–10 | 82 / 88 (16,259) | 77 / 88 (3,863) | none |

The error falls with fits at one or two blocks (0.53, 0.41 and 0.37 of the still state's) and the prediction is
met as far as 12 rolls can meet it. Past 0.3 s the rules remove under half the still state's error at any count
reached. Thirty minutes at five fits a block still leaves almost every rule under 1,000 fits, because the search
keeps finding new situations. In this arm the regulator-holder search reached a level of 135° (51 to 149): it
raises the links from near hanging as a matter of course.

*(3b) Hand-overs to the brain kept for 2 s, 20 brains:* cost-to-go 100–320: 12 of 32 (0.38); 320–1,000: 1 of 43;
1,000–3,200: 1 of 52; above: 0 of 1,085. The regulator (first round) kept 8 of 9 below 1,000 and 1 of 13 at
1,000–3,200. Prediction met (13 of 75 below 1,000). The brain's reach on a moving hand-over ends about a
half-decade of the regulator's cost-to-go inside the regulator's.

**Third round, (1c) (prediction written before the run): `--s_step 2`.** The search takes the cart at a decision
only when its best candidate's outlook exceeds the holder's outlook for the present state by more than the
outlook's own running forecast error (the root mean square of its scored entries: the grade's own honest error,
no new constant), and there is no ownership. *Prediction:* brain holder, learned grade: releases are recovered
again, the level at the holder alone or above (4.7° or more), the search's share of the held ticks under 0.10.
With the regulator as holder the same.

**Third-round result, (1c) (4 brains, 600 s).**

| holder | grade | step-in | recovered, by third | level, last third (°) | search's share of held ticks |
|---|---|---|---|---|---|
| brain | learned | lead over the outlook's own error | 0.38 / 0.13 / 0.19 | 0.5 | 0.09–0.20 |
| brain | learned, lowered for time | same | 0.44 / 0.15 / 0.22 | 0.5 | 0.08–0.16 |
| regulator | learned | same | 0.41 / 0.13 / 0.18 | 0.5 | 0.09–0.22 |
| regulator | true | same | 0.65 / 0.50 / 0.51 | 6.3 | 0.04–0.08 |

Prediction failed. Without ownership some releases are recovered again (a fifth, where there were none), but the
level stays at the staircase's floor: the search still takes the cart for a tenth to a fifth of the held ticks on
leads larger than the outlook's average error, and those leads are wrong. With the true grade the same rule does
no harm and adds nothing (the outlook's lead rarely passes its own error when the candidates are chosen by the
true cost).

**Verdicts for §14.12 (signals; 4 brains, one world, except (3b) at 20).**

- (1) Outlook drawn to its base rate off its record: `NULL`. Bid lowered for time, tie rule off: `NULL`. Step-in
  on a lead above the outlook's own error, no ownership: `PARTIAL` (the absorbing fault of ownership is removed;
  the hold is still damaged). What stands: the arbiter of §14.8 must not be given a planner whose options include
  the holder's (ownership then never returns); and the outlook, built to forecast what follows a visited
  situation, is not a grade an optimiser can climb: among states near the hold it ranks wrongly by more than its
  own average error. *Re-use context:* the outlook as a grade is worth retrying only over states the search
  cannot choose among so finely (few, coarse candidates), or replaced by a worth that is itself a roll-out.
- (2) The planner's rules: `PARTIAL`. They learn (error at 0.1 to 0.2 s falls from 0.53 to 0.37 of the still
  state's with fits) and are starved: the planner is newborn in every run. Past 0.3 s they are not yet useful at
  any count reached. Whether the form is enough with hours of fits is open.
- (3) The brain's reach: measured. On a moving hand-over it keeps 0.38 in the calmest band and next to nothing
  beyond; the regulator keeps most for another half-decade of its cost-to-go.

**What the three together say.** The true parts that make the search work are all roll-outs: the model rolls the
plan, the grade is the holder rolled from the hand-over state, the step-in rule is the holder rolled from the
present state. The learned parts that replaced them are records (the outlook) and thinly fitted one-step rules.
The brain already owns one learned roll-out that works: the holder's own look-ahead of a third of a second, with
a model six hours old. The proposal that follows (not built): the grade of a hand-over state and the step-in
test become the holder's own look-ahead run from that state (its own predicted error at the end of its
horizon), in place of the outlook; and the planner's rules are saved with the brain and grown over hours, with
the free blocks kept to the 0.1 to 0.2 s where they have skill.

### 14.13 Stage F6d: the hand-over graded by the holder's own look-ahead (design and predictions written 2026-12-30 before any run)

§14.12 ended on a proposal: the parts that work are roll-outs, and the brain owns one. In a held stretch the
holder chooses by imagining its memory's rules driving its own learned model for 50 ticks and summing the error
it expects (§12.7; `imagine`). That sum from the present state is the holder's own prospect. This stage reads the
same sum from a state the links are not in.

**Built (all off by default).**

- `PendulumCart2Brain::prospect_begin()` and `prospect(start)`: the holder's imagined roll, its rules unadjusted,
  from a given state (both angles, both changes a tick, the cart's place and change a tick, the last command),
  the summed error over the holder's own horizon. Read-only: nothing is learned from it.
- `--s_grade 2`: a candidate's grade is the holder's prospect from its hand-over state; "the holder now" is the
  prospect from the present state. Lower is better.
- `--s_step 3`: the search takes the cart at a decision only when its best candidate's prospect is better than
  the present state's by more than the look-ahead's own running miss (`imagined_miss_mean`: the mean size of
  imagined sum less what then happened, which the brain already keeps and saves). No ownership, no new constant.

The model of the free blocks stays true in the first arms (an instrument), so the stage tests the grade and the
step-in rule; the last arm swaps the model as well.

**Arms** (4 six-hour brains, 600 s, the holder alone for the first 60 s, `--guard 3 --release 1 --freeze 1`, the
brain as holder throughout): (a) grade 2 with the true step-in rule; (b) grade 2 with step 3; (c) the true grade
with step 3; (d) grade 2, step 3 and the planner's rules as the model, fitted at every tick (all learned).

**Read-outs** as §14.11, with the search's share of the held ticks read first (the trap of §14.12).

**Predictions.**

1. *(b)* does not damage the hold (releases recovered at a half, the search's share of the held ticks under
   0.10) and its level is above the holder alone: 7° or more in the last third (the holder alone 5.2°), short of
   15°. The holder's rules and model were learned inside the hold, so its prospect is trusted near it and not
   far out.
2. *(a)* at or under (b): the true step-in rule asks about the regulator's prospect, not the brain's.
3. *(c)* at the holder alone, as every true-grade arm with the brain as holder has been.
4. *(d)* at the holder alone, without damage: the free blocks are rolled by rules with almost no practice.

**Built (2026-12-30).** `prospect_begin`, `prospect` (the imagined roll takes an optional start state),
`--s_grade 2`, `--s_step 3`. With them off the bench prints the same bytes as before on three arms (release with a
frozen holder; the learned search with step 2; the arbiter by bids).

**A one-brain trace before the arms (`OGMA_SDEBUG=1`).** In a calm hold the prospect of the present state is 0.1
to 1 and the look-ahead's running miss is 32, so the search stays out. The prospect stays there until the links
are going and then rises a thousand-fold inside one decision (3,230 with the upper link at 8.8°; the hold was
lost three decisions later). In the swing every candidate's prospect is 140 to 300 against 10³ to 10⁶ for the
present state, so the search drives nearly all of it.

**Result (4 brains, 600 s, the brain as holder).**

| arm | model | grade | step-in | recovered, by third | level, last third (°) | past 45° and recovered | search's share: held / swing |
|---|---|---|---|---|---|---|---|
| (a) | true | look-ahead | true | 0.63 / 0.48 / 0.52 | 6.3 (3.5–6.9) | 0 | 0.05–0.06 / 0.83–0.88 |
| (b) | true | look-ahead | look-ahead's miss | 0.63 / 0.47 / 0.52 | 6.3 (4.3–6.3) | 0 | 0.06–0.08 / 0.81–0.88 |
| (c) | true | true | look-ahead's miss | 0.62 / 0.50 / 0.52 | 5.2 (4.7–6.9) | 3 | 0.06–0.07 / 0.84–0.88 |
| (d) | rules, every tick | look-ahead | look-ahead's miss | 0.59 / 0.44 / 0.51 | 4.7 (1.0–4.7) | 0 | 0.07–0.10 / 0.88–0.93 |

The holder alone on these brains: 5.2 to 5.7°.

**Against the predictions.** (1) half met: the hold is not damaged (a half recovered, the search in 6 to 8 % of
the held ticks), and the level is the holder's own, not 7° or more. (2) met (equal). (3) met. (4) met, with a
slightly lower level in two brains.

**Verdicts (signals, n = 4).** Step-in on a lead above the look-ahead's own miss: `WORKING` as a rule that does
not harm the hold, where every rule on the outlook did (§14.12). The holder's look-ahead as the grade of a
hand-over state: `NULL` for reach: with a true model under it, the search drives 85 % of every swing toward the
states the look-ahead rates best and none is kept. *Re-use context:* the look-ahead was learned inside the hold;
its prospect for a state outside it is the rules and the model read where neither was fitted. It can be retried
as a grade once the holder has lived hand-overs from motion.

**Where §14.10 to §14.13 leave the two-loop form.** With true parts and a holder of the regulator's reach it
raises the links from near hanging. The brain's holder keeps a hand-over only from near rest (12 of 32 in the
calmest band, next to none beyond; §14.12), sees a loss a tenth of a second before it (the trace above), and
takes the cart cleanly from a controller that has calmed the links first (§14.11, `--s_lead`). No grade tried,
true or learned, makes a one-second search deliver states that calm. The part to work on is the holder's reach
on moving hand-overs; the planner's parts cannot be judged until it has one.

**Proposed next (not built).** A life of hand-overs for a learning holder, with the regulator as a named
scaffold that is withdrawn: after each release the regulator has the cart for a lead time and then the brain;
the lead time shortens after each hand-over the brain keeps and lengthens after each it loses, so it settles
where half are kept, as the release level does. The brain learns from its own error as it always has; the
regulator's commands are never shown to it. Read: the lead time and the share of moving hand-overs kept
(`--s_lock`) over hours, against a frozen holder. §14.10's learning holder did not widen in 30 minutes at rest,
so the run is hours and the prediction is uncertain.

### 14.14 Stage F6e: a life of moving releases for a learning holder (operator's direction, 2026-12-31; design and predictions written before any long run)

**The question.** Every placing in the holders' six hours was each link within ±2° of upright, still, the cart
at rest at its centre (§12). A planner delivers links that turn and a cart that is off its centre and moving.
§14.13's proposal put the regulator in front of the holder as a scaffold. The operator's form is simpler and
uses no second controller: the hand, which is already the scaffold of every life here, lets go of moving links,
at a width that follows what the brain recovers. Wider starts were tried once (§13.3: 30-minute lives, an
earlier brain that held 2 to 3 s, at rest only; `NULL` at that power, re-use context a longer life and starts
with a turning rate). This is that retry.

**Built (one lever, default off; with it off the bench output is byte-identical to the build before, checked on
two arms).** `--r_move m` on the release staircase of §14.10. At level L each link is let go at an angle drawn
with spread L, as before, and also:

| what the hand sets | spread at level L | at L = 5° |
|---|---|---|
| each link's turning rate | m · L · √(g / (l1 + l2)), the rate a link at that tilt reaches falling for one natural period | 0.35 rad/s |
| the cart's offset | m · (L / 45°) · half the travel, kept within 0.6 of the travel | 2.2 cm |
| the cart's speed | m · (L / 45°) · half the top speed, kept within 0.6 of it | 8 cm/s |

The brain watches the release for `--r_watch` ticks (3, 60 ms) with the cart's command at zero before it has the
cart: its rates are read from encoder differences and a hand-over in the two-loop form is always watched. The
level moves as before (times 1.1 on a recovery, divided by it on a miss), so it settles where half are
recovered. `--save DIR` writes the brains at the end of the life. The scales in the table are the hand's, a
scaffold's settings; nothing in the brain reads them.

**Smoke (2 brains, 90 s, learning):** level 2.2 to 2.7° on moving releases, against about 5° at rest.

**Arms.**

| arm | holder | releases | brains | life |
|---|---|---|---|---|
| A | learns | moving | 16 | 3 h |
| B | read back from its file at every release | moving | 16 | 30 min |
| A0 (added 2026-12-31 once the second machine was free) | learns | at rest (§14.10's releases) | 16 | 3 h |
| then, on arm A's saved brains, read back at every release: C moving releases, D releases at rest, E the true-model search with the lock of §14.12 | | | | |

**Predictions.**
1. B: the frozen holder's level on moving releases is flat by third and about half its level at rest (2.5 to 3°).
2. A: the level rises by third and ends at 1.5 times B's or more in a majority of brains. This is the one the
   stage is run for and I hold it at about even odds: §14.10's learning arm did not widen in 30 minutes at rest.
3. C against B: the same reading with learning stopped, so the gain is in what was saved, not in the last
   minutes' adaptation.
4. D: the level at rest is not below 4.7° (the hold is not damaged) and not far above 5.7° (reach from rest sits
   at a linear controller's edge and practice on moving states should not move it).
5. E: hand-overs kept in the calmest band (regulator's cost-to-go 100 to 320) rise above the 12 of 32 of §14.12.

6. A0 is the control for hours alone: its saved brains, on tests C and E, read as B does. If they improve as A's do, the gain is three more hours of releases of any kind, not the motion in them.

*Machines.* A runs on the dev machine, B and A0 on the second; the bench's output on the two is byte-identical on a two-brain release run.

**What would count as no.** A's level by third within 10 % of B's: `NULL` at three hours. The re-use context
would then be the choose-by-look-ahead step itself (the trace of §14.13: the look-ahead sees a loss a tenth of a
second ahead), which no amount of placing changes.

**Results (2026-12-31; 16 brains unless said; level = the width at which half the releases are recovered, median
over brains, by third of the life).**

| arm | holder | releases | level |
|---|---|---|---|
| A | learns, 3 h (about 31,000 releases) | moving | 2.4 / 2.4 / 2.4° |
| B | frozen, 30 min | moving | 2.7 / 2.9 / 2.7° |
| A0 | learns, 3 h | at rest | 4.7 / 4.7 / 4.7° |
| C | A's saved brains, frozen | moving | 2.4° |
| C0 | A0's saved brains, frozen | moving | 2.4° |
| D | A's saved brains, frozen | at rest | 4.3 / 4.7 / 4.7° |
| E | search hand-overs kept, band 100 to 320 | | original 5 of 15; after A 2 of 22; after A0 3 of 14 |

**Against the predictions.** (1) met. (2) failed: no brain of 16 rises, and A ends level with B. (3) moot: nothing
was gained to save. (4) met: the hold is undamaged. (5) failed. (6) A0's brains read as A's do.

**Verdict.** Practice on wider and moving releases, for a mature holder: `NULL` at three hours and 16 brains, with
a control for hours alone. It is a loud null (flat in every brain, every third). *Re-use context:* a newborn
raised on releases at its own level from the start (these brains were six hours old, and §13.10 found a mature
brain slow to change); a lever on plasticity at a plateau (the operator's suggestion, parked).

**Checks run before recording it (§3.2), and what they turned up.** Instruments added to the bench, all default
off: `--r_watch`, `--r_probe`, `--encoder`, `--r_fair`, `--s_tight`.

*The room is there.* The regulator with the true equations on the same moving releases (`--s_lead 100`): 6.3°.

*The idle ticks are the cost of a moving release, for any controller.* Moving releases, frozen original brains:

| ticks with the cart idle before the driver has it | brain | regulator | ratio |
|---|---|---|---|
| 0 | 4.3° | 6.3° | 0.68 |
| 1 | 3.5° | 4.7 to 5.2° | 0.7 |
| 3 (the arms above) | 2.7° | 3.2 to 3.5° | 0.8 |
| 6 / 10 | 1.7° / 0.7° | | |
| at rest (§14.10) | 4.7 to 5.2° | 5.7 to 8.4° | 0.7 |

Each 20 ms without a command costs about 14 % of the reach (about 7 per second, the links' own rate of falling
away). The first regulator arm had no idle ticks and the brain's had three: the "motion halves the reach" reading
of the first hours was that difference. With the regulator for the first 0.1 / 0.2 / 0.5 s and then the brain
(no idle ticks): 5.2 / 5.7 / 5.7°.

*Not the encoder.* A hypothesis written before its run: the first rates are read from one-tick encoder
differences (0.13 rad/s a count), as coarse as the motion released. Encoders 16 times finer: moving 2.9 to 3.2°
(3 idle ticks), 3.9° (1), at rest 5.2°. A small gain; refuted as the cause.

*Not small commands.* At one fixed width the brain's largest command of the first half second is the motor's
limit and its mean 0.52 to 0.57 of it in recoveries, against the regulator's 0.32; recovered 32 % against 73 %
(moving, 4°, the brain with 3 idle ticks) and 42 % against 59 % (at rest, 6°).

*The ratio holds as motion dominates.* Motion ×3 for the same tilt: 2.2 to 2.4° against 3.5 to 3.9°; ×10: 0.7 to
0.9° against 1.2 to 1.4°; ×30: both at the staircase's floor.

**What this corrects.** §14.12 and §14.13 read the brain's holder as weak on moving hand-overs (12 of 32 kept in
the calmest band where the regulator keeps most). On releases, moving or still, at equal idle time, its reach is
about two thirds of the regulator's in every direction tried. The hand-over test was not a fair reading of the
holder: the search grades a candidate by rolling the regulator from the hand-over state, so it delivers states the
regulator keeps, and the regulator kept them. *Process note:* an instrument that selects its test cases by one
contestant's own forecast grades that contestant.

**A holder-matched true grade, first try (`--s_tight f`; 8 brains, 600 s, brain holder, all else true).** The
grade and the step-in test roll the regulator from the state with every deviation from upright multiplied by f.
Level in the last third: f = 1: 5.2°; 1.25: 4.7°; 1.5: 3.5°; 2: 1.4°; 3: 0.5°; the search's share of the held
ticks 3 % rising to 8 %. `REGRESSION` (signal). The tighter test takes the cart from a holder that would have
kept it, and the one-second search then has no candidate that returns a state calm enough. A scaled regulator is
a crude stand-in for this brain; the cell is still open in its proper form.

**Where this leaves the form.** The regulator as holder under the true search raises releases to a level of 38°
(§14.11); the brain as holder, 5 to 6°, although its reach on releases is two thirds of the regulator's. That
gap is not explained by reach. Two readings remain, not yet separated: the regulator after a hand-over is doing
the grade's own plan (it is the controller the grade rolled), which no other holder can be; or the search needs
more than a second of free commands to deliver into a smaller region.

**Proposed next (not built).** The missing cell done properly, as an instrument: grade each candidate by rolling
a copy of *this brain* through the true model from the hand-over state. About 80 times the cost of a run (8
candidates, 1 s), affordable for 4 to 8 brains over the two machines. If the brain holder then rises well past
6°, the form works with the holder we have and the outlook's job is defined (learn that grade). If not, the
search's one-second reach is the limit and the next work is a longer plan.

**A harness fact found while planning that instrument, and its lever (`--s_wake`; 2026-12-31).** Once a link has
passed 45° the session is "in a swing": the brain's choosing by its memory and look-ahead is paused
(`set_recall_pause(swing_)`, the protection of stage F5) until both links have read within 10° and slow for half
a second. So in every search arm of §14.11 to §14.13 a hand-over after a wide tilt went to the brain without the
skill that makes it a holder. `--s_wake 1`: when the search leaves the cart in a swing and the brain reads both
links inside the fall angle, the held stretch starts there (`PendulumCart2Session::engage`). Default off;
with it off the search arm's output is byte-identical to the build before.

| brain holder, all else true; 16 brains, 600 s | level, last third | recovered after a link had passed 45°, by third |
|---|---|---|
| as before | 5.2° (3.5 to 6.9) | 0 / 2 / 3 |
| `--s_wake 1` (engaged 288 times) | 5.7° (3.9 to 6.9) | 0 / 7 / 17 |

`PARTIAL` (signal): five times as many recoveries from beyond 45°, from a small base, and half a degree of level.
It is a fault worth having out of the way and it is not the explanation of the 38° against 6° gap. (A third arm
with the lock of §14.12 engaged once: the lever is written to stand aside while the lock holds the search out;
nothing is read from it.) The proposed instrument above stands, and should carry `--s_wake 1`.
