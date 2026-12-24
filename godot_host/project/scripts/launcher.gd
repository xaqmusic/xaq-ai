extends Control
## Phase 6.5.3.A — experiment launcher dialog.
##
## Discovers brain configs by scanning addons/ami_ogma/configs/*.json,
## reads the metadata block to populate per-environment dropdowns, and
## writes the user's selection to ExperimentConfig (autoload) before
## change_scene_to_file() into the chosen world scene.
##
## All selections persist across sessions via
## ExperimentConfig.save_state() / load_state().

const _CONFIG_DIR := "res://addons/ami_ogma/configs/"

# Curated picrawler launcher list (2026-06-12, Motor-EPM phase).  The configs dir
# accumulates dozens of historical arms; the launcher shows only this allowlist
# for env_target="picrawler" so the dropdown reflects the CURRENT phase plus a
# couple of reference baselines.  Other env_targets are unfiltered.  To surface
# a config in the launcher, add its exact .json filename here.  Files are NOT
# moved/deleted — every config stays loadable by path for scripts + A/B runs.
#
# ── NAMING CONVENTION FOR EXPOSED CONFIGS (2026-08-10) ──────────────────────────
# The dropdown displays `metadata.name`, NOT the filename, and NOT the GDScript
# comment beside the entry (that comment is for code readers).  mkarm.py
# autogenerates names like "ARM src1 (base the_picrawler_...)" — cryptic at the
# point of observation — so EVERY config exposed here must have its metadata
# rewritten first:
#
#   name:  ROLE — mechanism · what-you'll-see
#     Roles: "★ BASE" (the canonical), "★ BASE+INSTRUMENTS" (the measurement
#     control), "P<phase>·<arm>" (campaign arms, role-of-the-arm in the name,
#     e.g. "RHYTHM DEMO", "VARIANCE LEVER"), "RETRACTED" (kept as the record of
#     a verdict), "LEGACY" (pre-campaign reference), "ARENA" (open-floor refs).
#
#   description:  leads with "WATCH:" — what the operator's EYE should look for
#     in this config, with the key numbers inline (n, net_z±std, the one metric
#     that defines the arm).  State the verdict plainly (WORKING / REGRESSION /
#     NULL / RETRACTED) and, for refuted arms, why the entry is kept.  Name the
#     A/B control the arm should be compared against — and remember instrument
#     settings are part of a run's context: arms carrying gait_align_diag=1
#     compare against BASE+INSTRUMENTS, not bare BASE.
#
# Operator-driven UI diagnosis is first-class (CLAUDE.md §4); the dropdown is an
# instrument panel, and an entry whose name needs the filename decoded is a
# broken instrument.
# ⚠ PRUNED AGAIN 2026-10-23 (operator): baselines and current work only; the Tegotae experiment arms, the handover
# variants and the earlier LPG terrain arms left the list (all still load by path).
# ⚠ PRUNED 2026-10-10 (operator): only what runs on the robot.  The thirteen research entries that
# were here (V3 base, native benchmarks, P-c/P-d/P-e and its variants, the PART IV demo, ...) are
# still in configs/ and still load by path for scripts and A/B runs; this list is only what the
# dropdown and picrawler-dash's "run config" offer.  Their annotated entries are in git history
# (launcher.gd before this commit).
const _PICRAWLER_CONFIG_ALLOWLIST: Array = [
	# Pruned 2026-11-18 (operator): promoted configs and benchmarks only.  Left the list: the superseded robot bases (the first
	# LPG config, robot_p1, the sim_s60_p30 twin), the terrain and staircase instruments, the two early sequencer entries, the
	# landing-offset lever and its three arms, the pre-crouch control and the two after-touch instrument entries.  Every one still
	# loads by path (scripts, batteries, OGMA_PICRAWLER_CONFIG) and its annotated entry is in git history (launcher.gd before this
	# commit).  Add a config here only while the operator is watching it.
	# ---- BENCHMARKS ----
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__ref_servo6.json",  # REFERENCE: the original walker at 6.0 rad/s, the best config before the robot-faithful limits (8.61 m arena)
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030.json",  # BASELINE: the original gait on the robot stack (promoted on the robot before the load-phase gait)
	# ---- PROMOTED: THE WALKER (the load-phase gait; the robot's base and its sim twin) ----
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0.json",  # robot_p1 + kinematics-aware press, zero-mean corner integrator, support gate + kinematic route, HK learning off, CONTACT-ONLY load shares, the proximity memory's pinged-range floor, the gate's allowance fixed at 30 mm — 376 s with placed obstacles at a diagonal lock of 0.86 (ledger 2026-10-26..31)
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0_sim60.json",  # the robot base _cs_pf_sl0 with ideal servos (6.0 rad/s, period 30): the sim twin for gating levers on the new base
	# ---- THE PORT TO THE ROBOT (2026-11-21): the deployed walker unchanged, the stepper and the selection riding in shadow ----
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0__2w.json",  # ROBOT, TWO WALKERS: `_cs_pf_sl0` exactly as deployed (identical body log field for field with the stepper never engaged, 4000 ticks, corridor and 38 mm stairs) + PoseSequencer at tempo 1, SupportModel, TerrainMemory from footfalls only (no forward 8x8 field), the stance vocabulary, the three walker reports, WalkerOutage and WalkerSelect, all in shadow: engage 0, engage_follow 0.  On the robot dash: t hands the legs to the other walker, a gives the choice to the selection, u / i move the stepper tempo.  Needs ogma_host --leg-model (from body_env).  In the simulator the stepper needs OGMA_PICRAWLER_CMD_FK_SOURCE=1 in the environment (the sim's toe_y is the rest pose without it).
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0__2w__fc20.json",  # ROBOT, TWO WALKERS, CONTACT AT 20 COUNTS (2026-11-22): `__2w` with one change, body_env OGMA_PICRAWLER_FSR_CONTACT_COUNTS 20 (ogma_host --fsr-contact 20): a foot reading 20 counts or more is published as touching, 200 before.  Every reader of foot_contact moves with it (the walker's contact shares, the stepper, both touch memories).  The simulator ignores the key.  `__2w` stays as the control.
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0__2w__fc20__lts.json",  # ROBOT, TWO WALKERS, CONTACT AT 20 COUNTS, THE LIFT TOUCH IN SHADOW (2026-11-22): `__2w__fc20` plus PoseSequencer lift_touch_m 0.003, lift_touch_act 0.  It moves nothing: it counts the lowerings the body's rise above the toe would have ended, and how many of those the pad then confirmed (brain_diag pose_sequencer lift_touch).
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0__2w__fc20__lts__th.json",  # ROBOT, TWO WALKERS, THE TOUCH HOLDS (2026-11-22): `__2w__fc20__lts` plus PoseSequencer touch_hold 1 (one lever).  A toe that landed is held as bearing until it next lifts, and at engage the stand is taken as four toes down: a pad that goes silent under a planted toe is no longer pressed down or re-stepped.  FLAT FLOOR AND CARPET: on tall risers and terrain a toe that really loses the ground is not regained (simulator, ledger 2026-11-22).
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0__2w__fc20__lts__ss.json",  # ROBOT, TWO WALKERS, THE STALL AND SAG SHADOWS, ANY GROUND (2026-11-23): `__2w__fc20__lts` plus two instruments in the stepper that count and move nothing (PoseSequencer current_topic sense.servo_current, stall_ratio 5, sag_m 0.015).  STALL: the servo current at 5 times its own running median while the stepper moves the legs, held 10 ticks, is one stall, booked to the leg and phase it began in (brain_diag pose_sequencer stall, stall_by, stall_shift).  SAG: the fall of each planted corner while another leg lifts and swings, classed by that toe's own pad (sag_*).  No hold: the config for blocks and stairs.
	"the_picrawler_motor_epm_embed_corridor_v3base__ga__bodypose__m1auth__planpull__native_measured__tofboom__fsrleg__honest__nohomeo__room_senses__s3a_stuckinst__hip2p030__lpgn_r05_e0d0_ref300__robot_p1_presskin_lz_sgk_hk0_cs_pf_sl0__2w__fc20__lts__ths.json",  # ROBOT, TWO WALKERS, THE TOUCH HOLDS WITH THE STALL AND SAG SHADOWS (2026-11-23): `__2w__fc20__lts__th` plus the same two instruments (`__ths`: `__th__ss` would pass the 255-byte limit of a file name).  The hold is proven on the flat floor only; on blocks this config is the test of it, and the sag counts are what would show a held toe off the ground (silent-class falls above the reading class's).
	"picrawler_robot_circuit_lc1.json",  # LEARNING CIRCUIT 1 (2026-11-29): the robot stack __lts__ths with a growing, kept vocabulary and every stepper learner on (metadata.base_config)
	"picrawler_robot_circuit_lc2.json",  # LEARNING CIRCUIT 2 (2026-11-30): lc1 + the step sensitivity + stage 1, hypotheses from the stepper planner's own refusals
	"picrawler_robot_circuit_lc3.json",  # LEARNING CIRCUIT 3 (2026-11-30): lc2 + the stopped swing raises the next (face_raise_m 0.01, FaceRaise.hpp)
	"picrawler_robot_circuit_lc4.json",  # LEARNING CIRCUIT 4 (2026-12-01): lc3 + the climbed raise held until a rear leg climbs (face_hold 12)
	# ---- PROMOTED: THE STACK OF RECORD (two walkers, selected automatically) ----
	"sim60_stairs_seq2_belief__p3settle__p3vis__p3frz__kgpm__crh__hold__aft__sel__bo__auth__ta30__t2.json",  # STACK OF RECORD (promoted by the operator 2026-11-21): the stepper's stack of 2026-11-19 (...__crh__hold) + the walker selection WITH THE LEGS (the walker by default; the stepper once the walker browns out twice inside a minute, WalkerOutage's veto; the walker tried again after travel; the stepper's first trial waits for 30 s of the walker's record) + the stepper at tempo 2 (PoseSequencer tempo).  Launches with the brownout model at 2 (body_env).  Panel: HANDOVER "automatic selection", SUPPLY "brownout model" and "brownouts/min to switch", STEPPER "stepper tempo".  Controls, loadable by path: ...__auth__ta30 (tempo 1), ...__crh__hold (no selection; the golden traces hold_2026_11_19).  Ledger 2026-11-20 evening and 2026-11-21
]



# 2026-06-13 — curriculum dropdown allowlist (same rationale as the config one).
# curricula/ accumulates dozens of historical probe/stand/whr arms; the launcher
# shows only the working headline modes + the current experiment.  "(none)" is
# always present and IS a headline mode (reward-free open-loop WALK — the
# motor_epm config walks with no curriculum).  Files are NOT deleted; every
# curriculum stays loadable by path for scripts / A/B runs.  Empty = show all.
const _PICRAWLER_CURRICULUM_ALLOWLIST: Array = [
	"picrawler_motor_epm_nav.json",         # current experiment — reward-free nav (g6dof authoritative)
	"picrawler_motor_epm_nav_fixed.json",   # A2 active-inference signature (fixed target)
	"picrawler_motor_epm_vision_nav.json",  # nav + vision wired to the brain (epm_color)
	"picrawler_motor_epm_vision_steer_nav.json",  # V2: nav steers on vision
]

# 2026-06-15 — cell config allowlist (same rationale as the picrawler one).
# The Cell port phase: only the reward-free chemotaxis headline is exposed.
# (The reward-driven Cell baselines live in configs/archive/ — not scanned by
# the non-recursive dir walk — and the full head-to-head is the deferred
# Phase B; copy a baseline up + allowlist it here when that lands.)  Empty =
# show all cell configs.
# 2026-06-20 — PRUNED to a focused watch-list (dead-end exploration arms removed
# from the launcher; findings preserved in commits + memory).  Three groups:
# reference baselines, the live wide-cell target, and the corridor diagnostics/diary.
const _CELL_CONFIG_ALLOWLIST: Array = [
	# 2026-07-12 -- curated to the 4-loop Markov-blanket STUDY demo set. Removed the legacy
	# arbiter/ortho/klino2/play/quad/placenav exploratory arms (still loadable by path + in git).
	# Descriptions + powered results: docs/reports/cell_markov_blanket_loops_report.md
	# --- the two headline demos ---
	"the_cell_arbiter_fused_lbend.json",          # FUSED 4-LOOP -- the full assembly; all four loops win a share. Slide play_weight/vision_weight 0<->1 live.
	"the_cell_vision_demo.json",                  # VISION loop #4 -- forage by SIGHT in a scent-poor pillar room. (+170% was an n=5 signal; powered = +0.35 ns.) Slide vision_weight 0<->1.
	# --- the study env + the loop ablations ---
	"the_cell_arbiter_room_pillars_vision.json",  # THE LEAVE-ONE-OUT ABLATION ENV (powered n=20). Only PLAY is significant -- and NEGATIVE (remove it -> +68% eats).
	# --- round 2/3 (2026-09-06): the far-food arena that DEMANDS memory (food alternates 16 m apart, scent falloff 2.0, pillars) ---
	"the_cell_route_far_pillars__noplay.json",    # THE RECIPE'S CELL INSTANCE -- two loops (klino + planner), play ablated. WATCH: after each eat the bug returns to the OTHER site (14/20 runs); ties the reactive specialist (2.45 vs 2.80 eats), beats the random walk. Operator's eye = the promotion gate.
	"the_cell_route_far_pillars.json",            # THE SAME BRAIN WITH PLAY (the four-loop study brain). WATCH: play holds ~90% of decisions while hungry; forages at the random-walk floor (1.50). Slide play_weight 1->0 live to see the planner take the motor.
	"the_cell_chemotaxis_baseline__farfood.json", # the reactive specialist in the same arena (2.80 eats; its return leg is nearly chance at falloff 2.0).
	"the_cell_play_only_lbend.json",              # PLAY ISOLATED -- 2.5x maze discovery, but discovery is NOT the eats lever (composition eats flat; play a net cost).
	"the_cell_arbiter_open_klino2.json",          # 3-LOOP composition (pre-vision) -- the homeostatic forager play-when-FULL -> klino-when-HUNGRY; the base vision was added onto.
	# --- reference baselines (fixed reflexes, NOT Markov-blanket loops) ---
	"the_cell_maze.json",                         # RING-COMPASS REFLEX BASELINE -- hand-coded directional chemotaxis (~334 hits, easy maze, ring available).
	"the_cell_chemotaxis_baseline.json",          # §6 EXTERNAL BASELINE -- reactive run-and-tumble (SCALAR) in the STUDY room: ~1.9 eats, BEATS the 4-loop composition (~0.9 = random-walk floor). A single reflex, not a loop.
]

# 2026-08-07 — CartPole/MountainCar were the ORIGINAL environments this substrate was
# built and validated against, before the Cell and PiCrawler existed. Their configs
# were archived and their launcher entries dropped somewhere along the way — worse,
# `cart_body.gd`/`mc_body.gd`'s own @export config_path defaults pointed at filenames
# that only existed in configs/archive/ (not scanned by the launcher's non-recursive
# walk), so both scenes' brains silently failed brain.setup() even launched directly,
# not just from this dropdown. Copied a curated set back up (archive/ keeps the
# originals; nothing moved or deleted) and re-verified each one headless before
# restoring it here — see the picrawler/cell allowlists above for the same convention.
const _CARTPOLE_CONFIG_ALLOWLIST: Array = [
	"the_cartpole_minimal.json",   # DEFAULT — CartPole-v1, manifest-derived, 5 modules. cart_body.gd's own @export default; the plainest working example.
	"the_cartpole.json",           # ORIGINAL — the full 11-module design (descend, rollout, seq_consensus, seq_action, repertoire, kinesis). Outperformed by minimal in Phase 6.5.3.5 (-18%); kept for ablation comparison.
	"the_cartpole_ablation.json",  # NO-EPM ABLATION — cell-state EPM removed; the control arm for the EPM-load-bearing claim (Phase 6.5.2 validation).
	"the_cartpole_premotor.json",  # PREMOTOR SWAP — ActionDecoder replaced by Premotor, the same 5-intent softmax + Hebbian credit tested cross-env against MountainCar and the Cell below.
]

const _MOUNTAIN_CAR_CONFIG_ALLOWLIST: Array = [
	"the_mountain_car.json",              # DEFAULT — MountainCar-v0, manifest-derived, sparse goal-reach reward. mc_body.gd's own @export default.
	"the_mountain_car_premotor.json",     # PREMOTOR — Phase 6.5.28 cross-env A/B: does the Cell's Premotor win generalise? Base variant.
	"the_mountain_car_premotor_efe.json", # PREMOTOR + EFE — the fullest variant of the same experiment (graded + eligibility + drive + epistemic).
]

# 2026-08-08 — same story as CartPole/MountainCar above: quadruped_body.gd's own
# @export config_path default pointed at a file that only existed in configs/archive/,
# so the_quadruped.tscn's brain.setup() failed even launched directly. Only ONE
# quadruped config exists at all (v6.0.a.6, 8-channel bilateral-Premotor standing
# balance) — copied it up and re-verified headless before restoring it here.
const _QUADRUPED_CONFIG_ALLOWLIST: Array = [
	"the_quadruped_minimal.json",  # DEFAULT — quadruped_body.gd's own @export default. Brain-only standing balance: 4 bilateral Premotors (one per leg), 8 actuated DOFs, hip+knee both brain-controlled with weak rest-pose PD bias. Reward is per-tick events.body_alive.
]

const _ENV_TO_SCENE := {
	"cell":         "res://scenes/the_cell.tscn",
	"cartpole":     "res://scenes/the_cartpole.tscn",
	"mountain_car": "res://scenes/the_mountain_car.tscn",
	"quadruped":    "res://scenes/the_quadruped.tscn",
	"picrawler":    "res://scenes/the_picrawler.tscn",
	"pendulum_cart": "res://scenes/the_pendulum_cart.tscn",
}

const _ENV_LABEL := {
	"cell":         "Cell — embodied 9-modality navigation",
	"cartpole":     "CartPole-v1 — balance task",
	"mountain_car": "MountainCar-v0 — sparse-reward swing momentum",
	"quadruped":    "Quadruped — 8-DOF balance (v6.0)",
	"picrawler":    "PiCrawler — 12-DOF SunFounder hardware match (v6.0.b)",
	"pendulum_cart": "Pendulum cart — stepper belt, free pole (the stage P4 brain, and the bench references)",
}

# 2026-12-10 — the pendulum cart (docs/plans-and-designs/pendulum_cart_bench_plan.md).  It has no brain config yet:
# what it offers is the bench's instruments, one per mode.  Its options are created in code (.tscn untouched) and
# reach the scene as OGMA_PCART_* environment keys, the same keys a headless run uses.
const _PCART2_SCENE: String = "res://scenes/the_pendulum_cart2.tscn"
const _PCART_MODES: Array = [
	# 2026-12-19 — the two-link rig (plan §12): one entry per stage.  An id that begins "two_" opens the two-link scene
	# with OGMA_PCART2_MODE set to the rest of the id.
	{"id": "two_d8_veteran_heavier", "label": "TWO LINKS, a saved four-hour-old brain on a changed rig (stage D8) — the stage D7 brain of the best seed, loaded from a file, meets a rig whose upper weight is 85% of the two weights (it grew up with 50%). It goes on learning. Measured: (being measured, plan section 12.9)"},
	{"id": "two_d8_veteran", "label": "TWO LINKS, a saved four-hour-old brain back on its own rig (stage D8) — the stage D7 brain of the best seed, loaded from a file, with no random commands first: it starts where its four hours left off. T taps the links. Measured: (being measured, plan section 12.9)"},
	{"id": "two_d7_imagined_every_tick", "label": "TWO LINKS, imagined attempts with the command renewed every tick (stage D7) — stage D6 with one correction: in the imagined attempts the memory renews its command every tick, as it does on the rig, where before it renewed it every second tick. Measured: stretches lengthen faster on every seed, from 1.7 s to 4.8 s over 90 minutes of life (stage D6: 3.1 s) and still accelerating, at about twice the cart effort. Run it at 8x"},
	{"id": "two_d6_imagined_attempts", "label": "TWO LINKS, the memory adjusted by imagined attempts (stage D6) — once a situation has a rule the memory drives there; on every tick the brain imagines the memory driving for one second through its own prediction rule, a hundred times with small adjustments to the present situation's rule, and the rule moves toward the adjustments that held less error. Measured: stretches lengthen steadily on every seed, from 1.5 s to 2.1 s over 30 minutes and 3.1 s over 90 minutes, still rising; with the rules held still, or the sign reversed, they do not"},
	{"id": "two_d5_stretch_credit",    "label": "Two links, the memory adjusted by whole attempts (stage D5) — once a situation has a rule the memory drives there; attempts come in pairs, one with a small adjustment added to every rule and one with it subtracted, and the rules move toward the side followed by less error. Measured: stretches shorten slowly (about 1.1 s to 0.9 s over 30 minutes); the wrong-sign control does nearly the same, so the rules wander more than they learn"},
	{"id": "two_d4_recall_teacher",    "label": "TWO LINKS, the memory filled by the reference regulator (stage D4, instrument) — a situation EPM over the body's state, and per situation a rule for the command, fitted here to the commands of the regulator computed from the true model. Measured: stretches lengthen steadily on every seed, from 1.4 s to about 4.6 s over 30 minutes and still rising. It shows the memory's form can hold the links; nothing here has learned the commands"},
	{"id": "two_d4_recall",            "label": "Two links, the brain with a memory of what it did (stage D4) — the same situation memory fitted to the brain's own commands, each weighted by how much less error than usual followed it; its proposal is one more candidate for the look-ahead. Measured: no improvement over 30 minutes (median about 1.4 s)"},
	{"id": "two_d3_value_handed",      "label": "TWO LINKS, the brain with the value handed over (stage D3, instrument) — the stage D2 brain, its own learned rule and its own search, looking 8 ticks ahead, with one thing given to it from the true model: how much error follows from the state its plan ends in. Measured: it holds both links to the 60 s cap on every seed. This is what a brain that had learned that value would do; nothing here has learned it yet"},
	{"id": "two_d3_value_followed",    "label": "Two links, the brain with a learned value, taught on what followed (stage D3) — a second rule predicts the brain's own later error from a state, learned from what in fact followed each state, and is added where the plan ends. Measured: most lives are worse than stage D2 (median about 0.9 s) and a few hold both links for 30 to 60 s"},
	{"id": "two_d3_value_plans",       "label": "Two links, the brain with a learned value, taught on its own plans (stage D3) — the same second rule taught on the cost of the brain's own best plan from each state. Measured: no better than stage D2 (median 1.34 s)"},
	{"id": "two_d2_brain",             "label": "TWO LINKS, THE BRAIN (stage D2) — a second rod hinged on the end of the first; a hand places both near upright and again after every fall. The brain moves the cart at random for a minute, learning one rule for both links from the falls, then acts on that rule. Measured: it keeps both links up for a median 1.50 s where no command gives 0.52 s, on every seed, and never past 5 s; the chart at the top right shows every stretch. [T] tap, [P] place, [G] run faster"},
	{"id": "two_d2_no_coupling",       "label": "Two links, the brain without the coupling inputs (stage D2, control) — the same brain whose rule is not given the angle between the links. Measured: 0.44 s, shorter than with no command"},
	{"id": "two_d1_babble",            "label": "Two links, random commands (stage D1) — what the brain's rule is taught on: falls from a placed start under random commands. The scene shows the rule's error one tick ahead as it learns. Measured: after a minute it is 0.68 deg off 5 ticks ahead, where the disturbance alone leaves 0.31"},
	{"id": "two_d0_reference_encoder", "label": "Two links, reference on the encoders (stage D0) — a regulator given the true model, reading what the brain may read. Measured: holds 20 lives of 20; the rig can be held at 50 Hz with these sensors"},
	{"id": "two_d0_reference",         "label": "Two links, reference on the true state (stage D0) — the ceiling"},
	{"id": "two_d0_one_link",          "label": "Two links, the one-link regulator (stage D0) — the single rig's regulator on the lower link, blind to the upper. Measured: falls in 0.63 s"},
	{"id": "two_d0_rest",              "label": "Two links, no command (stage D0) — floor. Measured: both links fall in 0.55 s"},
	{"id": "brain_m2",          "label": "THE BRAIN, meta loop (stage M2) — the stage P8 brain, and a second, slower loop above it. Every few seconds the loop reads what the last stretch cost and how much of it the pole was up, models both against one setting of the brain (the scale of its rate term), and moves the setting toward the cheapest one that still holds the pole. Start it from a poor setting below and watch the chart: the green band is where a fixed setting is cheapest. [M] loop off / on, [N] reverse its sign (the control), [ ] knock the setting, [G] run faster. In the inspector: gen_rate (the model) and select_rate (the choice)"},
	{"id": "brain_demo",        "label": "THE BRAIN, demo — learns from random motion, then takes the cart with the pole wherever it is: no hand places or stills it (the start option is not used). Swing-up, re-learning on; [T] tap, [W] pole length, [K] motor skip, [E] encoder silent, [L] re-learning on/off"},
	{"id": "brain",             "label": "THE BRAIN (stage P4) — learns from random motion, then balances on its own rules; choose 'Placed' to have the pole set upright when it starts to act"},
	{"id": "brain_swingup",     "label": "THE BRAIN, swing-up (stage P5) — the same brain looking 0.64 s ahead and asking for stillness only where the pole is up; choose 'Hanging' and it starts from rest after its random motion"},
	{"id": "brain_p8",          "label": "THE BRAIN, stage P8 — no random phase. The stage P6 brain has the cart from the first second after power-on, with the pole hanging: it learns its rules while it acts and takes the scales of its error from its own rule, where stages P4 to P7 took them from a minute of random motion (the start option is not used). The stage P7 instruments watch on the bus"},
	{"id": "brain_p7",          "label": "THE BRAIN, stage P7 — the stage P6 brain with one change: its look-ahead ends where its own rule's forecasts stop being accurate, measured only from stretches in which the rule was not sharply surprised (a knock is such a surprise), and measured afresh from the moment it takes the cart. [F] switches back to the fixed look-ahead of stage P6. Three instruments watch on the bus (meta, epm_meta, reach_by_node in the inspector)"},
	{"id": "brain_p6",          "label": "THE BRAIN, perturbations (stage P6) — the swing-up brain, told when an encoder reading is missing and carrying the angle on its own prediction; in the scene [T] taps the pole, [W] changes its length, [K] makes the motor skip, [E] silences the encoder"},
	{"id": "reference_encoder", "label": "Reference, encoder only — swing-up + regulator fed by the estimator (ceiling with the brain's sensor)"},
	{"id": "reference",         "label": "Reference, true state — swing-up + regulator (ceiling)"},
	{"id": "greedy",            "label": "One-tick greedy on the true model — floor; shows why a horizon is needed"},
	{"id": "random",            "label": "Random commands — floor; the excitation the filter stages will learn from"},
	{"id": "rest",              "label": "Cart at rest — floor; a free pole"},
]
const _PCART_STARTS: Array = [
	{"id": "0", "label": "Hanging, then a 1 s random jostle"},
	{"id": "1", "label": "Placed near upright"},
]
const _PCART_RATES: Array = [50, 100]
# The meta loop's starting setting, as a multiple of the brain's own scale (about 105 on the 0.30 m pole).  Measured,
# plan §11.27 and §11.28: from 4 the effort comes down within ten minutes; from 1 it needs half an hour; from 1/16 the
# pole cannot be held and the loop finds a setting that holds in about 14 lives of 20.
const _PCART_LOOP_STARTS: Array = [
	{"mult": 4.0,    "label": "4 x the brain's own: holds, and wastes effort (the descent shows within ten minutes)"},
	{"mult": 16.0,   "label": "16 x the brain's own: holds, and wastes more"},
	{"mult": 1.0,    "label": "the brain's own (the descent needs about half an hour)"},
	{"mult": 0.25,   "label": "1/4 of the brain's own: near the cheapest"},
	{"mult": 0.0625, "label": "1/16 of the brain's own: cannot hold the pole; the loop has to find a setting that does"},
]
const _PCART_SPEEDS: Array = [1, 2, 4, 8]
# Remembered across a run and back (the launcher is rebuilt on return; the process is the same).
static var _pcart_state: Dictionary = {"mode": 0, "start": 1, "rate": 0, "disturbance": 0.3, "babble": 60.0, "loop_start": 0, "tap": 10.0, "speed": 0}

# config registry: env_target → list of {path, name, description, phase_tag}
# body_env keys THIS launcher set, and the value it set.  Static because the launcher and
# the run share one process (change_scene_to_file) and the launcher is rebuilt on return,
# so an instance var would forget what an earlier selection left in the environment.
static var _body_env_applied: Dictionary = {}
var _configs_by_env: Dictionary = {}
var _selected_env: String       = "cell"
var _verbose_check: CheckBox    = null   # 2026-06-14 — picrawler verbose-diag toggle (created in code)
var _gym_difficulty_spin: SpinBox = null       # corridor obstacle-height difficulty (created in code)
var _gym_difficulty_row:  HBoxContainer = null

# 2026-07-12 -- 4-LOOP LEAVE-ONE-OUT ablation (replaces the legacy Phase-6.5.22
# brain_weight/scent_gate presets, which were for the OLD reflex cell). Each preset
# patches the loaded config's EFEArbiter params at launch (body_controller.
# _apply_arbiter_overrides, mirroring the headless harness) so the user can deaden one
# Markov-blanket loop live and watch the arbiter re-balance. Contributions cited are the
# powered n=20 leave-one-out; see docs/reports/cell_markov_blanket_loops_report.md.
const _ABLATION_PRESETS: Array = [
	{
		"name": "None -- fused (all 4 loops)",
		"description": "The full 4-loop assembly: klino + planner + play + vision all feed the EFE arbiter. The composition as measured.",
		"overrides": {},
	},
	{
		"name": "minus PLAY (no explore)",
		"description": "Deaden play (arbiter.play_weight=0). The leave-one-out that RAISED eats +68% (powered n=20, the only significant loop): in a scent-poor room play wins ~80% by default and crowds out the planner.",
		"overrides": {"EFEArbiter.play_weight": 0.0},
	},
	{
		"name": "minus VISION (no sight)",
		"description": "Deaden vision (arbiter.vision_weight=0). Powered contribution +0.35 eats, NOT significant (the +170% was an n=5 signal). The loop is genuine -- it passes the (d) sensor-dropout test.",
		"overrides": {"EFEArbiter.vision_weight": 0.0},
	},
	{
		"name": "minus KLINO (no scent-close)",
		"description": "Deaden klino's arbiter input (scent_topic + klino_confidence_topic dead) so it never wins. Powered contribution -0.20 eats, ns in this scent-poor env.",
		"overrides": {"EFEArbiter.scent_topic": "dead", "EFEArbiter.klino_confidence_topic": "dead"},
	},
	{
		"name": "minus PLANNER (no routing)",
		"description": "Deaden planner's arbiter input (plan_value_topic dead) so it never wins. Powered contribution +0.15 eats, ns here.",
		"overrides": {"EFEArbiter.plan_value_topic": "dead"},
	},
]

# UI nodes (assigned in _ready)
@onready var _env_dropdown:        OptionButton = $Margin/V/EnvRow/EnvDropdown
@onready var _config_dropdown:     OptionButton = $Margin/V/ConfigRow/ConfigDropdown
@onready var _config_description:  Label        = $Margin/V/ConfigDescription/Label
@onready var _seed_spin:           SpinBox      = $Margin/V/SeedRow/SeedSpin
@onready var _seed_random:         CheckBox     = $Margin/V/SeedRow/SeedRandom
@onready var _episodes_spin:       SpinBox      = $Margin/V/EpisodesRow/EpisodesSpin
@onready var _max_steps_spin:      SpinBox      = $Margin/V/MaxStepsRow/MaxStepsSpin
@onready var _reset_mode_dropdown: OptionButton = $Margin/V/ResetModeRow/ResetModeDropdown
@onready var _chassis_shape_dropdown: OptionButton = $Margin/V/ChassisShapeRow/ChassisShapeDropdown
@onready var _joint_backend_dropdown: OptionButton = $Margin/V/JointBackendRow/JointBackendDropdown
@onready var _morphology_dropdown:  OptionButton = $Margin/V/MorphologyRow/MorphologyDropdown
@onready var _leg_strength_spin:    SpinBox      = $Margin/V/LegStrengthRow/LegStrengthSpin
@onready var _cell_extras:         VBoxContainer = $Margin/V/CellExtras
@onready var _body_model_dropdown: OptionButton = $Margin/V/CellExtras/BodyModelRow/BodyModelDropdown
@onready var _refractory_spin:     SpinBox      = $Margin/V/CellExtras/RefractoryRow/RefractorySpin
@onready var _obstacle_spin:       SpinBox      = $Margin/V/CellExtras/ObstacleRow/ObstacleSpin
@onready var _terrain_spin:        SpinBox      = $Margin/V/CellExtras/TerrainRow/TerrainSpin
@onready var _nutrients_spin:      SpinBox      = $Margin/V/CellExtras/NutrientsRow/NutrientsSpin
@onready var _energy_drain_spin:   SpinBox      = $Margin/V/CellExtras/EnergyDrainRow/EnergyDrainSpin
@onready var _scent_sigma_spin:    SpinBox      = $Margin/V/CellExtras/ScentSigmaRow/ScentSigmaSpin
@onready var _ablation_dropdown:   OptionButton = $Margin/V/CellExtras/AblationRow/AblationDropdown
@onready var _ablation_description: Label       = $Margin/V/CellExtras/AblationDescription/Label
@onready var _launch_btn:          Button       = $Margin/V/Buttons/Launch
@onready var _quit_btn:            Button       = $Margin/V/Buttons/Quit
@onready var _browse_btn:          Button       = $Margin/V/Buttons/BrowseResults
@onready var _curriculum_dropdown: OptionButton = $Margin/V/CurriculumRow/CurriculumDropdown
@onready var _curriculum_auto:     CheckBox     = $Margin/V/CurriculumRow/CurriculumAutoAdvance
@onready var _curriculum_row:      HBoxContainer = $Margin/V/CurriculumRow
@onready var _start_curr_btn:      Button       = $Margin/V/Buttons/StartCurriculum

func _ready() -> void:
	print("launcher: _ready start")
	_scan_configs()
	print("launcher: scanned %d env(s) of configs" % _configs_by_env.size())
	for k in _configs_by_env:
		print("  ", k, ": ", _configs_by_env[k].size(), " configs")
	_populate_env_dropdown()
	_populate_body_model_dropdown()
	_populate_ablation_dropdown()
	_populate_reset_mode_dropdown()
	_populate_chassis_shape_dropdown()
	_populate_joint_backend_dropdown()
	_populate_morphology_dropdown()
	# Restore previous selections (or defaults).
	ExperimentConfig.load_state()
	# 2026-06-14 — picrawler verbose-diag toggle (created in code; .tscn untouched).
	# Off by default → long interactive runs don't choke on per-tick console buildup
	# (a 10 h soak dropped to ~5 fps).  Check it only when you want the headless
	# trajectory JSONL in the UI for debugging.
	_verbose_check = CheckBox.new()
	_verbose_check.text = "Verbose diag log  (headless trajectory; leave OFF for long UI runs)"
	_verbose_check.button_pressed = ExperimentConfig.picrawler_verbose_log
	$Margin/V.add_child(_verbose_check)
	# 2026-07-22 — corridor gym obstacle-height difficulty (0=trivial .. 1=hard).
	# Created in code (.tscn untouched).  Only meaningful for the corridor gym;
	# the donut ignores it.  Scales hump / rumble-bump / pyramid heights.
	_gym_difficulty_row = HBoxContainer.new()
	var _gd_label := Label.new()
	_gd_label.text = "Corridor difficulty (0 easy .. 1 hard) "
	_gym_difficulty_spin = SpinBox.new()
	_gym_difficulty_spin.min_value = 0.0
	_gym_difficulty_spin.max_value = 1.0
	_gym_difficulty_spin.step = 0.05
	_gym_difficulty_spin.value = 0.3
	_gym_difficulty_row.add_child(_gd_label)
	_gym_difficulty_row.add_child(_gym_difficulty_spin)
	$Margin/V.add_child(_gym_difficulty_row)
	_build_pendulum_cart_options()
	_apply_persisted_state()
	_env_dropdown.item_selected.connect(_on_env_changed)
	_config_dropdown.item_selected.connect(_on_config_changed)
	_seed_random.toggled.connect(_on_seed_random_toggled)
	_ablation_dropdown.item_selected.connect(_on_ablation_changed)
	_populate_curriculum_dropdown()
	_curriculum_dropdown.item_selected.connect(_on_curriculum_changed)
	_launch_btn.pressed.connect(_on_launch)
	_start_curr_btn.pressed.connect(_on_start_curriculum)
	_quit_btn.pressed.connect(_on_quit)
	_browse_btn.pressed.connect(_on_browse_results)
	# 2026-08-28 — hardware bench dashboard (pi_host/PROTOCOL.md).  Created in code;
	# the .tscn is untouched.  Not an env: it has no configs and starts no brain.
	var bench_btn := Button.new()
	bench_btn.text = "Bench dashboard (hardware)"
	_browse_btn.get_parent().add_child(bench_btn)
	bench_btn.pressed.connect(func(): get_tree().change_scene_to_file("res://scenes/the_bench.tscn"))
	_on_config_changed(_config_dropdown.selected)
	print("launcher: _ready complete")

# ---- Pendulum cart options ---------------------------------------------------

var _pcart_box: VBoxContainer
var _pcart_mode: OptionButton
var _pcart_start: OptionButton
var _pcart_rate: OptionButton
var _pcart_disturbance: SpinBox
var _pcart_babble: SpinBox

var _pcart_mode_note: Label
var _pcart_loop_start: OptionButton
var _pcart_tap: SpinBox
var _pcart_speed: OptionButton
var _pcart_loop_rows: Array = []      # the rows only the meta-loop mode uses

func _on_pcart_mode_changed(index: int) -> void:
	var parts: PackedStringArray = str(_PCART_MODES[index]["label"]).split(" — ", true, 1)
	_pcart_mode_note.text = parts[1] if parts.size() > 1 else ""
	var m2: bool = str(_PCART_MODES[index]["id"]) == "brain_m2"
	for row in _pcart_loop_rows:
		row.visible = m2

func _pcart_row(label_text: String, control: Control) -> void:
	var row := HBoxContainer.new()
	var label := Label.new()
	label.text = label_text
	label.custom_minimum_size = Vector2(230, 0)
	label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	row.add_child(label)
	row.add_child(control)
	_pcart_box.add_child(row)
	if control == _pcart_loop_start or control == _pcart_tap:
		_pcart_loop_rows.append(row)

func _build_pendulum_cart_options() -> void:
	_pcart_box = VBoxContainer.new()
	var note := Label.new()
	note.text = ("The brain learns from the step count and the encoder only. The other modes are the bench's instruments, given the true model.\n"
		+ "In the scene: keys 1-7 switch mode live (6 the brain), H hang, P place, T tap the pole, R restart metrics, ESC back here.\n"
		+ "The seed below sets the jostle, the random commands and the disturbance.")
	note.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	note.add_theme_font_size_override("font_size", 12)
	_pcart_box.add_child(note)
	# The dropdown carries each mode's name (the text before the dash); the rest of the
	# label is shown wrapped underneath, so a long description cannot widen the panel.
	_pcart_mode = OptionButton.new()
	_pcart_mode.fit_to_longest_item = false
	_pcart_mode.clip_text = true
	_pcart_mode.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	for m in _PCART_MODES:
		_pcart_mode.add_item(str(m["label"]).split(" — ", true, 1)[0])
	_pcart_mode.select(int(_pcart_state["mode"]))
	_pcart_row("Mode", _pcart_mode)
	_pcart_mode_note = Label.new()
	_pcart_mode_note.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_pcart_mode_note.add_theme_font_size_override("font_size", 12)
	_pcart_mode_note.add_theme_color_override("font_color", Color(0.7, 0.75, 0.82))
	_pcart_box.add_child(_pcart_mode_note)
	_pcart_mode.item_selected.connect(_on_pcart_mode_changed)
	_pcart_loop_start = OptionButton.new()
	_pcart_loop_start.fit_to_longest_item = false
	_pcart_loop_start.clip_text = true
	_pcart_loop_start.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	for st in _PCART_LOOP_STARTS:
		_pcart_loop_start.add_item(st["label"])
	_pcart_loop_start.select(int(_pcart_state.get("loop_start", 0)))
	_pcart_loop_start.tooltip_text = "Meta loop mode only: the setting the loop starts from. Its search reaches 5 octaves each side of it."
	_pcart_row("Meta loop: starting setting", _pcart_loop_start)
	_pcart_tap = SpinBox.new()
	_pcart_tap.min_value = 0.0
	_pcart_tap.max_value = 120.0
	_pcart_tap.step = 1.0
	_pcart_tap.value = float(_pcart_state.get("tap", 10.0))
	_pcart_tap.tooltip_text = "Meta loop mode only: seconds between taps of the pole (3 rad/s, alternating sides). 0 = none. 10 is the bench's setting; with taps the effort differs more between settings."
	_pcart_row("Meta loop: a tap of the pole every (s, 0 = none)", _pcart_tap)
	_pcart_start = OptionButton.new()
	for s in _PCART_STARTS:
		_pcart_start.add_item(s["label"])
	_pcart_start.select(int(_pcart_state["start"]))
	_pcart_row("Start", _pcart_start)
	_pcart_disturbance = SpinBox.new()
	_pcart_disturbance.min_value = 0.0
	_pcart_disturbance.max_value = 2.0
	_pcart_disturbance.step = 0.05
	_pcart_disturbance.value = float(_pcart_state["disturbance"])
	_pcart_disturbance.tooltip_text = "Random walk of the pole's rate, rad/s per sqrt(s). 0 = a perfectly quiet rig; 0.3 = a bench in a room; 1.0 = rough."
	_pcart_row("Disturbance (0 quiet .. 0.3 room .. 1 rough)", _pcart_disturbance)
	_pcart_babble = SpinBox.new()
	_pcart_babble.min_value = 1.0
	_pcart_babble.max_value = 600.0
	_pcart_babble.step = 1.0
	_pcart_babble.value = float(_pcart_state.get("babble", 60.0))
	_pcart_babble.tooltip_text = "Brain mode only: seconds it moves the cart at random and learns before it acts. 5 s already gives about 90 % upright; 60 s is the bench's setting."
	_pcart_row("Brain: seconds of random motion first", _pcart_babble)
	_pcart_rate = OptionButton.new()
	for r in _PCART_RATES:
		_pcart_rate.add_item("%d Hz" % r)
	_pcart_rate.select(int(_pcart_state["rate"]))
	_pcart_row("Tick rate", _pcart_rate)
	_pcart_speed = OptionButton.new()
	for sp in _PCART_SPEEDS:
		_pcart_speed.add_item("%d x the clock" % sp)
	_pcart_speed.select(int(_pcart_state.get("speed", 0)))
	_pcart_speed.tooltip_text = "How fast the run starts; [G] in the scene changes it. The physics and the brain are the same at any speed."
	_pcart_row("Run speed", _pcart_speed)
	_on_pcart_mode_changed(_pcart_mode.selected)
	$Margin/V.add_child(_pcart_box)
	# Above the launch buttons rather than below them.
	$Margin/V.move_child(_pcart_box, $Margin/V/ConfigRow.get_index() + 1)

func _launch_pendulum_cart() -> void:
	var seed_value: int = (randi() % 1000000) if _seed_random.button_pressed else int(_seed_spin.value)
	_pcart_state = {"mode": _pcart_mode.selected, "start": _pcart_start.selected, "rate": _pcart_rate.selected,
		"disturbance": _pcart_disturbance.value, "babble": _pcart_babble.value,
		"loop_start": _pcart_loop_start.selected, "tap": _pcart_tap.value, "speed": _pcart_speed.selected}
	# The meta loop's two keys are cleared for every other mode, so a later launch does not inherit them.
	var m2: bool = str(_PCART_MODES[_pcart_mode.selected]["id"]) == "brain_m2"
	OS.set_environment("OGMA_PCART_RATE_SCALE", str(_PCART_LOOP_STARTS[_pcart_loop_start.selected]["mult"]) if m2 else "")
	OS.set_environment("OGMA_PCART_TAP_EVERY", str(_pcart_tap.value) if m2 else "")
	OS.set_environment("OGMA_PCART_SPEED", str(_PCART_SPEEDS[_pcart_speed.selected]))
	OS.set_environment("OGMA_PCART_CONTROLLER", str(_PCART_MODES[_pcart_mode.selected]["id"]))
	OS.set_environment("OGMA_PCART_PLACED", str(_PCART_STARTS[_pcart_start.selected]["id"]))
	OS.set_environment("OGMA_PCART_HZ", str(_PCART_RATES[_pcart_rate.selected]))
	OS.set_environment("OGMA_PCART_DISTURBANCE", str(_pcart_disturbance.value))
	OS.set_environment("OGMA_PCART_SEED", str(seed_value))
	OS.set_environment("OGMA_PCART_BABBLE", str(_pcart_babble.value))
	OS.set_environment("OGMA_PCART_MAX_TICKS", "")
	var scene_path: String = _ENV_TO_SCENE["pendulum_cart"]
	ExperimentConfig.scene_path = scene_path      # so the launcher comes back to this environment
	ExperimentConfig.seed_value = seed_value
	ExperimentConfig.save_state()
	var mode_id: String = str(_PCART_MODES[_pcart_mode.selected]["id"])
	if mode_id.begins_with("two_"):
		OS.set_environment("OGMA_PCART2_MODE", mode_id.substr(4))
		get_tree().change_scene_to_file(_PCART2_SCENE)
		return
	get_tree().change_scene_to_file(scene_path)

# ---- Config discovery -------------------------------------------------------

func _scan_configs() -> void:
	_configs_by_env.clear()
	# DirAccess.get_files_at returns just file names (no dirs) — simpler
	# than the begin/get_next/current_is_dir loop and more robust against
	# Godot 4 quirks where current_is_dir() can mis-report after get_next.
	var fnames := DirAccess.get_files_at(_CONFIG_DIR)
	if fnames.is_empty():
		push_warning("launcher: no files under " + _CONFIG_DIR
			+ "  (DirAccess returned empty — check path resolution)")
	for fname in fnames:
		if not fname.ends_with(".json"):
			continue
		var path: String = _CONFIG_DIR + fname
		var entry = _read_metadata(path)   # Variant — null or Dictionary
		if entry == null:
			print("launcher: skipped (no metadata.env_target): ", path)
			continue
		var env: String = entry["env_target"]
		# Phase curation: for picrawler, only show the allowlisted configs.
		if env == "picrawler" and not _PICRAWLER_CONFIG_ALLOWLIST.has(fname):
			continue
		# Same curation for the cell port (empty allowlist = show all).
		if env == "cell" and not _CELL_CONFIG_ALLOWLIST.is_empty() \
				and not _CELL_CONFIG_ALLOWLIST.has(fname):
			continue
		# Same curation for the two original environments (early examples / historical work).
		if env == "cartpole" and not _CARTPOLE_CONFIG_ALLOWLIST.has(fname):
			continue
		if env == "mountain_car" and not _MOUNTAIN_CAR_CONFIG_ALLOWLIST.has(fname):
			continue
		if env == "quadruped" and not _QUADRUPED_CONFIG_ALLOWLIST.has(fname):
			continue
		if not _configs_by_env.has(env):
			_configs_by_env[env] = []
		_configs_by_env[env].append(entry)
		print("launcher: registered ", env, " — ", entry["name"])

func _read_metadata(path: String) -> Variant:
	var f := FileAccess.open(path, FileAccess.READ)
	if f == null:
		return null
	var raw := f.get_as_text()
	var parsed = JSON.parse_string(raw)
	if typeof(parsed) != TYPE_DICTIONARY:
		return null
	var d: Dictionary = parsed
	var meta: Dictionary = d.get("metadata", {})
	if not meta.has("env_target"):
		return null
	return {
		"path":           path,
		"filename":       path.get_file(),
		"name":           meta.get("name", path.get_file()),
		"description":    meta.get("description", ""),
		"env_target":     meta.get("env_target", ""),
		"phase_tag":      meta.get("phase_tag", ""),
		"derived":        meta.get("derived_from_manifest", false),
		"reflex_modular": bool(meta.get("reflex_modular", false)),
		# Phase 6.7 — a config may DECLARE the body model it requires (e.g. the
		# cell chemotaxis port needs differential_paddler); when present it wins
		# over the UI dropdown at launch so "select the config → reproduce" works.
		"body_model":     str(meta.get("body_model", "")),
		# 2026-08-05 — the substrate is a property of the CONFIG, not of its filename.
		# Absent => "hinge", which is what the body's @export default gives headless, so
		# UI and harness always agree.  See the parity note at the selection handler.
		"joint_backend":  str(meta.get("joint_backend", "hinge")),
		# 2026-08-05 — UI/HEADLESS PARITY, generalized.  Some body scaffolds are only
		# reachable through an env var because the harness sets one (e.g. the motor-intent
		# publisher needs OGMA_PICRAWLER_INTENT_FWD, and without it `intent_seen_` is false,
		# `commit_prec` pins at 1.0 and the arm loads INERT while still claiming its name).
		# That is CLAUDE.md §3.2 rule 7 — the silent confound — waiting to happen in the UI.
		# A config may now DECLARE that env in `metadata.body_env`, and the launcher applies
		# it at selection.  Parity takes precedence over convenience: what you select is what
		# the harness ran.  An explicit env var set by the operator still wins (checked below).
		"body_env":       (meta.get("body_env", {}) if typeof(meta.get("body_env", {})) == TYPE_DICTIONARY else {}),
		# Phase 6.8 — homeokinetic cell actuation flags (the alive-cell fast path).
		"motor_baseline_beat": bool(meta.get("motor_baseline_beat", false)),
		"motor_energy":        bool(meta.get("motor_energy", false)),
		# Cell experiment knobs — pre-populate the launcher spinners (sentinels
		# = "config doesn't declare it" → keep the spinner's default).
		"cell_nutrients":     int(meta.get("nutrients",    -1)),
		"cell_energy_drain":  float(meta.get("energy_drain", -1.0)),
		"cell_scent_sigma":   float(meta.get("scent_sigma",  -1.0)),
		"cell_obstacle_density":  float(meta.get("obstacle_density",  -1.0)),
		"cell_terrain_amplitude": float(meta.get("terrain_amplitude", -1.0)),
		# Phase v5.1 — opt-in episode boundary signalling for MC actor-
		# critic configs.  >0 → body publishes events.episode_end every N
		# physics ticks; 0 → no episode events (default).
		"episode_length": int(meta.get("episode_length", 0)),
		# Picrawler standing-task knobs (v6.0.b).  Sentinels mean
		# "not set" → ExperimentConfig.resolve_picrawler_* falls through
		# to OGMA_PICRAWLER_* env var → body @export default.
		"picrawler_mc_episode_period": int(meta.get("mc_episode_period",  -1)),
		"picrawler_stab_gain":         float(meta.get("stability_gain",   -1.0)),
		"picrawler_stab_y_norm":       float(meta.get("stability_y_norm", -1.0)),
		"picrawler_stab_speed":        float(meta.get("stability_speed",  -1.0)),
		"picrawler_antirot_threshold": float(meta.get("antirot_threshold", -1.0)),
		"picrawler_antirot_scale":     float(meta.get("antirot_scale",     -1.0)),
		"picrawler_antirot_gain":      float(meta.get("antirot_gain",      -1.0)),
		"picrawler_publish_tilt":      bool(meta.get("publish_tilt",       false)),
		"picrawler_energy_deadband":   float(meta.get("energy_deadband",   -1.0)),
		"picrawler_energy_scale":      float(meta.get("energy_scale",      -1.0)),
		"picrawler_energy_gain":       float(meta.get("energy_gain",       -1.0)),
		"picrawler_target_height":        float(meta.get("target_height",        -1.0)),
		"picrawler_height_penalty_grace": float(meta.get("height_penalty_grace", -1.0)),
		"picrawler_height_penalty_scale": float(meta.get("height_penalty_scale", -1.0)),
		"picrawler_height_penalty_gain":  float(meta.get("height_penalty_gain",  -1.0)),
		"picrawler_reward_shape":         str(meta.get("reward_shape", "")),
		"picrawler_peak_height":          float(meta.get("peak_height", -1.0)),
		"picrawler_band_width":           float(meta.get("band_width",  -1.0)),
		"picrawler_walk_target_velocity": float(meta.get("walk_target_velocity", -1.0)),
		"picrawler_walk_hit_rate":        float(meta.get("walk_hit_rate",        -1.0)),
		# B3 leg-symmetric weight averaging — empty string means "use body
		# default" (= "off"); set in config metadata or via env var.
		"picrawler_leg_symmetry":         str(meta.get("leg_symmetry",            "")),
		# Gym / world select — "" = donut arena (default), "corridor" = trench
		# curriculum gym.  Lets a config pick its world (metadata.gym_mode).
		"picrawler_gym_mode":             str(meta.get("gym_mode",                "")),
		# Body geometry select — "" = env/default (cad).  Lets a BENCHMARK config
		# carry its body with its gains (metadata.body; stage E3 2026-08-26).
		"picrawler_body":                 str(meta.get("body",                    "")),
		# Corridor obstacle difficulty (0..1); -1 = not declared -> spinbox default.
		"picrawler_gym_difficulty":       float(meta.get("gym_difficulty",       -1.0)),
	}

# ---- Dropdown population ----------------------------------------------------

func _populate_env_dropdown() -> void:
	_env_dropdown.clear()
	for env_id in _ENV_TO_SCENE:
		_env_dropdown.add_item(_ENV_LABEL.get(env_id, env_id))
		_env_dropdown.set_item_metadata(_env_dropdown.item_count - 1, env_id)

func _populate_body_model_dropdown() -> void:
	_body_model_dropdown.clear()
	for label in ["asymmetric_paddler", "differential_paddler", "bidirectional_paddler"]:
		_body_model_dropdown.add_item(label)
		_body_model_dropdown.set_item_metadata(_body_model_dropdown.item_count - 1, label)

# v6.0 — episode reset mode dropdown.  Used by bodies that support
# selectable reset semantics (quadruped today; CartPole/MC pending
# migration).  Bodies that don't read ExperimentConfig.reset_mode just
# ignore the selection — safe to leave the widget visible across envs.
const _RESET_MODE_OPTIONS: Array = [
	{
		"id": "continuous",
		"label": "Continuous — no reset",
		"description": "Brain has to wiggle the body back up via its own torques.  No teleport; world-model continuity preserved.  max_steps becomes a run-end cap (not a teleport).",
	},
	{
		"id": "soft_blink",
		"label": "Soft blink — 30-tick brain blackout",
		"description": "On fall: chassis kinematically lerped back to standing pose over ~0.6 s while brain runs with zero motor authority and no reward.  Sleep/awakening analog.",
	},
	{
		"id": "instant_pause",
		"label": "Instant pause — legacy teleport",
		"description": "Gym/CartPole-style instant teleport with a one-tick brain.tick() skip.  Cheap; surprise spike on the tick AFTER the reset is preserved.",
	},
]

func _populate_reset_mode_dropdown() -> void:
	_reset_mode_dropdown.clear()
	for opt in _RESET_MODE_OPTIONS:
		_reset_mode_dropdown.add_item(str(opt["label"]))
		_reset_mode_dropdown.set_item_metadata(_reset_mode_dropdown.item_count - 1, opt)
	_reset_mode_dropdown.select(0)   # continuous = default

func _on_curriculum_changed(_idx: int) -> void:
	# Re-evaluate the Start-curriculum button's disabled state whenever
	# the dropdown changes.  _update_extras_visibility() is the single
	# source of truth for this gate.
	_update_extras_visibility()

func _populate_curriculum_dropdown() -> void:
	## Scan res://curricula/ for *.json files.  Each entry stores its
	## res:// path in item_metadata so the launch handler can pass it
	## directly to ExperimentConfig.picrawler_curriculum_path.
	_curriculum_dropdown.clear()
	_curriculum_dropdown.add_item("(none)")
	_curriculum_dropdown.set_item_metadata(_curriculum_dropdown.item_count - 1, "")
	var dir := DirAccess.open("res://curricula")
	if dir == null:
		return
	var found: Array = []
	dir.list_dir_begin()
	var fname: String = dir.get_next()
	while fname != "":
		if not dir.current_is_dir() and fname.ends_with(".json"):
			if _PICRAWLER_CURRICULUM_ALLOWLIST.is_empty() or _PICRAWLER_CURRICULUM_ALLOWLIST.has(fname):
				found.append(fname)
		fname = dir.get_next()
	dir.list_dir_end()
	found.sort()
	for f in found:
		var label: String = String(f).replace(".json", "")
		_curriculum_dropdown.add_item(label)
		_curriculum_dropdown.set_item_metadata(
			_curriculum_dropdown.item_count - 1, "res://curricula/" + f)
	_curriculum_dropdown.select(0)

# v6.0 — chassis shape dropdown for the quadruped body.  Bodies that
# don't read chassis_shape (CartPole/MountainCar/Cell) ignore the
# selection.
const _CHASSIS_SHAPE_OPTIONS: Array = [
	{
		"id": "half_cylinder",
		"label": "Half-cylinder — rolls when fallen",
		"description": "Flat side DOWN (legs attach), curved side UP.  Rounded back lets the body roll out of a fall instead of getting stuck flat.  Recommended for continuous mode.",
	},
	{
		"id": "box",
		"label": "Box — flat-back stable",
		"description": "Original rectangular chassis.  Falls onto a flat back and stays there.  Useful as a comparison baseline.",
	},
]

func _populate_chassis_shape_dropdown() -> void:
	_chassis_shape_dropdown.clear()
	for opt in _CHASSIS_SHAPE_OPTIONS:
		_chassis_shape_dropdown.add_item(str(opt["label"]))
		_chassis_shape_dropdown.set_item_metadata(_chassis_shape_dropdown.item_count - 1, opt)
	_chassis_shape_dropdown.select(0)   # half_cylinder = default

# 2026-06-03 — Joint backend selector for picrawler.  Independent of the
# brain config: a given brain stack can run on either hinge (legacy
# hobby-servo, reproduces historical baselines) or g6dof (Generic6DOF
# joints with adjustable angular spring + damping, the suspension line).
const _JOINT_BACKEND_OPTIONS: Array = [
	{
		"id": "hinge",
		"label": "Hinge (legacy hobby-servo)",
		"description": "Original HingeJoint3D rigid legs.  Reproduces all historical baselines and registry §3 metrics.  Default — use this for any A/B against pre-2026-06-02 results.",
	},
	{
		"id": "g6dof",
		"label": "G6DOF (adjustable suspension)",
		"description": "Generic6DOFJoint3D legs with passive angular spring on the free axis.  Per-joint-type stiffness + damping in body @export.  For the gait-resonance / passive-compliance line.",
	},
]

func _populate_joint_backend_dropdown() -> void:
	_joint_backend_dropdown.clear()
	for opt in _JOINT_BACKEND_OPTIONS:
		_joint_backend_dropdown.add_item(str(opt["label"]))
		_joint_backend_dropdown.set_item_metadata(_joint_backend_dropdown.item_count - 1, opt)
	_joint_backend_dropdown.select(0)   # hinge = default (preserves historical baselines)

const _MORPHOLOGY_OPTIONS: Array = [
	{
		"id": "spider",
		"label": "Spider — statically stable",
		"description": "Legs splay outward from the chassis corners; feet form a wide support polygon with COG roughly at hip height.  Brain can stand passively; learning focuses on perturbation rejection + locomotion.",
	},
	{
		"id": "dog",
		"label": "Dog — inverted pendulum (legacy)",
		"description": "Legs hang straight down.  Narrow support polygon, COG above legs.  Requires active balance every tick — brain must continuously fight gravity to stay upright.",
	},
]

func _populate_morphology_dropdown() -> void:
	_morphology_dropdown.clear()
	for opt in _MORPHOLOGY_OPTIONS:
		_morphology_dropdown.add_item(str(opt["label"]))
		_morphology_dropdown.set_item_metadata(_morphology_dropdown.item_count - 1, opt)
	_morphology_dropdown.select(0)   # spider = default

func _populate_ablation_dropdown() -> void:
	_ablation_dropdown.clear()
	for preset in _ABLATION_PRESETS:
		_ablation_dropdown.add_item(preset["name"])
		_ablation_dropdown.set_item_metadata(_ablation_dropdown.item_count - 1, preset)
	_ablation_dropdown.select(0)
	_on_ablation_changed(0)

func _populate_config_dropdown(env_id: String) -> void:
	_config_dropdown.clear()
	var entries: Array = _configs_by_env.get(env_id, [])
	# Sort: derived configs first (they're the "current default"), then by name.
	entries.sort_custom(_compare_config_entries)
	for entry in entries:
		var label := str(entry["name"])
		if entry.get("phase_tag", "") != "":
			label += "  [" + str(entry["phase_tag"]) + "]"
		# Show the JSON filename — titles don't always reflect the file on disk.
		if entry.get("filename", "") != "":
			label += "   —   " + str(entry["filename"])
		_config_dropdown.add_item(label)
		_config_dropdown.set_item_metadata(_config_dropdown.item_count - 1, entry)

func _compare_config_entries(a: Dictionary, b: Dictionary) -> bool:
	# Sort: derived configs first; then by name alphabetical.
	var a_derived: bool = a.get("derived", false)
	var b_derived: bool = b.get("derived", false)
	if a_derived != b_derived:
		return a_derived
	return str(a.get("name", "")) < str(b.get("name", ""))

# ---- State restoration / event handlers -------------------------------------

func _apply_persisted_state() -> void:
	# Default seed if never set.
	if ExperimentConfig.seed_value < 0:
		ExperimentConfig.seed_value = 42
	# Resolve env from persisted scene_path (if any).
	var env_id := "cell"
	for k in _ENV_TO_SCENE:
		if _ENV_TO_SCENE[k] == ExperimentConfig.scene_path:
			env_id = k
			break
	# Select env in dropdown.
	for i in range(_env_dropdown.item_count):
		if _env_dropdown.get_item_metadata(i) == env_id:
			_env_dropdown.select(i)
			break
	_selected_env = env_id
	_populate_config_dropdown(env_id)

	# Select previously-chosen config (if still present).
	var match_idx := 0
	if _config_dropdown.item_count > 0:
		for i in range(_config_dropdown.item_count):
			var meta = _config_dropdown.get_item_metadata(i)
			if typeof(meta) == TYPE_DICTIONARY and meta.get("path", "") == ExperimentConfig.config_path:
				match_idx = i
				break
		_config_dropdown.select(match_idx)   # an environment with no configs (the pendulum cart) has nothing to select

	# Persist the curriculum auto-advance checkbox across launches.
	if _curriculum_auto != null:
		_curriculum_auto.button_pressed = ExperimentConfig.picrawler_curriculum_auto_advance

	# Other widgets.
	_seed_spin.value     = ExperimentConfig.seed_value if ExperimentConfig.seed_value >= 0 else 42
	_seed_random.button_pressed = ExperimentConfig.seed_value < 0
	_seed_spin.editable  = not _seed_random.button_pressed
	_episodes_spin.value  = ExperimentConfig.max_episodes
	_max_steps_spin.value = ExperimentConfig.max_steps_per_episode
	# Body model
	for i in range(_body_model_dropdown.item_count):
		if _body_model_dropdown.get_item_metadata(i) == ExperimentConfig.body_model:
			_body_model_dropdown.select(i)
			break
	_refractory_spin.value = max(0, ExperimentConfig.refractory_ticks)
	_obstacle_spin.value   = max(0.0, ExperimentConfig.obstacle_density)
	_terrain_spin.value    = max(0.0, ExperimentConfig.terrain_amplitude)
	# 4-loop ablation is a per-launch choice (not derived from config metadata);
	# default to index 0 ("None -- fused (all 4 loops)").
	_ablation_dropdown.select(0)
	_on_ablation_changed(0)
	# Reset-mode dropdown.  Empty string in ExperimentConfig (never set OR
	# user cleared) → default to "continuous" (index 0).
	var rm_idx := 0
	var rm: String = ExperimentConfig.reset_mode
	if rm != "":
		for i in range(_reset_mode_dropdown.item_count):
			var opt: Dictionary = _reset_mode_dropdown.get_item_metadata(i)
			if str(opt.get("id", "")) == rm:
				rm_idx = i
				break
	_reset_mode_dropdown.select(rm_idx)
	# Chassis-shape dropdown.  Empty string → default to "half_cylinder"
	# (index 0).
	var cs_idx := 0
	var cs: String = ExperimentConfig.chassis_shape
	if cs != "":
		for i in range(_chassis_shape_dropdown.item_count):
			var opt: Dictionary = _chassis_shape_dropdown.get_item_metadata(i)
			if str(opt.get("id", "")) == cs:
				cs_idx = i
				break
	_chassis_shape_dropdown.select(cs_idx)
	# Joint backend — 2026-08-05: DELIBERATELY NOT RESTORED from launcher_state.
	# Operator: "selecting a new config should set all of the appropriate parameters so
	# ui/headless always have parity; parity takes precedence over convenience."  A sticky
	# substrate is exactly the kind of convenience that silently decouples the two: the
	# saved value survived config changes, so the dropdown could describe a body no config
	# asked for.  The selection handler derives it from the chosen config every time; index
	# 0 (hinge, the headless default) is the pre-selection state.
	_joint_backend_dropdown.select(0)
	# Morphology dropdown.
	var mp_idx := 0
	var mp: String = ExperimentConfig.body_morphology
	if mp != "":
		for i in range(_morphology_dropdown.item_count):
			var opt: Dictionary = _morphology_dropdown.get_item_metadata(i)
			if str(opt.get("id", "")) == mp:
				mp_idx = i
				break
	_morphology_dropdown.select(mp_idx)
	# Leg strength spinbox.  -1.0 (sentinel for "never set") → default to 1.0.
	var ls: float = ExperimentConfig.leg_strength
	_leg_strength_spin.value = ls if ls > 0.0 else 1.0
	if _gym_difficulty_spin != null:
		var gdv: float = ExperimentConfig.picrawler_gym_difficulty
		_gym_difficulty_spin.value = gdv if gdv >= 0.0 else 0.3
	_update_extras_visibility()

func _on_env_changed(idx: int) -> void:
	_selected_env = _env_dropdown.get_item_metadata(idx)
	_populate_config_dropdown(_selected_env)
	_update_extras_visibility()
	_on_config_changed(_config_dropdown.selected)

func _on_config_changed(idx: int) -> void:
	if idx < 0 or idx >= _config_dropdown.item_count:
		_config_description.text = ""
		return
	var entry: Dictionary = _config_dropdown.get_item_metadata(idx)
	_config_description.text = entry.get("description", "")
	# Pre-populate the cell experiment spinners from the config's declared
	# defaults so "select config → Launch" reproduces it; the user can then tune.
	var cn := int(entry.get("cell_nutrients", -1))
	if cn >= 0: _nutrients_spin.value = cn
	var cd := float(entry.get("cell_energy_drain", -1.0))
	if cd >= 0.0: _energy_drain_spin.value = cd
	var cs := float(entry.get("cell_scent_sigma", -1.0))
	if cs >= 0.0: _scent_sigma_spin.value = cs
	var co := float(entry.get("cell_obstacle_density", -1.0))
	if co >= 0.0: _obstacle_spin.value = co
	var ct := float(entry.get("cell_terrain_amplitude", -1.0))
	if ct >= 0.0: _terrain_spin.value = ct
	# Pre-select the body-model dropdown to the config's DECLARED model so the UI
	# shows what will run; the user can then override it (launch reads the
	# dropdown, not the raw metadata, so the selection actually reaches the body).
	var cbm := str(entry.get("body_model", ""))
	if cbm != "":
		for i in range(_body_model_dropdown.item_count):
			if str(_body_model_dropdown.get_item_metadata(i)) == cbm:
				_body_model_dropdown.select(i)
				break
	# ---- 2026-08-05 · PARITY OVER CONVENIENCE (operator) -------------------------------
	# WAS: `"g6dof" if fname.contains("motor_epm") else "hinge"` — a FILENAME heuristic,
	# written in 2026-06-13 for one compliant-stand experiment.  Every modern picrawler
	# config is named `the_picrawler_motor_epm_*`, so that substring matched the ENTIRE
	# lineage and silently forced g6dof on every UI launch.  Headless never did this
	# (`resolve_picrawler_joint_backend` only honours the launcher value when `launched`),
	# so the UI and the harness were running DIFFERENT BODIES from the same config — and
	# hinge is canonical, so every number in the ledger described the body the UI was NOT
	# showing.  Two years of "why does it look different than the numbers say" lives here.
	#
	# NOW: the substrate is a property of the CONFIG, never of its name.  A config that
	# needs a non-default substrate says so in `metadata.joint_backend`; everything else
	# gets `hinge` — the same value the body's @export default gives the headless path.
	# Selecting a config therefore always produces UI/headless parity.
	var want_backend: String = str(entry.get("joint_backend", "hinge"))
	if want_backend not in ["hinge", "g6dof"]:
		want_backend = "hinge"
	for i in range(_joint_backend_dropdown.item_count):
		var opt: Dictionary = _joint_backend_dropdown.get_item_metadata(i)
		if str(opt.get("id", "")) == want_backend:
			_joint_backend_dropdown.select(i)
			break
	# Apply the config's declared body env (see the `body_env` note in _read_metadata).
	# A pre-existing env var wins: an operator who exported one on the command line meant
	# it, and silently overwriting that would be the same confound in the other direction.
	#
	# ⚠ "A pre-existing env var wins" must mean the OPERATOR's, not this launcher's own
	# leftovers (fixed 2026-10-02).  Selection applies body_env into the shared process, so
	# selecting P-d (TILT_COMP=1) and then P-e (TILT_COMP=0) used to keep P-d's value as if
	# the operator had exported it, and P-e ran with tilt compensation ON.  The launcher
	# auto-selects its remembered config at startup, so this fired with no visible cause.
	# Now a value the launcher set (and that is still what it set) is the launcher's to
	# overwrite, and one the new config does not declare is unset.
	var benv: Dictionary = entry.get("body_env", {})
	for key in _body_env_applied.keys():
		if benv.has(key):
			continue
		if OS.get_environment(key) == _body_env_applied[key]:
			OS.unset_environment(key)
			print("launcher: body_env %s cleared (set by an earlier selection)" % key)
		_body_env_applied.erase(key)
	for k in benv.keys():
		var key := str(k)
		var mine: bool = _body_env_applied.has(key) \
				and OS.get_environment(key) == _body_env_applied[key]
		if OS.get_environment(key) != "" and not mine:
			print("launcher: body_env %s kept from the environment (config wanted %s)"
					% [key, str(benv[k])])
			continue
		OS.set_environment(key, str(benv[k]))
		_body_env_applied[key] = str(benv[k])
		print("launcher: body_env %s=%s (from config metadata)" % [key, str(benv[k])])

	# Pre-populate the corridor-difficulty spinbox if the config declares one
	# (metadata.gym_difficulty), so "select config -> Launch" reproduces it.
	var cgd := float(entry.get("picrawler_gym_difficulty", -1.0))
	if cgd >= 0.0 and _gym_difficulty_spin != null:
		_gym_difficulty_spin.value = cgd

func _on_seed_random_toggled(pressed: bool) -> void:
	_seed_spin.editable = not pressed

func _on_ablation_changed(idx: int) -> void:
	if idx < 0 or idx >= _ablation_dropdown.item_count:
		_ablation_description.text = ""
		return
	var preset: Dictionary = _ablation_dropdown.get_item_metadata(idx)
	_ablation_description.text = preset.get("description", "")

func _selected_ablation_preset() -> Dictionary:
	var idx := _ablation_dropdown.selected
	if idx < 0 or idx >= _ablation_dropdown.item_count:
		return _ABLATION_PRESETS[0]
	return _ablation_dropdown.get_item_metadata(idx)

func _update_extras_visibility() -> void:
	_cell_extras.visible = (_selected_env == "cell")
	if _pcart_box != null:
		_pcart_box.visible = (_selected_env == "pendulum_cart")
	# The pendulum cart has no brain config and no episodes yet.
	for row_name in ["ConfigRow", "ConfigDescription", "EpisodesRow", "MaxStepsRow"]:
		$Margin/V.get_node(row_name).visible = (_selected_env != "pendulum_cart")
	# ChassisShape + Morphology only apply to the quadruped (spider/dog
	# procedural construction).  PiCrawler has its own fixed geometry from
	# the SunFounder hardware spec; these knobs do nothing there.
	var quad_specific: bool = (_selected_env == "quadruped")
	$Margin/V/ChassisShapeRow.visible = quad_specific
	$Margin/V/MorphologyRow.visible   = quad_specific
	# Joint backend (hinge vs G6DOF suspension) only applies to articulated
	# bodies (quadruped + picrawler); the cell paddler has no joints.  This row
	# was previously never gated, so it leaked into the Cell view.
	$Margin/V/JointBackendRow.visible = (_selected_env == "quadruped" or _selected_env == "picrawler")
	# Separator sits directly above CellExtras — only meaningful when those show.
	$Margin/V/Sep2.visible = (_selected_env == "cell")
	# LegStrength applies to both quadruped + picrawler (servo torque cap).
	$Margin/V/LegStrengthRow.visible  = (_selected_env == "quadruped" or _selected_env == "picrawler")
	# ResetMode applies to both quadruped + picrawler (instant_pause / continuous / soft_blink).
	$Margin/V/ResetModeRow.visible    = (_selected_env == "quadruped" or _selected_env == "picrawler")
	# Curriculum row + Start-curriculum button only meaningful for picrawler.
	# (Other envs could grow curricula in future — restrict when they do.)
	_curriculum_row.visible = (_selected_env == "picrawler")
	if _verbose_check != null:
		_verbose_check.visible = (_selected_env == "picrawler")
	if _gym_difficulty_row != null:
		_gym_difficulty_row.visible = (_selected_env == "picrawler")
	_start_curr_btn.visible = (_selected_env == "picrawler")
	if _curriculum_row.visible:
		_start_curr_btn.disabled = (_curriculum_dropdown.get_item_count() == 0
			or _curriculum_dropdown.selected < 0
			or str(_curriculum_dropdown.get_item_metadata(_curriculum_dropdown.selected)) == "")

# ---- Launch -----------------------------------------------------------------

func _on_launch() -> void:
	if _selected_env == "pendulum_cart":
		_launch_pendulum_cart()
		return
	# Resolve config path.
	var cfg_idx := _config_dropdown.selected
	if cfg_idx < 0:
		push_error("launcher: no config selected")
		return
	var entry: Dictionary = _config_dropdown.get_item_metadata(cfg_idx)
	var scene_path: String = _ENV_TO_SCENE.get(_selected_env, "")
	if scene_path == "":
		push_error("launcher: no scene mapped for env " + _selected_env)
		return

	# Populate ExperimentConfig.
	ExperimentConfig.scene_path     = scene_path
	ExperimentConfig.config_path    = entry.get("path", "")
	# Phase 6.6.D.5 — config metadata flag tells the body to suppress its
	# own events.* publishing in favor of graph-resident reflex modules.
	ExperimentConfig.reflex_modular = bool(entry.get("reflex_modular", false))
	ExperimentConfig.motor_baseline_beat = bool(entry.get("motor_baseline_beat", false))
	ExperimentConfig.motor_energy        = bool(entry.get("motor_energy", false))
	# Phase v5.1 — opt-in episode boundary publish for MC actor-critic.
	ExperimentConfig.episode_length = int(entry.get("episode_length", 0))
	# Picrawler standing-task knobs — sentinels (-1) mean "fall through".
	ExperimentConfig.picrawler_mc_episode_period = int(entry.get("picrawler_mc_episode_period", -1))
	ExperimentConfig.picrawler_stab_gain         = float(entry.get("picrawler_stab_gain", -1.0))
	ExperimentConfig.picrawler_stab_y_norm       = float(entry.get("picrawler_stab_y_norm", -1.0))
	ExperimentConfig.picrawler_stab_speed        = float(entry.get("picrawler_stab_speed", -1.0))
	ExperimentConfig.picrawler_antirot_threshold = float(entry.get("picrawler_antirot_threshold", -1.0))
	ExperimentConfig.picrawler_antirot_scale     = float(entry.get("picrawler_antirot_scale", -1.0))
	ExperimentConfig.picrawler_antirot_gain      = float(entry.get("picrawler_antirot_gain", -1.0))
	ExperimentConfig.picrawler_publish_tilt      = bool(entry.get("picrawler_publish_tilt", false))
	if _verbose_check != null:
		ExperimentConfig.picrawler_verbose_log   = _verbose_check.button_pressed
	ExperimentConfig.picrawler_energy_deadband   = float(entry.get("picrawler_energy_deadband", -1.0))
	ExperimentConfig.picrawler_energy_scale      = float(entry.get("picrawler_energy_scale", -1.0))
	ExperimentConfig.picrawler_energy_gain       = float(entry.get("picrawler_energy_gain", -1.0))
	ExperimentConfig.picrawler_target_height        = float(entry.get("picrawler_target_height", -1.0))
	ExperimentConfig.picrawler_height_penalty_grace = float(entry.get("picrawler_height_penalty_grace", -1.0))
	ExperimentConfig.picrawler_height_penalty_scale = float(entry.get("picrawler_height_penalty_scale", -1.0))
	ExperimentConfig.picrawler_height_penalty_gain  = float(entry.get("picrawler_height_penalty_gain", -1.0))
	ExperimentConfig.picrawler_reward_shape         = str(entry.get("picrawler_reward_shape", ""))
	ExperimentConfig.picrawler_peak_height          = float(entry.get("picrawler_peak_height", -1.0))
	ExperimentConfig.picrawler_band_width           = float(entry.get("picrawler_band_width", -1.0))
	ExperimentConfig.picrawler_walk_target_velocity = float(entry.get("picrawler_walk_target_velocity", -1.0))
	ExperimentConfig.picrawler_walk_hit_rate        = float(entry.get("picrawler_walk_hit_rate",        -1.0))
	ExperimentConfig.picrawler_leg_symmetry         = str(entry.get("picrawler_leg_symmetry",            ""))
	ExperimentConfig.picrawler_gym_mode             = str(entry.get("picrawler_gym_mode",                ""))
	ExperimentConfig.picrawler_body                 = str(entry.get("picrawler_body",                    ""))
	# Corridor difficulty comes from the spinbox (picrawler only); other envs -1.
	ExperimentConfig.picrawler_gym_difficulty       = (_gym_difficulty_spin.value
		if (_selected_env == "picrawler" and _gym_difficulty_spin != null) else -1.0)
	if _seed_random.button_pressed:
		ExperimentConfig.seed_value = randi() % 1000000
	else:
		ExperimentConfig.seed_value = int(_seed_spin.value)
	ExperimentConfig.max_episodes          = int(_episodes_spin.value)
	ExperimentConfig.max_steps_per_episode = int(_max_steps_spin.value)
	# v6.0 — reset_mode: pick from the dropdown's metadata.  Bodies that
	# don't support selectable resets just ignore this field.
	var rm_idx := _reset_mode_dropdown.selected
	if rm_idx >= 0 and rm_idx < _reset_mode_dropdown.item_count:
		var rm_opt: Dictionary = _reset_mode_dropdown.get_item_metadata(rm_idx)
		ExperimentConfig.reset_mode = str(rm_opt.get("id", ""))
	else:
		ExperimentConfig.reset_mode = ""
	var cs_idx := _chassis_shape_dropdown.selected
	if cs_idx >= 0 and cs_idx < _chassis_shape_dropdown.item_count:
		var cs_opt: Dictionary = _chassis_shape_dropdown.get_item_metadata(cs_idx)
		ExperimentConfig.chassis_shape = str(cs_opt.get("id", ""))
	else:
		ExperimentConfig.chassis_shape = ""
	# Joint backend (picrawler) — propagate launcher selection so the body
	# picks the matching joint type at construction.
	var jb_idx := _joint_backend_dropdown.selected
	if jb_idx >= 0 and jb_idx < _joint_backend_dropdown.item_count:
		var jb_opt: Dictionary = _joint_backend_dropdown.get_item_metadata(jb_idx)
		ExperimentConfig.picrawler_joint_backend = str(jb_opt.get("id", ""))
	else:
		ExperimentConfig.picrawler_joint_backend = ""
	ExperimentConfig.leg_strength = float(_leg_strength_spin.value)
	var mp_idx := _morphology_dropdown.selected
	if mp_idx >= 0 and mp_idx < _morphology_dropdown.item_count:
		var mp_opt: Dictionary = _morphology_dropdown.get_item_metadata(mp_idx)
		ExperimentConfig.body_morphology = str(mp_opt.get("id", ""))
	else:
		ExperimentConfig.body_morphology = ""
	# Phase 6.5.5 — max-steps-per-episode == 0 means "no artificial cap":
	# in MC this enables continuous-mode (goal-only reset, no events.failed
	# on timeout).  In other envs the body controller decides what zero
	# means; for MC it specifically maps to continuous_mode.
	ExperimentConfig.mc_continuous_mode    = (int(_max_steps_spin.value) == 0)

	# Cell-specific extras.
	if _selected_env == "cell":
		# Use the body-model DROPDOWN selection — it was pre-set to the config's
		# declared model in _on_config_changed, so the default reproduces the
		# config, but the user's override now actually reaches the body (it was
		# previously clobbered by the raw metadata, so dropdown picks were silently
		# ignored — every cell run was forced to the config's declared model).
		var bm_meta = _body_model_dropdown.get_item_metadata(_body_model_dropdown.selected)
		ExperimentConfig.body_model    = str(bm_meta) if bm_meta != null else ""
		ExperimentConfig.refractory_ticks  = int(_refractory_spin.value)
		ExperimentConfig.obstacle_density  = float(_obstacle_spin.value)
		ExperimentConfig.terrain_amplitude = float(_terrain_spin.value)
		ExperimentConfig.cell_nutrient_count = int(_nutrients_spin.value)
		ExperimentConfig.cell_energy_drain   = float(_energy_drain_spin.value)
		ExperimentConfig.cell_scent_sigma    = float(_scent_sigma_spin.value)
		var ab: Dictionary = _selected_ablation_preset()
		ExperimentConfig.cell_arbiter_overrides = ab.get("overrides", {})
		# legacy brain/scent-gate ablation is inactive for the cognitive cell
		ExperimentConfig.brain_weight   = -1.0
		ExperimentConfig.scent_gate_cap = -1.0
		ExperimentConfig.scent_gate_off = false
		ExperimentConfig.brain_off      = false
	else:
		ExperimentConfig.body_model        = ""
		ExperimentConfig.refractory_ticks  = -1
		ExperimentConfig.obstacle_density  = -1.0
		ExperimentConfig.terrain_amplitude = -1.0
		ExperimentConfig.cell_nutrient_count = -1
		ExperimentConfig.cell_energy_drain   = -1.0
		ExperimentConfig.cell_scent_sigma    = -1.0
		ExperimentConfig.cell_arbiter_overrides = {}
		ExperimentConfig.brain_weight      = -1.0
		ExperimentConfig.scent_gate_cap    = -1.0
		ExperimentConfig.scent_gate_off    = false
		ExperimentConfig.brain_off         = false

	# Default launch path: clear any curriculum field so "Launch experiment"
	# never inherits a stale curriculum from a previous session.  The
	# "Start curriculum" handler re-populates it after this method returns
	# the equivalent setup; here we explicitly null it.
	ExperimentConfig.picrawler_curriculum_path         = ""
	ExperimentConfig.picrawler_curriculum_auto_advance = false

	ExperimentConfig.launched = true
	ExperimentConfig.save_state()

	get_tree().change_scene_to_file(scene_path)

func _on_start_curriculum() -> void:
	## "Start curriculum" path — same as Launch, but additionally sets
	## ExperimentConfig.picrawler_curriculum_path from the curriculum
	## dropdown + the auto-advance flag from the launcher checkbox.
	if _selected_env != "picrawler":
		push_warning("launcher: Start curriculum only supports picrawler env")
		return
	var ci: int = _curriculum_dropdown.selected
	if ci < 0:
		push_warning("launcher: no curriculum selected")
		return
	var curr_path: String = str(_curriculum_dropdown.get_item_metadata(ci))
	if curr_path == "":
		push_warning("launcher: '(none)' selected — pick a curriculum file first")
		return
	# Read the auto-advance checkbox BEFORE _on_launch, so we can inject
	# its value directly into the curriculum fields _on_launch was about
	# to clear.  Also surface the checkbox-resolution to the console so
	# a missing @onready node (e.g. stale scene cache) is immediately
	# visible — `_curriculum_auto` is null in that case.
	var auto_on: bool = false
	if _curriculum_auto != null:
		auto_on = _curriculum_auto.button_pressed
	else:
		push_warning("launcher: CurriculumAutoAdvance @onready resolved null — scene cache may be stale; assuming auto_advance=false")
	# Reuse _on_launch's full setup (config + body knobs + seed + …).
	_on_launch()
	# _on_launch zeroed the curriculum fields.  Re-populate them in-place
	# (change_scene_to_file is deferred to end-of-frame, so these writes
	# land on ExperimentConfig BEFORE the body's _ready runs).
	ExperimentConfig.picrawler_curriculum_path         = curr_path
	ExperimentConfig.picrawler_curriculum_auto_advance = auto_on
	ExperimentConfig.save_state()
	print("launcher: curriculum = %s  auto_advance=%s  (checkbox=%s)" %
		[curr_path, str(auto_on),
		 "null" if _curriculum_auto == null else str(_curriculum_auto.button_pressed)])

func _on_quit() -> void:
	get_tree().quit()

func _on_browse_results() -> void:
	get_tree().change_scene_to_file("res://scenes/results_browser.tscn")
