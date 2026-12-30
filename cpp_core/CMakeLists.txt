cmake_minimum_required(VERSION 3.14)
project(AmiOgma CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Required for static libraries that get linked into a shared .so (GDExtension).
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Allow FetchContent'd dependencies that still declare a pre-3.5 minimum
# (Eigen 3.4.0, nlohmann_json 3.11.2) to configure under CMake 4.x.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "Min policy for fetched deps")

# When included as a subdirectory (e.g. by godot_host), default tests to OFF.
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    set(_OGMA_TESTS_DEFAULT ON)
else()
    set(_OGMA_TESTS_DEFAULT OFF)
endif()
option(OGMA_BUILD_TESTS "Build ogma_core test binaries" ${_OGMA_TESTS_DEFAULT})

include(FetchContent)

# ---------------------------------------------------------------------------
# Dependencies (header-only or fetched)
# ---------------------------------------------------------------------------

# 1. Eigen3 (header-only, required)
FetchContent_Declare(
  eigen
  GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
  GIT_TAG        3.4.0
)
FetchContent_MakeAvailable(eigen)

# 2. nlohmann/json (header-only, required)
FetchContent_Declare(
  json
  GIT_REPOSITORY https://github.com/nlohmann/json.git
  GIT_TAG        v3.11.2
)
FetchContent_MakeAvailable(json)

# 3. GoogleTest (tests only — skip entirely when building as a subdirectory)
if(OGMA_BUILD_TESTS)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
endif()

# ---------------------------------------------------------------------------
# Optional system dependencies
# ---------------------------------------------------------------------------

# OpenCV — optional, enables video capture and optical flow
find_package(OpenCV QUIET)
if(OpenCV_FOUND)
    message(STATUS "OpenCV found — video capture and optical flow enabled")
else()
    message(STATUS "OpenCV not found — video capture disabled")
endif()

# ZeroMQ — required for multi-EPM message bus (Phase 3)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)
message(STATUS "ZeroMQ found: ${ZMQ_VERSION}")

# X11 — optional, enables window capture (Linux)
find_package(X11 QUIET)
if(X11_FOUND)
    message(STATUS "X11 found — window capture enabled")
endif()

# ---------------------------------------------------------------------------
# Include paths
# ---------------------------------------------------------------------------

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${eigen_SOURCE_DIR}
    ${json_SOURCE_DIR}/include
)

# ---------------------------------------------------------------------------
# Core infrastructure library (sensors + control server)
# Unchanged from v1; no ONNX dependency.
# ---------------------------------------------------------------------------

add_library(ogma_infra
    src/video_capture.cpp
    src/control_server.cpp
)
# NOTE(xaq): src/audio_capture.cpp (miniaudio mic capture) is AMI-Awen-only
# and intentionally omitted from the open xaq tree.

target_include_directories(ogma_infra PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${eigen_SOURCE_DIR}
    ${json_SOURCE_DIR}/include
)

if(OpenCV_FOUND)
    target_compile_definitions(ogma_infra PRIVATE USE_OPENCV)
    target_include_directories(ogma_infra PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(ogma_infra PUBLIC ${OpenCV_LIBRARIES})
endif()

if(X11_FOUND)
    target_compile_definitions(ogma_infra PRIVATE USE_X11)
    target_link_libraries(ogma_infra PUBLIC X11::X11)
else()
    message(STATUS "X11 not found — window capture disabled (headless build)")
endif()

# ---------------------------------------------------------------------------
# v3 geometric core library
# Implements: FrozenJLEncoder, FrozenSTFTEncoder, GNG
# No ONNX — fully geometric, tabula rasa.
# ---------------------------------------------------------------------------

add_library(ogma_v3
    src/v3/encoder_jl.cpp
    src/v3/encoder_stft.cpp
    src/v3/encoder_rbf.cpp
    src/v3/gng.cpp
    src/v3/epm.cpp
)
# NOTE(xaq): src/v3/encoder_hopf.cpp (bio-mimetic cochlear encoder) is
# AMI-Awen-only; encoder_stft.cpp is the generic IP-free audio front-end.
# TODO(xaq-audio): windowed STFT + mel + JL projection (see encoder_stft.hpp).

target_include_directories(ogma_v3 PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${eigen_SOURCE_DIR}
    ${json_SOURCE_DIR}/include
)

if(OpenCV_FOUND)
    target_compile_definitions(ogma_v3 PRIVATE USE_OPENCV)
    target_include_directories(ogma_v3 PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(ogma_v3 PUBLIC ${OpenCV_LIBRARIES})
endif()

# ---------------------------------------------------------------------------
# v4 Ogma Core library
#
# The new namespace where every v4 cognitive module lives: Bus, Module,
# Scheduler, OgmaInstance, Topics, GraphConfig, plus the nine primitives
# (NeurochemState, EPM, LateralVoter, HomeostaticDrive, ActionDecoder,
# DescendingPredictor, SequenceGNG, GNGRollout, MotorRepertoire). Phase 0
# froze the header surface; Phase 1 adds the implementations in dependency
# order.  v3 code under include/v3 and src/v3 remains as port reference
# until its modules are absorbed.
# ---------------------------------------------------------------------------

# ── ⚠ FLOAT PARITY FOR ogma::body (port doc Phase 4, measured 2026-09-12) ──────────
# The shared body helpers in cpp_core/include/ogma/body/ exist so the sim and the robot
# produce the SAME NUMBERS, not merely the same physics.  On aarch64 GCC fuses `a*b+c`
# into FMA by default; baseline x86-64 has no FMA and cannot, so the two architectures
# silently disagree.  MEASURED on the robot against the x86-generated oracles:
#   default          : leg_kinematics 400/400 MISMATCH (worst 3.1e-07)
#                      imu_attitude   796/800 MISMATCH (worst 6.3e-07)
#                      stride_odometry 900/900 MISMATCH
#   -ffp-contract=off: ALL THREE bit-exact, worst |delta| 0.000e+00
# It is a NO-OP on x86 (verified: GCC emits no FMA there at baseline), so this does not
# move the sim's bits and the byte-identity gates still hold.  Contraction — not libm —
# was the whole difference for these helpers.
set(OGMA_FP_PARITY_FLAGS -ffp-contract=off)

add_library(ogma_core
    src/ogma/Rng.cpp
    src/ogma/ThreadCpuTime.cpp
    src/ogma/InProcessBus.cpp
    src/ogma/Module.cpp
    src/ogma/ModuleRegistry.cpp
    src/ogma/Scheduler.cpp
    src/ogma/OgmaInstance.cpp
    src/ogma/MessageJson.cpp
    src/ogma/GraphConfig.cpp
    src/ogma/LiveGraph.cpp
    src/ogma/PayloadTypeName.cpp
    src/ogma/DiagPublisher.cpp
    src/ogma/modules/NeurochemState.cpp
    src/ogma/modules/EPM.cpp
    src/ogma/modules/CloudMap.cpp
    src/ogma/modules/MotionField.cpp
    src/ogma/modules/LateralVoter.cpp
    src/ogma/modules/HomeostaticDrive.cpp
    src/ogma/modules/ActionDecoder.cpp
    src/ogma/modules/DescendingPredictor.cpp
    src/ogma/modules/SequenceGNG.cpp
    src/ogma/modules/GNGRollout.cpp
    src/ogma/modules/MotorRepertoire.cpp
    src/ogma/modules/HomeokineticExploration.cpp
    src/ogma/modules/Premotor.cpp
    src/ogma/modules/PremotorAI.cpp
    src/ogma/modules/ActionGate.cpp
    src/ogma/modules/WhiskerAversionReflex.cpp
    src/ogma/modules/DualEMADetector.cpp
    src/ogma/modules/AdaptiveThresholdTracker.cpp
    src/ogma/modules/StuckEscapeReflex.cpp
    src/ogma/modules/WhiskerSteerReflex.cpp
    src/ogma/modules/ScentGateReflex.cpp
    src/ogma/modules/ForwardDriveReflex.cpp
    src/ogma/modules/EmbeddingRegistry.cpp
    src/ogma/modules/MotorFader.cpp
    src/ogma/modules/MotorBus.cpp
    src/ogma/modules/FaderController.cpp
    src/ogma/modules/CellReflex.cpp
    src/ogma/modules/ChemotaxisAI.cpp
    src/ogma/modules/HeadingController.cpp
    src/ogma/modules/GoalBelief.cpp
    src/ogma/modules/HeadingPlanner.cpp
    src/ogma/modules/HeadingProbe.cpp
    src/ogma/modules/MotivationGate.cpp
    src/ogma/modules/BearingEstimator.cpp
    src/ogma/modules/VisualBearing.cpp
    src/ogma/modules/BearingFusion.cpp
    src/ogma/modules/ScentHomingLearner.cpp
    src/ogma/modules/SaccadeReflex.cpp
    src/ogma/modules/CylinderBuilder.cpp
    src/ogma/modules/PlaceVectorBuilder.cpp
    src/ogma/modules/LoopCompetence.cpp
    src/ogma/modules/LookLoop.cpp
    src/ogma/modules/ThingBelief.cpp
    src/ogma/modules/StalkLoop.cpp
    src/ogma/modules/TofAvoidLoop.cpp
    src/ogma/modules/ProxMemory.cpp
    src/ogma/modules/TouchMemory.cpp
    src/ogma/modules/EncounterFeatures.cpp
    src/ogma/modules/Tof8Range.cpp
    src/ogma/modules/TerrainMemory.cpp
    src/ogma/modules/FootholdShaper.cpp
    src/ogma/modules/SupportModel.cpp
    src/ogma/modules/ConstantSource.cpp
    src/ogma/modules/PoseSequencer.cpp
    src/ogma/body/LegSolver.cpp   # the stepper's leg model (learned stepper Phase 2)
    src/ogma/modules/stepper/StepperCommon.cpp     # the stepper's components (learned stepper Phase 2)
    src/ogma/modules/stepper/StepExecutor.cpp
    src/ogma/modules/stepper/ScaffoldPlanner.cpp
    src/ogma/modules/stepper/LandingOffset.cpp   # the landing offset by expected free energy (learned stepper Phase 4)
    src/ogma/modules/stepper/AfterTouch.cpp      # the step's record past first contact, and a model of it in shadow (learned stepper 9.5)
    src/ogma/modules/StanceFeatures.cpp   # the stance belief's features (learned stepper Phase 3)
    src/ogma/modules/StepPath.cpp         # each step's path through the stance vocabulary, for a slow EPM (2026-11-29)
    src/ogma/modules/StepSensitivity.cpp  # does a step still change anything: the step loop's homeokinetic sensitivity (2026-11-29)
    src/ogma/modules/BearingToIntent.cpp
    src/ogma/modules/StuckSense.cpp
    src/ogma/modules/AheadFeatures.cpp
    src/ogma/modules/AheadField.cpp
    src/ogma/modules/WalkerCompetence.cpp
    src/ogma/modules/WalkerOutage.cpp
    src/ogma/modules/WalkerSelect.cpp
    src/ogma/modules/LoadPhaseGait.cpp
    src/ogma/modules/StuckEscape.cpp
    src/ogma/modules/BearingSeekLoop.cpp
    src/ogma/modules/SkillOutcomeLoop.cpp
    src/ogma/modules/ColumnBuilder.cpp
    src/ogma/modules/PlaceGraphPlanner.cpp
    src/ogma/modules/PlayLoop.cpp
    src/ogma/modules/RunTumbleNav.cpp
    src/ogma/modules/RunTumbleNavV2.cpp
    src/ogma/modules/VisualHomingNav.cpp
    src/ogma/modules/PlaceNav.cpp
    src/ogma/modules/EFEArbiter.cpp
    src/ogma/modules/GradientEPM.cpp
    src/ogma/modules/Klinotaxis.cpp
    src/ogma/modules/ScentCompass.cpp
    src/ogma/modules/SensorBundle.cpp
    src/ogma/modules/KeyframeAverager.cpp
    src/ogma/modules/Generator.cpp
    src/ogma/modules/ActionGenerator.cpp
    src/ogma/modules/LiftDescent.cpp
    src/ogma/modules/GaitErrors.cpp
    src/ogma/modules/BeliefFilter.cpp
    src/ogma/modules/PendulumCartModules.cpp
    src/ogma/modules/FeatureWindow.cpp
    src/ogma/modules/KeyframePeakDetector.cpp
    src/ogma/modules/EventConjunction.cpp
    src/ogma/modules/ChunkAbortGate.cpp
    src/ogma/modules/ChunkOutcomeGate.cpp
    src/ogma/modules/EpisodicCapture.cpp
    src/ogma/modules/StaleConfidenceDecay.cpp
    src/ogma/modules/DistressDrive.cpp
    src/ogma/modules/JointSensorimotorBridge.cpp
    src/ogma/modules/PolicyChannelAggregator.cpp
    src/ogma/modules/CPGOscillator.cpp
    src/ogma/modules/MotorEPM.cpp
    src/ogma/modules/GainEvolver.cpp
    src/ogma/modules/MotorEPMv2.cpp
    src/ogma/modules/MotorPlanner.cpp
    src/ogma/modules/PosturalPrior.cpp
    src/ogma/modules/KeyframeGait.cpp
    src/ogma/modules/BodyRhythmTracker.cpp
    src/ogma/modules/SynergyTimer.cpp
    src/ogma/modules/CruseCoordinator.cpp
    src/ogma/modules/GaitSelector.cpp
    src/ogma/golden/Replay.cpp
)
target_compile_options(ogma_core PRIVATE ${OGMA_FP_PARITY_FLAGS})

target_include_directories(ogma_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${eigen_SOURCE_DIR}
    ${json_SOURCE_DIR}/include
)

# EPM wraps the v3 encoders + GNG.
target_link_libraries(ogma_core PUBLIC ogma_v3 ${ZMQ_LIBRARIES})
target_include_directories(ogma_core PUBLIC ${ZMQ_INCLUDE_DIRS})
target_link_directories(ogma_core PUBLIC ${ZMQ_LIBRARY_DIRS})

# ---------------------------------------------------------------------------
# Unit tests  (only built when OGMA_BUILD_TESTS=ON, the default when
# this file is the top-level CMakeLists)
# ---------------------------------------------------------------------------

if(OGMA_BUILD_TESTS)

enable_testing()

add_executable(test_encoder_jl tests/v3/test_encoder_jl.cpp)
target_link_libraries(test_encoder_jl PRIVATE ogma_v3 GTest::gtest_main pthread)

add_executable(test_gng tests/v3/test_gng.cpp)
target_link_libraries(test_gng PRIVATE ogma_v3 GTest::gtest_main pthread)

add_executable(test_epm tests/v3/test_epm.cpp)
target_link_libraries(test_epm PRIVATE ogma_v3 GTest::gtest_main pthread)

add_executable(test_mitosis tests/v3/test_mitosis.cpp)
target_link_libraries(test_mitosis PRIVATE ogma_v3 GTest::gtest_main pthread)

# v4 Phase 0 header-compatibility smoke test
add_executable(test_ogma_headers tests/ogma/test_headers_compile.cpp)
target_link_libraries(test_ogma_headers PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.0 — Rng cross-language parity test
add_executable(test_rng_parity tests/ogma/test_rng_parity.cpp)
target_link_libraries(test_rng_parity PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.0 — InProcessBus unit tests
add_executable(test_inprocess_bus tests/ogma/test_inprocess_bus.cpp)
target_link_libraries(test_inprocess_bus PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.1 — NeurochemState unit tests
add_executable(test_neurochem_state tests/ogma/test_neurochem_state.cpp)
target_link_libraries(test_neurochem_state PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.1 — pair_neurochem_epm (Phase 1.2: real EPM)
add_executable(pair_neurochem_epm tests/ogma/pair_neurochem_epm.cpp)
target_link_libraries(pair_neurochem_epm PRIVATE ogma_core GTest::gtest_main pthread)

# S1 of the MicroDuck port — the shared dead-reckoning helper (sim + robot host)
add_executable(test_dead_reckon tests/body/test_dead_reckon.cpp)
target_link_libraries(test_dead_reckon PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_prox_memory tests/ogma/test_prox_memory.cpp)
target_link_libraries(test_prox_memory PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_touch_memory tests/ogma/test_touch_memory.cpp)
target_link_libraries(test_touch_memory PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_encounter_features tests/ogma/test_encounter_features.cpp)
target_link_libraries(test_encounter_features PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_tof8_range tests/ogma/test_tof8_range.cpp)
target_link_libraries(test_tof8_range PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_terrain_memory tests/ogma/test_terrain_memory.cpp)
target_link_libraries(test_terrain_memory PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_foothold_shaper tests/ogma/test_foothold_shaper.cpp)
target_link_libraries(test_foothold_shaper PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_support_model tests/ogma/test_support_model.cpp)
target_link_libraries(test_support_model PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_stance_depth tests/ogma/test_stance_depth.cpp)
target_link_libraries(test_stance_depth PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_pose_hold tests/ogma/test_pose_hold.cpp)
target_link_libraries(test_pose_hold PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_pose_sequencer tests/ogma/test_pose_sequencer.cpp)
target_link_libraries(test_pose_sequencer PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_leg_solver tests/ogma/test_leg_solver.cpp)
target_link_libraries(test_leg_solver PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_stepper_components tests/ogma/test_stepper_components.cpp)
target_link_libraries(test_stepper_components PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_stance_features tests/ogma/test_stance_features.cpp)
target_link_libraries(test_stance_features PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_step_path tests/ogma/test_step_path.cpp)
target_link_libraries(test_step_path PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_step_sensitivity tests/ogma/test_step_sensitivity.cpp)
target_link_libraries(test_step_sensitivity PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_landing_offset tests/ogma/test_landing_offset.cpp)
target_link_libraries(test_landing_offset PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_after_touch tests/ogma/test_after_touch.cpp)
target_link_libraries(test_after_touch PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_bearing_to_intent tests/ogma/test_bearing_to_intent.cpp)
target_link_libraries(test_bearing_to_intent PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_load_phase_gait tests/ogma/test_load_phase_gait.cpp)
target_link_libraries(test_load_phase_gait PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_generator tests/ogma/test_generator.cpp)
target_link_libraries(test_generator PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_action_generator tests/ogma/test_action_generator.cpp)
target_link_libraries(test_action_generator PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_lift_descent tests/ogma/test_lift_descent.cpp tests/ogma/test_gait_errors.cpp)
target_link_libraries(test_lift_descent PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_belief_filter tests/ogma/test_belief_filter.cpp)
target_link_libraries(test_belief_filter PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_feature_window tests/ogma/test_feature_window.cpp)
target_link_libraries(test_feature_window PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_distress tests/ogma/test_distress.cpp)
target_link_libraries(test_distress PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_stuck_sense tests/ogma/test_stuck_sense.cpp)
target_link_libraries(test_stuck_sense PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_walker_select tests/ogma/test_walker_select.cpp)
target_link_libraries(test_walker_select PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_walker_outage tests/ogma/test_walker_outage.cpp)
target_link_libraries(test_walker_outage PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_ahead_features tests/ogma/test_ahead_features.cpp)
target_link_libraries(test_ahead_features PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_stuck_escape tests/ogma/test_stuck_escape.cpp)
target_link_libraries(test_stuck_escape PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.2 — EPM unit tests
add_executable(test_epm_module tests/ogma/test_epm_module.cpp)
target_link_libraries(test_epm_module PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.2 — pair_epm_lateralvoter (Phase 1.3: real LateralVoter)
add_executable(pair_epm_lateralvoter tests/ogma/pair_epm_lateralvoter.cpp)
target_link_libraries(pair_epm_lateralvoter PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.3 — LateralVoter unit tests
add_executable(test_lateral_voter tests/ogma/test_lateral_voter.cpp)
target_link_libraries(test_lateral_voter PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.5.24 — LateralVoter behavioral / stream tests.  Drives synthetic
# RealityToken streams (multi-tick patterns) through the voter and asserts
# convergent trust + geometric fusion + disagreement resolution.  Covers
# the gap between per-tick correctness (test_lateral_voter.cpp) and the
# end-to-end behavioral guarantee the consensus layer claims to provide.
add_executable(test_lateral_voter_streams tests/ogma/test_lateral_voter_streams.cpp)
target_link_libraries(test_lateral_voter_streams PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.5.25 — Premotor module behavioral / stream tests.
add_executable(test_premotor_streams tests/ogma/test_premotor_streams.cpp)
target_link_libraries(test_premotor_streams PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.5.26 — ActionGate behavioral / stream tests.
add_executable(test_action_gate_streams tests/ogma/test_action_gate_streams.cpp)
target_link_libraries(test_action_gate_streams PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.6.D — reflex-as-module primitives stream tests.
add_executable(test_reflex_modules_streams tests/ogma/test_reflex_modules_streams.cpp)
target_link_libraries(test_reflex_modules_streams PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.4 — HomeostaticDrive
add_executable(test_homeostatic_drive tests/ogma/test_homeostatic_drive.cpp)
target_link_libraries(test_homeostatic_drive PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_lateralvoter_homeostatic tests/ogma/pair_lateralvoter_homeostatic.cpp)
target_link_libraries(pair_lateralvoter_homeostatic PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_homeostatic_actiondecoder tests/ogma/pair_homeostatic_actiondecoder.cpp)
target_link_libraries(pair_homeostatic_actiondecoder PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.5 — ActionDecoder
add_executable(test_action_decoder tests/ogma/test_action_decoder.cpp)
target_link_libraries(test_action_decoder PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_lateralvoter_actiondecoder tests/ogma/pair_lateralvoter_actiondecoder.cpp)
target_link_libraries(pair_lateralvoter_actiondecoder PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 2 — thin-slice replay (5-module integration on OGFS golden capture)
add_executable(test_thin_slice_replay tests/ogma/test_thin_slice_replay.cpp)
target_link_libraries(test_thin_slice_replay PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.6 — DescendingPredictor
add_executable(test_descending_predictor tests/ogma/test_descending_predictor.cpp)
target_link_libraries(test_descending_predictor PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_descendingpred_epm tests/ogma/pair_descendingpred_epm.cpp)
target_link_libraries(pair_descendingpred_epm PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.7 — SequenceGNG
add_executable(test_sequence_gng tests/ogma/test_sequence_gng.cpp)
target_link_libraries(test_sequence_gng PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_seqgng_epm tests/ogma/pair_seqgng_epm.cpp)
target_link_libraries(pair_seqgng_epm PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.8 — GNGRollout
add_executable(test_gng_rollout tests/ogma/test_gng_rollout.cpp)
target_link_libraries(test_gng_rollout PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 1.9 — MotorRepertoire
add_executable(test_motor_repertoire tests/ogma/test_motor_repertoire.cpp)
target_link_libraries(test_motor_repertoire PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_motorrepertoire_seqgng tests/ogma/pair_motorrepertoire_seqgng.cpp)
target_link_libraries(pair_motorrepertoire_seqgng PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 5b — HomeokineticExploration (sixth doc-primitive, dead-zone gate).
add_executable(test_homeokinetic_exploration tests/ogma/test_homeokinetic_exploration.cpp)
target_link_libraries(test_homeokinetic_exploration PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_homeokinetic_actiondecoder tests/ogma/pair_homeokinetic_actiondecoder.cpp)
target_link_libraries(pair_homeokinetic_actiondecoder PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 3 — deferred Phase-1 pair tests now wired to real ActionDecoder.
add_executable(pair_gngrollout_actiondecoder tests/ogma/pair_gngrollout_actiondecoder.cpp)
target_link_libraries(pair_gngrollout_actiondecoder PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(pair_motorrepertoire_actiondecoder tests/ogma/pair_motorrepertoire_actiondecoder.cpp)
target_link_libraries(pair_motorrepertoire_actiondecoder PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 3 — hot-patch API exercised against a running OgmaInstance.
add_executable(test_hot_patch tests/ogma/test_hot_patch.cpp)
target_link_libraries(test_hot_patch PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 3 — full cellular-bath E2E + JSON roundtrip + ConnectOp/DisconnectOp.
add_executable(test_phase3_integration tests/ogma/test_phase3_integration.cpp)
target_link_libraries(test_phase3_integration PRIVATE ogma_core GTest::gtest_main pthread)

# v4 Phase 6.5.4 — OgmaInstance::clone() determinism contract.
# Phase 6.6.F — MotorFader brain↔reflex crossfade primitive.
add_executable(test_motor_fader_streams tests/ogma/test_motor_fader_streams.cpp)
target_link_libraries(test_motor_fader_streams PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_motor_epm tests/ogma/test_motor_epm.cpp)
target_link_libraries(test_motor_epm PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_postural_prior tests/ogma/test_postural_prior.cpp)
target_link_libraries(test_postural_prior PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_state_prior tests/ogma/test_state_prior.cpp)
target_link_libraries(test_state_prior PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_keyframe_gait tests/ogma/test_keyframe_gait.cpp)
target_link_libraries(test_keyframe_gait PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_body_rhythm_tracker tests/ogma/test_body_rhythm_tracker.cpp)
target_link_libraries(test_body_rhythm_tracker PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_gain_evolver tests/ogma/test_gain_evolver.cpp)
target_link_libraries(test_gain_evolver PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_diag_lite tests/ogma/test_diag_lite.cpp)
target_link_libraries(test_diag_lite PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_phase6_6f_verification tests/ogma/test_phase6_6f_verification.cpp)
target_link_libraries(test_phase6_6f_verification PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.6.G — FaderController (α-computation extracted from MotorFader).
add_executable(test_fader_controller_streams tests/ogma/test_fader_controller_streams.cpp)
target_link_libraries(test_fader_controller_streams PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.6.G — Premotor bilateral output mode.
add_executable(test_premotor_bilateral tests/ogma/test_premotor_bilateral.cpp)
target_link_libraries(test_premotor_bilateral PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.6.G — bilateral fader chain end-to-end.
add_executable(test_phase6_6g_verification tests/ogma/test_phase6_6g_verification.cpp)
target_link_libraries(test_phase6_6g_verification PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.6.G — consolidated Cell-environment reflex state machine.
add_executable(test_cell_reflex_streams tests/ogma/test_cell_reflex_streams.cpp)
target_link_libraries(test_cell_reflex_streams PRIVATE ogma_core GTest::gtest_main pthread)

# 2026-06-23 — vision+scent sensor-fusion proof-of-concept modules.
add_executable(test_visual_bearing tests/ogma/test_visual_bearing.cpp)
target_link_libraries(test_visual_bearing PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_bearing_fusion tests/ogma/test_bearing_fusion.cpp)
target_link_libraries(test_bearing_fusion PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_scent_homing_learner tests/ogma/test_scent_homing_learner.cpp)
target_link_libraries(test_scent_homing_learner PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_saccade_reflex tests/ogma/test_saccade_reflex.cpp)
target_link_libraries(test_saccade_reflex PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_cylinder_builder tests/ogma/test_cylinder_builder.cpp)
target_link_libraries(test_cylinder_builder PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_place_graph_planner tests/ogma/test_place_graph_planner.cpp)
target_link_libraries(test_place_graph_planner PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_play_loop tests/ogma/test_play_loop.cpp)
target_link_libraries(test_play_loop PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_visual_homing_nav tests/ogma/test_visual_homing_nav.cpp)
target_link_libraries(test_visual_homing_nav PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_run_tumble_nav tests/ogma/test_run_tumble_nav.cpp)
target_link_libraries(test_run_tumble_nav PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_run_tumble_nav_v2 tests/ogma/test_run_tumble_nav_v2.cpp)
target_link_libraries(test_run_tumble_nav_v2 PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_place_nav tests/ogma/test_place_nav.cpp)
target_link_libraries(test_place_nav PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_efe_arbiter tests/ogma/test_efe_arbiter.cpp)
target_link_libraries(test_efe_arbiter PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_gradient_epm tests/ogma/test_gradient_epm.cpp)
target_link_libraries(test_gradient_epm PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_klinotaxis tests/ogma/test_klinotaxis.cpp)
target_link_libraries(test_klinotaxis PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_column_builder tests/ogma/test_column_builder.cpp)
target_link_libraries(test_column_builder PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_bearing_estimator tests/ogma/test_bearing_estimator.cpp)
target_link_libraries(test_bearing_estimator PRIVATE ogma_core GTest::gtest_main pthread)

# Phase v5.2 — sensor / motor downsampler for multi-rate brain.
add_executable(test_keyframe_averager_streams tests/ogma/test_keyframe_averager_streams.cpp)
target_link_libraries(test_keyframe_averager_streams PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.6.E — predicted_pathway + EmbeddingRegistry + voter surprise modulation.
add_executable(test_embedding_registry tests/ogma/test_embedding_registry.cpp)
target_link_libraries(test_embedding_registry PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_epm_predicted_pathway tests/ogma/test_epm_predicted_pathway.cpp)
target_link_libraries(test_epm_predicted_pathway PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_voter_surprise_modulation tests/ogma/test_voter_surprise_modulation.cpp)
target_link_libraries(test_voter_surprise_modulation PRIVATE ogma_core GTest::gtest_main pthread)

# Phase 6.6.E — end-to-end verification (real EPMs + real LateralVoter,
# bit-identical-numbers safeguard borrowed from 6.5.37).
add_executable(test_phase6_6e_verification tests/ogma/test_phase6_6e_verification.cpp)
target_link_libraries(test_phase6_6e_verification PRIVATE ogma_core GTest::gtest_main pthread)

add_executable(test_clone tests/ogma/test_clone.cpp)
target_link_libraries(test_clone PRIVATE ogma_core GTest::gtest_main pthread)

# W3.1 — determinism contract on shipping JSON configs.  Skips configs whose
# modules still fall through to base no-op snapshot_state; flips to PASS as
# entries leave kModulesMissingSnapshot in test_clone_shipping_configs.cpp.
add_executable(test_clone_shipping_configs
    tests/ogma/test_clone_shipping_configs.cpp)
target_link_libraries(test_clone_shipping_configs
    PRIVATE ogma_core GTest::gtest_main pthread)

# Cell system audit (2026-09-06) -- two durable instruments against the
# "documented-but-absent" class: dropped config keys, and schema defaults that
# are not the effective defaults (the bake-threshold trap).
add_executable(test_shipping_config_schema tests/ogma/test_shipping_config_schema.cpp)
target_link_libraries(test_shipping_config_schema PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_schema_defaults_effective tests/ogma/test_schema_defaults_effective.cpp)
target_link_libraries(test_schema_defaults_effective PRIVATE ogma_core GTest::gtest_main pthread)

# Cell round 2, lever A5 -- the place vector the place-EPM learns the map from
add_executable(test_place_vector_builder tests/ogma/test_place_vector_builder.cpp)
target_link_libraries(test_place_vector_builder PRIVATE ogma_core GTest::gtest_main pthread)

# Cell round 4 -- a loop graded by whether the world moves as it says (register O21)
add_executable(test_loop_competence tests/ogma/test_loop_competence.cpp)
target_link_libraries(test_loop_competence PRIVATE ogma_core GTest::gtest_main pthread)
add_executable(test_tof_avoid_loop tests/ogma/test_tof_avoid_loop.cpp)
target_link_libraries(test_tof_avoid_loop PRIVATE ogma_core GTest::gtest_main pthread)

# W3.6 — disk-round-trip smoke test.  Serialises snapshot via dump()/parse()
# through a temp file before restore, catching float-precision losses that
# the in-memory clone() path can't surface.
add_executable(test_snapshot_disk_round_trip
    tests/ogma/test_snapshot_disk_round_trip.cpp)
target_link_libraries(test_snapshot_disk_round_trip
    PRIVATE ogma_core GTest::gtest_main pthread)

# Manual-routing aux-send filter contract — exercises auto/manual switch,
# explicit-edge gating, runtime toggle non-destructiveness.
add_executable(test_manual_routing
    tests/ogma/test_manual_routing.cpp)
target_link_libraries(test_manual_routing
    PRIVATE ogma_core GTest::gtest_main pthread)

# Patch-mode workflow harness — end-to-end scenarios mimicking human-paced
# patch-mode interactions.  Covers sequential-remove, blank-canvas-build,
# auto_subscribe toggling, manual-mode edge ablation, snapshot interleaving,
# inspector-reader race proxies, and remove-readd cycles.
add_executable(test_patch_mode_harness
    tests/ogma/test_patch_mode_harness.cpp)
target_link_libraries(test_patch_mode_harness
    PRIVATE ogma_core GTest::gtest_main pthread)

include(GoogleTest)
gtest_discover_tests(test_encoder_jl)
gtest_discover_tests(test_gng)
gtest_discover_tests(test_epm)
gtest_discover_tests(test_mitosis)
gtest_discover_tests(test_ogma_headers)
gtest_discover_tests(test_rng_parity)
gtest_discover_tests(test_dead_reckon)
gtest_discover_tests(test_prox_memory)
gtest_discover_tests(test_touch_memory)
gtest_discover_tests(test_encounter_features)
gtest_discover_tests(test_tof8_range)
gtest_discover_tests(test_terrain_memory)
gtest_discover_tests(test_foothold_shaper)
gtest_discover_tests(test_support_model)
gtest_discover_tests(test_stance_depth)
gtest_discover_tests(test_pose_hold)
gtest_discover_tests(test_pose_sequencer)
gtest_discover_tests(test_leg_solver)
gtest_discover_tests(test_stepper_components)
gtest_discover_tests(test_stance_features)
gtest_discover_tests(test_step_path)
gtest_discover_tests(test_step_sensitivity)
gtest_discover_tests(test_landing_offset)
gtest_discover_tests(test_after_touch)
gtest_discover_tests(test_bearing_to_intent)
gtest_discover_tests(test_load_phase_gait)
gtest_discover_tests(test_generator)
gtest_discover_tests(test_action_generator)
gtest_discover_tests(test_lift_descent)
gtest_discover_tests(test_belief_filter)
gtest_discover_tests(test_feature_window)
gtest_discover_tests(test_distress)
gtest_discover_tests(test_stuck_sense)
gtest_discover_tests(test_walker_select)
gtest_discover_tests(test_walker_outage)
gtest_discover_tests(test_ahead_features)
gtest_discover_tests(test_stuck_escape)
gtest_discover_tests(test_inprocess_bus)
gtest_discover_tests(test_neurochem_state)
gtest_discover_tests(pair_neurochem_epm)
gtest_discover_tests(test_epm_module)
gtest_discover_tests(pair_epm_lateralvoter)
gtest_discover_tests(test_lateral_voter)
gtest_discover_tests(test_lateral_voter_streams)
gtest_discover_tests(test_premotor_streams)
gtest_discover_tests(test_action_gate_streams)
gtest_discover_tests(test_reflex_modules_streams)
gtest_discover_tests(test_homeostatic_drive)
gtest_discover_tests(pair_lateralvoter_homeostatic)
gtest_discover_tests(pair_homeostatic_actiondecoder)
gtest_discover_tests(test_action_decoder)
gtest_discover_tests(pair_lateralvoter_actiondecoder)
gtest_discover_tests(test_thin_slice_replay)
gtest_discover_tests(test_descending_predictor)
gtest_discover_tests(pair_descendingpred_epm)
gtest_discover_tests(test_sequence_gng)
gtest_discover_tests(pair_seqgng_epm)
gtest_discover_tests(test_gng_rollout)
gtest_discover_tests(test_motor_repertoire)
gtest_discover_tests(pair_motorrepertoire_seqgng)
gtest_discover_tests(pair_gngrollout_actiondecoder)
gtest_discover_tests(pair_motorrepertoire_actiondecoder)
gtest_discover_tests(test_hot_patch)
gtest_discover_tests(test_phase3_integration)
gtest_discover_tests(test_clone)
gtest_discover_tests(test_clone_shipping_configs)
gtest_discover_tests(test_snapshot_disk_round_trip)
gtest_discover_tests(test_manual_routing)
gtest_discover_tests(test_patch_mode_harness)
gtest_discover_tests(test_embedding_registry)
gtest_discover_tests(test_epm_predicted_pathway)
gtest_discover_tests(test_voter_surprise_modulation)
gtest_discover_tests(test_phase6_6e_verification)
gtest_discover_tests(test_motor_fader_streams)
gtest_discover_tests(test_motor_epm)
gtest_discover_tests(test_postural_prior)
gtest_discover_tests(test_state_prior)
add_executable(test_skill_outcome_loop tests/ogma/test_skill_outcome_loop.cpp)
target_link_libraries(test_skill_outcome_loop PRIVATE ogma_core GTest::gtest_main pthread)
gtest_discover_tests(test_skill_outcome_loop)
add_executable(test_bearing_seek_loop tests/ogma/test_bearing_seek_loop.cpp)
target_link_libraries(test_bearing_seek_loop PRIVATE ogma_core GTest::gtest_main pthread)
gtest_discover_tests(test_bearing_seek_loop)
add_executable(test_motion_field tests/ogma/test_motion_field.cpp)
target_link_libraries(test_motion_field PRIVATE ogma_core GTest::gtest_main pthread)
gtest_discover_tests(test_motion_field)
add_executable(test_stalk_loop tests/ogma/test_stalk_loop.cpp)
target_link_libraries(test_stalk_loop PRIVATE ogma_core GTest::gtest_main pthread)
gtest_discover_tests(test_stalk_loop)
add_executable(test_thing_belief tests/ogma/test_thing_belief.cpp)
target_link_libraries(test_thing_belief PRIVATE ogma_core GTest::gtest_main pthread)
gtest_discover_tests(test_thing_belief)
add_executable(test_look_loop tests/ogma/test_look_loop.cpp)
target_link_libraries(test_look_loop PRIVATE ogma_core GTest::gtest_main pthread)
gtest_discover_tests(test_look_loop)
add_executable(test_cloud_map tests/ogma/test_cloud_map.cpp)
target_link_libraries(test_cloud_map PRIVATE ogma_core GTest::gtest_main pthread)
gtest_discover_tests(test_cloud_map)
gtest_discover_tests(test_keyframe_gait)
gtest_discover_tests(test_body_rhythm_tracker)
gtest_discover_tests(test_gain_evolver)
gtest_discover_tests(test_diag_lite)
gtest_discover_tests(test_phase6_6f_verification)
gtest_discover_tests(test_fader_controller_streams)
gtest_discover_tests(test_premotor_bilateral)
gtest_discover_tests(test_phase6_6g_verification)
gtest_discover_tests(test_cell_reflex_streams)
gtest_discover_tests(test_visual_bearing)
gtest_discover_tests(test_bearing_fusion)
gtest_discover_tests(test_scent_homing_learner)
gtest_discover_tests(test_saccade_reflex)
gtest_discover_tests(test_cylinder_builder)
gtest_discover_tests(test_place_graph_planner)
gtest_discover_tests(test_play_loop)
gtest_discover_tests(test_visual_homing_nav)
gtest_discover_tests(test_run_tumble_nav)
gtest_discover_tests(test_run_tumble_nav_v2)
gtest_discover_tests(test_place_nav)
gtest_discover_tests(test_efe_arbiter)
gtest_discover_tests(test_gradient_epm)
gtest_discover_tests(test_klinotaxis)
gtest_discover_tests(test_column_builder)
gtest_discover_tests(test_bearing_estimator)
gtest_discover_tests(test_keyframe_averager_streams)

# ---------------------------------------------------------------------------
# Synthetic bench for the Kalman-lessons campaign
# (docs/plans-and-designs/epm_kalman_lessons_plan.md, Stage 0.1).  NOT a test:
# a JSONL emitter that drives the real EPM / DescendingPredictor / LateralVoter
# on an InProcessBus against streams whose optimal estimator is known, so
# tools/epm_bench/analyze.py can compare the substrate to the Kalman reference.
# ---------------------------------------------------------------------------
add_executable(epm_kalman_bench bench/epm_kalman_bench.cpp)
target_link_libraries(epm_kalman_bench PRIVATE ogma_core pthread)

# epm_tof_study — the real EPM over recorded duck ToF frames (the ToF studies, 2026-09-12)
add_executable(epm_tof_study bench/epm_tof_study.cpp)
target_link_libraries(epm_tof_study PRIVATE ogma_core pthread)
# epm_replay — recorded input vectors through a real EPM, offline (conditioning studies, 2026-10-24)
add_executable(epm_replay bench/epm_replay.cpp)
target_link_libraries(epm_replay PRIVATE ogma_core pthread)
# prox_replay — a robot run's range pings and odometry through the real ProxMemory, offline (corroboration settings, 2026-10-27)
add_executable(prox_replay bench/prox_replay.cpp)
target_link_libraries(prox_replay PRIVATE ogma_core pthread)
# encounter_replay — a bench palpation session through EncounterFeatures -> EPM -> BeliefFilter, the robot host's own FK (2026-11-02)
add_executable(encounter_replay bench/encounter_replay.cpp)
target_include_directories(encounter_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../pi_host/include)
target_link_libraries(encounter_replay PRIVATE ogma_core pthread)

# pendulum_cart_bench — the pendulum-cart rig's own gates and trace emitter (docs/plans-and-designs/pendulum_cart_bench_plan.md, P0)
add_executable(pendulum_cart_bench bench/pendulum_cart_bench.cpp)
target_include_directories(pendulum_cart_bench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
# pendulum_cart_p2 — stage P2: a real EPM, the BeliefFilter and per-node readers watching the rig under random commands
add_executable(pendulum_cart_p2 bench/pendulum_cart_p2.cpp)
target_link_libraries(pendulum_cart_p2 PRIVATE ogma_core pthread)
add_executable(pendulum_cart_p4 bench/pendulum_cart_p4.cpp)
target_include_directories(pendulum_cart_p4 PRIVATE include)
# pendulum_cart_f1 — the single pole, the holder's outlook as an instrument (plan §14.6, stage F1)
add_executable(pendulum_cart_f1 bench/pendulum_cart_f1.cpp)
target_include_directories(pendulum_cart_f1 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pendulum_cart_f1 PRIVATE ogma_core Threads::Threads)

# pendulum_cart_f2 — the single pole, the planner in shadow (plan §14.7, stage F2)
add_executable(pendulum_cart_f2 bench/pendulum_cart_f2.cpp)
target_include_directories(pendulum_cart_f2 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pendulum_cart_f2 PRIVATE ogma_core Threads::Threads)

# pendulum_cart_f3 — the single pole, the planner with the cart and the arbiter (plan §14.8, stage F3)
add_executable(pendulum_cart_f3 bench/pendulum_cart_f3.cpp)
target_include_directories(pendulum_cart_f3 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pendulum_cart_f3 PRIVATE ogma_core Threads::Threads)
# pendulum_cart2_f5 — two links, the two loops: a saved brain as holder, the planner and the arbiter (plan §14.9, stages F5 to F7)
add_executable(pendulum_cart2_f5 bench/pendulum_cart2_f5.cpp)
target_include_directories(pendulum_cart2_f5 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pendulum_cart2_f5 PRIVATE ogma_core Threads::Threads)
find_package(Threads REQUIRED)
add_executable(pendulum_cart_p6 bench/pendulum_cart_p6.cpp)
target_include_directories(pendulum_cart_p6 PRIVATE include)
target_link_libraries(pendulum_cart_p6 PRIVATE Threads::Threads)

# pendulum_cart_p7 — stage P7's instrument: a second EPM over the first level's own outputs, on one bus with the P6 brain
add_executable(pendulum_cart_p7 bench/pendulum_cart_p7.cpp)
target_link_libraries(pendulum_cart_p7 PRIVATE ogma_core pthread)

# pendulum_cart_m0 — the meta loop's sensor (PendulumCartEpisode) against the bench's truth (plan §11.20)
add_executable(pendulum_cart_m0 bench/pendulum_cart_m0.cpp)
target_link_libraries(pendulum_cart_m0 PRIVATE ogma_core pthread)
# pendulum_cart_m2 — the meta loop's first lever: the generator of settings and the selection on the rate scale (plan §11.22)
add_executable(pendulum_cart_m2 bench/pendulum_cart_m2.cpp)
target_link_libraries(pendulum_cart_m2 PRIVATE ogma_core pthread)

# pendulum_cart_p8 — stage P8: a life from power-on with no random phase (header-only)
add_executable(pendulum_cart_p8 bench/pendulum_cart_p8.cpp)
target_include_directories(pendulum_cart_p8 PRIVATE include)
target_link_libraries(pendulum_cart_p8 PRIVATE Threads::Threads)
# pendulum_cart2_bench — the two-link rig's own gates and its truth reading (plan §12, stage D0; header-only)
add_executable(pendulum_cart2_bench bench/pendulum_cart2_bench.cpp)
target_include_directories(pendulum_cart2_bench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
# pendulum_cart2_d1 — the two-link rig, a truth reading of prediction (plan §12.2, stage D1; header-only)
add_executable(pendulum_cart2_d1 bench/pendulum_cart2_d1.cpp)
target_include_directories(pendulum_cart2_d1 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pendulum_cart2_d1 PRIVATE ogma_core Threads::Threads)
# pendulum_cart2_d2 — the two-link rig, the brain (plan §12.3, stage D2; header-only)
add_executable(pendulum_cart2_d2 bench/pendulum_cart2_d2.cpp)
target_include_directories(pendulum_cart2_d2 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pendulum_cart2_d2 PRIVATE ogma_core Threads::Threads)
# pendulum_cart2_swingup — the two-link rig, a true-model reading of raising the links from hanging (plan §13.9, E10 stage 0)
add_executable(pendulum_cart2_swingup bench/pendulum_cart2_swingup.cpp)
target_include_directories(pendulum_cart2_swingup PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pendulum_cart2_swingup PRIVATE ogma_core)
add_executable(pendulum_cart_reach bench/pendulum_cart_reach.cpp)
target_include_directories(pendulum_cart_reach PRIVATE include)
target_link_libraries(pendulum_cart_reach PRIVATE Threads::Threads)

endif() # OGMA_BUILD_TESTS
