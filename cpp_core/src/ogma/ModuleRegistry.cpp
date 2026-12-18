#include "ogma/Module.hpp"

#include <stdexcept>

#include "ogma/modules/ActionDecoder.hpp"
#include "ogma/modules/ActionGate.hpp"
#include "ogma/modules/AdaptiveThresholdTracker.hpp"
#include "ogma/modules/CellReflex.hpp"
#include "ogma/modules/ChemotaxisAI.hpp"
#include "ogma/modules/HeadingController.hpp"
#include "ogma/modules/GoalBelief.hpp"
#include "ogma/modules/HeadingPlanner.hpp"
#include "ogma/modules/HeadingProbe.hpp"
#include "ogma/modules/MotivationGate.hpp"
#include "ogma/modules/BearingEstimator.hpp"
#include "ogma/modules/VisualBearing.hpp"
#include "ogma/modules/BearingFusion.hpp"
#include "ogma/modules/ScentHomingLearner.hpp"
#include "ogma/modules/SaccadeReflex.hpp"
#include "ogma/modules/CylinderBuilder.hpp"
#include "ogma/modules/PlaceVectorBuilder.hpp"
#include "ogma/modules/LoopCompetence.hpp"
#include "ogma/modules/LookLoop.hpp"
#include "ogma/modules/ThingBelief.hpp"
#include "ogma/modules/StalkLoop.hpp"
#include "ogma/modules/TofAvoidLoop.hpp"
#include "ogma/modules/ProxMemory.hpp"
#include "ogma/modules/TouchMemory.hpp"
#include "ogma/modules/EncounterFeatures.hpp"
#include "ogma/modules/Tof8Range.hpp"
#include "ogma/modules/TerrainMemory.hpp"
#include "ogma/modules/FootholdShaper.hpp"
#include "ogma/modules/SupportModel.hpp"
#include "ogma/modules/ConstantSource.hpp"
#include "ogma/modules/PoseSequencer.hpp"
#include "ogma/modules/BearingToIntent.hpp"
#include "ogma/modules/StuckSense.hpp"
#include "ogma/modules/AheadFeatures.hpp"
#include "ogma/modules/AheadField.hpp"
#include "ogma/modules/WalkerCompetence.hpp"
#include "ogma/modules/WalkerOutage.hpp"
#include "ogma/modules/WalkerSelect.hpp"
#include "ogma/modules/LoadPhaseGait.hpp"
#include "ogma/modules/StuckEscape.hpp"
#include "ogma/modules/BearingSeekLoop.hpp"
#include "ogma/modules/SkillOutcomeLoop.hpp"
#include "ogma/modules/ColumnBuilder.hpp"
#include "ogma/modules/PlaceGraphPlanner.hpp"
#include "ogma/modules/CloudMap.hpp"
#include "ogma/modules/MotionField.hpp"
#include "ogma/modules/PlayLoop.hpp"
#include "ogma/modules/RunTumbleNav.hpp"
#include "ogma/modules/RunTumbleNavV2.hpp"
#include "ogma/modules/VisualHomingNav.hpp"
#include "ogma/modules/PlaceNav.hpp"
#include "ogma/modules/EFEArbiter.hpp"
#include "ogma/modules/GradientEPM.hpp"
#include "ogma/modules/Klinotaxis.hpp"
#include "ogma/modules/DescendingPredictor.hpp"
#include "ogma/modules/DualEMADetector.hpp"
#include "ogma/modules/EmbeddingRegistry.hpp"
#include "ogma/modules/EventConjunction.hpp"
#include "ogma/modules/ChunkAbortGate.hpp"
#include "ogma/modules/ChunkOutcomeGate.hpp"
#include "ogma/modules/EpisodicCapture.hpp"
#include "ogma/modules/EPM.hpp"
#include "ogma/modules/FaderController.hpp"
#include "ogma/modules/ForwardDriveReflex.hpp"
#include "ogma/modules/GainEvolver.hpp"
#include "ogma/modules/GaitSelector.hpp"
#include "ogma/modules/GNGRollout.hpp"
#include "ogma/modules/HomeokineticExploration.hpp"
#include "ogma/modules/HomeostaticDrive.hpp"
#include "ogma/modules/JointSensorimotorBridge.hpp"
#include "ogma/modules/PolicyChannelAggregator.hpp"
#include "ogma/modules/CPGOscillator.hpp"
#include "ogma/modules/MotorPlanner.hpp"
#include "ogma/modules/MotorEPM.hpp"
#include "ogma/modules/MotorEPMv2.hpp"
#include "ogma/modules/PosturalPrior.hpp"
#include "ogma/modules/KeyframeGait.hpp"
#include "ogma/modules/BodyRhythmTracker.hpp"
#include "ogma/modules/KeyframeAverager.hpp"
#include "ogma/modules/Generator.hpp"
#include "ogma/modules/ActionGenerator.hpp"
#include "ogma/modules/LiftDescent.hpp"
#include "ogma/modules/GaitErrors.hpp"
#include "ogma/modules/BeliefFilter.hpp"
#include "ogma/modules/PendulumCartModules.hpp"
#include "ogma/modules/StanceFeatures.hpp"
#include "ogma/modules/StepPath.hpp"
#include "ogma/modules/StepSensitivity.hpp"
#include "ogma/modules/FeatureWindow.hpp"
#include "ogma/modules/KeyframePeakDetector.hpp"
#include "ogma/modules/LateralVoter.hpp"
#include "ogma/modules/MotorBus.hpp"
#include "ogma/modules/MotorFader.hpp"
#include "ogma/modules/MotorRepertoire.hpp"
#include "ogma/modules/NeurochemState.hpp"
#include "ogma/modules/Premotor.hpp"
#include "ogma/modules/PremotorAI.hpp"
#include "ogma/modules/ScentCompass.hpp"
#include "ogma/modules/ScentGateReflex.hpp"
#include "ogma/modules/SensorBundle.hpp"
#include "ogma/modules/SequenceGNG.hpp"
#include "ogma/modules/CruseCoordinator.hpp"
#include "ogma/modules/DistressDrive.hpp"
#include "ogma/modules/StaleConfidenceDecay.hpp"
#include "ogma/modules/StuckEscapeReflex.hpp"
#include "ogma/modules/SynergyTimer.hpp"
#include "ogma/modules/WhiskerAversionReflex.hpp"
#include "ogma/modules/WhiskerSteerReflex.hpp"

namespace ogma {

ModuleRegistry& ModuleRegistry::instance() {
    static ModuleRegistry reg;
    static bool initialized = false;
    if (!initialized) {
        initialized = true;
        // Register every Phase-1 primitive's factory keyed by its type_name().
        // Order is irrelevant — the registry is by string.
        reg.register_type("NeurochemState",      [](){ return std::make_unique<NeurochemState>(); });
        reg.register_type("EPM",                 [](){ return std::make_unique<EPM>(); });
        reg.register_type("MotorPlanner",        [](){ return std::make_unique<MotorPlanner>(); });
        reg.register_type("LateralVoter",        [](){ return std::make_unique<LateralVoter>(); });
        reg.register_type("HomeostaticDrive",    [](){ return std::make_unique<HomeostaticDrive>(); });
        reg.register_type("ActionDecoder",       [](){ return std::make_unique<ActionDecoder>(); });
        reg.register_type("DescendingPredictor", [](){ return std::make_unique<DescendingPredictor>(); });
        reg.register_type("SequenceGNG",         [](){ return std::make_unique<SequenceGNG>(); });
        reg.register_type("GNGRollout",          [](){ return std::make_unique<GNGRollout>(); });
        reg.register_type("MotorRepertoire",     [](){ return std::make_unique<MotorRepertoire>(); });
        reg.register_type("HomeokineticExploration",
                                                 [](){ return std::make_unique<HomeokineticExploration>(); });
        reg.register_type("Premotor",            [](){ return std::make_unique<Premotor>(); });
        // Premotor active-inference upgrade — coexists with Premotor under
        // backward-compat directive (no edits to existing modules).  All
        // EFE gains default 0 → bit-identical to Premotor on identity-check
        // configs; new behaviour only fires when the new params are set.
        reg.register_type("PremotorAI",          [](){ return std::make_unique<PremotorAI>(); });
        reg.register_type("ActionGate",          [](){ return std::make_unique<ActionGate>(); });
        // Phase 6.6.D — reflex-as-module primitives
        reg.register_type("WhiskerAversionReflex",
                                                 [](){ return std::make_unique<WhiskerAversionReflex>(); });
        reg.register_type("DualEMADetector",     [](){ return std::make_unique<DualEMADetector>(); });
        reg.register_type("AdaptiveThresholdTracker",
                                                 [](){ return std::make_unique<AdaptiveThresholdTracker>(); });
        reg.register_type("StuckEscapeReflex",   [](){ return std::make_unique<StuckEscapeReflex>(); });
        reg.register_type("WhiskerSteerReflex",  [](){ return std::make_unique<WhiskerSteerReflex>(); });
        reg.register_type("ScentGateReflex",     [](){ return std::make_unique<ScentGateReflex>(); });
        reg.register_type("ForwardDriveReflex",  [](){ return std::make_unique<ForwardDriveReflex>(); });
        // Phase 6.6.E — shared embedding cache for predicted_pathway lookups.
        reg.register_type("EmbeddingRegistry",   [](){ return std::make_unique<EmbeddingRegistry>(); });
        // Phase 6.6.F — brain↔reflex crossfade primitive.
        reg.register_type("MotorFader",          [](){ return std::make_unique<MotorFader>(); });
        // 2026-06-19 — multichannel mixer → bus-compressor for the motor
        // influencer population (per-source faders, tanh masking/release).
        reg.register_type("MotorBus",            [](){ return std::make_unique<MotorBus>(); });
        // Phase 6.6.G — α-computation primitive (split out of MotorFader).
        reg.register_type("FaderController",     [](){ return std::make_unique<FaderController>(); });
        // Phase 6.6.G — consolidated Cell-environment reflex state machine.
        reg.register_type("CellReflex",          [](){ return std::make_unique<CellReflex>(); });
        reg.register_type("ChemotaxisAI",        [](){ return std::make_unique<ChemotaxisAI>(); });
        reg.register_type("HeadingController",    [](){ return std::make_unique<HeadingController>(); });
        reg.register_type("GoalBelief",           [](){ return std::make_unique<GoalBelief>(); });
        reg.register_type("HeadingPlanner",       [](){ return std::make_unique<HeadingPlanner>(); });
        reg.register_type("HeadingProbe",         [](){ return std::make_unique<HeadingProbe>(); });
        reg.register_type("MotivationGate",       [](){ return std::make_unique<MotivationGate>(); });
        reg.register_type("BearingEstimator",     [](){ return std::make_unique<BearingEstimator>(); });
        reg.register_type("VisualBearing",        [](){ return std::make_unique<VisualBearing>(); });
        reg.register_type("BearingFusion",        [](){ return std::make_unique<BearingFusion>(); });
        reg.register_type("ScentHomingLearner",   [](){ return std::make_unique<ScentHomingLearner>(); });
        reg.register_type("SaccadeReflex",         [](){ return std::make_unique<SaccadeReflex>(); });
        reg.register_type("CylinderBuilder",       [](){ return std::make_unique<CylinderBuilder>(); });
        reg.register_type("PlaceVectorBuilder",    [](){ return std::make_unique<PlaceVectorBuilder>(); });   // Cell round 2, lever A5
        reg.register_type("LoopCompetence",        [](){ return std::make_unique<LoopCompetence>(); });       // Cell round 4, register O21
        reg.register_type("LookLoop",              [](){ return std::make_unique<LookLoop>(); });             // the duck: the stop-and-look as a loop (§17.112)
        reg.register_type("ThingBelief",           [](){ return std::make_unique<ThingBelief>(); });          // the duck: what the targeted thing is doing (§17.113)
        reg.register_type("StalkLoop",             [](){ return std::make_unique<StalkLoop>(); });            // the duck: the hunter's ambush (§17.113)
        reg.register_type("TofAvoidLoop",          [](){ return std::make_unique<TofAvoidLoop>(); });         // duck §17.6: avoidance as a loop with a bearing
        reg.register_type("ProxMemory",            [](){ return std::make_unique<ProxMemory>(); });           // picrawler S3: the duck's proximity slots from a single beam + odom
        reg.register_type("TouchMemory",           [](){ return std::make_unique<TouchMemory>(); });          // picrawler palpation (2026-11-01): the cloud of touches from the toes' FK, an instrument
        reg.register_type("EncounterFeatures",     [](){ return std::make_unique<EncounterFeatures>(); });
        reg.register_type("Tof8Range",             [](){ return std::make_unique<Tof8Range>(); });
        reg.register_type("TerrainMemory",         [](){ return std::make_unique<TerrainMemory>(); });
        reg.register_type("FootholdShaper",        [](){ return std::make_unique<FootholdShaper>(); });       // the careful stepper's first policy: per-leg swing targets from the prediction (2026-11-07)        // the terrain's heights from the field and the toes, and the foothold prediction (2026-11-07)            // the 8x8 field -> the nearest feature ahead, the sonar's contract (2026-11-05)    // palpation stage 1 (2026-11-02): one vector per touch, the encounter vocabulary\'s input
        reg.register_type("SupportModel",          [](){ return std::make_unique<SupportModel>(); });         // the careful stepper's pose evaluator: bearing toes, load shares, the support and lift margins (2026-11-08)
        reg.register_type("ConstantSource",        [](){ return std::make_unique<ConstantSource>(); });       // a SCAFFOLD: a fixed vector on a topic, in a tick window, to drive a handle on the bench (2026-11-08)
        reg.register_type("PoseSequencer",         [](){ return std::make_unique<PoseSequencer>(); });        // the careful stepper's sequencer: a statically supported crawl, one pose at a time (2026-11-08)
        reg.register_type("BearingToIntent",       [](){ return std::make_unique<BearingToIntent>(); });      // picrawler S3: a loop's bearing -> goal bearing + speed, holding a reference when silent
        reg.register_type("StuckSense",            [](){ return std::make_unique<StuckSense>(); });           // picrawler S3 lever 2: the range beam as re-afference against the stride's efference
        reg.register_type("AheadFeatures",         [](){ return std::make_unique<AheadFeatures>(); });        // learned stepper 9.7: the ground ahead of the front toes, conditioned for an EPM (2026-11-20)
        reg.register_type("AheadField",            [](){ return std::make_unique<AheadField>(); });           // learned stepper 9.7: the ground-ahead grid straight from the field, against the front toes (2026-11-20)
        reg.register_type("WalkerCompetence",      [](){ return std::make_unique<WalkerCompetence>(); });     // learned stepper 9.6: one walker's progress report, graded while it holds the legs (2026-11-19)
        reg.register_type("WalkerOutage",          [](){ return std::make_unique<WalkerOutage>(); });         // learned stepper 9.10: the supply's outages per walker, the brownout veto (2026-11-20)
        reg.register_type("WalkerSelect",          [](){ return std::make_unique<WalkerSelect>(); });         // learned stepper 9.6: the walker selection, in shadow (2026-11-19)
        reg.register_type("LoadPhaseGait",         [](){ return std::make_unique<LoadPhaseGait>(); });        // picrawler gait audit 2026-10-12: a per-leg phase the leg's own load holds (Tegotae)
        reg.register_type("StuckEscape",           [](){ return std::make_unique<StuckEscape>(); });          // picrawler S3 lever 2: confirmed stuck -> back, turn to the freest sector, refract
        reg.register_type("BearingSeekLoop",       [](){ return std::make_unique<BearingSeekLoop>(); });      // duck things phase T2: seeking a thing seen only at stops
        reg.register_type("SkillOutcomeLoop",      [](){ return std::make_unique<SkillOutcomeLoop>(); });     // duck things phase: learning what a kick does (O54)
        // 2026-06 — passive place-recorder (replaces saccade+cylinder mapping):
        // every record_every ticks publishes a column = view-feature + heading + IMU.
        reg.register_type("ColumnBuilder",         [](){ return std::make_unique<ColumnBuilder>(); });
        reg.register_type("PlaceGraphPlanner",     [](){ return std::make_unique<PlaceGraphPlanner>(); });
        // 2026-07-03 — Cell task #33: the third policy. PlayLoop = "PlaceGraphPlanner
        // minus traverse" — GROWS the shared place-map by ascending novelty→frontier
        // (run-and-tumble beyond the mapped graph) instead of routing to remembered food.
        reg.register_type("PlayLoop",              [](){ return std::make_unique<PlayLoop>(); });
        // 2026-09-13 — the microduck's sweep cloud, with a cache keyed by the map's own place.
        // A small object is sub-pixel in one ToF cast and tens of points in a gaze sweep
        // (design doc §17.28), so this is the level at which one exists; an EPM on its output
        // earns the vocabulary.  Default-off: no input_topic, no accumulation, no publish.
        reg.register_type("CloudMap",              [](){ return std::make_unique<CloudMap>(); });
        // 2026-10-02 — the always-on motion loop's sensor: a return where a ray was just seen to pass (the chase push).
        reg.register_type("MotionField",           [](){ return std::make_unique<MotionField>(); });
        reg.register_type("RunTumbleNav",          [](){ return std::make_unique<RunTumbleNav>(); });
        reg.register_type("RunTumbleNavV2",        [](){ return std::make_unique<RunTumbleNavV2>(); });
        reg.register_type("VisualHomingNav",       [](){ return std::make_unique<VisualHomingNav>(); });
        reg.register_type("PlaceNav",              [](){ return std::make_unique<PlaceNav>(); });
        // 2026-06-29 — Cell L2 EFE arbiter: active-inference policy selection over the
        // two competent nav loops (klino CLOSER vs planner SEARCHER). Whitened EFE-value
        // race + winner-take-all gain (1/0) into the MotorBus → mutes the loser's channel
        // (mix AND authority → its advance learning pauses).
        reg.register_type("EFEArbiter",            [](){ return std::make_unique<EFEArbiter>(); });
        reg.register_type("GradientEPM",           [](){ return std::make_unique<GradientEPM>(); });
        reg.register_type("Klinotaxis",            [](){ return std::make_unique<Klinotaxis>(); });
        reg.register_type("ScentCompass",        [](){ return std::make_unique<ScentCompass>(); });
        reg.register_type("SensorBundle",        [](){ return std::make_unique<SensorBundle>(); });
        // Phase v5.2 — sensor / motor downsampler for multi-rate brain.
        reg.register_type("KeyframeAverager",    [](){ return std::make_unique<KeyframeAverager>(); });
        // 2026-10-24 — the EPM's decoder (generator_and_belief_filter.md §3.1, stage G1): instrument.
        reg.register_type("Generator",           [](){ return std::make_unique<Generator>(); });
        reg.register_type("LiftDescent",         [](){ return std::make_unique<LiftDescent>(); });
        reg.register_type("GaitErrors",          [](){ return std::make_unique<GaitErrors>(); });
        // 2026-10-24 — predict-then-correct over an EPM's nodes (generator_and_belief_filter.md §3.2, G2): instrument.
        reg.register_type("BeliefFilter",        [](){ return std::make_unique<BeliefFilter>(); });
        reg.register_type("PendulumCartSense",   [](){ return std::make_unique<PendulumCartSense>(); });        // pendulum cart bench, 2026-12-11
        reg.register_type("PendulumCartBrain",   [](){ return std::make_unique<PendulumCartBrainModule>(); });
        reg.register_type("PendulumCartMeta",    [](){ return std::make_unique<PendulumCartMeta>(); });           // stage P7 instruments, 2026-12-14
        reg.register_type("PendulumCartReachByNode", [](){ return std::make_unique<PendulumCartReachByNode>(); });
        reg.register_type("PendulumCartEpisode", [](){ return std::make_unique<PendulumCartEpisode>(); });
        reg.register_type("ActionGenerator",     [](){ return std::make_unique<ActionGenerator>(); });             // generator note G3/G4; pendulum cart stage M2, 2026-12-18
        reg.register_type("PosteriorSelector",   [](){ return std::make_unique<PosteriorSelector>(); });
        reg.register_type("StanceFeatures",      [](){ return std::make_unique<StanceFeatures>(); });   // the careful stepper's stance, conditioned, for a stance EPM (learned stepper Phase 3, 2026-11-15)
        reg.register_type("StepPath",            [](){ return std::make_unique<StepPath>(); });   // each step's path through the stance vocabulary, for a slow EPM (2026-11-29)
        reg.register_type("StepSensitivity",     [](){ return std::make_unique<StepSensitivity>(); });   // does a step still change anything: homeokinetic boredom at the step level, instrument (2026-11-29)
        // 2026-10-24 — several topics summarised over a window as one vector (G3 gait-context input).
        reg.register_type("FeatureWindow",       [](){ return std::make_unique<FeatureWindow>(); });
        // 2026-06-05 Phase H1 V7 — peak-deviation companion to KeyframeAverager.
        // Same window+input contract but publishes (max - mean) per dim, surfacing
        // transients the averager smooths away (Joseph's "purple-mountain-swings-past"
        // bursts). LGMD ON-cell / predictive-error neuron analog.
        reg.register_type("KeyframePeakDetector",[](){ return std::make_unique<KeyframePeakDetector>(); });
        // Phase 6.9 Stage A — "boredom of being stuck" distress combiner.
        // Reads the slow meta-EPM stack (TLE onset + staleness + model-free
        // pooled-state freeze), suppressed by rising dopamine, → cognition.boredom.
        reg.register_type("DistressDrive",       [](){ return std::make_unique<DistressDrive>(); });
        // Phase v5.3.C — N-event AND primitive for compound reward gating.
        reg.register_type("EventConjunction",    [](){ return std::make_unique<EventConjunction>(); });
        // Phase v5.3.D — surprise-spike chunk-abort gate.
        reg.register_type("ChunkAbortGate",      [](){ return std::make_unique<ChunkAbortGate>(); });
        // Phase v5.3.F — outcome-driven chunk-abort gate (counterpart to D).
        reg.register_type("ChunkOutcomeGate",    [](){ return std::make_unique<ChunkOutcomeGate>(); });
        // Phase v5.4.A — reward-triggered episodic chunk crystallisation.
        reg.register_type("EpisodicCapture",     [](){ return std::make_unique<EpisodicCapture>(); });
        // v6.0.e — Playful Machine principle #4: predictive model degradation.
        reg.register_type("StaleConfidenceDecay",[](){ return std::make_unique<StaleConfidenceDecay>(); });
        // Phase 7.2-EPM — joins per-joint ActionOut with bundled proprio
        // for sensorimotor per-joint EPM consumption.
        reg.register_type("JointSensorimotorBridge",
                                                 [](){ return std::make_unique<JointSensorimotorBridge>(); });
        // Phase 7.2-EPM — N-channel PolicyToken packer for multi-joint chunks.
        reg.register_type("PolicyChannelAggregator",
                                                 [](){ return std::make_unique<PolicyChannelAggregator>(); });
        // Phase 7.x — biology-inspired spinal CPG: rhythmic accel bias
        // summed onto Premotor brain commands per joint.
        reg.register_type("CPGOscillator",       [](){ return std::make_unique<CPGOscillator>(); });
        // 2026-06-12 — Motor-EPM: homeokinetic per-leg sensorimotor controller
        // (forward self-model + controller, learns by descending the motor TLE;
        // no reward).  docs/plans-and-designs/motor_epm_homeokinetic_plan.md
        reg.register_type("MotorEPM",            [](){ return std::make_unique<MotorEPM>(); });
        // STAGE 0: a mechanical copy of MotorEPM.  Must stay byte-identical to it until
        // moduledif.py passes; see docs/plans-and-designs/motor_epm_v2_plan.md.
        reg.register_type("MotorEPMv2",          [](){ return std::make_unique<MotorEPMv2>(); });
        reg.register_type("PosturalPrior",       [](){ return std::make_unique<PosturalPrior>(); });
        reg.register_type("KeyframeGait",        [](){ return std::make_unique<KeyframeGait>(); });
        reg.register_type("BodyRhythmTracker",   [](){ return std::make_unique<BodyRhythmTracker>(); });
        // Phase 7.9 — closed-loop adaptive timer.  Per-leg touchdown
        // detection + period EMA + prediction.  Reward-gated Hebbian on
        // per-(premotor, phase_bin, intent) bias table.  Output is
        // pre-softmax logit bias for the Premotors of each leg.
        reg.register_type("SynergyTimer",        [](){ return std::make_unique<SynergyTimer>(); });
        // Phase 7.11 — Cruse-rules inter-leg coordinator.  Rule 1: rear-leg
        // Premotors get pre-softmax bias toward stance when their anatomical
        // anterior is in swing.  Adaptive magnitude via per-Premotor
        // violation_ema — fades silently when brain is naturally compliant.
        reg.register_type("CruseCoordinator",    [](){ return std::make_unique<CruseCoordinator>(); });
        // Phase 8 A2 — temporal gait-option selector.  Graded REINFORCE over a
        // library of multi-tick posture sequences (gaits); credits each gait by
        // the return accrued over its execution window.  The action-vocabulary
        // fix for A1's flat-landscape failure-to-converge.
        reg.register_type("GaitSelector",        [](){ return std::make_unique<GaitSelector>(); });
        // PART IV (2026-08-17) — lifetime (1+1)-ES over a declared consumer gain
        // vector (MotorEPMv2's high-value sliders), intrinsic viability+flow
        // criterion, interleaved incumbent re-evaluation.  mutation_sigma 0 =
        // silent observer = byte-identical.  Charter:
        // docs/plans-and-designs/adaptive_gains_substrate_plan.md
        reg.register_type("GainEvolver",         [](){ return std::make_unique<GainEvolver>(); });
    }
    return reg;
}

void ModuleRegistry::register_type(std::string_view type_name, Factory factory) {
    factories_[std::string(type_name)] = std::move(factory);
}

ModulePtr ModuleRegistry::create(std::string_view type_name) const {
    auto it = factories_.find(std::string(type_name));
    if (it == factories_.end())
        throw std::invalid_argument("ModuleRegistry: unknown type '"
                                     + std::string(type_name) + "'");
    return it->second();
}

std::vector<std::string> ModuleRegistry::registered_types() const {
    std::vector<std::string> out;
    out.reserve(factories_.size());
    for (auto const& [name, _] : factories_) out.push_back(name);
    return out;
}

} // namespace ogma
