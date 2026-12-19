"""Per-module inspector widgets.

Dispatch table maps the C++ module type_name string (as returned by the
control server's `list_modules` verb) to a widget class.  Add a new
module type by importing its widget here and adding a row.
"""
from typing import Type

from PyQt6.QtWidgets import QWidget

from ._description_panel import wrap_with_description
from .raw_payload     import RawPayloadView
from .epm_canvas       import EpmCanvas
from .epm_inspector    import EpmInspector
from .neuro_inspector  import NeuroInspector
from .drive_inspector  import DriveInspector
from .fader_inspector  import FaderInspector
from .voter_inspector    import VoterInspector
from .premotor_inspector import PremotorInspector
from .reflex_inspector   import ReflexInspector
from .seqgng_inspector   import SeqGNGInspector
from .cpg_inspector      import CPGInspector
from .cruse_inspector    import CruseInspector
from .scent_compass_inspector import ScentCompassInspector
from .motor_epm_inspector     import MotorEpmInspector
from .action_plan_inspector   import ActionPlanInspector
from .motor_bus_inspector     import MotorBusInspector
from .heading_controller_inspector import HeadingControllerInspector
from .place_graph_inspector        import PlaceGraphInspector
from .place_nav_inspector          import PlaceNavInspector
from .play_loop_inspector          import PlayLoopInspector
from .klino_inspector              import KlinotaxisInspector
from .run_tumble_inspector         import RunTumbleInspector
from .run_tumble_v2_inspector      import RunTumbleV2Inspector
from .cylinder_inspector           import CylinderInspector
from .efe_arbiter_inspector        import EFEArbiterInspector
from .vision_bearing_inspector     import VisualBearingInspector
from .vision_homing_inspector      import VisualHomingInspector
from .piano_roll_inspector         import PianoRollInspector
from .gain_evolver_inspector       import GainEvolverInspector
from .cloud_map_inspector          import CloudMapInspector
from .bearing_seek_inspector       import BearingSeekInspector
from .skill_outcome_inspector      import SkillOutcomeInspector
from .loop_competence_inspector    import LoopCompetenceInspector
from .joint_bridge_inspector       import JointBridgeInspector
from .motor_epm_v2_inspector       import MotorEpmV2Inspector
from .motion_field_inspector       import MotionFieldInspector
from .belief_filter_inspector      import BeliefFilterInspector
from .pendulum_cart_brain_inspector import PendulumCartBrainInspector
from .pendulum_cart_meta_inspector import PendulumCartMetaInspector, PendulumCartReachByNodeInspector
from .action_generator_inspector import ActionGeneratorInspector, PosteriorSelectorInspector
from .look_loop_inspector          import LookLoopInspector
from .stalk_loop_inspector         import StalkLoopInspector
from .thing_belief_inspector       import ThingBeliefInspector


WIDGET_REGISTRY: dict[str, Type[QWidget]] = {
    "EPM":                  EpmInspector,
    "NeurochemState":       NeuroInspector,
    "HomeostaticDrive":     DriveInspector,
    "FaderController":      FaderInspector,
    "LateralVoter":         VoterInspector,
    "Premotor":             PremotorInspector,
    "SequenceGNG":          SeqGNGInspector,
    "CPGOscillator":        CPGInspector,
    "CruseCoordinator":     CruseInspector,
    # The Cell's opaque cognitive trio (2026-06-19) — perception bearing,
    # homeokinetic self-model, and the coxswain's plan.
    "ScentCompass":         ScentCompassInspector,
    "MotorEPM":             MotorEpmInspector,
    # MotorEPMv2 began as a byte-identical copy of MotorEPM (the differ gate) and
    # still emits the same FLAT diag_snapshot keys — motor_tle, fwd_v, fwd_progress_ema,
    # commit_prec, gait_coherence, ... — so it reuses the same dashboard rather than
    # forking one.  Without this line a v2 module shows NO panel at all, which is why
    # the picrawler's fwd_v went unreadable the moment the stack moved to v2.
    # 2026-10-02: v2 opens on the SELF-MODEL tab (A, the state against its prior targets, the output) -- what the
    # duck's walker and head brains act through -- with the gait dashboard above as the second tab (a legged body
    # opens on that one).
    "MotorEPMv2":           MotorEpmV2Inspector,
    "ActionDecoder":        ActionPlanInspector,
    "MotorBus":             MotorBusInspector,
    "HeadingController":    HeadingControllerInspector,
    "PlaceGraphPlanner":    PlaceGraphInspector,
    # The planner reframed (2026-07-09) — place/region NAVIGATOR + loose honest food tag.
    "PlaceNav":             PlaceNavInspector,
    # The Cell's third policy (task #33) — GROW the shared map (epistemic play):
    # mirrors the planner dashboard with novelty-field + CLIMB↔WANDER semantics.
    "PlayLoop":             PlayLoopInspector,
    "Klinotaxis":           KlinotaxisInspector,
    # The maze klino (run-and-tumble) + place-code panorama builder (2026-06-29).
    "RunTumbleNav":         RunTumbleInspector,
    # The clean-room KF-ladder taxis (2026-07-08) — reuses the run-tumble panels + a KF readout.
    "RunTumbleNavV2":       RunTumbleV2Inspector,
    "CylinderBuilder":      CylinderInspector,
    # The Cell's L2 active-inference policy selector (2026-06-29) — the value race +
    # winner-take-all gain faders (klino CLOSER vs planner SEARCHER).
    "EFEArbiter":           EFEArbiterInspector,
    # The Cell's 4th loop — scent-independent visual food channel (2026-07-11):
    # VisualBearing (food-pixel bearing) → VisualHomingNav (close on a SEEN source).
    # Food is FOV-gated so both read 0 until food is in view (status banners make that legible).
    "VisualBearing":        VisualBearingInspector,
    "VisualHomingNav":      VisualHomingInspector,
    # PART III (2026-08-11) — the motor piano roll: the planner's probability cone
    # decoded to per-joint timelines, with the EARNED authority horizon drawn as
    # a gold line (verified cone accuracy vs the persistence baseline, per depth).
    "MotorPlanner":         PianoRollInspector,
    # PART IV (2026-08-17) — the lifetime (1+1)-ES over the gain vector: the
    # bounded-range rack (where each gain sits NOW, incumbent vs candidate),
    # the normalized trajectory, the criterion J, and the weighted term
    # breakdown that shows whether a term is dead.
    "GainEvolver":          GainEvolverInspector,
    # THE DUCK (2026-10-02): the ToF cloud and its things, the seek loop and its chase, what each intent does to each
    # kind, each loop's competence, and the sensorimotor vector a motor brain sees.
    "CloudMap":             CloudMapInspector,
    "BearingSeekLoop":      BearingSeekInspector,
    "SkillOutcomeLoop":     SkillOutcomeInspector,
    "LoopCompetence":       LoopCompetenceInspector,
    "MotionField":          MotionFieldInspector,
    # The duck's chase and stop loops (design doc §17.112-17.113): the look, the ambush, the target's presence.
    "LookLoop":             LookLoopInspector,
    "StalkLoop":            StalkLoopInspector,
    "ThingBelief":          ThingBeliefInspector,
    "JointSensorimotorBridge": JointBridgeInspector,
    # THE PENDULUM CART and the Bayes elements (2026-12-11): the belief over an EPM's nodes (any BeliefFilter; the
    # belief view needs the module's diag_detail), the bench's stage P4 brain (its rules as beliefs over their weights,
    # the plan it chose), and the sensing stage on the generic readout.
    "BeliefFilter":         BeliefFilterInspector,
    "PendulumCartBrain":    PendulumCartBrainInspector,
    "PendulumCartMeta":     PendulumCartMetaInspector,
    "PendulumCartReachByNode": PendulumCartReachByNodeInspector,
    "PendulumCartEpisode":  ReflexInspector,
    "PendulumCartSense":    ReflexInspector,
    # The meta loop's two generic modules (2026-12-18): a model of what each setting of a handle does to its outcomes,
    # and the selection that draws a hypothesis from it and moves the setting.
    "ActionGenerator":      ActionGeneratorInspector,
    "PosteriorSelector":    PosteriorSelectorInspector,
    # Generic reflex / detector widget — auto-discovers fields from the
    # snapshot, so one ReflexInspector suffices for every reflex type
    # without per-type bespoke panels.
    "CellReflex":           ReflexInspector,
    "WhiskerSteerReflex":   ReflexInspector,
    "WhiskerAversionReflex":ReflexInspector,
    "ScentGateReflex":      ReflexInspector,
    "StuckEscapeReflex":    ReflexInspector,
    "ForwardDriveReflex":   ReflexInspector,
    "DualEMADetector":      ReflexInspector,
    "AdaptiveThresholdTracker": ReflexInspector,
    "MotorFader":           ReflexInspector,
    "ActionGate":           ReflexInspector,
}

DEFAULT_WIDGET: Type[QWidget] = RawPayloadView


def widget_for(module_type: str) -> Type[QWidget]:
    return WIDGET_REGISTRY.get(module_type, DEFAULT_WIDGET)
