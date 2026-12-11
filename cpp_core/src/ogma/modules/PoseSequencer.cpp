#include "ogma/modules/PoseSequencer.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <typeindex>
#include <variant>

namespace ogma {
namespace {
template <typename Fn> void apply_param(ParamMap const& params, std::string const& key, Fn&& fn) {
    auto it = params.find(key); if (it != params.end()) fn(it->second);
}
double get_double(ParamValue const& v, std::string const& k) {
    if (auto p = std::get_if<double>(&v))  return *p;
    if (auto p = std::get_if<int64_t>(&v)) return double(*p);
    throw std::invalid_argument("PoseSequencer: param '" + k + "' must be numeric");
}
std::string get_string(ParamValue const& v, std::string const& k) {
    if (auto p = std::get_if<std::string>(&v)) return *p;
    throw std::invalid_argument("PoseSequencer: param '" + k + "' must be a string");
}
using body::Vec3f;
const char* phase_name(PoseSequencer::Phase p) {
    switch (p) { case PoseSequencer::Phase::Idle: return "idle"; case PoseSequencer::Phase::Shift: return "shift"; case PoseSequencer::Phase::Lift: return "lift";
                 case PoseSequencer::Phase::Swing: return "swing"; case PoseSequencer::Phase::Lower: return "lower"; case PoseSequencer::Phase::Settle: return "settle"; case PoseSequencer::Phase::Return: return "return"; }
    return "?";
}
} // namespace

PoseSequencer::PoseSequencer()
    : executor_(in_, floor_, book_, kin_, rng_), planner_(in_, floor_, book_, kin_, rng_, executor_) {
    executor_.intent_hook_ = [this] {   // the planner's intent, its planned landing offset by the learned layer when that is on
        const stepper::StepIntent in = planner_.decide();
        return offset_.on() ? offset_.decide(in, in_, floor_, planner_, executor_) : in;
    };
    executor_.relief_hook_ = [this](int stuck, double cx, double cz, int bearing, int& leg_out, Vec3f& land_out, double& margin_out) {
        return planner_.plan_relief(stuck, cx, cz, bearing, leg_out, land_out, margin_out); };
    executor_.order_ref_ = &planner_.order_;
}
PoseSequencer::~PoseSequencer() = default;
std::string_view PoseSequencer::type_name() const { return "PoseSequencer"; }

std::vector<TopicSpec> PoseSequencer::input_topics() const {
    std::vector<TopicSpec> v;
    for (auto const& t : {model_topic_, support_topic_, patch_topic_, feet_xz_topic_, feet_y_topic_, up_topic_, imu_topic_, contact_topic_, load_topic_, odom_in_topic_, current_topic_, sensitivity_topic_})
        if (!t.empty()) v.push_back(TopicSpec{t, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false});
    for (auto const& t : gait_action_topics_) if (!t.empty()) v.push_back(TopicSpec{t, std::type_index(typeid(ActionOut)), SubscriptionKind::Direct, false});
    if (!engage_topic_.empty()) v.push_back(TopicSpec{engage_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false});
    return v;
}
std::vector<TopicSpec> PoseSequencer::output_topics() const {
    std::vector<TopicSpec> v{ TopicSpec{output_topic_, std::type_index(typeid(ProprioToken))} };
    if (!odom_out_topic_.empty()) v.push_back(TopicSpec{odom_out_topic_, std::type_index(typeid(ProprioToken))});
    if (!outcome_topic_.empty()) v.push_back(TopicSpec{outcome_topic_, std::type_index(typeid(ProprioToken))});
    if (!touch_topic_.empty()) v.push_back(TopicSpec{touch_topic_, std::type_index(typeid(ProprioToken))});
    return v;
}

ParamSchema PoseSequencer::params_schema() const {
    return {
        {"model_topic",   ParamMutability::ConstructionOnly, "ProprioToken [116]: the body's leg model (reality.proprio.leg_model) -- the shared FK's anchors and the action-to-angle map.", ParamValue{std::string("reality.proprio.leg_model")}},
        {"support_topic", ParamMutability::ConstructionOnly, "ProprioToken: SupportModel's support.state (the per-leg lift margins decide when a leg may leave).", ParamValue{std::string("support.state")}},
        {"patch_topic",   ParamMutability::ConstructionOnly, "ProprioToken: TerrainMemory's patch (the ground under a toe and at its landing point).", ParamValue{std::string("terrain.patch")}},
        {"feet_xz_topic", ParamMutability::ConstructionOnly, "ProprioToken [x, z] x 4: the body's own toes (the FK check).", ParamValue{std::string("reality.proprio.feet_xz")}},
        {"feet_y_topic",  ParamMutability::ConstructionOnly, "ProprioToken [4]: the toes' gravity heights (the FK check).", ParamValue{std::string("reality.proprio.toe_y")}},
        {"up_topic",      ParamMutability::ConstructionOnly, "ProprioToken [3]: the body's gravity-up in the body frame.", ParamValue{std::string("reality.proprio.up_body")}},
        {"contact_topic", ParamMutability::ConstructionOnly, "ProprioToken [4]: the contact flags -- the sensor of a toe having landed.", ParamValue{std::string("reality.proprio.foot_contact")}},
        {"load_topic",    ParamMutability::ConstructionOnly, "ProprioToken [4]: the foot loads.", ParamValue{std::string("reality.proprio.foot_load")}},
        {"gait_action_topics", ParamMutability::ConstructionOnly, "The gait's 12 action topics (leg-major hip1, hip2, knee): the pose the sequencer starts from when it engages.", ParamValue{std::vector<std::string>{}}},
        {"output_topic",  ParamMutability::ConstructionOnly, "ProprioToken [engage, u x 12] for MotorEPMv2's pose_topic.", ParamValue{std::string("pose.targets")}},
        {"belly_topic",   ParamMutability::ConstructionOnly, "ProprioToken [m]: the belly clearance; the sequencer engages only with the body standing (>= engage_min_belly_m). \"\" = no check.", ParamValue{std::string("reality.proprio.belly_m")}},
        {"engage_min_belly_m", ParamMutability::HotMutable, "The belly clearance a standing body shows (m).", ParamValue{0.045}},
        {"engage_min_tick", ParamMutability::HotMutable, "No engage before this tick (the gait's warm-up).", ParamValue{int64_t{200}}},
        {"engage_min_contacts", ParamMutability::HotMutable, "Toes in contact needed at the moment of engaging.", ParamValue{int64_t{3}}},
        {"phase_max_ticks", ParamMutability::HotMutable, "A LIFT or SWING not arrived by then proceeds anyway (counted); 60 = 1.2 s.", ParamValue{int64_t{60}}},
        {"level_max_m",   ParamMutability::HotMutable, "The most the levelling moves any toe (m).", ParamValue{0.02}},
        {"level_gain",    ParamMutability::HotMutable, "The stance's levelling: the fraction of the geometric correction (the toe's height offset implied by the body's tilt) applied to each planted toe, low side deeper; 1 = the whole correction at once.", ParamValue{0.5}},
        {"stand_h_m",     ParamMutability::HotMutable, "The body's height above the planted toes' mean ground (m): planted toes are held there in the body frame.", ParamValue{0.085}},
        {"imu_topic",     ParamMutability::ConstructionOnly, "ProprioToken [ax, ay, az, gx, gy, gz] in the body frame (the body's imu6), for the backward surge of a hung toe. \"\" = none.", ParamValue{std::string("reality.proprio.imu6")}},
        {"hang_ticks",    ParamMutability::HotMutable, "A toe asked 2 cm up whose contact flag stays on this many ticks is caught (a riser's face): the body shifts back and lifts it again, higher and toward the hip; 0 = off.", ParamValue{int64_t{0}}},
        {"drag_back_m",   ParamMutability::HotMutable, "... or whose lift and swing move the body backward by this much, by the IMU's forward acceleration integrated (m); 0 = off (measured 2026-11-09: the integral's noise is 4 cm against a true 1 cm, correlation 0.03).", ParamValue{0.0}},
        {"free_back_m",   ParamMutability::HotMutable, "(unused since the second form; the body's shift back dragged it backward and it fell)", ParamValue{0.02}},
        {"free_extra_m",  ParamMutability::HotMutable, "... then lifts the toe this much higher ...", ParamValue{0.02}},
        {"free_retract_m", ParamMutability::HotMutable, "... after dragging the toe this far toward the hip along the ground, away from the face (twice on a second hang of the same leg).", ParamValue{0.02}},
        {"land_r_min_m",  ParamMutability::HotMutable, "A planned landing is kept at least this far from its hip (m); 0 = reach_min_m. A stance collapsed inward leaves no feasible body shift.", ParamValue{0.0}},
        {"plan_next_first", ParamMutability::HotMutable, "1 = in the pose search a landing that leaves the next leg liftable ranks above every landing that does not (the advance chooses among those); 0 = off.", ParamValue{0.0}},
        {"escape",        ParamMutability::HotMutable, "THE ESCAPE (2026-11-25): 1 = when a substitute leg steps because the wave's leg was refused and none of its landings would leave the wave's leg liftable, it lands where it leaves the best OTHER leg liftable, if any does (the support deadlock: the free leg landing in place while the rest are refused). 0 = off (byte-identical).", ParamValue{0.0}},
        {"escape_model",  ParamMutability::HotMutable, "THE ESCAPE'S MODEL (2026-11-25): with escape on, each leg the escape could free is judged in its lookahead with escape_model x the support model's bias for that leg (as plan_model_margin lowers the margin of the leg the search lifts), so it frees a leg the next decision will not refuse. 0 = off (the geometry alone).", ParamValue{0.0}},
        {"explore",       ParamMutability::HotMutable, "STAGE 1, HYPOTHESES FROM THE PLANNER'S OWN REFUSALS (2026-11-30): 1 = a leg refused for margin on explore_after consecutive decisions (while the step sensitivity says the steps change nothing, when it is wired) opens an episode: its own lift may use a body shift out to explore_shift_m, and while it is refused the free leg lands where the planner predicts the refused leg gains the most margin (after that landing or after the best second one), each hypothesis tried once per episode and its prediction checked. 0 = off (byte-identical).", ParamValue{0.0}},
        {"explore_after", ParamMutability::HotMutable, "... consecutive decisions a leg is refused for margin before its episode opens.", ParamValue{int64_t{4}}},
        {"explore_shift_m", ParamMutability::HotMutable, "... the refused leg's body-shift search reaches this far (m) in its episode (the ordinary search: plan_shift_m / plan_shift_fwd_m).", ParamValue{0.06}},
        {"explore_land_m", ParamMutability::HotMutable, "... the hypotheses' landings reach this far from the leg's neutral place (m), every landing still passing the ordinary landing checks.", ParamValue{0.06}},
        {"explore_bored", ParamMutability::HotMutable, "... 1 = an episode opens only while the step sensitivity reads bored (when sensitivity_topic is wired); 0 = the refusal streak alone.", ParamValue{1.0}},
        {"sensitivity_topic", ParamMutability::ConstructionOnly, "ProprioToken [boredom, bored, ...]: StepSensitivity's output, the gate of the explore episodes. \"\" = none (the gate is open).", ParamValue{std::string("")}},
        {"inner_room_w",  ParamMutability::HotMutable, "THE INNER ROOM (2026-11-25): among the body shifts that give the lifting leg its margin, the search's forward-first key gains inner_room_w x the smallest room a planted toe keeps to its inner reach (horizontal distance to its hip less reach_min_m), capped at inner_room_cap_m -- so the margin shift stops walking the opposite toe onto its inner limit before the limit binds. 0 = off (byte-identical).", ParamValue{0.0}},
        {"inner_room_cap_m", ParamMutability::HotMutable, "The room to the inner reach (m) beyond which the inner-room term buys nothing more.", ParamValue{0.02}},
        {"overdue",       ParamMutability::HotMutable, "1 = while the wave's leg (or an urgent leg) has no feasible step, substitute steps may not reduce its slack to full extension and their landings are ranked first by leaving it liftable; 0 = off.", ParamValue{0.0}},
        {"ext_urgent_m",  ParamMutability::HotMutable, "The planted leg with the least slack to full extension below this (m) is tried before the wave's leg, without consuming the wave's turn; 0 = off.", ParamValue{0.0}},
        {"ext_lifting",   ParamMutability::HotMutable, "The leg about to lift keeps this fraction of ext_margin_m as slack during the shift that buys its lift margin (its reach and sector stay exempt); 0 = off, 1 = the full margin (a rear toe at the margin could then never lift).", ParamValue{0.0}},
        {"ext_margin_m",  ParamMutability::HotMutable, "A body shift may not leave a planted toe less than this short of its leg's full extension (m, hip2 to toe at the toe's depth); 0 = off. The horizontal reach_max_m is a straight leg at the stance's depth.", ParamValue{0.0}},
        {"unloaded_shift_m", ParamMutability::HotMutable, "A planted toe that touches but carries less than unloaded_share of the weight for unloaded_ticks: before any leg lifts the body shifts this far toward it (m); 0 = off.", ParamValue{0.0}},
        {"unloaded_share", ParamMutability::HotMutable, "... the share below which a touching toe counts as unloaded ...", ParamValue{0.08}},
        {"unloaded_ticks", ParamMutability::HotMutable, "... for this many ticks in a row.", ParamValue{int64_t{50}}},
        {"unloaded_skips_min", ParamMutability::HotMutable, "The time rule fires only when the last search skipped at least this many legs as infeasible (the unloaded toe is blocking the others); 0 = always.", ParamValue{int64_t{2}}},
        {"unloaded_landings_min", ParamMutability::HotMutable, "The leg that just landed triggers the shift only after this many landings in a row that never bore weight (one is common and benign).", ParamValue{int64_t{2}}},
        {"clip_ticks",    ParamMutability::HotMutable, "A LIFT or SWING whose commanded toe has been more than unreach_tol_m from its target for this many ticks takes the part of the arc it reached and moves on; 0 = wait for the phase timeout.", ParamValue{int64_t{0}}},
        {"miss_reacquire", ParamMutability::HotMutable, "1 = a missed landing walks the leg to its neutral pose and makes its next attempt different (the landing perturbed, the lift lower, the leg penalised in the search by 1 cm of margin per miss); 0 = off.", ParamValue{0.0}},
        {"null_step_m",   ParamMutability::HotMutable, "With miss_reacquire: a landing within this of the toe's lift-off point is a null step and counts as a miss.", ParamValue{0.01}},
        {"miss_ticks",    ParamMutability::HotMutable, "With miss_reacquire: a lowering without ground gives up after this many ticks (0 = 4 x phase_max_ticks) or six retreats.", ParamValue{int64_t{0}}},
        {"front_drop_gain", ParamMutability::HotMutable, "The front toes are held this much shallower per radian of nose-up pitch beyond front_drop_deadband (m/rad): the front of the chassis comes down and the centre of mass forward; 0 = off.", ParamValue{0.0}},
        {"front_drop_max_m", ParamMutability::HotMutable, "... by at most this (m).", ParamValue{0.04}},
        {"front_drop_tau_ticks", ParamMutability::HotMutable, "The front drop follows its pitch-derived target through a first-order filter of this many ticks (1 = none); the loop through the body's pitch bobs the planted front legs when it is fast.", ParamValue{1.0}},
        {"front_drop_deadband", ParamMutability::HotMutable, "Nose-up pitch below this (rad) is left to the levelling.", ParamValue{0.05}},
        {"depth_max_m",   ParamMutability::HotMutable, "No toe is asked more than this far below the body (m): the leg's pole, where the knee hyperextends and locks, lies beyond it; 0 = off.", ParamValue{0.0}},
        {"free_form",     ParamMutability::HotMutable, "The freeing move for a hung toe: 2 = retract along the ground then lift higher (shipped 2026-11-09); 3 = unload it by the margin shift (free_margin_m more than a step needs), lift to full height first, free_extra_m higher, the top free_out_m outward, a second hang adding free_noise_m of random perturbation.", ParamValue{int64_t{2}}},
        {"free_margin_m", ParamMutability::HotMutable, "Form 3: the margin asked of the shift before a freeing lift, over margin_min_m + margin_extra_m (m).", ParamValue{0.015}},
        {"free_out_m",    ParamMutability::HotMutable, "Form 3: the lift's top this far outward from the body, per attempt (m).", ParamValue{0.02}},
        {"free_noise_m",  ParamMutability::HotMutable, "Form 3: the random perturbation of the arc's height and side on the second attempt (m, uniform +/-).", ParamValue{0.01}},
        {"face_gap_m",    ParamMutability::HotMutable, "Lever C: a planned landing with a rise of land_edge_m or more within this far ahead of it (a face) is penalised; 0 = off.", ParamValue{0.0}},
        {"face_penalty_m", ParamMutability::HotMutable, "... by this much of the landing's score (m of margin).", ParamValue{0.02}},
        {"ik_multistart", ParamMutability::HotMutable, "1 = a leg the single-seed IK leaves more than 2 x ik_tol_m from its target is re-solved from seeds covering the leg's branches (neutral, femur down / up, knee folded / extended) and the best within the joint ranges is taken; 0 = off (byte-identical).", ParamValue{0.0}},
        {"ik_knee_guard", ParamMutability::HotMutable, "THE KNEE GUARD: 1 = a solve that leaves a knee past straight (hyperextended) is discarded -- the leg is reset to the pose it had before the solve, its knee turned to the bent side, and solved again with the knee held there; 0 = off (byte-identical). A straight leg is the solver's singularity, and past it the solver finds a pose on the target that the body does not take.", ParamValue{0.0}},
        {"ik_switch_m",   ParamMutability::HotMutable, "A branch from another seed is taken only when it beats the current solution's residual by this (m).", ParamValue{0.005}},
        // PRUNE-P1 (learned stepper Phase 1, 2026-11-14; operator: keep until the cleanup pass, then delete and check byte identity): the two re-seed params.
        {"ik_reseed_ticks", ParamMutability::HotMutable, "A leg whose IK sits at a joint stop with its toe more than 2 x unreach_tol_m from its target for this many ticks is walked back to the neutral standing pose and re-solved (the wrong branch: a femur folded up for a target below); 0 = off.", ParamValue{int64_t{0}}},
        {"ik_reseed_rate_rad", ParamMutability::HotMutable, "The re-seed walks the joints toward the neutral pose at this much per tick (rad); the IK's step cap flipped the body when a planted leg snapped.", ParamValue{0.04}},
        {"crouch_max_m",  ParamMutability::HotMutable, "A lowering toe at its downward reach without ground brings the body down: the planted legs fold by up to this (m); 0 = off.", ParamValue{0.0}},
        {"crouch_v_mps",  ParamMutability::HotMutable, "... at this rate while the deficit lasts ...", ParamValue{0.03}},
        {"crouch_relax_v_mps", ParamMutability::HotMutable, "... and rise back at this rate while every toe bears.", ParamValue{0.005}},
        {"elev_source",   ParamMutability::HotMutable, "\"patch\" = each planted toe's elevation from the terrain memory under its place (EMA, deadband); \"landed\" = the body-frame height its command had when it met the ground (the toe stands where it landed; the body parallel to the toes' plane). Both bounded by elev_max_m (0 = off).", ParamValue{std::string("patch")}},
        {"elev_max_m",    ParamMutability::HotMutable, "The most a planted toe may be held above or below the others' mean from the terrain patch's elevation (a riser); 0 = the stance ignores the patch (the default until the memory's frame is the sequencer's own: the patch held toes off the floor, 2026-11-08).", ParamValue{0.0}},
        {"reach_max_m",   ParamMutability::HotMutable, "A toe target is kept within this horizontal distance of the leg's hip (the full leg reaches ~0.143 at the standing height).", ParamValue{0.14}},
        {"bear_tau_ticks", ParamMutability::HotMutable, "The leaky estimate of each toe's bearing from the contact flag (ticks); the lift-off transient on the other legs does not reach the sequence.", ParamValue{8.0}},
        {"bear_on",       ParamMutability::HotMutable, "The estimate above which a toe bears ...", ParamValue{0.6}},
        {"bear_off",      ParamMutability::HotMutable, "... and below which it no longer does (hysteresis).", ParamValue{0.3}},
        {"touch_ticks",   ParamMutability::HotMutable, "A landing needs the raw flag on this many ticks in a row.", ParamValue{int64_t{3}}},
        {"touch_load",    ParamMutability::HotMutable, "... and, with a load topic, at least this fraction of the body's weight (0 = the flag alone; 0.05 missed landings whose toe had touched but not yet taken weight).", ParamValue{0.0}},
        {"creep_v_mps",   ParamMutability::HotMutable, "A planted toe without contact creeps down at this rate until it bears.", ParamValue{0.02}},
        {"creep_load_min", ParamMutability::HotMutable, "With a load topic: a planted toe creeps down while its FSR share of the weight is below this (a toe touching but unloaded on an over-determined stance); 0 = the contact flag decides (byte-identical).", ParamValue{0.0}},
        {"creep_load_relax", ParamMutability::HotMutable, "... and relaxes back only while its share is above this.", ParamValue{0.2}},
        {"creep_max_m",   ParamMutability::HotMutable, "... by at most this (m).", ParamValue{0.02}},
        {"creep_relax_v_mps", ParamMutability::HotMutable, "... and relaxes back at this rate while it bears.", ParamValue{0.005}},
        {"elev_deadband_m", ParamMutability::HotMutable, "A toe's ground elevation against the others (from the terrain patch) smaller than this is noise (kept 0); the memory's heights scatter by 2-3 cm on flat ground.", ParamValue{0.03}},
        {"elev_tau_ticks", ParamMutability::HotMutable, "EMA of each toe's ground elevation from the patch.", ParamValue{100.0}},
        {"air_ticks_min", ParamMutability::HotMutable, "A planted toe counts as airborne (placed first) after this many ticks without contact -- long enough for the creep to have tried.", ParamValue{int64_t{100}}},
        {"plan",          ParamMutability::HotMutable, "1 = the POSE SEARCH: the leg, its landing and the body's shift chosen together one step ahead (the shift within every planted toe's reach and giving the leg its margin; the landing leaving the next leg of the wave liftable by a feasible shift); 0 = the shift controller and the fixed order (byte-identical).", ParamValue{0.0}},
        {"plan_model_margin", ParamMutability::HotMutable, "THE PLAN PREDICTS ITS GATE: 1 = the pose search lowers its own lift margin for a leg by however much SupportModel's margin for that leg sits below the geometric one at the present pose (the executor lets a leg go only when the model agrees), so a plan the gate would refuse is not issued again and again; 0 = off (byte-identical).", ParamValue{0.0}},
        {"plan_shift_m",  ParamMutability::HotMutable, "The search's body shifts: lateral and backward out to this (m) ...", ParamValue{0.03}},
        {"plan_shift_fwd_m", ParamMutability::HotMutable, "... forward out to this (m) ...", ParamValue{0.04}},
        {"plan_land_m",   ParamMutability::HotMutable, "... and landings out to this from the leg's neutral place (m), all on plan_cell_m.", ParamValue{0.04}},
        {"plan_cell_m",   ParamMutability::HotMutable, "The search grid (m).", ParamValue{0.01}},
        {"lo_gain",       ParamMutability::HotMutable, "THE LANDING OFFSET (learned stepper plan Phase 4; stepper/LandingOffset.hpp): the authority of the learned layer over a planned landing's forward/back offset -- the offsets on offer span lo_gain x lo_max_m either side of the scaffold's landing, chosen by expected free energy (risk against the step's outcome priors minus the model's epistemic value) among those the floor admits. 0 = the scaffold's landing (byte-identical with lo_learn 0). Read at every decision.", ParamValue{0.0}},
        {"lo_learn",      ParamMutability::HotMutable, "> 0: the landing offset's outcome model learns from every planned step and reports (diag lo); with lo_gain 0 it learns in shadow from the scaffold's own landings and moves nothing.", ParamValue{0.0}},
        {"lo_max_m",      ParamMutability::HotMutable, "The landing offset's full range either side (m) at lo_gain 1; also the unit of the model's offset feature.", ParamValue{0.03}},
        {"lo_cell_m",     ParamMutability::HotMutable, "The landing offset's candidate spacing (m).", ParamValue{0.01}},
        {"at_learn",      ParamMutability::HotMutable, "THE AFTER-TOUCH RECORD (learned stepper plan 9.5; stepper/AfterTouch.hpp): > 0 = each step's record is carried past first contact (the gap between the height the stance gives the landed toe and the height it touched at, whether the toe then bears, whether the same leg lifts next, the tilt) and a model predicts it at the touch, in shadow -- it reads and moves nothing (diag at_*). 0 = off (byte-identical).", ParamValue{0.0}},
        {"hold_w",        ParamMutability::HotMutable, "THE HOLD: with advance_m 0, each landing scores this much (per metre) against its distance from its neutral place less the body's drift since the hold began (the sequencer's odometry, body frame), so a turn or a stand in place does not walk; 0 = off (byte-identical).", ParamValue{0.0}},
        {"hold_back_m",   ParamMutability::HotMutable, "THE BACK-OFF (2026-11-27): the hold's home is set this far behind the body (m, along its heading when the hold arms), so the hold's own error -- each landing against its neutral place less the drift from home -- walks the body backward until it is home. A crawl ending at a block face cannot turn without creeping onto the block. Sim 2026-11-27 (arena, n=6, 0.10 m, hold_w 2): NULL -- the body still crept forward 7 cm in 52 s against the hold's 9; the sequencer's odometry stayed flat, so the creep is a slip the odometry does not see and the hold cannot correct (revisit with a channel that sees it: a ToF on the face, or the landing outcome). Needs hold_w > 0; 0 = off (byte-identical).", ParamValue{0.0}},
        {"energy_fc_hz",  ParamMutability::HotMutable, "THE STEP ENERGY (2026-11-27, an instrument: nothing reads it): the forward-acceleration low-pass cutoff (Hz) of the per-step energy (diag acc_e).", ParamValue{2.0}},
        {"energy_tail_s", ParamMutability::HotMutable, "... and how long after a landing its window stays open (s).", ParamValue{0.5}},
        {"plan_adv_w",    ParamMutability::HotMutable, "The landing's forward offset is worth this much of the next leg's margin (per metre, both in metres): progress against the margin kept.", ParamValue{0.3}},
        {"relief",        ParamMutability::HotMutable, "1 = the RELIEF step: when the leg whose turn it is blocks the shift at its own reach limit and is unsafe to lift, another safe leg steps along its heading to where the stuck leg gains its margin without a shift, then the stuck leg's turn is retried; 0 = the turn passes (byte-identical).", ParamValue{0.0}},
        {"relief_step_m", ParamMutability::HotMutable, "The relief planner's candidate landings are this far apart along the leg's heading ...", ParamValue{0.01}},
        {"relief_cells",  ParamMutability::HotMutable, "... out to this many steps either side of the neutral place.", ParamValue{int64_t{4}}},
        {"advance_reach_m", ParamMutability::HotMutable, "The body does not advance while a planted toe is within this of reach_max_m (the shift still moves for the margin); 0 = off.", ParamValue{0.0}},
        {"advance_m",     ParamMutability::HotMutable, "Each SHIFT carries the body forward by this (m) before the leg may lift (a quarter stride).", ParamValue{0.015}},
        {"centre_gain",   ParamMutability::HotMutable, "During SHIFT the body also moves this fraction of its offset from the four toes' centroid per tick's bound.", ParamValue{0.5}},
        {"margin_extra_m", ParamMutability::HotMutable, "The shift aims for margin_min_m plus this (m).", ParamValue{0.005}},
        {"order",         ParamMutability::HotMutable, "The crawl's leg order (leg indices 0 FL, 1 FR, 2 RL, 3 RR); the default is the wave gait RL, FL, RR, FR. Empty = the greedy choice (the toe furthest behind its place).", ParamValue{std::vector<double>{2, 0, 3, 1}}},
        {"odom_in_topic", ParamMutability::ConstructionOnly, "ProprioToken [x, y, yaw]: the body's dead-reckoned odometry; its yaw is the heading the hold keeps, and it is passed through while disengaged.", ParamValue{std::string("reality.proprio.odom")}},
        {"outcome_topic", ParamMutability::ConstructionOnly, "ProprioToken [26]: each step's outcome at its touch (stepper::StepOutcome: the planned and realised landing, the ground predicted and met, the ticks, the hang, every correction by rule) -- the learned step generator's training signal. \"\" = not published.", ParamValue{std::string("")}},
        {"odom_out_topic", ParamMutability::ConstructionOnly, "ProprioToken [x, y, yaw]: the sequencer's own odometry (the body's commanded motion over the planted toes, the body's yaw) for the terrain memory's frame. \"\" = not published.", ParamValue{std::string("reality.proprio.odom_seq")}},
        {"heading_hold",  ParamMutability::HotMutable, "1 = hold the heading the body had at engage (the planted toes rotated during SHIFT); 0 = off.", ParamValue{1.0}},
        {"heading_ref",   ParamMutability::HotMutable, "\"zero\" = hold the dead-reckoning frame's own heading (the body's facing at its anchor, the corridor's axis); \"engage\" = the heading the body had at engage.", ParamValue{std::string("zero")}},
        {"shift_realised", ParamMutability::HotMutable, "The fraction of the commanded shift the body realises, applied to the odometry (measured 0.82: the planted toes slip).", ParamValue{0.82}},
        {"heading_offset", ParamMutability::HotMutable, "THE TURN TARGET (2026-11-26): the heading hold keeps the reference heading plus this (rad, wrapped to [-pi, pi]); a harness turns the body in place by setting it (with advance_m 0) -- the robot's return to its start mark. 0 = the hold as before (byte-identical).", ParamValue{0.0}},
        {"heading_room",  ParamMutability::HotMutable, "1 = the heading hold turns the planted toes only on ticks the turn leaves every toe inside its sector and carries none outward within 1 cm of its reach; otherwise the turn waits for the next step to re-centre them (a 90-degree turn in place stalled in 1 of 6 sim seeds without it: the hold turned toes already at their limit while the shift waited, 2026-11-26). 0 = off (byte-identical).", ParamValue{0.0}},
        {"heading_room_rad", ParamMutability::HotMutable, "The room gate's slack (rad): the gate tests the turn carried this much further, so a toe it stops is left that far inside its sector rather than at its edge, where every shift then blocks (the robot's turn deadlock of 2026-11-26). 0 = the gate as first built.", ParamValue{0.0}},
        {"heading_gain",  ParamMutability::HotMutable, "Yaw rate commanded per radian of heading error (1/s).", ParamValue{0.6}},
        {"yaw_rate_max",  ParamMutability::HotMutable, "The most the body is turned per second (rad/s).", ParamValue{0.3}},
        {"settle_v_mps",  ParamMutability::HotMutable, "On engage the planted toes slide to their neutral places at this rate before the first step.", ParamValue{0.05}},
        {"engage_stance", ParamMutability::HotMutable, "The stance taken at engage: 0 = from the gait's command (the default; byte-identical); 1 = from the body's own toes (feet_xz), so a stepper that starts the run holds the stand the body is in (the robot, 2026-11-24: the rhythm's first commands splay all four hips).", ParamValue{0.0}},
        {"settle",        ParamMutability::HotMutable, "1 = on engage the toes slide to their neutral places before the first step; 0 = the crawl starts from the gait's pose (the prune's leave-one-out, 2026-11-14).", ParamValue{1.0}},
        {"land_clamp",    ParamMutability::HotMutable, "1 = a step's landing is clamped a centimetre inside the reach and into the landing sector when it goes; 0 = taken as given (the prune's leave-one-out, 2026-11-14).", ParamValue{1.0}},
        {"obstacle_ticks", ParamMutability::HotMutable, "The obstacle reflex: a toe that left the ground and is stopped (contact) this many ticks during LIFT or SWING is lowered where it is; 0 = off (the prune's leave-one-out, 2026-11-14).", ParamValue{int64_t{5}}},
        {"neutral_r_m",   ParamMutability::HotMutable, "The stance: each toe's neutral place is this far from its hip along the leg's heading (m); the legs step toward it from wherever the gait left them.", ParamValue{0.10}},
        {"land_band_lo_m", ParamMutability::HotMutable, "The memory's height at a landing point is believed down to this far below the stance (a drifted frame put landings 4 cm deep and out of reach, 2026-11-08) ...", ParamValue{0.02}},
        {"land_band_hi_m", ParamMutability::HotMutable, "... and up to this far above it (a riser); outside the band the stance height is used.", ParamValue{0.09}},
        {"sector_half_rad", ParamMutability::HotMutable, "A planted toe stays within this angle of the leg's neutral heading about its hip (rad); 0.6 blocked most shifts, 0.9 lets the body sway.", ParamValue{0.9}},
        {"land_sector_rad", ParamMutability::HotMutable, "A landing point stays within this angle of the heading (a swing to the standing sector's edge times out).", ParamValue{0.5}},
        {"reach_min_m",   ParamMutability::HotMutable, "... and no closer to the hip than this (m).", ParamValue{0.06}},
        {"retreat_m",     ParamMutability::HotMutable, "A lowering toe out of reach moves this far toward its hip and tries again.", ParamValue{0.01}},
        {"unreach_tol_m", ParamMutability::HotMutable, "A toe the IK leaves this far from its target is out of reach: a lowering toe is taken as landed where it is.", ParamValue{0.015}},
        {"engage_topic",  ParamMutability::ConstructionOnly, "ProprioToken whose value at engage_index is the walker wanted (WalkerSelect's output: 0 the rhythm, 1 the sequencer). \"\" = none (byte-identical). Followed only with engage_follow 1.", ParamValue{std::string("")}},
        {"engage_index",  ParamMutability::ConstructionOnly, "Index of the want in engage_topic.", ParamValue{int64_t{0}}},
        {"engage_follow", ParamMutability::HotMutable, "1 = the engage level follows engage_topic (the selection has authority over the legs, and overwrites `engage`); 0 = shadow (the default).", ParamValue{0.0}},
        {"engage",        ParamMutability::HotMutable, "1 = the sequencer owns the legs (ramped in over engage_ramp_ticks); 0 = the rhythm (the default; byte-identical).", ParamValue{0.0}},
        {"engage_ramp_ticks", ParamMutability::HotMutable, "Ticks over which the blend ramps in or out.", ParamValue{int64_t{50}}},
        {"handback_stand", ParamMutability::HotMutable, "The hand-back to the rhythm goes through a stand first: 0 = off (the blend starts from wherever the crawl is; byte-identical), 1 = the sequencer's neutral stance, 2 = the rhythm's own mean pose (learned from its command while it holds the legs).", ParamValue{0.0}},
        {"handback_max_ticks", ParamMutability::HotMutable, "A return to the stand that has not arrived by then hands back where it is.", ParamValue{int64_t{400}}},
        {"handback_pose_tau_ticks", ParamMutability::HotMutable, "The memory of the rhythm's mean pose, in ticks of its own driving.", ParamValue{int64_t{500}}},
        {"tempo",         ParamMutability::HotMutable, "One handle over the five rates below (shift_v_mps, lift_v_mps, swing_v_mps, lower_v_mps, lower_fast_v_mps): the executor runs each at rate x tempo. 1 = the rates as given (byte-identical).", ParamValue{1.0}},
        {"shift_v_mps",   ParamMutability::HotMutable, "The body's advance over the planted toes during SHIFT (m/s).", ParamValue{0.03}},
        {"shift_max_m",   ParamMutability::HotMutable, "The most one SHIFT may advance before a leg is lifted anyway (the model's safest).", ParamValue{0.05}},
        {"margin_min_m",  ParamMutability::HotMutable, "The lift margin (m) the chosen leg needs before it may lift.", ParamValue{0.005}},
        {"lift_clear_m",  ParamMutability::HotMutable, "Clearance above the higher of the ground under the toe and at its landing point.", ParamValue{0.03}},
        {"lift_v_mps",    ParamMutability::HotMutable, "The toe's rise rate.", ParamValue{0.10}},
        {"swing_v_mps",   ParamMutability::HotMutable, "The toe's forward rate in the air.", ParamValue{0.12}},
        {"lower_v_mps",   ParamMutability::HotMutable, "The toe's descent rate (within the standoff above the predicted ground, or everywhere when lower_fast_v_mps is 0).", ParamValue{0.06}},
        {"lower_fast_v_mps", ParamMutability::HotMutable, "The descent rate down to the standoff above the memory's predicted ground at the landing; 0 = off (lower_v_mps throughout, byte-identical).", ParamValue{0.0}},
        {"lower_standoff_m", ParamMutability::HotMutable, "The fast descent stops this far above the predicted ground ...", ParamValue{0.01}},
        {"lower_standoff_k", ParamMutability::HotMutable, "... plus this many times the larger of the memory's uncertainty there and the running RMS landing error (m): confident ground is approached quickly, uncertain ground carefully.", ParamValue{2.0}},
        {"land_edge_m",   ParamMutability::HotMutable, "A landing point whose remembered neighbourhood (3 x 3 cells) spans this much height is a riser's edge and is moved along the heading to flat ground; 0 = off.", ParamValue{0.0}},
        {"land_edge_max_m", ParamMutability::HotMutable, "The most a landing is moved off an edge (m), within reach.", ParamValue{0.04}},
        {"stride_m",      ParamMutability::HotMutable, "A toe lands this far ahead of the place it stood at engage... per step: the landing is neutral + stride/2.", ParamValue{0.06}},
        {"sink_max_m",    ParamMutability::HotMutable, "A lowering toe this far below the predicted ground without contact is taken as landed; the FSR ends a lowering, the prediction only bounds it (0.03 missed landings on the stairs' approach, where the memory's ground sat high).", ParamValue{0.06}},
        {"lift_touch_m",  ParamMutability::HotMutable, "THE LIFT TOUCH (2026-11-22): a toe being lowered (or a planted toe creeping down) that raises the body point above it by this much (m, from the up vector alone, against the attitude when its descent began) has touched: the toe returns to the commanded pose it had when the rise began, the landing is taken there, and the toe counts as bearing until it next lifts or its pad reads. A touch the pad did not have to report. 0 = off (byte-identical).", ParamValue{0.0}},
        {"lift_touch_ticks", ParamMutability::HotMutable, "... held this many ticks in a row.", ParamValue{int64_t{2}}},
        {"lift_touch_act", ParamMutability::HotMutable, "1 = the lift touch ends the lowering and the creep; 0 = shadow: it counts what it would have done (diag lift_*) and moves nothing.", ParamValue{1.0}},
        {"lift_touch_creep", ParamMutability::HotMutable, "1 = the lift touch also ends a planted toe's creep; 0 = it ends lowerings only, and the creeps it would have ended are counted (diag lift_touch[6]). A creep runs while the body is moved by other things, so its rise is attributed less surely than a lowering's.", ParamValue{1.0}},
        {"touch_hold", ParamMutability::HotMutable, "1 = a toe that landed (by its pad or by the lift touch) is held as bearing until it next lifts, and at engage the stand is taken as four toes down: a pad that goes silent under a planted toe is not read as lost contact (no creep, no re-step for it). 0 = off (byte-identical): the leaky pad estimate alone decides.", ParamValue{0.0}},
        {"current_topic", ParamMutability::ConstructionOnly, "ProprioToken [1]: the servo-branch current in amps (sense.servo_current: the INA on the robot, the power model in the sim), for the stall sense. \"\" = none.", ParamValue{std::string("")}},
        {"stall_ratio",   ParamMutability::HotMutable, "THE STALL SENSE, IN SHADOW (2026-11-23): the filtered servo current at this multiple of its own running median over the ticks the stepper moves the legs, held stall_ticks in a row, is a stall -- a leg driven against something. One episode is one stall, booked to the leg and phase its run began in (diag stall, stall_by, stall_shift); it ends when the current is back under half the threshold. It counts and moves nothing. Needs current_topic. 0 = off (byte-identical).", ParamValue{0.0}},
        {"stall_ticks",   ParamMutability::HotMutable, "... held this many ticks in a row.", ParamValue{int64_t{10}}},
        {"stall_back",    ParamMutability::HotMutable, "THE STALL TAKES THE SHIFT BACK (2026-11-23): 1 = when a stall begins in a shift or a lift, the body returns along the shift it has made since the last toe landed (a toe already asked up is set down where it stood), and the leg's turn is tried again with the shift its margin needs and no advance. Twice per leg before it lands; a third stall is left to the ordinary rules. Stalls that begin in a swing or a lowering are only counted (diag stall_back). Needs stall_ratio > 0 and current_topic. 0 = off (byte-identical).", ParamValue{0.0}},
        {"stall_toe",     ParamMutability::HotMutable, "THE STEPPING TOE'S STALL (2026-11-23): 1 = when the stall sense has been on for stall_toe_ticks ticks while the stepping toe is in its lift, swing or lowering, the toe's target returns to the commanded pose it had when the current was last free in this step (where it stood, if never); from a lift or a swing it is lowered there to its own touch, from a lowering the landing is taken there. Twice in a row per leg; a third is left to the ordinary rules (diag stall_toe). Needs stall_ratio > 0 and current_topic. 0 = off (byte-identical).", ParamValue{0.0}},
        {"stall_toe_ticks", ParamMutability::HotMutable, "... the ticks the sense must have been on in the toe's own phases.", ParamValue{int64_t{10}}},
        {"stall_tau_ticks", ParamMutability::HotMutable, "The current's filter (ticks) before the comparison.", ParamValue{10.0}},
        {"stall_eta",     ParamMutability::HotMutable, "The running median's step per tick, as a fraction of itself (a sign estimator: it has no scale of its own).", ParamValue{0.0005}},
        {"sag_m",         ParamMutability::HotMutable, "THE PLANTED CORNER'S SAG, IN SHADOW (2026-11-23): while one leg is lifting or swinging, the largest fall of the body point above each planted toe (m, from the up vector alone through a filter of sag_ticks, against the attitude on the first tick of the lift) is booked per leg, classed by that toe's own pad when the lift began (reading / silent): observations, summed and largest fall, those at this much or more, and a histogram of the falls per class (diag sag_*). The evidence a touch hold would release on. It counts and moves nothing. 0 = off (byte-identical).", ParamValue{0.0}},
        {"sag_ticks",     ParamMutability::HotMutable, "The up vector's filter (ticks) for that measure.", ParamValue{int64_t{5}}},
        {"lm_gain",       ParamMutability::HotMutable, "THE LEARNED PER-LEG MARGIN (2026-11-24): after each step, that leg's lift margin over margin_min_m moves by lm_gain x (the fall of the body point above the lifted toe while it was in the air - lm_fall_ok_m), clamped to [0, lm_max_m]; every margin test that knows its leg reads it (diag lm_*). The robot's corners need different margins (probes: phys RR and FL stable after 6 mm of shift, RL and FR still tipping after 18 mm). 0 = off (byte-identical).", ParamValue{0.0}},
        {"lm_fall_ok_m",  ParamMutability::HotMutable, "A lifted corner that falls less than this (m) was a clean lift: its leg's learned margin shrinks by gain x the shortfall.", ParamValue{0.004}},
        {"lm_max_m",      ParamMutability::HotMutable, "The most a leg's learned margin may rise over margin_min_m (m).", ParamValue{0.025}},
        {"lm_ticks",      ParamMutability::HotMutable, "The up vector's filter (ticks) for the learned margin's measure.", ParamValue{int64_t{5}}},
        {"lm_source",     ParamMutability::HotMutable, "The learned margin's error (2026-11-25): 0 = the fall of the lifted corner (IMU, lift to landing); 1 = the lifted toe's own pad release -- the commanded rise at which its pad let go, against lm_release_ok_m, read during the lift only (a leg whose pad was silent as its lift began is not judged); 2 = the step energy (2026-11-27) -- per closed step window of the forward-acceleration energy, e = (back - base)/(back + base), the step's backward mean-square against the stance's own backward level, and the leg's margin moves by lm_gain x e (lm_gain in metres per step at full error).", ParamValue{int64_t{0}}},
        {"lm_release_ok_m", ParamMutability::HotMutable, "lm_source 1: a toe whose pad lets go within this commanded rise (m) was lifted clean; its leg's learned margin shrinks by gain x the shortfall.", ParamValue{0.012}},
        {"yank_ratio",    ParamMutability::HotMutable, "THE YANK (2026-11-24): while a toe swings, the body's attitude change since the swing began, against yank_ratio x the running median of free swings' peaks (never under yank_min_deg), held yank_ticks -- or a stall-current episode on the moving leg -- is a toe caught on something: the toe backs off yank_back_m toward its lift-off, rises yank_up_m and swings again (at most yank_max times a step), and a touch is latched on touch_topic for the terrain memory (diag yank). 0 = off (byte-identical).", ParamValue{0.0}},
        {"yank_min_deg",  ParamMutability::HotMutable, "The yank's threshold never falls under this (deg).", ParamValue{3.0}},
        {"yank_ticks",    ParamMutability::HotMutable, "The attitude's filter and the run that makes a yank (ticks).", ParamValue{int64_t{3}}},
        {"yank_up_m",     ParamMutability::HotMutable, "How much higher the toe swings again after a yank (m).", ParamValue{0.02}},
        {"yank_back_m",   ParamMutability::HotMutable, "How far the toe backs off toward its lift-off after a yank (m).", ParamValue{0.02}},
        {"yank_max",      ParamMutability::HotMutable, "Re-lifts a step may take after yanks; then the step goes on as it would have.", ParamValue{int64_t{2}}},
        {"lift_path",     ParamMutability::HotMutable, "THE REMEMBERED PATH (2026-11-24): 1 = the lift clears the highest remembered ground along the whole swing (the patch sampled a cell apart from lift-off to landing, within land_band_hi_m), not only under the toe and at the landing (diag lift_path). 0 = off (byte-identical).", ParamValue{0.0}},
        {"release_lift",  ParamMutability::HotMutable, "THE RELEASE (2026-11-25): 1 = a lift whose toe's own pad read contact as it began goes on rising until the pad lets go (release_ticks in a row), and its top counts from there (at least the release height + lift_clear_m), never more than release_max_m over the planned lift (diag release). The stance is soft: a loaded toe stays on the floor for the first millimetres of its lift. 0 = off (byte-identical).", ParamValue{0.0}},
        {"release_max_m", ParamMutability::HotMutable, "The most the release raises a lift over the step's planned top (m).", ParamValue{0.03}},
        {"release_ticks", ParamMutability::HotMutable, "Ticks in a row the pad must read off for the toe to count as released.", ParamValue{int64_t{2}}},
        {"face_raise_m",  ParamMutability::HotMutable, "THE STOPPED SWING RAISES THE NEXT (2026-11-30): a front swing that drew the current (its rise over the stance level above face_cur_ratio x its running median, never under face_cur_min_a), took the time (face_dur_ratio x its running median) or shook the body (the step energy over its stance baseline, face_energy_ratio x its running median) more than the body's free swings do was stopped; that leg's next swings lift this much higher, up to face_raise_max_m, and a swing nothing flagged lowers the raise by face_decay of a step. A toe that lands face_climb_m above its lift-off climbed: its raise returns to 0. A stop flagged at the full raise is counted as refused (diag face, face_raise, face_refused). Per leg, never a place in the memory. 0 = off (byte-identical).", ParamValue{0.0}},
        {"face_raise_max_m", ParamMutability::HotMutable, "The most the stopped swings raise a leg's lift over its plan (m).", ParamValue{0.04}},
        {"face_decay",    ParamMutability::HotMutable, "A swing nothing flagged lowers its leg's raise by this fraction of face_raise_m.", ParamValue{0.25}},
        {"face_climb_m",  ParamMutability::HotMutable, "A landing this much above the toe's lift-off is a climb: the leg's raise returns to 0 (m).", ParamValue{0.015}},
        {"face_cur_ratio", ParamMutability::HotMutable, "The current witness: the swing's peak current over its stance level, against this multiple of its running median over free swings.", ParamValue{4.0}},
        {"face_cur_min_a", ParamMutability::HotMutable, "The current witness never fires under this rise (A): the sensor's resolution.", ParamValue{0.15}},
        {"face_dur_ratio", ParamMutability::HotMutable, "The time witness: the go-to-touch time against this multiple of its running median over free swings.", ParamValue{1.6}},
        {"face_energy_ratio", ParamMutability::HotMutable, "The shake witness: the step energy over its stance baseline against this multiple of its running median over free swings.", ParamValue{8.0}},
        {"face_hold",     ParamMutability::HotMutable, "THE HOLD (2026-12-01): a raised front leg that climbs keeps its raise -- this many of its unflagged swings do not lower it -- until a rear leg climbs (the body is crossing), which returns it to 0. 0 = off: the climb clears the raise (byte-identical).", ParamValue{int64_t{0}}},
        {"face_legs",     ParamMutability::HotMutable, "The legs it judges and raises, a bit mask in the stepper's order (3 = the two front legs).", ParamValue{int64_t{3}}},
        {"touch_topic",   ParamMutability::ConstructionOnly, "ProprioToken [4]: per leg, the pad's contact flag OR the lift touch's latch -- the contact the touch memories should read when the lift touch is on. \"\" = not published.", ParamValue{std::string("")}},
        {"tilt_disengage", ParamMutability::HotMutable, "Below this vertical component of the body's up the legs go back to the rhythm.", ParamValue{0.75}},
        {"dt_s",          ParamMutability::HotMutable, "The tick (s).", ParamValue{0.02}},
        {"ik_iters",      ParamMutability::HotMutable, "Damped least-squares iterations per tick per leg.", ParamValue{int64_t{4}}},
        {"ik_damping_m",  ParamMutability::HotMutable, "The IK's damping (m).", ParamValue{0.01}},
        {"ik_step_max_rad", ParamMutability::HotMutable, "The most a joint moves per tick (rad).", ParamValue{0.12}},
        {"ik_tol_m",      ParamMutability::HotMutable, "A toe within this of its target has arrived.", ParamValue{0.004}},
    };
}

ParamMap PoseSequencer::current_params() const {
    return {{"model_topic", ParamValue{model_topic_}}, {"support_topic", ParamValue{support_topic_}}, {"patch_topic", ParamValue{patch_topic_}},
            {"feet_xz_topic", ParamValue{feet_xz_topic_}}, {"feet_y_topic", ParamValue{feet_y_topic_}}, {"up_topic", ParamValue{up_topic_}},
            {"contact_topic", ParamValue{contact_topic_}}, {"load_topic", ParamValue{load_topic_}}, {"gait_action_topics", ParamValue{gait_action_topics_}}, {"output_topic", ParamValue{output_topic_}},
            {"engage_topic", ParamValue{engage_topic_}}, {"engage_index", ParamValue{int64_t(engage_index_)}}, {"engage_follow", ParamValue{engage_follow_}},
            {"engage", ParamValue{engage_}}, {"engage_ramp_ticks", ParamValue{int64_t(engage_ramp_ticks_)}}, {"handback_stand", ParamValue{handback_stand_}}, {"handback_max_ticks", ParamValue{int64_t(executor_.return_max_ticks_)}}, {"handback_pose_tau_ticks", ParamValue{int64_t(handback_pose_tau_ticks_)}}, {"belly_topic", ParamValue{belly_topic_}},
            {"stand_h_m", ParamValue{executor_.stand_h_m_}}, {"lift_touch_m", ParamValue{executor_.lift_touch_m_}}, {"lift_touch_ticks", ParamValue{int64_t(executor_.lift_touch_ticks_)}}, {"lift_touch_creep", ParamValue{executor_.lift_touch_creep_}}, {"touch_hold", ParamValue{executor_.touch_hold_}}, {"lift_touch_act", ParamValue{executor_.lift_touch_act_}}, {"touch_topic", ParamValue{touch_topic_}}, {"current_topic", ParamValue{current_topic_}}, {"stall_ratio", ParamValue{executor_.stall_.ratio_}}, {"stall_ticks", ParamValue{int64_t(executor_.stall_.ticks_)}}, {"stall_back", ParamValue{executor_.stall_back_}}, {"stall_toe", ParamValue{executor_.stall_toe_}}, {"stall_toe_ticks", ParamValue{int64_t(executor_.stall_toe_ticks_)}}, {"stall_tau_ticks", ParamValue{executor_.stall_.tau_ticks_}}, {"stall_eta", ParamValue{executor_.stall_.eta_}}, {"sag_m", ParamValue{executor_.sag_.thr_m_}}, {"sag_ticks", ParamValue{int64_t(executor_.sag_.ticks_)}}, {"lm_gain", ParamValue{lm_.gain_}}, {"lm_fall_ok_m", ParamValue{lm_.fall_ok_m_}}, {"lm_max_m", ParamValue{lm_.max_m_}}, {"lm_ticks", ParamValue{int64_t(lm_.ticks_)}}, {"yank_ratio", ParamValue{executor_.yank_.ratio_}}, {"yank_min_deg", ParamValue{executor_.yank_.min_deg_}}, {"yank_ticks", ParamValue{int64_t(executor_.yank_.ticks_)}}, {"yank_up_m", ParamValue{executor_.yank_up_m_}}, {"yank_back_m", ParamValue{executor_.yank_back_m_}}, {"yank_max", ParamValue{int64_t(executor_.yank_max_)}}, {"lift_path", ParamValue{executor_.lift_path_}}, {"lm_source", ParamValue{int64_t(lm_.source_)}}, {"lm_release_ok_m", ParamValue{lm_.release_ok_m_}}, {"release_lift", ParamValue{executor_.release_lift_}}, {"face_raise_m", ParamValue{face_.step_m_}}, {"face_raise_max_m", ParamValue{face_.max_m_}}, {"face_decay", ParamValue{face_.decay_}}, {"face_climb_m", ParamValue{face_.climb_m_}}, {"face_cur_ratio", ParamValue{face_.cur_ratio_}}, {"face_cur_min_a", ParamValue{face_.cur_min_a_}}, {"face_dur_ratio", ParamValue{face_.dur_ratio_}}, {"face_energy_ratio", ParamValue{face_.en_ratio_}}, {"face_legs", ParamValue{int64_t(face_.legs_)}}, {"face_hold", ParamValue{int64_t(face_.hold_n_)}}, {"release_max_m", ParamValue{executor_.release_max_m_}}, {"release_ticks", ParamValue{int64_t(executor_.release_ticks_)}}, {"elev_source", ParamValue{executor_.elev_source_}}, {"crouch_max_m", ParamValue{executor_.crouch_max_m_}}, {"ik_reseed_ticks", ParamValue{int64_t(executor_.ik_reseed_ticks_)}}, {"ik_multistart", ParamValue{executor_.ik_multistart_}}, {"free_form", ParamValue{int64_t(executor_.free_form_)}}, {"front_drop_gain", ParamValue{executor_.front_drop_gain_}}, {"clip_ticks", ParamValue{int64_t(executor_.clip_ticks_)}}, {"unloaded_shift_m", ParamValue{book_.unloaded_shift_m_}}, {"land_r_min_m", ParamValue{planner_.land_r_min_m_}}, {"ext_margin_m", ParamValue{planner_.ext_margin_m_}}, {"ext_lifting", ParamValue{planner_.ext_lifting_}}, {"overdue", ParamValue{planner_.overdue_}}, {"plan_next_first", ParamValue{planner_.plan_next_first_}}, {"escape", ParamValue{planner_.escape_}}, {"escape_model", ParamValue{planner_.escape_model_}}, {"explore", ParamValue{planner_.explore_}}, {"explore_after", ParamValue{planner_.explore_after_}}, {"explore_shift_m", ParamValue{planner_.explore_shift_m_}}, {"explore_land_m", ParamValue{planner_.explore_land_m_}}, {"explore_bored", ParamValue{planner_.explore_bored_}}, {"sensitivity_topic", ParamValue{sensitivity_topic_}}, {"inner_room_w", ParamValue{planner_.inner_room_w_}}, {"inner_room_cap_m", ParamValue{planner_.inner_room_cap_m_}}, {"ext_urgent_m", ParamValue{planner_.ext_urgent_m_}}, {"unloaded_share", ParamValue{book_.unloaded_share_}}, {"unloaded_ticks", ParamValue{int64_t(book_.unloaded_ticks_)}}, {"unloaded_landings_min", ParamValue{int64_t(book_.unloaded_landings_min_)}}, {"unloaded_skips_min", ParamValue{int64_t(book_.unloaded_skips_min_)}}, {"miss_reacquire", ParamValue{executor_.miss_reacquire_}}, {"miss_ticks", ParamValue{int64_t(executor_.miss_ticks_)}}, {"null_step_m", ParamValue{executor_.null_step_m_}}, {"front_drop_max_m", ParamValue{executor_.front_drop_max_m_}}, {"front_drop_deadband", ParamValue{executor_.front_drop_deadband_}}, {"front_drop_tau_ticks", ParamValue{executor_.front_drop_tau_ticks_}}, {"depth_max_m", ParamValue{executor_.depth_max_m_}}, {"free_margin_m", ParamValue{executor_.free_margin_m_}}, {"free_out_m", ParamValue{executor_.free_out_m_}}, {"free_noise_m", ParamValue{executor_.free_noise_m_}}, {"face_gap_m", ParamValue{planner_.face_gap_m_}}, {"face_penalty_m", ParamValue{planner_.face_penalty_m_}}, {"ik_switch_m", ParamValue{kin_.p.ik_switch_m}}, {"ik_knee_guard", ParamValue{kin_.p.knee_guard}}, {"imu_topic", ParamValue{imu_topic_}}, {"hang_ticks", ParamValue{int64_t(executor_.hang_ticks_)}}, {"drag_back_m", ParamValue{executor_.drag_back_m_}}, {"free_back_m", ParamValue{executor_.free_back_m_}}, {"free_extra_m", ParamValue{executor_.free_extra_m_}}, {"free_retract_m", ParamValue{executor_.free_retract_m_}}, {"ik_reseed_rate_rad", ParamValue{executor_.ik_reseed_rate_}}, {"crouch_v_mps", ParamValue{executor_.crouch_v_}}, {"crouch_relax_v_mps", ParamValue{executor_.crouch_relax_v_}}, {"level_gain", ParamValue{executor_.level_gain_}}, {"level_max_m", ParamValue{executor_.level_max_m_}}, {"sector_half_rad", ParamValue{kin_.p.sector_half_rad}}, {"land_sector_rad", ParamValue{executor_.land_sector_rad_}}, {"land_band_lo_m", ParamValue{executor_.land_band_lo_m_}}, {"land_band_hi_m", ParamValue{executor_.land_band_hi_m_}}, {"neutral_r_m", ParamValue{executor_.neutral_r_m_}}, {"settle_v_mps", ParamValue{executor_.settle_v_}}, {"settle", ParamValue{executor_.settle_}}, {"engage_stance", ParamValue{executor_.engage_stance_}}, {"land_clamp", ParamValue{executor_.land_clamp_}}, {"obstacle_ticks", ParamValue{int64_t(executor_.obstacle_ticks_)}}, {"odom_in_topic", ParamValue{odom_in_topic_}}, {"odom_out_topic", ParamValue{odom_out_topic_}}, {"outcome_topic", ParamValue{outcome_topic_}}, {"heading_hold", ParamValue{executor_.heading_hold_}}, {"heading_ref", ParamValue{executor_.heading_ref_}}, {"heading_offset", ParamValue{executor_.heading_offset_}}, {"heading_room", ParamValue{executor_.heading_room_}}, {"heading_room_rad", ParamValue{executor_.heading_room_rad_}}, {"heading_gain", ParamValue{executor_.heading_gain_}}, {"shift_realised", ParamValue{executor_.shift_realised_}}, {"yaw_rate_max", ParamValue{executor_.yaw_rate_max_}}, {"order", ParamValue{planner_.order_}}, {"centre_gain", ParamValue{executor_.centre_gain_}}, {"advance_m", ParamValue{executor_.advance_m_}}, {"margin_extra_m", ParamValue{floor_.margin_extra_m_}}, {"creep_v_mps", ParamValue{executor_.creep_v_}}, {"creep_load_min", ParamValue{executor_.creep_load_min_}}, {"advance_reach_m", ParamValue{executor_.advance_reach_m_}}, {"relief", ParamValue{executor_.relief_}}, {"plan", ParamValue{planner_.plan_}}, {"plan_model_margin", ParamValue{planner_.plan_model_margin_}}, {"plan_shift_m", ParamValue{planner_.plan_shift_m_}}, {"plan_shift_fwd_m", ParamValue{planner_.plan_shift_fwd_m_}}, {"plan_land_m", ParamValue{planner_.plan_land_m_}}, {"plan_cell_m", ParamValue{planner_.plan_cell_m_}}, {"plan_adv_w", ParamValue{planner_.plan_adv_w_}}, {"hold_w", ParamValue{planner_.hold_w_}}, {"hold_back_m", ParamValue{planner_.hold_back_m_}}, {"energy_fc_hz", ParamValue{energy_.fc_hz_}}, {"energy_tail_s", ParamValue{energy_.tail_s_}}, {"relief_step_m", ParamValue{planner_.relief_step_m_}}, {"relief_cells", ParamValue{int64_t(planner_.relief_cells_)}}, {"creep_load_relax", ParamValue{executor_.creep_load_relax_}}, {"bear_tau_ticks", ParamValue{executor_.bear_tau_ticks_}}, {"bear_on", ParamValue{executor_.bear_on_}}, {"bear_off", ParamValue{executor_.bear_off_}}, {"touch_ticks", ParamValue{int64_t(executor_.touch_ticks_)}}, {"touch_load", ParamValue{executor_.touch_load_}}, {"creep_max_m", ParamValue{executor_.creep_max_m_}}, {"creep_relax_v_mps", ParamValue{executor_.creep_relax_v_}}, {"elev_deadband_m", ParamValue{executor_.elev_deadband_m_}}, {"elev_tau_ticks", ParamValue{executor_.elev_tau_ticks_}}, {"air_ticks_min", ParamValue{int64_t(executor_.air_ticks_min_)}}, {"reach_min_m", ParamValue{kin_.p.reach_min_m}}, {"retreat_m", ParamValue{executor_.retreat_m_}}, {"elev_max_m", ParamValue{executor_.elev_max_m_}}, {"reach_max_m", ParamValue{kin_.p.reach_max_m}}, {"unreach_tol_m", ParamValue{executor_.unreach_tol_m_}},
            {"engage_min_belly_m", ParamValue{floor_.engage_min_belly_m_}}, {"engage_min_tick", ParamValue{int64_t(floor_.engage_min_tick_)}}, {"engage_min_contacts", ParamValue{int64_t(floor_.engage_min_contacts_)}}, {"phase_max_ticks", ParamValue{int64_t(executor_.phase_max_ticks_)}}, {"tempo", ParamValue{tempo_}}, {"shift_v_mps", ParamValue{shift_v_base_}}, {"shift_max_m", ParamValue{executor_.shift_max_m_}},
            {"margin_min_m", ParamValue{floor_.margin_min_m_}}, {"lift_clear_m", ParamValue{executor_.lift_clear_m_}}, {"lift_v_mps", ParamValue{lift_v_base_}}, {"swing_v_mps", ParamValue{swing_v_base_}},
            {"lower_v_mps", ParamValue{lower_v_base_}}, {"lower_fast_v_mps", ParamValue{lower_fast_v_base_}}, {"lower_standoff_m", ParamValue{executor_.lower_standoff_m_}}, {"lower_standoff_k", ParamValue{executor_.lower_standoff_k_}}, {"land_edge_m", ParamValue{executor_.land_edge_m_}}, {"land_edge_max_m", ParamValue{executor_.land_edge_max_m_}}, {"stride_m", ParamValue{executor_.stride_m_}}, {"sink_max_m", ParamValue{executor_.sink_max_m_}}, {"tilt_disengage", ParamValue{floor_.tilt_disengage_}},
            {"dt_s", ParamValue{executor_.dt_}}, {"ik_iters", ParamValue{int64_t(kin_.p.ik_iters)}}, {"ik_damping_m", ParamValue{kin_.p.ik_damping_m}}, {"ik_step_max_rad", ParamValue{kin_.p.ik_step_max_rad}}, {"ik_tol_m", ParamValue{kin_.p.ik_tol_m}},
            {"lo_gain", ParamValue{offset_.gain_}}, {"lo_learn", ParamValue{offset_.learn_}}, {"lo_max_m", ParamValue{offset_.max_m_}}, {"lo_cell_m", ParamValue{offset_.cell_m_}}, {"at_learn", ParamValue{after_.learn_}}};
}

void PoseSequencer::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    if (!bus_) throw std::invalid_argument("PoseSequencer requires a non-null Bus");
    for (auto pr : std::initializer_list<std::pair<const char*, std::string*>>{
            {"model_topic", &model_topic_}, {"support_topic", &support_topic_}, {"patch_topic", &patch_topic_}, {"feet_xz_topic", &feet_xz_topic_},
            {"feet_y_topic", &feet_y_topic_}, {"up_topic", &up_topic_}, {"imu_topic", &imu_topic_}, {"contact_topic", &contact_topic_}, {"load_topic", &load_topic_}, {"output_topic", &output_topic_}, {"belly_topic", &belly_topic_}, {"odom_in_topic", &odom_in_topic_}, {"sensitivity_topic", &sensitivity_topic_}, {"odom_out_topic", &odom_out_topic_}, {"outcome_topic", &outcome_topic_}, {"touch_topic", &touch_topic_}, {"current_topic", &current_topic_}})
        apply_param(params, pr.first, [&](auto const& v){ *pr.second = get_string(v, pr.first); });
    apply_param(params, "gait_action_topics", [&](auto const& v){ if (auto p = std::get_if<std::vector<std::string>>(&v)) gait_action_topics_ = *p; });
    apply_param(params, "order", [&](auto const& v){ if (auto p = std::get_if<std::vector<double>>(&v)) planner_.order_ = *p; });
    apply_param(params, "engage_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) engage_topic_ = *p; else throw std::invalid_argument("PoseSequencer: engage_topic must be a string"); });
    apply_param(params, "engage_index", [&](auto const& v){ engage_index_ = std::max(0, int(get_double(v, "engage_index"))); });
    for (auto const& k : {"engage_follow", "engage", "engage_ramp_ticks", "handback_stand", "handback_max_ticks", "handback_pose_tau_ticks", "tempo", "elev_source", "crouch_max_m", "ik_reseed_ticks", "ik_multistart", "free_form", "front_drop_gain", "clip_ticks", "unloaded_shift_m", "land_r_min_m", "ext_margin_m", "ext_lifting", "overdue", "escape", "escape_model", "explore", "explore_after", "explore_shift_m", "explore_land_m", "explore_bored", "inner_room_w", "inner_room_cap_m", "plan_next_first", "ext_urgent_m", "unloaded_share", "unloaded_ticks", "unloaded_landings_min", "unloaded_skips_min", "miss_reacquire", "miss_ticks", "null_step_m", "front_drop_max_m", "front_drop_deadband", "front_drop_tau_ticks", "depth_max_m", "free_margin_m", "free_out_m", "free_noise_m", "face_gap_m", "face_penalty_m", "ik_switch_m", "ik_knee_guard", "hang_ticks", "drag_back_m", "free_back_m", "free_extra_m", "free_retract_m", "ik_reseed_rate_rad", "crouch_v_mps", "crouch_relax_v_mps", "stand_h_m", "level_gain", "level_max_m", "sector_half_rad", "land_sector_rad", "land_band_lo_m", "land_band_hi_m", "neutral_r_m", "settle_v_mps", "settle", "engage_stance", "land_clamp", "obstacle_ticks", "heading_hold", "heading_ref", "heading_offset", "heading_room", "heading_room_rad", "heading_gain", "yaw_rate_max", "shift_realised", "reach_min_m", "retreat_m", "centre_gain", "advance_m", "margin_extra_m", "bear_tau_ticks", "bear_on", "bear_off", "touch_ticks", "touch_load", "creep_v_mps", "creep_load_min", "advance_reach_m", "relief", "plan", "plan_model_margin", "plan_shift_m", "plan_shift_fwd_m", "plan_land_m", "plan_cell_m", "plan_adv_w", "hold_w", "hold_back_m", "energy_fc_hz", "energy_tail_s", "relief_step_m", "relief_cells", "creep_load_relax", "creep_max_m", "creep_relax_v_mps", "elev_deadband_m", "elev_tau_ticks", "air_ticks_min", "elev_max_m", "reach_max_m", "unreach_tol_m", "engage_min_belly_m", "engage_min_tick", "engage_min_contacts", "phase_max_ticks", "shift_v_mps", "shift_max_m", "margin_min_m", "lift_clear_m", "lift_v_mps", "swing_v_mps", "lower_v_mps", "lower_fast_v_mps", "lower_standoff_m", "lower_standoff_k", "land_edge_m", "land_edge_max_m",
                          "stride_m", "sink_max_m", "lift_touch_m", "lift_touch_ticks", "lift_touch_act", "lift_touch_creep", "touch_hold", "stall_ratio", "stall_ticks", "stall_back", "stall_toe", "stall_toe_ticks", "stall_tau_ticks", "stall_eta", "sag_m", "sag_ticks", "lm_gain", "lm_fall_ok_m", "lm_max_m", "lm_ticks", "yank_ratio", "yank_min_deg", "yank_ticks", "yank_up_m", "yank_back_m", "yank_max", "lift_path", "face_raise_m", "face_raise_max_m", "face_decay", "face_climb_m", "face_cur_ratio", "face_cur_min_a", "face_dur_ratio", "face_energy_ratio", "face_legs", "face_hold", "lm_source", "lm_release_ok_m", "release_lift", "release_max_m", "release_ticks", "tilt_disengage", "dt_s", "ik_iters", "ik_damping_m", "ik_step_max_rad", "ik_tol_m", "lo_gain", "lo_learn", "lo_max_m", "lo_cell_m", "at_learn"})
        apply_param(params, k, [&](auto const& v){ on_param_change(k, v); });
    auto sub = [&](std::string const& topic, std::string which, int idx) {
        if (topic.empty()) return;
        sub_ids_.push_back(bus_->subscribe(topic, SubscriptionKind::Direct, [this, which, idx](std::string_view, MessagePtr p){ handle(which, idx, p); }));
    };
    sub(model_topic_, "model", 0); sub(support_topic_, "support", 0); sub(patch_topic_, "patch", 0); sub(feet_xz_topic_, "xz", 0); sub(feet_y_topic_, "y", 0);
    sub(up_topic_, "up", 0); sub(imu_topic_, "imu", 0); sub(contact_topic_, "contact", 0); sub(load_topic_, "load", 0); sub(belly_topic_, "belly", 0); sub(odom_in_topic_, "odom", 0); sub(current_topic_, "current", 0); sub(sensitivity_topic_, "sens", 0);
    for (int i = 0; i < int(gait_action_topics_.size()) && i < 12; ++i) sub(gait_action_topics_[size_t(i)], "gait", i);
    if (!engage_topic_.empty())
        sub_ids_.push_back(bus_->subscribe(engage_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p){
            if (!input_allowed(p->producer_id)) return;
            auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
            if (!pt || engage_index_ >= pt->values.size()) return;
            engage_cmd_ = pt->values[engage_index_] >= 0.5f ? 1.0 : 0.0; have_engage_cmd_ = true;
        }));
    sub_ids_.push_back(bus_->subscribe(topics::kEventsPrefix, SubscriptionKind::Direct, [this](std::string_view topic, MessagePtr p){
        if (!input_allowed(p->producer_id)) return;
        auto e = std::dynamic_pointer_cast<const EnvEvent>(p); if (!e) return;
        const std::string name(topic.substr(std::string(topics::kEventsPrefix).size()));
        if (name == "reset" || name == "miss") { ++resets_seen_; if (executor_.phase_ != Phase::Idle) { executor_.phase_ = Phase::Idle; executor_.leg_ = -1; } engage_level_ = 0.0f; }
    }));
}

void PoseSequencer::on_param_change(std::string_view key, ParamValue const& value) {
    const std::string k(key);
    if      (k == "engage")           engage_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "engage_ramp_ticks") engage_ramp_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "engage_follow")    engage_follow_ = get_double(value, k) >= 0.5 ? 1.0 : 0.0;
    else if (k == "handback_stand")   handback_stand_ = std::clamp(std::round(get_double(value, k)), 0.0, 2.0);
    else if (k == "handback_max_ticks") executor_.return_max_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "handback_pose_tau_ticks") handback_pose_tau_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "stand_h_m")        executor_.stand_h_m_ = std::max(0.02, get_double(value, k));
    else if (k == "level_gain")       executor_.level_gain_ = std::clamp(get_double(value, k), 0.0, 1.5);
    else if (k == "level_max_m")      executor_.level_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "sector_half_rad")  kin_.p.sector_half_rad = std::clamp(get_double(value, k), 0.1, 3.0);
    else if (k == "land_sector_rad")  executor_.land_sector_rad_ = std::clamp(get_double(value, k), 0.1, 3.0);
    else if (k == "land_band_lo_m")   executor_.land_band_lo_m_ = std::max(0.0, get_double(value, k));
    else if (k == "land_band_hi_m")   executor_.land_band_hi_m_ = std::max(0.0, get_double(value, k));
    else if (k == "neutral_r_m")      executor_.neutral_r_m_ = std::max(0.03, get_double(value, k));
    else if (k == "settle_v_mps")     executor_.settle_v_ = std::max(1e-3, get_double(value, k));
    else if (k == "settle")           executor_.settle_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "engage_stance")    executor_.engage_stance_ = get_double(value, k) >= 0.5 ? 1.0 : 0.0;
    else if (k == "land_clamp")       executor_.land_clamp_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "obstacle_ticks")   executor_.obstacle_ticks_ = std::max(0, int(get_double(value, k)));
    else if (k == "heading_hold")     executor_.heading_hold_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "heading_ref")      { const std::string v = get_string(value, k); if (v != "zero" && v != "engage") throw std::invalid_argument("PoseSequencer: heading_ref must be \"zero\" or \"engage\""); executor_.heading_ref_ = v; }
    else if (k == "heading_offset")   { double v = get_double(value, k); while (v > M_PI) v -= 2 * M_PI; while (v < -M_PI) v += 2 * M_PI; executor_.heading_offset_ = v; if (v != 0.0) executor_.heading_offset_set_ = true; }
    else if (k == "heading_room")     executor_.heading_room_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "heading_room_rad") executor_.heading_room_rad_ = std::clamp(get_double(value, k), 0.0, 0.5);
    else if (k == "heading_gain")     executor_.heading_gain_ = std::max(0.0, get_double(value, k));
    else if (k == "shift_realised")   executor_.shift_realised_ = std::clamp(get_double(value, k), 0.1, 1.5);
    else if (k == "yaw_rate_max")     executor_.yaw_rate_max_ = std::max(0.0, get_double(value, k));
    else if (k == "order")            { if (auto p = std::get_if<std::vector<double>>(&value)) planner_.order_ = *p; }
    else if (k == "centre_gain")      executor_.centre_gain_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "advance_m")        executor_.advance_m_ = std::max(0.0, get_double(value, k));
    else if (k == "bear_tau_ticks")   executor_.bear_tau_ticks_ = std::max(1.0, get_double(value, k));
    else if (k == "bear_on")          executor_.bear_on_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "bear_off")         executor_.bear_off_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "touch_ticks")      executor_.touch_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "touch_load")       executor_.touch_load_ = std::max(0.0, get_double(value, k));
    else if (k == "plan")             planner_.plan_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "plan_model_margin") planner_.plan_model_margin_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "plan_shift_m")     planner_.plan_shift_m_ = std::max(0.0, get_double(value, k));
    else if (k == "plan_shift_fwd_m") planner_.plan_shift_fwd_m_ = std::max(0.0, get_double(value, k));
    else if (k == "plan_land_m")      planner_.plan_land_m_ = std::max(0.0, get_double(value, k));
    else if (k == "plan_cell_m")      planner_.plan_cell_m_ = std::max(2e-3, get_double(value, k));
    else if (k == "plan_adv_w")       planner_.plan_adv_w_ = std::max(0.0, get_double(value, k));
    else if (k == "hold_w")           planner_.hold_w_ = std::max(0.0, get_double(value, k));
    else if (k == "hold_back_m")      planner_.hold_back_m_ = std::max(0.0, get_double(value, k));
    else if (k == "energy_fc_hz")     energy_.fc_hz_ = std::clamp(get_double(value, k), 0.1, 20.0);
    else if (k == "energy_tail_s")    energy_.tail_s_ = std::clamp(get_double(value, k), 0.0, 3.0);
    else if (k == "lo_gain")          offset_.gain_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "lo_learn")         offset_.learn_ = std::max(0.0, get_double(value, k));
    else if (k == "lo_max_m")         offset_.max_m_ = std::clamp(get_double(value, k), 1e-3, 0.06);
    else if (k == "lo_cell_m")        offset_.cell_m_ = std::max(2e-3, get_double(value, k));
    else if (k == "at_learn")         after_.learn_ = std::max(0.0, get_double(value, k));
    else if (k == "relief")           executor_.relief_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "relief_step_m")    planner_.relief_step_m_ = std::max(1e-3, get_double(value, k));
    else if (k == "relief_cells")     planner_.relief_cells_ = std::clamp(int(get_double(value, k)), 0, 20);
    else if (k == "advance_reach_m")  executor_.advance_reach_m_ = std::max(0.0, get_double(value, k));
    else if (k == "creep_load_min")   executor_.creep_load_min_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "creep_load_relax") executor_.creep_load_relax_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "creep_v_mps")      executor_.creep_v_ = std::max(0.0, get_double(value, k));
    else if (k == "creep_max_m")      executor_.creep_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "creep_relax_v_mps") executor_.creep_relax_v_ = std::max(0.0, get_double(value, k));
    else if (k == "elev_deadband_m")  executor_.elev_deadband_m_ = std::max(0.0, get_double(value, k));
    else if (k == "elev_tau_ticks")   executor_.elev_tau_ticks_ = std::max(1.0, get_double(value, k));
    else if (k == "air_ticks_min")    executor_.air_ticks_min_ = std::max(1, int(get_double(value, k)));
    else if (k == "margin_extra_m")   floor_.margin_extra_m_ = std::max(0.0, get_double(value, k));
    else if (k == "reach_min_m")      kin_.p.reach_min_m = std::max(0.0, get_double(value, k));
    else if (k == "retreat_m")        executor_.retreat_m_ = std::max(0.0, get_double(value, k));   // 0 = no retreat (the prune's leave-one-out, 2026-11-14)
    // PRUNE-P1 (learned stepper Phase 1, 2026-11-14; operator: keep until the cleanup pass, then delete and check byte identity): (re-seed param)
    else if (k == "ik_reseed_rate_rad") executor_.ik_reseed_rate_ = std::clamp(get_double(value, k), 1e-3, 0.5);
    else if (k == "hang_ticks")       executor_.hang_ticks_ = std::max(0, int(get_double(value, k)));
    else if (k == "drag_back_m")      executor_.drag_back_m_ = std::max(0.0, get_double(value, k));
    else if (k == "free_back_m")      executor_.free_back_m_ = std::max(0.0, get_double(value, k));
    else if (k == "free_extra_m")     executor_.free_extra_m_ = std::max(0.0, get_double(value, k));
    else if (k == "free_retract_m")   executor_.free_retract_m_ = std::max(0.0, get_double(value, k));
    else if (k == "land_r_min_m")     planner_.land_r_min_m_ = std::max(0.0, get_double(value, k));
    else if (k == "ext_margin_m")     planner_.ext_margin_m_ = std::max(0.0, get_double(value, k));
    else if (k == "ext_lifting")      planner_.ext_lifting_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "overdue")          planner_.overdue_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "escape")           planner_.escape_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "escape_model")     planner_.escape_model_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "explore")          planner_.explore_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "explore_after")    planner_.explore_after_ = std::max<int64_t>(1, int64_t(get_double(value, k)));
    else if (k == "explore_shift_m")  planner_.explore_shift_m_ = std::clamp(get_double(value, k), 0.0, 0.15);
    else if (k == "explore_land_m")   planner_.explore_land_m_ = std::clamp(get_double(value, k), 0.0, 0.15);
    else if (k == "explore_bored")    planner_.explore_bored_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "inner_room_w")     planner_.inner_room_w_ = std::max(0.0, get_double(value, k));
    else if (k == "inner_room_cap_m") planner_.inner_room_cap_m_ = std::max(0.0, get_double(value, k));
    else if (k == "plan_next_first")  planner_.plan_next_first_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "ext_urgent_m")     planner_.ext_urgent_m_ = std::max(0.0, get_double(value, k));
    else if (k == "unloaded_shift_m") book_.unloaded_shift_m_ = std::max(0.0, get_double(value, k));
    else if (k == "unloaded_share")   book_.unloaded_share_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "unloaded_skips_min") book_.unloaded_skips_min_ = std::max(0, int(get_double(value, k)));
    else if (k == "unloaded_landings_min") book_.unloaded_landings_min_ = std::max(1, int(get_double(value, k)));
    else if (k == "unloaded_ticks")   book_.unloaded_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "clip_ticks")       executor_.clip_ticks_ = std::max(0, int(get_double(value, k)));
    else if (k == "miss_reacquire")   executor_.miss_reacquire_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "null_step_m")      executor_.null_step_m_ = std::max(0.0, get_double(value, k));
    else if (k == "miss_ticks")       executor_.miss_ticks_ = std::max(0, int(get_double(value, k)));
    else if (k == "front_drop_gain") executor_.front_drop_gain_ = std::max(0.0, get_double(value, k));
    else if (k == "front_drop_max_m") executor_.front_drop_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "front_drop_tau_ticks") executor_.front_drop_tau_ticks_ = std::max(1.0, get_double(value, k));
    else if (k == "front_drop_deadband") executor_.front_drop_deadband_ = std::max(0.0, get_double(value, k));
    else if (k == "depth_max_m")      executor_.depth_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "free_form")        executor_.free_form_ = std::clamp(int(get_double(value, k)), 2, 3);
    else if (k == "free_margin_m")    executor_.free_margin_m_ = std::max(0.0, get_double(value, k));
    else if (k == "free_out_m")       executor_.free_out_m_ = std::max(0.0, get_double(value, k));
    else if (k == "free_noise_m")     executor_.free_noise_m_ = std::max(0.0, get_double(value, k));
    else if (k == "face_gap_m")       planner_.face_gap_m_ = std::max(0.0, get_double(value, k));
    else if (k == "face_penalty_m")   planner_.face_penalty_m_ = std::max(0.0, get_double(value, k));
    else if (k == "ik_multistart")    executor_.ik_multistart_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "ik_switch_m")      kin_.p.ik_switch_m = std::max(0.0, get_double(value, k));
    else if (k == "ik_knee_guard")    kin_.p.knee_guard = std::clamp(get_double(value, k), 0.0, 1.0);
    // PRUNE-P1 (learned stepper Phase 1, 2026-11-14; operator: keep until the cleanup pass, then delete and check byte identity): (re-seed param)
    else if (k == "ik_reseed_ticks")  executor_.ik_reseed_ticks_ = std::max(0, int(get_double(value, k)));
    else if (k == "crouch_max_m")     executor_.crouch_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "crouch_v_mps")     executor_.crouch_v_ = std::max(0.0, get_double(value, k));
    else if (k == "crouch_relax_v_mps") executor_.crouch_relax_v_ = std::max(0.0, get_double(value, k));
    else if (k == "elev_source")      { const std::string x = get_string(value, k); if (x == "patch" || x == "landed") executor_.elev_source_ = x; }
    else if (k == "elev_max_m")       executor_.elev_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "reach_max_m")      kin_.p.reach_max_m = std::max(0.03, get_double(value, k));
    else if (k == "unreach_tol_m")    executor_.unreach_tol_m_ = std::max(1e-3, get_double(value, k));
    else if (k == "engage_min_belly_m") floor_.engage_min_belly_m_ = get_double(value, k);
    else if (k == "engage_min_tick")  floor_.engage_min_tick_ = std::max(0, int(get_double(value, k)));
    else if (k == "engage_min_contacts") floor_.engage_min_contacts_ = std::clamp(int(get_double(value, k)), 0, 4);
    else if (k == "phase_max_ticks")  executor_.phase_max_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "tempo")          { tempo_ = std::clamp(get_double(value, k), 0.1, 10.0); apply_tempo_(); }
    else if (k == "shift_v_mps")    { shift_v_base_ = std::max(0.0, get_double(value, k)); apply_tempo_(); }
    else if (k == "shift_max_m")      executor_.shift_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "margin_min_m")     floor_.margin_min_m_ = get_double(value, k);
    else if (k == "lift_clear_m")     executor_.lift_clear_m_ = std::max(0.0, get_double(value, k));
    else if (k == "lift_v_mps")     { lift_v_base_ = std::max(1e-3, get_double(value, k)); apply_tempo_(); }
    else if (k == "swing_v_mps")    { swing_v_base_ = std::max(1e-3, get_double(value, k)); apply_tempo_(); }
    else if (k == "lower_v_mps")    { lower_v_base_ = std::max(1e-3, get_double(value, k)); apply_tempo_(); }
    else if (k == "lower_fast_v_mps") { lower_fast_v_base_ = std::max(0.0, get_double(value, k)); apply_tempo_(); }
    else if (k == "lower_standoff_m") executor_.lower_standoff_m_ = std::max(0.0, get_double(value, k));
    else if (k == "lower_standoff_k") executor_.lower_standoff_k_ = std::max(0.0, get_double(value, k));
    else if (k == "land_edge_m")      executor_.land_edge_m_ = std::max(0.0, get_double(value, k));
    else if (k == "land_edge_max_m")  executor_.land_edge_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "stride_m")         executor_.stride_m_ = std::max(0.0, get_double(value, k));
    else if (k == "sink_max_m")       executor_.sink_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "lift_touch_m")     executor_.lift_touch_m_ = std::max(0.0, get_double(value, k));
    else if (k == "lift_touch_ticks") executor_.lift_touch_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "lift_touch_act")   executor_.lift_touch_act_ = get_double(value, k);
    else if (k == "lift_touch_creep") executor_.lift_touch_creep_ = get_double(value, k);
    else if (k == "touch_hold")       executor_.touch_hold_ = get_double(value, k) >= 0.5 ? 1.0 : 0.0;
    else if (k == "stall_ratio")      executor_.stall_.ratio_ = std::max(0.0, get_double(value, k));
    else if (k == "stall_ticks")      executor_.stall_.ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "stall_back")       executor_.stall_back_ = std::max(0.0, get_double(value, k));
    else if (k == "stall_toe")        executor_.stall_toe_ = std::max(0.0, get_double(value, k));
    else if (k == "stall_toe_ticks")  executor_.stall_toe_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "stall_tau_ticks")  executor_.stall_.tau_ticks_ = std::max(1.0, get_double(value, k));
    else if (k == "stall_eta")        executor_.stall_.eta_ = std::clamp(get_double(value, k), 0.0, 0.1);
    else if (k == "sag_m")            executor_.sag_.thr_m_ = std::max(0.0, get_double(value, k));
    else if (k == "sag_ticks")        executor_.sag_.ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "lm_gain")          { lm_.gain_ = std::max(0.0, get_double(value, k)); if (lm_.gain_ <= 0.0) { floor_.leg_extra_ = {}; lm_.drop(); } }   // off: the floor is margin_min_m again
    else if (k == "lm_fall_ok_m")     lm_.fall_ok_m_ = std::max(0.0, get_double(value, k));
    else if (k == "lm_max_m")         { lm_.max_m_ = std::max(0.0, get_double(value, k)); for (auto& e : floor_.leg_extra_) e = std::min(e, lm_.max_m_); }
    else if (k == "lm_ticks")         lm_.ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "lm_source")        { lm_.source_ = std::clamp(int(get_double(value, k)), 0, 2); lm_.drop(); }
    else if (k == "lm_release_ok_m")  lm_.release_ok_m_ = std::max(0.0, get_double(value, k));
    else if (k == "yank_ratio")       { executor_.yank_.ratio_ = std::max(0.0, get_double(value, k)); if (!executor_.yank_.on()) { executor_.yank_.drop(); executor_.catch_latch_ = {}; } }
    else if (k == "yank_min_deg")     executor_.yank_.min_deg_ = std::max(0.0, get_double(value, k));
    else if (k == "yank_ticks")       executor_.yank_.ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "yank_up_m")        executor_.yank_up_m_ = std::max(0.0, get_double(value, k));
    else if (k == "yank_back_m")      executor_.yank_back_m_ = std::max(0.0, get_double(value, k));
    else if (k == "yank_max")         executor_.yank_max_ = std::max(0, int(get_double(value, k)));
    else if (k == "lift_path")        executor_.lift_path_ = std::max(0.0, get_double(value, k));
    else if (k == "release_lift")     executor_.release_lift_ = std::max(0.0, get_double(value, k));
    else if (k == "face_raise_m")     { face_.step_m_ = std::max(0.0, get_double(value, k)); if (!face_.on()) executor_.face_extra_ = {}; }   // off: no raise is left behind
    else if (k == "face_raise_max_m") face_.max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "face_decay")       face_.decay_ = std::max(0.0, get_double(value, k));
    else if (k == "face_climb_m")     face_.climb_m_ = std::max(0.0, get_double(value, k));
    else if (k == "face_cur_ratio")   face_.cur_ratio_ = std::max(0.0, get_double(value, k));
    else if (k == "face_cur_min_a")   face_.cur_min_a_ = std::max(0.0, get_double(value, k));
    else if (k == "face_dur_ratio")   face_.dur_ratio_ = std::max(0.0, get_double(value, k));
    else if (k == "face_energy_ratio") face_.en_ratio_ = std::max(0.0, get_double(value, k));
    else if (k == "face_legs")        face_.legs_ = std::clamp(int(get_double(value, k)), 0, 15);
    else if (k == "face_hold")        { face_.hold_n_ = std::max(0, int(get_double(value, k))); if (face_.hold_n_ == 0) face_.hold_left_ = {}; }
    else if (k == "release_max_m")    executor_.release_max_m_ = std::max(0.0, get_double(value, k));
    else if (k == "release_ticks")    executor_.release_ticks_ = std::max(1, int(get_double(value, k)));
    else if (k == "tilt_disengage")   floor_.tilt_disengage_ = std::clamp(get_double(value, k), 0.0, 1.0);
    else if (k == "dt_s")             executor_.dt_ = std::max(1e-3, get_double(value, k));
    else if (k == "ik_iters")         kin_.p.ik_iters = std::clamp(int(get_double(value, k)), 1, 32);
    else if (k == "ik_damping_m")     kin_.p.ik_damping_m = std::max(1e-4, get_double(value, k));
    else if (k == "ik_step_max_rad")  kin_.p.ik_step_max_rad = std::max(1e-3, get_double(value, k));
    else if (k == "ik_tol_m")         kin_.p.ik_tol_m = std::max(1e-4, get_double(value, k));
}

void PoseSequencer::handle(std::string const& which, int idx, MessagePtr p) {
    if (!input_allowed(p->producer_id)) return;
    if (which == "gait") {
        auto a = std::dynamic_pointer_cast<const ActionOut>(p);
        if (!a || idx < 0 || idx >= 12) return;
        in_.gait_u_[size_t(idx)] = a->accel; in_.have_gait_ = true; return;
    }
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
    if (!pt) return;
    auto const& v = pt->values;
    if (which == "model" && v.size() >= kModelFloats) { kin_.set_model(v.data(), std::size_t(v.size())); }   // the leg model: body::LegSolver
    else if (which == "sens" && v.size() >= 2) { in_.bored_ = v[1]; in_.have_bored_ = true; }
    else if (which == "support" && v.size() >= 26) { for (int i = 0; i < 26; ++i) in_.support_[size_t(i)] = v[i]; in_.have_support_ = true; }
    else if (which == "patch" && v.size() >= 4) {
        const int N = int(v[0]); if (N < 2 || v.size() < 4 + 2 * N * N) return;
        in_.N_ = N; in_.cell_ = std::max(1e-3, double(v[1])); in_.patch_.assign(v.data(), v.data() + 4 + 2 * N * N); in_.have_patch_ = true;
    }
    else if (which == "xz" && v.size() >= 8) { for (int i = 0; i < 8; ++i) in_.xz_[size_t(i)] = v[i]; in_.have_xz_ = true; }
    else if (which == "y" && v.size() >= 4) { for (int i = 0; i < 4; ++i) in_.y_[size_t(i)] = v[i]; in_.have_y_ = true; }
    else if (which == "contact" && v.size() >= 4) { for (int i = 0; i < 4; ++i) in_.contact_[size_t(i)] = v[i]; in_.have_contact_ = true; }
    else if (which == "load" && v.size() >= 4) { for (int i = 0; i < 4; ++i) in_.load_[size_t(i)] = v[i]; in_.have_load_ = true; }
    else if (which == "belly" && v.size() >= 1) { in_.belly_ = v[0]; in_.have_belly_ = true; }
    else if (which == "current" && v.size() >= 1) { executor_.stall_.sample(double(v[0])); if (face_.on()) face_.sample(double(v[0])); }
    else if (which == "odom" && v.size() >= 3) { in_.odom_in_ = {v[0], v[1], v[2]}; in_.have_odom_in_ = true; }
    else if (which == "imu" && v.size() >= 6) { for (int i = 0; i < 6; ++i) in_.imu_[size_t(i)] = v[i]; in_.have_imu_ = true; }
    else if (which == "up" && v.size() >= 3) { const double n = std::sqrt(double(v[0]) * v[0] + double(v[1]) * v[1] + double(v[2]) * v[2]); if (n > 0.5) { in_.up_ = {v[0] / n, v[1] / n, v[2] / n}; in_.have_up_ = true; } }
}

void PoseSequencer::publish(uint64_t tick_id) {
    auto out = std::make_shared<ProprioToken>();
    out->tick_id = tick_id; out->producer_id = id().empty() ? std::string("pose_sequencer") : std::string(id()); out->sensor = "pose";
    out->values = Eigen::VectorXf::Zero(13);
    out->values[0] = engage_level_;
    for (int i = 0; i < 4; ++i) { const auto u = kin_.u_of_angles(i, executor_.angles_[size_t(i)]); for (int j = 0; j < 3; ++j) out->values[1 + 3 * i + j] = float(u[size_t(j)]); }
    bus_->publish(output_topic_, out);
}

void PoseSequencer::tick(uint64_t tick_id) {
    executor_.sense(tick_id);   // the tick and the leaky bearing estimate
    // the FK check against the body's own toes (the model is the body's; this is the wiring's check), from the gait's command
    if (kin_.ready() && in_.have_gait_ && in_.have_xz_ && in_.have_y_ && executor_.phase_ == Phase::Idle) {
        double e = 0.0;
        for (int i = 0; i < 4; ++i) {
            const Vec3f toe = kin_.toe_of(i, kin_.angles_of_u(i, {in_.gait_u_[size_t(3 * i)], in_.gait_u_[size_t(3 * i + 1)], in_.gait_u_[size_t(3 * i + 2)]}));
            e += std::hypot(double(toe.x) - in_.xz_[size_t(2 * i)], double(toe.z) - in_.xz_[size_t(2 * i + 1)]) / 4.0;
        }
        fk_err_ema_ += 0.02 * (e - fk_err_ema_);
    }
    if (engage_follow_ >= 0.5 && have_engage_cmd_ && engage_ != engage_cmd_) { engage_ = engage_cmd_; ++follow_sets_; }   // the selection has the legs
    const bool upright = floor_.upright(in_);
    const bool want = engage_ > 0.0 && kin_.ready() && upright;
    if (!upright && executor_.phase_ != Phase::Idle) ++disengaged_tilt_;
    if (want && executor_.phase_ == Phase::Idle) {   // from a standing body only
        int n_contact = 0; if (in_.have_contact_) for (int i = 0; i < 4; ++i) n_contact += executor_.bearing(i);
        const bool standing = floor_.standing(int64_t(tick_id), in_, n_contact, !belly_topic_.empty());
        if (standing) { executor_.engage_now(tick_id); planner_.pred_leg_ = -1; }
    }
    // the rhythm's own pose, learned from what it commands while it alone holds the legs and the body is up (handback_stand 2)
    if (handback_stand_ >= 2.0 && executor_.phase_ == Phase::Idle && engage_level_ <= 0.0f && in_.have_gait_ && upright && int64_t(tick_id) >= int64_t(floor_.engage_min_tick_)) {
        ++pose_n_; const double a = 1.0 / double(std::min<int64_t>(pose_n_, int64_t(handback_pose_tau_ticks_)));
        for (int j = 0; j < 12; ++j) pose_mean_[size_t(j)] += a * (double(in_.gait_u_[size_t(j)]) - pose_mean_[size_t(j)]);
    }
    if (!want && executor_.phase_ != Phase::Idle) {
        if (!(handback_stand_ > 0.0 && upright && kin_.ready())) { executor_.phase_ = Phase::Idle; executor_.leg_ = -1; }   // off, or the body is going over: at once
        else if (executor_.phase_ != Phase::Return) {   // the hand-back asked for: to a stand first
            std::array<Vec3f, 4> places = executor_.neutral_; double h = 0.0;
            if (handback_stand_ >= 2.0 && pose_n_ >= 100) {   // the rhythm's pose is known: its toes' places and its height
                for (int i = 0; i < 4; ++i) {
                    const Vec3f toe = kin_.toe_of(i, kin_.angles_of_u(i, {pose_mean_[size_t(3 * i)], pose_mean_[size_t(3 * i + 1)], pose_mean_[size_t(3 * i + 2)]}));
                    places[size_t(i)] = toe; h -= 0.25 * double(toe.y);
                }
            }
            executor_.return_now(places, h);
        }
    }
    const float ramp = 1.0f / float(engage_ramp_ticks_);
    engage_level_ = std::clamp(engage_level_ + (executor_.phase_ != Phase::Idle ? ramp : -ramp), 0.0f, 1.0f);
    if (executor_.phase_ != Phase::Idle) {
        ++ticks_engaged_;
        executor_.step_machine();
        executor_.hold_stance();
        executor_.solve_ik();
        if (offset_.on()) offset_.absorb(executor_);   // a step that landed this tick is learned from
    }
    if (executor_.stall_.on() || executor_.sag_.on()) executor_.shadow_sense();   // the shadow instruments (they read only); also while idle, where an open observation is dropped
    if (lm_.on()) lm_.observe(executor_.phase_, executor_.leg_, executor_.toe_tgt_, in_, floor_.leg_extra_);   // the learned per-leg margin: the step just taken raises or lowers its leg's floor
    if (after_.on()) after_.observe(executor_, planner_, in_, book_);   // the after-touch record (reads only); also while idle, where it drops an open record
    if (in_.have_imu_ && in_.have_up_) {   // the forward-acceleration energy per step (reads only)
        const Phase ph = executor_.phase_;
        energy_.observe(double(in_.imu_[2]), double(in_.up_[2]), ph == Phase::Lift || ph == Phase::Swing || ph == Phase::Lower, executor_.leg_, executor_.dt_);
        if (energy_.steps_ != energy_steps_fed_) {   // a step window closed: the step-energy margin learns from it (lm_source 2)
            energy_steps_fed_ = energy_.steps_;
            const bool delivered = executor_.lm_waived_ == lm_waived_fed_; lm_waived_fed_ = executor_.lm_waived_;
            if (lm_.on()) lm_.energy(energy_.last_leg_, energy_.last_back_, energy_.base_back_, floor_.leg_extra_, delivered);
        }
    }
    if (face_.on()) {   // the stopped swing raises the next (2026-11-30): judged after the step and its energy; the executor reads the raise at its next step
        const Phase ph = executor_.phase_;
        face_.observe(int64_t(tick_id), ph == Phase::Idle, ph == Phase::Lift || ph == Phase::Swing || ph == Phase::Lower, executor_.leg_, in_.gravity_h(executor_.lift_from_),
                      executor_.outcome_seq_, executor_.outcome_.leg, executor_.outcome_.touched, in_.gravity_h(executor_.outcome_.land),
                      energy_.steps_, energy_.last_leg_, energy_.last_ms_, energy_.base_ms_, executor_.dt_,
                      executor_.face_short_, executor_.face_dt_, executor_.leg_ >= 0 ? executor_.face_cap_[size_t(std::clamp(executor_.outcome_.leg, 0, 3))] : 1.0);
        executor_.face_extra_ = face_.raise_;
    }
    if (!odom_out_topic_.empty()) {   // the odometry: the sequencer's own while engaged, the body's passed through otherwise
        if (executor_.phase_ == Phase::Idle || !odom_anchored_) { if (in_.have_odom_in_) { executor_.px_ = in_.odom_in_[0]; executor_.py_ = in_.odom_in_[1]; } odom_anchored_ = in_.have_odom_in_; }
        auto od = std::make_shared<ProprioToken>();
        od->tick_id = tick_id; od->producer_id = id().empty() ? std::string("pose_sequencer") : std::string(id()); od->sensor = "odom_seq";
        od->values = Eigen::VectorXf(3); od->values[0] = float(executor_.px_); od->values[1] = float(executor_.py_); od->values[2] = float(in_.have_odom_in_ ? in_.odom_in_[2] : 0.0);
        bus_->publish(odom_out_topic_, od);
    }
    if (!touch_topic_.empty() && in_.have_contact_) {   // the contact the memories read: the pad, or a touch found by the body's rise
        auto tc = std::make_shared<ProprioToken>();
        tc->tick_id = tick_id; tc->producer_id = id().empty() ? std::string("pose_sequencer") : std::string(id()); tc->sensor = "foot_touch";
        tc->values = Eigen::VectorXf(4); for (int i = 0; i < 4; ++i) tc->values[i] = (in_.contact_[size_t(i)] > 0.5f || executor_.lift_latch_[size_t(i)] || executor_.catch_latch_[size_t(i)] > 0) ? 1.0f : 0.0f;   // the yank's catch is a touch of the world too
        bus_->publish(touch_topic_, tc);
    }
    for (auto& c : executor_.catch_latch_) if (c > 0) --c;
    if (!outcome_topic_.empty() && executor_.outcome_seq_ != outcome_published_) {   // a step has landed since the last tick: its outcome
        outcome_published_ = executor_.outcome_seq_;
        auto oc = std::make_shared<ProprioToken>(); const auto f = executor_.outcome_.floats();
        oc->tick_id = tick_id; oc->producer_id = id().empty() ? std::string("pose_sequencer") : std::string(id()); oc->sensor = "step_outcome";
        oc->values = Eigen::VectorXf(int(f.size())); for (int i = 0; i < int(f.size()); ++i) oc->values[i] = f[size_t(i)];
        bus_->publish(outcome_topic_, oc);
    }
    if (engage_level_ > 0.0f || executor_.phase_ != Phase::Idle || engage_ > 0.0) publish(tick_id);
    else if (!output_topic_.empty()) {   // engage 0: the socket sees 0 and the gait is untouched
        auto out = std::make_shared<ProprioToken>();
        out->tick_id = tick_id; out->producer_id = id().empty() ? std::string("pose_sequencer") : std::string(id()); out->sensor = "pose";
        out->values = Eigen::VectorXf::Zero(13); bus_->publish(output_topic_, out);
    }
}

nlohmann::json PoseSequencer::diag_snapshot() const {
    nlohmann::json room = nlohmann::json::array();   // Phase 2's room measure: per leg [ext slack (m), knee to straight, knee to fold, hip1 to its stop, hip2 to its stop]
    for (int i = 0; i < 4; ++i) { const auto r = kin_.room(i, executor_.angles_[size_t(i)]); room.push_back({r.ext_m, r.knee_straight, r.knee_fold, r.hip1, r.hip2}); }
    nlohmann::json tg = nlohmann::json::array(), st = nlohmann::json::array(), gh = nlohmann::json::array(), nt = nlohmann::json::array(), sc = nlohmann::json::array(), uu = nlohmann::json::array();
    for (int i = 0; i < 4; ++i) { const auto u = kin_.u_of_angles(i, executor_.angles_[size_t(i)]); uu.push_back({u[0], u[1], u[2]}); }
    for (int i = 0; i < 4; ++i) { tg.push_back({executor_.toe_tgt_[size_t(i)].x, executor_.toe_tgt_[size_t(i)].y, executor_.toe_tgt_[size_t(i)].z}); st.push_back(executor_.steps_[size_t(i)]); gh.push_back(executor_.ground_h_[size_t(i)]);
                                  nt.push_back({executor_.neutral_[size_t(i)].x, executor_.neutral_[size_t(i)].z}); sc.push_back(planner_.score_[size_t(i)]); }
    nlohmann::json out = nlohmann::json{{"phase", phase_name(executor_.phase_)}, {"phase_id", int(executor_.phase_)}, {"leg", executor_.leg_}, {"engage", engage_level_}, {"model", kin_.ready()}, {"support", in_.have_support_},
                          {"patch", in_.have_patch_}, {"steps", st}, {"cycles", executor_.cycles_}, {"shift_exhausted", executor_.shift_exhausted_}, {"shift_ticks", executor_.shift_ticks_},
                          {"disengaged_tilt", disengaged_tilt_}, {"lower_sunk", executor_.lower_sunk_}, {"phase_timeouts", executor_.phase_timeouts_}, {"engaged_at", executor_.engaged_at_},
                          {"landings", executor_.landings_}, {"missed", executor_.missed_}, {"land_h_rejected", executor_.land_h_rejected_}, {"fast_ticks", executor_.fast_ticks_}, {"slow_ticks", executor_.slow_ticks_}, {"edge_moves", executor_.edge_moves_}, {"edge_stuck", executor_.edge_stuck_}, {"land_sigma", executor_.land_sigma_}, {"blocked_leg", executor_.blocked_leg_}, {"advance_yields", executor_.advance_yields_}, {"relief_steps", executor_.relief_steps_}, {"plans", planner_.plans_}, {"lower_fold_ticks", executor_.lower_fold_ticks_}, {"crouch", executor_.crouch_}, {"reseeds", executor_.reseeds_}, {"multistarts", kin_.multistarts}, {"face_penalties", planner_.face_penalties_}, {"front_drop", executor_.front_drop_}, {"clips", executor_.clips_}, {"unload_shifts", planner_.unload_shifts_}, {"land_r_rejects", planner_.land_r_rejects_}, {"ext_rejects", planner_.ext_rejects_}, {"ext_lift_rejects", planner_.ext_lift_rejects_}, {"overdue", {planner_.overdue_decisions_, planner_.overdue_rejects_, planner_.urgent_jumps_, planner_.urgent_fails_}}, {"skip_nomargin", planner_.skip_nomargin_}, {"skip_noland", planner_.skip_noland_}, {"skip_miss", planner_.skip_miss_}, {"block", planner_.block_}, {"next_lift", planner_.next_lift_}, {"drift", planner_.drift_}, {"drift_cause", planner_.drift_cause_}, {"drift_mag", planner_.drift_mag_}, {"drift_mag_all", planner_.drift_mag_all_}, {"reloc_n", executor_.reloc_n_}, {"reloc_sum", executor_.reloc_sum_}, {"reloc_top", executor_.reloc_top_}, {"reloc_off", executor_.reloc_off_}, {"reloc_resid", executor_.reloc_resid_}, {"block_d", planner_.block_d_}, {"block_short", planner_.block_short_}, {"ext", {kin_.ext_slack(0, executor_.toe_tgt_[0]), kin_.ext_slack(1, executor_.toe_tgt_[1]), kin_.ext_slack(2, executor_.toe_tgt_[2]), kin_.ext_slack(3, executor_.toe_tgt_[3])}}, {"ext_fk", {ext_slack_fk(0), ext_slack_fk(1), ext_slack_fk(2), ext_slack_fk(3)}}, {"null_steps", executor_.null_steps_}, {"miss_skips", planner_.miss_skips_}, {"miss_count", {executor_.miss_count_[0], executor_.miss_count_[1], executor_.miss_count_[2], executor_.miss_count_[3]}}, {"depth_caps", executor_.depth_caps_}, {"free_out", {executor_.free_out_dx_, executor_.free_out_dy_}}, {"branch_switches", kin_.branch_switches}, {"hangs", executor_.hangs_}, {"hangs_by_contact", executor_.hangs_by_contact_}, {"hangs_by_drag", executor_.hangs_by_drag_}, {"swing_d_fwd", executor_.swing_d_fwd_}, {"a_lin_z_ema", executor_.a_lin_z_ema_}, {"crouch_ticks", executor_.crouch_ticks_}, {"elev_landed", {executor_.elev_landed_[0], executor_.elev_landed_[1], executor_.elev_landed_[2], executor_.elev_landed_[3]}}, {"plan_skips", planner_.plan_skips_}, {"plan_none", planner_.plan_none_}, {"plan_reached", executor_.plan_reached_}, {"plan_shift", {executor_.plan_sx_, executor_.plan_sz_}}, {"plan_score", executor_.plan_score_}, {"relief_none", executor_.relief_none_}, {"relief_for", executor_.relief_for_}, {"creep_load_ticks", executor_.creep_load_ticks_}, {"creep", {executor_.creep_[0], executor_.creep_[1], executor_.creep_[2], executor_.creep_[3]}}, {"settle_ticks", executor_.settle_ticks_}, {"obstacle_hits", executor_.obstacle_hits_}, {"resets_seen", resets_seen_}, {"odom", {executor_.px_, executor_.py_}}, {"yaw_err", executor_.yaw_err_}, {"shift_blocked", executor_.shift_blocked_}, {"retreats", executor_.retreats_}, {"shift_d", {executor_.shift_dx_, executor_.shift_dz_}}, {"steps_no_advance", executor_.steps_no_advance_}, {"deadlock_ticks", executor_.deadlock_ticks_}, {"turns_passed", executor_.turns_passed_}, {"creep", {executor_.creep_[0], executor_.creep_[1], executor_.creep_[2], executor_.creep_[3]}}, {"bear", {executor_.bear_[0], executor_.bear_[1], executor_.bear_[2], executor_.bear_[3]}}, {"land_err", executor_.land_err_last_}, {"land_rms", std::sqrt(executor_.land_err_ms_)}, {"elev", {executor_.elev_[0], executor_.elev_[1], executor_.elev_[2], executor_.elev_[3]}}, {"ik_err", executor_.ik_err_ema_}, {"fk_err", fk_err_ema_}, {"ticks_engaged", ticks_engaged_},
                          {"toe_tgt", tg}, {"u", uu}, {"ground_h", gh}, {"neutral", nt}, {"score", sc}, {"air_ticks", {executor_.air_ticks_[0], executor_.air_ticks_[1], executor_.air_ticks_[2], executor_.air_ticks_[3]}}, {"lift_h", executor_.lift_h_}, {"land_h", executor_.land_h_}, {"shift_acc", executor_.shift_acc_}, {"phase_ticks", executor_.phase_ticks_}, {"room", room}, {"outcome", executor_.outcome_.floats()}};
    if (planner_.explore_ > 0.0) out["explore"] = {double(planner_.ex_episodes_), double(planner_.ex_hyps_), double(planner_.ex_freed_), double(planner_.ex_freed_shift_), double(planner_.ex_none_), double(planner_.ex_two_), planner_.ex_err_n_ > 0 ? 1000.0 * planner_.ex_err_sum_ / double(planner_.ex_err_n_) : 0.0, double(planner_.ex_R_), double(planner_.ex_tried_.size())};   // only when on: [episodes, hypotheses, freed, freed by the wide shift alone, none, ranked by a 2nd landing, mean |prediction error| mm, open R, tried]
    if (planner_.escape_ > 0.0) out["escape"] = {double(planner_.escape_n_), double(planner_.escape_next_[0]), double(planner_.escape_next_[1]), double(planner_.escape_next_[2])};   // only when on: [escape landings, the next decision stepped the freed leg, stepped another, found it refused]
    if (planner_.inner_room_w_ > 0.0) out["inner_room"] = {double(planner_.inner_room_n_), double(planner_.inner_room_tight_), planner_.inner_room_sum_};   // only when on: [plans, of them leaving a planted toe inside the cap, summed smallest room (m)]
    if (planner_.hold_w_ > 0.0) out["hold"] = {planner_.hold_ex_, planner_.hold_ez_, planner_.hold_set_ ? 1.0 : 0.0};   // only when on: the drift in the body frame (lat, fwd, m) and whether the hold is armed
    if (planner_.plan_model_margin_ > 0.0) out["plan_model_margin"] = {double(planner_.model_bias_n_), planner_.model_bias_sum_};   // only when on: [decisions with the model's margin > 1 mm below the geometric one, the summed shortfall m]
    if (executor_.heading_offset_set_) out["heading"] = {executor_.heading_offset_, in_.have_odom_in_ ? double(in_.odom_in_[2]) : 0.0, executor_.yaw_ref_, double(executor_.heading_room_skips_)};   // only once a turn target was set: [the target offset, the body's yaw, the reference]
    if (kin_.p.knee_guard > 0.0) out["knee_guard"] = {kin_.knee_retries, kin_.knee_unsolved};   // only when the guard is on (the default diag is unchanged)
    if (!engage_topic_.empty()) out["follow"] = {engage_follow_, engage_cmd_, double(follow_sets_), engage_};
    if (executor_.lift_touch_m_ > 0.0) {   // the lift touch (2026-11-22), only when it is on (the default diag is unchanged)
        // [landings it ended, creeps it ended, landings the pad ended first, shadow: lowerings it would have ended, of those the pad then ended, of those that sank to the bound, creeps it would have ended]
        out["lift_touch"] = {executor_.lift_touches_, executor_.lift_creep_touches_, executor_.lift_pad_first_, executor_.lift_shadow_fires_, executor_.lift_shadow_first_, executor_.lift_shadow_sunk_, executor_.lift_shadow_creep_};
        // [the rise at the last landing (m), its running mean over the pad's landings, how far the last lift touch went back up (m), the rise now]
        out["lift_rise"] = {executor_.lift_rise_last_, executor_.lift_rise_pad_ema_, executor_.lift_back_last_, executor_.lt_.rise};
        out["lift_latch"] = {executor_.lift_latch_[0] ? 1 : 0, executor_.lift_latch_[1] ? 1 : 0, executor_.lift_latch_[2] ? 1 : 0, executor_.lift_latch_[3] ? 1 : 0};
    }
    if (executor_.touch_hold_ > 0.5) {   // the touch holds (2026-11-22), only when it is on (the default diag is unchanged)
        out["touch_hold"] = {executor_.hold_[0] ? 1 : 0, executor_.hold_[1] ? 1 : 0, executor_.hold_[2] ? 1 : 0, executor_.hold_[3] ? 1 : 0};
        out["touch_hold_silent"] = {executor_.hold_silent_ticks_[0], executor_.hold_silent_ticks_[1], executor_.hold_silent_ticks_[2], executor_.hold_silent_ticks_[3]};   // ticks each held toe's pad estimate said "not bearing"
    }
    if (executor_.stall_.on()) {   // the stall sense in shadow (2026-11-23), only when it is on (the default diag is unchanged)
        const auto& q = executor_.stall_;
        // [episodes, ticks in them, in one now, the filtered current (A), its running median (A), the last episode's peak (A), its leg, its phase (0 shift 1 lift 2 swing 3 lower), medians learned afresh, current samples seen]
        out["stall"] = {double(q.episodes_), double(q.ticks_on_), q.on_ ? 1.0 : 0.0, q.i_f_, q.med_, q.peak_last_, double(q.last_leg_), double(q.last_ph_), double(q.relearns_), q.have_ ? 1.0 : 0.0};
        out["stall_by"] = q.by_;         // episodes by [leg x (lift, swing, lower)], the leg in the stepper's order
        out["stall_shift"] = q.shift_;   // episodes that began in a shift, by the leg whose turn it was
        if (executor_.stall_back_ > 0.0)   // the stall takes the shift back (2026-11-23): [backs begun, from a shift, from a lift, third stalls left alone, stalls in a swing or a lowering (counted only), lifts begun after a back, ticks spent going back, metres taken back, going back now]
            out["stall_back"] = {double(executor_.sb_backs_), double(executor_.sb_from_shift_), double(executor_.sb_from_lift_), double(executor_.sb_stood_down_), double(executor_.sb_other_), double(executor_.sb_went_), double(executor_.sb_ticks_), executor_.sb_dist_, executor_.sb_backing_ ? 1.0 : 0.0};
        if (executor_.stall_toe_ > 0.0)   // the stepping toe's stall (2026-11-23): [responses, in a lift, in a swing, in a lowering, thirds left alone, of them set down where the toe stood (never free), metres the target went back]
            out["stall_toe"] = {double(executor_.st_n_), double(executor_.st_lift_), double(executor_.st_swing_), double(executor_.st_lower_), double(executor_.st_left_), double(executor_.st_stood_), executor_.st_dist_};
    }
    if (energy_.seen())   // [last leg, last mean-square, its backward share, its ticks, steps, baseline, per-leg means x4, the baseline's backward share] (m^2/s^4)
        out["acc_e"] = {double(energy_.last_leg_), energy_.last_ms_, energy_.last_back_, double(energy_.last_n_), double(energy_.steps_), energy_.base_ms_,
                        energy_.leg_ms_[0], energy_.leg_ms_[1], energy_.leg_ms_[2], energy_.leg_ms_[3], energy_.base_back_};
    if (executor_.yank_.on()) {   // the yank (2026-11-24), only when it is on: [yanks per leg x4, by the attitude, by the current, re-lifts spent, the free swings' median (deg), the threshold now (deg), free swings learned]
        const auto& y = executor_.yank_;
        out["yank"] = {double(executor_.yanks_[0]), double(executor_.yanks_[1]), double(executor_.yanks_[2]), double(executor_.yanks_[3]), double(executor_.yank_by_imu_), double(executor_.yank_by_cur_), double(executor_.yank_gave_up_), y.med_, y.threshold(), double(y.n_)};
    }
    if (executor_.release_lift_ > 0.0) {   // the release: [lifts judged, released, raised, ticks risen past the plan, capped, mean rise at release m, mean raise m]
        const auto& e = executor_;
        out["release"] = {double(e.rl_armed_n_), double(e.rl_released_n_), double(e.rl_raised_n_), double(e.rl_rising_ticks_), double(e.rl_capped_n_),
                          e.rl_released_n_ > 0 ? e.rl_rise_sum_ / double(e.rl_released_n_) : 0.0, e.rl_raised_n_ > 0 ? e.rl_raise_sum_ / double(e.rl_raised_n_) : 0.0};
    }
    if (face_.on()) {   // the stopped swing raises the next (2026-11-30), only when it is on: [swings judged, flagged, by the current, by the time, by the shake, climbs, climbs after a raise, lifts raised, their mean raise (m), the medians: current rise (A), time (s), shake (x stance), swings dropped, judged without the energy, the last swing's flags (1 current 2 time 4 shake 8 climbed), its leg]
        const auto& f = face_;
        out["face"] = {double(f.judged_), double(f.flagged_), double(f.by_cur_), double(f.by_dur_), double(f.by_en_), double(f.climbs_), double(f.climbs_raised_), double(executor_.face_raised_),
                       executor_.face_raised_ > 0 ? executor_.face_raise_sum_ / double(executor_.face_raised_) : 0.0, f.medc_[0][0], f.medc_[0][1], f.medc_[0][2], double(f.dropped_), double(f.no_energy_), double(f.last_flags_), double(f.last_leg_), double(executor_.face_shorts_), double(f.nc_[1])};   // ... raised swings learned (the raised class)   // ... and raised lifts that fell short of the reach
        out["face_raise"] = f.raise_; out["face_refused"] = f.refused_;
        if (f.hold_n_ > 0) out["face_hold"] = {double(f.holds_), double(f.releases_), double(f.hold_expired_), double(f.hold_left_[0]), double(f.hold_left_[1])};   // climbs that held, released by a rear climb, ran out; the front legs' swings left
    }
    if (executor_.lift_path_ > 0.0) out["lift_path"] = {double(executor_.path_raises_), executor_.path_raises_ > 0 ? executor_.path_raise_sum_ / double(executor_.path_raises_) : 0.0};   // [lifts raised by the path, their mean raise (m)]
    if (lm_.on()) {   // the learned per-leg margin (2026-11-24), only when it is on; per leg, flat keys: [extra over margin_min_m (m), steps learned, of them over fall_ok, summed fall (m), last fall (m)]
        out["lm_extra"] = floor_.leg_extra_; out["lm_waived"] = executor_.lm_waived_; out["lm_n"] = lm_.n_; out["lm_tipped"] = lm_.tipped_; out["lm_sum"] = lm_.sum_; out["lm_last"] = lm_.last_; if (lm_.source_ == 1) { out["lm_source"] = 1; out["lm_silent"] = lm_.silent_; } else if (lm_.source_ == 2) { out["lm_source"] = 2; out["lm_held"] = lm_.held_; }
    }
    if (executor_.sag_.on()) {   // the planted corner's sag in shadow (2026-11-23), only when it is on; per leg, flat keys
        const auto& g = executor_.sag_;
        out["sag_n_pad"] = g.n_pad_; out["sag_n_sil"] = g.n_sil_; out["sag_sum_pad"] = g.sum_pad_; out["sag_sum_sil"] = g.sum_sil_; out["sag_max_pad"] = g.max_pad_; out["sag_max_sil"] = g.max_sil_;
        out["sag_fire_pad"] = g.fire_pad_; out["sag_fire_sil"] = g.fire_sil_; out["sag_woke_sil"] = g.woke_sil_; out["sag_fire_woke"] = g.fire_woke_;
        out["sag_n_lift"] = g.n_lift_; out["sag_sum_lift"] = g.sum_lift_; out["sag_max_lift"] = g.max_lift_; out["sag_now"] = g.sag_;
        out["sag_hist_pad"] = g.hist_pad_; out["sag_hist_sil"] = g.hist_sil_; out["sag_hist_lift"] = g.hist_lift_;   // the falls by size, all legs: under 2.5, 5, 10, 15, 20, 30 mm, and above
    }
    if (handback_stand_ > 0.0) out["handback"] = {double(executor_.returns_), double(executor_.return_ticks_), double(executor_.return_timeouts_), double(executor_.return_lowered_), executor_.ret_h_, double(pose_n_)};   // only when on: [returns, ticks in them, timed out, toes lowered, the height offset, the rhythm's pose ticks]
    if (after_.on()) { const nlohmann::json at = after_.diag(); for (auto const& [k, v] : at.items()) out["at_" + k] = v; }   // only when on; flat keys (the host drops a nested object)
    if (offset_.on()) { const nlohmann::json lo = offset_.diag(); for (auto const& [k, v] : lo.items()) out["lo_" + k] = v; }   // only when the layer is on (the default diag is unchanged); flat keys, because the host passes scalars and arrays to the body and drops a nested object
    return out;
}

// THE SNAPSHOT (2026-11-28, brain persistence).  "lo" / "at": the learned layers' models, each while it is on (as before).
// "persist": the rest of the run-time state, by component -- what is learned, the running statistics and the instruments' books
// (restored always) -- and under persist.episode what describes the body and the step NOW (the phase machine, the held targets,
// the plan, the odometry and the heading reference, the engage ramp, the timers and latches), restored only when present: a
// snapshot with the episode stripped loads as a carried brain on a freshly placed body.  The sensor caches are not saved (the
// bus replay refills them before restore).
nlohmann::json PoseSequencer::snapshot_state() const {
    using nlohmann::json;
    json j{{"version", 1}};
    if (offset_.on()) j["lo"] = offset_.snapshot();
    if (after_.on()) j["at"] = after_.snapshot();
    json p = json::object(), ep = json::object();
    {   // the shell's own
        json k = json::object(), e = json::object();
        SP_PUT(k, follow_sets_); SP_PUT(k, resets_seen_); SP_PUT(k, pose_mean_); SP_PUT(k, pose_n_); SP_PUT(k, disengaged_tilt_); SP_PUT(k, fk_err_ema_); SP_PUT(k, ticks_engaged_);
        SP_PUT(k, rng_); SP_PUT(k, energy_steps_fed_); SP_PUT(k, lm_waived_fed_); SP_PUT(k, outcome_published_);
        SP_PUT(e, engage_); SP_PUT(e, odom_anchored_); SP_PUT(e, engage_level_);
        p["mod"] = k; ep["mod"] = e;
    }
    { json k = json::object(), e = json::object(); executor_.save(k, e); p["exec"] = k; ep["exec"] = e; }
    { json k = json::object(), e = json::object(); planner_.save(k, e); p["plan"] = k; ep["plan"] = e; }
    { json e = json::object(); book_.save(e); ep["book"] = e; }
    { json k = json::object(); floor_.save(k); p["floor"] = k; }
    { json k = json::object(), e = json::object(); lm_.save(k, e); p["lm"] = k; ep["lm"] = e; }
    { json k = json::object(), e = json::object(); energy_.save(k, e); p["energy"] = k; ep["energy"] = e; }
    if (face_.on()) { json k = json::object(), e = json::object(); face_.save(k, e); k["face_raised"] = executor_.face_raised_; k["face_raise_sum"] = ogma::persist::jnum(executor_.face_raise_sum_); p["face"] = k; ep["face"] = e; }
    if (!offset_.on()) p["lo_model"] = offset_.snapshot();   // the model kept while the layer is off (it may have learned before)
    if (!after_.on()) p["at_model"] = after_.snapshot();
    { json k = json::object(), e = json::object(); offset_.save_extra(k, e); p["lo"] = k; ep["lo"] = e; }
    { json k = json::object(), e = json::object(); after_.save_extra(k, e); p["at"] = k; ep["at"] = e; }
    p["kin"] = kin_.snapshot();
    p["episode"] = ep;
    j["persist"] = p;
    return j;
}
void PoseSequencer::restore_state(nlohmann::json const& s) {
    using nlohmann::json;
    if (!s.is_object()) return;
    auto sub = [](const json* o, const char* k) -> const json* { if (!o || !o->is_object()) return nullptr; auto it = o->find(k); return it == o->end() ? nullptr : &*it; };
    const json* p = sub(&s, "persist");
    // the models: "lo" / "at" (written while on) into a layer that is on, as before (a carried model is ignored while the layer
    // is off); a snapshot taken with the layer off carries its model as persist.lo_model / at_model instead
    if (s.contains("lo")) { if (offset_.on()) offset_.restore(s.at("lo")); } else if (const json* m = sub(p, "lo_model")) offset_.restore(*m);
    if (s.contains("at")) { if (after_.on()) after_.restore(s.at("at")); } else if (const json* m = sub(p, "at_model")) after_.restore(*m);
    if (!p) return;   // a snapshot from before 2026-11-28: the models only
    const json none = json::object();
    const json* ep = sub(p, "episode");
    auto keep_of = [&](const char* k) -> const json& { const json* q = sub(p, k); return q ? *q : none; };
    auto ep_of = [&](const char* k) -> const json* { if (!ep) return nullptr; const json* q = sub(ep, k); return q ? q : &none; };
    {
        const json& k = keep_of("mod");
        SP_GET(k, follow_sets_); SP_GET(k, resets_seen_); SP_GET(k, pose_mean_); SP_GET(k, pose_n_); SP_GET(k, disengaged_tilt_); SP_GET(k, fk_err_ema_); SP_GET(k, ticks_engaged_);
        SP_GET(k, rng_); SP_GET(k, energy_steps_fed_); SP_GET(k, lm_waived_fed_); SP_GET(k, outcome_published_);
        if (const json* e = ep_of("mod")) { SP_GET(*e, engage_); SP_GET(*e, odom_anchored_); SP_GET(*e, engage_level_); }
    }
    executor_.load(keep_of("exec"), ep_of("exec"));
    planner_.load(keep_of("plan"), ep_of("plan"));
    if (const json* e = ep_of("book")) book_.load(*e);
    floor_.load(keep_of("floor"));
    lm_.load(keep_of("lm"), ep_of("lm"));
    energy_.load(keep_of("energy"), ep_of("energy"));
    if (const json* q = sub(p, "face")) {   // the stopped swing's medians and books (present only when it was on)
        face_.load(*q, ep_of("face")); stepper::pio::get_if(*q, "face_raised", executor_.face_raised_); stepper::pio::get_if(*q, "face_raise_sum", executor_.face_raise_sum_);
        if (face_.on()) executor_.face_extra_ = face_.raise_;
    }
    offset_.load_extra(keep_of("lo"), ep_of("lo"));
    after_.load_extra(keep_of("at"), ep_of("at"));
    kin_.restore(keep_of("kin"));
}

} // namespace ogma
