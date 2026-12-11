// STAGE 0: mechanical copy of MotorEPM.cpp — see MotorEPMv2.hpp for the invariant.
#include "ogma/modules/MotorEPMv2.hpp"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <random>
#include <sstream>
#include <stdexcept>
#include <typeindex>

#include <nlohmann/json.hpp>

#include <type_traits>
#include "ogma/PersistJson.hpp"

namespace ogma {

// Oscillation amplitude a leg must exceed before its phase is admitted to the inter-leg
// PLV.  amp_ema is the phase-vector magnitude, i.e. "is this leg actually moving?".
// Without this floor a FROZEN body scores PLV -> 1 (constant phases => constant phase
// difference), which is the same degeneracy that made gait_coherence unusable.
static constexpr float kPlvAmpFloor = 0.02f;

namespace {

template <typename Fn>
void apply_param(ParamMap const& params, std::string const& key, Fn&& fn) {
    auto it = params.find(key);
    if (it != params.end()) fn(it->second);
}
double get_double(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<double>(&v))  return *p;
    if (auto p = std::get_if<int64_t>(&v)) return double(*p);
    throw std::invalid_argument("MotorEPMv2 param '" + key + "' must be numeric");
}
int64_t get_int(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<int64_t>(&v)) return *p;
    if (auto p = std::get_if<double>(&v))  return int64_t(*p);
    throw std::invalid_argument("MotorEPMv2 param '" + key + "' must be integer");
}
std::vector<std::string> get_string_vec(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<std::vector<std::string>>(&v)) return *p;
    throw std::invalid_argument("MotorEPMv2 param '" + key + "' must be string array");
}
std::vector<double> get_double_vec(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<std::vector<double>>(&v)) return *p;
    throw std::invalid_argument("MotorEPMv2 param '" + key + "' must be numeric array");
}


// ---- persistence helpers (brain persistence, 2026-11-28) ----
// One generic put/get pair over every member type the module holds, so the "persist" block is a plain
// list of member names (MEPM_PERSIST_FIELDS below).  Floats and doubles go through jnum/num (NaN/inf
// safe, exact; a JSON null reads back as NaN); Eigen dense objects carry their shape; containers recurse.
namespace persist_io {
using J = nlohmann::json;
template <class T> struct is_vector : std::false_type {};
template <class T, class A> struct is_vector<std::vector<T, A>> : std::true_type {};
template <class T> struct is_stdarray : std::false_type {};
template <class T, size_t N> struct is_stdarray<std::array<T, N>> : std::true_type {};
template <class T> struct is_pair : std::false_type {};
template <class A, class B> struct is_pair<std::pair<A, B>> : std::true_type {};

template <class T> J put(T const& v);
template <class T> void get(J const& j, T& v);

template <class T> J put(T const& v) {
    if constexpr (std::is_same_v<T, bool>) return J(v);
    else if constexpr (std::is_floating_point_v<T>) return ogma::persist::jnum(double(v));
    else if constexpr (std::is_integral_v<T>) return J(int64_t(v));
    else if constexpr (std::is_same_v<T, std::string>) return J(v);
    else if constexpr (std::is_array_v<T> || is_vector<T>::value || is_stdarray<T>::value) {
        J a = J::array();
        for (auto const& x : v) a.push_back(put(x));
        return a;
    } else if constexpr (is_pair<T>::value) {
        return J::array({put(v.first), put(v.second)});
    } else {   // Eigen dense: [rows, cols, column-major data]
        J d = J::array();
        for (Eigen::Index i = 0; i < v.size(); ++i) d.push_back(ogma::persist::jnum(double(v.data()[i])));
        return J::array({int64_t(v.rows()), int64_t(v.cols()), std::move(d)});
    }
}
template <class T> void get(J const& j, T& v) {
    if constexpr (std::is_same_v<T, bool>) { if (j.is_boolean()) v = j.get<bool>(); }
    else if constexpr (std::is_floating_point_v<T>) {
        if (j.is_null()) v = std::numeric_limits<T>::quiet_NaN();
        else v = T(ogma::persist::num(j, double(v)));
    }
    else if constexpr (std::is_integral_v<T>) { if (j.is_number()) v = T(j.get<int64_t>()); }
    else if constexpr (std::is_same_v<T, std::string>) { if (j.is_string()) v = j.get<std::string>(); }
    else if constexpr (std::is_array_v<T> || is_stdarray<T>::value) {
        if (!j.is_array()) return;
        size_t i = 0;
        for (auto& x : v) { if (i >= j.size()) break; get(j[i++], x); }
    } else if constexpr (is_vector<T>::value) {
        if (!j.is_array()) return;
        T out(j.size());
        for (size_t i = 0; i < j.size(); ++i) {
            typename T::value_type x{};
            get(j[i], x);
            out[i] = std::move(x);
        }
        v.swap(out);
    } else if constexpr (is_pair<T>::value) {
        if (j.is_array() && j.size() == 2) { get(j[0], v.first); get(j[1], v.second); }
    } else {   // Eigen dense
        if (!j.is_array() || j.size() != 3) return;
        const Eigen::Index r = j[0].get<int64_t>(), c = j[1].get<int64_t>();
        if constexpr (T::SizeAtCompileTime != Eigen::Dynamic) {
            if (r != v.rows() || c != v.cols()) return;
        } else {
            v.resize(r, c);
        }
        auto const& d = j[2];
        for (Eigen::Index i = 0; i < v.size() && i < Eigen::Index(d.size()); ++i)
            v.data()[i] = typename T::Scalar(ogma::persist::num(d[size_t(i)]));
    }
}
}  // namespace persist_io

} // namespace

MotorEPMv2::MotorEPMv2()  = default;
MotorEPMv2::~MotorEPMv2() = default;

std::string_view MotorEPMv2::type_name() const { return "MotorEPMv2"; }

std::vector<TopicSpec> MotorEPMv2::input_topics() const {
    std::vector<TopicSpec> v;
    v.reserve(proprio_topics_.size());
    for (auto const& t : proprio_topics_)
        v.emplace_back(t, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!tilt_topic_.empty())
        v.emplace_back(tilt_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!imu_topic_.empty())
        v.emplace_back(imu_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!nav_topic_.empty())
        v.emplace_back(nav_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!cog_steer_topic_.empty())
        v.emplace_back(cog_steer_topic_, std::type_index(typeid(ActionOut)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!cog_thrust_topic_.empty())
        v.emplace_back(cog_thrust_topic_, std::type_index(typeid(ActionOut)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!height_topic_.empty())
        v.emplace_back(height_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!distress_topic_.empty())
        v.emplace_back(distress_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!lateral_topic_.empty())
        v.emplace_back(lateral_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!upright_topic_.empty())
        v.emplace_back(upright_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!belly_topic_.empty())
        v.emplace_back(belly_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!rhythm_topic_.empty())
        v.emplace_back(rhythm_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!contact_topic_.empty())
        v.emplace_back(contact_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!reach_load_topic_.empty())
        v.emplace_back(reach_load_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    for (auto const& t : leg_phase_topics_)
        v.emplace_back(t, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!stuck_topic_.empty())
        v.emplace_back(stuck_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!current_topic_.empty())
        v.emplace_back(current_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!torque_topic_.empty())
        v.emplace_back(torque_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!feet_topic_.empty())
        v.emplace_back(feet_topic_, std::type_index(typeid(ProprioToken)),
                       SubscriptionKind::Direct, /*required=*/false);
    if (!gain_topic_.empty())
        v.emplace_back(gain_topic_, std::type_index(typeid(GainVector)),
                       SubscriptionKind::Direct, /*required=*/false);
    return v;
}

std::vector<TopicSpec> MotorEPMv2::output_topics() const {
    std::vector<TopicSpec> v;
    v.reserve(action_topics_.size());
    for (auto const& t : action_topics_)
        v.emplace_back(t, std::type_index(typeid(ActionOut)),
                       SubscriptionKind::Direct, /*required=*/true);
    if (!track_topic_.empty())
        v.emplace_back(track_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, /*required=*/false);
    return v;
}

ParamSchema MotorEPMv2::params_schema() const {
    return {
        {"proprio_topics", ParamMutability::ConstructionOnly,
         "ProprioToken input topics, one per leg (length = n_legs). Each carries the leg-state vector x.",
         std::nullopt, std::nullopt, std::nullopt},
        {"action_topics", ParamMutability::ConstructionOnly,
         "ActionOut output topics, length n_legs*motor_dim, ordered [leg0_j0, leg0_j1, leg0_j2, leg1_j0, ...]. Drop-in for the body's action.<leg>_<joint> channels.",
         std::nullopt, std::nullopt, std::nullopt},
        {"objective_topics", ParamMutability::ConstructionOnly,
         "Optional per-leg PredictionToken topics carrying a SOFT posture target (predicted_latent = motor_dim target joint positions; confidence = weight w). The controller descends toward it (objective-change, not additive — §1.1/§2.4). Empty = socket off (byte-identical HK).",
         std::nullopt, std::nullopt, std::nullopt},
        {"plan_topics", ParamMutability::ConstructionOnly,
         "PART III lever (b): optional per-leg PredictionToken topics carrying the MotorPlanner's "
         "band-gated posture prediction (predicted_latent = [motor_dim targets | motor_dim per-joint "
         "weights]). Fused with the keyframe objective PER JOINT, precision-weighted — an ungated "
         "joint (weight 0) leaves the keyframe pull untouched. Empty = socket off (byte-identical).",
         std::nullopt, std::nullopt, std::nullopt},
        {"plan_gain", ParamMutability::HotMutable,
         "Weight multiplier on the planner's per-joint plan weights in the fused objective "
         "(w_eff = w_keyframe + plan_gain·w_plan). 0 = byte-identical (the lever's gain-0 guard). "
         "The body acts to FULFIL the planner's earned prediction — plan-as-prediction, not a script.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"plan_fade", ParamMutability::HotMutable,
         "OPERATOR SCAFFOLD (the [G]/[R] bench class — a lesion-as-test, never an operating mode): "
         "crossfade the FINAL assembled command toward a pure position-servo tracking the planner's "
         "published targets. 0 = byte-identical (all reflexes); 1 = reflexes SILENCED — the stride "
         "as the planner imagines it, embodied. Expect blur/under-swing at 1: the decode is a "
         "mixture mean, and the gap you see IS the measurement (substrate vs reflex content).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"plan_puppet_gain", ParamMutability::HotMutable,
         "Servo P gain of the fade's puppet term, u = gain·(x*_plan − x) per joint (command units).",
         ParamValue{2.0}, ParamValue{0.0}, ParamValue{8.0}},
        {"velocity_objective_topics", ParamMutability::ConstructionOnly,
         "Optional per-leg PredictionToken topics carrying a phase-indexed SOFT VELOCITY target (predicted_latent = motor_dim target joint velocities = the propulsive trajectory; confidence = w). Needs cpg_embed + cpg_phase_topic: a second learned feed-forward Cvel is trained to reduce the velocity error (v*−ẋ) at the command phase → the body keeps moving THROUGH the pose (propulsion), where the posture objective only holds it AT the pose. Empty = Cvel stays 0 = byte-identical.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_indices", ParamMutability::HotMutable,
         "STATE-SPACE PRIOR (2026-08-31, the microduck lever): state-vector indices a soft prior "
         "applies to. NEGATIVE = from the end (−1 = the last element), so one config expression "
         "addresses the bridge's appended load slot in every group regardless of group_size. "
         "Motivation: the objective socket above can retarget only JOINT-POSITION components "
         "(idx = 3j), and the microduck A1 campaign measured three verified-fired nulls (postural "
         "reflex, lean-in-the-loop, conditioning/gain sweep) that together localise the failure to "
         "the OBJECTIVE — the rule cannot rest at standing, and giving it the lean SENSOR without a "
         "lean PRIOR left it no reason to use it (port plan §A1). This socket lets a prior live on "
         "any state element the forward model already learns — e.g. predicted lean = 0. Same ξ̃ "
         "mechanism as the keyframe socket (objective-change, not additive; the MODEL keeps raw ξ); "
         "applied AFTER the keyframe/plan blend, so it wins where indices collide. Per-leg path "
         "only, like the objective sockets (the whole_body_c path carries neither). Empty = off.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_motors", ParamMutability::HotMutable,
         "THE PRIOR'S MOTOR MASK (2026-09-30, §17.86): parallel to state_prior_indices, the number of LEADING motors "
         "that prior index may descend through (0 = all). A motor that moves the sensor can satisfy a sensor prior by "
         "looking away (the seven-motor walker's head pitch carries the largest authority over the ToF's contact "
         "share); the ToF priors then descend through the twist motors only. Empty = no mask (byte-identical).",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_weights", ParamMutability::HotMutable,
         "THE PRIOR'S PER-INDEX PRECISION (2026-10-01, the lean's settle): parallel to state_prior_indices, a weight on "
         "that index's descent, C and h alike (1 = as before). Two priors that pull one motor in opposite directions "
         "settle where their weighted gradients balance, so the weight is the one number the trade between them is "
         "made in (the six-motor walker's head: the speed prior leans it, a level prior brings it home). Empty = all 1 "
         "(byte-identical).",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_c_weights", ParamMutability::HotMutable,
         "THE FEEDBACK HALF'S PER-INDEX WEIGHT (2026-10-01, the learned gaze): parallel to state_prior_indices, a weight on "
         "the index's C (feedback) descent only; its h (tonic) descent is untouched. The roles this module documents: C "
         "balances, h reaches a target away from the current state. A reach with a large, step-like error (the head's "
         "gaze: where the walk is going minus where the head points) grew a feedback gain above one on its own error "
         "through a lagging servo (+2.41 in 300 s: the yaw thrashed at 2.7 rad/s and the duck fell); 0 here makes that "
         "index a pure reach. Empty = 1 everywhere (byte-identical).",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_target_gated_by", ParamMutability::HotMutable,
         "THE TARGET'S GATE (2026-10-01, the arrival that faces its thing): parallel to state_prior_indices, the state "
         "element whose SIZE scales that index's target (>= 9999 = ungated): target x (1 - |x_j| / rms_j) clamped to "
         "[0, 1], rms_j the element's own running RMS (a 30 s EMA of its square: adapted, not tuned). The use it was built "
         "for: the walker's forward-speed prior scaled by the heading error -- full speed asked for while the target is "
         "ahead, none once the error reaches its typical size -- so the walk slows and turns to face a thing instead of "
         "carrying its turn into the arrival (the kick and peck fire straight ahead). Acts on the descent's error and on "
         "the model-implied step's. Empty = byte-identical.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_target_gate_cos", ParamMutability::HotMutable,
         "THE TARGET'S GATE, GEOMETRIC (2026-10-01, the operator: the facing walk shuffles in place): parallel to "
         "state_prior_indices, > 0 replaces the RMS form of state_prior_target_gated_by for that index with "
         "max(0, cos(x_j * value))^state_prior_target_gate_pow, value = radians per unit of the gating element (pi for the "
         "walker's heading slot). For a forward-speed target gated by the heading error this is the speed that CLOSES on "
         "the target (walking at angle e off the nose closes at v cos e): it cannot tighten itself as the RMS form did "
         "(the error's RMS shrank 65 -> 35 deg as the walk improved, and the speed halved at 18 deg). Empty = the RMS form.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_target_gate_pow", ParamMutability::HotMutable,
         "The power on the geometric target gate (1 = the closing speed; 2 = stricter off the nose). Default 1.",
         ParamValue{1.0}, ParamValue{0.0}, ParamValue{8.0}},
        {"state_prior_target_gate_reach", ParamMutability::HotMutable,
         "TURN BEFORE YOU ARRIVE (2026-10-01, the walk's dynamic range): parallel to state_prior_indices, the state element "
         "holding the distance to the target (>= 9999 = none); the target's gate becomes min(the gate above, "
         "clamp(k * range / |x_j|, 0, 1)) with x_j the gated_by element (the heading error): the time to turn the error "
         "(|e| / omega) must not exceed the time to arrive (r / v), so far away the walk keeps its speed and curves in, "
         "and near the thing it slows only as much as the remaining error needs. k = state_prior_target_gate_reach_k. "
         "Empty = byte-identical.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_target_gate_reach_k", ParamMutability::HotMutable,
         "k = (range unit x omega) / (heading unit x v): the body's turn rate omega against the speed v the prior asks for, in "
         "the two elements' units (for the walker: 2 m x 1 rad/s / (pi x 0.3 m/s) = 2.1).",
         ParamValue{2.0}, ParamValue{0.0}, ParamValue{100.0}},
        {"state_prior_gated_by", ParamMutability::HotMutable,
         "THE PACE GATE (2026-10-01, the bird's neck): parallel to state_prior_indices, the state element whose STEADINESS "
         "gates that index's precision (>= 9999 = ungated). The element's change at the stride's timescale -- its 0.5 s "
         "EMA minus its 2 s EMA -- is read against that difference's own running RMS (a 30 s EMA: adapted, not tuned), "
         "and the gate is 1 - |d| / rms clamped to [0, 1]: full precision while the element holds, none while it is "
         "changing by its typical amount. It multiplies the index's descent and its row in the model-implied step. The "
         "use it was built for: a centring prior on where the head sits fore-aft, on at a steady pace and off while the "
         "speed changes, so the head may reach into an acceleration and come home at a cruise. Empty = byte-identical.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_grow_at", ParamMutability::HotMutable,
         "GROW ON RESTORE (2026-10-01): a restored module whose state arrives WIDER than its snapshot inserts the new "
         "elements at this index of the new layout -- the model's rows, the controller's columns, the state model's "
         "rows and columns all zero there (an unidentified sense: no authority, no feedback) -- instead of dropping "
         "every frame. A second babble (--rebabble) then identifies the new rows while the old ones keep what they "
         "learned. -1 = off (a wider frame is dropped, as before).",
         ParamValue{int64_t(-1)}, ParamValue{int64_t(-1)}, ParamValue{int64_t(4096)}},
        {"state_prior_targets", ParamMutability::HotMutable,
         "Target values x* for state_prior_indices, parallel arrays. A mismatch in length "
         "disables the prior (and shows as state_prior_active=false in diag — check it, per §3.2 "
         "rule 5, before crediting or blaming this lever). For the microduck lean element the "
         "target 0 is NOT a tuned constant: the host centres the lean channel on measured gravity, "
         "so 0 is the signal's own origin (upright), CLAUDE.md §5.5-clean.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_gain", ParamMutability::HotMutable,
         "Weight w of the state prior, gating BOTH halves of the mechanism: "
         "(1) ξ̃[idx] *= (1−w) — the HK error at the prior-owned index is attenuated, so the "
         "sensitivity rule may REST on that dimension (at w=1, fully); "
         "(2) C and h descend the prior's own error e = x* − x[idx] THROUGH THE LEARNED MODEL: "
         "per motor j, ΔC(j,:) = lr·w·e·A(idx,j)·G(j,j)·prev_xᵀ and Δh(j) likewise — A(idx,j) is "
         "the model's own estimate of motor j's authority over the target, so HOW to satisfy the "
         "prior is discovered, never wired, and C(:,idx) acquires the NEGATIVE-feedback sign by "
         "itself. ⚠ NOT the keyframe socket's ξ̃-replacement, by measurement (test_state_prior "
         "2026-08-31): the HK dC update is quadratic in q — sign-blind — so a goal error fed "
         "through it is AMPLIFIED, not closed (a closed 1-D plant learned positive feedback and "
         "pushed WITH the fall). Also measured there: sat_lr unwinds the tonic command a "
         "standing prior needs at ~5× the rate the prior builds it, and the descent's feedback "
         "column keeps a slow growth pressure on residual noise. Configs running this should set "
         "sat_lr = 0: measured on the plant, sat erodes the learned feedback column IN "
         "PROPORTION TO ITS USE (its erosion is ∝ gs·prev_xᵀ, and prev_x carries the very "
         "element the feedback reads), leaving the prior arm WORSE than no control (261 vs 97 "
         "falls). ctrl_damping is NOT the brake here — L2 cannot distinguish the feedback "
         "column from the windup bias and killed balance first (measured 201 vs 141); the h "
         "path instead carries conditional anti-windup at the use site. KNOWN LIMIT, "
         "understood and accepted for this lever: under sustained tight regulation the "
         "closed loop de-identifies A(idx,:) (causal term and feedback confound cancel — "
         "textbook), so long balanced stretches end in a collapse-and-re-identify cycle; "
         "the structural fix (IV identification / state-augmented self-model) is a future "
         "lever. 0 = off, byte-identical (the gain-0 guard).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"state_model_lr", ParamMutability::HotMutable,
         "STATE-AUGMENTED SELF-MODEL (2026-08-31, the microduck lever's companion): when > 0 "
         "the forward model gains a learned state-transition term, x_hat = A·y + Bx·x + b, "
         "with Bx trained by the same LMS as A (Bx += lr·ξ·prev_xᵀ). Motivation, measured "
         "three ways on the duck: x_hat = A·y + b cannot represent a body whose state has its "
         "own dynamics (an inverted pendulum's lean GROWS), so (1) A is forced to absorb state "
         "persistence into action authority and de-identifies under feedback (the closed-loop "
         "confound — A(lean,·) decayed to zero and flipped sign in every long run); (2) the "
         "state prior's GN descent through that A is myopic — it corrects present lean while "
         "unable to know lean grows; (3) C4 grew 3→17 over 30 min with zero behavioural "
         "effect. The model was built for position-servo limbs where x follows y; a biped's "
         "lean is a genuine dynamical state. With Bx absorbing the pole, A identifies the "
         "honest action authority and everything downstream (ξ, TLE, lookahead, the prior) "
         "sharpens. 0 = Bx never allocated, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"reset_breaks_model_pairing", ParamMutability::HotMutable,
         "BUG FIX BEHIND A GUARD (2026-08-31): when 1, events.miss/reset also invalidate the "
         "model's (prev_y, x) pairing (have_prev, the command trace, DEP's Δy) so the first "
         "post-disruption tick does not regress the pre-disruption command against the "
         "post-disruption state — one giant-ξ poison sample per episode, ~40/min on the duck "
         "recovery harness, enough to keep A(lean,·) sign-scrambled against the empirically "
         "probed authority in every arm measured. The ledger records this bug's phase-clock "
         "sibling; this is the same fake one level deeper. Default 0 is BUG-COMPATIBLE on "
         "purpose: the v2 invariant (byte-identical to MotorEPM with every feature at 0) "
         "outranks the fix, so the correction ships as a lever like everything else.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"model_trace", ParamMutability::HotMutable,
         "ELIGIBILITY TRACE on the self-model's action input (2026-08-31): when > 0, A learns "
         "against (and predicts from) an EMA of the command, ỹ += β·(y − ỹ), instead of the "
         "raw previous command. Measured motivation: the empirical authority probe needed "
         "6-TICK pulses to read ∂pitch/∂joint cleanly, because a position-servo body answers a "
         "command over its servo/inertia timescale, not in one tick — so one-step regression "
         "of pitch on prev_y has abysmal SNR by construction, and the learned A(lean,·) held "
         "wrong signs at 10x-low magnitudes against the probe's J in every run it was checked. "
         "The trace IS the physically effective input (the servo-filtered command), so A's "
         "units become per-sustained-command — the same thing the probe measures. β ≈ 1/servo "
         "ticks (try 0.15). 0 = raw prev_y, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"state_prior_calm_indices", ParamMutability::HotMutable,
         "State indices the calm KEY reads (negative = from the end); empty = all "
         "state_prior_indices. The key and the descent have different roles and need "
         "different signals, measured over four key iterations: the descent needs the RATE "
         "elements (damping), but rates are storm-coupled by definition — a flailing body "
         "at perfect uprightness reads as high error, so any rate-inclusive key holds its "
         "own squelch open. The key should ask only WHERE AM I: the angle elements.",
         std::nullopt, std::nullopt, std::nullopt},
        {"state_prior_split", ParamMutability::HotMutable,
         "SEPARATED CONTROLLERS (2026-09-01, the gain-gap study's structural conclusion): when "
         "1, the prior's descent writes its OWN matrix Cp (zero-init) and HK keeps C; the "
         "command is y = tanh(calm·(C·x) + Cp·x + h). Why, each measured on hour-long soaks: "
         "in the shared matrix, HK INFLATES THROUGH any fixed squelch (|u|-quiet 0.3 → 0.92 as "
         "ctrl_lr consumed the headroom), ctrl_damping bounds the inflation but crushes the "
         "prior's columns with it (Cp 15 → 0.7, falls worse), and every adaptive key is "
         "storm-coupled. Nothing in a shared C can tell prior-serving content from "
         "sensitivity-seeking content — so they get separate matrices with separate dynamics: "
         "the squelch and the L2 brake act on HK's C alone, and Cp grows under the descent's "
         "own self-limiting rule. 0 = legacy shared C, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"state_prior_isolate", ParamMutability::HotMutable,
         "LESION (2026-09-12, the W5 fork item (a); design doc §17.17): when 1, the "
         "controller's columns are held to the prior's OWN indices — after every update, "
         "C(:, i) (and Cp's, in split mode) is zeroed for every state column i that is not a "
         "resolved state_prior_indices entry. Measured motivation at the duck's intent boundary: "
         "part 2's Gauss-Newton step writes the FULL outer product, C(j,:) += g·prev_xᵀ, so an "
         "error on ONE index deposits content in EVERY column of every motor's row, with no "
         "objective behind any of it. With the heading reference standing still (R38) the twist "
         "brain's yaw row let go of the heading error altogether and settled on whatever else "
         "moved at the gait frequency — the right ToF column at +1.97 against the heading's "
         "−0.12 — a saturated 2.4 Hz oscillation with |vyaw| at 0.95 of range and the heading "
         "error parked at 2 rad. This is the DIAGNOSTIC, not the fix: if straightness jumps with "
         "it on, the swamping is proven and the mechanism is the prior's weight rather than a new "
         "control law. h is untouched on purpose (h reaches, C balances — the measured role "
         "dissociation; zeroing it would be a second lever). Per-leg path only, like the prior "
         "itself. Read back as spIso in diag_lite (columns kept; -1 = off). 0 = off, "
         "byte-identical (the gain-0 guard).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"state_prior_step_gain", ParamMutability::HotMutable,
         "THE MODEL-IMPLIED STEP (2026-09-12, the W5 fork item (b); design doc §17.17, §17.26): "
         "when > 0, the command gains a term COMPUTED from the identified model instead of "
         "accumulated into C — the least-squares command that closes the prior's error in one "
         "step, y* = argmin ||A_p·y − e||² + reg_eps·||y||², where A_p is the rows of A at "
         "state_prior_indices and e their errors (x* − x). The ridge is the module's own "
         "reg_eps, so there is no new constant and the gain is still the model's own authority — "
         "discovered, never wired, exactly the justification part 2's Gauss-Newton descent has. "
         "Clamped to ±1 per motor and added to the PRE-tanh operating point, so it rides the same "
         "squash and the same rails as everything else. Measured motivation (§17.26): part 2 "
         "spreads its aim over every column of C by construction (C(j,:) += g·prev_xᵀ), so the aim "
         "is an accumulation over the whole state vector rather than a computation — a lesion that "
         "removed the cross-talk removed the aim with it (68 % → 44 % of ticks opposing the "
         "heading error). This is the same objective, computed. Independent of state_prior_gain "
         "on purpose: a config may run the computed step INSTEAD of the descent (gain 0, step 1), "
         "or both. The step the command carried is stored per leg and added back when the update "
         "reconstructs its operating point, or G would lie about the rail the body actually ran. "
         "Read back as spStep in diag_lite (|step|; -1 = off). 0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{2.0}},
        {"consolidate_gain", ParamMutability::HotMutable,
         "EARNED CONSOLIDATION (2026-09-01): anneal ALL learning rates by a factor "
         "(1 − gain·c), where c ∈ [0,1] ramps up (τ ≈ 10 s) while BOTH hold — the state "
         "prior's error EMA sits below 0.15, a fixed fraction of the unit-conditioned "
         "channel (§5.5: the conditioning already normalised the scale; every adaptive "
         "reference tried was measured self-defeating) AND no fall for 30 s "
         "(ticks_since_reset > 1500, which a fall-cycle fails) — and decays fast (τ ≈ 2 s) "
         "when either breaks, so plasticity returns the moment the world changes.  Measured "
         "motivation: seeds find standing in their first minutes (0.99 upright) and continued "
         "learning then DESTROYS it (0.63, falls 22/min); a hand freeze at minute 5 preserved "
         "0.93 for the remaining 25 — but a hand-picked time is a scaffold.  This is the GNG's "
         "earned-node-permanence principle at the controller level: a solution that keeps the "
         "body standing has EARNED slow plasticity; it is not unlearned for the crime of "
         "working.  0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"consolidate_n", ParamMutability::HotMutable,
         "GATE/OBJECTIVE SEPARATION (2026-09-01, the R4-neck lesson): the consolidation "
         "gate's satisfaction EMA reads only the FIRST N state_prior_indices; 0 = all of "
         "them (legacy, byte-identical).  Measured motivation: widening the prior to the "
         "head-CoM slots poisoned the gate — the achievable standing stance sits ~0.4 off "
         "the scaffold-calibrated origin on that channel, the 6-index EMA hovered at "
         "0.14–0.28 while the body stood at 1–5° tilt, consolidation never armed, and "
         "continued learning destroyed standing that had already been found (the exact "
         "disease consolidation exists to cure; seeds 5/6, found-then-lost time course).  "
         "The gate asks one question — IS THE BALANCE SOLVED — so it reads the attitude "
         "indices; extra objective terms (reach targets like the head-CoM origin) pull "
         "without holding permanence hostage.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{16.0}},
        {"state_prior_gate_weight", ParamMutability::HotMutable,
         "ATTITUDE PRECISION (2026-09-02, the §12.5 discriminator): the gate subset — the "
         "first consolidate_n state_prior_indices, attitude and its rates — descends at this "
         "multiple of the prior's rate, C and h alike; inert when consolidate_n is 0.  "
         "1 = byte-identical.  Measured motivation: the consolidated stance has no catch "
         "(knocked over at 0.15–0.2 N·s, the support polygon's own envelope, identical at "
         "5–10× controller gain) and leans while plastic taught none — the pull is one "
         "equal-weight descent on ten pose elements and four attitude elements, and a catch "
         "is a move AWAY from the pose target.  The attitude columns of C grow ∝ E[x_att²] "
         "only while learning runs; this weight multiplies that pressure.  A fixed-weight "
         "probe of whether attitude precision changes the answer; the adaptive form "
         "(precision earned from the channel's own error) follows only if it does.",
         ParamValue{1.0}, ParamValue{0.0}, ParamValue{100.0}},
        {"consolidate_spares_prior", ParamMutability::HotMutable,
         "When > 0 the state prior's own descent (lw, and its h share) is NOT annealed by "
         "consolidation.  The lr_scale anneal exists to stop the DESTROYER — the sign-blind "
         "HK sensitivity descent, which cannot rest at standing — but the prior's "
         "Gauss-Newton step self-terminates at its target (e → 0), so freezing it buys no "
         "stability and costs the objective: measured (R4-neck, seed 4), the one seed that "
         "consolidated held its head exactly where the slump left it, the pull frozen at "
         "lr_scale = 0.  0 = legacy (prior anneals with everything else), byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"consolidate_reach", ParamMutability::HotMutable,
         "BALANCE FIRST, THEN REACH (2026-09-01, the R4b race): prior indices at/after "
         "consolidate_n become REACH terms — their descent is scaled by consolidate_c, so "
         "they are DORMANT until the balance subset has consolidated, then engage at lw·c "
         "with an h share equal to lw (the measured dissociation: C balances, h reaches; a "
         "C-only pull left seed 4's head exactly where the slump put it).  Measured "
         "motivation for the dormancy: the full-weight head-CoM pull live from tick 0 cost "
         "enough pre-consolidation robustness (6.4 vs 2.6 falls/min in bucket 0) that the "
         "30 s calm window never arrived — consolidation lost the race and the destroyer "
         "ate the standing (seeds 5/6, twice).  The ratchet is safe by construction: a "
         "fall collapses c in ~2 s, disengaging the reach (and its h) before a fall epoch "
         "can wind it up.  0 = off, byte-identical.  MODE 2 (2026-09-01, the R4d "
         "refutation): mode 1's dormancy was measured to be the poison — the basin is "
         "found WITHOUT the pull, consolidation freezes the loop, and the waking pull "
         "pushes a frozen controller out of a basin it never learned to widen (3/3 "
         "standing seeds destroyed 3–28 s after engagement, bit-identical to control "
         "before it).  Mode 2 keeps the reach pull live from tick 0 at full lw — the "
         "R4/R4b-measured semantics under which learning co-adapts around the pull and "
         "still finds standing (R4b seed 4: permanent 1.00 upright WITH the pull) — and "
         "adds only the h share (C balances, h reaches: R4b's C-only pull never moved "
         "the head).  Attenuation and calm exemption stay full, as in R4b.  MODE 3 "
         "(R4e refuted mode 2: full-rate h live through the pre-standing fall epochs "
         "wound up to 2.67 and re-created the windup disease): C-pull live from tick 0 "
         "as in mode 2, but the reach bias goes to a SEPARATE vector hr, written only "
         "in consolidated quiet (rate ∝ c) and applied as c·hr — no chaos windup by "
         "construction, and the force ramps in/out smoothly with consolidation instead "
         "of waking against a frozen loop.  MODE 4 (R5 measured mode 3's always-on "
         "whole-body pull: pose 2-3x closer to home on every seed and a crouch seed "
         "rescued to 0.93 upright, but the race lost everywhere — no 30 s calm window, "
         "cons never armed): the pull scales with the BALANCE SUBSET'S OWN SATISFACTION "
         "s = 1 − gate_ema/0.15 (the gate's own fraction, no new constant) — zero during "
         "chaos with exemption scoped away (chaos ≈ control exactly), engaging within "
         "~10 s of standing WITH HK live, so co-adaptation happens in the quiet "
         "stretches.  Self-limiting sign: pull → tilt → s falls → pull backs off.  hr "
         "as mode 3.  MODE 5 (R5b measured mode 4 still losing the race — the balance "
         "gate engages after ~10 s of mere quiet, long before consolidation): BIAS-ONLY "
         "— no reach C-pull, no attenuation, no exemption; pre-consolidation is "
         "bit-identical to control BY CONSTRUCTION, then hr walks the equilibrium at "
         "the µ-rate consolidate_reach_lr through the consolidated C's live feedback — "
         "quasi-static drift, not a waking force.  A fall collapses c (the force fades "
         "as c·hr), the brief plasticity burst re-learns near the edge, consolidation "
         "re-arms, the walk resumes: a ratchet whose pawl is consolidation itself.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{5.0}},
        {"consolidate_reach_lr", ParamMutability::HotMutable,
         "Mode 5's hr write rate — the µ-rate of the quasi-static walk (the GN step "
         "e·A·G/‖A‖² times this, times c).  The gate is the design (c-gating, GN "
         "direction); this magnitude sets only how fast the equilibrium drifts.  "
         "0 = the walk never moves, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"regime_c_banks", ParamMutability::HotMutable,
         "R3 of the rung-2 design — per-regime CONTROLLERS (C, h, hr, and the regime's "
         "earned consolidation), swapped with the R1 model banks.  Its design gate was "
         "'only if R1/R2 leave a measured residual demanding it', and the R4/R5 families "
         "measured that residual nine arms deep: a single shared C is slump-hours-"
         "dominated, the tall-local corrections learned in the seconds after every "
         "scaffold handback are overwritten, and NO force schedule (always-on, dormant, "
         "balance-gated, µ-rate bias) can deform a slump-consolidated controller to the "
         "tall pose — its feedback correlations are slump-local and plasticity is what "
         "consolidation removed.  With controller banks the tall regime (a distinct "
         "vocabulary token — measured: post-handback pose = token 1, slump standing = "
         "token 0) keeps its own solution and earns its own permanence; a fresh regime "
         "warm-starts from the incumbent's controller but its cons_c starts 0 — "
         "permanence is earned, never inherited.  Requires regime_topic.  0 = off, "
         "byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"regime_dwell", ParamMutability::HotMutable,
         "Ticks a NEW regime slot must persist before the bank swap executes.  Measured "
         "motivation (R6a): the raw winner_id flickers at ~10 Hz near standing (median "
         "dwell 0.10 s across 25+ tokens), so controller banks swap every ~5 ticks, every "
         "swap drops the boundary pairing sample, and no bank owns its own topple onset — "
         "the pre-fall second belongs to other tokens and the tall bank cannot learn from "
         "its mistakes.  A real transition (a fall) persists and still switches within "
         "dwell ticks; flicker does not.  0 = immediate (legacy), byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{250.0}},
        {"consolidate_calm_ticks", ParamMutability::HotMutable,
         "No-fall ticks required before consolidation may ramp.  The 1500 default (30 s) "
         "was picked, not derived, and it is the measured binding constraint on any stance "
         "whose early fall gaps run 10-15 s: R5's seed 2 held 0.93 upright at 4 deg and "
         "pose-distance 0.075 — the tallest sustained stance of the campaign — and could "
         "never consolidate it (mean gap 13.6 s < 30 s), while c's own ramp (τ ≈ 10 s) "
         "already provides a demonstration period on top of this window.  Default 1500 = "
         "byte-identical legacy.",
         ParamValue{1500.0}, ParamValue{100.0}, ParamValue{15000.0}},
        {"consolidate_down_rate", ParamMutability::HotMutable,
         "c's per-tick decay rate while the gate is unsatisfied.  Measured motivation "
         "(R7, 90 min): the tall stance held 0.92-0.96 upright at pose-distance 0.072 the "
         "whole run with falls drifting 5.4 → 3.6/min — but c saw-toothed to 0.03: each "
         "16 s gap ramps +~0.5 at the up-rate and each fall wipes it in ~2 s at the "
         "legacy 0.01.  A symmetric rate (0.002) lets c compound across the gap-fall "
         "cycle so annealing can engage and shrink the falls it needs.  The calm gate "
         "still blocks up-ramping for consolidate_calm_ticks after every reset — chaos "
         "is never consolidated into.  Default 0.01 = byte-identical legacy.",
         ParamValue{0.01}, ParamValue{0.0005}, ParamValue{0.1}},
        {"consolidate_hold", ParamMutability::HotMutable,
         "1 = THREE-STATE ratchet: ramp c when satisfied-and-calm, decay (at "
         "consolidate_down_rate) only while genuinely unsatisfied, HOLD otherwise.  "
         "Measured triangulation: legacy two-state decays c through topple + frozen "
         "rescue + the whole calm window (~13 s ≈ e⁻⁷ per fall — R7's tall stance held "
         "0.92-0.96 upright for 90 min and could never keep a tenth of its earned c), "
         "while a slow symmetric decay (R7b) annealed adaptation during real chaos and "
         "made falls WORSE (6-10/min).  The three-state splits them: a caught stumble "
         "costs only its ~2 s of true chaos (×0.5), a genuine regime change still "
         "restores full plasticity at the legacy rate.  v2: decay keys on the INSTANT "
         "gate error > 0.30 (2× the satisfaction fraction — a topple crosses within "
         "~0.3 s, where the 2 s EMA never catches it: R7c held c=0.94 through 21 "
         "falls/min) or sustained EMA ≥ 0.15.  REQUIRES consolidate_n > 0 (the gate "
         "subset is what the discriminator reads).  0 = legacy, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"calm_exempt_n", ParamMutability::HotMutable,
         "The calm squelch's full-slope exemption covers only the FIRST N prior "
         "indices.  Measured motivation (the R9 energy study, from the tall snapshot): "
         "a whole-body prior lists 8-9 indices, the exemption then covers most of the "
         "state's columns and calm_fixed squelches almost nothing — the tall stance ran "
         "at full slope everywhere (C norms 40-60 vs the slump era's 1.4-2, head "
         "clip_duty 0.40) in a ~12 mrad/tick limit cycle that resting the prior (null), "
         "removing dither (worse) and damping C (worse) all failed to quiet.  The "
         "exemption's purpose is the BALANCE error's full slope; position columns ride "
         "the squelch.  0 = all prior indices (legacy), byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{16.0}},
        {"ctrl_damping_lr_scaled", ParamMutability::HotMutable,
         "1 = ctrl_damping's weight decay is scaled by consolidation's lr_scale — decay "
         "is part of learning and rests when learning rests.  The two measured failure "
         "modes it splits: unscaled decay at cons=1 shrank a frozen controller to zero "
         "(R9c: C 0.01 at cons 1.00, 24 falls/min); no decay lets the tall-basin fight "
         "ratchet C unboundedly because nothing prices gain (40-60 raw, 108-248 through "
         "the servo filter — the descent pushes harder through any attenuation).  With "
         "this on, decay bounds C DURING the fight and freezes WITH the solution.  "
         "0 = legacy (decay always on), byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"consolidate_rests_act", ParamMutability::HotMutable,
         "CONSOLIDATION RESTS THE EFFERENCE FEEDBACK: the command's act-element input "
         "is scaled by (1 − gain·c).  The measured chain (2026-09-01 energy study): the "
         "consolidated tall stance oscillated in a coherent ~5.5 Hz whole-body limit "
         "cycle (~11-12 mrad/tick, 134× the slump) that survived a 10× gain reduction, "
         "dither removal, a full freeze, calm-exemption scoping and a servo filter — "
         "and collapsed 160× to 0.069 mrad (quieter than the slump) the moment C's act "
         "columns were lesioned.  Command-self-feedback at one-tick lag IS the "
         "oscillator; at earned stillness it is pure fuel, and the live prior regrows "
         "the columns within minutes so a one-time lesion cannot hold.  This scales the "
         "COMMAND's view only: learning sees the true x (efference stays for "
         "identification and gait), and a fall collapses c, restoring the full pathway "
         "with plasticity.  0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"state_prior_calm_mode", ParamMutability::HotMutable,
         "R2 (rung-2 design §4): 0 = the continuous calm key (legacy — five designs, all "
         "measured storm-coupled: the flail generates the very error that holds its own "
         "squelch open). 1 = REGIME-KEYED: the target is the ACTIVE BANK's prior-error EMA "
         "against the worst seen across banks — a discrete key on slow statistics the storm "
         "cannot fake, with the reference supplied by the vocabulary's own spread (no "
         "constant, no self-referential average). A bank that satisfies the prior anneals "
         "toward quiet; a bank that does not keeps full drive; nothing is hand-labeled "
         "'standing'. Requires engaged regime banks (else mult stays 1). The ratchet "
         "(attack 0.03 / release 0.2) still smooths bank transitions; state_prior_calm_fixed "
         "still pins when set. 0 = byte-identical to the continuous key.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"babble_owns_a", ParamMutability::HotMutable,
         "ONE OWNER PER ESTIMAND, extended past warmup (2026-09-01, the R1 gate's finding): "
         "when 1 and babble_isolate is configured, the paired-difference babble owns A "
         "PERMANENTLY — closed-loop LMS never writes it (b and Bx stay LMS-owned).  Measured: "
         "the babble identifies authority to 4/5 correct signs, and post-babble closed-loop "
         "LMS then erodes it (the de-identification confound, now within one regime bank — "
         "A(pitch,·) at 900 s bore no resemblance to its babble-window values).  The module's "
         "own self-measured authority is a calibration; a confounded estimator does not get "
         "to overwrite a clean one.  0 = legacy (LMS resumes after warmup).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"regime_topic", ParamMutability::ConstructionOnly,
         "R1 REGIME SOCKET (2026-09-01, rung-2 design §4): a RealityToken topic whose "
         "winner_id keys PER-REGIME SELF-MODEL BANKS (A, Bx, b, per-bank TLE). The measured "
         "motivation is the whole A1-v2 campaign: one linear self-model fit to the mixture of "
         "falling/fallen/flailing/standing data holds sign-scrambled authority (A(lean,·) "
         "de-identified in every long run), and identification only ever succeeded when a "
         "regime was carved out by hand.  The banks make that carve-out LEARNED: each regime's "
         "model sees only its own data.  L.A/Bx/b stay the active working copy — banks swap on "
         "winner change, so every model path is untouched; a new winner's bank warm-starts "
         "from the incumbent model; the cross-regime pairing sample is dropped at each switch "
         "(the boundary sample is exactly the mixture poison, the reset-pairing lesson one "
         "level up).  Empty = no banks, byte-identical.",
         ParamValue{std::string("")}},
        {"regime_banks", ParamMutability::ConstructionOnly,
         "Bank slots. Winners claim slots in first-seen order (high-share regimes claim "
         "early); when full, unseen winners share the LAST slot (the overflow bank).",
         ParamValue{int64_t(6)}, ParamValue{int64_t(2)}, ParamValue{int64_t(32)}},
        {"state_prior_damping", ParamMutability::HotMutable,
         "L2 decay on Cp alone (split mode) — the separation's payoff: the storm's brake "
         "(ctrl_damping on C) and the prior's brake are finally different knobs. Measured "
         "need: without it, and with the descent's G computed blind to Cp's own contribution, "
         "Cp grew until the output railed permanently (|u| 0.994 with C at 0.03 — the split's "
         "first soak).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.01}},
        {"state_prior_calm_fixed", ParamMutability::HotMutable,
         "Pin the calm multiplier to this value instead of the adaptive ratchet (0 = adaptive). "
         "The gate (squelch the non-attitude command, keep the prior's slope) is the design; "
         "this makes its magnitude plain tuning. Measured: the adaptive key TIES base at n=6 "
         "after five key iterations — every error signal is storm-coupled to some degree — "
         "while the fixed bench produced the scaffold-shaped profile (quiet 0.11 rising to "
         "0.51 under error) with the study's best individual runs.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"state_prior_calm", ParamMutability::HotMutable,
         "EXPLORATION-PRECISION ANNEALING (2026-09-01, the gain-gap study's answer): scale the "
         "NON-attitude part of the pre-tanh command — and the exploration noise — by the ratio "
         "of the prior error's short EMA to its own long EMA (clamped [0.1, 1]: play never "
         "abstains). Convergence quiets the storm by itself; a perturbation spikes the short "
         "EMA over the long and re-arms exploration instantly. The prior's OWN feedback "
         "columns (state_prior_indices) are exempt, so the error response keeps full slope. "
         "Measured motivation: the base arm ANTI-converges (quiet-band |u| trend 0.04→0.97 "
         "over 10 min — HK grows its own storm), and at |u|~0.9 the tanh is railed so the "
         "probe-grade gains ALREADY IN C (Cp 15–17) cannot act — G=1−tanh² gates every "
         "learning rule, so the storm freezes the very columns that would quiet it. The "
         "amplitude homeostat alternative crushes the storm but flattens the response with it "
         "(|u| flat across tilt bands, Cp→2): a volume knob, where this is a squelch. "
         "0 = off, byte-identical. 1 = full modulation.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"state_prior_h_lr", ParamMutability::HotMutable,
         "Separate rate for the h (tonic) half of the state prior's descent; the C (feedback) "
         "half always runs at state_prior_lr. The roles dissociate cleanly, measured on the "
         "unit plant: C is what BALANCES (C-only passed the unstable-plant test) and h is what "
         "REACHES a target away from the current state (direction failed without it). A body "
         "whose target IS its calibrated origin needs no tonic at all — and on the microduck "
         "the h integrator wound to |h| 3.5-4.1 through the flail (tanh(3.5)=0.999: motors "
         "DC-railed, every post-handback first command a full yank) even under the conditional "
         "anti-windup. -1 = follow state_prior_lr (the plant tests' regime). 0 = C-only.",
         ParamValue{-1.0}, ParamValue{-1.0}, ParamValue{1.0}},
        {"state_prior_lr", ParamMutability::HotMutable,
         "Descent rate of the state prior's C/h update (half 2 above), as a FRACTION of the "
         "model-implied (Gauss-Newton) correction per tick: the step is normalised by "
         "||A(idx,:)||² + reg_eps, so it is scale-free across bodies (§5.5 — adapted, not "
         "tuned) and self-damping wherever the authority channel is not yet identified. "
         "Effective rate = state_prior_lr·state_prior_gain. 0 disables half 2 while keeping "
         "half 1 (a lesion arm, not an operating mode).",
         ParamValue{0.1}, ParamValue{0.0}, ParamValue{1.0}},
        {"n_legs", ParamMutability::ConstructionOnly, "number of legs",
         ParamValue{int64_t(4)}, ParamValue{int64_t(1)}, ParamValue{int64_t(8)}},
        {"motor_dim", ParamMutability::ConstructionOnly, "motors per leg",
         ParamValue{int64_t(3)}, ParamValue{int64_t(1)}, ParamValue{int64_t(6)}},
        {"model_lr", ParamMutability::HotMutable, "forward-model learning rate η_M",
         ParamValue{0.02}, ParamValue{0.0}, ParamValue{1.0}},
        {"ctrl_lr", ParamMutability::HotMutable, "controller (homeokinetic) learning rate η_K",
         ParamValue{0.01}, ParamValue{0.0}, ParamValue{1.0}},
        {"bias_lr", ParamMutability::HotMutable, "controller bias learning rate η_h",
         ParamValue{0.005}, ParamValue{0.0}, ParamValue{1.0}},
        {"reg_eps", ParamMutability::HotMutable, "ε in (LLᵀ+εI)⁻¹ sensitivity-metric regularizer",
         ParamValue{0.01}, ParamValue{1e-6}, ParamValue{10.0}},
        {"max_dctrl", ParamMutability::HotMutable, "per-tick clamp on ‖ΔC‖_F (ignition stability guard)",
         ParamValue{0.05}, ParamValue{0.0}, ParamValue{10.0}},
        {"init_scale", ParamMutability::ConstructionOnly, "init magnitude of C (small → starts near standing)",
         ParamValue{0.01}, ParamValue{0.0}, ParamValue{1.0}},
        {"cmd_squash", ParamMutability::HotMutable,
         "ACTUATOR HONESTY (import I3).  0 = today's HARD CLAMP of the assembled command to "
         "[-1,1]; 1 = a smooth tanh squash instead.  Measured motivation: hip1 is clipped 56% "
         "of post-warmup leg-ticks with a mean request of 1.40, so the nonlinearity the BODY "
         "applies is a hard discontinuity while the HK loop-Jacobian G=diag(1-tanh^2) assumes a "
         "smooth one -- L overstates the loop gain wherever the command is railed.  A squash "
         "compresses instead of truncating, preserving the stroke's SHAPE (and therefore its "
         "phase information) through the bound.  0 = byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"dep_gain", ParamMutability::HotMutable,
         "DEP (Der & Martius 2015 — reconstructed from the published principle; POSTDATES our "
         "2012 sources, so this is our interpretation, not their code).  Replaces the HK update of "
         "C with the correlation of MOTOR derivatives against the SENSOR derivatives they caused, "
         "row-normalised so dep_gain IS the per-motor loop gain (comparable to c_init).  Amplifies "
         "what the body is already doing instead of exploring away from it — the attractor-forming "
         "property HK lacks.  Costs the forward model: the motor loop stops being predictive.  "
         "0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{4.0}},
        {"dep_alpha", ParamMutability::HotMutable,
         "EMA rate of DEP's derivative correlation.  Small = long memory of what worked (slower, "
         "more stable modes); large = tracks the last few ticks.",
         ParamValue{0.05}, ParamValue{0.001}, ParamValue{1.0}},
        {"sense", ParamMutability::HotMutable,
         "IMPORT I2: weight on the CONFINING half of the homeokinetic objective — the real ∂G "
         "term (PM's `epsrel`), which sat_lr was a hand-set surrogate for.  It is what stops the "
         "loop collapsing into the degenerate move-nothing minimum (measured decay at 40k: step "
         "rate 12.0 → 5.2 → 2.95).  PM: hexapod 1.5, zoo Sox generator 4.  0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{8.0}},
        {"ctrl_damping", ParamMutability::HotMutable,
         "IMPORT I2's MANDATORY COMPANION: L2 decay on C and h.  sat_lr is the ONLY brake on the "
         "bias integrator h, so retiring it in favour of `sense` without a bound reproduces its "
         "windup (pre-clamp command 14.3 and climbing, 3 of 4 seeds taking zero steps).  PM "
         "supplies this as a separate `damping` param (dog 0.0001, humanoid 0.0001-0.0003) that "
         "we have never had.  0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.01}},
        {"whole_body_c", ParamMutability::ConstructionOnly,
         "IMPORT I7: 0 = four independent per-leg controllers (historical); 1 = ONE controller "
         "spanning every joint of every leg, so inter-leg coordination becomes a learnable entry "
         "of C instead of something that can only arrive mechanically through the body.  The "
         "empirical case: HK discovered the hip2+knee lift synergy unaided (joints that SHARE a "
         "C) while inter-leg coherence falls as ctrl_lr rises (joints that do not).  This is also "
         "the structural difference from the Playful Machine, whose dog/hexapod/humanoid all run "
         "ONE Sox across every joint.  0 = byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"c_init", ParamMutability::ConstructionOnly,
         "SELF-EXCITING controller init (Playful Machine's Sox cInit).  Adds c_init to each "
         "motor's OWN joint-position feedback weight C(j,3j), so the sensorimotor loop starts "
         "at the edge of instability and the HK gradient SHAPES an existing oscillation instead "
         "of having to create one from a dead fixed point.  Sox uses C=cInit·I with cInit "
         "0.7-1.2 at UNITY output gain; here the effective loop gain is motor_gain·c_init, so "
         "the PM-equivalent value is cInit/motor_gain.  0 = off (legacy small-random init, "
         "byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{4.0}},
        {"seed", ParamMutability::ConstructionOnly, "base RNG seed; per-leg seed = base ^ leg",
         ParamValue{int64_t(1234)}, std::nullopt, std::nullopt},
        {"babble_ticks", ParamMutability::ConstructionOnly,
         "motor-babble warmup: for this many proprio frames the model learns from small random commands while the controller stays idle, so HK starts from a model that predicts the body (no startup convulsion).",
         ParamValue{int64_t(200)}, ParamValue{int64_t(0)}, ParamValue{int64_t(100000)}},
        {"babble_isolate", ParamMutability::HotMutable,
         "STRUCTURED BABBLE (2026-08-31): when 1, the warmup babbles ONE MOTOR AT A TIME with "
         "a HELD constant pulse (babble_hold ticks, alternating sign, cycling motors) instead "
         "of all-motor white noise. Measured motivation: an empirical authority probe using "
         "exactly this shape — isolated held pulses — identified the body's pitch/roll "
         "Jacobian cleanly and a hand-gained PD on it stood the duck at 7 rescues/min, while "
         "the model regressed from all-joint white babble plus closed-loop storm held "
         "sign-scrambled authority in every run checked. Isolation removes the inter-motor "
         "confound; the hold matches the servo's multi-tick response (the reason model_trace "
         "exists). Infant motor babbling has exactly this structure. 0 = legacy white babble, "
         "byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"babble_hold", ParamMutability::HotMutable,
         "Held-pulse length in ticks for babble_isolate (the probe's own pulse length).",
         ParamValue{int64_t(6)}, ParamValue{int64_t(1)}, ParamValue{int64_t(50)}},
        {"babble_scale", ParamMutability::HotMutable, "amplitude of warmup babble commands",
         ParamValue{0.3}, ParamValue{0.0}, ParamValue{1.0}},
        {"sat_lr", ParamMutability::HotMutable,
         "anti-saturation rate: pushes the operating point z=Cx+h out of the tanh rails (surrogate for the dropped ∂G term). Keeps the controller in its sensitive band so g'>0 and HK can't freeze.",
         ParamValue{0.02}, ParamValue{0.0}, ParamValue{1.0}},
        {"postural_gain", ParamMutability::HotMutable,
         "postural reflex strength (spinal-tone analog): weak PD pull of the hip2+knee commands toward the standing REST pose (proprio pos=0). Gives HK a stable upright fixed point to bifurcate from. 0 = off. Reward-free.",
         ParamValue{0.3}, ParamValue{0.0}, ParamValue{2.0}},
        {"postural_gain_joints", ParamMutability::HotMutable,
         "per-joint [hip1,hip2,knee] RELATIVE profile (MULTIPLIER) on postural_gain — effective_gain[j] = postural_gain * profile[j]. LOOSEN one joint (e.g. profile [1,0.3,1] → hip2 at 30% tone) so the LEARNED controller (C/Cphi) can move it on top of the reflex, while hip1/knee stay at full tone for stance. postural_gain remains an honest GLOBAL knob (scales every joint). Empty/mis-sized = 1.0 for all (pure scalar). See diag postural_eff for the resulting per-joint gains.",
         std::nullopt, std::nullopt, std::nullopt},
        {"explore_noise", ParamMutability::HotMutable,
         "persistent Gaussian motor-noise σ added every tick. Keeps the prediction error ξ nonzero at fixed points so HK does not freeze; the sensitivity-seeking controller amplifies it into oscillation (the homeokinetic exploration drive).",
         ParamValue{0.05}, ParamValue{0.0}, ParamValue{1.0}},
        {"explore_noise_tau", ParamMutability::HotMutable,
         "Correlation time (ticks) of the exploration noise. 0 = white (a fresh draw every tick, which alone reverses the joint command on ~60% of ticks at full slew — servo thrash on hardware). >0 = per-joint Ornstein-Uhlenbeck with the SAME stationary sigma, so exploration keeps its size and wanders over ~tau ticks instead of flipping. 0 = byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1000.0}},
        {"knee_tuck_target", ParamMutability::HotMutable,
         "override the postural knee-rest target (proprio pos) to drive the statically-stable SPIDER stance (knees tucked, chassis suspended below). +0.7..+0.9 = strong tuck. -99 = use the captured spawn pose.",
         ParamValue{-99.0}, ParamValue{-99.0}, ParamValue{1.0}},
        {"hip2_tuck_target", ParamMutability::HotMutable,
         "override the postural hip2(femur)-rest target to CROUCH the femur so hip2 has leverage to lift/load (default rests at the extended spawn pose → no leverage). Sign/magnitude tune per body. -99 = off (spawn pose).",
         ParamValue{-99.0}, ParamValue{-99.0}, ParamValue{2.0}},
        {"motor_gain", ParamMutability::HotMutable,
         "output amplitude multiplier on the HK command (tanh output, before postural+noise). 1 = raw HK; >1 = stronger/larger leg swings (the legs look weak even though servos are strong).",
         ParamValue{1.0}, ParamValue{0.0}, ParamValue{5.0}},
        {"coupling_gain", ParamMutability::HotMutable,
         "Rung 3 inter-leg Kuramoto coupling strength. Couples the four legs' own emergent phases toward the gait_phase offsets (entrains the twitching legs to the active one, phase-locks all four). 0 = off (one-leg-spins regime); raise to watch the legs synchronize.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{2.0}},
        {"intent_topic", ParamMutability::ConstructionOnly,
         "MOTOR INTENT from the higher loop: ProprioToken [v_forward*, yaw_rate*]. Commit confidence becomes 'am I achieving what I was asked to do' instead of 'how well do I predict myself'. Empty = commit_prec_gain is INERT, deliberately: confidence has no meaning without a goal, and the residual it used to fall back on was MEASURED to anti-correlate with moving well (corr(motor_tle, displacement) = +0.129 -- a moving body is LESS predictable, so a residual-based confidence penalises exactly the behaviour we want).",
         ParamValue{std::string("")}},
        {"explore_floor", ParamMutability::HotMutable,
         "Lower bound on explore_mult, so commit ATTENUATES search instead of abolishing it. explore_mult currently reaches exactly 0.000 under full commit, which is the frozen-but-confident state the operator reads as indecision. 'Play never abstains' -- fix exploration's output, never its right to win. 0 = legacy. Try 0.15-0.3.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"phase_sym_smooth", ParamMutability::HotMutable,
         "SYMMETRIC phase filter -- the repair for phase_vel_smooth's failure. That lever low-passed only the y-arm of atan2(vel, pos), which shrinks and phase-shifts one component, DISTORTS the ellipse, and warps the phase non-uniformly around the cycle. Because L.phase times the power stroke, the stroke then fires at the wrong point and pushes backward as often as forward: net displacement fell 57% (4.51 m -> 1.91 m, straight 0.356 -> 0.121) even while PATH length rose 21.7%. Filtering BOTH arms with the same kernel rotates the phase vector RIGIDLY -- same noise rejection, but the only phase effect is a CONSTANT offset, which stroke_phase already absorbs. 0 = off, byte-identical. ⚠ JUDGE ON net_disp AND straight, never on path length. Try 2-4.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{32.0}},
        {"phase_vel_smooth", ParamMutability::HotMutable,
         "PHASE-REFERENCE REPAIR. Low-passes the velocity arm of the atan2 that produces L.phase -- the quantity the Kuramoto coupling drives toward gait_phase offsets. MEASURED DEFECT: phase_retro = 0.666, i.e. L.phase runs BACKWARDS two ticks in three, so the coordination layer has been coupling to jitter rather than to an oscillator. The cause is structural: the y-arm is a RAW per-tick joint delta (a high-pass filter), whose noise exceeds the (pos-mean) x-arm near the zero crossings of a ~50-tick cycle. Value is an averaging length: 0 = raw delta, byte-identical; 4 = ~4-tick average. JUDGE IT ON phase_retro FIRST -- that is a property of the signal and needs no behavioural claim. Try 2-8.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{32.0}},
        {"fwd_resonance_gain", ParamMutability::HotMutable,
         "fwd_v RESONANCE FEEDBACK. An adaptive-frequency Hopf oscillator is entrained BY forward velocity -- it LEARNS the frequency the body already propels itself at (fwd_v is the one signal we trust; foot contacts measured as a poor proxy for a step, and the knee-derived L.phase is what the coupling currently rides). This gain then couples the leg oscillators TO that measured rhythm, closing the loop: motion -> fwd_v oscillation -> resonator locks -> legs entrain -> the stroke lands where propulsion actually happens -> more motion. Nothing is injected: the reference is the body's own velocity, so it reinforces the rhythm the body FOUND. 0 = off, byte-identical. Watch couple_R, res_freq, res_lock and phase_retro in the graph. Try 0.2-1.0.",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"intent_rhythm_gain", ParamMutability::HotMutable,
         "STRIDE-PROFILE PREDICTION. Adds 'did this stride look like my strides?' to the intent error. A constant v* is a target a legged body CANNOT hold -- it advances in pulses, so a level-seeking error oscillates forever and commit chases it; measured pulse_cv 0.583 with a p90/p50 gap tail of 2.10, IDENTICAL across every commit arm, which is why they all tie. The body learns its own forward-velocity waveform indexed by gait phase (16 bins, LEARNED from what it does -- no rhythm is injected, doctrine §7) and the error becomes this stride's deviation from it. Descending that means 'make this stride like my strides' = consistent forward pulses, with the waveform's SHAPE still chosen by the body. 0 = off, byte-identical. Try 0.5-2.0.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{4.0}},
        {"lookahead_gain", ParamMutability::HotMutable,
         "RUNG 1 -- ACT ON THE PREDICTED STATE. lambda in x_eff = (1-lambda)*x + lambda*x_hat, fed to the controller instead of the raw sensor. The forward model x_hat = A*y + b is already learned every tick but is consumed ONLY to form the residual: today the loop predicts to LEARN and never to ACT, so the controller always acts on stale state while every loop carries delay (sensing, filtering, actuation). This compensates all of it with a quantity already computed. It also subsumes the phase-filter failures -- L.phase times the power stroke, so lag fires the stroke late and the leg drives backward through part of the stride; the fix is to act ahead, not to filter better. 0 = off, byte-identical. NEGATIVE = the wrong-sign control, which MUST regress. Try 0.2-0.6.",
         ParamValue{0.0}, ParamValue{-1.0}, ParamValue{1.0}},
        {"lookahead_mode", ParamMutability::HotMutable,
         "How x_hat resolves the circularity that x_hat_{t+1} = A*y_t + b needs y_t, the very thing being computed. 0 (default) = FIXED POINT: one Jacobi iteration -- y0 from x, x_hat from y0, y1 from x_hat. A true one-step lookahead, one extra matmul per leg. 1 = PREV-ACTION: x_hat = A*prev_y + b, assuming action continuity. Mode 1 is the CHEAP CONTROL: if it matches mode 0 then the effect is not lookahead, it is any perturbation of the controller input.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"lookahead_null", ParamMutability::HotMutable,
         "CONTROL ARM: drop the dynamics term so x_hat := b instead of A*y + b. The prediction keeps its magnitude and its role in the equation but loses all knowledge of how the action moves the body. Separates 'acting on a PREDICTION' from 'shrinking x toward a constant', which would otherwise be a confound indistinguishable in the aggregate metrics. 0 = full model, 1 = null.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"intent_yaw_gain", ParamMutability::HotMutable,
         "Weight on the YAW term of the intent error. 1.0 = the original (v*, w*) 2-vector. 0.0 = PROGRESS OVER GROUND ONLY. Operator, 2026-08-05: \"chassis yaw should not be part of this function since the chassis oscillates constantly while stepping; if heading needs adjusting that must come from some other mechanism that affects the bilateral stride symmetry, not the direction the chassis happens to be facing. The progress over ground relative to the CoG is all that matters.\" That is a separation-of-concerns argument and the other mechanism ALREADY EXISTS: goal_bearing_topic -> the heading PD -> steer_eff -> the bilateral stroke-amplitude differential. A quadruped yaws every stride BY CONSTRUCTION, so penalising instantaneous chassis yaw asks the body to stop doing the thing that moves it -- gait mechanics leaking into a goal-achievement scalar.",
         ParamValue{1.0}, ParamValue{0.0}, ParamValue{4.0}},
        {"commit_prec_gain", ParamMutability::HotMutable,
         "COMMIT AS EARNED PRECISION. Scales the commit window/rise/decay by how well the body is predicting ITSELF right now, measured as the forward-model residual's shortfall against its own running mean (scale-free: nothing is tuned to tle's magnitude). Predicting better than usual => shorter qualifying window, faster ramp, slower release; worse => the reverse. 0 = the fixed schedule, byte-identical. WHY: commit is a precision, and three hand-picked crossover points have now been measured (180/240/90 = 14% stalled, off = 20%, inverted = 22%) -- the constant should be set by the mechanism that ought to set it. It can also engage INSIDE a 1-2 s burst, which a fixed 180-tick window cannot. Try 1.0-3.0.",
         ParamValue{0.0}, ParamValue{-4.0}, ParamValue{4.0}},
        {"commit_window_ticks", ParamMutability::HotMutable,
         "Ticks of sustained forward progress before progress->commit engages at all. Default 180 (3 s). ⚠ MEASURED MISMATCH: bursts last 1-2 s, so at 180 commit arrives AFTER the burst it was meant to protect. Lower it to engage inside a burst.",
         ParamValue{180.0}, ParamValue{1.0}, ParamValue{1200.0}},
        {"commit_rise_ticks", ParamMutability::HotMutable,
         "Ticks to ramp commit to full once engaged. Default 240 (~4 s).",
         ParamValue{240.0}, ParamValue{1.0}, ParamValue{2400.0}},
        {"commit_decay_ticks", ParamMutability::HotMutable,
         "Ticks to release commit once progress falls. Default 90 (~1.5 s) -- tuned for 'release quickly, re-explore', which is right for escaping a stuck state and BACKWARDS for holding a found rhythm. RAISE it to stop abandoning a gait on the first faltering step.",
         ParamValue{90.0}, ParamValue{1.0}, ParamValue{2400.0}},
        {"heading_trim_rate", ParamMutability::HotMutable,
         "THE MISSING INTEGRAL TERM on heading. The controller is P+D only, so a persistent yaw disturbance leaves a NONZERO steady-state steer and one side's stroke sits permanently near its clamp (measured: right legs request 2.10 vs a +-1 limit, 77% clip duty, against 0.70 on the left) -- which is why steering authority is direction-dependent. This learns that DC effort and hands it back. Targets FUNCTIONAL symmetry (zero net yaw), NOT amplitude symmetry, which is where the ~35-lever symmetry family died. 0 = off, byte-identical. Try 1e-4.",
         ParamValue{0.0}, ParamValue{-0.01}, ParamValue{0.01}},
        {"heading_trim_leak", ParamMutability::HotMutable,
         "Per-tick leak on heading_trim (fraction). MANDATORY >0: unbounded integrator windup is this codebase's characteristic failure shape (three documented cases). tau = 1/leak ticks.",
         ParamValue{0.001}, ParamValue{0.0}, ParamValue{0.1}},
        {"c_pair_init", ParamMutability::ConstructionOnly,
         "Give left/right partner legs (0&1, 2&3) the SAME initial control law instead of independent random ones. The skid handedness is seed-random (R/L hip1 demand 3.07/4.35/0.69/0.97 across 4 seeds, and it still flips with all learning off), so no side should start with an advantage. stroke_signs still mirrors the output; fore/aft partners stay different. 0 = legacy per-leg random init. ⚠ Removes half the documented inter-leg symmetry breaker -- measure, do not assume.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"goal_bearing_topic", ParamMutability::ConstructionOnly,
         "L1 NAV SETPOINT. ProprioToken [vx,vy], an EGOCENTRIC unit vector (vy = forward) naming where the nav layer wants to go; atan2(vx,vy) becomes the heading PD's bearing error. Empty (default) = the PD holds the spawn bearing exactly as before = BYTE-IDENTICAL. Deliberately NOT nav_topic: nav_on gates the whole heading PD off (P and D) plus the forward facing gate, which discards the variance collapse the PD exists for.",
         ParamValue{std::string("")}},
        {"speed_topic", ParamMutability::ConstructionOnly,
         "S2 OF THE MICRODUCK PORT: THE SPEED SOCKET. ProprioToken [s], s in [-1, 1], scaling the FORWARD THRUST (the propulsion term of the hip1 stroke only; the steer differential and the heading hold are untouched, so turning stays authoritative at any speed). Empty (default) or never published = 1.0 = byte-identical. 0 = no propulsion (the gait's other terms still run: stepping in place is what to watch for). Negative = REVERSE: the stroke runs the other way. With goal_bearing_topic this completes the level-1 intent boundary the duck's loops drive: [bearing, speed] in, the gait out. Consumer check: speed_msgs.",
         ParamValue{std::string("")}},
        {"goal_bearing_rezero_hold", ParamMutability::HotMutable,
         "With a goal_bearing message, re-zero the heading hold's integrator (heading_bearing_) so that if the loop goes silent the PD holds the heading the body HAS rather than the spawn's. The integrator clamps at +/-2 turns and the robot never sends events.reset, so an hour of right turns would otherwise rail it (port plan trap T4). 0 = legacy, byte-identical; 1 = on. No effect without goal_bearing messages.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"couple_prec_gain", ParamMutability::HotMutable,
         "PRECISION-WEIGHT the Kuramoto neighbour average by each neighbour's OWN prediction error: w_j = (amp_j/(tle_j+eps))^k, L1-normalised. 0 = the legacy uniform mean over the other legs (byte-identical). 1 = the LateralVoter's plain 1/(tle+eps) trust, one layer down: a leg pulls toward its neighbours in proportion to how well each of THEM predicts itself, so a flailing leg stops dragging the other three. NEGATIVE = the wrong-sign control arm (trust the leg that predicts itself WORST). k is a sharpness exponent, not a scale: the normalised weights are invariant to a common factor on the precisions, so nothing here is tuned to the residual's magnitude.",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"phase_joint", ParamMutability::ConstructionOnly,
         "Proprio joint index (0=hip1, 1=hip2, 2=knee) whose motion derives the per-leg oscillator phase L.phase (used by the Kuramoto coupling AND the stroke). -1 = knee (m-1, legacy). Set to 0 (hip1, the fore-aft locomotor joint) to lock coordination to the actual stride rhythm rather than the knee's faster flexion.",
         ParamValue{int64_t(-1)}, std::nullopt, std::nullopt},
        {"rhythm_gains", ParamMutability::HotMutable,
         "Per-joint [hip1,hip2,knee] amplitude of a coherent rhythmic drive sin(L.phase+offset) that locks ALL joints to ONE leg phase/frequency (the intra-leg-coherence fix — the keyframe can only crystallize when a leg's joints share one frequency). Empty/all-0 = off (legacy: only hip1 rhythmic, joints drift to own frequencies).",
         std::nullopt, std::nullopt, std::nullopt},
        {"rhythm_offsets", ParamMutability::HotMutable,
         "Per-joint [hip1,hip2,knee] phase offset (rad) for the rhythmic drive.",
         std::nullopt, std::nullopt, std::nullopt},
        {"cpg_phase_topic", ParamMutability::ConstructionOnly,
         "Optional global CPG phase topic (rhythm.cpg.body) to drive the rhythm from — a clean, entrained phase (leg_phase = cpg_phase + gait_phase[leg]) so the whole body locks to ONE frequency. Empty = use the proprio-derived L.phase.",
         std::nullopt, std::nullopt, std::nullopt},
        {"cpg_embed", ParamMutability::HotMutable,
         "CPG-as-embedding: controller learns a phase-dependent feed-forward y=tanh(C·x + Cphi·[cosφ,sinφ] + h). Cphi is trained to reduce the KEYFRAME error (x*−x) at the command phase (not HK surprise) → a phase-indexed push toward the learned posture. Needs cpg_phase_topic + the objective socket. Cphi starts 0 (byte-identical until learned). false = off.",
         ParamValue{false}, std::nullopt, std::nullopt},
        {"embed_lr", ParamMutability::HotMutable, "Cphi learning rate on the keyframe error (phase-indexed feed-forward).",
         ParamValue{0.02}, ParamValue{0.0}, ParamValue{1.0}},
        {"embed_decay", ParamMutability::HotMutable, "L2 decay bounding the learned Cphi feed-forward.",
         ParamValue{0.001}, ParamValue{0.0}, ParamValue{1.0}},
        {"ctrl_symmetry_gain", ParamMutability::HotMutable,
         "Per-leg controller symmetry coupling: per-tick pull of each leg's learned controller (C,h,Cphi) toward its group's cross-leg average, so the four identical legs converge to ONE control law instead of one specializing into a skid (the RR asymmetry). Needs symmetry_group_of. A learning-time prior (shapes what legs LEARN), not a command. 0 = off (byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"symmetry_group_of", ParamMutability::ConstructionOnly,
         "Per-leg group id (length n_legs) for ctrl_symmetry_gain; legs sharing an id are coupled. Group by SAME stroke-sign to stay sign-safe, e.g. [0,1,0,1] for stroke_signs [1,-1,1,-1] (couples same-side legs). Empty = off.",
         std::nullopt, std::nullopt, std::nullopt},
        {"rhythm_fade_start", ParamMutability::HotMutable,
         "Gate 2: tick to begin linearly fading the rhythm scaffold to 0 (coherent-scaffold wean: the learned keyframe takes over). -1 = disabled.",
         ParamValue{int64_t(-1)}, std::nullopt, std::nullopt},
        {"rhythm_fade_end", ParamMutability::HotMutable,
         "Gate 2: tick at which the rhythm scaffold reaches 0 (must be > rhythm_fade_start).",
         ParamValue{int64_t(-1)}, std::nullopt, std::nullopt},
        {"coupling_fade_start", ParamMutability::HotMutable,
         "Gate 2: tick to begin linearly fading the imposed coupling to 0 (crystallize-then-wean so the learned map takes over). -1 = disabled.",
         ParamValue{int64_t(-1)}, std::nullopt, std::nullopt},
        {"coupling_fade_end", ParamMutability::HotMutable,
         "Gate 2: tick at which coupling reaches 0 (must be > coupling_fade_start).",
         ParamValue{int64_t(-1)}, std::nullopt, std::nullopt},
        {"gait_phase", ParamMutability::HotMutable,
         "per-leg target phase offsets (rad), length n_legs, order [FL,FR,RL,RR]. Default trot [0,π,π,0] (diagonals in phase). The imposed coordination topology; rhythm/frequency emerge.",
         std::nullopt, std::nullopt, std::nullopt},
        {"coord_adapt_rate", ParamMutability::HotMutable,
         "ADAPTIVE COORDINATION: rate the gait_phase offsets crystallise toward the body's OWN emergent per-leg phase pattern (reward-free Hebbian self-organisation — stop imposing the trot, let the coordination self-organise). 0 = fixed offsets. ~0.001 ≈ 16 s.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.02}},
        {"coord_explore", ParamMutability::HotMutable,
         "persistent phase-offset exploration noise (rad/tick) so the coordination never fully freezes — the homeokinetic 'keep probing' for continuous gait improvement. 0 = none.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.1}},
        {"coord_reward_drive", ParamMutability::HotMutable,
         "AGENCY-REWARD search: (1+1) hill-climb probe scale (rad) on the phase offsets, KEEPING probes that raise controllability (forward thrust fwd_v — coordinated propulsion, Goodhart-robust on flat ground). The directional drive for continuous improvement. 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"stuck_explore_gain", ParamMutability::HotMutable,
         "STUCK→EXPLORE desire (active-inference-native propulsion): when forward velocity (fwd_v EMA, compliant) stays below threshold for a sustained window (~5 s), AMPLIFY the exploration channels — explore_noise and the coord phase-search σ — so the gait DISCOVERS a push (curiosity, no external goal). Self-terminating: decays the instant forward progress resumes. Composes with the bearing-hold (which holds heading straight while it searches → directed exploration down the corridor). = max amplification at full stall; 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{5.0}},
        {"progress_commit_gain", ParamMutability::HotMutable,
         "progress→COMMIT desire (lever C, the inverse twin of stuck→explore): when forward progress (fwd_v EMA) stays HIGH for a sustained window (~3 s), ramp a boost that (1) DAMPS the exploration channels (coord phase-search σ + explore_noise) so the gait stops re-searching a found push, and (2) ADDS stroke thrust so it drives into the committed direction. Kills the exploratory dither once a push is found; self-correcting (decays the instant progress falls, re-opening exploration). Mutually exclusive with stuck→explore by construction. Egocentric. = max exploration-damp + thrust-add at full commit; 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{3.0}},
        {"forward_flow_gain", ParamMutability::HotMutable,
         "forward-FLOW homeostat (lever D, homeokinesis applied to locomotion): amplify stroke thrust ∝ the QUALITY of forward flow = magnitude · predictability (strong AND steady fwd_v). A predictability weight 1/(1+k·volatility) rewards smooth forward flow, not raw speed — the homeokinetic heart (predictable sensorimotor flow is intrinsically sought). Continuous (no threshold), self-easing when flow turns erratic. Egocentric. = max stroke amplification at ideal flow; 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{2.0}},
        {"stance_lift_gain", ParamMutability::HotMutable,
         "STANCE-LIFT (belly-up while walking, chassis protection): a KNEE bias applied ONLY to legs currently in STANCE (planted — Cruse foot-height detector) to hold the chassis high off the ground it can push against. Traction-preserving (pushes off planted feet; unlike the hip2 height_homeo lift which rotates the feet off the slope) and rhythm-safe (swing legs get NO bias, so the stepping cycle is untouched — the 'DC knee bias kills the gait' warning only applies to an UNGATED bias). Held constant (not faded) so the belly rides high during fast flat traversal. Requires feet_topic wired. Sign set empirically (which knee dir raises the chassis on a planted foot). 0 = off.",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"swing_descend_gain", ParamMutability::HotMutable,
         "SWING DESCENT (operator-diagnosed 2026-08-10).  swing_tuck_hip2 lifts through the ENTIRE swing and fights the landing -- rear feet plant unsettled and the stroke sweeps back before full contact (the -15% transport of the tuck+pair).  Past half of the leg's OWN running swing duration (self-scaled fraction, no tick constant), hip2 flips from the lift bias to +this (press down, Rule-5 sign) so the foot plants before the stroke reverses; the knee keeps its fold.  Requires contact_topic + swing_tuck active.  0 = off, byte-identical.  Measured 2026-08-10: transport recovers dose-monotonically but rhythm pays (cv 0.75->0.89) -- V3 BASE shipped with it OFF.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"swing_descend_knee", ParamMutability::HotMutable,
         "SWING DESCENT, the KNEE half (operator-diagnosed 2026-08-14: rear legs swing forward "
         "then back WITHOUT PLANTING -- the shank keeps its fold through descent and the foot "
         "never reaches the ground).  During the descent phase (same self-scaled past-half-swing "
         "trigger as swing_descend_gain) the knee flips from fold to EXTEND toward the ground: "
         "y_knee += swing_tuck_knee - this.  MEASURED 2026-08-14 (n=6, 0.3/0.6): REGRESSION -- "
         "transport -30%, cv 0.75->0.87/0.89, falls appear; extending through EVERY descent "
         "stabs healthy swings.  Kept as the recorded arm; use swing_overdue_knee instead.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.5}},
        {"rear_land_gain", ParamMutability::HotMutable,
         "REAR LANDING SEQUENCE part 1 (operator 2026-08-14: rear legs lift hip2+knee high, then "
         "hip1/hip2/knee all move AT ONCE on the stroke — the drop must come FIRST).  During the "
         "descent phase (the self-scaled past-half-swing trigger), REAR legs only: hip2 presses "
         "down (0.5x this) and the knee SERVOS toward rear_knee_plant (closed-loop — the open-loop "
         "descent extension was the measured 2026-08-14 regression).  Front legs untouched.  "
         "0 = byte-identical.", ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.5}},
        {"rear_knee_plant", ParamMutability::HotMutable,
         "The rear plant angle rear_land_gain servos toward: slightly FLEXED (+) so the shank "
         "lands with push traction (operator: 'the knee is not bent enough to gain traction').",
         ParamValue{0.2}, ParamValue{-0.5}, ParamValue{0.8}},
        {"rear_push_ext", ParamMutability::HotMutable,
         "REAR LANDING SEQUENCE part 2: while a REAR leg is PLANTED and its hip1 is actually "
         "sweeping (the power stroke), the knee extends slightly (-knee = push down/back), scaled "
         "by the leg's own running |dhip1| (self-scaled, no hand constant).  'THEN hip1 swings "
         "back with a bit of knee extension.'  0 = byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.5}},
        {"swing_overdue_knee", ParamMutability::HotMutable,
         "TOUCHDOWN-SEEKING knee (the ERROR-FORM of the planting lever: 'contact was expected by "
         "now and none arrived').  Fires ONLY when a swing runs PAST the leg's own running-average "
         "swing duration (self-scaled, no tick constant): knee extension grows with lateness "
         "(bias = this * min(1, age/dur - 1)), releasing on contact.  Healthy swings (age <= own "
         "average) are untouched BY CONSTRUCTION -- the constant-descent form measured its rhythm "
         "cost precisely here (it extended every swing).  0 = byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.5}},
        {"coord_cv_weight", ParamMutability::HotMutable,
         "SELECT STEP-INTERVAL REGULARITY (P4 arm 3b).  Penalizes the mode-1 coordination fitness by the window's mean |interval - running period| / period over DEBOUNCED touchdowns (the v3 step machinery's accepted intervals -- micro-lift chatter excluded by construction).  Arm 3 measured that touchdown-PHASE consistency selects robustness but cannot buy TIME-regularity (step_cv 0.98 at every dose, because consistent phase on an irregular clock is still irregular in time); this selects the operator's step-regularity number LITERALLY, against each leg's own habitual period -- egocentric, intrinsic, no task quantity.  Requires contact_topic + fitness mode 1.  0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"coord_td_weight", ParamMutability::HotMutable,
         "SELECT RHYTHM, DON'T FORCE IT (P4 arm 3).  Adds a touchdown-consistency bonus to the mode-1 coordination fitness: the per-probe-window resultant of L.phase at raw contact onsets (1 = every touchdown lands at one phase).  The (1+1) search then DISCOVERS gait_phase offsets under which stepping is regular, instead of any mechanism imposing timing -- arms 1-2 measured that smoothing/locking/offsetting the phase all break stroke-limb alignment (the phase is a state observation), while arm 1 proved rhythm CAN move when the stroke genuinely reorganizes (step_cv 0.97->0.82).  Selection is the doctrine-native carrier: the body keeps coordinations whose touchdowns it can predict.  Requires contact_topic + fitness mode 1.  0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"phase_td_pull", ParamMutability::HotMutable,
         "TOUCHDOWN-CONSISTENCY PHASE OFFSET (P4 arm 2).  Rotates each leg's phase by a slow per-leg offset nudged at every ACCEPTED touchdown (v3 back-dated debounce) toward that leg's own RUNNING mean touchdown phase -- so touchdowns become phase-CONSISTENT without any imposed reference, and every consumer (stroke, Kuramoto coupling, amplitude homeostat, coordination fitness) rotates TOGETHER, preserving the inter-leg coherence that per-leg stroke locking destroyed (stroke_phase_src=1: step_cv 0.97->0.82 -- the first regularity move on the books -- but net_z 6.49->0.23, twice measured).  Self-consistency, not a clock: the target is the leg's own habit.  0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.5}},
        {"stance_release_frac", ParamMutability::HotMutable,
         "STROKE-DIRECTION-AWARE STANCE RELEASE.  The stance biases (stance_lift + its hip2 fraction) press a planted leg down through its ENTIRE stance -- including the measured 7-9 ticks after that leg's own COMMANDED stroke has reversed (flbrake.py 2026-08-09: liftoff lags the commanded reversal body-wide with only 2-3 ticks of servo slew, and the pressed window costs -0.004..-0.015 g/tick of braking shear per leg; posture knobs redistribute WHICH leg pays, never the toll).  From the tick a planted leg's own commanded hip1 delta flips sign (recovery onset), multiply its stance biases by (1 - this) until it leaves stance; reset at the next touchdown.  Fully egocentric (the brain's own command stream), no propulsive-sign convention needed -- whichever way the stroke was going, continuing to press after it turns around is what delays the lift.  Candidate for the shuffle attractor (a stance bias pressing all four planted feet through recovery is a stall-shaped loop).  0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"swing_hyst_frac", ParamMutability::HotMutable,
         "SWING-DETECTOR DEADBAND, in units of the foot's own running mean-absolute-deviation from its height EMA. The bare `foot_y > foot_y_ema` test has NO deadband, so it splits ~50/50 by construction — it reports gait PHASE, not ground contact — and it closes a positive feedback loop with any consumer that moves the foot (stance_lift, Cruse): bias lifts the foot above its EMA → declared swing → bias removed → foot drops → declared stance → bias returns. That relaxation oscillator runs at the EMA's ~50-tick timescale and competes with the body's own ~70-tick stride, so its cost scales with the consumer's gain. The band stays RELATIVE (foot_y is world-Y; an absolute threshold would call a planted foot on raised terrain permanently swinging — the blindness that retired chassis_y_norm) and self-scales to the gait's own amplitude rather than being tuned. ~1.0 ≈ one mean deviation of hold. 0 = legacy no-deadband detector (byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{3.0}},
        {"homeo_leak_upright_only", ParamMutability::HotMutable,
         "POSTURE-GATE the homeostat leak: forget fast while upright, STOP forgetting while uprightness is below this, so the integrators can accumulate and escalate out of a bad posture. This is the INVERSE of homeo_upright_gate (which froze the integrators while inverted and removed the 40x escalation that rights the robot) and a cleaner reading of the same operator finding than homeo_leak_progress_gate, which cannot distinguish CLIMBING from STUCK — gating on forward progress switches the leak off on the hump where the robot legitimately slows, readmitting the height windup (measured hump 6.09 -> 4.84). Requires upright_topic. ~0.5 = stop forgetting past ~60 deg of tilt. 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"homeo_leak_progress_gate", ParamMutability::HotMutable,
         "PROGRESS-GATE the homeostat leak: scale it by forward progress, so the integrators forget fast while the body is getting somewhere and stop forgetting entirely while stalled. A CONSTANT leak is wrong for the same reason a freeze is — the wind-up is not only damage, it is the escalation that escapes a bad posture. Found by hand and replicated: with leak=5 the robot could NOT get off a 30-degree wall; leak=0 let it accumulate until it escaped, then leak=5 restored the walk quickly. This automates that two-position law on height_rest_frac (1 at rest, 0 cruising), which the module already maintains. Forgetting is a luxury of success. 0 = constant leak (byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"homeo_leak_cycles", ParamMutability::HotMutable,
         "HOMEOSTAT LEAK, in STRIDE CYCLES: the time constant over which height_bias and amp_gain forget toward neutral (0 lift / unity gain). Makes their memory finite by construction, which is the fix for the inversion-forgetting failure — that was not excess plasticity but ASYMMETRIC plasticity: both wound fast in one direction and could not return (amp_gain only unwinds when amp_ema EXCEEDS target; height_bias is multiplied by height_rest_frac which -> 0 while moving, so walking froze it). A leak needs no regime classifier, no uprightness signal and no snapshot, and unlike a freeze it never blocks the wind itself — so the 40x amplitude escalation that rights an inverted robot is preserved, it just does not persist. Rate is derived from the body's own measured omega (rhythm_topic), so it tracks the actual gait frequency instead of being a tuned tick count. SMALL values are the useful regime: a persistent error balances the leak at x ~ k*err/lambda, so ~2-3 cycles bounds an excursion AND forgets it in a couple of seconds, whereas ~10 cycles barely bounds it at all. 0 = off (byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{60.0}},
        {"rhythm_topic", ParamMutability::ConstructionOnly,
         "Body-rhythm topic (rhythm.body.gait from BodyRhythmTracker: [cos, sin, omega]). Only omega is read, to express homeo_leak_cycles in stride cycles. The CPG's own phase token carries no omega, hence a separate input. Empty = fall back to a default stride period.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"homeo_upright_gate", ParamMutability::HotMutable,
         "UPRIGHT GATE for the homeostat integrators (height_bias, amp_gain): freeze them whenever uprightness (cos_pitch*cos_roll, ~basis.y.y from the accelerometer) falls below this. Both integrate toward setpoints that are MEANINGLESS when the body is not upright — the belly rangefinder is not looking at the ground it stands on, and amp_target is unreachable — so an inverted episode rails both and they never return. Measured 2026-07-26: after a self-righting from inversion, forward progress stayed NEGATIVE for 7200+ ticks with height_bias pinned at its clamp and amp_gain stuck 30-40x high, while the LEARNED structures (HK self-model, phase search) recovered fine. So this forgetting is an integrator-windup bug, not a learned-weights problem. ~0.5 = freeze past ~60 deg of tilt. 0 = off (byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"homeo_pose_hold", ParamMutability::HotMutable,
         "POSE HOLD for the amplitude homeostat (2026-11-18). While a planner owns the legs through the pose socket (pose_topic, engage e), the gait's own oscillation is not what the body does: amp_ema reads near zero against amp_target and the integrator winds amp_gain to its ceiling (measured 0.1 -> 5.0 over a four-minute sequencer bout; handed the legs back, the gait starts at fifty times its working gain and the body flipped in 2 of 4 seeds). With this > 0 the integration AND the leak are scaled by the gait's own share of the command, 1 - e: a gait that does not own the legs holds its gain (held, not decayed, not trained on another controller's motion). 0 = off (byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"height_unwind_free", ParamMutability::HotMutable,
         "ASYMMETRIC WINDUP FADE for height_bias. The windup fix multiplies the height integration by height_rest_frac (which -> 0 while moving forward), so a bias cannot wind up while walking — but it equally cannot UNWIND while walking, so a value railed during a disruption is latched for as long as the robot keeps trying to walk. Non-zero fades ONLY the winding direction, preserving the incline fix while letting a railed bias recover. 0 = legacy symmetric fade (byte-identical).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"coord_fitness_mode", ParamMutability::HotMutable,
         "Which fitness the (1+1) coordination search (coord_reward_drive) ranks probes by. 0 = LEGACY forward-velocity — a TASK REWARD, which §5.1 forbids and which is what gives the ratchet something destructive to lock in (a thrash that momentarily scores high fwd_v while escaping becomes the incumbent, and every normal probe afterwards is reverted back to it). 1 = REWARD-FREE: coherence · activity / (1 + tle) — phase-lock quality × oscillation amplitude ÷ forward-model error, containing no position/distance/velocity term. All three factors are needed: coherence alone is maximal on a FROZEN body (φ=atan2(0,0)=0 for every leg → Kuramoto R=1), 1/(1+tle) alone also favours freezing (a still body is trivially predictable), and the activity factor is the homeokinetic normalisation that kills both. 0 = byte-identical legacy.",
         ParamValue{int64_t(0)}, ParamValue{int64_t(0)}, ParamValue{int64_t(1)}},
        {"coord_probe_ticks", ParamMutability::HotMutable,
         "window (ticks) per agency-reward probe; fitness measured over its back half (after the gait settles to the new offsets). ~240 = 4 s.",
         ParamValue{240}, ParamValue{60}, ParamValue{1200}},
        {"coord_stab_penalty", ParamMutability::HotMutable,
         "AGENCY-REWARD edge-of-chaos guard: subtracts coord_stab_penalty * |tilt| from each probe's fitness, so probes that go faster by going wobbly are rejected. Keeps the climb on the alive (predictable) side of the controllability frontier. 0 = pure thrust fitness.",
         ParamValue{0.3}, ParamValue{0.0}, ParamValue{2.0}},
        {"coord_lat_penalty", ParamMutability::HotMutable,
         "AGENCY-REWARD anti-crab term: subtracts coord_lat_penalty * |lateral velocity| from each probe's fitness, so the search rejects phase patterns that thrust forward by fishtailing sideways. Straightens the gait (cancels the rear-leg-antiphase crab/wobble the forward-only fitness left unpenalised) and is expected to RAISE transport efficiency. 0 = off (crab allowed).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{2.0}},
        {"coord_intent_nav", ParamMutability::HotMutable,
         "SYMMETRIC CONTROLLABILITY reward. 0 = the agency search rewards FORWARD velocity (legacy). >0 = it rewards velocity toward the INTENDED direction (the target_compass bearing) — i.e. progress toward the goal, whether that needs going forward OR turning. Generalises the forward-only agency reward (forward = intent straight ahead); a substrate motivated to ACHIEVE its intent, symmetric for forward and turns. Falls back to forward when no target is present.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"cruse_gain", ParamMutability::HotMutable,
         "CRUSE/Walknet inter-leg coordination CORRECTOR on hip2 (foot lift). Continuous bias: Rule 1 (anterior leg in swing → hold this leg in stance, +hip2 down), Rule 2 (anterior just-planted → release this leg's swing, −hip2 up), Rule 3 (contralateral in swing → hold stance). Catches per-leg co-swing / support-loss the MotorEPM rhythm alone leaves; needs the rhythm it cannot itself generate. 0 = off.  NEGATIVE allowed for the sign-flip audit (inverts plant↔lift).",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"cruse_rule3_weight", ParamMutability::HotMutable,
         "Rule 3 (contralateral load tolerance) weight relative to Rule 1 (anterior). 0.5 = contralateral hold is half-strength vs the anterior coupling. ⚠️ INERT UNLESS cruse_gain != 0 — this is a sub-weight INSIDE the cruse_gain block, not an independent lever, so its non-zero default DISPLAYS AS ENABLED in the panel while doing nothing. Check cruse_gain before crediting or blaming this knob (see the ledger's `postural_gain_joints` silent-no-op case: a knob that cannot act still looks causal).",
         ParamValue{0.5}, ParamValue{0.0}, ParamValue{2.0}},
        {"cruse_rule2_window", ParamMutability::HotMutable,
         "ticks after the anterior leg's touchdown during which Rule 2 actively releases this leg's swing (the constructive lift). ~15 = 0.25 s @ 60 Hz. ⚠️ INERT UNLESS cruse_gain != 0 (sub-parameter of the cruse_gain block, same trap as cruse_rule3_weight).",
         ParamValue{15}, ParamValue{1}, ParamValue{120}},
        {"cruse_rule5_gain", ParamMutability::HotMutable,
         "CRUSE Rule 5 (load distribution): a leg in stance presses its foot down (hip2+knee) ∝ the number of OTHER legs currently in swing — redistributing the swinging legs' weight onto the planted ones. More normal force → more friction → less foot scrub (the stance feet were sliding ~3-4× the body's progress). Shifts CoG onto the support. 0 = off.  NEGATIVE allowed for the sign-flip audit.",
         ParamValue{0.0}, ParamValue{-1.0}, ParamValue{1.0}},
        {"upright_topic", ParamMutability::ConstructionOnly,
         "Uprightness topic (reality.proprio.upright = chassis basis.y.y): +1 upright, 0 on its side, -1 inverted. Required for homeo_upright_gate to do anything. Do NOT rely on tilt_topic for this — the body's publish_tilt defaults FALSE, so tilt never arrives headless and the gate becomes silent dead code. Empty = no subscription.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"contact_topic", ParamMutability::ConstructionOnly,
         "TRUE per-leg ground-contact topic (reality.proprio.foot_contact) — the physics touch flag, and the sensor a REAL picrawler has (a foot switch). When set, a leg is in SWING iff it is not touching: a MEASUREMENT, with none of the chatter or latching the height proxy suffers. When empty, MotorEPM falls back to INFERRING contact from foot height vs that foot's own moving average, which measured 40.3 % 'swinging' while the feet were genuinely down 99.3 % of the time — and every consumer of the swing state (stance_lift, all Cruse rules) gated on that error. This topic was already being published every tick and was simply never wired. Empty = legacy inference (byte-identical).",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"leg_phase_topics", ParamMutability::ConstructionOnly,
         "LEG-PHASE SOCKET (gait audit 2026-10-12). One ProprioToken topic per leg, [cos phi, sin phi, swing (1/0), load share], "
         "from a module that owns a per-leg phase the leg's own LOAD holds (LoadPhaseGait: dphi = omega - sigma N cos phi). "
         "Subscribing alone changes nothing; the three consumers below each have their own gain-0 guard. Empty = byte-identical.",
         ParamValue{std::vector<std::string>{}}, std::nullopt, std::nullopt},
        {"leg_phase_stroke", ParamMutability::HotMutable,
         "1 = the power stroke rides the EXTERNAL leg phase (sin(phi + leg_phase_offset)) instead of L.phase, the atan2 readout "
         "of the knee it drives (retrograde 2 ticks in 3; the coupling closes a loop on its own output). The phase is an "
         "integrator held by load, so it is monotone and knows contact by construction. 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"leg_phase_offset", ParamMutability::HotMutable,
         "Stroke offset on the external phase (radians). The phase's convention: swing in (0, pi), touchdown at pi, stance in "
         "(pi, 2pi). -pi/2 makes the hip target -cos phi: fully forward at touchdown, sweeping back through stance. "
         "The hip's sign convention per leg is stroke_signs, as before.",
         ParamValue{-1.5707963267948966}, std::nullopt, std::nullopt},
        {"leg_phase_swing", ParamMutability::HotMutable,
         "1 = the stance/swing state every gated term reads (stance_lift, its hip2 half, the Cruse rules) is the external "
         "phase's swing flag, not the foot-height detector (measured to read body ATTITUDE: FK of a servo target array brain "
         "mode never writes). 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"leg_phase_lift_hip2", ParamMutability::HotMutable,
         "Phase-shaped swing lift, femur half: y[hip2] += gain * max(0, sin phi). Negative = femur up (the swing_tuck sign). "
         "Smooth by construction (no gate edge). 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"level_gain", ParamMutability::HotMutable,
         "LEVEL REFLEX ON PLANTED LEGS. y[hip2] += gain * (front * sin pitch + left * sin roll) on legs in STANCE only "
         "(in_swing_ = 0; with leg_phase_swing on, that is the load-held phase's stance half). The error it descends is the "
         "chassis attitude against level, read from tilt_topic (the fused accelerometer on the robot, the modelled one in the "
         "sim with HONEST_UPRIGHT + PUBLISH_TILT). Differs from the refuted balance_gain in exactly the gate: that term pressed "
         "every leg, swing legs included, with god's-eye tilt. Negative = the wrong-sign control. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"level_knee_gain", ParamMutability::HotMutable,
         "The KNEE half of level_gain: y[knee] += gain * (front * sin pitch + left * sin roll) on planted legs (knee + = fold "
         "= raise the corner, the stance press's sign). With level_gain this is the whole-leg corner-altitude reflex the "
         "operator asked for. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stroke_level_gain", ParamMutability::HotMutable,
         "STROKE GATED BY THE LEVEL ERROR. The hip stroke amplitude is scaled by max(floor, 1 - gain * |tilt|), |tilt| = "
         "sqrt(sin^2 pitch + sin^2 roll) from tilt_topic. Measured (2026-10-13): on the load-held phase every fall is a slow "
         "tilt ramp driven by one planted leg's 1.3-1.9 rad hip sweep, and a hip2 level reflex cannot catch it; withholding "
         "the push while the chassis is off level removes the cause rather than fighting the effect. The STEER half of the "
         "stroke (the heading hold) is not gated. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"current_topic", ParamMutability::ConstructionOnly,
         "Servo-branch current in amps (sense.servo_current: the INA on the robot, the power model in the sim). Empty = no "
         "subscription, byte-identical.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"current_gate_lo", ParamMutability::HotMutable,
         "CURRENT GATE on the push: the propulsion term fades linearly from full at this current to zero at current_gate_hi "
         "(a 5-tick EMA of the current). The HAT's rail browns out and its MCU resets above ~2.4 A (2026-10-05/18); a stalled "
         "servo draws ~1 A. hi <= lo = off, byte-identical. The steer keeps its authority.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"current_gate_hi", ParamMutability::HotMutable, "The current (A) at which the push is fully withheld.", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stuck_topic", ParamMutability::ConstructionOnly,
         "StuckSense's output (reality.proprio.stuck, [score, deficit, expected, observed]). Empty = no subscription, byte-identical.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"stuck_gate_src", ParamMutability::HotMutable,
         "What the stall gate reads. 0 = StuckSense's combined score (its stall channel is stride noise on carpet and withheld "
         "the push 48 % of a walking run, 2026-10-18). 1 = the RANGE channel alone (values[4]: commanding forward with a surface "
         "ahead that does not get closer; needs StuckSense expect_from_cmd > 0 to speak at a real stall).",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stuck_gate_tau", ParamMutability::HotMutable, "EMA (ticks) on the gate's input; 0 = raw.", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stuck_gate_gain", ParamMutability::HotMutable,
         "STALL GATE: the propulsion term is scaled by 1 - gain * stuck score (clamped at 0). On 2026-10-18 the robot browned "
         "out pushing on an obstacle two seconds after the stuck sense fired with nothing acting on it. 1 = a fully stalled body "
         "stops pushing. The steer keeps its authority (turning away is how it gets free). 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stroke_level_smooth", ParamMutability::HotMutable,
         "EMA weight per tick on the |tilt| the level gate reads (0.1 = ~10 ticks). On the robot the fused tilt is noisy "
         "and a per-tick gate turned it into ~30 command reversals a stride (the sim: 13). 0 = raw, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stroke_level_steer", ParamMutability::HotMutable,
         "1 = the level gate also scales the steer differential (the heading hold / nav turn) on the hip stroke; 0 = the steer "
         "keeps full authority (the arena form). In the walled room the turns commanded by the avoid loop drive one side's hip "
         "through its full range every stride and the body tips about ten times per 12 000 ticks; a turn is a push. "
         "0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stroke_level_ref_tau", ParamMutability::HotMutable,
         "LEVEL GATE REFERENCE. 0 = the gate reads absolute tilt (a side slope withholds the push for good). tau > 0 (ticks) = "
         "the gate reads the DEVIATION of the tilt from its own running mean (alpha = 1/tau): a slope becomes the new normal "
         "within tau ticks and only transients withhold the push. Try 150-400. 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"level_int_gain", ParamMutability::HotMutable,
         "PER-LEG REST-LENGTH INTEGRATOR on planted legs. Each planted leg integrates its corner error e = front*sin pitch + "
         "left*sin roll into its OWN offset on hip2 and knee (both +, raise the corner): off += gain * e per tick, |off| <= "
         "level_int_max, frozen while not upright (upright < 0.5), zeroed on a reset. The operator's rule: planted legs hold the "
         "altitude of their corner. A terrain-written per-leg rest pose; quasi-static. Try 0.001-0.005. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"level_int_planted_only", ParamMutability::HotMutable,
         "1 = the per-leg integrated offset is applied only while that leg is planted; in swing the leg lifts from the shared "
         "rest pose. 0 = applied in swing too (measured to cancel the swing lift on a leg with a large positive offset).",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"kin_route", ParamMutability::HotMutable,
         "KINEMATIC ROUTE for the other stance-length terms (needs press_kin and jac_topic): the stance reach and the corner "
         "integrator's positive offset are applied along the leg's own lift direction (the press's feet_jac direction), "
         "the integrator's negative offset through the femur only, and the reach stops growing while the leg's lift gain is "
         "below press_kin_min. Robot 2026-10-27: a leg folded under (knee +0.58, knee gain negative) while the reach and "
         "the integrator, both blind to the leg's geometry, kept adding knee fold. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"level_int_zero_mean", ParamMutability::HotMutable,
         "1 = the per-leg integrated offsets are held zero-mean across the legs (each update subtracts their mean): the "
         "integrator tilts the body and never raises or lowers it, so it cannot cancel the learned stance press. Robot "
         "2026-10-26: planted legs read themselves as the high corner in a trot and all four offsets ran to -0.30 against a "
         "press at +0.30. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stride_center_gain", ParamMutability::HotMutable,
         "STRIDE-CENTRE HOMEOSTAT, per leg: off -= gain * EMA(achieved hip1) per tick, |off| <= stride_center_max, applied to the "
         "hip command, so each hip's time-average returns to neutral. The load-held phase dwells at lift-off and leaves every "
         "hip trailing by ~0.06 rad (measured, not learned), which loads the rear. Try 0.001-0.003. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stride_center_tau", ParamMutability::HotMutable, "EMA length (ticks) of the achieved hip1 the centre homeostat reads; longer than a stride.", ParamValue{200.0}, std::nullopt, std::nullopt},
        {"stride_center_max", ParamMutability::HotMutable, "Bound on the per-leg centre offset (command units).", ParamValue{0.3}, std::nullopt, std::nullopt},
        {"lift_relative_gain", ParamMutability::HotMutable,
         "SAG-RELATIVE LIFT (sim form): per leg, EMA of the femur's stance sag (hip2 command minus achieved, while planted); in "
         "swing y[hip2] -= gain * sag * max(0, sin phi) on top of leg_phase_lift_hip2, so a femur that sags under load lifts "
         "further and its foot still clears. 1 = compensate the full sag. Reads the achieved joint: the robot form must come "
         "from the foot sensor. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"lift_relative_tau", ParamMutability::HotMutable, "EMA length (ticks) of the stance sag.", ParamValue{200.0}, std::nullopt, std::nullopt},
        {"level_int_src", ParamMutability::HotMutable,
         "The corner error the per-leg integrator reads. 0 = front/left projection of pitch and roll (tilt_topic). 1 = THE "
         "COMMANDED-FK CORNER SENSOR: e_i = mean over planted feet of commanded depth under gravity minus this foot's (metres, "
         "from feet_topic = feet_y_gravity_cmd_imu with the body's CMD_FK_SOURCE=1), so level_int_gain is per metre per tick "
         "(try 0.02-0.05). A planted foot shallower than the others sits under a low corner and lengthens.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"swing_clear_m", ParamMutability::HotMutable,
         "SWING CLEARANCE from the commanded-FK corner sensor: target height (m) of a swing foot above the planted feet's "
         "plane, read near mid-swing. Each leg's phase lift is scaled toward it (scale in [1, swing_clear_max]), so a foot "
         "whose command would not clear lifts further. Needs leg_phase_lift_* and the commanded FK. 0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"swing_clear_gain", ParamMutability::HotMutable, "Per mid-swing tick: scale += gain * (swing_clear_m - clearance).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"swing_clear_max", ParamMutability::HotMutable, "Upper bound on the per-leg lift scale.", ParamValue{3.0}, std::nullopt, std::nullopt},
        {"level_int_max", ParamMutability::HotMutable,
         "Bound on each leg's integrated offset (command units; the stance press is 0.5).",
         ParamValue{0.3}, std::nullopt, std::nullopt},
        {"stroke_swingload_gain", ParamMutability::HotMutable,
         "SWING-LOAD PUSH GATE (Tegotae plan 7.6). The propulsion term is scaled by max(floor, 1 - gain * e), e = the "
         "largest swing-weighted load of any foot that should be in the air: max_j max(0, sin phi_j) * N_j, from the "
         "load-held phase tokens (rhythm.leg.*, values[3]; body weights under LoadPhaseGait load_mode 1). The error it "
         "descends: a foot whose phase says swing still carries weight, because the stance legs' push pitches the body "
         "onto it. The stance legs withhold the push until it is off the ground. Steer is untouched. 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stroke_swingload_floor", ParamMutability::HotMutable,
         "The swing-load gate never scales the push below this fraction.", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stroke_level_floor", ParamMutability::HotMutable,
         "The least fraction of the stroke the level gate leaves (0 = it may stop the push entirely).",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"swing_gate_src", ParamMutability::HotMutable,
         "What the contact-gated terms (swing_tuck, the rear landing sequence) read as 'airborne'. 0 = the raw foot-contact "
         "flag (byte-identical). 1 = the stance/swing state (the load-held phase's swing half under leg_phase_swing): on the "
         "robot the raw flag flickers at the FSR threshold and every flicker toggles a bias (2026-10-13: 30-45 command "
         "reversals a stride on hip2/knee against the sim's 6-20).",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"conf_gain", ParamMutability::HotMutable,
         "CONFIDENCE HANDOVER (Tegotae plan 7.22): the LPG terms (phase stroke, swing lift, stance press, stance reach) are scaled "
         "by 1 - gain * (1 - conf), conf = ramp(support) * ramp(upright); support = smoothed share of stance-phase legs whose foot "
         "touches. Needs leg_phase_topics, contact_topic and the tilt (or upright) topic. 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"conf_tau", ParamMutability::HotMutable, "Ticks of the support EMA.", ParamValue{25.0}, std::nullopt, std::nullopt},
        {"conf_support_lo", ParamMutability::HotMutable, "Support at which confidence is 0.", ParamValue{0.2}, std::nullopt, std::nullopt},
        {"conf_support_hi", ParamMutability::HotMutable, "Support at which confidence is 1.", ParamValue{0.6}, std::nullopt, std::nullopt},
        {"conf_upright_lo", ParamMutability::HotMutable, "Upright (basis y.y) at which confidence is 0.", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"conf_upright_hi", ParamMutability::HotMutable, "Upright at which confidence is 1.", ParamValue{0.7}, std::nullopt, std::nullopt},
        {"conf_noise", ParamMutability::HotMutable, "Extra undirected motor noise sigma, times the lost confidence (1 - conf_eff).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"conf_noise_shaped", ParamMutability::HotMutable, "1 = the shaped handover search (7.23: OU, knee-symmetric, escalating); 0 = the 7.22 white form.", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"conf_noise_tau", ParamMutability::HotMutable, "Shaped search: OU hold time (ticks); 0 = white.", ParamValue{15.0}, std::nullopt, std::nullopt},
        {"conf_noise_knee_fold", ParamMutability::HotMutable, "Shaped search: scale on the knee's fold-side noise (0.27 = symmetric in radians on this body).", ParamValue{0.27}, std::nullopt, std::nullopt},
        {"conf_noise_esc_max", ParamMutability::HotMutable, "Shaped search: amplitude multiplier reached after conf_noise_esc_ticks of low confidence.", ParamValue{1.0}, std::nullopt, std::nullopt},
        {"conf_noise_esc_ticks", ParamMutability::HotMutable, "Shaped search: ticks of low confidence per +1 of escalation.", ParamValue{50.0}, std::nullopt, std::nullopt},
        {"conf_panic_upright", ParamMutability::HotMutable, "Panic latches while upright (basis y.y) is below this (on its back); -2 = never (7.23).", ParamValue{-2.0}, std::nullopt, std::nullopt},
        {"conf_panic_suspend", ParamMutability::HotMutable, "Panic suspends the handover: conf_eff -> 1 as panic engages (x panic_eff), so inverted/hard-stuck the LPG terms and the learned layer they feed run as without it, and the search noise stops; 0 = off (7.24).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"belly_topic", ParamMutability::ConstructionOnly, "Belly clearance in metres, unclipped (reality.proprio.belly_m), for the learned stance height. Empty = no subscription (7.28).", ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"tuck_learn_rate", ParamMutability::HotMutable, "LEARNED STANCE HEIGHT: the femur rest angle (hip2 rest, u) moves by rate * (target - belly) per tick (per metre) while upright, supported and with a fresh belly reading; it replaces hip2_tuck_target as every leg's hip2 rest. 0 = off, byte-identical (7.28).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"tuck_learn_target_m", ParamMutability::HotMutable, "Target belly clearance (m) the learned stance height holds. Live-tunable from picrawler-dash (7.28).", ParamValue{0.065}, std::nullopt, std::nullopt},
        {"tuck_learn_min", ParamMutability::HotMutable, "Lower bound of the learned hip2 rest (u; + = femur down) (7.28).", ParamValue{-0.1}, std::nullopt, std::nullopt},
        {"tuck_learn_max", ParamMutability::HotMutable, "Upper bound of the learned hip2 rest (u) (7.28).", ParamValue{0.5}, std::nullopt, std::nullopt},
        {"tuck_learn_upright", ParamMutability::HotMutable, "Learn only while upright (basis y.y, needs upright_topic) exceeds this; on a slope, wedged or inverted the belly reading is not stance height (7.28).", ParamValue{0.95}, std::nullopt, std::nullopt},
        {"tuck_learn_planted", ParamMutability::HotMutable, "Learn only with at least this many feet touching (7.28).", ParamValue{3.0}, std::nullopt, std::nullopt},
        {"track_topic", ParamMutability::ConstructionOnly, "Publishes [ratio] each tick: how far the joints (the servo model's position) trail the previous command, over the command's stroke, mean over legs and joints, smoothed. The adaptive period (LoadPhaseGait period_adapt_*) reads it. Empty = off (7.30).", ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"swing_learn_rate", ParamMutability::HotMutable, "LEARNED SWING LIFT (per leg): while a leg is mid-swing (sin phi > swing_learn_phase) and its foot has touched for swing_learn_debounce ticks, its swing-lift multiplier rises by this per tick; the foot touching in swing is the error the lift exists to remove. 0 = off, byte-identical (7.29).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"swing_learn_leak", ParamMutability::HotMutable, "Per-tick pull of each leg's swing-lift multiplier back toward 1 (the configured lift) (7.29).", ParamValue{0.001}, std::nullopt, std::nullopt},
        {"swing_learn_max", ParamMutability::HotMutable, "Upper bound of the per-leg swing-lift multiplier (7.29).", ParamValue{2.0}, std::nullopt, std::nullopt},
        {"swing_learn_min", ParamMutability::HotMutable, "Lower bound of the per-leg swing-lift multiplier (7.29).", ParamValue{1.0}, std::nullopt, std::nullopt},
        {"swing_learn_phase", ParamMutability::HotMutable, "sin phi above which a leg counts as mid-swing for the swing-lift learner (avoids liftoff and touchdown) (7.29).", ParamValue{0.3}, std::nullopt, std::nullopt},
        {"swing_learn_rising", ParamMutability::HotMutable, "1 = the swing-lift learner counts contacts only while the lift is still rising (first half of swing, cos phi > 0): a foot that never leaves the floor, not a toe that lands early (sim 2026-10-24: its mid-swing contacts are early landings; the robot drags from liftoff). 0 = the whole window (7.29).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"swing_learn_debounce", ParamMutability::HotMutable, "Consecutive touching ticks before a mid-swing contact counts (filters sensor flicker) (7.29).", ParamValue{3.0}, std::nullopt, std::nullopt},
        {"press_learn_rate", ParamMutability::HotMutable, "LEARNED STANCE PRESS (per leg, over the gait phase): on a planted leg, P(phi) = a + b cos phi + c sin phi is added to hip2 and (x press_knee) the knee; a, b, c step by rate * deficit * (1, cos phi, sin phi) per tick, where deficit (m) = press_target_m - belly + press_lever_m * (front*pitch + left*roll) is this corner's height shortfall. It learns the overshoot a sagging servo needs without its position. Needs belly_topic and upright_topic. 0 = off, byte-identical (7.31).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"press_learn_leak", ParamMutability::HotMutable, "Per-tick leak of the press coefficients toward 0 (7.31).", ParamValue{0.0005}, std::nullopt, std::nullopt},
        {"press_learn_max", ParamMutability::HotMutable, "Bound on |a|, |b|, |c| of the learned press (command units) (7.31).", ParamValue{0.3}, std::nullopt, std::nullopt},
        {"press_target_m", ParamMutability::HotMutable, "Belly clearance (m) the learned press holds. Live-tunable (7.31).", ParamValue{0.065}, std::nullopt, std::nullopt},
        {"press_lever_m", ParamMutability::HotMutable, "Lever arm (m) turning the corner's attitude error (sin) into height (7.31).", ParamValue{0.08}, std::nullopt, std::nullopt},
        {"press_phase", ParamMutability::HotMutable, "1 = the learned press varies over the gait phase (a + b cos phi + c sin phi); 0 = one constant per leg (a only). Two diagonal feet are a hinge their own press cannot stiffen, so the phase terms cannot stop the diagonal tip (2026-10-24 A/B) (7.31).", ParamValue{1.0}, std::nullopt, std::nullopt},
        {"jac_topic", ParamMutability::ConstructionOnly,
         "Per-leg lift gains from the host, [d depth/d hip2, d depth/d knee] x 4 (m of foot depth below the body per rad, "
         "from the commanded angles and the body's kinematics; reality.proprio.feet_jac).  Empty = no subscription.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"press_kin", ParamMutability::HotMutable,
         "KINEMATICS-AWARE PRESS (operator 2026-10-26): 1 = the learned press is applied along the (hip2, knee) direction "
         "that deepens the planted foot fastest (needs jac_topic), and a leg with no lift left may not grow its press; "
         "0 = the fixed split (press_knee), byte-identical.", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"press_kin_min", ParamMutability::HotMutable,
         "Lift gain (m of foot depth per unit u) below which a leg is out of lift: its press may only relax.",
         ParamValue{0.015}, std::nullopt, std::nullopt},
        {"press_hip2_range", ParamMutability::HotMutable, "rad of hip2 per unit u (the body's HIP_TARGET_RANGE).", ParamValue{1.40}, std::nullopt, std::nullopt},
        {"press_knee_fold", ParamMutability::HotMutable, "rad of knee per unit u when u >= 0 (KNEE_RANGE_FOLD).", ParamValue{3.20}, std::nullopt, std::nullopt},
        {"press_knee_hyperext", ParamMutability::HotMutable, "rad of knee per unit u when u < 0 (KNEE_RANGE_HYPEREXT).", ParamValue{0.85}, std::nullopt, std::nullopt},
        {"press_knee", ParamMutability::HotMutable, "Knee share of the learned press (1 = equal to hip2, the corner integrator's split) (7.31).", ParamValue{1.0}, std::nullopt, std::nullopt},
        {"tuck_learn_leak", ParamMutability::HotMutable, "Per-tick leak of the learned hip2 rest back toward hip2_tuck_target, so an error the femur angle cannot correct settles at rate*err/leak from it instead of winding into a bound. 0 = off (7.28b).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"tuck_learn_tau", ParamMutability::HotMutable, "EMA (readings) on the belly clearance the learner compares with its target (7.28).", ParamValue{25.0}, std::nullopt, std::nullopt},
        {"panic_push_orient", ParamMutability::HotMutable, "Reference the panic push to gravity: its hip2/knee drive is multiplied by (1 - k) + k * upright (basis y.y, needs upright_topic), so inverted it reaches hip2-up / knee-extend toward the ground instead of pressing the feet at the sky; 0 = off, the body-frame push (7.26).", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"selfcol_knee_max", ParamMutability::HotMutable, "SELF-COLLISION KEEP-OUT: the largest knee FOLD command (u) whose lower leg clears the chassis, at hip2 commands evenly spaced over -1..+1 (linear between); the knee command is capped against the commanded hip2. Measured with OGMA_PICRAWLER_SELFCOL_MAP=1 on the body's own FK. Empty = off (7.25).", std::nullopt, std::nullopt, std::nullopt},
        {"reach_load_topic", ParamMutability::ConstructionOnly,
         "STANCE REACH input: per-foot load (reality.proprio.foot_load). Empty = off (no subscription).", ParamValue{std::string("")}},
        {"reach_rate", ParamMutability::HotMutable,
         "STANCE REACH (Tegotae plan 7.15): while a leg's phase says stance and its foot's normalised load n = load / own "
         "stance reference is below reach_target, its extension e += rate * (-sin phi) * (target - n); it leaks back at "
         "reach_leak * min(1, n) * e. Applied in stance: knee += e, hip2 += e * reach_hip2 (the stance press's sign). 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"reach_target", ParamMutability::HotMutable, "Normalised stance load below which the leg reaches (1 = its usual stance load).", ParamValue{0.5}, std::nullopt, std::nullopt},
        {"reach_leak", ParamMutability::HotMutable, "Per standing tick leak of e, scaled by the load felt.", ParamValue{0.01}, std::nullopt, std::nullopt},
        {"reach_max", ParamMutability::HotMutable, "Upper bound on e (command units).", ParamValue{0.6}, std::nullopt, std::nullopt},
        {"reach_leak_min", ParamMutability::HotMutable, "Floor on the load factor of the leak, so a body whose feet stay unloaded still unwinds (wind-up fix 2026-10-20).", ParamValue{0.25}, std::nullopt, std::nullopt},
        {"reach_hip2", ParamMutability::HotMutable, "hip2 share of the reach (knee gets 1).", ParamValue{0.5}, std::nullopt, std::nullopt},
        {"reach_ref_tau", ParamMutability::HotMutable, "Ticks of the per-foot stance-load reference EMA.", ParamValue{500.0}, std::nullopt, std::nullopt},
        {"wshift_rate", ParamMutability::HotMutable,
         "LEARNED WEIGHT-SHIFT PRESS (Tegotae plan 7.12). Per standing tick each leg's press amplitude a_i += rate * u - leak * a_i, "
         "u = sum over the OTHER legs of max(0, sin phi_j) * N_j (load still on feet whose phase says swing; values[3] of the "
         "rhythm.leg tokens). Applied while the leg stands: knee += a_i, hip2 += a_i * wshift_hip2. 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"wshift_leak", ParamMutability::HotMutable, "Per standing tick decay of a_i toward 0.", ParamValue{0.002}, std::nullopt, std::nullopt},
        {"wshift_max", ParamMutability::HotMutable, "Upper bound on a_i (command units; the fixed stance press is 0.5).", ParamValue{1.0}, std::nullopt, std::nullopt},
        {"wshift_hip2", ParamMutability::HotMutable, "hip2 share of the learned press (the stance press uses 0.25).", ParamValue{0.25}, std::nullopt, std::nullopt},
        {"leg_phase_late_press", ParamMutability::HotMutable,
         "PROBE: a fixed press over the second half of stance, y[knee] += g * w, y[hip2] += g * late_press_hip2 * w, "
         "w = -sin 2phi on (3pi/2, 2pi) (zero at mid-stance and liftoff). + raises the corner (the level reflex's sign). "
         "Asks whether a leg's pre-liftoff press changes its corner's dip in the following swing. 0 = byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"leg_phase_late_press_legs", ParamMutability::ConstructionOnly,
         "PROBE: per-leg multipliers on the late-stance press (n_legs values, may be negative). Empty = 1 for every leg.",
         ParamValue{std::vector<double>{}}},
        {"leg_phase_late_press_hip2", ParamMutability::HotMutable,
         "hip2 share of the late-stance press (knee gets 1).", ParamValue{1.0}, std::nullopt, std::nullopt},
        {"leg_phase_lift_lead", ParamMutability::HotMutable,
         "Phase lead (rad) of the leg-phase lift: lift = max(0, sin(phi + lead)). > 0 starts the lift in late stance, so a leg "
         "held at the Tegotae fixed point (cos phi = omega / (sigma N), late stance) unloads itself and is released, as a "
         "crank-driven foot is. 0 = byte-identical.", ParamValue{0.0}, std::nullopt, std::nullopt},
        {"lift_handle_topic", ParamMutability::ConstructionOnly,
         "G4a (LiftDescent): a ProprioToken [front, rear] of multipliers on the phase-shaped swing lift, legs 0-1 and "
         "2-3.  Feedback (may lag a tick).  Empty = no subscription, byte-identical; until a token arrives the lift is unscaled.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"swing_target_topic", ParamMutability::ConstructionOnly,
         "The careful stepper's socket (2026-11-07): a ProprioToken [lift_mult, reach_m] x 4 (FootholdShaper over "
         "TerrainMemory's foothold prediction).  lift_mult scales this leg's phase-shaped swing lift; reach_m shifts its "
         "hip1 by reach_m x swing_reach_rad_per_m in the stroke's sign, taken up in swing and held through stance.  "
         "Empty = no subscription, byte-identical.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"swing_reach_rad_per_m", ParamMutability::HotMutable,
         "Hip1 radians per metre of requested reach (the toe's lever about hip1 along the body's forward, ~0.2 m x cos 45 deg -> 7).",
         ParamValue{7.0}, std::nullopt, std::nullopt},
        {"pose_topic", ParamMutability::ConstructionOnly,
         "THE POSE SOCKET (2026-11-08): a ProprioToken [engage, u x (n_legs x motor_dim), leg-major]; each leg's command becomes "
         "(1 - engage) x the gait's + engage x u just before it is published (PoseSequencer).  Feedback.  Empty = no subscription, "
         "byte-identical.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"stance_depth_topic", ParamMutability::ConstructionOnly,
         "THE STANCE DEPTH HANDLE (2026-11-08): a ProprioToken [delta_m, weight] x 4 asking each PLANTED leg to stand delta_m "
         "deeper (+ = that corner up) or shallower (-); added to the learned press's deficit for the leg (the learner agrees) and, "
         "x stance_depth_gain, applied along the leg's kinematic lift direction (needs jac_topic).  Feedback.  Empty = no "
         "subscription, byte-identical.",
         ParamValue{std::string("")}, std::nullopt, std::nullopt},
        {"stance_depth_gain", ParamMutability::HotMutable,
         "The direct route's gain: the fraction of the requested depth change commanded through the joints at once (0 = the press "
         "route only; 1 = the whole request, as the Jacobian converts it).",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"stance_depth_max_u", ParamMutability::HotMutable,
         "The direct route's bound in action units per leg.",
         ParamValue{0.3}, std::nullopt, std::nullopt},
        {"leg_phase_lift_rear_mult", ParamMutability::HotMutable,
         "REAR SWING LIFT, as a multiple of the front (operator 2026-10-25: the front legs step over bars, the rear "
         "legs bind; terrain arena, 6 rad/s: swing-phase contact on 25 mm+ edges rear 57 % vs front 31 %).  Scales "
         "the phase-shaped lift on legs 2-3 only, read every tick (a handle for G4's front/rear operating point).  "
         "1 = off, byte-identical.",
         ParamValue{1.0}, std::nullopt, std::nullopt},
        {"leg_phase_lift_knee", ParamMutability::HotMutable,
         "Phase-shaped swing lift, shank half: y[knee] += gain * max(0, sin phi). Positive = fold (the swing_tuck sign). "
         "0 = off, byte-identical.",
         ParamValue{0.0}, std::nullopt, std::nullopt},
        {"feet_topic", ParamMutability::ConstructionOnly,
         "4-D per-leg foot-height ProprioToken topic for Cruse stance/swing detection. The body publishes reality.proprio.feet_y every tick.",
         std::nullopt, std::nullopt, std::nullopt},
        {"stroke_gain", ParamMutability::HotMutable,
         "hip1 (fore-aft) propulsion drive amplitude, phase-locked to each leg's step phase. Aligns the stroke DIRECTION so thrust sums to translation, not the tangential spin HK settles into. 0 = HK-only hip1.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{2.0}},
        {"stroke_phase", ParamMutability::HotMutable,
         "phase offset (rad) between the knee/step phase and the hip1 fore-aft drive — tunes when the leg pushes back relative to when it lifts.",
         ParamValue{0.0}, ParamValue{-3.15}, ParamValue{3.15}},
        {"stroke_phase_src", ParamMutability::HotMutable,
         "STROKE-TO-STEP LOCK. Which phase the power stroke rides. 0 (default) = the legacy per-leg oscillator phase L.phase, derived from phase_joint (the KNEE) -- BYTE-IDENTICAL. 1 = a touchdown-referenced STEP CLOCK from true foot contact: phi = 2pi*(ticks since touchdown)/EMA(inter-touchdown interval), so phi=0 IS touchdown and stroke_phase finally selects where in the STEP the push lands. 2 = the same clock with touchdown detected from hip1 |joint_torque| crossing its own mean (buildable on the real robot via servo current sensing, where a foot switch is not; but measured tq_agree is only 0.540 against a 0.5 chance line, so expect a much noisier clock than source 1). WHY: Phase 0 measured the stroke riding a 22-24 tick knee clock while the leg steps every 26-30, beating at ~2.5 s, with the fraction of STANCE in the stroke's positive half at 0.512 against 0.513 over SWING -- push direction statistically INDEPENDENT of whether the foot is down. This is NOT phase_joint=0 again: that refutation was a self-excited oscillator (the stroke drove the same hip1 an atan2 read its phase from), and its premise measured POSITIVE (step_bal 0.30->0.41-0.58). Here the stroke reaches the reference only through the world. Requires contact_topic (src 1) or torque_topic (src 2); with neither wired the clock never locks and the stroke silently keeps using L.phase. NOTE FOR READING THE RESULT: with phi referenced to touchdown, td_plv -> ~1.0 and pos_stance becomes a deterministic function of stroke_phase and duty -- they become CONSUMER VERIFICATION, not evidence. Judge behaviourally and on mv_stance/mv_swing.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{2.0}},
        {"step_phase_debounce", ParamMutability::HotMutable,
         "Ticks of consistent contact required before a touchdown is accepted by the step clock (stroke_phase_src > 0). Contact is a physics touch flag and flickers on impact; an un-debounced edge would reset the phase twice per step and reintroduce exactly the chatter that makes the incumbent foot-height detector unusable (it fires every 12-15 ticks against a 26-30 tick step).",
         ParamValue{2.0}, ParamValue{1.0}, ParamValue{20.0}},
        {"step_period_alpha", ParamMutability::HotMutable,
         "EMA rate on the measured inter-touchdown interval (the step clock's period estimate). Higher = tracks a changing gait faster, noisier phase.",
         ParamValue{0.2}, ParamValue{0.01}, ParamValue{1.0}},
        {"step_period_min", ParamMutability::HotMutable,
         "Sanity floor (ticks) on an accepted inter-touchdown interval before it enters the period EMA, so one anomalous stride cannot drag the estimate. The measured step is 26-30 ticks.",
         ParamValue{8.0}, ParamValue{2.0}, ParamValue{1000.0}},
        {"step_period_max", ParamMutability::HotMutable,
         "Sanity ceiling (ticks) on an accepted inter-touchdown interval. See step_period_min.",
         ParamValue{200.0}, ParamValue{2.0}, ParamValue{10000.0}},
        {"step_phase_lock", ParamMutability::HotMutable,
         "How hard a touchdown pulls the step clock toward phi=0 (stroke_phase_src > 0). 0.10 (default) = BodyRhythmTracker's proportional phase-lock: phi integrates omega every tick and is SOFTLY pulled at each touchdown, so the driven waveform never jumps. 1.0 = a hard snap to phi=0. THE HARD SNAP WAS MEASURED AND IT COLLAPSES THE GAIT (corridor, n=4: net_z 4.58 -> -0.16, tilt_sd 0.065 -> 0.34, the body inverts repeatedly and convulses in place), for two compounding reasons: (1) the stroke can CAUSE touchdowns, so resetting phase ON touchdown is positive feedback -- a push bounces the foot, the bounce re-triggers the reset, and the period estimate runs to its rail; (2) sin(phi+stroke_phase) is a CONTINUOUS motor command, so snapping phi steps the command every time a foot lands off-schedule, which is precisely what an unlocked gait does. The generalizable rule, and the reason the first build got it wrong: a phase that DRIVES a continuous command needs a soft pull (BodyRhythmTracker), while a phase that is only READ to index a discrete bin can take a reset (SynergyTimer). 1.0 is kept reachable so that refutation stays reproducible.",
         ParamValue{0.10}, ParamValue{0.0}, ParamValue{1.0}},
        {"gait_raster_diag", ParamMutability::HotMutable,
         "DIAGNOSTIC ONLY (>0 = on, 0 = off and the whole block is skipped). Maintains a 512-tick ring of per-leg footfall bits (true contact, the stroke's commanded sign, and the incumbent foot-height detector's swing state) which the live inspector renders as a Hildebrand plot. Makes the stroke-vs-step relation -- the thing that is invisible in aggregate metrics and obvious in a picture -- observable while the robot walks, and shows the incumbent detector's documented ~2x-per-step chatter next to ground truth. Shipped as a ring rather than accumulated by the UI because DiagPublisher throttles each subscription to ~30 Hz against a ~52 tick/s brain, which would alias at exactly the touchdown edges. Feeds no command and draws no randomness.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"steer", ParamMutability::HotMutable,
         "left/right hip1 drive differential — the steering lever. 0 = straight; ± = turn (the clockwise spin is steer-like). Adds side_sign·steer to each leg's stroke.",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"stroke_signs", ParamMutability::HotMutable,
         "per-leg hip1 stroke direction, length n_legs [FL,FR,RL,RR]. Parallel-caudal pattern → forward; all-same → tangential spin. Default [1,-1,1,-1] (forward guess, confirm by eye).",
         std::nullopt, std::nullopt, std::nullopt},
        {"propulsion_balance_gain", ParamMutability::HotMutable,
         "per-leg propulsive-credit homeostat. Each leg's FUNCTIONAL fore-aft contribution (hip1 motion phase-aligned with the power stroke — a 'dragging' planted-but-static leg scores ~0) is tracked; a below-group-mean leg gets a self-limiting boost in its stroke direction so it pulls its weight and L/R propulsion equalizes (straighter). Functional (phase-aligned), NOT amplitude/RMS — distinct from the refuted symmetry levers. 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{2.0}},
        {"balance_gain", ParamMutability::HotMutable,
         "active-balance (vestibular) reflex strength. Pushes low-side legs' hip2 to level the body from the chassis tilt direction — equalizes leg load → equal basin depth → straighter walk + fewer stalls. 0 = off; sign tunable (flip if it destabilizes).",
         ParamValue{0.0}, ParamValue{-3.0}, ParamValue{3.0}},
        {"tilt_topic", ParamMutability::ConstructionOnly,
         "4-D tilt ProprioToken topic [sin(pitch),cos(pitch),sin(roll),cos(roll)] for active balance. Requires the body's publish_tilt enabled.",
         std::nullopt, std::nullopt, std::nullopt},
        {"amp_homeo_gain", ParamMutability::HotMutable,
         "per-leg amplitude-homeostat integral rate. Drives every leg's oscillation amplitude toward amp_target — kills the basin asymmetry (the wander) AND the path-dependence (converges regardless of starting basin / slider history). 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.05}},
        {"amp_target", ParamMutability::HotMutable,
         "target per-leg oscillation amplitude (phase-vector magnitude) the homeostat regulates toward. ~0.4 ≈ the deep-basin amplitude.",
         ParamValue{0.4}, ParamValue{0.0}, ParamValue{2.0}},
        {"amp_seek_rate", ParamMutability::HotMutable,
         "CoT-SEEKING amplitude search: (1+1) hill-climb probe scale on amp_target, KEEPING probes that raise fwd_v / oscillation-amplitude (speed per effort = inverse cost of transport). Lowers gait amplitude until forward thrust starts to fall → the efficient amplitude. Attacks the dominant motor-effort term the phase search can't. Needs amp_homeo on. 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.2}},
        {"amp_seek_ticks", ParamMutability::HotMutable,
         "window (ticks) per CoT amplitude probe; fitness measured over its back half (after the homeostat settles to the new amp_target). ~900 = 15 s.",
         ParamValue{900}, ParamValue{120}, ParamValue{3600}},
        {"heading_gain", ParamMutability::HotMutable,
         "heading-rate regulator (go-straight reflex). Feeds the body's signed yaw rate into steer to counter unwanted turning — kills the residual wander after amplitudes are equalized. steer becomes a turn-rate command (0 = hold straight). 0 = off; sign tunable.",
         ParamValue{0.0}, ParamValue{-3.0}, ParamValue{3.0}},
        {"heading_hold_gain", ParamMutability::HotMutable,
         "HEADING-HOLD desire (robust go-straight): damps the smoothed body yaw rate with a per-side hip1 differential IN-PHASE with the fore-aft power stroke, so it composes with propulsion-balance / the emergent gait instead of fighting it (unlike heading_gain, which modulated steer magnitude and circled embed). A 'hold the bearing' prior. 0 = off; sign tunable.",
         ParamValue{0.0}, ParamValue{-3.0}, ParamValue{3.0}},
        {"heading_bearing_hold_gain", ParamMutability::HotMutable,
         "HEADING-HOLD-TO-SPAWN (P term): steers to drive the dead-reckoned bearing error (heading_bearing_ = integrated yaw rel. to spawn, Markov-compliant, reset on respawn) back to 0, ROUTED THROUGH the authoritative skid-steer channel (folds into stroke magnitude → real L/R thrust differential that turns the body), not the weak additive nudge it was before. Pairs with heading_hold_gain (D = yaw-rate damping ~0.3) for a clean non-oscillating hold. Gated off during nav. POSITIVE = go-straight (straightness climbs with P through ~5+); NEGATIVE = catastrophic positive-feedback spin. 0 = off.",
         ParamValue{0.0}, ParamValue{-12.0}, ParamValue{12.0}},
        {"imu_topic", ParamMutability::ConstructionOnly,
         "4-D IMU ProprioToken topic [sin yaw, cos yaw, fwd_v, ang_v]; index 3 = signed yaw rate for the heading regulator.",
         std::nullopt, std::nullopt, std::nullopt},
        {"nav_gain", ParamMutability::HotMutable,
         "PERCEPTION→STEERING: steer-toward-target strength. Reads the egocentric target bearing (target_compass) and steers to drive its lateral component to zero (target dead-ahead) — the active-inference closure. 0 = off; sign tunable.",
         ParamValue{0.0}, ParamValue{-4.0}, ParamValue{4.0}},
        {"nav_topic", ParamMutability::ConstructionOnly,
         "2-D egocentric target-bearing ProprioToken (target_compass: body-frame unit vector to the active target).",
         std::nullopt, std::nullopt, std::nullopt},
        {"cog_steer_gain", ParamMutability::HotMutable,
         "COGNITIVE→STEERING (cell, n_legs=1/motor_dim=2): strength of a scalar steer (e.g. ActionDecoder's learned left/straight/right) biasing the two-flagella differential. The slow cognitive critic directs the alive swimmer. 0 = off; sign tunable.",
         ParamValue{0.0}, ParamValue{-4.0}, ParamValue{4.0}},
        {"cog_steer_topic", ParamMutability::ConstructionOnly,
         "Scalar ActionOut topic for the cognitive steer (its accel, normalized by /4, biases the flagella differential). Empty = off.",
         std::nullopt, std::nullopt, std::nullopt},
        {"cog_thrust_gain", ParamMutability::HotMutable,
         "COGNITIVE→THRUST (cell, n_legs=1/motor_dim=2): strength of a learned scalar driving COMMON-mode (forward/reverse/pause) on the two flagella, so the cognitive actor can move toward higher scent (the action that changes proximity). Mirrors cog_steer (differential). 0 = off; sign tunable.",
         ParamValue{0.0}, ParamValue{-4.0}, ParamValue{4.0}},
        {"cog_thrust_topic", ParamMutability::ConstructionOnly,
         "Scalar ActionOut topic for the cognitive thrust (its accel, normalized by /4, biases the flagella common-mode). Empty = off.",
         std::nullopt, std::nullopt, std::nullopt},
        {"boredom_noise_gain", ParamMutability::HotMutable,
         "BOREDOM ESCAPE (cell, n_legs=1/motor_dim=2): σ of undirected DIFFERENTIAL (heading) noise injected ∝ boredom (DistressDrive's cognition.boredom). A frozen sensorimotor loop (pinned at a wall) is BORING → sample new headings until something changes; cog steer also fades by (1-boredom). Self-terminating. 0 = off (picrawler/Stage-1 untouched). NOT a turn-away reflex.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{4.0}},
        {"boredom_topic", ParamMutability::ConstructionOnly,
         "ReflexGate topic carrying the 0..1 boredom signal (DistressDrive). Empty = off.",
         std::nullopt, std::nullopt, std::nullopt},
        {"interest_topic", ParamMutability::ConstructionOnly,
         "ReflexGate topic carrying the 0..1 curiosity interest (DistressDrive). Steers the boredom escape: RUN forward when interest high (open/scent-rich ahead), TUMBLE (turn) when low. Empty = pure undirected tumble.",
         std::nullopt, std::nullopt, std::nullopt},
        {"hunger_topic", ParamMutability::ConstructionOnly,
         "ProprioToken topic (reality.proprio.hunger = 1-energy).  When set, the food-ward nav steer is SCALED by hunger (FORAGE when hungry, ignore food when sated) and hunger compounds the boredom escape into desperation.  Empty = nav not hunger-gated.",
         std::nullopt, std::nullopt, std::nullopt},
        {"boredom_escalation_rate", ParamMutability::HotMutable,
         "Escape amplitude growth per tick of sustained boredom (do-more-until-bifurcation): amplitude *= (1 + rate*streak), capped.  Resets when boredom drops (escaped / getting warmer).  0 = no escalation (level-only).",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"height_homeo_gain", ParamMutability::HotMutable,
         "chassis-height homeostat (stand-higher reflex) integral rate. The G6DOF springs let the body SAG; the postural reflex defends a joint-angle pose, not a height. This drives a tuck-deepening knee bias toward a SELF-DISCOVERED setpoint (height_k × tallest height reached) so the body stands as tall as it can. 0 = off.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{0.1}},
        {"support_select_gain", ParamMutability::HotMutable,
         "HOMEOKINETIC SUPPORT SELECTOR.  Modulates EXPLORATION by how responsive the body's current support state is: value = responsiveness/(motor_tle+eps), where responsiveness is the egocentric |dx|/|du| (sensor change per unit commanded change) accumulated per COUNT OF PLANTED FEET.  Below-average value (four feet down, unresponsive, going nowhere) raises exploration; above-average commits.  MEASURED: responsiveness 0.470 at 2 planted vs 0.367 at 4 (+28%) with |du| flat, so this prefers 2-leg support WITHOUT being told forward progress is good -- the distinction between homeokinesis and reward shaping on progress (§5.1).  The TLE divisor is mandatory: 1-planted is equally responsive but is falling.  Keyed on sum(contact) rather than the support EPM because the integer measurably explains MORE of the responsiveness variance than the 150-node vocabulary does.  Requires contact_topic (with contact_instrument_only=1, so the stance gate is untouched).  Acts only on explore_mult -- no joint commanded, no coordination imposed.  0 = off, byte-identical.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{4.0}},
        {"stance_lift_hip2", ParamMutability::HotMutable,
         "COMPLETE THE STANCE LIFT.  Fraction of `stance_lift_gain` also applied to hip2, SAME sign, on PLANTED legs only.  stance_lift is currently knee-only on the reasoning 'no hip2 -> no foot-lift traction loss' -- but that covers hip2 MINUS (foot up); on a planted foot hip2 PLUS presses the foot down and raises the chassis (Rule 5: '+hip2 = press foot down'), and the panic pathway drives hip2+ and knee+ together for precisely this, recording that opposite signs cancel the lift.  MEASURED 2026-08-07: hip2 and the knee agree on sign only 50.8% of ticks, and `height_lift_knee` -- the same idea on the HEIGHT path -- was NULL because that path is faded to zero while cruising.  This one is stance-gated, so it is live exactly when the body is walking, and it can never hoist a swing leg.  0 = off, byte-identical.",
         ParamValue{0.0}},
        {"height_lift_knee", ParamMutability::HotMutable,
         "COMPLETE THE LIFT.  Fraction of the height homeostat's hip2 lift also applied to the KNEE, same sign.  MEASURED 2026-08-07: hip2 and the knee agree on sign only 50.8% of ticks (chance), and the panic pathway's own comment records that opposite signs mean the knee UN-TUCKS and fights the hip2 lift so the chassis does not rise -- 'same sign = a coherent anti-gravity push'.  Panic already drives both joints for that reason; the height homeostat drives hip2 alone, a one-joint version of a two-joint action.  This completes it.  Not an imposed coordination topology: it adds no new coupling between joints, it extends an existing anti-gravity command to the joint the codebase already measured as necessary.  0 = off, byte-identical.",
         ParamValue{0.0}},
        {"height_windup_guard", ParamMutability::HotMutable,
         "ANTI-WINDUP on the adaptive height setpoint. 0 = off (byte-identical). 1 = only let height_ground_gain RAISE height_k_eff while height_bias is not already positive. The rise/decay asymmetry that height_ground_gain relies on is correct when grounding is intermittent and becomes a one-way ratchet when it is not: a body that settles near the grounded threshold walks its setpoint to kHeightKMax, the target goes unreachable, and the integrator winds. Measured on the measured body: height_k_eff 0.56->0.92 on 3/3 seeds (cad's never leaves 0.300) with chassis peaks 2.2-2.7x the settled height. Grounded while already lifting is evidence the target cannot be REACHED, not that it is too low. A gate, not a magnitude — and 0 is neutral lift, not a fitted threshold.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"height_ground_gain", ParamMutability::HotMutable,
         "BELLY-GROUNDING SETPOINT ADAPTATION.  `height_k` is a hand-set fraction of the discovered max clearance, and measurement shows it sits BELOW where the body actually rides (tgt 0.30 vs chassis_h_ema 0.39-0.44), so the height homeostat integrates NEGATIVE and commands hip2 DOWN while the belly is simultaneously grounding (p1 clearance 4mm; 58-64% of the first 200 ticks under 10mm).  When > 0 the setpoint fraction RISES while the belly is grounded and decays back toward height_k when it is not, so the target is discovered from the body's own contact experience instead of asserted.  Acts mainly at rest and during stand-up, where fwd_progress is low and height_rest_frac ~ 1; the measured incline fade is left untouched.  0 = off, byte-identical.",
         ParamValue{0.0}},
        {"height_k", ParamMutability::HotMutable,
         "fraction of the self-discovered max chassis height the homeostat defends (the body finds its own ceiling; this sets how close to it to hold). ~0.9.",
         ParamValue{0.9}, ParamValue{0.0}, ParamValue{1.0}},
        {"height_topic", ParamMutability::ConstructionOnly,
         "1-D chassis-height ProprioToken topic (normalised [0,1] = chassis_y/target_height). The body publishes reality.proprio.chassis_y_norm every tick unconditionally.",
         std::nullopt, std::nullopt, std::nullopt},
        {"panic_on", ParamMutability::HotMutable,
         "PANIC pathway: distress level that ENGAGES panic (hysteresis high). Above this the gait is overridden by decoupled flailing to escape a wedge. Reward-free.",
         ParamValue{0.5}, ParamValue{0.0}, ParamValue{1.0}},
        {"panic_off", ParamMutability::HotMutable,
         "distress level that DISENGAGES panic (hysteresis low). Below this the gait resumes. Keep < panic_on to avoid chatter.",
         ParamValue{0.25}, ParamValue{0.0}, ParamValue{1.0}},
        {"panic_strength", ParamMutability::HotMutable,
         "overall panic effect scale (0 = panic disabled; 1 = full). Scales the decouple + noise + motor-boost together.",
         ParamValue{1.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"panic_noise", ParamMutability::HotMutable,
         "explore_noise ADDED at full panic (high-amplitude flailing to dislodge).",
         ParamValue{0.4}, ParamValue{0.0}, ParamValue{1.0}},
        {"panic_motor_mult", ParamMutability::HotMutable,
         "motor_gain multiplier at full panic (stronger escape thrust).",
         ParamValue{1.8}, ParamValue{1.0}, ParamValue{4.0}},
        {"panic_push_amp", ParamMutability::HotMutable,
         "PUSH REFLEX amplitude: a coherent low-freq pump on hip2+knee that drives the legs through full range to lever off an obstacle (per-tick noise alone is low-passed to jitter). ≥1 saturates the joints. 0 = off.",
         ParamValue{1.2}, ParamValue{0.0}, ParamValue{3.0}},
        {"panic_push_hz", ParamMutability::HotMutable,
         "PUSH REFLEX frequency (Hz). Low (~0.8) so the pump survives the servo/spring low-pass and produces big excursions, not jitter.",
         ParamValue{0.8}, ParamValue{0.1}, ParamValue{3.0}},
        {"distress_topic", ParamMutability::ConstructionOnly,
         "1-D distress (wedge severity [0,1]) ProprioToken topic. The body publishes reality.proprio.distress every tick.",
         std::nullopt, std::nullopt, std::nullopt},
        {"gain_topic", ParamMutability::ConstructionOnly,
         "PART IV GainEvolver socket: a GainVector topic (gain.motor_epm) whose (key,value) pairs are applied through on_param_change at the top of the next tick, read-back verified (gains_applied/gains_rejected counters). '' = off = byte-identical. Setup THROWS if amp_seek_rate>0 while this is set — both would mutate amp_target, one owner only.",
         std::nullopt, std::nullopt, std::nullopt},
        {"lateral_topic", ParamMutability::ConstructionOnly,
         "1-D signed lateral (sideways-slip) velocity ProprioToken topic, fed to the anti-crab coord_lat_penalty. The body publishes reality.proprio.lateral_v every tick.",
         std::nullopt, std::nullopt, std::nullopt},
        {"torque_topic", ParamMutability::ConstructionOnly,
         "Per-servo LOAD ProprioToken topic (reality.proprio.joint_torque): 12 floats, layout hip1[0..3], hip2[0..3], knee[0..3] — joint-major, leg order FL,FR,RL,RR, normalized to MAX_SERVO_TORQUE and one tick delayed. On hardware this is servo current sensing, so it is a legal egocentric observation. Published by the body every tick since 2026-06-01 and, until now, consumed by nothing. Empty = off (byte-identical).",
         std::nullopt, std::nullopt, std::nullopt},
        {"contact_instrument_only", ParamMutability::HotMutable,
         "When >0, a subscribed contact_topic is read as an INSTRUMENT only and does NOT drive the stance/swing gate — the incumbent foot-height detector keeps the control path. Needed because wiring true contact as the swing gate is separately REFUTED (net_z 3.76 -> 2.37: that consumer wanted gait PHASE, not contact), yet the alignment diagnostic needs ground truth. 0 = legacy behaviour.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
        {"stroke_load_gain", ParamMutability::HotMutable,
         "PURCHASE GATE on the power stroke: scale each leg's propulsion by its share of measured hip1 load, so a leg pushes in proportion to the ground it actually has. Requires torque_topic. 0 = off (gate identically 1, byte-identical). The stroke is the one major bias in this stack that is ungated, and Phase 0 measured the cost: the fraction of STANCE spent in the stroke's positive half is 0.512 and over SWING 0.513, i.e. push direction is statistically INDEPENDENT of ground contact and half the power stroke is spent in the air. hip1 is the load signal because Phase 0 measured it to be (stance/swing torque ratio 1.368 hip1, 1.124 hip2, 1.011 knee): hip2 and the knee hold a near-static posture in both phases, while hip1's torque IS the ground reaction to the sweep. The gate is normalized to a mean of 1 across legs, so it REDISTRIBUTES thrust toward the legs with purchase instead of merely attenuating it. It is applied to the propulsion term only, never to the steering term (heading_bearing_hold rides the same channel). Values are an AMPLIFICATION of the ~15% raw load contrast, so useful settings are >1.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{8.0}},
        {"tibia_plumb_gain", ParamMutability::HotMutable,
         "TIBIA-PLUMB REFLEX: hip2 rotates to null the shank's deviation from VERTICAL, so the knee's gait drive TRANSLATES the foot instead of arcing it about the knee axis. 0 = off (byte-identical). hip2 and the knee are a planar 2-link arm; with hip2 pinned at its horizontal rest the knee alone must set both the foot's height AND its fore-aft position, which forces a circular foot path and a large shank sweep. MEASURED (arena, n=3, 1032 leg-frames): hip2 sits at -3.6 +/- 4.4 deg and never leaves neutral, the tibia swings to 37.5 +/- 15.3 deg off vertical (design rest 10, extremes 101), and the feet plant at a 170 mm radius against a 166 mm total leg reach -- straight-legged, maximum moment arm, and scrub 0.100 vs fwd_v 0.050 (sliding sideways twice as fast as it advances). This is the rewrite rule applied to that: implement the ERROR (shank off plumb), not a hip2 trajectory. Distinct from the refuted 'learned hip2', which merely LOOSENED hip2's spring and hoped the HK controller would discover the coordination -- an unconstrained joint is a wobble dimension, not an IK solver; this gives hip2 an objective. Specifies nothing about timing, so the rhythm stays emergent.",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"tibia_plumb_scale", ParamMutability::HotMutable,
         "Kinematic constant, NOT a tuned gain: converts hip2's proprio units to radians. = HIP2_LIMIT = 1.40 for the picrawler (hip2 proprio is published as angle / HIP2_LIMIT).",
         ParamValue{1.40}, ParamValue{0.0}, ParamValue{10.0}},
        {"tibia_plumb_offset", ParamMutability::HotMutable,
         "Kinematic constant, NOT a tuned gain: where 'plumb' sits in the joint encoding. = KNEE_REST + pi/2 = -1.6 + 1.5708 = -0.0292 rad for the picrawler (knee proprio is published as angle - KNEE_REST). Validated against the CAD rest pose, which reads 10 deg off vertical.",
         ParamValue{-0.0292}, ParamValue{-3.2}, ParamValue{3.2}},
        {"swing_tuck_hip2", ParamMutability::HotMutable,
         "SWING TUCK (hip2 half): bias on the femur of legs that are OFF THE GROUND, folding the limb inboard so sweeping it forward stops dumping yaw into the chassis. The MIRROR of stance_lift (which biases the knee of PLANTED legs). Requires contact_topic; 0 = off (byte-identical). This is `hip2_tuck_target` with the gate it was missing: that parameter is an UNGATED postural rest-override applied to every leg all the time and is refuted (\"didn't crouch + destabilized\"), and doctrine §5 says to ask what state should have gated a failed bias before calling the idea dead. hip2's known liability is that it rotates feet OFF THE GROUND and loses traction -- during swing the foot is already off the ground, so the state gate turns that failure mode into the mechanism. Sign is left to the sweep, as stance_lift's was.",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"swing_tuck_knee", ParamMutability::HotMutable,
         "SWING TUCK (knee half): bias on the shank of legs that are OFF THE GROUND, folding it under so the foot rides closer to the body through the swing. Pairs with swing_tuck_hip2. Requires contact_topic; 0 = off (byte-identical). Deliberately gated on TRUE contact rather than the foot-height detector stance_lift uses -- that detector was measured firing ~2x per real step, and a tuck on a chattering gate would retract the limb MID-STANCE, i.e. lift a loaded foot, which is the traction-loss failure that made the height homeostat wreck climbing.",
         ParamValue{0.0}, ParamValue{-2.0}, ParamValue{2.0}},
        {"gait_align_diag", ParamMutability::HotMutable,
         "DIAGNOSTIC ONLY (>0 = on, 0 = off and the whole block is skipped, so the build stays byte-identical). Measures whether the propulsive stroke is phase-locked to ground contact at all. The stroke rides L.phase (derived from the KNEE by default) while the stance gate rides the FOOT-HEIGHT cycle; legphase_agree already reads ~0.5 between them. Publishes a phase-locking value accumulated at each touchdown (stroke_td_plv: ~0 = touchdown lands at a uniformly random stroke phase, i.e. the two clocks are unlocked and half the power stroke is spent in the air), the signed continuous alignment, the stance/swing split of the stroke waveform, cycle periods for hip1/knee/foot, and whether joint_torque separates stance from swing. Feeds no command.",
         ParamValue{0.0}, ParamValue{0.0}, ParamValue{1.0}},
    };
}

ParamMap MotorEPMv2::current_params() const {
    ParamMap m;
    std::vector<std::string> pt(proprio_topics_), at(action_topics_);
    m["proprio_topics"] = pt;
    m["action_topics"]  = at;
    m["objective_topics"] = std::vector<std::string>(objective_topics_);
    m["plan_topics"] = std::vector<std::string>(plan_topics_);
    m["plan_gain"] = plan_gain_;
    m["plan_fade"] = plan_fade_;
    m["plan_puppet_gain"] = plan_puppet_gain_;
    m["velocity_objective_topics"] = std::vector<std::string>(velocity_objective_topics_);
    m["n_legs"]     = int64_t(n_legs_);
    m["motor_dim"]  = int64_t(motor_dim_);
    m["model_lr"]   = model_lr_;
    m["ctrl_lr"]    = ctrl_lr_;
    m["bias_lr"]    = bias_lr_;
    m["reg_eps"]    = reg_eps_;
    m["max_dctrl"]  = max_dctrl_;
    m["init_scale"]   = init_scale_;
    m["c_init"]       = c_init_;
    m["whole_body_c"] = whole_body_c_;
    m["sense"]        = sense_;
    m["dep_gain"]     = dep_gain_;
    m["dep_alpha"]    = dep_alpha_;
    m["ctrl_damping"] = ctrl_damping_;
    m["cmd_squash"]   = cmd_squash_;
    m["seed"]         = base_seed_;
    m["babble_ticks"]  = babble_ticks_;
    m["babble_scale"]  = babble_scale_;
    m["babble_isolate"] = babble_isolate_;
    m["babble_hold"]    = int64_t(babble_hold_);
    m["sat_lr"]        = sat_lr_;
    m["postural_gain"]    = postural_gain_;
    m["postural_gain_joints"] = postural_gain_joints_;
    m["explore_noise"]    = explore_noise_;
    m["explore_noise_tau"] = explore_noise_tau_;
    m["knee_tuck_target"] = knee_tuck_target_;
    m["hip2_tuck_target"] = hip2_tuck_target_;
    m["motor_gain"]       = motor_gain_;
    m["coupling_gain"]    = coupling_gain_;
    m["intent_topic"] = ParamValue{intent_topic_};
    m["explore_floor"] = explore_floor_;
    m["commit_prec_gain"] = commit_prec_gain_;
    m["intent_yaw_gain"] = intent_yaw_gain_;
    m["lookahead_gain"] = lookahead_gain_;
    m["lookahead_mode"] = lookahead_mode_;
    m["state_prior_indices"] = state_prior_indices_; m["state_prior_motors"] = state_prior_motors_;
    m["state_prior_weights"] = state_prior_weights_; m["state_grow_at"] = int64_t(state_grow_at_);
    m["state_prior_gated_by"] = state_prior_gated_by_; m["state_prior_c_weights"] = state_prior_c_weights_;
    m["state_prior_target_gated_by"] = state_prior_target_gated_by_;
    m["state_prior_target_gate_cos"] = state_prior_target_gate_cos_; m["state_prior_target_gate_pow"] = state_prior_target_gate_pow_;
    m["state_prior_target_gate_reach"] = state_prior_target_gate_reach_; m["state_prior_target_gate_reach_k"] = state_prior_target_gate_reach_k_;
    m["state_prior_targets"] = state_prior_targets_;
    m["state_prior_gain"]    = state_prior_gain_;
    m["state_prior_lr"]      = state_prior_lr_;
    m["state_prior_h_lr"]    = state_prior_h_lr_;
    m["state_prior_calm"]    = state_prior_calm_;
    m["state_prior_calm_fixed"] = state_prior_calm_fixed_;
    m["state_prior_split"]   = state_prior_split_;
    m["state_prior_isolate"] = state_prior_isolate_;
    m["state_prior_step_gain"] = state_prior_step_gain_;
    m["state_prior_damping"] = state_prior_damping_;
    m["regime_topic"] = regime_topic_;
    m["babble_owns_a"] = babble_owns_a_;
    m["state_prior_calm_mode"] = state_prior_calm_mode_;
    m["consolidate_gain"] = consolidate_gain_;
    m["consolidate_n"] = consolidate_n_;
    m["consolidate_spares_prior"] = consolidate_spares_prior_;
    m["consolidate_reach"] = consolidate_reach_;
    m["consolidate_reach_lr"] = consolidate_reach_lr_;
    m["regime_c_banks"] = regime_c_banks_;
    m["regime_dwell"] = regime_dwell_;
    m["consolidate_calm_ticks"] = consolidate_calm_ticks_;
    m["consolidate_down_rate"] = consolidate_down_rate_;
    m["consolidate_hold"] = consolidate_hold_;
    m["state_prior_gate_weight"] = state_prior_gate_weight_;
    m["calm_exempt_n"] = calm_exempt_n_;
    m["ctrl_damping_lr_scaled"] = ctrl_damping_lr_scaled_;
    m["consolidate_rests_act"] = consolidate_rests_act_;
    m["regime_banks"] = int64_t(regime_banks_);
    m["state_prior_calm_indices"] = state_prior_calm_indices_;
    m["state_model_lr"]      = state_model_lr_;
    m["model_trace"]         = model_trace_;
    m["reset_breaks_model_pairing"] = reset_breaks_pairing_;
    m["lookahead_null"] = lookahead_null_;
    m["intent_rhythm_gain"] = intent_rhythm_gain_;
    m["fwd_resonance_gain"] = fwd_resonance_gain_;
    m["phase_vel_smooth"] = phase_vel_smooth_;
    m["phase_sym_smooth"] = phase_sym_smooth_;
    m["commit_window_ticks"] = commit_window_ticks_;
    m["commit_rise_ticks"] = commit_rise_ticks_;
    m["commit_decay_ticks"] = commit_decay_ticks_;
    m["heading_trim_rate"] = heading_trim_rate_;
    m["heading_trim_leak"] = heading_trim_leak_;
    m["c_pair_init"] = c_pair_init_;
    m["goal_bearing_topic"] = ParamValue{goal_bearing_topic_};
    m["speed_topic"] = ParamValue{speed_topic_};
    m["goal_bearing_rezero_hold"] = goal_bearing_rezero_hold_;
    m["couple_prec_gain"] = couple_prec_gain_;
    m["phase_joint"]      = int64_t(phase_joint_);
    m["rhythm_gains"]     = rhythm_gains_;
    m["rhythm_offsets"]   = rhythm_offsets_;
    m["cpg_phase_topic"]  = cpg_phase_topic_;
    m["cpg_embed"]        = cpg_embed_;
    m["embed_lr"]         = embed_lr_;
    m["embed_decay"]      = embed_decay_;
    m["ctrl_symmetry_gain"] = ctrl_symmetry_gain_;
    { std::vector<double> sg(symmetry_group_of_.begin(), symmetry_group_of_.end()); m["symmetry_group_of"] = sg; }
    m["rhythm_fade_start"]= rhythm_fade_start_;
    m["rhythm_fade_end"]  = rhythm_fade_end_;
    m["coupling_fade_start"] = coupling_fade_start_;
    m["coupling_fade_end"]   = coupling_fade_end_;
    m["gait_phase"]       = gait_phase_;
    m["coord_adapt_rate"] = coord_adapt_rate_;
    m["coord_explore"]    = coord_explore_;
    m["coord_reward_drive"] = coord_reward_drive_;
    m["stuck_explore_gain"] = stuck_explore_gain_;
    m["progress_commit_gain"] = progress_commit_gain_;
    m["forward_flow_gain"]  = forward_flow_gain_;
    m["stance_lift_gain"]   = stance_lift_gain_;
    m["stance_release_frac"] = stance_release_frac_;
    m["swing_hyst_frac"]    = swing_hyst_frac_;
    m["coord_fitness_mode"] = int64_t(coord_fitness_mode_);
    m["homeo_upright_gate"] = homeo_upright_gate_;
    m["homeo_pose_hold"] = homeo_pose_hold_;
    m["homeo_leak_cycles"] = homeo_leak_cycles_;
    m["homeo_leak_progress_gate"] = homeo_leak_progress_gate_;
    m["homeo_leak_upright_only"]  = homeo_leak_upright_only_;
    m["rhythm_topic"]      = rhythm_topic_;
    m["height_unwind_free"] = height_unwind_free_;
    m["coord_probe_ticks"]  = coord_probe_ticks_;
    m["coord_stab_penalty"] = coord_stab_penalty_;
    m["coord_lat_penalty"]  = coord_lat_penalty_;
    m["coord_intent_nav"]   = coord_intent_nav_;
    m["cruse_gain"]         = cruse_gain_;
    m["cruse_rule3_weight"] = cruse_rule3_weight_;
    m["cruse_rule2_window"] = cruse_rule2_window_;
    m["cruse_rule5_gain"]   = cruse_rule5_gain_;
    m["feet_topic"]         = feet_topic_;
    m["contact_topic"]      = contact_topic_;
    m["leg_phase_topics"]   = leg_phase_topics_;
    m["leg_phase_stroke"]   = leg_phase_stroke_;
    m["leg_phase_offset"]   = leg_phase_offset_;
    m["leg_phase_swing"]    = leg_phase_swing_;
    m["leg_phase_lift_hip2"] = leg_phase_lift_hip2_;
    m["leg_phase_lift_knee"] = leg_phase_lift_knee_;
    m["leg_phase_lift_rear_mult"] = leg_phase_lift_rear_mult_;
    m["lift_handle_topic"] = lift_handle_topic_;
    m["swing_target_topic"] = swing_target_topic_; m["swing_reach_rad_per_m"] = swing_reach_rad_per_m_;
    m["pose_topic"] = pose_topic_; m["stance_depth_topic"] = stance_depth_topic_; m["stance_depth_gain"] = stance_depth_gain_; m["stance_depth_max_u"] = stance_depth_max_u_;
    m["jac_topic"] = jac_topic_; m["press_kin"] = press_kin_; m["press_kin_min"] = press_kin_min_;
    m["press_hip2_range"] = press_hip2_range_; m["press_knee_fold"] = press_knee_fold_; m["press_knee_hyperext"] = press_knee_hyperext_;
    m["leg_phase_lift_lead"] = leg_phase_lift_lead_;
    m["leg_phase_late_press"] = leg_phase_late_press_;
    m["wshift_rate"] = wshift_rate_; m["wshift_leak"] = wshift_leak_; m["wshift_max"] = wshift_max_; m["wshift_hip2"] = wshift_hip2_;
    m["conf_gain"] = conf_gain_; m["conf_tau"] = conf_tau_; m["conf_support_lo"] = conf_support_lo_; m["conf_support_hi"] = conf_support_hi_;
    m["conf_upright_lo"] = conf_upright_lo_; m["conf_upright_hi"] = conf_upright_hi_; m["conf_noise"] = conf_noise_;
    m["conf_noise_shaped"] = conf_noise_shaped_; m["conf_noise_tau"] = conf_noise_tau_; m["conf_noise_knee_fold"] = conf_noise_knee_fold_;
    m["conf_noise_esc_max"] = conf_noise_esc_max_; m["conf_noise_esc_ticks"] = conf_noise_esc_ticks_; m["conf_panic_upright"] = conf_panic_upright_; m["conf_panic_suspend"] = conf_panic_suspend_; m["selfcol_knee_max"] = selfcol_knee_max_; m["panic_push_orient"] = panic_push_orient_; m["belly_topic"] = belly_topic_; m["tuck_learn_rate"] = tuck_learn_rate_; m["tuck_learn_target_m"] = tuck_learn_target_m_;
    m["tuck_learn_min"] = tuck_learn_min_; m["tuck_learn_max"] = tuck_learn_max_; m["tuck_learn_upright"] = tuck_learn_upright_;
    m["tuck_learn_planted"] = tuck_learn_planted_; m["tuck_learn_tau"] = tuck_learn_tau_; m["tuck_learn_leak"] = tuck_learn_leak_; m["press_learn_rate"] = press_learn_rate_; m["press_learn_leak"] = press_learn_leak_; m["press_learn_max"] = press_learn_max_; m["press_target_m"] = press_target_m_; m["press_lever_m"] = press_lever_m_; m["press_knee"] = press_knee_; m["press_phase"] = press_phase_; m["track_topic"] = track_topic_; m["swing_learn_rate"] = swing_learn_rate_; m["swing_learn_leak"] = swing_learn_leak_;
    m["swing_learn_max"] = swing_learn_max_; m["swing_learn_min"] = swing_learn_min_; m["swing_learn_phase"] = swing_learn_phase_;
    m["swing_learn_debounce"] = swing_learn_debounce_; m["swing_learn_rising"] = swing_learn_rising_;
    m["reach_load_topic"] = reach_load_topic_; m["reach_rate"] = reach_rate_; m["reach_target"] = reach_target_;
    m["reach_leak"] = reach_leak_; m["reach_max"] = reach_max_; m["reach_leak_min"] = reach_leak_min_; m["reach_hip2"] = reach_hip2_; m["reach_ref_tau"] = reach_ref_tau_;
    m["leg_phase_late_press_hip2"] = leg_phase_late_press_hip2_;
    m["leg_phase_late_press_legs"] = leg_phase_late_press_legs_;
    m["swing_gate_src"]      = swing_gate_src_;
    m["level_gain"]          = level_gain_;
    m["level_knee_gain"]     = level_knee_gain_;
    m["stroke_level_gain"]   = stroke_level_gain_;
    m["stroke_level_floor"]  = stroke_level_floor_;
    m["stroke_swingload_gain"]  = stroke_swingload_gain_;
    m["stroke_swingload_floor"] = stroke_swingload_floor_;
    m["stroke_level_steer"]  = stroke_level_steer_;
    m["stroke_level_smooth"] = stroke_level_smooth_;
    m["stuck_topic"]         = stuck_topic_;
    m["current_topic"]       = current_topic_;
    m["current_gate_lo"]     = current_gate_lo_;
    m["current_gate_hi"]     = current_gate_hi_;
    m["stuck_gate_gain"]     = stuck_gate_gain_;
    m["stuck_gate_src"]      = stuck_gate_src_;
    m["stuck_gate_tau"]      = stuck_gate_tau_;
    m["stroke_level_ref_tau"] = stroke_level_ref_tau_;
    m["level_int_gain"]      = level_int_gain_;
    m["level_int_max"]       = level_int_max_;
    m["level_int_src"]       = level_int_src_;
    m["swing_clear_m"]       = swing_clear_m_;
    m["swing_clear_gain"]    = swing_clear_gain_;
    m["swing_clear_max"]     = swing_clear_max_;
    m["stride_center_gain"]  = stride_center_gain_;
    m["stride_center_tau"]   = stride_center_tau_;
    m["stride_center_max"]   = stride_center_max_;
    m["lift_relative_gain"]  = lift_relative_gain_;
    m["lift_relative_tau"]   = lift_relative_tau_;
    m["level_int_planted_only"] = level_int_planted_only_;
    m["level_int_zero_mean"] = level_int_zero_mean_;
    m["kin_route"] = kin_route_;
    m["torque_topic"]       = torque_topic_;
    m["contact_instrument_only"] = contact_instrument_only_;
    m["gait_align_diag"]    = gait_align_diag_;
    m["stroke_load_gain"]   = stroke_load_gain_;
    m["tibia_plumb_gain"]   = tibia_plumb_gain_;
    m["tibia_plumb_scale"]  = tibia_plumb_scale_;
    m["tibia_plumb_offset"] = tibia_plumb_offset_;
    m["swing_tuck_hip2"]    = swing_tuck_hip2_;
    m["swing_tuck_knee"]    = swing_tuck_knee_;
    m["swing_descend_gain"] = swing_descend_gain_;
    m["swing_descend_knee"] = swing_descend_knee_;
    m["swing_overdue_knee"] = swing_overdue_knee_;
    m["rear_land_gain"] = rear_land_gain_;
    m["rear_knee_plant"] = rear_knee_plant_;
    m["rear_push_ext"] = rear_push_ext_;
    m["upright_topic"]      = upright_topic_;
    m["stroke_gain"]      = stroke_gain_;
    m["stroke_phase"]     = stroke_phase_;
    m["stroke_phase_src"]    = stroke_phase_src_;
    m["step_phase_debounce"] = step_phase_debounce_;
    m["step_period_alpha"]   = step_period_alpha_;
    m["step_period_min"]     = step_period_min_;
    m["step_period_max"]     = step_period_max_;
    m["step_phase_lock"]     = step_phase_lock_;
    m["gait_raster_diag"]    = gait_raster_diag_;
    m["steer"]            = steer_;
    m["stroke_signs"]     = stroke_signs_;
    m["propulsion_balance_gain"] = propulsion_balance_gain_;
    m["balance_gain"]     = balance_gain_;
    m["tilt_topic"]       = tilt_topic_;
    m["amp_homeo_gain"]   = amp_homeo_gain_;
    m["amp_target"]       = amp_target_;
    m["amp_seek_rate"]    = amp_seek_rate_;
    m["amp_seek_ticks"]   = amp_seek_ticks_;
    m["heading_gain"]     = heading_gain_;
    m["heading_hold_gain"] = heading_hold_gain_;
    m["heading_bearing_hold_gain"] = heading_bearing_hold_gain_;
    m["imu_topic"]        = imu_topic_;
    m["nav_gain"]         = nav_gain_;
    m["nav_topic"]        = nav_topic_;
    m["cog_steer_gain"]   = cog_steer_gain_;
    m["cog_steer_topic"]  = cog_steer_topic_;
    m["boredom_noise_gain"] = boredom_noise_gain_;
    m["boredom_topic"]      = boredom_topic_;
    m["interest_topic"]     = interest_topic_;
    m["hunger_topic"]       = hunger_topic_;
    m["boredom_escalation_rate"] = boredom_escalation_rate_;
    m["height_homeo_gain"] = height_homeo_gain_;
    m["height_k"]          = height_k_;
    m["height_windup_guard"] = height_windup_guard_;
    m["height_topic"]      = height_topic_;
    m["panic_on"]          = panic_on_;
    m["panic_off"]         = panic_off_;
    m["panic_strength"]    = panic_strength_;
    m["panic_noise"]       = panic_noise_;
    m["panic_motor_mult"]  = panic_motor_mult_;
    m["panic_push_amp"]    = panic_push_amp_;
    m["panic_push_hz"]     = panic_push_hz_;
    m["distress_topic"]    = distress_topic_;
    m["gain_topic"]        = gain_topic_;
    m["lateral_topic"]     = lateral_topic_;
    return m;
}

void MotorEPMv2::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    if (!bus_) throw std::invalid_argument("MotorEPMv2::on_setup: null bus");

    apply_param(params, "n_legs",     [&](auto const& v){ n_legs_     = int(get_int(v, "n_legs")); });
    apply_param(params, "motor_dim",  [&](auto const& v){ motor_dim_  = int(get_int(v, "motor_dim")); });
    apply_param(params, "model_lr",   [&](auto const& v){ model_lr_   = get_double(v, "model_lr"); });
    apply_param(params, "ctrl_lr",    [&](auto const& v){ ctrl_lr_    = get_double(v, "ctrl_lr"); });
    apply_param(params, "bias_lr",    [&](auto const& v){ bias_lr_    = get_double(v, "bias_lr"); });
    apply_param(params, "reg_eps",    [&](auto const& v){ reg_eps_    = get_double(v, "reg_eps"); });
    apply_param(params, "max_dctrl",  [&](auto const& v){ max_dctrl_  = get_double(v, "max_dctrl"); });
    apply_param(params, "init_scale", [&](auto const& v){ init_scale_ = get_double(v, "init_scale"); });
    apply_param(params, "c_init",     [&](auto const& v){ c_init_     = get_double(v, "c_init"); });
    apply_param(params, "whole_body_c", [&](auto const& v){ whole_body_c_ = get_double(v, "whole_body_c"); });
    apply_param(params, "sense",        [&](auto const& v){ sense_        = get_double(v, "sense"); });
    apply_param(params, "dep_gain",     [&](auto const& v){ dep_gain_     = get_double(v, "dep_gain"); });
    apply_param(params, "dep_alpha",    [&](auto const& v){ dep_alpha_    = get_double(v, "dep_alpha"); });
    apply_param(params, "ctrl_damping", [&](auto const& v){ ctrl_damping_ = get_double(v, "ctrl_damping"); });
    apply_param(params, "cmd_squash", [&](auto const& v){ cmd_squash_ = get_double(v, "cmd_squash"); });
    apply_param(params, "seed",       [&](auto const& v){ base_seed_  = get_int(v, "seed"); });
    apply_param(params, "babble_ticks", [&](auto const& v){ babble_ticks_ = get_int(v, "babble_ticks"); });
    apply_param(params, "babble_scale", [&](auto const& v){ babble_scale_ = get_double(v, "babble_scale"); });
    apply_param(params, "babble_isolate", [&](auto const& v){ babble_isolate_ = get_double(v, "babble_isolate"); });
    apply_param(params, "babble_hold", [&](auto const& v){
        if (auto pv = std::get_if<int64_t>(&v)) babble_hold_ = std::max(1, int(*pv));
        else if (auto dv = std::get_if<double>(&v)) babble_hold_ = std::max(1, int(*dv));
    });
    apply_param(params, "sat_lr",       [&](auto const& v){ sat_lr_       = get_double(v, "sat_lr"); });
    apply_param(params, "postural_gain", [&](auto const& v){ postural_gain_ = get_double(v, "postural_gain"); });
    apply_param(params, "postural_gain_joints", [&](auto const& v){ postural_gain_joints_ = get_double_vec(v, "postural_gain_joints"); });
    apply_param(params, "explore_noise", [&](auto const& v){ explore_noise_ = get_double(v, "explore_noise"); });
    apply_param(params, "explore_noise_tau", [&](auto const& v){ explore_noise_tau_ = get_double(v, "explore_noise_tau"); });
    apply_param(params, "knee_tuck_target", [&](auto const& v){ knee_tuck_target_ = get_double(v, "knee_tuck_target"); });
    apply_param(params, "hip2_tuck_target", [&](auto const& v){ hip2_tuck_target_ = get_double(v, "hip2_tuck_target"); });
    apply_param(params, "motor_gain", [&](auto const& v){ motor_gain_ = get_double(v, "motor_gain"); });
    apply_param(params, "coupling_gain", [&](auto const& v){ coupling_gain_ = get_double(v, "coupling_gain"); });
    apply_param(params, "intent_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) intent_topic_ = *p; });
    apply_param(params, "explore_floor", [&](auto const& v){ explore_floor_ = get_double(v, "explore_floor"); });
    apply_param(params, "commit_prec_gain", [&](auto const& v){ commit_prec_gain_ = get_double(v, "commit_prec_gain"); });
    apply_param(params, "intent_yaw_gain", [&](auto const& v){ intent_yaw_gain_ = get_double(v, "intent_yaw_gain"); });
    apply_param(params, "lookahead_gain", [&](auto const& v){ lookahead_gain_ = get_double(v, "lookahead_gain"); });
    apply_param(params, "lookahead_mode", [&](auto const& v){ lookahead_mode_ = get_double(v, "lookahead_mode"); });
    apply_param(params, "state_prior_indices", [&](auto const& v){ state_prior_indices_ = get_double_vec(v, "state_prior_indices"); });
    apply_param(params, "state_prior_motors", [&](auto const& v){ state_prior_motors_ = get_double_vec(v, "state_prior_motors"); });
    apply_param(params, "state_prior_weights", [&](auto const& v){ state_prior_weights_ = get_double_vec(v, "state_prior_weights"); });
    apply_param(params, "state_prior_gated_by", [&](auto const& v){ state_prior_gated_by_ = get_double_vec(v, "state_prior_gated_by"); });
    apply_param(params, "state_prior_c_weights", [&](auto const& v){ state_prior_c_weights_ = get_double_vec(v, "state_prior_c_weights"); });
    apply_param(params, "state_prior_target_gated_by", [&](auto const& v){ state_prior_target_gated_by_ = get_double_vec(v, "state_prior_target_gated_by"); });
    apply_param(params, "state_prior_target_gate_cos", [&](auto const& v){ state_prior_target_gate_cos_ = get_double_vec(v, "state_prior_target_gate_cos"); });
    apply_param(params, "state_prior_target_gate_pow", [&](auto const& v){ state_prior_target_gate_pow_ = get_double(v, "state_prior_target_gate_pow"); });
    apply_param(params, "state_prior_target_gate_reach", [&](auto const& v){ state_prior_target_gate_reach_ = get_double_vec(v, "state_prior_target_gate_reach"); });
    apply_param(params, "state_prior_target_gate_reach_k", [&](auto const& v){ state_prior_target_gate_reach_k_ = get_double(v, "state_prior_target_gate_reach_k"); });
    apply_param(params, "state_grow_at", [&](auto const& v){ state_grow_at_ = int(get_double(v, "state_grow_at")); });
    apply_param(params, "state_prior_targets", [&](auto const& v){ state_prior_targets_ = get_double_vec(v, "state_prior_targets"); });
    apply_param(params, "state_prior_gain",    [&](auto const& v){ state_prior_gain_    = get_double(v, "state_prior_gain"); });
    apply_param(params, "state_prior_lr",      [&](auto const& v){ state_prior_lr_      = get_double(v, "state_prior_lr"); });
    apply_param(params, "state_prior_h_lr",    [&](auto const& v){ state_prior_h_lr_    = get_double(v, "state_prior_h_lr"); });
    apply_param(params, "state_prior_calm",    [&](auto const& v){ state_prior_calm_    = get_double(v, "state_prior_calm"); });
    apply_param(params, "state_prior_calm_fixed", [&](auto const& v){ state_prior_calm_fixed_ = get_double(v, "state_prior_calm_fixed"); });
    apply_param(params, "state_prior_split",   [&](auto const& v){ state_prior_split_   = get_double(v, "state_prior_split"); });
    apply_param(params, "state_prior_isolate", [&](auto const& v){ state_prior_isolate_ = get_double(v, "state_prior_isolate"); });
    apply_param(params, "state_prior_step_gain", [&](auto const& v){ state_prior_step_gain_ = get_double(v, "state_prior_step_gain"); });
    apply_param(params, "state_prior_damping", [&](auto const& v){ state_prior_damping_ = get_double(v, "state_prior_damping"); });
    apply_param(params, "regime_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) regime_topic_ = *p; });
    apply_param(params, "babble_owns_a", [&](auto const& v){ babble_owns_a_ = get_double(v, "babble_owns_a"); });
    apply_param(params, "state_prior_calm_mode", [&](auto const& v){ state_prior_calm_mode_ = get_double(v, "state_prior_calm_mode"); });
    apply_param(params, "consolidate_gain", [&](auto const& v){ consolidate_gain_ = get_double(v, "consolidate_gain"); });
    apply_param(params, "consolidate_n", [&](auto const& v){ consolidate_n_ = get_double(v, "consolidate_n"); });
    apply_param(params, "state_prior_gate_weight", [&](auto const& v){ state_prior_gate_weight_ = get_double(v, "state_prior_gate_weight"); });
    apply_param(params, "consolidate_spares_prior", [&](auto const& v){ consolidate_spares_prior_ = get_double(v, "consolidate_spares_prior"); });
    apply_param(params, "consolidate_reach", [&](auto const& v){ consolidate_reach_ = get_double(v, "consolidate_reach"); });
    apply_param(params, "consolidate_reach_lr", [&](auto const& v){ consolidate_reach_lr_ = get_double(v, "consolidate_reach_lr"); });
    apply_param(params, "regime_c_banks", [&](auto const& v){ regime_c_banks_ = get_double(v, "regime_c_banks"); });
    apply_param(params, "regime_dwell", [&](auto const& v){ regime_dwell_ = get_double(v, "regime_dwell"); });
    apply_param(params, "consolidate_calm_ticks", [&](auto const& v){ consolidate_calm_ticks_ = get_double(v, "consolidate_calm_ticks"); });
    apply_param(params, "consolidate_down_rate", [&](auto const& v){ consolidate_down_rate_ = get_double(v, "consolidate_down_rate"); });
    apply_param(params, "consolidate_hold", [&](auto const& v){ consolidate_hold_ = get_double(v, "consolidate_hold"); });
    apply_param(params, "calm_exempt_n", [&](auto const& v){ calm_exempt_n_ = get_double(v, "calm_exempt_n"); });
    apply_param(params, "ctrl_damping_lr_scaled", [&](auto const& v){ ctrl_damping_lr_scaled_ = get_double(v, "ctrl_damping_lr_scaled"); });
    apply_param(params, "consolidate_rests_act", [&](auto const& v){ consolidate_rests_act_ = get_double(v, "consolidate_rests_act"); });
    apply_param(params, "regime_banks", [&](auto const& v){
        if (auto pv = std::get_if<int64_t>(&v)) regime_banks_ = std::max(2, int(*pv));
        else if (auto dv = std::get_if<double>(&v)) regime_banks_ = std::max(2, int(*dv));
    });
    apply_param(params, "state_prior_calm_indices", [&](auto const& v){ state_prior_calm_indices_ = get_double_vec(v, "state_prior_calm_indices"); });
    apply_param(params, "state_model_lr",      [&](auto const& v){ state_model_lr_      = get_double(v, "state_model_lr"); });
    apply_param(params, "model_trace",         [&](auto const& v){ model_trace_         = get_double(v, "model_trace"); });
    apply_param(params, "reset_breaks_model_pairing", [&](auto const& v){ reset_breaks_pairing_ = get_double(v, "reset_breaks_model_pairing"); });
    apply_param(params, "lookahead_null", [&](auto const& v){ lookahead_null_ = get_double(v, "lookahead_null"); });
    apply_param(params, "intent_rhythm_gain", [&](auto const& v){ intent_rhythm_gain_ = get_double(v, "intent_rhythm_gain"); });
    apply_param(params, "fwd_resonance_gain", [&](auto const& v){ fwd_resonance_gain_ = get_double(v, "fwd_resonance_gain"); });
    apply_param(params, "phase_vel_smooth", [&](auto const& v){ phase_vel_smooth_ = get_double(v, "phase_vel_smooth"); });
    apply_param(params, "phase_sym_smooth", [&](auto const& v){ phase_sym_smooth_ = get_double(v, "phase_sym_smooth"); });
    apply_param(params, "commit_window_ticks", [&](auto const& v){ commit_window_ticks_ = get_double(v, "commit_window_ticks"); });
    apply_param(params, "commit_rise_ticks", [&](auto const& v){ commit_rise_ticks_ = get_double(v, "commit_rise_ticks"); });
    apply_param(params, "commit_decay_ticks", [&](auto const& v){ commit_decay_ticks_ = get_double(v, "commit_decay_ticks"); });
    apply_param(params, "heading_trim_rate", [&](auto const& v){ heading_trim_rate_ = get_double(v, "heading_trim_rate"); });
    apply_param(params, "heading_trim_leak", [&](auto const& v){ heading_trim_leak_ = get_double(v, "heading_trim_leak"); });
    apply_param(params, "c_pair_init", [&](auto const& v){ c_pair_init_ = get_double(v, "c_pair_init"); });
    apply_param(params, "goal_bearing_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) goal_bearing_topic_ = *p; });
    apply_param(params, "speed_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) speed_topic_ = *p; });
    apply_param(params, "goal_bearing_rezero_hold", [&](auto const& v){ goal_bearing_rezero_hold_ = get_double(v, "goal_bearing_rezero_hold"); });
    apply_param(params, "couple_prec_gain", [&](auto const& v){ couple_prec_gain_ = get_double(v, "couple_prec_gain"); });
    apply_param(params, "phase_joint",   [&](auto const& v){ phase_joint_   = int(get_int(v, "phase_joint")); });
    apply_param(params, "rhythm_gains",   [&](auto const& v){ rhythm_gains_   = get_double_vec(v, "rhythm_gains"); });
    apply_param(params, "rhythm_offsets", [&](auto const& v){ rhythm_offsets_ = get_double_vec(v, "rhythm_offsets"); });
    apply_param(params, "cpg_phase_topic",[&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) cpg_phase_topic_ = *p; });
    apply_param(params, "cpg_embed", [&](auto const& v){
        if (auto p = std::get_if<bool>(&v)) cpg_embed_ = *p;
        else if (auto p = std::get_if<int64_t>(&v)) cpg_embed_ = (*p != 0);
    });
    apply_param(params, "embed_lr",    [&](auto const& v){ embed_lr_    = get_double(v, "embed_lr"); });
    apply_param(params, "embed_decay", [&](auto const& v){ embed_decay_ = get_double(v, "embed_decay"); });
    apply_param(params, "ctrl_symmetry_gain", [&](auto const& v){ ctrl_symmetry_gain_ = get_double(v, "ctrl_symmetry_gain"); });
    apply_param(params, "symmetry_group_of", [&](auto const& v){
        auto d = get_double_vec(v, "symmetry_group_of"); symmetry_group_of_.clear();
        for (double x : d) symmetry_group_of_.push_back(int(std::lround(x)));
    });
    apply_param(params, "rhythm_fade_start", [&](auto const& v){ rhythm_fade_start_ = get_int(v, "rhythm_fade_start"); });
    apply_param(params, "rhythm_fade_end",   [&](auto const& v){ rhythm_fade_end_   = get_int(v, "rhythm_fade_end"); });
    apply_param(params, "coupling_fade_start", [&](auto const& v){ coupling_fade_start_ = get_int(v, "coupling_fade_start"); });
    apply_param(params, "coupling_fade_end",   [&](auto const& v){ coupling_fade_end_   = get_int(v, "coupling_fade_end"); });
    coupling_eff_ = float(coupling_gain_);
    apply_param(params, "gait_phase", [&](auto const& v){ gait_phase_ = get_double_vec(v, "gait_phase"); });
    apply_param(params, "coord_adapt_rate", [&](auto const& v){ coord_adapt_rate_ = get_double(v, "coord_adapt_rate"); });
    apply_param(params, "coord_explore", [&](auto const& v){ coord_explore_ = get_double(v, "coord_explore"); });
    apply_param(params, "coord_reward_drive", [&](auto const& v){ coord_reward_drive_ = get_double(v, "coord_reward_drive"); });
    apply_param(params, "stuck_explore_gain", [&](auto const& v){ stuck_explore_gain_ = get_double(v, "stuck_explore_gain"); });
    apply_param(params, "progress_commit_gain", [&](auto const& v){ progress_commit_gain_ = get_double(v, "progress_commit_gain"); });
    apply_param(params, "forward_flow_gain", [&](auto const& v){ forward_flow_gain_ = get_double(v, "forward_flow_gain"); });
    apply_param(params, "stance_lift_gain", [&](auto const& v){ stance_lift_gain_ = get_double(v, "stance_lift_gain"); });
    apply_param(params, "stance_release_frac", [&](auto const& v){ stance_release_frac_ = get_double(v, "stance_release_frac"); });
    apply_param(params, "phase_td_pull", [&](auto const& v){ phase_td_pull_ = get_double(v, "phase_td_pull"); });
    apply_param(params, "coord_td_weight", [&](auto const& v){ coord_td_weight_ = get_double(v, "coord_td_weight"); });
    apply_param(params, "coord_cv_weight", [&](auto const& v){ coord_cv_weight_ = get_double(v, "coord_cv_weight"); });
    apply_param(params, "swing_descend_gain", [&](auto const& v){ swing_descend_gain_ = get_double(v, "swing_descend_gain"); });
    apply_param(params, "swing_descend_knee", [&](auto const& v){ swing_descend_knee_ = get_double(v, "swing_descend_knee"); });
    apply_param(params, "swing_overdue_knee", [&](auto const& v){ swing_overdue_knee_ = get_double(v, "swing_overdue_knee"); });
    apply_param(params, "rear_land_gain", [&](auto const& v){ rear_land_gain_ = get_double(v, "rear_land_gain"); });
    apply_param(params, "rear_knee_plant", [&](auto const& v){ rear_knee_plant_ = get_double(v, "rear_knee_plant"); });
    apply_param(params, "rear_push_ext", [&](auto const& v){ rear_push_ext_ = get_double(v, "rear_push_ext"); });
    apply_param(params, "swing_hyst_frac", [&](auto const& v){ swing_hyst_frac_ = get_double(v, "swing_hyst_frac"); });
    apply_param(params, "homeo_leak_upright_only", [&](auto const& v){ homeo_leak_upright_only_ = get_double(v, "homeo_leak_upright_only"); });
    apply_param(params, "homeo_leak_progress_gate", [&](auto const& v){ homeo_leak_progress_gate_ = get_double(v, "homeo_leak_progress_gate"); });
    apply_param(params, "homeo_leak_cycles", [&](auto const& v){ homeo_leak_cycles_ = get_double(v, "homeo_leak_cycles"); });
    apply_param(params, "rhythm_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) rhythm_topic_ = *p; });
    apply_param(params, "homeo_upright_gate", [&](auto const& v){ homeo_upright_gate_ = get_double(v, "homeo_upright_gate"); });
    apply_param(params, "homeo_pose_hold", [&](auto const& v){ homeo_pose_hold_ = get_double(v, "homeo_pose_hold"); });
    apply_param(params, "height_unwind_free", [&](auto const& v){ height_unwind_free_ = get_double(v, "height_unwind_free"); });
    apply_param(params, "coord_fitness_mode", [&](auto const& v){ coord_fitness_mode_ = int(get_int(v, "coord_fitness_mode")); });
    apply_param(params, "coord_probe_ticks", [&](auto const& v){ coord_probe_ticks_ = get_int(v, "coord_probe_ticks"); });
    apply_param(params, "coord_stab_penalty", [&](auto const& v){ coord_stab_penalty_ = get_double(v, "coord_stab_penalty"); });
    apply_param(params, "coord_lat_penalty", [&](auto const& v){ coord_lat_penalty_ = get_double(v, "coord_lat_penalty"); });
    apply_param(params, "coord_intent_nav", [&](auto const& v){ coord_intent_nav_ = get_double(v, "coord_intent_nav"); });
    apply_param(params, "cruse_gain", [&](auto const& v){ cruse_gain_ = get_double(v, "cruse_gain"); });
    apply_param(params, "cruse_rule3_weight", [&](auto const& v){ cruse_rule3_weight_ = get_double(v, "cruse_rule3_weight"); });
    apply_param(params, "cruse_rule2_window", [&](auto const& v){ cruse_rule2_window_ = get_int(v, "cruse_rule2_window"); });
    apply_param(params, "cruse_rule5_gain", [&](auto const& v){ cruse_rule5_gain_ = get_double(v, "cruse_rule5_gain"); });
    apply_param(params, "feet_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) feet_topic_ = *p; });
    apply_param(params, "upright_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) upright_topic_ = *p; });
    apply_param(params, "contact_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) contact_topic_ = *p; });
    apply_param(params, "leg_phase_topics", [&](auto const& v){ if (auto p = std::get_if<std::vector<std::string>>(&v)) leg_phase_topics_ = *p; });
    apply_param(params, "leg_phase_stroke",    [&](auto const& v){ leg_phase_stroke_    = get_double(v, "leg_phase_stroke"); });
    apply_param(params, "leg_phase_offset",    [&](auto const& v){ leg_phase_offset_    = get_double(v, "leg_phase_offset"); });
    apply_param(params, "leg_phase_swing",     [&](auto const& v){ leg_phase_swing_     = get_double(v, "leg_phase_swing"); });
    apply_param(params, "leg_phase_lift_hip2", [&](auto const& v){ leg_phase_lift_hip2_ = get_double(v, "leg_phase_lift_hip2"); });
    apply_param(params, "leg_phase_lift_knee", [&](auto const& v){ leg_phase_lift_knee_ = get_double(v, "leg_phase_lift_knee"); });
    apply_param(params, "leg_phase_lift_rear_mult", [&](auto const& v){ leg_phase_lift_rear_mult_ = get_double(v, "leg_phase_lift_rear_mult"); });
    apply_param(params, "lift_handle_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) lift_handle_topic_ = *p; });
    apply_param(params, "swing_target_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) swing_target_topic_ = *p; });
    apply_param(params, "swing_reach_rad_per_m", [&](auto const& v){ swing_reach_rad_per_m_ = get_double(v, "swing_reach_rad_per_m"); });
    apply_param(params, "pose_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) pose_topic_ = *p; });
    apply_param(params, "stance_depth_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) stance_depth_topic_ = *p; });
    apply_param(params, "stance_depth_gain", [&](auto const& v){ stance_depth_gain_ = get_double(v, "stance_depth_gain"); });
    apply_param(params, "stance_depth_max_u", [&](auto const& v){ stance_depth_max_u_ = get_double(v, "stance_depth_max_u"); });
    apply_param(params, "jac_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) jac_topic_ = *p; });
    apply_param(params, "press_kin", [&](auto const& v){ press_kin_ = get_double(v, "press_kin"); });
    apply_param(params, "press_kin_min", [&](auto const& v){ press_kin_min_ = get_double(v, "press_kin_min"); });
    apply_param(params, "press_hip2_range", [&](auto const& v){ press_hip2_range_ = get_double(v, "press_hip2_range"); });
    apply_param(params, "press_knee_fold", [&](auto const& v){ press_knee_fold_ = get_double(v, "press_knee_fold"); });
    apply_param(params, "press_knee_hyperext", [&](auto const& v){ press_knee_hyperext_ = get_double(v, "press_knee_hyperext"); });
    apply_param(params, "leg_phase_lift_lead", [&](auto const& v){ leg_phase_lift_lead_ = get_double(v, "leg_phase_lift_lead"); });
    apply_param(params, "leg_phase_late_press", [&](auto const& v){ leg_phase_late_press_ = get_double(v, "leg_phase_late_press"); });
    apply_param(params, "wshift_rate", [&](auto const& v){ wshift_rate_ = get_double(v, "wshift_rate"); });
    apply_param(params, "reach_load_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) reach_load_topic_ = *p; });
    apply_param(params, "conf_gain",       [&](auto const& v){ conf_gain_       = get_double(v, "conf_gain"); });
    apply_param(params, "conf_tau",        [&](auto const& v){ conf_tau_        = get_double(v, "conf_tau"); });
    apply_param(params, "conf_support_lo", [&](auto const& v){ conf_support_lo_ = get_double(v, "conf_support_lo"); });
    apply_param(params, "conf_support_hi", [&](auto const& v){ conf_support_hi_ = get_double(v, "conf_support_hi"); });
    apply_param(params, "conf_upright_lo", [&](auto const& v){ conf_upright_lo_ = get_double(v, "conf_upright_lo"); });
    apply_param(params, "conf_upright_hi", [&](auto const& v){ conf_upright_hi_ = get_double(v, "conf_upright_hi"); });
    apply_param(params, "conf_noise",      [&](auto const& v){ conf_noise_      = get_double(v, "conf_noise"); });
    apply_param(params, "conf_noise_shaped",    [&](auto const& v){ conf_noise_shaped_    = get_double(v, "conf_noise_shaped"); });
    apply_param(params, "conf_noise_tau",       [&](auto const& v){ conf_noise_tau_       = get_double(v, "conf_noise_tau"); });
    apply_param(params, "conf_noise_knee_fold", [&](auto const& v){ conf_noise_knee_fold_ = get_double(v, "conf_noise_knee_fold"); });
    apply_param(params, "conf_noise_esc_max",   [&](auto const& v){ conf_noise_esc_max_   = get_double(v, "conf_noise_esc_max"); });
    apply_param(params, "conf_noise_esc_ticks", [&](auto const& v){ conf_noise_esc_ticks_ = get_double(v, "conf_noise_esc_ticks"); });
    apply_param(params, "conf_panic_upright",   [&](auto const& v){ conf_panic_upright_   = get_double(v, "conf_panic_upright"); });
    apply_param(params, "conf_panic_suspend",   [&](auto const& v){ conf_panic_suspend_   = get_double(v, "conf_panic_suspend"); });
    apply_param(params, "selfcol_knee_max",     [&](auto const& v){ selfcol_knee_max_     = get_double_vec(v, "selfcol_knee_max"); });
    apply_param(params, "panic_push_orient",    [&](auto const& v){ panic_push_orient_    = get_double(v, "panic_push_orient"); });
    apply_param(params, "belly_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) belly_topic_ = *p; });
    apply_param(params, "track_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) track_topic_ = *p; });
    apply_param(params, "tuck_learn_rate",      [&](auto const& v){ tuck_learn_rate_      = get_double(v, "tuck_learn_rate"); });
    apply_param(params, "tuck_learn_target_m",  [&](auto const& v){ tuck_learn_target_m_  = get_double(v, "tuck_learn_target_m"); });
    apply_param(params, "tuck_learn_min",       [&](auto const& v){ tuck_learn_min_       = get_double(v, "tuck_learn_min"); });
    apply_param(params, "tuck_learn_max",       [&](auto const& v){ tuck_learn_max_       = get_double(v, "tuck_learn_max"); });
    apply_param(params, "tuck_learn_upright",   [&](auto const& v){ tuck_learn_upright_   = get_double(v, "tuck_learn_upright"); });
    apply_param(params, "tuck_learn_planted",   [&](auto const& v){ tuck_learn_planted_   = get_double(v, "tuck_learn_planted"); });
    apply_param(params, "tuck_learn_tau",       [&](auto const& v){ tuck_learn_tau_       = get_double(v, "tuck_learn_tau"); });
    apply_param(params, "tuck_learn_leak",      [&](auto const& v){ tuck_learn_leak_      = get_double(v, "tuck_learn_leak"); });
    apply_param(params, "press_learn_rate", [&](auto const& v){ press_learn_rate_ = get_double(v, "press_learn_rate"); });
    apply_param(params, "press_learn_leak", [&](auto const& v){ press_learn_leak_ = get_double(v, "press_learn_leak"); });
    apply_param(params, "press_learn_max", [&](auto const& v){ press_learn_max_ = get_double(v, "press_learn_max"); });
    apply_param(params, "press_target_m", [&](auto const& v){ press_target_m_ = get_double(v, "press_target_m"); });
    apply_param(params, "press_lever_m", [&](auto const& v){ press_lever_m_ = get_double(v, "press_lever_m"); });
    apply_param(params, "press_knee", [&](auto const& v){ press_knee_ = get_double(v, "press_knee"); });
    apply_param(params, "press_phase", [&](auto const& v){ press_phase_ = get_double(v, "press_phase"); });
    apply_param(params, "swing_learn_rate", [&](auto const& v){ swing_learn_rate_ = get_double(v, "swing_learn_rate"); });
    apply_param(params, "swing_learn_leak", [&](auto const& v){ swing_learn_leak_ = get_double(v, "swing_learn_leak"); });
    apply_param(params, "swing_learn_max", [&](auto const& v){ swing_learn_max_ = get_double(v, "swing_learn_max"); });
    apply_param(params, "swing_learn_min", [&](auto const& v){ swing_learn_min_ = get_double(v, "swing_learn_min"); });
    apply_param(params, "swing_learn_phase", [&](auto const& v){ swing_learn_phase_ = get_double(v, "swing_learn_phase"); });
    apply_param(params, "swing_learn_debounce", [&](auto const& v){ swing_learn_debounce_ = get_double(v, "swing_learn_debounce"); });
    apply_param(params, "swing_learn_rising", [&](auto const& v){ swing_learn_rising_ = get_double(v, "swing_learn_rising"); });
    apply_param(params, "reach_rate",    [&](auto const& v){ reach_rate_    = get_double(v, "reach_rate"); });
    apply_param(params, "reach_target",  [&](auto const& v){ reach_target_  = get_double(v, "reach_target"); });
    apply_param(params, "reach_leak",    [&](auto const& v){ reach_leak_    = get_double(v, "reach_leak"); });
    apply_param(params, "reach_max",     [&](auto const& v){ reach_max_     = get_double(v, "reach_max"); });
    apply_param(params, "reach_leak_min", [&](auto const& v){ reach_leak_min_ = get_double(v, "reach_leak_min"); });
    apply_param(params, "reach_hip2",    [&](auto const& v){ reach_hip2_    = get_double(v, "reach_hip2"); });
    apply_param(params, "reach_ref_tau", [&](auto const& v){ reach_ref_tau_ = std::max(1.0, get_double(v, "reach_ref_tau")); });
    apply_param(params, "wshift_leak", [&](auto const& v){ wshift_leak_ = get_double(v, "wshift_leak"); });
    apply_param(params, "wshift_max",  [&](auto const& v){ wshift_max_  = get_double(v, "wshift_max"); });
    apply_param(params, "wshift_hip2", [&](auto const& v){ wshift_hip2_ = get_double(v, "wshift_hip2"); });
    apply_param(params, "leg_phase_late_press_hip2", [&](auto const& v){ leg_phase_late_press_hip2_ = get_double(v, "leg_phase_late_press_hip2"); });
    apply_param(params, "leg_phase_late_press_legs", [&](auto const& v){ if (auto p = std::get_if<std::vector<double>>(&v)) leg_phase_late_press_legs_ = *p; });
    apply_param(params, "swing_gate_src",      [&](auto const& v){ swing_gate_src_      = get_double(v, "swing_gate_src"); });
    apply_param(params, "level_gain",          [&](auto const& v){ level_gain_          = get_double(v, "level_gain"); });
    apply_param(params, "level_knee_gain",     [&](auto const& v){ level_knee_gain_     = get_double(v, "level_knee_gain"); });
    apply_param(params, "stroke_level_gain",   [&](auto const& v){ stroke_level_gain_   = get_double(v, "stroke_level_gain"); });
    apply_param(params, "stroke_level_floor",  [&](auto const& v){ stroke_level_floor_  = get_double(v, "stroke_level_floor"); });
    apply_param(params, "stroke_swingload_gain",  [&](auto const& v){ stroke_swingload_gain_  = get_double(v, "stroke_swingload_gain"); });
    apply_param(params, "stroke_swingload_floor", [&](auto const& v){ stroke_swingload_floor_ = get_double(v, "stroke_swingload_floor"); });
    apply_param(params, "stroke_level_steer",  [&](auto const& v){ stroke_level_steer_  = get_double(v, "stroke_level_steer"); });
    apply_param(params, "stroke_level_smooth", [&](auto const& v){ stroke_level_smooth_ = get_double(v, "stroke_level_smooth"); });
    apply_param(params, "stuck_topic",         [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) stuck_topic_ = *p; });
    apply_param(params, "current_topic",       [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) current_topic_ = *p; });
    apply_param(params, "current_gate_lo",     [&](auto const& v){ current_gate_lo_     = get_double(v, "current_gate_lo"); });
    apply_param(params, "current_gate_hi",     [&](auto const& v){ current_gate_hi_     = get_double(v, "current_gate_hi"); });
    apply_param(params, "stuck_gate_gain",     [&](auto const& v){ stuck_gate_gain_     = get_double(v, "stuck_gate_gain"); });
    apply_param(params, "stuck_gate_src",      [&](auto const& v){ stuck_gate_src_      = get_double(v, "stuck_gate_src"); });
    apply_param(params, "stuck_gate_tau",      [&](auto const& v){ stuck_gate_tau_      = get_double(v, "stuck_gate_tau"); });
    apply_param(params, "stroke_level_ref_tau", [&](auto const& v){ stroke_level_ref_tau_ = get_double(v, "stroke_level_ref_tau"); });
    apply_param(params, "level_int_gain",      [&](auto const& v){ level_int_gain_      = get_double(v, "level_int_gain"); });
    apply_param(params, "level_int_max",       [&](auto const& v){ level_int_max_       = get_double(v, "level_int_max"); });
    apply_param(params, "level_int_src",       [&](auto const& v){ level_int_src_       = get_double(v, "level_int_src"); });
    apply_param(params, "swing_clear_m",       [&](auto const& v){ swing_clear_m_       = get_double(v, "swing_clear_m"); });
    apply_param(params, "swing_clear_gain",    [&](auto const& v){ swing_clear_gain_    = get_double(v, "swing_clear_gain"); });
    apply_param(params, "swing_clear_max",     [&](auto const& v){ swing_clear_max_     = get_double(v, "swing_clear_max"); });
    apply_param(params, "stride_center_gain",  [&](auto const& v){ stride_center_gain_  = get_double(v, "stride_center_gain"); });
    apply_param(params, "stride_center_tau",   [&](auto const& v){ stride_center_tau_   = std::max(1.0, get_double(v, "stride_center_tau")); });
    apply_param(params, "stride_center_max",   [&](auto const& v){ stride_center_max_   = get_double(v, "stride_center_max"); });
    apply_param(params, "lift_relative_gain",  [&](auto const& v){ lift_relative_gain_  = get_double(v, "lift_relative_gain"); });
    apply_param(params, "lift_relative_tau",   [&](auto const& v){ lift_relative_tau_   = std::max(1.0, get_double(v, "lift_relative_tau")); });
    apply_param(params, "level_int_planted_only", [&](auto const& v){ level_int_planted_only_ = get_double(v, "level_int_planted_only"); });
    apply_param(params, "level_int_zero_mean", [&](auto const& v){ level_int_zero_mean_ = get_double(v, "level_int_zero_mean"); });
    apply_param(params, "kin_route", [&](auto const& v){ kin_route_ = get_double(v, "kin_route"); });
    apply_param(params, "torque_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) torque_topic_ = *p; });
    apply_param(params, "contact_instrument_only", [&](auto const& v){ contact_instrument_only_ = get_double(v, "contact_instrument_only"); });
    apply_param(params, "gait_align_diag", [&](auto const& v){ gait_align_diag_ = get_double(v, "gait_align_diag"); });
    apply_param(params, "stroke_load_gain", [&](auto const& v){ stroke_load_gain_ = get_double(v, "stroke_load_gain"); });
    apply_param(params, "tibia_plumb_gain", [&](auto const& v){ tibia_plumb_gain_ = get_double(v, "tibia_plumb_gain"); });
    apply_param(params, "tibia_plumb_scale", [&](auto const& v){ tibia_plumb_scale_ = get_double(v, "tibia_plumb_scale"); });
    apply_param(params, "tibia_plumb_offset", [&](auto const& v){ tibia_plumb_offset_ = get_double(v, "tibia_plumb_offset"); });
    apply_param(params, "swing_tuck_hip2", [&](auto const& v){ swing_tuck_hip2_ = get_double(v, "swing_tuck_hip2"); });
    apply_param(params, "swing_tuck_knee", [&](auto const& v){ swing_tuck_knee_ = get_double(v, "swing_tuck_knee"); });
    apply_param(params, "stroke_gain", [&](auto const& v){ stroke_gain_ = get_double(v, "stroke_gain"); });
    apply_param(params, "stroke_phase", [&](auto const& v){ stroke_phase_ = get_double(v, "stroke_phase"); });
    apply_param(params, "stroke_phase_src",    [&](auto const& v){ stroke_phase_src_    = get_double(v, "stroke_phase_src"); });
    apply_param(params, "step_phase_debounce", [&](auto const& v){ step_phase_debounce_ = get_double(v, "step_phase_debounce"); });
    apply_param(params, "step_period_alpha",   [&](auto const& v){ step_period_alpha_   = get_double(v, "step_period_alpha"); });
    apply_param(params, "step_period_min",     [&](auto const& v){ step_period_min_     = get_double(v, "step_period_min"); });
    apply_param(params, "step_period_max",     [&](auto const& v){ step_period_max_     = get_double(v, "step_period_max"); });
    apply_param(params, "step_phase_lock",    [&](auto const& v){ step_phase_lock_     = get_double(v, "step_phase_lock"); });
    apply_param(params, "gait_raster_diag",    [&](auto const& v){ gait_raster_diag_    = get_double(v, "gait_raster_diag"); });
    apply_param(params, "steer", [&](auto const& v){ steer_ = get_double(v, "steer"); });
    apply_param(params, "stroke_signs", [&](auto const& v){ stroke_signs_ = get_double_vec(v, "stroke_signs"); });
    apply_param(params, "propulsion_balance_gain", [&](auto const& v){ propulsion_balance_gain_ = get_double(v, "propulsion_balance_gain"); });
    apply_param(params, "balance_gain", [&](auto const& v){ balance_gain_ = get_double(v, "balance_gain"); });
    apply_param(params, "tilt_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) tilt_topic_ = *p; });
    apply_param(params, "amp_homeo_gain", [&](auto const& v){ amp_homeo_gain_ = get_double(v, "amp_homeo_gain"); });
    apply_param(params, "amp_target", [&](auto const& v){ amp_target_ = get_double(v, "amp_target"); });
    apply_param(params, "amp_seek_rate", [&](auto const& v){ amp_seek_rate_ = get_double(v, "amp_seek_rate"); });
    apply_param(params, "amp_seek_ticks", [&](auto const& v){ amp_seek_ticks_ = get_int(v, "amp_seek_ticks"); });
    apply_param(params, "heading_gain", [&](auto const& v){ heading_gain_ = get_double(v, "heading_gain"); });
    apply_param(params, "heading_hold_gain", [&](auto const& v){ heading_hold_gain_ = get_double(v, "heading_hold_gain"); });
    apply_param(params, "heading_bearing_hold_gain", [&](auto const& v){ heading_bearing_hold_gain_ = get_double(v, "heading_bearing_hold_gain"); });
    apply_param(params, "imu_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) imu_topic_ = *p; });
    apply_param(params, "nav_gain", [&](auto const& v){ nav_gain_ = get_double(v, "nav_gain"); });
    apply_param(params, "nav_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) nav_topic_ = *p; });
    apply_param(params, "cog_steer_gain", [&](auto const& v){ cog_steer_gain_ = get_double(v, "cog_steer_gain"); });
    apply_param(params, "cog_steer_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) cog_steer_topic_ = *p; });
    apply_param(params, "cog_thrust_gain", [&](auto const& v){ cog_thrust_gain_ = get_double(v, "cog_thrust_gain"); });
    apply_param(params, "cog_thrust_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) cog_thrust_topic_ = *p; });
    apply_param(params, "boredom_noise_gain", [&](auto const& v){ boredom_noise_gain_ = get_double(v, "boredom_noise_gain"); });
    apply_param(params, "boredom_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) boredom_topic_ = *p; });
    apply_param(params, "interest_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) interest_topic_ = *p; });
    apply_param(params, "hunger_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) hunger_topic_ = *p; });
    apply_param(params, "boredom_escalation_rate", [&](auto const& v){ boredom_escalation_rate_ = get_double(v, "boredom_escalation_rate"); });
    apply_param(params, "height_homeo_gain", [&](auto const& v){ height_homeo_gain_ = get_double(v, "height_homeo_gain"); });
    apply_param(params, "height_k", [&](auto const& v){ height_k_ = get_double(v, "height_k"); });
    apply_param(params, "height_ground_gain", [&](auto const& v){ height_ground_gain_ = get_double(v, "height_ground_gain"); });
    apply_param(params, "height_windup_guard", [&](auto const& v){ height_windup_guard_ = get_double(v, "height_windup_guard"); });
    apply_param(params, "height_lift_knee", [&](auto const& v){ height_lift_knee_ = get_double(v, "height_lift_knee"); });
    apply_param(params, "stance_lift_hip2", [&](auto const& v){ stance_lift_hip2_ = get_double(v, "stance_lift_hip2"); });
    apply_param(params, "support_select_gain", [&](auto const& v){ support_select_gain_ = get_double(v, "support_select_gain"); });
    apply_param(params, "height_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) height_topic_ = *p; });
    apply_param(params, "panic_on", [&](auto const& v){ panic_on_ = get_double(v, "panic_on"); });
    apply_param(params, "panic_off", [&](auto const& v){ panic_off_ = get_double(v, "panic_off"); });
    apply_param(params, "panic_strength", [&](auto const& v){ panic_strength_ = get_double(v, "panic_strength"); });
    apply_param(params, "panic_noise", [&](auto const& v){ panic_noise_ = get_double(v, "panic_noise"); });
    apply_param(params, "panic_motor_mult", [&](auto const& v){ panic_motor_mult_ = get_double(v, "panic_motor_mult"); });
    apply_param(params, "panic_push_amp", [&](auto const& v){ panic_push_amp_ = get_double(v, "panic_push_amp"); });
    apply_param(params, "panic_push_hz", [&](auto const& v){ panic_push_hz_ = get_double(v, "panic_push_hz"); });
    apply_param(params, "distress_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) distress_topic_ = *p; });
    apply_param(params, "gain_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) gain_topic_ = *p; });
    apply_param(params, "lateral_topic", [&](auto const& v){ if (auto p = std::get_if<std::string>(&v)) lateral_topic_ = *p; });
    apply_param(params, "proprio_topics", [&](auto const& v){ proprio_topics_ = get_string_vec(v, "proprio_topics"); });
    apply_param(params, "action_topics",  [&](auto const& v){ action_topics_  = get_string_vec(v, "action_topics"); });
    apply_param(params, "objective_topics", [&](auto const& v){ objective_topics_ = get_string_vec(v, "objective_topics"); });
    apply_param(params, "plan_topics", [&](auto const& v){ plan_topics_ = get_string_vec(v, "plan_topics"); });
    apply_param(params, "plan_gain", [&](auto const& v){ plan_gain_ = get_double(v, "plan_gain"); });
    apply_param(params, "plan_fade", [&](auto const& v){ plan_fade_ = get_double(v, "plan_fade"); });
    apply_param(params, "plan_puppet_gain", [&](auto const& v){ plan_puppet_gain_ = get_double(v, "plan_puppet_gain"); });
    apply_param(params, "velocity_objective_topics", [&](auto const& v){ velocity_objective_topics_ = get_string_vec(v, "velocity_objective_topics"); });

    if (int(proprio_topics_.size()) != n_legs_)
        throw std::invalid_argument("MotorEPM: proprio_topics length must equal n_legs");
    if (int(action_topics_.size()) != n_legs_ * motor_dim_)
        throw std::invalid_argument("MotorEPM: action_topics length must equal n_legs*motor_dim");
    if (!objective_topics_.empty() && int(objective_topics_.size()) != n_legs_)
        throw std::invalid_argument("MotorEPM: objective_topics length must equal n_legs (or be empty)");
    if (!plan_topics_.empty() && int(plan_topics_.size()) != n_legs_)
        throw std::invalid_argument("MotorEPM: plan_topics length must equal n_legs (or be empty)");
    if (!velocity_objective_topics_.empty() && int(velocity_objective_topics_.size()) != n_legs_)
        throw std::invalid_argument("MotorEPM: velocity_objective_topics length must equal n_legs (or be empty)");
    if (int(gait_phase_.size()) != n_legs_)
        gait_phase_.assign(n_legs_, 0.0);   // fall back to in-phase if mis-sized
    if (int(stroke_signs_.size()) != n_legs_)
        stroke_signs_.assign(n_legs_, 1.0);

    legs_.assign(n_legs_, Leg{});
    obj_target_.assign(n_legs_, Eigen::VectorXf());
    obj_weight_.assign(n_legs_, 0.0f);
    sat_clip_leg_.assign(n_legs_, 0.0);
    sat_pre_leg_.assign(n_legs_, 0.0);
    obj_seen_.assign(n_legs_, 0);
    plan_target_.assign(n_legs_, Eigen::VectorXf());
    plan_w_.assign(n_legs_, Eigen::VectorXf());
    plan_seen_.assign(n_legs_, 0);
    obj_vel_target_.assign(n_legs_, Eigen::VectorXf());
    obj_vel_weight_.assign(n_legs_, 0.0f);
    obj_vel_seen_.assign(n_legs_, 0);

    // Cruse stance/swing state + leg topology.  Picrawler (n=4, order FL,FR,RL,RR):
    // anatomical anterior = [none, none, FL, FR]; contralateral = FL↔FR, RL↔RR.
    foot_y_.assign(n_legs_, 0.0f);
    foot_y_ema_.clear();
    in_swing_.assign(n_legs_, 0);
    ticks_since_plant_.assign(n_legs_, 1000);
    cruse_anterior_.assign(n_legs_, -1);
    cruse_contra_.assign(n_legs_, -1);
    if (n_legs_ == 4) {
        cruse_anterior_ = {-1, -1, 0, 1};
        cruse_contra_   = { 1,  0, 3, 2};
    }

    for (int leg = 0; leg < n_legs_; ++leg) {
        sub_ids_.push_back(bus_->subscribe(
            proprio_topics_[leg], SubscriptionKind::Direct,
            [this, leg](std::string_view /*topic*/, MessagePtr p){ handle_proprio(leg, p); }));
    }
    if (!tilt_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            tilt_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_tilt(p); }));
    }
    if (!imu_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            imu_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_imu(p); }));
    }
    if (!nav_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            nav_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_nav(p); }));
    }
    if (!cog_steer_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            cog_steer_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_cog_steer(p); }));
    }
    if (!cog_thrust_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            cog_thrust_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_cog_thrust(p); }));
    }
    if (!boredom_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            boredom_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_boredom(p); }));
    }
    if (!interest_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            interest_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_interest(p); }));
    }
    if (!hunger_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            hunger_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_hunger(p); }));
    }
    if (!height_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            height_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_height(p); }));
    }
    if (!distress_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            distress_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_distress(p); }));
    }
    if (!lateral_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            lateral_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_lateral(p); }));
    }
    if (!belly_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            belly_topic_, SubscriptionKind::Direct,
            [this](std::string_view, MessagePtr p){ handle_belly(p); }));
    }
    if (!upright_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            upright_topic_, SubscriptionKind::Direct,
            [this](std::string_view, MessagePtr p){ handle_upright(p); }));
    }
    if (!rhythm_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            rhythm_topic_, SubscriptionKind::Direct,
            [this](std::string_view, MessagePtr p){ handle_rhythm(p); }));
    }
    if (!contact_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            contact_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_contact(p); }));
    }
    if (!reach_load_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            reach_load_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){
                if (!input_allowed(p->producer_id)) return;
                auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
                if (!pt) return;
                if (int(reach_load_.size()) != n_legs_) reach_load_.assign(size_t(n_legs_), 0.0f);
                const int k = std::min<int>(int(pt->values.size()), n_legs_);
                for (int i = 0; i < k; ++i) reach_load_[size_t(i)] = std::max(0.0f, pt->values[i]);
                reach_seen_ = true;
            }));
    }
    if (!stuck_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            stuck_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_stuck(p); }));
    }
    if (!current_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            current_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_current(p); }));
    }
    if (!leg_phase_topics_.empty()) {
        if (int(leg_phase_topics_.size()) != n_legs_)
            throw std::invalid_argument("MotorEPMv2: leg_phase_topics length must equal n_legs");
        ext_cos_.assign(size_t(n_legs_), 1.0f); ext_sin_.assign(size_t(n_legs_), 0.0f);
        ext_swing_.assign(size_t(n_legs_), 0.0f); ext_load_.assign(size_t(n_legs_), 0.0f);
        ext_seen_.assign(size_t(n_legs_), 0);
        for (int leg = 0; leg < n_legs_; ++leg)
            sub_ids_.push_back(bus_->subscribe(
                leg_phase_topics_[size_t(leg)], SubscriptionKind::Direct,
                [this, leg](std::string_view /*topic*/, MessagePtr p){ handle_leg_phase(leg, p); }));
    }
    if (!torque_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            torque_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_torque(p); }));
    }
    if (!feet_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            feet_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_feet(p); }));
    }
    if (!gain_topic_.empty()) {
        // PART IV gain socket.  One owner per gain: amp_seek's in-place amp_target
        // search and an external evolver mutating the same member is a live
        // collision, not a tunable — refuse to construct.
        if (amp_seek_rate_ > 0.0)
            throw std::invalid_argument(
                "MotorEPMv2: gain_topic and amp_seek_rate>0 both mutate amp_target "
                "— one owner only (PART IV: the evolver owns it)");
        sub_ids_.push_back(bus_->subscribe(
            gain_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){ handle_gain_vector(p); }));
    }
    // Gate 0 (L-1a) — prefix-subscribe the body's disruption events (events.miss
    // on a fall, events.reset on a teleport/respawn) for reset-masking.
    sub_ids_.push_back(bus_->subscribe(
        topics::kEventsPrefix, SubscriptionKind::Direct,
        [this](std::string_view topic, MessagePtr p){ handle_event(topic, p); }));
    // Objective socket (L-1b, §1.1) — optional per-leg soft posture targets.  Feedback:
    // a top-down objective that may lag a tick (like EPM's descending prediction); an
    // empty list means no subscription → byte-identical HK.
    for (int leg = 0; leg < int(objective_topics_.size()) && leg < n_legs_; ++leg) {
        if (objective_topics_[leg].empty()) continue;
        sub_ids_.push_back(bus_->subscribe(
            objective_topics_[leg], SubscriptionKind::Feedback,
            [this, leg](std::string_view /*topic*/, MessagePtr p){ handle_objective(leg, p); }));
    }
    // Per-leg lift gains for the kinematics-aware press: Direct, empty = no subscription → byte-identical.
    if (!jac_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            jac_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){
                if (!input_allowed(p->producer_id)) return;
                auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
                if (!pt || pt->values.size() < 8) return;
                jac_.assign(pt->values.data(), pt->values.data() + 8); jac_seen_ = true;
            }));
    }
    // G4a lift handle (LiftDescent): Feedback, empty = no subscription → byte-identical.
    if (!lift_handle_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            lift_handle_topic_, SubscriptionKind::Feedback,
            [this](std::string_view /*topic*/, MessagePtr p){
                if (!input_allowed(p->producer_id)) return;
                auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
                if (!pt || pt->values.size() < 2) return;
                lift_handle_front_ = pt->values[0]; lift_handle_rear_ = pt->values[1]; lift_handle_seen_ = true;
            }));
    }
    // The careful stepper's socket: Feedback, empty = no subscription -> byte-identical.
    if (!swing_target_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            swing_target_topic_, SubscriptionKind::Feedback,
            [this](std::string_view /*topic*/, MessagePtr p){
                if (!input_allowed(p->producer_id)) return;
                auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
                if (!pt || pt->values.size() < 2 * n_legs_) return;
                if (int(swing_lift_mult_.size()) != n_legs_) { swing_lift_mult_.assign(size_t(n_legs_), 1.0f); swing_reach_m_.assign(size_t(n_legs_), 0.0f); swing_reach_held_.assign(size_t(n_legs_), 0.0f); }
                for (int i = 0; i < n_legs_; ++i) { swing_lift_mult_[size_t(i)] = pt->values[2 * i]; swing_reach_m_[size_t(i)] = pt->values[2 * i + 1]; }
                swing_target_seen_ = true;
            }));
    }
    // The pose socket (2026-11-08): Feedback, empty = no subscription -> byte-identical.
    if (!pose_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            pose_topic_, SubscriptionKind::Feedback,
            [this](std::string_view /*topic*/, MessagePtr p){
                if (!input_allowed(p->producer_id)) return;
                auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
                if (!pt || pt->values.size() < 1 + n_legs_ * motor_dim_) return;
                pose_engage_ = std::clamp(pt->values[0], 0.0f, 1.0f);
                pose_u_.assign(pt->values.data() + 1, pt->values.data() + 1 + n_legs_ * motor_dim_);
                pose_seen_ = true;
            }));
    }
    // The stance depth handle (2026-11-08): Feedback, empty = no subscription -> byte-identical.
    if (!stance_depth_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            stance_depth_topic_, SubscriptionKind::Feedback,
            [this](std::string_view /*topic*/, MessagePtr p){
                if (!input_allowed(p->producer_id)) return;
                auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
                if (!pt || pt->values.size() < 2 * n_legs_) return;
                if (int(stance_depth_m_.size()) != n_legs_) { stance_depth_m_.assign(size_t(n_legs_), 0.0f); stance_depth_w_.assign(size_t(n_legs_), 0.0f); stance_depth_u_.assign(size_t(n_legs_), 0.0f); }
                for (int i = 0; i < n_legs_; ++i) { stance_depth_m_[size_t(i)] = pt->values[2 * i]; stance_depth_w_[size_t(i)] = std::max(0.0f, pt->values[2 * i + 1]); }
                stance_depth_seen_ = true;
            }));
    }
    // PLAN-objective socket (PART III lever b) — the planner's band-gated posture
    // prediction, same Feedback semantics.  Empty list = no subscription → byte-identical.
    for (int leg = 0; leg < int(plan_topics_.size()) && leg < n_legs_; ++leg) {
        if (plan_topics_[leg].empty()) continue;
        sub_ids_.push_back(bus_->subscribe(
            plan_topics_[leg], SubscriptionKind::Feedback,
            [this, leg](std::string_view /*topic*/, MessagePtr p){ handle_plan(leg, p); }));
    }
    // Velocity objective socket (L-1b, the propulsive push) — optional per-leg soft velocity
    // targets, same Feedback semantics.  Empty list = no subscription → Cvel never trains.
    for (int leg = 0; leg < int(velocity_objective_topics_.size()) && leg < n_legs_; ++leg) {
        if (velocity_objective_topics_[leg].empty()) continue;
        sub_ids_.push_back(bus_->subscribe(
            velocity_objective_topics_[leg], SubscriptionKind::Feedback,
            [this, leg](std::string_view /*topic*/, MessagePtr p){ handle_objective_vel(leg, p); }));
    }
    // R1 regime socket: one body-level RealityToken stream keys the model banks.
    // Direct (not Feedback): the token for THIS tick's state should gate THIS
    // tick's learning where available; a one-tick lag only shifts the boundary
    // sample, which is dropped at switches anyway.
    if (!regime_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(
            regime_topic_, SubscriptionKind::Direct,
            [this](std::string_view /*topic*/, MessagePtr p){
                if (!input_allowed(p->producer_id)) return;
                if (auto rt = std::dynamic_pointer_cast<const RealityToken>(p))
                    regime_winner_ = rt->winner_id;
            }));
    }
    // Coherent-scaffold phase (L-1b): an optional global CPG phase (rhythm.cpg.body,
    // ProprioToken [cos φ, sin φ]) to drive the per-joint rhythm from — a CLEAN entrained phase,
    // so all joints lock to ONE frequency (intra-leg coherence) vs the noisy proprio L.phase.
    if (!intent_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(intent_topic_, SubscriptionKind::Direct,
            [this](std::string_view, MessagePtr p){ handle_intent(p); }));
    }
        if (!goal_bearing_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(goal_bearing_topic_, SubscriptionKind::Direct,
            [this](std::string_view, MessagePtr p){ handle_goal_bearing(p); }));
    }
    if (!speed_topic_.empty()) {
        sub_ids_.push_back(bus_->subscribe(speed_topic_, SubscriptionKind::Direct,
            [this](std::string_view, MessagePtr p){ handle_speed(p); }));
    }
    if (!cpg_phase_topic_.empty())
        sub_ids_.push_back(bus_->subscribe(
            cpg_phase_topic_, SubscriptionKind::Direct,
            [this](std::string_view, MessagePtr p){ handle_cpg_phase(p); }));
}

// The body's own measured gait rhythm (BodyRhythmTracker: [cos, sin, omega rad/tick]).
// Only omega is used here, to express the homeostat LEAK as a number of STRIDE CYCLES
// rather than a tuned tick constant — the leak rate then tracks whatever frequency the body
// actually settles at (CLAUDE.md §5.5: adapt it from the system's own dynamics).  Note the
// CPG's own token is resize(2) and carries no omega, which is why this is a separate input.
void MotorEPMv2::handle_rhythm(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto p = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!p || p->values.size() < 3) return;
    body_omega_ = p->values[2];
}

void MotorEPMv2::handle_cpg_phase(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto p = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!p || p->values.size() < 2) return;
    cpg_phase_ = std::atan2(p->values[1], p->values[0]);
    cpg_seen_  = true;
}

void MotorEPMv2::handle_event(std::string_view topic, MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto e = std::dynamic_pointer_cast<const EnvEvent>(payload);
    if (!e) return;
    std::string name(topic.substr(std::string(topics::kEventsPrefix).size()));
    // A catastrophic fall (miss) or a teleport/respawn (reset) both break the
    // upright bout → reset-mask: restart ticks-since-reset and count the disruption.
    if (name == "miss" || name == "reset") {
        ++reset_count_;
        ticks_since_reset_   = 0;
        reset_hit_this_tick_ = true;
        heading_bearing_ = 0.0f;   // respawn = new bearing origin (dead-reckoning restart)
        for (auto& o : level_off_) o = 0.0f;   // respawn = the terrain-written rest pose is void
        for (auto& o : reach_e_) o = 0.0f;     // respawn = the stance reach starts unextended (its wind-up, 2026-10-20)
        for (auto& o : sc_off_) o = 0.0f;
        for (auto& o : lift_scale_) o = 1.0f;
        for (auto& o : sc_ema_) o = 0.0f;
        // respawn = fresh stall clock (don't count the post-reset settle as "stuck")
        stuck_ticks_ = 0; stuck_boost_ = 0.0f; fwd_progress_ema_ = 0.0f;
        // respawn = fresh commit clock + cold flow EMAs (levers C/D)
        commit_ticks_ = 0; commit_boost_ = 0.0f;
        flow_ema_ = 0.0f; flow_vol_ema_ = 0.0f;
        // respawn = the step clock must RE-ANCHOR.  A teleport is a discontinuity in the
        // body's contact history: without this the leg keeps `step_locked` with
        // `last_td_tick` pointing at a touchdown from BEFORE the respawn, so the stroke
        // drives off a stale phase all through the post-reset settle.  Exactly the shape
        // the ledger already records once ("MotorEPM's leg-phase/EMA survived
        // fall+respawn -> any trend across a reset was fake").  Dropping to unlocked
        // returns the stroke to L.phase until two real touchdowns are seen again, which
        // is the same safe fallback a cold start takes.
        for (auto& L : legs_) {
            L.last_td_tick = -1; L.td_count = 0; L.td_run = 0; L.td_cand_tick = -1;
            L.step_locked  = false; L.td_contact = true;
            L.step_phase   = 0.0f;  L.step_omega = 0.0f;
            // step_per_ema is DELIBERATELY kept: the body's stride period is a property
            // of the morphology and gait, not of the episode, so re-measuring it from
            // scratch after every stumble would throw away good information.
            //
            // THE MODEL PAIRING MUST ALSO BREAK (2026-08-31).  A reset is a
            // discontinuity in the body's state; with have_prev kept, the first
            // model update after it regresses the PRE-disruption command against
            // the POST-disruption state — one giant-ξ poison sample per episode,
            // which on the duck harness (~40 rescues/min) outweighed every honest
            // sample and kept A(lean,·) sign-scrambled against the empirically
            // probed authority in every arm measured.  The ledger already records
            // this bug's phase-clock sibling ("any trend across a reset was
            // fake"); this is the same fake, one level deeper.
            if (reset_breaks_pairing_ > 0.0) {
                L.have_prev = false;
                if (L.ytrace.size() > 0) L.ytrace.setZero();
                L.prev_prev_y.setZero();   // DEP's Δy pairing straddles the gap too
                L.pulse_motor = -1;        // a pulse window straddling the reset is garbage
                L.pulse_sign  = 0.0f;      // (measured: the leg whose pulses topple more
                                           // wrote scrambled columns until invalidated)
                // The COMPLETED d+ half of a pair is kept: with identification
                // episodes the harness settles between windows, so both halves
                // start still and stay comparable — clearing it here left every
                // pair half-finished and A at its init (measured: all ~0.01).
            }
        }
    }
}

void MotorEPMv2::handle_objective(int leg, MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const PredictionToken>(payload);
    if (!pt || leg < 0 || leg >= n_legs_) return;
    obj_target_[leg] = pt->predicted_latent;                    // motor_dim target positions
    obj_weight_[leg] = std::clamp(pt->confidence, 0.0f, 1.0f);  // w ∈ [0,1]
    obj_seen_[leg]   = 1;
}

void MotorEPMv2::handle_plan(int leg, MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const PredictionToken>(payload);
    if (!pt || leg < 0 || leg >= n_legs_) return;
    // predicted_latent = [motor_dim targets | motor_dim per-joint weights]:
    // the weights carry the planner's earned authority-band gate per joint.
    const int m = motor_dim_;
    if (pt->predicted_latent.size() < 2 * m) return;
    plan_target_[leg] = pt->predicted_latent.head(m);
    plan_w_[leg]      = pt->predicted_latent.segment(m, m).cwiseMax(0.0f).cwiseMin(1.0f);
    plan_seen_[leg]   = 1;
}

void MotorEPMv2::handle_objective_vel(int leg, MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const PredictionToken>(payload);
    if (!pt || leg < 0 || leg >= n_legs_) return;
    obj_vel_target_[leg] = pt->predicted_latent;                    // motor_dim target velocities
    obj_vel_weight_[leg] = std::clamp(pt->confidence, 0.0f, 1.0f);  // w ∈ [0,1]
    obj_vel_seen_[leg]   = 1;
}

// Uprightness straight from the body's dedicated `upright` topic (basis.y.y): +1 upright,
// 0 on its side, −1 inverted.  Accelerometer-derivable, so legal.
//
// This exists because deriving it from `tilt` DOES NOT WORK headless: the body's
// publish_tilt @export defaults FALSE, so the tilt topic never arrives and upright_ sat at
// its 1.0 init — the homeostat gate was silently DEAD CODE, verified by amp_gain winding
// identically with the gate on and off.  The `upright` topic is published unconditionally.
void MotorEPMv2::handle_upright(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    upright_ = pt->values[0];
    have_upright_ = true;
}

// Belly clearance in metres, unclipped (reality.proprio.belly_m: the value both hosts feed ground_clearance()
// before normalising).  The robot publishes it only on a valid ToF read, so the tick of the last one is kept.
void MotorEPMv2::handle_belly(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    belly_m_ = pt->values[0];
    const float a = 1.0f / float(std::max(1.0, tuck_learn_tau_));
    belly_ema_ = belly_seen_ ? belly_ema_ + a * (belly_m_ - belly_ema_) : belly_m_;
    belly_seen_ = true;
    belly_tick_ = tuck_tick_;
}

void MotorEPMv2::handle_tilt(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 4) return;
    tilt_pitch_ = pt->values[0];   // sin(pitch) — signed fore-aft tilt
    tilt_roll_  = pt->values[2];   // sin(roll)  — signed left-right tilt
    tilt_seen_  = true;
    if (stroke_level_ref_tau_ > 0.0) {
        const float a = 1.0f / float(stroke_level_ref_tau_);
        tilt_p_ref_ += a * (tilt_pitch_ - tilt_p_ref_);
        tilt_r_ref_ += a * (tilt_roll_  - tilt_r_ref_);
    }
    // The cos components were RECEIVED and DISCARDED, which left this module unable to
    // distinguish upright from inverted at all — sin(180°) == sin(0°) == 0.  Their product
    // is ~basis.y.y: +1 upright, 0 on its side, −1 on its back.  Accelerometer-derived, so
    // legal.  Needed by the homeostat upright gate below.
    if (!have_upright_) upright_ = pt->values[1] * pt->values[3];  // fallback only
}

void MotorEPMv2::handle_imu(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 4) return;
    fwd_v_    = pt->values[2];     // forward velocity (controllability/thrust signal)
    yaw_rate_ = pt->values[3];     // signed yaw rate (ang_v / π, clamped)
    yaw_rate_ema_ = (1.0f - kYawRateEmaAlpha) * yaw_rate_ema_ + kYawRateEmaAlpha * yaw_rate_;  // heading-hold
    // Dead-reckoned bearing (bearing-hold): integrate our own yaw rate → heading relative
    // to spawn.  Compliant (a real gyro does this); clamped so a wild spin can't explode
    // the correction term.  Zeroed on respawn in handle_event (new spawn = new origin).
    heading_bearing_ = std::clamp(heading_bearing_ + yaw_rate_ * kBearingIntegDt,
                                  -kBearingClamp, kBearingClamp);
}

// L1 nav setpoint.  An EGOCENTRIC unit vector [vx, vy] (vy = forward) from the nav layer.
// Motor intent from the higher loop: [v_forward*, yaw_rate*].
void MotorEPMv2::handle_intent(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 2) return;
    intent_v_ = pt->values[0];
    intent_w_ = pt->values[1];
    intent_seen_ = true;
    ++intent_msgs_;
}

void MotorEPMv2::handle_goal_bearing(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 2) return;
    gb_x_ = pt->values[0];
    gb_y_ = pt->values[1];
    gb_seen_ = true;
    ++gb_msgs_;
    // The loop owns the heading now; the hold re-anchors to the body's current heading so a
    // later silence holds THIS heading, not the spawn's.  Off by default (see the param).
    if (goal_bearing_rezero_hold_ > 0.0) heading_bearing_ = 0.0f;
}

void MotorEPMv2::handle_speed(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    speed_cmd_  = std::clamp(pt->values[0], -1.0f, 1.0f);
    speed_seen_ = true;
    ++speed_msgs_;
}

void MotorEPMv2::handle_nav(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 2) return;
    tc_x_ = pt->values[0];
    tc_y_ = pt->values[1];
}

void MotorEPMv2::handle_cog_steer(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto a = std::dynamic_pointer_cast<const ActionOut>(payload);
    if (!a) return;
    cog_steer_ = std::clamp(a->accel / 4.0f, -1.0f, 1.0f);   // normalize accel∈[-4,4] → [-1,1]
    ++cog_steer_msgs_;
}

void MotorEPMv2::handle_cog_thrust(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto a = std::dynamic_pointer_cast<const ActionOut>(payload);
    if (!a) return;
    cog_thrust_ = std::clamp(a->accel / 4.0f, -1.0f, 1.0f);   // normalize accel∈[-4,4] → [-1,1]
    ++cog_thrust_msgs_;
}

void MotorEPMv2::handle_boredom(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto g = std::dynamic_pointer_cast<const ReflexGate>(payload);
    if (!g) return;
    boredom_ = g->active ? std::clamp(g->value, 0.0f, 1.0f) : 0.0f;
    // Boredom-DURATION integrator (do-more-until-something-happens): count how long
    // the loop has stayed frozen.  Reset the instant boredom relaxes (escaped / the
    // world started changing) so it self-terminates — not a runaway.  Tracked here
    // (not in the gated escape block) so it resets reliably even when boredom→0.
    if (boredom_ > 0.5f) ++boredom_streak_;
    else                 boredom_streak_ = 0;
}

void MotorEPMv2::handle_interest(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto g = std::dynamic_pointer_cast<const ReflexGate>(payload);
    if (!g) return;
    interest_ = g->active ? std::clamp(g->value, 0.0f, 1.0f) : 0.0f;
}

void MotorEPMv2::handle_hunger(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    hunger_ = std::clamp(pt->values[0], 0.0f, 1.0f);   // 1-energy: 0 sated → 1 starving
}

void MotorEPMv2::handle_height(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    chassis_h_ = pt->values[0];
    // Spike-robust smoothing, then track the tallest height ever reached as the
    // self-discovered ceiling the homeostat defends a fraction (height_k) of.
    if (!chassis_h_seen_) { chassis_h_ema_ = chassis_h_; chassis_h_seen_ = true; }
    else chassis_h_ema_ = (1.0f - kHeightEmaAlpha) * chassis_h_ema_
                        + kHeightEmaAlpha * chassis_h_;
    if (chassis_h_ema_ > chassis_h_max_) chassis_h_max_ = chassis_h_ema_;
}

void MotorEPMv2::handle_distress(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    distress_ = pt->values[0];
}

void MotorEPMv2::handle_lateral(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    lateral_v_ = pt->values[0];   // signed sideways-slip velocity (+ = body-right)
}

// PART IV gain socket.  The handler only stashes; application happens at the top
// of tick() so a landed vector never splits a tick (and stays deterministic if
// scheduler levels ever go parallel).
void MotorEPMv2::handle_gain_vector(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto gv = std::dynamic_pointer_cast<const GainVector>(payload);
    if (!gv || gv->keys.size() != gv->values.size()) return;
    std::lock_guard<std::mutex> lk(pending_gains_mu_);
    for (size_t i = 0; i < gv->keys.size(); ++i)
        pending_gains_.emplace_back(gv->keys[i], gv->values[i]);
}

void MotorEPMv2::apply_pending_gains() {
    std::vector<std::pair<std::string, double>> batch;
    {
        std::lock_guard<std::mutex> lk(pending_gains_mu_);
        if (pending_gains_.empty()) return;
        batch.swap(pending_gains_);
    }
    for (auto const& kv : batch)
        on_param_change(kv.first, ParamValue{kv.second});
    // Read back: the on_param_change chain has no terminal else — an unknown key
    // is silently ignored — so landing is proven by current_params(), never
    // assumed (§3.2: a gate has shipped as silent dead code here before).
    ParamMap now = current_params();
    for (auto const& kv : batch) {
        auto it = now.find(kv.first);
        double const* landed =
            (it == now.end()) ? nullptr : std::get_if<double>(&it->second);
        if (landed && *landed == kv.second) {
            ++gains_applied_;
            applied_gains_[kv.first] = kv.second;
        } else {
            ++gains_rejected_;
        }
    }
}

void MotorEPMv2::handle_feet(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt) return;
    int k = std::min<int>(int(pt->values.size()), n_legs_);
    if (int(foot_y_.size()) != n_legs_) foot_y_.assign(n_legs_, 0.0f);
    for (int i = 0; i < k; ++i) foot_y_[i] = float(pt->values[i]);
}

// TRUE per-leg ground contact (`reality.proprio.foot_contact`) — the physics touch flag,
// which is also the sensor a REAL picrawler has (a foot switch).  It was already being
// published every tick and simply was not wired here: MotorEPM instead INFERRED contact
// from foot HEIGHT relative to that foot's own moving average, which measured 40.3 %
// "swinging" while the feet were genuinely down 99.3 % of the time.  Every consumer of
// in_swing_ (stance_lift, all the Cruse rules) was gating on that error.
// CURRENT GATE input: the servo-branch current (A).  A ProprioToken on both sides.
void MotorEPMv2::handle_current(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    current_a_ = std::max(0.0f, pt->values[0]);
    if (!current_seen_) current_ema_ = current_a_;
    current_ema_ += 0.2f * (current_a_ - current_ema_);     // ~5 ticks
    current_seen_ = true;
}

// STALL GATE input: StuckSense's score.
void MotorEPMv2::handle_stuck(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 1) return;
    stuck_score_ = std::clamp(pt->values[0], 0.0f, 1.0f);
    const float src = (stuck_gate_src_ > 0.5)
                    ? std::clamp(pt->values.size() > 4 ? pt->values[4] : pt->values[1], 0.0f, 1.0f)
                    : stuck_score_;
    if (stuck_gate_tau_ > 0.0) stuck_gate_in_ += (1.0f / float(stuck_gate_tau_)) * (src - stuck_gate_in_);
    else                       stuck_gate_in_  = src;
    stuck_seen_  = true;
}

// LEG-PHASE SOCKET: one token per leg from the module that owns the load-held phase.
void MotorEPMv2::handle_leg_phase(int leg, MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() < 3 || leg < 0 || leg >= int(ext_seen_.size())) return;
    ext_cos_[size_t(leg)]   = pt->values[0];
    ext_sin_[size_t(leg)]   = pt->values[1];
    ext_swing_[size_t(leg)] = pt->values[2];
    ext_load_[size_t(leg)]  = pt->values.size() > 3 ? pt->values[3] : 0.0f;
    ext_seen_[size_t(leg)]  = 1;
}

void MotorEPMv2::handle_contact(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt) return;
    int k = std::min<int>(int(pt->values.size()), n_legs_);
    if (int(foot_contact_.size()) != n_legs_) foot_contact_.assign(n_legs_, 1.0f);
    for (int i = 0; i < k; ++i) foot_contact_[i] = float(pt->values[i]);
    have_contact_ = true;
}

// Per-servo LOAD (`reality.proprio.joint_torque`).  12 floats, joint-major:
// hip1[FL,FR,RL,RR], hip2[FL,FR,RL,RR], knee[FL,FR,RL,RR], each normalized to
// MAX_SERVO_TORQUE and one tick delayed (the body's motor block runs after perception).
// This is the load observation the Cruse/Walknet rules never had — on hardware it is
// servo current sensing, so it is legal under the Markov-blanket rule.
void MotorEPMv2::handle_torque(MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt) return;
    const int need = n_legs_ * motor_dim_;
    if (int(joint_torque_.size()) != need) joint_torque_.assign(need, 0.0f);
    int k = std::min<int>(int(pt->values.size()), need);
    for (int i = 0; i < k; ++i) joint_torque_[i] = float(pt->values[i]);
    have_torque_ = true;
}

// Total |load| on one leg, from the joint-major torque vector.  Sums all three servos:
// hip2 and knee carry the vertical load, hip1 the fore-aft reaction, and a leg bearing
// weight loads all of them relative to one waving in the air.
float MotorEPMv2::leg_load(int leg) const {
    if (!have_torque_ || int(joint_torque_.size()) != n_legs_ * motor_dim_) return 0.0f;
    float s = 0.0f;
    for (int j = 0; j < motor_dim_; ++j) s += std::fabs(joint_torque_[j * n_legs_ + leg]);
    return s;
}

// ---------------------------------------------------------------------------
// STROKE-TO-STEP LOCK — the per-leg touchdown-referenced step clock.
//
//   phi = 2*pi * (tick - last_touchdown) / EMA(inter-touchdown interval),  wrapped
//
// phi = 0 AT touchdown, so `stroke_phase` selects where in the STEP the push lands
// rather than where in the knee's own faster flexion cycle it lands.  Ported from
// SynergyTimer.cpp:305-313, which has run this clock for a long time; that module is not
// in the picrawler graph, so the algorithm moves and the module does not.
//
// Three properties the header argues for, made explicit here:
//   * NOT SELF-EXCITED.  The stroke reaches this reference only through the world (the
//     foot leaves the ground and comes back).  `phase_joint=0` failed because the stroke
//     drove the same joint an atan2 read its phase from — an algebraic loop closed inside
//     one tick.  This one is closed by physics, which is the loop a walker actually has.
//   * IT FREE-RUNS, IT DOES NOT STALL.  Between touchdowns phi extrapolates on the
//     measured period, so a leg mid-swing has a well-defined phase.  A leg that stops
//     stepping keeps advancing rather than freezing at whatever phase it died on —
//     freezing would silently convert the stroke into a DC bias, which is the refuted
//     "blind knee bias kills the gait" shape.
//   * IT FAILS BACK, NOT OPEN.  Before two touchdowns are seen (`step_locked`) the stroke
//     keeps using the legacy L.phase, so warmup and any non-stepping leg are unchanged.
//
// DEBOUNCE: a touchdown counts only after `step_phase_debounce` consecutive ticks of the
// new contact state.  Contact is a physics touch flag and can flicker on impact; a
// bounce would otherwise reset phi twice per step and reintroduce exactly the chatter
// that makes the incumbent foot-height detector unusable (12-15 ticks against a 26-30
// tick step).  The interval is then clamped to [step_period_min, step_period_max] before
// it enters the EMA, so one anomalous stride cannot drag the period estimate.
// ---------------------------------------------------------------------------
void MotorEPMv2::update_step_phase(uint64_t tick_id) {
    if (int(legs_.size()) != n_legs_) return;
    const int m = motor_dim_;
    // Source 2 needs a per-leg load mean to threshold against; source 1 needs nothing.
    const bool src_load = (stroke_phase_src_ >= 1.5);
    if (src_load && int(step_load_ema_.size()) != n_legs_) step_load_ema_.assign(n_legs_, 0.0f);
    const bool have_con = have_contact_ && int(foot_contact_.size()) == n_legs_;
    const bool have_tq  = have_torque_  && int(joint_torque_.size()) == n_legs_ * m;
    const int  debounce = std::max(1, int(step_phase_debounce_));

    int   locked_n = 0;
    float per_sum  = 0.0f; int per_n = 0;
    for (int i = 0; i < n_legs_; ++i) {
        Leg& L = legs_[i];
        if (!L.initialized) continue;

        // ---- is this foot down, by the selected source?
        bool td_now = false;                 // an accepted touchdown landed THIS tick
        bool con_now;
        if (src_load) {
            // Touchdown = hip1 |torque| rising through its own slow mean.  hip1 is the
            // joint the ledger's measurement picked (stance/swing ratio 1.368 vs 1.124
            // hip2 / 1.011 knee) — its torque is the ground reaction to the sweep itself.
            // NOTE the measured ceiling on this source: tq_agree is 0.540 against a 0.5
            // chance line, so this detector is RIGHT ABOUT HALF THE TIME.  It exists
            // because it is buildable on the real robot (servo current sensing) where a
            // foot switch is not; it is not expected to match source 1.
            if (!have_tq) continue;
            const float ld = std::fabs(joint_torque_[0 * n_legs_ + i]);   // hip1, joint-major
            con_now = (ld > step_load_ema_[i]);
            step_load_ema_[i] = (1.0f - kStrokeLoadAlpha) * step_load_ema_[i]
                              + kStrokeLoadAlpha * ld;
        } else {
            if (!have_con) continue;
            con_now = (foot_contact_[i] > 0.5f);
        }

        // ---- REFRACTORY debounce: trigger on the RAW rising edge, then ignore further
        // edges for `debounce` ticks.
        //
        // The first version confirmed an edge by requiring N consecutive differing ticks
        // before accepting it.  That is a delay-AND-MERGE filter, and it biased the period
        // estimate badly: contacts shorter than N were swallowed entirely, so the accepted
        // touchdowns were a SUBSET of the real ones and the measured interval read long.
        // Measured: `step_period` 23.6 against a raw contact period of 19.1 — a 24 %
        // frequency error, which no phase pull can close (the loop-gain sweep confirmed it:
        // td_plv stayed at 0.04-0.10 from gain 0.1 to 0.7 while the true phase error sat
        // flat at ~1.55 rad).
        //
        // A refractory window fixes both faults at once: the ANCHOR is the raw edge, so
        // touchdown timing is unbiased, and re-triggers within the window are dropped, so
        // contact bounce still cannot reset the phase twice per step.  This is the standard
        // shape for debouncing a real switch, and it is the shape a foot switch on the
        // physical robot would need.
        // CANDIDATE -> CONFIRM -> BACK-DATE.  Three properties are needed at once and the
        // first two versions each had only one:
        //   * reject a BRIEF spurious touch (a foot brushing something mid-swing must not
        //     count as a footfall) -- the confirm-N-ticks version did this;
        //   * do not BIAS the touchdown time, since that time is the phase anchor -- the
        //     refractory version did this;
        //   * never MERGE two real footfalls into one, which is what silently corrupted the
        //     frequency estimate: confirm-N flipped its state only after N consecutive
        //     ticks, so a contact shorter than N was swallowed whole AND the next rising
        //     edge was no longer seen as rising. Accepted touchdowns became a subset of the
        //     real ones and the measured period read long -- 23.6 ticks against a raw
        //     contact period of 19.1, a 24 % frequency error that no phase pull can close
        //     (measured: td_plv stuck at 0.04-0.10 across loop gains 0.1..0.7).
        //
        // The fix keeps `td_contact` tracking RAW contact, so every real rising edge starts
        // a candidate; the candidate is only ACCEPTED after `debounce` ticks of sustained
        // contact, and is then timed at the edge that started it.  Brief touches are
        // dropped, timing is exact, and nothing is ever merged.
        const bool rising = (con_now && !L.td_contact);
        L.td_contact = con_now;
        if (rising && L.td_cand_tick < 0) {              // start a candidate footfall
            L.td_cand_tick = int64_t(tick_id);
            L.td_run = 0;
        } else if (L.td_cand_tick >= 0 && !con_now) {    // contact broke before confirming
            L.td_cand_tick = -1;                         // -> it was a brush, not a footfall
            L.td_run = 0;
        }
        {
            if (L.td_cand_tick >= 0 && con_now && ++L.td_run >= debounce) {
                const int64_t td_tick = L.td_cand_tick;  // BACK-DATE to the raw edge
                L.td_cand_tick = -1;
                L.td_run = 0;
                if (L.last_td_tick >= 0) {
                    float d = float(td_tick - L.last_td_tick);
                    d = std::clamp(d, float(step_period_min_), float(step_period_max_));
                    // P4 arm 3b (coord_cv_weight): interval-regularity deviation for the
                    // coordination fitness — |d − running period| / running period, per
                    // accepted (debounced) interval, back half of the probe window only.
                    // Uses the leg's own habitual period as the reference: egocentric,
                    // intrinsic, and sample-efficient where a within-window CV (≈4
                    // intervals) would be noise.
                    if (coord_cv_weight_ > 0.0 && L.step_per_ema > 1.0f
                        && coord_probe_counter_ > coord_probe_ticks_ / 2) {
                        ccv_dev_sum_ += std::fabs(d - L.step_per_ema) / L.step_per_ema;
                        ++ccv_dev_n_;
                    }
                    L.step_per_ema = (L.step_per_ema <= 0.0f)
                                   ? d
                                   : (1.0f - float(step_period_alpha_)) * L.step_per_ema
                                     + float(step_period_alpha_) * d;
                    if (L.td_count < 1000000) ++L.td_count;
                }
                L.last_td_tick = td_tick;
                if (L.td_count < 1) L.td_count = 1;      // first touchdown: no interval yet
                td_now = true;
            }
        }

        // ---- P4 arm 2: touchdown-consistency pull on the SHARED phase (phase_td_pull).
        // At each accepted touchdown, nudge this leg's phase OFFSET (applied to L.phase
        // in the pre-pass, so stroke/Kuramoto/amp/fitness all rotate together) toward the
        // leg's own running-mean touchdown phase.  Self-consistency, no imposed target;
        // the circular-EMA ref must accumulate meaning (R ≥ kTdRefMinR) before any pull.
        if (td_now && phase_td_pull_ > 0.0 && i < 8) {
            const float phi = L.phase;                    // already includes td_off_ this tick
            const float rc  = td_ref_cos_[i], rs = td_ref_sin_[i];
            const float R   = std::sqrt(rc * rc + rs * rs);
            if (R >= kTdRefMinR) {
                float err = std::atan2(rs, rc) - phi;
                while (err >  float(M_PI)) err -= 2.0f * float(M_PI);
                while (err < -float(M_PI)) err += 2.0f * float(M_PI);
                td_off_[i] += float(phase_td_pull_) * err;
                while (td_off_[i] >  float(M_PI)) td_off_[i] -= 2.0f * float(M_PI);
                while (td_off_[i] < -float(M_PI)) td_off_[i] += 2.0f * float(M_PI);
                ++td_pull_events_;
            }
            td_ref_cos_[i] = (1.0f - kTdRefAlpha) * rc + kTdRefAlpha * std::cos(phi);
            td_ref_sin_[i] = (1.0f - kTdRefAlpha) * rs + kTdRefAlpha * std::sin(phi);
        }

        // ---- advance.  Locked once an interval has been measured at least twice, i.e.
        // the period estimate is a real measurement rather than one sample.
        const bool was_locked = L.step_locked;
        L.step_locked = (L.td_count >= 2 && L.step_per_ema > 0.0f && L.last_td_tick >= 0);
        if (was_locked != L.step_locked) ++step_lock_flips_;
        if (L.step_locked) {
            // A PHASE-LOCKED LOOP, NOT A RESET — and the difference is the whole lever.
            //
            // The first build of this snapped `step_phase = 0` at every touchdown.  It
            // collapsed the gait: the body convulsed in place, inverted repeatedly, and
            // netted -0.16 m (against a 4.58 m baseline).  TWO mechanisms, both traceable
            // to the snap:
            //   * POSITIVE FEEDBACK.  The stroke can CAUSE touchdowns, and a touchdown
            //     reset the phase to the point of maximum push -- so a push bounced the
            //     foot, the bounce re-triggered the reset, and the period EMA ran down to
            //     its rail.  Closing the loop "through the world" is only safe when the
            //     stroke cannot trigger the phase-setting EVENT; here it could.
            //   * A COMMAND DISCONTINUITY.  `sin(phi + stroke_phase)` is a continuous
            //     motor command, so snapping phi steps the command every time a foot
            //     lands off-schedule -- and off-schedule is exactly what an unlocked gait
            //     does.  Irregular footfall then injected impulses, which made footfall
            //     more irregular.
            //
            // BodyRhythmTracker already solved this, and its header says so: "PHASE is a
            // pure integrator phi += omega, SOFTLY PULLED to the reference at each
            // up-crossing.  Feed-forward frequency + feedback phase lock."  That module's
            // clock DRIVES the CPG; SynergyTimer's clock (which this was ported from, and
            // which does snap) only INDEXES a discrete phase bin, where a snap is
            // harmless.  The generalizable rule: a phase that DRIVES a continuous command
            // needs a soft pull; a phase that is merely READ can take a reset.
            //
            // step_phase_lock = 1.0 reproduces the hard snap exactly, so the refuted
            // form stays reachable and its measurement reproducible.
            float omega_target = kTwoPi / L.step_per_ema;
            const float w_hi = kTwoPi / std::max(2.0f, float(step_period_min_));
            const float w_lo = kTwoPi / std::max(2.0f, float(step_period_max_));
            omega_target = std::clamp(omega_target, w_lo, w_hi);
            L.step_omega = (L.step_omega <= 0.0f)
                         ? omega_target
                         : L.step_omega + kStepOmegaLp * (omega_target - L.step_omega);
            L.step_omega = std::clamp(L.step_omega, w_lo, w_hi);
            L.step_phase += L.step_omega;                     // integrate: smooth by construction
            if (td_now) {                                     // proportional pull toward phi_ref = 0
                const float err = (L.step_phase > kTwoPi * 0.5f)
                                ? (kTwoPi - L.step_phase) : (-L.step_phase);
                L.step_phase += float(step_phase_lock_) * err;
            }
            L.step_phase = std::fmod(L.step_phase, kTwoPi);
            if (L.step_phase < 0.0f) L.step_phase += kTwoPi;
            ++locked_n;
            per_sum += L.step_per_ema; ++per_n;
            // Phase error at touchdown, averaged: how far off phi=0 the foot is landing.
            // This is the honest lock-quality read, and unlike td_plv it does NOT become
            // tautological, because the pull is partial -- a perfectly entrained clock
            // drives it to 0, a fighting one does not.
            if (td_now) {
                const float e = (L.step_phase > kTwoPi * 0.5f)
                              ? (kTwoPi - L.step_phase) : L.step_phase;
                step_td_err_acc_ += double(std::fabs(e)); ++step_td_err_n_;
            }
        }
    }
    step_lock_frac_   = n_legs_ ? float(locked_n) / float(n_legs_) : 0.0f;
    step_period_mean_ = per_n   ? per_sum / float(per_n)           : 0.0f;
}

// Per-tick footfall raster for the live inspector.  Pure observation — see the header for
// why this is a ring shipped whole rather than accumulated client-side (DiagPublisher
// throttles to ~30 Hz against a ~52 tick/s brain, which would alias at exactly the
// touchdown edges the picture exists to show).
void MotorEPMv2::update_gait_raster() {
    if (int(raster_.size()) != kRasterLen) {
        raster_.assign(kRasterLen, 0);
        raster_head_ = 0; raster_n_ = 0;
    }
    const int nl = std::min(n_legs_, 4);
    uint16_t w = 0;
    for (int i = 0; i < nl; ++i) {
        Leg const& L = legs_[i];
        if (have_contact_ && int(foot_contact_.size()) == n_legs_ && foot_contact_[i] > 0.5f)
            w |= uint16_t(1u << i);
        // The stroke's sign AS COMMANDED, built exactly as the stroke site builds it —
        // including which phase reference is actually live, so the picture tracks the
        // lever instead of a fixed assumption about it.
        if (L.initialized) {
            const float ph  = (stroke_phase_src_ > 0.0 && L.step_locked) ? L.step_phase : L.phase;
            const float sgn = (int(stroke_signs_.size()) == n_legs_) ? float(stroke_signs_[i]) : 1.0f;
            if (sgn * std::sin(ph + float(stroke_phase_)) > 0.0f)
                w |= uint16_t(1u << (4 + i));
        }
        if (int(in_swing_.size()) == n_legs_ && in_swing_[i])
            w |= uint16_t(1u << (8 + i));
    }
    raster_[raster_head_] = w;
    raster_head_ = (raster_head_ + 1) % kRasterLen;
    ++raster_n_;
}

// Per-leg PURCHASE gate for the power stroke.  See the header for why hip1 is the signal
// (measured: stance/swing load ratio 1.368 hip1 / 1.124 hip2 / 1.011 knee) and why the
// gate is mean-normalized rather than a plain attenuation.
//
//   share_i = load_i / mean_j(load_j)            ≈ 1 when the legs are evenly loaded
//   gate_i  = clamp(1 + g·(share_i − 1), …)      g = 0 ⇒ gate ≡ 1 ⇒ byte-identical
//
// g is an AMPLIFICATION of the load contrast, not a blend, because the raw contrast is
// only ~15 %: at g = 1 the gate would swing ±7 % and the lever could not be evaluated.
void MotorEPMv2::update_stroke_load_gate() {
    if (int(stroke_gate_.size()) != n_legs_) stroke_gate_.assign(n_legs_, 1.0f);
    if (int(stroke_load_ema_.size()) != n_legs_) stroke_load_ema_.assign(n_legs_, 0.0f);
    if (stroke_load_gain_ == 0.0 || !have_torque_
        || int(joint_torque_.size()) != n_legs_ * motor_dim_ || n_legs_ < 1) {
        std::fill(stroke_gate_.begin(), stroke_gate_.end(), 1.0f);
        stroke_gate_mean_ = 1.0f; stroke_gate_spread_ = 0.0f;
        return;
    }
    // hip1 is joint 0, and the torque vector is joint-major: τ[j * n_legs + leg].
    float sum = 0.0f;
    for (int i = 0; i < n_legs_; ++i) {
        const float ld = std::fabs(joint_torque_[0 * n_legs_ + i]);
        stroke_load_ema_[i] = (1.0f - kStrokeLoadAlpha) * stroke_load_ema_[i]
                            + kStrokeLoadAlpha * ld;
        sum += stroke_load_ema_[i];
    }
    const float mean = sum / float(n_legs_);
    if (!(mean > 1e-6f)) {              // no load anywhere (airborne / not yet settled)
        std::fill(stroke_gate_.begin(), stroke_gate_.end(), 1.0f);
        stroke_gate_mean_ = 1.0f; stroke_gate_spread_ = 0.0f;
        return;
    }
    float gsum = 0.0f, gmin = kStrokeGateMax, gmax = kStrokeGateMin;
    for (int i = 0; i < n_legs_; ++i) {
        const float share = stroke_load_ema_[i] / mean;
        const float g = std::clamp(1.0f + float(stroke_load_gain_) * (share - 1.0f),
                                   kStrokeGateMin, kStrokeGateMax);
        stroke_gate_[i] = g;
        gsum += g; gmin = std::min(gmin, g); gmax = std::max(gmax, g);
    }
    stroke_gate_mean_   = gsum / float(n_legs_);
    stroke_gate_spread_ = gmax - gmin;
}

// ---------------------------------------------------------------------------
// PHASE-0 GAIT-ALIGNMENT DIAGNOSTIC — measurement only, no command is touched.
//
// The hypothesis under test: the gait runs on TWO uncorrelated per-leg clocks.
//   * thrust  — the power stroke on hip1, `y[0] += amp·sin(L.phase + stroke_phase)`,
//               where L.phase is derived from the KNEE (`phase_joint` defaults to −1)
//   * support — the stance/swing gate, `foot_y > foot_y_ema`, the FOOT-HEIGHT cycle
// If those are unlocked, a leg pushes backward without regard to whether its foot is
// on the ground: half the power stroke spent in the air, half the return swing spent
// scrubbing.  That would explain the operator's "it is always stumbling" AND the
// ledger's standing unknown that flat speed is pinned across every timing lever tried
// — because every one of those levers adjusted phase BETWEEN legs while the relation
// between thrust and support WITHIN a leg stayed random.
//
// The headline is the phase-locking value at touchdown.  Accumulate e^{iθ} at each
// contact onset, θ = the stroke waveform's phase.  Uniformly-distributed touchdown
// phase ⇒ the vectors cancel ⇒ PLV → 0 ⇒ the clocks are unlocked.  A locked gait gives
// PLV → 1, and the mean angle then says whether `stroke_phase` is merely mis-offset.
// (Running sums rather than EMAs: this is a one-shot measurement and the run mean is
// what we want to read.  They are serialized so a restored clone reports the same.)
// ---------------------------------------------------------------------------
void MotorEPMv2::update_gait_align_diag(uint64_t tick_id) {
    if (int(legs_.size()) != n_legs_ || int(in_swing_.size()) != n_legs_) return;
    const int m = motor_dim_;
    auto ensure = [&](auto& v, auto fill){ if (int(v.size()) != n_legs_) v.assign(n_legs_, fill); };
    ensure(ga_tq_ema_,       0.0f);
    ensure(ga_hip1_ema_,     0.0f);
    ensure(ga_hip1_above_,   char(0));
    ensure(ga_knee_above_,   char(0));
    ensure(ga_prev_contact_, char(1));
    ensure(ga_prev_swing_,   char(0));
    ensure(ga_hip1_last_,    int64_t(-1));
    ensure(ga_knee_last_,    int64_t(-1));
    ensure(ga_foot_last_,    int64_t(-1));
    ensure(ga_con_last_,     int64_t(-1));
    ensure(ga_hip1_per_,     0.0f);
    ensure(ga_knee_per_,     0.0f);
    ensure(ga_foot_per_,     0.0f);
    ensure(ga_con_per_,      0.0f);
    ensure(ga_con_iv_sum_,   0.0);
    ensure(ga_con_iv_sq_,    0.0);
    ensure(ga_con_iv_n_,     int64_t(0));
    ensure(ga_bout_run_,     int32_t(0));
    ensure(ga_bout_state_,   char(1));
    ensure(ga_rs_iv_sum_,    0.0);
    ensure(ga_rs_iv_sq_,     0.0);
    ensure(ga_rs_iv_n_,      int64_t(0));
    ensure(ga_rs_last_,      int64_t(-1));

    const bool truth = have_contact_ && int(foot_contact_.size()) == n_legs_;
    // Yaw disturbance attributed to swinging: is the body being spun BY its own swing legs?
    // Split |yaw rate| by support state so the operator's "the extended rear leg sweeps
    // forward and spins the chassis" is a number, not only a UI impression.
    if (truth) {
        if (int(ga_yaw_leg_.size()) != n_legs_) {
            ga_yaw_leg_.assign(n_legs_, 0.0); ga_yaw_leg_n_.assign(n_legs_, 0);
        }
        if (int(ga_yawd_leg_.size()) != n_legs_) {
            ga_yawd_leg_.assign(n_legs_, 0.0); ga_yawd_leg_n_.assign(n_legs_, 0);
        }
        const double ay = std::fabs(double(yaw_rate_));
        // |Δyaw rate| — the impulse a limb's reaction torque actually produces.  The plain
        // rate is swamped by the steering controller (see the header note).
        const double ad = ga_yaw_prev_init_ ? std::fabs(double(yaw_rate_ - ga_prev_yaw_rate_)) : 0.0;
        const bool have_d = ga_yaw_prev_init_;
        ga_prev_yaw_rate_ = yaw_rate_; ga_yaw_prev_init_ = true;
        int n_air = 0;
        for (int i = 0; i < n_legs_; ++i) {
            if (foot_contact_[i] <= 0.5f) {
                ++n_air;
                ga_yaw_leg_[i] += ay; ++ga_yaw_leg_n_[i];
                if (have_d) { ga_yawd_leg_[i] += ad; ++ga_yawd_leg_n_[i]; }
            }
        }
        if (n_air == 0) {
            ga_yaw_allplant_ += ay; ++ga_yaw_allplant_n_;
            if (have_d) { ga_yawd_allplant_ += ad; ++ga_yawd_allplant_n_; }
        } else {
            ga_yaw_anyswing_ += ay; ++ga_yaw_anyswing_n_;
            if (have_d) { ga_yawd_anyswing_ += ad; ++ga_yawd_anyswing_n_; }
        }
    }

    for (int i = 0; i < n_legs_; ++i) {
        Leg const& L = legs_[i];
        if (!L.initialized || L.n < 3 * m) continue;

        // θ and the SIGNED hip1 contribution, exactly as the stroke site builds it:
        // stroke_signs folds the per-leg push direction in, so `s` is comparable across
        // legs.  `s > 0` is one half of the stroke; which half is propulsive is what the
        // stance/swing split below reports, rather than something assumed here.
        // The phase the stroke ACTUALLY rides this tick — must follow `stroke_phase_src`,
        // exactly as the stroke site selects it.  2026-07-27: this originally hard-coded
        // `L.phase`, so on a step-clock arm the whole alignment diagnostic reported the
        // LEGACY phase's alignment and `td_plv` read 0.29 where the mechanism guaranteed
        // ~1.0.  A verification instrument that does not follow the parameter it is
        // verifying is worse than none: it reads like evidence.  (CLAUDE.md §3.2 rule 5,
        // one level up — not "did the consumer fire" but "is the instrument watching it".)
        const float ph_live = (stroke_phase_src_ > 0.0 && L.step_locked) ? L.step_phase : L.phase;
        const float th  = ph_live + float(stroke_phase_);
        const float sgn = (int(stroke_signs_.size()) == n_legs_) ? float(stroke_signs_[i]) : 1.0f;
        const float s   = sgn * std::sin(th);

        // ---- vs the INCUMBENT detector (always available: it is what stance_lift gates on)
        const bool sw_now = (in_swing_[i] != 0);
        if (ga_prev_swing_[i] && !sw_now) {                 // detector's touchdown
            ga_sd_cos_ += std::cos(th); ga_sd_sin_ += std::sin(th); ++ga_sd_n_;
            if (ga_foot_last_[i] >= 0) {                    // foot-cycle period, free
                const float d = float(int64_t(tick_id) - ga_foot_last_[i]);
                if (d > 2.0f && d < 600.0f)
                    ga_foot_per_[i] = (ga_foot_per_[i] <= 0.0f) ? d
                                    : (1.0f - kGaPerAlpha) * ga_foot_per_[i] + kGaPerAlpha * d;
            }
            ga_foot_last_[i] = int64_t(tick_id);
        }
        ga_prev_swing_[i] = sw_now ? 1 : 0;

        // ---- vs TRUE contact (only when the sensor is wired as an instrument)
        if (truth) {
            const bool con = foot_contact_[i] > 0.5f;
            // Bout bookkeeping: close the run whenever contact flips, and record how long
            // it lasted.  Short bouts on BOTH sides are the signature of chatter.
            if ((ga_bout_state_[i] != 0) != con) {
                const int32_t len = ga_bout_run_[i];
                if (len > 0) {
                    if (ga_bout_state_[i]) { ga_st_bout_sum_ += len; ++ga_st_bout_n_;
                                             if (len < kShortBoutTicks) ++ga_st_bout_short_; }
                    else                   { ga_sw_bout_sum_ += len; ++ga_sw_bout_n_;
                                             if (len < kShortBoutTicks) ++ga_sw_bout_short_; }
                }
                // A REAL STEP is a touchdown whose preceding SWING lasted long enough to
                // be a stride rather than a micro-lift.  Measured on the healthy baseline:
                // ~80 % of lifts last 1-3 ticks, so pooling them with real swings is what
                // drives the raw interval CV to ~1.0.
                if (con && !ga_bout_state_[i] && len >= kRealSwingTicks) {
                    if (ga_rs_last_[i] >= 0) {
                        const double d = double(int64_t(tick_id) - ga_rs_last_[i]);
                        if (d > 2.0 && d < 600.0) {
                            ga_rs_iv_sum_[i] += d; ga_rs_iv_sq_[i] += d * d; ++ga_rs_iv_n_[i];
                        }
                    }
                    ga_rs_last_[i] = int64_t(tick_id);
                }
                ga_bout_state_[i] = con ? 1 : 0;
                ga_bout_run_[i]   = 0;
            }
            ++ga_bout_run_[i];
            ga_contact_acc_ += con ? 1.0 : 0.0; ++ga_contact_n_;
            ga_align_acc_   += double(s) * (con ? 1.0 : -1.0); ++ga_align_n_;
            if (con) { ga_stance_pos_ += (s > 0.0f) ? 1.0 : 0.0; ++ga_stance_n_; }
            else     { ga_swing_pos_  += (s > 0.0f) ? 1.0 : 0.0; ++ga_swing_n_;  }
            // THE HONEST VERSION OF THE SAME SPLIT.  `s` above is the COMMANDED waveform,
            // and once the stroke rides a touchdown-referenced clock its stance/swing
            // split is a deterministic function of stroke_phase and the duty factor —
            // i.e. a tautology, and useless as evidence for the lock (CLAUDE.md §3.2
            // rule 1).  This one uses the leg's ACHIEVED fore-aft motion (sgn·Δhip1),
            // which no amount of re-referencing the command can fake: a working lock
            // means the foot really does travel backward-relative-to-body while planted
            // and forward while airborne.  Accumulated for EVERY instrumented arm,
            // including controls with the lock off — a diag computed inside a lever's own
            // block reads 0 on exactly the arm you need to compare against.
            if (L.n > 2) {
                const double mv = double(sgn) * double(L.x[2]);   // hip1 delta, stroke-signed
                if (con) { ga_mv_stance_ += mv; ++ga_mv_stance_n_; }
                else     { ga_mv_swing_  += mv; ++ga_mv_swing_n_;  }
            }
            if (!ga_prev_contact_[i] && con) {              // TRUE touchdown → the PLV
                ga_td_cos_ += std::cos(th); ga_td_sin_ += std::sin(th); ++ga_td_n_;
                if (ga_con_last_[i] >= 0) {                 // the REAL step period
                    const float d = float(int64_t(tick_id) - ga_con_last_[i]);
                    if (d > 2.0f && d < 600.0f) {
                        ga_con_per_[i] = (ga_con_per_[i] <= 0.0f) ? d
                                       : (1.0f - kGaPerAlpha) * ga_con_per_[i] + kGaPerAlpha * d;
                        // ...and the RAW interval moments, for the regularity CV.
                        ga_con_iv_sum_[i] += double(d);
                        ga_con_iv_sq_[i]  += double(d) * double(d);
                        ++ga_con_iv_n_[i];
                    }
                }
                ga_con_last_[i] = int64_t(tick_id);
            }
            // Does LOAD separate stance from swing?  Threshold-free means first (the
            // honest comparison), then the same self-referential above-its-own-mean test
            // the foot-height detector uses, so the number is directly comparable to
            // legphase_agree.  0.5 = chance = a load lever has nothing to gate on.
            if (have_torque_) {
                const float ld = leg_load(i);
                if (int(ga_tq_j_stance_.size()) != m) { ga_tq_j_stance_.assign(m, 0.0); ga_tq_j_swing_.assign(m, 0.0); }
                if (int(joint_torque_.size()) == n_legs_ * m) {
                    for (int j = 0; j < m; ++j) {
                        const double t = std::fabs(joint_torque_[j * n_legs_ + i]);
                        if (con) ga_tq_j_stance_[j] += t; else ga_tq_j_swing_[j] += t;
                    }
                    if (con) ++ga_tq_j_stance_n_; else ++ga_tq_j_swing_n_;
                }
                if (con) { ga_tq_stance_ += ld; ++ga_tq_stance_n_; }
                else     { ga_tq_swing_  += ld; ++ga_tq_swing_n_;  }
                if (ga_tq_ema_[i] > 0.0f || ld > 0.0f) {
                    ga_tq_agree_ += ((ld > ga_tq_ema_[i]) == con) ? 1.0 : 0.0;
                    ++ga_tq_agree_n_;
                }
                ga_tq_ema_[i] = (1.0f - kGaEmaAlpha) * ga_tq_ema_[i] + kGaEmaAlpha * ld;
                // ...and the same test on hip1 ALONE, which is what a load-derived step
                // clock (stroke_phase_src=2) would actually threshold.  The summed
                // three-servo `leg_load` measures 0.540 agreement — barely off the 0.5
                // chance line — but the per-joint stance/swing ratios say hip1 separates
                // better than the sum (1.368 vs 1.148), so the sum may be diluting the
                // one joint that carries the signal.  Measuring this costs nothing and
                // scopes source 2 BEFORE it is built rather than after a failed A/B.
                if (int(ga_tq_h1_ema_.size()) != n_legs_) ga_tq_h1_ema_.assign(n_legs_, 0.0f);
                if (int(joint_torque_.size()) == n_legs_ * m) {
                    const float h1 = std::fabs(joint_torque_[0 * n_legs_ + i]);
                    if (ga_tq_h1_ema_[i] > 0.0f || h1 > 0.0f) {
                        ga_tq_h1_agree_ += ((h1 > ga_tq_h1_ema_[i]) == con) ? 1.0 : 0.0;
                        ++ga_tq_h1_agree_n_;
                    }
                    ga_tq_h1_ema_[i] = (1.0f - kGaEmaAlpha) * ga_tq_h1_ema_[i] + kGaEmaAlpha * h1;
                }
            }
            ga_prev_contact_[i] = con ? 1 : 0;
        }

        // Shank angle from vertical, for EVERY instrumented arm (not just the ones running
        // the plumb reflex) -- otherwise the control reports 0 and there is nothing to
        // compare the lever against.  theta = HIP2_LIMIT*x[hip2] + x[knee] + (KNEE_REST+pi/2)
        // in the picrawler's proprio encoding; validated against the CAD rest pose (10 deg)
        // and cross-checked controller-side vs the raw joint angles (51.5 vs 52.5 deg).
        if (m >= 3) {
            ga_tib_acc_ += std::fabs(float(tibia_plumb_scale_) * L.x[3] + L.x[6]
                                     + float(tibia_plumb_offset_));
            ++ga_tib_n_;
        }

        // ---- cycle periods.  The knee comes free from cos(L.phase) sign flips (that is
        // the same up-crossing the phase is built from); hip1 needs its own slow mean.
        const bool knee_above = (std::cos(L.phase) > 0.0f);
        if (knee_above && !ga_knee_above_[i]) {
            if (ga_knee_last_[i] >= 0) {
                const float d = float(int64_t(tick_id) - ga_knee_last_[i]);
                if (d > 2.0f && d < 600.0f)
                    ga_knee_per_[i] = (ga_knee_per_[i] <= 0.0f) ? d
                                    : (1.0f - kGaPerAlpha) * ga_knee_per_[i] + kGaPerAlpha * d;
            }
            ga_knee_last_[i] = int64_t(tick_id);
        }
        ga_knee_above_[i] = knee_above ? 1 : 0;

        const float h1 = L.x[0];
        ga_hip1_ema_[i] = (1.0f - kGaEmaAlpha) * ga_hip1_ema_[i] + kGaEmaAlpha * h1;
        const bool hip1_above = (h1 > ga_hip1_ema_[i]);
        if (hip1_above && !ga_hip1_above_[i]) {
            if (ga_hip1_last_[i] >= 0) {
                const float d = float(int64_t(tick_id) - ga_hip1_last_[i]);
                if (d > 2.0f && d < 600.0f)
                    ga_hip1_per_[i] = (ga_hip1_per_[i] <= 0.0f) ? d
                                    : (1.0f - kGaPerAlpha) * ga_hip1_per_[i] + kGaPerAlpha * d;
            }
            ga_hip1_last_[i] = int64_t(tick_id);
        }
        ga_hip1_above_[i] = hip1_above ? 1 : 0;
    }
}

// Per-tick Cruse stance/swing bookkeeping: a leg is in SWING when its foot is above
// its own self-calibrating height EMA; a touchdown (swing→stance) resets its
// since-plant counter (used by Rule 2's release window).
void MotorEPMv2::update_cruse_state() {
    if (int(foot_y_.size()) != n_legs_) return;
    if (int(foot_y_ema_.size()) != n_legs_) {
        foot_y_ema_ = foot_y_;
        in_swing_.assign(n_legs_, 0);
        ticks_since_plant_.assign(n_legs_, 1000);
    }
    // TRUE-CONTACT path: when the real foot-contact sensor is wired, a leg is in swing
    // iff it is not touching anything.  No EMA, no deadband, no self-reference — the
    // whole class of chatter/latching failure the height proxy had simply does not
    // arise, because this is a measurement rather than an inference.
    // `contact_instrument_only` splits the subscription from the gate: the diagnostic
    // needs ground truth on the bus while the control path keeps the incumbent detector
    // (wiring contact as the gate is separately refuted — that consumer wanted phase).
    // LEG-PHASE path (leg_phase_swing): the stance/swing state IS the external phase's
    // half-cycle.  The phase is held in stance by the leg's own load, so this gate is
    // contact-referenced without an EMA, a deadband or a self-reference; and because it is
    // a phase, a consumer that "wanted phase, not contact" (the refutation on the raw flag)
    // gets exactly that.
    if (leg_phase_swing_ > 0.0 && ext_all_seen()) {
        if (int(in_swing_.size()) != n_legs_) {
            in_swing_.assign(n_legs_, 0);
            ticks_since_plant_.assign(n_legs_, 1000);
        }
        int n_sw = 0;
        for (int i = 0; i < n_legs_; ++i) {
            const bool sw = ext_swing_[size_t(i)] > 0.5f;
            if (in_swing_[i] && !sw) ticks_since_plant_[i] = 0;   // touchdown (by the phase)
            else ticks_since_plant_[i] += 1;
            in_swing_[i] = sw ? 1 : 0;
            if (sw) ++n_sw;
        }
        ++ext_swing_ticks_;
        swing_frac_ema_ = (1.0f - kSwingFracAlpha) * swing_frac_ema_
                        + kSwingFracAlpha * (float(n_sw) / float(std::max(1, n_legs_)));
        cruse_bias_mean_ = cruse_bias_n_ ? (cruse_bias_acc_ / float(cruse_bias_n_)) : 0.0f;
        cruse_bias_acc_ = 0.0f; cruse_bias_n_ = 0;
        return;
    }
    if (have_contact_ && contact_instrument_only_ <= 0.0 && int(foot_contact_.size()) == n_legs_) {
        if (int(in_swing_.size()) != n_legs_) {
            in_swing_.assign(n_legs_, 0);
            ticks_since_plant_.assign(n_legs_, 1000);
        }
        int n_sw = 0;
        for (int i = 0; i < n_legs_; ++i) {
            bool sw = foot_contact_[i] < 0.5f;            // not touching → swinging
            if (in_swing_[i] && !sw) ticks_since_plant_[i] = 0;   // touchdown
            else ticks_since_plant_[i] += 1;
            in_swing_[i] = sw ? 1 : 0;
            if (sw) ++n_sw;
        }
        swing_frac_ema_ = (1.0f - kSwingFracAlpha) * swing_frac_ema_
                        + kSwingFracAlpha * (float(n_sw) / float(std::max(1, n_legs_)));
        cruse_bias_mean_ = cruse_bias_n_ ? (cruse_bias_acc_ / float(cruse_bias_n_)) : 0.0f;
        cruse_bias_acc_ = 0.0f; cruse_bias_n_ = 0;
        return;
    }
    if (int(foot_y_mad_.size()) != n_legs_) foot_y_mad_.assign(n_legs_, 0.0f);
    int n_sw_now = 0;
    for (int i = 0; i < n_legs_; ++i) {
        foot_y_ema_[i] = (1.0f - kFootYEmaAlpha) * foot_y_ema_[i] + kFootYEmaAlpha * foot_y_[i];
        const float dev = foot_y_[i] - foot_y_ema_[i];
        foot_y_mad_[i] = (1.0f - kFootYMadAlpha) * foot_y_mad_[i]
                       + kFootYMadAlpha * std::fabs(dev);
        // Deadband (see the header note).  The frac == 0 path is the LEGACY
        // comparison verbatim, not an equivalent-looking rewrite: with a band the
        // detector holds its state inside the band, and at dev == 0 exactly (which
        // happens on the first tick, since the EMA is seeded from foot_y) holding
        // differs from the legacy `>` returning false.  Branch explicitly so the
        // gain-0 guard is byte-identical by construction, not by argument.
        const float band = float(swing_hyst_frac_) * foot_y_mad_[i];
        bool sw;
        if (band <= 0.0f) {
            sw = foot_y_[i] > foot_y_ema_[i];        // legacy: no deadband
        } else {
            sw = in_swing_[i] != 0;                 // hold state inside the band
            if (dev >  band) sw = true;             // clearly above → swinging
            else if (dev < -band) sw = false;       // clearly below → planted
        }
        if (in_swing_[i] && !sw) ticks_since_plant_[i] = 0;   // touchdown
        else ticks_since_plant_[i] += 1;
        in_swing_[i] = sw ? 1 : 0;
        if (sw) ++n_sw_now;
    }
    // Diagnostic: what fraction of legs this detector calls "swinging".  Without it
    // the gate stance_lift / Cruse rely on is invisible, so a lever built on it
    // cannot be verified to have fired (CLAUDE.md §3.2 rule 5).
    swing_frac_ema_ = (1.0f - kSwingFracAlpha) * swing_frac_ema_
                    + kSwingFracAlpha * (float(n_sw_now) / float(std::max(1, n_legs_)));
    // Does a LEGAL phase reference reproduce this detector's output?  Compares the sign of
    // sin(cpg_phase + gait_phase[leg]) — the body-entrained rhythm, which a real robot has —
    // against in_swing_ from the god's-eye foot-height signal.  Pure diagnostic; decides
    // whether the oracle can be swapped for a phase gate before that gate is built.
    if (cpg_seen_ && int(gait_phase_.size()) == n_legs_ && int(in_swing_.size()) == n_legs_) {
        int agree = 0;
        for (int i = 0; i < n_legs_; ++i) {
            const bool phase_says_swing = std::sin(cpg_phase_ + float(gait_phase_[i])) > 0.0f;
            if (phase_says_swing == (in_swing_[i] != 0)) ++agree;
        }
        phase_agree_ema_ = (1.0f - kPhaseAgreeAlpha) * phase_agree_ema_
                         + kPhaseAgreeAlpha * (float(agree) / float(std::max(1, n_legs_)));
    }
    // Second, sharper comparison: the GLOBAL body phase measured ~0.50 (chance), but the
    // oracle detector is a PER-LEG oscillation threshold, so the matching legal candidate is
    // each leg's OWN phase, L.phase = atan2(joint velocity, joint pos − mean) — derived from
    // joint encoders, hence legal.  The structural analogue of `foot_y > foot_y_ema` on that
    // signal is cos(L.phase) > 0 (position above its own mean).  If THIS agrees, the oracle
    // has a drop-in legal replacement that needs no new sensor at all.
    if (int(in_swing_.size()) == n_legs_) {
        int agree2 = 0, n = 0;
        for (int i = 0; i < n_legs_; ++i) {
            if (!legs_[i].initialized) continue;
            const bool leg_phase_says_swing = std::cos(legs_[i].phase) > 0.0f;
            if (leg_phase_says_swing == (in_swing_[i] != 0)) ++agree2;
            ++n;
        }
        if (n > 0)
            legphase_agree_ema_ = (1.0f - kPhaseAgreeAlpha) * legphase_agree_ema_
                                + kPhaseAgreeAlpha * (float(agree2) / float(n));
    }
    // Fold the PREVIOUS tick's Cruse-contribution accumulator (the leg loop runs after
    // this function, so one tick of lag — irrelevant for a diagnostic).  Publishing the
    // mean rather than the sum keeps it comparable across leg counts; it decays to
    // exactly 0 within a tick of cruse_gain being zeroed, which is the whole point.
    cruse_bias_mean_ = cruse_bias_n_ ? (cruse_bias_acc_ / float(cruse_bias_n_)) : 0.0f;
    cruse_bias_acc_ = 0.0f;
    cruse_bias_n_   = 0;
}

// Kinematics-aware press (press_kin): the lift gain of leg `leg`'s (hip2, knee) command in metres of foot depth per
// unit u, from the host's per-radian gains (jac_topic) and the action-to-angle ranges; the knee's range depends on
// which side of rest its command is (fold >= 0, hyperextend < 0).  Returns the gain's norm; d2, d3 its unit direction.
float MotorEPMv2::press_lift_dir(int leg, float u_knee, float& d2, float& d3) const {
    d2 = 1.0f; d3 = 0.0f;
    if (!jac_seen_ || leg < 0 || 2 * leg + 1 >= int(jac_.size())) return 0.0f;
    const float g2 = jac_[size_t(2 * leg)]     * float(press_hip2_range_);
    const float g3 = jac_[size_t(2 * leg + 1)] * float(u_knee >= 0.0f ? press_knee_fold_ : press_knee_hyperext_);
    const float nrm = std::sqrt(g2 * g2 + g3 * g3);
    if (nrm > 1e-6f) { d2 = g2 / nrm; d3 = g3 / nrm; }
    return nrm;
}
float MotorEPMv2::press_lift_gain(int leg, float u_knee) const {
    float d2, d3;
    return press_lift_dir(leg, u_knee, d2, d3);
}

void MotorEPMv2::on_param_change(std::string_view key, ParamValue const& value) {
    if (key == "model_lr")  model_lr_  = get_double(value, "model_lr");
    else if (key == "ctrl_lr")   ctrl_lr_   = get_double(value, "ctrl_lr");
    else if (key == "bias_lr")   bias_lr_   = get_double(value, "bias_lr");
    else if (key == "cmd_squash") cmd_squash_ = get_double(value, "cmd_squash");
    else if (key == "sense")        sense_        = get_double(value, "sense");
    else if (key == "dep_gain")     dep_gain_     = get_double(value, "dep_gain");
    else if (key == "dep_alpha")    dep_alpha_    = get_double(value, "dep_alpha");
    else if (key == "ctrl_damping") ctrl_damping_ = get_double(value, "ctrl_damping");
    else if (key == "reg_eps")   reg_eps_   = get_double(value, "reg_eps");
    else if (key == "max_dctrl") max_dctrl_ = get_double(value, "max_dctrl");
    else if (key == "babble_scale") babble_scale_ = get_double(value, "babble_scale");
    else if (key == "babble_isolate") babble_isolate_ = get_double(value, "babble_isolate");
    else if (key == "babble_hold") {
        if (auto pv = std::get_if<int64_t>(&value)) babble_hold_ = std::max(1, int(*pv));
        else if (auto dv = std::get_if<double>(&value)) babble_hold_ = std::max(1, int(*dv));
    }
    else if (key == "sat_lr")       sat_lr_       = get_double(value, "sat_lr");
    else if (key == "plan_gain") plan_gain_ = get_double(value, "plan_gain");
    else if (key == "plan_fade") plan_fade_ = get_double(value, "plan_fade");
    else if (key == "plan_puppet_gain") plan_puppet_gain_ = get_double(value, "plan_puppet_gain");
    else if (key == "state_prior_indices") state_prior_indices_ = get_double_vec(value, "state_prior_indices");
    else if (key == "state_prior_motors") state_prior_motors_ = get_double_vec(value, "state_prior_motors");
    else if (key == "state_prior_weights") state_prior_weights_ = get_double_vec(value, "state_prior_weights");
    else if (key == "state_prior_gated_by") state_prior_gated_by_ = get_double_vec(value, "state_prior_gated_by");
    else if (key == "state_prior_c_weights") state_prior_c_weights_ = get_double_vec(value, "state_prior_c_weights");
    else if (key == "state_prior_target_gated_by") state_prior_target_gated_by_ = get_double_vec(value, "state_prior_target_gated_by");
    else if (key == "state_prior_target_gate_cos") state_prior_target_gate_cos_ = get_double_vec(value, "state_prior_target_gate_cos");
    else if (key == "state_prior_target_gate_pow") state_prior_target_gate_pow_ = get_double(value, "state_prior_target_gate_pow");
    else if (key == "state_prior_target_gate_reach") state_prior_target_gate_reach_ = get_double_vec(value, "state_prior_target_gate_reach");
    else if (key == "state_prior_target_gate_reach_k") state_prior_target_gate_reach_k_ = get_double(value, "state_prior_target_gate_reach_k");
    else if (key == "state_grow_at") state_grow_at_ = int(get_double(value, "state_grow_at"));
    else if (key == "state_prior_targets") state_prior_targets_ = get_double_vec(value, "state_prior_targets");
    else if (key == "state_prior_gain")    state_prior_gain_    = get_double(value, "state_prior_gain");
    else if (key == "state_prior_lr")      state_prior_lr_      = get_double(value, "state_prior_lr");
    else if (key == "state_prior_h_lr")    state_prior_h_lr_    = get_double(value, "state_prior_h_lr");
    else if (key == "state_prior_calm")    state_prior_calm_    = get_double(value, "state_prior_calm");
    else if (key == "state_prior_calm_fixed") state_prior_calm_fixed_ = get_double(value, "state_prior_calm_fixed");
    else if (key == "state_prior_split")   state_prior_split_   = get_double(value, "state_prior_split");
    else if (key == "state_prior_isolate") state_prior_isolate_ = get_double(value, "state_prior_isolate");
    else if (key == "state_prior_step_gain") state_prior_step_gain_ = get_double(value, "state_prior_step_gain");
    else if (key == "state_prior_damping") state_prior_damping_ = get_double(value, "state_prior_damping");
    else if (key == "state_prior_calm_indices") state_prior_calm_indices_ = get_double_vec(value, "state_prior_calm_indices");
    else if (key == "state_model_lr")      state_model_lr_      = get_double(value, "state_model_lr");
    else if (key == "model_trace")         model_trace_         = get_double(value, "model_trace");
    else if (key == "reset_breaks_model_pairing") reset_breaks_pairing_ = get_double(value, "reset_breaks_model_pairing");
    else if (key == "postural_gain") postural_gain_ = get_double(value, "postural_gain");
    else if (key == "postural_gain_joints") postural_gain_joints_ = get_double_vec(value, "postural_gain_joints");
    else if (key == "explore_noise") explore_noise_ = get_double(value, "explore_noise");
    else if (key == "explore_noise_tau") explore_noise_tau_ = get_double(value, "explore_noise_tau");
    else if (key == "knee_tuck_target") knee_tuck_target_ = get_double(value, "knee_tuck_target");
    else if (key == "hip2_tuck_target") hip2_tuck_target_ = get_double(value, "hip2_tuck_target");
    else if (key == "motor_gain") motor_gain_ = get_double(value, "motor_gain");
    else if (key == "coupling_gain") coupling_gain_ = get_double(value, "coupling_gain");
    else if (key == "couple_prec_gain") couple_prec_gain_ = get_double(value, "couple_prec_gain");
    else if (key == "coupling_fade_start") coupling_fade_start_ = get_int(value, "coupling_fade_start");
    else if (key == "coupling_fade_end")   coupling_fade_end_   = get_int(value, "coupling_fade_end");
    else if (key == "rhythm_gains")   rhythm_gains_   = get_double_vec(value, "rhythm_gains");
    else if (key == "rhythm_offsets") rhythm_offsets_ = get_double_vec(value, "rhythm_offsets");
    else if (key == "rhythm_fade_start") rhythm_fade_start_ = get_int(value, "rhythm_fade_start");
    else if (key == "rhythm_fade_end")   rhythm_fade_end_   = get_int(value, "rhythm_fade_end");
    else if (key == "cpg_embed") {
        if (auto p = std::get_if<bool>(&value)) cpg_embed_ = *p;
        else if (auto p = std::get_if<int64_t>(&value)) cpg_embed_ = (*p != 0);
    }
    else if (key == "embed_lr")    embed_lr_    = get_double(value, "embed_lr");
    else if (key == "embed_decay") embed_decay_ = get_double(value, "embed_decay");
    else if (key == "ctrl_symmetry_gain") ctrl_symmetry_gain_ = get_double(value, "ctrl_symmetry_gain");
    else if (key == "coord_adapt_rate") coord_adapt_rate_ = get_double(value, "coord_adapt_rate");
    else if (key == "coord_explore") coord_explore_ = get_double(value, "coord_explore");
    else if (key == "coord_reward_drive") coord_reward_drive_ = get_double(value, "coord_reward_drive");
    else if (key == "stuck_explore_gain") stuck_explore_gain_ = get_double(value, "stuck_explore_gain");
    // A new chain: MSVC rejects one else-if chain this long (C1061, nesting limit 128).
    // The keys are distinct and nothing follows the chains, so splitting it changes nothing.
    if (key == "progress_commit_gain") progress_commit_gain_ = get_double(value, "progress_commit_gain");
    else if (key == "forward_flow_gain") forward_flow_gain_ = get_double(value, "forward_flow_gain");
    else if (key == "stance_lift_gain") stance_lift_gain_ = get_double(value, "stance_lift_gain");
    else if (key == "stance_release_frac") stance_release_frac_ = get_double(value, "stance_release_frac");
    else if (key == "phase_td_pull") phase_td_pull_ = get_double(value, "phase_td_pull");
    else if (key == "coord_td_weight") coord_td_weight_ = get_double(value, "coord_td_weight");
    else if (key == "coord_cv_weight") coord_cv_weight_ = get_double(value, "coord_cv_weight");
    else if (key == "swing_descend_gain") swing_descend_gain_ = get_double(value, "swing_descend_gain");
    else if (key == "swing_descend_knee") swing_descend_knee_ = get_double(value, "swing_descend_knee");
    else if (key == "swing_overdue_knee") swing_overdue_knee_ = get_double(value, "swing_overdue_knee");
    else if (key == "rear_land_gain") rear_land_gain_ = get_double(value, "rear_land_gain");
    else if (key == "rear_knee_plant") rear_knee_plant_ = get_double(value, "rear_knee_plant");
    else if (key == "rear_push_ext") rear_push_ext_ = get_double(value, "rear_push_ext");
    else if (key == "swing_hyst_frac") swing_hyst_frac_ = get_double(value, "swing_hyst_frac");
    else if (key == "contact_instrument_only") contact_instrument_only_ = get_double(value, "contact_instrument_only");
    else if (key == "gait_align_diag") gait_align_diag_ = get_double(value, "gait_align_diag");
    else if (key == "stroke_load_gain") stroke_load_gain_ = get_double(value, "stroke_load_gain");
    else if (key == "tibia_plumb_gain") tibia_plumb_gain_ = get_double(value, "tibia_plumb_gain");
    else if (key == "tibia_plumb_scale") tibia_plumb_scale_ = get_double(value, "tibia_plumb_scale");
    else if (key == "tibia_plumb_offset") tibia_plumb_offset_ = get_double(value, "tibia_plumb_offset");
    else if (key == "swing_tuck_hip2") swing_tuck_hip2_ = get_double(value, "swing_tuck_hip2");
    else if (key == "swing_tuck_knee") swing_tuck_knee_ = get_double(value, "swing_tuck_knee");
    else if (key == "homeo_leak_upright_only") homeo_leak_upright_only_ = get_double(value, "homeo_leak_upright_only");
    else if (key == "homeo_leak_progress_gate") homeo_leak_progress_gate_ = get_double(value, "homeo_leak_progress_gate");
    else if (key == "homeo_leak_cycles") homeo_leak_cycles_ = get_double(value, "homeo_leak_cycles");
    else if (key == "homeo_upright_gate") homeo_upright_gate_ = get_double(value, "homeo_upright_gate");
    else if (key == "homeo_pose_hold") homeo_pose_hold_ = get_double(value, "homeo_pose_hold");
    else if (key == "height_unwind_free") height_unwind_free_ = get_double(value, "height_unwind_free");
    else if (key == "coord_fitness_mode") coord_fitness_mode_ = int(get_int(value, "coord_fitness_mode"));
    else if (key == "coord_probe_ticks") coord_probe_ticks_ = get_int(value, "coord_probe_ticks");
    else if (key == "coord_stab_penalty") coord_stab_penalty_ = get_double(value, "coord_stab_penalty");
    else if (key == "coord_lat_penalty") coord_lat_penalty_ = get_double(value, "coord_lat_penalty");
    else if (key == "coord_intent_nav") coord_intent_nav_ = get_double(value, "coord_intent_nav");
    else if (key == "cruse_gain") cruse_gain_ = get_double(value, "cruse_gain");
    else if (key == "cruse_rule3_weight") cruse_rule3_weight_ = get_double(value, "cruse_rule3_weight");
    else if (key == "cruse_rule2_window") cruse_rule2_window_ = get_int(value, "cruse_rule2_window");
    else if (key == "cruse_rule5_gain") cruse_rule5_gain_ = get_double(value, "cruse_rule5_gain");
    else if (key == "gait_phase") {
        auto gp = get_double_vec(value, "gait_phase");
        if (int(gp.size()) == n_legs_) gait_phase_ = gp;
    }
    else if (key == "stroke_gain") stroke_gain_ = get_double(value, "stroke_gain");
    else if (key == "stroke_phase") stroke_phase_ = get_double(value, "stroke_phase");
    else if (key == "stroke_phase_src")    stroke_phase_src_    = get_double(value, "stroke_phase_src");
    else if (key == "step_phase_debounce") step_phase_debounce_ = get_double(value, "step_phase_debounce");
    else if (key == "step_period_alpha")   step_period_alpha_   = get_double(value, "step_period_alpha");
    else if (key == "step_period_min")     step_period_min_     = get_double(value, "step_period_min");
    else if (key == "step_period_max")     step_period_max_     = get_double(value, "step_period_max");
    else if (key == "step_phase_lock")    step_phase_lock_     = get_double(value, "step_phase_lock");
    else if (key == "gait_raster_diag")    gait_raster_diag_    = get_double(value, "gait_raster_diag");
    else if (key == "steer") steer_ = get_double(value, "steer");
    else if (key == "stroke_signs") {
        auto ss = get_double_vec(value, "stroke_signs");
        if (int(ss.size()) == n_legs_) stroke_signs_ = ss;
    }
    else if (key == "balance_gain") balance_gain_ = get_double(value, "balance_gain");
    else if (key == "propulsion_balance_gain") propulsion_balance_gain_ = get_double(value, "propulsion_balance_gain");
    else if (key == "amp_homeo_gain") amp_homeo_gain_ = get_double(value, "amp_homeo_gain");
    else if (key == "amp_target") amp_target_ = get_double(value, "amp_target");
    else if (key == "amp_seek_rate") amp_seek_rate_ = get_double(value, "amp_seek_rate");
    else if (key == "amp_seek_ticks") amp_seek_ticks_ = get_int(value, "amp_seek_ticks");
    else if (key == "heading_gain") heading_gain_ = get_double(value, "heading_gain");
    else if (key == "heading_hold_gain") heading_hold_gain_ = get_double(value, "heading_hold_gain");
    else if (key == "heading_bearing_hold_gain") heading_bearing_hold_gain_ = get_double(value, "heading_bearing_hold_gain");
    else if (key == "nav_gain") nav_gain_ = get_double(value, "nav_gain");
    else if (key == "cog_steer_gain") cog_steer_gain_ = get_double(value, "cog_steer_gain");
    else if (key == "cog_thrust_gain") cog_thrust_gain_ = get_double(value, "cog_thrust_gain");
    else if (key == "boredom_noise_gain") boredom_noise_gain_ = get_double(value, "boredom_noise_gain");
    else if (key == "boredom_escalation_rate") boredom_escalation_rate_ = get_double(value, "boredom_escalation_rate");
    else if (key == "height_homeo_gain") height_homeo_gain_ = get_double(value, "height_homeo_gain");
    else if (key == "height_k") height_k_ = get_double(value, "height_k");
    else if (key == "height_ground_gain") height_ground_gain_ = get_double(value, "height_ground_gain");
    else if (key == "height_windup_guard") height_windup_guard_ = get_double(value, "height_windup_guard");
    else if (key == "height_lift_knee") height_lift_knee_ = get_double(value, "height_lift_knee");
    else if (key == "stance_lift_hip2") stance_lift_hip2_ = get_double(value, "stance_lift_hip2");
    else if (key == "leg_phase_stroke")    leg_phase_stroke_    = get_double(value, "leg_phase_stroke");
    else if (key == "leg_phase_offset")    leg_phase_offset_    = get_double(value, "leg_phase_offset");
    else if (key == "leg_phase_swing")     leg_phase_swing_     = get_double(value, "leg_phase_swing");
    else if (key == "leg_phase_lift_hip2") leg_phase_lift_hip2_ = get_double(value, "leg_phase_lift_hip2");
    else if (key == "leg_phase_lift_knee") leg_phase_lift_knee_ = get_double(value, "leg_phase_lift_knee");
    else if (key == "leg_phase_lift_rear_mult") leg_phase_lift_rear_mult_ = get_double(value, "leg_phase_lift_rear_mult");
    else if (key == "press_kin") press_kin_ = get_double(value, "press_kin");
    else if (key == "press_kin_min") press_kin_min_ = get_double(value, "press_kin_min");
    else if (key == "press_hip2_range") press_hip2_range_ = get_double(value, "press_hip2_range");
    else if (key == "press_knee_fold") press_knee_fold_ = get_double(value, "press_knee_fold");
    else if (key == "press_knee_hyperext") press_knee_hyperext_ = get_double(value, "press_knee_hyperext");
    else if (key == "leg_phase_lift_lead") leg_phase_lift_lead_ = get_double(value, "leg_phase_lift_lead");
    else if (key == "leg_phase_late_press") leg_phase_late_press_ = get_double(value, "leg_phase_late_press");
    else if (key == "wshift_rate") wshift_rate_ = get_double(value, "wshift_rate");
    else if (key == "reach_rate")    reach_rate_    = get_double(value, "reach_rate");
    else if (key == "conf_gain")       conf_gain_       = get_double(value, "conf_gain");
    else if (key == "conf_tau")        conf_tau_        = get_double(value, "conf_tau");
    else if (key == "conf_support_lo") conf_support_lo_ = get_double(value, "conf_support_lo");
    else if (key == "conf_support_hi") conf_support_hi_ = get_double(value, "conf_support_hi");
    else if (key == "conf_upright_lo") conf_upright_lo_ = get_double(value, "conf_upright_lo");
    else if (key == "conf_upright_hi") conf_upright_hi_ = get_double(value, "conf_upright_hi");
    else if (key == "conf_noise")      conf_noise_      = get_double(value, "conf_noise");
    else if (key == "conf_noise_shaped")    conf_noise_shaped_    = get_double(value, "conf_noise_shaped");
    else if (key == "conf_noise_tau")       conf_noise_tau_       = get_double(value, "conf_noise_tau");
    else if (key == "conf_noise_knee_fold") conf_noise_knee_fold_ = get_double(value, "conf_noise_knee_fold");
    else if (key == "conf_noise_esc_max")   conf_noise_esc_max_   = get_double(value, "conf_noise_esc_max");
    else if (key == "conf_noise_esc_ticks") conf_noise_esc_ticks_ = get_double(value, "conf_noise_esc_ticks");
    else if (key == "conf_panic_upright")   conf_panic_upright_   = get_double(value, "conf_panic_upright");
    else if (key == "conf_panic_suspend")   conf_panic_suspend_   = get_double(value, "conf_panic_suspend");
    else if (key == "selfcol_knee_max")     selfcol_knee_max_     = get_double_vec(value, "selfcol_knee_max");
    else if (key == "panic_push_orient")    panic_push_orient_    = get_double(value, "panic_push_orient");
    else if (key == "tuck_learn_rate")      tuck_learn_rate_      = get_double(value, "tuck_learn_rate");
    else if (key == "tuck_learn_target_m")  tuck_learn_target_m_  = get_double(value, "tuck_learn_target_m");
    else if (key == "tuck_learn_min")       tuck_learn_min_       = get_double(value, "tuck_learn_min");
    else if (key == "tuck_learn_max")       tuck_learn_max_       = get_double(value, "tuck_learn_max");
    else if (key == "tuck_learn_upright")   tuck_learn_upright_   = get_double(value, "tuck_learn_upright");
    else if (key == "tuck_learn_planted")   tuck_learn_planted_   = get_double(value, "tuck_learn_planted");
    else if (key == "tuck_learn_tau")       tuck_learn_tau_       = get_double(value, "tuck_learn_tau");
    else if (key == "tuck_learn_leak")      tuck_learn_leak_      = get_double(value, "tuck_learn_leak");
    else if (key == "press_learn_rate") press_learn_rate_ = get_double(value, "press_learn_rate");
    else if (key == "press_learn_leak") press_learn_leak_ = get_double(value, "press_learn_leak");
    else if (key == "press_learn_max") press_learn_max_ = get_double(value, "press_learn_max");
    else if (key == "press_target_m") press_target_m_ = get_double(value, "press_target_m");
    else if (key == "stance_depth_gain") stance_depth_gain_ = get_double(value, "stance_depth_gain");
    else if (key == "stance_depth_max_u") stance_depth_max_u_ = get_double(value, "stance_depth_max_u");
    else if (key == "press_lever_m") press_lever_m_ = get_double(value, "press_lever_m");
    else if (key == "press_knee") press_knee_ = get_double(value, "press_knee");
    else if (key == "press_phase") press_phase_ = get_double(value, "press_phase");
    else if (key == "swing_learn_rate") swing_learn_rate_ = get_double(value, "swing_learn_rate");
    else if (key == "swing_learn_leak") swing_learn_leak_ = get_double(value, "swing_learn_leak");
    else if (key == "swing_learn_max") swing_learn_max_ = get_double(value, "swing_learn_max");
    else if (key == "swing_learn_min") swing_learn_min_ = get_double(value, "swing_learn_min");
    else if (key == "swing_learn_phase") swing_learn_phase_ = get_double(value, "swing_learn_phase");
    else if (key == "swing_learn_debounce") swing_learn_debounce_ = get_double(value, "swing_learn_debounce");
    else if (key == "swing_learn_rising") swing_learn_rising_ = get_double(value, "swing_learn_rising");
    else if (key == "reach_target")  reach_target_  = get_double(value, "reach_target");
    else if (key == "reach_leak")    reach_leak_    = get_double(value, "reach_leak");
    else if (key == "reach_max")     reach_max_     = get_double(value, "reach_max");
    else if (key == "reach_leak_min") reach_leak_min_ = get_double(value, "reach_leak_min");
    else if (key == "reach_hip2")    reach_hip2_    = get_double(value, "reach_hip2");
    else if (key == "reach_ref_tau") reach_ref_tau_ = std::max(1.0, get_double(value, "reach_ref_tau"));
    else if (key == "wshift_leak") wshift_leak_ = get_double(value, "wshift_leak");
    else if (key == "wshift_max")  wshift_max_  = get_double(value, "wshift_max");
    else if (key == "wshift_hip2") wshift_hip2_ = get_double(value, "wshift_hip2");
    else if (key == "leg_phase_late_press_hip2") leg_phase_late_press_hip2_ = get_double(value, "leg_phase_late_press_hip2");
    else if (key == "swing_gate_src")      swing_gate_src_      = get_double(value, "swing_gate_src");
    else if (key == "level_gain")          level_gain_          = get_double(value, "level_gain");
    else if (key == "level_knee_gain")     level_knee_gain_     = get_double(value, "level_knee_gain");
    else if (key == "stroke_level_gain")   stroke_level_gain_   = get_double(value, "stroke_level_gain");
    else if (key == "stroke_level_floor")  stroke_level_floor_  = get_double(value, "stroke_level_floor");
    else if (key == "stroke_swingload_gain")  stroke_swingload_gain_  = get_double(value, "stroke_swingload_gain");
    else if (key == "stroke_swingload_floor") stroke_swingload_floor_ = get_double(value, "stroke_swingload_floor");
    else if (key == "stroke_level_steer")  stroke_level_steer_  = get_double(value, "stroke_level_steer");
    else if (key == "stroke_level_smooth") stroke_level_smooth_ = get_double(value, "stroke_level_smooth");
    else if (key == "stuck_gate_gain")     stuck_gate_gain_     = get_double(value, "stuck_gate_gain");
    else if (key == "current_gate_lo")     current_gate_lo_     = get_double(value, "current_gate_lo");
    else if (key == "stuck_gate_src")      stuck_gate_src_      = get_double(value, "stuck_gate_src");
    else if (key == "stuck_gate_tau")      stuck_gate_tau_      = get_double(value, "stuck_gate_tau");
    else if (key == "current_gate_hi")     current_gate_hi_     = get_double(value, "current_gate_hi");
    else if (key == "stroke_level_ref_tau") stroke_level_ref_tau_ = get_double(value, "stroke_level_ref_tau");
    else if (key == "level_int_gain")      level_int_gain_      = get_double(value, "level_int_gain");
    else if (key == "level_int_max")       level_int_max_       = get_double(value, "level_int_max");
    else if (key == "level_int_src")       level_int_src_       = get_double(value, "level_int_src");
    else if (key == "swing_clear_m")       swing_clear_m_       = get_double(value, "swing_clear_m");
    else if (key == "swing_clear_gain")    swing_clear_gain_    = get_double(value, "swing_clear_gain");
    else if (key == "swing_clear_max")     swing_clear_max_     = get_double(value, "swing_clear_max");
    else if (key == "stride_center_gain")  stride_center_gain_  = get_double(value, "stride_center_gain");
    else if (key == "stride_center_tau")   stride_center_tau_   = std::max(1.0, get_double(value, "stride_center_tau"));
    else if (key == "stride_center_max")   stride_center_max_   = get_double(value, "stride_center_max");
    else if (key == "lift_relative_gain")  lift_relative_gain_  = get_double(value, "lift_relative_gain");
    else if (key == "lift_relative_tau")   lift_relative_tau_   = std::max(1.0, get_double(value, "lift_relative_tau"));
    else if (key == "level_int_planted_only") level_int_planted_only_ = get_double(value, "level_int_planted_only");
    else if (key == "level_int_zero_mean") level_int_zero_mean_ = get_double(value, "level_int_zero_mean");
    else if (key == "kin_route") kin_route_ = get_double(value, "kin_route");
    else if (key == "support_select_gain") support_select_gain_ = get_double(value, "support_select_gain");
    else if (key == "panic_on") panic_on_ = get_double(value, "panic_on");
    else if (key == "panic_off") panic_off_ = get_double(value, "panic_off");
    else if (key == "panic_strength") panic_strength_ = get_double(value, "panic_strength");
    else if (key == "panic_noise") panic_noise_ = get_double(value, "panic_noise");
    else if (key == "panic_motor_mult") panic_motor_mult_ = get_double(value, "panic_motor_mult");
    else if (key == "panic_push_amp") panic_push_amp_ = get_double(value, "panic_push_amp");
    else if (key == "panic_push_hz") panic_push_hz_ = get_double(value, "panic_push_hz");
}

// =============================================================================
// IMPORT I7 — whole-body controller.  One (A, C, b, h) spanning every joint of every
// leg, so inter-leg coordination is a LEARNABLE entry of C rather than something that
// can only arrive mechanically through the body.  The maths is identical to the per-leg
// homeokinetic update; only the matrices are wider.
// =============================================================================
void MotorEPMv2::wb_init(int n_per_leg) {
    const int N = n_legs_ * n_per_leg, M = n_legs_ * motor_dim_;
    std::mt19937 rng(static_cast<uint32_t>(base_seed_ ^ 0x7B1D0057u));
    std::normal_distribution<float> nd(0.0f, 1.0f);
    Aw_ = Eigen::MatrixXf::Zero(N, M);
    Cw_ = Eigen::MatrixXf::Zero(M, N);
    bw_ = Eigen::VectorXf::Zero(N);
    hw_ = Eigen::VectorXf::Zero(M);
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < M; ++j) Aw_(i, j) = float(init_scale_) * nd(rng);
    for (int i = 0; i < M; ++i)
        for (int j = 0; j < N; ++j) Cw_(i, j) = float(init_scale_) * nd(rng);
    // c_init keeps its meaning: each motor's positive feedback from its OWN joint's
    // position, now on the block diagonal.  The CROSS-LEG terms start at the same small
    // random values the per-leg build used, so they are grown by the HK gradient rather
    // than declared — which is the whole point of moving them into C.
    if (c_init_ > 0.0)
        for (int leg = 0; leg < n_legs_; ++leg)
            for (int j = 0; j < motor_dim_ && 3 * j < n_per_leg; ++j)
                Cw_(leg * motor_dim_ + j, leg * n_per_leg + 3 * j) += float(c_init_);
    Xw_      = Eigen::VectorXf::Zero(N);
    prevXw_  = Eigen::VectorXf::Zero(N);
    prevYw_  = Eigen::VectorXf::Zero(M);
    Zw_      = Eigen::VectorXf::Zero(M);
    Cdepw_   = Eigen::MatrixXf::Zero(M, N);
    prevPrevYw_ = Eigen::VectorXf::Zero(M);
    wb_have_prev_ = false;
    wb_steps_ = 0;
    wb_ready_ = true;
}

void MotorEPMv2::wb_learn_and_control() {
    const int m = motor_dim_, M = n_legs_ * m;
    const int n_per_leg = legs_[0].n, N = n_legs_ * n_per_leg;
    for (int leg = 0; leg < n_legs_; ++leg)                       // gather
        Xw_.segment(leg * n_per_leg, n_per_leg) = legs_[leg].x;
    wb_steps_ += 1;
    const bool warmup = (wb_steps_ <= babble_ticks_);

    if (wb_have_prev_) {
        Eigen::VectorXf x_hat = Aw_ * prevYw_ + bw_;
        Eigen::VectorXf xi    = Xw_ - x_hat;                      // whole-body motor TLE
        Aw_.noalias() += float(model_lr_) * xi * prevYw_.transpose();
        bw_.noalias() += float(model_lr_) * xi;
        wb_tle_ema_ = (1.0f - kTeleEmaAlpha) * wb_tle_ema_ + kTeleEmaAlpha * xi.norm();
        if (!warmup) {
            Eigen::VectorXf z = Cw_ * prevXw_ + hw_;
            Eigen::MatrixXf G = Eigen::MatrixXf::Zero(M, M);
            for (int i = 0; i < M; ++i) { float t = std::tanh(z[i]); G(i, i) = 1.0f - t * t; }
            Eigen::MatrixXf AG = Aw_ * G;                         // N x M
            Eigen::MatrixXf Lp = AG * Cw_;                        // N x N loop Jacobian
            Eigen::MatrixXf P  = (Lp * Lp.transpose()
                                  + float(reg_eps_) * Eigen::MatrixXf::Identity(N, N)).inverse();
            // DEP, whole-body: the rule can now write CROSS-LEG terms directly, because
            // moving one leg mechanically changes its neighbours' sensors and that shows up
            // in the derivative correlation.  This is the combination the coordination
            // evidence points at — per-leg DEP still has no cross-leg entries to write.
            if (dep_gain_ > 0.0) {
                const Eigen::VectorXf dxw = Xw_ - prevXw_;
                const Eigen::VectorXf dyw = prevYw_ - prevPrevYw_;
                const float a_dep = float(dep_alpha_);
                Cdepw_ = (1.0f - a_dep) * Cdepw_ + a_dep * (dyw * dxw.transpose());
                for (int i = 0; i < M; ++i) {
                    const float rn = Cdepw_.row(i).norm();
                    if (rn > 1e-7f) Cw_.row(i) = Cdepw_.row(i) * (float(dep_gain_) / rn);
                }
            }
            Eigen::VectorXf q  = P * xi;
            Eigen::MatrixXf dC = 2.0f * float(ctrl_lr_) * (AG.transpose() * q) * (q.transpose() * Lp);
            float dn = dC.norm();
            // Scale the ignition clamp with sqrt(n_legs): the same PER-ENTRY step size on a
            // matrix with n_legs× the entries has a Frobenius norm that grows, so reusing the
            // per-leg clamp here would silently throttle learning by ~2× and look like
            // "whole-body C learns slower" when it is only clamped harder.
            const float clamp_w = float(max_dctrl_) * std::sqrt(float(n_legs_));
            if (max_dctrl_ > 0.0 && dn > clamp_w) dC *= clamp_w / dn;
            if (dep_gain_ <= 0.0) Cw_.noalias() += dC;   // DEP owns Cw when on
            if (sense_ > 0.0) {                                   // I2, whole-body form
                Eigen::MatrixXf CqqA = Cw_ * (q * q.transpose()) * Aw_;   // M x M
                Eigen::VectorXf eps(M), yt(M);
                for (int i = 0; i < M; ++i) {
                    eps[i] = CqqA(i, i) * G(i, i) * 2.0f * float(sense_);
                    yt[i]  = std::tanh(z[i]);
                }
                Cw_.noalias() -= float(ctrl_lr_) * (eps.cwiseProduct(yt)) * prevXw_.transpose();
            }
            hw_.noalias() += float(bias_lr_) * (G * (Aw_.transpose() * q));
            if (sat_lr_ > 0.0)                                    // the h bound — see the sat_lr entry
                for (int i = 0; i < M; ++i) {
                    float ti = std::tanh(z[i]), gs = z[i] * ti * ti;
                    Cw_.row(i).noalias() -= float(sat_lr_) * gs * prevXw_.transpose();
                    hw_[i] -= float(sat_lr_) * gs;
                }
            if (ctrl_damping_ > 0.0) { Cw_ *= (1.0f - float(ctrl_damping_));
                                       hw_ *= (1.0f - float(ctrl_damping_)); }
        }
    }
    Zw_     = Cw_ * Xw_ + hw_;        // pre-tanh; the per-leg loop slices and finishes it
    prevPrevYw_ = prevYw_;
    prevXw_ = Xw_;
    wb_have_prev_ = true;
}

void MotorEPMv2::ensure_leg_init(int leg, int n) {
    Leg& L = legs_[leg];
    if (L.initialized) return;
    int m = motor_dim_;
    // ---- 2026-08-04 · c_pair_init: SHARE the init seed between left/right partners ------
    // The handedness of this body's skid is SEED-RANDOM, not structural: across 4 seeds the
    // right/left hip1 demand ratio measured 3.07, 4.35, 0.69, 0.97 -- seed 3 is LEFT-heavy --
    // and it still flips with all controller learning off, so it is the 0.01*random C init
    // locked in by the gait as a stable attractor.  This gives the L/R partners the SAME
    // initial control law (legs 0&1, 2&3); stroke_signs still mirrors their OUTPUT, and the
    // fore/aft partners stay different.
    // ⚠ The class header warns that the per-leg random init is the "inter-leg symmetry
    // breaker" that avoids v6-premotor-bilateral-mirror-collapse.  This removes HALF of it
    // (L/R) and keeps the fore/aft difference -- an empirical question, which is why it is
    // default-off and measured rather than argued.
    const uint32_t init_leg = (c_pair_init_ > 0.0) ? uint32_t(leg & ~1) : uint32_t(leg);
    std::mt19937 rng(static_cast<uint32_t>(base_seed_ ^ (0x9E3779B9u + init_leg)));
    std::normal_distribution<float> nd(0.0f, 1.0f);
    L.n = n;
    L.A = Eigen::MatrixXf::Zero(n, m);
    L.b = Eigen::VectorXf::Zero(n);
    L.C = Eigen::MatrixXf::Zero(m, n);
    L.Cdep = Eigen::MatrixXf::Zero(m, n);
    L.prev_prev_y = Eigen::VectorXf::Zero(m);
    L.Cphi = Eigen::MatrixXf::Zero(m, 2);   // phase-conditioning starts at 0 (byte-identical until learned)
    L.Cvel = Eigen::MatrixXf::Zero(m, 2);   // velocity feed-forward starts at 0 (byte-identical until learned)
    L.prev_phi_ctx.setZero();
    L.h = Eigen::VectorXf::Zero(m);
    L.hr = Eigen::VectorXf::Zero(m);
    // A: small random motor→sensor (model learns the real coupling quickly).
    // C: small random sensor→motor so the initial command y≈0 → body holds the
    //    export-default (standing) pose; HK then destabilizes it.
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < m; ++j)
            L.A(i, j) = float(init_scale_) * nd(rng);
    for (int i = 0; i < m; ++i)
        for (int j = 0; j < n; ++j)
            L.C(i, j) = float(init_scale_) * nd(rng);
    // Import I1 (Playful Machine, Sox cInit): start the loop SELF-EXCITING.  Each motor
    // gets a positive feedback weight from its OWN joint's position (state index 3j), so
    // the body twitches from tick 1 and the homeokinetic gradient SHAPES that oscillation
    // rather than having to manufacture one from a dead fixed point (which is what
    // babble_ticks / sat_lr / explore_noise were added to do).  ADDED to, not replacing,
    // the per-leg random init — that randomness is the inter-leg symmetry breaker this
    // module depends on (see the class header on bilateral-mirror collapse).
    // c_init = 0 leaves this byte-identical to the legacy init.
    if (c_init_ > 0.0)
        for (int j = 0; j < m && 3 * j < n; ++j)
            L.C(j, 3 * j) += float(c_init_);
    L.x      = Eigen::VectorXf::Zero(n);
    L.prev_x = Eigen::VectorXf::Zero(n);
    L.prev_y = Eigen::VectorXf::Zero(m);
    L.have_prev  = false;
    L.steps_seen = 0;
    L.babble_rng.seed(static_cast<uint32_t>(base_seed_ ^ (0x2545F491u + uint32_t(leg))));
    L.initialized = true;
}

// THE PACE GATE (state_prior_gated_by): once a tick, per prior index, the steadiness of its gating element.
void MotorEPMv2::update_prior_gates(Leg& L) {
    const size_t K = state_prior_indices_.size();
    if (L.gate_g.size() != K) {
        L.gate_fast.assign(K, 0.0f); L.gate_slow.assign(K, 0.0f); L.gate_var.assign(K, 0.0f); L.gate_g.assign(K, 1.0f);
        for (size_t k = 0; k < K && k < state_prior_gated_by_.size(); ++k) {
            int j = int(state_prior_gated_by_[k]);
            if (j >= 9999) continue;
            if (j < 0) j += L.n;
            if (j >= 0 && j < L.n) { L.gate_fast[k] = L.gate_slow[k] = L.x[j]; }
        }
    }
    float sum = 0.0f; int cnt = 0;
    for (size_t k = 0; k < K; ++k) {
        L.gate_g[k] = 1.0f;
        if (k >= state_prior_gated_by_.size() || state_prior_gated_by_[k] >= 9999.0) continue;
        int j = int(state_prior_gated_by_[k]);
        if (j < 0) j += L.n;
        if (j < 0 || j >= L.n) continue;
        L.gate_fast[k] += (1.0f / 25.0f) * (L.x[j] - L.gate_fast[k]);     // 0.5 s: the stride averaged out
        L.gate_slow[k] += (1.0f / 100.0f) * (L.x[j] - L.gate_slow[k]);    // 2 s
        const float d = L.gate_fast[k] - L.gate_slow[k];
        L.gate_var[k] += (1.0f / 1500.0f) * (d * d - L.gate_var[k]);      // 30 s: the change's own typical size
        const float rms = std::sqrt(L.gate_var[k]) + 1e-6f;
        L.gate_g[k] = std::clamp(1.0f - std::fabs(d) / rms, 0.0f, 1.0f);
        sum += L.gate_g[k]; ++cnt;
    }
    gate_mean_ = cnt ? sum / float(cnt) : 1.0f;
    // the target's gate (state_prior_target_gated_by): the gating element's size against its own running RMS
    if (!state_prior_target_gated_by_.empty()) {
        if (L.tgate.size() != K) { L.tgate.assign(K, 1.0f); L.tgate_var.assign(K, 0.0f); }
        for (size_t k = 0; k < K; ++k) {
            L.tgate[k] = 1.0f;
            if (k >= state_prior_target_gated_by_.size() || state_prior_target_gated_by_[k] >= 9999.0) continue;
            int j = int(state_prior_target_gated_by_[k]);
            if (j < 0) j += L.n;
            if (j < 0 || j >= L.n) continue;
            const float v = L.x[j];
            L.tgate_var[k] += (1.0f / 1500.0f) * (v * v - L.tgate_var[k]);
            if (k < state_prior_target_gate_cos_.size() && state_prior_target_gate_cos_[k] > 0.0) {
                // geometric: the closing speed's factor, cos of the error (in radians), floored at 0
                const double c = std::max(0.0, std::cos(double(v) * state_prior_target_gate_cos_[k]));
                L.tgate[k] = float(std::pow(c, state_prior_target_gate_pow_));
            } else {
                const float rms = std::sqrt(L.tgate_var[k]) + 1e-6f;
                L.tgate[k] = std::clamp(1.0f - std::fabs(v) / rms, 0.0f, 1.0f);
            }
            if (k < state_prior_target_gate_reach_.size() && state_prior_target_gate_reach_[k] < 9999.0) {
                // turn before you arrive: the error must be turnable in the time left to the target
                int jr = int(state_prior_target_gate_reach_[k]);
                if (jr < 0) jr += L.n;
                if (jr >= 0 && jr < L.n) {
                    const float e = std::fabs(v);
                    const float reach = e > 1e-6f ? std::clamp(float(state_prior_target_gate_reach_k_) * std::max(0.0f, L.x[jr]) / e, 0.0f, 1.0f) : 1.0f;
                    L.tgate[k] = std::min(L.tgate[k], reach);
                }
            }
        }
    }
}

// GROW ON RESTORE (state_grow_at): insert k zero state elements at index g of every n-sized member of the leg.
// Zero rows of A = no authority identified; zero columns of C / Cp / Cdep = no feedback from the new sense; zero rows
// and columns of Bx = no state dynamics.  The old elements keep what they learned, at their shifted positions.
void MotorEPMv2::grow_leg(Leg& L, int g, int k) {
    const int n0 = L.n, n1 = n0 + k;
    g = std::clamp(g, 0, n0);
    auto rows = [&](Eigen::MatrixXf& M) {           // insert k zero ROWS at g (n0 x c -> n1 x c)
        if (M.rows() != n0) return;
        Eigen::MatrixXf R = Eigen::MatrixXf::Zero(n1, M.cols());
        R.topRows(g) = M.topRows(g); R.bottomRows(n0 - g) = M.bottomRows(n0 - g); M = R; };
    auto cols = [&](Eigen::MatrixXf& M) {           // insert k zero COLUMNS at g (r x n0 -> r x n1)
        if (M.cols() != n0) return;
        Eigen::MatrixXf R = Eigen::MatrixXf::Zero(M.rows(), n1);
        R.leftCols(g) = M.leftCols(g); R.rightCols(n0 - g) = M.rightCols(n0 - g); M = R; };
    auto vec = [&](Eigen::VectorXf& v) {
        if (v.size() != n0) return;
        Eigen::VectorXf R = Eigen::VectorXf::Zero(n1);
        R.head(g) = v.head(g); R.tail(n0 - g) = v.tail(n0 - g); v = R; };
    rows(L.A); rows(L.Bx); cols(L.Bx); cols(L.C); cols(L.Cp); cols(L.Cdep);
    vec(L.b); vec(L.x); vec(L.prev_x); vec(L.pulse_x0); vec(L.pulse_dplus);
    for (auto& bk : L.banks) {
        rows(bk.A); rows(bk.Bx); cols(bk.Bx); cols(bk.C);
        if (bk.b.size() == n0) vec(bk.b);
    }
    L.n = n1;
    std::fprintf(stderr, "  MotorEPMv2 %s: the state grew %d -> %d, %d unidentified element(s) inserted at %d\n",
                 id_.c_str(), n0, n1, k, g);
}

void MotorEPMv2::handle_proprio(int leg, MessagePtr payload) {
    if (!input_allowed(payload->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(payload);
    if (!pt || pt->values.size() == 0) return;
    int n = int(pt->values.size());
    ensure_leg_init(leg, n);
    Leg& L = legs_[leg];
    if (L.n != n && state_grow_at_ >= 0 && n > L.n) grow_leg(L, state_grow_at_, n - L.n);
    if (L.n != n) return;            // dimensionality must be stable
    L.x = pt->values;
    // Capture the spawn pose (first frame = body standing) as the postural rest
    // target — pos=0 is NOT standing (knee rests near pos −0.27).  State layout
    // is [pos,act,delta] per joint → joint j position at index 3j.
    if (!L.rest_captured && n >= 3 * motor_dim_) {
        L.rest_pos = Eigen::VectorXf::Zero(motor_dim_);
        for (int j = 0; j < motor_dim_; ++j) L.rest_pos[j] = L.x[3 * j];
        // Spider stance: override the knee (last joint) rest with the tuck target
        // so postural tone drives the body into the statically-stable spider pose.
        if (knee_tuck_target_ > -90.0)
            L.rest_pos[motor_dim_ - 1] = float(knee_tuck_target_);
        // Crouch the femur too: hip2 (joint 1) rests at the extended spawn pose by default, giving
        // it no leverage to lift/load.  A hip2 tuck flexes it into a crouch so the swing can work.
        if (hip2_tuck_target_ > -90.0 && motor_dim_ >= 2)
            L.rest_pos[1] = float(hip2_tuck_target_);
        L.rest_captured = true;
    }
    L.fresh = true;
}

void MotorEPMv2::tick(uint64_t tick_id) {
    apply_pending_gains();   // PART IV gain socket — lands between-tick, never mid-tick
    int m = motor_dim_;

    // ---- Gate 2 coupling wean: deterministic tick-scheduled linear fade of the imposed
    // Kuramoto coupling → the learned keyframe map takes over the coordination.  Function of
    // tick_id only, so clone-determinism holds.  Disabled (fade_start<0) ⇒ coupling stays flat.
    coupling_eff_ = float(coupling_gain_);
    if (coupling_fade_start_ >= 0 && coupling_fade_end_ > coupling_fade_start_) {
        float f = 1.0f;
        if (int64_t(tick_id) >= coupling_fade_end_)        f = 0.0f;
        else if (int64_t(tick_id) > coupling_fade_start_)
            f = 1.0f - float(int64_t(tick_id) - coupling_fade_start_)
                     / float(coupling_fade_end_ - coupling_fade_start_);
        coupling_eff_ = float(coupling_gain_) * f;
    }
    // Gate 2 (coherent-scaffold wean): fade the CPG-phase rhythm drive so the learned keyframe
    // objective takes over.  Function of tick_id only → clone-deterministic.
    rhythm_scale_ = 1.0f;
    if (rhythm_fade_start_ >= 0 && rhythm_fade_end_ > rhythm_fade_start_) {
        if (int64_t(tick_id) >= rhythm_fade_end_)        rhythm_scale_ = 0.0f;
        else if (int64_t(tick_id) > rhythm_fade_start_)
            rhythm_scale_ = 1.0f - float(int64_t(tick_id) - rhythm_fade_start_)
                                 / float(rhythm_fade_end_ - rhythm_fade_start_);
    }

    // ---- Gate 0 reset-masking bookkeeping (reward-free instrumentation) ----
    // Slow EMA of the per-tick disruption indicator (set by handle_event when a
    // miss/reset arrived this tick): rises while the body keeps falling/respawning,
    // decays toward 0 as the upright prior holds the bout.  ticks_since_reset_
    // counts up between disruptions so consumers can mask the post-reset transient.
    {
        const float hit = reset_hit_this_tick_ ? 1.0f : 0.0f;
        if (!reset_rate_init_) { reset_rate_ema_ = hit; reset_rate_init_ = true; }
        else reset_rate_ema_ += kResetRateAlpha * (hit - reset_rate_ema_);
        if (!reset_hit_this_tick_) ++ticks_since_reset_;   // stays 0 on the reset tick itself
        reset_hit_this_tick_ = false;
    }

    // ---- Chassis-height homeostat (module-level, body-wide signal) ----
    // Slow integral drives a tuck-deepening knee bias toward height_k × the
    // tallest chassis height the body has discovered.  The body finds its own
    // ceiling (no hand-set height); the bias fights the G6DOF spring sag that the
    // joint-angle postural reflex cannot see.  Applied per-leg below the loop.
    // Height defense is a STANDING reflex: at rest it fights the G6DOF sag to stand
    // tall (Gate 0).  But while walking/climbing a lift bias hoists the legs off the
    // terrain and loses traction — on an incline the belly must ride LOW to climb
    // (measured 2026-07-23: homeo OFF clears the hump z→4.1; homeo ON winds up and
    // stalls at ~2.6, lifting the legs off the slope).  So fade the reflex out with
    // forward progress: rest_frac 1 at rest → 0 while cruising.  This also anti-winds-up
    // (no integration while moving), so a wound-up bias can't accumulate on the ramp.
    height_rest_frac_ = std::clamp(1.0f - fwd_progress_ema_ / kHeightMoveSuppVel, 0.0f, 1.0f);
    // ---- HOMEOSTAT LEAK (2026-07-26) -------------------------------------------------
    // The inversion-forgetting failure was NOT excess plasticity — it was ASYMMETRIC
    // plasticity.  height_bias and amp_gain both wound fast in one direction and could not
    // come back: amp_gain only unwinds when amp_ema EXCEEDS its target (which after an
    // excursion it may never do), and height_bias is multiplied by height_rest_frac, which
    // goes to 0 while moving — so walking literally froze it.  Both are rectifying.
    //
    // A leak makes their memory FINITE BY CONSTRUCTION: x += k*err - lambda*x.  No regime
    // classifier, no uprightness signal, no snapshot, no supervisor deciding which state is
    // worth keeping — just a forgetting rate.  For low-level motor state that is the right
    // property: learn fast, forget fast.  (An earlier upright-GATE attempt froze these
    // instead, which also froze the 40x amplitude escalation that is what rights the robot
    // — protecting the walk by lesioning the escape.  A leak has no such failure mode: the
    // wind is never blocked, it just does not persist.)
    //
    // The rate is expressed in STRIDE CYCLES off the body's own measured omega, so it
    // tracks whatever frequency the body settles at instead of being a tuned tick count.
    float homeo_leak = 0.0f;
    leak_amp_ = 0.0f; leak_h_ = 0.0f;
    if (homeo_leak_cycles_ > 0.0) {
        const float period = (std::fabs(body_omega_) > 1e-4f)
                           ? (2.0f * float(M_PI) / std::fabs(body_omega_))
                           : kLeakFallbackPeriod;   // no rhythm token yet — measured stride
        homeo_leak = std::clamp(1.0f / (float(homeo_leak_cycles_) * period), 0.0f, 0.5f);
        // WHEN TO STOP FORGETTING (2026-07-26, operator-discovered, two observations).
        // A constant leak is wrong: the integrator wind-up is not only damage, it is the
        // ESCALATION that gets the body out of trouble.  Two separate cases were found by
        // hand, and they need DIFFERENT treatment per integrator:
        //
        //  (1) INVERTED on a 30-degree wall.  With leak=5 the robot could not escape at all
        //      (measured 0/4 vs 2/4 with the leak off); setting leak=0 let effort accumulate
        //      until it got out, then leak=5 restored the walk quickly.  Both integrators
        //      should accumulate here — the posture itself is invalid.
        //  (2) UPRIGHT but BLOCKED at a slanted wall.  The robot "no longer learns how to
        //      climb — it stays in the same gait it was using on the flat."  Here a posture
        //      gate alone does nothing, because the body IS upright.  Effort must escalate.
        //      BUT height_bias must NOT accumulate on a slope: that is precisely the refuted
        //      windup where hip2 lifts the legs off the incline (measured: progress-gating
        //      BOTH integrators cost hump traversal 6.09 -> 4.84).
        //
        // Hence two effective rates.  amp_gain (effort) stops forgetting whenever the agent
        // is FAILING — bad posture or no progress.  height_bias (posture bias) stops
        // forgetting only when the posture is invalid, so a stall on a hill cannot readmit
        // the windup.  Forgetting is a luxury of success; escalation is the response to
        // failure; and which state may escalate depends on what that state means.
        leak_amp_ = homeo_leak;   // effort escalation
        leak_h_   = homeo_leak;   // posture bias
        const bool bad_posture = (homeo_leak_upright_only_ > 0.0
                                  && upright_ < float(homeo_leak_upright_only_));
        if (bad_posture) { leak_amp_ = 0.0f; leak_h_ = 0.0f; }
        // Stall suppresses ONLY the effort leak (see case 2).
        if (homeo_leak_progress_gate_ > 0.0) leak_amp_ *= (1.0f - height_rest_frac_);
    }
    homeo_leak_eff_ = leak_amp_;   // diag: the EFFORT forgetting rate actually applied

    if (height_homeo_gain_ > 0.0 && chassis_h_max_ > 1e-4f) {
        // Setpoint fraction: fixed by config, or discovered from belly grounding.
        if (height_k_eff_ < 0.0f) height_k_eff_ = float(height_k_);
        if (height_ground_gain_ > 0.0) {
            const bool grounded = (chassis_h_ < kHeightGroundThresh);
            // Rise fast on contact, decay slowly back toward the configured floor.  The
            // asymmetry is the point: grounding is evidence the target is too low, while
            // NOT grounding is only weak evidence it is too high.
            // ⚠ ANTI-WINDUP GATE (height_windup_guard).  The asymmetry above is sound
            // when grounding is INTERMITTENT and pathological when it is not: at ~5 %
            // grounding duty the 20:1 ratio still ratchets net-upward, so a body that
            // settles near the threshold walks its setpoint to kHeightKMax and stays
            // there.  Measured on the measured body (ledger 2026-09-13): height_k_eff
            // 0.56 -> 0.92 on 3/3 seeds while cad's never left 0.300, and the chassis
            // lurched to 2.2-2.7x its settled height getting there.
            //
            // THE GATE IS THE DESIGN, the magnitude is untouched.  Raise the target only
            // while the lift is NOT already trying: if height_bias_ is positive the
            // homeostat is ALREADY commanding hip2 up and the belly is still down, which
            // is evidence the target is UNREACHABLE, not that it is too low.  Raising it
            // then only winds an integrator that is already doing everything it can.
            //
            // Zero is a NEUTRAL point, not a tuned threshold -- height_bias_ is signed
            // lift authority about neutral -- so this adds no constant fitted to a
            // signal's scale (prohibition 5).  Grounded-and-already-lifting HOLDS: it
            // neither raises (futile) nor decays (the belly really is down).
            const bool lift_already_trying =
                (height_windup_guard_ > 0.0) && (height_bias_ > 0.0f);
            // ⚠ UNREACHABLE MUST DECAY, NOT HOLD.  The first version of this gate only
            // SUPPRESSED the rise, and it was measured: the ratchet stopped
            // (height_k_eff 0.92 -> ~0.49 on 3/3 seeds) and the chassis lurch did not
            // change at all (peak 0.118/0.113/0.128 against a base of
            // 0.118/0.122/0.148).  Holding parks the setpoint at whatever it had already
            // climbed to before the lift engaged, and the integrator goes on winding
            // against it.  Grounded WHILE ALREADY LIFTING is positive evidence the
            // target is too HIGH to reach, so the honest response is to lower it -- the
            // same decay the not-grounded branch uses, for the same reason.
            if (grounded && !lift_already_trying) {
                height_k_eff_ += float(height_ground_gain_) * (kHeightKMax - height_k_eff_);
            } else {
                height_k_eff_ -= float(height_ground_gain_) * 0.05f * (height_k_eff_ - float(height_k_));
            }
            height_k_eff_ = std::clamp(height_k_eff_, float(height_k_), kHeightKMax);
        } else {
            height_k_eff_ = float(height_k_);
        }
        float tgt = height_k_eff_ * chassis_h_max_;
        float dh = float(height_homeo_gain_) * (tgt - chassis_h_ema_);
        // (a) UPRIGHT GATE.  While the body is not upright the height setpoint is
        // meaningless — the belly rangefinder is not looking at the ground the robot
        // stands on — so integrating here only poisons a reflex that will be needed
        // later.  MEASURED (2026-07-26 inversion repro): an inverted episode rails
        // height_bias to a clamp and it NEVER returns, and forward progress after
        // self-righting stays negative for 7200+ ticks.
        if (homeo_upright_gate_ > 0.0 && upright_ < float(homeo_upright_gate_)) dh = 0.0f;
        // (b) ASYMMETRIC WINDUP FADE.  height_rest_frac was applied to the whole
        // integration: that stopped windup while moving (the incline fix, kept) but ALSO
        // made a railed bias unable to UNWIND while walking — so the more the robot tried
        // to walk, the longer it stayed broken.  Fade only the winding direction.
        if (height_unwind_free_ > 0.0) {
            const bool winding = (dh * height_bias_) > 0.0f
                              || std::fabs(height_bias_) < 1e-6f;   // from neutral = winding
            height_bias_ += winding ? dh * height_rest_frac_ : dh;
        } else {
            height_bias_ += dh * height_rest_frac_;                 // legacy
        }
        height_bias_ -= leak_h_ * height_bias_;       // forget toward neutral lift
        height_bias_ = std::clamp(height_bias_, kHeightBiasMin, kHeightBiasMax);
    }

    // ---- Panic pathway (Stage 2): smooth hysteresis switch from distress ----
    // Above panic_on the gait is overridden by decoupled flailing (escape a wedge);
    // below panic_off it resumes.  panic_ ramps smoothly so the transition isn't a
    // jerk.  pe ∈ [0,1] is the effective override applied to the gait knobs below.
    if (panic_strength_ > 0.0) {
        // INVERSION PANIC (conf_panic_upright; Tegotae plan 7.23): on its back is unambiguous, so it does not wait
        // for the stall accumulator.  Below the threshold panic latches; it releases only when the body is
        // upright again AND distress has fallen.  Default -2 = never (the original latch, byte-identical).
        const bool inverted_now = conf_panic_upright_ > -1.5 && upright_ < float(conf_panic_upright_);
        if (!panic_latched_ && (distress_ > float(panic_on_) || inverted_now))  panic_latched_ = true;
        else if (panic_latched_ && distress_ < float(panic_off_) && !inverted_now) panic_latched_ = false;
    } else {
        panic_latched_ = false;
    }
    panic_ += kPanicRampAlpha * ((panic_latched_ ? 1.0f : 0.0f) - panic_);
    panic_ = std::clamp(panic_, 0.0f, 1.0f);
    const float pe = panic_ * float(panic_strength_);   // effective panic override
    // Push-reflex oscillator — advance a LOW-frequency phase (survives the servo /
    // spring low-pass that turns per-tick noise into mere jitter).
    if (pe > 0.001f) {
        panic_phase_ += 2.0f * float(M_PI) * float(panic_push_hz_) / 60.0f;   // ~60 Hz tick
        if (panic_phase_ > 2.0f * float(M_PI)) panic_phase_ -= 2.0f * float(M_PI);
    }

    // ---- PRE-PASS: per-leg oscillator phase (needed by ALL legs before the
    // coupling can be computed for any one).  Phase from the knee proprio:
    // φ = atan2(knee_Δ · scale, knee_pos − knee_ema), advancing through the cycle.
    // 2026-08-03 — UNGATED.  This pre-pass used to run only when some CONSUMER of the
    // phase was active (coupling / stroke / steer / amp-homeostat / heading / nav).  On the
    // pure_hk tier every one of those is 0, so L.phase never updated, stayed at 0, and
    // gait_coherence() returned EXACTLY 0.000 — because with gait_phase=[0,pi,pi,0] the four
    // unit vectors cancel precisely.  That reads as "the legs are perfectly uncoordinated"
    // when in fact nothing was measured: removing the scaffolds silently removed the
    // instrument for the operator's central question ("do the legs work together?").
    // The pre-pass only writes L.phase / L.knee_ema (the amplitude homeostat inside stays
    // separately gated), so running it always is behaviourally inert — VERIFIED BY
    // MEASUREMENT on both the deployed and pure_hk arms, not by argument.
    {
        float amp_sum = 0.0f; int amp_n = 0;
        const bool homeo_gated = (homeo_upright_gate_ > 0.0
                                  && upright_ < float(homeo_upright_gate_));
        for (int leg = 0; leg < n_legs_; ++leg) {
            Leg& L = legs_[leg];
            if (!L.initialized || L.n < 3 * m) continue;
            int pj = (phase_joint_ >= 0 && phase_joint_ < m) ? phase_joint_ : (m - 1);
            float kp = L.x[3 * pj];               // phase-source joint position (default knee = m-1)
            float kd = L.x[3 * pj + 2];           // phase-source joint delta (velocity proxy)
            L.knee_ema = (1.0f - kKneeEmaAlpha) * L.knee_ema + kKneeEmaAlpha * kp;
            // Low-pass the velocity arm.  alpha is the smoothing WEIGHT on the new sample,
            // so phase_vel_smooth = 0 keeps the raw delta exactly (byte-identical guard) and
            // larger values average over more ticks.  Applied to the delta only.
            if (phase_vel_smooth_ > 0.0 && leg < 8) {
                const float a = 1.0f / (1.0f + float(phase_vel_smooth_));
                phase_vel_ema_[leg] = (1.0f - a) * phase_vel_ema_[leg] + a * kd;
                kd = phase_vel_ema_[leg];
            }
            float vx = kp - L.knee_ema, vy = kd * kPhaseVelScale;
            // Symmetric variant: the SAME kernel on both arms => rigid rotation of the
            // phase vector, so monotonicity improves without warping where in the cycle
            // the stroke lands.  See the header note on why the y-arm-only version failed.
            if (phase_sym_smooth_ > 0.0 && leg < 8) {
                const float a = 1.0f / (1.0f + float(phase_sym_smooth_));
                if (!phase_sym_init_[leg]) {
                    phase_pos_ema_[leg] = vx; phase_vel_ema_[leg] = vy;
                    phase_sym_init_[leg] = true;
                }
                phase_pos_ema_[leg] = (1.0f - a) * phase_pos_ema_[leg] + a * vx;
                phase_vel_ema_[leg] = (1.0f - a) * phase_vel_ema_[leg] + a * vy;
                vx = phase_pos_ema_[leg]; vy = phase_vel_ema_[leg];
            }
            const float phase_new = std::atan2(vy, vx);
            // COUPLING HEALTH (operator asked for coupling as a live metric).  A real
            // oscillator advances monotonically; measure how much of the time this one
            // runs BACKWARDS.  A high retrograde fraction means L.phase is jitter rather
            // than rhythm, and the Kuramoto term is chasing noise -- which is the
            // operator's "micro footfalls tripping the coupling too rapidly", located at
            // the knee-derived phase rather than at the contacts.
            {
                float d = phase_new - L.phase_prev;
                while (d >  float(M_PI)) d -= 2.0f * float(M_PI);
                while (d < -float(M_PI)) d += 2.0f * float(M_PI);
                phase_freq_diag_  = (1.0f - kCommitPrecAlpha) * phase_freq_diag_
                                  + kCommitPrecAlpha * d;
                phase_retro_diag_ = (1.0f - kCommitPrecAlpha) * phase_retro_diag_
                                  + kCommitPrecAlpha * (d < 0.0f ? 1.0f : 0.0f);
                L.phase_prev = phase_new;
            }
            L.phase = phase_new;
            // P4 arm 2: rotate the consumed phase by the touchdown-consistency offset.
            // Retro/prev accounting above stays on the RAW readout; td_off_ ≡ 0 when
            // phase_td_pull = 0, so the gain-0 guard is exact.
            if (leg < 8 && td_off_[leg] != 0.0f) {
                float pr = phase_new + td_off_[leg];
                while (pr >  float(M_PI)) pr -= 2.0f * float(M_PI);
                while (pr < -float(M_PI)) pr += 2.0f * float(M_PI);
                L.phase = pr;
            }
            // ---- P1 SHADOW PHASES (zero authority; see the header block) -------------
            if (leg < 8) {
                const float f = kp - L.knee_ema;             // the leg's own knee coordinate
                // A: per-leg PLL.  Hysteresis up-crossing → period → ω → integrate + pull.
                shA_amp_[leg] = (1.0f - kShAmpAlpha) * shA_amp_[leg]
                              + kShAmpAlpha * std::fabs(f);
                const float hys = kShHysFrac * shA_amp_[leg];
                ++shA_tsu_[leg];
                bool crossed = false;
                if (shA_below_[leg] && f > hys) {
                    if (shA_period_[leg] <= 0.0f) shA_period_[leg] = float(shA_tsu_[leg]);
                    else shA_period_[leg] = (1.0f - kShPeriodAlpha) * shA_period_[leg]
                                          + kShPeriodAlpha * float(shA_tsu_[leg]);
                    shA_tsu_[leg] = 0; shA_below_[leg] = 0; crossed = true;
                } else if (!shA_below_[leg] && f < -hys) {
                    shA_below_[leg] = 1;
                }
                if (shA_period_[leg] > 1.0f) {
                    const float wt = std::clamp(2.0f * float(M_PI) / shA_period_[leg],
                                                2.0f * float(M_PI) / 400.0f,
                                                2.0f * float(M_PI) / 8.0f);
                    if (shA_omega_[leg] <= 0.0f) shA_omega_[leg] = wt;   // seed, don't lag
                    else shA_omega_[leg] += kShOmegaLp * (wt - shA_omega_[leg]);
                }
                if (shA_omega_[leg] > 0.0f) {
                    shA_phi_[leg] += shA_omega_[leg];
                    if (crossed) {
                        float err = (shA_phi_[leg] > float(M_PI))
                                  ? (2.0f * float(M_PI) - shA_phi_[leg]) : (-shA_phi_[leg]);
                        shA_phi_[leg] += kShPhaseLock * err;
                    }
                    shA_phi_[leg] = std::fmod(shA_phi_[leg], 2.0f * float(M_PI));
                    if (shA_phi_[leg] < 0.0f) shA_phi_[leg] += 2.0f * float(M_PI);
                }
                // B: shared CPG reference + this leg's learned offset.
                if (cpg_seen_ && leg < int(gait_phase_.size())) {
                    float pb = cpg_phase_ + float(gait_phase_[leg]);
                    pb = std::fmod(pb, 2.0f * float(M_PI));
                    if (pb < 0.0f) pb += 2.0f * float(M_PI);
                    shB_phi_[leg] = pb;
                }
                // C: symmetric filter + delay compensation (τ = (1−a)/a, ω from A).
                {
                    const float cvx = kp - L.knee_ema, cvy = kd * kPhaseVelScale;
                    if (!shC_init_[leg]) { shC_pos_[leg] = cvx; shC_vel_[leg] = cvy; shC_init_[leg] = 1; }
                    shC_pos_[leg] = (1.0f - kShFilterA) * shC_pos_[leg] + kShFilterA * cvx;
                    shC_vel_[leg] = (1.0f - kShFilterA) * shC_vel_[leg] + kShFilterA * cvy;
                    const float tau = (1.0f - kShFilterA) / kShFilterA;
                    float pc = std::atan2(shC_vel_[leg], shC_pos_[leg])
                             + (shA_omega_[leg] > 0.0f ? shA_omega_[leg] * tau : 0.0f);
                    pc = std::fmod(pc, 2.0f * float(M_PI));
                    if (pc < 0.0f) pc += 2.0f * float(M_PI);
                    shC_phi_[leg] = pc;
                }
                // Retro fractions — the same read phase_retro_diag_ gives the incumbent.
                if (sh_prev_init_[leg]) {
                    auto retro = [](float now, float prev) {
                        float d = now - prev;
                        while (d >  float(M_PI)) d -= 2.0f * float(M_PI);
                        while (d < -float(M_PI)) d += 2.0f * float(M_PI);
                        return d < 0.0f ? 1.0f : 0.0f;
                    };
                    shA_retro_ = (1.0f - kCommitPrecAlpha) * shA_retro_
                               + kCommitPrecAlpha * retro(shA_phi_[leg], shA_prev_[leg]);
                    shB_retro_ = (1.0f - kCommitPrecAlpha) * shB_retro_
                               + kCommitPrecAlpha * retro(shB_phi_[leg], shB_prev_[leg]);
                    shC_retro_ = (1.0f - kCommitPrecAlpha) * shC_retro_
                               + kCommitPrecAlpha * retro(shC_phi_[leg], shC_prev_[leg]);
                }
                shA_prev_[leg] = shA_phi_[leg];
                shB_prev_[leg] = shB_phi_[leg];
                shC_prev_[leg] = shC_phi_[leg];
                sh_prev_init_[leg] = 1;
            }
            // amplitude homeostat: phase-vector magnitude = oscillation amplitude.
            // Slow integral regulator drives amp_gain so amp_ema → amp_target.
            //
            // ⚠ amp_ema itself is UNGATED as of 2026-08-03.  It used to update only when
            // amp_homeo_gain>0, i.e. only when a CONSUMER wanted it — so on the pure_hk
            // tier it stayed 0 forever.  That silently broke the inter-leg PLV, whose
            // frozen-body gate is "is this leg actually oscillating?" and reads amp_ema:
            // every arm reported plv support 0 and a PLV of 0.000, which looks exactly
            // like "no coordination" and is in fact "no measurement".  Third instance of
            // an instrument gated on the thing being ablated; the estimate is now always
            // computed and only its CONSUMERS stay gated.
            {
                float amp = std::sqrt(vx * vx + vy * vy);
                L.amp_ema = (1.0f - kAmpEmaAlpha) * L.amp_ema + kAmpEmaAlpha * amp;
            }
            if (amp_homeo_gain_ > 0.0 || amp_seek_rate_ > 0.0) {
                float amp = std::sqrt(vx * vx + vy * vy);
                amp_sum += amp; ++amp_n;          // for the CoT amplitude search
                if (amp_homeo_gain_ > 0.0) {
                    // UPRIGHT GATE.  While not upright the body cannot reach amp_target at
                    // all, so this integrator winds to its rail and STAYS there — measured
                    // 0.10 (its floor) -> 2.9..4.3 across an inverted episode, never
                    // returning, which is the "movements are exaggerated" symptom.  Freeze
                    // the integrator; the measurement EMA above keeps tracking so it is
                    // current the moment the body is upright again.
                    // POSE HOLD (homeo_pose_hold, 2026-11-18): while a planner owns the legs through the pose
                    // socket the gait's oscillation is not the body's motion, so this regulator would wind
                    // to its ceiling against a target it cannot reach.  Its authority to learn is the gait's
                    // own share of the command; at full engage the gain is held where it stood.
                    const bool pose_hold = homeo_pose_hold_ > 0.0 && pose_seen_ && pose_engage_ > 0.0f;
                    const float own = pose_hold ? (1.0f - pose_engage_) : 1.0f;
                    if (!homeo_gated) {
                        if (pose_hold) L.amp_gain += float(amp_homeo_gain_) * own * (float(amp_target_) - L.amp_ema);
                        else           L.amp_gain += float(amp_homeo_gain_) * (float(amp_target_) - L.amp_ema);
                    }
                    // Forget toward kAmpGainMin, i.e. MINIMUM AUTHORITY.  Unity (1.0) was
                    // tried first as the "semantically neutral" value for a gain and it cost
                    // real performance (net_z 4.75 -> 3.6, straight 0.74 -> 0.56-0.61,
                    // tilt_sd up, and falls at a 2-cycle rate): normal walking pins this
                    // integrator at its floor, so a pull toward unity fights the regulator
                    // every tick.  Semantically neutral is not behaviourally neutral — the
                    // right target is the least-intervention end of the range, where the leak
                    // AGREES with the homeostat in normal operation and only bites after an
                    // excursion.  Applied even when gated so a wound value always decays.
                    if (pose_hold) L.amp_gain -= leak_amp_ * own * (L.amp_gain - kAmpGainMin);
                    else           L.amp_gain -= leak_amp_ * (L.amp_gain - kAmpGainMin);
                    L.amp_gain = std::clamp(L.amp_gain, kAmpGainMin, kAmpGainMax);
                }
            }
        }
        if (amp_n > 0) cur_amp_ = amp_sum / float(amp_n);
    }

    // ---- STUCK→EXPLORE desire: detect a sustained forward-progress stall (compliant —
    // fwd_v EMA, no god's-eye position) and ramp a boost that amplifies the exploration
    // channels below (explore_noise + the coord phase-search σ) so the gait discovers a
    // push.  Self-terminating: decays the instant fwd progress resumes.  0 = off (no boost
    // → both channels use their base scale → byte-identical).
    // progress→COMMIT (lever C) shares this fwd_progress_ema_ stall detector (inverted).
    // The height homeostat also reads it (to fade its lift out while moving).
    if (stuck_explore_gain_ > 0.0 || progress_commit_gain_ > 0.0 || height_homeo_gain_ > 0.0) {
        fwd_progress_ema_ = (1.0f - kFwdProgressAlpha) * fwd_progress_ema_
                          + kFwdProgressAlpha * fwd_v_;
    }
    // ── fwd_v RESONANCE.  An adaptive-frequency Hopf oscillator entrained BY forward
    // velocity: it does not impose a rhythm, it LEARNS the frequency at which the body
    // already propels itself.  That matters because fwd_v is the one signal the operator
    // trusts -- foot contacts were measured to be a poor proxy for a step, and the
    // knee-derived L.phase is what the coupling currently rides.
    //   Input is centred (fwd_v minus its own slow mean) and divided by its own running
    // spread, so the entrainment strength is dimensionless and nothing is tuned to fwd_v's
    // magnitude.  Frequency adapts on a ~2000-tick timescale, far slower than a stride, so
    // it tracks the body's rhythm rather than individual strides.
    {
        const float fin = fwd_v_ - fwd_progress_ema_;
        if (res_in_spread_ <= 0.0f) res_in_spread_ = std::fabs(fin);
        res_in_spread_ = (1.0f - kCommitPrecAlpha) * res_in_spread_
                       + kCommitPrecAlpha * std::fabs(fin);
        const float F = fin / (res_in_spread_ + 1e-6f);
        // Seed the frequency from the legs' OWN measured phase rate rather than a chosen
        // constant, so the oscillator starts in the right basin (doctrine §5).
        if (res_w_ <= 0.0f && phase_freq_diag_ > 1e-4f) res_w_ = phase_freq_diag_;
        if (res_w_ > 0.0f) {
            const float r = std::sqrt(res_x_ * res_x_ + res_y_ * res_y_);
            const float dx = kResGamma * (1.0f - r * r) * res_x_ - res_w_ * res_y_ + kResEps * F;
            const float dy = kResGamma * (1.0f - r * r) * res_y_ + res_w_ * res_x_;
            res_x_ += dx; res_y_ += dy;
            // Righetti/Ijspeert frequency adaptation: the input pulls omega toward the
            // driving frequency.  This is the "find the resonance" step.
            res_w_ = std::clamp(res_w_ - kResWAlpha * F * res_y_ / std::max(r, 1e-3f),
                                0.005f, 1.2f);
            res_amp_ema_ = (1.0f - kCommitPrecAlpha) * res_amp_ema_ + kCommitPrecAlpha * r;
        }
    }
    if (stuck_explore_gain_ > 0.0) {
        if (fwd_progress_ema_ < kStuckVelThresh) {
            if (stuck_ticks_ < kStuckWindowTicks * 20) ++stuck_ticks_;   // cap the counter
        } else {
            stuck_ticks_ = 0;
        }
        if (stuck_ticks_ >= kStuckWindowTicks)
            stuck_boost_ = std::min(1.0f, stuck_boost_ + kStuckBoostRise);
        else
            stuck_boost_ = std::max(0.0f, stuck_boost_ - kStuckBoostDecay);
    } else {
        stuck_boost_ = 0.0f;   // ensure inert when the lever is off
    }

    // ---- progress→COMMIT (lever C): the INVERSE of the stall detector.  Sustained HIGH
    // forward progress ramps commit_boost_ up; it damps exploration + adds thrust below.
    // 0 = off → commit_boost_ pinned 0 → byte-identical.
    if (progress_commit_gain_ > 0.0) {
        // ---- 2026-08-05 · COMMIT AS EARNED PRECISION, not a schedule -------------------
        // Commit decides "how much do I trust my current motion vs keep searching", which
        // is a PRECISION, and doctrine §2.3 says precision is a CONTROLLED variable --
        // "a designer picking the crossover point is the anti-pattern".  Three crossover
        // points have now been picked by hand and MEASURED: the original 180/240/90
        // (14% stalled), commit off (20%), and an inverted fast-engage/slow-release
        // (22%).  The hand-tuned original won, which is exactly the situation where the
        // constant should be replaced by the mechanism that ought to set it.
        //
        // The agent's own forward-model residual is that mechanism: commit is EARNED when
        // the body is predicting itself better than it usually does, and released when it
        // is not.  Crucially this can fire INSIDE a 1-2 s burst if the burst is genuinely
        // predictable -- which no fixed 180-tick (3 s) window can ever do, and the
        // mismatch between those timescales is the operator's whole complaint.
        //
        // SCALE-FREE by construction (doctrine §6, "whiten by its own running magnitude"):
        // z is the residual's shortfall against ITS OWN running mean, so nothing here is
        // tuned to tle's absolute size.  cp>1 = predicting better than usual.
        float cp = 1.0f;
        if (commit_prec_gain_ != 0.0) {
            // ⚠ 2026-08-05 · THE ACTIVITY TERM IS NOT OPTIONAL — this was built without it
            // and the operator caught the consequence by eye: commit_prec RISING read as
            // "tentative/unsure" and FALLING as "stepping", the exact inverse of the intent.
            //
            // Because a residual alone measures PREDICTABILITY, and a body that has stopped
            // is trivially predictable.  So: flat ground -> most predictable -> commit
            // hardest -> explore_mult -> 0 -> the noise sustaining the oscillation dies ->
            // it stops; and stopped it stays predictable, so it stays stopped.  A stuck leg
            // or a chassis collision makes the body MORE predictable, not less, which is
            // why the cycle starts exactly there.  Obstacles are unpredictable, so commit
            // stays low and the gait works -- "falls apart on flat ground when the dynamics
            // should be most predictable" is not a paradox, it is the mechanism.
            //
            // This is the freeze trap, and the doctrine entry against it was written THIS
            // MORNING from the leg-lesion data: "on a motor system, prediction error is not
            // a proxy for competence -- ACTIVITY is.  Every 1/(tle+eps) weighting needs an
            // activity term, and the burden is on the proposal to name its own."
            // Ours is amp_ema_mean(): oscillation amplitude, which goes to zero when the
            // thing stops.  Same guard as couple_prec_gain's amp/(tle+eps).
            // CONFIDENCE IS GOAL-RELATIVE.  Without a declared intent it has no meaning,
            // so the lever stays inert rather than falling back on a residual we have
            // measured to ANTI-correlate with moving well.  That is deliberate: a
            // commit_prec_gain with no intent_topic is a no-op, and says so in its diag.
            if (intent_seen_) {
                const float ev = fwd_progress_ema_ - intent_v_;
                const float ew = yaw_rate_ema_     - intent_w_;
                // ⚠ MEASURED DEFECT, 2026-08-05.  The first build summed these RAW and the
                // result was 98% yaw variance: |ew| ran 6.8x |ev| (0.151 vs 0.022) because
                // the forward term is bounded by v* (~0.06) while yaw_rate_ema is unbounded
                // (observed to 0.58).  corr(intent_err, fwd_progress_ema) was -0.002 -- the
                // "am I achieving my intent" scalar carried NO information about forward
                // progress.  And since skid-steer locomotion IS yaw, the error rose exactly
                // when the body walked, so commit shortened precisely when it should hold:
                // stalled ticks 14% -> 32%.  Normalising the SUM (below) is scale-free in
                // aggregate and does nothing about the relative weight of two terms in
                // different units -- that conflation was the bug.
                // Fix per doctrine §5 / CLAUDE.md §0 rule 2: centre out the common mode and
                // normalize each term by ITS OWN running spread before combining, so the
                // mix is set by the body's dynamics rather than by a designer's constant.
                if (ev_spread_ema_ <= 0.0f) ev_spread_ema_ = std::fabs(ev);
                if (ew_spread_ema_ <= 0.0f) ew_spread_ema_ = std::fabs(ew);
                ev_spread_ema_ = (1.0f - kCommitPrecAlpha) * ev_spread_ema_
                               + kCommitPrecAlpha * std::fabs(ev);
                ew_spread_ema_ = (1.0f - kCommitPrecAlpha) * ew_spread_ema_
                               + kCommitPrecAlpha * std::fabs(ew);
                const float zw = float(intent_yaw_gain_) * ew / (ew_spread_ema_ + 1e-6f);
                // ── 2026-08-05, operator UI read: "the error peaks much higher than the
                // amount of velocity lost, and the peaks happen while the robot is actually
                // moving forward."  Both are real, and both are the LIKELIHOOD being wrong
                // rather than the filter needing tuning.  Two corrections, no new constants.
                //
                // (1) THE GOAL IS A HALF-SPACE, NOT A POINT.  A symmetric loss about v*
                //     penalises exceeding the intent exactly as much as falling short, so a
                //     good stride overshoots and the error RISES -- precisely the peaks the
                //     operator saw during forward motion.  A higher loop asking for forward
                //     progress means AT LEAST v*.  Only the shortfall is error; going faster
                //     than asked is not a failure to be explained.  This is the shape of the
                //     preference, not a tuned knob.
                const float zv = std::min(0.0f, ev) / (ev_spread_ema_ + 1e-6f);
                // (2) HEAVY-TAILED, NOT GAUSSIAN.  A quadratic loss IS a Gaussian assumption:
                //     it says a large deviation is near-impossible, so when one happens the
                //     model treats it as overwhelming evidence of incompetence.  With ev
                //     reaching -0.061 against a 0.022 spread, one backward lurch gives
                //     |zv| ~ 2.8 and cp = exp(2.5*z) rails at the 0.2 clamp -- the operator's
                //     "a backwards swing shouldn't hugely penalise the forward".  The robust
                //     answer is a Cauchy/Lorentzian likelihood, whose negative log-likelihood
                //     is log1p(z^2): quadratic near zero (small errors still inform) and
                //     LOGARITHMIC in the tail (a lurch reads as "probably a glitch").  It
                //     also fixes the dynamic range the graph shows -- sqrt() of two terms
                //     each normalized to mean |z| = 1 floors near 1.4 and spikes to 3.7,
                //     compressing the useful region into the bottom third of the axis.
                //     Scale still comes entirely from the running spreads; nothing added.
                // (3) DID THIS STRIDE LOOK LIKE MY STRIDES?  The body's own forward-velocity
                //     waveform, indexed by gait phase and learned online.  Nothing about the
                //     waveform is specified here -- only that it should REPEAT.
                float zr = 0.0f;
                if (intent_rhythm_gain_ > 0.0 && !legs_.empty()) {
                    auto const& L0 = legs_[0];
                    const float ph = (stroke_phase_src_ > 0.0 && L0.step_locked)
                                   ? L0.step_phase : L0.phase;
                    float u = std::fmod(ph, 2.0f * float(M_PI));
                    if (u < 0.0f) u += 2.0f * float(M_PI);
                    const int b = std::min(kFwdProfileBins - 1,
                        int(u / (2.0f * float(M_PI)) * kFwdProfileBins));
                    const float dev = fwd_v_ - fwd_profile_[b];
                    // Learn the profile with a per-bin count-annealed rate (doctrine §5:
                    // count-annealed, not a chosen constant) so early ticks move it fast and
                    // a settled profile stops chasing single strides.
                    const uint32_t n = ++fwd_profile_n_[b];
                    fwd_profile_[b] += dev / float(n < 400u ? n : 400u);
                    if (rhythm_spread_ema_ <= 0.0f) rhythm_spread_ema_ = std::fabs(dev);
                    rhythm_spread_ema_ = (1.0f - kCommitPrecAlpha) * rhythm_spread_ema_
                                       + kCommitPrecAlpha * std::fabs(dev);
                    zr = float(intent_rhythm_gain_) * dev / (rhythm_spread_ema_ + 1e-6f);
                    rhythm_dev_diag_ = std::fabs(dev);
                }
                const float e  = std::log1p(zv * zv + zw * zw + zr * zr);
                if (err_run_ema_ <= 0.0f) err_run_ema_ = e;    // seed, no cold-start spike
                err_run_ema_ = (1.0f - kCommitPrecAlpha) * err_run_ema_ + kCommitPrecAlpha * e;
                // z > 0 = achieving the ASSIGNED task better than its own running average.
                // NOTE z is bounded ABOVE at exactly 1: e >= 0 and err_run_ema_ > 0, so
                // (err_run - e)/err_run <= 1, with equality only at a perfect e == 0.  It is
                // unbounded below.  That asymmetry is real and is why the exponent matters.
                const float z = (err_run_ema_ - e) / (err_run_ema_ + 1e-6f);
                // ── DERIVED, NOT TUNED (doctrine §5; the operator's "this seems like a lot
                // of tuning").  A hand-picked exponent of 2.5 reached the 5.0 clamp at
                // z = ln(5)/2.5 = 0.64, so the top 36% of z's range collapsed onto a single
                // value -- measured as 22% of ticks pinned at cp = 5.0.  Saturation is not a
                // stronger signal, it is a DESTROYED one: inside the rail the mechanism can
                // no longer tell "just achieving" from "achieving spectacularly".
                //   The exponent is not free.  z's own upper bound of 1 must map exactly onto
                // the output's upper bound, which fixes k = ln(kCommitPrecHi).  The clamps
                // being reciprocal then makes the map symmetric in log space: z = +1 -> Hi,
                // z = 0 -> 1 (byte-identical), z = -1 -> Lo.  Nothing left to choose.
                //   commit_prec_gain_ survives ONLY as the A/B lever: 0 = off (cp == 1, the
                // gain-0 guard), 1 = the derived map spanning the full range without ever
                // saturating.  ⚠ Its units therefore CHANGED -- it now multiplies the
                // derived exponent rather than being the exponent.  Pre-existing cprecNN
                // sweep configs carry the old meaning and their numbers do not transfer.
                const float k = float(commit_prec_gain_) * std::log(kCommitPrecHi);
                cp = std::clamp(std::exp(k * z), kCommitPrecLo, kCommitPrecHi);
            }
        }
        commit_prec_diag_ = cp;
        // Predicting well shortens the qualifying window, speeds the ramp and slows the
        // release; predicting badly does the reverse.  cp == 1 => byte-identical.
        const int   eff_window = std::max(1, int(commit_window_ticks_ / cp));
        const float eff_rise   = (1.0f / float(commit_rise_ticks_))  * cp;
        const float eff_decay  = (1.0f / float(commit_decay_ticks_)) / cp;
        if (fwd_progress_ema_ > kCommitVelThresh) {
            if (commit_ticks_ < eff_window * 20) ++commit_ticks_;
        } else {
            commit_ticks_ = 0;
        }
        if (commit_ticks_ >= eff_window)
            commit_boost_ = std::min(1.0f, commit_boost_ + eff_rise);
        else
            commit_boost_ = std::max(0.0f, commit_boost_ - eff_decay);
    } else {
        commit_boost_ = 0.0f;
    }

    // ---- forward-FLOW homeostat (lever D): track flow magnitude + volatility so the
    // stroke can be amplified ∝ magnitude·predictability below.  0 = off (still cheap to
    // keep the EMAs cold; guard so it stays byte-identical when disabled).
    if (forward_flow_gain_ > 0.0) {
        float dev = std::abs(fwd_v_ - flow_ema_);
        flow_ema_     = (1.0f - kFlowEmaAlpha) * flow_ema_     + kFlowEmaAlpha * fwd_v_;
        flow_vol_ema_ = (1.0f - kFlowEmaAlpha) * flow_vol_ema_ + kFlowEmaAlpha * dev;
    } else {
        flow_ema_ = 0.0f; flow_vol_ema_ = 0.0f;
    }

    // ---- Shared C/D factors (computed once per tick, applied at the exploration + stroke
    // sites below).  All 1.0 / 0.0 when both levers are off → byte-identical.
    //   commit (C): explore_mult damps the phase-search σ + noise; stroke gets a thrust add.
    //   flow (D):   flow_quality = magnitude·predictability; amplifies stroke ∝ flow.
    const float commit_amt   = float(progress_commit_gain_) * commit_boost_;      // 0..3
    // ---- 2026-08-04 · THE MISSING INTEGRAL TERM ---------------------------------------
    // The heading controller is P+D only -- a grep for an I term returns nothing.  With a
    // persistent yaw disturbance (which this body HAS: a seed-random skid handedness) a PD
    // settles at a NONZERO steady-state steer, so one side's stroke sits permanently closer
    // to its clamp.  Measured: right legs request 2.10 against a +-1 limit and clip 77% of
    // leg-ticks while the left request 0.70 -- so a turn needing MORE right thrust does
    // nothing and steering authority becomes direction-dependent.  An integrator LEARNS that
    // DC effort and hands it back, freeing the P term for transients.  It targets FUNCTIONAL
    // symmetry (zero net yaw), not amplitude symmetry -- which is what the ledger says any
    // symmetry retry must do, the ~35-lever symmetry family having died on amplitude matching.
    // ⚠ LEAK AND CLAMP ARE MANDATORY: unbounded integrator windup is this codebase's
    // characteristic failure shape (three documented cases).
    if (heading_trim_rate_ != 0.0) {
        const float berr = gb_seen_ ? std::atan2(gb_x_, gb_y_) * 0.318309886f
                                    : -heading_bearing_;
        heading_trim_ += float(heading_trim_rate_) * berr;
        heading_trim_ *= (1.0f - float(heading_trim_leak_));
        heading_trim_  = std::clamp(heading_trim_, -kHeadTrimMax, kHeadTrimMax);
    }
    // ⚠ FLOOR, not zero: "play never abstains" -- fix exploration's OUTPUT, never its right
    // to win.  explore_mult reaching exactly 0.000 is what makes the body frozen-but-
    // confident, and it is the state the operator reads as indecision.  0 = legacy.
    float explore_mult = std::max(float(explore_floor_), 1.0f - commit_amt);                 // C: damp exploration

    // ---- HOMEOKINETIC SUPPORT SELECTOR (support_select_gain) --------------------------
    // Value the CURRENT support state by how much the body's own action moves its own
    // sensors, divided by how badly it currently predicts itself.  Then explore MORE when
    // that value is below what this body typically achieves.  See the header for why the
    // criterion is responsiveness and not forward progress, and why the divisor matters.
    support_mult_diag_ = 1.0f;
    // Instantaneous responsiveness: sensor change per unit COMMANDED change, summed
    // over every leg and joint.  Both terms egocentric; the ratio is scale-free.
    // Computed UNCONDITIONALLY (2026-08-09): value = responsiveness/(motor_tle+ε) is the
    // criterion the actuator search scores against (ledger ★ open problem), so every arm
    // must log it — not only arms running the selector.  Selector behaviour is unchanged:
    // explore_mult modulation stays behind support_select_gain below.
    bool resp_fresh = false;   // EMA below must only ingest a THIS-tick ratio, never a stale diag
    {
        double dx = 0.0, du = 0.0;
        for (auto const& L : legs_) {
            if (!L.initialized || L.x.size() != L.prev_x.size()) continue;
            for (int k = 0; k < L.x.size(); ++k) dx += std::fabs(L.x[k] - L.prev_x[k]);
            if (L.prev_y.size() == L.prev_prev_y.size())
                for (int k = 0; k < L.prev_y.size(); ++k)
                    du += std::fabs(L.prev_y[k] - L.prev_prev_y[k]);
        }
        if (du > 1e-6) { support_resp_diag_ = float(dx / du); resp_fresh = true; }
    }
    if (support_select_gain_ > 0.0 && have_contact_ && int(foot_contact_.size()) == n_legs_) {
        int planted = 0;
        for (int i = 0; i < n_legs_; ++i) if (foot_contact_[i] >= 0.5f) ++planted;
        planted = std::clamp(planted, 0, kSupportBins - 1);
        if (resp_fresh) {
            const float inst = support_resp_diag_;
            float& e = resp_ema_[planted];
            e = (resp_seen_[planted] == 0) ? inst : (1.0f - kRespAlpha) * e + kRespAlpha * inst;
            ++resp_seen_[planted];
        }
        support_bin_diag_ = planted;
        // Value, and a SCALE-FREE comparison against what this body typically achieves --
        // never a hand-set target (doctrine rule 5).  Only VISITED bins count, so an
        // unentered support state cannot drag the mean.
        const float tle = tle_ema_mean();
        const float val = resp_ema_[planted] / (tle + 1e-3f);
        double sum = 0.0; int nb = 0;
        for (int k = 0; k < kSupportBins; ++k)
            if (resp_seen_[k] > kRespWarmup) { sum += resp_ema_[k] / (tle + 1e-3f); ++nb; }
        if (nb >= 2 && resp_seen_[planted] > kRespWarmup) {
            const float mean = float(sum / nb);
            const float ratio = (mean > 1e-6f) ? val / mean : 1.0f;
            // ratio < 1 => this support state is LESS responsive than typical => explore more.
            float mult = 1.0f + float(support_select_gain_) * (1.0f - ratio);
            mult = std::clamp(mult, kSupportMultMin, kSupportMultMax);
            support_mult_diag_  = mult;
            support_value_diag_ = ratio;
            // ⚠ FLOOR PRESERVED: "play never abstains".  Scaling can raise or lower the
            // probe but never removes exploration's right to win.
            explore_mult = std::max(float(explore_floor_), explore_mult * mult);
        }
    }
    explore_mult_diag_ = explore_mult;   // diag: is the coordination probe already damped to 0?
    float flow_quality = 0.0f;
    if (forward_flow_gain_ > 0.0) {
        flow_quality = std::clamp(flow_ema_, 0.0f, kFlowVelNorm) / kFlowVelNorm;  // magnitude 0..1
        flow_quality /= (1.0f + kFlowVolK * flow_vol_ema_);                       // × predictability
    }
    const float lever_stroke_mult = (1.0f + kCommitStrokeFrac * commit_amt)       // C: thrust add
                                   * (1.0f + float(forward_flow_gain_) * flow_quality); // D: flow amp
    flow_quality_diag_ = flow_quality;   // for the diag block

    // ---- Adaptive coordination: crystallise the gait_phase offsets toward the
    // body's OWN emergent phase pattern (relative to leg 0) + a persistent probe.
    // Stops imposing the trot the body fights; the coordination self-organises and
    // never fully freezes.  Reward-free.  Slow (rate ≪ gait frequency) so the
    // Kuramoto coupling still enforces the (lagging) targets as a restoring force.
    if (coord_adapt_rate_ > 0.0 && int(gait_phase_.size()) == n_legs_
        && n_legs_ > 1 && legs_[0].initialized) {
        const float ref = legs_[0].phase;
        std::normal_distribution<float> nz(0.0f, 1.0f);
        for (int i = 1; i < n_legs_; ++i) {
            if (!legs_[i].initialized) continue;
            float emergent = legs_[i].phase - ref;            // measured offset rel. leg 0
            float d = emergent - float(gait_phase_[i]);
            while (d >  float(M_PI)) d -= 2.0f * float(M_PI);  // shortest-path wrap
            while (d < -float(M_PI)) d += 2.0f * float(M_PI);
            float p = float(gait_phase_[i]) + float(coord_adapt_rate_) * d
                    + float(coord_explore_) * nz(coord_rng_);
            while (p >  float(M_PI)) p -= 2.0f * float(M_PI);
            while (p < -float(M_PI)) p += 2.0f * float(M_PI);
            gait_phase_[i] = p;
        }
        gait_phase_[0] = 0.0;   // leg 0 is the phase reference
    }

    // ---- Agency-reward coordination search (intent→action gradient): (1+1)
    // hill-climb on the phase offsets, keeping probes that raise CONTROLLABILITY
    // (forward thrust fwd_v — coordinated propulsion on flat ground, Goodhart-
    // robust: a frozen body scores 0, a drift can't happen).  Fitness over the
    // back half of each window (gait settles to the new offsets first).  A slow
    // decay on the best lets it track drift + escape local optima.
    if (coord_reward_drive_ > 0.0 && int(gait_phase_.size()) == n_legs_ && n_legs_ > 1) {
        if (!coord_best_init_) {                 // seed incumbent from the current offsets
            coord_best_phase_ = gait_phase_; coord_best_init_ = true;
        }
        coord_probe_counter_++;
        // P4 arm 3: track raw contact edges every tick (edge detection needs a
        // continuous prev), accumulate touchdown phases only in the measured back half.
        if (have_contact_ && int(foot_contact_.size()) == n_legs_) {
            for (int i = 0; i < n_legs_ && i < 8; ++i) {
                const bool con = foot_contact_[i] > 0.5f;
                if (con && !ctd_prev_con_[i]
                    && coord_probe_counter_ > coord_probe_ticks_ / 2
                    && i < int(legs_.size()) && legs_[i].initialized) {
                    ctd_cos_[i] += std::cos(legs_[i].phase);
                    ctd_sin_[i] += std::sin(legs_[i].phase);
                    ++ctd_n_[i];
                }
                ctd_prev_con_[i] = con ? 1 : 0;
            }
        }
        if (coord_probe_counter_ > coord_probe_ticks_ / 2) {   // measure back half
            // controllability (forward thrust) minus an edge-of-chaos penalty on
            // tilt magnitude — a probe that goes faster by going wobbly is rejected,
            // keeping the climb on the alive (predictable) side of the frontier —
            // and minus an anti-crab penalty on |lateral velocity| so the search
            // rejects phase patterns that thrust forward by fishtailing sideways
            // (straighter gait = higher transport efficiency).
            float wob = std::sqrt(tilt_pitch_ * tilt_pitch_ + tilt_roll_ * tilt_roll_);
            // Reward signal: forward velocity (legacy) OR — when coord_intent_nav is on
            // and a target bearing exists — velocity TOWARD the intended direction
            // (target_compass · body velocity), so going forward and turning-toward-goal
            // are rewarded symmetrically.  body velocity = (lateral_v, fwd_v); intent =
            // (tc_x, tc_y) is already a body-frame unit vector toward the target.
            if (coord_fitness_mode_ == 1) {
                // ---- REWARD-FREE fitness (2026-07-25).  Mode 0 below ranks probes by
                // FORWARD VELOCITY — a task reward, which §5.1 forbids and which gives the
                // ratchet something destructive to lock in (a thrash that scores high while
                // escaping becomes the incumbent).  This mode ranks the SAME probes by a
                // purely intrinsic quantity: how well the body's own sensorimotor loop works
                // under those offsets.  No position, distance, or velocity term appears.
                //
                //   fitness = coherence · activity / (1 + self-model error)
                //
                // Every factor is load-bearing, because the two obvious signals are BOTH
                // degenerate on their own and degenerate in the SAME direction:
                //   * coherence alone → a FROZEN body wins.  φ = atan2(0,0) = 0 for every
                //     leg, so the Kuramoto order parameter reads 1.0 on a corpse.
                //   * 1/(1+tle) alone → a frozen body wins again: a still body is the
                //     least surprising thing a forward model can predict (this is exactly
                //     why Cphi was deliberately NOT trained on HK surprise — see the header).
                //   * activity (mean per-leg oscillation amplitude) is the homeokinetic
                //     normalisation that kills both: it → 0 when the body stops, so no
                //     frozen solution can win however predictable or "coherent" it looks.
                // A thrash loses too: high activity but scattered phases (low coherence) and
                // high prediction error. What wins is COHERENT, WELL-MODELLED MOTION.
                //
                // Precision form 1/(tle+ε) is the same weighting the LateralVoter fuses on
                // (§0) — trust earned from predictive accuracy.
                const float coh = gait_coherence();          // ∈[0,1] phase-lock quality
                const float act = amp_ema_mean();            // oscillation amplitude
                const float tle = tle_ema_mean();            // forward-model error
                // Wobble stays penalised: tilt is a VIABILITY/homeostatic term, not a task
                // reward, and it keeps the search on the alive side of the frontier.  The
                // lateral-velocity penalty is dropped here — "don't crab" is a task
                // preference, not an intrinsic one.
                coord_fit_accum_ += coh * act / (1.0f + tle)
                                  - float(coord_stab_penalty_) * wob;
            } else {
                float reward_v = fwd_v_;
                if (coord_intent_nav_ > 0.0) {
                    float tc_mag = std::sqrt(tc_x_ * tc_x_ + tc_y_ * tc_y_);
                    if (tc_mag > 0.1f)                                   // target present
                        reward_v = lateral_v_ * tc_x_ + fwd_v_ * tc_y_;  // velocity toward intent
                }
                coord_fit_accum_ += reward_v - float(coord_stab_penalty_) * wob
                                             - float(coord_lat_penalty_) * std::fabs(lateral_v_);
            }
            coord_fit_count_++;
        }
        if (coord_probe_counter_ >= coord_probe_ticks_) {
            float fit = (coord_fit_count_ > 0) ? coord_fit_accum_ / float(coord_fit_count_) : 0.0f;
            // P4 arm 3: touchdown-consistency bonus.  R per leg = resultant of the
            // window's touchdown phases (≥2 events or the leg abstains); bonus = weight ×
            // mean R.  Every window carries the same term, so probe-vs-incumbent
            // comparisons stay apples-to-apples.
            if (coord_td_weight_ > 0.0) {
                double rsum = 0.0; int rn = 0;
                for (int i = 0; i < n_legs_ && i < 8; ++i) {
                    if (ctd_n_[i] >= 2) {
                        rsum += std::sqrt(ctd_cos_[i] * ctd_cos_[i] + ctd_sin_[i] * ctd_sin_[i])
                              / double(ctd_n_[i]);
                        ++rn;
                    }
                }
                if (rn > 0) {
                    const float tdR = float(rsum / rn);
                    coord_td_R_diag_ = tdR;
                    fit += float(coord_td_weight_) * tdR;
                }
            }
            for (int i = 0; i < 8; ++i) { ctd_cos_[i] = 0.0; ctd_sin_[i] = 0.0; ctd_n_[i] = 0; }
            // P4 arm 3b: interval-regularity penalty (mean |d − period|/period, debounced).
            if (coord_cv_weight_ > 0.0 && ccv_dev_n_ >= 2) {
                const float dev = float(ccv_dev_sum_ / double(ccv_dev_n_));
                coord_cv_diag_ = dev;
                fit -= float(coord_cv_weight_) * dev;
            }
            ccv_dev_sum_ = 0.0; ccv_dev_n_ = 0;
            if (fit > coord_best_fitness_) {     // probe won → adopt it
                coord_best_phase_ = gait_phase_; coord_best_fitness_ = fit;
            } else {                              // probe lost → revert
                gait_phase_ = coord_best_phase_;
            }
            coord_best_fitness_ *= 0.99f;        // slow forget (track drift / escape optima)
            // stuck→explore: enlarge the probe step when forward progress has stalled, so
            // the search jumps OUT of a slow local optimum toward a propulsive coordination.
            float coord_sigma = float(coord_reward_drive_) * (1.0f + float(stuck_explore_gain_) * stuck_boost_)
                              * explore_mult;   // progress→commit (C) damps the phase-search σ
            // ⚠ σ = 0 is REACHABLE (full commit × explore_floor 0) and normal_distribution
            // ASSERTS on it — a latent process-abort that fired stochastically whenever a
            // probe boundary landed inside full commit (found 2026-08-09 when per-tick diag
            // changed run timing).  The σ→0 limit's honest semantics: propose the incumbent
            // unchanged.  Draw only when σ > 0.
            std::normal_distribution<float> pz(0.0f, std::max(coord_sigma, 1e-9f));
            for (int i = 1; i < n_legs_; ++i) {   // propose a new probe around the incumbent
                float p = float(coord_best_phase_[i])
                        + (coord_sigma > 0.0f ? pz(coord_rng_) : 0.0f);
                while (p >  float(M_PI)) p -= 2.0f * float(M_PI);
                while (p < -float(M_PI)) p += 2.0f * float(M_PI);
                gait_phase_[i] = p;
            }
            gait_phase_[0] = 0.0;
            coord_probe_counter_ = 0; coord_fit_accum_ = 0.0f; coord_fit_count_ = 0;
        }
    }

    // ---- CoT-seeking amplitude search: (1+1) hill-climb on amp_target maximising
    // fwd_v / oscillation-amplitude (speed per effort = inverse cost of transport).
    // Lowers the gait amplitude until forward thrust starts to fall → the efficient
    // amplitude.  Reward-free; attacks the DOMINANT motor-effort term (leg-cycling
    // amplitude) the phase search structurally cannot.  Needs amp_homeo on (amp_target
    // is what the homeostat regulates toward).
    if (amp_seek_rate_ > 0.0) {
        if (!amp_seek_init_) { amp_seek_best_target_ = amp_target_; amp_seek_init_ = true; }
        amp_seek_counter_++;
        if (amp_seek_counter_ > amp_seek_ticks_ / 2) {   // back half (homeostat settled to new amp_target)
            amp_seek_fwd_accum_ += fwd_v_;
            amp_seek_amp_accum_ += cur_amp_;
            amp_seek_count_++;
        }
        if (amp_seek_counter_ >= amp_seek_ticks_) {
            float mf = (amp_seek_count_ > 0) ? amp_seek_fwd_accum_ / float(amp_seek_count_) : 0.0f;
            float ma = (amp_seek_count_ > 0) ? amp_seek_amp_accum_ / float(amp_seek_count_) : 1e-3f;
            float fit = mf / (ma + 1e-3f);       // speed per amplitude = inverse cost of transport
            if (fit > amp_seek_best_fitness_) {  // probe more efficient → adopt
                amp_seek_best_target_ = amp_target_; amp_seek_best_fitness_ = fit;
            } else {                              // probe less efficient → revert
                amp_target_ = amp_seek_best_target_;
            }
            amp_seek_best_fitness_ *= 0.99f;     // slow forget (track drift / escape optima)
            std::normal_distribution<float> az(0.0f, float(amp_seek_rate_));
            double p = amp_seek_best_target_ + double(az(coord_rng_));
            amp_target_ = std::clamp(p, double(kAmpSeekMin), double(kAmpSeekMax));
            amp_seek_counter_ = 0; amp_seek_fwd_accum_ = 0.0f; amp_seek_amp_accum_ = 0.0f; amp_seek_count_ = 0;
        }
    }

    // Cruse stance/swing bookkeeping (once per tick, before the per-leg output).
    if (cruse_gain_ != 0.0 || cruse_rule5_gain_ != 0.0 || stance_lift_gain_ != 0.0) update_cruse_state();
    // CONFIDENCE HANDOVER (conf_gain; Tegotae plan 7.22).  How well the load-held gait's own assumptions hold:
    // SUPPORT = the share of legs whose phase says stance that actually touch the ground (smoothed), times UPRIGHT
    // (+1 on its feet, -1 on its back, from the IMU tilt).  Walking: ~1.  Inverted or high-centred: low.  The LPG
    // terms (phase stroke, swing lift, stance press, stance reach) are scaled by conf_eff_ = 1 - gain * (1 - conf),
    // so as the gait's predictions fail its authority passes to what stays: the learned layer, the posture spring,
    // panic, and (conf_noise) undirected search.  conf_gain 0 => conf_eff_ = 1 exactly, byte-identical.
    // LEARNED STANCE HEIGHT (tuck_learn_rate; Tegotae plan 7.28).  The femur's rest angle was a constant
    // (hip2_tuck_target), and the right constant differs between the sim (0.0) and the robot (0.3): the same
    // command splays the real legs.  The error the stance angle minimises is belly clearance against a target,
    // so it is integrated from that, on the belly ToF: femur down (+) when the belly is low.  Gated by the state
    // the reading needs (upright, supported, fresh) and bounded; the target is fixed by the operator, never
    // adapted (the 2026-10-02 homeostat's ratchet).  One angle for all four legs: height, not levelling.
    ++tuck_tick_;
    if (tuck_learn_rate_ > 0.0 && motor_dim_ >= 2) {
        if (!tuck_init_) {
            tuck_learned_ = hip2_tuck_target_ > -90.0 ? float(hip2_tuck_target_) : 0.0f;
            tuck_init_ = true;
        }
        int planted = 0;
        if (have_contact_)
            for (float c : foot_contact_) if (c > 0.5f) ++planted;
        const bool learn = belly_seen_ && (tuck_tick_ - belly_tick_) <= 10 && have_upright_
                           && upright_ > float(tuck_learn_upright_) && planted >= int(tuck_learn_planted_);
        if (learn) {
            tuck_learned_ += float(tuck_learn_rate_) * (float(tuck_learn_target_m_) - belly_ema_);
            tuck_learn_ticks_ += 1.0;
        }
        // LEAK (tuck_learn_leak; plan 7.28b).  As a pure integrator the angle ran into a bound whenever the femur
        // could not close the belly error (sim: -0.1 on half the flat seeds, 0.5 over 100k ticks; on the robot the
        // low bound is the splayed stance).  The leak anchors it to the configured angle.  0 = off, byte-identical.
        if (tuck_learn_leak_ > 0.0) {
            const float anchor = hip2_tuck_target_ > -90.0 ? float(hip2_tuck_target_) : 0.0f;
            tuck_learned_ += float(tuck_learn_leak_) * (anchor - tuck_learned_);
        }
        tuck_learned_ = std::clamp(tuck_learned_, float(tuck_learn_min_), float(tuck_learn_max_));
        tuck_ticks_ += 1.0;
        for (auto& Lg : legs_)
            if (Lg.rest_captured && int(Lg.rest_pos.size()) >= 2) Lg.rest_pos[1] = tuck_learned_;
    }
    if (conf_gain_ > 0.0 && ext_all_seen() && have_contact_ && int(foot_contact_.size()) == n_legs_) {
        int n_st = 0, n_sup = 0;
        for (int j = 0; j < n_legs_; ++j)
            if (ext_sin_[size_t(j)] < -0.2f) { ++n_st; if (foot_contact_[size_t(j)] > 0.5f) ++n_sup; }
        if (n_st > 0) {
            const float sup = float(n_sup) / float(n_st);
            conf_support_ema_ += (1.0f / float(std::max(1.0, conf_tau_))) * (sup - conf_support_ema_);
        }
        auto ramp = [](float v, double lo, double hi) {
            return hi > lo ? std::clamp((v - float(lo)) / float(hi - lo), 0.0f, 1.0f) : (v >= float(hi) ? 1.0f : 0.0f);
        };
        const float c = ramp(conf_support_ema_, conf_support_lo_, conf_support_hi_) * ramp(upright_, conf_upright_lo_, conf_upright_hi_);
        float withdraw = float(std::min(1.0, conf_gain_)) * (1.0f - c);
        // PANIC-SUSPENDED HANDOVER (conf_panic_suspend; Tegotae plan 7.24).  Without the handover the learned layer,
        // amplified x4 in panic, winds up on the LPG terms still writing into an inverted body until it drives the
        // joints stop to stop (hip1 clipped 64 % of ticks): that is the thrash that rights the robot.  Withdrawing
        // those terms starved it (hip1 clipped 8 %).  So the handover yields to panic: upright-but-stalled keeps it,
        // inverted or hard-stuck runs the old path.  0 = off, byte-identical.
        if (conf_panic_suspend_ > 0.0)
            withdraw *= 1.0f - float(std::min(1.0, conf_panic_suspend_)) * std::clamp(panic_ * float(panic_strength_), 0.0f, 1.0f);
        conf_eff_ = 1.0f - withdraw;
        conf_eff_ema_ += 0.01 * (double(conf_eff_) - conf_eff_ema_);
        conf_low_ticks_ = conf_eff_ < 0.5f ? conf_low_ticks_ + 1 : 0;
    } else {
        conf_eff_ = 1.0f;
    }
    // Stroke-to-step lock: advance each leg's touchdown-referenced step clock.  Must run
    // BEFORE the per-leg output loop (the stroke reads L.step_phase) and AFTER the contact
    // /torque handlers have landed this tick's sensor values.  Skipped entirely at the
    // default 0, so L.step_phase stays at its init and nothing downstream can read it.
    // phase_td_pull needs the v3 touchdown machinery running even when the stroke
    // stays on L.phase — the stroke SOURCE switch inside stays gated on stroke_phase_src.
    if (stroke_phase_src_ > 0.0 || phase_td_pull_ > 0.0 || coord_cv_weight_ > 0.0)
        update_step_phase(tick_id);   // 3b consumes its debounced intervals as instrument
    // Measurement only, and skipped entirely at the default 0 — see the function header.
    if (gait_align_diag_ > 0.0) update_gait_align_diag(tick_id);
    // Pure observation for the live inspector; skipped entirely at the default 0.
    if (gait_raster_diag_ > 0.0) update_gait_raster();
    // Purchase gate for the power stroke (needs the cross-leg mean, so once per tick,
    // before the per-leg loop).  Self-guards to gate ≡ 1 when the gain is 0.
    update_stroke_load_gate();
    // "did the consumer fire?" as a number — a gate has shipped here as silent dead code
    // before (CLAUDE.md §3.2 rule 5).  0 with the gains non-zero ⇒ contact_topic is unwired.
    swing_tuck_frac_ = swing_tuck_ticks_ ? float(double(swing_tuck_hits_) / double(swing_tuck_ticks_)) : 0.0f;

    // Propulsive-credit homeostat: group-mean credit (from last tick's per-leg
    // updates) so a below-mean "dragging" leg can be boosted this tick.
    if (propulsion_balance_gain_ > 0.0) {
        float s = 0.0f; int c = 0;
        for (int j = 0; j < n_legs_; ++j)
            if (legs_[j].initialized) { s += legs_[j].prop_credit; ++c; }
        prop_credit_mean_ = c ? s / float(c) : 0.0f;
    }

    // IMPORT I7: one controller across every joint, computed BEFORE the per-leg loop so
    // each leg can slice its own commands out of it.  Requires every leg fresh this tick
    // (they share one bridge publish, so they are) — otherwise the concatenated state
    // would mix ticks.  Everything downstream (postural, stroke, coupling, noise, clamp)
    // is untouched: only the source of the pre-tanh operating point changes.
    bool wb_on = false;
    if (whole_body_c_ > 0.0) {
        bool all_fresh = true;
        for (int leg = 0; leg < n_legs_; ++leg)
            if (!legs_[leg].initialized || !legs_[leg].fresh
                || legs_[leg].n != legs_[0].n) { all_fresh = false; break; }
        if (all_fresh) {
            if (!wb_ready_) wb_init(legs_[0].n);
            wb_learn_and_control();
            wb_on = true;
        }
    }

    for (int leg = 0; leg < n_legs_; ++leg) {
        Leg& L = legs_[leg];
        if (!L.initialized || !L.fresh) continue;
        L.fresh = false;
        L.steps_seen += 1;
        int n = L.n;
        bool warmup = (wb_on ? (wb_steps_ <= babble_ticks_)
                             : (L.steps_seen <= babble_ticks_));

        // ---- R1: regime-bank swap (regime_topic set and a token seen) ----
        // L.A/Bx/b are the ACTIVE bank's working copy; on a winner change the
        // incumbent is stored and the new regime's bank is loaded (warm-started
        // from the incumbent on first sight).  The cross-regime pairing sample
        // is dropped — the boundary sample is the mixture poison.
        // Engagement waits for the identification phase to finish: babble writes
        // land in ONE shared model (the harness holds the body near-standing
        // through identification), and every bank then warm-starts from the
        // IDENTIFIED model rather than scattering pair-writes across flickering
        // banks (measured: engaged-during-babble left every bank at init noise).
        if (!regime_topic_.empty() && regime_winner_ >= 0 && !warmup) {
            // winner_id -> slot, first-seen; overflow shares the last slot.
            int w = regime_winner_;
            if (w >= int(bank_of_winner_.size())) bank_of_winner_.resize(size_t(w) + 1, -1);
            if (bank_of_winner_[size_t(w)] < 0) {
                int next = 0;
                for (int b : bank_of_winner_) if (b >= 0 && b < regime_banks_ - 1) next = std::max(next, b + 1);
                bank_of_winner_[size_t(w)] = std::min(next, regime_banks_ - 1);
            }
            const int slot = bank_of_winner_[size_t(w)];
            if (int(L.banks.size()) < regime_banks_) L.banks.resize(size_t(regime_banks_));
            // regime_dwell: a CONTROLLER's regime key must be sticky.  Measured
            // (R6a): the raw winner_id flickers at ~10 Hz near the standing
            // region (median dwell 0.10 s across 25+ tokens) — banks swap every
            // ~5 ticks, every swap drops the boundary sample, and no bank ever
            // owns its own topple onset (the pre-fall second belongs to OTHER
            // tokens), so the tall bank cannot learn from its mistakes.  A swap
            // now executes only after the new slot persists regime_dwell
            // consecutive ticks (leg-0 driven; legs move in lockstep).  0 =
            // immediate, byte-identical.  First assignment is always immediate.
            if (leg == 0) {
                if (slot == L.active_bank)      { pending_slot_ = -1; pending_count_ = 0; }
                else if (slot == pending_slot_) { ++pending_count_; }
                else                            { pending_slot_ = slot; pending_count_ = 1; }
            }
            const bool may_swap = L.active_bank < 0 || regime_dwell_ <= 0.0
                                  || pending_count_ >= int(regime_dwell_);
            if (L.active_bank != slot && may_swap) {
                if (L.active_bank >= 0) {          // store the incumbent
                    auto& ob = L.banks[size_t(L.active_bank)];
                    ob.A = L.A; ob.Bx = L.Bx; ob.b = L.b; ob.tle_ema = L.tle_ema;
                    // R3: the CONTROLLER is the regime's too.  The nine-arm
                    // measurement behind this (R4/R5 families): a single shared C
                    // is slump-hours-dominated — tall-local corrections learned in
                    // the seconds after every scaffold handback are overwritten,
                    // and no force schedule can deform a slump-consolidated
                    // controller to the tall pose.  Bank C/h/hr and the regime's
                    // EARNED permanence, and each regime keeps its own solution.
                    if (regime_c_banks_ > 0.0) {
                        ob.C = L.C; ob.h = L.h; ob.hr = L.hr;
                        if (leg == 0) {
                            ob.cons_c   = consolidate_c_;
                            ob.gate_ema = state_prior_gate_ema_;
                        }
                    }
                }
                auto& nb = L.banks[size_t(slot)];
                if (nb.A.size() == 0) {            // first sight: warm-start from incumbent
                    nb.A = L.A; nb.Bx = L.Bx; nb.b = L.b; nb.tle_ema = L.tle_ema;
                }
                L.A = nb.A; L.Bx = nb.Bx; L.b = nb.b; L.tle_ema = nb.tle_ema;
                if (regime_c_banks_ > 0.0) {
                    if (nb.C.size() == 0) {        // first sight: inherit the incumbent's
                        nb.C = L.C; nb.h = L.h; nb.hr = L.hr;
                        // cons_c/gate_ema start 0: permanence is EARNED per regime,
                        // never inherited — a fresh regime learns at full rate on
                        // its warm-started copy without touching the incumbent's.
                    }
                    L.C = nb.C; L.h = nb.h; L.hr = nb.hr;
                    if (leg == 0) {
                        consolidate_c_        = nb.cons_c;
                        state_prior_gate_ema_ = nb.gate_ema;
                    }
                }
                L.active_bank = slot;
                L.have_prev = false;               // drop the boundary sample
                if (L.ytrace.size() > 0) L.ytrace.setZero();
                ++bank_switches_;
            }
            if (L.active_bank >= 0) ++L.banks[size_t(L.active_bank)].samples;
        }

        // ---- Earned consolidation (consolidate_gain > 0): see the param note.
        // The satisfaction threshold is a FIXED FRACTION OF THE UNIT CHANNEL —
        // and that is not a tuned constant (§5.5): the sense channels are
        // conditioned to [−1,1] by construction, a fall drives the attitude
        // elements toward 1, standing sits near 0.07.  Every adaptive reference
        // tried first was measured self-defeating: the long average had seen no
        // bad times when the good phase came first; the smoothed peak diluted
        // fall spikes to the standing level; the decaying instant peak collapsed
        // during exactly the long quiet stretches it should protect.  The
        // conditioning already normalised the scale — use it.
        if (consolidate_gain_ > 0.0 && leg == 0) {
            // consolidate_n > 0: the gate reads the balance subset's own EMA, so
            // reach-type prior terms (head-CoM) cannot hold permanence hostage.
            const float gate_ema = (consolidate_n_ > 0.0) ? state_prior_gate_ema_
                                                          : state_prior_err_ema_;
            const bool sat  = gate_ema > 0.0f && gate_ema < 0.15f;
            const bool calm = ticks_since_reset_ > int(consolidate_calm_ticks_);
            const float tgt = (sat && calm) ? 1.0f : 0.0f;
            // Down-rate parameterized (R7 measured why): at 3.6 falls/min the tall
            // stance's 16 s gaps ramp c by ~+0.5 while each fall's 0.01/tick decay
            // wipes it in ~2 s — the ratchet can never climb through residual falls.
            // 0.01 default = legacy.  A symmetric rate lets c compound across the
            // gap-fall cycle; the calm gate still blocks UP-ramping for
            // consolidate_calm_ticks after every reset, so chaos is never
            // consolidated INTO — it just stops instantly un-earning the stance.
            if (consolidate_hold_ > 0.0) {
                // THREE-STATE ratchet (R7/R7b triangulated it): legacy decays c
                // through topple + frozen rescue + the whole calm window (~13 s
                // ≈ e⁻⁷ — every fall wipes the earned stance), while R7b's slow
                // symmetric decay annealed adaptation DURING real chaos and made
                // falls worse.  So: ramp when satisfied-and-calm; decay at the
                // legacy rate only while genuinely UNSATISFIED (real chaos —
                // plasticity back in ~2 s); HOLD otherwise (standing again but
                // calm-blocked, or frozen — the meter decays toward 0 when the
                // prior loop is off, which reads as satisfied, which holds).
                // v3 discriminator.  v1 (EMA) missed 1 s topples (R7c: c held
                // 0.94 through 21 falls/min).  v2 (instant error) was BLIND
                // DURING FALLS: past ~25° the harness regime-gate freezes
                // learning, the prior loop stops, and the meters read 0 — a
                // topple transits the visible band in ~10 ticks (R9c: C damped
                // to zero at cons 1.00 through 24 falls/min).  v3 adds the one
                // signal the meters cannot hide: the harness's own reset event.
                // A rescued fall decays c for its first 100 ticks (~2 s, a
                // bounded ×0.37 slice); a caught wobble with no reset still
                // holds.  This is the same reset-mask discipline the rest of
                // the module already lives by.
                const bool chaos = gate_err_inst_ > 0.30f
                                   || (state_prior_gate_ema_ >= 0.15f
                                       && consolidate_n_ > 0.0)
                                   || ticks_since_reset_ < 100;
                if (chaos)
                    consolidate_c_ -= float(consolidate_down_rate_) * consolidate_c_;
                else if (sat && calm)
                    consolidate_c_ += 0.002f * (1.0f - consolidate_c_);
            } else {
                const float k   = (tgt > consolidate_c_)
                                  ? 0.002f : float(consolidate_down_rate_);
                consolidate_c_ += k * (tgt - consolidate_c_);
            }
        }
        const float lr_scale = (consolidate_gain_ > 0.0)
            ? 1.0f - float(consolidate_gain_) * consolidate_c_ : 1.0f;

        // ---- Learn from the previous command's outcome (motor TLE) ----
        // The MODEL always learns (also during babble warmup, where it learns the
        // body's response to small random commands).  The CONTROLLER (HK + anti-
        // saturation) only learns after warmup, once the model can predict.
        if (L.have_prev && !wb_on) {
            // State-augmented model (state_model_lr > 0): x̂ = A·y + Bx·x + b.  Bx
            // carries what the state does BY ITSELF (the pendulum's pole), so A can
            // identify what actions do TO it — see the state_model_lr docstring.
            const bool smodel = state_model_lr_ > 0.0;
            if (smodel && L.Bx.rows() != n) L.Bx = Eigen::MatrixXf::Zero(n, n);
            // Eligibility trace (model_trace > 0): the model's action input is the
            // servo-filtered command ỹ, the physically effective input — see the
            // model_trace docstring.  The trace is updated BEFORE use so ỹ already
            // contains prev_y (the command whose outcome x is).
            const bool traced = model_trace_ > 0.0;
            if (traced) {
                if (L.ytrace.size() != m) L.ytrace = Eigen::VectorXf::Zero(m);
                L.ytrace += float(model_trace_) * (L.prev_y - L.ytrace);
            }
            const Eigen::VectorXf& yin = traced ? L.ytrace : L.prev_y;
            Eigen::VectorXf x_hat = L.A * yin + L.b;               // forward-model prediction
            if (smodel) x_hat.noalias() += L.Bx * L.prev_x;
            Eigen::VectorXf xi    = L.x - x_hat;                   // motor TLE ξ
            // (1) model descent: A += η_M ξ ỹᵀ ; b += η_M ξ  (+ Bx += η_S ξ xᵀ)
            // ONE OWNER PER ESTIMAND: during isolate-babble the paired-difference
            // writer owns A (measured: with both estimators live the columns
            // wandered run-to-run and TLE hit 2.0 — the two fighting); LMS keeps
            // b and Bx, which the differencing cannot see.
            const bool a_lms = !(babble_isolate_ > 0.0 && warmup)
                               && !(babble_owns_a_ > 0.0 && babble_isolate_ > 0.0);
            if (a_lms) L.A.noalias() += lr_scale * float(model_lr_) * xi * yin.transpose();
            L.b.noalias() += lr_scale * float(model_lr_) * xi;
            if (smodel) {
                // NLMS, not raw LMS: raw LMS converges at lr·σ² and a regulated
                // state's variance is tiny (measured on the plant: Bx found 0.13 of
                // a 0.98 pole in 4000 ticks).  Normalising by the state's own power
                // makes lr the FRACTION of each sample's error explained per tick —
                // scale-free across bodies (§5.5), reg_eps as the numerical floor.
                const float xpow = L.prev_x.squaredNorm() + float(reg_eps_);
                L.Bx.noalias() += lr_scale * (float(state_model_lr_) / xpow) * xi * L.prev_x.transpose();
            }
            L.tle_ema = (1.0f - kTeleEmaAlpha) * L.tle_ema + kTeleEmaAlpha * xi.norm();

            if (!warmup) {
                const bool embed = cpg_embed_ && cpg_seen_;
                Eigen::VectorXf z = L.C * L.prev_x + L.h;          // operating point
                if (embed) {
                    z.noalias() += L.Cphi * L.prev_phi_ctx;        // posture phase-conditioned bias at command time
                    z.noalias() += L.Cvel * L.prev_phi_ctx;        // velocity feed-forward bias (0 until the socket trains it)
                }
                // The model-implied step the LAST command carried (W5 fork item (b)).  G is the
                // slope at the operating point the body actually ran; leaving this out would put
                // the descent's Jacobian at a different point on the tanh than the command used —
                // the same dishonest-G trap the split and squelch branches below document.
                // Empty unless state_prior_step_gain > 0, so this is byte-identical when off.
                if (L.prior_step.size() == m) z.noalias() += L.prior_step;
                Eigen::MatrixXf G = Eigen::MatrixXf::Zero(m, m);
                float sat = 0.0f;
                for (int i = 0; i < m; ++i) {
                    float t = std::tanh(z[i]);
                    G(i, i) = 1.0f - t * t;                        // g'(z)
                    sat += t * t;                                  // saturation indicator
                }
                // (2) controller homeokinetic update — descend E = ξᵀ(LLᵀ+εI)⁻¹ξ,
                //     L = A·G·C.  Holding G and ξ fixed in the metric gradient
                //     (Der–Martius approximation): ∂E/∂C = −2(AG)ᵀ q qᵀL,
                //     q = (LLᵀ+εI)⁻¹ ξ → descent C += 2η_K (AG)ᵀ q (qᵀL).
                Eigen::MatrixXf AG = L.A * G;                      // n x m
                Eigen::MatrixXf Lp = AG * L.C;                     // loop Jacobian
                Eigen::MatrixXf P  = (Lp * Lp.transpose()
                                      + float(reg_eps_) * Eigen::MatrixXf::Identity(n, n)).inverse();
                // Objective retarget (L-1b socket, §1.1/§2.4): if a fresh soft posture
                // target is present for this leg, the CONTROLLER descends a blended error
                // ξ̃ = (1−w)·ξ + w·(x − x*) on the joint-POSITION components (index 3j) —
                // it LEARNS to reach x*, an objective-change, not an additive output bias.
                // The MODEL (A,b) above kept the raw ξ (self-model stays honest).  w=0 or
                // no objective → ξ̃ = ξ → byte-identical HK.
                // PART III lever (b): the effective objective is the PER-JOINT
                // precision-weighted fusion of the keyframe target and the
                // planner's band-gated prediction (w_eff = wk + plan_gain·wp).
                // wp=0 on a joint leaves the keyframe pull EXACTLY as before
                // (never weaken a working loop); plan_gain=0 ⇒ eff ≡ keyframe
                // ⇒ byte-identical.
                const bool kf_ok = obj_seen_[leg] && obj_weight_[leg] > 0.0f
                                   && obj_target_[leg].size() == m;
                const bool pl_ok = plan_gain_ > 0.0 && plan_seen_[leg]
                                   && plan_target_[leg].size() == m
                                   && plan_w_[leg].size() == m;
                Eigen::VectorXf eff_t = Eigen::VectorXf::Zero(m);
                Eigen::VectorXf eff_w = Eigen::VectorXf::Zero(m);
                if (kf_ok || pl_ok) {
                    const float wk = kf_ok ? obj_weight_[leg] : 0.0f;
                    for (int j = 0; j < m; ++j) {
                        float wp = pl_ok ? float(plan_gain_) * plan_w_[leg][j] : 0.0f;
                        // telemetry EMAs track wp even at 0 — a frozen meter
                        // after a mid-run gain drop read as "flip never fired"
                        // in the (d)-test (2026-08-14); an inactive pull must
                        // DECAY the meter, not preserve its last value.
                        if (n >= 3 * m) {
                            plan_pull_ema_ += 0.01f * ((pl_ok && wp > 0.0f
                                ? wp * std::fabs(L.x[3 * j] - plan_target_[leg][j])
                                : 0.0f) - plan_pull_ema_);
                            plan_w_mean_ += 0.01f * (wp - plan_w_mean_);
                        }
                        float tw = wk + wp;
                        if (tw <= 0.0f) continue;
                        eff_w[j] = std::min(1.0f, tw);
                        eff_t[j] = (wk * (kf_ok ? obj_target_[leg][j] : 0.0f)
                                    + wp * (pl_ok ? plan_target_[leg][j] : 0.0f)) / tw;
                    }
                }
                Eigen::VectorXf xi_tilde = xi;
                if ((kf_ok || pl_ok) && n >= 3 * m) {
                    for (int j = 0; j < m; ++j) {
                        if (eff_w[j] <= 0.0f) continue;
                        int idx = 3 * j;                              // joint j position
                        float goal_err = L.x[idx] - eff_t[j];         // x − x*_eff
                        xi_tilde[idx] = (1.0f - eff_w[j]) * xi[idx] + eff_w[j] * goal_err;
                    }
                }
                // STATE-SPACE PRIOR, part 1 of 2 (2026-08-31, the microduck lever):
                // ATTENUATE the HK error at the prior-owned indices — ξ̃[idx] *= (1−w) —
                // so the sensitivity rule progressively loses interest in that dimension
                // and, at w=1, may fully REST there.  Negative indices resolve from the
                // end (−1 = the bridge's load slot in every group, whatever its
                // group_size).  The MODEL keeps the raw ξ — the self-model stays honest.
                //
                // ⚠ Why the prior is NOT the keyframe socket's ξ̃-replacement, measured
                // rather than argued (test_state_prior, 2026-08-31): the HK dC update is
                // QUADRATIC in q — sign-blind — so feeding it a goal error just amplifies
                // loop gain ALONG the goal-error direction.  On a closed 1-D plant that
                // learned C(:,lean) as POSITIVE feedback (push +0.100 at lean +1.10 —
                // driving the fall), and the goal side inverted mirror-symmetrically
                // (+0.4 → −0.067, −0.4 → +0.113).  Goal-SEEKING lives in part 2 below.
                {
                    const bool sp_ok = state_prior_gain_ > 0.0
                                       && !state_prior_indices_.empty()
                                       && state_prior_indices_.size() == state_prior_targets_.size();
                    if (sp_ok) {
                        const float w = float(state_prior_gain_);
                        for (size_t k = 0; k < state_prior_indices_.size(); ++k) {
                            int idx = int(state_prior_indices_[k]);
                            if (idx < 0) idx += n;
                            if (idx < 0 || idx >= n) continue;        // out of range: skip, never throw
                            // Reach terms attenuate only as consolidation engages them
                            // (w·c): at c = 0 the listing must be INVISIBLE to HK —
                            // measured (R4c): attenuating a dormant reach index blinded
                            // HK to head-CoM surprise with no counter-pull, and every
                            // standing seed degraded from bucket 1.
                            const bool scoped = consolidate_reach_ < 1.5     // mode 1
                                                || consolidate_reach_ > 3.5; // mode 4
                            const bool reach_k = consolidate_reach_ > 0.0
                                                 && scoped
                                                 && consolidate_n_ > 0.0
                                                 && int(k) >= int(consolidate_n_);
                            // Mode 1 scales by c; mode 4 by the balance satisfaction
                            // (same factor as its pull) — attenuation must track the
                            // pull, or HK goes blind to a dimension nothing defends
                            // (the R4c lesson).
                            const float att_s =
                                (consolidate_reach_ > 4.5) ? 0.0f   // mode 5: never blind
                                : (consolidate_reach_ > 3.5)
                                    ? std::clamp(1.0f - state_prior_gate_ema_ / 0.15f,
                                                 0.0f, 1.0f)
                                    : consolidate_c_;
                            const float w_k = reach_k ? w * att_s : w;
                            xi_tilde[idx] = (1.0f - w_k) * xi[idx];
                        }
                    }
                }
                // ---- DEP: C from the correlation of MOTOR and SENSOR derivatives -----
                // Causal pairing: the command CHANGE we made last tick (Δprev_y) and the
                // sensor CHANGE it produced (Δx).  Row-normalised so dep_gain is the
                // per-motor loop gain — without normalisation the correlation grows
                // without bound and the loop diverges, which is the first thing that goes
                // wrong with a naive Hebbian rule on a closed sensorimotor loop.
                if (dep_gain_ > 0.0) {
                    const Eigen::VectorXf dx = L.x - L.prev_x;
                    const Eigen::VectorXf dy = L.prev_y - L.prev_prev_y;
                    const float a_dep = float(dep_alpha_);
                    L.Cdep = (1.0f - a_dep) * L.Cdep + a_dep * (dy * dx.transpose());
                    for (int i = 0; i < m; ++i) {
                        const float rn = L.Cdep.row(i).norm();
                        if (rn > 1e-7f) L.C.row(i) = L.Cdep.row(i) * (float(dep_gain_) / rn);
                    }
                }
                Eigen::VectorXf q  = P * xi_tilde;
                Eigen::MatrixXf dC = 2.0f * lr_scale * float(ctrl_lr_)
                                     * (AG.transpose() * q) * (q.transpose() * Lp);
                // I2 — the CONFINING term, ported from sos_avggrad.cpp's `epsrel`.
                // Dimensions follow PM exactly with q qᵀ standing in for their averaged Q:
                // C(m×n)·(q qᵀ)(n×n)·A(n×m) → m×m, take the diagonal, weight by g' and
                // 2·sense, then subtract (epsrel ⊙ y)·xᵀ.  This is the term the anti-
                // saturation hack was approximating.
                if (sense_ > 0.0) {
                    Eigen::MatrixXf CqqA = L.C * (q * q.transpose()) * L.A;   // m x m
                    Eigen::VectorXf eps(m), yt(m);
                    for (int i = 0; i < m; ++i) {
                        eps[i] = CqqA(i, i) * G(i, i) * 2.0f * float(sense_);
                        yt[i]  = std::tanh(z[i]);
                    }
                    dC.noalias() -= float(ctrl_lr_) * (eps.cwiseProduct(yt)) * L.prev_x.transpose();
                }
                float dC_norm = dC.norm();
                if (max_dctrl_ > 0.0 && dC_norm > float(max_dctrl_))
                    dC *= float(max_dctrl_) / dC_norm;             // ignition clamp
                if (dep_gain_ <= 0.0) L.C.noalias() += dC;         // DEP owns C when on
                Eigen::VectorXf mu = G * (L.A.transpose() * q);    // bias toward less surprise
                L.h.noalias() += lr_scale * float(bias_lr_) * mu;
                // STATE-SPACE PRIOR, part 2 of 2: the goal-seeker.  Descend the prior's
                // own error THROUGH THE LEARNED MODEL — the Cphi pattern below, aimed at
                // the main controller:
                //   e = x* − x[idx];  per motor j:
                //   C(j,:) += lr·w·e·A(idx,j)·G(j,j)·prev_xᵀ ;   h(j) += lr·w·e·A(idx,j)·G(j,j)
                // A(idx,j) is the model's CURRENT estimate of motor j's authority over the
                // target index, so HOW to satisfy the prior is discovered, never wired —
                // and the negative-feedback sign of C(:,idx) arises by itself (e ∝ −x[idx]
                // for a zero target, prev_x carries +x[idx]).  Self-limiting as e → 0; on
                // residual noise the feedback column keeps a slow growth pressure ∝ E[x²],
                // so configs running this SHOULD set ctrl_damping > 0 (PM's own brake).
                // Placed AFTER the HK dC/dh application, in the same slot as Cphi/Cvel —
                // the house position for goal-error learners.
                {
                    const bool sp_ok = state_prior_gain_ > 0.0 && state_prior_lr_ > 0.0
                                       && !state_prior_indices_.empty()
                                       && state_prior_indices_.size() == state_prior_targets_.size();
                    float sp_err = 0.0f; int sp_n = 0;
                    float gate_err = 0.0f; int gate_n = 0;
                    if (sp_ok && (!state_prior_gated_by_.empty() || !state_prior_target_gated_by_.empty())) update_prior_gates(L);
                    if (sp_ok) {
                        // consolidate_spares_prior: the anneal stops the destroyer (HK),
                        // not the objective — the GN step self-terminates at e = 0.
                        const float sp_scale = (consolidate_spares_prior_ > 0.0)
                                               ? 1.0f : lr_scale;
                        const float lw = sp_scale * float(state_prior_lr_ * state_prior_gain_);
                        const float hlw = float((state_prior_h_lr_ < 0.0 ? state_prior_lr_
                                                                        : state_prior_h_lr_)
                                                * state_prior_gain_);
                        for (size_t k = 0; k < state_prior_indices_.size(); ++k) {
                            int idx = int(state_prior_indices_[k]);
                            if (idx < 0) idx += n;
                            if (idx < 0 || idx >= n) continue;
                            const float tg = (!state_prior_target_gated_by_.empty() && k < L.tgate.size()) ? L.tgate[k] : 1.0f;   // the target's gate
                            const float e = float(state_prior_targets_[k]) * tg - L.x[idx];
                            // Gauss-Newton normalisation (§5.5: adapt to the signal's own
                            // scale, never tune to it): the raw gradient is DOUBLY small —
                            // e routed through a small-authority channel A(idx,j) — so the
                            // step is normalised by the model's own authority scale
                            // ||A(idx,:)||².  reg_eps (the module's existing metric
                            // regulariser) damps the step wherever the channel is not yet
                            // identified — pushing hard through an unlearned model is how
                            // a prior becomes a flail.  lr is then a FRACTION of the
                            // model-implied correction per tick, comparable across bodies.
                            const float anorm = L.A.row(idx).squaredNorm() + float(reg_eps_);
                            // consolidate_reach: indices at/after consolidate_n are REACH
                            // terms — dormant until the balance subset has consolidated,
                            // then engaged at lw·c WITH an h share (the measured role
                            // dissociation: C balances, h reaches — a C-only pull cannot
                            // relocate an equilibrium, seed 4's unmoved head).  A fall
                            // collapses c (τ ≈ 2 s), disengaging the reach BEFORE any
                            // fall-epoch h integration — the windup disease structurally
                            // cannot start.  The R4/R4b measurement behind the split: the
                            // full-weight pull live from tick 0 cost enough robustness
                            // (6.4 vs 2.6 falls/min, bucket 0) that the 30 s calm window
                            // never arrived and consolidation lost the race.
                            const bool reach_k = consolidate_reach_ > 0.0
                                                 && consolidate_n_ > 0.0
                                                 && int(k) >= int(consolidate_n_);
                            // Mode 1 (dormant, lw·c) was measured REFUTED: the basin is
                            // found WITHOUT the pull, consolidation freezes the
                            // controller, and the waking pull then pushes a frozen loop
                            // out of a basin it never learned to widen (all three
                            // standing seeds destroyed 3–28 s after engagement).  Mode 2
                            // keeps the pull live from tick 0 — the R4/R4b measurement:
                            // learning CO-ADAPTS around the pull and still finds
                            // standing — and adds only what R4b's seed 4 proved missing:
                            // the h share, because C balances while h reaches.
                            const bool dormant = consolidate_reach_ < 1.5;
                            // Modes 3 AND 4 route the reach bias through hr (c-gated).
                            const bool mode3   = consolidate_reach_ > 2.5;
                            // Mode 4: BALANCE-GATED pull.  R5 measured mode 3's
                            // always-on whole-body pull dragging every pose 2-3x
                            // closer to home but costing the race everywhere (no seed
                            // reached 30 fall-free seconds).  The scale s is the
                            // balance subset's own satisfaction against the SAME 0.15
                            // unit-channel fraction the gate uses — no new constant —
                            // and the feedback sign is self-limiting: pull → tilt →
                            // s falls → pull backs off.  During chaos s = 0 exactly.
                            const bool mode4   = consolidate_reach_ > 3.5
                                                 && consolidate_reach_ < 4.5;
                            // Mode 5: BIAS-ONLY reach.  Seven arms measured the same
                            // two walls: a reach force live before consolidation loses
                            // the race (R4b/R5/R5b), and one waking abruptly after it
                            // breaks the basin (R4d).  Mode 5 has NO reach C-pull at
                            // all — pre-consolidation is bit-identical to control by
                            // construction — and hr then walks the equilibrium at the
                            // µ-rate consolidate_reach_lr through the consolidated C's
                            // live feedback: quasi-static drift, not a waking force.
                            // A fall collapses c (force fades c·hr), the brief
                            // plasticity burst re-learns near the edge, consolidation
                            // re-arms, the walk resumes — a ratchet whose pawl is
                            // consolidation itself.
                            const bool mode5   = consolidate_reach_ > 4.5;
                            const float bal_s  = mode4
                                ? std::clamp(1.0f - state_prior_gate_ema_ / 0.15f,
                                             0.0f, 1.0f)
                                : 1.0f;
                            const float lw_raw  = reach_k ? (mode5 ? 0.0f
                                                            : dormant ? lw * consolidate_c_
                                                                      : lw * bal_s)
                                                          : lw;
                            const float hlw_raw = reach_k ? lw_raw : hlw;
                            // state_prior_gate_weight: the gate (attitude) subset's
                            // PRECISION relative to the rest of the prior — its descent,
                            // C and h alike, runs at gw× the rate (1 = byte-identical;
                            // the reach terms are never in the subset).  See the param's
                            // note for the §12.5 measurement behind it.
                            const float gw = (consolidate_n_ > 0.0 && int(k) < int(consolidate_n_))
                                             ? float(state_prior_gate_weight_) : 1.0f;
                            // state_prior_weights: this index's own precision (empty = 1, byte-identical)
                            float pw = (k < state_prior_weights_.size()) ? float(state_prior_weights_[k]) : 1.0f;
                            if (k < L.gate_g.size() && !state_prior_gated_by_.empty()) pw *= L.gate_g[k];   // the pace gate
                            const float lw_k  = gw * lw_raw * pw;
                            const float hlw_k = gw * hlw_raw * pw;
                            if (reach_k) reach_lw_last_ = lw_k;
                            const bool split = state_prior_split_ > 0.0;
                            if (split && L.Cp.rows() != m) L.Cp = Eigen::MatrixXf::Zero(m, n);
                            Eigen::MatrixXf& Cdst = split ? L.Cp : L.C;
                            // The step's G must be the TRUE actuator Jacobian — the
                            // operating point the body actually ran, INCLUDING the
                            // calm squelch (and Cp in split mode).  Computed blind,
                            // the descent writes at G≈1 into a rail of its own
                            // making and the target columns grow without bound —
                            // measured in split mode (|u| 0.994 at C 0.03) and
                            // AGAIN in shared mode under the R2 regime calm
                            // (attitude columns to 103, the 25-minute quiet
                            // re-inflating).  Honest G restores the self-limit.
                            Eigen::VectorXf Gt = G.diagonal();
                            // Mirror the command path's act-rest view, or G lies at
                            // the efference columns.
                            const float ract = (consolidate_rests_act_ > 0.0)
                                ? 1.0f - float(consolidate_rests_act_) * consolidate_c_
                                : 1.0f;
                            Eigen::VectorXf pxr = L.prev_x;
                            if (ract < 1.0f && n >= 3 * m)
                                for (int jj = 0; jj < m; ++jj) pxr[3 * jj + 1] *= ract;
                            if (split) {
                                Eigen::VectorXf zt = L.last_mult * (L.C * pxr + L.h
                                                                    + float(consolidate_c_) * L.hr)
                                                     + L.Cp * pxr;
                                for (int j = 0; j < m; ++j) {
                                    const float t = std::tanh(zt[j]);
                                    Gt[j] = 1.0f - t * t;
                                }
                            } else if (L.last_mult < 1.0f) {
                                // shared C under the squelch: z_actual =
                                // mult·(z − z_att) + z_att; recompute G there.
                                Eigen::VectorXf zfull = L.C * pxr + L.h
                                                        + float(consolidate_c_) * L.hr;
                                Eigen::VectorXf zatt  = Eigen::VectorXf::Zero(m);
                                for (size_t kk = 0; kk < state_prior_indices_.size(); ++kk) {
                                    int ai = int(state_prior_indices_[kk]);
                                    if (ai < 0) ai += n;
                                    if (ai < 0 || ai >= n) continue;
                                    // Must mirror the command path's exemption subset
                                    // exactly, or G is dishonest at the reach columns.
                                    if (consolidate_reach_ > 0.0
                                        && (consolidate_reach_ < 1.5 || consolidate_reach_ > 3.5)
                                        && consolidate_n_ > 0.0
                                        && int(kk) >= int(consolidate_n_)) continue;
                                    if (calm_exempt_n_ > 0.0 && int(kk) >= int(calm_exempt_n_)) continue;
                                    zatt.noalias() += L.C.col(ai) * L.prev_x[ai];
                                }
                                for (int j = 0; j < m; ++j) {
                                    const float zt = L.last_mult * (zfull[j] - zatt[j]) + zatt[j];
                                    const float t = std::tanh(zt);
                                    Gt[j] = 1.0f - t * t;
                                }
                            }
                            const int motor_limit = (k < state_prior_motors_.size() && state_prior_motors_[k] > 0.0) ? int(state_prior_motors_[k]) : m;
                            for (int j = 0; j < m; ++j) {
                                if (j >= motor_limit) continue;   // the prior's motor mask: this index does not descend through motor j
                                const float g = lw_k * e * L.A(idx, j) * Gt[j] / anorm;
                                if (k < state_prior_c_weights_.size()) {   // the feedback half's own weight (the h half below uses g unscaled)
                                    const float cw = float(state_prior_c_weights_[k]);
                                    if (cw != 0.0f) Cdst.row(j).noalias() += (cw * g) * L.prev_x.transpose();
                                } else {
                                    Cdst.row(j).noalias() += g * L.prev_x.transpose();
                                }
                                // h with CONDITIONAL ANTI-WINDUP.  The roles dissociate
                                // cleanly (measured, this lever's plant): C is what
                                // BALANCES (feedback; C-only passed the unstable-plant
                                // test) and h is what REACHES a target away from the
                                // current state (C·x cannot push off x≈0; direction
                                // failed without h).  h's failure mode is the classic
                                // saturated-integrator windup: during a fall the error
                                // rails one-sided for a whole epoch and h integrates a
                                // DC that then destabilises the NEXT epoch (traced:
                                // balanced 4500 ticks, h crept 0.2→3.5, collapsed, never
                                // recovered — the repo's homeostat-windup lesson in
                                // miniature).  So: block only the rail-DEEPENING update
                                // (command already saturated in g's own direction);
                                // an unwinding update always passes.
                                const float t_j = std::tanh(z[j]);
                                const float gh = (lw_k > 0.0f) ? g * (hlw_k / lw_k) : 0.0f;
                                const bool deepening = std::fabs(t_j) > 0.95f
                                                       && ((gh > 0.0f) == (t_j > 0.0f));
                                // Modes 3-5: the reach's bias goes to hr, written only
                                // in consolidated quiet (rate ∝ c) — at c = 0 nothing
                                // accumulates (no chaos windup, the R4e disease), and
                                // the applied force c·hr ramps in/out with consolidation
                                // (no waking jolt, the R4d disease).  Mode 5 writes at
                                // its own µ-rate (consolidate_reach_lr): g is zero
                                // there (no C-pull), so the GN step is rebuilt at the
                                // reach rate directly.
                                if (reach_k && mode5) {
                                    const float ghr = float(consolidate_reach_lr_)
                                        * e * L.A(idx, j) * Gt[j] / anorm
                                        * consolidate_c_;
                                    const bool deep_r = std::fabs(t_j) > 0.95f
                                                        && ((ghr > 0.0f) == (t_j > 0.0f));
                                    if (!deep_r) L.hr[j] += ghr;
                                } else if (!deepening) {
                                    if (reach_k && mode3)
                                        L.hr[j] += gh * consolidate_c_;
                                    else
                                        L.h[j] += gh;
                                }
                            }
                            sp_err += std::fabs(e); ++sp_n;
                            if (int(k) < int(consolidate_n_)) { gate_err += std::fabs(e); ++gate_n; }
                        }
                    }
                    // Frozen-meter lesson (2026-08-14): an inactive prior must DECAY the
                    // meter, or a mid-run gain drop reads as "still pulling" in the (d)-test.
                    state_prior_err_ema_ += 0.01f * ((sp_n ? sp_err / float(sp_n) : 0.0f)
                                                     - state_prior_err_ema_);
                    // The gate subset's own EMA (same cadence, same frozen-meter decay).
                    state_prior_gate_ema_ += 0.01f * ((gate_n ? gate_err / float(gate_n) : 0.0f)
                                                      - state_prior_gate_ema_);
                    gate_err_inst_ = gate_n ? gate_err / float(gate_n) : 0.0f;
                    // The calm reference: the same error on a ~40 s horizon.  The
                    // annealing ratio short/long is self-scaled — no constant to
                    // tune to the signal (§5.5).
                    state_prior_err_long_ += 0.0005f * ((sp_n ? sp_err / float(sp_n) : 0.0f)
                                                        - state_prior_err_long_);
                    state_prior_applied_ = sp_n;
                    // Consolidation reference: peak of the INSTANT error (falls
                    // drive it to 0.5+), minutes-scale decay.  Peaking the
                    // smoothed EMA diluted fall spikes toward the standing level
                    // and 0.2·peak became unreachably strict (measured: cons
                    // stayed 0.00 in every seed, including ones standing at 1.0).
                    if (sp_n && leg == 0)
                        sp_err_peak_ = std::max(sp_err_peak_ * 0.9999f, sp_err / float(sp_n));
                    // R2: the ACTIVE bank's own prior-error EMA — the discrete
                    // calm key's statistic (slow, regime-local, storm-proof).
                    if (sp_n && L.active_bank >= 0 && L.active_bank < int(L.banks.size())) {
                        auto& bk = L.banks[size_t(L.active_bank)];
                        const float e = sp_err / float(sp_n);
                        bk.sp_err = (bk.sp_err < 0.0f) ? e : bk.sp_err + 0.01f * (e - bk.sp_err);
                    }
                }
                // Phase-conditioned feed-forward: train Cphi to REDUCE the keyframe error (x* − x)
                // at the command phase — NOT HK surprise (which damps motion).  Self-limiting: as
                // the bias moves the body toward x*, the error shrinks and learning stops.  Small
                // L2 decay bounds it.  This is the "alternate learning signal".
                if (embed && (kf_ok || pl_ok) && n >= 3 * m) {
                    for (int j = 0; j < m; ++j) {
                        if (eff_w[j] <= 0.0f) continue;
                        float e = eff_t[j] - L.x[3 * j];   // x*_eff − x toward the fused posture
                        L.Cphi.row(j).noalias() += float(embed_lr_) * e * L.prev_phi_ctx.transpose();
                    }
                    if (embed_decay_ > 0.0) L.Cphi *= (1.0f - float(embed_decay_));
                }
                // Velocity feed-forward (the propulsive push): train Cvel to reduce the VELOCITY
                // error (v* − ẋ) at the command phase, where ẋ = the joint delta (state index 3j+2).
                // Same self-limiting form + L2 bound as Cphi, but the target is the phase-indexed
                // velocity, not the pose — so it keeps driving even when the posture error is 0
                // (moving THROUGH the pose = propulsion).  Zero + inert unless the velocity socket
                // is wired (byte-identical HK otherwise).
                if (embed && obj_vel_seen_[leg] && obj_vel_weight_[leg] > 0.0f
                    && obj_vel_target_[leg].size() == m && n >= 3 * m) {
                    for (int j = 0; j < m; ++j) {
                        float ev = obj_vel_target_[leg][j] - L.x[3 * j + 2];  // v* − ẋ (delta component)
                        L.Cvel.row(j).noalias() += float(embed_lr_) * ev * L.prev_phi_ctx.transpose();
                    }
                    if (embed_decay_ > 0.0) L.Cvel *= (1.0f - float(embed_decay_));
                }

                // (3) anti-saturation — surrogate for the dropped ∂G term.  Penalty
                //     ∝ zᵢ·tanh²(zᵢ): inert in the linear band, strong at the rails,
                //     so the controller can commit but cannot run to g'=0 and freeze.
                if (sat_lr_ > 0.0) {
                    for (int i = 0; i < m; ++i) {
                        float ti = std::tanh(z[i]);
                        float gsat = z[i] * ti * ti;               // ∝ saturation push-back
                        L.C.row(i).noalias() -= float(sat_lr_) * gsat * L.prev_x.transpose();
                        L.h[i] -= float(sat_lr_) * gsat;
                    }
                }
                // I2 companion: the explicit bound on C and h that lets sat_lr be retired
                // without reproducing its windup.  PM's `damping`.
                if (ctrl_damping_ > 0.0) {
                    // ctrl_damping_lr_scaled: weight decay is PART OF LEARNING —
                    // when consolidation rests the learning, the decay rests too.
                    // Measured both ways: unscaled decay at cons=1 shrank a frozen
                    // C to zero (R9c, 24 falls/min at cons 1.00); and with NO decay
                    // the tall fight ratchets C unboundedly (40-60 unfiltered,
                    // 108-248 through the servo filter — the descent pushes harder
                    // through any attenuation because nothing prices gain).
                    const float d = float(ctrl_damping_)
                                    * (ctrl_damping_lr_scaled_ > 0.0 ? lr_scale : 1.0f);
                    L.C *= (1.0f - d);
                    L.h *= (1.0f - d);
                }
                // STATE-PRIOR ISOLATION (the W5 lesion) — LAST writer of C in the update, so
                // nothing downstream repopulates a column the lesion has taken out.  See the
                // state_prior_isolate docstring for what it tests and why h is spared.
                if (state_prior_isolate_ > 0.0 && !state_prior_indices_.empty()) {
                    if (int(prior_col_keep_.size()) != n) prior_col_keep_.assign(size_t(n), 0);
                    else std::fill(prior_col_keep_.begin(), prior_col_keep_.end(), 0);
                    int kept = 0;
                    for (double di : state_prior_indices_) {
                        int idx = int(di);
                        if (idx < 0) idx += n;
                        if (idx < 0 || idx >= n) continue;          // out of range: skip, as part 2 does
                        if (!prior_col_keep_[size_t(idx)]) { prior_col_keep_[size_t(idx)] = 1; ++kept; }
                    }
                    if (kept > 0) {                                  // every index out of range = no lesion
                        for (int i = 0; i < n; ++i) {
                            if (prior_col_keep_[size_t(i)]) continue;
                            L.C.col(i).setZero();
                            if (L.Cp.rows() == m && L.Cp.cols() == n) L.Cp.col(i).setZero();
                        }
                        state_prior_isolate_kept_ = kept;
                    }
                }
                L.gain_ema = (1.0f - kTeleEmaAlpha) * L.gain_ema + kTeleEmaAlpha * Lp.norm();
                L.sat_ema  = (1.0f - kTeleEmaAlpha) * L.sat_ema  + kTeleEmaAlpha * (sat / float(m));
            }
        }

        // ---- Emit the new command ----
        Eigen::VectorXf y(m);
        if (warmup) {
            if (babble_isolate_ > 0.0) {
                // Structured babble: one motor IN THE WHOLE INSTANCE at a time,
                // held pulse, alternating sign — the empirically measured
                // identification shape (see the babble_isolate docstring).
                // Time-multiplexed ACROSS legs too: on a mirrored body, left and
                // right pulsing the same motor index simultaneously cancel in the
                // very channel being identified (measured: both hips' pitch
                // authority regressed to ~0 with scrambled signs until the legs
                // were staggered).
                const int64_t slot   = (L.steps_seen - 1) / std::max(1, babble_hold_);
                const int     active = int(slot % int64_t(n_legs_));
                y.setZero();
                int   pulse_motor = -1; float pulse_sign = 0.0f;
                if (leg == active) {
                    const int64_t lslot = slot / int64_t(n_legs_);
                    pulse_motor = int((lslot / 2) % int64_t(m));   // m0+, m0−, m1+, m1−, …
                    pulse_sign  = (lslot % 2 == 0) ? 1.0f : -1.0f;
                    y[pulse_motor] = pulse_sign * float(babble_scale_);
                }
                // PAIRED-DIFFERENCE IDENTIFICATION (the probe's estimator, inside
                // the module's own babble).  Continuous LMS through pulse
                // aftermaths mis-attributes the pendulum's delayed counter-swing
                // to whatever motor pulses next (measured: the higher-authority
                // hip's sign inverted while its mirror identified).  The babble
                // KNOWS its own pulse structure, so it can difference over the
                // pulse window exactly as the probe does and write A's column
                // with a clean per-tick response.  Self-experiment: the module's
                // own commands, its own sensors, nothing external.
                // ANTISYMMETRIC PAIRS, exactly as the probe measures: the body's own
                // topple drift rides every window and is ~20x the pulse effect, and
                // it GROWS — so unpaired windows invert columns wholesale (measured:
                // 4/5 signs flipped, deterministically).  A +/− pair on the same
                // motor cancels the drift to first order; only completed pairs
                // write the column.  The write happens at the window's FINAL tick
                // (not the next boundary), so a harness settle scheduled between
                // pairs cannot swallow a completed measurement; the final command's
                // one-tick-late effect is excluded by construction, hence the
                // (hold−1) denominator and the x0 capture at the window's first
                // tick.
                {
                    const int hold = std::max(2, babble_hold_);
                    const bool window_starts    = ((L.steps_seen - 1) % int64_t(hold)) == 0;
                    const bool window_completes = (L.steps_seen % int64_t(hold)) == 0;
                    if (window_starts) {
                        L.pulse_motor = pulse_motor;   // −1 when this leg is passive
                        L.pulse_sign  = pulse_sign;
                        L.pulse_x0    = L.x;
                    }
                    if (window_completes && L.pulse_motor >= 0 && L.pulse_motor == pulse_motor
                        && L.pulse_x0.size() == n) {
                        const Eigen::VectorXf d = (L.x - L.pulse_x0) / float(hold - 1);
                        if (L.pulse_sign > 0.0f) {
                            L.pulse_dplus = d;                   // first half of the pair
                            L.pulse_dplus_motor = L.pulse_motor;
                        } else if (L.pulse_dplus_motor == L.pulse_motor
                                   && L.pulse_dplus.size() == n) {
                            const Eigen::VectorXf resp =
                                (L.pulse_dplus - d) / (2.0f * float(babble_scale_));
                            L.A.col(L.pulse_motor) =
                                0.8f * L.A.col(L.pulse_motor) + 0.2f * resp;
                            L.pulse_dplus_motor = -1;
                        }
                        L.pulse_motor = -1;                      // window consumed
                    }
                }
            } else {
                // motor babble: small random commands so the model learns A,B,b before
                // the controller rides the loop.
                std::uniform_real_distribution<float> ud(-float(babble_scale_), float(babble_scale_));
                for (int j = 0; j < m; ++j) y[j] = std::clamp(ud(L.babble_rng), -1.0f, 1.0f);
            }
        } else {
            // per-leg homeostat gain scales the HK oscillation toward amp_target
            float ag = (amp_homeo_gain_ > 0.0) ? L.amp_gain : 1.0f;
            // Panic boosts motor_gain for stronger escape thrust.
            float mg = float(motor_gain_) * (1.0f + pe * (float(panic_motor_mult_) - 1.0f));
            // ── RUNG 1: ACT ON THE PREDICTED STATE ──────────────────────────────
            // The forward model x̂ = A·y + b is already learned online, but today it is
            // consumed ONLY to form the residual: the loop predicts to LEARN and never to
            // ACT (docs/plans-and-designs/motor_layer_is_reactive.md).  The controller
            // reads x_t, so it always acts on stale state -- and every loop has delay
            // (sensing, filtering, actuation).  Feeding it x̂ instead compensates ALL of
            // that with a quantity we already compute each tick.  It also subsumes the
            // phase-filter failures: L.phase times the power stroke, so lag there fires
            // the stroke late; the general fix is to act ahead, not to filter better.
            //
            // ⚠ THE CIRCULARITY.  x̂_{t+1} = A·y_t + b needs y_t, which is what we are
            // computing.  Two resolutions, both shipped so they can be compared:
            //   mode 0 (default) FIXED POINT -- one Jacobi iteration: y⁰ from x, then
            //     x̂ from y⁰, then y¹ from x̂.  A true one-step lookahead, one extra matmul.
            //   mode 1 PREV-ACTION -- x̂ = A·prev_y + b.  Assumes action continuity; the
            //     CHEAP CONTROL.  If it matches mode 0, the effect is not lookahead.
            // lookahead_null drops the A·y term (x̂ := b), testing whether the benefit is
            // the model's DYNAMICS or merely shrinking x toward a constant.
            // gain 0 => x_eff == x exactly => byte-identical to MotorEPM.
            // The reach bias rides with h everywhere h appears (command AND the
            // honest-G reconstructions below), applied as c·hr — zero until mode 3
            // writes hr, so plain adds are byte-identical for every other config.
            const float cr = float(consolidate_c_);
            // consolidate_rests_act: scale the ACT (efference-copy) elements the
            // COMMAND sees by (1 − gain·c).  The measured motivation (the energy
            // study's lesion, 2026-09-01): the tall stance's ~5.5 Hz whole-body
            // limit cycle survived 10× gain reduction, dither removal and a full
            // freeze — and collapsed 160× (11.1 → 0.069 mrad/tick, quieter than
            // the slump) the moment C's act columns were zeroed.  Command-self-
            // feedback at one-tick lag is the oscillator; at earned stillness it
            // is pure fuel.  Learning still sees the TRUE x (efference stays for
            // identification and gait), and a fall collapses c, restoring the
            // full pathway with plasticity.
            const float act_s = (consolidate_rests_act_ > 0.0)
                ? 1.0f - float(consolidate_rests_act_) * consolidate_c_ : 1.0f;
            const bool  rest_act = act_s < 1.0f && L.n >= 3 * m;
            Eigen::VectorXf x_cmd;
            if (rest_act) {
                x_cmd = L.x;
                for (int j = 0; j < m; ++j) x_cmd[3 * j + 1] *= act_s;
            }
            y = wb_on ? Eigen::VectorXf(Zw_.segment(leg * m, m))   // I7: this leg's slice
                      : Eigen::VectorXf(L.C * (rest_act ? x_cmd : L.x) + L.h + cr * L.hr);
            if (!wb_on && lookahead_gain_ != 0.0 && L.A.size() > 0 && L.have_prev) {
                const float lam = float(lookahead_gain_);
                Eigen::VectorXf y0 = y;                       // pre-tanh operating point
                for (int j = 0; j < m; ++j) y0[j] = std::tanh(y0[j]);
                const Eigen::VectorXf& yref =
                    (lookahead_mode_ >= 1.0) ? L.prev_y : y0;  // mode 1 = the cheap control
                Eigen::VectorXf xhat = (lookahead_null_ > 0.0)
                    ? Eigen::VectorXf(L.b)                     // null: no dynamics term
                    : Eigen::VectorXf(L.A * yref + L.b);
                if (lookahead_null_ <= 0.0 && state_model_lr_ > 0.0 && L.Bx.rows() == L.x.size())
                    xhat.noalias() += L.Bx * L.x;              // the state term of the same model
                if (xhat.size() == L.x.size()) {
                    Eigen::VectorXf x_eff = (1.0f - lam) * L.x + lam * xhat;
                    if (rest_act)
                        for (int j = 0; j < m; ++j) x_eff[3 * j + 1] *= act_s;
                    y = L.C * x_eff + L.h + cr * L.hr;
                    la_dev_ema_ = (1.0f - kTeleEmaAlpha) * la_dev_ema_
                                + kTeleEmaAlpha * (x_eff - L.x).norm();
                }
            }
            if (cpg_embed_ && cpg_seen_) {
                Eigen::Vector2f ctx(std::cos(cpg_phase_), std::sin(cpg_phase_));
                y.noalias() += L.Cphi * ctx;   // posture feed-forward (pose)
                y.noalias() += L.Cvel * ctx;   // velocity feed-forward (propulsive push; 0 until trained)
            }
            // Exploration-precision annealing (state_prior_calm > 0): squelch the
            // NON-attitude part of the pre-tanh command by the prior error's
            // short/long EMA ratio; the prior's own feedback columns keep full
            // slope.  See the param docstring for the measured motivation.
            if (state_prior_split_ > 0.0 && L.Cp.rows() == m) {
                // Separated controllers: the ENTIRE legacy z is HK content; the
                // prior's own term is added outside the squelch.  See the
                // state_prior_split docstring for the measured motivation.
                float mult = 1.0f;
                if (state_prior_calm_ > 0.0 || state_prior_calm_fixed_ > 0.0) {
                    float e_now = 0.0f; int e_n = 0;
                    const auto& key_idx = state_prior_calm_indices_.empty()
                                          ? state_prior_indices_ : state_prior_calm_indices_;
                    for (double di : key_idx) {
                        int idx = int(di);
                        if (idx < 0) idx += L.n;
                        if (idx < 0 || idx >= L.n) continue;
                        e_now += std::fabs(L.x[idx]); ++e_n;
                    }
                    if (e_n) e_now /= float(e_n);
                    float target;
                    if (state_prior_calm_mode_ > 0.0) {
                        // R2: the regime key — the active bank's slow prior-error
                        // EMA against the worst across banks.  Discrete, regime-
                        // local, storm-proof; 1.0 (full drive) until banks engage.
                        target = 1.0f;
                        if (L.active_bank >= 0 && L.active_bank < int(L.banks.size())
                            && L.banks[size_t(L.active_bank)].sp_err >= 0.0f) {
                            float ref = 0.0f;
                            for (auto const& bk : L.banks)
                                if (bk.sp_err >= 0.0f && bk.samples > 500)
                                    ref = std::max(ref, bk.sp_err);
                            if (ref > 1e-6f)
                                target = std::clamp(
                                    L.banks[size_t(L.active_bank)].sp_err / ref, 0.1f, 1.0f);
                        }
                    } else {
                        L.calm_peak = std::max(L.calm_peak * 0.999f, e_now);
                        target = std::clamp(e_now / (L.calm_peak + 1e-6f), 0.1f, 1.0f);
                    }
                    const float k = (target > L.calm_state) ? 0.2f : 0.03f;
                    L.calm_state += k * (target - L.calm_state);
                    mult = 1.0f - float(state_prior_calm_) * (1.0f - L.calm_state);
                    if (state_prior_calm_fixed_ > 0.0) mult = float(state_prior_calm_fixed_);
                }
                if (state_prior_damping_ > 0.0) L.Cp *= (1.0f - float(state_prior_damping_));
                y = mult * y + L.Cp * L.x;
                calm_mult_ = mult;
                L.last_mult = mult;
            } else if (state_prior_calm_ > 0.0 && state_prior_gain_ > 0.0
                && !state_prior_indices_.empty()
                && state_prior_indices_.size() == state_prior_targets_.size()) {
                Eigen::VectorXf z_att = Eigen::VectorXf::Zero(m);
                for (size_t k = 0; k < state_prior_indices_.size(); ++k) {
                    int idx = int(state_prior_indices_[k]);
                    if (idx < 0) idx += L.n;
                    if (idx < 0 || idx >= L.n) continue;
                    // Reach terms are NEVER calm-exempt: the exemption exists so the
                    // BALANCE error keeps full slope through the squelch; granting it
                    // to a reach column hands the HK loop a new full-gain channel
                    // (measured, R4c: listed-but-dormant head-CoM columns, all three
                    // standing seeds degraded).  The reach pull acts through the
                    // squelched slope — honest-G below must use this same subset.
                    // (Modes 1 and 4: mode 2 keeps R4b's full exemption, the measured
                    // semantics under which seed 4 stood permanently with the pull;
                    // mode 4 scopes it away so chaos phases match control exactly.)
                    if (consolidate_reach_ > 0.0
                        && (consolidate_reach_ < 1.5 || consolidate_reach_ > 3.5)
                        && consolidate_n_ > 0.0
                        && int(k) >= int(consolidate_n_)) continue;
                    // calm_exempt_n (R9d, the energy study): with a whole-body prior
                    // the exemption covers 8-9 of the state's columns and the squelch
                    // loses its bite — the tall stance ran at full slope everywhere,
                    // C norms 40-60, ~12 mrad/tick of limit-cycle oscillation.  Scope
                    // the exemption to the first N indices (the balance subset);
                    // position columns ride the squelch.  0 = all (legacy).
                    if (calm_exempt_n_ > 0.0 && int(k) >= int(calm_exempt_n_)) continue;
                    z_att.noalias() += L.C.col(idx) * L.x[idx];
                }
                // The calm KEY reads its own index list (angles), not the full
                // prior (whose rate elements are the storm) — see the
                // state_prior_calm_indices docstring.
                float e_now = 0.0f; int e_n = 0;
                const auto& key_idx = state_prior_calm_indices_.empty()
                                      ? state_prior_indices_ : state_prior_calm_indices_;
                for (double di : key_idx) {
                    int idx = int(di);
                    if (idx < 0) idx += L.n;
                    if (idx < 0 || idx >= L.n) continue;
                    e_now += std::fabs(L.x[idx]); ++e_n;
                }
                if (e_n) e_now /= float(e_n);
                // Keyed to the INSTANTANEOUS attitude error against its own
                // long-run scale — not to improvement.  The first (short/long
                // EMA) version was measured null: the storm prevents the very
                // improvement that would have quieted it, a self-referential
                // trap.  Per-tick state avoids it: standing moments are quiet
                // the moment they happen, and a shove restores full drive the
                // same tick — the scaffold's own quiet-until-perturbed shape.
                // FOURTH iteration, and the reference was the bug all along: an
                // average of the error is ≈ the error half the time BY
                // CONSTRUCTION, so target ≈ 1 and no key can engage (measured
                // three ways).  The honest reference for "how bad is bad" is the
                // error's own decaying PEAK — falls dominate it — so a typical
                // standing moment reads as a small fraction and the squelch
                // engages, while a genuine perturbation drives e toward the peak
                // and releases full drive.  Peak decay 0.999/tick (~20 s); the
                // ratchet stays (attack 0.005, release 0.2) so single noisy
                // ticks cannot flip the state.  All dimensionless, self-scaled.
                float target;
                if (state_prior_calm_mode_ > 0.0) {
                    // R2: the regime key — see the split branch and the
                    // state_prior_calm_mode docstring.
                    target = 1.0f;
                    if (L.active_bank >= 0 && L.active_bank < int(L.banks.size())
                        && L.banks[size_t(L.active_bank)].sp_err >= 0.0f) {
                        float ref = 0.0f;
                        for (auto const& bk : L.banks)
                            if (bk.sp_err >= 0.0f && bk.samples > 500)
                                ref = std::max(ref, bk.sp_err);
                        if (ref > 1e-6f)
                            target = std::clamp(
                                L.banks[size_t(L.active_bank)].sp_err / ref, 0.1f, 1.0f);
                    }
                } else {
                    L.calm_peak = std::max(L.calm_peak * 0.999f, e_now);
                    target = std::clamp(
                        e_now / (L.calm_peak + 1e-6f), 0.1f, 1.0f);
                }
                // Attack must FIT INSIDE an upright episode: at 0.005/tick the
                // descent needed ~300 consecutive quiet ticks while episodes ran
                // 100–150, and every fall's release reset it — the squelch never
                // accumulated (measured).  0.03 descends in ~2 s.
                const float k = (target > L.calm_state) ? 0.2f : 0.03f;
                L.calm_state += k * (target - L.calm_state);
                float mult = 1.0f - float(state_prior_calm_) * (1.0f - L.calm_state);
                if (state_prior_calm_fixed_ > 0.0) mult = float(state_prior_calm_fixed_);
                y = z_att + mult * (y - z_att);
                calm_mult_ = mult;
                L.last_mult = mult;
            } else {
                calm_mult_ = 1.0f;
            }
            // ── THE MODEL-IMPLIED STEP (W5 fork item (b)) ───────────────────────
            // The command that closes the prior's error in one identified step, solved as a
            // ridge least squares over the prior's own rows of A — what part 2's descent is
            // meant to converge to and, at the duck's intent boundary, does not (§17.26).
            // See the state_prior_step_gain docstring.  Pre-tanh, so it rides the same squash.
            if (L.prior_step.size() != m) L.prior_step = Eigen::VectorXf::Zero(m);
            else L.prior_step.setZero();
            if (!wb_on && state_prior_step_gain_ > 0.0 && !state_prior_indices_.empty()
                && state_prior_indices_.size() == state_prior_targets_.size()
                && L.A.rows() == L.n && L.A.cols() == m) {
                const int K = int(state_prior_indices_.size());
                Eigen::MatrixXf Ap(K, m);
                Eigen::VectorXf ep(K);
                int kk = 0;
                for (int k = 0; k < K; ++k) {
                    int idx = int(state_prior_indices_[size_t(k)]);
                    if (idx < 0) idx += L.n;
                    if (idx < 0 || idx >= L.n) continue;      // out of range: skip, as the descent does
                    Ap.row(kk) = L.A.row(idx);
                    const float tgs = (!state_prior_target_gated_by_.empty() && size_t(k) < L.tgate.size()) ? L.tgate[size_t(k)] : 1.0f;
                    ep[kk] = float(state_prior_targets_[size_t(k)]) * tgs - L.x[idx];
                    // state_prior_weights: a weighted least squares, the row and its error scaled by sqrt(w)
                    // (absent = 1, byte-identical; 0 = the row has no say in the step)
                    if (size_t(k) < state_prior_weights_.size() || (!state_prior_gated_by_.empty() && size_t(k) < L.gate_g.size())) {
                        float wk = size_t(k) < state_prior_weights_.size() ? float(state_prior_weights_[size_t(k)]) : 1.0f;
                        if (!state_prior_gated_by_.empty() && size_t(k) < L.gate_g.size()) wk *= L.gate_g[size_t(k)];   // the pace gate
                        const float sw = std::sqrt(std::max(0.0f, wk));
                        Ap.row(kk) *= sw; ep[kk] *= sw;
                    }
                    ++kk;
                }
                if (kk > 0) {
                    const Eigen::MatrixXf Aps = Ap.topRows(kk);
                    Eigen::MatrixXf H = Aps.transpose() * Aps;
                    H.diagonal().array() += float(reg_eps_);  // the module's own ridge — no new constant
                    Eigen::VectorXf step = H.ldlt().solve(Aps.transpose() * ep.head(kk));
                    for (int j = 0; j < m; ++j)
                        step[j] = float(state_prior_step_gain_) * std::clamp(step[j], -1.0f, 1.0f);
                    y.noalias() += step;
                    L.prior_step = step;
                    state_prior_step_norm_ = step.norm();
                }
            }
            for (int j = 0; j < m; ++j) y[j] = mg * ag * std::tanh(y[j]);
            // Phase-0 saturation instrument: HK's own contribution, BEFORE any of the
            // additive terms below and before the ±1 clamp at the end of this block.
            if (int(sat_hk_abs_.size()) != m) {
                sat_hk_abs_.assign(m, 0.0);   sat_pre_abs_.assign(m, 0.0);
                sat_pre_max_.assign(m, 0.0);  sat_clip_hits_.assign(m, 0.0);
                sat_n_ = 0.0;
            }
            for (int j = 0; j < m; ++j) sat_hk_abs_[j] += std::fabs(double(y[j]));
        }
        // Postural reflex (spinal-tone analog): pull hip2+knee toward the standing
        // REST pose (proprio pos=0).  State layout is [pos,act,delta] per joint, so
        // joint j's position is x[3j].  Applied to motors j>=1 (skip hip1=yaw, which
        // the body sign-flips per leg).  Composes under HK, then clamp once.
        // hip1 included: the body's HIP1_SPLAY_OUT_SIGN is uniform (+1,+1,+1,+1),
        // so the command→pos sign is consistent across legs — no per-leg flip.
        // Holding all three joints near the spawn stance keeps the legs inside
        // their mechanical-advantage envelope (the knees were driving to max
        // hyperextension and splaying the body flat).
        if (postural_gain_ > 0.0 && n >= 3 * m && L.rest_captured) {
            // Per-joint spring: the array is a RELATIVE profile (multiplier) on the
            // global tone scalar postural_gain — so postural_gain stays an honest
            // global knob (turning it up firms EVERY joint) and the array only shapes
            // the profile.  e.g. profile [1,0.3,1] LOOSENS hip2 to 30% of the global
            // tone so the learned C/Cphi stroke rides ON TOP of the reflex (the
            // height-homeostat push-up stays full strength below), while hip1/knee
            // stay at full tone for stance.  Empty/mis-sized array = 1.0 (uniform).
            const bool pjg = int(postural_gain_joints_.size()) == m;
            for (int j = 0; j < m; ++j) {
                float g = float(postural_gain_) * (pjg ? float(postural_gain_joints_[j]) : 1.0f);
                if (g > 0.0f) y[j] -= g * (L.x[3 * j] - L.rest_pos[j]);
            }
        }
        // Chassis-height homeostat output: drive the femur-LIFT joint (hip2, index
        // 1) — NOT the knee.  The knee carries the stepping rhythm (HK + coupling);
        // a DC bias there clamps the swing and kills the gait (the body fought the
        // dead spider pose).  hip2 angles the upper leg down → with feet planted the
        // hip (chassis) rises — height set on a joint SEPARATE from the rhythm.
        // Sign empirically confirmed (positive height_bias raises chassis_y).
        // Post-warmup so motor babble can explore upward and discover the ceiling.
        // ⚠ THE COMMENT ABOVE RECORDS A PRIOR REFUTATION of driving the knee from
        // here: "a DC bias there clamps the swing and kills the gait (the body fought
        // the dead spider pose)".  That verdict stands FOR A DC BIAS.  height_lift_knee
        // is not one: `lift` is multiplied by height_rest_frac_, which is ~0 whenever
        // the body is cruising (it fully fades at fwd_progress 0.025 and the body runs
        // ~0.049), so this acts at REST and during STAND-UP and is absent from the gait
        // it was previously found to clamp.  Same distinction that made the stance-gated
        // knee tuck work where a blind DC knee bias killed the gait (CLAUDE.md §1).
        // The swing metrics are therefore the ones that must be read on any A/B of it.
        if (!warmup && height_homeo_gain_ > 0.0 && m >= 2) {
            const float lift = kHeightLiftSign * height_bias_ * height_rest_frac_;
            y[1] += lift;                                    // fade lift out while moving
            // Same sign to the knee — see height_lift_knee.  knee+ tucks, which in
            // spider stance suspends the body higher; knee- would un-tuck and cancel.
            if (height_lift_knee_ > 0.0 && m >= 3)
                y[m - 1] += float(height_lift_knee_) * lift;
        }
        // Cruse/Walknet inter-leg coordination — v2 SEQUENCED LIFT.  Drives hip2 AND
        // knee (they share foot-height authority; either alone is too weak — measured
        // corr(foot_y,joint)≈0.27) to actually plant/clear the foot, not just DC-bias.
        // +cmd = plant firmly (foot down), −cmd = lift CLEAR (foot up): a leg held by a
        // neighbour plants to keep the support polygon; an unheld leg in its own swing
        // lifts clear so its hip1 forward stroke is a free swing, NOT a loaded pull
        // (the operator's swing-becomes-pull → yaw observation).
        if (!warmup && cruse_gain_ != 0.0 && m >= 2 && int(in_swing_.size()) == n_legs_) {
            int ant = cruse_anterior_[leg], con = cruse_contra_[leg];
            float hold = 0.0f;                                                // Rule 1 + Rule 3
            if (ant >= 0 && in_swing_[ant]) hold += 1.0f;                     // Rule 1: anterior swinging
            if (con >= 0 && in_swing_[con]) hold += float(cruse_rule3_weight_);// Rule 3: contralateral load
            bool released = (ant >= 0 && !in_swing_[ant]                      // Rule 2: anterior just planted
                             && ticks_since_plant_[ant] < cruse_rule2_window_);
            float cmd;
            if (hold > 0.0f)                     cmd =  hold;   // hold stance (neighbours win)
            else if (in_swing_[leg] || released) cmd = -1.0f;   // free to swing → lift clear
            else                                 cmd =  0.0f;   // unconstrained stance
            y[1]     += float(cruse_gain_) * cmd;    // hip2: +foot down (plant), −foot up (lift)
            y[m - 1] += -float(cruse_gain_) * cmd;   // knee reinforces the same foot-height move
            cruse_bias_acc_ += std::fabs(float(cruse_gain_) * cmd);
            ++cruse_bias_n_;
        }
        // Rule 5 (load distribution) — independent of the v2 lift so it can be tested
        // alone.  A STANCE leg presses its foot down ∝ how many OTHER legs are swinging
        // (taking up their shed weight) → more normal force → more friction → less scrub.
        if (!warmup && cruse_rule5_gain_ != 0.0 && m >= 2 && int(in_swing_.size()) == n_legs_
            && !in_swing_[leg]) {
            int n_sw = 0;
            for (int j = 0; j < n_legs_; ++j) if (j != leg && in_swing_[j]) ++n_sw;
            float load = float(cruse_rule5_gain_) * float(n_sw);
            y[1]     += load;    // +hip2 = press foot down (load for grip)
            y[m - 1] += -load;   // knee extends down with it
        }
        // REAR LANDING SEQUENCE part 2 (operator 2026-08-14): while a REAR leg
        // is PLANTED and its hip1 is actually SWEEPING (the power stroke), the
        // knee extends slightly so the shank pushes instead of riding tucked.
        // Scaled by the leg's own running |Δhip1| (self-scaled, §5) — a parked
        // hip1 gets no extension, so this cannot fire outside the stroke.
        if (!warmup && rear_push_ext_ > 0.0 && leg >= 2 && m >= 3
            && int(in_swing_.size()) == n_legs_ && !in_swing_[leg] && L.n >= 3 * m) {
            const float dh1 = std::fabs(L.x[2]);          // hip1 delta component
            dh1_ema_[leg] = 0.99f * dh1_ema_[leg] + 0.01f * dh1;
            if (dh1_ema_[leg] > 1e-5f) {
                const float sweep = std::min(1.0f, dh1 / (2.0f * dh1_ema_[leg]));
                y[m - 1] += -float(rear_push_ext_) * sweep;   // −knee = extend/push
                ++rear_push_ticks_;
            }
        }
        // STANCE-LIFT (belly-up while walking): a constant KNEE bias on PLANTED legs
        // only — raise the chassis off the feet it can push against without touching the
        // swing legs' rhythm.  Knee-only (no hip2 → no foot-lift traction loss).  Sign
        // set empirically (which knee dir raises the chassis on a planted foot).
        if (!warmup && stance_lift_gain_ != 0.0 && m >= 2 && int(in_swing_.size()) == n_legs_
            && !in_swing_[leg]) {
            // STROKE-DIRECTION-AWARE RELEASE (stance_release_frac; see the param text).
            // Recovery onset = the leg's OWN commanded hip1 delta flips sign mid-stance;
            // from then until liftoff the press is faded, because continuing to press a
            // foot whose stroke has turned around only buys braking shear (measured
            // −0.004…−0.015 g/tick) and a delayed lift.  The deadband is a numerical
            // guard against zero-chatter, not a tuned threshold: commanded per-tick
            // deltas run ~0.1 here (max_dctrl caps at 0.05 per joint pre-gain).
            float press = 1.0f;
            if (stance_release_frac_ > 0.0 && leg < int(sr_released_.size())
                && L.prev_y.size() > 0 && L.prev_prev_y.size() > 0) {
                if (!sr_was_stance_[leg]) {          // touchdown: start bout pressed
                    sr_released_[leg] = false;
                    sr_prev_dh1_[leg] = 0.0f;
                }
                sr_was_stance_[leg] = true;
                const float dh1 = L.prev_y[0] - L.prev_prev_y[0];
                constexpr float kSrDead = 2e-4f;
                if (std::fabs(dh1) > kSrDead) {
                    if (sr_prev_dh1_[leg] != 0.0f && dh1 * sr_prev_dh1_[leg] < 0.0f)
                        sr_released_[leg] = true;    // commanded reversal → recovery
                    sr_prev_dh1_[leg] = dh1;
                }
                ++sr_stance_ticks_;
                if (sr_released_[leg]) {
                    press = 1.0f - float(stance_release_frac_);
                    ++sr_release_ticks_;
                }
            }
            y[m - 1] += press * float(stance_lift_gain_) * conf_eff_;
            // Same sign to hip2 — see stance_lift_hip2.  On a PLANTED foot hip2+ presses
            // down and levers the chassis up; it is the other half of the same raise.
            if (stance_lift_hip2_ != 0.0)
                y[1] += press * float(stance_lift_hip2_) * float(stance_lift_gain_) * conf_eff_;
        } else if (stance_release_frac_ > 0.0 && leg < int(sr_was_stance_.size())
                   && int(in_swing_.size()) == n_legs_ && in_swing_[leg]) {
            sr_was_stance_[leg] = false;             // swing: arm the next bout's reset
        }
        // LEARNED WEIGHT-SHIFT PRESS (wshift_rate; Tegotae plan 7.12).  The error: a foot whose phase
        // says swing still carries weight (the load-held phase's own sensor, values[3]), so its lift
        // drops the body's corner instead of raising the foot.  The legs that can clear it are the
        // OTHER legs, by pressing while they stand.  Each leg learns its own press amplitude a_i: while
        // it stands, a_i rises with the swing-weighted load still on the other feet and leaks back
        // when they are clear; the press is applied as the stance press is (knee +a, hip2 +a*wshift_hip2).
        // It replaces a designer's constant (stance_lift_gain) with an amplitude each leg earns
        // from the error.  wshift_rate 0 = byte-identical.
        if (!warmup && wshift_rate_ > 0.0 && m >= 3 && ext_all_seen()) {
            if (int(wshift_a_.size()) != n_legs_) wshift_a_.assign(size_t(n_legs_), 0.0f);
            if (ext_sin_[size_t(leg)] < 0.0f) {                       // this leg stands
                float u = 0.0f;
                for (int j = 0; j < n_legs_; ++j)
                    if (j != leg) u += std::max(0.0f, ext_sin_[size_t(j)]) * ext_load_[size_t(j)];
                float& a = wshift_a_[size_t(leg)];
                a += float(wshift_rate_) * u - float(wshift_leak_) * a;
                a = std::clamp(a, 0.0f, float(wshift_max_));
                y[m - 1] += a;
                y[1]     += a * float(wshift_hip2_);
                if (leg == 0) wshift_u_ema_ += 0.01 * (double(u) - wshift_u_ema_);
            }
        }
        // STANCE REACH (reach_rate; Tegotae plan 7.15).  The Tegotae error applied to leg LENGTH: my phase
        // says stance and my foot feels no ground.  The foot's load is normalised by its own running
        // stance reference (as the robot's FSR path is), n = load / ref, ~1 in an ordinary stance; shares
        // cannot be used, because they sum to 1 even when the belly carries the body.  While the leg stands
        // with n below reach_target, its extension e grows; when the foot bears weight again it leaks back.
        // e is applied while the leg stands, same sign as the stance press (knee +e, hip2 +e*reach_hip2:
        // the foot goes down / the corner goes up).  On flat ground e stays near 0.  reach_rate 0 = byte-identical.
        if (!warmup && reach_rate_ > 0.0 && m >= 3 && reach_seen_ && ext_all_seen()
            && int(reach_load_.size()) == n_legs_) {
            if (int(reach_e_.size()) != n_legs_) { reach_e_.assign(size_t(n_legs_), 0.0f); reach_ref_.assign(size_t(n_legs_), 0.0f); reach_n_.assign(size_t(n_legs_), 1.0f); }
            const float ld = reach_load_[size_t(leg)];
            float& ref = reach_ref_[size_t(leg)];
            if (ld > 0.0f && (ref <= 0.0f || ld > 0.3f * ref)) {        // the foot's own stance reference
                if (ref <= 0.0f) ref = ld;
                else ref += (1.0f / float(reach_ref_tau_)) * (ld - ref);
            }
            const float n = ref > 1e-6f ? ld / ref : 0.0f;
            reach_n_[size_t(leg)] = n;
            float& e = reach_e_[size_t(leg)];
            const float st_w = std::max(0.0f, -ext_sin_[size_t(leg)]);  // 0 at touchdown/liftoff, 1 mid-stance
            if (st_w > 0.0f) {
                // KINEMATIC ROUTE (kin_route; see the header): the reach lengthens the leg along its own lift
                // direction, and does not grow while the leg cannot lift its corner (as the press's learning).
                const bool kr = kin_route_ > 0.0 && press_kin_ > 0.0 && jac_seen_;
                float d2 = 1.0f, d3 = 0.0f, cap = 1.0f;
                if (kr) cap = press_lift_dir(leg, y[m - 1], d2, d3);
                const bool grow = !kr || cap >= float(press_kin_min_);
                e += (grow ? float(reach_rate_) * st_w * std::max(0.0f, float(reach_target_) - n) : 0.0f)
                   - float(reach_leak_) * std::max(float(reach_leak_min_), std::min(1.0f, n)) * e;   // floor: a body whose loads stay low still unwinds
                e = std::clamp(e, 0.0f, float(reach_max_));
                const float a = e * std::min(1.0f, 3.0f * st_w) * conf_eff_;   // ramps in over early stance
                if (kr) { y[1] += a * d2; y[m - 1] += a * d3; }
                else {
                    y[m - 1] += a;
                    y[1]     += a * float(reach_hip2_);
                }
            }
        }
        // LEG-PHASE LIFT (leg_phase_lift_*): a swing lift shaped by the external phase,
        // max(0, sin phi) -- zero at liftoff and touchdown, peak mid-swing.  The existing lift
        // is the withdrawal of the stance press plus the contact-gated swing tuck, both of
        // which switch at an edge; this one is smooth and cannot act on a loaded leg, because
        // a loaded leg's phase is held in stance (sin < 0).
        if (!warmup && (leg_phase_lift_hip2_ != 0.0 || leg_phase_lift_knee_ != 0.0) && m >= 3
            && leg < int(ext_seen_.size()) && ext_seen_[size_t(leg)]) {
            // leg_phase_lift_lead (rad): the lift curve sin(phi + lead).  A positive lead starts
            // the lift in LATE STANCE, so a leg held at the Tegotae rule's stance fixed point
            // begins to unload itself, as a crank-driven foot does (Owaki's Oscillex: the crank's
            // foot path rises before liftoff).  0 = max(0, sin phi), byte-identical.
            const float s_lift = leg_phase_lift_lead_ == 0.0 ? ext_sin_[size_t(leg)]
                : ext_sin_[size_t(leg)] * float(std::cos(leg_phase_lift_lead_)) + ext_cos_[size_t(leg)] * float(std::sin(leg_phase_lift_lead_));
            const float lift = std::max(0.0f, s_lift) * conf_eff_;
            // SWING CLEARANCE (swing_clear_*; see the header): the commanded-FK clearance of
            // this swing foot above the planted plane scales its lift toward the target.
            float lscale = 1.0f;
            if (swing_clear_m_ > 0.0 && swing_clear_gain_ > 0.0 && int(foot_y_.size()) == n_legs_
                && int(in_swing_.size()) == n_legs_) {
                if (int(lift_scale_.size()) != n_legs_) { lift_scale_.assign(size_t(n_legs_), 1.0f); clear_ema_.assign(size_t(n_legs_), 0.0f); }
                if (!warmup && ext_sin_[size_t(leg)] > 0.7f) {
                    const float c = planted_depth_mean() - (-foot_y_[size_t(leg)]);   // m above the planted plane
                    clear_ema_[size_t(leg)] += 0.05f * (c - clear_ema_[size_t(leg)]);
                    lift_scale_[size_t(leg)] = std::clamp(lift_scale_[size_t(leg)] + float(swing_clear_gain_) * (float(swing_clear_m_) - c),
                                                          1.0f, float(swing_clear_max_));
                }
                lscale = lift_scale_[size_t(leg)];
            }
            // LEARNED SWING LIFT (swing_learn_rate; Tegotae plan 7.29).  The error a swing lift exists to remove is
            // the swinging foot touching the floor, and the foot sensor reports it (sim: physics touch; robot: FSR >=
            // ~4 g).  Per leg, because the corners differ (robot 2026-10-24: 33-69 % of swing samples touching).
            // Mid-swing only (sin phi above swing_learn_phase: not liftoff, not touchdown), debounced against flicker;
            // the multiplier leaks back to the configured lift.  0 = off, byte-identical.
            if (swing_learn_rate_ > 0.0) {
                if (int(swing_mult_.size()) != n_legs_) { swing_mult_.assign(size_t(n_legs_), 1.0f); swing_touch_run_.assign(size_t(n_legs_), 0); }
                float& sm = swing_mult_[size_t(leg)];
                const bool touching = have_contact_ && int(foot_contact_.size()) == n_legs_ && foot_contact_[size_t(leg)] > 0.5f;
                int& run = swing_touch_run_[size_t(leg)];
                if (ext_sin_[size_t(leg)] > float(swing_learn_phase_)
                    && (swing_learn_rising_ <= 0.0 || ext_cos_[size_t(leg)] > 0.0f)) {
                    run = touching ? run + 1 : 0;
                    swing_mid_n_ += 1.0;
                    if (run >= int(swing_learn_debounce_)) { sm += float(swing_learn_rate_); swing_touch_n_ += 1.0; }
                } else {
                    run = 0;
                }
                sm += float(swing_learn_leak_) * (1.0f - sm);
                sm = std::clamp(sm, float(swing_learn_min_), float(swing_learn_max_));
                lscale *= sm;
            }
            if (leg >= 2 && leg_phase_lift_rear_mult_ != 1.0) lscale *= float(leg_phase_lift_rear_mult_);   // rear legs
            if (lift_handle_seen_) lscale *= (leg < 2 ? lift_handle_front_ : lift_handle_rear_);           // G4a handle
            if (swing_target_seen_ && leg < int(swing_lift_mult_.size())) lscale *= std::max(0.0f, swing_lift_mult_[size_t(leg)]);   // the careful stepper's per-leg lift
            y[1]     += float(leg_phase_lift_hip2_) * lift * lscale;
            y[m - 1] += float(leg_phase_lift_knee_) * lift * lscale;
            ext_lift_acc_ += double(lift); ++ext_lift_n_;
        }
        // LATE-STANCE PRESS PROBE (leg_phase_late_press; Tegotae plan 7.8).  A FIXED press on every
        // leg over the second half of its stance, w = max(0, -sin 2phi) on phi in (3pi/2, 2pi): zero at
        // mid-stance and at liftoff, peak at 7pi/4.  The probe asks whether the press a leg gives
        // before liftoff changes how far its corner sinks in the swing that follows -- the actuation
        // a learned per-leg corner press would need.  Same sign as the level reflex (+ raises the
        // corner).  0 = byte-identical.
        if (!warmup && leg_phase_late_press_ != 0.0 && m >= 3
            && leg < int(ext_seen_.size()) && ext_seen_[size_t(leg)]
            && ext_sin_[size_t(leg)] < 0.0f && ext_cos_[size_t(leg)] > 0.0f) {
            const float w = -2.0f * ext_sin_[size_t(leg)] * ext_cos_[size_t(leg)];   // -sin 2phi
            const float lm = (int(leg_phase_late_press_legs_.size()) == n_legs_)
                           ? float(leg_phase_late_press_legs_[size_t(leg)]) : 1.0f;     // per-leg multiplier
            y[1]     += float(leg_phase_late_press_) * lm * float(leg_phase_late_press_hip2_) * w;
            y[m - 1] += float(leg_phase_late_press_) * lm * w;
        }
        // LEVEL REFLEX on planted legs (level_gain; see the header note).  front = FL,FR
        // (0,1); left = FL,RL (0,2) -- the same corner map balance_gain used, with the
        // gate that term lacked.
        if (!warmup && (level_gain_ != 0.0 || level_knee_gain_ != 0.0) && m >= 2 && tilt_seen_
            && int(in_swing_.size()) == n_legs_ && !in_swing_[leg]) {
            const float front = (leg == 0 || leg == 1) ? 1.0f : -1.0f;
            const float left  = (leg == 0 || leg == 2) ? 1.0f : -1.0f;
            const float e = front * tilt_pitch_ + left * tilt_roll_;
            y[1]     += float(level_gain_) * e;
            y[m - 1] += float(level_knee_gain_) * e;
            level_acc_ += double(std::fabs(e)); ++level_ticks_;
        }
        // PER-LEG REST-LENGTH INTEGRATOR (level_int_gain; see the header note).
        if (level_int_gain_ > 0.0 && m >= 2 && tilt_seen_ && int(in_swing_.size()) == n_legs_) {
            if (int(level_off_.size()) != n_legs_) level_off_.assign(size_t(n_legs_), 0.0f);
            if (!warmup && !in_swing_[leg] && upright_ >= 0.5f) {
                float e;
                if (level_int_src_ > 0.5 && int(foot_y_.size()) == n_legs_) {
                    e = planted_depth_mean() - (-foot_y_[size_t(leg)]);   // metres: shallower = low corner
                } else {
                    const float front = (leg == 0 || leg == 1) ? 1.0f : -1.0f;
                    const float left  = (leg == 0 || leg == 2) ? 1.0f : -1.0f;
                    e = front * tilt_pitch_ + left * tilt_roll_;
                }
                if (int(corner_err_.size()) != n_legs_) corner_err_.assign(size_t(n_legs_), 0.0f);
                corner_err_[size_t(leg)] = e;
                level_off_[size_t(leg)] = std::clamp(level_off_[size_t(leg)] + float(level_int_gain_) * e,
                                                     -float(level_int_max_), float(level_int_max_));
                if (level_int_zero_mean_ > 0.0) {   // the leveler owns attitude, not height (see the header note)
                    float mu = 0.0f;
                    for (float o : level_off_) mu += o;
                    mu /= float(n_legs_);
                    for (float& o : level_off_) o = std::clamp(o - mu, -float(level_int_max_), float(level_int_max_));
                }
            }
            if (level_int_planted_only_ <= 0.0 || !in_swing_[leg]) {
                const float off = level_off_[size_t(leg)];
                if (kin_route_ > 0.0 && press_kin_ > 0.0 && jac_seen_) {   // KINEMATIC ROUTE (see the header)
                    float d2, d3;
                    press_lift_dir(leg, y[m - 1], d2, d3);
                    // Raising the corner goes along the leg's lift direction (2x: the old form put the offset on both
                    // joints, a vector of length sqrt 2 x off; keep the same reach, |a| = sqrt(2) |off|); lowering it
                    // relaxes the femur only, as the press does.
                    if (off > 0.0f) { const float a = 1.41421356f * off; y[1] += a * d2; y[m - 1] += a * d3; }
                    else            { y[1] += off; }
                } else {
                    y[1]     += off;
                    y[m - 1] += off;
                }
            }
        }
        // LEARNED STANCE PRESS (press_learn_rate; Tegotae plan 7.31).  Operator, 2026-10-24: the push from the planted
        // legs is what should be learned to hold the chassis up and let the others swing.  The servos report no
        // position, so the press learns its OVERSHOOT from the result: this corner's height shortfall, the belly ToF
        // (centre) plus the IMU attitude times a lever arm (the corner integrator's validated sign: + = corner low, +
        // press raises it).  A smooth function of the leg's own phase (no bins), so it can press harder exactly when
        // its diagonal partner is in the air (robot: ~4 deg toward one swinging diagonal).  Planted, upright and with a
        // fresh belly reading only; leaky, bounded.  0 = off, byte-identical.
        if (press_learn_rate_ > 0.0 && m >= 2 && leg < int(ext_seen_.size()) && ext_seen_[size_t(leg)]) {
            if (int(press_a_.size()) != n_legs_) {
                press_a_.assign(size_t(n_legs_), 0.0f); press_b_.assign(size_t(n_legs_), 0.0f);
                press_c_.assign(size_t(n_legs_), 0.0f); press_def_.assign(size_t(n_legs_), 0.0f);
            }
            const float cph = ext_cos_[size_t(leg)], sph = ext_sin_[size_t(leg)];
            const bool planted = have_contact_ && int(foot_contact_.size()) == n_legs_
                                 && foot_contact_[size_t(leg)] > 0.5f && sph < 0.0f;
            float& pa = press_a_[size_t(leg)]; float& pb = press_b_[size_t(leg)]; float& pc = press_c_[size_t(leg)];
            if (!warmup && planted && belly_seen_ && (tuck_tick_ - belly_tick_) <= 10 && have_upright_ && upright_ > 0.9f
                && tilt_seen_) {
                const float front = (leg == 0 || leg == 1) ? 1.0f : -1.0f;
                const float left  = (leg == 0 || leg == 2) ? 1.0f : -1.0f;
                float def = float(press_target_m_) - belly_m_ + float(press_lever_m_) * (front * tilt_pitch_ + left * tilt_roll_);
                if (stance_depth_seen_ && leg < int(stance_depth_m_.size())) def += stance_depth_w_[size_t(leg)] * stance_depth_m_[size_t(leg)];   // the handle: this corner's requested offset
                press_def_[size_t(leg)] += 0.05f * (def - press_def_[size_t(leg)]);
                float k = float(press_learn_rate_) * def;
                // KINEMATICS-AWARE: a leg whose press direction can no longer lift its corner (lift gain below
                // press_kin_min) may only relax its press, never grow it — growing it would fold the leg further.
                if (press_kin_ > 0.0 && jac_seen_ && k > 0.0f && press_lift_gain(leg, y[m - 1]) < float(press_kin_min_)) k = 0.0f;
                pa += k;
                if (press_phase_ > 0.0) { pb += k * cph; pc += k * sph; }
            }
            const float lk = float(press_learn_leak_), mx = float(press_learn_max_);
            pa = std::clamp(pa - lk * pa, -mx, mx); pb = std::clamp(pb - lk * pb, -mx, mx); pc = std::clamp(pc - lk * pc, -mx, mx);
            if (planted) {
                const float P = pa + pb * cph + pc * sph;
                if (press_kin_ > 0.0 && jac_seen_) {
                    // KINEMATICS-AWARE PRESS (operator 2026-10-26): push along the (hip2, knee) direction that deepens
                    // this foot fastest, from the host's lift gains (d depth / d angle) and the action-to-angle ranges.
                    // A leg folded under the body has a NEGATIVE knee gain, so the press extends its knee instead of
                    // folding it further (robot run 2026-10-26: the equal hip2+knee press lifted nothing in 36 % of
                    // the tucked rear-right leg's planted frames).
                    // Only a LIFTING press (P > 0) follows the lift direction; a relaxing one (P < 0, the body above its
                    // target) goes through the femur alone, as press_knee 0 — pulling down along the lift direction
                    // drives the knees too and rocked the body in the sim (2026-10-26, 1 seed of 4: 2 falls).
                    float d2 = 0.0f, d3 = 0.0f;
                    const float cap = press_lift_dir(leg, y[m - 1], d2, d3);
                    if (int(press_cap_.size()) != n_legs_) press_cap_.assign(size_t(n_legs_), 0.0f);
                    press_cap_[size_t(leg)] = cap;
                    if (P > 0.0f) { y[1] += P * d2; y[m - 1] += P * d3; }
                    else          { y[1] += P; }
                } else {
                    y[1]     += P;
                    y[m - 1] += float(press_knee_) * P;
                }
            }
        }
        // THE STANCE DEPTH HANDLE's direct route (2026-11-08; see the header): on a planted leg, the requested depth change
        // x gain, converted to action units by the leg's lift gain and applied along its lift direction.  Bounded.
        if (stance_depth_gain_ > 0.0 && stance_depth_seen_ && m >= 2 && leg < int(stance_depth_m_.size())) {
            const bool planted = have_contact_ && int(foot_contact_.size()) == n_legs_ && foot_contact_[size_t(leg)] > 0.5f;
            float u = 0.0f;
            if (planted && stance_depth_w_[size_t(leg)] > 0.0f) {
                float d2 = 1.0f, d3 = 0.0f;
                const float cap = press_lift_dir(leg, y[m - 1], d2, d3);
                if (cap > 1e-4f) {
                    u = std::clamp(float(stance_depth_gain_) * stance_depth_w_[size_t(leg)] * stance_depth_m_[size_t(leg)] / cap,
                                   -float(stance_depth_max_u_), float(stance_depth_max_u_));
                    y[1] += u * d2; y[m - 1] += u * d3;
                }
            }
            stance_depth_u_[size_t(leg)] = u;
        }
        // STRIDE-CENTRE HOMEOSTAT (stride_center_gain; see the header note).
        if (stride_center_gain_ > 0.0 && m >= 1 && n >= 1) {
            if (int(sc_ema_.size()) != n_legs_) { sc_ema_.assign(size_t(n_legs_), 0.0f); sc_off_.assign(size_t(n_legs_), 0.0f); }
            if (!warmup) {
                const float a = 1.0f / float(stride_center_tau_);
                sc_ema_[size_t(leg)] += a * (L.x[0] - sc_ema_[size_t(leg)]);
                sc_off_[size_t(leg)] = std::clamp(sc_off_[size_t(leg)] - float(stride_center_gain_) * sc_ema_[size_t(leg)],
                                                  -float(stride_center_max_), float(stride_center_max_));
            }
            y[0] += sc_off_[size_t(leg)];
        }
        // SAG-RELATIVE LIFT (lift_relative_gain; sim form, see the header note).
        if (lift_relative_gain_ > 0.0 && m >= 2 && n >= 3 * m && int(in_swing_.size()) == n_legs_
            && leg < int(ext_seen_.size()) && ext_seen_[size_t(leg)]) {
            if (int(sag_ema_.size()) != n_legs_) sag_ema_.assign(size_t(n_legs_), 0.0f);
            if (!warmup && !in_swing_[leg] && L.prev_y.size() > 1) {
                const float a = 1.0f / float(lift_relative_tau_);
                const float sag = L.prev_y[1] - L.x[3];          // hip2 command minus achieved, planted
                sag_ema_[size_t(leg)] += a * (sag - sag_ema_[size_t(leg)]);
            }
            const float lift = std::max(0.0f, ext_sin_[size_t(leg)]);
            y[1] -= float(lift_relative_gain_) * std::max(0.0f, sag_ema_[size_t(leg)]) * lift;
        }
        // TIBIA-PLUMB — hip2 nulls the shank's deviation from vertical, so the knee's
        // gait drive TRANSLATES the foot instead of arcing it.  See the header.  Applied to
        // every leg, stance and swing alike: it is a postural constraint, not a phase gate.
        if (!warmup && tibia_plumb_gain_ != 0.0 && m >= 3 && L.n >= 3 * m) {
            const float th = float(tibia_plumb_scale_) * L.x[3] + L.x[6]
                           + float(tibia_plumb_offset_);
            y[1] -= float(tibia_plumb_gain_) * th;
        }
        // SWING TUCK — the mirror of the block above.  stance_lift biases the KNEE on
        // PLANTED legs; this folds hip2 + knee on LIFTED ones so the limb's mass comes
        // inboard and sweeping it forward stops dumping yaw into the chassis.  See the
        // header for why the gate is TRUE CONTACT and not the foot-height detector.
        // Both gains 0 = byte-identical; unwired contact_topic = inert (and observable).
        if (!warmup && (swing_tuck_hip2_ != 0.0 || swing_tuck_knee_ != 0.0) && m >= 3
            && have_contact_ && int(foot_contact_.size()) == n_legs_) {
            ++swing_tuck_ticks_;
            const bool airborne = (swing_gate_src_ > 0.5 && int(in_swing_.size()) == n_legs_)
                                ? (in_swing_[leg] != 0)            // the phase's swing state
                                : (foot_contact_[leg] <= 0.5f);    // the raw flag (legacy)
            // SWING-DESCENT bookkeeping (self-scaled swing age; see the header note).
            // Runs when EITHER descent half is live — the knee-only arm
            // (swing_descend_knee > 0, hip2 press 0) needs the age tracker too.
            bool descending = false;
            if ((swing_descend_gain_ > 0.0 || swing_descend_knee_ > 0.0
                 || swing_overdue_knee_ > 0.0 || rear_land_gain_ > 0.0) && leg < 8) {
                if (airborne) {
                    if (!swd_air_[leg]) swd_age_[leg] = 0;
                    ++swd_age_[leg];
                    if (swd_dur_[leg] > 2.0f
                        && float(swd_age_[leg]) > kDescentFrac * swd_dur_[leg])
                        descending = true;
                } else if (swd_air_[leg]) {
                    // RATCHET FIX (2026-08-14, measured): an ASSISTED swing's
                    // duration must not train the expectation — the reach
                    // shortens swings, the shrinking average then reads MORE
                    // swings as overdue, and the intervention chases its own
                    // reference (4,575 overdue leg-ticks/run at 0.4).  The
                    // reference learns from unassisted swings only.  The hip2
                    // press path (swing_descend_gain) keeps its 2026-08-10
                    // recorded semantics — only the overdue reach sets the flag.
                    if (!swd_assisted_[leg]) {
                        swd_dur_[leg] = (swd_dur_[leg] <= 0.0f)
                                      ? float(swd_age_[leg])
                                      : 0.9f * swd_dur_[leg] + 0.1f * float(swd_age_[leg]);
                    }
                    swd_assisted_[leg] = 0;
                }
                swd_air_[leg] = airborne ? 1 : 0;
            }
            if (airborne) {
                if (descending) {
                    y[1] += float(swing_descend_gain_);   // press DOWN: plant before the sweep
                    // REAR LANDING SEQUENCE part 1: on the rear pair the drop
                    // comes first — femur presses, shank SERVOS to the plant
                    // angle (closed-loop; the open-loop extension regressed).
                    if (rear_land_gain_ > 0.0 && leg >= 2 && L.n >= 3 * m) {
                        y[1]     += float(rear_land_gain_) * 0.5f;
                        y[m - 1] += float(swing_tuck_knee_) - float(swing_descend_knee_)
                                  + float(rear_land_gain_)
                                    * (float(rear_knee_plant_) - L.x[3 * (m - 1)]);
                        ++rear_land_ticks_;
                    } else {
                        // the KNEE half (operator 2026-08-14): fold-to-extend flip.
                        // (Measured REGRESSION as a constant bias — see the schema.)
                        y[m - 1] += float(swing_tuck_knee_) - float(swing_descend_knee_);
                    }
                    ++swd_press_ticks_;
                } else {
                    y[1] += float(swing_tuck_hip2_);      // fold/lift the femur (first half)
                    y[m - 1] += float(swing_tuck_knee_);  // the shank folds through ascent
                }
                // TOUCHDOWN-SEEKING (the error-form): only when THIS swing has
                // outlived the leg's own average does the knee reach for ground,
                // harder the later it is.  Healthy swings never feel it.
                if (swing_overdue_knee_ > 0.0 && leg < 8 && swd_dur_[leg] > 2.0f) {
                    const float late = float(swd_age_[leg]) / swd_dur_[leg] - 1.0f;
                    if (late > 0.0f) {
                        y[m - 1] -= float(swing_overdue_knee_) * std::min(1.0f, late);
                        swd_assisted_[leg] = 1;     // this swing may not train the reference
                        ++swd_overdue_ticks_;
                    }
                }
                ++swing_tuck_hits_;
            }
        }
        // Persistent exploration noise (post-warmup): keeps ξ alive at fixed
        // points so HK amplifies it into oscillation instead of freezing.
        // Panic adds exploration noise on top of the persistent drive (flailing).
        // stuck→explore: add undirected motor noise ∝ the stall boost so the whole gait
        // shakes loose (alongside the coord phase-search enlargement above).
        float noise_sigma = float(explore_noise_) * (1.0f + float(stuck_explore_gain_) * stuck_boost_) * explore_mult
                          + pe * float(panic_noise_);   // C damps explore_noise (not panic)
        if (conf_gain_ > 0.0 && conf_noise_ > 0.0 && conf_noise_shaped_ <= 0.0)
            noise_sigma += float(conf_noise_) * (1.0f - conf_eff_);   // handover search (7.22), white, in command units
        if (state_prior_calm_ > 0.0) noise_sigma *= calm_mult_;   // annealed with the storm
        if (!warmup && noise_sigma > 0.0f) {
            if (explore_noise_tau_ > 0.0) {
                // OU per joint, unit stationary variance, scaled by the same sigma.  One draw
                // per joint per tick from the same stream, so the white path's RNG use is
                // matched in count; the values differ only by the filter.
                const float rho = std::exp(-1.0f / float(explore_noise_tau_));
                const float kin = std::sqrt(1.0f - rho * rho);
                std::normal_distribution<float> nz(0.0f, 1.0f);
                for (int j = 0; j < m && j < int(L.noise_ou.size()); ++j) {
                    L.noise_ou[size_t(j)] = rho * L.noise_ou[size_t(j)] + kin * nz(L.babble_rng);
                    y[j] += noise_sigma * L.noise_ou[size_t(j)];
                }
            } else {
                std::normal_distribution<float> nz(0.0f, noise_sigma);
                for (int j = 0; j < m; ++j) y[j] += nz(L.babble_rng);
            }
        }
        // SHAPED HANDOVER SEARCH (conf_noise_shaped; Tegotae plan 7.23).  The 7.22 search noise was white in COMMAND
        // units: per-tick jitter the servo slew averages away, and on the knee a +1 command folds 3.20 rad but -1
        // extends only 0.85, so symmetric command noise drifted the knees INWARD.  Shaped: an OU process per joint
        // (hold conf_noise_tau ticks) so excursions reach full range; the knee's fold-side noise scaled by
        // conf_noise_knee_fold (0.27 = 0.85/3.20 makes it symmetric in radians); amplitude escalating while the
        // confidence stays low (x1 -> conf_noise_esc_max over conf_noise_esc_ticks).  Separate RNG draws only when on.
        if (!warmup && conf_gain_ > 0.0 && conf_noise_ > 0.0 && conf_noise_shaped_ > 0.0) {
            if (int(conf_ou_.size()) != n_legs_ * m) conf_ou_.assign(size_t(n_legs_ * m), 0.0f);
            const float esc = std::min(float(conf_noise_esc_max_),
                                       1.0f + float(conf_low_ticks_) / float(std::max(1.0, conf_noise_esc_ticks_)));
            const float amp = float(conf_noise_) * (1.0f - conf_eff_) * esc;
            const float rho = conf_noise_tau_ > 0.0 ? std::exp(-1.0f / float(conf_noise_tau_)) : 0.0f;
            const float kin = std::sqrt(1.0f - rho * rho);
            std::normal_distribution<float> nz(0.0f, 1.0f);
            for (int j = 0; j < m; ++j) {
                float& o = conf_ou_[size_t(leg * m + j)];
                o = rho * o + kin * nz(L.babble_rng);
                float v = amp * o;
                if (j == m - 1 && v > 0.0f) v *= float(conf_noise_knee_fold_);   // fold side, in radians symmetric
                y[j] += v;
            }
        }
        // INTER-LEG PLV accumulation — one sample per tick per leg pair, over the whole run.
    // Placed after the phase pre-pass so every leg's phase is current.  Report-only.
    // ⚠ GATED ON ACTUAL OSCILLATION.  PLV asks whether a leg PAIR holds a constant relative
    // phase — and a FROZEN body satisfies that trivially: motionless legs have constant
    // phases, so their difference is constant and PLV -> 1.  Measured 2026-08-03: the
    // sense=1.5 arm takes 7 steps in 40k ticks and reports plv 0.72, against 0.05 for a
    // vigorously stepping control.  That is the frozen-body degeneracy, the SAME failure
    // that made gait_coherence useless, arriving by a different route.  So a pair is only
    // sampled while BOTH its legs are genuinely oscillating: the phase vector's magnitude
    // (the oscillation amplitude) must clear a floor.  plv_n_ then also reports how much
    // support the number has — a PLV backed by few samples is not a measurement.
    if (n_legs_ > 1) {
        bool ok = true;
        for (int i = 0; i < n_legs_; ++i) if (!legs_[i].initialized) { ok = false; break; }
        if (ok) {
            bool any = false;
            for (int i = 0; i < n_legs_; ++i)
                for (int j = i + 1; j < n_legs_ && j < 4; ++j) {
                    const int k = i * 4 + j;
                    const bool admit = !(legs_[i].amp_ema < kPlvAmpFloor
                                      || legs_[j].amp_ema < kPlvAmpFloor);
                    // WINDOWED phasor: decay EVERY tick, add only when admitted.  A pair
                    // that stops oscillating decays to 0 rather than freezing at a stale
                    // value -- see the header note on the frozen-body degeneracy.
                    plv_win_cos_[k] *= (1.0 - kPlvWinAlpha);
                    plv_win_sin_[k] *= (1.0 - kPlvWinAlpha);
                    plv_win_sup_[k] *= (1.0 - kPlvWinAlpha);
                    if (!admit) continue;               // one of them is not moving
                    const float d = legs_[i].phase - legs_[j].phase;
                    plv_win_cos_[k] += kPlvWinAlpha * std::cos(d);
                    plv_win_sin_[k] += kPlvWinAlpha * std::sin(d);
                    plv_win_sup_[k] += kPlvWinAlpha;
                    plv_cos_[k] += std::cos(d);
                    plv_sin_[k] += std::sin(d);
                    plv_pair_n_[k] += 1;
                    any = true;
                }
            if (any) ++plv_n_;
        }
    }

    // Rung 3 inter-leg coupling (post-warmup): Kuramoto bias injected into the
        // knee (the propulsive joint; HK's within-leg coordination carries the rest).
        // c_i = K · mean_{j≠i} sin( (φ_j − φ_i) − (P_j − P_i) ) pulls each leg's
        // phase toward the gait offset relative to every other leg — entrains the
        // twitchers and phase-locks all four.
        if (leg == 0 && n_legs_ > 1 && int(gait_phase_.size()) == n_legs_) {
            // Kuramoto order parameter over gait-offset-corrected phases: 1 = phase-locked,
            // 0 = incoherent.  Report-only.
            float sc = 0.0f, ss = 0.0f; int nn = 0;
            for (int j = 0; j < n_legs_; ++j) {
                if (!legs_[j].initialized) continue;
                const float a = legs_[j].phase - float(gait_phase_[j]);
                sc += std::cos(a); ss += std::sin(a); ++nn;
            }
            couple_R_diag_ = nn ? std::sqrt(sc * sc + ss * ss) / float(nn) : 0.0f;
        }
        if (!warmup && coupling_eff_ > 0.0f && n_legs_ > 1 && int(gait_phase_.size()) == n_legs_) {
            // couple_prec_gain (k) turns the UNIFORM neighbour mean into a PRECISION-WEIGHTED
            // one — see the header note.  k must be tested against `!= 0.0`, never `> 0.0`:
            // the negative arm is this lever's wrong-sign control, and a `> 0.0` guard has
            // already silently eaten a negative gain three times in this file (ledger 4).
            const bool prec_on = (couple_prec_gain_ != 0.0);
            float c = 0.0f, wsum = 0.0f, wmin = 3.4e38f, wmax = 0.0f; int wn = 0;
            for (int j = 0; j < n_legs_; ++j) {
                if (j == leg || !legs_[j].initialized) continue;
                float dphi = (legs_[j].phase - L.phase)
                           - (float(gait_phase_[j]) - float(gait_phase_[leg]));
                float w = 1.0f;
                if (prec_on) {
                    // Neighbour j's OWN precision: how well it predicts itself, scaled by
                    // whether it is actually moving.  legs_[j].tle_ema for j > leg carries
                    // last tick's value (the leg loop is sequential) — the same one-tick
                    // skew legs_[j].phase already has, and negligible at tau ~ 50 ticks.
                    const float prec = legs_[j].amp_ema
                                     / (legs_[j].tle_ema + kCouplePrecEps);
                    w = std::pow(std::max(1e-6f, prec), float(couple_prec_gain_));
                    w = std::clamp(w, kCoupleWMin, kCoupleWMax);
                }
                c += w * std::sin(dphi);
                wsum += w; wmin = std::min(wmin, w); wmax = std::max(wmax, w); ++wn;
            }
            if (prec_on && wn > 0) {   // report-only consumer check (CLAUDE.md 3.2 rule 5)
                const float wmu = wsum / float(wn);
                if (wmu > 1e-12f) { cw_spr_acc_ += double(wmax - wmin) / double(wmu); ++cw_n_; }
            }
            // GAIN-0 GUARD, exact: at k = 0 every w is 1, so c is the legacy sum of sines and
            // the divisor is the legacy (n_legs_ - 1) — not wsum, which would differ from it
            // during the transient where a leg is not yet initialised.
            const float denom = prec_on ? std::max(1e-6f, wsum) : float(n_legs_ - 1);
            // Panic decouples the legs (break out of the stuck phase-lock).
            y[m - 1] += (1.0f - pe) * coupling_eff_ * c / denom;
            // ── RESONANCE FEEDBACK (fwd_resonance_gain).  Couple the leg oscillator to the
            // frequency the BODY ACTUALLY PROPELS AT, closing the loop the operator asked
            // for: motion -> fwd_v oscillation -> the resonator locks -> the legs entrain to
            // it -> the stroke lands where propulsion actually happens -> more motion.  The
            // reference is measured from the body's own forward velocity, not injected, so
            // this reinforces whatever rhythm the body has FOUND rather than dictating one.
            // 0 = off, byte-identical.
            if (fwd_resonance_gain_ != 0.0 && res_w_ > 0.0f && res_amp_ema_ > 0.1f) {
                const float res_phase = std::atan2(res_y_, res_x_);
                float dres = (res_phase + float(gait_phase_[leg])) - L.phase;
                while (dres >  float(M_PI)) dres -= 2.0f * float(M_PI);
                while (dres < -float(M_PI)) dres += 2.0f * float(M_PI);
                y[m - 1] += (1.0f - pe) * float(fwd_resonance_gain_) * std::sin(dres);
                if (leg == 0) {   // lock quality, report-only
                    res_lock_cos_ = (1.0f - kCommitPrecAlpha) * res_lock_cos_
                                  + kCommitPrecAlpha * std::cos(dres);
                    res_lock_sin_ = (1.0f - kCommitPrecAlpha) * res_lock_sin_
                                  + kCommitPrecAlpha * std::sin(dres);
                }
            }
        }
        // Directional propulsion drive on hip1 (joint 0), phase-locked to the
        // leg's step phase.  stroke_signs sets the per-leg push direction
        // (parallel → forward, tangential → spin); steer is a left/right
        // skid-steer differential (FL,RL = left = +1; FR,RR = right = −1).
        if (!warmup && (stroke_gain_ > 0.0 || steer_ != 0.0 || heading_gain_ != 0.0 || nav_gain_ != 0.0
                        || heading_bearing_hold_gain_ != 0.0 || heading_hold_gain_ != 0.0) && m >= 1) {
            float side = (leg == 0 || leg == 2) ? 1.0f : -1.0f;   // left vs right
            float sgn  = (int(stroke_signs_.size()) == n_legs_) ? float(stroke_signs_[leg]) : 1.0f;
            // Steering = manual command + perception (steer toward target,
            // minimizing the bearing) − heading-rate damping (smooth, no spin).
            // The active-inference loop: act to drive the perceived target bearing
            // to zero, with yaw-rate damping for a clean turn.  Steer on the full
            // bearing ANGLE atan2(tc_x,tc_y) (normalized [−1,1]; 0 = dead-ahead,
            // ±1 = directly behind), NOT tc_x alone: tc_x→0 has TWO solutions
            // (target ahead AND behind), and the robot was locking onto BEHIND then
            // walking away (tc_y≈−0.95).  The angle makes "behind" maximally
            // unstable → the body turns around to face the target.
            constexpr float kInvPi = 0.318309886f;
            bool nav_on = (std::fabs(tc_x_) + std::fabs(tc_y_) > 0.05f) && nav_gain_ != 0.0;
            float bearing = nav_on ? std::atan2(tc_x_, tc_y_) * kInvPi : 0.0f;
            // Heading-rate damper is the "go-straight" reflex for UNguided walking;
            // when a target is active it fights the bearing steering and turns the
            // approach into an orbit (heading_gain=−2 stalled the bearing at ~50°).
            // Gate it off during nav so the bearing controller has full authority.
            float head_term = nav_on ? 0.0f : float(heading_gain_) * yaw_rate_;
            // Heading-HOLD-to-spawn (PD go-straight when UNguided): steer to drive the
            // dead-reckoned bearing error (P = heading_bearing_, integrated yaw rel. spawn)
            // to zero, with yaw-rate damping (D = heading_hold_gain_·yaw_rate_ema_) for a
            // clean, non-oscillating hold.  Routed through THIS authoritative skid-steer
            // channel (folds into the stroke magnitude → real L/R thrust differential that
            // TURNS the body) — not the weak additive hip1 nudge it was before.  Gated off
            // during nav (a target owns steering then).  Both gains 0 = byte-identical off.
            // ---- 2026-08-04 · THE L1 NAV SETPOINT ----------------------------------
            // WAS: `gain_P * (-heading_bearing_)` — the setpoint was implicitly 0, i.e.
            // "hold the bearing you spawned on".  The nav layer publishes an EGOCENTRIC
            // unit vector, so the angle to it IS the bearing error and simply replaces
            // that term.  The D term is untouched, so the yaw damping that produced the
            // variance collapse still applies to the NEW setpoint — the PD becomes the
            // nav layer's ACTUATOR rather than its competitor.
            // No publisher (or no token yet) => bearing_err == -heading_bearing_
            // => BYTE-IDENTICAL.
            constexpr float kInvPiL = 0.318309886f;
            const float bearing_err = gb_seen_ ? std::atan2(gb_x_, gb_y_) * kInvPiL
                                               : -heading_bearing_;
            float hold_steer = nav_on ? 0.0f
                : float(heading_bearing_hold_gain_) * bearing_err
                + float(heading_hold_gain_)         * (-yaw_rate_ema_)
                + heading_trim_;                    // the learned DC effort (I term)
            float steer_eff = float(steer_) + float(nav_gain_) * bearing - head_term + hold_steer;
            // Facing-gate on the FORWARD thrust (only when a target is active):
            // walk toward what you face.  fwd ∝ tc_y (forward bearing component):
            // target ahead (tc_y→1) = full thrust; target to the side/behind = turn
            // in place, little advance.  Without this the body orbits — it overshoots
            // at full speed, the target slides to its flank, and it circles instead
            // of contacting.  Gating advance to alignment tightens the spiral into a
            // hit.  A small floor keeps it from freezing (no new stall).  steer_eff
            // is NOT gated — turning stays authoritative when off-target.
            // S2: the speed socket scales the same thrust.  Never published => the 1.0f
            // literal => BYTE-IDENTICAL.  Negative = reverse (the stroke runs the other way).
            float fwd = nav_on ? std::clamp(0.25f + 0.75f * tc_y_, 0.0f, 1.0f)
                               : (speed_seen_ ? speed_cmd_ : 1.0f);
            // Skid-steer: the steer differential modulates each leg's stroke
            // MAGNITUDE per side (inside sgn), so left/right thrust DIFFERS → the
            // body yaws.  (Was `sgn*stroke + side*steer`: since stroke_signs == the
            // side pattern, that degenerated to sgn*(stroke+steer) — a COMMON-MODE
            // thrust scale that can't turn and STALLS when steer≈−stroke, pinning
            // the bearing at the cancellation point.  Folding side*steer into the
            // magnitude restores a real differential that never zeroes both sides.)
            // Panic kills the directional drive (it was futilely pushing into the
            // obstacle) — let the boosted, noisy, decoupled HK output flail instead.
            // lever_stroke_mult folds in progress→commit thrust (C) + forward-flow amp (D);
            // applied to the propulsion term ONLY (steer stays independent).  =1 when both off.
            // PURCHASE GATE (stroke_load_gain).  Multiplies the PROPULSION term only —
            // `side * steer_eff` carries heading_bearing_hold, a promoted controller on
            // this same skid-steer channel, and gating a heading controller by leg load
            // would corrupt it.  gate ≡ 1 when the lever is off ⇒ byte-identical.
            const float load_gate = (int(stroke_gate_.size()) == n_legs_) ? stroke_gate_[leg] : 1.0f;
            // LEVEL GATE on the propulsion term only (stroke_level_gain; see the header).
            // Steer keeps full authority: the heading hold is a promoted controller on
            // this channel.  level_mult == 1 at gain 0, so the product is byte-identical.
            float level_mult = 1.0f;
            if (stroke_level_gain_ > 0.0 && tilt_seen_) {
                const float dp = (stroke_level_ref_tau_ > 0.0) ? tilt_pitch_ - tilt_p_ref_ : tilt_pitch_;
                const float dr = (stroke_level_ref_tau_ > 0.0) ? tilt_roll_  - tilt_r_ref_ : tilt_roll_;
                float tmag = std::sqrt(dp * dp + dr * dr);
                if (stroke_level_smooth_ > 0.0) {
                    if (leg == 0) tilt_mag_ema_ += float(stroke_level_smooth_) * (tmag - tilt_mag_ema_);
                    tmag = tilt_mag_ema_;
                }
                level_mult = std::max(float(stroke_level_floor_), 1.0f - float(stroke_level_gain_) * tmag);
                if (leg == 0) stroke_level_ema_ += 0.01 * (double(level_mult) - stroke_level_ema_);
            }
            const float steer_mult = (stroke_level_steer_ > 0.0) ? level_mult : 1.0f;
            // STALL GATE (stuck_gate_gain): a stalled body stops pushing; steer untouched.
            const float stall_mult = (stuck_gate_gain_ > 0.0 && stuck_seen_)
                                   ? std::max(0.0f, 1.0f - float(stuck_gate_gain_) * stuck_gate_in_) : 1.0f;
            // CURRENT GATE (current_gate_lo/hi): the push fades as the servo current climbs
            // toward the HAT's reset line; steer untouched.
            float cur_mult = 1.0f;
            if (current_gate_hi_ > current_gate_lo_ && current_seen_) {
                const float x = (current_ema_ - float(current_gate_lo_)) / float(current_gate_hi_ - current_gate_lo_);
                cur_mult = 1.0f - std::clamp(x, 0.0f, 1.0f);
            }
            // SWING-LOAD PUSH GATE (stroke_swingload_gain; see the schema).  An EXPLICIT branch:
            // at gain 0 swl_mult is the literal 1.0f and the product below is unchanged.
            float swl_mult = 1.0f;
            if (stroke_swingload_gain_ > 0.0 && ext_all_seen()) {
                float e = 0.0f;
                for (int j = 0; j < n_legs_; ++j)
                    e = std::max(e, std::max(0.0f, ext_sin_[size_t(j)]) * ext_load_[size_t(j)]);
                swl_mult = std::max(float(stroke_swingload_floor_), 1.0f - float(stroke_swingload_gain_) * e);
                if (leg == 0) swingload_ema_ += 0.01 * (double(swl_mult) - swingload_ema_);
            }
            float amp  = sgn * (float(stroke_gain_) * lever_stroke_mult * fwd * load_gate * level_mult * stall_mult * cur_mult * swl_mult
                                + side * steer_eff * steer_mult);
            // STROKE-TO-STEP LOCK.  The ONLY consumer of L.step_phase: coupling, the
            // amplitude homeostat and prop-credit all keep the legacy L.phase, so this is
            // one lever on one consumer (`phase_joint` moved all six at once, which is
            // part of why its collapse taught us so little).  An EXPLICIT branch, not a
            // blend — at stroke_phase_src == 0 this selects L.phase and the expression is
            // the legacy one character for character, so the gain-0 guard holds by
            // construction rather than by floating-point luck.
            float stroke_ph  = (stroke_phase_src_ > 0.0 && L.step_locked)
                             ? L.step_phase : L.phase;
            float stroke_off = float(stroke_phase_);
            // LEG-PHASE SOCKET (leg_phase_stroke): the stroke rides the load-held external
            // phase.  Its own offset, because that phase is referenced to touchdown (pi)
            // while L.phase's reference is wherever the knee's atan2 puts it.
            if (leg_phase_stroke_ > 0.0 && leg < int(ext_seen_.size()) && ext_seen_[size_t(leg)]) {
                stroke_ph  = std::atan2(ext_sin_[size_t(leg)], ext_cos_[size_t(leg)]);
                stroke_off = float(leg_phase_offset_);
                ++ext_stroke_ticks_;
            }
            y[0] += (1.0f - pe) * amp * std::sin(stroke_ph + stroke_off) * (leg_phase_stroke_ > 0.0 ? conf_eff_ : 1.0f);
        }
        // The careful stepper's REACH: a per-leg hip1 bias in the stroke's sign, taken up while the leg swings (its phase's
        // sin > 0) and held through stance, so the touchdown moves where the policy asks and a loaded foot is never dragged.
        if (swing_target_seen_ && leg < int(swing_reach_held_.size()) && m >= 1) {
            const bool swinging = leg < int(ext_seen_.size()) && ext_seen_[size_t(leg)] && ext_sin_[size_t(leg)] > 0.0f;
            if (swinging) swing_reach_held_[size_t(leg)] = swing_reach_m_[size_t(leg)];
            const float sgn_r = leg < int(stroke_signs_.size()) ? float(stroke_signs_[size_t(leg)]) : 1.0f;
            y[0] += sgn_r * swing_reach_held_[size_t(leg)] * float(swing_reach_rad_per_m_);
        }
        // --- Per-leg propulsive-credit homeostat (functional L/R propulsion balance).
        // Credit = the hip1 motion component phase-aligned with the fore-aft power
        // stroke (a static/"dragging" leg scores ~0; an in-phase stroking leg scores
        // high — the FUNCTIONAL contribution, not raw amplitude).  A below-group-mean
        // leg gets a self-limiting boost in its stroke direction so it pulls its
        // weight and L/R propulsion equalizes; the boost fades to 0 as the deficit
        // closes.  Distinct from the refuted amplitude/velocity symmetry levers.
        // 0 = off (byte-identical).
        if (!warmup && propulsion_balance_gain_ > 0.0 && m >= 1 && n >= 1) {
            float sgn2 = (int(stroke_signs_.size()) == n_legs_) ? float(stroke_signs_[leg]) : 1.0f;
            float sref = std::sin(L.phase + float(stroke_phase_));   // power-stroke waveform
            L.hip1_dc = (1.0f - kPropCreditAlpha) * L.hip1_dc + kPropCreditAlpha * L.x[0];
            float instant = (L.x[0] - L.hip1_dc) * sgn2 * sref;      // in-phase propulsive stroke
            L.prop_credit = (1.0f - kPropCreditAlpha) * L.prop_credit + kPropCreditAlpha * instant;
            float deficit = prop_credit_mean_ - L.prop_credit;       // >0 = this leg lags the group
            if (deficit > 0.0f)
                y[0] += float(propulsion_balance_gain_) * deficit * sgn2 * sref;
        }
        // (heading-hold + bearing-hold now steer through the authoritative skid-steer
        // channel above — steer_eff — instead of a separate weak hip1 nudge here.)
        // --- Coherent per-joint rhythmic drive: lock hip2/knee to the SAME leg phase as the
        // stroke (per-joint amplitude + offset) so the whole leg is ONE oscillator at ONE
        // frequency → the keyframe map can crystallize (the intra-leg-coherence fix). Default
        // gains 0 = off (legacy: only hip1 is rhythmically driven, joints drift to own freqs).
        if (!warmup && int(rhythm_gains_.size()) == m) {
            // Drive from the CLEAN global CPG phase (+ per-leg gait_phase) when available, so all
            // legs/joints lock to one frequency; else fall back to the proprio-derived L.phase.
            float base = (cpg_seen_ && !cpg_phase_topic_.empty())
                       ? (cpg_phase_ + (int(gait_phase_.size()) == n_legs_ ? float(gait_phase_[leg]) : 0.0f))
                       : L.phase;
            for (int j = 0; j < m; ++j) {
                if (rhythm_gains_[j] == 0.0) continue;
                float off = (int(rhythm_offsets_.size()) == m) ? float(rhythm_offsets_[j]) : 0.0f;
                // The fore-aft joint (0) carries the propulsion sign per leg (stroke_signs) so
                // opposite-side legs push the body the SAME way in world space → straight walking,
                // not sideways drift. Lift joints (hip2/knee) stay unsigned (symmetric).
                float lsgn = (j == 0 && int(stroke_signs_.size()) == n_legs_) ? float(stroke_signs_[leg]) : 1.0f;
                y[j] += rhythm_scale_ * (1.0f - pe) * lsgn * float(rhythm_gains_[j]) * std::sin(base + off);
            }
        }
        // Cell differential nav-steer (n_legs=1, motor_dim=2): a perceived goal
        // bearing biases the two flagella differentially → the alive homeokinetic
        // swimmer turns toward the goal.  Reward-free active-inference modulation
        // from the slow-perception path; steer toward bearing=0 (dead-ahead).
        // The leg-stroke steering above is inert for the cell (stroke_gain=0); this
        // is the clean 2-output channel.  bearing>0 (goal to the right) → left
        // flagellum beats more (al>ar → CW/right turn).  Sign tunable via nav_gain.
        if (!warmup && nav_gain_ != 0.0 && n_legs_ == 1 && m == 2) {
            constexpr float kInvPiCell = 0.318309886f;
            // The cell compass arrives RAW: magnitude = gradient strength
            // (confidence).  Steer hard when the gradient is strong (near food)
            // and not at all when weak (far / flat) — so the alive swimmer drifts
            // and explores by default and only HOMES when food is genuinely
            // sensed.  conf = clamp(|grad|·k) gives the gentle-far / strong-near
            // profile the angle-only steer lacked.
            float mag = std::sqrt(tc_x_ * tc_x_ + tc_y_ * tc_y_);
            // FORAGE drive: scale the food-ward pull by HUNGER (1-energy).  A sated
            // bug ignores food and keeps exploring (forage→0 = no pull, no linger);
            // a starving bug homes hard (forage→1).  Without this the bug steered
            // toward food it didn't need and the critic never learned the
            // energy→approach contingency.  Empty hunger_topic = always forage
            // (legacy / chemotaxis-port behaviour).
            // Fade the WHOLE forage drive by (1-boredom): when the bug is pinned
            // and bored, the scent pull was NOT yielding (only cog_steer faded),
            // so forage kept driving it INTO the corner/wall toward food it can't
            // reach — a directed ATTRACTOR that fights the escape (operator saw the
            // bug "very interested + bored" pinned at a corner).  Releasing it lets
            // the boredom escape (tumble + desperation dash) turn away and leave.
            // 2026-06-17 — BOREDOM→NAV-OFF TRAP FIX.  Previously the steer was
            // gated by forage = hunger × (1-boredom).  Under reflex_modular (the
            // brain-routed cognitive regime) the MotorEPM scent steer is the ONLY
            // homing, so once the bug stuck → boredom→1 → steer→0 → it could never
            // pull off the wall (self-locking; reproducible headless via
            // OGMA_REFLEX_MODULAR=1, both paddlers, 0 hits — scent bearing present
            // the whole time but its motor effect zeroed by boredom).  Fix: gate
            // the directional STEER on HUNGER ONLY (a starving bug always homes,
            // even when bored/stuck), and keep the (1-boredom) factor on the
            // LINGER only (a bored/sated bug shouldn't loiter, but a starving one
            // must still steer toward food).
            float hunger_drive = (hunger_topic_.empty() ? 1.0f : hunger_);
            float forage = hunger_drive * (1.0f - boredom_);   // linger gate only
            if (mag > 0.02f && hunger_drive > 0.0f) {
                float bearing = std::atan2(tc_x_, tc_y_) * kInvPiCell;   // [-1,1]
                float conf = std::min(mag * 4.0f, 1.0f);
                // Slow the common-mode beat near food (high conf) so the fast
                // swimmer LINGERS and spirals in instead of overshooting; gated by
                // forage so a fed OR stuck bug doesn't loiter.
                float slow = 1.0f - 0.7f * conf * forage;
                y[0] *= slow;
                y[1] *= slow;
                // STEER on HUNGER only → starving bug always homes off the wall.
                float st = float(nav_gain_) * bearing * conf * hunger_drive;
                y[0] += st;
                y[1] -= st;
            }
        }
        // Cognitive steer (cell, n_legs=1/motor_dim=2): a learned scalar steer
        // (ActionDecoder's left/straight/right, normalized to [-1,1]) biases the
        // two flagella differentially — the slow critic directs the alive swimmer.
        // Reward-free in the sense of homeostatic active inference; gated to the
        // cell so the picrawler / Stage-1 path is untouched.
        if (!warmup && cog_steer_gain_ != 0.0 && n_legs_ == 1 && m == 2) {
            // Fade the cognitive steer when bored (frozen sensorimotor loop):
            // hand control to the playful substrate so the wall-driving command
            // can't keep pinning the bug.  Playful Machine arbitration (low
            // surprise → babble dominates; high surprise → brain acts).
            float cst = float(cog_steer_gain_) * cog_steer_ * (1.0f - boredom_);
            y[0] += cst;
            y[1] -= cst;
        }
        // Cognitive THRUST (cell, n_legs=1/motor_dim=2): a second learned scalar
        // drives COMMON-mode (forward/reverse/pause) on both flagella, so the actor
        // can move toward higher scent — the action that actually changes proximity
        // (its preferred observation).  Mirrors the steer's boredom fade.
        if (!warmup && cog_thrust_gain_ != 0.0 && n_legs_ == 1 && m == 2) {
            float ct = float(cog_thrust_gain_) * cog_thrust_ * (1.0f - boredom_);
            y[0] += ct;
            y[1] += ct;
        }
        // Boredom escape (cell, n_legs=1/motor_dim=2): when DistressDrive reports
        // a frozen/parked loop, RUN-AND-TUMBLE toward perceptual interest (③).
        // A held random turn is resampled each window so the heading SWEEPS;
        // interest gates it: high interest (open / scent-rich ahead) → RUN
        // (forward common-mode) into it; low interest (boring wall) → TUMBLE
        // (differential turn) to reorient.  So the bug tumbles through boring
        // headings and runs the instant it faces something interesting →
        // drifts toward open/scent-rich space.  NOT a wall-geometry reflex
        // (random sign, curiosity-driven); only keeps the bug alive + exploring
        // so the cognitive critic can learn.  interest_ = 0 (no topic) → pure
        // undirected tumble (legacy).  Playful Machine #1/#2.
        if (!warmup && boredom_noise_gain_ > 0.0 && boredom_ > 0.0f && n_legs_ == 1 && m == 2) {
            if (boredom_esc_ticks_ <= 0) {
                std::normal_distribution<float> nzb(0.0f, 1.0f);
                boredom_esc_held_  = nzb(L.babble_rng);
                boredom_esc_ticks_ = boredom_hold_ticks_;
            }
            --boredom_esc_ticks_;
            // Klinokinesis: RUN while interest is RISING (this heading is getting
            // more open/scent-rich → climb the gradient toward the interior),
            // TUMBLE when it's not (boring / facing a wall → reorient).  Keying
            // on the gradient (not the level) stops the bug running along a
            // "clear enough" wall and pulls it toward the MOST interesting
            // direction.  Mirrors the scent chemotaxis run-and-tumble.
            if (!interest_ema_init_) { interest_ema_ = interest_; interest_ema_init_ = true; }
            float rising = std::clamp((interest_ - interest_ema_) * 4.0f, 0.0f, 1.0f);
            interest_ema_ = 0.95f * interest_ema_ + 0.05f * interest_;   // ~20-tick baseline
            float drive = float(boredom_noise_gain_) * boredom_;
            // DESPERATION: the longer the loop stays frozen the harder the bug
            // tries (escalation ∝ boredom_streak), and HUNGER compounds it (a
            // starving bug escalates faster — a call to action).  Capped (~5×) so
            // it's a rising struggle, not a divergence; resets when freed.
            float escalation = std::min(1.0f + float(boredom_escalation_rate_) * float(boredom_streak_), 5.0f);
            float hunger_mult = hunger_topic_.empty() ? 1.0f : (1.0f + hunger_);
            drive *= escalation * hunger_mult;
            float turn  = drive * (1.0f - rising) * boredom_esc_held_;   // tumble (differential)
            // RUN forward (common-mode) when interest is rising (climb toward it).
            // BUT a bug wedged in a flat/boring corner has rising≈0 → it would only
            // TUMBLE (rotate in place) forever and never translate OUT (operator
            // saw exactly this: "oscillates back and forth, no forward/backward").
            // So the longer it stays stuck, force an escalating forward DASH floor
            // regardless of interest — a desperate bug powers out of the wedge, not
            // just spins.  Reaches a full forward run after ~1 s pinned (streak 60).
            float desp_floor = std::clamp(0.016f * float(boredom_streak_), 0.0f, 1.0f);
            float run   = drive * std::max(rising, desp_floor);          // run forward (common-mode)
            y[0] += run + turn;
            y[1] += run - turn;
        }
        // Active balance (vestibular reflex) on hip2 (the lift/pitch joint).  Push
        // the low-side legs to level the body: front/rear differential from pitch,
        // left/right differential from roll.  front=FL,FR(0,1); left=FL,RL(0,2).
        if (balance_gain_ != 0.0 && m >= 2) {
            float front = (leg == 0 || leg == 1) ? 1.0f : -1.0f;
            float left  = (leg == 0 || leg == 2) ? 1.0f : -1.0f;
            y[1] += float(balance_gain_) * (front * tilt_pitch_ + left * tilt_roll_);
        }
        // Panic PUSH reflex: a directed DOWNWARD thrust (against gravity).  A
        // SYMMETRIC oscillation just waved the legs sideways around the splayed
        // wedge pose (operator: "lands legs splayed, not legs down; push must be
        // against gravity").  Use a RECTIFIED pump (always ≥0) that biases hip2 to
        // push-down (+, the direction the height homeostat proved raises the
        // chassis) and the knee to EXTEND (−) toward the ground — so the legs drive
        // DOWN and lever the body up.  Per-leg STAGGERED → a churning struggle.
        if (pe > 0.001f && panic_push_amp_ > 0.0 && m >= 2) {
            float off  = float(leg) * (2.0f * float(M_PI) / float(n_legs_));
            float pump = 0.5f + 0.5f * std::sin(panic_phase_ + off);   // [0,1] — always toward LIFT
            float drive = pe * float(panic_push_amp_) * pump;
            // GRAVITY-REFERENCED PUSH (panic_push_orient; Tegotae plan 7.26).  "Feet toward the ground" was written in the
            // body frame (hip2 +, knee +), which is right upright and backwards on its back: inverted the push pressed the
            // feet at the sky and folded the knees into the chassis, and hip2 never reached up (5-95 % -0.42..+1.13 rad).
            // Scaled by the IMU's uprightness the same reflex reaches over toward the ground when inverted and fades on
            // its side.  0 = off, byte-identical.
            if (panic_push_orient_ > 0.0) {
                const float k = float(std::min(1.0, panic_push_orient_));
                drive *= (1.0f - k) + k * std::clamp(upright_, -1.0f, 1.0f);
            }
            // Both joints driven toward the CHASSIS-RAISING direction (the height
            // homeostat proved hip2+ lifts; the spider tuck knee+ suspends the body
            // higher).  knee− (extend) was UN-tucking and fighting the hip2 lift →
            // no lift (chassis_y barely moved).  Same sign = a coherent anti-gravity
            // push.  Per-leg staggered → asymmetric rock that dislodges.
            y[1]     += drive;    // hip2 + = push feet down / lift chassis
            y[m - 1] += drive;    // knee + = tuck (raises the chassis in spider stance)
        }
        // PART III bench — the reflex↔plan FADE (operator scaffold, [G]/[R]
        // class).  Applied to the FULLY ASSEMBLED command (HK + every scaffold
        // + panic above) so fade 1 silences ALL reflex output and the body
        // becomes a position servo on the planner's published targets.  Sits
        // BEFORE the coordination/saturation instruments so they read the
        // command the body actually executes.  fade 0 = byte-identical.
        if (plan_fade_ > 0.0 && plan_seen_[leg]
            && plan_target_[leg].size() == m && L.n >= 3 * m) {
            const float f = float(std::clamp(plan_fade_, 0.0, 1.0));
            for (int j = 0; j < m; ++j) {
                float servo = float(plan_puppet_gain_)
                              * (plan_target_[leg][j] - L.x[3 * j]);
                y[j] = (1.0f - f) * y[j] + f * servo;
            }
        }
        // Intra-leg coordination instrument: do hip2 (index 1) and the knee (index m-1)
        // push the SAME way?  Read on the assembled command, pre-clamp, post-warmup.
        if (!warmup && m >= 3) {
            const float a2 = y[1], b2 = y[m - 1];
            if (std::fabs(a2) > 1e-3f && std::fabs(b2) > 1e-3f) {
                if ((a2 > 0.0f) == (b2 > 0.0f)) ++hk_agree_;
                ++hk_agree_n_;
            }
        }
        // Phase-0 saturation instrument: the command as ASSEMBLED (HK + every additive
        // term), read immediately before the one and only clamp.  clip_duty is the
        // fraction of leg-ticks the body never saw the requested command.
        // Per-leg hip1 split — see the header: the pooled figure averages the two sides
        // together and therefore cannot see a rectified differential.
        if (!warmup && int(sat_clip_leg_.size()) == n_legs_ && m >= 1) {
            const double a0 = std::fabs(double(y[0]));
            sat_pre_leg_[leg] += a0;
            if (a0 > 1.0) sat_clip_leg_[leg] += 1.0;
        }
        if (!warmup && int(sat_clip_hits_.size()) == m) {
            for (int j = 0; j < m; ++j) {
                const double a = std::fabs(double(y[j]));
                sat_pre_abs_[j] += a;
                if (a > sat_pre_max_[j]) sat_pre_max_[j] = a;
                if (a > 1.0) sat_clip_hits_[j] += 1.0;
            }
            sat_n_ += 1.0;
        }
        // Import I3 (actuator honesty).  cmd_squash=0 keeps the historical hard clamp.
        if (cmd_squash_ > 0.0)
            for (int j = 0; j < m; ++j) y[j] = std::tanh(y[j]);
        else
            for (int j = 0; j < m; ++j) y[j] = std::clamp(y[j], -1.0f, 1.0f);
        // SELF-COLLISION KEEP-OUT (selfcol_knee_max; Tegotae plan 7.25).  With hip2 down and the knee folded the toe
        // meets the chassis (operator, 2026-10-22); the measured boundary is a fold cap that falls from 1.0 at hip2-up
        // to 0.68 at hip2-down and does not depend on hip1.  A body limit like the servo stops, applied to the final
        // command so it holds on the robot too.  Empty = off, byte-identical.
        if (m >= 3 && selfcol_knee_max_.size() >= 2) {
            const int nk = int(selfcol_knee_max_.size());
            const float pos = (std::clamp(y[1], -1.0f, 1.0f) + 1.0f) * 0.5f * float(nk - 1);
            const int k0 = std::min(nk - 2, int(pos));
            const float fr = pos - float(k0);
            const float cap = float((1.0 - fr) * selfcol_knee_max_[size_t(k0)] + fr * selfcol_knee_max_[size_t(k0 + 1)]);
            if (!warmup) selfcol_n_ += 1.0;
            if (y[m - 1] > cap) { y[m - 1] = cap; if (!warmup) selfcol_capped_ += 1.0; }
        }
        L.outmag_ema = (1.0f - kTeleEmaAlpha) * L.outmag_ema + kTeleEmaAlpha * float(y.norm());
        // SERVO TRACKING (track_topic; Tegotae plan 7.30): the joint position this tick against the command sent last
        // tick, over the stroke (2x the mean absolute deviation of the command from its own running mean).  Under
        // honest joints the position is the servo model's, slew-limited at the configured speed, on both hosts.
        if (!track_topic_.empty() && L.n >= 3 * m) {
            if (int(trk_prev_.size()) != n_legs_) {
                trk_prev_.assign(size_t(n_legs_), Eigen::VectorXf()); trk_mean_.assign(size_t(n_legs_), Eigen::VectorXf());
                trk_amp_.assign(size_t(n_legs_), Eigen::VectorXf()); trk_lag_.assign(size_t(n_legs_), 0.0f);
            }
            auto& pv = trk_prev_[size_t(leg)]; auto& mu = trk_mean_[size_t(leg)]; auto& am = trk_amp_[size_t(leg)];
            if (pv.size() == m) {
                float lag = 0.0f, amp = 0.0f;
                for (int j = 0; j < m; ++j) {
                    lag += std::fabs(pv[j] - L.x[3 * j]);
                    mu[j] += 0.01f * (y[j] - mu[j]);
                    am[j] += 0.01f * (std::fabs(y[j] - mu[j]) - am[j]);
                    amp += 2.0f * am[j];
                }
                trk_lag_[size_t(leg)] += 0.02f * (lag / std::max(amp, 1e-3f) - trk_lag_[size_t(leg)]);
            } else {
                mu = y; am = Eigen::VectorXf::Zero(m);
            }
            pv = y;
            if (leg == n_legs_ - 1) {
                float r = 0.0f;
                for (float v : trk_lag_) r += v;
                trk_ratio_ = r / float(n_legs_);
                auto tk = std::make_shared<ProprioToken>();
                tk->tick_id = tick_id; tk->producer_id = id_.empty() ? std::string("motor_epm") : id_;
                tk->sensor = "track_ratio"; tk->values.resize(1); tk->values[0] = trk_ratio_;
                bus_->publish(track_topic_, tk);
            }
        }

        if (pose_seen_ && pose_engage_ > 0.0f && int(pose_u_.size()) >= (leg + 1) * m)   // the pose socket: the planner's share of the command
            for (int j = 0; j < m; ++j) y[j] = (1.0f - pose_engage_) * y[j] + pose_engage_ * std::clamp(pose_u_[size_t(leg * m + j)], -1.0f, 1.0f);
        for (int j = 0; j < m; ++j) {
            auto out = std::make_shared<ActionOut>();
            out->tick_id     = tick_id;
            out->producer_id = id_.empty() ? std::string("motor_epm") : id_;
            out->accel       = y[j];                               // body reads accel as u∈[−1,1]
            out->source      = "motor_epm";
            bus_->publish(action_topics_[leg * m + j], out);
        }

        if (wb_on) prevYw_.segment(leg * m, m) = y;   // I7: the model learns from what the
                                                     // body EXECUTED, not from the HK branch
                                                     // alone — same contract as L.prev_y.
        L.prev_x = L.x;
        L.prev_phi_ctx = Eigen::Vector2f(std::cos(cpg_phase_), std::sin(cpg_phase_));  // phase at command time
        L.prev_prev_y = L.prev_y;
        L.prev_y = y;
        L.have_prev = true;
    }

    // ---- Per-leg controller symmetry coupling (anti-asymmetry root fix) ----
    // Softly pull each leg's learned controller (C, h, Cphi) toward the average over the legs
    // in its group, so the four identical legs converge to ONE control law rather than one leg
    // specializing into a skid (the RR asymmetry).  Applied AFTER all legs updated this tick.
    // Group by SAME stroke-sign (sign-safe — no fore-aft mirror conflict).  gain 0 / no groups
    // = off = byte-identical.  A learning-time prior, not a command: it shapes what the legs
    // LEARN, HK exploration + balance still ride on top.
    if (ctrl_symmetry_gain_ > 0.0 && int(symmetry_group_of_.size()) == n_legs_) {
        const float g = float(ctrl_symmetry_gain_);
        int maxg = 0; for (int gid : symmetry_group_of_) maxg = std::max(maxg, gid);
        for (int grp = 0; grp <= maxg; ++grp) {
            // collect initialized legs in this group with matching dims
            int n = -1, cnt = 0;
            for (int leg = 0; leg < n_legs_; ++leg)
                if (symmetry_group_of_[leg] == grp && legs_[leg].initialized) {
                    if (n < 0) n = legs_[leg].n;
                    if (legs_[leg].n == n) ++cnt;
                }
            if (cnt < 2 || n < 0) continue;                 // need >=2 same-dim legs to average
            Eigen::MatrixXf Cbar = Eigen::MatrixXf::Zero(motor_dim_, n);
            Eigen::VectorXf hbar = Eigen::VectorXf::Zero(motor_dim_);
            Eigen::MatrixXf Pbar = Eigen::MatrixXf::Zero(motor_dim_, 2);
            for (int leg = 0; leg < n_legs_; ++leg)
                if (symmetry_group_of_[leg] == grp && legs_[leg].initialized && legs_[leg].n == n) {
                    Cbar += legs_[leg].C; hbar += legs_[leg].h; Pbar += legs_[leg].Cphi;
                }
            Cbar /= float(cnt); hbar /= float(cnt); Pbar /= float(cnt);
            for (int leg = 0; leg < n_legs_; ++leg)
                if (symmetry_group_of_[leg] == grp && legs_[leg].initialized && legs_[leg].n == n) {
                    legs_[leg].C.noalias()    += g * (Cbar - legs_[leg].C);
                    legs_[leg].h.noalias()    += g * (hbar - legs_[leg].h);
                    legs_[leg].Cphi.noalias() += g * (Pbar - legs_[leg].Cphi);
                }
        }
    }
}

int   MotorEPMv2::legs_initialized() const {
    int c = 0; for (auto const& L : legs_) if (L.initialized) ++c; return c;
}
float MotorEPMv2::interleg_plv() const {
    // Mean over leg PAIRS of |mean_t e^{i(phi_i - phi_j)}|.  Chance level for independent
    // legs is ~sqrt(pi)/2/sqrt(N) -> 0 as the run lengthens, so unlike gait_coherence this
    // has a null that DOES go to zero and a reading above ~0.3 is real phase locking.
    double acc = 0.0; int c = 0;
    for (int i = 0; i < n_legs_; ++i)
        for (int j = i + 1; j < n_legs_ && j < 4; ++j) {
            const int k = i * 4 + j;
            if (plv_pair_n_[k] < 200) continue;        // too little oscillation to judge
            acc += std::sqrt(plv_cos_[k] * plv_cos_[k] + plv_sin_[k] * plv_sin_[k])
                   / double(plv_pair_n_[k]);
            ++c;
        }
    return c ? float(acc / c) : 0.0f;
}

float MotorEPMv2::interleg_plv_win() const {
    // Trailing-window twin of interleg_plv().  Mean over pairs of |z_ij|, where z_ij is the
    // EMA phasor above (tau ~ 500 ticks).  Unlike the whole-run form this CAN express a
    // before/after, which is what any perturbation / (d) test needs.  Read beside
    // interleg_plv_win_support(): |z| <= support by construction, so a low reading with a
    // low support means "not moving", not "not coordinated".
    double acc = 0.0; int c = 0;
    for (int i = 0; i < n_legs_; ++i)
        for (int j = i + 1; j < n_legs_ && j < 4; ++j) {
            const int k = i * 4 + j;
            acc += std::sqrt(plv_win_cos_[k] * plv_win_cos_[k]
                           + plv_win_sin_[k] * plv_win_sin_[k]);
            ++c;
        }
    return c ? float(acc / c) : 0.0f;
}
float MotorEPMv2::interleg_plv_win_support() const {
    // Fraction of the trailing window in which a pair was genuinely oscillating, averaged
    // over pairs.  0 = nothing moved, so plv_win carries no information.
    double acc = 0.0; int c = 0;
    for (int i = 0; i < n_legs_; ++i)
        for (int j = i + 1; j < n_legs_ && j < 4; ++j) { acc += plv_win_sup_[i * 4 + j]; ++c; }
    return c ? float(acc / c) : 0.0f;
}

float MotorEPMv2::gait_coherence() const {
    // Kuramoto order parameter on the gait-offset-corrected phases:
    // R = |mean_j e^{i(φ_j − P_j)}|.  1 = all legs locked to the gait pattern.
    // Bound by legs_ rather than n_legs_: the two agree after on_setup(), but this is
    // reachable from the diag thread before a module is set up (diag_lite), where
    // n_legs_ carries its configured default and legs_ is still empty.
    float sx = 0.0f, sy = 0.0f; int c = 0;
    const int nj = std::min<int>(n_legs_, int(legs_.size()));
    for (int j = 0; j < nj; ++j) {
        if (!legs_[j].initialized) continue;
        float a = legs_[j].phase - (int(gait_phase_.size()) == n_legs_ ? float(gait_phase_[j]) : 0.0f);
        sx += std::cos(a); sy += std::sin(a); ++c;
    }
    if (c == 0) return 0.0f;
    return std::sqrt(sx * sx + sy * sy) / float(c);
}
float MotorEPMv2::tle_ema_mean() const {
    // I7: when the whole-body controller owns the model, the per-leg L.tle_ema is never
    // updated and would report a flat 0.0000 — exactly the "exactly-round null" this
    // ledger warns about, and self-inflicted on 2026-08-03.  Report the whole-body TLE.
    if (whole_body_c_ > 0.0 && wb_ready_) return wb_tle_ema_;
    if (legs_.empty()) return 0.0f; float s = 0; int c = 0;
    for (auto const& L : legs_) if (L.initialized) { s += L.tle_ema; ++c; }
    return c ? s / float(c) : 0.0f;
}
float MotorEPMv2::amp_gain_mean_val() const {
    if (legs_.empty()) return 0.0f; float s = 0; int c = 0;
    for (auto const& L : legs_) if (L.initialized) { s += L.amp_gain; ++c; }
    return c ? s / float(c) : 0.0f;
}
float MotorEPMv2::amp_ema_mean() const {
    if (legs_.empty()) return 0.0f; float s = 0; int c = 0;
    for (auto const& L : legs_) if (L.initialized) { s += L.amp_ema; ++c; }
    return c ? s / float(c) : 0.0f;
}
float MotorEPMv2::gain_ema_mean() const {
    if (legs_.empty()) return 0.0f; float s = 0; int c = 0;
    for (auto const& L : legs_) if (L.initialized) { s += L.gain_ema; ++c; }
    return c ? s / float(c) : 0.0f;
}
float MotorEPMv2::outmag_ema_mean() const {
    if (legs_.empty()) return 0.0f; float s = 0; int c = 0;
    for (auto const& L : legs_) if (L.initialized) { s += L.outmag_ema; ++c; }
    return c ? s / float(c) : 0.0f;
}

// ---- snapshot / restore (determinism contract) ----
// ---- brain persistence (2026-11-28) ----
// The shadow check (OGMA_SHADOW_AT) found a clone diverging after one tick: the snapshot dropped most of
// what a tick carries forward.  These lists are every member a tick (or a deriving handler) writes that the
// keys above do not already hold; they travel under "persist" and are restored LAST, after the bus replay
// and the applied-gains replay, so every replay side effect on them is undone.  Not listed: params, topic
// names, and the latest copies of input messages (the clone's bus replay refills those).
#define MEPM_PERSIST_FIELDS(X) \
    X(heading_trim_) X(gb_msgs_) X(speed_msgs_) X(sat_clip_leg_) X(sat_pre_leg_) X(cw_spr_acc_) X(cw_n_) \
    X(rhythm_scale_) X(coupling_eff_) X(homeo_leak_eff_) X(leak_amp_) X(leak_h_) X(flow_quality_diag_) \
    X(height_rest_frac_) X(cur_amp_) X(foot_y_ema_) X(in_swing_) X(ticks_since_plant_) X(cruse_bias_acc_) \
    X(cruse_bias_n_) X(foot_y_mad_) X(swing_reach_held_) X(wshift_u_ema_) X(reach_ref_) X(conf_support_ema_) \
    X(conf_eff_ema_) X(trk_prev_) X(trk_mean_) X(trk_amp_) X(trk_lag_) X(swing_touch_run_) X(swing_touch_n_) \
    X(swing_mid_n_) X(belly_seen_) X(tuck_init_) X(belly_tick_) X(tuck_tick_) X(tuck_learn_ticks_) \
    X(tuck_ticks_) X(selfcol_capped_) X(selfcol_n_) X(conf_ou_) X(conf_low_ticks_) X(stuck_seen_) \
    X(current_seen_) X(tilt_mag_ema_) X(tilt_r_ref_) X(sc_ema_) X(stroke_level_ema_) X(swingload_ema_) \
    X(level_acc_) X(ext_lift_acc_) X(ext_lift_n_) X(ga_con_iv_sum_) X(ga_con_iv_sq_) X(ga_con_iv_n_) \
    X(ga_bout_run_) X(ga_bout_state_) X(ga_st_bout_sum_) X(ga_st_bout_n_) X(ga_st_bout_short_) \
    X(ga_sw_bout_sum_) X(ga_sw_bout_n_) X(ga_sw_bout_short_) X(ga_rs_iv_sum_) X(ga_rs_iv_sq_) X(ga_rs_iv_n_) \
    X(ga_rs_last_) X(ga_prev_yaw_rate_) X(ga_yaw_prev_init_) X(stroke_gate_) X(step_load_ema_) X(raster_) \
    X(raster_head_) X(raster_n_) X(swing_tuck_hits_) X(swing_tuck_ticks_) X(sat_clip_hits_) X(sat_pre_abs_) \
    X(sat_pre_max_) X(sat_hk_abs_) X(sat_n_) X(hk_agree_) X(hk_agree_n_) X(Aw_) X(Cw_) X(bw_) X(hw_) X(Xw_) \
    X(prevXw_) X(prevYw_) X(Zw_) X(Cdepw_) X(prevPrevYw_) X(wb_ready_) X(wb_have_prev_) X(plv_cos_) \
    X(plv_sin_) X(plv_pair_n_) X(plv_n_) X(plv_win_cos_) X(plv_win_sin_) X(plv_win_sup_) X(prop_credit_mean_) \
    X(yaw_rate_ema_) X(cog_steer_msgs_) X(cog_thrust_msgs_) X(sr_released_) X(sr_was_stance_) X(sr_prev_dh1_) \
    X(sr_stance_ticks_) X(sr_release_ticks_) X(resp_ema_) X(resp_seen_) X(pending_gains_) \
    X(reset_hit_this_tick_) X(phase_vel_ema_) X(phase_pos_ema_) X(phase_sym_init_) X(shA_amp_) X(shA_period_) \
    X(shA_omega_) X(shA_phi_) X(shA_tsu_) X(shA_below_) X(shB_phi_) X(shC_pos_) X(shC_vel_) X(shC_init_) \
    X(shC_phi_) X(shA_prev_) X(shB_prev_) X(shC_prev_) X(sh_prev_init_) X(ctd_cos_) X(ctd_sin_) X(ctd_n_) \
    X(ctd_prev_con_) X(ccv_dev_sum_) X(ccv_dev_n_) X(dh1_ema_) X(swd_age_) X(swd_dur_) X(swd_air_) \
    X(swd_assisted_) X(td_off_) X(td_ref_cos_) X(td_ref_sin_) X(intent_msgs_) X(err_run_ema_) X(la_dev_ema_) \
    X(gate_mean_) X(state_prior_calm_indices_) X(state_prior_step_norm_) X(state_prior_isolate_kept_) \
    X(prior_col_keep_) X(reach_lw_last_) X(bank_switches_) X(state_prior_applied_) X(calm_mult_) \
    X(fwd_profile_) X(fwd_profile_n_) X(rhythm_spread_ema_) X(rhythm_dev_diag_) X(res_x_) X(res_y_) X(res_w_) \
    X(res_amp_ema_) X(res_in_spread_) X(res_lock_cos_) X(res_lock_sin_) X(couple_R_diag_) X(phase_freq_diag_) \
    X(phase_retro_diag_) X(ev_spread_ema_) X(ew_spread_ema_) X(commit_prec_diag_)
// Per-leg fields the "legs" entries do not carry (restore_state rebuilds every leg from Leg{}).
#define MEPM_LEG_PERSIST_FIELDS(X) \
    X(pulse_x0) X(pulse_motor) X(pulse_sign) X(pulse_dplus) X(pulse_dplus_motor) X(prior_step) X(prev_phi_ctx) \
    X(x) X(prev_prev_y) X(Cdep) X(gate_fast) X(gate_slow) X(gate_var) X(gate_g) X(tgate_var) X(tgate) X(fresh) \
    X(noise_ou) X(phase) X(phase_prev)

nlohmann::json MotorEPMv2::snapshot_state() const {
    nlohmann::json legs = nlohmann::json::array();
    for (auto const& L : legs_) {
        nlohmann::json lj;
        lj["initialized"] = L.initialized;
        lj["n"]           = L.n;
        lj["have_prev"]   = L.have_prev;
        lj["steps_seen"]  = L.steps_seen;
        lj["tle_ema"]     = L.tle_ema;
        lj["gain_ema"]    = L.gain_ema;
        lj["outmag_ema"]  = L.outmag_ema;
        lj["sat_ema"]     = L.sat_ema;
        lj["knee_ema"]    = L.knee_ema;
        lj["amp_ema"]     = L.amp_ema;
        lj["amp_gain"]    = L.amp_gain;
        lj["hip1_dc"]     = L.hip1_dc;
        lj["prop_credit"] = L.prop_credit;
        // Stroke-to-step lock.  Serialized because the step clock IS control state when
        // stroke_phase_src > 0 — a restored clone that dropped it would re-enter the
        // pre-lock fallback and silently walk on L.phase for a couple of strides.
        lj["step_phase"]   = L.step_phase;
        lj["step_per_ema"] = L.step_per_ema;
        lj["step_omega"]   = L.step_omega;
        lj["last_td_tick"] = L.last_td_tick;
        lj["td_count"]     = L.td_count;
        lj["td_run"]       = L.td_run;
        lj["td_cand_tick"] = L.td_cand_tick;
        lj["td_contact"]   = L.td_contact;
        lj["step_locked"]  = L.step_locked;
        lj["rest_captured"] = L.rest_captured;
        if (L.rest_captured)
            lj["rest_pos"] = std::vector<float>(L.rest_pos.data(), L.rest_pos.data() + L.rest_pos.size());
        { std::ostringstream os; os << L.babble_rng; lj["babble_rng"] = os.str(); }
        auto flat = [](Eigen::MatrixXf const& M){
            std::vector<float> v(M.data(), M.data() + M.size()); return v; };
        lj["A"] = flat(L.A); lj["b"] = flat(L.b);
        lj["C"] = flat(L.C); lj["h"] = flat(L.h);
        lj["Cphi"] = flat(L.Cphi);
        lj["Cvel"] = flat(L.Cvel);
        // 2026-09-01 (the tall-standing campaign): reach bias, command trace, calm
        // ratchet.  A restored stander that dropped these would wake with its earned
        // stance intact but its bias/trace state cold.
        if (L.hr.size() > 0)     lj["hr"]     = flat(L.hr);
        if (L.ytrace.size() > 0) lj["ytrace"] = flat(L.ytrace);
        lj["calm_state"] = L.calm_state;
        lj["calm_peak"]  = L.calm_peak;
        lj["last_mult"]  = L.last_mult;
        if (L.Bx.size() > 0) lj["Bx"] = flat(L.Bx);   // state-model term, only when in use
        if (L.Cp.size() > 0) lj["Cp"] = flat(L.Cp);   // the prior's own controller (split mode)
        if (!L.banks.empty()) {                        // R1 regime banks
            nlohmann::json banks = nlohmann::json::array();
            for (auto const& bk : L.banks) {
                nlohmann::json bj;
                bj["n"] = bk.samples; bj["tle"] = bk.tle_ema; bj["err"] = bk.sp_err;
                if (bk.A.size() > 0) { bj["A"] = flat(bk.A); bj["Bx"] = flat(bk.Bx); bj["b"] = flat(bk.b); }
                if (bk.C.size() > 0) {                 // R3 controller banks
                    bj["C"] = flat(bk.C); bj["h"] = flat(bk.h);
                    if (bk.hr.size() > 0) bj["hr"] = flat(bk.hr);
                }
                bj["cons_c"] = bk.cons_c; bj["gate_ema"] = bk.gate_ema;
                banks.push_back(bj);
            }
            lj["banks"] = banks;
            lj["active_bank"] = L.active_bank;
        }
        lj["prev_x"] = flat(L.prev_x); lj["prev_y"] = flat(L.prev_y);
        lj["rows_A"] = int(L.A.rows()); lj["cols_A"] = int(L.A.cols());
        legs.push_back(std::move(lj));
    }
    // --- module-level adaptive state (v2): carries across ticks but is NOT a config
    // knob and was previously dropped → a running agent did not reproduce after
    // restore (agency-fitness search progress, self-discovered height ceiling, and
    // panic phase were all silently reset).  Sensor caches (fwd_v_, tilt, tc_*, …)
    // are intentionally NOT serialized — like L.x they are repopulated by the next
    // bus message.  Cruse stance/swing EMAs are out of scope here (cruse_gain=0 in
    // the canonical tiers); revisit if a Cruse tier needs restore determinism.
    nlohmann::json mod;
    // coordination / agency-fitness (1+1) phase search
    { std::ostringstream os; os << coord_rng_; mod["coord_rng"] = os.str(); }
    mod["gait_phase"]          = gait_phase_;          // mutated by the search (live probe)
    mod["coord_best_phase"]    = coord_best_phase_;
    mod["coord_best_fitness"]  = coord_best_fitness_;
    mod["coord_best_init"]     = coord_best_init_;
    mod["coord_probe_counter"] = coord_probe_counter_;
    mod["coord_fit_accum"]     = coord_fit_accum_;
    mod["coord_fit_count"]     = coord_fit_count_;
    // CoT / amplitude (1+1) search
    mod["amp_target"]            = amp_target_;         // mutated by the search
    mod["amp_seek_best_target"]  = amp_seek_best_target_;
    mod["amp_seek_best_fitness"] = amp_seek_best_fitness_;
    mod["amp_seek_init"]         = amp_seek_init_;
    mod["amp_seek_counter"]      = amp_seek_counter_;
    mod["amp_seek_fwd_accum"]    = amp_seek_fwd_accum_;
    mod["amp_seek_amp_accum"]    = amp_seek_amp_accum_;
    mod["amp_seek_count"]        = amp_seek_count_;
    // chassis-height homeostat (self-discovered ceiling + integral output)
    mod["chassis_h_ema"]  = chassis_h_ema_;
    mod["chassis_h_max"]  = chassis_h_max_;
    mod["height_bias"]    = height_bias_;
    mod["height_k_eff"]   = height_k_eff_;
    mod["chassis_h_seen"] = chassis_h_seen_;
    // PART III lever (b) — plan-objective consumer telemetry: without these the
    // A/B cannot distinguish "the pull acted" from "the seeds moved" (the
    // consumer-fired check every lever has needed)
    mod["plan_pull"]  = plan_pull_ema_;
    mod["plan_w"]     = plan_w_mean_;
    mod["state_prior_err"] = state_prior_err_ema_;   // mirrored from diag_snapshot()
    mod["state_prior_w"]   = state_prior_gain_;
    mod["plan_fade"]  = plan_fade_;
    // swing-detector observability (the gate stance_lift / Cruse ride on).  Mirrors
    // height_bias: serialized so the BODY can surface it in its stdout diag JSON.
    mod["swing_frac"]     = swing_frac_ema_;
    mod["cruse_bias"]     = cruse_bias_mean_;
    mod["phase_agree"]    = phase_agree_ema_;
    // Ratchet observability for the forgetting diagnosis (2026-07-26).  These three are
    // the state that does NOT recover after an inverted episode, so they must be readable
    // from the body's diag stream, not just the inspector:
    //   coord_best_fitness — the stored winner of the (1+1) phase search (decays 0.99 per
    //                        probe window, tau ~400 s; NOT cleared on a disruption)
    //   amp_gain_mean      — the amplitude homeostat's integrator, which winds to its rail
    //                        while the body is tucked and barely moving
    //   motor_tle          — self-model error, to see when the HK model has re-adapted
    mod["coord_best_fitness"] = coord_best_fitness_;
    mod["amp_gain_mean"]      = amp_gain_mean_val();
    mod["upright"]            = upright_;
    mod["motor_tle"]          = tle_ema_mean();
    mod["legphase_agree"] = legphase_agree_ema_;
    // panic pathway (push-oscillator phase + smoothed level + hysteresis latch)
    mod["panic_phase"]   = panic_phase_;
    mod["panic"]         = panic_;
    mod["panic_latched"] = panic_latched_;
    // boredom / curiosity escape (held turn + streak + interest baseline)
    mod["boredom_esc_held"]  = boredom_esc_held_;
    mod["boredom_esc_ticks"] = boredom_esc_ticks_;
    mod["boredom_streak"]    = boredom_streak_;
    mod["interest_ema"]      = interest_ema_;
    mod["interest_ema_init"] = interest_ema_init_;
    // Gate 0 reset-masking counters (reset_hit_this_tick_ is intra-tick → omitted)
    mod["reset_count"]       = reset_count_;
    mod["ticks_since_reset"] = ticks_since_reset_;
    // 2026-09-01: EARNED CONSOLIDATION IS WORKING STATE — a restored stander that
    // dropped consolidate_c would wake fully plastic and the destroyer would eat
    // the very stance the snapshot preserved.  Gate EMAs and the bank-slot map
    // travel with it for the same reason.
    mod["consolidate_c"]  = consolidate_c_;
    mod["gate_ema"]       = state_prior_gate_ema_;
    mod["gate_inst"]      = gate_err_inst_;
    mod["sp_err_long"]    = state_prior_err_long_;
    mod["sp_err_peak"]    = sp_err_peak_;
    mod["bank_of_winner"] = bank_of_winner_;
    mod["pending_slot"]   = pending_slot_;
    mod["pending_count"]  = pending_count_;
    mod["reset_rate_ema"]    = reset_rate_ema_;
    mod["reset_rate_init"]   = reset_rate_init_;
    mod["heading_bearing"]   = heading_bearing_;   // integrator (yaw_rate_ema_ is transient, this is not)
    mod["fwd_progress_ema"]  = fwd_progress_ema_;   // stuck→explore stall detector + boost state
    mod["stuck_ticks"]       = stuck_ticks_;
    mod["stuck_boost"]       = stuck_boost_;
    mod["commit_ticks"]      = commit_ticks_;       // progress→commit (C) state
    mod["commit_boost"]      = commit_boost_;
    mod["flow_ema"]          = flow_ema_;           // forward-flow (D) state
    mod["flow_vol_ema"]      = flow_vol_ema_;
    // Phase-0 gait-alignment accumulators.  Serialized for two reasons: the BODY reads
    // this snapshot to put them in its stdout diag JSON (same route as h_ema/h_bias),
    // and a restored clone must report the same measurement as its original.
    mod["ga_td_cos"] = ga_td_cos_;  mod["ga_td_sin"] = ga_td_sin_;  mod["ga_td_n"] = ga_td_n_;
    mod["ga_sd_cos"] = ga_sd_cos_;  mod["ga_sd_sin"] = ga_sd_sin_;  mod["ga_sd_n"] = ga_sd_n_;
    mod["ga_align_acc"]   = ga_align_acc_;   mod["ga_align_n"]   = ga_align_n_;
    mod["ga_stance_pos"]  = ga_stance_pos_;  mod["ga_stance_n"]  = ga_stance_n_;
    mod["ga_swing_pos"]   = ga_swing_pos_;   mod["ga_swing_n"]   = ga_swing_n_;
    mod["ga_contact_acc"] = ga_contact_acc_; mod["ga_contact_n"] = ga_contact_n_;
    mod["ga_tq_stance"]   = ga_tq_stance_;   mod["ga_tq_stance_n"] = ga_tq_stance_n_;
    mod["ga_tq_swing"]    = ga_tq_swing_;    mod["ga_tq_swing_n"]  = ga_tq_swing_n_;
    mod["ga_tq_agree"]    = ga_tq_agree_;    mod["ga_tq_agree_n"]  = ga_tq_agree_n_;
    mod["ga_tq_ema"]      = ga_tq_ema_;
    mod["ga_tq_h1_agree"] = ga_tq_h1_agree_; mod["ga_tq_h1_agree_n"] = ga_tq_h1_agree_n_;
    mod["ga_tq_h1_ema"]   = ga_tq_h1_ema_;
    mod["ga_mv_stance"]   = ga_mv_stance_;   mod["ga_mv_stance_n"] = ga_mv_stance_n_;
    mod["ga_mv_swing"]    = ga_mv_swing_;    mod["ga_mv_swing_n"]  = ga_mv_swing_n_;
    mod["step_td_err_acc"] = step_td_err_acc_; mod["step_td_err_n"] = step_td_err_n_;
    mod["step_lock_flips_state"] = step_lock_flips_;
    mod["ga_tq_j_stance"] = ga_tq_j_stance_;  mod["ga_tq_j_stance_n"] = ga_tq_j_stance_n_;
    mod["ga_tq_j_swing"]  = ga_tq_j_swing_;   mod["ga_tq_j_swing_n"]  = ga_tq_j_swing_n_;
    {   // derived per-joint separation, for the body's stdout diag
        std::vector<double> sep(ga_tq_j_stance_.size(), 0.0);
        for (size_t k = 0; k < sep.size(); ++k) {
            const double a = ga_tq_j_stance_n_ ? ga_tq_j_stance_[k] / double(ga_tq_j_stance_n_) : 0.0;
            const double b = ga_tq_j_swing_n_  ? ga_tq_j_swing_[k]  / double(ga_tq_j_swing_n_)  : 0.0;
            sep[k] = a / (b + 1e-9);
        }
        mod["torque_sep_joint"] = sep;
    }
    mod["ga_hip1_ema"]    = ga_hip1_ema_;
    mod["ga_hip1_per"]    = ga_hip1_per_;    mod["ga_knee_per"] = ga_knee_per_;
    mod["ga_foot_per"]    = ga_foot_per_;     mod["ga_con_per"] = ga_con_per_;
    mod["ga_hip1_last"]   = ga_hip1_last_;   mod["ga_knee_last"] = ga_knee_last_;
    mod["ga_foot_last"]   = ga_foot_last_;    mod["ga_con_last"] = ga_con_last_;
    mod["ga_hip1_above"]  = ga_hip1_above_;  mod["ga_knee_above"] = ga_knee_above_;
    mod["ga_prev_contact"] = ga_prev_contact_; mod["ga_prev_swing"] = ga_prev_swing_;
    // Derived readouts the body surfaces directly (so the collector needs no maths).
    mod["stroke_td_plv"] = ga_td_n_ ? std::sqrt(ga_td_cos_ * ga_td_cos_ + ga_td_sin_ * ga_td_sin_)
                                      / double(ga_td_n_) : 0.0;
    mod["stroke_sd_plv"] = ga_sd_n_ ? std::sqrt(ga_sd_cos_ * ga_sd_cos_ + ga_sd_sin_ * ga_sd_sin_)
                                      / double(ga_sd_n_) : 0.0;
    mod["stroke_pos_stance"] = ga_stance_n_ ? ga_stance_pos_ / double(ga_stance_n_) : 0.0;
    mod["stroke_pos_swing"]  = ga_swing_n_  ? ga_swing_pos_  / double(ga_swing_n_)  : 0.0;
    mod["contact_duty"]      = ga_contact_n_ ? ga_contact_acc_ / double(ga_contact_n_) : 0.0;
    mod["torque_agree"]      = ga_tq_agree_n_ ? ga_tq_agree_ / double(ga_tq_agree_n_) : 0.0;
    // NOTE FOR ANYONE ADDING AN INSTRUMENT: the body's stdout diag reads
    // `brain.get_module_metrics()`, which is fed from THIS `mod` dict — NOT from
    // diag_snapshot().  A field added only to diag_snapshot() reaches the live inspector
    // but reads as 0.0 in every headless run and every scripts_tools/ harness, which looks
    // exactly like "the mechanism never fired".  Add new instruments in BOTH places.
    mod["torque_agree_hip1"] = ga_tq_h1_agree_n_ ? ga_tq_h1_agree_ / double(ga_tq_h1_agree_n_) : 0.0;
    mod["mv_stance"]         = ga_mv_stance_n_ ? ga_mv_stance_ / double(ga_mv_stance_n_) : 0.0;
    mod["mv_swing"]          = ga_mv_swing_n_  ? ga_mv_swing_  / double(ga_mv_swing_n_)  : 0.0;
    mod["step_lock"]         = step_lock_frac_;
    mod["step_period"]       = step_period_mean_;
    mod["step_td_err"]       = step_td_err_n_ ? step_td_err_acc_ / double(step_td_err_n_) : 0.0;
    // How often a leg's stroke phase reference SWAPS between the step clock and the
    // L.phase fallback.  A lever that locks intermittently is worse than one that never
    // locks: every swap is a discontinuity in the driven command, which is the failure the
    // soft PLL exists to prevent — so this number decides whether a collapse is "the clock
    // is wrong" or "the clock keeps being taken away".
    mod["step_lock_flips"]   = step_lock_flips_;
    {   // footfall regularity (see diag_snapshot) — the harness reads THIS dict, not diag.
        double pooled = 0.0; int pn = 0;
        for (int i = 0; i < n_legs_ && i < int(ga_con_iv_n_.size()); ++i) {
            if (ga_con_iv_n_[i] < 3) continue;
            const double n = double(ga_con_iv_n_[i]);
            const double mu = ga_con_iv_sum_[i] / n;
            const double var = std::max(0.0, ga_con_iv_sq_[i] / n - mu * mu);
            if (mu > 1e-9) { pooled += std::sqrt(var) / mu; ++pn; }
        }
        mod["step_cv"] = pn ? pooled / double(pn) : 0.0;
    {   // real-step (micro-lift filtered) interval CV — see kRealSwingTicks
        double pooled = 0.0; int pn = 0; double permean = 0.0;
        for (int i = 0; i < n_legs_ && i < int(ga_rs_iv_n_.size()); ++i) {
            if (ga_rs_iv_n_[i] < 3) continue;
            const double n = double(ga_rs_iv_n_[i]);
            const double mu = ga_rs_iv_sum_[i] / n;
            const double var = std::max(0.0, ga_rs_iv_sq_[i] / n - mu * mu);
            if (mu > 1e-9) { pooled += std::sqrt(var) / mu; permean += mu; ++pn; }
        }
        mod["step_cv_real"]  = pn ? pooled / double(pn) : 0.0;
        mod["step_per_real"] = pn ? permean / double(pn) : 0.0;
    }
        mod["stance_bout"] = ga_st_bout_n_ ? ga_st_bout_sum_ / double(ga_st_bout_n_) : 0.0;
        mod["swing_bout"]  = ga_sw_bout_n_ ? ga_sw_bout_sum_ / double(ga_sw_bout_n_) : 0.0;
        mod["short_bout_frac"] = (ga_st_bout_n_ + ga_sw_bout_n_)
            ? double(ga_st_bout_short_ + ga_sw_bout_short_)
              / double(ga_st_bout_n_ + ga_sw_bout_n_) : 0.0;
    }
    mod["torque_stance"]     = ga_tq_stance_n_ ? ga_tq_stance_ / double(ga_tq_stance_n_) : 0.0;
    mod["torque_swing"]      = ga_tq_swing_n_  ? ga_tq_swing_  / double(ga_tq_swing_n_)  : 0.0;
    mod["explore_mult"]      = explore_mult_diag_;
    mod["support_bin"]       = support_bin_diag_;
    mod["support_value"]     = support_value_diag_;
    mod["support_mult"]      = support_mult_diag_;
    mod["support_resp"]      = support_resp_diag_;
    // Consumer-fired check for stance_release_frac: fraction of stance-lift ticks where
    // the release was live.  0.0 with the lever on = the reversal detector never fired.
    mod["sr_duty"] = sr_stance_ticks_ ? double(sr_release_ticks_) / double(sr_stance_ticks_) : 0.0;
    // P4 arm 2 consumer check + state: pull events and the per-leg offsets.
    mod["td_pull_events"] = td_pull_events_;
    mod["coord_td_R"] = coord_td_R_diag_;   // arm 3 consumer check: −1 = never computed
    mod["coord_cv_dev"] = coord_cv_diag_;   // arm 3b consumer check: −1 = never computed
    mod["swd_press_ticks"] = swd_press_ticks_;  // swing-descent consumer check
    mod["swd_overdue_ticks"] = swd_overdue_ticks_;  // touchdown-seeking consumer check
    mod["rear_land_ticks"] = rear_land_ticks_;      // rear drop consumer check
    mod["rear_push_ticks"] = rear_push_ticks_;      // rear push consumer check
    mod["gains_applied"]   = gains_applied_;        // PART IV gain-socket consumer check
    mod["gains_rejected"]  = gains_rejected_;
    mod["applied_gains"]   = applied_gains_;        // restore replay (see restore_state)
    {
        nlohmann::json off = nlohmann::json::array();
        for (int i = 0; i < n_legs_ && i < 8; ++i) off.push_back(td_off_[i]);
        mod["td_off"] = off;
    }
    // P1 shadow phases (zero authority) — per-tick values for offline scoring against
    // the trace's contact/GRF ground truth, plus pooled retro fractions.  ph_l is the
    // incumbent L.phase, exported beside them so every comparison shares one tick.
    {
        nlohmann::json a = nlohmann::json::array(), b = nlohmann::json::array(),
                       c = nlohmann::json::array(), l = nlohmann::json::array();
        for (int i = 0; i < n_legs_ && i < 8; ++i) {
            a.push_back(shA_phi_[i]); b.push_back(shB_phi_[i]);
            c.push_back(shC_phi_[i]);
            l.push_back(i < int(legs_.size()) ? legs_[i].phase : 0.0f);
        }
        mod["sh_a"] = a; mod["sh_b"] = b; mod["sh_c"] = c; mod["ph_l"] = l;
        mod["sh_a_retro"] = shA_retro_; mod["sh_b_retro"] = shB_retro_;
        mod["sh_c_retro"] = shC_retro_;
    }
    mod["ga_yaw_leg"] = ga_yaw_leg_;  mod["ga_yaw_leg_n"] = ga_yaw_leg_n_;
    mod["ga_yaw_allplant"] = ga_yaw_allplant_; mod["ga_yaw_allplant_n"] = ga_yaw_allplant_n_;
    mod["ga_yaw_anyswing"] = ga_yaw_anyswing_; mod["ga_yaw_anyswing_n"] = ga_yaw_anyswing_n_;
    // ★ INTER-LEG COORDINATION — mirrored from diag_snapshot() 2026-08-03.  It lived in
    // diag ONLY, so it has NEVER been visible to a seedavg arm: the whole campaign has
    // measured distance/steps/balance and never once measured whether the legs are
    // PHASE-LOCKED TO EACH OTHER, which is the operator's actual complaint ("each leg has
    // its own directive").  |mean_j e^{i(phi_j - P_j)}| in [0,1]; 1 = locked to the gait.
    mod["gait_coherence"] = gait_coherence();   // ⚠ INSTANTANEOUS — see interleg_plv
    mod["interleg_plv"]   = interleg_plv();     // the honest coordination read
    mod["plv_support"]    = double(plv_n_);     // ticks with genuine oscillation behind it
    // Trailing-window twin (2026-08-04).  The whole-run form above cannot express a
    // before/after, so it cannot score a perturbation; this one can.  ALWAYS read beside
    // plv_win_support.
    mod["interleg_plv_win"]  = interleg_plv_win();
    mod["plv_win_support"]   = interleg_plv_win_support();
    // PER-PAIR windowed PLV, order (0,1)(0,2)(0,3)(1,2)(1,3)(2,3).  The pooled mean above
    // cannot answer the question a LESION raises: when one leg is dead its three pairs are
    // dragged toward 0 and swamp whatever the SURVIVORS are doing, so a three-legged gait
    // that is perfectly coordinated still reads ~half the pooled value.  Emitted per pair so
    // any subset can be scored — specifically "the surviving legs, among themselves".
    {
        std::vector<double> pw, ps;
        for (int i = 0; i < n_legs_; ++i)
            for (int j = i + 1; j < n_legs_ && j < 4; ++j) {
                const int k = i * 4 + j;
                pw.push_back(std::sqrt(plv_win_cos_[k] * plv_win_cos_[k]
                                     + plv_win_sin_[k] * plv_win_sin_[k]));
                ps.push_back(plv_win_sup_[k]);
            }
        mod["plv_win_pairs"] = pw;
        mod["plv_win_pair_sup"] = ps;
    }
    // ---- 2026-08-04 · PER-LEG PREDICTION ERROR (the inferential-gain direction).
    // tle_ema_mean() has always been reported as ONE body-level number, so the question the
    // precision-weighting direction turns on — do the four legs differ in how well they
    // predict themselves? — has never been answerable.  Emitted per leg, uncollapsed, so
    // Python can window it around a perturbation.  amp_leg is its mandatory companion: a
    // frozen leg is trivially predictable (tle -> 0) and would otherwise read as the most
    // trustworthy leg in the body.  ⚠ An exactly-0.0000 entry means a limb that never moved
    // or was never initialised, NOT a perfect model.
    {
        std::vector<double> tl, al;
        tl.reserve(legs_.size()); al.reserve(legs_.size());
        for (auto const& L : legs_) {
            tl.push_back(L.initialized ? double(L.tle_ema) : -1.0);   // −1 = not initialised
            al.push_back(L.initialized ? double(L.amp_ema) : -1.0);
        }
        mod["tle_leg"] = tl;
        mod["amp_leg"] = al;
    }
    // Panic override.  `(1 - pe)` multiplies the coupling, stroke and rhythm terms, so the
    // deployed stack ALREADY carries a crude surprise-modulated gain — driven by a
    // hand-specified distress scalar rather than by the agent's own prediction error.  It
    // was never instrumented, so it is an unmeasured confound in every gain A/B.
    // ⚠ Instantaneous: read its DUTY over the run, not one sample (the gait_coherence trap).
    mod["panic_eff"] = double(panic_) * panic_strength_;
    // CONSUMER CHECK for couple_prec_gain (CLAUDE.md §3.2 rule 5, and the
    // postural_gain_joints shape: a knob that silently does nothing).  The weights are
    // mean-normalised, so couple_w_mean MUST read 1.00 and couple_w_spr = (max−min)/mean is
    // the read that matters: it must scale monotonically with |k|.  A FLAT spread across a
    // gain sweep means the lever never fired ⇒ a measurement outcome, not a verdict.
    // CONSUMER CHECK for the nav setpoint: goal_bearing_msgs == 0 with a topic configured
    // means the publisher never fired and the PD is silently still holding the spawn bearing.
    mod["fwd_progress_ema"] = double(fwd_progress_ema_);
    mod["couple_R"]    = double(couple_R_diag_);
    mod["phase_retro"] = double(phase_retro_diag_);
    mod["phase_freq"]  = double(phase_freq_diag_);
    mod["res_period"]  = res_w_ > 1e-4f ? (2.0 * M_PI / double(res_w_)) : -1.0;
    mod["res_amp"]     = double(res_amp_ema_);
    mod["res_lock"]    = double(std::sqrt(res_lock_cos_ * res_lock_cos_ + res_lock_sin_ * res_lock_sin_));
    mod["intent_err"] = intent_seen_ ? double(intent_err_norm()) : -1.0;
    mod["commit_prec"] = double(commit_prec_diag_);   // consumer check: 1.0 = lever off
    mod["intent_msgs"] = double(intent_msgs_);   // 0 with intent_topic set = publisher never fired
    mod["commit_boost"] = double(commit_boost_);
    mod["heading_trim"] = double(heading_trim_);   // consumer check for the I term
    mod["goal_bearing_msgs"] = double(gb_msgs_);
    mod["goal_bearing_err"]  = gb_seen_ ? double(std::atan2(gb_x_, gb_y_) * 0.318309886f) : 0.0;
    mod["speed_msgs"] = double(speed_msgs_);      // 0 with speed_topic set = publisher never fired
    mod["speed_cmd"]  = speed_seen_ ? double(speed_cmd_) : 1.0;
    mod["couple_w_spr"]  = cw_n_ ? cw_spr_acc_ / double(cw_n_) : 0.0;
    mod["couple_w_mean"] = cw_n_ ? 1.0 : 0.0;   // 0 = never evaluated (k=0, or coupling off)
    // ★ INTRA-LEG COORDINATION (2026-08-03).  The operator observed, for the first time,
    // hip2 and knee working TOGETHER to lift the chassis — where the hand-built reflexes
    // only ever drove one or the other.  Those two joints share foot-height authority
    // (measured corr(foot_y, joint) ~ 0.27 each; the Cruse v2 rule had to be TOLD to drive
    // both because either alone is too weak).  This is the sign-agreement of their COMMANDS,
    // pooled over legs: 1.0 = always pushing the same way, 0.5 = chance, 0 = always opposed.
    mod["hip2_knee_agree"] = hk_agree_n_ ? double(hk_agree_) / double(hk_agree_n_) : 0.0;
    // L-1b OBJECTIVE SOCKET — mirrored from diag_snapshot() 2026-08-02.  It existed in
    // diag ONLY, which is the documented trap: the body's stdout reads
    // get_module_metrics() fed from THIS dict, so the socket read 0.0 in every headless
    // run and "the objective is driving" was never verifiable from a seedavg arm.
    // This is the §3.2 rule-5 consumer check for any objective-vs-additive experiment.
    {
        bool on = false; float wsum = 0.0f; int oc = 0;
        for (int i = 0; i < n_legs_ && i < int(obj_seen_.size()); ++i)
            if (obj_seen_[i] && obj_weight_[i] > 0.0f) { on = true; wsum += obj_weight_[i]; ++oc; }
        mod["obj_active"] = on;
        mod["obj_weight"] = oc ? wsum / float(oc) : 0.0f;
        mod["obj_legs"]   = oc;
    }
    mod["swing_tuck_frac"] = swing_tuck_frac_;
    mod["leg_phase_on"]           = !leg_phase_topics_.empty() && ext_all_seen();
    mod["leg_phase_stroke_ticks"] = ext_stroke_ticks_;
    mod["leg_phase_swing_ticks"]  = ext_swing_ticks_;
    mod["leg_phase_lift_mean"]    = ext_lift_n_ ? float(ext_lift_acc_ / double(ext_lift_n_)) : 0.0f;
    mod["level_ticks"]            = level_ticks_;
    mod["level_err_mean"]         = level_ticks_ ? float(level_acc_ / double(level_ticks_)) : 0.0f;
    mod["stroke_level_mean"]      = float(stroke_level_ema_);
    mod["swingload_gate_mean"]    = float(swingload_ema_);
    mod["wshift_a"]               = wshift_a_;
    mod["wshift_u"]               = float(wshift_u_ema_);
    mod["reach_e"]                = reach_e_;
    mod["conf_eff"]               = conf_eff_;
    mod["conf_eff_mean"]          = float(conf_eff_ema_);
    mod["selfcol_cap_frac"]       = selfcol_n_ > 0.0 ? float(selfcol_capped_ / selfcol_n_) : 0.0f;
    mod["tuck_learned"]           = tuck_learned_;
    mod["swing_mult"]             = swing_mult_;
    mod["press_a"] = press_a_;
    mod["press_b"] = press_b_;
    mod["press_c"] = press_c_;
    mod["press_def"] = press_def_;
    mod["press_cap"] = press_cap_;
    mod["stance_depth_u"] = stance_depth_u_;
    mod["track_ratio"]            = trk_ratio_;
    mod["swing_touch_frac"]       = swing_mid_n_ > 0.0 ? float(swing_touch_n_ / swing_mid_n_) : 0.0f;
    mod["belly_ema"]              = belly_ema_;
    mod["tuck_learn_frac"]        = tuck_ticks_ > 0.0 ? float(tuck_learn_ticks_ / tuck_ticks_) : 0.0f;
    mod["reach_n"]                = reach_n_;
    mod["stuck_score"]            = stuck_score_;
    mod["stuck_gate_in"]          = stuck_gate_in_;
    mod["current_a"]              = current_a_;
    mod["current_ema"]            = current_ema_;
    mod["level_off"]              = level_off_;
    mod["sc_off"]                 = sc_off_;
    mod["corner_err"]             = corner_err_;
    mod["lift_scale"]             = lift_scale_;
    mod["clear_ema"]              = clear_ema_;
    mod["foot_y_cmd"]             = foot_y_;
    mod["sag"]                    = sag_ema_;
    mod["tilt_p_ref"]             = tilt_p_ref_;
    mod["tilt_pitch"]             = tilt_pitch_;
    mod["tilt_roll"]              = tilt_roll_;
    mod["tibia_off_mean"]  = ga_tib_n_ ? (ga_tib_acc_ / double(ga_tib_n_)) : 0.0;
    // ---- 2026-08-02 Phase-0 instruments (report-only; see
    //      docs/reports/playful_machine_source_analysis.md §4) --------------------
    // (F1) SATURATION.  How much of the assembled command the body never sees
    // (`clip_duty`, per motor index, pooled over legs), and how much of what is sent
    // originates in the HK branch rather than the additive scaffolds (`hk_share`).
    {
        const int mdim = motor_dim_;
        std::vector<double> duty(mdim, 0.0), pmag(mdim, 0.0), pmax(mdim, 0.0), hkm(mdim, 0.0);
        double duty_mean = 0.0, hk_sum = 0.0, pre_sum = 0.0;
        if (sat_n_ > 0.0 && int(sat_clip_hits_.size()) == mdim) {
            for (int j = 0; j < mdim; ++j) {
                duty[j] = sat_clip_hits_[j] / sat_n_;
                pmag[j] = sat_pre_abs_[j]   / sat_n_;
                pmax[j] = sat_pre_max_[j];
                hkm[j]  = sat_hk_abs_[j]    / sat_n_;
                duty_mean += duty[j];
                hk_sum    += sat_hk_abs_[j];
                pre_sum   += sat_pre_abs_[j];
            }
            duty_mean /= double(mdim);
        }
        mod["clip_duty_j"] = duty;  mod["clip_duty"] = duty_mean;
        {   // per-leg hip1: LEFT legs are 0,2 and RIGHT are 1,3 (the `side` pattern), so a
            // rectified turn shows as one side's clip duty pinned while the other's falls.
            // ⚠ sat_n_ counts LEG-ticks (it is incremented inside the per-leg loop), while
            // these accumulate once per leg — so the per-leg divisor is sat_n_/n_legs_.
            // Using sat_n_ directly made every figure exactly 4x too small; caught by
            // cross-checking the mean against the pooled clip_h1/pre_h1.
            std::vector<double> cl(n_legs_, 0.0), pl(n_legs_, 0.0);
            const double per_leg_n = (n_legs_ > 0) ? sat_n_ / double(n_legs_) : 0.0;
            for (int i = 0; i < n_legs_ && per_leg_n > 0.0; ++i) {
                cl[i] = sat_clip_leg_[i] / per_leg_n;
                pl[i] = sat_pre_leg_[i]  / per_leg_n;
            }
            mod["clip_h1_leg"] = cl;
            mod["pre_h1_leg"]  = pl;
        }
        mod["pre_mag_j"]   = pmag;  mod["pre_max_j"] = pmax;
        mod["hk_mag_j"]    = hkm;   mod["hk_share"]  = pre_sum > 1e-9 ? hk_sum / pre_sum : 0.0;
    }
    {   // Per-leg controller size (2026-10-27, instrument only): on the robot one leg at a time went into saturated
        // chatter after minutes; |C| (Frobenius) and |h| say whether that leg's own controller grew first.
        std::vector<double> cn(n_legs_, 0.0), hn(n_legs_, 0.0);
        for (int i = 0; i < n_legs_ && i < int(legs_.size()); ++i) {
            if (!legs_[size_t(i)].initialized) continue;
            cn[size_t(i)] = legs_[size_t(i)].C.size() ? double(legs_[size_t(i)].C.norm()) : 0.0;
            hn[size_t(i)] = legs_[size_t(i)].h.size() ? double(legs_[size_t(i)].h.norm()) : 0.0;
        }
        mod["hk_cnorm"] = cn; mod["hk_hnorm"] = hn;
    }
    // (F2) ECHO CHANNEL.  The per-joint state is [pos, last_action, delta], so state
    // index 3j+1 IS the command just issued — a channel the self-model can predict
    // exactly and the controller can drive perfectly, i.e. one on which the
    // homeokinetic objective can be satisfied without moving the body.  `echo_a_gain`
    // is the mean self-model gain on that channel (→1 means latched); `c_mass_*` is
    // where the controller's weight actually sits.
    {
        double a_echo = 0.0; int a_n = 0;
        double cm_pos = 0.0, cm_act = 0.0, cm_del = 0.0;
        for (int i = 0; i < n_legs_ && i < int(legs_.size()); ++i) {
            Leg const& LL = legs_[i];
            if (!LL.initialized || LL.n < 3 * motor_dim_) continue;
            for (int j = 0; j < motor_dim_; ++j) {
                a_echo += double(LL.A(3 * j + 1, j)); ++a_n;
                for (int r = 0; r < motor_dim_; ++r) {
                    cm_pos += std::fabs(double(LL.C(r, 3 * j    )));
                    cm_act += std::fabs(double(LL.C(r, 3 * j + 1)));
                    cm_del += std::fabs(double(LL.C(r, 3 * j + 2)));
                }
            }
        }
        const double cm = cm_pos + cm_act + cm_del;
        mod["echo_a_gain"] = a_n ? a_echo / double(a_n) : 0.0;
        mod["c_mass_pos"]  = cm > 1e-12 ? cm_pos / cm : 0.0;
        mod["c_mass_act"]  = cm > 1e-12 ? cm_act / cm : 0.0;
        mod["c_mass_del"]  = cm > 1e-12 ? cm_del / cm : 0.0;
    }
    mod["ga_tib_acc"] = ga_tib_acc_;  mod["ga_tib_n"] = ga_tib_n_;
    {
        const double ap = ga_yaw_allplant_n_ ? ga_yaw_allplant_ / double(ga_yaw_allplant_n_) : 0.0;
        const double sw = ga_yaw_anyswing_n_ ? ga_yaw_anyswing_ / double(ga_yaw_anyswing_n_) : 0.0;
        mod["yaw_allplant"] = ap; mod["yaw_anyswing"] = sw; mod["yaw_swing_excess"] = sw - ap;
        std::vector<double> per(ga_yaw_leg_.size(), 0.0);
        for (size_t k = 0; k < per.size(); ++k)
            per[k] = ga_yaw_leg_n_[k] ? ga_yaw_leg_[k] / double(ga_yaw_leg_n_[k]) : 0.0;
        mod["yaw_per_leg"] = per;
        const double apd = ga_yawd_allplant_n_ ? ga_yawd_allplant_ / double(ga_yawd_allplant_n_) : 0.0;
        const double swd = ga_yawd_anyswing_n_ ? ga_yawd_anyswing_ / double(ga_yawd_anyswing_n_) : 0.0;
        mod["yawd_allplant"] = apd; mod["yawd_anyswing"] = swd;
        mod["yawd_swing_excess"] = swd - apd;
        std::vector<double> perd(ga_yawd_leg_.size(), 0.0);
        for (size_t k = 0; k < perd.size(); ++k)
            perd[k] = ga_yawd_leg_n_[k] ? ga_yawd_leg_[k] / double(ga_yawd_leg_n_[k]) : 0.0;
        mod["yawd_per_leg"] = perd;
    }
    mod["ga_yawd_leg"] = ga_yawd_leg_;  mod["ga_yawd_leg_n"] = ga_yawd_leg_n_;
    mod["ga_yawd_allplant"] = ga_yawd_allplant_; mod["ga_yawd_allplant_n"] = ga_yawd_allplant_n_;
    mod["ga_yawd_anyswing"] = ga_yawd_anyswing_; mod["ga_yawd_anyswing_n"] = ga_yawd_anyswing_n_;
    mod["stroke_gate_mean"]   = stroke_gate_mean_;
    mod["stroke_gate_spread"] = stroke_gate_spread_;
    mod["stroke_load_ema"]    = stroke_load_ema_;
    // wb_steps: the whole-body babble counter (2026-09-29) -- a restored brain must not babble again
    nlohmann::json persist;
#define MEPM_PUT(f) persist[#f] = persist_io::put(f);
    MEPM_PERSIST_FIELDS(MEPM_PUT)
#undef MEPM_PUT
    nlohmann::json plegs = nlohmann::json::array();
    for (auto const& L : legs_) {
        nlohmann::json pl;
#define MEPM_PUT_LEG(f) pl[#f] = persist_io::put(L.f);
        MEPM_LEG_PERSIST_FIELDS(MEPM_PUT_LEG)
#undef MEPM_PUT_LEG
        plegs.push_back(std::move(pl));
    }
    persist["legs"] = std::move(plegs);
    return nlohmann::json{{"version", 2}, {"legs", legs}, {"module", mod}, {"wb_steps", wb_steps_},
                          {"persist", std::move(persist)}};
}

// The high-rate payload (xaq_voice at up to 60 Hz).  Every field is an already-computed
// member or a fold over the four legs, so this stays O(1) against diag_snapshot()'s ~160
// keys.  These are chosen to span the body's independent axes rather than to be a subset
// of the widget's fields: the self-model's own error (motor_tle), how well the legs agree
// (gait_coherence / couple_R / step_lock), what the body is actually doing (fwd_v,
// yaw_rate_ema, upright), how well it is doing what it meant to (intent_err, commit_prec),
// the learned body rhythm (res_freq, res_lock), and the neuromodulators (boredom, interest,
// hunger, explore_mult).  A sonification wants axes that move independently; a heatmap
// wants completeness.
nlohmann::json MotorEPMv2::diag_lite() const {
    return {
        {"motor_tle",      tle_ema_mean()},                 // forward-model surprise: the error signal
        {"gait_coherence", gait_coherence()},               // Kuramoto phase-lock ∈[0,1]
        {"couple_R",       couple_R_diag_},                 // 1 = legs phase-locked, 0 = incoherent
        {"step_lock",      step_lock_frac_},                // frac of legs with a locked step clock
        {"upright",        upright_},                       // ~basis.y.y; drives the homeostat gate
        {"fwd_v",          fwd_v_},                         // chassis forward velocity
        {"yaw_rate_ema",   yaw_rate_ema_},                  // the heading-hold's error signal
        {"chassis_h",      chassis_h_},                     // 1 = target height, ~0 = belly on the ground
        {"intent_err",     intent_seen_ ? intent_err_norm() : -1.0f},   // -1 = no intent this tick
        {"commit_prec",    commit_prec_diag_},
        {"explore_mult",   explore_mult_diag_},
        {"res_freq",       res_w_},                         // learned fwd_v frequency, rad/tick
        {"res_lock",       std::sqrt(res_lock_cos_ * res_lock_cos_ + res_lock_sin_ * res_lock_sin_)},
        {"boredom",        boredom_},                       // sensorimotor predictability
        {"interest",       interest_},                      // curiosity drive
        {"hunger",         hunger_},                        // 0 sated → 1 starving
        {"spIso",          state_prior_isolate_kept_},       // W5 lesion: columns C keeps; -1 = off
        {"spStep",         state_prior_step_norm_},          // W5 (b): |the model-implied step|; -1 = off
    };
}

// Live viz (xaq_inspector MotorEPM widget): the homeokinetic self-model's health
// (motor-TLE = forward-model surprise, the one working predictive loop), the
// cognitive drive channels the brain injects (cog_steer differential, cog_thrust
// common-mode), the body's resulting forward velocity, the curiosity/hunger
// neuromodulators, and the leg-0 forward self-model A (motor→sensor) so the widget
// can draw a heatmap of what the body has learned to predict about its own motion.
nlohmann::json MotorEPMv2::diag_snapshot() const {
    nlohmann::json j;
    j["n_legs"]      = n_legs_;
    j["motor_dim"]   = motor_dim_;
    j["motor_tle"]   = tle_ema_mean();          // mean forward-model prediction error (self-model health)
    j["loop_gain"]   = gain_ema_mean();
    // Gate 0 (L-1a) reset-masked gait instruments:
    // Phase-0 instruments — mirrored from snapshot_state()'s `mod` dict so the live
    // inspector and the headless harness read the SAME numbers (§4 of the PM analysis).
    {
        const int mdim = motor_dim_;
        double duty_mean = 0.0, hk_sum = 0.0, pre_sum = 0.0;
        std::vector<double> duty(mdim, 0.0);
        if (sat_n_ > 0.0 && int(sat_clip_hits_.size()) == mdim) {
            for (int k = 0; k < mdim; ++k) {
                duty[k]    = sat_clip_hits_[k] / sat_n_;
                duty_mean += duty[k];
                hk_sum    += sat_hk_abs_[k];
                pre_sum   += sat_pre_abs_[k];
            }
            duty_mean /= double(mdim);
        }
        j["clip_duty_j"] = duty;
        j["clip_duty"]   = duty_mean;
        j["hk_share"]    = pre_sum > 1e-9 ? hk_sum / pre_sum : 0.0;
        {   // per-leg controller size (see the full diag); brain_diag reads THIS snapshot
            std::vector<double> cn(n_legs_, 0.0), hn(n_legs_, 0.0);
            for (int i = 0; i < n_legs_ && i < int(legs_.size()); ++i) {
                if (!legs_[size_t(i)].initialized) continue;
                cn[size_t(i)] = legs_[size_t(i)].C.size() ? double(legs_[size_t(i)].C.norm()) : 0.0;
                hn[size_t(i)] = legs_[size_t(i)].h.size() ? double(legs_[size_t(i)].h.norm()) : 0.0;
            }
            j["hk_cnorm"] = cn; j["hk_hnorm"] = hn;
        }
    }
    j["gait_coherence"]    = gait_coherence();  // Kuramoto phase-lock ∈[0,1]; rises as legs lock to the gait
    j["coupling_eff"]      = coupling_eff_;      // Gate 2: live (faded) coupling strength
    j["rhythm_scale"]      = rhythm_scale_;      // Gate 2: live (faded) rhythm-scaffold scale
    j["reset_count"]       = reset_count_;       // cumulative fall/teleport disruptions
    j["ticks_since_reset"] = ticks_since_reset_; // for reset-masking the coherence/TLE trend
    j["reset_rate"]        = reset_rate_ema_;    // Gate 0 signal: FALLS as the upright prior holds
    // L-1b objective socket (§1.1) — is an external posture objective driving the controller?
    {
        bool on = false; float wsum = 0.0f; int oc = 0;
        for (int i = 0; i < n_legs_ && i < int(obj_seen_.size()); ++i)
            if (obj_seen_[i] && obj_weight_[i] > 0.0f) { on = true; wsum += obj_weight_[i]; ++oc; }
        j["obj_active"] = on;
        j["obj_weight"] = oc ? wsum / float(oc) : 0.0f;
    }
    // L-1b velocity objective — is the phase-indexed velocity target (propulsive push) driving?
    {
        bool on = false; float wsum = 0.0f; int oc = 0;
        for (int i = 0; i < n_legs_ && i < int(obj_vel_seen_.size()); ++i)
            if (obj_vel_seen_[i] && obj_vel_weight_[i] > 0.0f) { on = true; wsum += obj_vel_weight_[i]; ++oc; }
        j["obj_vel_active"] = on;
        j["obj_vel_weight"] = oc ? wsum / float(oc) : 0.0f;
    }
    // State-space prior (2026-08-31) — active means the gain is up AND the arrays parse;
    // a mis-sized config shows FALSE here, which is the §3.2 rule-5 read-back.
    j["state_prior_active"] = state_prior_gain_ > 0.0
                              && !state_prior_indices_.empty()
                              && state_prior_indices_.size() == state_prior_targets_.size();
    j["state_prior_err"] = state_prior_err_ema_;   // mean |x[idx] − x*| (EMA; decays when off)
    j["state_prior_w"]   = state_prior_gain_;
    j["state_prior_applied"] = state_prior_applied_;
    // for the inspector (2026-10-02): the prior's own arrays, so the state bar chart can draw each prior index's
    // nominal target and precision beside the state it pulls (gated targets move from these).  Diagnostic only.
    j["state_prior_idx"] = state_prior_indices_;
    j["state_prior_tgt"] = state_prior_targets_;
    j["state_prior_wts"] = state_prior_weights_;
    if (!state_prior_gated_by_.empty()) j["state_prior_gate"] = gate_mean_;   // the pace gate (mean over gated indices)
    j["state_prior_calm_mult"] = calm_mult_;   // 1 = full storm; falls as the prior is satisfied
    j["consolidate_c"] = consolidate_c_;       // 1 = fully consolidated (earned slow plasticity)
    j["consolidate_gate"] = state_prior_gate_ema_;  // the gate subset's own satisfaction EMA
    j["gate_err_inst"] = gate_err_inst_;            // the same subset's INSTANT error — the attitude prior's
                                                    // own "how far am I from what I expect to feel" this tick;
                                                    // the ratchet reads it (> 0.30 = chaos) and so does the
                                                    // intent boundary's step hand-off (phase 1a)
    j["reach_lw"] = reach_lw_last_;            // reach terms' effective lw (0 until consolidated)
    {
        float hrm = 0.0f;
        for (auto const& L : legs_)
            if (L.hr.size() > 0) hrm = std::max(hrm, L.hr.cwiseAbs().maxCoeff());
        j["hr_max"] = hrm;                     // mode-3 reach bias magnitude (applied as c·hr)
    }
    if (regime_c_banks_ > 0.0 && !legs_.empty()) {
        auto bc = nlohmann::json::array();     // per-regime earned permanence (leg 0)
        for (size_t bi = 0; bi < legs_[0].banks.size(); ++bi)
            bc.push_back(int(legs_[0].active_bank) == int(bi)
                         ? consolidate_c_ : legs_[0].banks[bi].cons_c);
        j["bank_cons"] = bc;
    }
    {
        double cpn = 0.0;
        for (auto const& L : legs_) if (L.Cp.size() > 0) cpn += double(L.Cp.squaredNorm());
        j["state_prior_cp_norm"] = std::sqrt(cpn);  // the prior's own controller (split mode)
    }
    // R1 regime banks — the §3.2 consumer surface: switches counted, per-bank
    // sample counts and TLEs (leg 0), and the live winner/slot.
    if (!regime_topic_.empty()) {
        j["regime_winner"]   = regime_winner_;
        j["bank_switches"]   = bank_switches_;
        if (!legs_.empty()) {
            j["active_bank"] = legs_[0].active_bank;
            nlohmann::json bs = nlohmann::json::array();
            for (auto const& b : legs_[0].banks)
                bs.push_back({{"n", b.samples}, {"tle", b.tle_ema}, {"err", b.sp_err}});
            j["banks"] = bs;
        }
    }  // indices resolved last controller tick;
                                                      // active && applied==0 → indices out of range
    // Propulsive-credit homeostat: per-leg functional forward contribution + the
    // group mean, so the L/R propulsion imbalance (the drag → spin) is observable.
    j["prop_balance_active"] = (propulsion_balance_gain_ > 0.0);
    j["prop_credit_mean"]    = prop_credit_mean_;
    j["heading_hold_active"] = (heading_hold_gain_ != 0.0);
    j["yaw_rate_ema"]        = yaw_rate_ema_;   // the heading-hold's error signal
    j["bearing_hold_active"] = (heading_bearing_hold_gain_ != 0.0);
    j["heading_bearing"]     = heading_bearing_; // the bearing-hold's error signal (rel. spawn, π-units)
    j["stuck_explore_active"] = (stuck_explore_gain_ != 0.0);
    j["fwd_progress_ema"]    = fwd_progress_ema_; // stall detector (below kStuckVelThresh ≈ stuck)
    j["stuck_boost"]         = stuck_boost_;      // current exploration amplification (0..1)
    j["commit_active"]       = (progress_commit_gain_ != 0.0);  // lever C
    j["commit_boost"]        = commit_boost_;     // 0..1 (ramps when flowing → damps explore + adds thrust)
    j["flow_active"]         = (forward_flow_gain_ != 0.0);     // lever D
    j["stance_lift_active"]  = (stance_lift_gain_ != 0.0);      // knee stance-lift (belly-up)
    // Fraction of legs the swing detector calls "swinging".  ~0.5 with no deadband
    // means it is reporting phase, not contact — compare against the body's own
    // absolute planted test before trusting any lever gated on it.
    j["swing_frac"]          = swing_frac_ema_;
    // Mean |MotorEPM's own Cruse contribution|.  EXACTLY 0 ⇒ this module's Cruse block
    // never executed, so any Cruse-looking motion is coming from somewhere else
    // (CruseCoordinator's independent rule3_weight/cruse_bias_gain, or the emergent
    // gait).  Resolves the two-Rule-3 ambiguity by measurement, not inference.
    j["cruse_bias"]          = cruse_bias_mean_;
    // Agreement between a LEGAL body-rhythm phase gate and the god's-eye swing detector.
    // ~0.5 = the phase says nothing about it; ~1.0 = the detector IS a phase gate and can
    // be replaced by one. Decides the oracle refactor BEFORE the replacement is built.
    j["phase_agree"]         = phase_agree_ema_;      // global body phase vs the oracle
    j["legphase_agree"]      = legphase_agree_ema_;   // per-leg joint phase vs the oracle
    // ---- Phase-0 gait-alignment diagnostic (all 0/NaN-free when gait_align_diag = 0).
    // stroke_td_plv is the headline: the phase-locking value of the stroke waveform at
    // TRUE touchdown.  ~0 ⇒ the foot lands at a uniformly random point in the power
    // stroke, i.e. thrust and support are separate, unlocked clocks.
    {
        auto plv = [](double c, double s, int64_t n){
            return n > 0 ? std::sqrt(c * c + s * s) / double(n) : 0.0; };
        auto ang = [](double c, double s, int64_t n){
            return n > 0 ? std::atan2(s, c) : 0.0; };
        j["gait_align_active"]  = (gait_align_diag_ > 0.0);
        j["stroke_td_plv"]      = plv(ga_td_cos_, ga_td_sin_, ga_td_n_);
        j["stroke_td_phase"]    = ang(ga_td_cos_, ga_td_sin_, ga_td_n_);
        j["stroke_td_n"]        = ga_td_n_;
        j["stroke_sd_plv"]      = plv(ga_sd_cos_, ga_sd_sin_, ga_sd_n_);   // vs the incumbent detector
        j["stroke_sd_phase"]    = ang(ga_sd_cos_, ga_sd_sin_, ga_sd_n_);
        j["stroke_sd_n"]        = ga_sd_n_;
        // Signed continuous alignment, normalized so ±1 = a perfectly locked stroke
        // (E[|sin|] = 2/π for a uniform phase, which is the scale a locked signal reaches).
        constexpr double kTwoOverPi = 0.6366197723675814;
        j["stroke_align"]       = ga_align_n_ ? (ga_align_acc_ / double(ga_align_n_)) / kTwoOverPi : 0.0;
        // The most readable form: what fraction of STANCE time is spent in the positive
        // half of the stroke waveform, vs the same over SWING.  Both ≈0.5 ⇒ no relation.
        j["stroke_pos_stance"]  = ga_stance_n_ ? ga_stance_pos_ / double(ga_stance_n_) : 0.0;
        j["stroke_pos_swing"]   = ga_swing_n_  ? ga_swing_pos_  / double(ga_swing_n_)  : 0.0;
        j["contact_duty"]       = ga_contact_n_ ? ga_contact_acc_ / double(ga_contact_n_) : 0.0;
        // Load separation.  torque_sep is threshold-free (a ratio of means); torque_agree
        // is the same self-referential test the foot-height detector uses, so it can be
        // read directly against legphase_agree.  Both at chance ⇒ no load lever is possible.
        j["torque_active"]      = have_torque_;
        j["torque_stance"]      = ga_tq_stance_n_ ? ga_tq_stance_ / double(ga_tq_stance_n_) : 0.0;
        j["torque_swing"]       = ga_tq_swing_n_  ? ga_tq_swing_  / double(ga_tq_swing_n_)  : 0.0;
        j["torque_sep"]         = (ga_tq_swing_n_ && ga_tq_stance_n_)
                                ? (ga_tq_stance_ / double(ga_tq_stance_n_))
                                  / ((ga_tq_swing_ / double(ga_tq_swing_n_)) + 1e-6) : 0.0;
        j["torque_agree"]       = ga_tq_agree_n_ ? ga_tq_agree_ / double(ga_tq_agree_n_) : 0.0;
        // The same test on hip1 ALONE — the signal a load-derived step clock
        // (stroke_phase_src=2) would actually threshold.  Scopes that source before it is
        // built: at chance, source 2 cannot work no matter how the rest is tuned.
        j["torque_agree_hip1"]  = ga_tq_h1_agree_n_ ? ga_tq_h1_agree_ / double(ga_tq_h1_agree_n_) : 0.0;
        // THE NON-TAUTOLOGICAL MECHANISM INSTRUMENT for the stroke-to-step lock: the same
        // stance/swing split on the ACHIEVED fore-aft motion rather than the commanded
        // waveform.  A working lock means mv_stance is negative (the planted foot travels
        // backward relative to the body = it is pushing) while mv_swing is positive (the
        // airborne foot is being carried forward), and their SEPARATION is the number to
        // read.  Both ≈ 0, or equal, means the leg is scrubbing whatever the command says.
        j["mv_stance"]          = ga_mv_stance_n_ ? ga_mv_stance_ / double(ga_mv_stance_n_) : 0.0;
        j["mv_swing"]           = ga_mv_swing_n_  ? ga_mv_swing_  / double(ga_mv_swing_n_)  : 0.0;
        // Per-joint separation: which servo actually reports being loaded?  hip1 does
        // fore-aft work in both phases, so a whole-leg sum can dilute a clean hip2/knee
        // signal.  This picks the input for a load-gated stroke by measurement.
        {
            std::vector<double> sep(ga_tq_j_stance_.size(), 0.0);
            for (size_t k = 0; k < sep.size(); ++k) {
                const double a = ga_tq_j_stance_n_ ? ga_tq_j_stance_[k] / double(ga_tq_j_stance_n_) : 0.0;
                const double b = ga_tq_j_swing_n_  ? ga_tq_j_swing_[k]  / double(ga_tq_j_swing_n_)  : 0.0;
                sep[k] = a / (b + 1e-9);
            }
            j["torque_sep_joint"] = sep;    // [hip1, hip2, knee]; 1.0 = that servo tells you nothing
        }
        // Cycle periods.  hip1 is the stride; knee is what the stroke's phase is read from;
        // foot is what the stance gate rides.  Three different numbers ⇒ three clocks.
        auto mean_of = [](std::vector<float> const& v){
            double s = 0.0; int n = 0;
            for (float x : v) if (x > 0.0f) { s += x; ++n; }
            return n ? s / double(n) : 0.0; };
        j["period_hip1"]        = mean_of(ga_hip1_per_);
        j["period_knee"]        = mean_of(ga_knee_per_);
        j["period_foot"]        = mean_of(ga_foot_per_);   // the INCUMBENT detector's cycle
        j["period_contact"]     = mean_of(ga_con_per_);    // the REAL step period (touch flag)
        j["period_hip1_legs"]   = ga_hip1_per_;
        j["period_knee_legs"]   = ga_knee_per_;
        j["period_foot_legs"]   = ga_foot_per_;
        j["period_contact_legs"] = ga_con_per_;
        // Footfall REGULARITY: cycle-to-cycle coefficient of variation of the true
        // inter-touchdown interval, per leg and pooled.  This is the prerequisite for ANY
        // touchdown-referenced phase: a PLL cannot lock to a rhythm whose period wanders.
        {
            std::vector<double> cv(n_legs_, 0.0);
            double pooled_cv = 0.0; int pooled_n = 0;
            for (int i = 0; i < n_legs_ && i < int(ga_con_iv_n_.size()); ++i) {
                if (ga_con_iv_n_[i] < 3) continue;
                const double n  = double(ga_con_iv_n_[i]);
                const double mu = ga_con_iv_sum_[i] / n;
                const double var = std::max(0.0, ga_con_iv_sq_[i] / n - mu * mu);
                cv[i] = (mu > 1e-9) ? std::sqrt(var) / mu : 0.0;
                pooled_cv += cv[i]; ++pooled_n;
            }
            j["stance_bout"]   = ga_st_bout_n_ ? ga_st_bout_sum_ / double(ga_st_bout_n_) : 0.0;
            j["swing_bout"]    = ga_sw_bout_n_ ? ga_sw_bout_sum_ / double(ga_sw_bout_n_) : 0.0;
            j["short_bout_frac"] = (ga_st_bout_n_ + ga_sw_bout_n_)
                ? double(ga_st_bout_short_ + ga_sw_bout_short_)
                  / double(ga_st_bout_n_ + ga_sw_bout_n_) : 0.0;
            j["step_cv_legs"] = cv;
            j["step_cv"]      = pooled_n ? pooled_cv / double(pooled_n) : 0.0;
        }
    }
    // STROKE-TO-STEP LOCK observability (CLAUDE.md §3.2 rule 5).  `step_lock` is the
    // consumer check: 0 with stroke_phase_src > 0 means the clock never locked, which on
    // this stack means contact_topic (or torque_topic) is unwired and the stroke is
    // silently still riding L.phase — i.e. the arm you think you ran did not load.
    // 2026-08-04 — mirrored from snapshot_state()'s `mod` dict so the live inspector sees
    // the same coordination + per-leg-error read the headless JSONL does.
    j["interleg_plv_win"] = interleg_plv_win();
    j["plv_win_support"]  = interleg_plv_win_support();
    j["panic_eff"]        = double(panic_) * panic_strength_;
    j["goal_bearing_msgs"] = double(gb_msgs_);
    j["goal_bearing_err"]   = gb_seen_ ? double(std::atan2(gb_x_, gb_y_) * 0.318309886f) : 0.0;
    j["speed_msgs"]         = double(speed_msgs_);
    j["speed_cmd"]          = speed_seen_ ? double(speed_cmd_) : 1.0;
    j["couple_w_spr"]     = cw_n_ ? cw_spr_acc_ / double(cw_n_) : 0.0;
    j["couple_w_mean"]    = cw_n_ ? 1.0 : 0.0;
    {
        std::vector<double> tl, al;
        tl.reserve(legs_.size()); al.reserve(legs_.size());
        for (auto const& L : legs_) {
            tl.push_back(L.initialized ? double(L.tle_ema) : -1.0);
            al.push_back(L.initialized ? double(L.amp_ema) : -1.0);
        }
        j["tle_leg"] = tl;
        j["amp_leg"] = al;
    }
    j["step_phase_src"]  = stroke_phase_src_;
    j["step_lock"]       = step_lock_frac_;      // frac of legs with a locked step clock
    j["step_period"]     = step_period_mean_;    // mean measured step period, ticks (~26-30)
    // Mean |phase error at touchdown|, radians.  0 = the clock predicts footfall exactly;
    // ~pi/2 = it is fighting the body.  The NON-tautological lock-quality read (the pull
    // is partial, so this is earned rather than imposed) — unlike td_plv, which a
    // touchdown-referenced phase satisfies by construction.
    j["step_td_err"]     = step_td_err_n_ ? step_td_err_acc_ / double(step_td_err_n_) : 0.0;
    j["step_lock_flips"] = step_lock_flips_;
    {   // per-leg phase, for the UI and for spotting one leg that never locks
        std::vector<double> sp; sp.reserve(legs_.size());
        for (auto const& L : legs_) sp.push_back(L.step_locked ? double(L.step_phase) : -1.0);
        j["step_phase_legs"] = sp;               // −1 = that leg is still on L.phase
    }
    // Footfall raster for the live inspector — shipped whole (see update_gait_raster).
    // Unrolled OLDEST-FIRST so the widget can draw it left-to-right without knowing the
    // ring's head, and truncated to what has actually been written.
    if (gait_raster_diag_ > 0.0 && int(raster_.size()) == kRasterLen) {
        const int n = int(std::min<int64_t>(raster_n_, kRasterLen));
        std::vector<int> out; out.reserve(n);
        for (int k = 0; k < n; ++k)
            out.push_back(int(raster_[(raster_head_ - n + k + 2 * kRasterLen) % kRasterLen]));
        j["gait_raster"]      = out;    // bits 0-3 contact, 4-7 stroke sign, 8-11 in_swing
        j["gait_raster_legs"] = std::min(n_legs_, 4);
    }
    // Is the coordination probe already annealed by progress→commit?  If this sits at 0
    // on flat ground then a precision gate on the same σ would be a TAUTOLOGY, and
    // CLAUDE.md §3.2 rule 1 says find that out before building it.
    // Purchase gate observability (CLAUDE.md §3.2 rule 5 — a gate that never fired has
    // already shipped here once as silent dead code).  mean 1.0 with spread EXACTLY 0
    // means the gate never ran: either the gain is 0 or torque_topic is unwired.
    j["stroke_load_active"]  = (stroke_load_gain_ != 0.0 && have_torque_);
    j["stroke_gate_mean"]    = stroke_gate_mean_;
    j["stroke_gate_spread"]  = stroke_gate_spread_;
    j["stroke_gate"]         = stroke_gate_;
    // Swing tuck: fired-or-not as a number, and the yaw disturbance it targets.
    // yaw_swing_excess is the headline — mean |yaw rate| while ANY foot is airborne minus
    // the all-four-down reference.  If folding the limb works, this falls.
    j["tibia_plumb_active"]  = (tibia_plumb_gain_ != 0.0);
    j["tibia_off_mean"]      = ga_tib_n_ ? float(ga_tib_acc_ / double(ga_tib_n_)) : 0.0f;   // mean |shank off vertical|, radians
    j["swing_tuck_active"]   = ((swing_tuck_hip2_ != 0.0 || swing_tuck_knee_ != 0.0) && have_contact_);
    j["swing_tuck_frac"]     = swing_tuck_frac_;
    j["leg_phase_on"]        = !leg_phase_topics_.empty() && ext_all_seen();
    j["leg_phase_stroke_ticks"] = ext_stroke_ticks_;
    j["leg_phase_swing_ticks"]  = ext_swing_ticks_;
    j["leg_phase_lift_mean"] = ext_lift_n_ ? float(ext_lift_acc_ / double(ext_lift_n_)) : 0.0f;
    j["level_ticks"]         = level_ticks_;
    j["level_err_mean"]      = level_ticks_ ? float(level_acc_ / double(level_ticks_)) : 0.0f;
    j["stroke_level_mean"]   = float(stroke_level_ema_);
    j["swingload_gate_mean"] = float(swingload_ema_);
    j["wshift_a"]            = wshift_a_;
    j["wshift_u"]            = float(wshift_u_ema_);
    j["reach_e"]             = reach_e_;
    j["conf_eff"]            = conf_eff_;
    // The learned stance height (7.28) in the DIAG view too: module_diag (the robot's brain_diag, picrawler-dash's TUNE
    // line) reads this, not snapshot_state; without it the robot never showed the learner (2026-10-23).
    j["tuck_learned"]        = tuck_learned_;
    j["swing_mult"]          = swing_mult_;
    j["press_a"] = press_a_;
    j["press_b"] = press_b_;
    j["press_c"] = press_c_;
    j["press_def"] = press_def_;
    j["stance_depth_u"] = stance_depth_u_; j["pose_engage"] = pose_engage_;
    j["press_cap"] = press_cap_;
    j["track_ratio"]         = trk_ratio_;
    j["swing_touch_frac"]    = swing_mid_n_ > 0.0 ? float(swing_touch_n_ / swing_mid_n_) : 0.0f;
    j["belly_ema"]           = belly_ema_;
    j["tuck_learn_frac"]     = tuck_ticks_ > 0.0 ? float(tuck_learn_ticks_ / tuck_ticks_) : 0.0f;
    j["reach_n"]             = reach_n_;
    j["stuck_score"]         = stuck_score_;
    j["stuck_gate_in"]       = stuck_gate_in_;
    j["current_a"]           = current_a_;
    j["current_ema"]         = current_ema_;
    j["level_off"]           = level_off_;
    j["sc_off"]              = sc_off_;
    j["corner_err"]          = corner_err_;
    j["lift_scale"]          = lift_scale_;
    j["clear_ema"]           = clear_ema_;
    j["foot_y_cmd"]          = foot_y_;
    j["sag"]                 = sag_ema_;
    j["tilt_p_ref"]          = tilt_p_ref_;
    j["tilt_r_ref"]          = tilt_r_ref_;
    j["tilt_pitch"]          = tilt_pitch_;
    j["tilt_roll"]           = tilt_roll_;
    {
        const double ap = ga_yaw_allplant_n_ ? ga_yaw_allplant_ / double(ga_yaw_allplant_n_) : 0.0;
        const double sw = ga_yaw_anyswing_n_ ? ga_yaw_anyswing_ / double(ga_yaw_anyswing_n_) : 0.0;
        j["yaw_allplant"]      = ap;
        j["yaw_anyswing"]      = sw;
        j["yaw_swing_excess"]  = sw - ap;
        std::vector<double> per(ga_yaw_leg_.size(), 0.0);
        for (size_t k = 0; k < per.size(); ++k)
            per[k] = ga_yaw_leg_n_[k] ? ga_yaw_leg_[k] / double(ga_yaw_leg_n_[k]) : 0.0;
        j["yaw_per_leg"]       = per;   // [FL,FR,RL,RR] — which limb spins the body most
        // The impulse split — this is the one that can see a swing reaction torque.
        const double apd = ga_yawd_allplant_n_ ? ga_yawd_allplant_ / double(ga_yawd_allplant_n_) : 0.0;
        const double swd = ga_yawd_anyswing_n_ ? ga_yawd_anyswing_ / double(ga_yawd_anyswing_n_) : 0.0;
        j["yawd_allplant"]     = apd;
        j["yawd_anyswing"]     = swd;
        j["yawd_swing_excess"] = swd - apd;
        std::vector<double> perd(ga_yawd_leg_.size(), 0.0);
        for (size_t k = 0; k < perd.size(); ++k)
            perd[k] = ga_yawd_leg_n_[k] ? ga_yawd_leg_[k] / double(ga_yawd_leg_n_[k]) : 0.0;
        j["yawd_per_leg"]      = perd;
    }
    // 2026-08-05 — the commit loop, streamed so the inspector can PLOT it.  The operator
    // is tuning commit_prec_gain by eye and needs to see the three quantities that make up
    // the loop, not just its behavioural residue: what the body's own prediction quality is
    // doing (commit_prec), how far commit has ramped (commit_boost), and the exploration
    // noise it gates (explore_mult).  commit_prec == 1.0 exactly means the lever is OFF.
    // 2026-08-05 — the commit chain END TO END, because the operator is reading these
    // against each other and fwd_progress_ema was the one link that was INVISIBLE despite
    // being the INPUT to all of it: commit_ticks gates on it, and intent error is measured
    // from it.  A chain you can only see the output of cannot be diagnosed.
    j["fwd_progress_ema"]    = fwd_progress_ema_;
    // Report the SPREAD-NORMALIZED error the controller actually descends, not the raw
    // one -- reading a different quantity than the mechanism uses is how the yaw-dominance
    // defect stayed invisible.  Raw terms are broken out so the mix stays auditable.
    j["intent_err"]          = intent_seen_ ? intent_err_norm() : -1.0f;
    j["intent_err_fwd"]      = intent_seen_ ? std::fabs(fwd_progress_ema_ - intent_v_) : -1.0f;
    j["intent_err_yaw"]      = intent_seen_ ? std::fabs(yaw_rate_ema_ - intent_w_)     : -1.0f;
    j["intent_err_scale"]    = err_run_ema_;
    j["couple_R"]            = couple_R_diag_;      // 1 = legs phase-locked, 0 = incoherent
    j["phase_freq"]          = phase_freq_diag_;    // rad/tick advance of L.phase
    j["phase_retro"]         = phase_retro_diag_;   // fraction of ticks running BACKWARDS
    j["res_freq"]            = res_w_;              // learned fwd_v frequency, rad/tick
    j["res_period"]          = res_w_ > 1e-4f ? (2.0 * M_PI / double(res_w_)) : -1.0;
    j["res_amp"]             = res_amp_ema_;
    j["res_lock"]            = std::sqrt(res_lock_cos_ * res_lock_cos_
                                       + res_lock_sin_ * res_lock_sin_);
    j["lookahead_dev"]       = la_dev_ema_;   // ||x_eff - x||: consumer check
    j["rhythm_dev"]          = rhythm_dev_diag_;
    j["rhythm_spread"]       = rhythm_spread_ema_;
    j["commit_prec"]         = commit_prec_diag_;
    j["commit_boost"]        = commit_boost_;
    j["explore_mult"]        = explore_mult_diag_;
    j["support_bin"]         = support_bin_diag_;
    j["support_value"]       = support_value_diag_;
    j["support_mult"]        = support_mult_diag_;
    // Raw |dx|/|du| — the numerator of the actuator-search criterion value =
    // responsiveness/(motor_tle+ε).  In the BODY log (not only the inspector diag) so a
    // seedavg arm can score itself on the criterion; an unparsed metric is invisible.
    j["support_resp"]        = support_resp_diag_;
    j["sr_duty"] = sr_stance_ticks_ ? double(sr_release_ticks_) / double(sr_stance_ticks_) : 0.0;
    j["gait_phase"]          = gait_phase_;        // has the imposed trot [0,π,π,0] drifted?
    j["coord_best_phase"]    = coord_best_phase_;  // the stored winner it reverts to
    // The coordination search, made observable: which fitness is ranking probes, and the
    // incumbent's score.  Without these, "is the phase search locked onto something" is
    // unanswerable — and this search stores a winner, so it CAN lock in.
    j["coord_fitness_mode"]  = coord_fitness_mode_;
    j["coord_best_fitness"]  = coord_best_fitness_;
    j["coord_activity"]      = amp_ema_mean();   // the anti-freeze factor of mode 1
    j["upright"]             = upright_;         // ~basis.y.y; drives the homeostat gate
    j["homeo_leak_eff"]      = homeo_leak_eff_;  // forgetting rate actually applied
    j["homeo_gated"]         = (homeo_upright_gate_ > 0.0 && upright_ < float(homeo_upright_gate_));
    j["flow_quality"]        = flow_quality_diag_; // magnitude·predictability (drives the flow stroke amp)
    {
        std::vector<float> pc(n_legs_, 0.0f);
        for (int i = 0; i < n_legs_ && i < int(legs_.size()); ++i) pc[i] = legs_[i].prop_credit;
        j["prop_credit"] = pc;
    }
    // Effective per-joint postural gains actually applied this tick (postural_gain ×
    // profile).  Makes the array-vs-scalar interaction observable so a knob-turn can
    // never silently be a no-op.
    {
        const bool pjg = int(postural_gain_joints_.size()) == motor_dim_;
        std::vector<float> eff(motor_dim_);
        for (int jj = 0; jj < motor_dim_; ++jj)
            eff[jj] = float(postural_gain_) * (pjg ? float(postural_gain_joints_[jj]) : 1.0f);
        j["postural_eff"] = eff;
    }
    j["out_mag"]     = outmag_ema_mean();
    j["cog_steer"]   = cog_steer_;              // brain → differential (turn)
    j["cog_steer_msgs"] = cog_steer_msgs_;
    j["cog_thrust"]  = cog_thrust_;             // brain → common-mode (fwd/reverse)
    j["cog_thrust_msgs"] = cog_thrust_msgs_;
    j["fwd_v"]       = fwd_v_;                   // chassis forward velocity (controllability)
    j["chassis_h"]     = chassis_h_;             // chassis height norm (1=target, ~0=on the ground/collision)
    j["chassis_h_ema"] = chassis_h_ema_;         // smoothed chassis height
    j["chassis_h_max"] = chassis_h_max_;         // self-discovered height ceiling
    j["height_bias"]   = height_bias_;           // integrated lift bias (hip2)
    j["height_k_eff"]  = height_k_eff_;          // adapted setpoint fraction (belly-grounding)
    j["height_rest_frac"] = height_rest_frac_;   // height-defense fade: 1 at rest → 0 while moving fwd
    j["plan_pull"] = plan_pull_ema_;             // lever (b): mean w·|x−x*| of the plan pull (EMA)
    j["plan_w"]    = plan_w_mean_;               // lever (b): mean effective plan weight
    j["plan_fade"] = plan_fade_;                 // bench: reflex↔plan crossfade position
    { float s = 0.0f; int c = 0; for (auto const& L : legs_) if (L.initialized) { s += L.Cphi.norm(); ++c; }
      j["embed_norm"] = c ? s / float(c) : 0.0f; }   // mean ‖Cphi‖ — how much POSTURE phase-conditioning HK has learned
    { float s = 0.0f; int c = 0; for (auto const& L : legs_) if (L.initialized) { s += L.Cvel.norm(); ++c; }
      j["vel_embed_norm"] = c ? s / float(c) : 0.0f; }   // mean ‖Cvel‖ — how much VELOCITY feed-forward (propulsive pump) HK has learned
    j["lateral_v"]   = lateral_v_;
    j["boredom"]     = boredom_;                 // sensorimotor predictability (Playful Machine)
    j["boredom_streak"] = boredom_streak_;
    j["interest"]    = interest_;                // curiosity drive
    j["hunger"]      = hunger_;                  // 0 sated → 1 starving
    j["tc_x"]        = tc_x_;                    // food bearing the state SHOULD encode (lateral)
    j["tc_y"]        = tc_y_;                    // food bearing forward
    // Per-leg motor-TLE so a multi-leg body (picrawler) shows asymmetry; for the
    // cell this is a single flagella controller.
    nlohmann::json leg_tle = nlohmann::json::array();
    for (auto const& L : legs_) leg_tle.push_back(L.tle_ema);
    j["leg_tle"] = leg_tle;
    // Leg-0 forward self-model A (n×m, motor→sensor) for the heatmap, plus the last
    // motor command it conditioned on.  Empty until the leg lazily inits.
    if (!legs_.empty() && legs_[0].initialized) {
        Leg const& L = legs_[0];
        j["rows_A"] = int(L.A.rows());
        j["cols_A"] = int(L.A.cols());
        j["A"]      = std::vector<float>(L.A.data(), L.A.data() + L.A.size());
        j["prev_y"] = std::vector<float>(L.prev_y.data(), L.prev_y.data() + L.prev_y.size());
        // GNG-shaped payload so the EPM's PCA-scatter widget renders the self-model
        // geometrically: the trail = actual sensor observations x (the body's real
        // proprioceptive trajectory), and the one overlaid "node" = the model's
        // 1-step PREDICTION x̂ = A·prev_y + b for the current sensor.  The gap
        // between the latest-x cross and the prediction node IS the motor-TLE,
        // shown in the space the self-model actually lives in.  A frozen loop
        // collapses the trail to a point; a lively limit cycle traces a loop.
        nlohmann::json gng;
        if (L.x.size() > 0) {
            gng["last_x"] = std::vector<float>(L.x.data(), L.x.data() + L.x.size());
            if (L.A.cols() == L.prev_y.size() && L.A.rows() == L.b.size()) {
                Eigen::VectorXf xhat = L.A * L.prev_y + L.b;   // self-model prediction
                nlohmann::json node;
                node["id"]        = 0;
                node["prototype"] = std::vector<float>(xhat.data(), xhat.data() + xhat.size());
                node["health"]    = 1.0f / (1.0f + L.tle_ema);  // green = accurate model
                node["visits"]    = 1;
                gng["nodes"] = nlohmann::json::array({node});
            } else {
                gng["nodes"] = nlohmann::json::array();
            }
            gng["edges"] = nlohmann::json::array();
            gng["step"]  = int(L.steps_seen);
            j["gng"] = std::move(gng);
        }
    } else {
        j["rows_A"] = 0;
        j["cols_A"] = 0;
        j["A"]      = std::vector<float>{};
        j["prev_y"] = std::vector<float>{};
    }
    return j;
}

void MotorEPMv2::restore_state(nlohmann::json const& s) {
    if (s.is_null() || s.empty()) return;
    int version = s.value("version", 0);
    if (version != 1 && version != 2)
        throw std::runtime_error("MotorEPMv2::restore_state: unknown version " + std::to_string(version));
    auto const& legs = s.at("legs");
    wb_steps_ = s.value("wb_steps", int64_t(0));
    legs_.assign(n_legs_, Leg{});
    int m = motor_dim_;
    for (int leg = 0; leg < n_legs_ && leg < int(legs.size()); ++leg) {
        auto const& lj = legs[leg];
        Leg& L = legs_[leg];
        L.initialized = lj.value("initialized", false);
        if (!L.initialized) continue;
        L.n          = lj.value("n", 0);
        L.have_prev  = lj.value("have_prev", false);
        L.steps_seen = lj.value("steps_seen", int64_t(0));
        L.tle_ema    = lj.value("tle_ema", 0.0f);
        L.gain_ema   = lj.value("gain_ema", 1.0f);
        L.outmag_ema = lj.value("outmag_ema", 0.0f);
        L.sat_ema    = lj.value("sat_ema", 0.0f);
        L.knee_ema   = lj.value("knee_ema", 0.0f);
        L.amp_ema    = lj.value("amp_ema", 0.0f);
        L.amp_gain   = lj.value("amp_gain", 1.0f);
        L.hip1_dc    = lj.value("hip1_dc", 0.0f);
        L.prop_credit = lj.value("prop_credit", 0.0f);
        // Stroke-to-step lock (absent in older snapshots → the Leg{} defaults, i.e. the
        // clock re-locks from the next two touchdowns and the stroke uses L.phase until
        // then, which is the same safe fallback a cold start takes).
        L.step_phase   = lj.value("step_phase",   0.0f);
        L.step_per_ema = lj.value("step_per_ema", 0.0f);
        L.step_omega   = lj.value("step_omega",   0.0f);
        L.last_td_tick = lj.value("last_td_tick", int64_t(-1));
        L.td_count     = lj.value("td_count",     int32_t(0));
        L.td_run       = lj.value("td_run",       int32_t(0));
        L.td_cand_tick = lj.value("td_cand_tick", int64_t(-1));
        L.td_contact   = lj.value("td_contact",   true);
        L.step_locked  = lj.value("step_locked",  false);
        if (lj.contains("babble_rng")) {
            std::istringstream is(lj["babble_rng"].get<std::string>()); is >> L.babble_rng;
        }
        L.rest_captured = lj.value("rest_captured", false);
        if (L.rest_captured && lj.contains("rest_pos")) {
            auto rp = lj["rest_pos"].get<std::vector<float>>();
            L.rest_pos = Eigen::VectorXf(rp.size());
            std::copy(rp.begin(), rp.end(), L.rest_pos.data());
        }
        int n = L.n;
        auto vecf = [](nlohmann::json const& j){ return j.get<std::vector<float>>(); };
        auto toM  = [&](std::vector<float> const& v, int r, int c){
            Eigen::MatrixXf M(r, c); std::copy(v.begin(), v.end(), M.data()); return M; };
        L.A = toM(vecf(lj.at("A")), n, m);
        L.C = toM(vecf(lj.at("C")), m, n);
        L.Cvel = Eigen::MatrixXf::Zero(m, 2);   // ensure valid (m,2) dims even for snapshots without a velocity map
        if (lj.contains("Cphi")) L.Cphi = toM(vecf(lj.at("Cphi")), m, 2);   // legacy snapshots → keep zero-init
        if (lj.contains("Cvel")) L.Cvel = toM(vecf(lj.at("Cvel")), m, 2);   // legacy snapshots → keep zero-init
        if (lj.contains("Bx"))   L.Bx   = toM(vecf(lj.at("Bx")), n, n);     // absent = state model off
        if (lj.contains("Cp"))   L.Cp   = toM(vecf(lj.at("Cp")), m, n);     // absent = split off
        if (lj.contains("banks")) {                                          // R1 regime banks
            L.banks.clear();
            for (auto const& bj : lj["banks"]) {
                Leg::ModelBank bk;
                bk.samples = bj.value("n", int64_t(0));
                bk.tle_ema = bj.value("tle", 0.0f);
                bk.sp_err  = bj.value("err", -1.0f);
                if (bj.contains("A")) {
                    bk.A  = toM(vecf(bj.at("A")), n, m);
                    bk.Bx = bj.contains("Bx") && !bj["Bx"].empty() ? toM(vecf(bj.at("Bx")), n, n) : Eigen::MatrixXf();
                    bk.b  = toM(vecf(bj.at("b")), n, 1);
                }
                if (bj.contains("C")) {                // R3 controller banks
                    bk.C = toM(vecf(bj.at("C")), m, n);
                    bk.h = toM(vecf(bj.at("h")), m, 1);
                    if (bj.contains("hr")) bk.hr = toM(vecf(bj.at("hr")), m, 1);
                }
                bk.cons_c   = bj.value("cons_c", 0.0f);
                bk.gate_ema = bj.value("gate_ema", 0.0f);
                L.banks.push_back(std::move(bk));
            }
            L.active_bank = lj.value("active_bank", -1);
        }
        L.b = toM(vecf(lj.at("b")), n, 1);
        L.h = toM(vecf(lj.at("h")), m, 1);
        L.hr = lj.contains("hr") ? toM(vecf(lj.at("hr")), m, 1)
                                 : Eigen::VectorXf::Zero(m);
        if (lj.contains("ytrace")) L.ytrace = toM(vecf(lj.at("ytrace")), m, 1);
        L.calm_state = lj.value("calm_state", 1.0f);
        L.calm_peak  = lj.value("calm_peak", 0.0f);
        L.last_mult  = lj.value("last_mult", 1.0f);
        L.prev_x = toM(vecf(lj.at("prev_x")), n, 1);
        L.prev_y = toM(vecf(lj.at("prev_y")), m, 1);
        L.x = Eigen::VectorXf::Zero(n);
        L.fresh = false;
    }
    // --- module-level adaptive state (v2+); absent in v1 snapshots → keep the
    // values applied by on_setup (old behavior: fresh agency/homeostat/panic state).
    if (s.contains("module")) {
        auto const& mod = s.at("module");
        if (mod.contains("coord_rng")) { std::istringstream is(mod["coord_rng"].get<std::string>()); is >> coord_rng_; }
        if (mod.contains("gait_phase"))       gait_phase_       = mod["gait_phase"].get<std::vector<double>>();
        if (mod.contains("coord_best_phase")) coord_best_phase_ = mod["coord_best_phase"].get<std::vector<double>>();
        coord_best_fitness_  = mod.value("coord_best_fitness",  coord_best_fitness_);
        coord_best_init_     = mod.value("coord_best_init",     coord_best_init_);
        coord_probe_counter_ = mod.value("coord_probe_counter", coord_probe_counter_);
        coord_fit_accum_     = mod.value("coord_fit_accum",     coord_fit_accum_);
        coord_fit_count_     = mod.value("coord_fit_count",     coord_fit_count_);
        amp_target_            = mod.value("amp_target",            amp_target_);
        amp_seek_best_target_  = mod.value("amp_seek_best_target",  amp_seek_best_target_);
        amp_seek_best_fitness_ = mod.value("amp_seek_best_fitness", amp_seek_best_fitness_);
        amp_seek_init_         = mod.value("amp_seek_init",         amp_seek_init_);
        amp_seek_counter_      = mod.value("amp_seek_counter",      amp_seek_counter_);
        amp_seek_fwd_accum_    = mod.value("amp_seek_fwd_accum",    amp_seek_fwd_accum_);
        amp_seek_amp_accum_    = mod.value("amp_seek_amp_accum",    amp_seek_amp_accum_);
        amp_seek_count_        = mod.value("amp_seek_count",        amp_seek_count_);
        // PART IV gain socket: RE-DISPATCH every landed gain.  Evolved gains live
        // in param members the instance snapshot does NOT round-trip (params come
        // from the GraphConfig) — without this replay a restored clone silently
        // reverts to config gains and clone-determinism fails.
        if (mod.contains("applied_gains")) {
            auto ag = mod["applied_gains"].get<std::map<std::string, double>>();
            for (auto const& kv : ag) on_param_change(kv.first, ParamValue{kv.second});
            applied_gains_ = std::move(ag);
        }
        gains_applied_  = mod.value("gains_applied",  gains_applied_);
        gains_rejected_ = mod.value("gains_rejected", gains_rejected_);
        chassis_h_ema_  = mod.value("chassis_h_ema",  chassis_h_ema_);
        chassis_h_max_  = mod.value("chassis_h_max",  chassis_h_max_);
        height_bias_    = mod.value("height_bias",    height_bias_);
        swing_frac_ema_ = mod.value("swing_frac",     swing_frac_ema_);
        cruse_bias_mean_ = mod.value("cruse_bias",    cruse_bias_mean_);
        phase_agree_ema_ = mod.value("phase_agree",  phase_agree_ema_);
        legphase_agree_ema_ = mod.value("legphase_agree", legphase_agree_ema_);
        chassis_h_seen_ = mod.value("chassis_h_seen", chassis_h_seen_);
        panic_phase_   = mod.value("panic_phase",   panic_phase_);
        panic_         = mod.value("panic",         panic_);
        panic_latched_ = mod.value("panic_latched", panic_latched_);
        boredom_esc_held_  = mod.value("boredom_esc_held",  boredom_esc_held_);
        boredom_esc_ticks_ = mod.value("boredom_esc_ticks", boredom_esc_ticks_);
        boredom_streak_    = mod.value("boredom_streak",    boredom_streak_);
        interest_ema_      = mod.value("interest_ema",      interest_ema_);
        interest_ema_init_ = mod.value("interest_ema_init", interest_ema_init_);
        reset_count_       = mod.value("reset_count",       reset_count_);
        ticks_since_reset_ = mod.value("ticks_since_reset", ticks_since_reset_);
        // 2026-09-01: the earned consolidation and its gate travel with the brain.
        state_prior_err_ema_  = mod.value("state_prior_err", state_prior_err_ema_);
        consolidate_c_        = mod.value("consolidate_c", consolidate_c_);
        state_prior_gate_ema_ = mod.value("gate_ema",      state_prior_gate_ema_);
        gate_err_inst_        = mod.value("gate_inst",     gate_err_inst_);
        state_prior_err_long_ = mod.value("sp_err_long",   state_prior_err_long_);
        sp_err_peak_          = mod.value("sp_err_peak",   sp_err_peak_);
        if (mod.contains("bank_of_winner"))
            bank_of_winner_ = mod["bank_of_winner"].get<std::vector<int>>();
        pending_slot_  = mod.value("pending_slot",  pending_slot_);
        pending_count_ = mod.value("pending_count", pending_count_);
        reset_rate_ema_    = mod.value("reset_rate_ema",    reset_rate_ema_);
        reset_rate_init_   = mod.value("reset_rate_init",   reset_rate_init_);
        heading_bearing_   = mod.value("heading_bearing",   heading_bearing_);
        fwd_progress_ema_  = mod.value("fwd_progress_ema",   fwd_progress_ema_);
        stuck_ticks_       = mod.value("stuck_ticks",        stuck_ticks_);
        stuck_boost_       = mod.value("stuck_boost",        stuck_boost_);
        commit_ticks_      = mod.value("commit_ticks",       commit_ticks_);
        commit_boost_      = mod.value("commit_boost",       commit_boost_);
        flow_ema_          = mod.value("flow_ema",           flow_ema_);
        flow_vol_ema_      = mod.value("flow_vol_ema",       flow_vol_ema_);
        // Phase-0 gait-alignment accumulators (diagnostic; restored so a clone reports
        // the same measurement rather than restarting its averages mid-run).
        ga_td_cos_    = mod.value("ga_td_cos",    ga_td_cos_);
        ga_td_sin_    = mod.value("ga_td_sin",    ga_td_sin_);
        ga_td_n_      = mod.value("ga_td_n",      ga_td_n_);
        ga_sd_cos_    = mod.value("ga_sd_cos",    ga_sd_cos_);
        ga_sd_sin_    = mod.value("ga_sd_sin",    ga_sd_sin_);
        ga_sd_n_      = mod.value("ga_sd_n",      ga_sd_n_);
        ga_align_acc_ = mod.value("ga_align_acc", ga_align_acc_);
        ga_align_n_   = mod.value("ga_align_n",   ga_align_n_);
        ga_stance_pos_= mod.value("ga_stance_pos",ga_stance_pos_);
        ga_stance_n_  = mod.value("ga_stance_n",  ga_stance_n_);
        ga_swing_pos_ = mod.value("ga_swing_pos", ga_swing_pos_);
        ga_swing_n_   = mod.value("ga_swing_n",   ga_swing_n_);
        ga_contact_acc_ = mod.value("ga_contact_acc", ga_contact_acc_);
        ga_contact_n_   = mod.value("ga_contact_n",   ga_contact_n_);
        ga_tq_stance_   = mod.value("ga_tq_stance",   ga_tq_stance_);
        ga_tq_stance_n_ = mod.value("ga_tq_stance_n", ga_tq_stance_n_);
        ga_tq_swing_    = mod.value("ga_tq_swing",    ga_tq_swing_);
        ga_tq_swing_n_  = mod.value("ga_tq_swing_n",  ga_tq_swing_n_);
        ga_tq_agree_    = mod.value("ga_tq_agree",    ga_tq_agree_);
        ga_tq_agree_n_  = mod.value("ga_tq_agree_n",  ga_tq_agree_n_);
        ga_tq_h1_agree_   = mod.value("ga_tq_h1_agree",   ga_tq_h1_agree_);
        ga_tq_h1_agree_n_ = mod.value("ga_tq_h1_agree_n", ga_tq_h1_agree_n_);
        if (mod.contains("ga_tq_h1_ema")) ga_tq_h1_ema_ = mod["ga_tq_h1_ema"].get<std::vector<float>>();
        ga_mv_stance_   = mod.value("ga_mv_stance",   ga_mv_stance_);
        ga_mv_stance_n_ = mod.value("ga_mv_stance_n", ga_mv_stance_n_);
        ga_mv_swing_    = mod.value("ga_mv_swing",    ga_mv_swing_);
        ga_mv_swing_n_  = mod.value("ga_mv_swing_n",  ga_mv_swing_n_);
        step_td_err_acc_ = mod.value("step_td_err_acc", step_td_err_acc_);
        step_td_err_n_   = mod.value("step_td_err_n",   step_td_err_n_);
        step_lock_flips_ = mod.value("step_lock_flips_state", step_lock_flips_);
        if (mod.contains("stroke_load_ema")) stroke_load_ema_ = mod["stroke_load_ema"].get<std::vector<float>>();
        if (mod.contains("ga_yaw_leg"))   ga_yaw_leg_   = mod["ga_yaw_leg"].get<std::vector<double>>();
        if (mod.contains("ga_yaw_leg_n")) ga_yaw_leg_n_ = mod["ga_yaw_leg_n"].get<std::vector<int64_t>>();
        ga_yaw_allplant_   = mod.value("ga_yaw_allplant",   ga_yaw_allplant_);
        ga_yaw_allplant_n_ = mod.value("ga_yaw_allplant_n", ga_yaw_allplant_n_);
        ga_yaw_anyswing_   = mod.value("ga_yaw_anyswing",   ga_yaw_anyswing_);
        ga_yaw_anyswing_n_ = mod.value("ga_yaw_anyswing_n", ga_yaw_anyswing_n_);
        if (mod.contains("ga_yawd_leg"))   ga_yawd_leg_   = mod["ga_yawd_leg"].get<std::vector<double>>();
        if (mod.contains("ga_yawd_leg_n")) ga_yawd_leg_n_ = mod["ga_yawd_leg_n"].get<std::vector<int64_t>>();
        ga_yawd_allplant_   = mod.value("ga_yawd_allplant",   ga_yawd_allplant_);
        ga_yawd_allplant_n_ = mod.value("ga_yawd_allplant_n", ga_yawd_allplant_n_);
        ga_yawd_anyswing_   = mod.value("ga_yawd_anyswing",   ga_yawd_anyswing_);
        ga_yawd_anyswing_n_ = mod.value("ga_yawd_anyswing_n", ga_yawd_anyswing_n_);
        ga_tib_acc_ = mod.value("ga_tib_acc", ga_tib_acc_);
        ga_tib_n_   = mod.value("ga_tib_n",   ga_tib_n_);
        if (mod.contains("ga_tq_ema"))      ga_tq_ema_      = mod["ga_tq_ema"].get<std::vector<float>>();
        if (mod.contains("ga_tq_j_stance")) ga_tq_j_stance_ = mod["ga_tq_j_stance"].get<std::vector<double>>();
        if (mod.contains("ga_tq_j_swing"))  ga_tq_j_swing_  = mod["ga_tq_j_swing"].get<std::vector<double>>();
        ga_tq_j_stance_n_ = mod.value("ga_tq_j_stance_n", ga_tq_j_stance_n_);
        ga_tq_j_swing_n_  = mod.value("ga_tq_j_swing_n",  ga_tq_j_swing_n_);
        if (mod.contains("ga_hip1_ema"))    ga_hip1_ema_    = mod["ga_hip1_ema"].get<std::vector<float>>();
        if (mod.contains("ga_hip1_per"))    ga_hip1_per_    = mod["ga_hip1_per"].get<std::vector<float>>();
        if (mod.contains("ga_knee_per"))    ga_knee_per_    = mod["ga_knee_per"].get<std::vector<float>>();
        if (mod.contains("ga_foot_per"))    ga_foot_per_    = mod["ga_foot_per"].get<std::vector<float>>();
        if (mod.contains("ga_con_per"))     ga_con_per_     = mod["ga_con_per"].get<std::vector<float>>();
        if (mod.contains("ga_hip1_last"))   ga_hip1_last_   = mod["ga_hip1_last"].get<std::vector<int64_t>>();
        if (mod.contains("ga_knee_last"))   ga_knee_last_   = mod["ga_knee_last"].get<std::vector<int64_t>>();
        if (mod.contains("ga_foot_last"))   ga_foot_last_   = mod["ga_foot_last"].get<std::vector<int64_t>>();
        if (mod.contains("ga_con_last"))    ga_con_last_    = mod["ga_con_last"].get<std::vector<int64_t>>();
        if (mod.contains("ga_hip1_above"))  ga_hip1_above_  = mod["ga_hip1_above"].get<std::vector<char>>();
        if (mod.contains("ga_knee_above"))  ga_knee_above_  = mod["ga_knee_above"].get<std::vector<char>>();
        if (mod.contains("ga_prev_contact"))ga_prev_contact_= mod["ga_prev_contact"].get<std::vector<char>>();
        if (mod.contains("ga_prev_swing"))  ga_prev_swing_  = mod["ga_prev_swing"].get<std::vector<char>>();
        // Written under "module" all along but never restored (2026-11-28).  The keys hold the member
        // itself (no rounding); persist_io::get maps a null (a NaN nlohmann wrote) back to NaN.
        if (mod.contains("upright")) persist_io::get(mod["upright"], upright_);
        if (mod.contains("stance_depth_u")) persist_io::get(mod["stance_depth_u"], stance_depth_u_);
        if (mod.contains("press_cap")) persist_io::get(mod["press_cap"], press_cap_);
        if (mod.contains("wshift_a")) persist_io::get(mod["wshift_a"], wshift_a_);
        if (mod.contains("reach_e")) persist_io::get(mod["reach_e"], reach_e_);
        if (mod.contains("reach_n")) persist_io::get(mod["reach_n"], reach_n_);
        if (mod.contains("conf_eff")) persist_io::get(mod["conf_eff"], conf_eff_);
        if (mod.contains("track_ratio")) persist_io::get(mod["track_ratio"], trk_ratio_);
        if (mod.contains("swing_mult")) persist_io::get(mod["swing_mult"], swing_mult_);
        if (mod.contains("press_a")) persist_io::get(mod["press_a"], press_a_);
        if (mod.contains("press_b")) persist_io::get(mod["press_b"], press_b_);
        if (mod.contains("press_c")) persist_io::get(mod["press_c"], press_c_);
        if (mod.contains("press_def")) persist_io::get(mod["press_def"], press_def_);
        if (mod.contains("belly_ema")) persist_io::get(mod["belly_ema"], belly_ema_);
        if (mod.contains("tuck_learned")) persist_io::get(mod["tuck_learned"], tuck_learned_);
        if (mod.contains("stuck_gate_in")) persist_io::get(mod["stuck_gate_in"], stuck_gate_in_);
        if (mod.contains("current_ema")) persist_io::get(mod["current_ema"], current_ema_);
        if (mod.contains("tilt_p_ref")) persist_io::get(mod["tilt_p_ref"], tilt_p_ref_);
        if (mod.contains("level_off")) persist_io::get(mod["level_off"], level_off_);
        if (mod.contains("sc_off")) persist_io::get(mod["sc_off"], sc_off_);
        if (mod.contains("sag")) persist_io::get(mod["sag"], sag_ema_);
        if (mod.contains("lift_scale")) persist_io::get(mod["lift_scale"], lift_scale_);
        if (mod.contains("corner_err")) persist_io::get(mod["corner_err"], corner_err_);
        if (mod.contains("clear_ema")) persist_io::get(mod["clear_ema"], clear_ema_);
        if (mod.contains("level_ticks")) persist_io::get(mod["level_ticks"], level_ticks_);
        if (mod.contains("leg_phase_stroke_ticks")) persist_io::get(mod["leg_phase_stroke_ticks"], ext_stroke_ticks_);
        if (mod.contains("leg_phase_swing_ticks")) persist_io::get(mod["leg_phase_swing_ticks"], ext_swing_ticks_);
        if (mod.contains("explore_mult")) persist_io::get(mod["explore_mult"], explore_mult_diag_);
        if (mod.contains("stroke_gate_mean")) persist_io::get(mod["stroke_gate_mean"], stroke_gate_mean_);
        if (mod.contains("stroke_gate_spread")) persist_io::get(mod["stroke_gate_spread"], stroke_gate_spread_);
        if (mod.contains("step_lock")) persist_io::get(mod["step_lock"], step_lock_frac_);
        if (mod.contains("step_period")) persist_io::get(mod["step_period"], step_period_mean_);
        if (mod.contains("swing_tuck_frac")) persist_io::get(mod["swing_tuck_frac"], swing_tuck_frac_);
        if (mod.contains("height_k_eff")) persist_io::get(mod["height_k_eff"], height_k_eff_);
        if (mod.contains("support_value")) persist_io::get(mod["support_value"], support_value_diag_);
        if (mod.contains("support_resp")) persist_io::get(mod["support_resp"], support_resp_diag_);
        if (mod.contains("support_mult")) persist_io::get(mod["support_mult"], support_mult_diag_);
        if (mod.contains("support_bin")) persist_io::get(mod["support_bin"], support_bin_diag_);
        if (mod.contains("plan_pull")) persist_io::get(mod["plan_pull"], plan_pull_ema_);
        if (mod.contains("plan_w")) persist_io::get(mod["plan_w"], plan_w_mean_);
        if (mod.contains("sh_a_retro")) persist_io::get(mod["sh_a_retro"], shA_retro_);
        if (mod.contains("sh_c_retro")) persist_io::get(mod["sh_c_retro"], shC_retro_);
        if (mod.contains("coord_td_R")) persist_io::get(mod["coord_td_R"], coord_td_R_diag_);
        if (mod.contains("coord_cv_dev")) persist_io::get(mod["coord_cv_dev"], coord_cv_diag_);
        if (mod.contains("rear_land_ticks")) persist_io::get(mod["rear_land_ticks"], rear_land_ticks_);
        if (mod.contains("rear_push_ticks")) persist_io::get(mod["rear_push_ticks"], rear_push_ticks_);
        if (mod.contains("swd_press_ticks")) persist_io::get(mod["swd_press_ticks"], swd_press_ticks_);
        if (mod.contains("swd_overdue_ticks")) persist_io::get(mod["swd_overdue_ticks"], swd_overdue_ticks_);
        if (mod.contains("td_pull_events")) persist_io::get(mod["td_pull_events"], td_pull_events_);
        if (mod.contains("sh_b_retro")) persist_io::get(mod["sh_b_retro"], shB_retro_);
    }
    // Everything else a tick carries forward (see MEPM_PERSIST_FIELDS).  Last, so the bus replay's and
    // the applied-gains replay's side effects on these members are overwritten.
    if (s.contains("persist") && s["persist"].is_object()) {
        auto const& p = s["persist"];
#define MEPM_GET(f) if (p.contains(#f)) persist_io::get(p[#f], f);
        MEPM_PERSIST_FIELDS(MEPM_GET)
#undef MEPM_GET
        if (p.contains("legs") && p["legs"].is_array()) {
            auto const& pls = p["legs"];
            for (int leg = 0; leg < n_legs_ && leg < int(legs_.size()) && leg < int(pls.size()); ++leg) {
                Leg& L = legs_[size_t(leg)];
                if (!L.initialized) continue;
                auto const& pl = pls[size_t(leg)];
#define MEPM_GET_LEG(f) if (pl.contains(#f)) persist_io::get(pl[#f], L.f);
                MEPM_LEG_PERSIST_FIELDS(MEPM_GET_LEG)
#undef MEPM_GET_LEG
            }
        }
    }
}

} // namespace ogma
