// =============================================================================
// PendulumCartModules.cpp  --  see the header
// =============================================================================
#include "ogma/modules/PendulumCartModules.hpp"

#include <cmath>
#include <stdexcept>
#include <typeindex>

namespace ogma {

namespace {
template <typename Fn>
void apply_param(ParamMap const& params, std::string const& key, Fn&& fn) {
    auto it = params.find(key);
    if (it != params.end()) fn(it->second);
}
int64_t get_int(ParamValue const& v, std::string const& k) {
    if (auto p = std::get_if<int64_t>(&v)) return *p;
    if (auto p = std::get_if<double>(&v))  return int64_t(*p);
    throw std::invalid_argument("PendulumCartSense: param '" + k + "' must be integer");
}
double get_double(ParamValue const& v, std::string const& k) {
    if (auto p = std::get_if<double>(&v))  return *p;
    if (auto p = std::get_if<int64_t>(&v)) return double(*p);
    throw std::invalid_argument("PendulumCartSense: param '" + k + "' must be numeric");
}
std::string get_string(ParamValue const& v, std::string const& k) {
    if (auto p = std::get_if<std::string>(&v)) return *p;
    throw std::invalid_argument("PendulumCartSense: param '" + k + "' must be a string");
}
const double kDeg = 180.0 / M_PI;
}  // namespace

// ---- PendulumCartSense ------------------------------------------------------------------------------------------------
std::vector<TopicSpec> PendulumCartSense::input_topics() const {
    return { TopicSpec{input_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false} };
}
std::vector<TopicSpec> PendulumCartSense::output_topics() const {
    return { TopicSpec{embed_topic_, std::type_index(typeid(ConsensusToken))}, TopicSpec{raw_topic_, std::type_index(typeid(ProprioToken))} };
}
ParamSchema PendulumCartSense::params_schema() const {
    return {
        {"input_topic", ParamMutability::ConstructionOnly, "The rig's raw counts: ProprioToken [steps, encoder, switch_low, switch_high, command].", ParamValue{std::string("reality.proprio.pcart")}},
        {"embed_topic", ParamMutability::ConstructionOnly, "Output: (sin, cos) of the pole's angle from upright as a ConsensusToken, for an identity-encoded EPM.", ParamValue{std::string("obs.pcart.pole")}},
        {"raw_topic", ParamMutability::ConstructionOnly, "Output: the same two numbers as a ProprioToken, for a BeliefFilter's obs_topic.", ParamValue{std::string("obs.pcart.pole_raw")}},
        {"encoder_counts", ParamMutability::ConstructionOnly, "Encoder counts per revolution (the sensor's resolution; the rig's is 2400).", ParamValue{int64_t{2400}}},
        {"step_length", ParamMutability::ConstructionOnly, "Metres of cart travel per step count (12.5e-6 on the rig).", ParamValue{12.5e-6}},
    };
}
ParamMap PendulumCartSense::current_params() const {
    return {{"input_topic", ParamValue{input_topic_}}, {"embed_topic", ParamValue{embed_topic_}}, {"raw_topic", ParamValue{raw_topic_}},
            {"encoder_counts", ParamValue{encoder_counts_}}, {"step_length", ParamValue{step_length_}}};
}
void PendulumCartSense::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    apply_param(params, "input_topic",    [&](auto const& v){ input_topic_ = get_string(v, "input_topic"); });
    apply_param(params, "embed_topic",    [&](auto const& v){ embed_topic_ = get_string(v, "embed_topic"); });
    apply_param(params, "raw_topic",      [&](auto const& v){ raw_topic_ = get_string(v, "raw_topic"); });
    apply_param(params, "encoder_counts", [&](auto const& v){ encoder_counts_ = std::max<int64_t>(1, get_int(v, "encoder_counts")); });
    apply_param(params, "step_length",    [&](auto const& v){ step_length_ = get_double(v, "step_length"); });
    sub_ids_.push_back(bus_->subscribe(input_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const ProprioToken>(p);
        if (!t || t->values.size() < 2) return;
        steps_ = t->values[0]; encoder_ = t->values[1];
        sw_lo_ = t->values.size() > 2 ? t->values[2] : 0; sw_hi_ = t->values.size() > 3 ? t->values[3] : 0;
        command_ = t->values.size() > 4 ? t->values[4] : 0;
        fresh_ = true;
    }));
}
void PendulumCartSense::tick(uint64_t tick_id) {
    if (!fresh_) return;
    fresh_ = false; ++ticks_;
    theta_ = M_PI + encoder_ * 2.0 * M_PI / double(encoder_counts_);
    Eigen::VectorXf o(2); o << float(std::sin(theta_)), float(std::cos(theta_));
    auto c = std::make_shared<ConsensusToken>();
    c->tick_id = tick_id; c->producer_id = std::string(id()); c->fused_embedding = o;
    bus_->publish(embed_topic_, c);
    auto r = std::make_shared<ProprioToken>();
    r->tick_id = tick_id; r->producer_id = std::string(id()); r->sensor = "pcart_pole"; r->values = o;
    bus_->publish(raw_topic_, r);
}
nlohmann::json PendulumCartSense::snapshot_state() const {
    const double th = std::remainder(theta_, 2.0 * M_PI);
    return {{"steps", steps_}, {"encoder", encoder_}, {"switch_low", sw_lo_}, {"switch_high", sw_hi_}, {"command", command_},
            {"angle_deg", th * kDeg}, {"sin", std::sin(theta_)}, {"cos", std::cos(theta_)}, {"cart_m", steps_ * step_length_}, {"ticks", ticks_}};
}

// ---- PendulumCartBrain ------------------------------------------------------------------------------------------------
PendulumCartBrainModule::~PendulumCartBrainModule() { on_teardown(); }
void PendulumCartBrainModule::on_setup(Bus* bus, ParamMap const&) {
    bus_ = bus;
    key_ = std::string(id());
    body::pendulum_cart_brain_registry()[key_] = &brain_;
}
void PendulumCartBrainModule::on_teardown() {
    auto& r = body::pendulum_cart_brain_registry();
    auto it = r.find(key_);
    if (it != r.end() && it->second == &brain_) r.erase(it);
    Module::on_teardown();
}
nlohmann::json PendulumCartBrainModule::diag_lite() const {
    const auto& b = brain_;
    return {{"driver", b.driver_code}, {"learned", b.learned()}, {"innovation_sd_deg", b.innovation_sd() * kDeg},
            {"last_error_deg", b.last_error() * kDeg}, {"plan_cost", b.last_cost()}};
}
nlohmann::json PendulumCartBrainModule::snapshot_state() const {
    const auto& b = brain_;
    const double dt = b.tick_dt();
    nlohmann::json j = diag_lite();
    j["driver_name"] = b.driver_code == 1 ? "babble" : b.driver_code == 2 ? "brain" : "watching";
    j["babble_left_s"] = double(b.babble_left) * dt;
    j["has_spread"] = b.has_spread();
    // the state as the brain has it
    j["angle_deg"] = std::remainder(b.theta(), 2.0 * M_PI) * kDeg; j["rate"] = b.rate(); j["cart_m"] = b.x(); j["cart_v"] = b.v();
    // the pole rule: a linear rule learned by recursive least squares, i.e. a Gaussian belief over its weights
    nlohmann::json names = nlohmann::json::array(), w = nlohmann::json::array(), sd = nlohmann::json::array();
    for (int i = 0; i < b.pole_dim(); ++i) { names.push_back(body::PendulumCartBrain::pole_feature_name(i)); w.push_back(b.pole_weight(i)); sd.push_back(b.pole_weight_sd(i)); }
    j["pole_names"] = names; j["pole_w"] = w; j["pole_sd"] = sd;
    j["prediction_deg"] = b.last_prediction() * kDeg;
    // the cart rule: next change of the step count = w0 + w1 * change + w2 * command
    j["cart_w"] = {b.cart_weight(0), b.cart_weight(1), b.cart_weight(2)};
    j["cart_gain_true"] = dt * dt;
    // the error of plan §2: each term now, its spread from the babble, and the scaled value the selection sums
    nlohmann::json terms = nlohmann::json::array(), spreads = nlohmann::json::array(), scaled = nlohmann::json::array();
    for (int i = 0; i < 3; ++i) { terms.push_back(b.term(i)); spreads.push_back(b.spread(i)); scaled.push_back(b.term(i) / b.spread(i)); }
    j["term_names"] = {"1 - cos(angle)", "rate squared", "cart off centre"};
    j["terms"] = terms; j["spreads"] = spreads; j["terms_scaled"] = scaled;
    j["term_angle"] = scaled[0]; j["term_rate"] = scaled[1]; j["term_cart"] = scaled[2];   // scalars, for a time series
    // the selection: the plan it chose, what its own rules predict for it, and the field it beat
    nlohmann::json pa = nlohmann::json::array(), px = nlohmann::json::array(), pu = nlohmann::json::array();
    for (double th : b.plan_theta()) pa.push_back(std::remainder(th, 2.0 * M_PI) * kDeg);
    for (double x : b.plan_x()) px.push_back(x);
    const auto& o = b.options();
    for (int k = 0; k < b.horizon_now(); ++k) { const auto& seq = b.plan_commands(); if (seq.empty()) break; pu.push_back(seq[std::min<size_t>(seq.size() - 1, size_t(k / std::max(1, o.block)))]); }
    j["plan_angle_deg"] = pa; j["plan_cart_m"] = px; j["plan_command"] = pu;
    j["candidate_mean"] = b.candidate_mean(); j["candidate_max"] = b.candidate_max();
    // the look-ahead in use, and the error of the rule's own forecasts k ticks ahead over recent windows (plan §11.14)
    nlohmann::json rr = nlohmann::json::array();
    for (int k = 1; k <= o.reach && b.reach_seen() > 0; ++k) rr.push_back(b.reach_recent_rms(k) * kDeg);
    j["reach_rms_deg"] = rr; j["reach_level_deg"] = o.reach_level; j["reach_windows"] = b.reach_seen(); j["horizon_fixed"] = o.horizon;
    j["horizon"] = b.horizon_now(); j["block"] = o.block; j["candidates"] = o.candidates; j["tick_dt"] = dt; j["travel"] = b.travel();
    return j;
}

}  // namespace ogma
