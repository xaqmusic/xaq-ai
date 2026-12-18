// =============================================================================
// PendulumCartModules.cpp  --  see the header
// =============================================================================
#include "ogma/modules/PendulumCartModules.hpp"

#include <algorithm>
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
std::vector<TopicSpec> PendulumCartBrainModule::input_topics() const {
    if (rate_scale_topic_.empty()) return {};
    return { TopicSpec{rate_scale_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false} };
}
ParamSchema PendulumCartBrainModule::params_schema() const {
    return {
        {"rate_scale_topic", ParamMutability::ConstructionOnly, "A ProprioToken topic whose first value is written to the brain's rate-scale multiplier as it arrives (a selector's output; stage M2). Empty = nothing writes it.", ParamValue{std::string("")}},
    };
}
ParamMap PendulumCartBrainModule::current_params() const { return {{"rate_scale_topic", ParamValue{rate_scale_topic_}}}; }
void PendulumCartBrainModule::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    key_ = std::string(id());
    body::pendulum_cart_brain_registry()[key_] = &brain_;
    apply_param(params, "rate_scale_topic", [&](auto const& v){ rate_scale_topic_ = get_string(v, "rate_scale_topic"); });
    if (!rate_scale_topic_.empty())
        sub_ids_.push_back(bus_->subscribe(rate_scale_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
            auto t = std::dynamic_pointer_cast<const ProprioToken>(p);
            if (!t || t->values.size() < 1 || !(t->values[0] > 0.0f)) return;
            brain_.set_rate_scale(t->values[0]); ++rate_writes_;
        }));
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
    for (int k = 1; k <= o.reach && b.reach_used() > 0; ++k) rr.push_back(b.reach_recent_rms(k) * kDeg);
    j["reach_rms_deg"] = rr; j["reach_level_deg"] = o.reach_level; j["reach_windows"] = b.reach_used(); j["reach_spike"] = o.reach_spike; j["reach_left_out"] = b.reach_seen() - b.reach_used(); j["horizon_fixed"] = o.horizon;
    j["horizon"] = b.horizon_now(); j["block"] = o.block; j["candidates"] = o.candidates; j["tick_dt"] = dt; j["travel"] = b.travel();
    return j;
}

// ---- PendulumCartMeta -------------------------------------------------------------------------------------------------
namespace {
body::PendulumCartBrain const* find_brain(std::string const& id) {
    auto& r = body::pendulum_cart_brain_registry();
    auto it = r.find(id);
    return it == r.end() ? nullptr : it->second;
}
}  // namespace
const char* PendulumCartMeta::feature_name(int i) {
    static const char* const n[kDim] = {"sin", "cos", "rate", "rule surprise", "EPM surprise", "belief surprise", "belief entropy"};
    return i >= 0 && i < kDim ? n[i] : "";
}
std::vector<TopicSpec> PendulumCartMeta::input_topics() const {
    return { TopicSpec{reality_topic_, std::type_index(typeid(RealityToken)), SubscriptionKind::Direct, false},
             TopicSpec{belief_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false} };
}
std::vector<TopicSpec> PendulumCartMeta::output_topics() const { return { TopicSpec{output_topic_, std::type_index(typeid(ConsensusToken))} }; }
ParamSchema PendulumCartMeta::params_schema() const {
    return {
        {"brain_id", ParamMutability::ConstructionOnly, "Id of the PendulumCartBrain module whose rule this reads.", ParamValue{std::string("brain")}},
        {"reality_topic", ParamMutability::ConstructionOnly, "The first EPM's RealityToken (its latent and TLE).", ParamValue{std::string("reality.pcart.pole")}},
        {"belief_topic", ParamMutability::ConstructionOnly, "The BeliefFilter's output: [estimate..., MAP probability, entropy, surprise].", ParamValue{std::string("belief.bf_pole")}},
        {"output_topic", ParamMutability::ConstructionOnly, "Output: the fused, scaled vector as a ConsensusToken, for an identity-encoded EPM.", ParamValue{std::string("obs.pcart.meta")}},
        {"memory", ParamMutability::ConstructionOnly, "Ticks the running mean and spread of each scalar remember.", ParamValue{5000.0}},
        {"clip", ParamMutability::ConstructionOnly, "A scaled scalar is held within this many spreads.", ParamValue{4.0}},
        {"weight", ParamMutability::ConstructionOnly, "Size of one spread of a scalar beside the latent's (sin, cos).", ParamValue{0.5}},
    };
}
ParamMap PendulumCartMeta::current_params() const {
    return {{"brain_id", ParamValue{brain_id_}}, {"reality_topic", ParamValue{reality_topic_}}, {"belief_topic", ParamValue{belief_topic_}},
            {"output_topic", ParamValue{output_topic_}}, {"memory", ParamValue{memory_}}, {"clip", ParamValue{clip_}}, {"weight", ParamValue{weight_}}};
}
void PendulumCartMeta::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    apply_param(params, "brain_id",      [&](auto const& v){ brain_id_ = get_string(v, "brain_id"); });
    apply_param(params, "reality_topic", [&](auto const& v){ reality_topic_ = get_string(v, "reality_topic"); });
    apply_param(params, "belief_topic",  [&](auto const& v){ belief_topic_ = get_string(v, "belief_topic"); });
    apply_param(params, "output_topic",  [&](auto const& v){ output_topic_ = get_string(v, "output_topic"); });
    apply_param(params, "memory",        [&](auto const& v){ memory_ = std::max(10.0, get_double(v, "memory")); });
    apply_param(params, "clip",          [&](auto const& v){ clip_ = get_double(v, "clip"); });
    apply_param(params, "weight",        [&](auto const& v){ weight_ = get_double(v, "weight"); });
    sub_ids_.push_back(bus_->subscribe(reality_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const RealityToken>(p);
        if (!t || t->latent.size() < 2) return;
        sin_ = t->latent[0]; cos_ = t->latent[1]; tle_ = t->tle; tle_expected_ = t->expected_error; fresh_ = true;
    }));
    sub_ids_.push_back(bus_->subscribe(belief_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const ProprioToken>(p);
        if (!t || t->values.size() < 2) return;
        bf_entropy_ = t->values[t->values.size() - 2]; bf_surprise_ = t->values[t->values.size() - 1];
    }));
}
void PendulumCartMeta::tick(uint64_t tick_id) {
    if (!fresh_) return;
    fresh_ = false; ++ticks_;
    const body::PendulumCartBrain* b = find_brain(brain_id_);
    raw_[0] = sin_; raw_[1] = cos_;
    raw_[2] = b ? b->rate() : 0.0;
    raw_[3] = (b && b->innovation_sd() > 0) ? std::log1p(std::abs(b->last_error()) / b->innovation_sd()) : 0.0;
    raw_[4] = std::log1p(tle_ / std::max(1e-6, tle_expected_));
    raw_[5] = std::isfinite(bf_surprise_) ? bf_surprise_ : 0.0;
    raw_[6] = std::isfinite(bf_entropy_) ? bf_entropy_ : 0.0;
    out_[0] = raw_[0]; out_[1] = raw_[1];
    n_ = std::min(n_ + 1.0, memory_);
    for (int i = 2; i < kDim; ++i) {
        // the scale is taken before this reading moves it, so a spike is measured against what was usual
        const double sd = std::sqrt(std::max(var_[i], 1e-12));
        out_[i] = n_ > 50 ? weight_ * std::max(-clip_, std::min(clip_, (raw_[i] - mean_[i]) / sd)) : 0.0;
        const double d = raw_[i] - mean_[i];
        mean_[i] += d / n_; var_[i] += (d * (raw_[i] - mean_[i]) - var_[i]) / n_;
    }
    Eigen::VectorXf o(kDim); for (int i = 0; i < kDim; ++i) o[i] = float(out_[i]);
    auto c = std::make_shared<ConsensusToken>();
    c->tick_id = tick_id; c->producer_id = std::string(id()); c->fused_embedding = o;
    bus_->publish(output_topic_, c);
}
nlohmann::json PendulumCartMeta::snapshot_state() const {
    nlohmann::json names = nlohmann::json::array(), raw = nlohmann::json::array(), out = nlohmann::json::array(), mean = nlohmann::json::array(), sd = nlohmann::json::array();
    for (int i = 0; i < kDim; ++i) { names.push_back(feature_name(i)); raw.push_back(raw_[i]); out.push_back(out_[i]); mean.push_back(mean_[i]); sd.push_back(std::sqrt(std::max(0.0, var_[i]))); }
    return {{"names", names}, {"raw", raw}, {"scaled", out}, {"mean", mean}, {"sd", sd}, {"ticks", ticks_},
            {"rate", raw_[2]}, {"rule_surprise", out_[3]}, {"epm_surprise", out_[4]}, {"belief_surprise", out_[5]}, {"belief_entropy", out_[6]}};
}

// ---- PendulumCartReachByNode ------------------------------------------------------------------------------------------
std::vector<TopicSpec> PendulumCartReachByNode::input_topics() const {
    return { TopicSpec{reality_topic_, std::type_index(typeid(RealityToken)), SubscriptionKind::Direct, false} };
}
ParamSchema PendulumCartReachByNode::params_schema() const {
    return {
        {"brain_id", ParamMutability::ConstructionOnly, "Id of the PendulumCartBrain module whose reach probe this reads.", ParamValue{std::string("brain")}},
        {"reality_topic", ParamMutability::ConstructionOnly, "The second EPM's RealityToken (its winner).", ParamValue{std::string("reality.pcart.meta")}},
        {"meta_topic", ParamMutability::ConstructionOnly, "The fused vector (PendulumCartMeta's output); its fourth number is the pole rule's scaled surprise.", ParamValue{std::string("obs.pcart.meta")}},
        {"spike_at", ParamMutability::ConstructionOnly, "Scaled rule surprise at or above which a tick is a spike (PendulumCartMeta's weight x clip).", ParamValue{2.0}},
        {"level_deg", ParamMutability::ConstructionOnly, "Forecast error, degrees rms, at which a node's look-ahead ends.", ParamValue{17.0}},
        {"min_windows", ParamMutability::ConstructionOnly, "Windows a node needs before its look-ahead is reported.", ParamValue{int64_t{50}}},
    };
}
ParamMap PendulumCartReachByNode::current_params() const {
    return {{"brain_id", ParamValue{brain_id_}}, {"reality_topic", ParamValue{reality_topic_}}, {"level_deg", ParamValue{level_deg_}}, {"min_windows", ParamValue{min_windows_}},
            {"meta_topic", ParamValue{meta_topic_}}, {"spike_at", ParamValue{spike_at_}}};
}
void PendulumCartReachByNode::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    apply_param(params, "brain_id",      [&](auto const& v){ brain_id_ = get_string(v, "brain_id"); });
    apply_param(params, "reality_topic", [&](auto const& v){ reality_topic_ = get_string(v, "reality_topic"); });
    apply_param(params, "level_deg",     [&](auto const& v){ level_deg_ = get_double(v, "level_deg"); });
    apply_param(params, "min_windows",   [&](auto const& v){ min_windows_ = get_int(v, "min_windows"); });
    apply_param(params, "meta_topic",    [&](auto const& v){ meta_topic_ = get_string(v, "meta_topic"); });
    apply_param(params, "spike_at",      [&](auto const& v){ spike_at_ = get_double(v, "spike_at"); });
    sub_ids_.push_back(bus_->subscribe(meta_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const ConsensusToken>(p);
        if (t && t->fused_embedding.size() > 3) spike_now_ = t->fused_embedding[3] >= 0.999 * spike_at_;
    }));
    sub_ids_.push_back(bus_->subscribe(reality_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const RealityToken>(p);
        if (!t) return;
        winner_ = t->winner_id; baked_now_ = t->just_baked; pruned_now_ = t->pruned_ids; fresh_ = true;
    }));
}
void PendulumCartReachByNode::tick(uint64_t) {
    if (!fresh_) return;
    fresh_ = false;
    for (int id : pruned_now_) { auto it = stats_.find(id); if (it != stats_.end()) it->second.pruned = true; }
    pruned_now_.clear();
    if (baked_now_ && winner_ >= 0) stats_[winner_].baked = true;
    const body::PendulumCartBrain* b = find_brain(brain_id_);
    const int H = b ? b->reach_span() : 0;
    ring_.push_back(winner_); spikes_.push_back(spike_now_ ? 1 : 0); spike_now_ = false;
    while (static_cast<int>(ring_.size()) > H + 1) { ring_.pop_front(); spikes_.pop_front(); }
    if (!b || H <= 0) return;
    if (b->reach_seen() != seen_) {                       // a window that began H ticks ago has just finished
        seen_ = b->reach_seen();
        if (static_cast<int>(ring_.size()) == H + 1 && ring_.front() >= 0) {
            bool quiet = true; for (int k = 1; k <= H; ++k) if (spikes_[k]) { quiet = false; break; }
            for (Stat* s : {&stats_[ring_.front()], &pooled_}) {
                if (static_cast<int>(s->sq.size()) != H + 1) { s->sq.assign(H + 1, 0.0); s->sqq.assign(H + 1, 0.0); }
                for (int k = 1; k <= H; ++k) { const double e = b->reach_last(k); s->sq[k] += e * e; if (quiet) s->sqq[k] += e * e; }
                ++s->n; if (quiet) ++s->nq;
            }
            ++filed_;
        }
    }
}
int PendulumCartReachByNode::lookahead_of(Stat const& s, bool quiet) const {
    const int64_t n = quiet ? s.nq : s.n; std::vector<double> const& q = quiet ? s.sqq : s.sq;
    if (n < min_windows_ || q.empty()) return 0;
    const double lv = level_deg_ / kDeg; const int H = static_cast<int>(q.size()) - 1; int k = 1;
    while (k < H && q[k] / double(n) < lv * lv) ++k;
    return k;
}
nlohmann::json PendulumCartReachByNode::snapshot_state() const {
    nlohmann::json ids = nlohmann::json::array(), n = nlohmann::json::array(), la = nlohmann::json::array(), la_all = nlohmann::json::array(), alive = nlohmann::json::array(),
                   curve = nlohmann::json::array(), curve_all = nlohmann::json::array();
    int here = 0, here_all = 0, with = 0;
    for (auto const& kv : stats_) {
        const int k = lookahead_of(kv.second, true), ka = lookahead_of(kv.second, false);
        ids.push_back(kv.first); n.push_back(kv.second.n); la.push_back(k); la_all.push_back(ka); alive.push_back(kv.second.pruned ? 0 : 1);
        if (k > 0) ++with;
        if (kv.first == winner_) {
            here = k; here_all = ka;
            for (size_t i = 1; i < kv.second.sq.size(); ++i) {
                curve.push_back(kv.second.nq > 0 ? std::sqrt(kv.second.sqq[i] / double(kv.second.nq)) * kDeg : 0.0);
                curve_all.push_back(kv.second.n > 0 ? std::sqrt(kv.second.sq[i] / double(kv.second.n)) * kDeg : 0.0);
            }
        }
    }
    const body::PendulumCartBrain* b = find_brain(brain_id_);
    return {{"winner", winner_}, {"node_ids", ids}, {"node_windows", n}, {"node_lookahead", la}, {"node_lookahead_all", la_all}, {"node_alive", alive},
            {"winner_curve_deg", curve}, {"winner_curve_all_deg", curve_all}, {"lookahead_here", here}, {"lookahead_here_all", here_all},
            {"lookahead_pooled", lookahead_of(pooled_, true)}, {"lookahead_pooled_all", lookahead_of(pooled_, false)},
            {"windows_with_spike_pct", pooled_.n > 0 ? 100.0 * double(pooled_.n - pooled_.nq) / double(pooled_.n) : 0.0}, {"lookahead_in_use", b ? b->horizon_now() : 0}, {"nodes", static_cast<int64_t>(stats_.size())},
            {"nodes_with_lookahead", with}, {"windows_filed", filed_}, {"level_deg", level_deg_}, {"tick_dt", b ? b->tick_dt() : 0.02}};
}

// ---- PendulumCartEpisode ----------------------------------------------------------------------------------------------
std::vector<TopicSpec> PendulumCartEpisode::input_topics() const {
    return { TopicSpec{meta_topic_, std::type_index(typeid(ConsensusToken)), SubscriptionKind::Direct, false} };
}
std::vector<TopicSpec> PendulumCartEpisode::output_topics() const { return { TopicSpec{output_topic_, std::type_index(typeid(ProprioToken))} }; }
ParamSchema PendulumCartEpisode::params_schema() const {
    return {
        {"brain_id", ParamMutability::ConstructionOnly, "Id of the PendulumCartBrain module this reads.", ParamValue{std::string("brain")}},
        {"meta_topic", ParamMutability::ConstructionOnly, "The fused vector (PendulumCartMeta's output); its fourth number is the pole rule's scaled surprise. One arrives a tick: it is this module's clock.", ParamValue{std::string("obs.pcart.meta")}},
        {"output_topic", ParamMutability::ConstructionOnly, "Output: one ProprioToken an episode: [rate-scale multiplier, mean look-ahead, mean squared command, share within the band, spikes, mean time down (s, -1 none), knocks ended, ticks].", ParamValue{std::string("episode.pcart")}},
        {"efolds", ParamMutability::ConstructionOnly, "Length of an episode, in the ticks a small lean takes to grow e-fold by the pole rule's own weights (about 0.3 s on the 0.30 m pole).", ParamValue{20.0}},
        {"band_deg", ParamMutability::ConstructionOnly, "The pole is up within this many degrees of upright, by the brain's own angle.", ParamValue{10.0}},
        {"spike_at", ParamMutability::ConstructionOnly, "Scaled rule surprise at or above which a tick is a spike (PendulumCartMeta's weight x clip).", ParamValue{2.0}},
        {"keep", ParamMutability::ConstructionOnly, "Episodes the snapshot lists.", ParamValue{int64_t{60}}},
    };
}
ParamMap PendulumCartEpisode::current_params() const {
    return {{"brain_id", ParamValue{brain_id_}}, {"meta_topic", ParamValue{meta_topic_}}, {"output_topic", ParamValue{output_topic_}},
            {"efolds", ParamValue{efolds_}}, {"band_deg", ParamValue{band_deg_}}, {"spike_at", ParamValue{spike_at_}}, {"keep", ParamValue{keep_}}};
}
void PendulumCartEpisode::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    apply_param(params, "brain_id",     [&](auto const& v){ brain_id_ = get_string(v, "brain_id"); });
    apply_param(params, "meta_topic",   [&](auto const& v){ meta_topic_ = get_string(v, "meta_topic"); });
    apply_param(params, "output_topic", [&](auto const& v){ output_topic_ = get_string(v, "output_topic"); });
    apply_param(params, "efolds",       [&](auto const& v){ efolds_ = std::max(1.0, get_double(v, "efolds")); });
    apply_param(params, "band_deg",     [&](auto const& v){ band_deg_ = get_double(v, "band_deg"); });
    apply_param(params, "spike_at",     [&](auto const& v){ spike_at_ = get_double(v, "spike_at"); });
    apply_param(params, "keep",         [&](auto const& v){ keep_ = std::max<int64_t>(1, get_int(v, "keep")); });
    sub_ids_.push_back(bus_->subscribe(meta_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const ConsensusToken>(p);
        if (!t) return;
        spike_now_ = t->fused_embedding.size() > 3 && t->fused_embedding[3] >= 0.999 * spike_at_; fresh_ = true;
    }));
}
void PendulumCartEpisode::start(body::PendulumCartBrain const& b) {
    open_ = false;
    if (b.learned() < 25) return;
    const double e = b.lean_efold_ticks();
    if (e <= 0) return;
    efold_ticks_ = e; len_ = std::max(1, static_cast<int>(std::lround(efolds_ * e)));
    setting_ = b.rate_scale(); n_ = up_n_ = spikes_ = down_sum_ = down_n_ = 0; effort_ = horizon_ = 0; open_ = true;
}
void PendulumCartEpisode::tick(uint64_t tick_id) {
    if (!fresh_) return;
    fresh_ = false; ++ticks_;
    const bool spike = spike_now_, onset = spike && !spike_prev_; spike_prev_ = spike; spike_now_ = false;
    const body::PendulumCartBrain* b = find_brain(brain_id_);
    if (!b || b->driver_code != 2) { open_ = false; knock_ = false; run_ = 0; return; }
    const int hz = std::max(1, static_cast<int>(std::lround(1.0 / b->tick_dt())));
    const bool up = std::abs(std::remainder(b->theta(), 2.0 * M_PI)) < band_deg_ / kDeg;
    const bool held = run_ >= hz;                          // before this tick: a full second within the band
    run_ = up ? run_ + 1 : 0;
    if (onset) ++spikes_total_;
    // a knock: a spike while the pole was held; its time down ends where the next full second within the band begins
    int64_t down = -1;
    if (!knock_ && spike && held) { knock_ = true; left_ = false; knock_t0_ = ticks_; }
    if (knock_) {
        if (!up) left_ = true;
        if (!left_ && ticks_ - knock_t0_ >= hz) down = 0;                              // it never left the band
        else if (left_ && run_ >= hz) down = ticks_ - hz + 1 - knock_t0_;
        if (down >= 0) { knock_ = false; knocks_.emplace_back(knock_t0_, down); down_total_ += double(down); }
    }
    // the episode
    if (open_ && b->rate_scale() != setting_) open_ = false;                           // the setting moved: that stretch is not one setting's
    if (!open_) { if (--wait_ <= 0) { wait_ = hz; start(*b); if (open_) wait_ = 0; } if (!open_) return; }
    ++n_; effort_ += b->sent() * b->sent(); horizon_ += b->horizon_now(); up_n_ += up; if (onset) ++spikes_;
    if (down >= 0) { down_sum_ += down; ++down_n_; }
    if (n_ < len_) return;
    Ep e; e.setting = setting_; e.horizon = horizon_ / double(n_); e.effort = effort_ / double(n_); e.up = double(up_n_) / double(n_);
    e.spikes = double(spikes_); e.down_s = down_n_ > 0 ? double(down_sum_) / double(down_n_) * b->tick_dt() : -1.0; e.knocks = double(down_n_); e.ticks = double(n_);
    eps_.push_back(e);
    Eigen::VectorXf v(kOut); v << float(e.setting), float(e.horizon), float(e.effort), float(e.up), float(e.spikes), float(e.down_s), float(e.knocks), float(e.ticks);
    auto t = std::make_shared<ProprioToken>();
    t->tick_id = tick_id; t->producer_id = std::string(id()); t->sensor = "pcart_episode"; t->values = v;
    bus_->publish(output_topic_, t);
    start(*b);
}
nlohmann::json PendulumCartEpisode::snapshot_state() const {
    nlohmann::json setting = nlohmann::json::array(), effort = nlohmann::json::array(), up = nlohmann::json::array(), spikes = nlohmann::json::array(), down = nlohmann::json::array();
    const size_t from = eps_.size() > static_cast<size_t>(keep_) ? eps_.size() - static_cast<size_t>(keep_) : 0;
    double m_effort = 0, m_up = 0;
    for (size_t i = from; i < eps_.size(); ++i) { auto const& e = eps_[i]; setting.push_back(e.setting); effort.push_back(e.effort); up.push_back(100.0 * e.up); spikes.push_back(e.spikes); down.push_back(e.down_s); m_effort += e.effort; m_up += e.up; }
    const double k = double(std::max<size_t>(1, eps_.size() - from));
    const body::PendulumCartBrain* b = find_brain(brain_id_);
    const double dt = b ? b->tick_dt() : 0.02;
    Ep last; if (!eps_.empty()) last = eps_.back();
    return {{"episodes", static_cast<int64_t>(eps_.size())}, {"episode_s", len_ * dt}, {"efold_s", efold_ticks_ * dt}, {"open", open_}, {"progress", len_ > 0 ? double(n_) / len_ : 0.0},
            {"setting_now", b ? b->rate_scale() : 1.0}, {"rate_scale_now", b ? b->spread(1) : 0.0}, {"horizon_now", b ? b->horizon_now() : 0},
            {"last_effort", last.effort}, {"last_up_pct", 100.0 * last.up}, {"last_spikes", last.spikes}, {"last_down_s", last.down_s},
            {"recent_effort", m_effort / k}, {"recent_up_pct", 100.0 * m_up / k},
            {"ep_setting", setting}, {"ep_effort", effort}, {"ep_up_pct", up}, {"ep_spikes", spikes}, {"ep_down_s", down},
            {"spikes", spikes_total_}, {"knocks", static_cast<int64_t>(knocks_.size())}, {"knock_open", knock_},
            {"knock_down_mean_s", knocks_.empty() ? 0.0 : down_total_ / double(knocks_.size()) * dt},
            {"knock_down_last_s", knocks_.empty() ? 0.0 : double(knocks_.back().second) * dt}, {"tick_dt", dt}};
}

}  // namespace ogma
