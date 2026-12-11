// StepSensitivity -- see the header.
#include "ogma/modules/StepSensitivity.hpp"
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
    throw std::invalid_argument("StepSensitivity: param '" + k + "' must be numeric");
}
std::string get_string(ParamValue const& v, std::string const& k) {
    if (auto p = std::get_if<std::string>(&v)) return *p;
    throw std::invalid_argument("StepSensitivity: param '" + k + "' must be a string");
}
constexpr double kPi = 3.14159265358979323846;
double wrap(double a) { return std::remainder(a, 2.0 * kPi); }
} // namespace

StepSensitivity::StepSensitivity() = default;
StepSensitivity::~StepSensitivity() = default;
std::string_view StepSensitivity::type_name() const { return "StepSensitivity"; }

std::vector<TopicSpec> StepSensitivity::input_topics() const {
    std::vector<TopicSpec> v{TopicSpec{outcome_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false}};
    if (!support_topic_.empty()) v.push_back(TopicSpec{support_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false});
    if (!odom_topic_.empty())    v.push_back(TopicSpec{odom_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false});
    return v;
}
std::vector<TopicSpec> StepSensitivity::output_topics() const {
    if (output_topic_.empty()) return {};
    return {TopicSpec{output_topic_, std::type_index(typeid(ProprioToken))}};
}

ParamSchema StepSensitivity::params_schema() const {
    return {
        {"outcome_topic", ParamMutability::ConstructionOnly, "ProprioToken [26]: the stepper's step outcome, one per touch (PoseSequencer outcome_topic); each is one step.", ParamValue{std::string("step.outcome")}},
        {"support_topic", ParamMutability::ConstructionOnly, "ProprioToken [26]: SupportModel's support.state; the per-leg lift margins at [10 + 5 i] are the support channel. \"\" = no support channel (the default since 2026-11-30: two legs taking turns flip the margins between two poses every step while the body goes nowhere, and the channel hid that deadlock).", ParamValue{std::string("")}},
        {"odom_topic", ParamMutability::ConstructionOnly, "ProprioToken [x, y, yaw]: the sequencer's odometry (PoseSequencer odom_out_topic); the yaw and the place channels. \"\" = neither.", ParamValue{std::string("reality.proprio.odom_seq")}},
        {"output_topic", ParamMutability::ConstructionOnly, "ProprioToken [boredom, bored, episode_steps, e, d_margin, d_yaw, d_odom], once per step. \"\" = not published.", ParamValue{std::string("step.sensitivity")}},
        {"fast_rate", ParamMutability::HotMutable, "Per-step rate of the fast level of log(e) (0.3: about the last three steps).", ParamValue{0.3}},
        {"slow_rate", ParamMutability::HotMutable, "Per-step rate of the slow level and of the channel scales (0.03: about thirty steps); neither learns while bored.", ParamValue{0.03}},
        {"gate_ratio", ParamMutability::HotMutable, "Bored when the recent steps change this many times less than steps usually do (boredom >= log of it, nats).", ParamValue{4.0}},
        {"e_floor", ParamMutability::HotMutable, "Added to e before the log: below a thousandth of an ordinary step, changes are not told apart.", ParamValue{1e-3}},
        {"floor_margin_m", ParamMutability::HotMutable, "Resolution of the support channel (m): its scale never falls below it.", ParamValue{1e-4}},
        {"floor_yaw_rad", ParamMutability::HotMutable, "Resolution of the yaw channel (rad).", ParamValue{1e-3}},
        {"floor_odom_m", ParamMutability::HotMutable, "Resolution of the place channel (m).", ParamValue{1e-4}},
        {"window", ParamMutability::ConstructionOnly, "Each channel is the NET change over this many touches (4 = one gait cycle): a back-and-forth that returns in two or four steps cancels, as it does in the body's place.", ParamValue{int64_t{4}}},
        {"warmup", ParamMutability::HotMutable, "No step is called bored before this many steps have set the reference (the levels still run).", ParamValue{int64_t{10}}},
    };
}

ParamMap StepSensitivity::current_params() const {
    return {{"outcome_topic", ParamValue{outcome_topic_}}, {"support_topic", ParamValue{support_topic_}}, {"odom_topic", ParamValue{odom_topic_}},
            {"output_topic", ParamValue{output_topic_}}, {"fast_rate", ParamValue{fast_rate_}}, {"slow_rate", ParamValue{slow_rate_}},
            {"gate_ratio", ParamValue{gate_ratio_}}, {"e_floor", ParamValue{e_floor_}}, {"floor_margin_m", ParamValue{floor_[0]}},
            {"floor_yaw_rad", ParamValue{floor_[1]}}, {"floor_odom_m", ParamValue{floor_[2]}}, {"window", ParamValue{window_}}, {"warmup", ParamValue{warmup_}}};
}

void StepSensitivity::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    if (!bus_) throw std::invalid_argument("StepSensitivity requires a non-null Bus");
    for (auto pr : std::initializer_list<std::pair<const char*, std::string*>>{
            {"outcome_topic", &outcome_topic_}, {"support_topic", &support_topic_}, {"odom_topic", &odom_topic_}, {"output_topic", &output_topic_}})
        apply_param(params, pr.first, [&](auto const& v){ *pr.second = get_string(v, pr.first); });
    apply_param(params, "window", [&](auto const& v){ window_ = std::clamp<int64_t>(int64_t(get_double(v, "window")), 1, 64); });
    for (auto const& k : {"fast_rate", "slow_rate", "gate_ratio", "e_floor", "floor_margin_m", "floor_yaw_rad", "floor_odom_m", "warmup"})
        apply_param(params, k, [&](auto const& v){ on_param_change(k, v); });
    if (outcome_topic_.empty()) throw std::invalid_argument("StepSensitivity: outcome_topic must name the step outcome");
    sub_ids_.push_back(bus_->subscribe(outcome_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p){ handle_outcome(p); }));
    if (!support_topic_.empty()) sub_ids_.push_back(bus_->subscribe(support_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p){ handle_support(p); }));
    if (!odom_topic_.empty())    sub_ids_.push_back(bus_->subscribe(odom_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p){ handle_odom(p); }));
}

void StepSensitivity::on_param_change(std::string_view key, ParamValue const& value) {
    const std::string k(key);
    const double x = get_double(value, k);
    if      (k == "fast_rate")      fast_rate_ = std::clamp(x, 1e-4, 1.0);
    else if (k == "slow_rate")      slow_rate_ = std::clamp(x, 1e-5, 1.0);
    else if (k == "gate_ratio")     gate_ratio_ = std::max(1.0 + 1e-6, x);
    else if (k == "e_floor")        e_floor_ = std::max(1e-9, x);
    else if (k == "floor_margin_m") floor_[0] = std::max(1e-9, x);
    else if (k == "floor_yaw_rad")  floor_[1] = std::max(1e-9, x);
    else if (k == "floor_odom_m")   floor_[2] = std::max(1e-9, x);
    else if (k == "warmup")         warmup_ = std::max<int64_t>(0, int64_t(x));
    else throw std::invalid_argument("StepSensitivity param '" + k + "' is ConstructionOnly or unknown");
}

void StepSensitivity::handle_support(MessagePtr p) {
    if (!input_allowed(p->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
    if (!pt || pt->values.size() < 26) return;
    for (int i = 0; i < 4; ++i) margin_[size_t(i)] = double(pt->values[10 + 5 * i]);
    have_margin_ = true;
}

void StepSensitivity::handle_odom(MessagePtr p) {
    if (!input_allowed(p->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
    if (!pt || pt->values.size() < 3) return;
    ox_ = double(pt->values[0]); oy_ = double(pt->values[1]); oyaw_ = double(pt->values[2]);
    have_odom_ = true;
}

void StepSensitivity::handle_outcome(MessagePtr p) {
    if (!input_allowed(p->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
    if (!pt || pt->values.size() < 2) return;
    outcome_leg_ = int(std::lround(double(pt->values[1])));
    outcome_fresh_ = true;   // closed on the tick, against the latest support and odometry
}

void StepSensitivity::tick(uint64_t tick_id) {
    if (outcome_fresh_) { outcome_fresh_ = false; close_step(tick_id); }
}

void StepSensitivity::close_step(uint64_t tick_id) {
    ++steps_; last_leg_ = outcome_leg_;
    const Snap now_s{margin_, have_margin_, ox_, oy_, oyaw_, have_odom_};
    // the net change over the last `window` touches, per channel present at both ends
    std::array<double, kChannels> d{}; std::array<bool, kChannels> has{};
    if (int64_t(hist_.size()) >= window_) {
        const Snap& b = hist_.front();
        if (now_s.have_margin && b.have_margin) {
            double s = 0.0; for (int i = 0; i < 4; ++i) { const double q = now_s.margin[size_t(i)] - b.margin[size_t(i)]; s += q * q; }
            d[0] = std::sqrt(s); has[0] = true;
        }
        if (now_s.have_odom && b.have_odom) {
            d[1] = std::abs(wrap(now_s.oyaw - b.oyaw)); has[1] = true;
            d[2] = std::hypot(now_s.ox - b.ox, now_s.oy - b.oy); has[2] = true;
        }
    }
    hist_.push_back(now_s);
    while (int64_t(hist_.size()) > window_) hist_.pop_front();
    int n = 0; for (int c = 0; c < kChannels; ++c) n += has[size_t(c)] ? 1 : 0;
    if (n == 0) return;   // nothing to compare yet: fewer than `window` touches, or no channel heard
    d_last_ = d;
    // the scales: first sight of a channel sets its scale (the offline replay's convention)
    if (!have_ref_) for (int c = 0; c < kChannels; ++c) scale_[size_t(c)] = std::max(d[size_t(c)], floor_[size_t(c)]);
    double e = 0.0;
    for (int c = 0; c < kChannels; ++c) if (has[size_t(c)]) e += d[size_t(c)] / std::max(scale_[size_t(c)], floor_[size_t(c)]);
    e /= double(n); e_last_ = e;
    const double le = std::log(e + e_floor_), gate = std::log(gate_ratio_);
    if (!have_ref_) { fast_ = slow_ = le; have_ref_ = true; }
    else {
        fast_ += fast_rate_ * (le - fast_);
        if (slow_ - fast_ < gate) {   // the reference learns only from steps that are not bored
            slow_ += slow_rate_ * (le - slow_);
            for (int c = 0; c < kChannels; ++c)
                if (has[size_t(c)]) scale_[size_t(c)] = std::max(floor_[size_t(c)], scale_[size_t(c)] + slow_rate_ * (d[size_t(c)] - scale_[size_t(c)]));
        }
    }
    const bool now = steps_ > warmup_ && (slow_ - fast_) >= gate;
    if (now) {
        if (!bored_) { ++episodes_; ep_len_ = 0; ep_legs_ = 0; }
        ++ep_len_; ++bored_steps_; ep_max_ = std::max(ep_max_, ep_len_);
        if (last_leg_ >= 0 && last_leg_ < 4) ep_legs_ |= 1 << last_leg_;
        ep_legs_last_ = ep_legs_;
    } else ep_len_ = 0;
    bored_ = now;
    if (!output_topic_.empty()) {
        auto out = std::make_shared<ProprioToken>();
        out->tick_id = tick_id; out->producer_id = id().empty() ? std::string("step_sensitivity") : std::string(id()); out->sensor = "step_sensitivity";
        out->values = Eigen::VectorXf(kOut);
        out->values[0] = float(slow_ - fast_); out->values[1] = bored_ ? 1.0f : 0.0f; out->values[2] = float(ep_len_); out->values[3] = float(e);
        for (int c = 0; c < kChannels; ++c) out->values[4 + c] = float(d[size_t(c)]);
        bus_->publish(output_topic_, out);
    }
}

nlohmann::json StepSensitivity::diag_snapshot() const {
    return nlohmann::json{{"steps", steps_}, {"boredom", slow_ - fast_}, {"bored", bored_}, {"episodes", episodes_},
                          {"bored_steps", bored_steps_}, {"ep_len", ep_len_}, {"ep_max", ep_max_}, {"ep_legs", ep_legs_last_},
                          {"e", e_last_}, {"d", {d_last_[0], d_last_[1], d_last_[2]}}, {"scale", {scale_[0], scale_[1], scale_[2]}},
                          {"fast", fast_}, {"slow", slow_}, {"leg", last_leg_}, {"have", {have_margin_, have_odom_}}};
}
nlohmann::json StepSensitivity::diag_lite() const {
    return nlohmann::json{{"boredom", slow_ - fast_}, {"bored", bored_}};
}

nlohmann::json StepSensitivity::snapshot_state() const {
    nlohmann::json h = nlohmann::json::array();
    for (auto const& q : hist_) h.push_back({{"m", q.margin}, {"hm", q.have_margin}, {"o", {q.ox, q.oy, q.oyaw}}, {"ho", q.have_odom}});
    nlohmann::json ep{{"hist", h}, {"fast", fast_}, {"bored", bored_}, {"ep_len", ep_len_}, {"ep_legs", ep_legs_}, {"outcome_fresh", outcome_fresh_}, {"outcome_leg", outcome_leg_}};
    return nlohmann::json{{"version", 2}, {"have_ref", have_ref_}, {"slow", slow_}, {"scale", scale_},
                          {"steps", steps_}, {"episodes", episodes_}, {"bored_steps", bored_steps_}, {"ep_max", ep_max_},
                          {"persist", {{"episode", ep}}}};
}

void StepSensitivity::restore_state(nlohmann::json const& s) {
    if (s.is_null() || s.empty()) return;
    if (s.value("version", 0) != 2) throw std::invalid_argument("StepSensitivity::restore_state: unknown version");
    have_ref_ = s.at("have_ref").get<bool>(); slow_ = s.at("slow").get<double>();
    scale_ = s.at("scale").get<std::array<double, kChannels>>();
    steps_ = s.value("steps", int64_t{0}); episodes_ = s.value("episodes", int64_t{0});
    bored_steps_ = s.value("bored_steps", int64_t{0}); ep_max_ = s.value("ep_max", int64_t{0});
    // episode state: a learned-only restore (a new run, the body moved) drops persist.episode -- the fast level starts at
    // the reference (not bored), and the window refills from the next touches
    hist_.clear(); fast_ = slow_; bored_ = false; ep_len_ = 0; ep_legs_ = 0; outcome_fresh_ = false;
    auto p = s.find("persist"); if (p == s.end() || !p->is_object()) return;
    auto e = p->find("episode"); if (e == p->end() || !e->is_object()) return;
    if (auto h = e->find("hist"); h != e->end() && h->is_array())
        for (auto const& q : *h) {
            const auto o = q.at("o").get<std::array<double, 3>>();
            hist_.push_back(Snap{q.at("m").get<std::array<double, 4>>(), q.at("hm").get<bool>(), o[0], o[1], o[2], q.at("ho").get<bool>()});
        }
    fast_ = e->value("fast", slow_); bored_ = e->value("bored", false);
    ep_len_ = e->value("ep_len", int64_t{0}); ep_legs_ = e->value("ep_legs", 0);
    outcome_fresh_ = e->value("outcome_fresh", false); outcome_leg_ = e->value("outcome_leg", -1);
}

} // namespace ogma
