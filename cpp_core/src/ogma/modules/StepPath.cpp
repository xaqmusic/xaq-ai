// StepPath -- see the header.
#include "ogma/modules/StepPath.hpp"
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
    throw std::invalid_argument("StepPath: param '" + k + "' must be numeric");
}
std::string get_string(ParamValue const& v, std::string const& k) {
    if (auto p = std::get_if<std::string>(&v)) return *p;
    throw std::invalid_argument("StepPath: param '" + k + "' must be a string");
}
std::vector<double> vd(const Eigen::VectorXf& v) { return std::vector<double>(v.data(), v.data() + v.size()); }
} // namespace

StepPath::StepPath() = default;
StepPath::~StepPath() = default;
std::string_view StepPath::type_name() const { return "StepPath"; }

std::vector<TopicSpec> StepPath::input_topics() const {
    return {TopicSpec{reality_topic_, std::type_index(typeid(RealityToken)), SubscriptionKind::Direct, false},
            TopicSpec{outcome_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false}};
}
std::vector<TopicSpec> StepPath::output_topics() const {
    std::vector<TopicSpec> v{TopicSpec{output_topic_, std::type_index(typeid(ProprioToken))}};
    if (!outcome_out_topic_.empty()) v.push_back(TopicSpec{outcome_out_topic_, std::type_index(typeid(ProprioToken))});
    return v;
}

ParamSchema StepPath::params_schema() const {
    return {
        {"reality_topic", ParamMutability::ConstructionOnly, "The fast EPM whose winners' path is taken (RealityToken with winner_prototype): the stance EPM.", ParamValue{std::string("reality.stance.features")}},
        {"outcome_topic", ParamMutability::ConstructionOnly, "ProprioToken [26]: the stepper's step outcome, one per touch (PoseSequencer outcome_topic); each closes a step.", ParamValue{std::string("step.outcome")}},
        {"output_topic", ParamMutability::ConstructionOnly, "ProprioToken [(points + 1) * proto_dim + 3]: the step's path (the slow EPM's input, encoder jl_state).", ParamValue{std::string("reality.proprio.step_path")}},
        {"outcome_out_topic", ParamMutability::ConstructionOnly, "ProprioToken [7]: the same step's outcome [hang, touched, touch - predicted height (mm), log(1 + swing ticks), corrections (mm), log(1 + step ticks), visits], published with the path. \"\" = not published.", ParamValue{std::string("reality.proprio.step_path_outcome")}},
        {"points", ParamMutability::ConstructionOnly, "The path resampled, by visit order, to this many points.", ParamValue{int64_t{6}}},
        {"proto_dim", ParamMutability::ConstructionOnly, "The fast EPM's prototype width (its projection_dim); a token of another width is not taken (diag mismatch).", ParamValue{int64_t{128}}},
        {"max_visits", ParamMutability::HotMutable, "The most visits one step keeps (later ones are counted, not kept).", ParamValue{int64_t{2048}}},
        {"warmup", ParamMutability::HotMutable, "Nothing is published for the first this many steps (the normaliser is not yet a scale).", ParamValue{int64_t{20}}},
        {"freeze_after", ParamMutability::HotMutable, "The normaliser stops updating after this many steps (a frozen encoder: the slow EPM's nodes keep their meaning); 0 = never.", ParamValue{int64_t{1000}}},
    };
}

ParamMap StepPath::current_params() const {
    return {{"reality_topic", ParamValue{reality_topic_}}, {"outcome_topic", ParamValue{outcome_topic_}}, {"output_topic", ParamValue{output_topic_}},
            {"outcome_out_topic", ParamValue{outcome_out_topic_}}, {"points", ParamValue{int64_t(points_)}}, {"proto_dim", ParamValue{int64_t(proto_dim_)}},
            {"max_visits", ParamValue{int64_t(max_visits_)}}, {"warmup", ParamValue{int64_t(warmup_)}}, {"freeze_after", ParamValue{freeze_after_}}};
}

void StepPath::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    if (!bus_) throw std::invalid_argument("StepPath requires a non-null Bus");
    for (auto pr : std::initializer_list<std::pair<const char*, std::string*>>{
            {"reality_topic", &reality_topic_}, {"outcome_topic", &outcome_topic_}, {"output_topic", &output_topic_}, {"outcome_out_topic", &outcome_out_topic_}})
        apply_param(params, pr.first, [&](auto const& v){ *pr.second = get_string(v, pr.first); });
    apply_param(params, "points",    [&](auto const& v){ points_ = std::clamp(int(get_double(v, "points")), 2, 32); });
    apply_param(params, "proto_dim", [&](auto const& v){ proto_dim_ = std::max(1, int(get_double(v, "proto_dim"))); });
    for (auto const& k : {"max_visits", "warmup", "freeze_after"}) apply_param(params, k, [&](auto const& v){ on_param_change(k, v); });
    sub_ids_.push_back(bus_->subscribe(reality_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p){ handle_reality(p); }));
    sub_ids_.push_back(bus_->subscribe(outcome_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p){ handle_outcome(p); }));
}

void StepPath::on_param_change(std::string_view key, ParamValue const& value) {
    const std::string k(key);
    if      (k == "max_visits")   max_visits_ = std::max(1, int(get_double(value, k)));
    else if (k == "warmup")       warmup_ = std::max(0, int(get_double(value, k)));
    else if (k == "freeze_after") freeze_after_ = std::max<int64_t>(0, int64_t(get_double(value, k)));
    else throw std::invalid_argument("StepPath param '" + k + "' is ConstructionOnly or unknown");
}

void StepPath::handle_reality(MessagePtr p) {
    if (!input_allowed(p->producer_id)) return;
    auto rt = std::dynamic_pointer_cast<const RealityToken>(p);
    if (!rt || rt->winner_id < 0) return;                       // the EPM's no-input token: no observation this tick
    if (rt->winner_prototype.size() != proto_dim_) { ++mismatch_; return; }
    ++step_ticks_;
    if (!visit_id_.empty() && visit_id_.back() == rt->winner_id) return;   // a dwell: the same visit
    if (int(visit_id_.size()) >= max_visits_) { ++visits_over_; return; }
    visit_id_.push_back(rt->winner_id);
    visit_proto_.push_back(rt->winner_prototype);
}

void StepPath::handle_outcome(MessagePtr p) {
    if (!input_allowed(p->producer_id)) return;
    auto pt = std::dynamic_pointer_cast<const ProprioToken>(p);
    if (!pt || pt->values.size() < 26) return;
    auto const& v = pt->values;
    // [seq, leg, kind, touched, from x, from z, land x, land z, h_pred, h_touch, ticks, hang, moves x 7 (x, z)]
    double corr = 0.0;
    for (int m = 0; m < 7; ++m) corr += std::hypot(double(v[12 + 2 * m]), double(v[13 + 2 * m]));
    outcome_ = {v[11], v[3], float(1000.0 * (double(v[9]) - double(v[8]))), float(std::log1p(std::max(0.0, double(v[10])))), float(1000.0 * corr), 0.0f, 0.0f};
    outcome_fresh_ = true;
}

void StepPath::tick(uint64_t tick_id) {
    if (outcome_fresh_) { outcome_fresh_ = false; close_step(tick_id); }
}

void StepPath::close_step(uint64_t tick_id) {
    ++steps_;
    const int V = int(visit_id_.size());
    last_visits_ = V; last_ticks_ = step_ticks_;
    if (V == 0) { ++empty_; step_ticks_ = 0; visits_over_ = 0; return; }
    const int K = points_, P = proto_dim_;
    // the path, resampled by visit order
    std::vector<Eigen::VectorXf> pts(static_cast<size_t>(K));
    for (int k = 0; k < K; ++k) {
        const double t = (V == 1) ? 0.0 : double(k) * double(V - 1) / double(K - 1);
        const int a = std::min(int(std::floor(t)), V - 1), b = std::min(a + 1, V - 1);
        const float f = float(t - double(a));
        pts[size_t(k)] = (1.0f - f) * visit_proto_[size_t(a)] + f * visit_proto_[size_t(b)];
    }
    Eigen::VectorXf m = Eigen::VectorXf::Zero(P);
    for (auto const& q : pts) m += q;
    m /= float(K);
    double ss_shape = 0.0;
    for (auto const& q : pts) ss_shape += double((q - m).squaredNorm());
    const double msm = double(m.squaredNorm()) / P, mss = ss_shape / (double(K) * P);
    const double sv[2] = {std::log1p(double(V)), std::log1p(double(step_ticks_))};
    last_shape_rms_ = std::sqrt(mss);
    // the normaliser: 1 / n, held after freeze_after steps
    const bool frozen = freeze_after_ > 0 && n_ >= freeze_after_;
    if (!frozen) {
        ++n_;
        const double g = 1.0 / double(n_);
        ms_mean_ += g * (msm - ms_mean_); ms_shape_ += g * (mss - ms_shape_);
        for (int i = 0; i < 2; ++i) {
            const double d = sv[i] - s_mu_[i];
            s_mu_[i] += g * d;
            s_var_[i] = (n_ == 1) ? 1.0 : (1.0 - g) * (s_var_[i] + g * d * d);
        }
    }
    const std::string pid = id().empty() ? std::string("step_path") : std::string(id());
    if (n_ > warmup_) {
        const float rm = float(std::sqrt(std::max(ms_mean_, 1e-12))), rs = float(std::sqrt(std::max(ms_shape_, 1e-12)));
        const int D = out_dim();
        auto out = std::make_shared<ProprioToken>();
        out->tick_id = tick_id; out->producer_id = pid; out->sensor = "step_path";
        out->values = Eigen::VectorXf(D);
        out->values.segment(0, P) = m / rm;
        for (int k = 0; k < K; ++k) out->values.segment(P * (k + 1), P) = (pts[size_t(k)] - m) / rs;
        for (int i = 0; i < 2; ++i) out->values[(K + 1) * P + i] = float((sv[i] - s_mu_[i]) / std::sqrt(std::max(s_var_[i], 1e-9)));
        out->values[D - 1] = float(std::sqrt(double(D - 1)));
        bus_->publish(output_topic_, out);
        if (!outcome_out_topic_.empty()) {
            auto oc = std::make_shared<ProprioToken>();
            oc->tick_id = tick_id; oc->producer_id = pid; oc->sensor = "step_path_outcome";
            oc->values = Eigen::VectorXf(kOutcome);
            for (int i = 0; i < kOutcome; ++i) oc->values[i] = outcome_[size_t(i)];
            oc->values[5] = float(sv[1]); oc->values[6] = float(V);
            bus_->publish(outcome_out_topic_, oc);
        }
        ++published_;
    }
    visit_id_.clear(); visit_proto_.clear(); step_ticks_ = 0; visits_over_ = 0;
}

nlohmann::json StepPath::diag_snapshot() const {
    return nlohmann::json{{"steps", steps_}, {"published", published_}, {"empty", empty_}, {"mismatch", mismatch_},
                          {"open_visits", int(visit_id_.size())}, {"last_visits", last_visits_}, {"last_ticks", last_ticks_},
                          {"last_shape_rms", last_shape_rms_}, {"n", n_}, {"frozen", freeze_after_ > 0 && n_ >= freeze_after_},
                          {"rms_mean", std::sqrt(ms_mean_)}, {"rms_shape", std::sqrt(ms_shape_)}, {"dim", out_dim()}};
}
nlohmann::json StepPath::diag_lite() const {
    return nlohmann::json{{"steps", steps_}, {"last_visits", last_visits_}};
}

nlohmann::json StepPath::snapshot_state() const {
    nlohmann::json ep = nlohmann::json::object(), pr = nlohmann::json::array();
    for (auto const& q : visit_proto_) pr.push_back(vd(q));
    ep["visit_id"] = visit_id_; ep["visit_proto"] = pr; ep["step_ticks"] = step_ticks_; ep["visits_over"] = visits_over_;
    ep["outcome"] = outcome_; ep["outcome_fresh"] = outcome_fresh_;   // a touch heard after this tick, closed on the next
    return nlohmann::json{{"version", 1}, {"n", n_}, {"ms_mean", ms_mean_}, {"ms_shape", ms_shape_},
                          {"s_mu", {s_mu_[0], s_mu_[1]}}, {"s_var", {s_var_[0], s_var_[1]}},
                          {"steps", steps_}, {"published", published_}, {"empty", empty_}, {"mismatch", mismatch_},
                          {"persist", {{"episode", ep}}}};
}

void StepPath::restore_state(nlohmann::json const& s) {
    if (s.is_null() || s.empty()) return;
    if (s.value("version", 0) != 1) throw std::invalid_argument("StepPath::restore_state: unknown version");
    n_ = s.at("n").get<int64_t>(); ms_mean_ = s.at("ms_mean").get<double>(); ms_shape_ = s.at("ms_shape").get<double>();
    for (int i = 0; i < 2; ++i) { s_mu_[i] = s.at("s_mu").at(size_t(i)).get<double>(); s_var_[i] = s.at("s_var").at(size_t(i)).get<double>(); }
    steps_ = s.value("steps", int64_t{0}); published_ = s.value("published", int64_t{0});
    empty_ = s.value("empty", int64_t{0}); mismatch_ = s.value("mismatch", int64_t{0});
    visit_id_.clear(); visit_proto_.clear(); step_ticks_ = 0; visits_over_ = 0; outcome_fresh_ = false;
    // the open step is episode state: a learned-only restore (a new run, the body moved) drops persist.episode
    auto p = s.find("persist"); if (p == s.end() || !p->is_object()) return;
    auto e = p->find("episode"); if (e == p->end() || !e->is_object()) return;
    visit_id_ = e->value("visit_id", std::vector<int>{});
    for (auto const& q : e->value("visit_proto", nlohmann::json::array())) {
        const auto d = q.get<std::vector<double>>(); Eigen::VectorXf v(int(d.size()));
        for (int i = 0; i < int(d.size()); ++i) v[i] = float(d[size_t(i)]);
        visit_proto_.push_back(v);
    }
    if (visit_proto_.size() != visit_id_.size()) throw std::invalid_argument("StepPath::restore_state: inconsistent visits");
    step_ticks_ = e->value("step_ticks", int64_t{0}); visits_over_ = e->value("visits_over", int64_t{0});
    outcome_ = e->value("outcome", std::vector<float>{}); outcome_fresh_ = e->value("outcome_fresh", false) && int(outcome_.size()) == kOutcome;
}

} // namespace ogma
