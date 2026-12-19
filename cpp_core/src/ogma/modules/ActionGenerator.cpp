// SPDX-License-Identifier: AGPL-3.0-or-later
#include "ogma/modules/ActionGenerator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <typeindex>

#include <nlohmann/json.hpp>

namespace ogma {

namespace {

template <typename Fn>
void apply_param(ParamMap const& params, std::string const& key, Fn&& fn) {
    auto it = params.find(key);
    if (it != params.end()) fn(it->second);
}
double get_double(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<double>(&v))  return *p;
    if (auto p = std::get_if<int64_t>(&v)) return double(*p);
    throw std::invalid_argument("ActionGenerator param '" + key + "' must be numeric");
}
int64_t get_int(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<int64_t>(&v)) return *p;
    if (auto p = std::get_if<double>(&v))  return int64_t(*p);
    throw std::invalid_argument("ActionGenerator param '" + key + "' must be integer");
}
bool get_bool(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<bool>(&v))    return *p;
    if (auto p = std::get_if<int64_t>(&v)) return *p != 0;
    throw std::invalid_argument("ActionGenerator param '" + key + "' must be a bool");
}
std::string get_string(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<std::string>(&v)) return *p;
    throw std::invalid_argument("ActionGenerator param '" + key + "' must be a string");
}
std::vector<double> get_doubles(ParamValue const& v, std::string const& key) {
    if (auto p = std::get_if<std::vector<double>>(&v)) return *p;
    if (auto p = std::get_if<double>(&v))  return {*p};
    if (auto p = std::get_if<int64_t>(&v)) return {double(*p)};
    throw std::invalid_argument("ActionGenerator param '" + key + "' must be a list of numbers");
}
std::vector<double> to_vec(Eigen::VectorXd const& v) { return std::vector<double>(v.data(), v.data() + v.size()); }

}  // namespace

// ---- ActionGenerator --------------------------------------------------------------------------------------------------
Eigen::Vector3d ActionGenerator::features(double setting, bool log_action) {
    const double x = log_action ? std::log(setting) : setting;
    return Eigen::Vector3d(1.0, x, x * x);
}
std::vector<TopicSpec> ActionGenerator::input_topics() const {
    std::vector<TopicSpec> v{TopicSpec{target_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false}};
    if (action_topic_ != target_topic_) v.push_back(TopicSpec{action_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false});
    if (!reality_topic_.empty()) v.push_back(TopicSpec{reality_topic_, std::type_index(typeid(RealityToken)), SubscriptionKind::Direct, false});
    return v;
}
std::vector<TopicSpec> ActionGenerator::output_topics() const { return {TopicSpec{output_topic_, std::type_index(typeid(ProprioToken))}}; }
ParamSchema ActionGenerator::params_schema() const {
    return {
        {"reality_topic", ParamMutability::ConstructionOnly, "The EPM whose nodes are the situations (its RealityToken topic): one model per node. Empty = one model for every situation.", ParamValue{std::string("")}},
        {"target_topic", ParamMutability::ConstructionOnly, "ProprioToken topic carrying the outcomes. One token is one sample.", ParamValue{std::string("")}},
        {"target_indices", ParamMutability::ConstructionOnly, "Which values of the outcome token the model predicts, in order.", ParamValue{std::vector<double>{}}},
        {"target_log", ParamMutability::ConstructionOnly, "Per target, 1 = model its logarithm (a positive, heavy-tailed outcome). Empty = none.", ParamValue{std::vector<double>{}}},
        {"action_topic", ParamMutability::ConstructionOnly, "ProprioToken topic carrying the setting. Empty = the outcome token itself carries it.", ParamValue{std::string("")}},
        {"action_index", ParamMutability::ConstructionOnly, "Which value of the action token is the setting.", ParamValue{int64_t{0}}},
        {"action_log", ParamMutability::ConstructionOnly, "Model the outcomes as a quadratic in the setting's logarithm (the setting must be positive).", ParamValue{true}},
        {"output_topic", ParamMutability::ConstructionOnly, "Published ProprioToken, the current situation's model: [n, F, T, log_flag, W (T rows of F), P (F x F), s2 (T), the last sample (T)]. Empty = model.<id>.", ParamValue{std::string("")}},
        {"forget", ParamMutability::HotMutable, "Forgetting factor of the recursive least squares, per sample (1 = none). Below 1 the model follows a first level that is still changing.", ParamValue{1.0}},
        {"prior_var", ParamMutability::ConstructionOnly, "Prior variance of each weight, and the cap the covariance is held under while forgetting.", ParamValue{100.0}},
        {"warmup", ParamMutability::ConstructionOnly, "Samples a model takes before its predictions are scored.", ParamValue{int64_t{3}}},
    };
}
ParamMap ActionGenerator::current_params() const {
    std::vector<double> ti(target_idx_.begin(), target_idx_.end()), tl(target_log_.begin(), target_log_.end());
    return {{"reality_topic", ParamValue{reality_topic_}}, {"target_topic", ParamValue{target_topic_}}, {"target_indices", ParamValue{ti}}, {"target_log", ParamValue{tl}},
            {"action_topic", ParamValue{action_topic_ == target_topic_ ? std::string("") : action_topic_}}, {"action_index", ParamValue{int64_t{action_index_}}},
            {"action_log", ParamValue{action_log_}}, {"output_topic", ParamValue{output_topic_}}, {"forget", ParamValue{forget_}}, {"prior_var", ParamValue{prior_var_}},
            {"warmup", ParamValue{warmup_}}};
}
void ActionGenerator::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    apply_param(params, "reality_topic",  [&](auto const& v){ reality_topic_ = get_string(v, "reality_topic"); });
    apply_param(params, "target_topic",   [&](auto const& v){ target_topic_ = get_string(v, "target_topic"); });
    apply_param(params, "target_indices", [&](auto const& v){ target_idx_.clear(); for (double d : get_doubles(v, "target_indices")) target_idx_.push_back(int(std::lround(d))); });
    apply_param(params, "target_log",     [&](auto const& v){ target_log_.clear(); for (double d : get_doubles(v, "target_log")) target_log_.push_back(d != 0.0); });
    apply_param(params, "action_topic",   [&](auto const& v){ action_topic_ = get_string(v, "action_topic"); });
    apply_param(params, "action_index",   [&](auto const& v){ action_index_ = int(std::max<int64_t>(0, get_int(v, "action_index"))); });
    apply_param(params, "action_log",     [&](auto const& v){ action_log_ = get_bool(v, "action_log"); });
    apply_param(params, "output_topic",   [&](auto const& v){ output_topic_ = get_string(v, "output_topic"); });
    apply_param(params, "forget",         [&](auto const& v){ forget_ = std::min(1.0, std::max(0.5, get_double(v, "forget"))); });
    apply_param(params, "prior_var",      [&](auto const& v){ prior_var_ = std::max(1e-6, get_double(v, "prior_var")); });
    apply_param(params, "warmup",         [&](auto const& v){ warmup_ = std::max<int64_t>(0, get_int(v, "warmup")); });
    if (target_topic_.empty()) throw std::invalid_argument("ActionGenerator: target_topic is required");
    if (target_idx_.empty()) throw std::invalid_argument("ActionGenerator: target_indices is required");
    for (int i : target_idx_) if (i < 0) throw std::invalid_argument("ActionGenerator: target_indices must be >= 0");
    if (action_topic_.empty()) action_topic_ = target_topic_;
    if (output_topic_.empty()) output_topic_ = "model." + std::string(id());
    target_log_.resize(target_idx_.size(), 0);
    const size_t T = target_idx_.size();
    mse_.assign(T, 0.0); base_mean_.assign(T, 0.0); base_pers_.assign(T, 0.0); nis_.assign(T, 0.0);
    g_mean_ = Eigen::VectorXd::Zero(int(T)); last_ = g_mean_; last_pred_ = g_mean_; last_y_ = g_mean_;

    if (!reality_topic_.empty())
        sub_ids_.push_back(bus_->subscribe(reality_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
            auto t = std::dynamic_pointer_cast<const RealityToken>(p);
            if (!t) return;
            winner_ = t->winner_id;
            for (int k : t->pruned_ids) models_.erase(k);
        }));
    if (action_topic_ != target_topic_)
        sub_ids_.push_back(bus_->subscribe(action_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
            auto t = std::dynamic_pointer_cast<const ProprioToken>(p);
            if (!t || t->values.size() <= action_index_) return;
            action_ = t->values[action_index_]; have_action_ = true;
        }));
    sub_ids_.push_back(bus_->subscribe(target_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const ProprioToken>(p);
        if (t) sample(t->values, t->tick_id);
    }));
}
void ActionGenerator::on_param_change(std::string_view key, ParamValue const& value) {
    if (key == "forget") forget_ = std::min(1.0, std::max(0.5, get_double(value, "forget")));
}
ActionGenerator::Model& ActionGenerator::model_of(int node) {
    auto it = models_.find(node);
    if (it != models_.end()) return it->second;
    Model m; const int T = int(target_idx_.size());
    m.W = Eigen::MatrixXd::Zero(T, kF); m.W.col(0) = g_mean_;      // a new situation starts from what is usual
    m.P = prior_var_ * Eigen::Matrix3d::Identity(); m.s2 = Eigen::VectorXd::Zero(T);
    return models_.emplace(node, std::move(m)).first->second;
}
void ActionGenerator::sample(Eigen::VectorXf const& values, uint64_t tick_id) {
    const int T = int(target_idx_.size());
    double u = action_;
    if (action_topic_ == target_topic_) { if (values.size() <= action_index_) { ++skipped_; return; } u = values[action_index_]; }
    else if (!have_action_) { ++skipped_; return; }
    if (!std::isfinite(u) || (action_log_ && u <= 0.0)) { ++skipped_; return; }
    Eigen::VectorXd y(T);
    for (int j = 0; j < T; ++j) {
        if (values.size() <= target_idx_[size_t(j)]) { ++skipped_; return; }
        const double v = values[target_idx_[size_t(j)]];
        y[j] = target_log_[size_t(j)] ? std::log(std::max(v, 1e-9)) : v;
        if (!std::isfinite(y[j])) { ++skipped_; return; }
    }
    const int node = reality_topic_.empty() ? -1 : winner_;
    Model& m = model_of(node);
    const Eigen::Vector3d f = features(u, action_log_);
    const Eigen::VectorXd pred = m.W * f;
    const Eigen::Vector3d Pf = m.P * f;
    const double q = f.dot(Pf);                                    // the regressors' share of the predictive variance
    const Eigen::VectorXd e = y - pred;
    // graded before it is learned from
    if (m.n >= double(warmup_) && have_last_) {
        ++scored_;
        for (int j = 0; j < T; ++j) {
            mse_[size_t(j)] += e[j] * e[j];
            base_mean_[size_t(j)] += (y[j] - g_mean_[j]) * (y[j] - g_mean_[j]);
            base_pers_[size_t(j)] += (y[j] - last_[j]) * (y[j] - last_[j]);
            nis_[size_t(j)] += e[j] * e[j] / std::max(1e-12, m.s2[j] * (1.0 + q));
        }
    }
    // recursive least squares, the regressors shared by every outcome
    const Eigen::Vector3d K = Pf / (forget_ + q);
    m.W += e * K.transpose();
    m.P = (m.P - K * Pf.transpose()) / forget_;
    m.P = 0.5 * (m.P + m.P.transpose()).eval();
    const double top = m.P.diagonal().maxCoeff();
    if (top > prior_var_) m.P *= prior_var_ / top;                  // forgetting with no excitation must not wind the covariance up
    const double g = std::max(1.0 / (m.n + 1.0), 0.05);
    for (int j = 0; j < T; ++j) m.s2[j] += g * (e[j] * e[j] / (1.0 + q) - m.s2[j]);
    m.n += 1.0;
    g_n_ += 1.0; g_mean_ += (y - g_mean_) / g_n_;
    last_ = y; have_last_ = true; ++samples_;
    last_action_ = u; last_pred_ = pred; last_y_ = y;
    { std::vector<double> r{u}; for (int j = 0; j < T; ++j) r.push_back(y[j]); for (int j = 0; j < T; ++j) r.push_back(pred[j]);
      recent_.push_back(std::move(r)); if (recent_.size() > 240) recent_.erase(recent_.begin()); }

    Eigen::VectorXf out(kHeader + T * kF + kF * kF + T + T);
    int i = 0;
    out[i++] = float(m.n); out[i++] = float(kF); out[i++] = float(T); out[i++] = action_log_ ? 1.0f : 0.0f;
    for (int j = 0; j < T; ++j) for (int k = 0; k < kF; ++k) out[i++] = float(m.W(j, k));
    for (int r = 0; r < kF; ++r) for (int c = 0; c < kF; ++c) out[i++] = float(m.P(r, c));
    for (int j = 0; j < T; ++j) out[i++] = float(m.s2[j]);
    for (int j = 0; j < T; ++j) out[i++] = float(y[j]);            // the sample itself: what the first level just did
    auto t = std::make_shared<ProprioToken>();
    t->tick_id = tick_id; t->producer_id = std::string(id()); t->sensor = "action_model"; t->values = out;
    bus_->publish(output_topic_, t);
}
nlohmann::json ActionGenerator::snapshot_state() const {
    nlohmann::json j = {{"samples", samples_}, {"skipped", skipped_}, {"scored", scored_}, {"models", static_cast<int64_t>(models_.size())},
                        {"node", reality_topic_.empty() ? -1 : winner_}, {"last_action", last_action_}, {"last_pred", to_vec(last_pred_)}, {"last_outcome", to_vec(last_y_)},
                        {"mse", nlohmann::json::array()}, {"mse_mean_baseline", nlohmann::json::array()}, {"mse_persistence", nlohmann::json::array()}, {"nis", nlohmann::json::array()}};
    for (int t = 0; t < targets(); ++t) { j["mse"].push_back(mse(t)); j["mse_mean_baseline"].push_back(mse_mean_baseline(t)); j["mse_persistence"].push_back(mse_persistence(t)); j["nis"].push_back(nis(t)); }
    const int node = reality_topic_.empty() ? -1 : winner_;
    auto it = models_.find(node);
    if (it != models_.end()) {
        Model const& m = it->second;
        j["n"] = m.n; j["s2"] = to_vec(m.s2);
        nlohmann::json w = nlohmann::json::array(), ext = nlohmann::json::array();
        for (int t = 0; t < targets(); ++t) {
            w.push_back({m.W(t, 0), m.W(t, 1), m.W(t, 2)});
            // the quadratic's own extremum, as a setting (0 = none: the curvature is flat)
            const double c = m.W(t, 2), x = std::abs(c) > 1e-12 ? -m.W(t, 1) / (2.0 * c) : 0.0;
            ext.push_back(std::abs(c) > 1e-12 ? (action_log_ ? std::exp(std::max(-20.0, std::min(20.0, x))) : x) : 0.0);
        }
        j["weights"] = w; j["extremum"] = ext;
        j["P"] = std::vector<double>(m.P.data(), m.P.data() + 9);
    }
    j["action_log"] = action_log_; j["target_log"] = std::vector<int>(target_log_.begin(), target_log_.end());
    j["forget"] = forget_; j["recent"] = recent_;
    return j;
}

// ---- PosteriorSelector ------------------------------------------------------------------------------------------------
std::vector<TopicSpec> PosteriorSelector::input_topics() const {
    return {TopicSpec{model_topic_, std::type_index(typeid(ProprioToken)), SubscriptionKind::Direct, false}};
}
std::vector<TopicSpec> PosteriorSelector::output_topics() const { return {TopicSpec{output_topic_, std::type_index(typeid(ProprioToken))}}; }
ParamSchema PosteriorSelector::params_schema() const {
    return {
        {"model_topic", ParamMutability::ConstructionOnly, "The ActionGenerator's model topic.", ParamValue{std::string("")}},
        {"output_topic", ParamMutability::ConstructionOnly, "Published ProprioToken when enabled: [setting, drawn best, admissible settings, samples]. Empty = action.<id>.", ParamValue{std::string("")}},
        {"enabled", ParamMutability::HotMutable, "The lever. Off: nothing is published; the snapshot reports what would have been chosen.", ParamValue{false}},
        {"primary_index", ParamMutability::ConstructionOnly, "The outcome held first, as an index into the generator's targets. -1 = none.", ParamValue{int64_t{0}}},
        {"primary_sign", ParamMutability::ConstructionOnly, "+1: more of the primary is better; -1: less.", ParamValue{1.0}},
        {"secondary_index", ParamMutability::ConstructionOnly, "The outcome descended among the settings that hold the primary, as an index into the generator's targets.", ParamValue{int64_t{1}}},
        {"secondary_sign", ParamMutability::HotMutable, "-1: less of the secondary is better; +1: more (the wrong-sign control).", ParamValue{-1.0}},
        {"lo", ParamMutability::HotMutable, "The lowest setting considered.", ParamValue{1.0 / 32.0}},
        {"hi", ParamMutability::HotMutable, "The highest setting considered.", ParamValue{4.0}},
        {"grid", ParamMutability::ConstructionOnly, "Settings considered between lo and hi (evenly in the logarithm when the model is in the logarithm).", ParamValue{int64_t{33}}},
        {"start", ParamMutability::HotMutable, "The setting in force before the first choice. Changed live, it is the setting in force from now (something else moved the handle).", ParamValue{1.0}},
        {"max_step_octaves", ParamMutability::HotMutable, "The most the setting moves in one choice, in octaves (in the setting's own units when the model is not in the logarithm).", ParamValue{1.0}},
        {"tolerance", ParamMutability::HotMutable, "A setting holds the primary if its drawn value is within this many standard deviations (of the model's own prediction there) of the drawn best.", ParamValue{1.0}},
        {"draw", ParamMutability::HotMutable, "Scale of the draw from the posterior. 1 = a draw from the posterior itself; 0 = the mean model (no search).", ParamValue{1.0}},
        {"draws", ParamMutability::HotMutable, "Hypotheses drawn at each choice. Above 1, each votes for one step down, staying, or one step up, and the setting moves by the mean vote: disagreeing draws cancel, agreeing draws move it. 1 = one hypothesis, followed toward its best on the whole grid.", ParamValue{int64_t{1}}},
        {"width_from_primary", ParamMutability::HotMutable, "The largest step follows the primary's own error: max_step_octaves times |primary_target - the primary's last sample| / primary_span (clipped to 1), never under min_step_octaves. Off: the largest step is max_step_octaves.", ParamValue{false}},
        {"primary_target", ParamMutability::ConstructionOnly, "What is predicted of the primary (the pole is up: 1).", ParamValue{1.0}},
        {"primary_span", ParamMutability::ConstructionOnly, "The primary's error at which the search is at its widest.", ParamValue{1.0}},
        {"min_step_octaves", ParamMutability::HotMutable, "With width_from_primary: the largest step is never under this (the movement the model learns from).", ParamValue{0.0}},
        {"seed", ParamMutability::ConstructionOnly, "Seed of the draws.", ParamValue{int64_t{0}}},
    };
}
ParamMap PosteriorSelector::current_params() const {
    return {{"model_topic", ParamValue{model_topic_}}, {"output_topic", ParamValue{output_topic_}}, {"enabled", ParamValue{enabled_}},
            {"primary_index", ParamValue{int64_t{primary_}}}, {"primary_sign", ParamValue{primary_sign_}}, {"secondary_index", ParamValue{int64_t{secondary_}}},
            {"secondary_sign", ParamValue{secondary_sign_}}, {"lo", ParamValue{lo_}}, {"hi", ParamValue{hi_}}, {"grid", ParamValue{int64_t{grid_}}}, {"start", ParamValue{start_}},
            {"max_step_octaves", ParamValue{max_step_}}, {"tolerance", ParamValue{tolerance_}}, {"draw", ParamValue{draw_}}, {"draws", ParamValue{int64_t{draws_}}}, {"width_from_primary", ParamValue{width_from_primary_}}, {"primary_target", ParamValue{primary_target_}},
            {"primary_span", ParamValue{primary_span_}}, {"min_step_octaves", ParamValue{min_step_}}, {"seed", ParamValue{seed_}}};
}
void PosteriorSelector::on_setup(Bus* bus, ParamMap const& params) {
    bus_ = bus;
    apply_param(params, "model_topic",      [&](auto const& v){ model_topic_ = get_string(v, "model_topic"); });
    apply_param(params, "output_topic",     [&](auto const& v){ output_topic_ = get_string(v, "output_topic"); });
    apply_param(params, "enabled",          [&](auto const& v){ enabled_ = get_bool(v, "enabled"); });
    apply_param(params, "primary_index",    [&](auto const& v){ primary_ = int(get_int(v, "primary_index")); });
    apply_param(params, "primary_sign",     [&](auto const& v){ primary_sign_ = get_double(v, "primary_sign") < 0 ? -1.0 : 1.0; });
    apply_param(params, "secondary_index",  [&](auto const& v){ secondary_ = int(get_int(v, "secondary_index")); });
    apply_param(params, "secondary_sign",   [&](auto const& v){ secondary_sign_ = get_double(v, "secondary_sign") < 0 ? -1.0 : 1.0; });
    apply_param(params, "lo",               [&](auto const& v){ lo_ = get_double(v, "lo"); });
    apply_param(params, "hi",               [&](auto const& v){ hi_ = get_double(v, "hi"); });
    apply_param(params, "grid",             [&](auto const& v){ grid_ = int(std::max<int64_t>(2, get_int(v, "grid"))); });
    apply_param(params, "start",            [&](auto const& v){ start_ = get_double(v, "start"); });
    apply_param(params, "max_step_octaves", [&](auto const& v){ max_step_ = std::max(0.0, get_double(v, "max_step_octaves")); });
    apply_param(params, "tolerance",        [&](auto const& v){ tolerance_ = std::max(0.0, get_double(v, "tolerance")); });
    apply_param(params, "draw",             [&](auto const& v){ draw_ = std::max(0.0, get_double(v, "draw")); });
    apply_param(params, "draws",            [&](auto const& v){ draws_ = int(std::max<int64_t>(1, get_int(v, "draws"))); });
    apply_param(params, "width_from_primary", [&](auto const& v){ width_from_primary_ = get_bool(v, "width_from_primary"); });
    apply_param(params, "primary_target",   [&](auto const& v){ primary_target_ = get_double(v, "primary_target"); });
    apply_param(params, "primary_span",     [&](auto const& v){ primary_span_ = std::max(1e-9, get_double(v, "primary_span")); });
    apply_param(params, "min_step_octaves", [&](auto const& v){ min_step_ = std::max(0.0, get_double(v, "min_step_octaves")); });
    apply_param(params, "seed",             [&](auto const& v){ seed_ = get_int(v, "seed"); });
    if (model_topic_.empty()) throw std::invalid_argument("PosteriorSelector: model_topic is required");
    if (!(hi_ > lo_)) throw std::invalid_argument("PosteriorSelector: hi must be above lo");
    if (output_topic_.empty()) output_topic_ = "action." + std::string(id());
    rng_.seed(static_cast<uint64_t>(seed_) * 0x9E3779B97F4A7C15ull + 0x5851F42D4C957F2Dull);
    setting_ = drawn_best_ = mean_best_ = start_;
    sub_ids_.push_back(bus_->subscribe(model_topic_, SubscriptionKind::Direct, [this](std::string_view, MessagePtr p) {
        auto t = std::dynamic_pointer_cast<const ProprioToken>(p);
        if (t) choose(t->values, t->tick_id);
    }));
}
void PosteriorSelector::on_param_change(std::string_view key, ParamValue const& value) {
    if (key == "enabled") enabled_ = get_bool(value, "enabled");
    else if (key == "secondary_sign") secondary_sign_ = get_double(value, "secondary_sign") < 0 ? -1.0 : 1.0;
    else if (key == "max_step_octaves") max_step_ = std::max(0.0, get_double(value, "max_step_octaves"));
    else if (key == "tolerance") tolerance_ = std::max(0.0, get_double(value, "tolerance"));
    else if (key == "draw") draw_ = std::max(0.0, get_double(value, "draw"));
    else if (key == "draws") draws_ = int(std::max<int64_t>(1, get_int(value, "draws")));
    else if (key == "width_from_primary") width_from_primary_ = get_bool(value, "width_from_primary");
    else if (key == "min_step_octaves") min_step_ = std::max(0.0, get_double(value, "min_step_octaves"));
    else if (key == "lo") { const double v = get_double(value, "lo"); if (v < hi_) lo_ = v; }
    else if (key == "hi") { const double v = get_double(value, "hi"); if (v > lo_) hi_ = v; }
    else if (key == "start") { start_ = get_double(value, "start"); setting_ = start_; }
}
void PosteriorSelector::choose(Eigen::VectorXf const& m, uint64_t tick_id) {
    const int H = ActionGenerator::kHeader, F = ActionGenerator::kF;
    if (m.size() < H) { ++bad_; return; }
    const int T = int(std::lround(m[2]));
    if (int(std::lround(m[1])) != F || T < 1 || m.size() < H + T * F + F * F + T || secondary_ < 0 || secondary_ >= T || primary_ >= T) { ++bad_; return; }
    const bool lg = m[3] != 0.0f;
    if (lg && lo_ <= 0.0) { ++bad_; return; }
    auto W = [&](int j) { return Eigen::Vector3d(m[H + j * F], m[H + j * F + 1], m[H + j * F + 2]); };
    Eigen::Matrix3d P;
    for (int r = 0; r < F; ++r) for (int c = 0; c < F; ++c) P(r, c) = m[H + T * F + r * F + c];
    P = 0.5 * (P + P.transpose()).eval();
    auto s2 = [&](int j) { return std::max(0.0, double(m[H + T * F + F * F + j])); };
    Eigen::LLT<Eigen::Matrix3d> llt(P + 1e-12 * Eigen::Matrix3d::Identity());
    const Eigen::Matrix3d L = llt.info() == Eigen::Success ? Eigen::Matrix3d(llt.matrixL()) : Eigen::Matrix3d::Zero();
    std::normal_distribution<double> nd(0.0, 1.0);
    auto z = [&]() { return Eigen::Vector3d(nd(rng_), nd(rng_), nd(rng_)); };
    const double ax = lg ? std::log(lo_) : lo_, bx = lg ? std::log(hi_) : hi_;
    std::vector<double> grid(static_cast<size_t>(grid_));
    for (int i = 0; i < grid_; ++i) grid[size_t(i)] = ax + (bx - ax) * double(i) / double(grid_ - 1);
    // the best of the candidates `xs` under one hypothesis: the primary first, the secondary among those that hold it
    auto best = [&](double scale, Eigen::Vector3d const& zp, Eigen::Vector3d const& zs, std::vector<double> const& xs, int* admissible) {
        const Eigen::Vector3d ws = W(secondary_) + scale * std::sqrt(s2(secondary_)) * (L * zs);
        Eigen::Vector3d wp = Eigen::Vector3d::Zero(); double sp = 0.0;
        if (primary_ >= 0) { wp = W(primary_) + scale * std::sqrt(s2(primary_)) * (L * zp); sp = std::sqrt(s2(primary_)); }
        const int G = int(xs.size());
        std::vector<double> pv(xs.size()), sd(xs.size()), sv(xs.size());
        double top = -1e300;
        for (int i = 0; i < G; ++i) {
            const double x = xs[size_t(i)];
            const Eigen::Vector3d f(1.0, x, x * x);
            pv[size_t(i)] = primary_sign_ * wp.dot(f); sd[size_t(i)] = sp * std::sqrt(std::max(0.0, f.dot(P * f)));
            sv[size_t(i)] = secondary_sign_ * ws.dot(f); top = std::max(top, pv[size_t(i)]);
        }
        int n = 0; double bx_ = xs[0], bs = -1e300;
        for (int i = 0; i < G; ++i) {
            if (primary_ >= 0 && pv[size_t(i)] < top - tolerance_ * sd[size_t(i)] - 1e-12) continue;   // it does not hold the primary
            ++n; if (sv[size_t(i)] > bs) { bs = sv[size_t(i)]; bx_ = xs[size_t(i)]; }
        }
        if (admissible) *admissible = n;
        return bx_;
    };
    const Eigen::Vector3d z0 = Eigen::Vector3d::Zero();
    const double xm = best(0.0, z0, z0, grid, nullptr);
    // A hypothesis is a set of weights for each of the two outcomes (the numbers are taken whether or not they are used,
    // so the stream does not depend on the settings).
    //   draws == 1   the one hypothesis is followed: toward its best on the whole grid, by no more than one step.
    //   draws  > 1   each hypothesis VOTES among three settings: one step down, here, one step up; the setting moves by
    //                the mean vote.  Where little is known the votes cancel (a hypothesis is as likely to prefer up as
    //                down, wherever the range's ends are) and the setting stays; where the evidence is in they agree
    //                and it moves.  The vote is local so that ignorance is not a pull toward the middle of the range.
    const double cur = lg ? std::log2(setting_) : setting_, unit = lg ? std::log(2.0) : 1.0;
    // The width of the search from the first level's own error: the largest step is `max_step_octaves` times how far the
    // primary's last sample fell short of what is predicted of it (the pole is up: 1), and never under `min_step_octaves`.
    // Wide while the primary fails, when there is nothing to lose and the walk is what finds the way out; narrow as it holds.
    double max_step = max_step_;
    if (width_from_primary_ && primary_ >= 0) {
        const int at = H + T * F + F * F + T + primary_;
        const double err = m.size() > at ? std::abs(primary_target_ - double(m[at])) / primary_span_ : 1.0;
        width_ = std::max(0.0, std::min(1.0, err));
        max_step = std::max(std::min(min_step_, max_step_), max_step_ * width_);
    }
    const std::vector<double> near{std::max(ax, (cur - max_step) * unit), std::max(ax, std::min(bx, cur * unit)), std::min(bx, (cur + max_step) * unit)};
    double step = 0.0, xsum = 0.0, adm = 0.0, pos = 0.0;
    for (int k = 0; k < draws_; ++k) {
        const Eigen::Vector3d zp = z(), zs = z();
        int a = 0; const double xd = best(draw_, zp, zs, draws_ > 1 ? near : grid, &a);
        const double d = std::max(-max_step, std::min(max_step, xd / unit - cur));
        step += d; xsum += xd; adm += a; pos += d > 0 ? 1.0 : (d < 0 ? -1.0 : 0.0);
    }
    step /= double(draws_); xsum /= double(draws_);
    admissible_ = int(std::lround(adm / double(draws_))); agreement_ = std::abs(pos) / double(draws_); step_ = step;
    mean_best_ = lg ? std::exp(xm) : xm; drawn_best_ = lg ? std::exp(xsum) : xsum;
    ++choices_; step_limit_ = max_step;
    if (enabled_) { const double next = cur + step; setting_ = std::max(lo_, std::min(hi_, lg ? std::exp2(next) : next)); }
    hist_.push_back({setting_, drawn_best_, mean_best_, width_, step_}); if (hist_.size() > 240) hist_.erase(hist_.begin());
    if (!enabled_) return;
    trail_.push_back(setting_); if (trail_.size() > 120) trail_.erase(trail_.begin());
    Eigen::VectorXf v(4); v << float(setting_), float(drawn_best_), float(admissible_), m[0];
    auto t = std::make_shared<ProprioToken>();
    t->tick_id = tick_id; t->producer_id = std::string(id()); t->sensor = "action_choice"; t->values = v;
    bus_->publish(output_topic_, t);
}
nlohmann::json PosteriorSelector::snapshot_state() const {
    return {{"enabled", enabled_}, {"setting", setting_}, {"drawn_best", drawn_best_}, {"mean_best", mean_best_}, {"admissible", admissible_}, {"grid", grid_},
            {"choices", choices_}, {"bad_models", bad_}, {"draws", draws_}, {"agreement", agreement_}, {"step", step_}, {"width", width_}, {"trail", trail_},
            {"lo", lo_}, {"hi", hi_}, {"secondary_sign", secondary_sign_}, {"width_from_primary", width_from_primary_}, {"step_limit", step_limit_},
            {"min_step_octaves", min_step_}, {"max_step_octaves", max_step_}, {"tolerance", tolerance_}, {"history", hist_}};
}

}  // namespace ogma
