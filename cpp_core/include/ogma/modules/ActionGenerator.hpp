// SPDX-License-Identifier: AGPL-3.0-or-later
// =============================================================================
// ActionGenerator.hpp  --  the action-conditioned generator, and the selection that reads it
// =============================================================================
//
// Design note generator_and_belief_filter.md §3.3 (stages G3/G4); first use: the pendulum cart's meta loop
// (pendulum_cart_bench_plan.md §11.20, stage M2).  Two modules.
//
// ActionGenerator   The Generator's contract with the ACTION as an input.  It learns, from the stream, how a set of
//                   outcomes responds to one setting:
//                       outcome_j  ~  w_j . [1, x, x^2],      x = log(setting)   (or the setting itself)
//                   by recursive least squares, one model for every situation (`reality_topic` empty) or one per node
//                   of an EPM (`reality_topic` set: the sample is filed under the node that is the winner when the
//                   outcome arrives).  A quadratic has one extremum to find; the log makes an octave one step.
//                   It owns no partition (CLAUDE.md §0 rule 1) and it is graded by its own error, always: each sample
//                   is predicted before it is learned from and scored against two baselines (the outcome's running
//                   mean, and persistence: the outcome before it), with the normalised innovation e^2 / var (about 1
//                   when the stated variance is honest).
//                   One sample is one outcome token.  The setting is read from `action_topic` at `action_index`; when
//                   that topic is the outcome's own (an episode token that carries its setting) the pair is exact.
//                   It publishes the model of the current situation after each sample (a ProprioToken):
//                       [n, F, T, log_flag, W (T rows of F), P (F x F), s2 (T), the last sample (T)]
//                   W the weights, P the shared covariance of the regressors, s2 each outcome's residual variance: the
//                   posterior of outcome j's weights is N(W_j, s2_j P).
//                   It is an INSTRUMENT: nothing acts on its model unless a selector is wired to it and enabled.
//
// PosteriorSelector The selection, a lever of its own, off by default.  On each model it draws one set of weights from
//                   the posterior (a hypothesis) and finds that hypothesis's best setting on a grid between `lo` and
//                   `hi`.  The two outcomes are ORDERED, not summed: the primary first (say, the share of time the
//                   pole is up), and the secondary is descended only among settings whose drawn primary is no worse
//                   than the drawn best within `tolerance` standard deviations of the model's own prediction there.
//                   The setting moves toward the drawn best by at most `max_step_octaves` a sample (with `draws` above 1:
//                   each hypothesis votes for a step down, none, or up, and the setting moves by the mean vote, so
//                   disagreement cancels), and is published
//                   on `output_topic` (a ProprioToken [setting, drawn best, admissible, n]); whoever owns the handle
//                   subscribes.  Wide when nothing is known, closing as the evidence arrives, no schedule.
//                   With `width_from_primary` the largest step follows the primary's own error (how far its last sample
//                   fell short of what is predicted of it): wide while the first level fails, narrow as it holds.
//                   With `enabled` false it publishes nothing and only reports what it would have chosen.
// =============================================================================
#pragma once

#include <cstdint>
#include <map>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "ogma/Module.hpp"
#include "ogma/Topics.hpp"

namespace ogma {

class ActionGenerator : public Module {
public:
    static constexpr int kF = 3;                 // regressors: 1, x, x^2
    static constexpr int kHeader = 4;            // n, F, T, log_flag
    struct Model {
        Eigen::MatrixXd W;                       // T x F
        Eigen::Matrix3d P = Eigen::Matrix3d::Identity();
        Eigen::VectorXd s2;                      // T
        double n = 0;
    };
    std::string_view       type_name()      const override { return "ActionGenerator"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override;
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t) override {}
    void on_param_change(std::string_view key, ParamValue const& value) override;
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }

    // ---- accessors for tests and benches ----
    int     targets() const { return int(target_idx_.size()); }
    bool    has_model(int node) const { return models_.count(node) > 0; }
    Model const& model(int node = -1) const { return models_.at(node); }
    int64_t scored() const { return scored_; }
    double  mse(int j) const { return scored_ > 0 ? mse_[size_t(j)] / double(scored_) : 0.0; }
    double  mse_mean_baseline(int j) const { return scored_ > 0 ? base_mean_[size_t(j)] / double(scored_) : 0.0; }
    double  mse_persistence(int j) const { return scored_ > 0 ? base_pers_[size_t(j)] / double(scored_) : 0.0; }
    double  nis(int j) const { return scored_ > 0 ? nis_[size_t(j)] / double(scored_) : 0.0; }
    static Eigen::Vector3d features(double setting, bool log_action);

private:
    void sample(Eigen::VectorXf const& values, uint64_t tick_id);
    Model& model_of(int node);

    std::string reality_topic_, action_topic_, target_topic_, output_topic_;
    int    action_index_ = 0;
    std::vector<int> target_idx_; std::vector<char> target_log_;
    bool   action_log_ = true;
    double forget_ = 1.0, prior_var_ = 100.0;
    int64_t warmup_ = 3;

    int    winner_ = -1; double action_ = 0; bool have_action_ = false;
    std::map<int, Model> models_;
    Eigen::VectorXd g_mean_, last_; double g_n_ = 0; bool have_last_ = false;
    std::vector<double> mse_, base_mean_, base_pers_, nis_; int64_t scored_ = 0, samples_ = 0, skipped_ = 0;
    double last_action_ = 0; Eigen::VectorXd last_pred_, last_y_;
    std::vector<std::vector<double>> recent_;   // for the inspector: the last samples, each [setting, outcomes, what was predicted of them]
};

class PosteriorSelector : public Module {
public:
    std::string_view       type_name()      const override { return "PosteriorSelector"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override;
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t) override {}
    void on_param_change(std::string_view key, ParamValue const& value) override;
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }

    double setting() const { return setting_; }         // the last setting written (or `start`)
    double drawn_best() const { return drawn_best_; }   // the drawn hypothesis's best setting, before the step limit
    int64_t choices() const { return choices_; }
    double agreement() const { return agreement_; }
    double width() const { return width_; }             // the primary's error at the last choice, 0 to 1 (with width_from_primary)     // |draws stepping up - draws stepping down| / draws, at the last choice

private:
    void choose(Eigen::VectorXf const& m, uint64_t tick_id);

    std::string model_topic_, output_topic_;
    bool   enabled_ = false;
    int    primary_ = 0, secondary_ = 1, grid_ = 33, draws_ = 1;
    double primary_sign_ = 1.0, secondary_sign_ = -1.0, lo_ = 1.0 / 32.0, hi_ = 4.0, start_ = 1.0;
    double max_step_ = 1.0, tolerance_ = 1.0, draw_ = 1.0;
    int64_t seed_ = 0;
    bool   width_from_primary_ = false; double primary_target_ = 1.0, primary_span_ = 1.0, min_step_ = 0.0, width_ = 1.0;

    std::mt19937_64 rng_;
    double setting_ = 1.0, drawn_best_ = 1.0, mean_best_ = 1.0, agreement_ = 0.0, step_ = 0.0; int admissible_ = 0; int64_t choices_ = 0, bad_ = 0;
    std::vector<double> trail_;
    double step_limit_ = 1.0;                    // the largest step allowed at the last choice
    std::vector<std::vector<double>> hist_;     // for the inspector: per choice [setting, drawn best, mean model's best, width, step]
};

}  // namespace ogma
