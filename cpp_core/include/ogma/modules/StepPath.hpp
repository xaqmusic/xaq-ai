// =============================================================================
// StepPath.hpp  --  each step's path through the stance vocabulary, as one vector (2026-11-29)
// =============================================================================
//
// The stance EPM labels every tick; a step is the stepper's unit of decision.  This module collects, between two landings
// (the stepper's step.outcome, one message per touch), the PATH the stance EPM's winners took -- dwell-collapsed, so a
// stall that holds one node for two seconds is one visit, not a hundred -- and publishes it once per step for a slow EPM:
//
//   the visits' prototypes (RealityToken.winner_prototype, the nodes themselves in the stance EPM's space), resampled
//   by visit order to `points` points p_1..p_K; their mean m and the shape p_k - m, each block divided by its own
//   running RMS (so a small shape on a large common mode is not lost to the insertion gate -- CLAUDE.md §0 rule 2);
//   the z-scored log visit count and log step length; and a constant component (the EPM's jl_state encoder
//   L2-normalises its input, so the constant keeps the vector's magnitude in the projection, as StanceFeatures does).
//
//   output_topic  ProprioToken [(points + 1) * proto_dim + 3]  -> the slow EPM (jl_state, proprio_state_dims = that width)
//   outcome_out   ProprioToken [7]: the same step's outcome    -> a BeliefFilter over the slow EPM's nodes (its decode
//                 heads learn each kind of step's outcome; its transition counts, which kind of step follows which)
//                 [hang, touched, touch height - predicted (mm), log(1 + swing ticks), corrections (mm), log(1 + step ticks),
//                  visits]
//
// Prototypes rather than node ids: two paths through neighbouring nodes stay close, and a pruned stance node does not
// orphan the slow vocabulary (a hashed-id n-gram, SequenceGNG, has neither property).  Coordinates come from the fast
// EPM's own nodes; nothing is clustered here.  The normaliser anneals as 1 / n and freezes after `freeze_after` steps
// (the encoder held still, so the slow EPM's stored nodes keep their meaning).  An instrument: nothing reads it to act.
// =============================================================================
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "ogma/Module.hpp"
#include "ogma/Topics.hpp"

namespace ogma {

class StepPath : public Module {
public:
    static constexpr int kOutcome = 7;
    StepPath();
    ~StepPath() override;
    std::string_view       type_name()      const override;
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override;
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t tick_id) override;
    void on_param_change(std::string_view key, ParamValue const& value) override;
    nlohmann::json diag_snapshot() const override;
    nlohmann::json diag_lite() const override;
    nlohmann::json snapshot_state() const override;
    void restore_state(nlohmann::json const& s) override;

    // ---- for tests ----
    int out_dim() const { return (points_ + 1) * proto_dim_ + 3; }
    int64_t steps() const { return steps_; }
    int64_t published() const { return published_; }
    int open_visits() const { return int(visit_id_.size()); }

private:
    void handle_reality(MessagePtr p);
    void handle_outcome(MessagePtr p);
    void close_step(uint64_t tick_id);
    // config
    std::string reality_topic_ = "reality.stance.features", outcome_topic_ = "step.outcome",
                output_topic_ = "reality.proprio.step_path", outcome_out_topic_ = "reality.proprio.step_path_outcome";
    int points_ = 6, proto_dim_ = 128, max_visits_ = 2048, warmup_ = 20;
    int64_t freeze_after_ = 1000;
    // the open step: its visits (winner, prototype) in order, its ticks; the outcome that closes it
    std::vector<int> visit_id_;
    std::vector<Eigen::VectorXf> visit_proto_;
    int64_t step_ticks_ = 0, visits_over_ = 0;
    std::vector<float> outcome_; bool outcome_fresh_ = false;
    // the normaliser (carried): mean squares of the mean block and the shape block, mean and variance of [log visits, log ticks]
    int64_t n_ = 0;
    double ms_mean_ = 0.0, ms_shape_ = 0.0;
    double s_mu_[2] = {0.0, 0.0}, s_var_[2] = {1.0, 1.0};
    // books
    int64_t steps_ = 0, published_ = 0, empty_ = 0, mismatch_ = 0;
    int last_visits_ = 0; int64_t last_ticks_ = 0; double last_shape_rms_ = 0.0;
    Bus* bus_ = nullptr; std::vector<uint64_t> sub_ids_;
};

} // namespace ogma
