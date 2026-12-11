// =============================================================================
// StepSensitivity.hpp  --  does a step still change anything?  The step loop's homeokinetic sensitivity (2026-11-29)
// =============================================================================
//
// Homeokinesis (Der & Martius) holds a loop at high sensitivity: an action whose consequence no longer depends on it is
// aversive.  The stepper's unit of action is a step, and what a step exists to change is the body's support state and
// its place: on circuit2's first lap a turn walked a rear toe under the body and the free leg then stepped 113 times
// with the support margins moving by a millimetre, the heading frozen and the odometry still -- each step varied its
// landing by a centimetre, so the ACTION kept changing while the OUTCOME did not (ledger 2026-11-29 late night).
// The stance and the step path cannot see that (a repeated step is a familiar one to both); this module measures it.
//
// PER STEP (each step.outcome, one message per touch), the NET change over the last `window` touches (4 = a gait cycle):
//   d_yaw    = |delta yaw|            (the sequencer's odometry)      -- a turn's progress
//   d_odom   = |delta (x, y)|         (the sequencer's odometry)      -- a walk's progress
//   d_margin = |delta lift_margin[4]| (support.state; OFF by default, support_topic "")
// each divided by its own usual change (scale_c, a running mean), averaged over the channels present:
//   e = mean_c d_c / scale_c        (~1 for an ordinary cycle: in a turn yaw carries it, in a walk the odometry)
// then a fast and a slow running level of log(e + e_floor) and
//   boredom = slow - fast  (nats; log 4 = this body's recent steps change four times less than its steps usually do)
// The slow level and the scales do NOT learn while bored: the reference is what this body's steps usually do, and a
// reference that learned the stuck state would let the boredom fade inside the deadlock (measured offline on the
// circuit logs: an ungated reference broke the 113-step deadlock into fragments; the gated one holds it as one episode).
// WHY NET OVER A CYCLE, AND NO MARGINS (2026-11-30): the commonest robot stall is two legs taking turns (circuit2 lap 2,
// 150 steps; 2026-11-29 lap 2, 140): each step flips the support between two poses and rocks the yaw by +-1 cm-rad, so a
// per-step change looked ordinary while the body went nowhere. Net over four touches the rocking cancels, as it does in
// the place. The first form (per step, three channels) missed all four such stalls; this one catches them and the tap.
// Every channel is scaled by the body's own running level (CLAUDE.md §5 rule 5); the floors are sensor resolutions.
//
// It acts on nothing itself.  Module absent = byte-identical.  Its one reader is the stepper's stage-1 gate (PoseSequencer
// sensitivity_topic + explore_bored: hypotheses only while the steps change nothing).  It publishes, once per step,
//   output_topic ProprioToken [boredom, bored, episode_steps, e, d_margin, d_yaw, d_odom]
// and counts episodes as ENTRIES (a dwell is one observation), not steps.
// Carried across runs: the scales and the slow level (what a step usually does).  Episode state (the window's
// snapshots, the fast level, the open episode) sits in persist.episode, which a learned-only restore drops.
// =============================================================================
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "ogma/Module.hpp"
#include "ogma/Topics.hpp"

namespace ogma {

class StepSensitivity : public Module {
public:
    static constexpr int kChannels = 3;
    static constexpr int kOut = 7;
    StepSensitivity();
    ~StepSensitivity() override;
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
    double boredom() const { return slow_ - fast_; }
    bool bored() const { return bored_; }
    int64_t steps() const { return steps_; }
    int64_t episodes() const { return episodes_; }
    int64_t bored_steps() const { return bored_steps_; }
    int64_t episode_steps() const { return ep_len_; }
    double scale(int c) const { return scale_[size_t(c)]; }

private:
    void handle_support(MessagePtr p);
    void handle_odom(MessagePtr p);
    void handle_outcome(MessagePtr p);
    void close_step(uint64_t tick_id);
    // config
    std::string support_topic_ = "", odom_topic_ = "reality.proprio.odom_seq", outcome_topic_ = "step.outcome",
                output_topic_ = "step.sensitivity";
    double fast_rate_ = 0.3, slow_rate_ = 0.03, gate_ratio_ = 4.0, e_floor_ = 1e-3;
    std::array<double, kChannels> floor_{1e-4, 1e-3, 1e-4};   // m, rad, m: the channels' resolutions
    int64_t warmup_ = 10, window_ = 4;
    // the latest inputs
    std::array<double, 4> margin_{}; bool have_margin_ = false;
    double ox_ = 0.0, oy_ = 0.0, oyaw_ = 0.0; bool have_odom_ = false;
    bool outcome_fresh_ = false; int outcome_leg_ = -1;
    // episode state: the last `window` touches' snapshots, the fast level, the open episode
    struct Snap { std::array<double, 4> margin{}; bool have_margin = false; double ox = 0.0, oy = 0.0, oyaw = 0.0; bool have_odom = false; };
    std::deque<Snap> hist_;
    double fast_ = 0.0; bool bored_ = false; int64_t ep_len_ = 0; int ep_legs_ = 0;
    // carried: what a step usually does
    bool have_ref_ = false; double slow_ = 0.0; std::array<double, kChannels> scale_{};
    // books (carried)
    int64_t steps_ = 0, episodes_ = 0, bored_steps_ = 0, ep_max_ = 0;
    // last step, for the diag
    double e_last_ = 0.0; std::array<double, kChannels> d_last_{}; int last_leg_ = -1; int ep_legs_last_ = 0;
    Bus* bus_ = nullptr; std::vector<uint64_t> sub_ids_;
};

} // namespace ogma
