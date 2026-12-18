// =============================================================================
// PendulumCartModules.hpp  --  the pendulum-cart bench's parts on the bus
// =============================================================================
//
// docs/plans-and-designs/pendulum_cart_bench_plan.md (§4, §11.8).  Two modules, so the bench's brain can sit in an
// OgmaBrain graph beside an EPM and a BeliefFilter and be watched in the inspector.
//
// PendulumCartSense   the observation stage (plan §4 part 1).  Reads the rig's raw counts
//                         ProprioToken [steps, encoder, switch_low, switch_high, command]
//                     and publishes the pole's reading as (sin, cos) of the encoder angle, measured from upright (the
//                     pole hangs at power-on; upright is half a turn from there): a ConsensusToken for an identity-
//                     encoded EPM and a ProprioToken for a BeliefFilter.  (sin, cos) is a named scaffold (§11.5).
//
// PendulumCartBrain   the stage P4 brain (ogma::body::PendulumCartBrain): the pole rule, the cart rule, the error of
//                     plan §2 and the selection.  The module OWNS the brain and registers it under its id; the run
//                     that owns the rig (ogma::body::PendulumCartBrainSession, in the Godot scene) steps that very
//                     object.  The module's tick does nothing: it is the brain's window for the inspector, and what
//                     it shows is the brain that acts, not a copy.  With no run attached it shows an idle brain.
//
// PendulumCartMeta    stage P7, an instrument (plan §11.17).  The observation of a SECOND EPM: what the first level
//                     already publishes about its own knowing, fused into one vector a tick:
//                         the pole EPM's latent (sin, cos)            where the pole is
//                         the brain's rate estimate                    how fast it moves
//                         the pole rule's one-tick error / its spread  was the rule just surprised
//                         the pole EPM's TLE / its expected TLE        is this territory it knows
//                         the belief filter's surprise and entropy     is the belief sharp or lost
//                     The scalars are heavy-tailed and small beside the latent, so each is centred and scaled by its
//                     own running spread before it is published (CLAUDE.md §0 rule 2).  It reads the brain; it
//                     changes nothing in it.
//
// PendulumCartReachByNode   stage P7, an instrument.  Keeps the brain's reach (the error of its own forecasts k ticks
//                     ahead, plan §11.13) per node of the second EPM: each finished window is filed under the node
//                     that was the winner when the window began.  It reports the look-ahead each node's own curve
//                     would give, from every window and from the windows with no spike of the pole rule's own surprise
//                     (a knock shows there within a tick, plan §11.17).  Nothing reads it yet.
//
// PendulumCartEpisode   the meta loop's sensor (plan §11.20, stage M0), an instrument.  While the brain has the cart it
//                     cuts the life into episodes, each a stretch at one setting whose length is a multiple of the
//                     pole's own time constant (read from the pole rule), and publishes one ProprioToken an episode:
//                         [rate-scale multiplier, mean look-ahead, mean squared command, share of ticks within the band,
//                          spikes, mean time down of the knocks that ended in it (s; -1 = none), knocks ended, ticks]
//                     A knock is the pole rule's surprise at its clip while the pole was held (PendulumCartMeta's fourth
//                     number); its time down runs from that tick to the start of the next full second within the band.
//                     Everything it reads is the brain's own: its command, its angle, its rule's surprise.  It is the
//                     reduction a model of settings learns from; nothing reads it yet.
#pragma once

#include <deque>
#include <map>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>

#include "ogma/Module.hpp"
#include "ogma/Topics.hpp"
#include "ogma/body/PendulumCartBrain.hpp"

namespace ogma {

class PendulumCartSense : public Module {
public:
    std::string_view       type_name()      const override { return "PendulumCartSense"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override;
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t tick_id) override;
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }

private:
    std::string input_topic_ = "reality.proprio.pcart", embed_topic_ = "obs.pcart.pole", raw_topic_ = "obs.pcart.pole_raw";
    int64_t encoder_counts_ = 2400;
    double  step_length_ = 12.5e-6;
    bool    fresh_ = false;
    double  steps_ = 0, encoder_ = 0, sw_lo_ = 0, sw_hi_ = 0, command_ = 0, theta_ = 0;
    uint64_t ticks_ = 0;
};

class PendulumCartBrainModule : public Module {
public:
    ~PendulumCartBrainModule() override;
    std::string_view       type_name()      const override { return "PendulumCartBrain"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override { return {}; }
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void on_teardown() override;
    void tick(uint64_t) override {}
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }
    nlohmann::json diag_lite() const override;

private:
    body::PendulumCartBrain brain_;
    std::string key_, rate_scale_topic_;
    int64_t rate_writes_ = 0;
};

class PendulumCartMeta : public Module {
public:
    static constexpr int kDim = 7;
    static const char* feature_name(int i);
    std::string_view       type_name()      const override { return "PendulumCartMeta"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override;
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t tick_id) override;
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }
    double raw(int i) const { return raw_[i]; }        // before the scaling
    double scaled(int i) const { return out_[i]; }     // as published

private:
    std::string brain_id_ = "brain", reality_topic_ = "reality.pcart.pole", belief_topic_ = "belief.bf_pole", output_topic_ = "obs.pcart.meta";
    double memory_ = 5000.0, clip_ = 4.0, weight_ = 0.5;
    bool   fresh_ = false;
    double sin_ = 0, cos_ = -1, tle_ = 0, tle_expected_ = 0, bf_surprise_ = 0, bf_entropy_ = 0;
    double raw_[kDim] = {0}, out_[kDim] = {0}, mean_[kDim] = {0}, var_[kDim] = {0}, n_ = 0;
    uint64_t ticks_ = 0;
};

class PendulumCartReachByNode : public Module {
public:
    // n, sq: every window; nq, sqq: the windows in which the pole rule's surprise never reached `spike_at`
    struct Stat { int64_t n = 0, nq = 0; std::vector<double> sq, sqq; bool baked = false, pruned = false; };
    std::string_view       type_name()      const override { return "PendulumCartReachByNode"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override { return {}; }
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t tick_id) override;
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }
    std::map<int, Stat> const& stats() const { return stats_; }
    int  winner() const { return winner_; }
    int  lookahead_of(Stat const& s, bool quiet = true) const;   // first k where the node's rms error reaches the level; 0 = too few windows
    Stat const& pooled() const { return pooled_; }
    int64_t filed() const { return filed_; }

private:
    std::string brain_id_ = "brain", reality_topic_ = "reality.pcart.meta", meta_topic_ = "obs.pcart.meta";
    double level_deg_ = 17.0, spike_at_ = 2.0; int64_t min_windows_ = 50;
    bool   spike_now_ = false; std::deque<char> spikes_; Stat pooled_;
    int    winner_ = -1; bool fresh_ = false, baked_now_ = false; std::vector<int> pruned_now_;
    std::deque<int> ring_; int64_t seen_ = 0, filed_ = 0;
    std::map<int, Stat> stats_;
};

class PendulumCartEpisode : public Module {
public:
    static constexpr int kOut = 8;
    struct Ep { double setting = 1, horizon = 0, effort = 0, up = 0, spikes = 0, down_s = -1, knocks = 0, ticks = 0; };
    std::string_view       type_name()      const override { return "PendulumCartEpisode"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override;
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t tick_id) override;
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }
    std::vector<Ep> const& episodes() const { return eps_; }             // every finished episode, for a bench
    // every finished knock: the tick it began (this module's own count of ticks) and its time down, ticks
    std::vector<std::pair<int64_t, int64_t>> const& knocks() const { return knocks_; }
    int64_t ticks_seen() const { return ticks_; }
    int     episode_ticks() const { return len_; }

private:
    void start(body::PendulumCartBrain const& b);
    std::string brain_id_ = "brain", meta_topic_ = "obs.pcart.meta", output_topic_ = "episode.pcart";
    double efolds_ = 20.0, band_deg_ = 10.0, spike_at_ = 2.0; int64_t keep_ = 60;
    bool   fresh_ = false, spike_now_ = false, spike_prev_ = false;
    int64_t ticks_ = 0, run_ = 0, wait_ = 0;
    // the episode in progress
    bool   open_ = false; int len_ = 0; double efold_ticks_ = 0, setting_ = 1; int64_t n_ = 0, up_n_ = 0, spikes_ = 0, down_sum_ = 0, down_n_ = 0;
    double effort_ = 0, horizon_ = 0;
    // the knock in progress
    bool   knock_ = false, left_ = false; int64_t knock_t0_ = 0;
    std::vector<Ep> eps_; std::vector<std::pair<int64_t, int64_t>> knocks_;
    int64_t spikes_total_ = 0; double down_total_ = 0;
};

}  // namespace ogma
