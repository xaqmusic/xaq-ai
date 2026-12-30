// SPDX-License-Identifier: AGPL-3.0-or-later
//
// PendulumCartOutlook — what followed each situation the single-pole brain has been in (plan §14.6, stage F1).
//
// An instrument in stage F1: it sends no command and the brain does not read it.  In stage F3 its number is what the
// holder bids to the arbiter.
//
//   situations   a real EPM over the state as the brain reads it (sine and cosine of the reading, its rate, the cart's
//                place and rate), each over its own spread from before the brain acted, frozen at the first acting tick.
//   outlook      per situation, the share of the `within` ticks after an entry that the brain read the pole as upright.
//                An entry is a change of situation: a dwell is one observation.
//   forecast     at each entry, and at each probe() the caller marks, the outlook as it stood BEFORE that entry's own
//                outcome was learned is scored against what followed, beside the running base rate's score.
//
// Everything here reads the brain's own readings.  Nothing reads the rig.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/EPM.hpp"

#include "ogma/body/PendulumCartBrain.hpp"

namespace ogma::body {

// ZN: how many readings make the state (5 on the single pole; 8 on two links, plan 14.9).
template <int ZN>
class PendulumCartOutlookT {
public:
    static constexpr int Z = ZN;
    struct Score { double n = 0, se = 0, se_base = 0, sum_y = 0, hi_n = 0, hi_o = 0, lo_n = 0, lo_o = 0;
                   double skill() const { return se_base > 0 ? 1.0 - se / se_base : 0.0; } };

    // local: per situation, a linear rule of where the state sat inside it at the entry (as the two-link memory keeps a
    // rule per situation), in place of one number.
    PendulumCartOutlookT(double min_insertion_error, int within, bool angle_only = false, bool local = false) : within_(std::max(1, within)), angle_only_(angle_only), local_(local) {
        for (double& v : scale_) v = 1.0;
        epm_.set_id("epm_outlook");
        epm_.on_setup(&bus_, ogma::ParamMap{
            {"modality_group", std::string("pcart")}, {"modality_name", std::string("outlook")},
            {"encoder_kind", std::string("identity")}, {"input_topic", std::string("obs.pcart.outlook")},
            {"projection_dim", int64_t{Z}}, {"subtract_descending_prediction", false},
            {"baking_threshold", int64_t{50}}, {"min_insertion_error", min_insertion_error},
            {"health_death_spares_baked", true},
        });
    }

    void spread_sample(const double* z) { if (frozen_) return; for (int i = 0; i < Z; ++i) ss_[i] += z[i] * z[i]; ++sn_; }

    // One acting tick.  z: the state as the brain reads it.  up: the brain reads the pole as upright.
    // Returns the situation.
    int observe(const double* z, bool up) {
        if (!frozen_) { for (int i = 0; i < Z; ++i) scale_[i] = 1.0 / std::max(1e-9, std::sqrt(ss_[i] / std::max<int64_t>(1, sn_))); frozen_ = true; }
        Eigen::VectorXf v(Z); for (int i = 0; i < Z; ++i) v(i) = (angle_only_ && i >= 2) ? 0.0f : static_cast<float>(z[i] * scale_[i]);
        ++tick_; cum_up_ += up ? 1 : 0;
        // close what is due: entries first learn, probes only score
        while (!open_.empty() && tick_ - open_.front().tick >= within_) {
            Open const& e = open_.front(); const double y = static_cast<double>(cum_up_ - e.cum) / within_;
            Score& s = e.probe ? probe_ : all_;
            const double base = e.probe ? probe_base_ : base_;
            s.n += 1; s.se += (e.pred - y) * (e.pred - y); s.se_base += (base - y) * (base - y); s.sum_y += y;
            if (y >= 0.8) { s.hi_n += 1; s.hi_o += e.pred; } else { s.lo_n += 1; s.lo_o += e.pred; }
            if (e.probe) {
                probe_base_ += (y - probe_base_) / std::min<double>(++probe_n_, 2000.0);
                pairs_.push_back({e.tag, e.pred, y});
                if (arrival_own_ && alive_.count(e.node)) { Node& n = nodes_[e.node]; n.went_a += 1; n.oa += (y - n.oa) / std::min(n.went_a, 500.0); if (local_) { n.ra.d = Z + 1; n.ra.update(e.x, y); } }
            }
            else {
                base_ += (y - base_) / std::min<double>(++base_n_, 20000.0);
                if (alive_.count(e.node)) { Node& n = nodes_[e.node]; n.went += 1; n.o += (y - n.o) / std::min(n.went, 500.0); if (local_) { n.r.d = Z + 1; n.r.update(e.x, y); } }
            }
            open_.pop_front();
        }
        bus_.begin_tick(tick_);
        auto c = std::make_shared<ogma::ConsensusToken>(); c->tick_id = tick_; c->producer_id = "pcart"; c->fused_embedding = v;
        bus_.publish("obs.pcart.outlook", c);
        epm_.tick(tick_);
        bus_.end_tick();
        auto tok = std::dynamic_pointer_cast<const ogma::RealityToken>(bus_.last_value("reality.pcart.outlook"));
        if (!tok) { node_ = -1; return -1; }
        for (int id : tok->pruned_ids) { alive_.erase(id); nodes_.erase(id); proto_.erase(id); }
        node_ = tok->winner_id; nodes_n_ = tok->node_count; tle_ = tok->tle;
        if (node_ >= 0) {
            alive_[node_] = true;
            if (tok->winner_prototype.size() == Z) { auto& pr = proto_[node_]; double d2 = 0; for (int i = 0; i < Z; ++i) { pr[i] = tok->winner_prototype(i); const double e = v(i) - pr[i]; d2 += e * e; } q2n_ += 1; q2_ += (d2 - q2_) / std::min(q2n_, 5000.0); }
            x_[0] = 1.0; for (int i = 0; i < Z; ++i) x_[i + 1] = v(i);
            if (node_ != last_) push(false);
        }
        last_ = node_;
        return node_;
    }

    // A hand was on the rig: what follows is not what the open entries led to, so they are dropped unscored.
    void handled() { open_.clear(); last_ = -1; }

    // Mark the present tick for a separate score (an arrival, say).  Probes do not teach the situations.
    void probe(int tag = 0) { if (node_ >= 0) push(true, tag); }

    // Step (b) of plan 14.6, off by default: a situation keeps a second number, what followed the marked entries into
    // it, and a marked entry is forecast from that number (drawn toward the marked entries' own base rate).
    void set_arrival_own(bool on) { arrival_own_ = on; }
    double forecast_marked() const {
        if (!arrival_own_) return outlook();
        auto it = nodes_.find(node_); if (it == nodes_.end()) return probe_base_;
        if (local_ && it->second.went_a >= 4.0 * (Z + 1)) return std::min(1.0, std::max(0.0, it->second.ra.predict(x_)));   // the situation's own rule over its arrivals
        return (it->second.oa * it->second.went_a + probe_base_ * prior_a_) / (it->second.went_a + prior_a_);
    }
    void set_arrival_prior(double k) { prior_a_ = std::max(0.0, k); }
    struct Pair { int tag; double pred, y; };
    std::vector<Pair> const& probe_pairs() const { return pairs_; }       // every scored marked entry: the forecast and what followed

    // The present situation's outlook, drawn toward the base rate while it has few entries.
    double outlook() const { return outlook_of(node_); }
    double outlook_of(int node) const {
        auto it = nodes_.find(node); if (it == nodes_.end()) return base_;
        const double flat = (it->second.o * it->second.went + base_ * 10.0) / (it->second.went + 10.0);
        if (!local_ || it->second.went < 4.0 * (Z + 1)) return flat;           // a rule needs a few entries per weight
        return std::min(1.0, std::max(0.0, it->second.r.predict(x_)));
    }
    // Plan 14.11 (read-only): the outlook for a state that is not the present one, from the nearest situation.
    double outlook_at(const double* z) const {
        double v[Z + 1]; v[0] = 1.0; for (int i = 0; i < Z; ++i) v[i + 1] = (angle_only_ && i >= 2) ? 0.0 : z[i] * scale_[i];
        int best = -1; double bd = 1e300;
        for (auto const& kv : proto_) { double d = 0; for (int i = 0; i < Z; ++i) { const double e = v[i + 1] - kv.second[i]; d += e * e; } if (d < bd) { bd = d; best = kv.first; } }
        auto it = nodes_.find(best); if (it == nodes_.end()) return base_;
        const double flat = (it->second.o * it->second.went + base_ * 10.0) / (it->second.went + 10.0);
        const double val = (!local_ || it->second.went < 4.0 * (Z + 1)) ? flat : std::min(1.0, std::max(0.0, it->second.r.predict(v)));
        if (!support_) return val;
        const double w = 1.0 / (1.0 + bd / std::max(1e-12, q2_));
        return w * val + (1.0 - w) * base_;
    }
    // Plan 14.12, off by default: outlook_at is drawn toward the base rate by the state's distance from the nearest
    // situation, over the map's own mean squared quantisation error.
    void set_support(bool on) { support_ = on; }
    Score const& score_all() const { return all_; }
    Score const& score_probe() const { return probe_; }
    double base() const { return base_; }
    int nodes() const { return nodes_n_; }
    double tle() const { return tle_; }
    int situation() const { return node_; }
    double spread(int i) const { return 1.0 / scale_[i]; }                 // the spread each reading is divided by

private:
    struct Node { double went = 0, o = 0, went_a = 0, oa = 0; PendulumCartRls r{Z + 1}, ra{Z + 1}; };
    struct Open { int64_t tick, cum; int node; double pred; bool probe; double x[Z + 1]; int tag; };
    void push(bool probe, int tag = 0) { Open e{tick_, cum_up_, node_, probe ? forecast_marked() : outlook(), probe, {}, tag}; for (int i = 0; i <= Z; ++i) e.x[i] = x_[i]; open_.push_back(e); }
    int within_; bool angle_only_, local_; double x_[Z + 1] = {};
    ogma::InProcessBus bus_; ogma::EPM epm_;
    double ss_[Z] = {}, scale_[Z]; int64_t sn_ = 0; bool frozen_ = false;
    int64_t tick_ = 0, cum_up_ = 0; int node_ = -1, last_ = -1, nodes_n_ = 0; double tle_ = 0;
    double base_ = 0, probe_base_ = 0; int64_t base_n_ = 0, probe_n_ = 0;
    std::deque<Open> open_; std::unordered_map<int, Node> nodes_; std::unordered_map<int, bool> alive_;
    std::unordered_map<int, std::array<double, Z>> proto_;
    bool support_ = false; double q2_ = 0, q2n_ = 0;
    Score all_, probe_; bool arrival_own_ = false; double prior_a_ = 10.0; std::vector<Pair> pairs_;
};
using PendulumCartOutlook = PendulumCartOutlookT<5>;

}  // namespace ogma::body
