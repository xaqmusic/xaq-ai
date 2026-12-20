// SPDX-License-Identifier: AGPL-3.0-or-later
//
// PendulumCart2Recall — a memory of what was done in each situation and what followed (plan §12.5, stage D4).
//
// The brain of §12.3 judges a command by its summed error over a short look-ahead and by nothing after it.  §12.4 showed
// that what is missing is a sense of what follows, and that a prediction of it steered the plan to states nobody had
// visited.  This memory holds what was DONE instead:
//
//   situations   a real EPM over the body's state as the brain reads it (leans, their rates, the cart's place and
//                rate), each quantity over its own spread.  The vocabulary is the EPM's: grown, baked, never declared.
//   what was done   per situation, a small rule for the command as a function of where the state sits inside the
//                situation, fitted to the commands that were in fact sent there, each weighted by how much less error
//                than usual followed it.  "Than usual" is the situation's own running mean of what follows, over its
//                own running spread; nothing is a constant in the error's units.
//   whether it helps   per situation, the error that followed ticks on which the memory's proposal was used against
//                ticks on which it was not.  The proposal is one more candidate for the look-ahead; its cost is its
//                summed error over the look-ahead plus that difference, less one spread over the root of its count
//                (so it is tried before it is trusted, and the allowance shrinks as the count grows).
//
// What follows a tick is the summed error from the next tick on, each later tick counted `gamma` times the one before,
// to the end of the stretch; at a fall the error at the fall is taken to go on.
//
// Everything here reads the brain's own readings and commands.  Nothing reads the rig.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/EPM.hpp"

#include "ogma/body/PendulumCart.hpp"

namespace ogma::body {

class PendulumCart2Recall {
public:
    static constexpr int Z = 6, F = Z + 1;

    PendulumCart2Recall(double min_insertion_error, double gamma, double keep, double command_scale, uint64_t seed)
        : gamma_(gamma), keep_(keep), umax_(command_scale), rng_(7700 + seed) {
        epm_.set_id("epm_situation");
        epm_.on_setup(&bus_, ogma::ParamMap{
            {"modality_group", std::string("pcart2")}, {"modality_name", std::string("situation")},
            {"encoder_kind", std::string("identity")}, {"input_topic", std::string("obs.pcart2.situation")},
            {"projection_dim", int64_t{Z}}, {"subtract_descending_prediction", false},
            {"baking_threshold", int64_t{50}}, {"min_insertion_error", min_insertion_error},
            {"health_death_spares_baked", true},          // an earned situation keeps its memory (§11.7)
        });
    }

    // Before the brain acts: the spread of each quantity, from whatever the body was doing.  Frozen at the first tick
    // the brain acts (an adaptive normaliser is part of the encoder).
    void spread_sample(const double* z) { if (frozen_) return; for (int i = 0; i < Z; ++i) ss_[i] += z[i] * z[i]; ++sn_; }
    bool frozen() const { return frozen_; }

    // One acting tick: the situation the body is in.  Returns the EPM's winner (-1 before it has one).
    int observe(const double* z) {
        if (!frozen_) { for (int i = 0; i < Z; ++i) scale_[i] = 1.0 / std::max(1e-9, std::sqrt(ss_[i] / std::max<int64_t>(1, sn_))); frozen_ = true; }
        Eigen::VectorXf v(Z); for (int i = 0; i < Z; ++i) v(i) = static_cast<float>(z[i] * scale_[i]);
        ++tick_;
        bus_.begin_tick(tick_);
        auto c = std::make_shared<ogma::ConsensusToken>(); c->tick_id = tick_; c->producer_id = "pcart2"; c->fused_embedding = v;
        bus_.publish("obs.pcart2.situation", c);
        epm_.tick(tick_);
        bus_.end_tick();
        auto tok = std::dynamic_pointer_cast<const ogma::RealityToken>(bus_.last_value("reality.pcart2.situation"));
        if (!tok) { node_ = -1; return -1; }
        for (int id : tok->pruned_ids) { nodes_.erase(id); }
        node_ = tok->winner_id; nodes_n_ = tok->node_count; baked_n_ = tok->baked_count; tle_ = tok->tle;
        if (node_ >= 0 && tok->winner_prototype.size() == Z) {
            Node& n = nodes_[node_];
            for (int i = 0; i < Z; ++i) n.proto[i] = tok->winner_prototype(i);
            n.has_proto = true; ++n.visits;
        }
        return node_;
    }

    // The memory's proposal for a state (the real one or an imagined one): the nearest situation's rule.
    bool propose(const double* z, double& u) const {
        const Node* n = nearest(z); if (!n || n->n < 30.0) return false;
        double f[F]; local(*n, z, f);
        double y = 0; for (int i = 0; i < F; ++i) y += n->w[i] * f[i];
        u = std::max(-umax_, std::min(umax_, y * umax_));
        return true;
    }
    // What using the proposal has been followed by in the present situation, against not using it; see the header.
    double allowance() const {
        auto it = nodes_.find(node_); if (it == nodes_.end()) return 0.0;
        Node const& n = it->second;
        const double sd = std::sqrt(std::max(0.0, n.g_var));
        const double diff = (n.nm > 0 && n.no > 0) ? n.gm - n.go : 0.0;
        return diff - sd / std::sqrt(n.nm + 1.0);
    }
    // The adjustment a used proposal is sent with: a draw over the spread the situation's rule leaves unexplained.
    double adjust() {
        auto it = nodes_.find(node_); if (it == nodes_.end() || plain_ || adjust_scale_ <= 0) return 0.0;
        return adjust_scale_ * std::sqrt(std::max(0.0, it->second.resid)) * umax_ * rng_.normal();
    }

    // What was sent on this tick, from this state, and the error of the state.
    void record(const double* z, double u, double cost, bool used) {
        Step s; s.node = node_; for (int i = 0; i < Z; ++i) s.z[i] = z[i]; s.u = u; s.cost = cost; s.used = used;
        trail_.push_back(s);
        used_share_ += ((used ? 1.0 : 0.0) - used_share_) / std::min<double>(++acted_, 5000.0);
        if (trail_.size() >= 600) settle(false, 300);
    }
    // The stretch has ended (fell), or a long one is settled in part (keep_last > 0: what follows the older part beyond
    // the newer is the usual in the situation where the newer part begins).
    void settle(bool fell, size_t keep_last) {
        if (trail_.empty()) return;
        const size_t total = trail_.size(), n = total > keep_last ? total - keep_last : 0;
        if (n == 0) return;
        double G;                                             // what follows the tick being settled
        if (keep_last > 0) {
            auto it = nodes_.find(trail_[total - 1].node);
            G = it != nodes_.end() ? it->second.g_mean : 0.0;
            for (size_t t = total - 1; t >= n; --t) G = trail_[t].cost + gamma_ * G;      // G now follows tick n-1
        } else {
            G = fell ? trail_[total - 1].cost / (1.0 - gamma_) : 0.0;                     // follows the last tick
            if (!fell) { auto it = nodes_.find(trail_[total - 1].node); if (it != nodes_.end()) G = it->second.g_mean; }
        }
        for (size_t t = n; t-- > 0;) {
            learn(trail_[t], G);
            G = trail_[t].cost + gamma_ * G;
        }
        trail_.erase(trail_.begin(), trail_.begin() + n);
    }
    void handled() { trail_.clear(); node_ = -1; }
    // An instrument (§12.5): every remembered command counts the same, whatever followed it.
    void set_plain(bool on) { plain_ = on; }
    void set_adjust_scale(double k) { adjust_scale_ = k; }
    double resid_mean() const { double r = 0; int k = 0; for (auto const& kv : nodes_) if (kv.second.n >= 30.0) { r += std::sqrt(kv.second.resid); ++k; } return k ? r / k : 0.0; }

    // ---- read by the run and the scene; nothing here feeds back ---------------------------------------------------------
    int    node() const { return node_; }
    int    nodes() const { return nodes_n_; }
    int    baked() const { return baked_n_; }
    double tle() const { return tle_; }
    int    with_rule() const { int k = 0; for (auto const& kv : nodes_) k += kv.second.n >= 30.0; return k; }
    double used_share() const { return used_share_; }          // recent share of acting ticks on which the memory's proposal was sent
    double follows_mean() const { return g_all_; }             // recent mean of what followed a tick
    // Of the ticks spent in the busiest tenth of situations (a dwell is one observation: this is the concentration).
    double visit_top_share() const {
        std::vector<int64_t> v; int64_t tot = 0; for (auto const& kv : nodes_) { v.push_back(kv.second.visits); tot += kv.second.visits; }
        if (v.empty() || tot == 0) return 0.0;
        std::sort(v.rbegin(), v.rend()); int64_t top = 0; const size_t k = std::max<size_t>(1, v.size() / 10);
        for (size_t i = 0; i < k; ++i) top += v[i];
        return static_cast<double>(top) / tot;
    }

private:
    struct Node {
        double proto[Z] = {}; bool has_proto = false; int64_t visits = 0;
        double w[F] = {}, P[F][F]; double n = 0, resid = 0.04;
        double g_mean = 0, g_var = 0, gn = 0, gm = 0, nm = 0, go = 0, no = 0;
        Node() { for (int i = 0; i < F; ++i) for (int j = 0; j < F; ++j) P[i][j] = i == j ? 100.0 : 0.0; }
    };
    struct Step { int node; double z[Z]; double u, cost; bool used; };

    void local(Node const& n, const double* z, double* f) const { f[0] = 1.0; for (int i = 0; i < Z; ++i) f[i + 1] = z[i] * scale_[i] - n.proto[i]; }
    const Node* nearest(const double* z) const {
        const Node* best = nullptr; double bd = 1e300;
        for (auto const& kv : nodes_) {
            if (!kv.second.has_proto) continue;
            double d = 0; for (int i = 0; i < Z; ++i) { const double e = z[i] * scale_[i] - kv.second.proto[i]; d += e * e; }
            if (d < bd) { bd = d; best = &kv.second; }
        }
        return best;
    }
    void learn(Step const& s, double G) {
        auto it = nodes_.find(s.node); if (it == nodes_.end()) return;
        Node& n = it->second;
        // how much less error than usual followed, in the situation's own spreads (before this sample moves them)
        const double sd = std::sqrt(std::max(1e-18, n.g_var));
        const double better = n.gn >= 20 ? std::max(-3.0, std::min(3.0, (n.g_mean - G) / sd)) : 0.0;
        const double a = 1.0 / std::min(n.gn + 1.0, 500.0);
        const double d = G - n.g_mean; n.g_mean += a * d; n.g_var += a * (d * d - n.g_var); n.gn += 1;
        if (s.used) { n.nm += 1; n.gm += (G - n.gm) / std::min(n.nm, 500.0); }
        else        { n.no += 1; n.go += (G - n.go) / std::min(n.no, 500.0); }
        g_all_ += (G - g_all_) / std::min<double>(++settled_, 5000.0);
        // the command that was sent, as a function of where the state sat in the situation, weighted by `better`
        const double wt = plain_ ? 1.0 : std::exp(better);
        double f[F]; local(n, s.z, f);
        double Pf[F] = {}, fPf = keep_ / wt;
        for (int i = 0; i < F; ++i) for (int j = 0; j < F; ++j) Pf[i] += n.P[i][j] * f[j];
        for (int i = 0; i < F; ++i) fPf += f[i] * Pf[i];
        double pred = 0; for (int i = 0; i < F; ++i) pred += n.w[i] * f[i];
        const double e = s.u / umax_ - pred;
        n.resid += (wt * e * e - n.resid) / std::min(n.n + 1.0, 500.0);
        for (int i = 0; i < F; ++i) n.w[i] += Pf[i] * e / fPf;
        for (int i = 0; i < F; ++i) for (int j = 0; j < F; ++j) n.P[i][j] = std::min(1e4, (n.P[i][j] - Pf[i] * Pf[j] / fPf) / keep_);
        n.n += 1;
    }

    double gamma_, keep_, umax_;
    ogma::InProcessBus bus_; ogma::EPM epm_; uint64_t tick_ = 0;
    PendulumCartRng rng_;
    double ss_[Z] = {}, scale_[Z] = {1, 1, 1, 1, 1, 1}; int64_t sn_ = 0; bool frozen_ = false;
    std::unordered_map<int, Node> nodes_;
    int node_ = -1, nodes_n_ = 0, baked_n_ = 0; double tle_ = 0;
    std::vector<Step> trail_;
    double used_share_ = 0, g_all_ = 0; int64_t acted_ = 0, settled_ = 0; bool plain_ = false; double adjust_scale_ = 1.0;
};

}  // namespace ogma::body
