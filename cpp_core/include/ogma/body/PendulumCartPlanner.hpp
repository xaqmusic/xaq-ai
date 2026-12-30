// SPDX-License-Identifier: AGPL-3.0-or-later
//
// PendulumCartPlanner — the slow loop's vocabulary, graph and expected outlook (plan §14.7, stage F2).
//
// In stage F2 it is an instrument: it sends no command and nothing reads it.
//
//   situations   a real EPM of the planner's own over the state as the brain reads it, each reading over its spread
//                from before the planner watched, frozen at its first watched tick.
//   graph        a change of situation is one step.  A travelled edge keeps its count and the mean and spread of the
//                command over the dwell that ended in it.  Given a situation and a command, each edge out is weighed
//                by its count times the likelihood of the command under its record.
//   goal         per situation, the mean of the holder's bid read while there.
//   value        the larger of the holder's bid there and the best edge's expected value, `gamma` a step.
//   route        the chain of best edges to a situation whose value is the holder's bid.
//   worth        per situation, what the holder's bid went on to be after the planner was there: a running average over
//                the following `kWorth` ticks, learned at each change of situation from the one entered.  A record, read only.
//   rolled rule  (set_roll, off by default) per situation, a linear rule for the change of the state over `block` ticks
//                given the state and the mean command; rolled over seconds on the commands that were sent, from the
//                state `reach` ticks ago, and scored against what came.  A rule learns a step only once the step is
//                `reach` ticks old, so no roll is scored by a rule that has seen its answer.
//
// Nothing here is specific to a pendulum: it reads a state vector, a command and another loop's bid.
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

#include "ogma/body/PendulumCartBrain.hpp"

namespace ogma::body {

// ZN readings make the state; the first 2 * PN of them are PN pairs of sine and cosine, and reading 2 * PN is the first
// angle's rate (5 and 1 on the single pole; 8 and 2 on two links, plan 14.9).
template <int ZN, int PN>
class PendulumCartPlannerT {
public:
    static constexpr int Z = ZN, PAIRS = PN;
    // One scored step: taken before the step was learned.
    struct Step { int64_t tick; float p_cmd, p_count; bool known, hit_cmd, hit_count, best; };
    struct Route { int steps = 0; double ticks = 0, end = 0, value = 0; bool looped = false; };
    // A rolled forecast at one horizon: the cosine of the angle against what came, beside the state held still.
    struct Roll { double n = 0, se = 0, se_still = 0, sum_y = 0, sum_y2 = 0, abs_deg = 0, tp = 0, fp = 0, fn = 0, tn = 0, no_rule = 0;
                  double skill_still() const { return se_still > 0 ? 1.0 - se / se_still : 0.0; }
                  double skill_spread() const { const double var = n > 0 ? sum_y2 / n - (sum_y / n) * (sum_y / n) : 0; return var > 0 ? 1.0 - (se / n) / var : 0.0; } };
    static constexpr int kHorizons = 4;
    static constexpr int kHorizon[kHorizons] = {25, 50, 100, 150};

    PendulumCartPlannerT(double min_insertion_error, double gamma) : gamma_(gamma) {
        for (double& v : scale_) v = 1.0;
        epm_.set_id("epm_planner");
        epm_.on_setup(&bus_, ogma::ParamMap{
            {"modality_group", std::string("pcart")}, {"modality_name", std::string("planner")},
            {"encoder_kind", std::string("identity")}, {"input_topic", std::string("obs.pcart.planner")},
            {"projection_dim", int64_t{Z}}, {"subtract_descending_prediction", false},
            {"baking_threshold", int64_t{50}}, {"min_insertion_error", min_insertion_error},
            {"health_death_spares_baked", true},
        });
    }

    // The rolled rule, off by default: block ticks a step.
    void set_roll(int block) { block_ = std::max(0, block); if (block_ > 0) hist_.assign(kReach + block_ + 1, Hist{}); }
    // Off by default: a roll passing a situation with no rule takes the rule of the nearest situation that has one.
    void set_borrow(bool on) { borrow_ = on; }
    void set_late(bool late) { late_ = late; }
    // Plan 14.9, off by default: a rolled state is graded by nearness to every situation's worth and not by the worth of
    // the single nearest one: the largest of worth / (1 + d^2 / q^2), d the distance to the situation and q^2 the map's own
    // mean squared quantisation error.  At a situation it is that situation's worth; far from all it still has a slope.
    void set_near(bool on) { near_ = on; }
    // Plan 14.9, both off by default.  A track of fewer commands than kTrack (the rules' own reach).  One candidate track
    // that sends nothing, renewed at every replanning.
    void set_track_len(int n) { len_ = std::max(1, std::min(static_cast<int>(kTrack), n)); }
    void set_rest_track(bool on) { rest_ = on; }
    // Plan 14.9, off while 0: the size of the commands a new track is drawn at, as a share of the drive's range (the
    // other loop's own running command size, say).  A drawn command is normal with this spread; the leader's noise scales with it.
    void set_scale(double a) { amp_ = std::max(0.0, a); }
    double resolution2() const { return q2_; }
    // Plan 14.12, off by default: the rules fit the block-long step ending at every tick, not one step a block.
    void set_dense(bool on) { dense_ = on; }
    // Plan 14.11 (read-only): one block of the rules on a state already divided by the spreads; false where no situation
    // has a rule or the step is not finite.  scale(i): what reading i is multiplied by.
    bool rule_step(double* s, double u, double* fits = nullptr) const {
        const Node* n = nearest(s, true); if (!n) return false;
        if (fits) *fits = n->f[0].n;
        double x[Z + 2]; x[0] = 1.0; for (int i = 0; i < Z; ++i) x[i + 1] = s[i]; x[Z + 1] = u;
        double d[Z]; for (int i = 0; i < Z; ++i) d[i] = n->f[i].predict(x);
        for (int i = 0; i < Z; ++i) { s[i] += d[i]; if (!std::isfinite(s[i])) return false; }
        unit(s); return true;
    }
    double scale(int i) const { return scale_[i]; }
    // moving: only rolls that start with the pole above 1 rad/s, find a rule at every step, and whose real pole stays
    // beyond 45 degrees of upright up to the scored time (near upright any replay of sent commands diverges, the true
    // model's included: the commands steadied the real pole, not the rolled one)
    Roll const& roll(int horizon, bool late, bool moving = false) const { return roll_[late ? 1 : 0][moving ? 1 : 0][horizon]; }

    // Stage F3 (plan 14.8), off unless set_tracks is called: command tracks rolled by the rules and graded by worth.
    struct Plan { double u = 0, bid = 0; };
    static constexpr int kTrack = 20;       // commands a track (one a block)
    void set_tracks(int k, uint64_t seed) { rng_ = PendulumCartRng(0x51a7 + seed); tracks_.assign(std::max(0, k), Track{}); for (auto& t : tracks_) random_track(t); }
    // Called every tick with the state as the brain reads it; replans once a block.  u over the drive's range.
    Plan plan(const double* z) {
        if (block_ <= 0 || tracks_.empty() || !frozen_) return {};
        if (plan_wait_++ % block_ != 0) return {tracks_[0].u[0], tracks_[0].grade};
        const int K = static_cast<int>(tracks_.size());
        for (auto& t : tracks_) { for (int b = 0; b + 1 < len_; ++b) t.u[b] = t.u[b + 1]; }
        for (int k = K / 2; k < K; ++k) { Track& t = tracks_[k];
            if (k < K / 2 + K / 4) { const double sd = (k % 2 ? 0.1 : 0.4) * (amp_ > 0 ? amp_ * std::sqrt(3.0) : 1.0); for (int b = 0; b < len_; ++b) t.u[b] = std::max(-1.0, std::min(1.0, tracks_[0].u[b] + sd * rng_.normal())); }
            else random_track(t); }
        if (rest_ && K > 1) for (int b = 0; b < len_; ++b) tracks_[K - 1].u[b] = 0.0;
        double s0[Z]; for (int i = 0; i < Z; ++i) s0[i] = z[i] * scale_[i];
        for (auto& t : tracks_) t.grade = grade(t, s0);
        for (int k = K - 1; k > 0; --k) std::swap(tracks_[k], tracks_[static_cast<int>(rng_.uniform() * (k + 1))]);   // equal grades: the leader is drawn, not inherited
        std::stable_sort(tracks_.begin(), tracks_.end(), [](Track const& a, Track const& b) { return a.grade > b.grade; });
        return {tracks_[0].u[0], tracks_[0].grade};
    }

    void spread_sample(const double* z) { if (frozen_) return; for (int i = 0; i < Z; ++i) ss_[i] += z[i] * z[i]; ++sn_; }

    // One watched tick.  z: the state as the brain reads it.  u: the command sent, over the drive's range.
    // bid: the holder's outlook for the present state; goal false while the holder is not the one acting (babble).
    int observe(const double* z, double u, double bid, bool goal) {
        if (!frozen_) { for (int i = 0; i < Z; ++i) scale_[i] = 1.0 / std::max(1e-9, std::sqrt(ss_[i] / std::max<int64_t>(1, sn_))); frozen_ = true; }
        Eigen::VectorXf v(Z); for (int i = 0; i < Z; ++i) v(i) = static_cast<float>(z[i] * scale_[i]);
        ++tick_;
        bus_.begin_tick(tick_);
        auto c = std::make_shared<ogma::ConsensusToken>(); c->tick_id = tick_; c->producer_id = "pcart"; c->fused_embedding = v;
        bus_.publish("obs.pcart.planner", c);
        epm_.tick(tick_);
        bus_.end_tick();
        auto tok = std::dynamic_pointer_cast<const ogma::RealityToken>(bus_.last_value("reality.pcart.planner"));
        if (!tok) { node_ = -1; return -1; }
        for (int id : tok->pruned_ids) forget(id);
        node_ = tok->winner_id; nodes_n_ = tok->node_count;
        if (node_ < 0) { last_ = -1; return -1; }
        Node& n = nodes_[node_];
        if (tok->winner_prototype.size() == Z) { for (int i = 0; i < Z; ++i) n.proto[i] = tok->winner_prototype(i); n.has_proto = true;
            if (near_) { double d2 = 0; for (int i = 0; i < Z; ++i) { const double e = v(i) - n.proto[i]; d2 += e * e; } q2n_ += 1; q2_ += (d2 - q2_) / std::min(q2n_, 5000.0); } }
        if (block_ > 0) rolled(v, u);
        if (goal) { n.gn += 1; n.g += (bid - n.g) / std::min(n.gn, 500.0); }
        // worth: on leaving a situation, it learns from the mean bid over the stay and the worth of the situation entered,
        // the stay's length setting how much each counts (a stay of `kWorth` ticks leaves about a third to what comes after)
        if (goal && prev_ >= 0 && prev_ != node_ && stay_n_ > 0) { auto it = nodes_.find(prev_); if (it != nodes_.end()) { Node& a = it->second; a.wn += 1;
            const double keep = std::pow(1.0 - 1.0 / kWorth, stay_n_);
            a.w += ((1.0 - keep) * stay_bid_ / stay_n_ + keep * n.w - a.w) / std::min(a.wn, 100.0); } }
        if (!goal || prev_ != node_) { stay_bid_ = 0; stay_n_ = 0; }
        if (goal) { stay_bid_ += bid; stay_n_ += 1; }
        prev_ = goal ? node_ : -1;
        if (last_ >= 0 && node_ != last_ && dwell_n_ > 0 && nodes_.count(last_)) step(last_, node_, dwell_u_ / dwell_n_, dwell_n_);
        if (node_ != last_) { dwell_u_ = 0; dwell_n_ = 0; }
        dwell_u_ += u; dwell_n_ += 1; last_ = node_;
        if (tick_ % 50 == 0) sweep();
        return node_;
    }

    // A hand was on the rig: the step in progress is not one the command made.
    void handled() { last_ = -1; dwell_u_ = 0; dwell_n_ = 0; ++epoch_; prev_ = -1; stay_bid_ = 0; stay_n_ = 0; }

    double value() const { return value_of(node_); }
    double value_of(int node) const { auto it = nodes_.find(node); return it == nodes_.end() ? 0.0 : it->second.v; }
    double worth() const { return worth_of(node_); }
    double worth_of(int node) const { auto it = nodes_.find(node); return it == nodes_.end() ? 0.0 : it->second.w; }
    double goal_of(int node) const { auto it = nodes_.find(node); return it == nodes_.end() ? 0.0 : it->second.g; }
    int situation() const { return node_; }
    int nodes() const { return nodes_n_; }
    int64_t tick() const { return tick_; }
    int edges() const { int e = 0; for (auto const& kv : nodes_) e += static_cast<int>(kv.second.out.size()); return e; }
    std::vector<Step> const& steps() const { return steps_; }

    // The chain of best edges from a situation.
    Route route(int from) const {
        Route r; r.value = value_of(from); std::unordered_map<int, bool> seen; int at = from;
        for (;;) {
            auto it = nodes_.find(at); if (it == nodes_.end()) break;
            r.end = it->second.g;
            if (it->second.best < 0) break;
            if (seen.count(at) || r.steps >= 500) { r.looped = true; break; }
            seen[at] = true;
            auto e = it->second.out.find(it->second.best); if (e == it->second.out.end()) break;
            r.ticks += e->second.dwell; ++r.steps; at = it->second.best;
        }
        return r;
    }

private:
    struct Edge { double n = 0, mu = 0, s2 = 0, dwell = 0; };
    struct Node { double g = 0, gn = 0, v = 0, w = 0, wn = 0; int best = -1; double un = 0, um = 0, us2 = 0; std::unordered_map<int, Edge> out;
                  double proto[Z] = {}; bool has_proto = false; std::vector<PendulumCartRls> f; };
    struct Hist { float z[Z] = {}; float u = 0; int node = -1; int64_t epoch = -1; };
    static constexpr int kReach = 150;      // ticks: the longest roll scored, and how old a step is before it is learned

    Hist& at(int64_t t) { return hist_[static_cast<size_t>(t % static_cast<int64_t>(hist_.size()))]; }
    const Node* nearest(const double* s, bool ruled = false) const {
        const Node* b = nullptr; double bd = 1e300;
        for (auto const& kv : nodes_) { if (!kv.second.has_proto) continue; if (ruled && (kv.second.f.empty() || kv.second.f[0].n < 30.0)) continue; double d = 0; for (int i = 0; i < Z; ++i) { const double e = s[i] - kv.second.proto[i]; d += e * e; } if (d < bd) { bd = d; b = &kv.second; } }
        return b;
    }
    double mean_u(int64_t from, int64_t to) { double m = 0; for (int64_t t = from + 1; t <= to; ++t) m += at(t).u; return m / static_cast<double>(to - from); }
    void unit(double* s) const { for (int p = 0; p < PAIRS; ++p) { const int a = 2 * p, b = a + 1; const double sn = s[a] / scale_[a], cs = s[b] / scale_[b], r = std::max(1e-9, std::hypot(sn, cs)); s[a] = sn / r * scale_[a]; s[b] = cs / r * scale_[b]; } }

    void rolled(Eigen::VectorXf const& v, double u) {
        Hist& h = at(tick_); for (int i = 0; i < Z; ++i) h.z[i] = v(i); h.u = static_cast<float>(u); h.node = node_; h.epoch = epoch_;
        const int64_t t0 = tick_ - kReach;
        if (t0 - block_ < 1) return;
        // learn the step that is now `reach` ticks old
        if (dense_ || tick_ % block_ == 0) { Hist const& a = at(t0 - block_); Hist const& b = at(t0);
            if (a.epoch == b.epoch && a.epoch >= 0 && a.node >= 0 && nodes_.count(a.node)) { Node& n = nodes_[a.node];
                if (n.f.empty()) n.f.assign(Z, PendulumCartRls(Z + 2));
                double x[Z + 2]; x[0] = 1.0; for (int i = 0; i < Z; ++i) x[i + 1] = a.z[i]; x[Z + 1] = mean_u(t0 - block_, t0);
                for (int i = 0; i < Z; ++i) n.f[i].update(x, b.z[i] - a.z[i]); } }
        // roll from the state `reach` ticks ago on the commands that were sent
        if (tick_ % 25 != 0 || at(t0).epoch != epoch_ || at(t0).epoch < 0) return;
        double s[Z]; for (int i = 0; i < Z; ++i) s[i] = at(t0).z[i];
        auto cosp = [&](const float* z, int p) { return static_cast<double>(z[2 * p + 1]) / scale_[2 * p + 1]; };
        auto all_in = [&](const float* z) { for (int p = 0; p < PAIRS; ++p) if (cosp(z, p) <= 0.7071) return false; return true; };
        double c0[PAIRS]; for (int p = 0; p < PAIRS; ++p) c0[p] = cosp(at(t0).z, p);
        int k = 0; bool blind = false, away = !all_in(at(t0).z); const bool moving = std::abs(at(t0).z[2 * PAIRS] / scale_[2 * PAIRS]) >= 1.0;
        for (int b = 1; b * block_ <= kReach && k < kHorizons; ++b) {
            const Node* n = nearest(s, borrow_);
            if (n && !n->f.empty() && n->f[0].n >= 30.0) { double x[Z + 2]; x[0] = 1.0; for (int i = 0; i < Z; ++i) x[i + 1] = s[i]; x[Z + 1] = mean_u(t0 + (b - 1) * block_, t0 + b * block_);
                double d[Z]; for (int i = 0; i < Z; ++i) d[i] = n->f[i].predict(x); for (int i = 0; i < Z; ++i) s[i] += d[i]; unit(s); }
            else blind = true;
            for (int j = (b - 1) * block_ + 1; j <= b * block_; ++j) if (all_in(at(t0 + j).z)) away = false;
            if (b * block_ >= kHorizon[k]) { Hist const& y = at(t0 + kHorizon[k]); for (int cat = 0; cat < 2; ++cat) { if (cat == 1 && (!moving || blind || !away)) break; Roll& r = roll_[late_ ? 1 : 0][cat][k];
                bool uy = true, up = true; r.n += 1;
                for (int p = 0; p < PAIRS; ++p) { const int ia = 2 * p, ib = ia + 1;
                    const double cy = y.z[ib] / scale_[ib], sy = y.z[ia] / scale_[ia], cp = s[ib] / scale_[ib], sp = s[ia] / scale_[ia];
                    const double ay = std::atan2(sy, cy), ap = std::atan2(sp, cp); double da = ap - ay; while (da > M_PI) da -= 2 * M_PI; while (da < -M_PI) da += 2 * M_PI;
                    uy = uy && std::abs(ay) < 10.0 * M_PI / 180.0; up = up && std::abs(ap) < 10.0 * M_PI / 180.0;
                    r.se += (cp - cy) * (cp - cy); r.se_still += (c0[p] - cy) * (c0[p] - cy); r.sum_y += cy; r.sum_y2 += cy * cy; r.abs_deg += std::abs(da) * 180.0 / M_PI / PAIRS; }
                (uy ? (up ? r.tp : r.fn) : (up ? r.fp : r.tn)) += 1; r.no_rule += blind; } ++k; }
        }
    }


    struct Track { double u[kTrack] = {}; double grade = 0; };
    // a random track: commands held over stretches of random length
    void random_track(Track& t) { int b = 0; while (b < len_) { const double u = amp_ > 0 ? std::max(-1.0, std::min(1.0, amp_ * rng_.normal())) : 2.0 * rng_.uniform() - 1.0; int len = 1 + static_cast<int>(rng_.uniform() * len_); while (len-- > 0 && b < len_) t.u[b++] = u; } }
    // The best worth a track reaches, lowered by the time to get there at the worth's own averaging rate.
    double grade(Track const& t, const double* s0) const {
        double s[Z]; for (int i = 0; i < Z; ++i) s[i] = s0[i];
        const double keep = std::pow(1.0 - 1.0 / kWorth, block_); double k = 1.0, best = 0.0;
        for (int b = 0; b < len_; ++b) {
            const Node* n = nearest(s, true); if (!n) break;
            double x[Z + 2]; x[0] = 1.0; for (int i = 0; i < Z; ++i) x[i + 1] = s[i]; x[Z + 1] = t.u[b];
            double d[Z]; for (int i = 0; i < Z; ++i) d[i] = n->f[i].predict(x);
            bool ok = true; for (int i = 0; i < Z; ++i) { s[i] += d[i]; ok = ok && std::isfinite(s[i]); }
            if (!ok) break;
            unit(s); k *= keep;
            if (near_) best = std::max(best, k * worth_near(s));
            else { const Node* e = nearest(s); if (e) best = std::max(best, k * e->w); }
        }
        return best;
    }

    double worth_near(const double* s) const {
        double best = 0; const double q2 = std::max(1e-12, q2_);
        for (auto const& kv : nodes_) { if (!kv.second.has_proto || kv.second.w <= 0) continue; double d = 0; for (int i = 0; i < Z; ++i) { const double e = s[i] - kv.second.proto[i]; d += e * e; }
            best = std::max(best, kv.second.w / (1.0 + d / q2)); }
        return best;
    }

    static constexpr double kWorth = 100.0; // ticks: the worth's averaging time, the holder's own outlook window
    static constexpr double kYoung = 4.0;   // dwells an edge's own spread counts as, against the situation's pooled spread
    static constexpr double kPrior = 1.0;   // one unseen outcome of no value, so a single lucky step is not a sure one

    double var_of(Node const& a, Edge const& e) const {
        const double pool = a.un > 1 ? a.us2 / a.un : 0.0;
        return std::max(1e-6, (e.s2 + kYoung * pool) / (e.n + kYoung));
    }
    static double like(double u, double mu, double var) { return std::exp(-0.5 * (u - mu) * (u - mu) / var) / std::sqrt(var); }

    // The expected value of sending u from a: every edge out weighed by count and by the command's likelihood.
    double expect(Node const& a, double u) const {
        double w = 0, s = 0;
        for (auto const& kv : a.out) { const double l = kv.second.n * like(u, kv.second.mu, var_of(a, kv.second)); w += l; s += l * value_of(kv.first); }
        const double pool = std::max(1e-6, a.un > 1 ? a.us2 / a.un : 0.0);
        w += kPrior * like(u, a.um, pool);
        return w > 0 ? s / w : 0.0;
    }

    void step(int from, int to, double u, int dwell) {
        Node& a = nodes_[from];
        // the forecast, before this step is learned
        Step s{tick_, 0, 0, !a.out.empty(), false, false, a.best == to};
        if (!a.out.empty()) {
            double wc = 0, wn = 0, top_c = -1, top_n = -1; int arg_c = -1, arg_n = -1; double mine_c = 0, mine_n = 0;
            for (auto const& kv : a.out) {
                const double l = kv.second.n * like(u, kv.second.mu, var_of(a, kv.second));
                wc += l; wn += kv.second.n;
                if (l > top_c) { top_c = l; arg_c = kv.first; } if (kv.second.n > top_n) { top_n = kv.second.n; arg_n = kv.first; }
                if (kv.first == to) { mine_c = l; mine_n = kv.second.n; }
            }
            s.p_cmd = static_cast<float>(wc > 0 ? mine_c / wc : 0); s.p_count = static_cast<float>(wn > 0 ? mine_n / wn : 0);
            s.hit_cmd = arg_c == to; s.hit_count = arg_n == to;
        }
        steps_.push_back(s);
        // learn
        a.un += 1; { const double d = u - a.um; a.um += d / a.un; a.us2 += d * (u - a.um); }
        Edge& e = a.out[to]; e.n += 1; { const double d = u - e.mu; e.mu += d / e.n; e.s2 += d * (u - e.mu); } e.dwell += (dwell - e.dwell) / e.n;
    }

    void sweep() {
        for (int pass = 0; pass < 2; ++pass)
            for (auto& kv : nodes_) {
                Node& a = kv.second; double top = a.g; int arg = -1;
                for (auto const& e : a.out) { const double q = gamma_ * expect(a, e.second.mu); if (q > top) { top = q; arg = e.first; } }
                a.v = top; a.best = arg;
            }
    }

    void forget(int id) { nodes_.erase(id); for (auto& kv : nodes_) { kv.second.out.erase(id); if (kv.second.best == id) kv.second.best = -1; } if (last_ == id) last_ = -1; }

    double gamma_;
    ogma::InProcessBus bus_; ogma::EPM epm_;
    double ss_[Z] = {}, scale_[Z]; int64_t sn_ = 0; bool frozen_ = false;
    int64_t tick_ = 0; int node_ = -1, last_ = -1, nodes_n_ = 0;
    double dwell_u_ = 0; int dwell_n_ = 0;
    std::unordered_map<int, Node> nodes_; std::vector<Step> steps_;
    int prev_ = -1; double stay_bid_ = 0; int stay_n_ = 0;
    std::vector<Track> tracks_; PendulumCartRng rng_; int64_t plan_wait_ = 0;
    bool near_ = false, rest_ = false; double q2_ = 0, q2n_ = 0; int len_ = kTrack; double amp_ = 0;
    bool dense_ = false;
    int block_ = 0; bool late_ = false, borrow_ = false; int64_t epoch_ = 0; std::vector<Hist> hist_; Roll roll_[2][2][kHorizons];
};
using PendulumCartPlanner = PendulumCartPlannerT<5, 1>;

// The arbiter of plan 14.8: the owner keeps the cart until the other's bid leads by one running spread of the difference.
struct PendulumCartArbiter {
    int owner = 0; double n = 0, mean = 0, var = 0;                          // 0 the holder, 1 the planner
    bool accrue = false; double run_sum = 0, run_n = 0;   // off by default: a lead that keeps its sign accumulates (sum over n ticks / sqrt n against the same margin)
    bool tie_to_planner = false;   // off by default: a holder that does not lead by the margin gives up the cart (so where the bids have never differed, the planner's varied commands have it)
    int decide(double holder, double planner) {
        const double d = planner - holder; n += 1; const double a = 1.0 / std::min(n, 500.0), e = d - mean;
        mean += a * e; var += a * (e * (d - mean) - var);
        const double m = std::sqrt(std::max(0.0, var));
        double lead = d;
        if (accrue) { if ((d > 0) != (run_sum > 0) || d == 0) { run_sum = 0; run_n = 0; } run_sum += d; run_n += 1; lead = run_sum / std::sqrt(run_n); }
        const int was = owner;
        if (owner == 0 && (tie_to_planner ? lead >= m : lead > m)) owner = 1; else if (owner == 1 && -lead > m) owner = 0;
        if (owner != was) { run_sum = 0; run_n = 0; }
        return owner;
    }
};

}  // namespace ogma::body
