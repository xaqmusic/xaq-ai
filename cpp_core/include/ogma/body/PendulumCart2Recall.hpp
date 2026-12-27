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
// Credit by the stretch (§12.6; set_stretch_credit).  §12.5 measured that grading a command by what followed its tick
// teaches nothing.  Here the unit graded is an attempt, from a placing to a fall:
//   - a situation's rule starts as a plain fit to what the look-ahead did there, and once it has one the memory's
//     proposal is always sent in that situation, so an attempt is the memory's own;
//   - attempts come in pairs.  Before a pair every rule gets one adjustment, a draw sized by what the rule leaves
//     unexplained over the spread of each of its inputs; the first attempt of the pair runs with the adjustment added,
//     the second with it subtracted;
//   - what an attempt is worth is its summed error from the placing on (each later tick counted `stretch_gamma` times
//     the one before; at a fall the error at the fall is taken to go on).  After the pair, every rule that was used in
//     both attempts moves toward the side that was followed by less error, by the difference over the running spread
//     of such differences.
// Nothing here is a constant in the error's units.
//
// Attempts in imagination (§12.7; set_imagine).  §12.6 measured that real attempts are too few and too noisy to search
// with.  Here the attempts are rolled through the brain's own prediction rule, many per tick, with no noise between them:
//   - a situation's rule starts as a plain fit to what the look-ahead did there, as above, and once it has one the
//     memory drives in that situation;
//   - on each tick the brain imagines the memory driving from the present state for a while, once as it is and then
//     in pairs, the present situation's rule with an adjustment added and with it subtracted (the other situations'
//     rules as they are).  The adjustments are draws sized as above;
//   - the adjustments are averaged, each weighted by how much less summed error its imagined attempt held than the
//     others (over the spread of those sums).  The command sent is the adjusted rule's, and the rule moves toward the
//     average by `step`.
// The brain supplies the rolling (PendulumCart2Brain::imagine); this class supplies the rules and the draws.
//
// Everything here reads the brain's own readings and commands.  Nothing reads the rig.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <istream>
#include <memory>
#include <ostream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/EPM.hpp"

#include "ogma/body/PendulumCart.hpp"
#include "v3/ordered_replay.hpp"

namespace ogma::body {

// Plain values to and from a brain file (PendulumCart2Brain::save): the bytes as they are in memory, so a number comes
// back exactly.  A file is read on the kind of machine that wrote it.
namespace pc2io {
template <class T> void put(std::ostream& o, T const& v) { static_assert(std::is_trivially_copyable<T>::value, "plain values only"); o.write(reinterpret_cast<const char*>(&v), sizeof v); }
template <class T> void get(std::istream& i, T& v) { static_assert(std::is_trivially_copyable<T>::value, "plain values only"); i.read(reinterpret_cast<char*>(&v), sizeof v); }
template <class T> void put_vec(std::ostream& o, std::vector<T> const& v) { const uint64_t n = v.size(); put(o, n); if (n) o.write(reinterpret_cast<const char*>(v.data()), static_cast<std::streamsize>(n * sizeof(T))); }
template <class T> bool get_vec(std::istream& i, std::vector<T>& v) { uint64_t n = 0; get(i, n); if (!i || n > (uint64_t{1} << 26)) return false; v.resize(n); if (n) i.read(reinterpret_cast<char*>(v.data()), static_cast<std::streamsize>(n * sizeof(T))); return static_cast<bool>(i); }
}  // namespace pc2io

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
            const bool born = inherit_ > 0 && nodes_.find(node_) == nodes_.end();
            Node& n = nodes_[node_];
            // inherit_ 2 (§13.2): a situation's place moves as the vocabulary settles; its rule is kept the same rule
            // of the state by moving its constant with it.
            if (inherit_ >= 2 && n.has_proto) for (int i = 0; i < Z; ++i) n.w[0] += n.w[i + 1] * (tok->winner_prototype(i) - n.proto[i]);
            for (int i = 0; i < Z; ++i) n.proto[i] = tok->winner_prototype(i);
            n.has_proto = true; ++n.visits;
            // inherit_ 1 (§13.2): a new situation starts with the rule of the nearest situation that has one, written
            // about its own place, and with that situation's spreads; its certainty is a newborn's, so it is free to
            // move.  Without this a new situation takes its ground from a neighbour and holds it with an empty rule.
            if (born) {
                const Node* par = nullptr; double bd = 1e300; int pid = -1;
                for (auto const& kv : nodes_) {
                    if (kv.first == node_ || !kv.second.has_proto || kv.second.n < 30.0) continue;
                    double d = 0; for (int i = 0; i < Z; ++i) { const double e = n.proto[i] - kv.second.proto[i]; d += e * e; }
                    if (d < bd || (d == bd && kv.first < pid)) { bd = d; par = &kv.second; pid = kv.first; }
                }
                if (par) {
                    n.w[0] = par->w[0]; for (int i = 0; i < Z; ++i) { n.w[i + 1] = par->w[i + 1]; n.w[0] += par->w[i + 1] * (n.proto[i] - par->proto[i]); }
                    n.n = par->n; n.resid = par->resid; n.mn = par->mn; for (int i = 0; i < F; ++i) n.m[i] = par->m[i];
                    ++inherited_;
                }
            }
        }
        if (warn_on_) {                                       // §13.10: an entry into a situation, and what followed it
            while (!went_.empty() && st_tick_ - went_.front().second >= warn_within_) { warn_close(went_.front().first, 0.0); went_.pop_front(); }
            if (node_ >= 0 && node_ != went_last_) { went_.push_back({node_, st_tick_}); if (went_last_ >= 0) succ_[went_last_][node_] += 1.0; }
            went_last_ = node_; ++st_tick_;
        }
        return node_;
    }

    // The memory's proposal for a state (the real one or an imagined one): the nearest situation's rule.
    bool propose(const double* z, double& u) const {
        const Node* n = nearest(z); if (!n || n->n < 30.0) return false;
        double f[F]; local(*n, z, f);
        double y = 0; for (int i = 0; i < F; ++i) y += (n->w[i] + sign_ * n->dw[i]) * f[i];
        if (stretch_) n->touched |= sign_ > 0 ? 1 : 2;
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
    // `pose` is the part of `cost` that is where the body is (not how fast it moves): at a fall it is what goes on.
    void record(const double* z, double u, double cost, double pose, bool used) {
        if (imagine_ || !stretch_) {                             // (also under a teacher: a brain handed on to practice then knows each situation's spreads)
            auto it = nodes_.find(node_);
            if (it != nodes_.end() && it->second.has_proto) { double f[F]; local(it->second, z, f); for (int i = 0; i < F; ++i) it->second.m[i] += (f[i] * f[i] - it->second.m[i]) / std::min(it->second.mn + 1.0, 500.0); it->second.mn += 1; }
        }
        if (stretch_) {
            worth_ += disc_ * cost; disc_ *= stretch_gamma_; last_cost_ = pose; ++stretch_ticks_; if (used) ++stretch_used_;
            auto it = nodes_.find(node_);
            if (it != nodes_.end() && it->second.has_proto) { double f[F]; local(it->second, z, f); for (int i = 0; i < F; ++i) it->second.m[i] += (f[i] * f[i] - it->second.m[i]) / std::min(it->second.mn + 1.0, 500.0); it->second.mn += 1; }
        }
        Step s; s.node = node_; for (int i = 0; i < Z; ++i) s.z[i] = z[i]; s.u = u; s.cost = cost; s.pose = pose; s.used = used;
        trail_.push_back(s);
        used_share_ += ((used ? 1.0 : 0.0) - used_share_) / std::min<double>(++acted_, 5000.0);
        if (trail_.size() >= 600) settle(false, 300);
    }
    // The stretch has ended (fell), or a long one is settled in part (keep_last > 0: what follows the older part beyond
    // the newer is the usual in the situation where the newer part begins).
    void settle(bool fell, size_t keep_last) {
        if (stretch_ && keep_last == 0) attempt_ended(fell);
        if (warn_on_ && keep_last == 0) {
            if (fell) {
                for (auto const& e : went_) warn_close(e.first, 1.0);
                if (!trail_.empty()) warn_pose_ += (trail_.back().pose - warn_pose_) / std::min<double>(++warn_falls_, 200.0);
            }
            went_.clear(); went_last_ = -1; st_tick_ = 0;      // entries a hand cut short say nothing
        }
        if (trail_.empty()) return;
        const size_t total = trail_.size(), n = total > keep_last ? total - keep_last : 0;
        if (n == 0) return;
        double G;                                             // what follows the tick being settled
        if (keep_last > 0) {
            auto it = nodes_.find(trail_[total - 1].node);
            G = it != nodes_.end() ? it->second.g_mean : 0.0;
            for (size_t t = total - 1; t >= n; --t) G = trail_[t].cost + gamma_ * G;      // G now follows tick n-1
        } else {
            G = fell ? trail_[total - 1].pose / (1.0 - gamma_) : 0.0;                     // follows the last tick
            if (!fell) { auto it = nodes_.find(trail_[total - 1].node); if (it != nodes_.end()) G = it->second.g_mean; }
        }
        for (size_t t = n; t-- > 0;) {
            learn(trail_[t], G);
            G = trail_[t].cost + gamma_ * G;
        }
        trail_.erase(trail_.begin(), trail_.begin() + n);
    }
    void handled() { trail_.clear(); node_ = -1; went_.clear(); went_last_ = -1; st_tick_ = 0; }
    // An instrument (§12.5): every remembered command counts the same, whatever followed it.
    void set_plain(bool on) { plain_ = on; }
    void set_miss_sent(int level) { miss_sent_ = level; }
    void set_inherit(int level) { inherit_ = level; }
    int64_t inherited() const { return inherited_; }
    // An instrument (plan §13.2), read only by the bench: a yardstick rule, linear over the six situation quantities
    // (gain per quantity, in command ranges), against which each move of a rule by imagined attempts is measured.
    // Nothing here feeds back.  Sizes are in the situation's own measure: the root-mean-square difference of command
    // over the states the situation has held.
    struct Yard { double n = 0, cos = 0, toward = 0, dist = 0, move = 0, gain = 0, noise_cos = 0, gap = 0, gap_gain = 0, gap_n = 0, gap_toward = 0, gr_n = 0, gr_small = 0, gr_full = 0, gr_gain = 0, gr_fav = 0; };   // gap: at the present state, |the rule's command - the regulator's|, both stopped at the limit
    void set_yard(const double* K) { yard_on_ = true; for (int i = 0; i < Z; ++i) yard_k_[i] = K[i]; }
    std::vector<Yard> const& yard() const { return yard_; }
    bool yard_on() const { return yard_on_; }
    // The adjustment that would make the present situation's rule the regulator's (after imagine_begin()).
    void yard_dir(double* d) const {
        Node const& n = *here_; double w0 = 0.0;
        for (int i = 0; i < Z; ++i) { d[i + 1] = yard_k_[i] / scale_[i] - n.w[i + 1]; w0 += yard_k_[i] * n.proto[i] / scale_[i]; }
        d[0] = w0 - n.w[0];
    }
    // How the imagined grade ranks the regulator's rule: a tenth of the way to it and all the way, against the rule as
    // it is, and the favoured adjustment beside them; in spreads of the imagined sums.
    void yard_grade(bool small_better, bool full_better, double full_gain, double fav_gain) {
        const size_t k = static_cast<size_t>(imagined_ / kYardSlice); if (yard_.size() <= k) yard_.resize(k + 1);
        Yard& y = yard_[k]; y.gr_n += 1; y.gr_small += small_better; y.gr_full += full_better; y.gr_gain += full_gain; y.gr_fav += fav_gain;
    }
    static constexpr int64_t kYardSlice = 15000;               // imagined ticks to a slice (five minutes of holding)
    void yard_note(const double* d) {
        Node const& n = *here_; double ws[F]; ws[0] = 0.0;
        for (int i = 0; i < Z; ++i) { ws[i + 1] = yard_k_[i] / scale_[i]; ws[0] += yard_k_[i] * n.proto[i] / scale_[i]; }
        double d0 = 0, d1 = 0, dot = 0, g2 = 0, rdot = 0, r2 = 0;
        for (int i = 0; i < F; ++i) {
            const double diff = ws[i] - n.w[i], g = step_ * d[i], r = rng_yard_.normal() / std::sqrt(std::max(1e-6, n.m[i]));
            d0 += n.m[i] * diff * diff; d1 += n.m[i] * (diff - g) * (diff - g); dot += n.m[i] * g * diff; g2 += n.m[i] * g * g;
            rdot += n.m[i] * r * diff; r2 += n.m[i] * r * r;
        }
        const size_t k = static_cast<size_t>(imagined_ / kYardSlice); if (yard_.size() <= k) yard_.resize(k + 1);
        Yard& y = yard_[k]; y.n += 1; y.dist += std::sqrt(d0); y.move += std::sqrt(g2); y.gain += std::sqrt(d0) - std::sqrt(d1);
        if (g2 > 0 && d0 > 0) { y.cos += dot / std::sqrt(g2 * d0); y.toward += d1 < d0 ? 1.0 : 0.0; }
        if (r2 > 0 && d0 > 0) y.noise_cos += rdot / std::sqrt(r2 * d0);
        double f[F]; local(n, yard_z_, f); double u0 = 0, u1 = 0, ur = 0;
        for (int i = 0; i < F; ++i) { u0 += n.w[i] * f[i]; u1 += (n.w[i] + step_ * d[i]) * f[i]; ur += ws[i] * f[i]; }
        auto cl = [](double v) { return std::max(-1.0, std::min(1.0, v)); };
        const double g0 = std::fabs(cl(u0) - cl(ur)), g1 = std::fabs(cl(u1) - cl(ur));
        y.gap += g0; y.gap_gain += g0 - g1; if (g0 != g1) { y.gap_n += 1; y.gap_toward += g1 < g0 ? 1.0 : 0.0; }
    }
    // An instrument (plan §13.2): every situation is given back a newborn's rule and fit state; the vocabulary (each
    // situation's place and its visit count) is kept.
    void clear_rules() {
        for (auto& kv : nodes_) { Node f; Node& n = kv.second; std::memcpy(f.proto, n.proto, sizeof f.proto); f.has_proto = n.has_proto; f.visits = n.visits; n = f; }
    }
    // Credit by the stretch (see the header).  step: how far a rule moves for a difference of one spread.
    void set_stretch_credit(double stretch_gamma, double step) { stretch_ = true; plain_ = true; stretch_gamma_ = stretch_gamma; step_ = step; }
    int64_t pairs() const { return pairs_; }
    double pair_spread() const { return std::sqrt(std::max(0.0, pair_var_)); }
    double moved_share() const { return pairs_ > 0 ? static_cast<double>(pairs_moved_) / pairs_ : 0.0; }   // pairs after which some rule moved
    void set_adjust_scale(double k) { adjust_scale_ = k; }

    // ---- attempts in imagination (see the header) ---------------------------------------------------------------------
    void set_imagine(double step) { imagine_ = true; plain_ = true; step_ = step; }
    // The present state: false if the nearest situation has no rule yet (the look-ahead then drives, and is fitted).
    bool imagine_begin(const double* z) {
        if (yard_on_) for (int i = 0; i < Z; ++i) yard_z_[i] = z[i];
        flat_.clear(); here_ = nullptr; double bd = 1e300;
        for (auto& kv : nodes_) {
            if (!kv.second.has_proto) continue;
            Flat f; f.n = &kv.second; f.id = kv.first; double d = 0;
            for (int i = 0; i < Z; ++i) { f.p[i] = kv.second.proto[i]; const double e = z[i] * scale_[i] - f.p[i]; d += e * e; }
            flat_.push_back(f);
            if (d < bd) { bd = d; here_ = &kv.second; }
        }
        return here_ && here_->n >= 30.0;
    }
    // One adjustment of the present situation's rule.
    void imagine_draw(double* d) {
        const double sd = adjust_scale_ * std::sqrt(std::max(0.0, here_->resid) / F);
        for (int i = 0; i < F; ++i) d[i] = sd / std::sqrt(std::max(1e-6, here_->m[i])) * rng_.normal();
    }
    // The situation nearest an imagined state, among those imagine_begin() listed (-1: none).
    int nearest_flat(const double* zs, int* hint) const {
        const int N = static_cast<int>(flat_.size()); int bi = -1; double bd = 1e300;
        if (hint && *hint >= 0 && *hint < N) {
            double dd = 0; for (int i = 0; i < Z; ++i) { const double e = zs[i] - flat_[*hint].p[i]; dd += e * e; }
            if (dd < bd) { bd = dd; bi = *hint; }
        }
        for (int j = 0; j < N; ++j) {
            if (j == bi) continue;
            const double* p = flat_[j].p; double dd = 0; int i = 0;
            for (; i < Z; ++i) { const double e = zs[i] - p[i]; dd += e * e; if (dd > bd) break; }
            if (i < Z) continue;
            if (dd < bd || (dd == bd && j < bi)) { bd = dd; bi = j; }
        }
        if (hint) *hint = bi;
        return bi;
    }
    // ---- the map's warning (§13.10, lever A) ----------------------------------------------------------------------------
    // Each situation keeps, counted by entries (a dwell is one observation), how often a fall followed within `within`
    // ticks of entering it.  Not in the brain file: a resumed brain starts the count again.
    void set_warn(bool on, int within) { warn_on_ = on; warn_within_ = std::max(1, within); }
    // The warning of the situation an imagined state is nearest to (after imagine_begin()): its share of entries that a
    // fall followed, drawn toward the share over all entries while the situation has few.
    // mode 1, a control: the situation is picked by the state's bits, not by nearness.
    double warn_of(const double* z, int* hint, int mode) const {
        double zs[Z]; for (int i = 0; i < Z; ++i) zs[i] = z[i] * scale_[i];
        const int N = static_cast<int>(flat_.size()); if (N == 0) return warn_all_;
        int bi;
        if (mode == 1) { uint64_t h; std::memcpy(&h, &zs[0], 8); h ^= h >> 29; h *= 0x9E3779B97F4A7C15ull; h ^= h >> 32; bi = static_cast<int>(h % static_cast<uint64_t>(N)); }
        else bi = nearest_flat(zs, hint);
        if (bi < 0) return warn_all_;
        auto it = warn_.find(flat_[bi].id); if (it == warn_.end()) return warn_all_;
        return (it->second.wfall * it->second.went + warn_all_ * 10.0) / (it->second.went + 10.0);
    }
    // ---- a neighbour to aim at (§13.7, §13.10; lever A's second form) ------------------------------------------------------
    // After imagine_begin(), from the present state z: among the situations that have usually followed the present one
    // (20 entries or more from here), the one with the lowest warning is the place to aim at.  The weight is how much
    // lower its warning is than the usual successor's: nothing better next door, no pull.
    // mode 1, a control: a successor picked by the tick.  mode 2, a control: the one with the highest warning.
    void aim_begin(const double* z, int mode) {
        aim_w_ = 0.0; aim_d0_ = 1.0; aim_ok_ = false;
        auto it = succ_.find(node_); if (it == succ_.end()) return;
        std::vector<std::pair<int, double>> c;                                   // (situation, entries from here), by id
        for (auto const& kv : it->second) { if (kv.second < 20.0) continue; auto n = nodes_.find(kv.first); if (n != nodes_.end() && n->second.has_proto) c.push_back(kv); }
        if (c.size() < 2) return;
        std::sort(c.begin(), c.end());
        auto warn = [&](int id) { auto w = warn_.find(id); return w == warn_.end() ? warn_all_ : (w->second.wfall * w->second.went + warn_all_ * 10.0) / (w->second.went + 10.0); };
        double usual = 0, tot = 0, lo = 1e300, hi = -1e300; int ilo = -1, ihi = -1;
        for (auto const& kv : c) { const double p = warn(kv.first); usual += kv.second * p; tot += kv.second; if (p < lo) { lo = p; ilo = kv.first; } if (p > hi) { hi = p; ihi = kv.first; } }
        usual /= tot;
        int target = ilo; double gain = usual - lo;
        if (mode == 2) { target = ihi; gain = hi - usual; }
        else if (mode == 1) { uint64_t h = tick_ * 0x9E3779B97F4A7C15ull; h ^= h >> 32; target = c[h % c.size()].first; }
        Node const& n = nodes_.find(target)->second;
        double d = 0; for (int i = 0; i < Z; ++i) { aim_p_[i] = n.proto[i]; const double e = z[i] * scale_[i] - aim_p_[i]; d += e * e; }
        aim_d0_ = std::sqrt(std::max(1e-12, d)); aim_w_ = std::max(0.0, gain); aim_ok_ = true;
        ++aim_n_; aim_gain_ += (aim_w_ - aim_gain_) / std::min<double>(aim_n_, 5000.0);
    }
    // For an imagined state: how far it still is from the place aimed at, as a share of the distance now, times the
    // difference in warning.  In the warning's units (a share of entries).
    double aim_cost(const double* z) const {
        if (!aim_ok_) return 0.0;
        double d = 0; for (int i = 0; i < Z; ++i) { const double e = z[i] * scale_[i] - aim_p_[i]; d += e * e; }
        return aim_w_ * std::min(2.0, std::sqrt(d) / aim_d0_);
    }
    double aim_gain() const { return aim_gain_; }              // recent mean difference in warning between the usual successor and the one aimed at
    int64_t aim_count() const { return aim_n_; }               // ticks on which there was a place to aim at
    double warn_pose() const { return warn_pose_; }            // the usual pose error at a fall
    double warn_all() const { return warn_all_; }              // share of all entries that a fall followed
    int64_t warn_entries() const { return warn_n_; }
    // Spread of the warning over the situations with 10 entries or more: lowest tenth, median, highest tenth.
    void warn_spread(double& lo, double& mid, double& hi, int& k) const {
        std::vector<double> v; for (auto const& kv : warn_) if (kv.second.went >= 10 && nodes_.count(kv.first)) v.push_back(kv.second.wfall);
        k = static_cast<int>(v.size()); lo = mid = hi = 0; if (v.empty()) return;
        std::sort(v.begin(), v.end()); lo = v[v.size() / 10]; mid = v[v.size() / 2]; hi = v[v.size() - 1 - v.size() / 10];
    }
    // The memory's command for an imagined state, the present situation's rule adjusted by d (nullptr: as it is).
    // A state whose nearest situation has no rule keeps the command before it.
    // `hint` (optional, in and out): the situation the caller's last imagined state was nearest to.  The search starts
    // from it and drops a candidate as soon as its distance so far exceeds the best; the answer is the same as a full
    // search's (the nearest, the earliest of equals), only reached in less work.
    double imagine_propose(const double* z, const double* d, double prev, int* hint = nullptr) const {
        double zs[Z]; for (int i = 0; i < Z; ++i) zs[i] = z[i] * scale_[i];
        const int bi = nearest_flat(zs, hint);
        const Flat* best = bi >= 0 ? &flat_[bi] : nullptr;
        if (!best || best->n->n < 30.0) return prev;
        const Node& n = *best->n; const bool adj = d && best->n == here_;
        double y = n.w[0] + (adj ? d[0] : 0.0);
        for (int i = 0; i < Z; ++i) y += (n.w[i + 1] + (adj ? d[i + 1] : 0.0)) * (zs[i] - f_p(*best, i));
        return std::max(-umax_, std::min(umax_, y * umax_));
    }
    // The present situation's rule moves toward the adjustment the imagined attempts favoured.
    void imagine_move(const double* d, double favoured) {
        double rel = 0, wn = 0;
        if (yard_on_) yard_note(d);
        for (int i = 0; i < F; ++i) { rel += d[i] * d[i] * here_->m[i]; wn += here_->w[i] * here_->w[i] * here_->m[i]; here_->w[i] += step_ * d[i]; }
        ++imagined_;
        im_move_ += (std::sqrt(rel) - im_move_) / std::min<double>(imagined_, 5000.0);
        im_rule_ += (std::sqrt(wn) - im_rule_) / std::min<double>(imagined_, 5000.0);
        im_gain_ += (favoured - im_gain_) / std::min<double>(imagined_, 5000.0);
    }
    int64_t imagined() const { return imagined_; }             // ticks on which attempts were imagined
    double imagine_move_size() const { return im_move_; }      // recent size of the favoured adjustment, as a share of the command range
    double imagine_rule_size() const { return im_rule_; }      // recent size of the rule's own command, same units
    double imagine_gain() const { return im_gain_; }           // recent imagined error saved by the favoured adjustment, in spreads of the imagined sums
    double resid_mean() const { double r = 0; int k = 0; for (auto const& kv : nodes_) if (kv.second.n >= 30.0) { r += std::sqrt(kv.second.resid); ++k; } return k ? r / k : 0.0; }

    // ---- the memory to and from a brain file (§12.9) ----------------------------------------------------------------------
    // Everything the memory has learned and every running number: the situation EPM (its own snapshot), each situation's
    // rule in the order the run holds them (the order is behaviour, see v3/ordered_replay.hpp), the spreads, the random
    // generator.  What the options set (which credit, the step, the forgetting) is not in the file: it comes from the
    // brain the file is loaded into.
    void save(std::ostream& o) const {
        using namespace pc2io;
        const std::string e = epm_.snapshot_state().dump();
        put(o, static_cast<uint64_t>(e.size())); o.write(e.data(), static_cast<std::streamsize>(e.size()));
        put(o, tick_); put(o, rng_.s); put(o, ss_); put(o, scale_); put(o, sn_); put(o, frozen_);
        put(o, static_cast<uint64_t>(nodes_.bucket_count())); put(o, static_cast<uint64_t>(nodes_.size()));
        for (auto const& kv : nodes_) { put(o, kv.first); put(o, kv.second); }
        put(o, node_); put(o, nodes_n_); put(o, baked_n_); put(o, tle_);
        put_vec(o, trail_);
        put(o, used_share_); put(o, g_all_); put(o, acted_); put(o, settled_);
        put(o, imagined_); put(o, im_move_); put(o, im_rule_); put(o, im_gain_);
        put(o, sign_); put(o, fall_pose_); put(o, falls_); put(o, worth_); put(o, disc_); put(o, last_cost_); put(o, worth_plus_); put(o, pair_var_);
        put(o, stretch_ticks_); put(o, stretch_used_); put(o, pairs_); put(o, pairs_moved_);
    }
    bool load(std::istream& in) {
        using namespace pc2io;
        uint64_t en = 0; get(in, en); if (!in || en > (uint64_t{1} << 30)) return false;
        std::string e(en, '\0'); in.read(e.data(), static_cast<std::streamsize>(en)); if (!in) return false;
        epm_.restore_state(nlohmann::json::parse(e));
        get(in, tick_); get(in, rng_.s); get(in, ss_); get(in, scale_); get(in, sn_); get(in, frozen_);
        uint64_t bk = 0, nn = 0; get(in, bk); get(in, nn); if (!in || nn > (uint64_t{1} << 24)) return false;
        std::vector<std::pair<int, Node>> ord(nn);
        for (auto& kv : ord) { get(in, kv.first); get(in, kv.second); }
        if (!in) return false;
        ami_ogma::detail::replay_ordered(nodes_, static_cast<size_t>(bk), ord, [](auto& m, std::pair<int, Node> const& kv) { m.emplace(kv.first, kv.second); });
        flat_.clear(); here_ = nullptr;
        get(in, node_); get(in, nodes_n_); get(in, baked_n_); get(in, tle_);
        if (!get_vec(in, trail_)) return false;
        get(in, used_share_); get(in, g_all_); get(in, acted_); get(in, settled_);
        get(in, imagined_); get(in, im_move_); get(in, im_rule_); get(in, im_gain_);
        get(in, sign_); get(in, fall_pose_); get(in, falls_); get(in, worth_); get(in, disc_); get(in, last_cost_); get(in, worth_plus_); get(in, pair_var_);
        get(in, stretch_ticks_); get(in, stretch_used_); get(in, pairs_); get(in, pairs_moved_);
        return static_cast<bool>(in);
    }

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
        double dw[F] = {}, m[F] = {1, 0, 0, 0, 0, 0, 0}, mn = 0; mutable int touched = 0;
        double g_mean = 0, g_var = 0, gn = 0, gm = 0, nm = 0, go = 0, no = 0;
        Node() { for (int i = 0; i < F; ++i) for (int j = 0; j < F; ++j) P[i][j] = i == j ? 100.0 : 0.0; }
    };
    struct Step { int node; double z[Z]; double u, cost, pose; bool used; };

    struct Flat { double p[Z]; Node* n; int id = -1; };
    struct Warn { double went = 0, wfall = 0; };              // §13.10: entries counted, and the share a fall followed (kept beside the
                                                              // situations, not in them: a situation is written to the brain file whole)
    static double f_p(Flat const& f, int i) { return f.p[i]; }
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
        if ((stretch_ || imagine_) && s.used) return;                       // an attempt's own commands are graded by the attempt, not fitted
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
        // What the rule leaves is what an adjustment is drawn over.  miss_sent_ (§13.2): the miss is taken against the
        // command the rule would have sent, which stops at the cart's limit; a rule far past the limit then no longer
        // widens its own draws.
        const double es = miss_sent_ ? s.u / umax_ - std::max(-1.0, std::min(1.0, pred)) : e;
        n.resid += (wt * es * es - n.resid) / std::min(n.n + 1.0, 500.0);
        // Level 2: the fit itself takes that miss.  A command at the cart's limit says only that the rule should be at
        // or past the limit; a rule already there has nothing to correct and has learned nothing about its slopes.
        if (!(miss_sent_ >= 2 && es == 0.0 && e != 0.0)) {
            const double eu = miss_sent_ >= 2 ? es : e;
            for (int i = 0; i < F; ++i) n.w[i] += Pf[i] * eu / fPf;
            for (int i = 0; i < F; ++i) for (int j = 0; j < F; ++j) n.P[i][j] = std::min(1e4, (n.P[i][j] - Pf[i] * Pf[j] / fPf) / keep_);
        }
        n.n += 1;
    }

    // The attempt that just ended, and after the second of a pair, the move.
    void attempt_ended(bool fell) {
        if (stretch_ticks_ == 0) { reset_attempt(); return; }
        // What a fall costs from then on is the usual pose error at a fall (the brain's own running mean), the same for
        // every fall: with this fall's own value, an attempt was graded mostly on how far a link had swung at the last
        // tick, and the rules moved toward quick, tidy falls (§12.6).
        if (fell) fall_pose_ += (last_cost_ - fall_pose_) / std::min<double>(++falls_, 200.0);
        const double worth = worth_ + disc_ * (fell ? fall_pose_ : last_cost_) / (1.0 - stretch_gamma_);
        const bool mine = stretch_used_ * 2 > stretch_ticks_;                  // the memory drove most of it
        reset_attempt();
        if (!mine) { for (auto& kv : nodes_) kv.second.touched = 0; sign_ = 1.0; draw(); return; }
        if (sign_ > 0) { worth_plus_ = worth; sign_ = -1.0; return; }
        const double d = worth_plus_ - worth;                                  // above 0: the subtracted side was followed by less error
        pair_var_ += (d * d - pair_var_) / std::min<double>(++pairs_, 200.0);
        const double r = std::max(-2.0, std::min(2.0, d / std::sqrt(std::max(1e-18, pair_var_))));
        bool moved = false;
        if (pairs_ >= 10) for (auto& kv : nodes_) if (kv.second.touched == 3) { for (int i = 0; i < F; ++i) kv.second.w[i] -= step_ * r * kv.second.dw[i]; moved = true; }
        if (moved) ++pairs_moved_;
        for (auto& kv : nodes_) kv.second.touched = 0;
        sign_ = 1.0; draw();
    }
    void warn_close(int node, double y) {
        warn_all_ += (y - warn_all_) / std::min<double>(++warn_n_, 20000.0);
        if (!nodes_.count(node)) { warn_.erase(node); succ_.erase(node); return; }
        Warn& n = warn_[node]; n.went += 1; n.wfall += (y - n.wfall) / std::min(n.went, 500.0);
    }
    void reset_attempt() { worth_ = 0; disc_ = 1.0; last_cost_ = 0; stretch_ticks_ = 0; stretch_used_ = 0; }
    void draw() {
        for (auto& kv : nodes_) {
            Node& n = kv.second;
            if (n.n < 30.0) { for (int i = 0; i < F; ++i) n.dw[i] = 0; continue; }
            const double sd = adjust_scale_ * std::sqrt(std::max(0.0, n.resid) / F);
            for (int i = 0; i < F; ++i) n.dw[i] = sd / std::sqrt(std::max(1e-6, n.m[i])) * rng_.normal();
        }
    }

    bool imagine_ = false; std::vector<Flat> flat_; Node* here_ = nullptr; int64_t imagined_ = 0; double im_move_ = 0, im_rule_ = 0, im_gain_ = 0;
    bool stretch_ = false; double stretch_gamma_ = 0.999, step_ = 0.3, sign_ = 1.0;
    double fall_pose_ = 0; int64_t falls_ = 0;
    double worth_ = 0, disc_ = 1.0, last_cost_ = 0, worth_plus_ = 0, pair_var_ = 0; int64_t stretch_ticks_ = 0, stretch_used_ = 0, pairs_ = 0, pairs_moved_ = 0;
    bool warn_on_ = false; int warn_within_ = 50, went_last_ = -1; int64_t st_tick_ = 0, warn_n_ = 0, warn_falls_ = 0; double warn_all_ = 0, warn_pose_ = 0;
    std::deque<std::pair<int, int64_t>> went_; std::unordered_map<int, Warn> warn_; std::unordered_map<int, std::unordered_map<int, double>> succ_;
    double aim_p_[Z] = {}, aim_w_ = 0, aim_d0_ = 1, aim_gain_ = 0; bool aim_ok_ = false; int64_t aim_n_ = 0;
    double gamma_, keep_, umax_;
    ogma::InProcessBus bus_; ogma::EPM epm_; uint64_t tick_ = 0;
    PendulumCartRng rng_;
    double ss_[Z] = {}, scale_[Z] = {1, 1, 1, 1, 1, 1}; int64_t sn_ = 0; bool frozen_ = false;
    std::unordered_map<int, Node> nodes_;
    int node_ = -1, nodes_n_ = 0, baked_n_ = 0; double tle_ = 0;
    std::vector<Step> trail_;
    double used_share_ = 0, g_all_ = 0; int64_t acted_ = 0, settled_ = 0; bool plain_ = false; int miss_sent_ = 0; int inherit_ = 0; int64_t inherited_ = 0; bool yard_on_ = false; double yard_k_[Z] = {}; double yard_z_[Z] = {}; std::vector<Yard> yard_; PendulumCartRng rng_yard_{977}; double adjust_scale_ = 1.0;
};

}  // namespace ogma::body
