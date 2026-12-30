// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart: the stage P4 brain, and one run of it.  Header-only, no dependencies, so the headless bench
// (bench/pendulum_cart_p4.cpp) and the Godot scene step the same code: a run watched is the run that was scored.
// Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md §11.8.
//
// The brain's parts:
//   model      "one rule + its own prior" (§11.5): one linear rule over (sin, cos) of the encoder reading, its last
//              change, the cart's acceleration over the tick ahead and the tick behind, and the rule's own earlier
//              prediction.
//   cart rule  next step-count change from the last change and the command (learned; the drive's limits are not told).
//   error      plan §2: 1 - cos(angle), the squared rate, and the cart's place on the rail, each divided by its own
//              running mean taken while babbling, then frozen.
//   selection  candidate command sequences rolled through the brain's own rules; the lowest summed error wins and its
//              first command is sent.  No epistemic term yet.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <deque>
#include "ogma/body/PendulumCartReference.hpp"

namespace ogma::body {

struct PendulumCartRls {
    static constexpr int MAXD = 12;
    int d = 1; double w[MAXD] = {}, P[MAXD][MAXD] = {}; double n = 0;
    explicit PendulumCartRls(int dim = 1) : d(dim) { for (int i = 0; i < MAXD; ++i) P[i][i] = 1e4; }
    double predict(const double* x) const { double y = 0; for (int i = 0; i < d; ++i) y += w[i] * x[i]; return y; }
    void update(const double* x, double y) {
        const double e = y - predict(x);
        double Px[MAXD] = {}, xPx = 1.0;
        for (int i = 0; i < d; ++i) for (int j = 0; j < d; ++j) Px[i] += P[i][j] * x[j];
        for (int i = 0; i < d; ++i) xPx += x[i] * Px[i];
        for (int i = 0; i < d; ++i) w[i] += Px[i] * e / xPx;
        for (int i = 0; i < d; ++i) for (int j = 0; j < d; ++j) P[i][j] -= Px[i] * Px[j] / xPx;
        n += 1;
    }
    // Forget: every direction of the rule becomes less certain by 1/keep, bounded by the uncertainty it was born with.
    void forget(double keep) {
        double top = 0; for (int i = 0; i < d; ++i) top = std::max(top, P[i][i]);
        const double k = std::min(1.0 / keep, 1e4 / std::max(top, 1e-300));
        if (k > 1.0) for (int i = 0; i < d; ++i) for (int j = 0; j < d; ++j) P[i][j] *= k;
    }
};

struct PendulumCartBrainOptions {
    int horizon = 25, block = 2, candidates = 400;
    bool scale_spread = true, cart_quartic = true, freeze = false;
    // P5: the "still" term of the prior counts only as far as the pole is up: rate^2 * (1 + cos)/2.  The prior is one
    // state, up AND still; ungated, stillness is asked for everywhere and holds the pole where it hangs (§11.10).
    bool rate_up_only = false;
    // P6: a tick with no encoder reading (§11.11).
    //   0  the brain is handed the last reading again and not told, as a bus that repeats a stale value does
    //   1  told: it keeps the last reading and does not learn the pole rule from a tick it did not see
    //   2  told, and it carries the angle forward on its own rule's prediction (the filter's predict step, no correction)
    int missing = 0;
    // Re-learning (§11.12).  0 = off: the pole rule weighs every tick it has ever seen equally, so after a minute a new
    // tick barely moves it.  Above 0: while the rule's error stays above its own usual level, the rule forgets, at
    // keep = 1 / (1 + relearn * (z - 1)) per tick and never below relearn_floor, where z is the recent mean of the
    // squared error over its long-run mean, each tick counted for at most 9 so that one knock is not read as a new pole.
    double relearn = 0, relearn_floor = 0.9;
    // Reach probe (§11.13), an instrument: 0 = off.  Above 0: each tick the pole rule is rolled forward `reach` ticks from
    // where the pole was `reach` ticks ago, along what the cart then in fact did, and its angle is compared with the
    // angle then read.  Nothing reads the result but reach_rms().
    int reach = 0;
    // The look-ahead from the rule's reach (§11.14).  0 = off: the look-ahead is `horizon`.  Above 0 (degrees): the reach
    // probe runs over `reach_max` ticks, keeps a running mean square of the rule's rolled-forward error at each distance
    // (over the last `reach_memory` windows), and the look-ahead is the first distance at which that error reaches
    // `reach_level` degrees.  `horizon` is where it starts, until the probe has 100 windows.
    double reach_level = 0; int reach_max = 64, reach_min = 8, reach_memory = 1000;
    // The comparison arm of §11.14: the look-ahead is `efold_mult` times the ticks a small lean takes to grow e-fold by
    // the rule's own weights, read once a second.  0 = off.
    double efold_mult = 0;
    // The reach is taken only from windows in which the pole rule was never sharply surprised: its one-tick surprise,
    // log(1 + |error| / usual error), stayed under its own running mean plus this many of its own spreads (0 = every
    // window counts).  A knock from outside shows as such a spike within a tick (plan §11.17, §11.18).
    double reach_spike = 0;
    // The reach's error curve starts again when the brain takes the cart: what it took while the cart moved at random
    // (the pole hanging, easy to forecast far ahead) is dropped, and the look-ahead is `horizon` until 100 new windows.
    bool reach_fresh = false;
    // Exploration from the rules' own uncertainty (§11.19).  0 = off: the candidates are scored by the rules as they
    // stand.  Above 0: each tick one set of weights is drawn for each rule from that rule's own posterior (its weights,
    // its covariance times its usual error, times `explore` squared) and the candidates are scored by the drawn rules.
    // A brain that knows nothing draws wild rules and so moves at random; as the covariance shrinks the draw closes on
    // the rule and the choice on the best.  The usual error is floored at the sensor's own resolution and each tick is
    // counted for at most 9 times it, so that one knock is not read as not knowing.
    double explore = 0;
    // A control for §11.19: the error's three scales handed over (0 = taken by the brain itself).
    double scale_given[3] = {0, 0, 0};
    // With no babbling phase (PendulumCartBrainSession::begin_exploring), where the error's scales come from:
    //   0  from not knowing: each term's mean were the state anywhere at random (any angle, anywhere on the rail, the
    //      pole carrying the energy that reaches upright).  The angle's and the cart's are then plain numbers; the
    //      rate's needs the pole's own time constant, which is read from the pole rule once a second.
    //   1  each term's running mean over the life so far (measured: the brain stays still, plan §11.19)
    //   2  none: each scale is 1
    int scale_self = 0;
    // The meta loop's first handle (§11.20): the rate term's scale is multiplied by this, whatever its source.  1 = as it
    // was.  Live (set_rate_scale); a higher loop is meant to move it.
    double rate_mult = 1.0;
};

// The brain.  It is given: the tick length, the encoder's and the stepper's resolution, the rail's length (from the homing
// move), and the drive's largest command.  It is never given the pole's length, gravity, friction, or the drive's limits.
class PendulumCartBrain {
public:
    PendulumCartBrain() : PendulumCartBrain(PendulumCartParams{}, PendulumCartBrainOptions{}, 0) {}
    PendulumCartBrain(PendulumCartParams const& p, PendulumCartBrainOptions o, uint64_t seed)
        : o_(o), dt_(p.tick_dt), per_(2.0 * M_PI / p.encoder_counts), step_(p.step_length), travel_(p.travel), umax_(p.accel_max),
          pole_(11), cart_(3), rng_(1300 + seed) {
        pole_.w[1] = 1.0; cart_.w[1] = 1.0;
        h_ = o_.horizon;
        if (o_.reach_level > 0) o_.reach = std::max(o_.reach_max, o_.horizon);
        const int span = o_.reach_level > 0 ? o_.reach : o_.efold_mult > 0 ? std::max(o_.reach_max, o_.horizon) : o_.horizon;
        nb_ = std::max(1, (span + o_.block - 1) / o_.block);
        best_.assign(nb_, 0.0);
    }

    // A new reading.  `sent` is the command the brain sent for the tick that just ended.
    // `enc_valid` false: no encoder reading arrived this tick; `enc` is then the last one that did (see `missing`).
    void observe(int64_t steps, int64_t enc, double sent, bool learn, bool enc_valid = true) {
        sent_ = sent;
        double theta = M_PI + enc * per_; const double x = steps * step_;
        bool learn_pole = learn, graded = true;
        if (o_.missing > 0) {
            if (!enc_valid) {
                learn_pole = false; graded = false; ++coasted_; resync_ = 2;
                if (o_.missing == 2) {
                    // the prediction step of the filter with no correction: the angle moves by what the rule expects
                    double pred = change_;
                    if (have_ >= 3) { const double acc = (x - x_ - dx_) / (dt_ * dt_); double f[PendulumCartRls::MAXD]; pole_features(f, theta_, change_, acc, acc_, prior_); pred = pole_.predict(f); }
                    theta = theta_ + pred;
                }
            } else if (resync_ > 0) { learn_pole = false; graded = false; --resync_; }   // the first readings back carry the gap's error
        }
        if (have_ >= 1) {
            const double change = theta - theta_, dx = x - x_;
            if (have_ >= 2) {
                const double acc = (dx - dx_) / (dt_ * dt_);                  // what the cart in fact did over that tick
                if (have_ >= 3) {
                    // The rule predicts on every tick, learning or not: its own earlier prediction is one of its inputs.
                    // (Before 2026-12-14 a tick without learning fed the measured change there instead, which no run with
                    // learning on ever did; the --freeze arm of §11.8 was measured that way.)
                    double f[PendulumCartRls::MAXD]; pole_features(f, theta_, change_, acc, acc_, prior_);
                    const double pred = pole_.predict(f);
                    if (graded) { last_pred_ = pred; last_err_ = change - pred; }             // diagnostics only
                    spike_ = false;
                    if (o_.reach_spike > 0 && graded && innov_n_ >= 50 && innov_var_ > 0) {
                        const double sp = std::log1p(std::abs(last_err_) / std::sqrt(innov_var_));
                        spike_ = sp_n_ > 50 && sp > sp_mean_ + o_.reach_spike * std::sqrt(std::max(sp_var_, 1e-12));
                        sp_n_ = std::min(sp_n_ + 1.0, 5000.0);                        // the scale is taken after the test
                        const double d = sp - sp_mean_; sp_mean_ += d / sp_n_; sp_var_ += (d * (sp - sp_mean_) - sp_var_) / sp_n_;
                    }
                    if (learn && learn_pole) {
                        if (o_.relearn > 0 && innov_n_ >= 50 && innov_var_ > 0) {
                            z_ += (std::min(last_err_ * last_err_ / innov_var_, 9.0) - z_) / 25.0;
                            keep_ = std::max(o_.relearn_floor, 1.0 / (1.0 + o_.relearn * std::max(0.0, z_ - 1.0)));
                            if (keep_ < 1.0) { pole_.forget(keep_); forgot_ += 1.0 - keep_; }
                        }
                        innov_var_ = innov_n_ < 1 ? last_err_ * last_err_ : innov_var_ + (last_err_ * last_err_ - innov_var_) / std::min(innov_n_ + 1.0, 500.0);
                        innov_n_ += 1;
                        pole_.update(f, change);
                    }
                    prior_ = pred;
                    if (learn) {
                        double g[3] = {1.0, dx_, sent};
                        if (o_.explore > 0) {
                            const double e = dx - cart_.predict(g), q = step_ * step_ / 12.0;
                            cart_var_ = std::max(q, cart_var_ + (std::min(e * e, 9.0 * std::max(cart_var_, q)) - cart_var_) / std::min(cart_.n + 1.0, 500.0));
                            if (learn_pole) { const double qp = per_ * per_ / 12.0; pole_var_ = std::max(qp, pole_var_ + (std::min(last_err_ * last_err_, 9.0 * std::max(pole_var_, qp)) - pole_var_) / std::min(pole_.n + 1.0, 500.0)); }
                        }
                        cart_.update(g, dx);
                    }
                } else prior_ = change;
                acc_ = acc;
            } else prior_ = change;
            change_ = change; dx_ = dx;
        }
        theta_ = theta; x_ = x; if (have_ < 3) ++have_;
        if (o_.reach > 0) { if (have_ >= 3 && graded) reach_probe(); else snaps_.clear(); }
    }
    void handled() { snaps_.clear(); have_ = 0; change_ = 0; dx_ = 0; acc_ = 0; prior_ = 0; std::fill(best_.begin(), best_.end(), 0.0); }

    // running means of the error's terms, taken while babbling
    void take_spread() {
        m_[0] += 1.0 - std::cos(theta_); m_[1] += rate_term(theta_, change_ / dt_); m_[2] += cart_term(x_); ++mn_;
    }
    // With no babbling phase: the scales of a brain that knows only its own rule (scale_self 0).  Called once a tick.
    void take_scale_own() {
        own_ = true;
        if (pole_.n >= 25 && ++own_wait_ >= 50) { own_wait_ = 0; const double e = lean_efold_ticks(); if (e > 0) { const double w = std::acosh(M_E) / (e * dt_); own_w2_ = w * w; } }   // from rest a lean grows as cosh(w t)
    }
    bool   scales_own() const { return own_; }
    double own_rate2() const { return own_w2_; }               // the pole's own time constant, as (1/s)^2 (0 = not yet read)
    double explore_share() const { return explore_share_; }    // of the last choice
    double explore_recent() const { return explore_mean_; }    // its mean over the last second
    void set_explore(double scale) { o_.explore = scale > 0.0 ? scale : 0.0; }   // live
    bool has_spread() const { return mn_ > 0 || own_; }
    int64_t learned() const { return static_cast<int64_t>(pole_.n); }
    double spread(int i) const { const double s = spread_base(i); return i == 1 && o_.scale_spread ? s * o_.rate_mult : s; }
    void   set_rate_scale(double mult) { o_.rate_mult = mult > 0.0 ? mult : 1.0; }   // live
    double rate_scale() const { return o_.rate_mult; }
    double sent() const { return sent_; }                      // the command the brain last saw sent, m/s^2
    double spread_base(int i) const {
        if (!o_.scale_spread) return 1.0;
        if (o_.scale_given[i] > 0) return o_.scale_given[i];
        if (mn_ > 0) return std::max(1e-12, m_[i] / mn_);
        if (!own_) return 1.0;
        // means over an angle anywhere, a place anywhere on the rail, and rate^2 = 2 w^2 (1 + cos): the energy of upright
        if (i == 0) return 1.0;
        if (i == 2) return o_.cart_quartic ? 0.2 : 1.0 / 3.0;
        return own_w2_ > 0 ? (o_.rate_up_only ? 3.0 : 2.0) * own_w2_ : 1e12;      // until the rule gives one, the rate is not asked for
    }

    double x() const { return x_; }
    double v() const { return dx_ / dt_; }
    double rate() const { return change_ / dt_; }
    double pole_weight(int i) const { return pole_.w[i]; }
    double cart_weight(int i) const { return cart_.w[i]; }

    // Choose the command for the tick ahead.
    double choose() {
        if (o_.efold_mult > 0 && pole_.n >= 500 && ++efold_wait_ >= 50) {
            efold_wait_ = 0; const double e = lean_efold_ticks();
            if (e > 0) h_ = std::max(o_.reach_min, std::min(std::max(o_.reach_max, o_.horizon), static_cast<int>(std::lround(o_.efold_mult * e))));
        }
        const int K = std::max(4, o_.candidates);
        double c_sum = 0.0, c_max = 0.0;
        double best_cost = 1e300; std::vector<double> best_seq = best_, seq(nb_);
        const bool ex = o_.explore > 0;
        double drawn_best = 1e300, drawn_cost = 0;                             // by the drawn rules: the winner, and its cost by the rules as they stand
        if (ex) draw_rules();
        for (int k = 0; k < K; ++k) {
            if (k == 0) seq = best_;                                           // what it meant to do a tick ago
            else if (k == 1) std::fill(seq.begin(), seq.end(), 0.0);
            else if (k < K / 2) { const double s = (k % 2 ? 0.1 : 0.4) * umax_; for (int b = 0; b < nb_; ++b) seq[b] = clamp(best_[b] + s * rng_.normal()); }
            else for (int b = 0; b < nb_; ++b) seq[b] = (2.0 * rng_.uniform() - 1.0) * umax_;
            const double c = roll(seq);
            if (ex) {
                const double cd = roll(seq, nullptr, nullptr, &pole_draw_, &cart_draw_);
                if (cd < drawn_best) { drawn_best = cd; drawn_cost = c; best_seq = seq; }
                if (c < best_cost) best_cost = c;
            } else if (c < best_cost) { best_cost = c; best_seq = seq; }
            c_sum += c; c_max = std::max(c_max, c);
        }
        best_ = best_seq; last_cost_ = ex ? drawn_cost : best_cost;
        cand_mean_ = c_sum / K; cand_max_ = c_max;
        if (ex) {
            // how far the choice was from the best, by the rules as they stand: 0 = it was the best, 1 = no better than a candidate at random
            const double span = cand_mean_ - best_cost;
            explore_share_ = span > 1e-12 ? std::max(0.0, std::min(1.0, (drawn_cost - best_cost) / span)) : 0.0;
            explore_mean_ += (explore_share_ - explore_mean_) / 50.0;
        }
        roll(best_, &plan_theta_, &plan_x_);                                   // diagnostics only: what the chosen plan predicts
        return best_[0];
    }
    double last_cost() const { return last_cost_; }

    // ---- diagnostics (read by the inspector's module; nothing here feeds back) -----------------------------------------
    static const char* pole_feature_name(int i) {
        static const char* const n[11] = {"1", "last change", "accel ahead", "sin", "cos", "accel ahead x sin", "accel ahead x cos",
                                          "own prior", "accel behind", "accel behind x sin", "accel behind x cos"};
        return i >= 0 && i < 11 ? n[i] : "";
    }
    int    pole_dim() const { return pole_.d; }
    double pole_weight_sd(int i) const { return std::sqrt(std::max(0.0, pole_.P[i][i] * innov_var_)); }   // posterior spread of a weight
    double cart_weight_sd(int i) const { return std::sqrt(std::max(0.0, cart_.P[i][i])); }
    double theta() const { return theta_; }
    double last_prediction() const { return last_pred_; }      // of the change just measured, radians
    double last_error() const { return last_err_; }
    void   set_relearn(double gain) { o_.relearn = gain > 0.0 ? gain : 0.0; if (o_.relearn <= 0.0) { z_ = 1; keep_ = 1; } }   // live
    double relearn_level() const { return z_; }        // recent squared error over its long-run mean (1 = as usual)
    double relearn_keep() const { return keep_; }      // 1 = not forgetting
    double relearn_total() const { return forgot_; }   // summed (1 - keep): how much forgetting the run has done
    // The reach probe's result: rms error of the angle `k` ticks ahead, radians, over windows that began with the pole
    // within 10 degrees of upright (near = true) or anywhere else.
    int    horizon_now() const { return h_; }           // the look-ahead in use, ticks
    int64_t reach_seen() const { return reach_seen_; }  // windows finished
    int64_t reach_used() const { return reach_used_; }  // windows the running error curve has taken (all of them unless reach_spike is on)
    void set_reach_spike(double spreads) { o_.reach_spike = spreads > 0.0 ? spreads : 0.0; }   // live
    void set_reach_fresh(bool on) { o_.reach_fresh = on; }
    // The brain has just taken the cart (called by the run).
    void took_over() { if (o_.reach_fresh && o_.reach_level > 0) { std::fill(reach_ms_.begin(), reach_ms_.end(), 0.0); reach_used_ = 0; if (o_.efold_mult <= 0) h_ = o_.horizon; } }
    int    reach_span() const { return o_.reach; }      // ticks a window runs (0 = the probe is off)
    // |error| of the angle k ticks into the window that just finished (it began reach_span() ticks ago), radians
    double reach_last(int k) const { return (k >= 1 && k < static_cast<int>(reach_last_.size())) ? reach_last_[k] : 0.0; }
    // Live: the error level, in degrees, at which the look-ahead ends (0 = the fixed `horizon`).  The plan's length changes
    // with it; the error curve is kept if the probe was already running at that span.
    void set_reach_level(double deg) {
        o_.reach_level = deg > 0.0 ? deg : 0.0;
        const int wide = std::max(o_.reach_max, o_.horizon);
        int span = o_.efold_mult > 0 ? wide : o_.horizon;
        if (o_.reach_level > 0) {
            if (o_.reach != wide) { o_.reach = wide; reach_sq_[0].clear(); reach_sq_[1].clear(); reach_ms_.clear(); reach_n_[0] = reach_n_[1] = 0; reach_seen_ = 0; reach_used_ = 0; snaps_.clear(); }
            span = wide; reach_apply();
        } else if (o_.efold_mult <= 0) h_ = o_.horizon;
        nb_ = std::max(1, (span + o_.block - 1) / o_.block);
        best_.resize(nb_, best_.empty() ? 0.0 : best_.back());
    }
    double reach_recent_rms(int k) const { return (k >= 1 && k < static_cast<int>(reach_ms_.size())) ? std::sqrt(reach_ms_[k]) : 0.0; }
    double reach_rms(bool near, int k) const { const int b = near ? 0 : 1; return (k >= 1 && k <= o_.reach && reach_n_[b] > 0) ? std::sqrt(reach_sq_[b][k] / reach_n_[b]) : 0.0; }
    int64_t reach_windows(bool near) const { return reach_n_[near ? 0 : 1]; }
    void reach_break() { snaps_.clear(); }             // something outside the rule's world happened (a knock)
    void reach_restart() { for (auto& v : reach_sq_) std::fill(v.begin(), v.end(), 0.0); reach_n_[0] = reach_n_[1] = 0; if (o_.reach_level <= 0) snaps_.clear(); }
    // Ticks for a small lean to grow e-fold with the cart at rest, by the rule's own weights (0 = it does not grow).
    double lean_efold_ticks() const {
        double th = 0.01, ch = 0, pr = 0;
        for (int k = 1; k <= 2000; ++k) {
            double f[PendulumCartRls::MAXD]; pole_features(f, th, ch, 0.0, 0.0, pr);
            const double nch = pole_.predict(f); const double prev = th; th += nch; ch = nch; pr = nch;
            if (std::abs(th) >= 0.01 * M_E) return (k - 1) + (0.01 * M_E - std::abs(prev)) / std::max(1e-12, std::abs(th) - std::abs(prev));
        }
        return 0.0;
    }
    double innovation_sd() const { return std::sqrt(std::max(0.0, innov_var_)); }
    double term(int i) const { return i == 0 ? 1.0 - std::cos(theta_) : i == 1 ? rate_term(theta_, rate()) : cart_term(x_); }
    double candidate_mean() const { return cand_mean_; }
    double candidate_max() const { return cand_max_; }
    std::vector<double> const& plan_commands() const { return best_; }
    std::vector<double> const& plan_theta() const { return plan_theta_; }
    std::vector<double> const& plan_x() const { return plan_x_; }
    PendulumCartBrainOptions const& options() const { return o_; }
    double tick_dt() const { return dt_; }
    double travel() const { return travel_; }
    int64_t coasted() const { return coasted_; }               // ticks carried on the rule's own prediction
    int    driver_code = 0;                                    // set by the run: 0 watching, 1 babbling, 2 choosing
    int64_t babble_left = 0;

private:
    double clamp(double u) const { return std::max(-umax_, std::min(umax_, u)); }
    double rate_term(double th, double rate) const { return o_.rate_up_only ? rate * rate * 0.5 * (1.0 + std::cos(th)) : rate * rate; }
    double cart_term(double x) const { const double r = x / travel_; return o_.cart_quartic ? r * r * r * r : r * r; }
    static void pole_features(double* f, double theta, double change, double u, double up, double prior) {
        const double s = std::sin(theta), c = std::cos(theta);
        f[0] = 1.0; f[1] = change; f[2] = u; f[3] = s; f[4] = c; f[5] = u * s; f[6] = u * c; f[7] = prior; f[8] = up; f[9] = up * s; f[10] = up * c;
    }
    void reach_probe() {
        const int H = o_.reach;
        if (reach_sq_[0].empty()) { reach_sq_[0].assign(H + 1, 0.0); reach_sq_[1].assign(H + 1, 0.0); reach_ms_.assign(H + 1, 0.0); }
        if (static_cast<int>(reach_last_.size()) != H + 1) reach_last_.assign(H + 1, 0.0);
        snaps_.push_back({theta_, change_, prior_, acc_, spike_});
        if (static_cast<int>(snaps_.size()) <= H) return;
        Snap const& a = snaps_.front();
        double th = a.th, ch = a.ch, pr = a.pr, up = a.acc;
        const int b = std::abs(std::remainder(a.th, 2.0 * M_PI)) < 10.0 * M_PI / 180.0 ? 0 : 1;
        bool use = true;
        if (o_.reach_spike > 0) for (int k = 1; k <= H; ++k) if (snaps_[k].spike) { use = false; break; }
        for (int k = 1; k <= H; ++k) {
            const double acc = snaps_[k].acc;                                  // what the cart did over that tick
            double f[PendulumCartRls::MAXD]; pole_features(f, th, ch, acc, up, pr);
            const double nch = pole_.predict(f); th += nch; ch = nch; pr = nch; up = acc;
            const double e = th - snaps_[k].th; reach_sq_[b][k] += e * e; reach_last_[k] = std::abs(e);
            if (use) reach_ms_[k] += (e * e - reach_ms_[k]) / std::min<double>(reach_used_ + 1.0, o_.reach_memory);   // read by reach_apply and the inspector
        }
        ++reach_n_[b]; ++reach_seen_; if (use) ++reach_used_; snaps_.pop_front();
        reach_apply();
    }
    void reach_apply() {
        if (o_.reach_level <= 0 || reach_used_ < 100 || reach_ms_.empty()) return;
        const int H = static_cast<int>(reach_ms_.size()) - 1;
        const double lv = o_.reach_level * M_PI / 180.0; int k = 1;
        while (k < H && reach_ms_[k] < lv * lv) ++k;
        h_ = std::max(o_.reach_min, k);
    }
    // One set of weights for each rule, drawn from the rule's own posterior: weights + explore * sd * chol(P) * z.
    static void draw(PendulumCartRls const& r, double var, double scale, PendulumCartRng& rng, PendulumCartRls& out) {
        const int d = r.d; double L[PendulumCartRls::MAXD][PendulumCartRls::MAXD] = {}, z[PendulumCartRls::MAXD];
        for (int i = 0; i < d; ++i) for (int j = 0; j <= i; ++j) {
            double s = r.P[i][j]; for (int k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
            if (i == j) L[i][i] = s > 0 ? std::sqrt(s) : 0.0; else L[i][j] = L[j][j] > 0 ? s / L[j][j] : 0.0;
        }
        for (int i = 0; i < d; ++i) z[i] = rng.normal();
        const double sd = scale * std::sqrt(std::max(var, 0.0));
        out.d = d; out.n = r.n;
        for (int i = 0; i < d; ++i) { double s = 0; for (int k = 0; k <= i; ++k) s += L[i][k] * z[k]; out.w[i] = r.w[i] + sd * s; }
    }
    void draw_rules() {
        draw(pole_, std::max(pole_var_, per_ * per_ / 12.0), o_.explore, rng_, pole_draw_);
        draw(cart_, std::max(cart_var_, step_ * step_ / 12.0), o_.explore, rng_, cart_draw_);
    }
    // Summed error of one command sequence, rolled through the brain's own rules.
    double roll(std::vector<double> const& seq, std::vector<double>* out_theta = nullptr, std::vector<double>* out_x = nullptr,
                PendulumCartRls const* pole = nullptr, PendulumCartRls const* cart = nullptr) const {
        PendulumCartRls const& pole_ = pole ? *pole : this->pole_; PendulumCartRls const& cart_ = cart ? *cart : this->cart_;
        if (out_theta) out_theta->clear();
        if (out_x) out_x->clear();
        double th = theta_, ch = change_, pr = prior_, x = x_, dx = dx_, up = acc_, cost = 0.0;
        const double s0 = spread(0), s1 = spread(1), s2 = spread(2);
        for (int k = 0; k < h_; ++k) {
            const double u = seq[std::min(nb_ - 1, k / o_.block)];
            double g[3] = {1.0, dx, u}; const double ndx = cart_.n > 0 ? cart_.predict(g) : dx + u * dt_ * dt_;
            const double acc = (ndx - dx) / (dt_ * dt_);
            double f[PendulumCartRls::MAXD]; pole_features(f, th, ch, acc, up, pr);
            const double nch = pole_.predict(f);
            th += nch; ch = nch; pr = nch; x += ndx; dx = ndx; up = acc;
            const double rate = ch / dt_;
            cost += (1.0 - std::cos(th)) / s0 + rate_term(th, rate) / s1 + cart_term(x) / s2;
            if (out_theta) out_theta->push_back(th);
            if (out_x) out_x->push_back(x);
        }
        return cost;
    }

    PendulumCartBrainOptions o_; double dt_, per_, step_, travel_, umax_;
    PendulumCartRls pole_, cart_; PendulumCartRng rng_;
    int have_ = 0, nb_ = 1; double theta_ = M_PI, x_ = 0, change_ = 0, dx_ = 0, acc_ = 0, prior_ = 0, last_cost_ = 0;
    double m_[3] = {0, 0, 0}; int64_t mn_ = 0;
    bool own_ = false; int own_wait_ = 49; double own_w2_ = 0, explore_share_ = 0, explore_mean_ = 0, pole_var_ = 0, cart_var_ = 0;
    PendulumCartRls pole_draw_, cart_draw_;
    std::vector<double> best_;
    double z_ = 1, keep_ = 1, forgot_ = 0;
    double last_pred_ = 0, last_err_ = 0, innov_var_ = 0, innov_n_ = 0, cand_mean_ = 0, cand_max_ = 0;
    std::vector<double> plan_theta_, plan_x_;
    int64_t coasted_ = 0; int resync_ = 0; double sent_ = 0;
    struct Snap { double th, ch, pr, acc; bool spike; };
    bool spike_ = false; double sp_n_ = 0, sp_mean_ = 0, sp_var_ = 0; int64_t reach_used_ = 0;
    std::deque<Snap> snaps_; std::vector<double> reach_sq_[2], reach_ms_, reach_last_; int64_t reach_n_[2] = {0, 0}, reach_seen_ = 0; int h_ = 25, efold_wait_ = 0;
};

// A brain that lives somewhere else (inside a bus module, so the inspector can show it) and is stepped by a run here.
// The module registers its brain under its id; the run looks it up.  One process, one thread.
inline std::unordered_map<std::string, PendulumCartBrain*>& pendulum_cart_brain_registry() {
    static std::unordered_map<std::string, PendulumCartBrain*> r;
    return r;
}

// ----------------------------------------------------------------------------------------------------------------------
// One run with the brain attached.  The brain watches every tick whoever drives.  Three ways to drive:
//   Babble      the brain moves the cart at random (centred on the rail by its own step count), learns, and takes the
//               spread of its error's terms
//   Brain       the brain chooses
//   Instrument  one of the session's reference controllers or floors drives; the brain only watches
// begin() runs the P4 sequence: babble for a while, then (optionally) a hand places the pole, then a chosen driver.
// ----------------------------------------------------------------------------------------------------------------------
enum class PendulumCartDriver { Babble, Brain, Instrument };

class PendulumCartBrainSession {
public:
    void configure(PendulumCartParams const& p, uint64_t seed, PendulumCartBrainOptions o = {}) {
        opt_ = o; seed_ = seed;
        ses_.configure(p, PendulumCartController::External, false, seed);
        B() = PendulumCartBrain(p, o, seed);
        rnd_ = PendulumCartRandom(700 + seed, p.accel_max);
        hz_ = static_cast<int>(std::lround(1.0 / p.tick_dt));
        driver_ = PendulumCartDriver::Instrument; babble_left_ = 0; ses_.set_controller(PendulumCartController::Rest);
        dropout_left_ = 0; dropout_loses_ = false; enc_seen_ = 0; enc_offset_ = 0; self_ = false;
    }
    // A run driven by one of the session's own controllers, exactly as PendulumCartSession runs it; the brain watches.
    void configure_instrument(PendulumCartParams const& p, PendulumCartController c, bool placed, uint64_t seed, PendulumCartBrainOptions o = {}) {
        configure(p, seed, o);
        ses_.configure(p, c, placed, seed);
        if (placed) told();
    }
    // Babble for `babble_ticks` (after the session's one-second jostle), then place the pole if asked, restart the metrics
    // and hand the cart to `after` (`c` when that is an instrument).
    void begin(int babble_ticks, bool place_after, PendulumCartDriver after, PendulumCartController c = PendulumCartController::Rest,
               bool hang_after = false) {
        hang_after_ = hang_after;
        drive(PendulumCartDriver::Babble);
        babble_left_ = babble_ticks + std::max<int64_t>(0, hz_ - ses_.ticks()); place_after_ = place_after; after_ = after; after_c_ = c;
    }
    // No babbling phase: the brain has the cart from the first tick after the session's jostle (use with `explore`).
    void begin_exploring() { drive(PendulumCartDriver::Brain); self_ = true; }
    void drive(PendulumCartDriver d, PendulumCartController c = PendulumCartController::Rest) {
        if (d == PendulumCartDriver::Brain && driver_ != PendulumCartDriver::Brain) B().took_over();
        driver_ = d; babble_left_ = 0;
        ses_.set_controller(d == PendulumCartDriver::Instrument ? c : PendulumCartController::External);
    }
    // A hand on the rig: the brain is told only that it was handled.
    void place() { ses_.place(); told(); }
    void hang()  { ses_.hang(); told(); }
    void tap(double d_omega) { ses_.tap(d_omega); }
    void set_pole_length(double length) { ses_.set_pole_length(length); }
    void skip_steps(double lost) { ses_.skip_steps(lost); }
    // The encoder's readings stop arriving for `ticks`.  lose_counts: the counter itself was off, so the motion during
    // the gap is never counted and every later reading is wrong by it (an incremental encoder has no way back).
    void dropout(int ticks, bool lose_counts = false) { dropout_left_ = ticks; dropout_loses_ = lose_counts; }
    bool in_dropout() const { return dropout_left_ > 0; }
    int64_t encoder_seen() const { return enc_seen_; }           // the encoder count as the brain is handed it
    int64_t encoder_offset() const { return enc_offset_; }       // counts the reading is wrong by (grading only)
    void reset_metrics() { ses_.reset_metrics(); }
    // Another loop's command for the next tick, m/s^2 (plan 14.8).  The brain still chooses and still learns; unused, nothing changes.
    void override_next(double u) { over_ = true; over_u_ = u; }

    double tick() {
        double u = 0.0;
        if (driver_ == PendulumCartDriver::Babble) u = ses_.jostling() ? 0.0 : rnd_.centred(B().x(), B().v());
        else if (driver_ == PendulumCartDriver::Brain) u = (self_ && ses_.jostling()) ? 0.0 : B().choose();
        if (over_) { over_ = false; if (driver_ == PendulumCartDriver::Brain) u = over_u_; }   // another loop has the cart for this tick
        const double sent = ses_.tick(u);
        const PendulumCartObservation ob = ses_.rig().observe();
        const bool learn = driver_ == PendulumCartDriver::Babble || (driver_ == PendulumCartDriver::Brain && !opt_.freeze);
        if (dropout_left_ > 0) {
            --dropout_left_;
            if (dropout_left_ == 0 && dropout_loses_) enc_offset_ += ob.encoder - enc_offset_ - enc_seen_;   // the gap's motion is gone
            B().observe(ob.steps, enc_seen_, sent, learn, false);
        } else {
            enc_seen_ = ob.encoder - enc_offset_;
            B().observe(ob.steps, enc_seen_, sent, learn);
        }
        if (self_ && driver_ == PendulumCartDriver::Brain && ses_.ticks() > hz_ + 1) {
            if (opt_.scale_self == 1) B().take_spread(); else if (opt_.scale_self == 0) B().take_scale_own();
        }
        if (driver_ == PendulumCartDriver::Babble) {
            if (ses_.ticks() > hz_ + 1) B().take_spread();
            if (babble_left_ > 0 && --babble_left_ == 0) {
                if (place_after_) place(); else if (hang_after_) hang();     // a hand stills the pole where it hangs
                ses_.reset_metrics();
                drive(after_, after_c_);
            }
        }
        B().driver_code = driver_ == PendulumCartDriver::Babble ? 1 : driver_ == PendulumCartDriver::Brain ? 2 : 0; B().babble_left = babble_left_;
        return sent;
    }

    // Step a brain owned elsewhere (see pendulum_cart_brain_registry).  nullptr = this run's own.  Call before configure().
    void use_brain(PendulumCartBrain* b) { ext_ = b; }
    void set_relearn(double gain) { opt_.relearn = gain; B().set_relearn(gain); }
    void set_reach_level(double deg) { opt_.reach_level = deg; B().set_reach_level(deg); }
    void set_reach_spike(double spreads) { opt_.reach_spike = spreads; B().set_reach_spike(spreads); }
    void set_reach_fresh(bool on) { opt_.reach_fresh = on; B().set_reach_fresh(on); }
    void set_explore(double scale) { opt_.explore = scale; B().set_explore(scale); }
    void set_rate_scale(double mult) { opt_.rate_mult = mult > 0.0 ? mult : 1.0; B().set_rate_scale(mult); }

    PendulumCartSession const& session() const { return ses_; }
    PendulumCartBrain const&   brain()   const { return ext_ ? *ext_ : brain_; }
    PendulumCartBrain&         brain_mut()     { return ext_ ? *ext_ : brain_; }
    PendulumCartDriver         driver()  const { return driver_; }
    int64_t babble_left() const { return babble_left_; }

private:
    PendulumCartBrain& B() { return ext_ ? *ext_ : brain_; }
    void told() { B().handled(); const PendulumCartObservation ob = ses_.rig().observe(); enc_seen_ = ob.encoder - enc_offset_; B().observe(ob.steps, enc_seen_, 0.0, false); }

    PendulumCartSession ses_; PendulumCartBrain brain_; PendulumCartBrain* ext_ = nullptr; PendulumCartRandom rnd_;
    PendulumCartBrainOptions opt_; uint64_t seed_ = 0; int hz_ = 50;
    PendulumCartDriver driver_ = PendulumCartDriver::Instrument, after_ = PendulumCartDriver::Brain;
    PendulumCartController after_c_ = PendulumCartController::Rest;
    int64_t babble_left_ = 0; bool place_after_ = false, hang_after_ = false, self_ = false;
    int dropout_left_ = 0; bool dropout_loses_ = false; int64_t enc_seen_ = 0, enc_offset_ = 0;
    bool over_ = false; double over_u_ = 0;
};

}  // namespace ogma::body
