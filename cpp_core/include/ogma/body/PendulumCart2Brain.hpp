// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart with two links: the stage D2 brain, and one life of it.  Header-only, no dependencies, so the headless
// bench (bench/pendulum_cart2_d2.cpp) and the Godot scene step the same code.
// Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md §12.3.
//
// The brain is the single rig's (PendulumCartBrain.hpp) with the one rule widened to two links:
//   model      one linear rule (§12.2): both links' (sin, cos), their last changes, the cart's acceleration over the
//              tick ahead and the tick behind and their products, the angle between the links (its sin and cos, the
//              changes times its cos, the squared changes times its sin), and the rule's own last error on each link.
//              Two outputs, the next change of each link's angle.  Learned by recursive least squares.
//   cart rule  next step-count change from the last change and the command.
//   error      for each link 1 - cos(angle) and the squared rate, and the cart's place on the rail, each over its scale.
//              The angle's and the cart's scales are plain numbers; the rate's is read from the brain's own rule (how
//              fast a small lean grows), as at stage P8.
//   selection  candidate command sequences rolled through the brain's own rules; the lowest summed error wins.
//
// It is given the tick length, the encoders' and the stepper's resolution, the rail's length and the drive's largest
// command.  It is never given the links' lengths or weights, gravity, friction, or the drive's limits.
#pragma once

#include <algorithm>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "ogma/body/PendulumCart2.hpp"
#include "ogma/body/PendulumCartBrain.hpp"
#include "ogma/body/PendulumCartReference.hpp"
#include "ogma/body/PendulumCart2Recall.hpp"
#include "ogma/body/SituationRule.hpp"

namespace ogma::body {

struct PendulumCart2BrainOptions {
    int    horizon = 16, block = 2, candidates = 400;
    bool   coupling = true;        // false: the rule is not given the angle between the links (the control of §12.2)
    bool   freeze = false;         // true: the rules stop learning once the brain has the cart
    double rate_mult = 1.0;        // multiplies the rate term's scale (the meta loop's handle, §11.20)
    double rate_given = 0.0;       // above 0: the rate term's scale, handed over (a control)
    // Search refinement (§12.3).  0 = off: one round of candidates, as on the single rig.  Above 0: that many further
    // rounds, each of candidates/4 sequences drawn around the best so far with half the last round's spread.
    int    refine = 0;
    // Where the rule's "acceleration over the tick" comes from (§12.3).
    //   false  differenced step counts, as on the single rig.  Two step-count changes differ by the MEAN of two ticks'
    //          accelerations, so a change of command shows half a tick late and half as large.
    //   true   the command the brain sent, and the cart rule is also given the command before it.
    bool   sent_accel = false;
    // The longer view (§12.4).  false = the plan's cost is the summed error over the look-ahead and nothing after it.
    // true: a second rule predicts, from a state, the brain's own summed error from there on (each later tick counted
    // `value_gamma` times the one before; after a fall the error at the fall is taken to go on).  It is learned from
    // what in fact followed each state, graded by its own error, and its prediction for the state the plan ends in is
    // added to the plan's cost.  Its inputs are the squares and products of the two leans, the two changes, and the
    // cart's place and change.
    bool   value = false;
    double value_gamma = 0.98, value_weight = 1.0, value_keep = 0.9995;
    // How much of the second rule's own uncertainty about a state is added to its prediction for that state (in its
    // own spreads; 0 = none).  A plan is then not drawn to states the rule has never seen followed.
    double value_doubt = 0.0;
    // What the second rule is taught on.
    //   0  what in fact followed each state, under whatever the brain was then doing
    //   1  the brain's own best plan from the state: the plan's summed error over the look-ahead plus the rule's own
    //      prediction for where the plan ends (each later tick counted value_gamma times the one before).  This is what
    //      would follow under the brain's best behaviour by its own rules, not under its behaviour so far.
    int    value_from = 0;
    // A memory of what was done (§12.5, PendulumCart2Recall.hpp).  false = none, and nothing of it is built.  true: a
    // situation EPM over the body's state; per situation, the commands that were followed by less error than usual; the
    // memory's proposal, rolled through the brain's own rule, is one more candidate for the look-ahead.
    bool   recall = false;
    double recall_mie = 0.3;       // the situation EPM's min_insertion_error (its resolution)
    double recall_gamma = 0.98;    // what follows a tick: each later tick counted this many times the one before
    double recall_keep = 0.9998;   // the per-situation rule's forgetting
    // How the memory's proposal meets the look-ahead.  0 = as one more candidate (above).  1 = an instrument: whenever
    // the memory has a proposal it is sent, whatever the look-ahead makes of it.
    int    recall_miss_sent = 0;
    // rate_filter (§13.2; off by default, and then nothing here is touched): the acting side reads an ESTIMATE of each
    //   link's angle and one-tick change in place of the encoder reading and its difference.  Each tick the brain's own
    //   prediction rule carries the estimate forward and the new reading corrects it, by gains from two variances: the
    //   reading's (the encoder's step, which the brain is given) and the prediction's (adapted so that the size of the
    //   corrections matches what the two variances say it should be).  The estimate is held inside the encoder's step
    //   around the reading, where the true angle is known to lie.  The prediction rule goes on learning from the
    //   readings themselves.
    int    rate_filter = 0;
    // imagine_noise (§13.2; off by default): an imagined attempt hands the rules readings as noisy as the brain's own
    //   prediction has found them, so a rule that pushes hard on every reading pays in imagination what it pays on the rig.
    int    imagine_noise = 0;
    int    recall_inherit = 0;     // 1: a new situation starts with its nearest neighbour's rule; 2: and a rule's constant follows its place (§13.2)  // §13.2: what a situation's rule leaves is measured against the command it would send (clamped)
    int    recall_use = 0;
    // Credit by the stretch (§12.6, PendulumCart2Recall.hpp).  0 = credit by the tick, as above.  1 = a situation's
    // rule starts as a plain fit to what the look-ahead did, the memory's proposal is then always sent there, and the
    // rules are adjusted by pairs of whole attempts.
    int    recall_credit = 0;
    // 2 = attempts in imagination (§12.7): the rules start the same way, the memory then drives there, and on every
    // tick the present situation's rule is adjusted by attempts rolled through the brain's own prediction rule, over
    // `recall_imagine_ticks` ticks, `recall_imagine_n` of them.
    double recall_stretch_gamma = 0.999, recall_step = 0.3;
    int    recall_imagine_ticks = 50, recall_imagine_n = 100;
    // Two corrections to the imagined attempts (§12.8), each off by default.
    //   recall_imagine_block: how often the imagined memory renews its command, in ticks.  0 = every `block` ticks, as
    //     the look-ahead's plans are built; 1 = every tick, which is how the memory in fact acts.
    //   recall_imagine_edge: an imagined attempt ends where the brain's experience ends.  Once an imagined link leans
    //     further than any lean the brain has ever read, the rule is not rolled further (it was never graded there) and
    //     the error of that tick is taken to go on for the ticks that remain, as it is when a real stretch ends.
    int    recall_imagine_block = 0;
    // The map's warning (§13.10, lever A; 0 = off, and nothing is counted).  Each imagined attempt is graded by its
    // summed imagined error plus recall_warn x (the share of entries into the situation it is in at imagined tick
    // recall_warn_tick that a fall followed within recall_warn_within ticks) x (the usual pose error at a fall, going on
    // for one more imagined attempt's length).  Below 0: the sign reversed, a control.
    // recall_warn_mode 1, a control: the situation is picked by the state's bits, not by nearness.
    // A neighbour to aim at (§13.7; lever A's second form; 0 = off).  The grade gains recall_aim x (how much lower the
    // warning of the best usual successor is than the usual successor's) x (the share of the distance to it still left
    // at imagined tick recall_warn_tick) x the same fall error as above.  recall_aim_mode 1, 2: controls (a successor
    // picked by the tick; the worst one).
    double recall_aim = 0.0; int recall_aim_mode = 0;
    double recall_warn = 0.0; int recall_warn_within = 50, recall_warn_tick = 16, recall_warn_mode = 0;
    bool   recall_imagine_edge = false;
    // The prediction rule's form (plan §13.7, E8a).  0 = the rule written for this rig: 25 chosen terms.  1 = a rule
    // nobody wrote (SituationRule.hpp): the readings as they come, one linear rule per situation of an EPM of its own.
    int    rule_kind = 0;
    int    still_gate = 0;            // 1: stillness is asked only as far as both links are up (plan §13.9, as stage P5 on one pole)
    double rule_mie = 0.3;
    // The imagined attempts of one tick spread over this many threads (0 or 1: none).  The attempts do not depend on
    // one another and their draws are made beforehand in the same order, so every number is the same as without.
    // For the scene; the bench already runs one seed per core.
    int    imagine_threads = 0;
    // An instrument (§12.8), nothing feeds back: every `imagine_probe`-th acting tick, keep what was imagined for the
    // ticks ahead and grade it, tick by tick, against what then happened.  0 = off.
    int    imagine_probe = 0;
    double recall_adjust = 1.0;    // the adjustment a used proposal is sent with, in spreads of what the situation's rule leaves unexplained
    // Starting again when the world has changed (§13.1).  The brain's prediction error, averaged over each
    // `surprise_window` seconds of acting, is compared with its own history of such averages.  `surprise_k` windows in
    // a row more than `surprise_z` of that history's spreads above its mean: the rule's certainty and the memory are
    // renewed (`surprise_renew`, as renew()) and the body is given `surprise_babble` seconds of random commands.
    // surprise_z 0 = off, and nothing here is computed.
    double surprise_z = 0.0, surprise_window = 60.0, surprise_babble = 60.0;
    int    surprise_k = 2, surprise_renew = 3, surprise_warm = 10;
    // A few models held side by side (§13.1; needs surprise_z > 0; the hand-chosen rule only).  Beside the rule that
    // drives (no forgetting) a challenger is fitted to the same readings and forgets with the window's time constant: it
    // is the brain's model of the recent world.  The window test is then on the challenger's error over the driving
    // rule's (in logs): when the challenger is better than its own history of that ratio says, the driving rule and its
    // memory are put on a shelf, the challenger drives with an empty memory, and the body gets the random commands.  A
    // shelved model is graded on every tick and takes over again, with its memory and no random commands, when it
    // predicts better than the driving one for surprise_k + 1 windows.  model_set = how many are kept, the driving one
    // included; 0 = off (the lever above then starts the one brain again).
    int    model_set = 0;
    // The shelf is asked first (off by default): on the window in which the challenger would be promoted, a shelved
    // model that predicted better than the driving one in that window is recalled in its place.  §13.1 measured three
    // of sixteen brains promoting a second challenger one window before the old model's recall was due.
    int    model_shelf_first = 0;
    // A small gain keeps the memory (0 = off): when the challenger is promoted with a window error above this share of
    // the driving rule's, the new model drives with the old memory and no random commands are owed.  §13.1 measured six
    // of sixteen brains under a rougher push taking a model a few per cent better and losing their memory with the old.
    double model_keep_memory = 0.0;
};

class PendulumCart2Brain {
public:
    static constexpr int MAXD = 25;

    PendulumCart2Brain() : PendulumCart2Brain(PendulumCart2Params{}, PendulumCart2BrainOptions{}, 0) {}
    PendulumCart2Brain(PendulumCart2Params const& p, PendulumCart2BrainOptions o, uint64_t seed)
        : o_(o), dt_(p.tick_dt), per_(2.0 * M_PI / p.encoder_counts), step_(p.step_length), travel_(p.travel), umax_(p.accel_max),
          cart_(o.sent_accel ? 4 : 3), rng_(1300 + seed) {
        d_ = o_.coupling ? 25 : 19;
        for (int i = 0; i < MAXD; ++i) for (int j = 0; j < MAXD; ++j) P_[i][j] = i == j ? 1e4 : 0.0;
        for (int i = 0; i < VD; ++i) for (int j = 0; j < VD; ++j) vP_[i][j] = i == j ? 1e4 : 0.0;
        if (o_.model_set > 0) { for (int i = 0; i < MAXD; ++i) chal_.P[i][i] = 1e4; chal_keep_ = 1.0 - p.tick_dt / std::max(p.tick_dt * 10, o_.surprise_window); }
        cart_.w[1] = 1.0;
        nb_ = std::max(1, (o_.horizon + o_.block - 1) / o_.block);
        best_.assign(nb_, 0.0);
        if (o_.rule_kind == 1) srule_ = std::make_shared<SituationRule>(4, 9, 2, o_.rule_mie);
        if (o_.recall) { recall_ = std::make_shared<PendulumCart2Recall>(o_.recall_mie, o_.recall_gamma, o_.recall_keep, umax_, seed); recall_->set_adjust_scale(o_.recall_adjust); recall_->set_miss_sent(o_.recall_miss_sent); recall_->set_inherit(o_.recall_inherit); recall_->set_warn(o_.recall_warn != 0.0 || o_.recall_aim != 0.0, o_.recall_warn_within); if (o_.recall_credit == 1) recall_->set_stretch_credit(o_.recall_stretch_gamma, o_.recall_step); if (o_.recall_credit == 2) recall_->set_imagine(o_.recall_step); }
    }

    // A new reading.  `sent` is the command sent for the tick that just ended.
    void observe(int64_t steps, int64_t enc1, int64_t enc2, double sent, bool learn) {
        double q1 = M_PI + enc1 * per_, q2 = q1 + enc2 * per_; const double x = steps * step_;
        const double f_acc_prev = acc_; const int f_have = have_; ++im_seed_;
        if (o_.rate_filter == 3) {
            // Level 3: the estimate stands where the encoder stands.  The angle the rest of this function takes as the
            // reading is the rule's own prediction of it, corrected by the reading with a gain from two variances and
            // held inside the encoder's step; the change, the rule's lesson, its residuals, the look-ahead, the imagined
            // attempts and the memory all follow from that angle, as they would from a finer encoder.
            const double z[2] = {q1, q2};
            if (have_ >= 1) { raw_[2] = z[0] - rz_[0]; raw_[3] = z[1] - rz_[1]; }
            rz_[0] = z[0]; rz_[1] = z[1];
            const double R[2] = {per_ * per_ / 12.0, 2.0 * per_ * per_ / 12.0}, half[2] = {0.5 * per_, per_};
            if (have_ >= 3 && n_ >= 50) {
                const double dxn = x - x_, accn = o_.sent_accel ? sent : (dxn - dx_) / (dt_ * dt_);
                double n1, n2; rule_out(q1_, q2_, c1_, c2_, accn, acc_, e1_, e2_, n1, n2);
                const double cm[2] = {std::max(-1.0, std::min(1.0, n1)), std::max(-1.0, std::min(1.0, n2))}, qp[2] = {q1_, q2_};
                double out[2];
                for (int j = 0; j < 2; ++j) {
                    const double pa = f3P_[j] + fqv_[j], S = pa + R[j], ka = pa / S, qm = qp[j] + cm[j], nu = z[j] - qm;
                    out[j] = std::max(z[j] - half[j], std::min(z[j] + half[j], qm + ka * nu));
                    f3P_[j] = (1.0 - ka) * pa;
                    fqv_[j] *= std::exp(0.01 * std::max(-1.0, std::min(4.0, nu * nu / S - 1.0)));
                    fqv_[j] = std::max(1e-4 * R[j], std::min(1e4 * R[j], fqv_[j]));
                    fnu_ += (nu * nu / S - fnu_) * 0.001; fgain_ += (ka - fgain_) * 0.001;
                }
                q1 = out[0]; q2 = out[1];
            } else { f3P_[0] = R[0]; f3P_[1] = R[1]; }
        }
        if (o_.rate_filter == 1 && f_have >= 1) { q1_ = raw_[0]; q2_ = raw_[1]; c1_ = raw_[2]; c2_ = raw_[3]; e1_ = raw_[4]; e2_ = raw_[5]; }
        if (have_ >= 1) {
            const double c1 = q1 - q1_, c2 = q2 - q2_, dx = x - x_;
            if (have_ >= 2) {
                const double acc = o_.sent_accel ? sent : (dx - dx_) / (dt_ * dt_);   // the tick that just ended
                if (have_ >= 3) {
                    double f[MAXD]; features(f, q1_, q2_, c1_, c2_, acc, acc_, e1_, e2_);
                    double p1 = predict(0, f), p2 = predict(1, f);
                    double rf[9]; if (srule_) { raw_features(rf, q1_, q2_, c1_, c2_, acc, acc_, e1_, e2_); double y[2]; srule_->predict(rf, y); p1 = y[0]; p2 = y[1]; }
                    e1_ = p1 - c1; e2_ = p2 - c2;
                    err_ms_ += (0.5 * (e1_ * e1_ + e2_ * e2_) - err_ms_) / std::min(n_ + 1.0, 500.0);
                    if (o_.model_set > 0 && !srule_) {
                        merr_.assign(2 + shelf_.size(), 0.0); merr_[0] = 0.5 * (e1_ * e1_ + e2_ * e2_);
                        auto err_of = [&](const double w[2][MAXD]) { double a = -c1, b = -c2; for (int i = 0; i < d_; ++i) { a += w[0][i] * f[i]; b += w[1][i] * f[i]; } return 0.5 * (a * a + b * b); };
                        merr_[1] = err_of(chal_.w);
                        for (size_t i = 0; i < shelf_.size(); ++i) merr_[2 + i] = err_of(shelf_[i].w);
                        if (learn) challenger_update(f, c1, c2);
                    }
                    if (learn) {
                        update(f, c1, c2);
                        if (srule_) { const double y[2] = {c1, c2}; srule_->learn(rf, y); }
                        double g[4] = {1.0, dx_, sent, acc_};
                        cart_.update(g, dx);
                        if (++own_wait_ >= 50 && n_ >= 50) { own_wait_ = 0; const double e = lean_efold_ticks(); if (e > 0) { const double w = std::acosh(M_E) / (e * dt_); own_w2_ = w * w; } }
                    }
                } else { e1_ = e2_ = 0; }
                acc_ = acc;
            }
            c1_ = c1; c2_ = c2; dx_ = dx;
        }
        q1_ = q1; q2_ = q2; x_ = x; if (have_ < 3) ++have_;
        if (o_.rate_filter == 1 || o_.rate_filter == 2) filter_step(f_have, f_acc_prev);
        edge1_ = std::max(edge1_, std::abs(std::remainder(q1, 2.0 * M_PI))); edge2_ = std::max(edge2_, std::abs(std::remainder(q2, 2.0 * M_PI)));
        if (recall_ && !recall_->frozen() && have_ >= 2) { double z[6]; state_now(z); recall_->spread_sample(z); }
        if (o_.value && o_.value_from == 0 && learn && have_ >= 2) {
            Step st; value_features(st.f, q1_, q2_, c1_, c2_, x_, dx_); st.cost = tick_error(q1_, q2_, c1_, c2_, x_);
            trail_.push_back(st);
            if (trail_.size() >= 400) settle(false, 200);       // a long stretch: learn its older half against the rule's own view of the rest
        }
    }
    // The stretch has ended.  fell: a link went down, and the error at the fall is taken to go on; otherwise (a hand
    // took the rig while it stood) what would have followed is the rule's own prediction.
    // An instrument (§12.4): a prediction of what follows HANDED OVER, z' P z over (lean 1, lean 2, rate 1, rate 2, cart
    // place, cart speed), in place of the learned one.  It is the true model's own; no brain has it.
    void set_value_oracle(const double P[6][6], double scale) { for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) oracle_[i][j] = scale * P[i][j]; oracle_on_ = true; }
    void ended(bool fell) { if (o_.value && o_.value_from == 0) settle(fell, 0); trail_.clear(); if (recall_) recall_->settle(fell, 0); }
    const PendulumCart2Recall* recall() const { return recall_.get(); }
    void set_yard(const double* K) { if (recall_) recall_->set_yard(K); }      // an instrument; a memory made anew later does not carry it
    // An instrument (§13.9): while set, the brain acts by the look-ahead alone and the memory sees nothing.
    void set_recall_pause(bool on) { recall_pause_ = on; }
    // An instrument (§12.5): what the memory records as done on this tick is a command HANDED OVER (the true model's
    // regulator), not the one sent.  It tests whether the memory's form can hold the links; no brain has it.
    void set_truth_z(double q1, double q2, double c1, double c2) { tz_on_ = true; tz_[0] = q1; tz_[1] = q2; tz_[2] = c1; tz_[3] = c2; }   // instrument: the memory's present situation from the rig's true state
    void set_teacher(double u) { teacher_on_ = true; teacher_u_ = u; if (recall_) recall_->set_plain(true); }
    double value_now() const { double f[VD]; value_features(f, q1_, q2_, c1_, c2_, x_, dx_); return value_of(f); }
    double value_error_rms() const { return std::sqrt(std::max(0.0, verr_ms_)); }   // recent, in units of summed error
    double value_mean() const { return vmean_; }                                    // recent mean of what in fact followed
    int rule_situations() const { return srule_ ? srule_->situations() : 0; }
    int64_t value_learned() const { return static_cast<int64_t>(vn_); }
    // A hand was on the rig: what the brain remembered of the last few ticks no longer describes it.
    void handled() { probe_flush(); pend_.clear(); have_ = 0; c1_ = c2_ = dx_ = acc_ = e1_ = e2_ = 0; std::fill(best_.begin(), best_.end(), 0.0); if (recall_) recall_->handled(); }

    double choose() {
        if (o_.imagine_probe <= 0) return choose_inner();
        probe_before();
        const double u = choose_inner();
        probe_after(u);
        return u;
    }
    // The imagined ticks ahead against what happened (§12.8), by how far ahead (row k: k + 1 ticks ahead).
    //   n: probes whose stretch was still going then.  ie, ie1: the imagined tick error (as built; with the memory's
    //   command renewed every tick).  re: the tick error that happened.  pe: the brain's rule replayed over the commands
    //   that were in fact sent.  dq*: mean size of the difference in each link's angle, imagined (i), imagined renewed
    //   every tick (j) and replayed (p), against what happened.  du: mean size of imagined command less sent command.
    //   ifell: imagined with a link past 45 degrees.  dn, die, difell: the same for probes whose stretch had ended.
    struct ProbeRow { double n = 0, ie = 0, ie1 = 0, re = 0, pe = 0, dq1i = 0, dq2i = 0, dq1j = 0, dq2j = 0, dq1p = 0, dq2p = 0, du = 0, ifell = 0, pfell = 0, dn = 0, die = 0, difell = 0; };
    std::vector<ProbeRow> const& probe_rows() const { return rows_; }

    double choose_inner() {
        if (recall_ && !recall_pause_ && o_.recall_credit == 2) { double u; if (choose_imagined(u)) return u; }
        const int K = std::max(4, o_.candidates);
        double best_cost = 1e300, c_sum = 0; std::vector<double> best_seq = best_, seq(nb_);
        for (int k = 0; k < K; ++k) {
            if (k == 0) seq = best_;                                           // what it meant to do a tick ago
            else if (k == 1) std::fill(seq.begin(), seq.end(), 0.0);
            else if (k < K / 2) { const double s = (k % 2 ? 0.1 : 0.4) * umax_; for (int b = 0; b < nb_; ++b) seq[b] = clamp(best_[b] + s * rng_.normal()); }
            else for (int b = 0; b < nb_; ++b) seq[b] = (2.0 * rng_.uniform() - 1.0) * umax_;
            const double c = roll(seq);
            if (c < best_cost) { best_cost = c; best_seq = seq; }
            c_sum += c;
        }
        double spread = 0.1 * umax_;
        for (int r = 0; r < o_.refine; ++r) {
            spread *= 0.5;
            const std::vector<double> centre = best_seq;
            for (int k = 0; k < K / 4; ++k) {
                for (int b = 0; b < nb_; ++b) seq[b] = clamp(centre[b] + spread * rng_.normal());
                const double c = roll(seq);
                if (c < best_cost) { best_cost = c; best_seq = seq; }
            }
        }
        bool used = false; double zn[6];
        if (recall_ && !recall_pause_ && have_ >= 3) {
            state_now(zn);
            if (o_.recall_credit != 2) recall_->observe(zn);      // (attempts in imagination: already observed this tick)
            if (propose(seq)) {
                const double c = roll(seq) + recall_->allowance();
                if (c < best_cost || o_.recall_use == 1 || o_.recall_credit == 1) { best_cost = c; best_seq = seq; used = true; }
            }
        }
        best_ = best_seq; last_cost_ = best_cost; cand_mean_ = c_sum / K;
        if (used) best_[0] = clamp(best_[0] + recall_->adjust());
        if (recall_ && !recall_pause_ && have_ >= 3) recall_->record(zn, teacher_on_ ? teacher_u_ : best_[0], tick_error(q1_, q2_, c1_, c2_, x_), tick_error(q1_, q2_, 0.0, 0.0, x_), used);
        roll(best_, &plan1_, &plan2_, &plan_tail_);
        if (o_.value && o_.value_from == 1 && !o_.freeze && have_ >= 3) {
            double f[VD]; value_features(f, q1_, q2_, c1_, c2_, x_, dx_);
            value_update(f, roll(best_, nullptr, nullptr, nullptr, true));
        }
        return best_[0];
    }

    // Ticks for a small lean of both links to grow e-fold with the cart at rest, by the rule's own weights (0 = none).
    double lean_efold_ticks() const {
        double q1 = 0.01, q2 = 0.01, c1 = 0, c2 = 0;
        for (int k = 1; k <= 500; ++k) {
            rule_out(q1, q2, c1, c2, 0.0, 0.0, 0.0, 0.0, c1, c2);
            const double before = std::max(std::abs(q1), std::abs(q2));
            q1 += c1; q2 += c2;
            const double now = std::max(std::abs(q1), std::abs(q2));
            if (now >= 0.01 * M_E) return (k - 1) + (0.01 * M_E - before) / std::max(1e-12, now - before);
        }
        return 0.0;
    }

    // ---- the brain to and from a file (§12.9) -----------------------------------------------------------------------------
    // Everything the brain has learned and every running number, so that a brain loaded from a file goes on exactly as
    // the saved one would have: the prediction rule and its certainty, the cart rule, the second rule, the furthest
    // leans read, the random generator, what it remembers of the last few ticks, and the memory (its situation EPM and
    // every situation's rule).  Not in the file: the options (they are the loading brain's own, and must be the ones the
    // file was made with where they size anything: the rule's inputs, whether there is a memory) and the probe of §12.8.
    bool save(std::string const& path) const {
        if (srule_) return false;                      // not yet written to a file
        using namespace pc2io;
        std::ofstream o(path, std::ios::binary); if (!o) return false;
        put(o, kFileMagic); put(o, d_); put(o, nb_); put(o, static_cast<int>(recall_ ? 1 : 0)); put(o, cart_.d);
        put(o, w_); put(o, P_); put(o, n_); put(o, cart_); put(o, rng_.s);
        put(o, have_); put(o, own_wait_);
        put(o, q1_); put(o, q2_); put(o, x_); put(o, c1_); put(o, c2_); put(o, dx_); put(o, acc_); put(o, e1_); put(o, e2_);
        put(o, err_ms_); put(o, own_w2_); put(o, last_cost_); put(o, cand_mean_);
        put_vec(o, best_);
        put(o, vw_); put(o, vP_); put(o, vn_); put(o, verr_ms_); put(o, vmean_); put(o, plan_tail_);
        put_vec(o, trail_); put_vec(o, pend_);
        put(o, im_cum_); put(o, im_pred_); put(o, im_real_); put(o, im_miss_); put(o, im_n_);
        put(o, edge1_); put(o, edge2_);
        if (recall_) recall_->save(o);
        return static_cast<bool>(o);
    }
    bool load(std::string const& path) {
        using namespace pc2io;
        std::ifstream in(path, std::ios::binary); if (!in) return false;
        uint64_t magic = 0; int d = 0, nb = 0, rc = 0, cd = 0;
        get(in, magic); get(in, d); get(in, nb); get(in, rc); get(in, cd);
        if (!in || magic != kFileMagic || d != d_ || nb != nb_ || rc != (recall_ ? 1 : 0) || cd != cart_.d) return false;
        get(in, w_); get(in, P_); get(in, n_); get(in, cart_); get(in, rng_.s);
        get(in, have_); get(in, own_wait_);
        get(in, q1_); get(in, q2_); get(in, x_); get(in, c1_); get(in, c2_); get(in, dx_); get(in, acc_); get(in, e1_); get(in, e2_);
        get(in, err_ms_); get(in, own_w2_); get(in, last_cost_); get(in, cand_mean_);
        if (!get_vec(in, best_) || static_cast<int>(best_.size()) != nb_) return false;
        get(in, vw_); get(in, vP_); get(in, vn_); get(in, verr_ms_); get(in, vmean_); get(in, plan_tail_);
        if (!get_vec(in, trail_) || !get_vec(in, pend_)) return false;
        get(in, im_cum_); get(in, im_pred_); get(in, im_real_); get(in, im_miss_); get(in, im_n_);
        get(in, edge1_); get(in, edge2_);
        if (!in) return false;
        if (recall_) {
            // a memory of its own: the loading brain may be a copy of another, and a copy shares its memory
            recall_ = std::make_shared<PendulumCart2Recall>(o_.recall_mie, o_.recall_gamma, o_.recall_keep, umax_, 0);
            recall_->set_adjust_scale(o_.recall_adjust); recall_->set_miss_sent(o_.recall_miss_sent); recall_->set_inherit(o_.recall_inherit);
            if (o_.recall_credit == 1) recall_->set_stretch_credit(o_.recall_stretch_gamma, o_.recall_step);
            if (o_.recall_credit == 2) recall_->set_imagine(o_.recall_step);
            recall_->set_warn(o_.recall_warn != 0.0 || o_.recall_aim != 0.0, o_.recall_warn_within);
            if (teacher_on_) recall_->set_plain(true);
            if (!recall_->load(in)) return false;
        }
        plan1_.clear(); plan2_.clear(); probes_.clear();
        return true;
    }

    // Probes of plan §13.1 (instruments, called after load): one learned part of an old brain is given back its newborn
    // state.  1: the prediction rule's certainty (its weights are kept; it learns again at a newborn's speed).  2: the
    // memory (vocabulary and every situation's rule).  3: both.
    void renew(int parts, uint64_t seed) {
        if (parts & 1) for (int i = 0; i < MAXD; ++i) for (int j = 0; j < MAXD; ++j) P_[i][j] = i == j ? 1e4 : 0.0;
        // 4: the rule's weights too, and its reading of its own fall rate (7 = a newborn not given its random commands).
        if (parts & 4) { for (auto& r : w_) for (double& v : r) v = 0.0; n_ = 0; err_ms_ = 0; own_w2_ = 0; own_wait_ = 0; for (double& v : best_) v = 0.0; }
        if ((parts & 8) && recall_) { recall_->clear_rules(); plan1_.clear(); plan2_.clear(); }   // 8: the memory's rules only; its vocabulary is kept
        if ((parts & 2) && recall_) {
            recall_ = std::make_shared<PendulumCart2Recall>(o_.recall_mie, o_.recall_gamma, o_.recall_keep, umax_, seed);
            recall_->set_adjust_scale(o_.recall_adjust); recall_->set_miss_sent(o_.recall_miss_sent); recall_->set_inherit(o_.recall_inherit);
            if (o_.recall_credit == 1) recall_->set_stretch_credit(o_.recall_stretch_gamma, o_.recall_step);
            if (o_.recall_credit == 2) recall_->set_imagine(o_.recall_step);
            recall_->set_warn(o_.recall_warn != 0.0 || o_.recall_aim != 0.0, o_.recall_warn_within);
            if (teacher_on_) recall_->set_plain(true);
            plan1_.clear(); plan2_.clear(); probes_.clear();
        }
    }

    // ---- read by the run, the scene and the inspector; nothing here feeds back -----------------------------------------
    double theta1() const { return q1_; }
    double theta2() const { return q2_; }
    double x() const { return x_; }
    double v() const { return dx_ / dt_; }
    int64_t learned() const { return static_cast<int64_t>(n_); }
    int    dim() const { return d_; }
    double weight(int out, int i) const { return w_[out][i]; }
    double error_rms() const { return std::sqrt(std::max(0.0, err_ms_)); }      // of the next change, radians, recent
    double last_error2() const { return 0.5 * (e1_ * e1_ + e2_ * e2_); }
    // The model set: the last tick's squared error of the driving rule, the challenger, and each shelved model.
    std::vector<double> const& model_errors() const { return merr_; }
    int shelved() const { return static_cast<int>(shelf_.size()); }
    void promote_challenger(uint64_t seed, bool keep_memory = false) {
        if (recall_) recall_->handled();
        Model old; std::memcpy(old.w, w_, sizeof w_); std::memcpy(old.P, P_, sizeof P_); old.n = n_; old.own_w2 = own_w2_; old.recall = recall_;
        shelf_.push_back(old); while (static_cast<int>(shelf_.size()) > std::max(0, o_.model_set - 1)) shelf_.erase(shelf_.begin());
        std::memcpy(w_, chal_.w, sizeof w_); std::memcpy(P_, chal_.P, sizeof P_); n_ = std::min(chal_.n, 1.0 / (1.0 - chal_keep_));
        if (keep_memory) return;                                                // (the shelved model and the driving one then share the memory)
        own_w2_ = 0; own_wait_ = 0; err_ms_ = 0; for (double& v : best_) v = 0.0;
        renew(2, seed);
    }
    void recall_model(int i) {
        if (i < 0 || i >= static_cast<int>(shelf_.size())) return;
        if (recall_) recall_->handled();
        Model now; std::memcpy(now.w, w_, sizeof w_); std::memcpy(now.P, P_, sizeof P_); now.n = n_; now.own_w2 = own_w2_; now.recall = recall_;
        Model const back = shelf_[i]; shelf_[i] = now;
        std::memcpy(w_, back.w, sizeof w_); std::memcpy(P_, back.P, sizeof P_); n_ = back.n; own_w2_ = back.own_w2; own_wait_ = 0; recall_ = back.recall;
        for (double& v : best_) v = 0.0; plan1_.clear(); plan2_.clear(); probes_.clear();
    }        // of the tick that just ended, radians squared
    double own_rate2() const { return own_w2_; }                                // (1/s)^2, 0 = not yet read
    double rate_scale() const { return scale_rate(); }
    void   set_rate_mult(double m) { o_.rate_mult = m > 0 ? m : 1.0; }
    double last_cost() const { return last_cost_; }
    double plan_tail() const { return plan_tail_; }                             // the part of the chosen plan's cost that is the prediction of what follows
    double candidate_mean() const { return cand_mean_; }
    int    horizon() const { return o_.horizon; }
    std::vector<double> const& plan_commands() const { return best_; }
    std::vector<double> const& plan_theta1() const { return plan1_; }
    std::vector<double> const& plan_theta2() const { return plan2_; }
    PendulumCart2BrainOptions const& options() const { return o_; }
    // Attempts in imagination, graded against what happened (§12.7): the summed error the brain imagined for the ticks
    // ahead, and the summed error those ticks then held.  Recent means, over stretches that lasted that long.
    double imagined_warn_mean() const { return im_warn_; }     // recent mean of the warning in the favoured attempt's grade (§13.10)
    double imagined_mean() const { return im_pred_; }
    double imagined_real_mean() const { return im_real_; }
    double imagined_miss_mean() const { return im_miss_; }
    // Plan 14.13 (read-only): the holder's own prospect from a state the links are not in.  start: both angles, both
    // changes a tick, the cart's place and its change a tick, the last command.  prospect_begin() once before a batch.
    bool prospect_begin() const { if (!recall_ || have_ < 3) return false; double z[6]; state_now(z); return recall_->imagine_begin(z); }
    double prospect(const double* start) const { return imagine(nullptr, nullptr, nullptr, 0, nullptr, start); }
    double tick_seconds() const { return dt_; }
    double act_c(int j) const { return o_.rate_filter == 2 ? fc_[j] : (j ? c2_ : c1_); }      // the change per tick the acting side reads
    double raw_c(int j) const { return (o_.rate_filter == 1 || o_.rate_filter == 3) ? raw_[2 + j] : (j ? c2_ : c1_); }   // the encoder's own one-tick change
    double filter_gain() const { return fgain_; }          // recent gain on the change, per unit of angle correction
    double filter_consistency() const { return fnu_; }     // recent mean of correction squared over its expected value (1 when the variances are right)
    double edge1() const { return edge1_; }
    double edge2() const { return edge2_; }      // mean size of the difference
    // Plan 14.9: the state as the brain reads it (lean, fold, their rates, the cart's place and rate), for another loop.
    void read(double* z) const { state_now(z); }
    // Plan 14.9: another loop had the cart.  The estimates were kept up; what was planned or imagined before is dropped.
    // A lever (§14.9), off unless called: what the swing does to two running sizes is not carried into the next hold.
    // parts 1: the rule's recent error (it sizes the noise of the imagined attempts); 2: the estimate's own variances.
    void swing_keep(int parts) { kept_parts_ = parts; kept_err_ = err_ms_; for (int j = 0; j < 2; ++j) { kept_qv_[j] = fqv_[j]; kept_P_[j] = f3P_[j]; } }
    void swing_restore() { if (kept_parts_ & 1) err_ms_ = kept_err_; if (kept_parts_ & 2) for (int j = 0; j < 2; ++j) { fqv_[j] = kept_qv_[j]; f3P_[j] = kept_P_[j]; } kept_parts_ = 0; }
    void resume() { probe_flush(); pend_.clear(); std::fill(best_.begin(), best_.end(), 0.0); if (recall_) recall_->handled(); }

private:
    double clamp(double u) const { return std::max(-umax_, std::min(umax_, u)); }
    // The body's state as the brain reads it: the lower link's lean, the fold between the links, their rates, the
    // cart's place and rate.  The fold is its own quantity so that it is not a small difference of two large ones.
    // The present situation.  rate_filter 2: the memory reads the estimate of the links' angles and changes while the
    // prediction rule and everything it feeds keep the readings they were fitted to.
    void state_now(double* z) const {
        if (tz_on_) state(z, tz_[0], tz_[1], tz_[2], tz_[3], x_, dx_);
        else if (o_.rate_filter == 2 && fok_) state(z, fq_[0], fq_[1], fc_[0], fc_[1], x_, dx_);
        else state(z, q1_, q2_, c1_, c2_, x_, dx_);
    }
    void state(double* z, double q1, double q2, double c1, double c2, double x, double dx) const {
        z[0] = std::remainder(q1, 2.0 * M_PI); z[1] = std::remainder(q2 - q1, 2.0 * M_PI);
        z[2] = c1 / dt_; z[3] = (c2 - c1) / dt_; z[4] = x; z[5] = dx / dt_;
    }
    // The memory's proposal as a plan: its command at the start of each block, from the state the brain's own rule
    // says the body will then be in.  false: the memory has nothing for the present state.
    bool propose(std::vector<double>& seq) const {
        double q1 = q1_, q2 = q2_, c1 = c1_, c2 = c2_, x = x_, dx = dx_, up = acc_, e1 = e1_, e2 = e2_, u = 0.0;
        for (int k = 0; k < o_.horizon; ++k) {
            if (k % o_.block == 0) {
                double z[6]; if (k == 0) state_now(z); else state(z, q1, q2, c1, c2, x, dx);
                double v; if (recall_->propose(z, v)) u = v; else if (k == 0) return false;
                seq[std::min(nb_ - 1, k / o_.block)] = u;
            }
            double g[4] = {1.0, dx, u, up}; const double ndx = cart_.n > 0 ? cart_.predict(g) : dx + u * dt_ * dt_;
            const double acc = o_.sent_accel ? u : (ndx - dx) / (dt_ * dt_);
            rule_out(q1, q2, c1, c2, acc, up, e1, e2, c1, c2);
            q1 += c1; q2 += c2; x += ndx; dx = ndx; up = acc; e1 = e2 = 0.0;
        }
        return true;
    }
    // Attempts in imagination (§12.7).  The memory drives from the present state through the brain's own rules for
    // recall_imagine_ticks ticks, the present situation's rule adjusted by d (nullptr: as it is); the summed error.
    struct Trace { std::vector<double> q1, q2, e, u; void clear() { q1.clear(); q2.clear(); e.clear(); u.clear(); } };
    double imagine(const double* d, std::vector<double>* seq = nullptr, Trace* tr = nullptr, int block = 0, double* warn_out = nullptr, const double* start = nullptr) const {
        int rhint = -1;
        const int warn_at = o_.recall_warn_tick > 0 ? std::min(o_.recall_warn_tick, o_.recall_imagine_ticks) : o_.recall_imagine_ticks;
        if (block <= 0) block = o_.recall_imagine_block > 0 ? o_.recall_imagine_block : o_.block;
        double q1 = q1_, q2 = q2_, c1 = c1_, c2 = c2_, x = x_, dx = dx_, up = acc_, e1 = e1_, e2 = e2_, u = 0.0, cost = 0.0; int hint = -1;
        if (start) { q1 = start[0]; q2 = start[1]; c1 = start[2]; c2 = start[3]; x = start[4]; dx = start[5]; up = start[6]; e1 = e2 = 0.0; }
        uint64_t ns = im_seed_;
        const double sr = scale_rate() * dt_ * dt_;
        for (int k = 0; k < o_.recall_imagine_ticks; ++k) {
            if (k % block == 0) {
                double z[6];
                if (k == 0 && !start) state_now(z);
                else if (o_.imagine_noise) {
                    // what the rules will read is not what the links do: each imagined reading of a change carries a
                    // draw of the brain's own prediction miss (the same draws for every attempt imagined on this tick)
                    auto nx = [&ns]() { ns += 0x9E3779B97F4A7C15ull; uint64_t y = ns; y = (y ^ (y >> 30)) * 0xBF58476D1CE4E5B9ull; y = (y ^ (y >> 27)) * 0x94D049BB133111EBull; y ^= y >> 31; return (y >> 11) * (1.0 / 9007199254740992.0); };
                    const double r = std::sqrt(-2.0 * std::log(std::max(1e-300, nx()))), th = 2.0 * M_PI * nx(), sd = std::sqrt(std::max(0.0, err_ms_));
                    state(z, q1, q2, c1 + sd * r * std::cos(th), c2 + sd * r * std::sin(th), x, dx);
                }
                else state(z, q1, q2, c1, c2, x, dx);
                u = recall_->imagine_propose(z, d, u, &hint);
                if (seq && k % o_.block == 0 && k / o_.block < nb_) (*seq)[k / o_.block] = u;
            }
            double g[4] = {1.0, dx, u, up}; const double ndx = cart_.n > 0 ? cart_.predict(g) : dx + u * dt_ * dt_;
            const double acc = o_.sent_accel ? u : (ndx - dx) / (dt_ * dt_);
            { double n1, n2; rule_out(q1, q2, c1, c2, acc, up, e1, e2, n1, n2, &rhint); c1 = std::max(-1.0, std::min(1.0, n1)); c2 = std::max(-1.0, std::min(1.0, n2)); }   // a link cannot turn a radian in a tick
            q1 += c1; q2 += c2; x += ndx; dx = ndx; up = acc; e1 = e2 = 0.0;
            const double r = x / travel_;
            const double e = (1.0 - std::cos(q1)) + (1.0 - std::cos(q2)) + still_w(q1, q2) * (c1 * c1 + c2 * c2) / sr + r * r * r * r / 0.2;
            cost += e;
            if (o_.recall_aim != 0.0 && k + 1 == warn_at) {
                double z[6]; state(z, q1, q2, c1, c2, x, dx);
                const double w = o_.recall_aim * recall_->aim_cost(z) * recall_->warn_pose() * o_.recall_imagine_ticks;
                cost += w; if (warn_out) *warn_out = w;
            }
            if (o_.recall_warn != 0.0 && k + 1 == warn_at) {
                double z[6]; state(z, q1, q2, c1, c2, x, dx); int wh = hint;
                const double w = o_.recall_warn * recall_->warn_of(z, &wh, o_.recall_warn_mode) * recall_->warn_pose() * o_.recall_imagine_ticks;
                cost += w; if (warn_out) *warn_out = w;
            }
            if (tr) { tr->q1.push_back(q1); tr->q2.push_back(q2); tr->e.push_back(e); tr->u.push_back(u); }
            if (o_.recall_imagine_edge && (std::abs(std::remainder(q1, 2.0 * M_PI)) > edge1_ || std::abs(std::remainder(q2, 2.0 * M_PI)) > edge2_)) {
                const int left = o_.recall_imagine_ticks - 1 - k;
                cost += e * left;
                if (tr) for (int j = 0; j < left; ++j) { tr->q1.push_back(q1); tr->q2.push_back(q2); tr->e.push_back(e); tr->u.push_back(u); }
                break;
            }
        }
        return cost;
    }
    // ---- the probe of the imagined ticks (§12.8; an instrument) ---------------------------------------------------------
    struct Probe { double s[9]; Trace im, im1; std::vector<double> rq1, rq2, re, ru; };
    static bool past45(double q1, double q2) { return std::abs(std::remainder(q1, 2.0 * M_PI)) > M_PI / 4 || std::abs(std::remainder(q2, 2.0 * M_PI)) > M_PI / 4; }
    // The brain's rule over commands that were sent, from a remembered state.
    void replay(const double* s0, const std::vector<double>& us, int L, Trace& tr) const {
        double q1 = s0[0], q2 = s0[1], c1 = s0[2], c2 = s0[3], x = s0[4], dx = s0[5], up = s0[6], e1 = s0[7], e2 = s0[8];
        const double sr = scale_rate() * dt_ * dt_; int rhint = -1;
        for (int k = 0; k < L; ++k) {
            const double u = us[k];
            double g[4] = {1.0, dx, u, up}; const double ndx = cart_.n > 0 ? cart_.predict(g) : dx + u * dt_ * dt_;
            const double acc = o_.sent_accel ? u : (ndx - dx) / (dt_ * dt_);
            { double n1, n2; rule_out(q1, q2, c1, c2, acc, up, e1, e2, n1, n2, &rhint); c1 = std::max(-1.0, std::min(1.0, n1)); c2 = std::max(-1.0, std::min(1.0, n2)); }
            q1 += c1; q2 += c2; x += ndx; dx = ndx; up = acc; e1 = e2 = 0.0;
            const double r = x / travel_;
            tr.q1.push_back(q1); tr.q2.push_back(q2); tr.u.push_back(u);
            tr.e.push_back((1.0 - std::cos(q1)) + (1.0 - std::cos(q2)) + (c1 * c1 + c2 * c2) / sr + r * r * r * r / 0.2);
        }
    }
    void probe_close(Probe const& p) {
        const int H = o_.recall_imagine_ticks, L = static_cast<int>(p.rq1.size());
        if (static_cast<int>(rows_.size()) < H) rows_.resize(H);
        Trace rp; replay(p.s, p.ru, std::min<int>(L, static_cast<int>(p.ru.size())), rp);
        for (int k = 0; k < H; ++k) {
            ProbeRow& r = rows_[k];
            if (k < L && k < static_cast<int>(rp.e.size())) {
                r.n += 1; r.ie += p.im.e[k]; r.ie1 += p.im1.e[k]; r.re += p.re[k]; r.pe += rp.e[k];
                r.dq1i += std::abs(p.im.q1[k] - p.rq1[k]); r.dq2i += std::abs(p.im.q2[k] - p.rq2[k]);
                r.dq1j += std::abs(p.im1.q1[k] - p.rq1[k]); r.dq2j += std::abs(p.im1.q2[k] - p.rq2[k]);
                r.dq1p += std::abs(rp.q1[k] - p.rq1[k]); r.dq2p += std::abs(rp.q2[k] - p.rq2[k]);
                r.du += std::abs(p.im.u[k] - p.ru[k]); r.ifell += past45(p.im.q1[k], p.im.q2[k]); r.pfell += past45(rp.q1[k], rp.q2[k]);
            } else { r.dn += 1; r.die += p.im.e[k]; r.difell += past45(p.im.q1[k], p.im.q2[k]); }
        }
    }
    void probe_flush() { for (auto const& p : probes_) probe_close(p); probes_.clear(); }
    void probe_before() {
        probe_ok_ = false; probe_due_ = false;
        if (have_ < 3) return;
        const double e = tick_error(q1_, q2_, c1_, c2_, x_);
        for (auto& p : probes_) { p.rq1.push_back(q1_); p.rq2.push_back(q2_); p.re.push_back(e); }
        while (!probes_.empty() && static_cast<int>(probes_.front().rq1.size()) >= o_.recall_imagine_ticks) { probe_close(probes_.front()); probes_.erase(probes_.begin()); }
        probe_due_ = (++probe_tick_ % o_.imagine_probe) == 0;
    }
    void probe_after(double u) {
        for (auto& p : probes_) if (static_cast<int>(p.ru.size()) < o_.recall_imagine_ticks) p.ru.push_back(u);
        if (!probe_ok_) return;
        Probe p; const double s0[9] = {q1_, q2_, c1_, c2_, x_, dx_, acc_, e1_, e2_}; std::copy(s0, s0 + 9, p.s);
        p.im = probe_im_; p.im1 = probe_im1_; p.ru.push_back(u);
        probes_.push_back(std::move(p));
    }
    // One tick of it.  false: the memory has no rule for the present situation, and the look-ahead drives.
    bool choose_imagined(double& out) {
        if (have_ < 3) return false;
        double zn[6]; state_now(zn);
        recall_->observe(zn);
        const double err_now = tick_error(q1_, q2_, c1_, c2_, x_);
        // what was imagined a while ago against what then happened
        im_cum_ += err_now;
        for (auto& p : pend_) --p.left;
        while (!pend_.empty() && pend_.front().left == 0) {
            const double real = im_cum_ - pend_.front().cum, pred = pend_.front().pred; pend_.erase(pend_.begin());
            const double a = 1.0 / std::min<double>(++im_n_, 5000.0);
            im_pred_ += a * (pred - im_pred_); im_real_ += a * (real - im_real_); im_miss_ += a * (std::abs(pred - real) - im_miss_);
        }
        if (!recall_->imagine_begin(zn)) { pend_.clear(); return false; }
        if (o_.recall_aim != 0.0) recall_->aim_begin(zn, o_.recall_aim_mode);
        constexpr int F = PendulumCart2Recall::F;
        const int P = std::max(1, o_.recall_imagine_n / 2);
        im_d_.resize(static_cast<size_t>(P) * F); im_c_.resize(2 * static_cast<size_t>(P));
        const double c0 = imagine(nullptr);
        double mean = c0, lo = c0;
        for (int p = 0; p < P; ++p) recall_->imagine_draw(&im_d_[static_cast<size_t>(p) * F]);
        auto pair = [this](int p) {
            const double* d = &im_d_[static_cast<size_t>(p) * F]; double m[F];
            for (int i = 0; i < F; ++i) m[i] = -d[i];
            im_c_[2 * p] = imagine(d); im_c_[2 * p + 1] = imagine(m);
        };
        if (o_.imagine_threads > 1) { if (!pool_) pool_ = std::make_shared<Pool>(o_.imagine_threads - 1); pool_->run(P, pair); }
        else for (int p = 0; p < P; ++p) pair(p);
        for (int p = 0; p < P; ++p) { const double a = im_c_[2 * p], b = im_c_[2 * p + 1]; mean += a + b; lo = std::min(lo, std::min(a, b)); }
        mean /= 2 * P + 1;
        double var = (c0 - mean) * (c0 - mean); for (double c : im_c_) var += (c - mean) * (c - mean);
        const double sd = std::sqrt(var / (2 * P + 1));
        double fav[F] = {}, wsum = 0.0;
        if (sd > 1e-12 * std::max(1.0, mean)) {
            wsum = std::exp(-(c0 - lo) / sd);
            for (int p = 0; p < P; ++p) {
                const double wa = std::exp(-(im_c_[2 * p] - lo) / sd), wb = std::exp(-(im_c_[2 * p + 1] - lo) / sd);
                const double* d = &im_d_[static_cast<size_t>(p) * F];
                for (int i = 0; i < F; ++i) fav[i] += (wa - wb) * d[i];
                wsum += wa + wb;
            }
            for (int i = 0; i < F; ++i) fav[i] /= wsum;
        }
        std::vector<double> seq(nb_, 0.0);
        double wf = 0.0; const double cf = imagine(fav, &seq, nullptr, 0, &wf);
        if (o_.recall_warn != 0.0 || o_.recall_aim != 0.0) im_warn_ += (wf - im_warn_) / std::min<double>(im_n_ + 1.0, 5000.0);
        if (probe_due_) { probe_im_.clear(); probe_im1_.clear(); imagine(fav, nullptr, &probe_im_); imagine(fav, nullptr, &probe_im1_, 1); probe_ok_ = true; }
        if (recall_->yard_on() && sd > 0) {                    // an instrument: nothing here feeds back
            double ds[F], dt[F]; recall_->yard_dir(ds); for (int i = 0; i < F; ++i) { dt[i] = 0.1 * ds[i]; }
            const double cs = imagine(dt), cfull = imagine(ds);
            recall_->yard_grade(cs < c0, cfull < c0, std::max(-10.0, std::min(10.0, (c0 - cfull) / sd)), std::max(-10.0, std::min(10.0, (c0 - cf) / sd)));
        }
        recall_->imagine_move(fav, sd > 0 ? (c0 - cf) / sd : 0.0);
        best_ = seq; last_cost_ = cf; cand_mean_ = mean;
        recall_->record(zn, best_[0], err_now, tick_error(q1_, q2_, 0.0, 0.0, x_), true);
        roll(best_, &plan1_, &plan2_, &plan_tail_);
        pend_.push_back({o_.recall_imagine_ticks, im_cum_, cf});
        out = best_[0];
        return true;
    }
    double scale_rate() const {
        if (o_.rate_given > 0) return o_.rate_given * o_.rate_mult;
        return own_w2_ > 0 ? 2.0 * own_w2_ * o_.rate_mult : 1e12;               // until the rule gives one, the rate is not asked for
    }
    void features(double* f, double q1, double q2, double c1, double c2, double a, double ap, double e1, double e2) const {
        int n = 0;
        const double s1 = std::sin(q1), k1 = std::cos(q1), s2 = std::sin(q2), k2 = std::cos(q2);
        f[n++] = 1.0; f[n++] = a; f[n++] = ap;
        f[n++] = s1; f[n++] = k1; f[n++] = c1; f[n++] = a * s1; f[n++] = a * k1; f[n++] = ap * s1; f[n++] = ap * k1;
        f[n++] = s2; f[n++] = k2; f[n++] = c2; f[n++] = a * s2; f[n++] = a * k2; f[n++] = ap * s2; f[n++] = ap * k2;
        if (o_.coupling) {
            const double sd = std::sin(q1 - q2), cd = std::cos(q1 - q2);
            f[n++] = sd; f[n++] = cd; f[n++] = c1 * cd; f[n++] = c2 * cd; f[n++] = 100.0 * c1 * c1 * sd; f[n++] = 100.0 * c2 * c2 * sd;
        }
        f[n++] = e1; f[n++] = e2;
    }
    // The readings as they come (rule_kind 1): pivot encoder, joint encoder, their last changes, the two commands, the
    // rule's own last errors.  Nothing chosen for this rig.
    static void raw_features(double* f, double q1, double q2, double c1, double c2, double a, double ap, double e1, double e2) {
        f[0] = 1.0; f[1] = std::remainder(q1, 2.0 * M_PI); f[2] = std::remainder(q2 - q1, 2.0 * M_PI); f[3] = c1; f[4] = c2 - c1; f[5] = a; f[6] = ap; f[7] = e1; f[8] = e2;
    }
    // The next change of each link's angle, by whichever rule the brain has.  (The outputs may alias c1, c2.)
    // The estimate of the links' angles and changes (rate_filter).  Called at the end of observe() with the members
    // holding the readings; it keeps those aside for the prediction rule's next lesson and leaves the estimate in
    // their place.  had: readings held before this one.  ap: the acceleration of the tick before the one that ended.
    void filter_step(int had, double ap) {
        const double rq1 = q1_, rq2 = q2_, rc1 = c1_, rc2 = c2_;
        raw_[0] = rq1; raw_[1] = rq2; raw_[2] = rc1; raw_[3] = rc2; raw_[4] = e1_; raw_[5] = e2_;
        const double R[2] = {per_ * per_ / 12.0, 2.0 * per_ * per_ / 12.0}, half[2] = {0.5 * per_, per_};
        const double zq[2] = {rq1, rq2}, zc[2] = {rc1, rc2};
        if (had < 3 || n_ < 50) {                      // no estimate yet, or no rule to carry it: the readings stand
            for (int j = 0; j < 2; ++j) { fq_[j] = zq[j]; fc_[j] = zc[j]; fP_[j][0] = R[j]; fP_[j][1] = 0.0; fP_[j][2] = 2.0 * R[j]; }
        } else {
            double n1, n2; rule_out(fq_[0], fq_[1], fc_[0], fc_[1], acc_, ap, 0.0, 0.0, n1, n2);
            const double cm[2] = {std::max(-1.0, std::min(1.0, n1)), std::max(-1.0, std::min(1.0, n2))};
            for (int j = 0; j < 2; ++j) {
                // carried forward: angle += change, change = the rule's; the rule's own variance is added to the change
                const double a = fP_[j][0], b = fP_[j][1], c = fP_[j][2];
                const double pa = a + 2.0 * b + c + fqv_[j], pb = b + c + fqv_[j], pc = c + fqv_[j];
                const double qm = fq_[j] + cm[j], nu = zq[j] - qm, S = pa + R[j], ka = pa / S, kb = pb / S;
                fq_[j] = qm + ka * nu; fc_[j] = cm[j] + kb * nu;
                fP_[j][0] = (1.0 - ka) * pa; fP_[j][1] = (1.0 - ka) * pb; fP_[j][2] = pc - kb * pb;
                // the prediction's variance follows the corrections: their mean square should be S
                fqv_[j] *= std::exp(0.01 * std::max(-1.0, std::min(4.0, nu * nu / S - 1.0)));
                fqv_[j] = std::max(1e-4 * R[j], std::min(1e4 * R[j], fqv_[j]));
                // the true angle lies within the encoder's step of the reading
                const double lo = zq[j] - half[j], hi = zq[j] + half[j];
                if (fq_[j] < lo) fq_[j] = lo; else if (fq_[j] > hi) fq_[j] = hi;
                fnu_ += (nu * nu / S - fnu_) * 0.001; fgain_ += (kb - fgain_) * 0.001;
            }
        }
        fok_ = true;
        if (o_.rate_filter == 1) { q1_ = fq_[0]; q2_ = fq_[1]; c1_ = fc_[0]; c2_ = fc_[1]; e1_ = e2_ = 0.0; }   // level 2: only the memory reads the estimate (state_now)
    }
    void rule_out(double q1, double q2, double c1, double c2, double a, double ap, double e1, double e2, double& n1, double& n2, int* hint = nullptr) const {
        if (srule_) { double rf[9], y[2]; raw_features(rf, q1, q2, c1, c2, a, ap, e1, e2); srule_->predict(rf, y, hint); n1 = y[0]; n2 = y[1]; return; }
        double f[MAXD]; features(f, q1, q2, c1, c2, a, ap, e1, e2);
        const double a1 = predict(0, f), a2 = predict(1, f); n1 = a1; n2 = a2;
    }
    // The challenger's fit: as update(), forgetting with the window's time constant.  Forgetting lets the certainty of
    // a direction no reading excites grow without bound, so each is held at a newborn's.
    void challenger_update(const double* f, double y1, double y2) {
        double Pf[MAXD] = {}, fPf = chal_keep_;
        for (int i = 0; i < d_; ++i) for (int j = 0; j < d_; ++j) Pf[i] += chal_.P[i][j] * f[j];
        for (int i = 0; i < d_; ++i) fPf += f[i] * Pf[i];
        double r1 = y1, r2 = y2; for (int i = 0; i < d_; ++i) { r1 -= chal_.w[0][i] * f[i]; r2 -= chal_.w[1][i] * f[i]; }
        for (int i = 0; i < d_; ++i) { const double g = Pf[i] / fPf; chal_.w[0][i] += g * r1; chal_.w[1][i] += g * r2; }
        for (int i = 0; i < d_; ++i) for (int j = 0; j < d_; ++j) chal_.P[i][j] = (chal_.P[i][j] - Pf[i] * Pf[j] / fPf) / chal_keep_;
        for (int i = 0; i < d_; ++i) if (chal_.P[i][i] > 1e4) { const double k = std::sqrt(1e4 / chal_.P[i][i]); for (int j = 0; j < d_; ++j) { chal_.P[i][j] *= k; chal_.P[j][i] *= k; } }
        chal_.n += 1;
    }
    double predict(int out, const double* f) const { double y = 0; for (int i = 0; i < d_; ++i) y += w_[out][i] * f[i]; return y; }
    void update(const double* f, double y1, double y2) {
        double Pf[MAXD] = {}, fPf = 1.0;
        for (int i = 0; i < d_; ++i) for (int j = 0; j < d_; ++j) Pf[i] += P_[i][j] * f[j];
        for (int i = 0; i < d_; ++i) fPf += f[i] * Pf[i];
        const double r1 = y1 - predict(0, f), r2 = y2 - predict(1, f);
        for (int i = 0; i < d_; ++i) { const double g = Pf[i] / fPf; w_[0][i] += g * r1; w_[1][i] += g * r2; }
        for (int i = 0; i < d_; ++i) for (int j = 0; j < d_; ++j) P_[i][j] -= Pf[i] * Pf[j] / fPf;
        n_ += 1;
    }
    static constexpr int VD = 22;
    struct Step { double f[VD]; double cost; };
    double tick_error(double q1, double q2, double c1, double c2, double x) const {
        const double r = x / travel_;
        return (1.0 - std::cos(q1)) + (1.0 - std::cos(q2)) + still_w(q1, q2) * (c1 * c1 + c2 * c2) / (scale_rate() * dt_ * dt_) + r * r * r * r / 0.2;
    }
    double still_w(double q1, double q2) const { return o_.still_gate ? 0.25 * (1.0 + std::cos(q1)) * (1.0 + std::cos(q2)) : 1.0; }
    void value_features(double* f, double q1, double q2, double c1, double c2, double x, double dx) const {
        const double z[6] = {std::sin(q1), std::sin(q2), c1 / dt_ / 5.0, c2 / dt_ / 5.0, x / travel_, dx / dt_};
        int n = 0; f[n++] = 1.0;
        for (int i = 0; i < 6; ++i) for (int j = i; j < 6; ++j) f[n++] = z[i] * z[j];
    }
    double value_of(const double* f) const { double y = 0; for (int i = 0; i < VD; ++i) y += vw_[i] * f[i]; return std::max(0.0, y); }
    void value_update(const double* f, double y) {
        const double keep = o_.value_keep;
        double Pf[VD] = {}, fPf = keep;
        for (int i = 0; i < VD; ++i) for (int j = 0; j < VD; ++j) Pf[i] += vP_[i][j] * f[j];
        for (int i = 0; i < VD; ++i) fPf += f[i] * Pf[i];
        double pred = 0; for (int i = 0; i < VD; ++i) pred += vw_[i] * f[i];
        const double e = y - pred;
        verr_ms_ += (e * e - verr_ms_) / std::min(vn_ + 1.0, 2000.0); vmean_ += (y - vmean_) / std::min(vn_ + 1.0, 2000.0);
        for (int i = 0; i < VD; ++i) vw_[i] += Pf[i] * e / fPf;
        for (int i = 0; i < VD; ++i) for (int j = 0; j < VD; ++j) vP_[i][j] = std::min(1e6, (vP_[i][j] - Pf[i] * Pf[j] / fPf) / keep);
        vn_ += 1;
    }
    // Learn from the trail: each state against the error that in fact followed it.  keep_last > 0: the newest
    // `keep_last` states stay on the trail, and what follows the others beyond them is the rule's own prediction.
    void settle(bool fell, size_t keep_last) {
        if (trail_.empty()) return;
        const size_t n = trail_.size() > keep_last ? trail_.size() - keep_last : 0;
        if (n == 0) return;
        const double g = o_.value_gamma;
        double G;
        size_t last = trail_.size() - 1;
        if (keep_last > 0) { G = 0; for (size_t t = trail_.size(); t-- > n;) { if (t == last) G = value_of(trail_[t].f); else G = trail_[t].cost + g * G; } }
        else if (fell) G = trail_[last].cost / (1.0 - g);
        else G = value_of(trail_[last].f);
        for (size_t t = n; t-- > 0;) {
            if (keep_last == 0 && t == last) { if (fell) value_update(trail_[t].f, G); continue; }
            G = trail_[t].cost + g * G;
            value_update(trail_[t].f, G);
        }
        trail_.erase(trail_.begin(), trail_.begin() + n);
    }
    double roll(std::vector<double> const& seq, std::vector<double>* out1 = nullptr, std::vector<double>* out2 = nullptr, double* tail = nullptr, bool plain = false) const {
        if (out1) out1->clear();
        if (out2) out2->clear();
        double q1 = q1_, q2 = q2_, c1 = c1_, c2 = c2_, x = x_, dx = dx_, up = acc_, e1 = e1_, e2 = e2_, cost = 0.0, disc = 1.0;
        const double gam = (o_.value && o_.value_from == 1) ? o_.value_gamma : 1.0;
        const double sr = scale_rate() * dt_ * dt_;
        for (int k = 0; k < o_.horizon; ++k) {
            const double u = seq[std::min(nb_ - 1, k / o_.block)];
            double g[4] = {1.0, dx, u, up}; const double ndx = cart_.n > 0 ? cart_.predict(g) : dx + u * dt_ * dt_;
            const double acc = o_.sent_accel ? u : (ndx - dx) / (dt_ * dt_);
            rule_out(q1, q2, c1, c2, acc, up, e1, e2, c1, c2);
            q1 += c1; q2 += c2; x += ndx; dx = ndx; up = acc; e1 = e2 = 0.0;
            const double r = x / travel_;
            cost += disc * ((1.0 - std::cos(q1)) + (1.0 - std::cos(q2)) + still_w(q1, q2) * (c1 * c1 + c2 * c2) / sr + r * r * r * r / 0.2); disc *= gam;
            if (out1) out1->push_back(q1);
            if (out2) out2->push_back(q2);
        }
        if (oracle_on_) {
            const double z[6] = {q1, q2, c1 / dt_, c2 / dt_, x, dx / dt_};
            double v = 0; for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) v += z[i] * oracle_[i][j] * z[j];
            cost += v; if (tail) *tail = v;
        } else if (o_.value && (vn_ >= 500 || o_.value_from == 1)) {
            double f[VD]; value_features(f, q1, q2, c1, c2, x, dx);
            double v = value_of(f);
            if (o_.value_doubt > 0 && !plain) {
                double fPf = 0; for (int i = 0; i < VD; ++i) { double r = 0; for (int j = 0; j < VD; ++j) r += vP_[i][j] * f[j]; fPf += f[i] * r; }
                v += o_.value_doubt * std::sqrt(std::max(0.0, fPf) * std::max(0.0, verr_ms_));
            }
            v *= o_.value_weight * disc;
            cost += v; if (tail) *tail = v;
        } else if (tail) *tail = 0.0;
        return cost;
    }

    static constexpr uint64_t kFileMagic = 0x3130324E42324350ull;      // "PC2BN201"
    PendulumCart2BrainOptions o_; double dt_, per_, step_, travel_, umax_;
    int d_ = 25; double w_[2][MAXD] = {}, P_[MAXD][MAXD]; double n_ = 0;
    struct Model { double w[2][MAXD] = {}, P[MAXD][MAXD] = {}; double n = 0, own_w2 = 0; std::shared_ptr<PendulumCart2Recall> recall; };
    Model chal_; std::vector<Model> shelf_; std::vector<double> merr_; double chal_keep_ = 1.0;
    std::shared_ptr<SituationRule> srule_;        // rule_kind 1 (not yet in a brain file)
    PendulumCartRls cart_; PendulumCartRng rng_;
    int have_ = 0, nb_ = 1, own_wait_ = 0;
    double q1_ = M_PI, q2_ = M_PI, x_ = 0, c1_ = 0, c2_ = 0, dx_ = 0, acc_ = 0, e1_ = 0, e2_ = 0;
    double raw_[6] = {M_PI, M_PI, 0, 0, 0, 0}, fq_[2] = {M_PI, M_PI}, fc_[2] = {0, 0}, fP_[2][3] = {{0, 0, 0}, {0, 0, 0}}, fqv_[2] = {1e-8, 1e-8}, fnu_ = 1.0, fgain_ = 0.0, rz_[2] = {M_PI, M_PI}, f3P_[2] = {0, 0}; bool fok_ = false; uint64_t im_seed_ = 0;   // rate_filter
    double err_ms_ = 0, own_w2_ = 0, last_cost_ = 0, cand_mean_ = 0;
    int kept_parts_ = 0; double kept_err_ = 0, kept_qv_[2] = {0, 0}, kept_P_[2] = {0, 0};
    std::vector<double> best_, plan1_, plan2_;
    double vw_[VD] = {}, vP_[VD][VD], vn_ = 0, verr_ms_ = 0, vmean_ = 0, plan_tail_ = 0;
    std::vector<Step> trail_;
    double oracle_[6][6] = {}; bool oracle_on_ = false;
    struct Pend { int left; double cum, pred; };
    std::vector<Pend> pend_; std::vector<double> im_d_, im_c_; double im_cum_ = 0, im_pred_ = 0, im_real_ = 0, im_miss_ = 0, im_warn_ = 0; int64_t im_n_ = 0;
    // A few threads kept waiting for the imagined attempts of a tick (imagine_threads).  run() returns when every item
    // is done; the calling thread works too.
    class Pool {
    public:
        explicit Pool(int n) { for (int i = 0; i < n; ++i) th_.emplace_back([this] { work(); }); }
        ~Pool() { { std::lock_guard<std::mutex> l(m_); stop_ = true; ++gen_; } cv_.notify_all(); for (auto& t : th_) t.join(); }
        void run(int n, std::function<void(int)> const& f) {
            uint64_t g;
            { std::lock_guard<std::mutex> l(m_); f_ = &f; n_ = n; next_ = 0; left_ = n; g = ++gen_; }
            cv_.notify_all();
            take(g);
            std::unique_lock<std::mutex> l(m_); done_.wait(l, [this] { return left_ == 0; });
        }
    private:
        // Items are claimed under the lock and only for the run they were woken for, so a thread that wakes late
        // cannot take an item of the next run twice.
        void take(uint64_t g) {
            for (;;) {
                int i; const std::function<void(int)>* f;
                { std::lock_guard<std::mutex> l(m_); if (gen_ != g || next_ >= n_) return; i = next_++; f = f_; }
                (*f)(i);
                { std::lock_guard<std::mutex> l(m_); if (--left_ == 0) done_.notify_all(); }
            }
        }
        void work() {
            uint64_t seen = 0;
            for (;;) {
                { std::unique_lock<std::mutex> l(m_); cv_.wait(l, [&] { return gen_ != seen; }); seen = gen_; if (stop_) return; }
                take(seen);
            }
        }
        std::vector<std::thread> th_; std::mutex m_; std::condition_variable cv_, done_;
        const std::function<void(int)>* f_ = nullptr; int n_ = 0, left_ = 0, next_ = 0; uint64_t gen_ = 0; bool stop_ = false;
    };
    std::shared_ptr<Pool> pool_;
    double edge1_ = 0, edge2_ = 0;                  // the furthest lean of each link the brain has read
    std::vector<Probe> probes_; std::vector<ProbeRow> rows_; Trace probe_im_, probe_im1_; bool probe_due_ = false, probe_ok_ = false; int64_t probe_tick_ = 0;
    std::shared_ptr<PendulumCart2Recall> recall_; bool teacher_on_ = false, recall_pause_ = false, tz_on_ = false; double teacher_u_ = 0, tz_[4] = {0, 0, 0, 0};
};

// ----------------------------------------------------------------------------------------------------------------------
// One life on the two-link rig.  A hand places the links near upright (a named scaffold) at the start and again after
// every fall; the brain is told only that it was handled.  Who drives:
//   Rest              no command
//   OneLink           the single rig's regulator on the lower link, blind to the upper (true state; an instrument)
//   Reference         the two-link regulator on the true state (an instrument: the ceiling)
//   ReferenceEncoder  the same on the encoders and step count, rates by differencing one tick
//   Babble            random commands (what stage D1's rule is taught on)
//   Brain             random commands for `babble_ticks`, then the brain
//   ModelSearch       the brain's own selection and error, rolled through the TRUE model from the TRUE state (an
//                     instrument: it separates what the look-ahead and the error can do from what the learned rule adds)
// The brain watches and learns its rules on every tick whoever drives.
// ----------------------------------------------------------------------------------------------------------------------
enum class PendulumCart2Driver { Rest, OneLink, Reference, ReferenceEncoder, Babble, Brain, ModelSearch };

inline PendulumCart2Driver driver2_from_name(std::string const& n) {
    if (n == "one_link") return PendulumCart2Driver::OneLink;
    if (n == "reference") return PendulumCart2Driver::Reference;
    if (n == "reference_encoder") return PendulumCart2Driver::ReferenceEncoder;
    if (n == "babble") return PendulumCart2Driver::Babble;
    if (n == "brain") return PendulumCart2Driver::Brain;
    if (n == "model_search") return PendulumCart2Driver::ModelSearch;
    return PendulumCart2Driver::Rest;
}

class PendulumCart2Session {
public:
    void configure(PendulumCart2Params const& p, PendulumCart2Driver d, uint64_t seed, PendulumCart2BrainOptions o = {},
                   int babble_ticks = 3000, double start_deg = 2.0, double cap_seconds = 60.0) {
        p_ = p; d_ = d; o_ = o; babble_left_ = d == PendulumCart2Driver::Brain ? babble_ticks : 0;
        start_ = start_deg * M_PI / 180.0; cap_ = static_cast<int64_t>(cap_seconds / p.tick_dt);
        rig_ = PendulumCart2(p); rig_.seed_disturbance(77 + seed);
        ref_ = PendulumCart2Reference(p);
        PendulumCartParams p1; p1.pole_length = p.length1; p1.tick_dt = p.tick_dt; p1.substeps = p.substeps;
        one_ = PendulumCartReference(p1);
        brain_ = PendulumCart2Brain(p, o, seed);
        if (oracle_scale_ > 0) { double P[6][6]; for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) P[i][j] = ref_.cost_to_go(i, j); brain_.set_value_oracle(P, oracle_scale_); }
        rnd_ = PendulumCartRandom(700 + seed, p.accel_max); hand_ = PendulumCartRng(1000 + seed);
        ticks_ = 0; hash_ = 0xCBF29CE484222325ull; holds_.clear(); hang_.clear(); up_ticks_ = act_ticks_ = 0; sat_ticks_ = 0; su_ = 0; falls_ = 0;
        sur_sum_ = sur_mean_ = sur_var_ = sur_zlast_ = 0; sur_n_ = 0; sur_k_ = sur_run_ = 0; sur_at_.clear(); sur_back_.clear(); sur_share_.clear(); mod_sum_.clear(); mod_run_.clear(); mod_ratio_ = 0;
        place();
    }

    // The hand: both links within start_deg of upright and still, the cart at the centre.
    void place() {
        if (no_hand_) {                                   // §13.9: the links start hanging and no hand ever touches them
            if (ticks_ > 0) return;
            rig_.reset(M_PI, M_PI);
            age_ = 0; prev_ = rig_.observe(); brain_.handled(); brain_.observe(prev_.steps, prev_.encoder1, prev_.encoder2, 0.0, false);
            return;
        }
        rig_.reset((2.0 * hand_.uniform() - 1.0) * start_, (2.0 * hand_.uniform() - 1.0) * start_);
        one_.reset(); age_ = 0; prev_ = rig_.observe(); std::fill(ms_best_.begin(), ms_best_.end(), 0.0);
        brain_.handled();
        if (truth_z_ == 1) { const auto t = rig_.truth(); brain_.set_truth_z(t.theta1, t.theta2, 0.0, 0.0); }
        else if (truth_z_ > 1) coarse_z(true);
        brain_.observe(prev_.steps, prev_.encoder1, prev_.encoder2, 0.0, false);
    }
    void tap(double d_omega1, double d_omega2) { rig_.disturb(d_omega1, d_omega2); }
    // A brain from a file takes over (§12.9): it is told only that a hand was on the rig.  Call after configure() (with no
    // random commands asked for, or they come first).
    bool load_brain(std::string const& path) { if (!brain_.load(path)) return false; place(); return true; }
    void renew_brain(int parts, uint64_t seed) { brain_.renew(parts, seed); }
    // An instrument (§12.9): the brain is written to a file and a brain built anew is loaded from it, mid-life.  If the
    // file holds everything, the life goes on tick for tick as it would have.
    bool brain_through_file(std::string const& path) {
        if (!brain_.save(path)) return false;
        brain_ = PendulumCart2Brain(p_, o_, 987654321u);
        return brain_.load(path);
    }
    void set_value_oracle(double scale) { oracle_scale_ = scale; }
    void set_recall_teacher(bool on) { teacher_ = on; }
    // An instrument (plan §13.2): the reference regulator's gains, over the brain's six situation quantities and in
    // command ranges, handed to the memory as a yardstick.  Call after configure() and after a brain is loaded.
    void set_yard() {
        const double* K = ref_.gains(); const double a = p_.accel_max;
        const double k[6] = {-(K[0] + K[1]) / a, -K[1] / a, -(K[2] + K[3]) / a, -K[3] / a, -K[4] / a, -K[5] / a};
        brain_.set_yard(k);
    }
    const double* reference_gains() const { return ref_.gains(); }
    void set_no_hand(bool on) { no_hand_ = on; }                       // before configure()
    // §13.9, a late hand (a scaffold): after a fall the hand waits this many of the brain's own recent stretches before it
    // places the links, and the brain goes on reading and commanding.  0: the hand comes at once, as before.
    void set_late_hand(double stretches) { late_hand_ = stretches; }   // before configure()
    // An instrument (§13.9): what goes on learning while the hand waits.  Bit 0: the prediction rule.  Bit 1: the memory.
    void set_late_learn(int mask) { late_learn_ = mask; }
    // Plan 14.9 (phase 3 on two links), off unless called before configure().  The life: a held stretch runs from a
    // placing or a catch until a link passes 45 degrees; then the links swing, the brain acting by the look-ahead alone
    // and learning nothing (the protection of 13.9, an instrument), until the brain has read both links upright and slow
    // for catch_ticks (a catch: the held stretch starts again, with no hand) or wait_ticks have passed (the hand places
    // them, a scaffold).  wait_ticks < 0: the hand never comes.
    void set_phase3(int catch_ticks, int64_t wait_ticks) { p3_ = true; p3_catch_ = std::max(1, catch_ticks); p3_wait_ = wait_ticks; }
    void set_phase3_wait(int64_t wait_ticks) { p3_wait_ = wait_ticks; }
    void set_phase3_guard(int parts) { p3_guard_ = parts; }             // a lever, 0 = off: see PendulumCart2Brain::swing_keep
    // Another loop's command for the next tick: the brain does not choose and its rule does not learn from that tick.
    void drive_next(double u) { over_ = true; over_u_ = u; }
    // A hand lets the links hang (the knock of stage F3).  capped: the held stretch it ends is closed as unfallen.
    void hang() { if (p3_held_) { holds_.push_back({age_ * p_.tick_dt, ticks_ * p_.tick_dt, true}); p3_from_.push_back(p3_caught_); brain_.ended(false); }
        rig_.reset(M_PI, M_PI); prev_ = rig_.observe(); brain_.handled(); brain_.observe(prev_.steps, prev_.encoder1, prev_.encoder2, 0.0, false);
        if (p3_guard_ && p3_held_) brain_.swing_keep(p3_guard_);
        p3_held_ = false; swing_ = true; swing_left_ = p3_wait_; p3_up_ = 0; age_ = 0; p3_swing_age_ = 0; }
    // §14.10: a hand sets both links at rest at the angles given and lets go.  Inside the fall angle the release is a
    // held stretch to the brain (as a placed start is); outside it is a swing.  The stretch or swing in progress is closed.
    void release(double th1, double th2, double w1 = 0.0, double w2 = 0.0, double x = 0.0, double v = 0.0) {   // §14.14: with rates and the cart off its centre and moving
        if (p3_held_) { holds_.push_back({age_ * p_.tick_dt, ticks_ * p_.tick_dt, true}); p3_from_.push_back(p3_caught_); brain_.ended(false); if (p3_guard_) brain_.swing_keep(p3_guard_); }
        else p3_swings_.push_back({p3_swing_age_ * p_.tick_dt, ticks_ * p_.tick_dt, false});
        rig_.reset(th1, th2, w1, w2, x, v); prev_ = rig_.observe(); brain_.handled(); brain_.observe(prev_.steps, prev_.encoder1, prev_.encoder2, 0.0, false);
        if (std::fabs(th1) < kFall && std::fabs(th2) < kFall) { if (p3_guard_) brain_.swing_restore(); p3_held_ = true; p3_caught_ = false; swing_ = false; age_ = 0; }
        else { p3_held_ = false; swing_ = true; swing_left_ = p3_wait_; p3_up_ = 0; age_ = 0; p3_swing_age_ = 0; }
    }
    // §14.14: another loop hands the cart to the holder in a swing.  If the brain reads both links inside the fall angle
    // the swing ends there and a held stretch starts (the brain acts with its memory again), as it does at a catch.
    bool engage() {
        if (!p3_ || p3_held_) return false;
        double z[6]; brain_.read(z); if (!(std::abs(z[0]) < kFall && std::abs(std::remainder(z[0] + z[1], 2.0 * M_PI)) < kFall)) return false;
        p3_swings_.push_back({p3_swing_age_ * p_.tick_dt, ticks_ * p_.tick_dt, true}); p3_held_ = true; p3_caught_ = true; swing_ = false; age_ = 0; brain_.resume(); if (p3_guard_) brain_.swing_restore();
        return true; }
    bool reload_brain(std::string const& path) { return brain_.load(path); }
    bool save_brain(std::string const& path) const { return brain_.save(path); }   // §14.10: the brain as it was saved; the rig is not touched
    bool held() const { return p3_held_; }
    bool caught() const { return p3_caught_; }                           // the held stretch in progress began with a catch
    int64_t swing_age() const { return p3_swing_age_; }
    struct Swing { double seconds, ended_at; bool caught; };            // each swing: how long, and whether a catch ended it (else the hand)
    std::vector<Swing> const& swings() const { return p3_swings_; }
    std::vector<char> const& hold_from_catch() const { return p3_from_; }   // per finished held stretch: 1 if it began with a catch
    bool reads_up() const { double z[6]; brain_.read(z); return std::abs(z[0]) < kBand && std::abs(std::remainder(z[0] + z[1], 2.0 * M_PI)) < kBand && std::abs(z[2]) < 1.0 && std::abs(z[2] + z[3]) < 1.0; }
    double swing_share() const { return act_ticks_ > 0 ? static_cast<double>(swing_ticks_) / act_ticks_ : 0.0; }
    struct HangBin { double height = 0, top = -1; int64_t n = 0, up = 0, above = 0; };   // height: (cos th1 + cos th2) / 2, -1 hanging, +1 upright
    std::vector<HangBin> const& hang_bins() const { return hang_; }    // one per 10 s of acting
    void set_still_after_babble(bool on) { still_ = on; }              // an instrument: after the random motion the cart is held still, to grade the rule on falls with no command                // before configure(); an instrument (§12.5)     // before configure(); an instrument

    bool babbling() const { return d_ == PendulumCart2Driver::Babble || babble_left_ > 0; }
    bool acting() const { return !babbling(); }

    double tick() {
        const auto s = rig_.truth(); const double per = 2.0 * M_PI / p_.encoder_counts;
        double u = 0.0;
        if (babbling()) u = rnd_.next();
        else switch (d_) {
            case PendulumCart2Driver::OneLink:   u = one_.command(s.theta1, s.omega1, s.x, s.v); break;
            case PendulumCart2Driver::Reference: u = ref_.command(s.theta1, s.theta2, s.omega1, s.omega2, s.x, s.v); break;
            case PendulumCart2Driver::ReferenceEncoder: {
                const auto ob = rig_.observe();
                const double w1 = (ob.encoder1 - prev_.encoder1) * per / p_.tick_dt, w2 = w1 + (ob.encoder2 - prev_.encoder2) * per / p_.tick_dt;
                u = ref_.command(wrap_pi(M_PI + ob.encoder1 * per), wrap_pi(M_PI + (ob.encoder1 + ob.encoder2) * per), w1, w2,
                                 ob.steps * p_.step_length, (ob.steps - prev_.steps) * p_.step_length / p_.tick_dt);
                break; }
            case PendulumCart2Driver::Brain: {
                if (late_hand_ > 0) brain_.set_recall_pause(swing_ && !(late_learn_ & 2));
                if (teacher_) {
                    const auto ob = rig_.observe();
                    const double w1 = (ob.encoder1 - prev_.encoder1) * per / p_.tick_dt, w2 = w1 + (ob.encoder2 - prev_.encoder2) * per / p_.tick_dt;
                    brain_.set_teacher(std::clamp(ref_.command(wrap_pi(M_PI + ob.encoder1 * per), wrap_pi(M_PI + (ob.encoder1 + ob.encoder2) * per), w1, w2,
                                                               ob.steps * p_.step_length, (ob.steps - prev_.steps) * p_.step_length / p_.tick_dt), -p_.accel_max, p_.accel_max));
                }
                {   // instrument: the acting side's rate and the encoder's one-tick rate, each against the true rate
                    const double t1 = s.omega1 * p_.tick_dt, t2 = s.omega2 * p_.tick_dt;
                    const double m1 = std::remainder(s.theta1 - ptru_[0], 2.0 * M_PI), m2 = std::remainder(s.theta2 - ptru_[1], 2.0 * M_PI);   // the true change over the tick
                    ptru_[0] = s.theta1; ptru_[1] = s.theta2;
                    const double d[8] = {brain_.act_c(0) - t1, brain_.act_c(1) - t2, brain_.raw_c(0) - t1, brain_.raw_c(1) - t2,
                                         brain_.act_c(0) - m1, brain_.act_c(1) - m2, brain_.raw_c(0) - m1, brain_.raw_c(1) - m2};
                    if (age_ >= 5) { for (int k = 0; k < 8; ++k) rerr_[k] += d[k] * d[k]; ++rerr_n_; }
                }
                if (p3_) brain_.set_recall_pause(swing_);
                if (over_) { u = over_u_; p3_muted_ = true; }
                else { if (p3_muted_) { brain_.resume(); p3_muted_ = false; } u = still_ ? 0.0 : brain_.choose(); }
                break; }
            case PendulumCart2Driver::ModelSearch: u = model_search(); break;
            default: break;
        }
        u = std::clamp(u, -p_.accel_max, p_.accel_max);
        prev_ = rig_.observe();
        rig_.step(u);
        const auto ob = rig_.observe();
        const bool learn = (babbling() || !o_.freeze) && !(swing_ && !(late_learn_ & 1)) && !(p3_ && (swing_ || over_));
        over_ = false;
        if (truth_z_ == 1) { const auto t = rig_.truth(); brain_.set_truth_z(t.theta1, t.theta2, std::remainder(t.theta1 - s.theta1, 2.0 * M_PI), std::remainder(t.theta2 - s.theta2, 2.0 * M_PI)); }
        else if (truth_z_ > 1) coarse_z(false);
        brain_.observe(ob.steps, ob.encoder1, ob.encoder2, u, learn);
        hash_ = fnv(fnv(fnv(hash_, ob.steps), ob.encoder1), ob.encoder2);
        ++ticks_; ++age_; last_u_ = u;

        const double l1 = std::abs(wrap_pi(rig_.truth().theta1)), l2 = std::abs(wrap_pi(rig_.truth().theta2));
        const bool was_babbling = babbling();
        if (babble_left_ > 0) --babble_left_;
        if (p3_) {
            ++act_ticks_; su_ += u * u; if (std::fabs(u) >= 0.999 * p_.accel_max) ++sat_ticks_;
            if (l1 < kBand && l2 < kBand) ++up_ticks_;
            const bool in = l1 < kFall && l2 < kFall;
            if (p3_held_) {
                if (!in) { holds_.push_back({age_ * p_.tick_dt, ticks_ * p_.tick_dt, false}); p3_from_.push_back(p3_caught_); ++falls_; brain_.ended(true); if (p3_guard_) brain_.swing_keep(p3_guard_);
                           p3_held_ = false; swing_ = true; swing_left_ = p3_wait_; p3_up_ = 0; p3_swing_age_ = 0; }
            } else {
                ++p3_swing_age_; ++swing_ticks_;
                p3_up_ = reads_up() ? p3_up_ + 1 : 0;
                if (swing_left_ > 0) --swing_left_;
                if (p3_up_ >= p3_catch_) { p3_swings_.push_back({p3_swing_age_ * p_.tick_dt, ticks_ * p_.tick_dt, true}); p3_held_ = true; p3_caught_ = true; swing_ = false; age_ = p3_up_; brain_.resume(); if (p3_guard_) brain_.swing_restore(); }
                else if (swing_left_ == 0 && !in) { p3_swings_.push_back({p3_swing_age_ * p_.tick_dt, ticks_ * p_.tick_dt, false}); p3_held_ = true; p3_caught_ = false; swing_ = false; place(); if (p3_guard_) brain_.swing_restore(); }
            }
            return u;
        }
        if (no_hand_) {
            if (!was_babbling) {
                ++act_ticks_; su_ += u * u; if (std::fabs(u) >= 0.999 * p_.accel_max) ++sat_ticks_;
                const bool up = l1 < kBand && l2 < kBand;
                if (up) ++up_ticks_;
                const size_t b = static_cast<size_t>((act_ticks_ - 1) / 500);
                if (hang_.size() <= b) hang_.resize(b + 1);
                const double h = 0.5 * (std::cos(rig_.truth().theta1) + std::cos(rig_.truth().theta2));
                auto& hb = hang_[b]; hb.height += h; hb.top = std::max(hb.top, h); ++hb.n; hb.up += up; hb.above += (l1 < M_PI / 2 && l2 < M_PI / 2);
                const bool in = l1 < kFall && l2 < kFall;                       // a stretch: both links within 45 degrees, however it came about
                if (in) ++in_ticks_; else { if (in_ticks_ > 0) holds_.push_back({in_ticks_ * p_.tick_dt, ticks_ * p_.tick_dt, false}); in_ticks_ = 0; }
            }
            return u;
        }
        if (was_babbling) {
            if (l1 > kBabbleFall || l2 > kBabbleFall || age_ >= 100 || !babbling()) { brain_.ended(l1 > kBabbleFall || l2 > kBabbleFall); place(); }
        } else {
            ++act_ticks_; su_ += u * u; if (std::fabs(u) >= 0.999 * p_.accel_max) ++sat_ticks_;
            if (l1 < kBand && l2 < kBand) ++up_ticks_;
            const bool down = l1 > kFall || l2 > kFall;
            const bool again = o_.surprise_z > 0 && d_ == PendulumCart2Driver::Brain && surprised();
            if (swing_) {                                 // §13.9, a late hand: the links have fallen and the hand has not come yet
                const bool in = l1 < kFall && l2 < kFall;
                if (in) ++ret_ticks_; else { if (ret_ticks_ > 0) returns_.push_back({ret_ticks_ * p_.tick_dt, ticks_ * p_.tick_dt, false}); ret_ticks_ = 0; }
                if (swing_left_ > 0) --swing_left_;
                ++swing_ticks_;
                if (swing_left_ == 0 && !in) { swing_ = false; place(); }      // a return in progress is left to run
                return u;
            }
            if (down || age_ >= cap_ || again) {
                holds_.push_back({age_ * p_.tick_dt, ticks_ * p_.tick_dt, !down && age_ >= cap_}); if (down) ++falls_; brain_.ended(down);
                if (late_hand_ > 0) {
                    typ_ticks_ += (static_cast<double>(age_) - typ_ticks_) / std::min<double>(++typ_n_, 20.0);   // the brain's own recent stretch
                    if (down) { swing_ = true; swing_left_ = static_cast<int64_t>(late_hand_ * typ_ticks_); ret_ticks_ = 0; if (swing_left_ > 0) return u; swing_ = false; }
                }
                place();
            }
        }
        return u;
    }

    struct Hold { double seconds, ended_at; bool capped; };
    std::vector<Hold> const& returns() const { return returns_; }      // while the hand waited: each time both links were within 45 degrees, and for how long
    PendulumCart2 const& rig() const { return rig_; }
    PendulumCart2Brain const& brain() const { return brain_; }
    PendulumCart2Brain& brain_mut() { return brain_; }
    PendulumCart2Driver driver() const { return d_; }
    std::vector<Hold> const& holds() const { return holds_; }          // every finished stretch from a placing to a fall (or the cap)
    double age_seconds() const { return age_ * p_.tick_dt; }           // of the stretch in progress
    int64_t ticks() const { return ticks_; }
    int64_t babble_left() const { return babble_left_; }
    int64_t falls() const { return falls_; }
    double up_share() const { return act_ticks_ > 0 ? static_cast<double>(up_ticks_) / act_ticks_ : 0.0; }
    void set_truth_z(int v) { truth_z_ = v; }
    // truth_z N > 1 (instrument): the memory's present situation is read through encoders of N counts a turn, whatever
    // the rig's own are.  With finer encoders on the rig this splits their effect: the rule reads fine, the memory coarse.
    void coarse_z(bool placed) {
        const auto t = rig_.truth(); const double per = 2.0 * M_PI / truth_z_;
        const double a1 = M_PI + std::llround((t.theta1 - M_PI) / per) * per, a2 = a1 + std::llround((t.theta2 - t.theta1) / per) * per;
        brain_.set_truth_z(a1, a2, placed ? 0.0 : a1 - tzp_[0], placed ? 0.0 : a2 - tzp_[1]); tzp_[0] = a1; tzp_[1] = a2;
    }
    double tzp_[2] = {M_PI, M_PI};   // instrument (plan 13.2): the memory reads the true angles and changes
    double effort() const { return act_ticks_ > 0 ? su_ / act_ticks_ : 0.0; }
    double rate_err(int k) const { return rerr_n_ > 0 ? std::sqrt(rerr_[k] / rerr_n_) / p_.tick_dt : 0.0; }   // rad/s rms; 0,1 acting side, 2,3 encoder
    double rerr_[8] = {0, 0, 0, 0, 0, 0, 0, 0}, ptru_[2] = {0, 0}; int64_t rerr_n_ = 0;   // 4..7: the same against the true change over the tick
    double at_limit() const { return act_ticks_ > 0 ? static_cast<double>(sat_ticks_) / act_ticks_ : 0.0; }   // share of acting ticks with the command at the cart's limit (an instrument)
    int64_t act_ticks() const { return act_ticks_; }
    double last_command() const { return last_u_; }
    uint64_t trace_hash() const { return hash_; }
    // The lever of §13.1: how often the brain started again, when, and how far the last window stood from its history.
    std::vector<double> const& surprise_times() const { return sur_at_; }
    std::vector<double> const& surprise_back_times() const { return sur_back_; }   // a shelved model took over again
    std::vector<double> const& surprise_shares() const { return sur_share_; }      // at each promotion: the challenger's window error as a share of the driving rule's (negative: the memory was kept)
    double model_ratio() const { return mod_ratio_; }                               // last window: log of the challenger's error over the driving rule's
    double surprise_last_z() const { return sur_zlast_; }
    PendulumCart2& rig_mut() { return rig_; }                           // the bench changes the rig under a living brain

    static constexpr double kFall = 45.0 * M_PI / 180.0, kBabbleFall = 60.0 * M_PI / 180.0, kBand = 10.0 * M_PI / 180.0;

private:
    // The brain's candidates and its error (the rate's scale is the watching brain's own), scored on a copy of the rig
    // without its disturbance, started from the true state.
    double model_search() {
        const int H = o_.horizon, nb = std::max(1, (H + o_.block - 1) / o_.block), K = std::max(4, o_.candidates);
        if (static_cast<int>(ms_best_.size()) != nb) ms_best_.assign(nb, 0.0);
        PendulumCart2Params q = p_; q.disturbance = 0.0;
        const auto s = rig_.truth(); const double sr = brain_.rate_scale();
        auto cost_of = [&](std::vector<double> const& seq) {
            PendulumCart2 m(q); m.reset(s.theta1, s.theta2, s.omega1, s.omega2, s.x, s.v);
            double c = 0.0;
            for (int k = 0; k < H; ++k) {
                m.step(seq[std::min(nb - 1, k / o_.block)]);
                const auto& t = m.truth(); const double r = t.x / p_.travel;
                c += (1.0 - std::cos(t.theta1)) + (1.0 - std::cos(t.theta2)) + (t.omega1 * t.omega1 + t.omega2 * t.omega2) / sr + r * r * r * r / 0.2;
            }
            return c;
        };
        std::vector<double> best = ms_best_, seq(nb); double best_cost = 1e300;
        for (int k = 0; k < K; ++k) {
            if (k == 0) seq = ms_best_;
            else if (k == 1) std::fill(seq.begin(), seq.end(), 0.0);
            else if (k < K / 2) { const double sd = (k % 2 ? 0.1 : 0.4) * p_.accel_max; for (int b = 0; b < nb; ++b) seq[b] = std::clamp(ms_best_[b] + sd * hand_.normal(), -p_.accel_max, p_.accel_max); }
            else for (int b = 0; b < nb; ++b) seq[b] = (2.0 * hand_.uniform() - 1.0) * p_.accel_max;
            const double c = cost_of(seq);
            if (c < best_cost) { best_cost = c; best = seq; }
        }
        ms_best_ = best;
        return best[0];
    }
    // One acting tick's error into the window; true when the brain is to start again (it has then been renewed and
    // the random commands are owed).  The history is of log window means: its mean and spread, each new window
    // counted 1/min(k, 30); a window above the line is not folded in, so a changed world cannot become the history.
    bool surprised() {
        if (o_.model_set > 0) return model_test();
        sur_sum_ += brain_.last_error2(); ++sur_n_;
        if (sur_n_ < static_cast<int64_t>(o_.surprise_window / p_.tick_dt)) return false;
        const double m = std::log(std::max(1e-30, sur_sum_ / sur_n_)); sur_sum_ = 0; sur_n_ = 0;
        if (!sur_line(m, +1.0)) return false;
        brain_.renew(o_.surprise_renew, 4242u + static_cast<uint64_t>(sur_at_.size()) * 7919u + static_cast<uint64_t>(ticks_));
        babble_left_ = static_cast<int64_t>(o_.surprise_babble / p_.tick_dt);
        sur_at_.push_back(ticks_ * p_.tick_dt);
        return true;
    }
    // A window's value against the history of such values; true after surprise_k windows in a row beyond the line on
    // the side `sign` (the history is then started again).
    bool sur_line(double m, double sign) {
        const double sd = std::sqrt(std::max(0.0, sur_var_));
        const bool warm = sur_k_ >= o_.surprise_warm;
        sur_zlast_ = warm && sd > 0 ? (m - sur_mean_) / sd : 0.0;
        if (warm && sign * sur_zlast_ > o_.surprise_z) {
            if (++sur_run_ < o_.surprise_k) return false;
            sur_k_ = 0; sur_run_ = 0; sur_mean_ = 0; sur_var_ = 0;
            return true;
        }
        sur_run_ = 0; ++sur_k_;
        const double a = 1.0 / std::min<double>(sur_k_, 30.0), d = m - sur_mean_;
        sur_mean_ += a * d; sur_var_ += a * (d * (m - sur_mean_) - sur_var_);
        return false;
    }
    // The model set's window: a shelved model that predicts better than the driving one takes over again; failing
    // that, the challenger is read against its own history of being better or worse than the driving one.
    bool model_test() {
        auto const& e = brain_.model_errors();
        if (e.size() != mod_sum_.size()) { mod_sum_.assign(e.size(), 0.0); mod_run_.assign(e.size(), 0); sur_n_ = 0; }
        for (size_t i = 0; i < e.size(); ++i) mod_sum_[i] += e[i];
        ++sur_n_;
        if (sur_n_ < static_cast<int64_t>(o_.surprise_window / p_.tick_dt) || e.size() < 2) return false;
        std::vector<double> m(e.size()); for (size_t i = 0; i < e.size(); ++i) { m[i] = std::log(std::max(1e-30, mod_sum_[i] / sur_n_)); mod_sum_[i] = 0; }
        sur_n_ = 0; mod_ratio_ = m[1] - m[0];
        for (size_t i = 2; i < m.size(); ++i) {
            if (m[i] < m[0]) { if (++mod_run_[i] > o_.surprise_k) { brain_.recall_model(static_cast<int>(i) - 2); sur_back_.push_back(ticks_ * p_.tick_dt); mod_sum_.clear(); sur_k_ = 0; sur_run_ = 0; sur_mean_ = 0; sur_var_ = 0; return true; } }
            else mod_run_[i] = 0;
        }
        if (!sur_line(m[1] - m[0], -1.0)) return false;
        if (o_.model_shelf_first) {
            int best = -1; for (size_t i = 2; i < m.size(); ++i) if (m[i] < m[0] && (best < 0 || m[i] < m[best])) best = static_cast<int>(i);
            if (best >= 0) { brain_.recall_model(best - 2); sur_back_.push_back(ticks_ * p_.tick_dt); mod_sum_.clear(); return true; }
        }
        const double share = std::exp(m[1] - m[0]);
        const bool keep = o_.model_keep_memory > 0.0 && share > o_.model_keep_memory;
        brain_.promote_challenger(4242u + static_cast<uint64_t>(sur_at_.size()) * 7919u + static_cast<uint64_t>(ticks_), keep);
        if (!keep) babble_left_ = static_cast<int64_t>(o_.surprise_babble / p_.tick_dt);
        sur_at_.push_back(ticks_ * p_.tick_dt); sur_share_.push_back(keep ? -share : share); mod_sum_.clear();
        return true;
    }
    static uint64_t fnv(uint64_t h, int64_t v) {
        for (int i = 0; i < 8; ++i) { h ^= static_cast<uint64_t>(v >> (8 * i)) & 0xFF; h *= 0x100000001B3ull; }
        return h;
    }
    PendulumCart2Params p_; PendulumCart2Driver d_ = PendulumCart2Driver::Rest; PendulumCart2BrainOptions o_;
    PendulumCart2 rig_; PendulumCart2Reference ref_; PendulumCartReference one_; PendulumCart2Brain brain_;
    PendulumCartRandom rnd_{0, 15.0}; PendulumCartRng hand_{0};
    PendulumCart2Observation prev_;
    double start_ = 0, su_ = 0, last_u_ = 0, oracle_scale_ = 0; bool teacher_ = false, still_ = false; int truth_z_ = 0; int64_t cap_ = 3000, babble_left_ = 0, ticks_ = 0, age_ = 0, up_ticks_ = 0, act_ticks_ = 0, sat_ticks_ = 0, falls_ = 0;
    bool no_hand_ = false; std::vector<HangBin> hang_; int64_t in_ticks_ = 0;
    double late_hand_ = 0, typ_ticks_ = 0; int late_learn_ = 3; int64_t typ_n_ = 0, swing_left_ = 0, ret_ticks_ = 0, swing_ticks_ = 0; bool swing_ = false; std::vector<Hold> returns_;
    uint64_t hash_ = 0; std::vector<Hold> holds_; std::vector<double> ms_best_;
    bool p3_ = false, p3_held_ = true, p3_caught_ = false, p3_muted_ = false, over_ = false; double over_u_ = 0; int p3_catch_ = 25, p3_up_ = 0, p3_guard_ = 0; int64_t p3_wait_ = 1000, p3_swing_age_ = 0;
    std::vector<Swing> p3_swings_; std::vector<char> p3_from_;
    double sur_sum_ = 0, sur_mean_ = 0, sur_var_ = 0, sur_zlast_ = 0; int64_t sur_n_ = 0; int sur_k_ = 0, sur_run_ = 0; std::vector<double> sur_at_, sur_back_, sur_share_, mod_sum_; std::vector<int> mod_run_; double mod_ratio_ = 0;
};

}  // namespace ogma::body
