// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart, stage P4: balance.  The first stage in which the brain acts.
// Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md (§2 the error, §4 the architecture, §7 the stage).
//
// One run, per seed:
//   1. the pole hangs; the brain moves the cart at random for --babble seconds and learns, from the step count and the
//      encoder only, (a) how the pole's reading changes given the cart's acceleration and (b) how the cart answers a
//      command.  It also takes the running spread of each term of its error over this stretch, then freezes them.
//   2. a hand sets the pole near upright (a named scaffold) and the brain is told only that it was handled.
//   3. the brain chooses its own commands for --seconds.  Nothing resets the rig when the pole falls.
//
// The brain's parts here:
//   model      "one rule + its own prior" of §11.5: one linear rule over (sin, cos) of the reading, its last change, the
//              cart's acceleration over the tick ahead and the tick behind, and the rule's own earlier prediction.
//   cart rule  next step-count change from the last change and the command (learned; the drive's limits are not told).
//   error      plan §2: 1 - cos(angle), the squared rate, and the cart's place on the rail, each divided by its own
//              running mean from stretch 1 (--scale spread) or left as it is (--scale none).
//   selection  candidate command sequences (--horizon ticks, in blocks of --block) rolled through the model; the
//              sequence with the lowest summed error wins and its first command is sent.  No epistemic term yet.
//
// Controls on the same seeds and the same placed start: the reference (true model and state), the one-tick greedy floor
// (true model), cart at rest, and the brain with --horizon 1.
//
//   pendulum_cart_p4 [--seeds 20] [--seconds 180] [--babble 60] [--disturbance 0.3] [--horizon 25] [--block 2]
//                    [--candidates 400] [--scale spread|none] [--cart quartic|square] [--freeze] [--trace FILE]

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "ogma/body/PendulumCartReference.hpp"

using namespace ogma::body;

namespace {

struct Rls {
    static constexpr int MAXD = 12;
    int d = 1; double w[MAXD] = {}, P[MAXD][MAXD] = {}; double n = 0;
    explicit Rls(int dim = 1) : d(dim) { for (int i = 0; i < MAXD; ++i) P[i][i] = 1e4; }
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
};

struct Options {
    int horizon = 25, block = 2, candidates = 400;
    bool scale_spread = true, cart_quartic = true, freeze = false;
};

// The brain.  It is given: the tick length, the encoder's and the stepper's resolution, the rail's length (from the homing
// move), and the drive's largest command.  It is never given the pole's length, gravity, friction, or the drive's limits.
class Brain {
public:
    Brain(PendulumCartParams const& p, Options o, uint64_t seed)
        : o_(o), dt_(p.tick_dt), per_(2.0 * M_PI / p.encoder_counts), step_(p.step_length), travel_(p.travel), umax_(p.accel_max),
          pole_(11), cart_(3), rng_(1300 + seed) {
        pole_.w[1] = 1.0; cart_.w[1] = 1.0;
        nb_ = std::max(1, (o_.horizon + o_.block - 1) / o_.block);
        best_.assign(nb_, 0.0);
    }

    // A new reading.  `sent` is the command the brain sent for the tick that just ended.
    void observe(int64_t steps, int64_t enc, double sent, bool learn) {
        const double theta = M_PI + enc * per_, x = steps * step_;
        if (have_ >= 1) {
            const double change = theta - theta_, dx = x - x_;
            if (have_ >= 2) {
                const double acc = (dx - dx_) / (dt_ * dt_);                  // what the cart in fact did over that tick
                if (have_ >= 3 && learn) {
                    double f[Rls::MAXD]; pole_features(f, theta_, change_, acc, acc_, prior_);
                    const double pred = pole_.predict(f);
                    pole_.update(f, change);
                    prior_ = pred;
                    double g[3] = {1.0, dx_, sent}; cart_.update(g, dx);
                } else prior_ = change;
                acc_ = acc;
            } else prior_ = change;
            change_ = change; dx_ = dx;
        }
        theta_ = theta; x_ = x; if (have_ < 3) ++have_;
    }
    void handled() { have_ = 0; change_ = 0; dx_ = 0; acc_ = 0; prior_ = 0; std::fill(best_.begin(), best_.end(), 0.0); }

    // running means of the error's terms, taken while babbling
    void take_spread() {
        m_[0] += 1.0 - std::cos(theta_); m_[1] += (change_ / dt_) * (change_ / dt_); m_[2] += cart_term(x_); ++mn_;
    }
    double spread(int i) const { return (o_.scale_spread && mn_ > 0) ? std::max(1e-12, m_[i] / mn_) : 1.0; }

    double x() const { return x_; }
    double v() const { return dx_ / dt_; }
    double rate() const { return change_ / dt_; }
    double pole_weight(int i) const { return pole_.w[i]; }
    double cart_weight(int i) const { return cart_.w[i]; }

    // Choose the command for the tick ahead.
    double choose() {
        const int K = std::max(4, o_.candidates);
        double best_cost = 1e300; std::vector<double> best_seq = best_, seq(nb_);
        for (int k = 0; k < K; ++k) {
            if (k == 0) seq = best_;                                           // what it meant to do a tick ago
            else if (k == 1) std::fill(seq.begin(), seq.end(), 0.0);
            else if (k < K / 2) { const double s = (k % 2 ? 0.1 : 0.4) * umax_; for (int b = 0; b < nb_; ++b) seq[b] = clamp(best_[b] + s * rng_.normal()); }
            else for (int b = 0; b < nb_; ++b) seq[b] = (2.0 * rng_.uniform() - 1.0) * umax_;
            const double c = roll(seq);
            if (c < best_cost) { best_cost = c; best_seq = seq; }
        }
        best_ = best_seq; last_cost_ = best_cost;
        return best_[0];
    }
    double last_cost() const { return last_cost_; }

private:
    double clamp(double u) const { return std::max(-umax_, std::min(umax_, u)); }
    double cart_term(double x) const { const double r = x / travel_; return o_.cart_quartic ? r * r * r * r : r * r; }
    static void pole_features(double* f, double theta, double change, double u, double up, double prior) {
        const double s = std::sin(theta), c = std::cos(theta);
        f[0] = 1.0; f[1] = change; f[2] = u; f[3] = s; f[4] = c; f[5] = u * s; f[6] = u * c; f[7] = prior; f[8] = up; f[9] = up * s; f[10] = up * c;
    }
    // Summed error of one command sequence, rolled through the brain's own rules.
    double roll(std::vector<double> const& seq) const {
        double th = theta_, ch = change_, pr = prior_, x = x_, dx = dx_, up = acc_, cost = 0.0;
        const double s0 = spread(0), s1 = spread(1), s2 = spread(2);
        for (int k = 0; k < o_.horizon; ++k) {
            const double u = seq[std::min(nb_ - 1, k / o_.block)];
            double g[3] = {1.0, dx, u}; const double ndx = cart_.n > 0 ? cart_.predict(g) : dx + u * dt_ * dt_;
            const double acc = (ndx - dx) / (dt_ * dt_);
            double f[Rls::MAXD]; pole_features(f, th, ch, acc, up, pr);
            const double nch = pole_.predict(f);
            th += nch; ch = nch; pr = nch; x += ndx; dx = ndx; up = acc;
            const double rate = ch / dt_;
            cost += (1.0 - std::cos(th)) / s0 + rate * rate / s1 + cart_term(x) / s2;
        }
        return cost;
    }

    Options o_; double dt_, per_, step_, travel_, umax_;
    Rls pole_, cart_; PendulumCartRng rng_;
    int have_ = 0, nb_ = 1; double theta_ = M_PI, x_ = 0, change_ = 0, dx_ = 0, acc_ = 0, prior_ = 0, last_cost_ = 0;
    double m_[3] = {0, 0, 0}; int64_t mn_ = 0;
    std::vector<double> best_;
};

struct Stat { double s = 0, s2 = 0; int n = 0; void add(double v) { s += v; s2 += v * v; ++n; }
              double mean() const { return n ? s / n : 0; } double sd() const { return n > 1 ? std::sqrt(std::max(0.0, (s2 - s * s / n) / (n - 1))) : 0; } };

struct Arm {
    const char* name;
    Stat upright, longest, first, holds, falls, rms_x, stops, rms_a, limit, band, tips; int held_all = 0, n = 0, never = 0, no_tip = 0;
    void add(PendulumCartMetrics const& m, int stop_hits, double dt, double seconds, int tip_count) {
        band.add(100.0 * m.band_share()); tips.add(tip_count); no_tip += tip_count == 0;
        upright.add(100.0 * m.upright_share()); longest.add(m.longest * dt); holds.add(m.holds); falls.add(m.falls());
        if (m.first_hold_tick >= 0) first.add(m.first_hold_tick * dt); else ++never;
        rms_x.add(m.rms_x()); stops.add(stop_hits); rms_a.add(m.rms_accel()); limit.add(100.0 * m.limit_share());
        held_all += m.longest * dt >= seconds - 1.0; ++n;
    }
};

enum class Who { Brain, BrainOneTick, Reference, Greedy, Rest };

void run(Who who, int seed, double seconds, double babble, double disturbance, Options o, Arm& arm, const char* trace) {
    PendulumCartParams p; p.disturbance = disturbance;
    PendulumCartSession ses; ses.configure(p, PendulumCartController::External, false, static_cast<uint64_t>(seed));
    if (who == Who::BrainOneTick) { o.horizon = 1; o.block = 1; }
    Brain brain(p, o, static_cast<uint64_t>(seed));
    PendulumCartRandom rnd(700 + seed, p.accel_max);
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TB = static_cast<int>(babble * hz), TR = static_cast<int>(seconds * hz);
    double u = 0.0;
    // 1. babble and learn
    for (int t = 0; t < hz + TB; ++t) {
        u = ses.jostling() ? 0.0 : rnd.centred(brain.x(), brain.v());
        const double sent = ses.tick(u);
        auto ob = ses.rig().observe();
        brain.observe(ob.steps, ob.encoder, sent, true);
        if (t > hz) brain.take_spread();
    }
    // 2. a hand sets the pole near upright
    const int stops0 = ses.rig().stop_hits();
    ses.place(); ses.reset_metrics(); brain.handled();
    { auto ob = ses.rig().observe(); brain.observe(ob.steps, ob.encoder, 0.0, false); }
    if (who == Who::Reference) ses.set_controller(PendulumCartController::Reference);
    if (who == Who::Greedy) ses.set_controller(PendulumCartController::Greedy);
    if (who == Who::Rest) ses.set_controller(PendulumCartController::Rest);
    FILE* tf = trace ? std::fopen(trace, "w") : nullptr;
    if (tf) std::fprintf(tf, "t,theta_deg,omega,x,v,u,cost\n");
    // 3. act.  A tip: the pole passes 45 degrees from upright, having been within 10 since the last one.
    int tip_count = 0; bool was_up = true;
    for (int t = 0; t < TR; ++t) {
        const bool mine = who == Who::Brain || who == Who::BrainOneTick;
        u = mine ? brain.choose() : 0.0;
        const double sent = ses.tick(u);
        auto ob = ses.rig().observe();
        brain.observe(ob.steps, ob.encoder, sent, mine && !o.freeze);
        { const double a = std::abs(wrap_pi(ses.rig().truth().theta)); if (a < 10.0 * M_PI / 180.0) was_up = true; else if (was_up && a > M_PI / 4) { ++tip_count; was_up = false; } }
        if (tf) { auto const& s = ses.rig().truth(); std::fprintf(tf, "%d,%.3f,%.4f,%.4f,%.4f,%.3f,%.4f\n", t, wrap_pi(s.theta) * 180 / M_PI, s.omega, s.x, s.v, sent, brain.last_cost()); }
    }
    if (tf) std::fclose(tf);
    arm.add(ses.metrics(), ses.rig().stop_hits() - stops0, p.tick_dt, seconds, tip_count);
    if (who == Who::Brain && seed == 0) {
        std::printf("  seed 0, the brain's learned rules:  spreads (1-cos %.3f, rate^2 %.2f, cart %.4f)\n", brain.spread(0), brain.spread(1), brain.spread(2));
        std::printf("    cart: next change = %.2e + %.4f*change + %.3e*command   (true: change + %.3e*command)\n", brain.cart_weight(0), brain.cart_weight(1), brain.cart_weight(2), p.tick_dt * p.tick_dt);
    }
}

}  // namespace

int main(int argc, char** argv) {
    int seeds = 20; double seconds = 180, babble = 60, disturbance = 0.3; Options o; const char* trace = nullptr;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? argv[++i] : "0"; };
        if (a == "--seeds") seeds = std::atoi(val());
        else if (a == "--seconds") seconds = std::atof(val());
        else if (a == "--babble") babble = std::atof(val());
        else if (a == "--disturbance") disturbance = std::atof(val());
        else if (a == "--horizon") o.horizon = std::atoi(val());
        else if (a == "--block") o.block = std::atoi(val());
        else if (a == "--candidates") o.candidates = std::atoi(val());
        else if (a == "--scale") o.scale_spread = std::string(val()) == "spread";
        else if (a == "--cart") o.cart_quartic = std::string(val()) == "quartic";
        else if (a == "--freeze") o.freeze = true;
        else if (a == "--trace") trace = val();
    }
    std::printf("PENDULUM CART, STAGE P4: balance from a placed start.  %d seeds, %.0f s of babble, then %.0f s acting; disturbance %.2f\n", seeds, babble, seconds, disturbance);
    std::printf("  brain: horizon %d ticks in blocks of %d, %d candidates, error scaled by %s, cart term %s, learning %s while acting\n",
                o.horizon, o.block, o.candidates, o.scale_spread ? "its babble spread" : "nothing", o.cart_quartic ? "(x/travel)^4" : "(x/travel)^2", o.freeze ? "off" : "on");
    Arm arms[5] = {{"brain (learned rules, horizon)"}, {"brain, one-tick horizon"}, {"reference (true model, true state)"}, {"greedy one tick (true model)"}, {"cart at rest"}};
    const Who whos[5] = {Who::Brain, Who::BrainOneTick, Who::Reference, Who::Greedy, Who::Rest};
    for (int a = 0; a < 5; ++a) for (int s = 0; s < seeds; ++s) run(whos[a], s, seconds, babble, disturbance, o, arms[a], (a == 0 && s == 0) ? trace : nullptr);
    std::printf("\n  %-36s %10s %7s %12s %12s %7s %8s %7s %8s %8s %9s\n", "", "upright %", "band %", "longest s", "tips", "holds", "rms x m", "stops", "rms acc", "limit %", "never tip");
    for (auto const& A : arms)
        std::printf("  %-36s %5.1f+-%4.1f %7.1f %6.1f+-%5.1f %6.1f+-%5.1f %7.1f %8.3f %7.1f %8.2f %8.1f %6d/%d\n", A.name, A.upright.mean(), A.upright.sd(), A.band.mean(),
                    A.longest.mean(), A.longest.sd(), A.tips.mean(), A.tips.sd(), A.holds.mean(), A.rms_x.mean(), A.stops.mean(), A.rms_a.mean(), A.limit.mean(), A.no_tip, A.n);
    std::printf("  upright: within 10 degrees and below 1 rad/s.  band: within 10 degrees.  tips: times the pole passed 45 degrees after being upright.\n");
    return 0;
}
