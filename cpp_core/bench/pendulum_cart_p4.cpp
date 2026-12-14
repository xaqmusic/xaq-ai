// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart, stage P4: balance.  The first stage in which the brain acts.
// Stage P5 (swing-up, plan §11.10) is this bench with --start hanging; its setting is --rate up --horizon 32.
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
//                    [--start placed|hanging|swinging] [--per-seed] [--candidates 400] [--scale spread|none] [--cart quartic|square] [--freeze] [--rate everywhere|up] [--trace FILE]

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "ogma/body/PendulumCartBrain.hpp"

using namespace ogma::body;

namespace {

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

void run(Who who, int seed, double seconds, double babble, double disturbance, PendulumCartBrainOptions o, Arm& arm, const char* trace, int start, bool per_seed) {
    const bool placed = start == 0;
    PendulumCartParams p; p.disturbance = disturbance;
    if (who == Who::BrainOneTick) { o.horizon = 1; o.block = 1; }
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TB = static_cast<int>(babble * hz), TR = static_cast<int>(seconds * hz);
    const bool mine = who == Who::Brain || who == Who::BrainOneTick;
    PendulumCartBrainSession bs; bs.configure(p, static_cast<uint64_t>(seed), o);
    // 1. babble and learn; 2. a hand sets the pole near upright; then the arm's driver takes the cart
    bs.begin(TB, placed, mine ? PendulumCartDriver::Brain : PendulumCartDriver::Instrument,
             who == Who::Reference ? PendulumCartController::Reference : who == Who::Greedy ? PendulumCartController::Greedy : PendulumCartController::Rest, start == 1);
    for (int t = 0; t < hz + TB; ++t) bs.tick();
    const int stops0 = bs.session().rig().stop_hits();
    FILE* tf = trace ? std::fopen(trace, "w") : nullptr;
    if (tf) std::fprintf(tf, "t,theta_deg,omega,x,v,u,cost\n");
    // 3. act.  A tip: the pole passes 45 degrees from upright, having been within 10 since the last one.
    int tip_count = 0; bool was_up = placed;
    for (int t = 0; t < TR; ++t) {
        const double sent = bs.tick();
        auto const& s = bs.session().rig().truth();
        { const double a = std::abs(wrap_pi(s.theta)); if (a < 10.0 * M_PI / 180.0) was_up = true; else if (was_up && a > M_PI / 4) { ++tip_count; was_up = false; } }
        if (tf) std::fprintf(tf, "%d,%.3f,%.4f,%.4f,%.4f,%.3f,%.4f\n", t, wrap_pi(s.theta) * 180 / M_PI, s.omega, s.x, s.v, sent, bs.brain().last_cost());
    }
    if (tf) std::fclose(tf);
    if (per_seed && mine) { auto const& m = bs.session().metrics(); std::printf("    %-24s seed %2d: first hold %6.1f s, upright %5.1f %%, tips %d, stops %lld\n", arm.name, seed, m.first_hold_tick >= 0 ? m.first_hold_tick * p.tick_dt : -1.0, 100.0 * m.upright_share(), tip_count, static_cast<long long>(bs.session().rig().stop_hits() - stops0)); }
    arm.add(bs.session().metrics(), bs.session().rig().stop_hits() - stops0, p.tick_dt, seconds, tip_count);
    if (who == Who::Brain && seed == 0) {
        std::printf("  seed 0, the brain's learned rules:  spreads (1-cos %.3f, rate^2 %.2f, cart %.4f)   trace hash %016llx\n", bs.brain().spread(0), bs.brain().spread(1), bs.brain().spread(2),
                    static_cast<unsigned long long>(bs.session().hash()));
        std::printf("    cart: next change = %.2e + %.4f*change + %.3e*command   (true: change + %.3e*command)\n", bs.brain().cart_weight(0), bs.brain().cart_weight(1), bs.brain().cart_weight(2), p.tick_dt * p.tick_dt);
    }
}

}  // namespace

int main(int argc, char** argv) {
    int seeds = 20; double seconds = 180, babble = 60, disturbance = 0.3; PendulumCartBrainOptions o; const char* trace = nullptr; int start = 0; bool per_seed = false;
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
        else if (a == "--rate") o.rate_up_only = std::string(val()) == "up";
        else if (a == "--relearn") o.relearn = std::atof(val());
        else if (a == "--trace") trace = val();
        else if (a == "--start") { const std::string v = val(); start = v == "hanging" ? 1 : v == "swinging" ? 2 : 0; }
        else if (a == "--per-seed") per_seed = true;
    }
    std::printf("PENDULUM CART, STAGE P4/P5: %s.  %d seeds, %.0f s of babble, then %.0f s acting; disturbance %.2f\n", start == 0 ? "balance from a placed start" : start == 1 ? "swing-up from hanging at rest" : "from wherever the babble left the pole", seeds, babble, seconds, disturbance);
    std::printf("  brain: horizon %d ticks in blocks of %d, %d candidates, error scaled by %s, cart term %s, learning %s while acting, stillness asked %s\n",
                o.horizon, o.block, o.candidates, o.scale_spread ? "its babble spread" : "nothing", o.cart_quartic ? "(x/travel)^4" : "(x/travel)^2", o.freeze ? "off" : "on", o.rate_up_only ? "only as far as the pole is up" : "everywhere");
    Arm arms[5] = {{"brain (learned rules, horizon)"}, {"brain, one-tick horizon"}, {"reference (true model, true state)"}, {"greedy one tick (true model)"}, {"cart at rest"}};
    const Who whos[5] = {Who::Brain, Who::BrainOneTick, Who::Reference, Who::Greedy, Who::Rest};
    for (int a = 0; a < 5; ++a) for (int s = 0; s < seeds; ++s) run(whos[a], s, seconds, babble, disturbance, o, arms[a], (a == 0 && s == 0) ? trace : nullptr, start, per_seed);
    std::printf("\n  %-36s %10s %7s %12s %12s %7s %8s %7s %8s %8s %9s %13s %11s\n", "", "upright %", "band %", "longest s", "tips", "holds", "rms x m", "stops", "rms acc", "limit %", "never tip", "first hold s", "never held");
    for (auto const& A : arms)
        std::printf("  %-36s %5.1f+-%4.1f %7.1f %6.1f+-%5.1f %6.1f+-%5.1f %7.1f %8.3f %7.1f %8.2f %8.1f %6d/%d %7.1f+-%5.1f %8d/%d\n", A.name, A.upright.mean(), A.upright.sd(), A.band.mean(),
                    A.longest.mean(), A.longest.sd(), A.tips.mean(), A.tips.sd(), A.holds.mean(), A.rms_x.mean(), A.stops.mean(), A.rms_a.mean(), A.limit.mean(), A.no_tip, A.n, A.first.mean(), A.first.sd(), A.never, A.n);
    std::printf("  upright: within 10 degrees and below 1 rad/s.  band: within 10 degrees.  tips: times the pole passed 45 degrees after being upright.\n");
    return 0;
}
