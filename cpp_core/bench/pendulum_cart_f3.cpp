// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart, stage F3 (plan §14.8): the planner with the cart, and the arbiter, on the single pole.
//
// The run is stage F1's: babble, then the brain has the cart from hanging; with --knock S a hand lets the pole hang
// again once it has been read upright for S seconds.  The holder's outlook (stage F1's instrument) is the holder's bid.
// With --arb 1 the planner (PendulumCartPlanner) carries command tracks, bids its leader's grade, and has the cart
// while the arbiter says so.  With --arb 0 the planner watches and plans but never has the cart, and the run is F1's.
// --arb 2: the planner has the cart whenever the pole is beyond 45 degrees of upright (a control, not a design).
//
//   pendulum_cart_f3 [--seeds 20] [--seconds 3660] [--warm 60] [--babble 60] [--disturbance 0.3] [--horizon 25]
//                    [--rate everywhere|up] [--within 100] [--mie 0.1] [--plan_mie 0.1] [--knock 5] [--arb 0|1|2]
//                    [--tracks 16] [--roll 5] [--tie 0|1] [--accrue 0|1] [--near 0|1] [--jobs 8] [--per-seed]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ogma/body/PendulumCartBrain.hpp"
#include "ogma/body/PendulumCartOutlook.hpp"
#include "ogma/body/PendulumCartPlanner.hpp"

using namespace ogma::body;

namespace {
struct Out {
    double upright = 0, down = 0, down_planner = 0, planner = 0, hand_overs = 0, minutes = 0;
    double first_hold = -1; int knocks = 0, knocks_late = 0;
    std::vector<double> to_hold, to_hold_late;      // seconds from a hang to the next hold of a second
    PendulumCartOutlook::Score hold; int nodes = 0;
    // the planner's bid while the pole is down, against what the holder's bid went on to be over the next 2 s
    double bn = 0, sb = 0, sy = 0, sbb = 0, syy = 0, sby = 0, hang_worth = 0;
    double hn = 0, h_hold = 0, h_plan = 0, h_margin = 0, h_lead = 0;   // while hanging and slow (beyond 135 degrees, under 1 rad/s): the two bids, the margin, the share of ticks the planner's bid leads by it
};

Out run(int seed, double seconds, double warm_s, double babble, double disturbance, PendulumCartBrainOptions o, int within, double mie, double plan_mie, double knock, int arb, int tracks, int roll, bool tie, bool accrue, bool near) {
    PendulumCartParams p; p.disturbance = disturbance;
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TB = static_cast<int>(babble * hz), TR = static_cast<int>(seconds * hz);
    PendulumCartBrainSession bs; bs.configure(p, static_cast<uint64_t>(seed), o);
    bs.begin(TB, false, PendulumCartDriver::Brain, PendulumCartController::Rest, true);
    PendulumCartOutlook rule(mie, within, false, true);
    PendulumCartPlanner plan(plan_mie, 0.97); plan.set_roll(roll); plan.set_borrow(true); plan.set_tracks(tracks, static_cast<uint64_t>(seed)); plan.set_near(near);
    PendulumCartArbiter judge; judge.tie_to_planner = tie; judge.accrue = accrue;
    auto read = [&](double* z) { auto const& b = bs.brain(); z[0] = std::sin(b.theta()); z[1] = std::cos(b.theta()); z[2] = b.rate(); z[3] = b.x(); z[4] = b.v(); };
    auto cmd = [&]() { return bs.brain().sent() / p.accel_max; };
    for (int t = 0; t < hz + TB; ++t) { bs.tick(); double z[5]; read(z); rule.spread_sample(z); if (t < (hz + TB) / 2) plan.spread_sample(z); }
    const int warm = static_cast<int>(warm_s * hz);
    Out r; bool was_far = true; int64_t ups = 0; int held_for = 0, last_hand = 0, owner = 0; bool waiting = true;
    std::vector<float> bidp(TR, 0.0f), bidh(TR, 0.0f); std::vector<char> dn(TR, 0);
    for (int t = 0; t < TR; ++t) {
        if (knock > 0 && held_for >= static_cast<int>(knock * hz)) { bs.hang(); rule.handled(); plan.handled(); held_for = 0; was_far = true; last_hand = t; waiting = true; ++r.knocks; if (2 * t >= TR) ++r.knocks_late; }
        bs.tick();
        double z[5]; read(z);
        const double a = std::abs(std::atan2(z[0], z[1]));
        const bool up = a < 10.0 * M_PI / 180.0 && std::abs(z[2]) < 1.0; ups += up; held_for = up ? held_for + 1 : 0;
        if (held_for == hz && waiting) { waiting = false; const double s = static_cast<double>(t - last_hand) / hz; if (r.first_hold < 0) r.first_hold = s; if (last_hand > 0) { r.to_hold.push_back(s); if (2 * last_hand >= TR) r.to_hold_late.push_back(s); } }
        if (t < warm) { if (a > M_PI / 4) was_far = true; else if (a < 10.0 * M_PI / 180.0) was_far = false; continue; }
        rule.observe(z, up);
        const int node = plan.observe(z, cmd(), rule.outlook(), true); (void)node;
        const PendulumCartPlanner::Plan pl = plan.plan(z);
        const int was = owner;
        const int said = judge.decide(rule.outlook(), pl.bid);
        owner = arb == 1 ? said : arb == 2 ? (a > M_PI / 4 ? 1 : 0) : 0;
        if (owner == 1) bs.override_next(pl.u * p.accel_max);
        r.hand_overs += owner != was; r.planner += owner; const bool down = a > M_PI / 4; r.down += down; r.down_planner += down && owner;
        if (a > 0.75 * M_PI && std::abs(z[2]) < 1.0) { const double mg = std::sqrt(std::max(0.0, judge.var)); r.hn += 1; r.h_hold += rule.outlook(); r.h_plan += pl.bid; r.h_margin += mg; r.h_lead += pl.bid - rule.outlook() > mg; }
        bidp[t] = static_cast<float>(pl.bid); bidh[t] = static_cast<float>(rule.outlook()); dn[t] = down;
        if (a > M_PI / 4) was_far = true;
        else if (was_far && a < 10.0 * M_PI / 180.0) { was_far = false; rule.probe(0); }
    }
    { double run_sum = 0; for (int t = TR - 1; t >= warm; --t) { run_sum += bidh[t]; if (t + within < TR) { if (t + within + 1 <= TR - 1) run_sum -= bidh[t + within + 1]; }
        if (t + within < TR && dn[t] && 2 * t >= TR) { const double y = (run_sum - bidh[t]) / within, b = bidp[t]; r.bn += 1; r.sb += b; r.sy += y; r.sbb += b * b; r.syy += y * y; r.sby += b * y; } } }
    r.nodes = plan.nodes(); r.upright = static_cast<double>(ups) / TR; r.hold = rule.score_probe(); r.minutes = (TR - warm) / (60.0 * hz);
    return r;
}
double med(std::vector<double> v) { if (v.empty()) return -1; std::sort(v.begin(), v.end()); return v[v.size() / 2]; }
}  // namespace

int main(int argc, char** argv) {
    int seeds = 20, within = 100, jobs = 8, arb = 0, tracks = 16, roll = 5; double seconds = 3660, warm = 60, babble = 60, disturbance = 0.3, mie = 0.1, plan_mie = 0.1, knock = 5;
    PendulumCartBrainOptions o; bool per_seed = false, tie = false, accrue = false, near = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? argv[++i] : "0"; };
        if (a == "--seeds") seeds = std::atoi(val());
        else if (a == "--seconds") seconds = std::atof(val());
        else if (a == "--warm") warm = std::atof(val());
        else if (a == "--babble") babble = std::atof(val());
        else if (a == "--disturbance") disturbance = std::atof(val());
        else if (a == "--horizon") o.horizon = std::atoi(val());
        else if (a == "--rate") o.rate_up_only = std::string(val()) == "up";
        else if (a == "--within") within = std::atoi(val());
        else if (a == "--mie") mie = std::atof(val());
        else if (a == "--plan_mie") plan_mie = std::atof(val());
        else if (a == "--knock") knock = std::atof(val());
        else if (a == "--arb") arb = std::atoi(val());
        else if (a == "--accrue") accrue = std::atoi(val()) != 0;
        else if (a == "--near") near = std::atoi(val()) != 0;
        else if (a == "--tie") tie = std::atoi(val()) != 0;
        else if (a == "--tracks") tracks = std::atoi(val());
        else if (a == "--roll") roll = std::atoi(val());
        else if (a == "--jobs") jobs = std::atoi(val());
        else if (a == "--per-seed") per_seed = true;
    }
    std::printf("PENDULUM CART, STAGE F3: the planner with the cart.  %d seeds from hanging, %.0f s of babble, %.0f s acting (first %.0f s the holder alone), disturbance %.2f\n", seeds, babble, seconds, warm, disturbance);
    std::printf("  holder: horizon %d ticks, stillness asked %s; hung again after %.0f s upright.  planner: %d tracks, %d ticks a step.  arbiter %d (0 the holder alone, 1 by bids, 2 the planner whenever the pole is beyond 45 degrees)\n",
                o.horizon, o.rate_up_only ? "only as far as the pole is up" : "everywhere", knock, tracks, roll, arb);
    std::vector<Out> out(seeds); int next = 0; std::mutex m; std::vector<std::thread> th;
    for (int j = 0; j < std::max(1, jobs); ++j) th.emplace_back([&]() { for (;;) { int s; { std::lock_guard<std::mutex> g(m); if (next >= seeds) return; s = next++; } out[s] = run(s, seconds, warm, babble, disturbance, o, within, mie, plan_mie, knock, arb, tracks, roll, tie, accrue, near); } });
    for (auto& t : th) t.join();

    double up = 0, knocks = 0, late = 0; PendulumCartOutlook::Score H; std::vector<double> all, alll, firsts, shares; int held_any = 0, stuck = 0;
    for (auto const& r : out) { up += r.upright; knocks += r.knocks; late += r.knocks_late; H.n += r.hold.n; H.hi_n += r.hold.hi_n; H.lo_n += r.hold.lo_n;
        all.insert(all.end(), r.to_hold.begin(), r.to_hold.end()); alll.insert(alll.end(), r.to_hold_late.begin(), r.to_hold_late.end());
        if (r.first_hold >= 0) { ++held_any; firsts.push_back(r.first_hold); } const double sh = r.down > 0 ? r.down_planner / r.down : 0; shares.push_back(sh); stuck += sh > 0.95 || (arb == 1 && sh < 0.05); }
    std::printf("\n  held within 10 degrees and under 1 rad/s %.3f of the time; holds of 5 s (each ended by the hand) %.0f, in the second half %.0f; arrivals %.0f (held %.0f, passed %.0f: %.3f)\n", up / seeds, knocks, late, H.n, H.hi_n, H.lo_n, H.n ? H.lo_n / H.n : 0);
    std::printf("  a hold of a second was reached by %d of %d brains; the first one, median %.1f s after the brain took the cart\n", held_any, seeds, med(firsts));
    std::printf("  from a hang to the next hold of a second: median %.1f s over the life (%zu), %.1f s in the second half (%zu)\n", med(all), all.size(), med(alll), alll.size());
    { std::vector<double> s = shares; std::sort(s.begin(), s.end()); std::printf("  the planner's share of the time the pole is beyond 45 degrees, by brain, sorted:"); for (double v : s) std::printf(" %.2f", v); std::printf("\n  brains with a share above 0.95%s: %d\n", arb == 1 ? " or below 0.05" : "", stuck); }
    { double bn = 0, sb = 0, sy = 0, sbb = 0, syy = 0, sby = 0; for (auto const& r : out) { bn += r.bn; sb += r.sb; sy += r.sy; sbb += r.sbb; syy += r.syy; sby += r.sby; }
        const double mb = bn ? sb / bn : 0, my = bn ? sy / bn : 0, vb = bn ? sbb / bn - mb * mb : 0, vy = bn ? syy / bn - my * my : 0, c = (vb > 0 && vy > 0) ? (sby / bn - mb * my) / std::sqrt(vb * vy) : 0;
        std::printf("  the planner's bid while the pole is down, second half: mean %.3f; the holder's bid over the 2 s after: mean %.3f; correlation %.3f\n", mb, my, c); }
    if (per_seed) for (int s = 0; s < seeds; ++s) { auto const& r = out[s];
        std::printf("    seed %2d: held %.3f, 5 s holds %d (second half %d), first hold %.1f s, hang to hold median %.1f s (second half %.1f s), planner's share while down %.2f, of all %.2f, hand-overs a minute %.1f, arrivals %.0f passed %.0f, situations %d\n", s, r.upright, r.knocks, r.knocks_late, r.first_hold,
                    med(r.to_hold), med(r.to_hold_late), r.down > 0 ? r.down_planner / r.down : 0, r.planner / std::max(1.0, r.minutes * 3000), r.hand_overs / std::max(1e-9, r.minutes), r.hold.n, r.hold.lo_n, r.nodes);
        std::printf("             hanging and slow %.2f of the life: holder's bid %.3f, planner's bid %.3f, margin %.3f, planner leads by the margin on %.3f of those ticks\n", r.hn / std::max(1.0, r.minutes * 3000), r.h_hold / std::max(1.0, r.hn), r.h_plan / std::max(1.0, r.hn), r.h_margin / std::max(1.0, r.hn), r.h_lead / std::max(1.0, r.hn)); }
    return 0;
}
