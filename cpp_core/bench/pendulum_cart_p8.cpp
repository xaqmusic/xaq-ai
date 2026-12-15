// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart, stage P8: no random phase.  Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md §11.19.
//
// One life per seed, from power-on with the pole hanging, graded on the same clock for every arm:
//
//   babble N   the brain moves the cart at random for N seconds, a hand stills the pole, then the brain has the cart
//              (the run of stages P5 to P7)
//   explore S  the brain has the cart from the first tick; each tick it draws its rules from their own uncertainty,
//              scaled by S, and acts on the draw (PendulumCartBrainOptions::explore)
//
// Per life: when the pole was first held (within 10 degrees for a second), counted from power-on; the share of time
// within 10 degrees in each stretch of the life; the mean squared command (effort); the times the cart reached an end
// of the rail; and, for the explore arms, how far from the best the choices were.
//
//   pendulum_cart_p8 [--seeds 20] [--seconds 240] [--babble 60,12] [--explore 1] [--tap 0] [--tap-from 70] [--length0 0.30]
//                    [--length1 0 --length-at 150] [--relearn 0] [--horizon 32] [--reach-level 0] [--reach-spike 0] [--per-seed] [--jobs N]

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include "ogma/body/PendulumCartBrain.hpp"

using namespace ogma::body;

namespace {

struct Cfg {
    int seeds = 20, jobs = 0, horizon = 32, candidates = 400; double seconds = 240, tap = 0, tap_from = 70, length0 = 0.30, length1 = 0, length_at = 150;
    double relearn = 0, reach_level = 0, reach_spike = 0, disturbance = 0.3; bool per_seed = false, still = true, given = false; int scale_self = 0; double gv[3] = {1.2, 15.0, 0.05};
};
struct ArmDef { bool explore; double v; std::string name; };

constexpr int NW = 6;                                             // stretches of the life
const double kEdges[NW + 1] = {0, 15, 30, 60, 120, 180, 1e9};

struct Out { double first = -1, band[NW] = {}, effort[NW] = {}, share[NW] = {}, last = 0, stops = 0, stops_early = 0, spread[3] = {}; int n[NW] = {}; };

Out run(Cfg const& c, ArmDef const& a, int seed) {
    PendulumCartParams p; p.disturbance = c.disturbance; p.pole_length = c.length0;
    PendulumCartBrainOptions o; o.horizon = c.horizon; o.candidates = c.candidates; o.rate_up_only = true; o.relearn = c.relearn;
    o.reach_level = c.reach_level; o.reach_spike = c.reach_spike; o.reach_fresh = c.reach_level > 0; o.explore = a.explore ? a.v : 0.0;
    o.scale_self = c.scale_self;
    if (c.given && a.explore) { for (int i = 0; i < 3; ++i) o.scale_given[i] = c.gv[i]; }
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), T = static_cast<int>(c.seconds * hz);
    PendulumCartBrainSession bs; bs.configure(p, static_cast<uint64_t>(seed), o);
    if (a.explore) bs.begin_exploring();
    else bs.begin(static_cast<int>(a.v * hz), false, PendulumCartDriver::Brain, PendulumCartController::Rest, c.still);
    Out out; int run_len = 0, taps = 0; const int last0 = T - 120 * hz; int last_n = 0;
    for (int t = 0; t < T; ++t) {
        const double sec = t * p.tick_dt;
        if (c.tap > 0 && sec >= c.tap_from && (t - static_cast<int>(c.tap_from * hz)) % static_cast<int>(c.tap * hz) == 0) bs.tap((taps++ % 2) ? 3.0 : -3.0);
        if (c.length1 > 0 && t == static_cast<int>(c.length_at * hz)) bs.set_pole_length(c.length1);
        const double sent = bs.tick();
        auto const& s = bs.session().rig().truth();
        const bool band = std::abs(wrap_pi(s.theta)) < 10.0 * M_PI / 180.0;
        run_len = band ? run_len + 1 : 0;
        if (run_len == hz && out.first < 0) out.first = (t + 1 - hz) * p.tick_dt;
        int w = 0; while (w < NW - 1 && sec >= kEdges[w + 1]) ++w;
        out.band[w] += band; out.effort[w] += sent * sent; out.share[w] += bs.brain().explore_share(); ++out.n[w];
        if (t >= last0) { out.last += band; ++last_n; }
        if (t == 30 * hz) out.stops_early = static_cast<double>(bs.session().rig().stop_hits());
    }
    for (int w = 0; w < NW; ++w) if (out.n[w]) { out.band[w] *= 100.0 / out.n[w]; out.effort[w] /= out.n[w]; out.share[w] /= out.n[w]; }
    out.last *= 100.0 / std::max(1, last_n); out.stops = static_cast<double>(bs.session().rig().stop_hits());
    for (int i = 0; i < 3; ++i) out.spread[i] = bs.brain().spread(i);
    return out;
}

std::vector<std::string> split(std::string const& s) { std::vector<std::string> o; size_t i = 0; while (i <= s.size()) { size_t j = s.find(',', i); if (j == std::string::npos) j = s.size(); if (j > i) o.push_back(s.substr(i, j - i)); i = j + 1; } return o; }
double pct(std::vector<double> v, double q) { if (v.empty()) return -1; std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, static_cast<size_t>(q * v.size()))]; }

}  // namespace

int main(int argc, char** argv) {
    Cfg c; std::string babble_s = "60,12", explore_s = "1";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? argv[++i] : "0"; };
        if (a == "--seeds") c.seeds = std::atoi(val());
        else if (a == "--seconds") c.seconds = std::atof(val());
        else if (a == "--babble") babble_s = val();
        else if (a == "--explore") explore_s = val();
        else if (a == "--tap") c.tap = std::atof(val());
        else if (a == "--tap-from") c.tap_from = std::atof(val());
        else if (a == "--length0") c.length0 = std::atof(val());
        else if (a == "--length1") c.length1 = std::atof(val());
        else if (a == "--length-at") c.length_at = std::atof(val());
        else if (a == "--relearn") c.relearn = std::atof(val());
        else if (a == "--horizon") c.horizon = std::atoi(val());
        else if (a == "--candidates") c.candidates = std::atoi(val());
        else if (a == "--reach-level") c.reach_level = std::atof(val());
        else if (a == "--reach-spike") c.reach_spike = std::atof(val());
        else if (a == "--disturbance") c.disturbance = std::atof(val());
        else if (a == "--no-still") c.still = false;
        else if (a == "--given") c.given = true;
        else if (a == "--given-values") { auto v = split(val()); for (int k = 0; k < 3 && k < static_cast<int>(v.size()); ++k) c.gv[k] = std::atof(v[k].c_str()); c.given = true; }
        else if (a == "--scale") { const std::string v = val(); c.given = v == "given"; c.scale_self = v == "life" ? 1 : v == "none" ? 2 : 0; }
        else if (a == "--per-seed") c.per_seed = true;
        else if (a == "--jobs") c.jobs = std::atoi(val());
    }
    std::vector<ArmDef> arms;
    for (auto const& s : split(babble_s)) if (s != "none") arms.push_back({false, std::atof(s.c_str()), "babble " + s + " s"});
    for (auto const& s : split(explore_s)) if (s != "none") arms.push_back({true, std::atof(s.c_str()), "explore x " + s});
    const int jobs = c.jobs > 0 ? c.jobs : std::max(1u, std::thread::hardware_concurrency());
    std::printf("PENDULUM CART, STAGE P8: a life from power-on.  %d seeds, %.0f s, pole %.2f m", c.seeds, c.seconds, c.length0);
    if (c.length1 > 0) std::printf(" then %.2f m from %.0f s", c.length1, c.length_at);
    std::printf(", disturbance %.2f, look-ahead %d, re-learning %.2f, reach level %.0f (spike %.0f)\n", c.disturbance, c.horizon, c.relearn, c.reach_level, c.reach_spike);
    if (c.tap > 0) std::printf("  a tap of 3 rad/s, alternating, every %.0f s from %.0f s\n", c.tap, c.tap_from);

    std::vector<std::vector<Out>> res(arms.size(), std::vector<Out>(c.seeds));
    struct Job { size_t a; int seed; std::future<Out> f; }; std::vector<Job> q; size_t next = 0;
    std::vector<std::pair<size_t, int>> todo; for (size_t a = 0; a < arms.size(); ++a) for (int s = 0; s < c.seeds; ++s) todo.emplace_back(a, s);
    while (next < todo.size() || !q.empty()) {
        while (next < todo.size() && static_cast<int>(q.size()) < jobs) { auto [a, s] = todo[next++]; q.push_back(Job{a, s, std::async(std::launch::async, run, std::cref(c), std::cref(arms[a]), s)}); }
        res[q.front().a][q.front().seed] = q.front().f.get(); q.erase(q.begin());
    }

    std::printf("\n  %-16s | first hold from power-on, s  | within 10 deg, %% of each stretch of the life               | last 120 s      | rail ends\n", "");
    std::printf("  %-16s | median   worst   never      |   0-15  15-30  30-60 60-120 120-180   180+ | mean   lost     | 0-30 s   life\n", "");
    for (size_t a = 0; a < arms.size(); ++a) {
        std::vector<double> first; int never = 0, lost = 0; double band[NW] = {}, last = 0, stops = 0, early = 0;
        for (auto const& o : res[a]) { if (o.first < 0) ++never; else first.push_back(o.first); for (int w = 0; w < NW; ++w) band[w] += o.band[w] / c.seeds; last += o.last / c.seeds; lost += o.last < 50.0; stops += o.stops / c.seeds; early += o.stops_early / c.seeds; }
        std::printf("  %-16s | %6.1f  %6.1f  %3d/%-3d    | %6.1f %6.1f %6.1f %6.1f %6.1f %6.1f | %5.1f  %2d/%-3d  | %6.1f %6.1f\n", arms[a].name.c_str(), pct(first, 0.5), pct(first, 1.0), never, c.seeds,
                    band[0], band[1], band[2], band[3], band[4], band[5], last, lost, c.seeds, early, stops);
    }
    std::printf("\n  %-16s | mean squared command, (m/s^2)^2, by stretch                | choice's distance from the best (0 best, 1 at random) | error scales at the end\n", "");
    std::printf("  %-16s |   0-15  15-30  30-60 60-120 120-180   180+ |   0-15  15-30  30-60 60-120 120-180   180+ | 1-cos  rate^2    cart\n", "");
    for (size_t a = 0; a < arms.size(); ++a) {
        double ef[NW] = {}, sh[NW] = {}, sp[3] = {};
        for (auto const& o : res[a]) { for (int w = 0; w < NW; ++w) { ef[w] += o.effort[w] / c.seeds; sh[w] += o.share[w] / c.seeds; } for (int i = 0; i < 3; ++i) sp[i] += o.spread[i] / c.seeds; }
        std::printf("  %-16s | %6.1f %6.1f %6.1f %6.1f %6.1f %6.1f | %6.3f %6.3f %6.3f %6.3f %6.3f %6.3f | %5.3f %7.2f %7.4f\n", arms[a].name.c_str(), ef[0], ef[1], ef[2], ef[3], ef[4], ef[5], sh[0], sh[1], sh[2], sh[3], sh[4], sh[5], sp[0], sp[1], sp[2]);
    }
    if (c.per_seed) for (size_t a = 0; a < arms.size(); ++a) for (int s = 0; s < c.seeds; ++s) { auto const& o = res[a][s]; std::printf("    %-16s seed %2d: first hold %6.1f s, last 120 s %5.1f %%, rail ends %.0f\n", arms[a].name.c_str(), s, o.first, o.last, o.stops); }
    std::printf("  first hold: the start of the first second spent within 10 degrees, counted from power-on (a babble arm cannot hold before its babble ends).  lost: under half of the last 120 s within 10 degrees.\n");
    return 0;
}
