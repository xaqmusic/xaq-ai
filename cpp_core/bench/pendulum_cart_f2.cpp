// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart, stage F2 (plan §14.7): the planner alone, in shadow, on the single pole.
//
// The run is stage F1's: babble, then the brain has the cart from hanging; with --knock S a hand lets the pole hang
// again once it has been read upright for S seconds.  Beside it, sending nothing: the holder's outlook (stage F1's
// instrument, a rule per situation) and the planner (PendulumCartPlanner), which reads the state, the command sent and
// the holder's outlook.
//
//   pendulum_cart_f2 [--seeds 20] [--seconds 3660] [--warm 60] [--babble 60] [--disturbance 0.3] [--horizon 25]
//                    [--rate everywhere|up] [--within 100] [--mie 0.1] [--plan_mie 0.1] [--gamma 0.97] [--knock 5]
//                    [--watch_babble 0|1] [--jobs 8] [--per-seed]

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "ogma/body/PendulumCartBrain.hpp"
#include "ogma/body/PendulumCartOutlook.hpp"
#include "ogma/body/PendulumCartPlanner.hpp"

using namespace ogma::body;

namespace {
struct Arrival { double v[4], w[4]; int steps = 0, best = 0; double y = -1; bool late = false; };
struct Quarter { double n = 0, known = 0, p_cmd = 0, p_count = 0, hit_cmd = 0, hit_count = 0, best = 0; };
struct Out { Quarter q[4]; std::vector<Arrival> arr; PendulumCartPlanner::Route route; int nodes = 0, edges = 0, holder_nodes = 0; double upright = 0, hang_value = 0, hang_goal = 0, hang_worth = 0; PendulumCartOutlook::Score hold; PendulumCartPlanner::Roll roll[2][2][4]; double true_n[2][4] = {}, true_deg[2][4] = {}; };

Out run(int seed, double seconds, double warm_s, double babble, double disturbance, PendulumCartBrainOptions o, int within, double mie, double plan_mie, double gamma, double knock, bool watch_babble, int roll, bool borrow) {
    PendulumCartParams p; p.disturbance = disturbance;
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TB = static_cast<int>(babble * hz), TR = static_cast<int>(seconds * hz);
    PendulumCartBrainSession bs; bs.configure(p, static_cast<uint64_t>(seed), o);
    bs.begin(TB, false, PendulumCartDriver::Brain, PendulumCartController::Rest, true);
    PendulumCartOutlook rule(mie, within, false, true);
    PendulumCartPlanner plan(plan_mie, gamma); plan.set_roll(roll); plan.set_borrow(borrow);
    auto read = [&](double* z) { auto const& b = bs.brain(); z[0] = std::sin(b.theta()); z[1] = std::cos(b.theta()); z[2] = b.rate(); z[3] = b.x(); z[4] = b.v(); };
    auto cmd = [&]() { return bs.brain().sent() / p.accel_max; };
    for (int t = 0; t < hz + TB; ++t) {
        bs.tick(); double z[5]; read(z); rule.spread_sample(z);
        if (t < (hz + TB) / 2) plan.spread_sample(z); else if (watch_babble) plan.observe(z, cmd(), 0.0, false);
    }
    if (watch_babble) plan.handled();
    const int warm = static_cast<int>(warm_s * hz);
    Out r; bool was_far = true; int64_t ups = 0; int held_for = 0, last_hand = -1;
    std::vector<float> vh(TR, 0.0f), wh(TR, 0.0f); std::vector<int64_t> pt(TR, 0);
    std::unordered_map<int, int> hang_ticks; std::vector<int> arr_t;
    // the yardstick for section 5 (an instrument: the true model, without the room's pushes, started from the brain's
    // own reading 3 s ago and given the commands that were sent)
    struct Rd { double th, om, x, v, u; }; std::vector<Rd> rd(TR); PendulumCartParams quiet = p; quiet.disturbance = 0.0;
    for (int t = 0; t < TR; ++t) {
        if (knock > 0 && held_for >= static_cast<int>(knock * hz)) { bs.hang(); rule.handled(); plan.handled(); held_for = 0; was_far = true; last_hand = t; }
        bs.tick();
        double z[5]; read(z);
        const double a = std::abs(std::atan2(z[0], z[1]));
        const bool up = a < 10.0 * M_PI / 180.0 && std::abs(z[2]) < 1.0; ups += up; held_for = up ? held_for + 1 : 0;
        if (t < warm) { if (a > M_PI / 4) was_far = true; else if (a < 10.0 * M_PI / 180.0) was_far = false; continue; }
        rule.observe(z, up); plan.set_late(2 * (t - warm) >= TR - warm);
        const int node = plan.observe(z, cmd(), rule.outlook(), true);
        rd[t] = Rd{std::atan2(z[0], z[1]), z[2], z[3], z[4], bs.brain().sent()};
        if (roll > 0 && t % 25 == 0 && t - 150 >= warm && t - 150 > last_hand && 2 * (t - warm) >= TR - warm) {
            const int t0 = t - 150; PendulumCart rig(quiet); rig.reset(rd[t0].th, rd[t0].om, rd[t0].x, rd[t0].v);
            const bool moving = std::abs(rd[t0].om) >= 1.0; bool away = std::cos(rd[t0].th) <= 0.7071; int k = 0;
            for (int j = 1; j <= 150; ++j) { rig.step(rd[t0 + j].u); if (std::cos(rd[t0 + j].th) > 0.7071) away = false;
                if (j == PendulumCartPlanner::kHorizon[k]) { double da = rig.truth().theta - rd[t0 + j].th; da = std::atan2(std::sin(da), std::cos(da));
                    for (int c = 0; c < 2; ++c) if (c == 0 || (moving && away)) { r.true_n[c][k] += 1; r.true_deg[c][k] += std::abs(da) * 180.0 / M_PI; } ++k; } }
        }
        vh[t] = static_cast<float>(plan.value()); wh[t] = static_cast<float>(plan.worth()); pt[t] = plan.tick();
        if (a > 0.75 * M_PI && std::abs(z[2]) < 1.0 && node >= 0) ++hang_ticks[node];   // hanging and slow: a pass through the bottom at speed is not hanging
        if (a > M_PI / 4) was_far = true;
        else if (was_far && a < 10.0 * M_PI / 180.0) {
            was_far = false; const int tag = static_cast<int>(r.arr.size()); Arrival q; q.late = 2 * (t - warm) >= TR - warm;
            for (int k = 0; k < 4; ++k) { const int tt = t - 50 * (3 - k); q.v[k] = (tt >= warm && tt > last_hand) ? vh[tt] : -1.0; q.w[k] = (tt >= warm && tt > last_hand) ? wh[tt] : -1.0; }
            r.arr.push_back(q); arr_t.push_back(t); rule.probe(tag);
        }
    }
    for (auto const& pr : rule.probe_pairs()) r.arr[pr.tag].y = pr.y;
    // steps: by quarter of the watched life, and the 2 s before each arrival
    auto const& st = plan.steps(); const int64_t t0 = st.empty() ? 0 : st.front().tick, t1 = plan.tick();
    for (auto const& s : st) { Quarter& q = r.q[std::min<int64_t>(3, 4 * (s.tick - t0) / std::max<int64_t>(1, t1 - t0 + 1))];
        q.n += 1; if (s.known) { q.known += 1; q.p_cmd += s.p_cmd; q.p_count += s.p_count; q.hit_cmd += s.hit_cmd; q.hit_count += s.hit_count; q.best += s.best; } }
    { size_t i = 0; for (size_t k = 0; k < arr_t.size(); ++k) { const int64_t hi = pt[arr_t[k]], lo = hi - 100;
        while (i < st.size() && st[i].tick <= lo) ++i;
        for (size_t j = i; j < st.size() && st[j].tick <= hi; ++j) if (st[j].known) { ++r.arr[k].steps; r.arr[k].best += st[j].best; } } }
    int hang = -1, most = 0; for (auto const& kv : hang_ticks) if (kv.second > most) { most = kv.second; hang = kv.first; }
    r.route = plan.route(hang); r.hang_value = plan.value_of(hang); r.hang_goal = plan.goal_of(hang); r.hang_worth = plan.worth_of(hang);
    r.nodes = plan.nodes(); r.edges = plan.edges(); r.holder_nodes = rule.nodes(); r.upright = static_cast<double>(ups) / TR; r.hold = rule.score_probe(); for (int h = 0; h < 2; ++h) for (int k = 0; k < 4; ++k) for (int c = 0; c < 2; ++c) r.roll[h][c][k] = plan.roll(k, h == 1, c == 1);
    return r;
}
}  // namespace

int main(int argc, char** argv) {
    int seeds = 20, within = 100, jobs = 8; double seconds = 3660, warm = 60, babble = 60, disturbance = 0.3, mie = 0.1, plan_mie = 0.1, gamma = 0.97, knock = 5;
    PendulumCartBrainOptions o; bool per_seed = false, watch_babble = false, borrow = false; int roll = 0;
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
        else if (a == "--gamma") gamma = std::atof(val());
        else if (a == "--knock") knock = std::atof(val());
        else if (a == "--watch_babble") watch_babble = std::atoi(val()) != 0;
        else if (a == "--borrow") borrow = std::atoi(val()) != 0;
        else if (a == "--roll") roll = std::atoi(val());
        else if (a == "--jobs") jobs = std::atoi(val());
        else if (a == "--per-seed") per_seed = true;
    }
    std::printf("PENDULUM CART, STAGE F2: the planner in shadow.  %d seeds from hanging, %.0f s of babble, %.0f s acting (first %.0f s unwatched), disturbance %.2f\n", seeds, babble, seconds, warm, disturbance);
    std::printf("  driver: horizon %d ticks, stillness asked %s; hung again after %.0f s upright.  holder's outlook: next %d ticks, situations at %.2f.  planner: situations at %.2f, %.2f a step, babble watched %d\n",
                o.horizon, o.rate_up_only ? "only as far as the pole is up" : "everywhere", knock, within, mie, plan_mie, gamma, watch_babble ? 1 : 0);
    std::vector<Out> out(seeds); int next = 0; std::mutex m; std::vector<std::thread> th;
    for (int j = 0; j < std::max(1, jobs); ++j) th.emplace_back([&]() { for (;;) { int s; { std::lock_guard<std::mutex> g(m); if (next >= seeds) return; s = next++; } out[s] = run(s, seconds, warm, babble, disturbance, o, within, mie, plan_mie, gamma, knock, watch_babble, roll, borrow); } });
    for (auto& t : th) t.join();

    double nodes = 0, edges = 0, up = 0; PendulumCartOutlook::Score H;
    for (auto const& r : out) { nodes += r.nodes; edges += r.edges; up += r.upright; H.n += r.hold.n; H.hi_n += r.hold.hi_n; H.lo_n += r.hold.lo_n; }
    std::printf("\n  upright %.3f of the time; arrivals %.0f (held %.0f, passed %.0f); planner %.0f situations and %.0f edges a brain\n", up / seeds, H.n, H.hi_n, H.lo_n, nodes / seeds, edges / seeds);

    std::printf("\n  1. the next situation, forecast before the step is learned, by quarter of the watched life (steps out of a situation with at least one edge)\n");
    std::printf("     quarter   steps a brain   had an edge   p(came) with command   by counts alone   first choice right: with command   by counts   driver took the planner's best edge\n");
    for (int k = 0; k < 4; ++k) { Quarter q; for (auto const& r : out) { q.n += r.q[k].n; q.known += r.q[k].known; q.p_cmd += r.q[k].p_cmd; q.p_count += r.q[k].p_count; q.hit_cmd += r.q[k].hit_cmd; q.hit_count += r.q[k].hit_count; q.best += r.q[k].best; }
        const double d = std::max(1.0, q.known);
        std::printf("     %d         %8.0f        %.3f         %.3f                  %.3f             %.3f                              %.3f       %.3f\n", k + 1, q.n / seeds, q.known / std::max(1.0, q.n), q.p_cmd / d, q.p_count / d, q.hit_cmd / d, q.hit_count / d, q.best / d); }
    { int lift = 0; for (auto const& r : out) lift += r.q[3].p_cmd > r.q[3].p_count; std::printf("     last quarter: the command raises p(came) in %d of %d brains\n", lift, seeds); }

    auto rank = [](std::vector<std::pair<double, int>> const& v) { double h = 0, l = 0, w = 0; for (auto const& a : v) (a.second ? h : l) += 1;
        if (h == 0 || l == 0) return 0.5; for (auto const& a : v) if (a.second) for (auto const& b : v) if (!b.second) w += a.first > b.first ? 1.0 : a.first == b.first ? 0.5 : 0.0; return w / (h * l); };
    std::printf("\n  2. the planner's value before an arrival (arrivals whose look-back does not straddle a knock-down)\n");
    std::printf("     seconds before   arrivals   mean value: held   passed   ranks held over passed: whole life   second half\n");
    for (int k = 0; k < 4; ++k) { std::vector<std::pair<double, int>> all, late; double sh = 0, nh = 0, sl = 0, nl = 0;
        for (auto const& r : out) for (auto const& a : r.arr) if (a.y >= 0 && a.v[k] >= 0) { const int held = a.y >= 0.8; all.push_back({a.v[k], held}); if (a.late) late.push_back(all.back()); (held ? sh : sl) += a.v[k]; (held ? nh : nl) += 1; }
        std::printf("     %d                %6zu     %.3f              %.3f    %.3f                                %.3f\n", 3 - k, all.size(), nh ? sh / nh : 0, nl ? sl / nl : 0, rank(all), rank(late)); }
    { int rising = 0, counted = 0; for (auto const& r : out) { double s[4] = {}, n[4] = {}; for (auto const& a : r.arr) if (a.y >= 0.8) for (int k = 0; k < 4; ++k) if (a.v[k] >= 0) { s[k] += a.v[k]; n[k] += 1; }
            if (n[0] >= 5) { ++counted; rising += s[0] / n[0] < s[1] / n[1] && s[1] / n[1] < s[2] / n[2] && s[2] / n[2] < s[3] / n[3]; } }
        std::printf("     held arrivals: the mean value rises at every second (3 < 2 < 1 < 0) in %d of %d brains with five or more\n", rising, counted); }

    std::printf("     the same for the worth (what the holder's bid went on to be after the planner was in the situation)\n");
    for (int k = 0; k < 4; ++k) { std::vector<std::pair<double, int>> all, late; double sh = 0, nh = 0, sl = 0, nl = 0;
        for (auto const& r : out) for (auto const& a : r.arr) if (a.y >= 0 && a.w[k] >= 0) { const int held = a.y >= 0.8; all.push_back({a.w[k], held}); if (a.late) late.push_back(all.back()); (held ? sh : sl) += a.w[k]; (held ? nh : nl) += 1; }
        std::printf("     %d                %6zu     %.3f              %.3f    %.3f                                %.3f\n", 3 - k, all.size(), nh ? sh / nh : 0, nl ? sl / nl : 0, rank(all), rank(late)); }
    { std::printf("     at hanging and slow, worth (holder's bid there), by brain:"); for (auto const& r : out) std::printf(" %.2f (%.2f)", r.hang_worth, r.hang_goal); std::printf("\n"); }
    std::printf("\n  3. the route from hanging at the end of the life (the situation most visited beyond 135 degrees and under 1 rad/s)\n");
    { int above = 0, looped = 0, none = 0, inband = 0; std::vector<double> secs, ends, vals, steps;
        for (auto const& r : out) { if (r.route.steps == 0) ++none; if (r.route.looped) ++looped; if (r.route.end > 0.5 && !r.route.looped) ++above; const double s = r.route.ticks / 50.0; if (s >= 1.5 && s <= 6.0 && !r.route.looped && r.route.steps > 0) ++inband;
            secs.push_back(s); ends.push_back(r.route.end); vals.push_back(r.hang_value); steps.push_back(r.route.steps); }
        auto med = [](std::vector<double> v) { std::sort(v.begin(), v.end()); return v.empty() ? 0.0 : v[v.size() / 2]; };
        std::printf("     median: %.0f situations, %.1f s, holder's bid at its end %.2f, value at hanging %.3f\n", med(steps), med(secs), med(ends), med(vals));
        std::printf("     ends at a bid above 0.5 in %d of %d brains; between 1.5 and 6 s in %d; circles in %d; no route in %d\n", above, seeds, inband, looped, none); }

    std::printf("\n  4. the share of steps in the 2 s before an arrival on which the driver took the planner's best edge\n");
    { double bh = 0, nh = 0, bl = 0, nl = 0; std::vector<std::pair<double, int>> v;
        for (auto const& r : out) for (auto const& a : r.arr) if (a.y >= 0 && a.steps > 0) { const int held = a.y >= 0.8; (held ? bh : bl) += a.best; (held ? nh : nl) += a.steps; if (a.late) v.push_back({static_cast<double>(a.best) / a.steps, held}); }
        std::printf("     before held arrivals %.3f, before passed %.3f; the share ranks held over passed at %.3f (second half)\n", nh ? bh / nh : 0, nl ? bl / nl : 0, rank(v)); }

    if (roll > 0) {
        std::printf("\n  5. the planner's rule per situation, rolled on the commands that were sent (%d ticks a step; a step is learned only once it is 3 s old; rules borrowed %d)\n", roll, borrow ? 1 : 0);
        std::printf("     half   seconds ahead   rolls    angle error (mean, degrees)   cosine: error removed against the state held still   against its spread   upright (within 10 degrees) called: of those that were   of those called   a rule missing on the way\n");
        for (int c = 0; c < 2; ++c) { std::printf("     %s\n", c ? "rolls that start with the pole above 1 rad/s, find a rule at every step, and whose real pole stays beyond 45 degrees of upright" : "all rolls");
        for (int h = 0; h < 2; ++h) for (int k = 0; k < 4; ++k) { PendulumCartPlanner::Roll t; int better = 0;
            for (auto const& r : out) { auto const& q = r.roll[h][c][k]; t.n += q.n; t.se += q.se; t.se_still += q.se_still; t.sum_y += q.sum_y; t.sum_y2 += q.sum_y2; t.abs_deg += q.abs_deg; t.tp += q.tp; t.fp += q.fp; t.fn += q.fn; t.tn += q.tn; t.no_rule += q.no_rule; better += q.skill_spread() > 0; }
            std::printf("     %d      %.1f             %7.0f  %6.1f                        %6.3f                                               %6.3f (above 0 in %2d brains)   %.3f   %.3f   %.3f\n", h + 1, PendulumCartPlanner::kHorizon[k] / 50.0, t.n, t.n ? t.abs_deg / t.n : 0, t.skill_still(), t.skill_spread(), better,
                        t.tp + t.fn > 0 ? t.tp / (t.tp + t.fn) : 0, t.tp + t.fp > 0 ? t.tp / (t.tp + t.fp) : 0, t.n ? t.no_rule / t.n : 0); } }
        std::printf("     yardstick, the true model without the room's pushes, from the brain's reading, second half: mean angle error in degrees at 0.5, 1, 2, 3 s\n");
        for (int c = 0; c < 2; ++c) { std::printf("       %s:", c ? "rolls that start above 1 rad/s and stay beyond 45 degrees" : "all rolls");
            for (int k = 0; k < 4; ++k) { double n = 0, d = 0; for (auto const& r : out) { n += r.true_n[c][k]; d += r.true_deg[c][k]; } std::printf("  %.1f (%.0f)", n ? d / n : 0, n); if (k == 3) std::printf("\n"); } }
    }
    if (per_seed) for (int s = 0; s < seeds; ++s) { auto const& r = out[s];
        std::printf("    seed %2d: upright %.3f, arrivals %zu, situations %d, edges %d, route %d steps %.1f s end %.2f%s, value at hanging %.3f (holder's bid there %.3f), last quarter first choice %.3f\n", s, r.upright, r.arr.size(), r.nodes, r.edges,
                    r.route.steps, r.route.ticks / 50.0, r.route.end, r.route.looped ? " (circles)" : "", r.hang_value, r.hang_goal, r.q[3].hit_cmd / std::max(1.0, r.q[3].known)); }
    return 0;
}
