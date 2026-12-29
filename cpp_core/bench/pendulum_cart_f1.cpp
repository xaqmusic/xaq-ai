// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart, stage F1 (plan §14.6): the holder's outlook as an instrument, on the single pole.
//
// The run is stage P5's (pendulum_cart_p4 --start hanging): babble, then the brain has the cart and nothing resets the
// rig.  Beside it, reading only what the brain reads and sending nothing, two memories of what followed each situation
// (PendulumCartOutlook): one over the whole state, and a control over the angle only.  Scored: the outlook against the
// base rate over all entries, and at arrivals (the reading comes within 10 degrees of upright having been beyond 45).
//
//   pendulum_cart_f1 [--seeds 20] [--seconds 600] [--babble 60] [--disturbance 0.3] [--horizon 25] [--rate everywhere|up]
//                    [--within 100] [--mie 0.3] [--knock 0] [--jobs 8] [--per-seed]

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ogma/body/PendulumCartBrain.hpp"
#include "ogma/body/PendulumCartOutlook.hpp"

using namespace ogma::body;

namespace {
struct Arr { double z[5]; }; 
struct Out { PendulumCartOutlook::Score all[3], arr[3]; int nodes[3] = {0, 0, 0}; double upright = 0; int arrivals = 0; std::vector<Arr> at; std::vector<PendulumCartOutlook::Pair> pairs[3]; double scale[5] = {}; };
struct Opt { bool acting_spread = false, arrival_own = false; double warm = 0, prior = 10; };

Out run(int seed, double seconds, double babble, double disturbance, PendulumCartBrainOptions o, int within, double mie, double knock, Opt const& x) {
    PendulumCartParams p; p.disturbance = disturbance;
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TB = static_cast<int>(babble * hz), TR = static_cast<int>(seconds * hz);
    PendulumCartBrainSession bs; bs.configure(p, static_cast<uint64_t>(seed), o);
    bs.begin(TB, false, PendulumCartDriver::Brain, PendulumCartController::Rest, true);
    PendulumCartOutlook full(mie, within, false), angle(mie, within, true), rule(mie, within, false, true);
    auto read = [&](double* z) { auto const& b = bs.brain(); z[0] = std::sin(b.theta()); z[1] = std::cos(b.theta()); z[2] = b.rate(); z[3] = b.x(); z[4] = b.v(); };
    full.set_arrival_own(x.arrival_own); angle.set_arrival_own(x.arrival_own); rule.set_arrival_own(x.arrival_own);
    full.set_arrival_prior(x.prior); angle.set_arrival_prior(x.prior); rule.set_arrival_prior(x.prior);
    for (int t = 0; t < hz + TB; ++t) { bs.tick(); double z[5]; read(z); if (!x.acting_spread) { full.spread_sample(z); angle.spread_sample(z); rule.spread_sample(z); } }
    const int warm = static_cast<int>(x.warm * hz);
    Out r; bool was_far = true; int64_t ups = 0;
    int held_for = 0;
    for (int t = 0; t < TR; ++t) {
        // --knock S: once the brain has read the pole as upright for S seconds, a hand lets it hang again (a scaffold,
        // so that a life holds many arrivals; the brain is told only that it was handled)
        if (knock > 0 && held_for >= static_cast<int>(knock * hz)) { bs.hang(); full.handled(); angle.handled(); rule.handled(); held_for = 0; was_far = true; }
        bs.tick();
        double z[5]; read(z);
        const double a = std::abs(std::atan2(z[0], z[1]));
        const bool up = a < 10.0 * M_PI / 180.0 && std::abs(z[2]) < 1.0; ups += up; held_for = up ? held_for + 1 : 0;
        if (std::getenv("F1_DUMP")) { static std::mutex um; std::lock_guard<std::mutex> g(um); std::fprintf(stderr, "UP %d %d %d\n", seed, t, up ? 1 : 0); }
        // --warm W: the first W acting seconds are not scored; with --spread acting the spreads are taken over them
        if (t < warm) { if (x.acting_spread) { full.spread_sample(z); angle.spread_sample(z); rule.spread_sample(z); } if (a > M_PI / 4) was_far = true; else if (a < 10.0 * M_PI / 180.0) was_far = false; continue; }
        full.observe(z, up); angle.observe(z, up); rule.observe(z, up);
        if (a > M_PI / 4) was_far = true;
        else if (was_far && a < 10.0 * M_PI / 180.0) { was_far = false; ++r.arrivals; if (std::getenv("F1_DUMP")) { static std::mutex dm; std::lock_guard<std::mutex> g(dm); std::fprintf(stderr, "ARR %d %d %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n", seed, t, std::atan2(z[0], z[1]), z[2], z[3], z[4], bs.brain().sent(), full.forecast_marked(), rule.outlook()); }
            const int tag = static_cast<int>(r.at.size()); Arr q; for (int i = 0; i < 5; ++i) q.z[i] = z[i]; r.at.push_back(q);
            full.probe(tag); angle.probe(tag); rule.probe(tag); }
    }
    r.all[0] = full.score_all(); r.all[1] = angle.score_all(); r.arr[0] = full.score_probe(); r.arr[1] = angle.score_probe();
    r.all[2] = rule.score_all(); r.arr[2] = rule.score_probe(); r.nodes[2] = rule.nodes();
    r.pairs[0] = full.probe_pairs(); r.pairs[1] = angle.probe_pairs(); r.pairs[2] = rule.probe_pairs();
    for (int i = 0; i < 5; ++i) r.scale[i] = full.spread(i);
    r.nodes[0] = full.nodes(); r.nodes[1] = angle.nodes(); r.upright = static_cast<double>(ups) / TR;
    return r;
}
}  // namespace

int main(int argc, char** argv) {
    int seeds = 20, within = 100, jobs = 8; double seconds = 600, babble = 60, disturbance = 0.3, mie = 0.3, knock = 0; PendulumCartBrainOptions o; bool per_seed = false; Opt x;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? argv[++i] : "0"; };
        if (a == "--seeds") seeds = std::atoi(val());
        else if (a == "--seconds") seconds = std::atof(val());
        else if (a == "--babble") babble = std::atof(val());
        else if (a == "--disturbance") disturbance = std::atof(val());
        else if (a == "--horizon") o.horizon = std::atoi(val());
        else if (a == "--rate") o.rate_up_only = std::string(val()) == "up";
        else if (a == "--within") within = std::atoi(val());
        else if (a == "--mie") mie = std::atof(val());
        else if (a == "--knock") knock = std::atof(val());
        else if (a == "--jobs") jobs = std::atoi(val());
        else if (a == "--per-seed") per_seed = true;
        else if (a == "--spread") x.acting_spread = std::string(val()) == "acting";
        else if (a == "--warm") x.warm = std::atof(val());
        else if (a == "--arrival_own") x.arrival_own = std::atoi(val()) != 0;
        else if (a == "--arrival_prior") x.prior = std::atof(val());
    }
    std::printf("PENDULUM CART, STAGE F1: the holder's outlook as an instrument.  %d seeds from hanging, %.0f s of babble, %.0f s acting, disturbance %.2f\n", seeds, babble, seconds, disturbance);
    std::printf("  brain: horizon %d ticks, stillness asked %s.  outlook: share of the next %d ticks read as upright; situations at min_insertion_error %.2f; hung again after %.0f s upright (0 = never)\n", o.horizon, o.rate_up_only ? "only as far as the pole is up" : "everywhere", within, mie, knock);
    std::vector<Out> out(seeds); int next = 0; std::mutex m; std::vector<std::thread> th;
    for (int j = 0; j < std::max(1, jobs); ++j) th.emplace_back([&]() { for (;;) { int s; { std::lock_guard<std::mutex> g(m); if (next >= seeds) return; s = next++; } out[s] = run(s, seconds, babble, disturbance, o, within, mie, knock, x); } });
    for (auto& t : th) t.join();
    const char* name[3] = {"whole state", "angle only ", "whole state, a rule per situation"};
    for (int k = 0; k < 3; ++k) {
        PendulumCartOutlook::Score A, P; int higher = 0, both = 0; double nodes = 0;
        auto add = [](PendulumCartOutlook::Score& t, PendulumCartOutlook::Score const& s) { t.n += s.n; t.se += s.se; t.se_base += s.se_base; t.sum_y += s.sum_y; t.hi_n += s.hi_n; t.hi_o += s.hi_o; t.lo_n += s.lo_n; t.lo_o += s.lo_o; };
        for (auto const& r : out) {
            add(A, r.all[k]); add(P, r.arr[k]); nodes += r.nodes[k];
            if (r.arr[k].hi_n >= 5 && r.arr[k].lo_n >= 5) { ++both; higher += r.arr[k].hi_o / r.arr[k].hi_n > r.arr[k].lo_o / r.arr[k].lo_n; }
        }
        std::printf("\n  %s  (%.0f situations a brain)\n", name[k], nodes / seeds);
        std::printf("    all entries: %.0f, mean of what followed %.3f; squared error %.4f against the base rate's %.4f: share removed %.3f\n", A.n, A.n ? A.sum_y / A.n : 0, A.n ? A.se / A.n : 0, A.n ? A.se_base / A.n : 0, A.skill());
        std::printf("    arrivals:    %.0f, held %.0f, passed %.0f; squared error %.4f against the arrival base rate's %.4f: share removed %.3f\n", P.n, P.hi_n, P.lo_n, P.n ? P.se / P.n : 0, P.n ? P.se_base / P.n : 0, P.skill());
        std::printf("                 outlook at held arrivals %.3f, at passed %.3f; held higher in %d of %d brains with five or more of each\n", P.hi_n ? P.hi_o / P.hi_n : 0, P.lo_n ? P.lo_o / P.lo_n : 0, higher, both);
    }
    // how well a number at the arrival ranks a held arrival (what followed >= 0.8) over a passed one; 0.5 is chance
    auto rank = [](std::vector<std::pair<double, int>> v) { double h = 0, l = 0, w = 0; for (auto const& a : v) (a.second ? h : l) += 1;
        if (h == 0 || l == 0) return 0.5; for (auto const& a : v) if (a.second) for (auto const& b : v) if (!b.second) w += a.first > b.first ? 1.0 : a.first == b.first ? 0.5 : 0.0; return w / (h * l); };
    std::printf("\n  ranks held over passed, all arrivals pooled (and the mean over brains with five of each): spreads %s, first %.0f s unscored, arrivals learned on their own %d\n", x.acting_spread ? "from the acting life" : "from the babble", x.warm, x.arrival_own ? 1 : 0);
    { double m[5] = {}; for (auto const& r : out) for (int i = 0; i < 5; ++i) m[i] += r.scale[i] / seeds; std::printf("    spreads the readings are divided by, mean over brains: sine %.3f, cosine %.3f, pole rate %.3f rad/s, cart place %.4f m, cart rate %.3f m/s\n", m[0], m[1], m[2], m[3], m[4]); }
    for (int k = 0; k < 7; ++k) {
        const char* nm[7] = {"outlook, whole state", "outlook, angle only", "outlook, a rule per situation", "pole rate (slower)", "cart from the middle (nearer)", "cart rate (slower)", "the three readings, each over its median, summed"};
        std::vector<std::pair<double, int>> pool; double mean = 0; int nb = 0; double late_h = 0;
        std::vector<std::pair<double, int>> latep;
        // medians for the summed reading come from all arrivals pooled: an instrument's yardstick, not a forecast
        double med[3] = {1, 1, 1};
        if (k == 6) for (int j = 0; j < 3; ++j) { std::vector<double> m; for (auto const& r : out) for (auto const& q : r.at) m.push_back(std::abs(q.z[2 + j])); if (!m.empty()) { std::sort(m.begin(), m.end()); med[j] = std::max(1e-9, m[m.size() / 2]); } }
        for (auto const& r : out) { std::vector<std::pair<double, int>> one; size_t i = 0;
            for (auto const& pr : r.pairs[k < 3 ? k : 0]) { auto const& q = r.at[pr.tag]; double v = pr.pred;
                if (k >= 3 && k < 6) v = -std::abs(q.z[k - 1]); if (k == 6) v = -(std::abs(q.z[2]) / med[0] + std::abs(q.z[3]) / med[1] + std::abs(q.z[4]) / med[2]);
                one.push_back({v, pr.y >= 0.8}); pool.push_back(one.back()); if (2 * i++ >= r.pairs[0].size()) latep.push_back(one.back()); }
            int h = 0; for (auto const& a : one) h += a.second; if (h >= 5 && static_cast<int>(one.size()) - h >= 5) { mean += rank(one); ++nb; } }
        (void)late_h;
        std::printf("    %-48s %.3f  (%.3f over %d brains; second half of each life %.3f)\n", nm[k], rank(pool), nb ? mean / nb : 0.5, nb, rank(latep));
    }
    if (per_seed) for (int s = 0; s < seeds; ++s) { auto const& r = out[s];
        std::printf("    seed %2d: upright %.3f, arrivals %d (held %.0f, passed %.0f), share removed at arrivals %.3f (angle only %.3f, rule %.3f), all entries %.3f (%.3f, %.3f)\n", s, r.upright, r.arrivals, r.arr[0].hi_n, r.arr[0].lo_n, r.arr[0].skill(), r.arr[1].skill(), r.arr[2].skill(), r.all[0].skill(), r.all[1].skill(), r.all[2].skill()); }
    return 0;
}
