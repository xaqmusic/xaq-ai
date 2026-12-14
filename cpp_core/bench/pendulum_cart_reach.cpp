// Pendulum cart: how far ahead has the pole rule earned?  (plan §11.13; an instrument, it changes no behaviour)
//
// For each pole length the brain is born on that pole (--babble seconds of random motion), then either watches the
// reference controller drive (--driver reference) or drives itself (--driver brain --horizon N), with a tap of --tap
// rad/s every --gap seconds so that falls and swing-ups are in the data.  Every tick the pole rule is rolled forward
// from where the pole was K ticks ago, along what the cart then in fact did, and compared with the angle then read.
//
//   pendulum_cart_reach --lengths 0.2,0.3,0.4,0.5,0.6 [--driver reference|brain] [--horizon 32] [--seeds 20]
//                       [--seconds 180] [--babble 60] [--tap 3] [--gap 8] [--disturbance 0.3] [--reach 64] [--jobs N]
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
struct Cfg { bool brain = false; int horizon = 32, seeds = 20, reach = 64, jobs = 0; double seconds = 180, babble = 60, tap = 3, gap = 8, disturbance = 0.3; };
struct Out { std::vector<double> near, far; double efold = 0, innov = 0, band = 0; long n_near = 0, n_far = 0; };

Out run(Cfg const& c, double length, int seed) {
    PendulumCartParams p; p.disturbance = c.disturbance; p.pole_length = length;
    PendulumCartBrainOptions o; o.horizon = c.horizon; o.rate_up_only = true; o.reach = c.reach;
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TB = static_cast<int>(c.babble * hz);
    PendulumCartBrainSession bs; bs.configure(p, static_cast<uint64_t>(seed), o);
    bs.begin(TB, false, c.brain ? PendulumCartDriver::Brain : PendulumCartDriver::Instrument, PendulumCartController::Reference, true);
    for (int t = 0; t < hz + TB; ++t) bs.tick();
    bs.brain_mut().reach_restart();
    PendulumCartRng r(4200 + 31 * seed);
    const int T = static_cast<int>(c.seconds * hz), gap = static_cast<int>(c.gap * hz);
    for (int t = 0; t < T; ++t) {
        if (c.tap > 0 && t > 0 && t % gap == 0) { bs.tap((r.uniform() < 0.5 ? -1.0 : 1.0) * c.tap); bs.brain_mut().reach_break(); }
        bs.tick();
    }
    Out out; auto const& b = bs.brain();
    for (int k = 0; k <= c.reach; ++k) { out.near.push_back(b.reach_rms(true, k)); out.far.push_back(b.reach_rms(false, k)); }
    out.efold = b.lean_efold_ticks(); out.innov = b.innovation_sd() / (2.0 * M_PI / p.encoder_counts);
    out.band = 100.0 * bs.session().metrics().band_share(); out.n_near = b.reach_windows(true); out.n_far = b.reach_windows(false);
    return out;
}
}  // namespace

int main(int argc, char** argv) {
    Cfg c; std::string lengths_s = "0.2,0.3,0.4,0.5,0.6";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i]; auto val = [&]() { return i + 1 < argc ? argv[++i] : "0"; };
        if (a == "--lengths") lengths_s = val();
        else if (a == "--driver") c.brain = std::string(val()) == "brain";
        else if (a == "--horizon") c.horizon = std::atoi(val());
        else if (a == "--seeds") c.seeds = std::atoi(val());
        else if (a == "--seconds") c.seconds = std::atof(val());
        else if (a == "--babble") c.babble = std::atof(val());
        else if (a == "--tap") c.tap = std::atof(val());
        else if (a == "--gap") c.gap = std::atof(val());
        else if (a == "--disturbance") c.disturbance = std::atof(val());
        else if (a == "--reach") c.reach = std::atoi(val());
        else if (a == "--jobs") c.jobs = std::atoi(val());
    }
    std::vector<double> lengths; { size_t i = 0; while (i <= lengths_s.size()) { size_t j = lengths_s.find(',', i); if (j == std::string::npos) j = lengths_s.size(); if (j > i) lengths.push_back(std::atof(lengths_s.substr(i, j - i).c_str())); i = j + 1; } }
    const int jobs = c.jobs > 0 ? c.jobs : std::max(1u, std::thread::hardware_concurrency());
    std::printf("PENDULUM CART, REACH OF THE POLE RULE.  %d seeds, %.0f s of babble then %.0f s with %s driving%s, a %.1f rad/s tap every %.0f s, disturbance %.2f\n",
                c.seeds, c.babble, c.seconds, c.brain ? "the brain" : "the reference", c.brain ? (" (horizon " + std::to_string(c.horizon) + ")").c_str() : "", c.tap, c.gap, c.disturbance);
    const int ks[] = {1, 4, 8, 16, 24, 32, 40, 48, 64};
    std::printf("  rms error of the angle K ticks ahead, degrees (mean over seeds of each run's rms)\n");
    std::printf("  length  e-fold  1-tick err  within  from   |");
    for (int k : ks) if (k <= c.reach) std::printf(" K=%-5d", k);
    std::printf("| ticks to 1 / 3 / 10 deg\n          ticks   counts      10deg %%\n");
    for (double L : lengths) {
        std::vector<std::future<Out>> fs; std::vector<Out> rs;
        for (int s = 0; s < c.seeds; ++s) {
            fs.push_back(std::async(std::launch::async, run, std::cref(c), L, s));
            if (static_cast<int>(fs.size()) >= jobs) { for (auto& f : fs) rs.push_back(f.get()); fs.clear(); }
        }
        for (auto& f : fs) rs.push_back(f.get());
        double ef = 0, in = 0, band = 0; for (auto const& r : rs) { ef += r.efold; in += r.innov; band += r.band; }
        ef /= rs.size(); in /= rs.size(); band /= rs.size();
        for (int b = 0; b < 2; ++b) {
            std::vector<double> m(c.reach + 1, 0.0); int n = 0;
            for (auto const& r : rs) { if ((b == 0 ? r.n_near : r.n_far) < 50) continue; ++n; for (int k = 0; k <= c.reach; ++k) m[k] += (b == 0 ? r.near : r.far)[k]; }
            for (auto& v : m) v = n ? v * 180.0 / M_PI / n : 0.0;
            if (b == 0) std::printf("  %5.2f  %6.1f  %9.2f  %6.1f  upright|", L, ef, in, band); else std::printf("                                     else   |");
            for (int k : ks) if (k <= c.reach) std::printf(" %7.2f", m[k]);
            auto cross = [&](double d) { for (int k = 1; k <= c.reach; ++k) if (m[k] >= d) return k; return 0; };
            std::printf("| %d / %d / %d   (%d runs)\n", cross(1.0), cross(3.0), cross(10.0), n);
        }
    }
    std::printf("  e-fold: ticks for a small lean to grow e-fold with the cart at rest, by the rule's own weights.  0 in the last column: not reached in %d ticks.\n", c.reach);
    return 0;
}
