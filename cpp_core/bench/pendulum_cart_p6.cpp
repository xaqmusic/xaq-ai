// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart, stage P6: perturbation.  Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md §7 and §11.11.
//
// One run, per seed: the P5 run (babble, a hand stills the pole where it hangs, the brain swings it up and holds it),
// then the rig is disturbed while the brain holds.  Nothing tells the brain a disturbance happened.
//
//   tap           the pole's rate jumps by --sizes rad/s, either way
//   skip          the motor loses --sizes metres of belt; the step count is wrong by that much from then on
//   dropout       the encoder's readings stop arriving for --sizes seconds, then come back correct
//   dropout_lost  the same, and the counts missed during the gap are never recovered
//   weight        once: the pole's effective length becomes --sizes metres for the rest of the run
//
// An event is made every --gap seconds while the pole is up (within 10 degrees of upright for the last second).  If it
// is not up when an event is due, the event is not made and is counted as "not ready".  Size 0 is a sham: an event is
// recorded and nothing is done, which gives the rate at which the pole leaves the band on its own.
// Per event: did the pole leave the 10 degree band, did it fall (pass 45 degrees), how long until it was back within the
// band to stay for a second, and how far the brain's one-tick prediction error rose above its level before the event.
//
//   pendulum_cart_p6 --perturb tap --sizes 2,4,8 [--seeds 20] [--events 20] [--gap 8] [--settle 20] [--arms brain,coast,frozen,reference]
//                    [--horizon 32] [--candidates 400] [--disturbance 0.3] [--babble 60] [--after 120] [--length0 0.30] [--jobs N]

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
    std::string perturb = "tap"; int seeds = 20, events = 20, horizon = 32, candidates = 400, jobs = 0;
    double gap = 8, settle = 20, disturbance = 0.3, babble = 60, after = 120, length0 = 0.30, length1 = 0, relearn = 0, reach_level = 0, efold = 0, reach_spike = 0; bool reach_fresh = false;
};

struct Event { bool broke = false, fell = false, recovered = false; double recovery = 0, surprise = 0; };

struct RunOut {
    std::vector<Event> ev; int not_ready = 0, stops = 0; double upright = 0, band = 0, first_hold = -1;
    double lost_m = 0, enc_off_deg = 0, h_mean = 0, h_end = 0;                                   // what the brain's readings are wrong by at the end
    // weight only: upright share and mean |prediction error| (encoder counts) before, just after and late
    double w_up[3] = {0, 0, 0}, w_err[3] = {0, 0, 0}; bool w_fell = false; double w_recovery = -1;
};

enum class Arm { Brain, Told, Coast, Frozen, Reference };
const char* arm_name(Arm a) { return a == Arm::Brain ? "brain" : a == Arm::Told ? "brain, told a reading is missing" : a == Arm::Coast ? "brain, coasts a missing reading" : a == Arm::Frozen ? "brain, learning off after babble" : "reference (true state)"; }

RunOut run(Cfg const& c, Arm arm, double size, int seed) {
    PendulumCartParams p; p.disturbance = c.disturbance; p.pole_length = c.length0;
    PendulumCartBrainOptions o; o.horizon = c.horizon; o.candidates = c.candidates; o.rate_up_only = true; o.relearn = c.relearn; o.reach_level = c.reach_level; o.efold_mult = c.efold; o.reach_spike = c.reach_spike; o.reach_fresh = c.reach_fresh;
    o.missing = arm == Arm::Coast ? 2 : arm == Arm::Told ? 1 : 0; o.freeze = false;
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TB = static_cast<int>(c.babble * hz);
    const bool mine = arm != Arm::Reference, weight = c.perturb == "weight";
    PendulumCartBrainSession bs; bs.configure(p, static_cast<uint64_t>(seed), o);
    bs.begin(TB, false, mine ? PendulumCartDriver::Brain : PendulumCartDriver::Instrument, PendulumCartController::Reference, true);
    for (int t = 0; t < hz + TB; ++t) bs.tick();
    const int stops0 = static_cast<int>(bs.session().rig().stop_hits());
    // "learning off after babble" is a control for the weight: the same brain, unable to change its rules.  The session
    // reads freeze from its options at configure(), so the frozen arm is a second session built that way.
    if (arm == Arm::Frozen) {
        o.freeze = true;
        bs = PendulumCartBrainSession(); bs.configure(p, static_cast<uint64_t>(seed), o);
        bs.begin(TB, false, PendulumCartDriver::Brain, PendulumCartController::Reference, true);
        for (int t = 0; t < hz + TB; ++t) bs.tick();
    }

    PendulumCartRng r(4200 + 31 * seed);
    RunOut out;
    const int settle = static_cast<int>(c.settle * hz), gap = static_cast<int>(c.gap * hz);
    const int T = weight ? settle + static_cast<int>(c.after * hz) : settle + gap * (c.events + 1);
    const double per_count = 2.0 * M_PI / p.encoder_counts;
    int open = -1, open_t = 0, band_run = 0; bool was_up = false; double err_ema = 0; int peak_left = 0; double peak = 0, base = 1;
    double wsum_up[3] = {0, 0, 0}, wsum_err[3] = {0, 0, 0}; int wn[3] = {0, 0, 0};
    for (int t = 0; t < T; ++t) {
        auto const& m = bs.session().metrics();
        const bool holding = band_run >= hz;                                           // within 10 degrees for the last second
        // make an event
        if (weight) {
            if (t == settle) { bs.set_pole_length(size); out.ev.push_back(Event{}); open = 0; open_t = t; base = std::max(err_ema, 0.25 * per_count); peak = 0; peak_left = hz / 2; was_up = holding; }
        } else if (c.length1 > 0 && t == settle / 2) { bs.set_pole_length(c.length1);          // a second pole, before the events
        } else if (t >= settle && (t - settle) % gap == 0 && static_cast<int>(out.ev.size()) + out.not_ready < c.events) {
            const double sign = r.uniform() < 0.5 ? -1.0 : 1.0;
            if (!holding || open >= 0) ++out.not_ready;
            else {
                if (c.perturb == "tap") bs.tap(sign * size);
                else if (c.perturb == "skip") bs.skip_steps(sign * size);
                else if (c.perturb == "dropout") bs.dropout(static_cast<int>(std::lround(size * hz)), false);
                else if (c.perturb == "dropout_lost") bs.dropout(static_cast<int>(std::lround(size * hz)), true);
                out.ev.push_back(Event{}); open = static_cast<int>(out.ev.size()) - 1; open_t = t;
                base = std::max(err_ema, 0.25 * per_count); peak = 0; peak_left = hz / 2; was_up = true;
            }
        }
        bs.tick();
        out.h_mean += static_cast<double>(bs.brain().horizon_now()) / T;
        auto const& s = bs.session().rig().truth();
        const double a = std::abs(wrap_pi(s.theta));
        const bool band = a < m.mp.band, up = band && std::abs(s.omega) < m.mp.rate;
        band_run = band ? band_run + 1 : 0;
        const double err = std::abs(bs.brain().last_error());
        if (peak_left > 0) { peak = std::max(peak, err); if (--peak_left == 0 && open >= 0) out.ev[open].surprise = peak / base; }
        else err_ema += (err - err_ema) / 100.0;                                        // the level before an event: a 2 s mean
        if (open >= 0) {
            Event& e = out.ev[open];
            if (!band) e.broke = true;
            if (a > M_PI / 4 && was_up) { e.fell = true; was_up = false; }
            if (!e.broke && t - open_t >= hz) { e.recovered = true; e.recovery = 0; open = -1; }             // never left the band
            else if (e.broke && band_run == hz) { e.recovered = true; e.recovery = (t + 1 - hz - open_t) * p.tick_dt; open = -1; }
        }
        if (weight) {
            const int w = t < settle ? (t >= settle - 10 * hz ? 0 : -1) : (t < settle + 10 * hz ? 1 : (t >= T - 30 * hz ? 2 : -1));
            if (w >= 0) { wsum_up[w] += band; wsum_err[w] += err / per_count; ++wn[w]; }
            (void)up;
        }
    }
    auto const& m = bs.session().metrics();
    out.upright = 100.0 * m.upright_share(); out.band = 100.0 * m.band_share(); out.first_hold = m.first_hold_tick >= 0 ? m.first_hold_tick * p.tick_dt : -1;
    out.stops = static_cast<int>(bs.session().rig().stop_hits()) - stops0; out.h_end = bs.brain().horizon_now();
    out.lost_m = bs.session().rig().lost_steps(); out.enc_off_deg = bs.encoder_offset() * per_count * 180.0 / M_PI;
    if (weight) {
        for (int w = 0; w < 3; ++w) { out.w_up[w] = wn[w] ? 100.0 * wsum_up[w] / wn[w] : 0; out.w_err[w] = wn[w] ? wsum_err[w] / wn[w] : 0; }
        if (!out.ev.empty()) { out.w_fell = out.ev[0].fell; out.w_recovery = out.ev[0].recovered ? out.ev[0].recovery : -1; }
    }
    return out;
}

double pct(std::vector<double> v, double q) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, static_cast<size_t>(q * v.size()))]; }
double mean(std::vector<double> const& v) { double s = 0; for (double x : v) s += x; return v.empty() ? 0 : s / v.size(); }

std::vector<std::string> split(std::string const& s) { std::vector<std::string> o; size_t i = 0; while (i <= s.size()) { size_t j = s.find(',', i); if (j == std::string::npos) j = s.size(); if (j > i) o.push_back(s.substr(i, j - i)); i = j + 1; } return o; }

}  // namespace

int main(int argc, char** argv) {
    Cfg c; std::string sizes_s = "4", arms_s = "brain,reference";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? argv[++i] : "0"; };
        if (a == "--perturb") c.perturb = val();
        else if (a == "--sizes") sizes_s = val();
        else if (a == "--arms") arms_s = val();
        else if (a == "--seeds") c.seeds = std::atoi(val());
        else if (a == "--events") c.events = std::atoi(val());
        else if (a == "--gap") c.gap = std::atof(val());
        else if (a == "--settle") c.settle = std::atof(val());
        else if (a == "--horizon") c.horizon = std::atoi(val());
        else if (a == "--candidates") c.candidates = std::atoi(val());
        else if (a == "--disturbance") c.disturbance = std::atof(val());
        else if (a == "--babble") c.babble = std::atof(val());
        else if (a == "--after") c.after = std::atof(val());
        else if (a == "--jobs") c.jobs = std::atoi(val());
        else if (a == "--length0") c.length0 = std::atof(val());
        else if (a == "--efold") c.efold = std::atof(val());
        else if (a == "--reach-level") c.reach_level = std::atof(val());
        else if (a == "--reach-spike") c.reach_spike = std::atof(val());
        else if (a == "--reach-fresh") c.reach_fresh = true;
        else if (a == "--relearn") c.relearn = std::atof(val());
        else if (a == "--length1") c.length1 = std::atof(val());
    }
    std::vector<double> sizes; for (auto const& s : split(sizes_s)) sizes.push_back(std::atof(s.c_str()));
    std::vector<Arm> arms; for (auto const& s : split(arms_s)) arms.push_back(s == "coast" ? Arm::Coast : s == "told" ? Arm::Told : s == "frozen" ? Arm::Frozen : s == "reference" ? Arm::Reference : Arm::Brain);
    const int jobs = c.jobs > 0 ? c.jobs : std::max(1u, std::thread::hardware_concurrency());
    const bool weight = c.perturb == "weight";
    std::printf("PENDULUM CART, STAGE P6: %s.  %d seeds, %.0f s of babble, swing-up from hanging, disturbance %.2f, horizon %d, %d candidates\n", c.perturb.c_str(), c.seeds, c.babble, c.disturbance, c.horizon, c.candidates);
    if (weight) std::printf("  one change of the pole's effective length %.0f s after the brain takes the cart; then %.0f s more\n", c.settle, c.after);
    else std::printf("  up to %d events per run, one every %.0f s from %.0f s after the brain takes the cart, made only while the pole is in a hold\n", c.events, c.gap, c.settle);

    struct Job { size_t a, s; int seed; std::future<RunOut> f; };
    std::vector<Job> q;
    std::vector<std::vector<std::vector<RunOut>>> res(arms.size(), std::vector<std::vector<RunOut>>(sizes.size(), std::vector<RunOut>(c.seeds)));
    size_t next = 0; std::vector<std::tuple<size_t, size_t, int>> todo;
    for (size_t a = 0; a < arms.size(); ++a) for (size_t s = 0; s < sizes.size(); ++s) for (int seed = 0; seed < c.seeds; ++seed) todo.emplace_back(a, s, seed);
    while (next < todo.size() || !q.empty()) {
        while (next < todo.size() && static_cast<int>(q.size()) < jobs) {
            auto [a, s, seed] = todo[next++];
            q.push_back(Job{a, s, seed, std::async(std::launch::async, run, std::cref(c), arms[a], sizes[s], seed)});
        }
        res[q.front().a][q.front().s][q.front().seed] = q.front().f.get(); q.erase(q.begin());
    }

    if (weight) {
        std::printf("\n  %-34s %7s | %26s | %32s | %6s %10s %8s %6s\n", "", "length", "within 10 deg %: before/0-10 s/late", "pred. error, counts: before/0-10 s/late", "fell", "back in s", "no hold", "stops");
        for (size_t a = 0; a < arms.size(); ++a) for (size_t s = 0; s < sizes.size(); ++s) {
            double up[3] = {0, 0, 0}, er[3] = {0, 0, 0}; int fell = 0, nohold = 0; double stops = 0; std::vector<double> rec;
            for (auto const& o : res[a][s]) { for (int w = 0; w < 3; ++w) { up[w] += o.w_up[w] / c.seeds; er[w] += o.w_err[w] / c.seeds; } fell += o.w_fell; if (o.w_recovery < 0) ++nohold; else rec.push_back(o.w_recovery); stops += static_cast<double>(o.stops) / c.seeds; }
            std::printf("  %-34s %7.2f | %8.1f %8.1f %8.1f | %10.2f %10.2f %10.2f | %3d/%d %10.1f %5d/%d %6.1f\n", arm_name(arms[a]), sizes[s], up[0], up[1], up[2], er[0], er[1], er[2], fell, c.seeds, pct(rec, 0.5), nohold, c.seeds, stops);
            if (c.reach_level > 0 || c.efold > 0) { double hm = 0, he = 0; for (auto const& o : res[a][s]) { hm += o.h_mean / c.seeds; he += o.h_end / c.seeds; } std::printf("      look-ahead, learned (reach level %.0f deg, e-fold x %.1f): mean %.1f ticks, at the end %.1f\n", c.reach_level, c.efold, hm, he); }
        }
        std::printf("  back in: median time from the change until the pole was back within 10 degrees to stay for 1 s (0 = it never left).  no hold: runs where it never was.\n");
        return 0;
    }
    std::printf("\n  %-34s %7s %7s %9s %8s %8s %8s | %8s %8s %8s %9s | %9s %8s %7s %9s\n", "", "size", "events", "not ready", "surprise", "left %", "fell %", "rec med", "rec mean", "rec p90", "never rec", "catch med", "upright", "stops", "reading");
    for (size_t a = 0; a < arms.size(); ++a) for (size_t s = 0; s < sizes.size(); ++s) {
        int n = 0, nr = 0, broke = 0, fell = 0, never = 0; std::vector<double> rec, sur, catches; double up = 0, stops = 0, off = 0;
        for (auto const& o : res[a][s]) {
            nr += o.not_ready; up += o.upright / c.seeds; stops += static_cast<double>(o.stops) / c.seeds;
            off += (c.perturb == "skip" ? std::abs(o.lost_m) * 1000.0 : std::abs(o.enc_off_deg)) / c.seeds;
            for (auto const& e : o.ev) { ++n; broke += e.broke; fell += e.fell; sur.push_back(e.surprise); if (!e.recovered) ++never; else { rec.push_back(e.recovery); if (e.fell) catches.push_back(e.recovery); } }
        }
        std::printf("  %-34s %7.3f %7d %9d %8.1f %8.1f %8.1f | %8.2f %8.2f %8.2f %9d | %9.2f %8.1f %7.1f %9.2f\n", arm_name(arms[a]), sizes[s], n, nr, pct(sur, 0.5),
                    n ? 100.0 * broke / n : 0, n ? 100.0 * fell / n : 0, pct(rec, 0.5), mean(rec), pct(rec, 0.9), never, pct(catches, 0.5), up, stops, off);
        if (c.reach_level > 0 || c.efold > 0) { double hm = 0, he = 0; for (auto const& o : res[a][s]) { hm += o.h_mean / c.seeds; he += o.h_end / c.seeds; } std::printf("      look-ahead, learned (reach level %.0f deg, e-fold x %.1f): mean %.1f ticks, at the end %.1f\n", c.reach_level, c.efold, hm, he); }
    }
    std::printf("  surprise: median over events of the largest one-tick prediction error in the 0.5 s after, over its mean level in the 2 s before.\n");
    std::printf("  left: left the 10 degree band.  fell: passed 45 degrees.  rec: seconds from the event until the pole was back within 10 degrees to stay for 1 s (0 = it never left).  catch med: the same over events where the pole fell.\n");
    std::printf("  never rec: events after which the pole was not back before the run ended.  upright: share of the whole run within 10 degrees and below 1 rad/s.  reading: what the brain's reading is wrong by at the end (skip: mm of belt; dropout_lost: degrees).\n");
    return 0;
}
