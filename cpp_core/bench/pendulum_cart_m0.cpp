// SPDX-License-Identifier: AGPL-3.0-or-later
// =============================================================================
// pendulum_cart_m0  --  the meta loop's sensor against the bench's truth
// =============================================================================
//
// docs/plans-and-designs/pendulum_cart_bench_plan.md §11.20, stage M0.  A stage P8 life (the brain has the cart from the
// first second, no random phase) with the first level of configs/pendulum_cart_m0.json beside it and the
// PendulumCartEpisode module reading the brain.  The brain's commands are not touched.  The bench asks of the module:
//   1. do an episode's effort and share of time up agree with the same figures taken from the rig's truth
//   2. does it find the taps (the bench knows when it tapped; the module is told nothing)
//   3. does its time down after a tap agree with the truth's, taken by the same rule on the true angle
//   4. does the live rate-scale multiplier act (--rate-scale)
//
//   pendulum_cart_m0 [--seeds 20] [--seconds 240] [--tap 10] [--tap-from 70] [--length0 0.30] [--relearn 0.02]
//                    [--rate-scale 1] [--efolds 20]
// One process per seed (the brain registry is one per process).
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <sys/wait.h>
#include <unistd.h>

#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/BeliefFilter.hpp"
#include "ogma/modules/EPM.hpp"
#include "ogma/modules/PendulumCartModules.hpp"

using namespace ogma;
using namespace ogma::body;

namespace {
const double kDeg = 180.0 / M_PI;
struct Args { int seeds = 20, seconds = 240, tap = 10, tap_from = 70; double length0 = 0.30, relearn = 0.02, rate_scale = 1.0, efolds = 20.0; };

enum { EPISODES, EP_S, EFFORT, EFFORT_DIFF, UP, UP_DIFF, SPIKES_EP, TAPS, TAPS_HELD, FOUND, EXTRA_MIN, DOWN_TRUE, DOWN_MOD, DOWN_DIFF, DOWN_EXTRA,
       BAND_LAST, EFFORT_LAST, RATE_SCALE, COVER, R_N };

void run(int seed, Args const& a, double* R) {
    for (int i = 0; i < R_N; ++i) R[i] = 0;
    PendulumCartParams p; p.disturbance = 0.3; p.pole_length = a.length0;
    PendulumCartBrainOptions o; o.rate_up_only = true; o.horizon = 32; o.relearn = a.relearn; o.rate_mult = a.rate_scale;
    InProcessBus bus;
    PendulumCartSense sense; sense.set_id("sense"); sense.on_setup(&bus, {});
    EPM epm; epm.set_id("epm_pole");
    epm.on_setup(&bus, ParamMap{{"modality_group", std::string("pcart")}, {"modality_name", std::string("pole")}, {"encoder_kind", std::string("identity")},
                                {"input_topic", std::string("obs.pcart.pole")}, {"projection_dim", int64_t{2}}, {"subtract_descending_prediction", false},
                                {"baking_threshold", int64_t{50}}, {"min_insertion_error", 0.02}, {"health_death_spares_baked", true}});
    BeliefFilter bf; bf.set_id("bf_pole");
    bf.on_setup(&bus, ParamMap{{"reality_topic", std::string("reality.pcart.pole")}, {"obs_topic", std::string("obs.pcart.pole_raw")}, {"head_update", std::string("own")}});
    PendulumCartBrainModule bm; bm.set_id("brain"); bm.on_setup(&bus, {});
    PendulumCartMeta meta; meta.set_id("meta"); meta.on_setup(&bus, {});
    PendulumCartEpisode ep; ep.set_id("episode"); ep.on_setup(&bus, ParamMap{{"efolds", a.efolds}});

    const int hz = 50, T = hz * a.seconds;
    std::vector<double> sq(T, 0.0); std::vector<char> up(T, 0);
    // 1. each published episode against the truth over the same ticks
    int t_now = 0; double d_eff = 0, d_up = 0, s_eff = 0, s_up = 0, s_len = 0, s_spk = 0; int n_ep = 0; int64_t covered = 0;
    bus.subscribe("episode.pcart", SubscriptionKind::Direct, [&](std::string_view, MessagePtr m) {
        auto t = std::dynamic_pointer_cast<const ProprioToken>(m);
        if (!t || t->values.size() < PendulumCartEpisode::kOut) return;
        const int n = static_cast<int>(std::lround(t->values[7])); if (n <= 0 || t_now + 1 - n < 0) return;
        double e = 0, u = 0; for (int k = t_now + 1 - n; k <= t_now; ++k) { e += sq[k]; u += up[k]; }
        e /= n; u /= n;
        d_eff += std::abs(double(t->values[2]) - e); d_up += std::abs(double(t->values[3]) - u);
        s_eff += t->values[2]; s_up += t->values[3]; s_len += n; s_spk += t->values[4]; ++n_ep; covered += n;
    });

    PendulumCartBrainSession s; s.use_brain(pendulum_cart_brain_registry().at("brain")); s.configure(p, static_cast<uint64_t>(seed), o);
    s.begin_exploring();
    std::vector<int> taps; int n_taps = 0;
    for (int t = 0; t < T; ++t) {
        t_now = t;
        if (a.tap > 0 && t >= a.tap_from * hz && (t - a.tap_from * hz) % (a.tap * hz) == 0) { s.tap((n_taps++ % 2) ? 3.0 : -3.0); taps.push_back(t); }
        const double sent = s.tick();
        sq[t] = sent * sent; up[t] = std::abs(std::remainder(s.session().rig().truth().theta, 2.0 * M_PI)) < 10.0 / kDeg;
        const PendulumCartObservation ob = s.session().rig().observe();
        auto pr = std::make_shared<ProprioToken>(); pr->tick_id = t; pr->producer_id = "bench"; pr->sensor = "pcart";
        Eigen::VectorXf v(5); v << float(ob.steps), float(s.encoder_seen()), float(ob.switch_low), float(ob.switch_high), float(sent); pr->values = v;
        bus.publish("reality.proprio.pcart", pr);
        sense.tick(t); epm.tick(t); bf.tick(t); meta.tick(t); ep.tick(t);
    }
    R[EPISODES] = n_ep; R[COVER] = 100.0 * double(covered) / T; R[RATE_SCALE] = s.brain().spread(1);
    if (n_ep) { R[EP_S] = s_len / n_ep / hz; R[EFFORT] = s_eff / n_ep; R[EFFORT_DIFF] = d_eff / n_ep; R[UP] = 100.0 * s_up / n_ep; R[UP_DIFF] = 100.0 * d_up / n_ep; R[SPIKES_EP] = s_spk / n_ep; }
    { double b = 0, e = 0; for (int t = T - 120 * hz; t < T; ++t) b += up[t]; for (int t = T - 60 * hz; t < T; ++t) e += sq[t]; R[BAND_LAST] = 100.0 * b / (120 * hz); R[EFFORT_LAST] = e / (60 * hz); }

    // 2, 3. the module's knocks against the taps.  The module counts its own ticks; it saw `ticks_seen` of the bench's T.
    const int64_t off = T - ep.ticks_seen();                 // the bench tick of the module's tick k is k - 1 + off
    std::vector<char> used(ep.knocks().size(), 0);
    int held_n = 0, found = 0; double dt_true = 0, dt_mod = 0, dt_diff = 0;
    for (int tp : taps) {
        bool held = tp >= hz; for (int k = tp - hz; held && k < tp; ++k) if (!up[k]) held = false;
        if (!held) continue;
        // the truth's time down, by the module's rule on the true angle
        int64_t down = -1; bool left = false; int run_len = hz;
        for (int t = tp; t < T; ++t) {
            run_len = up[t] ? run_len + 1 : 0; if (!up[t]) left = true;
            if (!left && t - tp >= hz) { down = 0; break; }
            if (left && run_len >= hz) { down = t - hz + 1 - tp; break; }
        }
        if (down < 0) continue;                              // the life ended first
        ++held_n;
        for (size_t i = 0; i < ep.knocks().size(); ++i) {
            const int64_t bt = ep.knocks()[i].first - 1 + off;
            if (!used[i] && bt >= tp && bt <= tp + 3) {
                used[i] = 1; ++found; const double dm = double(ep.knocks()[i].second + (bt - tp));   // counted from the tap itself
                dt_true += double(down); dt_mod += dm; dt_diff += std::abs(dm - double(down)); break;
            }
        }
    }
    int extra = 0; double extra_down = 0; for (size_t i = 0; i < used.size(); ++i) if (!used[i]) { ++extra; extra_down += double(ep.knocks()[i].second); }
    R[TAPS] = taps.size(); R[TAPS_HELD] = held_n; R[FOUND] = held_n ? 100.0 * found / held_n : 0; R[EXTRA_MIN] = extra / (a.seconds / 60.0);
    if (found) { R[DOWN_TRUE] = dt_true / found / hz; R[DOWN_MOD] = dt_mod / found / hz; R[DOWN_DIFF] = dt_diff / found / hz; }
    R[DOWN_EXTRA] = extra ? extra_down / extra / hz : 0;
}
}  // namespace

int main(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        auto is = [&](const char* k) { return !std::strcmp(argv[i], k) && i + 1 < argc; };
        if (is("--seeds")) a.seeds = std::atoi(argv[++i]);
        else if (is("--seconds")) a.seconds = std::atoi(argv[++i]);
        else if (is("--tap")) a.tap = std::atoi(argv[++i]);
        else if (is("--tap-from")) a.tap_from = std::atoi(argv[++i]);
        else if (is("--length0")) a.length0 = std::atof(argv[++i]);
        else if (is("--relearn")) a.relearn = std::atof(argv[++i]);
        else if (is("--rate-scale")) a.rate_scale = std::atof(argv[++i]);
        else if (is("--efolds")) a.efolds = std::atof(argv[++i]);
        else { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2; }
    }
    std::vector<int> fd(a.seeds); std::vector<pid_t> pid(a.seeds);
    for (int s = 0; s < a.seeds; ++s) {
        int pp[2]; if (pipe(pp)) return 1;
        std::fflush(stdout);
        pid[s] = fork();
        if (pid[s] == 0) { close(pp[0]); double R[R_N]; run(s, a, R); ssize_t w = write(pp[1], R, sizeof R); _exit(w == sizeof R ? 0 : 1); }
        close(pp[1]); fd[s] = pp[0];
    }
    int ok = 0; double m[R_N] = {0};
    for (int s = 0; s < a.seeds; ++s) { double R[R_N]; if (read(fd[s], R, sizeof R) == sizeof R) { ++ok; for (int i = 0; i < R_N; ++i) m[i] += R[i]; } close(fd[s]); int st; waitpid(pid[s], &st, 0); }
    if (!ok) { std::printf("no run finished\n"); return 1; }
    for (double& x : m) x /= ok;
    std::printf("stage M0, the episode reader: %d of %d seeds, a life of %d s from power-on, pole %.2f m, tap every %d s from %d s, re-learning %.2f, rate-scale multiplier %.2f, episode %.0f e-folds\n",
                ok, a.seeds, a.seconds, a.length0, a.tap, a.tap_from, a.relearn, a.rate_scale, a.efolds);
    std::printf("  the run (truth): within 10 deg over the last 120 s %.1f %%; mean squared command over the last 60 s %.1f; the rate term's scale at the end %.1f\n", m[BAND_LAST], m[EFFORT_LAST], m[RATE_SCALE]);
    std::printf("  1. episodes: %.1f a life, %.2f s each, covering %.1f %% of the life; spikes an episode %.2f\n", m[EPISODES], m[EP_S], m[COVER], m[SPIKES_EP]);
    std::printf("     effort %.2f (mean |difference| from the truth over the same ticks %.4f); share up %.1f %% (difference %.2f points)\n", m[EFFORT], m[EFFORT_DIFF], m[UP], m[UP_DIFF]);
    std::printf("  2. taps %.1f a life, %.1f of them on a held pole; found by the module %.1f %%; knocks it found away from any tap %.2f a minute (time down %.2f s)\n",
                m[TAPS], m[TAPS_HELD], m[FOUND], m[EXTRA_MIN], m[DOWN_EXTRA]);
    std::printf("  3. time down after a found tap: truth %.2f s, the module %.2f s, mean |difference| %.3f s\n", m[DOWN_TRUE], m[DOWN_MOD], m[DOWN_DIFF]);
    return 0;
}
