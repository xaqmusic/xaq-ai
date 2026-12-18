// SPDX-License-Identifier: AGPL-3.0-or-later
// =============================================================================
// pendulum_cart_m2  --  the meta loop's first lever: a learned model of the rate scale, and the selection on it
// =============================================================================
//
// docs/plans-and-designs/pendulum_cart_bench_plan.md §11.22, stage M2.  A stage P8 life (the brain has the cart from the
// first second, no random phase) with the stage M0 graph beside it, and on the same bus:
//     episode.pcart -> ActionGenerator (one model: share up and log effort, quadratic in the log of the multiplier)
//                   -> PosteriorSelector (hold first, then effort) -> the brain's rate-scale multiplier
// Arms (--arm):
//     own      the selector off: the brain's own scale (multiplier 1).  The generator still learns (an instrument)
//     loop     the selector on
//     wrong    the selector on, ascending effort (the wrong-sign control)
//     nohold   the selector on with no primary: effort alone (what the ordering is for)
// and --given-rate R hands the rate scale over at a fixed value (stage M1's cell; the best fixed setting is about 30).
//
//   pendulum_cart_m2 [--arm own] [--seeds 20] [--seconds 600] [--tap 0] [--tap-from 70] [--length0 0.30] [--relearn 0]
//                    [--given-rate 0] [--tolerance 1] [--step 1] [--forget 1] [--draw 1] [--lo 0.03125] [--hi 4]
//                    [--start 1] [--start-at 0] [--draws 1] [--width 0] [--floor 0] [--efolds 20] [--per-seed]
// --start is the multiplier from power-on; with --start-at S the life begins at 1 and the multiplier is set to --start at S seconds.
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
#include "ogma/modules/ActionGenerator.hpp"
#include "ogma/modules/BeliefFilter.hpp"
#include "ogma/modules/EPM.hpp"
#include "ogma/modules/PendulumCartModules.hpp"

using namespace ogma;
using namespace ogma::body;

namespace {
const double kDeg = 180.0 / M_PI;
struct Args {
    std::string arm = "own"; int seeds = 20, seconds = 600, tap = 0, tap_from = 70; bool per_seed = false;
    double length0 = 0.30, relearn = 0, given_rate = 0, tolerance = 1, step = 1, forget = 1, draw = 1, lo = 1.0 / 32.0, hi = 4, start = 1, efolds = 20; int start_at = 0, draws = 1; bool width = false; double floor = 0;
};
constexpr int NQ = 6;                                       // sixths of the life
enum { BAND_LAST, EFFORT_LAST, BAND_ALL, EFFORT_ALL, SCALE_END, SCALE_MED, MULT_END, BELOW, EPISODES, WRITES, FIRST,
       MSE_UP, MEAN_UP, PERS_UP, NIS_UP, MSE_EF, MEAN_EF, PERS_EF, NIS_EF, SCORED, MEAN_BEST, MOVE_LATE, Q0, R_N = Q0 + NQ };

double median(std::vector<double> v) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); return v[v.size() / 2]; }

void run(int seed, Args const& a, double* R) {
    for (int i = 0; i < R_N; ++i) R[i] = 0;
    PendulumCartParams p; p.disturbance = 0.3; p.pole_length = a.length0;
    PendulumCartBrainOptions o; o.rate_up_only = true; o.horizon = 32; o.relearn = a.relearn; o.rate_mult = a.start_at > 0 ? 1.0 : a.start;
    if (a.given_rate > 0) { o.scale_given[0] = 1.0; o.scale_given[1] = a.given_rate; o.scale_given[2] = 0.2; }
    const bool on = a.arm != "own";
    InProcessBus bus;
    PendulumCartSense sense; sense.set_id("sense"); sense.on_setup(&bus, {});
    EPM epm; epm.set_id("epm_pole");
    epm.on_setup(&bus, ParamMap{{"modality_group", std::string("pcart")}, {"modality_name", std::string("pole")}, {"encoder_kind", std::string("identity")},
                                {"input_topic", std::string("obs.pcart.pole")}, {"projection_dim", int64_t{2}}, {"subtract_descending_prediction", false},
                                {"baking_threshold", int64_t{50}}, {"min_insertion_error", 0.02}, {"health_death_spares_baked", true}});
    BeliefFilter bf; bf.set_id("bf_pole");
    bf.on_setup(&bus, ParamMap{{"reality_topic", std::string("reality.pcart.pole")}, {"obs_topic", std::string("obs.pcart.pole_raw")}, {"head_update", std::string("own")}});
    PendulumCartBrainModule bm; bm.set_id("brain"); bm.on_setup(&bus, ParamMap{{"rate_scale_topic", std::string("action.select_rate")}});
    PendulumCartMeta meta; meta.set_id("meta"); meta.on_setup(&bus, {});
    PendulumCartEpisode ep; ep.set_id("episode"); ep.on_setup(&bus, ParamMap{{"efolds", a.efolds}});
    ActionGenerator gen; gen.set_id("gen_rate");
    gen.on_setup(&bus, ParamMap{{"target_topic", std::string("episode.pcart")}, {"target_indices", std::vector<double>{3, 2}}, {"target_log", std::vector<double>{0, 1}},
                                {"action_index", int64_t{0}}, {"forget", a.forget}});
    PosteriorSelector sel; sel.set_id("select_rate");
    sel.on_setup(&bus, ParamMap{{"model_topic", std::string("model.gen_rate")}, {"enabled", on && a.start_at <= 0}, {"primary_index", int64_t{a.arm == "nohold" ? -1 : 0}},
                                {"secondary_index", int64_t{1}}, {"secondary_sign", a.arm == "wrong" ? 1.0 : -1.0}, {"lo", a.lo}, {"hi", a.hi}, {"start", a.start},
                                {"max_step_octaves", a.step}, {"tolerance", a.tolerance}, {"draw", a.draw}, {"draws", int64_t{a.draws}}, {"width_from_primary", a.width}, {"min_step_octaves", a.floor}, {"seed", int64_t{seed}}});
    int writes = 0;
    bus.subscribe("action.select_rate", SubscriptionKind::Direct, [&](std::string_view, MessagePtr) { ++writes; });

    PendulumCartBrainSession s; s.use_brain(pendulum_cart_brain_registry().at("brain")); s.configure(p, static_cast<uint64_t>(seed), o);
    s.begin_exploring();
    const int hz = 50, T = hz * a.seconds;
    int n_taps = 0, run_len = 0; double first = -1, band_last = 0, eff_last = 0, band_all = 0, eff_all = 0; int n_all = 0, below = 0, n_half = 0;
    std::vector<double> late, third; double q[NQ] = {0}; int qn[NQ] = {0};
    for (int t = 0; t < T; ++t) {
        if (a.tap > 0 && t >= a.tap_from * hz && (t - a.tap_from * hz) % (a.tap * hz) == 0) s.tap((n_taps++ % 2) ? 3.0 : -3.0);
        // a bad setting handed over in mid-life, to a brain that is already holding; the selection starts from it
        if (a.start_at > 0 && t == a.start_at * hz) { s.set_rate_scale(a.start); if (on) sel.on_param_change("enabled", ParamValue{true}); }
        const double sent = s.tick();
        const bool up = std::abs(std::remainder(s.session().rig().truth().theta, 2.0 * M_PI)) < 10.0 / kDeg;
        run_len = up ? run_len + 1 : 0; if (run_len == hz && first < 0) first = double(t + 1 - hz) / hz;
        const PendulumCartObservation ob = s.session().rig().observe();
        auto pr = std::make_shared<ProprioToken>(); pr->tick_id = t; pr->producer_id = "bench"; pr->sensor = "pcart";
        Eigen::VectorXf v(5); v << float(ob.steps), float(s.encoder_seen()), float(ob.switch_low), float(ob.switch_high), float(sent); pr->values = v;
        bus.publish("reality.proprio.pcart", pr);
        sense.tick(t); epm.tick(t); bf.tick(t); meta.tick(t); ep.tick(t);
        const double scale = s.brain().spread(1);
        if (t >= T - 120 * hz) band_last += up;
        if (t >= T - 60 * hz) { eff_last += sent * sent; late.push_back(scale); }
        if (t >= 60 * hz) { band_all += up; eff_all += sent * sent; ++n_all; }
        if (t >= T - T / 3 && scale > 0) third.push_back(std::log2(scale));
        if (t >= T / 2) { ++n_half; below += scale < 10.0; }
        if (scale > 0) { const int k = std::min(NQ - 1, t * NQ / T); q[k] += std::log(scale); ++qn[k]; }
    }
    R[BAND_LAST] = 100.0 * band_last / (120 * hz); R[EFFORT_LAST] = eff_last / (60 * hz);
    R[BAND_ALL] = 100.0 * band_all / std::max(1, n_all); R[EFFORT_ALL] = eff_all / std::max(1, n_all);
    R[SCALE_END] = s.brain().spread(1); R[SCALE_MED] = median(late); R[MULT_END] = s.brain().rate_scale(); R[BELOW] = 100.0 * below / std::max(1, n_half);
    { double mu = 0, v = 0; for (double x : third) mu += x; mu /= std::max<size_t>(1, third.size()); for (double x : third) v += (x - mu) * (x - mu);
      R[MOVE_LATE] = std::sqrt(v / std::max<size_t>(1, third.size())); }
    R[EPISODES] = double(ep.episodes().size()); R[WRITES] = writes; R[FIRST] = first;
    R[MSE_UP] = gen.mse(0); R[MEAN_UP] = gen.mse_mean_baseline(0); R[PERS_UP] = gen.mse_persistence(0); R[NIS_UP] = gen.nis(0);
    R[MSE_EF] = gen.mse(1); R[MEAN_EF] = gen.mse_mean_baseline(1); R[PERS_EF] = gen.mse_persistence(1); R[NIS_EF] = gen.nis(1); R[SCORED] = double(gen.scored());
    R[MEAN_BEST] = sel.snapshot_state().value("mean_best", 0.0) * (s.brain().rate_scale() > 0 ? s.brain().spread(1) / s.brain().rate_scale() : 0.0);
    for (int k = 0; k < NQ; ++k) R[Q0 + k] = qn[k] ? q[k] / qn[k] : 0;
}
}  // namespace

int main(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        auto is = [&](const char* k) { return !std::strcmp(argv[i], k) && i + 1 < argc; };
        if (is("--arm")) a.arm = argv[++i];
        else if (is("--seeds")) a.seeds = std::atoi(argv[++i]);
        else if (is("--seconds")) a.seconds = std::atoi(argv[++i]);
        else if (is("--tap")) a.tap = std::atoi(argv[++i]);
        else if (is("--tap-from")) a.tap_from = std::atoi(argv[++i]);
        else if (is("--length0")) a.length0 = std::atof(argv[++i]);
        else if (is("--relearn")) a.relearn = std::atof(argv[++i]);
        else if (is("--given-rate")) a.given_rate = std::atof(argv[++i]);
        else if (is("--tolerance")) a.tolerance = std::atof(argv[++i]);
        else if (is("--step")) a.step = std::atof(argv[++i]);
        else if (is("--forget")) a.forget = std::atof(argv[++i]);
        else if (is("--draw")) a.draw = std::atof(argv[++i]);
        else if (is("--lo")) a.lo = std::atof(argv[++i]);
        else if (is("--hi")) a.hi = std::atof(argv[++i]);
        else if (is("--start")) a.start = std::atof(argv[++i]);
        else if (is("--width")) a.width = std::atoi(argv[++i]) != 0;
        else if (is("--floor")) a.floor = std::atof(argv[++i]);
        else if (is("--draws")) a.draws = std::atoi(argv[++i]);
        else if (is("--start-at")) a.start_at = std::atoi(argv[++i]);
        else if (is("--efolds")) a.efolds = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--per-seed")) a.per_seed = true;
        else { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2; }
    }
    if (a.arm != "own" && a.arm != "loop" && a.arm != "wrong" && a.arm != "nohold") { std::fprintf(stderr, "unknown arm %s\n", a.arm.c_str()); return 2; }
    std::vector<int> fd(a.seeds); std::vector<pid_t> pid(a.seeds);
    for (int s = 0; s < a.seeds; ++s) {
        int pp[2]; if (pipe(pp)) return 1;
        std::fflush(stdout);
        pid[s] = fork();
        if (pid[s] == 0) { close(pp[0]); double R[R_N]; run(s, a, R); ssize_t w = write(pp[1], R, sizeof R); _exit(w == sizeof R ? 0 : 1); }
        close(pp[1]); fd[s] = pp[0];
    }
    int ok = 0, in_gate = 0, under = 0, lost = 0; double m[R_N] = {0}; std::vector<double> med, eff, band;
    std::vector<std::vector<double>> rows;
    for (int s = 0; s < a.seeds; ++s) {
        double R[R_N];
        if (read(fd[s], R, sizeof R) == sizeof R) {
            ++ok; for (int i = 0; i < R_N; ++i) m[i] += R[i];
            med.push_back(R[SCALE_MED]); eff.push_back(R[EFFORT_LAST]); band.push_back(R[BAND_LAST]);
            in_gate += R[SCALE_MED] >= 20.0 && R[SCALE_MED] <= 40.0; under += R[SCALE_MED] < 10.0; lost += R[BAND_LAST] < 50.0;
            rows.emplace_back(R, R + R_N);
        }
        close(fd[s]); int st; waitpid(pid[s], &st, 0);
    }
    if (!ok) { std::printf("no run finished\n"); return 1; }
    for (double& x : m) x /= ok;
    auto sd = [&](std::vector<double> const& v, double mean) { double s = 0; for (double x : v) s += (x - mean) * (x - mean); return v.size() > 1 ? std::sqrt(s / double(v.size() - 1)) : 0.0; };
    std::vector<double> lmed; for (double x : med) lmed.push_back(std::log2(std::max(1e-6, x)));
    double lmu = 0; for (double x : lmed) lmu += x; lmu /= double(lmed.size());
    std::sort(med.begin(), med.end());
    std::printf("stage M2, arm %s: %d of %d seeds, a life of %d s from power-on, pole %.2f m, tap every %d s, re-learning %.2f, given rate %.0f; tolerance %.2f, step %.2f oct, forget %.3f, draw %.2f, range %.4f to %.2f, start %.2f\n",
                a.arm.c_str(), ok, a.seeds, a.seconds, a.length0, a.tap, a.relearn, a.given_rate, a.tolerance, a.step, a.forget, a.draw, a.lo, a.hi, a.start);
    std::printf("  the run: within 10 deg, last 120 s %.1f %% (sd %.1f; %d of %d under 50 %%); effort, last 60 s %.1f (sd %.1f); from 60 s on: %.1f %%, effort %.1f; first hold %.1f s\n",
                m[BAND_LAST], sd(band, m[BAND_LAST]), lost, ok, m[EFFORT_LAST], sd(eff, m[EFFORT_LAST]), m[BAND_ALL], m[EFFORT_ALL], m[FIRST]);
    std::printf("  the rate scale: median over the last 60 s, by seed: min %.1f, quartiles %.1f %.1f %.1f, max %.1f; in 20 to 40: %d of %d; under 10: %d; share of the second half under 10: %.1f %%\n",
                med.front(), med[med.size() / 4], med[med.size() / 2], med[(3 * med.size()) / 4], med.back(), in_gate, ok, under, m[BELOW]);
    std::printf("  across seeds: geometric mean of that median %.1f, spread %.2f octaves (sd); within a seed, the scale's movement over the last third of the life %.2f octaves (sd); start %.4f at %d s; draws %d; width from the hold %d, floor %.3f oct\n",
                std::exp2(lmu), sd(lmed, lmu), m[MOVE_LATE], a.start, a.start_at, a.draws, int(a.width), a.floor);
    std::printf("  its path (geometric mean over seeds, by sixth of the life):");
    for (int k = 0; k < NQ; ++k) std::printf(" %.1f", std::exp(m[Q0 + k]));
    std::printf("; multiplier at the end %.3f; writes %.1f; episodes %.1f\n", m[MULT_END], m[WRITES], m[EPISODES]);
    std::printf("  the model (scored %.0f): share up mse %.4f (mean %.4f, persistence %.4f, nis %.2f); log effort mse %.4f (mean %.4f, persistence %.4f, nis %.2f); the mean model's best, as a rate scale %.1f\n",
                m[SCORED], m[MSE_UP], m[MEAN_UP], m[PERS_UP], m[NIS_UP], m[MSE_EF], m[MEAN_EF], m[PERS_EF], m[NIS_EF], m[MEAN_BEST]);
    if (a.per_seed)
        for (size_t s = 0; s < rows.size(); ++s)
            std::printf("    seed %2zu: last 120 s %.1f %%, effort %.1f, scale median %.1f, end %.1f, under 10 for %.0f %% of the second half, path %.0f %.0f %.0f %.0f %.0f %.0f\n", s,
                        rows[s][BAND_LAST], rows[s][EFFORT_LAST], rows[s][SCALE_MED], rows[s][SCALE_END], rows[s][BELOW],
                        std::exp(rows[s][Q0]), std::exp(rows[s][Q0 + 1]), std::exp(rows[s][Q0 + 2]), std::exp(rows[s][Q0 + 3]), std::exp(rows[s][Q0 + 4]), std::exp(rows[s][Q0 + 5]));
    return 0;
}
