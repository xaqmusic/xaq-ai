// =============================================================================
// pendulum_cart_bench.cpp — headless bench for the pendulum-cart rig
// =============================================================================
//
// Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md.  Stage P0 lives here: the rig's own gates, and a trace
// emitter.  No brain module is driven yet (P2 onward adds them).
//
//   pendulum_cart_bench --gate
//       runs the P0 gates and exits non-zero if any fails.
//
//   pendulum_cart_bench --run --policy zero|random|const --seed 3 --ticks 3000 [--accel 5] [--out trace.jsonl]
//       one JSON line per tick: the observation the brain may read, and under "truth" what only grading may read.
//       The random policy holds a uniform acceleration for 5-25 ticks at a time.
//
//   pendulum_cart_bench --p1 [--seeds 20] [--seconds 120] [--hz 50] [--ekf_q 0.15] [--disturbance 0] [--trace_dir DIR]
//       stage P1: the estimation floor under random commands, then every reference controller and floor on the
//       metric set of plan §6, mean and spread over seeds.  --disturbance D gives the pole's rate a seeded random
//       walk of D rad/s per sqrt(s) (0 = a perfectly quiet rig); it applies to --hash as well.  Every run starts from the power-on hang and a one-second
//       random jostle drawn from the seed, so deterministic controllers differ across seeds.
//
//   pendulum_cart_bench --p2_truth [--seeds 20] [--seconds 120] [--disturbance 0]
//       stage P2, first reading: how much of the pole's rate a node, a path state or a two-reading history pins down,
//       against node width, read from the truth.  No learner.
//
//   pendulum_cart_bench --hash --controller rest|random|greedy|reference|reference_encoder [--placed] [--seconds 60]
//       the observation-trace hash of seed 0 under one controller, for comparison with the Godot scene's.
//
// Nothing here is a learner and nothing here grades one.

#include "ogma/body/PendulumCart.hpp"
#include "ogma/body/PendulumCartReference.hpp"

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using ogma::body::PendulumCart;
using ogma::body::PendulumCartParams;
using namespace ogma::body;

namespace {

uint64_t fnv(uint64_t h, int64_t v) {
    for (int i = 0; i < 8; ++i) { h ^= static_cast<uint64_t>(v >> (8 * i)) & 0xFF; h *= 0x100000001B3ull; }
    return h;
}

uint64_t trace_hash(uint64_t seed, int ticks) {
    PendulumCart rig;
    PendulumCartRandom pol(seed, rig.params().accel_max);
    uint64_t h = 0xCBF29CE484222325ull;
    for (int t = 0; t < ticks; ++t) {
        rig.step(pol.next());
        auto o = rig.observe();
        h = fnv(h, o.steps); h = fnv(h, o.encoder); h = fnv(h, (o.switch_low ? 1 : 0) | (o.switch_high ? 2 : 0));
    }
    return h;
}

int failures = 0;
void gate(const char* name, bool ok, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
void gate(const char* name, bool ok, const char* fmt, ...) {
    char buf[512];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    std::printf("%s  %-34s %s\n", ok ? "PASS" : "FAIL", name, buf);
    if (!ok) ++failures;
}

// Worst relative energy error over `seconds` with the cart still and the pivot frictionless.
double energy_drift(double theta0, double seconds) {
    PendulumCartParams p; p.viscous = 0.0; p.coulomb = 0.0;
    PendulumCart rig(p);
    rig.reset(theta0, 0.0);
    const double e0 = rig.energy(), scale = p.gravity * p.pole_length;
    double worst = 0.0;
    const int ticks = static_cast<int>(seconds / p.tick_dt);
    for (int t = 0; t < ticks; ++t) { rig.step(0.0); worst = std::max(worst, std::abs(rig.energy() - e0) / scale); }
    return worst;
}

int run_gates() {
    const PendulumCartParams def;
    const double L = def.pole_length, g = def.gravity;

    // 1. Energy: cart still, no friction, ten minutes.  A small swing, and a fall from near upright through the bottom.
    {
        const double a = energy_drift(M_PI - 1.0, 600.0), b = energy_drift(0.3, 600.0);
        gate("energy, swing of 1 rad", a <= 1e-4, "worst |dE|/(gL) = %.2e (limit 1e-4)", a);
        gate("energy, fall from 0.3 rad", b <= 1e-4, "worst |dE|/(gL) = %.2e (limit 1e-4)", b);
    }

    // 2. Hanging period, small swing, no friction: 2*pi*sqrt(L/g).
    {
        PendulumCartParams p; p.viscous = 0.0; p.substeps = 20;
        PendulumCart rig(p);
        rig.reset(M_PI + 0.05, 0.0);
        const double h = p.tick_dt;
        std::vector<double> ups; double prev = rig.truth().theta - M_PI;
        for (int t = 1; t <= 3000 && ups.size() < 21; ++t) {
            rig.step(0.0);
            const double cur = rig.truth().theta - M_PI;
            if (prev < 0.0 && cur >= 0.0) ups.push_back((t - 1 + (-prev) / (cur - prev)) * h);
            prev = cur;
        }
        const double period = ups.size() >= 2 ? (ups.back() - ups.front()) / static_cast<double>(ups.size() - 1) : 0.0;
        const double want = 2.0 * M_PI * std::sqrt(L / g);
        gate("hanging period", std::abs(period / want - 1.0) <= 0.01, "%.4f s against %.4f s (%.2f %%)", period, want,
             100.0 * (period / want - 1.0));
    }

    // 3. Fall from upright: a small tilt grows as cosh(t/tau), tau = sqrt(L/g).
    {
        PendulumCartParams p; p.viscous = 0.0; p.tick_dt = 0.001; p.substeps = 1;
        PendulumCart rig(p);
        const double th0 = 1e-3, target = th0 * std::cosh(1.0);
        rig.reset(th0, 0.0);
        double prev = th0, tau = 0.0;
        for (int t = 1; t <= 2000; ++t) {
            rig.step(0.0);
            const double cur = rig.truth().theta;
            if (cur >= target) { tau = (t - 1 + (target - prev) / (cur - prev)) * p.tick_dt; break; }
            prev = cur;
        }
        const double want = std::sqrt(L / g);
        gate("fall time constant", std::abs(tau / want - 1.0) <= 0.01, "%.4f s against %.4f s = %.1f ticks at 50 Hz", tau,
             want, want / def.tick_dt);
    }

    // 4. Sign of the command: the cart accelerating toward +x tips an upright pole toward -x.
    {
        PendulumCart rig; rig.reset(0.0, 0.0);
        rig.step(5.0);
        gate("command sign", rig.truth().theta < 0.0 && rig.truth().x > 0.0, "theta %.5f rad, x %.5f m after one tick of +5",
             rig.truth().theta, rig.truth().x);
    }

    // 5. The drive's envelope and the rail's end: full command held for five seconds.
    {
        PendulumCart rig;
        double vmax = 0.0, xmax = 0.0, wmax = 0.0; bool finite = true, sw = false; int first_sw = -1;
        for (int t = 0; t < 250; ++t) {
            rig.step(1e6);
            auto const& s = rig.truth();
            finite = finite && std::isfinite(s.x) && std::isfinite(s.v) && std::isfinite(s.theta) && std::isfinite(s.omega);
            vmax = std::max(vmax, std::abs(s.v)); xmax = std::max(xmax, std::abs(s.x)); wmax = std::max(wmax, std::abs(s.omega));
            if (rig.observe().switch_high && first_sw < 0) first_sw = t;
            sw = rig.observe().switch_high;
        }
        const double stop = def.travel + def.stop_margin;
        gate("speed limit held", vmax <= def.speed_max + 1e-12, "peak |v| = %.4f m/s (limit %.2f)", vmax, def.speed_max);
        gate("command clipped", rig.clipped_ticks() == 250, "%" PRIu64 " of 250 ticks clipped to %.0f m/s^2",
             rig.clipped_ticks(), def.accel_max);
        gate("hard stop holds", finite && xmax <= stop + 1e-9 && rig.truth().v == 0.0 && rig.stop_hits() == 1,
             "peak |x| = %.4f m (stop %.2f), v = %.3f, hits = %" PRIu64, xmax, stop, rig.truth().v, rig.stop_hits());
        gate("limit switch reads", sw && first_sw >= 0 && !rig.observe().switch_low, "high switch from tick %d", first_sw);
        gate("pole survives the stop", finite && wmax < 50.0, "peak |omega| = %.2f rad/s", wmax);
    }

    // 6. Encoder: zero at the power-on hang, +/- one revolution reads +/- the count, error within half a count.
    {
        PendulumCart rig;
        const bool zero = rig.observe().encoder == 0;
        rig.reset(M_PI + 2.0 * M_PI, 0.0);
        const int64_t turn = rig.observe().encoder;
        PendulumCartRandom pol(11, def.accel_max);
        PendulumCart r2; double worst = 0.0;
        const double per = 2.0 * M_PI / def.encoder_counts;
        for (int t = 0; t < 5000; ++t) {
            r2.step(pol.next());
            worst = std::max(worst, std::abs(M_PI + r2.observe().encoder * per - r2.truth().theta));
        }
        gate("encoder", zero && turn == def.encoder_counts && worst <= 0.5 * per + 1e-12,
             "zero at hang %s, one turn = %" PRId64 " counts, worst error %.3f of a count", zero ? "yes" : "NO", turn,
             worst / per);
    }

    // 7. Step count follows the cart to within half a step.
    {
        PendulumCart rig; PendulumCartRandom pol(5, def.accel_max); double worst = 0.0;
        for (int t = 0; t < 5000; ++t) {
            rig.step(pol.next());
            worst = std::max(worst, std::abs(rig.observe().steps * def.step_length - rig.truth().x));
        }
        gate("step count", worst <= 0.5 * def.step_length + 1e-15, "worst error %.3f of a step", worst / def.step_length);
    }

    // 8. Determinism: the same seed gives the same observation trace, a different seed a different one.
    {
        const uint64_t a = trace_hash(3, 30000), b = trace_hash(3, 30000), c = trace_hash(4, 30000);
        gate("determinism", a == b && a != c, "seed 3: %016" PRIx64 " twice; seed 4: %016" PRIx64, a, c);
    }

    // 9. Friction on: a free swing loses energy and never gains it.
    {
        PendulumCart rig; rig.reset(M_PI - 1.0, 0.0);
        double prev = rig.energy(); bool mono = true;
        for (int t = 0; t < 3000; ++t) { rig.step(0.0); mono = mono && rig.energy() <= prev + 1e-12; prev = rig.energy(); }
        const double amp = std::acos(std::clamp(prev / (g * L), -1.0, 1.0));
        gate("friction only removes energy", mono && M_PI - amp < 1.0, "swing 1.00 -> %.3f rad after 60 s", M_PI - amp);
    }

    std::printf("%s: %d gate(s) failed\n", failures ? "P0 FAIL" : "P0 PASS", failures);
    return failures ? 1 : 0;
}

// ---------------------------------------------------------------------------------------------------------------------
// Stage P1
// ---------------------------------------------------------------------------------------------------------------------
struct Stat {
    std::vector<double> v;
    void add(double x) { v.push_back(x); }
    double mean() const { double s = 0; for (double x : v) s += x; return v.empty() ? 0.0 : s / v.size(); }
    double sd() const {
        if (v.size() < 2) return 0.0;
        const double m = mean(); double s = 0; for (double x : v) s += (x - m) * (x - m);
        return std::sqrt(s / (v.size() - 1));
    }
    double min() const { double m = 1e300; for (double x : v) m = std::min(m, x); return v.empty() ? 0.0 : m; }
};

double g_disturbance = 0.0;      // --disturbance: random walk of the pole's rate, rad/s per sqrt(s)

PendulumCartParams params_at(int hz) {
    PendulumCartParams p;
    p.disturbance = g_disturbance;
    p.tick_dt = 1.0 / hz; p.substeps = std::max(1, 1000 / hz);
    return p;
}

void p1_estimator(int seeds, double seconds, int hz, double ekf_q) {
    const PendulumCartParams p = params_at(hz);
    const int ticks = static_cast<int>(seconds * hz);
    const int ks[3] = {hz / 50, 5 * hz / 50, 25 * hz / 50};          // 20, 100 and 500 ms ahead
    const double per = 2.0 * M_PI / p.encoder_counts, deg = 180.0 / M_PI;
    Stat nis, e_om, e_diff, sw, e_ekf[3], e_pers[3], e_lin[3];
    for (int seed = 0; seed < seeds; ++seed) {
        PendulumCart rig(p); PendulumCartEkf ekf(p, ekf_q); PendulumCartRandom pol(1000 + seed, p.accel_max);
        rig.seed_disturbance(2000 + seed);
        std::vector<double> us(ticks), th(ticks), meas(ticks), dif(ticks);
        std::vector<std::array<double, 3>> pred(ticks);
        std::vector<PendulumCartEkf> snap; snap.reserve(ticks);
        double so = 0, sd = 0; int64_t prev = 0; uint64_t swt = 0;
        for (int t = 0; t < ticks; ++t) {
            us[t] = pol.centred(rig.truth().x, rig.truth().v);
            rig.step(us[t]);
            auto o = rig.observe();
            ekf.step(us[t], o.encoder);
            th[t] = rig.truth().theta; meas[t] = M_PI + o.encoder * per;
            dif[t] = (o.encoder - prev) * per / p.tick_dt; prev = o.encoder;
            so += std::pow(ekf.omega() - rig.truth().omega, 2); sd += std::pow(dif[t] - rig.truth().omega, 2);
            swt += (o.switch_low || o.switch_high);
            snap.push_back(ekf);
        }
        double se[3] = {}, sp[3] = {}, sl[3] = {}; int n[3] = {};
        for (int t = 1; t < ticks; ++t) for (int i = 0; i < 3; ++i) {
            const int k = ks[i];
            if (t + k >= ticks) continue;
            const double want = th[t + k];
            se[i] += std::pow(snap[t].predict_theta(&us[t + 1], k) - want, 2);
            sp[i] += std::pow(meas[t] - want, 2);
            sl[i] += std::pow(meas[t] + dif[t] * k * p.tick_dt - want, 2);
            ++n[i];
        }
        nis.add(ekf.nis_mean()); e_om.add(std::sqrt(so / ticks)); e_diff.add(std::sqrt(sd / ticks)); sw.add(100.0 * swt / ticks);
        for (int i = 0; i < 3; ++i) { e_ekf[i].add(deg * std::sqrt(se[i] / n[i])); e_pers[i].add(deg * std::sqrt(sp[i] / n[i])); e_lin[i].add(deg * std::sqrt(sl[i] / n[i])); }
    }
    std::printf("\nESTIMATION FLOOR  random commands, %d seeds x %.0f s at %d Hz, ekf_q = %.2f rad/s^2\n", seeds, seconds, hz, ekf_q);
    std::printf("  disturbance on the pole          %.3f rad/s per sqrt(s)\n", g_disturbance);
    std::printf("  NIS (1 is consistent)            %.3f +- %.3f\n", nis.mean(), nis.sd());
    std::printf("  rate error, RMS rad/s            filter %.4f +- %.4f     differencing %.4f +- %.4f\n", e_om.mean(), e_om.sd(), e_diff.mean(), e_diff.sd());
    std::printf("  time on a limit switch           %.2f %%\n", sw.mean());
    std::printf("  angle prediction error, RMS deg  %10s %12s %14s\n", "filter", "persistence", "constant rate");
    const char* names[3] = {" 20 ms", "100 ms", "500 ms"};
    for (int i = 0; i < 3; ++i)
        std::printf("    %s ahead (%2d ticks)         %10.4f %12.3f %14.3f\n", names[i], ks[i], e_ekf[i].mean(), e_pers[i].mean(), e_lin[i].mean());
}

using Ctl = PendulumCartController;

struct Row {
    Stat upright, band, longest, holds, falls, first, x, sw, stops, accel, limit, hold_rate, hold_theta; int held_runs = 0;
};

Row p1_controller(Ctl ctl, bool placed, int seeds, double seconds, int hz, double ekf_q, std::string const& trace,
                  bool print_hash = false) {
    const PendulumCartParams p = params_at(hz);
    const int ticks = static_cast<int>(seconds * hz);
    Row row;
    for (int seed = 0; seed < seeds; ++seed) {
        PendulumCartSession ses;
        ses.configure(p, ctl, placed, static_cast<uint64_t>(seed), ekf_q);
        FILE* f = (seed == 0 && !trace.empty()) ? std::fopen(trace.c_str(), "w") : nullptr;
        for (int t = 0; t < ticks; ++t) {
            const double u = ses.tick();
            auto const& s = ses.rig().truth();
            if (f) std::fprintf(f, "{\"t\":%d,\"u\":%.4f,\"x\":%.5f,\"v\":%.5f,\"theta\":%.6f,\"omega\":%.5f,\"hold\":%d}\n", t, u,
                                s.x, s.v, s.theta, s.omega, ses.holding() ? 1 : 0);
        }
        if (f) std::fclose(f);
        if (seed == 0 && print_hash) std::printf("  trace hash, seed 0, %d ticks: %016" PRIx64 "\n", ticks, ses.hash());
        PendulumCartMetrics const& m = ses.metrics();
        auto const& rig = ses.rig();
        row.upright.add(100 * m.upright_share()); row.band.add(100 * m.band_share());
        row.longest.add(m.longest / static_cast<double>(hz)); row.holds.add(m.holds); row.falls.add(m.falls());
        if (m.first_hold_tick >= 0) { row.first.add(m.first_hold_tick / static_cast<double>(hz)); ++row.held_runs; }
        row.x.add(m.rms_x()); row.sw.add(100.0 * m.switch_ticks / m.ticks); row.stops.add(static_cast<double>(rig.stop_hits()));
        row.accel.add(m.rms_accel()); row.limit.add(100 * m.limit_share());
        if (m.holds) { row.hold_rate.add(m.hold_rate_max); row.hold_theta.add(m.hold_theta_max * 180.0 / M_PI); }
    }
    return row;
}

int run_p1(int seeds, double seconds, int hz, double ekf_q, std::string const& trace_dir) {
    p1_estimator(seeds, std::min(seconds, 120.0), hz, ekf_q);
    struct Arm { const char* name; Ctl ctl; bool placed; };
    const Arm arms[] = {
        {"cart at rest",              Ctl::Rest,         false},
        {"random command",            Ctl::Random,       false},
        {"one-tick greedy",           Ctl::Greedy,       false},
        {"reference, true state",     Ctl::Reference,    false},
        {"reference, encoder only",   Ctl::ReferenceEncoder, false},
        {"placed: cart at rest",      Ctl::Rest,         true},
        {"placed: one-tick greedy",   Ctl::Greedy,       true},
        {"placed: reference, true",   Ctl::Reference,    true},
        {"placed: reference, encoder",Ctl::ReferenceEncoder, true},
    };
    const PendulumCartMetricParams mp;
    std::printf("\nCONTROL  %d seeds x %.0f s at %d Hz.  upright = within %.0f deg and below %.1f rad/s; a hold is %d s of it.\n",
                seeds, seconds, hz, mp.band * 180 / M_PI, mp.rate, 1);
    std::printf("  'placed' runs start with the pole set near upright; the others start hanging after a 1 s random jostle.\n\n");
    std::printf("  %-27s %13s %7s %15s %6s %6s %13s %7s %6s %6s %7s %7s\n", "controller", "upright %", "band %", "longest hold s",
                "holds", "falls", "first hold s", "x rms", "sw %", "stops", "a rms", "a lim %");
    for (auto const& a : arms) {
        std::string tr = trace_dir.empty() ? "" : trace_dir + "/" + std::string(a.placed ? "placed_" : "hang_") +
                         (a.ctl == Ctl::Rest ? "zero" : a.ctl == Ctl::Random ? "random" : a.ctl == Ctl::Greedy ? "greedy" :
                          a.ctl == Ctl::Reference ? "ref_true" : "ref_ekf") + ".jsonl";
        Row r = p1_controller(a.ctl, a.placed, seeds, seconds, hz, ekf_q, tr);
        char first[32];
        if (r.held_runs) std::snprintf(first, sizeof first, "%5.2f (%d/%d)", r.first.mean(), r.held_runs, seeds);
        else std::snprintf(first, sizeof first, "never (0/%d)", seeds);
        std::printf("  %-27s %6.2f+-%5.2f %7.2f %7.1f+-%6.1f %6.1f %6.1f %13s %7.3f %6.2f %6.1f %7.2f %7.2f\n", a.name,
                    r.upright.mean(), r.upright.sd(), r.band.mean(), r.longest.mean(), r.longest.sd(), r.holds.mean(), r.falls.mean(),
                    first, r.x.mean(), r.sw.mean(), r.stops.mean(), r.accel.mean(), r.limit.mean());
        if (a.ctl == Ctl::Reference || a.ctl == Ctl::ReferenceEncoder)
            std::printf("  %-27s inside a hold: worst rate %.2f rad/s, worst angle %.2f deg (mean over runs); shortest longest-hold %.1f s\n", "",
                        r.hold_rate.mean(), r.hold_theta.mean(), r.longest.min());
    }
    return 0;
}

// ---------------------------------------------------------------------------------------------------------------------
// Stage P2, the truth reading (plan §4.1): before any learning, how much of the pole's unsensed rate does each kind of
// state pin down, as a function of node width?  The "nodes" here are a uniform grid over the encoder's angle: a ruler for
// this one question, not a vocabulary any brain uses (the EPM's nodes take its place from the next step on).
//
//   node     the current node alone
//   path     (node, came-from node, pace): pace = bucket(max(ticks the last crossing took, ticks here so far))
//   history  (node, the last tick's change in angle), the change binned as coarsely, relative to its spread, as the angle is
//   linear   the node chooses a small linear read of the rate from (the last tick's change, the command held over it):
//            the node names the regime, and the rate is carried as a continuous number inside it
//
// Each state's mean rate is learned on half the seeds and read on the other half: the error is what a reader of that
// state alone would make about the true rate.  A state unseen in training falls back to its node, then to the global mean.
// ---------------------------------------------------------------------------------------------------------------------
struct P2Tick { int64_t enc; double theta, omega, ekf_omega, u; };

std::vector<std::vector<P2Tick>> p2_collect(Ctl ctl, int seeds, double seconds, int hz) {
    const PendulumCartParams p = params_at(hz);
    const int ticks = static_cast<int>(seconds * hz);
    std::vector<std::vector<P2Tick>> runs;
    for (int seed = 0; seed < seeds; ++seed) {
        PendulumCartSession ses; ses.configure(p, ctl, false, static_cast<uint64_t>(seed));
        std::vector<P2Tick> r; r.reserve(ticks);
        for (int t = 0; t < ticks; ++t) {
            const double u = ses.tick();
            r.push_back({ses.rig().observe().encoder, ses.rig().truth().theta, ses.rig().truth().omega, ses.ekf().omega(), u});
        }
        runs.push_back(std::move(r));
    }
    return runs;
}

int pace_bucket(int d) { return d <= 1 ? 0 : d == 2 ? 1 : d <= 4 ? 2 : d <= 8 ? 3 : d <= 16 ? 4 : 5; }

// rate ~ a + b * change + c * command, by least squares, per node
struct Lin {
    double A[3][3] = {}, y[3] = {}, c[3] = {0, 0, 0}; double n = 0; bool solved = false;
    void add(double d, double u, double om) { const double x[3] = {1.0, d, u}; for (int i = 0; i < 3; ++i) { y[i] += x[i] * om; for (int j = 0; j < 3; ++j) A[i][j] += x[i] * x[j]; } ++n; }
    void solve() {
        solved = true; if (n < 8) return;
        double M[3][4];
        for (int i = 0; i < 3; ++i) { for (int j = 0; j < 3; ++j) M[i][j] = A[i][j] + (i == j ? 1e-9 * (1.0 + A[i][i]) : 0.0); M[i][3] = y[i]; }
        for (int i = 0; i < 3; ++i) {
            int piv = i; for (int r = i + 1; r < 3; ++r) if (std::abs(M[r][i]) > std::abs(M[piv][i])) piv = r;
            for (int k = 0; k < 4; ++k) std::swap(M[i][k], M[piv][k]);
            if (std::abs(M[i][i]) < 1e-300) return;
            for (int r = 0; r < 3; ++r) if (r != i) { const double f = M[r][i] / M[i][i]; for (int k = i; k < 4; ++k) M[r][k] -= f * M[i][k]; }
        }
        for (int i = 0; i < 3; ++i) c[i] = M[i][3] / M[i][i];
    }
    bool ok() const { return n >= 8; }
    double read(double d, double u) const { return c[0] + c[1] * d + c[2] * u; }
};

struct Acc { double s = 0, n = 0; double mean() const { return n > 0 ? s / n : 0.0; } };
struct Err { double se[3] = {0, 0, 0}; double n[3] = {0, 0, 0};
    void add(double e, bool band, bool slow) { se[0] += e * e; ++n[0]; if (band) { se[1] += e * e; ++n[1]; } if (slow) { se[2] += e * e; ++n[2]; } }
    double rms(int i) const { return n[i] > 0 ? std::sqrt(se[i] / n[i]) : 0.0; } };

void p2_truth_table(const char* title, std::vector<std::vector<P2Tick>> const& runs, int hz) {
    const PendulumCartParams p = params_at(hz);
    const double per = 2.0 * M_PI / p.encoder_counts, dt = p.tick_dt;
    const int skip = hz;                                     // the jostle
    // spread of the one-tick change, for the history arm's bin
    double sd2 = 0; int64_t nd = 0;
    for (auto const& r : runs) for (size_t t = skip + 1; t < r.size(); ++t) { const double d = (r[t].enc - r[t - 1].enc) * per; sd2 += d * d; ++nd; }
    const double sd_delta = std::sqrt(sd2 / std::max<int64_t>(1, nd)), sd_theta = M_PI / std::sqrt(3.0);
    Err e_ekf, e_diff;
    for (size_t ri = runs.size() / 2; ri < runs.size(); ++ri) for (size_t t = skip + 1; t < runs[ri].size(); ++t) {
        auto const& k = runs[ri][t]; const double th = wrap_pi(k.theta);
        const bool band = std::abs(th) < 10.0 * M_PI / 180.0, slow = band && std::abs(k.omega) < 1.0;
        e_ekf.add(k.ekf_omega - k.omega, band, slow);
        e_diff.add((k.enc - runs[ri][t - 1].enc) * per / dt - k.omega, band, slow);
    }
    std::printf("\n%s\n", title);
    std::printf("  test ticks: %.0f, of them within 10 deg of upright %.0f, and also below 1 rad/s %.0f\n", e_ekf.n[0], e_ekf.n[1], e_ekf.n[2]);
    std::printf("  rate error, RMS rad/s          %8s %8s %8s %12s\n", "all", "in band", "upright", "states used");
    std::printf("  %-30s %8.3f %8.3f %8.3f\n", "reference estimator (floor)", e_ekf.rms(0), e_ekf.rms(1), e_ekf.rms(2));
    std::printf("  %-30s %8.3f %8.3f %8.3f\n", "differencing two readings", e_diff.rms(0), e_diff.rms(1), e_diff.rms(2));
    const double widths[] = {20.0, 10.0, 5.0, 2.0, 1.0, 0.5};
    for (double wdeg : widths) {
        const int N = static_cast<int>(std::lround(360.0 / wdeg));
        const double w = 2.0 * M_PI / N, wc = w / per;                         // node width in rad and in encoder counts
        const double hbin = std::max(per, w * sd_delta / sd_theta);              // history bin for the one-tick change
        std::map<int64_t, Acc> m_node, m_path, m_hist; Acc global;
        std::map<int64_t, Lin> m_lin;
        Err e_node, e_path, e_hist, e_lin;
        for (size_t ri = 0; ri < runs.size(); ++ri) {
            const bool train = ri < runs.size() / 2;
            auto const& r = runs[ri];
            int node = -1, came = -1, d_prev = 0, d_now = 0;
            for (size_t t = 0; t < r.size(); ++t) {
                // angle from upright in counts, on the ring [0, counts)
                const double c = static_cast<double>(((r[t].enc + p.encoder_counts / 2) % p.encoder_counts + p.encoder_counts) % p.encoder_counts);
                int cand = std::min(N - 1, static_cast<int>(c / wc));
                if (node >= 0 && cand != node) {
                    // hysteresis of one count: stay unless the reading is a full count past the node's edge
                    const double lo = node * wc, hi = (node + 1) * wc;
                    double past = c < lo ? lo - c : c >= hi ? c - hi + 1e-9 : 0.0;
                    past = std::min(past, p.encoder_counts - past);
                    if (past < 1.0) cand = node;
                }
                if (cand != node) { came = node; d_prev = d_now; d_now = 0; node = cand; }
                ++d_now;
                if (t < static_cast<size_t>(skip) + 1) continue;
                const int pb = pace_bucket(std::max(d_prev, d_now));
                const int64_t k_node = node;
                const int64_t k_path = (static_cast<int64_t>(node) * (N + 1) + (came + 1)) * 6 + pb;
                const int64_t dq = std::llround((r[t].enc - r[t - 1].enc) * per / hbin);
                const int64_t k_hist = static_cast<int64_t>(node) * 100003 + (dq + 50000);
                const double om = r[t].omega;
                if (train) {
                    auto add = [&](Acc& a) { a.s += om; a.n += 1; };
                    add(m_node[k_node]); add(m_path[k_path]); add(m_hist[k_hist]); add(global);
                    m_lin[k_node].add((r[t].enc - r[t - 1].enc) * per, r[t].u, om);
                } else {
                    const double th = wrap_pi(r[t].theta);
                    const bool band = std::abs(th) < 10.0 * M_PI / 180.0, slow = band && std::abs(om) < 1.0;
                    auto nd_it = m_node.find(k_node);
                    const double base = nd_it != m_node.end() ? nd_it->second.mean() : global.mean();
                    auto pt = m_path.find(k_path); auto ht = m_hist.find(k_hist);
                    e_node.add(base - om, band, slow);
                    e_path.add((pt != m_path.end() ? pt->second.mean() : base) - om, band, slow);
                    e_hist.add((ht != m_hist.end() ? ht->second.mean() : base) - om, band, slow);
                    auto lt = m_lin.find(k_node);
                    if (lt != m_lin.end() && !lt->second.solved) lt->second.solve();
                    e_lin.add((lt != m_lin.end() && lt->second.ok() ? lt->second.read((r[t].enc - r[t - 1].enc) * per, r[t].u) : base) - om, band, slow);
                }
            }
        }
        char lab[64];
        std::snprintf(lab, sizeof lab, "%4.1f deg nodes (%3d)  node", wdeg, N);
        std::printf("  %-30s %8.3f %8.3f %8.3f %12zu\n", lab, e_node.rms(0), e_node.rms(1), e_node.rms(2), m_node.size());
        std::printf("  %-30s %8.3f %8.3f %8.3f %12zu\n", "                       path", e_path.rms(0), e_path.rms(1), e_path.rms(2), m_path.size());
        std::printf("  %-30s %8.3f %8.3f %8.3f %12zu\n", "                       history", e_hist.rms(0), e_hist.rms(1), e_hist.rms(2), m_hist.size());
        std::printf("  %-30s %8.3f %8.3f %8.3f %12zu\n", "                       linear", e_lin.rms(0), e_lin.rms(1), e_lin.rms(2), m_lin.size());
    }
}

int run_p2_truth(int seeds, double seconds, int hz) {
    std::printf("P2 TRUTH READING  %d seeds x %.0f s at %d Hz, disturbance %.2f; states learned on half the seeds, read on the other half\n",
                seeds, seconds, hz, g_disturbance);
    p2_truth_table("A. RANDOM COMMANDS from hanging (the excitation the filter learns from)", p2_collect(Ctl::Random, seeds, seconds, hz), hz);
    p2_truth_table("B. REFERENCE CONTROLLER from hanging (a swing-up, then a hold: where balance lives)", p2_collect(Ctl::ReferenceEncoder, seeds, seconds, hz), hz);
    return 0;
}

int run_trace(std::string const& policy, uint64_t seed, int ticks, double accel, std::string const& out) {
    FILE* f = out.empty() ? stdout : std::fopen(out.c_str(), "w");
    if (!f) { std::fprintf(stderr, "cannot open %s\n", out.c_str()); return 2; }
    PendulumCart rig;
    PendulumCartRandom pol(seed, rig.params().accel_max);
    std::fprintf(f, "{\"header\":true,\"policy\":\"%s\",\"seed\":%" PRIu64 ",\"ticks\":%d,\"tick_dt\":%.6f,"
                    "\"pole_length\":%.4f,\"encoder_counts\":%d,\"step_length\":%.9f,\"travel\":%.3f,"
                    "\"accel_max\":%.2f,\"speed_max\":%.2f,\"viscous\":%.4f}\n",
                 policy.c_str(), seed, ticks, rig.params().tick_dt, rig.params().pole_length, rig.params().encoder_counts,
                 rig.params().step_length, rig.params().travel, rig.params().accel_max, rig.params().speed_max,
                 rig.params().viscous);
    for (int t = 0; t < ticks; ++t) {
        const double u = policy == "random" ? pol.next() : policy == "const" ? accel : 0.0;
        rig.step(u);
        auto o = rig.observe(); auto const& s = rig.truth();
        std::fprintf(f, "{\"t\":%d,\"u\":%.6f,\"steps\":%" PRId64 ",\"enc\":%" PRId64 ",\"sw_lo\":%d,\"sw_hi\":%d,"
                        "\"truth\":{\"x\":%.9f,\"v\":%.9f,\"theta\":%.9f,\"omega\":%.9f,\"a\":%.6f}}\n",
                     t, u, o.steps, o.encoder, o.switch_low ? 1 : 0, o.switch_high ? 1 : 0, s.x, s.v, s.theta, s.omega,
                     s.accel);
    }
    if (f != stdout) std::fclose(f);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    bool do_gate = false, do_run = false, do_p1 = false, do_hash = false, placed = false, do_p2_truth = false;
    std::string policy_name = "reference";
    int seeds = 20, hz = 50; double seconds = 120.0, ekf_q = 0.15; std::string trace_dir;
    std::string policy = "zero", out;
    uint64_t seed = 0; int ticks = 3000; double accel = 0.0;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto val = [&](const char* name) -> const char* {
            if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", name); std::exit(2); }
            return argv[++i];
        };
        if      (a == "--gate")   do_gate = true;
        else if (a == "--run")    do_run = true;
        else if (a == "--p1")     do_p1 = true;
        else if (a == "--hash")   do_hash = true;
        else if (a == "--p2_truth") do_p2_truth = true;
        else if (a == "--disturbance") g_disturbance = std::atof(val("--disturbance"));
        else if (a == "--placed") placed = true;
        else if (a == "--controller") policy_name = val("--controller");
        else if (a == "--seeds")  seeds = std::atoi(val("--seeds"));
        else if (a == "--seconds") seconds = std::atof(val("--seconds"));
        else if (a == "--hz")     hz = std::atoi(val("--hz"));
        else if (a == "--ekf_q")  ekf_q = std::atof(val("--ekf_q"));
        else if (a == "--trace_dir") trace_dir = val("--trace_dir");
        else if (a == "--policy") policy = val("--policy");
        else if (a == "--seed")   seed = std::strtoull(val("--seed"), nullptr, 10);
        else if (a == "--ticks")  ticks = std::atoi(val("--ticks"));
        else if (a == "--accel")  accel = std::atof(val("--accel"));
        else if (a == "--out")    out = val("--out");
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    if (policy != "zero" && policy != "random" && policy != "const") { std::fprintf(stderr, "unknown policy\n"); return 2; }
    if (do_gate) return run_gates();
    if (do_hash) {
        const Ctl c = controller_from_name(policy_name);
        p1_controller(c, placed, 1, seconds, hz, ekf_q, "", true);
        return 0;
    }
    if (do_p2_truth) return run_p2_truth(seeds, seconds, hz);
    if (do_p1)   return run_p1(seeds, seconds, hz, ekf_q, trace_dir);
    if (do_run)  return run_trace(policy, seed, ticks, accel, out);
    std::fprintf(stderr, "usage: pendulum_cart_bench --gate | --run --policy zero|random|const --seed N --ticks N [--accel A] [--out F]\n");
    return 2;
}
