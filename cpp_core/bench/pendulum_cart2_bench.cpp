// =============================================================================
// pendulum_cart2_bench.cpp — headless bench for the two-link pendulum-cart rig (plan §12, stage D0)
// =============================================================================
//
//   pendulum_cart2_bench --gate
//       the body's own gates: energy, the one-link limit, the hanging normal modes, the upright's growth rates, the
//       encoders, determinism.  Exits non-zero if any fails.
//
//   pendulum_cart2_bench --truth [--seeds 20] [--seconds 60] [--start_deg 1] [--l1 0.30] [--l2 0.30] [--mu 0.5]
//       the truth reading: from a placed start near upright (a named scaffold), how long each controller keeps both
//       links up, against the tick rate and the disturbance.  Every controller here is an instrument given the true
//       model; none is a brain.
//         none        no command
//         lqr_truth   the two-link regulator on the true state: the ceiling
//         lqr_enc     the same regulator on what the brain may read: angles from the two encoders and the step count,
//                     rates by differencing one tick
//         one_link    the single rig's regulator on the lower link alone, blind to the upper link
//         lqr_gyro    the regulator on the encoders' angles and the TRUE rates: what a rate gyro on each link would add
//                     (--row only)
//
//   pendulum_cart2_bench --row --controller C [--hz 50] [--disturbance 0] [--tap 0] [--tap_every 0] ...   one row.
//
// "Fallen" is either link beyond 45 degrees from upright; "up" is both within 10 degrees.

#include "ogma/body/PendulumCart2.hpp"
#include "ogma/body/PendulumCartReference.hpp"

#include <cinttypes>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace ogma::body;

namespace {

int failures = 0;
void gate(const char* name, bool ok, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
void gate(const char* name, bool ok, const char* fmt, ...) {
    char buf[512];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    std::printf("%s  %-40s %s\n", ok ? "PASS" : "FAIL", name, buf);
    if (!ok) ++failures;
}

double energy_drift(double th1, double th2, double seconds) {
    PendulumCart2Params p; p.viscous = 0.0;
    PendulumCart2 rig(p);
    rig.reset(th1, th2);
    const double e0 = rig.energy(), scale = p.gravity * (p.length1 + p.mass_share * p.length2);
    double worst = 0.0;
    const int ticks = static_cast<int>(seconds / p.tick_dt);
    for (int t = 0; t < ticks; ++t) { rig.step(0.0); worst = std::max(worst, std::abs(rig.energy() - e0) / scale); }
    return worst;
}

// Period of the lower link's swing about the hang, started in a given mode shape (theta2/theta1 about the hang).
double mode_period(PendulumCart2Params p, double shape) {
    p.viscous = 0.0;
    PendulumCart2 rig(p);
    const double amp = 0.01;
    rig.reset(M_PI + amp, M_PI + amp * shape);
    std::vector<double> ups; double prev = rig.truth().theta1 - M_PI;
    for (int t = 1; t <= 6000 && ups.size() < 21; ++t) {
        rig.step(0.0);
        const double cur = rig.truth().theta1 - M_PI;
        if (prev < 0.0 && cur >= 0.0) ups.push_back((t - 1 + (-prev) / (cur - prev)) * p.tick_dt);
        prev = cur;
    }
    return ups.size() < 2 ? 0.0 : (ups.back() - ups.front()) / static_cast<double>(ups.size() - 1);
}

int run_gates() {
    const PendulumCart2Params def;
    const double L1 = def.length1, L2 = def.length2, mu = def.mass_share, g = def.gravity;

    // 1. Energy with the cart still and no friction: a small swing, and a chaotic tumble from near upright.
    {
        const double a = energy_drift(M_PI - 0.5, M_PI + 0.3, 600.0), b = energy_drift(0.3, -0.2, 120.0);
        gate("energy, swing about the hang, 600 s", a <= 1e-4, "worst |dE|/scale = %.2e (limit 1e-4)", a);
        gate("energy, tumble from near upright, 120 s", b <= 1e-3, "worst |dE|/scale = %.2e (limit 1e-3)", b);
    }

    // 2. Friction only ever removes energy (cart still).
    {
        PendulumCart2 rig(def);
        rig.reset(0.4, -0.3);
        double prev = rig.energy(), worst_rise = 0.0;
        for (int t = 0; t < 3000; ++t) { rig.step(0.0); worst_rise = std::max(worst_rise, rig.energy() - prev); prev = rig.energy(); }
        gate("friction never adds energy", worst_rise <= 1e-9, "largest rise in a tick = %.2e", worst_rise);
    }

    // 3. The one-link limit: with a weightless upper link the lower link is the single rig, under the same commands.
    //    Five seconds: a driven pendulum multiplies a rounding difference by about e^(6 t), so a longer run compares chaos.
    {
        PendulumCart2Params p; p.mass_share = 0.0;
        PendulumCart2 two(p); PendulumCart one;
        two.reset(M_PI - 0.7, M_PI - 0.7); one.reset(M_PI - 0.7);
        PendulumCartRandom pol(5, p.accel_max);
        double worst = 0.0;
        for (int t = 0; t < 250; ++t) {
            const double u = pol.next();
            two.step(u); one.step(u);
            worst = std::max(worst, std::abs(two.truth().theta1 - one.truth().theta))    ;
        }
        gate("one-link limit (weightless upper link)", worst <= 1e-6, "worst |theta1 - theta| over 5 s of random commands = %.2e rad", worst);
    }

    // 4. Hanging normal modes: w^4 L1 L2 (1 - mu) - w^2 g (L1 + L2) + g^2 = 0, shape theta2/theta1 = (g - w^2 L1)/(w^2 mu L2).
    {
        const double A = L1 * L2 * (1.0 - mu), B = g * (L1 + L2), C = g * g, disc = std::sqrt(B * B - 4.0 * A * C);
        for (int m = 0; m < 2; ++m) {
            const double w2 = (m == 0 ? B - disc : B + disc) / (2.0 * A), want = 2.0 * M_PI / std::sqrt(w2);
            const double shape = (g - w2 * L1) / (w2 * mu * L2), got = mode_period(def, shape);
            gate(m == 0 ? "hanging mode, links together" : "hanging mode, links opposed", std::abs(got - want) <= 2e-3 * want,
                 "period %.5f s, theory %.5f s (shape %.3f)", got, want, shape);
        }
    }

    // 5. The upright's growth: started along the fast unstable mode, the lean grows at the fast rate.
    {
        double fast, slow; PendulumCart2Reference::unstable_rates(def, fast, slow);
        PendulumCart2Params p; p.viscous = 0.0;
        const double shape = (g - fast * fast * L1) / (fast * fast * mu * L2);
        PendulumCart2 rig(p);
        const double amp = 1e-7;
        rig.reset(amp, amp * shape, amp * fast, amp * shape * fast);
        const int ticks = 10;
        for (int t = 0; t < ticks; ++t) rig.step(0.0);
        const double got = std::log(std::abs(rig.truth().theta1) / amp) / (ticks * p.tick_dt);
        gate("upright, fast mode's growth rate", std::abs(got - fast) <= 1e-3 * fast, "%.4f /s, theory %.4f /s (slow mode %.4f /s)", got, fast, slow);
    }

    // 6. Encoders: the joint encoder reads the upper link against the lower one; both read 0 at the hang.
    {
        PendulumCart2 rig(def);
        auto o = rig.observe();
        const bool zero = o.encoder1 == 0 && o.encoder2 == 0 && o.steps == 0;
        rig.reset(M_PI + M_PI / 2.0, M_PI + M_PI / 2.0 + M_PI / 4.0);
        o = rig.observe();
        gate("encoders", zero && o.encoder1 == 600 && o.encoder2 == 300, "at a quarter and an eighth turn: %" PRId64 ", %" PRId64 " (want 600, 300)", o.encoder1, o.encoder2);
    }

    // 7. Determinism, and the disturbance at 0 leaves the body unchanged.
    {
        auto run = [](double dist, uint64_t seed) {
            PendulumCart2Params p; p.disturbance = dist;
            PendulumCart2 rig(p); rig.seed_disturbance(seed); rig.reset(0.02, -0.01);
            PendulumCartRandom pol(9, p.accel_max);
            for (int t = 0; t < 1000; ++t) rig.step(pol.next());
            return rig.truth().theta1 + 3.0 * rig.truth().theta2;
        };
        const bool same = run(0.3, 4) == run(0.3, 4), differ = run(0.3, 4) != run(0.3, 5), quiet = run(0.0, 4) == run(0.0, 5);
        gate("determinism and seeding", same && differ && quiet, "same seed same run %d, other seed differs %d, no disturbance ignores the seed %d", same, differ, quiet);
    }

    // 8. The regulator holds the noiseless linear regime: from 1 degree, both links stay up for 60 s on the true state.
    {
        PendulumCart2 rig(def); PendulumCart2Reference ref(def);
        rig.reset(0.0175, -0.0175);
        double worst = 0.0;
        for (int t = 0; t < 3000; ++t) {
            auto const& s = rig.truth();
            rig.step(ref.command(s.theta1, s.theta2, s.omega1, s.omega2, s.x, s.v));
            if (t > 500) worst = std::max({worst, std::abs(rig.truth().theta1), std::abs(rig.truth().theta2)});
        }
        gate("reference regulator, quiet rig, 60 s", worst < 0.01, "largest lean after 10 s = %.2e rad", worst);
    }

    std::printf("%s\n", failures ? "GATES FAILED" : "all gates pass");
    return failures ? 1 : 0;
}

// ----------------------------------------------------------------------------------------------------------------------
struct Opts {
    int seeds = 20; double seconds = 60.0, start_deg = 1.0, hz = 50.0, disturbance = 0.0;
    double l1 = 0.30, l2 = 0.30, mu = 0.5, tap = 0.0, tap_every = 0.0, joint_max = 0.0, r_c = 0.02;
    std::string controller = "lqr_truth";
};

struct Row { double rms_c = 0; double fall_median = 0, fall_mean = 0, survived = 0, up = 0, rms_x = 0, rms_u = 0, clipped = 0, stops = 0; };

Row run_row(Opts const& o) {
    PendulumCart2Params p;
    p.length1 = o.l1; p.length2 = o.l2; p.mass_share = o.mu; p.disturbance = o.disturbance; p.joint_max = o.joint_max;
    p.tick_dt = 1.0 / o.hz; p.substeps = std::max(1, static_cast<int>(std::lround(p.tick_dt / 0.001)));
    const PendulumCart2Reference ref(p);
    const PendulumCart2Reference2 ref2(p, {}, o.r_c);        // with the second motor (plan §13.4)
    PendulumCartParams p1; p1.pole_length = o.l1; p1.tick_dt = p.tick_dt; p1.substeps = p.substeps;
    const double per = 2.0 * M_PI / p.encoder_counts, fallen = 45.0 * M_PI / 180.0, band = 10.0 * M_PI / 180.0;
    const int ticks = static_cast<int>(o.seconds / p.tick_dt);
    const int tap_ticks = o.tap_every > 0.0 ? static_cast<int>(o.tap_every / p.tick_dt) : 0;

    std::vector<double> falls; Row r;
    for (int seed = 0; seed < o.seeds; ++seed) {
        PendulumCartRng rng(1000 + seed);
        PendulumCart2 rig(p); rig.seed_disturbance(77 + seed);
        const double a = o.start_deg * M_PI / 180.0;
        rig.reset((2.0 * rng.uniform() - 1.0) * a, (2.0 * rng.uniform() - 1.0) * a);
        PendulumCartReference one(p1);
        auto prev = rig.observe();
        int fell_at = ticks; double up = 0, sx = 0, su = 0, sat = 0, sc = 0;
        for (int t = 0; t < ticks; ++t) {
            auto const& s = rig.truth();
            double u = 0.0, c = 0.0;
            if (o.controller == "lqr2_truth") ref2.command(s.theta1, s.theta2, s.omega1, s.omega2, s.x, s.v, u, c);
            else if (o.controller == "lqr2_enc") {
                const auto ob = rig.observe();
                const double th1 = wrap_pi(M_PI + ob.encoder1 * per), th2 = wrap_pi(M_PI + (ob.encoder1 + ob.encoder2) * per);
                const double w1 = (ob.encoder1 - prev.encoder1) * per / p.tick_dt;
                const double w2 = w1 + (ob.encoder2 - prev.encoder2) * per / p.tick_dt;
                ref2.command(th1, th2, w1, w2, ob.steps * p.step_length, (ob.steps - prev.steps) * p.step_length / p.tick_dt, u, c);
                prev = ob;
            }
            else if (o.controller == "lqr_truth") u = ref.command(s.theta1, s.theta2, s.omega1, s.omega2, s.x, s.v);
            else if (o.controller == "one_link") u = one.command(s.theta1, s.omega1, s.x, s.v);
            else if (o.controller == "lqr_gyro") {            // angles from the encoders, rates as a gyro on each link would give them
                const auto ob = rig.observe();
                u = ref.command(wrap_pi(M_PI + ob.encoder1 * per), wrap_pi(M_PI + (ob.encoder1 + ob.encoder2) * per), s.omega1, s.omega2,
                                ob.steps * p.step_length, s.v);
            }
            else if (o.controller == "lqr_enc") {
                const auto ob = rig.observe();
                const double th1 = wrap_pi(M_PI + ob.encoder1 * per), th2 = wrap_pi(M_PI + (ob.encoder1 + ob.encoder2) * per);
                const double w1 = (ob.encoder1 - prev.encoder1) * per / p.tick_dt;
                const double w2 = w1 + (ob.encoder2 - prev.encoder2) * per / p.tick_dt;
                const double x = ob.steps * p.step_length, v = (ob.steps - prev.steps) * p.step_length / p.tick_dt;
                u = ref.command(th1, th2, w1, w2, x, v);
                prev = ob;
            }
            if (tap_ticks > 0 && t > 0 && t % tap_ticks == 0) {
                const double sgn = rng.uniform() < 0.5 ? -1.0 : 1.0;
                rig.disturb(sgn * o.tap, sgn * o.tap);
            }
            rig.step(u, c);
            const double t1 = std::abs(wrap_pi(rig.truth().theta1)), t2 = std::abs(wrap_pi(rig.truth().theta2));
            if (t1 > fallen || t2 > fallen) { fell_at = t + 1; break; }
            if (t1 < band && t2 < band) up += 1;
            sx += rig.truth().x * rig.truth().x; su += u * u; sc += c * c; sat += std::abs(u) >= p.accel_max;
        }
        const double n = std::max(1, fell_at);
        falls.push_back(fell_at * p.tick_dt);
        r.fall_mean += fell_at * p.tick_dt; r.survived += fell_at >= ticks; r.up += up / ticks;
        r.rms_x += std::sqrt(sx / n); r.rms_u += std::sqrt(su / n); r.rms_c += std::sqrt(sc / n);
        r.clipped += sat / n; r.stops += static_cast<double>(rig.stop_hits());
    }
    std::sort(falls.begin(), falls.end());
    const double n = o.seeds;
    r.fall_median = 0.5 * (falls[(falls.size() - 1) / 2] + falls[falls.size() / 2]);
    r.fall_mean /= n; r.up /= n; r.rms_x /= n; r.rms_u /= n; r.rms_c /= n; r.clipped /= n; r.stops /= n;
    return r;
}

void header() {
    std::printf("controller\thz\tdisturbance\ttap\ttap_every\tl1\tl2\tmu\tstart_deg\tseeds\tseconds\t"
                "fall_median_s\tfall_mean_s\tsurvived\tup_share\trms_x\trms_u\tclipped_share\tstop_hits\tjoint_max\trms_c\n");
}
void print_row(Opts const& o, Row const& r) {
    std::printf("%s\t%g\t%g\t%g\t%g\t%g\t%g\t%g\t%g\t%d\t%g\t%.2f\t%.2f\t%d\t%.3f\t%.4f\t%.3f\t%.4f\t%.2f\t%g\t%.3f\n",
                o.controller.c_str(), o.hz, o.disturbance, o.tap, o.tap_every, o.l1, o.l2, o.mu, o.start_deg, o.seeds, o.seconds,
                r.fall_median, r.fall_mean, static_cast<int>(r.survived), r.up, r.rms_x, r.rms_u, r.clipped, r.stops, o.joint_max, r.rms_c);
    std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
    Opts o; bool do_gate = false, do_truth = false, do_row = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? std::atof(argv[++i]) : 0.0; };
        if (a == "--gate") do_gate = true;
        else if (a == "--truth") do_truth = true;
        else if (a == "--row") do_row = true;
        else if (a == "--seeds") o.seeds = static_cast<int>(val());
        else if (a == "--seconds") o.seconds = val();
        else if (a == "--start_deg") o.start_deg = val();
        else if (a == "--hz") o.hz = val();
        else if (a == "--disturbance") o.disturbance = val();
        else if (a == "--l1") o.l1 = val();
        else if (a == "--l2") o.l2 = val();
        else if (a == "--mu") o.mu = val();
        else if (a == "--tap") o.tap = val();
        else if (a == "--tap_every") o.tap_every = val();
        else if (a == "--joint_max") o.joint_max = val();
        else if (a == "--r_c") o.r_c = val();
        else if (a == "--controller" && i + 1 < argc) o.controller = argv[++i];
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    if (do_gate) return run_gates();
    if (do_row) { header(); print_row(o, run_row(o)); return 0; }
    if (do_truth) {
        PendulumCart2Params p; p.length1 = o.l1; p.length2 = o.l2; p.mass_share = o.mu;
        double fast, slow; PendulumCart2Reference::unstable_rates(p, fast, slow);
        std::printf("# upright growth rates: fast %.3f /s (time constant %.3f s), slow %.3f /s (%.3f s); single rig of length l1: %.3f /s\n",
                    fast, 1.0 / fast, slow, 1.0 / slow, std::sqrt(p.gravity / p.length1));
        header();
        for (const char* c : {"none", "one_link", "lqr_truth", "lqr_enc"})
            for (double hz : {50.0, 100.0, 200.0})
                for (double d : {0.0, 0.1, 0.3}) {
                    if (std::string(c) == "none" && hz != 50.0) continue;
                    Opts q = o; q.controller = c; q.hz = hz; q.disturbance = d;
                    print_row(q, run_row(q));
                }
        return 0;
    }
    std::fprintf(stderr, "usage: pendulum_cart2_bench --gate | --truth | --row --controller C\n");
    return 2;
}
