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
// Nothing here is a learner and nothing here grades one.

#include "ogma/body/PendulumCart.hpp"

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <cstring>
#include <string>
#include <vector>

using ogma::body::PendulumCart;
using ogma::body::PendulumCartParams;

namespace {

// splitmix64: the same numbers on every platform and standard library.
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    double uniform() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
};

struct RandomPolicy {
    Rng rng; double accel_max; int hold = 0; double u = 0.0;
    RandomPolicy(uint64_t seed, double a) : rng(seed), accel_max(a) {}
    double next() {
        if (hold <= 0) { u = (2.0 * rng.uniform() - 1.0) * accel_max; hold = 5 + static_cast<int>(rng.next() % 21); }
        --hold;
        return u;
    }
};

uint64_t fnv(uint64_t h, int64_t v) {
    for (int i = 0; i < 8; ++i) { h ^= static_cast<uint64_t>(v >> (8 * i)) & 0xFF; h *= 0x100000001B3ull; }
    return h;
}

uint64_t trace_hash(uint64_t seed, int ticks) {
    PendulumCart rig;
    RandomPolicy pol(seed, rig.params().accel_max);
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
        RandomPolicy pol(11, def.accel_max);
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
        PendulumCart rig; RandomPolicy pol(5, def.accel_max); double worst = 0.0;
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

int run_trace(std::string const& policy, uint64_t seed, int ticks, double accel, std::string const& out) {
    FILE* f = out.empty() ? stdout : std::fopen(out.c_str(), "w");
    if (!f) { std::fprintf(stderr, "cannot open %s\n", out.c_str()); return 2; }
    PendulumCart rig;
    RandomPolicy pol(seed, rig.params().accel_max);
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
    bool do_gate = false, do_run = false;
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
        else if (a == "--policy") policy = val("--policy");
        else if (a == "--seed")   seed = std::strtoull(val("--seed"), nullptr, 10);
        else if (a == "--ticks")  ticks = std::atoi(val("--ticks"));
        else if (a == "--accel")  accel = std::atof(val("--accel"));
        else if (a == "--out")    out = val("--out");
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    if (policy != "zero" && policy != "random" && policy != "const") { std::fprintf(stderr, "unknown policy\n"); return 2; }
    if (do_gate) return run_gates();
    if (do_run)  return run_trace(policy, seed, ticks, accel, out);
    std::fprintf(stderr, "usage: pendulum_cart_bench --gate | --run --policy zero|random|const --seed N --ticks N [--accel A] [--out F]\n");
    return 2;
}
