#pragma once

// =============================================================================
// PendulumCart.hpp — the pendulum-cart rig (docs/plans-and-designs/pendulum_cart_bench_plan.md, stage P0)
// =============================================================================
//
// A cart clamped to a toothed belt over two pulleys, one driven by a stepper; a pole that turns freely about a pivot on
// the cart, with a weight at its far end.  Header-only, no dependencies, double precision, deterministic: the headless
// bench and the Godot scene step this same body.
//
// Conventions
//   theta   pole angle FROM UPRIGHT, positive toward +x.  Hanging is theta = pi.
//   u       commanded cart acceleration, m/s^2.  A stepper commands motion, not force, so the cart's motion is the
//           command clipped to the drive's acceleration and speed envelope; the pole feels the acceleration that results.
//   pole    L * theta'' = g sin(theta) - a cos(theta) - L * (b * theta' + c * sgn(theta'))        (point mass at L)
//   cart    x'' = a        (a = u after the envelope)
//
// What the brain may read (Observation): the step count, the two limit switches, the pivot encoder's count.  The encoder is
// incremental: it counts from wherever the pole was at power-on (hanging), and carries no velocity.
// What only grading may read (Truth): x, v, theta, omega, the applied acceleration.
//
// Disturbance: off by default.  With `disturbance` > 0 the pole's rate takes a seeded random walk on top of the
// dynamics (belt vibration, air, a table that is not still): each physics step adds disturbance * sqrt(h) * n, n ~ N(0,1),
// so after one second the rate has wandered by `disturbance` rad/s.  At 0 the body is bit-identical to one without it.
//
// Rail ends: a limit switch reads true beyond +/- travel.  A hard stop sits stop_margin further out; the cart meets it
// inelastically, and the sudden loss of cart speed kicks the pole (L * d_omega = -d_v * cos theta).

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ogma::body {

struct PendulumCartParams {
    double pole_length      = 0.30;      // m, pivot to weight
    double gravity          = 9.81;      // m/s^2
    double travel           = 0.40;      // m, limit switches at +/- travel
    double stop_margin      = 0.02;      // m, hard stops at +/- (travel + stop_margin)
    double accel_max        = 15.0;      // m/s^2, the drive's acceleration limit
    double speed_max        = 1.5;       // m/s, the drive's speed limit
    double step_length      = 12.5e-6;   // m of cart travel per microstep
    int    encoder_counts   = 2400;      // counts per revolution (600 lines, quadrature)
    double viscous          = 0.05;      // 1/s, pivot friction proportional to rate
    double coulomb          = 0.0;       // rad/s^2, dry pivot friction
    double tick_dt          = 0.02;      // s, the brain's tick (50 Hz)
    int    substeps         = 20;        // physics steps per tick (1 kHz)
    double disturbance      = 0.0;       // rad/s per sqrt(s): random walk of the pole's rate; 0 = none
};

// splitmix64 and a Box-Muller normal: the same numbers on every platform and standard library.
struct PendulumCartRng {
    uint64_t s;
    explicit PendulumCartRng(uint64_t seed = 0) : s(seed) {}
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    double uniform() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
    double normal() {
        const double u1 = 1.0 - uniform(), u2 = uniform();          // u1 in (0, 1]
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * M_PI * u2);
    }
};

struct PendulumCartObservation {
    int64_t steps          = 0;       // stepper position, microsteps from the homed centre
    int64_t encoder        = 0;       // pivot encoder, counts from the power-on (hanging) position; multi-turn
    bool    switch_low     = false;   // limit switch at -travel
    bool    switch_high    = false;   // limit switch at +travel
};

struct PendulumCartTruth {
    double x = 0.0, v = 0.0;          // cart position and speed
    double theta = M_PI, omega = 0.0; // pole angle from upright (unwrapped) and rate
    double accel = 0.0;               // acceleration applied over the last physics step
};

class PendulumCart {
public:
    explicit PendulumCart(PendulumCartParams const& p = {}) : p_(p) { reset(); }

    // Power-on state: cart homed to the centre, pole hanging and still.  The encoder's zero is this pole position.
    void reset(double theta = M_PI, double omega = 0.0, double x = 0.0, double v = 0.0) {
        t_ = PendulumCartTruth{};
        t_.x = x; t_.v = v; t_.theta = theta; t_.omega = omega;
        encoder_zero_ = M_PI;
        ticks_ = 0; stop_hits_ = 0; clipped_ticks_ = 0;
        lost_ = 0.0; slip_left_ = 0; slip_dv_ = 0.0; slip_start_ = false;
    }

    // One brain tick under a commanded acceleration held for the tick.
    void step(double u) {
        const double h = p_.tick_dt / static_cast<double>(p_.substeps);
        const double u_clip = std::clamp(u, -p_.accel_max, p_.accel_max);
        if (u_clip != u) ++clipped_ticks_;
        for (int i = 0; i < p_.substeps; ++i) substep(u_clip, h);
        ++ticks_;
    }

    // Seeds the disturbance.  A reset does not rewind it: the room does not start over when the pole is re-hung.
    void seed_disturbance(uint64_t seed) { noise_ = PendulumCartRng(seed); }

    // A tap on the pole: a sudden change of its rate that no command produced (perturbation tests; the watcher's key).
    void disturb(double d_omega) { t_.omega += d_omega; }

    // A weight clipped onto the pole mid-run.  For a point mass the mass itself cancels; what a second weight changes is
    // where the combined weight sits, so the perturbation is a new effective length.  Angle and rate carry over.
    void set_pole_length(double length) { p_.pole_length = length; }

    // Skipped steps: the motor loses its place by `lost` metres of belt.  The step count keeps counting the commanded
    // motion; the cart falls behind by `lost` (signed) over one tick, as a dip in its speed that the pole feels at both
    // ends.  From then on the step count is wrong by that much and nothing in the count says so.
    void skip_steps(double lost) {
        if (slip_left_ > 0 || lost == 0.0) return;
        slip_dv_ = lost / p_.tick_dt; slip_left_ = p_.substeps; slip_start_ = true;
    }
    double lost_steps() const { return lost_; }                    // metres the count is ahead of the cart (grading only)

    PendulumCartObservation observe() const {
        PendulumCartObservation o;
        o.steps = static_cast<int64_t>(std::llround((t_.x + lost_) / p_.step_length));
        const double per_count = 2.0 * M_PI / static_cast<double>(p_.encoder_counts);
        o.encoder = static_cast<int64_t>(std::llround((t_.theta - encoder_zero_) / per_count));
        o.switch_low  = t_.x <= -p_.travel;
        o.switch_high = t_.x >=  p_.travel;
        return o;
    }

    PendulumCartTruth const&  truth()  const { return t_; }
    PendulumCartParams const& params() const { return p_; }
    uint64_t ticks()         const { return ticks_; }
    uint64_t stop_hits()     const { return stop_hits_; }
    uint64_t clipped_ticks() const { return clipped_ticks_; }

    // Pole energy per unit mass in the cart's frame.  Conserved when the cart does not accelerate and friction is zero.
    double energy() const {
        const double L = p_.pole_length;
        return 0.5 * L * L * t_.omega * t_.omega + p_.gravity * L * std::cos(t_.theta);
    }

private:
    double pole_accel(double theta, double omega, double a) const {
        double acc = (p_.gravity * std::sin(theta) - a * std::cos(theta)) / p_.pole_length;
        acc -= p_.viscous * omega;
        if (p_.coulomb > 0.0) acc -= p_.coulomb * std::tanh(omega / 0.01);
        return acc;
    }

    void substep(double u, double h) {
        // The drive's envelope: no acceleration past the speed limit, and none into a hard stop.
        const double stop = p_.travel + p_.stop_margin;
        double a = u;
        if ((t_.v >=  p_.speed_max && a > 0.0) || (t_.v <= -p_.speed_max && a < 0.0)) a = 0.0;
        if ((t_.x >=  stop && a > 0.0) || (t_.x <= -stop && a < 0.0)) a = 0.0;

        // Skipped steps: the cart's speed drops by slip_dv_ for the length of the slip, then comes back.
        if (slip_left_ > 0) {
            if (slip_start_) { t_.v -= slip_dv_; t_.omega += slip_dv_ * std::cos(t_.theta) / p_.pole_length; slip_start_ = false; }
            lost_ += slip_dv_ * h;
            if (--slip_left_ == 0) { t_.v += slip_dv_; t_.omega -= slip_dv_ * std::cos(t_.theta) / p_.pole_length; }
        }

        // Pole: classical Runge-Kutta, the cart's acceleration held over the step.
        const double th = t_.theta, om = t_.omega;
        const double k1t = om,                 k1o = pole_accel(th,                om,                a);
        const double k2t = om + 0.5 * h * k1o, k2o = pole_accel(th + 0.5 * h * k1t, om + 0.5 * h * k1o, a);
        const double k3t = om + 0.5 * h * k2o, k3o = pole_accel(th + 0.5 * h * k2t, om + 0.5 * h * k2o, a);
        const double k4t = om + h * k3o,       k4o = pole_accel(th + h * k3t,       om + h * k3o,       a);
        t_.theta += h / 6.0 * (k1t + 2.0 * k2t + 2.0 * k3t + k4t);
        t_.omega += h / 6.0 * (k1o + 2.0 * k2o + 2.0 * k3o + k4o);

        if (p_.disturbance > 0.0) t_.omega += p_.disturbance * std::sqrt(h) * noise_.normal();

        // Cart: constant acceleration over the step (exact).
        t_.x += t_.v * h + 0.5 * a * h * h;
        t_.v  = std::clamp(t_.v + a * h, -p_.speed_max, p_.speed_max);
        t_.accel = a;

        // Hard stop: inelastic.  The cart's lost speed is an impulse on the pivot.
        if ((t_.x >= stop && t_.v > 0.0) || (t_.x <= -stop && t_.v < 0.0)) {
            const double dv = -t_.v;
            t_.omega += -dv * std::cos(t_.theta) / p_.pole_length;
            t_.v = 0.0;
            t_.x = std::clamp(t_.x, -stop, stop);
            ++stop_hits_;
        }
    }

    PendulumCartParams p_;
    PendulumCartTruth  t_;
    PendulumCartRng    noise_{0};
    double   encoder_zero_  = M_PI;
    double   lost_ = 0.0, slip_dv_ = 0.0;                          // skipped steps
    int      slip_left_ = 0; bool slip_start_ = false;
    uint64_t ticks_         = 0;
    uint64_t stop_hits_     = 0;
    uint64_t clipped_ticks_ = 0;
};

}  // namespace ogma::body
