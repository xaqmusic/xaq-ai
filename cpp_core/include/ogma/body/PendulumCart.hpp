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
    }

    // One brain tick under a commanded acceleration held for the tick.
    void step(double u) {
        const double h = p_.tick_dt / static_cast<double>(p_.substeps);
        const double u_clip = std::clamp(u, -p_.accel_max, p_.accel_max);
        if (u_clip != u) ++clipped_ticks_;
        for (int i = 0; i < p_.substeps; ++i) substep(u_clip, h);
        ++ticks_;
    }

    // A tap on the pole: a sudden change of its rate that no command produced (perturbation tests; the watcher's key).
    void disturb(double d_omega) { t_.omega += d_omega; }

    PendulumCartObservation observe() const {
        PendulumCartObservation o;
        o.steps = static_cast<int64_t>(std::llround(t_.x / p_.step_length));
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

        // Pole: classical Runge-Kutta, the cart's acceleration held over the step.
        const double th = t_.theta, om = t_.omega;
        const double k1t = om,                 k1o = pole_accel(th,                om,                a);
        const double k2t = om + 0.5 * h * k1o, k2o = pole_accel(th + 0.5 * h * k1t, om + 0.5 * h * k1o, a);
        const double k3t = om + 0.5 * h * k2o, k3o = pole_accel(th + 0.5 * h * k2t, om + 0.5 * h * k2o, a);
        const double k4t = om + h * k3o,       k4o = pole_accel(th + h * k3t,       om + h * k3o,       a);
        t_.theta += h / 6.0 * (k1t + 2.0 * k2t + 2.0 * k3t + k4t);
        t_.omega += h / 6.0 * (k1o + 2.0 * k2o + 2.0 * k3o + k4o);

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
    double   encoder_zero_  = M_PI;
    uint64_t ticks_         = 0;
    uint64_t stop_hits_     = 0;
    uint64_t clipped_ticks_ = 0;
};

}  // namespace ogma::body
