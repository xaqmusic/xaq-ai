#pragma once

// =============================================================================
// PendulumCartReference.hpp — instruments for the pendulum-cart bench (plan §5, §6; stage P1)
// =============================================================================
//
// Everything here is given the TRUE model of the rig.  None of it is a brain, none of it is ever an input to one:
//
//   PendulumCartEkf        estimation floor.  An extended Kalman filter over (theta, omega) that reads what the brain
//                          reads (encoder counts, its own command) and predicts with a copy of the rig itself.
//   PendulumCartReference  control ceiling.  Energy pumping for the swing-up, handing to a linear-quadratic regulator near
//                          upright.  It answers "what does a solved rig score with this drive at this tick rate".
//   PendulumCartGreedy     control floor.  One-tick descent of the plan's surprise with the true model.  Expected to fail
//                          the swing-up: from hanging, no command changes the next tick's error.
//   PendulumCartMetrics    the metric set of plan §6, accumulated per run from the truth.
//
// Header-only, no dependencies.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "ogma/body/PendulumCart.hpp"

namespace ogma::body {

inline double wrap_pi(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// A model of the rig for prediction: the same body with its random disturbance left out.
inline PendulumCartParams mean_model(PendulumCartParams p) { p.disturbance = 0.0; return p; }

// ----------------------------------------------------------------------------------------------------------------------
// Estimation floor
// ----------------------------------------------------------------------------------------------------------------------
class PendulumCartEkf {
public:
    // q_acc: standard deviation of an unmodelled pole acceleration, rad/s^2 (the only free number; set so NIS reads ~1).
    // The rig's own disturbance is known to this filter, as the rest of the true model is, and is added to it.
    explicit PendulumCartEkf(PendulumCartParams const& p = {}, double q_acc = 0.15) : p_(mean_model(p)), shadow_(mean_model(p)),
          q_acc_(std::hypot(q_acc, p.disturbance / std::sqrt(p.tick_dt))) {
        const double per = 2.0 * M_PI / static_cast<double>(p_.encoder_counts);
        r_ = per * per / 12.0;            // a uniform quantisation error of one count
        reset();
    }

    void reset(double theta = M_PI, double omega = 0.0, double x = 0.0, double v = 0.0) {
        th_ = theta; om_ = omega; x_ = x; v_ = v;
        P_ = {1e-6, 0.0, 0.0, 1.0};
        nis_sum_ = 0.0; nis_n_ = 0;
    }

    // One tick: predict under the command that was held, then correct on the encoder count read after it.
    void step(double u, int64_t encoder) {
        predict(u);
        const double per = 2.0 * M_PI / static_cast<double>(p_.encoder_counts);
        const double z = M_PI + static_cast<double>(encoder) * per;
        const double nu = z - th_, S = P_[0] + r_;
        const double k0 = P_[0] / S, k1 = P_[2] / S;
        th_ += k0 * nu; om_ += k1 * nu;
        const std::array<double, 4> P = P_;
        P_[0] = (1.0 - k0) * P[0];  P_[1] = (1.0 - k0) * P[1];
        P_[2] = P[2] - k1 * P[0];   P_[3] = P[3] - k1 * P[1];
        nis_ = nu * nu / S; nis_sum_ += nis_; ++nis_n_;
    }

    // Where the pole will be after the given future commands, from the current estimate.  Used for k-step grading.
    double predict_theta(const double* commands, int k) const {
        PendulumCart s(p_);
        s.reset(th_, om_, x_, v_);
        for (int i = 0; i < k; ++i) s.step(commands[i]);
        return s.truth().theta;
    }

    double theta() const { return th_; }
    double omega() const { return om_; }
    double x() const { return x_; }
    double v() const { return v_; }
    double nis() const { return nis_; }
    double nis_mean() const { return nis_n_ ? nis_sum_ / static_cast<double>(nis_n_) : 0.0; }

private:
    struct Next { double th, om, x, v; };
    Next model(double th, double om, double u) {
        shadow_.reset(th, om, x_, v_);
        shadow_.step(u);
        auto const& t = shadow_.truth();
        return {t.theta, t.omega, t.x, t.v};
    }
    void predict(double u) {
        const double e = 1e-5;
        const Next m  = model(th_, om_, u);
        const Next tp = model(th_ + e, om_, u), tm = model(th_ - e, om_, u);
        const Next op = model(th_, om_ + e, u), om = model(th_, om_ - e, u);
        const double F00 = (tp.th - tm.th) / (2 * e), F01 = (op.th - om.th) / (2 * e);
        const double F10 = (tp.om - tm.om) / (2 * e), F11 = (op.om - om.om) / (2 * e);
        const std::array<double, 4> P = P_;
        const double a00 = F00 * P[0] + F01 * P[2], a01 = F00 * P[1] + F01 * P[3];
        const double a10 = F10 * P[0] + F11 * P[2], a11 = F10 * P[1] + F11 * P[3];
        const double dt = p_.tick_dt, q = q_acc_ * q_acc_;
        P_[0] = a00 * F00 + a01 * F01 + q * dt * dt * dt * dt / 4.0;
        P_[1] = a00 * F10 + a01 * F11 + q * dt * dt * dt / 2.0;
        P_[2] = a10 * F00 + a11 * F01 + q * dt * dt * dt / 2.0;
        P_[3] = a10 * F10 + a11 * F11 + q * dt * dt;
        th_ = m.th; om_ = m.om; x_ = m.x; v_ = m.v;
    }

    PendulumCartParams p_;
    PendulumCart shadow_;
    double q_acc_, r_ = 0.0;
    double th_ = M_PI, om_ = 0.0, x_ = 0.0, v_ = 0.0;
    std::array<double, 4> P_{};
    double nis_ = 0.0, nis_sum_ = 0.0; uint64_t nis_n_ = 0;
};

// ----------------------------------------------------------------------------------------------------------------------
// Control ceiling
// ----------------------------------------------------------------------------------------------------------------------
struct PendulumCartReferenceParams {
    double pump_gain   = 40.0;    // m/s^2 per unit of normalised energy deficit
    double pump_accel  = 7.0;     // m/s^2, the swing-up's command limit
    double centre_kx   = 18.0;    // 1/s^2, pulls the cart to the middle of the rail during the swing-up
    double centre_kv   = 5.0;     // 1/s
    double catch_theta = 0.45;    // rad, the regulator takes over inside this angle ...
    double catch_mode  = 0.30;    // rad, ... when the unstable mode theta + omega/w is inside this
    double release     = 0.80;    // rad, the regulator lets go beyond this angle
    double q_theta = 60.0, q_omega = 1.0, q_x = 30.0, q_v = 4.0, r_u = 0.02;
};

class PendulumCartReference {
public:
    explicit PendulumCartReference(PendulumCartParams const& p = {}, PendulumCartReferenceParams const& r = {})
        : p_(p), r_(r) { solve_lqr(); }

    void reset() { holding_ = false; }
    bool holding() const { return holding_; }
    std::array<double, 4> const& gains() const { return K_; }

    // The state may be the truth (the ceiling proper) or an estimator's (the ceiling with the brain's sensors).
    double command(double theta, double omega, double x, double v) {
        const double th = wrap_pi(theta), w = std::sqrt(p_.gravity / p_.pole_length);
        if (!holding_ && std::abs(th) < r_.catch_theta && std::abs(th + omega / w) < r_.catch_mode) holding_ = true;
        if (holding_ && std::abs(th) > r_.release) holding_ = false;
        double u;
        if (holding_) {
            u = -(K_[0] * th + K_[1] * omega + K_[2] * x + K_[3] * v);
        } else {
            // Normalised pole energy: 0 at upright and still, -2 hanging and still.  dE/dt = -(a/(L w^2)) omega cos(theta).
            const double E = 0.5 * (omega / w) * (omega / w) + std::cos(th) - 1.0;
            double s = omega * std::cos(th);
            s = s > 0.0 ? 1.0 : s < 0.0 ? -1.0 : 1.0;          // at a dead hang any push starts the swing
            u = std::clamp(r_.pump_gain * E * s, -r_.pump_accel, r_.pump_accel);
            u += -r_.centre_kx * x - r_.centre_kv * v;
        }
        return std::clamp(u, -p_.accel_max, p_.accel_max);
    }

private:
    // Discrete regulator at the brain's tick, exact zero-order-hold model of the upright linearisation:
    //   theta'' = w^2 theta - a / L,   x'' = a.   State (theta, omega, x, v).
    void solve_lqr() {
        const double T = p_.tick_dt, L = p_.pole_length, w = std::sqrt(p_.gravity / L);
        const double ch = std::cosh(w * T), sh = std::sinh(w * T);
        double A[4][4] = {{ch, sh / w, 0, 0}, {w * sh, ch, 0, 0}, {0, 0, 1, T}, {0, 0, 0, 1}};
        double B[4] = {-(ch - 1.0) / (w * w * L), -sh / (w * L), 0.5 * T * T, T};
        double Q[4] = {r_.q_theta, r_.q_omega, r_.q_x, r_.q_v};
        double P[4][4] = {};
        for (int i = 0; i < 4; ++i) P[i][i] = Q[i];
        for (int it = 0; it < 20000; ++it) {
            double PA[4][4] = {}, PB[4] = {};
            for (int i = 0; i < 4; ++i) {
                for (int j = 0; j < 4; ++j) for (int k = 0; k < 4; ++k) PA[i][j] += P[i][k] * A[k][j];
                for (int k = 0; k < 4; ++k) PB[i] += P[i][k] * B[k];
            }
            double BPB = r_.r_u, BPA[4] = {};
            for (int i = 0; i < 4; ++i) { BPB += B[i] * PB[i]; for (int j = 0; j < 4; ++j) BPA[j] += B[i] * PA[i][j]; }
            double Pn[4][4] = {}, Pw[4][4] = {}, diff = 0.0;
            for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k) s += A[k][i] * PA[k][j];
                Pn[i][j] = s - BPA[i] * BPA[j] / BPB + (i == j ? Q[i] : 0.0);
            }
            for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) {
                const double sym = 0.5 * (Pn[i][j] + Pn[j][i]);      // keep P symmetric against round-off
                diff = std::max(diff, std::abs(sym - P[i][j]) / (1.0 + std::abs(sym)));
                Pw[i][j] = sym;
            }
            for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) P[i][j] = Pw[i][j];
            for (int j = 0; j < 4; ++j) K_[j] = BPA[j] / BPB;
            if (diff < 1e-12) break;
        }
    }

    PendulumCartParams p_;
    PendulumCartReferenceParams r_;
    std::array<double, 4> K_{};
    bool holding_ = false;
};

// ----------------------------------------------------------------------------------------------------------------------
// Control floor: one-tick descent of the surprise, with the true model
// ----------------------------------------------------------------------------------------------------------------------
class PendulumCartGreedy {
public:
    explicit PendulumCartGreedy(PendulumCartParams const& p = {}) : p_(mean_model(p)), shadow_(mean_model(p)) {}

    // Surprise of a state under the prior "weight above the pivot and still, cart away from the rail's ends".
    // Fixed scales here; the brain's own version scales each term by its running spread.
    double surprise(double theta, double omega, double x) const {
        const double w = std::sqrt(p_.gravity / p_.pole_length), r = x / p_.travel;
        return (1.0 - std::cos(theta)) + 0.25 * (omega / w) * (omega / w) + r * r * r * r;
    }

    double command(double theta, double omega, double x, double v) {
        static const double set[5] = {-1.0, -1.0 / 3.0, 0.0, 1.0 / 3.0, 1.0};
        double best_u = 0.0, best = 1e300;
        for (double f : set) {
            const double u = f * p_.accel_max;
            shadow_.reset(theta, omega, x, v);
            shadow_.step(u);
            auto const& t = shadow_.truth();
            const double s = surprise(t.theta, t.omega, t.x);
            if (s < best - 1e-12 || (std::abs(s - best) <= 1e-12 && std::abs(u) < std::abs(best_u))) { best = s; best_u = u; }
        }
        return best_u;
    }

private:
    PendulumCartParams p_;
    PendulumCart shadow_;
};

// ----------------------------------------------------------------------------------------------------------------------
// Metrics (plan §6)
// ----------------------------------------------------------------------------------------------------------------------
struct PendulumCartMetricParams {
    double band      = 10.0 * M_PI / 180.0;   // rad, "upright" is inside this angle ...
    double rate      = 1.0;                   // rad/s, ... and below this rate
    int    hold_min  = 50;                    // ticks; an upright stretch this long is a hold (1 s at 50 Hz)
};

struct PendulumCartMetrics {
    PendulumCartMetricParams mp;
    uint64_t ticks = 0, upright = 0, in_band = 0, switch_ticks = 0, at_limit = 0;
    int run = 0, longest = 0, holds = 0, first_hold_tick = -1;
    double sum_x2 = 0.0, sum_a2 = 0.0, hold_rate_max = 0.0, hold_theta_max = 0.0;
    std::vector<int> hold_lengths;

    void update(PendulumCart const& rig) {
        auto const& t = rig.truth();
        const double th = wrap_pi(t.theta);
        const bool band = std::abs(th) < mp.band, up = band && std::abs(t.omega) < mp.rate;
        ++ticks; in_band += band; upright += up;
        if (up) {
            ++run;
            if (run == mp.hold_min) { ++holds; if (first_hold_tick < 0) first_hold_tick = static_cast<int>(ticks) - mp.hold_min; }
            if (run >= mp.hold_min) { hold_rate_max = std::max(hold_rate_max, std::abs(t.omega)); hold_theta_max = std::max(hold_theta_max, std::abs(th)); }
        } else {
            if (run >= mp.hold_min) hold_lengths.push_back(run);
            run = 0;
        }
        longest = std::max(longest, run);
        auto o = rig.observe();
        switch_ticks += (o.switch_low || o.switch_high);
        at_limit += std::abs(t.accel) >= rig.params().accel_max - 1e-9;
        sum_x2 += t.x * t.x; sum_a2 += t.accel * t.accel;
    }

    double upright_share() const { return ticks ? static_cast<double>(upright) / ticks : 0.0; }
    double band_share()    const { return ticks ? static_cast<double>(in_band) / ticks : 0.0; }
    double rms_x()         const { return ticks ? std::sqrt(sum_x2 / ticks) : 0.0; }
    double rms_accel()     const { return ticks ? std::sqrt(sum_a2 / ticks) : 0.0; }
    double limit_share()   const { return ticks ? static_cast<double>(at_limit) / ticks : 0.0; }
    int    falls()         const { return static_cast<int>(hold_lengths.size()); }
};

// ----------------------------------------------------------------------------------------------------------------------
// Random commands (the same numbers on every platform and standard library)
// ----------------------------------------------------------------------------------------------------------------------
// A uniform acceleration held for 5-25 ticks at a time.
struct PendulumCartRandom {
    PendulumCartRng rng; double accel_max; int hold = 0; double u = 0.0;
    explicit PendulumCartRandom(uint64_t seed = 0, double a = 15.0) : rng(seed), accel_max(a) {}
    double next() {
        if (hold <= 0) { u = (2.0 * rng.uniform() - 1.0) * accel_max; hold = 5 + static_cast<int>(rng.next() % 21); }
        --hold;
        return u;
    }
    // The same, leaning toward the middle of the rail so a long random run is not spent against a stop.
    double centred(double x, double v, double scale = 0.6) { return scale * next() - 25.0 * x - 6.0 * v; }
};

// ----------------------------------------------------------------------------------------------------------------------
// One run: the rig, the estimator and a controller, stepped together.  The headless bench and the Godot scene both step
// this, so a run watched is the run that was scored.
// ----------------------------------------------------------------------------------------------------------------------
enum class PendulumCartController { External, Rest, Random, Greedy, Reference, ReferenceEncoder };

inline PendulumCartController controller_from_name(std::string const& n) {
    if (n == "rest") return PendulumCartController::Rest;
    if (n == "random") return PendulumCartController::Random;
    if (n == "greedy") return PendulumCartController::Greedy;
    if (n == "reference") return PendulumCartController::Reference;
    if (n == "reference_encoder") return PendulumCartController::ReferenceEncoder;
    return PendulumCartController::External;
}

class PendulumCartSession {
public:
    PendulumCartSession() { configure(PendulumCartParams{}, PendulumCartController::Rest, false, 0); }

    // placed = false: the pole hangs at power-on and the cart is jostled at random for one second before the controller
    // takes over (metrics start then).  placed = true: the pole is set near upright, as a hand does on a real rig.
    void configure(PendulumCartParams const& p, PendulumCartController c, bool placed, uint64_t seed, double ekf_q = 0.15) {
        p_ = p; ctl_ = c; seed_ = seed;
        rig_ = PendulumCart(p); rig_.seed_disturbance(1100 + seed); ekf_ = PendulumCartEkf(p, ekf_q); ref_ = PendulumCartReference(p); greedy_ = PendulumCartGreedy(p);
        kick_ = PendulumCartRandom(500 + seed, p.accel_max); rnd_ = PendulumCartRandom(700 + seed, p.accel_max);
        metrics_ = PendulumCartMetrics{}; metrics_.mp.hold_min = static_cast<int>(std::lround(1.0 / p.tick_dt));
        jostle_ = placed ? 0 : metrics_.mp.hold_min;
        t_ = 0; hash_ = 0xCBF29CE484222325ull; last_u_ = 0.0;
        if (placed) place();
    }

    // Set the pole near upright with a small random tilt and rate, and tell the estimator (a hand, then a re-zero).
    void place() {
        PendulumCartRng r(900 + seed_ + 7919 * places_++);
        const double th0 = (2 * r.uniform() - 1) * 0.08, om0 = (2 * r.uniform() - 1) * 0.3;
        rig_.reset(th0, om0); ekf_.reset(th0, om0); ref_.reset();
    }
    void hang() { rig_.reset(); ekf_.reset(); ref_.reset(); }
    void tap(double d_omega) { rig_.disturb(d_omega); }                 // the estimator is not told
    void set_pole_length(double length) { rig_.set_pole_length(length); }   // nor the reference: its model is the old pole
    void skip_steps(double lost) { rig_.skip_steps(lost); }
    void set_controller(PendulumCartController c) { ctl_ = c; ref_.reset(); }
    void reset_metrics() { const int h = metrics_.mp.hold_min; metrics_ = PendulumCartMetrics{}; metrics_.mp.hold_min = h; }

    // One tick under the session's own controller.  `external` is used only when the controller is External (a brain).
    double tick(double external = 0.0) {
        auto const& s = rig_.truth();
        double u = 0.0;
        if (t_ < jostle_) u = 0.5 * kick_.next() - 25.0 * s.x - 6.0 * s.v;
        else switch (ctl_) {
            case PendulumCartController::External:         u = external; break;
            case PendulumCartController::Rest:             u = -6.0 * s.v; break;    // the cart brought to rest and left there
            case PendulumCartController::Random:           u = rnd_.centred(s.x, s.v); break;
            case PendulumCartController::Greedy:           u = greedy_.command(s.theta, s.omega, s.x, s.v); break;
            case PendulumCartController::Reference:        u = ref_.command(s.theta, s.omega, s.x, s.v); break;
            case PendulumCartController::ReferenceEncoder: u = ref_.command(ekf_.theta(), ekf_.omega(), ekf_.x(), ekf_.v()); break;
        }
        rig_.step(u);
        const PendulumCartObservation o = rig_.observe();
        ekf_.step(u, o.encoder);
        if (t_ >= jostle_) metrics_.update(rig_);
        mix(o.steps); mix(o.encoder); mix((o.switch_low ? 1 : 0) | (o.switch_high ? 2 : 0));
        ++t_; last_u_ = u;
        return u;
    }

    PendulumCart const&        rig()     const { return rig_; }
    PendulumCartEkf const&     ekf()     const { return ekf_; }
    PendulumCartMetrics const& metrics() const { return metrics_; }
    PendulumCartParams const&  params()  const { return p_; }
    PendulumCartController     controller() const { return ctl_; }
    bool     holding() const { return ref_.holding(); }
    bool     jostling() const { return t_ < jostle_; }
    double   last_command() const { return last_u_; }
    int64_t  ticks()   const { return t_; }
    uint64_t hash()    const { return hash_; }                           // over every observation since configure()

private:
    void mix(int64_t v) { for (int i = 0; i < 8; ++i) { hash_ ^= static_cast<uint64_t>(v >> (8 * i)) & 0xFF; hash_ *= 0x100000001B3ull; } }

    PendulumCartParams p_;
    PendulumCartController ctl_ = PendulumCartController::Rest;
    PendulumCart rig_; PendulumCartEkf ekf_; PendulumCartReference ref_; PendulumCartGreedy greedy_;
    PendulumCartRandom kick_, rnd_;
    PendulumCartMetrics metrics_;
    uint64_t seed_ = 0, hash_ = 0; int64_t t_ = 0; int jostle_ = 0, places_ = 0; double last_u_ = 0.0;
};

}  // namespace ogma::body
