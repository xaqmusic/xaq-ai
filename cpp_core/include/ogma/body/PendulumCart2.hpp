#pragma once

// =============================================================================
// PendulumCart2.hpp — the pendulum-cart rig with a second link (plan §12, stage D0)
// =============================================================================
//
// The rig of PendulumCart.hpp with a second rod hinged freely on the end of the first: a weight at the joint and a weight
// at the far end.  One motor, two free joints.  Header-only, no dependencies, double precision, deterministic.
//
// Conventions (the single rig's, extended)
//   theta1  lower link's angle FROM UPRIGHT, positive toward +x.  Hanging is pi.
//   theta2  upper link's angle FROM UPRIGHT, also absolute (not relative to the lower link).
//   u       commanded cart acceleration, m/s^2, clipped to the drive's envelope; a = what results.
//   mu      mass_share = m2 / (m1 + m2), the upper weight's share of the two.  Only the share enters the motion.
//
//   L1 th1'' + mu L2 cos(d) th2'' = -mu L2 sin(d) th2'^2 + g sin th1 - a cos th1 + f1          d = th1 - th2
//   L1 cos(d) th1'' + L2 th2''    =     L1 sin(d) th1'^2 + g sin th2 - a cos th2 + f2
//   f1 = -L1 b th1' + mu (L2^2 / L1) b (th2' - th1'),   f2 = -L2 b (th2' - th1')     (viscous, at the pivot and at the joint)
//
// With mu -> 0 the first line is the single rig's.  Energy per unit of total mass, conserved with the cart unaccelerated
// and no friction:
//   E = L1^2 w1^2 / 2 + mu L2^2 w2^2 / 2 + mu L1 L2 w1 w2 cos(d) + g L1 cos th1 + mu g L2 cos th2
//
// What the brain may read: the step count, the two limit switches, the pivot encoder (lower link against the cart) and
// the joint encoder (upper link AGAINST THE LOWER LINK, as an encoder on the joint reads it).  Both count from the
// power-on hang and carry no velocity.  What only grading may read: the truth.

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "ogma/body/PendulumCart.hpp"

namespace ogma::body {

struct PendulumCart2Params {
    double length1          = 0.30;      // m, pivot to joint
    double length2          = 0.30;      // m, joint to the far weight
    double mass_share       = 0.5;       // m2 / (m1 + m2)
    double gravity          = 9.81;
    double travel           = 0.40;      // m, limit switches at +/- travel
    double stop_margin      = 0.02;
    double accel_max        = 15.0;      // m/s^2
    double speed_max        = 1.5;       // m/s
    double step_length      = 12.5e-6;   // m per microstep
    int    encoder_counts   = 2400;      // counts per revolution, both encoders
    double viscous          = 0.05;      // 1/s, at the pivot and at the joint
    double tick_dt          = 0.02;      // s
    int    substeps         = 20;        // physics steps per tick
    double disturbance      = 0.0;       // rad/s per sqrt(s): a random walk of each link's rate; 0 = none
    double joint_max        = 0.0;       // m/s^2: a second motor, at the joint (plan §13.4).  Its command c is the torque
                                         // over (m2 L2): it enters the upper link's line as +c and the lower link's as
                                         // -mu (L2 / L1) c, as the joint's friction does.  0 = no second motor.
};

struct PendulumCart2Observation {
    int64_t steps       = 0;
    int64_t encoder1    = 0;       // pivot: lower link against the cart, counts from the hang
    int64_t encoder2    = 0;       // joint: upper link against the lower link, counts from the hang (straight)
    bool    switch_low  = false;
    bool    switch_high = false;
};

struct PendulumCart2Truth {
    double x = 0.0, v = 0.0;
    double theta1 = M_PI, omega1 = 0.0;
    double theta2 = M_PI, omega2 = 0.0;
    double accel = 0.0;
};

class PendulumCart2 {
public:
    explicit PendulumCart2(PendulumCart2Params const& p = {}) : p_(p) { reset(); }

    // The rig changed under whatever is driving it (§13.1): its state is kept.
    void set_mass_share(double mu) { p_.mass_share = mu; }
    void set_disturbance(double d) { p_.disturbance = d; }
    void reset(double theta1 = M_PI, double theta2 = M_PI, double omega1 = 0.0, double omega2 = 0.0,
               double x = 0.0, double v = 0.0) {
        t_ = PendulumCart2Truth{};
        t_.x = x; t_.v = v; t_.theta1 = theta1; t_.theta2 = theta2; t_.omega1 = omega1; t_.omega2 = omega2;
        ticks_ = 0; stop_hits_ = 0; clipped_ticks_ = 0;
    }

    void step(double u, double c = 0.0) {
        const double h = p_.tick_dt / static_cast<double>(p_.substeps);
        const double u_clip = std::clamp(u, -p_.accel_max, p_.accel_max);
        if (u_clip != u) ++clipped_ticks_;
        joint_ = std::clamp(c, -p_.joint_max, p_.joint_max);
        for (int i = 0; i < p_.substeps; ++i) substep(u_clip, h);
        ++ticks_;
    }

    void seed_disturbance(uint64_t seed) { noise_ = PendulumCartRng(seed); }

    // A tap: a sudden change of a link's rate that no command produced.
    void disturb(double d_omega1, double d_omega2) { t_.omega1 += d_omega1; t_.omega2 += d_omega2; }

    PendulumCart2Observation observe() const {
        PendulumCart2Observation o;
        o.steps = static_cast<int64_t>(std::llround(t_.x / p_.step_length));
        const double per = 2.0 * M_PI / static_cast<double>(p_.encoder_counts);
        o.encoder1 = static_cast<int64_t>(std::llround((t_.theta1 - M_PI) / per));
        o.encoder2 = static_cast<int64_t>(std::llround((t_.theta2 - t_.theta1) / per));
        o.switch_low  = t_.x <= -p_.travel;
        o.switch_high = t_.x >=  p_.travel;
        return o;
    }

    PendulumCart2Truth const&  truth()  const { return t_; }
    PendulumCart2Params const& params() const { return p_; }
    uint64_t ticks()         const { return ticks_; }
    uint64_t stop_hits()     const { return stop_hits_; }
    uint64_t clipped_ticks() const { return clipped_ticks_; }

    double energy() const {
        const double L1 = p_.length1, L2 = p_.length2, mu = p_.mass_share, g = p_.gravity;
        return 0.5 * L1 * L1 * t_.omega1 * t_.omega1 + 0.5 * mu * L2 * L2 * t_.omega2 * t_.omega2
             + mu * L1 * L2 * t_.omega1 * t_.omega2 * std::cos(t_.theta1 - t_.theta2)
             + g * L1 * std::cos(t_.theta1) + mu * g * L2 * std::cos(t_.theta2);
    }

    // The two angular accelerations at a state under a cart acceleration (public: the reference linearises through it).
    void accel(double th1, double th2, double w1, double w2, double a, double& al1, double& al2, double c = 0.0) const {
        const double L1 = p_.length1, L2 = p_.length2, mu = p_.mass_share, g = p_.gravity, b = p_.viscous;
        const double d = th1 - th2, cd = std::cos(d), s = std::sin(d);
        const double r1 = -mu * L2 * s * w2 * w2 + g * std::sin(th1) - a * std::cos(th1)
                          - L1 * b * w1 + mu * (L2 * L2 / L1) * b * (w2 - w1);
        const double r2 =  L1 * s * w1 * w1 + g * std::sin(th2) - a * std::cos(th2) - L2 * b * (w2 - w1);
        if (c != 0.0) { solve(cd, r1 - mu * (L2 / L1) * c, r2 + c, al1, al2); return; }
        solve(cd, r1, r2, al1, al2);
    }

private:
    // [L1, mu L2 c; L1 c, L2] [a1; a2] = [r1; r2]
    void solve(double c, double r1, double r2, double& a1, double& a2) const {
        const double L1 = p_.length1, L2 = p_.length2, mu = p_.mass_share;
        const double det = L1 * L2 * (1.0 - mu * c * c);
        a1 = (L2 * r1 - mu * L2 * c * r2) / det;
        a2 = (L1 * r2 - L1 * c * r1) / det;
    }

    // A sudden change dv of the cart's speed: an impulse on the pivot, felt by both links.
    void kick(double dv) {
        double d1, d2;
        solve(std::cos(t_.theta1 - t_.theta2), -dv * std::cos(t_.theta1), -dv * std::cos(t_.theta2), d1, d2);
        t_.omega1 += d1; t_.omega2 += d2;
    }

    void substep(double u, double h) {
        const double stop = p_.travel + p_.stop_margin;
        double a = u;
        if ((t_.v >=  p_.speed_max && a > 0.0) || (t_.v <= -p_.speed_max && a < 0.0)) a = 0.0;
        if ((t_.x >=  stop && a > 0.0) || (t_.x <= -stop && a < 0.0)) a = 0.0;

        // Links: classical Runge-Kutta, the cart's acceleration held over the step.
        double k[4][4];                                   // [stage][th1', th2', w1', w2']
        double s[4] = {t_.theta1, t_.theta2, t_.omega1, t_.omega2};
        for (int i = 0; i < 4; ++i) {
            const double f = i == 0 ? 0.0 : (i == 3 ? h : 0.5 * h);
            double y[4];
            for (int j = 0; j < 4; ++j) y[j] = s[j] + (i == 0 ? 0.0 : f * k[i - 1][j]);
            k[i][0] = y[2]; k[i][1] = y[3];
            accel(y[0], y[1], y[2], y[3], a, k[i][2], k[i][3], joint_);
        }
        for (int j = 0; j < 4; ++j) s[j] += h / 6.0 * (k[0][j] + 2.0 * k[1][j] + 2.0 * k[2][j] + k[3][j]);
        t_.theta1 = s[0]; t_.theta2 = s[1]; t_.omega1 = s[2]; t_.omega2 = s[3];

        if (p_.disturbance > 0.0) {
            const double q = p_.disturbance * std::sqrt(h);
            t_.omega1 += q * noise_.normal();
            t_.omega2 += q * noise_.normal();
        }

        t_.x += t_.v * h + 0.5 * a * h * h;
        t_.v  = std::clamp(t_.v + a * h, -p_.speed_max, p_.speed_max);
        t_.accel = a;

        if ((t_.x >= stop && t_.v > 0.0) || (t_.x <= -stop && t_.v < 0.0)) {
            kick(-t_.v);
            t_.v = 0.0;
            t_.x = std::clamp(t_.x, -stop, stop);
            ++stop_hits_;
        }
    }

    PendulumCart2Params p_;
    PendulumCart2Truth  t_;
    PendulumCartRng     noise_{0};
    uint64_t ticks_ = 0, stop_hits_ = 0, clipped_ticks_ = 0;
    double joint_ = 0.0;
};

// ----------------------------------------------------------------------------------------------------------------------
// Control ceiling: a linear-quadratic regulator about upright, given the TRUE model.  An instrument: it is never a brain
// and never an input to one.  State (theta1, theta2, omega1, omega2, x, v).
// ----------------------------------------------------------------------------------------------------------------------
struct PendulumCart2ReferenceParams {
    double q_theta = 60.0, q_omega = 1.0, q_x = 30.0, q_v = 4.0, r_u = 0.02;
};

class PendulumCart2Reference {
public:
    static constexpr int N = 6;

    explicit PendulumCart2Reference(PendulumCart2Params const& p = {}, PendulumCart2ReferenceParams const& r = {})
        : p_(p), r_(r) { solve_lqr(); }

    double command(double th1, double th2, double w1, double w2, double x, double v) const {
        const double z[N] = {th1, th2, w1, w2, x, v};
        double u = 0.0;
        for (int i = 0; i < N; ++i) u -= K_[i] * z[i];
        return std::clamp(u, -p_.accel_max, p_.accel_max);
    }
    const double* gains() const { return K_; }
    double cost_to_go(int i, int j) const { return Pm_[i][j]; }      // the regulator's own summed cost from a state z: z' P z

    // Growth rates (1/s) of the two unstable modes of the upright, without friction: the roots of
    //   s^4 L1 L2 (1 - mu) - s^2 g (L1 + L2) + g^2 = 0.
    static void unstable_rates(PendulumCart2Params const& p, double& fast, double& slow) {
        const double A = p.length1 * p.length2 * (1.0 - p.mass_share), B = p.gravity * (p.length1 + p.length2);
        const double C = p.gravity * p.gravity, disc = std::sqrt(B * B - 4.0 * A * C);
        fast = std::sqrt((B + disc) / (2.0 * A));
        slow = std::sqrt((B - disc) / (2.0 * A));
    }

private:
    void solve_lqr() {
        // Continuous linearisation about upright by central differences through the body's own equations.
        PendulumCart2 body(p_);
        double Ac[N][N] = {}, Bc[N] = {};
        Ac[0][2] = 1.0; Ac[1][3] = 1.0; Ac[4][5] = 1.0; Bc[5] = 1.0;
        const double e = 1e-6;
        for (int j = 0; j < 4; ++j) {
            double zp[4] = {0, 0, 0, 0}, zm[4] = {0, 0, 0, 0}, ap1, ap2, am1, am2;
            zp[j] = e; zm[j] = -e;
            body.accel(zp[0], zp[1], zp[2], zp[3], 0.0, ap1, ap2);
            body.accel(zm[0], zm[1], zm[2], zm[3], 0.0, am1, am2);
            Ac[2][j] = (ap1 - am1) / (2.0 * e); Ac[3][j] = (ap2 - am2) / (2.0 * e);
        }
        {
            double ap1, ap2, am1, am2;
            body.accel(0, 0, 0, 0,  1.0, ap1, ap2);
            body.accel(0, 0, 0, 0, -1.0, am1, am2);
            Bc[2] = 0.5 * (ap1 - am1); Bc[3] = 0.5 * (ap2 - am2);
        }
        // Exact zero-order hold: exp([Ac Bc; 0 0] T) by its series (scaled and squared).
        constexpr int M = N + 1;
        double X[M][M] = {}, E[M][M] = {}, term[M][M] = {};
        const int squarings = 6;
        const double T = p_.tick_dt / static_cast<double>(1 << squarings);
        for (int i = 0; i < N; ++i) { for (int j = 0; j < N; ++j) X[i][j] = Ac[i][j] * T; X[i][N] = Bc[i] * T; }
        for (int i = 0; i < M; ++i) { E[i][i] = 1.0; term[i][i] = 1.0; }
        for (int n = 1; n <= 18; ++n) {
            double nt[M][M] = {};
            for (int i = 0; i < M; ++i) for (int j = 0; j < M; ++j) for (int k = 0; k < M; ++k) nt[i][j] += term[i][k] * X[k][j];
            for (int i = 0; i < M; ++i) for (int j = 0; j < M; ++j) { term[i][j] = nt[i][j] / n; E[i][j] += term[i][j]; }
        }
        for (int q = 0; q < squarings; ++q) {
            double sq[M][M] = {};
            for (int i = 0; i < M; ++i) for (int j = 0; j < M; ++j) for (int k = 0; k < M; ++k) sq[i][j] += E[i][k] * E[k][j];
            for (int i = 0; i < M; ++i) for (int j = 0; j < M; ++j) E[i][j] = sq[i][j];
        }
        double A[N][N], B[N];
        for (int i = 0; i < N; ++i) { for (int j = 0; j < N; ++j) A[i][j] = E[i][j]; B[i] = E[i][N]; }

        const double Q[N] = {r_.q_theta, r_.q_theta, r_.q_omega, r_.q_omega, r_.q_x, r_.q_v};
        double P[N][N] = {};
        for (int i = 0; i < N; ++i) P[i][i] = Q[i];
        for (int it = 0; it < 200000; ++it) {
            double PA[N][N] = {}, PB[N] = {};
            for (int i = 0; i < N; ++i) {
                for (int j = 0; j < N; ++j) for (int k = 0; k < N; ++k) PA[i][j] += P[i][k] * A[k][j];
                for (int k = 0; k < N; ++k) PB[i] += P[i][k] * B[k];
            }
            double BPB = r_.r_u, BPA[N] = {};
            for (int i = 0; i < N; ++i) { BPB += B[i] * PB[i]; for (int j = 0; j < N; ++j) BPA[j] += B[i] * PA[i][j]; }
            double Pn[N][N], diff = 0.0;
            for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) {
                double s = 0.0;
                for (int k = 0; k < N; ++k) s += A[k][i] * PA[k][j];
                Pn[i][j] = s - BPA[i] * BPA[j] / BPB + (i == j ? Q[i] : 0.0);
            }
            for (int i = 0; i < N; ++i) for (int j = i; j < N; ++j) {
                const double sym = 0.5 * (Pn[i][j] + Pn[j][i]);
                diff = std::max(diff, std::abs(sym - P[i][j]) / (1.0 + std::abs(sym)));
                Pn[i][j] = Pn[j][i] = sym;
            }
            for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) P[i][j] = Pn[i][j];
            for (int j = 0; j < N; ++j) K_[j] = BPA[j] / BPB;
            if (diff < 1e-12) break;
        }
        for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) Pm_[i][j] = P[i][j];
    }

    PendulumCart2Params p_;
    PendulumCart2ReferenceParams r_;
    double K_[N] = {}, Pm_[N][N] = {};
};

// ----------------------------------------------------------------------------------------------------------------------
// The same ceiling with the second motor (plan §13.4): two commands, the cart's acceleration and the joint's.  An
// instrument, as the one above.
// ----------------------------------------------------------------------------------------------------------------------
class PendulumCart2Reference2 {
public:
    static constexpr int N = 6, M = 2;

    explicit PendulumCart2Reference2(PendulumCart2Params const& p = {}, PendulumCart2ReferenceParams const& r = {}, double r_c = 0.02)
        : p_(p), r_(r), r_c_(r_c) { solve_lqr(); }

    void command(double th1, double th2, double w1, double w2, double x, double v, double& u, double& c) const {
        const double z[N] = {th1, th2, w1, w2, x, v};
        double o[M] = {0.0, 0.0};
        for (int m = 0; m < M; ++m) for (int i = 0; i < N; ++i) o[m] -= K_[m][i] * z[i];
        u = std::clamp(o[0], -p_.accel_max, p_.accel_max);
        c = std::clamp(o[1], -p_.joint_max, p_.joint_max);
    }
    double gain(int m, int i) const { return K_[m][i]; }

private:
    void solve_lqr() {
        PendulumCart2 body(p_);
        double Ac[N][N] = {}, Bc[N][M] = {};
        Ac[0][2] = 1.0; Ac[1][3] = 1.0; Ac[4][5] = 1.0; Bc[5][0] = 1.0;
        const double e = 1e-6;
        for (int j = 0; j < 4; ++j) {
            double zp[4] = {0, 0, 0, 0}, zm[4] = {0, 0, 0, 0}, ap1, ap2, am1, am2;
            zp[j] = e; zm[j] = -e;
            body.accel(zp[0], zp[1], zp[2], zp[3], 0.0, ap1, ap2);
            body.accel(zm[0], zm[1], zm[2], zm[3], 0.0, am1, am2);
            Ac[2][j] = (ap1 - am1) / (2.0 * e); Ac[3][j] = (ap2 - am2) / (2.0 * e);
        }
        {
            double ap1, ap2, am1, am2;
            body.accel(0, 0, 0, 0,  1.0, ap1, ap2); body.accel(0, 0, 0, 0, -1.0, am1, am2);
            Bc[2][0] = 0.5 * (ap1 - am1); Bc[3][0] = 0.5 * (ap2 - am2);
            body.accel(0, 0, 0, 0, 0.0, ap1, ap2,  1.0); body.accel(0, 0, 0, 0, 0.0, am1, am2, -1.0);
            Bc[2][1] = 0.5 * (ap1 - am1); Bc[3][1] = 0.5 * (ap2 - am2);
        }
        constexpr int W = N + M;
        double X[W][W] = {}, E[W][W] = {}, term[W][W] = {};
        const int squarings = 6;
        const double T = p_.tick_dt / static_cast<double>(1 << squarings);
        for (int i = 0; i < N; ++i) { for (int j = 0; j < N; ++j) X[i][j] = Ac[i][j] * T; for (int m = 0; m < M; ++m) X[i][N + m] = Bc[i][m] * T; }
        for (int i = 0; i < W; ++i) { E[i][i] = 1.0; term[i][i] = 1.0; }
        for (int n = 1; n <= 18; ++n) {
            double nt[W][W] = {};
            for (int i = 0; i < W; ++i) for (int j = 0; j < W; ++j) for (int k = 0; k < W; ++k) nt[i][j] += term[i][k] * X[k][j];
            for (int i = 0; i < W; ++i) for (int j = 0; j < W; ++j) { term[i][j] = nt[i][j] / n; E[i][j] += term[i][j]; }
        }
        for (int q = 0; q < squarings; ++q) {
            double sq[W][W] = {};
            for (int i = 0; i < W; ++i) for (int j = 0; j < W; ++j) for (int k = 0; k < W; ++k) sq[i][j] += E[i][k] * E[k][j];
            for (int i = 0; i < W; ++i) for (int j = 0; j < W; ++j) E[i][j] = sq[i][j];
        }
        double A[N][N], B[N][M];
        for (int i = 0; i < N; ++i) { for (int j = 0; j < N; ++j) A[i][j] = E[i][j]; for (int m = 0; m < M; ++m) B[i][m] = E[i][N + m]; }

        const double Q[N] = {r_.q_theta, r_.q_theta, r_.q_omega, r_.q_omega, r_.q_x, r_.q_v}, R[M] = {r_.r_u, r_c_};
        double P[N][N] = {};
        for (int i = 0; i < N; ++i) P[i][i] = Q[i];
        for (int it = 0; it < 200000; ++it) {
            double PA[N][N] = {}, PB[N][M] = {};
            for (int i = 0; i < N; ++i) for (int k = 0; k < N; ++k) {
                for (int j = 0; j < N; ++j) PA[i][j] += P[i][k] * A[k][j];
                for (int m = 0; m < M; ++m) PB[i][m] += P[i][k] * B[k][m];
            }
            double G[M][M] = {{R[0], 0.0}, {0.0, R[1]}}, BPA[M][N] = {};
            for (int m = 0; m < M; ++m) for (int i = 0; i < N; ++i) {
                for (int n = 0; n < M; ++n) G[m][n] += B[i][m] * PB[i][n];
                for (int j = 0; j < N; ++j) BPA[m][j] += B[i][m] * PA[i][j];
            }
            const double det = G[0][0] * G[1][1] - G[0][1] * G[1][0];
            const double Gi[M][M] = {{G[1][1] / det, -G[0][1] / det}, {-G[1][0] / det, G[0][0] / det}};
            double Kn[M][N] = {};
            for (int m = 0; m < M; ++m) for (int j = 0; j < N; ++j) for (int n = 0; n < M; ++n) Kn[m][j] += Gi[m][n] * BPA[n][j];
            double Pn[N][N], diff = 0.0;
            for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) {
                double s = 0.0;
                for (int k = 0; k < N; ++k) s += A[k][i] * PA[k][j];
                for (int m = 0; m < M; ++m) s -= BPA[m][i] * Kn[m][j];
                Pn[i][j] = s + (i == j ? Q[i] : 0.0);
            }
            for (int i = 0; i < N; ++i) for (int j = i; j < N; ++j) {
                const double sym = 0.5 * (Pn[i][j] + Pn[j][i]);
                diff = std::max(diff, std::abs(sym - P[i][j]) / (1.0 + std::abs(sym)));
                Pn[i][j] = Pn[j][i] = sym;
            }
            for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) P[i][j] = Pn[i][j];
            for (int m = 0; m < M; ++m) for (int j = 0; j < N; ++j) K_[m][j] = Kn[m][j];
            if (diff < 1e-12) break;
        }
    }

    PendulumCart2Params p_;
    PendulumCart2ReferenceParams r_;
    double r_c_ = 0.02, K_[M][N] = {};
};

}  // namespace ogma::body
