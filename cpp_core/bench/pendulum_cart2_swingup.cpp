// =============================================================================
// pendulum_cart2_swingup — can the two links be raised from hanging at all? (plan §13.9, E10 stage 0)
// =============================================================================
//
// An INSTRUMENT.  A planner given the true model (the rig's own equations, without the disturbance) searches for a
// sequence of commands that takes both links from hanging to upright inside the rail, the speed limit and the drive's
// envelope; the plan is then followed on the disturbed rig from the true state, re-planned as it goes, and handed to
// the reference regulator near upright.  It sizes the task before any brain is graded on it.  Never a brain, never an
// input to one.
//
// The planner is the iterative linear-quadratic method on the tick map (derivatives by central differences through
// PendulumCart2::step), from several sinusoidal first guesses.
//
//   pendulum_cart2_swingup [--joint_max J] [--plan_s 4] [--tries 12] [--iters 300] [--seeds 20] [--disturbance 0.3]
//                          [--mass_share 0.5] [--replan 5] [--hold_s 10] [--accel_plan 12] [--verbose]

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "ogma/body/PendulumCart2.hpp"

using namespace ogma::body;

namespace {

constexpr int N = 6;
using Vs = Eigen::Matrix<double, N, 1>;
using Ms = Eigen::Matrix<double, N, N>;

struct Opt {
    double joint_max = 0.0, plan_s = 4.0, disturbance = 0.3, mass_share = 0.5, hold_s = 10.0, accel_plan = 12.0;
    double x_soft = 0.30, v_soft = 1.2, catch_cost = 60.0;
    int tries = 12, iters = 300, seeds = 20, replan = 5, replan_iters = 4, attempts = 1;
    bool verbose = false;
};

struct Planner {
    PendulumCart2Params p;      // no disturbance
    Opt o;
    int M = 1, T = 0;
    Vs target = Vs::Zero();
    Vs qf, q;                   // terminal and running weights on the state error
    double r_u = 0.01, r_c = 0.01, w_x = 4000.0, w_v = 400.0;

    Planner(PendulumCart2Params const& pp, Opt const& oo) : p(pp), o(oo) {
        p.disturbance = 0.0;
        M = o.joint_max > 0.0 ? 2 : 1;
        T = static_cast<int>(std::lround(o.plan_s / p.tick_dt));
        qf << 2000, 2000, 200, 200, 400, 200;
        q << 0.2, 0.2, 0.0, 0.0, 0.2, 0.0;
    }

    Vs f(Vs const& s, Eigen::Vector2d const& u) const {
        PendulumCart2 rig(p);
        rig.reset(s[0], s[1], s[2], s[3], s[4], s[5]);
        rig.step(u[0], M == 2 ? u[1] : 0.0);
        auto const& t = rig.truth();
        Vs n; n << t.theta1, t.theta2, t.omega1, t.omega2, t.x, t.v;
        return n;
    }
    void clampu(Eigen::Vector2d& u) const {
        u[0] = std::clamp(u[0], -o.accel_plan, o.accel_plan);
        u[1] = M == 2 ? std::clamp(u[1], -o.joint_max, o.joint_max) : 0.0;
    }
    static double soft(double z, double z0) { const double e = std::abs(z) - z0; return e > 0.0 ? e : 0.0; }

    double running(Vs const& s, Eigen::Vector2d const& u) const {
        const Vs e = s - target;
        double c = 0.5 * (q.array() * e.array().square()).sum() + 0.5 * r_u * u[0] * u[0] + 0.5 * r_c * u[1] * u[1];
        const double ex = soft(s[4], o.x_soft), ev = soft(s[5], o.v_soft);
        return c + 0.5 * w_x * ex * ex + 0.5 * w_v * ev * ev;
    }
    double terminal(Vs const& s) const { const Vs e = s - target; return 0.5 * (qf.array() * e.array().square()).sum(); }

    double rollout(Vs const& s0, std::vector<Eigen::Vector2d> const& U, std::vector<Vs>& X, int from = 0) const {
        X.resize(U.size() + 1);
        X[from] = s0;
        double c = 0.0;
        for (size_t t = from; t < U.size(); ++t) { c += running(X[t], U[t]); X[t + 1] = f(X[t], U[t]); }
        return c + terminal(X[U.size()]);
    }

    // The iterative linear-quadratic method on ticks [from, T).  U and X hold the plan; K the feedback about it.
    double improve(Vs const& s0, std::vector<Eigen::Vector2d>& U, std::vector<Vs>& X,
                   std::vector<Eigen::Matrix<double, 2, N>>& K, int from, int iters) const {
        const int Tn = static_cast<int>(U.size());
        const bool warm = static_cast<int>(K.size()) == Tn && static_cast<int>(X.size()) == Tn + 1 && from > 0;
        K.resize(Tn, Eigen::Matrix<double, 2, N>::Zero());
        if (warm) {                                   // a re-plan: the new nominal is the old plan followed with its feedback
            Vs x = s0;
            for (int t = from; t < Tn; ++t) {
                Eigen::Vector2d u = U[t] + K[t] * (x - X[t]);
                clampu(u);
                X[t] = x; U[t] = u; x = f(x, u);
            }
        }
        double cost = rollout(s0, U, X, from);
        double reg = 1e-3;
        std::vector<Ms> A(Tn); std::vector<Eigen::Matrix<double, N, 2>> B(Tn);
        std::vector<Eigen::Vector2d> kff(Tn);
        for (int it = 0; it < iters; ++it) {
            for (int t = from; t < Tn; ++t) {
                const double eps[N] = {1e-5, 1e-5, 1e-4, 1e-4, 1e-5, 1e-4};
                for (int j = 0; j < N; ++j) {
                    Vs a = X[t], b = X[t]; a[j] += eps[j]; b[j] -= eps[j];
                    A[t].col(j) = (f(a, U[t]) - f(b, U[t])) / (2.0 * eps[j]);
                }
                B[t].setZero();
                for (int m = 0; m < M; ++m) {
                    Eigen::Vector2d a = U[t], b = U[t]; a[m] += 1e-4; b[m] -= 1e-4;
                    B[t].col(m) = (f(X[t], a) - f(X[t], b)) / 2e-4;
                }
            }
            bool ok = false;
            for (int attempt = 0; attempt < 12 && !ok; ++attempt) {
                Vs Vx = (qf.array() * (X[Tn] - target).array()).matrix();
                Ms Vxx = qf.asDiagonal();
                bool pd = true;
                for (int t = Tn - 1; t >= from && pd; --t) {
                    Vs lx = (q.array() * (X[t] - target).array()).matrix();
                    Ms lxx = q.asDiagonal();
                    const double ex = soft(X[t][4], o.x_soft), ev = soft(X[t][5], o.v_soft);
                    if (ex > 0.0) { lx[4] += w_x * ex * (X[t][4] > 0 ? 1.0 : -1.0); lxx(4, 4) += w_x; }
                    if (ev > 0.0) { lx[5] += w_v * ev * (X[t][5] > 0 ? 1.0 : -1.0); lxx(5, 5) += w_v; }
                    Eigen::Vector2d lu(r_u * U[t][0], r_c * U[t][1]);
                    Eigen::Matrix2d luu = Eigen::Matrix2d::Zero(); luu(0, 0) = r_u; luu(1, 1) = r_c;
                    const Vs Qx = lx + A[t].transpose() * Vx;
                    Eigen::Vector2d Qu = lu + B[t].transpose() * Vx;
                    const Ms Qxx = lxx + A[t].transpose() * Vxx * A[t];
                    Eigen::Matrix2d Quu = luu + B[t].transpose() * Vxx * B[t] + reg * Eigen::Matrix2d::Identity();
                    Eigen::Matrix<double, 2, N> Qux = B[t].transpose() * Vxx * A[t];
                    if (M == 1) { Quu(0, 1) = Quu(1, 0) = 0.0; Quu(1, 1) = 1.0; Qu[1] = 0.0; Qux.row(1).setZero(); }
                    if (Quu(0, 0) <= 0.0 || Quu.determinant() <= 0.0) { pd = false; break; }
                    const Eigen::Matrix2d Qi = Quu.inverse();
                    kff[t] = -Qi * Qu;
                    K[t] = -Qi * Qux;
                    Vx = Qx + K[t].transpose() * Quu * kff[t] + K[t].transpose() * Qu + Qux.transpose() * kff[t];
                    Vxx = Qxx + K[t].transpose() * Quu * K[t] + K[t].transpose() * Qux + Qux.transpose() * K[t];
                    Vxx = 0.5 * (Vxx + Vxx.transpose().eval());
                }
                if (!pd) { reg *= 10.0; continue; }
                for (double alpha = 1.0; alpha > 1e-4; alpha *= 0.5) {
                    std::vector<Eigen::Vector2d> Un = U; std::vector<Vs> Xn = X;
                    double c = 0.0;
                    for (int t = from; t < Tn; ++t) {
                        Un[t] = U[t] + alpha * kff[t] + K[t] * (Xn[t] - X[t]);
                        clampu(Un[t]);
                        c += running(Xn[t], Un[t]);
                        Xn[t + 1] = f(Xn[t], Un[t]);
                    }
                    c += terminal(Xn[Tn]);
                    if (c < cost) {
                        const double gain = cost - c;
                        U = Un; X = Xn; cost = c; ok = true; reg = std::max(1e-6, reg * 0.5);
                        if (gain < 1e-7 * (1.0 + cost)) return cost;
                        break;
                    }
                }
                if (!ok) reg *= 10.0;
                if (reg > 1e8) return cost;
            }
            if (!ok) break;
        }
        return cost;
    }
};

double wrap(double a) { return std::remainder(a, 2.0 * M_PI); }

}  // namespace

int main(int argc, char** argv) {
    Opt o;
    PendulumCart2Params p;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return std::atof(argv[++i]); };
        if (a == "--joint_max") o.joint_max = val();
        else if (a == "--plan_s") o.plan_s = val();
        else if (a == "--tries") o.tries = static_cast<int>(val());
        else if (a == "--iters") o.iters = static_cast<int>(val());
        else if (a == "--seeds") o.seeds = static_cast<int>(val());
        else if (a == "--disturbance") o.disturbance = val();
        else if (a == "--mass_share") o.mass_share = val();
        else if (a == "--replan") o.replan = static_cast<int>(val());
        else if (a == "--hold_s") o.hold_s = val();
        else if (a == "--accel_plan") o.accel_plan = val();
        else if (a == "--attempts") o.attempts = static_cast<int>(val());
        else if (a == "--replan_iters") o.replan_iters = static_cast<int>(val());
        else if (a == "--verbose") o.verbose = true;
        else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
    }
    p.mass_share = o.mass_share; p.joint_max = o.joint_max; p.disturbance = o.disturbance;

    Planner pl(p, o);
    Vs s0; s0 << M_PI, M_PI, 0, 0, 0, 0;

    // The plan: best of several first guesses.
    PendulumCartRng rng(4242);
    std::vector<Eigen::Vector2d> bestU; std::vector<Vs> bestX; std::vector<Eigen::Matrix<double, 2, N>> bestK;
    double best = 1e300;
    auto search = [&](Vs const& from_state, int tries, int iters, std::vector<Eigen::Vector2d>& oU, std::vector<Vs>& oX,
                      std::vector<Eigen::Matrix<double, 2, N>>& oK) {
        double b = 1e300;
        for (int k = 0; k < tries; ++k) {
            const double freq = 0.5 + 1.5 * rng.uniform(), amp = 2.0 + 8.0 * rng.uniform(), ph = 2.0 * M_PI * rng.uniform();
            std::vector<Eigen::Vector2d> U(pl.T);
            for (int t = 0; t < pl.T; ++t) {
                U[t] = Eigen::Vector2d(amp * std::sin(2.0 * M_PI * freq * t * p.tick_dt + ph), 0.0);
                pl.clampu(U[t]);
            }
            std::vector<Vs> X; std::vector<Eigen::Matrix<double, 2, N>> K;
            const double c = pl.improve(from_state, U, X, K, 0, iters);
            if (c < b) { b = c; oU = U; oX = X; oK = K; }
        }
        return b;
    };
    for (int k = 0; k < o.tries; ++k) {
        const double freq = 0.5 + 1.5 * rng.uniform(), amp = 2.0 + 8.0 * rng.uniform(), ph = 2.0 * M_PI * rng.uniform();
        const double jf = 0.5 + 1.5 * rng.uniform(), ja = o.joint_max * rng.uniform(), jp = 2.0 * M_PI * rng.uniform();
        std::vector<Eigen::Vector2d> U(pl.T);
        for (int t = 0; t < pl.T; ++t) {
            const double tt = t * p.tick_dt;
            U[t] = Eigen::Vector2d(amp * std::sin(2.0 * M_PI * freq * tt + ph), ja * std::sin(2.0 * M_PI * jf * tt + jp));
            pl.clampu(U[t]);
        }
        std::vector<Vs> X; std::vector<Eigen::Matrix<double, 2, N>> K;
        const double c = pl.improve(s0, U, X, K, 0, o.iters);
        const Vs e = X[pl.T] - pl.target;
        if (o.verbose) std::fprintf(stderr, "try %2d  freq %.2f amp %.1f  cost %.3f  end th1 %.2f th2 %.2f deg\n", k, freq, amp, c,
                                    e[0] * 180 / M_PI, e[1] * 180 / M_PI);
        if (c < best) { best = c; bestU = U; bestX = X; bestK = K; }
    }
    double px = 0, pv = 0, ru = 0, rc = 0, pu = 0;
    for (int t = 0; t < pl.T; ++t) {
        px = std::max(px, std::abs(bestX[t][4])); pv = std::max(pv, std::abs(bestX[t][5]));
        pu = std::max(pu, std::abs(bestU[t][0])); ru += bestU[t][0] * bestU[t][0]; rc += bestU[t][1] * bestU[t][1];
    }
    const Vs e = bestX[pl.T] - pl.target;
    const bool planned = std::abs(e[0]) < 0.05 && std::abs(e[1]) < 0.05 && std::abs(e[2]) < 0.5 && std::abs(e[3]) < 0.5;
    std::printf("plan\tjoint_max %.1f\tmass_share %.2f\tplan_s %.1f\tcost %.3f\treaches_upright %d\tend_deg %.2f %.2f\tend_rate %.2f %.2f\t"
                "peak_x %.3f\tpeak_v %.2f\tpeak_u %.1f\trms_u %.2f\trms_c %.2f\n",
                o.joint_max, o.mass_share, o.plan_s, best, planned ? 1 : 0, e[0] * 180 / M_PI, e[1] * 180 / M_PI, e[2], e[3],
                px, pv, pu, std::sqrt(ru / pl.T), std::sqrt(rc / pl.T));

    // Following the plan on the disturbed rig, from the true state.
    PendulumCart2Reference ref1(pl.p);
    PendulumCart2Reference2 ref2(pl.p);
    const int hold_ticks = static_cast<int>(std::lround(o.hold_s / p.tick_dt));
    int raised = 0, held = 0, stops = 0;
    double mean_catch = 0.0;
    for (int seed = 0; seed < o.seeds; ++seed) {
        PendulumCart2 rig(p); rig.seed_disturbance(77 + seed);
        rig.reset(M_PI, M_PI);
        std::vector<Eigen::Vector2d> U = bestU; std::vector<Vs> X = bestX; std::vector<Eigen::Matrix<double, 2, N>> K = bestK;
        bool caught = false; int catch_tick = -1, up_ticks = 0, last_fall = 0, t0 = 0, attempt = 1;
        double off1 = 0.0, off2 = 0.0;
        const int total = o.attempts * pl.T + hold_ticks;
        for (int tt = 0; tt < total; ++tt) {
            int t = tt - t0;
            auto const& tr = rig.truth();
            Vs s; s << tr.theta1 - off1, tr.theta2 - off2, tr.omega1, tr.omega2, tr.x, tr.v;
            const double a1 = wrap(s[0]), a2 = wrap(s[1]);
            if (!caught && t >= pl.T && attempt < o.attempts) {        // the plan ran out without a catch: plan again from here
                off1 = tr.theta1 - a1; off2 = tr.theta2 - (a1 + wrap(s[1] - s[0]));
                s[0] = tr.theta1 - off1; s[1] = tr.theta2 - off2;
                search(s, 3, 120, U, X, K);
                t0 = tt; t = 0; ++attempt;
            }
            if (!caught && t < pl.T) {
                // near enough upright for the regulator?
                const double z[N] = {a1, a2, s[2], s[3], s[4], s[5]};
                double ctg = 0.0;
                for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) ctg += z[i] * ref1.cost_to_go(i, j) * z[j];
                if (std::abs(a1) < 0.25 && std::abs(a2) < 0.25 && (o.joint_max > 0.0 || ctg < o.catch_cost)) { caught = true; catch_tick = tt; }
            } else if (!caught) { caught = true; catch_tick = tt; }
            double u = 0.0, c = 0.0;
            if (caught) {
                if (o.joint_max > 0.0) ref2.command(a1, a2, s[2], s[3], s[4], s[5], u, c);
                else u = ref1.command(a1, a2, s[2], s[3], s[4], s[5]);
            } else {
                if (o.replan > 0 && t > 0 && t % o.replan == 0) pl.improve(s, U, X, K, t, o.replan_iters);
                Eigen::Vector2d uu = U[t] + K[t] * (s - X[t]);
                uu[0] = std::clamp(uu[0], -p.accel_max, p.accel_max);
                u = uu[0]; c = uu[1];
            }
            rig.step(u, c);
            const bool up = std::abs(wrap(rig.truth().theta1)) < 0.35 && std::abs(wrap(rig.truth().theta2)) < 0.35;
            if (up) ++up_ticks; else last_fall = tt;
        }
        const bool was_raised = catch_tick >= 0 && up_ticks > 25;
        const bool was_held = total - last_fall > static_cast<int>(5.0 / p.tick_dt);     // upright through the last 5 s
        raised += was_raised; held += was_held; stops += rig.stop_hits() > 0;
        mean_catch += catch_tick * p.tick_dt;
        if (o.verbose) std::fprintf(stderr, "seed %2d  handed over at %.2f s  up %.1f s  held_to_end %d  stop_hits %llu\n", seed,
                                    catch_tick * p.tick_dt, up_ticks * p.tick_dt, was_held ? 1 : 0,
                                    static_cast<unsigned long long>(rig.stop_hits()));
    }
    std::printf("follow\tdisturbance %.2f\tseeds %d\traised %d\theld_last_5s %d\truns_hitting_a_stop %d\tmean_handover_s %.2f\n",
                o.disturbance, o.seeds, raised, held, stops, mean_catch / o.seeds);
    return 0;
}
