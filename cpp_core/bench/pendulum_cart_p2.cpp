// =============================================================================
// pendulum_cart_p2.cpp — stage P2 of the pendulum-cart bench: the brain's first parts, watching only
// =============================================================================
//
// Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md (§4.1, §11.3).  The rig is moved by random commands; a real EPM
// earns its nodes over the pole's angle; and several READERS learn, online and from the brain's own sensors only, to
// predict the next encoder reading.  Nothing here acts on the rig.  The truth (the simulator's angle and rate) grades.
//
// A reader is: a KEY that picks a head each tick, and the head's FORM.
//
//   node, constant        key (node, command bin)                  head: the mean next change            [control]
//   node + linear         key  node                                head: change' ~ a + b*change + c*command   [primary]
//   node, came + linear   key (node, came-from node)               head: the same linear form
//   path, constant        key (node, came-from, pace, command bin) head: the mean next change            [the path arm]
//   history, constant     key (node of a second EPM over angle and the last change, command bin)         [the history arm]
//
// "change" is this tick's encoder reading minus the last; "command" is the acceleration about to be held.  A linear head
// is recursive least squares, graded by its own error.  The node names the regime; in the linear readers the pole's rate
// lives as a continuous number inside the head.  The heads sit OUTSIDE the EPM, keyed by its winner, as the
// BeliefFilter's decode heads do; the EPM is not changed.
//
// Graded (on the last --grade seconds of each run, after learning on all of it up to then):
//   the angle 1, 5 and 25 ticks ahead, given the commands that were in fact held (as the true-model filter is given them);
//   the consistency of the one-tick prediction (NIS: squared error over the head's own stated variance; 1 is honest);
//   the rate the reader implies, (this change + the predicted next change) / 2 ticks, against the true rate.
//
//   pendulum_cart_p2 [--seeds 20] [--seconds 600] [--grade 120] [--disturbance 0] [--min_insertion_error 0.02]
//
// An instrument: nothing consumes these readers yet.

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/BeliefFilter.hpp"
#include "ogma/modules/EPM.hpp"

#include "ogma/body/PendulumCartReference.hpp"

using namespace ogma::body;

namespace {

// ---- a head: recursive least squares on up to 3 features, with the variance of its own prior errors ------------------
struct Head {
    static constexpr int MAXD = 12;
    int d = 1;
    double w[MAXD] = {}, P[MAXD][MAXD] = {};
    Head() { for (int i = 0; i < MAXD; ++i) P[i][i] = 1e4; }
    double n = 0, se = 0;                    // prior squared errors, for the stated variance
    double predict(const double* x) const { double y = 0; for (int i = 0; i < d; ++i) y += w[i] * x[i]; return y; }
    double variance(double fallback) const { return n >= 8 ? se / n : fallback; }
    void update(const double* x, double y) {
        const double e = y - predict(x);
        if (n >= 1) { se += e * e; }
        double Px[MAXD] = {}, xPx = 1.0;
        for (int i = 0; i < d; ++i) for (int j = 0; j < d; ++j) Px[i] += P[i][j] * x[j];
        for (int i = 0; i < d; ++i) xPx += x[i] * Px[i];
        for (int i = 0; i < d; ++i) w[i] += Px[i] * e / xPx;
        for (int i = 0; i < d; ++i) for (int j = 0; j < d; ++j) P[i][j] -= Px[i] * Px[j] / xPx;
        if (n >= 1) n += 1; else n = 1;
    }
};

int command_bin(double u) { return u < -6 ? 0 : u < -2 ? 1 : u <= 2 ? 2 : u <= 6 ? 3 : 4; }
int pace_bucket(int d) { return d <= 1 ? 0 : d == 2 ? 1 : d <= 4 ? 2 : d <= 8 ? 3 : d <= 16 ? 4 : 5; }

// ---- the path a winner takes: came-from and pace -------------------------------------------------------------------
struct Path {
    int node = -1, came = -1, d_prev = 0, d_now = 0;
    void step(int winner) {
        if (winner != node) { came = node; d_prev = d_now; d_now = 0; node = winner; }
        ++d_now;
    }
    int pace() const { return pace_bucket(std::max(d_prev, d_now)); }
};

enum class Kind { NodeConst, NodeLinear, CameLinear, PathConst, HistConst };

// What a linear head may read, beyond the constant, the last change and the command:
//   offsets  where the reading sits inside its node (the reading minus the node's prototype, the EPM's own residual), and
//            that offset times the command: the node's rule bends across the node instead of being one flat rule
//   lastcmd  the command held over the tick that just ended.  The last change is the pole's AVERAGE rate over that tick,
//            and how far the rate at its end differs from the average depends on what the cart did during it
//   prior    the head's own earlier prediction of the change it has just measured: with it the head can learn how far to
//            trust a single quantised reading against its own running estimate (the innovation form of a Kalman filter)
struct Features { double change, u, ds, dc, prior, up = 0.0; };      // up: the command held over the tick just ended

struct Reader {
    const char* name; Kind kind; bool offsets = false, prior = false, global = false, residual = false, lastcmd = false;
    bool raw = false;   // the head reads the wrapped angle itself (or its distance from the node's own angle), never (sin, cos)
    int min_n = 0;                                          // a head younger than this is not trusted in a roll
    std::unordered_map<int64_t, Head> heads;
    double g_se = 0, g_n = 0;                               // global prior variance, the fallback
    bool linear() const { return kind == Kind::NodeLinear || kind == Kind::CameLinear; }
    int dim() const { return !linear() ? 1 : 3 + (offsets ? (raw ? 2 : 4) : 0) + (prior ? 1 : 0) + (lastcmd ? 1 + (offsets ? (raw ? 1 : 2) : 0) : 0); }
    void fill(double* x, Features const& f) const {
        int n = 0; x[n++] = 1.0;
        if (!linear()) return;
        x[n++] = f.change; x[n++] = f.u;
        if (offsets && raw) { x[n++] = f.ds; x[n++] = f.u * f.ds; }
        else if (offsets) { x[n++] = f.ds; x[n++] = f.dc; x[n++] = f.u * f.ds; x[n++] = f.u * f.dc; }
        if (prior) x[n++] = f.prior;
        if (lastcmd) { x[n++] = f.up; if (offsets) { x[n++] = f.up * f.ds; if (!raw) x[n++] = f.up * f.dc; } }
    }
    int64_t key(Path const& pole, int hist_node, double u_next) const {
        const int64_t b = command_bin(u_next);
        switch (kind) {
            case Kind::NodeConst:  return static_cast<int64_t>(pole.node + 1) * 8 + b;
            case Kind::NodeLinear: return global ? 0 : pole.node + 1;
            case Kind::CameLinear: return static_cast<int64_t>(pole.node + 1) * 100003 + (pole.came + 1);
            case Kind::PathConst:  return ((static_cast<int64_t>(pole.node + 1) * 100003 + (pole.came + 1)) * 8 + pole.pace()) * 8 + b;
            case Kind::HistConst:  return static_cast<int64_t>(hist_node + 1) * 8 + b;
        }
        return 0;
    }
    // Predicted next change of the reading.  `var` is the head's stated variance for it.
    double predict(int64_t k, Features const& f, double* var = nullptr) const {
        auto it = heads.find(k);
        const double fb = g_n > 0 ? g_se / g_n : 1.0;
        if (it == heads.end() || it->second.n < min_n) { if (var) *var = fb; return f.change; }      // an unseen or young state: the rate carries on
        double x[Head::MAXD]; fill(x, f);
        if (var) *var = it->second.variance(fb);
        return it->second.predict(x);
    }
    void learn(int64_t k, Features const& f, double next_change) {
        double x[Head::MAXD]; fill(x, f);
        Head& h = heads[k];
        if (h.n == 0) { h.d = dim(); if (!linear()) h.w[0] = next_change; else if (!residual) h.w[1] = 1.0;
                        if (residual) for (int i = 0; i < Head::MAXD; ++i) h.P[i][i] = 1e-6; }   // a correction starts sure of zero
        const double e = next_change - h.predict(x);
        g_se += e * e; g_n += 1;
        h.update(x, next_change);
    }
};

// ---- nearest known prototype, for rolling a prediction forward through the vocabulary ---------------------------------
struct Protos {
    std::vector<int> ids; std::vector<Eigen::VectorXf> ps; std::unordered_map<int, int> at;
    void set(int id, Eigen::VectorXf const& p) {
        auto it = at.find(id);
        if (it == at.end()) { at[id] = static_cast<int>(ids.size()); ids.push_back(id); ps.push_back(p); } else ps[it->second] = p;
    }
    void drop(int id) {
        auto it = at.find(id); if (it == at.end()) return;
        const int i = it->second, last = static_cast<int>(ids.size()) - 1;
        ids[i] = ids[last]; ps[i] = ps[last]; at[ids[i]] = i; ids.pop_back(); ps.pop_back(); at.erase(id);
    }
    const Eigen::VectorXf* get(int id) const { auto it = at.find(id); return it == at.end() ? nullptr : &ps[it->second]; }
    int nearest(Eigen::VectorXf const& x) const {
        int best = -1; float bd = 1e30f;
        for (size_t i = 0; i < ps.size(); ++i) { const float d = (ps[i] - x).squaredNorm(); if (d < bd) { bd = d; best = ids[i]; } }
        return best;
    }
};

struct Sums { double se = 0, n = 0; void add(double e) { se += e * e; ++n; } double rms() const { return n > 0 ? std::sqrt(se / n) : 0.0; } };
struct Stat {
    std::vector<double> v; void add(double x) { v.push_back(x); }
    double mean() const { double s = 0; for (double x : v) s += x; return v.empty() ? 0.0 : s / v.size(); }
    double sd() const { if (v.size() < 2) return 0.0; const double m = mean(); double s = 0; for (double x : v) s += (x - m) * (x - m); return std::sqrt(s / (v.size() - 1)); }
};

std::shared_ptr<ogma::ConsensusToken> make_obs(Eigen::VectorXf const& v, uint64_t t) {
    auto c = std::make_shared<ogma::ConsensusToken>();
    c->tick_id = t; c->producer_id = "bench"; c->fused_embedding = v;
    return c;
}

// --epm key=value, passed to both EPMs (true/false, an integer, or a number)
std::vector<std::pair<std::string, std::string>> g_epm_extra;

ogma::ParamMap epm_params(const char* modality, const char* topic, int dim, double min_insertion_error) {
    ogma::ParamMap m{
        {"modality_group", std::string("pcart")}, {"modality_name", std::string(modality)},
        {"encoder_kind", std::string("identity")}, {"input_topic", std::string(topic)},
        {"projection_dim", int64_t{dim}}, {"subtract_descending_prediction", false},
        {"baking_threshold", int64_t{50}}, {"min_insertion_error", min_insertion_error},
    };
    for (auto const& kv : g_epm_extra) {
        if (kv.second == "true" || kv.second == "false") m[kv.first] = kv.second == "true";
        else if (kv.second.find_first_of(".e") == std::string::npos) m[kv.first] = static_cast<int64_t>(std::atoll(kv.second.c_str()));
        else m[kv.first] = std::atof(kv.second.c_str());
    }
    return m;
}

const int KS[3] = {1, 5, 25};
const int N_READERS = 14;
const char* const READER_NAMES[N_READERS] = {"node, constant", "node + linear", "node, came + linear", "path, constant",
                                             "history, constant", "node + linear + offsets", "node + linear + last command",
                                             "node + linear + offsets + last cmd", "one rule, no nodes (bilinear)",
                                             "one rule + node corrections", "one rule + its own prior",
                                             "RAW angle: one rule", "RAW angle: node rules", "RAW angle: node rules + prior"};

struct Result {
    Stat pred[N_READERS][3], nis[N_READERS], rate[N_READERS], rate_up[N_READERS], heads[N_READERS];
    Stat ekf[3], pers[3], lin[3], ekf_rate, diff_rate, ekf_rate_up, diff_rate_up;
    Stat nodes, baked, hnodes, hbaked, switches, bf_nis, bf_head_nis, bf_agree;
    Stat early[N_READERS]; Stat prunes, prunes_earned, prunes_late, births;
    std::vector<std::array<double, 3>> dbg;                // 25-tick |error| of the offsets reader, envelope flag, start angle
    Stat tstart[N_READERS][2]; Stat pred50[N_READERS], t50[N_READERS], ekf50;                             // 5 and 25 ticks when the roll starts from the TRUE angle and change (diagnostic)                                 // one-tick error in the first minute, for the learning curve
};

void run_seed(int seed, double seconds, double grade, double disturbance, double mie, bool realised, int min_n, Result& R) {
    PendulumCartParams p; p.disturbance = disturbance;
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt));
    const int T = static_cast<int>(seconds * hz), g0 = T - static_cast<int>(grade * hz), eval_every = 5;
    const double per = 2.0 * M_PI / p.encoder_counts, dt = p.tick_dt, deg = 180.0 / M_PI;

    // Pass 1: the rig under random commands.  Everything the readers may use (encoder, command) and the grading truth.
    PendulumCartSession ses; ses.configure(p, PendulumCartController::Random, false, static_cast<uint64_t>(seed));
    std::vector<int64_t> enc(T); std::vector<double> us(T), th(T), om(T), acc(T), vel(T), cmd(T);
    std::vector<PendulumCartEkf> snaps; snaps.reserve(T / eval_every + 2);
    for (int t = 0; t < T; ++t) {
        us[t] = ses.tick(); enc[t] = ses.rig().observe().encoder; th[t] = ses.rig().truth().theta; om[t] = ses.rig().truth().omega;
        acc[t] = ses.rig().truth().accel;
        vel[t] = ses.rig().truth().v;
        if (t % eval_every == 0) snaps.push_back(ses.ekf());
    }

    // What the readers take as "the command": the acceleration the drive in fact produced over each tick (the step train
    // its own controller issued), or with --commanded the acceleration that was asked for.  They differ when the drive is
    // at its speed limit or a stop.
    for (int t = 0; t < T; ++t) cmd[t] = realised ? (t > 0 ? (vel[t] - vel[t - 1]) / dt : 0.0) : us[t];

    // Pass 2: the brain's parts, in order, causally.
    ogma::InProcessBus bus;
    ogma::EPM epm; epm.set_id("epm_pole");
    epm.on_setup(&bus, epm_params("pole", "obs.pole", 2, mie));
    ogma::EPM epmh; epmh.set_id("epm_polehist");
    epmh.on_setup(&bus, epm_params("polehist", "obs.polehist", 3, mie));
    ogma::BeliefFilter bf; bf.set_id("bf");
    bf.on_setup(&bus, ogma::ParamMap{{"reality_topic", std::string("reality.pcart.pole")}, {"obs_topic", std::string("obs.raw")},
                                     {"head_update", std::string("own")}});
    Protos protos, hprotos;
    Reader readers[N_READERS];
    const Kind kinds[N_READERS] = {Kind::NodeConst, Kind::NodeLinear, Kind::CameLinear, Kind::PathConst, Kind::HistConst,
                                   Kind::NodeLinear, Kind::NodeLinear, Kind::NodeLinear, Kind::NodeLinear, Kind::NodeLinear,
                                   Kind::NodeLinear, Kind::NodeLinear, Kind::NodeLinear, Kind::NodeLinear};
    for (int r = 0; r < N_READERS; ++r) { readers[r].name = READER_NAMES[r]; readers[r].kind = kinds[r]; }
    readers[5].offsets = true; readers[6].lastcmd = true; readers[7].offsets = true; readers[7].lastcmd = true;
    readers[8].lastcmd = true; readers[9].lastcmd = true;
    readers[10].offsets = true; readers[10].global = true; readers[10].lastcmd = true; readers[10].prior = true;
    readers[8].offsets = true; readers[8].global = true;      // its "offsets" are the raw (sin, cos): one bilinear rule for the whole circle
    readers[9].offsets = true; readers[9].residual = true;    // reader 8's prediction, plus a per-node rule for what it leaves
    for (int r = 11; r < 14; ++r) { readers[r].raw = true; readers[r].offsets = true; readers[r].lastcmd = true; }
    readers[11].global = true; readers[13].prior = true;
    for (int r = 0; r < N_READERS; ++r) readers[r].min_n = min_n;
    // where a reading sits inside a node of the pole EPM
    auto offsets_of = [&](int node, double angle, double& ds, double& dc) {
        const Eigen::VectorXf* q = protos.get(node);
        ds = q ? std::sin(angle) - (*q)(0) : 0.0; dc = q ? std::cos(angle) - (*q)(1) : 0.0;
    };
    // the angle term a raw reader sees: the wrapped angle (one rule), or its distance from the node's own angle (node rules)
    auto raw_of = [&](Reader const& rd, int node, double angle) {
        if (rd.global) return wrap_pi(angle);
        const Eigen::VectorXf* q = protos.get(node);
        return q ? wrap_pi(angle - std::atan2((*q)(0), (*q)(1))) : 0.0;
    };
    Path path; int hist_node = -1;
    std::unordered_map<int, int> wins; int prunes = 0, prunes_earned = 0, prunes_late = 0, births = 0;
    // the last change, scaled for the history EPM by its own running spread (frozen once it has varied: an adaptive
    // normaliser is part of the encoder)
    double d_ss = 0; int d_n = 0; double d_scale = 0.0;
    int64_t switches = 0; int last_winner = -1;
    Sums s_pred[N_READERS][3], s_nis[N_READERS], s_rate[N_READERS], s_rate_up[N_READERS], s_early[N_READERS];
    Sums s_ekf[3], s_pers[3], s_lin[3], s_ekf_rate, s_diff_rate, s_ekf_rate_up, s_diff_rate_up;
    int64_t pending_key[N_READERS]; bool pending = false; Features pend_f[N_READERS]; double pend_pred[N_READERS] = {}, pend_var[N_READERS];
    Sums s_tstart[N_READERS][2]; double pend_base = 0.0;
    Sums s_pred50[N_READERS], s_t50[N_READERS], s_ekf50;

    for (int t = 1; t + 1 < T; ++t) {
        const double theta = M_PI + enc[t] * per, change = (enc[t] - enc[t - 1]) * per;
        // learn from the reading that just arrived
        if (pending) for (int r = 0; r < N_READERS; ++r) {
            const double e = change - pend_pred[r];
            if (t >= g0) { s_pred[r][0].add(e * deg); s_nis[r].add(e / std::sqrt(std::max(pend_var[r], 1e-18))); }
            if (t >= hz && t < 61 * hz) s_early[r].add(e * deg);
            readers[r].learn(pending_key[r], pend_f[r], readers[r].residual ? change - pend_base : change);
        }
        if (d_scale == 0.0) { d_ss += change * change; if (++d_n >= 500) d_scale = 0.7 / std::max(1e-9, std::sqrt(d_ss / d_n)); }

        bus.begin_tick(static_cast<uint64_t>(t));
        Eigen::VectorXf o2(2); o2 << static_cast<float>(std::sin(theta)), static_cast<float>(std::cos(theta));
        Eigen::VectorXf o3(3); o3 << o2(0), o2(1), static_cast<float>(change * d_scale);
        bus.publish("obs.pole", make_obs(o2, static_cast<uint64_t>(t)));
        bus.publish("obs.polehist", make_obs(o3, static_cast<uint64_t>(t)));
        epm.tick(static_cast<uint64_t>(t)); epmh.tick(static_cast<uint64_t>(t));
        auto raw = std::make_shared<ogma::ProprioToken>();
        raw->tick_id = static_cast<uint64_t>(t); raw->producer_id = "bench"; raw->values = o2;
        bus.publish("obs.raw", raw);
        bf.tick(static_cast<uint64_t>(t));
        bus.end_tick();
        auto tok = std::dynamic_pointer_cast<const ogma::RealityToken>(bus.last_value("reality.pcart.pole"));
        auto tokh = std::dynamic_pointer_cast<const ogma::RealityToken>(bus.last_value("reality.pcart.polehist"));
        if (tok) {
            for (int id : tok->pruned_ids) {                       // churn: who is pruned, and had it earned its place
                ++prunes; const int w = wins.count(id) ? wins[id] : 0;
                if (w >= 50) ++prunes_earned;
                if (t >= 60 * hz) ++prunes_late;
                wins.erase(id);
            }
            if (!wins.count(tok->winner_id)) ++births;
            ++wins[tok->winner_id];
        }
        if (tok) { for (int id : tok->pruned_ids) protos.drop(id); if (tok->winner_prototype.size() == 2) protos.set(tok->winner_id, tok->winner_prototype);
                   if (tok->winner_id != last_winner) { ++switches; last_winner = tok->winner_id; } path.step(tok->winner_id); }
        if (tokh) { for (int id : tokh->pruned_ids) hprotos.drop(id); if (tokh->winner_prototype.size() == 3) hprotos.set(tokh->winner_id, tokh->winner_prototype); hist_node = tokh->winner_id; }

        // predict the next reading, given the command about to be held
        const double u_next = cmd[t + 1];
        double ds0, dc0; offsets_of(path.node, theta, ds0, dc0);
        for (int r = 0; r < N_READERS; ++r) {
            pending_key[r] = readers[r].key(path, hist_node, u_next);
            pend_f[r] = Features{change, u_next, ds0, dc0, pending ? pend_pred[r] : change, cmd[t]};   // prior: its own prediction of `change`
            if (readers[r].raw) { pend_f[r].ds = raw_of(readers[r], path.node, theta); pend_f[r].dc = 0.0; }
            else if (readers[r].global) { pend_f[r].ds = std::sin(theta); pend_f[r].dc = std::cos(theta); }
            if (readers[r].residual) {
                pend_f[r].change = 0.0;                                       // the correction starts from nothing, not from "the rate carries on"
                auto it = readers[r].heads.find(pending_key[r]);
                double x[Head::MAXD]; readers[r].fill(x, Features{change, u_next, ds0, dc0, 0.0, cmd[t]});
                pend_f[r] = Features{change, u_next, ds0, dc0, 0.0, cmd[t]};
                const double corr = (it != readers[r].heads.end() && it->second.n >= std::max(8, min_n)) ? it->second.predict(x) : 0.0;
                pend_var[r] = it != readers[r].heads.end() ? it->second.variance(readers[r].g_n > 0 ? readers[r].g_se / readers[r].g_n : 1.0) : 1.0;
                pend_pred[r] = pend_base + corr;
                continue;
            }
            pend_pred[r] = readers[r].predict(pending_key[r], pend_f[r], &pend_var[r]);
            if (r == 8) pend_base = pend_pred[r];
        }
        pending = true;

        if (t < g0) continue;
        const double th_w = wrap_pi(th[t]); const bool up = std::abs(th_w) < 10.0 * M_PI / 180.0 && std::abs(om[t]) < 1.0;
        for (int r = 0; r < N_READERS; ++r) {
            const double rate = (change + pend_pred[r]) / (2.0 * dt);
            s_rate[r].add(rate - om[t]); if (up) s_rate_up[r].add(rate - om[t]);
        }
        s_diff_rate.add(change / dt - om[t]); if (up) s_diff_rate_up.add(change / dt - om[t]);
        if (t % eval_every != 0) continue;
        PendulumCartEkf const& e = snaps[t / eval_every];
        s_ekf_rate.add(e.omega() - om[t]); if (up) s_ekf_rate_up.add(e.omega() - om[t]);
        if (t + 50 < T) s_ekf50.add((e.predict_theta(&us[t + 1], 50) - th[t + 50]) * deg);
        // references on the same ticks
        for (int i = 0; i < 3; ++i) {
            const int k = KS[i]; if (t + k >= T) continue;
            s_ekf[i].add((e.predict_theta(&us[t + 1], k) - th[t + k]) * deg);
            s_pers[i].add((theta - th[t + k]) * deg);
            s_lin[i].add((theta + change * k - th[t + k]) * deg);
        }
        // each reader rolled forward through the vocabulary, 5 and 25 ticks.  Pass 0 starts from what the reader has;
        // pass 1 (diagnostic, linear readers) starts from the TRUE angle and change, to separate the error of the start
        // from the error of the rule.
        for (int r = 0; r < N_READERS; ++r) for (int pass = 0; pass < (readers[r].linear() ? 2 : 1); ++pass) {
            Path pp = path; int hn = hist_node;
            double a = pass == 0 ? theta : th[t], c = pass == 0 ? change : th[t] - th[t - 1];
            double prior = pass == 0 ? pend_f[r].prior : c;
            for (int k = 1; k <= 50 && t + k < T; ++k) {
                const double un = cmd[t + k], up = cmd[t + k - 1];
                double ds, dc; offsets_of(pp.node, a, ds, dc);
                double nc;
                if (readers[r].raw) nc = readers[r].predict(readers[r].key(pp, hn, un), Features{c, un, raw_of(readers[r], pp.node, a), 0.0, prior, up});
                else if (readers[r].global) nc = readers[r].predict(0, Features{c, un, std::sin(a), std::cos(a), prior, up});
                else if (readers[r].residual) {
                    nc = readers[8].predict(0, Features{c, un, std::sin(a), std::cos(a), prior, up});
                    auto it = readers[r].heads.find(readers[r].key(pp, hn, un));
                    if (it != readers[r].heads.end() && it->second.n >= std::max(8, min_n)) { double x[Head::MAXD]; readers[r].fill(x, Features{c, un, ds, dc, 0.0, up}); nc += it->second.predict(x); }
                } else nc = readers[r].predict(readers[r].key(pp, hn, un), Features{c, un, ds, dc, prior, up});
                a += nc; c = nc; prior = nc;
                Sums* out = pass == 0 ? (k == 5 ? &s_pred[r][1] : k == 25 ? &s_pred[r][2] : nullptr)
                                      : (k == 5 ? &s_tstart[r][0] : k == 25 ? &s_tstart[r][1] : nullptr);
                if (out) out->add((a - th[t + k]) * deg);
                if (k == 50) (pass == 0 ? s_pred50[r] : s_t50[r]).add((a - th[t + k]) * deg);
                if (pass == 0 && r == 12 && k == 25) {
                    bool clipped = false, unseen = false;
                    for (int q = 1; q <= 25; ++q) if (std::abs(acc[t + q] - us[t + q]) > 0.05) clipped = true;
                    (void)unseen;
                    R.dbg.push_back({std::abs(a - th[t + k]) * deg, clipped ? 1.0 : 0.0, std::abs(wrap_pi(th[t])) * deg});
                }
                if (k == 50) break;
                Eigen::VectorXf q2(2); q2 << static_cast<float>(std::sin(a)), static_cast<float>(std::cos(a));
                if (readers[r].kind == Kind::HistConst) { Eigen::VectorXf q3(3); q3 << q2(0), q2(1), static_cast<float>(c * d_scale); hn = hprotos.nearest(q3); }
                else pp.step(protos.nearest(q2));
            }
        }
    }
    for (int r = 0; r < N_READERS; ++r) {
        for (int i = 0; i < 3; ++i) R.pred[r][i].add(s_pred[r][i].rms());
        R.nis[r].add(s_nis[r].n > 0 ? s_nis[r].se / s_nis[r].n : 0.0);
        R.rate[r].add(s_rate[r].rms()); R.rate_up[r].add(s_rate_up[r].rms()); R.heads[r].add(static_cast<double>(readers[r].heads.size()));
        R.early[r].add(s_early[r].rms());
        R.tstart[r][0].add(s_tstart[r][0].rms()); R.tstart[r][1].add(s_tstart[r][1].rms());
        R.pred50[r].add(s_pred50[r].rms()); R.t50[r].add(s_t50[r].rms());
    }
    for (int i = 0; i < 3; ++i) { R.ekf[i].add(s_ekf[i].rms()); R.pers[i].add(s_pers[i].rms()); R.lin[i].add(s_lin[i].rms()); }
    R.ekf50.add(s_ekf50.rms());
    R.ekf_rate.add(s_ekf_rate.rms()); R.diff_rate.add(s_diff_rate.rms()); R.ekf_rate_up.add(s_ekf_rate_up.rms()); R.diff_rate_up.add(s_diff_rate_up.rms());
    R.prunes.add(prunes); R.prunes_earned.add(prunes_earned); R.prunes_late.add(prunes_late); R.births.add(births);
    R.nodes.add(epm.node_count()); R.baked.add(epm.baked_count()); R.hnodes.add(epmh.node_count()); R.hbaked.add(epmh.baked_count());
    R.switches.add(switches / seconds);
    R.bf_nis.add(bf.nis_mean()); R.bf_head_nis.add(bf.head_nis_mean());
    auto d = bf.diag_snapshot();
    R.bf_agree.add(d.contains("agree_with_epm") ? d["agree_with_epm"].get<double>() : -1.0);
}

}  // namespace

int main(int argc, char** argv) {
    int seeds = 20; double seconds = 600, grade = 120, disturbance = 0.0, mie = 0.02; bool realised = true; int min_n = 0;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto val = [&]() -> const char* { if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); } return argv[++i]; };
        if      (a == "--seeds") seeds = std::atoi(val());
        else if (a == "--seconds") seconds = std::atof(val());
        else if (a == "--grade") grade = std::atof(val());
        else if (a == "--disturbance") disturbance = std::atof(val());
        else if (a == "--min_insertion_error") mie = std::atof(val());
        else if (a == "--commanded") realised = false;
        else if (a == "--epm") { std::string kv = val(); auto q = kv.find('='); if (q != std::string::npos) g_epm_extra.emplace_back(kv.substr(0, q), kv.substr(q + 1)); }
        else if (a == "--min_n") min_n = std::atoi(val());
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    Result R;
    for (int s = 0; s < seeds; ++s) run_seed(s, seconds, grade, disturbance, mie, realised, min_n, R);
    std::printf("P2  %d seeds x %.0f s of random commands at 50 Hz, disturbance %.2f; graded on the last %.0f s\n", seeds, seconds, disturbance, grade);
    std::printf("  the readers' command input: %s; heads younger than %d readings are not used in a roll\n", realised ? "the acceleration the drive produced" : "the acceleration asked for", min_n);
    std::printf("  seeds: jostle 500+s, commands 700+s, disturbance 1100+s, s = 0..%d\n", seeds - 1);
    std::printf("\nVOCABULARY (the EPM, min_insertion_error %.3f)\n", mie);
    std::printf("  pole angle EPM          nodes %.1f +- %.1f   baked %.1f   winner changes %.1f per s\n", R.nodes.mean(), R.nodes.sd(), R.baked.mean(), R.switches.mean());
    std::printf("  angle + last change EPM nodes %.1f +- %.1f   baked %.1f\n", R.hnodes.mean(), R.hnodes.sd(), R.hbaked.mean());
    std::printf("  pole angle EPM churn    nodes ever born %.1f   pruned %.1f   of which had won 50+ ticks %.1f   pruned after the first minute %.1f\n", R.births.mean(), R.prunes.mean(), R.prunes_earned.mean(), R.prunes_late.mean());
    std::printf("  belief filter over the pole EPM: NIS %.3f   its heads alone %.3f   MAP agrees with the winner %.3f\n", R.bf_nis.mean(), R.bf_head_nis.mean(), R.bf_agree.mean());
    std::printf("\nPREDICTION of the angle, RMS degrees                 1 tick      5 ticks     25 ticks      NIS   heads   1 tick, first minute\n");
    std::printf("  %-34s %14.4f %12.3f %12.2f\n", "true-model filter (floor)", R.ekf[0].mean(), R.ekf[1].mean(), R.ekf[2].mean());
    for (int r = 0; r < N_READERS; ++r) {
        std::printf("  %-34s %8.4f+-%.4f %6.3f+-%.3f %7.2f+-%.2f %8.2f %7.0f %10.4f\n", READER_NAMES[r], R.pred[r][0].mean(), R.pred[r][0].sd(),
                    R.pred[r][1].mean(), R.pred[r][1].sd(), R.pred[r][2].mean(), R.pred[r][2].sd(), R.nis[r].mean(), R.heads[r].mean(), R.early[r].mean());
    }
    std::printf("  %-34s %14.4f %12.3f %12.2f\n", "constant rate from two readings", R.lin[0].mean(), R.lin[1].mean(), R.lin[2].mean());
    std::printf("  %-34s %14.4f %12.3f %12.2f\n", "persistence", R.pers[0].mean(), R.pers[1].mean(), R.pers[2].mean());
    std::printf("\nLONG HORIZON, RMS degrees.  'true start' is a diagnostic: the same roll started from the TRUE angle and change\n");
    std::printf("  %-34s %10s %11s %10s %11s %16s %11s\n", "", "5 ticks", "true start", "25 ticks", "true start", "50 ticks (1 s)", "true start");
    std::printf("  %-34s %10.3f %11s %10.2f %11s %16.2f\n", "true-model filter (floor)", R.ekf[1].mean(), "", R.ekf[2].mean(), "", R.ekf50.mean());
    for (int r = 0; r < N_READERS; ++r) if (R.tstart[r][1].mean() > 0)
        std::printf("  %-34s %10.3f %11.3f %10.2f %11.2f %9.1f+-%5.1f %11.2f\n", READER_NAMES[r], R.pred[r][1].mean(), R.tstart[r][0].mean(),
                    R.pred[r][2].mean(), R.tstart[r][1].mean(), R.pred50[r].mean(), R.pred50[r].sd(), R.t50[r].mean());
    {
        std::vector<double> all, clip, clean; double near_up = 0, n_up = 0, far = 0, n_far = 0;
        for (auto const& d : R.dbg) { all.push_back(d[0]); (d[1] > 0 ? clip : clean).push_back(d[0]);
            if (d[2] < 45) { near_up += d[0] * d[0]; ++n_up; } else if (d[2] > 135) { far += d[0] * d[0]; ++n_far; } }
        auto pct = [](std::vector<double> v, double q) { if (v.empty()) return 0.0; std::sort(v.begin(), v.end()); return v[static_cast<size_t>(q * (v.size() - 1))]; };
        auto rms = [](std::vector<double> const& v) { double s2 = 0; for (double x : v) s2 += x * x; return v.empty() ? 0.0 : std::sqrt(s2 / v.size()); };
        std::printf("\n25-TICK ERROR OF 'RAW angle: node rules', by roll (degrees): median %.2f, 90th %.2f, 99th %.2f, max %.1f\n", pct(all, 0.5), pct(all, 0.9), pct(all, 0.99), pct(all, 1.0));
        std::printf("  rolls in which the drive's envelope changed a command: %zu of %zu;  RMS with %.2f, without %.2f\n", clip.size(), all.size(), rms(clip), rms(clean));
        std::printf("  RMS starting within 45 deg of upright %.2f; starting within 45 deg of hanging %.2f\n", std::sqrt(near_up / std::max(1.0, n_up)), std::sqrt(far / std::max(1.0, n_far)));
    }
    std::printf("\nINFERRED RATE, RMS rad/s                       all ticks      upright (within 10 deg, below 1 rad/s)\n");
    std::printf("  %-34s %12.4f %12.4f\n", "true-model filter (floor)", R.ekf_rate.mean(), R.ekf_rate_up.mean());
    for (int r = 0; r < N_READERS; ++r) {
        std::printf("  %-34s %7.4f+-%.4f %12.4f\n", READER_NAMES[r], R.rate[r].mean(), R.rate[r].sd(), R.rate_up[r].mean());
    }
    std::printf("  %-34s %12.4f %12.4f\n", "differencing two readings", R.diff_rate.mean(), R.diff_rate_up.mean());
    return 0;
}
