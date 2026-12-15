// =============================================================================
// pendulum_cart_p7  --  stage P7, the instrument: a second EPM over the first level's own outputs
// =============================================================================
//
// docs/plans-and-designs/pendulum_cart_bench_plan.md §11.17.  The stage P6 brain runs unchanged (fixed look-ahead).  On
// one bus beside it, as in configs/pendulum_cart_p7.json: sense, epm_pole, bf_pole, meta (the fused vector), epm_meta
// (the second EPM) and reach_by_node.  The bench asks three things of the second EPM:
//   1. do its nodes separate situations whose forecast error differs (held-out, against the pole EPM's nodes and
//      against the near-upright / elsewhere split the pooled reach already had)
//   2. which signal marks the ticks after a tap (the bench knows when it tapped; the brain does not)
//   3. do the nodes that a tap lands on survive
//
//   pendulum_cart_p7 [--seeds 20] [--tap 10] [--length1 0] [--relearn 0] [--mie 0.3] [--weight 0.5] [--verbose]
// One process per seed (the brain registry is one per process).
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <sys/wait.h>
#include <unistd.h>

#include "ogma/InProcessBus.hpp"
#include "ogma/Topics.hpp"
#include "ogma/modules/BeliefFilter.hpp"
#include "ogma/modules/EPM.hpp"
#include "ogma/modules/PendulumCartModules.hpp"

using namespace ogma;
using namespace ogma::body;

namespace {
const double kDeg = 180.0 / M_PI;
struct Args { int seeds = 20, tap = 10; double length1 = 0, relearn = 0, mie = 0.3, weight = 0.5; bool verbose = false; int seconds = 240; };

enum { R_NODES, R_BAKED, R_POLE_NODES, R_BAND, K_MIN, K_MED, K_MAX, K_NODES, K_SHARE_LO, K_SHARE_HI,
       KP_ALL, KP_TRUTH, KP_SELF, KM_ALL, KM_TRUTH, KM_SELF, DROPPED, REL_META, REL_POLE, REL_NEAR, SPREAD_META, SPREAD_POLE,
       D_RULE, D_EPM, D_BF, D_META_TLE, D_NOVEL, D_NOVEL_BASE, KN_NODES, KN_VISITS, KN_ALIVE, KN_BAKED, TAPS, FILED_OK, MOD_ALL, MOD_QUIET, R_N };

ParamMap epm_params(const char* name, const char* topic, int dim, double mie) {
    return ParamMap{{"modality_group", std::string("pcart")}, {"modality_name", std::string(name)}, {"encoder_kind", std::string("identity")},
                    {"input_topic", std::string(topic)}, {"projection_dim", int64_t{dim}}, {"subtract_descending_prediction", false},
                    {"baking_threshold", int64_t{50}}, {"min_insertion_error", mie}, {"health_death_spares_baked", true}};
}
struct Win { int t0; float e[65]; };
const double kLevel = 17.0;

// The look-ahead a set of windows gives: first k where their rms error reaches the level (0 = fewer than `least`).
int lookahead(std::vector<Win> const& w, std::vector<int> const& idx, int least = 50) {
    if (static_cast<int>(idx.size()) < least) return 0;
    for (int k = 1; k < 64; ++k) { double q = 0; for (int i : idx) q += double(w[i].e[k]) * w[i].e[k]; if (q / idx.size() >= kLevel * kLevel) return k; }
    return 64;
}
double log_ms32(std::vector<Win> const& w, std::vector<int> const& idx) { double q = 0; for (int i : idx) q += double(w[i].e[32]) * w[i].e[32]; return std::log(q / std::max<size_t>(1, idx.size()) + 1e-6); }
// Is a label's error a stable property of the label?  Per label, log mean-square error at 32 ticks from the even 10 s
// blocks against the same from the odd blocks; the correlation across labels with 30 windows or more in each half.
// `spread` gets the ratio of the 90th to the 10th percentile of the labels' rms error.
double reliability(std::vector<Win> const& w, std::vector<int> const& label, std::vector<char> const& use, double* spread) {
    std::map<int, std::vector<int>> g[2];
    for (size_t i = 0; i < w.size(); ++i) if (use[i]) g[(w[i].t0 / 500) % 2][label[w[i].t0]].push_back(static_cast<int>(i));
    std::vector<double> x, y, both;
    for (auto const& kv : g[0]) { auto it = g[1].find(kv.first); if (it == g[1].end() || kv.second.size() < 30 || it->second.size() < 30) continue;
        x.push_back(log_ms32(w, kv.second)); y.push_back(log_ms32(w, it->second)); both.push_back(0.5 * (x.back() + y.back())); }
    if (spread) { *spread = 1; if (both.size() >= 3) { std::sort(both.begin(), both.end()); *spread = std::exp(0.5 * (both[static_cast<size_t>(0.9 * (both.size() - 1))] - both[static_cast<size_t>(0.1 * (both.size() - 1))])); } }
    if (x.size() < 3) return 0;
    double mx = 0, my = 0; for (size_t i = 0; i < x.size(); ++i) { mx += x[i]; my += y[i]; } mx /= x.size(); my /= x.size();
    double sxy = 0, sxx = 0, syy = 0; for (size_t i = 0; i < x.size(); ++i) { sxy += (x[i] - mx) * (y[i] - my); sxx += (x[i] - mx) * (x[i] - mx); syy += (y[i] - my) * (y[i] - my); }
    return sxx > 0 && syy > 0 ? sxy / std::sqrt(sxx * syy) : 0.0;
}

void run(int seed, Args const& a, double* R) {
    for (int i = 0; i < R_N; ++i) R[i] = 0;
    PendulumCartParams p; p.disturbance = 0.3;
    PendulumCartBrainOptions o; o.rate_up_only = true; o.horizon = 32; o.missing = 2; o.relearn = a.relearn; o.reach = 64;
    InProcessBus bus;
    PendulumCartSense sense; sense.set_id("sense"); sense.on_setup(&bus, {});
    EPM epm; epm.set_id("epm_pole"); epm.on_setup(&bus, epm_params("pole", "obs.pcart.pole", 2, 0.02));
    BeliefFilter bf; bf.set_id("bf_pole");
    bf.on_setup(&bus, ParamMap{{"reality_topic", std::string("reality.pcart.pole")}, {"obs_topic", std::string("obs.pcart.pole_raw")}, {"head_update", std::string("own")}});
    PendulumCartBrainModule bm; bm.set_id("brain"); bm.on_setup(&bus, {});
    PendulumCartMeta meta; meta.set_id("meta"); meta.on_setup(&bus, ParamMap{{"weight", a.weight}});
    EPM epm2; epm2.set_id("epm_meta"); epm2.on_setup(&bus, epm_params("meta", "obs.pcart.meta", PendulumCartMeta::kDim, a.mie));
    PendulumCartReachByNode rbn; rbn.set_id("reach_by_node"); rbn.on_setup(&bus, {});
    int pole_w = -1, meta_w = -1; double meta_tle = 0; bool meta_novel = false;
    std::set<int> meta_pruned, meta_baked;
    bus.subscribe("reality.pcart.pole", SubscriptionKind::Direct, [&](std::string_view, MessagePtr m) { if (auto t = std::dynamic_pointer_cast<const RealityToken>(m)) pole_w = t->winner_id; });
    bus.subscribe("reality.pcart.meta", SubscriptionKind::Direct, [&](std::string_view, MessagePtr m) {
        if (auto t = std::dynamic_pointer_cast<const RealityToken>(m)) { meta_w = t->winner_id; meta_tle = t->tle; meta_novel = t->is_novel; if (t->just_baked) meta_baked.insert(t->winner_id); for (int id : t->pruned_ids) meta_pruned.insert(id); } });

    PendulumCartBrainSession s; s.use_brain(pendulum_cart_brain_registry().at("brain")); s.configure(p, seed, o);
    const int B = 3050, T = B + 50 * a.seconds, H = 64;
    s.begin(3000, false, PendulumCartDriver::Brain);
    std::vector<int> lab_pole(T, -1), lab_meta(T, -1), lab_near(T, 0); std::vector<char> tapped(T, 0), novel(T, 0), spike(T, 0);
    std::vector<double> sig[4]; for (auto& v : sig) v.assign(T, 0.0);
    std::vector<double> absang(T, 0), absrate(T, 0);
    std::vector<Win> wins; int64_t seen = 0; int in_band = 0, acted = 0; std::vector<int> taps;
    const PendulumCartBrain& br = s.brain();
    for (int t = 0; t < T; ++t) {
        const int act = t - B;
        if (act == 50 * 60 && a.length1 > 0) s.set_pole_length(a.length1);
        if (a.tap > 0 && act > 0 && act % (50 * a.tap) == 0) { s.tap((act / (50 * a.tap)) % 2 ? 3.0 : -3.0); taps.push_back(t); }
        const double sent = s.tick();
        const PendulumCartObservation ob = s.session().rig().observe();
        auto pr = std::make_shared<ProprioToken>(); pr->tick_id = t; pr->producer_id = "bench"; pr->sensor = "pcart";
        Eigen::VectorXf v(5); v << float(ob.steps), float(s.encoder_seen()), float(ob.switch_low), float(ob.switch_high), float(sent); pr->values = v;
        bus.publish("reality.proprio.pcart", pr);
        sense.tick(t); epm.tick(t); bf.tick(t); meta.tick(t); epm2.tick(t); rbn.tick(t);
        lab_pole[t] = pole_w; lab_meta[t] = meta_w; novel[t] = meta_novel;
        const double th = std::remainder(s.session().rig().truth().theta, 2.0 * M_PI);
        lab_near[t] = std::abs(th) < 10.0 / kDeg ? 1 : 0; absang[t] = std::abs(th) * kDeg; absrate[t] = std::abs(br.rate());
        spike[t] = meta.scaled(3) >= 0.999 * a.weight * 4.0;      // the rule's surprise at its clip: 4 of its own spreads
        sig[0][t] = meta.raw(3); sig[1][t] = meta.raw(4); sig[2][t] = meta.raw(5); sig[3][t] = meta_tle;
        if (act >= 0) { ++acted; in_band += lab_near[t]; }
        if (br.reach_seen() != seen) { seen = br.reach_seen(); if (t - H >= B) { Win w; w.t0 = t - H; w.e[0] = 0; for (int k = 1; k <= H; ++k) w.e[k] = float(br.reach_last(k) * kDeg); wins.push_back(w); } }
    }
    for (int t : taps) for (int d = 0; d <= 2 && t + d < T; ++d) tapped[t + d] = 1;
    R[R_NODES] = epm2.node_count(); R[R_BAKED] = epm2.baked_count(); R[R_POLE_NODES] = epm.node_count(); R[R_BAND] = 100.0 * in_band / std::max(1, acted); R[TAPS] = taps.size();
    R[FILED_OK] = std::llabs(rbn.filed() - seen) <= 2 * H ? 1 : 0;

    R[MOD_ALL] = rbn.lookahead_of(rbn.pooled(), false); R[MOD_QUIET] = rbn.lookahead_of(rbn.pooled(), true);
    // 1. situations.  A window is `clean` by the bench's truth (no tap in it) or `quiet` by the brain's own signal (the
    //    rule's surprise never at its clip in it).
    const size_t W = wins.size();
    std::vector<char> all(W, 1), clean(W, 1), quiet(W, 1);
    for (size_t i = 0; i < W; ++i) { for (int t : taps) if (t >= wins[i].t0 && t <= wins[i].t0 + H) { clean[i] = 0; break; }
                                     for (int d = 1; d <= H; ++d) if (spike[wins[i].t0 + d]) { quiet[i] = 0; break; } }
    auto pick = [&](std::vector<char> const& use, int node) { std::vector<int> v; for (size_t i = 0; i < W; ++i) if (use[i] && (node < 0 || lab_meta[wins[i].t0] == node)) v.push_back(static_cast<int>(i)); return v; };
    int main_node = -1; { std::map<int, int> c; for (size_t i = 0; i < W; ++i) ++c[lab_meta[wins[i].t0]]; int best = 0; for (auto const& kv : c) if (kv.second > best) { best = kv.second; main_node = kv.first; } }
    R[KP_ALL] = lookahead(wins, pick(all, -1)); R[KP_TRUTH] = lookahead(wins, pick(clean, -1)); R[KP_SELF] = lookahead(wins, pick(quiet, -1));
    R[KM_ALL] = lookahead(wins, pick(all, main_node)); R[KM_TRUTH] = lookahead(wins, pick(clean, main_node)); R[KM_SELF] = lookahead(wins, pick(quiet, main_node));
    { int q = 0; for (size_t i = 0; i < W; ++i) q += !quiet[i]; R[DROPPED] = W ? 100.0 * q / W : 0; }
    std::map<int, std::vector<int>> by; for (size_t i = 0; i < W; ++i) if (quiet[i]) by[lab_meta[wins[i].t0]].push_back(static_cast<int>(i));
    std::map<int, int> node_k; std::vector<int> ks; double lo = 0, hi = 0, tot = 0;
    for (auto const& kv : by) { const int k = lookahead(wins, kv.second); node_k[kv.first] = k; if (k > 0) { ks.push_back(k); tot += kv.second.size(); if (k <= 26) lo += kv.second.size(); if (k >= 38) hi += kv.second.size(); } }
    std::sort(ks.begin(), ks.end());
    if (!ks.empty()) { R[K_MIN] = ks.front(); R[K_MED] = ks[ks.size() / 2]; R[K_MAX] = ks.back(); R[K_NODES] = ks.size(); R[K_SHARE_LO] = 100.0 * lo / tot; R[K_SHARE_HI] = 100.0 * hi / tot; }
    R[REL_META] = reliability(wins, lab_meta, quiet, &R[SPREAD_META]); R[REL_POLE] = reliability(wins, lab_pole, quiet, &R[SPREAD_POLE]); R[REL_NEAR] = 0;

    // 2. which signal marks a tap: the largest value in the three ticks from the tap, against the same statistic at
    //    every place at least 10 ticks from a tap, at one false alarm in a hundred
    std::vector<char> far(T, 1); for (int t : taps) for (int d = -10; d <= 12; ++d) if (t + d >= 0 && t + d < T) far[t + d] = 0;
    for (int j = 0; j < 4; ++j) {
        std::vector<double> null; for (int t = B; t + 2 < T; ++t) if (far[t] && far[t + 2]) null.push_back(std::max({sig[j][t], sig[j][t + 1], sig[j][t + 2]}));
        if (null.empty() || taps.empty()) continue;
        std::sort(null.begin(), null.end()); const double thr = null[static_cast<size_t>(0.99 * (null.size() - 1))]; int hit = 0;
        for (int t : taps) if (t + 2 < T && std::max({sig[j][t], sig[j][t + 1], sig[j][t + 2]}) > thr) ++hit;
        R[D_RULE + j] = 100.0 * hit / taps.size();
    }
    { int far_n = 0, far_nov = 0, hit = 0;
      for (int t = B; t < T; ++t) if (far[t]) { ++far_n; far_nov += novel[t]; }
      for (int t : taps) if (t + 2 < T && (novel[t] || novel[t + 1] || novel[t + 2])) ++hit;
      R[D_NOVEL] = taps.empty() ? 0 : 100.0 * hit / taps.size(); R[D_NOVEL_BASE] = far_n ? 100.0 * (1.0 - std::pow(1.0 - double(far_nov) / far_n, 3.0)) : 0; }

    // 3. the node that wins on the tick where a tap shows (the rule's largest surprise in the three ticks from the tap)
    std::map<int, std::pair<int, int>> visits;
    for (int t = B; t < T; ++t) if (lab_meta[t] >= 0) { auto& q = visits[lab_meta[t]]; ++q.first; q.second += tapped[t]; }
    std::set<int> knock; double vis = 0;
    for (int t : taps) { if (t + 2 >= T) continue; int pk = t; for (int d = 1; d <= 2; ++d) if (sig[0][t + d] > sig[0][pk]) pk = t + d; if (lab_meta[pk] >= 0) knock.insert(lab_meta[pk]); }
    int alive = 0, baked = 0; for (int id : knock) { alive += !meta_pruned.count(id); baked += meta_baked.count(id) > 0; vis += visits[id].first; }
    R[KN_NODES] = knock.size(); R[KN_VISITS] = knock.empty() ? 0 : vis / knock.size();
    R[KN_ALIVE] = knock.empty() ? 0 : 100.0 * alive / knock.size(); R[KN_BAKED] = knock.empty() ? 0 : 100.0 * baked / knock.size();

    if (a.verbose) {
        std::printf("seed %d: epm_meta nodes %d (baked %d), epm_pole nodes %d; windows %zu; the 14 nodes with most windows\n", seed, epm2.node_count(), epm2.baked_count(), epm.node_count(), wins.size());
        std::printf("  node  windows  look-ahead (all, quiet)  mean |angle|  mean |rate|  rule surprise  share of its ticks after a tap\n");
        std::map<int, std::array<double, 4>> m;
        for (int t = B; t < T; ++t) if (lab_meta[t] >= 0) { auto& q = m[lab_meta[t]]; q[0] += 1; q[1] += absang[t]; q[2] += absrate[t]; q[3] += sig[0][t]; }
        std::vector<std::pair<int64_t, int>> order; for (auto const& kv : rbn.stats()) order.push_back({-kv.second.n, kv.first});
        std::sort(order.begin(), order.end());
        for (size_t i = 0; i < order.size() && i < 14; ++i) { const int id = order[i].second; auto const& st = rbn.stats().at(id); auto q = m[id]; auto vz = visits[id];
            std::printf("  %4d  %7lld  %10d %10d  %12.1f  %11.2f  %13.2f  %6.1f %%\n", id, (long long)st.n, rbn.lookahead_of(st, false), node_k[id], q[0] ? q[1] / q[0] : 0, q[0] ? q[2] / q[0] : 0, q[0] ? q[3] / q[0] : 0, vz.first ? 100.0 * vz.second / vz.first : 0); }
    }
}
}  // namespace

int main(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        auto is = [&](const char* k) { return !std::strcmp(argv[i], k); };
        if (is("--seeds") && i + 1 < argc) a.seeds = std::atoi(argv[++i]);
        else if (is("--tap") && i + 1 < argc) a.tap = std::atoi(argv[++i]);
        else if (is("--length1") && i + 1 < argc) a.length1 = std::atof(argv[++i]);
        else if (is("--relearn") && i + 1 < argc) a.relearn = std::atof(argv[++i]);
        else if (is("--mie") && i + 1 < argc) a.mie = std::atof(argv[++i]);
        else if (is("--weight") && i + 1 < argc) a.weight = std::atof(argv[++i]);
        else if (is("--seconds") && i + 1 < argc) a.seconds = std::atoi(argv[++i]);
        else if (is("--verbose")) a.verbose = true;
        else { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2; }
    }
    std::vector<std::array<double, R_N>> res(a.seeds); std::vector<int> fd(a.seeds); std::vector<pid_t> pid(a.seeds);
    for (int s = 0; s < a.seeds; ++s) {
        int pp[2]; if (pipe(pp)) return 1;
        std::fflush(stdout);
        pid[s] = fork();
        if (pid[s] == 0) { close(pp[0]); double R[R_N]; Args b = a; b.verbose = a.verbose && s == 0; run(s, b, R); std::fflush(stdout); ssize_t w = write(pp[1], R, sizeof R); _exit(w == sizeof R ? 0 : 1); }
        close(pp[1]); fd[s] = pp[0];
    }
    int ok = 0; double m[R_N] = {0};
    for (int s = 0; s < a.seeds; ++s) { double R[R_N]; if (read(fd[s], R, sizeof R) == sizeof R) { ++ok; for (int i = 0; i < R_N; ++i) m[i] += R[i]; } close(fd[s]); int st; waitpid(pid[s], &st, 0); }
    if (!ok) { std::printf("no run finished\n"); return 1; }
    for (double& x : m) x /= ok;
    std::printf("\nstage P7 instrument: %d of %d seeds, 60 s random then %d s acting, tap every %d s, length1 %.2f, relearn %.2f, epm_meta min_insertion_error %.2f, weight %.2f\n",
                ok, a.seeds, a.seconds, a.tap, a.length1, a.relearn, a.mie, a.weight);
    std::printf("  the run: within 10 deg %.1f %%; taps %.0f; the reader filed every window in %.0f %% of seeds\n", m[R_BAND], m[TAPS], 100.0 * m[FILED_OK]);
    std::printf("  vocabulary: epm_meta %.0f nodes (%.0f baked); epm_pole %.0f nodes\n", m[R_NODES], m[R_BAKED], m[R_POLE_NODES]);
    std::printf("  1. the look-ahead a set of windows gives at %.0f deg (all windows / no tap by the bench's truth / no spike of the rule's own surprise; %.0f %% of windows hold a spike)\n", kLevel, m[DROPPED]);
    std::printf("       every window pooled:              %4.1f / %4.1f / %4.1f\n", m[KP_ALL], m[KP_TRUTH], m[KP_SELF]);
    std::printf("       the reach_by_node module's own pooled figure (it also counts the random phase): %4.1f all, %4.1f spike-free\n", m[MOD_ALL], m[MOD_QUIET]);
    std::printf("       the node with most windows:       %4.1f / %4.1f / %4.1f\n", m[KM_ALL], m[KM_TRUTH], m[KM_SELF]);
    std::printf("     by node, spike-free windows (%.0f nodes with 50 or more): least %.1f, median %.1f, most %.1f; windows on nodes at 26 ticks or under %.0f %%, at 38 or over %.0f %%\n",
                m[K_NODES], m[K_MIN], m[K_MED], m[K_MAX], m[K_SHARE_LO], m[K_SHARE_HI]);
    std::printf("     is a node's error its own?  correlation of a node's error at 32 ticks between alternate 10 s blocks: epm_meta %.2f (nodes differ %.1fx, 10th to 90th percentile)   epm_pole %.2f (%.1fx)\n",
                m[REL_META], m[SPREAD_META], m[REL_POLE], m[SPREAD_POLE]);
    std::printf("  2. taps marked at one false alarm in a hundred: rule surprise %.0f %%   EPM surprise %.0f %%   belief surprise %.0f %%   epm_meta TLE %.0f %%\n", m[D_RULE], m[D_EPM], m[D_BF], m[D_META_TLE]);
    std::printf("     epm_meta says novel within 3 ticks of a tap: %.0f %% (any 3 ticks away from a tap: %.0f %%)\n", m[D_NOVEL], m[D_NOVEL_BASE]);
    std::printf("  3. nodes that win where a tap shows: %.1f distinct a run for %.0f taps; visits each %.0f; alive at the end %.0f %%, baked %.0f %%\n", m[KN_NODES], m[TAPS], m[KN_VISITS], m[KN_ALIVE], m[KN_BAKED]);
    return 0;
}
