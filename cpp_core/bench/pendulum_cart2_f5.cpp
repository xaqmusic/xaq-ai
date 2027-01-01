// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart with two links, stages F5 to F7 (plan §14.9): the two loops of stage F3 on the two-link rig.
//
// The holder is a saved phase 2 brain (--resume DIR, brain_<seed>.bin, the flags of `best20`).  The life: 60 s of
// random commands from hanging (the holder muted; the planner's and the outlook's spreads are read here), then the
// links hang and the cycle starts.  A held stretch (from a placing or a catch) runs until a link passes 45 degrees or,
// with --knock S, until it is S seconds old, when a hand lets the links hang.  Then the links swing until the brain
// has read both upright and slow for --catch seconds (a catch, no hand) or --wait seconds have passed (the hand places
// them: the late hand of §13.9, a scaffold).  --hand_until T: after T seconds the hand no longer places.
// --kick W: the knock is a push of W rad/s on both links (the sign drawn) every S seconds of a held stretch, in place
// of the hang, so the swing starts from a fall.  --shadow T: for the first T seconds the holder keeps the cart whatever
// the arbiter says, so the two records are not empty when it starts to be obeyed.  --near 1: the planner grades a
// rolled state by nearness to every situation's worth (PendulumCartPlanner::set_near).  --gentle 1: no random commands
// at the start (the holder alone lives the cycle for --warm seconds and the spreads are read there), and the planner
// draws its tracks at the size of the holder's own commands while it holds (PendulumCartPlanner::set_scale).
// While the links swing the holder acts by its look-ahead alone and learns nothing (§13.9's protection, an instrument).
//
//   --arb 0  the holder has the cart throughout; the planner watches and plans (stage F5)
//   --arb 1  the arbiter of stage F3, by the two bids (stage F6)
//   --arb 2  the planner has the cart whenever the links swing (a control)
//
//   pendulum_cart2_f5 --resume DIR [--seeds 20] [--seconds 1800] [--warm 60] [--knock 5] [--wait 20] [--catch 0.5]
//                     [--hand_until -1] [--kick 0] [--near 0|1] [--track 20] [--rest 0|1] [--gentle 0|1] [--shadow 300] [--arb 0|1|2] [--tie 0|1] [--accrue 0|1] [--tracks 16] [--roll 5]
//                     [--mie 0.1] [--plan_mie 0.1] [--within 100] [--disturbance 0.3] [--world_seed 7000] [--jobs 16] [--per-seed]

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ogma/body/PendulumCart2Brain.hpp"
#include "ogma/body/PendulumCartOutlook.hpp"
#include "ogma/body/PendulumCartPlanner.hpp"

using namespace ogma::body;

namespace {
using Outlook2 = PendulumCartOutlookT<8>;
using Planner2 = PendulumCartPlannerT<8, 2>;

struct Cfg { std::string resume; int seeds = 20, jobs = 16, arb = 0, tracks = 16, roll = 5, within = 100, world = 7000; bool tie = false, accrue = false, per_seed = false, near = false, rest = false, gentle = false; int track = 20;
             double seconds = 1800, warm = 60, knock = 5, wait = 20, catch_s = 0.5, hand_until = -1, mie = 0.1, plan_mie = 0.1, disturbance = 0.3, kick = 0, shadow = 300, bar = -1; int guard = 0;
             bool search = false; int s_hold = 0, s_model = 0, s_grade = 0, s_step = 0, s_cands = 48; double s_thr = 50, s_lead = 0, s_lock = 0; bool s_support = false, s_probe = false, s_disc = false, dense = false;
             bool release = false, freeze = false; double success = 3, limit = 8, step = 1.1, level0 = 2; double r_move = 0; int r_watch = 3; std::string save; bool r_probe = false; int encoder = 0; bool r_fair = false; double s_tight = 1; bool s_wake = false; };

struct Out {
    double up = 0, wall = 0, rule_err = 0; int nodes_plan = 0, nodes_out = 0;
    double swing_ticks = 0, swing_planner = 0, held_ticks = 0, held_planner = 0, hand_overs = 0, minutes = 0;
    // by third of the life: placed starts and how many reached the knock; catch starts and how many reached it; swings and catches
    int placed[3] = {}, placed_ok[3] = {}, caught[3] = {}, caught_ok[3] = {}, swings[3] = {}, catches[3] = {}, ret05[3] = {}, ret1[3] = {};
    std::vector<double> to_catch, caught_len; double longest_ret = 0;
    int wakes = 0; double rp_n[2] = {}, rp_peak[2] = {}, rp_mean[2] = {}, rp_first[2] = {};   // --r_probe: releases lost / recovered; the largest and the mean command of the first half second as a share of the motor's limit; the first command sent
    int rel[3] = {}, rel_ok[3] = {}, rel_far_ok[3] = {}; std::vector<double> lvl[3]; double widest[3] = {};   // releases (§14.10), by third: made, recovered, recovered after a link passed 45 degrees; the level at each; the widest recovered
    double pr_n[3][3] = {}, pr_e[3][3] = {}, pr_s[3][3] = {}; double lk_n[12] = {}, lk_ok[12] = {};   // §14.12: the rules' error at a hand-over by blocks and fits; hand-overs kept by cost-to-go
    int met = 0, kept = 0;                                                  // held stretches that met the first push, and those still held 1.5 s after it
    int arr[3] = {}, arr_slow[3] = {}; std::vector<double> arr_speed[3];   // arrivals, those with both links under 2 rad/s, and the faster link's rate at each
    Outlook2::Score hold; Planner2::Roll roll[2][Planner2::kHorizons];
    double bn = 0, sb = 0, sy = 0, sbb = 0, syy = 0, sby = 0;
};

Out run(Cfg const& c, int seed) {
    const auto t_start = std::chrono::steady_clock::now();
    PendulumCart2Params p; p.disturbance = c.disturbance; if (c.encoder > 0) p.encoder_counts = c.encoder;
    const int hz = static_cast<int>(std::lround(1.0 / p.tick_dt)), TW = static_cast<int>(c.warm * hz), TR = static_cast<int>(c.seconds * hz);
    PendulumCart2BrainOptions o; o.recall = true; o.recall_credit = 2; o.recall_imagine_block = 1; o.recall_miss_sent = 2; o.recall_inherit = 2; o.rate_filter = 3; o.imagine_noise = 1;
    PendulumCart2Session s; s.set_phase3(std::max(1, static_cast<int>(c.catch_s * hz)), -1); s.set_phase3_guard(c.guard);
    s.configure(p, driver2_from_name("brain"), static_cast<uint64_t>(seed + c.world), o, 0, 2.0, 1e9);
    if (!s.load_brain(c.resume + "/brain_" + std::to_string(seed) + ".bin")) { std::fprintf(stderr, "seed %d: no brain file to resume from, or one made with other options\n", seed); std::exit(3); }
    Outlook2 rule(c.mie, c.within, false, true);
    Planner2 plan(c.plan_mie, 0.97); plan.set_roll(c.roll); plan.set_borrow(true); plan.set_tracks(c.tracks, static_cast<uint64_t>(seed)); plan.set_near(c.near); plan.set_track_len(c.track); plan.set_rest_track(c.rest);
    PendulumCartArbiter judge; judge.tie_to_planner = c.tie; judge.accrue = c.accrue;
    PendulumCartRandom rnd(900 + seed, p.accel_max); PendulumCartRng coin(4100 + seed + c.world); int kicks_done = 0;
    double a1 = 0, a2 = 0; int owner = 0;
    auto read = [&](double* z) { double b[6]; s.brain().read(b); a1 = b[0]; a2 = std::remainder(b[0] + b[1], 2.0 * M_PI);
        z[0] = std::sin(a1); z[1] = std::cos(a1); z[2] = std::sin(a2); z[3] = std::cos(a2); z[4] = b[2]; z[5] = b[2] + b[3]; z[6] = b[4]; z[7] = b[5]; };
    // random commands from hanging, the holder muted
    const int64_t wait = c.wait < 0 ? -1 : static_cast<int64_t>(c.wait * hz);
    double eff = 0, eff_n = 0;                         // the holder's own running command size while it holds
    if (c.gentle) {                                    // no random commands: the holder alone lives the cycle, and the spreads are read there
        s.set_phase3_wait(wait); s.hang(); int kd = 0;
        for (int t = 0; t < TW; ++t) {
            if (!s.held()) kd = 0;
            if (c.knock > 0 && s.held() && s.age_seconds() >= c.knock * (kd + 1)) { if (c.kick > 0) { const double sg = coin.uniform() < 0.5 ? -1.0 : 1.0; s.tap(sg * c.kick, sg * c.kick); ++kd; } else s.hang(); }
            const bool held = s.held(); s.tick(); double z[8]; read(z); rule.spread_sample(z); plan.spread_sample(z);
            if (held) { const double u = s.last_command() / p.accel_max; eff_n += 1; eff += (u * u - eff) / std::min(eff_n, 5000.0); } }
    } else {
        s.hang();
        for (int t = 0; t < TW; ++t) { s.drive_next(rnd.next()); s.tick(); double z[8]; read(z); rule.spread_sample(z); plan.spread_sample(z); }
    }
    s.set_phase3_wait(c.release ? -1 : wait); s.hang();
    const std::string file = c.resume + "/brain_" + std::to_string(seed) + ".bin";
    double level = c.level0 * M_PI / 180.0, rel_wide = 0; int64_t rel_age = 0; bool rel_far = false, rel_open = false; int rel_third = 0;
    PendulumCartRng lot(7700 + seed + c.world); double rp_pk = 0, rp_sm = 0, rp_f = 0;
    auto let_go = [&](int third) {
        if (c.freeze && !s.reload_brain(file)) { std::fprintf(stderr, "seed %d: the brain file could not be read again\n", seed); std::exit(3); }
        const double t1 = std::max(-M_PI, std::min(M_PI, level * lot.normal())), t2 = std::max(-M_PI, std::min(M_PI, level * lot.normal()));
        if (c.r_move > 0) {   // §14.14: the hand lets go of links that turn and a cart that is off its centre and moving, all at the one level
            const double w0 = std::sqrt(p.gravity / (p.length1 + p.length2)), f = c.r_move * level / (45.0 * M_PI / 180.0);
            const double w1 = c.r_move * w0 * level * lot.normal(), w2 = c.r_move * w0 * level * lot.normal();
            const double x = std::max(-0.6 * p.travel, std::min(0.6 * p.travel, 0.5 * p.travel * f * lot.normal())), v = std::max(-0.6 * p.speed_max, std::min(0.6 * p.speed_max, 0.5 * p.speed_max * f * lot.normal()));
            s.release(t1, t2, w1, w2, x, v); }
        else s.release(t1, t2);
        rp_pk = rp_sm = rp_f = 0; rel_age = 0; rel_far = false; rel_open = true; rel_third = third; rel_wide = std::max(std::fabs(t1), std::fabs(t2)); };
    // §14.11: the search.  True parts read the rig and its equations: instruments, never the brain's.
    constexpr int SB = 5, SNB = 10, SH = 75;
    struct Cand { int k = 0; double u[SNB] = {}; double cost = 0, bid = 0; };
    PendulumCart2Reference ref(p); PendulumCart2Params pm = p; pm.disturbance = 0.0; PendulumCartRng srn(555 + seed);
    PendulumCartArbiter judge2; judge2.tie_to_planner = true; judge2.accrue = true;
    Cand sbest; double s_u = 0; bool s_drive = false; double zs[8] = {};
    double s_now = 0; bool s_ready = true;
    rule.set_support(c.s_support); if (c.s_disc) judge2.tie_to_planner = false; plan.set_dense(c.dense); int64_t lock_left = 0; int lock_bin = 0; bool lock_ok = true;
    auto wrapa = [](double a) { return std::remainder(a, 2.0 * M_PI); };
    auto true_worth = [&](double th1, double th2, double w1, double w2, double x, double v, int ticks, uint64_t hits, double f = 1.0) {
        PendulumCart2 m(pm); if (f != 1.0) m.reset(f * wrapa(th1), f * wrapa(th2), f * w1, f * w2, f * x, f * v); else m.reset(th1, th2, w1, w2, x, v);   // f: the grade of a holder with 1/f of the regulator's reach (--s_tight)
        for (int i = 0; i < ticks; ++i) { auto const& t = m.truth(); m.step(ref.command(wrapa(t.theta1), wrapa(t.theta2), t.omega1, t.omega2, t.x, t.v)); }
        auto const& t = m.truth(); const double q[6] = {wrapa(t.theta1), wrapa(t.theta2), t.omega1, t.omega2, t.x, t.v};
        double cst = 0; for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) cst += q[i] * ref.cost_to_go(i, j) * q[j];
        return cst + 1e3 * static_cast<double>(m.stop_hits() + hits); };
    auto s_eval = [&](Cand& cd) {
        double h[6]; uint64_t hits = 0;                                    // the hand-over state: both angles from upright, both rates, the cart's place and rate
        if (c.s_model == 0) { PendulumCart2 m(pm); auto const& t = s.rig().truth(); m.reset(t.theta1, t.theta2, t.omega1, t.omega2, t.x, t.v);
            for (int i = 0; i < cd.k * SB; ++i) m.step(cd.u[i / SB]);
            auto const& e = m.truth(); h[0] = e.theta1; h[1] = e.theta2; h[2] = e.omega1; h[3] = e.omega2; h[4] = e.x; h[5] = e.v; hits = m.stop_hits(); }
        else { double q[8]; for (int i = 0; i < 8; ++i) q[i] = zs[i] * plan.scale(i);
            for (int b = 0; b < cd.k; ++b) if (!plan.rule_step(q, cd.u[b] / p.accel_max)) { cd.cost = 1e12; cd.bid = 0; return; }
            for (int i = 0; i < 8; ++i) q[i] /= plan.scale(i);
            h[0] = std::atan2(q[0], q[1]); h[1] = std::atan2(q[2], q[3]); h[2] = q[4]; h[3] = q[5]; h[4] = q[6]; h[5] = q[7]; }
        const double zz[8] = {std::sin(h[0]), std::cos(h[0]), std::sin(h[1]), std::cos(h[1]), h[2], h[3], h[4], h[5]};
        cd.bid = rule.outlook_at(zz) * (c.s_disc ? std::pow(1.0 - 1.0 / c.within, SB * cd.k) : 1.0);
        if (c.s_grade == 2) { const double dt = p.tick_dt, st[7] = {h[0], h[1], h[2] * dt, h[3] * dt, h[4], h[5] * dt, cd.k > 0 ? cd.u[cd.k - 1] : s.last_command()};
            cd.cost = s.brain().prospect(st) + 1e6 * static_cast<double>(hits); }
        else cd.cost = c.s_grade == 0 ? true_worth(h[0], h[1], h[2], h[3], h[4], h[5], SH - cd.k * SB, hits, c.s_tight) : -cd.bid; };
    auto s_search = [&](bool free_only) {
        Cand keep = sbest; if (keep.k > 0) { for (int i = 0; i + 1 < SNB; ++i) keep.u[i] = keep.u[i + 1]; --keep.k; } s_eval(keep);
        Cand now; s_eval(now); s_now = now.cost; if (now.cost <= keep.cost) keep = now;
        (void)free_only;
        for (int round = 0; round < 2; ++round) { Cand rb = keep;
            for (int i = 0; i < c.s_cands; ++i) { Cand x = keep;
                if (round == 0 || i % 2) { x.k = 1 + static_cast<int>(srn.uniform() * SNB); for (int b = 0; b < SNB; ++b) x.u[b] = (srn.uniform() < 0.5 ? (srn.uniform() < 0.5 ? -1.0 : 1.0) : 2.0 * srn.uniform() - 1.0) * p.accel_max; }
                else { if (x.k == 0) x.k = 1 + static_cast<int>(srn.uniform() * 3); for (int b = 0; b < SNB; ++b) x.u[b] = std::max(-p.accel_max, std::min(p.accel_max, x.u[b] + 4.0 * srn.normal())); }
                s_eval(x); if (x.cost < rb.cost) rb = x; }
            keep = rb; }
        sbest = keep; };
    const size_t holds0 = s.holds().size(), swings0 = s.swings().size();
    Out r; bool was_far = true; int64_t ups = 0; size_t seen_swings = swings0; int ret_run = 0;
    std::vector<float> bidp(TR, 0.0f), bidh(TR, 0.0f); std::vector<char> sw(TR, 0);
    for (int t = 0; t < TR; ++t) {
        if (c.hand_until >= 0 && t == static_cast<int>(c.hand_until * hz)) s.set_phase3_wait(-1);
        if (c.release) {
            const int th = std::min(2, 3 * t / TR);
            const bool won = rel_open && s.held() && s.age_seconds() >= c.success, lost = rel_open && !won && rel_age >= static_cast<int64_t>(c.limit * hz);
            if (c.r_probe && rel_open && rel_age >= 1 && rel_age <= 25) { const double u = std::fabs(s.last_command()) / p.accel_max; rp_pk = std::max(rp_pk, u); rp_sm += u / 25.0; if (rel_age == c.r_watch + 2) rp_f = u; }
            if (c.r_probe && (won || lost)) { const int k = won ? 1 : 0; r.rp_n[k] += 1; r.rp_peak[k] += rp_pk; r.rp_mean[k] += rp_sm; r.rp_first[k] += rp_f; }
            if (won || lost) { ++r.rel[rel_third]; r.lvl[rel_third].push_back(level * 180.0 / M_PI);
                if (won) { ++r.rel_ok[rel_third]; r.rel_far_ok[rel_third] += rel_far; r.widest[rel_third] = std::max(r.widest[rel_third], rel_wide * 180.0 / M_PI); }
                level = std::max(0.5 * M_PI / 180.0, std::min(M_PI, won ? level * c.step : level / c.step)); }
            if (!rel_open || won || lost) { let_go(th); rule.handled(); plan.handled(); was_far = false; sbest = Cand{}; s_drive = false; lock_left = 0; }
            ++rel_age; if (!s.held()) rel_far = true;
        }
        if (!s.held()) kicks_done = 0;
        if (!c.release && c.knock > 0 && s.held() && s.age_seconds() >= c.knock * (kicks_done + 1)) {
            if (c.kick > 0) { const double sg = coin.uniform() < 0.5 ? -1.0 : 1.0; s.tap(sg * c.kick, sg * c.kick); ++kicks_done; }
            else { s.hang(); rule.handled(); plan.handled(); was_far = true; } }
        double z[8]; read(z);
        const bool up = s.reads_up(); ups += up;
        const bool swing = !s.held(), in45 = std::abs(a1) < M_PI / 4 && std::abs(a2) < M_PI / 4;
        rule.observe(z, up);
        plan.observe(z, s.last_command() / p.accel_max, rule.outlook(), true);
        if (c.gentle) { if (!swing && owner == 0 && t > 0) { const double u = s.last_command() / p.accel_max; eff_n += 1; eff += (u * u - eff) / std::min(eff_n, 5000.0); } plan.set_scale(std::sqrt(eff)); }
        const Planner2::Plan pl = plan.plan(z);
        const int was = owner, said = judge.decide(rule.outlook(), pl.bid);
        owner = t < static_cast<int>(c.shadow * hz) ? 0 : c.arb == 1 ? said : c.arb == 2 ? (swing ? 1 : 0) : 0;
        if (owner == 1) s.drive_next(pl.u * p.accel_max);
        if (c.release && c.r_move > 0 && rel_age <= c.r_watch) s.drive_next(0.0);   // the brain watches the motion for r_watch ticks before it has the cart
        if (c.release && c.s_lead > 0 && !(c.r_fair && c.r_move > 0 && rel_age <= c.r_watch) && rel_age <= static_cast<int64_t>(c.s_lead * hz)) { auto const& tr = s.rig().truth(); s.drive_next(ref.command(wrapa(tr.theta1), wrapa(tr.theta2), tr.omega1, tr.omega2, tr.x, tr.v)); owner = 1; }
        if (c.search && t >= static_cast<int>(c.shadow * hz)) {
            auto const& tr = s.rig().truth();
            if (lock_left > 0) { lock_ok = lock_ok && std::fabs(wrapa(tr.theta1)) < M_PI / 4 && std::fabs(wrapa(tr.theta2)) < M_PI / 4; if (--lock_left == 0) { r.lk_n[lock_bin] += 1; r.lk_ok[lock_bin] += lock_ok; } }
            if (t % SB == 0 && lock_left == 0) { for (int i = 0; i < 8; ++i) zs[i] = z[i];
                const bool drove = s_drive; bool may = true;
                if (c.s_step == 0) may = true_worth(tr.theta1, tr.theta2, tr.omega1, tr.omega2, tr.x, tr.v, SH, 0, c.s_tight) >= c.s_thr;
                if (!may) { sbest = Cand{}; s_drive = false; }
                else { s_ready = c.s_grade != 2 || s.brain().prospect_begin(); if (s_ready) s_search(false); else sbest = Cand{};
                    if (c.s_step == 1) may = judge2.decide(rule.outlook(), sbest.bid) == 1;
                    if (c.s_step == 3) may = s_ready && s_now - sbest.cost > s.brain().imagined_miss_mean();   // the lead must exceed the look-ahead's own running miss
                    if (c.s_step == 2) { auto const& sc = rule.score_all(); may = sc.n > 0 && sbest.bid - rule.outlook() > std::sqrt(sc.se / sc.n); }   // the lead must exceed the outlook's own forecast error
                    s_drive = may && sbest.k > 0; s_u = s_drive ? sbest.u[0] : 0.0; }
                if (std::getenv("OGMA_SDEBUG") && seed == 0) std::fprintf(stderr, "t %d held %d a1 %.1f a2 %.1f hold_bid %.3f plan_bid %.3f k %d may %d drive %d u %.1f base %.3f now %.3g best %.3g miss %.3g\n", t, (int)s.held(), wrapa(tr.theta1) * 57.3, wrapa(tr.theta2) * 57.3, rule.outlook(), sbest.bid, sbest.k, (int)may, (int)s_drive, s_u, rule.base(), s_now, sbest.cost, s.brain().imagined_miss_mean());
                if (c.s_probe && s_drive) {                                  // the rules against the true equations over the chosen free blocks
                    PendulumCart2 m(pm); m.reset(tr.theta1, tr.theta2, tr.omega1, tr.omega2, tr.x, tr.v); for (int i = 0; i < sbest.k * SB; ++i) m.step(sbest.u[i / SB]);
                    double q[8], fits = 1e300; bool ok = true; for (int i = 0; i < 8; ++i) q[i] = zs[i] * plan.scale(i);
                    for (int b = 0; b < sbest.k && ok; ++b) { double f = 0; ok = plan.rule_step(q, sbest.u[b] / p.accel_max, &f); fits = std::min(fits, f); }
                    if (ok) { for (int i = 0; i < 8; ++i) q[i] /= plan.scale(i);
                        const double e1 = std::fabs(wrapa(std::atan2(q[0], q[1]) - m.truth().theta1)), e2 = std::fabs(wrapa(std::atan2(q[2], q[3]) - m.truth().theta2));
                        const double s1 = std::fabs(wrapa(tr.theta1 - m.truth().theta1)), s2 = std::fabs(wrapa(tr.theta2 - m.truth().theta2));
                        const int kb = sbest.k <= 2 ? 0 : sbest.k <= 5 ? 1 : 2, fb = fits < 100 ? 0 : fits < 1000 ? 1 : 2;
                        r.pr_n[kb][fb] += 1; r.pr_e[kb][fb] += 0.5 * (e1 + e2) * 180.0 / M_PI; r.pr_s[kb][fb] += 0.5 * (s1 + s2) * 180.0 / M_PI; } }
                if (c.s_lock > 0 && drove && !s_drive) {                     // a hand-over: the holder alone for s_lock seconds
                    const double cg = true_worth(tr.theta1, tr.theta2, tr.omega1, tr.omega2, tr.x, tr.v, 0, 0);
                    lock_bin = std::max(0, std::min(11, static_cast<int>(std::floor(2.0 * std::log10(std::max(1e-9, cg)))) + 2)); lock_left = static_cast<int64_t>(c.s_lock * hz); lock_ok = true; sbest = Cand{}; } }
            if (lock_left > 0) s_drive = false;
            if (s_drive) { s.drive_next(s_u); owner = 1; }
            else if (c.s_wake && !s.held() && lock_left <= 0 && s.engage()) ++r.wakes;   // §14.14: the cart goes to the holder with its memory, not to the brain as it is in a swing
            else if (c.s_hold == 1) s.drive_next(ref.command(wrapa(tr.theta1), wrapa(tr.theta2), tr.omega1, tr.omega2, tr.x, tr.v));
        }
        r.hand_overs += owner != was;
        if (swing) { r.swing_ticks += 1; r.swing_planner += owner; } else { r.held_ticks += 1; r.held_planner += owner; }
        bidp[t] = static_cast<float>(pl.bid); bidh[t] = static_cast<float>(rule.outlook()); sw[t] = swing;
        const int third = std::min(2, 3 * t / TR);
        // returns: both links read within 45 degrees while the links swing, by how long
        if (swing && in45) ++ret_run; else { if (ret_run > 0) { const double sec = static_cast<double>(ret_run) / hz; r.ret05[third] += sec >= 0.5; r.ret1[third] += sec >= 1.0; r.longest_ret = std::max(r.longest_ret, sec); } ret_run = 0; }
        if (!in45) was_far = true;
        else if (was_far && std::abs(a1) < 10.0 * M_PI / 180.0 && std::abs(a2) < 10.0 * M_PI / 180.0) { was_far = false; rule.probe(0);
            const double sp = std::max(std::abs(z[4]), std::abs(z[5])); ++r.arr[third]; r.arr_slow[third] += sp < 2.0; r.arr_speed[third].push_back(sp); }
        s.tick();
        if (s.swings().size() > seen_swings) { seen_swings = s.swings().size(); if (!s.swings().back().caught) { rule.handled(); plan.handled(); was_far = false; } }
    }
    const double t0 = (TW) * p.tick_dt;
    auto third_of = [&](double at) { return std::max(0, std::min(2, static_cast<int>(3.0 * (at - t0) / c.seconds))); };
    for (size_t i = holds0; i < s.holds().size(); ++i) { auto const& h = s.holds()[i]; const int k = third_of(h.ended_at); const bool from_catch = s.hold_from_catch()[i] != 0;
        if (c.kick > 0 && h.seconds >= c.knock) { ++r.met; r.kept += h.seconds >= c.knock + 1.5; }
        if (from_catch) { ++r.caught[k]; r.caught_ok[k] += h.seconds >= c.knock; r.caught_len.push_back(h.seconds); } else { ++r.placed[k]; r.placed_ok[k] += h.seconds >= (c.bar > 0 ? c.bar : c.knock); } }
    for (size_t i = swings0; i < s.swings().size(); ++i) { auto const& w = s.swings()[i]; const int k = third_of(w.ended_at); ++r.swings[k]; if (w.caught) { ++r.catches[k]; r.to_catch.push_back(w.seconds); } }
    { double run_sum = 0; const int W = c.within; for (int t = TR - 1; t >= 0; --t) { run_sum += bidh[t]; if (t + W + 1 <= TR - 1) run_sum -= bidh[t + W + 1];
        if (t + W < TR && sw[t] && 2 * t >= TR) { const double y = (run_sum - bidh[t]) / W, b = bidp[t]; r.bn += 1; r.sb += b; r.sy += y; r.sbb += b * b; r.syy += y * y; r.sby += b * y; } } }
    for (int m = 0; m < 2; ++m) for (int k = 0; k < Planner2::kHorizons; ++k) r.roll[m][k] = plan.roll(k, false, m == 1);
    r.up = static_cast<double>(ups) / TR; r.hold = rule.score_probe(); r.minutes = TR / (60.0 * hz); r.nodes_plan = plan.nodes(); r.nodes_out = rule.nodes();
    r.rule_err = s.brain().error_rms() * 180.0 / M_PI;
    if (!c.save.empty() && !s.save_brain(c.save + "/brain_" + std::to_string(seed) + ".bin")) std::fprintf(stderr, "seed %d: the brain could not be saved\n", seed);
    r.wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    return r;
}
double med(std::vector<double> v) { if (v.empty()) return -1; std::sort(v.begin(), v.end()); return v[v.size() / 2]; }
}  // namespace

int main(int argc, char** argv) {
    Cfg c;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? argv[++i] : "0"; };
        if (a == "--resume") c.resume = val();
        else if (a == "--seeds") c.seeds = std::atoi(val());
        else if (a == "--seconds") c.seconds = std::atof(val());
        else if (a == "--warm") c.warm = std::atof(val());
        else if (a == "--knock") c.knock = std::atof(val());
        else if (a == "--wait") c.wait = std::atof(val());
        else if (a == "--bar") c.bar = std::atof(val());        // an instrument: placed starts are counted as held at this age, not the knock's
        else if (a == "--catch") c.catch_s = std::atof(val());
        else if (a == "--search") c.search = std::atoi(val()) != 0;     // §14.11: free blocks, then the holder; each part true (0, an instrument) or learned (1)
        else if (a == "--s_hold") c.s_hold = std::atoi(val());           // an instrument: 1 = the true regulator in the holder's place whenever the search does not drive
        else if (a == "--s_lead") c.s_lead = std::atof(val());           // an instrument: the true regulator has the cart for this many seconds after each release, then the holder
        else if (a == "--s_support") c.s_support = std::atoi(val()) != 0;  // §14.12 (1)
        else if (a == "--s_probe") c.s_probe = std::atoi(val()) != 0;      // §14.12 (2), an instrument
        else if (a == "--s_lock") c.s_lock = std::atof(val());             // §14.12 (3), an instrument
        else if (a == "--s_disc") c.s_disc = std::atoi(val()) != 0;        // §14.12 (1b)
        else if (a == "--dense") c.dense = std::atoi(val()) != 0;          // §14.12 (2b)
        else if (a == "--s_model") c.s_model = std::atoi(val());
        else if (a == "--s_grade") c.s_grade = std::atoi(val());
        else if (a == "--s_step") c.s_step = std::atoi(val());
        else if (a == "--s_cands") c.s_cands = std::atoi(val());
        else if (a == "--s_wake") c.s_wake = std::atoi(val()) != 0;     // §14.14, a lever: when the search leaves the cart in a swing and the brain reads both links inside the fall angle, the held stretch starts there
        else if (a == "--s_tight") c.s_tight = std::atof(val());       // §14.14, an instrument: the true grade rolls the regulator from the hand-over state with every deviation from upright multiplied by this
        else if (a == "--s_thr") c.s_thr = std::atof(val());
        else if (a == "--release") c.release = std::atoi(val()) != 0;   // §14.10: a life of releases at a level set by the brain's own recoveries
        else if (a == "--r_move") c.r_move = std::atof(val());       // §14.14, a lever, 0 = off: releases with turning rates, a cart offset and a cart speed, as a multiple of the natural scales
        else if (a == "--r_watch") c.r_watch = std::atoi(val());     // ticks the brain watches a moving release before it has the cart
        else if (a == "--save") c.save = val();                      // the brains at the end of the life are written here
        else if (a == "--r_fair") c.r_fair = std::atoi(val()) != 0;   // an instrument: the regulator of --s_lead also waits out the watch ticks of a moving release
        else if (a == "--encoder") c.encoder = std::atoi(val());     // an instrument: the encoders' counts per turn (the rig's 2400 when 0)
        else if (a == "--r_probe") c.r_probe = std::atoi(val()) != 0; // an instrument: the commands of the first half second after a release, by outcome
        else if (a == "--freeze") c.freeze = std::atoi(val()) != 0;     // a lever: the holder is read back from its file at every release
        else if (a == "--success") c.success = std::atof(val());
        else if (a == "--limit") c.limit = std::atof(val());
        else if (a == "--step") c.step = std::atof(val());
        else if (a == "--level0") c.level0 = std::atof(val());
        else if (a == "--guard") c.guard = std::atoi(val());     // a lever: 1 the rule's recent error, 2 the estimate's variances, 3 both are put back when a swing ends
        else if (a == "--hand_until") c.hand_until = std::atof(val());
        else if (a == "--gentle") c.gentle = std::atoi(val()) != 0;
        else if (a == "--track") c.track = std::atoi(val());
        else if (a == "--rest") c.rest = std::atoi(val()) != 0;
        else if (a == "--near") c.near = std::atoi(val()) != 0;
        else if (a == "--kick") c.kick = std::atof(val());
        else if (a == "--shadow") c.shadow = std::atof(val());
        else if (a == "--arb") c.arb = std::atoi(val());
        else if (a == "--tie") c.tie = std::atoi(val()) != 0;
        else if (a == "--accrue") c.accrue = std::atoi(val()) != 0;
        else if (a == "--tracks") c.tracks = std::atoi(val());
        else if (a == "--roll") c.roll = std::atoi(val());
        else if (a == "--mie") c.mie = std::atof(val());
        else if (a == "--plan_mie") c.plan_mie = std::atof(val());
        else if (a == "--within") c.within = std::atoi(val());
        else if (a == "--disturbance") c.disturbance = std::atof(val());
        else if (a == "--world_seed") c.world = std::atoi(val());
        else if (a == "--jobs") c.jobs = std::atoi(val());
        else if (a == "--per-seed") c.per_seed = true;
    }
    if (c.resume.empty()) { std::fprintf(stderr, "--resume DIR is needed: the holder is a saved brain\n"); return 2; }
    std::printf("PENDULUM CART, TWO LINKS, STAGES F5 TO F7: the two loops.  %d saved brains from %s, %.0f s of random commands from hanging, then %.0f s; disturbance %.2f\n", c.seeds, c.resume.c_str(), c.warm, c.seconds, c.disturbance);
    if (c.kick > 0) std::printf("  the knock is a push of %.1f rad/s on both links, and the hang is not used; for the first %.0f s the holder keeps the cart\n", c.kick, c.shadow);
    else std::printf("  for the first %.0f s the holder keeps the cart\n", c.shadow);
    std::printf("  a held stretch is knocked at %.0f s; a swing ends at a catch (read upright and slow for %.1f s) or when the hand places the links after %.0f s%s\n", c.knock, c.catch_s, c.wait,
                c.hand_until >= 0 ? " (the hand stops part way: see --hand_until)" : "");
    std::printf("  planner: %d tracks, %d ticks a step.  arbiter %d (0 the holder throughout, 1 by bids, 2 the planner whenever the links swing), tie %d, accrue %d, worth by nearness %d, commands a track %d, a track that sends nothing %d, commands drawn at the holder's own size and no random start %d\n", c.tracks, c.roll, c.arb, c.tie, c.accrue, c.near, c.track, c.rest, c.gentle);
    std::vector<Out> out(c.seeds); int next = 0; std::mutex m; std::vector<std::thread> th;
    for (int j = 0; j < std::max(1, c.jobs); ++j) th.emplace_back([&]() { for (;;) { int sd; { std::lock_guard<std::mutex> g(m); if (next >= c.seeds) return; sd = next++; } out[sd] = run(c, sd); } });
    for (auto& t : th) t.join();

    int placed[3] = {}, placed_ok[3] = {}, caught[3] = {}, caught_ok[3] = {}, swings[3] = {}, catches[3] = {}, ret05[3] = {}, ret1[3] = {}; double up = 0, longest = 0; std::vector<double> to_catch, clen; Outlook2::Score H;
    int brains_catch = 0, brains_hold = 0; std::vector<double> sh_swing, sh_held;
    for (auto const& r : out) { up += r.up; longest = std::max(longest, r.longest_ret); int cc = 0, ck = 0;
        for (int k = 0; k < 3; ++k) { placed[k] += r.placed[k]; placed_ok[k] += r.placed_ok[k]; caught[k] += r.caught[k]; caught_ok[k] += r.caught_ok[k]; swings[k] += r.swings[k]; catches[k] += r.catches[k]; ret05[k] += r.ret05[k]; ret1[k] += r.ret1[k]; cc += r.catches[k]; ck += r.caught_ok[k]; }
        brains_catch += cc > 0; brains_hold += ck > 0;
        to_catch.insert(to_catch.end(), r.to_catch.begin(), r.to_catch.end()); clen.insert(clen.end(), r.caught_len.begin(), r.caught_len.end());
        H.n += r.hold.n; H.se += r.hold.se; H.se_base += r.hold.se_base; H.hi_n += r.hold.hi_n; H.lo_n += r.hold.lo_n; H.hi_o += r.hold.hi_o; H.lo_o += r.hold.lo_o;
        sh_swing.push_back(r.swing_ticks > 0 ? r.swing_planner / r.swing_ticks : 0); sh_held.push_back(r.held_ticks > 0 ? r.held_planner / r.held_ticks : 0); }
    auto three = [](const char* name, const int* a, const int* b) { std::printf("  %s, by third of the life:", name); for (int k = 0; k < 3; ++k) { if (b) std::printf("  %d of %d (%.3f)", a[k], b[k], b[k] ? static_cast<double>(a[k]) / b[k] : 0.0); else std::printf("  %d", a[k]); } std::printf("\n"); };
    std::printf("\n  both links read upright and slow %.3f of the time\n", up / c.seeds);
    three("placed starts held to the knock", placed_ok, placed);
    three("swings ended by a catch (the rest by the hand)", catches, swings);
    three("catches held to the knock", caught_ok, caught);
    std::printf("  brains with a catch: %d of %d; with a catch held to the knock: %d.  From the start of a swing to its catch: median %.1f s (%zu).  A stretch begun by a catch: median %.1f s (%zu)\n", brains_catch, c.seeds, brains_hold, med(to_catch), to_catch.size(), med(clen), clen.size());
    three("returns within 45 degrees of 0.5 s or more while swinging", ret05, nullptr);
    three("returns of 1 s or more", ret1, nullptr);
    std::printf("  longest return %.1f s\n", longest);
    if (c.kick > 0) { int met = 0, kept = 0, all = 0; for (auto const& r : out) { met += r.met; kept += r.kept; all += r.met > 0 && r.kept * 2 >= r.met; }
        std::printf("  held stretches that met the first push of %.1f rad/s: %d; still held 1.5 s after it: %d (%.3f); brains that keep half or more: %d of %d\n", c.kick, met, kept, met ? static_cast<double>(kept) / met : 0.0, all, c.seeds); }
    if (c.release) {
        std::printf("  RELEASES: both links let go at rest at angles drawn with spread L; recovered = held %.0f s within %.0f s; L times %.2f after a recovery, divided by it after a miss, from %.1f degrees; the holder %s\n", c.success, c.limit, c.step, c.level0, c.freeze ? "is read back from its file at every release" : "learns as it always has");
        if (c.r_move > 0) std::printf("  MOVING RELEASES (x%.2f): at level L each link also turns at a rate drawn with spread L times the natural rate, the cart is off its centre and moving (half the travel and half the top speed at 45 degrees), and the brain watches %d ticks before it has the cart\n", c.r_move, c.r_watch);
        if (c.r_probe) { double n[2] = {}, pk[2] = {}, mn[2] = {}, fs[2] = {}; for (auto const& r : out) for (int k = 0; k < 2; ++k) { n[k] += r.rp_n[k]; pk[k] += r.rp_peak[k]; mn[k] += r.rp_mean[k]; fs[k] += r.rp_first[k]; }
            for (int k = 0; k < 2; ++k) std::printf("  THE FIRST HALF SECOND, releases %s (%.0f): the largest command %.2f of the motor's limit, the mean %.2f, the first command the driver of the cart sends %.2f\n", k ? "recovered" : "lost", n[k], n[k] ? pk[k] / n[k] : 0, n[k] ? mn[k] / n[k] : 0, n[k] ? fs[k] / n[k] : 0); }
        if (c.s_wake) { int w = 0; for (auto const& r : out) w += r.wakes; std::printf("  the holder was engaged in a swing %d times\n", w); }
        int n[3] = {}, ok[3] = {}, far[3] = {}; double wide[3] = {}; std::vector<double> lv[3];
        for (auto const& r : out) for (int k = 0; k < 3; ++k) { n[k] += r.rel[k]; ok[k] += r.rel_ok[k]; far[k] += r.rel_far_ok[k]; wide[k] = std::max(wide[k], r.widest[k]); if (!r.lvl[k].empty()) lv[k].push_back(med(r.lvl[k])); }
        three("releases recovered", ok, n);
        three("recovered after a link had passed 45 degrees", far, nullptr);
        std::printf("  the level L, median over brains of each brain's median, by third: %.1f  %.1f  %.1f degrees; the widest release recovered, by third: %.0f  %.0f  %.0f degrees\n", med(lv[0]), med(lv[1]), med(lv[2]), wide[0], wide[1], wide[2]);
        std::vector<double> last = lv[2]; std::sort(last.begin(), last.end()); std::printf("  the level in the last third, by brain, sorted:"); for (double v : last) std::printf(" %.1f", v); std::printf("\n");
        if (c.per_seed) for (int sd = 0; sd < c.seeds; ++sd) { auto const& r = out[sd]; std::printf("    release seed %2d: level by third %.1f %.1f %.1f, recovered %d of %d, past 45 and recovered %d, planner's share of the ticks %.2f\n", sd, med(r.lvl[0]), med(r.lvl[1]), med(r.lvl[2]), r.rel_ok[0] + r.rel_ok[1] + r.rel_ok[2], r.rel[0] + r.rel[1] + r.rel[2], r.rel_far_ok[0] + r.rel_far_ok[1] + r.rel_far_ok[2], (r.swing_planner + r.held_planner) / std::max(1.0, r.swing_ticks + r.held_ticks)); }
    }
    { int arr[3] = {}, slow[3] = {}; std::vector<double> sp[3]; for (auto const& r : out) for (int k = 0; k < 3; ++k) { arr[k] += r.arr[k]; slow[k] += r.arr_slow[k]; sp[k].insert(sp[k].end(), r.arr_speed[k].begin(), r.arr_speed[k].end()); }
      three("arrivals with both links under 2 rad/s, of all arrivals", slow, arr);
      std::printf("  the faster link's rate at an arrival, median by third: %.1f  %.1f  %.1f rad/s\n", med(sp[0]), med(sp[1]), med(sp[2])); }
    std::printf("  arrivals (both within 10 degrees, having been beyond 45): %.0f, of which the 2 s after were upright for 0.8 or more: %.0f; the outlook's forecast for those %.3f, for the rest %.3f; skill against the base rate %.3f\n", H.n, H.hi_n, H.hi_n ? H.hi_o / H.hi_n : 0, H.lo_n ? H.lo_o / H.lo_n : 0, H.skill());
    { std::sort(sh_swing.begin(), sh_swing.end()); std::sort(sh_held.begin(), sh_held.end());
      std::printf("  the planner's share of the swing, by brain, sorted:"); for (double v : sh_swing) std::printf(" %.2f", v);
      std::printf("\n  the planner's share of the held time, by brain, sorted:"); for (double v : sh_held) std::printf(" %.2f", v); std::printf("\n"); }
    { double bn = 0, sb = 0, sy = 0, sbb = 0, syy = 0, sby = 0; for (auto const& r : out) { bn += r.bn; sb += r.sb; sy += r.sy; sbb += r.sbb; syy += r.syy; sby += r.sby; }
      const double mb = bn ? sb / bn : 0, my = bn ? sy / bn : 0, vb = bn ? sbb / bn - mb * mb : 0, vy = bn ? syy / bn - my * my : 0, cr = (vb > 0 && vy > 0) ? (sby / bn - mb * my) / std::sqrt(vb * vy) : 0;
      std::printf("  the planner's bid while the links swing, second half: mean %.3f; the holder's bid over the 2 s after: mean %.3f; correlation %.3f\n", mb, my, cr); }
    if (c.s_probe) { std::printf("  THE RULES ON THE SEARCH'S FREE BLOCKS: mean error of the two link angles at the hand-over / the error of the present state held still, degrees (count); rows 1-2, 3-5, 6-10 blocks; columns fewest fits on the way under 100, under 1000, 1000 or more\n");
        for (int k = 0; k < 3; ++k) { std::printf("   "); for (int f = 0; f < 3; ++f) { double n = 0, e = 0, st = 0; for (auto const& r : out) { n += r.pr_n[k][f]; e += r.pr_e[k][f]; st += r.pr_s[k][f]; } std::printf("  %5.1f / %5.1f (%.0f)", n ? e / n : 0, n ? st / n : 0, n); } std::printf("\n"); } }
    if (c.s_lock > 0) { std::printf("  HAND-OVERS KEPT (both links within 45 degrees for the %.1f s the holder then has alone), by the regulator's cost-to-go at the hand-over, half-decades from 0.1:\n   ", c.s_lock);
        for (int b = 0; b < 12; ++b) { double n = 0, k = 0; for (auto const& r : out) { n += r.lk_n[b]; k += r.lk_ok[b]; } std::printf("  [%.2g) %.2f (%.0f)", std::pow(10.0, (b - 1) / 2.0), n ? k / n : 0, n); } std::printf("\n"); }
    std::printf("  the planner's rolled rule on the commands sent, against the state held still (1 = exact, 0 = no better), all rolls / rolls that start moving and stay away from upright:\n");
    for (int k = 0; k < Planner2::kHorizons; ++k) { Planner2::Roll t[2]; for (int mm = 0; mm < 2; ++mm) for (auto const& r : out) { auto const& q = r.roll[mm][k]; t[mm].n += q.n; t[mm].se += q.se; t[mm].se_still += q.se_still; t[mm].abs_deg += q.abs_deg; }
        std::printf("    %.1f s ahead: %.3f (%.0f rolls, %.0f degrees off) / %.3f (%.0f rolls, %.0f degrees off)\n", Planner2::kHorizon[k] / 50.0, t[0].skill_still(), t[0].n, t[0].n ? t[0].abs_deg / t[0].n : 0, t[1].skill_still(), t[1].n, t[1].n ? t[1].abs_deg / t[1].n : 0); }
    if (c.per_seed) for (int sd = 0; sd < c.seeds; ++sd) { auto const& r = out[sd]; int pl = 0, po = 0, sw = 0, ca = 0, co = 0, cn = 0; for (int k = 0; k < 3; ++k) { pl += r.placed[k]; po += r.placed_ok[k]; sw += r.swings[k]; ca += r.catches[k]; co += r.caught_ok[k]; cn += r.caught[k]; }
        std::printf("    seed %2d: upright %.3f, placed held %d of %d, swings %d, catches %d (by third %d %d %d), catches held %d of %d, median to a catch %.1f s, planner's share of the swing %.2f, of the held time %.2f, hand-overs a minute %.1f, situations %d (planner) %d (outlook), rule error %.3f deg, %.0f s of wall time\n",
                    sd, r.up, po, pl, sw, ca, r.catches[0], r.catches[1], r.catches[2], co, cn, med(r.to_catch), r.swing_ticks > 0 ? r.swing_planner / r.swing_ticks : 0, r.held_ticks > 0 ? r.held_planner / r.held_ticks : 0, r.hand_overs / std::max(1e-9, r.minutes), r.nodes_plan, r.nodes_out, r.rule_err, r.wall); }
    return 0;
}
