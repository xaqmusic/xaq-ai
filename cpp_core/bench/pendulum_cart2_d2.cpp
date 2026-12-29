// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pendulum cart with two links, stage D2: the brain.  Plan: docs/plans-and-designs/pendulum_cart_bench_plan.md §12.3.
//
// One life per seed.  A hand places both links within start_deg of upright (a named scaffold) and again after every
// fall.  The unit is the stretch from a placing to the fall: how long both links stayed within 45 degrees.
//
//   pendulum_cart2_d2 [--driver brain|rest|one_link|reference|reference_encoder|babble] [--seeds 20] [--seconds 600]
//                     [--babble 60] [--horizon 16] [--block 2] [--candidates 400] [--refine 0] [--rate_mult 1] [--rate_given 0]
//                     [--no_coupling] [--freeze] [--sent_accel] [--value [--value_gamma 0.98] [--value_weight 1] [--value_keep 0.9995] [--value_doubt 0] [--value_from 0]] [--value_oracle 0] [--disturbance 0.3] [--start_deg 2] [--cap 60] [--tap 0 --tap_every 0]
//                     [--label NAME] [--header] [--jobs N]
//
// Per arm, over all seeds: the stretches' count, median, mean, 90th percentile and longest; how many lasted 1 s, 5 s and
// to the cap; the median over the last third of each life; the share of acting time with both links within 10 degrees;
// the mean squared command; and the rule's recent one-tick error.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include "ogma/body/PendulumCart2Brain.hpp"

using namespace ogma::body;

namespace {

struct Cfg {
    std::string driver = "brain", label; int seeds = 20, jobs = 0; double seconds = 600, babble = 60, disturbance = 0.3, start_deg = 2, cap = 60; int renew = 0; double resume_babble = 0; double change_at = -1, change_mass = -1, change_dist = -1, change_back = -1;
    double tap = 0, tap_every = 0, oracle = 0; bool teacher = false, still = false; PendulumCart2BrainOptions o; bool header = false;
    // §12.9: brains to and from files, and a changed rig.
    std::string save_dir, resume_dir; std::vector<int> seed_list; int world_seed = -1; double through_file_at = 0; bool yard = false;
    double mass_share = -1, length2 = -1, viscous = -1; bool hanging = false; int encoder_counts = 0, rate_err = 0, truth_z = 0;   // encoder_counts: an instrument (plan 13.2), 0 leaves the rig's
    int late_learn = 3;                           // plan 13.9, an instrument: what learns while the hand waits (bit 0 the rule, bit 1 the memory)
    double late_hand = 0;                         // plan 13.9: the hand waits this many of the brain's own stretches after a fall
    std::string trace_dir;                        // an instrument (plan 13.7): one record per acting tick, for the map probe
};
struct Out { double fgain = 0, fcons = 0, rerr[8] = {}; std::vector<ogma::body::PendulumCart2Recall::Yard> yard; double yk[6] = {}; std::vector<std::pair<double, double>> rets; double swing = 0; std::vector<double> all, late; int capped = 0; double up = 0, effort = 0, at_limit = 0, err = 0, rate_scale = 0, verr = 0, vmean = 0; uint64_t hash = 0;
             std::vector<std::pair<double, double>> ends; int nodes = 0, baked = 0, ruled = 0; double used = 0, top = 0, follows = 0, resid = 0, pspread = 0, moved = 0; long pairs = 0;
             std::vector<PendulumCart2Session::HangBin> hang; long imagined = 0; double im_move = 0, im_rule = 0, im_gain = 0, im_pred = 0, im_real = 0, im_miss = 0, w_mean = 0, w_all = 0, w_pose = 0, w_lo = 0, w_mid = 0, w_hi = 0; int w_k = 0; long w_n = 0, a_n = 0; double a_gain = 0; std::vector<PendulumCart2Brain::ProbeRow> rows; std::vector<double> sur, back, share; double sur_z = 0, ratio = 0; };

Out run(Cfg const& c, int seed) {
    PendulumCart2Params p; p.disturbance = c.disturbance;
    if (c.mass_share > 0) p.mass_share = c.mass_share;
    if (c.length2 > 0) p.length2 = c.length2;
    if (c.viscous >= 0) p.viscous = c.viscous;
    if (c.encoder_counts > 0) p.encoder_counts = c.encoder_counts;
    const bool resume = !c.resume_dir.empty();
    // A resumed brain meets a world drawn anew (its disturbance, the hand, the taps): by default 5000 seeds on.
    const int world = seed + (c.world_seed >= 0 ? c.world_seed : resume ? 5000 : 0);
    PendulumCart2Session s; s.set_value_oracle(c.oracle); s.set_recall_teacher(c.teacher); s.set_truth_z(c.truth_z); s.set_still_after_babble(c.still); s.set_no_hand(c.hanging); s.set_late_hand(c.late_hand); s.set_late_learn(c.late_learn);
    s.configure(p, driver2_from_name(c.driver), static_cast<uint64_t>(world), c.o, static_cast<int>((resume ? c.resume_babble : c.babble) / p.tick_dt), c.start_deg, c.cap);
    if (resume && !s.load_brain(c.resume_dir + "/brain_" + std::to_string(seed) + ".bin")) { std::fprintf(stderr, "seed %d: no brain file to resume from, or one made with other options\n", seed); std::exit(3); }
    if (resume && c.renew > 0) s.renew_brain(c.renew, static_cast<uint64_t>(seed));
    if (c.yard) s.set_yard();
    const int T = static_cast<int>(c.seconds / p.tick_dt), tap_ticks = c.tap_every > 0 ? static_cast<int>(c.tap_every / p.tick_dt) : 0;
    const int through_at = c.through_file_at > 0 ? static_cast<int>(c.through_file_at / p.tick_dt) : -1;
    PendulumCartRng coin(4000 + world);
    const int change_tick = c.change_at >= 0 ? static_cast<int>(c.change_at / p.tick_dt) : -1;
    std::FILE* trace = c.trace_dir.empty() ? nullptr : std::fopen((c.trace_dir + "/trace_" + std::to_string(seed) + ".bin").c_str(), "wb");
    for (int t = 0; t < T; ++t) {
        if (t == change_tick) { if (c.change_mass > 0) s.rig_mut().set_mass_share(c.change_mass); if (c.change_dist >= 0) s.rig_mut().set_disturbance(c.change_dist); }
        if (c.change_back >= 0 && t == static_cast<int>(c.change_back / p.tick_dt)) { s.rig_mut().set_mass_share(p.mass_share); s.rig_mut().set_disturbance(p.disturbance); }
        if (t == through_at && !s.brain_through_file(c.save_dir + "/through_" + std::to_string(seed) + ".bin")) { std::fprintf(stderr, "seed %d: the brain did not come back from its file\n", seed); std::exit(3); }
        if (tap_ticks > 0 && t >= change_tick && s.acting() && s.age_seconds() > 0 && static_cast<int>(std::lround(s.age_seconds() / p.tick_dt)) % tap_ticks == 0) {
            const double sg = coin.uniform() < 0.5 ? -1.0 : 1.0; s.tap(sg * c.tap, sg * c.tap);
        }
        s.tick();
        if (trace && s.acting() && s.brain().recall()) {
            auto const& q = s.rig().truth();
            const int32_t i3[3] = {t, static_cast<int32_t>(std::lround(s.age_seconds() / p.tick_dt)), s.brain().recall()->node()};
            const float f7[7] = {static_cast<float>(q.theta1), static_cast<float>(q.theta2), static_cast<float>(q.omega1), static_cast<float>(q.omega2), static_cast<float>(q.x), static_cast<float>(q.v), static_cast<float>(s.last_command())};
            std::fwrite(i3, sizeof i3, 1, trace); std::fwrite(f7, sizeof f7, 1, trace);
        }
    }
    if (trace) std::fclose(trace);
    if (!c.save_dir.empty() && through_at < 0 && !s.brain().save(c.save_dir + "/brain_" + std::to_string(seed) + ".bin")) { std::fprintf(stderr, "seed %d: the brain could not be saved\n", seed); std::exit(3); }
    Out o; const double late_from = c.seconds - (c.seconds - (c.driver == "brain" && !resume ? c.babble : 0)) / 3.0;
    for (auto const& h : s.holds()) { o.all.push_back(h.seconds); o.ends.push_back({h.ended_at, h.seconds}); if (h.ended_at >= late_from) o.late.push_back(h.seconds); o.capped += h.capped; }
    for (auto const& h : s.returns()) o.rets.push_back({h.ended_at, h.seconds}); o.swing = s.swing_share();
    if (c.yard && s.brain().recall()) { o.yard = s.brain().recall()->yard(); const double* K = s.reference_gains(); o.yk[0] = -(K[0] + K[1]); o.yk[1] = -K[1]; o.yk[2] = -(K[2] + K[3]); o.yk[3] = -K[3]; o.yk[4] = -K[4]; o.yk[5] = -K[5]; }
    o.sur = s.surprise_times(); o.sur_z = s.surprise_last_z(); o.back = s.surprise_back_times(); o.share = s.surprise_shares(); o.ratio = s.model_ratio();
    o.hang = s.hang_bins(); o.up = s.up_share(); o.effort = s.effort(); o.at_limit = s.at_limit(); o.fgain = s.brain().filter_gain(); o.fcons = s.brain().filter_consistency(); for (int k = 0; k < 8; ++k) o.rerr[k] = s.rate_err(k); o.err = s.brain().error_rms() * 180.0 / M_PI; o.rate_scale = s.brain().rate_scale(); o.hash = s.trace_hash(); o.verr = s.brain().value_error_rms(); o.vmean = s.brain().value_mean();
    if (auto* r = s.brain().recall()) { o.nodes = r->nodes(); o.baked = r->baked(); o.ruled = r->with_rule(); o.used = r->used_share(); o.top = r->visit_top_share(); o.follows = r->follows_mean(); o.resid = r->resid_mean(); o.pairs = r->pairs(); o.pspread = r->pair_spread(); o.moved = r->moved_share();
        o.imagined = r->imagined(); o.im_move = r->imagine_move_size(); o.im_rule = r->imagine_rule_size(); o.im_gain = r->imagine_gain();
        o.im_pred = s.brain().imagined_mean(); o.im_real = s.brain().imagined_real_mean(); o.im_miss = s.brain().imagined_miss_mean(); o.rows = s.brain().probe_rows();
        o.w_mean = s.brain().imagined_warn_mean(); o.w_all = r->warn_all(); o.w_pose = r->warn_pose(); o.w_n = r->warn_entries(); r->warn_spread(o.w_lo, o.w_mid, o.w_hi, o.w_k); o.a_n = r->aim_count(); o.a_gain = r->aim_gain(); }
    return o;
}

double quantile(std::vector<double> v, double q) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double i = q * (v.size() - 1); const size_t a = static_cast<size_t>(i);
    return a + 1 < v.size() ? v[a] + (i - a) * (v[a + 1] - v[a]) : v[a];
}

}  // namespace

int main(int argc, char** argv) {
    Cfg c; bool per_seed = false; int curve = 0;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? std::atof(argv[++i]) : 0.0; };
        if (a == "--header") c.header = true;
        else if (a == "--per_seed") per_seed = true;
        else if (a == "--no_coupling") c.o.coupling = false;
        else if (a == "--freeze") c.o.freeze = true;
        else if (a == "--sent_accel") c.o.sent_accel = true;
        else if (a == "--value") c.o.value = true;
        else if (a == "--value_oracle") c.oracle = val();
        else if (a == "--value_from") c.o.value_from = static_cast<int>(val());
        else if (a == "--recall") c.o.recall = true;
        else if (a == "--hanging") c.hanging = true;
        else if (a == "--still_gate") c.o.still_gate = static_cast<int>(val());
        else if (a == "--recall_teacher") c.teacher = true;
        else if (a == "--recall_inherit") c.o.recall_inherit = static_cast<int>(val());
        else if (a == "--yard") c.yard = val() != 0;                   // an instrument: each move of a rule measured against the regulator's
        else if (a == "--recall_miss_sent") c.o.recall_miss_sent = static_cast<int>(val());
        else if (a == "--still") c.still = true;
        else if (a == "--recall_credit") c.o.recall_credit = static_cast<int>(val());
        else if (a == "--model_shelf_first") c.o.model_shelf_first = static_cast<int>(val());
        else if (a == "--model_keep_memory") c.o.model_keep_memory = val();
        else if (a == "--recall_step") c.o.recall_step = val();
        else if (a == "--imagine_ticks") c.o.recall_imagine_ticks = static_cast<int>(val());
        else if (a == "--imagine_probe") c.o.imagine_probe = static_cast<int>(val());
        else if (a == "--imagine_block") c.o.recall_imagine_block = static_cast<int>(val());
        else if (a == "--imagine_edge") c.o.recall_imagine_edge = val() > 0;
        else if (a == "--warn") c.o.recall_warn = val();
        else if (a == "--aim") c.o.recall_aim = val();
        else if (a == "--aim_mode") c.o.recall_aim_mode = static_cast<int>(val());
        else if (a == "--warn_within") c.o.recall_warn_within = static_cast<int>(val());
        else if (a == "--warn_tick") c.o.recall_warn_tick = static_cast<int>(val());
        else if (a == "--warn_mode") c.o.recall_warn_mode = static_cast<int>(val());
        else if (a == "--imagine_threads") c.o.imagine_threads = static_cast<int>(val());
        else if (a == "--imagine_n") c.o.recall_imagine_n = static_cast<int>(val());
        else if (a == "--recall_stretch_gamma") c.o.recall_stretch_gamma = val();
        else if (a == "--recall_adjust") c.o.recall_adjust = val();
        else if (a == "--recall_use") c.o.recall_use = static_cast<int>(val());
        else if (a == "--recall_mie") c.o.recall_mie = val();
        else if (a == "--recall_gamma") c.o.recall_gamma = val();
        else if (a == "--recall_keep") c.o.recall_keep = val();
        else if (a == "--curve") curve = static_cast<int>(val());
        else if (a == "--value_gamma") c.o.value_gamma = val();
        else if (a == "--value_weight") c.o.value_weight = val();
        else if (a == "--value_keep") c.o.value_keep = val();
        else if (a == "--value_doubt") c.o.value_doubt = val();
        else if (a == "--driver" && i + 1 < argc) c.driver = argv[++i];
        else if (a == "--label" && i + 1 < argc) c.label = argv[++i];
        else if (a == "--seeds") c.seeds = static_cast<int>(val());
        else if (a == "--jobs") c.jobs = static_cast<int>(val());
        else if (a == "--seconds") c.seconds = val();
        else if (a == "--babble") c.babble = val();
        else if (a == "--horizon") c.o.horizon = static_cast<int>(val());
        else if (a == "--block") c.o.block = static_cast<int>(val());
        else if (a == "--candidates") c.o.candidates = static_cast<int>(val());
        else if (a == "--rate_mult") c.o.rate_mult = val();
        else if (a == "--refine") c.o.refine = static_cast<int>(val());
        else if (a == "--rate_given") c.o.rate_given = val();
        else if (a == "--disturbance") c.disturbance = val();
        else if (a == "--start_deg") c.start_deg = val();
        else if (a == "--renew") c.renew = static_cast<int>(val());
        else if (a == "--resume_babble") c.resume_babble = val();      // an instrument: a resumed brain is given random commands first
        else if (a == "--rule_kind") c.o.rule_kind = static_cast<int>(val());
        else if (a == "--rule_mie") c.o.rule_mie = val();
        else if (a == "--cap") c.cap = val();
        else if (a == "--surprise_z") c.o.surprise_z = val();           // the lever of plan 13.1; 0 = off
        else if (a == "--surprise_window") c.o.surprise_window = val();
        else if (a == "--surprise_k") c.o.surprise_k = static_cast<int>(val());
        else if (a == "--surprise_babble") c.o.surprise_babble = val();
        else if (a == "--surprise_renew") c.o.surprise_renew = static_cast<int>(val());
        else if (a == "--surprise_warm") c.o.surprise_warm = static_cast<int>(val());
        else if (a == "--model_set") c.o.model_set = static_cast<int>(val());   // a few models side by side (plan 13.1); needs --surprise_z
        else if (a == "--change_back_at") c.change_back = val();        // the rig returns to what it was
        else if (a == "--change_at") c.change_at = val();                // the rig changes this many seconds into the run; taps, if asked for, start then
        else if (a == "--change_mass_share") c.change_mass = val();
        else if (a == "--change_disturbance") c.change_dist = val();
        else if (a == "--tap") c.tap = val();
        else if (a == "--late_hand") c.late_hand = val();
        else if (a == "--late_learn") c.late_learn = static_cast<int>(val());
        else if (a == "--trace_dir" && i + 1 < argc) c.trace_dir = argv[++i];
        else if (a == "--tap_every") c.tap_every = val();
        else if (a == "--save" && i + 1 < argc) { c.save_dir = argv[++i]; std::error_code ec; std::filesystem::create_directories(c.save_dir, ec); }  // made at the start: a missing directory once cost a six-hour run at its last line
        else if (a == "--resume" && i + 1 < argc) c.resume_dir = argv[++i];
        else if (a == "--world_seed") c.world_seed = static_cast<int>(val());
        else if (a == "--through_file_at") c.through_file_at = val();
        else if (a == "--mass_share") c.mass_share = val();
        else if (a == "--length2") c.length2 = val();
        else if (a == "--viscous") c.viscous = val();
        else if (a == "--encoder_counts") c.encoder_counts = static_cast<int>(val());
        else if (a == "--rate_filter") c.o.rate_filter = static_cast<int>(val());
        else if (a == "--imagine_noise") c.o.imagine_noise = static_cast<int>(val());
        else if (a == "--rate_err") c.rate_err = static_cast<int>(val());
        else if (a == "--truth_z") c.truth_z = static_cast<int>(val());
        else if (a == "--seed_list" && i + 1 < argc) { std::string v = argv[++i]; size_t k = 0; while (k < v.size()) { size_t e = v.find(',', k); if (e == std::string::npos) e = v.size(); c.seed_list.push_back(std::atoi(v.substr(k, e - k).c_str())); k = e + 1; } }
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    if (c.label.empty()) c.label = c.driver;
    const int jobs = c.jobs > 0 ? c.jobs : std::max(1u, std::thread::hardware_concurrency());
    if (c.seed_list.empty()) for (int s = 0; s < c.seeds; ++s) c.seed_list.push_back(s);
    c.seeds = static_cast<int>(c.seed_list.size());
    std::vector<Out> outs(c.seeds);
    for (int s0 = 0; s0 < c.seeds; s0 += jobs) {
        std::vector<std::future<Out>> fs;
        for (int s = s0; s < std::min(c.seeds, s0 + jobs); ++s) fs.push_back(std::async(std::launch::async, run, std::cref(c), c.seed_list[s]));
        for (size_t k = 0; k < fs.size(); ++k) outs[s0 + k] = fs[k].get();
    }
    std::vector<double> all, late, seed_late; int capped = 0, n1 = 0, n5 = 0; double up = 0, effort = 0, err = 0, rs = 0;
    for (auto const& o : outs) {
        all.insert(all.end(), o.all.begin(), o.all.end()); late.insert(late.end(), o.late.begin(), o.late.end());
        seed_late.push_back(quantile(o.late, 0.5));
        capped += o.capped; up += o.up / c.seeds; effort += o.effort / c.seeds; err += o.err / c.seeds; rs += o.rate_scale / c.seeds;
    }
    // An instrument: with D2_HOLDS set, every finished stretch, for reading what a tap did to it (plan 13.2).
    if (std::getenv("D2_HOLDS")) for (int s = 0; s < c.seeds; ++s) for (auto const& e : outs[s].ends) std::fprintf(stderr, "HOLD %d %.2f %.2f\n", c.seed_list[s], e.first, e.second);
    if (per_seed) for (int s = 0; s < c.seeds; ++s) {
        auto const& o = outs[s];
        if (c.o.rate_filter || c.rate_err) std::fprintf(stderr, "seed %2d  rate against the true rate, rad/s rms: acting side %.3f %.3f, encoder %.3f %.3f; against the true change over the tick: acting side %.3f %.3f, encoder %.3f %.3f\n", c.seed_list[s], o.rerr[0], o.rerr[1], o.rerr[2], o.rerr[3], o.rerr[4], o.rerr[5], o.rerr[6], o.rerr[7]);
        if (c.o.rate_filter) std::fprintf(stderr, "seed %2d  rate estimate: gain on the change %.3f of an angle correction, corrections squared over expected %.2f\n", c.seed_list[s], o.fgain, o.fcons);
        std::fprintf(stderr, "seed %2d  stretches %4zu  median %6.2f  late median %6.2f  longest %6.2f  capped %d  up %.3f  effort %6.1f  at the limit %.3f  value: mean of what followed %7.2f, its error %7.2f\n",
                     c.seed_list[s], o.all.size(), quantile(o.all, 0.5), quantile(o.late, 0.5), quantile(o.all, 1.0), o.capped, o.up, o.effort, o.at_limit, o.vmean, o.verr);
    }
    if (c.yard) {
        size_t L = 0; for (auto const& o : outs) L = std::max(L, o.yard.size());
        std::fprintf(stderr, "YARD %s: each move of a rule by imagined attempts, against the regulator's rule (gains over the six quantities: %.1f %.1f %.1f %.1f %.1f %.1f)\n", c.label.c_str(), outs[0].yk[0], outs[0].yk[1], outs[0].yk[2], outs[0].yk[3], outs[0].yk[4], outs[0].yk[5]);
        std::fprintf(stderr, "  slice  moves  distance  move_size  cosine  share_toward  closing_per_move  cosine_of_a_random_direction  gap_at_the_present_state  gap_closed_per_move  share_of_moves_that_close_it  | the imagined grade: a_tenth_toward_the_regulator_is_better  all_the_way_is_better  saved_all_the_way  saved_by_the_favoured (spreads)\n");
        for (size_t k = 0; k < L; ++k) {
            ogma::body::PendulumCart2Recall::Yard t;
            for (auto const& o : outs) if (k < o.yard.size()) { auto const& y = o.yard[k]; t.n += y.n; t.cos += y.cos; t.toward += y.toward; t.dist += y.dist; t.move += y.move; t.gain += y.gain; t.noise_cos += y.noise_cos; t.gap += y.gap; t.gap_gain += y.gap_gain; t.gap_n += y.gap_n; t.gap_toward += y.gap_toward; t.gr_n += y.gr_n; t.gr_small += y.gr_small; t.gr_full += y.gr_full; t.gr_gain += y.gr_gain; t.gr_fav += y.gr_fav; }
            if (t.n > 0) std::fprintf(stderr, "  %5zu  %7.0f  %8.4f  %9.5f  %6.3f  %12.3f  %16.2e  %6.3f  %8.4f  %10.2e  %6.3f  | %6.3f  %6.3f  %7.3f  %7.3f\n", k, t.n, t.dist / t.n, t.move / t.n, t.cos / t.n, t.toward / t.n, t.gain / t.n, t.noise_cos / t.n, t.gap / t.n, t.gap_gain / t.n, t.gap_n > 0 ? t.gap_toward / t.gap_n : 0.0, t.gr_n > 0 ? t.gr_small / t.gr_n : 0.0, t.gr_n > 0 ? t.gr_full / t.gr_n : 0.0, t.gr_n > 0 ? t.gr_gain / t.gr_n : 0.0, t.gr_n > 0 ? t.gr_fav / t.gr_n : 0.0);
        }
    }
    if (c.o.recall) for (int s = 0; s < c.seeds; ++s) {
        auto const& o = outs[s];
        std::fprintf(stderr, "seed %2d  situations %3d  baked %3d  with a rule %3d  busiest tenth holds %.2f of visits  memory used on %.2f of recent ticks  what follows a tick, recent mean %.2f  rule leaves %.3f of the command range  pairs %ld (spread %.2f, %.2f moved a rule)\n",
                     c.seed_list[s], o.nodes, o.baked, o.ruled, o.top, o.used, o.follows, o.resid, o.pairs, o.pspread, o.moved);
        if (c.o.recall_credit == 2) std::fprintf(stderr, "seed %2d  imagined on %ld ticks  favoured adjustment %.4f of the command range (the rule's own command %.3f)  imagined error saved %.3f spreads  imagined sum ahead %.2f, what those ticks held %.2f, mean difference %.2f\n",
                     c.seed_list[s], o.imagined, o.im_move, o.im_rule, o.im_gain, o.im_pred, o.im_real, o.im_miss);
        if (c.o.recall_aim != 0.0) std::fprintf(stderr, "seed %2d  AIM a place to aim at on %ld of %ld imagined ticks  its warning lower than the usual successor's by %.3f  the term in the favoured grade %.3f of %.3f\n", c.seed_list[s], o.a_n, o.imagined, o.a_gain, o.w_mean, o.im_pred);
        if (c.o.recall_warn != 0.0 || c.o.recall_aim != 0.0) std::fprintf(stderr, "seed %2d  WARN entries %ld  a fall followed %.3f of them  situations with 10 entries or more %d: lowest tenth %.3f, median %.3f, highest tenth %.3f  pose error at a fall %.3f  the warning in the favoured grade %.3f of %.3f\n",
                     c.seed_list[s], o.w_n, o.w_all, o.w_k, o.w_lo, o.w_mid, o.w_hi, o.w_pose, o.w_mean, o.im_pred);
    }
    if (c.o.imagine_probe > 0) {
        std::vector<PendulumCart2Brain::ProbeRow> R;
        for (auto const& o : outs) { if (R.size() < o.rows.size()) R.resize(o.rows.size());
            for (size_t k = 0; k < o.rows.size(); ++k) { auto const& a = o.rows[k]; auto& r = R[k];
                r.n += a.n; r.ie += a.ie; r.ie1 += a.ie1; r.re += a.re; r.pe += a.pe; r.dq1i += a.dq1i; r.dq2i += a.dq2i; r.dq1j += a.dq1j; r.dq2j += a.dq2j; r.dq1p += a.dq1p; r.dq2p += a.dq2p;
                r.du += a.du; r.ifell += a.ifell; r.pfell += a.pfell; r.dn += a.dn; r.die += a.die; r.difell += a.difell; } }
        const double D = 180.0 / M_PI;
        std::fprintf(stderr, "PROBE %s: the imagined ticks ahead against what happened\n"
                     "  ahead  going  err_real  err_imag  err_imag_every_tick  err_replay  lean1_miss_imag_deg  lean2_miss_imag_deg  lean1_miss_every_tick_deg  lean2_miss_every_tick_deg  lean1_miss_replay_deg  lean2_miss_replay_deg  command_miss  imag_past45  replay_past45  ended  err_imag_after_end  imag_past45_after_end\n", c.label.c_str());
        double s_re = 0, s_ie = 0, s_ie1 = 0, s_pe = 0, s_die = 0, tot = 0;
        for (size_t k = 0; k < R.size(); ++k) { auto const& r = R[k]; const double n = std::max(1.0, r.n), dn = std::max(1.0, r.dn);
            if (k == 0) tot = r.n + r.dn;
            s_re += r.re; s_ie += r.ie; s_ie1 += r.ie1; s_pe += r.pe; s_die += r.die;
            if (k < 5 || (k + 1) % 5 == 0) std::fprintf(stderr, "  %5zu  %6.0f  %.4f  %.4f  %.4f  %.4f  %.2f  %.2f  %.2f  %.2f  %.2f  %.2f  %.3f  %.3f  %.3f  %6.0f  %.4f  %.3f\n", k + 1, r.n, r.re / n, r.ie / n, r.ie1 / n, r.pe / n,
                D * r.dq1i / n, D * r.dq2i / n, D * r.dq1j / n, D * r.dq2j / n, D * r.dq1p / n, D * r.dq2p / n, r.du / n / 15.0, r.ifell / n, r.pfell / n, r.dn, r.die / dn, r.difell / dn); }
        tot = std::max(1.0, tot);
        std::fprintf(stderr, "PROBE %s sums per probe (%.0f probes): real, while the stretch went on %.3f   imagined over the same ticks %.3f   imagined with the command renewed every tick %.3f   the rule replayed over the sent commands %.3f   imagined over ticks after the stretch had ended %.3f\n",
                     c.label.c_str(), tot, s_re / tot, s_ie / tot, s_ie1 / tot, s_pe / tot, s_die / tot);
    }
    if (c.hanging && curve > 0) {
        size_t nb = 0; for (auto const& o : outs) nb = std::max(nb, o.hang.size());
        std::fprintf(stderr, "HANG %s: from hanging, no hand (%d seeds); height is (cos lean1 + cos lean2) / 2, -1 hanging, +1 upright\n"
                             "  from_s  to_s  mean_height  highest_seed_mean  share_both_above_horizontal  share_both_within_10deg  seeds_reaching_0.9\n", c.label.c_str(), c.seeds);
        for (int b = 0; b < curve; ++b) {
            const size_t a0 = nb * b / curve, a1 = nb * (b + 1) / curve; double h = 0, top = 0, n = 0, up = 0, ab = 0; int reach = 0;
            for (auto const& o : outs) { double t = -1; for (size_t k = a0; k < a1 && k < o.hang.size(); ++k) { h += o.hang[k].height; n += o.hang[k].n; up += o.hang[k].up; ab += o.hang[k].above; t = std::max(t, o.hang[k].top); } top += t / c.seeds; reach += t > 0.9; }
            n = std::max(1.0, n);
            std::fprintf(stderr, "  %6zu  %5zu  %+.3f  %+.3f  %.4f  %.4f  %d\n", a0 * 10, a1 * 10, h / n, top, ab / n, up / n, reach);
        }
    }
    if (c.o.surprise_z > 0) {
        int fired = 0; long total = 0;
        for (auto const& r : outs) { fired += !r.sur.empty(); total += static_cast<long>(r.sur.size()); }
        std::fprintf(stderr, "SURPRISE %s: started again in %d of %d seeds, %ld times in all; per seed (seconds into the run; last window in spreads):\n", c.label.c_str(), fired, c.seeds, total);
        for (int i = 0; i < c.seeds; ++i) { std::fprintf(stderr, "  seed %2d  z %+.2f ", i, outs[i].sur_z); for (double t : outs[i].sur) std::fprintf(stderr, " %.0f", t); if (c.o.model_set > 0) { std::fprintf(stderr, "   back:"); for (double t : outs[i].back) std::fprintf(stderr, " %.0f", t); std::fprintf(stderr, "   share at promotion:"); for (double t : outs[i].share) std::fprintf(stderr, " %.3f", t); std::fprintf(stderr, "   challenger/driving %.3f", std::exp(outs[i].ratio)); } std::fprintf(stderr, "\n"); }
    }
    if (c.late_hand > 0) {
        // While the hand waited: each time both links were within 45 degrees, by when it ended.  A pass through upright at
        // speed also counts, so the read-out is how long they stayed, not how often they came.
        const int nb = curve > 0 ? curve : 6; const double w = c.seconds / nb; double sw = 0; for (auto const& o : outs) sw += o.swing / c.seeds;
        std::fprintf(stderr, "RETURNS %s: share of acting time with the hand waiting %.3f\n  from_s  to_s  returns  median_s  p90_s  longest_s  of_0.5s_plus  of_1s_plus  of_2s_plus\n", c.label.c_str(), sw);
        for (int b = 0; b < nb; ++b) {
            std::vector<double> v;
            for (auto const& o : outs) for (auto const& e : o.rets) if (e.first >= b * w && e.first < (b + 1) * w + (b + 1 == nb ? 1.0 : 0.0)) v.push_back(e.second);
            int h = 0, k1 = 0, k2 = 0; for (double x : v) { h += x >= 0.5; k1 += x >= 1.0; k2 += x >= 2.0; }
            std::fprintf(stderr, "  %6.0f  %5.0f  %6zu  %.2f  %.2f  %.2f  %d  %d  %d\n", b * w, (b + 1) * w, v.size(), quantile(v, 0.5), quantile(v, 0.9), quantile(v, 1.0), h, k1, k2);
        }
    }
    if (curve > 0) {
        const double t0 = c.driver == "brain" && c.resume_dir.empty() ? c.babble : 0.0, w = (c.seconds - t0) / curve;
        std::fprintf(stderr, "CURVE %s: stretches by when they ended (%d seeds)\n  from_s  to_s  stretches  median_s  mean_s  seed_mean_worst  seed_mean_best  share_of_time_in_5s_plus\n", c.label.c_str(), c.seeds);
        for (int b = 0; b < curve; ++b) {
            std::vector<double> v, sm; double tall = 0, t5 = 0;
            for (auto const& o : outs) {
                double su = 0; int n = 0;
                for (auto const& e : o.ends) if (e.first > t0 + b * w && e.first <= t0 + (b + 1) * w + 1e-9) { v.push_back(e.second); su += e.second; ++n; tall += e.second; if (e.second >= 5.0) t5 += e.second; }
                sm.push_back(n ? su / n : 0.0);
            }
            double mean = 0; for (double x : v) mean += x; mean = v.empty() ? 0.0 : mean / v.size();
            std::fprintf(stderr, "  %6.0f  %5.0f  %6zu  %7.2f  %7.2f  %7.2f  %7.2f  %.3f\n", t0 + b * w, t0 + (b + 1) * w, v.size(), quantile(v, 0.5), mean, quantile(sm, 0.0), quantile(sm, 1.0), tall > 0 ? t5 / tall : 0.0);
        }
        // each seed's own curve: the mean stretch that ended in each part of the life
        std::fprintf(stderr, "SEEDS %s: mean stretch by when it ended, one row per seed\n", c.label.c_str());
        for (int k = 0; k < c.seeds; ++k) {
            std::fprintf(stderr, "  seed %3d ", c.seed_list[k]);
            for (int b = 0; b < curve; ++b) {
                double su = 0; int n = 0;
                for (auto const& e : outs[k].ends) if (e.first > t0 + b * w && e.first <= t0 + (b + 1) * w + 1e-9) { su += e.second; ++n; }
                std::fprintf(stderr, " %7.2f", n ? su / n : 0.0);
            }
            std::fprintf(stderr, "\n");
        }
    }
    for (double h : all) { n1 += h >= 1.0; n5 += h >= 5.0; }
    double mean = 0; for (double h : all) mean += h / std::max<size_t>(1, all.size());
    if (c.header) std::printf("label\tdriver\tseeds\tseconds\tbabble\thorizon\tblock\tcandidates\trefine\trate_mult\trate_given\tcoupling\tfreeze\tsent_accel\tvalue\tvalue_gamma\tvalue_weight\tvalue_keep\tvalue_doubt\tvalue_oracle\tvalue_from\tdisturbance\tstart_deg\tcap\ttap\ttap_every\t"
                              "stretches\tmedian_s\tmean_s\tp90_s\tlongest_s\tover_1s\tover_5s\tcapped\tlate_median_s\tlate_median_worst_seed\tlate_median_best_seed\tup_share\teffort\trule_err_deg\trate_scale\thash_seed0\n");
    std::printf("%s\t%s\t%d\t%g\t%g\t%d\t%d\t%d\t%d\t%g\t%g\t%d\t%d\t%d\t%d\t%g\t%g\t%g\t%g\t%g\t%d\t%g\t%g\t%g\t%g\t%g\t%zu\t%.2f\t%.2f\t%.2f\t%.2f\t%d\t%d\t%d\t%.2f\t%.2f\t%.2f\t%.3f\t%.2f\t%.3f\t%.1f\t%016llx\n",
                c.label.c_str(), c.driver.c_str(), c.seeds, c.seconds, c.babble, c.o.horizon, c.o.block, c.o.candidates, c.o.refine, c.o.rate_mult, c.o.rate_given,
                c.o.coupling ? 1 : 0, c.o.freeze ? 1 : 0, c.o.sent_accel ? 1 : 0, c.o.value ? 1 : 0, c.o.value_gamma, c.o.value_weight, c.o.value_keep, c.o.value_doubt, c.oracle, c.o.value_from, c.disturbance, c.start_deg, c.cap, c.tap, c.tap_every,
                all.size(), quantile(all, 0.5), mean, quantile(all, 0.9), quantile(all, 1.0), n1, n5, capped,
                quantile(late, 0.5), quantile(seed_late, 0.0), quantile(seed_late, 1.0), up, effort, err, rs,
                static_cast<unsigned long long>(outs.empty() ? 0 : outs[0].hash));
    return 0;
}
