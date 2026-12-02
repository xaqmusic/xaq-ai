#pragma once
// THE STOPPED SWING RAISES THE NEXT (2026-11-30).  Off by default (step_m 0): nothing is tracked, nothing is counted, the
// executor reads a raise of 0 and never adds it -- the build is byte-identical.
//
// The robot at block 2 (lineage circuit3, lap A, 2026-11-30; operator: "the front legs never lifted high enough to clear the
// first block so they kept pushing the robot back ... stepping higher when expected progress is not made makes sense for the
// front legs ... the robot has to figure out if it's traversable"): the front swings were planned 30-37 mm over the floor at
// a ~30 mm block, and nothing turned a stopped swing into a higher one.  The crossings of 2026-11-24/25 began with a swing that
// cleared the edge by chance; the terrain memory raised every later swing there from touches on top.
//
// The prediction: a front swing goes through free air -- it draws the current, takes the time and shakes the body as the
// body's own free front swings do.  The error, judged per swing at its touch (the step energy closes tail_s later):
//   current  the peak of the servo current over the lift, swing and lowering, less its stance level before the lift,
//            above cur_ratio x its running median over free swings (never under cur_min_a: the sensor's resolution);
//   time     the go-to-touch time above dur_ratio x its running median;
//   shake    StepEnergy's mean square for the step over its stance baseline, above en_ratio x its running median.
// Any one of the three is a stopped swing (offline on 16 circuit bouts, 2026-11-30 evening: the three together flag about half
// of the swings that met a block face and 6-10 % of free swings; no one channel does).  The medians are the body's own (sign
// estimators, multiplicative); they are seeded by the median of the first `warm` swings (judged by none) and do not learn from
// a flagged swing.  They are kept in two classes, unraised and raised swings, and a swing is judged within its own class.
// The response: that leg's next swings are raised by step_m, up to max_m; a swing nothing flagged lowers the raise by decay x
// step_m (the witnesses see about half of the stops, so the raise climbs at a face and falls away on a floor).  A toe that
// lands climb_m or more above where it lifted has CLIMBED: the face was traversable at that height, and its raise returns to
// 0.  THE REACH: a raised lift that times out short of its target has found the leg's reach at that pose (the executor caps the
// leg's raise at what the IK delivered, face_cap_); the time witness judges the step's time LESS the time the raise itself adds,
// and not at all for a lift that fell short (the first bench run: raised lifts waited out their timeouts, the time witness took
// the wait for a stop and raised them again).  A stop flagged at the full raise or the reach is counted as REFUSED: not
// traversable within this leg's reach (an instrument for now: nothing reads it).
// WHY PER LEG AND NOT A PLACE IN THE MEMORY.  At the face the stepper's odometry ran on (19 cm counted against a still body,
// ledger 2026-11-30 evening): a stop written at a remembered place would slide away from the toe at the rate the error grows.
// The raise rides with the leg, and the leg is at the face.  And a stop is never written into the terrain memory as ground:
// the catch written as ground made a phantom floor (ledger 2026-11-24).
// THE HOLD (2026-12-01; hold_n 0 = off, the climb clears the raise as above).  The robot at the second block face of circuit4 lap B
// (2026-12-01): the front-left toe climbed onto the block at a 3.5 cm raise, its raise returned to 0, the body did not follow,
// and the toe's next swings set it down on the floor again in front of the face -- which it met from no raise, flagged up
// from 1 cm, climbed, and was cleared again, four times in one bout.  A front climb says the face is traversable at that
// height, not that the body is over it.  With the hold on, a raised front leg that climbs KEEPS its raise: its next hold_n
// unflagged swings do not lower it (a flagged one still raises it), and it is released -- returned to 0 -- when a leg it does
// not judge (a rear leg) climbs: the body is crossing.  A hold that runs out its swings decays as before.
// Witnesses NOT used: the body's attitude (it fires on the backward tip, 2026-11-25), the toe's own pad and the stepper's
// odometry over the step (chance at the face, 2026-11-30).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include "ogma/modules/stepper/StepperPersist.hpp"

namespace ogma::stepper {

struct FaceRaise {
    // params
    double step_m_ = 0.0;        // 0 = off
    double max_m_ = 0.04, decay_ = 0.25, climb_m_ = 0.015;
    double cur_ratio_ = 4.0, cur_min_a_ = 0.15, dur_ratio_ = 1.6, en_ratio_ = 8.0, eta_ = 0.05;
    int hold_n_ = 0;               // the hold: unflagged swings a climbed raise survives until a rear leg climbs (0 = off)
    int warm_ = 9; int legs_ = 3;   // the legs it judges and raises, a bit mask in the stepper's order (3 = the two front legs)
    double cur_tau_ticks_ = 3.0, stance_tau_ticks_ = 50.0; int wait_ticks_ = 100;
    bool on() const { return step_m_ > 0.0; }
    bool covers(int leg) const { return leg >= 0 && leg < 4 && ((legs_ >> leg) & 1); }

    // learned (carried): the free swings' running medians [current rise (A), time (s), shake (x stance)] and their warm-ups, in two
    // classes -- [0] unraised swings, [1] raised ones: a raised swing is judged against what raised swings do (it takes longer and
    // shakes the body more because it is raised; judged against unraised swings the response fed its own witnesses, 2026-11-30)
    std::array<std::array<double, 3>, 2> medc_{}; std::array<int64_t, 2> nc_{}; std::vector<std::array<double, 3>> wb0_, wb1_;
    // books (carried)
    int64_t judged_ = 0, flagged_ = 0, by_cur_ = 0, by_dur_ = 0, by_en_ = 0, climbs_ = 0, climbs_raised_ = 0, dropped_ = 0, no_energy_ = 0;
    std::array<int64_t, 4> refused_{}, flags_leg_{};
    int64_t holds_ = 0, releases_ = 0, hold_expired_ = 0;   // climbs that held their raise; holds released by a rear climb; holds that ran out
    double last_di_ = 0.0, last_dur_ = 0.0, last_en_ = -1.0; int last_flags_ = 0; int last_leg_ = -1;
    // episode: the raise per leg, the current's filters, the swing under way
    std::array<double, 4> raise_{};
    std::array<int, 4> hold_left_{}; std::array<double, 4> h_lift_{};   // the hold's swings left per leg; every leg's last lift-off height
    bool have_i_ = false; double i_f_ = 0.0, i_st_ = 0.0;
    int64_t seq_ = 0; bool was_air_ = false; int leg_ = -1; int stage_ = 0;   // 0 none, 1 in the air, 2 landed (waiting for its energy)
    int64_t t0_ = 0, t_land_ = 0, e_steps0_ = 0; double i_pre_ = 0.0, peak_ = 0.0, h0_ = 0.0, dur_ = 0.0, di_ = 0.0; bool short_ = false; double cap_ = 1.0; int cls_ = 0;

    void sample(double amps) {
        if (!have_i_) { i_f_ = amps; i_st_ = amps; have_i_ = true; return; }
        i_f_ += (amps - i_f_) / std::max(1.0, cur_tau_ticks_);
    }
    // one tick, after the executor's step and the step energy's observation.  air: a leg is lifting, swinging or lowering;
    // ex_leg: that leg; h_from: the gravity height of the toe's lift-off point (read on the first air tick); out_seq: the
    // executor's outcome count (a step touched down when it moves on: out_leg, out_touched, h_land = the gravity height of its landing); e_steps / e_leg / e_ms /
    // e_base: the step energy's closed windows, the last one's leg, mean square and the stance baseline; idle: the stepper is idle.
    void observe(int64_t tick, bool idle, bool air, int ex_leg, double h_from, int64_t out_seq, int out_leg, bool out_touched, double h_land,
                 int64_t e_steps, int e_leg, double e_ms, double e_base, double dt, bool short_lift = false, double raise_dt = 0.0, double cap = 1.0) {
        if (!on()) return;
        const bool landed = out_seq != seq_; seq_ = out_seq;
        if (!air && have_i_) i_st_ += (i_f_ - i_st_) / std::max(1.0, stance_tau_ticks_);   // the stance's current level
        if (idle) { if (stage_ != 0) ++dropped_; stage_ = 0; was_air_ = false; return; }
        if (stage_ == 2) {   // a landed swing waits for its step energy (the window closes tail_s after the touch, or at the next lift)
            if (e_steps != e_steps0_ && e_leg == leg_) judge(e_base > 1e-12 ? e_ms / e_base : -1.0, false);
            else if (tick - t_land_ > wait_ticks_ || (air && !was_air_)) judge(-1.0, true);   // it never came (no IMU): judged without it
        }
        // the hold's release: a leg it does not judge (a rear leg) landed climb_m above its lift-off -- the body is crossing
        if (hold_n_ > 0 && landed && out_touched && out_leg >= 0 && out_leg < 4 && !covers(out_leg) && h_land - h_lift_[size_t(out_leg)] >= climb_m_) {
            bool any = false;
            for (size_t l = 0; l < 4; ++l) if (hold_left_[l] > 0) { hold_left_[l] = 0; raise_[l] = 0.0; any = true; }
            if (any) ++releases_;
        }
        // a step goes: a new swing, or the same step's re-lift (a hang or a stall's back-off set the toe down without a touch)
        if (air && !was_air_) {
            if (ex_leg >= 0 && ex_leg < 4) h_lift_[size_t(ex_leg)] = h_from;
            if (stage_ == 1 && ex_leg != leg_) { ++dropped_; stage_ = 0; }
            if (stage_ == 0 && covers(ex_leg)) {
                stage_ = 1; leg_ = ex_leg; t0_ = tick; i_pre_ = i_st_; peak_ = i_f_; h0_ = h_from; e_steps0_ = e_steps;
            }
        }
        was_air_ = air;
        if (stage_ == 1 && air && have_i_) peak_ = std::max(peak_, i_f_);
        if (stage_ == 1 && landed && out_leg == leg_) {
            dur_ = std::max(0.0, double(tick - t0_) * dt - raise_dt); di_ = have_i_ ? peak_ - i_pre_ : 0.0;   // the time less what the raise itself adds
            short_ = short_lift; cap_ = cap; cls_ = raise_dt > 0.0 ? 1 : 0;
            if (out_touched && h_land - h0_ >= climb_m_) {   // climbed: the face was traversable at this height
                ++climbs_; if (raise_[size_t(leg_)] > 0.0) ++climbs_raised_;
                if (hold_n_ > 0 && raise_[size_t(leg_)] > 0.0) { if (hold_left_[size_t(leg_)] == 0) ++holds_; hold_left_[size_t(leg_)] = hold_n_; }   // held until the body crosses
                else raise_[size_t(leg_)] = 0.0;
                stage_ = 0; last_leg_ = leg_; last_flags_ = 8;
                return;
            }
            stage_ = 2; t_land_ = tick;
        }
    }

private:
    void judge(double en, bool no_energy) {
        stage_ = 0; ++judged_; if (no_energy) ++no_energy_;
        const size_t l = size_t(leg_);
        const std::array<double, 3> v{std::max(0.0, di_), dur_, en};
        last_di_ = di_; last_dur_ = dur_; last_en_ = en; last_leg_ = leg_; last_flags_ = 0;
        const size_t k = size_t(cls_); auto& med_ = medc_[k]; auto& n_ = nc_[k]; auto& warm_buf_ = k ? wb1_ : wb0_;
        if (n_ < warm_) {   // the class's warm-up: no judgement, the raise held; the medians are seeded by the first swings' medians
            warm_buf_.push_back(v); ++n_;
            if (n_ == warm_) {
                for (size_t c = 0; c < 3; ++c) {
                    std::vector<double> xs; for (auto const& w : warm_buf_) if (w[c] >= 0.0) xs.push_back(w[c]);
                    if (xs.empty()) continue;
                    std::nth_element(xs.begin(), xs.begin() + long(xs.size() / 2), xs.end()); med_[c] = xs[xs.size() / 2];
                }
                warm_buf_.clear();
            }
            return;
        }
        const bool f_cur = have_i_ && v[0] > std::max(cur_min_a_, cur_ratio_ * med_[0]);
        const bool f_dur = !short_ && med_[1] > 0.0 && v[1] > dur_ratio_ * med_[1];   // a raised lift short of its reach is the raise's own cost, not a stop
        const bool f_en = v[2] >= 0.0 && med_[2] > 0.0 && v[2] > en_ratio_ * med_[2];
        last_flags_ = (f_cur ? 1 : 0) | (f_dur ? 2 : 0) | (f_en ? 4 : 0);
        if (last_flags_) {
            ++flagged_; ++flags_leg_[l]; if (f_cur) ++by_cur_; if (f_dur) ++by_dur_; if (f_en) ++by_en_;
            const double lim = std::min(max_m_, cap_);   // the leg's reach, as its last raised lift showed it
            if (raise_[l] >= lim - 1e-9) ++refused_[l];
            raise_[l] = std::min(lim, raise_[l] + step_m_);
            return;
        }
        if (hold_left_[l] > 0) { if (--hold_left_[l] == 0) ++hold_expired_; }   // a held raise does not decay until its swings run out
        else raise_[l] = std::max(0.0, raise_[l] - decay_ * step_m_);
        ++n_;
        for (size_t c = 0; c < 3; ++c) {
            if (v[c] < 0.0) continue;
            if (med_[c] <= 0.0) { med_[c] = v[c]; continue; }
            med_[c] *= v[c] > med_[c] ? 1.0 + eta_ : 1.0 - eta_;
        }
    }

public:
    // snapshot: the medians and the books are learned; the raise (it belongs to the face the body is at) and the swing under
    // way are the episode
    void save(nlohmann::json& keep, nlohmann::json& ep) const {
        SP_PUT(keep, medc_); SP_PUT(keep, nc_); SP_PUT(keep, wb0_); SP_PUT(keep, wb1_);
        SP_PUT(keep, judged_); SP_PUT(keep, flagged_); SP_PUT(keep, by_cur_); SP_PUT(keep, by_dur_); SP_PUT(keep, by_en_); SP_PUT(keep, climbs_); SP_PUT(keep, climbs_raised_);
        SP_PUT(keep, dropped_); SP_PUT(keep, no_energy_); SP_PUT(keep, refused_); SP_PUT(keep, flags_leg_);
        if (hold_n_ > 0) { SP_PUT(keep, holds_); SP_PUT(keep, releases_); SP_PUT(keep, hold_expired_); SP_PUT(ep, hold_left_); SP_PUT(ep, h_lift_); }
        SP_PUT(keep, last_di_); SP_PUT(keep, last_dur_); SP_PUT(keep, last_en_); SP_PUT(keep, last_flags_); SP_PUT(keep, last_leg_);
        SP_PUT(ep, raise_); SP_PUT(ep, seq_); SP_PUT(ep, have_i_); SP_PUT(ep, i_f_); SP_PUT(ep, i_st_); SP_PUT(ep, was_air_); SP_PUT(ep, leg_); SP_PUT(ep, stage_);
        SP_PUT(ep, t0_); SP_PUT(ep, t_land_); SP_PUT(ep, e_steps0_); SP_PUT(ep, i_pre_); SP_PUT(ep, peak_); SP_PUT(ep, h0_); SP_PUT(ep, dur_); SP_PUT(ep, di_); SP_PUT(ep, short_); SP_PUT(ep, cap_); SP_PUT(ep, cls_);
    }
    void load(const nlohmann::json& keep, const nlohmann::json* ep) {
        SP_GET(keep, medc_); SP_GET(keep, nc_); SP_GET(keep, wb0_); SP_GET(keep, wb1_);
        SP_GET(keep, judged_); SP_GET(keep, flagged_); SP_GET(keep, by_cur_); SP_GET(keep, by_dur_); SP_GET(keep, by_en_); SP_GET(keep, climbs_); SP_GET(keep, climbs_raised_);
        SP_GET(keep, dropped_); SP_GET(keep, no_energy_); SP_GET(keep, refused_); SP_GET(keep, flags_leg_);
        SP_GET(keep, holds_); SP_GET(keep, releases_); SP_GET(keep, hold_expired_);
        SP_GET(keep, last_di_); SP_GET(keep, last_dur_); SP_GET(keep, last_en_); SP_GET(keep, last_flags_); SP_GET(keep, last_leg_);
        if (!ep) return;
        SP_GET(*ep, hold_left_); SP_GET(*ep, h_lift_);
        SP_GET(*ep, raise_); SP_GET(*ep, seq_); SP_GET(*ep, have_i_); SP_GET(*ep, i_f_); SP_GET(*ep, i_st_); SP_GET(*ep, was_air_); SP_GET(*ep, leg_); SP_GET(*ep, stage_);
        SP_GET(*ep, t0_); SP_GET(*ep, t_land_); SP_GET(*ep, e_steps0_); SP_GET(*ep, i_pre_); SP_GET(*ep, peak_); SP_GET(*ep, h0_); SP_GET(*ep, dur_); SP_GET(*ep, di_); SP_GET(*ep, short_); SP_GET(*ep, cap_); SP_GET(*ep, cls_);
    }
};

} // namespace ogma::stepper
