#pragma once
// Two SHADOW instruments of the stepper (2026-11-23).  Both count and move nothing; both are off by default (byte-identical,
// and the default diag is unchanged).  Header-only, so a run's log can be replayed through the same code (the robot's
// three stepper runs of 2026-11-22/23 were: tools in ~/xaq_robot_runs/analysis_20261123).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "ogma/modules/stepper/StepperCommon.hpp"
#include "ogma/modules/stepper/StepperPersist.hpp"

namespace ogma::stepper {

// THE STALL SENSE (operator, 2026-11-23, after the robot's run over 35 mm blocks: "the rear legs had a tendency to hang on
// the block ledge when attempting to lift and swing; you will see the large current draw during those events; since only one
// leg swings at a time, that stuck condition should be detectable via current").  The run: the servo-branch current while
// the stepper moves the legs has a median of 0.3 A in every phase and a 99th percentile under 1 A; a rear leg jammed under a
// ledge drew 2-3 A for 0.5-12 s, seven times, and the pad-based hung-toe rule saw one of the seven.
// The prediction: a leg moved through free air draws the free-move current.  The free-move current is the body's own: the
// running median of the filtered current over the ticks the stepper moves the legs (a sign estimator, multiplicative, so it
// has no scale of its own; it does not learn from a sample above the threshold, nor during an episode).  The error: the
// filtered current at ratio x that median, held `ticks` in a row.  One episode is one stall (a dwell is one observation),
// booked to the leg and phase in which its run began, and it ends when the current is back under half the threshold.
// An episode that outlasts max_ticks is not a stall but a changed body (a load, a supply): it closes and the median is
// learned afresh, so the sense cannot stay on for ever.
struct StallSense {
    double ratio_ = 0.0;        // 0 = off
    int ticks_ = 10; double tau_ticks_ = 10.0; double eta_ = 0.0005; int warm_ = 250; int max_ticks_ = 1500;
    bool have_ = false; double i_ = 0.0;                 // the latest sample (A)
    double i_f_ = 0.0; double med_ = 0.0; int64_t n_ = 0;   // the filtered current, its running median, the ticks learned from
    int run_ = 0; int run_leg_ = -1; int run_ph_ = 0; bool on_ = false; int ep_ticks_ = 0;
    std::array<int64_t, 12> by_{};     // episodes by [leg x (lift, swing, lower)], the leg in the stepper's order
    std::array<int64_t, 4> shift_{};   // episodes that began in a shift, by the leg whose turn it was
    int64_t episodes_ = 0; int64_t ticks_on_ = 0; int64_t relearns_ = 0; double peak_last_ = 0.0; int last_leg_ = -1; int last_ph_ = -1;
    bool on() const { return ratio_ > 0.0; }
    void sample(double a) { if (!have_) i_f_ = a; i_ = a; have_ = true; }
    // one tick.  moving: the stepper is in Shift, Lift, Swing or Lower.  ph: 0 shift, 1 lift, 2 swing, 3 lower.
    void step(bool moving, int ph, int leg) {
        if (!on() || !have_) return;
        i_f_ += (i_ - i_f_) / std::max(1.0, tau_ticks_);
        if (!moving) { on_ = false; run_ = 0; return; }
        if (on_) {
            peak_last_ = std::max(peak_last_, i_f_); ++ticks_on_; ++ep_ticks_;
            if (i_f_ < 0.5 * ratio_ * med_) { on_ = false; run_ = 0; }
            else if (ep_ticks_ > max_ticks_) { on_ = false; run_ = 0; n_ = 0; med_ = 0.0; ++relearns_; }
            return;
        }
        ++n_;
        if (n_ <= warm_) { med_ += (i_f_ - med_) / double(n_); run_ = 0; return; }   // the first seconds: the mean stands in for the median
        const double thr = ratio_ * med_;
        if (i_f_ <= thr) { med_ *= i_f_ > med_ ? 1.0 + eta_ : 1.0 - eta_; run_ = 0; return; }
        if (run_ == 0) { run_leg_ = leg; run_ph_ = ph; }
        if (++run_ < ticks_) return;
        on_ = true; ++episodes_; ticks_on_ += run_; ep_ticks_ = run_; peak_last_ = i_f_; last_leg_ = run_leg_; last_ph_ = run_ph_;
        if (run_leg_ >= 0 && run_leg_ < 4) { if (run_ph_ >= 1 && run_ph_ <= 3) ++by_[size_t(3 * run_leg_ + run_ph_ - 1)]; else ++shift_[size_t(run_leg_)]; }
    }
    // snapshot (2026-11-28): the free-move median is learned, the episode books are kept; the current filter and a run or an
    // episode under way are the episode (the latest sample is refilled by the bus replay)
    void save(nlohmann::json& keep, nlohmann::json& ep) const {
        SP_PUT(keep, med_); SP_PUT(keep, n_);
        SP_PUT(keep, by_); SP_PUT(keep, shift_); SP_PUT(keep, episodes_); SP_PUT(keep, ticks_on_); SP_PUT(keep, relearns_); SP_PUT(keep, peak_last_); SP_PUT(keep, last_leg_); SP_PUT(keep, last_ph_);
        SP_PUT(ep, have_); SP_PUT(ep, i_); SP_PUT(ep, i_f_); SP_PUT(ep, run_); SP_PUT(ep, run_leg_); SP_PUT(ep, run_ph_); SP_PUT(ep, on_); SP_PUT(ep, ep_ticks_);
    }
    void load(const nlohmann::json& keep, const nlohmann::json* ep) {
        SP_GET(keep, med_); SP_GET(keep, n_);
        SP_GET(keep, by_); SP_GET(keep, shift_); SP_GET(keep, episodes_); SP_GET(keep, ticks_on_); SP_GET(keep, relearns_); SP_GET(keep, peak_last_); SP_GET(keep, last_leg_); SP_GET(keep, last_ph_);
        if (!ep) return;
        SP_GET(*ep, have_); SP_GET(*ep, i_); SP_GET(*ep, i_f_); SP_GET(*ep, run_); SP_GET(*ep, run_leg_); SP_GET(*ep, run_ph_); SP_GET(*ep, on_); SP_GET(*ep, ep_ticks_);
    }
};

// THE PLANTED CORNER'S SAG (2026-11-23).  The touch hold (StepExecutor, 2026-11-22) keeps a landed toe as bearing while its
// pad is silent, because on the robot a silent pad is not lost contact.  It is right on a flat floor; on blocks and stairs a
// held toe can really be off the ground, and the hold then counts a support that is not there.  What would show it:
// The prediction: a planted toe holds its corner up while another leg is in the air.  The error: the body point above a
// planted toe falls (from the up vector alone, x (ux - ux0) + z (uz - uz0), the reference taken on the first tick of the
// other leg's lift -- the lift touch's measure with the sign turned).  With one leg up the body can only turn about the line
// through two planted toes, so the corners on that line stay and a planted corner that falls is the one that carried nothing.
// The window is the lift and the swing: the lowering toe presses the ground and moves the body itself.  The up vector is
// read through a filter of `ticks` ticks, and a step's measure for a corner is the largest fall the filtered attitude showed.
// The instrument grades itself: each planted toe is classed by its own pad when the lift began (reading: contact is known;
// silent: the hold's case), and the falls of the reading toes are the measure's noise floor on this body (the robot's three
// stepper runs replayed, flat floor and blocks: a corner with a reading pad rocks by 5-10 mm at the 95th percentile, so only
// a loss well above that can show).  It books, per leg and class, the observations, the summed and the largest fall, and
// the observations at thr_m or more; for the silent class also those whose pad read during the step (the body came down on
// the toe); per class, a histogram of the falls (edges kSagEdges), so a threshold can be read from a run afterwards; and
// the lifted corner's own fall (the weight the three did not carry) beside them.
struct SagSense {
    static constexpr int kBins = 7;
    static constexpr std::array<double, 6> kSagEdges{0.0025, 0.005, 0.010, 0.015, 0.020, 0.030};   // m
    double thr_m_ = 0.0;   // 0 = off
    int ticks_ = 5;
    bool active_ = false; bool have_up_ = false; int leg_ = -1;
    std::array<double, 3> up_f_{0.0, 1.0, 0.0}; std::array<double, 3> up0_{};
    std::array<double, 4> x_{}; std::array<double, 4> z_{}; std::array<double, 4> sag_{}; std::array<double, 4> peak_{};
    std::array<bool, 4> pad_{}; std::array<bool, 4> woke_{};
    std::array<int64_t, 4> n_pad_{}; std::array<int64_t, 4> n_sil_{}; std::array<int64_t, 4> fire_pad_{}; std::array<int64_t, 4> fire_sil_{};
    std::array<int64_t, 4> woke_sil_{}; std::array<int64_t, 4> fire_woke_{}; std::array<int64_t, 4> n_lift_{};
    std::array<double, 4> sum_pad_{}; std::array<double, 4> sum_sil_{}; std::array<double, 4> max_pad_{}; std::array<double, 4> max_sil_{};
    std::array<double, 4> sum_lift_{}; std::array<double, 4> max_lift_{};
    std::array<int64_t, kBins> hist_pad_{}; std::array<int64_t, kBins> hist_sil_{}; std::array<int64_t, kBins> hist_lift_{};
    bool on() const { return thr_m_ > 0.0; }
    static int bin(double v) { int b = 0; while (b < kBins - 1 && v >= kSagEdges[size_t(b)]) ++b; return b; }
    // every tick: the attitude through its filter
    void track(const std::array<double, 3>& up) {
        if (!have_up_) { up_f_ = up; have_up_ = true; return; }
        for (int k = 0; k < 3; ++k) up_f_[size_t(k)] += (up[size_t(k)] - up_f_[size_t(k)]) / double(std::max(1, ticks_));
    }
    // the first tick of leg's lift: the toes' places (body frame) and each pad's reading
    void start(int leg, const std::array<Vec3f, 4>& toes, const std::array<bool, 4>& pad) {
        active_ = true; leg_ = leg; up0_ = up_f_; pad_ = pad;
        for (int i = 0; i < 4; ++i) { x_[size_t(i)] = toes[size_t(i)].x; z_[size_t(i)] = toes[size_t(i)].z; sag_[size_t(i)] = 0.0; peak_[size_t(i)] = 0.0; woke_[size_t(i)] = false; }
    }
    // one tick of the lift or the swing: each pad's reading now
    void push(const std::array<bool, 4>& pad) {
        if (!active_) return;
        for (int i = 0; i < 4; ++i) {
            const double s = -(x_[size_t(i)] * (up_f_[0] - up0_[0]) + z_[size_t(i)] * (up_f_[2] - up0_[2]));
            sag_[size_t(i)] = s; peak_[size_t(i)] = std::max(peak_[size_t(i)], s);
            if (i != leg_ && !pad_[size_t(i)] && pad[size_t(i)]) woke_[size_t(i)] = true;
        }
    }
    // the swing has ended (the toe is on its way down, or the stepper took another decision): the books
    void finish() {
        if (!active_) return;
        active_ = false;
        for (int i = 0; i < 4; ++i) {
            const size_t k = size_t(i); const double p = peak_[k]; const bool fired = p >= thr_m_;
            if (i == leg_) { ++n_lift_[k]; sum_lift_[k] += p; max_lift_[k] = std::max(max_lift_[k], p); ++hist_lift_[size_t(bin(p))]; continue; }
            if (pad_[k]) { ++n_pad_[k]; sum_pad_[k] += p; max_pad_[k] = std::max(max_pad_[k], p); ++hist_pad_[size_t(bin(p))]; if (fired) ++fire_pad_[k]; }
            else { ++n_sil_[k]; sum_sil_[k] += p; max_sil_[k] = std::max(max_sil_[k], p); ++hist_sil_[size_t(bin(p))]; if (fired) ++fire_sil_[k]; if (woke_[k]) ++woke_sil_[k]; if (fired && woke_[k]) ++fire_woke_[k]; }
        }
        leg_ = -1;
    }
    void drop() { active_ = false; leg_ = -1; }   // the stepper went idle mid-step: the observation is not booked
    // snapshot (2026-11-28): the books are kept; the attitude filter and the step under observation are the episode
    void save(nlohmann::json& keep, nlohmann::json& ep) const {
        SP_PUT(keep, n_pad_); SP_PUT(keep, n_sil_); SP_PUT(keep, fire_pad_); SP_PUT(keep, fire_sil_); SP_PUT(keep, woke_sil_); SP_PUT(keep, fire_woke_); SP_PUT(keep, n_lift_);
        SP_PUT(keep, sum_pad_); SP_PUT(keep, sum_sil_); SP_PUT(keep, max_pad_); SP_PUT(keep, max_sil_); SP_PUT(keep, sum_lift_); SP_PUT(keep, max_lift_);
        SP_PUT(keep, hist_pad_); SP_PUT(keep, hist_sil_); SP_PUT(keep, hist_lift_);
        SP_PUT(ep, active_); SP_PUT(ep, have_up_); SP_PUT(ep, leg_); SP_PUT(ep, up_f_); SP_PUT(ep, up0_); SP_PUT(ep, x_); SP_PUT(ep, z_); SP_PUT(ep, sag_); SP_PUT(ep, peak_); SP_PUT(ep, pad_); SP_PUT(ep, woke_);
    }
    void load(const nlohmann::json& keep, const nlohmann::json* ep) {
        SP_GET(keep, n_pad_); SP_GET(keep, n_sil_); SP_GET(keep, fire_pad_); SP_GET(keep, fire_sil_); SP_GET(keep, woke_sil_); SP_GET(keep, fire_woke_); SP_GET(keep, n_lift_);
        SP_GET(keep, sum_pad_); SP_GET(keep, sum_sil_); SP_GET(keep, max_pad_); SP_GET(keep, max_sil_); SP_GET(keep, sum_lift_); SP_GET(keep, max_lift_);
        SP_GET(keep, hist_pad_); SP_GET(keep, hist_sil_); SP_GET(keep, hist_lift_);
        if (!ep) return;
        SP_GET(*ep, active_); SP_GET(*ep, have_up_); SP_GET(*ep, leg_); SP_GET(*ep, up_f_); SP_GET(*ep, up0_); SP_GET(*ep, x_); SP_GET(*ep, z_); SP_GET(*ep, sag_); SP_GET(*ep, peak_); SP_GET(*ep, pad_); SP_GET(*ep, woke_);
    }
};

} // namespace ogma::stepper
