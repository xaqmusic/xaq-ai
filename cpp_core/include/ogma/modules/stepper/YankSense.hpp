#pragma once
// THE YANK (2026-11-24).  Off by default (ratio 0): nothing is tracked, nothing is counted, the build is byte-identical.
//
// The robot over block 2 (missions 2026-11-24): a rear toe swung into the block's ledge and the body was pulled back --
// 16.3 deg nose-up and 14.8 deg of roll at 1.69 A, 8.7 deg at 2.10 A, where a free swing of that leg draws 0.35-0.49 A
// (operator: "the left rear leg got caught on the ledge; you should see the IMU register the shift backward when it
// attempted the swing").  An earlier block run (2026-11-22) had seen the jams in the current and not in the IMU (three feet
// planted, the body held): so the error is either witness.
//
// The prediction: while a toe swings through free air the body does not move -- the support moved during the lift, before
// the swing began.  The error: the change of the body's attitude since the swing began (the up vector through a filter of
// `ticks`, the angle between now and the swing's first tick), against what free swings show on this body: `ratio` x the
// running median of the free swings' peaks (a sign estimator, multiplicative, so it has no scale of its own; the first
// `warm` swings use their mean), never under `min_deg`.  Held `ticks` in a row it is a yank.  The stall sense (the servo
// current on the moving leg) is the second witness.  A swing that fired does not teach the median.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "ogma/modules/stepper/StepperPersist.hpp"

namespace ogma::stepper {

struct YankSense {
    double ratio_ = 0.0;       // 0 = off
    double min_deg_ = 3.0;     // the threshold never falls under this (a still body's median is near 0)
    int ticks_ = 3;            // the attitude's filter, and the run that makes a yank
    double eta_ = 0.05;        // the median's multiplicative step per free swing
    int warm_ = 8;             // free swings before the median takes over from the mean
    bool active_ = false; bool have_up_ = false; bool fired_ = false;
    std::array<double, 3> up_f_{0.0, 1.0, 0.0}; std::array<double, 3> up0_{};
    double now_deg_ = 0.0, peak_ = 0.0, med_ = 0.0; int run_ = 0; int64_t n_ = 0;
    bool on() const { return ratio_ > 0.0; }
    double threshold() const { return std::max(min_deg_, ratio_ * med_); }

    void track(const std::array<double, 3>& up) {
        if (!have_up_) { up_f_ = up; have_up_ = true; return; }
        for (int k = 0; k < 3; ++k) up_f_[size_t(k)] += (up[size_t(k)] - up_f_[size_t(k)]) / double(std::max(1, ticks_));
    }
    void start() { active_ = true; fired_ = false; up0_ = up_f_; now_deg_ = 0.0; peak_ = 0.0; run_ = 0; }
    // one tick of the swing: true on the tick the attitude error becomes a yank
    bool push() {
        if (!active_) return false;
        const double a = up_f_[0] * up0_[0] + up_f_[1] * up0_[1] + up_f_[2] * up0_[2];
        const double na = std::sqrt(up_f_[0] * up_f_[0] + up_f_[1] * up_f_[1] + up_f_[2] * up_f_[2]) * std::sqrt(up0_[0] * up0_[0] + up0_[1] * up0_[1] + up0_[2] * up0_[2]);
        now_deg_ = std::acos(std::clamp(a / std::max(1e-9, na), -1.0, 1.0)) * 57.29577951308232;
        peak_ = std::max(peak_, now_deg_);
        if (fired_) return false;
        run_ = now_deg_ > threshold() ? run_ + 1 : 0;
        if (run_ >= ticks_) { fired_ = true; return true; }
        return false;
    }
    void mark_fired() { fired_ = true; }   // the other witness fired: this swing does not teach the median either
    // the swing ended (lowering, a new decision, or the re-lift after a yank)
    void finish() {
        if (!active_) return;
        active_ = false;
        if (fired_) return;
        ++n_;
        if (n_ <= warm_) { med_ += (peak_ - med_) / double(n_); return; }
        med_ *= peak_ > med_ ? 1.0 + eta_ : 1.0 - eta_;
    }
    void drop() { active_ = false; }
    // snapshot (2026-11-28): the free swings' median is learned; the swing under way is the episode
    void save(nlohmann::json& keep, nlohmann::json& ep) const {
        SP_PUT(keep, med_); SP_PUT(keep, n_);
        SP_PUT(ep, active_); SP_PUT(ep, have_up_); SP_PUT(ep, fired_); SP_PUT(ep, up_f_); SP_PUT(ep, up0_); SP_PUT(ep, now_deg_); SP_PUT(ep, peak_); SP_PUT(ep, run_);
    }
    void load(const nlohmann::json& keep, const nlohmann::json* ep) {
        SP_GET(keep, med_); SP_GET(keep, n_);
        if (!ep) return;
        SP_GET(*ep, active_); SP_GET(*ep, have_up_); SP_GET(*ep, fired_); SP_GET(*ep, up_f_); SP_GET(*ep, up0_); SP_GET(*ep, now_deg_); SP_GET(*ep, peak_); SP_GET(*ep, run_);
    }
};

} // namespace ogma::stepper
