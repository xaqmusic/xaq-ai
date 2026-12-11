#pragma once
// ============================================================================
// StepEnergy — the energy in the body's forward acceleration, per step (read by LiftMargin source 2 when it is on)
// ============================================================================
// Operator, 2026-11-26: "the error our stepper needs to reduce is the energy in this acceleration" -- a perfect rear step
// is almost noise-free; a backward yank (a rear leg failing to clear) and a backward tilt (the weight not forward enough
// before a rear lift) are loud. The forward linear acceleration (the body's +z specific force less gravity along +z, from
// the IMU and the body's up), low-passed by a causal 2nd-order Butterworth at fc_hz, squared and averaged over each step's
// window: from the lift to tail_s after the landing (a new lift inside the tail closes the window there). The backward
// share (only the negative part squared) is kept beside it. Ticks outside any window feed a baseline (the stance's own
// level). Offline on the robot's 200 s run 2 (2026-11-27): this definition separates the operator's seven yanks from the
// other rear swings at AUC 0.74 (median 0.043 v 0.013 m^2/s^4), the quietest steps 0.001-0.002.
//
// Standing still also scores ~0: the energy grades HOW a step is made, never WHETHER -- any consumer keeps progress as
// the drive (doctrine: a blind metric needs its complement).
#include <array>
#include <cmath>
#include <cstdint>
#include "ogma/modules/stepper/StepperCommon.hpp"
#include "ogma/modules/stepper/StepperPersist.hpp"

namespace ogma::stepper {

struct StepEnergy {
    double fc_hz_ = 2.0, tail_s_ = 0.5;

    // last closed window, per-leg running means (EMA 0.2), counts, and the baseline (EMA 0.01 over the stance's ticks)
    int last_leg_ = -1; double last_ms_ = 0.0, last_back_ = 0.0; int64_t last_n_ = 0, steps_ = 0;
    std::array<double, 4> leg_ms_{}; std::array<int64_t, 4> leg_n_{};
    double base_ms_ = 0.0, base_back_ = 0.0; int64_t base_n_ = 0;   // the stance level, and its backward share (like with like for a consumer of last_back_)

    bool seen() const { return n_in_ > 0; }

    // snapshot (2026-11-28): the stance baseline and the per-leg means are learned, the last window and the counts kept; the
    // filter's memory and the window under way are the episode (a fresh filter starts from its first sample, no transient)
    void save(nlohmann::json& keep, nlohmann::json& ep) const {
        SP_PUT(keep, last_leg_); SP_PUT(keep, last_ms_); SP_PUT(keep, last_back_); SP_PUT(keep, last_n_); SP_PUT(keep, steps_);
        SP_PUT(keep, leg_ms_); SP_PUT(keep, leg_n_); SP_PUT(keep, base_ms_); SP_PUT(keep, base_back_); SP_PUT(keep, base_n_);
        SP_PUT(ep, fc_); SP_PUT(ep, dt_); SP_PUT(ep, b0_); SP_PUT(ep, b1_); SP_PUT(ep, b2_); SP_PUT(ep, a1_); SP_PUT(ep, a2_);
        SP_PUT(ep, x1_); SP_PUT(ep, x2_); SP_PUT(ep, y1_); SP_PUT(ep, y2_); SP_PUT(ep, n_in_);
        SP_PUT(ep, in_win_); SP_PUT(ep, landed_); SP_PUT(ep, win_leg_); SP_PUT(ep, tail_left_); SP_PUT(ep, sum_); SP_PUT(ep, sum_back_); SP_PUT(ep, n_);
    }
    void load(const nlohmann::json& keep, const nlohmann::json* ep) {
        SP_GET(keep, last_leg_); SP_GET(keep, last_ms_); SP_GET(keep, last_back_); SP_GET(keep, last_n_); SP_GET(keep, steps_);
        SP_GET(keep, leg_ms_); SP_GET(keep, leg_n_); SP_GET(keep, base_ms_); SP_GET(keep, base_back_); SP_GET(keep, base_n_);
        if (!ep) return;
        SP_GET(*ep, fc_); SP_GET(*ep, dt_); SP_GET(*ep, b0_); SP_GET(*ep, b1_); SP_GET(*ep, b2_); SP_GET(*ep, a1_); SP_GET(*ep, a2_);
        SP_GET(*ep, x1_); SP_GET(*ep, x2_); SP_GET(*ep, y1_); SP_GET(*ep, y2_); SP_GET(*ep, n_in_);
        SP_GET(*ep, in_win_); SP_GET(*ep, landed_); SP_GET(*ep, win_leg_); SP_GET(*ep, tail_left_); SP_GET(*ep, sum_); SP_GET(*ep, sum_back_); SP_GET(*ep, n_);
    }

    // a: the body's forward specific force (m/s^2, gravity included), up_z: the body's up along its forward axis (unit
    // vector component), air: a leg is lifting, swinging or lowering, leg: that leg, dt: the tick (s)
    void observe(double a, double up_z, bool air, int leg, double dt) {
        const double af = a - 9.81 * up_z;
        if (dt != dt_ || fc_hz_ != fc_) design(dt);
        if (n_in_ == 0) { x1_ = x2_ = af; y1_ = y2_ = af; }   // no start-up transient
        const double y = b0_ * af + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
        x2_ = x1_; x1_ = af; y2_ = y1_; y1_ = y; ++n_in_;
        if (in_win_ && landed_ && air) close();                       // a new lift inside the tail: the window ends here
        if (!in_win_ && air && leg >= 0 && leg < 4) { in_win_ = true; landed_ = false; win_leg_ = leg; sum_ = sum_back_ = 0.0; n_ = 0; }
        if (in_win_) {
            sum_ += y * y; sum_back_ += y < 0.0 ? y * y : 0.0; ++n_;
            if (air) tail_left_ = int(std::lround(tail_s_ / dt));
            else { landed_ = true; if (--tail_left_ <= 0) close(); }
        } else {
            ++base_n_; const double w = base_n_ == 1 ? 1.0 : 0.01;
            base_ms_ += w * (y * y - base_ms_); base_back_ += w * ((y < 0.0 ? y * y : 0.0) - base_back_);
        }
    }

private:
    double fc_ = -1.0, dt_ = -1.0, b0_ = 1, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0, x1_ = 0, x2_ = 0, y1_ = 0, y2_ = 0;
    int64_t n_in_ = 0;
    bool in_win_ = false, landed_ = false; int win_leg_ = -1, tail_left_ = 0; double sum_ = 0.0, sum_back_ = 0.0; int64_t n_ = 0;

    void design(double dt) {   // the bilinear 2nd-order Butterworth low-pass (scipy's butter(2, fc / (fs / 2)))
        dt_ = dt; fc_ = fc_hz_;
        const double fs = 1.0 / dt, k = std::tan(M_PI * std::min(fc_hz_, 0.45 * fs) / fs), q = std::sqrt(2.0);
        const double norm = 1.0 / (1.0 + q * k + k * k);
        b0_ = k * k * norm; b1_ = 2.0 * b0_; b2_ = b0_; a1_ = 2.0 * (k * k - 1.0) * norm; a2_ = (1.0 - q * k + k * k) * norm;
    }
    void close() {
        if (n_ > 0 && win_leg_ >= 0) {
            last_leg_ = win_leg_; last_ms_ = sum_ / double(n_); last_back_ = sum_back_ / double(n_); last_n_ = n_; ++steps_;
            const size_t l = size_t(win_leg_); ++leg_n_[l];
            leg_ms_[l] += (leg_n_[l] == 1 ? 1.0 : 0.2) * (last_ms_ - leg_ms_[l]);
        }
        in_win_ = false; landed_ = false; win_leg_ = -1;
    }
};

}  // namespace ogma::stepper
