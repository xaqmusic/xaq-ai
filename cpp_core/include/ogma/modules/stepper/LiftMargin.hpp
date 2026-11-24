#pragma once
// THE LEARNED PER-LEG MARGIN (2026-11-24).  Off by default: with gain 0 every leg's extra stays exactly 0.0, the floor's
// per-leg requirement (SupportFloor::min_for) is margin_min_m itself, and the build is byte-identical.
//
// The robot (missions 2026-11-24, ledger): a leg lifts once its model margin reaches margin_min_m (5 mm), yet a rear lift
// tipped the body toward the lifted corner in about half of the steps.  Static probes with the body first moved away from
// the lifting corner, all toes held: physical RR and FL stop tipping after 6 mm, RL and FR still tip after 18 mm.  The
// poses and the servo map were never measured to balance, so the real support triangle differs from the model's in a
// different way at each corner; one margin cannot fit all four, and neither can a centre-of-mass offset.
//
// The prediction: a leg lifted with the margin its floor asks for leaves the body where it was.  The error: the fall of
// the body point above the LIFTED toe while that leg is in the air (lift, swing and lowering; the up vector through a
// filter of `ticks`, against the attitude on the first tick of the lift: SagSense's measure on the lifted corner).  Only a
// fall counts: a lowering toe that presses the ground raises its corner, which cannot read as a tip.  The response: after
// each step, that leg's extra margin moves by gain x (fall - fall_ok), clamped to [0, max_m].  A leg that tips asks for
// more before its next lift; a clean lift gives some back, so a leg does not keep a margin it no longer needs.
// Where it acts: the executor's shift target and the wait before a lift, the planner's choice of shift and its next-leg
// scoring, the landing offset's next-leg test.  Where it does NOT: whether a leg may step at all (the planner's
// feasibility, the fallback choice of leg, the relief search) stays on margin_min_m, and the wait is WAIVED for the base
// floor once the shift is spent, blocked, arrived or stalled.  A learned margin the body cannot deliver must not take a
// leg out of the rotation: the first form did, and the simulator looped one leg in place 158-219 times while the
// saturated leg lifted 2-4 times (3 runs, 2026-11-24) -- the unreachable target that winds a learner into a trap.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "ogma/modules/stepper/StepperCommon.hpp"

namespace ogma::stepper {

struct LiftMargin {
    double gain_ = 0.0;          // 0 = off
    double fall_ok_m_ = 0.004;   // a lifted corner that falls less than this was a clean lift (the probe's stable corners: <= 1 deg, ~2.5 mm)
    double max_m_ = 0.025;       // the most a leg's requirement is raised over margin_min_m
    int ticks_ = 5;              // the up vector's filter
    bool active_ = false; bool have_up_ = false; int leg_ = -1;
    std::array<double, 3> up_f_{0.0, 1.0, 0.0}; std::array<double, 3> up0_{};
    double x_ = 0.0, z_ = 0.0, peak_ = 0.0;
    std::array<int64_t, 4> n_{};        // steps learned from, per leg
    std::array<int64_t, 4> tipped_{};   // of them, a fall over fall_ok
    std::array<double, 4> sum_{};       // summed falls (m)
    std::array<double, 4> last_{};      // the last step's fall (m)
    bool on() const { return gain_ > 0.0; }

    void track(const std::array<double, 3>& up) {
        if (!have_up_) { up_f_ = up; have_up_ = true; return; }
        for (int k = 0; k < 3; ++k) up_f_[size_t(k)] += (up[size_t(k)] - up_f_[size_t(k)]) / double(std::max(1, ticks_));
    }
    void start(int leg, const Vec3f& toe) { active_ = true; leg_ = leg; up0_ = up_f_; x_ = toe.x; z_ = toe.z; peak_ = 0.0; }
    void push() {
        if (!active_) return;
        const double s = -(x_ * (up_f_[0] - up0_[0]) + z_ * (up_f_[2] - up0_[2]));
        peak_ = std::max(peak_, s);
    }
    void finish(std::array<double, 4>& extra) {
        if (!active_) return;
        active_ = false;
        if (leg_ < 0 || leg_ > 3) { leg_ = -1; return; }
        const size_t k = size_t(leg_);
        ++n_[k]; sum_[k] += peak_; last_[k] = peak_; if (peak_ > fall_ok_m_) ++tipped_[k];
        extra[k] = std::clamp(extra[k] + gain_ * (peak_ - fall_ok_m_), 0.0, max_m_);
        leg_ = -1;
    }
    void drop() { active_ = false; leg_ = -1; }

    // one tick, after the executor's step: the window is the leg's whole time in the air
    void observe(Phase phase, int leg, const std::array<Vec3f, 4>& toes, const StepperInputs& in, std::array<double, 4>& extra) {
        if (!on()) return;
        if (in.have_up_) track(in.up_);
        if (phase == Phase::Idle || !in.have_up_) { drop(); return; }
        const bool air = (phase == Phase::Lift || phase == Phase::Swing || phase == Phase::Lower) && leg >= 0 && leg < 4;
        if (active_ && (!air || leg_ != leg)) finish(extra);
        if (air && !active_) start(leg, toes[size_t(leg)]);
        if (active_) push();
    }
};

} // namespace ogma::stepper
