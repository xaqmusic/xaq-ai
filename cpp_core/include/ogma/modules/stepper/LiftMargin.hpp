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
//
// THE PAD-RELEASE SOURCE (2026-11-25; source_ 1, default 0 = the fall above).  The robot's release run read the lifted toe's
// own pad: it let go a median 17 mm into the lift in the pulses sent to the servos (phys FR 25, RL 26, RR 14, FL 4 mm) --
// the toe follows the floor down while its corner sinks, until the body has tipped onto the other three.  So the prediction
// becomes: a leg lifted with the margin its floor asks for leaves the floor within release_ok_m of its lift.  The error:
// the stepper's own commanded rise at the tick the pad let go (release_ticks off-readings in a row), or the lift's whole
// rise if it never let go before the swing; minus release_ok_m.  Read during the lift only, before any swing: a toe caught
// on a ledge cannot drive it (the fall's confound, 2026-11-24).  A leg whose pad was silent as its lift began is not judged
// (a directional pad's silence is not release); it is counted in silent_.
//
// THE STEP-ENERGY SOURCE (2026-11-27; source_ 2).  Operator, 2026-11-26: the error the stepper needs to reduce is the energy in
// the body's forward acceleration -- a clean step is nearly silent; a backward yank and a backward tilt (the weight not forward
// enough before a rear lift) are loud.  So the prediction becomes: a leg lifted with the margin its floor asks for makes a step
// no louder backward than the stance itself.  The error, per closed step window of StepEnergy (lift to its tail after the
// landing): e = (back - base) / (back + base), the step's backward mean-square against the stance's own backward level --
// bounded in (-1, 1) and free of the signal's scale (the robot's steps run 0.001-0.3 m^2/s^4, its stance ~0.01).  The response:
// that leg's extra margin moves by gain x e (gain in metres per step at full error), clamped to [0, max_m].  Standing still
// scores nothing here (no step closes); the drive to advance is the planner's, untouched.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "ogma/modules/stepper/StepperCommon.hpp"
#include "ogma/modules/stepper/StepperPersist.hpp"

namespace ogma::stepper {

struct LiftMargin {
    double gain_ = 0.0;          // 0 = off
    double fall_ok_m_ = 0.004;   // a lifted corner that falls less than this was a clean lift (the probe's stable corners: <= 1 deg, ~2.5 mm)
    double max_m_ = 0.025;       // the most a leg's requirement is raised over margin_min_m
    int ticks_ = 5;              // the up vector's filter
    int source_ = 0;             // 0 = the fall of the lifted corner (IMU), 1 = the lifted toe's own pad release, 2 = the step energy
    double release_ok_m_ = 0.012; int release_ticks_ = 2;   // source 1: the clean release, in the stepper's commanded rise
    bool pad_armed_ = false, pad_done_ = false; int off_run_ = 0; double y0_ = 0.0, rise_rel_ = 0.0, rise_max_ = 0.0;
    std::array<int64_t, 4> silent_{};   // source 1: lifts not judged (the pad silent as the lift began)
    std::array<int64_t, 4> held_{};     // source 2: loud steps not learned from (the margin was waived: the body could not deliver it)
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
    void start(int leg, const Vec3f& toe) { active_ = true; leg_ = leg; up0_ = up_f_; x_ = toe.x; z_ = toe.z; peak_ = 0.0; y0_ = toe.y; pad_done_ = false; off_run_ = 0; rise_rel_ = rise_max_ = 0.0; }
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
        if (source_ == 1) {
            if (!pad_armed_) { ++silent_[k]; leg_ = -1; return; }
            const double v = pad_done_ ? rise_rel_ : rise_max_;
            ++n_[k]; sum_[k] += v; last_[k] = v; if (v > release_ok_m_) ++tipped_[k];
            extra[k] = std::clamp(extra[k] + gain_ * (v - release_ok_m_), 0.0, max_m_);
            leg_ = -1; return;
        }
        ++n_[k]; sum_[k] += peak_; last_[k] = peak_; if (peak_ > fall_ok_m_) ++tipped_[k];
        extra[k] = std::clamp(extra[k] + gain_ * (peak_ - fall_ok_m_), 0.0, max_m_);
        leg_ = -1;
    }
    void drop() { active_ = false; leg_ = -1; }
    // source 2: one closed step window of StepEnergy (its leg, its backward mean-square, the stance's backward level)
    // raise_ok false: the body could not deliver this leg's learned margin (the executor waived it) -- the step may give
    // margin back but never ask for more (2026-11-27: the robot's rear-left margin climbed to its cap while stuck at the
    // sheet's ledge, waived 11 times as it rose; the sim's seed 4 the same at the block)
    void energy(int leg, double back, double base, std::array<double, 4>& extra, bool raise_ok = true) {
        if (!on() || source_ != 2 || leg < 0 || leg > 3) return;
        const size_t k = size_t(leg);
        const double den = back + base, e0 = den > 1e-12 ? (back - base) / den : 0.0;
        const double e = (!raise_ok && e0 > 0.0) ? 0.0 : e0;
        if (e != e0) ++held_[k];
        ++n_[k]; sum_[k] += e0; last_[k] = e0; if (e0 > 0.0) ++tipped_[k];
        extra[k] = std::clamp(extra[k] + gain_ * e, 0.0, max_m_);
    }

    // one tick, after the executor's step: the window is the leg's whole time in the air
    void observe(Phase phase, int leg, const std::array<Vec3f, 4>& toes, const StepperInputs& in, std::array<double, 4>& extra) {
        if (!on() || source_ == 2) return;   // source 2 is fed by energy(), once per closed step window
        if (in.have_up_) track(in.up_);
        if (source_ == 1) {   // the pad release: the window is the lift alone
            if (phase == Phase::Idle) { drop(); return; }
            const bool lifting = phase == Phase::Lift && leg >= 0 && leg < 4;
            if (active_ && (!lifting || leg_ != leg)) finish(extra);
            if (lifting && !active_) { start(leg, toes[size_t(leg)]); pad_armed_ = in.have_contact_ && in.contact_[size_t(leg)] > 0.5f; }
            if (active_) {
                const double rise = double(toes[size_t(leg)].y) - y0_; rise_max_ = std::max(rise_max_, rise);
                if (pad_armed_ && !pad_done_ && in.have_contact_) {
                    off_run_ = in.contact_[size_t(leg)] > 0.5f ? 0 : off_run_ + 1;
                    if (off_run_ >= release_ticks_) { pad_done_ = true; rise_rel_ = rise; }
                }
            }
            return;
        }
        if (phase == Phase::Idle || !in.have_up_) { drop(); return; }
        const bool air = (phase == Phase::Lift || phase == Phase::Swing || phase == Phase::Lower) && leg >= 0 && leg < 4;
        if (active_ && (!air || leg_ != leg)) finish(extra);
        if (air && !active_) start(leg, toes[size_t(leg)]);
        if (active_) push();
    }

    // snapshot (2026-11-28): the per-leg books are kept (the margins themselves live in SupportFloor::leg_extra_); the attitude
    // filter and the lift under observation are the episode
    void save(nlohmann::json& keep, nlohmann::json& ep) const {
        SP_PUT(keep, n_); SP_PUT(keep, tipped_); SP_PUT(keep, sum_); SP_PUT(keep, last_); SP_PUT(keep, silent_); SP_PUT(keep, held_);
        SP_PUT(ep, pad_armed_); SP_PUT(ep, pad_done_); SP_PUT(ep, off_run_); SP_PUT(ep, y0_); SP_PUT(ep, rise_rel_); SP_PUT(ep, rise_max_);
        SP_PUT(ep, active_); SP_PUT(ep, have_up_); SP_PUT(ep, leg_); SP_PUT(ep, up_f_); SP_PUT(ep, up0_); SP_PUT(ep, x_); SP_PUT(ep, z_); SP_PUT(ep, peak_);
    }
    void load(const nlohmann::json& keep, const nlohmann::json* ep) {
        SP_GET(keep, n_); SP_GET(keep, tipped_); SP_GET(keep, sum_); SP_GET(keep, last_); SP_GET(keep, silent_); SP_GET(keep, held_);
        if (!ep) return;
        SP_GET(*ep, pad_armed_); SP_GET(*ep, pad_done_); SP_GET(*ep, off_run_); SP_GET(*ep, y0_); SP_GET(*ep, rise_rel_); SP_GET(*ep, rise_max_);
        SP_GET(*ep, active_); SP_GET(*ep, have_up_); SP_GET(*ep, leg_); SP_GET(*ep, up_f_); SP_GET(*ep, up0_); SP_GET(*ep, x_); SP_GET(*ep, z_); SP_GET(*ep, peak_);
    }
};

} // namespace ogma::stepper
