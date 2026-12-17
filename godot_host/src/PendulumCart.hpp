#pragma once
// =============================================================================
// PendulumCart.hpp  --  GDScript binding for ogma::body::PendulumCartSession
// =============================================================================
//
// The pendulum-cart rig for watching (docs/plans-and-designs/pendulum_cart_bench_plan.md, stage P0).  A thin shim: the
// dynamics, the reference estimator and controllers, and the metrics live in cpp_core/include/ogma/body/, and the
// headless bench steps the same session, so a run watched here is the run the bench scored.

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/string.hpp>

#include "ogma/body/PendulumCartBrain.hpp"

namespace godot {

class PendulumCartNode : public RefCounted {
    GDCLASS(PendulumCartNode, RefCounted)

public:
    // controller: "rest", "random", "greedy", "reference", "reference_encoder" (the bench's instruments), or
    //   "brain"   the stage P4 brain: it moves the cart at random for set_brain_babble() seconds and learns, the pole is
    //             then placed if `placed`, and it chooses its own commands from there (plan §11.8)
    //   "babble"  the brain's random motion, learning, with no end
    // disturbance: seeded random walk of the pole's rate, rad/s per sqrt(s); 0 = a perfectly quiet rig.
    void   configure(const String& controller, bool placed, int64_t seed, int hz, double disturbance);
    double tick(double external);
    void   set_controller(const String& controller);
    void   place();
    void   hang();
    void   tap(double d_omega);
    // Stage P6 perturbations (plan §11.11).  Nothing tells the brain, except that with the "brain_p6" controller it is
    // told when an encoder reading is missing.
    void   set_pole_length(double length);    // a weight clipped on: a new effective length, m
    void   skip_steps(double lost);           // the motor loses `lost` metres of belt; the step count does not know
    void   dropout(double seconds);           // the encoder's readings stop arriving, then come back correct
    bool   encoder_missing() const;
    double lost_steps() const;                // metres the step count is ahead of the cart
    int64_t brain_coasted() const;            // ticks the brain carried the angle on its own prediction
    void   reset_metrics();
    void   set_brain_babble(double seconds);
    // Re-learning (plan §11.12): 0 = off.  Before configure() it sets the run's option; after, it changes the brain live.
    void   set_brain_relearn(double gain);
    double brain_relearn_level() const;       // the pole rule's recent squared error over its long-run mean (1 = as usual)
    double brain_relearn_keep() const;        // 1 = the rule is not forgetting
    // The look-ahead from the pole rule's reach (plan §11.14): the error level in degrees, 0 = the fixed look-ahead.
    // Before configure() it sets the run's option; after, it changes the brain live.
    void   set_brain_reach(double level_deg);
    // Stage P7 (plan §11.18), both live: the reach leaves out windows in which the pole rule's surprise spiked past this
    // many of its own spreads (0 = every window counts); and its curve starts again when the brain takes the cart.
    void   set_brain_reach_spike(double spreads);
    void   set_brain_reach_fresh(bool on);
    double brain_reach_left_out() const;      // share of finished windows the reach left out
    // The meta loop's first handle (plan §11.20): the rate term's scale is multiplied by this (1 = as it was).  Live.
    void   set_brain_rate_scale(double mult);
    double brain_rate_mult() const;
    double brain_rate_scale() const;          // the rate term's scale in use, multiplier included
    int64_t brain_horizon() const;            // the look-ahead in use, ticks
    double brain_reach_deg(int64_t k) const;  // recent rms error of the rule's forecast k ticks ahead, degrees
    // Step the brain that a PendulumCartBrain module in an OgmaBrain graph owns (by the module's id), so the inspector
    // shows the brain that acts.  Call before configure(); returns false if no such module is set up.  detach before the
    // OgmaBrain is freed.
    bool   attach_brain(const String& module_id);
    void   detach_brain();

    // The brain: what it is doing and what it has learned.
    String  brain_driver() const;          // "babble", "brain" or "instrument"
    double  brain_babble_left_s() const;
    int64_t brain_learned() const;         // readings its pole rule has learned from
    bool    brain_has_spread() const;
    double  brain_rate() const;            // the pole's rate as the brain has it, rad/s
    double  brain_cost() const;            // the summed error of the plan it chose

    // What a brain may read.
    int64_t steps() const;
    int64_t encoder() const;
    bool    switch_low() const;
    bool    switch_high() const;

    // Truth: drawing and grading only.
    double x() const;
    double v() const;
    double theta() const;
    double omega() const;
    double accel() const;
    double est_theta() const;
    double est_omega() const;
    bool   holding() const;
    bool   jostling() const;
    int64_t ticks() const;
    int64_t stop_hits() const;
    String  trace_hash() const;

    double travel() const;
    double stop() const;
    double pole_length() const;
    double tick_dt() const;
    double accel_max() const;
    double disturbance() const;

    double upright_share() const;
    double band_share() const;
    double longest_hold_s() const;
    double current_hold_s() const;
    double first_hold_s() const;
    int64_t holds() const;
    int64_t falls() const;
    double rms_x() const;
    double rms_accel() const;

protected:
    static void _bind_methods();

private:
    void start(const String& controller, bool placed);

    ogma::body::PendulumCartBrainSession b_;
    bool swingup_ = false, demo_ = false, self_ = false;
    double babble_s_ = 60.0, relearn_ = 0.0, reach_ = 0.0, reach_spike_ = 0.0, rate_mult_ = 1.0;
    bool reach_fresh_ = false;
};

}  // namespace godot
