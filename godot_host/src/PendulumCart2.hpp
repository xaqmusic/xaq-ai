#pragma once
// =============================================================================
// PendulumCart2.hpp  --  GDScript binding for ogma::body::PendulumCart2Session
// =============================================================================
//
// The two-link pendulum-cart rig for watching (docs/plans-and-designs/pendulum_cart_bench_plan.md §12).  A thin shim: the
// dynamics, the reference regulator, the brain and the life's bookkeeping live in cpp_core/include/ogma/body/, and the
// headless bench steps the same session, so a run watched here is the run the bench scored.

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/string.hpp>

#include "ogma/body/PendulumCart2Brain.hpp"

namespace godot {

class PendulumCart2Node : public RefCounted {
    GDCLASS(PendulumCart2Node, RefCounted)

public:
    // Before configure(): the brain's look-ahead (ticks), its candidates, and whether its rule is given the angle
    // between the links (false = the control of plan §12.2).
    void set_brain_options(int horizon, int candidates, bool coupling);
    // Before configure(): the brain's longer view (plan §12.4).  0 = none; 1 = a second rule taught on what in fact
    // followed each state; 2 = taught on the brain's own plans; 3 = HANDED OVER from the true model (an instrument).
    void set_brain_value(int kind);
    // Before configure(): the memory of what was done (plan §12.5).  0 = none; 1 = the brain's own commands, weighted by
    // what followed, the proposal one more candidate; 2 = an instrument: the true model's regulator's commands are what
    // is remembered, and the proposal is always sent.
    void set_brain_recall(int kind);
    // Before configure(): a changed rig (plan §12.9).  The upper weight's share of the two weights and the upper link's
    // length; 0 = the rig as it is (0.5 and 0.30 m).
    void set_rig(double mass_share, double length2);
    // After configure(): a brain from a file takes over (plan §12.9), told only that a hand was on the rig.  The file
    // must have been made with the same options.  False: no such file, or one made with other options.
    bool load_brain(const String& path);
    bool save_brain(const String& path) const;
    int    recall_situations() const;
    int    recall_baked() const;
    int    recall_with_rule() const;
    double recall_used_share() const;       // recent share of ticks on which the memory's proposal was sent
    double brain_value_now() const;         // the second rule's prediction for the present state
    double brain_value_error() const;       // its recent error
    double brain_plan_tail() const;         // the part of the chosen plan's cost that is the prediction of what follows
    // driver: "rest", "one_link", "reference", "reference_encoder" (the bench's instruments, stage D0), "babble"
    // (random commands; what the rule of stage D1 is taught on), "brain" (stage D2: random commands for babble_s
    // seconds, then the brain).  A hand places the links within start_deg of upright at the start and after every fall.
    void   configure(const String& driver, int64_t seed, double disturbance, double babble_s, double start_deg, double cap_s);
    double tick();
    void   place();
    void   tap(double d_omega1, double d_omega2);

    // What a brain may read.
    int64_t steps() const;
    int64_t encoder1() const;
    int64_t encoder2() const;

    // Truth: drawing and grading only.
    double x() const;
    double v() const;
    double theta1() const;
    double theta2() const;
    double omega1() const;
    double omega2() const;
    double command() const;
    int64_t ticks() const;
    String  trace_hash() const;
    double travel() const;
    double stop() const;
    double length1() const;
    double length2() const;
    double tick_dt() const;
    double disturbance() const;

    // The life: stretches from a placing to a fall.
    bool    babbling() const;
    double  babble_left_s() const;
    double  stretch_s() const;              // the stretch in progress
    int64_t stretches() const;              // finished
    double  last_stretch_s() const;
    double  longest_stretch_s() const;
    double  median_stretch_s() const;       // over the last 50 finished
    PackedFloat64Array recent_stretches() const;   // the last 200 finished, seconds, oldest first
    int64_t falls() const;
    double  up_share() const;               // of acting time, both links within 10 degrees
    double  effort() const;                 // mean squared command while acting

    // The brain (it watches and learns whoever drives).
    int64_t brain_learned() const;
    double  brain_error_deg() const;        // recent rms error of its rule one tick ahead
    double  brain_rate_scale() const;
    double  brain_cost() const;
    double  brain_candidate_mean() const;
    double  brain_efold_ticks() const;      // ticks a small lean takes to grow e-fold, by the brain's own rule
    int64_t brain_horizon() const;
    PackedFloat64Array plan_theta1() const; // the chosen plan's forecast of each link, radians from upright
    PackedFloat64Array plan_theta2() const;

protected:
    static void _bind_methods();

private:
    ogma::body::PendulumCart2Session s_;
    ogma::body::PendulumCart2Params p_;
    ogma::body::PendulumCart2BrainOptions o_;
    double oracle_ = 0.0;
    double mass_share_ = 0.0, length2_ = 0.0;
    bool teacher_ = false;
};

}  // namespace godot
