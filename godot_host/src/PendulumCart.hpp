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

#include "ogma/body/PendulumCartReference.hpp"

namespace godot {

class PendulumCartNode : public RefCounted {
    GDCLASS(PendulumCartNode, RefCounted)

public:
    // controller: "external" (a brain supplies the command), "rest", "random", "greedy", "reference", "reference_encoder"
    // disturbance: seeded random walk of the pole's rate, rad/s per sqrt(s); 0 = a perfectly quiet rig.
    void   configure(const String& controller, bool placed, int64_t seed, int hz, double disturbance);
    double tick(double external);
    void   set_controller(const String& controller);
    void   place();
    void   hang();
    void   tap(double d_omega);
    void   reset_metrics();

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
    ogma::body::PendulumCartSession s_;
};

}  // namespace godot
