// =============================================================================
// PendulumCartModules.hpp  --  the pendulum-cart bench's parts on the bus
// =============================================================================
//
// docs/plans-and-designs/pendulum_cart_bench_plan.md (§4, §11.8).  Two modules, so the bench's brain can sit in an
// OgmaBrain graph beside an EPM and a BeliefFilter and be watched in the inspector.
//
// PendulumCartSense   the observation stage (plan §4 part 1).  Reads the rig's raw counts
//                         ProprioToken [steps, encoder, switch_low, switch_high, command]
//                     and publishes the pole's reading as (sin, cos) of the encoder angle, measured from upright (the
//                     pole hangs at power-on; upright is half a turn from there): a ConsensusToken for an identity-
//                     encoded EPM and a ProprioToken for a BeliefFilter.  (sin, cos) is a named scaffold (§11.5).
//
// PendulumCartBrain   the stage P4 brain (ogma::body::PendulumCartBrain): the pole rule, the cart rule, the error of
//                     plan §2 and the selection.  The module OWNS the brain and registers it under its id; the run
//                     that owns the rig (ogma::body::PendulumCartBrainSession, in the Godot scene) steps that very
//                     object.  The module's tick does nothing: it is the brain's window for the inspector, and what
//                     it shows is the brain that acts, not a copy.  With no run attached it shows an idle brain.
#pragma once

#include <string>
#include <nlohmann/json.hpp>

#include "ogma/Module.hpp"
#include "ogma/Topics.hpp"
#include "ogma/body/PendulumCartBrain.hpp"

namespace ogma {

class PendulumCartSense : public Module {
public:
    std::string_view       type_name()      const override { return "PendulumCartSense"; }
    std::vector<TopicSpec> input_topics()   const override;
    std::vector<TopicSpec> output_topics()  const override;
    ParamSchema            params_schema()  const override;
    ParamMap               current_params() const override;
    void on_setup(Bus* bus, ParamMap const& params) override;
    void tick(uint64_t tick_id) override;
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }

private:
    std::string input_topic_ = "reality.proprio.pcart", embed_topic_ = "obs.pcart.pole", raw_topic_ = "obs.pcart.pole_raw";
    int64_t encoder_counts_ = 2400;
    double  step_length_ = 12.5e-6;
    bool    fresh_ = false;
    double  steps_ = 0, encoder_ = 0, sw_lo_ = 0, sw_hi_ = 0, command_ = 0, theta_ = 0;
    uint64_t ticks_ = 0;
};

class PendulumCartBrainModule : public Module {
public:
    ~PendulumCartBrainModule() override;
    std::string_view       type_name()      const override { return "PendulumCartBrain"; }
    std::vector<TopicSpec> input_topics()   const override { return {}; }
    std::vector<TopicSpec> output_topics()  const override { return {}; }
    ParamSchema            params_schema()  const override { return {}; }
    void on_setup(Bus* bus, ParamMap const& params) override;
    void on_teardown() override;
    void tick(uint64_t) override {}
    nlohmann::json snapshot_state() const override;
    nlohmann::json diag_snapshot() const override { return snapshot_state(); }
    nlohmann::json diag_lite() const override;

private:
    body::PendulumCartBrain brain_;
    std::string key_;
};

}  // namespace ogma
