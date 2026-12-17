#include "PendulumCart.hpp"

#include <cinttypes>
#include <cmath>
#include <string>
#include <cstdio>

#include <godot_cpp/core/class_db.hpp>

namespace godot {

using namespace ogma::body;

void PendulumCartNode::_bind_methods() {
    ClassDB::bind_method(D_METHOD("configure", "controller", "placed", "seed", "hz", "disturbance"), &PendulumCartNode::configure);
    ClassDB::bind_method(D_METHOD("tick", "external"), &PendulumCartNode::tick);
    ClassDB::bind_method(D_METHOD("set_controller", "controller"), &PendulumCartNode::set_controller);
    ClassDB::bind_method(D_METHOD("place"), &PendulumCartNode::place);
    ClassDB::bind_method(D_METHOD("hang"), &PendulumCartNode::hang);
    ClassDB::bind_method(D_METHOD("tap", "d_omega"), &PendulumCartNode::tap);
    ClassDB::bind_method(D_METHOD("set_pole_length", "length"), &PendulumCartNode::set_pole_length);
    ClassDB::bind_method(D_METHOD("skip_steps", "lost"), &PendulumCartNode::skip_steps);
    ClassDB::bind_method(D_METHOD("dropout", "seconds"), &PendulumCartNode::dropout);
    ClassDB::bind_method(D_METHOD("reset_metrics"), &PendulumCartNode::reset_metrics);
    ClassDB::bind_method(D_METHOD("set_brain_babble", "seconds"), &PendulumCartNode::set_brain_babble);
    ClassDB::bind_method(D_METHOD("set_brain_relearn", "gain"), &PendulumCartNode::set_brain_relearn);
    ClassDB::bind_method(D_METHOD("set_brain_reach", "level_deg"), &PendulumCartNode::set_brain_reach);
    ClassDB::bind_method(D_METHOD("set_brain_reach_spike", "spreads"), &PendulumCartNode::set_brain_reach_spike);
    ClassDB::bind_method(D_METHOD("set_brain_reach_fresh", "on"), &PendulumCartNode::set_brain_reach_fresh);
    ClassDB::bind_method(D_METHOD("brain_reach_deg", "k"), &PendulumCartNode::brain_reach_deg);
    ClassDB::bind_method(D_METHOD("set_brain_rate_scale", "mult"), &PendulumCartNode::set_brain_rate_scale);
    ClassDB::bind_method(D_METHOD("brain_rate_mult"), &PendulumCartNode::brain_rate_mult);
    ClassDB::bind_method(D_METHOD("brain_rate_scale"), &PendulumCartNode::brain_rate_scale);
    ClassDB::bind_method(D_METHOD("attach_brain", "module_id"), &PendulumCartNode::attach_brain);
    ClassDB::bind_method(D_METHOD("detach_brain"), &PendulumCartNode::detach_brain);
#define PC_GET(name) ClassDB::bind_method(D_METHOD(#name), &PendulumCartNode::name)
    PC_GET(steps); PC_GET(encoder); PC_GET(switch_low); PC_GET(switch_high);
    PC_GET(x); PC_GET(v); PC_GET(theta); PC_GET(omega); PC_GET(accel); PC_GET(est_theta); PC_GET(est_omega);
    PC_GET(holding); PC_GET(jostling); PC_GET(ticks); PC_GET(stop_hits); PC_GET(trace_hash);
    PC_GET(travel); PC_GET(stop); PC_GET(pole_length); PC_GET(tick_dt); PC_GET(accel_max); PC_GET(disturbance);
    PC_GET(upright_share); PC_GET(band_share); PC_GET(longest_hold_s); PC_GET(current_hold_s); PC_GET(first_hold_s);
    PC_GET(holds); PC_GET(falls); PC_GET(rms_x); PC_GET(rms_accel);
    PC_GET(encoder_missing); PC_GET(lost_steps); PC_GET(brain_coasted); PC_GET(brain_relearn_level); PC_GET(brain_relearn_keep); PC_GET(brain_horizon); PC_GET(brain_reach_left_out);
    PC_GET(brain_driver); PC_GET(brain_babble_left_s); PC_GET(brain_learned); PC_GET(brain_has_spread); PC_GET(brain_rate); PC_GET(brain_cost);
#undef PC_GET
}

void PendulumCartNode::configure(const String& controller, bool placed, int64_t seed, int hz, double disturbance) {
    PendulumCartParams p;
    p.disturbance = disturbance > 0.0 ? disturbance : 0.0;
    if (hz > 0) { p.tick_dt = 1.0 / hz; p.substeps = hz >= 1000 ? 1 : 1000 / hz; }
    const std::string c = controller.utf8().get_data();
    // "brain_swingup": the stage P5 setting (plan §11.10): stillness asked only as far as the pole is up, a 32-tick
    // horizon, and, with no placed start, a hand stills the pole where it hangs when the babble ends.
    // "brain_p6": the same, and the brain is told when an encoder reading is missing and carries the angle on its own
    // rule's prediction (plan §11.11).
    // "brain_p7": the "brain_p6" brain; the scene runs it with the stage P7 graph, whose second EPM and per-node reach
    // reader watch it (plan §11.17), and by default turns on the stage P7 look-ahead (set_brain_reach, _reach_spike,
    // _reach_fresh; plan §11.18).  With those three off it is the "brain_p6" brain.
    // "brain_demo": the "brain_p6" brain, and no hand touches the rig when the babble ends: the brain takes the cart with
    // the pole wherever it is (plan §11.12).  `placed` is ignored.
    // "brain_p8": the "brain_p6" brain with no random phase: it has the cart from the first tick after the rig's jostle,
    // learns while it acts, and takes its error's scales from its own rule (plan §11.19).  `placed` is ignored.
    demo_ = c == "brain_demo"; self_ = c == "brain_p8";
    swingup_ = c == "brain_swingup" || c == "brain_p6" || c == "brain_p7" || demo_ || self_;
    PendulumCartBrainOptions o; if (swingup_) { o.rate_up_only = true; o.horizon = 32; }
    if (c == "brain_p6" || c == "brain_p7" || demo_ || self_) o.missing = 2;
    o.relearn = relearn_;
    o.reach = 64;                       // the reach probe runs as an instrument (it reads; the trace is the same without it)
    o.reach_level = reach_; o.reach_spike = reach_spike_; o.reach_fresh = reach_fresh_; o.rate_mult = rate_mult_;
    if (c == "brain" || c == "babble" || swingup_) { b_.configure(p, static_cast<uint64_t>(seed), o); start(controller, placed); }
    else b_.configure_instrument(p, controller_from_name(c), placed, static_cast<uint64_t>(seed));
}
// Hand the cart to the brain.  It babbles first if it has never taken the spread of its error's terms.
void PendulumCartNode::start(const String& controller, bool placed) {
    const std::string c = controller.utf8().get_data();
    if (c == "babble") { b_.drive(PendulumCartDriver::Babble); return; }
    if (b_.brain().has_spread()) { b_.drive(PendulumCartDriver::Brain); return; }
    if (self_) { b_.begin_exploring(); return; }
    const double dt = b_.session().params().tick_dt;
    b_.begin(static_cast<int>(std::lround(babble_s_ / dt)), placed && !demo_, PendulumCartDriver::Brain, PendulumCartController::Rest, swingup_ && !placed && !demo_);
}
double PendulumCartNode::tick(double) { return b_.tick(); }
void   PendulumCartNode::set_controller(const String& controller) {
    const std::string c = controller.utf8().get_data();
    if (c == "brain" || c == "babble" || c == "brain_swingup" || c == "brain_p6" || c == "brain_p7" || c == "brain_p8" || c == "brain_demo") start(controller, false);
    else b_.drive(PendulumCartDriver::Instrument, controller_from_name(c));
}
void   PendulumCartNode::place() { b_.place(); }
void   PendulumCartNode::hang() { b_.hang(); }
void   PendulumCartNode::tap(double d_omega) { b_.tap(d_omega); }
void   PendulumCartNode::set_pole_length(double length) { if (length > 0.05) b_.set_pole_length(length); }
void   PendulumCartNode::skip_steps(double lost) { b_.skip_steps(lost); }
void   PendulumCartNode::dropout(double seconds) { b_.dropout(static_cast<int>(std::lround(seconds / b_.session().params().tick_dt)), false); }
bool   PendulumCartNode::encoder_missing() const { return b_.in_dropout(); }
double PendulumCartNode::lost_steps() const { return b_.session().rig().lost_steps(); }
int64_t PendulumCartNode::brain_coasted() const { return b_.brain().coasted(); }
void   PendulumCartNode::reset_metrics() { b_.reset_metrics(); }
bool   PendulumCartNode::attach_brain(const String& module_id) {
    auto& r = pendulum_cart_brain_registry();
    auto it = r.find(module_id.utf8().get_data());
    if (it == r.end()) return false;
    b_.use_brain(it->second);
    return true;
}
void   PendulumCartNode::detach_brain() { b_.use_brain(nullptr); }
void   PendulumCartNode::set_brain_relearn(double gain) { relearn_ = gain > 0.0 ? gain : 0.0; b_.set_relearn(relearn_); }
double PendulumCartNode::brain_relearn_level() const { return b_.brain().relearn_level(); }
double PendulumCartNode::brain_relearn_keep() const { return b_.brain().relearn_keep(); }
void   PendulumCartNode::set_brain_reach(double level_deg) { reach_ = level_deg > 0.0 ? level_deg : 0.0; b_.set_reach_level(reach_); }
void   PendulumCartNode::set_brain_reach_spike(double spreads) { reach_spike_ = spreads > 0.0 ? spreads : 0.0; b_.set_reach_spike(reach_spike_); }
void   PendulumCartNode::set_brain_reach_fresh(bool on) { reach_fresh_ = on; b_.set_reach_fresh(on); }
double PendulumCartNode::brain_reach_left_out() const { const auto& b = b_.brain(); return b.reach_seen() > 0 ? double(b.reach_seen() - b.reach_used()) / double(b.reach_seen()) : 0.0; }
int64_t PendulumCartNode::brain_horizon() const { return b_.brain().horizon_now(); }
void   PendulumCartNode::set_brain_rate_scale(double mult) { rate_mult_ = mult > 0.0 ? mult : 1.0; b_.set_rate_scale(rate_mult_); }
double PendulumCartNode::brain_rate_mult() const { return b_.brain().rate_scale(); }
double PendulumCartNode::brain_rate_scale() const { return b_.brain().spread(1); }
double PendulumCartNode::brain_reach_deg(int64_t k) const { return b_.brain().reach_recent_rms(static_cast<int>(k)) * 180.0 / M_PI; }
void   PendulumCartNode::set_brain_babble(double seconds) { babble_s_ = seconds > 0.0 ? seconds : 0.0; }

String  PendulumCartNode::brain_driver() const {
    return b_.driver() == PendulumCartDriver::Babble ? "babble" : b_.driver() == PendulumCartDriver::Brain ? "brain" : "instrument";
}
double  PendulumCartNode::brain_babble_left_s() const { return b_.babble_left() * b_.session().params().tick_dt; }
int64_t PendulumCartNode::brain_learned() const { return b_.brain().learned(); }
bool    PendulumCartNode::brain_has_spread() const { return b_.brain().has_spread(); }
double  PendulumCartNode::brain_rate() const { return b_.brain().rate(); }
double  PendulumCartNode::brain_cost() const { return b_.brain().last_cost(); }

int64_t PendulumCartNode::steps() const { return b_.session().rig().observe().steps; }
int64_t PendulumCartNode::encoder() const { return b_.in_dropout() ? b_.encoder_seen() : b_.session().rig().observe().encoder; }   // as the brain is handed it
bool    PendulumCartNode::switch_low() const { return b_.session().rig().observe().switch_low; }
bool    PendulumCartNode::switch_high() const { return b_.session().rig().observe().switch_high; }

double PendulumCartNode::x() const { return b_.session().rig().truth().x; }
double PendulumCartNode::v() const { return b_.session().rig().truth().v; }
double PendulumCartNode::theta() const { return b_.session().rig().truth().theta; }
double PendulumCartNode::omega() const { return b_.session().rig().truth().omega; }
double PendulumCartNode::accel() const { return b_.session().rig().truth().accel; }
double PendulumCartNode::est_theta() const { return b_.session().ekf().theta(); }
double PendulumCartNode::est_omega() const { return b_.session().ekf().omega(); }
bool   PendulumCartNode::holding() const { return b_.session().holding(); }
bool   PendulumCartNode::jostling() const { return b_.session().jostling(); }
int64_t PendulumCartNode::ticks() const { return b_.session().ticks(); }
int64_t PendulumCartNode::stop_hits() const { return static_cast<int64_t>(b_.session().rig().stop_hits()); }
String  PendulumCartNode::trace_hash() const {
    char buf[32]; std::snprintf(buf, sizeof buf, "%016" PRIx64, b_.session().hash());
    return String(buf);
}

double PendulumCartNode::travel() const { return b_.session().params().travel; }
double PendulumCartNode::stop() const { return b_.session().params().travel + b_.session().params().stop_margin; }
double PendulumCartNode::pole_length() const { return b_.session().rig().params().pole_length; }
double PendulumCartNode::tick_dt() const { return b_.session().params().tick_dt; }
double PendulumCartNode::accel_max() const { return b_.session().params().accel_max; }
double PendulumCartNode::disturbance() const { return b_.session().params().disturbance; }

double PendulumCartNode::upright_share() const { return b_.session().metrics().upright_share(); }
double PendulumCartNode::band_share() const { return b_.session().metrics().band_share(); }
double PendulumCartNode::longest_hold_s() const { return b_.session().metrics().longest * b_.session().params().tick_dt; }
double PendulumCartNode::current_hold_s() const { return b_.session().metrics().run * b_.session().params().tick_dt; }
double PendulumCartNode::first_hold_s() const {
    return b_.session().metrics().first_hold_tick < 0 ? -1.0 : b_.session().metrics().first_hold_tick * b_.session().params().tick_dt;
}
int64_t PendulumCartNode::holds() const { return b_.session().metrics().holds; }
int64_t PendulumCartNode::falls() const { return b_.session().metrics().falls(); }
double PendulumCartNode::rms_x() const { return b_.session().metrics().rms_x(); }
double PendulumCartNode::rms_accel() const { return b_.session().metrics().rms_accel(); }

}  // namespace godot
