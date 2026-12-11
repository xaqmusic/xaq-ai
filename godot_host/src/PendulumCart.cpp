#include "PendulumCart.hpp"

#include <cinttypes>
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
    ClassDB::bind_method(D_METHOD("reset_metrics"), &PendulumCartNode::reset_metrics);
#define PC_GET(name) ClassDB::bind_method(D_METHOD(#name), &PendulumCartNode::name)
    PC_GET(steps); PC_GET(encoder); PC_GET(switch_low); PC_GET(switch_high);
    PC_GET(x); PC_GET(v); PC_GET(theta); PC_GET(omega); PC_GET(accel); PC_GET(est_theta); PC_GET(est_omega);
    PC_GET(holding); PC_GET(jostling); PC_GET(ticks); PC_GET(stop_hits); PC_GET(trace_hash);
    PC_GET(travel); PC_GET(stop); PC_GET(pole_length); PC_GET(tick_dt); PC_GET(accel_max); PC_GET(disturbance);
    PC_GET(upright_share); PC_GET(band_share); PC_GET(longest_hold_s); PC_GET(current_hold_s); PC_GET(first_hold_s);
    PC_GET(holds); PC_GET(falls); PC_GET(rms_x); PC_GET(rms_accel);
#undef PC_GET
}

void PendulumCartNode::configure(const String& controller, bool placed, int64_t seed, int hz, double disturbance) {
    PendulumCartParams p;
    p.disturbance = disturbance > 0.0 ? disturbance : 0.0;
    if (hz > 0) { p.tick_dt = 1.0 / hz; p.substeps = hz >= 1000 ? 1 : 1000 / hz; }
    s_.configure(p, controller_from_name(controller.utf8().get_data()), placed, static_cast<uint64_t>(seed));
}
double PendulumCartNode::tick(double external) { return s_.tick(external); }
void   PendulumCartNode::set_controller(const String& c) { s_.set_controller(controller_from_name(c.utf8().get_data())); }
void   PendulumCartNode::place() { s_.place(); }
void   PendulumCartNode::hang() { s_.hang(); }
void   PendulumCartNode::tap(double d_omega) { s_.tap(d_omega); }
void   PendulumCartNode::reset_metrics() { s_.reset_metrics(); }

int64_t PendulumCartNode::steps() const { return s_.rig().observe().steps; }
int64_t PendulumCartNode::encoder() const { return s_.rig().observe().encoder; }
bool    PendulumCartNode::switch_low() const { return s_.rig().observe().switch_low; }
bool    PendulumCartNode::switch_high() const { return s_.rig().observe().switch_high; }

double PendulumCartNode::x() const { return s_.rig().truth().x; }
double PendulumCartNode::v() const { return s_.rig().truth().v; }
double PendulumCartNode::theta() const { return s_.rig().truth().theta; }
double PendulumCartNode::omega() const { return s_.rig().truth().omega; }
double PendulumCartNode::accel() const { return s_.rig().truth().accel; }
double PendulumCartNode::est_theta() const { return s_.ekf().theta(); }
double PendulumCartNode::est_omega() const { return s_.ekf().omega(); }
bool   PendulumCartNode::holding() const { return s_.holding(); }
bool   PendulumCartNode::jostling() const { return s_.jostling(); }
int64_t PendulumCartNode::ticks() const { return s_.ticks(); }
int64_t PendulumCartNode::stop_hits() const { return static_cast<int64_t>(s_.rig().stop_hits()); }
String  PendulumCartNode::trace_hash() const {
    char buf[32]; std::snprintf(buf, sizeof buf, "%016" PRIx64, s_.hash());
    return String(buf);
}

double PendulumCartNode::travel() const { return s_.params().travel; }
double PendulumCartNode::stop() const { return s_.params().travel + s_.params().stop_margin; }
double PendulumCartNode::pole_length() const { return s_.params().pole_length; }
double PendulumCartNode::tick_dt() const { return s_.params().tick_dt; }
double PendulumCartNode::accel_max() const { return s_.params().accel_max; }
double PendulumCartNode::disturbance() const { return s_.params().disturbance; }

double PendulumCartNode::upright_share() const { return s_.metrics().upright_share(); }
double PendulumCartNode::band_share() const { return s_.metrics().band_share(); }
double PendulumCartNode::longest_hold_s() const { return s_.metrics().longest * s_.params().tick_dt; }
double PendulumCartNode::current_hold_s() const { return s_.metrics().run * s_.params().tick_dt; }
double PendulumCartNode::first_hold_s() const {
    return s_.metrics().first_hold_tick < 0 ? -1.0 : s_.metrics().first_hold_tick * s_.params().tick_dt;
}
int64_t PendulumCartNode::holds() const { return s_.metrics().holds; }
int64_t PendulumCartNode::falls() const { return s_.metrics().falls(); }
double PendulumCartNode::rms_x() const { return s_.metrics().rms_x(); }
double PendulumCartNode::rms_accel() const { return s_.metrics().rms_accel(); }

}  // namespace godot
