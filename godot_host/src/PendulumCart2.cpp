#include <thread>
#include <algorithm>
#include "PendulumCart2.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <godot_cpp/core/class_db.hpp>

namespace godot {

using namespace ogma::body;

void PendulumCart2Node::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_brain_options", "horizon", "candidates", "coupling"), &PendulumCart2Node::set_brain_options);
    ClassDB::bind_method(D_METHOD("set_brain_value", "kind"), &PendulumCart2Node::set_brain_value);
    ClassDB::bind_method(D_METHOD("configure", "driver", "seed", "disturbance", "babble_s", "start_deg", "cap_s"), &PendulumCart2Node::configure);
    ClassDB::bind_method(D_METHOD("tick"), &PendulumCart2Node::tick);
    ClassDB::bind_method(D_METHOD("place"), &PendulumCart2Node::place);
    ClassDB::bind_method(D_METHOD("tap", "d_omega1", "d_omega2"), &PendulumCart2Node::tap);
#define PC_GET(name) ClassDB::bind_method(D_METHOD(#name), &PendulumCart2Node::name)
    PC_GET(steps); PC_GET(encoder1); PC_GET(encoder2);
    PC_GET(x); PC_GET(v); PC_GET(theta1); PC_GET(theta2); PC_GET(omega1); PC_GET(omega2); PC_GET(command); PC_GET(ticks); PC_GET(trace_hash);
    PC_GET(travel); PC_GET(stop); PC_GET(length1); PC_GET(length2); PC_GET(tick_dt); PC_GET(disturbance);
    PC_GET(babbling); PC_GET(babble_left_s); PC_GET(stretch_s); PC_GET(stretches); PC_GET(last_stretch_s); PC_GET(longest_stretch_s);
    PC_GET(median_stretch_s); PC_GET(recent_stretches); PC_GET(falls); PC_GET(up_share); PC_GET(effort);
    PC_GET(brain_learned); PC_GET(brain_error_deg); PC_GET(brain_rate_scale); PC_GET(brain_cost); PC_GET(brain_candidate_mean);
    ClassDB::bind_method(D_METHOD("set_brain_recall", "kind"), &PendulumCart2Node::set_brain_recall);
    ClassDB::bind_method(D_METHOD("set_rig", "mass_share", "length2"), &PendulumCart2Node::set_rig);
    ClassDB::bind_method(D_METHOD("load_brain", "path"), &PendulumCart2Node::load_brain);
    ClassDB::bind_method(D_METHOD("save_brain", "path"), &PendulumCart2Node::save_brain);
    PC_GET(recall_situations); PC_GET(recall_baked); PC_GET(recall_with_rule); PC_GET(recall_used_share);
    PC_GET(brain_value_now); PC_GET(brain_value_error); PC_GET(brain_plan_tail);
    PC_GET(brain_efold_ticks); PC_GET(brain_horizon); PC_GET(plan_theta1); PC_GET(plan_theta2);
#undef PC_GET
}

void PendulumCart2Node::set_brain_options(int horizon, int candidates, bool coupling) {
    if (horizon > 0) o_.horizon = horizon;
    if (candidates > 0) o_.candidates = candidates;
    o_.coupling = coupling;
}

void PendulumCart2Node::set_brain_value(int kind) {
    o_.value = kind == 1 || kind == 2; o_.value_from = kind == 2 ? 1 : 0; oracle_ = kind == 3 ? 1.0 / 30.0 : 0.0;
    // The settings measured in plan §12.4: what followed is read with ten spreads of the rule's own doubt and a slow forgetting.
    o_.value_doubt = kind == 1 ? 10.0 : 0.0; o_.value_keep = kind == 1 ? 0.9999 : 0.9995;
}
void PendulumCart2Node::set_brain_recall(int kind) {
    o_.recall = kind >= 1 && kind <= 5; o_.recall_use = kind == 2 ? 1 : 0; teacher_ = kind == 2;
    o_.recall_credit = kind == 3 ? 1 : kind >= 4 ? 2 : 0; o_.recall_step = 0.3; o_.recall_imagine_block = kind == 5 ? 1 : 0;
    o_.imagine_threads = kind >= 4 ? static_cast<int>(std::min(8u, std::max(1u, std::thread::hardware_concurrency()))) : 0;   // the same numbers, sooner (§12.8)   // 5: the imagined memory renews its command every tick (§12.8)
         // 3: credit by the stretch (plan §12.6); 4: attempts in imagination (§12.7)
}
int PendulumCart2Node::recall_situations() const { auto* r = s_.brain().recall(); return r ? r->nodes() : 0; }
int PendulumCart2Node::recall_baked() const { auto* r = s_.brain().recall(); return r ? r->baked() : 0; }
int PendulumCart2Node::recall_with_rule() const { auto* r = s_.brain().recall(); return r ? r->with_rule() : 0; }
double PendulumCart2Node::recall_used_share() const { auto* r = s_.brain().recall(); return r ? r->used_share() : 0.0; }
double PendulumCart2Node::brain_value_now() const { return s_.brain().value_now(); }
double PendulumCart2Node::brain_value_error() const { return s_.brain().value_error_rms(); }
double PendulumCart2Node::brain_plan_tail() const { return s_.brain().plan_tail(); }

void PendulumCart2Node::configure(const String& driver, int64_t seed, double disturbance, double babble_s, double start_deg, double cap_s) {
    p_ = PendulumCart2Params{};
    p_.disturbance = disturbance > 0.0 ? disturbance : 0.0;
    if (mass_share_ > 0.0) p_.mass_share = mass_share_;
    if (length2_ > 0.0) p_.length2 = length2_;
    s_.set_value_oracle(oracle_); s_.set_recall_teacher(teacher_);
    s_.configure(p_, driver2_from_name(driver.utf8().get_data()), static_cast<uint64_t>(seed), o_,
                 static_cast<int>(std::max(0.0, babble_s) / p_.tick_dt), start_deg, cap_s);
}

void PendulumCart2Node::set_rig(double mass_share, double length2) { mass_share_ = mass_share; length2_ = length2; }
bool PendulumCart2Node::load_brain(const String& path) { return s_.load_brain(path.utf8().get_data()); }
bool PendulumCart2Node::save_brain(const String& path) const { return s_.brain().save(path.utf8().get_data()); }

double PendulumCart2Node::tick() { return s_.tick(); }
void   PendulumCart2Node::place() { s_.place(); }
void   PendulumCart2Node::tap(double d1, double d2) { s_.tap(d1, d2); }

int64_t PendulumCart2Node::steps() const { return s_.rig().observe().steps; }
int64_t PendulumCart2Node::encoder1() const { return s_.rig().observe().encoder1; }
int64_t PendulumCart2Node::encoder2() const { return s_.rig().observe().encoder2; }

double PendulumCart2Node::x() const { return s_.rig().truth().x; }
double PendulumCart2Node::v() const { return s_.rig().truth().v; }
double PendulumCart2Node::theta1() const { return s_.rig().truth().theta1; }
double PendulumCart2Node::theta2() const { return s_.rig().truth().theta2; }
double PendulumCart2Node::omega1() const { return s_.rig().truth().omega1; }
double PendulumCart2Node::omega2() const { return s_.rig().truth().omega2; }
double PendulumCart2Node::command() const { return s_.last_command(); }
int64_t PendulumCart2Node::ticks() const { return s_.ticks(); }
String PendulumCart2Node::trace_hash() const {
    char buf[32]; std::snprintf(buf, sizeof buf, "%016" PRIx64, s_.trace_hash());
    return String(buf);
}
double PendulumCart2Node::travel() const { return p_.travel; }
double PendulumCart2Node::stop() const { return p_.travel + p_.stop_margin; }
double PendulumCart2Node::length1() const { return p_.length1; }
double PendulumCart2Node::length2() const { return p_.length2; }
double PendulumCart2Node::tick_dt() const { return p_.tick_dt; }
double PendulumCart2Node::disturbance() const { return p_.disturbance; }

bool   PendulumCart2Node::babbling() const { return s_.babbling(); }
double PendulumCart2Node::babble_left_s() const { return s_.babble_left() * p_.tick_dt; }
double PendulumCart2Node::stretch_s() const { return s_.age_seconds(); }
int64_t PendulumCart2Node::stretches() const { return static_cast<int64_t>(s_.holds().size()); }
double PendulumCart2Node::last_stretch_s() const { return s_.holds().empty() ? 0.0 : s_.holds().back().seconds; }
double PendulumCart2Node::longest_stretch_s() const {
    double m = 0.0; for (auto const& h : s_.holds()) m = std::max(m, h.seconds);
    return m;
}
double PendulumCart2Node::median_stretch_s() const {
    auto const& h = s_.holds(); if (h.empty()) return 0.0;
    std::vector<double> v; for (size_t i = h.size() > 50 ? h.size() - 50 : 0; i < h.size(); ++i) v.push_back(h[i].seconds);
    std::sort(v.begin(), v.end());
    return 0.5 * (v[(v.size() - 1) / 2] + v[v.size() / 2]);
}
PackedFloat64Array PendulumCart2Node::recent_stretches() const {
    PackedFloat64Array out; auto const& h = s_.holds();
    for (size_t i = h.size() > 200 ? h.size() - 200 : 0; i < h.size(); ++i) out.push_back(h[i].seconds);
    return out;
}
int64_t PendulumCart2Node::falls() const { return s_.falls(); }
double PendulumCart2Node::up_share() const { return s_.up_share(); }
double PendulumCart2Node::effort() const { return s_.effort(); }

int64_t PendulumCart2Node::brain_learned() const { return s_.brain().learned(); }
double PendulumCart2Node::brain_error_deg() const { return s_.brain().error_rms() * 180.0 / M_PI; }
double PendulumCart2Node::brain_rate_scale() const { return s_.brain().rate_scale(); }
double PendulumCart2Node::brain_cost() const { return s_.brain().last_cost(); }
double PendulumCart2Node::brain_candidate_mean() const { return s_.brain().candidate_mean(); }
double PendulumCart2Node::brain_efold_ticks() const { return s_.brain().learned() >= 50 ? s_.brain().lean_efold_ticks() : 0.0; }
int64_t PendulumCart2Node::brain_horizon() const { return s_.brain().horizon(); }
static PackedFloat64Array pack(std::vector<double> const& v) { PackedFloat64Array a; for (double x : v) a.push_back(x); return a; }
PackedFloat64Array PendulumCart2Node::plan_theta1() const { return pack(s_.brain().plan_theta1()); }
PackedFloat64Array PendulumCart2Node::plan_theta2() const { return pack(s_.brain().plan_theta2()); }

}  // namespace godot
