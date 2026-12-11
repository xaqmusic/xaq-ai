#pragma once
// StepperPersist -- the stepper's snapshot helpers (brain persistence, 2026-11-28).  Each component writes its run-time state
// into two JSON objects: `keep` (what it has learned, its running statistics and its instruments' books: restored in every
// restore) and `ep` (the EPISODE: where the body and the step are now and what they are doing -- the phase machine, the held
// targets, the timers, the references taken at engage; restored only for an exact continuation, and left at the fresh values
// when the body has been moved and reset between runs).  Keys are the member names.  A key that is absent leaves the member
// as it is, so an older snapshot still loads.  Floats and doubles go through ogma::persist::jnum/num (JSON has no NaN or
// infinity; a float widens to a double and narrows back exactly), integers exactly.
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>
#include <vector>
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include "ogma/PersistJson.hpp"
#include "ogma/body/LegKinematics.hpp"

namespace ogma::stepper::pio {

using nlohmann::json;

inline json put(double v) { return ogma::persist::jnum(v); }
inline json put(float v) { return ogma::persist::jnum(double(v)); }
inline json put(bool v) { return json(v); }
inline json put(const std::string& v) { return json(v); }
inline json put(const body::Vec3f& v) { return json::array({put(v.x), put(v.y), put(v.z)}); }
template <class T, std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool>, int> = 0>
json put(T v) { return json(v); }
template <class T, std::enable_if_t<std::is_enum_v<T>, int> = 0>
json put(T v) { return json(int(v)); }
template <class T, std::size_t N> json put(const std::array<T, N>& a) {
    json o = json::array(); for (auto const& e : a) o.push_back(put(e)); return o;
}
template <class T> json put(const std::vector<T>& a) {
    json o = json::array(); for (auto const& e : a) o.push_back(put(e)); return o;
}
template <int R, int C, int O, int MR, int MC> json put(const Eigen::Matrix<double, R, C, O, MR, MC>& m) {   // fixed size, storage order
    json o = json::array(); for (Eigen::Index i = 0; i < m.size(); ++i) o.push_back(put(m.data()[i])); return o;
}

inline void get(const json& j, double& v) { v = ogma::persist::num(j, v); }
inline void get(const json& j, float& v) { v = float(ogma::persist::num(j, double(v))); }
inline void get(const json& j, bool& v) { if (j.is_boolean()) v = j.get<bool>(); }
inline void get(const json& j, std::string& v) { if (j.is_string()) v = j.get<std::string>(); }
inline void get(const json& j, body::Vec3f& v) { if (j.is_array() && j.size() == 3) { get(j[0], v.x); get(j[1], v.y); get(j[2], v.z); } }
template <class T, std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool>, int> = 0>
void get(const json& j, T& v) { if (j.is_number_integer()) v = j.get<T>(); }
template <class T, std::enable_if_t<std::is_enum_v<T>, int> = 0>
void get(const json& j, T& v) { if (j.is_number_integer()) v = T(j.get<int>()); }
template <class T, std::size_t N> void get(const json& j, std::array<T, N>& a) {
    if (!j.is_array()) return;
    for (std::size_t i = 0; i < N && i < j.size(); ++i) get(j[i], a[i]);
}
template <class T> void get(const json& j, std::vector<T>& a) {
    if (!j.is_array()) return;
    a.assign(j.size(), T{}); for (std::size_t i = 0; i < j.size(); ++i) get(j[i], a[i]);
}
template <int R, int C, int O, int MR, int MC> void get(const json& j, Eigen::Matrix<double, R, C, O, MR, MC>& m) {
    if (!j.is_array() || Eigen::Index(j.size()) != m.size()) return;
    for (Eigen::Index i = 0; i < m.size(); ++i) get(j[std::size_t(i)], m.data()[i]);
}

// the member under its key, if the object holds it
template <class T> void get_if(const json& o, const char* key, T& v) {
    if (!o.is_object()) return;
    auto it = o.find(key); if (it != o.end()) get(*it, v);
}

} // namespace ogma::stepper::pio

#define SP_PUT(j, m) ((j)[#m] = ::ogma::stepper::pio::put(m))
#define SP_GET(j, m) ::ogma::stepper::pio::get_if((j), #m, (m))
