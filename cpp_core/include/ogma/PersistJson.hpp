// =============================================================================
// PersistJson.hpp -- small helpers for complete module snapshots
// =============================================================================
//
// JSON has no NaN or infinity: nlohmann writes them as null and a later get<double>() throws, so a
// state that can hold one (an unset timer, a "no reading yet" sentinel) is written with jnum() and read
// with num().  Eigen vectors go through jvec()/vecf()/vecd().  A float widens to a double exactly and
// narrows back exactly, so floats round-trip bit for bit.  Added for brain persistence (2026-11-28).
#pragma once

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

namespace ogma::persist {

inline nlohmann::json jnum(double v) {
    if (std::isnan(v)) return "nan";
    if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
    return v;
}
inline double num(nlohmann::json const& j, double dflt = 0.0) {
    if (j.is_number()) return j.get<double>();
    if (j.is_string()) {
        auto const s = j.get<std::string>();
        if (s == "nan") return std::numeric_limits<double>::quiet_NaN();
        if (s == "inf") return std::numeric_limits<double>::infinity();
        if (s == "-inf") return -std::numeric_limits<double>::infinity();
    }
    return dflt;
}
template <class V> nlohmann::json jvec(V const& v) {   // any Eigen vector; non-finite entries via jnum
    nlohmann::json a = nlohmann::json::array();
    for (Eigen::Index i = 0; i < v.size(); ++i) a.push_back(jnum(double(v[i])));
    return a;
}
inline Eigen::VectorXf vecf(nlohmann::json const& j) {
    Eigen::VectorXf v(j.is_array() ? Eigen::Index(j.size()) : 0);
    for (Eigen::Index i = 0; i < v.size(); ++i) v[i] = float(num(j[size_t(i)]));
    return v;
}
inline Eigen::VectorXd vecd(nlohmann::json const& j) {
    Eigen::VectorXd v(j.is_array() ? Eigen::Index(j.size()) : 0);
    for (Eigen::Index i = 0; i < v.size(); ++i) v[i] = num(j[size_t(i)]);
    return v;
}

}  // namespace ogma::persist
