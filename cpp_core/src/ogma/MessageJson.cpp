// MessageJson.cpp -- see MessageJson.hpp.
#include "ogma/MessageJson.hpp"

#include <memory>
#include <vector>

namespace ogma {
namespace {

nlohmann::json vec(Eigen::VectorXf const& v) { return std::vector<float>(v.data(), v.data() + v.size()); }
Eigen::VectorXf vec(nlohmann::json const& j) {
    if (!j.is_array()) return {};
    auto f = j.get<std::vector<float>>();
    return Eigen::Map<const Eigen::VectorXf>(f.data(), Eigen::Index(f.size()));
}
void base_to(Message const& m, nlohmann::json& j) { j["tick_id"] = m.tick_id; j["producer_id"] = m.producer_id; }
void base_from(nlohmann::json const& j, Message& m) {
    m.tick_id = j.value("tick_id", uint64_t(0)); m.producer_id = j.value("producer_id", std::string());
}

}  // namespace

nlohmann::json message_to_json(Message const& m) {
    nlohmann::json j;
    if (auto const* r = dynamic_cast<RealityToken const*>(&m)) {
        j["type"] = "RealityToken";
        j["winner_id"] = r->winner_id;           j["quant_error"] = r->quant_error;
        j["expected_error"] = r->expected_error; j["transition_surp"] = r->transition_surp;
        j["tle"] = r->tle;                       j["novelty_threshold"] = r->novelty_threshold;
        j["is_novel"] = r->is_novel;             j["just_baked"] = r->just_baked;
        j["just_pruned"] = r->just_pruned;       j["just_mitosis"] = r->just_mitosis;
        j["node_count"] = r->node_count;         j["baked_count"] = r->baked_count;
        j["mitosis_count"] = r->mitosis_count;   j["drift_count"] = r->drift_count;
        j["pruned_ids"] = r->pruned_ids;         j["history_trace"] = r->history_trace;
        j["predicted_pathway"] = r->predicted_pathway;
        j["latent"] = vec(r->latent);            j["winner_prototype"] = vec(r->winner_prototype);
    } else if (auto const* p = dynamic_cast<ProprioToken const*>(&m)) {
        j["type"] = "ProprioToken"; j["values"] = vec(p->values); j["sensor"] = p->sensor;
    } else if (auto const* e = dynamic_cast<EnvEvent const*>(&m)) {
        j["type"] = "EnvEvent"; j["name"] = e->name; j["intensity"] = e->intensity;
    } else {
        return nullptr;
    }
    base_to(m, j);
    return j;
}

MessagePtr message_from_json(nlohmann::json const& j) {
    if (!j.is_object()) return nullptr;
    const std::string t = j.value("type", std::string());
    if (t == "RealityToken") {
        auto r = std::make_shared<RealityToken>();
        base_from(j, *r);
        r->winner_id = j.value("winner_id", -1);           r->quant_error = j.value("quant_error", 0.0f);
        r->expected_error = j.value("expected_error", 0.0f); r->transition_surp = j.value("transition_surp", 0.0f);
        r->tle = j.value("tle", 0.0f);                     r->novelty_threshold = j.value("novelty_threshold", 0.0f);
        r->is_novel = j.value("is_novel", false);          r->just_baked = j.value("just_baked", false);
        r->just_pruned = j.value("just_pruned", false);    r->just_mitosis = j.value("just_mitosis", false);
        r->node_count = j.value("node_count", 0);          r->baked_count = j.value("baked_count", 0);
        r->mitosis_count = j.value("mitosis_count", 0);    r->drift_count = j.value("drift_count", 0);
        r->pruned_ids = j.value("pruned_ids", std::vector<int>{});
        r->history_trace = j.value("history_trace", std::vector<int>{});
        r->predicted_pathway = j.value("predicted_pathway", std::vector<int>{});
        r->latent = vec(j.value("latent", nlohmann::json()));
        r->winner_prototype = vec(j.value("winner_prototype", nlohmann::json()));
        return r;
    }
    if (t == "ProprioToken") {
        auto p = std::make_shared<ProprioToken>();
        base_from(j, *p);
        p->values = vec(j.value("values", nlohmann::json())); p->sensor = j.value("sensor", std::string());
        return p;
    }
    if (t == "EnvEvent") {
        auto e = std::make_shared<EnvEvent>();
        base_from(j, *e);
        e->name = j.value("name", std::string()); e->intensity = j.value("intensity", 1.0f);
        return e;
    }
    return nullptr;
}

}  // namespace ogma
