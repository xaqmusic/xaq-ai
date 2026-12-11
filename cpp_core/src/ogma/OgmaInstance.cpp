// =============================================================================
// OgmaInstance.cpp  --  Phase 3 minimal implementation
// =============================================================================
//
// One Bus, one Scheduler, a vector of modules.  Constructed from a
// GraphConfig; modules are instantiated via the global ModuleRegistry,
// each receives set_id() + on_setup() before the first tick().

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <nlohmann/json.hpp>
#include "ogma/GraphConfig.hpp"
#include "ogma/OgmaInstance.hpp"

#include <stdexcept>

#include <nlohmann/json.hpp>

#include "ogma/InProcessBus.hpp"

namespace ogma {

namespace detail {
std::unique_ptr<Scheduler> make_minimal_scheduler(
    Bus* bus, std::vector<ModulePtr>* modules,
    std::vector<EdgeSpec> boot_edges, bool auto_subscribe);
}

struct OgmaInstance::Impl {
    GraphConfig                                config;
    std::unique_ptr<Bus>                       bus;
    std::vector<ModulePtr>                     modules;
    std::unique_ptr<Scheduler>                 scheduler;
    std::string                                label;
};

OgmaInstance::OgmaInstance(GraphConfig config, std::unique_ptr<Bus> bus)
    : impl_(std::make_unique<Impl>()) {
    if (!bus) throw std::invalid_argument("OgmaInstance requires a non-null Bus");

    impl_->config = std::move(config);
    impl_->bus    = std::move(bus);

    // Instantiate every module declared in the config.
    auto& reg = ModuleRegistry::instance();
    // Audit instruments (2026-09-06, cell system audit).  Neither changes behaviour:
    //  * a config key the module's schema does not declare is silently dropped by
    //    on_setup (apply_param reads known keys only) -- seven such keys sat on the
    //    Cell planner's config block for months and read as live mechanism.  Warn
    //    once per key on stderr so a dropped param can never be silent again.
    //  * OGMA_DUMP_PARAMS=1 prints one JSON line per module with the params the
    //    module reports as EFFECTIVE (current_params(); "source":"current"), or,
    //    for modules that do not report, the declared config params ("declared").
    //    A harness can then assert an arm's lever actually landed (CLAUDE.md 3.2
    //    rule 7) instead of assuming it.
    const bool dump_params = [] {
        const char* e = std::getenv("OGMA_DUMP_PARAMS");
        return e && *e && std::string(e) != "0";
    }();
    for (auto const& spec : impl_->config.modules) {
        ModulePtr m = reg.create(spec.type);
        m->set_id(spec.id);
        {
            auto const schema = m->params_schema();
            for (auto const& [k, v] : spec.params) {
                if (!k.empty() && k[0] == '_') continue;            // _comment and friends
                bool known = false;
                for (auto const& ps : schema) if (ps.key == k) { known = true; break; }
                if (!known)
                    std::fprintf(stderr,
                        "[ogma] config warning: module '%s' (%s) has unknown param '%s' -- ignored\n",
                        spec.id.c_str(), spec.type.c_str(), k.c_str());
            }
        }
        m->on_setup(impl_->bus.get(), spec.params);
        if (dump_params) {
            nlohmann::json line;
            line["event"]  = "PARAMS";
            line["module"] = spec.id;
            line["type"]   = spec.type;
            auto cur = m->current_params();
            line["source"] = cur.empty() ? "declared" : "current";
            nlohmann::json pj = nlohmann::json::object();
            for (auto const& [k, v] : cur.empty() ? spec.params : cur)
                pj[k] = GraphConfig::param_to_json(v);
            line["params"] = pj;
            std::printf("%s\n", line.dump().c_str());
            std::fflush(stdout);
        }
        impl_->modules.push_back(std::move(m));
    }

    impl_->scheduler = detail::make_minimal_scheduler(
        impl_->bus.get(), &impl_->modules,
        impl_->config.edges,
        impl_->config.runtime.auto_subscribe);
}

OgmaInstance::~OgmaInstance() {
    // Modules teardown in reverse order so downstream modules unsub first.
    for (auto it = impl_->modules.rbegin(); it != impl_->modules.rend(); ++it)
        (*it)->on_teardown();
}

void OgmaInstance::tick() { impl_->scheduler->tick(); }

uint64_t OgmaInstance::tick_count() const { return impl_->scheduler->current_tick(); }

Bus*       OgmaInstance::bus()             { return impl_->bus.get(); }
Bus const* OgmaInstance::bus() const       { return impl_->bus.get(); }
Scheduler* OgmaInstance::scheduler()       { return impl_->scheduler.get(); }

Module* OgmaInstance::module(std::string_view id) {
    for (auto& m : impl_->modules)
        if (m->id() == id) return m.get();
    return nullptr;
}
Module const* OgmaInstance::module(std::string_view id) const {
    for (auto const& m : impl_->modules)
        if (m->id() == id) return m.get();
    return nullptr;
}

std::vector<Module*> OgmaInstance::modules() {
    std::vector<Module*> out;
    out.reserve(impl_->modules.size());
    for (auto& m : impl_->modules) out.push_back(m.get());
    return out;
}

GraphConfig const& OgmaInstance::config() const { return impl_->config; }

Scheduler::BatchId OgmaInstance::enqueue_hot_patch(GraphPatchBatch batch) {
    return impl_->scheduler->enqueue_hot_patch(std::move(batch));
}

std::vector<EdgeSpec> OgmaInstance::current_edges() const {
    return impl_->scheduler->edges();
}

void OgmaInstance::set_label(std::string l) { impl_->label = std::move(l); }
std::string const& OgmaInstance::label() const { return impl_->label; }

// ---------------------------------------------------------------------------
// Snapshot / clone (Phase 6.5.4)
// ---------------------------------------------------------------------------

nlohmann::json OgmaInstance::snapshot_state() const {
    nlohmann::json modules = nlohmann::json::object();
    nlohmann::json gates   = nlohmann::json::object();
    nlohmann::json params  = nlohmann::json::object();
    for (auto const& m : impl_->modules) {
        std::string const id(m->id());
        modules[id] = m->snapshot_state();
        // Per-primitive input gate (aux-send routing).  Sibling field at
        // the OgmaInstance level so per-module snapshot_state overrides
        // don't need to know about gate state — keeps the existing 9
        // HAS-snapshot modules unchanged.  Older snapshots without
        // `gates` restore with default-allow gates (back-compat).
        nlohmann::json allowed = nlohmann::json::array();
        for (auto const& p : m->allowed_producers()) allowed.push_back(p);
        gates[id] = {
            {"allowed",      std::move(allowed)},
            {"default_deny", m->is_input_default_deny()},
        };
        // The live-mutable params as they stand (2026-11-28, brain persistence): module state excludes
        // params (Module.hpp), so a param set at run time (a spec, the dash, a selector) would revert to
        // the config's value on restore.  Only HotMutable keys: the rest cannot have moved.
        nlohmann::json pj = nlohmann::json::object();
        ParamMap const cur = m->current_params();
        for (auto const& d : m->params_schema()) {
            if (d.mutability != ParamMutability::HotMutable) continue;
            auto it = cur.find(d.key);
            if (it != cur.end()) pj[d.key] = GraphConfig::param_to_json(it->second);
        }
        if (!pj.empty()) params[id] = std::move(pj);
    }
    return nlohmann::json{
        {"version", 1},
        {"tick",    impl_->scheduler->current_tick()},
        {"label",   impl_->label},
        {"modules", modules},
        {"gates",   gates},
        {"params",  params},
    };
}

void OgmaInstance::restore_state(nlohmann::json const& s) {
    if (s.is_null() || s.empty()) return;
    int version = s.value("version", 0);
    if (version != 1) {
        throw std::runtime_error("OgmaInstance::restore_state: unknown version " +
                                 std::to_string(version));
    }
    if (s.contains("label") && s["label"].is_string())
        impl_->label = s["label"].get<std::string>();
    if (s.contains("tick") && s["tick"].is_number_unsigned())
        impl_->scheduler->set_current_tick(s["tick"].get<uint64_t>());
    // Params first, then state: a param change may re-initialise a learner, and the saved state wins.
    // A key is applied only where it differs from the module's own value (a change can carry a side
    // effect, e.g. heading_offset marks a turn target as set).  Older snapshots carry no params.
    if (s.contains("params") && s["params"].is_object()) {
        for (auto& m : impl_->modules) {
            auto it = s["params"].find(std::string(m->id()));
            if (it == s["params"].end() || !it->is_object()) continue;
            ParamMap const cur = m->current_params();
            for (auto const& d : m->params_schema()) {
                if (d.mutability != ParamMutability::HotMutable) continue;
                auto jt = it->find(d.key);
                if (jt == it->end()) continue;
                auto ct = cur.find(d.key);
                if (ct != cur.end() && GraphConfig::param_to_json(ct->second) == *jt) continue;
                m->on_param_change(d.key, GraphConfig::param_from_json(*jt));
            }
        }
    }
    if (s.contains("modules") && s["modules"].is_object()) {
        for (auto& m : impl_->modules) {
            std::string id(m->id());
            auto it = s["modules"].find(id);
            if (it != s["modules"].end() && !it->is_null()) {
                try {
                    m->restore_state(*it);
                } catch (const std::exception& e) {
                    throw std::runtime_error("restore_state: module '" + id + "' (" + std::string(m->type_name()) + "): " + e.what());
                }
            }
        }
    }
    // Restore per-module gate state.  Missing field = clear/disable
    // (older snapshots predate the gate feature, default-allow stays).
    if (s.contains("gates") && s["gates"].is_object()) {
        for (auto& m : impl_->modules) {
            std::string const id(m->id());
            auto it = s["gates"].find(id);
            if (it == s["gates"].end() || !it->is_object()) continue;
            m->clear_allowed_producers();
            m->set_input_default_deny(
                it->value("default_deny", false));
            if (it->contains("allowed") && (*it)["allowed"].is_array())
                for (auto const& p : (*it)["allowed"])
                    m->on_producer_allowed(p.get<std::string>());
        }
    } else {
        // No gates field → reset to default-allow so we don't carry
        // stale per-module allowlists into a pre-gate-era snapshot.
        for (auto& m : impl_->modules) {
            m->clear_allowed_producers();
            m->set_input_default_deny(false);
        }
    }
}

std::unique_ptr<OgmaInstance> OgmaInstance::clone(bool through_text) const {
    // Construct a fresh InProcessBus.  If the source uses a non-InProcess
    // bus type, we can extend this later — for now, the Godot host always
    // uses InProcessBus.
    auto* src_bus = dynamic_cast<InProcessBus const*>(impl_->bus.get());
    if (!src_bus) {
        throw std::runtime_error(
            "OgmaInstance::clone: source bus is not InProcessBus; clone unsupported.");
    }

    auto new_bus = std::make_unique<InProcessBus>();
    auto* new_bus_raw = new_bus.get();

    // Construct the new instance from the SAME config — this re-instantiates
    // every module and runs on_setup so subscriptions are live before any
    // tick.  Modules start with their own (default) state; we restore right
    // after.
    auto cloned = std::make_unique<OgmaInstance>(impl_->config, std::move(new_bus));

    // Shallow-copy the bus topic cache — Messages are immutable so sharing
    // pointers between source and clone is safe.  Consumers in the clone
    // will see the same last-known values until they're overwritten by
    // fresh publishes on the clone's own bus.
    new_bus_raw->restore_topic_cache(src_bus->snapshot_topic_cache());
    new_bus_raw->set_tick_id(src_bus->current_tick_id());

    // Replay the cache to the clone's subscribers BEFORE the state goes in (2026-11-28): most modules keep
    // the latest copy of each input they subscribe to, refreshed on publish and never in a snapshot.  The
    // source's modules hold exactly these last values; the replay fills the clone's copies the same way.
    // The state restored next overwrites whatever the replay's handlers did to saved fields (a counter, a
    // point appended), so only an unsaved field can still differ -- which is what the shadow check is for.
    // A module that clears an input after using it clears it on restore (snapshots are taken at tick end).
    // A clone only: a restore in a new process starts with an empty cache, as at boot.
    {
        auto cache = src_bus->snapshot_topic_cache();
        std::vector<std::string> topics;
        topics.reserve(cache.size());
        for (auto const& [t, _] : cache) topics.push_back(t);
        std::sort(topics.begin(), topics.end());
        for (auto const& t : topics) if (cache[t]) new_bus_raw->publish(t, cache[t]);
    }

    // Apply per-module state snapshots.
    cloned->restore_state(through_text ? nlohmann::json::parse(snapshot_state().dump()) : snapshot_state());

    // Tag the clone for telemetry.
    cloned->set_label(impl_->label.empty() ? std::string("clone")
                                           : impl_->label + "_clone");
    return cloned;
}

// GraphConfig methods are implemented in GraphConfig.cpp.

} // namespace ogma
