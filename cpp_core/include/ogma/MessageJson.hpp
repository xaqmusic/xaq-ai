// =============================================================================
// MessageJson.hpp -- bus messages to and from JSON, for snapshots
// =============================================================================
//
// A snapshot that must carry a message (an EPM's sub-rate token, a module's held input, the bus's
// last-value cache) needs it as data.  message_to_json returns null for a type it does not know, so a
// caller can tell "not carried" from "carried"; message_from_json returns nullptr for null or an unknown
// type.  Floats round-trip exactly (each float widens to a double that JSON prints in full).  Extend a
// type here when a snapshot needs it (2026-11-28, brain persistence).
#pragma once

#include <nlohmann/json.hpp>

#include "ogma/Topics.hpp"

namespace ogma {

nlohmann::json message_to_json(Message const& m);
MessagePtr     message_from_json(nlohmann::json const& j);

}  // namespace ogma
