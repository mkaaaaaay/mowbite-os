#ifndef MOWBITE_BRIDGE_EVENT_BUILDER_H
#define MOWBITE_BRIDGE_EVENT_BUILDER_H

#include <nlohmann/json.hpp>
#include <string>

namespace mowbite_bridge {

// An event for events/json: id (a new random one when empty), t, type, then the details; non-object details and their
// keys id, t, type are dropped.
nlohmann::ordered_json BuildEvent(const std::string& type, const nlohmann::ordered_json& details, double t,
                                  const std::string& id = "");

// Random digits and letters (0-9, A-Z, a-z).
std::string RandomId(std::size_t length = 32);

// An id for an MQTT client that nobody can know: a broker ends the connection of a client when another one comes with
// its id. Drawn from the random device alone, as other random ids of the process go out; 23 characters, which every
// broker takes.
std::string RandomClientId();

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_EVENT_BUILDER_H
