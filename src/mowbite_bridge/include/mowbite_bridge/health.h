#ifndef MOWBITE_BRIDGE_HEALTH_H
#define MOWBITE_BRIDGE_HEALTH_H

#include <optional>
#include <string>
#include <vector>

namespace mowbite_bridge {

// The parts of mowbite_health (HEALTHCHECK of the image) that need no broker.

struct BrokerAddress {
  std::string host;
  int port = 0;
};

// MOWBITE_MQTT_HOST and MOWBITE_MQTT_PORT as given (null when unset), 127.0.0.1:1883 by default; nullopt and why for a
// port that is not a number from 1 to 65535.
std::optional<BrokerAddress> BrokerFromEnvironment(const char* host, const char* port, std::string* error);

// The key of the bridge at the internal listener of the login, as mqtt_key_file and mqtt_internal_port of the bridge
// in stack.yaml: behind an armed login the outer port passes on nothing.
constexpr char kHealthKeyFile[] = "/etc/mowbite/broker/bridge.key";
constexpr int kHealthInternalPort = 1884;

struct HealthWay {
  int port = 0;
  std::string user;  // empty: anonymous
  std::string password;
};

// Where mowbite_health asks, in this order: with a key (the text of the key file) the internal listener as the
// bridge, then the given port.
std::vector<HealthWay> HealthWays(const BrokerAddress& broker, const std::string& key_text);

// Empty for a robot_state/json of a running stack (an object with current_state as text), else why not.
std::string RobotStateProblem(const std::string& payload);

// The first line of the halt note that the start of the stack leaves for mowbite_health, empty when it has none.
std::string HaltLine(const std::string& note);

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_HEALTH_H
