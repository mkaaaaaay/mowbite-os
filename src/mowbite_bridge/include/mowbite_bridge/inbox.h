#ifndef MOWBITE_BRIDGE_INBOX_H
#define MOWBITE_BRIDGE_INBOX_H

#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <string>

#include "mowbite_bridge/bridge_core.h"

namespace mowbite_bridge {

// Messages waiting at most besides the stops, and their bytes: a request carries a whole map (1.5 MB at most) as
// JSON text, the other inputs are short.
constexpr std::size_t kMaxInbox = 1000;
constexpr std::size_t kMaxInboxBytes = std::size_t{16} * 1000 * 1000;
constexpr std::size_t kMaxRequestBytes = std::size_t{4} * 1000 * 1000;
constexpr std::size_t kMaxInputBytes = std::size_t{64} * 1000;
// Stops waiting at most; any one of them stops the mower.
constexpr std::size_t kMaxInboxStops = 64;

// What the MQTT client's thread hands over to the executor; code, reachable and outer_next only with
// kConnectFailed.
struct Arrival {
  enum Kind { kMessage, kConnected, kLost, kConnectFailed } kind = kMessage;
  std::string topic;
  std::string payload;
  bool retained = false;
  ResponseRoute route;
  int code = 0;
  bool reachable = false;
  bool outer_next = false;
};

// The arrivals between the MQTT client's thread and the executor. Stops have a lane of their own: other messages
// never push them out, and they are taken first. A stop ends the commands that wait before it, else a start would run
// after the stop that was meant for it; those that only end something stay.
class Inbox {
 public:
  // False when the message is over the limit of its topic or its lane is full; connection changes always go in.
  bool Post(Arrival arrival);
  // The next arrival: a stop, else the oldest of the rest.
  std::optional<Arrival> Next();
  // The messages refused or ended by a stop since the last call.
  std::size_t TakeDropped();

 private:
  // With mutex_ held.
  void DropCommands();

  std::mutex mutex_;
  std::deque<Arrival> stops_;
  std::deque<Arrival> rest_;
  std::size_t rest_messages_ = 0;
  std::size_t rest_bytes_ = 0;
  std::size_t dropped_ = 0;
};

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_INBOX_H
