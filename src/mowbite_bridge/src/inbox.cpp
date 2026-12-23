#include "mowbite_bridge/inbox.h"

#include <algorithm>
#include <array>
#include <string_view>
#include <utility>

#include "mowbite_bridge/compat.h"

namespace mowbite_bridge {

namespace {

// What the host tells of itself; every other topic brings commands.
bool FromHost(const std::string& topic) {
  return topic == kAuthStatusTopic || topic == kHostStatusTopic || topic == kHostEventTopic ||
         topic == kHostRouteTopic || topic == kHostCellularTopic;
}

// Commands that only end something. Sent just before a stop they still act after it: a stop that finds the mower at
// rest ends no job that waits to go on.
constexpr std::array<std::string_view, 9> kHalts = {
    "mowing.pause", "mowing.abort",      "mowing.reset_job",   "docking.abort",          "undocking.abort",
    "setup.abort",  "calibration.abort", "manual_mowing.stop", "manual_mowing.blade_off"};
// Bytes of a message that is read for it.
constexpr std::size_t kMaxHaltBytes = 1000;

bool Halts(const Arrival& arrival) {
  if (arrival.retained || arrival.payload.size() > kMaxHaltBytes) return false;
  std::string name;
  if (arrival.topic == "action") {
    name = OwnAction(arrival.payload, true).value_or("");
  } else if (arrival.topic == kRequestTopic || arrival.topic == kConfirmedTopic || AppAccount(arrival.topic) ||
             RemoteClient(arrival.topic)) {
    const Json request = Json::parse(arrival.payload, nullptr, false);
    const auto method = request.is_object() ? request.find("method") : request.end();
    if (method != request.end() && method->is_string()) name = method->get<std::string>();
  }
  return std::find(kHalts.begin(), kHalts.end(), name) != kHalts.end();
}

}  // namespace

bool Inbox::Post(Arrival arrival) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (arrival.kind != Arrival::kMessage) {
    rest_.push_back(std::move(arrival));
    return true;
  }
  const std::size_t bytes = arrival.payload.size();
  if (arrival.topic == kStopTopic) {
    if (bytes > kMaxInputBytes) {
      ++dropped_;
      return false;
    }
    // Also for a stop that finds its lane full: the stops there would run before the commands. One the broker kept from
    // earlier stops nothing.
    if (!arrival.retained) DropCommands();
    if (stops_.size() >= kMaxInboxStops) {
      ++dropped_;
      return false;
    }
    stops_.push_back(std::move(arrival));
    return true;
  }
  const bool request = arrival.topic == kRequestTopic || RemoteClient(arrival.topic);
  const std::size_t limit = request ? kMaxRequestBytes : kMaxInputBytes;
  if (bytes > limit || rest_messages_ >= kMaxInbox || rest_bytes_ + bytes > kMaxInboxBytes) {
    ++dropped_;
    return false;
  }
  ++rest_messages_;
  rest_bytes_ += bytes;
  rest_.push_back(std::move(arrival));
  return true;
}

std::optional<Arrival> Inbox::Next() {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::deque<Arrival>& lane = stops_.empty() ? rest_ : stops_;
  if (lane.empty()) return std::nullopt;
  Arrival arrival = std::move(lane.front());
  lane.pop_front();
  if (&lane == &rest_ && arrival.kind == Arrival::kMessage) {
    --rest_messages_;
    rest_bytes_ -= arrival.payload.size();
  }
  return arrival;
}

std::size_t Inbox::TakeDropped() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(dropped_, 0);
}

void Inbox::DropCommands() {
  std::deque<Arrival> kept;
  for (Arrival& arrival : rest_) {
    if (arrival.kind != Arrival::kMessage || FromHost(arrival.topic) || Halts(arrival)) {
      kept.push_back(std::move(arrival));
      continue;
    }
    ++dropped_;
    --rest_messages_;
    rest_bytes_ -= arrival.payload.size();
  }
  rest_ = std::move(kept);
}

}  // namespace mowbite_bridge
