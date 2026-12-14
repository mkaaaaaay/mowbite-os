#include "mowbite_bridge/inbox.h"

#include <utility>

namespace mowbite_bridge {

bool Inbox::Post(Arrival arrival) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (arrival.kind != Arrival::kMessage) {
    rest_.push_back(std::move(arrival));
    return true;
  }
  const std::size_t bytes = arrival.payload.size();
  if (arrival.topic == kStopTopic) {
    if (bytes > kMaxInputBytes || stops_.size() >= kMaxInboxStops) {
      ++dropped_;
      return false;
    }
    stops_.push_back(std::move(arrival));
    return true;
  }
  const std::size_t limit = arrival.topic == kRequestTopic ? kMaxRequestBytes : kMaxInputBytes;
  if (bytes > limit || rest_messages_ >= kMaxInbox || rest_bytes_ + bytes > kMaxInboxBytes) {
    ++dropped_;
    return false;
  }
  ++rest_messages_;
  rest_bytes_ += bytes;
  rest_.push_back(std::move(arrival));
  return true;
}

std::deque<Arrival> Inbox::Take(std::size_t* dropped) {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::deque<Arrival> arrivals;
  arrivals.swap(stops_);
  for (Arrival& arrival : rest_) arrivals.push_back(std::move(arrival));
  rest_.clear();
  rest_messages_ = 0;
  rest_bytes_ = 0;
  *dropped = dropped_;
  dropped_ = 0;
  return arrivals;
}

}  // namespace mowbite_bridge
