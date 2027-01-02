#include "tron_gnss/port_queue.h"

#include <algorithm>

namespace tron {

bool PortQueue::AddRtcm(const std::vector<uint8_t>& data) {
  if (rtcm_.size() + data.size() > max_rtcm_) return false;
  rtcm_.insert(rtcm_.end(), data.begin(), data.end());
  return true;
}

std::optional<bool> PortQueue::PutFront(std::vector<uint8_t>& data, double now, const Put& put) {
  while (!data.empty()) {
    const ssize_t n = put(data.data(), data.size());
    if (n < 0) return std::nullopt;
    if (n == 0) {
      if (!stuck_since_) stuck_since_ = now;
      if (now - *stuck_since_ >= stall_s_) return std::nullopt;
      return false;
    }
    stuck_since_.reset();
    data.erase(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(std::min(static_cast<size_t>(n), data.size())));
  }
  return true;
}

bool PortQueue::Flush(double now, const Put& put) {
  const std::optional<bool> commands = PutFront(commands_, now, put);
  if (!commands) return false;
  if (!*commands || rtcm_.empty()) return true;
  const std::optional<bool> rtcm = PutFront(rtcm_, now, put);
  if (!rtcm) return false;
  if (*rtcm) rtcm_sent_ = true;
  return true;
}

bool PortQueue::TakeRtcmSent() {
  const bool sent = rtcm_sent_;
  rtcm_sent_ = false;
  return sent;
}

void PortQueue::Clear() {
  commands_.clear();
  rtcm_.clear();
  rtcm_sent_ = false;
  stuck_since_.reset();
}

}  // namespace tron
