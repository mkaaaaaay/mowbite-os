#ifndef TRON_GNSS_PORT_QUEUE_H
#define TRON_GNSS_PORT_QUEUE_H

#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace tron {

// What waits for the port to the RTK board. The port takes 4096 bytes at once and sends 11520 a second, and after a
// gap of the WLAN the corrections of many seconds come in one burst: each flush hands over what the port takes now and
// the rest stays, so that a burst is no error and reading goes on. Board commands go ahead of waiting RTCM.
class PortQueue {
 public:
  // Writes what fits now and returns the number of bytes, 0 when nothing fits, -1 on an error.
  using Put = std::function<ssize_t(const uint8_t* data, size_t size)>;

  // max_rtcm: bytes of RTCM that may wait; stall_s: a port that takes nothing for this long counts as broken.
  PortQueue(size_t max_rtcm, double stall_s) : max_rtcm_(max_rtcm), stall_s_(stall_s) {
  }

  void AddCommands(const std::string& commands) {
    commands_.insert(commands_.end(), commands.begin(), commands.end());
  }
  // False when it does not fit; nothing of it is kept then.
  bool AddRtcm(const std::vector<uint8_t>& data);
  // False on an error of the port or a stall.
  bool Flush(double now, const Put& put);
  // True once after RTCM went out completely.
  bool TakeRtcmSent();
  void Clear();

 private:
  // Hands over the front of data; nullopt on an error, else whether all of it went.
  std::optional<bool> PutFront(std::vector<uint8_t>& data, double now, const Put& put);

  size_t max_rtcm_;
  double stall_s_;
  std::vector<uint8_t> commands_;
  std::vector<uint8_t> rtcm_;
  bool rtcm_sent_ = false;
  // Since when the port takes nothing although something waits.
  std::optional<double> stuck_since_;
};

}  // namespace tron

#endif  // TRON_GNSS_PORT_QUEUE_H
