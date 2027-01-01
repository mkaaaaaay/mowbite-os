#ifndef MOWBITE_NET_MODEM_ASK_H
#define MOWBITE_NET_MODEM_ASK_H

#include <optional>

namespace mowbite_net {

// When the host is asked for its modem during an alarm (mowbite/host/modem). Each request ends by itself, so nothing
// keeps the modem on once the OS is gone.
class ModemAsk {
 public:
  static constexpr double kEveryS = 30.0;
  static constexpr int kSeconds = 90;

  // The seconds to ask for now: kSeconds every kEveryS while wanted, 0 once after it, else nothing.
  std::optional<int> Next(bool wanted, double mono) {
    if (wanted) {
      if (next_ && mono < *next_) return std::nullopt;
      next_ = mono + kEveryS;
      return kSeconds;
    }
    if (!next_) return std::nullopt;
    next_.reset();
    return 0;
  }

 private:
  // mono of the next request, none while not wanted.
  std::optional<double> next_;
};

}  // namespace mowbite_net

#endif  // MOWBITE_NET_MODEM_ASK_H
