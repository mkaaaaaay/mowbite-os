#ifndef MOWBITE_LOGIC_REST_STOPS_H
#define MOWBITE_LOGIC_REST_STOPS_H

#include <cstdint>
#include <optional>

namespace mowbite_logic {

// Tells from SafetyStatus.rest_stops when a stop found the mower at rest. The first status only sets the count, which
// begins at 0 with every start of mowbite_safety.
class RestStops {
 public:
  bool Another(uint32_t count) {
    const bool another = last_ && count != *last_ && count > 0;
    last_ = count;
    return another;
  }

 private:
  std::optional<uint32_t> last_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_REST_STOPS_H
