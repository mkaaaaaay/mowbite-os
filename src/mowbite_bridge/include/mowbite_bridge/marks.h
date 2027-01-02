#ifndef MOWBITE_BRIDGE_MARKS_H
#define MOWBITE_BRIDGE_MARKS_H

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <string_view>

namespace mowbite_bridge {

// A command that gives back a mark older than this is refused.
constexpr double kMarkMaxAgeS = 10;

// The mark of every robot_state/json: a command that sets wheels or blade going or releases the emergency gives the
// last one back, so that one held up on its way does nothing any more. It is the run of the bridge and the ms of its
// steady clock, opaque for a client.
class Marks {
 public:
  enum class Verdict {
    kGood,
    // Older than kMarkMaxAgeS.
    kAge,
    // Of an earlier run, or never given.
    kRestart,
  };
  struct Reading {
    Verdict verdict = Verdict::kRestart;
    // With kAge.
    double age_s = 0;
    // With kGood: latch_count of that robot_state.
    uint32_t latch_count = 0;
  };

  // run: another text at every start; empty takes a random one.
  explicit Marks(std::string run = "");

  // The mark of a robot_state with this latch_count sent at now (s on the steady clock), never the same twice.
  std::string Give(double now, uint32_t latch_count);
  Reading Read(std::string_view mark, double now) const;

 private:
  struct Given {
    int64_t ms = 0;
    uint32_t latch_count = 0;
  };
  std::string prefix_;
  // Those no older than kMarkMaxAgeS at the last Give, oldest first.
  std::deque<Given> given_;
  int64_t last_ms_ = 0;
};

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_MARKS_H
