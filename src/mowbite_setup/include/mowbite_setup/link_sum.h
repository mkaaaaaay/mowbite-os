#ifndef MOWBITE_SETUP_LINK_SUM_H
#define MOWBITE_SETUP_LINK_SUM_H

#include <cstdint>
#include <map>
#include <optional>
#include <string>

namespace mowbite_setup {

// hw/link_stats: counts since the start of the driver, stamp in s of its clock.
struct LinkCounts {
  double stamp = 0;
  uint64_t checksum_errors = 0;
  uint64_t length_errors = 0;
  uint64_t unknown_frames = 0;
  std::map<std::string, uint64_t> frames;
  std::map<uint16_t, uint64_t> unknown;
  uint32_t clear_seq = 0;
  // When clear_seq went to the board, s of the clock of stamp; 0 unknown.
  double clear_stamp = 0;
};

// The link counts summed up since a mark: errors over all of it, frames and seconds only between two hw/link_stats
// of one driver, for the rates.
struct LinkSum {
  uint64_t checksum_errors = 0;
  uint64_t length_errors = 0;
  uint64_t unknown_frames = 0;
  std::map<std::string, uint64_t> frames;
  std::map<uint16_t, uint64_t> unknown;
  double seconds = 0;
  int messages = 0;

  void Add(const LinkSum& other);
};

// What counts brought since before_it, the message before (none: the first one).
LinkSum LinkSince(const std::optional<LinkCounts>& before_it, const LinkCounts& counts);

}  // namespace mowbite_setup

#endif  // MOWBITE_SETUP_LINK_SUM_H
