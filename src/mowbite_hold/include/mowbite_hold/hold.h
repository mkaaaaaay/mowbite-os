#ifndef MOWBITE_HOLD_HOLD_H
#define MOWBITE_HOLD_HOLD_H

#include <cstdint>
#include <optional>
#include <string>

#include "mowbite_hold/file_io.h"
#include "mowbite_hold/firmware.h"

namespace mowbite_hold {

// The hold of an update (system.hold, updater contract 3.5): while it lasts nothing starts the wheels or the blade.
// The logic grants it and writes <data_dir>/hold.json; the drivers read that file themselves, so the hold also stands
// without the logic and right after a restart.

// Longest hold, counted on the monotonic clock from the time it was set or read: an updater that never comes back
// holds the mower at most this long, whatever the wall clock says after a power loss.
constexpr int64_t kMaxHoldSeconds = 1800;

// hold.json: {"until": <unix s>, "set_at": <unix s>, "owner": <who holds>}, owner only where one was named.
struct HoldRecord {
  int64_t until = 0;
  int64_t set_at = 0;
  std::string owner = {};
};

// Longest name of an owner.
constexpr size_t kMaxHoldOwner = 32;

// Both times as integers, else empty; an owner that is no name counts as none.
std::optional<HoldRecord> ParseHold(const std::string& text);
std::string HoldText(const HoldRecord& record);

// Seconds left of a hold at wall time now_wall: until - now_wall, at least 0 and at most kMaxHoldSeconds.
int64_t HoldSeconds(const HoldRecord& record, int64_t now_wall);

struct HoldFile {
  enum class State { kMissing, kRecord, kUnreadable };
  State state = State::kMissing;
  HoldRecord record;
  // kUnreadable: why.
  std::string error;
};

HoldFile ReadHoldFile(const std::string& path);
// Whole or not at all: written next to it as <path>.tmp, synced, renamed over it, the folder synced.
bool WriteHoldFile(const std::string& path, const HoldRecord& record, std::string* error);
// Removes it and syncs the folder; a file that is not there counts as removed.
bool RemoveHoldFile(const std::string& path, std::string* error);

// A hold on the monotonic clock: it ends HoldSeconds after it started, whatever the wall clock does meanwhile.
class HoldTimer {
 public:
  void Start(const HoldRecord& record, double now_mono, int64_t now_wall);
  void Clear();
  bool Active(double now_mono) const;
  // Whether it runs for a named owner other than owner: only that one may change or end it.
  bool OfAnother(const std::string& owner, double now_mono) const;
  // The record it started from, empty when cleared.
  const std::optional<HoldRecord>& record() const {
    return record_;
  }
  // until of the record while active, else 0.
  int64_t Until(double now_mono) const;

 private:
  std::optional<HoldRecord> record_;
  double end_mono_ = 0;
};

struct HoldView {
  bool held = false;
  // The file is there but cannot be read or is not a hold: held until it changes or goes (fail-closed).
  bool unreadable = false;
  // unix s, 0 when not held or unreadable.
  int64_t until = 0;
  std::string error;
  // Why the firmware hold beside the file holds as well (firmware.h), empty while it is open. It has no end in time.
  std::string firmware;

  // Whether both are told alike in a log.
  bool SameAs(const HoldView& other) const {
    return held == other.held && unreadable == other.unreadable && until == other.until && firmware == other.firmware;
  }
};

// The drivers' view of the file and of the firmware hold in the same folder, so that no driver knows only one of them:
// one stat each per poll, read again only when the file changed.
class HoldWatch {
 public:
  // An empty path never holds.
  explicit HoldWatch(const std::string& path);
  HoldView Poll(double now_mono, int64_t now_wall);
  const std::string& path() const {
    return path_;
  }

 private:
  HoldView PollHold(double now_mono, int64_t now_wall);

  std::string path_;
  FirmwareHoldWatch firmware_;
  std::optional<FileIdentity> seen_;
  HoldTimer timer_;
  bool unreadable_ = false;
  std::string error_;
};

}  // namespace mowbite_hold

#endif  // MOWBITE_HOLD_HOLD_H
