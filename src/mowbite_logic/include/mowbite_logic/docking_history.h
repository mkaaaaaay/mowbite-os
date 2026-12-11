#ifndef MOWBITE_LOGIC_DOCKING_HISTORY_H
#define MOWBITE_LOGIC_DOCKING_HISTORY_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

#include "mowbite_logic/reasons.h"

namespace mowbite_logic {

// The tries of docking, oldest first, as <data_dir>/docking_history.jsonl keeps them one per line: at most kMaxTries
// tries and kMaxBytes bytes, the oldest go first. A try is a JSON object: t (unix s, null without a safe clock), job_id
// (or null), try (1 on), guide (position or marker), result (docked, retry, failed, aborted), reason (a code, null when
// docked), gate {across m, heading deg, accuracy m} or null, rtk {approach, gate} (fixed or not, null where it did not
// get there), contact {along m past the station on its line, gate_s, charge_s, current A} or null, nudges.
class DockingHistory {
 public:
  static constexpr size_t kMaxTries = 50;
  static constexpr size_t kMaxBytes = 256 * 1024;
  static constexpr char kFile[] = "docking_history.jsonl";

  // The try on its way, none between tries.
  json* current() {
    return open_ ? &*open_ : nullptr;
  }
  // Opens a try with its first fields; one still open is dropped.
  void Begin(json record);
  // The open try ends with result and reason (empty: null) and joins the tries; nothing without one.
  void End(const std::string& result, const std::string& reason);
  // The tries of the file, objects only, the newest kept within the limits. The open try stays.
  void Restore(const json& tries);
  const std::deque<json>& tries() const {
    return tries_;
  }
  // The text of the file; version counts each change of the tries.
  std::string Text() const;
  uint64_t version() const {
    return version_;
  }

 private:
  void Trim();

  std::deque<json> tries_;
  // Bytes of the file: each try and its line end.
  size_t bytes_ = 0;
  std::optional<json> open_;
  uint64_t version_ = 0;
};

// The tries in the text of the file, as an array; lines that are no JSON object are left out.
json ParseDockingHistory(const std::string& text);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_DOCKING_HISTORY_H
