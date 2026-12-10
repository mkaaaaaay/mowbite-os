#include "mowbite_logic/docking_history.h"

#include <sstream>
#include <utility>

namespace mowbite_logic {

namespace {
size_t LineBytes(const json& record) {
  return record.dump().size() + 1;
}
}  // namespace

void DockingHistory::Begin(json record) {
  open_ = std::move(record);
}

void DockingHistory::End(const std::string& result, const std::string& reason) {
  if (!open_) return;
  json record = std::move(*open_);
  open_.reset();
  record["result"] = result;
  record["reason"] = reason.empty() ? json() : json(reason);
  bytes_ += LineBytes(record);
  tries_.push_back(std::move(record));
  Trim();
  ++version_;
}

void DockingHistory::Restore(const json& tries) {
  tries_.clear();
  bytes_ = 0;
  if (tries.is_array()) {
    for (const auto& record : tries) {
      if (!record.is_object()) continue;
      bytes_ += LineBytes(record);
      tries_.push_back(record);
    }
  }
  Trim();
  ++version_;
}

void DockingHistory::Trim() {
  while (!tries_.empty() && (tries_.size() > kMaxTries || bytes_ > kMaxBytes)) {
    bytes_ -= LineBytes(tries_.front());
    tries_.pop_front();
  }
}

std::string DockingHistory::Text() const {
  std::string text;
  text.reserve(bytes_);
  for (const auto& record : tries_) {
    text += record.dump();
    text += '\n';
  }
  return text;
}

json ParseDockingHistory(const std::string& text) {
  json tries = json::array();
  std::istringstream lines(text);
  std::string line;
  while (std::getline(lines, line)) {
    json record = json::parse(line, nullptr, false);
    if (record.is_object()) tries.push_back(std::move(record));
  }
  return tries;
}

}  // namespace mowbite_logic
