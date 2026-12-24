#include "mowbite_setup/firmware_proof.h"

namespace mowbite_setup {

namespace {

// hw/status older than this breaks the row of STOP (s).
constexpr double kStopGap = 1.0;
// The receiver proves itself with this many solutions in this time (s).
constexpr double kPositionWindow = 10.0;
constexpr size_t kPositionCount = 10;

}  // namespace

void FirmwareProof::OnHold(const mowbite_hold::FirmwareHold& hold) {
  if (hold == hold_) return;
  const bool other = hold.id != hold_.id;
  hold_ = hold;
  if (!other) return;
  Restart();
  written_ = nullptr;
}

void FirmwareProof::Restart() {
  stop_ = Seen::kNothing;
  stop_at_ = -1;
  link_ = LinkSum();
  link_ok_ = false;
  link_fault_ = nullptr;
  positions_.clear();
  positions_ok_ = false;
}

void FirmwareProof::OnStop(const Stop& stop, double now) {
  const bool broken = !stop.heard || stop.source != stop_source_ || stop_at_ < 0 || now - stop_at_ > kStopGap;
  stop_at_ = now;
  stop_source_ = stop.source;
  if (stop_ == Seen::kReleased) return;
  if (broken) stop_ = Seen::kNothing;
  if (!stop.heard) return;
  if (stop_ == Seen::kNothing) {
    // While the emergency of STOP shows, a free STOP can be one the driver has not heard yet.
    if (!stop.pressed && !stop.latched) stop_ = Seen::kFree;
  } else if (stop_ == Seen::kFree) {
    if (stop.pressed && stop.latched) stop_ = Seen::kPressed;
  } else if (!stop.pressed) {
    stop_ = Seen::kReleased;
  }
}

void FirmwareProof::OnSource(const std::string& source) {
  firmware_source_ = source;
}

void FirmwareProof::OnFirmware(const std::map<std::string, std::string>& boards) {
  for (const auto& [board, version] : boards) {
    boards_[board] = version;
    // A driver that starts names no version for a while.
    if (version.empty()) continue;
    std::string& told = told_[board];
    if (!told.empty() && told != version) Restart();
    told = version;
  }
}

void FirmwareProof::OnLink(const LinkSum& delta) {
  if (hold_.id.empty() || link_ok_) return;
  link_.Add(delta);
}

const LinkSum* FirmwareProof::LinkDue(double seconds) const {
  return !hold_.id.empty() && !link_ok_ && link_.seconds >= seconds ? &link_ : nullptr;
}

void FirmwareProof::LinkJudged(const std::optional<json>& fault) {
  link_ok_ = !fault;
  link_fault_ = fault ? *fault : json();
  link_ = LinkSum();
}

void FirmwareProof::OnPosition(double now) {
  if (hold_.id.empty() || positions_ok_) return;
  positions_.push_back(now);
  while (now - positions_.front() > kPositionWindow) positions_.pop_front();
  positions_ok_ = positions_.size() >= kPositionCount;
}

json FirmwareProof::Body() const {
  json boards = json::object();
  for (const auto& [board, version] : boards_) boards[board] = version.empty() ? json() : json(version);
  if (hold_.id.empty()) return {{"id", nullptr}, {"boards", boards}, {"source", firmware_source_}};
  const char* const stop = stop_ == Seen::kNothing   ? "waiting"
                           : stop_ == Seen::kFree    ? "free"
                           : stop_ == Seen::kPressed ? "pressed"
                                                     : "released";
  return {{"id", hold_.id},          {"boards", boards},          {"source", firmware_source_}, {"stop", stop},
          {"link", link_ok_},        {"link_fault", link_fault_}, {"positions", positions_ok_}};
}

std::optional<std::string> FirmwareProof::TakeText() {
  json body = Body();
  if (body == written_) return std::nullopt;
  written_ = std::move(body);
  return written_.dump(-1, ' ', false, json::error_handler_t::replace);
}

void FirmwareProof::WriteAgain() {
  written_ = nullptr;
}

}  // namespace mowbite_setup
