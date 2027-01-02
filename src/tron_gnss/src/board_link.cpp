#include "tron_gnss/board_link.h"

namespace tron {

void BoardLink::OnPortOpened() {
  state_ = BoardState::kUnknown;
  last_forward_.reset();
  first_forward_.reset();
  heard_ = false;
  active_ = false;
  pending_reset_ = false;
  version_told_ = false;
  version_asked_ = 0;
  next_ask_.reset();
}

void BoardLink::OnBoardReport(bool on, double now) {
  // Only a fall back from ON is worth a reset; a first OFF (unknown -> OFF) just waits for ON, and ON again drops it.
  if (state_ == BoardState::kOn && !on && config_.reset_on_off && wanted(now)) pending_reset_ = true;
  if (on) pending_reset_ = false;
  state_ = on ? BoardState::kOn : BoardState::kOff;
  if (!on) {
    last_forward_.reset();
    first_forward_.reset();
  }
  heard_ = true;
}

bool BoardLink::wanted(double now) const {
  return last_rtcm_ && now - *last_rtcm_ <= config_.active_window_s;
}

bool BoardLink::OnRtcm(size_t bytes, double now) {
  last_rtcm_ = now;
  if (!heard_ || (config_.gate && state_ != BoardState::kOn)) {
    dropped_bytes_ += bytes;
    return false;
  }
  forwarded_bytes_ += bytes;
  return true;
}

bool BoardLink::AskVersion(double now) {
  if (!heard_ || version_told_ || version_asked_ >= config_.version_asks) return false;
  const bool due = next_ask_ && now >= *next_ask_;
  if (due) version_asked_++;
  if (due || !next_ask_) next_ask_ = now + config_.version_wait_s;
  return due;
}

std::string BoardLink::Poll(double now) {
  std::string out;
  if (AskVersion(now)) out += kBoardAskVersion;
  if (!heard_ || !wanted(now)) {
    active_ = false;
    pending_reset_ = false;
    return out;
  }
  if (!active_) {
    active_ = true;
    next_on_ = now;
  }
  if (pending_reset_ && (!last_reset_ || now - *last_reset_ >= config_.min_reset_gap_s)) {
    pending_reset_ = false;
    last_reset_ = now;
    resets_++;
    out += kBoardReset;
    next_on_ = now;
  }
  if (now >= next_on_) {
    out += kBoardRtkOn;
    next_on_ = now + config_.keepalive_s;
  }
  return out;
}

std::optional<double> BoardLink::host_correction_age(double now) const {
  if (!last_forward_) return std::nullopt;
  return now - *last_forward_;
}

std::optional<double> BoardLink::host_passing(double now) const {
  if (!first_forward_) return std::nullopt;
  return now - *first_forward_;
}

}  // namespace tron
