#include "mowbite_hold/firmware.h"

#include <cerrno>
#include <nlohmann/json.hpp>
#include <utility>

namespace mowbite_hold {

namespace {

// A few dozen bytes; anything much larger is no firmware hold.
constexpr size_t kMaxFileBytes = 4096;

FirmwareHold Unreadable(std::string error) {
  FirmwareHold hold;
  hold.closed = hold.unreadable = true;
  hold.error = std::move(error);
  return hold;
}

}  // namespace

FirmwareHold ReadFirmwareHold(const std::string& path) {
  std::string text;
  std::string error;
  const FileRead read = ReadSmallFile(path, kMaxFileBytes, &text, &error);
  if (read == FileRead::kMissing) return {};
  if (read == FileRead::kFailed) return Unreadable(std::move(error));
  const nlohmann::json value = read == FileRead::kText ? nlohmann::json::parse(text, nullptr, false) : nlohmann::json();
  const auto word = [&value](const char* key) {
    const auto it = value.find(key);
    return it != value.end() && it->is_string() ? it->get<std::string>() : std::string();
  };
  FirmwareHold hold;
  if (value.is_object()) {
    hold.id = word("id");
    hold.board = word("board");
  }
  if (hold.id.empty()) return Unreadable(path + " is no firmware hold");
  hold.closed = true;
  return hold;
}

std::string FirmwareHoldText(const FirmwareHold& hold) {
  if (hold.unreadable) return hold.error;
  return "the firmware of " + (hold.board.empty() ? std::string("a board") : "the board " + hold.board) +
         " is not finished";
}

FirmwareHoldWatch::FirmwareHoldWatch(std::string path) : path_(std::move(path)) {
}

const FirmwareHold& FirmwareHoldWatch::Poll() {
  if (path_.empty()) return hold_;
  int e = 0;
  const auto id = IdentityOf(path_, &e);
  if (!id) {
    seen_.reset();
    hold_ = e == ENOENT ? FirmwareHold() : Unreadable("cannot stat " + path_ + ": " + ErrorText(e));
  } else if (!seen_ || !(*seen_ == *id)) {
    hold_ = ReadFirmwareHold(path_);
    // One that cannot be read may be readable with the next poll; gone between stat and open: looked at again.
    seen_ = hold_.closed && !hold_.unreadable ? id : std::nullopt;
  }
  return hold_;
}

}  // namespace mowbite_hold
