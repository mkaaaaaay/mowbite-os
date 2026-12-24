#ifndef MOWBITE_HOLD_FIRMWARE_H
#define MOWBITE_HOLD_FIRMWARE_H

#include <optional>
#include <string>

#include "mowbite_hold/file_io.h"

namespace mowbite_hold {

// The firmware hold: mowbite-host writes <data_dir>/firmware-hold.json before the first byte to a board and removes it
// once the board has proven its firmware. It is a state, no emergency: while the file is there nothing drives and no
// blade turns, whatever it says and whatever is released. The drivers and S2 each read it themselves.
constexpr char kFirmwareHoldFile[] = "firmware-hold.json";
// The proof of the setup program for it ({"id", ...}), which mowbite-host judges.
constexpr char kFirmwareProofFile[] = "firmware-proof.json";

struct FirmwareHold {
  bool closed = false;
  // The file is there but cannot be read or names no id: closed, and no proof can belong to it.
  bool unreadable = false;
  // Of this hold and its proof: mowbite-host takes a new one for every start of a new firmware.
  std::string id;
  // The board, empty when it is not known.
  std::string board;
  // English, why it is unreadable.
  std::string error;

  bool operator==(const FirmwareHold& other) const {
    return closed == other.closed && unreadable == other.unreadable && id == other.id && board == other.board &&
           error == other.error;
  }
};

// {"id": <hex>, "board": <name or null>, ...}. The file missing: open; anything else: closed.
FirmwareHold ReadFirmwareHold(const std::string& path);
// For the log of a reader.
std::string FirmwareHoldText(const FirmwareHold& hold);

// The readers' view of the file: one stat per poll, read again only when the file changed.
class FirmwareHoldWatch {
 public:
  // An empty path is never closed.
  explicit FirmwareHoldWatch(std::string path);
  const FirmwareHold& Poll();
  const FirmwareHold& last() const {
    return hold_;
  }
  const std::string& path() const {
    return path_;
  }

 private:
  std::string path_;
  std::optional<FileIdentity> seen_;
  FirmwareHold hold_;
};

}  // namespace mowbite_hold

#endif  // MOWBITE_HOLD_FIRMWARE_H
