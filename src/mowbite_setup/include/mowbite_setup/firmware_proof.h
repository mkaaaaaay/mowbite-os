// The proof for the firmware hold (mowbite_hold/firmware.h): what the OS saw of the new firmware of a board since the
// hold got its id, without a hold the versions of the boards alone. mowbite-host judges it and is the only one to end
// the hold.
#ifndef MOWBITE_SETUP_FIRMWARE_PROOF_H
#define MOWBITE_SETUP_FIRMWARE_PROOF_H

#include <deque>
#include <map>
#include <optional>
#include <string>

#include "mowbite_hold/firmware.h"
#include "mowbite_setup/link_sum.h"
#include "mowbite_setup/steps.h"

namespace mowbite_setup {

class FirmwareProof {
 public:
  // STOP as the proof needs it, of one hw/status.
  struct Stop {
    // The driver hears its board.
    bool heard = false;
    bool pressed = false;
    // The emergency names STOP.
    bool latched = false;
    // The driver that sent it.
    std::string source;
  };

  // A new id starts everything anew; a hold without an id gets no proof.
  void OnHold(const mowbite_hold::FirmwareHold& hold);
  bool held() const {
    return hold_.closed;
  }
  void OnStop(const Stop& stop, double now);
  // The version of each board, empty while unknown; another one starts everything but the versions anew.
  void OnFirmware(const std::map<std::string, std::string>& boards);
  // firmware_source of hw/capabilities.
  void OnSource(const std::string& source);
  void OnLink(const LinkSum& delta);
  // One solution of the GNSS receiver, fixed or not.
  void OnPosition(double now);

  // The counts to judge once they cover seconds, and what came out: no fault proves the link, a fault counts anew.
  const LinkSum* LinkDue(double seconds) const;
  void LinkJudged(const std::optional<json>& fault);

  // The text of the file when it changed since the last call.
  std::optional<std::string> TakeText();
  // The last text did not reach the disk.
  void WriteAgain();

 private:
  // STOP seen free, then pressed with its emergency, then free again.
  enum class Seen { kNothing, kFree, kPressed, kReleased };

  void Restart();
  json Body() const;

  mowbite_hold::FirmwareHold hold_;
  std::map<std::string, std::string> boards_;
  // The last version each board told, also while it tells none now.
  std::map<std::string, std::string> told_;
  std::string firmware_source_;
  Seen stop_ = Seen::kNothing;
  double stop_at_ = -1;
  std::string stop_source_;
  LinkSum link_;
  bool link_ok_ = false;
  json link_fault_;
  std::deque<double> positions_;
  bool positions_ok_ = false;
  json written_;
};

}  // namespace mowbite_setup

#endif  // MOWBITE_SETUP_FIRMWARE_PROOF_H
