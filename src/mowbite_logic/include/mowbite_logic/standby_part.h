#ifndef MOWBITE_LOGIC_STANDBY_PART_H
#define MOWBITE_LOGIC_STANDBY_PART_H

#include <optional>

#include "mowbite_logic/logic_types.h"

namespace mowbite_logic {

// Waking takes at least this long (s), so that the answer of the platform to the last request is in, and at most
// kWakeMost: then it drives without sight as it always did, and not at all while the platform still rests.
constexpr double kWakeLeast = 3.0;
constexpr double kWakeMost = 15.0;

// What the core knows of the standing mower at a tick.
struct StandFacts {
  // IDLE or a pause only the user ends, and nothing is announced, checked, held for an update or told by the theft
  // alarm.
  bool quiet = false;
  // The sensors ahead ran for kBlindClear s, or obstacles stop nothing. On the station the heading may come only as
  // the drive begins: pictures without a pose count as running.
  bool sees = true;
  bool emergency = false;
  bool docked = false;
};

// The standby of a mower that only stands (hw/standby_request): cameras and clocks of the platform rest until someone
// is at it or it is to drive. Only with the setting standby and where hw/capabilities offers it. It never looks like a
// free way: the sensors say that they do not see, and no drive begins before the platform is awake.
class StandbyPart {
 public:
  explicit StandbyPart(double wait) : wait_(wait) {}

  void SetOn(bool on) { on_ = on; }
  void SetOffered(bool offered) { offered_ = offered; }
  // Someone watches a camera.
  void SetWatched(bool watched) { watched_ = watched; }
  // hw/standby: whether the platform rests.
  void OnPlatform(bool resting);
  // Someone is at the mower or the app, or it is to drive: it wakes at once.
  void Use();
  void Watch(const StandFacts& facts, double now_s);

  // What goes out on hw/standby_request.
  bool Asked() const { return asked_; }
  // It was asked to wake and is not ready to drive yet.
  bool Waking() const { return woken_ && !Failed(); }
  // STANDBY once the platform did not wake in time, until it does.
  Reason Problem() const;
  // standby of robot_state.
  const char* Name() const { return asked_ ? "resting" : woken_ ? "waking" : "awake"; }

 private:
  bool Failed() const { return woken_ && resting_ && now_ - *woken_ >= kWakeMost; }

  // standby_wait.
  double wait_;
  bool on_ = false;
  bool offered_ = false;
  bool watched_ = false;
  bool asked_ = false;
  bool resting_ = false;
  double now_ = 0;
  // The last time someone was at it or it did more than stand; from the first tick on.
  std::optional<double> used_;
  // Since when it wakes; none once it is awake.
  std::optional<double> woken_;
  std::optional<StandFacts> last_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_STANDBY_PART_H
