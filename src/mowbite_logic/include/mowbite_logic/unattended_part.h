#ifndef MOWBITE_LOGIC_UNATTENDED_PART_H
#define MOWBITE_LOGIC_UNATTENDED_PART_H

#include <optional>
#include <string>

#include "mowbite_logic/core_access.h"

namespace mowbite_logic {

// s: how long the drive home is announced; between two looks whether it is possible now.
constexpr double kUnattendedAnnounceS = 30.0;
constexpr double kUnattendedRetry = 60.0;
// s without anyone at it after which a mower whose start was refused beside the station, or whose docking ended for its
// position, goes to the station, at most unattended_wait; and how often in a row it does so after such a docking.
constexpr double kUnattendedRefused = 60.0;
constexpr int kUnattendedDockings = 2;
// s without anyone at the mower once its battery is low, when someone was there; until it tells that it is still there.
constexpr double kUnattendedLowQuiet = 120.0;
constexpr double kUnattendedLowTold = 5.0;
// m and rad the position of a standing mower may change; beyond that someone moved it.
constexpr double kUnattendedMoved = 0.3;
constexpr double kUnattendedTurned = 0.5;

// G100: a mower that stands on the lawn for a fault that leaves the drive alone, or whose start was refused after it
// left the station, goes home once by itself after unattended_wait s without anyone at it, the blade off, announced
// before. A battery that gets low in a pause cuts the wait short (OnBatteryLow). Every command and every thing in view
// in its way begins that time anew. Never after an emergency (a hit, a lift), a pause by hand or a hold, nor once
// someone moved it, and only with RTK fixed and a free way; without them it looks again until unattended_last s. Kept
// in memory only, so never after a start of the program.
class UnattendedPart {
 public:
  // The mower left the station by itself and the start of mowing was refused for why: it stands in IDLE beside it.
  void OnRefusedOutside(const Reason& why);
  // Docking ended for want of a good position: it stands in IDLE on the lawn.
  void OnDockingWithoutPosition(const Reason& why);
  void OnState(CoreAccess core, State to);
  // Every tick.
  void Watch(CoreAccess core, double now_s);
  // The battery is low (critical: below the critical voltage) in a pause that keeps the mower where it is, every tick:
  // the wait ends now, or kUnattendedLowQuiet after someone was at the mower. False when it does not go home by itself
  // any more: critical and not possible right now, or low for unattended_last s.
  bool OnBatteryLow(CoreFacts core, bool critical);
  // Whether BATTERY_LOW is to be told now: once, when no drive home follows at once; always without a stand.
  bool TellsBattery(bool ends);
  // The drive home is announced.
  bool Announced() const { return stand_ && stand_->announced; }
  // s from now until it drives home.
  double Left() const { return Announced() ? *stand_->announced + kUnattendedAnnounceS - now_ : 0; }
  // Someone uses the mower (rpc) or something is in its way (obstacle): the time begins anew, an announcement ends.
  void Touched(CoreAccess core, const std::string& source);
  // The node calls Go with what only it knows against docking.start: the announcement begins, or after it the drive.
  bool Due(double now_s) const;
  void Go(CoreAccess core, const Reason& node_problem, double now_s);
  // waiting of robot_state, none without.
  std::optional<WaitingData> Data(CoreFacts core) const;

 private:
  struct Stand {
    // The code of the pause or of the refused start.
    std::string why;
    // It stands in IDLE: OnRefusedOutside, OnDockingWithoutPosition.
    bool refused = false;
    double begun = 0;
    // The last time someone was at it in this stand.
    double since = 0;
    std::optional<PoseSnapshot> place;
    std::optional<double> announced;
    // When the battery got low.
    std::optional<double> low;
    bool critical = false;
    bool low_told = false;
    double next_try = 0;
    std::string told;
  };

  // What the mower stands for that it may go home from by itself, empty without.
  std::string Standing(CoreFacts core) const;
  // Why it goes: the battery or the time nobody came.
  std::string Cause(int minutes) const;
  // s without anyone at it until it goes.
  double Wait() const;
  // When it looks for a way home next.
  double NextTry() const;
  // Why it cannot go home now.
  static Reason Problem(CoreFacts core);
  bool Moved(CoreFacts core);
  // Ends an announcement on its way (HOME_CANCELED).
  void Cancel(CoreAccess core, const std::string& source);
  // Never by itself from here on (over_).
  void Over(CoreAccess core, const std::string& source, const std::string& why);

  double now_ = 0;
  // The last time someone used the mower, also before this stand.
  std::optional<double> touched_;
  double wait_ = 0;
  double last_ = 0;
  std::string refused_;
  // refused_ is from OnDockingWithoutPosition, dockings_ of them in a row.
  bool after_docking_ = false;
  int dockings_ = 0;
  std::optional<Stand> stand_;
  // Not by itself any more, whatever comes, until the mower mows again or the state changes.
  bool over_ = false;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_UNATTENDED_PART_H
