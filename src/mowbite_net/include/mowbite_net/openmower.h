#ifndef MOWBITE_NET_OPENMOWER_H
#define MOWBITE_NET_OPENMOWER_H

#include <optional>
#include <string>

#include "mowbite_net/notify_config.h"

namespace mowbite_net {

// The way back to OpenMower (openmower.status, openmower.back) through the updater beside the OS on mowers with a
// compose stack. The updater answers on the host network without a login; it checks rest and dock only when it runs
// the switch, so openmower.back checks them before.
constexpr char kUpdaterUrl[] = "http://127.0.0.1:8083/cgi-bin/updater";
constexpr char kUpdaterBackQuery[] = "?switch=openmower";
// s between two looks at the updater: at rest, and while a switch is on its way (each look starts a shell there).
constexpr double kUpdaterEvery = 30.0;
constexpr double kUpdaterSwitching = 5.0;
// s after which the state of the mower or its hardware counts as not known.
constexpr double kMowerMaxAge = 3.0;

// What the last look at the updater said.
struct UpdaterView {
  bool answered = false;   // valid JSON with a status object
  bool offered = false;    // status.os_switch begins with "on": MowBite OS runs in OpenMower's place
  bool switching = false;  // status.switch_os is not empty: a switch either way is on its way
  // The result of openmower.status: {state ready|running|failed|unavailable, reason, progress, t, last_back}.
  json status;
};

// From the body of GET kUpdaterUrl; anything else than its JSON counts as no answer (state unavailable).
UpdaterView ReadUpdater(const std::string& body);
UpdaterView NoUpdater();

// The mower as the RPC sees it when openmower.back comes; ages in s since the last message, negative for none.
struct MowerView {
  double state_age = -1;
  std::string state;
  std::string sub_state;
  bool emergency = false;
  double hw_age = -1;
  bool telemetry_ok = false;
  bool blade_may_turn = true;  // mowbite_msgs::BladeMayTurn
  bool dock_contact = false;
  std::string alarm;     // state of logic/alarm, empty before the first
  double hold_until = 0;  // until of mowbite/hold, unix s; 0 without
  double now = 0;         // unix s
};

struct BackRefusal {
  std::string reason;  // UPDATER, SWITCHING, HOLD, ALARM, NOT_AT_REST, BLADE_ON, NOT_DOCKED
  std::string message;
  double until = 0;  // HOLD: when the hold ends, unix s
};

// Why openmower.back must not go to the updater now, in this order; none when it may.
std::optional<BackRefusal> CheckBack(const UpdaterView& updater, const MowerView& mower);

// The answer of the POST: the updater says "ok" when it took the switch, "bad" else.
std::optional<BackRefusal> CheckBackAnswer(long status, const std::string& body);

}  // namespace mowbite_net

#endif  // MOWBITE_NET_OPENMOWER_H
