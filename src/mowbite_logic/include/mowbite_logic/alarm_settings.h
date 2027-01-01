#ifndef MOWBITE_LOGIC_ALARM_SETTINGS_H
#define MOWBITE_LOGIC_ALARM_SETTINGS_H

#include <optional>
#include <string>

#include "mowbite_logic/reasons.h"
#include "mowbite_time/quiet.h"

namespace mowbite_logic {

// What the user chose for the alarm: alarm.settings.get and .set, <data_dir>/params/alarm.json; the ranges are those of
// the catalog.
struct AlarmSettings {
  bool enabled = true;
  bool dock = true;
  // Lifting or moving it on the station raises moved; else nothing before taken.
  bool dock_lift = true;
  bool garden = true;
  int garden_minutes = 5;
  // m outside of the drivable areas.
  double distance = 2;
  int pause_minutes = 60;
  bool siren = false;
  int siren_seconds = 60;
  // From moved on, else from taken.
  bool siren_moved = false;
  bool light = true;
  bool light_moved = false;
  int light_seconds = 600;
  // Photos of all cameras, from moved on or from taken, and s between two rounds at the beginning.
  bool photos = false;
  bool photos_moved = true;
  int photos_seconds = 5;
  // The modem comes on with the alarm.
  bool mobile = true;
  // The reports of an alarm: min between two, with the position while it is taken, with a picture of the cameras.
  int report_minutes = 5;
  bool report_position = true;
  bool report_photos = false;
  // When it watches; never here is always there.
  mowbite_time::QuietTime hours;

  json ToJson() const;
  // The fields of change over these; false with the field and the reason of the first that does not fit, then nothing
  // is taken.
  bool Take(const json& change, std::string* field, std::string* reason);
  // Those of ToJson again, nothing when one does not fit.
  static std::optional<AlarmSettings> Read(const json& saved);
  // Whether it watches with this state of hours. Without a safe clock, or the place for the sun, it does.
  bool Watches(const mowbite_time::QuietState& state) const;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_ALARM_SETTINGS_H
