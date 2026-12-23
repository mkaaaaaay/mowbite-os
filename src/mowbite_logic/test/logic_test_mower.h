#ifndef MOWBITE_LOGIC_TEST_LOGIC_TEST_MOWER_H
#define MOWBITE_LOGIC_TEST_LOGIC_TEST_MOWER_H

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "logic_test_core.h"
#include "mowbite_logic/logic_core.h"

namespace mowbite_logic {

inline const DockPose kDock{-1.0, 0.0, M_PI};
inline const Ring kLawn{{-0.5, -2.0}, {4.0, -2.0}, {4.0, 2.0}, {-0.5, 2.0}};
constexpr double kLat = 52.52;
constexpr double kLon = 13.405;
// 2026-07-01 08:00 UTC, the sunset in Berlin about 19:32 UTC.
constexpr double kMorning = 1782892800.0;
constexpr double kMinute = 60.0;
inline const std::string kPlanRun = "2026-07-01T10:00";

// The mower with the time and the hardware it reports, a tick and a report every second.
struct Mower {
  explicit Mower(LogicConfig config = Config(1), double unix_s = kMorning) : core(config) {
    hw.telemetry_ok = hw.battery_ok = true;
    hw.battery_voltage = 24.5f;
    hw.battery_percentage = 80;
    hw.battery_temperature = 25;
    hw.blade.ok = true;
    hw.blade.temperature = 30;
    hw.dock_contact = hw.dock_contact_raw = true;
    core.OnMapStatus(MapDatum::kMatch, "");
    core.OnHardwareStatus(hw);
    core.OnCapabilities(true);
    core.OnPose(PoseAt(kDock.x, false));
    core.OnMowMap({{"a", "A", true}, {"b", "B", true}}, Reason());
    core.OnMapDock(kDock);
    core.OnDrivableAreas({kLawn}, {});
    core.OnDatum(kLat, kLon);
    core.OnClock(true, "", unix_s);
    core.OnBladeAllowed(true);
    core.SetContinueSettings(true, 30 * kMinute);
    core.SetScheduleReleased(true);
    Run(1);
    core.TakeEvents();
  }

  static LogicConfig Config(int rain_mode) {
    LogicConfig config;
    config.dock_contact_x = -0.10;
    config.rain_mode = rain_mode;
    return config;
  }

  static PoseSnapshot PoseAt(double x, bool heading = true) {
    PoseSnapshot pose;
    pose.x = x;
    pose.heading = 0;
    pose.position_accuracy = 0.02f;
    pose.orientation_accuracy = heading ? 0.01f : 999.0f;
    pose.orientation_valid = heading;
    return pose;
  }

  void Report() {
    hw.time_s = t;
    core.OnHardwareStatus(hw);
    if (fixed) core.OnGnssFix(0, 0);
  }

  void Run(double seconds) {
    for (const double end = t + seconds; t < end;) {
      t += 1;
      Report();
      core.OnTick(t);
      if (node && core.ContinueDue(t)) core.ContinueRun(node_problem, t);
      if (node && core.UnattendedDue(t)) core.UnattendedHome(node_problem, t);
      Collect();
    }
  }

  void Collect() {
    for (auto& event : core.TakeEvents()) events.push_back(event);
  }

  // A field of the last event of the type, null without one.
  json Of(const std::string& type, const std::string& field) {
    Collect();
    const Event* event = Has(type);
    return event && event->details.contains(field) ? event->details[field] : json();
  }

  void Contact(bool on, float current = 0) {
    hw.dock_contact = hw.dock_contact_raw = on;
    hw.battery_current = current;
  }

  // A lane of 20 poses in the area the job stands at.
  void Plan() {
    ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kPlan);
    JobPath lane;
    for (int i = 0; i < 20; ++i) lane.poses.push_back({1 + 0.1 * i, 0, 0, kSegmentLane});
    core.OnJobPlanned({lane}, "fp");
    ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
    core.OnJobProgress(5);
  }

  // From the reference check to mowing.
  void LeaveTheStation() {
    ASSERT_TRUE(core.TakeDockCheck());
    ASSERT_TRUE(core.OnDockCheck(true, kDock.x + 0.02, kDock.y, 0.02f, "").empty());
    core.OnChargeOff(true, "charging off");
    ASSERT_TRUE(core.TakeUndockPath());
    Contact(false, 3);
    Report();
    core.OnPose(PoseAt(kDock.x + 0.8));
    core.OnUndockEnded(LegEnd::kDone, Reason("DONE", ""));
    ASSERT_TRUE(core.Mowing());
    core.OnPose(PoseAt(1.0));
    Plan();
  }

  // Starts, by hand or by a plan, and mows for minutes.
  void Mow(double minutes = 30, const ScheduleRun* plan = nullptr) {
    if (plan) {
      ASSERT_TRUE(core.StartRun(*plan, Reason(), t).empty());
      Run(kAnnounceS + 1);
    } else {
      ASSERT_TRUE(core.Command("mowing.start", json::object()).accepted);
    }
    LeaveTheStation();
    Run(minutes * kMinute);
    ASSERT_TRUE(core.Mowing());
  }

  // Home from mowing for what hw says now, onto the contacts, the battery charging.
  void HomeAndDocked() {
    for (int i = 0; i < 60 && core.Mowing(); ++i) Run(1);
    ASSERT_EQ(core.RobotState().state, "DOCKING");
    DockNow();
  }

  void DockNow() {
    ASSERT_TRUE(core.TakeDockingLeg());
    core.OnPose(PoseAt(-0.21));
    core.OnDockingLegEnded(LegEnd::kDone, Reason("DONE", "done"));
    ASSERT_TRUE(core.TakeDockingLeg());
    core.OnPose(PoseAt(-0.74));
    core.OnDockingLegEnded(LegEnd::kDone, Reason("DONE", "done"));
    ASSERT_TRUE(core.TakeDockingLeg());
    Contact(true, -3);
    hw.battery_voltage = 24.5f;
    core.OnPose(PoseAt(kDock.x));
    Run(8);
    ASSERT_EQ(core.RobotState().state, "IDLE");
    ASSERT_TRUE(Has("DOCKED"));
  }

  void EmptyBattery() {
    hw.battery_voltage = 20.5f;
    hw.battery_percentage = 5;
  }

  void Charge() {
    hw.battery_percentage = 100;
    hw.battery_current = 0;
  }

  const Event* Has(const std::string& type) const {
    const auto it = std::find_if(events.rbegin(), events.rend(), [&](const Event& e) { return e.type == type; });
    return it == events.rend() ? nullptr : &*it;
  }

  int Count(const std::string& type) const {
    return static_cast<int>(
        std::count_if(events.begin(), events.end(), [&](const Event& e) { return e.type == type; }));
  }

  std::string For() const {
    const auto waiting = core.RobotState().waiting;
    return waiting ? waiting->what : "";
  }

  int64_t Wall(double at) const {
    return static_cast<int64_t>(std::llround(at + kMorning));
  }

  TestCore core;
  HardwareSnapshot hw;
  double t = 0;
  bool node = true;
  // RTK fixed positions come in.
  bool fixed = false;
  Reason node_problem;
  std::vector<Event> events;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_TEST_LOGIC_TEST_MOWER_H
