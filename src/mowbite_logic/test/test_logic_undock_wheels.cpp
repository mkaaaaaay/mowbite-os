#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "logic_test_core.h"
#include "mowbite_logic/logic_core.h"

using namespace mowbite_logic;

namespace {

const std::string kStart = "mowing.start";
// The station of the simulation: backing in going west, the mower faces east on the contacts.
const DockPose kDock{-1.0, 0.0, M_PI};
const Ring kLawn{{-0.5, -2.0}, {4.0, -2.0}, {4.0, 2.0}, {-0.5, 2.0}};
constexpr double kDeg = M_PI / 180.0;

LogicConfig Released() {
  LogicConfig config;
  config.dock_contact_x = -0.10;
  config.undock.by_wheels = true;
  config.marker.cross_track = 0.1;
  return config;
}

// Contacts in front: the mower faces west on the same station and leaves backwards.
LogicConfig Front() {
  LogicConfig config = Released();
  config.dock_contact_x = 0.3;
  return config;
}

// A mower on a station under a roof: RTK float there, and the way out by the wheels.
struct Roofed {
  explicit Roofed(const LogicConfig& config = Released(), bool docked_last = true)
      : core(config), front(config.dock_contact_x > 0) {
    core.OnMapStatus(MapDatum::kMatch, "");
    hw.telemetry_ok = hw.battery_ok = true;
    hw.battery_voltage = 24.5f;
    hw.battery_percentage = 80;
    hw.dock_contact = hw.dock_contact_raw = true;
    core.OnHardwareStatus(hw);
    core.OnCapabilities(true);
    core.OnMowMap({{"lawn", "Lawn", true}}, Reason());
    core.RestoreDockLearner({{"for", {kDock.x, kDock.y, kDock.heading}}, {"docked_last", docked_last}});
    core.OnMapDock(kDock);
    core.OnDrivableAreas({kLawn}, {});
    Float(kDock.x + 0.2, 0.1);
  }

  void Float(double x, double y) {
    PoseSnapshot pose;
    pose.x = x;
    pose.y = y;
    pose.position_accuracy = pose.position_accuracy_at_heading = 0.3f;
    pose.rtk_float = true;
    core.OnPose(pose);
    fixed = false;
  }
  void Fixed(double x, double y, bool heading = false) {
    PoseSnapshot pose;
    pose.x = x;
    pose.y = y;
    pose.position_accuracy = pose.position_accuracy_at_heading = 0.02f;
    pose.orientation_valid = heading;
    pose.orientation_accuracy = heading ? 0.01f : 999.0f;
    core.OnPose(pose);
    fixed = true;
  }

  // Seconds of hardware status, the pose in the station frame and what the obstacle sensors see beside it.
  void Run(double seconds) {
    for (int i = 0; i < std::lround(seconds * 10); i++) {
      hw.time_s += 0.1;
      at.time = hw.time_s;
      core.OnDockPose(at);
      if (sees) core.OnObstacleStatus(*sees, hw.time_s);
      if (sees_local) core.OnLocalObstacles(*sees_local, hw.time_s);
      if (fixed) core.OnGnssFix(0, 0);
      core.OnHardwareStatus(hw);
      core.OnTick(hw.time_s);
    }
  }
  void At(double x, double y = 0) {
    at.x = x;
    at.y = y;
    at.heading = front ? 0.0 : M_PI;
    at.heading_valid = true;
    at.position_accuracy = 0.05f;
    at.time = hw.time_s;
    core.OnDockPose(at);
  }
  void Contact(bool on) {
    hw.dock_contact = hw.dock_contact_raw = on;
    core.OnHardwareStatus(hw);
  }

  // The start, refused by the reference check for want of RTK fixed.
  Reason Start() {
    EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
    EXPECT_TRUE(core.TakeDockCheck());
    return core.OnDockCheck(false, 0, 0, 999.0f, "no recent RTK fixed position taken by the localization");
  }
  UndockPath WayOut() {
    EXPECT_TRUE(Start().empty());
    EXPECT_TRUE(core.TakeChargeOff());
    core.OnChargeOff(true, "");
    EXPECT_FALSE(core.TakeUndockPath());
    EXPECT_TRUE(core.TakeStartDockPose());
    core.OnDockPoseStarted(true, "");
    At(0);
    return Path();
  }
  // 0.8 m out, off the contacts.
  void Outside() {
    WayOut();
    Contact(false);
    At(-0.8);
    core.OnUndockEnded(LegEnd::kDone, Reason());
    Run(0.1);
    events = core.TakeEvents();
  }
  // Outside with RTK fixed: the check with where base_link is.
  void Check(double x, double y) {
    Fixed(x, y);
    Run(0.2);
    const auto heading = core.TakeDockCheck();
    ASSERT_TRUE(heading);
    EXPECT_NEAR(std::remainder(*heading - (front ? M_PI : 0.0), 2 * M_PI), 0.0, 1e-9);
    Fixed(x, y, true);
    EXPECT_TRUE(core.OnDockCheck(true, x, y, 0.02f, "").empty());
  }

  // The path for the follower, an empty one without any.
  UndockPath Path() {
    const auto taken = core.TakeUndockPath();
    EXPECT_TRUE(taken);
    return taken.value_or(UndockPath());
  }

  TestCore core;
  bool front;
  HardwareSnapshot hw;
  DockPoseSample at;
  bool fixed = false;
  // obstacles/status and obstacles/local_status.
  std::optional<ObstacleSample> sees;
  std::optional<ObstacleSample> sees_local;
  std::vector<Event> events;
};

// A person standing 0.7 m behind the mower, or ahead of it.
ObstacleSample Person(bool behind, const char* kind = "PERSON") {
  ObstacleSample seen;
  ObstacleTrackSample track;
  track.id = 7;
  track.kind = kind;
  track.confirmed = track.in_view = true;
  track.ahead = track.behind = 0.7;
  (behind ? track.zone_behind : track.zone) = 2;
  seen.tracks = {track};
  return seen;
}

// Sensors that see nothing, with the reason for the ones behind.
ObstacleSample Dark(const char* reason) {
  ObstacleSample dark;
  dark.sight = dark.watch_sight = false;
  dark.watch_reason = reason;
  dark.watch_source = "rear";
  return dark;
}

const Event* Find(const std::vector<Event>& events, const std::string& type) {
  auto it = std::find_if(events.begin(), events.end(), [&](const Event& e) { return e.type == type; });
  return it == events.end() ? nullptr : &*it;
}

}  // namespace

TEST(UndockByWheels, LeavesInTheFrameOfTheStation) {
  Roofed m;
  const UndockPath path = m.WayOut();
  EXPECT_EQ(path.frame, LegFrame::kDock);
  EXPECT_FALSE(path.reverse);
  EXPECT_DOUBLE_EQ(path.max_cross_track, 0.1);
  EXPECT_NEAR(path.poses.front().x, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().x, -0.8, 1e-9);
  EXPECT_NEAR(path.poses.back().y, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().heading, M_PI, 1e-9);
  // The commands of the follower come in the station frame, none in the map.
  EXPECT_TRUE(m.core.DockFollowerActive());
  EXPECT_TRUE(m.core.DockPoseWanted());
  EXPECT_FALSE(m.core.FollowerActive());
  EXPECT_FALSE(m.core.BladeWanted());
}

TEST(UndockByWheels, WithContactsInFrontBackwards) {
  Roofed m(Front());
  const UndockPath path = m.WayOut();
  EXPECT_TRUE(path.reverse);
  EXPECT_NEAR(path.poses.back().x, -0.8, 1e-9);
  EXPECT_NEAR(path.poses.back().heading, 0.0, 1e-9);
}

TEST(UndockByWheels, OutsideTheCheckPassesAndItMows) {
  Roofed m;
  m.Outside();
  EXPECT_TRUE(Find(m.events, "UNDOCKED"));
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  EXPECT_FALSE(m.core.DockFollowerActive());
  m.Run(5);
  EXPECT_FALSE(m.core.TakeDockCheck());
  EXPECT_FALSE(m.core.BladeWanted());
  // base_link 0.8 m east of the station, 5 cm beside.
  m.Check(-0.2, 0.05);
  EXPECT_TRUE(m.core.Mowing());
}

TEST(UndockByWheels, ADriveWaitsForTheCheckToo) {
  Roofed m;
  m.core.CheckDockBeforeDrive(1.0, 0.0);
  EXPECT_TRUE(m.core.OnDockCheck(false, 0, 0, 999.0f, "").empty());
  m.core.OnChargeOff(true, "");
  m.core.OnDockPoseStarted(true, "");
  m.At(0);
  m.Contact(false);
  m.At(-0.8);
  m.core.OnUndockEnded(LegEnd::kDone, Reason());
  m.Run(1);
  EXPECT_FALSE(m.core.Driving());
  m.Check(-0.2, 0.0);
  EXPECT_TRUE(m.core.Driving());
}

TEST(UndockByWheels, AWrongReferenceLeadsBackOntoTheContacts) {
  Roofed m;
  m.Outside();
  m.core.TakeStopRequest();
  // 0.14 m is the limit after 0.8 m.
  m.Check(-0.2, 0.15);
  EXPECT_FALSE(m.core.Mowing());
  const UndockPath back = m.Path();
  ASSERT_GE(back.poses.size(), 3u);
  EXPECT_EQ(back.frame, LegFrame::kDock);
  EXPECT_TRUE(back.reverse);
  EXPECT_NEAR(back.poses.front().x, -0.8, 1e-9);
  EXPECT_NEAR(back.poses.back().x, LogicConfig().dock.overshoot, 1e-9);
  EXPECT_NEAR(back.speed, LogicConfig().dock.contact_speed, 1e-9);
  EXPECT_TRUE(m.core.DockFollowerActive());
  m.At(-0.01);
  // The first contact stops it with one zero, then nothing follows while it settles.
  m.core.TakeStopRequest();
  m.hw.dock_contact_raw = true;
  m.Run(0.1);
  EXPECT_TRUE(m.core.TakeStopRequest());
  EXPECT_FALSE(m.core.DockFollowerActive());
  m.Run(0.3);
  EXPECT_FALSE(m.core.TakeStopRequest());
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  m.Contact(true);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_TRUE(m.core.TakeDriveCancel());
  EXPECT_TRUE(m.core.TakeChargeOn());
  const auto events = m.core.TakeEvents();
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "REFERENCE_MISMATCH");
  EXPECT_FALSE(Find(events, "UNDOCKING_FAILED"));
}

TEST(UndockByWheels, WithoutRtkFixedOutsideItGoesBack) {
  Roofed m;
  m.Outside();
  m.Run(118);
  EXPECT_FALSE(m.core.TakeUndockPath());
  m.Run(3);
  EXPECT_TRUE(m.Path().reverse);
  m.Contact(true);
  const auto events = m.core.TakeEvents();
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "POSITION_ACCURACY");
  // By hand it leaves again at once.
  EXPECT_TRUE(m.Start().empty());
}

TEST(UndockByWheels, TheScheduleTriesAgainAfterAnHourOrWithRtkFixed) {
  Roofed m;
  m.core.OnClock(true, "", 1.7e9);
  // Whether a plan may start now; its announcement is canceled again.
  const auto plan = [&m] {
    ScheduleRun run;
    run.run_id = "run";
    run.dark_allowed = true;
    const std::string code = m.core.StartRun(run, Reason(), m.hw.time_s).code;
    m.core.Command("mowing.abort", json::object());
    return code;
  };
  EXPECT_EQ(plan(), "");
  m.Outside();
  m.Run(121);
  m.Contact(true);
  m.Run(1);
  ASSERT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_EQ(plan(), "POSITION_ACCURACY");
  m.Fixed(kDock.x, kDock.y);
  EXPECT_EQ(plan(), "");
  m.Float(kDock.x, kDock.y);
  m.Run(3590);
  EXPECT_EQ(plan(), "POSITION_ACCURACY");
  m.Run(20);
  EXPECT_EQ(plan(), "");
}

TEST(UndockByWheels, AWayBackWithoutAContactEndsBesideTheStation) {
  Roofed m;
  m.Outside();
  m.Check(-0.2, 0.3);
  m.Path();
  m.At(0.05);
  m.core.OnUndockEnded(LegEnd::kDone, Reason());
  m.Run(4);
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  m.Run(2);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  const auto events = m.core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->details["reason"], "path_failed");
  EXPECT_FALSE(m.core.TakeUndockPath());
}

TEST(UndockByWheels, StopAndEmergencyEndTheWayBack) {
  for (const bool emergency : {false, true}) {
    Roofed m;
    m.Outside();
    m.Check(-0.2, 0.3);
    m.Path();
    m.At(-0.5);
    if (emergency) {
      m.hw.emergency = true;
      m.Run(0.1);
    } else {
      m.core.AbortUndocking(Reason("STOPPED", "Stopped"));
    }
    EXPECT_FALSE(m.core.DockFollowerActive());
    EXPECT_TRUE(m.core.TakeDriveCancel());
    m.core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Stopped"));
    EXPECT_EQ(m.core.RobotState().state, "IDLE");
    EXPECT_FALSE(Find(m.core.TakeEvents(), "UNDOCKING_FAILED"));
    m.hw.emergency = false;
    m.Run(200);
    EXPECT_FALSE(m.core.TakeUndockPath());
    EXPECT_FALSE(m.core.Mowing());
  }
}

TEST(UndockByWheels, AHoldOutsideKeepsItThere) {
  Roofed m;
  m.Outside();
  m.core.SetHold(1);
  m.Run(125);
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_TRUE(Find(m.core.TakeEvents(), "UNDOCKING_FAILED"));
}

TEST(UndockByWheels, OnTheWayBackOnlyPersonsAndAnimalsHoldIt) {
  // The station is behind the mower with the contacts at the back, else ahead of it.
  struct Case {
    const char* kind;
    bool behind;
    bool front;
    bool holds;
  };
  for (const Case& c : {Case{"PERSON", true, false, true}, Case{"PERSON", false, false, false},
                        Case{"OBJECT", true, false, false}, Case{"PERSON", false, true, true},
                        Case{"PERSON", true, true, false}, Case{"ANIMAL", false, true, true}}) {
    SCOPED_TRACE(std::string(c.kind) + (c.behind ? " behind" : " ahead") + (c.front ? ", contacts in front" : ""));
    const ObstacleSample seen = Person(c.behind, c.kind);
    const LogicConfig config = c.front ? Front() : Released();
    // Already there when it would go back: the way begins, and the follower stands at its gate.
    Roofed before(config);
    before.core.SetObstacleMode(2, 2);
    before.core.SetObstacleWatch("rear");
    before.Outside();
    EXPECT_TRUE(before.core.WatchWanted());
    before.core.OnObstacleStatus(seen, before.hw.time_s);
    before.Check(-0.2, 0.3);
    before.Path();
    EXPECT_EQ(before.core.GateGo(), !c.holds);
    // Coming into the way: the follower stands at its gate.
    Roofed m(config);
    m.core.SetObstacleMode(2, 2);
    m.Outside();
    m.Check(-0.2, 0.3);
    EXPECT_EQ(m.Path().reverse, !c.front);
    EXPECT_TRUE(m.core.GateWanted());
    m.core.OnObstacleStatus(seen, m.hw.time_s);
    EXPECT_EQ(m.core.GateGo(), !c.holds);
  }
}

// The wait for RTK fixed ends while somebody stands behind the mower: it goes back once they are gone.
TEST(UndockByWheels, APersonInTheWayBackOnlyDelaysIt) {
  Roofed m;
  m.core.SetObstacleMode(2, 2);
  m.core.SetObstacleWatch("rear");
  m.sees = Person(true);
  m.Outside();
  m.Run(125);
  EXPECT_TRUE(m.Path().reverse);
  EXPECT_FALSE(m.core.GateGo());
  m.sees = ObstacleSample();
  m.Run(35);
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  EXPECT_TRUE(m.core.GateGo());
  m.Contact(true);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_FALSE(Find(m.core.TakeEvents(), "UNDOCKING_FAILED"));
}

TEST(UndockByWheels, BackwardsItWaitsForSightBehind) {
  ObstacleSample dark = Dark("NO_SIGNAL");
  dark.sight = true;
  const double wait = LogicConfig().obstacle.watch_wait;
  for (const bool sight : {true, false}) {
    Roofed m;
    m.core.SetObstacleMode(2, 2);
    m.core.SetObstacleWatch("rear");
    m.sees = dark;
    m.Outside();
    m.Check(-0.2, 0.3);
    m.Run(wait - 1);
    EXPECT_FALSE(m.core.TakeUndockPath());
    if (sight) m.sees = ObstacleSample();
    m.Run(sight ? 0.2 : 1.2);
    EXPECT_TRUE(m.Path().reverse);
    const auto events = m.core.TakeEvents();
    const Event* blind = Find(events, "REVERSING_WITHOUT_SIGHT");
    EXPECT_EQ(blind != nullptr, !sight);
    if (blind) {
      EXPECT_EQ(blind->details["reason"], "NO_SIGNAL");
    }
  }
  // Forwards back onto the contacts the sensor behind has no say, and one that is not set up is none.
  Roofed front(Front());
  front.core.SetObstacleMode(2, 2);
  front.core.SetObstacleWatch("rear");
  front.sees = dark;
  front.Outside();
  front.Check(-0.2, 0.3);
  EXPECT_FALSE(front.Path().reverse);
  Roofed none;
  none.core.SetObstacleMode(2, 2);
  none.core.SetObstacleWatch("rear");
  dark.watch_reason = "NOT_SET_UP";
  none.sees = dark;
  none.Outside();
  none.Check(-0.2, 0.3);
  none.Path();
  EXPECT_FALSE(Find(none.core.TakeEvents(), "REVERSING_WITHOUT_SIGHT"));
}

// Without RTK fixed nothing else leads home from between the station and the place of the check.
TEST(UndockByWheels, AWayOutThatFailsLeadsBack) {
  Roofed m;
  m.WayOut();
  m.Contact(false);
  m.At(-0.4);
  m.core.OnUndockEnded(LegEnd::kFailed, Reason("STUCK", "The mower does not move"));
  const UndockPath back = m.Path();
  EXPECT_TRUE(back.reverse);
  EXPECT_NEAR(back.poses.front().x, -0.4, 1e-9);
  EXPECT_FALSE(Find(m.core.TakeEvents(), "UNDOCKING_FAILED"));
  m.Contact(true);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_TRUE(m.core.TakeChargeOn());
  const auto events = m.core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_NE(failed->details.dump().find("does not move"), std::string::npos);
}

// undocking.start asks for no position: in front of the station it stands, without RTK fixed and without a way back.
TEST(UndockByWheels, LeavingToStandThereNeedsNoPositionOutside) {
  for (const bool fails : {false, true}) {
    Roofed m;
    ASSERT_TRUE(m.core.Command("undocking.start", {{"owner", "host"}, {"hold_s", 600}}).accepted);
    ASSERT_TRUE(m.core.TakeDockCheck());
    EXPECT_TRUE(m.core.OnDockCheck(false, 0, 0, 999.0f, "no recent RTK fixed position").empty());
    m.core.OnChargeOff(true, "");
    m.core.OnDockPoseStarted(true, "");
    m.At(0);
    EXPECT_NEAR(std::abs(m.Path().poses.back().x), 0.20, 1e-6);
    m.Contact(false);
    m.At(fails ? -0.05 : -0.20);
    // So near the station the way back asks for more than the 0.05 m of At.
    m.at.position_accuracy = 0.03f;
    m.core.OnDockPose(m.at);
    m.core.OnUndockEnded(fails ? LegEnd::kFailed : LegEnd::kDone, Reason("STUCK", "The mower does not move"));
    if (fails) {
      // Back onto the contacts as for mowing: it did not leave.
      EXPECT_TRUE(m.Path().reverse);
      m.Contact(true);
    }
    m.Run(1);
    EXPECT_EQ(m.core.RobotState().state, "IDLE");
    EXPECT_FALSE(m.core.TakeDockCheck());
    EXPECT_FALSE(m.core.TakeUndockPath());
    ASSERT_TRUE(m.core.Leave());
    EXPECT_FALSE(m.core.Leave()->going);
    EXPECT_EQ(m.core.Leave()->left, !fails);
    EXPECT_EQ(m.core.Leave()->why.code, fails ? "path_failed" : "");
    EXPECT_EQ(m.core.HoldUntil() > 0, !fails);
  }
}

TEST(UndockByWheels, AStopOnTheWayOutStaysThere) {
  Roofed m;
  m.WayOut();
  m.Contact(false);
  m.At(-0.4);
  m.core.AbortUndocking(Reason("STOPPED", "Stopped"));
  m.core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Stopped"));
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
}

// A person holds the way out for two minutes, which ends it; the stop comes before the follower stands.
TEST(UndockByWheels, AStopWhileTheWayOutEndsWinsOverTheWayBack) {
  for (const bool emergency : {false, true}) {
    SCOPED_TRACE(emergency ? "emergency" : "stop");
    Roofed m;
    m.core.SetObstacleMode(2, 2);
    m.WayOut();
    m.Contact(false);
    m.At(-0.4);
    m.sees = Person(false);
    m.Run(121);
    ASSERT_TRUE(m.core.TakeDriveCancel());
    m.sees = ObstacleSample();
    if (emergency) {
      m.hw.emergency = true;
      m.Run(0.1);
      m.hw.emergency = false;
      m.Run(0.1);
    } else {
      m.core.AbortUndocking(Reason("STOPPED", "Stopped"));
    }
    m.core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Stopped"));
    EXPECT_EQ(m.core.RobotState().state, "IDLE");
    m.Run(30);
    EXPECT_FALSE(m.core.TakeUndockPath());
  }
}

// The driver starts again on the way out: also back a moment later, nothing leads the mower back by itself.
TEST(UndockByWheels, ASafetyMeasurementThatGoesLeavesItOutside) {
  for (const bool ending : {false, true}) {
    SCOPED_TRACE(ending ? "while the way out ends" : "on the way out");
    Roofed m;
    m.core.SetObstacleMode(2, 2);
    m.WayOut();
    m.Contact(false);
    m.At(-0.4);
    if (ending) {
      m.sees = Person(false);
      m.Run(121);
      ASSERT_TRUE(m.core.TakeDriveCancel());
      m.sees = ObstacleSample();
    }
    m.core.OnCapabilities(false);
    m.core.OnCapabilities(true);
    m.core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Stopped"));
    EXPECT_EQ(m.core.RobotState().state, "IDLE");
    const auto events = m.core.TakeEvents();
    const Event* failed = Find(events, "UNDOCKING_FAILED");
    ASSERT_TRUE(failed);
    EXPECT_NE(failed->details.dump().find("NO_SAFETY_MEASUREMENT"), std::string::npos);
    m.Run(30);
    EXPECT_FALSE(m.core.TakeUndockPath());
  }
}

TEST(UndockByWheels, AStopWhileItWaitsForSightBehindEndsIt) {
  enum class By { kStop, kEmergency, kHold };
  for (const By by : {By::kStop, By::kEmergency, By::kHold}) {
    SCOPED_TRACE(static_cast<int>(by));
    Roofed m;
    m.core.SetObstacleMode(2, 2);
    m.core.SetObstacleWatch("rear");
    m.sees = Dark("NO_SIGNAL");
    m.Outside();
    m.Check(-0.2, 0.3);
    m.Run(1);
    EXPECT_FALSE(m.core.TakeUndockPath());
    if (by == By::kStop) m.core.AbortUndocking(Reason("STOPPED", "Stopped"));
    if (by == By::kEmergency) m.hw.emergency = true;
    if (by == By::kHold) m.core.SetHold(1);
    m.Run(0.1);
    m.hw.emergency = false;
    if (by == By::kHold) m.core.SetHold(0);
    m.Run(30);
    EXPECT_FALSE(m.core.TakeUndockPath());
    EXPECT_EQ(m.core.RobotState().state, "IDLE");
  }
}

// Without a heading in the map obstacles/status knows no place of anything: what stands around the mower counts.
TEST(UndockByWheels, WithoutAHeadingWhatStandsAroundItHolds) {
  Roofed m;
  m.core.SetObstacleMode(2, 2);
  m.core.SetObstacleWatch("rear");
  m.sees = Dark("NO_POSE");
  m.sees_local = ObstacleSample();
  m.Run(1);
  m.WayOut();
  m.Contact(false);
  m.At(-0.3);
  m.Run(1);
  EXPECT_TRUE(m.core.GateGo());
  m.sees_local = Person(false);
  m.Run(0.1);
  EXPECT_FALSE(m.core.GateGo());
  m.sees_local = ObstacleSample();
  m.Run(35);
  EXPECT_TRUE(m.core.GateGo());
  // Nothing of it goes into the list of obstacles.
  EXPECT_TRUE(m.core.TakeObstacleNotes().empty());
  m.At(-0.8);
  m.core.OnUndockEnded(LegEnd::kDone, Reason());
  m.sees_local = Person(true);
  m.Run(121);
  EXPECT_TRUE(m.Path().reverse);
  EXPECT_FALSE(m.core.GateGo());
  // They stop coming: obstacles/status counts again.
  m.sees_local.reset();
  m.sees = ObstacleSample();
  m.Run(35);
  EXPECT_TRUE(m.core.GateGo());
}

// With the heading obstacles/local_status is a leftover.
TEST(UndockByWheels, WithAHeadingTheMapCounts) {
  Roofed m;
  m.core.SetObstacleMode(2, 2);
  m.WayOut();
  m.Contact(false);
  PoseSnapshot pose;
  pose.x = kDock.x - 0.3;
  pose.y = kDock.y;
  pose.position_accuracy = pose.position_accuracy_at_heading = 0.3f;
  pose.orientation_valid = true;
  pose.orientation_accuracy = 0.02f;
  m.core.OnPose(pose);
  m.At(-0.3);
  m.sees = Person(false);
  m.sees_local = ObstacleSample();
  m.Run(40);
  EXPECT_FALSE(m.core.GateGo());
}

// Somebody ahead ended the way out; sensors behind that do not see hold no way back for them.
TEST(UndockByWheels, WhatHeldTheWayOutDoesNotHoldTheWayBack) {
  for (const bool behind : {false, true}) {
    SCOPED_TRACE(behind);
    Roofed m;
    m.core.SetObstacleMode(2, 2);
    m.core.SetObstacleWatch("rear");
    ObstacleSample seen = Person(false);
    if (behind) {
      ObstacleTrackSample second = Person(true).tracks.front();
      second.id = 8;
      seen.tracks.push_back(second);
    }
    seen.watch_sight = false;
    seen.watch_reason = "NOT_SET_UP";
    seen.watch_source = "rear";
    m.WayOut();
    m.Contact(false);
    m.At(-0.4);
    m.sees = seen;
    m.Run(121);
    ASSERT_TRUE(m.core.TakeDriveCancel());
    m.core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Stopped"));
    // At once, before the next status.
    EXPECT_EQ(m.core.GateGo(), !behind);
    m.Run(0.2);
    EXPECT_TRUE(m.Path().reverse);
    EXPECT_EQ(m.core.GateGo(), !behind);
  }
}

// The same for one who came as the way out was done.
TEST(UndockByWheels, WhoComesAtTheEndOfTheWayOutDoesNotHoldTheWayBack) {
  Roofed m;
  m.core.SetObstacleMode(2, 2);
  m.core.SetObstacleWatch("rear");
  m.WayOut();
  m.Contact(false);
  m.At(-0.8);
  ObstacleSample seen = Person(false);
  seen.watch_sight = false;
  seen.watch_reason = "NOT_SET_UP";
  m.sees = seen;
  m.Run(0.2);
  EXPECT_FALSE(m.core.GateGo());
  m.core.OnUndockEnded(LegEnd::kDone, Reason());
  m.Run(121);
  EXPECT_TRUE(m.Path().reverse);
  EXPECT_TRUE(m.core.GateGo());
}

// Contacts in front: the station ahead held it while it stood there, the way out leads the other way.
TEST(UndockByWheels, TheStationAheadDoesNotHoldTheWayOut) {
  for (const bool wheels : {true, false}) {
    SCOPED_TRACE(wheels ? "by the wheels" : "in the map");
    Roofed m(Front());
    m.core.SetObstacleMode(2, 2);
    ObstacleSample station = Person(false, "OBJECT");
    station.watch_sight = false;
    station.watch_reason = "NOT_SET_UP";
    m.sees = station;
    m.Run(1);
    if (wheels) {
      EXPECT_TRUE(m.WayOut().reverse);
    } else {
      m.Fixed(kDock.x, kDock.y);
      EXPECT_EQ(m.core.OnAction(kStart), ActionResult::kDone);
      EXPECT_TRUE(m.core.TakeDockCheck());
      EXPECT_TRUE(m.core.OnDockCheck(true, kDock.x, kDock.y, 0.02f, "").empty());
      EXPECT_TRUE(m.core.TakeChargeOff());
      m.core.OnChargeOff(true, "");
      EXPECT_TRUE(m.Path().reverse);
    }
    EXPECT_TRUE(m.core.GateGo());
    m.Run(5);
    EXPECT_TRUE(m.core.GateGo());
  }
}

// The way out ended for want of a safety measurement: no way back by itself either.
TEST(UndockByWheels, WithoutASafetyMeasurementItStaysOutside) {
  Roofed m;
  m.WayOut();
  m.Contact(false);
  m.At(-0.4);
  m.core.OnCapabilities(false);
  m.core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Stopped"));
  m.Run(1);
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
}

TEST(UndockByWheels, BackAlongTheLineOfTheStationOrNotAtAll) {
  // Within dock_gate_distance (0.25 m) the limits of the gate count: 0.02 m and 8 degrees.
  struct Case {
    double x;
    double y;
    double askew;
    bool goes;
  };
  for (const bool front : {false, true}) {
    for (const Case& c :
         {Case{-0.4, 0.045, 9, true}, Case{-0.4, -0.045, -9, true}, Case{-0.4, 0.055, 0, false},
          Case{-0.4, -0.055, 0, false}, Case{-0.4, 0, 11, false}, Case{-0.4, 0, -11, false},
          Case{-0.2, 0.015, 7, true}, Case{-0.2, 0.025, 0, false}, Case{-0.2, 0, -9, false}}) {
      SCOPED_TRACE(std::to_string(c.x) + " m, " + std::to_string(c.y) + " m, " + std::to_string(c.askew) + " deg" +
                   (front ? ", front" : ""));
      Roofed m(front ? Front() : Released());
      EXPECT_TRUE(m.WayOut().straight);
      m.Contact(false);
      m.At(c.x, c.y);
      m.at.heading = std::remainder(m.at.heading + c.askew * kDeg, 2 * M_PI);
      m.at.position_accuracy = 0.04f;
      m.core.OnDockPose(m.at);
      m.core.OnUndockEnded(LegEnd::kFailed, Reason("CROSS_TRACK", "Off the path"));
      m.Run(0.1);
      if (!c.goes) {
        EXPECT_FALSE(m.core.TakeUndockPath());
        EXPECT_EQ(m.core.RobotState().state, "IDLE");
        const auto events = m.core.TakeEvents();
        const Event* failed = Find(events, "UNDOCKING_FAILED");
        ASSERT_TRUE(failed);
        EXPECT_NE(failed->details.dump().find("beside the line"), std::string::npos);
        continue;
      }
      const UndockPath back = m.Path();
      ASSERT_FALSE(back.poses.empty());
      EXPECT_EQ(back.reverse, !front);
      EXPECT_NEAR(back.poses.front().x, c.x, 1e-9);
      EXPECT_NEAR(back.poses.back().x, LogicConfig().dock.overshoot, 1e-9);
      // It steers onto the line, and does not turn on the spot at its end.
      EXPECT_FALSE(back.straight);
      EXPECT_GT(back.end_tolerance, 0.0);
      for (const auto& pose : back.poses) EXPECT_NEAR(pose.y, 0.0, 1e-9);
    }
  }
}

// The check outside passes and mowing begins at once: somebody ahead holds it before the next status.
TEST(UndockByWheels, WhoStandsAheadHoldsItAsMowingBegins) {
  Roofed m;
  m.core.SetObstacleMode(2, 2);
  m.core.SetObstacleWatch("rear");
  m.Outside();
  m.sees = Person(false);
  m.Run(1);
  EXPECT_TRUE(m.core.GateGo());
  m.Check(-0.2, 0.0);
  EXPECT_FALSE(m.core.GateGo());
}

// Without a heading only obstacles/local_status knows of the person ahead: the start is refused on the station.
TEST(UndockByWheels, WithoutAHeadingSomebodyAheadRefusesTheStart) {
  Roofed m;
  m.core.SetObstacleMode(2, 2);
  m.sees = Dark("NO_POSE");
  m.sees_local = Person(false);
  m.Run(1);
  EXPECT_EQ(m.Start().code, "OBSTACLE");
  EXPECT_FALSE(m.core.TakeChargeOff());
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
}

TEST(UndockByWheels, AMapWithoutTheStationEndsTheWait) {
  Roofed m;
  m.Outside();
  m.core.OnMapDock(std::nullopt);
  m.Fixed(-0.2, 0.0);
  m.Run(1);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_FALSE(m.core.TakeDockCheck());
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_TRUE(Find(m.core.TakeEvents(), "UNDOCKING_FAILED"));
}

// The pose with the heading the check gave arrives after its answer.
TEST(UndockByWheels, TheHeadingMayComeAfterTheAnswer) {
  for (const bool drive : {false, true}) {
    for (const bool comes : {true, false}) {
      Roofed m;
      if (drive) {
        m.core.CheckDockBeforeDrive(1.0, 0.0);
        EXPECT_TRUE(m.core.OnDockCheck(false, 0, 0, 999.0f, "").empty());
        m.core.OnChargeOff(true, "");
        m.core.OnDockPoseStarted(true, "");
        m.At(0);
        m.Contact(false);
        m.At(-0.8);
        m.core.OnUndockEnded(LegEnd::kDone, Reason());
      } else {
        m.Outside();
      }
      m.Fixed(-0.2, 0.0);
      m.Run(0.2);
      ASSERT_TRUE(m.core.TakeDockCheck());
      EXPECT_TRUE(m.core.OnDockCheck(true, -0.2, 0.0, 0.02f, "").empty());
      m.Run(3);
      EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
      if (comes) m.Fixed(-0.2, 0.0, true);
      m.Run(comes ? 0.2 : 3);
      EXPECT_EQ(drive ? m.core.Driving() : m.core.Mowing(), comes);
      if (!comes) {
        EXPECT_EQ(m.core.RobotState().state, "IDLE");
      }
    }
  }
}

// A pose in the station frame too coarse to compare with or to drive by.
TEST(UndockByWheels, ACoarseDockPoseNeitherChecksNorLeadsBack) {
  Roofed m;
  m.Outside();
  m.at.position_accuracy = 0.2f;
  m.Fixed(-0.2, 0.0);
  m.Run(119);
  EXPECT_FALSE(m.core.TakeDockCheck());
  m.Run(2);
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
}

TEST(UndockByWheels, TheEndOfTheWayBackIsTold) {
  Roofed m;
  m.Outside();
  m.Check(-0.2, 0.3);
  m.Path();
  m.At(-0.3);
  m.core.OnUndockEnded(LegEnd::kFailed, Reason("STUCK", "The mower does not move"));
  m.Run(6);
  const auto events = m.core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_NE(failed->details.dump().find("does not move"), std::string::npos);
}

// The way back has to stay within the limits of the accuracy: it goes no farther than 1 m.
TEST(UndockByWheels, ALongWayOutIsCut) {
  LogicConfig config = Released();
  config.undock.distance = 1.5;
  Roofed m(config);
  EXPECT_NEAR(m.WayOut().poses.back().x, -1.0, 1e-9);
}

TEST(UndockByWheels, NothingDrivesWithoutThePoseFromTheContacts) {
  Roofed m;
  EXPECT_TRUE(m.Start().empty());
  m.core.OnChargeOff(true, "");
  m.core.OnDockPoseStarted(false, "the mower moves");
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_TRUE(Find(m.core.TakeEvents(), "UNDOCKING_FAILED"));
}

TEST(UndockByWheels, AStaleOrLostMapPoseDoesNotStopTheWayOut) {
  Roofed m;
  m.WayOut();
  m.core.OnPoseTimeout();
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  EXPECT_TRUE(m.core.DockFollowerActive());
  // Fixes through the roof tell nothing of the course.
  m.core.OnGnssFix(-1.0, 0.0);
  m.core.OnGnssFix(-1.0, 0.6);
  EXPECT_TRUE(m.core.DockFollowerActive());
}

TEST(UndockByWheels, RefusedWhereItIsNotSafe) {
  const auto refused = [](Roofed& m) {
    m.core.OnAction(kStart);
    m.core.OnDockCheck(false, 0, 0, 999.0f, "no recent RTK fixed position");
    EXPECT_FALSE(m.core.TakeStartDockPose());
    EXPECT_FALSE(m.core.TakeUndockPath());
    EXPECT_FALSE(m.core.TakeChargeOff());
    EXPECT_EQ(m.core.RobotState().state, "IDLE");
  };
  {
    SCOPED_TRACE("not released on the platform");
    LogicConfig config = Released();
    config.undock.by_wheels = false;
    Roofed m(config);
    refused(m);
    // Also where only the localization had no RTK fixed to take.
    m.Fixed(kDock.x, kDock.y);
    refused(m);
  }
  {
    SCOPED_TRACE("no docking there worked last");
    Roofed m(Released(), false);
    refused(m);
  }
  {
    SCOPED_TRACE("a way out too short to notice a turned station");
    LogicConfig config = Released();
    config.undock.distance = 0.7;
    Roofed m(config);
    refused(m);
  }
  {
    SCOPED_TRACE("limits of the accuracy the way was not worked out with");
    LogicConfig config = Released();
    config.dock_accuracy_per_m = 0.05;
    Roofed m(config);
    refused(m);
  }
  {
    SCOPED_TRACE("another station since the last docking");
    Roofed m;
    m.core.OnMapDock(DockPose{-1.0, 0.1, M_PI});
    refused(m);
    // Also when it was recorded while the logic did not run.
    Roofed restarted;
    restarted.core.RestoreDockLearner({{"for", {-1.0, 0.1, M_PI}}, {"docked_last", true}});
    refused(restarted);
  }
  {
    SCOPED_TRACE("far from the station");
    Roofed m;
    m.Float(kDock.x + 1.2, 0);
    refused(m);
  }
  {
    SCOPED_TRACE("askew on the contacts");
    Roofed m;
    PoseSnapshot pose;
    pose.x = kDock.x;
    pose.position_accuracy = pose.position_accuracy_at_heading = 0.3f;
    pose.rtk_float = pose.orientation_valid = true;
    pose.orientation_accuracy = static_cast<float>(2 * kDeg);
    pose.heading = 8 * kDeg;
    m.core.OnPose(pose);
    refused(m);
    pose.heading = 3 * kDeg;
    m.core.OnPose(pose);
    EXPECT_TRUE(m.Start().empty());
  }
}

// RTK fixed on the station that does not agree with it refuses as before, the wheels change nothing there.
TEST(UndockByWheels, AMismatchOnTheStationStaysARefusal) {
  Roofed m;
  m.Fixed(kDock.x, kDock.y);
  EXPECT_EQ(m.core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(m.core.OnDockCheck(true, kDock.x + 0.2, 0, 0.02f, "").code, "REFERENCE_MISMATCH");
  EXPECT_FALSE(m.core.TakeStartDockPose());
}

TEST(UndockByWheels, WithRtkFixedItLeavesInTheMapAsBefore) {
  Roofed m;
  m.Fixed(kDock.x, kDock.y);
  EXPECT_EQ(m.core.OnAction(kStart), ActionResult::kDone);
  EXPECT_TRUE(m.core.OnDockCheck(true, kDock.x, 0, 0.02f, "").empty());
  m.core.OnChargeOff(true, "");
  EXPECT_FALSE(m.core.TakeStartDockPose());
  const auto path = m.core.TakeUndockPath();
  ASSERT_TRUE(path);
  EXPECT_EQ(path->frame, LegFrame::kMap);
  EXPECT_TRUE(m.core.FollowerActive());
}
