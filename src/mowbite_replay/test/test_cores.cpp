#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include <mowbite_localization/dock_estimator_journal.h>
#include <mowbite_localization/estimator_journal.h>
#include <mowbite_journal/timeline.h>
#include <mowbite_logic/logic_journal.h>
#include <mowbite_safety/safety_journal.h>
#include <mowbite_schedule/schedule_journal.h>
#include <tron_mcu/mcu_journal.h>

#include "mowbite_replay/cores.h"

namespace fs = std::filesystem;
using mowbite_journal::CheckOutcome;
using mowbite_journal::Journal;
using mowbite_journal::Journaled;

namespace {

// Each core runs a short scenario with a journal; the replay of the run has to be bit-identical.
class CoreReplay : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("replay_test_" + std::to_string(getpid()) + "_" +
                                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    options_.dir = dir_.string();
    options_.reserve_mb = 0;
    std::string error;
    journal_ = Journal::Create(options_, &error);
    ASSERT_TRUE(journal_) << error;
  }
  void TearDown() override {
    fs::remove_all(dir_);
  }

  // Closes the journal and replays it.
  mowbite_journal::CheckReport Replay() {
    journal_.reset();
    return mowbite_journal::CheckRuns(dir_.string(), mowbite_replay::Cores());
  }

  static std::string Text(const mowbite_journal::CheckReport& report) {
    std::string text;
    for (const auto& line : report.lines) text += line + "\n";
    return text;
  }

  fs::path dir_;
  mowbite_journal::Options options_;
  std::unique_ptr<Journal> journal_;
};

TEST_F(CoreReplay, McuControl) {
  using C = tron::McuControl;
  tron::McuControlConfig config;
  config.allow_blade = true;
  config.imu_timeout_s = 0.5;
  config.imu_start_timeout_s = 2.0;
  config.cutter_firmware = {"1.2.3", "1.2.4"};
  {
    Journaled<C> mcu(journal_.get(), config);
    tron::WallClock wall;
    mcu.Call<&C::OnConnected>(0.0);
    mcu.Call<&C::OnFrame>();
    mcu.Call<&C::OnVersions>(tron::VersionInfo{{1, 2, 3}, {4, 5, 6}, {0, 0, 0}});
    for (int i = 0; i < 300; ++i) {
      const double now = 0.01 * i;
      tron::SensorInfo sensor;
      sensor.lift = i > 150 && i < 160;
      mcu.Call<&C::OnSensorInfo>(sensor, now);
      tron::ImuCounts imu;
      imu.pitch = static_cast<int16_t>(i);
      mcu.Call<&C::OnImu>(imu, now);
      mcu.Call<&C::OnDockContactSample>(i < 20);
      if (i % 10 == 0) mcu.Call<&C::OnCmdVel>(0.1f, -0.05f, now);
      if (i % 50 == 0) mcu.Call<&C::OnBladeRpm>(i, now);
      if (i == 100) {
        uint32_t reason = 0;
        mcu.Call<&C::SetBlade>(tron::BladeRequest{true, 80, 50, 1.0}, now, &reason);
        mcu.Call<&C::SetBlade>(tron::BladeRequest{true, 0, 0, 5.0}, now, nullptr);
      }
      if (i == 170) mcu.Call<&C::ReleaseEmergency>(now, 0u);
      if (i == 200) mcu.Call<&C::LatchEmergency>(tron::kReasonTilt);
      if (i == 250) mcu.Call<&C::SetCharging>(false, now);
      if (i == 260) mcu.Call<&C::SetHold>(i % 2 == 0);
      mcu.Call<&C::Tick>(now, wall);
    }
  }
  const auto report = Replay();
  EXPECT_EQ(report.outcome, CheckOutcome::kSame) << Text(report);
  EXPECT_NE(Text(report).find("mcu: bit-identical"), std::string::npos) << Text(report);
}

TEST_F(CoreReplay, SafetyFilter) {
  using F = mowbite_safety::SafetyFilter;
  using mowbite_safety::Source;
  {
    Journaled<F> safety(journal_.get(), mowbite_safety::SafetyConfig{});
    safety.Call<&F::SetMap>(std::string(R"({"areas": []})"));
    safety.Call<&F::SetMapFits>(true);
    safety.Call<&F::SetMaxPositionAccuracy>(0.05);
    safety.Call<&F::OnCapabilities>(true, 0.3, 0.3);
    for (int i = 0; i < 200; ++i) {
      const double now = 0.02 * i;
      safety.Call<&F::OnHardware>(false, 0u, now);
      safety.Call<&F::OnTilt>(i > 120 && i < 190 ? 40.0 : 2.0, now);
      safety.Call<&F::OnPose>(0.01 * i, 0.0, 0.02, true, now);
      safety.Call<&F::OnCommand>(i % 3 == 0 ? Source::kTeleop : Source::kFollower, 0.2, std::nan(""), now);
      safety.Call<&F::Tick>(now);
      safety.Call<&F::TakeLatchRequest>(now);
      if (i == 195) safety.Call<&F::OnRelease>(now);
    }
  }
  const auto report = Replay();
  EXPECT_EQ(report.outcome, CheckOutcome::kSame) << Text(report);
  EXPECT_NE(Text(report).find("safety: bit-identical"), std::string::npos) << Text(report);
}

// Journals from before the dock source: no dock_max_position_accuracy and dock_accuracy_per_m in the config and no
// OnDockPose in the table, nor the methods that came after it; they ran with a limit the same everywhere.
TEST(SafetyJournal, ConfigFromBeforeTheDockSourceTakesTheDefault) {
  using F = mowbite_safety::SafetyFilter;
  mowbite_safety::SafetyConfig config;
  config.dock_max_position_accuracy = 0.07;
  config.max_position_accuracy = 0.08;
  auto definition = mowbite_journal::CoreDefinition<F>(config, nlohmann::json::object());
  definition["config"].erase("dock_max_position_accuracy");
  definition["config"].erase("dock_accuracy_per_m");
  auto& methods = definition["methods"];
  const auto dock_pose = std::find_if(methods.begin(), methods.end(),
                                      [](const nlohmann::json& method) { return method.at("name") == "OnDockPose"; });
  ASSERT_NE(dock_pose, methods.end());
  methods.erase(dock_pose, methods.end());
  std::vector<std::string> names, signatures;
  for (const auto& method : methods) {
    names.push_back(method.at("name"));
    signatures.push_back(method.at("signature"));
  }
  definition["table"] = mowbite_journal::detail::TableChecksum(names, signatures);

  const auto read = definition.at("config").get<mowbite_safety::SafetyConfig>();
  EXPECT_EQ(read.dock_max_position_accuracy, 0.03);
  EXPECT_EQ(read.dock_accuracy_per_m, 0.0);
  EXPECT_EQ(read.max_position_accuracy, 0.08);
  EXPECT_NO_THROW(mowbite_journal::Replayer<F>{definition});
}

TEST(SafetyJournal, ConfigWithoutAnOlderFieldIsRefused) {
  nlohmann::json config = mowbite_safety::SafetyConfig{};
  config.erase("max_position_accuracy");
  EXPECT_THROW(config.get<mowbite_safety::SafetyConfig>(), nlohmann::json::exception);
}

TEST_F(CoreReplay, Estimator) {
  using E = mowbite_localization::Estimator;
  mowbite_localization::EstimatorConfig config;
  config.gyro.calibration_time = 0.5;
  {
    Journaled<E> estimator(journal_.get(), config);
    estimator.Call<&E::SetAntennaOffset>(0.1, 0.0, 0.0);
    estimator.Call<&E::SetWheelScale>(1000.0, 990.0);
    estimator.Call<&E::SetGpsLimits>(0.1, 10.0);
    for (int i = 0; i < 500; ++i) {
      const double t = 0.01 * i;
      estimator.Call<&E::AddImu>(t, i < 100 ? 0.001 : 0.02);
      estimator.Call<&E::AddWheels>(t, i < 100 ? 0.0 : 0.3, 0.02);
      if (i % 10 == 0) {
        mowbite_localization::GnssFix fix;
        fix.solution = 4;
        fix.accuracy = 0.02;
        fix.x = 0.003 * i;
        fix.y = 0.001 * i;
        fix.motion_valid = i > 100;
        fix.motion_x = 0.3;
        estimator.Call<&E::AddFix>(fix, t);
      }
      estimator.Call<&E::TakeJump>();
      estimator.Call<&E::TakeAligned>();
      estimator.Call<&E::TakeGyroWarnings>();
      if (i == 300) estimator.Call<&E::SetHeading>(0.5, t);
      if (i == 400) estimator.Call<&E::SetPose>(mowbite_localization::Pose2{1.0, 2.0, 0.3});
      if (i == 450) estimator.Call<&E::SetGpsEnabled>(false);
    }
  }
  const auto report = Replay();
  EXPECT_EQ(report.outcome, CheckOutcome::kSame) << Text(report);
  EXPECT_NE(Text(report).find("localization: bit-identical, 2556 calls"), std::string::npos) << Text(report);
}

TEST_F(CoreReplay, DockEstimator) {
  using D = mowbite_localization::DockEstimator;
  mowbite_localization::DockConfig config;
  config.marker_x = -0.175;
  {
    Journaled<D> dock(journal_.get(), config);
    dock.Call<&D::SetDockedHeading>(M_PI);
    dock.Call<&D::SetHint>(M_PI, 0.0);
    for (int i = 0; i < 400; ++i) {
      const double t = 0.02 * i;
      const bool still = i < 200;
      dock.Call<&D::AddMotion>(mowbite_localization::Motion{t, still ? 0.0 : -0.002, 0.0001, 0.02, still});
      if (i % 5 == 0 && i > 60) {
        mowbite_localization::MarkerImage image;
        image.time = t - 0.1;
        image.x = -0.975 + (still ? 0.0 : 0.002 * (i - 200));
        image.y = 0.001 * (i % 3);
        image.covariance = {1e-5, 0.0, 0.0, 0.0, 1e-5, 0.0, 0.0, 0.0, 0.0};
        if (i == 300) image.x += 0.5;
        dock.Call<&D::AddMarker>(image, t);
      }
    }
  }
  const auto report = Replay();
  EXPECT_EQ(report.outcome, CheckOutcome::kSame) << Text(report);
  EXPECT_NE(Text(report).find("dock_localization: bit-identical"), std::string::npos) << Text(report);
}

TEST_F(CoreReplay, LogicCore) {
  using L = mowbite_logic::LogicCore;
  using namespace mowbite_logic;
  LogicConfig config;
  config.id_seed = 42;
  config.mow_with_blade = true;
  {
    Journaled<L> logic(journal_.get(), config, {{"api", 6}});
    HardwareSnapshot hw;
    hw.telemetry_ok = true;
    hw.battery_ok = true;
    hw.battery_voltage = 24.5f;
    hw.battery_percentage = 80;
    hw.blade.ok = hw.left.ok = hw.right.ok = true;
    PoseSnapshot pose;
    pose.x = 1;
    pose.y = 2;
    pose.position_accuracy = 0.02f;
    pose.orientation_accuracy = 0.01f;
    pose.orientation_valid = true;
    logic.Call<&L::OnMapStatus>(MapDatum::kMatch, std::string());
    logic.Call<&L::OnCapabilities>(true, true);
    logic.Call<&L::OnBladeAllowed>(true);
    logic.Call<&L::OnMowMap>(std::vector<JobArea>{{"front", "Front", true}, {"bed", "Bed", false}}, Reason());
    for (int i = 0; i < 100; ++i) {
      const double now = 0.1 * i;
      hw.time_s = now;
      hw.emergency = i >= 40 && i < 45;
      hw.emergency_reason = hw.emergency ? kEmergencyLift : 0;
      logic.Call<&L::OnHardwareStatus>(hw);
      pose.x = 1 + 0.01 * i;
      logic.Call<&L::OnPose>(pose);
      logic.Call<&L::OnTick>(now);
      if (i == 10) logic.Call<&L::OnAction>(std::string("mowing.start"));
      if (i == 50) logic.Call<&L::Command>(std::string("emergency.reset"), json::object(), Reason());
      if (i == 51) logic.Call<&L::OnReleaseAnswered>(now);
      if (i == 60) logic.Call<&L::Command>(std::string("mowing.start"), json{{"areas", {"front"}}}, Reason());
      logic.Call<&L::NextJobStep>(now);
      logic.Call<&L::TakeEffects>();
    }
  }
  const auto report = Replay();
  EXPECT_EQ(report.outcome, CheckOutcome::kSame) << Text(report);
  EXPECT_NE(Text(report).find("logic: bit-identical"), std::string::npos) << Text(report);
}

// Journals replay while their table is the start of today's: the methods of the logic keep name, place and signature,
// new ones only come at the end. The checksum covers the first kTableLength entries.
TEST(LogicJournal, TheTableIsOnlyAppendedTo) {
  using L = mowbite_logic::LogicCore;
  constexpr size_t kTableLength = 72;
  constexpr char kTableChecksum[] = "54360ed418726cbd";
  const auto definition = mowbite_journal::CoreDefinition<L>(mowbite_logic::LogicConfig(), nlohmann::json::object());
  const auto& methods = definition.at("methods");
  ASSERT_GE(methods.size(), kTableLength);
  std::vector<std::string> names, signatures;
  for (size_t i = 0; i < kTableLength; ++i) {
    names.push_back(methods[i].at("name"));
    signatures.push_back(methods[i].at("signature"));
  }
  EXPECT_EQ(mowbite_journal::detail::TableChecksum(names, signatures), kTableChecksum)
      << "a method of the journal table changed: new methods only at its end";
}

// The way back onto the station steers, in the frame of the station; the usual way out keeps the text it had.
TEST(LogicJournal, KeepsHowAWayOffTheStationDrives) {
  mowbite_logic::UndockPath path;
  const nlohmann::json out = path;
  EXPECT_EQ(out.size(), 4u) << out;
  EXPECT_TRUE(out.get<mowbite_logic::UndockPath>().straight);
  EXPECT_EQ(out.get<mowbite_logic::UndockPath>().frame, mowbite_logic::LegFrame::kMap);
  path.straight = false;
  path.end_tolerance = 0.005;
  path.frame = mowbite_logic::LegFrame::kDock;
  path.max_cross_track = 0.1;
  const auto back = nlohmann::json(path).get<mowbite_logic::UndockPath>();
  EXPECT_FALSE(back.straight);
  EXPECT_EQ(back.end_tolerance, path.end_tolerance);
  EXPECT_EQ(back.frame, path.frame);
  EXPECT_EQ(back.max_cross_track, path.max_cross_track);
}

// The way around objects ahead; a step without one keeps the text it had.
TEST(LogicJournal, KeepsTheWayAroundOfAStep) {
  mowbite_logic::JobStep step;
  step.kind = mowbite_logic::JobStep::Kind::kFollow;
  step.start_index = 3;
  nlohmann::json line = step;
  EXPECT_EQ(line.size(), 7u) << line;
  EXPECT_FALSE(line.get<mowbite_logic::JobStep>().from);
  step.from = mowbite_logic::JobPose{1, 2, 0.5};
  step.id = 4;
  step.leave = 14;
  step.join = 26;
  step.way = {{1, 2, 0.5}, {2, 3, 0.7}};
  line = step;
  const auto back = line.get<mowbite_logic::JobStep>();
  EXPECT_EQ(back.kind, step.kind);
  EXPECT_EQ(back.start_index, 3u);
  ASSERT_TRUE(back.from);
  EXPECT_EQ(back.from->heading, 0.5);
  EXPECT_EQ(back.id, 4);
  EXPECT_EQ(back.leave, 14u);
  EXPECT_EQ(back.join, 26u);
  ASSERT_EQ(back.way.size(), 2u);
  EXPECT_EQ(back.way[1].y, 3);
}

// slow and no_pose of a status and missing_after of the config are part of what a journal replays; one from before them
// reads with their defaults.
TEST(LogicJournal, KeepsSlowOfAStatusAndMissingAfter) {
  mowbite_logic::ObstacleSample sample;
  sample.slow = sample.no_pose = true;
  nlohmann::json line = sample;
  EXPECT_TRUE(line.get<mowbite_logic::ObstacleSample>().slow);
  EXPECT_TRUE(line.get<mowbite_logic::ObstacleSample>().no_pose);
  line.erase("slow");
  line.erase("no_pose");
  EXPECT_FALSE(line.get<mowbite_logic::ObstacleSample>().slow);
  EXPECT_FALSE(line.get<mowbite_logic::ObstacleSample>().no_pose);
  mowbite_logic::ObstacleConfig config;
  config.missing_after = 7.5;
  line = config;
  EXPECT_EQ(line.get<mowbite_logic::ObstacleConfig>().missing_after, 7.5);
  line.erase("missing_after");
  EXPECT_EQ(line.get<mowbite_logic::ObstacleConfig>().missing_after, mowbite_logic::ObstacleConfig().missing_after);
}

// The bytes of a double as a call has them (little endian) and as CBOR has them (big endian).
std::string DoubleBytes(double value, bool big_endian) {
  std::string bytes(sizeof(value), '\0');
  std::memcpy(bytes.data(), &value, sizeof(value));
  if (big_endian) std::reverse(bytes.begin(), bytes.end());
  return bytes;
}

std::string Unpacked(const std::string& run) {
  std::string bytes;
  for (const auto& path : mowbite_journal::ListRun(run).segments) {
    mowbite_journal::Segment segment;
    std::string error;
    EXPECT_TRUE(mowbite_journal::ReadSegment(path, &segment, &error)) << error;
    bytes.append(segment.raw.begin(), segment.raw.end());
  }
  return bytes;
}

// Days since 1970 of the date an ISO text or a run name starts with.
int64_t DayOf(const std::string& text) {
  std::tm tm{};
  const bool dashes = text.size() > 4 && text[4] == '-';
  tm.tm_year = std::stoi(text.substr(0, 4)) - 1900;
  tm.tm_mon = std::stoi(text.substr(dashes ? 5 : 4, 2)) - 1;
  tm.tm_mday = std::stoi(text.substr(dashes ? 8 : 6, 2));
  return static_cast<int64_t>(timegm(&tm)) / 86400;
}

nlohmann::json FirstHead(const std::string& run) {
  mowbite_journal::Segment segment;
  std::string error;
  EXPECT_TRUE(mowbite_journal::ReadSegment(mowbite_journal::ListRun(run).segments.at(0), &segment, &error)) << error;
  const auto& head = segment.records.at(0);
  EXPECT_EQ(head.method, mowbite_journal::kHead);
  return nlohmann::json::from_cbor(head.data, head.data + head.size);
}

std::vector<nlohmann::json> Exported(const std::string& run, const std::string& stream, const std::string& method) {
  std::ostringstream out;
  std::string error;
  EXPECT_TRUE(mowbite_journal::ExportJsonl(run, mowbite_replay::Cores(), {stream, method}, out, &error)) << error;
  std::vector<nlohmann::json> lines;
  std::istringstream in(out.str());
  std::string line;
  while (std::getline(in, line)) lines.push_back(nlohmann::json::parse(line));
  return lines;
}

// The logic with its datum and clock, the schedule asking the weather at its place and the MCU sending a heartbeat:
// the copy has none of the coordinates, the wall clock 1092 days earlier and reads and replays.
TEST_F(CoreReplay, AnonymizedCopyHasNoPlace) {
  using L = mowbite_logic::LogicCore;
  using S = mowbite_schedule::Scheduler;
  using C = tron::McuControl;
  constexpr double kLatitude = 51.123456;
  constexpr double kLongitude = 7.654321;
  constexpr char kBerlin[] = "CET-1CEST,M3.5.0,M10.5.0/3";
  std::string reason;
  // Monday 15 June 2026, 10:00 in Berlin.
  const int64_t wall = mowbite_time::TimeZone::Parse(kBerlin, &reason)->ToUnix({2026, 6, 15}, 600);
  {
    mowbite_logic::LogicConfig config;
    config.id_seed = 7;
    Journaled<L> logic(journal_.get(), config, {{"api", 6}});
    logic.Call<&L::OnClock>(true, std::string(), static_cast<double>(wall) - 100.0);
    logic.Call<&L::OnDatum>(kLatitude, kLongitude);
    logic.Call<&L::OnTick>(100.0);
    logic.Call<&L::TakeEffects>();

    mowbite_schedule::ScheduleFile file;
    const nlohmann::json change = {{"enabled", 1},
                                   {"tz", kBerlin},
                                   {"skip_forecast", 1},
                                   {"plans", {{{"days", {1, 2, 3, 4, 5, 6, 7}}, {"time", "10:00"}}}}};
    ASSERT_FALSE(mowbite_schedule::ApplySchedule(change, true, 0, &file));
    file.changed_at = wall - 36000;
    Journaled<S> schedule(journal_.get(), mowbite_schedule::SchedulerStart{file, true, nullptr, nullptr, wall - 36000});
    mowbite_schedule::Facts facts;
    facts.wall = wall;
    facts.mono = 100.0;
    facts.clock_ok = true;
    facts.logic_fresh = true;
    facts.state = "IDLE";
    facts.docked = true;
    facts.battery = 100;
    facts.rain_sensor = true;
    facts.latitude = kLatitude;
    facts.longitude = kLongitude;
    facts.areas = {{"a", true}};
    schedule.Call<&S::Tick>(facts);
    ASSERT_TRUE(schedule.Call<&S::TakeOutput>().weather);

    tron::McuControlConfig device;
    device.device_hash = std::string(32, 'a') + std::string(32, 'b');
    Journaled<C> mcu(journal_.get(), device);
    mcu.Call<&C::OnConnected>(0.0);
    mcu.Call<&C::OnFrame>();
    mcu.Call<&C::OnFirmwareMeasure>(true, "1.2.3", "4.5.6", device.device_hash, 1u, true, 0.0);
    mcu.Call<&C::Tick>(0.0, tron::WallClock{2026, 6, 15, 8, 0, 0, 0});
    const uint16_t port = journal_->Define({{"name", "port.tx"}, {"kind", "raw"}});
    const uint8_t frame[4] = {0xA5, 26, 6, 15};
    journal_->Append(port, mowbite_journal::kRawBytes, frame, sizeof(frame));
  }
  journal_.reset();
  const auto runs = mowbite_journal::ListRuns(dir_.string());
  ASSERT_EQ(runs.size(), 1u);
  const std::string copy = (dir_ / "copy").string();
  std::string error;
  const auto cores = mowbite_replay::Cores();
  const mowbite_journal::AnonymizeOptions options;
  ASSERT_TRUE(mowbite_journal::AnonymizeRun(runs[0], copy, cores, options, &error)) << error;
  EXPECT_FALSE(mowbite_journal::AnonymizeRun(runs[0], copy, cores, options, &error));

  const std::string before = Unpacked(runs[0]);
  const std::string after = Unpacked(copy);
  for (double value : {kLatitude, kLongitude}) {
    EXPECT_NE(before.find(DoubleBytes(value, false)), std::string::npos);
    EXPECT_NE(before.find(DoubleBytes(value, true)), std::string::npos);
    EXPECT_EQ(after.find(DoubleBytes(value, false)), std::string::npos) << value;
    EXPECT_EQ(after.find(DoubleBytes(value, true)), std::string::npos) << value;
  }
  EXPECT_NE(before.find("aabb"), std::string::npos);
  // The hash of the device tells which copies are of one mower.
  for (const char* text : {"51.123456", "7.654321", "aabb"}) {
    EXPECT_EQ(after.find(text), std::string::npos) << text;
  }
  EXPECT_NE(after.find(DoubleBytes(52.0, false)), std::string::npos);
  EXPECT_NE(after.find(DoubleBytes(9.0, false)), std::string::npos);

  const auto head_before = FirstHead(runs[0]);
  const auto head_after = FirstHead(copy);
  for (const char* key : {"start_utc", "segment_start_utc", "run"}) {
    EXPECT_EQ(DayOf(head_before.at(key)) - DayOf(head_after.at(key)), 1092) << key;
  }
  EXPECT_EQ(head_after.at("boot_id"), "00000000-0000-0000-0000-000000000000");
  EXPECT_NE(head_before.at("boot_id"), head_after.at("boot_id"));

  const int64_t shift = int64_t{1092} * 86400;
  const auto ticks = Exported(copy, "schedule", "Tick");
  ASSERT_EQ(ticks.size(), 1u);
  EXPECT_EQ(ticks[0]["args"][0]["wall"], wall - shift);
  EXPECT_EQ(ticks[0]["args"][0]["latitude"], 52.0);
  EXPECT_EQ(ticks[0]["args"][0]["longitude"], 9.0);
  const auto outputs = Exported(copy, "schedule", "TakeOutput");
  ASSERT_EQ(outputs.size(), 1u);
  EXPECT_EQ(outputs[0]["result"]["weather"]["latitude"], 52.0);
  const auto clocks = Exported(copy, "logic", "OnClock");
  ASSERT_EQ(clocks.size(), 1u);
  EXPECT_EQ(clocks[0]["args"][2], static_cast<double>(wall - 100 - shift));
  const auto mcu_ticks = Exported(copy, "mcu", "Tick");
  ASSERT_EQ(mcu_ticks.size(), 1u);
  const auto& clock = mcu_ticks[0]["args"][1];
  EXPECT_EQ((std::vector<int>{clock["year"].get<int>(), clock["month"].get<int>(), clock["day"].get<int>()}),
            (std::vector<int>{2023, 6, 19}));
  const auto port = Exported(copy, "port.tx", "bytes");
  ASSERT_EQ(port.size(), 1u);
  EXPECT_EQ(port[0]["hex"], "00000000");

  const auto report = mowbite_journal::CheckRuns(copy, mowbite_replay::Cores());
  EXPECT_NE(report.outcome, CheckOutcome::kError) << Text(report);
  EXPECT_EQ(Text(report).find("cannot"), std::string::npos) << Text(report);
  EXPECT_NE(Text(report).find("mcu: bit-identical, 4 calls"), std::string::npos) << Text(report);
  error.clear();
  const std::string timeline = mowbite_journal::Timeline({copy}, INT64_MIN, INT64_MAX, 1 << 20, &error);
  EXPECT_TRUE(error.empty()) << error;
  EXPECT_NE(timeline.find("\"method\":\"OnDatum\""), std::string::npos) << timeline;
}

// Names of areas, whatever else the map carries and who sent a command are not in the copy, and it replays the same.
TEST_F(CoreReplay, AnonymizedCopyHasNoNames) {
  using L = mowbite_logic::LogicCore;
  using F = mowbite_safety::SafetyFilter;
  const std::string map = R"({"areas": [{"id": "a1", "properties": {"type": "mow", "name": "Behind Anna", "k": "Anna"},
      "outline": [{"x": 0, "y": 0}, {"x": 4, "y": 0}, {"x": 4, "y": 3}]}], "docking_stations": []})";
  {
    mowbite_logic::LogicConfig config;
    config.id_seed = 7;
    Journaled<L> logic(journal_.get(), config, {{"api", 6}});
    logic.Call<&L::OnTick>(100.0);
    logic.Call<&L::OnMowMap>(std::vector<mowbite_logic::JobArea>{{"a1", "Behind Anna", true, 5}},
                             mowbite_logic::Reason());
    logic.Call<&L::RestoreAlarm>(nlohmann::json{{"state", "moved"}, {"since", 1781510400}, {"reason", "CARRIED"}});
    logic.Call<&L::TakeEffects>();
    ASSERT_TRUE(logic.Call<&L::ClearAlarm>("anna-phone"));
    logic.Call<&L::PauseAlarm>(600.0, 100.0, "anna-pause");
    logic.Call<&L::RestoreAlarmSettings>(nlohmann::ordered_json{{"siren", true}});
    logic.Call<&L::SetAlarmSettings>(nlohmann::ordered_json{{"enabled", false}}, "anna-tv");
    logic.Call<&L::CalibrationStart>(std::vector<mowbite_logic::Reason>{}, "anna-tablet", 100.0);
    logic.Call<&L::Command>("mowing.start", nlohmann::json{{"client", "anna-watch"}}, mowbite_logic::Reason());
    logic.Call<&L::TakeEffects>();
    // Refused ones: the client, and a name the command does not take.
    for (const char* call : {"Command", "RemoteCommand"}) {
      const nlohmann::json by = {{"client", "Anna Refused"}}, noted = {{"note", "Anna's roses"}};
      for (const auto& params : {by, noted}) {
        const auto outcome = call[0] == 'C' ? logic.Call<&L::Command>("mowing.start", params, mowbite_logic::Reason())
                                            : logic.Call<&L::RemoteCommand>("mowing.start", params,
                                                                            mowbite_logic::Reason());
        ASSERT_FALSE(outcome.invalid.empty()) << call;
      }
    }
    // Names where ids belong.
    logic.Call<&L::Command>("mowing.start", nlohmann::json{{"areas", {"Anna's beds"}}}, mowbite_logic::Reason());
    logic.Call<&L::Command>("mowing.start",
                            nlohmann::json{{"tasks", {{{"area_id", "a1"}, {"name", "Anna's hedge"}}}}},
                            mowbite_logic::Reason());
    // Why the map does not fit names the place, and so does what is refused for it.
    const std::string why = "The map was recorded for the datum 51.1234567, 7.7654321, the datum in use is "
                            "51.1234999, 7.7654999 (4.40 m apart)";
    logic.Call<&L::OnMapStatus>(mowbite_logic::MapDatum::kMismatch, why);
    logic.Call<&L::OnMowMap>(std::vector<mowbite_logic::JobArea>{}, mowbite_logic::Reason("MAP_MISMATCH", why));
    logic.Call<&L::Command>("mowing.start", nlohmann::json{{"client", "app"}}, mowbite_logic::Reason());
    logic.Call<&L::RefuseStart>(mowbite_logic::Reason("MAP_MISMATCH", why));
    logic.Call<&L::TakeEffects>();
    Journaled<mowbite_schedule::Scheduler> schedule(journal_.get(), mowbite_schedule::SchedulerStart());
    ASSERT_TRUE(schedule.Call<&mowbite_schedule::Scheduler::SetSchedule>(
        nlohmann::json{{"plans", {{{"days", {1}}, {"time", "10:10"}, {"name", "Anna's plan"}}}}}, 1781510400));
    ASSERT_FALSE(schedule.Call<&mowbite_schedule::Scheduler::SetSchedule>(
        nlohmann::json{{"plans", {{{"days", {1}}, {"time", "10:10"}, {"areas", {"Anna's lawn"}}}}}}, 1781510400));
    Journaled<F> safety(journal_.get(), mowbite_safety::SafetyConfig{});
    safety.Call<&F::SetMap>(map);
    safety.Call<&F::SetMapFits>(true);
  }
  journal_.reset();
  const auto runs = mowbite_journal::ListRuns(dir_.string());
  ASSERT_EQ(runs.size(), 1u);
  const std::string copy = (dir_ / "copy").string();
  std::string error;
  const auto cores = mowbite_replay::Cores();
  ASSERT_TRUE(mowbite_journal::AnonymizeRun(runs[0], copy, cores, mowbite_journal::AnonymizeOptions(), &error))
      << error;
  const std::string before = Unpacked(runs[0]);
  const std::string after = Unpacked(copy);
  for (const char* text : {"Behind Anna", "\"k\": \"Anna\"", "anna-phone", "anna-pause", "anna-tablet", "anna-tv",
                           "anna-watch",
                           "Anna Refused", "Anna's roses", "Anna's beds", "Anna's hedge", "Anna's plan", "Anna's lawn",
                           "51.1234567, 7.7654321", "51.1234999", "7.7654999"}) {
    EXPECT_NE(before.find(text), std::string::npos) << text;
    EXPECT_EQ(after.find(text), std::string::npos) << text;
  }
  EXPECT_NE(after.find("a1"), std::string::npos);
  EXPECT_NE(after.find(mowbite_journal::AnonymizeOptions::kHidden), std::string::npos);
  const auto report = mowbite_journal::CheckRuns(copy, cores);
  EXPECT_EQ(report.outcome, CheckOutcome::kSame) << Text(report);
}

// HideClient keeps what a command takes apart from what it refuses.
TEST(LogicJournal, AHiddenClientIsTakenWhereTheNameWas) {
  const std::regex taken(mowbite_api::kClientPattern);
  for (const char* client : {"anna", "a", "anna-watch_2", "abcdefghijklmnop", "abcdefghijklmnopq", "Anna", "2anna",
                             "-a", "anna schmidt", "anna\n", "<hidden>"}) {
    const std::string hidden = mowbite_journal::AnonymizeOptions::HideClient(client);
    EXPECT_EQ(std::regex_search(hidden, taken), std::regex_search(client, taken)) << client;
    EXPECT_NE(hidden.find_first_of("<o"), std::string::npos) << client;
  }
}

// The effects that name an area, who sent a command or the height of the sun, which tells the place.
TEST(LogicJournal, TheCopyHidesWhatAnEffectTells) {
  using L = mowbite_logic::LogicCore;
  mowbite_logic::Event event;
  event.type = "AREA_SKIPPED";
  event.details = {{"area_id", "a1"}, {"area_name", "Behind Anna"}};
  mowbite_logic::ObstacleNote note;
  note.area_id = "a1";
  note.area_name = "Behind Anna";
  mowbite_journal::Out call;
  call.PutU32(0);
  mowbite_logic::Event dark;
  dark.type = "DOCKING";
  dark.details = {{"reason", "DARK"}, {"sun_elevation", -0.8412345}};
  const mowbite_logic::AlignDone align{"docking.start", {{"client", "anna-watch"}}};
  mowbite_journal::Write<std::vector<mowbite_logic::Effect>>(call, {event, note, dark, align});
  using Methods = mowbite_journal::CoreTraits<L>::Methods;
  constexpr size_t kIndex = mowbite_journal::detail::IndexOf<&L::TakeEffects>(Methods());
  mowbite_journal::Out out;
  ASSERT_TRUE(mowbite_journal::Anonymizer<L>::Get().Rewrite(kIndex, call.data(), call.size(),
                                                           mowbite_journal::AnonymizeOptions(), &out));
  mowbite_journal::In in(out.data(), out.size());
  EXPECT_EQ(in.GetU32(), 0u);
  const auto effects = mowbite_journal::Read<std::vector<mowbite_logic::Effect>>(in);
  ASSERT_EQ(effects.size(), 4u);
  EXPECT_EQ(std::get<mowbite_logic::Event>(effects[0]).details,
            (mowbite_logic::json{{"area_id", "a1"}, {"area_name", "<hidden>"}}));
  EXPECT_EQ(std::get<mowbite_logic::ObstacleNote>(effects[1]).area_name, "<hidden>");
  EXPECT_EQ(std::get<mowbite_logic::ObstacleNote>(effects[1]).area_id, "a1");
  EXPECT_EQ(std::get<mowbite_logic::Event>(effects[2]).details["sun_elevation"], 0.0);
  EXPECT_EQ(std::get<mowbite_logic::AlignDone>(effects[3]).params, (mowbite_logic::json{{"client", "other"}}));
}

// The day of the year nearly stays: a plan in August still starts in summer time.
TEST_F(CoreReplay, TheCopyOfAPlanInSummerReplaysTheSame) {
  using S = mowbite_schedule::Scheduler;
  constexpr char kBerlin[] = "CET-1CEST,M3.5.0,M10.5.0/3";
  std::string reason;
  const int64_t wall = mowbite_time::TimeZone::Parse(kBerlin, &reason)->ToUnix({2026, 8, 15}, 600);
  {
    mowbite_schedule::ScheduleFile file;
    const nlohmann::json plan = {{"days", {1, 2, 3, 4, 5, 6, 7}}, {"time", "10:00"}};
    ASSERT_FALSE(mowbite_schedule::ApplySchedule({{"enabled", 1}, {"tz", kBerlin}, {"plans", {plan}}}, true, 0, &file));
    file.changed_at = wall - 36000;
    Journaled<S> schedule(journal_.get(),
                          mowbite_schedule::SchedulerStart{file, true, nullptr, nullptr, wall - 36000});
    mowbite_schedule::Facts facts;
    facts.clock_ok = facts.logic_fresh = facts.docked = true;
    facts.state = "IDLE";
    facts.battery = 100;
    facts.latitude = 51.123456;
    facts.longitude = 7.654321;
    facts.areas = {{"a", true}};
    bool started = false;
    for (int i = -3; i < 5; ++i) {
      facts.wall = wall + i;
      facts.mono = 100.0 + i;
      schedule.Call<&S::Tick>(facts);
      started = started || schedule.Call<&S::TakeOutput>().start;
    }
    ASSERT_TRUE(started);
  }
  journal_.reset();
  const auto runs = mowbite_journal::ListRuns(dir_.string());
  ASSERT_EQ(runs.size(), 1u);
  const std::string copy = (dir_ / "copy").string();
  std::string error;
  const auto cores = mowbite_replay::Cores();
  ASSERT_TRUE(mowbite_journal::AnonymizeRun(runs[0], copy, cores, mowbite_journal::AnonymizeOptions(), &error))
      << error;
  const auto report = mowbite_journal::CheckRuns(copy, cores);
  EXPECT_EQ(report.outcome, CheckOutcome::kSame) << Text(report);
}

}  // namespace
