#include "logic_node.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <mowbite_component/node_options.h>
#include <rclcpp_components/register_node_macro.hpp>
#include <mowbite_msgs/align.hpp>
#include <mowbite_msgs/blade.hpp>
#include "mowbite_bridge/event_builder.h"

namespace mowbite_logic {

namespace {

// S2 answers a release within 2 s (its own limit for the driver); later counts as no answer.
constexpr double kReleaseTimeoutS = 3.0;
// Rounds of effects in one step: the callback, the next step of the job or docking, what their answers bring up.
constexpr int kMaxRounds = 4;
// A write of os-session.json or checkpoint.json longer than this (ms) gets a line with its time.
constexpr double kSlowWriteMs = 50.0;
// One write longer than this: an error line every 5 s until it ends; a start waits no longer for its session.
constexpr int kWriterStuckMs = 5000;

// s a calibration program has to confirm a stop before its goal no longer blocks the next start.
constexpr double kCalibrationStopWaitS = 10.0;

using Wait = mowbite_hold::FileWriter::Wait;
using mowbite_msgs::msg::ButtonEvent;
static_assert(static_cast<int>(Button::kHome) == ButtonEvent::BUTTON_HOME);
static_assert(static_cast<int>(Button::kStart) == ButtonEvent::BUTTON_START);
static_assert(static_cast<int>(Button::kPower) == ButtonEvent::BUTTON_POWER);
static_assert(kAlignMaxLinear == mowbite_msgs::msg::DriveCommand::ALIGN_MAX_LINEAR);
static_assert(kAlignDistance == mowbite_msgs::msg::DriveCommand::ALIGN_DISTANCE);
static_assert(kAlignMaxMove == mowbite_msgs::msg::DriveCommand::ALIGN_MAX_MOVE);
static_assert(kAlignMargin == mowbite_msgs::msg::DriveCommand::ALIGN_MARGIN);
static_assert(static_cast<int>(Press::kHeld) == ButtonEvent::PRESS_HELD);
static_assert(static_cast<int>(Press::kShort) == ButtonEvent::PRESS_SHORT);

using mowbite_hold::WriteFileSafely;

Reason FollowerMissing() {
  return Reason("FOLLOWER_MISSING", "The follower is not running");
}

}  // namespace

std::string ClientSuffix(const std::string& client) {
  return client.empty() ? "" : " (client " + client + ")";
}

Reason PlannerMissing() {
  return Reason("PLANNER_MISSING", "The planner is not running");
}

LogicNode::LogicNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("mowbite_logic", mowbite_component::StartupOnly(options)),
      journal_(mowbite_journal::OpenFromParameters(*this)),
      core_(journal_, LoadLogicConfig(*this), {{"api", mowbite_api::kApi}}),
      journal_watch_(journal_),
      geometry_(FactoryGeometry()) {
  journal_timer_ = create_wall_timer(std::chrono::seconds(10), [this] { journal_watch_.Check(get_logger()); });
  hw_timeout_s_ = declare_parameter("hw_status_timeout", 2.0);
  pose_timeout_s_ = declare_parameter("pose_timeout", 2.0);
  // mowbite_map answers at once; a recording waits this long (s) before it counts as not saved.
  map_edit_timeout_s_ = declare_parameter("map_edit_timeout", 5.0);
  // The checkpoint of the mowing job and the settings of params.set; empty: none, a restart starts over with the
  // parameter files.
  data_dir_ = declare_parameter("data_dir", std::string());
  // system.hold of the updater; the drivers read the same file themselves.
  hold_path_ = data_dir_.empty() ? "" : data_dir_ + "/hold.json";
  data_rollback_path_ = data_dir_.empty() ? "" : data_dir_ + "/data_rollback.json";
  // The lock of the setup program, looked at every 100 ms with the blade; empty without data_dir.
  lock_watch_ = std::make_unique<mowbite_hold::SafetyLockWatch>(
      data_dir_.empty() ? "" : data_dir_ + "/" + mowbite_hold::kSafetyLockFile);
  lock_watch_->Poll();
  RestoreHold();
  firmware_watch_ = std::make_unique<mowbite_hold::FirmwareHoldWatch>(
      data_dir_.empty() ? "" : data_dir_ + "/" + mowbite_hold::kFirmwareHoldFile);
  core_.Call<&LogicCore::SetFirmwareHold>(firmware_watch_->Poll().closed);
  RestoreDataRollback();
  LoadLogicParams();
  LoadGeometryEntries();
  std::string problem;
  recorded_by_ = LoadRecordedBy(data_dir_, &problem);
  if (data_dir_.empty()) {
    RCLCPP_WARN(get_logger(), "No data_dir: recorded areas follow robot.geometry.set only until a restart");
  } else if (!problem.empty()) {
    RCLCPP_ERROR(get_logger(), "%s: recorded areas follow robot.geometry.set only until a restart", problem.c_str());
  }
  TellBody();
  // The blade: a lease of blade_lease (s), renewed every blade_renew (s) while the logic wants it to turn.
  blade_lease_s_ = declare_parameter("blade_lease", 1.0);
  blade_renew_s_ = declare_parameter("blade_renew", 0.5);
  // G22: no sign of the follower (goal taken, feedback every 0.5 s) for this long (s) while it has a path: the path
  // ends here, without waiting for the follower, and the mower and the blade stop.
  follower_timeout_s_ = declare_parameter("follower_timeout", 2.0);
  blade_client_ = create_client<mowbite_msgs::srv::SetBlade>("hw/blade");
  RestoreCheckpoint();
  // Before the restart hold, which drops the place of the lock.
  RestoreDriveOnLock();
  RestoreDockingHistory();
  RestoreDockLearner();
  RestoreAlarm();
  // The launch argument of the platform: false, its drivers did not start.
  drivers_off_ = declare_parameter("hardware", std::string("true")) == "false";
  // The kernel record of the platform ("<unix s> <reason>"), empty where it has none.
  JudgeRestart(declare_parameter("crash_record", std::string()));
  StartWriter();

  robot_state_pub_ = create_publisher<mowbite_msgs::msg::RobotState>("bridge/robot_state", 10);
  actions_pub_ = create_publisher<mowbite_msgs::msg::ActionList>("bridge/actions", LatchedQos(50));
  sensor_info_pub_ = create_publisher<mowbite_msgs::msg::SensorSpec>("bridge/sensor_info", LatchedQos(100));
  sensor_value_pub_ = create_publisher<mowbite_msgs::msg::SensorValue>("bridge/sensor_value", 100);
  publish_pub_ = create_publisher<mowbite_msgs::msg::MqttPublish>("bridge/publish", 100);
  // Every drive command goes to mowbite_safety (S2), the only writer of hw/cmd_vel, with its source: teleop while
  // recording, the follower while driving (LogicCore decides), stops of the logic.
  drive_pub_ = create_publisher<mowbite_msgs::msg::DriveCommand>("safety/drive", 10);

  // Each change of the reasons of the emergency; the bridge writes its log line.
  reason_change_pub_ = create_publisher<mowbite_msgs::msg::ReasonChange>("bridge/reason_change", 50);
  logic_params_pub_ = create_publisher<std_msgs::msg::String>(
      "bridge/params", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
  // The dimensions of the mower for the planner and the localization, latched: whoever starts later gets the last.
  geometry_pub_ = create_publisher<std_msgs::msg::String>(
      "bridge/params", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
  gps_limits_pub_ =
      create_publisher<mowbite_msgs::msg::GpsLimits>("logic/gps_limits", rclcpp::QoS(1).reliable().transient_local());
  // Settings of other nodes (the NTRIP access) change only while this is true, like params.set.
  idle_pub_ = create_publisher<std_msgs::msg::Bool>("logic/idle", rclcpp::QoS(1).reliable().transient_local());
  // The hold of an update for nodes that refuse changes of data in it (map, NTRIP access): until in unix s, 0 none.
  hold_pub_ = create_publisher<std_msgs::msg::Int64>("logic/hold", LatchedQos(1));
  // For the schedule: true while mowing by itself waits for data.rollback.confirm.
  data_rollback_pub_ = create_publisher<std_msgs::msg::Bool>("logic/data_rollback", LatchedQos(1));
  // For setting_notices of system.info.
  notices_pub_ = create_publisher<std_msgs::msg::String>("logic/setting_notices", LatchedQos(1));
  PublishLogicParams();
  PublishGeometry();
  // Releases go through mowbite_safety, which keeps the emergency while the mower is tilted.
  emergency_client_ = create_client<mowbite_msgs::srv::SetEmergency>("safety/release_emergency");
  add_area_client_ = create_client<mowbite_msgs::srv::AddArea>("map/add_area");
  set_dock_client_ = create_client<mowbite_msgs::srv::SetDock>("map/set_dock");
  recorded_body_client_ = create_client<mowbite_msgs::srv::SetRecordedBody>("map/set_recorded_body");
  // The reference check on the docking station (G24); without an answer in dock_check_timeout s nothing starts.
  set_heading_client_ = create_client<mowbite_msgs::srv::SetHeading>("localization/set_heading");
  dock_check_timeout_s_ = declare_parameter("dock_check_timeout", 2.0);
  // Charging off before undocking; without an answer in charge_timeout s the mower stays on the station.
  charge_client_ = create_client<mowbite_msgs::srv::SetCharge>("hw/charge");
  charge_timeout_s_ = declare_parameter("charge_timeout", 2.0);

  // mowing.plan: asks the planner process for the paths of an area, answers through the bridge.
  plan_timeout_s_ = declare_parameter("plan_timeout", 30.0);
  area_plan_timeout_s_ = declare_parameter("area_plan_timeout", 30.0);
  plan_client_ = create_client<mowbite_planner_interfaces::srv::PlanCoverage>("mowbite_planner/plan_coverage");
  rpc_response_pub_ = create_publisher<mowbite_msgs::msg::RpcResponse>("bridge/rpc/response", 100);
  rpc_error_pub_ = create_publisher<mowbite_msgs::msg::RpcError>("bridge/rpc/error", 100);
  rpc_methods_pub_ = create_publisher<mowbite_msgs::msg::RpcMethods>("bridge/rpc/methods", LatchedQos(50));
  rpc_sub_ = create_subscription<mowbite_msgs::msg::RpcRequest>(
      "bridge/rpc/request", 100, [this](const mowbite_msgs::msg::RpcRequest& msg) { OnRpcRequest(msg); });
  map_sub_ = create_subscription<std_msgs::msg::String>(
      "map/json", LatchedQos(1), [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          planner_.SetMap(msg->data);
          core_.Call<&LogicCore::OnMowMap>(planner_.MowAreas(), planner_.MapProblem());
          core_.Call<&LogicCore::OnMapDock>(planner_.Dock());
          UpdateDrivableAreas();
        }
        Step();
      });
  // The calibration drive: the status of the program for calibration.check and .start, its commands while calibrating.
  calibration_client_ = rclcpp_action::create_client<Calibrate>(this, "calibration/run");
  calibration_status_sub_ = create_subscription<mowbite_msgs::msg::CalibrationStatus>(
      "calibration/status", 10,
      [this](const mowbite_msgs::msg::CalibrationStatus::ConstSharedPtr& msg) { OnCalibrationStatus(*msg); });
  calibration_result_sub_ = create_subscription<std_msgs::msg::String>(
      "calibration/result", LatchedQos(1), [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
        const json parsed = json::parse(msg->data, nullptr, false);
        std::lock_guard<std::mutex> lock(mutex_);
        calibration_result_ = parsed.is_object() ? parsed : json();
      });
  calibration_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "calibration/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) {
        bool active;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          active = core_.View().CalibrationActive();
        }
        if (active) SendDrive(mowbite_msgs::msg::DriveCommand::SOURCE_CALIBRATION, *msg);
      });
  // A step of the setup program that moves the wheels: SETUP while its setup/motion lasts, its commands meanwhile.
  setup_motion_sub_ = create_subscription<mowbite_msgs::msg::SetupMotion>(
      "setup/motion", 10, [this](const mowbite_msgs::msg::SetupMotion::ConstSharedPtr& msg) {
        Reason why;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          why = core_.Call<&LogicCore::OnSetupMotion>(msg->active, msg->step, MonotonicSeconds());
          if (msg->active) {
            setup_blade_percent_ = msg->blade_percent;
            setup_blade_height_mm_ = msg->blade_height_mm;
            setup_blade_lease_s_ = msg->blade_lease_s;
            core_.Call<&LogicCore::OnSetupBladeWithHold>(msg->step, static_cast<int>(msg->blade),
                                                         static_cast<double>(msg->blade_input_hold_s));
          }
          // An end of the step or an off of the blade at once; an on only from Step(), once the session is written.
          if (!core_.View().BladeWanted()) UpdateBladeLocked();
        }
        if (why.code != setup_refusal_ && !why.empty()) {
          RCLCPP_WARN(get_logger(), "Setup step %s refused: %s", msg->step.c_str(), why.message.c_str());
        }
        setup_refusal_ = why.code;
        Step();
      });
  setup_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "setup/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) {
        bool active;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          active = core_.View().SetupActive();
        }
        if (active) SendDrive(mowbite_msgs::msg::DriveCommand::SOURCE_SETUP, *msg);
      });
  PublishRpcMethods();

  hw_sub_ = create_subscription<mowbite_msgs::msg::HardwareStatus>(
      "hw/status", 10, [this](const mowbite_msgs::msg::HardwareStatus& msg) { OnHardwareStatus(msg); });
  safety_sub_ = create_subscription<mowbite_msgs::msg::SafetyStatus>(
      "safety/status", 10, [this](const mowbite_msgs::msg::SafetyStatus& msg) { OnSafetyStatus(msg); });
  pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
      "localization/pose", 10, [this](const mowbite_msgs::msg::RobotPose::ConstSharedPtr& msg) { OnPose(*msg); });
  // RTK fixed positions of the antenna for the course probe of undocking.
  gnss_sub_ = create_subscription<mowbite_msgs::msg::GnssFix>(
      "gps/absolute_pose", 10, [this](const mowbite_msgs::msg::GnssFix::ConstSharedPtr& msg) {
        if (msg->solution != mowbite_msgs::msg::GnssFix::RTK_FIXED) return;
        bool undocking;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          undocking = core_.View().Undocking();
          core_.Call<&LogicCore::OnGnssFix>(msg->x, msg->y);
        }
        if (undocking) Step();
      });
  // The sunset needs a safe wall clock and the datum in use.
  clock_sub_ = create_subscription<mowbite_msgs::msg::ClockStatus>(
      "time/clock", LatchedQos(1), [this](const mowbite_msgs::msg::ClockStatus::ConstSharedPtr& msg) {
        const double wall = rclcpp::Clock(RCL_SYSTEM_TIME).now().seconds();
        std::lock_guard<std::mutex> lock(mutex_);
        clock_ok_ = msg->ok;
        core_.Call<&LogicCore::OnClock>(msg->ok, msg->reason, wall - MonotonicSeconds());
      });
  datum_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "gps/datum", LatchedQos(1), [this](const sensor_msgs::msg::NavSatFix::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        core_.Call<&LogicCore::OnDatum>(msg->latitude, msg->longitude);
        const double height = std::isfinite(msg->altitude) ? msg->altitude : 0.0;
        const mowbite_gnss::Datum datum{msg->latitude, msg->longitude, height};
        if (mowbite_gnss::IsValid(datum)) frame_.emplace(datum);
      });
  jump_sub_ = create_subscription<mowbite_msgs::msg::PositionJump>(
      "localization/jump", 10, [this](const mowbite_msgs::msg::PositionJump::ConstSharedPtr& msg) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          core_.Call<&LogicCore::OnPositionJump>(msg->after.x, msg->after.y, msg->distance,
                                                 msg->reason == mowbite_msgs::msg::PositionJump::REASON_OUTLIERS);
        }
        Step();
      });
  // Only while recording areas, so that the journal does not take every measurement.
  wheel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "hw/wheel_odom", 10, [this](const geometry_msgs::msg::TwistStamped::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!core_.View().AreaRecording()) return;
        core_.Call<&LogicCore::OnWheelOdom>(msg->twist.linear.x, MonotonicSeconds());
      });
  map_status_sub_ = create_subscription<mowbite_msgs::msg::MapStatus>(
      "map/status", LatchedQos(1), [this](const mowbite_msgs::msg::MapStatus::ConstSharedPtr& msg) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          map_areas_ = msg->areas;
          core_.Call<&LogicCore::OnMapStatus>(ToDatum(msg->datum_state), msg->reason);
          Reason why;
          if (!msg->mowing_allowed) {
            const MapDatum datum = ToDatum(msg->datum_state);
            why = datum == MapDatum::kMatch ? FrameReason(msg->frame_open, msg->reason) : MapReason(datum, msg->reason);
          }
          planner_.SetMapStatus(msg->mowing_allowed, why);
          core_.Call<&LogicCore::OnMowMap>(planner_.MowAreas(), planner_.MapProblem());
          UpdateDrivableAreas();
        }
        Step();
      });
  action_sub_ = create_subscription<std_msgs::msg::String>(
      "bridge/action", 10, [this](const std_msgs::msg::String::ConstSharedPtr& msg) { OnAction(msg->data); });
  teleop_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "bridge/teleop", 10, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) { OnTeleop(*msg); });
  follower_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "follower/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) {
        bool active;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          // Only the goal of the running drive, once taken, may drive.
          active = core_.View().FollowerActive() && drive_.active && drive_.handle;
        }
        if (active) SendDrive(mowbite_msgs::msg::DriveCommand::SOURCE_FOLLOWER, *msg);
      });
  // Volatile and never latched: a restart replays no old press.
  button_sub_ = create_subscription<mowbite_msgs::msg::ButtonEvent>(
      "hw/button", rclcpp::QoS(10).reliable(), [this](const mowbite_msgs::msg::ButtonEvent& msg) { OnButton(msg); });
  // Taken with the next poll of the lock.
  lock_unwritten_sub_ = create_subscription<std_msgs::msg::Bool>(
      mowbite_hold::kLockUnwrittenTopic, LatchedQos(1), [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        lock_watch_->SetUnwritten(msg->data);
      });
  caps_sub_ = create_subscription<mowbite_msgs::msg::HardwareCapabilities>(
      "hw/capabilities", LatchedQos(1), [this](const mowbite_msgs::msg::HardwareCapabilities::ConstSharedPtr& msg) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          safety_date_ = msg->safety_measurement_date;
          charge_stop_ = msg->charge_stop;
          safety_told_.reset();
          lock_watch_->Poll();
          TellSafetyLocked();
          core_.Call<&LogicCore::OnBladeAllowed>(static_cast<bool>(msg->blade_allowed));
          blade_lease_max_s_ = msg->blade_lease_max_s;
          max_linear_ = msg->max_linear_speed;
          blade_height_control_ = msg->blade_height_control;
          blade_height_min_mm_ = msg->blade_height_min_mm;
          blade_height_max_mm_ = msg->blade_height_max_mm;
          rain_sensor_ = msg->rain_sensor;
          TellRainWithoutSensor();
          obstacle_mode_max_ = msg->obstacle_mode_max;
          ApplyObstacleModeLocked();
          obstacle_sensitivities_ = msg->obstacle_sensitivities;
          TellObstacleSensitivityLocked();
          const std::string watch = msg->obstacle_watch_sources.empty() ? "" : msg->obstacle_watch_sources.front();
          if (watch != core_.View().ObstacleWatch()) core_.Call<&LogicCore::SetObstacleWatch>(watch);
        }
        Step();
      });

  // Driving to a pose: the planner plans the way, the follower drives it. A ROS service only, not for the app yet.
  transit_max_outside_ = declare_parameter("transit_max_outside", 0.3);
  transit_client_ = create_client<PlanTransit>("mowbite_planner/plan_transit");
  ways_out_client_ = create_client<WaysOut>("follower/ways_out");
  cut_client_ = create_client<CutPlan>("mowbite_planner/cut_plan");
  follow_client_ = rclcpp_action::create_client<FollowPath>(this, "follow_path");
  drive_srv_ = create_service<mowbite_msgs::srv::DriveTo>(
      "logic/drive_to", [this](const std::shared_ptr<rmw_request_id_t>& header,
                               const std::shared_ptr<mowbite_msgs::srv::DriveTo::Request>& request) {
        OnDriveTo(header, *request);
      });
  stop_drive_srv_ = create_service<std_srvs::srv::Trigger>(
      "logic/stop_drive", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>&,
                                 const std::shared_ptr<std_srvs::srv::Trigger::Response>& response) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          // Leaving the station for a drive is part of the drive.
          const bool undocking = core_.View().UndockingForDrive();
          response->success = undocking || (core_.View().Driving() && drive_.purpose == Purpose::kDriveTo);
          response->message = response->success ? "stopping" : "not driving";
          if (undocking) {
            core_.Call<&LogicCore::AbortUndocking>(Reason("STOPPED", "Stopped by logic/stop_drive"));
          } else if (response->success) {
            CancelDrive(Reason("STOPPED", "Stopped by logic/stop_drive"));
          }
        }
        Step();
      });

  for (const auto& sensor : core_.View().Sensors()) {
    mowbite_msgs::msg::SensorSpec spec;
    spec.id = sensor.id;
    spec.name = sensor.name;
    spec.kind = sensor.text ? mowbite_msgs::msg::SensorSpec::KIND_TEXT : mowbite_msgs::msg::SensorSpec::KIND_NUMBER;
    spec.meaning = static_cast<uint8_t>(sensor.meaning);
    spec.unit = sensor.unit;
    spec.min = sensor.min;
    spec.max = sensor.max;
    spec.critical_low = sensor.critical_low;
    spec.critical_high = sensor.critical_high;
    sensor_info_pub_->publish(spec);
  }

  state_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { OnStateTimer(); });
  sensor_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { PublishReadings(); });
  // At most twice a second: a long outline is a large message. Retained, so a late app sees the lines too.
  overlay_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {
    PublishOverlay();
    PublishKeepOut();
  });
  plan_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
    ExpirePlans();
    Step();
  });
  blade_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { UpdateBlade(); });
  SetUpRuns();
  SetUpDocking();
  SetUpObstacles();
  // What the core has for the node waits for the first callback; the actions go out at once.
  PublishActions();
  PublishIdleIfChanged();
  PublishHoldIfChanged();
  PublishDataRollbackIfChanged();
  SaveDriveOnLockIfChanged();
  SaveDockingHistoryIfChanged();
  SaveDockLearnerIfChanged();
  SaveNewDefaultsIfChanged();
  SetUpAlarm();
  watch_ = mowbite_watch::Attach(*this);
}

// Its own stop: what is queued first, then a clean session, so the next start finds it clean.
LogicNode::~LogicNode() {
  writer_.reset();
  WriteSession(true);
}

void LogicNode::OnHardwareStatus(const mowbite_msgs::msg::HardwareStatus& msg) {
  HardwareSnapshot hw;
  hw.telemetry_ok = msg.telemetry_ok;
  hw.emergency = msg.emergency;
  hw.emergency_reason = static_cast<int>(msg.emergency_reason);
  hw.rain = msg.rain;
  hw.dock_contact = msg.dock_contact;
  hw.dock_contact_raw = msg.dock_contact_raw;
  hw.hold = msg.hold;
  hw.blade_may_turn = mowbite_msgs::BladeMayTurn(msg);
  hw.battery_ok = msg.battery_source != mowbite_msgs::msg::HardwareStatus::BATTERY_SOURCE_NONE;
  hw.battery_voltage = msg.battery_voltage;
  hw.battery_current = msg.battery_current;
  hw.battery_percentage = msg.battery_percentage;
  hw.battery_temperature = msg.battery_temperature;
  hw.blade = ToMotor(msg.blade_motor);
  hw.left = ToMotor(msg.left_motor);
  hw.right = ToMotor(msg.right_motor);
  hw.time_s = MonotonicSeconds();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.Call<&LogicCore::OnHardwareStatus>(hw);
    last_hw_ = hw.time_s;
    hw_late_ = false;
    blade_reported_on_ = msg.blade_on;
    latch_count_ = msg.latch_count;
  }
  Step();
}

void LogicNode::OnSafetyStatus(const mowbite_msgs::msg::SafetyStatus& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (rest_stops_.Another(msg.rest_stops)) core_.Call<&LogicCore::OnRestStop>();
}

void LogicNode::OnPose(const mowbite_msgs::msg::RobotPose& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  core_.Call<&LogicCore::OnPose>(ToPose(msg));
  last_pose_ = MonotonicSeconds();
  alarm_fix_ = AlarmFix{msg.x, msg.y, msg.position_accuracy, *last_pose_};
  pose_late_ = false;
}

// What only the node knows against a start, for the core to weigh after its own reasons. Called with the mutex held.
Reason LogicNode::NodeProblemLocked(const std::string& command) const {
  Reason why;
  if (command == "mowing.start") {
    if (!plan_client_->service_is_ready() || !transit_client_->service_is_ready()) why = PlannerMissing();
    if (!follow_client_->action_server_is_ready()) why = FollowerMissing();
    // The node still ends a leg of the last job.
    if (drive_.active || job_plan_.active || job_cut_.active) {
      why = Reason("STILL_STOPPING", "The last job is still stopping, try again in a moment");
    }
  }
  if (command == "docking.test") why = DockTestProblemLocked();
  if (command == "docking.start") {
    if (!transit_client_->service_is_ready()) why = PlannerMissing();
    if (why.empty() && !follow_client_->action_server_is_ready()) why = FollowerMissing();
    if (why.empty() && (drive_.active || job_plan_.active || job_cut_.active)) {
      why = Reason("STILL_STOPPING", "The last drive is still stopping, try again in a moment");
    }
  }
  return why;
}

// One way for both: an action runs the command it stands for, like its RPC without client and without an answer.
void LogicNode::OnAction(const std::string& action_id) {
  json params;
  const mowbite_api::Command* command = mowbite_api::CommandOfAction(action_id, &params);
  if (!command) {
    ActionResult result;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      result = core_.Call<&LogicCore::OnAction>(action_id);
    }
    if (result == ActionResult::kRejected) RCLCPP_WARN(get_logger(), "Action %s not possible", action_id.c_str());
    Step();
    return;
  }
  CommandOutcome outcome;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    outcome = core_.Call<&LogicCore::Command>(command->name, params, NodeProblemLocked(command->name));
  }
  if (outcome.release) {
    RCLCPP_INFO(get_logger(), "Action %s", action_id.c_str());
    ReleaseEmergency();
  } else if (outcome.accepted) {
    RCLCPP_INFO(get_logger(), "Action %s", action_id.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "Action %s refused: %s (%s)", action_id.c_str(), outcome.why.code.c_str(),
                outcome.why.message.c_str());
  }
  Step();
}

// A command of the catalog over RPC: -32602 for params that do not fit, the answer, or -32600 with the refusal;
// emergency.reset answers once the safety node did.
void LogicNode::OnCommandRpc(const mowbite_msgs::msg::RpcRequest& request, const mowbite_api::Command& command) {
  using mowbite_msgs::msg::RpcError;
  const json params = request.params.empty() ? json::object() : json::parse(request.params, nullptr, false);
  if (params.is_discarded()) {
    PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS, "The parameters are not valid JSON");
    return;
  }
  CommandOutcome outcome;
  // From away STOP pressed meanwhile wins: the driver refuses the release.
  uint32_t latch_count = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const Reason problem = NodeProblemLocked(command.name);
    outcome = request.remote ? core_.Call<&LogicCore::RemoteCommand>(command.name, params, problem)
                             : core_.Call<&LogicCore::Command>(command.name, params, problem);
    if (request.remote) latch_count = latch_count_;
    AddManualLimits(command.name, &outcome);
  }
  const std::string client = outcome.invalid.empty() && params.is_object() ? params.value("client", "") : "";
  if (!outcome.invalid.empty()) {
    RCLCPP_WARN(get_logger(), "%s: %s", command.name.c_str(), outcome.invalid.c_str());
    PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS, outcome.invalid,
                    json{{"field", outcome.invalid_field}}.dump());
  } else if (outcome.release) {
    RCLCPP_INFO(get_logger(), "%s%s", command.name.c_str(), ClientSuffix(client).c_str());
    ReleaseEmergency(request.id, latch_count);
  } else {
    PublishOutcome(request.id, command.name, client, outcome);
  }
  Step();
}

// The answer to a command that was taken or refused: its result, or -32600 with the data of the refusal.
void LogicNode::PublishOutcome(const std::string& id, const std::string& name, const std::string& client,
                               const CommandOutcome& outcome) {
  const std::string by = ClientSuffix(client);
  if (outcome.accepted) {
    // The sign of life of manual mowing comes every 0.5 s: not in the log.
    if (name != "manual_mowing.alive") {
      RCLCPP_INFO(get_logger(), "%s%s: %s", name.c_str(), by.c_str(), outcome.result.dump().c_str());
    }
    mowbite_msgs::msg::RpcResponse msg;
    msg.result = outcome.result.dump(-1, ' ', false, json::error_handler_t::replace);
    msg.id = id;
    rpc_response_pub_->publish(msg);
    return;
  }
  RCLCPP_WARN(get_logger(), "%s%s refused: %s (%s)", name.c_str(), by.c_str(), outcome.why.code.c_str(),
              outcome.why.message.c_str());
  PublishRpcError(id, mowbite_msgs::msg::RpcError::ERROR_INVALID_REQUEST, outcome.why.message,
                  outcome.data.dump(-1, ' ', false, json::error_handler_t::replace));
}

// The params of a method of the catalog, checked against it; false after the -32602 with the field at fault.
bool LogicNode::ReadMethodParams(const mowbite_msgs::msg::RpcRequest& request, json* params) {
  *params = request.params.empty() ? json::object() : json::parse(request.params, nullptr, false);
  std::string field;
  const std::string invalid =
      params->is_discarded() ? "The parameters are not valid JSON"
                             : mowbite_api::CheckParams(*mowbite_api::FindMethod(request.method), *params, &field);
  if (invalid.empty()) return true;
  PublishRpcError(request.id, mowbite_msgs::msg::RpcError::ERROR_INVALID_PARAMS, invalid,
                  json{{"field", field}}.dump());
  return false;
}

// Answers every emergency.reset waiting for the safety node: released, or the refusal and the id of its event.
// Called with the mutex held.
void LogicNode::AnswerReleaseLocked(bool released, const Reason& why, const std::string& event_id) {
  for (const auto& id : release_rpc_ids_) {
    if (released) {
      mowbite_msgs::msg::RpcResponse msg;
      msg.result = core_.View().CommandAnswer(json{{"released", true}}).dump();
      msg.id = id;
      rpc_response_pub_->publish(msg);
    } else {
      PublishRpcError(id, mowbite_msgs::msg::RpcError::ERROR_INVALID_REQUEST, why.message,
                      core_.View()
                          .RefusalData("EMERGENCY_RESET_REFUSED", why, event_id)
                          .dump(-1, ' ', false, json::error_handler_t::replace));
    }
  }
  release_rpc_ids_.clear();
}

// The RPCs waiting get the outcome once the core has one: the end of the emergency, or its refusal with the same event
// (STILL_ACTIVE kReleaseSourceS after the answer of the safety node). Called with the mutex held.
void LogicNode::AnswerReleaseOutcomeLocked() {
  const ReleaseOutcome& outcome = core_.View().LastReleaseOutcome();
  if (release_rpc_ids_.empty() || outcome.seq == release_seq_) return;
  AnswerReleaseLocked(outcome.released, outcome.why, outcome.event_id);
}

// Called with the mutex held: refused here, the event and the answers to the RPCs waiting for it.
void LogicNode::RefuseReleaseLocked(const Reason& why) {
  const std::string event_id = core_.Call<&LogicCore::RefuseReset>(why);
  AnswerReleaseLocked(false, why, event_id);
}

// STOP let go after the gesture of the driver releases like emergency.reset, with its latch_count; held and canceled
// only show on the lights. Any other button runs the command it stands for like one from the app.
void LogicNode::OnButton(const mowbite_msgs::msg::ButtonEvent& msg) {
  if (msg.button != ButtonEvent::BUTTON_STOP) {
    OnMowerButton(static_cast<Button>(msg.button), static_cast<Press>(msg.press));
    return;
  }
  if (msg.press != ButtonEvent::PRESS_LONG) return;
  bool emergency;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    emergency = core_.Call<&LogicCore::OnStopRelease>();
  }
  if (!emergency) {
    RCLCPP_INFO(get_logger(), "STOP let go after holding it, but there is no emergency to release");
    return;
  }
  RCLCPP_INFO(get_logger(), "STOP at the mower: releasing the emergency");
  ReleaseEmergency("", msg.latch_count, "STOP at the mower");
  Step();
}

void LogicNode::OnMowerButton(Button button, Press press) {
  std::string name;
  CommandOutcome outcome;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    name = core_.View().ButtonCommand(button, press);
    core_.Call<&LogicCore::OnTouched>();
    if (name.empty()) return;
    outcome = core_.Call<&LogicCore::Command>(name, json{{"client", kButtonClient}}, NodeProblemLocked(name));
  }
  if (outcome.accepted) {
    RCLCPP_INFO(get_logger(), "Button %d press %d: %s", static_cast<int>(button), static_cast<int>(press),
                name.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "Button %d press %d: %s refused: %s (%s)", static_cast<int>(button),
                static_cast<int>(press), name.c_str(), outcome.why.code.c_str(), outcome.why.message.c_str());
  }
  Step();
}

// S2 answers once the driver answered; the RPCs waiting (rpc_id: the one of emergency.reset, empty for the action and
// STOP) get the outcome after that, a refusal goes to the app as EMERGENCY_RESET_REFUSED as well. latch_count of a STOP
// gesture lets the driver refuse when another reason latched since, 0 releases without that check.
void LogicNode::ReleaseEmergency(const std::string& rpc_id, uint32_t latch_count, const std::string& reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!rpc_id.empty()) {
    if (release_rpc_ids_.empty()) release_seq_ = core_.View().LastReleaseOutcome().seq;
    release_rpc_ids_.push_back(rpc_id);
  }
  // Without S2 nothing is released, and the restart hold stays.
  if (!emergency_client_->service_is_ready()) {
    RCLCPP_ERROR(get_logger(), "safety/release_emergency is not available, emergency stays");
    RefuseReleaseLocked(Reason("SAFETY_MISSING", "safety/release_emergency is not available"));
    return;
  }
  // The user looked at the mower: the restart hold goes first, the file before the flag, so S2 does not latch it
  // again; the release of S2 and the driver follows as for any emergency.
  if (core_.View().RestartHeld()) {
    std::string error;
    // A write of the hold still on its way lands before the removal.
    hold_text_.clear();
    const bool landed = !writer_ || writer_->WaitFor(restart_hold_path_, std::chrono::milliseconds(kWriterStuckMs)) !=
                                        Wait::kTimeout;
    if (!landed) error = "the last write of the hold has not ended within " + std::to_string(kWriterStuckMs) + " ms";
    if (!landed || !mowbite_hold::RemoveRecordFile(restart_hold_path_, &error)) {
      RCLCPP_ERROR(get_logger(), "Restart hold stays: %s", error.c_str());
      RefuseReleaseLocked(Reason("RESTART_HOLD_STAYS", "The restart hold stays: " + error));
      return;
    }
    core_.Call<&LogicCore::SetRestartHold>(false);
    RCLCPP_INFO(get_logger(), "Restart hold released by emergency.reset");
  }
  auto request = std::make_shared<mowbite_msgs::srv::SetEmergency::Request>();
  request->latch = false;
  request->reason = reason;
  request->latch_count = latch_count;
  // A second reset while one is pending replaces it; only the newest answer counts, for all that wait.
  if (release_sent_) emergency_client_->remove_pending_request(release_request_id_);
  release_sent_ = MonotonicSeconds();
  release_request_id_ =
      emergency_client_
          ->async_send_request(request,
                               [this](rclcpp::Client<mowbite_msgs::srv::SetEmergency>::SharedFuture future) {
                                 const auto& response = future.get();
                                 {
                                   std::lock_guard<std::mutex> lock(mutex_);
                                   release_sent_.reset();
                                   if (response->success) {
                                     core_.Call<&LogicCore::OnReleaseAnswered>(MonotonicSeconds());
                                   } else {
                                     RCLCPP_WARN(get_logger(), "Emergency stays (%s): %s", response->code.c_str(),
                                                 response->message.c_str());
                                     RefuseReleaseLocked(ResetRefusal(response->code, response->message,
                                                                      response->value, response->limit));
                                   }
                                 }
                                 Step();
                               })
          .request_id;
  RCLCPP_INFO(get_logger(), "Emergency release requested");
}

void LogicNode::SendDrive(uint8_t source, const geometry_msgs::msg::Twist& twist) {
  mowbite_msgs::msg::DriveCommand msg;
  msg.source = source;
  msg.twist = twist;
  drive_pub_->publish(msg);
}

// A zero command at once instead of waiting for the cmd_vel watchdog of the driver.
void LogicNode::SendStop() {
  SendDrive(mowbite_msgs::msg::DriveCommand::SOURCE_STOP, geometry_msgs::msg::Twist());
}

void LogicNode::OnDriveTo(const std::shared_ptr<rmw_request_id_t>& header,
                          const mowbite_msgs::srv::DriveTo::Request& request) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<Ring> drivable;
    std::vector<Ring> obstacles;
    // What the core checks first (busy, emergency, position), then what only the node knows.
    Reason why = core_.View().DriveProblem();
    if (why.empty()) why = planner_.TransitAreas(&drivable, &obstacles);
    if (why.empty() && !transit_client_->service_is_ready()) why = PlannerMissing();
    if (why.empty() && !follow_client_->action_server_is_ready()) why = FollowerMissing();
    // The follower may still be letting go of the last path (right after docking): a new one would be refused.
    if (why.empty() && (drive_.active || job_plan_.active || job_cut_.active)) {
      why = Reason("STILL_STOPPING", "The last drive is still stopping, try again in a moment");
    }
    const bool from_dock = why.empty() && core_.View().DockContact();
    if (!why.empty()) {
      core_.Call<&LogicCore::RefuseDrive>(why);
    } else if (from_dock) {
      // From the docking station the reference check and undocking come first; the request is answered once the
      // drive is on its way after them, or with why not.
      core_.Call<&LogicCore::CheckDockBeforeDrive>(request.x, request.y);
      dock_drive_ = DockDrive{header, request};
      RCLCPP_INFO(get_logger(), "Drive to (%.2f, %.2f) from the docking station: checking the position first",
                  request.x, request.y);
    } else {
      why = core_.Call<&LogicCore::StartDrive>(request.x, request.y);
    }
    if (!why.empty()) {
      RCLCPP_WARN(get_logger(), "Drive refused: %s (%s)", why.code.c_str(), why.message.c_str());
      RespondDrive(header, false, why.message);
    } else if (!from_dock) {
      PlanDrive(request, header);
    }
  }
  Step();
}

// Plans the way of the drive the core has started (state DRIVING). Called with the mutex held.
void LogicNode::PlanDrive(const mowbite_msgs::srv::DriveTo::Request& request,
                          const std::shared_ptr<rmw_request_id_t>& header) {
  WayGoal goal{request.x, request.y, request.heading};
  goal.use_heading = request.use_heading;
  const Reason why = PlanWay(Purpose::kDriveTo, goal);
  if (!why.empty()) {
    RCLCPP_WARN(get_logger(), "Drive ended: %s (%s)", why.code.c_str(), why.message.c_str());
    RespondDrive(header, false, why.message);
    core_.Call<&LogicCore::OnDriveEnded>(false, why);
    return;
  }
  drive_.header = header;
  RCLCPP_INFO(get_logger(), "Drive to (%.2f, %.2f): planning the way", request.x, request.y);
}

Ring LogicNode::StationRing(double clearance) const {
  const std::optional<DockPose> dock = planner_.Dock();
  if (!dock) return {};
  Ring footprint;
  for (const auto& p : geometry_.DockFootprint()) footprint.push_back({p[0], p[1]});
  const double contact_x = geometry_.Value("dock_contact_x");
  return StationKeepOut(*dock, contact_x < 0, footprint, contact_x, clearance);
}

// What a way keeps out of besides the areas of the map, for the planner (temporary obstacles) and for the follower of
// the current drive: the circles around objects and the docking station. Called with the mutex held.
void LogicNode::AddKeepOuts(PlanTransit::Request* plan) {
  drive_.station = StationRing();
  KeepOutOf(core_.View().Circles(), drive_.station, plan);
  // The follower stops where base_link enters the inner circles: lanes pass them closer than a way around.
  // It turns nowhere on the spot with the body in the ring of the station.
  const auto keep_out = KeepOutPolygons(drive_.station);
  drive_.obstacles.insert(drive_.obstacles.end(), keep_out.begin(), keep_out.end());
}

void LogicNode::MowsOnTheWay(PlanTransit::Request* plan) const {
  plan->blade_on = true;
  for (const auto& ring : planner_.AreasOfBlade().nav) plan->blade_off_areas.push_back(ToPolygon(ring));
}

void LogicNode::KeepOutOf(const std::vector<AvoidCircle>& circles, const Ring& station, PlanTransit::Request* plan) {
  // G46: stopped right ahead of an object the way may turn away keeping the body out of the inner circles.
  for (const auto& circle : circles) {
    plan->temporary_obstacles.push_back(ToPolygon(KeepOutRing(circle)));
    plan->temporary_passing.push_back(ToPolygon(KeepOutRing(circle, true)));
  }
  // G67: the areas around the docking station are drivable and the planner knows nothing of it. No way may touch the
  // station and none passes it closer, so the same ring goes into both lists.
  if (station.empty()) return;
  const auto ring = ToPolygon(station);
  plan->temporary_obstacles.insert(plan->temporary_obstacles.begin(), ring);
  if (!plan->temporary_passing.empty()) plan->temporary_passing.insert(plan->temporary_passing.begin(), ring);
}

std::string LogicNode::StationProblem(const PlanTransit::Response& response, const Ring& station,
                                      double start_heading) const {
  if (station.empty()) return "";
  Ring body;
  for (const auto& p : geometry_.BodyOutline()) body.push_back({p[0], p[1]});
  std::vector<DockPose> way;
  for (const auto& pose : response.path.poses) {
    way.push_back({pose.pose.position.x, pose.pose.position.y, Yaw(pose.pose.orientation)});
  }
  return StationOnWay(station, body, start_heading, way);
}

// The drivable areas of the map for the core, which lets undocking end and docking begin only in one of them. Called
// with the mutex held.
void LogicNode::UpdateDrivableAreas() {
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  TransitRules rules;
  rules.inactive = false;
  const Reason problem = planner_.TransitAreas(&drivable, &obstacles, "", nullptr, rules);
  core_.Call<&LogicCore::OnInactiveAreas>(problem.empty() ? planner_.InactiveAreas() : std::vector<Ring>());
  if (!problem.empty()) {
    drivable.clear();
    obstacles.clear();
  } else if (Ring station = StationRing(0.0); !station.empty()) {
    // G67: the ways the core checks itself keep their own clearances to it (the straight way to the point in front
    // of the station, the drive that finds the heading).
    obstacles.push_back(std::move(station));
  }
  BladeAreas blade = problem.empty() ? planner_.AreasOfBlade() : BladeAreas();
  core_.Call<&LogicCore::OnBladeAreas>(std::move(blade.mow), std::move(blade.nav), std::move(blade.unmowed));
  core_.Call<&LogicCore::OnDrivableAreas>(std::move(drivable), std::move(obstacles), problem);
}

// Hands a path to the follower for the current drive. Called with the mutex held.
void LogicNode::SendFollow(const FollowPath::Goal& goal, const std::string& what) {
  const uint64_t seq = drive_.seq;
  typename rclcpp_action::Client<FollowPath>::SendGoalOptions options;
  options.goal_response_callback = [this, seq, what](const FollowHandle::SharedPtr& handle) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (seq != drive_.seq) {
        // Taken after its drive ended: it must not keep driving beside the next one.
        if (handle) CancelGoal(handle);
        return;
      }
      if (!handle && drive_.before) {
        KeepBeforeLocked();
      } else if (!handle) {
        EndDrive(false, Reason("FOLLOWER_REFUSED", "The follower did not take the path"),
                 FollowPath::Result::REASON_INVALID, 0);
      } else {
        drive_.handle = handle;
        if (drive_.before && !drive_.before->ended) drive_.replaced = drive_.before->seq;
        drive_.before.reset();
        drive_.follower_sign = MonotonicSeconds();
        RCLCPP_INFO(get_logger(), "%s: %s", PurposeName(drive_.purpose), what.c_str());
        RespondDrive(drive_.header, true, what);
        drive_.header.reset();
        // An emergency or a pause while the goal was on its way.
        if (drive_.cancel_pending) follow_client_->async_cancel_goal(handle);
      }
    }
    Step();
  };
  options.feedback_callback = [this, seq](const FollowHandle::SharedPtr&,
                                          const std::shared_ptr<const FollowPath::Feedback>& feedback) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (seq != drive_.seq) return;
    drive_.follower_sign = MonotonicSeconds();
    drive_.follower_index = feedback->index;
    if (feedback->back != core_.View().TurningBack()) core_.Call<&LogicCore::OnTurnBack>(feedback->back);
    // G22: nor does the blade run on where the mower stands for a fix longer than without the follower.
    const bool waits = feedback->fix_wait > follower_timeout_s_;
    if (waits != core_.View().TurnWaits()) core_.Call<&LogicCore::OnTurnWaits>(waits);
    if (!core_.View().BladeWanted()) UpdateBladeLocked();
    if (drive_.purpose != Purpose::kMow) return;
    TellAroundLocked(feedback->index);
    core_.Call<&LogicCore::OnJobProgress>(drive_.PathIndex(feedback->index));
  };
  options.result_callback = [this, seq](const FollowHandle::WrappedResult& wrapped) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto& result = wrapped.result;
      if (drive_.before && seq == drive_.before->seq) {
        // Done or canceled, the one sent goes on from there. What else ended it counts: the one sent is not driven.
        if (!result || result->reason == FollowPath::Result::REASON_DONE ||
            result->reason == FollowPath::Result::REASON_CANCELED) {
          drive_.before->ended = true;
          return;
        }
        const std::optional<Reason> cancel = drive_.cancel_reason;
        const std::shared_ptr<Drive> before = drive_.before;
        drive_ = *before;
        if (cancel) drive_.cancel_reason = cancel;
      }
      const bool replaced = drive_.replaced == seq;
      if (replaced) {
        drive_.replaced.reset();
        if (!result || result->reason == FollowPath::Result::REASON_DONE ||
            result->reason == FollowPath::Result::REASON_CANCELED) {
          return;
        }
        // It failed before the one sent took its place: that one fails with it, wherever it began.
        CancelGoal(drive_.handle);
      }
      if (!replaced && seq != drive_.seq) return;
      uint8_t reason = result ? result->reason : FollowPath::Result::REASON_CANCELED;
      uint32_t index = result && !replaced ? result->index : drive_.follower_index;
      std::string message = result ? result->message : "No result from the follower";
      // A goal the follower dropped without ending it (gone, or another goal took its place) comes back canceled
      // with an empty result: never a path done.
      if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED && reason == FollowPath::Result::REASON_DONE) {
        reason = FollowPath::Result::REASON_CANCELED;
        index = drive_.follower_index;
        message = "no result from the follower";
      }
      // One that took the place of another and cannot be followed from there: the job goes on from the stand.
      if (reason == FollowPath::Result::REASON_INVALID && !replaced && drive_.on && index <= *drive_.on) {
        RCLCPP_WARN(get_logger(), "Mow path not taken over: %s", message.c_str());
        if (!drive_.cancel_reason) drive_.cancel_reason = KeepsPath();
        reason = FollowPath::Result::REASON_CANCELED;
        index = drive_.follower_index;
      }
      // Stopped from here: the cause, not the cancel of the follower nor its own stop for the same emergency.
      Reason why = FollowerEndReason(FollowerCode(reason), message, drive_.cancel_reason);
      if (result) AddWaysOut(&why, result->escape, result->escape_curve);
      if (reason == FollowPath::Result::REASON_CANCELED && !drive_.cancel_reason) {
        // A cancel the logic did not ask for (G22): the path stops for the user, as when the follower does not answer.
        why = Reason("FOLLOWER_MISSING", "The follower dropped the path (" + message + ")");
        reason = FollowPath::Result::REASON_TIMEOUT;
      }
      EndDrive(reason == FollowPath::Result::REASON_DONE, why, reason, index);
    }
    Step();
  };
  drive_.follower_sign = MonotonicSeconds();
  drive_.follower_index = goal.start_index;
  FollowPath::Goal sent = Gated(goal);
  // In the map the follower checks its turns on the spot against the body, but not at corners of the path.
  if (sent.frame == FollowPath::Goal::FRAME_MAP) {
    Ring body;
    for (const auto& p : geometry_.BodyOutline()) body.push_back({p[0], p[1]});
    sent.body = ToPolygon(body);
  }
  follow_client_->async_send_goal(sent, options);
}

// G22: a follower that stops answering ends its path here, without waiting for its result, so that the logic does
// not keep the blade turning on the spot. True when it ended one. Called with the mutex held.
bool LogicNode::CheckFollowerLocked() {
  if (!drive_.active || drive_.planning || drive_.follower_sign <= 0) return false;
  const double quiet = MonotonicSeconds() - drive_.follower_sign;
  if (quiet <= follower_timeout_s_) return false;
  char text[96];
  std::snprintf(text, sizeof(text), "No answer from the follower for %.1f s", quiet);
  // Stopped from here already: the cause stays, the follower only never confirmed it.
  const bool canceled = drive_.cancel_reason.has_value();
  Reason why = Reason("FOLLOWER_MISSING", text).With("seconds", quiet).With("limit", follower_timeout_s_);
  if (canceled) why = Reason(*drive_.cancel_reason).WithMessage(drive_.cancel_reason->message + " (" + text + ")");
  if (drive_.handle) CancelGoal(drive_.handle);
  // A path that was to take the place of another one and got no answer: the one before must not go on either.
  if (drive_.before) CancelGoal(drive_.before->handle);
  EndDrive(false, why, canceled ? FollowPath::Result::REASON_CANCELED : FollowPath::Result::REASON_TIMEOUT,
           drive_.follower_index);
  return true;
}

// G22: the mower stands while its way is asked for or handed over; after follower_timeout the blade stops for it.
// Called with the mutex held.
void LogicNode::CheckWayLocked() {
  if (!drive_.active || drive_.asked <= 0 || drive_.handle) return;
  if (MonotonicSeconds() - drive_.asked <= follower_timeout_s_) return;
  drive_.asked = 0;
  core_.Call<&LogicCore::OnWayLate>();
}

void LogicNode::CancelGoal(const FollowHandle::SharedPtr& handle) {
  try {
    follow_client_->async_cancel_goal(handle);
  } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {  // NOLINT(bugprone-empty-catch)
    // The client has dropped the goal already; there is nothing left to cancel.
  }
}

// Stops the drive: cancels the follower, or drops the way still being planned. Called with the mutex held.
void LogicNode::CancelDrive(const Reason& why) {
  if (!drive_.active) return;
  drive_.cancel_reason = why;
  if (drive_.planning) {
    transit_client_->remove_pending_request(drive_.request_id);
    drive_.planning = false;
    EndDrive(false, why, FollowPath::Result::REASON_CANCELED, 0);
  } else if (drive_.refused) {
    ways_out_client_->remove_pending_request(drive_.request_id);
    EndDrive(false, why, FollowPath::Result::REASON_CANCELED, 0);
  } else if (drive_.handle) {
    follow_client_->async_cancel_goal(drive_.handle);
  } else {
    drive_.cancel_pending = true;
    // Until the follower has this path it drives the one before.
    if (drive_.before) CancelGoal(drive_.before->handle);
  }
}

Reason LogicNode::KeepsPath() {
  return Reason("FOLLOWER_REFUSED", "The follower did not take the path that goes on from this one");
}

// The follower did not take the path that was to replace the one before: that one ends too, so that the job goes on
// from the stand. Called with the mutex held.
void LogicNode::KeepBeforeLocked() {
  const Reason why = drive_.cancel_reason.value_or(KeepsPath());
  const std::shared_ptr<Drive> before = drive_.before;
  drive_ = *before;
  drive_.cancel_reason = why;
  drive_.follower_sign = MonotonicSeconds();
  if (drive_.ended) {
    EndDrive(false, why, FollowPath::Result::REASON_CANCELED, drive_.follower_index);
  } else {
    CancelGoal(drive_.handle);
  }
}

// Ends the drive, the approach or the path of the job; index is the pose of the follower's path it got to. Called
// with the mutex held.
void LogicNode::EndDrive(bool arrived, const Reason& ended_why, uint8_t reason, uint32_t index) {
  Reason why = ended_why;
  if (arrived && drive_.onward) {
    // Beside the inactive area: from here the way asked for, unless the logic stopped the drive meanwhile.
    const Drive left = drive_;
    drive_ = Drive();
    SendStop();
    why = left.cancel_reason ? *left.cancel_reason : PlanWay(left.purpose, *left.onward);
    if (why.empty()) return;
    drive_ = left;
    arrived = false;
    reason = left.cancel_reason ? FollowPath::Result::REASON_CANCELED : FollowPath::Result::REASON_INVALID;
  }
  if (drive_.header) RespondDrive(drive_.header, false, why.message);
  const char* name = PurposeName(drive_.purpose);
  if (arrived) {
    RCLCPP_INFO(get_logger(), "%s: done", name);
  } else if (drive_.cancel_reason) {
    // Stopped by the logic itself, which logged its cause where it decided.
    RCLCPP_INFO(get_logger(), "%s ended: %s (%s)", name, why.code.c_str(), why.message.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "%s ended: %s (%s)", name, why.code.c_str(), why.message.c_str());
  }
  if (drive_.purpose == Purpose::kMow) TellAroundLocked(index);
  const Drive ended = drive_;
  drive_ = Drive();
  // The last zero of the follower may come after its result, when the core no longer passes it on.
  SendStop();
  if (ended.purpose == Purpose::kDriveTo) {
    core_.Call<&LogicCore::OnDriveEnded>(arrived, why);
    return;
  }
  if (ended.purpose == Purpose::kUndock) {
    core_.Call<&LogicCore::OnUndockEnded>(ToLegEnd(reason), why);
    return;
  }
  if (ended.purpose == Purpose::kDock) {
    core_.Call<&LogicCore::OnDockingLegEnded>(ToLegEnd(reason), why);
    return;
  }
  // In a job the way to the start of a path failed, or the follower did not take a path of the plan; a planner
  // that gave no answer goes to the core as it is.
  Reason leg = why;
  // One kept in place of the path that was to go on from it was canceled (KeepsPath).
  const bool refused = why.code == "FOLLOWER_REFUSED" && reason != FollowPath::Result::REASON_CANCELED;
  const bool way = why.code == "TRANSIT_FAILED" || refused;
  if (way) leg.code = ended.purpose == Purpose::kApproach ? "APPROACH_FAILED" : "INVALID";
  // Only an approach asks the planner: its "no way from here" lets the core drive on along a skipped path.
  core_.Call<&LogicCore::OnLegEnded>(ended.no_way ? LegEnd::kNoWay : ToLegEnd(reason), ended.PathIndex(index), leg);
}

const char* LogicNode::PurposeName(int purpose) {
  static constexpr const char* kNames[] = {"Drive",   "Approach",    "Mow path",   "Undocking",
                                           "Docking", "Backing out", "Getting free"};
  return purpose > 0 && purpose <= kEscape ? kNames[purpose] : kNames[0];
}

// The next step of the job, when nothing is on its way for it. A plan asked for by a job that ended is dropped:
// nothing waits for its answer, not the way home either. Called with the mutex held.
void LogicNode::PumpJob() {
  if (job_plan_.active && !core_.View().Mowing()) {
    plan_client_->remove_pending_request(job_plan_.request_id);
    job_plan_ = JobPlan();
  }
  if (job_cut_.active && !core_.View().Mowing()) {
    cut_client_->remove_pending_request(job_cut_.request_id);
    job_cut_ = JobCut();
  }
  if (ahead_ask_.active && !core_.View().Mowing()) {
    transit_client_->remove_pending_request(ahead_ask_.request_id);
    ahead_ask_ = AheadAsk();
  }
  PumpAhead();
  if (drive_.active || job_plan_.active || !core_.View().Mowing()) return;
  // One asked for while the mower drove does not hold it up.
  if (job_cut_.active && core_.View().WaitsForCut()) return;
  JobStep step = core_.Call<&LogicCore::NextJobStep>(MonotonicSeconds());
  switch (step.kind) {
    case JobStep::Kind::kNone: return;
    case JobStep::Kind::kPlan: PlanJobArea(step.area_id); return;
    case JobStep::Kind::kApproach: Approach(step); return;
    case JobStep::Kind::kSkippedPath:
    case JobStep::Kind::kFollow: FollowJobPath(step.path, step.start_index); return;
    case JobStep::Kind::kCut: CutJobPlan(step); return;
    case JobStep::Kind::kDetour: Detour(step); return;
    case JobStep::Kind::kStuckWays: AskStuckWays(step); return;
    case JobStep::Kind::kBack: BackOut(step.path, kBack); return;
    case JobStep::Kind::kEscape: BackOut(step.path, kEscape); return;
    // Of PumpAhead only.
    case JobStep::Kind::kAheadWay:
    case JobStep::Kind::kFollowOn: return;
  }
}

void LogicNode::OnJobPlan(uint64_t seq, const mowbite_planner_interfaces::srv::PlanCoverage::Response& response) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!job_plan_.active || seq != job_plan_.seq) return;
    const CoverageAnswer answer = ToAnswer(response);
    if (job_plan_.retry.Wait(answer, MonotonicSeconds())) {
      if (job_plan_.sent == job_plan_.retry.first) {
        RCLCPP_INFO(get_logger(), "Mowing: the planner is not ready (%s), asking again every %.0f s",
                    answer.message.c_str(), kNotReadyRetryS);
      }
      return;
    }
    std::vector<JobPath> paths;
    const Reason refused = PlanPaths(answer, planner_.StripOutline(job_plan_.area_id), &paths);
    job_plan_ = JobPlan();
    if (!refused.empty()) {
      core_.Call<&LogicCore::OnJobPlanFailed>(refused);
    } else {
      RCLCPP_INFO(get_logger(), "Mowing: %zu paths from %zu poses", paths.size(), answer.poses.size());
      core_.Call<&LogicCore::OnJobPlanned>(std::move(paths), answer.fingerprint);
    }
  }
  Step();
}

// Drives to the start of a path over the drivable areas, the blade off; with an area, within it, the blade running on
// from the path before. Called with the mutex held.
void LogicNode::Approach(const JobStep& step) {
  const JobPose& goal = step.goal;
  WayGoal to{goal.x, goal.y, goal.heading};
  to.only_area = step.area_id;
  Reason why = PlanWay(Purpose::kApproach, to);
  if (!why.empty()) {
    if (why.code == "TRANSIT_FAILED") why.code = "APPROACH_FAILED";
    core_.Call<&LogicCore::OnLegEnded>(LegEnd::kFailed, 0, why);
    return;
  }
  RCLCPP_INFO(get_logger(), "Mowing: approaching (%.2f, %.2f)%s", goal.x, goal.y,
              step.area_id.empty() ? "" : " within the area, the blade on");
}

bool LogicNode::AddPose(FollowPath::Goal* goal, Drive* drive, const JobPose& p, uint8_t kind, size_t index) {
  if (!goal->poses.empty() &&
      std::hypot(p.x - goal->poses.back().position.x, p.y - goal->poses.back().position.y) < 1e-6) {
    return false;
  }
  goal->poses.push_back(PoseAt(p.x, p.y, p.heading));
  goal->kinds.push_back(kind);
  drive->path_index.push_back(index);
  return true;
}

// Hands a path of the plan to the follower from start_index on. Poses on the one before are left out, the follower
// refuses them; feedback and result are counted back in poses of the path. Called with the mutex held.
void LogicNode::FollowJobPath(const JobPath& path, size_t start_index) {
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  const Reason why = planner_.TransitAreas(&drivable, &obstacles, "", &hard);
  if (!why.empty()) {
    core_.Call<&LogicCore::OnLegEnded>(LegEnd::kFailed, start_index, why);
    return;
  }
  drive_ = Drive();
  drive_.purpose = Purpose::kMow;
  FollowPath::Goal goal;
  goal.reverse = path.reverse;
  for (size_t i = 0; i < path.poses.size(); ++i) {
    const JobPose& p = path.poses[i];
    if (AddPose(&goal, &drive_, p, p.kind, i) && i <= start_index) {
      goal.start_index = static_cast<uint32_t>(goal.poses.size() - 1);
    }
  }
  // Nothing left to drive on this path.
  if (goal.poses.size() < 3 || goal.start_index + 1 >= goal.poses.size()) {
    drive_ = Drive();
    core_.Call<&LogicCore::OnLegEnded>(LegEnd::kDone, path.poses.empty() ? 0 : path.poses.size() - 1,
                                       Reason("DONE", ""));
    return;
  }
  ToFollowAreas(drivable, obstacles, hard).PutInto(&goal);
  const auto circles = CirclePolygons(true);
  goal.obstacles.insert(goal.obstacles.end(), circles.begin(), circles.end());
  drive_.seq = ++drive_seq_;
  drive_.active = true;
  drive_.sent = MonotonicSeconds();
  char text[64];
  std::snprintf(text, sizeof text, "%zu poses from %zu%s", path.poses.size(), start_index, path.reverse ? " back" : "");
  SendFollow(goal, text);
}

// The restart hold (G35) from os-session.json of the end before and the kernel record: it holds from here on, the
// event waits for the bridge. A hold file from before stands, whatever this start finds.
void LogicNode::JudgeRestart(const std::string& crash_record) {
  if (data_dir_.empty()) return;
  session_path_ = data_dir_ + "/" + mowbite_hold::kSessionFile;
  restart_hold_path_ = data_dir_ + "/" + mowbite_hold::kRestartHoldFile;
  boot_id_ = mowbite_hold::ReadBootId();
  if (boot_id_.empty()) RCLCPP_ERROR(get_logger(), "No boot id: every end before counts as one of another boot");
  const mowbite_hold::SessionFile session = mowbite_hold::ReadSessionFile(session_path_);
  const mowbite_hold::Verdict verdict =
      mowbite_hold::JudgeStart(session, boot_id_, mowbite_hold::ReadKernelRecord(crash_record),
                               mowbite_hold::ReadStall(data_dir_ + "/" + mowbite_hold::kExitNoteFile));
  bool held = mowbite_hold::RestartHoldPresent(restart_hold_path_);
  if (verdict.hold && !held) {
    std::string error;
    const std::string text = mowbite_hold::RestartHoldText(verdict, WallSeconds());
    if (!mowbite_hold::WriteRecordFile(restart_hold_path_, text, &error)) {
      RCLCPP_ERROR(get_logger(), "Restart hold in memory until it can be written: %s", error.c_str());
      hold_text_ = text;
      hold_failed_ = true;
    }
  }
  held = held || verdict.hold;
  core_.Call<&LogicCore::SetRestartHold>(held);
  // What cannot be read counts as one with STOP.
  core_.Call<&LogicCore::RestoreHomeOnly>(session.record ? session.record->emergency && session.record->home_only
                                                         : session.present);
  if (verdict.cause != mowbite_hold::Cause::kNone) {
    const auto& stall = verdict.stalled;
    restart_report_ = RestartReport{
        mowbite_hold::CauseName(verdict.cause),
        verdict.detail,
        verdict.crashed_at,
        verdict.state_before, verdict.job_id_before,
        held,
        stall ? json{{"node", stall->node}, {"seconds", stall->seconds}, {"limit", stall->limit}} : json()};
    const std::string line = mowbite_hold::RestartLine(verdict, held);
    if (held) {
      RCLCPP_ERROR(get_logger(), "%s", line.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "%s", line.c_str());
    }
  } else if (held) {
    RCLCPP_ERROR(get_logger(), "Held after an unexpected restart before: %s", restart_hold_path_.c_str());
  }
  WriteSession(false);
}

// os-session.json with state, job, emergency, charging, waiting and home_only now, when they changed, clean is new or
// the last write failed. Without the writer (start and stop) here; else through it, waited for only when this record
// begins a restart hold, so it is on disk before what it guards acts (G35). False when that wait failed or took longer
// than kWriterStuckMs. Without the mutex.
bool LogicNode::WriteSession(bool clean) {
  if (session_path_.empty()) return true;
  mowbite_hold::SessionRecord record;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const RobotStateData state = core_.View().RobotState();
    record = {mowbite_hold::SessionState(state.state, state.sub_state),
              core_.View().JobId(),
              boot_id_,
              WallSeconds(),
              clean,
              state.emergency,
              state.is_charging,
              state.waiting.has_value(),
              // A restart hold that stands goes on, also where only this record tells of it.
              drivers_off_ && !core_.View().RestartHeld(),
              state.emergency_home_only};
  }
  if (session_failed_) session_.reset();
  if (session_ && session_->state == record.state && session_->job_id == record.job_id && session_->clean == clean &&
      session_->emergency == record.emergency && session_->charging == record.charging &&
      session_->waiting == record.waiting && session_->drivers_off == record.drivers_off &&
      session_->home_only == record.home_only) {
    return true;
  }
  const std::string text = mowbite_hold::SessionText(record);
  session_ = record;
  if (!mowbite_hold::HoldsOnRestart(record)) session_holds_ = false;
  if (!writer_) {
    std::string error;
    session_failed_ = !mowbite_hold::WriteRecordFile(session_path_, text, &error);
    if (session_failed_) RCLCPP_ERROR(get_logger(), "Session: %s", error.c_str());
    return true;
  }
  const bool wait = mowbite_hold::MustWaitForSession(session_holds_, record);
  writer_->Submit(session_path_, text);
  if (!wait) return true;
  const Wait result = writer_->WaitFor(session_path_, std::chrono::milliseconds(kWriterStuckMs));
  if (result == Wait::kTimeout) RCLCPP_ERROR(get_logger(), "No session written within %d ms", kWriterStuckMs);
  session_holds_ = result == Wait::kWritten;
  return session_holds_;
}

// The writer of os-session.json, checkpoint.json, drive-on-lock.json, docking_history.jsonl, alarm.json and
// new_defaults.json, after the start has written its session.
void LogicNode::StartWriter() {
  if (data_dir_.empty()) return;
  writer_ = std::make_unique<mowbite_hold::FileWriter>(
      [this](const std::string& path, const std::string& text, std::string* error) {
        return path == session_path_ || path == restart_hold_path_ ? mowbite_hold::WriteRecordFile(path, text, error)
                                                                   : WriteFileSafely(path, text, error);
      },
      [this](const mowbite_hold::FileWriter::Done& done) { OnWritten(done); });
}

// In the writer thread: no core, no mutex. What of the restart hold failed is written again at the next step.
void LogicNode::OnWritten(const mowbite_hold::FileWriter::Done& done) {
  const double ms = std::chrono::duration<double, std::milli>(done.took).count();
  if (done.path == session_path_) session_failed_ = !done.ok;
  if (done.path == restart_hold_path_) hold_failed_ = !done.ok;
  if (done.path == drive_on_path_) drive_on_failed_ = !done.ok;
  if (done.path == docking_history_path_) docking_history_failed_ = !done.ok;
  if (done.path == dock_learner_path_) dock_learner_failed_ = !done.ok;
  if (done.path == alarm_path_) alarm_failed_ = !done.ok;
  if (done.path == new_defaults_path_) new_defaults_failed_ = !done.ok;
  if (!done.ok && (done.path == session_path_ || done.path == restart_hold_path_)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "Restart hold: %s", done.error.c_str());
  } else if (!done.ok && done.path == drive_on_path_) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "Lock of the drive-on: %s", done.error.c_str());
  } else if (!done.ok && done.path == docking_history_path_) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "History of docking: %s", done.error.c_str());
  } else if (!done.ok && done.path == dock_learner_path_) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "Learned values of docking: %s", done.error.c_str());
  } else if (!done.ok && done.path == alarm_path_) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "Alarm: %s", done.error.c_str());
  } else if (!done.ok && done.path == new_defaults_path_) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "New defaults: %s", done.error.c_str());
  } else if (!done.ok) {
    RCLCPP_ERROR(get_logger(), "Checkpoint: %s", done.error.c_str());
  }
  if (ms > kSlowWriteMs) RCLCPP_INFO(get_logger(), "Wrote %s in %.0f ms", done.path.c_str(), ms);
}

// An error line while one write has run longer than kWriterStuckMs.
void LogicNode::CheckWriter() {
  if (!writer_) return;
  const double busy = std::chrono::duration<double>(writer_->Busy()).count();
  if (busy * 1000 > kWriterStuckMs) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Writing in %s has hung for %.0f s", data_dir_.c_str(),
                          busy);
  }
}

// A restart hold not yet on the disk again; the file of the restart hold that cannot be written for the core, once
// the bridge listens, so its event reaches the history. Called with the mutex held.
void LogicNode::TellUnwritableFileLocked() {
  if (!hold_failed_) hold_text_.clear();
  if (!hold_text_.empty() && writer_) writer_->Submit(restart_hold_path_, hold_text_);
  std::string file = session_failed_ ? mowbite_hold::kSessionFile : "";
  if (file.empty() && !hold_text_.empty()) file = mowbite_hold::kRestartHoldFile;
  if (file == unwritable_told_ || (!file.empty() && !BridgeListens())) return;
  unwritable_told_ = file;
  core_.Call<&LogicCore::SetUnwritableFile>(file);
}

// Whether the bridge itself takes bridge/publish, not only a tool or test that listens there; it stays so, the
// bridge lives in this process.
bool LogicNode::BridgeListens() {
  if (bridge_listens_ || publish_pub_->get_subscription_count() == 0) return bridge_listens_;
  for (const auto& info : get_subscriptions_info_by_topic(publish_pub_->get_topic_name())) {
    if (info.node_name() == "mowbite_bridge") bridge_listens_ = true;
  }
  return bridge_listens_;
}

// UNEXPECTED_RESTART once the bridge listens, so the event reaches events/json and its history.
void LogicNode::ReportRestartWhenHeard() {
  if (!restart_report_ || !BridgeListens()) return;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.Call<&LogicCore::ReportRestart>(*restart_report_);
  }
  restart_report_.reset();
  Step();
}

// <data_dir>/checkpoint.json, written to a new file and renamed, so a crash never leaves half a checkpoint.
std::string LogicNode::CheckpointPath() const {
  return data_dir_.empty() ? "" : data_dir_ + "/checkpoint.json";
}

void LogicNode::RestoreCheckpoint() {
  const std::string path = CheckpointPath();
  if (path.empty()) return;
  std::ifstream in(path);
  if (!in) return;
  std::stringstream text;
  text << in.rdbuf();
  const auto progress = ParseCheckpoint(text.str());
  if (!progress) {
    RCLCPP_WARN(get_logger(), "%s is not a checkpoint, starting over", path.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "Checkpoint: job %s, area %d, path %d, index %d", progress->job_id.c_str(), progress->area,
              progress->path, progress->index);
  core_.Call<&LogicCore::RestoreJob>(*progress);
}

void LogicNode::SaveCheckpoint(const std::string& text) {
  const std::string path = CheckpointPath();
  if (path.empty() || !writer_) return;
  writer_->Submit(path, text);
}

void LogicNode::RespondDrive(const std::shared_ptr<rmw_request_id_t>& header, bool success,
                             const std::string& message) {
  if (!header) return;
  mowbite_msgs::srv::DriveTo::Response response;
  response.success = success;
  response.message = message;
  drive_srv_->send_response(*header, response);
}

void LogicNode::OnStateTimer() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = MonotonicSeconds();
    if (hw_late_) core_.Call<&LogicCore::OnHardwareTimeout>();
    if (pose_late_) core_.Call<&LogicCore::OnPoseTimeout>();
    core_.Call<&LogicCore::OnTick>(t);
    if (core_.View().ContinueDue(t)) core_.Call<&LogicCore::ContinueRun>(NodeProblemLocked("mowing.start"), t);
    if (core_.View().UnattendedDue(t)) core_.Call<&LogicCore::UnattendedHome>(NodeProblemLocked("docking.start"), t);
    if (edit_sent_ && t - *edit_sent_ > map_edit_timeout_s_) {
      edit_sent_.reset();
      if (edit_request_id_) {
        if (edit_is_dock_) {
          set_dock_client_->remove_pending_request(*edit_request_id_);
        } else {
          add_area_client_->remove_pending_request(*edit_request_id_);
        }
        edit_request_id_.reset();
      }
      core_.Call<&LogicCore::OnMapEditResult>(false, "", "NO_ANSWER",
                                              "No answer from mowbite_map; look at the map before saving again");
    }
    if (body_sent_ && t - *body_sent_ > map_edit_timeout_s_) {
      body_sent_.reset();
      if (body_request_id_) recorded_body_client_->remove_pending_request(*body_request_id_);
      body_request_id_.reset();
      core_.Call<&LogicCore::RecordedBodyKept>(-1, "NO_ANSWER", "No answer from mowbite_map");
    }
    if (dock_check_sent_ && t - *dock_check_sent_ > dock_check_timeout_s_) {
      set_heading_client_->remove_pending_request(dock_check_request_id_);
      FinishDockCheck(false, 0, 0, 999.0f, "No answer from the localization (localization/set_heading)");
    }
    ExpireStartDockPose(t);
    if (release_sent_ && t - *release_sent_ > kReleaseTimeoutS) {
      emergency_client_->remove_pending_request(release_request_id_);
      release_sent_.reset();
      RCLCPP_WARN(get_logger(), "Emergency stays: no answer from safety/release_emergency");
      RefuseReleaseLocked(Reason("NO_ANSWER", "No answer to the release from mowbite_safety"));
    }
    if (charge_sent_ && t - *charge_sent_ > charge_timeout_s_) {
      charge_client_->remove_pending_request(charge_request_id_);
      charge_sent_.reset();
      core_.Call<&LogicCore::OnChargeOff>(false, "no answer from hw/charge");
    }
    ExpireHoldLocked(t);
    // A program that never confirmed a stop does not block the next start for long.
    if (calibration_.active && calibration_.cancel_s > 0 && t - calibration_.cancel_s > kCalibrationStopWaitS) {
      calibration_ = Calibration();
    }
  }
  if (calibration_client_->action_server_is_ready() != calibration_offered_) PublishRpcMethods();
  TakeNewDefaults();
  Step();
  ReportRestartWhenHeard();
  MirrorHold();
  CheckWriter();
  // The state after Step: one taken before it could undo what Step just sent.
  std::lock_guard<std::mutex> lock(mutex_);
  const RobotStateData state = core_.View().RobotState();
  sent_state_.emplace(state.state, state.sub_state, state.starting, state.announced.has_value());
  robot_state_pub_->publish(ToMessage(state));
}

void LogicNode::OnRpcRequest(const mowbite_msgs::msg::RpcRequest& request) {
  struct Handler {
    void (LogicNode::*handle)(const mowbite_msgs::msg::RpcRequest&);
    // A call that changes something keeps docking again after a lost contact off for this stay on the station (D5).
    bool changes;
  };
  static const std::map<std::string, Handler> kHandlers = {
      {"docking.history", {&LogicNode::OnDockingHistory, false}},
      {"docking.learned", {&LogicNode::OnDockingLearned, false}},
      {"docking.learned_reset", {&LogicNode::OnDockingLearnedReset, true}},
      {"params.set", {&LogicNode::OnParamsSet, true}},
      {"robot.geometry.get", {&LogicNode::OnGeometryGet, false}},
      {"robot.geometry.set", {&LogicNode::OnGeometrySet, true}},
      {"system.hold", {&LogicNode::OnSystemHold, true}},
      {"data.rollback.confirm", {&LogicNode::OnDataRollbackConfirm, true}},
      {"settings.notice.confirm", {&LogicNode::OnSettingsNoticeConfirm, true}},
      {"alarm.get", {&LogicNode::OnAlarmGet, false}},
      {"alarm.clear", {&LogicNode::OnAlarmClear, true}},
      {"calibration.check", {&LogicNode::OnCalibrationCheck, false}},
      {"calibration.start", {&LogicNode::OnCalibrationStart, true}},
      {"calibration.abort", {&LogicNode::OnCalibrationAbort, true}},
      {"calibration.apply", {&LogicNode::OnCalibrationApply, true}},
      {"mowing.plan", {&LogicNode::OnMowingPlan, false}},
  };
  const mowbite_api::Command* command = mowbite_api::FindCommand(request.method);
  const bool ours = command && Ours(*command);
  const auto handler = kHandlers.find(request.method);
  if (ours || (handler != kHandlers.end() && handler->second.changes)) {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.Call<&LogicCore::OnAppAction>();
  }
  // The bridge hands every registered method to every node, the others answer theirs.
  if (ours) {
    OnCommandRpc(request, *command);
  } else if (handler != kHandlers.end()) {
    (this->*handler->second.handle)(request);
  }
}

// Only in IDLE (mow_height_mm alone at any time) and all or nothing; a change counts once it is saved.
void LogicNode::OnParamsSet(const mowbite_msgs::msg::RpcRequest& request) {
  using mowbite_msgs::msg::RpcError;
  json params;
  if (!request.params.empty()) {
    params = json::parse(request.params, nullptr, false);
    if (params.is_discarded()) {
      PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS, "The parameters are not valid JSON");
      return;
    }
  }
  ParamsResult result;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (core_.View().HoldUntil() > 0) {
      PublishHoldRefusal(request.id, "Settings change after it");
      return;
    }
    if (!core_.View().Idle() && !LogicParams::OnlyAnyTime(params)) {
      PublishRpcError(request.id, RpcError::ERROR_INVALID_REQUEST,
                      "Settings change only in IDLE, not while recording, driving or mowing");
      return;
    }
    LogicParams changed = logic_params_;
    result = changed.Set(params);
    if (!result.ok) {
      PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS, result.message);
      return;
    }
    std::string error;
    if (!SaveLogicParams(changed, error)) {
      RCLCPP_ERROR(get_logger(), "params.set: %s", error.c_str());
      PublishRpcError(request.id, RpcError::ERROR_INTERNAL, "Cannot save the settings: " + error);
      return;
    }
    for (const NewDefault& entry : kNewDefaults) {
      if (changed.Get(entry.setting) == logic_params_.Get(entry.setting)) continue;
      const json notice = new_defaults_.ChosenByUser(entry.setting);
      if (notice.is_object()) core_.Call<&LogicCore::TellSetting>(notice, true);
    }
    logic_params_ = std::move(changed);
    ApplyLogicParams();
  }
  RCLCPP_INFO(get_logger(), "params.set: %s", result.applied.dump().c_str());
  PublishLogicParams();
  Step();
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = result.applied.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

// The commands of the catalog are the logic's: they take client.
bool LogicNode::Ours(const mowbite_api::Command& command) {
  return std::any_of(command.params.begin(), command.params.end(),
                     [](const mowbite_api::Field& param) { return param.name == "client"; });
}

// The methods of the logic; calibration.* only while calibration/run is there.
void LogicNode::PublishRpcMethods() {
  mowbite_msgs::msg::RpcMethods methods;
  methods.node_id = "mowbite_logic";
  for (const auto& method : mowbite_api::Methods()) {
    if (method.node == "mowbite_logic" && method.offered.empty()) methods.methods.push_back(method.name);
  }
  for (const auto& command : mowbite_api::Commands()) {
    // "Home" from IDLE, only where the platform has charging contacts.
    if (!Ours(command) || !Offered(command.name)) continue;
    methods.methods.push_back(command.name);
  }
  calibration_offered_ = calibration_client_->action_server_is_ready();
  if (calibration_offered_) {
    for (const auto& method : mowbite_api::Methods()) {
      if (method.node == "mowbite_logic" && method.name.rfind("calibration.", 0) == 0) {
        methods.methods.push_back(method.name);
      }
    }
  }
  rpc_methods_pub_->publish(methods);
}

// properties.recorded_body of an area recorded now. Called with the mutex held.
std::string LogicNode::RecordedBodyText() const {
  json body = geometry_.RecordedBody();
  body["by"] = recorded_by_;
  return body.dump();
}

// The areas recorded here take the body robot.geometry.set made; a failure is RECORDED_BODY_KEPT. Called with the
// mutex held.
void LogicNode::SendRecordedBody() {
  const uint64_t seq = ++body_seq_;
  if (!recorded_body_client_->service_is_ready()) {
    body_sent_.reset();
    core_.Call<&LogicCore::RecordedBodyKept>(-1, "NO_ANSWER", "mowbite_map does not offer map/set_recorded_body");
    return;
  }
  auto request = std::make_shared<mowbite_msgs::srv::SetRecordedBody::Request>();
  request->by = recorded_by_;
  request->recorded_body = RecordedBodyText();
  body_sent_ = MonotonicSeconds();
  body_request_id_ =
      recorded_body_client_
          ->async_send_request(request,
                               [this, seq](rclcpp::Client<mowbite_msgs::srv::SetRecordedBody>::SharedFuture f) {
                                 const auto& r = f.get();
                                 {
                                   std::lock_guard<std::mutex> lock(mutex_);
                                   // A late answer after the timeout, or one to an older change.
                                   if (seq != body_seq_ || !body_sent_) return;
                                   body_sent_.reset();
                                   if (r->success) {
                                     RCLCPP_INFO(get_logger(), "recorded_body of %d area(s) follows the new dimensions",
                                                 r->areas);
                                     return;
                                   }
                                   core_.Call<&LogicCore::RecordedBodyKept>(r->areas, r->code, r->message);
                                 }
                                 Step();
                               })
          .request_id;
}

void LogicNode::PublishGeometry() {
  json params;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    params = geometry_.Params();
  }
  std_msgs::msg::String msg;
  msg.data = json{{"node", kGeometryNode}, {"params", params}}.dump();
  geometry_pub_->publish(msg);
}

void LogicNode::OnGeometryGet(const mowbite_msgs::msg::RpcRequest& request) {
  json answer;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    answer = geometry_.Get();
  }
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = answer.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

// Only in IDLE and all or nothing; a change counts once it is saved. The answer is the new robot.geometry.get.
void LogicNode::OnGeometrySet(const mowbite_msgs::msg::RpcRequest& request) {
  using mowbite_msgs::msg::RpcError;
  json params;
  if (!request.params.empty()) {
    params = json::parse(request.params, nullptr, false);
    if (params.is_discarded()) {
      PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS, "The parameters are not valid JSON");
      return;
    }
  }
  GeometryChange change;
  json answer;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (RefuseGeometryNowLocked(request.id)) return;
    Geometry changed = geometry_;
    change = changed.Set(params, static_cast<double>(WallSeconds()));
    if (change.ok) {
      if (auto problem = StationKeepsSide(geometry_, changed, planner_.WithoutStation())) {
        change.ok = false;
        change.problem = std::move(*problem);
      }
    }
    if (!change.ok) {
      PublishGeometryRefusal(request.id, change);
      return;
    }
    std::string error;
    if (change.stored && !CommitGeometryLocked(std::move(changed), change, &error)) {
      RCLCPP_ERROR(get_logger(), "robot.geometry.set: %s", error.c_str());
      PublishRpcError(request.id, RpcError::ERROR_INTERNAL, "Cannot save the dimensions: " + error);
      return;
    }
    answer = geometry_.Get();
  }
  if (change.stored) {
    RCLCPP_INFO(get_logger(), "robot.geometry.set: version %d, changed %zu key(s)", answer["version"].get<int>(),
                change.changed.size());
    PublishGeometry();
    Step();
  }
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = answer.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

bool LogicNode::RefuseGeometryNowLocked(const std::string& id) {
  if (core_.View().HoldUntil() > 0) {
    PublishHoldRefusal(id, "The dimensions change after it");
    return true;
  }
  if (!core_.View().Idle()) {
    PublishRpcError(id, mowbite_msgs::msg::RpcError::ERROR_INVALID_REQUEST,
                    "The dimensions change only in IDLE, not while recording, driving or mowing",
                    json{{"reason", "BUSY"}}.dump());
    return true;
  }
  return false;
}

// -32602 with the reason, message, key and data of the problem.
void LogicNode::PublishGeometryRefusal(const std::string& id, const GeometryChange& change) {
  json data = json::object();
  data["reason"] = change.problem.reason;
  data["message"] = change.problem.message;
  if (!change.problem.key.empty()) data["key"] = change.problem.key;
  for (const auto& item : change.problem.data.items()) data[item.key()] = item.value();
  PublishRpcError(id, mowbite_msgs::msg::RpcError::ERROR_INVALID_PARAMS, change.problem.message, data.dump());
}

void LogicNode::TellBody() {
  core_.Call<&LogicCore::SetTurningRadius>(geometry_.TurningRadius());
  core_.Call<&LogicCore::SetBodyWidth>(geometry_.Value("robot_width"));
  core_.Call<&LogicCore::SetBlade>(geometry_.Value("blade_ahead"), geometry_.Value("blade_offset"));
  core_.Call<&LogicCore::SetDockContactX>(geometry_.Value("dock_contact_x"));
  core_.Call<&LogicCore::SetAlignBeyond>(
      mowbite_msgs::AlignBeyond(geometry_.Value("antenna_x"), geometry_.Value("antenna_y")));
}

// Saves changed and makes it the geometry, with what follows from it; false with why when it cannot be saved. Called
// with the mutex held.
bool LogicNode::CommitGeometryLocked(Geometry changed, const GeometryChange& change, std::string* error) {
  const json body_before = geometry_.RecordedBody();
  if (!SaveGeometry(changed, error)) return false;
  geometry_ = std::move(changed);
  TellBody();
  if (geometry_.RecordedBody() != body_before) SendRecordedBody();
  // Only a value that is another now is news; a key entered with the platform's own value is not.
  if (!change.changed.empty()) {
    json outside = json::array();
    for (const ShapeOver& over : change.outside_shape) {
      outside.push_back({{"part", over.part}, {"by", std::round(over.by * 1000.0) / 1000.0}});
    }
    core_.Call<&LogicCore::SetShapeOutside>(outside.dump());
    core_.Call<&LogicCore::GeometryChanged>(change.changed, change.below_default, geometry_.version());
  }
  return true;
}

bool LogicNode::SaveGeometry(const Geometry& geometry, std::string* error) {
  const std::string path = GeometryPath();
  return path.empty() || WriteFileSafely(path, geometry.Text(), error);
}

void LogicNode::PublishRpcError(const std::string& id, int code, const std::string& message, const std::string& data) {
  mowbite_msgs::msg::RpcError msg;
  msg.code = static_cast<int16_t>(code);
  msg.message = message;
  msg.id = id;
  msg.data = data;
  rpc_error_pub_->publish(msg);
}

void LogicNode::PublishReadings() {
  std::vector<SensorReading> readings;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    readings = core_.View().Readings();
  }
  for (const auto& r : readings) {
    mowbite_msgs::msg::SensorValue msg;
    msg.sensor_id = r.id;
    msg.value = r.value;
    msg.text = r.text;
    sensor_value_pub_->publish(msg);
  }
}

void LogicNode::PublishOverlay() {
  // The first, empty one replaces the lines of a recording before a restart, so it waits for the bridge.
  if (publish_pub_->get_subscription_count() == 0) return;
  std::unique_lock<std::mutex> lock(mutex_);
  if (!core_.Call<&LogicCore::TakeOverlayChanged>()) return;
  const json overlay = core_.View().MapOverlay();
  lock.unlock();
  mowbite_msgs::msg::MqttPublish msg;
  msg.payload = overlay.dump();
  msg.topic = "map_overlay/json";
  msg.retain = true;
  publish_pub_->publish(msg);
}

void LogicNode::PublishKeepOut() {
  // The first one replaces the circles kept from before a restart, so it waits for the bridge.
  if (publish_pub_->get_subscription_count() == 0) return;
  std::unique_lock<std::mutex> lock(mutex_);
  const std::vector<AvoidCircle> circles = core_.View().Circles();
  lock.unlock();
  // Compared on the clock of the circles: a step of the wall clock alone sends nothing.
  std::string same = KeepOutMessage(circles, 0.0).dump();
  if (keep_out_sent_ == same) return;
  mowbite_msgs::msg::MqttPublish msg;
  msg.payload = KeepOutMessage(circles, static_cast<double>(WallSeconds()) - MonotonicSeconds()).dump();
  msg.topic = "keep_out/json";
  msg.retain = true;
  publish_pub_->publish(msg);
  keep_out_sent_ = std::move(same);
}

// Sends a change of the map the recording asks for; its answer goes back to the core. Called with the mutex held.
void LogicNode::SendMapEdit(const MapEdit& edit) {
  const uint64_t seq = ++edit_seq_;
  edit_is_dock_ = edit.kind == MapEdit::Kind::kDock;
  const auto answer = [this, seq](bool ok, const std::string& id, const std::string& code, const std::string& message) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // A late answer after the timeout is not the current one any more.
      if (seq != edit_seq_ || !edit_sent_) return;
      edit_sent_.reset();
      edit_request_id_.reset();
      core_.Call<&LogicCore::OnMapEditResult>(ok, id, code, message);
    }
    Step();
  };
  if (edit_is_dock_) {
    if (!set_dock_client_->service_is_ready()) {
      core_.Call<&LogicCore::OnMapEditResult>(false, "", "NO_ANSWER", "mowbite_map does not offer map/set_dock");
      return;
    }
    auto request = std::make_shared<mowbite_msgs::srv::SetDock::Request>();
    request->x = edit.x;
    request->y = edit.y;
    request->heading = edit.heading;
    edit_sent_ = MonotonicSeconds();
    edit_request_id_ = set_dock_client_
                           ->async_send_request(request,
                                                [answer](rclcpp::Client<mowbite_msgs::srv::SetDock>::SharedFuture f) {
                                                  const auto& r = f.get();
                                                  answer(r->success, r->id, r->code, r->message);
                                                })
                           .request_id;
    return;
  }
  if (!add_area_client_->service_is_ready()) {
    core_.Call<&LogicCore::OnMapEditResult>(false, "", "NO_ANSWER", "mowbite_map does not offer map/add_area");
    return;
  }
  auto request = std::make_shared<mowbite_msgs::srv::AddArea::Request>();
  request->type = edit.type;
  for (const auto& p : edit.outline) request->outline.push_back(ToPoint(p));
  for (const auto& ring : edit.obstacles) {
    mowbite_msgs::msg::Outline outline;
    for (const auto& p : ring) outline.points.push_back(ToPoint(p));
    request->obstacles.push_back(std::move(outline));
  }
  // Only rings driven forward carry the body they were recorded with.
  const std::string body = RecordedBodyText();
  if (edit.outline_driven_reason.empty()) request->recorded_body = body;
  for (const auto& reason : edit.obstacles_driven_reason) {
    request->obstacles_recorded_body.push_back(reason.empty() ? body : "");
  }
  edit_sent_ = MonotonicSeconds();
  edit_request_id_ = add_area_client_
                         ->async_send_request(request,
                                              [answer](rclcpp::Client<mowbite_msgs::srv::AddArea>::SharedFuture f) {
                                                const auto& r = f.get();
                                                answer(r->success, r->id, r->code, r->message);
                                              })
                         .request_id;
}

// Sets the heading of the mower on the docking station in the localization, whose answer decides the reference check.
// Called with the mutex held.
void LogicNode::SendDockCheck(double heading) {
  const uint64_t seq = ++dock_check_seq_;
  if (!set_heading_client_->service_is_ready()) {
    FinishDockCheck(false, 0, 0, 999.0f, "The localization does not offer localization/set_heading");
    return;
  }
  auto request = std::make_shared<mowbite_msgs::srv::SetHeading::Request>();
  request->heading = heading;
  dock_check_sent_ = MonotonicSeconds();
  dock_check_request_id_ =
      set_heading_client_
          ->async_send_request(request,
                               [this, seq](rclcpp::Client<mowbite_msgs::srv::SetHeading>::SharedFuture f) {
                                 {
                                   std::lock_guard<std::mutex> lock(mutex_);
                                   // A late answer after the timeout is not the current one any more.
                                   if (seq != dock_check_seq_ || !dock_check_sent_) return;
                                   const auto& r = f.get();
                                   FinishDockCheck(r->success, r->x, r->y, r->position_accuracy, r->message);
                                 }
                                 Step();
                               })
          .request_id;
  RCLCPP_INFO(get_logger(), "Reference check on the docking station: heading %.3f rad", heading);
}

// Called with the mutex held.
void LogicNode::FinishDockCheck(bool ok, double x, double y, float accuracy, const std::string& message) {
  dock_check_sent_.reset();
  if (core_.View().ChecksOutside()) {
    core_.Call<&LogicCore::OnDockCheck>(ok, x, y, accuracy, message);
    return;
  }
  // Planner and follower are asked again before the mower leaves the station for mowing.
  const Reason node = core_.View().MowingDockCheck() ? NodeProblemLocked("mowing.start") : Reason();
  const Reason why = node.empty() ? core_.Call<&LogicCore::OnDockCheck>(ok, x, y, accuracy, message)
                                  : core_.Call<&LogicCore::RefuseDockCheck>(node);
  const bool drive = dock_drive_.has_value();
  if (why.empty()) {
    RCLCPP_INFO(get_logger(), "%s from the docking station: reference check passed, undocking",
                drive ? "Drive" : "Mowing");
    return;
  }
  RCLCPP_WARN(get_logger(), "%s from the docking station refused: %s (%s)", drive ? "Drive" : "Mowing",
              why.code.c_str(), why.message.c_str());
  if (drive) {
    RespondDrive(dock_drive_->header, false, why.message);
    dock_drive_.reset();
  }
}

// hw/charge: off before the mower leaves the contacts (undocking, a docking that failed there), the answer goes to
// the core; on again after it. Called with the mutex held.
void LogicNode::SendCharge(bool on) {
  const uint64_t seq = ++charge_seq_;
  charge_sent_.reset();
  if (!charge_client_->service_is_ready()) {
    if (on) {
      RCLCPP_WARN(get_logger(), "hw/charge is not available, charging stays as the driver has it");
    } else {
      core_.Call<&LogicCore::OnChargeOff>(false, "the driver does not offer hw/charge");
    }
    return;
  }
  auto request = std::make_shared<mowbite_msgs::srv::SetCharge::Request>();
  request->on = on;
  if (!on) charge_sent_ = MonotonicSeconds();
  charge_request_id_ =
      charge_client_
          ->async_send_request(request,
                               [this, seq, on](rclcpp::Client<mowbite_msgs::srv::SetCharge>::SharedFuture f) {
                                 const auto& r = f.get();
                                 if (on) {
                                   if (!r->success) RCLCPP_WARN(get_logger(), "hw/charge on: %s", r->message.c_str());
                                   return;
                                 }
                                 {
                                   std::lock_guard<std::mutex> lock(mutex_);
                                   // A late answer after the timeout is not the current one any more.
                                   if (seq != charge_seq_ || !charge_sent_) return;
                                   charge_sent_.reset();
                                   core_.Call<&LogicCore::OnChargeOff>(r->success, r->message);
                                 }
                                 Step();
                               })
          .request_id;
  RCLCPP_INFO(get_logger(), "Charging %s", on ? "allowed again" : "off before leaving the docking station");
}

// Hands the way out of the station, or back, to the follower: at the speed of undocking, out without steering. Besides
// the drivable areas base_link may be in the corridor along it, in the station frame only there. Called with the mutex
// held.
void LogicNode::SendUndock(const UndockPath& path) {
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  const bool station = path.frame == LegFrame::kDock;
  if (!station) planner_.TransitAreas(&drivable, &obstacles, "", &hard, OutOfStation());
  FollowPath::Goal goal;
  goal.frame = station ? FollowPath::Goal::FRAME_DOCK : FollowPath::Goal::FRAME_MAP;
  goal.max_cross_track = static_cast<float>(path.max_cross_track);
  for (const auto& p : path.poses) goal.poses.push_back(PoseAt(p.x, p.y, p.heading));
  goal.start_index = 0;
  ToFollowAreas(drivable, obstacles, hard).PutInto(&goal);
  goal.allowed_areas.push_back(ToPolygon(path.corridor));
  goal.max_speed = static_cast<float>(path.speed);
  goal.stall_time = static_cast<float>(path.stall_time);
  goal.straight = path.straight;
  goal.end_tolerance = static_cast<float>(path.end_tolerance);
  goal.reverse = path.reverse;
  drive_ = Drive();
  drive_.purpose = Purpose::kUndock;
  drive_.seq = ++drive_seq_;
  drive_.active = true;
  drive_.sent = MonotonicSeconds();
  const auto& end = path.poses.back();
  char text[96];
  std::snprintf(text, sizeof(text), "%.2f m straight %s to (%.2f, %.2f) at %.2f m/s",
                std::hypot(end.x - path.poses.front().x, end.y - path.poses.front().y),
                path.reverse ? "back" : "ahead", end.x, end.y, path.speed);
  SendFollow(goal, text);
}

// After undocking for a drive: the drive goes on, or its request gets why not. Called with the mutex held.
void LogicNode::OnUndockOutcome(const UndockOutcome& outcome) {
  if (!outcome.for_drive || !dock_drive_) return;
  const DockDrive pending = *dock_drive_;
  dock_drive_.reset();
  if (outcome.undocked && outcome.why.empty() && core_.View().Driving()) {
    PlanDrive(pending.request, pending.header);
  } else {
    RespondDrive(pending.header, false, outcome.why.message);
  }
}

geometry_msgs::msg::Point LogicNode::ToPoint(const Point2& p) {
  geometry_msgs::msg::Point point;
  point.x = p.x;
  point.y = p.y;
  return point;
}

// Carries out what the core asks for after a callback, in a fixed order: what halts (drive canceled, zero command,
// calibration canceled, blade off), then os-session.json (waited for only when it begins the restart hold, G35),
// then the rest in the order it came up, among it what starts a motion, then the next step of the job and of
// docking. What that brings up goes the same way, at most kMaxRounds rounds; publications come last. The files go
// through the writer, so no fsync delays a halt.
void LogicNode::Step() {
  std::vector<Effect> record;
  for (int round = 0;; ++round) {
    std::vector<Effect> effects;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (round == 0) TellUnwritableFileLocked();
      effects = core_.Call<&LogicCore::TakeEffects>();
      if (round > 0 && effects.empty()) break;
      for (const auto& effect : effects) {
        if (PhaseOf(effect) == EffectPhase::kHalt) Halt(effect);
      }
      if (!core_.View().BladeWanted()) UpdateBladeLocked();
      if (round == kMaxRounds) {
        // Never in a sound core: stopped, what would act dropped.
        SendStop();
        RCLCPP_ERROR(get_logger(), "The logic still asked for %zu effects after %d rounds; stopped, the rest dropped",
                     effects.size(), kMaxRounds);
      }
      // Before the session is written, which may take seconds: a stop meanwhile must find the start.
      PublishStateIfChangedLocked();
    }
    for (auto& effect : effects) {
      if (PhaseOf(effect) == EffectPhase::kRecord) record.push_back(std::move(effect));
    }
    if (round == kMaxRounds) break;
    const bool written = WriteSession(false);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!written) {
      // Nothing of the start acts: the core takes it back, the next round carries out how it ends.
      unwritable_told_ = mowbite_hold::kSessionFile;
      core_.Call<&LogicCore::AbandonStart>(unwritable_told_);
      continue;
    }
    for (const auto& effect : effects) {
      if (PhaseOf(effect) == EffectPhase::kAct) Act(effect);
    }
    if (round == 0) {
      PumpJob();
      PumpDocking();
    }
    UpdateBladeLocked();
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    PublishStateIfChangedLocked();
    AnswerReleaseOutcomeLocked();
  }
  Record(record);
}

// Called with the mutex held.
void LogicNode::PublishStateIfChangedLocked() {
  const RobotStateData state = core_.View().RobotState();
  if (sent_state_ == std::tuple(state.state, state.sub_state, state.starting, state.announced.has_value())) return;
  sent_state_.emplace(state.state, state.sub_state, state.starting, state.announced.has_value());
  robot_state_pub_->publish(ToMessage(state));
}

// Called with the mutex held.
void LogicNode::Halt(const Effect& effect) {
  if (const auto* cancel = std::get_if<DriveCancel>(&effect)) {
    CancelDrive(cancel->why);
  } else if (std::holds_alternative<StopRequest>(effect)) {
    SendStop();
  } else if (std::holds_alternative<CalibrationCancel>(effect)) {
    CancelCalibration();
  }
}

// Undocking (and docking that leaves the contacts): charging off, then the way out; after it the drive that waited,
// or charging on again. Called with the mutex held.
void LogicNode::Act(const Effect& effect) {
  if (const auto* aligned = std::get_if<AlignDone>(&effect)) {
    // As if the user sent it now; its answer went out when the alignment began.
    if (aligned->command == "calibration.start") {
      const double t = MonotonicSeconds();
      core_.Call<&LogicCore::CalibrationStart>(CalibrationProblemsLocked(t), aligned->params.value("client", ""), t);
    } else {
      core_.Call<&LogicCore::Command>(aligned->command, aligned->params, NodeProblemLocked(aligned->command));
    }
  } else if (std::holds_alternative<ChargeOff>(effect)) {
    SendCharge(false);
  } else if (std::holds_alternative<ChargeOn>(effect)) {
    SendCharge(true);
  } else if (const auto* check = std::get_if<ReferenceCheck>(&effect)) {
    SendDockCheck(check->heading);
  } else if (std::holds_alternative<StartDockPose>(effect)) {
    SendStartDockPose();
  } else if (const auto* path = std::get_if<UndockPath>(&effect)) {
    SendUndock(*path);
  } else if (const auto* outcome = std::get_if<UndockOutcome>(&effect)) {
    OnUndockOutcome(*outcome);
  } else if (const auto* goal = std::get_if<CalibrationGoal>(&effect)) {
    SendCalibration(*goal);
  } else if (const auto* edit = std::get_if<MapEdit>(&effect)) {
    SendMapEdit(*edit);
  }
}

// The checkpoint (the latest of the step), log lines, events and actions. Called without the mutex.
void LogicNode::Record(const std::vector<Effect>& effects) {
  const Checkpoint* checkpoint = nullptr;
  bool actions_changed = false;
  for (const auto& effect : effects) {
    if (const auto* c = std::get_if<Checkpoint>(&effect)) checkpoint = c;
    actions_changed = actions_changed || std::holds_alternative<ActionsChanged>(effect);
  }
  if (checkpoint) SaveCheckpoint(checkpoint->text);
  for (const auto& effect : effects) {
    if (const auto* notice = std::get_if<Notice>(&effect)) {
      RCLCPP_INFO(get_logger(), "%s", notice->line.c_str());
    } else if (const auto* change = std::get_if<ReasonChange>(&effect)) {
      mowbite_msgs::msg::ReasonChange msg;
      msg.before = static_cast<uint32_t>(change->from);
      msg.after = static_cast<uint32_t>(change->to);
      reason_change_pub_->publish(msg);
    }
  }
  for (const auto& effect : effects) {
    const auto* event = std::get_if<Event>(&effect);
    if (!event) continue;
    if (event->type == "RECORDING_REFUSED") {
      RCLCPP_WARN(get_logger(), "Recording: %s refused: %s", event->details.value("action", "").c_str(),
                  event->details.value("reason", "").c_str());
    }
    if (event->type == "UNDOCKING_FAILED") {
      RCLCPP_WARN(get_logger(), "UNDOCKING_FAILED %s: %s", event->details.value("reason", "").c_str(),
                  event->details.value("message", "").c_str());
    }
    mowbite_msgs::msg::MqttPublish msg;
    msg.topic = "events/json";
    msg.payload = mowbite_bridge::BuildEvent(event->type, event->details, now().seconds(), event->id).dump();
    publish_pub_->publish(msg);
  }
  PublishRuns(effects);
  PublishObstacleNotes(effects);
  if (actions_changed) PublishActions();
  PublishIdleIfChanged();
  PublishHoldIfChanged();
  PublishDataRollbackIfChanged();
  SaveDriveOnLockIfChanged();
  SaveDockingHistoryIfChanged();
  SaveDockLearnerIfChanged();
  SaveAlarmIfChanged();
  SaveNewDefaultsIfChanged();
}

void LogicNode::PublishIdleIfChanged() {
  std_msgs::msg::Bool msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.data = core_.View().Idle();
    if (published_idle_ == msg.data) return;
    published_idle_ = msg.data;
  }
  idle_pub_->publish(msg);
}

void LogicNode::PublishActions() {
  std::vector<Action> actions;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    actions = core_.View().Actions();
  }
  mowbite_msgs::msg::ActionList msg;
  msg.node_prefix = "logic";
  for (const auto& action : actions) {
    mowbite_msgs::msg::ActionEntry entry;
    entry.id = action.id;
    entry.name = action.name;
    entry.enabled = action.enabled;
    entry.reason = action.reason;
    msg.actions.push_back(entry);
  }
  actions_pub_->publish(msg);
}

}  // namespace mowbite_logic

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_logic::LogicNode)
