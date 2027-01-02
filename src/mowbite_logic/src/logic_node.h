// The node of the logic, declared here so that its parts can live in more than one file.
#ifndef MOWBITE_LOGIC_LOGIC_NODE_H
#define MOWBITE_LOGIC_LOGIC_NODE_H

#include <algorithm>
#include <atomic>
#include <chrono>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <mowbite_journal/node_options.h>
#include <mowbite_msgs/action/calibrate.hpp>
#include <mowbite_msgs/action/follow_path.hpp>
#include <mowbite_msgs/msg/action_list.hpp>
#include <mowbite_msgs/msg/setup_motion.hpp>
#include <mowbite_msgs/msg/button_event.hpp>
#include <mowbite_msgs/msg/calibration_status.hpp>
#include <mowbite_msgs/msg/clock_status.hpp>
#include <mowbite_msgs/msg/dock_hint.hpp>
#include <mowbite_msgs/msg/dock_marker.hpp>
#include <mowbite_msgs/msg/drive_command.hpp>
#include <mowbite_msgs/msg/drive_gate.hpp>
#include <mowbite_msgs/msg/gnss_fix.hpp>
#include <mowbite_msgs/msg/gps_limits.hpp>
#include <mowbite_msgs/msg/hardware_capabilities.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/map_status.hpp>
#include <mowbite_msgs/msg/mqtt_publish.hpp>
#include <mowbite_msgs/msg/obstacle_action.hpp>
#include <mowbite_msgs/msg/obstacle_status.hpp>
#include <mowbite_msgs/msg/outline.hpp>
#include <mowbite_msgs/msg/position_jump.hpp>
#include <mowbite_msgs/msg/robot_pose.hpp>
#include <mowbite_msgs/msg/reason_change.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/run_status.hpp>
#include <mowbite_msgs/msg/rpc_error.hpp>
#include <mowbite_msgs/msg/rpc_methods.hpp>
#include <mowbite_msgs/msg/rpc_request.hpp>
#include <mowbite_msgs/msg/rpc_response.hpp>
#include <mowbite_msgs/msg/safety_status.hpp>
#include <mowbite_msgs/msg/sensor_spec.hpp>
#include <mowbite_msgs/msg/sensor_value.hpp>
#include <mowbite_msgs/srv/add_area.hpp>
#include <mowbite_msgs/srv/drive_to.hpp>
#include <mowbite_msgs/srv/drop_tasks.hpp>
#include <mowbite_msgs/srv/set_blade.hpp>
#include <mowbite_msgs/srv/set_charge.hpp>
#include <mowbite_msgs/srv/set_dock.hpp>
#include <mowbite_msgs/srv/set_emergency.hpp>
#include <mowbite_msgs/srv/set_heading.hpp>
#include <mowbite_msgs/srv/set_recorded_body.hpp>
#include <mowbite_msgs/srv/start_run.hpp>
#include <mowbite_msgs/srv/ways_out.hpp>
#include <mowbite_gnss/geodesy.h>
#include <mowbite_hold/file_io.h>
#include <mowbite_hold/file_writer.h>
#include <mowbite_hold/firmware.h>
#include <mowbite_hold/hold.h>
#include <mowbite_hold/lock.h>
#include <mowbite_hold/restart.h>
#include <map>
#include <memory>
#include <mowbite_planner_interfaces/srv/plan_coverage.hpp>
#include <mowbite_planner_os_interfaces/srv/cut_plan.hpp>
#include <mowbite_planner_os_interfaces/srv/plan_transit.hpp>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <rcl_interfaces/msg/parameter.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tuple>
#include "mowbite_logic/alarm_code.h"
#include "mowbite_logic/geometry.h"
#include "mowbite_logic/inactive_area.h"
#include "mowbite_logic/logic_config.h"
#include "mowbite_logic/logic_core.h"
#include "mowbite_logic/logic_journal.h"
#include "mowbite_logic/logic_messages.h"
#include "mowbite_logic/logic_params.h"
#include "mowbite_logic/mowing_plan.h"
#include "mowbite_logic/new_defaults.h"
#include "mowbite_logic/rest_stops.h"
#include "mowbite_logic/station_keep_out.h"
#include "mowbite_time/quiet_source.h"
#include "mowbite_watch/attach.h"
#include "mowbite_watch/tick_gap.h"

namespace mowbite_logic {

// One write (ms) longer than this: an error line every 5 s until it ends; a start waits no longer for its session.
constexpr int kWriterStuckMs = 5000;

// The planner does not offer its services.
Reason PlannerMissing();
// " (client <client>)" for a log line, empty without one.
std::string ClientSuffix(const std::string& client);

class LogicNode : public rclcpp::Node {
  using PlanTransit = mowbite_planner_os_interfaces::srv::PlanTransit;
  using CutPlan = mowbite_planner_os_interfaces::srv::CutPlan;
  using FollowPath = mowbite_msgs::action::FollowPath;
  using WaysOut = mowbite_msgs::srv::WaysOut;
  using FollowHandle = rclcpp_action::ClientGoalHandle<FollowPath>;
  using Calibrate = mowbite_msgs::action::Calibrate;
  using CalibrateHandle = rclcpp_action::ClientGoalHandle<Calibrate>;
  // What the follower drives for: logic/drive_to, the approach to a path of the job, that path, out of the station, a
  // leg of docking, or backwards out of where a path of the job got stuck.
  enum Purpose { kDriveTo = 0, kApproach = 1, kMow = 2, kUndock = 3, kDock = 4, kBack = 5, kEscape = 6 };

 public:
  explicit LogicNode(const rclcpp::NodeOptions& options);
  ~LogicNode() override;

 private:
  // The monotonic clock in s: every limit of the node is measured on it.
  static double MonotonicSeconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
  }

  static int64_t WallSeconds() {
    using namespace std::chrono;
    return duration_cast<seconds>(system_clock::now().time_since_epoch()).count();
  }

  static rclcpp::QoS LatchedQos(size_t depth) {
    return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
  }

  void OnHardwareStatus(const mowbite_msgs::msg::HardwareStatus& msg);
  void OnSafetyStatus(const mowbite_msgs::msg::SafetyStatus& msg);
  void OnPose(const mowbite_msgs::msg::RobotPose& msg);
  Reason NodeProblemLocked(const std::string& command) const;
  void OnAction(const std::string& action_id);
  void OnCommandRpc(const mowbite_msgs::msg::RpcRequest& request, const mowbite_api::Command& command);
  void AnswerReleaseLocked(bool released, const Reason& why = Reason(), const std::string& event_id = "");
  void AnswerReleaseOutcomeLocked();
  void RefuseReleaseLocked(const Reason& why);
  void OnButton(const mowbite_msgs::msg::ButtonEvent& msg);
  // HOME, START or POWER: the command of LogicCore::ButtonCommand with the client button, refused as from the app.
  void OnMowerButton(Button button, Press press);
  void ReleaseEmergency(const std::string& rpc_id = "", std::optional<uint32_t> latch_count = 0,
                        const std::string& reason = "reset_emergency from the app");
  void SendDrive(uint8_t source, const geometry_msgs::msg::Twist& twist);
  void SendStop();
  void OnTeleop(const geometry_msgs::msg::Twist& msg);
  // The speeds of manual mowing in the answer of manual_mowing.blade_on.
  void AddManualLimits(const std::string& name, CommandOutcome* outcome) const;
  void OnDriveTo(const std::shared_ptr<rmw_request_id_t>& header, const mowbite_msgs::srv::DriveTo::Request& request);
  void PlanDrive(const mowbite_msgs::srv::DriveTo::Request& request, const std::shared_ptr<rmw_request_id_t>& header);
  void UpdateDrivableAreas();
  void OnTransit(uint64_t seq, const PlanTransit::Response& response);
  bool AskWaysOut(const Reason& refused);
  void OnWaysOut(uint64_t seq, const WaysOut::Response& response);
  void SendFollow(const FollowPath::Goal& goal, const std::string& what);
  bool CheckFollowerLocked();
  void CheckWayLocked();
  void CancelGoal(const FollowHandle::SharedPtr& handle);
  void KeepBeforeLocked();
  static Reason KeepsPath();
  void CancelDrive(const Reason& why);
  void EndDrive(bool arrived, const Reason& why, uint8_t reason, uint32_t index);
  static const char* PurposeName(int purpose);
  void PumpJob();
  void PlanJobArea(const std::string& area_id, double first = -1);
  void OnJobPlan(uint64_t seq, const mowbite_planner_interfaces::srv::PlanCoverage::Response& response);
  void Approach(const JobStep& step);
  // Drives to the next piece of a cut plan within its area, around the circles, slowly (kDetour).
  void Detour(const JobStep& step);
  // Asks the planner to cut the plan by the circles (kCut).
  void CutJobPlan(const JobStep& step);
  // The way around objects ahead while the follower drives a path of the job (LogicCore::NextAheadStep). Called with
  // the mutex held.
  void PumpAhead();
  void AskAheadWay(const JobStep& step);
  void OnAheadTransit(uint64_t seq, const PlanTransit::Response& response);
  void FollowOn(const JobStep& step);
  // Tells the core where the follower is on a path with a way around objects, by the pose it got to.
  void TellAroundLocked(uint32_t index);
  void OnCutPlan(uint64_t seq, const CutPlan::Response& response);
  struct WayGoal {
    double x = 0;
    double y = 0;
    double heading = 0;
    bool use_heading = true;
    // Within that mow area alone, the blade running: off every area not to be mowed.
    std::string only_area{};
    // m/s at most, 0 for the follower's.
    double max_speed = 0;
    // The mower has left an inactive area for this way already.
    bool left_inactive = false;
  };
  Reason PlanWay(Purpose purpose, const WayGoal& goal);
  // The question for a way over the drivable areas, arriving as goal faces, the keep-outs not yet in it.
  std::shared_ptr<PlanTransit::Request> TransitQuestion(const geometry_msgs::msg::Pose& start,
                                                        const geometry_msgs::msg::Pose& goal,
                                                        const std::vector<Ring>& drivable,
                                                        const std::vector<Ring>& obstacles) const;
  void AskTransit(const std::shared_ptr<PlanTransit::Request>& plan);
  bool AskNextExit();
  static Reason StandsOnInactive();
  TransitRules OutOfStation() const;
  TransitRules OutOfHere() const;
  // The circles kept out of while mowing, as polygons: on the way around, or the inner ones of lanes passing them.
  std::vector<geometry_msgs::msg::Polygon> CirclePolygons(bool inner = false) const;
  // For the follower: the inner circles and the ring of the station, empty without one.
  std::vector<geometry_msgs::msg::Polygon> KeepOutPolygons(const Ring& station) const;
  // What no planned way may touch of the docking station of the map, clearance m around it; empty without a
  // station. Called with the mutex held.
  Ring StationRing(double clearance = kStationClearance) const;
  void AddKeepOuts(PlanTransit::Request* plan);
  // The blade runs along the way: the planner keeps it off the active navigation areas. Called with the mutex held.
  void MowsOnTheWay(PlanTransit::Request* plan) const;
  // The circles and, when it is there, the ring around the docking station as what the planner keeps out of.
  static void KeepOutOf(const std::vector<AvoidCircle>& circles, const Ring& station, PlanTransit::Request* plan);
  // Why the way of the planner for the current drive must not be driven, empty if it may: the body would reach the
  // station. Called with the mutex held.
  std::string StationProblem(const PlanTransit::Response& response, const Ring& station, double start_heading) const;
  void PumpDocking();
  void SendDockingLeg(const DockingLeg& leg);
  // Docking by the dock marker (logic_node_dock.cpp).
  void SetUpDocking();
  void SetUpStationFrame();
  void RequestMarker();
  bool Offered(const std::string& command) const;
  Reason FollowProblemLocked() const;
  void FollowJobPath(const JobPath& path, size_t start_index);
  void BackOut(const JobPath& path, Purpose purpose);
  void AskStuckWays(const JobStep& step);
  void OnStuckWays(uint64_t seq, const WaysOut::Response& response);
  void UpdateBlade();
  void UpdateBladeLocked();
  // Tells the core the safety measurement by the one rule (date and lock) when it changed; true if it did. Called with
  // the mutex held.
  bool TellSafetyLocked();
  void SendBlade(bool on, uint16_t height_mm, uint8_t speed_percent, double lease_s);
  void JudgeRestart(const std::string& crash_record);
  bool WriteSession(bool clean);
  void StartWriter();
  void OnWritten(const mowbite_hold::FileWriter::Done& done);
  void CheckWriter();
  void TellUnwritableFileLocked();
  bool BridgeListens();
  void ReportRestartWhenHeard();
  std::string CheckpointPath() const;
  void RestoreCheckpoint();
  void SaveCheckpoint(const std::string& text);
  void RespondDrive(const std::shared_ptr<rmw_request_id_t>& header, bool success, const std::string& message);
  void OnStateTimer();
  void OnRpcRequest(const mowbite_msgs::msg::RpcRequest& request);
  // mowing.plan: asks the planner for a coverage plan and answers with it.
  void OnMowingPlan(const mowbite_msgs::msg::RpcRequest& request);
  void OnParamsSet(const mowbite_msgs::msg::RpcRequest& request);
  void OnSystemHold(const mowbite_msgs::msg::RpcRequest& request);
  json HoldAnswerLocked() const;
  void HoldAfterLeave();
  int64_t HoldUntilLocked() const;
  void PublishHoldRefusal(const std::string& id, const std::string& what);
  void RestoreHold();
  void ExpireHoldLocked(double t);
  void PublishHoldIfChanged();
  void MirrorHold();
  void RestoreDataRollback();
  void OnDataRollbackConfirm(const mowbite_msgs::msg::RpcRequest& request);
  void PublishDataRollbackIfChanged();
  void RestoreDriveOnLock();
  void SaveDriveOnLockIfChanged();
  void RestoreDockingHistory();
  void SaveDockingHistoryIfChanged();
  void RestoreDockLearner();
  void SaveDockLearnerIfChanged();
  void OnDockingHistory(const mowbite_msgs::msg::RpcRequest& request);
  void OnDockingLearned(const mowbite_msgs::msg::RpcRequest& request);
  void OnDockingLearnedReset(const mowbite_msgs::msg::RpcRequest& request);
  void SetUpAlarm();
  void RestoreAlarm();
  void SaveAlarmIfChanged();
  json AlarmJsonLocked() const;
  void PublishAlarm();
  void OnAlarmGet(const mowbite_msgs::msg::RpcRequest& request);
  void OnAlarmClear(const mowbite_msgs::msg::RpcRequest& request);
  void OnAlarmPause(const mowbite_msgs::msg::RpcRequest& request);
  void OnAlarmRaise(const mowbite_msgs::msg::RpcRequest& request);
  void OnAlarmCodeSet(const mowbite_msgs::msg::RpcRequest& request);
  // A press that belongs to the code of the alarm, or would start something while one stands that a code can end: it
  // does nothing else. Without the mutex.
  bool AlarmTakesPress(Button button, Press press);
  bool AlarmTakesPressLocked(Button button, Press press);
  void OnAlarmSettingsGet(const mowbite_msgs::msg::RpcRequest& request);
  void OnAlarmSettingsSet(const mowbite_msgs::msg::RpcRequest& request);
  void SeeAlarmFix(const mowbite_msgs::msg::GnssFix& msg);
  // The settings with code_set and code_buttons. Called with the mutex held.
  json AlarmSettingsAnswerLocked() const;
  void LoadAlarmSettings();
  void LoadAlarmCode();
  void SaveAlarmCode();
  void SaveAlarmSettings();
  void SetAlarmHours(const mowbite_time::QuietState& state);
  static bool Ours(const mowbite_api::Command& command);
  void PublishRpcMethods();
  void OnCalibrationStatus(const mowbite_msgs::msg::CalibrationStatus& msg);
  std::vector<Reason> CalibrationProblemsLocked(double t) const;
  static json ReasonJson(const Reason& why);
  void OnCalibrationCheck(const mowbite_msgs::msg::RpcRequest& request);
  void OnCalibrationStart(const mowbite_msgs::msg::RpcRequest& request);
  void OnCalibrationAbort(const mowbite_msgs::msg::RpcRequest& request);
  void OnCalibrationApply(const mowbite_msgs::msg::RpcRequest& request);
  void PublishOutcome(const std::string& id, const std::string& name, const std::string& client,
                      const CommandOutcome& outcome);
  bool ReadMethodParams(const mowbite_msgs::msg::RpcRequest& request, json* params);
  void SendCalibration(const CalibrationGoal& goal);
  void CancelCalibration();
  void LoadLogicParams();
  void ApplyLogicParams();
  void TellRainWithoutSensor();
  bool SaveLogicParams(const LogicParams& params, bool wait, std::string& error);
  void PublishLogicParams();
  void RestoreNewDefaults(const std::optional<std::string>& settings);
  void TakeNewDefaults();
  bool TakeNewDefaultLocked(const NewDefault& entry);
  void SaveNewDefaultsIfChanged();
  void OnSettingsNoticeConfirm(const mowbite_msgs::msg::RpcRequest& request);
  Geometry FactoryGeometry();
  std::string GeometryPath() const;
  std::string RecordedBodyText() const;
  void SendRecordedBody();
  void LoadGeometryEntries();
  void PublishGeometry();
  void OnGeometryGet(const mowbite_msgs::msg::RpcRequest& request);
  void OnGeometrySet(const mowbite_msgs::msg::RpcRequest& request);
  bool SaveGeometry(const Geometry& geometry, std::string* error);
  // The dimensions the core reckons with; with the mutex held or before the node runs.
  void TellBody();
  bool CommitGeometryLocked(Geometry changed, const GeometryChange& change, std::string* error);
  void PublishGeometryRefusal(const std::string& id, const GeometryChange& change);
  // -32600 BUSY or HOLD while the dimensions may not change; true when it was sent. Called with the mutex held.
  bool RefuseGeometryNowLocked(const std::string& id);
  void OnPlanAnswer(uint64_t seq, const mowbite_planner_interfaces::srv::PlanCoverage::Response& response);
  void ExpirePlans();
  void PublishRpcError(const std::string& id, int code, const std::string& message, const std::string& data = "");
  static std::shared_ptr<mowbite_planner_interfaces::srv::PlanCoverage::Request> ToServiceRequest(
      const CoverageRequest& r);
  static CoverageAnswer ToAnswer(const mowbite_planner_interfaces::srv::PlanCoverage::Response& r);
  void PublishReadings();
  void PublishOverlay();
  void PublishKeepOut();
  void SendMapEdit(const MapEdit& edit);
  void SendDockCheck(double heading);
  void FinishDockCheck(bool ok, double x, double y, float accuracy, const std::string& message);
  void SendCharge(bool on);
  // localization/start_at_contacts for a way out by the wheels, and a call of it without an answer.
  void SendStartDockPose();
  void ExpireStartDockPose(double now);
  void SendUndock(const UndockPath& path);
  void OnUndockOutcome(const UndockOutcome& outcome);
  static geometry_msgs::msg::Point ToPoint(const Point2& p);
  void Step();
  // robot_state at once when what StateKey holds changed, so that mowbite_safety never sees a started job as idle and
  // the app sees at once that the mower is about to drive.
  void PublishStateIfChangedLocked();
  void Halt(const Effect& effect);
  void Act(const Effect& effect);
  void Record(const std::vector<Effect>& effects);
  void PublishIdleIfChanged();
  void PublishActions();

  // The runs of the schedule (logic_node_run.cpp).
  void SetUpRuns();
  void OnStartRun(const mowbite_msgs::srv::StartRun::Request& request, mowbite_msgs::srv::StartRun::Response& response);
  void OnDropTasks(const mowbite_msgs::srv::DropTasks::Request& request,
                   mowbite_msgs::srv::DropTasks::Response& response);
  void PublishRuns(const std::vector<Effect>& effects);
  bool ScheduleBlocksHoldLocked(int64_t wall) const;

  // The hold for obstacles (logic_node_obstacles.cpp): obstacles/status into the core, logic/drive_gate for the
  // follower, hw/rear_watch_request for the watch sensors, obstacles/action for the list.
  void SetUpObstacles();
  // The standby of the platform (logic_node_standby.cpp).
  void SetUpStandby();
  void RequestStandbyLocked();
  void OnStandbyStateLocked(bool resting);
  void OnObstacleCapabilitiesLocked(const mowbite_msgs::msg::HardwareCapabilities& msg);
  void OnObstacleStatus(const mowbite_msgs::msg::ObstacleStatus& msg);
  void OnLocalObstacles(const mowbite_msgs::msg::ObstacleStatus& msg);
  void PublishGateLocked();
  void RequestWatchLocked();
  void PublishObstacleNotes(const std::vector<Effect>& effects);
  void ApplyObstacleModeLocked();
  // hw/obstacle_sensitivity: the level the sensors are to use, when it changed.
  void TellObstacleSensitivityLocked();
  // The goal with gate set where the core wants it. Called with the mutex held.
  FollowPath::Goal Gated(const FollowPath::Goal& goal) const;

  // The drive to a pose: its number tells late answers apart, the request waits for its answer until the follower
  // has taken the path.
  struct Drive {
    Purpose purpose = Purpose::kDriveTo;
    bool active = false;
    // kMow: the pose of the job's path for each pose of the follower's path.
    std::vector<size_t> path_index;
    size_t PathIndex(uint32_t index) const {
      if (path_index.empty()) return index;
      return path_index[std::min<size_t>(index, path_index.size() - 1)];
    }
    uint64_t seq = 0;
    std::shared_ptr<rmw_request_id_t> header;
    bool planning = false;
    bool in_area = false;  // the way asked for stays within one mow area
    bool no_way = false;   // the planner found none (NoWayThere)
    // The pose the way was asked from, and the refusal of the planner while the follower is asked for the ways to get
    // free there (WaysOut).
    geometry_msgs::msg::Pose start;
    std::optional<Reason> refused;
    bool drive_on = false;  // the request had poses to drive on along (PlanTransit drive_on)
    int64_t request_id = 0;
    // MonotonicSeconds() when the request went out, like every time the node measures against a limit.
    double sent = 0;
    // MonotonicSeconds() when the way was asked for first; 0 for a path the logic lays itself and once told
    // (OnWayLate).
    double asked = 0;
    // The mower stands on an inactive area: this drive goes to a place beside it, then on to the goal. exits are the
    // places not asked for yet, exit_plan is the question without its goal.
    std::optional<WayGoal> onward;
    std::vector<Point2> exits;
    std::shared_ptr<PlanTransit::Request> exit_plan;
    // The areas of the map for the follower, and what base_link must never enter besides.
    FollowAreas areas;
    std::vector<geometry_msgs::msg::Polygon> obstacles;
    // The keep-out of the docking station the way was asked with, and the heading of the mower then.
    Ring station;
    double start_heading = 0;
    float max_speed = 0.0F;
    FollowHandle::SharedPtr handle;
    bool cancel_pending = false;
    std::optional<Reason> cancel_reason;
    // MonotonicSeconds() of the follower's last sign for this drive (goal sent or taken, feedback; 0: no goal out
    // yet) and the pose of its path it got to.
    double follower_sign = 0;
    uint32_t follower_index = 0;
    // kFollowOn: the drive this one takes the place of, until the follower took the path; ended once its result came.
    std::shared_ptr<Drive> before;
    bool ended = false;
    // The seq of that drive from then on, until its result came: only then the follower drives this path.
    std::optional<uint64_t> replaced;
    // One sent to take the place of another (kFollowOn): the pose it begins at.
    std::optional<uint32_t> on;
    // The poses of the follower's path at which a way around objects begins and the path goes on behind them.
    std::optional<std::pair<uint32_t, uint32_t>> around;
  };
  // Adds a pose of the plan (index in its path) to a path for the follower; not one on the pose before (false).
  static bool AddPose(FollowPath::Goal* goal, Drive* drive, const JobPose& p, uint8_t kind, size_t index);

  // The goal of calibration/run on its way or running; its number tells late answers apart.
  struct Calibration {
    bool active = false;
    uint64_t seq = 0;
    CalibrateHandle::SharedPtr handle;
    bool cancel_pending = false;
    // MonotonicSeconds() when the logic stopped it; the program has kCalibrationStopWaitS to confirm.
    double cancel_s = 0;
  };

  // The plan of the job's area on its way to the planner.
  // NOT_READY of the planner (no map yet after its start): asked again this often (s), for at most this long (s).
  static constexpr double kNotReadyRetryS = 2.0;
  static constexpr double kNotReadyMaxS = 60.0;
  // A question of the planner after NOT_READY: asked again at retry_at, no question on its way meanwhile, until
  // kNotReadyMaxS after the first.
  struct NotReadyRetry {
    double first = 0;
    double retry_at = 0;
    // Whether the answer at t is a NOT_READY to ask again for; then retry_at is set.
    bool Wait(const CoverageAnswer& answer, double t) {
      if (answer.success || answer.code != "NOT_READY" || t + kNotReadyRetryS - first > kNotReadyMaxS) return false;
      retry_at = t + kNotReadyRetryS;
      return true;
    }
  };
  struct JobPlan {
    bool active = false;
    uint64_t seq = 0;
    double sent = 0;
    int64_t request_id = 0;
    // Asked again after NOT_READY.
    std::string area_id;
    NotReadyRetry retry;
  };

  // The question for the ways to get unstuck (kStuckWays) on its way to the follower.
  struct StuckAsk {
    bool active = false;
    uint64_t seq = 0;
    double sent = 0;
    int64_t request_id = 0;
  };

  // The question for a way around objects ahead (kAheadWay) on its way to the planner, while the mower drives.
  struct AheadAsk {
    bool active = false;
    uint64_t seq = 0;
    double sent = 0;
    int64_t request_id = 0;
    // The number of the core for it, and the station it was asked with (StationRing).
    int id = 0;
    Ring station;
    double start_heading = 0;
  };

  // A cut of the job's plan on its way to the planner: where each path of it starts in its poses.
  struct JobCut {
    bool active = false;
    uint64_t seq = 0;
    double sent = 0;
    int64_t request_id = 0;
    std::vector<size_t> offsets;
  };

  // A mowing.plan request on its way to the planner.
  struct PendingPlan {
    std::string rpc_id;
    PlanQuestion question;
    double sent = 0;
    int64_t request_id = 0;
    NotReadyRetry retry;
  };
  // Sends the question of a mowing.plan. Called with the mutex held.
  void SendPlan(uint64_t seq, PendingPlan& pending);

  std::mutex mutex_;
  // Null without journal_dir.
  mowbite_journal::Journal* journal_;
  mowbite_journal::Journaled<LogicCore> core_;
  mowbite_journal::JournalWatch journal_watch_;
  rclcpp::TimerBase::SharedPtr journal_timer_;
  // system.hold: <data_dir>/hold.json (empty without data_dir), its time on the monotonic clock, what logic/hold said
  // last and when mowbite/hold went out.
  std::string hold_path_;
  // The note of a way back of the data (data_store.py), empty without data_dir.
  std::string data_rollback_path_;
  // The restart hold: os-session.json, its record last written or queued, whether its last write failed, whether a
  // record that holds is surely on the disk; restart-hold.json (all empty without data_dir) and its text until written;
  // what the core was told cannot be written; the boot of this start and the event that waits for the bridge.
  std::string session_path_;
  bool drivers_off_ = false;
  std::optional<mowbite_hold::SessionRecord> session_;
  std::atomic<bool> session_failed_{false};
  bool session_holds_ = false;
  std::string restart_hold_path_;
  std::string hold_text_;
  std::atomic<bool> hold_failed_{false};
  std::string unwritable_told_;
  bool bridge_listens_ = false;
  std::string boot_id_;
  std::optional<RestartReport> restart_report_;
  // The lock of the drive-on over a restart: drive-on-lock.json (empty without data_dir), its text last queued and
  // whether its last write failed.
  std::string drive_on_path_;
  std::string drive_on_saved_;
  std::atomic<bool> drive_on_failed_{false};
  // The tries of docking: docking_history.jsonl (empty without data_dir), the version of the ring last queued and
  // whether its last write failed.
  std::string docking_history_path_;
  uint64_t docking_history_saved_ = 0;
  std::atomic<bool> docking_history_failed_{false};
  // What docking learned: docking_learned.json (empty without data_dir), as for the history.
  std::string dock_learner_path_;
  uint64_t dock_learner_saved_ = 0;
  std::atomic<bool> dock_learner_failed_{false};
  // sound/docking_tone of mowbite_sound for docking again after a lost contact.
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr docking_tone_sub_;
  // The alarm: alarm.json (empty without data_dir), the version last queued and whether its last write failed; the
  // frame of gps/datum and the last pose (x, y, accuracy m, monotonic s) for its position on logic/alarm, the text last
  // published there.
  std::string alarm_path_;
  // alarm.settings and params/alarm.json (empty without data_dir), whether its last write failed; the hours at the
  // facts they need, and what of them the core has.
  AlarmSettings alarm_settings_;
  std::string alarm_settings_path_;
  std::atomic<bool> alarm_settings_failed_{false};
  // The code at the buttons and alarm_code.json, and whether the mower has such buttons.
  AlarmCode alarm_code_;
  std::string alarm_code_path_;
  std::atomic<bool> alarm_code_failed_{false};
  bool has_buttons_ = false;
  std::unique_ptr<mowbite_time::QuietSource> alarm_hours_;
  mowbite_time::QuietClock alarm_clock_;
  bool alarm_within_hours_ = true;
  uint64_t alarm_saved_ = 0;
  std::atomic<bool> alarm_failed_{false};
  std::optional<mowbite_gnss::LocalFrame> frame_;
  // The last position of the GNSS receiver, of any solution, and when the core got one without RTK fixed.
  struct AlarmFix {
    double x = 0;
    double y = 0;
    float accuracy = 0;
    double t = 0;
  };
  std::optional<AlarmFix> alarm_fix_;
  double rough_told_ = 0;
  std::string alarm_published_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr alarm_pub_;
  rclcpp::TimerBase::SharedPtr alarm_timer_;
  // The new defaults of settings: params/new_defaults.json (empty without data_dir), its text last queued and whether
  // its last write failed, the areas on the map (none before map/status), whether the clock is safe, and
  // logic/setting_notices with the text last published there.
  NewDefaults new_defaults_;
  std::string new_defaults_path_;
  std::string new_defaults_saved_;
  std::atomic<bool> new_defaults_failed_{false};
  std::optional<uint32_t> map_areas_;
  bool clock_ok_ = false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr notices_pub_;
  std::string notices_published_;
  // os-session.json and checkpoint.json after the start; null without data_dir and during the stop.
  std::unique_ptr<mowbite_hold::FileWriter> writer_;
  mowbite_hold::HoldTimer hold_;
  std::optional<int64_t> published_hold_;
  bool hold_mirror_due_ = true;
  double hold_mirrored_s_ = 0;
  Geometry geometry_;
  // calibration/result: the last result of the calibration program, null before one.
  json calibration_result_;
  Drive drive_;
  JobPlan job_plan_;
  JobCut job_cut_;
  StuckAsk stuck_ask_;
  AheadAsk ahead_ask_;
  std::string data_dir_;
  LogicParams logic_params_;
  // params/mower_logic.json in data_dir, empty without one, and whether the last write of the writer failed.
  std::string logic_params_path_;
  std::atomic<bool> logic_params_failed_{false};
  double blade_lease_s_ = 1.0;
  double blade_renew_s_ = 0.5;
  float blade_lease_max_s_ = 0;
  // max_linear_speed of hw/capabilities (m/s).
  double max_linear_ = 0;
  // The safety measurement: the date of hw/capabilities (none until they came), the lock of the setup program in
  // data_dir, and what the core was told last.
  std::optional<std::string> safety_date_;
  bool charge_stop_ = false;
  std::unique_ptr<mowbite_hold::SafetyLockWatch> lock_watch_;
  std::unique_ptr<mowbite_hold::FirmwareHoldWatch> firmware_watch_;
  std::optional<bool> safety_told_;
  // Height range of hw/capabilities, none until they came; the height of the blade's run, taken at its start.
  bool blade_height_control_ = false;
  uint16_t blade_height_min_mm_ = 0;
  uint16_t blade_height_max_mm_ = 0;
  uint16_t blade_height_mm_ = 0;
  // rain_sensor of hw/capabilities, unknown until they came; whether the useless rain_mode was told.
  std::optional<bool> rain_sensor_;
  bool rain_told_ = false;
  bool blade_on_requested_ = false;
  double blade_sent_s_ = 0;
  // blade_on of the last hw/status.
  bool blade_reported_on_ = false;
  // latch_count of the last hw/status.
  uint32_t latch_count_ = 0;
  // The blade a setup step asks for in its setup/motion: speed, height, lease (0: the defaults); and whether its one
  // lease without renewal went out.
  uint8_t setup_blade_percent_ = 0;
  uint16_t setup_blade_height_mm_ = 0;
  double setup_blade_lease_s_ = 0;
  bool blade_once_sent_ = false;
  uint64_t drive_seq_ = 0;
  double transit_max_outside_ = 0.3;
  MowingPlanner planner_;
  std::map<uint64_t, PendingPlan> pending_plans_;
  uint64_t plan_seq_ = 0;
  double plan_timeout_s_ = 30.0;
  double area_plan_timeout_s_ = 30.0;
  // MonotonicSeconds() of the last hw/status and localization/pose: a step of the system clock moves no limit.
  std::optional<double> last_hw_;
  std::optional<double> last_pose_;
  // The 100 ms timer judges the signs of life, not right after this node stood still; hw/status and the pose past
  // their timeout as it last judged them.
  mowbite_watch::TickGap fast_gap_{0.3};
  bool hw_late_ = true;
  bool pose_late_ = true;
  double hw_timeout_s_;
  double pose_timeout_s_;
  double follower_timeout_s_ = 2.0;
  double map_edit_timeout_s_;
  // The map edit on its way: when it went out, its request, and a number that tells a late answer apart.
  std::optional<double> edit_sent_;
  std::optional<int64_t> edit_request_id_;
  // by of recorded_body, and the change of it on its way to the map like the edit above.
  std::string recorded_by_;
  std::optional<double> body_sent_;
  std::optional<int64_t> body_request_id_;
  uint64_t body_seq_ = 0;
  // The release asked of S2, under mutex_.
  std::optional<double> release_sent_;
  // ids of the emergency.reset calls that wait for the outcome, and the count of outcomes when the first came.
  std::vector<std::string> release_rpc_ids_;
  uint64_t release_seq_ = 0;
  int64_t release_request_id_ = 0;
  bool edit_is_dock_ = false;
  uint64_t edit_seq_ = 0;
  // keep_out/json as it was sent last, with since on the clock of the circles; none before the first.
  std::optional<std::string> keep_out_sent_;
  // The reference check on its way to the localization, and the drive request that waits for it and for undocking.
  std::optional<double> dock_check_sent_;
  int64_t dock_check_request_id_ = 0;
  uint64_t dock_check_seq_ = 0;
  double dock_check_timeout_s_ = 2.0;
  // The same for localization/start_at_contacts.
  std::optional<double> dock_pose_start_sent_;
  int64_t dock_pose_start_id_ = 0;
  uint64_t dock_pose_start_seq_ = 0;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr dock_pose_start_client_;
  struct DockDrive {
    std::shared_ptr<rmw_request_id_t> header;
    mowbite_msgs::srv::DriveTo::Request request;
  };
  std::optional<DockDrive> dock_drive_;
  // Charging off on its way to the driver before undocking.
  std::optional<double> charge_sent_;
  int64_t charge_request_id_ = 0;
  uint64_t charge_seq_ = 0;
  double charge_timeout_s_ = 2.0;

  rclcpp::Publisher<mowbite_msgs::msg::RobotState>::SharedPtr robot_state_pub_;
  // State, sub-state, starting, whether it is announced, standby and waking_for.
  using StateKey = std::tuple<std::string, std::string, bool, bool, std::string, std::string>;
  static StateKey KeyOf(const RobotStateData& s) {
    return {s.state, s.sub_state, s.starting, s.announced.has_value(), s.standby, s.waking_for};
  }
  // Of the last robot_state sent.
  std::optional<StateKey> sent_state_;
  rclcpp::Publisher<mowbite_msgs::msg::ActionList>::SharedPtr actions_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SensorSpec>::SharedPtr sensor_info_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SensorValue>::SharedPtr sensor_value_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::ReasonChange>::SharedPtr reason_change_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr logic_params_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr geometry_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::GpsLimits>::SharedPtr gps_limits_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr idle_pub_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr hold_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr data_rollback_pub_;
  std::optional<bool> published_data_rollback_;
  std::optional<bool> published_idle_;
  rclcpp::Publisher<mowbite_msgs::msg::DriveCommand>::SharedPtr drive_pub_;
  rclcpp::Client<mowbite_msgs::srv::SetEmergency>::SharedPtr emergency_client_;
  rclcpp::Client<mowbite_msgs::srv::SetBlade>::SharedPtr blade_client_;
  rclcpp::Client<mowbite_msgs::srv::AddArea>::SharedPtr add_area_client_;
  rclcpp::Client<mowbite_msgs::srv::SetRecordedBody>::SharedPtr recorded_body_client_;
  rclcpp::Client<mowbite_msgs::srv::SetDock>::SharedPtr set_dock_client_;
  rclcpp::Client<mowbite_msgs::srv::SetHeading>::SharedPtr set_heading_client_;
  rclcpp::Client<mowbite_msgs::srv::SetCharge>::SharedPtr charge_client_;
  rclcpp::Client<mowbite_planner_interfaces::srv::PlanCoverage>::SharedPtr plan_client_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcResponse>::SharedPtr rpc_response_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcError>::SharedPtr rpc_error_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcMethods>::SharedPtr rpc_methods_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcRequest>::SharedPtr rpc_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareStatus>::SharedPtr hw_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::SafetyStatus>::SharedPtr safety_sub_;
  RestStops rest_stops_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::GnssFix>::SharedPtr gnss_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::PositionJump>::SharedPtr jump_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ClockStatus>::SharedPtr clock_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr datum_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr wheel_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::MapStatus>::SharedPtr map_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr action_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr follower_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareCapabilities>::SharedPtr caps_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lock_unwritten_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ButtonEvent>::SharedPtr button_sub_;
  rclcpp::Client<PlanTransit>::SharedPtr transit_client_;
  rclcpp::Client<WaysOut>::SharedPtr ways_out_client_;
  rclcpp::Client<CutPlan>::SharedPtr cut_client_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp_action::Client<Calibrate>::SharedPtr calibration_client_;
  rclcpp::Subscription<mowbite_msgs::msg::CalibrationStatus>::SharedPtr calibration_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr calibration_result_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr calibration_cmd_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::SetupMotion>::SharedPtr setup_motion_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr setup_cmd_sub_;
  // The reason the last setup/motion was refused with, so that it is logged once.
  std::string setup_refusal_;
  // The goal of calibration/run, whether calibration.* is in rpc.methods, and the numbers of the goals.
  Calibration calibration_;
  bool calibration_offered_ = false;
  uint64_t calibration_seq_ = 0;
  rclcpp::Service<mowbite_msgs::srv::DriveTo>::SharedPtr drive_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_drive_srv_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr sensor_timer_;
  rclcpp::TimerBase::SharedPtr overlay_timer_;
  rclcpp::TimerBase::SharedPtr plan_timer_;
  rclcpp::TimerBase::SharedPtr blade_timer_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
  // The next start of the schedule (schedule/next_start, unix s, 0 none), under mutex_.
  int64_t next_start_ = 0;
  rclcpp::Publisher<mowbite_msgs::msg::RunStatus>::SharedPtr run_pub_;
  rclcpp::Service<mowbite_msgs::srv::StartRun>::SharedPtr start_run_srv_;
  rclcpp::Service<mowbite_msgs::srv::DropTasks>::SharedPtr drop_tasks_srv_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr next_start_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr released_sub_;
  // obstacle_mode_max of hw/capabilities, 0 until they came; the topics of the hold for obstacles.
  int obstacle_mode_max_ = 0;
  // obstacle_sensitivities of hw/capabilities and the level told last.
  std::vector<std::string> obstacle_sensitivities_;
  std::string obstacle_sensitivity_told_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr obstacle_sensitivity_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::ObstacleStatus>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ObstacleStatus>::SharedPtr local_obstacles_sub_;
  rclcpp::Publisher<mowbite_msgs::msg::DriveGate>::SharedPtr gate_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr watch_request_pub_;
  std::optional<double> watch_requested_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr standby_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr standby_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr watched_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr app_seen_sub_;
  // The last hw/standby and when it came.
  bool platform_rests_ = false;
  double rest_told_ = 0;
  // The last hw/standby_request and when; when an open app was told to the core.
  std::optional<std::pair<bool, double>> standby_told_;
  std::optional<double> app_seen_;
  rclcpp::Publisher<mowbite_msgs::msg::ObstacleAction>::SharedPtr obstacle_action_pub_;
  rclcpp::TimerBase::SharedPtr gate_timer_;
  // Docking by the dock marker: the requests and when the last went out, the measurements, the pose in the station
  // frame and the commands of the follower there.
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr marker_request_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::DockHint>::SharedPtr hint_pub_;
  std::optional<double> marker_requested_;
  rclcpp::TimerBase::SharedPtr marker_request_timer_;
  rclcpp::Subscription<mowbite_msgs::msg::DockMarker>::SharedPtr marker_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr dock_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr dock_cmd_sub_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_LOGIC_NODE_H
