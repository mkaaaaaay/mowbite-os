#ifndef MOWBITE_LOGIC_DOCKING_PART_H
#define MOWBITE_LOGIC_DOCKING_PART_H

#include <algorithm>
#include <optional>
#include <string>

#include "mowbite_logic/core_access.h"
#include "mowbite_logic/dock_learner.h"
#include "mowbite_logic/docking_history.h"

namespace mowbite_logic {

// DOCKING onto the station of the map or by the dock marker with the series of docking.test, the check of the charge
// on the contacts and the watch of the charge in IDLE (logic_docking.cpp, logic_marker.cpp, logic_charge.cpp). The
// calls are those of LogicCore with the same names.
class DockingPart {
 public:
  DockingPart(const ChargeConfig& charge, const MarkerConfig& marker) : marker_(marker), charge_watch_(charge) {}

  void SetTurningRadius(double radius);
  Reason ApproachProblem(CoreFacts core) const;
  // DOCK_OUTSIDE_AREAS once the station or the approach point lies outside of the drivable areas, again only after
  // they fit or the other one is outside.
  void CheckDockInAreas(CoreAccess core);
  Reason DockingProblem(CoreFacts core) const;
  Reason StartDocking(CoreAccess core);
  void BeginDocking(CoreAccess core);
  std::optional<DockingLeg> TakeDockingLeg(CoreAccess core);
  void OnDockingContact(CoreAccess core);
  void OnDockingLegEnded(CoreAccess core, LegEnd end, const Reason& reason);
  // Only while out_after_charge_off() holds the way out; OnChargeOff checks it.
  void DockingChargeOff(CoreAccess core, bool ok, const std::string& message);
  // DOCKING_RETRY and the next try, or DOCKING_FAILED and IDLE (also when last). A copy: why may be the failure kept.
  void CountDockingFailure(CoreAccess core, Reason why, bool last = false);
  void WaitForDockingGps(CoreAccess core);
  void LoseDockingPosition(CoreAccess core, const Reason& reason);
  void TickDocking(CoreAccess core, double now_s);
  // Stops the leg on its way, if any.
  void CancelDockingLeg(CoreAccess core, const Reason& why);
  // IDLE; a leg on its way stops with why.
  void EndDocking(CoreAccess core, const Reason& why);
  bool MarkerSource(CoreFacts core) const;
  bool Guided(CoreFacts core) const;
  bool MarkerWanted(CoreFacts core) const;
  std::optional<DockStartHint> StartHint(CoreFacts core) const;
  bool DockFollowerActive(CoreFacts core) const;
  // Docking asks for the marker once the map puts the mower within kMarkerRequestDistance of the approach point.
  void WatchMarkerNear(CoreFacts core);
  void OnDockMarker(CoreFacts core, const DockMarkerSample& sample);
  void OnDockPose(CoreAccess core, const DockPoseSample& pose);
  void AgeDockPose(double now_s) {
    marker_clock_ = std::max(marker_clock_, now_s);
  }
  // runs 1 to 10: with more than one a series (runs above 1): after each DOCKED out to the start of the line in the
  // station frame and docking again, every run ends with DOCKING_TEST_RUN, the first failure ends the series.
  Reason StartDockingTest(CoreAccess core, const Reason& node_problem, int runs);
  // IDLE on the contacts: DOCKED once the charge is confirmed there, CHARGING_LOST when it stops (ChargeWatch).
  void WatchCharge(CoreAccess core);
  ChargeWatch& charge_watch() {
    return charge_watch_;
  }
  const std::optional<DockingLeg>& out_after_charge_off() const {
    return docking_out_after_charge_off_;
  }
  DockingLeg::Kind last_kind() const {
    return docking_last_kind_;
  }
  // A leg in the map on its way, not stopped at a first contact: the follower drives it.
  bool MapLegActive() const {
    return docking_leg_ && docking_leg_frame_ == LegFrame::kMap && !docking_hold_;
  }
  // A leg in the map on its way, waiting for its contact to settle, or due.
  bool MapLeg() const {
    return ((docking_leg_ || settling_) && docking_leg_frame_ == LegFrame::kMap) ||
           (docking_leg_due_ && docking_leg_due_->frame == LegFrame::kMap);
  }
  // A leg over the drivable areas to the point in front of the station (approach, direct) on its way or due.
  bool TowardsStation() const;
  // The leg the hold for obstacles stops, on its way (not stopped at a first contact) or due: which way it drives,
  // and whether only persons and animals hold it, as on every leg but the approach and the direct one, near the
  // station, which is an object itself.
  struct ObstacleLeg {
    bool reverse = false;
    bool living_only = false;
  };
  std::optional<ObstacleLeg> ObstacleLegNow() const;
  // The leg on its way, not stopped at a first contact.
  bool LegActive() const {
    return docking_leg_ && !docking_hold_;
  }
  // The hold for obstacles: the leg stops and docking waits, without a timeout; once the hold ends the try goes on
  // from where the mower stands.
  void ObstacleHold(CoreAccess core, bool hold, const Reason& why);
  // The watch sensors are asked while docking wants the marker, and on every leg but the approach and the direct
  // one or one backwards, with obstacle_mode show or more.
  bool WatchWanted(CoreFacts core) const;
  // From the first ask on, a leg backwards waits for the watch sensors up to watch_wait (TakeDockingLeg).
  void TickWatch(CoreFacts core, double now_s);
  bool obstacle_wait() const {
    return docking_obstacle_wait_;
  }
  DockingHistory& history() {
    return history_;
  }
  const DockingHistory& history() const {
    return history_;
  }
  // What docking by the position learned at the station (D4, D8) and the losses of the contact there (D10).
  DockLearner& learner() {
    return learner_;
  }
  const DockLearner& learner() const {
    return learner_;
  }
  // docking_learning of params.set: off, nothing is learned or used; the history goes on.
  void SetLearning(bool on) {
    learning_ = on;
  }
  bool learning() const {
    return learning_;
  }
  // The answer of docking.learned.
  json Learned() const;
  // docking.learned_reset, a station recorded anew or another map.
  void ResetLearned() {
    learner_.Reset();
  }
  // A call of the app that changes something: no docking again by itself in this stay on the station (D5).
  void OnAppAction() {
    stay_.disturbed = true;
  }
  // After CHARGING_LOST for the contact in IDLE (D5): DOCKING with CONTACT_LOST where RedockProblem finds nothing.
  void Redock(CoreAccess core);

 private:
  // Back to the approach point and along the line again instead of a failed try (D3 gate, D9 runup), at most
  // kMaxRealigns in a docking; false when none is left.
  bool Realign(CoreAccess core, const char* cause, const std::string& text);
  // D9 on the line and the contact stretch before the contact: no way along it or a wheel current over the limit.
  void TickRunup(CoreAccess core, double now_s);
  // D8 (b): the fix went on the contact stretch, its end moved by the learned odometry offset, once a try.
  void TickOdometry(CoreAccess core);
  // The station of the map, moved by what was learned while learning is on and the try goes by the position.
  DockPose StationForDocking(CoreFacts core) const;
  // What a confirmed docking teaches (D4, D8) and the check of the contacts (D10), at Docked().
  void Learn(CoreAccess core);
  void CheckContacts(CoreAccess core);
  // The learned values a try uses, for its record; null without any.
  json Learned(CoreFacts core) const;
  // A confirmed charge on the station (DOCKED), by_docking: at the end of docking, else by the watch in IDLE.
  void BeginStay(CoreFacts core, bool by_docking);
  // D5: after CHARGING_LOST for the contact in IDLE, docking once more onto the contacts where nothing stands against.
  std::string RedockProblem(CoreFacts core) const;
  void TickRedock(CoreAccess core, double now_s);
  // The reason of the last DOCK_OUTSIDE_AREAS while it holds, empty while the station fits.
  std::string dock_outside_;
  // Docking with the current settings onto the station of the map, the line within marker_range where Guided; in
  // docking.test onto the station of the marker.
  DockingSequence NewDocking(CoreFacts core) const;
  // The first leg of the next try from where the mower stands, or the wait for a good position.
  void NextDockingTry(CoreAccess core);
  // Busy, hold, no charge contacts, on the contacts already, unsafe: what refuses docking.start and docking.test.
  Reason DockStartProblem(CoreFacts core) const;
  bool Series() const {
    return docking_test_ && test_runs_ > 1;
  }
  // The run of the series ends: DOCKING_TEST_RUN, ok without a reason; nothing without an open run.
  void TestRunEnded(CoreAccess core, const Reason& why);
  // After a DOCKED of the series: out of the station to the start of the line for the next run, charging off first;
  // without a good pose of the marker the series ends.
  void DriveOutForNextRun(CoreAccess core);
  // Docking by the marker (logic_marker.cpp): the next try in the station frame or the sight; a failed try, which
  // drives out only with a good pose of the marker; the waits; why the mower may not go on at the gate (also by the
  // map); a try failed by the marker; the end.
  void NextMarkerTry(CoreAccess core);
  // At the approach point of a try that may use the marker: its sight. Where the source cannot measure under prefer:
  // the try by the position, with DOCKING_WITHOUT_MARKER.
  void ChooseGuide(CoreAccess core);
  void DockByPosition(CoreAccess core);
  // The legs of the try: in the station frame by the marker, else in the map.
  const DockingSequence& Legs() const;
  // Why the station by the marker does not fit the one of the map (gate: also the heading), empty if it does or there
  // is no good position to compare; in docking.test only told.
  std::string MarkerMapCheck(CoreAccess core, bool gate);
  // From beside the start of the line by the marker away from the station along it and onto it, once per try. False
  // where the marker or the place leaves no room for it.
  bool RealignByMarker(CoreAccess core, const DockPoseSample& p);
  void WaitForMarker(CoreAccess core, bool sight);
  void MarkerTryFailed(CoreAccess core, const Reason& why);
  void TickMarkerDocking(CoreAccess core, double now_s);
  Reason GateProblem(CoreAccess core, GateMiss* miss = nullptr);
  void MarkerFailed(CoreAccess core, const std::string& cause, const std::string& text);
  // Why the marker is unavailable: no dock camera runs, or it cannot measure.
  const char* UnavailableText() const;
  void EndMarkerDocking();
  // The limit for a pose from the dock marker at (x, y) in the station frame.
  double MarkerAccuracyLimit(CoreFacts core, double x, double y) const;
  bool DockPoseGood(CoreFacts core) const;
  bool SightDone(CoreFacts core) const;
  // marker or position, for the events of docking.
  const char* Guide() const;
  // A try failed: counted at once, or once the mower drove out to the approach point when it stands on the line.
  void DockingTryFailed(CoreAccess core, const Reason& why);
  // The contact of before still reported after the way out: no check of the charge; the try fails once it stays.
  bool StaleContact(CoreAccess core);
  // The leg that ended while its first contact settled, judged once that one is confirmed, gone or not settling.
  void SettleContact(CoreAccess core);
  void JudgeLegEnd(CoreAccess core, DockingLeg::Kind kind, LegEnd end, const Reason& reason, bool realign_out = false);
  // The planner gave no answer for the approach of a try: the straight way, or the try failed.
  void DockingWithoutPlanner(CoreAccess core, const Reason& silent);
  // The follower refused the first turn of the approach (OUTSIDE): true when a leg to get free is due, else the try
  // failed for it (approach_failed with cause OUTSIDE); how that leg ended.
  bool GetFree(CoreAccess core, Reason* why);
  void OnWayOutEnded(CoreAccess core, LegEnd end, const Reason& reason);
  void TurnFailed(CoreAccess core, const Reason& why);
  // The leg for the node; a way out from the contacts waits until charging is off, where the driver can stop it.
  void SetDockingLeg(CoreAccess core, DockingLeg leg);
  // Once the docking switched charging off: allowed again after the way out and when docking ends.
  void AllowChargeAgain(CoreAccess core);
  // The check of the charge from the debounced contact on, its samples and how it ended.
  void BeginChargeCheck(CoreAccess core);
  ChargeSample ChargeSampleNow(CoreFacts core) const;
  void OnChargeResult(CoreAccess core, ChargeCheck::Result result);
  void ChargingLost(CoreAccess core, const Reason& why);
  // The contact went in IDLE: a loss for the contacts (D10) and docking again (D5).
  void ContactLost(CoreAccess core);
  void Docked(CoreAccess core);
  // The record of the try (history_): opened once per try, its gate, RTK at the approach point and the gate, its first
  // contact and the confirmed charge, closed with the result.
  void OpenTry(CoreFacts core);
  void CloseTry(const std::string& result, const std::string& reason);
  void NoteRtk(CoreFacts core, const char* where);
  void NoteGate(CoreFacts core, double across, double heading_off, float accuracy);
  void NoteContact(CoreFacts core);
  void NoteCharge(CoreFacts core, double current);

  // Docking: its tries, the leg due for the node and the kind of the one on its way (and of the last one), stopped at a
  // first contact, a failed try waiting for the mower to drive out, and the wait for a good position.
  DockingSequence docking_;
  std::optional<DockingLeg> docking_leg_due_;
  std::optional<DockingLeg::Kind> docking_leg_;
  bool docking_leg_reverse_ = false;
  // The leg the hold for obstacles stopped while docking waits.
  ObstacleLeg obstacle_wait_leg_;
  // When this docking first asked the watch sensors, whether a leg backwards waited for them up to watch_wait, and
  // whether it told of one without them.
  std::optional<double> watch_since_;
  bool watch_waited_ = false;
  bool watch_told_ = false;
  DockingLeg::Kind docking_last_kind_ = DockingLeg::Kind::kApproach;
  bool docking_hold_ = false;
  // A leg onto the station that ended while the driver had not confirmed its contact yet, since when.
  struct SettlingLeg {
    DockingLeg::Kind kind;
    LegEnd end;
    Reason reason;
    double since;
  };
  std::optional<SettlingLeg> settling_;
  std::optional<Reason> docking_failure_;
  bool docking_gps_wait_ = false;
  // RTK float at the gate was waited for once in this try.
  bool gate_float_waited_ = false;
  // Where a leg lost the position, and how often there in this try.
  std::optional<Point2> docking_lost_at_;
  int docking_lost_times_ = 0;
  bool docking_obstacle_wait_ = false;
  std::optional<double> docking_gps_since_;
  std::optional<double> docking_gps_good_since_;
  // The check of the charge on the contacts and whether it ran in this try; the way out kept until charging is off;
  // whether this docking switched charging off (stopped once the driver confirmed it) and has to allow it again.
  std::optional<ChargeCheck> docking_charge_;
  bool docking_checked_ = false;
  std::optional<DockingLeg> docking_out_after_charge_off_;
  bool docking_charge_touched_ = false;
  bool docking_charge_stopped_ = false;
  // Since when the contact of before is still reported after the way out: it counts only once it went away.
  std::optional<double> stale_contact_since_;
  // Getting free for the turn at the start of the approach: its reason, since when a leg backwards waits for the watch
  // sensors and whether it waited up to watch_wait; the tries at the place so far in this docking.
  struct WayOut {
    Reason why;
    std::optional<double> watch_since;
    bool waited = false;
  };
  std::optional<WayOut> way_out_;
  std::optional<EscapeTries> escape_tries_;
  // Why the planner gave no way for the try that drives straight, and the turning circle of the body for its check.
  std::string docking_direct_cause_;
  double turning_radius_ = 0;
  // Docking by the marker: this docking, the test, whether a leg went out, whether the scale of the marker failed (no
  // drive by it then), whether the next wait is a sight, what the marker told, and the latest monotonic s of it.
  bool marker_docking_ = false;
  bool docking_test_ = false;
  // The series of docking.test: its runs, the one on its way (from the drive out on), whether its event is due, and
  // whether the drive out of the station leads to the next run.
  int test_runs_ = 0;
  int test_run_ = 0;
  bool test_run_open_ = false;
  bool test_next_run_ = false;
  // m along the line from its start where run 1 began: the drive out for the next run ends there, where the marker
  // gave a direction.
  double test_start_along_ = 0.0;
  bool marker_started_ = false;
  // The try backed off from beside the start of the line by the marker already, and once from the end of the line.
  bool realigned_ = false;
  bool nudged_ = false;
  bool marker_untrusted_ = false;
  bool marker_sight_ = false;
  // The legs in the station frame; the try chose the marker or the position; docking asks for the marker; the frame of
  // the leg on its way.
  DockingSequence marker_legs_;
  bool try_by_marker_ = false;
  bool try_by_position_ = false;
  bool marker_near_ = false;
  LegFrame docking_leg_frame_ = LegFrame::kMap;
  MarkerWatch marker_;
  double marker_clock_ = 0;
  // Whether charging is confirmed on the station, and its loss.
  ChargeWatch charge_watch_;
  // The tries so far; s of the hardware status when the open try passed the gate and first had a contact.
  DockingHistory history_;
  std::optional<double> try_gate_s_;
  std::optional<double> try_contact_s_;
  // What was learned, whether it is used; the corrections of this docking (D3, D9) and whether the way out to the
  // approach point is one.
  DockLearner learner_;
  bool learning_ = true;
  int realigns_ = 0;
  bool realign_out_ = false;
  // D9 on the leg on its way: where it began along the line, whether it got going, the last progress and since when a
  // wheel current is over the limit; the end of the leg along the line.
  struct Runup {
    std::optional<double> start;
    bool moving = false;
    double anchor_s = 0;
    double anchor_along = 0;
    std::optional<double> current_since;
    double end_along = 0;
  };
  Runup runup_;
  // D8: the first raw contact of the try in the frame of the recorded station and whether RTK was fixed then and at
  // the gate; the end of the contact leg moved for the odometry.
  std::optional<double> contact_along_;
  bool contact_fixed_ = false;
  bool gate_fixed_ = false;
  bool odometry_moved_ = false;
  // D5: the stay on the station since DOCKED: where the mower stood, whether anything happened since (emergency, lift,
  // a call of the app) and whether it docked again once already; the docking again and since when its tone plays.
  struct Stay {
    std::optional<Point2> docked_at;
    bool disturbed = false;
    bool redocked = false;
  };
  Stay stay_;
  bool redock_ = false;
  std::optional<double> redock_since_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_DOCKING_PART_H
