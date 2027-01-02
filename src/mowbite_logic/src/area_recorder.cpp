#include "mowbite_logic/area_recorder.h"

#include <algorithm>
#include <cmath>

namespace mowbite_logic {

namespace {

// Indices into Actions().
enum ActionIndex {
  kStartRecording,
  kStopRecording,
  kFinishNavigationArea,
  kFinishMowingArea,
  kExitRecordingMode,
  kFinishDiscard,
  kRecordDock,
  kAutoPointsEnable,
  kAutoPointsDisable,
  kCollectPoint,
  kStartManualMowing,
  kStopManualMowing,
  kUndoPoints,
  kActionCount
};

Reason NoPosition() {
  return Reason("NO_POSITION", "No position");
}

Reason NoHeading(const std::string& what) {
  return Reason("NO_HEADING", "The heading is not aligned yet, drive straight for a few metres first: without it " +
                                  what + " may be off by the antenna offset");
}

// > 0: c lies left of the line from a to b.
double Cross(const Point2& a, const Point2& b, const Point2& c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// Within rounding a point lies on the line (m²) and on a segment (m), so that points of one straight line never cross
// and an end on an edge stays on it.
constexpr double kOnTheLine = 1e-12;
constexpr double kOnTheSegment = 1e-9;

// c lies on the segment from a to b, given the three are on one line.
bool Within(const Point2& a, const Point2& b, const Point2& c) {
  return std::min(a.x, b.x) - kOnTheSegment <= c.x && c.x <= std::max(a.x, b.x) + kOnTheSegment &&
         std::min(a.y, b.y) - kOnTheSegment <= c.y && c.y <= std::max(a.y, b.y) + kOnTheSegment;
}

int Side(double cross) {
  return (cross > kOnTheLine) - (cross < -kOnTheLine);
}

}  // namespace

bool SegmentsTouch(const Point2& a, const Point2& b, const Point2& c, const Point2& d) {
  const int d1 = Side(Cross(a, b, c));
  const int d2 = Side(Cross(a, b, d));
  const int d3 = Side(Cross(c, d, a));
  const int d4 = Side(Cross(c, d, b));
  if (d1 * d2 < 0 && d3 * d4 < 0) return true;
  // An end on the other segment counts as touching.
  if (d1 == 0 && Within(a, b, c)) return true;
  if (d2 == 0 && Within(a, b, d)) return true;
  if (d3 == 0 && Within(c, d, a)) return true;
  if (d4 == 0 && Within(c, d, b)) return true;
  return false;
}

namespace {

// The same point within a micrometre: a crossing at a corner of the ring.
bool Same(const Point2& a, const Point2& b) {
  return Distance(a, b) < 1e-6;
}

// Where the segments from a to b and from c to d meet, given they touch; on a common line an end inside the other.
Point2 Meeting(const Point2& a, const Point2& b, const Point2& c, const Point2& d) {
  const Point2 along{b.x - a.x, b.y - a.y};
  const double denominator = along.x * (d.y - c.y) - along.y * (d.x - c.x);
  if (denominator != 0) {
    const double share = Cross(c, d, a) / denominator;
    return {a.x + share * along.x, a.y + share * along.y};
  }
  if (Within(a, b, c)) return c;
  if (Within(a, b, d)) return d;
  return a;
}

// Path along the ring from point first to point last.
double PathLength(const Ring& ring, size_t first, size_t last) {
  double length = 0;
  for (size_t k = first; k < last; k++) length += Distance(ring[k], ring[k + 1]);
  return length;
}

// A closing edge shorter than this has no direction of its own (m).
constexpr double kClosingPoint = 0.001;

// Into [-pi, pi].
double Wrap(double angle) {
  return std::remainder(angle, 2 * M_PI);
}

double Direction(const Point2& from, const Point2& to) {
  return std::atan2(to.y - from.y, to.x - from.x);
}

}  // namespace

std::string DrivenProblem(const Ring& track, const std::vector<PointMark>& marks, bool crossed) {
  const size_t n = track.size();
  // A track of fewer points or without a mark for each cannot show it was driven.
  if (n < 3 || marks.size() != n) return "INTERRUPTED";
  for (const auto& mark : marks) {
    if (!mark.automatic) return "MANUAL_POINT";
  }
  for (size_t k = 1; k < n; k++) {
    if (!marks[k].joined) return "INTERRUPTED";
  }
  // Without a crossing the closing edge was not driven: it counts up to the length of a driven edge. Past a steeper
  // crossing the body would turn beyond the track.
  if (!crossed && Distance(track[n - 1], track[0]) > RecorderConfig::kMaxDrivenEdge) return "CLOSING";
  const double closing_turn = Wrap(Direction(track[0], track[1]) - Direction(track[n - 2], track[n - 1]));
  if (crossed && std::fabs(closing_turn) > RecorderConfig::kMaxClosingTurn) return "CLOSING";
  // Edge k runs from point k to point k + 1.
  for (size_t k = 0; k + 1 < n; k++) {
    if (Distance(track[k], track[k + 1]) > RecorderConfig::kMaxDrivenEdge) return "GAP";
  }
  for (size_t k = 0; k + 1 < n; k++) {
    const double from = marks[k].heading;
    const double turn = Wrap(marks[k + 1].heading - from);
    const double middle = from + turn / 2;
    const double allowed = std::fabs(turn) / 2 + RecorderConfig::kDirectionAllowance;
    if (std::fabs(Wrap(Direction(track[k], track[k + 1]) - middle)) > allowed) return "DIRECTION";
  }
  // The turn at point k, from edge k - 1 to edge k.
  for (size_t k = 1; k + 1 < n; k++) {
    const double in = Direction(track[k - 1], track[k]);
    const double out = Direction(track[k], track[k + 1]);
    if (std::fabs(Wrap(out - in)) > RecorderConfig::kMaxDrivenTurn) return "SHARP_TURN";
  }
  // Without a crossing the closing edge counts as driven, so the turns into it and out of it as well.
  if (!crossed && Distance(track[n - 1], track[0]) > kClosingPoint) {
    const double closing = Direction(track[n - 1], track[0]);
    if (std::fabs(Wrap(closing - Direction(track[n - 2], track[n - 1]))) > RecorderConfig::kMaxDrivenTurn ||
        std::fabs(Wrap(Direction(track[0], track[1]) - closing)) > RecorderConfig::kMaxDrivenTurn) {
      return "SHARP_TURN";
    }
  }
  return "";
}

double RingArea(const Ring& ring) {
  double twice = 0;
  for (size_t i = 0; i < ring.size(); i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % ring.size()];
    twice += a.x * b.y - b.x * a.y;
  }
  return std::fabs(twice) / 2;
}

bool SelfIntersects(const Ring& ring) {
  const size_t n = ring.size();
  if (n < 4) return false;
  for (size_t i = 0; i < n; i++) {
    for (size_t j = i + 2; j < n; j++) {
      // The last segment ends where the first begins.
      if (i == 0 && j == n - 1) continue;
      if (SegmentsTouch(ring[i], ring[i + 1], ring[j], ring[(j + 1) % n])) return true;
    }
  }
  return false;
}

std::optional<CutRing> CutOverhang(const Ring& ring, double max_cut) {
  const size_t n = ring.size();
  if (n < 4) return std::nullopt;
  // Only segments that begin within max_cut of the start (i) or end within max_cut of the end (j) can be cut at.
  size_t last_i = 0;
  double path = 0;
  while (last_i + 2 < n && (path += Distance(ring[last_i], ring[last_i + 1])) <= max_cut) last_i++;
  size_t first_j = n - 2;
  path = 0;
  while (first_j > 0 && (path += Distance(ring[first_j], ring[first_j + 1])) <= max_cut) first_j--;
  // Segment j runs from point j to j + 1; the first that meets an earlier one ends the loop, the latest of those
  // begins it.
  for (size_t j = std::max<size_t>(first_j, 2); j + 1 < n; j++) {
    for (size_t i = std::min(j - 1, last_i + 1); i-- > 0;) {
      if (!SegmentsTouch(ring[i], ring[i + 1], ring[j], ring[j + 1])) continue;
      const Point2 at = Meeting(ring[i], ring[i + 1], ring[j], ring[j + 1]);
      const double cut = PathLength(ring, 0, i) + Distance(ring[i], at) + Distance(at, ring[j + 1]) +
                         PathLength(ring, j + 1, n - 1);
      if (cut > max_cut) continue;
      CutRing out;
      out.first = i + 1;
      out.crossing_added = !Same(at, ring[i + 1]) && !Same(at, ring[j]);
      if (out.crossing_added) out.ring.push_back(at);
      out.ring.insert(out.ring.end(), ring.begin() + static_cast<std::ptrdiff_t>(i + 1),
                      ring.begin() + static_cast<std::ptrdiff_t>(j + 1));
      // A crossing on point i or j + 1 keeps that point as where the loop begins.
      const bool kept_end = Same(at, ring[i]) || Same(at, ring[j + 1]);
      out.dropped = n - (j - i) - (kept_end ? 1 : 0);
      return out;
    }
  }
  return std::nullopt;
}

Reason RingProblem(const Ring& ring, double min_area_m2) {
  if (ring.size() < 3) {
    return Reason("RING_FEW_POINTS", "Cannot close the ring: it needs at least 3 points, it has " +
                                         std::to_string(ring.size()))
        .With("points", ring.size())
        .With("limit", 3);
  }
  if (SelfIntersects(ring)) return Reason("RING_CROSSES_ITSELF", "Cannot close the ring: the line crosses itself");
  const double area = RingArea(ring);
  if (area < min_area_m2) {
    return Reason("RING_TOO_SMALL", "Cannot close the ring: it encloses only " + Metres(area) + " m², at least " +
                                        Metres(min_area_m2) + " needed")
        .With("area", area)
        .With("limit", min_area_m2);
  }
  return {};
}

AreaRecorder::AreaRecorder(const RecorderConfig& config) : config_(config) {}

const std::vector<AreaRecorder::ActionEntry>& AreaRecorder::Actions() {
  static const std::vector<ActionEntry> actions = {
      {"recording.ring_start", "start_recording", "Begin outline"},
      {"recording.ring_stop", "stop_recording", "End outline"},
      {"recording.save:nav", "finish_navigation_area", "Keep as navigation area"},
      {"recording.save:mow", "finish_mowing_area", "Keep as mowing area"},
      {"recording.exit", "exit_recording_mode", "Leave recording"},
      {"recording.discard", "finish_discard", "Drop outline"},
      {"recording.dock", "record_dock", "Mark the dock here"},
      {"recording.auto_points:on", "auto_point_collecting_enable", "Automatic points on"},
      {"recording.auto_points:off", "auto_point_collecting_disable", "Automatic points off"},
      {"recording.point", "collect_point", "Take a point here"},
      {"", "start_manual_mowing", "Manual blade on"},
      {"", "stop_manual_mowing", "Manual blade off"},
      {"recording.undo", "undo_points", "Undo points"}};
  return actions;
}

void AreaRecorder::Reset() {
  recording_ = false;
  current_.clear();
  marks_.clear();
  EndReversing();
  outline_.reset();
  obstacles_.clear();
  outline_driven_reason_.clear();
  obstacles_driven_reason_.clear();
  collect_requested_ = false;
  dock_first_.reset();
  way_in_.clear();
  contact_at_.reset();
  blocked_.clear();
  full_reported_ = false;
  actions_changed_ = true;
  overlay_changed_ = true;
}

AreaRecorder::Result AreaRecorder::Refuse(const std::string& action, const Reason& reason) {
  json details = {{"action", action}};
  PutReason(&details, "RECORDING_REFUSED", reason);
  events_.push_back({"RECORDING_REFUSED", std::move(details), ""});
  refusal_ = reason;
  return Result::kRefused;
}

AreaRecorder::Result AreaRecorder::OnAction(const std::string& id, Reason* why, double undo_meters) {
  refusal_ = Reason();
  trimmed_points_ = 0;
  const Result result = Act(id, undo_meters);
  if (why) *why = result == Result::kRefused ? refusal_ : Reason();
  return result;
}

AreaRecorder::Result AreaRecorder::Act(const std::string& id, double undo_meters) {
  const auto& actions = Actions();
  const auto it = std::find_if(actions.begin(), actions.end(),
                               [&id](const ActionEntry& entry) { return !id.empty() && entry.id == id; });
  if (it == actions.end() || it - actions.begin() == kExitRecordingMode) return Result::kUnknown;
  const size_t index = static_cast<size_t>(it - actions.begin());
  const std::string& name = it->name;
  // The edit on its way decides what comes next; the app shows no buttons until then.
  if (pending_) return Refuse(name, Reason("STILL_SAVING", "The last change of the map is still being saved"));
  if (!Enabled()[index]) return Result::kRefused;
  actions_changed_ = true;
  switch (index) {
    case kStartRecording:
      recording_ = true;
      current_.clear();
      marks_.clear();
      interrupted_ = false;
      EndReversing();
      wheel_back_ = 0;
      reverse_hinted_ = false;
      wheel_points_ = 0;
      collect_requested_ = false;
      // Every ring that meets the limit says so once.
      full_reported_ = false;
      // Off by points taken back, not by the user: a new ring drives on like the first.
      auto_points_ = auto_points_ || undo_stopped_;
      undo_stopped_ = false;
      notices_.push_back(outline_ ? "Recording an obstacle" : "Recording an outline");
      return Result::kDone;
    case kStopRecording: return CloseRing(name) ? Result::kDone : Result::kRefused;
    case kFinishNavigationArea: return Finish(name, "nav");
    case kFinishMowingArea: return Finish(name, "mow");
    case kFinishDiscard:
      notices_.push_back(dock_first_ ? "Discarded the first point of the docking station"
                                     : "Discarded the area being recorded");
      Reset();
      return Result::kDone;
    case kRecordDock: return RecordDock();
    case kAutoPointsEnable:
    case kAutoPointsDisable:
      auto_points_ = index == kAutoPointsEnable;
      undo_stopped_ = false;
      collect_requested_ = false;
      // A pause: the next point joins where the gap and the direction allow it.
      EndReversing();
      return Result::kDone;
    case kCollectPoint:
      if (!pose_) return Refuse(name, NoPosition());
      // The next pose, so the point is where the mower is now.
      collect_requested_ = true;
      return Result::kDone;
    case kUndoPoints:
      Undo(undo_meters);
      return Result::kDone;
    default: return Result::kRefused;
  }
}

void AreaRecorder::Undo(double meters) {
  const size_t before = current_.size();
  double taken = 0;
  while (!current_.empty() && taken < meters) {
    const Point2 last = current_.back();
    DropLastPoint();
    if (!current_.empty()) taken += Distance(current_.back(), last);
  }
  // Else the next pose puts a point where the mower stands; the user drives to the new end first.
  undo_stopped_ = undo_stopped_ || auto_points_;
  auto_points_ = false;
  // Taken back like reversing: the next point joins where the gap and the direction allow it.
  EndReversing();
  collect_requested_ = false;
  full_reported_ = false;
  overlay_changed_ = true;
  notices_.push_back("Took back " + std::to_string(before - current_.size()) + " points (" + Metres(taken) +
                     " m), automatic points are off");
}

bool AreaRecorder::CloseRing(const std::string& action) {
  if (current_.empty()) {
    notices_.push_back("Ended the ring without points");
  } else {
    Reason problem = RingProblem(current_, config_.min_area);
    std::optional<CutRing> cut;
    if (problem.code == "RING_CROSSES_ITSELF") cut = CutOverhang(current_, config_.max_overhang);
    const bool crossed = cut && RingProblem(cut->ring, config_.min_area).empty();
    std::string driven;
    if (crossed) {
      notices_.push_back("Cut off " + std::to_string(cut->dropped) + " points where the ring ran past its start");
      trimmed_points_ = cut->dropped;
      // The track from the point before the crossing to the first point past it, both edges at the crossing whole.
      const size_t kept = cut->ring.size() - (cut->crossing_added ? 1 : 0);
      const auto from = static_cast<std::ptrdiff_t>(cut->first - 1);
      const auto to = static_cast<std::ptrdiff_t>(cut->first + kept + 1);
      driven = DrivenProblem(Ring(current_.begin() + from, current_.begin() + to),
                             std::vector<PointMark>(marks_.begin() + from, marks_.begin() + to), true);
      current_ = std::move(cut->ring);
    } else if (!problem.empty()) {
      // The ring stays open: the mower can drive on, or take points back.
      Refuse(action, problem);
      return false;
    } else {
      driven = DrivenProblem(current_, marks_, false);
    }
    const size_t points = current_.size();
    if (outline_) {
      obstacles_.push_back(std::move(current_));
      obstacles_driven_reason_.push_back(driven);
    } else {
      outline_ = std::move(current_);
      outline_driven_reason_ = driven;
    }
    notices_.push_back("Closed the " + std::string(obstacles_.empty() ? "outline" : "obstacle") + " with " +
                       std::to_string(points) + " points, " +
                       (driven.empty() ? "driven forward without a break" : "not driven through (" + driven + ")"));
  }
  recording_ = false;
  current_.clear();
  marks_.clear();
  EndReversing();
  collect_requested_ = false;
  overlay_changed_ = true;
  return true;
}

AreaRecorder::Result AreaRecorder::Finish(const std::string& action, const std::string& type) {
  if (!map_writable_) return Refuse(action, map_reason_);
  if (recording_ && outline_ && current_.empty()) {
    // Saved without it the mower would drive, and mow, through what the user meant to leave out.
    return Refuse(action, Reason("RING_FEW_POINTS", "The obstacle has no points yet: drive around it, or end it first")
                              .With("points", 0)
                              .With("limit", 3));
  }
  if (recording_ && !CloseRing(action)) return Result::kRefused;
  if (!outline_) return Refuse(action, Reason("NO_OUTLINE", "No outline recorded"));
  MapEdit edit;
  edit.type = type;
  edit.outline = *outline_;
  edit.obstacles = obstacles_;
  edit.outline_driven_reason = outline_driven_reason_;
  edit.obstacles_driven_reason = obstacles_driven_reason_;
  pending_ = std::move(edit);
  edit_untaken_ = true;
  return Result::kDone;
}

bool AreaRecorder::DockPose() const {
  return pose_ && !pose_->rtk_float && pose_->heading_valid && pose_->accuracy <= config_.dock_position_accuracy;
}

void AreaRecorder::KeepWayIn() {
  if (!DockPose()) {
    way_in_.clear();
    return;
  }
  MarkContact();
  const Point2 here{pose_->x, pose_->y};
  // Standing on the contacts adds nothing but the noise of the position.
  if (AtContact(here)) return;
  if (!way_in_.empty() && Distance(way_in_.back(), here) < RecorderConfig::kWayInStep) return;
  way_in_.push_back(here);
  while (way_in_.size() > RecorderConfig::kWayInPoints || Distance(way_in_.front(), here) > RecorderConfig::kWayIn) {
    way_in_.pop_front();
  }
}

void AreaRecorder::SetDockContact(bool contact) {
  dock_contact_ = contact;
  if (!contact) contact_at_.reset();
  MarkContact();
}

void AreaRecorder::MarkContact() {
  if (dock_contact_ && !contact_at_ && DockPose()) contact_at_ = Point2{pose_->x, pose_->y};
}

bool AreaRecorder::AtContact(const Point2& here) const {
  return contact_at_ && Distance(*contact_at_, here) <= config_.min_dock_distance / 2;
}

double AreaRecorder::Onto(double heading) const {
  return config_.dock_backwards ? heading + M_PI : heading;
}

std::optional<Point2> AreaRecorder::StraightFrom(const Point2& here, double heading) const {
  const double onto = Onto(heading);
  std::optional<Point2> from;
  double reached = 0;
  for (size_t k = way_in_.size(); k-- > 0;) {
    const Point2& point = way_in_[k];
    const double distance = Distance(point, here);
    // Nearer again: the mower came back from there.
    if (distance < reached - RecorderConfig::kWayInStep) break;
    if (distance <= reached) continue;
    reached = distance;
    if (std::fabs(Wrap(Direction(point, here) - onto)) > RecorderConfig::kWayInTurn) continue;
    const bool straight = std::all_of(way_in_.begin() + static_cast<std::ptrdiff_t>(k), way_in_.end(),
                                      [&](const Point2& p) {
      const double aside = ((here.x - point.x) * (p.y - point.y) - (here.y - point.y) * (p.x - point.x)) / distance;
      return std::fabs(aside) <= RecorderConfig::kWayInAside;
    });
    if (straight) from = point;
  }
  return from;
}

// Like OpenMower: a point in front of the station, then one on the contacts; the way between them is the heading.
// Both are base_link, which is only where the mower is with a valid heading; the second one only with the contact.
// Pressed on the contacts without a first point, or with one the mower does not stand in line with, the way in stands
// for it; one pressed on the way out is the first.
AreaRecorder::Result AreaRecorder::RecordDock() {
  const std::string action = "record_dock";
  if (!map_writable_) return Refuse(action, map_reason_);
  if (!pose_) return Refuse(action, NoPosition());
  // As exact as docking needs it: a station recorded worse puts the marker beside it (MARKER_MISMATCH).
  if (pose_->rtk_float || !(pose_->accuracy <= config_.dock_position_accuracy)) {
    return Refuse(action, Reason("POSITION_ACCURACY", "Position accuracy " + Metres(pose_->accuracy) +
                                                          (pose_->rtk_float ? " m from RTK float" : " m") +
                                                          ", the docking station needs RTK fixed with " +
                                                          Metres(config_.dock_position_accuracy) + " m or better")
                              .With("accuracy", pose_->accuracy)
                              .With("limit", config_.dock_position_accuracy));
  }
  if (!pose_->heading_valid) {
    return Refuse(action, NoHeading("the point"));
  }
  const std::string onto = config_.dock_backwards ? "backwards onto the contacts" : "onto the contacts";
  const Point2 here{pose_->x, pose_->y};
  std::optional<Point2> first = dock_first_;
  // A first point beside the way in, or an arc from it: the line between the two is not how the mower stands.
  const bool askew = first && dock_contact_ && Distance(here, *first) >= config_.min_dock_distance &&
                     std::fabs(Wrap(Direction(*first, here) - Onto(pose_->heading))) > RecorderConfig::kFirstPointTurn;
  if (askew || (!first && AtContact(here))) {
    first = StraightFrom(here, pose_->heading);
    const double straight = first ? Distance(here, *first) : 0;
    if (straight < config_.min_dock_distance) {
      return Refuse(action, Reason("DOCK_WAY_IN", "The mower came straight onto the contacts for only " +
                                                      Metres(straight) + " m, at least " +
                                                      Metres(config_.min_dock_distance) +
                                                      " m needed for the heading, with an accurate position all the "
                                                      "way: drive out and straight " + onto + " again")
                                .With("distance", straight)
                                .With("limit", config_.min_dock_distance));
    }
  }
  if (!first) {
    dock_first_ = here;
    notices_.push_back("Recorded the point in front of the docking station, now drive " + onto);
    return Result::kDone;
  }
  if (!dock_contact_) {
    // The first point stays, driving on is enough.
    return Refuse(action, Reason("NO_DOCK_CONTACT", "No contact with the docking station: drive " + onto +
                                                        " until the mower reports it"));
  }
  const double distance = Distance(here, *first);
  if (distance < config_.min_dock_distance) {
    // The first point stays, driving on is enough.
    return Refuse(action, Reason("DOCK_TOO_CLOSE", "Only " + Metres(distance) + " m from the first point, at least " +
                                                       Metres(config_.min_dock_distance) + " m needed for the heading")
                              .With("distance", distance)
                              .With("limit", config_.min_dock_distance));
  }
  MapEdit edit;
  edit.kind = MapEdit::Kind::kDock;
  edit.x = here.x;
  edit.y = here.y;
  edit.heading = Direction(*first, here);
  pending_ = edit;
  edit_untaken_ = true;
  return Result::kDone;
}

std::optional<MapEdit> AreaRecorder::TakeMapEdit() {
  if (!edit_untaken_) return std::nullopt;
  edit_untaken_ = false;
  return pending_;
}

void AreaRecorder::OnMapEditResult(bool ok, const std::string& id, const std::string& code,
                                   const std::string& message) {
  const Reason failed = Reason("SAVE_FAILED", message).With("code", code);
  if (!pending_) return;
  const MapEdit edit = std::move(*pending_);
  pending_.reset();
  edit_untaken_ = false;
  actions_changed_ = true;
  if (edit.kind == MapEdit::Kind::kDock) {
    if (!ok) {
      // The first point stays, the second can be taken again.
      Refuse("record_dock", failed);
      return;
    }
    events_.push_back({"DOCK_RECORDED", {{"dock_id", id}, {"heading", edit.heading}}, ""});
    notices_.push_back("Saved the docking station " + id);
    dock_first_.reset();
    return;
  }
  const std::string action = edit.type == "nav" ? "finish_navigation_area" : "finish_mowing_area";
  if (!ok) {
    // Outline and obstacles stay, the user can try again or discard them.
    Refuse(action, failed);
    return;
  }
  size_t points = edit.outline.size();
  for (const auto& ring : edit.obstacles) points += ring.size();
  const size_t obstacles_driven = static_cast<size_t>(
      std::count(edit.obstacles_driven_reason.begin(), edit.obstacles_driven_reason.end(), std::string()));
  // Not AREA: the app reads that as the start of mowing an area.
  json details = {{"area_id", id},
                  {"area_type", edit.type},
                  {"obstacles", edit.obstacles.size()},
                  {"points", points},
                  {"area_m2", std::round(RingArea(edit.outline) * 10) / 10},
                  {"driven", edit.outline_driven_reason.empty()},
                  {"obstacles_driven", obstacles_driven}};
  if (!edit.outline_driven_reason.empty()) details["driven_reason"] = edit.outline_driven_reason;
  events_.push_back({"AREA_RECORDED", std::move(details), ""});
  notices_.push_back("Saved the " + std::string(edit.type == "nav" ? "navigation" : "mowing") + " area " + id);
  outline_.reset();
  obstacles_.clear();
  outline_driven_reason_.clear();
  obstacles_driven_reason_.clear();
  overlay_changed_ = true;
}

size_t AreaRecorder::PointCount() const {
  size_t count = current_.size() + (outline_ ? outline_->size() : 0);
  for (const auto& ring : obstacles_) count += ring.size();
  return count;
}

void AreaRecorder::AddPoint(double x, double y, const PointMark& mark) {
  if (PointCount() >= config_.max_points) {
    if (!full_reported_) {
      full_reported_ = true;
      Refuse("point", Reason("TOO_MANY_POINTS", "The recording has reached " + std::to_string(config_.max_points) +
                                                    " points, close the ring")
                          .With("limit", config_.max_points));
    }
    return;
  }
  // undo_points comes with the first point.
  if (current_.empty()) actions_changed_ = true;
  current_.push_back({x, y});
  marks_.push_back(mark);
  marks_.back().joined = !interrupted_;
  interrupted_ = false;
  overlay_changed_ = true;
}

void AreaRecorder::DropLastPoint() {
  current_.pop_back();
  marks_.pop_back();
  wheel_points_ = std::min(wheel_points_, marks_.size());
  overlay_changed_ = true;
}

void AreaRecorder::Interrupt() {
  interrupted_ = true;
  EndReversing();
}

void AreaRecorder::HintReversing() {
  if (reverse_hinted_) return;
  reverse_hinted_ = true;
  notices_.push_back("Reversing takes points back; drive forward to record");
  Refuse("point", Reason("REVERSING", "Reversing takes points back, drive forward to record"));
}

void AreaRecorder::EndReversing() {
  if (reversing_) {
    notices_.push_back("Took back " + std::to_string(reverse_taken_) + " points while reversing");
  }
  reverse_anchor_.reset();
  backward_steps_ = 0;
  reversing_ = false;
  reverse_way_ = 0;
  reverse_taken_ = 0;
  reverse_length_ = 0;
}

bool AreaRecorder::TakeBackReversing(double x, double y, double heading) {
  const Point2 here{x, y};
  if (!reverse_anchor_) reverse_anchor_ = here;
  const double moved = Distance(*reverse_anchor_, here);
  // Turning on the spot does not move base_link and judges nothing, and takes nothing back.
  bool stepped_back = false;
  if (moved >= RecorderConfig::kReverseStep) {
    const double along = (x - reverse_anchor_->x) * std::cos(heading) + (y - reverse_anchor_->y) * std::sin(heading);
    // Within 60 degrees of straight back.
    const bool backwards = along <= -0.5 * moved;
    stepped_back = backwards;
    reverse_anchor_ = here;
    backward_steps_ = backwards ? backward_steps_ + 1 : 0;
    reverse_way_ = backwards ? reverse_way_ + moved : 0;
    if (backward_steps_ >= RecorderConfig::kReverseSteps && !reversing_) {
      reversing_ = true;
      HintReversing();
    } else if (!backwards && reversing_) {
      EndReversing();
      reverse_anchor_ = here;
      reverse_hinted_ = false;
    }
  }
  if (!reversing_) return false;
  if (!stepped_back) return true;
  // From the end, the points that lie ahead of base_link along the heading, and no more of the track than the way back:
  // turned away from the track before it reversed, the mower has most of it ahead.
  const auto ahead = [&](const Point2& p) { return (p.x - x) * std::cos(heading) + (p.y - y) * std::sin(heading) > 0; };
  while (!current_.empty() && ahead(current_.back()) &&
         reverse_length_ <= RecorderConfig::kReverseLength * reverse_way_) {
    const Point2 taken = current_.back();
    DropLastPoint();
    reverse_taken_++;
    if (!current_.empty()) reverse_length_ += Distance(taken, current_.back());
  }
  return true;
}

void AreaRecorder::OnPose(double x, double y, double heading, float position_accuracy, bool heading_valid,
                          bool rtk_float) {
  pose_ = Pose{x, y, heading, position_accuracy, heading_valid, rtk_float};
  KeepWayIn();
  if (!recording_) return;
  Reason reason;
  if (rtk_float || !(position_accuracy <= config_.max_position_accuracy)) {
    reason = Reason("POSITION_ACCURACY", "Position accuracy " + Metres(position_accuracy) +
                                             (rtk_float ? " m from RTK float" : " m") +
                                             ", points need RTK fixed with " +
                                             Metres(config_.max_position_accuracy) + " m or better")
                 .With("accuracy", position_accuracy)
                 .With("limit", config_.max_position_accuracy);
  } else if (!heading_valid) {
    // The accuracy leaves this error out.
    reason = NoHeading("points");
  }
  if (!reason.empty()) {
    if (collect_requested_) {
      collect_requested_ = false;
      Refuse("collect_point", reason);
    } else if (blocked_ != reason.code && auto_points_) {
      Refuse("point", reason);
    }
    blocked_ = reason.code;
    Interrupt();
    return;
  }
  if (!blocked_.empty()) {
    blocked_.clear();
    notices_.push_back("Position accurate again, points are recorded");
  }
  if (!auto_points_) {
    EndReversing();
  } else if (TakeBackReversing(x, y, heading)) {
    return;
  }
  const double distance = current_.empty() ? 0 : Distance(current_.back(), {x, y});
  const bool far_enough = current_.empty() || distance > config_.min_point_distance;
  PointMark mark;
  mark.heading = heading;
  mark.automatic = auto_points_;
  if (auto_points_) {
    if (far_enough) AddPoint(x, y, mark);
    return;
  }
  if (!collect_requested_) return;
  collect_requested_ = false;
  if (far_enough) {
    AddPoint(x, y, mark);
  } else {
    Refuse("collect_point", Reason("POINT_TOO_CLOSE", "Only " + Metres(distance) + " m from the last point, more than " +
                                                          Metres(config_.min_point_distance) + " m needed")
                                .With("distance", distance)
                                .With("limit", config_.min_point_distance));
  }
}

void AreaRecorder::OnPoseLost() {
  pose_.reset();
  way_in_.clear();
  Interrupt();
  if (collect_requested_) {
    collect_requested_ = false;
    Refuse("collect_point", NoPosition());
  }
}

void AreaRecorder::OnPositionJump() {
  way_in_.clear();
  contact_at_.reset();
  if (dock_first_) {
    dock_first_.reset();
    actions_changed_ = true;
    notices_.push_back("The position jumped: discarded the first point of the docking station");
  }
  Interrupt();
}

void AreaRecorder::OnWheelTravel(double metres, double seconds) {
  if (!recording_) return;
  wheel_points_ = marks_.size();
  wheel_back_ = std::max(0.0, wheel_back_ - metres - RecorderConfig::kWheelLeak * seconds);
  // Forward up to where they were again ends the stretch backwards.
  if (metres > 0 && wheel_back_ == 0) reverse_hinted_ = false;
  if (wheel_back_ <= RecorderConfig::kReverseTravel) return;
  wheel_back_ = 0;
  // Points by hand are never a driven track.
  if (auto_points_) HintReversing();
}

void AreaRecorder::OnWheelsLost() {
  for (size_t k = std::min(wheel_points_, marks_.size()); k < marks_.size(); k++) marks_[k].joined = false;
  interrupted_ = true;
}

void AreaRecorder::SetMapWritable(bool writable, const Reason& reason) {
  map_writable_ = writable;
  map_reason_ = writable ? Reason() : reason;
}

std::string AreaRecorder::SubState() const {
  if (dock_first_) return "RECORD_DOCKING_POSITION";
  if (!recording_) return "";
  return outline_ ? "RECORD_OBSTACLE" : "RECORD_OUTLINE";
}

// Like OpenMower; the app tells its steps apart by these flags.
std::vector<bool> AreaRecorder::Enabled() const {
  std::vector<bool> on(kActionCount, false);
  on[kExitRecordingMode] = true;
  if (pending_) return on;
  if (dock_first_) {
    // The app shows only record_dock here; discard drops the first point.
    on[kRecordDock] = on[kFinishDiscard] = true;
  } else if (recording_) {
    on[kStopRecording] = on[kFinishNavigationArea] = on[kFinishMowingArea] = on[kFinishDiscard] = true;
    on[kAutoPointsEnable] = !auto_points_;
    on[kAutoPointsDisable] = auto_points_;
    on[kCollectPoint] = !auto_points_;
    on[kUndoPoints] = !current_.empty();
  } else if (outline_) {
    on[kStartRecording] = on[kFinishNavigationArea] = on[kFinishMowingArea] = on[kFinishDiscard] = true;
  } else {
    on[kStartRecording] = on[kRecordDock] = true;
  }
  // start_manual_mowing and stop_manual_mowing stay off: the blade comes after phase 7.
  return on;
}

json AreaRecorder::Overlay() const {
  json polygons = json::array();
  const auto add = [&polygons](const Ring& ring, bool closed, double line_width, const char* color) {
    // Like OpenMower: a single point is no line.
    if (ring.size() < 2) return;
    json points = json::array();
    for (const auto& p : ring) points.push_back({{"x", Millimetres(p.x)}, {"y", Millimetres(p.y)}});
    polygons.push_back(
        {{"poly", std::move(points)}, {"is_closed", closed ? 1 : 0}, {"line_width", line_width}, {"color", color}});
  };
  if (outline_) add(*outline_, true, 0.05, "green");
  for (const auto& ring : obstacles_) add(ring, true, 0.05, "red");
  if (recording_) add(current_, false, 0.1, "blue");
  return {{"polygons", std::move(polygons)}};
}

bool AreaRecorder::TakeOverlayChanged() {
  const bool changed = overlay_changed_;
  overlay_changed_ = false;
  return changed;
}

std::vector<Event> AreaRecorder::TakeEvents() {
  std::vector<Event> out;
  out.swap(events_);
  return out;
}

std::vector<std::string> AreaRecorder::TakeNotices() {
  std::vector<std::string> out;
  out.swap(notices_);
  return out;
}

bool AreaRecorder::TakeActionsChanged() {
  const bool changed = actions_changed_;
  actions_changed_ = false;
  return changed;
}

}  // namespace mowbite_logic
