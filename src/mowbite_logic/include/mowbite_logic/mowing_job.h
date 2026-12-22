#ifndef MOWBITE_LOGIC_MOWING_JOB_H
#define MOWBITE_LOGIC_MOWING_JOB_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_logic/mowing_plan.h"

namespace mowbite_logic {

// A pose of a path to mow; kind is the segment type of the stretch from this pose to the next one.
struct JobPose {
  double x = 0;
  double y = 0;
  double heading = 0;
  uint8_t kind = kSegmentTransit;
};

// One path of the plan of an area, numbered like the paths of mowing.plan.
struct JobPath {
  bool is_outline = false;
  std::vector<JobPose> poses;
  // Driven backwards all along: the poses face the way the mower faces, it moves against it. The blade is off.
  bool reverse = false;
};

// The perimeter, lanes and the turns between them are mowed; the blade is off on a transit.
bool IsMowKind(uint8_t kind);

// drive_on of PlanTransit: m of the lane handed to the planner at most, m between two of its poses at most, m ahead of
// base_link the first one lies, m base_link may lie beside the lane and rad it may head off it, and m of the lane past
// the pose the mower got to it is sought on. The planner takes 3 m and 0.25 m at most, from the mower on.
constexpr double kDriveOnLengthM = 2.7;
constexpr double kDriveOnStepM = 0.2;
constexpr double kDriveOnFirstM = 0.1;
constexpr double kDriveOnAsideM = 0.2;
constexpr double kDriveOnAngle = 0.5;
constexpr double kDriveOnSeekM = 1.0;

// The lane ahead of a mower at (x, y, heading) that follows path and got to its pose index: from kDriveOnFirstM ahead
// of where the mower lies on the path, every pose of the path and points of its stretches in between, to the end of
// the path, of its mowed stretches or of kDriveOnLengthM. None for a mower beside the path or heading off it, and none
// where a number is missing: then nothing says it stands on that lane.
std::vector<JobPose> LaneAhead(const JobPath& path, int index, double x, double y, double heading);

// Whether a way with this drive_on_length of PlanTransit may be driven: a number from 0 to the 3 m of the planner,
// above 0 only for a request that had poses to drive on along (asked).
constexpr double kDriveOnAnswerMaxM = 3.0;
bool DriveOnAnswerFits(double length, bool asked);

// Where no way leads to the pose of its path the job goes on at, others of the path are tried, in turn: m along it
// before that pose, from where the mower drives along the path to it with the blade off, and m after it, the poses
// between left out until the plan of the area is done.
constexpr std::array<double, 3> kWaysOnBeforeM = {2.0, 5.0, 10.0};
constexpr std::array<double, 5> kWaysOnAfterM = {2.0, 5.0, 10.0, 20.0, 40.0};
// Those poses of path: the ones before index, none before from, last of them the start of an outline (its loops begin
// with a way in from the lawn), then the ones after index that leave 3 poses to drive up to the pose to.
std::vector<int> WaysOn(const JobPath& path, int index, int from, int to);

// The pose of path that begins the stretch the mower at here stands on, within kStandsOnReachM m along the path of
// index on either side: at most kDriveOnAsideM beside it and kDriveOnAngle off its course. Nothing beside the path.
constexpr double kStandsOnReachM = 3.0;
std::optional<int> StandsOn(const JobPath& path, int index, const JobPose& here);

// The route cut into the paths of mowing.plan, with the heading and segment type of every pose. Without headings in
// the answer each pose faces the next one.
std::vector<JobPath> JobPaths(const CoverageAnswer& answer);

// A stretch of a path of the plan the job left out, poses first to last of the path; x, y where the position was
// lost, m its length. retry: mowed once the plan of the area is done, else it stays unmowed.
struct LeftOutPiece {
  int path = 0;
  int first = 0;
  int last = 0;
  bool retry = true;
  double x = 0.0;
  double y = 0.0;
  double m = 0.0;
};

// Why the mower may not drive these paths of an area's plan, empty if it may. A path backwards counts only on an area
// with the drive of a strip (strip is its outline, MowingPlanner::StripOutline) and with base_link of every pose in
// the area or within kStripEdge of its line; the job leaves the area out for the code (PlannerSkipsArea).
Reason BackwardsProblem(const std::vector<JobPath>& paths, const std::optional<Ring>& strip);

// The paths of the planner's answer for an area into paths, or why the job does not get them: a failed answer's own
// code where the job skips the area for it (PlannerSkipsArea), else PLANNING_FAILED; BackwardsProblem's.
Reason PlanPaths(const CoverageAnswer& answer, const std::optional<Ring>& strip, std::vector<JobPath>* paths);

// Where a job stands, saved as the checkpoint in data_dir: a restart goes on from here.
struct JobProgress {
  std::string job_id;
  int area = 0;
  // The id of that area when it was saved; another one there means the map changed.
  std::string area_id;
  int path = 0;
  int index = 0;
  // Of the plan the path and index belong to.
  std::string fingerprint;
  // The ids of the areas of the job in order, none for every active mowing area; task is the place in them.
  std::vector<std::string> tasks;
  int task = 0;
  // deg the planner adds to its lane direction, from the plan of the schedule that began the job; none: its own.
  std::optional<double> angle_offset_deg;
  // The pieces of the area left out, in the order of the plan. Once its plan is done the job stays at its last pose
  // and mows the retry ones in turn; retry_index is the pose of the first of them the mower got to, -1 before.
  std::vector<LeftOutPiece> left_out;
  int retry_index = -1;
  // Of the job: the pieces that stay unmowed and their m.
  int left_out_pieces = 0;
  double left_out_m = 0.0;
};

std::string CheckpointText(const JobProgress& progress);
// Nothing for a text that is not a checkpoint.
std::optional<JobProgress> ParseCheckpoint(const std::string& text);

// The progress of a job through the areas and their paths, without ROS. LogicCore drives it.
class MowingJob {
 public:
  void SetAreas(std::vector<JobArea> areas);
  const std::vector<JobArea>& areas() const {
    return areas_;
  }
  // Among these ids, or of the whole map without any.
  bool HasMowableArea(const std::vector<std::string>& tasks = {}) const;
  bool HasArea(const std::string& id) const;
  // The areas a job of these tasks mows in order: the tasks, or every active mowing area without any.
  std::vector<std::string> TaskIds(const std::vector<std::string>& tasks) const;
  // A new job over these areas, none for all; it starts at the first.
  void SetTasks(std::vector<std::string> tasks);
  void SetAngle(std::optional<double> angle_offset_deg);
  // The place of the current area in the areas of the job and their number; -1 where there is no such place.
  int TaskIndex() const;
  int TaskCount() const;
  void Restore(const JobProgress& progress);
  const JobProgress& progress() const {
    return progress_;
  }
  void SetJobId(const std::string& id) {
    progress_.job_id = id;
  }
  // Something was mowed or planned and not finished.
  bool Unfinished() const;

  // Areas this run leaves out (a start or a pause of the schedule); never in the checkpoint.
  void SetPassOver(std::vector<std::string> ids);
  void PassOver(const std::vector<std::string>& ids);
  bool PassedOver(const std::string& id) const;
  // Whether a mowable area that is not passed over is left, the current one included.
  bool AreaLeft() const;
  // Moves on to the first mowable area from the current one. If the saved area has another id now, the job starts
  // over from the first area (notice says so). With tasks the next one of them on the map, the others are passed
  // over. Areas on the map in the pass over list are left out and go to passed. False when no area is left.
  bool SeekArea(std::string* notice, std::vector<JobArea>* passed = nullptr);
  const JobArea* CurrentArea() const;
  bool HasPlan() const {
    return has_plan_;
  }
  // The plan of the current area. Path, index and the pieces left out stay when the fingerprint is the saved one,
  // else the area starts over without them. A plan without paths finishes the area.
  void SetPlan(std::vector<JobPath> paths, const std::string& fingerprint);
  // A path of the plan by its number; nothing without a plan or for another number.
  const JobPath* Path(int number) const;
  // The plan has a path backwards (a strip).
  bool PlanBacks() const;
  // Nothing without a plan or after its last path.
  const JobPath* CurrentPath() const;
  const JobPose* CurrentPose() const;
  // The mower got to this pose of the current path; the job never goes back along it.
  void OnIndex(size_t index);
  // After the last path the job mows the pieces left out to retry, else the area is done.
  void PathDone();
  // Leaves out this piece of the current path, from the pose the job stands at: the job goes on from its last pose,
  // or with the next path where it ends the path.
  void LeaveOut(const LeftOutPiece& piece);
  // The piece mowed again now, once the plan is done: the first one to retry; nothing before or without one.
  const LeftOutPiece* Retry() const;
  // The mower got to this pose of the path along the piece retried; never back, never past its last pose.
  void OnRetryIndex(size_t index);
  // The piece retried was mowed, or stays unmowed: on with the next one to retry, or the area is done.
  void Retried(bool mowed);
  // Pieces of the area to retry.
  int OpenPieces() const;
  // Pieces of the job unmowed so far, those still to retry with them, and their m.
  int UnmowedPieces() const;
  double UnmowedM() const;
  void SkipPath();
  void SkipArea();
  // All areas mowed: back to the first.
  void Complete();
  // Drops the progress and the job id.
  void Reset();

 private:
  void NextArea();
  // The place in left_out of the first piece of the area to retry, -1 for none.
  int FirstOpen() const;
  // The area drops its pieces: it is mowed from its start again, or it ended.
  void DropPieces();
  bool SeekTask(std::string* notice, std::vector<JobArea>* passed);
  const JobArea* FindArea(const std::string& id) const;

  std::vector<JobArea> areas_;
  JobProgress progress_;
  std::vector<std::string> pass_over_;
  std::vector<JobPath> paths_;
  bool has_plan_ = false;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_MOWING_JOB_H
