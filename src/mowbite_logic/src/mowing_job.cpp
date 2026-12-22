#include "mowbite_logic/mowing_job.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "mowbite_logic/logic_types.h"
#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

namespace {

constexpr int kCheckpointVersion = 1;
constexpr double kDriveOnNoStretchM = 1e-6;

}  // namespace

bool IsMowKind(uint8_t kind) {
  return kind == kSegmentPerimeter || kind == kSegmentLane || kind == kSegmentTurn;
}

std::vector<JobPose> LaneAhead(const JobPath& path, int index, double x, double y, double heading) {
  const std::vector<JobPose>& poses = path.poses;
  if (poses.size() < 2 || index < 0 || static_cast<size_t>(index) >= poses.size()) return {};
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading)) return {};
  const auto length = [&poses](size_t i) {
    return std::hypot(poses[i + 1].x - poses[i].x, poses[i + 1].y - poses[i].y);
  };
  // The stretch the mower lies on: the nearest one from the stretch that leads to its pose on.
  size_t on = 0;
  double along = 0;
  double aside = std::numeric_limits<double>::infinity();
  double sought = 0;
  for (size_t i = index > 0 ? index - 1 : 0; i + 1 < poses.size() && sought <= kDriveOnSeekM; ++i) {
    const double len = length(i);
    if (!std::isfinite(len)) return {};
    // A pose given twice is no stretch with a course.
    if (len < kDriveOnNoStretchM) continue;
    const double dx = poses[i + 1].x - poses[i].x;
    const double dy = poses[i + 1].y - poses[i].y;
    const double t = std::clamp(((x - poses[i].x) * dx + (y - poses[i].y) * dy) / (len * len), 0.0, 1.0);
    const double d = std::hypot(poses[i].x + t * dx - x, poses[i].y + t * dy - y);
    if (d < aside) {
      aside = d;
      on = i;
      along = t * len;
    }
    if (static_cast<int>(i) >= index) sought += len;
  }
  if (!(aside <= kDriveOnAsideM)) return {};
  std::vector<JobPose> ahead;
  // m of the path from where the mower lies on it: to the start of the stretch, and to the next point to give.
  double walked = -along;
  double next = kDriveOnFirstM;
  for (size_t i = on; i + 1 < poses.size() && IsMowKind(poses[i].kind); ++i) {
    const double len = length(i);
    if (!std::isfinite(len)) return {};
    if (len < kDriveOnNoStretchM) continue;
    const double course = std::atan2(poses[i + 1].y - poses[i].y, poses[i + 1].x - poses[i].x);
    if (i == on && !(std::abs(std::remainder(course - heading, 2 * M_PI)) <= kDriveOnAngle)) return {};
    // Points of the stretch, none within 2 cm of its end: the pose there follows.
    for (; next < walked + len - 0.02; next += kDriveOnStepM) {
      if (next > kDriveOnLengthM) return ahead;
      const double t = (next - walked) / len;
      ahead.push_back({poses[i].x + t * (poses[i + 1].x - poses[i].x), poses[i].y + t * (poses[i + 1].y - poses[i].y),
                       course, poses[i].kind});
    }
    walked += len;
    if (walked > kDriveOnLengthM) return ahead;
    if (walked >= kDriveOnFirstM) {
      if (!std::isfinite(poses[i + 1].heading)) return {};
      ahead.push_back(poses[i + 1]);
      next = walked + kDriveOnStepM;
    }
  }
  return ahead;
}

bool DriveOnAnswerFits(double length, bool asked) {
  if (!std::isfinite(length) || length < 0 || length > kDriveOnAnswerMaxM) return false;
  return asked || length == 0;
}

std::vector<int> WaysOn(const JobPath& path, int index, int from, int to) {
  const std::vector<JobPose>& poses = path.poses;
  const int count = static_cast<int>(poses.size());
  std::vector<int> places;
  if (index < 0 || index >= count) return places;
  const auto length = [&poses](int i) {
    return std::hypot(poses[i + 1].x - poses[i].x, poses[i + 1].y - poses[i].y);
  };
  double m = 0;
  size_t due = 0;
  for (int i = index - 1; i >= std::max(from, 0) && due < kWaysOnBeforeM.size(); --i) {
    m += length(i);
    if (!(m >= kWaysOnBeforeM[due])) continue;
    places.push_back(i);
    while (due < kWaysOnBeforeM.size() && m >= kWaysOnBeforeM[due]) ++due;
  }
  if (path.is_outline && from <= 0 && index > 0 && (places.empty() || places.back() != 0)) places.push_back(0);
  m = 0;
  due = 0;
  for (int i = index + 1; i + 2 <= std::min(to, count - 1) && due < kWaysOnAfterM.size(); ++i) {
    m += length(i - 1);
    if (!(m >= kWaysOnAfterM[due])) continue;
    places.push_back(i);
    while (due < kWaysOnAfterM.size() && m >= kWaysOnAfterM[due]) ++due;
  }
  return places;
}

std::optional<int> StandsOn(const JobPath& path, int index, const JobPose& here) {
  const std::vector<JobPose>& poses = path.poses;
  const int count = static_cast<int>(poses.size());
  std::optional<int> on;
  if (index < 0 || index >= count) return on;
  double aside = kDriveOnAsideM;
  // Takes the stretch from pose i for a nearer one; its length.
  const auto look = [&](int i) {
    const double dx = poses[i + 1].x - poses[i].x;
    const double dy = poses[i + 1].y - poses[i].y;
    const double len = std::hypot(dx, dy);
    if (len < kDriveOnNoStretchM) return len;
    const double t = std::clamp(((here.x - poses[i].x) * dx + (here.y - poses[i].y) * dy) / (len * len), 0.0, 1.0);
    const double d = std::hypot(poses[i].x + t * dx - here.x, poses[i].y + t * dy - here.y);
    if (d <= aside && std::abs(std::remainder(std::atan2(dy, dx) - here.heading, 2 * M_PI)) <= kDriveOnAngle) {
      aside = d;
      on = i;
    }
    return len;
  };
  double m = 0;
  for (int i = index; i + 1 < count && m <= kStandsOnReachM; ++i) m += look(i);
  m = 0;
  for (int i = index - 1; i >= 0 && m <= kStandsOnReachM; --i) m += look(i);
  return on;
}

std::vector<JobPath> JobPaths(const CoverageAnswer& answer) {
  const size_t n = answer.poses.size();
  // The type of the stretch from each pose to the next; where two segments meet, the later one.
  std::vector<uint8_t> kinds(n, kSegmentTransit);
  const size_t count = std::min({answer.segment_start.size(), answer.segment_end.size(), answer.segment_type.size()});
  for (size_t s = 0; s < count; ++s) {
    const size_t first = answer.segment_start[s];
    const size_t last = std::min<size_t>(answer.segment_end[s], n);
    for (size_t i = first; i < last; ++i) kinds[i] = answer.segment_type[s];
  }
  const bool with_headings = answer.headings.size() == n;
  std::vector<JobPath> paths;
  for (const auto& piece : CutIntoPieces(answer)) {
    if (piece.last >= n) continue;
    JobPath path;
    path.is_outline = piece.is_outline;
    path.reverse = piece.reverse;
    for (size_t i = piece.first; i <= piece.last; ++i) {
      JobPose pose;
      pose.x = answer.poses[i].x;
      pose.y = answer.poses[i].y;
      pose.kind = kinds[i];
      if (with_headings) {
        pose.heading = answer.headings[i];
      } else {
        const size_t a = i < piece.last ? i : i - 1;
        pose.heading = std::atan2(answer.poses[a + 1].y - answer.poses[a].y, answer.poses[a + 1].x - answer.poses[a].x);
      }
      path.poses.push_back(pose);
    }
    // The last pose ends the path, its kind is the one of the stretch before it.
    if (path.poses.size() > 1) path.poses.back().kind = path.poses[path.poses.size() - 2].kind;
    paths.push_back(std::move(path));
  }
  return paths;
}

Reason BackwardsProblem(const std::vector<JobPath>& paths, const std::optional<Ring>& strip) {
  for (size_t number = 0; number < paths.size(); ++number) {
    const JobPath& path = paths[number];
    if (!path.reverse) continue;
    if (!strip) {
      return Reason("BACKWARDS_REFUSED", "The plan drives backwards on an area that is not set to be driven as a strip")
          .With("path", static_cast<int>(number));
    }
    for (const JobPose& pose : path.poses) {
      if (InsideRing(*strip, pose.x, pose.y) || DistanceToRing(*strip, pose.x, pose.y) <= kStripEdge) continue;
      return Reason("BACKWARDS_REFUSED", "The plan drives backwards out of the area set to be driven as a strip")
          .With("path", static_cast<int>(number));
    }
  }
  return Reason();
}

Reason PlanPaths(const CoverageAnswer& answer, const std::optional<Ring>& strip, std::vector<JobPath>* paths) {
  paths->clear();
  if (!answer.success) {
    return Reason(PlannerSkipsArea(answer.code) ? answer.code : std::string("PLANNING_FAILED"), answer.message);
  }
  std::vector<JobPath> got = JobPaths(answer);
  const Reason refused = BackwardsProblem(got, strip);
  if (refused.empty()) *paths = std::move(got);
  return refused;
}

std::string CheckpointText(const JobProgress& p) {
  json j = {{"version", kCheckpointVersion},
            {"job_id", p.job_id},
            {"area", p.area},
            {"area_id", p.area_id},
            {"path", p.path},
            {"index", p.index},
            {"fingerprint", p.fingerprint}};
  // A job over all areas keeps the text of before.
  if (!p.tasks.empty()) {
    j["tasks"] = p.tasks;
    j["task"] = p.task;
  }
  if (p.angle_offset_deg) j["angle_offset_deg"] = *p.angle_offset_deg;
  // A job without pieces left out keeps the text of before.
  if (!p.left_out.empty()) {
    json pieces = json::array();
    for (const LeftOutPiece& piece : p.left_out) {
      pieces.push_back({{"path", piece.path},
                        {"first", piece.first},
                        {"last", piece.last},
                        {"retry", piece.retry},
                        {"x", piece.x},
                        {"y", piece.y},
                        {"m", piece.m}});
    }
    j["left_out"] = std::move(pieces);
  }
  if (p.retry_index >= 0) j["retry_index"] = p.retry_index;
  if (p.left_out_pieces > 0) {
    j["left_out_pieces"] = p.left_out_pieces;
    j["left_out_m"] = p.left_out_m;
  }
  return j.dump();
}

std::optional<JobProgress> ParseCheckpoint(const std::string& text) {
  // Text that is no JSON object throws at the first key.
  const json j = json::parse(text, nullptr, false);
  JobProgress p;
  try {
    if (j.at("version").get<int>() != kCheckpointVersion) return std::nullopt;
    p.job_id = j.at("job_id").get<std::string>();
    p.area = j.at("area").get<int>();
    p.area_id = j.at("area_id").get<std::string>();
    p.path = j.at("path").get<int>();
    p.index = j.at("index").get<int>();
    p.fingerprint = j.at("fingerprint").get<std::string>();
    // Without tasks a job over all areas, as before them.
    if (j.contains("tasks")) {
      p.tasks = j.at("tasks").get<std::vector<std::string>>();
      p.task = j.at("task").get<int>();
      // Never all areas for a list that lost its ids.
      if (p.tasks.empty()) return std::nullopt;
    }
    if (j.contains("angle_offset_deg")) {
      p.angle_offset_deg = j.at("angle_offset_deg").get<double>();
      if (!std::isfinite(*p.angle_offset_deg)) return std::nullopt;
    }
    if (j.contains("left_out")) {
      for (const json& piece : j.at("left_out")) {
        LeftOutPiece left;
        left.path = piece.at("path").get<int>();
        left.first = piece.at("first").get<int>();
        left.last = piece.at("last").get<int>();
        left.retry = piece.at("retry").get<bool>();
        left.x = piece.at("x").get<double>();
        left.y = piece.at("y").get<double>();
        left.m = piece.at("m").get<double>();
        if (left.path < 0 || left.first < 0 || left.last <= left.first || !std::isfinite(left.x) ||
            !std::isfinite(left.y) || !std::isfinite(left.m)) {
          return std::nullopt;
        }
        p.left_out.push_back(left);
      }
    }
    p.retry_index = j.value("retry_index", -1);
    p.left_out_pieces = j.value("left_out_pieces", 0);
    p.left_out_m = j.value("left_out_m", 0.0);
    if (p.retry_index < -1 || p.left_out_pieces < 0 || !std::isfinite(p.left_out_m)) return std::nullopt;
  } catch (const json::exception&) {
    return std::nullopt;
  }
  if (p.area < 0 || p.path < 0 || p.index < 0) return std::nullopt;
  if (p.task < 0 || static_cast<size_t>(p.task) > p.tasks.size()) return std::nullopt;
  return p;
}

void MowingJob::SetAreas(std::vector<JobArea> areas) {
  areas_ = std::move(areas);
}

bool MowingJob::HasMowableArea(const std::vector<std::string>& tasks) const {
  return std::any_of(areas_.begin(), areas_.end(), [&tasks](const JobArea& a) {
    return a.mowable && (tasks.empty() || std::find(tasks.begin(), tasks.end(), a.id) != tasks.end());
  });
}

const JobArea* MowingJob::FindArea(const std::string& id) const {
  const auto area = std::find_if(areas_.begin(), areas_.end(), [&id](const JobArea& a) { return a.id == id; });
  return area == areas_.end() ? nullptr : &*area;
}

bool MowingJob::HasArea(const std::string& id) const {
  return FindArea(id) != nullptr;
}

std::vector<std::string> MowingJob::TaskIds(const std::vector<std::string>& tasks) const {
  if (!tasks.empty()) return tasks;
  std::vector<std::string> ids;
  for (const auto& area : areas_) {
    if (area.mowable) ids.push_back(area.id);
  }
  return ids;
}

void MowingJob::SetTasks(std::vector<std::string> tasks) {
  progress_.tasks = std::move(tasks);
  progress_.task = 0;
}

void MowingJob::SetAngle(std::optional<double> angle_offset_deg) {
  progress_.angle_offset_deg = angle_offset_deg;
}

int MowingJob::TaskIndex() const {
  if (!progress_.tasks.empty()) {
    return static_cast<size_t>(progress_.task) < progress_.tasks.size() ? progress_.task : -1;
  }
  const JobArea* area = CurrentArea();
  if (!area || !area->mowable) return -1;
  return static_cast<int>(std::count_if(areas_.begin(), areas_.begin() + progress_.area,
                                        [](const JobArea& a) { return a.mowable; }));
}

int MowingJob::TaskCount() const {
  return static_cast<int>(TaskIds(progress_.tasks).size());
}

void MowingJob::Restore(const JobProgress& progress) {
  progress_ = progress;
  paths_.clear();
  has_plan_ = false;
}

bool MowingJob::Unfinished() const {
  const int place = progress_.tasks.empty() ? progress_.area : progress_.task;
  return place > 0 || progress_.path > 0 || progress_.index > 0 || has_plan_;
}

void MowingJob::SetPassOver(std::vector<std::string> ids) {
  pass_over_ = std::move(ids);
}

void MowingJob::PassOver(const std::vector<std::string>& ids) {
  for (const auto& id : ids) {
    if (!PassedOver(id)) pass_over_.push_back(id);
  }
}

bool MowingJob::PassedOver(const std::string& id) const {
  return std::find(pass_over_.begin(), pass_over_.end(), id) != pass_over_.end();
}

bool MowingJob::AreaLeft() const {
  const auto to_mow = [this](const JobArea* area) { return area && area->mowable && !PassedOver(area->id); };
  if (progress_.tasks.empty()) {
    for (size_t at = static_cast<size_t>(progress_.area); at < areas_.size(); ++at) {
      if (to_mow(&areas_[at])) return true;
    }
    return false;
  }
  for (size_t at = static_cast<size_t>(progress_.task); at < progress_.tasks.size(); ++at) {
    if (to_mow(FindArea(progress_.tasks[at]))) return true;
  }
  return false;
}

bool MowingJob::SeekArea(std::string* notice, std::vector<JobArea>* passed) {
  if (!progress_.tasks.empty()) return SeekTask(notice, passed);
  const size_t at = static_cast<size_t>(progress_.area);
  if (!progress_.area_id.empty() && (at >= areas_.size() || areas_[at].id != progress_.area_id)) {
    if (notice) *notice = "The area " + progress_.area_id + " of the checkpoint is not where it was, starting over";
    progress_.area = 0;
    progress_.path = 0;
    progress_.index = 0;
    progress_.fingerprint.clear();
    DropPieces();
    paths_.clear();
    has_plan_ = false;
  }
  while (static_cast<size_t>(progress_.area) < areas_.size()) {
    const JobArea& area = areas_[progress_.area];
    if (area.mowable && !PassedOver(area.id)) break;
    if (area.mowable && passed) passed->push_back(area);
    NextArea();
  }
  if (static_cast<size_t>(progress_.area) >= areas_.size()) {
    progress_.area_id.clear();
    return false;
  }
  progress_.area_id = areas_[progress_.area].id;
  return true;
}

bool MowingJob::SeekTask(std::string* notice, std::vector<JobArea>* passed) {
  // Found by its id: the place in the map may have changed, the fingerprint of the plan tells about path and index.
  while (static_cast<size_t>(progress_.task) < progress_.tasks.size()) {
    const std::string& id = progress_.tasks[progress_.task];
    const JobArea* area = FindArea(id);
    if (area && area->mowable && PassedOver(id)) {
      if (passed) passed->push_back(*area);
      NextArea();
      continue;
    }
    if (area && area->mowable) {
      progress_.area = static_cast<int>(area - areas_.data());
      progress_.area_id = id;
      return true;
    }
    if (notice) {
      if (!notice->empty()) *notice += "; ";
      *notice += "The area " + id + " of the job is " + (area ? "not active" : "no longer on the map") +
                 ", passed over";
    }
    NextArea();
  }
  progress_.area_id.clear();
  return false;
}

const JobArea* MowingJob::CurrentArea() const {
  const size_t at = static_cast<size_t>(progress_.area);
  return at < areas_.size() ? &areas_[at] : nullptr;
}

void MowingJob::SetPlan(std::vector<JobPath> paths, const std::string& fingerprint) {
  if (fingerprint.empty() || fingerprint != progress_.fingerprint ||
      static_cast<size_t>(progress_.path) >= paths.size()) {
    progress_.path = 0;
    progress_.index = 0;
    DropPieces();
  }
  progress_.fingerprint = fingerprint;
  paths_ = std::move(paths);
  has_plan_ = true;
  if (paths_.empty()) NextArea();
}

bool MowingJob::PlanBacks() const {
  return has_plan_ && std::any_of(paths_.begin(), paths_.end(), [](const JobPath& path) { return path.reverse; });
}

const JobPath* MowingJob::Path(int number) const {
  if (!has_plan_ || number < 0) return nullptr;
  const size_t at = static_cast<size_t>(number);
  return at < paths_.size() ? &paths_[at] : nullptr;
}

const JobPath* MowingJob::CurrentPath() const {
  return Path(progress_.path);
}

const JobPose* MowingJob::CurrentPose() const {
  const JobPath* path = CurrentPath();
  if (!path) return nullptr;
  const size_t at = std::min(static_cast<size_t>(progress_.index), path->poses.size() - 1);
  return &path->poses[at];
}

void MowingJob::OnIndex(size_t index) {
  const JobPath* path = CurrentPath();
  if (!path || Retry()) return;
  progress_.index = std::max(progress_.index, static_cast<int>(std::min(index, path->poses.size() - 1)));
}

void MowingJob::PathDone() {
  if (!has_plan_ || Retry()) return;
  progress_.path++;
  progress_.index = 0;
  if (static_cast<size_t>(progress_.path) < paths_.size()) return;
  const int open = FirstOpen();
  if (open < 0) {
    NextArea();
    return;
  }
  // The plan stays at its end while the pieces are mowed: path and index never go back.
  progress_.path = static_cast<int>(paths_.size()) - 1;
  progress_.index = static_cast<int>(paths_.back().poses.size()) - 1;
  progress_.retry_index = progress_.left_out[static_cast<size_t>(open)].first;
}

void MowingJob::LeaveOut(const LeftOutPiece& piece) {
  const JobPath* path = CurrentPath();
  if (!path || Retry() || piece.path != progress_.path || piece.first != progress_.index) return;
  progress_.left_out.push_back(piece);
  if (!piece.retry) {
    progress_.left_out_pieces++;
    progress_.left_out_m += piece.m;
  }
  if (static_cast<size_t>(piece.last) + 1 >= path->poses.size()) {
    PathDone();
  } else {
    progress_.index = piece.last;
  }
}

const LeftOutPiece* MowingJob::Retry() const {
  const int open = FirstOpen();
  return progress_.retry_index < 0 || open < 0 ? nullptr : &progress_.left_out[static_cast<size_t>(open)];
}

int MowingJob::FirstOpen() const {
  const auto open = std::find_if(progress_.left_out.begin(), progress_.left_out.end(),
                                 [](const LeftOutPiece& piece) { return piece.retry; });
  return open == progress_.left_out.end() ? -1 : static_cast<int>(open - progress_.left_out.begin());
}

void MowingJob::DropPieces() {
  progress_.left_out.clear();
  progress_.retry_index = -1;
}

void MowingJob::OnRetryIndex(size_t index) {
  const LeftOutPiece* piece = Retry();
  if (!piece) return;
  const int at = static_cast<int>(std::min(index, static_cast<size_t>(piece->last)));
  progress_.retry_index = std::max(progress_.retry_index, at);
}

void MowingJob::Retried(bool mowed) {
  if (!Retry()) return;
  const auto piece = progress_.left_out.begin() + FirstOpen();
  if (mowed) {
    progress_.left_out.erase(piece);
  } else {
    piece->retry = false;
    progress_.left_out_pieces++;
    progress_.left_out_m += piece->m;
  }
  if (const LeftOutPiece* next = Retry()) {
    progress_.retry_index = next->first;
  } else {
    NextArea();
  }
}

int MowingJob::OpenPieces() const {
  return static_cast<int>(std::count_if(progress_.left_out.begin(), progress_.left_out.end(),
                                        [](const LeftOutPiece& piece) { return piece.retry; }));
}

int MowingJob::UnmowedPieces() const {
  return progress_.left_out_pieces + OpenPieces();
}

double MowingJob::UnmowedM() const {
  double m = progress_.left_out_m;
  for (const LeftOutPiece& piece : progress_.left_out) {
    if (piece.retry) m += piece.m;
  }
  return m;
}

void MowingJob::SkipPath() {
  PathDone();
}

void MowingJob::SkipArea() {
  NextArea();
}

void MowingJob::NextArea() {
  // With tasks the next area is the one of the next task.
  if (progress_.tasks.empty()) {
    progress_.area++;
  } else {
    progress_.task++;
  }
  progress_.area_id.clear();
  progress_.path = 0;
  progress_.index = 0;
  progress_.fingerprint.clear();
  DropPieces();
  paths_.clear();
  has_plan_ = false;
}

void MowingJob::Complete() {
  Reset();
}

void MowingJob::Reset() {
  progress_ = JobProgress();
  paths_.clear();
  has_plan_ = false;
}

}  // namespace mowbite_logic
