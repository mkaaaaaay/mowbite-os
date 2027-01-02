#include "tron_vision/obstacle_core.h"

#include <sys/stat.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>

namespace tron_vision {

namespace {

constexpr size_t kLastShown = 3;
constexpr int kLowestQuality = 30;
constexpr int kQualityStep = 15;
// s before and after the frame of a photo without photos of persons in which no frame may show a person or lack sight.
constexpr double kPeopleWindow = 1.0;
// A shape with at least this share of its box in that of a thing with a name is that thing, unless it begins this far
// in front of it (m).
constexpr double kSameShare = 0.5;
constexpr double kInFront = 0.5;
// Finds of both models with that share of their boxes in common are one thing up to this distance (m).
constexpr double kSamePlace = 0.4;
// s between two looks for a result, a frame of the camera, and some more.
constexpr double kSightSpare = 0.05;

double WallSeconds() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

bool Exists(const std::string& path) {
  struct stat st {};
  return stat(path.c_str(), &st) == 0;
}

std::string Fixed(double value, const char* format) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), format, value);
  return buf;
}

// The share of a box that lies inside another one.
double ShareInside(const PixelBox& box, const PixelBox& other) {
  const double width = std::min(box.x2, other.x2) - std::max(box.x1, other.x1);
  const double height = std::min(box.y2, other.y2) - std::max(box.y1, other.y1);
  return width > 0.0 && height > 0.0 ? width * height / ((box.x2 - box.x1) * (box.y2 - box.y1)) : 0.0;
}

bool Contains(const std::vector<std::string>& list, const std::string& name) {
  return std::find(list.begin(), list.end(), name) != list.end();
}

// The score an object needs at a level: its own, else that of normal, else that of a person.
double ObjectScore(const ObstacleConfig& config, Sensitivity level) {
  const double own = config.object_score[static_cast<size_t>(level)];
  if (!std::isnan(own)) return own;
  const double normal = config.object_score[static_cast<size_t>(Sensitivity::kNormal)];
  return std::isnan(normal) ? config.decode.score_threshold : normal;
}

}  // namespace

bool CheckObjectScores(const ObstacleConfig& config, std::string& error) {
  double below = 0.0;
  std::string below_name;
  for (size_t i = 0; i < kSensitivityNames.size(); ++i) {
    const auto level = static_cast<Sensitivity>(i);
    const double score = level == Sensitivity::kNormal ? ObjectScore(config, level) : config.object_score[i];
    if (std::isnan(score)) continue;
    const std::string name = kSensitivityNames[i];
    if (!(score > 0.0 && score < 1.0)) {
      error = "object_score." + name + " must lie between 0 and 1";
      return false;
    }
    if (score <= below) {
      error = "object_score." + name + " must be above that of " + below_name;
      return false;
    }
    below = score;
    below_name = name;
  }
  return true;
}

SightReason CameraReason(StereoState state) {
  switch (state) {
    case StereoState::kPausedHot: return SightReason::kTooHot;
    case StereoState::kStandby: return SightReason::kStandby;
    case StereoState::kLocked: return SightReason::kLockedAfterCrash;
    case StereoState::kWaitingSetup:
    case StereoState::kNotConfigured: return SightReason::kNotSetUp;
    case StereoState::kWaitingIdle:
    case StereoState::kSelftest:
    case StereoState::kPausedDriver: return SightReason::kSelfTest;
    case StereoState::kOff:
    case StereoState::kReady:
    case StereoState::kStreaming:
    case StereoState::kPausedBlade:
    case StereoState::kNoFrames:
    case StereoState::kStalled:
    case StereoState::kEncoderMissing:
    case StereoState::kEncoderError:
    case StereoState::kFailed: break;
  }
  return SightReason::kNoSignal;
}

ObstacleCore::ObstacleCore(ObstacleConfig config, std::function<double()> now)
    : config_(std::move(config)),
      now_(std::move(now)),
      ground_(mowbite_obstacles::FlatGround(config_.wheel_radius)),
      sight_(config_.sight) {
  config_.rate = std::clamp(config_.rate, 1.0, 10.0);
  Blind(now_());
}

ObstacleCore::~ObstacleCore() {
  StopWorker();
}

ObstacleKind ClassKinds::KindOf(const std::string& class_name) const {
  if (Contains(ignore, class_name)) return ObstacleKind::kIgnore;
  if (Contains(person, class_name)) return ObstacleKind::kPerson;
  if (Contains(animal, class_name)) return ObstacleKind::kAnimal;
  return ObstacleKind::kObject;
}

bool CheckKinds(const ClassKinds& kinds, const std::vector<std::string>& classes, const std::string& labels_path,
                std::string& error) {
  if (kinds.person.empty()) {
    error = "kind_person is empty";
    return false;
  }
  for (const auto* list : {&kinds.person, &kinds.animal, &kinds.ignore}) {
    for (const std::string& name : *list) {
      if (!Contains(classes, name)) {
        error = "class " + name + " is not in " + labels_path;
        return false;
      }
    }
  }
  return true;
}

Sensitivity ObstacleCore::SetSensitivity(const std::string& name) {
  Sensitivity level = Sensitivity::kNormal;
  for (size_t i = 0; i < kSensitivityNames.size(); ++i) {
    if (name == kSensitivityNames[i] && !std::isnan(config_.object_score[i])) level = static_cast<Sensitivity>(i);
  }
  sensitivity_ = level;
  return level;
}

ObstacleKind ObstacleCore::KindOf(const std::string& class_name) const {
  return config_.kinds.KindOf(class_name);
}

bool ObstacleCore::Load() {
  StopWorker();
  shadow_.reset();
  shapes_.reset();
  not_set_up_ = config_.not_set_up;
  if (!not_set_up_.empty()) return false;
  if (!CheckObjectScores(config_, not_set_up_)) return false;
  std::string error;
  if (Exists(config_.calibration_path) || config_.factory_calibration_path.empty()) {
    if (!ReadStereoCalibration(config_.calibration_path, calibration_, error)) {
      not_set_up_ = "calibration: " + error;
      return false;
    }
    status_.calibration = config_.calibration_path;
  } else {
    if (!ReadFactoryCalibration(config_.factory_calibration_path, calibration_, error)) {
      not_set_up_ = "calibration: " + config_.calibration_path + " missing, factory calibration: " + error;
      return false;
    }
    status_.calibration = "factory " + config_.factory_calibration_path;
  }
  if (calibration_.width != config_.eye_width || calibration_.height != config_.eye_height) {
    not_set_up_ = "calibration is for " + std::to_string(calibration_.width) + "x" +
                  std::to_string(calibration_.height) + ", the eyes are " + std::to_string(config_.eye_width) + "x" +
                  std::to_string(config_.eye_height);
    return false;
  }
  if (!config_.have_mount) {
    not_set_up_ = "no mount";
    return false;
  }
  const EyeLens& lens = calibration_.left;
  const Point2 center = Center(lens);
  Point2 left;
  Point2 right;
  Point2 bottom;
  if (!ToRay(lens, {0.0, center.y}, left) || !ToRay(lens, {config_.eye_width - 1.0, center.y}, right) ||
      !ToRay(lens, {center.x, config_.eye_height - 1.0}, bottom) ||
      !mowbite_obstacles::ViewOf(config_.mount, ground_, {left.x, left.y}, {right.x, right.y}, {bottom.x, bottom.y},
                                 config_.range_max, &view_)) {
    not_set_up_ = "with this mount the camera does not see the ground ahead";
    return false;
  }
  for (const std::string* path : {&config_.library_path, &config_.model_path, &config_.labels_path}) {
    if (!Exists(*path)) {
      not_set_up_ = path->empty() ? "model path not set" : "model: " + *path + " missing";
      return false;
    }
  }
  if (!ReadClassList(config_.labels_path, names_, error)) {
    not_set_up_ = "model: " + error;
    return false;
  }
  if (!CheckKinds(config_.kinds, names_, config_.labels_path, not_set_up_)) return false;
  for (const auto& [name, height] : config_.known_height) {
    if (!Contains(names_, name)) {
      not_set_up_ = "class " + name + " is not in " + config_.labels_path;
      return false;
    }
    if (KindOf(name) != ObstacleKind::kObject) {
      not_set_up_ = "known height for " + name + ": the size probe is only for objects";
      return false;
    }
  }
  auto worker = std::make_shared<InferenceWorker>();
  NpuModel& model = worker->Model();
  if (!model.Open(config_.library_path, config_.model_path, config_.npu_core, error)) {
    not_set_up_ = "model: " + error;
    return false;
  }
  if (!CheckModel(model.Inputs(), model.Outputs(), names_.size(), layout_, error)) {
    model.Close();
    not_set_up_ = "model: " + error;
    return false;
  }
  place_ = PlaceFrame(config_.eye_width, config_.eye_height, Fit::kPad, layout_.width, layout_.height);
  // The decoder keeps what the lowest level takes; Analyse holds each kind to its own score.
  DecodeParams decode = config_.decode;
  for (const double score : config_.object_score) {
    if (!std::isnan(score)) decode.score_threshold = std::min(decode.score_threshold, static_cast<float>(score));
  }
  worker->Start(layout_, decode);
  worker_ = std::move(worker);
  if (!config_.shadow.model_path.empty()) {
    shadow_ = std::make_unique<ShadowModel>(config_.shadow, config_.library_path, config_.eye_width,
                                            config_.eye_height, WallSeconds);
    shadow_->Start(now_());
  }
  if (config_.find_shapes) {
    ShapeFinder finder;
    // The obstacles of the model go on without the shapes.
    if (finder.Prepare(calibration_, config_.mount, config_.wheel_radius, config_.shape, error)) {
      shapes_ = std::make_unique<ShapeWorker>(
          [finder = std::move(finder)](const HalfPair& half) mutable { return finder.Find(half); });
    } else {
      status_.shape = "off: " + error;
    }
  }
  return true;
}

void ObstacleCore::StopWorker() {
  if (!worker_) return;
  // A run that hangs keeps its thread; the process ends anyway.
  worker_->Stop(config_.slow_run_s);
  worker_.reset();
  busy_ = false;
  finds_.reset();
  second_seen_.clear();
  second_person_ = false;
}

void ObstacleCore::OnFrame(const CapturedFrame& frame, double now, const FrameContext& context) {
  sight_.Frame(now);
  if (!capturing_) {
    capturing_ = true;
    epoch_++;
  }
  if (!worker_ || busy_ || finds_ || now < next_submit_) return;
  const size_t lines = config_.eye_height;
  if (frame.data == nullptr || frame.stride < 4 * config_.eye_width || frame.bytes < frame.stride * lines) return;
  job_.frame.assign(frame.data, frame.data + frame.stride * lines);
  job_.line_bytes = frame.stride;
  job_.taken = static_cast<double>(frame.timestamp_us) / 1e6;
  job_.submitted = now;
  job_.epoch = epoch_;
  const StereoPair pair = PairOf(job_.frame.data(), config_.eye_width, config_.eye_height, job_.line_bytes);
  SightSample sample = MeasureSight(pair, config_.sight.bright_value);
  sample.taken = now;
  sample.at_max_gain = context.at_max_gain;
  sample.matched = context.moving ? MatchedShare(calibration_, pair, config_.match) : -1.0;
  sight_.Add(sample);
  ConvertYuyv(job_.frame.data(), config_.eye_width, config_.eye_height, job_.line_bytes, place_, config_.swap_rb,
              layout_.width, layout_.height, worker_->Input());
  worker_->Submit();
  busy_ = true;
  if (shadow_) shadow_->Offer(job_.frame, job_.line_bytes, job_.taken, now);
  if (shapes_) shapes_->Offer(pair, job_.taken);
  next_submit_ = std::max(next_submit_ + 1.0 / config_.rate, now);
  if (last_submit_ >= 0.0 && now > last_submit_) {
    const double rate = 1.0 / (now - last_submit_);
    status_.rate = status_.rate == 0.0 ? rate : status_.rate + 0.3 * (rate - status_.rate);
  }
  last_submit_ = now;
}

void ObstacleCore::OnStop() {
  capturing_ = false;
  Blind(now_());
  sight_.Reset();
  last_result_ = -1.0;
  last_submit_ = -1.0;
  status_.rate = 0.0;
}

bool ObstacleCore::CheckWorker(double now) {
  if (busy_ && now - job_.submitted > config_.hang_s) {
    status_.exit_code = kExitSlowNpu;
    status_.last = "inference has not ended after " + Fixed(config_.hang_s, "%.1f") + " s";
    return false;
  }
  return true;
}

bool ObstacleCore::Poll(double now, const StereoStatus& camera, ObstacleReport& report) {
  if (status_.exit_code != kExitNone || !CheckWorker(now)) return false;
  if (shadow_) {
    shadow_->Poll(now);
    if (config_.shadow.counts) status_.second_off = shadow_->OffReason();
  }
  InferenceWorker::Result result;
  if (busy_ && worker_->Take(result)) {
    busy_ = false;
    if (!result.ok) {
      status_.exit_code = kExitSlowNpu;
      status_.last = result.error;
      return false;
    }
    status_.infer_ms = result.run_s * 1000.0;
    if (result.run_s <= config_.slow_run_s) {
      slow_runs_ = 0;
    } else if (++slow_runs_ >= config_.max_slow_runs) {
      status_.exit_code = kExitSlowNpu;
      status_.last = "inference over " + Fixed(config_.slow_run_s, "%.1f") + " s " + std::to_string(slow_runs_) +
                     " times in a row";
      return false;
    }
    finds_ = FindsOf(result.detections);
    finds_at_ = now;
    if (shadow_) {
      SeenKinds seen;
      for (const ModelFind& find : *finds_) seen.Add(find.kind, find.box.score, find.class_name);
      shadow_->Main(job_.taken, seen);
    }
  }
  if (finds_ && !WaitsForSecond(now)) {
    const std::vector<ModelFind> finds = std::move(*finds_);
    finds_.reset();
    // A result of a frame from before the camera last stopped is dropped, so is one of a frame too old; the frame time
    // of the driver counts only where it is not younger than the submission.
    const double age = now - std::min(job_.taken, job_.submitted);
    if (capturing_ && camera.capturing && job_.epoch == epoch_ && age <= config_.max_result_age_s) {
      last_result_ = now;
      std::string detail;
      if (sight_.Reason(now, detail) == SightReason::kNone) {
        report = ObstacleReport{};
        report.taken = job_.taken;
        report.view = view_;
        report.person = Analyse(finds, report);
        Photos(report.person, report);
        last_report_ = now;
        return true;
      }
    }
  }
  SightReason reason = SightReason::kNone;
  std::string detail;
  if (!not_set_up_.empty()) {
    reason = SightReason::kNotSetUp;
    detail = not_set_up_;
  } else if (!camera.capturing) {
    reason = CameraReason(camera.state);
    detail = camera.detail;
  } else {
    reason = sight_.Reason(now, detail);
    if (reason == SightReason::kNone && (last_result_ < 0.0 || now - last_result_ > config_.late_s)) {
      reason = SightReason::kNoSignal;
      detail = last_result_ < 0.0 ? "no analysis yet" : "no analysis for " + Fixed(now - last_result_, "%.1f") + " s";
    }
  }
  // With sight the next analysis brings the report.
  if (reason == SightReason::kNone) return false;
  Blind(now);
  if (last_report_ >= 0.0 && now - last_report_ < 1.0 / config_.rate) return false;
  NoSight(now, reason, detail, report);
  last_report_ = now;
  return true;
}

void ObstacleCore::NoSight(double now, SightReason reason, const std::string& detail, ObstacleReport& report) {
  report = ObstacleReport{};
  report.taken = now;
  report.reason = reason;
  report.detail = detail;
  report.view = view_;
}

std::vector<ModelFind> ObstacleCore::FindsOf(const std::vector<Detection>& detections) const {
  std::vector<ModelFind> finds;
  const auto object_score = static_cast<float>(ObjectScore(config_, sensitivity_));
  for (const Detection& d : detections) {
    const std::string name = d.class_id < names_.size() ? names_[d.class_id] : std::to_string(d.class_id);
    const ObstacleKind kind = KindOf(name);
    if (d.score >= (kind == ObstacleKind::kObject ? object_score : config_.decode.score_threshold)) {
      finds.push_back({kind, name, ToSource(d, place_)});
    }
  }
  return finds;
}

bool ObstacleCore::WaitsForSecond(double now) const {
  // Never so long that the camera counts as without sight (late_s).
  return shadow_ && config_.shadow.counts && shadow_->Pending(job_.taken) &&
         now - finds_at_ < config_.shadow.wait_s &&
         (last_result_ < 0.0 || now - last_result_ < config_.late_s - kSightSpare);
}

bool ObstacleCore::SameThing(const FoundObstacle& second, size_t by_main, std::vector<FoundObstacle>& obstacles) {
  for (size_t i = 0; i < by_main; ++i) {
    FoundObstacle& main = obstacles[i];
    if (main.kind != second.kind ||
        std::max(ShareInside(main.box, second.box), ShareInside(second.box, main.box)) < kSameShare ||
        std::hypot(main.spot.x - second.spot.x, main.spot.y - second.spot.y) > kSamePlace) {
      continue;
    }
    const bool nearer = std::hypot(second.spot.x, second.spot.y) < std::hypot(main.spot.x, main.spot.y);
    const FoundObstacle& surer = second.score > main.score ? second : main;
    FoundObstacle both = nearer ? second : main;
    both.class_name = surer.class_name;
    both.score = surer.score;
    both.radius = std::max(main.radius, second.radius);
    main = std::move(both);
    return true;
  }
  return false;
}

std::vector<std::string> ObstacleCore::TakeShadowLines() {
  return shadow_ ? shadow_->TakeLines() : std::vector<std::string>{};
}

bool ObstacleCore::Analyse(const std::vector<ModelFind>& finds, ObstacleReport& report) {
  const StereoPair pair = PairOf(job_.frame.data(), config_.eye_width, config_.eye_height, job_.line_bytes);
  std::string text;
  bool person = false;
  std::vector<Named> named;
  // by_main: how many of the obstacles are of the main model, for a find of the second one.
  const auto take = [&](const ModelFind& find, std::optional<size_t> by_main) -> Placing {
    FoundObstacle found;
    found.kind = find.kind;
    person = person || found.kind == ObstacleKind::kPerson;
    // With shapes an ignored thing gets a place too, so that it is not told as one without a name.
    if (found.kind == ObstacleKind::kIgnore && !shapes_) return Placing::kNone;
    found.class_name = find.class_name;
    found.score = find.box.score;
    const Placing placing = Locate(find.box, pair, found);
    const bool placed = placing == Placing::kPlaced || placing == Placing::kMayBeNearer;
    if (shapes_ && placed) {
      named.push_back({found.box, std::hypot(found.spot.x - config_.mount.x, found.spot.y - config_.mount.y) -
                                      found.radius});
    }
    if (found.kind == ObstacleKind::kIgnore) return placing;
    if (by_main && placed && SameThing(found, *by_main, report.obstacles)) return placing;
    const std::string name = (by_main ? "own " : "") + find.class_name;
    if ((found.kind == ObstacleKind::kPerson || found.kind == ObstacleKind::kAnimal) &&
        (placing == Placing::kNone || placing == Placing::kMayBeNearer)) {
      // A person or an animal without a sure place is told by its directions.
      if (placing == Placing::kNone && report.unplaced.size() < kLastShown) {
        text += (text.empty() ? "" : ", ") + name + " " + Fixed(found.score, "%.2f") + " without a place";
      }
      report.unplaced.push_back(DirectionsOf(find.box, found.kind, report.view));
      status_.unplaced++;
    }
    if (!placed) return placing;
    if (report.obstacles.size() < kLastShown) {
      text += (text.empty() ? "" : ", ") + name + " " + Fixed(found.score, "%.2f") + " at " +
              Fixed(std::hypot(found.spot.x, found.spot.y), "%.1f") + " m" +
              (placing == Placing::kMayBeNearer ? " or nearer" : "");
    }
    report.obstacles.push_back(std::move(found));
    return placing;
  };
  for (const ModelFind& find : finds) take(find, std::nullopt);
  if (shadow_ && config_.shadow.counts && shadow_->Running()) {
    if (const std::vector<ModelFind>* living = shadow_->LivingIn(report.taken)) {
      second_seen_.clear();
      second_person_ = false;
      const size_t by_main = report.obstacles.size();
      for (const ModelFind& find : *living) {
        second_person_ = second_person_ || find.kind == ObstacleKind::kPerson;
        if (take(find, by_main) == Placing::kTooFar) continue;
        second_seen_.push_back(DirectionsOf(find.box, find.kind, report.view));
      }
    } else {
      // What it saw last is not seen free by a frame it has not looked at.
      shadow_->Missed();
      report.unplaced.insert(report.unplaced.end(), second_seen_.begin(), second_seen_.end());
      person = person || second_person_;
    }
  }
  if (report.obstacles.size() > kLastShown) {
    text += " (+" + std::to_string(report.obstacles.size() - kLastShown) + ")";
  }
  if (report.unplaced.size() > kMaxUnplaced) {
    // One sector per kind holds them all.
    std::vector<UnplacedSight> merged;
    for (const UnplacedSight& u : report.unplaced) {
      const auto same = std::find_if(merged.begin(), merged.end(), [&u](const auto& m) { return m.kind == u.kind; });
      if (same == merged.end()) {
        merged.push_back(u);
      } else {
        same->angle_left = std::max(same->angle_left, u.angle_left);
        same->angle_right = std::min(same->angle_right, u.angle_right);
      }
    }
    report.unplaced = std::move(merged);
  }
  status_.last = text.empty() ? "none" : text;
  status_.analyses++;
  if (shapes_) AddShapes(named, report);
  return person;
}

void ObstacleCore::AddShapes(const std::vector<Named>& named, ObstacleReport& report) {
  std::optional<ShapeResult> seen = shapes_->Take(report.taken);
  if (!seen) {
    status_.late++;
    status_.shape = "late (" + std::to_string(status_.late) + " so far)";
    return;
  }
  report.shape_range = seen->range;
  for (const ShapeFind& find : seen->finds) {
    const bool known = std::any_of(named.begin(), named.end(), [&find](const Named& n) {
      return ShareInside(find.box, n.box) >= kSameShare && find.range > n.range - kInFront;
    });
    if (!known) report.shapes.push_back(find);
  }
  status_.shape = report.shapes.empty() ? "none"
                                        : std::to_string(report.shapes.size()) + ", the nearest at " +
                                              Fixed(report.shapes.front().range, "%.1f") + " m";
  status_.shape += ", ground to " + Fixed(seen->range, "%.1f") + " m, " + Fixed(seen->run_s * 1000.0, "%.0f") + " ms";
}

void ObstacleCore::Photos(bool person, ObstacleReport& report) {
  if (person) last_person_ = report.taken;
  const bool wanted = photos_wanted_;
  const bool people = photos_people_;
  if (!wanted || people || person) held_.reset();
  if (held_ && report.taken >= held_->taken + kPeopleWindow) {
    report.photo = std::move(*held_);
    held_.reset();
  }
  const double now = now_();
  // Without photos of persons none for a shape alone: it could be one.
  const bool found = !report.obstacles.empty() || (people && !report.shapes.empty());
  if (!wanted || !found || held_ || !report.photo.jpeg.empty() ||
      (last_photo_ >= 0.0 && now - last_photo_ < config_.photo_interval_s)) {
    return;
  }
  // A person or a camera without sight within the window before the frame, or in it: no photo of it.
  if (!people && (report.taken - last_person_ <= kPeopleWindow || report.taken - last_blind_ <= kPeopleWindow)) return;
  MakePhoto(report);
  if (report.photo.jpeg.empty()) return;
  last_photo_ = now;
  if (!people) held_ = std::exchange(report.photo, {});
}

void ObstacleCore::Blind(double now) {
  last_blind_ = now;
  held_.reset();
}

UnplacedSight ObstacleCore::DirectionsOf(const Detection& d, ObstacleKind kind,
                                         const mowbite_obstacles::View& view) const {
  double left = -std::numeric_limits<double>::infinity();
  double right = std::numeric_limits<double>::infinity();
  const double x1 = d.x1, x2 = d.x2;
  const double y = 0.5 * (d.y1 + d.y2);
  for (const double x : {x1, 0.5 * (x1 + x2), x2}) {
    Point2 ray;
    if (!ToRay(calibration_.left, {x, y}, ray)) continue;
    const mowbite_obstacles::Vec3 along = mowbite_obstacles::RayInBase(config_.mount, {ray.x, ray.y});
    if (std::hypot(along.x, along.y) < 1e-6) continue;
    const double angle = std::atan2(along.y, along.x);
    left = std::max(left, angle);
    right = std::min(right, angle);
  }
  if (left < right) {
    left = view.angle_left;
    right = view.angle_right;
  }
  return {kind, std::clamp(left, view.angle_right, view.angle_left),
          std::clamp(right, view.angle_right, view.angle_left)};
}

Placing PlacedByGround(const mowbite_obstacles::Footprint& ground, const mowbite_obstacles::BoxRays& box,
                       ObstacleKind kind) {
  using mowbite_obstacles::GroundResult;
  if (ground.result == GroundResult::kAboveHorizon) return Placing::kNone;
  const double size =
      kind == ObstacleKind::kAnimal ? mowbite_obstacles::kSmallAnimal : mowbite_obstacles::kSmallPerson;
  const bool near = mowbite_obstacles::MayStandNear(box, size);
  if (ground.result == GroundResult::kTooFar) return near ? Placing::kNone : Placing::kTooFar;
  return near && ground.range > mowbite_obstacles::kNear ? Placing::kMayBeNearer : Placing::kPlaced;
}

Placing ObstacleCore::Locate(const Detection& d, const StereoPair& pair, FoundObstacle& found) const {
  using mowbite_obstacles::Footprint;
  using mowbite_obstacles::GroundResult;
  const EyeLens& lens = calibration_.left;
  found.box = {d.x1, d.y1, d.x2, d.y2};
  found.cut_bottom = d.y2 >= config_.eye_height - 1.0 - config_.box_edge_px;
  const bool cut_top = d.y1 <= config_.box_edge_px;
  const double middle = 0.5 * (d.x1 + d.x2);
  mowbite_obstacles::BoxRays rays;
  Point2 bottom;
  Point2 bottom_left;
  Point2 bottom_right;
  Point2 top;
  // The middle of the lower edge gives the place. The lower corners give the width and the upper edge the height:
  // where the lens model has no ray for them, the place stands without them.
  const bool have_bottom = ToRay(lens, {middle, d.y2}, bottom);
  const bool have_sides = ToRay(lens, {d.x1, d.y2}, bottom_left) && ToRay(lens, {d.x2, d.y2}, bottom_right);
  const bool have_top = ToRay(lens, {middle, d.y1}, top);
  rays.bottom = {bottom.x, bottom.y};
  rays.bottom_left = have_sides ? mowbite_obstacles::Ray{bottom_left.x, bottom_left.y} : rays.bottom;
  rays.bottom_right = have_sides ? mowbite_obstacles::Ray{bottom_right.x, bottom_right.y} : rays.bottom;
  rays.top = have_top ? mowbite_obstacles::Ray{top.x, top.y} : rays.bottom;
  rays.cut_bottom = found.cut_bottom;
  rays.cut_top = cut_top || !have_top;
  const mowbite_obstacles::Errors errors{config_.box_edge_px / FocalX(lens), config_.pitch_sigma, config_.height_sigma};
  Footprint ground;
  if (have_bottom) ground = FootprintOf(config_.mount, ground_, rays, errors, config_.range_max);
  const bool on_ground = have_bottom && ground.result == GroundResult::kOk;

  bool stereo = false;
  double depth = 0.0;
  mowbite_obstacles::Spot stereo_spot;
  const BoxDepth box_depth = DepthOfBox(calibration_, pair, found.box, config_.match, config_.box_depth);
  Point2 ray;
  if (box_depth.ok && ToRay(lens, box_depth.pixel, ray)) {
    depth = box_depth.depth;
    double sigma = depth * depth / DisparityAtOneMeter(calibration_) *
                   (config_.disparity_noise_px + std::abs(config_.disparity_bias_px));
    // Size probe: stereo on something in front of the thing (grass) gives a depth far too small.
    const auto known = config_.known_height.find(found.class_name);
    if (known != config_.known_height.end() && !found.cut_bottom && !cut_top && d.y2 > d.y1) {
      const double by_size = FocalY(lens) * known->second / (d.y2 - d.y1);
      if (depth < config_.size_ratio * by_size) {
        sigma = std::max(config_.size_sigma_share * by_size, by_size - depth);
        depth = by_size;
      }
    }
    stereo_spot = mowbite_obstacles::StereoSpot(config_.mount, {ray.x, ray.y}, depth, sigma, errors.ray);
    stereo = true;
  }
  Placing placing = Placing::kPlaced;
  if (on_ground && stereo) {
    const mowbite_obstacles::Fused fused = mowbite_obstacles::Fuse(ground.spot, stereo_spot, config_.fuse_gate);
    found.spot = fused.spot;
    found.agrees = fused.agrees;
    found.from = PositionFrom::kBoth;
  } else if (stereo) {
    found.spot = stereo_spot;
    found.from = PositionFrom::kStereo;
  } else {
    placing = PlacedByGround(ground, rays, found.kind);
    if (!on_ground) return placing;
    found.spot = ground.spot;
    found.from = PositionFrom::kGround;
  }
  if (on_ground) {
    // Without the corners: half the width of the box at the range of the footprint.
    found.radius = have_sides ? ground.radius : 0.5 * (d.x2 - d.x1) * ground.range / FocalX(lens);
    found.height = have_top ? ground.height : std::numeric_limits<double>::quiet_NaN();
  } else {
    found.radius = 0.5 * (d.x2 - d.x1) * depth / FocalX(lens);
    found.height = found.cut_bottom || cut_top ? std::numeric_limits<double>::quiet_NaN()
                                               : (d.y2 - d.y1) * depth / FocalY(lens);
  }
  return placing;
}

void ObstacleCore::MakePhoto(ObstacleReport& report) {
  std::string error;
  for (int quality = config_.photo_quality; quality >= kLowestQuality; quality -= kQualityStep) {
    if (!jpeg_.Encode(job_.frame.data(), config_.eye_width, config_.eye_height, job_.line_bytes, quality,
                      report.photo.jpeg, error)) {
      break;
    }
    if (report.photo.jpeg.size() <= config_.photo_max_bytes) {
      report.photo.width = config_.eye_width;
      report.photo.height = config_.eye_height;
      report.photo.taken = report.taken;
      return;
    }
  }
  report.photo.jpeg.clear();
}

}  // namespace tron_vision
