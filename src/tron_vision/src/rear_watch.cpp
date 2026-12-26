#include "tron_vision/rear_watch.h"

#include <sys/stat.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <thread>
#include <utility>

#include "tron_vision/model_check.h"

namespace tron_vision {

namespace {

constexpr size_t kLastShown = 3;
// Periods without an analysis before the watch counts as without sight, as the OS counts a watch stale.
constexpr double kLatePeriods = 2.5;
constexpr double kTwoPi = 2.0 * M_PI;

// Nothing is there; what is there and cannot be read fails when the model opens.
bool Missing(const std::string& path) {
  struct stat st {};
  return stat(path.c_str(), &st) != 0 && (errno == ENOENT || errno == ENOTDIR);
}

std::string Fixed(double value, const char* format) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), format, value);
  return buf;
}

// An angle within [0, 2 pi).
double Turn(double angle) {
  angle = std::fmod(angle, kTwoPi);
  return angle < 0.0 ? angle + kTwoPi : angle;
}

// The smallest scale of the decoder in eighths that still gives the model input as many pixels as it takes.
JpegScale ScaleFor(const Placement& full) {
  for (int n = 1; n < 8; n++) {
    if (full.src_w * static_cast<float>(n) / 8.0F >= static_cast<float>(full.dst_w) &&
        full.src_h * static_cast<float>(n) / 8.0F >= static_cast<float>(full.dst_h)) {
      return {n, 8};
    }
  }
  return {1, 1};
}

}  // namespace

SightReason SightOf(DockReason reason) {
  switch (reason) {
    case DockReason::kTooDark: return SightReason::kTooDark;
    case DockReason::kTooBright: return SightReason::kTooBright;
    case DockReason::kLockedAfterCrash: return SightReason::kLockedAfterCrash;
    case DockReason::kTooHot: return SightReason::kTooHot;
    case DockReason::kNone:
    case DockReason::kNoMarker:
    case DockReason::kMarkerClipped:
    case DockReason::kMarkerAmbiguous:
    case DockReason::kBlurred:
    case DockReason::kFitRejected:
    case DockReason::kNotSetUp:
    case DockReason::kNoSignal: break;
  }
  return SightReason::kNoSignal;
}

RearWatch::RearWatch(RearWatchConfig config, LastRequest last_request)
    : config_(std::move(config)),
      last_request_(std::move(last_request)),
      mount_{config_.mount.x, config_.mount.y,     config_.mount.z,
             config_.mount.roll, config_.mount.pitch, config_.mount.yaw},
      ground_(mowbite_obstacles::FlatGround(config_.wheel_radius)),
      sight_(config_.sight) {
  config_.rate = std::clamp(config_.rate, 1.0, 10.0);
}

RearWatch::~RearWatch() {
  // A run that hangs keeps its thread; the process ends anyway.
  if (worker_) worker_->Stop(config_.slow_run_s);
}

bool RearWatch::Prepare() {
  if (worker_) worker_->Stop(config_.slow_run_s);
  worker_.reset();
  busy_ = false;
  opening_.reset();
  not_set_up_ = config_.not_set_up;
  if (!not_set_up_.empty()) return false;
  const LensModel& lens = config_.lens;
  // The view and a box cut at the top or bottom are those of the part of the image the model sees.
  const Placement used = PlaceFrame(config_.width, config_.height, config_.fit, kModelWidth, kModelHeight);
  used_top_ = used.src_y;
  used_bottom_ = used.src_y + used.src_h - 1.0;
  Point2 left;
  Point2 right;
  Point2 bottom;
  if (!ToRay(lens, {used.src_x, lens.cy}, left) || !ToRay(lens, {used.src_x + used.src_w - 1.0, lens.cy}, right) ||
      !ToRay(lens, {lens.cx, used_bottom_}, bottom) ||
      !mowbite_obstacles::ViewOf(mount_, ground_, {left.x, left.y}, {right.x, right.y}, {bottom.x, bottom.y},
                                 config_.range_max, &view_)) {
    not_set_up_ = "with this mount the camera does not see the ground behind";
    return false;
  }
  for (const std::string* path : {&config_.library_path, &config_.model_path, &config_.labels_path}) {
    if (Missing(*path)) {
      not_set_up_ = path->empty() ? "model path not set" : "model: " + *path + " missing";
      return false;
    }
  }
  scale_ = ScaleFor(used);
  decoded_width_ = ScaledSize(config_.width, scale_);
  decoded_height_ = ScaledSize(config_.height, scale_);
  place_ = PlaceFrame(decoded_width_, decoded_height_, config_.fit, kModelWidth, kModelHeight);
  return true;
}

void RearWatch::StartLoad() {
  if (!Prepare()) return;
  auto opening = std::make_shared<Opening>();
  std::thread([opening, library = config_.library_path, path = config_.model_path, labels = config_.labels_path,
               kinds = config_.kinds, core = config_.npu_core] {
    NpuModel& model = opening->worker->Model();
    std::vector<std::string> names;
    ModelLayout layout;
    std::string error;
    if (ReadClassList(labels, names, error) && CheckKinds(kinds, names, labels, error) &&
        model.Open(library, path, core, error) &&
        !CheckModel(model.Inputs(), model.Outputs(), names.size(), layout, error)) {
      model.Close();
    }
    std::lock_guard<std::mutex> lock(opening->mutex);
    opening->names = std::move(names);
    opening->layout = layout;
    opening->error = error;
    opening->done = true;
  }).detach();
  opening_ = std::move(opening);
}

bool RearWatch::Load() {
  StartLoad();
  while (opening_) {
    CheckOpening(0.0);
    if (opening_) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return worker_ != nullptr;
}

void RearWatch::CheckOpening(double now) {
  if (!opening_) return;
  {
    std::lock_guard<std::mutex> lock(opening_->mutex);
    if (!opening_->done) return;
  }
  const std::shared_ptr<Opening> opening = std::move(opening_);
  std::string error = opening->error;
  // The view and placement come from Prepare, before the model is open: for the portrait input only.
  if (error.empty() && (opening->layout.width != kModelWidth || opening->layout.height != kModelHeight)) {
    error = "the rear watch takes a portrait input [1,640,480,3]";
  }
  if (!error.empty()) {
    Stop("model: " + error, now, true);
    return;
  }
  names_ = std::move(opening->names);
  layout_ = opening->layout;
  job_ = std::make_shared<Job>();
  opening->worker->Start(layout_, config_.decode);
  worker_ = opening->worker;
  stopped_.clear();
}

bool RearWatch::Asked(double now) const {
  const double at = last_request_();
  return at >= 0.0 && now < at + config_.request_hold_s;
}

bool RearWatch::Wanted(double now) {
  return worker_ != nullptr && Asked(now);
}

void RearWatch::OnFrame(const CapturedFrame& jpeg, double now) {
  sight_.Frame(now);
  if (!capturing_) {
    capturing_ = true;
    epoch_++;
  }
  if (!worker_ || busy_ || now < next_submit_ || !Asked(now)) return;
  if (jpeg.data == nullptr || jpeg.bytes == 0) return;
  Job& job = *job_;
  job.jpeg.assign(jpeg.data, jpeg.data + jpeg.bytes);
  job.taken = static_cast<double>(jpeg.timestamp_us) / 1e6;
  job.submitted = now;
  job.epoch = epoch_;
  // The worker decodes; the job is shared, so a run that never ends leaves nothing behind it freed.
  worker_->Submit([job = job_, scale = scale_, place = place_, width = config_.width, height = config_.height,
                   swap_rb = config_.swap_rb, bright = config_.sight.bright_value, model_w = layout_.width,
                   model_h = layout_.height](std::vector<uint8_t>& input, std::string& error) {
    if (!job->decoder.Decode(job->jpeg.data(), job->jpeg.size(), width, height, scale, job->rgb, error)) return false;
    const uint32_t w = ScaledSize(width, scale);
    const uint32_t h = ScaledSize(height, scale);
    job->sample = MeasureRgbSight(job->rgb.data(), w, h, bright);
    ConvertRgb(job->rgb.data(), w, h, place, swap_rb, model_w, model_h, input);
    return true;
  });
  busy_ = true;
  // The next one period on; after a pause, or more than a period late, one period from now.
  const double period = 1.0 / config_.rate;
  next_submit_ = next_submit_ + period < now ? now + period : next_submit_ + period;
  if (last_submit_ >= 0.0 && now > last_submit_) {
    const double rate = 1.0 / (now - last_submit_);
    status_.rate = status_.rate == 0.0 ? rate : status_.rate + 0.3 * (rate - status_.rate);
  }
  last_submit_ = now;
}

void RearWatch::OnCameraDown(DockReason reason, const std::string& detail) {
  capturing_ = false;
  down_reason_ = SightOf(reason);
  down_detail_ = detail;
  sight_.Reset();
  last_result_ = -1.0;
  last_submit_ = -1.0;
  status_.rate = 0.0;
}

void RearWatch::Forget() {
  // A result still on its way belongs to the request that ended.
  epoch_++;
  sight_.Reset();
  last_result_ = -1.0;
  last_report_ = -1.0;
  last_submit_ = -1.0;
  next_submit_ = 0.0;
  status_.rate = 0.0;
}

void RearWatch::Stop(const std::string& why, double now, bool again) {
  stopped_ = why;
  status_.last = why;
  if (worker_) worker_->Stop(0.0);
  worker_.reset();
  busy_ = false;
  reload_at_ = again && reloads_ < config_.max_reloads ? now + config_.reload_wait_s : -1.0;
}

bool RearWatch::Poll(double now, ObstacleReport& report) {
  CheckOpening(now);
  if (reload_at_ >= 0.0 && now >= reload_at_) {
    reload_at_ = -1.0;
    reloads_++;
    slow_runs_ = 0;
    StartLoad();
    // What was there at the start and is gone now is no missing setup.
    if (!not_set_up_.empty()) Stop(std::exchange(not_set_up_, {}), now, true);
  }
  const bool asked = Asked(now);
  if (asked_ && !asked) Forget();
  asked_ = asked;
  if (!asked && not_set_up_.empty()) return false;
  InferenceWorker::Result result;
  if (worker_ && busy_ && worker_->Take(result)) {
    busy_ = false;
    if (result.ok && result.skipped.empty() && result.run_s <= config_.slow_run_s) {
      slow_runs_ = 0;
      reloads_ = 0;
    }
    if (!result.ok) {
      Stop("inference: " + result.error, now, true);
    } else if (!result.skipped.empty()) {
      status_.last = "broken image: " + result.skipped;
    } else if (result.run_s > config_.slow_run_s && ++slow_runs_ >= config_.max_slow_runs) {
      Stop("inference over " + Fixed(config_.slow_run_s, "%.1f") + " s " + std::to_string(slow_runs_) +
               " times in a row",
           now, true);
    } else if (capturing_ && job_->epoch == epoch_) {
      status_.infer_ms = result.run_s * 1000.0;
      SightSample sample = job_->sample;
      sample.taken = job_->submitted;
      sight_.Add(sample);
      // The frame time of the driver counts only where it is not younger than the submission.
      const double age = now - std::min(job_->taken, job_->submitted);
      std::string detail;
      if (age <= config_.max_result_age_s) {
        last_result_ = now;
        if (sight_.Reason(now, detail) == SightReason::kNone) {
          report = ObstacleReport{};
          report.taken = job_->taken;
          report.view = view_;
          Analyse(result.detections, report);
          last_report_ = now;
          return true;
        }
      }
    }
  } else if (worker_ && busy_ && now - job_->submitted > config_.hang_s) {
    // Only without a result: one that came after the last request ended waits here for the next.
    Stop("inference has not ended after " + Fixed(config_.hang_s, "%.1f") + " s", now, false);
  }
  SightReason reason = SightReason::kNone;
  std::string detail;
  if (!not_set_up_.empty()) {
    reason = SightReason::kNotSetUp;
    detail = not_set_up_;
  } else if (!stopped_.empty()) {
    reason = SightReason::kNoSignal;
    detail = stopped_;
  } else if (!worker_) {
    reason = SightReason::kNoSignal;
    detail = "model not open yet";
  } else if (!capturing_) {
    reason = down_reason_;
    detail = down_detail_;
  } else {
    reason = sight_.Reason(now, detail);
    if (reason == SightReason::kNone && (last_result_ < 0.0 || now - last_result_ > kLatePeriods / config_.rate)) {
      reason = SightReason::kNoSignal;
      detail = last_result_ < 0.0 ? "no analysis yet" : "no analysis for " + Fixed(now - last_result_, "%.1f") + " s";
    }
  }
  // With sight the next analysis brings the report.
  if (reason == SightReason::kNone) return false;
  if (last_report_ >= 0.0 && now - last_report_ < 1.0 / config_.rate) return false;
  NoSight(now, reason, detail, report);
  last_report_ = now;
  return true;
}

void RearWatch::NoSight(double now, SightReason reason, const std::string& detail, ObstacleReport& report) {
  report = ObstacleReport{};
  report.taken = now;
  report.reason = reason;
  report.detail = detail;
  report.view = view_;
}

void RearWatch::Analyse(const std::vector<Detection>& detections, ObstacleReport& report) {
  const double sx = static_cast<double>(config_.width) / decoded_width_;
  const double sy = static_cast<double>(config_.height) / decoded_height_;
  std::string text;
  for (const Detection& d : detections) {
    Detection box = ToSource(d, place_);
    box.x1 = static_cast<float>(box.x1 * sx);
    box.x2 = static_cast<float>(box.x2 * sx);
    box.y1 = static_cast<float>(box.y1 * sy);
    box.y2 = static_cast<float>(box.y2 * sy);
    const std::string name = box.class_id < names_.size() ? names_[box.class_id] : std::to_string(box.class_id);
    FoundObstacle found;
    found.kind = config_.kinds.KindOf(name);
    if (found.kind == ObstacleKind::kIgnore) continue;
    report.person = report.person || found.kind == ObstacleKind::kPerson;
    found.class_name = name;
    found.score = box.score;
    const Placing placing = Locate(box, found);
    if ((found.kind == ObstacleKind::kPerson || found.kind == ObstacleKind::kAnimal) &&
        (placing == Placing::kNone || placing == Placing::kMayBeNearer)) {
      // A person or an animal without a sure place is told by its directions.
      if (placing == Placing::kNone && report.unplaced.size() < kLastShown) {
        text += (text.empty() ? "" : ", ") + name + " " + Fixed(box.score, "%.2f") + " without a place";
      }
      report.unplaced.push_back(DirectionsOf(box, found.kind));
      status_.unplaced++;
    }
    if (placing == Placing::kNone || placing == Placing::kTooFar) continue;
    if (report.obstacles.size() < kLastShown) {
      text += (text.empty() ? "" : ", ") + name + " " + Fixed(box.score, "%.2f") + " at " +
              Fixed(std::hypot(found.spot.x, found.spot.y), "%.1f") + " m" +
              (placing == Placing::kMayBeNearer ? " or nearer" : "");
    }
    report.obstacles.push_back(std::move(found));
  }
  if (report.obstacles.size() > kLastShown) {
    text += " (+" + std::to_string(report.obstacles.size() - kLastShown) + ")";
  }
  if (report.unplaced.size() > kMaxUnplaced) {
    // One sector per kind holds them all; counted from the right edge of the view, which may lie across +-pi.
    const double right = view_.angle_right;
    std::vector<UnplacedSight> merged;
    for (const UnplacedSight& u : report.unplaced) {
      const auto same = std::find_if(merged.begin(), merged.end(), [&u](const auto& m) { return m.kind == u.kind; });
      if (same == merged.end()) {
        merged.push_back(u);
      } else {
        if (Turn(u.angle_left - right) > Turn(same->angle_left - right)) same->angle_left = u.angle_left;
        if (Turn(u.angle_right - right) < Turn(same->angle_right - right)) same->angle_right = u.angle_right;
      }
    }
    report.unplaced = std::move(merged);
  }
  status_.last = text.empty() ? "none" : text;
  status_.analyses++;
}

Placing RearWatch::Locate(const Detection& d, FoundObstacle& found) const {
  const LensModel& lens = config_.lens;
  found.box = {d.x1, d.y1, d.x2, d.y2};
  found.cut_bottom = d.y2 >= used_bottom_ - config_.box_edge_px;
  const double middle = 0.5 * (d.x1 + d.x2);
  Point2 bottom;
  Point2 bottom_left;
  Point2 bottom_right;
  Point2 top;
  if (!ToRay(lens, {middle, d.y2}, bottom)) return Placing::kNone;
  // The lower corners give the width and the upper edge the height: where the lens model has no ray for them, the
  // place stands without them.
  const bool have_sides = ToRay(lens, {d.x1, d.y2}, bottom_left) && ToRay(lens, {d.x2, d.y2}, bottom_right);
  const bool have_top = ToRay(lens, {middle, d.y1}, top);
  mowbite_obstacles::BoxRays rays;
  rays.bottom = {bottom.x, bottom.y};
  rays.bottom_left = have_sides ? mowbite_obstacles::Ray{bottom_left.x, bottom_left.y} : rays.bottom;
  rays.bottom_right = have_sides ? mowbite_obstacles::Ray{bottom_right.x, bottom_right.y} : rays.bottom;
  rays.top = have_top ? mowbite_obstacles::Ray{top.x, top.y} : rays.bottom;
  rays.cut_bottom = found.cut_bottom;
  // The image ends just above the head of a small person at kNear: what reaches there may be cut.
  rays.cut_top = !have_top || d.y1 <= used_top_ + config_.box_edge_px ||
                 HeightAt(mount_, ground_, rays.top, mowbite_obstacles::kNear) >= mowbite_obstacles::kSmallPerson;
  const mowbite_obstacles::Errors errors{config_.box_edge_px / lens.fx, config_.pitch_sigma, config_.height_sigma};
  const mowbite_obstacles::Footprint ground = FootprintOf(mount_, ground_, rays, errors, config_.range_max);
  const Placing placing = PlacedByGround(ground, rays, found.kind);
  if (ground.result != mowbite_obstacles::GroundResult::kOk) return placing;
  found.spot = ground.spot;
  found.from = PositionFrom::kGround;
  found.agrees = false;
  // Without the corners: half the width of the box at the range of the footprint.
  found.radius = have_sides ? ground.radius : 0.5 * (d.x2 - d.x1) * ground.range / lens.fx;
  found.height = have_top ? ground.height : std::numeric_limits<double>::quiet_NaN();
  return placing;
}

UnplacedSight RearWatch::DirectionsOf(const Detection& d, ObstacleKind kind) const {
  // Offsets from the right edge of the view counter-clockwise, so that a view across +-pi needs no care.
  const double span = Turn(view_.angle_left - view_.angle_right);
  double low = std::numeric_limits<double>::infinity();
  double high = -std::numeric_limits<double>::infinity();
  const double y = 0.5 * (d.y1 + d.y2);
  for (const double x : {static_cast<double>(d.x1), 0.5 * (d.x1 + d.x2), static_cast<double>(d.x2)}) {
    Point2 ray;
    if (!ToRay(config_.lens, {x, y}, ray)) continue;
    const mowbite_obstacles::Vec3 along = mowbite_obstacles::RayInBase(mount_, {ray.x, ray.y});
    if (std::hypot(along.x, along.y) < 1e-6) continue;
    double offset = Turn(std::atan2(along.y, along.x) - view_.angle_right);
    // Just outside the view: to the nearer edge.
    if (offset > span) offset = offset - span < kTwoPi - offset ? span : 0.0;
    low = std::min(low, offset);
    high = std::max(high, offset);
  }
  if (low > high) {
    low = 0.0;
    high = span;
  }
  return {kind, std::remainder(view_.angle_right + high, kTwoPi), std::remainder(view_.angle_right + low, kTwoPi)};
}

}  // namespace tron_vision
