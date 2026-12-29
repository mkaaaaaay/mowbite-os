#include "tron_vision/shadow_model.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <thread>
#include <utility>

namespace tron_vision {

namespace {

constexpr std::array<const char*, 3> kKindNames{"person", "animal", "object"};
// Results of either side kept for a match; older ones have none coming.
constexpr size_t kKeptResults = 4;
constexpr int kPhotoQuality = 70;
constexpr double kStopWait = 1.0;

std::string Fixed(double value, const char* format) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), format, value);
  return buf;
}

}  // namespace

void SeenKinds::Add(ObstacleKind kind, float value, const std::string& class_name) {
  if (kind == ObstacleKind::kIgnore) return;
  const auto k = static_cast<size_t>(kind);
  if (value > score[k]) {
    score[k] = value;
    name[k] = class_name;
  }
}

bool SeenKinds::Saw(ObstacleKind kind) const {
  return kind != ObstacleKind::kIgnore && score[static_cast<size_t>(kind)] > 0.0F;
}

std::string SeenKinds::Text() const {
  std::string text;
  for (size_t k = 0; k < score.size(); ++k) {
    if (score[k] > 0.0F) text += (text.empty() ? "" : ", ") + name[k] + " " + Fixed(score[k], "%.2f");
  }
  return text.empty() ? "none" : text;
}

struct ShadowModel::Opening {
  std::mutex mutex;
  bool done = false;
  std::string error;
  ModelLayout layout;
  std::shared_ptr<InferenceWorker> worker = std::make_shared<InferenceWorker>();
};

ShadowModel::ShadowModel(ShadowConfig config, std::string library_path, uint32_t eye_width, uint32_t eye_height,
                         std::function<double()> wall)
    : config_(std::move(config)),
      library_path_(std::move(library_path)),
      eye_width_(eye_width),
      eye_height_(eye_height),
      wall_(std::move(wall)),
      photos_(config_.photos) {}

ShadowModel::~ShadowModel() {
  // A run that hangs keeps its thread; the process ends anyway.
  if (worker_) worker_->Stop(kStopWait);
}

void ShadowModel::Off(const std::string& why) {
  if (off_) return;
  off_ = true;
  off_reason_ = why;
  lines_.push_back("Own model off: " + why);
}

void ShadowModel::Start(double now) {
  std::string error;
  if (!ReadClassList(config_.labels_path, names_, error)) {
    Off(error);
    return;
  }
  if (!CheckKinds(config_.kinds, names_, config_.labels_path, error)) {
    Off(error);
    return;
  }
  auto opening = std::make_shared<Opening>();
  std::thread([opening, library = library_path_, path = config_.model_path, core = config_.npu_core,
               classes = names_.size()] {
    NpuModel& model = opening->worker->Model();
    ModelLayout layout;
    std::string error;
    if (model.Open(library, path, core, error) &&
        !CheckModel(model.Inputs(), model.Outputs(), classes, layout, error)) {
      model.Close();
    }
    std::lock_guard<std::mutex> lock(opening->mutex);
    opening->layout = layout;
    opening->error = error;
    opening->done = true;
  }).detach();
  opening_ = std::move(opening);
  opening_since_ = now;
  last_summary_ = now;
}

void ShadowModel::CheckOpening(double now) {
  const std::shared_ptr<Opening> opening = std::move(opening_);
  std::lock_guard<std::mutex> lock(opening->mutex);
  if (!opening->done) {
    if (now - opening_since_ <= config_.load_limit_s) {
      opening_ = opening;
    } else {
      Off("not open after " + Fixed(config_.load_limit_s, "%.0f") + " s");
    }
    return;
  }
  if (!opening->error.empty()) {
    Off("model: " + opening->error);
    return;
  }
  layout_ = opening->layout;
  place_ = PlaceFrame(eye_width_, eye_height_, Fit::kPad, layout_.width, layout_.height);
  opening->worker->Start(layout_, config_.decode);
  worker_ = opening->worker;
  lines_.push_back("Own model " + config_.model_path + " beside the obstacles, " + std::to_string(layout_.classes) +
                   " classes, input " + std::to_string(layout_.width) + "x" + std::to_string(layout_.height) +
                   ", NPU core " + std::to_string(config_.npu_core));
}

void ShadowModel::Offer(const std::vector<uint8_t>& frame, uint32_t line_bytes, double taken, double now) {
  if (!Running() || busy_ || line_bytes < 4 * eye_width_ || frame.size() < size_t{line_bytes} * eye_height_) return;
  // Only the left eye, packed: the frame of the main model is filled again before this run ends.
  const size_t eye_line = size_t{2} * eye_width_;
  auto eye = std::make_shared<std::vector<uint8_t>>(eye_line * eye_height_);
  for (uint32_t y = 0; y < eye_height_; ++y) {
    std::copy_n(frame.data() + size_t{y} * line_bytes, eye_line, eye->data() + y * eye_line);
  }
  busy_eye_ = eye;
  worker_->Submit([eye, place = place_, swap = config_.swap_rb, w = eye_width_, h = eye_height_,
                   model_w = layout_.width, model_h = layout_.height](std::vector<uint8_t>& input, std::string&) {
    ConvertYuyv(eye->data(), w, h, 2 * w, place, swap, model_w, model_h, input);
    return true;
  });
  busy_ = true;
  submitted_ = now;
  busy_taken_ = taken;
}

const std::vector<ModelFind>* ShadowModel::LivingIn(double taken) const {
  return Running() && living_taken_ == taken ? &living_ : nullptr;
}

void ShadowModel::Main(double taken, const SeenKinds& seen) {
  if (!Running()) return;
  main_.push_back({taken, seen, nullptr});
  while (main_.size() > kKeptResults) main_.pop_front();
}

void ShadowModel::Poll(double now) {
  if (off_) return;
  if (opening_) {
    CheckOpening(now);
    return;
  }
  if (!worker_) return;
  if (busy_) {
    InferenceWorker::Result result;
    if (worker_->Take(result)) {
      busy_ = false;
      if (!result.ok) {
        Off(result.error);
        return;
      }
      if (result.skipped.empty()) {
        Seen seen{busy_taken_, {}, busy_eye_};
        living_.clear();
        living_taken_ = busy_taken_;
        for (const Detection& d : result.detections) {
          const Detection box = ToSource(d, place_);
          const std::string name = box.class_id < names_.size() ? names_[box.class_id] : std::to_string(box.class_id);
          const ObstacleKind kind = config_.kinds.KindOf(name);
          seen.kinds.Add(kind, box.score, name);
          if (kind == ObstacleKind::kPerson || kind == ObstacleKind::kAnimal) living_.push_back({kind, name, box});
        }
        shadow_.push_back(std::move(seen));
        while (shadow_.size() > kKeptResults) shadow_.pop_front();
      }
      busy_eye_.reset();
    } else if (now - submitted_ > config_.hang_s) {
      Off("no result after " + Fixed(config_.hang_s, "%.1f") + " s");
      return;
    }
  }
  Compare(now);
  if (now - last_summary_ >= config_.summary_s && counts_.frames > summary_frames_) {
    lines_.push_back(Summary());
    summary_frames_ = counts_.frames;
    last_summary_ = now;
  }
}

void ShadowModel::Compare(double now) {
  for (auto s = shadow_.begin(); s != shadow_.end();) {
    const auto m = std::find_if(main_.begin(), main_.end(), [&s](const Seen& x) { return x.taken == s->taken; });
    if (m == main_.end()) {
      ++s;
      continue;
    }
    counts_.frames++;
    std::string differ;
    for (const ObstacleKind kind : {ObstacleKind::kPerson, ObstacleKind::kAnimal, ObstacleKind::kObject}) {
      const auto k = static_cast<size_t>(kind);
      const bool by_main = m->kinds.Saw(kind);
      const bool by_shadow = s->kinds.Saw(kind);
      if (by_main && by_shadow) counts_.both[k]++;
      if (by_main == by_shadow) continue;
      (by_main ? counts_.main_only : counts_.shadow_only)[k]++;
      differ += (differ.empty() ? "" : ", ") + std::string(kKindNames[k]);
    }
    if (config_.tell && !differ.empty()) {
      if (now - last_line_ >= config_.line_interval_s) {
        lines_.push_back("Own model sees " + differ + " differently: vendor " + m->kinds.Text() + ", own " +
                         s->kinds.Text());
        last_line_ = now;
      }
      Photo(*m, *s);
    }
    main_.erase(main_.begin(), m + 1);
    s = shadow_.erase(shadow_.begin(), s + 1);
  }
}

void ShadowModel::Photo(const Seen& main, const Seen& shadow) {
  const double wall = wall_();
  if (!shadow.eye || !photos_.Due(wall)) return;
  std::vector<uint8_t> jpeg;
  std::string error;
  if (!jpeg_.Encode(shadow.eye->data(), eye_width_, eye_height_, 2 * eye_width_, kPhotoQuality, jpeg, error)) {
    lines_.push_back("Own model photo: " + error);
    return;
  }
  const std::string text = "vendor: " + main.kinds.Text() + "\nown: " + shadow.kinds.Text() + "\n";
  if (!photos_.Write(wall, jpeg.data(), jpeg.size(), text, error)) lines_.push_back("Own model photos off: " + error);
}

std::string ShadowModel::Summary() const {
  std::string text = "Own model beside the vendor's over " + std::to_string(counts_.frames) + " frames:";
  for (size_t k = 0; k < kKindNames.size(); ++k) {
    text += std::string(k == 0 ? " " : "; ") + kKindNames[k] + " both " + std::to_string(counts_.both[k]) +
            ", vendor only " + std::to_string(counts_.main_only[k]) + ", own only " +
            std::to_string(counts_.shadow_only[k]);
  }
  if (config_.counts) text += "; reports without the own " + std::to_string(counts_.missed);
  return text;
}

std::vector<std::string> ShadowModel::TakeLines() {
  return std::exchange(lines_, {});
}

}  // namespace tron_vision
