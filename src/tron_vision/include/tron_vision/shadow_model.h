#ifndef TRON_VISION_SHADOW_MODEL_H
#define TRON_VISION_SHADOW_MODEL_H

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "tron_vision/frame_convert.h"
#include "tron_vision/frame_recorder.h"
#include "tron_vision/inference_worker.h"
#include "tron_vision/jpeg_luma.h"
#include "tron_vision/model_check.h"
#include "tron_vision/obstacle_kinds.h"
#include "tron_vision/yolo_decode.h"

namespace tron_vision {

struct ShadowConfig {
  // Off while empty.
  std::string model_path;
  std::string labels_path;
  int npu_core = 1;
  bool swap_rb = false;
  // score_threshold is what any class needs.
  DecodeParams decode;
  ClassKinds kinds;
  // Photos of frames the two models see differently, as JPEG of the left eye with both findings beside it, named by
  // the time of day so that they outlast a restart; off with max_bytes 0.
  RecordLimits photos{"/var/lib/mowbite-vision/shadow", 0, 14 * 86400.0, 10.0};
  // Whether its persons and animals count as obstacles beside those of the main model (LivingIn). Its objects never do:
  // it has no class for the station and takes it for one.
  bool counts = false;
  // How long the obstacles wait for its run on their frame once the main model is done (s).
  double wait_s = 0.1;
  // A line and a photo where the two models differ, at most one line per line_interval_s; the counts once per
  // summary_s.
  bool tell = true;
  double line_interval_s = 10.0;
  double summary_s = 600.0;
  // Opening longer than load_limit_s, or a run longer than hang_s, turns the shadow off.
  double load_limit_s = 20.0;
  double hang_s = 6.0;
};

// What a model sees in a frame, its box in pixels of the left eye.
struct ModelFind {
  ObstacleKind kind = ObstacleKind::kObject;
  std::string class_name;
  Detection box;
};

// The best score a model gave each kind in one frame, 0 without, and its class.
struct SeenKinds {
  std::array<float, 3> score{};
  std::array<std::string, 3> name;

  // Person, animal and object count; an ignored kind does not.
  void Add(ObstacleKind kind, float score, const std::string& class_name);
  bool Saw(ObstacleKind kind) const;
  // "person 0.91, object 0.55" or "none".
  std::string Text() const;
};

// Per kind (person, animal, object): frames in which only the main model, only the shadow or both saw one.
struct ShadowCounts {
  uint64_t frames = 0;
  std::array<uint64_t, 3> main_only{};
  std::array<uint64_t, 3> shadow_only{};
  std::array<uint64_t, 3> both{};
  // Reports that went without it although it counts and runs.
  uint64_t missed = 0;
};

// A second model beside the one of the obstacles: it looks at the frames that one looks at and tells in log lines,
// counts and photos where the two see a person, an animal or an object differently. With `counts` its persons and
// animals are obstacles too, else nothing of it reaches hw/obstacles. It holds up the obstacles by wait_s at most: it
// opens on a thread of its own, runs on its own NPU core, skips a frame while busy, and turns itself off when it fails,
// hangs or cannot open.
class ShadowModel {
 public:
  // `wall` is the time of day in s, for the names of the photos.
  ShadowModel(ShadowConfig config, std::string library_path, uint32_t eye_width, uint32_t eye_height,
               std::function<double()> wall);
  ~ShadowModel();
  ShadowModel(const ShadowModel&) = delete;
  ShadowModel& operator=(const ShadowModel&) = delete;

  // Reads the class list and starts opening the model.
  void Start(double now);
  // The left eye of a frame the main model looks at, side by side with the right one as YUYV.
  void Offer(const std::vector<uint8_t>& frame, uint32_t line_bytes, double taken, double now);
  // What the main model saw in the frame taken at `taken`.
  void Main(double taken, const SeenKinds& seen);
  // Takes an open model or a run that ended and compares it with the main model.
  void Poll(double now);
  // The lines for the log since the last call.
  std::vector<std::string> TakeLines();
  const ShadowCounts& Counts() const {
    return counts_;
  }
  bool Running() const {
    return worker_ != nullptr && !off_;
  }
  // Why it turned itself off, empty while it did not.
  const std::string& OffReason() const {
    return off_reason_;
  }
  // Whether its run on the frame taken at `taken` still goes on.
  bool Pending(double taken) const {
    return Running() && busy_ && busy_taken_ == taken;
  }
  // The persons and animals it saw in the frame taken at `taken`; null while it has no result of that frame.
  const std::vector<ModelFind>* LivingIn(double taken) const;
  // A report went without it.
  void Missed() {
    counts_.missed++;
  }

 private:
  struct Opening;
  struct Seen {
    double taken = 0.0;
    SeenKinds kinds;
    // The left eye, only for the shadow's side.
    std::shared_ptr<const std::vector<uint8_t>> eye;
  };

  void Off(const std::string& why);
  void CheckOpening(double now);
  void Compare(double now);
  void Photo(const Seen& main, const Seen& shadow);
  std::string Summary() const;

  ShadowConfig config_;
  std::string library_path_;
  uint32_t eye_width_;
  uint32_t eye_height_;
  std::function<double()> wall_;
  std::vector<std::string> names_;
  std::shared_ptr<Opening> opening_;
  double opening_since_ = 0.0;
  std::shared_ptr<InferenceWorker> worker_;
  ModelLayout layout_;
  Placement place_;
  bool off_ = false;
  std::string off_reason_;
  bool busy_ = false;
  double submitted_ = 0.0;
  double busy_taken_ = 0.0;
  std::shared_ptr<const std::vector<uint8_t>> busy_eye_;
  // Of the last frame with a result.
  std::vector<ModelFind> living_;
  double living_taken_ = -1.0;
  std::deque<Seen> main_;
  std::deque<Seen> shadow_;
  ShadowCounts counts_;
  std::vector<std::string> lines_;
  double last_line_ = -1e18;
  double last_summary_ = -1.0;
  uint64_t summary_frames_ = 0;
  FrameRecorder photos_;
  YuyvJpeg jpeg_;
};

}  // namespace tron_vision

#endif  // TRON_VISION_SHADOW_MODEL_H
