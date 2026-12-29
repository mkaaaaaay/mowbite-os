#ifndef TRON_VISION_OBSTACLE_CORE_H
#define TRON_VISION_OBSTACLE_CORE_H

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_obstacles/ground.h"
#include "tron_vision/frame_convert.h"
#include "tron_vision/inference_worker.h"
#include "tron_vision/jpeg_luma.h"
#include "tron_vision/obstacle_kinds.h"
#include "tron_vision/obstacle_sight.h"
#include "tron_vision/shadow_model.h"
#include "tron_vision/shape_worker.h"
#include "tron_vision/stereo_depth.h"
#include "tron_vision/stereo_lens.h"
#include "tron_vision/stereo_loop.h"
#include "tron_vision/yolo_decode.h"

namespace tron_vision {

// How readily an object is reported (hw/obstacle_sensitivity), in the order of hw/capabilities.
enum class Sensitivity { kCareful, kNormal, kRelaxed };
constexpr std::array<const char*, 3> kSensitivityNames{"careful", "normal", "relaxed"};

struct ObstacleConfig {
  // Model of the camera AI; it runs on its own NPU core in this process.
  std::string library_path;
  std::string model_path;
  std::string labels_path;
  int npu_core = 2;
  bool swap_rb = false;
  // score_threshold is what a person or an animal needs at every level.
  DecodeParams decode;
  // Lowest score of an object per Sensitivity, NaN where the platform measured none; normal without one takes
  // decode.score_threshold. Each in (0, 1), careful below normal below relaxed, else NOT_SET_UP.
  std::array<double, 3> object_score{std::numeric_limits<double>::quiet_NaN(),
                                     std::numeric_limits<double>::quiet_NaN(),
                                     std::numeric_limits<double>::quiet_NaN()};
  // Checked by CheckKinds, else NOT_SET_UP.
  ClassKinds kinds;
  // Heights of things of an object class (m) for the size probe; a person or an animal is never moved farther away.
  std::map<std::string, double> known_height;
  // Analyses per second; without one for late_s the camera counts as without sight.
  double rate = 5.0;
  double late_s = 0.4;
  // A result of a frame older than this (s) is dropped: no sight until a fresh one.
  double max_result_age_s = 0.5;
  // max_slow_runs runs of the model over slow_run_s in a row, or one not ended after hang_s, end the process.
  double slow_run_s = 2.0;
  int max_slow_runs = 3;
  double hang_s = 6.0;
  // Calibration file of both eyes (ReadStereoCalibration); without it the vendor's block (ReadFactoryCalibration) at
  // factory_calibration_path. A file that is there but wrong is never passed over. The mount of the left eye in
  // base_link.
  std::string calibration_path;
  std::string factory_calibration_path;
  bool have_mount = false;
  mowbite_obstacles::Mount mount;
  // Why the platform left the camera without a part of its setup (mount, classes); empty when all is there.
  std::string not_set_up;
  // Size of each eye in the frame: both side by side, YUYV.
  uint32_t eye_width = 640;
  uint32_t eye_height = 480;
  double wheel_radius = 0.1125;
  // Farthest ground the camera reports (m).
  double range_max = 3.0;
  MatchParams match;
  BoxDepthParams box_depth;
  // Spread of the disparity (px) and its offset of the calibration; both count into the spread of the depth.
  double disparity_noise_px = 0.25;
  double disparity_bias_px = 0.1;
  // How far a box edge may be off (px), and how well the mount is known (rad, m).
  double box_edge_px = 2.0;
  double pitch_sigma = 0.0087;
  double height_sigma = 0.01;
  // Squared Mahalanobis distance up to which ground and stereo agree.
  double fuse_gate = 9.21;
  // Size probe: a depth below size_ratio of the one from the known height takes that one, with at least
  // size_sigma_share of it as spread and never a spread that leaves out the depth of the stereo.
  double size_ratio = 0.5;
  double size_sigma_share = 0.3;
  SightLimits sight;
  // Photos: at most one per photo_interval_s, at most photo_max_bytes, quality stepped down from photo_quality.
  double photo_interval_s = 1.0;
  size_t photo_max_bytes = 100 * 1024;
  int photo_quality = 85;
  // A second model beside this one; off while its model_path is empty.
  ShadowConfig shadow;
  // Also tells what stands out of the ground without a name.
  bool find_shapes = false;
  ShapeParams shape;
};

enum class PositionFrom { kGround, kStereo, kBoth };

struct FoundObstacle {
  ObstacleKind kind = ObstacleKind::kObject;
  std::string class_name;
  double score = 0.0;
  mowbite_obstacles::Spot spot;
  double radius = 0.0;
  // NaN when unknown.
  double height = 0.0;
  bool cut_bottom = false;
  PositionFrom from = PositionFrom::kGround;
  bool agrees = false;
  // In pixels of the left eye.
  PixelBox box;
};

// A person or an animal the model sees without a place for it: the directions between which it lies, from the point
// of the view in base_link (rad, counter-clockwise from x).
struct UnplacedSight {
  ObstacleKind kind = ObstacleKind::kPerson;
  double angle_left = 0.0;
  double angle_right = 0.0;
};

// What became of a box: at its place; at a place the ground puts too far, maybe; without a place; or beyond range_max,
// where nothing is told.
enum class Placing { kPlaced, kMayBeNearer, kNone, kTooFar };
// For a box only the ground can place. Beyond kNear that place holds only for what looks too small to stand near.
Placing PlacedByGround(const mowbite_obstacles::Footprint& ground, const mowbite_obstacles::BoxRays& box,
                       ObstacleKind kind);

// A report tells at most this many, more are merged into one per kind (UNPLACED_MAX of Obstacles.msg).
constexpr size_t kMaxUnplaced = 16;

// The left eye as JPEG and when its frame was taken; empty without a photo.
struct ObstaclePhoto {
  std::vector<uint8_t> jpeg;
  uint32_t width = 0;
  uint32_t height = 0;
  double taken = 0.0;
};

struct ObstacleReport {
  // When the frame was taken on the monotonic clock (s); without sight the time of the report.
  double taken = 0.0;
  SightReason reason = SightReason::kNone;
  std::string detail;
  // The sector of the ground the camera sees; zero without a mount.
  mowbite_obstacles::View view;
  std::vector<FoundObstacle> obstacles;
  // No obstacles: they stop nothing, but a track of their kind in their direction is not seen free.
  std::vector<UnplacedSight> unplaced;
  // The frame shows a person, also one too far away for either list.
  bool person = false;
  // What stands out of the ground without a name, the nearest first, and how far ahead of the camera the ground was
  // checked for it (m), 0 when it was not.
  std::vector<ShapeFind> shapes;
  double shape_range = 0.0;
  // When one was wanted and something was found; without photos of persons of an earlier frame than this report.
  ObstaclePhoto photo;
};

struct ObstacleStatus {
  double infer_ms = 0.0;
  double rate = 0.0;
  uint64_t analyses = 0;
  // Persons and animals seen without a place so far.
  uint64_t unplaced = 0;
  // A few words on the last analysis ("person 0.81 at 1.4 m" or "none").
  std::string last;
  // The same on the shapes, empty without them; `late` counts the reports that did not wait for theirs.
  std::string shape;
  uint64_t late = 0;
  // Why a second model that counts is off, empty while it is not.
  std::string second_off;
  // Where the calibration came from, after Load: the file or "factory <path>".
  std::string calibration;
  int exit_code = kExitNone;
};

// Obstacles on the ground ahead from the stereo camera, without ROS: takes the frames of StereoLoop, runs the model on
// the left eye at a fixed rate on its own thread, finds each box on the ground (ground plane and stereo depth) and
// reports at that rate, also without sight.
class ObstacleCore : public FrameSink {
 public:
  ObstacleCore(ObstacleConfig config, std::function<double()> now);
  ~ObstacleCore() override;
  ObstacleCore(const ObstacleCore&) = delete;
  ObstacleCore& operator=(const ObstacleCore&) = delete;

  // Reads the calibration and the class list, opens and checks the model; false with the reason as NOT_SET_UP.
  bool Load();

  void OnFrame(const CapturedFrame& frame, double now, const FrameContext& context) override;
  void OnStop() override;

  // From any thread.
  void SetPhotosWanted(bool wanted) {
    photos_wanted_ = wanted;
  }
  void SetPhotosPeople(bool people) {
    photos_people_ = people;
  }
  // From any thread: the level by its name; one the platform has no score for, or any other name, is normal. The
  // level taken.
  Sensitivity SetSensitivity(const std::string& name);
  // The next report when one is due: after each analysis, and without sight once per 1 / rate.
  bool Poll(double now, const StereoStatus& camera, ObstacleReport& report);

  const ObstacleStatus& Status() const {
    return status_;
  }
  ObstacleKind KindOf(const std::string& class_name) const;
  // One thing both models have a place for is one obstacle: true when the find of the second is one of the first
  // `by_main` obstacles, which then has the nearer place, the larger radius and the higher score of the two.
  static bool SameThing(const FoundObstacle& second, size_t by_main, std::vector<FoundObstacle>& obstacles);
  // The lines of the second model for the log since the last call.
  std::vector<std::string> TakeShadowLines();

 private:
  // The analysis in progress: a copy of its frame and when it was taken.
  struct Job {
    std::vector<uint8_t> frame;
    uint32_t line_bytes = 0;
    double taken = 0.0;
    double submitted = 0.0;
    uint64_t epoch = 0;
  };

  bool CheckWorker(double now);
  // What the model saw in a frame with at least the score of its kind.
  std::vector<ModelFind> FindsOf(const std::vector<Detection>& detections) const;
  // Whether the report still waits for the second model.
  bool WaitsForSecond(double now) const;
  // Whether a model saw a person, placed or not. The finds of the main model go into the report, then those of the
  // second where it counts.
  bool Analyse(const std::vector<ModelFind>& finds, ObstacleReport& report);
  Placing Locate(const Detection& d, const StereoPair& pair, FoundObstacle& found) const;
  // The directions of a box by the rays of its sides and its middle at half its height, kept inside the view; the
  // whole view where none of them has a ray.
  UnplacedSight DirectionsOf(const Detection& d, ObstacleKind kind, const mowbite_obstacles::View& view) const;
  // A box of the model with a place, and how far ahead of the camera the thing in it begins (m).
  struct Named {
    PixelBox box;
    double range = 0.0;
  };
  // The shapes of the frame go into the report, without those the model has a name for.
  void AddShapes(const std::vector<Named>& named, ObstacleReport& report);
  void MakePhoto(ObstacleReport& report);
  // After the analysis of a frame: the held photo goes into the report or is dropped, then a new one when due.
  void Photos(bool person, ObstacleReport& report);
  // The camera without sight: no photo of a frame around now.
  void Blind(double now);
  void NoSight(double now, SightReason reason, const std::string& detail, ObstacleReport& report);
  void StopWorker();

  ObstacleConfig config_;
  std::function<double()> now_;
  std::string not_set_up_;
  StereoCalibration calibration_;
  mowbite_obstacles::Plane ground_;
  mowbite_obstacles::View view_;
  std::vector<std::string> names_;
  ModelLayout layout_;
  std::shared_ptr<InferenceWorker> worker_;
  Placement place_;
  SightCheck sight_;
  Job job_;
  bool busy_ = false;
  // The finds of the main model on the frame of the job until the report, and when they came.
  std::optional<std::vector<ModelFind>> finds_;
  double finds_at_ = 0.0;
  // Where the second model saw persons and animals in its last result, without those too far for the report, and
  // whether it saw a person at any distance.
  std::vector<UnplacedSight> second_seen_;
  bool second_person_ = false;
  // Counts the starts of the camera; a result of an earlier one is dropped.
  uint64_t epoch_ = 0;
  bool capturing_ = false;
  double next_submit_ = 0.0;
  double last_report_ = -1.0;
  double last_result_ = -1.0;
  double last_photo_ = -1.0;
  double last_submit_ = -1.0;
  int slow_runs_ = 0;
  std::atomic<bool> photos_wanted_{false};
  std::atomic<bool> photos_people_{false};
  std::atomic<Sensitivity> sensitivity_{Sensitivity::kNormal};
  // Without photos of persons: the photo held back and the last times a frame showed a person and the camera had no
  // sight, both on the monotonic clock; the start counts as without sight.
  std::optional<ObstaclePhoto> held_;
  double last_person_ = -std::numeric_limits<double>::infinity();
  double last_blind_ = 0.0;
  YuyvJpeg jpeg_;
  ObstacleStatus status_;
  std::unique_ptr<ShadowModel> shadow_;
  std::unique_ptr<ShapeWorker> shapes_;
};

// Whether the object scores of the config hold (see ObstacleConfig::object_score); false with why.
bool CheckObjectScores(const ObstacleConfig& config, std::string& error);

// Why the camera does not see while it does not run, from the state of StereoLoop.
SightReason CameraReason(StereoState state);

}  // namespace tron_vision

#endif  // TRON_VISION_OBSTACLE_CORE_H
