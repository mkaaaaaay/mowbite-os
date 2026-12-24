#ifndef TRON_VISION_REAR_WATCH_H
#define TRON_VISION_REAR_WATCH_H

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "mowbite_obstacles/ground.h"
#include "tron_vision/dock_pose.h"
#include "tron_vision/frame_convert.h"
#include "tron_vision/inference_worker.h"
#include "tron_vision/lens_model.h"
#include "tron_vision/obstacle_core.h"
#include "tron_vision/obstacle_sight.h"
#include "tron_vision/preview.h"
#include "tron_vision/rear_loop.h"

namespace tron_vision {

struct RearWatchConfig {
  // Model of the camera AI on its own NPU core in this process, the class lists as for the stereo camera.
  std::string library_path;
  std::string model_path;
  std::string labels_path;
  int npu_core = 0;
  bool swap_rb = false;
  DecodeParams decode;
  ClassKinds kinds;
  // How long a request holds from its arrival.
  double request_hold_s = 0.0;
  // Analyses per second while asked (1 to 10); without one for 2.5 periods the camera counts as without sight.
  double rate = 4.0;
  // A result of a frame older than this (s) is dropped: no sight until a fresh one.
  double max_result_age_s = 0.5;
  // A model that does not open, a failed run or max_slow_runs runs over slow_run_s in a row stop the watch
  // (NO_SIGNAL): the model is loaded anew after reload_wait_s, up to max_reloads times without a good run between
  // them. After those, and after a run not ended within hang_s, which keeps its NPU core, the watch stays stopped
  // until the process starts again. The marker goes on in every case.
  double slow_run_s = 2.0;
  int max_slow_runs = 3;
  double hang_s = 6.0;
  double reload_wait_s = 10.0;
  int max_reloads = 3;
  // Why the platform left the watch without a part of its setup (lens, mount, fit, wheel radius); empty when all is
  // there.
  std::string not_set_up;
  // The lens and mount of the marker; the image as the camera sends it.
  LensModel lens;
  CameraMount mount;
  uint32_t width = 1920;
  uint32_t height = 1080;
  // The image is wide: kPad shows all of it smaller, kCrop the middle at full size (the view is then that middle).
  Fit fit = Fit::kPad;
  double wheel_radius = 0.0;
  // Farthest ground the watch reports (m).
  double range_max = 3.0;
  // How far a box edge may be off (px of the camera image), and how well the mount is known (rad, m).
  double box_edge_px = 8.0;
  double pitch_sigma = 0.0087;
  double height_sigma = 0.01;
  // As for the stereo camera; one camera is covered only by too few edges. 245 rear frames of a mowing run (16.11.)
  // had 4.3 or more where they were neither too dark nor too bright; a hand or mud over the lens is near 0. A film that
  // only blurs is not found.
  SightLimits sight = [] {
    SightLimits limits;
    limits.min_edges = 3.0;
    return limits;
  }();
};

// What lies behind the mower, from the rear camera, without ROS: while asked it takes the frames the loop gives it,
// decodes and analyses one per 1 / rate on a thread of its own, so that the marker never waits, and puts each box on
// the ground plane. The model opens on a thread of its own as well. A person or an animal without a place there is
// told by its directions. Every analysis gives a report, also an empty one; without sight one per 1 / rate with the
// reason. NOT_SET_UP lets the OS drive backwards without waiting for the watch: only where the files, lens, mount or
// wheel radius are missing or give no view at the start, never for a model that is there and fails.
class RearWatch : public WatchSink {
 public:
  // Arrival of the last request on the clock of the loop, a negative value without one.
  using LastRequest = std::function<double()>;

  RearWatch(RearWatchConfig config, LastRequest last_request);
  ~RearWatch() override;
  RearWatch(const RearWatch&) = delete;
  RearWatch& operator=(const RearWatch&) = delete;

  // Starts to read the class list and to open and check the model; Poll takes it over once it is open. What is missing
  // goes out as NOT_SET_UP.
  void StartLoad();
  // StartLoad and the wait for the model, without a limit; false with the reason in the reports.
  bool Load();
  // The model is open and takes frames.
  bool Ready() const {
    return worker_ != nullptr;
  }

  bool Asked(double now) const;
  bool Wanted(double now) override;
  void OnFrame(const CapturedFrame& jpeg, double now) override;
  void OnCameraDown(DockReason reason, const std::string& detail) override;
  // The next report while asked: after each analysis, and without sight once per 1 / rate. NOT_SET_UP goes out unasked
  // too, so that the OS knows it before the first drive backwards.
  bool Poll(double now, ObstacleReport& report);

  const ObstacleStatus& Status() const {
    return status_;
  }
  // The view on the ground; zero until Load passed.
  const mowbite_obstacles::View& View() const {
    return view_;
  }

 private:
  // The frame of the analysis in progress, shared with the worker, which decodes it.
  struct Job {
    std::vector<uint8_t> jpeg;
    JpegDecoder decoder;
    std::vector<uint8_t> rgb;
    SightSample sample;
    double taken = 0.0;
    double submitted = 0.0;
    uint64_t epoch = 0;
  };

  // A model on its way: the thread that opens it shares this, so one that never opens leaves nothing behind it freed.
  struct Opening {
    std::mutex mutex;
    bool done = false;
    std::shared_ptr<InferenceWorker> worker = std::make_shared<InferenceWorker>();
    std::vector<std::string> names;
    ModelLayout layout;
    std::string error;
  };

  // The setup that cannot hang; false with the reason as NOT_SET_UP.
  bool Prepare();
  // Takes over a model that is open. One on its way is waited for, however long: never two at once.
  void CheckOpening(double now);
  // Ends the analyses, the reason goes out as NO_SIGNAL; with `again` the model is loaded anew while tries are left.
  void Stop(const std::string& why, double now, bool again);
  void Forget();
  void Analyse(const std::vector<Detection>& detections, ObstacleReport& report);
  // The box in pixels of the camera image on the ground.
  Placing Locate(const Detection& box, FoundObstacle& found) const;
  // The directions of a box by the rays of its sides and its middle at half its height, kept inside the view; the
  // whole view where none of them has a ray.
  UnplacedSight DirectionsOf(const Detection& box, ObstacleKind kind) const;
  void NoSight(double now, SightReason reason, const std::string& detail, ObstacleReport& report);

  RearWatchConfig config_;
  LastRequest last_request_;
  mowbite_obstacles::Mount mount_;
  mowbite_obstacles::Plane ground_;
  mowbite_obstacles::View view_;
  std::string not_set_up_;
  std::string stopped_;
  std::vector<std::string> names_;
  ModelLayout layout_;
  std::shared_ptr<InferenceWorker> worker_;
  // The JPEG is decoded at this scale; place_ is in its pixels.
  JpegScale scale_;
  uint32_t decoded_width_ = 0;
  uint32_t decoded_height_ = 0;
  Placement place_;
  // The highest and the lowest line of the camera image the model sees.
  double used_top_ = 0.0;
  double used_bottom_ = 0.0;
  SightCheck sight_;
  std::shared_ptr<Job> job_;
  bool busy_ = false;
  bool asked_ = false;
  // Counts the starts of the camera and the ends of requests; a result of an earlier one is dropped.
  uint64_t epoch_ = 0;
  bool capturing_ = false;
  SightReason down_reason_ = SightReason::kNoSignal;
  std::string down_detail_ = "camera not open";
  double next_submit_ = 0.0;
  double last_report_ = -1.0;
  double last_result_ = -1.0;
  double last_submit_ = -1.0;
  int slow_runs_ = 0;
  std::shared_ptr<Opening> opening_;
  // When the model is loaded anew after a stop, negative for never; the loads since the last good run.
  double reload_at_ = -1.0;
  int reloads_ = 0;
  ObstacleStatus status_;
};

// The reason of the rear camera as one of hw/obstacles, never NOT_SET_UP: what the marker lacks is no setup of the
// watch, which tells its own.
SightReason SightOf(DockReason reason);

}  // namespace tron_vision

#endif  // TRON_VISION_REAR_WATCH_H
