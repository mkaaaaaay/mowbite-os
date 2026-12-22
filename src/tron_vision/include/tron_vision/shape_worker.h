#ifndef TRON_VISION_SHAPE_WORKER_H
#define TRON_VISION_SHAPE_WORKER_H

#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

#include "tron_vision/shape.h"

namespace tron_vision {

// Looks for shapes on a thread of its own, one frame at a time: neither the camera nor the report of the model waits
// for it.
class ShapeWorker {
 public:
  using Find = std::function<ShapeResult(const HalfPair&)>;

  // `find` is only called on the thread.
  explicit ShapeWorker(Find find);
  // Waits for the frame in work.
  ~ShapeWorker();
  ShapeWorker(const ShapeWorker&) = delete;
  ShapeWorker& operator=(const ShapeWorker&) = delete;

  // The frame taken at `taken`; left out while the one before is in work.
  void Offer(const StereoPair& pair, double taken);
  // What was found in the frame taken at `taken`, once; none while it is in work and for a frame left out.
  std::optional<ShapeResult> Take(double taken);

 private:
  void Run();

  Find find_;
  std::mutex mutex_;
  std::condition_variable wake_;
  // A frame is in work: half_ then belongs to the thread.
  bool busy_ = false;
  bool quit_ = false;
  HalfPair half_;
  double taken_ = 0.0;
  std::optional<ShapeResult> result_;
  std::thread thread_;
};

}  // namespace tron_vision

#endif  // TRON_VISION_SHAPE_WORKER_H
