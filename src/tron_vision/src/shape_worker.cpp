#include "tron_vision/shape_worker.h"

#include <utility>

namespace tron_vision {

ShapeWorker::ShapeWorker(Find find) : find_(std::move(find)), thread_([this] { Run(); }) {}

ShapeWorker::~ShapeWorker() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
  }
  wake_.notify_one();
  thread_.join();
}

void ShapeWorker::Offer(const StereoPair& pair, double taken) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (busy_) return;
    Halve(pair, half_);
    taken_ = taken;
    busy_ = true;
  }
  wake_.notify_one();
}

std::optional<ShapeResult> ShapeWorker::Take(double taken) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (busy_ || taken_ != taken) return std::nullopt;
  return std::exchange(result_, std::nullopt);
}

void ShapeWorker::Run() {
  std::unique_lock<std::mutex> lock(mutex_);
  for (;;) {
    wake_.wait(lock, [this] { return quit_ || busy_; });
    if (quit_) return;
    lock.unlock();
    ShapeResult result = find_(half_);
    lock.lock();
    result_ = std::move(result);
    busy_ = false;
  }
}

}  // namespace tron_vision
