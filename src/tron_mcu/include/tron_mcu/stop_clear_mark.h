#ifndef TRON_MCU_STOP_CLEAR_MARK_H
#define TRON_MCU_STOP_CLEAR_MARK_H

#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace tron {

// A file that stands for STOP cleared on the MCU during an open emergency (G37). The MCU then no longer locks itself,
// and after a restart the driver would not know of the emergency: it is written and synced before the first such clear
// frame and removed once the emergency is released. A driver that starts with it, or cannot tell, latches.
class StopClearMark {
 public:
  enum class State { kAbsent, kPresent, kUnknown };

  explicit StopClearMark(std::string path);

  const std::string& path() const {
    return path_;
  }
  State Check(std::string& error) const;
  // The file and its directory synced; false on any error.
  bool Write(std::string& error) const;
  // Gone already counts as removed.
  bool Remove(std::string& error) const;

 private:
  std::string path_;
};

// The disk work of the mark on a thread of its own: a sync under load can take longer than the guard grants the I/O
// thread. Every `look` the owner says what is wanted and later takes the outcome; both calls run on the thread, one
// at a time, and never after Stop returned, also when a write still hangs on the disk. Such a thread is left behind
// and ends by itself without touching its owner.
class StopClearMarkThread {
 public:
  enum class Job { kNone, kWrite, kRemove };
  using Wanted = std::function<Job()>;
  using Done = std::function<void(Job job, bool ok, const std::string& error)>;

  StopClearMarkThread(StopClearMark mark, std::chrono::milliseconds look, Wanted wanted, Done done);
  // As Stop without a wait.
  ~StopClearMarkThread();
  // Ends the thread and waits up to wait_s for a job under way; false when it still hangs.
  bool Stop(double wait_s);

 private:
  struct Shared {
    explicit Shared(StopClearMark the_mark) : mark(std::move(the_mark)) {
    }
    std::mutex mutex;
    std::condition_variable changed;
    bool stopped = false;
    bool busy = false;
    const StopClearMark mark;
    std::chrono::milliseconds look{0};
    Wanted wanted;
    Done done;
  };

  static void Loop(const std::shared_ptr<Shared>& shared);

  std::shared_ptr<Shared> shared_;
  std::thread thread_;
};

}  // namespace tron

#endif  // TRON_MCU_STOP_CLEAR_MARK_H
