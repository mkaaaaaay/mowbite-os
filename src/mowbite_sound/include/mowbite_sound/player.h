#ifndef MOWBITE_SOUND_PLAYER_H
#define MOWBITE_SOUND_PLAYER_H

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "mowbite_sound/sound_service.h"

namespace mowbite_sound {

// Where the samples of a cue go; the device is open only from Open to Close.
class Output {
 public:
  virtual ~Output() = default;
  // false and why when it cannot play at rate now.
  virtual bool Open(const Cue& cue, uint32_t rate, std::string* error) = 0;
  // Blocks while the device has no room, at most about one piece.
  virtual bool Write(const int16_t* samples, size_t count, std::string* error) = 0;
  // Seconds written but not heard yet.
  virtual double Queued() = 0;
  // drop: at once, else after the last sample.
  virtual void Close(bool drop) = 0;
};

// Samples that come while they are spoken, e.g. from the pipe of mowbite_talk.
class LiveInput {
 public:
  virtual ~LiveInput() = default;
  // Up to max samples that have come, without waiting; 0 for none now, -1 once the input has ended.
  virtual long Read(int16_t* samples, size_t max) = 0;
};

// Signed 16-bit mono samples in the byte order of the machine from fd, which it owns and sets non-blocking.
std::unique_ptr<LiveInput> MakeFdInput(int fd);

// Why talking ended in the player.
enum class TalkEnd { kStopped, kCue, kLost, kEnded, kTime, kFailed };

// Live sound for the speaker: plays what comes, silence in its gaps, behind a jitter buffer that drops the oldest
// samples instead of falling behind.
struct LiveTalk {
  std::unique_ptr<LiveInput> input;
  uint32_t rate = 16000;
  // Factor on every sample, more than 0 and at most 1.
  double gain = 0;
  // The longest talk, the first samples at the latest, the longest gap after them, the most samples held back.
  double max_s = 600;
  double first_s = 3;
  double lost_s = 0.5;
  double buffer_s = 0.2;
  // Called once in the thread of the player when the talk is over and the device closed.
  std::function<void(TalkEnd)> ended;
};

// libasound on device, with room for 0.1 s.
std::unique_ptr<Output> MakeAlsaOutput(const std::string& device);
// Whether device opens for playback now; why not.
bool ProbeAlsa(const std::string& device, std::string* error);
// For the simulation: a JSON line per start and end of a cue in path, in real time.
std::unique_ptr<Output> MakeFileOutput(const std::string& path);

// Plays the cues in a thread of its own, in pieces of 50 ms so that Stop ends a sound within 0.1 s. Play and Stop
// never wait for the sound; problems go to log. A talk waits for the cue that plays; any cue ends a talk before it.
class Player : public Sink {
 public:
  Player(std::unique_ptr<Output> output, std::function<void(const std::string&)> log);
  ~Player() override;

  void Play(const Cue& cue) override;
  void Stop() override;
  bool Failed() const override { return failed_; }
  // Replaces a talk that waits or plays (that one ends kStopped).
  void Talk(LiveTalk talk);
  // Ends a talk that waits or plays with kStopped; nothing else.
  void EndTalk();

 private:
  void Run();
  void PlayOne(const Cue& cue);
  void PlayLive(LiveTalk& talk);
  // Ends a talk that waits with why, under mutex_.
  void DropWaitingTalk(TalkEnd why);

  std::unique_ptr<Output> output_;
  std::function<void(const std::string&)> log_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::optional<Cue> waiting_;
  std::optional<LiveTalk> waiting_talk_;
  // Talks dropped before they played, told outside the lock by the thread.
  std::vector<std::pair<std::function<void(TalkEnd)>, TalkEnd>> dropped_;
  bool quit_ = false;
  // Set by Stop, cleared when the next cue starts.
  std::atomic<bool> stop_{false};
  // The TalkEnd for the talk that plays, -1 while it may go on: set by Play, Stop, Talk and EndTalk.
  std::atomic<int> end_live_{-1};
  std::atomic<bool> failed_{false};
  std::thread thread_;
};

}  // namespace mowbite_sound

#endif  // MOWBITE_SOUND_PLAYER_H
