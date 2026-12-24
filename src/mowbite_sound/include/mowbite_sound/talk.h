#ifndef MOWBITE_SOUND_TALK_H
#define MOWBITE_SOUND_TALK_H

#include <sys/types.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "mowbite_sound/player.h"
#include "mowbite_sound/sound_service.h"

namespace mowbite_sound {

// The longest talk of one start in s: a brake against an app that hangs, the owner talks while he holds the key.
constexpr double kTalkMaxSeconds = 600;
// How long talk.start waits for camera/talk_seat, in s.
constexpr double kTalkSeatSeconds = 2;
// How long a place waits for its sender, in s: the token of the stream server and a little more.
constexpr double kTalkSenderSeconds = 12;
// How long the end of mowbite_talk is waited for once its samples ended, in s; without it the talk counts as lost.
constexpr double kTalkExitSeconds = 0.5;
// How often mowbite/sound/talk is sent again while a talk goes on, in s.
constexpr double kTalkStatusSeconds = 5;
// mowbite_talk gets SIGKILL this long after SIGTERM, in s.
constexpr double kTalkKillSeconds = 1;
constexpr char kTalkStatusTopic[] = "mowbite/sound/talk";

// What camera/talk_seat answered.
struct TalkSeatAnswer {
  std::string refused;
  std::string message;
  std::string url;
  int64_t expires = 0;
  std::string source;
  std::string key;
  uint64_t number = 0;
};

// bridge/app_access: whether the bridge is online, whether the login has a password, and the accounts of the app
// taken back since its start.
struct AppAccess {
  bool online = false;
  bool login = false;
  std::vector<std::string> revoked;
};
// Anything that is not such a text counts as offline without a login.
AppAccess ParseAppAccess(const std::string& text);

// What the talk needs of the node.
struct TalkPort {
  // camera/talk_seat: a new place (true; its answer goes to OnSeat; tls: reached through the encrypted door) or the end
  // of the place (false); false when the service is not there.
  std::function<bool(bool open, bool tls)> seat;
  // mowbite_talk reads source with key, its samples go to the player at gain for at most max_s, the end of that talk
  // to OnPlayerEnded with id; false and why when it did not start.
  std::function<bool(const std::string& source, const std::string& key, double gain, double max_s, uint64_t id,
                     std::string* error)>
      begin;
  // The talk of the player and mowbite_talk end.
  std::function<void()> end;
  // Whether mowbite_talk ended with exit 0 (true) or otherwise (false); nullopt while it runs.
  std::function<std::optional<bool>()> exited_well;
  // The answer to a call of talk.start or talk.stop.
  std::function<void(const std::string& request_id, const RpcOutcome& outcome)> answer;
  // An event for events/json, its type and details.
  std::function<void(const std::string& type, const Json& details)> event;
  // mowbite/sound/talk: {since, seconds_left} while a talk goes on, null once none does.
  std::function<void(const Json& status)> status;
  std::function<void(const std::string& line)> log;
};

// talk.start and talk.stop, only for the accounts of the app while the login has a password: the owner talks over the
// speaker through the stream server (camera/talk_seat), mowbite_talk and the player, which ends the talk before any
// other sound (G71). It ends with talk.stop, the sender, 0.5 s without samples, kTalkMaxSeconds, a warning, the
// emergency, a login without a password or the account taken back (REVOKED), and the bridge offline (OFFLINE). Every
// method runs in the executor, OnPlayerEnded in any thread; nothing here waits.
class TalkControl {
 public:
  // max_gain: the gain of a talk at talk 100 of sound.volume, as talk_max_gain of the platform; never more.
  TalkControl(const SoundService& sound, double max_gain, TalkPort port);

  static const std::vector<std::string>& Methods();
  // Answers talk.start (maybe later, once the seat is there) and talk.stop through the port; false for another method.
  // params: the JSON text of the call, empty for none; now: steady s, wall: unix s.
  bool Call(const std::string& method, const std::string& request_id, const std::string& account,
            const std::string& params, double now);
  void OnSeat(const TalkSeatAnswer& answer, double now, double wall);
  // camera/talk: the sender of place number came (sending) or the place ended (over).
  void OnCameraTalk(uint64_t number, const std::string& state, double now);
  void OnAccess(const AppAccess& access, double now);
  void OnPlayerEnded(uint64_t id, TalkEnd why);
  // A few times a second.
  void Tick(double now);
  bool Busy() const { return phase_ != Phase::kIdle; }

 private:
  enum class Phase { kIdle, kSeat, kWaiting, kTalking };

  // Why no talk may begin now, empty with *gain the gain it plays at.
  std::string Refusal(double* gain) const;
  void Refuse(const std::string& request_id, const std::string& reason, const std::string& message);
  void Begin(double now);
  // detail: what failed, with FAILED.
  void End(const std::string& reason, double now, const std::string& detail = "");
  void Status(double now);

  const SoundService& sound_;
  const double max_gain_;
  TalkPort port_;
  AppAccess access_;
  Phase phase_ = Phase::kIdle;
  // The call of talk.start while the seat is asked for, and the account that talks.
  std::string request_id_;
  std::string account_;
  double seat_deadline_ = 0;
  // The place and what mowbite_talk reads.
  uint64_t number_ = 0;
  std::string source_;
  std::string key_;
  double gain_ = 0;
  // When the talk began (steady s and unix s), when its sender has to be there, when its status went out.
  double started_ = 0;
  double since_ = 0;
  double sender_deadline_ = 0;
  double status_at_ = 0;
  // The talk of the player that goes on, and when its samples ended (kEnded) while the end of mowbite_talk is
  // waited for, -1 for not.
  uint64_t id_ = 0;
  double input_ended_ = -1;
  // What the player told, from its thread.
  std::mutex ended_mutex_;
  std::optional<std::pair<uint64_t, TalkEnd>> ended_;
};

// mowbite_talk as a child: its stdout a pipe for the player, its key in the environment. A thread of its own reaps it
// and sends SIGKILL kTalkKillSeconds after Stop, so nothing here waits but the destructor.
class TalkProgram {
 public:
  TalkProgram() = default;
  TalkProgram(const TalkProgram&) = delete;
  TalkProgram& operator=(const TalkProgram&) = delete;
  ~TalkProgram();

  // false and why when it did not start; *out the read end of its stdout, now the caller's.
  bool Start(const std::string& program, const std::string& source, const std::string& key, int* out,
             std::string* error);
  // SIGTERM now, SIGKILL after kTalkKillSeconds.
  void Stop();
  // Its wait status once it ended.
  std::optional<int> Ended() const;

 private:
  void Reap();

  pid_t pid_ = -1;
  std::thread reaper_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> ended_{false};
  std::atomic<int> status_{0};
};

}  // namespace mowbite_sound

#endif  // MOWBITE_SOUND_TALK_H
