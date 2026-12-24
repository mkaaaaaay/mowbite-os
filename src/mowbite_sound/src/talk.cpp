#include "mowbite_sound/talk.h"

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "mowbite_bridge/rpc_outcome.h"

namespace mowbite_sound {

namespace {

// The group of x-reasons whose reasons the refusals of talk.start carry.
constexpr char kRefused[] = "TALK_REFUSED";
constexpr char kStart[] = "talk.start";
constexpr char kStop[] = "talk.stop";
// How often the reaper looks whether mowbite_talk ended, in ms.
constexpr int kReapMs = 20;

double Steady() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// The words of a reason of TalkControl::Refusal.
std::string MessageOf(const std::string& reason) {
  if (reason == "EMERGENCY") return "No talk during an emergency";
  if (reason == "NO_SPEAKER") return "No speaker is confirmed for this mower, or it has no gain for the talk";
  if (reason == "MUTED") return "The volume of the talk is 0";
  if (reason == "NOT_READY") return "The speaker does not answer yet";
  if (reason == "LOGIN_OPEN") return "Only while the login has a password";
  return reason;
}

// *tls of the params of talk.start, which needs none; false when it is neither true nor false.
bool TlsOf(const std::string& params, bool* tls) {
  const Json given = Json::parse(params, nullptr, false);
  *tls = false;
  if (!given.is_object() || !given.contains("tls")) return true;
  if (!given["tls"].is_boolean()) return false;
  *tls = given["tls"].get<bool>();
  return true;
}

}  // namespace

AppAccess ParseAppAccess(const std::string& text) {
  const Json json = Json::parse(text, nullptr, false);
  AppAccess access;
  if (!json.is_object()) return access;
  access.online = json.value("online", Json()) == Json(true);
  access.login = json.value("login", Json()) == Json(true);
  const Json revoked = json.value("revoked", Json());
  if (revoked.is_array()) {
    for (const Json& account : revoked) {
      if (account.is_string()) access.revoked.push_back(account.get<std::string>());
    }
  }
  return access;
}

TalkControl::TalkControl(const SoundService& sound, double max_gain, TalkPort port)
    : sound_(sound), max_gain_(max_gain), port_(std::move(port)) {}

const std::vector<std::string>& TalkControl::Methods() {
  static const std::vector<std::string> methods = {kStart, kStop};
  return methods;
}

void TalkControl::Refuse(const std::string& request_id, const std::string& reason, const std::string& message) {
  port_.log("talk.start refused: " + message);
  port_.answer(request_id, mowbite_bridge::Refusal(kRefused, reason, message));
}

bool TalkControl::Call(const std::string& method, const std::string& request_id, const std::string& account,
                       const std::string& params, double now) {
  if (method == kStop) {
    // Only the account that talks ends its talk; without one it does nothing.
    if (!account.empty() && account == account_) {
      if (phase_ == Phase::kSeat) {
        port_.seat(false, false);
        Refuse(request_id_, "NOT_READY", "talk.stop came before the place for the talk");
        phase_ = Phase::kIdle;
        account_.clear();
      } else {
        End("STOPPED", now);
      }
    }
    port_.answer(request_id, mowbite_bridge::Ok(Json::object()));
    return true;
  }
  if (method != kStart) return false;
  if (account.empty()) {
    Refuse(request_id, "NOT_APP", "talk.start goes only over the branch of an account of the app");
    return true;
  }
  bool tls = false;
  if (!TlsOf(params, &tls)) {
    port_.answer(request_id, mowbite_bridge::InvalidParams("tls is true or false"));
    return true;
  }
  if (phase_ != Phase::kIdle) {
    Refuse(request_id, "BUSY", "Someone talks over the mower already");
    return true;
  }
  const std::string refused = Refusal(&gain_);
  if (!refused.empty()) {
    Refuse(request_id, refused, MessageOf(refused));
    return true;
  }
  phase_ = Phase::kSeat;
  request_id_ = request_id;
  account_ = account;
  seat_deadline_ = now + kTalkSeatSeconds;
  if (!port_.seat(true, tls)) {
    phase_ = Phase::kIdle;
    account_.clear();
    Refuse(request_id, "NO_MEDIA_SERVER", "The camera service of the stream server is not there");
  }
  return true;
}

std::string TalkControl::Refusal(double* gain) const {
  if (!access_.login) return "LOGIN_OPEN";
  double share = 0;
  const std::string refused = sound_.TalkRefusal(&share);
  if (!refused.empty()) return refused;
  if (max_gain_ <= 0) return "NO_SPEAKER";
  // The limit holds whatever the share: no call plays a talk above max_gain_.
  *gain = std::min(max_gain_ * share, max_gain_);
  return "";
}

void TalkControl::OnSeat(const TalkSeatAnswer& answer, double now, double wall) {
  if (phase_ != Phase::kSeat) {
    // Too late: the call was answered already.
    if (answer.refused.empty()) port_.seat(false, false);
    return;
  }
  phase_ = Phase::kIdle;
  if (!answer.refused.empty()) {
    Refuse(request_id_, answer.refused, answer.message);
    account_.clear();
    return;
  }
  // What may have changed while the place was asked for.
  const std::string refused = Refusal(&gain_);
  if (!refused.empty()) {
    port_.seat(false, false);
    Refuse(request_id_, refused, MessageOf(refused));
    account_.clear();
    return;
  }
  phase_ = Phase::kWaiting;
  number_ = answer.number;
  source_ = answer.source;
  key_ = answer.key;
  started_ = now;
  since_ = wall;
  sender_deadline_ = now + kTalkSenderSeconds;
  port_.answer(request_id_, mowbite_bridge::Ok({{"url", answer.url},
                                                {"protocol", "whip"},
                                                {"seconds", static_cast<int64_t>(kTalkMaxSeconds)},
                                                {"expires", answer.expires}}));
  port_.log("Talk of " + account_ + " begins");
  port_.event("TALK_STARTED", {{"severity", "info"}, {"resume", "auto"}});
  Status(now);
}

void TalkControl::OnCameraTalk(uint64_t number, const std::string& state, double now) {
  if (number != number_ || (phase_ != Phase::kWaiting && phase_ != Phase::kTalking)) return;
  if (state == "sending" && phase_ == Phase::kWaiting) {
    Begin(now);
  } else if (state == "over") {
    End(phase_ == Phase::kTalking ? "CLOSED" : "LOST", now);
  }
}

void TalkControl::Begin(double now) {
  ++id_;
  input_ended_ = -1;
  std::string error;
  const double left = std::max(0.0, kTalkMaxSeconds - (now - started_));
  if (!port_.begin(source_, key_, gain_, left, id_, &error)) End("FAILED", now, error);
  else phase_ = Phase::kTalking;
}

void TalkControl::OnAccess(const AppAccess& access, double now) {
  access_ = access;
  if (phase_ != Phase::kWaiting && phase_ != Phase::kTalking) return;
  if (!access.online) {
    // Without the bridge no talk.stop would come.
    End("OFFLINE", now);
  } else if (!access.login ||
             std::find(access.revoked.begin(), access.revoked.end(), account_) != access.revoked.end()) {
    End("REVOKED", now);
  }
}

void TalkControl::OnPlayerEnded(uint64_t id, TalkEnd why) {
  const std::lock_guard<std::mutex> lock(ended_mutex_);
  ended_ = std::make_pair(id, why);
}

void TalkControl::Tick(double now) {
  std::optional<std::pair<uint64_t, TalkEnd>> ended;
  {
    const std::lock_guard<std::mutex> lock(ended_mutex_);
    ended.swap(ended_);
  }
  if (ended && ended->first == id_ && phase_ == Phase::kTalking) {
    switch (ended->second) {
      // A Stop or a cue in an emergency is its alarm.
      case TalkEnd::kStopped: End(sound_.EmergencyNow() ? "EMERGENCY" : "STOPPED", now); break;
      case TalkEnd::kCue: End(sound_.EmergencyNow() ? "EMERGENCY" : "WARNING", now); break;
      case TalkEnd::kLost: End("LOST", now); break;
      case TalkEnd::kTime: End("TIME", now); break;
      case TalkEnd::kFailed: End("FAILED", now, "the speaker failed"); break;
      // mowbite_talk ended: closed by the stream server when it exits 0, else lost.
      case TalkEnd::kEnded: input_ended_ = now; break;
    }
  }
  if (phase_ == Phase::kTalking && input_ended_ >= 0) {
    const std::optional<bool> well = port_.exited_well();
    if (well || now - input_ended_ > kTalkExitSeconds) End(well.value_or(false) ? "CLOSED" : "LOST", now);
  }
  if (phase_ == Phase::kSeat && now > seat_deadline_) {
    phase_ = Phase::kIdle;
    port_.seat(false, false);
    Refuse(request_id_, "NO_MEDIA_SERVER", "camera/talk_seat gave no answer");
    account_.clear();
  }
  if (phase_ != Phase::kWaiting && phase_ != Phase::kTalking) return;
  // The player ends the talk at the alarm already; this holds for any way the emergency came.
  if (sound_.EmergencyNow()) {
    End("EMERGENCY", now);
  } else if (now - started_ >= kTalkMaxSeconds) {
    End("TIME", now);
  } else if (phase_ == Phase::kWaiting && now > sender_deadline_) {
    End("LOST", now);
  } else if (now - status_at_ >= kTalkStatusSeconds) {
    Status(now);
  }
}

void TalkControl::Status(double now) {
  status_at_ = now;
  const auto left = static_cast<int64_t>(std::ceil(std::max(0.0, kTalkMaxSeconds - (now - started_))));
  port_.status({{"since", static_cast<int64_t>(std::floor(since_))}, {"seconds_left", left}});
}

void TalkControl::End(const std::string& reason, double now, const std::string& detail) {
  if (phase_ != Phase::kWaiting && phase_ != Phase::kTalking) return;
  if (phase_ == Phase::kTalking) port_.end();
  port_.seat(false, false);
  phase_ = Phase::kIdle;
  input_ended_ = -1;
  port_.log("Talk of " + account_ + " ended: " + reason + (detail.empty() ? "" : " (" + detail + ")"));
  account_.clear();
  key_.clear();
  Json details = {{"reason", reason}, {"seconds", std::round((now - started_) * 10) / 10}};
  if (!detail.empty()) details["detail"] = detail;
  details["severity"] = "info";
  details["resume"] = "auto";
  port_.event("TALK_ENDED", details);
  port_.status(Json());
}

TalkProgram::~TalkProgram() {
  Stop();
  if (reaper_.joinable()) reaper_.join();
}

bool TalkProgram::Start(const std::string& program, const std::string& source, const std::string& key, int* out,
                        std::string* error) {
  int fds[2];
  if (::pipe2(fds, O_CLOEXEC) != 0) {
    *error = std::string("pipe: ") + std::strerror(errno);
    return false;
  }
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&actions, fds[1], STDOUT_FILENO);
  // The threads of the node may block signals; the program starts with none blocked and default handlers.
  posix_spawnattr_t attr;
  posix_spawnattr_init(&attr);
  sigset_t none;
  sigemptyset(&none);
  sigset_t defaults;
  sigemptyset(&defaults);
  for (const int number : {SIGPIPE, SIGTERM, SIGINT}) sigaddset(&defaults, number);
  posix_spawnattr_setsigmask(&attr, &none);
  posix_spawnattr_setsigdefault(&attr, &defaults);
  posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
  // The key only in the environment, never in the arguments anyone can list.
  std::string user = "MOWBITE_TALK_USER=talk", secret = "MOWBITE_TALK_KEY=" + key;
  char* env[] = {user.data(), secret.data(), nullptr};
  std::string first = program, second = source;
  char* args[] = {first.data(), second.data(), nullptr};
  const int spawned = posix_spawn(&pid_, program.c_str(), &actions, &attr, args, env);
  posix_spawn_file_actions_destroy(&actions);
  posix_spawnattr_destroy(&attr);
  ::close(fds[1]);
  if (spawned != 0) {
    ::close(fds[0]);
    pid_ = -1;
    *error = "cannot start " + program + ": " + std::strerror(spawned);
    return false;
  }
  *out = fds[0];
  reaper_ = std::thread([this] { Reap(); });
  return true;
}

void TalkProgram::Stop() {
  if (pid_ <= 0 || ended_ || stop_.exchange(true)) return;
  ::kill(pid_, SIGTERM);
}

std::optional<int> TalkProgram::Ended() const {
  if (!ended_) return std::nullopt;
  return status_.load();
}

void TalkProgram::Reap() {
  double killed_at = -1;
  double stopped_at = -1;
  while (true) {
    int status = 0;
    const pid_t done = ::waitpid(pid_, &status, WNOHANG);
    if (done == pid_ || (done < 0 && errno != EINTR)) {
      status_ = done == pid_ ? status : -1;
      ended_ = true;
      return;
    }
    const double now = Steady();
    if (stop_ && stopped_at < 0) stopped_at = now;
    if (stopped_at >= 0 && killed_at < 0 && now - stopped_at >= kTalkKillSeconds) {
      ::kill(pid_, SIGKILL);
      killed_at = now;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kReapMs));
  }
}

}  // namespace mowbite_sound
