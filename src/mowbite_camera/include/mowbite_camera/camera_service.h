#ifndef MOWBITE_CAMERA_CAMERA_SERVICE_H
#define MOWBITE_CAMERA_CAMERA_SERVICE_H

#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_bridge/rpc_outcome.h"
#include "mowbite_camera/camera_list.h"
#include "mowbite_camera/http_server.h"
#include "mowbite_camera/route.h"
#include "mowbite_camera/seats.h"
#include "mowbite_camera/stream_config.h"

namespace mowbite_camera {

using mowbite_bridge::RpcOutcome;

// The encrypted door of the mower (host/mowbite_host/door.py, host/door) and its paths to the pictures and the talk.
constexpr uint16_t kDoorPort = 8443;
constexpr char kDoorMjpeg[] = "/camera/mjpeg";
constexpr char kDoorWebrtc[] = "/camera/webrtc";

struct ServiceConfig {
  uint16_t mjpeg_port = 8890;
  // Where the stream server takes WHEP.
  uint16_t webrtc_port = StreamConfig().webrtc_port;
  // The host of the urls; empty: the IPv4 address of the default route at the time of camera.stream.
  std::string public_host;
  // The path of the stream server the app sends its talk to, empty for none; mowbite_talk reads it over RTSP on
  // 127.0.0.1:talk_rtsp_port.
  std::string talk_path;
  uint16_t talk_rtsp_port = StreamConfig().rtsp_port;
};

// The name mowbite_talk reads the talk with; its key is new with each place.
constexpr char kTalkReader[] = "talk";

// The place of the app's talk on the stream server (camera/talk_seat), or why there is none.
struct TalkSeat {
  // Empty when there is one, else NO_MEDIA_SERVER or CELLULAR with a few words.
  std::string refused;
  std::string message;
  // Where the app sends (WHIP) with the token of the place, and when that token expires (unix s).
  std::string url;
  int64_t expires = 0;
  // Where mowbite_talk reads the talk, with kTalkReader and this key.
  std::string source;
  std::string key;
  // Counts the places from 1, for camera/talk.
  uint64_t number = 0;
};

// What became of the place of the talk: its sender came (sending) or it ended (over).
struct TalkNews {
  uint64_t number = 0;
  std::string state;
};

struct Clocks {
  // A steady clock (CLOCK_MONOTONIC, as the exit notes have it) and the time of day as unix time, both in s.
  std::function<double()> steady;
  std::function<double()> wall;
};

// What is left to do after calls into the service.
struct Effects {
  // The details of CAMERA_CHANGED events.
  std::vector<Json> events;
  // Connections of the HTTP server and sessions of the stream server to end.
  std::vector<uint64_t> close;
  std::vector<std::string> kick;
  std::vector<TalkNews> talk;
};

// How the unlock service of a camera answered camera.unlock, or that it did not.
struct UnlockReply {
  enum class Kind { kAnswered, kNoService, kTimeout };
  Kind kind = Kind::kAnswered;
  bool success = false;
  std::string message;
};

// A call of camera.unlock to send to the unlock service of its camera now.
struct UnlockCall {
  uint64_t key = 0;
  std::string camera;
};

// The answer to a call of camera.unlock, for the request with that id.
struct UnlockAnswer {
  std::string request_id;
  std::string camera;
  RpcOutcome outcome;
};

// How long camera.unlock waits for the service, in s.
constexpr double kUnlockSeconds = 5.0;
// The newest bridge/robot_state and hw/status that count for camera.unlock, in s since they came.
constexpr double kStateMaxAge = 3.0;
constexpr double kHardwareMaxAge = 1.0;

// camera.list, camera.stream and camera.unlock over the cameras of hw/cameras, the places of their viewers, and who
// may connect: viewers of MJPEG at the HTTP server and what the stream server asks before it lets someone in. Every
// method may be called from any thread.
class CameraService {
 public:
  CameraService(ServiceConfig config, Clocks clocks, const RandomBytes& random = SystemRandom,
                std::function<std::string()> route = DefaultRouteAddress);

  static const std::vector<std::string>& Methods();

  // An entry of hw/cameras; what was wrong with it, empty when nothing was.
  std::string OnCamera(const CameraEntry& entry);
  // The exit note of a process: when it ended (its mono) and whether it stays down.
  void OnProcessEnded(const std::string& process, double mono, bool down);
  // Why webrtc does not work now, a reason of the cameras with a few words; an empty reason: it works.
  void SetWebrtc(const std::string& reason, const std::string& detail);
  // host/cellular and logic/alarm (CellularBlocks); places that may no longer stream end.
  void SetCellular(bool blocked);
  // Whether the stream server is up and takes the talk.
  void SetStreamUp(bool up);
  // A new place for the talk of the app; an earlier one ends first (mowbite_sound asks only while none talks). tls:
  // its url leads through the encrypted door.
  TalkSeat OpenTalk(bool tls = false);
  // The place of the talk ends and its sender is put off the path; nothing without one.
  void CloseTalk();
  // nullopt for a method of another node.
  std::optional<RpcOutcome> Call(const std::string& method, const Json& params);
  // camera.unlock: a refusal, or nullopt with the id of the camera; then the call waits for its unlock service
  // (SendUnlocks) and its answer (AnswerUnlock) until kUnlockSeconds have passed (ExpiredUnlocks).
  std::optional<RpcOutcome> BeginUnlock(const std::string& request_id, const Json& params, std::string* id);
  // The waiting calls not sent yet whose camera has its service now (ready, called with the lock held); sent from now.
  // A call whose mower is no longer at rest is not sent; ExpiredUnlocks ends it with NOT_AT_REST.
  std::vector<UnlockCall> SendUnlocks(const std::function<bool(const std::string&)>& ready);
  // The calls refused before sending and those past their time: UNSUPPORTED when never sent, else TIMEOUT.
  std::vector<UnlockAnswer> ExpiredUnlocks();
  // What the unlock service answered to call key; nullopt when the call ended before.
  std::optional<UnlockAnswer> AnswerUnlock(uint64_t key, const UnlockReply& reply);
  // The answer of camera.unlock to what the unlock service of the camera did.
  RpcOutcome EndUnlock(const std::string& id, const UnlockReply& reply) const;
  // bridge/robot_state and hw/status, for whether the mower is at rest.
  void OnRobotState(const std::string& state, const std::string& sub_state);
  void OnBlade(bool running);
  // Tokens nobody used in time give their place back.
  void Tick();
  Effects TakeEffects();

  bool HasCameras() const;
  std::vector<CameraEntry> Cameras() const;
  std::vector<std::string> Processes() const;
  std::map<std::string, std::string> WebrtcSources() const;
  // The views someone watches over mjpeg (ViewOf).
  std::vector<std::string> MjpegCameras() const;
  // Someone watches a camera or is about to.
  bool Watched() const;

  // The sessions of the stream server that hold a place, the sender of the talk among them.
  std::vector<std::string> WebrtcSessions() const;
  // The sessions the stream server has now; a place whose session is missing twice in a row is free.
  void OnSessions(const std::vector<std::string>& alive);
  // The stream server ended and its sessions with it.
  void OnStreamServerGone();

  // GET /camera/<view>.mjpg?t=<token> of a viewer, and the end of its connection.
  HttpAnswer OnViewer(const HttpRequest& request);
  void OnViewerGone(uint64_t connection);
  // POST /auth of the stream server: 200 lets the request in, anything else keeps it out. The talk: one sender with
  // the token of its place, the reader only from 127.0.0.1 over RTSP with the key of that place.
  HttpAnswer OnAuth(const HttpRequest& request);

  // What the node sends with its own calls of the stream server; the password is empty without random numbers.
  const std::string& api_user() const {
    return api_user_;
  }
  const std::string& api_password() const {
    return api_password_;
  }

 private:
  RpcOutcome Stream(const Json& params);
  // The start of a url for the protocol on this host, up to the path; tls: through the encrypted door.
  std::string Origin(const std::string& host, const std::string& protocol, bool tls) const;
  // The connections of the dropped places end.
  void End(const std::vector<Seat>& dropped);
  // The place of the talk ends, with news when there was one; kick: its sender is put off the path.
  void EndTalkLocked(bool kick = true);
  HttpAnswer TalkAuth(const std::string& action, const Json& asked);
  void CollectLocked();
  // Why the mower is not at rest now, empty when it is.
  std::string Unrest() const;

  const ServiceConfig config_;
  const Clocks clocks_;
  const std::function<std::string()> route_;
  const RandomBytes random_;
  const std::string api_user_ = "mowbite";
  const std::string api_password_;

  mutable std::mutex mutex_;
  CameraList list_;
  Seats seats_;
  // The place of the talk: its seat, the key of its reader and its number; and the facts for a new one.
  Seats talk_;
  std::string talk_key_;
  uint64_t talk_number_ = 0;
  bool stream_up_ = false;
  bool cellular_blocked_ = false;
  // Session -> how often in a row the stream server did not have it.
  std::map<std::string, int> missing_;
  Effects effects_;
  // The last robot state with its sub state and whether the blade turned, each with when it came (steady s, -1 for
  // never).
  std::string state_;
  std::string sub_state_;
  double state_at_ = -1;
  bool blade_running_ = false;
  double blade_at_ = -1;
  // The calls of camera.unlock that wait for the unlock service of their camera, by key.
  struct WaitingUnlock {
    std::string request_id;
    std::string camera;
    double deadline = 0;
    bool sent = false;
    std::optional<RpcOutcome> refused;
  };
  std::map<uint64_t, WaitingUnlock> unlocks_;
  uint64_t next_unlock_ = 0;
};

}  // namespace mowbite_camera

#endif  // MOWBITE_CAMERA_CAMERA_SERVICE_H
