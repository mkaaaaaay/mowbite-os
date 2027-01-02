#include "mowbite_camera/camera_service.h"

#include <algorithm>
#include <cmath>

#include "mowbite_bridge/json_rpc.h"

namespace mowbite_camera {

namespace {

// The groups of x-reasons whose reasons the refusals of camera.stream and camera.unlock carry.
constexpr char kRefused[] = "CAMERA_REFUSED";
constexpr char kUnlockRefused[] = "CAMERA_UNLOCK_REFUSED";
constexpr char kLocked[] = "LOCKED_AFTER_CRASH";
// What the unlock service answers for a camera without a lock.
constexpr char kNotLockedAnswer[] = "not locked";
// The reason of the lock goes to the app: its first line, at most this long.
constexpr size_t kMaxReasonBytes = 200;
constexpr char kPathPrefix[] = "/camera/";
constexpr char kPathSuffix[] = ".mjpg";
// The protocols kept of a camera that cannot stream.
const std::vector<std::string> kNone;
// A session the stream server lacks this often in a row is over.
constexpr int kMissingLimit = 2;
// The connection of a sender of the talk over RTSP from this host (tests): no session of WebRTC, so the API neither
// lists nor kicks it; its place ends with CloseTalk.
constexpr char kLocalSender[] = "local";

using mowbite_bridge::Ok;
using mowbite_bridge::Refusal;

// The token of a url of camera.stream (its query t), empty without one.
std::string TokenOf(const std::string& url) {
  const size_t query = url.find('?');
  return query == std::string::npos ? "" : QueryValue(url.substr(query + 1), "t");
}

RpcOutcome Invalid(std::string message) {
  return mowbite_bridge::InvalidParams(std::move(message));
}

RpcOutcome RefuseUnlock(const std::string& reason, const std::string& message, const Json& details = Json::object()) {
  return Refusal(kUnlockRefused, reason, message, details);
}

// The first line of text without the blanks around it, cut to max bytes at a whole UTF-8 character.
std::string FirstLine(const std::string& text, size_t max) {
  const std::string line = Trim(text.substr(0, text.find_first_of("\r\n")));
  if (line.size() <= max) return line;
  size_t end = max;
  while (end > 0 && (static_cast<unsigned char>(line[end]) & 0xC0) == 0x80) --end;
  return line.substr(0, end);
}

// A text field of the stream server's request, empty when it is missing or null.
std::string Text(const Json& json, const char* key) {
  const auto found = json.find(key);
  return found != json.end() && found->is_string() ? found->get<std::string>() : "";
}

}  // namespace

CameraService::CameraService(ServiceConfig config, Clocks clocks, const RandomBytes& random,
                             std::function<std::string()> route)
    : config_(std::move(config)), clocks_(std::move(clocks)), route_(std::move(route)), random_(random),
      api_password_(RandomHex(random, kTokenBytes)), seats_(random), talk_(random, 1) {}

const std::vector<std::string>& CameraService::Methods() {
  static const std::vector<std::string> methods = {"camera.list", "camera.stream", "camera.unlock"};
  return methods;
}

std::string CameraService::OnCamera(const CameraEntry& entry) {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::string problem;
  list_.Update(entry, clocks_.steady(), &problem);
  CollectLocked();
  return problem;
}

void CameraService::OnProcessEnded(const std::string& process, double mono, bool down) {
  const std::lock_guard<std::mutex> lock(mutex_);
  list_.ProcessEnded(process, mono, down);
  CollectLocked();
}

void CameraService::SetWebrtc(const std::string& reason, const std::string& detail) {
  const std::lock_guard<std::mutex> lock(mutex_);
  list_.SetWebrtc(reason, detail);
  CollectLocked();
}

void CameraService::SetCellular(bool blocked) {
  const std::lock_guard<std::mutex> lock(mutex_);
  cellular_blocked_ = blocked;
  list_.SetCellular(blocked);
  CollectLocked();
}

void CameraService::SetStreamUp(bool up) {
  const std::lock_guard<std::mutex> lock(mutex_);
  stream_up_ = up;
}

std::string CameraService::Origin(const std::string& host, const std::string& protocol, bool tls) const {
  const bool mjpeg = protocol == kMjpeg;
  if (tls) return "https://" + host + ":" + std::to_string(kDoorPort) + (mjpeg ? kDoorMjpeg : kDoorWebrtc);
  return "http://" + host + ":" + std::to_string(mjpeg ? config_.mjpeg_port : config_.webrtc_port);
}

TalkSeat CameraService::OpenTalk(bool tls) {
  const std::lock_guard<std::mutex> lock(mutex_);
  EndTalkLocked();
  TalkSeat seat;
  const std::string host = config_.public_host.empty() ? route_() : config_.public_host;
  if (config_.talk_path.empty() || !stream_up_ || host.empty()) {
    seat.refused = "NO_MEDIA_SERVER";
    seat.message = config_.talk_path.empty() ? "This mower has no path for the talk"
                   : !stream_up_            ? "The stream server is not up"
                                            : "The mower has no default route to take its address from";
    return seat;
  }
  // As the live picture: not over the modem unless the owner allowed it.
  if (cellular_blocked_) {
    seat.refused = "CELLULAR";
    seat.message = "The mower is online over the modem and live_cellular is off";
    return seat;
  }
  std::string token;
  const std::string key = RandomHex(random_, kTokenBytes);
  if (key.empty() || talk_.Grant("", config_.talk_path, kWebrtc, clocks_.steady(), &token) != Seats::Granted::kOk) {
    seat.refused = "NO_MEDIA_SERVER";
    seat.message = "No random numbers for a token";
    return seat;
  }
  talk_key_ = key;
  seat.number = ++talk_number_;
  seat.url = Origin(host, kWebrtc, tls) + "/" + config_.talk_path + "/whip?t=" + token;
  seat.expires = static_cast<int64_t>(std::floor(clocks_.wall() + kTokenSeconds));
  seat.source = "rtsp://127.0.0.1:" + std::to_string(config_.talk_rtsp_port) + "/" + config_.talk_path;
  seat.key = key;
  return seat;
}

void CameraService::CloseTalk() {
  const std::lock_guard<std::mutex> lock(mutex_);
  EndTalkLocked();
}

void CameraService::EndTalkLocked(bool kick) {
  talk_key_.clear();
  if (talk_.seats().empty()) return;
  std::vector<Seat> dropped = talk_.DropProtocol(kWebrtc);
  dropped.erase(std::remove_if(dropped.begin(), dropped.end(),
                               [](const Seat& seat) { return seat.connection == kLocalSender; }),
                dropped.end());
  if (kick) End(dropped);
  effects_.talk.push_back({talk_number_, "over"});
}

void CameraService::CollectLocked() {
  for (const CameraChange& change : list_.TakeChanges()) {
    const CameraState& state = change.news.state;
    Json details = {{"camera_id", change.camera_id}, {"available", state.available}};
    if (!state.available) {
      details["reason"] = state.reason;
      if (!state.detail.empty()) details["message"] = state.detail;
    }
    details["protocols"] = change.news.protocols;
    details["width"] = change.news.width;
    details["height"] = change.news.height;
    details["severity"] = "info";
    details["resume"] = "auto";
    effects_.events.push_back(std::move(details));
    // Places that no longer fit what the camera offers end.
    End(seats_.DropCamera(change.camera_id, state.available ? change.news.protocols : kNone));
  }
}

std::optional<RpcOutcome> CameraService::Call(const std::string& method, const Json& params) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (method == "camera.list") return Ok(list_.List());
  if (method == "camera.stream") return Stream(params);
  return std::nullopt;
}

void CameraService::End(const std::vector<Seat>& dropped) {
  for (const Seat& seat : dropped) {
    if (seat.protocol == kMjpeg) {
      effects_.close.push_back(std::stoull(seat.connection));
    } else {
      effects_.kick.push_back(seat.connection);
    }
  }
}

RpcOutcome CameraService::Stream(const Json& params) {
  if (!params.is_object() || !params.contains("id") || !params["id"].is_string()) {
    return Invalid("camera.stream needs the id of a camera");
  }
  const std::string id = params["id"].get<std::string>();
  const CameraEntry* camera = list_.Find(id);
  if (!camera) return Invalid("No camera with this id");
  std::string protocol;
  if (params.contains("protocol")) {
    if (!params["protocol"].is_string()) return Invalid("protocol is mjpeg or webrtc");
    protocol = params["protocol"].get<std::string>();
    if (std::find(camera->protocols.begin(), camera->protocols.end(), protocol) == camera->protocols.end()) {
      return Invalid("Camera " + id + " does not stream with this protocol");
    }
  }
  const CameraState state = list_.State(id);
  if (!state.available) {
    return Refusal(kRefused, state.reason, "Camera " + id + " cannot stream now: " + state.reason +
                                    (state.detail.empty() ? "" : " (" + state.detail + ")"));
  }
  bool detections = camera->detections;
  if (params.contains("detections")) {
    if (!params["detections"].is_boolean()) return Invalid("detections is true or false");
    if (params["detections"].get<bool>() && !camera->detections) {
      return Invalid("Camera " + id + " has no boxes of the camera AI");
    }
    detections = params["detections"].get<bool>();
  }
  std::string replaced;
  if (params.contains("replaces")) {
    if (!params["replaces"].is_string()) return Invalid("replaces is the url of an earlier camera.stream");
    replaced = TokenOf(params["replaces"].get<std::string>());
  }
  if (params.contains("tls") && !params["tls"].is_boolean()) return Invalid("tls is true or false");
  const bool tls = params.value("tls", false);
  const std::string view = ViewOf(id, camera->detections && !detections);
  if (protocol.empty()) protocol = camera->protocols.front();
  if (protocol == kWebrtc && !list_.webrtc_reason().empty()) {
    return Refusal(kRefused, list_.webrtc_reason(),
                   "Camera " + id + " cannot stream with webrtc now: " + list_.webrtc_detail());
  }
  const std::string host = config_.public_host.empty() ? route_() : config_.public_host;
  if (host.empty()) {
    return Refusal(kRefused, kNotSetUp, "The mower has no default route to take its address from: set public_host");
  }
  // The place of the picture the viewer leaves is free for this one.
  if (!replaced.empty()) End(seats_.DropToken(replaced));
  std::string token;
  switch (seats_.Grant(id, view, protocol, clocks_.steady(), &token)) {
    case Seats::Granted::kOk: break;
    case Seats::Granted::kBusy: return Refusal(kRefused, "CAMERA_BUSY", "Two viewers are watching already");
    case Seats::Granted::kNoRandom:
      return {false, Json(), mowbite_bridge::kInternalError, "No random numbers for a token", Json()};
  }
  const std::string path = protocol == kMjpeg ? kPathPrefix + view + kPathSuffix : "/" + view + "/whep";
  const std::string url = Origin(host, protocol, tls) + path + "?t=" + token;
  // Rounded down, so the client never counts on more time than the token has.
  const auto expires = static_cast<int64_t>(std::floor(clocks_.wall() + kTokenSeconds));
  return Ok({{"url", url}, {"protocol", protocol}, {"expires", expires}, {"detections", detections}});
}

std::optional<RpcOutcome> CameraService::BeginUnlock(const std::string& request_id, const Json& params,
                                                     std::string* id) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!params.is_object() || !params.contains("id") || !params["id"].is_string()) {
    return Invalid("camera.unlock needs the id of a camera");
  }
  *id = params["id"].get<std::string>();
  if (!list_.Find(*id)) return Invalid("No camera with this id");
  const CameraState state = list_.State(*id);
  if (state.reason != kLocked) {
    return RefuseUnlock("NOT_LOCKED", "Camera " + *id + " is not locked after a crash");
  }
  const std::string unrest = Unrest();
  if (!unrest.empty()) {
    return RefuseUnlock("NOT_AT_REST", "Camera " + *id + " is unlocked only at rest: " + unrest);
  }
  unlocks_[next_unlock_++] = {request_id, *id, clocks_.steady() + kUnlockSeconds, false, std::nullopt};
  return std::nullopt;
}

std::vector<UnlockCall> CameraService::SendUnlocks(const std::function<bool(const std::string&)>& ready) {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::vector<UnlockCall> calls;
  for (auto& [key, unlock] : unlocks_) {
    if (unlock.sent || unlock.refused || !ready(unlock.camera)) continue;
    const std::string unrest = Unrest();
    if (!unrest.empty()) {
      unlock.refused = RefuseUnlock("NOT_AT_REST", "Camera " + unlock.camera + " is unlocked only at rest: " + unrest);
      continue;
    }
    unlock.sent = true;
    calls.push_back({key, unlock.camera});
  }
  return calls;
}

std::vector<UnlockAnswer> CameraService::ExpiredUnlocks() {
  const std::lock_guard<std::mutex> lock(mutex_);
  const double now = clocks_.steady();
  std::vector<UnlockAnswer> answers;
  for (auto it = unlocks_.begin(); it != unlocks_.end();) {
    const WaitingUnlock& unlock = it->second;
    if (!unlock.refused && now < unlock.deadline) {
      ++it;
      continue;
    }
    const UnlockReply::Kind kind = unlock.sent ? UnlockReply::Kind::kTimeout : UnlockReply::Kind::kNoService;
    const RpcOutcome outcome = unlock.refused ? *unlock.refused : EndUnlock(unlock.camera, {kind, false, ""});
    answers.push_back({unlock.request_id, unlock.camera, outcome});
    it = unlocks_.erase(it);
  }
  return answers;
}

std::optional<UnlockAnswer> CameraService::AnswerUnlock(uint64_t key, const UnlockReply& reply) {
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto found = unlocks_.find(key);
  if (found == unlocks_.end()) return std::nullopt;
  UnlockAnswer answer{found->second.request_id, found->second.camera, EndUnlock(found->second.camera, reply)};
  unlocks_.erase(found);
  return answer;
}

RpcOutcome CameraService::EndUnlock(const std::string& id, const UnlockReply& reply) const {
  switch (reply.kind) {
    case UnlockReply::Kind::kNoService:
      return RefuseUnlock("UNSUPPORTED", "Camera " + id + " offers no unlock service");
    case UnlockReply::Kind::kTimeout:
      return RefuseUnlock("TIMEOUT", "The unlock service of camera " + id +
                                         " gave no answer; camera.list tells whether it worked");
    case UnlockReply::Kind::kAnswered: break;
  }
  const std::string message = FirstLine(reply.message, kMaxReasonBytes);
  if (reply.success) return Ok({{"unlocked", true}, {"reason", message}});
  if (message == kNotLockedAnswer) {
    return RefuseUnlock("NOT_LOCKED", "Camera " + id + " has no lock on the mower");
  }
  return RefuseUnlock("FAILED", "Camera " + id + " could not be unlocked: " + message, {{"detail", message}});
}

void CameraService::OnRobotState(const std::string& state, const std::string& sub_state) {
  const std::lock_guard<std::mutex> lock(mutex_);
  state_ = state;
  sub_state_ = sub_state;
  state_at_ = clocks_.steady();
}

void CameraService::OnBlade(bool running) {
  const std::lock_guard<std::mutex> lock(mutex_);
  blade_running_ = running;
  blade_at_ = clocks_.steady();
}

// At rest: IDLE without a sub state (no driving by hand, no calibration), docked or not, and the blade still; a
// kernel crash while mowing would leave the mower without control.
std::string CameraService::Unrest() const {
  const double now = clocks_.steady();
  if (state_at_ < 0 || now - state_at_ > kStateMaxAge) return "the state of the mower is not known";
  if (state_ != "IDLE" || !sub_state_.empty()) {
    return "the mower is in " + state_ + (sub_state_.empty() ? "" : " " + sub_state_);
  }
  if (blade_at_ < 0 || now - blade_at_ > kHardwareMaxAge) return "the blade is not known to stand";
  if (blade_running_) return "the blade runs";
  return "";
}

void CameraService::Tick() {
  const std::lock_guard<std::mutex> lock(mutex_);
  const double now = clocks_.steady();
  seats_.Expire(now);
  // A place of the talk whose sender did not come in time.
  const std::vector<Seat>& talk = talk_.seats();
  if (!talk.empty() && talk[0].connection.empty() && now > talk[0].expires) EndTalkLocked();
}

Effects CameraService::TakeEffects() {
  const std::lock_guard<std::mutex> lock(mutex_);
  Effects effects;
  std::swap(effects, effects_);
  return effects;
}

bool CameraService::HasCameras() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return !list_.Empty();
}

std::vector<CameraEntry> CameraService::Cameras() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return list_.Entries();
}

std::vector<std::string> CameraService::Processes() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return list_.Processes();
}

std::map<std::string, std::string> CameraService::WebrtcSources() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return list_.WebrtcSources();
}

std::vector<std::string> CameraService::MjpegCameras() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> cameras;
  for (const Seat& seat : seats_.seats()) {
    if (seat.protocol != kMjpeg || seat.connection.empty()) continue;
    if (std::find(cameras.begin(), cameras.end(), seat.view) == cameras.end()) cameras.push_back(seat.view);
  }
  return cameras;
}

bool CameraService::Watched() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return !seats_.seats().empty();
}

std::vector<std::string> CameraService::WebrtcSessions() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> sessions;
  for (const Seats* seats : {&seats_, &talk_}) {
    for (const Seat& seat : seats->seats()) {
      if (seat.protocol == kWebrtc && !seat.connection.empty() && seat.connection != kLocalSender) {
        sessions.push_back(seat.connection);
      }
    }
  }
  return sessions;
}

void CameraService::OnSessions(const std::vector<std::string>& alive) {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, int> missing;
  std::vector<std::string> over;
  for (const Seats* seats : {&seats_, &talk_}) {
    for (const Seat& seat : seats->seats()) {
      if (seat.protocol != kWebrtc || seat.connection.empty() || seat.connection == kLocalSender) continue;
      if (std::find(alive.begin(), alive.end(), seat.connection) != alive.end()) continue;
      const int count = missing_[seat.connection] + 1;
      if (count >= kMissingLimit) {
        over.push_back(seat.connection);
      } else {
        missing[seat.connection] = count;
      }
    }
  }
  missing_ = std::move(missing);
  for (const std::string& session : over) {
    if (!seats_.Release(kWebrtc, session)) EndTalkLocked(false);
  }
}

void CameraService::OnStreamServerGone() {
  const std::lock_guard<std::mutex> lock(mutex_);
  seats_.DropProtocol(kWebrtc);
  EndTalkLocked(false);
  missing_.clear();
}

HttpAnswer CameraService::OnViewer(const HttpRequest& request) {
  if (request.method != "GET") return {405, "only GET\n", ""};
  const size_t prefix = sizeof(kPathPrefix) - 1;
  const size_t suffix = sizeof(kPathSuffix) - 1;
  const std::string& path = request.path;
  if (path.size() <= prefix + suffix || path.compare(0, prefix, kPathPrefix) != 0 ||
      path.compare(path.size() - suffix, suffix, kPathSuffix) != 0) {
    return {404, "not found\n", ""};
  }
  const std::string view = path.substr(prefix, path.size() - prefix - suffix);
  const std::lock_guard<std::mutex> lock(mutex_);
  // A place is lost when its camera can no longer stream, so a token that connects has a camera that can.
  if (!seats_.Connect(QueryValue(request.query, "t"), view, kMjpeg, std::to_string(request.connection),
                      clocks_.steady())) {
    return {401, "no place for this token\n", ""};
  }
  return {200, "", view};
}

void CameraService::OnViewerGone(uint64_t connection) {
  const std::lock_guard<std::mutex> lock(mutex_);
  seats_.Release(kMjpeg, std::to_string(connection));
}

HttpAnswer CameraService::OnAuth(const HttpRequest& request) {
  if (request.method != "POST" || request.path != "/auth") return {404, "not found\n", ""};
  const Json asked = Json::parse(request.body, nullptr, false);
  if (!asked.is_object()) return {400, "bad request\n", ""};
  const std::string action = Text(asked, "action");
  bool allowed = false;
  if (action == "api") {
    // Both are compared whatever the first one gives.
    const bool user_fits = SameText(Text(asked, "user"), api_user_);
    const bool password_fits = SameText(Text(asked, "password"), api_password_);
    allowed = user_fits && password_fits && !api_password_.empty();
  } else if (!config_.talk_path.empty() && Text(asked, "path") == config_.talk_path) {
    return TalkAuth(action, asked);
  } else if (action == "read" && Text(asked, "protocol") == kWebrtc) {
    const std::string view = Text(asked, "path");
    const std::string given = QueryValue(Text(asked, "query"), "t");
    const std::string session = Text(asked, "id");
    const std::lock_guard<std::mutex> lock(mutex_);
    // Without a session the client only asks how to connect; the session that follows takes the place.
    allowed = session.empty() ? seats_.Waiting(given, view, kWebrtc, clocks_.steady())
                              : seats_.Connect(given, view, kWebrtc, session, clocks_.steady());
  }
  return {allowed ? 200 : 401, "", ""};
}

HttpAnswer CameraService::TalkAuth(const std::string& action, const Json& asked) {
  const std::lock_guard<std::mutex> lock(mutex_);
  bool allowed = false;
  if (action == "publish") {
    // WebRTC from the app; RTSP only from this host, where the tests send.
    const std::string given = QueryValue(Text(asked, "query"), "t");
    const std::string session = Text(asked, "id");
    const auto sending = [this] { return !talk_.seats().empty() && !talk_.seats()[0].connection.empty(); };
    const bool before = sending();
    if (Text(asked, "protocol") == kWebrtc) {
      allowed = session.empty() ? talk_.Waiting(given, config_.talk_path, kWebrtc, clocks_.steady())
                                : talk_.Connect(given, config_.talk_path, kWebrtc, session, clocks_.steady());
    } else if (Text(asked, "protocol") == "rtsp" && Text(asked, "ip") == "127.0.0.1") {
      allowed = talk_.Connect(given, config_.talk_path, kWebrtc, kLocalSender, clocks_.steady());
    }
    if (!before && sending()) effects_.talk.push_back({talk_number_, "sending"});
  } else if (action == "read" && Text(asked, "protocol") == "rtsp" && Text(asked, "ip") == "127.0.0.1") {
    const bool user_fits = SameText(Text(asked, "user"), kTalkReader);
    const bool key_fits = SameText(Text(asked, "password"), talk_key_);
    allowed = user_fits && key_fits && !talk_key_.empty();
  }
  return {allowed ? 200 : 401, "", ""};
}

}  // namespace mowbite_camera
