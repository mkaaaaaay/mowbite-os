#include "mowbite_obstacles/obstacle_service.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <optional>
#include <utility>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/json_rpc.h"
#include "mowbite_hold/file_io.h"
#include "mowbite_map/sha256.h"
#include "mowbite_ntrip/ntrip_protocol.h"

namespace mowbite_obstacles {

namespace {

constexpr char kListFile[] = "list.json";
constexpr size_t kMaxListBytes = 4u << 20;
constexpr double kSameStamp = 1e-6;

RpcOutcome Refused(std::string message) {
  return mowbite_bridge::InvalidParams(std::move(message));
}

// A whole number of params, or the fallback without one; false for another type.
bool Whole(const Json& params, const char* name, int64_t fallback, int64_t* value) {
  const auto it = params.find(name);
  if (it == params.end() || it->is_null()) {
    *value = fallback;
    return true;
  }
  if (!it->is_number_integer()) return false;
  *value = it->get<int64_t>();
  return true;
}

}  // namespace

RpcOutcome PhotoPiece(const std::string& path, const std::string& sha256, const Json& params) {
  int64_t offset = 0, size = mowbite_api::kObstacleImageBytes;
  if (!Whole(params, "offset", 0, &offset) || offset < 0) return Refused("offset is a whole number from 0");
  if (!Whole(params, "size", mowbite_api::kObstacleImageBytes, &size) || size < 1 ||
      size > mowbite_api::kObstacleImageBytes) {
    return Refused("size is 1 to " + std::to_string(mowbite_api::kObstacleImageBytes));
  }
  std::string bytes, error;
  if (mowbite_hold::ReadSmallFile(path, kMaxImageBytes, &bytes, &error) != mowbite_hold::FileRead::kText) {
    return mowbite_bridge::Error(mowbite_bridge::kInternalError, "The image cannot be read");
  }
  if (offset > static_cast<int64_t>(bytes.size())) return Refused("offset is past the end of the image");
  const std::string piece = bytes.substr(static_cast<size_t>(offset), static_cast<size_t>(size));
  return mowbite_bridge::Ok({{"size", bytes.size()},
                             {"offset", offset},
                             {"data", mowbite_ntrip::Base64(piece)},
                             {"sha256", sha256},
                             {"type", "image/jpeg"}});
}

ObstacleService::ObstacleService(ServiceConfig config, std::function<void(const std::string&)> warn, Disk disk)
    : config_(std::move(config)), warn_(std::move(warn)), disk_(std::move(disk)), list_(config_.limits) {}

bool ObstacleService::DiskWork(const std::string& path, const std::string& bytes, std::string* error) {
  return bytes.empty() ? mowbite_hold::RemoveFileSynced(path, error)
                       : mowbite_hold::WriteFileSafely(path, bytes, error);
}

std::string ObstacleService::PathOf(const std::string& name) const {
  return (std::filesystem::path(config_.dir) / name).string();
}

void ObstacleService::ToDisk(const std::string& path, std::string bytes) {
  if (disk_) {
    disk_(path, std::move(bytes));
    return;
  }
  std::string error;
  const bool ok = DiskWork(path, bytes, &error);
  OnDisk(path, ok, error);
}

void ObstacleService::OnDisk(const std::string& path, bool ok, const std::string& error) {
  const std::string name = std::filesystem::path(path).filename().string();
  const auto photo = writing_.find(path);
  if (photo == writing_.end()) {
    if (ok) return;
    warn_(name == kListFile ? "Cannot keep the list of obstacles: " + error
                            : "Cannot remove the photo " + name + ": " + error);
    return;
  }
  const auto [entry, written] = std::move(photo->second);
  writing_.erase(photo);
  if (!ok) {
    warn_("Cannot keep the photo of obstacle " + std::to_string(entry) + ": " + error);
    return;
  }
  // Its entry went meanwhile.
  if (!list_.Get(entry)) {
    ToDisk(path, "");
    return;
  }
  list_.SetPhoto(entry, written);
  dirty_ = true;
  RemovePhotos(list_.Prune(0.0));
  const auto waiting = std::find_if(pending_.begin(), pending_.end(), [entry = entry](const Pending& p) {
    return p.entry == entry;
  });
  if (waiting != pending_.end()) {
    pending_.erase(waiting);
    Seen(entry);
  }
}

const std::vector<std::string>& ObstacleService::Methods() {
  static const std::vector<std::string> methods = {"vision.obstacles.list", "vision.obstacles.image",
                                                   "vision.obstacles.clear", "vision.obstacles.label"};
  return methods;
}

void ObstacleService::Load(double now) {
  if (config_.dir.empty()) return;
  namespace fs = std::filesystem;
  std::string text, error;
  const auto read = mowbite_hold::ReadSmallFile((fs::path(config_.dir) / kListFile).string(), kMaxListBytes, &text,
                                                &error);
  if (read == mowbite_hold::FileRead::kText && !list_.Load(text)) warn_("The list of obstacles is not valid, a new one");
  if (read == mowbite_hold::FileRead::kFailed || read == mowbite_hold::FileRead::kTooLarge) {
    warn_("The list of obstacles cannot be read: " + (error.empty() ? std::string("too large") : error));
  }
  // Photos the list does not name go, and entries lose photos that are gone.
  std::error_code code;
  for (const auto& file : fs::directory_iterator(config_.dir, code)) {
    const std::string name = file.path().filename().string();
    if (name == kListFile || list_.ByPhoto(name) != 0) continue;
    if (!mowbite_hold::RemoveFileSynced(file.path().string(), &error)) warn_("Cannot remove " + name + ": " + error);
  }
  std::vector<uint32_t> lost;
  for (const auto& [id, entry] : list_.entries()) {
    if (entry.photo && !fs::exists(fs::path(config_.dir) / entry.photo->name, code)) lost.push_back(id);
  }
  for (const uint32_t id : lost) list_.DropPhoto(id);
  if (!lost.empty()) dirty_ = true;
  RemovePhotos(list_.Prune(now));
  pruned_at_ = now;
  Flush();
}

void ObstacleService::SetMode(int mode) {
  setting_ = mode;
  if (!PhotosWanted()) images_.clear();
}

void ObstacleService::SetSensitivities(const std::vector<std::string>& offered) {
  sensitivities_.clear();
  for (const std::string& level : mowbite_api::ObstacleSensitivities()) {
    if (std::find(offered.begin(), offered.end(), level) != offered.end()) sensitivities_.push_back(level);
  }
}

void ObstacleService::SetModeMax(int mode_max) {
  mode_max_ = mode_max;
  if (!PhotosWanted()) images_.clear();
}

bool ObstacleService::Circled(uint32_t entry) const {
  return std::any_of(circles_.begin(), circles_.end(), [entry](const auto& circle) { return circle.second == entry; });
}

void ObstacleService::OnAction(uint32_t track, const std::string& action, double keep_out_r, double left_out,
                               const std::string& area_id, const std::string& area_name) {
  const auto circle = circles_.find(track);
  if (action == "avoided" && !(keep_out_r > 0.0)) {
    if (circle == circles_.end()) return;
    const uint32_t id = circle->second;
    circles_.erase(circle);
    // Made anew around it under another track: that one stays.
    if (Circled(id)) return;
    list_.SetCircle(id, std::nullopt, std::nullopt);
    dirty_ = true;
    return;
  }
  const Entry* entry = list_.Get(list_.EntryOf(track));
  if (mode() == Mode::kOff || !entry) return;
  if (action == "avoided") {
    // Told once: a circle made anew as the mower gets nearer changes the entry alone.
    const bool told = Circled(entry->id);
    circles_[track] = entry->id;
    list_.SetCircle(entry->id, keep_out_r, left_out);
    if (!told) {
      events_.push_back({"OBSTACLE_AVOIDED",
                         {{"obstacle_id", entry->id}, {"area_id", area_id}, {"area_name", area_name}, {"x", entry->x},
                          {"y", entry->y}, {"keep_out_r", std::round(keep_out_r * 1000.0) / 1000.0},
                          {"left_out", std::round(left_out * 100.0) / 100.0}}});
    }
    dirty_ = true;
  }
  // An entry keeps the most the mower did about it.
  if (mowbite_api::ObstacleActionRank(action) <= mowbite_api::ObstacleActionRank(entry->action)) return;
  list_.SetAction(entry->id, action);
  dirty_ = true;
}

void ObstacleService::SetPhotos(bool on) {
  photos_ = on;
  if (!PhotosWanted()) images_.clear();
}

void ObstacleService::SetSight(bool ok, const std::string& reason, const std::string& source, double now) {
  const Sight sight{ok, ok ? "" : reason, ok ? "" : source};
  if (sight == sight_) return;
  sight_ = sight;
  sight_since_ = now;
}

std::string ObstacleService::SightText() const {
  if (mode() == Mode::kOff) return "off";
  return sight_.ok ? "ok" : sight_.reason;
}

void ObstacleService::OnRobotState(const std::string& state, const std::string& job_id) {
  const bool start = robot_state_ == "IDLE" && (state == "UNDOCKING" || state == "MOWING" || state == "PAUSED");
  list_.SetJob(job_id);
  robot_state_ = state;
  if (state == "IDLE") started_blind_.reset();
  if (start && !sight_.ok && mode() != Mode::kOff) started_blind_ = now_;
}

void ObstacleService::OnFrame(const Tracker& tracker, const FrameResult& frame, double now) {
  now_ = now;
  if (mode() == Mode::kOff) return;
  bool added = false;
  for (const uint32_t id : frame.confirmed) {
    const Track* track = tracker.TrackOf(id);
    if (!track) continue;
    const ObstacleList::Seen seen = list_.OnConfirmed(*track);
    dirty_ = true;
    if (!seen.added) continue;
    added = true;
    // Known by its shape alone: in the list only, an event for every tuft of grass would bury the others.
    if (track->kind == Kind::kUnknown) continue;
    if (PhotosWanted() && !config_.dir.empty()) {
      pending_.push_back({seen.id, now + config_.photo_wait});
    } else {
      Seen(seen.id);
    }
  }
  // An entry only following its track is written less often than a new one.
  for (const auto& [id, track] : tracker.tracks()) {
    if (track.confirmed && list_.Follow(track)) touched_ = true;
  }
  TryPhotos(tracker);
  if (added) RemovePhotos(list_.Prune(0.0));
}

void ObstacleService::OnSensorFrame(const Frame& frame) {
  // A kind the tracker does not know already counts as a person (ToFrame).
  const auto person = [](Kind kind) { return kind == Kind::kPerson; };
  bool seen = frame.person;
  for (const Find& find : frame.finds) seen = seen || person(find.kind);
  for (const Bearing& bearing : frame.unplaced) seen = seen || person(bearing.kind);
  std::deque<Look>& looks = looks_[frame.source];
  looks.push_back({frame.stamp, frame.sight, seen});
  // Kept as long as an image may wait for them: a few images a second apart.
  const double keep = 2.0 * kPeopleWindow + static_cast<double>(config_.images);
  while (!looks.empty() && looks.front().stamp < frame.stamp - keep) looks.pop_front();
  for (auto it = images_.begin(); it != images_.end();) {
    const std::optional<bool> free = FreeOfPeople(it->source, it->stamp);
    it = free && !*free ? images_.erase(it) : std::next(it);
  }
}

std::optional<bool> ObstacleService::FreeOfPeople(const std::string& source, double stamp) const {
  if (photos_people_) return true;
  const auto looks = looks_.find(source);
  if (looks == looks_.end()) return std::nullopt;
  bool after = false;
  for (const Look& look : looks->second) {
    if (std::abs(look.stamp - stamp) <= kPeopleWindow + kSameStamp && (look.person || !look.sight)) return false;
    after = after || look.stamp >= stamp + kPeopleWindow - kSameStamp;
  }
  return after ? std::optional<bool>(true) : std::nullopt;
}

void ObstacleService::OnEnded(const std::vector<uint32_t>& tracks) {
  for (const uint32_t id : tracks) list_.ForgetTrack(id);
}

void ObstacleService::OnInWay(uint32_t track) {
  if (robot_state_ == "MOWING") OnAction(track, "would_stop");
}

void ObstacleService::OnImage(const Tracker& tracker, Image image) {
  if (!PhotosWanted() || config_.dir.empty() || image.jpeg.empty() || image.jpeg.size() > kMaxImageBytes) return;
  if (FreeOfPeople(image.source, image.stamp) == false) return;
  images_.push_back(std::move(image));
  while (images_.size() > config_.images) images_.pop_front();
  TryPhotos(tracker);
}

void ObstacleService::TryPhotos(const Tracker& tracker) {
  if (images_.empty()) return;
  for (const auto& [id, track] : tracker.tracks()) {
    const uint32_t entry_id = list_.EntryOf(id);
    const Entry* entry = list_.Get(entry_id);
    if (!entry || entry->photo || writing_.count(PathOf(PhotoName(entry_id)))) continue;
    for (auto shot = track.shots.rbegin(); shot != track.shots.rend(); ++shot) {
      const auto image = std::find_if(images_.begin(), images_.end(), [this, &shot](const Image& i) {
        return i.source == shot->source && std::abs(i.stamp - shot->stamp) <= kSameStamp &&
               FreeOfPeople(i.source, i.stamp) == true;
      });
      if (image == images_.end()) continue;
      SavePhoto(entry_id, *image, *shot);
      break;
    }
  }
}

void ObstacleService::SavePhoto(uint32_t entry, const Image& image, const Shot& shot) {
  Photo photo;
  photo.name = PhotoName(entry);
  photo.sha256 = mowbite_map::Sha256Hex(image.jpeg);
  photo.bytes = static_cast<int64_t>(image.jpeg.size());
  photo.width = image.width;
  photo.height = image.height;
  photo.box_x = shot.box_x;
  photo.box_y = shot.box_y;
  photo.box_w = shot.box_w;
  photo.box_h = shot.box_h;
  if (photo.sha256.empty()) {
    warn_("Cannot keep the photo of obstacle " + std::to_string(entry) + ": no checksum");
    return;
  }
  // A disk that does not keep up holds no more photos in memory than there are images.
  if (writing_.size() >= config_.images) return;
  const std::string path = PathOf(photo.name);
  writing_[path] = {entry, std::move(photo)};
  ToDisk(path, image.jpeg);
}

void ObstacleService::Seen(uint32_t id) {
  const Entry* entry = list_.Get(id);
  if (!entry) return;
  // The fields of its entry in the list, the id as obstacle_id and only whether there is a photo.
  const Json listed = ObstacleList::EntryJson(*entry);
  Json details = {{"obstacle_id", entry->id}};
  for (const char* key : {"kind", "class", "confidence", "x", "y", "r", "camera_id", "action"}) {
    details[key] = listed[key];
  }
  details["image"] = entry->photo.has_value();
  events_.push_back({"OBSTACLE_SEEN", std::move(details)});
}

void ObstacleService::RemovePhotos(const std::vector<std::string>& names) {
  if (!names.empty()) dirty_ = true;
  if (config_.dir.empty()) return;
  for (const std::string& name : names) ToDisk(PathOf(name), "");
}

void ObstacleService::Tick(double now) {
  now_ = now;
  for (auto it = pending_.begin(); it != pending_.end();) {
    if (now < it->until) {
      ++it;
      continue;
    }
    const uint32_t entry = it->entry;
    it = pending_.erase(it);
    Seen(entry);
  }
  // Resting is no loss of sight: what was told before stays.
  const bool rests = sight_.reason == "STANDBY";
  if (!(sight_ == told_) && !rests && now - sight_since_ >= config_.sight_settle) {
    told_ = sight_;
    if (mode() != Mode::kOff) {
      Json details = {{"ok", sight_.ok}};
      if (!sight_.ok) {
        details["reason"] = sight_.reason;
        details["source"] = sight_.source;
      }
      events_.push_back({"OBSTACLE_SIGHT", details});
    }
  }
  // On the station the heading may come only with the start: what sees within sight_settle is no start without sight.
  if (started_blind_ && (sight_.ok || now - *started_blind_ >= config_.sight_settle)) {
    started_blind_.reset();
    if (!sight_.ok && mode() != Mode::kOff) {
      events_.push_back({"OBSTACLE_SIGHT",
                         {{"ok", false}, {"reason", sight_.reason}, {"source", sight_.source}, {"at_start", true}}});
    }
  }
  if (now - pruned_at_ >= config_.prune_gap) {
    pruned_at_ = now;
    RemovePhotos(list_.Prune(now));
  }
  const double since = now - saved_at_;
  if ((dirty_ && since >= config_.save_gap) || (touched_ && since >= config_.touch_gap)) {
    saved_at_ = now;
    Flush();
  }
}

void ObstacleService::Flush() {
  if (!dirty_ && !touched_) return;
  dirty_ = false;
  touched_ = false;
  if (config_.dir.empty()) return;
  ToDisk(PathOf(kListFile), list_.Text());
}

RpcOutcome ObstacleService::Call(const std::string& method, const Json& params) {
  if (!params.is_object()) return Refused("The parameters are no object");
  if (method == "vision.obstacles.list") return List(params);
  if (method == "vision.obstacles.image") return Piece(params);
  if (method == "vision.obstacles.clear") return Clear(params);
  if (method == "vision.obstacles.label") return SetLabel(params);
  return mowbite_bridge::Error(mowbite_bridge::kMethodNotFound, "No method " + method);
}

RpcOutcome ObstacleService::List(const Json& params) const {
  double since = 0.0;
  const auto it = params.find("since");
  if (it != params.end() && !it->is_null()) {
    if (!it->is_number()) return Refused("since is a number");
    since = it->get<double>();
  }
  const ListLimits& limits = list_.limits();
  const int mode_max = mowbite_api::EffectiveObstacleMode(mowbite_api::kObstacleModeBuilt, mode_max_);
  Json result = {{"mode", mowbite_api::ObstacleModes().at(static_cast<size_t>(mode()))},
                 {"mode_max", mowbite_api::ObstacleModes().at(static_cast<size_t>(mode_max))},
                 {"sensitivity", mowbite_api::EffectiveObstacleSensitivity(sensitivity_, sensitivities_)},
                 {"sensitivities", sensitivities_},
                 {"photos", photos_},
                 {"sight", {{"ok", sight_.ok}, {"reason", sight_.ok ? Json() : Json(sight_.reason)}}},
                 {"limit", {{"entries", limits.entries}, {"bytes", limits.bytes}, {"days", limits.days}}},
                 {"obstacles", list_.ToJson(since)}};
  return mowbite_bridge::Ok(std::move(result));
}

RpcOutcome ObstacleService::Piece(const Json& params) const {
  const auto name = params.find("name");
  if (name == params.end() || !name->is_string()) return Refused("name is the name of an image of the list");
  const uint32_t entry_id = list_.ByPhoto(name->get<std::string>());
  if (entry_id == 0 || config_.dir.empty()) return Refused("No image " + name->get<std::string>());
  const Photo& photo = *list_.Get(entry_id)->photo;
  return PhotoPiece(PathOf(photo.name), photo.sha256, params);
}

RpcOutcome ObstacleService::Clear(const Json& params) {
  uint32_t id = 0;
  const auto it = params.find("id");
  if (it != params.end() && !it->is_null()) {
    if (!it->is_number_integer()) return Refused("id is the id of an obstacle of the list");
    const int64_t value = it->get<int64_t>();
    if (value <= 0 || value > UINT32_MAX || !list_.Get(static_cast<uint32_t>(value))) {
      return Refused("No obstacle " + std::to_string(value));
    }
    id = static_cast<uint32_t>(value);
  }
  const size_t before = list_.size();
  RemovePhotos(list_.Remove(id));
  pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
                                [this](const Pending& p) { return list_.Get(p.entry) == nullptr; }),
                 pending_.end());
  dirty_ = true;
  Flush();
  events_.push_back({"OBSTACLES_CLEARED", {{"obstacle_id", id == 0 ? Json() : Json(id)}}});
  return mowbite_bridge::Ok({{"removed", before - list_.size()}});
}

RpcOutcome ObstacleService::SetLabel(const Json& params) {
  const auto id = params.find("id");
  if (id == params.end() || !id->is_number_integer() || id->get<int64_t>() <= 0 || id->get<int64_t>() > UINT32_MAX ||
      !list_.Get(static_cast<uint32_t>(id->get<int64_t>()))) {
    return Refused("id is the id of an obstacle of the list");
  }
  const auto text = [&params](const char* key, std::string* out) {
    const auto it = params.find(key);
    if (it == params.end() || it->is_null()) return true;
    if (!it->is_string()) return false;
    *out = it->get<std::string>();
    return true;
  };
  Label label;
  if (!text("verdict", &label.verdict) || !text("class", &label.class_name) || !text("other", &label.other)) {
    return Refused("verdict, class and other are texts");
  }
  const auto& classes = mowbite_api::ObstacleLabelClasses();
  const uint32_t entry = static_cast<uint32_t>(id->get<int64_t>());
  if (label.verdict == "none") {
    list_.SetLabel(entry, std::nullopt);
  } else {
    if (label.verdict != "right" && label.verdict != "wrong") return Refused("verdict is right, wrong or none");
    if (!label.class_name.empty() && std::find(classes.begin(), classes.end(), label.class_name) == classes.end()) {
      return Refused("No class " + label.class_name);
    }
    if (label.verdict == "wrong" && label.class_name.empty()) return Refused("wrong needs the class it really is");
    const bool other = label.class_name == "other";
    // Characters, not bytes: every byte that does not continue a UTF-8 sequence.
    const auto length = static_cast<size_t>(std::count_if(label.other.begin(), label.other.end(), [](char c) {
      return (static_cast<unsigned char>(c) & 0xC0) != 0x80;
    }));
    if (other != !label.other.empty() || length > static_cast<size_t>(mowbite_api::kObstacleLabelText)) {
      return Refused("other needs a text of 1 to " + std::to_string(mowbite_api::kObstacleLabelText) +
                     " characters, and only with class other");
    }
    label.t = now_;
    list_.SetLabel(entry, label);
  }
  dirty_ = true;
  Flush();
  return mowbite_bridge::Ok({{"label", ObstacleList::LabelJson(list_.Get(entry)->label)}});
}

std::vector<std::pair<std::string, Json>> ObstacleService::TakeEvents() {
  // Rated as the catalog rates the reason; without one a notice.
  for (auto& [type, details] : events_) {
    const auto reason = details.find("reason");
    const mowbite_api::Rating rating = reason != details.end() && reason->is_string()
                                           ? mowbite_api::RateReason(type, reason->get<std::string>(), details)
                                           : mowbite_api::Rating{"info", "auto"};
    details["severity"] = rating.severity;
    details["resume"] = rating.resume;
  }
  return std::exchange(events_, {});
}

}  // namespace mowbite_obstacles
