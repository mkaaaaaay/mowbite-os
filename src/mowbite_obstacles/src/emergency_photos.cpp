#include "mowbite_obstacles/emergency_photos.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <utility>

#include "mowbite_bridge/json_rpc.h"
#include "mowbite_hold/file_io.h"
#include "mowbite_map/sha256.h"
#include "mowbite_obstacles/obstacle_service.h"

namespace mowbite_obstacles {

namespace {

constexpr char kListFile[] = "list.json";
constexpr size_t kMaxListBytes = 1u << 20;
constexpr char kMethod[] = "emergency.image";
constexpr char kRefused[] = "EMERGENCY_IMAGE_REFUSED";
// Backing up faster than this asks the camera behind (m/s).
constexpr double kBacking = 0.05;
// speeds kept (s).
constexpr double kSpeedSpan = 3.0;
// CameraShot.srv: a frame at most MAX_AGE_S before `before`; a little more for rounding of the stamps.
constexpr double kShotAge = 1.0;
constexpr double kStampSlack = 1e-3;
constexpr double kDay = 86400.0;
// No time of an event lies beyond this (unix s, the year 5138); the question carries it in ns.
constexpr double kLatest = 1e11;

// An id of an event or a camera: 1 to 64 of letters, digits, '_' and '-'.
bool PlainId(const std::string& id) {
  return !id.empty() && id.size() <= 64 && std::all_of(id.begin(), id.end(), [](char c) {
    return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '-';
  });
}

std::string NameOf(const std::string& emergency_id) {
  return emergency_id + ".jpg";
}

}  // namespace

EmergencyPhotos::EmergencyPhotos(EmergencyConfig config, std::function<void(const std::string&)> warn, Disk disk,
                                 PeopleCheck people)
    : config_(std::move(config)), warn_(std::move(warn)), disk_(std::move(disk)), people_(std::move(people)) {}

const std::vector<std::string>& EmergencyPhotos::Methods() {
  static const std::vector<std::string> methods = {kMethod};
  return methods;
}

bool EmergencyPhotos::DiskWork(const std::string& path, const std::string& bytes, std::string* error) {
  return bytes.empty() ? mowbite_hold::RemoveFileSynced(path, error)
                       : mowbite_hold::WriteFileOwnerOnly(path, bytes, error);
}

std::string EmergencyPhotos::PathOf(const std::string& name) const {
  return (std::filesystem::path(config_.dir) / name).string();
}

void EmergencyPhotos::ToDisk(const std::string& path, std::string bytes) {
  if (disk_) {
    disk_(path, std::move(bytes));
    return;
  }
  std::string error;
  const bool ok = DiskWork(path, bytes, &error);
  OnDisk(path, ok, error);
}

void EmergencyPhotos::Load(double now) {
  if (config_.dir.empty()) return;
  namespace fs = std::filesystem;
  std::string text, error;
  const auto read = mowbite_hold::ReadSmallFile(PathOf(kListFile), kMaxListBytes, &text, &error);
  if (read == mowbite_hold::FileRead::kFailed || read == mowbite_hold::FileRead::kTooLarge) {
    warn_("The list of emergency photos cannot be read: " + (error.empty() ? std::string("too large") : error));
  }
  const Json list = read == mowbite_hold::FileRead::kText ? Json::parse(text, nullptr, false) : Json::object();
  if (list.is_object() && list.contains("photos") && list["photos"].is_array()) {
    for (const Json& item : list["photos"]) {
      try {
        EmergencyPhoto photo;
        photo.emergency_id = item.at("emergency_id").get<std::string>();
        photo.camera_id = item.at("camera_id").get<std::string>();
        photo.name = item.at("name").get<std::string>();
        photo.sha256 = item.at("sha256").get<std::string>();
        photo.bytes = item.at("bytes").get<int64_t>();
        photo.width = item.at("width").get<int>();
        photo.height = item.at("height").get<int>();
        photo.t = item.at("t").get<double>();
        if (!PlainId(photo.emergency_id) || !PlainId(photo.camera_id) || photo.name != NameOf(photo.emergency_id) ||
            !mowbite_map::IsSha256Hex(photo.sha256) || photo.bytes <= 0 || !std::isfinite(photo.t) ||
            Known(photo.emergency_id)) {
          dirty_ = true;
          continue;
        }
        photos_.push_back(std::move(photo));
      } catch (const Json::exception&) {
        dirty_ = true;
      }
    }
  } else if (read == mowbite_hold::FileRead::kText) {
    warn_("The list of emergency photos is not valid, a new one");
  }
  // Files the list does not name go, and photos whose file is gone leave the list.
  std::error_code code;
  for (const auto& file : fs::directory_iterator(config_.dir, code)) {
    const std::string name = file.path().filename().string();
    const bool listed = std::any_of(photos_.begin(), photos_.end(), [&name](const EmergencyPhoto& p) {
      return p.name == name;
    });
    if (name == kListFile || listed) continue;
    if (!mowbite_hold::RemoveFileSynced(file.path().string(), &error)) warn_("Cannot remove " + name + ": " + error);
  }
  const size_t before = photos_.size();
  photos_.erase(std::remove_if(photos_.begin(), photos_.end(),
                               [this, &code](const EmergencyPhoto& p) { return !fs::exists(PathOf(p.name), code); }),
                photos_.end());
  if (photos_.size() != before) dirty_ = true;
  std::stable_sort(photos_.begin(), photos_.end(),
                   [](const EmergencyPhoto& a, const EmergencyPhoto& b) { return a.t < b.t; });
  Prune(now);
  pruned_at_ = now;
  Flush();
}

void EmergencyPhotos::SetEnabled(bool on) {
  const std::optional<bool> was = enabled_;
  enabled_ = on;
  if (on || was == false) return;
  asked_.clear();
  held_.clear();
  RemoveAll();
}

void EmergencyPhotos::RemoveAll() {
  if (config_.dir.empty()) return;
  for (const EmergencyPhoto& photo : photos_) ToDisk(PathOf(photo.name), "");
  photos_.clear();
  dirty_ = false;
  ToDisk(PathOf(kListFile), "");
}

void EmergencyPhotos::OnSpeed(double stamp, double speed) {
  if (!std::isfinite(stamp) || !std::isfinite(speed)) return;
  speeds_.emplace_back(stamp, speed);
  while (!speeds_.empty() && speeds_.front().first < stamp - kSpeedSpan) speeds_.pop_front();
}

bool EmergencyPhotos::Known(const std::string& emergency_id) const {
  const auto same = [&emergency_id](const auto& item) { return item.emergency_id == emergency_id; };
  return std::any_of(photos_.begin(), photos_.end(), same) ||
         std::any_of(asked_.begin(), asked_.end(), [&](const Asked& a) { return same(a.ask); }) ||
         std::any_of(held_.begin(), held_.end(), same) ||
         std::any_of(writing_.begin(), writing_.end(), [&](const auto& w) { return same(w.second); });
}

std::optional<ShotAsk> EmergencyPhotos::OnEvent(const Json& event, double now) {
  if (!Wanted() || !event.is_object()) return std::nullopt;
  const auto type = event.find("type");
  if (type == event.end() || !type->is_string() || type->get<std::string>() != "EMERGENCY") return std::nullopt;
  const auto emergency = event.find("emergency");
  const auto id = event.find("id");
  const auto t = event.find("t");
  if (emergency == event.end() || !emergency->is_boolean() || !emergency->get<bool>() || id == event.end() ||
      !id->is_string() || t == event.end() || !t->is_number()) {
    return std::nullopt;
  }
  const std::string emergency_id = id->get<std::string>();
  const double before = t->get<double>();
  if (!PlainId(emergency_id) || !(before > 0.0 && before < kLatest) || Known(emergency_id)) return std::nullopt;
  // The way the mower moved at the start: the last speed at or before it.
  double speed = 0.0;
  for (const auto& [stamp, value] : speeds_) {
    if (stamp <= before) speed = value;
  }
  ShotAsk ask{++serial_, emergency_id, before, speed < -kBacking ? "behind" : "ahead"};
  asked_.push_back({ask, now + config_.answer_wait});
  while (asked_.size() > config_.held) asked_.pop_front();
  return ask;
}

std::optional<ShotAsk> EmergencyPhotos::OnAnswer(uint64_t serial, const ShotAnswer& answer, double now) {
  const auto it =
      std::find_if(asked_.begin(), asked_.end(), [serial](const Asked& a) { return a.ask.serial == serial; });
  // Late, or given way to newer questions.
  if (it == asked_.end()) return std::nullopt;
  const ShotAsk ask = it->ask;
  asked_.erase(it);
  if (!Wanted()) return std::nullopt;
  if (!answer.ok) {
    if (ask.direction == "behind" && answer.reason == "OFF") {
      ShotAsk ahead{++serial_, ask.emergency_id, ask.before, "ahead"};
      asked_.push_back({ahead, now + config_.answer_wait});
      while (asked_.size() > config_.held) asked_.pop_front();
      return ahead;
    }
    warn_("No photo of the emergency " + ask.emergency_id + ": " + answer.reason);
    return std::nullopt;
  }
  const bool jpeg = answer.jpeg.size() >= 2 && static_cast<unsigned char>(answer.jpeg[0]) == 0xFF &&
                    static_cast<unsigned char>(answer.jpeg[1]) == 0xD8 && answer.jpeg.size() <= kMaxImageBytes;
  const bool in_time = std::isfinite(answer.stamp) && answer.stamp <= ask.before + kStampSlack &&
                       answer.stamp >= ask.before - kShotAge - kStampSlack;
  if (!jpeg || !in_time || !PlainId(answer.source) || answer.width <= 0 || answer.height <= 0) {
    warn_("The photo of the emergency " + ask.emergency_id + " from " + answer.source + " is not usable");
    return std::nullopt;
  }
  held_.push_back({ask.emergency_id, answer, now + config_.people_wait});
  while (held_.size() > config_.held) held_.pop_front();
  TryHeld(now);
  return std::nullopt;
}

void EmergencyPhotos::TryHeld(double now) {
  for (auto it = held_.begin(); it != held_.end();) {
    const std::optional<bool> free = people_ ? people_(it->image.source, it->image.stamp) : std::nullopt;
    if (free == true) Save(*it);
    it = free.has_value() || now >= it->until ? held_.erase(it) : std::next(it);
  }
}

void EmergencyPhotos::Save(const Held& held) {
  EmergencyPhoto photo;
  photo.emergency_id = held.emergency_id;
  photo.camera_id = held.image.source;
  photo.name = NameOf(held.emergency_id);
  photo.sha256 = mowbite_map::Sha256Hex(held.image.jpeg);
  photo.bytes = static_cast<int64_t>(held.image.jpeg.size());
  photo.width = held.image.width;
  photo.height = held.image.height;
  photo.t = held.image.stamp;
  if (photo.sha256.empty()) {
    warn_("Cannot keep the photo of the emergency " + held.emergency_id + ": no checksum");
    return;
  }
  const std::string path = PathOf(photo.name);
  writing_[path] = std::move(photo);
  ToDisk(path, held.image.jpeg);
}

bool EmergencyPhotos::OnDisk(const std::string& path, bool ok, const std::string& error) {
  const auto photo = writing_.find(path);
  if (photo == writing_.end()) {
    if (config_.dir.empty() || std::filesystem::path(path).parent_path() != std::filesystem::path(config_.dir)) {
      return false;
    }
    if (!ok) warn_("Cannot keep the list of emergency photos or remove a photo: " + error);
    return true;
  }
  EmergencyPhoto written = std::move(photo->second);
  writing_.erase(photo);
  if (!ok) {
    warn_("Cannot keep the photo of the emergency " + written.emergency_id + ": " + error);
    return true;
  }
  // Switched off meanwhile.
  if (!Wanted()) {
    ToDisk(path, "");
    return true;
  }
  Json image = {{"name", written.name}, {"sha256", written.sha256}, {"bytes", written.bytes}, {"type", "image/jpeg"}};
  events_.push_back({"EMERGENCY_PHOTO",
                     {{"emergency_id", written.emergency_id}, {"camera_id", written.camera_id}, {"image", image}}});
  const auto at = std::upper_bound(photos_.begin(), photos_.end(), written.t,
                                   [](double t, const EmergencyPhoto& p) { return t < p.t; });
  photos_.insert(at, std::move(written));
  dirty_ = true;
  Prune(std::nullopt);
  Flush();
  return true;
}

void EmergencyPhotos::Prune(std::optional<double> now) {
  int64_t bytes = 0;
  for (const EmergencyPhoto& photo : photos_) bytes += photo.bytes;
  size_t drop = 0;
  while (drop < photos_.size() &&
         (photos_.size() - drop > config_.photos || bytes > config_.bytes ||
          (now && *now - photos_[drop].t > config_.days * kDay))) {
    bytes -= photos_[drop].bytes;
    ++drop;
  }
  if (drop == 0) return;
  for (size_t i = 0; i < drop; ++i) ToDisk(PathOf(photos_[i].name), "");
  photos_.erase(photos_.begin(), photos_.begin() + static_cast<std::ptrdiff_t>(drop));
  dirty_ = true;
}

void EmergencyPhotos::Tick(double now) {
  const auto late = [now](const Asked& a) { return now >= a.until; };
  asked_.erase(std::remove_if(asked_.begin(), asked_.end(), late), asked_.end());
  TryHeld(now);
  if (now - pruned_at_ >= config_.prune_gap) {
    pruned_at_ = now;
    Prune(now);
  }
  Flush();
}

std::string EmergencyPhotos::Text() const {
  Json list = Json::array();
  for (const EmergencyPhoto& p : photos_) {
    list.push_back({{"emergency_id", p.emergency_id}, {"camera_id", p.camera_id}, {"name", p.name},
                    {"sha256", p.sha256}, {"bytes", p.bytes}, {"width", p.width}, {"height", p.height}, {"t", p.t}});
  }
  return Json{{"photos", list}}.dump();
}

void EmergencyPhotos::Flush() {
  if (!dirty_ || config_.dir.empty()) return;
  dirty_ = false;
  ToDisk(PathOf(kListFile), Text());
}

RpcOutcome EmergencyPhotos::Call(const std::string& method, const Json& params) const {
  if (method != kMethod) return mowbite_bridge::Error(mowbite_bridge::kMethodNotFound, "No method " + method);
  if (!params.is_object()) return mowbite_bridge::InvalidParams("The parameters are no object");
  const auto name = params.find("name");
  if (name == params.end() || !name->is_string()) {
    return mowbite_bridge::InvalidParams("name is image.name of EMERGENCY_PHOTO");
  }
  const auto photo = std::find_if(photos_.begin(), photos_.end(),
                                  [&name](const EmergencyPhoto& p) { return p.name == name->get<std::string>(); });
  if (photo == photos_.end()) {
    return mowbite_bridge::Refusal(kRefused, kGone, "No photo " + name->get<std::string>() + " (any more)");
  }
  return PhotoPiece(PathOf(photo->name), photo->sha256, params);
}

std::vector<std::pair<std::string, Json>> EmergencyPhotos::TakeEvents() {
  for (auto& [type, details] : events_) {
    details["severity"] = "info";
    details["resume"] = "auto";
  }
  return std::exchange(events_, {});
}

}  // namespace mowbite_obstacles
