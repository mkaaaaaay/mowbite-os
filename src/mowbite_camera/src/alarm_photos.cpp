#include "mowbite_camera/alarm_photos.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <tuple>

#include "mowbite_api/catalog.h"
#include "mowbite_hold/file_io.h"
#include "mowbite_map/sha256.h"
#include "mowbite_obstacles/obstacle_service.h"

namespace mowbite_camera {

namespace {

constexpr char kList[] = "alarm.photos.list";
constexpr char kImage[] = "alarm.photos.image";
constexpr char kDelete[] = "alarm.photos.delete";
constexpr char kEnding[] = ".jpg";
constexpr double kDay = 86400.0;
// 15 digits are a time in ms far beyond every clock.
constexpr size_t kDigits = 15;

std::optional<int64_t> Number(const std::string& text) {
  const bool digits = !text.empty() && text.size() <= kDigits &&
                      std::all_of(text.begin(), text.end(), [](char c) { return c >= '0' && c <= '9'; });
  return digits ? std::optional<int64_t>(std::stoll(text)) : std::nullopt;
}

bool IsJpeg(const std::string& bytes) {
  return bytes.size() >= 2 && static_cast<unsigned char>(bytes[0]) == 0xFF &&
         static_cast<unsigned char>(bytes[1]) == 0xD8;
}

}  // namespace

std::string AlarmPhoto::Name() const {
  return std::to_string(alarm) + "_" + std::to_string(t_ms) + "_" + camera_id + kEnding;
}

std::optional<AlarmPhoto> AlarmPhoto::Parse(const std::string& name) {
  const size_t first = name.find('_');
  const size_t second = first == std::string::npos ? first : name.find('_', first + 1);
  const size_t ending = sizeof(kEnding) - 1;
  if (second == std::string::npos || name.size() < second + 1 + ending) return std::nullopt;
  const auto alarm = Number(name.substr(0, first));
  const auto t_ms = Number(name.substr(first + 1, second - first - 1));
  AlarmPhoto photo;
  photo.camera_id = name.substr(second + 1, name.size() - second - 1 - ending);
  if (!alarm || !t_ms || !IsCameraId(photo.camera_id)) return std::nullopt;
  photo.alarm = *alarm;
  photo.t_ms = *t_ms;
  return photo.Name() == name ? std::optional(photo) : std::nullopt;
}

bool AlarmPhoto::operator<(const AlarmPhoto& other) const {
  return std::tie(alarm, t_ms, camera_id) < std::tie(other.alarm, other.t_ms, other.camera_id);
}

AlarmPhotos::AlarmPhotos(AlarmPhotosConfig config, std::function<void(const std::string&)> warn, Disk disk)
    : config_(std::move(config)), warn_(std::move(warn)), disk_(std::move(disk)) {}

const std::vector<std::string>& AlarmPhotos::Methods() {
  static const std::vector<std::string> methods = {kList, kImage, kDelete};
  return methods;
}

bool AlarmPhotos::DiskWork(const std::string& path, const std::string& bytes, std::string* error) {
  return bytes.empty() ? mowbite_hold::RemoveFileSynced(path, error)
                       : mowbite_hold::WriteFileOwnerOnly(path, bytes, error);
}

std::string AlarmPhotos::PathOf(const AlarmPhoto& photo) const {
  return (std::filesystem::path(config_.dir) / photo.Name()).string();
}

void AlarmPhotos::Load(double wall) {
  if (config_.dir.empty()) return;
  std::error_code code;
  for (const auto& file : std::filesystem::directory_iterator(config_.dir, code)) {
    std::optional<AlarmPhoto> photo = AlarmPhoto::Parse(file.path().filename().string());
    const auto size = file.file_size(code);
    if (!photo || code || size == 0) {
      disk_(file.path().string(), "");
      continue;
    }
    photo->bytes = static_cast<int64_t>(size);
    photos_.push_back(std::move(*photo));
  }
  std::sort(photos_.begin(), photos_.end());
  if (!photos_.empty()) told_ = photos_.back().alarm;
  pruned_at_ = wall;
  Prune(wall);
}

void AlarmPhotos::OnAlarm(const Json& alarm, double wall) {
  const Json every = alarm.is_object() ? alarm.value("photos", Json()) : Json();
  const bool was = every_ > 0;
  every_ = every.is_number() ? std::max(0.0, every.get<double>()) : 0.0;
  if (every_ <= 0) {
    next_.clear();
    return;
  }
  // Without a safe clock an alarm has no since: then the time of its first photos tells it from others.
  const Json since = alarm.value("since", Json());
  if (since.is_number_integer() && since.get<int64_t>() > 0) {
    alarm_ = since.get<int64_t>();
  } else if (!was) {
    alarm_ = std::max<int64_t>(1, static_cast<int64_t>(wall));
  }
}

bool AlarmPhotos::Due(const std::string& camera_id, double now) const {
  if (!Wanted()) return false;
  const auto next = next_.find(camera_id);
  return next == next_.end() || now >= next->second;
}

void AlarmPhotos::OnPicture(const std::string& camera_id, std::string jpeg, double now, double wall) {
  if (!Due(camera_id, now) || !IsCameraId(camera_id)) return;
  if (!IsJpeg(jpeg) || jpeg.size() > mowbite_obstacles::kMaxImageBytes) {
    next_[camera_id] = now + every_;
    warn_("A picture of " + camera_id + " with " + std::to_string(jpeg.size()) + " bytes is no photo for the alarm");
    return;
  }
  next_[camera_id] = now + every_;
  if (writing_.size() >= config_.writing) {
    warn_("The disk is too slow for the photos of the alarm, one of " + camera_id + " is left out");
    return;
  }
  AlarmPhoto photo;
  photo.alarm = alarm_;
  photo.t_ms = std::max<int64_t>(0, static_cast<int64_t>(std::llround(wall * 1000.0)));
  photo.camera_id = camera_id;
  photo.bytes = static_cast<int64_t>(jpeg.size());
  const std::string path = PathOf(photo);
  writing_[path] = std::move(photo);
  disk_(path, std::move(jpeg));
}

void AlarmPhotos::OnDisk(const std::string& path, bool ok, const std::string& error) {
  const auto at = writing_.find(path);
  if (at == writing_.end()) {
    if (!ok) warn_("Cannot remove a photo of the alarm: " + error);
    return;
  }
  const AlarmPhoto photo = std::move(at->second);
  writing_.erase(at);
  if (!ok) {
    warn_("Cannot keep a photo of the alarm: " + error);
    return;
  }
  photos_.insert(std::upper_bound(photos_.begin(), photos_.end(), photo), photo);
  if (photo.alarm != told_) {
    told_ = photo.alarm;
    Tell("begun", photo.alarm, "");
  }
  Prune(std::nullopt);
}

void AlarmPhotos::Remove(size_t at) {
  disk_(PathOf(photos_[at]), "");
  photos_.erase(photos_.begin() + static_cast<std::ptrdiff_t>(at));
}

void AlarmPhotos::Prune(std::optional<double> wall) {
  if (wall) {
    for (size_t i = photos_.size(); i-- > 0;) {
      if (*wall - static_cast<double>(photos_[i].t_ms) / 1000.0 > config_.days * kDay) Remove(i);
    }
  }
  int64_t bytes = 0;
  for (const AlarmPhoto& photo : photos_) bytes += photo.bytes;
  while (bytes > config_.bytes && !photos_.empty()) {
    // Earlier alarms go first, then the newest loses what lies between its first photos and its latest.
    const bool earlier = photos_.front().alarm != photos_.back().alarm;
    const size_t at = earlier || photos_.size() <= config_.first + 1 ? 0 : config_.first;
    bytes -= photos_[at].bytes;
    Remove(at);
  }
}

void AlarmPhotos::Tick(double wall) {
  if (std::abs(wall - pruned_at_) < config_.prune_gap) return;
  pruned_at_ = wall;
  Prune(wall);
}

RpcOutcome AlarmPhotos::Call(const std::string& method, const Json& params) {
  const auto& methods = Methods();
  if (std::find(methods.begin(), methods.end(), method) == methods.end()) {
    return mowbite_bridge::Error(mowbite_bridge::kMethodNotFound, "No method " + method);
  }
  std::string field;
  const std::string wrong = mowbite_api::CheckParams(*mowbite_api::FindMethod(method), params, &field);
  if (!wrong.empty()) return mowbite_bridge::InvalidParams(wrong);
  return method == kList ? List(params) : method == kImage ? Image(params) : Delete(params);
}

RpcOutcome AlarmPhotos::List(const Json& params) const {
  Json alarms = Json::array();
  for (auto it = photos_.rbegin(); it != photos_.rend(); ++it) {
    const double t = static_cast<double>(it->t_ms) / 1000.0;
    if (alarms.empty() || alarms.back()["alarm"] != it->alarm) {
      alarms.push_back({{"alarm", it->alarm}, {"photos", 0}, {"bytes", 0}, {"first_t", t}, {"last_t", t}});
    }
    Json& row = alarms.back();
    row["photos"] = row["photos"].get<int64_t>() + 1;
    row["bytes"] = row["bytes"].get<int64_t>() + it->bytes;
    row["first_t"] = t;
  }
  std::optional<AlarmPhoto> before;
  if (params.contains("before")) {
    before = AlarmPhoto::Parse(params["before"].get<std::string>());
    if (!before) return mowbite_bridge::InvalidParams("before is the name of a photo");
  }
  const int64_t alarm = params.contains("alarm") ? params["alarm"].get<int64_t>()
                        : before                   ? before->alarm
                        : photos_.empty()          ? 0
                                                   : photos_.back().alarm;
  const auto limit = static_cast<size_t>(params.value("limit", int64_t{mowbite_api::kAlarmPhotosDefault}));
  Json photos = Json::array();
  bool more = false;
  for (auto it = photos_.rbegin(); it != photos_.rend(); ++it) {
    if (it->alarm != alarm || (before && !(*it < *before))) continue;
    if (photos.size() == limit) {
      more = true;
      break;
    }
    photos.push_back({{"name", it->Name()},
                      {"camera_id", it->camera_id},
                      {"t", static_cast<double>(it->t_ms) / 1000.0},
                      {"bytes", it->bytes}});
  }
  return mowbite_bridge::Ok({{"alarms", alarms},
                             {"photos", photos},
                             {"more", more},
                             {"limit", {{"bytes", config_.bytes}, {"days", config_.days}}}});
}

RpcOutcome AlarmPhotos::Image(const Json& params) const {
  const std::string name = params["name"].get<std::string>();
  const auto photo = std::find_if(photos_.begin(), photos_.end(),
                                  [&name](const AlarmPhoto& p) { return p.Name() == name; });
  if (photo == photos_.end()) return mowbite_bridge::Refusal(kRefused, kGone, "No photo " + name + " (any more)");
  std::string bytes, error;
  if (mowbite_hold::ReadSmallFile(PathOf(*photo), mowbite_obstacles::kMaxImageBytes, &bytes, &error) !=
      mowbite_hold::FileRead::kText) {
    return mowbite_bridge::Error(mowbite_bridge::kInternalError, "The image cannot be read");
  }
  return mowbite_obstacles::PhotoPiece(PathOf(*photo), mowbite_map::Sha256Hex(bytes), params);
}

RpcOutcome AlarmPhotos::Delete(const Json& params) {
  const std::optional<int64_t> alarm =
      params.contains("alarm") ? std::optional(params["alarm"].get<int64_t>()) : std::nullopt;
  const size_t before = photos_.size();
  for (size_t i = photos_.size(); i-- > 0;) {
    if (!alarm || photos_[i].alarm == *alarm) Remove(i);
  }
  const size_t removed = before - photos_.size();
  if (removed > 0) Tell("deleted", alarm ? Json(*alarm) : Json(), params.value("client", ""));
  return mowbite_bridge::Ok({{"removed", removed}});
}

void AlarmPhotos::Tell(const char* what, const Json& alarm, const std::string& client) {
  Json details = {{"what", what}, {"alarm", alarm}, {"severity", "info"}, {"resume", "auto"}};
  if (!client.empty()) details["client"] = client;
  events_.push_back(std::move(details));
}

}  // namespace mowbite_camera
