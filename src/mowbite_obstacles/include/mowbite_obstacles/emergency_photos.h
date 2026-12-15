// The photos of emergencies for the app: at the start of every emergency (EMERGENCY with emergency true on
// events/json) an image of hw/camera_shot from just before it, kept in a folder of data_dir with its list,
// emergency.image and the event EMERGENCY_PHOTO. Nothing here is asked by the logic or waited for: an emergency and its
// release never depend on a photo. No ROS; times are s of the clock the node gives (unix s on the mower).
#ifndef MOWBITE_OBSTACLES_EMERGENCY_PHOTOS_H
#define MOWBITE_OBSTACLES_EMERGENCY_PHOTOS_H

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_bridge/rpc_outcome.h"
#include "mowbite_obstacles/obstacle_list.h"

namespace mowbite_obstacles {

using mowbite_bridge::RpcOutcome;

struct EmergencyConfig {
  // The folder of the photos and their list; empty: no photos.
  std::string dir;
  size_t photos = 50;
  int64_t bytes = 20 * 1024 * 1024;
  double days = 90.0;
  // An answer of hw/camera_shot counts this long after the question (s).
  double answer_wait = 2.0;
  // An image waits this long for the frames of its camera that tell whether it shows a person (s).
  double people_wait = 4.0;
  // Questions and images held in memory at most; an older one gives way.
  size_t held = 4;
  // The limit of days is kept this often (s).
  double prune_gap = 3600.0;
};

// A question to hw/camera_shot: the camera of direction (CameraShot.srv) for its last frame at or before `before`.
struct ShotAsk {
  uint64_t serial = 0;
  std::string emergency_id;
  double before = 0.0;
  std::string direction;
};

// The answer of hw/camera_shot.
struct ShotAnswer {
  bool ok = false;
  std::string reason;
  std::string source;
  double stamp = 0.0;
  int width = 0;
  int height = 0;
  std::string jpeg;
};

// One photo of the list; t is the stamp of the image.
struct EmergencyPhoto {
  std::string emergency_id;
  std::string camera_id;
  std::string name;
  std::string sha256;
  int64_t bytes = 0;
  int width = 0;
  int height = 0;
  double t = 0.0;
};

class EmergencyPhotos {
 public:
  // As ObstacleService::Disk: writes bytes to path or removes it without any, OnDisk tells how it went.
  using Disk = std::function<void(const std::string& path, std::string bytes)>;
  // Whether the frames of a camera around stamp show no person (ObstacleService::FreeOfPeople), nullopt while the
  // frames after it have not come yet.
  using PeopleCheck = std::function<std::optional<bool>(const std::string& source, double stamp)>;
  EmergencyPhotos(EmergencyConfig config, std::function<void(const std::string&)> warn, Disk disk, PeopleCheck people);

  // The work of a Disk: the photos and their list readable by the owner alone.
  static bool DiskWork(const std::string& path, const std::string& bytes, std::string* error);
  static const std::vector<std::string>& Methods();
  // The reason of emergency.image for a name that has no photo (any more).
  static constexpr char kGone[] = "PHOTO_GONE";

  // Reads the list of the folder, removes files it does not name, and keeps the limits.
  void Load(double now);
  // camera_shots of hw/capabilities.
  void SetOffered(bool offered) { offered_ = offered; }
  bool Offered() const { return offered_; }
  // The setting emergency_photos; off removes every photo kept and every one on its way.
  void SetEnabled(bool on);
  // speed of localization/pose (m/s, negative backing up) at stamp, for the direction to ask for.
  void OnSpeed(double stamp, double speed);
  // An event of events/json: the start of an emergency gives the question to send.
  std::optional<ShotAsk> OnEvent(const Json& event, double now);
  // The answer to a question; another question when the camera behind is off and the one ahead may have the moment.
  std::optional<ShotAsk> OnAnswer(uint64_t serial, const ShotAnswer& answer, double now);
  // Images whose frames came: saved, or dropped with a person or without sight; also from Tick.
  void TryHeld(double now);
  // Questions without an answer and images without frames in time go; the limit of days.
  void Tick(double now);
  // A piece of work of the Disk ended; true when path was one of these photos.
  bool OnDisk(const std::string& path, bool ok, const std::string& error);
  // Writes the list now if it changed.
  void Flush();

  // emergency.image; -32601 for another method.
  RpcOutcome Call(const std::string& method, const Json& params) const;
  // EMERGENCY_PHOTO by type, in their order.
  std::vector<std::pair<std::string, Json>> TakeEvents();

  const std::vector<EmergencyPhoto>& photos() const { return photos_; }

 private:
  struct Asked {
    ShotAsk ask;
    double until = 0.0;
  };
  struct Held {
    std::string emergency_id;
    ShotAnswer image;
    double until = 0.0;
  };

  bool Wanted() const { return offered_ && enabled_ == true && !config_.dir.empty(); }
  bool Known(const std::string& emergency_id) const;
  void Save(const Held& held);
  // Removes the oldest photos over the limits and, with now, those older than the days.
  void Prune(std::optional<double> now);
  void RemoveAll();
  std::string PathOf(const std::string& name) const;
  void ToDisk(const std::string& path, std::string bytes);
  std::string Text() const;

  EmergencyConfig config_;
  std::function<void(const std::string&)> warn_;
  Disk disk_;
  PeopleCheck people_;
  bool offered_ = false;
  // Unknown until the setting came: no photos before.
  std::optional<bool> enabled_;
  // speed by stamp of the last seconds.
  std::deque<std::pair<double, double>> speeds_;
  uint64_t serial_ = 0;
  std::deque<Asked> asked_;
  std::deque<Held> held_;
  // Photos on their way to the disk, by path.
  std::map<std::string, EmergencyPhoto> writing_;
  // Oldest first.
  std::vector<EmergencyPhoto> photos_;
  std::vector<std::pair<std::string, Json>> events_;
  bool dirty_ = false;
  double pruned_at_ = -1e18;
};

}  // namespace mowbite_obstacles

#endif  // MOWBITE_OBSTACLES_EMERGENCY_PHOTOS_H
