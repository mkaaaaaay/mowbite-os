// The photos of an alarm: while logic/alarm asks for them a picture of every camera each so many seconds, in a folder
// of data_dir, with alarm.photos.* and the event ALARM_PHOTOS. Nothing waits for them. No ROS.
#ifndef MOWBITE_CAMERA_ALARM_PHOTOS_H
#define MOWBITE_CAMERA_ALARM_PHOTOS_H

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_bridge/rpc_outcome.h"
#include "mowbite_camera/camera_list.h"

namespace mowbite_camera {

using mowbite_bridge::RpcOutcome;

struct AlarmPhotosConfig {
  // Empty: no photos.
  std::string dir;
  int64_t bytes = 100 * 1024 * 1024;
  double days = 30.0;
  // So many photos of the newest alarm stay when the room is short: whoever carried the mower off is on the first ones.
  size_t first = 200;
  // Photos on their way to the disk at most; with more a new one is left out.
  size_t writing = 16;
  // The limit of days is kept this often (s).
  double prune_gap = 3600.0;
};

// One photo; its name holds the alarm (unix s), t (unix ms) and the camera, so the folder needs no list beside it.
struct AlarmPhoto {
  int64_t alarm = 0;
  int64_t t_ms = 0;
  std::string camera_id;
  int64_t bytes = 0;

  std::string Name() const;
  // Nothing for a name that is none.
  static std::optional<AlarmPhoto> Parse(const std::string& name);
  bool operator<(const AlarmPhoto& other) const;
};

class AlarmPhotos {
 public:
  // Writes bytes to path or removes it without any; OnDisk tells how it went.
  using Disk = std::function<void(const std::string& path, std::string bytes)>;

  AlarmPhotos(AlarmPhotosConfig config, std::function<void(const std::string&)> warn, Disk disk);

  // The work of a Disk: the photos readable by the owner alone.
  static bool DiskWork(const std::string& path, const std::string& bytes, std::string* error);
  static const std::vector<std::string>& Methods();
  static constexpr char kRefused[] = "ALARM_PHOTO_REFUSED";
  // The reason of alarm.photos.image for a name that has no photo (any more).
  static constexpr char kGone[] = "PHOTO_GONE";

  // Takes what is in the folder, removes what is none of its photos, and keeps the limits. wall: unix s.
  void Load(double wall);
  // logic/alarm: since and photos.
  void OnAlarm(const Json& alarm, double wall);
  // Whether photos are to be taken, and whether one of this camera is due; now: steady s.
  bool Wanted() const { return every_ > 0 && !config_.dir.empty(); }
  bool Due(const std::string& camera_id, double now) const;
  // A JPEG of a camera: kept when one is due.
  void OnPicture(const std::string& camera_id, std::string jpeg, double now, double wall);
  // A piece of work of the Disk ended.
  void OnDisk(const std::string& path, bool ok, const std::string& error);
  void Tick(double wall);

  // -32601 for a method that is not one of Methods().
  RpcOutcome Call(const std::string& method, const Json& params);
  // The details of ALARM_PHOTOS, in their order.
  std::vector<Json> TakeEvents() { return std::exchange(events_, {}); }

  // Oldest first.
  const std::vector<AlarmPhoto>& photos() const { return photos_; }

 private:
  RpcOutcome List(const Json& params) const;
  RpcOutcome Image(const Json& params) const;
  RpcOutcome Delete(const Json& params);
  // Removes photos over the room and, with wall, those older than the days.
  void Prune(std::optional<double> wall);
  void Remove(size_t at);
  std::string PathOf(const AlarmPhoto& photo) const;
  void Tell(const char* what, const Json& alarm, const std::string& client);

  const AlarmPhotosConfig config_;
  const std::function<void(const std::string&)> warn_;
  const Disk disk_;
  // s between two photos of a camera, 0: none; and the alarm they belong to.
  double every_ = 0;
  int64_t alarm_ = 0;
  // When the next photo of a camera is due (steady s); at once without.
  std::map<std::string, double> next_;
  std::map<std::string, AlarmPhoto> writing_;
  std::vector<AlarmPhoto> photos_;
  std::vector<Json> events_;
  // The last alarm told as begun.
  int64_t told_ = 0;
  double pruned_at_ = 0;
};

}  // namespace mowbite_camera

#endif  // MOWBITE_CAMERA_ALARM_PHOTOS_H
