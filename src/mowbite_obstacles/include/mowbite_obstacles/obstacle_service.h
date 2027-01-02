// The obstacles for the app: the list and its photos in a folder of data_dir, vision.obstacles.*, and the events
// OBSTACLE_SEEN and OBSTACLES_CLEARED. No ROS; times are s of the clock the node gives (unix s on the mower).
#ifndef MOWBITE_OBSTACLES_OBSTACLE_SERVICE_H
#define MOWBITE_OBSTACLES_OBSTACLE_SERVICE_H

#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/rpc_outcome.h"
#include "mowbite_obstacles/obstacle_list.h"

namespace mowbite_obstacles {

// obstacle_mode, its value the index in mowbite_api::ObstacleModes().
enum class Mode { kOff = 0, kShow = 1, kStop = 2, kAvoid = 3 };

using mowbite_bridge::RpcOutcome;

// The largest image taken from a sensor; the contract allows 100 KB.
constexpr size_t kMaxImageBytes = 200u * 1024u;
// s before and after an image within which no frame of its camera may show a person, without photos_people.
constexpr double kPeopleWindow = 1.0;

// A piece of the JPEG at path as vision.obstacles.image and emergency.image give it: params offset and size.
RpcOutcome PhotoPiece(const std::string& path, const std::string& sha256, const Json& params);

struct ServiceConfig {
  // The folder of the list and the photos; empty: kept in memory only.
  std::string dir;
  ListLimits limits;
  // OBSTACLE_SEEN waits this long for the photo of a new entry (s): images come up to 1 s apart, count once no person
  // came kPeopleWindow after them, and are written then.
  double photo_wait = 3.0;
  // Images kept for the tracks they may show.
  size_t images = 4;
  // OBSTACLE_SIGHT once the sight stays this long in a new state (s).
  double sight_settle = 2.0;
  // The list is written at most this often (s) after a change, at once on clear; while entries only follow their
  // tracks, at most every touch_gap.
  double save_gap = 5.0;
  double touch_gap = 60.0;
  // The limits are kept this often (s).
  double prune_gap = 3600.0;
};

// An image of hw/obstacle_images.
struct Image {
  std::string source;
  double stamp = 0.0;
  int width = 0;
  int height = 0;
  std::string jpeg;
};

class ObstacleService {
 public:
  // Writes bytes to path, or removes path with none, away from the thread of the caller; OnDisk tells how it went.
  // Without one the service does the work itself, at once.
  using Disk = std::function<void(const std::string& path, std::string bytes)>;
  ObstacleService(ServiceConfig config, std::function<void(const std::string&)> warn, Disk disk = nullptr);
  // The work of a Disk.
  static bool DiskWork(const std::string& path, const std::string& bytes, std::string* error);
  // A piece of work of the Disk ended. A photo is listed only once it is written.
  void OnDisk(const std::string& path, bool ok, const std::string& error);

  static const std::vector<std::string>& Methods();

  // Reads the list of the folder, removes photos it does not name, and keeps the limits.
  void Load(double now);
  // The setting and the highest mode of the platform (hw/capabilities); the mode is the lower one.
  void SetMode(int mode);
  void SetModeMax(int mode_max);
  // obstacle_sensitivity and the levels the platform offers (hw/capabilities), for vision.obstacles.list.
  void SetSensitivity(int level) { sensitivity_ = level; }
  void SetSensitivities(const std::vector<std::string>& offered);
  void SetPhotos(bool on);
  // obstacle_photos_people: with false an image counts only once the frames of its camera a second before and after
  // it all see and show no person (also without a place); one that does is dropped unsaved.
  void SetPhotosPeople(bool on) { photos_people_ = on; }
  bool PhotosPeople() const { return photos_people_; }
  // Without photos_people: whether the frames of the camera source show no person within kPeopleWindow of stamp and
  // all saw; nullopt while the frames after it have not come yet.
  std::optional<bool> FreeOfPeople(const std::string& source, double stamp) const;
  Mode mode() const { return static_cast<Mode>(mowbite_api::EffectiveObstacleMode(setting_, mode_max_)); }
  // Whether the sensors are to send images: photos on and the obstacles shown.
  bool PhotosWanted() const { return photos_ && mode() != Mode::kOff; }
  // The sight of the sensors as the tracker has it now.
  void SetSight(bool ok, const std::string& reason, const std::string& source, double now);
  // The sensor os_obstacle_sight: ok, the reason why not, or off with the obstacles off.
  std::string SightText() const;
  // current_state and job_id of robot_state: a job starts when it leaves IDLE for UNDOCKING, MOWING or PAUSED; without
  // sight then and for sight_settle s after, OBSTACLE_SIGHT once more with at_start. The sightings from now on belong
  // to job_id.
  void OnRobotState(const std::string& state, const std::string& job_id = "");

  // After a frame: confirmed tracks become entries, the seen ones move their entries, ended ones are forgotten.
  void OnFrame(const Tracker& tracker, const FrameResult& frame, double now);
  // Every frame of hw/obstacles as it came, before OnFrame: whether it saw and showed a person, for the images.
  void OnSensorFrame(const Frame& frame);
  void OnEnded(const std::vector<uint32_t>& tracks);
  // A thing known by its shape alone lies where an object stops the mower: while it mows, the entry gets would_stop.
  void OnInWay(uint32_t track);
  void OnImage(const Tracker& tracker, Image image);
  // What the mower did about a track (obstacles/action), for its entry. avoided with keep_out_r above 0: the circle
  // goes into the entry with OBSTACLE_AVOIDED; with 0 it leaves the entry again, also after the track ended.
  void OnAction(uint32_t track, const std::string& action, double keep_out_r = 0.0, double left_out = 0.0,
                const std::string& area_id = "", const std::string& area_name = "");
  // Events that waited for a photo, writing the list, the limits.
  void Tick(double now);
  // Writes the list now if it changed.
  void Flush();

  // vision.obstacles.*; -32601 for another method.
  RpcOutcome Call(const std::string& method, const Json& params);
  // Details of OBSTACLE_SEEN, OBSTACLE_AVOIDED and OBSTACLES_CLEARED by type, in their order.
  std::vector<std::pair<std::string, Json>> TakeEvents();

 private:
  struct Pending {
    uint32_t entry = 0;
    double until = 0.0;
  };

  void TryPhotos(const Tracker& tracker);
  void SavePhoto(uint32_t entry, const Image& image, const Shot& shot);
  void Seen(uint32_t entry);
  void RemovePhotos(const std::vector<std::string>& names);
  std::string PathOf(const std::string& name) const;
  void ToDisk(const std::string& path, std::string bytes);
  RpcOutcome List(const Json& params) const;
  RpcOutcome Piece(const Json& params) const;
  RpcOutcome Clear(const Json& params);
  RpcOutcome SetLabel(const Json& params);

  ServiceConfig config_;
  std::function<void(const std::string&)> warn_;
  Disk disk_;
  // Photos on their way to the disk, by path, with their entries.
  std::map<std::string, std::pair<uint32_t, Photo>> writing_;
  ObstacleList list_;
  int setting_ = 0;
  int mode_max_ = 1;
  int sensitivity_ = mowbite_api::kObstacleSensitivityNormal;
  // Of mowbite_api::ObstacleSensitivities(), in its order.
  std::vector<std::string> sensitivities_;
  bool photos_ = false;
  bool photos_people_ = false;
  // The frames of each camera of the last seconds: stamp, whether it saw and whether it showed a person.
  struct Look {
    double stamp = 0.0;
    bool sight = false;
    bool person = false;
  };
  std::map<std::string, std::deque<Look>> looks_;
  struct Sight {
    bool ok = true;
    std::string reason;
    std::string source;
    bool operator==(const Sight& other) const {
      return ok == other.ok && reason == other.reason && source == other.source;
    }
  };
  Sight sight_;
  double sight_since_ = 0.0;
  Sight told_;
  // When a job started without sight that is not told yet.
  std::optional<double> started_blind_;
  std::string robot_state_;
  std::deque<Image> images_;
  std::vector<Pending> pending_;
  std::vector<std::pair<std::string, Json>> events_;
  // The entries of the circles kept out of, by the track they were made for.
  std::map<uint32_t, uint32_t> circles_;
  bool Circled(uint32_t entry) const;
  bool dirty_ = false;
  bool touched_ = false;
  double saved_at_ = -1e18;
  double pruned_at_ = -1e18;
  // The clock of the last Tick or frame, for the time of a label.
  double now_ = 0.0;
};

}  // namespace mowbite_obstacles

#endif  // MOWBITE_OBSTACLES_OBSTACLE_SERVICE_H
