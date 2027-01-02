// The obstacles around the mower, without ROS: finds of the sensors put into the map with the pose of their frame,
// tracks over frames, confirmation, the view and sight of each sensor, and the zones ahead of the mower. Nothing here
// reads a clock. Ages count on the clock of `now`, when a frame or pose arrived (monotonic at the node); the stamps of
// frames and poses only put a frame to its pose and give a track its times for the list, so a clock that is set does
// not make anything fresh, old or free.
#ifndef MOWBITE_OBSTACLES_TRACKER_H
#define MOWBITE_OBSTACLES_TRACKER_H

#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace mowbite_obstacles {

enum class Kind { kPerson, kAnimal, kObject, kUnknown };
// PERSON, ANIMAL, OBJECT, UNKNOWN as in Obstacle.msg; false for another name.
bool ParseKind(const std::string& name, Kind* kind);
const char* KindName(Kind kind);
bool Living(Kind kind);

// One find of a frame, in base_link, as Obstacle.msg has it.
struct Find {
  Kind kind = Kind::kObject;
  std::string class_name;
  double score = 0.0;
  double x = 0.0;
  double y = 0.0;
  double radius = 0.0;
  double height = 0.0;
  double cov_xx = 0.0;
  double cov_xy = 0.0;
  double cov_yy = 0.0;
  double box_x = 0.0;
  double box_y = 0.0;
  double box_w = 0.0;
  double box_h = 0.0;
  // The box touches the lower edge of the image: the footprint reaches nearer than x, y.
  bool cut_bottom = false;
};

// Where a sensor sees the ground, as Obstacles.msg has it.
struct ViewSector {
  double x = 0.0;
  double y = 0.0;
  double angle_left = 0.0;
  double angle_right = 0.0;
  double range_min = 0.0;
  double range_max = 0.0;
  // How far no find of UNKNOWN means that nothing is there; 0: nowhere.
  double shape_range = 0.0;
};
// Whether a disc in base_link lies wholly inside the sector.
bool Inside(const ViewSector& view, double x, double y, double radius);

// A person or animal a sensor sees without a place for it, as ObstacleBearing.msg has it: the directions it lies
// between, from the point of the view.
struct Bearing {
  Kind kind = Kind::kPerson;
  double angle_left = 0.0;
  double angle_right = 0.0;
};
// A frame tells at most this many (UNPLACED_MAX of Obstacles.msg).
constexpr size_t kMaxUnplaced = 16;

struct Frame {
  std::string source;
  double stamp = 0.0;
  bool sight = false;
  std::string reason;
  ViewSector view;
  std::vector<Find> finds;
  // A track in such a direction that a find of its kind could be is not seen free by this frame, and gets no find.
  std::vector<Bearing> unplaced;
  // A person in the frame, wherever it is: for the photos alone.
  bool person = false;
};

// Whether the numbers of a frame that sees can be used: place, score, size and spread of every find finite (its
// height may be unknown), the sector finite with 0 <= range_min < range_max and shape_range 0 or more, at most
// kMaxUnplaced directions without a place, each finite and inside the sector. A frame that fails sees nothing.
bool Readable(const Frame& frame);

struct Pose {
  double stamp = 0.0;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  // Expected error of x and y (m) and of the heading (rad).
  double accuracy = 0.0;
  double heading_accuracy = 0.0;
};

// The body of the mower around base_link (m): its nose ahead, its back behind, half its width.
struct Body {
  double front = 0.0;
  double rear = 0.0;
  double half_width = 0.0;
};

struct TrackerConfig {
  // A find counts from this score on. Persons and animals below it, as low as the sensor sends them, are weak: in a
  // zone they slow the mower, and a track within match_distance of one is not seen free; they stop nothing.
  double min_score_person = 0.5;
  double min_score_animal = 0.5;
  double min_score_object = 0.5;
  // Confirmed with confirm_hits finds among the last confirm_frames frames that had its place in view.
  int confirm_hits = 2;
  int confirm_frames = 3;
  // A find belongs to a track within match_distance plus twice their spread, at most match_max (m).
  double match_distance = 0.4;
  double match_max = 1.5;
  // m the position of the mower adds at most to the spread of a find, and the whole pose where a track is seen free.
  double pose_spread_max = 0.3;
  double pose_spread_free = 0.1;
  // How fast a thing of this kind may move (m/s); its track widens by that between finds.
  double living_speed = 1.5;
  double object_speed = 0.05;
  // A weak find reaches a person or animal match_distance away, and as far as it walked since its last find, at most
  // weak_walk s, unless a weak find that moved no track lay within weak_place (m) of it in the last weak_memory s.
  double weak_walk = 0.4;
  double weak_place = 0.2;
  double weak_memory = 2.0;
  // A confirmed track ends once its place is in view this long without a find (s), or once nothing found it this long
  // while it lies in no stop zone: a place out of view is never free.
  double free_seen = 1.0;
  double track_timeout = 30.0;
  // A person or animal beside the view may have left through it: s after the last find of its kind near its place,
  // but for one that was found beside it before, it counts as gone, in the stop zone too.
  double passed_timeout = 60.0;
  // A miss counts only where the track lies inside the view with view_margin (m) and twice its spread to spare: a thing
  // the edge of the view cuts is not seen free.
  double view_margin = 0.05;
  // An unconfirmed track ends after this long without a find (s).
  double candidate_timeout = 2.0;
  // A frame needs a pose within this of its stamp (s); poses kept this long.
  double pose_gap = 0.25;
  double pose_keep = 3.0;
  // A sensor without a frame this long has no sight, nor any without a pose this long (s); a watch sensor, which may
  // send slower, without a frame for watch_stale (WATCH_STALE_S of Obstacles.msg).
  double stale = 1.0;
  double watch_stale = 1.25;
  // Zones from the nose (m), and the same from the back for driving backwards: stop for living things ahead within stop_living_ahead in a corridor of the body plus
  // stop_living_margin on each side, or anywhere within stop_living_around of the body; for objects within
  // stop_object_ahead in a corridor of the body plus stop_object_margin; slow for living things within slow_ahead in
  // their corridor. A track counts zone_sigma times its spread nearer.
  double stop_living_ahead = 1.0;
  double stop_living_margin = 0.5;
  double stop_living_around = 1.0;
  double stop_object_ahead = 0.8;
  double stop_object_margin = 0.15;
  double slow_ahead = 2.0;
  double zone_sigma = 1.0;
  // A track that stops the mower leaves the stop zone only this much (m) beyond its edges: a thing on the edge does not
  // let the mower go and stop again as the pose wanders by a few cm. A living thing that stops it holds it out to
  // slow_ahead: a person standing in the way is waited for, however its place wavers.
  double zone_release = 0.2;
  // Tracks of UNKNOWN (geometry only) stop as objects; off until false stops in the grass are measured. While off they
  // have no part in the tracks of the other kinds, and in_way of their view tells which would stop the mower.
  bool unknown_stops = false;
  // Finds with a box a track keeps for its photo.
  size_t shots = 10;
  // Which value is out of its range, empty for none: one that is no number would switch its zone off.
  std::string Problem() const;
};

// A find with its box in the image of its frame.
struct Shot {
  std::string source;
  double stamp = 0.0;
  double box_x = 0.0;
  double box_y = 0.0;
  double box_w = 0.0;
  double box_h = 0.0;
};

// s a thing counts as in view after the last frame that had its place: what a sensor saw before it got dark, or before
// its frames ended, bars no start for ever.
constexpr double kViewKept = 60.0;

struct Track {
  uint32_t id = 0;
  Kind kind = Kind::kUnknown;
  std::string class_name;
  double score = 0.0;
  double x = 0.0;
  double y = 0.0;
  double radius = 0.0;
  double height = 0.0;
  double cov_xx = 0.0;
  double cov_xy = 0.0;
  double cov_yy = 0.0;
  // The spread of its last find without that of the pose: 1 sigma along the larger axis.
  double find_sigma = 0.0;
  bool confirmed = false;
  bool in_view = false;
  // The sensor whose last frame had its place in view; a frame of another one that does not see it changes nothing.
  std::string viewed_by;
  // When the last frame that had its place in view arrived.
  double viewed_at = 0.0;
  // The stamps of its first and last find.
  double first_seen = 0.0;
  double last_seen = 0.0;
  // When its last find arrived.
  double seen_at = 0.0;
  // Since when its place has been in view without a find, frame after frame of its sensor with no more than stale
  // between two, and when the last of them arrived; negative while not.
  double free_since = -1.0;
  double free_last = -1.0;
  // When the last find of its kind that may have been it arrived while its place was beside the view; negative while
  // none.
  double passed_at = -1.0;
  // It lay in the stop zone ahead, and behind, at the last Tick.
  bool stopping = false;
  bool stopping_behind = false;
  // Finds (true) and misses over the last frames that had its place in view, newest last.
  std::deque<bool> window;
  // The sensor of its last find, and its last finds with a box, newest last, for a photo.
  std::string source;
  std::deque<Shot> shots;
};

// What changed with a frame: tracks newly confirmed (their ids) and frames left out.
struct FrameResult {
  bool used = false;
  // No pose near the stamp of the frame.
  bool no_pose = false;
  // It said it sees, with numbers that cannot be used (Readable).
  bool unreadable = false;
  // Its stamp lies more than stale behind the newest pose: what it shows is old, it sees nothing now.
  bool late = false;
  std::vector<uint32_t> confirmed;
  std::vector<uint32_t> ended;
};

enum class Zone { kNone, kSlow, kStop };

struct TrackView {
  const Track* track = nullptr;
  // The zone of a confirmed track; kNone for a candidate.
  Zone zone = Zone::kNone;
  // Edge of the track from the nose along the heading (m, negative behind it), and from the middle line (left +).
  double ahead = 0.0;
  double aside = 0.0;
  // 1 sigma along its larger axis (m).
  double sigma = 0.0;
  // The zone for driving backwards, and the edge from the back against the heading (m, negative ahead of the back).
  Zone zone_behind = Zone::kNone;
  double behind = 0.0;
  // Its place is in view, or was within the last kViewKept s.
  bool in_view = false;
  // A confirmed UNKNOWN that stops nothing lies where an object ahead stops the mower.
  bool in_way = false;
};

struct Status {
  bool sight = true;
  std::string reason;
  std::string source;
  // The same for the watch sensors.
  bool watch_sight = true;
  std::string watch_reason;
  std::string watch_source;
  bool stop = false;
  uint32_t stop_id = 0;
  Kind stop_kind = Kind::kUnknown;
  // A confirmed person or animal in the zone to go slow, or in a frame of the last stale s one without a place or a
  // weak one in a zone.
  bool slow = false;
  std::vector<TrackView> tracks;
};

class Tracker {
 public:
  explicit Tracker(TrackerConfig config = {});

  // The sensors the platform reports, and its watch sensors, which send only while asked and count for watch_sight
  // alone; others are ignored, and a sensor of these without frames has no sight.
  void SetSources(const std::vector<std::string>& sources, const std::vector<std::string>& watch = {});
  const std::vector<std::string>& sources() const { return sources_; }
  const std::vector<std::string>& watch_sources() const { return watch_; }
  // Until the body is known the zones have no edge to count from: the sensors count as not set up.
  void SetBody(const Body& body) {
    body_ = body;
    body_known_ = true;
  }
  // A pose with a value that is not finite is left out. now: when it arrived.
  void OnPose(const Pose& pose, double now);
  // now: when the frame arrived. A frame without sight, without a pose (NO_POSE) or not readable (NO_SIGNAL) leaves
  // its sensor without sight until the next one, and the tracks it had in view start their time seen free over.
  FrameResult OnFrame(const Frame& frame, double now);
  // Ends tracks that ran out of time and keeps which lie in the stop zone; returns the ids of those that ended.
  std::vector<uint32_t> Tick(double now);
  // The confirmed tracks of a tracker with another frame, as they lie around the mower at the latest pose of both; one
  // where a track of its kind is confirmed already is left out. Returns the ids they got here.
  std::vector<uint32_t> TakeOver(const Tracker& from);
  // The sight of the sensors, the tracks and the zones at the latest pose.
  Status StatusAt(double now) const;
  const std::map<uint32_t, Track>& tracks() const { return tracks_; }
  const Track* TrackOf(uint32_t id) const;
  void Clear() {
    tracks_.clear();
    loose_.clear();
  }

 private:
  struct Sensor {
    bool heard = false;
    double last = 0.0;
    bool sight = false;
    std::string reason;
    // When its last frame arrived with a person or animal without a place, or with a weak one in a zone.
    double doubt_at = -1.0;
  };

  bool PoseAt(double stamp, Pose* pose) const;
  // Whether a find of this kind can be the thing of such a track.
  bool Compatible(Kind track, Kind find) const;
  // The track as seen from the pose, with its zone.
  TrackView ViewFrom(const Track& track, const Pose& pose) const;
  // The zone of a confirmed track of this kind at bx, by of base_link, along an axis that points away from the edge
  // `front` of the body, with `rear` the other edge: ahead with the nose, behind with the back.
  Zone ZoneAt(Kind kind, double bx, double by, double front, double rear, double reach, bool stopping) const;
  // The first of sources without sight, as Status has it: false without one.
  bool FirstBlind(const std::vector<std::string>& sources, double stale, double now, std::string* source,
                  std::string* reason) const;
  double MinScore(Kind kind) const;
  void Update(Track& track, const Find& find, const Frame& frame, double now, double fx, double fy, double cxx,
              double cxy, double cyy);
  // The sensor saw nothing with this frame: none of its tracks is seen free meanwhile.
  void Blind(Sensor& sensor, const std::string& source, const std::string& reason);
  void Shoot(Track& track, const Find& find, const Frame& frame) const;

  TrackerConfig config_;
  Body body_;
  bool body_known_ = false;
  std::vector<std::string> sources_;
  std::vector<std::string> watch_;
  std::map<std::string, Sensor> sensors_;
  std::deque<Pose> poses_;
  // When the latest pose arrived.
  double pose_at_ = 0.0;
  std::map<uint32_t, Track> tracks_;
  uint32_t next_id_ = 1;
  // The weak finds of the last weak_memory s that moved no track.
  struct LooseFind {
    double at, x, y;
  };
  std::deque<LooseFind> loose_;
};

}  // namespace mowbite_obstacles

#endif  // MOWBITE_OBSTACLES_TRACKER_H
