#include "mowbite_obstacles/tracker.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "mowbite_obstacles/ground.h"

namespace mowbite_obstacles {

namespace {

constexpr double kTwoPi = 2.0 * M_PI;

// An angle within [0, 2 pi).
double Turn(double angle) {
  angle = std::fmod(angle, kTwoPi);
  return angle < 0.0 ? angle + kTwoPi : angle;
}

// What the angles of a message may be off by (rad): they come as float32.
constexpr double kAngleSlack = 1e-3;

// Whether a disc in base_link reaches into the directions of the bearing, seen from the point of the view.
bool Toward(const ViewSector& view, const Bearing& bearing, double x, double y, double radius) {
  const double dx = x - view.x, dy = y - view.y;
  const double distance = std::hypot(dx, dy);
  if (radius >= distance) return true;
  const double half = 0.5 * Turn(bearing.angle_left - bearing.angle_right);
  const double off = Turn(std::atan2(dy, dx) - bearing.angle_right - half + M_PI) - M_PI;
  return std::abs(off) <= half + std::asin(radius / distance);
}

// Whether (x, y) lies nearer to the sensor than its view begins: a person right at the nose.
bool TooNear(const ViewSector& view, double x, double y) {
  return std::hypot(x - view.x, y - view.y) < view.range_min;
}

// Whether the bearing of (x, y) lies in the sector, no farther than it reaches.
bool Facing(const ViewSector& view, double x, double y) {
  const double dx = x - view.x, dy = y - view.y;
  return std::hypot(dx, dy) <= view.range_max &&
         Turn(std::atan2(dy, dx) - view.angle_right) <= Turn(view.angle_left - view.angle_right);
}

// 1 sigma along the larger axis of a covariance.
double LargerSigma(double xx, double xy, double yy) {
  const double mean = 0.5 * (xx + yy);
  const double half = std::sqrt(0.25 * (xx - yy) * (xx - yy) + xy * xy);
  return std::sqrt(std::max(0.0, mean + half));
}

// A find cut at the lower edge of the image as a disc from its place down to where the view begins, along the ray of
// the sensor: how near it really is stays unknown.
Find Reaching(const Find& find, const ViewSector& view) {
  if (!find.cut_bottom) return find;
  const double dx = find.x - view.x, dy = find.y - view.y;
  const double far = std::hypot(dx, dy);
  if (!(far > view.range_min)) return find;
  const double nx = view.x + dx / far * view.range_min, ny = view.y + dy / far * view.range_min;
  Find reaching = find;
  reaching.x = 0.5 * (nx + find.x);
  reaching.y = 0.5 * (ny + find.y);
  reaching.radius = find.radius + 0.5 * (far - view.range_min);
  return reaching;
}

// PERSON before ANIMAL before OBJECT before UNKNOWN: a track takes the kind of a find above its own, never one below.
int Rank(Kind kind) {
  switch (kind) {
    case Kind::kPerson:
      return 3;
    case Kind::kAnimal:
      return 2;
    case Kind::kObject:
      return 1;
    case Kind::kUnknown:
      break;
  }
  return 0;
}

double Interpolate(double a, double b, double f) {
  return a + (b - a) * f;
}

double InterpolateAngle(double a, double b, double f) {
  return a + std::remainder(b - a, kTwoPi) * f;
}

}  // namespace

bool ParseKind(const std::string& name, Kind* kind) {
  if (name == "PERSON") *kind = Kind::kPerson;
  else if (name == "ANIMAL") *kind = Kind::kAnimal;
  else if (name == "OBJECT") *kind = Kind::kObject;
  else if (name == "UNKNOWN") *kind = Kind::kUnknown;
  else return false;
  return true;
}

const char* KindName(Kind kind) {
  switch (kind) {
    case Kind::kPerson:
      return "PERSON";
    case Kind::kAnimal:
      return "ANIMAL";
    case Kind::kObject:
      return "OBJECT";
    case Kind::kUnknown:
      break;
  }
  return "UNKNOWN";
}

bool Living(Kind kind) {
  return kind == Kind::kPerson || kind == Kind::kAnimal;
}

bool Inside(const ViewSector& view, double x, double y, double radius) {
  const double dx = x - view.x, dy = y - view.y;
  const double distance = std::hypot(dx, dy);
  if (distance - radius < view.range_min || distance + radius > view.range_max) return false;
  if (radius >= distance) return false;
  const double margin = std::asin(radius / distance);
  const double span = Turn(view.angle_left - view.angle_right);
  const double at = Turn(std::atan2(dy, dx) - view.angle_right);
  return at - margin >= 0.0 && at + margin <= span;
}

std::string TrackerConfig::Problem() const {
  struct Range {
    const char* name;
    double value;
    double least;
    double most;
  };
  // Where 0 would switch a check off, the least is above it.
  const Range ranges[] = {
      {"min_score_person", min_score_person, 0.0, 1.0},
      {"min_score_animal", min_score_animal, 0.0, 1.0},
      {"min_score_object", min_score_object, 0.0, 1.0},
      {"match_distance", match_distance, 0.0, 10.0},
      {"match_max", match_max, 0.0, 10.0},
      {"living_speed", living_speed, 0.0, 10.0},
      {"object_speed", object_speed, 0.0, 10.0},
      {"free_seen", free_seen, 0.1, 600.0},
      {"track_timeout", track_timeout, 1.0, 3600.0},
      {"passed_timeout", passed_timeout, 10.0, 3600.0},
      {"candidate_timeout", candidate_timeout, 0.1, 600.0},
      {"pose_gap", pose_gap, 0.01, 10.0},
      {"stale", stale, 0.1, 10.0},
      {"stop_living_ahead", stop_living_ahead, 0.1, 10.0},
      {"stop_living_margin", stop_living_margin, 0.0, 10.0},
      {"stop_living_around", stop_living_around, 0.0, 10.0},
      {"stop_object_ahead", stop_object_ahead, 0.1, 10.0},
      {"stop_object_margin", stop_object_margin, 0.0, 10.0},
      {"slow_ahead", slow_ahead, 0.0, 10.0},
      {"zone_sigma", zone_sigma, 0.0, 10.0},
      {"view_margin", view_margin, 0.0, 10.0},
      {"zone_release", zone_release, 0.0, 10.0},
  };
  for (const Range& r : ranges) {
    if (r.value >= r.least && r.value <= r.most) continue;
    char text[96];
    std::snprintf(text, sizeof(text), "%s is %g to %g, not %g", r.name, r.least, r.most, r.value);
    return text;
  }
  return confirm_hits >= 1 && confirm_frames >= confirm_hits ? "" : "confirm_hits is 1 to confirm_frames";
}

Tracker::Tracker(TrackerConfig config) : config_(config) {}

bool Readable(const Frame& frame) {
  const ViewSector& view = frame.view;
  for (const double value : {view.x, view.y, view.angle_left, view.angle_right, view.range_min, view.range_max,
                             view.shape_range}) {
    if (!std::isfinite(value)) return false;
  }
  if (view.range_min < 0.0 || view.range_max <= view.range_min || view.shape_range < 0.0) return false;
  for (const Find& find : frame.finds) {
    for (const double value : {find.x, find.y, find.score, find.radius, find.cov_xx, find.cov_xy, find.cov_yy}) {
      if (!std::isfinite(value)) return false;
    }
  }
  if (frame.unplaced.size() > kMaxUnplaced) return false;
  const double span = Turn(view.angle_left - view.angle_right);
  for (const Bearing& bearing : frame.unplaced) {
    if (!std::isfinite(bearing.angle_left) || !std::isfinite(bearing.angle_right)) return false;
    const double from = Turn(bearing.angle_right - view.angle_right + kAngleSlack);
    if (from + Turn(bearing.angle_left - bearing.angle_right) > span + 2.0 * kAngleSlack) return false;
  }
  return true;
}

void Tracker::SetSources(const std::vector<std::string>& sources, const std::vector<std::string>& watch) {
  const auto listed = [&](const std::string& source) {
    return std::find(sources.begin(), sources.end(), source) != sources.end() ||
           std::find(watch.begin(), watch.end(), source) != watch.end();
  };
  for (const std::string& source : sources) sensors_[source];
  for (const std::string& source : watch) sensors_[source];
  for (auto it = sensors_.begin(); it != sensors_.end();) it = listed(it->first) ? ++it : sensors_.erase(it);
  sources_ = sources;
  watch_ = watch;
}

void Tracker::OnPose(const Pose& pose, double now) {
  if (!std::isfinite(pose.stamp) || !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.heading) ||
      !std::isfinite(pose.accuracy) || !std::isfinite(pose.heading_accuracy)) {
    return;
  }
  if (!poses_.empty() && pose.stamp <= poses_.back().stamp) {
    // A pose from the past (another clock, a restart of the localization) starts the history over.
    if (pose.stamp < poses_.back().stamp - config_.pose_keep) poses_.clear();
    else return;
  }
  poses_.push_back(pose);
  pose_at_ = now;
  while (!poses_.empty() && poses_.front().stamp < pose.stamp - config_.pose_keep) poses_.pop_front();
}

bool Tracker::PoseAt(double stamp, Pose* pose) const {
  if (poses_.empty()) return false;
  if (stamp >= poses_.back().stamp) {
    if (stamp - poses_.back().stamp > config_.pose_gap) return false;
    *pose = poses_.back();
    return true;
  }
  if (stamp <= poses_.front().stamp) {
    if (poses_.front().stamp - stamp > config_.pose_gap) return false;
    *pose = poses_.front();
    return true;
  }
  const auto after = std::lower_bound(poses_.begin(), poses_.end(), stamp,
                                      [](const Pose& p, double t) { return p.stamp < t; });
  const Pose& b = *after;
  const Pose& a = *(after - 1);
  if (std::min(stamp - a.stamp, b.stamp - stamp) > config_.pose_gap) return false;
  const double f = (stamp - a.stamp) / (b.stamp - a.stamp);
  *pose = {stamp, Interpolate(a.x, b.x, f), Interpolate(a.y, b.y, f), InterpolateAngle(a.heading, b.heading, f),
           std::max(a.accuracy, b.accuracy), std::max(a.heading_accuracy, b.heading_accuracy)};
  return true;
}

// A find of any kind at the place of a person or animal the sensor looks at keeps that track: a model that sees only
// legs from close by must not end it. A thing known by its shape alone does so only once it stops the mower itself: a
// bush must not hold the place a person left.
bool Tracker::Compatible(Kind track, Kind find) const {
  if (track == find) return true;
  if (track == Kind::kUnknown || find == Kind::kUnknown) return config_.unknown_stops;
  return Living(track);
}

double Tracker::MinScore(Kind kind) const {
  switch (kind) {
    case Kind::kPerson:
      return config_.min_score_person;
    case Kind::kAnimal:
      return config_.min_score_animal;
    case Kind::kObject:
      return config_.min_score_object;
    case Kind::kUnknown:
      break;
  }
  return 0.0;
}

void Tracker::Update(Track& track, const Find& find, const Frame& frame, double now, double fx, double fy,
                     double cxx, double cxy, double cyy) {
  const double speed = Living(track.kind) || Living(find.kind) ? config_.living_speed : config_.object_speed;
  const double moved = speed * std::max(0.0, now - track.seen_at);
  const Fused fused = Fuse({track.x, track.y, track.cov_xx + moved * moved, track.cov_xy, track.cov_yy + moved * moved},
                           {fx, fy, cxx, cxy, cyy}, std::numeric_limits<double>::infinity());
  track.x = fused.spot.x;
  track.y = fused.spot.y;
  track.cov_xx = fused.spot.cov_xx;
  track.cov_xy = fused.spot.cov_xy;
  track.cov_yy = fused.spot.cov_yy;
  track.find_sigma = LargerSigma(find.cov_xx, find.cov_xy, find.cov_yy);
  const bool moving = Living(track.kind) || Living(find.kind);
  // A cut find never makes a thing smaller.
  track.radius = moving ? find.radius
                 : find.cut_bottom ? std::max(track.radius, find.radius)
                                   : 0.5 * (track.radius + find.radius);
  if (std::isfinite(find.height)) {
    track.height = moving || !std::isfinite(track.height) ? find.height : 0.5 * (track.height + find.height);
  }
  // A weak find says only that it is still there, not what it is.
  const bool sure = find.score >= MinScore(find.kind);
  if (sure && Rank(find.kind) > Rank(track.kind)) {
    track.kind = find.kind;
    track.class_name = find.class_name;
    track.score = find.score;
  } else if (sure && find.kind == track.kind && find.score > track.score) {
    track.class_name = find.class_name;
    track.score = find.score;
  }
  track.last_seen = frame.stamp;
  track.seen_at = now;
  track.free_since = -1.0;
  track.passed_at = -1.0;
  track.in_view = true;
  track.viewed_by = frame.source;
  track.viewed_at = now;
  track.window.push_back(true);
  while (static_cast<int>(track.window.size()) > config_.confirm_frames) track.window.pop_front();
  Shoot(track, find, frame);
}

void Tracker::Blind(Sensor& sensor, const std::string& source, const std::string& reason) {
  sensor.sight = false;
  sensor.reason = reason;
  for (auto& [id, track] : tracks_) {
    if (track.viewed_by == source) track.free_since = -1.0;
  }
}

void Tracker::Shoot(Track& track, const Find& find, const Frame& frame) const {
  track.source = frame.source;
  if (find.box_w <= 0.0 || find.box_h <= 0.0) return;
  track.shots.push_back({frame.source, frame.stamp, find.box_x, find.box_y, find.box_w, find.box_h});
  while (track.shots.size() > config_.shots) track.shots.pop_front();
}

FrameResult Tracker::OnFrame(const Frame& frame, double now) {
  FrameResult result;
  const auto sensor = sensors_.find(frame.source);
  if (sensor == sensors_.end()) return result;
  sensor->second.heard = true;
  sensor->second.last = now;
  if (!frame.sight) {
    Blind(sensor->second, frame.source, frame.reason);
    return result;
  }
  if (!Readable(frame)) {
    Blind(sensor->second, frame.source, "NO_SIGNAL");
    result.unreadable = true;
    return result;
  }
  if (!poses_.empty() && poses_.back().stamp - frame.stamp > config_.stale) {
    Blind(sensor->second, frame.source, "NO_SIGNAL");
    result.late = true;
    return result;
  }
  Pose pose;
  if (!PoseAt(frame.stamp, &pose)) {
    // A frame that cannot be put into the map sees nothing: the picture is there, the pose is not.
    Blind(sensor->second, frame.source, "NO_POSE");
    result.no_pose = true;
    return result;
  }
  sensor->second.sight = true;
  sensor->second.reason.clear();
  if (std::any_of(frame.unplaced.begin(), frame.unplaced.end(), [](const Bearing& b) { return Living(b.kind); })) {
    sensor->second.doubt_at = now;
  }
  result.used = true;
  const double c = std::cos(pose.heading), s = std::sin(pose.heading);
  // An error of the position moves the mower and what it saw alike: beyond pose_spread_max a track would never lie
  // surely within the view and never be seen free.
  const double accuracy = std::min(pose.accuracy, config_.pose_spread_max);
  const double accuracy2 = accuracy * accuracy;

  // The finds that count, best first, in the map.
  struct Mapped {
    const Find* find;
    double x, y, cxx, cxy, cyy;
    // A person or animal below the score that stops: it only slows the mower and keeps the tracks there.
    bool weak;
    // Weak, and no weak find that moved no track lay there lately: it may be a person who walked there.
    bool fresh;
  };
  std::vector<Find> reaching;
  reaching.reserve(frame.finds.size());
  for (Find find : frame.finds) {
    find.radius = std::max(0.0, find.radius);
    reaching.push_back(Reaching(find, frame.view));
  }
  while (!loose_.empty() && now - loose_.front().at > config_.weak_memory) loose_.pop_front();
  std::vector<Mapped> finds;
  for (const Find& find : reaching) {
    const bool weak = find.score < MinScore(find.kind);
    if (weak && !Living(find.kind)) continue;
    // The error of the heading moves a find by its distance from base_link times that angle.
    const double turned = pose.heading_accuracy * std::hypot(find.x, find.y);
    const double spread2 = accuracy2 + turned * turned;
    finds.push_back({&find, pose.x + c * find.x - s * find.y, pose.y + s * find.x + c * find.y,
                     c * c * find.cov_xx - 2.0 * c * s * find.cov_xy + s * s * find.cov_yy + spread2,
                     c * s * (find.cov_xx - find.cov_yy) + (c * c - s * s) * find.cov_xy,
                     s * s * find.cov_xx + 2.0 * c * s * find.cov_xy + c * c * find.cov_yy + spread2, weak,
                     false});
    if (!weak) continue;
    finds.back().fresh = std::none_of(loose_.begin(), loose_.end(), [&](const LooseFind& loose) {
      return std::hypot(loose.x - finds.back().x, loose.y - finds.back().y) <= config_.weak_place;
    });
    Track seen;
    seen.kind = find.kind;
    seen.confirmed = true;
    seen.x = finds.back().x;
    seen.y = finds.back().y;
    seen.cov_xx = finds.back().cxx;
    seen.cov_xy = finds.back().cxy;
    seen.cov_yy = finds.back().cyy;
    seen.radius = find.radius;
    const TrackView view = ViewFrom(seen, pose);
    if (view.zone != Zone::kNone || view.zone_behind != Zone::kNone) sensor->second.doubt_at = now;
  }
  // Persons first, then animals, each by score: a surer find of a thing must not take the track of a person. The weak
  // ones last: they hold what the others left.
  std::stable_sort(finds.begin(), finds.end(), [](const Mapped& a, const Mapped& b) {
    if (a.weak != b.weak) return b.weak;
    const int ra = Rank(a.find->kind);
    const int rb = Rank(b.find->kind);
    return ra != rb ? ra > rb : a.find->score > b.find->score;
  });

  // The distance of a find to a track, infinite beyond its gate.
  const auto apart = [&](const Track& track, const Mapped& mapped) {
    const double speed = Living(track.kind) || Living(mapped.find->kind) ? config_.living_speed : config_.object_speed;
    const double moved = speed * std::max(0.0, now - track.seen_at);
    const double spread = LargerSigma(track.cov_xx, track.cov_xy, track.cov_yy) + moved +
                          LargerSigma(mapped.cxx, mapped.cxy, mapped.cyy);
    const double gate = std::min(config_.match_max, config_.match_distance + 2.0 * spread);
    const double distance = std::hypot(track.x - mapped.x, track.y - mapped.y);
    return distance <= gate ? distance : std::numeric_limits<double>::infinity();
  };

  // Whether a weak find holds the track: at its place, however long nothing found it. Farther off it may be anything.
  const auto holds = [&](const Track& track, const Mapped& mapped) {
    return mapped.weak && std::hypot(track.x - mapped.x, track.y - mapped.y) <= config_.match_distance;
  };
  // A person or animal seen as a weak find at its place, or toward it without a place: a sure find farther off is
  // another one.
  const auto stays = [&](const Track& track, const Mapped& sure) {
    if (!track.confirmed || !Living(track.kind)) return false;
    if (std::hypot(track.x - sure.x, track.y - sure.y) <= config_.match_distance) return false;
    const double tx = track.x - pose.x, ty = track.y - pose.y;
    return std::any_of(finds.begin(), finds.end(),
                       [&](const Mapped& mapped) {
                         return mapped.fresh && holds(track, mapped) && Compatible(track.kind, mapped.find->kind);
                       }) ||
           std::any_of(frame.unplaced.begin(), frame.unplaced.end(), [&](const Bearing& bearing) {
             return Compatible(track.kind, bearing.kind) &&
                    Toward(frame.view, bearing, c * tx + s * ty, -s * tx + c * ty, track.radius);
           });
  };

  // m around a track that have to be in view for a look at its place. What the pose added beyond pose_spread_free would
  // keep a track near the mower from ever being seen free.
  const auto room = [&](const Track& track) {
    const double sigma = std::min(LargerSigma(track.cov_xx, track.cov_xy, track.cov_yy),
                                  std::hypot(track.find_sigma, config_.pose_spread_free));
    return track.radius + config_.view_margin + 2.0 * sigma;
  };
  // Whether the sensor cannot tell that the place of the track is free: beside the view or too near for it, or only
  // partly in it and nothing found there for as long as a free place needs.
  const auto hidden = [&](const Track& track, double bx, double by) {
    if (!Facing(frame.view, bx, by) || TooNear(frame.view, bx, by)) return true;
    return now - track.seen_at > config_.free_seen && !Inside(frame.view, bx, by, room(track));
  };

  std::vector<uint32_t> matched;
  for (const Mapped& mapped : finds) {
    if (mapped.weak) break;
    // The nearest track of the find's own kind within its gate, else the nearest other compatible one: a thing next
    // to a person must not take the person's track and leave the person to start a second one.
    Track* best = nullptr;
    bool best_same = false;
    double best_distance = std::numeric_limits<double>::infinity();
    // Persons and animals beside the view this find may have been.
    std::vector<Track*> passed;
    for (auto& [id, track] : tracks_) {
      if (!Compatible(track.kind, mapped.find->kind)) continue;
      if (std::find(matched.begin(), matched.end(), id) != matched.end()) continue;
      const bool same = track.kind == mapped.find->kind;
      // A hidden person or animal is still there, whatever else the sensor finds near it: another one too, only a find
      // at its very place is the same.
      const double tx = track.x - pose.x, ty = track.y - pose.y;
      const bool there = same && std::hypot(track.x - mapped.x, track.y - mapped.y) <= config_.match_distance;
      const double bx = c * tx + s * ty, by = -s * tx + c * ty;
      const double distance = apart(track, mapped);
      if (Living(track.kind) && hidden(track, bx, by)) {
        if (same && std::isfinite(distance)) passed.push_back(&track);
        if (!there) continue;
      }
      if (stays(track, mapped)) continue;
      if (std::isfinite(distance) && ((same && !best_same) || (same == best_same && distance < best_distance))) {
        best = &track;
        best_same = same;
        best_distance = distance;
      }
    }
    for (Track* track : passed) {
      // One that was there beside them already is somebody else.
      if (track != best && !(best && best->first_seen <= track->last_seen)) track->passed_at = now;
    }
    if (!best) {
      Track track;
      track.id = next_id_++;
      track.kind = mapped.find->kind;
      track.first_seen = frame.stamp;
      track.last_seen = frame.stamp;
      track.seen_at = now;
      track.x = mapped.x;
      track.y = mapped.y;
      track.cov_xx = mapped.cxx;
      track.cov_xy = mapped.cxy;
      track.cov_yy = mapped.cyy;
      track.find_sigma = LargerSigma(mapped.find->cov_xx, mapped.find->cov_xy, mapped.find->cov_yy);
      track.radius = mapped.find->radius;
      track.height = mapped.find->height;
      track.class_name = mapped.find->class_name;
      track.score = mapped.find->score;
      track.in_view = true;
      track.viewed_by = frame.source;
      track.viewed_at = now;
      track.window.push_back(true);
      Shoot(track, *mapped.find, frame);
      if (config_.confirm_hits <= 1) {
        track.confirmed = true;
        result.confirmed.push_back(track.id);
      }
      matched.push_back(track.id);
      tracks_.emplace(track.id, std::move(track));
      continue;
    }
    const bool was_confirmed = best->confirmed;
    Update(*best, *mapped.find, frame, now, mapped.x, mapped.y, mapped.cxx, mapped.cxy, mapped.cyy);
    matched.push_back(best->id);
    if (!was_confirmed && std::count(best->window.begin(), best->window.end(), true) >= config_.confirm_hits) {
      best->confirmed = true;
      result.confirmed.push_back(best->id);
    }
  }

  // Each person or animal left moves with the weak find nearest to it at its place. Then those in view that found none
  // there take one as far off as they may have walked, if it is fresh and no other track follows it. A weak find starts
  // and confirms nothing.
  std::vector<const Mapped*> followed;
  for (const bool walked : {false, true}) {
    for (auto& [id, track] : tracks_) {
      if (!track.confirmed || !Living(track.kind)) continue;
      if (std::find(matched.begin(), matched.end(), id) != matched.end()) continue;
      const double tx = track.x - pose.x, ty = track.y - pose.y;
      const bool facing = Facing(frame.view, c * tx + s * ty, -s * tx + c * ty);
      const double walk = config_.living_speed * std::clamp(now - track.seen_at, 0.0, config_.weak_walk);
      const Mapped* nearest = nullptr;
      double least = std::numeric_limits<double>::infinity();
      for (const Mapped& mapped : finds) {
        if (!mapped.weak || !Compatible(track.kind, mapped.find->kind)) continue;
        if (!facing && (walked || track.kind != mapped.find->kind)) continue;
        const bool taken = std::find(followed.begin(), followed.end(), &mapped) != followed.end();
        if (walked && (taken || !mapped.fresh)) continue;
        const double distance = std::hypot(track.x - mapped.x, track.y - mapped.y);
        if (distance > config_.match_distance + (walked ? walk : 0.0) || distance >= least) continue;
        nearest = &mapped;
        least = distance;
      }
      if (!nearest) continue;
      Update(track, *nearest->find, frame, now, nearest->x, nearest->y, nearest->cxx, nearest->cxy, nearest->cyy);
      matched.push_back(id);
      followed.push_back(nearest);
    }
  }
  // A second box on a person found with this frame is no thing beside them.
  for (const Mapped& mapped : finds) {
    if (!mapped.weak || std::find(followed.begin(), followed.end(), &mapped) != followed.end()) continue;
    const bool on_track = std::any_of(matched.begin(), matched.end(), [&](uint32_t id) {
      const Track& track = tracks_.at(id);
      return Living(track.kind) && holds(track, mapped);
    });
    if (!on_track) loose_.push_back({now, mapped.x, mapped.y});
  }

  // The tracks this frame did not find: a miss where their place was in view.
  ViewSector by_shape = frame.view;
  by_shape.range_max = std::min(by_shape.range_max, by_shape.shape_range);
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    Track& track = it->second;
    if (std::find(matched.begin(), matched.end(), track.id) != matched.end()) {
      ++it;
      continue;
    }
    const double dx = track.x - pose.x, dy = track.y - pose.y;
    const ViewSector& looked = track.kind == Kind::kUnknown ? by_shape : frame.view;
    const double bx = c * dx + s * dy, by = -s * dx + c * dy;
    const bool toward = std::any_of(frame.unplaced.begin(), frame.unplaced.end(), [&](const Bearing& bearing) {
      return Compatible(track.kind, bearing.kind) && Toward(frame.view, bearing, bx, by, room(track));
    });
    if (toward) track.passed_at = -1.0;
    if (!Inside(looked, bx, by, room(track))) {
      if (track.viewed_by.empty() || track.viewed_by == frame.source) {
        track.in_view = false;
        track.free_since = -1.0;
        track.viewed_by.clear();
      }
      ++it;
      continue;
    }
    track.in_view = true;
    track.viewed_by = frame.source;
    track.viewed_at = now;
    // Seen there without a place or as a weak find, as far as the sensor can tell: no find and no miss.
    if (toward ||
        std::any_of(finds.begin(), finds.end(), [&](const Mapped& mapped) { return holds(track, mapped); })) {
      track.free_since = -1.0;
      ++it;
      continue;
    }
    track.window.push_back(false);
    while (static_cast<int>(track.window.size()) > config_.confirm_frames) track.window.pop_front();
    // Seen free counts over frames in a row: after a gap as long as a sensor without sight it starts over.
    if (track.free_since < 0.0 || now - track.free_last > config_.stale) track.free_since = now;
    track.free_last = now;
    const auto misses = std::count(track.window.begin(), track.window.end(), false);
    const bool hopeless = !track.confirmed && misses > config_.confirm_frames - config_.confirm_hits;
    const bool seen_free = track.confirmed && misses == static_cast<long>(track.window.size()) &&
                           now - track.free_since >= config_.free_seen;
    if (hopeless || seen_free) {
      result.ended.push_back(track.id);
      it = tracks_.erase(it);
    } else {
      ++it;
    }
  }
  return result;
}

std::vector<uint32_t> Tracker::TakeOver(const Tracker& from) {
  std::vector<uint32_t> taken;
  if (poses_.empty() || from.poses_.empty()) return taken;
  const Pose& here = poses_.back();
  const Pose& there = from.poses_.back();
  const double turn = here.heading - there.heading;
  const double c = std::cos(turn), s = std::sin(turn);
  for (const auto& [id, theirs] : from.tracks_) {
    if (!theirs.confirmed) continue;
    Track track = theirs;
    const double dx = theirs.x - there.x, dy = theirs.y - there.y;
    track.x = here.x + c * dx - s * dy;
    track.y = here.y + s * dx + c * dy;
    track.cov_xx = c * c * theirs.cov_xx - 2.0 * c * s * theirs.cov_xy + s * s * theirs.cov_yy;
    track.cov_xy = c * s * (theirs.cov_xx - theirs.cov_yy) + (c * c - s * s) * theirs.cov_xy;
    track.cov_yy = s * s * theirs.cov_xx + 2.0 * c * s * theirs.cov_xy + c * c * theirs.cov_yy;
    const bool known = std::any_of(tracks_.begin(), tracks_.end(), [&](const auto& own) {
      return own.second.confirmed && own.second.kind == track.kind &&
             std::hypot(own.second.x - track.x, own.second.y - track.y) <= config_.match_distance;
    });
    if (known) continue;
    track.id = next_id_++;
    taken.push_back(track.id);
    tracks_[track.id] = std::move(track);
  }
  return taken;
}

std::vector<uint32_t> Tracker::Tick(double now) {
  std::vector<uint32_t> ended;
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    Track& track = it->second;
    const double limit = track.confirmed ? config_.track_timeout : config_.candidate_timeout;
    const TrackView view = poses_.empty() ? TrackView() : ViewFrom(track, poses_.back());
    track.stopping = track.confirmed && view.zone == Zone::kStop;
    track.stopping_behind = track.confirmed && view.zone_behind == Zone::kStop;
    const bool passed = track.passed_at >= 0.0 && now - track.passed_at > config_.passed_timeout;
    if (passed || (now - track.seen_at > limit && !track.stopping && !track.stopping_behind)) {
      ended.push_back(it->first);
      it = tracks_.erase(it);
    } else {
      ++it;
    }
  }
  return ended;
}

TrackView Tracker::ViewFrom(const Track& track, const Pose& pose) const {
  const double c = std::cos(pose.heading), s = std::sin(pose.heading);
  const double dx = track.x - pose.x, dy = track.y - pose.y;
  const double bx = c * dx + s * dy, by = -s * dx + c * dy;
  TrackView view;
  view.track = &track;
  view.sigma = LargerSigma(track.cov_xx, track.cov_xy, track.cov_yy);
  const double reach = track.radius + config_.zone_sigma * view.sigma;
  view.ahead = bx - reach - body_.front;
  view.behind = -bx - reach - body_.rear;
  view.aside = by;
  if (!track.confirmed) return view;
  view.zone = ZoneAt(track.kind, bx, by, body_.front, body_.rear, reach, track.stopping);
  // Behind: the same zones with the back as the nose.
  view.zone_behind = ZoneAt(track.kind, -bx, by, body_.rear, body_.front, reach, track.stopping_behind);
  view.in_way = track.kind == Kind::kUnknown && !config_.unknown_stops &&
                ZoneAt(Kind::kObject, bx, by, body_.front, body_.rear, reach, false) == Zone::kStop;
  return view;
}

Zone Tracker::ZoneAt(Kind kind, double bx, double by, double front, double rear, double reach, bool stopping) const {
  const double ahead = bx - reach - front;
  const double release = stopping ? config_.zone_release : 0.0;
  // How far the thing stays off the body sideways, and whether any of it is level with the body or ahead.
  const double beside = std::abs(by) - reach - body_.half_width;
  const bool not_behind = bx + reach >= -rear;
  if (Living(kind)) {
    const double off_x = std::max({-rear - bx, 0.0, bx - front});
    const double off_y = std::max(std::abs(by) - body_.half_width, 0.0);
    const bool around = std::hypot(off_x, off_y) - reach < config_.stop_living_around + release;
    const bool corridor = not_behind && beside <= config_.stop_living_margin;
    // One that stops the mower holds it while it stays in its way within the slow zone.
    const double stop_ahead =
        stopping ? std::max(config_.stop_living_ahead + release, config_.slow_ahead) : config_.stop_living_ahead;
    if (around || (not_behind && beside <= config_.stop_living_margin + release && ahead <= stop_ahead)) {
      return Zone::kStop;
    }
    if (corridor && ahead <= config_.slow_ahead) return Zone::kSlow;
  } else if (kind == Kind::kObject || config_.unknown_stops) {
    if (not_behind && beside <= config_.stop_object_margin + release && ahead <= config_.stop_object_ahead + release) {
      return Zone::kStop;
    }
  }
  return Zone::kNone;
}

const Track* Tracker::TrackOf(uint32_t id) const {
  const auto it = tracks_.find(id);
  return it == tracks_.end() ? nullptr : &it->second;
}

bool Tracker::FirstBlind(const std::vector<std::string>& sources, double stale, double now, std::string* source,
                         std::string* reason) const {
  bool blind = false;
  for (const std::string& name : sources) {
    const auto sensor = sensors_.find(name);
    const bool fresh = sensor != sensors_.end() && sensor->second.heard && now - sensor->second.last <= stale;
    if (fresh && sensor->second.sight) continue;
    const std::string why = fresh ? sensor->second.reason : "NO_SIGNAL";
    if (blind && why == "NO_POSE") continue;
    blind = true;
    *source = name;
    *reason = why;
    // A sensor that runs and only lacks the pose is told after one that does not.
    if (why != "NO_POSE") break;
  }
  return blind;
}

Status Tracker::StatusAt(double now) const {
  Status status;
  status.sight = !FirstBlind(sources_, config_.stale, now, &status.source, &status.reason);
  status.watch_sight = !FirstBlind(watch_, config_.watch_stale, now, &status.watch_source, &status.watch_reason);
  // The zones need the body and a recent pose.
  const auto zones = [&](const std::vector<std::string>& sources, bool* sight, std::string* reason) {
    if (!*sight || sources.empty()) return;
    if (!body_known_) {
      *sight = false;
      *reason = "NOT_SET_UP";
    } else if (poses_.empty() || now - pose_at_ > config_.stale) {
      *sight = false;
      *reason = "NO_POSE";
    }
  };
  zones(sources_, &status.sight, &status.reason);
  zones(watch_, &status.watch_sight, &status.watch_reason);
  // Where a person or animal without a place is, nobody knows: slow wherever the mower goes. A weak one slows it as
  // long, once it lay in a zone.
  for (const auto& [name, sensor] : sensors_) {
    if (sensor.doubt_at >= 0.0 && now - sensor.doubt_at <= config_.stale) status.slow = true;
  }
  if (poses_.empty()) return status;
  double stop_ahead = std::numeric_limits<double>::infinity();
  for (const auto& [id, track] : tracks_) {
    TrackView view = ViewFrom(track, poses_.back());
    view.in_view = track.in_view && now - track.viewed_at <= kViewKept;
    status.tracks.push_back(view);
    if (view.zone == Zone::kSlow) status.slow = true;
    if (view.zone == Zone::kStop && view.ahead < stop_ahead) {
      stop_ahead = view.ahead;
      status.stop = true;
      status.stop_id = id;
      status.stop_kind = track.kind;
    }
  }
  return status;
}

}  // namespace mowbite_obstacles
