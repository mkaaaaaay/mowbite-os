#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <utility>

#include "mowbite_api/catalog.h"
#include "mowbite_logic/obstacle_part.h"

namespace mowbite_logic {

namespace {

constexpr int kZoneSlow = 1;
constexpr int kZoneStop = 2;
constexpr int kModeAvoid = 3;

// PERSON before ANIMAL before OBJECT before UNKNOWN.
int Weight(const std::string& kind) {
  if (kind == "PERSON") return 3;
  if (kind == "ANIMAL") return 2;
  if (kind == "OBJECT") return 1;
  return 0;
}

Reason ObstacleWhy(const std::string& worst_kind) {
  const std::string kind = worst_kind.empty() ? "UNKNOWN" : worst_kind;
  return Reason("OBSTACLE", "An obstacle is in the way (" + kind + ")").With("kind", kind);
}

// m between the places of the trail, and how many it keeps.
constexpr double kTrailStep = 0.02;
constexpr size_t kTrailPlaces = 32;

bool Bumped(const AvoidCircle& circle) {
  return circle.track_id == 0;
}

// Made ahead around a thing that one of added is made for now, under whatever number it is tracked.
bool MadeAnew(const AvoidCircle& circle, const std::vector<AvoidCircle>& added) {
  return circle.ahead && std::any_of(added.begin(), added.end(),
                                     [&circle](const AvoidCircle& a) { return a.track_id == circle.follows; });
}

// Whether the numbers of a track can be used.
bool Finite(const ObstacleTrackSample& track) {
  return std::isfinite(track.ahead) && std::isfinite(track.behind) && std::isfinite(track.x) && std::isfinite(track.y) &&
         std::isfinite(track.radius) && std::isfinite(track.sigma);
}

}  // namespace

Ring KeepOutRing(const AvoidCircle& circle, bool inner) {
  Ring ring;
  const double step = 2.0 * M_PI / kKeepOutCorners;
  const double reach = (inner ? circle.pass_r : circle.r) / std::cos(step / 2.0);
  for (int i = 0; i < kKeepOutCorners; ++i) {
    ring.push_back({circle.x + reach * std::cos(i * step), circle.y + reach * std::sin(i * step)});
  }
  return ring;
}

json KeepOutMessage(const std::vector<AvoidCircle>& circles, double wall_offset) {
  const auto mm = [](double m) { return std::round(m * 1000.0) / 1000.0; };
  json list = json::array();
  for (const AvoidCircle& circle : circles) {
    json entry = {{"x", mm(circle.x)},
                  {"y", mm(circle.y)},
                  {"r", mm(circle.r)},
                  {"source", Bumped(circle) ? "bumper" : "vision"},
                  {"since", std::llround(circle.since + wall_offset)}};
    if (!Bumped(circle)) entry["track_id"] = circle.track_id;
    list.push_back(std::move(entry));
  }
  return {{"circles", std::move(list)}};
}

void ObstaclePart::SetMode(int setting, int mode_max) {
  setting_ = setting;
  mode_max_ = mode_max;
  if (!Armed()) {
    hold_ = false;
    free_since_.reset();
    waived_.clear();
    standing_.clear();
    seen_.clear();
  }
  if (mode() < kModeAvoid) ClearSeen();
}

int ObstaclePart::mode() const {
  return mowbite_api::EffectiveObstacleMode(setting_, mode_max_);
}

std::vector<const ObstacleTrackSample*> ObstaclePart::Holders(const ObstacleSample& sample) const {
  std::vector<const ObstacleTrackSample*> holders;
  for (const auto& track : sample.tracks) {
    if (!track.confirmed || (reverse_ ? track.zone_behind : track.zone) != kZoneStop) continue;
    if (living_only_ && Weight(track.kind) < Weight("ANIMAL")) continue;
    if (waived_.count(track.id) && !track.in_view) continue;
    if (CircleOf(track)) continue;
    holders.push_back(&track);
  }
  return holders;
}

void ObstaclePart::Note(uint32_t id, const std::string& action) {
  if (noted_.insert({id, action}).second) notes_.push_back(ObstacleNote{id, action, 0.0, 0.0, "", ""});
}

bool ObstaclePart::Belongs(const ObstacleTrackSample& track, const AvoidCircle& circle) const {
  return track.kind == "OBJECT" && track.confirmed &&
         std::hypot(track.x - circle.x, track.y - circle.y) + track.radius <=
             circle.r - config_.avoid_clearance + config_.avoid_still;
}

bool ObstaclePart::Covers(const ObstacleTrackSample& track, const AvoidCircle& circle) const {
  if (!Belongs(track, circle)) return false;
  if (!circle.ahead) return true;
  // Placed from far off: what the sensors tell of it nearer by counts. A way around it keeps the clearance but
  // kAheadSpare, a lane passes it with half of its own at least.
  const double reach = std::hypot(track.x - circle.x, track.y - circle.y) + track.radius;
  if (on_way_ || circle.way) {
    return reach + config_.avoid_sigma * track.sigma <= circle.r - config_.avoid_clearance + kAheadSpare;
  }
  return reach <= circle.pass_r - config_.avoid_pass_clearance / 2.0;
}

const AvoidCircle* ObstaclePart::CircleOf(const ObstacleTrackSample& track) const {
  for (const auto& circle : circles_) {
    if (Covers(track, circle)) return &circle;
  }
  return nullptr;
}

void ObstaclePart::DropCircle(size_t index) {
  // Its entry in the list loses the circle; one of the bumper has none.
  if (!Bumped(circles_[index])) notes_.push_back(ObstacleNote{circles_[index].track_id, "avoided", 0.0, 0.0, "", ""});
  circles_.erase(circles_.begin() + static_cast<std::ptrdiff_t>(index));
  circles_changed_ = true;
}

void ObstaclePart::ClearCircles() {
  while (!circles_.empty()) DropCircle(circles_.size() - 1);
  hit_.reset();
}

void ObstaclePart::ClearSeen() {
  for (size_t i = circles_.size(); i-- > 0;) {
    if (!Bumped(circles_[i])) DropCircle(i);
  }
}

bool ObstaclePart::HasBumped() const {
  return std::any_of(circles_.begin(), circles_.end(), Bumped);
}

bool ObstaclePart::DropBumped() {
  const bool had = HasBumped() || hit_;
  for (size_t i = circles_.size(); i-- > 0;) {
    if (Bumped(circles_[i])) DropCircle(i);
  }
  hit_.reset();
  return had;
}

void ObstaclePart::OnGoodPose(double x, double y, double heading) {
  here_ = Stand{x, y, heading};
  if (!trail_.empty() && std::hypot(x - trail_.back().x, y - trail_.back().y) < kTrailStep) return;
  trail_.push_back(*here_);
  if (trail_.size() > kTrailPlaces) trail_.pop_front();
}

void ObstaclePart::TrailLost() {
  here_.reset();
  trail_.clear();
}

bool ObstaclePart::TravelsForwards() const {
  if (!here_) return false;
  // The nearest place far enough back: on an arc its direction stays close to the heading.
  for (auto place = trail_.rbegin(); place != trail_.rend(); ++place) {
    const double dx = here_->x - place->x;
    const double dy = here_->y - place->y;
    if (std::hypot(dx, dy) < config_.bump_travel) continue;
    const double off = std::remainder(std::atan2(dy, dx) - here_->heading, 2.0 * M_PI);
    return std::abs(off) <= config_.bump_angle;
  }
  return false;
}

bool ObstaclePart::OnBump(double now_s) {
  if (!(reach_ > 0.0) || !(width_ > 0.0) || !TravelsForwards()) return false;
  hit_ = Hit{*here_, now_s};
  return true;
}

std::optional<AvoidCircle> ObstaclePart::TakeBumped(double now_s) {
  if (!hit_ || now_s - hit_->time < config_.bump_settle) return std::nullopt;
  const Hit hit = *std::exchange(hit_, std::nullopt);
  // Where it stands now, unless it was moved since or has no good pose.
  const bool near = here_ && std::hypot(here_->x - hit.at.x, here_->y - hit.at.y) <= config_.bump_drift;
  const Stand& at = near ? *here_ : hit.at;
  AvoidCircle circle;
  circle.pass_r = width_ / 2.0;
  circle.r = circle.pass_r + config_.avoid_clearance;
  const double ahead = reach_ + config_.bump_gap + circle.pass_r;
  circle.x = at.x + ahead * std::cos(at.heading);
  circle.y = at.y + ahead * std::sin(at.heading);
  circle.since = hit.time;
  if (static_cast<size_t>(std::count_if(circles_.begin(), circles_.end(), Bumped)) >= kBumpMax) {
    DropCircle(static_cast<size_t>(std::find_if(circles_.begin(), circles_.end(), Bumped) - circles_.begin()));
  }
  circles_.push_back(circle);
  circles_changed_ = true;
  return circle;
}

void ObstaclePart::OnStatus(const ObstacleSample& sample, double now_s, bool driving) {
  const bool after_gap = !last_at_ || now_s - *last_at_ > config_.stale;
  // A circle goes once the track in it ended in view (its place seen free) while the sensors see and the status before
  // was fresh; else it stays without one. A confirmed object inside a circle without a track is its track from then
  // on.
  const bool sees_free = sample.sight && std::all_of(sample.tracks.begin(), sample.tracks.end(), Finite) &&
                         last_at_ && now_s - *last_at_ <= config_.stale;
  const auto find = [](const ObstacleSample& s, uint32_t id) {
    const auto it = std::find_if(s.tracks.begin(), s.tracks.end(), [id](const auto& t) { return t.id == id; });
    return it == s.tracks.end() ? nullptr : &*it;
  };
  for (size_t i = circles_.size(); i-- > 0;) {
    AvoidCircle& circle = circles_[i];
    if (circle.follows != 0 && !find(sample, circle.follows)) {
      const ObstacleTrackSample* before = find(last_, circle.follows);
      if (before && before->in_view && sees_free) {
        DropCircle(i);
        continue;
      }
      circle.follows = 0;
    }
  }
  for (const auto& track : sample.tracks) {
    for (auto& circle : circles_) {
      if (circle.follows == 0 && !Bumped(circle) && Belongs(track, circle)) circle.follows = track.id;
    }
  }
  last_ = sample;
  // A status with a track that cannot be read sees nothing free.
  if (!std::all_of(sample.tracks.begin(), sample.tracks.end(), Finite)) last_.sight = last_.watch_sight = false;
  last_at_ = now_s;
  // NO_SIGNAL is what a sensor nobody asks has as well.
  if (last_.watch_sight || last_.watch_reason != "NO_SIGNAL") {
    watch_missing_ = !last_.watch_sight && last_.watch_reason == "NOT_SET_UP";
  }
  fresh_ = true;
  // A waived thing counts again once a sensor sees it; forgotten tracks are forgotten here too.
  for (auto it = waived_.begin(); it != waived_.end();) {
    const auto track = std::find_if(sample.tracks.begin(), sample.tracks.end(),
                                    [&it](const ObstacleTrackSample& t) { return t.id == *it; });
    it = track == sample.tracks.end() || track->in_view ? waived_.erase(it) : std::next(it);
  }
  for (auto it = noted_.begin(); it != noted_.end();) {
    const bool kept = std::any_of(sample.tracks.begin(), sample.tracks.end(),
                                  [&it](const ObstacleTrackSample& t) { return t.id == it->first; });
    it = kept ? std::next(it) : noted_.erase(it);
  }
  slow_ = sample.slow || std::any_of(sample.tracks.begin(), sample.tracks.end(), [](const ObstacleTrackSample& t) {
           return t.confirmed && t.zone == kZoneSlow;
         });
  if (after_gap || !(last_.sight || last_.no_pose)) running_since_.reset();
  if (!running_since_ && (last_.sight || last_.no_pose)) running_since_ = now_s;
  // The sensors ahead see kBlindClear s on end only in statuses without a gap; seeing for less the blind time goes on.
  if (last_.sight) {
    if (after_gap) seeing_since_.reset();
    if (!seeing_since_) seeing_since_ = now_s;
    if (now_s - *seeing_since_ >= kBlindClear) {
      blind_since_.reset();
      blind_ = false;
    }
  } else {
    seeing_since_.reset();
    if (!blind_since_) blind_since_ = now_s;
    if (now_s - *blind_since_ >= kBlindSlowAfter) blind_ = true;
  }
  const auto holders = Holders(sample);
  if (driving && mode() >= 1) {
    for (const auto* track : holders) Note(track->id, Armed() ? "stopped" : "would_stop");
    if (Armed()) {
      for (const auto& track : sample.tracks) {
        if (track.confirmed && track.zone == kZoneSlow) Note(track.id, "slowed");
      }
    }
  }
  if (!Armed()) return;
  SeeStanding(after_gap, now_s);
  if (!holders.empty()) {
    if (!hold_) {
      hold_ = true;
      kind_.clear();
      near_ = false;
    }
    free_since_.reset();
    std::map<uint32_t, Standing> standing;
    for (const auto* track : holders) {
      // A distance that cannot be read counts as near.
      if (!((reverse_ ? track->behind : track->ahead) >= config_.near_ahead)) near_ = true;
      if (kind_.empty() || Weight(track->kind) > Weight(kind_)) kind_ = track->kind;
      // A thing that moved more than avoid_still stands anew from where it is now.
      const auto was = standing_.find(track->id);
      const bool still = was != standing_.end() &&
                         std::hypot(track->x - was->second.x, track->y - was->second.y) <= config_.avoid_still;
      const auto seen = was == standing_.end() ? seen_.find(track->id) : seen_.end();
      standing[track->id] = still                 ? was->second
                            : seen != seen_.end() ? seen->second
                                                  : Standing{track->x, track->y, now_s};
    }
    standing_ = std::move(standing);
    return;
  }
  if (!hold_) return;
  // Free counts only while the sensors that look the way the mower drives see.
  if (!(reverse_ ? last_.watch_sight : last_.sight)) {
    free_since_.reset();
    return;
  }
  if (!free_since_) free_since_ = now_s;
  if (now_s - *free_since_ >= (near_ ? config_.near_wait : config_.free_wait)) EndHold();
}

void ObstaclePart::SeeStanding(bool after_gap, double now_s) {
  if (after_gap || !last_.sight) seen_.clear();
  if (!last_.sight) return;
  std::map<uint32_t, Standing> seen;
  for (const auto& track : last_.tracks) {
    if (track.kind != "OBJECT" || !track.confirmed || !track.in_view) continue;
    const auto was = seen_.find(track.id);
    const bool still =
        was != seen_.end() && std::hypot(track.x - was->second.x, track.y - was->second.y) <= config_.avoid_still;
    seen[track.id] = still ? was->second : Standing{track.x, track.y, now_s};
  }
  seen_ = std::move(seen);
}

void ObstaclePart::Forget() {
  if (!last_at_) return;
  seen_.clear();
  last_ = ObstacleSample();
  last_at_.reset();
  fresh_ = slow_ = blind_ = false;
  blind_since_.reset();
  seeing_since_.reset();
  running_since_.reset();
  waived_.clear();
  noted_.clear();
  EndHold();
}

void ObstaclePart::TurnTo(bool reverse) {
  if (reverse == reverse_) return;
  SetMotion(reverse, true);
  EndHold();
  if (!last_at_) return;
  // The same status once more, for the other way; it gets no fresher by that.
  const bool fresh = fresh_;
  OnStatus(ObstacleSample(last_), *last_at_, false);
  fresh_ = fresh;
}

void ObstaclePart::EndHold() {
  hold_ = false;
  free_since_.reset();
  standing_.clear();
  avoid_refused_ = false;
}

void ObstaclePart::Tick(double now_s) {
  for (size_t i = circles_.size(); i-- > 0;) {
    if (!Bumped(circles_[i]) && now_s - circles_[i].since >= config_.avoid_keep) DropCircle(i);
  }
  if (mode() < 1) {
    expected_since_.reset();
  } else if (!expected_since_) {
    expected_since_ = now_s;
  }
  // No status counts as no sight, from the last one on (or since one was expected).
  if (const auto age = StatusAge(now_s); age && *age > config_.stale) {
    seeing_since_.reset();
    running_since_.reset();
    if (!blind_since_) blind_since_ = now_s - *age;
    if (now_s - *blind_since_ >= kBlindSlowAfter) blind_ = true;
  }
  if (!last_at_ || now_s - *last_at_ <= config_.stale) return;
  fresh_ = false;
  free_since_.reset();
}

std::optional<double> ObstaclePart::StatusAge(double now_s) const {
  if (!expected_since_ || mode() < 1) return std::nullopt;
  return now_s - (last_at_ ? std::max(*last_at_, *expected_since_) : *expected_since_);
}

std::string ObstaclePart::WatchReason() const {
  if (WatchSees()) return "";
  return fresh_ && !last_.watch_reason.empty() ? last_.watch_reason : "NO_SIGNAL";
}

std::string ObstaclePart::WatchSource() const {
  if (WatchSees()) return "";
  return fresh_ && !last_.watch_source.empty() ? last_.watch_source : watch_;
}

Reason ObstaclePart::Why() const {
  return ObstacleWhy(kind_);
}

bool ObstaclePart::Waive(bool act) {
  const auto holders = Holders(last_);
  const bool seen = std::any_of(holders.begin(), holders.end(), [](const auto* t) { return t->in_view; });
  // A stale status tells nothing of where they are now; without one of them there is nothing to ask it.
  if (!holders.empty() && (!fresh_ || seen)) return false;
  if (!act) return true;
  for (const auto* track : holders) waived_.insert(track->id);
  EndHold();
  return true;
}

std::vector<const ObstacleTrackSample*> ObstaclePart::StartHolders(bool objects) const {
  std::vector<const ObstacleTrackSample*> counted;
  if (!hold_) return counted;
  for (const auto* track : Holders(last_)) {
    if (objects || Weight(track->kind) >= Weight("ANIMAL")) counted.push_back(track);
  }
  return counted;
}

bool ObstaclePart::WaiveForStart(bool objects, bool act) {
  const auto counted = StartHolders(objects);
  const bool seen = std::any_of(counted.begin(), counted.end(), [](const auto* t) { return t->in_view; });
  if (!counted.empty() && (!fresh_ || seen)) return false;
  if (!act) return true;
  for (const auto* track : counted) waived_.insert(track->id);
  if (hold_ && Holders(last_).empty()) EndHold();
  return true;
}

Reason ObstaclePart::StartProblem(bool objects) const {
  std::string kind;
  for (const auto* track : StartHolders(objects)) {
    if (kind.empty() || Weight(track->kind) > Weight(kind)) kind = track->kind;
  }
  return kind.empty() ? Reason() : ObstacleWhy(kind);
}

Reason ObstaclePart::LetGoForStart(bool objects, bool act) {
  if (WaiveForStart(objects, act)) return {};
  return StartProblem(objects).WithMessage("An obstacle in view, or one the sensors report no more, is in the way");
}

std::vector<AvoidCircle> ObstaclePart::AvoidDue(double now_s) const {
  if (mode() < kModeAvoid || !hold_ || !fresh_ || avoid_refused_) return {};
  const auto holders = Holders(last_);
  std::vector<AvoidCircle> circles;
  for (const auto* track : holders) {
    // Only objects; a person, an animal, a thing of no kind or one whose numbers cannot be read is waited for.
    if (track->kind != "OBJECT" || !Finite(*track)) return {};
    const auto standing = standing_.find(track->id);
    if (standing == standing_.end() || now_s - standing->second.since < config_.avoid_wait) return {};
    circles.push_back(CircleFor(*track, now_s));
  }
  return circles;
}

AvoidCircle ObstaclePart::CircleFor(const ObstacleTrackSample& track, double now_s) const {
  // The way around keeps the clearance beyond the spread, a lane passing it the pass clearance with the spread in.
  const double around = track.radius + config_.avoid_sigma * track.sigma + config_.avoid_clearance;
  const double pass = track.radius + config_.avoid_pass_clearance;
  return {track.id, track.id, track.x, track.y, around, std::min(pass, around), now_s};
}

std::optional<std::vector<ObjectAhead>> ObstaclePart::ObjectsAhead() const {
  if (mode() < kModeAvoid || hold_ || !last_at_ || !fresh_ || !last_.sight || slow_ || blind_) return std::nullopt;
  std::vector<ObjectAhead> objects;
  for (const auto& track : last_.tracks) {
    if (track.kind != "OBJECT" || !Finite(track)) return std::nullopt;
    if (!track.confirmed || CircleOf(track)) continue;
    const auto seen = seen_.find(track.id);
    objects.push_back({CircleFor(track, *last_at_), seen == seen_.end() ? 0.0 : *last_at_ - seen->second.since});
  }
  return objects;
}

bool ObstaclePart::StillDue(const std::vector<AvoidCircle>& circles) const {
  if (!last_at_) return false;
  const auto due = AvoidDue(*last_at_);
  if (due.size() != circles.size()) return false;
  return std::all_of(circles.begin(), circles.end(), [&](const AvoidCircle& circle) {
    return std::any_of(due.begin(), due.end(), [&](const AvoidCircle& now) {
      return now.track_id == circle.track_id &&
             std::hypot(now.x - circle.x, now.y - circle.y) <= config_.avoid_still;
    });
  });
}

void ObstaclePart::Avoid(const std::vector<AvoidCircle>& circles) {
  for (auto& circle : circles_) {
    circle.way = false;
    // The entry of a track that is another one now loses its circle.
    if (MadeAnew(circle, circles) && std::none_of(circles.begin(), circles.end(), [&circle](const AvoidCircle& a) {
          return a.track_id == circle.track_id;
        })) {
      notes_.push_back(ObstacleNote{circle.track_id, "avoided", 0.0, 0.0, "", ""});
    }
  }
  circles_ = CirclesWith(circles);
  EndHold();
}

std::vector<AvoidCircle> ObstaclePart::CirclesWith(const std::vector<AvoidCircle>& added) const {
  std::vector<AvoidCircle> circles;
  for (const auto& circle : circles_) {
    if (!MadeAnew(circle, added)) circles.push_back(circle);
  }
  circles.insert(circles.end(), added.begin(), added.end());
  return circles;
}

std::vector<ObstacleNote> ObstaclePart::TakeNotes() {
  return std::exchange(notes_, {});
}

}  // namespace mowbite_logic
