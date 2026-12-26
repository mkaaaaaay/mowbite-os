// obstacle_mode avoid: the way around objects ahead of the mower, asked for while it follows a path and taken without a
// stop. What is not certain leaves the objects to the hold (NextJobStep, OnCutAnswer).
#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>
#include <vector>

#include "mowbite_logic/mowing_part.h"

namespace mowbite_logic {

namespace {

// m along the path from the mower within which objects count: farther than the sensors see them.
constexpr double kAheadReach = 4.0;
// m an object may lie beside the body along the path, its spread within it, and still count: more than the corridor
// that holds the mower (stop_object_margin 0.15), for a mower off its line.
constexpr double kAheadBeside = 0.20;
// m base_link is farther from the circle than the body reaches when it turns, where the way begins and ends: with it
// the planner leaves and arrives on arcs (measured with its transits for the Tron and the NX60i).
constexpr double kAheadRoom = 0.20;
// m to where it begins from which it is not taken any more: the follower gets it too late.
constexpr double kAheadLead = 0.15;
// s between two questions, and between two paths for objects that are passed without a way while they are farther off
// than kAheadSettles m: their places still settle.
constexpr double kAheadAgain = 1.0;
constexpr double kAheadSettles = 1.5;
// m the way may begin and end beside its poses and rad it may end beside its heading, and m within which its first and
// last poses are theirs.
constexpr double kWayEnd = 0.10;
constexpr double kWayEndAngle = 15.0 * M_PI / 180.0;
constexpr double kWaySame = 0.03;
// Circles at most, with those asked for: the planner takes 16 rings, one of them the docking station.
constexpr size_t kAheadCirclesMax = 15;
// rad between two poses of a lane from which the body turns on the spot there.
constexpr double kAheadCorner = 30.0 * M_PI / 180.0;
// Places without a way that are kept in mind.
constexpr size_t kAheadRefusedMax = 16;
// The circles as polygons: their corners lie farther out (KeepOutRing).
const double kRingCorner = 1.0 / std::cos(M_PI / kKeepOutCorners);

double Turned(double a, double b) {
  return std::abs(std::atan2(std::sin(a - b), std::cos(a - b)));
}

double Apart(const JobPose& a, const JobPose& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

double MowingPart::Body::Gap(const JobPose& pose, double x, double y) const {
  const double dx = x - pose.x;
  const double dy = y - pose.y;
  const double c = std::cos(pose.heading);
  const double s = std::sin(pose.heading);
  return std::hypot(std::max(std::abs(c * dx + s * dy) - length, 0.0),
                    std::max(std::abs(c * dy - s * dx) - half_width, 0.0));
}

MowingPart::Body MowingPart::BodyOf(CoreFacts core) {
  const double reach = core.obstacle_part().reach();
  const double half_width = core.obstacle_part().width() / 2.0;
  return {half_width, std::sqrt(std::max(0.0, reach * reach - half_width * half_width)), reach};
}

bool MowingPart::DrivesPlan(CoreFacts core) const {
  const JobPath* path = job_.CurrentPath();
  const bool leg = (leg_ == Leg::kFollow && follow_of_ == JobStandsOn()) || (leg_ == Leg::kDetour && around_);
  const bool turned = !turn_back_ && !turn_respin_;
  return core.state() == State::kMowing && !core.emergency() && leg && turned && pause_ == 0 && !stopping_ &&
         !skip_path_ && !skip_area_ && !plan_outdated_ && path && !path->reverse && !job_.Retry() && !job_.PlanBacks();
}

bool MowingPart::MayGoAround(CoreFacts core) const {
  const ObstaclePart& obstacles = core.obstacle_part();
  return DrivesPlan(core) && leg_ == Leg::kFollow && !around_ && LegMows() && !edge_respin_ && !outside_ && !back_ &&
         !way_out_ && !rejoin_ && !avoid_failed_ && core.PoseGood() && ahead_off_ != job_.progress().path &&
         obstacles.width() > 0 && obstacles.reach() > obstacles.width() / 2.0;
}

std::vector<ObjectAhead> MowingPart::InTheWay(CoreFacts core, const std::vector<ObjectAhead>& objects) const {
  const std::vector<JobPose>& poses = job_.CurrentPath()->poses;
  const JobPiece* piece = PieceOfCut();
  const size_t last = piece ? std::min(piece->last, poses.size() - 1) : poses.size() - 1;
  const Body body = BodyOf(core);
  std::vector<ObjectAhead> out;
  for (const ObjectAhead& object : objects) {
    const AvoidCircle& c = object.circle;
    const double beside = c.r - core.obstacle_part().config().avoid_clearance + kAheadBeside;
    double along = 0.0;
    for (size_t i = followed_; i <= last && along <= kAheadReach; ++i) {
      if (i > followed_) along += Apart(poses[i], poses[i - 1]);
      if (body.Gap(poses[i], c.x, c.y) >= beside) continue;
      out.push_back(object);
      break;
    }
  }
  return out;
}

std::vector<JobPiece> MowingPart::PiecesAround(CoreFacts core, const std::vector<AvoidCircle>& circles,
                                               bool path_only) const {
  const int here = job_.progress().path;
  std::vector<JobPiece> pieces;
  if (cut_) {
    std::copy_if(cut_->begin(), cut_->end(), std::back_inserter(pieces),
                 [path_only, here](const JobPiece& piece) { return !path_only || piece.path == here; });
  } else {
    for (int p = here; const JobPath* path = job_.Path(p); ++p) {
      if (path->poses.size() > 2) pieces.push_back({p, 0, path->poses.size() - 1});
      if (path_only) break;
    }
  }
  const auto from_here = [this, here](std::vector<JobPiece> all) {
    all.erase(all.begin(), std::find_if(all.begin(), all.end(), [this, here](const JobPiece& p) {
                return p.path == here && p.first <= followed_ && p.last > followed_;
              }));
    return all;
  };
  if (circles.empty()) return from_here(std::move(pieces));
  const Body body = BodyOf(core);
  std::vector<JobPiece> out;
  for (const JobPiece& piece : pieces) {
    const std::vector<JobPose>& poses = job_.Path(piece.path)->poses;
    const auto keep = [&out, &piece](size_t first, size_t end) {
      if (end >= first + 3) out.push_back({piece.path, first, end - 1});
    };
    // The poses at which the body turning on the spot could come within a circle, on end, go where it hits one there.
    size_t from = piece.first;
    std::optional<size_t> near_since;
    bool hit = false;
    for (size_t i = piece.first; i <= piece.last + 1; ++i) {
      bool near = false;
      const bool corner = i > piece.first && i <= piece.last &&
                          Turned(poses[i].heading, poses[i - 1].heading) > kAheadCorner;
      for (const AvoidCircle& c : circles) {
        if (i > piece.last) break;
        const double away = std::hypot(poses[i].x - c.x, poses[i].y - c.y);
        if (away >= c.r * kRingCorner + body.reach + kAheadRoom) continue;
        near = true;
        const double gap = corner ? away - body.reach : body.Gap(poses[i], c.x, c.y);
        hit = hit || gap < c.pass_r * kRingCorner;
      }
      if (near) {
        if (!near_since) near_since = i;
      } else if (near_since) {
        if (hit) {
          keep(from, *near_since);
          from = i;
        }
        near_since.reset();
        hit = false;
      }
    }
    keep(from, piece.last + 1);
  }
  return from_here(std::move(out));
}

bool MowingPart::StillAsked(const std::vector<ObjectAhead>& near) const {
  if (!ahead_ || !(ahead_->of == JobStandsOn()) || near.size() != ahead_->added.size()) return false;
  return std::all_of(near.begin(), near.end(), [this](const ObjectAhead& object) {
    return std::any_of(ahead_->added.begin(), ahead_->added.end(), [&object](const AvoidCircle& asked) {
      const AvoidCircle& now = object.circle;
      return now.track_id == asked.track_id && std::hypot(now.x - asked.x, now.y - asked.y) + now.r <= asked.r;
    });
  });
}

bool MowingPart::AheadRefused(CoreFacts core, double x, double y) const {
  const double still = core.obstacle_part().config().avoid_still;
  return std::any_of(ahead_refused_.begin(), ahead_refused_.end(), [x, y, still](const Point2& place) {
    return std::hypot(place.x - x, place.y - y) <= still;
  });
}

MowingPart::AheadChoice MowingPart::ChooseAhead(CoreFacts core, double now_s, bool cut_free) const {
  AheadChoice choice;
  if (!DrivesPlan(core)) return choice;
  using Kind = AheadChoice::Kind;
  // Kept in mind now: the planner cuts the rest of the plan by them while the mower drives on.
  if (cut_open_ && cut_free && !core.obstacle_part().circles().empty()) {
    choice.kind = Kind::kCut;
    return choice;
  }
  if (around_ || leg_ != Leg::kFollow) return choice;
  const std::vector<JobPose>& poses = job_.CurrentPath()->poses;
  const JobPiece* piece = PieceOfCut();
  // The cut gave the piece another end.
  if (piece && piece->first <= followed_ && piece->last != follow_to_ && followed_ + 2 <= piece->last) {
    choice.kind = Kind::kOn;
    choice.last = piece->last;
    return choice;
  }
  if (!MayGoAround(core)) return choice;
  const auto objects = core.obstacle_part().ObjectsAhead();
  if (!objects) return choice;
  const std::vector<ObjectAhead> near = InTheWay(core, *objects);
  if (std::any_of(near.begin(), near.end(), [&](const ObjectAhead& object) {
        return AheadRefused(core, object.circle.x, object.circle.y);
      })) {
    return choice;
  }
  if (near.empty() && !piece) return choice;
  if (core.obstacle_part().circles().size() + near.size() > kAheadCirclesMax) return choice;
  const bool asked = StillAsked(near);
  const bool stood = std::all_of(near.begin(), near.end(), [&core](const ObjectAhead& object) {
    return object.stood >= core.obstacle_part().config().avoid_wait;
  });
  // The question is wider than what is kept out of in the end.
  std::vector<AvoidCircle> wide;
  for (const ObjectAhead& object : near) {
    choice.added.push_back(object.circle);
    wide.push_back(object.circle);
    wide.back().r += kAheadSpare;
    wide.back().pass_r += kAheadSpare;
  }
  // The piece the mower is on and the next one, a gap between them on the same path; nothing where it is in one.
  const auto look = [&](const std::vector<AvoidCircle>& circles) {
    const std::vector<JobPiece> pieces = PiecesAround(core, circles, true);
    if (pieces.empty()) return false;
    choice.last = pieces.front().last;
    choice.gap = false;
    if (pieces.size() > 1) {
      double along = 0.0;
      for (size_t i = followed_ + 1; i <= pieces[0].last; ++i) along += Apart(poses[i], poses[i - 1]);
      choice.gap = along <= kAheadReach;
    }
    if (choice.gap) {
      choice.leave = pieces[0].last;
      choice.join = pieces[1].first;
      choice.last = pieces[1].last;
    }
    return true;
  };
  if (!look(choice.added)) return choice;
  if (!choice.gap) {
    // Nothing in the way of the lane itself: the objects are passed, no way needed.
    const bool settles = ahead_taken_at_ && now_s - *ahead_taken_at_ < kAheadAgain &&
                         std::all_of(near.begin(), near.end(), [&core](const ObjectAhead& object) {
                           return std::hypot(object.circle.x - core.pose()->x, object.circle.y - core.pose()->y) >
                                  kAheadSettles;
                         });
    if (!near.empty() && stood && !settles) choice.kind = Kind::kTake;
    return choice;
  }
  if (!near.empty() && !asked) {
    if (!look(wide) || !choice.gap) return choice;
    choice.added = std::move(wide);
  }
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): MayGoAround
  const JobPose here{core.pose()->x, core.pose()->y, core.pose()->heading};
  const auto in_time = [&](size_t leave) {
    return followed_ < leave && Apart(here, poses[leave]) >= kAheadLead;
  };
  if (near.empty() && AheadRefused(core, poses[choice.leave].x, poses[choice.leave].y)) return choice;
  if (!asked || (near.empty() && (ahead_->leave != choice.leave || ahead_->join != choice.join))) {
    if (in_time(choice.leave) && (!ahead_asked_at_ || now_s - *ahead_asked_at_ >= kAheadAgain)) {
      choice.kind = Kind::kAsk;
    }
    return choice;
  }
  if (ahead_->way.empty() || !stood || !in_time(ahead_->leave)) return choice;
  // The pieces as the objects are now, around the way as it was asked for; it covers them all.
  if (choice.leave < ahead_->leave || choice.join > ahead_->join || choice.last < ahead_->join + 2) return choice;
  choice.leave = ahead_->leave;
  choice.join = ahead_->join;
  choice.kind = Kind::kTake;
  return choice;
}

bool MowingPart::AheadSlow(CoreFacts core) const {
  if (!MayGoAround(core)) return false;
  const auto objects = core.obstacle_part().ObjectsAhead();
  return objects && !InTheWay(core, *objects).empty();
}

JobStep MowingPart::NextAheadStep(CoreAccess core, double now_s, bool cut_free) {
  JobStep step;
  AheadChoice choice = ChooseAhead(core, now_s, cut_free);
  using Kind = AheadChoice::Kind;
  if (choice.kind == Kind::kNone) return step;
  const JobPath& path = *job_.CurrentPath();
  if (choice.kind == Kind::kCut) {
    // From where the way joins the path, which the mower gets to for sure, else from where it is.
    const size_t from = around_ && leg_ == Leg::kFollow ? around_->join
                        : leg_ == Leg::kDetour          ? static_cast<size_t>(job_.progress().index)
                                                        : followed_;
    cut_open_ = false;
    step = AskCut(core, {}, from);
    cutting_ahead_ = true;
    step.from = path.poses[from];
    return step;
  }
  if (choice.kind == Kind::kAsk) {
    ahead_asked_at_ = now_s;
    ahead_ = AheadWay{++ahead_id_, JobStandsOn(), choice.added, choice.leave, choice.join, {}};
    step.kind = JobStep::Kind::kAheadWay;
    step.id = ahead_id_;
    step.area_id = job_.CurrentArea()->id;
    step.from = path.poses[choice.leave];
    step.goal = path.poses[choice.join];
    step.circles = core.obstacle_part().CirclesWith(choice.added);
    return step;
  }
  if (choice.kind == Kind::kTake) {
    if (choice.gap) {
      around_ = Around{choice.leave, choice.join};
      step.leave = choice.leave;
      step.join = choice.join;
      step.way = std::move(ahead_->way);
    }
    if (!choice.added.empty()) {
      std::vector<JobPiece> pieces = PiecesAround(core, choice.added, false);
      if (choice.gap) {
        pieces[0].last = choice.leave;
        pieces[1].first = choice.join;
      }
      ahead_taken_at_ = now_s;
      for (AvoidCircle& circle : choice.added) {
        circle.ahead = true;
        circle.way = choice.gap;
      }
      const double left_out = LeftOut(pieces);
      cut_ = std::move(pieces);
      GoAround(core, choice.added, left_out);
      // A cut on its way knows nothing of them.
      cutting_ahead_ = false;
      cut_open_ = true;
    }
  }
  ahead_.reset();
  follow_to_ = choice.last;
  step.kind = JobStep::Kind::kFollowOn;
  step.area_id = job_.CurrentArea()->id;
  step.path = path;
  step.path.poses.resize(choice.last + 1);
  step.start_index = followed_;
  // The follower told where it was up to half a second ago: from the foot of the mower on, never past where the way
  // begins.
  const size_t until = around_ ? around_->leave : choice.last - 1;
  for (size_t at = followed_; core.pose() && at < until; at = step.start_index) {
    StartAtFoot(&step, core.pose()->x, core.pose()->y);
    if (step.start_index == at) break;
  }
  return step;
}

void MowingPart::RefuseAhead() {
  if (!ahead_) return;
  if (ahead_->added.empty()) {
    if (const JobPath* path = job_.Path(ahead_->of.path); path && ahead_->leave < path->poses.size()) {
      ahead_refused_.push_back({path->poses[ahead_->leave].x, path->poses[ahead_->leave].y});
    }
  }
  for (const AvoidCircle& c : ahead_->added) ahead_refused_.push_back({c.x, c.y});
  while (ahead_refused_.size() > kAheadRefusedMax) ahead_refused_.erase(ahead_refused_.begin());
  ahead_.reset();
}

void MowingPart::OnAheadWay(CoreAccess core, const AheadWayAnswer& answer) {
  if (!ahead_ || answer.id != ahead_->id || !ahead_->way.empty()) return;
  std::string why = answer.code;
  if (answer.ok) {
    ahead_->way = answer.way;
    if (AheadWayFits(core)) return;
    why = "the way does not fit";
  }
  core.Notify("Mowing: no way around the obstacle ahead without a stop (" + why + ")");
  RefuseAhead();
}

bool MowingPart::AheadWayFits(CoreFacts core) {
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): called with a way
  std::vector<JobPose>& way = ahead_->way;
  const JobPath* path = job_.Path(ahead_->of.path);
  if (!(ahead_->of == JobStandsOn()) || !path || ahead_->join >= path->poses.size() || way.size() < 2) return false;
  const JobPose& leave = path->poses[ahead_->leave];
  const JobPose& join = path->poses[ahead_->join];
  // It may begin with a turn on the spot, for which there is room: each pose faces the next one.
  if (Apart(way.front(), leave) > kWayEnd || Apart(way.back(), join) > kWayEnd ||
      Turned(way.back().heading, join.heading) > kWayEndAngle) {
    return false;
  }
  const std::vector<AvoidCircle> circles = core.obstacle_part().CirclesWith(ahead_->added);
  for (size_t i = 0; i < way.size(); ++i) {
    const JobPose& pose = way[i];
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.heading)) return false;
    // The middle of the mower outside of every new circle and of the inner ones kept.
    for (const AvoidCircle& c : ahead_->added) {
      if (std::hypot(pose.x - c.x, pose.y - c.y) < c.r) return false;
    }
    for (const AvoidCircle& c : circles) {
      if (std::hypot(pose.x - c.x, pose.y - c.y) < c.pass_r) return false;
    }
    // The blade runs on it: only ever forwards.
    if (i == 0 || Apart(way[i - 1], pose) < kWaySame) continue;
    const double travel = std::atan2(pose.y - way[i - 1].y, pose.x - way[i - 1].x);
    if (Turned(travel, way[i - 1].heading) > M_PI / 2.0 && Turned(travel, pose.heading) > M_PI / 2.0) return false;
  }
  // Without the poses that are those of the path: a step of a few mm there would be a corner.
  auto first = way.begin();
  while (first != way.end() && Apart(*first, leave) < kWaySame) ++first;
  auto last = way.end();
  while (last != first && Apart(*(last - 1), join) < kWaySame) --last;
  way = std::vector<JobPose>(first, last);
  return !way.empty();
}

void MowingPart::OnAroundStage(CoreAccess core, AroundStage stage) {
  if (core.state() != State::kMowing || !around_) return;
  const Around around = *around_;
  if (leg_ == Leg::kFollow && follow_of_ == JobStandsOn()) {
    followed_ = std::max(followed_, around.leave);
    job_.OnIndex(around.leave);
    // The job goes on at the piece behind the objects; the mower is on its way there with the blade on.
    if (cut_) {
      FollowCut();
    } else {
      job_.OnIndex(around.join);
    }
    way_in_area_ = true;
    detour_ = true;
    detour_blade_off_ = false;
    approached_ = false;
    leg_ = Leg::kDetour;
    core.CheckpointNow();
  }
  if (stage != AroundStage::kBehind || leg_ != Leg::kDetour) return;
  around_.reset();
  way_in_area_ = detour_ = false;
  approached_ = true;
  BeginFollow(around.join);
}

void MowingPart::OnCutAhead(CoreAccess core, const CutAnswer& given) {
  cutting_ahead_ = false;
  const JobProgress& at = job_.progress();
  if (!cut_ || !job_.HasPlan() || at.area != cutting_at_.area || at.fingerprint != cutting_at_.fingerprint) return;
  const auto from = static_cast<size_t>(cutting_at_.index);
  std::vector<JobPiece> pieces = given.pieces;
  for (JobPiece& piece : pieces) piece.path += cutting_at_.path;
  // The pieces the logic cut itself keep the same clearances: without a cut that fits they stay.
  if (!given.ok || pieces.empty() || !PiecesFit(pieces) || pieces.front().path != cutting_at_.path ||
      pieces.front().first != from) {
    core.Notify("Mowing: the rest of the plan stays cut as it is (" + (given.ok ? "INTERNAL" : given.code) + ")");
    return;
  }
  std::vector<JobPiece> before;
  for (const JobPiece& piece : *cut_) {
    if (piece.path != cutting_at_.path || piece.first >= from) continue;
    if (piece.last >= from) {
      pieces.front().first = piece.first;
    } else {
      before.push_back(piece);
    }
  }
  pieces.insert(pieces.begin(), before.begin(), before.end());
  // The mower is on a way to another piece already: asked for again from there.
  if (around_ && std::none_of(pieces.begin(), pieces.end(), [&](const JobPiece& piece) {
        return piece.path == at.path && piece.first == around_->join;
      })) {
    cut_open_ = true;
    return;
  }
  while (!pieces.empty() && PieceBehind(pieces.front())) pieces.erase(pieces.begin());
  if (pieces.empty()) return;
  cut_ = std::move(pieces);
  // A way asked for between the pieces as they were.
  ahead_.reset();
}

void MowingPart::DropAhead() {
  ahead_.reset();
  around_.reset();
  ahead_refused_.clear();
  ahead_off_ = -1;
  cutting_ahead_ = cut_open_ = false;
}

}  // namespace mowbite_logic
