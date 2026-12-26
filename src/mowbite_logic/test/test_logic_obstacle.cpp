#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <vector>

#include "mowbite_logic/obstacle_part.h"

using namespace mowbite_logic;

namespace {

constexpr int kNone = 0;
constexpr int kSlow = 1;
constexpr int kStop = 2;

ObstacleTrackSample Track(uint32_t id, const char* kind, int zone, double ahead = 0.7, bool in_view = true) {
  ObstacleTrackSample track;
  track.id = id;
  track.kind = kind;
  track.confirmed = true;
  track.in_view = in_view;
  track.ahead = ahead;
  track.zone = zone;
  return track;
}

ObstacleSample Seen(std::vector<ObstacleTrackSample> tracks, bool sight = true) {
  return {sight, std::move(tracks)};
}

// A thing at (x, y) in the map, 0.1 m round with 0.05 m spread.
ObstacleTrackSample At(uint32_t id, const char* kind, double x, double y, int zone = kStop, bool in_view = true) {
  ObstacleTrackSample track = Track(id, kind, zone, 0.7, in_view);
  track.x = x;
  track.y = y;
  track.radius = 0.1;
  track.sigma = 0.05;
  return track;
}

ObstaclePart Avoiding() {
  ObstaclePart part;
  part.SetMode(3, 3);
  return part;
}

ObstaclePart Armed() {
  ObstaclePart part;
  part.SetMode(2, 2);
  return part;
}

// Status at 10 Hz from `from` to `to` (s, both in).
void Feed(ObstaclePart& part, const ObstacleSample& sample, double from, double to, bool driving = false) {
  for (double t = from; t <= to + 1e-9; t += 0.1) {
    part.OnStatus(sample, t, driving);
    part.Tick(t);
  }
}

}  // namespace

TEST(ObstaclePart, TurningToTheOtherWayTakesWhatLiesThere) {
  ObstacleTrackSample behind = Track(2, "PERSON", kNone);
  behind.zone_behind = kStop;
  for (const bool there : {false, true}) {
    ObstaclePart part = Armed();
    part.SetMotion(false, true);
    ObstacleSample seen = Seen({Track(1, "PERSON", kStop)});
    if (there) seen.tracks.push_back(behind);
    Feed(part, seen, 0, 1);
    EXPECT_TRUE(part.Holding());
    // On the same way nothing changes.
    part.TurnTo(false);
    EXPECT_TRUE(part.Holding());
    part.TurnTo(true);
    EXPECT_EQ(part.Holding(), there);
    EXPECT_TRUE(part.Fresh());
  }
  // A stale status counts for it too, and stays stale.
  ObstaclePart stale = Armed();
  Feed(stale, Seen({behind}), 0, 1);
  stale.Tick(10);
  EXPECT_FALSE(stale.Holding());
  stale.TurnTo(true);
  EXPECT_TRUE(stale.Holding());
  EXPECT_FALSE(stale.Fresh());
}

TEST(ObstaclePart, OnlyStopOnAPlatformProvenForItArmsTheHold) {
  ObstaclePart part;
  part.SetMode(2, 1);
  EXPECT_EQ(part.mode(), 1);
  part.OnStatus(Seen({Track(1, "PERSON", kStop)}), 0, true);
  EXPECT_FALSE(part.Holding());
  part.SetMode(3, 2);
  EXPECT_EQ(part.mode(), 2);
  part.OnStatus(Seen({Track(1, "PERSON", kStop)}), 0.1, true);
  EXPECT_TRUE(part.Holding());
  part.SetMode(1, 3);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, ShowNotesWhereItWouldHaveStoppedWhileDriving) {
  ObstaclePart part;
  part.SetMode(1, 2);
  part.OnStatus(Seen({Track(1, "OBJECT", kStop), Track(2, "ANIMAL", kSlow, 1.5)}), 0, false);
  EXPECT_TRUE(part.TakeNotes().empty());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop), Track(2, "ANIMAL", kSlow, 1.5)}), 0.1, true);
  part.OnStatus(Seen({Track(1, "OBJECT", kStop), Track(2, "ANIMAL", kSlow, 1.5)}), 0.2, true);
  const auto notes = part.TakeNotes();
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0].track_id, 1u);
  EXPECT_EQ(notes[0].action, "would_stop");
  EXPECT_FALSE(part.Holding());
  EXPECT_FALSE(part.Slow());
}

TEST(ObstaclePart, AConfirmedThingInTheStopZoneHolds) {
  ObstaclePart part = Armed();
  ObstacleTrackSample candidate = Track(1, "PERSON", kStop);
  candidate.confirmed = false;
  part.OnStatus(Seen({candidate}), 0, true);
  EXPECT_FALSE(part.Holding());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop), Track(2, "PERSON", kStop, 0.9)}), 0.1, true);
  EXPECT_TRUE(part.Holding());
  const Reason why = part.Why();
  EXPECT_EQ(why.code, "OBSTACLE");
  EXPECT_EQ(why.fields["kind"], "PERSON");
  const auto notes = part.TakeNotes();
  ASSERT_EQ(notes.size(), 2u);
  EXPECT_EQ(notes[0].action, "stopped");
}

TEST(ObstaclePart, ALivingThingAheadSlowsTheMower) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "ANIMAL", kSlow, 1.5)}), 0, true);
  EXPECT_TRUE(part.Slow());
  EXPECT_FALSE(part.Holding());
  EXPECT_EQ(part.TakeNotes()[0].action, "slowed");
  // A stale status keeps it slow; a new one without the animal ahead ends it.
  part.Tick(1.2);
  EXPECT_TRUE(part.Slow());
  part.OnStatus(Seen({}), 1.3, true);
  EXPECT_FALSE(part.Slow());
}

TEST(ObstaclePart, APersonWithoutAPlaceSlowsTheMower) {
  ObstaclePart part = Armed();
  ObstacleSample sample = Seen({});
  sample.slow = true;
  part.OnStatus(sample, 0, true);
  EXPECT_TRUE(part.Slow());
  EXPECT_FALSE(part.Holding());
  part.OnStatus(Seen({}), 0.1, true);
  EXPECT_FALSE(part.Slow());
}

TEST(ObstaclePart, ALookNowAndThenDoesNotEndTheBlindTime) {
  ObstaclePart part = Armed();
  for (int round = 0; round < 2; ++round) {
    Feed(part, Seen({}, false), round * 9.2, round * 9.2 + 8.9, true);
    Feed(part, Seen({}), round * 9.2 + 9.0, round * 9.2 + 9.1, true);
    EXPECT_EQ(part.BlindSlow(), round == 1);
  }
  // 3 s on end end it, also before it slowed the mower.
  ObstaclePart other = Armed();
  Feed(other, Seen({}, false), 0, 8.9, true);
  Feed(other, Seen({}), 9.0, 12.1, true);
  Feed(other, Seen({}, false), 12.2, 22.0, true);
  EXPECT_FALSE(other.BlindSlow());
  Feed(other, Seen({}, false), 22.1, 22.3, true);
  EXPECT_TRUE(other.BlindSlow());
}

TEST(ObstaclePart, SensorsAheadBlindFor10sSlowTheMowerUntilTheySee3s) {
  ObstaclePart part = Armed();
  const ObstacleSample blind = Seen({}, false);
  Feed(part, blind, 0, 9.9, true);
  EXPECT_FALSE(part.Slow());
  Feed(part, blind, 10.0, 10.0, true);
  EXPECT_TRUE(part.Slow());
  EXPECT_TRUE(part.BlindSlow());
  // Seeing for a moment changes nothing; 3 s on end end it.
  Feed(part, Seen({}), 10.1, 11.0, true);
  Feed(part, blind, 11.1, 11.1, true);
  Feed(part, Seen({}), 11.2, 14.1, true);
  EXPECT_TRUE(part.Slow());
  Feed(part, Seen({}), 14.25, 14.25, true);
  EXPECT_FALSE(part.Slow());
  // Blind again: 10 s anew.
  Feed(part, blind, 14.3, 24.2, true);
  EXPECT_FALSE(part.Slow());
  Feed(part, blind, 24.35, 24.35, true);
  EXPECT_TRUE(part.Slow());
}

TEST(ObstaclePart, NoStatusFor10sSlowsTheMowerTooAndSightCountsAnewAfterAGap) {
  ObstaclePart part = Armed();
  part.Tick(0);
  part.OnStatus(Seen({}), 0.1, true);
  part.Tick(5.0);
  EXPECT_FALSE(part.Slow());
  part.Tick(10.05);
  EXPECT_FALSE(part.Slow());
  part.Tick(10.2);
  EXPECT_TRUE(part.Slow());
  // Seeing for 3 s ends it, counted from the first status after the gap.
  Feed(part, Seen({}), 10.3, 13.2, true);
  EXPECT_TRUE(part.Slow());
  Feed(part, Seen({}), 13.35, 13.35, true);
  EXPECT_FALSE(part.Slow());
  // A gap between statuses that see starts the 3 s again.
  Feed(part, Seen({}, false), 13.4, 23.5, true);
  ASSERT_TRUE(part.Slow());
  part.OnStatus(Seen({}), 23.6, true);
  Feed(part, Seen({}), 25.0, 27.9, true);
  EXPECT_TRUE(part.Slow());
  Feed(part, Seen({}), 28.05, 28.05, true);
  EXPECT_FALSE(part.Slow());
}

TEST(ObstaclePart, BlindSensorsSlowOnlyWhileObstaclesHoldTheMower) {
  ObstaclePart part;
  part.SetMode(1, 3);
  Feed(part, Seen({}, false), 0, 12, true);
  EXPECT_FALSE(part.Slow());
  part.SetMode(2, 3);
  EXPECT_TRUE(part.Slow());
  // An unreadable track sees nothing either.
  ObstaclePart unread = Armed();
  ObstacleTrackSample bad = Track(1, "OBJECT", kNone);
  bad.ahead = NAN;
  Feed(unread, Seen({bad}), 0, 10.5, true);
  EXPECT_TRUE(unread.Slow());
}

TEST(ObstaclePart, AStatusThatDoesNotComeIsMissingWhileTheModeWantsOne) {
  ObstaclePart part;
  part.Tick(1.0);
  EXPECT_FALSE(part.StatusAge(10.0));
  part.SetMode(1, 2);
  // Counted from the first tick that wants one.
  part.Tick(10.0);
  EXPECT_FALSE(part.StatusMissing(13.0));
  EXPECT_TRUE(part.StatusMissing(13.1));
  part.OnStatus(Seen({}), 13.2, true);
  EXPECT_FALSE(part.StatusMissing(16.1));
  EXPECT_TRUE(part.StatusMissing(16.3));
  EXPECT_NEAR(*part.StatusAge(16.3), 3.1, 1e-9);
  part.SetMode(0, 2);
  EXPECT_FALSE(part.StatusMissing(20.0));
}

TEST(ObstaclePart, GoesOnOnceTheZoneIsSeenFreeForTenSeconds) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.7)}), 0, true);
  ASSERT_TRUE(part.Holding());
  Feed(part, Seen({}), 0.1, 10.0);
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({}), 10.15, false);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, ThirtySecondsAfterAThingRightAtTheNose) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "ANIMAL", kStop, 0.7)}), 0, true);
  part.OnStatus(Seen({Track(1, "ANIMAL", kStop, 0.3)}), 0.1, true);
  Feed(part, Seen({}), 0.2, 30.1);
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({}), 30.25, false);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, APlaceOutOfViewOrWithoutSightIsNeverFree) {
  ObstaclePart part = Armed();
  // The thing stays in the stop zone out of view: the hold stays as long as it does.
  Feed(part, Seen({Track(1, "ANIMAL", kStop, 0.7, false)}), 0, 600);
  EXPECT_TRUE(part.Holding());
  // Gone from the tracks, but the sensor sees nothing: the wait does not run.
  Feed(part, Seen({}, false), 600.1, 700);
  EXPECT_TRUE(part.Holding());
  // Sight again: the wait starts from there.
  Feed(part, Seen({}), 700.1, 709.9);
  EXPECT_TRUE(part.Holding());
  Feed(part, Seen({}), 710.0, 710.3);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, AStatusThatStopsComingStartsNothingAndFreesNothing) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({}), 0, true);
  part.Tick(5);
  EXPECT_FALSE(part.Holding());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop)}), 5, true);
  part.OnStatus(Seen({}), 5.1, true);
  // The node of the obstacles stopped: the wait for a free zone ends with its last status.
  part.Tick(6.2);
  part.Tick(30);
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({}), 31, false);
  part.OnStatus(Seen({}), 40.9, false);
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({}), 41, false);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, TheUserLetsItGoPastWhatNoSensorSees) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.2, true)}), 0, true);
  EXPECT_FALSE(part.Waive());
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.2, false)}), 0.1, true);
  EXPECT_TRUE(part.Waive());
  EXPECT_FALSE(part.Holding());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.2, false)}), 0.2, true);
  EXPECT_FALSE(part.Holding());
  // Seen again, it holds again; so does a new thing.
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.2, true)}), 0.3, true);
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.2, false)}), 0.4, true);
  EXPECT_TRUE(part.Waive());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.2, false), Track(2, "PERSON", kStop, 0.8, false)}), 0.5, true);
  EXPECT_TRUE(part.Holding());
}

TEST(ObstaclePart, AStaleStatusLetsNothingGo) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "PERSON", kStop, 0.5, true)}), 0, true);
  ASSERT_TRUE(part.Holding());
  // Stale only after obstacle stale (1 s), and once: the logic asks between its ticks.
  EXPECT_FALSE(part.GoesStale(0.9));
  EXPECT_TRUE(part.GoesStale(1.2));
  part.Tick(1.2);
  EXPECT_FALSE(part.GoesStale(1.3));
  EXPECT_FALSE(part.Waive());
  EXPECT_FALSE(part.WaiveForStart(false));
  EXPECT_TRUE(part.Holding());
}

TEST(ObstaclePart, TheUserEndsAHoldNothingHoldsAnyMoreAlsoOnAStaleStatus) {
  // The sensors failing holds the mower no more than it starts a hold: what the user lets go, goes.
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.2, true)}), 0, true);
  part.OnStatus(Seen({}), 0.1, true);
  part.Tick(5);
  ASSERT_TRUE(part.Holding());
  EXPECT_TRUE(part.Waive());
  EXPECT_FALSE(part.Holding());
  ObstaclePart start = Armed();
  start.OnStatus(Seen({Track(1, "PERSON", kStop, 0.2, true)}), 0, true);
  start.OnStatus(Seen({}), 0.1, true);
  start.Tick(5);
  ASSERT_TRUE(start.Holding());
  EXPECT_TRUE(start.WaiveForStart(false));
  EXPECT_FALSE(start.Holding());
}

TEST(ObstaclePart, ACutIsDueStillOnlyAsItWasAsked) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  const auto due = part.AvoidDue(3.0);
  ASSERT_EQ(due.size(), 1u);
  EXPECT_TRUE(part.StillDue(due));
  Feed(part, Seen({At(1, "OBJECT", 5, 0), At(2, "PERSON", 5, 1)}), 3.1, 3.5);
  EXPECT_FALSE(part.StillDue(due));
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 3.6, 4.0);
  EXPECT_TRUE(part.StillDue(due));
  part.Tick(5.2);
  EXPECT_FALSE(part.StillDue(due));
}

TEST(ObstaclePart, AStartLetsGoALivingThingOutOfViewAndIsRefusedByOneInView) {
  ObstaclePart part = Armed();
  EXPECT_TRUE(part.StartProblem(true).empty());
  EXPECT_TRUE(part.WaiveForStart(true));
  part.OnStatus(Seen({Track(1, "ANIMAL", kStop, -0.5, false)}), 0, false);
  ASSERT_TRUE(part.Holding());
  const Reason why = part.StartProblem(false);
  EXPECT_EQ(why.code, "OBSTACLE");
  EXPECT_EQ(why.fields["kind"], "ANIMAL");
  // A person in view refuses the start, and nothing is let go.
  part.OnStatus(Seen({Track(1, "ANIMAL", kStop, -0.5, false), Track(2, "PERSON", kStop, 0.5, true)}), 0.1, false);
  EXPECT_FALSE(part.WaiveForStart(false));
  EXPECT_EQ(part.StartProblem(false).fields["kind"], "PERSON");
  part.OnStatus(Seen({Track(1, "ANIMAL", kStop, -0.5, false), Track(2, "PERSON", kStop, 0.5, false)}), 0.2, false);
  EXPECT_TRUE(part.WaiveForStart(false));
  EXPECT_FALSE(part.Holding());
  EXPECT_TRUE(part.StartProblem(false).empty());
  // Seen again, the animal holds again.
  part.OnStatus(Seen({Track(1, "ANIMAL", kStop, 0.5, true), Track(2, "PERSON", kStop, 0.5, false)}), 0.3, false);
  EXPECT_TRUE(part.Holding());
  EXPECT_EQ(part.StartProblem(false).fields["kind"], "ANIMAL");
}

TEST(ObstaclePart, AnObjectCountsForAStartOnlyWhenTheWayOutLeadsForwards) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.5, true)}), 0, false);
  ASSERT_TRUE(part.Holding());
  EXPECT_TRUE(part.StartProblem(false).empty());
  EXPECT_EQ(part.StartProblem(true).fields["kind"], "OBJECT");
  EXPECT_FALSE(part.WaiveForStart(true));
  // Not counted, it is not let go: the hold stays for mowing.
  EXPECT_TRUE(part.WaiveForStart(false));
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, 0.5, true)}), 0.1, false);
  EXPECT_TRUE(part.Holding());
  // Below stop nothing holds a start.
  part.SetMode(1, 2);
  EXPECT_TRUE(part.StartProblem(true).empty());
}

TEST(ObstaclePart, AnObjectThatStandsThreeSecondsIsDrivenAround) {
  ObstaclePart part = Avoiding();
  EXPECT_EQ(part.mode(), 3);
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 2.9);
  ASSERT_TRUE(part.Holding());
  EXPECT_TRUE(part.AvoidDue(2.95).empty());
  const auto due = part.AvoidDue(3.0);
  ASSERT_EQ(due.size(), 1u);
  EXPECT_EQ(due[0].track_id, 1u);
  EXPECT_DOUBLE_EQ(due[0].x, 5);
  // Its radius, twice its spread and 0.3 m between it and the body on the way around; its radius and 0.1 m, the spread
  // within, on a lane passing it.
  EXPECT_NEAR(due[0].r, 0.1 + 2 * 0.05 + 0.3, 1e-9);
  EXPECT_NEAR(due[0].pass_r, 0.1 + 0.1, 1e-9);
}

TEST(ObstaclePart, AnObjectWithASizeOrSpreadThatIsNotFiniteIsWaitedFor) {
  for (int which = 0; which < 4; which++) {
    ObstaclePart part = Avoiding();
    ObstacleTrackSample thing = At(1, "OBJECT", 5, 0);
    (which % 2 == 0 ? thing.radius : thing.sigma) = which < 2 ? std::nan("") : INFINITY;
    Feed(part, Seen({thing}), 0, 60);
    EXPECT_TRUE(part.Holding()) << which;
    EXPECT_TRUE(part.AvoidDue(60).empty()) << which;
  }
}

TEST(ObstaclePart, AStatusWithATrackThatCannotBeReadSeesNothingFree) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "OBJECT", kStop)}), 0, true);
  ASSERT_TRUE(part.Holding());
  // What held it is gone, but another track has no place: the wait does not run.
  ObstacleTrackSample odd = At(2, "OBJECT", 9, 9, kNone);
  odd.x = std::nan("");
  Feed(part, Seen({odd}), 0.1, 60);
  EXPECT_TRUE(part.Holding());
  Feed(part, Seen({}), 60.1, 70.0);
  EXPECT_TRUE(part.Holding());
  Feed(part, Seen({}), 70.1, 70.4);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, AThingWhoseDistanceCannotBeReadCountsAsRightAtTheNose) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Track(1, "OBJECT", kStop, std::nan(""))}), 0, true);
  ASSERT_TRUE(part.Holding());
  Feed(part, Seen({}), 0.1, 29.9);
  EXPECT_TRUE(part.Holding());
  Feed(part, Seen({}), 30.0, 30.4);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, APersonOrAnimalIsNeverDrivenAround) {
  for (const char* kind : {"PERSON", "ANIMAL", "UNKNOWN"}) {
    ObstaclePart part = Avoiding();
    Feed(part, Seen({At(1, "OBJECT", 5, 0), At(2, kind, 5, 1)}), 0, 600);
    EXPECT_TRUE(part.Holding()) << kind;
    EXPECT_TRUE(part.AvoidDue(600).empty()) << kind;
  }
}

TEST(ObstaclePart, AThingThatMovesStandsAnew) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 2.0);
  Feed(part, Seen({At(1, "OBJECT", 5.3, 0)}), 2.1, 4.9);
  EXPECT_TRUE(part.AvoidDue(4.9).empty());
  Feed(part, Seen({At(1, "OBJECT", 5.3, 0)}), 5.0, 5.2);
  EXPECT_EQ(part.AvoidDue(5.2).size(), 1u);
}

// Seen standing on the way to it, a thing is driven around as soon as it holds the mower; what the sensors did not see
// on end does not count.
TEST(ObstaclePart, TheTimeAnObjectStoodAheadCountsForTheHold) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 3.0);
  ASSERT_FALSE(part.Holding());
  part.OnStatus(Seen({At(1, "OBJECT", 5.1, 0)}), 3.1, true);
  ASSERT_TRUE(part.Holding());
  EXPECT_EQ(part.AvoidDue(3.1).size(), 1u);

  const auto due_after = [](const std::function<void(ObstaclePart&)>& before) {
    ObstaclePart other = Avoiding();
    Feed(other, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 3.0);
    before(other);
    other.OnStatus(Seen({At(1, "OBJECT", 5, 0)}), 3.6, true);
    EXPECT_TRUE(other.Holding());
    return !other.AvoidDue(3.6).empty();
  };
  EXPECT_TRUE(due_after([](ObstaclePart&) {}));
  EXPECT_FALSE(due_after([](ObstaclePart& p) { p.OnStatus(Seen({At(1, "OBJECT", 5.3, 0, kNone)}), 3.1, true); }));
  EXPECT_FALSE(due_after([](ObstaclePart& p) { p.OnStatus(Seen({At(1, "UNKNOWN", 5, 0, kNone)}), 3.1, true); }));
  EXPECT_FALSE(due_after([](ObstaclePart& p) { p.OnStatus(Seen({}), 3.1, true); }));
  EXPECT_FALSE(due_after([](ObstaclePart& p) {
    ObstacleSample hidden = Seen({At(1, "OBJECT", 5, 0, kNone)});
    hidden.tracks[0].in_view = false;
    p.OnStatus(hidden, 3.1, true);
  }));
  EXPECT_FALSE(due_after([](ObstaclePart& p) {
    ObstacleSample candidate = Seen({At(1, "OBJECT", 5, 0, kNone)});
    candidate.tracks[0].confirmed = false;
    p.OnStatus(candidate, 3.1, true);
  }));
  EXPECT_FALSE(due_after([](ObstaclePart& p) {
    ObstacleSample blind = Seen({At(1, "OBJECT", 5, 0, kNone)});
    blind.sight = false;
    p.OnStatus(blind, 3.1, true);
  }));
  EXPECT_FALSE(due_after([](ObstaclePart& p) { p.Forget(); }));
  // A gap in the statuses.
  ObstaclePart gap = Avoiding();
  Feed(gap, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 3.0);
  gap.OnStatus(Seen({At(1, "OBJECT", 5, 0)}), 4.2, true);
  EXPECT_TRUE(gap.AvoidDue(4.2).empty());
}

// While the mower drives, a way is planned only around objects that nothing else is near.
TEST(ObstaclePart, ObjectsAheadAreOnlyThoseADriveAroundMayBePlannedFor) {
  ObstaclePart part = Avoiding();
  EXPECT_FALSE(part.ObjectsAhead());
  Feed(part, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 2.0);
  const auto objects = part.ObjectsAhead();
  ASSERT_TRUE(objects);
  ASSERT_EQ(objects->size(), 1u);
  EXPECT_NEAR(objects->front().stood, 2.0, 1e-9);
  EXPECT_NEAR(objects->front().circle.r, 0.1 + 2 * 0.05 + 0.3, 1e-9);
  EXPECT_NEAR(objects->front().circle.pass_r, 0.1 + 0.1, 1e-9);
  // It moved.
  part.OnStatus(Seen({At(1, "OBJECT", 5.3, 0, kNone)}), 2.1, true);
  EXPECT_NEAR(part.ObjectsAhead()->front().stood, 0.0, 1e-9);

  const auto allowed = [](const ObstacleSample& sample, double now) {
    ObstaclePart other = Avoiding();
    Feed(other, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 4.0);
    EXPECT_TRUE(other.ObjectsAhead());
    other.OnStatus(sample, 4.1, true);
    other.Tick(now);
    return other.ObjectsAhead().has_value();
  };
  const ObstacleTrackSample ball = At(1, "OBJECT", 5, 0, kNone);
  EXPECT_TRUE(allowed(Seen({ball}), 4.1));
  EXPECT_TRUE(allowed(Seen({}), 4.1));
  for (const char* kind : {"PERSON", "ANIMAL", "UNKNOWN"}) {
    ObstacleTrackSample other = At(2, kind, 9, 9, kNone);
    other.confirmed = false;
    EXPECT_FALSE(allowed(Seen({ball, other}), 4.1)) << kind;
  }
  ObstacleTrackSample odd = At(2, "OBJECT", 9, 9, kNone);
  odd.sigma = std::nan("");
  EXPECT_FALSE(allowed(Seen({ball, odd}), 4.1));
  ObstacleSample slow = Seen({ball});
  slow.slow = true;
  EXPECT_FALSE(allowed(slow, 4.1));
  ObstacleSample blind = Seen({ball});
  blind.sight = false;
  EXPECT_FALSE(allowed(blind, 4.1));
  EXPECT_FALSE(allowed(Seen({ball}), 5.2)) << "stale";
  EXPECT_FALSE(allowed(Seen({At(1, "OBJECT", 5, 0)}), 4.1)) << "held";
  // Sight that came back a moment ago.
  ObstaclePart dazzled = Avoiding();
  Feed(dazzled, blind, 0, 60.0);
  Feed(dazzled, Seen({ball}), 60.1, 60.3);
  EXPECT_FALSE(dazzled.ObjectsAhead());
  // Not below avoid, and none inside a circle kept.
  ObstaclePart stop;
  stop.SetMode(3, 2);
  Feed(stop, Seen({ball}), 0, 4.0);
  EXPECT_FALSE(stop.ObjectsAhead());
  ObstaclePart kept = Avoiding();
  Feed(kept, Seen({ball}), 0, 3.0);
  kept.Avoid({kept.ObjectsAhead()->front().circle});
  Feed(kept, Seen({ball}), 3.1, 3.2);
  ASSERT_TRUE(kept.ObjectsAhead());
  EXPECT_TRUE(kept.ObjectsAhead()->empty());
}

// A circle made far off holds the mower off only what still lies there as seen from nearer by.
TEST(ObstaclePart, ACircleMadeAheadCountsOnlyWhereTheObjectStillLies) {
  // At x 5 on the lane when the circle was made, then at x in the zone that stops the mower.
  const auto holds = [](double x, double radius, bool ahead, bool way, bool on_way = false) {
    ObstaclePart part = Avoiding();
    Feed(part, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 3.0);
    AvoidCircle circle = part.ObjectsAhead()->front().circle;
    circle.ahead = ahead;
    circle.way = way;
    part.Avoid({circle});
    part.SetOnWay(way || on_way, on_way);
    ObstacleTrackSample track = At(1, "OBJECT", x, 0);
    track.radius = radius;
    part.OnStatus(Seen({track}), 3.1, true);
    return part.Holding();
  };
  EXPECT_FALSE(holds(5.04, 0.1, true, false));
  EXPECT_TRUE(holds(5.06, 0.1, true, false));
  EXPECT_TRUE(holds(5.04, 0.12, true, false)) << "bigger";
  // On the way around the way keeps more off it, planned with the spare.
  EXPECT_FALSE(holds(5.09, 0.1, true, true));
  EXPECT_TRUE(holds(5.11, 0.1, true, true));
  // On a way around another one as well, before it not: the lane passes this one.
  EXPECT_FALSE(holds(5.09, 0.1, true, false, true));
  // Made in a hold, from nearby: as ever.
  EXPECT_FALSE(holds(5.15, 0.1, false, false));
}

// The way it was made for ends: from then on lanes pass it.
TEST(ObstaclePart, WithoutAWayACircleMadeAheadIsPassedByTheLane) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 3.0);
  AvoidCircle circle = part.ObjectsAhead()->front().circle;
  circle.ahead = circle.way = true;
  part.Avoid({circle});
  part.SetOnWay(false, false);
  part.SetOnWay(true, false);
  part.OnStatus(Seen({At(1, "OBJECT", 5.09, 0)}), 3.1, true);
  EXPECT_TRUE(part.Holding());
}

namespace {

// With a circle made ahead of the object at x 5, tracked as 1, the notes of it taken.
ObstaclePart PassedAhead() {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0, kNone)}), 0, 3.0);
  AvoidCircle circle = part.ObjectsAhead()->front().circle;
  circle.ahead = true;
  part.Avoid({circle});
  part.TakeNotes();
  return part;
}

}  // namespace

// Of a circle made ahead the next one of the same object takes the place, under whatever number it is tracked.
TEST(ObstaclePart, ACircleMadeAheadAnewTakesThePlaceOfTheOneBefore) {
  for (const uint32_t id : {1u, 2u}) {
    ObstaclePart part = PassedAhead();
    if (id == 2) {
      ObstacleTrackSample out = At(1, "OBJECT", 5, 0, kNone);
      out.in_view = false;
      part.OnStatus(Seen({out}), 3.1, true);
      part.OnStatus(Seen({}), 3.2, true);
      ASSERT_EQ(part.circles().size(), 1u);
    }
    Feed(part, Seen({At(id, "OBJECT", 5.1, 0, kNone)}), 3.3, 6.5);
    ASSERT_EQ(part.ObjectsAhead()->size(), 1u) << id;
    AvoidCircle circle = part.ObjectsAhead()->front().circle;
    circle.ahead = true;
    part.Avoid({circle});
    ASSERT_EQ(part.circles().size(), 1u) << id;
    EXPECT_NEAR(part.circles().front().x, 5.1, 1e-9);
    // The entry of the track before has no circle any more.
    const auto notes = part.TakeNotes();
    ASSERT_EQ(notes.size(), id == 2 ? 1u : 0u);
    if (id == 2) {
      EXPECT_EQ(notes[0].track_id, 1u);
      EXPECT_EQ(notes[0].keep_out_r, 0.0);
    }
    part.OnStatus(Seen({At(id, "OBJECT", 5.1, 0)}), 6.6, true);
    EXPECT_FALSE(part.Holding()) << id;
  }
}

// Tracked anew a little beside it is still the object of the circle: taken away, that goes too.
TEST(ObstaclePart, ACircleMadeAheadGoesWithItsObjectTrackedAnew) {
  ObstaclePart part = PassedAhead();
  ObstacleTrackSample out = At(1, "OBJECT", 5, 0, kNone);
  out.in_view = false;
  part.OnStatus(Seen({out}), 3.1, true);
  part.OnStatus(Seen({}), 3.2, true);
  part.OnStatus(Seen({At(2, "OBJECT", 5.1, 0, kNone)}), 3.3, true);
  EXPECT_EQ(part.circles().size(), 1u);
  part.OnStatus(Seen({}), 3.4, true);
  EXPECT_TRUE(part.circles().empty());
}

TEST(ObstaclePart, BelowAvoidOrWithoutAFreshStatusNothingIsDrivenAround) {
  ObstaclePart part;
  part.SetMode(3, 2);
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 10);
  EXPECT_TRUE(part.AvoidDue(10).empty());
  part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 10);
  part.Tick(11.2);
  EXPECT_TRUE(part.AvoidDue(11.2).empty());
}

TEST(ObstaclePart, InsideItsCircleAnObjectHoldsNoMoreAPersonStillDoes) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  part.Avoid(part.AvoidDue(3.0));
  EXPECT_FALSE(part.Holding());
  ASSERT_EQ(part.circles().size(), 1u);
  Feed(part, Seen({At(1, "OBJECT", 5.05, 0)}), 3.1, 10, true);
  EXPECT_FALSE(part.Holding());
  // Its track ends out of view; a new track of the same thing is the circle's.
  part.OnStatus(Seen({At(1, "OBJECT", 5.05, 0, kStop, false)}), 10.05, true);
  Feed(part, Seen({At(7, "OBJECT", 5, 0.1)}), 10.1, 12, true);
  EXPECT_FALSE(part.Holding());
  EXPECT_EQ(part.circles()[0].follows, 7u);
  part.OnStatus(Seen({At(7, "OBJECT", 5, 0.1), At(8, "PERSON", 5, 0.2)}), 12.1, true);
  EXPECT_TRUE(part.Holding());
  // So does an object beside it that its circle does not take in.
  ObstaclePart other = Avoiding();
  Feed(other, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  other.Avoid(other.AvoidDue(3.0));
  other.OnStatus(Seen({At(1, "OBJECT", 5, 0), At(2, "OBJECT", 5, 0.6)}), 3.1, true);
  EXPECT_TRUE(other.Holding());
}

TEST(ObstaclePart, ACircleGoesOnceItsPlaceIsSeenFree) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  part.Avoid(part.AvoidDue(3.0));
  part.TakeNotes();
  // Its track ended out of view: the circle stays without one.
  part.OnStatus(Seen({At(1, "OBJECT", 5, 0, kNone, false)}), 3.1, true);
  part.OnStatus(Seen({}), 3.2, true);
  ASSERT_EQ(part.circles().size(), 1u);
  EXPECT_EQ(part.circles()[0].follows, 0u);
  EXPECT_FALSE(part.TakeCirclesChanged());
  // Found again and then seen free: it goes, and its entry loses it.
  part.OnStatus(Seen({At(3, "OBJECT", 5, 0, kNone)}), 3.3, true);
  part.OnStatus(Seen({}), 3.4, true);
  EXPECT_TRUE(part.circles().empty());
  EXPECT_TRUE(part.TakeCirclesChanged());
  const auto notes = part.TakeNotes();
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0].track_id, 1u);
  EXPECT_EQ(notes[0].action, "avoided");
  EXPECT_EQ(notes[0].keep_out_r, 0.0);
}

// A track that ends while the sensors do not see, or after a gap in the status, frees no circle.
TEST(ObstaclePart, ACircleStaysWhenItsTrackEndsWithoutSight) {
  for (const bool gap : {false, true}) {
    ObstaclePart part = Avoiding();
    Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
    part.Avoid(part.AvoidDue(3.0));
    part.OnStatus(Seen({At(1, "OBJECT", 5, 0, kNone)}), 3.1, true);
    part.OnStatus(Seen({}, gap), gap ? 3.1 + 10 : 3.2, true);
    EXPECT_EQ(part.circles().size(), 1u) << gap;
  }
}

TEST(ObstaclePart, ACircleGoesAfterHalfAnHourBelowAvoidAndWithTheJob) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  part.Avoid(part.AvoidDue(3.0));
  part.Tick(1802.9);
  EXPECT_EQ(part.circles().size(), 1u);
  part.Tick(1803.0);
  EXPECT_TRUE(part.circles().empty());
  part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  part.Avoid(part.AvoidDue(3.0));
  part.SetMode(2, 3);
  EXPECT_TRUE(part.circles().empty());
  part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  part.Avoid(part.AvoidDue(3.0));
  part.ClearCircles();
  EXPECT_TRUE(part.circles().empty());
  EXPECT_TRUE(part.TakeCirclesChanged());
}

TEST(ObstaclePart, WithoutAWayAroundTheHoldWaitsLikeStop) {
  ObstaclePart part = Avoiding();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  part.AvoidRefused();
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 3.1, 60);
  EXPECT_TRUE(part.Holding());
  EXPECT_TRUE(part.AvoidDue(60).empty());
  // A new hold asks again.
  Feed(part, Seen({}), 60.1, 70.2);
  EXPECT_FALSE(part.Holding());
  Feed(part, Seen({At(2, "OBJECT", 6, 0)}), 70.3, 73.4);
  EXPECT_EQ(part.AvoidDue(73.4).size(), 1u);
}

TEST(ObstaclePart, TheKeepOutRingHoldsTheCircle) {
  const AvoidCircle circle{1, 1, 2.0, -1.0, 0.5, 0.3, 0.0};
  for (const bool inner : {false, true}) {
    const double r = inner ? 0.3 : 0.5;
    const Ring ring = KeepOutRing(circle, inner);
    ASSERT_GE(ring.size(), 16u);
    for (size_t i = 0; i < ring.size(); ++i) {
      const Point2& a = ring[i];
      const Point2& b = ring[(i + 1) % ring.size()];
      // The middle of each edge touches the circle, the corners lie outside.
      EXPECT_NEAR(std::hypot((a.x + b.x) / 2 - 2.0, (a.y + b.y) / 2 + 1.0), r, 1e-9);
      EXPECT_GT(std::hypot(a.x - 2.0, a.y + 1.0), r);
    }
  }
}

namespace {

// The Tron: the bar in front reaches 0.623 m from base_link, the body is 0.47 m wide.
ObstaclePart WithBody() {
  ObstaclePart part;
  part.SetReach(0.623);
  part.SetWidth(0.47);
  return part;
}

// Good poses 0.02 m apart along the heading (backwards: against it), ending at (x, y).
void Drive(ObstaclePart& part, double x, double y, double heading, double length = 0.5, bool backwards = false) {
  const double way = backwards ? -1.0 : 1.0;
  for (double left = length; left > -1e-9; left -= 0.02) {
    part.OnGoodPose(x - way * left * std::cos(heading), y - way * left * std::sin(heading), heading);
  }
}

}  // namespace

TEST(ObstacleBump, AHitDrivingForwardsLeavesACircleAheadOfTheNoseInAnyMode) {
  for (const int mode : {0, 1, 2, 3}) {
    ObstaclePart part = WithBody();
    part.SetMode(mode, 3);
    Drive(part, 2.0, 1.0, M_PI / 2);
    ASSERT_TRUE(part.OnBump(10.0));
    // Not before the mower stands.
    EXPECT_FALSE(part.TakeBumped(10.9));
    EXPECT_TRUE(part.circles().empty());
    const auto circle = part.TakeBumped(11.0);
    ASSERT_TRUE(circle);
    EXPECT_FALSE(part.TakeBumped(11.1));
    // As wide as the body, 0.08 m beyond where it reaches turning on the spot.
    EXPECT_NEAR(circle->pass_r, 0.235, 1e-9);
    EXPECT_NEAR(circle->r, 0.535, 1e-9);
    EXPECT_NEAR(circle->x, 2.0, 1e-9);
    EXPECT_NEAR(circle->y, 1.0 + 0.623 + 0.08 + 0.235, 1e-9);
    EXPECT_EQ(circle->track_id, 0u);
    EXPECT_DOUBLE_EQ(circle->since, 10.0);
    ASSERT_EQ(part.circles().size(), 1u);
    EXPECT_TRUE(part.HasBumped());
    EXPECT_TRUE(part.TakeCirclesChanged());
    // The body turns on the spot without touching the inner ring.
    for (const auto& corner : KeepOutRing(*circle, true)) {
      EXPECT_GT(std::hypot(corner.x - 2.0, corner.y - 1.0), 0.623 + 0.075);
    }
    EXPECT_TRUE(part.TakeNotes().empty());
  }
}

TEST(ObstacleBump, NoCircleWithoutTravelForwardsOrWithoutTheBody) {
  // Turned on the spot since it drove.
  ObstaclePart part = WithBody();
  Drive(part, 2.0, 1.0, 0.0);
  part.OnGoodPose(2.0, 1.0, 0.6);
  EXPECT_FALSE(part.OnBump(10.0));
  EXPECT_FALSE(part.TakeBumped(11.0));
  // A turn within the angle still counts as forwards.
  part = WithBody();
  Drive(part, 2.0, 1.0, 0.0);
  part.OnGoodPose(2.0, 1.0, 0.3);
  EXPECT_TRUE(part.OnBump(10.0));
  // Backwards.
  part = WithBody();
  Drive(part, 2.0, 1.0, 0.0, 0.5, true);
  EXPECT_FALSE(part.OnBump(10.0));
  // Less than 0.10 m of trail.
  part = WithBody();
  Drive(part, 2.0, 1.0, 0.0, 0.08);
  EXPECT_FALSE(part.OnBump(10.0));
  // The trail ended: no pose, a bad one or a jump.
  part = WithBody();
  Drive(part, 2.0, 1.0, 0.0);
  part.TrailLost();
  EXPECT_FALSE(part.OnBump(10.0));
  part.OnGoodPose(2.0, 1.0, 0.0);
  EXPECT_FALSE(part.OnBump(10.0));
  // The body is not known.
  ObstaclePart bare;
  Drive(bare, 2.0, 1.0, 0.0);
  EXPECT_FALSE(bare.OnBump(10.0));
  bare.SetReach(0.623);
  EXPECT_FALSE(bare.OnBump(10.0));
  bare.SetWidth(0.47);
  EXPECT_TRUE(bare.OnBump(10.0));
}

TEST(ObstacleBump, TheCircleIsMadeWhereTheMowerCameToStand) {
  ObstaclePart part = WithBody();
  Drive(part, 2.0, 1.0, 0.0);
  ASSERT_TRUE(part.OnBump(10.0));
  // 0.04 m further on by the time it stands.
  part.OnGoodPose(2.04, 1.0, 0.0);
  auto circle = part.TakeBumped(11.0);
  ASSERT_TRUE(circle);
  EXPECT_NEAR(circle->x, 2.04 + 0.938, 1e-9);
  // Carried away meanwhile, or no good pose any more: where it was hit.
  part = WithBody();
  Drive(part, 2.0, 1.0, 0.0);
  ASSERT_TRUE(part.OnBump(10.0));
  part.OnGoodPose(2.3, 1.0, 0.0);
  circle = part.TakeBumped(11.0);
  ASSERT_TRUE(circle);
  EXPECT_NEAR(circle->x, 2.0 + 0.938, 1e-9);
  part = WithBody();
  Drive(part, 2.0, 1.0, 0.0);
  ASSERT_TRUE(part.OnBump(10.0));
  part.TrailLost();
  circle = part.TakeBumped(11.0);
  ASSERT_TRUE(circle);
  EXPECT_NEAR(circle->x, 2.0 + 0.938, 1e-9);
  EXPECT_NEAR(circle->y, 1.0, 1e-9);
}

TEST(ObstacleBump, ItsCirclesOutliveTheModeTheJobAndTheHalfHourAndGoWhenDropped) {
  ObstaclePart part = Avoiding();
  part.SetReach(0.623);
  part.SetWidth(0.47);
  Feed(part, Seen({At(1, "OBJECT", 5, 0)}), 0, 3.0);
  part.Avoid(part.AvoidDue(3.0));
  Drive(part, 2.0, 1.0, 0.0);
  ASSERT_TRUE(part.OnBump(10.0));
  ASSERT_TRUE(part.TakeBumped(11.0));
  ASSERT_EQ(part.circles().size(), 2u);
  part.TakeCirclesChanged();
  part.TakeNotes();
  // The end of a session of mowing takes the circles of the sensors only.
  part.ClearSeen();
  ASSERT_EQ(part.circles().size(), 1u);
  EXPECT_EQ(part.circles()[0].track_id, 0u);
  EXPECT_TRUE(part.TakeCirclesChanged());
  part.SetMode(0, 3);
  part.Tick(4000.0);
  EXPECT_EQ(part.circles().size(), 1u);
  EXPECT_FALSE(part.TakeCirclesChanged());
  EXPECT_TRUE(part.DropBumped());
  EXPECT_TRUE(part.circles().empty());
  EXPECT_FALSE(part.HasBumped());
  EXPECT_TRUE(part.TakeCirclesChanged());
  EXPECT_FALSE(part.DropBumped());
  // None of them was an entry of the list.
  for (const auto& note : part.TakeNotes()) EXPECT_NE(note.track_id, 0u);
  // A hit not made into a circle yet goes with them.
  Drive(part, 2.0, 1.0, 0.0);
  ASSERT_TRUE(part.OnBump(20.0));
  part.DropBumped();
  EXPECT_FALSE(part.TakeBumped(21.0));
}

TEST(ObstacleBump, NoTrackTakesItsCircleAndAnObjectInItHoldsNoMore) {
  ObstaclePart part = WithBody();
  part.SetMode(3, 3);
  Drive(part, 2.0, 1.0, 0.0);
  ASSERT_TRUE(part.OnBump(10.0));
  const auto circle = part.TakeBumped(11.0);
  ASSERT_TRUE(circle);
  // An object seen in it and then seen gone: the bumper found what no sensor stopped for, the circle stays.
  part.OnStatus(Seen({At(4, "OBJECT", circle->x, circle->y)}), 11.1, false);
  EXPECT_FALSE(part.Holding());
  part.OnStatus(Seen({}), 11.2, false);
  ASSERT_EQ(part.circles().size(), 1u);
  EXPECT_EQ(part.circles()[0].follows, 0u);
  part.OnStatus(Seen({At(5, "PERSON", circle->x, circle->y)}), 11.3, false);
  EXPECT_TRUE(part.Holding());
}

TEST(ObstacleBump, TheOldestGoesBeyondEight) {
  ObstaclePart part = WithBody();
  for (int i = 0; i < 9; ++i) {
    Drive(part, 2.0, i, 0.0);
    ASSERT_TRUE(part.OnBump(10.0 * i));
    ASSERT_TRUE(part.TakeBumped(10.0 * i + 1.0));
  }
  ASSERT_EQ(part.circles().size(), 8u);
  EXPECT_NEAR(part.circles().front().y, 1.0, 1e-9);
  EXPECT_NEAR(part.circles().back().y, 8.0, 1e-9);
}

TEST(ObstacleBump, TheMessageForTheMapTellsEveryCircleWithItsSource) {
  const std::vector<AvoidCircle> circles{{0, 0, 2.0004, -1.0, 0.535, 0.235, 100.0}, {7, 7, 4.0, 3.0, 0.6, 0.4, 130.4}};
  EXPECT_EQ(KeepOutMessage(circles, 1000.0),
            json::parse(R"({"circles":[{"x":2.0,"y":-1.0,"r":0.535,"source":"bumper","since":1100},
                           {"x":4.0,"y":3.0,"r":0.6,"source":"vision","since":1130,"track_id":7}]})"));
  EXPECT_EQ(KeepOutMessage({}, 1000.0).dump(), R"({"circles":[]})");
}

namespace {

// A thing behind the back of the mower: in the stop zone behind, none ahead.
ObstacleTrackSample Behind(uint32_t id, const char* kind, double behind = 0.7) {
  ObstacleTrackSample track = Track(id, kind, kNone, -1.5);
  track.behind = behind;
  track.zone_behind = kStop;
  return track;
}

}  // namespace

TEST(ObstaclePart, BackwardsTheZoneBehindHolds) {
  ObstaclePart part = Armed();
  part.OnStatus(Seen({Behind(1, "OBJECT")}), 0, true);
  EXPECT_FALSE(part.Holding());
  part.SetMotion(true, false);
  part.OnStatus(Seen({Behind(1, "OBJECT")}), 0.1, true);
  EXPECT_TRUE(part.Holding());
  // Ahead does not count backwards.
  ObstaclePart ahead = Armed();
  ahead.SetMotion(true, false);
  ahead.OnStatus(Seen({Track(2, "PERSON", kStop, 0.7)}), 0, true);
  EXPECT_FALSE(ahead.Holding());
}

TEST(ObstaclePart, OnlyPersonsAndAnimalsHoldWhereAsked) {
  ObstaclePart part = Armed();
  part.SetMotion(true, true);
  part.OnStatus(Seen({Behind(1, "OBJECT"), Behind(2, "UNKNOWN")}), 0, true);
  EXPECT_FALSE(part.Holding());
  part.OnStatus(Seen({Behind(1, "OBJECT"), Behind(3, "ANIMAL")}), 0.1, true);
  EXPECT_TRUE(part.Holding());
  EXPECT_EQ(part.Why().fields.at("kind"), "ANIMAL");
}

TEST(ObstaclePart, BackwardsFreeCountsOnlyWhileTheWatchSees) {
  ObstaclePart part = Armed();
  part.SetMotion(true, true);
  part.OnStatus(Seen({Behind(1, "PERSON")}), 0, true);
  ASSERT_TRUE(part.Holding());
  // The sensors ahead see, the watch does not: nothing behind is seen free.
  ObstacleSample blind = Seen({});
  blind.watch_sight = false;
  blind.watch_reason = "TOO_DARK";
  blind.watch_source = "rear";
  Feed(part, blind, 0.1, 20.0);
  EXPECT_TRUE(part.Holding());
  EXPECT_FALSE(part.WatchSees());
  Feed(part, Seen({}), 20.1, 30.0);
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({}), 30.15, false);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, BackwardsAThingRightAtTheBackWaitsThirtySeconds) {
  ObstaclePart part = Armed();
  part.SetMotion(true, false);
  part.OnStatus(Seen({Behind(1, "OBJECT", 0.3)}), 0, true);
  Feed(part, Seen({}), 0.1, 30.0);
  EXPECT_TRUE(part.Holding());
  part.OnStatus(Seen({}), 30.15, false);
  EXPECT_FALSE(part.Holding());
}

TEST(ObstaclePart, WhetherTheMowerLooksBehind) {
  const auto blind = [](const char* reason) {
    ObstacleSample sample = Seen({});
    sample.watch_sight = false;
    sample.watch_reason = reason;
    sample.watch_source = "rear";
    return sample;
  };
  // Without such a sensor, as the NX60i.
  ObstaclePart none = Armed();
  EXPECT_STREQ(none.RearWatch(), "none");
  EXPECT_FALSE(none.Watches());
  ObstaclePart part = Armed();
  part.SetWatch("rear");
  EXPECT_STREQ(part.RearWatch(), "watching");
  for (const int mode : {0, 1}) {
    part.SetMode(mode, 3);
    EXPECT_STREQ(part.RearWatch(), "off") << mode;
    EXPECT_FALSE(part.Watches());
  }
  part.SetMode(2, 3);
  EXPECT_STREQ(part.RearWatch(), "watching");
  // Dark or nobody asked: it waits for the sight.
  part.OnStatus(blind("TOO_DARK"), 0, false);
  EXPECT_STREQ(part.RearWatch(), "watching");
  // Not set up it stays, also once nobody asks any more or the sensors are off.
  part.OnStatus(blind("NOT_SET_UP"), 1, false);
  EXPECT_STREQ(part.RearWatch(), "none");
  EXPECT_FALSE(part.Watches());
  part.OnStatus(blind("NO_SIGNAL"), 2, false);
  EXPECT_STREQ(part.RearWatch(), "none");
  part.SetMode(0, 3);
  EXPECT_STREQ(part.RearWatch(), "none");
  part.SetMode(2, 3);
  part.OnStatus(Seen({}), 3, false);
  EXPECT_STREQ(part.RearWatch(), "watching");
}

TEST(ObstaclePart, TheWatchSeesOnlyByAFreshStatus) {
  ObstaclePart part = Armed();
  part.SetWatch("rear");
  EXPECT_FALSE(part.WatchSees());
  EXPECT_EQ(part.WatchReason(), "NO_SIGNAL");
  EXPECT_EQ(part.WatchSource(), "rear");
  part.OnStatus(Seen({}), 0, false);
  EXPECT_TRUE(part.WatchSees());
  EXPECT_EQ(part.WatchReason(), "");
  part.Tick(1.5);
  EXPECT_FALSE(part.WatchSees());
  EXPECT_EQ(part.WatchReason(), "NO_SIGNAL");
  ObstacleSample dark = Seen({});
  dark.watch_sight = false;
  dark.watch_reason = "TOO_DARK";
  dark.watch_source = "rear";
  part.OnStatus(dark, 2.0, false);
  EXPECT_EQ(part.WatchReason(), "TOO_DARK");
  EXPECT_EQ(part.WatchSource(), "rear");
}
