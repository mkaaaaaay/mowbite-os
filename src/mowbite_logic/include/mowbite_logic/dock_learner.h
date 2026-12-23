#ifndef MOWBITE_LOGIC_DOCK_LEARNER_H
#define MOWBITE_LOGIC_DOCK_LEARNER_H

#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

namespace mowbite_logic {

using json = nlohmann::ordered_json;

// Where base_link stood on the station in the frame of the recorded one: m past it along the way in, m left of its
// line, rad off the heading the mower has there.
struct StationOffset {
  double along = 0;
  double across = 0;
  double heading = 0;
};

// The fixed limits of a platform for what docking learns. The learned station moves the line only while its median
// lies within along, across and heading.
struct DockLearnLimits {
  double along = 0.05;
  double across = 0.03;
  double heading = 3.0 * M_PI / 180.0;
  // m the contact stretch reaches past the learned first contact.
  double contact_margin = 0.03;
  // m the correction of the odometry moves the end of a contact stretch without a fix at most.
  double odometry = 0.02;
};

// What a confirmed docking by the position tells: base_link on the station; the first raw contact (m past the
// station along its line) when the position was fixed there; the odometry offset (m along the line the pose without
// a fix at the contact stood ahead of the fixed one after the confirmation) when the fix went after the gate and came
// back.
struct DockedSample {
  std::optional<StationOffset> station;
  std::optional<double> contact_along;
  std::optional<double> odometry;
};

// The quality of the contacts from the history: the median s from the contact to the confirmed charge and the median
// current over the last kQualityTries docked tries, the losses on the station in IDLE within kQualityDays, the tries
// among the last kQualityTries with a nudge (D6).
struct ContactQuality {
  std::optional<double> confirm_time;
  std::optional<double> current;
  int losses = 0;
  int nudges = 0;
};

// What docking learns at the station (D4, D8) and the losses of the contact on it (D10), without ROS; kept in
// <data_dir>/docking_learned.json. Each value is the median of the last kSamples samples, at least kMinSamples.
class DockLearner {
 public:
  static constexpr size_t kSamples = 5;
  static constexpr size_t kMinSamples = 3;
  // Samples in a row outside of the limits that tell DOCK_MOVED.
  static constexpr size_t kMovedInRow = 3;
  static constexpr int kQualityTries = 10;
  static constexpr double kQualityDays = 7.0;
  // Above kConfirmFactor times the expected s, kLossesLimit losses or kNudgesLimit nudges the contacts want a look;
  // DOCK_CONTACTS_CHECK at most once in kQualityDays.
  static constexpr double kConfirmFactor = 2.0;
  static constexpr int kLossesLimit = 3;
  static constexpr int kNudgesLimit = 3;
  static constexpr size_t kMaxLosses = 32;
  static constexpr char kFile[] = "docking_learned.json";

  explicit DockLearner(const DockLearnLimits& limits = DockLearnLimits()) : limits_(limits) {}

  void SetLimits(const DockLearnLimits& limits) { limits_ = limits; }
  const DockLearnLimits& limits() const { return limits_; }

  // Takes the samples of a confirmed docking; true when the station sample makes kMovedInRow in a row outside of the
  // limits for the first time since the last one within them or a reset (DOCK_MOVED).
  bool AddDocked(const DockedSample& sample);
  // The learned station while its median lies within the limits.
  std::optional<StationOffset> Station() const;
  // The median of the station samples, also outside of the limits; none below kMinSamples.
  std::optional<StationOffset> StationMedian() const;
  // m past the station the contact stretch ends: the median first contact plus contact_margin, within 0 and overshoot;
  // shift_along: m the line was moved along by the learned station.
  std::optional<double> ContactEnd(double overshoot, double shift_along = 0.0) const;
  std::optional<double> ContactMedian() const;
  // The correction of the odometry within its limit.
  std::optional<double> OdometryOffset() const;
  // Forgets what was learned, the losses and the last hint stay.
  void Reset();
  // The station of the map (x, y m, heading rad) the samples belong to: another one forgets them and docked_last.
  void SetStation(double x, double y, double heading);
  // Whether the last try to dock at this station ended on it.
  void SetDockedLast(bool docked);
  bool docked_last() const { return docked_last_; }

  // A loss of the contact in IDLE without the mower moving, at unix s.
  void AddLoss(int64_t unix_s);
  int LossesSince(int64_t unix_s) const;
  // Whether DOCK_CONTACTS_CHECK is due at unix s for quality, expected_confirm s; marks it told when it is.
  bool ContactsCheckDue(const ContactQuality& quality, double expected_confirm, int64_t unix_s);

  // {for: [x, y, heading] or null, station: [...], contact: [...], odometry: [...], moved_in_row, moved_told,
  // docked_last, losses: [...], contacts_told}.
  json ToJson() const;
  // From the file; what does not fit is left out, the samples and docked_last also where they belong to another station
  // than the one set already.
  void Restore(const json& file);
  // Counts each change, for the file.
  uint64_t version() const { return version_; }

 private:
  DockLearnLimits limits_;
  std::optional<StationOffset> for_;
  std::deque<StationOffset> station_;
  std::deque<double> contact_;
  std::deque<double> odometry_;
  size_t moved_in_row_ = 0;
  bool moved_told_ = false;
  bool docked_last_ = false;
  std::deque<int64_t> losses_;
  std::optional<int64_t> contacts_told_;
  uint64_t version_ = 0;
};

// The quality of the contacts from the tries of the history (oldest first) and the learner's losses at unix s.
ContactQuality ContactQualityOf(const std::deque<json>& tries, const DockLearner& learner, int64_t unix_s);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_DOCK_LEARNER_H
