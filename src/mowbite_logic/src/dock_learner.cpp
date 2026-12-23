#include "mowbite_logic/dock_learner.h"

#include <algorithm>
#include <vector>

namespace mowbite_logic {

namespace {

constexpr double kDayS = 86400.0;

std::optional<double> Median(std::vector<double> values) {
  if (values.size() < DockLearner::kMinSamples) return std::nullopt;
  std::sort(values.begin(), values.end());
  const size_t mid = values.size() / 2;
  return values.size() % 2 ? values[mid] : (values[mid - 1] + values[mid]) / 2.0;
}

template <typename T>
void Keep(std::deque<T>* samples, const T& value, size_t limit) {
  samples->push_back(value);
  while (samples->size() > limit) samples->pop_front();
}

bool Within(const StationOffset& offset, const DockLearnLimits& limits) {
  return std::abs(offset.along) <= limits.along && std::abs(offset.across) <= limits.across &&
         std::abs(offset.heading) <= limits.heading;
}

bool Finite(const json& value) {
  return value.is_number() && std::isfinite(value.get<double>());
}

// Within a mm and a tenth of a degree: the same station.
bool SameStation(const StationOffset& a, const StationOffset& b) {
  return std::hypot(a.along - b.along, a.across - b.across) <= 0.001 &&
         std::abs(std::remainder(a.heading - b.heading, 2 * M_PI)) <= 0.1 * M_PI / 180.0;
}

std::optional<StationOffset> Triple(const json& v) {
  if (!v.is_array() || v.size() != 3 || !Finite(v[0]) || !Finite(v[1]) || !Finite(v[2])) return std::nullopt;
  return StationOffset{v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}

}  // namespace

bool DockLearner::AddDocked(const DockedSample& sample) {
  bool moved = false;
  if (sample.station) {
    Keep(&station_, *sample.station, kSamples);
    if (Within(*sample.station, limits_)) {
      moved_in_row_ = 0;
      moved_told_ = false;
    } else if (++moved_in_row_ >= kMovedInRow && !moved_told_) {
      moved_told_ = true;
      moved = true;
    }
  }
  if (sample.contact_along) Keep(&contact_, *sample.contact_along, kSamples);
  if (sample.odometry) Keep(&odometry_, *sample.odometry, kSamples);
  if (sample.station || sample.contact_along || sample.odometry) ++version_;
  return moved;
}

std::optional<StationOffset> DockLearner::StationMedian() const {
  std::vector<double> along;
  std::vector<double> across;
  std::vector<double> heading;
  for (const auto& s : station_) {
    along.push_back(s.along);
    across.push_back(s.across);
    heading.push_back(s.heading);
  }
  const auto a = Median(along);
  if (!a) return std::nullopt;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): the same count of samples
  return StationOffset{*a, *Median(across), *Median(heading)};
}

std::optional<StationOffset> DockLearner::Station() const {
  const auto median = StationMedian();
  if (!median || !Within(*median, limits_)) return std::nullopt;
  return median;
}

std::optional<double> DockLearner::ContactMedian() const {
  return Median({contact_.begin(), contact_.end()});
}

std::optional<double> DockLearner::ContactEnd(double overshoot, double shift_along) const {
  const auto median = ContactMedian();
  if (!median) return std::nullopt;
  return std::clamp(*median - shift_along + limits_.contact_margin, 0.0, std::max(overshoot, 0.0));
}

std::optional<double> DockLearner::OdometryOffset() const {
  const auto median = Median({odometry_.begin(), odometry_.end()});
  if (!median) return std::nullopt;
  return std::clamp(*median, -limits_.odometry, limits_.odometry);
}

void DockLearner::Reset() {
  station_.clear();
  contact_.clear();
  odometry_.clear();
  moved_in_row_ = 0;
  moved_told_ = false;
  ++version_;
}

void DockLearner::SetStation(double x, double y, double heading) {
  const StationOffset now{x, y, heading};
  if (for_ && SameStation(*for_, now)) return;
  if (for_) {
    Reset();
    docked_last_ = false;
  }
  for_ = now;
  ++version_;
}

void DockLearner::SetDockedLast(bool docked) {
  if (docked == docked_last_) return;
  docked_last_ = docked;
  ++version_;
}

void DockLearner::AddLoss(int64_t unix_s) {
  Keep(&losses_, unix_s, kMaxLosses);
  ++version_;
}

int DockLearner::LossesSince(int64_t unix_s) const {
  return static_cast<int>(std::count_if(losses_.begin(), losses_.end(), [unix_s](int64_t t) { return t >= unix_s; }));
}

bool DockLearner::ContactsCheckDue(const ContactQuality& quality, double expected_confirm, int64_t unix_s) {
  const bool slow = quality.confirm_time && *quality.confirm_time > kConfirmFactor * expected_confirm;
  const bool bad = slow || quality.losses >= kLossesLimit || quality.nudges >= kNudgesLimit;
  if (!bad) return false;
  if (contacts_told_ && unix_s - *contacts_told_ < kQualityDays * kDayS) return false;
  contacts_told_ = unix_s;
  ++version_;
  return true;
}

json DockLearner::ToJson() const {
  json station = json::array();
  for (const auto& s : station_) station.push_back({s.along, s.across, s.heading});
  return json{{"for", for_ ? json{for_->along, for_->across, for_->heading} : json()},
              {"station", std::move(station)},
              {"contact", json(contact_)},
              {"odometry", json(odometry_)},
              {"moved_in_row", moved_in_row_},
              {"moved_told", moved_told_},
              {"docked_last", docked_last_},
              {"losses", json(losses_)},
              {"contacts_told", contacts_told_ ? json(*contacts_told_) : json()}};
}

void DockLearner::Restore(const json& file) {
  station_.clear();
  contact_.clear();
  odometry_.clear();
  losses_.clear();
  moved_in_row_ = 0;
  moved_told_ = docked_last_ = false;
  contacts_told_.reset();
  ++version_;
  if (!file.is_object()) return;
  const auto saved_for = file.contains("for") ? Triple(file["for"]) : std::nullopt;
  const bool same = !for_ || (saved_for && SameStation(*for_, *saved_for));
  if (!for_) for_ = saved_for;
  if (same && file.contains("station") && file["station"].is_array()) {
    for (const auto& s : file["station"]) {
      if (const auto offset = Triple(s)) Keep(&station_, *offset, kSamples);
    }
  }
  const auto numbers = [&file](const char* key, std::deque<double>* out) {
    if (!file.contains(key) || !file[key].is_array()) return;
    for (const auto& v : file[key]) {
      if (Finite(v)) Keep(out, v.get<double>(), kSamples);
    }
  };
  if (same) {
    numbers("contact", &contact_);
    numbers("odometry", &odometry_);
    if (file.contains("moved_in_row") && file["moved_in_row"].is_number_integer() &&
        file["moved_in_row"].get<int64_t>() >= 0) {
      moved_in_row_ = std::min<size_t>(file["moved_in_row"].get<size_t>(), kSamples);
    }
    if (file.contains("moved_told") && file["moved_told"].is_boolean()) moved_told_ = file["moved_told"].get<bool>();
    if (file.contains("docked_last") && file["docked_last"].is_boolean()) {
      docked_last_ = file["docked_last"].get<bool>();
    }
  }
  if (file.contains("losses") && file["losses"].is_array()) {
    for (const auto& v : file["losses"]) {
      if (v.is_number_integer()) Keep(&losses_, v.get<int64_t>(), kMaxLosses);
    }
  }
  if (file.contains("contacts_told") && file["contacts_told"].is_number_integer()) {
    contacts_told_ = file["contacts_told"].get<int64_t>();
  }
}

ContactQuality ContactQualityOf(const std::deque<json>& tries, const DockLearner& learner, int64_t unix_s) {
  ContactQuality quality;
  std::vector<double> confirm;
  std::vector<double> current;
  int seen = 0;
  for (auto it = tries.rbegin(); it != tries.rend() && seen < DockLearner::kQualityTries; ++it, ++seen) {
    const json& t = *it;
    if (t.contains("nudges") && t["nudges"].is_number() && t["nudges"].get<double>() > 0) quality.nudges++;
    if (t.value("result", json()) != "docked" || !t.contains("contact") || !t["contact"].is_object()) continue;
    const json& c = t["contact"];
    if (c.contains("charge_s") && Finite(c["charge_s"])) confirm.push_back(c["charge_s"].get<double>());
    if (c.contains("current") && Finite(c["current"])) current.push_back(c["current"].get<double>());
  }
  quality.confirm_time = Median(confirm);
  quality.current = Median(current);
  quality.losses = learner.LossesSince(unix_s - static_cast<int64_t>(DockLearner::kQualityDays * kDayS));
  return quality;
}

}  // namespace mowbite_logic
