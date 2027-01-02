#include "tron_gnss/gnss_tracker.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace tron {

namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kDayS = 86400.0;

// current_s - previous_s across midnight as well.
double Elapsed(double previous_s, double current_s) {
  double d = current_s - previous_s;
  if (d < -kDayS / 2) d += kDayS;
  return d;
}

// Later within half a day, across midnight as well. A step back counts as not advancing once, the next GGA is
// compared with it.
bool Advances(double previous_s, double current_s) {
  const double d = Elapsed(previous_s, current_s);
  return d > 0.0 && d < kDayS / 2;
}

double Way(const Enu& a, const Enu& b) {
  return std::hypot(b.east - a.east, b.north - a.north);
}

}  // namespace

std::string ConfigError(const GnssConfig& config) {
  const std::vector<std::pair<const char*, double>> above_zero = {
      {"accuracy_rtk_fixed", config.accuracy_rtk_fixed_m},
      {"accuracy_rtk_float", config.accuracy_rtk_float_m},
      {"accuracy_dgps", config.accuracy_dgps_m},
      {"accuracy_single", config.accuracy_single_m},
      {"accuracy_dead_reckoning", config.accuracy_dead_reckoning_m},
      {"min_accuracy_not_fixed", config.min_accuracy_not_fixed_m},
      {"gst_max_age", config.gst_max_age_s},
  };
  for (const auto& [name, value] : above_zero) {
    if (!std::isfinite(value) || value <= 0.0) return std::string(name) + " must be finite and above 0";
  }
  if (!std::isfinite(config.gst_fixed_max_m) || config.gst_fixed_max_m < 0.0) {
    return "gst_fixed_max must be finite and not below 0";
  }
  return {};
}

void GnssTracker::SetMotion(bool valid, const std::optional<double>& speed, const std::optional<double>& course,
                            double now_s) {
  if (valid && speed && course) {
    motion_ = Motion{*speed, *course, now_s};
  } else {
    motion_.reset();
  }
}

void GnssTracker::SetGst(const GstData& gst, double now_s) {
  std::optional<double> sigma;
  for (const auto& value : {gst.semi_major_m, gst.lat_m, gst.lon_m}) {
    if (value) sigma = std::max(sigma.value_or(0.0), *value);
  }
  // Another estimate for the same epoch (another talker): the worst counts, one without figures takes none away.
  if (gst_ && std::fabs(Elapsed(gst_->utc_s, gst.utc_s)) < 1e-6 && now_s - gst_->received_s <= config_.gst_max_age_s) {
    if (sigma) gst_->sigma_m = std::max(gst_->sigma_m, *sigma);
    return;
  }
  // An epoch without an estimate leaves none for the next GGA either.
  if (sigma) {
    const bool after_its_gga = last_gga_utc_s_ && std::fabs(Elapsed(*last_gga_utc_s_, gst.utc_s)) < 1e-6;
    gst_ = Gst{gst.utc_s, *sigma, now_s, after_its_gga ? std::optional<int>(last_gga_quality_) : std::nullopt};
  } else {
    gst_.reset();
  }
}

std::optional<double> GnssTracker::GstFor(double utc_s, int quality, double now_s) const {
  if (!gst_) return std::nullopt;
  const double d = Elapsed(gst_->utc_s, utc_s);
  if (d < -1e-6 || d > config_.gst_max_age_s + 1e-6) return std::nullopt;
  // The time of day alone repeats after a day.
  if (now_s - gst_->received_s > config_.gst_max_age_s + 1e-6) return std::nullopt;
  // An earlier epoch's estimate only for the same kind of solution.
  if (d > 1e-6 && gst_->quality != quality) return std::nullopt;
  return gst_->sigma_m;
}

void GnssTracker::Count(const GnssPose& pose, const std::optional<double>& sigma) {
  if (!sigma) {
    gst_stats_.without++;
    return;
  }
  GstStats::Range& range = pose.solution == Solution::kRtkFixed   ? gst_stats_.fixed
                           : pose.solution == Solution::kRtkFloat ? gst_stats_.float_
                                                                  : gst_stats_.other;
  range.count++;
  range.sum_m += *sigma;
  range.max_m = std::max(range.max_m, *sigma);
}

std::optional<GnssPose> GnssTracker::Update(const NmeaMessage& message, double now_s) {
  switch (message.type) {
    case NmeaMessage::Type::kRmc:
      SetMotion(message.rmc.valid, message.rmc.speed_mps, message.rmc.course_deg, now_s);
      return std::nullopt;
    case NmeaMessage::Type::kVtg:
      SetMotion(message.vtg.valid, message.vtg.speed_mps, message.vtg.course_deg, now_s);
      return std::nullopt;
    case NmeaMessage::Type::kGst:
      SetGst(message.gst, now_s);
      return std::nullopt;
    case NmeaMessage::Type::kBoardRtk:
    case NmeaMessage::Type::kBoardVersion: return std::nullopt;
    case NmeaMessage::Type::kGga: break;
  }

  const GgaData& gga = message.gga;
  const bool advanced = !last_gga_utc_s_ || Advances(*last_gga_utc_s_, gga.utc_s);
  last_gga_utc_s_ = gga.utc_s;
  last_gga_quality_ = gga.quality;
  if (!advanced) {
    stale_gga_++;
    return std::nullopt;
  }
  // An epoch that gives no pose is not RTK fixed either: the run of fixed positions ends with it.
  if (!gga.lat_deg || !gga.lon_deg) {
    fixes_.clear();
    return std::nullopt;
  }
  const std::optional<double> sigma = GstFor(gga.utc_s, gga.quality, now_s);
  // The receiver's estimate where there is one, never better than least; the nominal figure without.
  auto accuracy = [&sigma](double nominal, double least) { return sigma ? std::max(*sigma, least) : nominal; };
  const double least = config_.min_accuracy_not_fixed_m;
  // The age and the source of the corrections, which RTK fixed and float rest on.
  std::optional<double> age = gga.correction_age_s;
  const bool before_host =
      host_required_ && (!host_correction_age_s_ || !host_passing_s_ || (age && *age >= *host_passing_s_));
  // The host counts only while NTRIP is set up: corrections it passed before stay out of a fix over LoRa.
  if (age && host_required_ && host_correction_age_s_) age = std::max(*age, *host_correction_age_s_);
  const bool fresh = !before_host && age && *age <= config_.max_correction_age_s;
  // Without fresh corrections from the expected source a solution may rest on old or other data, and a fixed one the
  // receiver itself doubts may be a wrong one: worth no more than float, however sure the receiver is.
  const double doubtful_m = std::max(sigma.value_or(0.0), config_.accuracy_rtk_float_m);
  GnssPose pose;
  switch (gga.quality) {
    case static_cast<int>(FixQuality::kSingle):
      pose.solution = Solution::kSingle;
      pose.accuracy_m = accuracy(config_.accuracy_single_m, least);
      break;
    case static_cast<int>(FixQuality::kDgps):
      pose.solution = Solution::kDgps;
      pose.accuracy_m = accuracy(config_.accuracy_dgps_m, least);
      break;
    case static_cast<int>(FixQuality::kRtkFixed): {
      const bool uncertain = config_.gst_fixed_max_m > 0 && sigma && *sigma > config_.gst_fixed_max_m;
      if (fresh && !uncertain) {
        pose.solution = Solution::kRtkFixed;
        pose.accuracy_m = accuracy(config_.accuracy_rtk_fixed_m, config_.accuracy_rtk_fixed_m);
        break;
      }
      if (before_host) {
        fixed_before_host_++;
      } else if (!fresh) {
        old_corrections_++;
        last_old_correction_age_ = age;
      } else {
        uncertain_fixed_++;
        last_uncertain_sigma_m_ = *sigma;
      }
      pose.solution = Solution::kRtkFloat;
      pose.accuracy_m = doubtful_m;
      break;
    }
    case static_cast<int>(FixQuality::kRtkFloat):
      pose.solution = Solution::kRtkFloat;
      pose.accuracy_m = fresh ? accuracy(config_.accuracy_rtk_float_m, least) : doubtful_m;
      break;
    case static_cast<int>(FixQuality::kDeadReckoning):
      pose.solution = Solution::kDeadReckoning;
      pose.accuracy_m = accuracy(config_.accuracy_dead_reckoning_m, least);
      break;
    default:
      fixes_.clear();
      return std::nullopt;
  }
  Count(pose, sigma);
  pose.sensor_stamp_ms = static_cast<uint32_t>(std::lround(gga.utc_s * 1000.0));
  pose.satellites = gga.satellites;
  pose.lat_deg = *gga.lat_deg;
  pose.lon_deg = *gga.lon_deg;
  pose.height_m = gga.altitude_m.value_or(0.0) + gga.geoid_separation_m.value_or(0.0);
  if (!frame_) return pose;
  pose.has_position = true;
  pose.position = frame_->ToMap(pose.lat_deg, pose.lon_deg, pose.height_m);

  if (config_.motion_from_fixes) {
    if (pose.solution == Solution::kRtkFixed) {
      fixes_.push_back(Fix{gga.utc_s, pose.position});
    } else {
      fixes_.clear();
    }
    MotionFromFixes(pose);
  } else if (motion_ && now_s - motion_->time_s <= config_.motion_max_age_s) {
    double course = motion_->course_deg * kDegToRad;
    pose.motion_valid = true;
    const Enu motion = frame_->TrueToMap(motion_->speed_mps * std::sin(course), motion_->speed_mps * std::cos(course));
    pose.motion_east_mps = motion.east;
    pose.motion_north_mps = motion.north;
    pose.motion_heading = std::atan2(pose.motion_north_mps, pose.motion_east_mps);
  }
  return pose;
}

void GnssTracker::MotionFromFixes(GnssPose& pose) {
  if (fixes_.empty()) return;
  const Fix& newest = fixes_.back();
  while (Elapsed(fixes_.front().utc_s, newest.utc_s) > config_.motion_max_window_s + 1e-6) fixes_.pop_front();
  // The latest position far enough away: the shortest window with the way.
  size_t start = fixes_.size();
  for (size_t i = fixes_.size() - 1; i-- > 0;) {
    if (Way(fixes_[i].position, newest.position) >= config_.motion_min_way_m) {
      start = i;
      break;
    }
  }
  if (start == fixes_.size()) return;
  const Fix& oldest = fixes_[start];
  const double dt = Elapsed(oldest.utc_s, newest.utc_s);
  if (!(dt > 0.0)) return;
  // The position nearest the middle in time splits the way in two halves of one direction and about the same length:
  // starting or stopping within the window gives none, so the vector is never one of a motion already over.
  const double middle_s = dt / 2.0;
  size_t mid = start;
  for (size_t i = start; i < fixes_.size(); i++) {
    if (std::fabs(Elapsed(oldest.utc_s, fixes_[i].utc_s) - middle_s) <
        std::fabs(Elapsed(oldest.utc_s, fixes_[mid].utc_s) - middle_s)) {
      mid = i;
    }
  }
  const Enu& a = oldest.position;
  const Enu& m = fixes_[mid].position;
  const Enu& b = newest.position;
  const double whole = Way(a, b);
  if (Way(a, m) < whole / 3.0 || Way(m, b) < whole / 3.0) return;
  const double first = std::atan2(m.north - a.north, m.east - a.east);
  const double second = std::atan2(b.north - m.north, b.east - m.east);
  const double bend = std::fabs(std::remainder(second - first, 2.0 * M_PI));
  if (bend > config_.motion_straight_deg * kDegToRad) return;
  pose.motion_valid = true;
  pose.motion_east_mps = (b.east - a.east) / dt;
  pose.motion_north_mps = (b.north - a.north) / dt;
  pose.motion_heading = std::atan2(pose.motion_north_mps, pose.motion_east_mps);
  pose.motion_window_s = dt;
}

}  // namespace tron
