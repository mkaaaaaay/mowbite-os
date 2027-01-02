#ifndef TRON_GNSS_GNSS_TRACKER_H
#define TRON_GNSS_GNSS_TRACKER_H

#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <string>

#include "mowbite_gnss/geodesy.h"
#include "mowbite_gnss/solution.h"
#include "tron_gnss/nmea.h"

namespace tron {

using mowbite_gnss::Enu;
using mowbite_gnss::LocalFrame;
using mowbite_gnss::Solution;

struct GnssConfig {
  // Accuracy per fix type while the receiver gives no error estimate (GST) for the epoch. With one, the estimate
  // counts, never better than accuracy_rtk_fixed_m for RTK fixed (driving on Tron 1: p90 1.5 cm, 2026-11-15) and never
  // better than min_accuracy_not_fixed_m for the rest. A fixed solution counted as float, and float on corrections a
  // fixed one would not count on, is worth no more than accuracy_rtk_float_m, whatever the receiver estimates.
  double accuracy_rtk_fixed_m = 0.02;
  double accuracy_rtk_float_m = 0.3;
  double accuracy_dgps_m = 1.0;
  double accuracy_single_m = 3.0;
  double accuracy_dead_reckoning_m = 5.0;
  double min_accuracy_not_fixed_m = 0.05;
  // Where the motion vector comes from: the speed and course of the receiver (RMC, VTG), or the RTK fixed positions
  // themselves. The RTK board of the Tron (LG290P, firmware 0.9.50) holds its course at one value at mowing speed
  // (285.91 in every RMC while driving, measured 2026-11-15), so there it is the positions.
  bool motion_from_fixes = true;
  // Receiver: speed and course older than this are not used as motion vector.
  double motion_max_age_s = 1.0;
  // Positions: from the newest RTK fixed position back to the latest one at least motion_min_way_m away, within
  // motion_max_window_s, with only RTK fixed positions between; the way through the middle position has to bend by no
  // more than motion_straight_deg, so that a turn gives no course late by half the window, and each half has to be at
  // least a third of it, so that a start or a stop gives none.
  double motion_min_way_m = 0.10;
  double motion_max_window_s = 1.5;
  double motion_straight_deg = 5.0;
  // A receiver can hold RTK for a while after its corrections stop. Fixed counts as float when the corrections are
  // older than this or of unknown age, float is then worth accuracy_rtk_float_m at best.
  double max_correction_age_s = 30.0;
  // RTK fixed counts as float while the receiver's own error estimate (GST, worst axis, 1 sigma) is above this, the
  // accuracy mowing needs anyway (max_position_accuracy), so that it stops no more often; 0 turns it off. The estimate
  // of the GGA's epoch counts, else the latest one at most gst_max_age_s before it, by the receiver's time of day and
  // by the host's clock, and only if the GGA of its epoch had the same fix quality: the estimate of a fixed solution
  // says nothing about the float one after it. Of several estimates for one epoch the worst counts.
  double gst_fixed_max_m = 0.10;
  double gst_max_age_s = 1.5;
};

// Empty when the accuracy figures are usable: all accuracies and gst_max_age_s finite and above 0, gst_fixed_max_m
// finite and not below 0. Else what is wrong; a NaN or negative figure would turn checks off.
std::string ConfigError(const GnssConfig& config);

// The receiver's error estimates (GST, worst axis) by the solution of the pose they went with.
struct GstStats {
  struct Range {
    uint64_t count = 0;
    double sum_m = 0;
    double max_m = 0;
  };
  Range fixed;   // poses RTK fixed after all checks
  Range float_;  // RTK float, also fixed counted as float
  Range other;
  uint64_t without = 0;  // poses with no estimate in time
};

struct GnssPose {
  uint32_t sensor_stamp_ms = 0;  // UTC time of day of the fix
  Solution solution = Solution::kNone;
  double accuracy_m = 0;
  double lat_deg = 0;
  double lon_deg = 0;
  // Above the WGS84 ellipsoid; mean sea level if the receiver gives no geoid separation.
  double height_m = 0;
  // Position and motion only with a datum.
  bool has_position = false;
  Enu position;
  bool motion_valid = false;
  double motion_east_mps = 0;
  double motion_north_mps = 0;
  double motion_heading = 0;  // yaw, counter-clockwise from east
  // The motion is the mean over this many s up to this fix; 0 for the course of the receiver.
  double motion_window_s = 0;
  int satellites = 0;
};

// Combines position from GGA with a motion vector, from the speed and course of RMC or VTG or from the RTK fixed
// positions (motion_from_fixes). One pose per usable GGA whose UTC time is later than the one of the GGA before, so a
// receiver that hangs and repeats its last sentence gives no pose. Without a frame (no datum yet) a pose has the
// solution and the coordinates only.
class GnssTracker {
 public:
  GnssTracker(const GnssConfig& config, const std::optional<LocalFrame>& frame) : config_(config), frame_(frame) {
  }
  // A new datum: poses from the next GGA on are in it; the course from fixes starts anew.
  void SetFrame(const LocalFrame& frame) {
    frame_ = frame;
    fixes_.clear();
  }

  // now_s is a monotonic clock, only differences are used.
  std::optional<GnssPose> Update(const NmeaMessage& message, double now_s);

  // The host's own age of the corrections (BoardLink::host_correction_age), nullopt while none of the host count.
  // While set, the larger of it and the receiver's age counts against max_correction_age. passing_s: for how long the
  // host has passed them (BoardLink::host_passing). Corrections the receiver tells to be older are not of the host.
  void SetHostCorrectionAge(const std::optional<double>& age_s,
                            const std::optional<double>& passing_s = std::numeric_limits<double>::infinity()) {
    host_correction_age_s_ = age_s;
    host_passing_s_ = passing_s;
  }
  // While set, RTK fixed counts as float while no corrections of the host count, and float is worth
  // accuracy_rtk_float_m at best: with NTRIP set up such a fix may rest on a LoRa base, which has a reference of its
  // own (G24).
  void SetHostCorrectionsRequired(bool required) {
    host_required_ = required;
  }

  // GGA sentences dropped because their time did not advance.
  uint64_t stale_gga() const {
    return stale_gga_;
  }

  // Fixed solutions counted as float for old or missing corrections, and the age of the last one (empty if missing).
  uint64_t old_corrections() const {
    return old_corrections_;
  }
  std::optional<double> last_old_correction_age() const {
    return last_old_correction_age_;
  }
  // Fixed solutions counted as float because no corrections of the host counted.
  uint64_t fixed_before_host() const {
    return fixed_before_host_;
  }
  // Fixed solutions counted as float for the receiver's own error estimate, and the last such estimate.
  uint64_t uncertain_fixed() const {
    return uncertain_fixed_;
  }
  double last_uncertain_sigma() const {
    return last_uncertain_sigma_m_;
  }
  // The statistics since the last call.
  GstStats TakeGstStats() {
    GstStats out = gst_stats_;
    gst_stats_ = GstStats{};
    return out;
  }

 private:
  struct Motion {
    double speed_mps;
    double course_deg;
    double time_s;
  };
  struct Fix {
    double utc_s;
    Enu position;
  };
  struct Gst {
    double utc_s;
    double sigma_m;
    double received_s;
    std::optional<int> quality;  // of the GGA of its epoch, empty if that came after it or not at all
  };
  void SetMotion(bool valid, const std::optional<double>& speed, const std::optional<double>& course, double now_s);
  void SetGst(const GstData& gst, double now_s);
  // The receiver's error estimate for a GGA of this time and fix quality received at now_s, if one is recent enough.
  std::optional<double> GstFor(double utc_s, int quality, double now_s) const;
  void Count(const GnssPose& pose, const std::optional<double>& sigma);
  // The motion of the recent RTK fixed positions into pose, or nothing.
  void MotionFromFixes(GnssPose& pose);

  GnssConfig config_;
  std::optional<LocalFrame> frame_;
  std::optional<Motion> motion_;
  // RTK fixed positions within motion_max_window_s, oldest first.
  std::deque<Fix> fixes_;
  std::optional<double> last_gga_utc_s_;
  int last_gga_quality_ = 0;
  uint64_t stale_gga_ = 0;
  uint64_t old_corrections_ = 0;
  std::optional<double> last_old_correction_age_;
  std::optional<double> host_correction_age_s_;
  std::optional<double> host_passing_s_;
  bool host_required_ = false;
  uint64_t fixed_before_host_ = 0;
  std::optional<Gst> gst_;
  uint64_t uncertain_fixed_ = 0;
  double last_uncertain_sigma_m_ = 0;
  GstStats gst_stats_;
};

}  // namespace tron

#endif  // TRON_GNSS_GNSS_TRACKER_H
