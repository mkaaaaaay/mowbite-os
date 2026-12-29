#ifndef MOWBITE_BRIDGE_SHOCK_H
#define MOWBITE_BRIDGE_SHOCK_H

#include <chrono>
#include <optional>
#include <string>

namespace mowbite_bridge {

using SteadyTime = std::chrono::steady_clock::time_point;

// How hard the mower is shaken, in g from the raw acceleration of the IMU: 1 at rest. Only shown, nothing acts on it.
class ShockMeter {
 public:
  // An acceleration in m/s², its length in g as the answer; one that is not finite is dropped.
  std::optional<double> Add(double x, double y, double z);
  // The highest since the last call; none without a sample since then.
  std::optional<double> Take();

  // robot_state came: the job of the trip (empty without) and whether the mower drives for it by itself. What was
  // measured since the one before counts only when both say so: a mower lifted in between was not driving.
  void OnState(const std::string& job_id, bool driving, SteadyTime now);
  // The highest of the job of the last trip; none before the first drive.
  const std::optional<double>& peak() const {
    return peak_;
  }

 private:
  std::optional<double> latest_;
  std::optional<double> since_state_;
  std::optional<double> peak_;
  std::string job_id_;
  bool driving_ = false;
  SteadyTime state_at_;
};

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_SHOCK_H
