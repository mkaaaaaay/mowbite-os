#ifndef TRON_IMU_WIT_IMU_H
#define TRON_IMU_WIT_IMU_H

#include <array>
#include <optional>

#include "tron_imu/wit_parser.h"

namespace tron {

struct ImuSample {
  std::array<double, 4> orientation;       // x, y, z, w; base frame in the world frame of the sensor
  std::array<double, 3> acceleration;      // m/s^2, base frame
  std::array<double, 3> angular_velocity;  // rad/s, base frame
  double roll_deg, pitch_deg, yaw_deg;     // base frame, ZYX
};

struct WitImuConfig {
  // Rotation of the sensor axes into the base axes (ZYX). The JY61P of the Tron sits upright (measured 07.11.).
  double mount_roll_deg = 0.0;
  double mount_pitch_deg = 0.0;
  double mount_yaw_deg = 0.0;
};

// Collects acceleration, angular velocity and angle packets and emits one sample per angle packet, but only when both
// other packets arrived since the last sample.
class WitImu {
 public:
  explicit WitImu(const WitImuConfig& config);
  std::optional<ImuSample> Update(const WitPacket& packet);

 private:
  std::array<std::array<double, 3>, 3> mount_;  // vector in base = mount_ * vector in sensor
  std::array<double, 3> acc_g_{};
  std::array<double, 3> gyro_dps_{};
  bool have_acc_ = false;
  bool have_gyro_ = false;
};

// Gravity pointing up in the base frame while the sensor rests: a wrong mount_roll_deg, or a mower on its back. Either
// way no sample may go on. Starts after kUpsideDownTime s at rest with a_z below kUpsideDownAccel, ends after as long
// with a_z above -kUpsideDownAccel; a slope or a jacked-up mower stays far from both.
class UpsideDownCheck {
 public:
  static constexpr double kUpsideDownAccel = -7.0;
  static constexpr double kUpsideDownTime = 1.0;
  // rad/s on every axis: faster counts as moving.
  static constexpr double kRestRate = 0.5;

  // True while the IMU counts as upside down.
  bool Update(const ImuSample& sample, double now);
  bool upside_down() const {
    return upside_down_;
  }

 private:
  bool upside_down_ = false;
  std::optional<double> since_;
};

// A dead sensor behind a controller that goes on sending: zeros, or the last values for ever. Either way no sample may
// go on, zeros read as level and a frozen one as the tilt of then.
class DeadSensorCheck {
 public:
  // The length of a plausible acceleration, m/s^2. The Tron measured 1.6 to 33 with the blade on, never twice in a row
  // outside of this.
  static constexpr double kMinAccel = 3.0;
  static constexpr double kMaxAccel = 40.0;
  // Samples in a row with the same acceleration and rate to the last bit; the noise of a live sensor left at most 4.
  static constexpr int kSame = 50;

  // True while this sample says nothing about the mower.
  bool Update(const ImuSample& sample);
  bool frozen() const {
    return same_ >= kSame;
  }

 private:
  std::array<double, 3> acceleration_{};
  std::array<double, 3> angular_velocity_{};
  int same_ = 0;
};

}  // namespace tron

#endif  // TRON_IMU_WIT_IMU_H
