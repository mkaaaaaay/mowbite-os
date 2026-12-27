#ifndef TRON_MCU_MCU_JOURNAL_H
#define TRON_MCU_MCU_JOURNAL_H

#include <mowbite_journal/journaled.h>

#include "tron_mcu/mcu_codec.h"
#include "tron_mcu/mcu_control.h"

// The journal of McuControl (stream "mcu"): its calls come from the I/O thread, so their arguments are plain bytes.
// A new field of a struct below needs its place in its line, the size check makes the build say so.

namespace tron {

// Journals before the list hold one expected version per board, empty for none.
inline std::vector<std::string> FirmwareList(const nlohmann::json& j, const std::string& board) {
  if (j.contains(board + "_firmware")) return j.at(board + "_firmware").get<std::vector<std::string>>();
  const std::string one = j.value("expected_" + board + "_version", std::string());
  return one.empty() ? std::vector<std::string>{} : std::vector<std::string>{one};
}

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(FirmwarePair, cutter, chassis)

inline void to_json(nlohmann::json& j, const McuControlConfig& c) {
  j = nlohmann::json::object();
  j["heartbeat_period_s"] = c.heartbeat_period_s;
  j["cmd_vel_timeout_s"] = c.cmd_vel_timeout_s;
  j["speed_repeat_window_s"] = c.speed_repeat_window_s;
  j["speed_period_s"] = c.speed_period_s;
  j["telemetry_timeout_s"] = c.telemetry_timeout_s;
  j["repeat_count"] = c.repeat_count;
  j["repeat_interval_s"] = c.repeat_interval_s;
  j["imu_min_period_s"] = c.imu_min_period_s;
  j["imu_timeout_s"] = c.imu_timeout_s;
  j["imu_start_timeout_s"] = c.imu_start_timeout_s;
  j["dock_debounce_samples"] = c.dock_debounce_samples;
  j["charge_resend_s"] = c.charge_resend_s;
  j["allow_blade"] = c.allow_blade;
  j["blade_speed_percent"] = c.blade_speed_percent;
  j["mow_height_mm"] = c.mow_height_mm;
  j["blade_lease_max_s"] = c.blade_lease_max_s;
  j["blade_off_height_mm"] = c.blade_off_height_mm;
  j["blade_stop_time_s"] = c.blade_stop_time_s;
  j["blade_still_rpm"] = c.blade_still_rpm;
  j["bumper_latches_emergency"] = c.bumper_latches_emergency;
  j["release_window_s"] = c.release_window_s;
  j["clear_min_interval_s"] = c.clear_min_interval_s;
  j["cutter_firmware"] = c.cutter_firmware;
  j["chassis_firmware"] = c.chassis_firmware;
  j["measurable_firmware"] = c.measurable_firmware;
  j["measured_firmware"] = c.measured_firmware;
  j["device_hash"] = c.device_hash;
  j["stop_release"] = c.stop_release;
  j["stop_clear_period_s"] = c.stop_clear_period_s;
  j["stop_clear_delay_s"] = c.stop_clear_delay_s;
  j["start_latched"] = c.start_latched;
  j["silence_max_s"] = c.silence_max_s;
  j["silence_last_setpoint_max_s"] = c.silence_last_setpoint_max_s;
  j["speed_heartbeat"] = static_cast<int>(c.speed_heartbeat);
  j["heartbeat_after_speed_s"] = c.heartbeat_after_speed_s;
  j["silence_after"] = static_cast<int>(c.silence_after);
  j["silence_stop_delay_s"] = c.silence_stop_delay_s;
  j["wheel_stop_time_s"] = c.wheel_stop_time_s;
  j["wheel_still_mps"] = c.wheel_still_mps;
  j["drive_hold_current_raw"] = c.drive_hold_current_raw;
  j["drive_hold_s"] = c.drive_hold_s;
  j["drive_hold_retry_s"] = c.drive_hold_retry_s;
  j["drive_hold_tries"] = c.drive_hold_tries;
  j["blade_restart_s"] = c.blade_restart_s;
}
// Fields that came later take the value the journals from before ran with; all else is required.
inline void from_json(const nlohmann::json& j, McuControlConfig& c) {
  j.at("heartbeat_period_s").get_to(c.heartbeat_period_s);
  j.at("cmd_vel_timeout_s").get_to(c.cmd_vel_timeout_s);
  j.at("speed_repeat_window_s").get_to(c.speed_repeat_window_s);
  j.at("speed_period_s").get_to(c.speed_period_s);
  j.at("telemetry_timeout_s").get_to(c.telemetry_timeout_s);
  j.at("repeat_count").get_to(c.repeat_count);
  j.at("repeat_interval_s").get_to(c.repeat_interval_s);
  j.at("imu_min_period_s").get_to(c.imu_min_period_s);
  j.at("imu_timeout_s").get_to(c.imu_timeout_s);
  j.at("imu_start_timeout_s").get_to(c.imu_start_timeout_s);
  j.at("dock_debounce_samples").get_to(c.dock_debounce_samples);
  j.at("charge_resend_s").get_to(c.charge_resend_s);
  j.at("allow_blade").get_to(c.allow_blade);
  j.at("blade_speed_percent").get_to(c.blade_speed_percent);
  j.at("mow_height_mm").get_to(c.mow_height_mm);
  j.at("blade_lease_max_s").get_to(c.blade_lease_max_s);
  j.at("blade_off_height_mm").get_to(c.blade_off_height_mm);
  j.at("blade_stop_time_s").get_to(c.blade_stop_time_s);
  j.at("blade_still_rpm").get_to(c.blade_still_rpm);
  j.at("bumper_latches_emergency").get_to(c.bumper_latches_emergency);
  j.at("release_window_s").get_to(c.release_window_s);
  j.at("clear_min_interval_s").get_to(c.clear_min_interval_s);
  c.cutter_firmware = FirmwareList(j, "cutter");
  c.chassis_firmware = FirmwareList(j, "chassis");
  c.measurable_firmware = j.value("measurable_firmware", std::vector<FirmwarePair>{});
  c.measured_firmware = j.value("measured_firmware", std::vector<FirmwarePair>{});
  c.device_hash = j.value("device_hash", std::string());
  j.at("stop_release").get_to(c.stop_release);
  c.stop_clear_period_s = j.value("stop_clear_period_s", McuControlConfig{}.stop_clear_period_s);
  c.stop_clear_delay_s = j.value("stop_clear_delay_s", McuControlConfig{}.stop_clear_delay_s);
  c.start_latched = j.value("start_latched", false);
  c.silence_max_s = j.value("silence_max_s", 0.0);
  c.silence_last_setpoint_max_s = j.value("silence_last_setpoint_max_s", 0.0);
  c.speed_heartbeat = static_cast<McuControlConfig::SpeedHeartbeat>(j.value("speed_heartbeat", 0));
  c.heartbeat_after_speed_s = j.value("heartbeat_after_speed_s", McuControlConfig{}.heartbeat_after_speed_s);
  c.silence_after = static_cast<McuControlConfig::SilenceAfter>(j.value("silence_after", 0));
  c.silence_stop_delay_s = j.value("silence_stop_delay_s", 0.0);
  c.wheel_stop_time_s = j.value("wheel_stop_time_s", 0.0);
  c.wheel_still_mps = j.value("wheel_still_mps", McuControlConfig{}.wheel_still_mps);
  c.drive_hold_current_raw = j.value("drive_hold_current_raw", 0);
  c.drive_hold_s = j.value("drive_hold_s", McuControlConfig{}.drive_hold_s);
  c.drive_hold_retry_s = j.value("drive_hold_retry_s", McuControlConfig{}.drive_hold_retry_s);
  c.drive_hold_tries = j.value("drive_hold_tries", McuControlConfig{}.drive_hold_tries);
  c.blade_restart_s = j.value("blade_restart_s", 0.0);
}
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(SensorInfo, bumper, rain, lift, stop, power_off, battery_gate, cutter_size,
                                   press_module, bumper_right, bumper_left)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ImuCounts, pitch, roll, yaw, acc, gyro)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Version, major, minor, patch)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(VersionInfo, cutter_board, chassis_board, rtk_board)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(WallClock, year, month, day, hour, minute, second, millisecond)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(BladeRequest, on, speed_percent, height_mm, lease_s)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(SubPacket, type, module, payload)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(MotorInfo, rpm, current_raw, voltage_raw, temperature_c, status)

static_assert(sizeof(McuControlConfig) == 408);
static_assert(sizeof(SensorInfo) == 10);
static_assert(sizeof(ImuCounts) == 18);
static_assert(sizeof(VersionInfo) == 9);
static_assert(sizeof(WallClock) == 10);
static_assert(sizeof(BladeRequest) == 16);
static_assert(sizeof(SubPacket) == 32);
static_assert(sizeof(MotorInfo) == 8);

}  // namespace tron

MOWBITE_JOURNAL_POD(tron::SensorInfo);
MOWBITE_JOURNAL_POD(tron::ImuCounts);
MOWBITE_JOURNAL_POD(tron::VersionInfo);
MOWBITE_JOURNAL_POD(tron::WallClock);
MOWBITE_JOURNAL_POD(tron::BladeRequest);
MOWBITE_JOURNAL_POD(tron::MotorInfo);

// The frames of a tick without CBOR: type, module and the payload with its length.
template <>
struct mowbite_journal::Codec<tron::SubPacket> {
  static void Write(Out& out, const tron::SubPacket& packet) {
    out.Put(&packet.type, 1);
    out.Put(&packet.module, 1);
    mowbite_journal::Write(out, packet.payload);
  }
  static tron::SubPacket Read(In& in) {
    tron::SubPacket packet;
    in.Get(&packet.type, 1);
    in.Get(&packet.module, 1);
    packet.payload = mowbite_journal::Read<std::vector<uint8_t>>(in);
    return packet;
  }
};

template <>
struct mowbite_journal::CoreTraits<tron::McuControl> {
  static constexpr const char* kName = "mcu";
  using Config = tron::McuControlConfig;
  MOWBITE_JOURNAL_METHODS(&tron::McuControl::OnCmdVel, &tron::McuControl::OnSensorInfo,
                          &tron::McuControl::OnDockContactSample, &tron::McuControl::OnImu,
                          &tron::McuControl::OnBladeRpm, &tron::McuControl::OnVersions,
                          &tron::McuControl::LatchEmergency, &tron::McuControl::ReleaseEmergency,
                          &tron::McuControl::SetBlade, &tron::McuControl::SetCharging, &tron::McuControl::OnConnected,
                          &tron::McuControl::SetHold, &tron::McuControl::Tick, &tron::McuControl::SetStopClearMark,
                          &tron::McuControl::Silence, &tron::McuControl::End,
                          &tron::McuControl::SilenceWithBlade, &tron::McuControl::OnWheelSpeed,
                          &tron::McuControl::OnSetupMotion, &tron::McuControl::OnFrame,
                          &tron::McuControl::OnBladeMotorStatus, &tron::McuControl::OnFirmwareMeasure,
                          &tron::McuControl::SilenceLastSetpoint, &tron::McuControl::OnDisconnected,
                          &tron::McuControl::OnGuard, &tron::McuControl::OnDriveMotors);

  // Every call with the wall clock or the hash of the device, for a copy of a journal without its place (mowbite_replay
  // anonymize): the date of a tick and of the heartbeat it sends.
  template <typename A>
  static void Anonymize(A& a) {
    a.Config([](const auto& o, tron::McuControlConfig& config) { config.device_hash = o.HideId(config.device_hash); });
    a.template Args<&tron::McuControl::OnFirmwareMeasure>(
        [](const auto& o, bool&, std::string&, std::string&, std::string& device_hash, uint32_t&, bool&, double&) {
          device_hash = o.HideId(device_hash);
        });
    a.template Args<&tron::McuControl::Tick>([](const auto& o, double&, tron::WallClock& wall) {
      int year = wall.year, month = wall.month, day = wall.day;
      o.ShiftDate(&year, &month, &day);
      wall.year = static_cast<uint16_t>(year);
      wall.month = static_cast<uint8_t>(month);
      wall.day = static_cast<uint8_t>(day);
    });
    a.template Result<&tron::McuControl::Tick>(
        [](const auto&, std::vector<tron::SubPacket>& packets, double&, tron::WallClock& wall) {
          for (auto& packet : packets) {
            if (packet.type == static_cast<uint8_t>(tron::PacketType::kHeartbeat)) packet = tron::HeartbeatPacket(wall);
          }
        });
  }
};

#endif  // TRON_MCU_MCU_JOURNAL_H
