#include "om_v1_board/board_codec.h"

#include <algorithm>
#include <cmath>

#include "mowbite_serial/bytes.h"

namespace om_v1 {

namespace {

using mowbite_serial::BitsAs;
using mowbite_serial::LeReader;
using mowbite_serial::PutLe;

// Bodies with their type byte, without the CRC.
constexpr size_t kStatusBytes = 36;
constexpr size_t kImuBytes = 39;
constexpr size_t kButtonBytes = 3;
// Two bits per option; the pairs above the three known ones are sent unset.
constexpr uint16_t kOptionsUnused = 0xAA80;
constexpr uint8_t kInputRoleMask = 0x07;
constexpr uint8_t kInputActiveLow = 0x08;
constexpr uint8_t kHostModeMask = 0x1F;
constexpr int kHostSubModeShift = 6;

bool IsFrame(const std::vector<uint8_t>& body, FrameType type, size_t size) {
  return body.size() == size && body[0] == static_cast<uint8_t>(type);
}

template <size_t N>
bool AllFinite(const std::array<float, N>& values) {
  return std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); });
}

Option OptionAt(uint16_t options, int shift) {
  const uint8_t value = (options >> shift) & 0x03;
  return value <= static_cast<uint8_t>(Option::kUnset) ? static_cast<Option>(value) : Option::kUnset;
}

}  // namespace

std::optional<Status> DecodeStatus(const std::vector<uint8_t>& body) {
  if (!IsFrame(body, FrameType::kStatus, kStatusBytes)) return std::nullopt;
  LeReader in(body, 1);
  Status status;
  status.bits = in.Get<uint8_t>();
  for (float& range : status.ranges_m) range = in.F32();
  status.emergency = in.Get<uint8_t>();
  status.charge_v = in.F32();
  status.battery_v = in.F32();
  status.charge_a = in.F32();
  status.battery_percent = in.Get<uint8_t>();
  return status;
}

std::optional<Imu> DecodeImu(const std::vector<uint8_t>& body) {
  if (!IsFrame(body, FrameType::kImu, kImuBytes)) return std::nullopt;
  LeReader in(body, 1);
  Imu imu;
  imu.dt_ms = in.Get<uint16_t>();
  for (float& value : imu.accel_mss) value = in.F32();
  for (float& value : imu.gyro_rads) value = in.F32();
  for (float& value : imu.mag_ut) value = in.F32();
  return imu;
}

std::optional<Button> DecodeButton(const std::vector<uint8_t>& body) {
  if (!IsFrame(body, FrameType::kButton, kButtonBytes)) return std::nullopt;
  return Button{body[1], body[2]};
}

bool Finite(const Status& status) {
  return AllFinite(status.ranges_m) && std::isfinite(status.charge_v) && std::isfinite(status.battery_v) &&
         std::isfinite(status.charge_a);
}

bool Finite(const Imu& imu) {
  return AllFinite(imu.accel_mss) && AllFinite(imu.gyro_rads) && AllFinite(imu.mag_ut);
}

std::vector<uint8_t> HeartbeatBody(bool request_emergency, bool release) {
  return {static_cast<uint8_t>(FrameType::kHeartbeat), static_cast<uint8_t>(request_emergency ? 1 : 0),
          static_cast<uint8_t>(release ? 1 : 0)};
}

std::vector<uint8_t> HostStateBody(HostMode mode, uint8_t sub_mode, uint8_t gps_percent) {
  const uint8_t mode_byte =
      static_cast<uint8_t>((static_cast<uint8_t>(mode) & kHostModeMask) | ((sub_mode & 0x03) << kHostSubModeShift));
  return {static_cast<uint8_t>(FrameType::kHostState), mode_byte, std::min<uint8_t>(gps_percent, 100)};
}

std::vector<uint8_t> SettingsBody(const Settings& settings, bool with_answer) {
  std::vector<uint8_t> out{static_cast<uint8_t>(with_answer ? FrameType::kSettingsWithAnswer : FrameType::kSettings)};
  PutLe<uint16_t>(out, static_cast<uint16_t>(kOptionsUnused | static_cast<uint16_t>(settings.sound_module_5v) |
                                    (static_cast<uint16_t>(settings.background_sounds) << 2) |
                                    (static_cast<uint16_t>(settings.ignore_charge_current) << 4)));
  PutLe<uint16_t>(out, settings.rain_threshold);
  for (float value : {settings.charge_v_max, settings.charge_a_max, settings.battery_v_max, settings.battery_v_empty,
                      settings.battery_v_full}) {
    // The board takes any value from 0 on, so one that is not finite goes out as unset.
    PutLe(out, BitsAs<uint32_t>(std::isfinite(value) ? value : kUnsetFloat));
  }
  PutLe<uint16_t>(out, settings.lift_period_ms);
  PutLe<uint16_t>(out, settings.tilt_period_ms);
  out.push_back(settings.esc_off_max_pitch);
  out.push_back(static_cast<uint8_t>(settings.language[0]));
  out.push_back(static_cast<uint8_t>(settings.language[1]));
  out.push_back(settings.volume_percent);
  for (const Input& input : settings.inputs) {
    out.push_back(static_cast<uint8_t>(static_cast<uint8_t>(input.role) | (input.active_low ? kInputActiveLow : 0)));
  }
  return out;
}

std::optional<Settings> DecodeSettings(const std::vector<uint8_t>& body) {
  if (body.size() < 2 || (body[0] != static_cast<uint8_t>(FrameType::kSettingsWithAnswer) &&
                          body[0] != static_cast<uint8_t>(FrameType::kSettings))) {
    return std::nullopt;
  }
  LeReader in(body, 1);
  Settings settings;
  if (in.Has(2)) {
    const uint16_t options = in.Get<uint16_t>();
    settings.sound_module_5v = OptionAt(options, 0);
    settings.background_sounds = OptionAt(options, 2);
    settings.ignore_charge_current = OptionAt(options, 4);
  }
  if (in.Has(2)) settings.rain_threshold = in.Get<uint16_t>();
  for (float* value : {&settings.charge_v_max, &settings.charge_a_max, &settings.battery_v_max,
                       &settings.battery_v_empty, &settings.battery_v_full}) {
    if (in.Has(4)) *value = in.F32();
  }
  if (in.Has(2)) settings.lift_period_ms = in.Get<uint16_t>();
  if (in.Has(2)) settings.tilt_period_ms = in.Get<uint16_t>();
  if (in.Has(1)) settings.esc_off_max_pitch = in.Get<uint8_t>();
  if (in.Has(2)) settings.language = {static_cast<char>(in.Get<uint8_t>()), static_cast<char>(in.Get<uint8_t>())};
  if (in.Has(1)) settings.volume_percent = in.Get<uint8_t>();
  for (Input& input : settings.inputs) {
    if (!in.Has(1)) break;
    const uint8_t value = in.Get<uint8_t>();
    const uint8_t role = value & kInputRoleMask;
    input.role = role <= static_cast<uint8_t>(InputRole::kUnset) ? static_cast<InputRole>(role) : InputRole::kUnset;
    input.active_low = (value & kInputActiveLow) != 0;
  }
  return settings;
}

}  // namespace om_v1
