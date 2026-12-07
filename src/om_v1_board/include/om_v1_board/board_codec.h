#ifndef OM_V1_BOARD_BOARD_CODEC_H
#define OM_V1_BOARD_BOARD_CODEC_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace om_v1 {

// Serial protocol of the OpenMower mainboard 0.9 to 0.13 (Pico), 115200 8N1: COBS blocks ended by a zero, each a
// body with a CRC-16 (mowbite_serial/cobs.h). The first byte of a body is its type, the fields follow packed and
// little-endian. The functions here take and return bodies; the frames for the line are built with EncodeCobsFrame.
enum class FrameType : uint8_t {
  kStatus = 0x01,
  kImu = 0x02,
  kButton = 0x03,
  kSettingsWithAnswer = 0x11,
  kSettings = 0x12,
  kHeartbeat = 0x42,
  kHostState = 0x43,
};

// Status::bits
constexpr uint8_t kStatusReady = 1 << 0;
constexpr uint8_t kStatusHostPower = 1 << 1;
constexpr uint8_t kStatusChargeAllowed = 1 << 2;
constexpr uint8_t kStatusEscPower = 1 << 3;
constexpr uint8_t kStatusRain = 1 << 4;
constexpr uint8_t kStatusSoundThere = 1 << 5;
constexpr uint8_t kStatusSoundBusy = 1 << 6;
constexpr uint8_t kStatusPanelThere = 1 << 7;

// Status::emergency. The board only reports these: it does not stop a motor, the host has to (and the board cuts the
// power of the regulators only under the conditions of Settings::esc_off_max_pitch).
constexpr uint8_t kBoardEmergencyLatch = 1 << 0;
constexpr uint8_t kBoardEmergencyStop = 1 << 1;
constexpr uint8_t kBoardEmergencyLift = 1 << 2;

// Sent every 100 ms and at once with a new emergency.
struct Status {
  uint8_t bits = 0;
  std::array<float, 5> ranges_m{};
  uint8_t emergency = 0;
  float charge_v = 0;
  float battery_v = 0;
  float charge_a = 0;
  uint8_t battery_percent = 0;
};

// Sent every 20 ms.
struct Imu {
  uint16_t dt_ms = 0;
  std::array<float, 3> accel_mss{};
  std::array<float, 3> gyro_rads{};
  std::array<float, 3> mag_ut{};
};

struct Button {
  uint8_t id = 0;
  // 0 short, 1 long, 2 very long
  uint8_t duration = 0;
};

// Nothing when the body is not of that type with exactly its length. Values are passed on as sent, also ones that
// are not finite: Finite tells.
std::optional<Status> DecodeStatus(const std::vector<uint8_t>& body);
std::optional<Imu> DecodeImu(const std::vector<uint8_t>& body);
std::optional<Button> DecodeButton(const std::vector<uint8_t>& body);

bool Finite(const Status& status);
bool Finite(const Imu& imu);

// The board latches its emergency when no heartbeat came for 500 ms; only a heartbeat with release ends a latch.
std::vector<uint8_t> HeartbeatBody(bool request_emergency, bool release);

enum class HostMode : uint8_t { kIdle = 1, kAutonomous = 2, kRecording = 3 };

// What the host does, for the panel; in kIdle the board may cut the power of the regulators (esc_off_max_pitch).
// sub_mode 0 to 3 (autonomous: 0 mowing, 1 docking, 2 undocking), gps_percent up to 100.
std::vector<uint8_t> HostStateBody(HostMode mode, uint8_t sub_mode, uint8_t gps_percent);

// A value of the settings the sender leaves open.
enum class Option : uint8_t { kOff = 0, kOn = 1, kUnset = 2 };
enum class InputRole : uint8_t { kOff = 0, kLift = 1, kStop = 2, kUnset = 3 };

struct Input {
  InputRole role = InputRole::kUnset;
  bool active_low = false;
};

constexpr size_t kInputs = 10;
constexpr uint16_t kUnset16 = 0xFFFF;
constexpr uint8_t kUnset8 = 0xFF;
constexpr float kUnsetFloat = -1.0f;

// The settings the board keeps in its flash. A settings frame replaces all of them: for whatever it leaves unset the
// board takes the default of its firmware, not the value it had, and it stores the result. So there is no reading
// them without setting them; the answer to kSettingsWithAnswer shows what holds after it. Default-built: all unset.
struct Settings {
  Option sound_module_5v = Option::kUnset;
  Option background_sounds = Option::kUnset;
  Option ignore_charge_current = Option::kUnset;
  uint16_t rain_threshold = kUnset16;
  // Charging is switched off above these; the board caps them at 36 V and 5 A.
  float charge_v_max = kUnsetFloat;
  float charge_a_max = kUnsetFloat;
  float battery_v_max = kUnsetFloat;
  float battery_v_empty = kUnsetFloat;
  float battery_v_full = kUnsetFloat;
  // How long two lift inputs (lift) or one (tilt) have to be active for an emergency, 0: never.
  uint16_t lift_period_ms = kUnset16;
  uint16_t tilt_period_ms = kUnset16;
  // 0: the board never cuts the power of the regulators. Else it does with a latched emergency or a host in kIdle,
  // while the heartbeat comes and the mower pitches less than this many degrees.
  uint8_t esc_off_max_pitch = kUnset8;
  // ISO 639-1; the board takes it as sent.
  std::array<char, 2> language{'e', 'n'};
  uint8_t volume_percent = kUnset8;
  std::array<Input, kInputs> inputs{};
};

std::vector<uint8_t> SettingsBody(const Settings& settings, bool with_answer);

// The settings of a body of either settings type. A firmware with fewer settings sends a shorter body: what is
// missing or cut off stays unset. Longer ones are read up to here.
std::optional<Settings> DecodeSettings(const std::vector<uint8_t>& body);

}  // namespace om_v1

#endif
