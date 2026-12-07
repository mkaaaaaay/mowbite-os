#ifndef XESC_LINK_XESC2040_CODEC_H
#define XESC_LINK_XESC2040_CODEC_H

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace xesc {

// Serial protocol of the xESC 2040 motor regulator, 115200 8N1: COBS blocks ended by a zero, each a body with a
// CRC-16 (mowbite_serial/cobs.h). The first byte of a body is its type, the fields follow packed and little-endian.
// The regulator sends its status by itself and drives only after it got settings.
enum class Xesc2040Type : uint8_t { kStatus = 1, kDuty = 2, kSettings = 3 };

// Xesc2040Status::faults
constexpr int32_t kXesc2040Uninitialized = 1 << 0;
constexpr int32_t kXesc2040Watchdog = 1 << 1;
constexpr int32_t kXesc2040Undervoltage = 1 << 2;
constexpr int32_t kXesc2040Overvoltage = 1 << 3;
constexpr int32_t kXesc2040Overcurrent = 1 << 4;
constexpr int32_t kXesc2040MotorTooHot = 1 << 5;
constexpr int32_t kXesc2040BoardTooHot = 1 << 6;
constexpr int32_t kXesc2040InvalidHall = 1 << 7;

struct Xesc2040Status {
  uint32_t seq = 0;
  uint8_t firmware_major = 0;
  uint8_t firmware_minor = 0;
  double voltage_v = 0;
  double board_temp_c = 0;
  double motor_temp_c = 0;
  double current_a = 0;
  double duty = 0;
  uint32_t ticks = 0;
  uint32_t ticks_absolute = 0;
  bool direction = false;
  int32_t faults = 0;
};

// Nothing when the body is no status with exactly its length. Values are passed on as sent.
std::optional<Xesc2040Status> DecodeXesc2040Status(const std::vector<uint8_t>& body);

// The duty cycle the regulator sets, -1 to 1: capped there, and 0 for a value that is not finite.
std::vector<uint8_t> Xesc2040DutyBody(double duty);

struct Xesc2040Settings {
  std::array<uint8_t, 8> hall_table{};
  float current_limit_a = 0;
  float acceleration = 0;
  bool has_motor_temp = false;
  float motor_temp_min_c = 0;
  float motor_temp_max_c = 0;
  float board_temp_min_c = 0;
  float board_temp_max_c = 0;
};

std::vector<uint8_t> Xesc2040SettingsBody(const Xesc2040Settings& settings);

}  // namespace xesc

#endif
