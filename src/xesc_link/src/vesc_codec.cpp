#include "xesc_link/vesc_codec.h"

#include <algorithm>
#include <cmath>

#include "mowbite_serial/bytes.h"
#include "mowbite_serial/cobs.h"

namespace xesc {

namespace {

using mowbite_serial::BitsAs;
using mowbite_serial::Crc16;
using mowbite_serial::GetBe;
using mowbite_serial::PutBe;

constexpr uint8_t kStart = 0x02;
constexpr uint8_t kEnd = 0x03;
constexpr uint16_t kCrcStart = 0;
// Start, length, CRC and end around a payload.
constexpr size_t kAround = 5;
constexpr size_t kMaxShortPayload = 255;
constexpr double kDutyScale = 100000.0;

// Where the values answer has its fields, from the command byte on.
constexpr size_t kFetTemp = 1;
constexpr size_t kMotorTemp = 3;
constexpr size_t kMotorCurrent = 5;
constexpr size_t kInputCurrent = 9;
constexpr size_t kDuty = 21;
constexpr size_t kErpm = 23;
constexpr size_t kVoltage = 27;
constexpr size_t kTicks = 45;
constexpr size_t kTicksAbsolute = 49;
constexpr size_t kFault = 53;
constexpr size_t kValuesBytes = 54;
constexpr size_t kVersionBytes = 3;

int16_t S16(const std::vector<uint8_t>& payload, size_t at) {
  return BitsAs<int16_t>(GetBe<uint16_t>(payload.data() + at));
}

int32_t S32(const std::vector<uint8_t>& payload, size_t at) {
  return BitsAs<int32_t>(GetBe<uint32_t>(payload.data() + at));
}

bool IsAnswer(const std::vector<uint8_t>& payload, VescCommand command, size_t at_least) {
  return payload.size() >= at_least && payload[0] == static_cast<uint8_t>(command);
}

}  // namespace

std::vector<uint8_t> EncodeVescFrame(const std::vector<uint8_t>& payload) {
  if (payload.empty() || payload.size() > kMaxShortPayload) return {};
  std::vector<uint8_t> out{kStart, static_cast<uint8_t>(payload.size())};
  out.insert(out.end(), payload.begin(), payload.end());
  PutBe(out, Crc16(payload.data(), payload.size(), kCrcStart));
  out.push_back(kEnd);
  return out;
}

std::vector<uint8_t> VescVersionRequest() {
  return EncodeVescFrame({static_cast<uint8_t>(VescCommand::kVersion)});
}

std::vector<uint8_t> VescValuesRequest() {
  return EncodeVescFrame({static_cast<uint8_t>(VescCommand::kValues)});
}

std::vector<uint8_t> VescAliveFrame() {
  return EncodeVescFrame({static_cast<uint8_t>(VescCommand::kAlive)});
}

std::vector<uint8_t> VescDutyFrame(double duty) {
  const double capped = std::isfinite(duty) ? std::clamp(duty, -1.0, 1.0) : 0.0;
  std::vector<uint8_t> payload{static_cast<uint8_t>(VescCommand::kDuty)};
  PutBe(payload, BitsAs<uint32_t>(static_cast<int32_t>(std::lround(capped * kDutyScale))));
  return EncodeVescFrame(payload);
}

std::optional<VescVersion> DecodeVescVersion(const std::vector<uint8_t>& payload) {
  if (!IsAnswer(payload, VescCommand::kVersion, kVersionBytes)) return std::nullopt;
  return VescVersion{payload[1], payload[2]};
}

std::optional<VescValues> DecodeVescValues(const std::vector<uint8_t>& payload) {
  if (!IsAnswer(payload, VescCommand::kValues, kValuesBytes)) return std::nullopt;
  VescValues values;
  values.fet_temp_c = S16(payload, kFetTemp) / 10.0;
  values.motor_temp_c = S16(payload, kMotorTemp) / 10.0;
  values.motor_current_a = S32(payload, kMotorCurrent) / 100.0;
  values.input_current_a = S32(payload, kInputCurrent) / 100.0;
  values.duty = S16(payload, kDuty) / 1000.0;
  values.erpm = S32(payload, kErpm);
  values.voltage_v = S16(payload, kVoltage) / 10.0;
  values.ticks = S32(payload, kTicks);
  values.ticks_absolute = S32(payload, kTicksAbsolute);
  values.fault = payload[kFault];
  return values;
}

VescParser::VescParser(size_t max_payload_bytes) : max_payload_bytes_(std::min(max_payload_bytes, kMaxShortPayload)) {}

void VescParser::Reset() {
  stats_.dropped_bytes += pending_.size();
  pending_.clear();
}

std::vector<std::vector<uint8_t>> VescParser::Push(const uint8_t* data, size_t size) {
  std::vector<std::vector<uint8_t>> out;
  pending_.insert(pending_.end(), data, data + size);
  size_t at = 0;
  while (at < pending_.size()) {
    if (pending_[at] != kStart) {
      stats_.dropped_bytes++;
      at++;
      continue;
    }
    if (pending_.size() - at < 2) break;
    const size_t length = pending_[at + 1];
    if (length == 0 || length > max_payload_bytes_) {
      stats_.frame_errors++;
      stats_.dropped_bytes++;
      at++;
      continue;
    }
    if (pending_.size() - at < length + kAround) break;
    const uint8_t* payload = pending_.data() + at + 2;
    const bool ended = payload[length + 2] == kEnd;
    const bool crc_ok = ended && Crc16(payload, length, kCrcStart) == GetBe<uint16_t>(payload + length);
    if (!crc_ok) {
      // Not a frame, or a damaged one: the next start may lie inside it.
      (ended ? stats_.crc_errors : stats_.frame_errors)++;
      stats_.dropped_bytes++;
      at++;
      continue;
    }
    out.emplace_back(payload, payload + length);
    stats_.frames++;
    at += length + kAround;
  }
  pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(at));
  return out;
}

}  // namespace xesc
