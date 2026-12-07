#ifndef XESC_LINK_VESC_CODEC_H
#define XESC_LINK_VESC_CODEC_H

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace xesc {

// Serial protocol of the xESC mini motor regulator (VESC packets), 115200 8N1.
// Frame: 02 | length | payload | CRC-16 (start 0, high byte first) over the payload | 03. The first byte of a
// payload is its command, the fields follow big-endian. The regulator answers requests and sends nothing by itself.
// Frames with two length bytes (start 03) are longer than any answer read here and count as noise.
enum class VescCommand : uint8_t { kVersion = 0, kValues = 4, kDuty = 5, kAlive = 30 };

// The frame for the line; empty when the payload is empty or has more than 255 bytes.
std::vector<uint8_t> EncodeVescFrame(const std::vector<uint8_t>& payload);

std::vector<uint8_t> VescVersionRequest();
std::vector<uint8_t> VescValuesRequest();
// Resets the time limit of the regulator without changing what it does.
std::vector<uint8_t> VescAliveFrame();
// The duty cycle the regulator sets, -1 to 1: capped there, and 0 for a value that is not finite.
std::vector<uint8_t> VescDutyFrame(double duty);

struct VescVersion {
  uint8_t major = 0;
  uint8_t minor = 0;
};

struct VescValues {
  double fet_temp_c = 0;
  double motor_temp_c = 0;
  double motor_current_a = 0;
  double input_current_a = 0;
  double duty = 0;
  int32_t erpm = 0;
  double voltage_v = 0;
  int32_t ticks = 0;
  int32_t ticks_absolute = 0;
  // 0: none
  uint8_t fault = 0;
};

// Nothing when the payload is not that answer or too short for it.
std::optional<VescVersion> DecodeVescVersion(const std::vector<uint8_t>& payload);
std::optional<VescValues> DecodeVescValues(const std::vector<uint8_t>& payload);

struct VescStats {
  uint64_t frames = 0;
  uint64_t crc_errors = 0;
  // Starts with a length the parser does not take or without the end byte where it belongs.
  uint64_t frame_errors = 0;
  uint64_t dropped_bytes = 0;
};

// Byte stream parser. After a start that turns out to be none it looks for the next one right behind it, so a frame
// inside noise is still found; it can tell only once as many bytes came as that start claimed (at most
// max_payload_bytes and the five around them), so such a frame may come out one answer late.
class VescParser {
 public:
  explicit VescParser(size_t max_payload_bytes = 128);

  // The payloads of every valid frame completed by this chunk, in order.
  std::vector<std::vector<uint8_t>> Push(const uint8_t* data, size_t size);

  // Forgets a frame begun, for the driver after an answer that did not come.
  void Reset();

  const VescStats& Stats() const {
    return stats_;
  }

 private:
  size_t max_payload_bytes_;
  std::vector<uint8_t> pending_;
  VescStats stats_;
};

}  // namespace xesc

#endif
