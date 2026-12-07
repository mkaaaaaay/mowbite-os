#include "mowbite_serial/cobs.h"

#include "mowbite_serial/bytes.h"

namespace mowbite_serial {

namespace {

constexpr uint16_t kCrcStart = 0xFFFF;
constexpr size_t kCrcBytes = 2;
// The longest run a length byte can name: itself and 254 bytes, with no zero implied after it.
constexpr uint8_t kFullRun = 0xFF;

}  // namespace

uint16_t Crc16(const uint8_t* data, size_t size, uint16_t init) {
  uint16_t crc = init;
  for (size_t i = 0; i < size; i++) {
    crc ^= static_cast<uint16_t>(data[i] << 8);
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

std::vector<uint8_t> CobsEncode(const uint8_t* data, size_t size) {
  std::vector<uint8_t> out;
  out.reserve(size + size / 254 + 1);
  size_t length_at = 0;
  out.push_back(1);
  for (size_t i = 0; i < size; i++) {
    // A full run with data after it: the next length byte, without a zero between them.
    if (out[length_at] == kFullRun) {
      length_at = out.size();
      out.push_back(1);
    }
    if (data[i] == 0) {
      length_at = out.size();
      out.push_back(1);
    } else {
      out.push_back(data[i]);
      out[length_at]++;
    }
  }
  return out;
}

std::optional<std::vector<uint8_t>> CobsDecode(const uint8_t* data, size_t size) {
  std::vector<uint8_t> out;
  out.reserve(size);
  size_t i = 0;
  while (i < size) {
    const uint8_t length = data[i++];
    if (length == 0 || i + length - 1 > size) return std::nullopt;
    for (size_t end = i + length - 1; i < end; i++) {
      if (data[i] == 0) return std::nullopt;
      out.push_back(data[i]);
    }
    if (length != kFullRun && i < size) out.push_back(0);
  }
  return out;
}

std::vector<uint8_t> EncodeCobsFrame(const std::vector<uint8_t>& body) {
  std::vector<uint8_t> raw = body;
  PutLe(raw, Crc16(body.data(), body.size(), kCrcStart));
  std::vector<uint8_t> out = CobsEncode(raw.data(), raw.size());
  out.push_back(0);
  return out;
}

CobsFrameParser::CobsFrameParser(size_t max_block_bytes) : max_block_bytes_(max_block_bytes) {}

std::vector<std::vector<uint8_t>> CobsFrameParser::Push(const uint8_t* data, size_t size) {
  std::vector<std::vector<uint8_t>> out;
  for (size_t i = 0; i < size; i++) {
    if (data[i] != 0) {
      if (overflow_) continue;
      if (block_.size() == max_block_bytes_) {
        overflow_ = true;
        stats_.overflows++;
        block_.clear();
        continue;
      }
      block_.push_back(data[i]);
      continue;
    }
    // A zero ends the block; one after an overflow or after another zero ends nothing.
    if (overflow_ || block_.empty()) {
      overflow_ = false;
      continue;
    }
    std::optional<std::vector<uint8_t>> raw = CobsDecode(block_.data(), block_.size());
    block_.clear();
    if (!raw || raw->size() <= kCrcBytes) {
      stats_.decode_errors++;
      continue;
    }
    const size_t body = raw->size() - kCrcBytes;
    if (Crc16(raw->data(), body, kCrcStart) != GetLe<uint16_t>(raw->data() + body)) {
      stats_.crc_errors++;
      continue;
    }
    raw->resize(body);
    stats_.frames++;
    out.push_back(std::move(*raw));
  }
  return out;
}

}  // namespace mowbite_serial
