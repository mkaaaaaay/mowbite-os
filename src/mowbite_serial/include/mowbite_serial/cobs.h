#ifndef MOWBITE_SERIAL_COBS_H
#define MOWBITE_SERIAL_COBS_H

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace mowbite_serial {

// CRC-16 with the polynomial 0x1021, most significant bit first, without reflection or a final XOR, from the start
// value init: 0xFFFF is CCITT-FALSE, 0 is XMODEM.
uint16_t Crc16(const uint8_t* data, size_t size, uint16_t init);

// COBS: the same bytes without a zero among them, one byte more per 254 bytes begun. Without the zero that ends a
// block on the line.
std::vector<uint8_t> CobsEncode(const uint8_t* data, size_t size);

// The bytes of one block (without its ending zero); nothing when it holds a zero or a length that reaches past
// its end.
std::optional<std::vector<uint8_t>> CobsDecode(const uint8_t* data, size_t size);

// A body as it goes over the line: the body, its CRC (start 0xFFFF, low byte first), COBS, a zero.
std::vector<uint8_t> EncodeCobsFrame(const std::vector<uint8_t>& body);

struct CobsStats {
  uint64_t frames = 0;
  uint64_t crc_errors = 0;
  // Blocks that are no COBS or too short for a body with its CRC.
  uint64_t decode_errors = 0;
  // Blocks longer than the parser takes; dropped up to their zero.
  uint64_t overflows = 0;
};

// Splits a byte stream at its zeros and returns the body of every block whose CRC holds, without the CRC.
class CobsFrameParser {
 public:
  explicit CobsFrameParser(size_t max_block_bytes = 512);

  std::vector<std::vector<uint8_t>> Push(const uint8_t* data, size_t size);

  const CobsStats& Stats() const {
    return stats_;
  }

 private:
  size_t max_block_bytes_;
  std::vector<uint8_t> block_;
  bool overflow_ = false;
  CobsStats stats_;
};

}  // namespace mowbite_serial

#endif
