#include <gtest/gtest.h>

#include <numeric>

#include "mowbite_serial/bytes.h"
#include "mowbite_serial/cobs.h"

using namespace mowbite_serial;

namespace {

using Bytes = std::vector<uint8_t>;

Bytes Encode(const Bytes& raw) {
  return CobsEncode(raw.data(), raw.size());
}

std::optional<Bytes> Decode(const Bytes& block) {
  return CobsDecode(block.data(), block.size());
}

// 1, 2, ... count, none of them zero up to 255.
Bytes NonZero(size_t count) {
  Bytes out(count);
  std::iota(out.begin(), out.end(), 1);
  return out;
}

std::vector<Bytes> PushAll(CobsFrameParser& parser, const Bytes& bytes) {
  return parser.Push(bytes.data(), bytes.size());
}

}  // namespace

TEST(Crc16, CheckValuesOfBothStarts) {
  const Bytes digits{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(Crc16(digits.data(), digits.size(), 0xFFFF), 0x29B1);
  EXPECT_EQ(Crc16(digits.data(), digits.size(), 0), 0x31C3);
  EXPECT_EQ(Crc16(nullptr, 0, 0xFFFF), 0xFFFF);
}

TEST(Cobs, KnownBlocks) {
  const std::vector<std::pair<Bytes, Bytes>> cases{
      {{}, {0x01}},
      {{0x00}, {0x01, 0x01}},
      {{0x00, 0x00}, {0x01, 0x01, 0x01}},
      {{0x11, 0x22, 0x00, 0x33}, {0x03, 0x11, 0x22, 0x02, 0x33}},
      {{0x11, 0x22, 0x33, 0x44}, {0x05, 0x11, 0x22, 0x33, 0x44}},
      {{0x11, 0x00, 0x00, 0x00}, {0x02, 0x11, 0x01, 0x01, 0x01}},
  };
  for (const auto& [raw, block] : cases) {
    EXPECT_EQ(Encode(raw), block);
    EXPECT_EQ(Decode(block), raw);
  }
}

TEST(Cobs, FullRuns) {
  // 254 bytes without a zero fill one run, and nothing follows it.
  Bytes raw = NonZero(254);
  Bytes block = Encode(raw);
  ASSERT_EQ(block.size(), 255u);
  EXPECT_EQ(block[0], 0xFF);
  EXPECT_EQ(Decode(block), raw);
  // The same block with an empty run after it, as some senders end it.
  block.push_back(0x01);
  EXPECT_EQ(Decode(block), raw);

  raw.push_back(0xFF);
  block = Encode(raw);
  ASSERT_EQ(block.size(), 257u);
  EXPECT_EQ(Bytes(block.end() - 3, block.end()), (Bytes{0xFE, 0x02, 0xFF}));
  EXPECT_EQ(Decode(block), raw);

  raw = NonZero(254);
  raw.push_back(0x00);
  block = Encode(raw);
  ASSERT_EQ(block.size(), 257u);
  EXPECT_EQ(Bytes(block.end() - 3, block.end()), (Bytes{0xFE, 0x01, 0x01}));
  EXPECT_EQ(Decode(block), raw);

  raw = NonZero(254);
  raw.insert(raw.begin(), 0x00);
  block = Encode(raw);
  ASSERT_EQ(block.size(), 256u);
  EXPECT_EQ(Bytes(block.begin(), block.begin() + 3), (Bytes{0x01, 0xFF, 0x01}));
  EXPECT_EQ(Decode(block), raw);
}

TEST(Cobs, EveryLengthComesBack) {
  for (size_t size = 0; size < 600; size++) {
    Bytes raw(size);
    for (size_t i = 0; i < size; i++) raw[i] = static_cast<uint8_t>((i * 7 + size) % 5 == 0 ? 0 : i * 31 + size);
    const Bytes block = Encode(raw);
    EXPECT_EQ(std::count(block.begin(), block.end(), 0), 0) << size;
    EXPECT_LE(block.size(), size + size / 254 + 1) << size;
    EXPECT_EQ(Decode(block), raw) << size;
  }
}

TEST(Cobs, RefusesWhatIsNoBlock) {
  EXPECT_EQ(Decode({0x00}), std::nullopt);
  EXPECT_EQ(Decode({0x03, 0x11, 0x00}), std::nullopt);
  // A length that reaches past the end.
  EXPECT_EQ(Decode({0x03, 0x11}), std::nullopt);
  EXPECT_EQ(Decode({0x02, 0x11, 0x05, 0x22}), std::nullopt);
}

TEST(CobsFrame, HeartbeatOnTheLine) {
  // Body 42 00 00, CRC 0xBF51 low byte first, COBS, zero.
  EXPECT_EQ(EncodeCobsFrame({0x42, 0x00, 0x00}), (Bytes{0x02, 0x42, 0x01, 0x03, 0x51, 0xBF, 0x00}));
  EXPECT_EQ(EncodeCobsFrame({0x42, 0x00, 0x01}), (Bytes{0x02, 0x42, 0x04, 0x01, 0x70, 0xAF, 0x00}));
}

TEST(CobsFrameParser, FindsFramesInAStream) {
  CobsFrameParser parser;
  const Bytes button{0x06, 0x03, 0x02, 0x01, 0x8F, 0xE3, 0x00};
  Bytes stream{0x00, 0x00};
  stream.insert(stream.end(), button.begin(), button.end());
  const Bytes heartbeat = EncodeCobsFrame({0x42, 0x01, 0x00});
  stream.insert(stream.end(), heartbeat.begin(), heartbeat.end());
  EXPECT_EQ(PushAll(parser, stream), (std::vector<Bytes>{{0x03, 0x02, 0x01}, {0x42, 0x01, 0x00}}));
  EXPECT_EQ(parser.Stats().frames, 2u);

  // Byte by byte, the body only with the zero.
  CobsFrameParser slow;
  for (size_t i = 0; i + 1 < button.size(); i++) EXPECT_TRUE(slow.Push(&button[i], 1).empty());
  EXPECT_EQ(slow.Push(&button.back(), 1), (std::vector<Bytes>{{0x03, 0x02, 0x01}}));
}

TEST(CobsFrameParser, CountsWhatItDrops) {
  CobsFrameParser parser(16);
  Bytes damaged{0x06, 0x03, 0x02, 0x01, 0x8F, 0xE2, 0x00};
  EXPECT_TRUE(PushAll(parser, damaged).empty());
  EXPECT_EQ(parser.Stats().crc_errors, 1u);
  // No COBS (a length past the end), and a block too short for a body with its CRC.
  EXPECT_TRUE(PushAll(parser, {0x09, 0x11, 0x22, 0x00, 0x03, 0x11, 0x22, 0x00}).empty());
  EXPECT_EQ(parser.Stats().decode_errors, 2u);
  // Longer than the parser takes: dropped up to its zero, the frame after it is read.
  Bytes stream(40, 0x55);
  stream.push_back(0x00);
  const Bytes heartbeat = EncodeCobsFrame({0x42, 0x00, 0x00});
  stream.insert(stream.end(), heartbeat.begin(), heartbeat.end());
  EXPECT_EQ(PushAll(parser, stream), (std::vector<Bytes>{{0x42, 0x00, 0x00}}));
  EXPECT_EQ(parser.Stats().overflows, 1u);
  EXPECT_EQ(parser.Stats().frames, 1u);
}

TEST(Bytes, BothOrders) {
  const Bytes data{0x12, 0x34, 0x56, 0x78};
  EXPECT_EQ(GetLe<uint16_t>(data.data()), 0x3412);
  EXPECT_EQ(GetBe<uint16_t>(data.data()), 0x1234);
  EXPECT_EQ(GetLe<uint32_t>(data.data()), 0x78563412u);
  EXPECT_EQ(GetBe<uint32_t>(data.data()), 0x12345678u);
  Bytes out;
  PutLe<uint32_t>(out, 0x78563412u);
  PutBe<uint16_t>(out, 0x1234);
  PutLe(out, BitsAs<uint32_t>(1.5f));
  EXPECT_EQ(out, (Bytes{0x12, 0x34, 0x56, 0x78, 0x12, 0x34, 0x00, 0x00, 0xC0, 0x3F}));
  EXPECT_EQ(BitsAs<int16_t>(static_cast<uint16_t>(0xFF06)), -250);
}

TEST(Bytes, ReaderStopsAtTheEnd) {
  const Bytes data{0xAA, 0x01, 0x02, 0x00, 0x00, 0xC0, 0x3F, 0x07};
  LeReader in(data, 1);
  ASSERT_TRUE(in.Has(2));
  EXPECT_EQ(in.Get<uint16_t>(), 0x0201);
  ASSERT_TRUE(in.Has(4));
  EXPECT_EQ(in.F32(), 1.5f);
  // Two bytes asked, one left: this and every later field is missing.
  EXPECT_FALSE(in.Has(2));
  EXPECT_FALSE(in.Has(1));
}
