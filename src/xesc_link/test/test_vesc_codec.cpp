#include <gtest/gtest.h>

#include <limits>

#include "xesc_link/vesc_codec.h"

using namespace xesc;

namespace {

using Bytes = std::vector<uint8_t>;

// FET 31.5 C, motor -5.2 C, motor 12.34 A, input -2.5 A, duty -0.25, -4200 erpm, 26.4 V, ticks -1000, absolute 987654,
// fault 2.
const Bytes kValuesFrame{0x02, 0x36, 0x04, 0x01, 0x3B, 0xFF, 0xCC, 0x00, 0x00, 0x04, 0xD2, 0xFF, 0xFF, 0xFF, 0x06,
                         0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x08, 0xFF, 0x06, 0xFF, 0xFF, 0xEF, 0x98, 0x01,
                         0x08, 0x00, 0x00, 0x00, 0x0B, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x0D, 0x00, 0x00,
                         0x00, 0x0E, 0xFF, 0xFF, 0xFC, 0x18, 0x00, 0x0F, 0x12, 0x06, 0x02, 0x3F, 0xCF, 0x03};
// Version 5.2 with a name after it.
const Bytes kVersionFrame{0x02, 0x07, 0x00, 0x05, 0x02, 0x78, 0x45, 0x53, 0x43, 0x15, 0x22, 0x03};

std::vector<Bytes> PushAll(VescParser& parser, const Bytes& bytes) {
  return parser.Push(bytes.data(), bytes.size());
}

Bytes Payload(const Bytes& frame) {
  return Bytes(frame.begin() + 2, frame.end() - 3);
}

Bytes Joined(std::initializer_list<Bytes> parts) {
  Bytes out;
  for (const Bytes& part : parts) out.insert(out.end(), part.begin(), part.end());
  return out;
}

}  // namespace

TEST(VescFrames, Requests) {
  EXPECT_EQ(VescVersionRequest(), (Bytes{0x02, 0x01, 0x00, 0x00, 0x00, 0x03}));
  EXPECT_EQ(VescValuesRequest(), (Bytes{0x02, 0x01, 0x04, 0x40, 0x84, 0x03}));
  EXPECT_EQ(VescAliveFrame(), (Bytes{0x02, 0x01, 0x1E, 0xF3, 0xFF, 0x03}));
}

TEST(VescFrames, DutyCappedAndNeverNotFinite) {
  const Bytes quarter{0x02, 0x05, 0x05, 0x00, 0x00, 0x61, 0xA8, 0x2F, 0xAE, 0x03};
  const Bytes back{0x02, 0x05, 0x05, 0xFF, 0xFE, 0x79, 0x60, 0x4E, 0xC0, 0x03};
  const Bytes stop{0x02, 0x05, 0x05, 0x00, 0x00, 0x00, 0x00, 0x23, 0x57, 0x03};
  EXPECT_EQ(VescDutyFrame(0.25), quarter);
  EXPECT_EQ(VescDutyFrame(-1.0), back);
  EXPECT_EQ(VescDutyFrame(-3.0), back);
  EXPECT_EQ(VescDutyFrame(0.0), stop);
  EXPECT_EQ(VescDutyFrame(std::numeric_limits<double>::quiet_NaN()), stop);
  EXPECT_EQ(VescDutyFrame(std::numeric_limits<double>::infinity()), stop);
}

TEST(VescFrames, OnlyShortPayloads) {
  EXPECT_TRUE(EncodeVescFrame({}).empty());
  EXPECT_TRUE(EncodeVescFrame(Bytes(256, 0x11)).empty());
  EXPECT_EQ(EncodeVescFrame(Bytes(255, 0x11)).size(), 260u);
  EXPECT_EQ(EncodeVescFrame(Payload(kValuesFrame)), kValuesFrame);
}

TEST(VescValues, FieldsOfAnAnswer) {
  const std::optional<VescValues> values = DecodeVescValues(Payload(kValuesFrame));
  ASSERT_TRUE(values);
  EXPECT_DOUBLE_EQ(values->fet_temp_c, 31.5);
  EXPECT_DOUBLE_EQ(values->motor_temp_c, -5.2);
  EXPECT_DOUBLE_EQ(values->motor_current_a, 12.34);
  EXPECT_DOUBLE_EQ(values->input_current_a, -2.5);
  EXPECT_DOUBLE_EQ(values->duty, -0.25);
  EXPECT_EQ(values->erpm, -4200);
  EXPECT_DOUBLE_EQ(values->voltage_v, 26.4);
  EXPECT_EQ(values->ticks, -1000);
  EXPECT_EQ(values->ticks_absolute, 987654);
  EXPECT_EQ(values->fault, 2);
}

TEST(VescValues, OnlyItsCommandAndLength) {
  Bytes payload = Payload(kValuesFrame);
  payload.pop_back();
  EXPECT_FALSE(DecodeVescValues(payload));
  payload = Payload(kValuesFrame);
  payload[0] = 0x05;
  EXPECT_FALSE(DecodeVescValues(payload));
  // A newer firmware may send more behind the fault.
  payload = Payload(kValuesFrame);
  payload.push_back(0x77);
  EXPECT_TRUE(DecodeVescValues(payload));
  EXPECT_FALSE(DecodeVescValues({}));
}

TEST(VescVersion, MajorAndMinor) {
  const std::optional<VescVersion> version = DecodeVescVersion(Payload(kVersionFrame));
  ASSERT_TRUE(version);
  EXPECT_EQ(version->major, 5);
  EXPECT_EQ(version->minor, 2);
  EXPECT_FALSE(DecodeVescVersion({0x00, 0x05}));
  EXPECT_FALSE(DecodeVescVersion(Payload(kValuesFrame)));
}

TEST(VescParser, FindsFramesInAStream) {
  VescParser parser;
  EXPECT_EQ(PushAll(parser, Joined({kVersionFrame, kValuesFrame})),
            (std::vector<Bytes>{Payload(kVersionFrame), Payload(kValuesFrame)}));
  EXPECT_EQ(parser.Stats().frames, 2u);
  EXPECT_EQ(parser.Stats().dropped_bytes, 0u);

  // Byte by byte, the payload only with the end byte.
  VescParser slow;
  for (size_t i = 0; i + 1 < kValuesFrame.size(); i++) EXPECT_TRUE(slow.Push(&kValuesFrame[i], 1).empty());
  EXPECT_EQ(slow.Push(&kValuesFrame.back(), 1), (std::vector<Bytes>{Payload(kValuesFrame)}));
}

TEST(VescParser, AFrameBehindNoiseIsFound) {
  VescParser parser;
  // Noise with a start byte in it whose length reaches past the frame behind it: the parser waits for that many
  // bytes, then finds the frame it held back.
  const Bytes noise{0x55, 0x02, 0x10, 0xAA};
  EXPECT_TRUE(PushAll(parser, Joined({noise, kVersionFrame})).empty());
  EXPECT_EQ(PushAll(parser, kValuesFrame), (std::vector<Bytes>{Payload(kVersionFrame), Payload(kValuesFrame)}));
  EXPECT_EQ(parser.Stats().frames, 2u);
  EXPECT_EQ(parser.Stats().dropped_bytes, noise.size());
  EXPECT_EQ(parser.Stats().frame_errors + parser.Stats().crc_errors, 1u);
}

TEST(VescParser, DamagedFramesAreCounted) {
  VescParser parser;
  Bytes damaged = kVersionFrame;
  damaged[4] ^= 0x01;
  EXPECT_EQ(PushAll(parser, Joined({damaged, kVersionFrame})), (std::vector<Bytes>{Payload(kVersionFrame)}));
  EXPECT_EQ(parser.Stats().crc_errors, 1u);

  // Lengths the parser does not take: none, and more than its limit.
  VescParser small(8);
  EXPECT_TRUE(PushAll(small, {0x02, 0x00, 0x02, 0x09}).empty());
  EXPECT_EQ(small.Stats().frame_errors, 2u);
  EXPECT_EQ(PushAll(small, Joined({{0x11}, kVersionFrame})), (std::vector<Bytes>{Payload(kVersionFrame)}));
  // Two length bytes (start 03) are noise.
  VescParser parser3;
  EXPECT_TRUE(PushAll(parser3, {0x03, 0x00, 0x01, 0x00, 0x00, 0x00, 0x03}).empty());
  EXPECT_EQ(parser3.Stats().frames, 0u);
}

TEST(VescParser, ResetForgetsAFrameBegun) {
  VescParser parser;
  const Bytes begun(kValuesFrame.begin(), kValuesFrame.begin() + 20);
  EXPECT_TRUE(PushAll(parser, begun).empty());
  parser.Reset();
  EXPECT_EQ(parser.Stats().dropped_bytes, 20u);
  EXPECT_EQ(PushAll(parser, kVersionFrame), (std::vector<Bytes>{Payload(kVersionFrame)}));
}
