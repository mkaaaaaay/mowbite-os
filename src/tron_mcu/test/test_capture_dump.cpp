#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

#include "tron_mcu/capture_dump.h"
#include "tron_mcu/mcu_codec.h"

using namespace tron;

namespace {

constexpr uint8_t kFromMcu = static_cast<uint8_t>(PacketType::kMcuToHost);

std::string Hex(const std::vector<uint8_t>& bytes) {
  std::string out;
  char pair[3];
  for (uint8_t b : bytes) {
    std::snprintf(pair, sizeof(pair), "%02x", b);
    out += pair;
  }
  return out;
}

SubPacket Speed(float linear, float angular) {
  SubPacket packet{kFromMcu, static_cast<uint8_t>(Module::kSpeed), std::vector<uint8_t>(8)};
  std::memcpy(packet.payload.data(), &linear, 4);
  std::memcpy(packet.payload.data() + 4, &angular, 4);
  return packet;
}

// bumper, rain, lift, stop, power_off, battery_gate, cutter_size, press_module, bumper_right, bumper_left
SubPacket Sensor(std::vector<uint8_t> bytes) {
  return {kFromMcu, static_cast<uint8_t>(Module::kSensor), std::move(bytes)};
}

// As the MCU sends them: right before left, negative forwards.
SubPacket Motors(int16_t cutter, int16_t left, int16_t right) {
  SubPacket packet{kFromMcu, static_cast<uint8_t>(Module::kMotors), std::vector<uint8_t>(32)};
  const int16_t rpm[4] = {cutter, static_cast<int16_t>(-right), static_cast<int16_t>(-left), 0};
  for (int i = 0; i < 4; ++i) std::memcpy(packet.payload.data() + 8 * i, &rpm[i], 2);
  return packet;
}

std::vector<std::string> Dump(const std::string& capture, bool* ok = nullptr) {
  std::istringstream in(capture);
  std::ostringstream out;
  const bool result = DumpCapture(in, out);
  if (ok) *ok = result;
  std::vector<std::string> lines;
  std::istringstream text(out.str());
  for (std::string line; std::getline(text, line);) lines.push_back(line);
  return lines;
}

}  // namespace

TEST(CaptureDump, DecodesSpeedSensorAndMotors) {
  const auto frame = EncodeFrame({Speed(0.05f, -0.25f), Sensor({0, 0, 1, 0, 0, 0, 2, 0, 0, 1})});
  const auto motors = EncodeFrame({Motors(0, -12, 13)});
  bool ok = false;
  const auto lines = Dump("10.5 " + Hex(frame) + "\n10.75 " + Hex(motors) + "\n", &ok);
  ASSERT_EQ(lines.size(), 4u);
  EXPECT_TRUE(ok);
  EXPECT_EQ(lines[0], "{\"t\":10.500000,\"speed\":[0.05,-0.25]}");
  EXPECT_EQ(lines[1],
            "{\"t\":10.500000,\"sensor\":{\"bumper\":0,\"rain\":0,\"lift\":1,\"stop\":0,\"bumper_left\":1,"
            "\"bumper_right\":0}}");
  EXPECT_EQ(lines[2], "{\"t\":10.750000,\"motors\":{\"cutter\":0,\"left\":-12,\"right\":13}}");
  EXPECT_EQ(lines[3],
            "{\"summary\":{\"lines\":2,\"bad_lines\":0,\"bytes\":" + std::to_string(frame.size() + motors.size()) +
                ",\"frames\":2,\"checksum_errors\":0,\"length_errors\":0,\"escape_errors\":0,\"overflows\":0,"
                "\"dropped_bytes\":0,\"faults_after_first_frame\":0}}");
}

TEST(CaptureDump, FrameSplitOverChunksTakesTheTimeOfItsLastChunk) {
  const std::string hex = Hex(EncodeFrame({Speed(0.0f, 0.0f)}));
  const auto lines = Dump("1.0 " + hex.substr(0, 6) + "\n1.25 " + hex.substr(6) + "\n");
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "{\"t\":1.250000,\"speed\":[0,0]}");
}

TEST(CaptureDump, CountsChecksumErrorsAndBytesOutsideFrames) {
  auto frame = EncodeFrame({Speed(0.1f, 0.0f)});
  frame[5] ^= 0x01;  // first payload byte
  const auto good = EncodeFrame({Speed(0.0f, 0.0f)});
  const auto lines = Dump("2.0 0102" + Hex(frame) + Hex(good) + "\n");
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "{\"t\":2.000000,\"speed\":[0,0]}");
  EXPECT_NE(lines[1].find("\"frames\":1,\"checksum_errors\":1,"), std::string::npos);
  EXPECT_NE(lines[1].find("\"dropped_bytes\":2,"), std::string::npos);
}

TEST(CaptureDump, OtherModulesByNumberAndShortPayloadsAsInvalid) {
  SubPacket version{kFromMcu, static_cast<uint8_t>(Module::kVersion), {0, 6, 36, 0, 6, 34, 0, 0, 0}};
  SubPacket short_speed{kFromMcu, static_cast<uint8_t>(Module::kSpeed), {1, 2, 3}};
  const auto lines = Dump("3 " + Hex(EncodeFrame({version, short_speed})) + "\n");
  ASSERT_EQ(lines.size(), 3u);
  EXPECT_EQ(lines[0], "{\"t\":3.000000,\"module\":12}");
  EXPECT_EQ(lines[1], "{\"t\":3.000000,\"module\":4,\"invalid\":true}");
}

TEST(CaptureDump, HostPacketsOnTheLineAreShownByType) {
  const auto lines = Dump("4 " + Hex(EncodeFrame({ChargePacket(false)})) + "\n");
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "{\"t\":4.000000,\"type\":0,\"module\":3}");
}

TEST(CaptureDump, UnreadableLinesAreCountedAndFail) {
  const std::string hex = Hex(EncodeFrame({Speed(0.0f, 0.0f)}));
  bool ok = true;
  const auto lines = Dump("x " + hex + "\n5 abc\n5 zz\n5 " + hex + " extra\n\n6 " + hex + "\n", &ok);
  EXPECT_FALSE(ok);
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "{\"t\":6.000000,\"speed\":[0,0]}");
  EXPECT_NE(lines[1].find("\"lines\":5,\"bad_lines\":4,"), std::string::npos);
}

TEST(CaptureDump, EmptyCaptureGivesOnlyTheSummary) {
  bool ok = false;
  const auto lines = Dump("", &ok);
  EXPECT_TRUE(ok);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines[0].rfind("{\"summary\":{\"lines\":0,", 0), 0u);
}

// Full analysis 2, os02-a F1: a speed that is not a number is no JSON number.
TEST(CaptureDump, ASpeedThatIsNotANumberIsShownInvalid) {
  const auto lines = Dump("7 " + Hex(EncodeFrame({Speed(std::nanf(""), 0.0f)})) + "\n");
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "{\"t\":7.000000,\"module\":4,\"invalid\":true}");
}

// os02-a F6: a capture with a gap is no complete capture.
TEST(CaptureDump, AFaultOfTheParserAfterTheFirstFrameFails) {
  const std::vector<uint8_t> frame = EncodeFrame({Speed(0.1f, 0.0f)});
  std::vector<uint8_t> flipped = frame;
  flipped[flipped.size() / 2] ^= 0x10;
  bool ok = true;
  const auto lines = Dump("1 " + Hex(frame) + "\n2 " + Hex(flipped) + "\n3 " + Hex(frame) + "\n", &ok);
  EXPECT_FALSE(ok);
  ASSERT_EQ(lines.size(), 3u);
  EXPECT_NE(lines[2].find("\"faults_after_first_frame\":1"), std::string::npos);
  // Bytes between two frames are a gap as well.
  ok = true;
  Dump("1 " + Hex(frame) + "\n2 0102\n3 " + Hex(frame) + "\n", &ok);
  EXPECT_FALSE(ok);
}

TEST(CaptureDump, WhatComesBeforeTheFirstFrameAndACutLastFrameAreNoFault) {
  const std::vector<uint8_t> frame = EncodeFrame({Speed(0.1f, 0.0f)});
  // The capture begins in the middle of a frame and ends in one.
  const std::vector<uint8_t> tail(frame.begin() + 3, frame.end());
  const std::vector<uint8_t> head(frame.begin(), frame.begin() + 5);
  bool ok = false;
  const auto lines = Dump("1 " + Hex(tail) + "\n2 " + Hex(frame) + "\n3 " + Hex(head) + "\n", &ok);
  EXPECT_TRUE(ok);
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_NE(lines[1].find("\"faults_after_first_frame\":0"), std::string::npos);
}

TEST(CaptureDump, AnOutputThatCannotBeWrittenFails) {
  std::istringstream in("1 " + Hex(EncodeFrame({Speed(0.1f, 0.0f)})) + "\n");
  std::ostringstream out;
  out.setstate(std::ios::badbit);
  EXPECT_FALSE(DumpCapture(in, out));
}
