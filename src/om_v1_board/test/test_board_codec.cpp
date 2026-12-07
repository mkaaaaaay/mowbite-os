#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "mowbite_serial/cobs.h"
#include "om_v1_board/board_codec.h"

using namespace om_v1;

namespace {

using Bytes = std::vector<uint8_t>;

// Bits 0, 1, 3, 4 and 7; ranges 0.5, 1.25, -1, 2 and 3.5 m; latch and lift; 28.5 V, 26.25 V, 1.5 A; 87 %.
const Bytes kStatus{0x01, 0x9B, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0xA0, 0x3F, 0x00, 0x00, 0x80, 0xBF, 0x00, 0x00,
                    0x00, 0x40, 0x00, 0x00, 0x60, 0x40, 0x05, 0x00, 0x00, 0xE4, 0x41, 0x00, 0x00, 0xD2, 0x41, 0x00,
                    0x00, 0xC0, 0x3F, 0x57};
// The same status as the board sends it.
const Bytes kStatusOnTheLine{0x03, 0x01, 0x9B, 0x01, 0x01, 0x02, 0x3F, 0x01, 0x03, 0xA0, 0x3F, 0x01, 0x03, 0x80,
                             0xBF, 0x01, 0x01, 0x02, 0x40, 0x01, 0x04, 0x60, 0x40, 0x05, 0x01, 0x03, 0xE4, 0x41,
                             0x01, 0x03, 0xD2, 0x41, 0x01, 0x06, 0xC0, 0x3F, 0x57, 0xB9, 0x60, 0x00};
// 20 ms; 0.25, -0.5, 9.75 m/s2; 0.125, -0.25, 0.5 rad/s; 10, -20, 30.5 uT.
const Bytes kImu{0x02, 0x14, 0x00, 0x00, 0x00, 0x80, 0x3E, 0x00, 0x00, 0x00, 0xBF, 0x00, 0x00,
                 0x1C, 0x41, 0x00, 0x00, 0x00, 0x3E, 0x00, 0x00, 0x80, 0xBE, 0x00, 0x00, 0x00,
                 0x3F, 0x00, 0x00, 0x20, 0x41, 0x00, 0x00, 0xA0, 0xC1, 0x00, 0x00, 0xF4, 0x41};
// Everything unset, language en, with the wish for an answer.
const Bytes kSettingsUnset{0x11, 0xAA, 0xAA, 0xFF, 0xFF, 0x00, 0x00, 0x80, 0xBF, 0x00, 0x00, 0x80, 0xBF, 0x00, 0x00,
                           0x80, 0xBF, 0x00, 0x00, 0x80, 0xBF, 0x00, 0x00, 0x80, 0xBF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                           0x65, 0x6E, 0xFF, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03};
// 5 V sound module on, background sounds off, charge current unset; rain 700; 29.4 V, 1.5 A, 29 V, 21 V, 28 V;
// lift 100 ms, tilt 2500 ms; pitch 15; de; volume 80; inputs lift low, lift low, stop low, stop high, 4 off, 2 unset.
const Bytes kSettingsSome{0x12, 0xA1, 0xAA, 0xBC, 0x02, 0x33, 0x33, 0xEB, 0x41, 0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00,
                          0xE8, 0x41, 0x00, 0x00, 0xA8, 0x41, 0x00, 0x00, 0xE0, 0x41, 0x64, 0x00, 0xC4, 0x09, 0x0F,
                          0x64, 0x65, 0x50, 0x09, 0x09, 0x0A, 0x02, 0x00, 0x00, 0x00, 0x00, 0x03, 0x03};

Settings SomeSettings() {
  Settings settings;
  settings.sound_module_5v = Option::kOn;
  settings.background_sounds = Option::kOff;
  settings.rain_threshold = 700;
  settings.charge_v_max = 29.4f;
  settings.charge_a_max = 1.5f;
  settings.battery_v_max = 29.0f;
  settings.battery_v_empty = 21.0f;
  settings.battery_v_full = 28.0f;
  settings.lift_period_ms = 100;
  settings.tilt_period_ms = 2500;
  settings.esc_off_max_pitch = 15;
  settings.language = {'d', 'e'};
  settings.volume_percent = 80;
  settings.inputs[0] = settings.inputs[1] = {InputRole::kLift, true};
  settings.inputs[2] = {InputRole::kStop, true};
  settings.inputs[3] = {InputRole::kStop, false};
  for (size_t i = 4; i < 8; i++) settings.inputs[i] = {InputRole::kOff, false};
  return settings;
}

}  // namespace

TEST(Status, FieldsOfAFrame) {
  const std::optional<Status> status = DecodeStatus(kStatus);
  ASSERT_TRUE(status);
  EXPECT_EQ(status->bits,
            kStatusReady | kStatusHostPower | kStatusEscPower | kStatusRain | kStatusPanelThere);
  EXPECT_EQ(status->ranges_m, (std::array<float, 5>{0.5f, 1.25f, -1.0f, 2.0f, 3.5f}));
  EXPECT_EQ(status->emergency, kBoardEmergencyLatch | kBoardEmergencyLift);
  EXPECT_EQ(status->charge_v, 28.5f);
  EXPECT_EQ(status->battery_v, 26.25f);
  EXPECT_EQ(status->charge_a, 1.5f);
  EXPECT_EQ(status->battery_percent, 87);
  EXPECT_TRUE(Finite(*status));
}

TEST(Status, FromTheLine) {
  mowbite_serial::CobsFrameParser parser;
  const std::vector<Bytes> bodies = parser.Push(kStatusOnTheLine.data(), kStatusOnTheLine.size());
  ASSERT_EQ(bodies.size(), 1u);
  EXPECT_EQ(bodies[0], kStatus);
}

TEST(Status, OnlyItsTypeAndLength) {
  Bytes body = kStatus;
  body[0] = 0x02;
  EXPECT_FALSE(DecodeStatus(body));
  body = kStatus;
  body.pop_back();
  EXPECT_FALSE(DecodeStatus(body));
  body = kStatus;
  body.push_back(0);
  EXPECT_FALSE(DecodeStatus(body));
  EXPECT_FALSE(DecodeStatus({}));
}

TEST(Status, AValueThatIsNotFiniteKeepsTheEmergency) {
  // The battery voltage as NaN.
  Bytes body = kStatus;
  body[27] = 0x00;
  body[28] = 0x00;
  body[29] = 0xC0;
  body[30] = 0x7F;
  const std::optional<Status> status = DecodeStatus(body);
  ASSERT_TRUE(status);
  EXPECT_TRUE(std::isnan(status->battery_v));
  EXPECT_FALSE(Finite(*status));
  EXPECT_EQ(status->emergency, kBoardEmergencyLatch | kBoardEmergencyLift);
}

TEST(Imu, FieldsOfAFrame) {
  const std::optional<Imu> imu = DecodeImu(kImu);
  ASSERT_TRUE(imu);
  EXPECT_EQ(imu->dt_ms, 20);
  EXPECT_EQ(imu->accel_mss, (std::array<float, 3>{0.25f, -0.5f, 9.75f}));
  EXPECT_EQ(imu->gyro_rads, (std::array<float, 3>{0.125f, -0.25f, 0.5f}));
  EXPECT_EQ(imu->mag_ut, (std::array<float, 3>{10.0f, -20.0f, 30.5f}));
  EXPECT_TRUE(Finite(*imu));

  Bytes body = kImu;
  body.pop_back();
  EXPECT_FALSE(DecodeImu(body));
  EXPECT_FALSE(DecodeImu(kStatus));
  // A turn rate of infinity.
  body = kImu;
  body[15] = 0x00;
  body[16] = 0x00;
  body[17] = 0x80;
  body[18] = 0x7F;
  ASSERT_TRUE(DecodeImu(body));
  EXPECT_FALSE(Finite(*DecodeImu(body)));
}

TEST(Button, FieldsOfAFrame) {
  const std::optional<Button> button = DecodeButton({0x03, 0x02, 0x01});
  ASSERT_TRUE(button);
  EXPECT_EQ(button->id, 2);
  EXPECT_EQ(button->duration, 1);
  EXPECT_FALSE(DecodeButton({0x03, 0x02}));
  EXPECT_FALSE(DecodeButton({0x42, 0x02, 0x01}));
}

TEST(Heartbeat, Bodies) {
  EXPECT_EQ(HeartbeatBody(false, false), (Bytes{0x42, 0x00, 0x00}));
  EXPECT_EQ(HeartbeatBody(true, false), (Bytes{0x42, 0x01, 0x00}));
  EXPECT_EQ(HeartbeatBody(false, true), (Bytes{0x42, 0x00, 0x01}));
  EXPECT_EQ(mowbite_serial::EncodeCobsFrame(HeartbeatBody(true, false)),
            (Bytes{0x03, 0x42, 0x01, 0x03, 0x60, 0x8C, 0x00}));
}

TEST(HostState, ModeSubModeAndQuality) {
  EXPECT_EQ(HostStateBody(HostMode::kAutonomous, 1, 77), (Bytes{0x43, 0x42, 0x4D}));
  EXPECT_EQ(HostStateBody(HostMode::kIdle, 0, 0), (Bytes{0x43, 0x01, 0x00}));
  // A sub mode keeps its two bits, a quality stays within 100.
  EXPECT_EQ(HostStateBody(HostMode::kRecording, 7, 250), (Bytes{0x43, 0xC3, 0x64}));
}

TEST(Settings, AllUnsetByDefault) {
  EXPECT_EQ(SettingsBody(Settings{}, true), kSettingsUnset);
}

TEST(Settings, FieldsOnTheLine) {
  EXPECT_EQ(SettingsBody(SomeSettings(), false), kSettingsSome);
  const Bytes line = mowbite_serial::EncodeCobsFrame(kSettingsSome);
  EXPECT_EQ(Bytes(line.end() - 3, line.end()), (Bytes{0x86, 0xF5, 0x00}));
  EXPECT_EQ(line.size(), 47u);
}

TEST(Settings, NotFiniteGoesOutUnset) {
  Settings settings;
  settings.charge_v_max = std::numeric_limits<float>::quiet_NaN();
  settings.battery_v_full = std::numeric_limits<float>::infinity();
  EXPECT_EQ(SettingsBody(settings, true), kSettingsUnset);
}

TEST(Settings, ReadBack) {
  const std::optional<Settings> settings = DecodeSettings(kSettingsSome);
  ASSERT_TRUE(settings);
  EXPECT_EQ(SettingsBody(*settings, false), kSettingsSome);
  EXPECT_EQ(settings->sound_module_5v, Option::kOn);
  EXPECT_EQ(settings->background_sounds, Option::kOff);
  EXPECT_EQ(settings->ignore_charge_current, Option::kUnset);
  EXPECT_EQ(settings->rain_threshold, 700);
  EXPECT_EQ(settings->charge_v_max, 29.4f);
  EXPECT_EQ(settings->tilt_period_ms, 2500);
  EXPECT_EQ(settings->esc_off_max_pitch, 15);
  EXPECT_EQ(settings->language, (std::array<char, 2>{'d', 'e'}));
  EXPECT_EQ(settings->volume_percent, 80);
  EXPECT_EQ(settings->inputs[2].role, InputRole::kStop);
  EXPECT_TRUE(settings->inputs[2].active_low);
  EXPECT_EQ(settings->inputs[3].role, InputRole::kStop);
  EXPECT_FALSE(settings->inputs[3].active_low);
  EXPECT_EQ(settings->inputs[4].role, InputRole::kOff);
  EXPECT_EQ(settings->inputs[9].role, InputRole::kUnset);
}

TEST(Settings, ShorterAndLongerBodies) {
  // Cut inside the fourth float: it and everything after it stay unset.
  const Bytes cut(kSettingsSome.begin(), kSettingsSome.begin() + 19);
  std::optional<Settings> settings = DecodeSettings(cut);
  ASSERT_TRUE(settings);
  EXPECT_EQ(settings->battery_v_max, 29.0f);
  EXPECT_EQ(settings->battery_v_empty, kUnsetFloat);
  EXPECT_EQ(settings->battery_v_full, kUnsetFloat);
  EXPECT_EQ(settings->lift_period_ms, kUnset16);
  EXPECT_EQ(settings->esc_off_max_pitch, kUnset8);
  EXPECT_EQ(settings->inputs[0].role, InputRole::kUnset);

  Bytes longer = kSettingsSome;
  longer.insert(longer.end(), {0x01, 0x02, 0x03});
  settings = DecodeSettings(longer);
  ASSERT_TRUE(settings);
  EXPECT_EQ(SettingsBody(*settings, false), kSettingsSome);

  EXPECT_FALSE(DecodeSettings({0x12}));
  EXPECT_FALSE(DecodeSettings(kStatus));
  // A role the firmware does not know counts as unset.
  Bytes odd = kSettingsSome;
  odd[33] = 0x0D;
  settings = DecodeSettings(odd);
  ASSERT_TRUE(settings);
  EXPECT_EQ(settings->inputs[0].role, InputRole::kUnset);
  EXPECT_TRUE(settings->inputs[0].active_low);
}
