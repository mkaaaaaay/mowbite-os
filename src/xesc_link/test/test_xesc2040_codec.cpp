#include <gtest/gtest.h>

#include <limits>

#include "mowbite_serial/cobs.h"
#include "xesc_link/xesc2040_codec.h"

using namespace xesc;

namespace {

using Bytes = std::vector<uint8_t>;

// seq 4660, firmware 1.3; 27.5 V, board 31.25 C, motor 40.5 C, -1.5 A, duty 0.25; ticks 1000, absolute 123456;
// direction set; faults watchdog and invalid hall.
const Bytes kStatus{0x01, 0x34, 0x12, 0x00, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3B, 0x40,
                    0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x3F, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x44,
                    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF8, 0xBF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                    0xD0, 0x3F, 0xE8, 0x03, 0x00, 0x00, 0x40, 0xE2, 0x01, 0x00, 0x01, 0x82, 0x00, 0x00, 0x00};

}  // namespace

TEST(Xesc2040Status, FieldsOfAFrame) {
  const std::optional<Xesc2040Status> status = DecodeXesc2040Status(kStatus);
  ASSERT_TRUE(status);
  EXPECT_EQ(status->seq, 4660u);
  EXPECT_EQ(status->firmware_major, 1);
  EXPECT_EQ(status->firmware_minor, 3);
  EXPECT_EQ(status->voltage_v, 27.5);
  EXPECT_EQ(status->board_temp_c, 31.25);
  EXPECT_EQ(status->motor_temp_c, 40.5);
  EXPECT_EQ(status->current_a, -1.5);
  EXPECT_EQ(status->duty, 0.25);
  EXPECT_EQ(status->ticks, 1000u);
  EXPECT_EQ(status->ticks_absolute, 123456u);
  EXPECT_TRUE(status->direction);
  EXPECT_EQ(status->faults, kXesc2040Watchdog | kXesc2040InvalidHall);
}

TEST(Xesc2040Status, OnlyItsTypeAndLength) {
  Bytes body = kStatus;
  body[0] = 0x02;
  EXPECT_FALSE(DecodeXesc2040Status(body));
  body = kStatus;
  body.pop_back();
  EXPECT_FALSE(DecodeXesc2040Status(body));
  body = kStatus;
  body.push_back(0);
  EXPECT_FALSE(DecodeXesc2040Status(body));
  EXPECT_FALSE(DecodeXesc2040Status({}));
}

TEST(Xesc2040Duty, CappedAndNeverNotFinite) {
  const Bytes quarter{0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xD0, 0x3F};
  const Bytes back{0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0xBF};
  const Bytes stop{0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  EXPECT_EQ(Xesc2040DutyBody(0.25), quarter);
  EXPECT_EQ(Xesc2040DutyBody(-1.0), back);
  EXPECT_EQ(Xesc2040DutyBody(-7.5), back);
  EXPECT_EQ(Xesc2040DutyBody(0.0), stop);
  EXPECT_EQ(Xesc2040DutyBody(std::numeric_limits<double>::quiet_NaN()), stop);
  EXPECT_EQ(Xesc2040DutyBody(std::numeric_limits<double>::infinity()), stop);
  EXPECT_EQ(Xesc2040DutyBody(-std::numeric_limits<double>::infinity()), stop);
  EXPECT_EQ(mowbite_serial::EncodeCobsFrame(Xesc2040DutyBody(0.25)),
            (Bytes{0x02, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x05, 0xD0, 0x3F, 0x8E, 0x0C, 0x00}));
}

TEST(Xesc2040Settings, FieldsOnTheLine) {
  Xesc2040Settings settings;
  settings.hall_table = {255, 1, 3, 2, 5, 6, 4, 255};
  settings.current_limit_a = 2.5f;
  settings.acceleration = 4.0f;
  settings.has_motor_temp = true;
  settings.motor_temp_min_c = -20.0f;
  settings.motor_temp_max_c = 80.0f;
  settings.board_temp_min_c = -10.0f;
  settings.board_temp_max_c = 70.0f;
  EXPECT_EQ(Xesc2040SettingsBody(settings),
            (Bytes{0x03, 0xFF, 0x01, 0x03, 0x02, 0x05, 0x06, 0x04, 0xFF, 0x00, 0x00, 0x20,
                   0x40, 0x00, 0x00, 0x80, 0x40, 0x01, 0x00, 0x00, 0xA0, 0xC1, 0x00, 0x00,
                   0xA0, 0x42, 0x00, 0x00, 0x20, 0xC1, 0x00, 0x00, 0x8C, 0x42}));
}
