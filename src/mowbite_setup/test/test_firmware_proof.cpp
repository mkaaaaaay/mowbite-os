#include <gtest/gtest.h>

#include <string>

#include "mowbite_setup/firmware_proof.h"

using namespace mowbite_setup;

namespace {

mowbite_hold::FirmwareHold Hold(const std::string& id) {
  mowbite_hold::FirmwareHold hold;
  hold.closed = true;
  hold.id = id;
  hold.board = "chassis";
  return hold;
}

LinkSum Seconds(double seconds) {
  LinkSum sum;
  sum.seconds = seconds;
  sum.messages = 1;
  return sum;
}

class FirmwareProofTest : public ::testing::Test {
 protected:
  // One hw/status, 0.1 s after the one before.
  void Stop(bool pressed, bool latched, bool heard = true, const std::string& source = "driver") {
    now_ += 0.1;
    proof_.OnStop({heard, pressed, latched, source}, now_);
  }
  void PressAndRelease() {
    Stop(false, false);
    Stop(true, true);
    Stop(false, true);
  }
  json Body() {
    const auto text = proof_.TakeText();
    if (text) body_ = json::parse(*text);
    return body_;
  }

  FirmwareProof proof_;
  double now_ = 100;
  json body_;
};

TEST_F(FirmwareProofTest, WithoutAHoldOrItsIdOnlyTheVersions) {
  proof_.OnFirmware({{"chassis", "0.6.36"}});
  PressAndRelease();
  EXPECT_FALSE(proof_.held());
  const json versions = json::parse(R"({"id": null, "boards": {"chassis": "0.6.36"}, "source": ""})");
  EXPECT_EQ(Body(), versions);
  auto hold = Hold("");
  hold.unreadable = true;
  proof_.OnHold(hold);
  PressAndRelease();
  EXPECT_TRUE(proof_.held());
  EXPECT_EQ(Body(), versions);
}

TEST_F(FirmwareProofTest, StopCountsOnlyFreeThenPressedThenFree) {
  proof_.OnHold(Hold("a1"));
  EXPECT_EQ(Body()["stop"], "waiting");
  // Pressed since before the hold: the press was not seen.
  Stop(true, true);
  EXPECT_EQ(Body()["stop"], "waiting");
  Stop(false, true);
  EXPECT_EQ(Body()["stop"], "waiting");
  Stop(false, false);
  EXPECT_EQ(Body()["stop"], "free");
  // The input alone, without its emergency, is no press.
  Stop(true, false);
  EXPECT_EQ(Body()["stop"], "free");
  Stop(true, true);
  EXPECT_EQ(Body()["stop"], "pressed");
  Stop(false, true);
  EXPECT_EQ(Body()["stop"], "released");
  // It stays proven, whatever comes later.
  Stop(false, false, false);
  EXPECT_EQ(Body()["stop"], "released");
}

TEST_F(FirmwareProofTest, ABrokenRowOfStopStartsAnew) {
  proof_.OnHold(Hold("a1"));
  Stop(false, false);
  Stop(true, true);
  // The board fell silent: its input reads as free without being heard.
  Stop(false, true, false);
  Stop(false, true);
  EXPECT_EQ(Body()["stop"], "waiting");
  Stop(false, false);
  Stop(true, true);
  Stop(false, true, true, "another driver");
  EXPECT_EQ(Body()["stop"], "waiting");
  Stop(false, false, true, "another driver");
  Stop(true, true, true, "another driver");
  now_ += 5;
  Stop(false, true, true, "another driver");
  EXPECT_EQ(Body()["stop"], "waiting");
}

TEST_F(FirmwareProofTest, ANewIdNeedsEverythingAgain) {
  proof_.OnHold(Hold("a1"));
  PressAndRelease();
  proof_.OnLink(Seconds(60));
  ASSERT_TRUE(proof_.LinkDue(60));
  proof_.LinkJudged(std::nullopt);
  for (int i = 0; i < 10; ++i) proof_.OnPosition(now_ + i);
  EXPECT_EQ(Body()["stop"], "released");
  EXPECT_EQ(Body()["link"], true);
  EXPECT_EQ(Body()["positions"], true);
  proof_.OnHold(Hold("b2"));
  const json body = Body();
  EXPECT_EQ(body["id"], "b2");
  EXPECT_EQ(body["stop"], "waiting");
  EXPECT_EQ(body["link"], false);
  EXPECT_EQ(body["positions"], false);
}

TEST_F(FirmwareProofTest, AnotherVersionNeedsEverythingAgain) {
  proof_.OnHold(Hold("a1"));
  proof_.OnFirmware({{"chassis", "0.6.36"}, {"cutter", ""}});
  proof_.OnSource("listed");
  PressAndRelease();
  // A driver that starts knows no version for a while.
  proof_.OnFirmware({{"chassis", ""}, {"cutter", ""}});
  EXPECT_EQ(Body()["stop"], "released");
  EXPECT_TRUE(Body()["boards"]["chassis"].is_null());
  proof_.OnFirmware({{"chassis", "0.6.36"}, {"cutter", "0.6.34"}});
  EXPECT_EQ(Body()["stop"], "released");
  EXPECT_EQ(Body()["boards"], json::parse(R"({"chassis": "0.6.36", "cutter": "0.6.34"})"));
  proof_.OnFirmware({{"chassis", "0.6.37"}});
  EXPECT_EQ(Body()["stop"], "waiting");
  // Also when the driver started in between.
  PressAndRelease();
  proof_.OnFirmware({{"chassis", ""}});
  EXPECT_EQ(Body()["stop"], "released");
  proof_.OnFirmware({{"chassis", "0.6.38"}});
  EXPECT_EQ(Body()["stop"], "waiting");
  EXPECT_EQ(Body()["source"], "listed");
}

TEST_F(FirmwareProofTest, AFaultOfTheLinkCountsAnew) {
  proof_.OnHold(Hold("a1"));
  proof_.OnLink(Seconds(59));
  EXPECT_FALSE(proof_.LinkDue(60));
  proof_.OnLink(Seconds(1));
  ASSERT_TRUE(proof_.LinkDue(60));
  proof_.LinkJudged(json{{"value_id", "checksum_errors"}});
  EXPECT_FALSE(proof_.LinkDue(60));
  EXPECT_EQ(Body()["link"], false);
  EXPECT_EQ(Body()["link_fault"]["value_id"], "checksum_errors");
  proof_.OnLink(Seconds(60));
  ASSERT_TRUE(proof_.LinkDue(60));
  proof_.LinkJudged(std::nullopt);
  EXPECT_EQ(Body()["link"], true);
  EXPECT_TRUE(Body()["link_fault"].is_null());
}

TEST_F(FirmwareProofTest, PositionsNeedTheirRate) {
  proof_.OnHold(Hold("a1"));
  for (int i = 0; i < 20; ++i) proof_.OnPosition(now_ += 2);
  EXPECT_EQ(Body()["positions"], false);
  for (int i = 0; i < 10; ++i) proof_.OnPosition(now_ += 0.1);
  EXPECT_EQ(Body()["positions"], true);
}

TEST_F(FirmwareProofTest, TheTextComesOnceUnlessItWasNotWritten) {
  proof_.OnHold(Hold("a1"));
  EXPECT_TRUE(proof_.TakeText());
  EXPECT_FALSE(proof_.TakeText());
  proof_.WriteAgain();
  EXPECT_TRUE(proof_.TakeText());
}

}  // namespace
