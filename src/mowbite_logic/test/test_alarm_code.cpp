#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "mowbite_logic/alarm_code.h"

using namespace mowbite_logic;

namespace {

using Names = std::vector<std::string>;

const Names kCode{"home", "start", "power", "home"};

struct Entry {
  AlarmCode code;
  double t = 100;

  explicit Entry(const Names& names = kCode) { EXPECT_TRUE(code.Set(names)); }

  CodePress Short(Button button, double later = 1) {
    t += later;
    return code.Press(button, Press::kShort, true, t);
  }
  // Power, then these; what the last of them did.
  CodePress Enter(const std::vector<Button>& buttons) {
    CodePress last = Short(Button::kPower);
    for (const Button button : buttons) last = Short(button);
    return last;
  }
  CodePress Right() { return Enter({Button::kHome, Button::kStart, Button::kPower, Button::kHome}); }
  CodePress Wrong() { return Enter({Button::kHome, Button::kHome, Button::kHome, Button::kHome}); }
};

TEST(AlarmCode, TakesFourToTenKnownButtonsOrNone) {
  AlarmCode code;
  EXPECT_FALSE(code.set());
  for (const Names& bad : {Names{"home"}, Names(3, "home"), Names(11, "home"), Names{"home", "home", "home", "stop"},
                           Names{"home", "home", "home", ""}}) {
    EXPECT_FALSE(code.Set(bad));
    EXPECT_FALSE(code.set());
  }
  // With the press of power before it that would be the gesture of the setup WLAN.
  EXPECT_FALSE(code.Set({"power", "power", "power", "power"}));
  EXPECT_FALSE(code.Set({"power", "home", "power", "power", "power"}));
  EXPECT_TRUE(code.Set({"power", "power", "power", "home"}));
  EXPECT_TRUE(code.Set(Names(10, "start")));
  EXPECT_TRUE(code.Set(kCode));
  EXPECT_EQ(code.names(), kCode);
  // One that does not fit leaves the code before.
  EXPECT_FALSE(code.Set({"home"}));
  EXPECT_EQ(code.names(), kCode);
  EXPECT_TRUE(code.Set({}));
  EXPECT_FALSE(code.set());
}

TEST(AlarmCode, PowerThenTheCodeIsRight) {
  Entry e;
  EXPECT_EQ(e.Short(Button::kPower), CodePress::kTaken);
  EXPECT_EQ(e.code.shown(), "entering");
  EXPECT_EQ(e.code.presses(), 0);
  EXPECT_EQ(e.Short(Button::kHome), CodePress::kTaken);
  EXPECT_EQ(e.code.presses(), 1);
  EXPECT_EQ(e.Short(Button::kStart), CodePress::kTaken);
  EXPECT_EQ(e.Short(Button::kPower), CodePress::kTaken);
  EXPECT_EQ(e.Short(Button::kHome), CodePress::kRight);
  EXPECT_EQ(e.code.shown(), "right");
  EXPECT_EQ(e.code.presses(), 0);
  EXPECT_FALSE(e.code.Tick(e.t + 2.9));
  EXPECT_TRUE(e.code.Tick(e.t + 3));
  EXPECT_EQ(e.code.shown(), "");
}

TEST(AlarmCode, WithoutACodeOrWithoutPowerFirstTheButtonsDoWhatTheyAlwaysDo) {
  AlarmCode none;
  EXPECT_EQ(none.Press(Button::kPower, Press::kShort, true, 1), CodePress::kNone);
  Entry e;
  EXPECT_EQ(e.Short(Button::kHome), CodePress::kNone);
  EXPECT_EQ(e.code.Press(Button::kStart, Press::kHeld, true, e.t), CodePress::kNone);
  EXPECT_EQ(e.code.Press(Button::kPower, Press::kHeld, true, e.t), CodePress::kNone);
  EXPECT_EQ(e.code.shown(), "");
}

TEST(AlarmCode, WhileTheMowerWorksNoPressIsTaken) {
  Entry e;
  EXPECT_EQ(e.code.Press(Button::kPower, Press::kShort, false, e.t), CodePress::kNone);
  EXPECT_EQ(e.code.shown(), "");
  // Nor once it set off amid an entry: START pauses it.
  e.Short(Button::kPower);
  EXPECT_EQ(e.code.Press(Button::kStart, Press::kShort, false, e.t + 1), CodePress::kNone);
  EXPECT_EQ(e.code.shown(), "");
}

TEST(AlarmCode, AHeldButtonEndsTheEntryAndStartsNothing) {
  Entry e;
  e.Short(Button::kPower);
  EXPECT_EQ(e.code.Press(Button::kStart, Press::kHeld, true, e.t + 1), CodePress::kTaken);
  EXPECT_EQ(e.code.shown(), "");
  e.Short(Button::kPower);
  EXPECT_EQ(e.code.Press(Button::kPower, Press::kHeld, true, e.t + 1), CodePress::kNone);
  EXPECT_EQ(e.code.shown(), "");
}

TEST(AlarmCode, TenSecondsWithoutAPressEndTheEntry) {
  Entry e;
  e.Short(Button::kPower);
  e.Short(Button::kHome, 9.9);
  EXPECT_EQ(e.code.shown(), "entering");
  // Too late: no press of the code any more.
  EXPECT_EQ(e.Short(Button::kStart, 10), CodePress::kNone);
  EXPECT_EQ(e.code.shown(), "");
  EXPECT_EQ(e.Right(), CodePress::kRight);
}

TEST(AlarmCode, FiveWrongOnesLockItTwiceAsLongEachTime) {
  Entry e;
  double lock = AlarmCode::kLockS;
  for (int round = 0; round < 6; ++round) {
    for (int i = 1; i < AlarmCode::kTries; ++i) ASSERT_EQ(e.Wrong(), CodePress::kWrong) << round;
    EXPECT_EQ(e.code.shown(), "wrong");
    ASSERT_EQ(e.Wrong(), CodePress::kLocked);
    EXPECT_DOUBLE_EQ(e.code.lock_s(), lock) << round;
    const double until = e.t + lock;
    // Power shows the lock and begins nothing, so the right code is none.
    e.t = until - 20;
    EXPECT_EQ(e.Short(Button::kPower), CodePress::kTaken);
    EXPECT_EQ(e.code.shown(), "locked");
    EXPECT_EQ(e.Short(Button::kHome), CodePress::kNone);
    e.t = until;
    lock = std::min(2 * lock, AlarmCode::kLockMaxS);
  }
  EXPECT_DOUBLE_EQ(lock, AlarmCode::kLockMaxS);
  ASSERT_EQ(e.Right(), CodePress::kRight);
  for (int i = 1; i < AlarmCode::kTries; ++i) ASSERT_EQ(e.Wrong(), CodePress::kWrong);
  ASSERT_EQ(e.Wrong(), CodePress::kLocked);
  EXPECT_DOUBLE_EQ(e.code.lock_s(), AlarmCode::kLockS);
}

TEST(AlarmCode, ANewCodeEndsTheLock) {
  Entry e;
  for (int i = 0; i < AlarmCode::kTries; ++i) e.Wrong();
  ASSERT_EQ(e.code.shown(), "locked");
  ASSERT_TRUE(e.code.Set(kCode));
  EXPECT_EQ(e.Right(), CodePress::kRight);
}

}  // namespace
