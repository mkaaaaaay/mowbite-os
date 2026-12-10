#include <gtest/gtest.h>

#include <string>

#include "mowbite_net/openmower.h"

using namespace mowbite_net;

namespace {

std::string Body(const json& status) {
  return json{{"conf", json::object()}, {"parts", json::array()}, {"status", status}}.dump();
}

MowerView AtRest() {
  MowerView mower;
  mower.state_age = 0.1;
  mower.state = "IDLE";
  mower.hw_age = 0.1;
  mower.telemetry_ok = true;
  mower.blade_may_turn = false;
  mower.dock_contact = true;
  mower.alarm = "none";
  mower.now = 1796900000;
  return mower;
}

UpdaterView Offered() {
  return ReadUpdater(Body({{"os_switch", "on 1796900000"}, {"os", "switched 1796900000 kept start"}}));
}

std::string Reason(const std::optional<BackRefusal>& refusal) {
  return refusal ? refusal->reason : "";
}

}  // namespace

TEST(OpenMower, ReadyOnlyWhileTheOsRunsInOpenMowersPlace) {
  const UpdaterView on = ReadUpdater(Body({{"os_switch", "on 1796900000"}, {"os", "switched 1796900000 kept start"},
                                           {"os_at", "1796900100"}, {"switch_os", ""}}));
  EXPECT_TRUE(on.answered);
  EXPECT_TRUE(on.offered);
  EXPECT_FALSE(on.switching);
  EXPECT_EQ(on.status, (json{{"state", "ready"}, {"reason", nullptr}, {"progress", nullptr}, {"t", 1796900100},
                             {"last_back", nullptr}}));
  // OpenMower runs, the way there is offered: nothing to go back from.
  const UpdaterView off = ReadUpdater(Body({{"os_switch", "yes 900 keep import"}}));
  EXPECT_TRUE(off.answered);
  EXPECT_FALSE(off.offered);
  EXPECT_EQ(off.status["state"], "unavailable");
}

TEST(OpenMower, NoUpdaterIsUnavailable) {
  for (const std::string body : {"", "not json", "[]", R"({"status":"on"})", R"({"conf":{}})"}) {
    const UpdaterView view = ReadUpdater(body);
    EXPECT_FALSE(view.answered) << body;
    EXPECT_FALSE(view.offered) << body;
    EXPECT_EQ(view.status["state"], "unavailable") << body;
  }
}

TEST(OpenMower, RunningWithItsProgress) {
  const UpdaterView view = ReadUpdater(Body({{"os_switch", "on 1796900000"}, {"switch_os", "openmower export"},
                                             {"progress", "os back 40 1796900200"}, {"os_at", "1796900100"}}));
  EXPECT_TRUE(view.switching);
  EXPECT_EQ(view.status["state"], "running");
  EXPECT_EQ(view.status["progress"], (json{{"step", "back"}, {"percent", 40}, {"since", 1796900200}}));
  const UpdaterView unknown = ReadUpdater(Body({{"os_switch", "on 1"}, {"switch_os", "openmower om"},
                                                {"progress", "os back - 1796900200"}}));
  EXPECT_EQ(unknown.status["progress"]["percent"], nullptr);
  const UpdaterView none = ReadUpdater(Body({{"os_switch", "on 1"}, {"switch_os", "openmower om"}}));
  EXPECT_EQ(none.status["progress"], nullptr);
}

TEST(OpenMower, FailedWithAFixedReason) {
  const auto reason = [](const std::string& os) {
    return ReadUpdater(Body({{"os_switch", "on 1"}, {"os", os}, {"os_at", "1796900300"}})).status;
  };
  EXPECT_EQ(reason("error not_docked")["state"], "failed");
  EXPECT_EQ(reason("error not_docked")["reason"], "not_docked");
  EXPECT_EQ(reason("error not_docked")["t"], 1796900300);
  for (const char* why : {"busy", "stop", "back", "keep"}) {
    EXPECT_EQ(reason(std::string("error ") + why)["reason"], why);
  }
  EXPECT_EQ(reason("error schedule 1796900000")["reason"], "other");
  EXPECT_EQ(reason("error interrupted")["reason"], "other");
  EXPECT_EQ(reason("error")["reason"], "other");
}

TEST(OpenMower, LastBackInItsForms) {
  const auto back = [](const std::string& os) {
    return ReadUpdater(Body({{"os_switch", "on 1"}, {"os", os}})).status["last_back"];
  };
  EXPECT_EQ(back("back 1796900400 map"), (json{{"t", 1796900400}, {"map", "os"}}));
  EXPECT_EQ(back("back 1796900400 map lost")["map"], "os_lost");
  EXPECT_EQ(back("back 1796900400 old")["map"], "old");
  EXPECT_EQ(back("back 1796900400 old unsafe")["map"], "old_unsafe");
  EXPECT_EQ(back("back 1796900400 old other"), nullptr);
  EXPECT_EQ(back("back soon map"), nullptr);
  EXPECT_EQ(back("switched 1796900400 kept start"), nullptr);
}

TEST(OpenMower, BackAtRestDockedWithTheBladeStill) {
  EXPECT_FALSE(CheckBack(Offered(), AtRest()));
}

TEST(OpenMower, BackRefusedInOrder) {
  MowerView busy = AtRest();
  busy.state = "MOWING";
  busy.blade_may_turn = true;
  busy.dock_contact = false;
  busy.alarm = "taken";
  busy.hold_until = busy.now + 600;
  EXPECT_EQ(Reason(CheckBack(NoUpdater(), busy)), "UPDATER");
  EXPECT_EQ(Reason(CheckBack(ReadUpdater(Body({{"os_switch", "yes 1 keep import"}})), AtRest())), "UPDATER");
  EXPECT_EQ(Reason(CheckBack(ReadUpdater(Body({{"os_switch", "on 1"}, {"switch_os", "openmower stop"}})), busy)),
            "SWITCHING");
  EXPECT_EQ(Reason(CheckBack(Offered(), busy)), "HOLD");
  busy.hold_until = 0;
  EXPECT_EQ(Reason(CheckBack(Offered(), busy)), "ALARM");
  busy.alarm = "none";
  EXPECT_EQ(Reason(CheckBack(Offered(), busy)), "NOT_AT_REST");
  busy.state = "IDLE";
  EXPECT_EQ(Reason(CheckBack(Offered(), busy)), "BLADE_ON");
  busy.blade_may_turn = false;
  EXPECT_EQ(Reason(CheckBack(Offered(), busy)), "NOT_DOCKED");
}

TEST(OpenMower, BackRefusedWhatIsNotKnownOrNotQuiet) {
  const auto with = [](auto change) {
    MowerView mower = AtRest();
    change(mower);
    return Reason(CheckBack(Offered(), mower));
  };
  EXPECT_EQ(with([](MowerView& m) { m.state_age = -1; }), "NOT_AT_REST");
  EXPECT_EQ(with([](MowerView& m) { m.state_age = kMowerMaxAge + 0.1; }), "NOT_AT_REST");
  EXPECT_EQ(with([](MowerView& m) { m.sub_state = "CALIBRATING"; }), "NOT_AT_REST");
  EXPECT_EQ(with([](MowerView& m) { m.emergency = true; }), "NOT_AT_REST");
  EXPECT_EQ(with([](MowerView& m) { m.hw_age = -1; }), "BLADE_ON");
  EXPECT_EQ(with([](MowerView& m) { m.hw_age = kMowerMaxAge + 0.1; }), "BLADE_ON");
  EXPECT_EQ(with([](MowerView& m) { m.telemetry_ok = false; }), "BLADE_ON");
  EXPECT_EQ(with([](MowerView& m) { m.blade_may_turn = true; }), "BLADE_ON");
  EXPECT_EQ(with([](MowerView& m) { m.alarm = "moved"; }), "ALARM");
  EXPECT_EQ(with([](MowerView& m) { m.hold_until = m.now + 1; }), "HOLD");
  MowerView held = AtRest();
  held.hold_until = held.now + 60;
  EXPECT_EQ(CheckBack(Offered(), held)->until, held.hold_until);
  // A hold that ran out and an alarm not known yet refuse nothing.
  EXPECT_EQ(with([](MowerView& m) { m.hold_until = m.now - 1; }), "");
  EXPECT_EQ(with([](MowerView& m) { m.alarm = ""; }), "");
}

TEST(OpenMower, TheUpdatersAnswer) {
  EXPECT_FALSE(CheckBackAnswer(200, "ok\n"));
  EXPECT_EQ(Reason(CheckBackAnswer(200, "bad\n")), "UPDATER");
  EXPECT_EQ(Reason(CheckBackAnswer(403, "ok")), "UPDATER");
  EXPECT_EQ(Reason(CheckBackAnswer(0, "")), "UPDATER");
}
