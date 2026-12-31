#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_api/setup.h"
#include "mowbite_hold/lock.h"
#include "mowbite_setup/program.h"

using namespace mowbite_setup;

namespace {

const char* const kList = R"({
  "catalog": 1,
  "restart": "host",
  "steps": [
    {"id": "stop", "stage": "inputs", "check": "input", "params": {"role": "stop", "time": 5}},
    {"id": "lift", "stage": "inputs", "check": "input", "params": {"role": "lift"}},
    {"id": "bumper", "stage": "inputs", "check": "input", "params": {"role": "bumper"}},
    {"id": "silence", "stage": "wheels", "check": "silence", "confirm": ["raised", "hand_at_stop"],
     "params": {"rounds": 2, "emergency": ["HIGH_LEVEL"]}},
    {"id": "blade", "stage": "blade", "check": "blade", "params": {"node": "tron_mcu", "emergency": ["HIGH_LEVEL"]},
     "confirm": ["blade_removed", "hand_at_stop"]},
    {"id": "summary", "stage": "safety", "check": "summary", "params": {"node": "tron_mcu", "restart_time": 20},
     "confirm": ["seen_myself"]}
  ]})";

// Every safety step passed; silence stood within 0.25 and 0.31 s.
const char* const kPassed = R"({"schema": 1, "platform": "tron", "steps": {
  "stop": {"state": "ok"}, "lift": {"state": "ok"}, "bumper": {"state": "ok"}, "blade": {"state": "ok"},
  "silence": {"state": "ok", "values": [{"id": "round_1", "value": 0.25}, {"id": "round_2", "value": 0.31},
                                         {"id": "spread", "value": 0.06}]}}})";

constexpr double kWall = 1700000000.0;  // 2023-11-14 22:13:20 UTC
const char* const kToday = "2023-11-14";
const char* const kDateKey = "tron_mcu.safety_measurement_date";
const json kSeen = json::array({"seen_myself"});

// The program as the node runs it, with what a restart of the OS does: a new program from the record, the lock and
// the parameter file on disk, and a driver that takes its date and stand time from that file unless the file kept by
// hand sets them.
struct Bench {
  explicit Bench(const char* record = kPassed, std::set<std::string> hand = {}) : hand(std::move(hand)) {
    record_text = record;
    Boot();
  }

  void Boot() {
    program = std::make_unique<Program>(*ParseSteps(json::parse(list), nullptr), "tron");
    EXPECT_TRUE(program->Load(record_text, kWall + now, nullptr));
    program->LoadLock(lock_text, kWall + now);
    Layer layer;
    if (!layer_text.empty()) {
      EXPECT_TRUE(layer.Parse(layer_text, nullptr));
    }
    program->SetLayer(layer, hand);
    capabilities.firmware = firmware;
    if (!hand.count(kDateKey)) {
      const json date = layer.Get("tron_mcu", mowbite_api::kSafetyDate);
      capabilities.safety_measurement_date = date.is_string() && driver_takes ? date.get<std::string>() : "";
    }
    if (!hand.count("tron_mcu.failsafe_without_host")) {
      const json failsafe = layer.Get("tron_mcu", mowbite_api::kFailsafeWithoutHost);
      capabilities.failsafe_without_host_s = failsafe.is_number() && driver_takes ? failsafe.get<double>() : -1;
    }
    capabilities.silence_max_s = 1.0;
    program->OnCapabilities(capabilities);
    program->OnClock(clock_ok, clock_ok ? "" : "never_synced");
    World idle;
    idle.state = "IDLE";
    program->OnWorld(idle);
    hardware.telemetry_ok = true;
    Run(0.3);
  }

  void Run(double seconds) {
    for (double end = now + seconds - 1e-9; now < end;) {
      now += 0.1;
      program->OnHardware(hardware, now);
      program->Tick(now, kWall + now);
      if (const auto lock = program->TakeLock()) {
        if (lock_ok) lock_text = lock->empty() ? std::nullopt : lock;
        program->LockWritten(lock_ok);
        ++lock_writes;
      }
      if (program->TakeChanged()) record_text = program->Text();
      if (const auto layer = program->TakeLayer()) {
        if (layer_ok) layer_text = *layer;
        program->LayerWritten(layer_ok, now, kWall + now);
      }
      if (program->TakeRestart(now)) ++restarts;
    }
  }

  json Step(const std::string& id) {
    const json state = program->State(now, {});
    for (const auto& step : state["steps"]) {
      if (step["id"] == id) return step;
    }
    return nullptr;
  }
  json Safety() {
    return program->State(now, {})["safety"];
  }
  json Layered(const char* key) {
    Layer layer;
    if (!layer_text.empty()) layer.Parse(layer_text, nullptr);
    return layer.Get("tron_mcu", key);
  }
  std::string Start(json confirm = kSeen) {
    const auto refusal = program->Start({{"step", "summary"}, {"version", program->version()}, {"confirm", confirm}},
                                        now, kWall + now);
    return refusal ? refusal->reason : "";
  }
  std::vector<json> Events(const char* type = "SETUP") {
    std::vector<json> out;
    for (const Event& event : program->TakeEvents()) {
      json details = event.details;
      details["id"] = "x";
      details["t"] = kWall;
      details["type"] = event.type;
      const auto problems = mowbite_api::CheckEvent(event.type, mowbite_api::Json(details));
      EXPECT_TRUE(problems.empty()) << event.type << ": " << (problems.empty() ? "" : problems[0]);
      if (event.type == type) out.push_back(event.details);
    }
    return out;
  }
  std::vector<std::string> Blocked() {
    std::vector<std::string> reasons;
    const json step = Step("summary");
    for (const auto& entry : step["blocked"]) reasons.push_back(entry["reason"].get<std::string>());
    return reasons;
  }
  void Report(const std::string& version) {
    firmware = {{"chassis", version}};
    capabilities.firmware = firmware;
    program->OnCapabilities(capabilities);
    Run(0.2);
  }
  bool Resets() {
    if (!lock_text) return false;
    const auto record = mowbite_hold::ParseSafetyLock(*lock_text);
    for (const auto& cause : record->causes) {
      if (cause.reset) return true;
    }
    return false;
  }

  std::unique_ptr<Program> program;
  std::string list = kList;
  bool lock_ok = true;
  bool layer_ok = true;
  std::set<std::string> hand;
  std::string record_text;
  std::optional<std::string> lock_text;
  std::string layer_text;
  Capabilities capabilities;
  // What the board names after a restart of the OS.
  std::vector<std::pair<std::string, std::string>> firmware = {{"chassis", "0.6.36"}};
  Hardware hardware;
  bool clock_ok = true;
  bool driver_takes = true;
  double now = 0;
  int restarts = 0;
  int lock_writes = 0;
};

}  // namespace

TEST(Summary, TheStepListHasItAfterASilence) {
  std::string why;
  json list = json::parse(kList);
  ASSERT_TRUE(ParseSteps(list, &why)) << why;
  json early = list;
  early["steps"].erase(3);
  EXPECT_FALSE(ParseSteps(early, &why));
  EXPECT_NE(why.find("comes after a step silence"), std::string::npos) << why;
  json twice = list;
  twice["steps"].push_back(list["steps"][5]);
  twice["steps"][6]["id"] = "summary_2";
  EXPECT_FALSE(ParseSteps(twice, &why));
  json without = list;
  without.erase("restart");
  EXPECT_FALSE(ParseSteps(without, &why));
}

TEST(Summary, WritesTheDateRestartsAndOpensTheLock) {
  Bench bench;
  EXPECT_EQ(bench.Safety()["why"], "NO_SAFETY_MEASUREMENT");
  EXPECT_TRUE(bench.Blocked().empty());
  EXPECT_EQ(bench.Start(json::array()), "CONFIRM_MISSING");
  ASSERT_EQ(bench.Start(), "");
  json step = bench.Step("summary");
  EXPECT_EQ(step["state"], "running");
  EXPECT_EQ(step["restart"], true);
  EXPECT_EQ(bench.program->State(bench.now, {})["restart_pending"], true);
  bench.Run(0.2);
  EXPECT_EQ(bench.restarts, 1);
  EXPECT_EQ(bench.Layered(mowbite_api::kSafetyDate), kToday);
  EXPECT_EQ(bench.Layered(mowbite_api::kFailsafeWithoutHost), 0.31);
  // Until it passes, the date the program wrote does not open the lock.
  EXPECT_TRUE(bench.Resets());
  EXPECT_EQ(json::parse(bench.record_text)["steps"]["summary"]["applied"]["date"], kToday);
  bench.Events();

  bench.Boot();
  step = bench.Step("summary");
  EXPECT_EQ(step["state"], "ok");
  EXPECT_EQ(step["values"][0]["value"], kToday);
  EXPECT_EQ(step["values"][1]["value"], 0.31);
  EXPECT_FALSE(bench.Resets());
  EXPECT_FALSE(bench.lock_text);
  const auto events = bench.Events();
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events[0], (json{{"what", "safety_opened"}, {"date", kToday}}));
  const json safety = bench.Safety();
  EXPECT_EQ(safety["open"], true);
  EXPECT_EQ(safety["source"], "program");
  EXPECT_EQ(safety["firmware"], "chassis 0.6.36");
  EXPECT_EQ(safety["date"], kToday);
  EXPECT_FALSE(json::parse(bench.record_text)["steps"]["summary"].contains("applied"));
  EXPECT_EQ(bench.restarts, 1);
}

TEST(Summary, NamesWhatKeepsItFromStarting) {
  Bench bench(R"({"schema": 1, "platform": "tron", "steps": {"stop": {"state": "ok"}, "blade": {"state": "skipped"},
                  "silence": {"state": "ok", "values": [{"id": "round_1", "value": 0.2}]}}})");
  bench.program->OnClock(false, "never_synced");
  bench.hardware.emergency_reason = EmergencyBit("STOP");
  bench.Run(0.2);
  EXPECT_EQ(bench.Blocked(), (std::vector<std::string>{"SAFETY_STEPS", "CLOCK_UNSAFE", "EMERGENCY"}));
  const json blocked = bench.Step("summary")["blocked"];
  EXPECT_EQ(blocked.at(0).value("steps", json()), json::array({"lift", "bumper", "blade"}));
  EXPECT_EQ(blocked.at(0).value("skipped", json()), json::array({"blade"}));
  EXPECT_EQ(blocked.at(1).value("clock_reason", ""), "never_synced");
  EXPECT_EQ(bench.Start(), "SAFETY_STEPS");
  const auto refusal =
      bench.program->Start({{"step", "summary"}, {"version", bench.program->version()}, {"confirm", kSeen}}, bench.now,
                           kWall + bench.now);
  ASSERT_TRUE(refusal);
  EXPECT_EQ(refusal->data["steps"], json::array({"lift", "bumper", "blade"}));
  EXPECT_EQ(refusal->data["skipped"], json::array({"blade"}));
  EXPECT_EQ(bench.restarts, 0);
  EXPECT_TRUE(bench.layer_text.empty());
}

// A safety step that failed closes the lock; skipping it afterwards does not open it.
TEST(Summary, ASkippedStepKeepsTheLockClosed) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  ASSERT_EQ(bench.Safety()["open"], true);
  mowbite_hold::LockCause cause;
  cause.step = "blade";
  cause.reason = "NO_STOP";
  bench.lock_text = mowbite_hold::SafetyLockText({1, {cause}});
  bench.Boot();
  ASSERT_EQ(bench.Safety()["open"], false);
  const auto refusal = bench.program->Skip(
      {{"step", "blade"}, {"version", bench.program->version()}, {"reason", "later"}}, kWall + bench.now);
  ASSERT_FALSE(refusal);
  bench.Run(0.2);
  EXPECT_EQ(bench.Step("blade")["state"], "skipped");
  EXPECT_EQ(bench.Safety()["open"], false);
}

TEST(Summary, ADateKeptByHandCountsAndResetLeavesTheLock) {
  Bench bench(kPassed, {kDateKey, "tron_mcu.failsafe_without_host"});
  bench.capabilities.safety_measurement_date = "2026-11-08";
  bench.capabilities.failsafe_without_host_s = 0.3;
  bench.program->OnCapabilities(bench.capabilities);
  EXPECT_EQ(bench.Safety()["source"], "hand");
  EXPECT_EQ(bench.Safety()["open"], true);
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  // The date by hand stays in force: no reset for the time of the step.
  EXPECT_FALSE(bench.Resets());
  EXPECT_EQ(bench.restarts, 1);
  bench.Boot();
  EXPECT_EQ(bench.Step("summary")["state"], "ok");
  const json safety = bench.Safety();
  EXPECT_EQ(safety["open"], true);
  EXPECT_EQ(safety["source"], "hand");
  EXPECT_TRUE(safety["firmware"].is_null());
  bench.Events();

  // setup.reset takes what the program wrote out of the file, the lock by hand stays as it is.
  EXPECT_EQ(bench.Layered(mowbite_api::kSafetyDate), kToday);
  ASSERT_FALSE(bench.program->Reset({{"version", bench.program->version()}}, kWall + bench.now));
  bench.Run(0.2);
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  EXPECT_FALSE(bench.Resets());
  EXPECT_EQ(bench.Safety()["open"], true);
}

// What allows driving and mowing leaves the file at once, also while the record cannot be written.
TEST(Summary, AResetTakesTheSettingsOutWithoutTheRecord) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  ASSERT_FALSE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  ASSERT_FALSE(bench.program->Reset({{"version", bench.program->version()}}, kWall + bench.now));
  bench.program->SetWritable(false);
  const auto layer = bench.program->TakeLayer(false);
  ASSERT_TRUE(layer);
  EXPECT_EQ(layer->find(mowbite_api::kSafetyDate), std::string::npos) << *layer;
}

TEST(Summary, AnEmptyDateByHandIsNotApplied) {
  Bench bench(kPassed, {kDateKey});
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  const json step = bench.Step("summary");
  EXPECT_EQ(step["state"], "failed");
  EXPECT_EQ(step["result"]["reason"], "NOT_APPLIED");
  const auto events = bench.Events("SETUP_STEP");
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["key"], kDateKey);
  bench.Run(0.2);
  // The file gets back what it had.
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  EXPECT_EQ(bench.Safety()["open"], false);
  EXPECT_EQ(bench.Safety()["why"], "NO_SAFETY_MEASUREMENT");
}

TEST(Summary, ADriverThatDoesNotTakeItLeavesTheLockClosed) {
  Bench bench;
  bench.driver_takes = false;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  EXPECT_EQ(bench.Step("summary")["result"]["reason"], "NOT_APPLIED");
  bench.Run(0.2);
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  EXPECT_TRUE(bench.Resets());
  // Should the driver show the date later after all, the reset holds the lock.
  bench.driver_takes = true;
  bench.layer_text = "";
  bench.capabilities.safety_measurement_date = kToday;
  bench.program->OnCapabilities(bench.capabilities);
  EXPECT_EQ(bench.Safety()["open"], false);
  EXPECT_EQ(bench.Safety()["why"], "RESET");
}

TEST(Summary, StoppedOrWithoutRestartItGivesTheFileBack) {
  Bench bench;
  mowbite_hold::FirmwareHold hold;
  hold.closed = true;
  bench.program->SetFirmwareHold(hold);
  EXPECT_EQ(bench.Blocked(), std::vector<std::string>{"FIRMWARE_LOCKED"});
  EXPECT_EQ(bench.Start(), "FIRMWARE_LOCKED");
  bench.program->SetFirmwareHold({});
  // An emergency after the start holds the restart back.
  ASSERT_EQ(bench.Start(), "");
  bench.hardware.emergency_reason = EmergencyBit("STOP");
  bench.Run(0.5);
  EXPECT_EQ(bench.restarts, 0);
  EXPECT_EQ(bench.Blocked(), std::vector<std::string>{"EMERGENCY"});
  ASSERT_FALSE(bench.program->Abort(json{{"step", "summary"}}, bench.now, kWall + bench.now));
  bench.Run(0.2);
  EXPECT_EQ(bench.Step("summary")["state"], "open");
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  EXPECT_EQ(bench.Safety()["why"], "RESET");

  // The restart asked for does not come.
  bench.hardware.emergency_reason = 0;
  bench.Run(0.2);
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  EXPECT_EQ(bench.restarts, 1);
  EXPECT_EQ(bench.Blocked(), std::vector<std::string>{});
  bench.Run(20.5);
  EXPECT_EQ(bench.Step("summary")["result"]["reason"], "RESTART_FAILED");
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  EXPECT_TRUE(bench.Resets());
  // The restart that did not come blocks nothing: the step may start again.
  bench.Run(0.2);
  EXPECT_EQ(bench.Blocked(), std::vector<std::string>{});
  EXPECT_EQ(bench.Start(), "");
}

TEST(Summary, AFailedSafetyStepOpensItAgainAndResetClosesTheLock) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  ASSERT_EQ(bench.Step("summary")["state"], "ok");
  bench.Events();

  // stop fails: summary is open again, the lock closes for stop alone.
  ASSERT_FALSE(bench.program->Start({{"step", "stop"}, {"version", bench.program->version()}}, bench.now,
                                    kWall + bench.now));
  bench.Run(5.3);
  ASSERT_FALSE(bench.program->Answer(
      {{"step", "stop"}, {"version", bench.program->version()}, {"values", {{"pressed", "yes"}}}}, bench.now,
      kWall + bench.now));
  bench.Run(0.2);
  EXPECT_EQ(bench.Step("stop")["state"], "failed");
  EXPECT_EQ(bench.Step("summary")["state"], "open");
  EXPECT_EQ(bench.Safety()["why"], "CHECK_FAILED");
  EXPECT_EQ(bench.Blocked(), std::vector<std::string>{"SAFETY_STEPS"});
  bench.Events();

  // setup.reset: the program opened the lock, so it closes with a reset; the settings leave the file.
  ASSERT_FALSE(bench.program->Reset({{"version", bench.program->version()}}, kWall + bench.now));
  bench.Run(0.2);
  EXPECT_TRUE(bench.Resets());
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  EXPECT_TRUE(bench.Layered(mowbite_api::kFailsafeWithoutHost).is_null());
  const json safety = bench.Safety();
  EXPECT_EQ(safety["source"], "program");
  EXPECT_EQ(safety["open"], false);

  // Only the OS restarts: the driver still runs with the date the program wrote.
  const std::string date = bench.capabilities.safety_measurement_date;
  ASSERT_FALSE(date.empty());
  bench.Boot();
  bench.capabilities.safety_measurement_date = date;
  bench.program->OnCapabilities(bench.capabilities);
  bench.Run(0.2);
  EXPECT_EQ(bench.Safety()["source"], "program");
  EXPECT_EQ(bench.Safety()["open"], false);
}

// The driver runs with another table of the inputs than the parameter file has: no date before the restart.
TEST(Summary, WaitsForTheRestartOfAnotherTable) {
  Bench bench;
  Layer layer;
  ASSERT_TRUE(layer.Set("tron_mcu", mowbite_api::kInputsDelays, json::array({10, 1000})));
  bench.program->SetLayer(layer, {}, Layer());
  EXPECT_EQ(bench.Blocked(), std::vector<std::string>{"BUSY"});
  EXPECT_EQ(bench.Start(), "BUSY");
  bench.Run(0.3);
  EXPECT_EQ(bench.restarts, 1);
}

TEST(Summary, NoRestartBeforeTheLockIsWritten) {
  Bench bench;
  bench.lock_ok = false;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.5);
  // The reset is not on disk: a restart now would come up with the date and an open lock.
  EXPECT_EQ(bench.restarts, 0);
  bench.lock_ok = true;
  bench.Run(5.5);
  EXPECT_TRUE(bench.Resets());
  EXPECT_EQ(bench.restarts, 1);
}

TEST(Summary, ASafetyStepThatIsNotOkAfterTheRestartFailsIt) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  ASSERT_EQ(bench.restarts, 1);
  json record = json::parse(bench.record_text);
  record["steps"]["stop"]["state"] = "open";
  bench.record_text = record.dump();
  bench.Boot();
  EXPECT_EQ(bench.Step("summary")["state"], "failed");
  EXPECT_EQ(bench.Step("summary")["result"]["reason"], "NOT_APPLIED");
  EXPECT_EQ(bench.Safety()["open"], false);
}

TEST(Summary, AResetBeforeTheCapabilitiesClosesTheLockOfTheProgram) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  ASSERT_EQ(bench.Safety()["open"], true);
  // The next start: hw/capabilities has not come yet, the driver runs with the date of the program.
  bench.Boot();
  bench.capabilities.safety_measurement_date = "";
  bench.program->OnCapabilities(bench.capabilities);
  ASSERT_FALSE(bench.program->Reset({{"version", bench.program->version()}}, kWall + bench.now));
  bench.Run(0.2);
  EXPECT_TRUE(bench.Resets());
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  bench.capabilities.safety_measurement_date = kToday;
  bench.program->OnCapabilities(bench.capabilities);
  EXPECT_EQ(bench.Safety()["open"], false);
  EXPECT_EQ(bench.Safety()["source"], "program");
}

TEST(Summary, AResetWhoseFileIsNotWrittenIsTriedAgain) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  ASSERT_EQ(bench.Layered(mowbite_api::kSafetyDate), kToday);
  bench.layer_ok = false;
  ASSERT_FALSE(bench.program->Reset({{"version", bench.program->version()}}, kWall + bench.now));
  bench.Run(0.2);
  EXPECT_EQ(bench.Layered(mowbite_api::kSafetyDate), kToday);
  EXPECT_EQ(bench.Blocked().at(0), "STORAGE_NOT_WRITABLE");
  bench.layer_ok = true;
  bench.Run(5.5);
  EXPECT_TRUE(bench.Layered(mowbite_api::kSafetyDate).is_null());
  EXPECT_TRUE(bench.Layered(mowbite_api::kFailsafeWithoutHost).is_null());
  for (const auto& reason : bench.Blocked()) EXPECT_NE(reason, "STORAGE_NOT_WRITABLE");
}

TEST(Summary, TheDimensionsComeFirst) {
  json list = json::parse(kList);
  auto& steps = list["steps"];
  const auto wheels = std::find_if(steps.begin(), steps.end(), [](const json& step) { return step["stage"] == "wheels"; });
  const json dimensions = {
      {"id", "dimensions"}, {"stage", "dimensions"}, {"check", "geometry"}, {"params", {{"keys", {"track"}}}}};
  steps.insert(wheels, dimensions);
  Bench bench;
  bench.list = list.dump();
  bench.Boot();
  EXPECT_EQ(bench.Blocked(), std::vector<std::string>{"LOCKED"});
  EXPECT_EQ(bench.Step("summary")["blocked"][0]["needs"], json::array({"dimensions"}));
  EXPECT_EQ(bench.Start(), "LOCKED");
  World confirmed;
  confirmed.state = "IDLE";
  confirmed.confirmed = {"track"};
  bench.program->OnWorld(confirmed);
  bench.Run(0.2);
  ASSERT_EQ(bench.Step("dimensions")["state"], "ok");
  EXPECT_TRUE(bench.Blocked().empty());
  EXPECT_EQ(bench.Start(), "");
}

// The blade disc stands ahead of the safety steps, in another stage than the dimensions.
TEST(Summary, AStepOfGeometryCountsInEveryStage) {
  json list = json::parse(kList);
  const json disc = {
      {"id", "disc"}, {"stage", "device"}, {"check", "geometry"}, {"params", {{"keys", {"mower_width"}}}}};
  list["steps"].insert(list["steps"].begin(), disc);
  Bench bench;
  bench.list = list.dump();
  bench.Boot();
  EXPECT_EQ(bench.Step("summary")["blocked"][0]["needs"], json::array({"disc"}));
  EXPECT_EQ(bench.Start(), "LOCKED");
}

TEST(Summary, ASilenceWithoutStandTimeNamesTheOwnerStepsOnly) {
  json list = json::parse(kList);
  list["catalog"] = 3;
  list["restart"] = "self";
  const json firmware = json::parse(R"([
    {"id": "fw_link", "stage": "firmware", "firmware": true, "check": "link",
     "params": {"time": 10, "fast": ["sensor_info", "speed"], "fast_min": 80, "fast_max": 120, "medium": ["motors"],
                "medium_min": 2, "slow": ["version", "battery", "bms"], "slow_min": 1},
     "confirm": ["raised", "blade_removed", "hand_at_stop"]},
    {"id": "fw_stop", "stage": "firmware", "firmware": true, "check": "input", "params": {"role": "stop"}},
    {"id": "fw_lift", "stage": "firmware", "firmware": true, "check": "input", "params": {"role": "lift"}},
    {"id": "fw_bumper", "stage": "firmware", "firmware": true, "check": "input", "params": {"role": "bumper"}},
    {"id": "fw_setpoint", "stage": "firmware", "firmware": true, "check": "silence",
     "params": {"rounds": 2, "stop_max": 4.0, "emergency": ["HIGH_LEVEL"], "last_setpoint": "yes"},
     "confirm": ["raised", "hand_at_stop"]},
    {"id": "fw_release", "stage": "firmware", "firmware": true, "check": "firmware",
     "params": {"node": "tron_mcu", "boards": ["cutter", "chassis"], "restart_time": 30}}])");
  list["steps"].insert(list["steps"].begin(), firmware.begin(), firmware.end());
  std::string why;
  ASSERT_TRUE(ParseSteps(list, &why)) << why;
  Bench bench(R"({"schema": 1, "platform": "tron", "steps": {
    "stop": {"state": "ok"}, "lift": {"state": "ok"}, "bumper": {"state": "ok"}, "blade": {"state": "ok"},
    "silence": {"state": "ok", "values": [{"id": "spread", "value": 0.06}]}}})");
  bench.list = list.dump();
  bench.Boot();
  const json blocked = bench.Step("summary")["blocked"];
  ASSERT_FALSE(blocked.empty());
  EXPECT_EQ(blocked[0]["reason"], "SAFETY_STEPS") << blocked.dump();
  EXPECT_EQ(blocked[0]["steps"], json::array({"silence"})) << blocked.dump();
}

TEST(Summary, WaitsForTheFirmwareOfEveryBoard) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.firmware = {{"chassis", ""}};
  bench.Boot();
  bench.Run(5.0);
  EXPECT_EQ(bench.Step("summary")["state"], "running");
  EXPECT_EQ(bench.Safety()["open"], false);
  bench.Report("0.6.36");
  json step = bench.Step("summary");
  EXPECT_EQ(step["state"], "ok");
  EXPECT_EQ(step["result"]["firmware"], "chassis 0.6.36");
  EXPECT_EQ(bench.Safety()["firmware"], "chassis 0.6.36");
  EXPECT_EQ(bench.Safety()["open"], true);

  // A board that never names it: the summary fails and the lock stays closed.
  Bench silent;
  ASSERT_EQ(silent.Start(), "");
  silent.Run(0.2);
  silent.firmware = {{"chassis", ""}};
  silent.Boot();
  silent.Run(20.5);
  step = silent.Step("summary");
  EXPECT_EQ(step["state"], "failed");
  EXPECT_EQ(step["result"]["reason"], "NO_DATA");
  EXPECT_EQ(silent.Safety()["open"], false);
}

TEST(Summary, OtherFirmwareLaterIsANoteAndClosesNothing) {
  Bench bench;
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  ASSERT_EQ(bench.Step("summary")["state"], "ok");
  EXPECT_EQ(bench.Safety()["other_firmware"], json::array());
  EXPECT_TRUE(bench.Events("SETUP_NOTE").empty());

  bench.Report("0.7.0");
  json safety = bench.Safety();
  EXPECT_EQ(safety["other_firmware"], json::array({"summary"}));
  EXPECT_EQ(safety["firmware"], "chassis 0.6.36");
  EXPECT_EQ(safety["open"], true);
  EXPECT_FALSE(bench.lock_text);
  EXPECT_EQ(bench.Step("summary")["state"], "ok");
  auto notes = bench.Events("SETUP_NOTE");
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0]["reason"], "OTHER_FIRMWARE");
  EXPECT_EQ(notes[0]["severity"], "warning");
  EXPECT_EQ(notes[0]["resume"], "auto");
  EXPECT_EQ(notes[0]["firmware"], "chassis 0.7.0");
  EXPECT_EQ(notes[0]["measured"], "chassis 0.6.36");
  EXPECT_EQ(notes[0]["steps"], json::array({"summary"}));

  // Once for a firmware: not with time, not after a restart of the OS, not while the driver names none yet.
  bench.Run(5.0);
  bench.Boot();
  EXPECT_EQ(bench.Safety()["other_firmware"], json::array({"summary"}));
  bench.Report("");
  EXPECT_EQ(bench.Safety()["other_firmware"], json::array());
  bench.Report("0.7.0");
  EXPECT_TRUE(bench.Events("SETUP_NOTE").empty());
  EXPECT_EQ(bench.Safety()["open"], true);

  // Another one is told again, the measured one ends the note.
  bench.Report("0.7.1");
  notes = bench.Events("SETUP_NOTE");
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0]["firmware"], "chassis 0.7.1");
  bench.Report("0.6.36");
  EXPECT_EQ(bench.Safety()["other_firmware"], json::array());
  bench.Report("0.7.1");
  EXPECT_EQ(bench.Events("SETUP_NOTE").size(), 1u);
  EXPECT_EQ(bench.Safety()["open"], true);
}

TEST(Summary, ASafetyStepOfOtherFirmwareIsNamedInTheNote) {
  // blade passed with 0.6.30, stop before the board had told: only blade counts.
  json record = json::parse(kPassed);
  record["steps"]["blade"]["result"] = {{"ok", true}, {"firmware", "chassis 0.6.30"}};
  record["steps"]["stop"]["result"] = {{"ok", true}, {"firmware", "chassis "}};
  const std::string text = record.dump();
  Bench bench(text.c_str());
  EXPECT_EQ(bench.Safety()["other_firmware"], json::array());
  ASSERT_EQ(bench.Start(), "");
  bench.Run(0.2);
  bench.Boot();
  ASSERT_EQ(bench.Step("summary")["state"], "ok");
  EXPECT_EQ(bench.Safety()["other_firmware"], json::array({"blade"}));
  EXPECT_EQ(bench.Safety()["open"], true);
  const auto notes = bench.Events("SETUP_NOTE");
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0]["steps"], json::array({"blade"}));
  EXPECT_EQ(notes[0]["measured"], "chassis 0.6.36");
}

TEST(Summary, NoNoteWhereTheDriverJudgesTheFirmwareOrTheDateIsByHand) {
  Bench listed;
  ASSERT_EQ(listed.Start(), "");
  listed.Run(0.2);
  listed.Boot();
  ASSERT_EQ(listed.Step("summary")["state"], "ok");
  listed.capabilities.firmware_source = "listed";
  listed.Report("0.7.0");
  EXPECT_EQ(listed.Safety()["other_firmware"], json::array());
  EXPECT_TRUE(listed.Events("SETUP_NOTE").empty());

  Bench hand(kPassed, {kDateKey});
  hand.capabilities.safety_measurement_date = "2023-01-02";
  hand.program->OnCapabilities(hand.capabilities);
  ASSERT_EQ(hand.Start(), "");
  hand.Run(0.2);
  hand.Boot();
  ASSERT_EQ(hand.Step("summary")["state"], "ok");
  ASSERT_EQ(hand.Safety()["source"], "hand");
  hand.Report("0.7.0");
  EXPECT_EQ(hand.Safety()["other_firmware"], json::array());
  EXPECT_TRUE(hand.Events("SETUP_NOTE").empty());
}
