#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <set>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/bridge_core.h"
#include "mowbite_bridge/event_builder.h"

using namespace mowbite_bridge;

namespace {

std::vector<std::string> Topics(const Outbox& out) {
  std::vector<std::string> topics;
  for (const auto& m : out.mqtt) topics.push_back(m.topic);
  return topics;
}

const MqttMessage* Find(const Outbox& out, const std::string& topic) {
  for (const auto& m : out.mqtt) {
    if (m.topic == topic) return &m;
  }
  return nullptr;
}

// The one answer on rpc/request.
Json Ask(BridgeCore& core, const std::string& request) {
  core.Take();
  core.OnMqtt("rpc/request", request, false);
  const Outbox out = core.Take();
  EXPECT_EQ(out.mqtt.size(), 1u) << request;
  if (out.mqtt.size() != 1) return nullptr;
  EXPECT_EQ(out.mqtt[0].topic, "rpc/response");
  EXPECT_FALSE(out.mqtt[0].retain);
  EXPECT_EQ(out.mqtt[0].qos, 0);
  return Json::parse(out.mqtt[0].payload);
}

Json Call(BridgeCore& core, const std::string& method, const Json& params = nullptr, const std::string& id = "1") {
  Json request = {{"jsonrpc", "2.0"}, {"method", method}, {"id", id}};
  if (!params.is_null()) request["params"] = params;
  return Ask(core, request.dump());
}

class Core : public ::testing::Test {
 protected:
  Core() : core_(BridgeConfig{"1.2.3", "{}"}) {
    core_.Connected();
    core_.Take();
  }
  BridgeCore core_;
};

}  // namespace

// B1
TEST(BridgeCoreConnection, LogsConnectAndLossOnce) {
  BridgeCore core({});
  core.ConnectionLost();
  EXPECT_TRUE(core.Take().logs.empty());
  core.Connected();
  core.ConnectionLost();
  core.ConnectionLost();
  const Outbox out = core.Take();
  ASSERT_EQ(out.logs.size(), 2u);
  EXPECT_EQ(out.logs[0].level, kLogInfo);
  EXPECT_EQ(out.logs[0].text, "MQTT connected");
  EXPECT_EQ(out.logs[1].level, kLogWarn);
  EXPECT_EQ(out.logs[1].text, "MQTT connection lost");
  EXPECT_FALSE(core.connected());
}

TEST(BridgeCoreConnection, NothingIsSentWithoutConnectionAndTheRestGoesOn) {
  BridgeCore core({});
  RobotStateView state;
  core.OnRobotState(state);
  core.OnSensorValue("v", 1.0, 1.0);
  core.OnPublish("events/json", R"({"type":"X"})", false);
  core.OnMqtt("action", "mowing.pause", false);
  const Outbox out = core.Take();
  EXPECT_TRUE(out.mqtt.empty());
  EXPECT_EQ(out.actions.size(), 1u);
}

// B2, B3, B16
TEST(BridgeCoreConnection, AfterEachConnectTheRetainedTextsInTheirOrder) {
  BridgeCore core({"", R"({"/a/b":1})"});
  // The status of the login before any request.
  EXPECT_EQ(BridgeCore::CommandTopics(),
            (std::vector<std::string>{"mowbite/auth/status", "action", "teleop", "rpc/request", "mowbite/host/status",
                                      "mowbite/stop", "mowbite/host/confirmed", "mowbite/host/event",
                                      "mowbite/host/route", "mowbite/host/cellular", "rpc/app/+/request",
                                      "rpc/remote/+/request"}));
  core.Connected();
  Outbox out = core.Take();
  // Without sensors and map: none of them.
  EXPECT_EQ(Topics(out), (std::vector<std::string>{"capabilities/json", "version/json", "params/json", "actions/json",
                                                   "mowbite/bridge/status"}));
  for (const auto& m : out.mqtt) {
    EXPECT_TRUE(m.retain);
    EXPECT_EQ(m.qos, 1);
  }
  EXPECT_EQ(Find(out, "version/json")->payload, R"({"version":"UNKNOWN VERSION"})");
  EXPECT_EQ(Find(out, "params/json")->payload, R"({"/a/b":1,"/ll/board":"MowBite"})");
  EXPECT_EQ(Find(out, "actions/json")->payload, "[]");

  core.OnPublish("map_overlay/json", R"({"o":1})", true);
  core.OnMap(R"({"areas":[]})");
  SensorDescription sensor;
  sensor.id = "v";
  core.OnSensor(sensor);
  core.OnPublish("other/json", "x", true);
  core.ConnectionLost();
  core.Take();
  core.Connected();
  out = core.Take();
  // E3 (i): what nodes sent retained comes again too.
  EXPECT_EQ(Topics(out), (std::vector<std::string>{"capabilities/json", "version/json", "params/json",
                                                   "sensor_infos/json", "actions/json", "map/json",
                                                   "mowbite/bridge/status", "map_overlay/json", "other/json"}));
  EXPECT_EQ(Find(out, "mowbite/bridge/status")->payload, R"({"online":true})");
  EXPECT_EQ(Find(out, "map_overlay/json")->payload, R"({"o":1})");
  EXPECT_EQ(Find(out, "map/json")->payload, R"({"areas":[]})");
}

TEST(BridgeCoreConnection, AnEmptyRetainedTextClearsAndIsNotSentAgain) {
  BridgeCore core({});
  core.Connected();
  core.OnPublish("map_overlay/json", "x", true);
  core.OnPublish("map_overlay/json", "", true);
  const Outbox live = core.Take();
  ASSERT_TRUE(Find(live, "map_overlay/json"));
  EXPECT_EQ(live.mqtt.back().payload, "");
  EXPECT_TRUE(live.mqtt.back().retain);
  core.ConnectionLost();
  core.Connected();
  EXPECT_FALSE(Find(core.Take(), "map_overlay/json"));
}

TEST(BridgeCoreConnection, AnEmptyRetainedTextBeforeTheConnectClearsAtTheConnect) {
  BridgeCore core({});
  core.OnPublish("mowbite/schedule/ready", "", true);
  core.OnPublish("map_overlay/json", "x", true);
  core.OnPublish("map_overlay/json", "", true);
  core.OnPublish("other/json", "", true);
  core.OnPublish("other/json", "y", true);
  core.Connected();
  const Outbox out = core.Take();
  ASSERT_TRUE(Find(out, "mowbite/schedule/ready"));
  EXPECT_EQ(Find(out, "mowbite/schedule/ready")->payload, "");
  EXPECT_TRUE(Find(out, "mowbite/schedule/ready")->retain);
  ASSERT_TRUE(Find(out, "map_overlay/json"));
  EXPECT_EQ(Find(out, "map_overlay/json")->payload, "");
  ASSERT_TRUE(Find(out, "other/json"));
  EXPECT_EQ(Find(out, "other/json")->payload, "y");
  core.ConnectionLost();
  core.Connected();
  const Outbox again = core.Take();
  EXPECT_FALSE(Find(again, "mowbite/schedule/ready"));
  EXPECT_FALSE(Find(again, "map_overlay/json"));
}

// B18 (start and end), E3 (ii)
TEST(BridgeCoreConnection, BootedIntoTheSinkAtOnceAndLiveOnceAfterTheFirstConnect) {
  BridgeCore core({});
  std::vector<Json> sunk;
  core.SetEventSink([&](const Json& e) { sunk.push_back(e); });
  core.Start(100.0);
  ASSERT_EQ(sunk.size(), 1u);
  EXPECT_EQ(sunk[0]["type"], "BOOTED");
  EXPECT_DOUBLE_EQ(sunk[0]["t"].get<double>(), 100.0);
  EXPECT_TRUE(core.Take().mqtt.empty());
  core.Connected();
  Outbox out = core.Take();
  ASSERT_FALSE(out.mqtt.empty());
  EXPECT_EQ(out.mqtt.back().topic, "events/json");
  EXPECT_FALSE(out.mqtt.back().retain);
  EXPECT_EQ(Json::parse(out.mqtt.back().payload), sunk[0]);
  core.ConnectionLost();
  core.Connected();
  EXPECT_FALSE(Find(core.Take(), "events/json"));

  core.Stop(200.0);
  out = core.Take();
  ASSERT_TRUE(Find(out, "events/json"));
  const Json shutdown = Json::parse(Find(out, "events/json")->payload);
  EXPECT_EQ(shutdown["type"], "SHUTDOWN");
  ASSERT_EQ(sunk.size(), 2u);
  EXPECT_EQ(sunk[1], shutdown);
  // Both as the catalog of the interface has them.
  for (const auto& event : sunk) {
    EXPECT_TRUE(mowbite_api::CheckEvent(event["type"].get<std::string>(), event).empty()) << event.dump();
  }
}

// B4
TEST_F(Core, CommandsTheBrokerKeptAreDropped) {
  for (const char* topic : {"action", "teleop", "rpc/request", "mowbite/stop"}) {
    core_.OnMqtt(topic, R"({"jsonrpc":"2.0","method":"rpc.ping","id":"1"})", true);
  }
  core_.OnMqtt("map/json", "{}", false);
  core_.OnMqtt("teleop/x", "{}", false);
  const Outbox out = core_.Take();
  EXPECT_TRUE(out.mqtt.empty());
  EXPECT_TRUE(out.actions.empty());
  EXPECT_TRUE(out.teleop.empty());
  EXPECT_TRUE(out.stops.empty());
}

// B5, B6
TEST_F(Core, ActionTextAndTeleopGoToTheNodes) {
  // An id of OpenMower goes on as the own one, an own one as it is, a press without a command in a group of
  // OpenMower as sent; what no node takes is dropped.
  core_.OnMqtt("action", "mower_logic:mowing/pause", false);
  core_.OnMqtt("action", "recording.save:nav", false);
  core_.OnMqtt("action", "mower_logic:idle/bad \xe4", false);
  core_.OnMqtt("action", "mower_logic/o19b_probe_unknown", false);
  core_.OnMqtt("action", "recording.save", false);
  const auto bson = Json::to_bson(Json{{"vx", 0.12}, {"vz", -0.05}});
  core_.OnMqtt("teleop", std::string(bson.begin(), bson.end()), false);
  core_.OnMqtt("teleop", "garbage", false);
  const Outbox out = core_.Take();
  EXPECT_EQ(out.actions, (std::vector<std::string>{"mowing.pause", "recording.save:nav",
                                                   "mower_logic:idle/bad \xef\xbf\xbd"}));
  ASSERT_EQ(out.teleop.size(), 1u);
  EXPECT_DOUBLE_EQ(out.teleop[0].vx, 0.12);
  EXPECT_DOUBLE_EQ(out.teleop[0].vz, -0.05);
  EXPECT_TRUE(out.mqtt.empty());
}

TEST_F(Core, ActionWithANulByteIsDropped) {
  core_.OnMqtt("action", std::string("mowing.pause\0b", 14), false);
  core_.OnMqtt("action", "mowing.pause", false);
  const Outbox out = core_.Take();
  EXPECT_EQ(out.actions, (std::vector<std::string>{"mowing.pause"}));
  ASSERT_EQ(out.logs.size(), 1u);
  EXPECT_EQ(out.logs[0].level, kLogWarn);
  EXPECT_EQ(out.logs[0].text, "Bridge: 1 action(s) with a NUL byte dropped");
  // More within the minute: no line each.
  for (int i = 0; i < 100; ++i) core_.OnMqtt("action", std::string("x\0", 2), false);
  EXPECT_TRUE(core_.Take().logs.empty());
}

// B7
TEST_F(Core, RequestErrorsAreAnsweredAndMetaNever) {
  EXPECT_EQ(Ask(core_, "{broken")["error"]["code"], kParseError);
  EXPECT_EQ(Ask(core_, R"({"jsonrpc":"2.0","method":"rpc.ping","id":5})")["id"], 5);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"meta.version","id":"u2"})", false);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"ext.anything","id":"u3"})", false);
  EXPECT_TRUE(core_.Take().mqtt.empty());
}

// An open app calls rpc.ping; what only reads tells nobody, as Home Assistant does.
TEST_F(Core, OnlyAPingTellsThatAnAppIsOpen) {
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":"1"})", false);
  EXPECT_TRUE(core_.Take().app_seen);
  EXPECT_FALSE(core_.Take().app_seen);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"system.info","id":"1"})", false);
  EXPECT_FALSE(core_.Take().app_seen);
}

// B8
TEST_F(Core, LocalMethods) {
  EXPECT_EQ(Call(core_, "rpc.ping").dump(), R"({"jsonrpc":"2.0","result":"pong","id":"1"})");
  // E3 (iv): without an id the answer carries null.
  EXPECT_EQ(Ask(core_, R"({"jsonrpc":"2.0","method":"rpc.ping"})").dump(),
            R"({"jsonrpc":"2.0","result":"pong","id":null})");
  const Json info = Call(core_, "system.info", Json{{"x", 1}})["result"];
  EXPECT_EQ(info.dump(), R"({"name":"mowbite-os","version":"1.2.3","platform":"","board":null,"schema":)" +
                             std::to_string(DataSchema()) + R"(,"api":)" + std::to_string(mowbite_api::kApi) +
                             R"(,"api_break":)" + std::to_string(mowbite_api::kApiBreak) +
                             R"(,"mqtt":5,"map_frame":"utm","map_frame_open":0,"standby":false,)"
                             R"("stop_release":null,"blade_height":null,)"
                             R"("update_path":null,)"
                             R"("names":"openmower","data_rollback":null,"setting_notices":[],)"
                             R"("setup_wifi_gesture":null})");
  core_.OnPlatform("airseekers_tron", StopRelease(2.0, 3.0, 10.0), BladeHeight(true, 30, 90, 60));
  const Json tron = Call(core_, "system.info")["result"];
  EXPECT_EQ(tron["platform"], "airseekers_tron");
  EXPECT_EQ(tron["stop_release"].dump(), R"({"free_s":2.0,"hold_s":3.0,"max_hold_s":10.0})");
  EXPECT_EQ(tron["blade_height"].dump(), R"({"min_mm":30,"max_mm":90,"default_mm":60})");
  EXPECT_TRUE(tron["board"].is_null());
  core_.OnPlatform("yardforce_nx60i", Json(), Json(), Board("xcore", "YardForce"));
  EXPECT_EQ(Call(core_, "system.info")["result"]["board"].dump(), R"({"type":"xcore","variant":"YardForce"})");
  core_.OnPlatform("airseekers_tron", Json(), Json(), Json(), true);
  EXPECT_EQ(Call(core_, "system.info")["result"]["standby"], true);
  core_.OnPlatform("airseekers_tron", StopRelease(0.0, 0.0, 0.0));
  EXPECT_TRUE(Call(core_, "system.info")["result"]["stop_release"].is_null());
  EXPECT_TRUE(Call(core_, "system.info")["result"]["blade_height"].is_null());
  const std::string notices =
      R"([{"setting":"obstacle_mode","value":3,"before":0,"reason":"OBSTACLE_MODE_AVOID","t":null}])";
  core_.OnSettingNotices(notices);
  EXPECT_EQ(Call(core_, "system.info")["result"]["setting_notices"].dump(), notices);
  core_.OnSettingNotices("[]");
  EXPECT_EQ(Call(core_, "system.info")["result"]["setting_notices"].dump(), "[]");
  EXPECT_EQ(Call(core_, "rpc.methods", Json::array())["result"],
            Json({"logs.recent", "rpc.app_methods", "rpc.methods", "rpc.ping", "sensors.list", "system.api",
                  "system.info"}));
  // The schema of the interface with its version, the same as system.info.api.
  const Json api = Call(core_, "system.api", Json::object())["result"];
  EXPECT_EQ(api["api"], mowbite_api::kApi);
  EXPECT_EQ(api["json_schema"], mowbite_api::Schema());
  EXPECT_EQ(api["json_schema"]["x-api"], mowbite_api::kApi);
  EXPECT_EQ(api["api_break"], mowbite_api::kApiBreak);
  EXPECT_EQ(api["json_schema"]["x-api-break"], mowbite_api::kApiBreak);
  // Written once, not for every request.
  const auto started = std::chrono::steady_clock::now();
  for (int i = 0; i < 200; ++i) {
    core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"system.api","id":"a"})", false);
    ASSERT_EQ(core_.Take().mqtt.size(), 1u);
  }
  EXPECT_LT(std::chrono::steady_clock::now() - started, std::chrono::seconds(1));
}

TEST_F(Core, AddedLocalMethodsAndTheirErrors) {
  core_.AddLocalMethod("events.history.list", [](const Json&) { return Json::array({"20261102"}); });
  core_.AddLocalMethod("x.params", [](const Json&) -> Json { throw std::invalid_argument("date must be a text"); });
  core_.AddLocalMethod("x.fail", [](const Json&) -> Json { throw RpcFailure(kInvalidRequest, "busy"); });
  core_.AddLocalMethod("x.broken", [](const Json&) -> Json { throw std::runtime_error("disk full"); });
  EXPECT_EQ(Call(core_, "events.history.list")["result"], Json::array({"20261102"}));
  EXPECT_EQ(Call(core_, "x.params")["error"].dump(), R"({"code":-32602,"message":"date must be a text"})");
  EXPECT_EQ(Call(core_, "x.fail")["error"].dump(), R"({"code":-32600,"message":"busy"})");
  EXPECT_EQ(Call(core_, "x.broken")["error"]["code"], kInternalError);
  // An answer too large for the broker goes out as an error the client gets.
  core_.AddLocalMethod("x.large", [](const Json&) { return Json(std::string(kMaxReplyBytes, 'x')); });
  const Json large = Call(core_, "x.large");
  EXPECT_EQ(large["error"]["code"], kInternalError);
  EXPECT_NE(large["error"]["message"].get<std::string>().find("bytes, at most"), std::string::npos);
  const Json methods = Call(core_, "rpc.methods")["result"];
  EXPECT_NE(std::find(methods.begin(), methods.end(), "events.history.list"), methods.end());
}

// B9
TEST_F(Core, MethodsOfTheNodesAreForwardedAsTheyCame) {
  core_.OnRpcMethods("mowbite_logic", {"params.set", "docking.start"});
  core_.OnRpcMethods("mowbite_planner", {"planner.plan"});
  Outbox out = core_.Take();
  ASSERT_EQ(out.logs.size(), 2u);
  EXPECT_EQ(out.logs[0].text, "mowbite_logic registered 2 methods");
  EXPECT_EQ(Call(core_, "rpc.methods")["result"],
            Json({"docking.start", "logs.recent", "params.set", "planner.plan", "rpc.app_methods", "rpc.methods",
                  "rpc.ping", "sensors.list", "system.api", "system.info"}));

  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"params.set","params":{"b":1,"a":[2]},"id":"7"})", false);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"docking.start"})", false);
  out = core_.Take();
  EXPECT_TRUE(out.mqtt.empty());
  ASSERT_EQ(out.requests.size(), 2u);
  EXPECT_EQ(out.requests[0].method, "params.set");
  EXPECT_EQ(out.requests[0].params, R"({"b":1,"a":[2]})");
  // The node gets an id of the bridge, never one of an internal call; without an id it gets none.
  EXPECT_NE(out.requests[0].id, "7");
  EXPECT_FALSE(out.requests[0].id.empty());
  EXPECT_NE(out.requests[0].id.rfind(kInternalCall, 0), 0u);
  EXPECT_EQ(out.requests[1].params, "");
  EXPECT_EQ(out.requests[1].id, "");
  // A call without arguments as the app sends it, and a list with one.
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"docking.start","params":[],"id":"8"})", false);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"docking.start","params":[1],"id":"9"})", false);
  out = core_.Take();
  ASSERT_EQ(out.requests.size(), 2u);
  EXPECT_EQ(out.requests[0].params, "");
  EXPECT_EQ(out.requests[1].params, "[1]");

  // An id longer than kMaxIdBytes as JSON is refused; the node never sees the request.
  const std::string long_id(kMaxIdBytes, 'i');
  core_.OnMqtt("rpc/request", Json{{"jsonrpc", "2.0"}, {"method", "params.set"}, {"id", long_id}}.dump(), false);
  out = core_.Take();
  EXPECT_TRUE(out.requests.empty());
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["error"]["code"], kInvalidRequest);
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["id"], long_id);

  // An empty list removes the node's methods.
  core_.OnRpcMethods("mowbite_planner", {});
  EXPECT_EQ(Call(core_, "planner.plan", nullptr, "u1").dump(),
            R"({"jsonrpc":"2.0","error":{"code":-32601,"message":"Method \"planner.plan\" not found"},"id":"u1"})");
}

// Master 10.11. (3.5 Punkt 3 (d)): one answer per request; the methods of an online host are its own.
TEST_F(Core, MethodsOfTheHostAreNeverAnsweredWhileItIsOnline) {
  const std::string online =
      R"({"schema":1,"online":true,"t":1,"methods":["update.status","host.restart_os","emergency.reset",7]})";
  core_.OnMqtt("mowbite/host/status", online, true);
  const Json methods = Call(core_, "rpc.methods")["result"];
  EXPECT_NE(std::find(methods.begin(), methods.end(), "update.status"), methods.end());
  EXPECT_NE(std::find(methods.begin(), methods.end(), "host.restart_os"), methods.end());
  // Only update.* and host.* of the host count; emergency.reset stays a method of the logic.
  EXPECT_EQ(std::find(methods.begin(), methods.end(), "emergency.reset"), methods.end());

  core_.Take();
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"update.status","id":"a"})", false);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"host.restart_os","id":"b"})", false,
               {std::string("rpc/response/app1"), std::string("c")});
  Outbox out = core_.Take();
  EXPECT_TRUE(out.mqtt.empty());
  EXPECT_TRUE(out.requests.empty());

  // Not one of the host: -32601 as before.
  EXPECT_EQ(Call(core_, "update.unknown", nullptr, "u")["error"]["code"], kMethodNotFound);
  EXPECT_EQ(Call(core_, "emergency.reset", nullptr, "u")["error"]["code"], kMethodNotFound);

  // Offline (its last will) or broken: the bridge answers update.* again with -32601.
  for (const char* gone :
       {R"({"schema":1,"online":false})", R"({"online":"true","methods":["update.status"]})", "{", ""}) {
    core_.OnMqtt("mowbite/host/status", online, false);
    core_.OnMqtt("mowbite/host/status", gone, false);
    EXPECT_EQ(Call(core_, "update.status", nullptr, "u")["error"]["code"], kMethodNotFound) << gone;
  }
}

TEST_F(Core, SystemInfoCountsThePartsOfTheMapThatWait) {
  core_.OnMap(R"({"frame":"utm","areas":[{"id":"a","frame_open":{"hint":null}}],"docking_stations":[]})");
  EXPECT_EQ(Call(core_, "system.info")["result"]["map_frame_open"], 1);
  core_.OnMap(R"({"frame":"utm","areas":[{"id":"a"}],"docking_stations":[]})");
  EXPECT_EQ(Call(core_, "system.info")["result"]["map_frame_open"], 0);
}

TEST_F(Core, SystemInfoKeepsTheGestureOfTheLastOnlineHost) {
  EXPECT_TRUE(Call(core_, "system.info")["result"]["setup_wifi_gesture"].is_null());
  const Json gesture = {{"button", "on_ok"}, {"presses", 5}, {"within_s", 5.0}, {"open_s", 1800}};
  core_.OnMqtt("mowbite/host/status", Json{{"online", true}, {"setup_wifi_gesture", gesture}}.dump(), true);
  EXPECT_EQ(Call(core_, "system.info")["result"]["setup_wifi_gesture"], gesture);
  // The last will of the host keeps it, an online host without a gesture takes it away.
  core_.OnMqtt("mowbite/host/status", R"({"schema":1,"online":false})", true);
  EXPECT_EQ(Call(core_, "system.info")["result"]["setup_wifi_gesture"], gesture);
  core_.OnMqtt("mowbite/host/status", R"({"online":true,"setup_wifi_gesture":null})", true);
  EXPECT_TRUE(Call(core_, "system.info")["result"]["setup_wifi_gesture"].is_null());
}

TEST_F(Core, MethodsOfTheHostAreLimitedInNumberAndLength) {
  Json names = Json::array({"update." + std::string(100, 'x')});
  for (int i = 0; i < 100; ++i) names.push_back("update.m" + std::to_string(i));
  core_.OnMqtt("mowbite/host/status", Json{{"online", true}, {"methods", names}}.dump(), false);
  const Json methods = Call(core_, "rpc.methods")["result"];
  EXPECT_EQ(std::count_if(methods.begin(), methods.end(),
                          [](const Json& m) { return m.get<std::string>().rfind("update.", 0) == 0; }),
            64);
  EXPECT_EQ(std::find(methods.begin(), methods.end(), names[0]), methods.end());
}

TEST(BridgeCoreConnection, TheStatusOfTheBridgeGoesOfflineAtTheEnd) {
  BridgeCore core({});
  core.Connected();
  core.Take();
  core.Stop(1.0);
  const Outbox out = core.Take();
  const MqttMessage* status = Find(out, "mowbite/bridge/status");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->payload, R"({"online":false})");
  EXPECT_TRUE(status->retain);
  EXPECT_EQ(BridgeStatusText(false), R"({"online":false})");
}

// B10
TEST_F(Core, AnswersOfTheNodes) {
  core_.OnRpcMethods("mowbite_logic", {"x"});
  core_.Take();
  const auto forward = [this](const Json& id) {
    Json request = {{"jsonrpc", "2.0"}, {"method", "x"}};
    if (!id.is_null()) request["id"] = id;
    core_.OnMqtt("rpc/request", request.dump(), false);
    const Outbox out = core_.Take();
    EXPECT_EQ(out.requests.size(), 1u);
    return out.requests.empty() ? std::string("?") : out.requests[0].id;
  };
  const std::string ids[] = {forward("7"), forward(nullptr), forward("8"), forward("9"), forward("10"), forward("11")};
  core_.OnRpcResponse(ids[0], R"({"ok":true})");
  core_.OnRpcResponse(ids[1], R"("x")");
  core_.OnRpcResponse(ids[2], "{broken");
  core_.OnRpcError(ids[3], kInvalidRequest, "No docking station", R"({"reason":"NO_DOCK"})");
  core_.OnRpcError(ids[4], kInvalidParams, "bad", "");
  core_.OnRpcError(ids[5], kInternalError, "Gr\xe4" "fin", "not json");
  // Calls between nodes stay off MQTT.
  core_.OnRpcResponse("os/calibration/1", R"({"ready":true})");
  core_.OnRpcError("os/calibration/2", kInvalidParams, "bad", "");
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 6u);
  EXPECT_EQ(out.mqtt[0].payload, R"({"jsonrpc":"2.0","result":{"ok":true},"id":"7"})");
  EXPECT_EQ(out.mqtt[1].payload, R"({"jsonrpc":"2.0","result":"x","id":null})");
  EXPECT_EQ(Json::parse(out.mqtt[2].payload)["error"]["code"], kInternalError);
  EXPECT_EQ(out.mqtt[3].payload,
            R"({"jsonrpc":"2.0","error":{"code":-32600,"message":"No docking station","data":{"reason":"NO_DOCK"}},)"
            R"("id":"9"})");
  EXPECT_EQ(out.mqtt[4].payload, R"({"jsonrpc":"2.0","error":{"code":-32602,"message":"bad"},"id":"10"})");
  const Json last = Json::parse(out.mqtt[5].payload);
  EXPECT_EQ(last["error"]["message"], "Gr\xef\xbf\xbd" "fin");
  EXPECT_EQ(last["error"]["data"], "not json");
  for (const auto& m : out.mqtt) EXPECT_EQ(m.topic, "rpc/response");
}

// AM4: the client gets its own id back, of any type, also when two clients send the same.
TEST_F(Core, AnswersOfTheNodesUnderTheIdsOfTheClients) {
  core_.OnRpcMethods("mowbite_logic", {"params.set"});
  core_.Take();
  const std::vector<Json> ids = {Json("7"), Json(7), Json("7"), Json{{"n", 1}}, Json(std::string("a\0b", 3))};
  for (const auto& id : ids) {
    core_.OnMqtt("rpc/request", Json{{"jsonrpc", "2.0"}, {"method", "params.set"}, {"id", id}}.dump(), false);
  }
  Outbox out = core_.Take();
  ASSERT_EQ(out.requests.size(), ids.size());
  std::set<std::string> distinct;
  for (const auto& request : out.requests) {
    distinct.insert(request.id);
    EXPECT_EQ(request.id.find('\0'), std::string::npos);
  }
  EXPECT_EQ(distinct.size(), ids.size());
  // Answered in the other order.
  for (size_t i = ids.size(); i-- > 0;) core_.OnRpcResponse(out.requests[i].id, std::to_string(i));
  const std::vector<RpcForward> requests = out.requests;
  out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), ids.size());
  for (size_t i = 0; i < ids.size(); i++) {
    const Json reply = Json::parse(out.mqtt[i].payload);
    const size_t call = ids.size() - 1 - i;
    EXPECT_EQ(reply["id"], ids[call]);
    EXPECT_EQ(reply["result"], call);
  }
  // A second answer to the same call is dropped with a warning, one to an id the bridge never gave without.
  core_.OnRpcResponse(requests[0].id, "0");
  core_.OnRpcError("7", kInvalidParams, "bad", "");
  core_.OnRpcResponse("calib_test_3", "{}");
  out = core_.Take();
  EXPECT_TRUE(out.mqtt.empty());
  ASSERT_EQ(out.logs.size(), 1u);
  EXPECT_EQ(out.logs[0].level, kLogWarn);
}

TEST(BridgeCoreCalls, OpenCallsWaitAtMostAndAreBounded) {
  double now = 100;
  BridgeConfig config;
  config.clock = [&now] { return now; };
  BridgeCore core(config);
  core.Connected();
  core.OnRpcMethods("mowbite_logic", {"x"});
  core.Take();
  const auto forward = [&core](int id) {
    core.OnMqtt("rpc/request", Json{{"jsonrpc", "2.0"}, {"method", "x"}, {"id", id}}.dump(), false);
    const Outbox out = core.Take();
    EXPECT_EQ(out.requests.size(), 1u);
    return out.requests.empty() ? std::string("?") : out.requests[0].id;
  };
  // The answers to the clients only; the bridge sends its events beside them (METHODS_CHANGED).
  const auto answers = [](const Outbox& out) {
    std::vector<MqttMessage> found;
    for (const auto& message : out.mqtt) {
      if (message.topic == "rpc/response") found.push_back(message);
    }
    return found;
  };
  const std::string first = forward(1);
  now += kCallWaitS - 1;
  const std::string second = forward(2);
  // The first is past its wait: the client gets an error with the next tick.
  now += 2;
  core.Tick(now);
  const auto expired = answers(core.Take());
  ASSERT_EQ(expired.size(), 1u);
  EXPECT_EQ(Json::parse(expired[0].payload)["id"], 1);
  EXPECT_EQ(Json::parse(expired[0].payload)["error"]["code"], kInternalError);
  const std::string third = forward(3);
  core.OnRpcResponse(first, "1");
  core.OnRpcResponse(second, "2");
  auto out = answers(core.Take());
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(Json::parse(out[0].payload)["id"], 2);
  // With kMaxOpenCalls open the oldest goes, with an error to its client.
  std::string last;
  for (size_t i = 0; i + 1 < kMaxOpenCalls; i++) last = forward(1000 + static_cast<int>(i));
  core.OnMqtt("rpc/request", Json{{"jsonrpc", "2.0"}, {"method", "x"}, {"id", 9999}}.dump(), false);
  const Outbox displaced = core.Take();
  ASSERT_EQ(answers(displaced).size(), 1u);
  EXPECT_EQ(Json::parse(answers(displaced)[0].payload)["id"], 3);
  last = displaced.requests.at(0).id;
  core.OnRpcResponse(third, "3");
  core.OnRpcResponse(last, "4");
  out = answers(core.Take());
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(Json::parse(out[0].payload)["id"], 9999);
  // A node that drops a method ends its open calls.
  const std::string dropped = forward(4);
  core.OnRpcMethods("mowbite_logic", {"y"});
  out = answers(core.Take());
  // The calls still open from above and this one.
  ASSERT_EQ(out.size(), kMaxOpenCalls);
  EXPECT_EQ(Json::parse(out.back().payload)["id"], 4);
  for (const auto& message : out) EXPECT_EQ(Json::parse(message.payload)["error"]["code"], kMethodNotFound);
}

// AS4: only rpc/response/<token> with a token of 1 to 64 of [A-Za-z0-9._-].
TEST(ResponseTopic, OnlyAPlainTokenUnderRpcResponse) {
  for (const std::string& topic : std::vector<std::string>{"rpc/response/a", "rpc/response/mowbite-app_1.2",
                                                           "rpc/response/" + std::string(64, 'Z')}) {
    EXPECT_TRUE(ValidResponseTopic(topic)) << topic;
  }
  for (const std::string& topic : std::vector<std::string>{
           "", "rpc/response", "rpc/response/", "rpc/response/" + std::string(65, 'a'), "rpc/response/a/b",
        "rpc/response/+", "rpc/response/#", "rpc/response/$x", "rpc/response/a b", "rpc/response/\xc3\xa4",
        "map/json", "robot_state/json", "rpc/responsex/a", "/rpc/response/a", std::string("rpc/response/a\0b", 16)}) {
    EXPECT_FALSE(ValidResponseTopic(topic)) << topic;
  }
}

namespace {

ResponseRoute To(const std::string& topic, std::optional<std::string> correlation = std::nullopt) {
  return {topic, std::move(correlation)};
}

}  // namespace

// AS4: an answer goes only to the response topic of its request, QoS 0, not retained, the correlation data unchanged.
TEST_F(Core, AnswersGoToTheResponseTopicWithTheCorrelation) {
  const std::string correlation("c\0\xff" "1", 4);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":"1"})", false,
               To("rpc/response/app-1", correlation));
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":"2"})", false, To("rpc/response/ha"));
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":"3"})", false);
  // Correlation without a response topic: as over 3.1.1.
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":"4"})", false, {std::nullopt, "x"});
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 4u);
  EXPECT_EQ(out.mqtt[0].topic, "rpc/response/app-1");
  EXPECT_EQ(out.mqtt[0].correlation, correlation);
  EXPECT_EQ(out.mqtt[0].payload, R"({"jsonrpc":"2.0","result":"pong","id":"1"})");
  EXPECT_EQ(out.mqtt[1].topic, "rpc/response/ha");
  EXPECT_EQ(out.mqtt[1].correlation, std::nullopt);
  for (int i : {2, 3}) {
    EXPECT_EQ(out.mqtt[i].topic, "rpc/response");
    EXPECT_EQ(out.mqtt[i].correlation, std::nullopt);
  }
  for (const auto& m : out.mqtt) {
    EXPECT_EQ(m.qos, 0);
    EXPECT_FALSE(m.retain);
  }
}

// AS4: an invalid response topic is refused on rpc/response with REQUEST_REFUSED and nothing is done.
TEST_F(Core, AnInvalidResponseTopicIsRefusedAndNothingDone) {
  core_.OnRpcMethods("mowbite_logic", {"mowing.start"});
  RobotStateView state;
  state.current_state = "IDLE";
  core_.OnRobotState(state);
  core_.Take();
  for (const std::string topic : {"map/json", "robot_state/json", "rpc/response/+", "rpc/response", ""}) {
    for (const char* method : {"mowing.start", "rpc.ping", "nothing.here"}) {
      core_.OnMqtt("rpc/request", Json{{"jsonrpc", "2.0"}, {"method", method}, {"id", 5}}.dump(), false,
                   To(topic, "c"));
      const Outbox out = core_.Take();
      EXPECT_TRUE(out.requests.empty()) << topic << " " << method;
      EXPECT_TRUE(out.actions.empty());
      ASSERT_EQ(out.mqtt.size(), 1u) << topic << " " << method;
      EXPECT_EQ(out.mqtt[0].topic, "rpc/response");
      EXPECT_EQ(out.mqtt[0].correlation, std::nullopt);
      const Json answer = Json::parse(out.mqtt[0].payload);
      EXPECT_EQ(answer["id"], 5);
      EXPECT_EQ(answer["error"]["code"], kInvalidRequest);
      const Json& data = answer["error"]["data"];
      EXPECT_EQ(data["event"], "REQUEST_REFUSED");
      EXPECT_EQ(data["reason"], "RESPONSE_TOPIC");
      EXPECT_EQ(data["severity"], "error");
      EXPECT_EQ(data["resume"], "user");
      EXPECT_EQ(data["state"], "IDLE");
      EXPECT_EQ(data["sub_state"], "");
      for (const auto& field : mowbite_api::FindReasonGroup("REQUEST_REFUSED")->fields) {
        EXPECT_TRUE(!field.required || data.contains(field.name)) << field.name;
      }
    }
  }
  // A request that cannot be read is refused the same; meta.* stays unanswered.
  core_.OnMqtt("rpc/request", "{broken", false, To("map/json"));
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"meta.x","id":1})", false, To("map/json"));
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["error"]["data"]["reason"], "RESPONSE_TOPIC");
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["id"], nullptr);
}

// AS4: correlation data up to 1 KB comes back, longer is refused to the response topic.
TEST_F(Core, CorrelationDataUpToOneKilobyte) {
  core_.OnRpcMethods("mowbite_logic", {"x"});
  core_.Take();
  const std::string most(kMaxCorrelationBytes, 'k');
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":1})", false, To("rpc/response/a", most));
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"x","id":2})", false, To("rpc/response/a", most + "k"));
  const Outbox out = core_.Take();
  EXPECT_TRUE(out.requests.empty());
  ASSERT_EQ(out.mqtt.size(), 2u);
  EXPECT_EQ(out.mqtt[0].correlation, most);
  EXPECT_EQ(out.mqtt[1].topic, "rpc/response/a");
  EXPECT_EQ(out.mqtt[1].correlation, std::nullopt);
  const Json data = Json::parse(out.mqtt[1].payload)["error"]["data"];
  EXPECT_EQ(data["reason"], "CORRELATION_DATA");
  EXPECT_EQ(data["limit"], kMaxCorrelationBytes);
  EXPECT_EQ(data["severity"], "error");
}

// AS4: the answers of the nodes find their way by the bridge's own ids, with response topic and correlation of each
// open call; a client on 3.1.1 with the same id gets its own on rpc/response.
TEST_F(Core, AnswersOfTheNodesGoWhereTheirRequestsWanted) {
  core_.OnRpcMethods("mowbite_logic", {"x"});
  core_.Take();
  const auto forward = [this](const Json& id, const ResponseRoute& route) {
    Json request = {{"jsonrpc", "2.0"}, {"method", "x"}};
    if (!id.is_null()) request["id"] = id;
    core_.OnMqtt("rpc/request", request.dump(), false, route);
    const Outbox out = core_.Take();
    EXPECT_TRUE(out.mqtt.empty());
    EXPECT_EQ(out.requests.size(), 1u);
    return out.requests.empty() ? std::string("?") : out.requests[0].id;
  };
  const std::string app = forward("1", To("rpc/response/app", "A"));
  const std::string ha = forward("1", To("rpc/response/ha"));
  const std::string old = forward("1", {});
  // Without an id the node gets one all the same, so the answer can go to the response topic.
  const std::string quiet = forward(nullptr, To("rpc/response/app", "Q"));
  EXPECT_FALSE(quiet.empty());
  EXPECT_EQ(forward(nullptr, {}), "");
  core_.OnRpcResponse(old, "3");
  core_.OnRpcError(ha, kInvalidParams, "bad", "");
  core_.OnRpcResponse(app, "1");
  core_.OnRpcResponse(quiet, "4");
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 4u);
  EXPECT_EQ(out.mqtt[0].topic, "rpc/response");
  EXPECT_EQ(out.mqtt[0].correlation, std::nullopt);
  EXPECT_EQ(out.mqtt[0].payload, R"({"jsonrpc":"2.0","result":3,"id":"1"})");
  EXPECT_EQ(out.mqtt[1].topic, "rpc/response/ha");
  EXPECT_EQ(Json::parse(out.mqtt[1].payload)["error"]["code"], kInvalidParams);
  EXPECT_EQ(out.mqtt[2].topic, "rpc/response/app");
  EXPECT_EQ(out.mqtt[2].correlation, "A");
  EXPECT_EQ(out.mqtt[2].payload, R"({"jsonrpc":"2.0","result":1,"id":"1"})");
  EXPECT_EQ(out.mqtt[3].topic, "rpc/response/app");
  EXPECT_EQ(out.mqtt[3].correlation, "Q");
  EXPECT_EQ(out.mqtt[3].payload, R"({"jsonrpc":"2.0","result":4,"id":null})");
  // Errors before a node: an id too long goes to the response topic too.
  core_.OnMqtt("rpc/request",
               Json{{"jsonrpc", "2.0"}, {"method", "x"}, {"id", std::string(kMaxIdBytes, 'i')}}.dump(), false,
               To("rpc/response/app", "L"));
  core_.OnMqtt("rpc/request", "{broken", false, To("rpc/response/app", "P"));
  const Outbox errors = core_.Take();
  ASSERT_EQ(errors.mqtt.size(), 2u);
  for (const auto& m : errors.mqtt) EXPECT_EQ(m.topic, "rpc/response/app");
  EXPECT_EQ(Json::parse(errors.mqtt[0].payload)["error"]["code"], kInvalidRequest);
  EXPECT_EQ(errors.mqtt[1].correlation, "P");
  EXPECT_EQ(Json::parse(errors.mqtt[1].payload)["error"]["code"], kParseError);
}

// AS4: system.info.mqtt is the version of the last connect.
TEST(BridgeCoreConnection, SystemInfoTellsTheMqttVersion) {
  BridgeCore core({});
  core.Connected(5);
  EXPECT_EQ(Call(core, "system.info")["result"]["mqtt"], 5);
  core.ConnectionLost();
  core.Connected(3);
  EXPECT_EQ(Call(core, "system.info")["result"]["mqtt"], 3);
}

// AS4: a refusal of the protocol switches to 3.1.1 at once, a dropped connect the second time in a row, network
// errors never; once on 3.1.1 it stays.
TEST(MqttVersionChoice, FallsBackOnlyWhenTheBrokerRefusesTheProtocol) {
  using F = MqttVersion::Failure;
  EXPECT_EQ(MqttVersion::Classify(1, true), F::kRefused);
  EXPECT_EQ(MqttVersion::Classify(0x84, false), F::kRefused);
  EXPECT_EQ(MqttVersion::Classify(-1, true), F::kDropped);
  EXPECT_EQ(MqttVersion::Classify(-1, false), F::kNetwork);
  for (int code : {2, 3, 4, 5, 0x80, 0x86, 0x87, 0x88, -3}) EXPECT_EQ(MqttVersion::Classify(code, true), F::kNetwork);

  MqttVersion refused;
  EXPECT_EQ(refused.version(), 5);
  EXPECT_TRUE(refused.OnFailure(F::kRefused));
  EXPECT_EQ(refused.version(), 3);
  EXPECT_FALSE(refused.OnFailure(F::kRefused));
  refused.OnConnected();
  EXPECT_EQ(refused.version(), 3);

  MqttVersion dropped;
  EXPECT_FALSE(dropped.OnFailure(F::kDropped));
  EXPECT_FALSE(dropped.OnFailure(F::kNetwork));
  EXPECT_FALSE(dropped.OnFailure(F::kDropped));
  dropped.OnConnected();
  EXPECT_FALSE(dropped.OnFailure(F::kDropped));
  EXPECT_EQ(dropped.version(), 5);
  EXPECT_TRUE(dropped.OnFailure(F::kDropped));
  EXPECT_EQ(dropped.version(), 3);

  MqttVersion network;
  for (int i = 0; i < 10; i++) EXPECT_FALSE(network.OnFailure(F::kNetwork));
  EXPECT_EQ(network.version(), 5);
}

// The spacing of connect attempts counts on the steady clock, so a wall clock set back does not stop them.
TEST(ConnectRetry, OneAttemptPerSpacingAndAtOnceWhenAsked) {
  using std::chrono::seconds;
  const std::chrono::steady_clock::time_point t0{seconds(100)};
  ConnectRetry retry(seconds(5));
  EXPECT_TRUE(retry.Due(t0));
  EXPECT_FALSE(retry.Due(t0));
  EXPECT_FALSE(retry.Due(t0 + seconds(4)));
  EXPECT_TRUE(retry.Due(t0 + seconds(5)));
  EXPECT_FALSE(retry.Due(t0 + seconds(6)));
  retry.Now();
  EXPECT_TRUE(retry.Due(t0 + seconds(6)));
  EXPECT_FALSE(retry.Due(t0 + seconds(7)));
}

// Events against the catalog: each problem once as an ERROR, the event goes out all the same.
TEST_F(Core, EventsAreCheckedAgainstTheCatalog) {
  std::vector<Json> seen;
  core_.SetEventSink([&seen](const Json& event) { seen.push_back(event); });
  const std::string odd = BuildEvent("BOOTED", Json{{"odd", 1}}, 5).dump();
  core_.OnPublish("events/json", odd, false);
  core_.OnPublish("events/json", odd, false);
  core_.OnPublish("events/json", BuildEvent("BOOTED", Json::object(), 6).dump(), false);
  core_.OnPublish("events/json", BuildEvent("PLANNER_THING", Json{{"any", 1}}, 7).dump(), false);
  const Outbox out = core_.Take();
  EXPECT_EQ(seen.size(), 4u);
  EXPECT_EQ(out.mqtt.size(), 4u);
  ASSERT_EQ(out.logs.size(), 1u);
  EXPECT_EQ(out.logs[0].level, kLogError);
  EXPECT_NE(out.logs[0].text.find("odd"), std::string::npos);
}

// B11
TEST_F(Core, RobotStateLiveWithoutRetain) {
  RobotStateView state;
  state.current_state = "IDLE";
  core_.OnRobotState(state);
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(out.mqtt[0].topic, "robot_state/json");
  EXPECT_FALSE(out.mqtt[0].retain);
  EXPECT_NE(out.mqtt[0].payload.find(R"("current_state":"IDLE")"), std::string::npos);
}

// B13
TEST_F(Core, SensorsInfosOnChangeValuesLiveAndTheList) {
  SensorDescription battery;
  battery.id = "battery_voltage";
  battery.meaning = Meaning::kVoltage;
  SensorDescription state;
  state.id = "charge_state";
  state.is_text = true;
  core_.OnSensor(battery);
  core_.OnSensor(battery);
  core_.OnSensor(state);
  Outbox out = core_.Take();
  ASSERT_EQ(Topics(out), (std::vector<std::string>{"sensor_infos/json", "sensor_infos/json"}));
  EXPECT_TRUE(out.mqtt[1].retain);
  // With openmower_names under the ids and names of OpenMower, the own id as key.
  const Json infos = Json::parse(out.mqtt[1].payload);
  EXPECT_EQ(infos[0]["sensor_id"], "om_charge_state");
  EXPECT_EQ(infos[0]["key"], "charge_state");
  EXPECT_EQ(infos[1]["sensor_id"], "om_v_battery");
  EXPECT_EQ(infos[1]["sensor_name"], "V Battery");
  EXPECT_EQ(infos[1]["key"], "battery_voltage");

  core_.OnSensorValue("battery_voltage", 24.5, 10.0);
  core_.OnSensorValue("charge_state", "charging", 11.0);
  out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 2u);
  EXPECT_EQ(out.mqtt[0].topic, "sensors/om_v_battery/data");
  EXPECT_EQ(out.mqtt[0].payload, "24.500000");
  EXPECT_FALSE(out.mqtt[0].retain);
  EXPECT_EQ(out.mqtt[1].payload, "Fast Charge");

  const Json list = Call(core_, "sensors.list", Json{{"ids", {"om_v_battery"}}})["result"];
  ASSERT_EQ(list.size(), 1u);
  EXPECT_EQ(list[0]["value"], 24.5);
  EXPECT_EQ(list[0]["stamp"], 10.0);
  EXPECT_EQ(Call(core_, "sensors.list", Json{{"ids", {"charge_state"}}})["result"][0]["value"], "Fast Charge");
  const Json bad = Call(core_, "sensors.list", Json{{"ids", "om_v_battery"}});
  EXPECT_EQ(bad["error"]["code"], kInvalidParams);
}

// FP26: without openmower_names only the own names.
TEST(BridgeCoreNames, OwnNamesOnly) {
  BridgeConfig config{"1.2.3", "{}"};
  config.openmower_names = false;
  BridgeCore core(config);
  core.Connected();
  Outbox out = core.Take();
  EXPECT_EQ(Find(out, "params/json")->payload, "{}");
  EXPECT_EQ(Call(core, "system.info")["result"]["names"], "own");
  SensorDescription state;
  state.id = "charge_state";
  state.name = "Charge State (derived)";
  state.is_text = true;
  core.OnSensor(state);
  core.OnSensorValue("charge_state", "charging", 1.0);
  out = core.Take();
  ASSERT_EQ(Topics(out), (std::vector<std::string>{"sensor_infos/json", "sensors/charge_state/data"}));
  const Json infos = Json::parse(out.mqtt[0].payload);
  EXPECT_EQ(infos[0]["sensor_id"], "charge_state");
  EXPECT_EQ(infos[0]["key"], "charge_state");
  EXPECT_EQ(infos[0]["sensor_name"], "Charge State (derived)");
  EXPECT_EQ(out.mqtt[1].payload, "charging");

  core.OnActions("logic", {{"mowing.start", "Begin mowing", true}});
  core.OnParams(R"({"node":"/logic","params":{"a":1}})");
  core.OnMqtt("action", "mowing.start", false);
  core.OnMqtt("action", "mower_logic:idle/start_manual_mowing", false);
  out = core.Take();
  EXPECT_EQ(Find(out, "actions/json")->payload,
            R"([{"action_id":"mowing.start","action_name":"Begin mowing","enabled":1}])");
  EXPECT_EQ(Find(out, "params/json")->payload, R"({"/logic/a":1})");
  EXPECT_EQ(out.actions, (std::vector<std::string>{"mowing.start"}));

  core.OnReasonChange(0, 9, 0);
  core.OnReasonChange(9, 0, 0);
  out = core.Take();
  ASSERT_EQ(out.logs.size(), 2u);
  EXPECT_EQ(out.logs[0].level, kLogWarn);
  EXPECT_EQ(out.logs[0].text, "Emergency reasons now 'LATCH, LIFT', before ''");
  EXPECT_EQ(out.logs[1].level, kLogInfo);
  EXPECT_EQ(out.logs[1].text, "Emergency cleared");
}

// FP26: the line of the reasons the app reads with openmower_names.
TEST_F(Core, EmergencyReasonLineAsTheAppReadsIt) {
  core_.OnReasonChange(0, 9, 0);
  core_.OnReasonChange(9, 1, 0);
  core_.OnReasonChange(1, 0, 0);
  const Outbox out = core_.Take();
  ASSERT_EQ(out.logs.size(), 3u);
  EXPECT_EQ(out.logs[0].level, kLogWarn);
  EXPECT_EQ(out.logs[0].text, "Emergency reason changed from: '' to: 'LATCH, LIFT'");
  EXPECT_EQ(out.logs[1].text, "Emergency reason changed from: 'LATCH, LIFT' to: 'LATCH'");
  EXPECT_EQ(out.logs[2].level, kLogInfo);
  EXPECT_EQ(out.logs[2].text, "Emergency cleared");
}

// FP26: sensors.history asks the node with own ids and answers with the ids of sensor_infos/json.
TEST_F(Core, SensorsHistoryUnderTheIdsShown) {
  core_.OnRpcMethods("mowbite_stats", {"sensors.history"});
  core_.Take();
  core_.OnMqtt("rpc/request",
               Json{{"jsonrpc", "2.0"}, {"method", "sensors.history"}, {"id", 4},
                    {"params", {{"sensor_ids", {"om_v_battery", "battery_temp", "blade_rpm"}}}}}
                   .dump(),
               false);
  Outbox out = core_.Take();
  ASSERT_EQ(out.requests.size(), 1u);
  EXPECT_EQ(Json::parse(out.requests[0].params)["sensor_ids"],
            Json::array({"battery_voltage", "battery_temp", "blade_rpm"}));
  core_.OnRpcResponse(out.requests[0].id,
                      R"({"step":60,"sensors":[{"sensor_id":"battery_voltage","key":"battery_voltage",)"
                      R"("name":"Battery Voltage","unit":"V","points":[]},)"
                      R"({"sensor_id":"battery_temp","key":"battery_temp","name":"Battery Temp","unit":"deg.C",)"
                      R"("points":[]}]})");
  out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  const Json sensors = Json::parse(out.mqtt[0].payload)["result"]["sensors"];
  EXPECT_EQ(sensors[0]["sensor_id"], "om_v_battery");
  EXPECT_EQ(sensors[0]["key"], "battery_voltage");
  EXPECT_EQ(sensors[0]["name"], "V Battery");
  EXPECT_EQ(sensors[1]["sensor_id"], "battery_temp");
  EXPECT_EQ(sensors[1]["name"], "Battery Temp");
}

// B14
TEST_F(Core, ActionsOfANodeReplaceItsOldOnes) {
  core_.OnActions("a", {{"emergency.reset", "Unlatch emergency", true}});
  core_.OnActions("b", {{"mowing.pause", "Pause", false}});
  core_.OnActions("a", {{"emergency.reset", "Unlatch emergency", false}});
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 3u);
  EXPECT_TRUE(out.mqtt[2].retain);
  EXPECT_EQ(out.mqtt[2].payload,
            R"([{"action_id":"mower_logic/reset_emergency","action_name":"Unlatch emergency","enabled":0},)"
            R"({"action_id":"mower_logic:mowing/pause","action_name":"Pause","enabled":0}])");
}

// FP26 B: the settings of the logic go out under the node of OpenMower.
TEST_F(Core, SettingsOfTheLogicUnderTheNodeOfOpenMower) {
  core_.OnParams(R"({"node":"/logic","params":{"a":1}})");
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(Json::parse(out.mqtt[0].payload).value("/mower_logic/a", 0), 1);
}

// B15
TEST_F(Core, ParamsOnlyOnChange) {
  core_.OnParams(R"({"node":"/n","params":{"a":1}})");
  core_.OnParams(R"({"node":"/n","params":{"a":1}})");
  core_.OnParams("broken");
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(out.mqtt[0].topic, "params/json");
  EXPECT_EQ(out.mqtt[0].payload, R"({"/ll/board":"MowBite","/n/a":1})");
  EXPECT_TRUE(out.mqtt[0].retain);
  EXPECT_EQ(out.mqtt[0].qos, 1);
}

// B16
TEST_F(Core, MapTextUnchangedEachTime) {
  core_.OnMap("{\n  \"areas\": []\n}");
  core_.OnMap("{\n  \"areas\": []\n}");
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 2u);
  EXPECT_EQ(out.mqtt[1].payload, "{\n  \"areas\": []\n}");
  EXPECT_TRUE(out.mqtt[1].retain);
}

// B17
TEST_F(Core, PublishedTextsGoOutUnchangedEventsAlsoToTheSink) {
  std::vector<Json> sunk;
  core_.SetEventSink([&](const Json& e) { sunk.push_back(e); });
  core_.OnPublish("events/json", R"({"id":"a","t":1.0,"type":"STATE","state":"IDLE"})", false);
  core_.OnPublish("events/json", "not json", false);
  core_.OnPublish("events/json", "[1]", false);
  core_.OnPublish("map_overlay/json", R"({"o":1})", true);
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 4u);
  EXPECT_EQ(out.mqtt[0].payload, R"({"id":"a","t":1.0,"type":"STATE","state":"IDLE"})");
  EXPECT_FALSE(out.mqtt[0].retain);
  EXPECT_EQ(out.mqtt[0].qos, 0);
  EXPECT_EQ(out.mqtt[1].payload, "not json");
  EXPECT_TRUE(out.mqtt[3].retain);
  EXPECT_EQ(out.mqtt[3].qos, 1);
  ASSERT_EQ(sunk.size(), 1u);
  EXPECT_EQ(sunk[0]["state"], "IDLE");
}

// B19
TEST(EventBuilder, IdTimeTypeThenTheDetailsInTheirOrder) {
  const Json e = BuildEvent("STATE", Json{{"state", "IDLE"}, {"job_id", "j"}, {"type", "X"}, {"t", 0}}, 12.5);
  EXPECT_EQ(e.size(), 5u);
  EXPECT_EQ(e.begin().key(), "id");
  EXPECT_EQ(std::next(e.begin(), 1).key(), "t");
  EXPECT_EQ(std::next(e.begin(), 2).key(), "type");
  EXPECT_EQ(std::next(e.begin(), 3).key(), "state");
  EXPECT_EQ(std::next(e.begin(), 4).key(), "job_id");
  EXPECT_EQ(e["type"], "STATE");
  EXPECT_DOUBLE_EQ(e["t"].get<double>(), 12.5);
  EXPECT_EQ(BuildEvent("A", nullptr, 0).size(), 3u);
  EXPECT_EQ(BuildEvent("A", Json::array({1}), 0).size(), 3u);
}

TEST(EventBuilder, AClientIdNobodyCanKnow) {
  EXPECT_NE(RandomClientId(), RandomClientId());
  EXPECT_EQ(RandomClientId().size(), 23u);
}

TEST(EventBuilder, RandomIdsOfLettersAndDigits) {
  const std::string id = RandomId();
  ASSERT_EQ(id.size(), 32u);
  for (const char c : id) EXPECT_TRUE(std::isalnum(static_cast<unsigned char>(c))) << c;
  EXPECT_NE(RandomId(), RandomId());
  EXPECT_EQ(RandomId(8).size(), 8u);
  EXPECT_EQ(RandomId(25).size(), 25u);
  std::set<char> seen;
  for (int i = 0; i < 200; ++i) {
    for (const char c : RandomId()) seen.insert(c);
  }
  EXPECT_EQ(seen.size(), 62u);
}

// B21
TEST_F(Core, WarningsOfTheNodesInLogsRecent) {
  core_.OnLog(1.0, kLogInfo, "n", "info");
  core_.OnLog(2.0, kLogWarn, "mowbite_logic", "docking.start refused");
  EXPECT_EQ(Call(core_, "logs.recent", Json{{"limit", 5}})["result"].dump(),
            R"([{"t":2.0,"level":"WARN","node":"mowbite_logic","msg":"docking.start refused"}])");
}

// B22
TEST(RestartWarning, TextOfTheNote) {
  EXPECT_EQ(RestartWarning(R"({"exit_code": -9, "restart": 1, "max_restarts": 3, "t": 1.0})"),
            "MowBite OS restarted after a crash: its container ended with exit code -9 (restart 1 of 3)");
  EXPECT_EQ(RestartWarning(R"({"exit_code": 0})"), "MowBite OS restarted after a crash: its container ended with exit code 0");
  EXPECT_EQ(RestartWarning("broken"), "MowBite OS restarted after a crash");
  EXPECT_EQ(RestartWarning(R"({"exit_code": 86, "restart": 2, "max_restarts": 3,
                               "stalled": {"node": "mowbite_bridge", "seconds": 10.24, "limit": 10}})"),
            "MowBite OS restarted after a crash: its container ended with exit code 86 (restart 2 of 3), ended by "
            "the watch: mowbite_bridge gave no sign for 10.2 s (limit 10.0 s)");
  EXPECT_EQ(RestartWarning(R"({"exit_code": 86, "stalled": {"node": "x", "seconds": "a"}})"),
            "MowBite OS restarted after a crash: its container ended with exit code 86, ended by the watch: x gave no "
            "sign for ? s (limit ? s)");
  EXPECT_EQ(RestartWarning(R"({"exit_code": -9, "stalled": null})"),
            "MowBite OS restarted after a crash: its container ended with exit code -9");
}

TEST(RollbackWarning, TextOfTheNote) {
  EXPECT_EQ(RollbackWarning(R"({"from": 3, "to": 2, "backup": "backup-3", "t": 1.0})"),
            "MowBite OS went back to an older image: data_dir is back at schema 2 from its backup, the changes since "
            "the update (schema 3) are in backup-3");
  EXPECT_EQ(RollbackWarning(R"({"from": 3, "to": 2, "backup": "backup-3", "t": 1.0, "backup_of": 1767225600})"),
            "MowBite OS went back to an older image: data_dir is back at schema 2 from its backup of 2026-01-01 (UTC, "
            "map included), the changes since the update (schema 3) are in backup-3");
  EXPECT_EQ(RollbackWarning("broken"),
            "MowBite OS went back to an older image: data_dir is back at schema ? from its backup, the changes since "
            "the update (schema ?) are in ?");
}

// B23
TEST_F(Core, AFailingSinkBecomesAWarning) {
  core_.SetEventSink([](const Json&) { throw std::runtime_error("disk full"); });
  core_.OnPublish("events/json", R"({"type":"X"})", false);
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  ASSERT_EQ(out.logs.size(), 1u);
  EXPECT_EQ(out.logs[0].level, kLogWarn);
  EXPECT_EQ(out.logs[0].text, "Bridge: publish failed: disk full");
}

namespace {

// A connected core with a clock the test sets and its events kept.
class Timed : public ::testing::Test {
 protected:
  Timed() : core_(BridgeConfig{"1.2.3", "{}", "", [this] { return now_; }}) {
    core_.SetEventSink([this](const Json& event) { sunk_.push_back(event); });
    core_.Connected();
    core_.Take();
  }

  // The METHODS_CHANGED events a Tick sends after this many seconds.
  std::vector<Json> After(double seconds) {
    now_ += seconds;
    core_.Tick(1000.0 + now_);
    std::vector<Json> events;
    for (const auto& m : core_.Take().mqtt) {
      if (m.topic != "events/json") continue;
      EXPECT_FALSE(m.retain);
      events.push_back(Json::parse(m.payload));
    }
    return events;
  }

  // Forwards a call of this method and gives the id the node got.
  std::string Forward(const std::string& method, const Json& id) {
    core_.Take();
    core_.OnMqtt("rpc/request", Json{{"jsonrpc", "2.0"}, {"method", method}, {"id", id}}.dump(), false);
    const Outbox out = core_.Take();
    EXPECT_EQ(out.requests.size(), 1u) << method;
    return out.requests.empty() ? std::string("?") : out.requests[0].id;
  }

  std::vector<std::string> Methods() {
    return Call(core_, "rpc.methods")["result"].get<std::vector<std::string>>();
  }

  double now_ = 50.0;
  BridgeCore core_;
  std::vector<Json> sunk_;
};

bool Offers(const std::vector<std::string>& methods, const std::string& method) {
  return std::find(methods.begin(), methods.end(), method) != methods.end();
}

SensorDescription TextSensor(const std::string& id) {
  SensorDescription sensor;
  sensor.id = id;
  sensor.is_text = true;
  return sensor;
}

}  // namespace

TEST_F(Timed, ALatchLongAfterAnAnswerAtRestIsNotOfThatStop) {
  for (const double wait : {2.9, 3.1}) {
    core_.OnStopAnswer("app1", StopAnswer{false, true, false, ""}, 1.0);
    now_ += wait;
    core_.Take();
    core_.OnReasonChange(0, 1u << 24, 1.0);
    EXPECT_EQ(core_.Take().mqtt.size(), wait < 3 ? 1u : 0u) << wait;
  }
}

// M5: the changes of one second in one event, as the catalog has it; the bridge's own methods are never news.
TEST_F(Timed, MethodsChangedTellsTheChangesOfOneSecondTogether) {
  core_.AddLocalMethod("events.history", [](const Json&) { return Json(); });
  EXPECT_TRUE(After(5.0).empty());

  core_.OnRpcMethods("mowbite_logic", {"params.set", "docking.start"});
  EXPECT_TRUE(After(0.4).empty());
  core_.OnRpcMethods("mowbite_planner", {"planner.plan"});
  EXPECT_TRUE(After(0.5).empty());
  std::vector<Json> events = After(0.1);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["type"], "METHODS_CHANGED");
  EXPECT_EQ(events[0]["added"], Json({"docking.start", "params.set", "planner.plan"}));
  EXPECT_EQ(events[0]["removed"], Json::array());
  EXPECT_EQ(events[0]["severity"], "info");
  EXPECT_EQ(events[0]["resume"], "auto");
  EXPECT_EQ(events[0]["t"], 1000.0 + now_);
  EXPECT_TRUE(mowbite_api::CheckEvent("METHODS_CHANGED", events[0]).empty());
  ASSERT_EQ(sunk_.size(), 1u);
  EXPECT_EQ(sunk_[0], events[0]);
  EXPECT_TRUE(After(5.0).empty());

  // One method less, one of the host more.
  core_.OnRpcMethods("mowbite_planner", {});
  core_.OnMqtt("mowbite/host/status", R"({"online": true, "methods": ["update.status"]})", true);
  events = After(1.0);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["added"], Json({"update.status"}));
  EXPECT_EQ(events[0]["removed"], Json({"planner.plan"}));

  // Back within the second: nothing to tell, and the next change has its own second.
  core_.OnRpcMethods("mowbite_light", {"light.preview"});
  core_.OnRpcMethods("mowbite_light", {});
  EXPECT_TRUE(After(0.9).empty());
  core_.OnRpcMethods("mowbite_light", {"light.preview"});
  EXPECT_TRUE(After(0.9).empty());
  events = After(0.1);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["added"], Json({"light.preview"}));
  EXPECT_EQ(sunk_.size(), 3u);
}

TEST(BridgeCoreConnection, MethodsChangedWaitsForTheBroker) {
  double now = 0.0;
  BridgeCore core(BridgeConfig{"1.2.3", "{}", "", [&now] { return now; }});
  std::vector<Json> sunk;
  core.SetEventSink([&sunk](const Json& event) { sunk.push_back(event); });
  core.OnRpcMethods("mowbite_logic", {"params.set"});
  now = 30.0;
  core.Tick(1.0);
  EXPECT_TRUE(core.Take().mqtt.empty());
  EXPECT_TRUE(sunk.empty());
  core.Connected();
  core.Take();
  core.OnRpcMethods("mowbite_map", {"map.replace"});
  core.Tick(2.0);
  const Outbox out = core.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(out.mqtt[0].topic, "events/json");
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["added"], Json({"map.replace", "params.set"}));
  EXPECT_EQ(sunk.size(), 1u);
}

TEST_F(Timed, TheActionsOfAProviderThatIsGoneGoWithIt) {
  core_.OnActions("a", {{"mowing.pause", "Pause", true, ""}}, "aa");
  core_.OnActions("b", {{"recording.point", "Point", true, ""}}, "bb");
  core_.Take();
  core_.OnProviders({"bb"});
  core_.OnProviders({"bb"});
  const Outbox out = core_.Take();
  const MqttMessage* actions = Find(out, "actions/json");
  ASSERT_TRUE(actions);
  EXPECT_EQ(actions->payload.find("mowing/pause"), std::string::npos);
  EXPECT_NE(actions->payload.find("area_recording/collect_point"), std::string::npos);
}

// M5: a provider the graph lacks twice in a row is gone with its methods, its open calls and its sensors.
TEST_F(Timed, AProviderMissingTwiceInARowIsGone) {
  core_.OnRpcMethods("mowbite_camera", {"camera.list", "camera.stream"}, "aa");
  core_.OnRpcMethods("mowbite_logic", {"params.set"}, "bb");
  core_.OnSensor(TextSensor("vision_state"), "cc");
  core_.OnSensor(TextSensor("charge_state"), "bb");
  core_.OnSensor(TextSensor("from_a_test"));
  core_.OnSensorValue("vision_state", "running", 1.0);
  ASSERT_EQ(After(1.0).size(), 1u);
  const std::string camera_call = Forward("camera.stream", 7);
  const std::string logic_call = Forward("params.set", 8);

  // Missing once, there again, missing once: nothing happens.
  core_.OnProviders({"aa", "bb", "cc"});
  core_.OnProviders({"bb"});
  core_.OnProviders({"aa", "bb", "cc"});
  core_.OnProviders({"bb"});
  EXPECT_TRUE(core_.Take().mqtt.empty());
  EXPECT_TRUE(Offers(Methods(), "camera.stream"));

  core_.OnProviders({"bb"});
  Outbox out = core_.Take();
  ASSERT_EQ(Topics(out), (std::vector<std::string>{"rpc/response", "sensor_infos/json"}));
  const Json failed = Json::parse(out.mqtt[0].payload);
  EXPECT_EQ(failed["id"], 7);
  EXPECT_EQ(failed["error"]["code"], kMethodNotFound);
  EXPECT_TRUE(out.mqtt[1].retain);
  const Json infos = Json::parse(out.mqtt[1].payload);
  ASSERT_EQ(infos.size(), 2u);
  EXPECT_EQ(infos[0]["sensor_id"], "from_a_test");
  EXPECT_EQ(infos[1]["sensor_id"], "om_charge_state");
  ASSERT_EQ(out.logs.size(), 2u);
  EXPECT_EQ(out.logs[0].level, kLogWarn);
  EXPECT_EQ(out.logs[0].text, "mowbite_camera is gone, its 2 methods are no longer offered");
  EXPECT_EQ(out.logs[1].text, "Sensors no longer reported, their process is gone: vision_state");

  const std::vector<std::string> methods = Methods();
  EXPECT_FALSE(Offers(methods, "camera.list"));
  EXPECT_FALSE(Offers(methods, "camera.stream"));
  EXPECT_TRUE(Offers(methods, "params.set"));
  EXPECT_EQ(Call(core_, "camera.list")["error"]["code"], kMethodNotFound);
  EXPECT_EQ(Call(core_, "sensors.list", Json{{"ids", {"vision_state"}}})["result"], Json::array());
  const std::vector<Json> events = After(1.0);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["added"], Json::array());
  EXPECT_EQ(events[0]["removed"], Json({"camera.list", "camera.stream"}));

  // The call of the node that is still there gets its answer, the late one of the camera is dropped.
  core_.OnRpcResponse(logic_call, "true");
  core_.OnRpcResponse(camera_call, "{}");
  out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["id"], 8);

  // A sensor without a known publisher stays whatever the graph says; the process that comes back is taken again.
  for (int i = 0; i < 3; ++i) core_.OnProviders({});
  EXPECT_EQ(Call(core_, "sensors.list")["result"].size(), 1u);
  core_.OnSensor(TextSensor("vision_state"), "cd");
  core_.OnRpcMethods("mowbite_camera", {"camera.list", "camera.stream"}, "ab");
  core_.OnProviders({"ab", "cd"});
  core_.OnProviders({"ab", "cd"});
  EXPECT_EQ(Call(core_, "sensors.list")["result"].size(), 2u);
  EXPECT_TRUE(Offers(Methods(), "camera.list"));
}

// A node that registers from another publisher started anew: what its old process was asked gets no answer.
TEST_F(Timed, ANewProcessOfANodeEndsTheCallsOfItsOldOne) {
  core_.OnRpcMethods("mowbite_camera", {"camera.stream"}, "aa");
  core_.OnRpcMethods("mowbite_logic", {"params.set"}, "bb");
  ASSERT_EQ(After(1.0).size(), 1u);
  Forward("camera.stream", "a");
  Forward("params.set", "b");

  // The same publisher once more, as DDS sends a latched message again.
  core_.OnRpcMethods("mowbite_camera", {"camera.stream"}, "aa");
  EXPECT_TRUE(core_.Take().mqtt.empty());

  core_.OnRpcMethods("mowbite_camera", {"camera.stream"}, "ab");
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  const Json failed = Json::parse(out.mqtt[0].payload);
  EXPECT_EQ(failed["id"], "a");
  EXPECT_EQ(failed["error"]["code"], kMethodNotFound);
  EXPECT_EQ(failed["error"]["message"], "The node that answers \"camera.stream\" is gone");

  // The method is still offered: nothing to tell, and the new process gets the next call.
  EXPECT_TRUE(After(2.0).empty());
  EXPECT_NE(Forward("camera.stream", "c"), "?");
  // The old publisher leaving the graph afterwards changes nothing.
  core_.OnProviders({"ab", "bb"});
  core_.OnProviders({"ab", "bb"});
  EXPECT_TRUE(core_.Take().mqtt.empty());
  EXPECT_TRUE(Offers(Methods(), "camera.stream"));
}

TEST(BridgeStop, TheClientIdIsAToken) {
  EXPECT_EQ(ReadStop(R"({"client":"app-1.x_Y"})"), std::optional<std::string>("app-1.x_Y"));
  EXPECT_EQ(ReadStop(R"({"client":"a","more":1})"), std::optional<std::string>("a"));
  EXPECT_FALSE(ReadStop(R"({"client":""})"));
  EXPECT_FALSE(ReadStop(R"({"client":"a/b"})"));
  EXPECT_FALSE(ReadStop(R"({"client":"a+"})"));
  EXPECT_FALSE(ReadStop(R"({"client":1})"));
  EXPECT_FALSE(ReadStop(R"(["a"])"));
  EXPECT_FALSE(ReadStop("garbage"));
  EXPECT_FALSE(ReadStop("{\"client\":\"" + std::string(65, 'a') + "\"}"));
  EXPECT_EQ(ReadStop("{\"client\":\"" + std::string(64, 'a') + "\"}"), std::optional<std::string>(std::string(64, 'a')));
}

TEST_F(Core, EveryStopGoesToTheSafetyNodeAlsoWithoutAValidId) {
  core_.OnMqtt("mowbite/stop", R"({"client":"app1"})", false);
  core_.OnMqtt("mowbite/stop", "", false);
  core_.OnMqtt("mowbite/stop", R"({"client":"a/b"})", false);
  const Outbox out = core_.Take();
  EXPECT_EQ(out.stops, (std::vector<std::string>{"app1", "", ""}));
  EXPECT_TRUE(out.mqtt.empty());
}

TEST_F(Core, AStoppedOrAtRestAnswerGoesToTheClientAndTheFirstLatchIsOneEvent) {
  core_.OnStopAnswer("app1", StopAnswer{true, false, true, "a job of the logic runs"}, 1700000000.5);
  Outbox out = core_.Take();
  const MqttMessage* reply = Find(out, "mowbite/stop/response/app1");
  ASSERT_TRUE(reply);
  EXPECT_FALSE(reply->retain);
  EXPECT_EQ(Json::parse(reply->payload), (Json{{"stopped", true}, {"t", 1700000000.5}}));
  const MqttMessage* event = Find(out, "events/json");
  ASSERT_TRUE(event);
  const Json e = Json::parse(event->payload);
  EXPECT_EQ(e["type"], "REMOTE_STOP");
  // The client id is the key to its answers: never in an event others read.
  EXPECT_EQ(e["client"], "");
  EXPECT_EQ(event->payload.find("app1"), std::string::npos);
  EXPECT_TRUE(mowbite_api::CheckEvent("REMOTE_STOP", e, false).empty());
  // A stop of a latch there already: the answer, no event.
  core_.OnStopAnswer("app2", StopAnswer{true, false, false, ""}, 1700000001.0);
  out = core_.Take();
  EXPECT_TRUE(Find(out, "mowbite/stop/response/app2"));
  EXPECT_FALSE(Find(out, "events/json"));
  core_.OnStopAnswer("app3", StopAnswer{false, true, false, ""}, 1700000002.0);
  out = core_.Take();
  reply = Find(out, "mowbite/stop/response/app3");
  ASSERT_TRUE(reply);
  EXPECT_EQ(Json::parse(reply->payload), (Json{{"stopped", false}, {"at_rest", true}, {"t", 1700000002.0}}));
  EXPECT_FALSE(Find(out, "events/json"));
}

// A start on its way when the stop found the mower at rest: mowbite_safety latches it after the answer.
TEST_F(Core, ALatchRightAfterAnAnswerAtRestIsOneEvent) {
  constexpr std::uint32_t kRemoteStop = 1u << 24;
  const auto events = [this] {
    int count = 0;
    for (const auto& message : core_.Take().mqtt) count += message.topic == "events/json";
    return count;
  };
  core_.OnReasonChange(0, kRemoteStop, 1.0);
  core_.OnReasonChange(kRemoteStop, 0, 1.0);
  EXPECT_EQ(events(), 0);
  core_.OnStopAnswer("app1", StopAnswer{false, true, false, ""}, 1.0);
  core_.OnReasonChange(0, 1, 2.0);
  EXPECT_EQ(events(), 0);
  core_.OnReasonChange(1, 1 | kRemoteStop, 2.0);
  EXPECT_EQ(events(), 1);
  core_.OnReasonChange(1 | kRemoteStop, 0, 3.0);
  core_.OnReasonChange(0, kRemoteStop, 3.0);
  EXPECT_EQ(events(), 0);
  // A stop that latched has its event already.
  core_.OnStopAnswer("app1", StopAnswer{false, true, false, ""}, 4.0);
  core_.OnStopAnswer("app1", StopAnswer{true, false, true, "the follower drives"}, 4.0);
  EXPECT_EQ(events(), 1);
  core_.OnReasonChange(0, kRemoteStop, 4.0);
  EXPECT_EQ(events(), 0);
  core_.OnReasonChange(kRemoteStop, 0, 5.0);
  // The same with its latch here before its answer.
  core_.OnStopAnswer("app1", StopAnswer{false, true, false, ""}, 5.0);
  core_.OnReasonChange(0, kRemoteStop, 5.0);
  core_.OnStopAnswer("app1", StopAnswer{true, false, true, "the wheels are not proven at rest"}, 5.0);
  EXPECT_EQ(events(), 1);
  // The next latch has its own.
  core_.OnReasonChange(kRemoteStop, 0, 6.0);
  core_.OnReasonChange(0, kRemoteStop, 6.0);
  core_.OnStopAnswer("app1", StopAnswer{true, false, true, "the follower drives"}, 6.0);
  EXPECT_EQ(events(), 1);
}

TEST_F(Core, AStopWithoutConfirmationIsOnlyLogged) {
  core_.OnStopAnswer("app1", std::nullopt, 1.0);
  core_.OnStopAnswer("app2", StopAnswer{false, false, true, "hw/status does not show the latch"}, 2.0);
  const Outbox out = core_.Take();
  EXPECT_TRUE(out.mqtt.empty());
  ASSERT_EQ(out.logs.size(), 2u);
  for (const auto& log : out.logs) EXPECT_EQ(log.text.find("app"), std::string::npos) << log.text;
  EXPECT_EQ(out.logs[1].level, kLogError);
  EXPECT_NE(out.logs[1].text.find("hw/status does not show the latch"), std::string::npos);
}

TEST_F(Core, AFirstStopWithoutIdIsAnEventWithoutAnswer) {
  core_.OnStopAnswer("", StopAnswer{true, false, true, "the follower drives"}, 3.0);
  const Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(out.mqtt[0].topic, "events/json");
}

TEST_F(Core, AtMostSixteenStopsWaitForTheSafetyNode) {
  for (std::size_t i = 0; i < kMaxOpenStops + 5; ++i) core_.OnMqtt("mowbite/stop", R"({"client":"c"})", false);
  Outbox out = core_.Take();
  EXPECT_EQ(out.stops.size(), kMaxOpenStops);
  ASSERT_EQ(out.logs.size(), 1u);
  EXPECT_NE(out.logs[0].text.find("1 stop(s) dropped"), std::string::npos) << out.logs[0].text;
  core_.OnStopAnswer("c", std::nullopt, 1.0);
  core_.Take();
  core_.OnMqtt("mowbite/stop", R"({"client":"c"})", false);
  EXPECT_EQ(core_.Take().stops.size(), 1u);
}

namespace {

// The status of the login as mowbite-host keeps it: a password set, these calls only in the box.
const std::string kLoginSet = R"({"schema":1,"state":"set","confirm":["ntrip.set","notify.set","host.ssh"]})";

}  // namespace

TEST_F(Core, WithAPasswordTheCallsOfTheBoxAreRefusedOutside) {
  core_.OnRpcMethods("mowbite_ntrip", {"ntrip.set", "ntrip.get"});
  core_.OnMqtt("mowbite/auth/status", kLoginSet, true);
  core_.Take();
  const Json refused = Call(core_, "ntrip.set", Json{{"password", "secret"}}, "n1");
  EXPECT_EQ(refused["error"]["code"], kConfirmNeeded);
  EXPECT_EQ(refused["error"]["data"]["reason"], "AUTH_CONFIRM_NEEDED");
  EXPECT_EQ(refused["error"]["data"]["event"], "REQUEST_REFUSED");
  EXPECT_TRUE(core_.Take().requests.empty());
  // Not in the list: as always.
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"ntrip.get","id":"g"})", false);
  EXPECT_EQ(core_.Take().requests.size(), 1u);
  // From the host, confirmed: to the node.
  core_.OnMqtt("mowbite/host/confirmed", R"({"jsonrpc":"2.0","method":"ntrip.set","params":{"password":"s"},"id":"h"})",
               false, {std::string("rpc/response/mowbite-host-1"), std::nullopt});
  const Outbox out = core_.Take();
  ASSERT_EQ(out.requests.size(), 1u);
  EXPECT_EQ(out.requests[0].method, "ntrip.set");
  EXPECT_TRUE(out.mqtt.empty());
}

TEST_F(Core, WithoutAPasswordNothingIsRefused) {
  core_.OnRpcMethods("mowbite_ntrip", {"ntrip.set"});
  for (const char* status : {R"({"schema":1,"state":"unset","confirm":["ntrip.set"]})",
                             R"({"schema":1,"state":"open","confirm":["ntrip.set"]})", "", "{broken"}) {
    core_.OnMqtt("mowbite/auth/status", kLoginSet, true);
    core_.OnMqtt("mowbite/auth/status", status, true);
    core_.Take();
    core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"ntrip.set","id":"s"})", false);
    const Outbox out = core_.Take();
    EXPECT_EQ(out.requests.size(), 1u) << status;
    EXPECT_TRUE(out.mqtt.empty()) << status;
  }
}

TEST_F(Core, TheLoginIsArmedInEveryStateButOpen) {
  EXPECT_FALSE(core_.login_armed());
  for (const char* status : {R"({"schema":1,"state":"unset"})", R"({"schema":1,"state":"set"})",
                             R"({"schema":1,"state":"later"})"}) {
    core_.OnMqtt("mowbite/auth/status", status, true);
    EXPECT_TRUE(core_.login_armed()) << status;
  }
  for (const char* status : {R"({"schema":1,"state":"open"})", R"({"schema":1,"state":7})", R"({"schema":1})",
                             R"(["set"])", "", "{broken"}) {
    core_.OnMqtt("mowbite/auth/status", kLoginSet, true);
    core_.OnMqtt("mowbite/auth/status", status, true);
    EXPECT_FALSE(core_.login_armed()) << status;
  }
}

TEST_F(Core, TheHostRefusesItsOwnMethodsTheBridgeStaysSilent) {
  core_.OnMqtt("mowbite/host/status", R"({"schema":1,"online":true,"methods":["host.ssh"]})", true);
  core_.OnMqtt("mowbite/auth/status", kLoginSet, true);
  core_.Take();
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"host.ssh","id":"s"})", false);
  const Outbox out = core_.Take();
  EXPECT_TRUE(out.mqtt.empty());
  EXPECT_TRUE(out.requests.empty());
}

TEST_F(Core, NotifyAnswersOutsideTheBoxHoldBackTopicAndPhones) {
  core_.OnRpcMethods("mowbite_net", {"notify.get", "notify.snooze"});
  core_.OnMqtt("mowbite/auth/status", kLoginSet, true);
  core_.Take();
  const std::string full = R"({"enabled":true,"topic":"secret-topic","pushes":["https://push/a","https://push/b"],
      "sms":[{"number":"+490000000001","name":"A"}],"snooze":0,
      "sealed":["https://push/a"],"telegram":{"bot":"secret_bot","chat":"Owner","until":null}})";
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"notify.get","id":"o"})", false);
  std::string id = core_.Take().requests.at(0).id;
  core_.OnRpcResponse(id, full);
  Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  const Json outside = Json::parse(out.mqtt[0].payload)["result"];
  EXPECT_FALSE(outside.contains("topic"));
  EXPECT_FALSE(outside.contains("pushes"));
  EXPECT_EQ(outside["has_topic"], true);
  EXPECT_EQ(outside["push_count"], 2);
  EXPECT_FALSE(outside.contains("sms"));
  EXPECT_EQ(outside["sms_count"], 1);
  EXPECT_EQ(outside["has_telegram"], true);
  EXPECT_FALSE(outside.contains("telegram") || outside.contains("sealed"));
  EXPECT_EQ(out.mqtt[0].payload.find("secret"), std::string::npos);
  EXPECT_EQ(out.mqtt[0].payload.find("https://push"), std::string::npos);
  EXPECT_EQ(out.mqtt[0].payload.find("+490000000001"), std::string::npos);
  // Without an id as well.
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"notify.get"})", false);
  id = core_.Take().requests.at(0).id;
  core_.OnRpcResponse(id, full);
  out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_TRUE(Json::parse(out.mqtt[0].payload)["id"].is_null());
  EXPECT_EQ(out.mqtt[0].payload.find("secret-topic"), std::string::npos);
  // Confirmed by the host: all of it.
  core_.OnMqtt("mowbite/host/confirmed", R"({"jsonrpc":"2.0","method":"notify.get","id":"i"})", false,
               {std::string("rpc/response/mowbite-host-1"), std::nullopt});
  id = core_.Take().requests.at(0).id;
  core_.OnRpcResponse(id, full);
  out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(out.mqtt[0].topic, "rpc/response/mowbite-host-1");
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["result"]["topic"], "secret-topic");
  // No password: all of it, as before.
  core_.OnMqtt("mowbite/auth/status", R"({"schema":1,"state":"unset"})", true);
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"notify.snooze","id":"z"})", false);
  id = core_.Take().requests.at(0).id;
  core_.OnRpcResponse(id, full);
  EXPECT_EQ(Json::parse(core_.Take().mqtt.at(0).payload)["result"]["topic"], "secret-topic");
}

TEST_F(Core, TheWayOfNtripFromTheHost) {
  EXPECT_FALSE(core_.Take().host_route);
  // Retained by the host: taken also as kept by the broker.
  core_.OnMqtt("mowbite/host/route", R"({"interface":"usb0"})", true);
  EXPECT_EQ(core_.Take().host_route, std::optional<std::string>("usb0"));
  for (const char* none : {R"({"interface":null})", R"({"interface":"usb0; reboot"})", R"({"interface":""})",
                           R"({"interface":"abcdefghijklmnop"})", R"({"interface":5})", "{broken", "[]"}) {
    core_.OnMqtt("mowbite/host/route", none, true);
    EXPECT_EQ(core_.Take().host_route, std::optional<std::string>("")) << none;
  }
}

TEST_F(Core, TheMobileConnectionFromTheHost) {
  EXPECT_FALSE(core_.Take().host_cellular);
  core_.OnMqtt("mowbite/host/cellular", R"({"route":true,"live_cellular":false,"mode":"always"})", true);
  EXPECT_EQ(core_.Take().host_cellular, std::optional<std::string>(R"({"route":true,"live_cellular":false})"));
  core_.OnMqtt("mowbite/host/cellular", R"({"route":true,"live_cellular":true})", true);
  EXPECT_EQ(core_.Take().host_cellular, std::optional<std::string>(R"({"route":true,"live_cellular":true})"));
  for (const char* other : {R"({"route":"true"})", R"({"route":1})", "{broken", "[]", "null"}) {
    core_.OnMqtt("mowbite/host/cellular", other, true);
    EXPECT_EQ(core_.Take().host_cellular, std::optional<std::string>(R"({"route":false,"live_cellular":false})"))
        << other;
  }
}

TEST(BridgeCoreAppAccess, TellsTheNodesConnectionLoginAndAccountsTakenBack) {
  BridgeCore core(BridgeConfig{"1.2.3", "{}"});
  EXPECT_FALSE(core.Take().app_access);
  core.Connected();
  EXPECT_EQ(core.Take().app_access, std::optional<std::string>(R"({"online":true,"login":false,"revoked":[]})"));
  core.OnMqtt("mowbite/auth/status", R"({"state":"set"})", true);
  EXPECT_EQ(core.Take().app_access, std::optional<std::string>(R"({"online":true,"login":true,"revoked":[]})"));
  // Only a change is sent.
  core.OnMqtt("mowbite/auth/status", R"({"state":"set","confirm":[]})", true);
  EXPECT_FALSE(core.Take().app_access);
  const auto revoke = [&](const std::string& id, const std::string& kind) {
    core.OnMqtt("mowbite/host/event",
                R"({"type":"AUTH_DEVICE_REVOKED","severity":"info","resume":"auto","device_id":")" + id +
                    R"(","kind":")" + kind + R"(","name":"Phone"})",
                false);
  };
  revoke("abcdefghij", "device");
  EXPECT_EQ(core.Take().app_access,
            std::optional<std::string>(R"({"online":true,"login":true,"revoked":["d-abcdefghij"]})"));
  // Home Assistant has no branch of the app.
  revoke("klmnopqrst", "ha");
  EXPECT_FALSE(core.Take().app_access);
  for (int i = 0; i < 20; ++i) revoke("a00000000" + std::to_string(i % 10), "device");
  const Json access = Json::parse(*core.Take().app_access);
  EXPECT_EQ(access["revoked"].size(), kMaxRevoked);
  EXPECT_EQ(access["revoked"].back(), "d-a000000009");
  core.OnMqtt("mowbite/auth/status", R"({"state":"open"})", true);
  EXPECT_EQ(Json::parse(*core.Take().app_access)["login"], false);
  core.ConnectionLost();
  EXPECT_EQ(Json::parse(*core.Take().app_access)["online"], false);
}

TEST_F(Core, TheNodesLearnWhenNothingIsLeftToInstall) {
  const auto told = [this](const char* status) {
    core_.OnMqtt("mowbite/host/status", status, true);
    return core_.Take().host_updated;
  };
  // Not known, or a host from before, is not updated.
  EXPECT_EQ(told(R"({"online":true,"updates_open":null})"), std::optional<bool>(false));
  EXPECT_EQ(told(R"({"online":true})"), std::nullopt);
  EXPECT_EQ(told(R"({"online":true,"updates_open":false})"), std::optional<bool>(true));
  EXPECT_EQ(told(R"({"online":true,"updates_open":false})"), std::nullopt);
  EXPECT_EQ(told(R"({"online":true,"updates_open":true})"), std::optional<bool>(false));
}

TEST_F(Core, EventsOfTheLoginComeFromTheHost) {
  core_.OnMqtt("mowbite/host/event",
               R"({"type":"AUTH_DEVICE_ADDED","severity":"info","resume":"auto","device_id":"abcdefghij",)"
               R"("kind":"device","name":"Phone"})",
               false);
  Outbox out = core_.Take();
  const MqttMessage* event = Find(out, "events/json");
  ASSERT_TRUE(event);
  const Json e = Json::parse(event->payload);
  EXPECT_EQ(e["type"], "AUTH_DEVICE_ADDED");
  EXPECT_TRUE(e.contains("id"));
  EXPECT_TRUE(e.contains("t"));
  EXPECT_TRUE(mowbite_api::CheckEvent("AUTH_DEVICE_ADDED", e, false).empty());
  // The nodes get the same: the pushes tell of the host too.
  EXPECT_EQ(out.host_events, std::vector<std::string>{event->payload});
  // None the catalog gives to another emitter, none it does not know, nothing retained.
  for (const char* other : {R"({"type":"REMOTE_STOP","severity":"warning","resume":"user"})",
                            R"({"type":"AUTH_SOMETHING"})", R"({"severity":"info"})", "{broken"}) {
    core_.OnMqtt("mowbite/host/event", other, false);
    out = core_.Take();
    EXPECT_FALSE(Find(out, "events/json")) << other;
    EXPECT_TRUE(out.host_events.empty()) << other;
  }
  core_.OnMqtt("mowbite/host/event", R"({"type":"AUTH_DISARMED","severity":"warning","resume":"auto"})", true);
  EXPECT_FALSE(Find(core_.Take(), "events/json"));
}

namespace {

// The login with a password from a host that writes the rights of the app's branches.
const std::string kLoginWithBranches = R"({"schema":1,"state":"set","confirm":[],"app_rpc":true})";
const std::string kBranch = "rpc/app/d-abcdefghij";

// Everything sent on these topics, by topic.
std::map<std::string, Json> Sent(const Outbox& out) {
  std::map<std::string, Json> sent;
  for (const auto& m : out.mqtt) sent[m.topic] = Json::parse(m.payload);
  return sent;
}

}  // namespace

TEST(BridgeAppBranch, TheAccountComesOnlyFromATopicOfItsForm) {
  EXPECT_EQ(AppAccount("rpc/app/d-abcdefghij/request"), "d-abcdefghij");
  EXPECT_EQ(AppAccount("rpc/app/d-0123456789/request"), "d-0123456789");
  for (const char* topic :
       {"rpc/app/ha-abcdefghi/request", "rpc/app/d-ABCDEFGHIJ/request", "rpc/app/d-abcdefghi/request",
        "rpc/app/d-abcdefghijk/request", "rpc/app/d-abcdefghij/response", "rpc/app/d-abcdefghij/request/x",
        "rpc/app/x-abcdefghij/request", "rpc/app/d-abcde/ghij/request", "rpc/request", "rpc/app/+/request"}) {
    EXPECT_FALSE(AppAccount(topic)) << topic;
  }
}

TEST_F(Core, TheAppMethodsGoOnlyOverTheBranchOfTheirAccount) {
  core_.OnRpcMethods("mowbite_sound", {"sound.play"}, "", {"talk.start"});
  core_.OnMqtt("mowbite/auth/status", kLoginWithBranches, true);
  core_.Take();
  const Json methods = Call(core_, "rpc.methods")["result"];
  EXPECT_NE(std::find(methods.begin(), methods.end(), "sound.play"), methods.end());
  EXPECT_EQ(std::find(methods.begin(), methods.end(), "talk.start"), methods.end());
  EXPECT_EQ(Call(core_, "rpc.app_methods")["result"], Json({"talk.start"}));

  // On the branch: to the node with the account and the client of the response topic, the answer back there.
  core_.OnMqtt(kBranch + "/request", R"({"jsonrpc":"2.0","method":"talk.start","id":"t1"})", false,
               To(kBranch + "/response/app-1", "c1"));
  Outbox out = core_.Take();
  ASSERT_EQ(out.requests.size(), 1u);
  EXPECT_EQ(out.requests[0].method, "talk.start");
  EXPECT_EQ(out.requests[0].client, "app-1");
  EXPECT_EQ(out.requests[0].account, "d-abcdefghij");
  core_.OnRpcResponse(out.requests[0].id, R"({"url":"u"})");
  out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(out.mqtt[0].topic, kBranch + "/response/app-1");
  EXPECT_EQ(out.mqtt[0].correlation, "c1");
  EXPECT_EQ(Json::parse(out.mqtt[0].payload)["id"], "t1");

  // Over rpc/request: refused before the node sees it.
  const Json refused = Call(core_, "talk.start", nullptr, "t2");
  EXPECT_EQ(refused["error"]["code"], kInvalidRequest);
  EXPECT_EQ(refused["error"]["data"]["event"], "REQUEST_REFUSED");
  EXPECT_EQ(refused["error"]["data"]["reason"], "NOT_APP");
  EXPECT_TRUE(mowbite_api::Schema()["x-reasons"]["REQUEST_REFUSED"].contains("NOT_APP"));
  // Also from the box of the host.
  core_.OnMqtt("mowbite/host/confirmed", R"({"jsonrpc":"2.0","method":"talk.start","id":"h"})", false,
               To("rpc/response/mowbite-host-1"));
  out = core_.Take();
  EXPECT_TRUE(out.requests.empty());
  EXPECT_EQ(Sent(out)["rpc/response/mowbite-host-1"]["error"]["data"]["reason"], "NOT_APP");

  // Every other method stays off the branch; without a response topic the answer goes to the branch itself.
  core_.OnMqtt(kBranch + "/request", R"({"jsonrpc":"2.0","method":"sound.play","id":"s"})", false);
  out = core_.Take();
  EXPECT_TRUE(out.requests.empty());
  EXPECT_EQ(Sent(out)[kBranch + "/response"]["error"]["code"], kMethodNotFound);
  core_.OnMqtt(kBranch + "/request", R"({"jsonrpc":"2.0","method":"rpc.methods","id":"m"})", false);
  EXPECT_EQ(Sent(core_.Take())[kBranch + "/response"]["error"]["code"], kMethodNotFound);

  // Calls over rpc/request carry the client of their response topic and no account.
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"sound.play","id":"p"})", false, To("rpc/response/app-1"));
  out = core_.Take();
  ASSERT_EQ(out.requests.size(), 1u);
  EXPECT_EQ(out.requests[0].client, "app-1");
  EXPECT_EQ(out.requests[0].account, "");
}

TEST_F(Core, TheAnswerOfABranchStaysOnIt) {
  core_.OnRpcMethods("mowbite_sound", {}, "", {"talk.start"});
  core_.OnMqtt("mowbite/auth/status", kLoginWithBranches, true);
  core_.Take();
  for (const char* topic : {"rpc/response/app-1", "rpc/app/d-zzzzzzzzzz/response/app-1", "rpc/app/d-abcdefghij/response",
                            "rpc/app/d-abcdefghij/response/", "rpc/app/d-abcdefghij/response/a/b", "map/json"}) {
    core_.OnMqtt(kBranch + "/request", R"({"jsonrpc":"2.0","method":"talk.start","id":"t"})", false, To(topic));
    const Outbox out = core_.Take();
    EXPECT_TRUE(out.requests.empty()) << topic;
    ASSERT_EQ(out.mqtt.size(), 1u) << topic;
    EXPECT_EQ(out.mqtt[0].topic, kBranch + "/response") << topic;
    EXPECT_EQ(Json::parse(out.mqtt[0].payload)["error"]["data"]["reason"], "RESPONSE_TOPIC") << topic;
  }
}

TEST_F(Core, TheBranchTakesNothingWithoutAPassword) {
  core_.OnRpcMethods("mowbite_sound", {}, "", {"talk.start"});
  const std::string request = R"({"jsonrpc":"2.0","method":"talk.start","id":"t"})";
  // Open (anyone may write anywhere) and armed without a password.
  for (const char* status : {R"({"state":"open","app_rpc":true})", R"({"state":"unset","app_rpc":true})"}) {
    core_.OnMqtt("mowbite/auth/status", status, true);
    core_.Take();
    core_.OnMqtt(kBranch + "/request", request, false, To(kBranch + "/response/app-1"));
    const Outbox out = core_.Take();
    EXPECT_TRUE(out.requests.empty()) << status;
    const Json refused = Sent(out)[kBranch + "/response/app-1"];
    EXPECT_EQ(refused["error"]["data"]["reason"], "LOGIN_OPEN") << status;
    EXPECT_TRUE(mowbite_api::Schema()["x-reasons"]["REQUEST_REFUSED"].contains("LOGIN_OPEN"));
  }
  // New OS, old host: a status without app_rpc, no branch; the ACL of that host lets no request there anyway. The
  // same before the first status.
  core_.OnMqtt("mowbite/auth/status", kLoginSet, true);
  core_.Take();
  core_.OnMqtt(kBranch + "/request", request, false, To(kBranch + "/response/app-1"));
  Outbox old = core_.Take();
  EXPECT_TRUE(old.requests.empty());
  EXPECT_TRUE(old.mqtt.empty());
  EXPECT_EQ(Call(core_, "rpc.app_methods")["result"], Json::array());
  // A retained request and other topics under rpc/app are never taken.
  core_.OnMqtt("mowbite/auth/status", kLoginWithBranches, true);
  core_.Take();
  core_.OnMqtt(kBranch + "/request", request, true);
  core_.OnMqtt("rpc/app/ha-abcdefghi/request", request, false);
  core_.OnMqtt("rpc/app/d-abcdefghij/other", request, false);
  const Outbox out = core_.Take();
  EXPECT_TRUE(out.requests.empty());
  EXPECT_TRUE(out.mqtt.empty());
}

TEST(BridgeRemote, TheClientComesOnlyFromATopicOfItsForm) {
  EXPECT_EQ(RemoteClient("rpc/remote/app-1/request"), "app-1");
  EXPECT_EQ(RemoteClient("rpc/remote/d-abcdefghij/request"), "d-abcdefghij");
  for (const std::string& topic : {std::string("rpc/remote//request"), std::string("rpc/remote/request"),
                                   std::string("rpc/remote/a/b/request"), std::string("rpc/remote/+/request"),
                                   std::string("rpc/remote/a b/request"), std::string("rpc/remote/app-1/response"),
                                   std::string("rpc/remote/app-1/request/x"), std::string("rpc/request"),
                                   "rpc/remote/" + std::string(65, 'a') + "/request"}) {
    EXPECT_FALSE(RemoteClient(topic)) << topic;
  }
}

// From away the answer stays on the branch of its client, and the node learns where the call came from.
TEST_F(Core, ACallFromAwayGoesToTheNodeAsOne) {
  core_.OnRpcMethods("mowbite_logic", {"mowing.start"}, "");
  for (const char* status : {"", R"({"state":"open"})", kLoginSet.c_str(), kLoginWithBranches.c_str()}) {
    if (*status) core_.OnMqtt("mowbite/auth/status", status, true);
    core_.Take();
    core_.OnMqtt("rpc/remote/app-1/request", R"({"jsonrpc":"2.0","method":"mowing.start","id":7})", false,
                 To("rpc/remote/app-1/response/t1", "c1"));
    Outbox out = core_.Take();
    ASSERT_EQ(out.requests.size(), 1u) << status;
    EXPECT_TRUE(out.requests[0].remote);
    EXPECT_EQ(out.requests[0].client, "t1");
    EXPECT_EQ(out.requests[0].account, "");
    core_.OnRpcResponse(out.requests[0].id, R"({"state":"IDLE"})");
    out = core_.Take();
    ASSERT_EQ(out.mqtt.size(), 1u);
    EXPECT_EQ(out.mqtt[0].topic, "rpc/remote/app-1/response/t1");
    EXPECT_EQ(out.mqtt[0].correlation, "c1");
    EXPECT_EQ(Json::parse(out.mqtt[0].payload)["id"], 7);
  }
  // Without a response topic to the client's own, never to rpc/response.
  core_.OnMqtt("rpc/remote/app-1/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":8})", false);
  EXPECT_EQ(Sent(core_.Take()).count("rpc/remote/app-1/response"), 1u);
  // From home nothing is from away.
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"mowing.start","id":9})", false);
  EXPECT_FALSE(core_.Take().requests.at(0).remote);
}

TEST_F(Core, FromAwayNoAnswerGoesAnywhereElse) {
  for (const char* topic : {"rpc/response/app-1", "rpc/remote/app-2/response/t1", "rpc/app/app-1/response/t1",
                            "rpc/remote/app-1/response/", "rpc/remote/app-1/response/a/b", "map/json"}) {
    core_.OnMqtt("rpc/remote/app-1/request", R"({"jsonrpc":"2.0","method":"rpc.ping","id":1})", false, To(topic));
    const auto sent = Sent(core_.Take());
    ASSERT_EQ(sent.size(), 1u) << topic;
    EXPECT_EQ(sent.begin()->first, "rpc/remote/app-1/response") << topic;
    EXPECT_EQ(sent.begin()->second["error"]["data"]["reason"], "RESPONSE_TOPIC") << topic;
  }
}

// The host answers firmware.*, host.* and update.* itself: the bridge stays silent for each and lists it.
TEST_F(Core, KnowsEveryMethodOfTheHost) {
  std::vector<std::string> own;
  for (const auto& method : mowbite_api::Methods()) {
    if (method.node == "mowbite_host") own.push_back(method.name);
  }
  core_.OnMqtt("mowbite/host/status", Json{{"online", true}, {"methods", own}}.dump(), true);
  core_.Take();
  for (const auto& name : own) {
    const Json request = {{"jsonrpc", "2.0"}, {"method", name}, {"id", 1}};
    core_.OnMqtt("rpc/request", request.dump(), false);
    EXPECT_TRUE(Sent(core_.Take()).empty()) << name;
  }
}

// Each method of the catalog, whoever answers it and however the login stands.
TEST_F(Core, FromAwayWhatNeedsSomeoneAtTheMowerIsRefused) {
  std::vector<std::string> nodes, host;
  for (const auto& command : mowbite_api::Commands()) nodes.push_back(command.name);
  for (const auto& method : mowbite_api::Methods()) {
    if (method.node == "mowbite_bridge") continue;
    (method.node == "mowbite_host" ? host : nodes).push_back(method.name);
  }
  core_.OnRpcMethods("nodes", nodes, "");
  core_.OnMqtt("mowbite/host/status", Json{{"online", true}, {"methods", host}}.dump(), true);
  int refused = 0;
  for (const char* status : {R"({"state":"open"})", kLoginWithBranches.c_str()}) {
    core_.OnMqtt("mowbite/auth/status", status, true);
    core_.Take();
    for (const auto* names : {&nodes, &host}) {
      for (const auto& name : *names) {
        const Json request = {{"jsonrpc", "2.0"}, {"method", name}, {"id", 1}};
        core_.OnMqtt("rpc/remote/d-abcdefghij/request", request.dump(), false);
        const Outbox out = core_.Take();
        if (!mowbite_api::HomeOnly(name)) {
          EXPECT_EQ(out.requests.size() + out.mqtt.size(), 1u) << name;
          for (const auto& [topic, answer] : Sent(out)) EXPECT_FALSE(answer.contains("error")) << name << answer;
          continue;
        }
        ++refused;
        EXPECT_TRUE(out.requests.empty()) << name;
        const auto sent = Sent(out);
        ASSERT_EQ(sent.size(), 1u) << name;
        const Json& error = sent.at("rpc/remote/d-abcdefghij/response")["error"];
        EXPECT_EQ(error["code"], kInvalidRequest);
        EXPECT_EQ(error["data"]["event"], "REQUEST_REFUSED");
        EXPECT_EQ(error["data"]["reason"], "HOME_ONLY") << name;
      }
    }
  }
  EXPECT_EQ(refused, 2 * 19);
  EXPECT_TRUE(mowbite_api::Schema()["x-reasons"]["REQUEST_REFUSED"].contains("HOME_ONLY"));
}

namespace {

// A command as the app sends it with the mark it got, on this topic.
Outbox Marked(BridgeCore& core, const std::string& method, const Json& mark, const std::string& topic = "rpc/request") {
  core.Take();
  const Json request = {{"jsonrpc", "2.0"}, {"method", method}, {"id", "m"}, {"params", {{"a", 1}, {"mark", mark}}}};
  core.OnMqtt(topic, request.dump(), false);
  return core.Take();
}

// The error answered there, an empty object without an answer.
Json ErrorOn(const Outbox& out, const std::string& topic = "rpc/response") {
  const MqttMessage* answer = Find(out, topic);
  return answer ? Json::parse(answer->payload).value("error", Json::object()) : Json::object();
}

// Gives this state to the core and returns the mark it went out with.
std::string MarkOf(BridgeCore& core, uint32_t latch_count) {
  core.Take();
  RobotStateView state;
  state.latch_count = latch_count;
  core.OnRobotState(state);
  const Outbox out = core.Take();
  return Json::parse(Find(out, "robot_state/json")->payload).at("mark").get<std::string>();
}

const std::vector<std::string> kMarked = {"calibration.start", "docking.start",  "docking.test", "emergency.reset",
                                          "manual_mowing.blade_on", "mowing.continue", "mowing.start",
                                          "setup.answer",      "setup.start",    "undocking.start"};

}  // namespace

// What sets wheels or blade going or releases the emergency is refused once its mark is over 10 s old, on every way;
// with a younger one it goes on without the mark and with the latch_count of that state.
TEST_F(Timed, AStartThatCameTooLateIsNotCarriedOut) {
  core_.OnRpcMethods("logic", kMarked, "");
  for (const std::string& method : kMarked) {
    now_ += 100;
    const std::string mark = MarkOf(core_, 5);
    now_ += 9.9;
    MarkOf(core_, 6);
    Outbox out = Marked(core_, method, mark);
    ASSERT_EQ(out.requests.size(), 1u) << method;
    EXPECT_EQ(out.requests[0].params, R"({"a":1})");
    EXPECT_EQ(out.requests[0].latch_count, 5u);
    EXPECT_TRUE(out.mqtt.empty());
    core_.OnRpcResponse(out.requests[0].id, "{}");
    now_ += 0.6;
    out = Marked(core_, method, mark);
    EXPECT_TRUE(out.requests.empty()) << method;
    Json error = ErrorOn(out);
    EXPECT_EQ(error["code"], kInvalidRequest);
    Json data = error["data"];
    EXPECT_EQ(data["event"], "REQUEST_REFUSED");
    EXPECT_EQ(data["reason"], "COMMAND_LATE");
    EXPECT_EQ(data["cause"], "age");
    EXPECT_EQ(data["age_s"], 10.5);
    EXPECT_EQ(data["limit_s"], 10);
  }
  // From away as well.
  const std::string mark = MarkOf(core_, 1);
  now_ += 11;
  const Outbox out = Marked(core_, "mowing.start", mark, "rpc/remote/app-1/request");
  EXPECT_TRUE(out.requests.empty());
  EXPECT_EQ(ErrorOn(out, "rpc/remote/app-1/response")["data"]["reason"], "COMMAND_LATE");
}

// After a restart of the OS the command the client still sends again does nothing.
TEST_F(Timed, AMarkOfAnEarlierRunIsRefused) {
  core_.OnRpcMethods("logic", {"mowing.start"}, "");
  BridgeCore before(BridgeConfig{"1.2.3", "{}", "", [this] { return now_; }});
  before.Connected();
  const std::string old = MarkOf(before, 0);
  MarkOf(core_, 0);
  const Outbox out = Marked(core_, "mowing.start", old);
  EXPECT_TRUE(out.requests.empty());
  Json data = ErrorOn(out)["data"];
  EXPECT_EQ(data["reason"], "COMMAND_LATE");
  EXPECT_EQ(data["cause"], "restart");
  EXPECT_FALSE(data.contains("age_s"));
  // A mark that is no text is a mistake of the client.
  for (const Json& mark : {Json(5), Json(), Json::array()}) {
    const Outbox wrong = Marked(core_, "mowing.start", mark);
    EXPECT_TRUE(wrong.requests.empty());
    EXPECT_EQ(ErrorOn(wrong)["code"], kInvalidParams);
  }
}

// What stops, pauses or ends something goes at any age; a command without a mark goes as before, also without a state.
TEST_F(Timed, StopsAndCommandsWithoutAMarkGoAtAnyAge) {
  const std::vector<std::string> ends = {"mowing.pause",       "mowing.abort",      "docking.abort",
                                         "undocking.abort",    "calibration.abort", "manual_mowing.stop",
                                         "manual_mowing.blade_off", "setup.abort",  "recording.exit"};
  core_.OnRpcMethods("logic", ends, "");
  core_.OnRpcMethods("other", kMarked, "");
  const std::string mark = MarkOf(core_, 1);
  now_ += 1000;
  for (const std::string& method : ends) {
    const Outbox out = Marked(core_, method, mark);
    ASSERT_EQ(out.requests.size(), 1u) << method;
    EXPECT_FALSE(out.requests[0].latch_count) << method;
  }
  for (const std::string& method : kMarked) {
    core_.OnMqtt("rpc/request", Json{{"jsonrpc", "2.0"}, {"method", method}, {"id", "n"}}.dump(), false);
    const Outbox out = core_.Take();
    ASSERT_EQ(out.requests.size(), 1u) << method;
    EXPECT_FALSE(out.requests[0].latch_count) << method;
  }
  core_.OnMqtt("action", "mower_logic:idle/start_mowing", false);
  EXPECT_EQ(core_.Take().actions.size(), 1u);
}

// A flood of them is one line a minute.
TEST_F(Timed, LateCommandsAreOneLineAMinute) {
  core_.OnRpcMethods("logic", {"mowing.start"}, "");
  const std::string mark = MarkOf(core_, 1);
  now_ += 12;
  std::vector<std::string> lines;
  for (int i = 0; i < 70; ++i, now_ += 1) {
    for (const auto& line : Marked(core_, "mowing.start", mark).logs) lines.push_back(line.text);
  }
  EXPECT_EQ(lines, (std::vector<std::string>{
                       "Bridge: mowing.start came too late: its mark is 12.0 s old, not carried out (1 since the last "
                       "line)",
                       "Bridge: mowing.start came too late: its mark is 72.0 s old, not carried out (60 since the "
                       "last line)"}));
}

// The host hears nothing on rpc/remote: the bridge hands it what it lets through, with the way of the answer.
TEST_F(Core, FromAwayTheHostGetsItsCallsFromTheBridge) {
  core_.OnMqtt("mowbite/host/status", R"({"online":true,"methods":["update.status","host.ssh"]})", true);
  core_.Take();
  core_.OnMqtt("rpc/remote/app-1/request", R"({"jsonrpc":"2.0","method":"update.status","params":{"a":1},"id":"u"})",
               false, To("rpc/remote/app-1/response/t1", "c1"));
  Outbox out = core_.Take();
  ASSERT_EQ(out.mqtt.size(), 1u);
  EXPECT_EQ(out.mqtt[0].topic, "mowbite/host/remote/request");
  EXPECT_FALSE(out.mqtt[0].retain);
  EXPECT_EQ(out.mqtt[0].correlation, "c1");
  const Json call = Json::parse(out.mqtt[0].payload);
  EXPECT_EQ(call.size(), 2u);
  EXPECT_EQ(call["response_topic"], "rpc/remote/app-1/response/t1");
  EXPECT_EQ(call["request"].dump(), R"({"jsonrpc":"2.0","method":"update.status","params":{"a":1},"id":"u"})");
  // Over rpc/request it hears them itself.
  core_.OnMqtt("rpc/request", R"({"jsonrpc":"2.0","method":"update.status","id":"u"})", false);
  EXPECT_TRUE(core_.Take().mqtt.empty());
}

// An account of the app keeps its rights from away; without a password the client in the topic proves nothing.
TEST_F(Core, FromAwayTheAppMethodsNeedTheAccountOfTheLogin) {
  core_.OnRpcMethods("mowbite_sound", {}, "", {"talk.start"});
  const std::string request = R"({"jsonrpc":"2.0","method":"talk.start","id":1})";
  core_.OnMqtt("mowbite/auth/status", R"({"state":"open","app_rpc":true})", true);
  core_.Take();
  core_.OnMqtt("rpc/remote/d-abcdefghij/request", request, false);
  Outbox out = core_.Take();
  EXPECT_TRUE(out.requests.empty());
  EXPECT_EQ(Sent(out).at("rpc/remote/d-abcdefghij/response")["error"]["data"]["reason"], "NOT_APP");
  core_.OnMqtt("mowbite/auth/status", kLoginWithBranches, true);
  core_.Take();
  core_.OnMqtt("rpc/remote/d-abcdefghij/request", request, false);
  out = core_.Take();
  ASSERT_EQ(out.requests.size(), 1u);
  EXPECT_EQ(out.requests[0].account, "d-abcdefghij");
  EXPECT_TRUE(out.requests[0].remote);
  core_.OnMqtt("rpc/remote/ha-abcdefghij/request", request, false);
  EXPECT_TRUE(core_.Take().requests.empty());
}

TEST_F(Core, FromAwayAConfirmedMethodStillNeedsTheConfirmation) {
  core_.OnRpcMethods("mowbite_map", {"map.replace"}, "");
  core_.OnMqtt("mowbite/auth/status", R"({"schema":1,"state":"set","confirm":["map.replace"],"app_rpc":true})", true);
  core_.Take();
  core_.OnMqtt("rpc/remote/d-abcdefghij/request", R"({"jsonrpc":"2.0","method":"map.replace","id":1})", false);
  const Outbox out = core_.Take();
  EXPECT_TRUE(out.requests.empty());
  EXPECT_EQ(Sent(out).at("rpc/remote/d-abcdefghij/response")["error"]["data"]["reason"], "AUTH_CONFIRM_NEEDED");
}

// The app learns of its methods by METHODS_CHANGED too: once the host writes the rights of the branches, they are
// offered whether the login has a password now or not.
TEST_F(Timed, TheAppMethodsComeWithTheRightsOfTheHost) {
  core_.OnRpcMethods("mowbite_sound", {}, "", {"talk.start"});
  EXPECT_TRUE(After(2.0).empty());
  EXPECT_EQ(Call(core_, "rpc.app_methods")["result"], Json::array());

  core_.OnMqtt("mowbite/auth/status", R"({"state":"open","app_rpc":true})", true);
  std::vector<Json> events = After(1.0);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["added"], Json({"talk.start"}));
  EXPECT_EQ(Call(core_, "rpc.app_methods")["result"], Json({"talk.start"}));
  EXPECT_FALSE(Offers(Methods(), "talk.start"));

  // Arming changes nothing in the lists.
  core_.OnMqtt("mowbite/auth/status", kLoginWithBranches, true);
  EXPECT_TRUE(After(2.0).empty());

  core_.OnMqtt("mowbite/auth/status", R"({"state":"set"})", true);
  events = After(1.0);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["removed"], Json({"talk.start"}));
  EXPECT_EQ(Call(core_, "rpc.app_methods")["result"], Json::array());
}
