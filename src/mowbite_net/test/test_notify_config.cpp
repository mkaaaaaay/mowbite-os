#include <gtest/gtest.h>

#include "mowbite_api/catalog.h"
#include "mowbite_net/http.h"
#include "mowbite_net/notify_config.h"
#include "mowbite_net/seal.h"

using namespace mowbite_net;

namespace {

std::string Field(const std::optional<Rejection>& bad) {
  return bad ? bad->field + "/" + bad->reason : "";
}

NotifyConfig Set(const char* params) {
  NotifyConfig config = DefaultConfig();
  EXPECT_EQ(Field(ApplySet(json::parse(params), &config)), "");
  return config;
}

}  // namespace

TEST(NotifyConfig, Defaults) {
  const NotifyConfig config = DefaultConfig();
  EXPECT_TRUE(config.enabled);
  EXPECT_FALSE(config.stored);
  EXPECT_EQ(config.server, "https://ntfy.sh");
  EXPECT_EQ(config.events, (std::vector<std::string>{"emergency", "alarm", "dock_failed", "undock_failed",
                                                     "nav_error", "spinup", "standstill", "refused", "maintenance",
                                                     "data_limit"}));
  EXPECT_EQ(config.remind, 30);
  EXPECT_EQ(config.emergency_wait, 10);
}

TEST(NotifyConfig, SetTakesEveryKey) {
  const NotifyConfig c = Set(R"({"enabled": false, "server": "http://ntfy.local:8080/", "topic": "mowbite-ab_1",
      "token": "tk_secret", "lang": "de", "name": "Röbi", "url": "https://mower.local/", "events": ["done", "dark"],
      "remind": 0, "emergency_wait": 600})");
  EXPECT_FALSE(c.enabled);
  EXPECT_EQ(c.server, "http://ntfy.local:8080");
  EXPECT_EQ(c.topic, "mowbite-ab_1");
  EXPECT_EQ(c.token, "tk_secret");
  EXPECT_EQ(c.lang, "de");
  EXPECT_EQ(c.name, "Röbi");
  EXPECT_EQ(c.url, "https://mower.local");
  // A client without offered leaves alarm and data_limit, which came later, as they were.
  EXPECT_EQ(c.events, (std::vector<std::string>{"alarm", "done", "dark", "data_limit"}));
  EXPECT_EQ(c.remind, 0);
  EXPECT_EQ(c.emergency_wait, 600);
  EXPECT_TRUE(c.stored);
}

TEST(NotifyConfig, SetRefusesAllOrNothing) {
  const std::vector<std::pair<const char*, const char*>> cases = {
      {R"([])", "params/type"},
      {R"({"color": 1})", "color/unknown"},
      {R"({"enabled": 1})", "enabled/type"},
      {R"({"server": "ftp://x"})", "server/format"},
      {R"({"server": "https://a b"})", "server/format"},
      {R"({"url": "javascript:x"})", "url/format"},
      {R"({"topic": "a/b"})", "topic/format"},
      {R"({"topic": "x\n"})", "topic/format"},
      {R"({"token": "a b"})", "token/format"},
      {R"({"lang": "fr"})", "lang/range"},
      {R"({"name": "12345678901234567890123456789012345678901"})", "name/range"},
      {R"({"events": "done"})", "events/type"},
      {R"({"events": ["done", "fire"]})", "events/unknown"},
      {R"({"events": ["done", "done"]})", "events/duplicate"},
      {R"({"remind": 1441})", "remind/range"},
      {R"({"remind": 1.5})", "remind/type"},
      {R"({"emergency_wait": -1})", "emergency_wait/range"},
      {R"({"topic": "ok", "lang": "xx"})", "lang/range"},
  };
  for (const auto& [params, expected] : cases) {
    NotifyConfig config = DefaultConfig();
    EXPECT_EQ(Field(ApplySet(json::parse(params), &config)), expected) << params;
    EXPECT_EQ(config, DefaultConfig()) << params;
  }
}

TEST(NotifyConfig, TokenKeptDroppedAndNeverAnswered) {
  NotifyConfig c = Set(R"({"token": "tk_secret"})");
  ASSERT_FALSE(ApplySet(json::parse(R"({"topic": "t"})"), &c));
  EXPECT_EQ(c.token, "tk_secret");
  const json answer = ConfigAnswer(c, 0);
  EXPECT_TRUE(answer["has_token"].get<bool>());
  EXPECT_FALSE(answer.contains("token"));
  EXPECT_EQ(answer.dump().find("tk_secret"), std::string::npos);
  ASSERT_FALSE(ApplySet(json::parse(R"({"token": ""})"), &c));
  EXPECT_FALSE(ConfigAnswer(c, 0)["has_token"].get<bool>());
}

TEST(NotifyConfig, TokenStaysWithItsServer) {
  NotifyConfig c = Set(R"({"server": "https://ntfy.example", "token": "tk_secret"})");
  ASSERT_FALSE(ApplySet(json::parse(R"({"server": "https://NTFY.example:443/up/"})"), &c));
  EXPECT_EQ(c.token, "tk_secret");
  ASSERT_FALSE(ApplySet(json::parse(R"({"server": "http://ntfy.example"})"), &c));
  EXPECT_EQ(c.token, "");
  c = Set(R"({"server": "https://ntfy.example", "token": "tk_secret"})");
  ASSERT_FALSE(ApplySet(json::parse(R"({"server": "https://ntfy.example:8443"})"), &c));
  EXPECT_EQ(c.token, "");
  c = Set(R"({"server": "https://ntfy.example", "token": "tk_secret"})");
  ASSERT_FALSE(ApplySet(json::parse(R"({"server": "https://other.example"})"), &c));
  EXPECT_EQ(c.token, "");
  ASSERT_FALSE(ApplySet(json::parse(R"({"token": "tk_new", "server": "https://ntfy.example"})"), &c));
  EXPECT_EQ(c.token, "tk_new");
}

TEST(NotifyConfig, FileRoundTrip) {
  NotifyConfig c = Set(R"({"topic": "t1", "token": "tk", "events": ["rain"]})");
  ASSERT_FALSE(AddPush(json::parse(R"({"address": "https://push.example/up/abc"})"), &c));
  std::string error;
  EXPECT_EQ(ConfigFromJson(ConfigToJson(c), &error), c);
  EXPECT_EQ(error, "");
}

TEST(NotifyConfig, BrokenFileGivesTheDefaults) {
  std::string error;
  NotifyConfig stored = DefaultConfig();
  stored.stored = true;
  EXPECT_EQ(ConfigFromJson(json::parse(R"({"schema": 1, "lang": "fr", "stored": true})"), &error), stored);
  EXPECT_EQ(error, "lang: de or en");
  error.clear();
  EXPECT_EQ(ConfigFromJson(json::parse("[1]"), &error), DefaultConfig());
  EXPECT_FALSE(error.empty());
  error.clear();
  EXPECT_EQ(ConfigFromJson(nullptr, &error), DefaultConfig());
  EXPECT_EQ(error, "");
  // Fields of another type do not throw.
  EXPECT_EQ(ConfigFromJson(json::parse(R"({"schema": "1"})"), &error), DefaultConfig());
  EXPECT_FALSE(error.empty());
  error.clear();
  EXPECT_NO_THROW(ConfigFromJson(json::parse(R"({"schema": 1, "stored": "yes"})"), &error));
}

// A file of a newer version with an event this one does not know keeps topic, token, events and targets.
TEST(NotifyConfig, FileWithAnUnknownEventKeepsTheRest) {
  NotifyConfig c = Set(R"({"topic": "t1", "token": "tk", "events": ["rain"], "lang": "en"})");
  ASSERT_FALSE(AddPush(json::parse(R"({"address": "https://push.example/up/abc"})"), &c));
  json file = ConfigToJson(c);
  file["events"].push_back("NEWER_EVENT");
  file["offered"].push_back("NEWER_EVENT");
  std::string error;
  const NotifyConfig read = ConfigFromJson(file, &error);
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(read, c);
}

// No push goes to the mower itself: the updater and the broker answer there without a login.
TEST(NotifyConfig, AddressesOnTheMowerAreRefused) {
  NotifyConfig c = DefaultConfig();
  for (const char* address : {"http://127.0.0.1:8083/cgi-bin/updater", "http://localhost/x", "http://[::1]:80/",
                              "https://user@127.1.2.3/x", "http://169.254.1.1/", "http://0.0.0.0:1883/",
                              "http://[::ffff:127.0.0.1]/", "http://LOCALHOST./", "http://a.localhost/"}) {
    const auto bad = AddPush(json{{"address", address}}, &c);
    ASSERT_TRUE(bad) << address;
    EXPECT_EQ(bad->reason, "range") << address;
  }
  EXPECT_TRUE(c.pushes.empty());
  EXPECT_TRUE(ApplySet(json::parse(R"({"server": "http://127.0.0.1:8080"})"), &c));
  EXPECT_FALSE(AddPush(json{{"address", "https://192.168.1.5:8443/up?x=1"}}, &c));
  EXPECT_FALSE(AddPush(json{{"address", "https://push.example/up/abc"}}, &c));
  EXPECT_EQ(HostOf("https://u:p@[fe80::1]:8/p"), "[fe80::1]");
  EXPECT_TRUE(OnTheMower("[fe80::1]"));
  EXPECT_FALSE(OnTheMower("10.0.0.1"));
}

// A simulation has nothing but the loopback for its test servers.
TEST(NotifyConfig, ASimulationTakesTheLoopback) {
  NotifyConfig c = DefaultConfig();
  PushesOnTheMower() = true;
  EXPECT_FALSE(ApplySet(json::parse(R"({"server": "http://127.0.0.1:8080"})"), &c));
  EXPECT_FALSE(AddPush(json{{"address", "http://127.0.0.1:9/up"}}, &c));
  PushesOnTheMower() = false;
  EXPECT_EQ(c.server, "http://127.0.0.1:8080");
  EXPECT_TRUE(OnTheMower("127.0.0.1"));
}

TEST(NotifyConfig, PushesTenAtMostOldestGoes) {
  NotifyConfig c = DefaultConfig();
  for (int i = 0; i < 12; ++i) {
    ASSERT_FALSE(AddPush({{"address", "https://up.example/" + std::to_string(i)}}, &c));
  }
  ASSERT_FALSE(AddPush({{"address", "https://up.example/11"}}, &c));
  ASSERT_EQ(c.pushes.size(), 10u);
  EXPECT_EQ(c.pushes.front(), "https://up.example/2");
  EXPECT_EQ(Field(AddPush(json::parse(R"({"address": "mailto:x"})"), &c)), "address/format");
  EXPECT_EQ(Field(AddPush(json::parse(R"({})"), &c)), "address/missing");
  ASSERT_FALSE(RemovePush({{"address", "https://up.example/5"}}, &c));
  EXPECT_EQ(c.pushes.size(), 9u);
  TestTarget target;
  EXPECT_EQ(Field(CheckTest({{"address", "https://up.example/5"}}, c, &target)), "address/unknown");
  EXPECT_FALSE(CheckTest({{"address", "https://up.example/6"}}, c, &target));
  EXPECT_FALSE(target.sms);
  EXPECT_EQ(target.only, "https://up.example/6");
  EXPECT_FALSE(CheckTest(nullptr, c, &target));
  EXPECT_FALSE(target.only);
}

TEST(NotifyConfig, AKeyComesWithItsPhoneAndGoesWithIt) {
  const std::string key = Base64(std::string(32, 'k')), other = Base64(std::string(32, 'o'));
  NotifyConfig config = DefaultConfig();
  EXPECT_EQ(Field(AddPush({{"address", "https://up.example/a"}}, &config)), "");
  EXPECT_EQ(config.drop, "") << "without a key nothing is sealed";
  EXPECT_EQ(Field(AddPush({{"address", "https://up.example/a"}, {"key", key}}, &config)), "");
  EXPECT_EQ(Field(AddPush({{"address", "https://up.example/b"}, {"key", key}}, &config)), "");
  EXPECT_EQ(config.pushes.size(), 2u);
  EXPECT_EQ(config.drop.size(), 32u);
  const std::string drop = config.drop;
  // Signed up again without one it keeps its key; a new one takes its place.
  EXPECT_EQ(Field(AddPush({{"address", "https://up.example/a"}}, &config)), "");
  EXPECT_EQ(config.keys["https://up.example/a"], key);
  EXPECT_EQ(Field(AddPush({{"address", "https://up.example/a"}, {"key", other}}, &config)), "");
  EXPECT_EQ(config.keys["https://up.example/a"], other);
  EXPECT_EQ(config.drop, drop);

  const json answer = ConfigAnswer(config, 0);
  EXPECT_EQ(answer["sealed"], (json{"https://up.example/a", "https://up.example/b"}));
  for (const std::string& secret : {key, other, drop}) EXPECT_EQ(answer.dump().find(secret), std::string::npos);
  std::string error;
  EXPECT_TRUE(ConfigFromJson(ConfigToJson(config), &error) == config) << error;

  EXPECT_EQ(Field(RemovePush({{"address", "https://up.example/a"}}, &config)), "");
  EXPECT_EQ(config.keys.count("https://up.example/a"), 0u);
  for (int i = 0; i < mowbite_api::kNotifyMaxPushes; ++i) {
    AddPush({{"address", "https://up.example/n" + std::to_string(i)}}, &config);
  }
  EXPECT_TRUE(config.keys.empty()) << "the oldest went with its key";
}

TEST(NotifyConfig, AKeyOfAnotherLengthIsRefused) {
  NotifyConfig config = DefaultConfig();
  const auto add = [&config](const json& key) {
    return Field(AddPush({{"address", "https://up.example/a"}, {"key", key}}, &config));
  };
  EXPECT_EQ(add(5), "key/type");
  EXPECT_EQ(add(""), "key/format");
  EXPECT_EQ(add(Base64(std::string(31, 'k'))), "key/format");
  EXPECT_EQ(add(Base64(std::string(33, 'k'))), "key/format");
  EXPECT_EQ(add(std::string(44, '?')), "key/format");
  EXPECT_TRUE(config.pushes.empty());
  json file = ConfigToJson(config);
  file["pushes"] = {"https://up.example/a"};
  file["keys"] = {{"https://up.example/a", "short"}, {"https://up.example/gone", Base64(std::string(32, 'k'))}};
  file["drop"] = "../x";
  std::string error;
  const NotifyConfig read = ConfigFromJson(file, &error);
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(read.pushes.size(), 1u);
  EXPECT_TRUE(read.keys.empty());
  EXPECT_EQ(read.drop, "");
}

// Written by a later version, which knows more events and fields: the number stays with what is known here.
TEST(NotifyConfig, ANumberStaysWithoutWhatIsNotKnown) {
  json file = ConfigToJson(DefaultConfig());
  const std::string event = mowbite_api::NotifyEvents().front().key;
  file["sms"] = {{{"number", "+491510000001"}, {"name", "A"}, {"events", {event, "gibt_es_nicht"}}, {"later", 1}},
                 {{"number", "+491510000002"}, {"events", {event}}, {"quiet", {{"from", "22:00"}, {"to", "sunrise"}}}},
                 {{"number", "x"}, {"events", {event}}},
                 "no object"};
  std::string error;
  const NotifyConfig read = ConfigFromJson(file, &error);
  EXPECT_FALSE(error.empty());
  ASSERT_EQ(read.sms.size(), 2u);
  EXPECT_EQ(read.sms[0].number, "+491510000001");
  EXPECT_EQ(read.sms[0].name, "A");
  EXPECT_EQ(read.sms[0].events, std::vector<std::string>{event});
  EXPECT_EQ(read.sms[1].number, "+491510000002");
  EXPECT_FALSE(read.sms[1].quiet);
  error.clear();
  ConfigFromJson(ConfigToJson(read), &error);
  EXPECT_EQ(error, "");
}

TEST(NotifyConfig, TheBotOfTelegramAndItsChat) {
  const std::string token = "123456789:AAabcdefghijklmnopqrstuvwxyz_-01234";
  NotifyConfig config = DefaultConfig();
  std::string taken;
  EXPECT_EQ(Field(CheckTelegram(nullptr, config, &taken)), "token/missing");
  EXPECT_EQ(Field(CheckTelegram({{"token", 5}}, config, &taken)), "token/type");
  for (const std::string& bad : {std::string(), std::string("123456789"), token + "/getMe", token + " ", "x" + token,
                                 "123456789:" + std::string(101, 'a')}) {
    EXPECT_EQ(Field(CheckTelegram({{"token", bad}}, config, &taken)), "token/format") << bad;
  }
  EXPECT_EQ(Field(CheckTelegram({{"token", token}, {"chat", "1"}}, config, &taken)), "chat/unknown");
  EXPECT_EQ(Field(CheckTelegram({{"token", token}}, config, &taken)), "");
  EXPECT_EQ(taken, token);
  EXPECT_TRUE(ConfigAnswer(config, 0)["telegram"].is_null());

  config.telegram.token = token;
  config.telegram.bot = "robi_bot";
  EXPECT_EQ(Field(CheckTelegram(nullptr, config, &taken)), "");
  EXPECT_EQ(taken, token) << "the stored one";
  EXPECT_EQ(ConfigAnswer(config, 0, 1800000000)["telegram"],
            (json{{"bot", "robi_bot"}, {"chat", nullptr}, {"until", 1800000000}}));
  std::string error;
  EXPECT_TRUE(ConfigFromJson(ConfigToJson(config), &error) == config) << error;
  config.telegram.chat = "-100123";
  config.telegram.name = "Jo Doe";
  const json answer = ConfigAnswer(config, 0);
  EXPECT_EQ(answer["telegram"], (json{{"bot", "robi_bot"}, {"chat", "Jo Doe"}, {"until", nullptr}}));
  EXPECT_EQ(answer.dump().find(token), std::string::npos);
  EXPECT_EQ(answer.dump().find("100123"), std::string::npos);
  EXPECT_TRUE(ConfigFromJson(ConfigToJson(config), &error) == config) << error;
  EXPECT_TRUE(error.empty()) << error;

  TestTarget target;
  EXPECT_EQ(Field(CheckTest({{"channel", "telegram"}}, config, &target)), "");
  EXPECT_EQ(target.only, kTelegramTarget);
  EXPECT_FALSE(target.sms);
  EXPECT_EQ(Field(CheckTest({{"channel", "telegram"}, {"number", "+49151123456"}}, config, &target)),
            "number/unknown");

  for (const auto& [key, bad] : {std::pair{"token", json("x")}, std::pair{"bot", json("a/b")},
                                 std::pair{"chat", json("42\n")}, std::pair{"name", json(5)}}) {
    json file = ConfigToJson(config);
    file["telegram"][key] = bad;
    error.clear();
    EXPECT_TRUE(ConfigFromJson(file, &error).telegram == TelegramChat()) << key;
    EXPECT_EQ(error, "telegram") << key;
  }
  EXPECT_EQ(Field(RemoveTelegram({{"x", 1}}, &config)), "x/unknown");
  config.telegram.server = "http://127.0.0.1:1";
  EXPECT_EQ(Field(RemoveTelegram(nullptr, &config)), "");
  EXPECT_TRUE(config.telegram == TelegramChat());
  EXPECT_EQ(config.telegram.server, "http://127.0.0.1:1");
}

TEST(NotifyConfig, SmsFiveAtMostEachNumberOnce) {
  NotifyConfig c = DefaultConfig();
  for (int i = 0; i < 5; ++i) {
    ASSERT_FALSE(AddSms({{"number", "+4915550000" + std::to_string(i)}, {"events", {"emergency"}}}, &c));
  }
  EXPECT_EQ(Field(AddSms({{"number", "+49155500009"}, {"events", {"emergency"}}}, &c)), "number/range");
  // The same number again takes the new settings in its place.
  ASSERT_FALSE(AddSms(json::parse(R"({"number": "+49155500002", "name": "Anna", "events": ["emergency", "done"],
                                      "quiet": {"from": "22:00", "to": "07:00"}, "owner": true})"),
                      &c));
  ASSERT_EQ(c.sms.size(), 5u);
  const SmsTarget& anna = c.sms[2];
  EXPECT_EQ(anna.name, "Anna");
  EXPECT_EQ(anna.events, (std::vector<std::string>{"emergency", "done"}));
  EXPECT_EQ(anna.quiet, (std::pair{22 * 60, 7 * 60}));
  EXPECT_TRUE(anna.owner);
  ASSERT_FALSE(RemoveSms({{"number", "+49155500000"}}, &c));
  EXPECT_EQ(c.sms.size(), 4u);
  EXPECT_EQ(c.sms.front().number, "+49155500001");
}

TEST(NotifyConfig, SmsRefusals) {
  NotifyConfig c = DefaultConfig();
  const auto add = [&](const char* params) { return Field(AddSms(json::parse(params), &c)); };
  EXPECT_EQ(add(R"({"events": []})"), "number/missing");
  EXPECT_EQ(add(R"({"number": "0151123456", "events": []})"), "number/format");
  EXPECT_EQ(add(R"({"number": "+0151123456", "events": []})"), "number/format");
  EXPECT_EQ(add(R"({"number": "+49151123456"})"), "events/missing");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": ["fire"]})"), "events/unknown");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": ["done", "done"]})"), "events/duplicate");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": [], "quiet": {"from": "22:00"}})"), "quiet.to/missing");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": [], "quiet": {"from": "25:00", "to": "07:00"}})"),
            "quiet.from/format");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": [], "quiet": {"from": "07:00", "to": "07:00"}})"),
            "quiet.to/same");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": [], "quiet": {"from": "22:00", "to": "07:00", "x": 1}})"),
            "quiet.x/unknown");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": [], "owner": 1})"), "owner/type");
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": [], "name": "a\nb"})"), "name/type");
  EXPECT_TRUE(c.sms.empty());
  EXPECT_EQ(add(R"({"number": "+49151123456", "events": [], "quiet": null})"), "");
  EXPECT_FALSE(c.sms.front().quiet);
}

TEST(NotifyConfig, SmsInTheFileAndTheAnswer) {
  NotifyConfig c = Set(R"({"topic": "t1"})");
  ASSERT_FALSE(AddSms(json::parse(R"({"number": "+49151123456", "events": ["emergency"],
                                      "quiet": {"from": "22:30", "to": "06:15"}, "owner": true})"),
                      &c));
  std::string error;
  EXPECT_EQ(ConfigFromJson(ConfigToJson(c), &error), c);
  EXPECT_EQ(error, "");
  const json answer = ConfigAnswer(c, 0);
  ASSERT_EQ(answer["sms"].size(), 1u);
  EXPECT_EQ(answer["sms"][0], json::parse(R"({"number": "+49151123456", "name": "", "events": ["emergency"],
                                              "quiet": {"from": "22:30", "to": "06:15"}, "owner": true})"));
  // A number broken by hand is left out, the rest holds.
  json file = ConfigToJson(c);
  file["sms"].push_back({{"number", "12"}, {"events", json::array()}});
  const NotifyConfig read = ConfigFromJson(file, &error);
  EXPECT_EQ(read.sms.size(), 1u);
  EXPECT_FALSE(error.empty());
}

TEST(NotifyConfig, TestOfTheSms) {
  NotifyConfig c = DefaultConfig();
  ASSERT_FALSE(AddSms({{"number", "+49151123456"}, {"events", {"emergency"}}}, &c));
  TestTarget target;
  EXPECT_FALSE(CheckTest({{"channel", "sms"}}, c, &target));
  EXPECT_TRUE(target.sms);
  EXPECT_FALSE(target.only);
  EXPECT_FALSE(CheckTest({{"channel", "sms"}, {"number", "+49151123456"}}, c, &target));
  EXPECT_EQ(target.only, "+49151123456");
  EXPECT_EQ(Field(CheckTest({{"channel", "sms"}, {"number", "+49151000000"}}, c, &target)), "number/unknown");
  EXPECT_EQ(Field(CheckTest({{"channel", "sms"}, {"address", "https://up.example/1"}}, c, &target)),
            "address/unknown");
  EXPECT_EQ(Field(CheckTest({{"channel", "mail"}}, c, &target)), "channel/range");
  EXPECT_EQ(NumberTail("+49151123456"), "***456");
}

TEST(NotifyConfig, SnoozeAndLog) {
  int64_t seconds = -1;
  EXPECT_FALSE(CheckSnooze(json::parse(R"({"seconds": 3600})"), &seconds));
  EXPECT_EQ(seconds, 3600);
  EXPECT_EQ(Field(CheckSnooze(json::parse(R"({"seconds": 86401})"), &seconds)), "seconds/range");
  EXPECT_EQ(Field(CheckSnooze(nullptr, &seconds)), "params/type");
  size_t limit = 0;
  EXPECT_FALSE(CheckLog(nullptr, &limit));
  EXPECT_EQ(limit, 50u);
  EXPECT_FALSE(CheckLog(json::parse(R"({"limit": 3})"), &limit));
  EXPECT_EQ(limit, 3u);
  EXPECT_EQ(Field(CheckLog(json::parse(R"({"limit": 0})"), &limit)), "limit/range");
}

TEST(NotifyConfig, OfferedEventsAreChosenTheOthersKeepTheirChoice) {
  // A newer client offers alarm and leaves it out: off. An older one after it leaves it off.
  NotifyConfig c = Set(R"({"events": ["emergency"], "offered": ["emergency", "alarm", "done"]})");
  EXPECT_EQ(c.events, (std::vector<std::string>{"emergency", "dock_failed", "undock_failed", "nav_error", "spinup",
                                                "standstill", "refused", "maintenance", "data_limit"}));
  ASSERT_FALSE(ApplySet(json::parse(R"({"events": ["done"]})"), &c));
  EXPECT_EQ(c.events, (std::vector<std::string>{"done", "data_limit"}));
  // Picked by a newer client, an older one keeps it.
  ASSERT_FALSE(ApplySet(json::parse(R"({"events": ["alarm"], "offered": ["alarm"]})"), &c));
  ASSERT_FALSE(ApplySet(json::parse(R"({"events": ["rain"]})"), &c));
  EXPECT_EQ(c.events, (std::vector<std::string>{"alarm", "rain", "data_limit"}));
  EXPECT_EQ(Field(ApplySet(json::parse(R"({"offered": ["alarm"]})"), &c)), "offered/missing");
  EXPECT_EQ(Field(ApplySet(json::parse(R"({"events": [], "offered": ["fire"]})"), &c)), "offered/unknown");
}

TEST(NotifyConfig, AFileFromBeforeAnEventPicksItTheNextOneKeepsTheChoice) {
  std::string error;
  NotifyConfig old = ConfigFromJson(json::parse(R"({"schema": 1, "events": ["done"], "stored": true})"), &error);
  EXPECT_EQ(error, "");
  EXPECT_EQ(old.events, (std::vector<std::string>{"alarm", "done", "data_limit"}));
  NotifyConfig off = Set(R"({"events": ["done"], "offered": ["alarm", "done"]})");
  const json file = ConfigToJson(off);
  EXPECT_EQ(file["offered"].size(), mowbite_api::NotifyEvents().size());
  EXPECT_EQ(ConfigFromJson(file, &error).events, off.events);
  EXPECT_EQ(off.events, (std::vector<std::string>{"emergency", "dock_failed", "undock_failed", "nav_error", "spinup",
                                                  "standstill", "refused", "done", "maintenance", "data_limit"}));
}
