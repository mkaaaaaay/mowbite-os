#include <gtest/gtest.h>

#include <deque>

#include "mowbite_net/outbox.h"
#include "mowbite_net/telegram.h"

using namespace mowbite_net;

namespace {

const std::string kToken = "123456789:AAabcdefghijklmnopqrstuvwxyz_-01234";
const std::string kBase = "https://api.telegram.org/bot" + kToken + "/";

json Ok(const json& result) { return {{"ok", true}, {"result", result}}; }

// Answers by method: the next one of answers, {ok, result: true} without.
class FakeTelegram : public Http {
 public:
  HttpResult Send(const HttpRequest& request) override {
    EXPECT_EQ(request.url.rfind(kBase, 0), 0u) << request.url;
    const std::string method = request.url.substr(kBase.size());
    sent.emplace_back(method, request);
    auto& next = answers[method];
    if (next.empty()) return {200, Ok(true).dump(), ""};
    const auto [status, body] = next.front();
    next.pop_front();
    return {status, body.is_null() ? "" : body.dump(), ""};
  }
  size_t Count(const std::string& method) const {
    return static_cast<size_t>(
        std::count_if(sent.begin(), sent.end(), [&method](const auto& one) { return one.first == method; }));
  }
  json Params(size_t i) const { return json::parse(sent.at(i).second.body); }
  std::vector<std::pair<std::string, HttpRequest>> sent;
  std::map<std::string, std::deque<std::pair<long, json>>> answers;
};

TelegramChat Bot() {
  TelegramChat telegram;
  telegram.token = kToken;
  return telegram;
}

TelegramChat Linked() {
  TelegramChat telegram = Bot();
  telegram.bot = "robi_bot";
  telegram.chat = "42";
  telegram.name = "Jo";
  return telegram;
}

json Message(int64_t id, const std::string& text, const std::string& type = "private") {
  const json chat = {{"id", 42}, {"type", type}, {"first_name", "Jo"}, {"last_name", "Doe"}};
  return {{"update_id", id}, {"message", {{"text", text}, {"chat", chat}}}};
}

// t: of the position.
AlarmReport Report(int64_t t, const char* picture, json position) {
  if (!position.is_null()) position["t"] = t;
  return {1800000000, t, "taken", position, picture ? std::make_shared<const std::string>(picture) : nullptr};
}

const json kHere = {{"lat", 52.1}, {"lon", 7.6}, {"accuracy", 2000.0}};

}  // namespace

TEST(TelegramLink, WhoOpensTheLinkOfThisTimeIsTaken) {
  FakeTelegram http;
  http.answers["getMe"] = {{200, Ok({{"username", "robi_bot"}})}};
  http.answers["getUpdates"] = {{200, Ok(json::array({Message(7, "/start old")}))}};
  TelegramLink link;
  EXPECT_FALSE(link.Waits(0));
  EXPECT_EQ(link.Begin(http, Linked(), 100, 1800000000), "");
  EXPECT_EQ(http.Params(1), (json{{"offset", -1}, {"limit", 1}}));
  EXPECT_EQ(link.telegram().bot, "robi_bot");
  EXPECT_FALSE(link.telegram().Linked()) << "the chat of before is no answer";
  EXPECT_EQ(link.until(), 1800000600);
  const std::string head = "https://t.me/robi_bot?start=";
  ASSERT_EQ(link.link().rfind(head, 0), 0u);
  const std::string code = link.link().substr(head.size());
  EXPECT_EQ(code.size(), 22u);

  EXPECT_FALSE(link.Poll(http, 101));
  EXPECT_EQ(http.Count("getUpdates"), 1u) << "every kPollS only";
  http.answers["getUpdates"] = {
      {200, Ok({Message(8, "/start"), Message(9, "/start " + code + "x"), Message(10, code),
                Message(11, "/start " + code, "group"), {{"update_id", 12}}})},
      {0, nullptr},
      {200, Ok({Message(13, "/start " + code), Message(14, "hi")})}};
  EXPECT_FALSE(link.Poll(http, 103));
  EXPECT_EQ(http.Params(2)["offset"], 8);
  EXPECT_FALSE(link.Poll(http, 106));
  EXPECT_EQ(http.Params(3)["offset"], 13);
  const auto chat = link.Poll(http, 109);
  ASSERT_TRUE(chat);
  EXPECT_TRUE(chat->Linked());
  EXPECT_EQ(chat->token, kToken);
  EXPECT_EQ(chat->bot, "robi_bot");
  EXPECT_EQ(chat->chat, "42");
  EXPECT_EQ(chat->name, "Jo Doe");
  EXPECT_FALSE(link.Waits(109)) << "the link works once";
  EXPECT_FALSE(link.Poll(http, 200));
  EXPECT_EQ(http.Count("getUpdates"), 4u);
}

TEST(TelegramLink, WaitsTenMinutesAndEveryLinkHasItsOwnCode) {
  FakeTelegram http;
  const json me = Ok({{"username", "robi_bot"}}), none = Ok(json::array());
  http.answers["getMe"] = {{200, me}, {200, me}};
  http.answers["getUpdates"] = {{200, none}, {200, none}};
  TelegramLink link;
  link.Begin(http, Bot(), 0, 0);
  const std::string first = link.link();
  EXPECT_TRUE(link.Waits(599));
  EXPECT_FALSE(link.Waits(600));
  EXPECT_FALSE(link.Poll(http, 600));
  link.Begin(http, Bot(), 0, 0);
  EXPECT_NE(link.link(), first);
  link.End();
  EXPECT_FALSE(link.Waits(1));
}

TEST(TelegramLink, TellsWhyABotIsNotTaken) {
  const json me = Ok({{"username", "robi_bot"}}), no = {{"ok", false}, {"description", "no"}};
  const std::vector<std::tuple<std::pair<long, json>, std::pair<long, json>, std::string>> cases = {
      {{401, no}, {200, nullptr}, "TELEGRAM_TOKEN"},  {{404, no}, {200, nullptr}, "TELEGRAM_TOKEN"},
      {{200, nullptr}, {200, nullptr}, "TELEGRAM_TOKEN"}, {{0, nullptr}, {200, nullptr}, "TELEGRAM_OFFLINE"},
      {{502, nullptr}, {200, nullptr}, "TELEGRAM_OFFLINE"}, {{200, me}, {409, no}, "TELEGRAM_BUSY"},
      {{200, me}, {0, nullptr}, "TELEGRAM_OFFLINE"}};
  for (const auto& [first, second, reason] : cases) {
    FakeTelegram http;
    http.answers["getMe"] = {first};
    http.answers["getUpdates"] = {second};
    TelegramLink link;
    EXPECT_EQ(link.Begin(http, Bot(), 0, 0), reason) << first.first << " " << second.first;
    EXPECT_FALSE(link.Waits(1));
  }
}

TEST(TelegramReport, ThePictureComesWithTheFirstSoundAndThePinMoves) {
  FakeTelegram http;
  http.answers["sendLocation"] = {{200, Ok({{"message_id", 77}})}};
  TelegramPin pin;
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(10, "jpeg\r\n--x", kHere), "Alarm report: Robi", &pin), 200);
  ASSERT_EQ(http.sent.size(), 2u);
  EXPECT_EQ(http.sent[1].first, "sendPhoto");
  const HttpRequest& photo = http.sent[1].second;
  EXPECT_TRUE(photo.outside);
  EXPECT_GT(photo.timeout, kHttpTimeout);
  const std::string type = "Content-Type: multipart/form-data; boundary=";
  ASSERT_EQ(photo.headers.at(0).rfind(type, 0), 0u);
  const std::string line = "--" + photo.headers[0].substr(type.size());
  const std::string part = line + "\r\nContent-Disposition: form-data; name=";
  EXPECT_EQ(photo.body, part + "\"chat_id\"\r\n\r\n42\r\n" + part + "\"caption\"\r\n\r\nAlarm report: Robi\r\n" +
                            part + "\"photo\"; filename=\"alarm.jpg\"\r\nContent-Type: image/jpeg\r\n\r\n" +
                            "jpeg\r\n--x\r\n" + line + "--\r\n");
  EXPECT_EQ(http.sent[0].first, "sendLocation");
  EXPECT_EQ(http.Params(0), (json{{"chat_id", "42"}, {"latitude", 52.1}, {"longitude", 7.6},
                                  {"horizontal_accuracy", 1500.0}, {"live_period", 86400},
                                  {"disable_notification", true}}));

  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(20, "jpeg", kHere), "x", &pin), 200);
  ASSERT_EQ(http.sent.size(), 4u);
  EXPECT_NE(http.sent[3].second.body.find("disable_notification"), std::string::npos);
  EXPECT_EQ(http.sent[2].first, "editMessageLiveLocation");
  EXPECT_EQ(http.Params(2)["message_id"], 77);
  // One that waited brings its picture, and the pin stays where it is.
  SendTelegramReport(http, Linked(), Report(15, "jpeg", kHere), "x", &pin);
  EXPECT_EQ(http.sent.size(), 5u);
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(20, nullptr, kHere), "x", &pin), 200);
  EXPECT_EQ(http.sent.size(), 5u) << "no newer position, so none that looks new";

  EndTelegramPin(http, Linked(), &pin);
  EXPECT_EQ(http.sent.back().first, "stopMessageLiveLocation");
  EXPECT_EQ(http.Params(5), (json{{"chat_id", "42"}, {"message_id", 77}}));
  EndTelegramPin(http, Linked(), &pin);
  EXPECT_EQ(http.sent.size(), 6u);
}

TEST(TelegramReport, AnotherAlarmAndAnotherChatGetTheirOwnPin) {
  FakeTelegram http;
  TelegramPin pin{"42", 1800000000, 77, 5, true, {}};
  AlarmReport next = Report(10, nullptr, kHere);
  next.alarm = 1800009000;
  EXPECT_EQ(SendTelegramReport(http, Linked(), next, "x", &pin), 200);
  EXPECT_EQ(http.sent.back().first, "sendLocation");
  pin = {"41", 1800000000, 77, 5, true, {}};
  SendTelegramReport(http, Linked(), Report(10, nullptr, kHere), "x", &pin);
  EXPECT_EQ(http.sent.back().first, "sendLocation");
  pin = {"41", 1800000000, 77, 5, true, {}};
  EndTelegramPin(http, Linked(), &pin);
  EXPECT_EQ(http.sent.size(), 2u);
  EXPECT_EQ(pin.message, 0);
}

TEST(TelegramReport, APinThatStandsStillIsFineAndALostOneIsSetAgain) {
  FakeTelegram http;
  TelegramPin pin{"42", 1800000000, 77, 5, true, {}};
  http.answers["editMessageLiveLocation"] = {
      {400, {{"ok", false}, {"description", "Bad Request: message is not modified: specified new message content"}}},
      {400, {{"ok", false}, {"description", "Bad Request: message can't be edited"}}},
      {0, nullptr}};
  http.answers["sendLocation"] = {{200, Ok({{"message_id", 78}})}};
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(10, nullptr, kHere), "x", &pin), 200);
  EXPECT_EQ(http.Count("sendLocation"), 0u);
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(20, nullptr, kHere), "x", &pin), 200);
  EXPECT_EQ(pin.message, 78);
  EXPECT_TRUE(HttpTransient(SendTelegramReport(http, Linked(), Report(30, nullptr, kHere), "x", &pin)));
  EXPECT_EQ(http.Count("sendLocation"), 1u);
  EXPECT_EQ(pin.t, 20);
}

TEST(TelegramReport, APictureItRefusesLeavesThePositionOneThatFailsWaits) {
  FakeTelegram http;
  TelegramPin pin;
  http.answers["sendPhoto"] = {{400, nullptr}, {502, nullptr}, {400, nullptr}};
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(10, "jpeg", kHere), "x", &pin), 200);
  EXPECT_EQ(http.Count("sendLocation"), 1u);
  EXPECT_FALSE(pin.photo);
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(20, "jpeg", kHere), "x", &pin), 502);
  EXPECT_EQ(http.sent.size(), 4u) << "the position went first";
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(30, "jpeg", nullptr), "x", &pin), 400);
}

TEST(TelegramReport, OfAReportThatIsTriedAgainOnlyWhatIsMissingGoes) {
  FakeTelegram http;
  TelegramPin pin;
  http.answers["sendLocation"] = {{0, nullptr}, {200, Ok({{"message_id", 77}})}};
  EXPECT_TRUE(HttpTransient(SendTelegramReport(http, Linked(), Report(10, "jpeg", kHere), "x", &pin)));
  EXPECT_EQ(http.Count("sendPhoto"), 1u);
  EXPECT_EQ(SendTelegramReport(http, Linked(), Report(10, "jpeg", kHere), "x", &pin), 200);
  EXPECT_EQ(http.Count("sendPhoto"), 1u);
  EXPECT_EQ(pin.t, 10);
}

TEST(TelegramPush, GoesToTheChatBesideThePhones) {
  FakeTelegram http;
  NotifyConfig config = DefaultConfig();
  config.telegram = Linked();
  Push push;
  push.title = "Stuck";
  push.message = "Robi is stuck.";
  http.answers["sendMessage"] = {{200, Ok(true)}, {503, nullptr}, {403, nullptr}};
  Delivery delivery = Deliver(http, push, config, 0);
  EXPECT_TRUE(delivery.targets);
  EXPECT_TRUE(delivery.sent);
  EXPECT_EQ(http.Params(0), (json{{"chat_id", "42"}, {"text", "Stuck\nRobi is stuck."}}));
  delivery = Deliver(http, push, config, 0, std::string(kTelegramTarget));
  EXPECT_EQ(delivery.retry, std::vector<std::string>{kTelegramTarget});
  delivery = Deliver(http, push, config, 0);
  EXPECT_FALSE(delivery.sent);
  EXPECT_FALSE(delivery.again);
  config.telegram.chat.clear();
  EXPECT_FALSE(Deliver(http, push, config, 0).targets);
  config.telegram = Linked();
  config.pushes = {"https://up.example/a"};
  http.sent.clear();
  EXPECT_FALSE(Deliver(http, push, config, 0, std::string("https://up.example/b")).targets);
  EXPECT_TRUE(http.sent.empty());
}
