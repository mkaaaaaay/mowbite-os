#include <gtest/gtest.h>

#include <map>

#include "mowbite_net/outbox.h"

using namespace mowbite_net;

namespace {

class FakeHttp : public Http {
 public:
  HttpResult Send(const HttpRequest& request) override {
    sent.push_back(request);
    const auto it = status.find(request.url);
    return {it == status.end() ? 200 : it->second, "", ""};
  }
  std::vector<HttpRequest> sent;
  std::map<std::string, long> status;
};

NotifyConfig Config() {
  NotifyConfig c = DefaultConfig();
  c.topic = "mowbite-t";
  c.token = "tk_secret";
  c.lang = "de";
  c.url = "https://mower.local";
  c.pushes = {"https://up.example/a", "https://up.example/b"};
  c.stored = true;
  return c;
}

Push Problem() {
  Push p;
  p.kind = "dock_failed";
  p.phase = "new";
  p.problem = true;
  p.prio = 4;
  p.tag = "warning";
  p.title = "Andocken fehlgeschlagen";
  p.message = "Robi steht draußen.";
  return p;
}

}  // namespace

TEST(Outbox, NtfyRequest) {
  const std::optional<HttpRequest> r = NtfyRequest(Problem(), Config());
  ASSERT_TRUE(r);
  EXPECT_EQ(r->url, "https://ntfy.sh/");
  EXPECT_EQ(r->headers, (std::vector<std::string>{"Content-Type: application/json", "Authorization: Bearer tk_secret"}));
  const json body = json::parse(r->body);
  EXPECT_EQ(body, json::parse(R"({"topic": "mowbite-t", "title": "Andocken fehlgeschlagen",
      "message": "Robi steht draußen.", "priority": 4, "tags": ["warning"],
      "click": "https://mower.local/activity/",
      "actions": [{"action": "view", "label": "MowBite öffnen", "url": "https://mower.local/activity/"}]})"));
  NotifyConfig none = Config();
  none.topic.clear();
  EXPECT_FALSE(NtfyRequest(Problem(), none));
  none = Config();
  none.url.clear();
  none.token.clear();
  const std::optional<HttpRequest> plain = NtfyRequest(Problem(), none);
  ASSERT_TRUE(plain);
  EXPECT_EQ(plain->headers.size(), 1u);
  EXPECT_FALSE(json::parse(plain->body).contains("click"));
}

TEST(Outbox, PhoneRequestCarriesNoToken) {
  const HttpRequest r = PhoneRequest(Problem(), Config(), "https://up.example/a", 1794564000.7);
  EXPECT_EQ(r.url, "https://up.example/a");
  EXPECT_EQ(json::parse(r.body), json::parse(R"({"title": "Andocken fehlgeschlagen", "message": "Robi steht draußen.",
      "kind": "dock_failed", "phase": "new", "problem": true, "prio": 4, "t": 1794564000, "lang": "de",
      "path": "/activity/", "api": "https://mower.local"})"));
  EXPECT_EQ(r.body.find("tk_secret"), std::string::npos);
  for (const auto& header : r.headers) EXPECT_EQ(header.find("tk_secret"), std::string::npos);
}

TEST(Outbox, DeliverToAllAndDropGonePhones) {
  FakeHttp http;
  http.status["https://up.example/b"] = 410;
  const Delivery d = Deliver(http, Problem(), Config(), 0);
  EXPECT_EQ(http.sent.size(), 3u);
  EXPECT_TRUE(d.sent);
  EXPECT_FALSE(d.again);
  EXPECT_EQ(d.gone, (std::vector<std::string>{"https://up.example/b"}));
}

TEST(Outbox, TheStopEndsADeliveryBetweenTwoTargets) {
  FakeHttp http;
  const Delivery d = Deliver(http, Problem(), Config(), 0, std::nullopt, [&http] { return !http.sent.empty(); });
  ASSERT_EQ(http.sent.size(), 1u);
  EXPECT_EQ(http.sent[0].url, "https://ntfy.sh/");
  EXPECT_TRUE(d.stopped);
  EXPECT_FALSE(d.sent);
  EXPECT_FALSE(d.again);
  FakeHttp all;
  const Delivery full = Deliver(all, Problem(), Config(), 0, std::nullopt, [] { return false; });
  EXPECT_EQ(all.sent.size(), 3u);
  EXPECT_FALSE(full.stopped);
  EXPECT_TRUE(full.sent);
}

TEST(Outbox, DeliverToOnePhone) {
  FakeHttp http;
  const Delivery d = Deliver(http, Problem(), Config(), 0, std::string("https://up.example/b"));
  ASSERT_EQ(http.sent.size(), 1u);
  EXPECT_EQ(http.sent[0].url, "https://up.example/b");
  EXPECT_TRUE(d.sent);
}

TEST(Outbox, NoAnswerIsTriedAgainARefusalNot) {
  FakeHttp http;
  for (const char* url : {"https://ntfy.sh/", "https://up.example/a", "https://up.example/b"}) http.status[url] = 0;
  EXPECT_TRUE(Deliver(http, Problem(), Config(), 0).again);
  for (auto& [url, status] : http.status) status = 403;
  const Delivery d = Deliver(http, Problem(), Config(), 0);
  EXPECT_FALSE(d.sent);
  EXPECT_FALSE(d.again);
  NotifyConfig none = Config();
  none.topic.clear();
  none.pushes.clear();
  EXPECT_FALSE(Deliver(http, Problem(), none, 0).targets);
}

Push Once() {
  Push p = Problem();
  p.kind = "rain";
  p.phase.clear();
  p.problem = false;
  return p;
}

TEST(Outbox, ThreeTriesAndTwentyAtMost) {
  Outbox box;
  box.Add(Once(), Config(), 0, 0);
  std::optional<Outbox::Item> item = box.Take(0);
  ASSERT_TRUE(item);
  box.Again(*item, 0);
  EXPECT_FALSE(box.Due(29));
  item = box.Take(30);
  ASSERT_TRUE(item);
  box.Again(*item, 30);
  item = box.Take(90);
  ASSERT_TRUE(item);
  box.Again(*item, 90);
  EXPECT_TRUE(box.Empty());
  EXPECT_EQ(box.dropped(), 1u);
  for (int i = 0; i < 25; ++i) box.Add(Problem(), Config(), i, 0);
  EXPECT_EQ(box.dropped(), 6u);
}

// A problem waits out an outage of the net: tried for kProblemKeepS, every kRetryMaxS at the longest.
TEST(Outbox, AProblemIsTriedThroughAnOutage) {
  Outbox box;
  box.Add(Problem(), Config(), 0, 0);
  double now = 0;
  for (int i = 0; i < 10; ++i) {
    std::optional<Outbox::Item> item = box.Take(now);
    ASSERT_TRUE(item) << i;
    box.Again(*item, now);
    now = *box.NextDue();
  }
  EXPECT_LE(now, 10 * kRetryMaxS);
  std::optional<Outbox::Item> item = box.Take(kProblemKeepS);
  ASSERT_TRUE(item);
  box.Again(*item, kProblemKeepS);
  EXPECT_TRUE(box.Empty());
}

// Only the target that did not answer gets it again; one that took it does not twice.
TEST(Outbox, APartialDeliveryTriesTheFailedTargetOnly) {
  FakeHttp http;
  http.status["https://up.example/a"] = 503;
  const Delivery first = Deliver(http, Problem(), Config(), 0);
  EXPECT_TRUE(first.sent);
  EXPECT_TRUE(first.again);
  EXPECT_EQ(first.retry, (std::vector<std::string>{"https://up.example/a"}));
  http.sent.clear();
  http.status.clear();
  const Delivery second = Deliver(http, Problem(), Config(), 0, std::nullopt, {}, first.retry);
  ASSERT_EQ(http.sent.size(), 1u);
  EXPECT_EQ(http.sent[0].url, "https://up.example/a");
  EXPECT_FALSE(second.again);
}

// A newer push of a kind does not overtake the retry of an older one.
TEST(Outbox, ARetryIsNotOvertakenByANewerOfTheSameKind) {
  Outbox box;
  box.Add(Problem(), Config(), 0, 0);
  std::optional<Outbox::Item> old = box.Take(0);
  ASSERT_TRUE(old);
  box.Again(*old, 0);
  Push clear = Problem();
  clear.phase = "clear";
  box.Add(clear, Config(), 1, 1);
  Push other = Once();
  box.Add(other, Config(), 2, 2);
  std::optional<Outbox::Item> next = box.Take(2);
  ASSERT_TRUE(next);
  EXPECT_EQ(next->push.kind, "rain");
  EXPECT_FALSE(box.Take(2));
  next = box.Take(30);
  ASSERT_TRUE(next);
  EXPECT_EQ(next->push.phase, "new");
  next = box.Take(30);
  ASSERT_TRUE(next);
  EXPECT_EQ(next->push.phase, "clear");
}

// A target that does not answer holds back its own pushes alone, in their order.
TEST(Outbox, ADeadTargetHoldsNoOtherBack) {
  const std::string dead = "https://up.example/a";
  Outbox box;
  box.Add(Problem(), Config(), 0, 0);
  std::optional<Outbox::Item> first = box.Take(0);
  ASSERT_TRUE(first);
  first->to = {dead};
  box.Again(*first, 0);
  Push clear = Problem();
  clear.phase = "clear";
  box.Add(clear, Config(), 1, 1);
  std::optional<Outbox::Item> now = box.Take(1);
  ASSERT_TRUE(now);
  EXPECT_EQ(now->push.phase, "clear");
  EXPECT_EQ(now->to, (std::vector<std::string>{kTopicTarget, "https://up.example/b"}));
  // Nothing to do until the dead one is tried again: no turn without an item.
  EXPECT_FALSE(box.Due(2));
  EXPECT_FALSE(box.Take(2));
  EXPECT_EQ(box.NextDue(), 30.0);
  std::optional<Outbox::Item> again = box.Take(30);
  ASSERT_TRUE(again);
  EXPECT_EQ(again->push.phase, "new");
  EXPECT_EQ(again->to, std::vector<std::string>{dead});
  again = box.Take(30);
  ASSERT_TRUE(again);
  EXPECT_EQ(again->push.phase, "clear");
  EXPECT_EQ(again->to, std::vector<std::string>{dead});
  EXPECT_TRUE(box.Empty());
}

// Without any target a push leaves the box as well.
TEST(Outbox, WithoutATargetNothingStays) {
  Outbox box;
  NotifyConfig none = Config();
  none.topic.clear();
  none.pushes.clear();
  box.Add(Problem(), none, 0, 0);
  box.Add(Problem(), none, 0, 0);
  EXPECT_TRUE(box.Take(0));
  EXPECT_TRUE(box.Take(0));
  EXPECT_TRUE(box.Empty());
}

TEST(Outbox, SmsToTheNumbersThatPickedTheEvent) {
  NotifyConfig c = Config();
  SmsTarget anna{"+49151000001", "Anna", {"emergency", "maintenance"}, std::nullopt, true};
  SmsTarget ben{"+49151000002", "Ben", {"done", "emergency"}, std::pair{22 * 60, 7 * 60}, false};
  c.sms = {anna, ben};
  std::vector<Push> pushes(3);
  pushes[0].kind = "emergency";
  pushes[0].title = "Notaus";
  pushes[0].message = "Der Mäher steht.";
  pushes[1].kind = "done";
  pushes[2].kind = "maintenance_blade";
  // Ben is in his quiet time: only the urgent emergency reaches him.
  const auto quiet = [](const SmsTarget& target) { return target.name == "Ben"; };
  const std::vector<Sms> out = SmsOf(pushes, c, quiet);
  ASSERT_EQ(out.size(), 3u);
  EXPECT_EQ(out[0].number, anna.number);
  EXPECT_EQ(out[0].text, "Notaus: Der Mäher steht.");
  EXPECT_TRUE(out[0].owner);
  EXPECT_EQ(out[1].number, ben.number);
  EXPECT_EQ(out[1].kind, "emergency");
  EXPECT_FALSE(out[1].owner);
  EXPECT_EQ(out[2].number, anna.number);
  EXPECT_EQ(out[2].kind, "maintenance_blade");
  // Out of his quiet time done reaches him too.
  EXPECT_EQ(SmsOf(pushes, c, [](const SmsTarget&) { return false; }).size(), 4u);
  EXPECT_EQ(EventOf("maintenance_blade"), "maintenance");
  // A push with a text of its own for the SMS sends that.
  pushes[0].sms = "Kurz";
  EXPECT_EQ(SmsOf(pushes, c, quiet)[0].text, "Kurz");
  EXPECT_EQ(EventOf("dock_failed"), "dock_failed");
}

TEST(Outbox, SmsPayloadForTheHost) {
  const json payload = json::parse(SmsPayload({"+49151000001", "emergency", "", "Notaus: steht", true, std::nullopt}));
  EXPECT_EQ(payload, json::parse(R"({"number": "+49151000001", "kind": "emergency", "text": "Notaus: steht",
                                     "owner": true})"));
}

TEST(Outbox, TheHostTellsWhatBecameOfAnSms) {
  std::deque<json> log;
  Sms sms{"+49151000001", "alarm", "new", "Alarm", true, std::nullopt};
  for (const char* id : {"1-1", "1-2"}) {
    sms.id = id;
    log.push_back(SmsLogEntry(sms, 1));
  }
  EXPECT_EQ(json::parse(SmsPayload(sms))["id"], "1-2");
  EXPECT_EQ(log[0], json::parse(R"({"t": 1, "sent": true, "kind": "alarm", "title": "Alarm", "channel": "sms",
                                   "result": "handed", "sms_id": "1-1"})"));
  const json failed = json::parse(R"({"type": "SMS", "sms_id": "1-1", "result": "failed", "reason": "SMS_REJECTED"})");
  EXPECT_TRUE(NoteSmsResult(failed, &log));
  EXPECT_EQ(log[0]["sent"], false);
  EXPECT_EQ(log[0]["result"], "failed");
  EXPECT_EQ(log[0]["reason"], "SMS_REJECTED");
  EXPECT_EQ(log[1]["result"], "handed");
  EXPECT_TRUE(NoteSmsResult(json::parse(R"({"sms_id": "1-2", "result": "sent"})"), &log));
  EXPECT_EQ(log[1]["sent"], true);
  EXPECT_EQ(log[1]["result"], "sent");
  const std::deque<json> before = log;
  for (const char* other : {R"({"sms_id": "9-9", "result": "failed"})", R"({"result": "failed"})",
                            R"({"sms_id": 1, "result": "failed"})", R"({"sms_id": "1-2", "result": "lost"})"}) {
    EXPECT_FALSE(NoteSmsResult(json::parse(other), &log)) << other;
  }
  EXPECT_EQ(log, before);
}

TEST(Outbox, AlarmSmsHaveKindsOfTheirOwnAndThePositionGoesToTheOwnerOnly) {
  NotifyConfig c = Config();
  SmsTarget anna{"+49151000001", "Anna", {"alarm"}, std::pair{22 * 60, 7 * 60}, true};
  SmsTarget ben{"+49151000002", "Ben", {"alarm"}, std::nullopt, false};
  SmsTarget cleo{"+49151000003", "Cleo", {"emergency"}, std::nullopt, true};
  c.sms = {anna, ben, cleo};
  std::vector<Push> pushes(3);
  for (auto& push : pushes) push.kind = "alarm";
  pushes[0].phase = "new";
  pushes[1].phase = "again";
  pushes[2].phase = "clear";
  // urgent: Anna in her quiet time gets them too; moved and taken carry the position.
  const Position at = std::pair{52.1, 7.6};
  const std::vector<Sms> out = SmsOf(pushes, c, [](const SmsTarget& target) { return target.name == "Anna"; }, at);
  ASSERT_EQ(out.size(), 6u);
  EXPECT_EQ((out[0].kind + " " + out[0].phase), "alarm new");
  EXPECT_EQ(out[0].position, at);
  EXPECT_EQ(out[2].phase, "again");
  EXPECT_EQ(out[2].position, at);
  EXPECT_EQ(out[4].phase, "clear");
  EXPECT_FALSE(out[4].position);
  EXPECT_EQ(json::parse(SmsPayload(out[2]))["phase"], "again");

  const std::vector<Sms> again = AlarmRepeat(c, "Alarm: still away", at);
  ASSERT_EQ(again.size(), 1u);
  EXPECT_EQ(again[0].number, anna.number);
  EXPECT_EQ((again[0].kind + " " + again[0].phase), "alarm again");

  const Sms& owner = again[0];
  EXPECT_EQ(json::parse(SmsPayload(owner))["position"], json::parse(R"({"lat": 52.1, "lon": 7.6})"));
  Sms other = owner;
  other.owner = false;
  EXPECT_FALSE(json::parse(SmsPayload(other)).contains("position"));
}
