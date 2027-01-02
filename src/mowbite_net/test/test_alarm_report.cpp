#include <gtest/gtest.h>

#include <map>

#include "mowbite_net/alarm_report.h"
#include "mowbite_net/seal.h"
#include "mowbite_net/telegram.h"

using namespace mowbite_net;

namespace {

const std::string kA = "https://up.example/a", kB = "https://up.example/b", kPlain = "https://up.example/plain";
const std::string kFile = "https://ntfy.sh/file/x.bin";

class FakeHttp : public Http {
 public:
  HttpResult Send(const HttpRequest& request) override {
    sent.push_back(request);
    const auto it = status.find(request.url);
    const long code = it == status.end() ? 200 : it->second;
    return {code, HttpOk(code) ? answer : "", ""};
  }
  size_t To(const std::string& url) const {
    return static_cast<size_t>(
        std::count_if(sent.begin(), sent.end(), [&url](const HttpRequest& r) { return r.url == url; }));
  }
  std::vector<HttpRequest> sent;
  std::map<std::string, long> status;
  std::string answer = json{{"id", "1"}, {"attachment", {{"name", "report.bin"}, {"url", kFile}}}}.dump();
};

struct Phones {
  std::string key_a = RandomBytes(kKeyBytes), key_b = RandomBytes(kKeyBytes);
  NotifyConfig config = DefaultConfig();
  TelegramPin pin;

  Phones() {
    AddPush({{"address", kPlain}}, &config);
    AddPush({{"address", kA}, {"key", Base64(key_a)}}, &config);
    AddPush({{"address", kB}, {"key", Base64(key_b)}}, &config);
    config.name = "Robi";
    config.stored = true;
    config.url = "https://mower.local";
    config.token = "tk_secret";
  }
  std::string Drop() const { return "https://ntfy.sh/" + config.drop; }
};

json Alarm(const json& position, bool with_position = true, bool photos = true, const json& seconds = 300) {
  return {{"state", "taken"}, {"since", 1800000000}, {"position", position},
          {"report", {{"seconds", seconds}, {"position", with_position}, {"photos", photos}}}};
}

const json kHere = {{"lat", 52.1}, {"lon", 7.6}, {"accuracy", 0.5}, {"t", 1800000005}};

AlarmReport Report(const std::string& picture = "jpeg") {
  return {1800000000, 1800000010, "taken", kHere,
          picture.empty() ? nullptr : std::make_shared<const std::string>(picture)};
}

ReportOutbox::Item Item(std::vector<std::string> to, const std::string& picture = "jpeg") {
  return {Report(picture), std::move(to), 0, 0, 0, nullptr, std::nullopt, {}};
}

json Opened(const HttpRequest& request, const std::string& key) {
  const json body = json::parse(request.body);
  EXPECT_EQ(body["kind"], "alarm_report");
  EXPECT_EQ(body["v"], 1);
  const auto text = Unseal(key, *FromBase64(body["box"].get<std::string>()));
  return text ? json::parse(*text) : json();
}

}  // namespace

TEST(ReportPlan, TheFirstWaitsForItsPictureTheNextForItsTime) {
  ReportPlan plan;
  EXPECT_FALSE(plan.Take(0, 0));
  plan.OnAlarm(Alarm(kHere), 100);
  EXPECT_FALSE(plan.Take(100, 1));
  plan.OnPicture("one");
  const auto first = plan.Take(104, 1800000010);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->alarm, 1800000000);
  EXPECT_EQ(first->t, 1800000010);
  EXPECT_EQ(first->state, "taken");
  EXPECT_EQ(first->position, kHere);
  EXPECT_EQ(*first->picture, "one");
  plan.OnPicture("two");
  plan.OnPicture("three");
  plan.OnAlarm(Alarm(kHere), 110);
  EXPECT_FALSE(plan.Take(403, 1));
  EXPECT_EQ(*plan.Take(404, 1)->picture, "three");
  // The cameras give none: the position goes alone.
  EXPECT_FALSE(plan.Take(704, 1));
  const auto alone = plan.Take(704 + ReportPlan::kPictureWaitS, 1);
  ASSERT_TRUE(alone);
  EXPECT_FALSE(alone->picture);
}

TEST(ReportPlan, TellsOnlyWhatIsWanted) {
  ReportPlan plan;
  plan.OnAlarm(Alarm(kHere, true, false), 0);
  plan.OnPicture("one");
  const auto position = plan.Take(0, 1);
  ASSERT_TRUE(position);
  EXPECT_FALSE(position->picture);
  ReportPlan photos;
  photos.OnAlarm(Alarm(kHere, false, true), 0);
  photos.OnPicture("one");
  const auto picture = photos.Take(0, 1);
  ASSERT_TRUE(picture);
  EXPECT_TRUE(picture->position.is_null());
  for (const json& alarm : {json(), json("x"), json{{"report", nullptr}}, Alarm(kHere, true, true, "x"),
                            Alarm(kHere, true, true, 0)}) {
    ReportPlan none;
    none.OnAlarm(alarm, 0);
    none.OnPicture("one");
    EXPECT_FALSE(none.Take(1000, 1)) << alarm;
  }
}

TEST(ReportPlan, WithoutPositionAndPictureItWaitsForEither) {
  ReportPlan plan;
  plan.OnAlarm(Alarm(nullptr), 0);
  EXPECT_FALSE(plan.Take(1000, 1));
  plan.OnAlarm(Alarm(kHere), 1001);
  EXPECT_TRUE(plan.Take(1001, 1));
}

TEST(ReportPlan, ThePositionOfATakenMowerIsToldAtOnceAndTheNextAlarmToo) {
  ReportPlan plan;
  plan.OnAlarm(Alarm(nullptr, false, true), 0);
  plan.OnPicture("moved");
  EXPECT_TRUE(plan.Take(0, 1));
  plan.OnAlarm(Alarm(kHere, true, true), 20);
  plan.OnPicture("taken");
  const auto taken = plan.Take(20, 1);
  ASSERT_TRUE(taken);
  EXPECT_EQ(*taken->picture, "taken");
  plan.OnPicture("old");
  plan.OnAlarm({{"state", "none"}, {"report", nullptr}}, 30);
  plan.OnAlarm(Alarm(kHere), 40);
  EXPECT_FALSE(plan.Take(40, 1)) << "the picture was of the alarm before";
  plan.OnPicture("new");
  EXPECT_EQ(*plan.Take(41, 1)->picture, "new");
  // Shorter steps count from now on.
  plan.OnAlarm(Alarm(kHere, true, true, 60), 50);
  plan.OnPicture("next");
  EXPECT_FALSE(plan.Take(100, 1));
  EXPECT_TRUE(plan.Take(110, 1));
}

TEST(AlarmReport, ThePictureGoesUpOnceAndOnlyAPhoneWithItsKeyOpensIt) {
  Phones p;
  FakeHttp http;
  auto item = Item({kA, kB});
  const ReportDelivery delivery = DeliverReport(http, p.config, &item, &p.pin, 10);
  EXPECT_EQ(delivery.sent, 2u);
  EXPECT_TRUE(item.to.empty());
  ASSERT_EQ(http.sent.size(), 3u);
  const HttpRequest& upload = http.sent[0];
  EXPECT_EQ(upload.url, p.Drop());
  EXPECT_TRUE(upload.outside);
  EXPECT_GT(upload.timeout, kHttpTimeout);
  EXPECT_NE(std::find(upload.headers.begin(), upload.headers.end(), "Authorization: Bearer tk_secret"),
            upload.headers.end());
  const json a = Opened(http.sent[1], p.key_a), b = Opened(http.sent[2], p.key_b);
  EXPECT_EQ(a, b);
  EXPECT_EQ(a["alarm"], 1800000000);
  EXPECT_EQ(a["t"], 1800000010);
  EXPECT_EQ(a["state"], "taken");
  EXPECT_EQ(a["name"], "Robi");
  EXPECT_EQ(a["position"], kHere);
  EXPECT_EQ(a["picture"]["url"], kFile);
  EXPECT_EQ(a["picture"]["bytes"], 4);
  EXPECT_EQ(Unseal(*FromBase64(a["picture"]["key"].get<std::string>()), upload.body), "jpeg");
  EXPECT_TRUE(Opened(http.sent[1], p.key_b).is_null());
  for (const HttpRequest& request : http.sent) {
    for (const char* plain : {"52.1", "Robi", "taken", "jpeg", "file/x.bin"}) {
      EXPECT_EQ(request.body.find(plain), std::string::npos) << plain;
    }
  }
  for (size_t i : {1, 2}) {
    EXPECT_LE(http.sent[i].body.size(), 4096u);
    EXPECT_EQ(http.sent[i].headers, std::vector<std::string>{kJsonHeader});
  }
}

TEST(AlarmReport, NothingGoesToAPhoneWithoutAKeyOrThatLeft) {
  Phones p;
  FakeHttp http;
  auto item = Item({kPlain, kA, "https://up.example/left"});
  EXPECT_EQ(ReportTargets(p.config), (std::vector<std::string>{kA, kB}));
  DropPush(kA, &p.config);
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 0u);
  EXPECT_TRUE(http.sent.empty());
  EXPECT_TRUE(item.to.empty());
  p.config.enabled = false;
  EXPECT_TRUE(ReportTargets(p.config).empty());
  p.config.enabled = true;
  p.config.stored = false;
  EXPECT_TRUE(ReportTargets(p.config).empty());
  item.to = {kB};
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 0u);
}

TEST(AlarmReport, WithoutPictureNothingGoesUp) {
  Phones p;
  FakeHttp http;
  auto item = Item({kA}, "");
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 1u);
  ASSERT_EQ(http.sent.size(), 1u);
  EXPECT_TRUE(Opened(http.sent[0], p.key_a)["picture"].is_null());
}

TEST(AlarmReport, AServerThatTakesNoPictureHoldsThePositionNotBack) {
  for (const long code : {400L, 403L, 413L, 429L}) {
    Phones p;
    FakeHttp http;
    http.status[p.Drop()] = code;
    auto item = Item({kA});
    EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 1u) << code;
    EXPECT_TRUE(Opened(http.sent.back(), p.key_a)["picture"].is_null());
    EXPECT_EQ(Opened(http.sent.back(), p.key_a)["position"], kHere);
  }
  Phones p;
  FakeHttp http;
  http.answer = "{}";
  auto item = Item({kA});
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 1u);
  EXPECT_TRUE(Opened(http.sent.back(), p.key_a)["picture"].is_null());
}

// The picture does not get through: the position goes at once, and once more with the picture when that works then.
TEST(AlarmReport, ThePositionDoesNotWaitForAPictureThatHangs) {
  for (const bool later : {true, false}) {
    Phones p;
    FakeHttp http;
    http.status[p.Drop()] = 0;
    auto item = Item({kA});
    EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 1u);
    EXPECT_EQ(http.sent.size(), 2u);
    EXPECT_TRUE(Opened(http.sent.back(), p.key_a)["picture"].is_null());
    EXPECT_EQ(Opened(http.sent.back(), p.key_a)["position"], kHere);
    EXPECT_EQ(item.to, std::vector<std::string>{kA});
    item.tries = 1;
    if (later) http.status.clear();
    EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 40).sent, later ? 1u : 0u);
    EXPECT_TRUE(item.to.empty());
    EXPECT_EQ(http.To(kA), later ? 2u : 1u);
    if (later) {
      EXPECT_FALSE(Opened(http.sent.back(), p.key_a)["picture"].is_null());
    }
  }
}

TEST(AlarmReport, WithoutAPositionThePictureIsTriedOnceMoreThenTheAlarmGoesAlone) {
  Phones p;
  FakeHttp http;
  http.status[p.Drop()] = 0;
  auto item = Item({kA});
  item.report.position = nullptr;
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 0u);
  EXPECT_EQ(http.sent.size(), 1u);
  EXPECT_EQ(item.to, std::vector<std::string>{kA});
  item.tries = 1;
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 40).sent, 1u);
  EXPECT_TRUE(Opened(http.sent.back(), p.key_a)["picture"].is_null());
}

TEST(AlarmReport, TheChatComesBeforeTheUploadForThePhones) {
  Phones p;
  p.config.telegram = {"123:abc", "bot", "42", "A", "https://t.example"};
  FakeHttp http;
  auto item = Item({kA, kTelegramTarget});
  DeliverReport(http, p.config, &item, &p.pin, 10);
  ASSERT_GE(http.sent.size(), 3u);
  EXPECT_EQ(http.sent[0].url.rfind("https://t.example", 0), 0u) << http.sent[0].url;
  EXPECT_NE(http.sent[0].url.find("sendLocation"), std::string::npos);
}

TEST(AlarmReport, OnlyThePhoneThatDidNotGetItIsTriedAgainWithTheSameUpload) {
  Phones p;
  FakeHttp http;
  http.status[kA] = 503;
  auto item = Item({kA, kB});
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).sent, 1u);
  EXPECT_EQ(item.to, std::vector<std::string>{kA});
  http.status.clear();
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 100).sent, 1u);
  EXPECT_EQ(http.To(p.Drop()), 1u);
  EXPECT_EQ(http.To(kB), 1u);
  // After hours the server dropped it.
  item.to = {kA};
  DeliverReport(http, p.config, &item, &p.pin, 10 + ReportOutbox::kUploadLastsS);
  EXPECT_EQ(http.To(p.Drop()), 2u);
}

TEST(AlarmReport, APhoneNoLongerSignedUpIsNamedAndTheStopEndsIt) {
  Phones p;
  FakeHttp http;
  http.status[kA] = 410;
  http.status[kB] = 403;
  auto item = Item({kA, kB});
  EXPECT_EQ(DeliverReport(http, p.config, &item, &p.pin, 10).gone, std::vector<std::string>{kA});
  EXPECT_TRUE(item.to.empty());
  auto stopped = Item({kA, kB});
  EXPECT_TRUE(DeliverReport(http, p.config, &stopped, &p.pin, 10, [] { return true; }).stopped);
}

TEST(AlarmReport, OnlyAWebAddressOfTheServerIsPassedOn) {
  const auto url = [](const json& at) { return UploadedUrl({200, json{{"attachment", {{"url", at}}}}.dump(), ""}); };
  EXPECT_EQ(url(kFile), kFile);
  EXPECT_EQ(url("http://ntfy.home/file/x.bin"), "http://ntfy.home/file/x.bin");
  for (const json& bad : {json("file:///data/x"), json("javascript:x"), json(""), json(5),
                          json("https://ntfy.sh/" + std::string(1000, 'x'))}) {
    EXPECT_FALSE(url(bad)) << bad;
  }
  EXPECT_FALSE(UploadedUrl({200, "no json", ""}));
}

TEST(ReportOutbox, WithoutAWayOutTheFirstAndTheNewestStay) {
  ReportOutbox outbox;
  for (int i = 0; i < 20; ++i) {
    AlarmReport report = Report();
    report.t = i;
    outbox.Add(report, {kA}, i);
  }
  EXPECT_EQ(outbox.size(), ReportOutbox::kSize);
  std::vector<int64_t> order;
  while (auto item = outbox.Take(1000)) order.push_back(item->report.t);
  EXPECT_EQ(order, (std::vector<int64_t>{0, 15, 16, 17, 18, 19}));
  outbox.Add(Report(), {}, 0);
  EXPECT_EQ(outbox.size(), 0u);
}

TEST(ReportOutbox, ATryThatFailedKeepsItsPlaceAndEndsAfterHours) {
  ReportOutbox outbox;
  outbox.Add(Report(), {kA}, 0);
  auto item = outbox.Take(0);
  ASSERT_TRUE(item);
  for (int i = 1; i <= 6; ++i) {
    AlarmReport report = Report();
    report.t = i;
    outbox.Add(report, {kA}, i);
  }
  item->report.t = 0;
  outbox.Again(*item, 10);
  EXPECT_EQ(outbox.size(), ReportOutbox::kSize);
  EXPECT_EQ(outbox.Take(10)->report.t, 2) << "1 made room, 0 is not due yet";
  EXPECT_EQ(outbox.Take(10 + ReportOutbox::kRetryS)->report.t, 0);
  outbox.Clear();
  item->tries = 100;
  outbox.Again(*item, 1000);
  EXPECT_EQ(outbox.NextDue(), 1000 + ReportOutbox::kRetryMaxS);
  outbox.Clear();
  outbox.Again(*item, ReportOutbox::kKeepS);
  item->to.clear();
  outbox.Again(*item, 20);
  EXPECT_EQ(outbox.size(), 0u);
  EXPECT_FALSE(outbox.NextDue());
}
