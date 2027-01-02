#include <gtest/gtest.h>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/json_rpc.h"
#include "mowbite_camera/camera_service.h"
#include "test_util.h"

namespace mowbite_camera {
namespace {

// The first 16 bytes make the password for the stream server, the next ones the tokens.
constexpr char kApiPassword[] = "000102030405060708090a0b0c0d0e0f";
constexpr char kFirstToken[] = "101112131415161718191a1b1c1d1e1f";

std::string TokenOf(const RpcOutcome& outcome) {
  const std::string url = outcome.result.value("url", "");
  const size_t mark = url.find("?t=");
  return mark == std::string::npos ? "" : url.substr(mark + 3);
}

class CameraServiceTest : public ::testing::Test {
 protected:
  CameraServiceTest()
      : service_(ServiceConfig(), Clocks{[this] { return steady_; }, [this] { return wall_; }}, Counting(),
                 [this] { return route_; }) {}

  RpcOutcome Call(const std::string& method, const Json& params = Json::object()) {
    const std::optional<RpcOutcome> outcome = service_.Call(method, params);
    EXPECT_TRUE(outcome.has_value());
    return outcome.value_or(RpcOutcome());
  }

  RpcOutcome Stream(const std::string& id) {
    return Call("camera.stream", {{"id", id}});
  }

  HttpAnswer View(const std::string& id, const std::string& token, uint64_t connection) {
    return service_.OnViewer({0, connection, "GET", "/camera/" + id + ".mjpg", "t=" + token, ""});
  }

  HttpAnswer Auth(const Json& asked) {
    return service_.OnAuth({1, 1, "POST", "/auth", "", asked.dump()});
  }

  // What the stream server asks for a reader of a camera; no session: the request before the session.
  HttpAnswer Reader(const std::string& camera, const std::string& token, const std::string& session) {
    return Auth({{"ip", "198.51.100.30"}, {"user", ""}, {"password", ""}, {"token", ""}, {"action", "read"},
                 {"path", camera}, {"protocol", "webrtc"}, {"id", session.empty() ? Json() : Json(session)},
                 {"query", "t=" + token}, {"userAgent", "test"}});
  }

  // The refusal of a call with this reason, as the catalog has it.
  void ExpectRefused(const RpcOutcome& outcome, const std::string& reason,
                     const std::string& group_name = "CAMERA_REFUSED") {
    EXPECT_FALSE(outcome.ok);
    EXPECT_EQ(outcome.code, mowbite_bridge::kInvalidRequest);
    ASSERT_TRUE(outcome.data.is_object()) << outcome.message;
    EXPECT_EQ(outcome.data.value("event", ""), group_name);
    EXPECT_EQ(outcome.data.value("reason", ""), reason);
    EXPECT_EQ(outcome.data.value("message", ""), outcome.message);
    const mowbite_api::EventEntry* group = mowbite_api::FindReasonGroup(group_name);
    ASSERT_NE(group, nullptr);
    bool known = false;
    for (const auto& entry : group->reasons) known = known || entry.code == reason;
    EXPECT_TRUE(known) << reason;
    const mowbite_api::Rating rating = mowbite_api::RateReason(group_name, reason);
    EXPECT_EQ(outcome.data.value("severity", ""), rating.severity);
    EXPECT_EQ(outcome.data.value("resume", ""), rating.resume);
  }

  // The events left to send, each checked against the catalog.
  std::vector<Json> Events() {
    std::vector<Json> events = service_.TakeEffects().events;
    for (const Json& details : events) {
      const Json event = mowbite_bridge::BuildEvent("CAMERA_CHANGED", details, wall_);
      for (const auto& problem : mowbite_api::CheckEvent("CAMERA_CHANGED", event)) ADD_FAILURE() << problem;
    }
    return events;
  }

  double steady_ = 50.0;
  double wall_ = 1700000000.75;
  std::string route_ = "198.51.100.20";
  CameraService service_;
};

TEST_F(CameraServiceTest, OffersItsMethods) {
  EXPECT_EQ(CameraService::Methods(), (std::vector<std::string>{"camera.list", "camera.stream", "camera.unlock"}));
  EXPECT_FALSE(service_.Call("sound.list", Json::object()).has_value());
  EXPECT_FALSE(service_.HasCameras());
  EXPECT_EQ(Call("camera.list").result, Json::array());
}

TEST_F(CameraServiceTest, ListsTheCamerasAndTellsEachNewOne) {
  EXPECT_EQ(service_.OnCamera(Obstacle()), "");
  EXPECT_EQ(service_.OnCamera(Stereo()), "");
  EXPECT_TRUE(service_.HasCameras());
  const RpcOutcome list = Call("camera.list");
  ASSERT_TRUE(list.ok);
  ASSERT_EQ(list.result.size(), 2u);
  EXPECT_EQ(list.result[0]["id"], "oa_left");
  EXPECT_EQ(list.result[0]["position"], "front");
  EXPECT_TRUE(list.result[1]["position"].is_null());
  EXPECT_EQ(list.result[1]["protocols"], Json::parse(R"(["webrtc"])"));
  const std::vector<Json> events = Events();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0], Json::parse(R"({"camera_id":"oa_left","available":true,"protocols":["mjpeg"],"width":640,
      "height":480,"severity":"info","resume":"auto"})"));
  EXPECT_EQ(events[1]["camera_id"], "stereo");
  EXPECT_EQ(service_.Processes(), (std::vector<std::string>{"vision", "stereo"}));

  CameraEntry bad = Obstacle();
  bad.id = "no id";
  EXPECT_NE(service_.OnCamera(bad), "");
  EXPECT_EQ(Call("camera.list").result.size(), 2u);
}

TEST_F(CameraServiceTest, GivesAnAddressWithATokenForMjpeg) {
  service_.OnCamera(Obstacle());
  const RpcOutcome outcome = Stream("oa_left");
  ASSERT_TRUE(outcome.ok) << outcome.message;
  EXPECT_EQ(outcome.result["url"], std::string("http://198.51.100.20:8890/camera/oa_left.mjpg?t=") + kFirstToken);
  EXPECT_EQ(outcome.result["protocol"], "mjpeg");
  // kTokenSeconds from now, rounded down.
  EXPECT_EQ(outcome.result["expires"], 1700000010);
  EXPECT_TRUE(outcome.result["expires"].is_number_integer());
}

TEST_F(CameraServiceTest, EachStreamChoosesTheBoxesOfTheCameraAi) {
  service_.OnCamera(Obstacle());
  const RpcOutcome boxes = Stream("oa_left");
  ASSERT_TRUE(boxes.ok) << boxes.message;
  EXPECT_EQ(boxes.result["detections"], true);
  const RpcOutcome plain = Call("camera.stream", {{"id", "oa_left"}, {"detections", false}});
  ASSERT_TRUE(plain.ok) << plain.message;
  EXPECT_EQ(plain.result["detections"], false);
  const std::string token = TokenOf(plain);
  EXPECT_EQ(plain.result["url"], "http://198.51.100.20:8890/camera/oa_left_plain.mjpg?t=" + token);
  // Its token is good for the view it was given for only.
  EXPECT_EQ(View("oa_left", token, 1).status, 401);
  const HttpAnswer answer = View("oa_left_plain", token, 1);
  EXPECT_EQ(answer.status, 200);
  EXPECT_EQ(answer.stream, "oa_left_plain");
  EXPECT_EQ(service_.MjpegCameras(), std::vector<std::string>{"oa_left_plain"});
  const RpcOutcome asked = Call("camera.stream", {{"id", "oa_left"}, {"detections", true}});
  // Both places are taken now.
  ExpectRefused(asked, "CAMERA_BUSY");
}

TEST_F(CameraServiceTest, BoxesOnlyFromACameraThatHasThem) {
  service_.OnCamera(Stereo());
  const RpcOutcome refused = Call("camera.stream", {{"id", "stereo"}, {"detections", true}});
  EXPECT_FALSE(refused.ok);
  EXPECT_EQ(refused.code, mowbite_bridge::kInvalidParams);
  const RpcOutcome kept = Call("camera.stream", {{"id", "stereo"}, {"detections", false}});
  ASSERT_TRUE(kept.ok) << kept.message;
  EXPECT_EQ(kept.result["detections"], false);
  EXPECT_EQ(kept.result["url"], "http://198.51.100.20:8889/stereo/whep?t=" + TokenOf(kept));
  service_.OnCamera(Obstacle());
  const RpcOutcome wrong = Call("camera.stream", {{"id", "oa_left"}, {"detections", "no"}});
  EXPECT_EQ(wrong.code, mowbite_bridge::kInvalidParams);
}

TEST_F(CameraServiceTest, TheStreamServerLetsAPlainViewerInAtItsPath) {
  service_.OnCamera(ObstacleWithWebrtc());
  const RpcOutcome plain = Call("camera.stream", {{"id", "oa_left"}, {"detections", false}});
  ASSERT_TRUE(plain.ok) << plain.message;
  const std::string token = TokenOf(plain);
  EXPECT_EQ(plain.result["url"], "http://198.51.100.20:8889/oa_left_plain/whep?t=" + token);
  EXPECT_EQ(Reader("oa_left", token, "s1").status, 401);
  EXPECT_EQ(Reader("oa_left_plain", token, "s1").status, 200);
  EXPECT_EQ(service_.WebrtcSessions(), std::vector<std::string>{"s1"});
}

TEST_F(CameraServiceTest, GivesAWhepAddressForWebrtc) {
  service_.OnCamera(Stereo());
  const RpcOutcome outcome = Call("camera.stream", {{"id", "stereo"}, {"protocol", "webrtc"}});
  ASSERT_TRUE(outcome.ok) << outcome.message;
  EXPECT_EQ(outcome.result["url"], std::string("http://198.51.100.20:8889/stereo/whep?t=") + kFirstToken);
  EXPECT_EQ(outcome.result["protocol"], "webrtc");
}

TEST_F(CameraServiceTest, GivesAnAddressThroughTheEncryptedDoor) {
  service_.OnCamera(ObstacleWithWebrtc());
  const RpcOutcome mjpeg = Call("camera.stream", {{"id", "oa_left"}, {"protocol", "mjpeg"}, {"tls", true}});
  ASSERT_TRUE(mjpeg.ok) << mjpeg.message;
  EXPECT_EQ(mjpeg.result["url"], "https://198.51.100.20:8443/camera/mjpeg/camera/oa_left.mjpg?t=" + TokenOf(mjpeg));
  // A viewer that changes over leaves the place of the url it had.
  const RpcOutcome webrtc =
      Call("camera.stream",
           {{"id", "oa_left"}, {"protocol", "webrtc"}, {"tls", true}, {"replaces", mjpeg.result["url"]}});
  ASSERT_TRUE(webrtc.ok) << webrtc.message;
  EXPECT_EQ(webrtc.result["url"], "https://198.51.100.20:8443/camera/webrtc/oa_left/whep?t=" + TokenOf(webrtc));
  EXPECT_EQ(View("oa_left", TokenOf(mjpeg), 1).status, 401);
  EXPECT_EQ(Reader("oa_left", TokenOf(webrtc), "s1").status, 200);
  const RpcOutcome open = Call("camera.stream", {{"id", "oa_left"}, {"protocol", "mjpeg"}, {"tls", false}});
  EXPECT_EQ(open.result["url"], "http://198.51.100.20:8890/camera/oa_left.mjpg?t=" + TokenOf(open));
  for (const Json& tls : {Json("yes"), Json(1), Json()}) {
    EXPECT_EQ(Call("camera.stream", {{"id", "oa_left"}, {"tls", tls}}).code, mowbite_bridge::kInvalidParams);
  }
}

TEST_F(CameraServiceTest, TakesTheHostOfTheParameterBeforeTheRoute) {
  ServiceConfig config;
  config.public_host = "mower.lan";
  config.mjpeg_port = 18890;
  CameraService service(config, Clocks{[] { return 0.0; }, [] { return 0.0; }}, Counting(), [] { return ""; });
  service.OnCamera(Obstacle());
  const std::optional<RpcOutcome> outcome = service.Call("camera.stream", {{"id", "oa_left"}});
  ASSERT_TRUE(outcome && outcome->ok);
  EXPECT_EQ(outcome->result["url"], std::string("http://mower.lan:18890/camera/oa_left.mjpg?t=") + kFirstToken);
}

TEST_F(CameraServiceTest, RefusesWithoutAnAddressAndKeepsThePlace) {
  service_.OnCamera(Obstacle());
  route_ = "";
  ExpectRefused(Stream("oa_left"), "NOT_SET_UP");
  route_ = "10.0.0.2";
  EXPECT_TRUE(Stream("oa_left").ok);
  EXPECT_TRUE(Stream("oa_left").ok);
}

TEST_F(CameraServiceTest, ParamsItCannotUseAreInvalid) {
  service_.OnCamera(Obstacle());
  for (const Json& params : {Json::array(), Json::object(), Json{{"id", 5}}, Json{{"id", "nope"}},
                             Json{{"id", "oa_left"}, {"protocol", "webrtc"}},
                             Json{{"id", "oa_left"}, {"protocol", nullptr}}}) {
    const RpcOutcome outcome = Call("camera.stream", params);
    EXPECT_FALSE(outcome.ok) << params.dump();
    EXPECT_EQ(outcome.code, mowbite_bridge::kInvalidParams) << params.dump();
    EXPECT_TRUE(outcome.data.is_null());
  }
  // None of them took a place.
  EXPECT_TRUE(Stream("oa_left").ok);
  EXPECT_TRUE(Stream("oa_left").ok);
}

TEST_F(CameraServiceTest, AThirdViewerIsRefusedUntilAPlaceIsFree) {
  service_.OnCamera(Obstacle());
  service_.OnCamera(Stereo());
  const RpcOutcome first = Stream("oa_left");
  ASSERT_TRUE(first.ok);
  ASSERT_TRUE(Stream("stereo").ok);
  ExpectRefused(Stream("oa_left"), "CAMERA_BUSY");

  // The first one connects, the token of the second runs out.
  EXPECT_EQ(View("oa_left", TokenOf(first), 7).status, 200);
  steady_ += kTokenSeconds + 0.1;
  service_.Tick();
  EXPECT_TRUE(Stream("stereo").ok);
  ExpectRefused(Stream("stereo"), "CAMERA_BUSY");
  service_.OnViewerGone(7);
  EXPECT_TRUE(Stream("oa_left").ok);
}

// Switching pictures: the place of the one left is free first, waiting or connected, and its connection ends.
TEST_F(CameraServiceTest, ReplacesFreesThePlaceOfThePictureLeft) {
  service_.OnCamera(Obstacle());
  service_.OnCamera(Stereo());
  const RpcOutcome left = Stream("oa_left");
  const RpcOutcome front = Stream("stereo");
  ASSERT_TRUE(left.ok && front.ok);
  ASSERT_EQ(View("oa_left", TokenOf(left), 7).status, 200);
  ASSERT_EQ(Reader("stereo", TokenOf(front), "s1").status, 200);
  service_.TakeEffects();
  ExpectRefused(Stream("oa_left"), "CAMERA_BUSY");

  const RpcOutcome again = Call("camera.stream", {{"id", "oa_left"}, {"replaces", left.result["url"]}});
  ASSERT_TRUE(again.ok) << again.message;
  Effects effects = service_.TakeEffects();
  EXPECT_EQ(effects.close, std::vector<uint64_t>{7});
  EXPECT_TRUE(effects.kick.empty());
  EXPECT_EQ(View("oa_left", TokenOf(left), 8).status, 401);

  // A waiting token, and a webrtc session.
  const RpcOutcome next = Call("camera.stream", {{"id", "stereo"}, {"replaces", again.result["url"]}});
  ASSERT_TRUE(next.ok) << next.message;
  ASSERT_TRUE(Call("camera.stream", {{"id", "oa_left"}, {"replaces", front.result["url"]}}).ok);
  effects = service_.TakeEffects();
  EXPECT_EQ(effects.kick, std::vector<std::string>{"s1"});

  // An unknown or spent one is ignored; one that is no text is refused.
  ExpectRefused(Call("camera.stream", {{"id", "oa_left"}, {"replaces", "http://x/whep?t=00"}}), "CAMERA_BUSY");
  ExpectRefused(Call("camera.stream", {{"id", "oa_left"}, {"replaces", left.result["url"]}}), "CAMERA_BUSY");
  EXPECT_EQ(Call("camera.stream", {{"id", "oa_left"}, {"replaces", 1}}).code, mowbite_bridge::kInvalidParams);
}

TEST_F(CameraServiceTest, AViewerConnectsOnceWithItsToken) {
  service_.OnCamera(Obstacle());
  CameraEntry rear = Obstacle();
  rear.id = "rear";
  service_.OnCamera(rear);
  EXPECT_FALSE(service_.Watched());
  const std::string token = TokenOf(Stream("oa_left"));
  // One who is about to look keeps the cameras awake as well.
  EXPECT_TRUE(service_.Watched());
  EXPECT_EQ(View("oa_left", "", 1).status, 401);
  EXPECT_EQ(View("oa_left", std::string(32, '0'), 1).status, 401);
  EXPECT_EQ(View("rear", token, 1).status, 401);
  EXPECT_EQ(View("nope", token, 1).status, 401);
  EXPECT_TRUE(service_.MjpegCameras().empty());

  const HttpAnswer answer = View("oa_left", token, 1);
  EXPECT_EQ(answer.status, 200);
  EXPECT_EQ(answer.stream, "oa_left");
  EXPECT_EQ(service_.MjpegCameras(), std::vector<std::string>{"oa_left"});
  EXPECT_EQ(View("oa_left", token, 2).status, 401);
  EXPECT_TRUE(service_.Watched());

  service_.OnViewerGone(1);
  EXPECT_FALSE(service_.Watched());
  EXPECT_TRUE(service_.MjpegCameras().empty());
  EXPECT_EQ(View("oa_left", token, 3).status, 401);
}

TEST_F(CameraServiceTest, OnlyAGetOfACameraPathIsAViewer) {
  service_.OnCamera(Obstacle());
  const std::string token = TokenOf(Stream("oa_left"));
  EXPECT_EQ(service_.OnViewer({0, 1, "POST", "/camera/oa_left.mjpg", "t=" + token, ""}).status, 405);
  for (const char* path : {"/", "/camera/", "/camera/.mjpg", "/camera/oa_left", "/camera/oa_left.jpg",
                           "/oa_left.mjpg", "/camera/oa_left.mjpg/"}) {
    EXPECT_EQ(service_.OnViewer({0, 1, "GET", path, "t=" + token, ""}).status, 404) << path;
  }
  EXPECT_EQ(View("oa_left", token, 1).status, 200);
}

TEST_F(CameraServiceTest, ATokenThatRanOutDoesNotConnect) {
  service_.OnCamera(Obstacle());
  const std::string token = TokenOf(Stream("oa_left"));
  steady_ += kTokenSeconds + 0.1;
  EXPECT_EQ(View("oa_left", token, 1).status, 401);
}

TEST_F(CameraServiceTest, RefusesWhileTheCameraCannotStream) {
  CameraEntry entry = Obstacle();
  entry.available = false;
  for (const char* reason : {"LOCKED_AFTER_CRASH", "NOT_SET_UP", "BLADE_RUNNING", "TOO_HOT", "NO_SIGNAL",
                             "DRIVER_MISSING", "SELF_TEST"}) {
    entry.reason = reason;
    entry.detail = "why";
    service_.OnCamera(entry);
    ExpectRefused(Stream("oa_left"), reason);
  }
  const std::vector<Json> events = Events();
  ASSERT_EQ(events.size(), 7u);
  EXPECT_EQ(events[3], Json::parse(R"({"camera_id":"oa_left","available":false,"reason":"TOO_HOT","message":"why",
      "protocols":["mjpeg"],"width":640,"height":480,"severity":"info","resume":"auto"})"));
}

TEST_F(CameraServiceTest, ACameraThatCanNoLongerStreamLosesItsViewers) {
  service_.OnCamera(Obstacle());
  service_.OnCamera(Stereo());
  const std::string watching = TokenOf(Stream("oa_left"));
  const std::string waiting = TokenOf(Stream("oa_left"));
  ASSERT_EQ(View("oa_left", watching, 7).status, 200);
  Events();

  CameraEntry entry = Obstacle();
  entry.available = false;
  entry.reason = "BLADE_RUNNING";
  service_.OnCamera(entry);
  const Effects effects = service_.TakeEffects();
  ASSERT_EQ(effects.events.size(), 1u);
  EXPECT_EQ(effects.events[0]["reason"], "BLADE_RUNNING");
  EXPECT_FALSE(effects.events[0].contains("message"));
  EXPECT_EQ(effects.close, std::vector<uint64_t>{7});
  EXPECT_TRUE(effects.kick.empty());
  EXPECT_TRUE(service_.MjpegCameras().empty());

  // Both places are free, and the token that waited is gone with its camera.
  service_.OnCamera(Obstacle());
  EXPECT_EQ(View("oa_left", waiting, 8).status, 401);
  EXPECT_TRUE(Stream("stereo").ok);
  EXPECT_TRUE(Stream("stereo").ok);
}

TEST_F(CameraServiceTest, TheExitNoteOfItsProcessTakesACameraOffUntilItReportsAgain) {
  service_.OnCamera(Obstacle());
  Events();
  service_.OnProcessEnded("vision", steady_ - 1, false);
  EXPECT_TRUE(Events().empty());
  service_.OnProcessEnded("vision", steady_ + 1, false);
  std::vector<Json> events = Events();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["reason"], "NO_SIGNAL");
  EXPECT_EQ(events[0]["message"], "process vision ended");
  ExpectRefused(Stream("oa_left"), "NO_SIGNAL");

  steady_ += 3;
  service_.OnCamera(Obstacle());
  events = Events();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["available"], true);
  EXPECT_TRUE(Stream("oa_left").ok);
}

TEST_F(CameraServiceTest, WebrtcWaitsForTheStreamServer) {
  service_.OnCamera(Stereo());
  service_.OnCamera(ObstacleWithWebrtc());
  EXPECT_EQ(service_.WebrtcSources().size(), 3u);
  Events();

  service_.SetWebrtc("NO_SIGNAL", "the stream server starts");
  std::vector<Json> events = Events();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["camera_id"], "stereo");
  ExpectRefused(Stream("stereo"), "NO_SIGNAL");
  // A camera with both protocols stays, only its webrtc is refused.
  ExpectRefused(Stream("oa_left"), "NO_SIGNAL");
  EXPECT_TRUE(Call("camera.stream", {{"id", "oa_left"}, {"protocol", "mjpeg"}}).ok);

  service_.SetWebrtc("", "");
  events = Events();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["available"], true);
  EXPECT_EQ(Stream("oa_left").result["protocol"], "webrtc");
}

TEST_F(CameraServiceTest, OverTheModemTheLivePictureWaitsForLiveCellular) {
  service_.OnCamera(Stereo());
  service_.OnCamera(Obstacle());
  Events();

  service_.SetCellular(true);
  std::vector<Json> events = Events();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0]["available"], false);
  EXPECT_EQ(events[0]["reason"], "CELLULAR");
  ExpectRefused(Stream("oa_left"), "CELLULAR");

  service_.SetCellular(false);
  EXPECT_EQ(Events().size(), 2u);
  EXPECT_TRUE(Stream("oa_left").ok);
}

TEST_F(CameraServiceTest, TheStreamServerLetsOneSessionInPerToken) {
  service_.OnCamera(Stereo());
  const std::string token = TokenOf(Stream("stereo"));
  EXPECT_EQ(Reader("stereo", "", "").status, 401);
  EXPECT_EQ(Reader("stereo", std::string(32, 'f'), "s1").status, 401);
  EXPECT_EQ(Reader("other", token, "s1").status, 401);
  // The request before the session takes nothing.
  EXPECT_EQ(Reader("stereo", token, "").status, 200);
  EXPECT_EQ(Reader("stereo", token, "").status, 200);
  EXPECT_TRUE(service_.WebrtcSessions().empty());

  EXPECT_EQ(Reader("stereo", token, "s1").status, 200);
  EXPECT_EQ(service_.WebrtcSessions(), std::vector<std::string>{"s1"});
  EXPECT_EQ(Reader("stereo", token, "s1").status, 200);
  EXPECT_EQ(Reader("stereo", token, "s2").status, 401);
  EXPECT_EQ(Reader("stereo", token, "").status, 401);
  // mjpeg has no part in it.
  EXPECT_EQ(View("stereo", token, 1).status, 401);
}

TEST_F(CameraServiceTest, AWebrtcTokenRunsOutToo) {
  service_.OnCamera(Stereo());
  const std::string token = TokenOf(Stream("stereo"));
  steady_ += kTokenSeconds + 0.1;
  EXPECT_EQ(Reader("stereo", token, "").status, 401);
  EXPECT_EQ(Reader("stereo", token, "s1").status, 401);
}

TEST_F(CameraServiceTest, ASessionTheStreamServerLacksTwiceIsOver) {
  service_.OnCamera(Stereo());
  const std::string a = TokenOf(Stream("stereo"));
  const std::string b = TokenOf(Stream("stereo"));
  ASSERT_EQ(Reader("stereo", a, "s1").status, 200);
  ASSERT_EQ(Reader("stereo", b, "s2").status, 200);
  service_.OnSessions({"s1", "s2", "foreign"});
  service_.OnSessions({"s2"});
  EXPECT_EQ(service_.WebrtcSessions().size(), 2u);
  // Back in between: counted from the start again.
  service_.OnSessions({"s1", "s2"});
  service_.OnSessions({"s2"});
  EXPECT_EQ(service_.WebrtcSessions().size(), 2u);
  service_.OnSessions({"s2"});
  EXPECT_EQ(service_.WebrtcSessions(), std::vector<std::string>{"s2"});
  EXPECT_TRUE(Stream("stereo").ok);
  ExpectRefused(Stream("stereo"), "CAMERA_BUSY");
}

TEST_F(CameraServiceTest, TheEndOfTheStreamServerFreesItsPlaces) {
  service_.OnCamera(Stereo());
  service_.OnCamera(Obstacle());
  ASSERT_EQ(Reader("stereo", TokenOf(Stream("stereo")), "s1").status, 200);
  ASSERT_EQ(View("oa_left", TokenOf(Stream("oa_left")), 4).status, 200);
  service_.OnStreamServerGone();
  EXPECT_TRUE(service_.WebrtcSessions().empty());
  EXPECT_EQ(service_.MjpegCameras(), std::vector<std::string>{"oa_left"});
  EXPECT_TRUE(Stream("stereo").ok);
}

TEST_F(CameraServiceTest, AWebrtcCameraThatCanNoLongerStreamHasItsSessionsKicked) {
  service_.OnCamera(Stereo());
  ASSERT_EQ(Reader("stereo", TokenOf(Stream("stereo")), "s1").status, 200);
  service_.TakeEffects();
  CameraEntry entry = Stereo();
  entry.available = false;
  entry.reason = "TOO_HOT";
  service_.OnCamera(entry);
  const Effects effects = service_.TakeEffects();
  EXPECT_EQ(effects.kick, std::vector<std::string>{"s1"});
  EXPECT_TRUE(effects.close.empty());
  EXPECT_TRUE(service_.WebrtcSessions().empty());
}

TEST_F(CameraServiceTest, AProtocolThatIsGoneLosesItsViewers) {
  CameraEntry both = ObstacleWithWebrtc();
  both.width = 1280;
  both.height = 720;
  service_.OnCamera(both);
  ASSERT_EQ(Reader("oa_left", TokenOf(Call("camera.stream", {{"id", "oa_left"}, {"protocol", "webrtc"}})), "s1").status,
            200);
  ASSERT_EQ(View("oa_left", TokenOf(Call("camera.stream", {{"id", "oa_left"}, {"protocol", "mjpeg"}})), 7).status,
            200);
  Events();

  CameraEntry jpeg = Obstacle();
  service_.OnCamera(jpeg);
  Effects effects = service_.TakeEffects();
  ASSERT_EQ(effects.events.size(), 1u);
  EXPECT_EQ(effects.events[0], Json::parse(R"({"camera_id":"oa_left","available":true,"protocols":["mjpeg"],
      "width":640,"height":480,"severity":"info","resume":"auto"})"));
  EXPECT_EQ(effects.kick, std::vector<std::string>{"s1"});
  EXPECT_TRUE(effects.close.empty());
  EXPECT_TRUE(service_.WebrtcSessions().empty());
  EXPECT_EQ(service_.MjpegCameras(), std::vector<std::string>{"oa_left"});

  // Another size alone ends nobody.
  jpeg.width = 320;
  jpeg.height = 240;
  service_.OnCamera(jpeg);
  ASSERT_EQ(Events().size(), 1u);
  effects = service_.TakeEffects();
  EXPECT_TRUE(effects.kick.empty());
  EXPECT_TRUE(effects.close.empty());
  EXPECT_EQ(service_.MjpegCameras(), std::vector<std::string>{"oa_left"});
}

TEST_F(CameraServiceTest, OnlyTheNodeMayUseTheApiOfTheStreamServer) {
  EXPECT_EQ(service_.api_user(), "mowbite");
  EXPECT_EQ(service_.api_password(), kApiPassword);
  const auto api = [&](const std::string& user, const std::string& password) {
    return Auth({{"ip", "127.0.0.1"}, {"user", user}, {"password", password}, {"action", "api"}, {"path", ""},
                 {"protocol", ""}, {"id", nullptr}, {"query", ""}}).status;
  };
  EXPECT_EQ(api("mowbite", kApiPassword), 200);
  EXPECT_EQ(api("mowbite", ""), 401);
  EXPECT_EQ(api("mowbite", "000102030405060708090a0b0c0d0e0e"), 401);
  EXPECT_EQ(api("admin", kApiPassword), 401);
  EXPECT_EQ(api("", ""), 401);
}

TEST_F(CameraServiceTest, WithoutRandomNumbersNobodyUsesTheApi) {
  CameraService service(ServiceConfig(), Clocks{[] { return 0.0; }, [] { return 0.0; }},
                        [](uint8_t*, size_t) { return false; }, [] { return "10.0.0.2"; });
  EXPECT_EQ(service.api_password(), "");
  const Json asked = {{"user", "mowbite"}, {"password", ""}, {"action", "api"}};
  EXPECT_EQ(service.OnAuth({1, 1, "POST", "/auth", "", asked.dump()}).status, 401);
  service.OnCamera(Obstacle());
  const std::optional<RpcOutcome> outcome = service.Call("camera.stream", {{"id", "oa_left"}});
  ASSERT_TRUE(outcome.has_value());
  EXPECT_EQ(outcome->code, mowbite_bridge::kInternalError);
}

TEST_F(CameraServiceTest, EverythingElseTheStreamServerAsksIsKeptOut) {
  service_.OnCamera(Stereo());
  const std::string token = TokenOf(Stream("stereo"));
  for (const char* action : {"publish", "playback", "metrics", "pprof", ""}) {
    EXPECT_EQ(Auth({{"action", action}, {"path", "stereo"}, {"protocol", "webrtc"}, {"id", "s1"},
                    {"query", "t=" + token}}).status, 401) << action;
  }
  for (const char* protocol : {"rtsp", "hls", "rtmp", "srt", ""}) {
    EXPECT_EQ(Auth({{"action", "read"}, {"path", "stereo"}, {"protocol", protocol}, {"id", "s1"},
                    {"query", "t=" + token}}).status, 401) << protocol;
  }
  EXPECT_EQ(Auth({{"action", 1}, {"path", 2}, {"protocol", 3}, {"id", 4}, {"query", 5}}).status, 401);
  EXPECT_EQ(service_.OnAuth({1, 1, "POST", "/auth", "", "[]"}).status, 400);
  EXPECT_EQ(service_.OnAuth({1, 1, "POST", "/auth", "", "{"}).status, 400);
  EXPECT_EQ(service_.OnAuth({1, 1, "GET", "/auth", "", "{}"}).status, 404);
  EXPECT_EQ(service_.OnAuth({1, 1, "POST", "/other", "", "{}"}).status, 404);
  // The token is still good for its session.
  EXPECT_EQ(Reader("stereo", token, "s1").status, 200);
}

// The place of the talk on the stream server, for mowbite_sound.
class TalkSeatTest : public ::testing::Test {
 protected:
  TalkSeatTest()
      : service_(TalkConfig(), Clocks{[this] { return steady_; }, [this] { return wall_; }}, Counting(),
                 [] { return std::string("198.51.100.20"); }) {
    service_.SetStreamUp(true);
  }

  static ServiceConfig TalkConfig() {
    ServiceConfig config;
    config.talk_path = "talk";
    return config;
  }

  HttpAnswer Auth(const Json& asked) {
    return service_.OnAuth({1, 1, "POST", "/auth", "", asked.dump()});
  }

  HttpAnswer Sender(const TalkSeat& seat, const std::string& session, const std::string& protocol = "webrtc",
                    const std::string& ip = "198.51.100.40") {
    const std::string url = seat.url;
    return Auth({{"ip", ip}, {"action", "publish"}, {"path", "talk"}, {"protocol", protocol},
                 {"id", session.empty() ? Json() : Json(session)}, {"query", url.substr(url.find('?') + 1)}});
  }

  HttpAnswer Reader(const std::string& key, const std::string& ip = "127.0.0.1", const std::string& user = "talk") {
    return Auth({{"ip", ip}, {"user", user}, {"password", key}, {"action", "read"}, {"path", "talk"},
                 {"protocol", "rtsp"}, {"id", "r1"}, {"query", ""}});
  }

  std::vector<std::pair<uint64_t, std::string>> News() {
    std::vector<std::pair<uint64_t, std::string>> news;
    for (const TalkNews& item : service_.TakeEffects().talk) news.emplace_back(item.number, item.state);
    return news;
  }

  double steady_ = 50.0;
  double wall_ = 1700000000.75;
  CameraService service_;
};

TEST_F(TalkSeatTest, GivesTheAppAWhipAddressAndTheReaderASourceWithAKey) {
  const TalkSeat seat = service_.OpenTalk();
  ASSERT_EQ(seat.refused, "") << seat.message;
  EXPECT_EQ(seat.url.rfind("http://198.51.100.20:8889/talk/whip?t=", 0), 0u) << seat.url;
  EXPECT_EQ(seat.expires, 1700000010);
  EXPECT_EQ(seat.source, "rtsp://127.0.0.1:8554/talk");
  EXPECT_EQ(seat.key.size(), 32u);
  EXPECT_EQ(seat.number, 1u);
  EXPECT_NE(seat.url.substr(seat.url.find("t=") + 2), seat.key);
}

TEST_F(TalkSeatTest, TheTalkGoesThroughTheEncryptedDoorWhenAsked) {
  const TalkSeat seat = service_.OpenTalk(true);
  EXPECT_EQ(seat.url.rfind("https://198.51.100.20:8443/camera/webrtc/talk/whip?t=", 0), 0u) << seat.url;
  EXPECT_EQ(Sender(seat, "s1").status, 200);
}

TEST_F(TalkSeatTest, OneSenderWithTheTokenAndNoSecond) {
  const TalkSeat seat = service_.OpenTalk();
  EXPECT_EQ(Sender(seat, "").status, 200);
  EXPECT_TRUE(News().empty());
  EXPECT_EQ(Sender(seat, "s1").status, 200);
  EXPECT_EQ(News(), (std::vector<std::pair<uint64_t, std::string>>{{1, "sending"}}));
  EXPECT_EQ(Sender(seat, "s1").status, 200);
  EXPECT_TRUE(News().empty());
  // A double tap or an old token never takes the path from the first sender.
  EXPECT_EQ(Sender(seat, "s2").status, 401);
  TalkSeat wrong = seat;
  wrong.url = seat.url.substr(0, seat.url.find("t=") + 2) + "00";
  EXPECT_EQ(Sender(wrong, "s3").status, 401);
  EXPECT_EQ(service_.WebrtcSessions(), std::vector<std::string>{"s1"});
}

TEST_F(TalkSeatTest, TheReaderOnlyFromThisHostOverRtspWithTheKeyOfThePlace) {
  const TalkSeat seat = service_.OpenTalk();
  EXPECT_EQ(Reader(seat.key).status, 200);
  EXPECT_EQ(Reader(seat.key, "198.51.100.40").status, 401);
  EXPECT_EQ(Reader(seat.key, "127.0.0.1", "other").status, 401);
  EXPECT_EQ(Reader("").status, 401);
  EXPECT_EQ(Reader(seat.key.substr(1) + "0").status, 401);
  // Nobody reads the talk over WebRTC, nor sends to it with the key.
  EXPECT_EQ(Auth({{"ip", "198.51.100.40"}, {"action", "read"}, {"path", "talk"}, {"protocol", "webrtc"},
                  {"id", "v1"}, {"query", seat.url.substr(seat.url.find('?') + 1)}}).status, 401);
  EXPECT_EQ(Auth({{"ip", "127.0.0.1"}, {"user", "talk"}, {"password", seat.key}, {"action", "publish"},
                  {"path", "talk"}, {"protocol", "rtsp"}, {"query", ""}}).status, 401);
  // The next place has another key.
  const TalkSeat next = service_.OpenTalk();
  EXPECT_EQ(Reader(seat.key).status, 401);
  EXPECT_EQ(Reader(next.key).status, 200);
  service_.CloseTalk();
  EXPECT_EQ(Reader(next.key).status, 401);
}

TEST_F(TalkSeatTest, AnEndPutsTheSenderOffThePath) {
  const TalkSeat seat = service_.OpenTalk();
  ASSERT_EQ(Sender(seat, "s1").status, 200);
  News();
  service_.CloseTalk();
  Effects effects = service_.TakeEffects();
  EXPECT_EQ(effects.kick, std::vector<std::string>{"s1"});
  ASSERT_EQ(effects.talk.size(), 1u);
  EXPECT_EQ(effects.talk[0].state, "over");
  EXPECT_EQ(Sender(seat, "s1").status, 401);
  service_.CloseTalk();
  EXPECT_TRUE(service_.TakeEffects().talk.empty());

  // A new place ends the one before.
  const TalkSeat first = service_.OpenTalk();
  ASSERT_EQ(Sender(first, "s2").status, 200);
  News();
  const TalkSeat second = service_.OpenTalk();
  effects = service_.TakeEffects();
  EXPECT_EQ(effects.kick, std::vector<std::string>{"s2"});
  ASSERT_EQ(effects.talk.size(), 1u);
  EXPECT_EQ(effects.talk[0].number, first.number);
  EXPECT_EQ(second.number, first.number + 1);
}

TEST_F(TalkSeatTest, APlaceWhoseSenderDidNotComeInTimeEnds) {
  const TalkSeat seat = service_.OpenTalk();
  steady_ += kTokenSeconds;
  service_.Tick();
  EXPECT_TRUE(News().empty());
  steady_ += 0.5;
  service_.Tick();
  EXPECT_EQ(News(), (std::vector<std::pair<uint64_t, std::string>>{{1, "over"}}));
  EXPECT_EQ(Sender(seat, "s1").status, 401);
  EXPECT_EQ(Reader(seat.key).status, 401);
}

TEST_F(TalkSeatTest, ASenderTheStreamServerLostEndsThePlace) {
  const TalkSeat seat = service_.OpenTalk();
  ASSERT_EQ(Sender(seat, "s1").status, 200);
  News();
  service_.OnSessions({"s1"});
  service_.OnSessions({});
  EXPECT_TRUE(News().empty());
  service_.OnSessions({});
  EXPECT_EQ(News(), (std::vector<std::pair<uint64_t, std::string>>{{1, "over"}}));
  EXPECT_TRUE(service_.TakeEffects().kick.empty());
  EXPECT_TRUE(service_.WebrtcSessions().empty());

  const TalkSeat next = service_.OpenTalk();
  ASSERT_EQ(Sender(next, "s2").status, 200);
  News();
  service_.OnStreamServerGone();
  EXPECT_EQ(News(), (std::vector<std::pair<uint64_t, std::string>>{{2, "over"}}));
  EXPECT_EQ(Reader(next.key).status, 401);
}

TEST_F(TalkSeatTest, ASenderOverRtspOnlyFromThisHostAndNeverKicked) {
  const TalkSeat seat = service_.OpenTalk();
  EXPECT_EQ(Sender(seat, "", "rtsp").status, 401);
  EXPECT_EQ(Sender(seat, "", "rtsp", "127.0.0.1").status, 200);
  EXPECT_EQ(News(), (std::vector<std::pair<uint64_t, std::string>>{{1, "sending"}}));
  // The API of WebRTC does not know it: it is not asked for, and a missing session does not end it.
  EXPECT_TRUE(service_.WebrtcSessions().empty());
  service_.OnSessions({});
  service_.OnSessions({});
  EXPECT_TRUE(News().empty());
  service_.CloseTalk();
  const Effects effects = service_.TakeEffects();
  EXPECT_TRUE(effects.kick.empty());
  EXPECT_EQ(effects.talk.size(), 1u);
}

TEST_F(TalkSeatTest, NoPlaceWithoutStreamServerPathOrRouteNorOverTheModem) {
  service_.SetStreamUp(false);
  EXPECT_EQ(service_.OpenTalk().refused, "NO_MEDIA_SERVER");
  service_.SetStreamUp(true);
  service_.SetCellular(true);
  EXPECT_EQ(service_.OpenTalk().refused, "CELLULAR");
  service_.SetCellular(false);
  EXPECT_EQ(service_.OpenTalk().refused, "");

  CameraService no_path(ServiceConfig(), Clocks{[] { return 1.0; }, [] { return 2.0; }}, Counting(),
                        [] { return std::string("198.51.100.20"); });
  no_path.SetStreamUp(true);
  EXPECT_EQ(no_path.OpenTalk().refused, "NO_MEDIA_SERVER");
  CameraService no_route(TalkConfig(), Clocks{[] { return 1.0; }, [] { return 2.0; }}, Counting(),
                         [] { return std::string(); });
  no_route.SetStreamUp(true);
  EXPECT_EQ(no_route.OpenTalk().refused, "NO_MEDIA_SERVER");
  // Without a path for the talk it is asked for like any other path: nobody gets in.
  EXPECT_EQ(no_path.OnAuth({1, 1, "POST", "/auth", "",
                            Json({{"ip", "127.0.0.1"}, {"action", "publish"}, {"path", "talk"}, {"protocol", "rtsp"},
                                  {"query", "t=x"}}).dump()}).status, 401);
}

class UnlockTest : public CameraServiceTest {
 protected:
  UnlockTest() {
    CameraEntry entry = Obstacle();
    entry.available = false;
    entry.reason = "LOCKED_AFTER_CRASH";
    entry.detail = "kernel crash 05:59";
    service_.OnCamera(entry);
    service_.OnCamera(Stereo());
  }

  void AtRest() {
    service_.OnRobotState("IDLE", "");
    service_.OnBlade(false);
  }

  std::optional<RpcOutcome> Begin(const Json& params) {
    camera_.clear();
    return service_.BeginUnlock("r1", params, &camera_);
  }

  void ExpectUnlockRefused(const RpcOutcome& outcome, const std::string& reason) {
    ExpectRefused(outcome, reason, "CAMERA_UNLOCK_REFUSED");
  }

  void ExpectUnlockRefused(const std::optional<RpcOutcome>& outcome, const std::string& reason) {
    ASSERT_TRUE(outcome.has_value()) << reason;
    ExpectUnlockRefused(*outcome, reason);
  }

  std::string camera_;
};

TEST_F(UnlockTest, OnlyALockedCameraOfTheListAndOnlyAtRest) {
  AtRest();
  for (const Json& params : {Json::object(), Json{{"id", 3}}, Json{{"id", "rear"}}}) {
    const std::optional<RpcOutcome> outcome = Begin(params);
    ASSERT_TRUE(outcome.has_value());
    EXPECT_EQ(outcome->code, mowbite_bridge::kInvalidParams) << params.dump();
  }
  ExpectUnlockRefused(Begin({{"id", "stereo"}}), "NOT_LOCKED");
  EXPECT_FALSE(Begin({{"id", "oa_left"}}).has_value());
  EXPECT_EQ(camera_, "oa_left");
}

TEST_F(UnlockTest, NotWhileTheMowerWorksOrItsStateIsUnknown) {
  const Json params = {{"id", "oa_left"}};
  // Nothing came yet.
  ExpectUnlockRefused(Begin(params), "NOT_AT_REST");
  service_.OnBlade(false);
  for (const auto& [state, sub_state] : std::vector<std::pair<std::string, std::string>>{
           {"MOWING", ""}, {"DOCKING", ""}, {"PAUSED", ""}, {"IDLE", "MANUAL"}, {"IDLE", "CALIBRATION"},
           {"SETUP", ""}}) {
    service_.OnRobotState(state, sub_state);
    ExpectUnlockRefused(Begin(params), "NOT_AT_REST");
  }
  service_.OnRobotState("IDLE", "");
  EXPECT_FALSE(Begin(params).has_value());
  service_.OnBlade(true);
  ExpectUnlockRefused(Begin(params), "NOT_AT_REST");
  service_.OnBlade(false);
  EXPECT_FALSE(Begin(params).has_value());

  // Each report counts only while it is recent.
  steady_ += kHardwareMaxAge + 0.1;
  ExpectUnlockRefused(Begin(params), "NOT_AT_REST");
  service_.OnBlade(false);
  EXPECT_FALSE(Begin(params).has_value());
  steady_ += kStateMaxAge;
  service_.OnBlade(false);
  ExpectUnlockRefused(Begin(params), "NOT_AT_REST");
}

TEST_F(UnlockTest, AnswersWithWhatTheServiceDid) {
  const RpcOutcome unlocked =
      service_.EndUnlock("oa_left", {UnlockReply::Kind::kAnswered, true, "  kernel crash 05:59\nsecond line"});
  ASSERT_TRUE(unlocked.ok) << unlocked.message;
  EXPECT_EQ(unlocked.result, Json::parse(R"({"unlocked":true,"reason":"kernel crash 05:59"})"));

  ExpectUnlockRefused(service_.EndUnlock("oa_left", {UnlockReply::Kind::kAnswered, false, "not locked"}),
                      "NOT_LOCKED");
  const RpcOutcome failed =
      service_.EndUnlock("oa_left", {UnlockReply::Kind::kAnswered, false, "read-only file system"});
  ExpectUnlockRefused(failed, "FAILED");
  EXPECT_EQ(failed.data.value("detail", ""), "read-only file system");
  ExpectUnlockRefused(service_.EndUnlock("oa_left", {UnlockReply::Kind::kNoService, false, ""}), "UNSUPPORTED");
  ExpectUnlockRefused(service_.EndUnlock("oa_left", {UnlockReply::Kind::kTimeout, false, ""}), "TIMEOUT");
}

TEST_F(UnlockTest, ACallIsSentOnceItsServiceIsThereAndAnsweredOnce) {
  AtRest();
  ASSERT_FALSE(Begin({{"id", "oa_left"}}).has_value());
  EXPECT_TRUE(service_.SendUnlocks([](const std::string&) { return false; }).empty());
  const std::vector<UnlockCall> calls =
      service_.SendUnlocks([](const std::string& id) { return id == "oa_left"; });
  ASSERT_EQ(calls.size(), 1u);
  EXPECT_EQ(calls[0].camera, "oa_left");
  EXPECT_TRUE(service_.SendUnlocks([](const std::string&) { return true; }).empty());
  steady_ += kUnlockSeconds - 0.1;
  EXPECT_TRUE(service_.ExpiredUnlocks().empty());
  const std::optional<UnlockAnswer> answer =
      service_.AnswerUnlock(calls[0].key, {UnlockReply::Kind::kAnswered, true, "kernel crash 05:59"});
  ASSERT_TRUE(answer.has_value());
  EXPECT_EQ(answer->request_id, "r1");
  EXPECT_EQ(answer->camera, "oa_left");
  EXPECT_TRUE(answer->outcome.ok);
  EXPECT_FALSE(service_.AnswerUnlock(calls[0].key, {UnlockReply::Kind::kAnswered, true, ""}).has_value());
  steady_ += 1.0;
  EXPECT_TRUE(service_.ExpiredUnlocks().empty());
}

TEST_F(UnlockTest, AWaitingCallIsSentOnlyWhileTheMowerIsStillAtRest) {
  AtRest();
  ASSERT_FALSE(Begin({{"id", "oa_left"}}).has_value());
  EXPECT_TRUE(service_.SendUnlocks([](const std::string&) { return false; }).empty());
  service_.OnRobotState("MOWING", "");
  EXPECT_TRUE(service_.SendUnlocks([](const std::string&) { return true; }).empty());
  const std::vector<UnlockAnswer> refused = service_.ExpiredUnlocks();
  ASSERT_EQ(refused.size(), 1u);
  EXPECT_EQ(refused[0].request_id, "r1");
  ExpectUnlockRefused(refused[0].outcome, "NOT_AT_REST");
  AtRest();
  EXPECT_TRUE(service_.SendUnlocks([](const std::string&) { return true; }).empty());
  EXPECT_TRUE(service_.ExpiredUnlocks().empty());
}

TEST_F(UnlockTest, WithoutTheServiceOrItsAnswerACallEndsAfterItsTime) {
  AtRest();
  const Json params = {{"id", "oa_left"}};
  ASSERT_FALSE(service_.BeginUnlock("silent", params, &camera_).has_value());
  const std::vector<UnlockCall> calls = service_.SendUnlocks([](const std::string&) { return true; });
  ASSERT_EQ(calls.size(), 1u);
  steady_ += 1.0;
  ASSERT_FALSE(service_.BeginUnlock("missing", params, &camera_).has_value());
  EXPECT_TRUE(service_.SendUnlocks([](const std::string&) { return false; }).empty());
  steady_ += kUnlockSeconds - 1.0 + 0.01;
  std::vector<UnlockAnswer> expired = service_.ExpiredUnlocks();
  ASSERT_EQ(expired.size(), 1u);
  EXPECT_EQ(expired[0].request_id, "silent");
  ExpectUnlockRefused(expired[0].outcome, "TIMEOUT");
  // An answer after its time finds no call.
  EXPECT_FALSE(service_.AnswerUnlock(calls[0].key, {UnlockReply::Kind::kAnswered, true, ""}).has_value());
  steady_ += 1.0;
  expired = service_.ExpiredUnlocks();
  ASSERT_EQ(expired.size(), 1u);
  EXPECT_EQ(expired[0].request_id, "missing");
  ExpectUnlockRefused(expired[0].outcome, "UNSUPPORTED");
  EXPECT_TRUE(service_.ExpiredUnlocks().empty());
}

TEST_F(UnlockTest, TheReasonIsOneShortLineOfWholeCharacters) {
  const std::string long_line = std::string(199, 'a') + "\xc3\xa4" + std::string(10, 'b');
  const RpcOutcome unlocked = service_.EndUnlock("oa_left", {UnlockReply::Kind::kAnswered, true, long_line});
  EXPECT_EQ(unlocked.result.value("reason", ""), std::string(199, 'a'));
  const RpcOutcome empty = service_.EndUnlock("oa_left", {UnlockReply::Kind::kAnswered, true, "\r\n"});
  EXPECT_EQ(empty.result.value("reason", "x"), "");
}

}  // namespace
}  // namespace mowbite_camera
