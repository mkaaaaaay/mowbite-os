#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "mowbite_bridge/bridge_core.h"
#include "mowbite_bridge/inbox.h"

namespace mowbite_bridge {
namespace {

Arrival Message(const std::string& topic, std::size_t bytes = 10) {
  Arrival arrival;
  arrival.kind = Arrival::kMessage;
  arrival.topic = topic;
  arrival.payload = std::string(bytes, 'x');
  return arrival;
}

Arrival Connected() {
  Arrival arrival;
  arrival.kind = Arrival::kConnected;
  return arrival;
}

// The topics of all that waits, as they are taken; "" for a connection change.
std::vector<std::string> TakeAll(Inbox& inbox) {
  std::vector<std::string> topics;
  while (const auto arrival = inbox.Next()) topics.push_back(arrival->topic);
  return topics;
}

using Topics = std::vector<std::string>;

TEST(Inbox, AStopGoesInAndFirstWhenTheRestIsFull) {
  Inbox inbox;
  std::size_t taken = 0;
  while (inbox.Post(Message(kHostStatusTopic))) ++taken;
  EXPECT_EQ(taken, kMaxInbox);
  EXPECT_FALSE(inbox.Post(Message("action")));
  EXPECT_TRUE(inbox.Post(Message(kStopTopic)));
  const Topics topics = TakeAll(inbox);
  ASSERT_EQ(topics.size(), kMaxInbox + 1);
  EXPECT_EQ(topics.front(), kStopTopic);
  EXPECT_EQ(inbox.TakeDropped(), 2u);
  EXPECT_EQ(inbox.TakeDropped(), 0u);
  // All of the room is back.
  for (std::size_t bytes = 0; bytes < kMaxInboxBytes; bytes += kMaxRequestBytes) {
    EXPECT_TRUE(inbox.Post(Message(kRequestTopic, kMaxRequestBytes)));
  }
}

TEST(Inbox, ARequestFromAwayMayBeAsBigAsOneFromHome) {
  Inbox inbox;
  EXPECT_TRUE(inbox.Post(Message("rpc/remote/app-1/request", kMaxRequestBytes)));
  EXPECT_FALSE(inbox.Post(Message("rpc/remote/app-1/request", kMaxRequestBytes + 1)));
}

TEST(Inbox, AStopIsNextWhileTheRestIsWorkedOn) {
  Inbox inbox;
  for (int i = 0; i < 3; ++i) EXPECT_TRUE(inbox.Post(Message(kHostStatusTopic)));
  EXPECT_EQ(inbox.Next()->topic, kHostStatusTopic);
  EXPECT_TRUE(inbox.Post(Message(kStopTopic)));
  EXPECT_EQ(TakeAll(inbox), (Topics{kStopTopic, kHostStatusTopic, kHostStatusTopic}));
}

TEST(Inbox, AStopEndsTheCommandsBeforeItAndNoneAfter) {
  Inbox inbox;
  const Topics commands = {"action", "teleop", kRequestTopic, kConfirmedTopic, "rpc/app/d-abcdefghij/request",
                           "rpc/remote/app-1/request"};
  const Topics host = {kAuthStatusTopic, kHostStatusTopic, kHostEventTopic, kHostRouteTopic, kHostCellularTopic};
  for (const Topics& topics : {commands, host}) {
    for (const auto& topic : topics) EXPECT_TRUE(inbox.Post(Message(topic)));
  }
  EXPECT_TRUE(inbox.Post(Connected()));
  EXPECT_TRUE(inbox.Post(Message(kStopTopic)));
  EXPECT_TRUE(inbox.Post(Message(kRequestTopic)));
  EXPECT_EQ(inbox.TakeDropped(), commands.size());
  Topics expected = {kStopTopic};
  expected.insert(expected.end(), host.begin(), host.end());
  expected.insert(expected.end(), {"", kRequestTopic});
  EXPECT_EQ(TakeAll(inbox), expected);
}

TEST(Inbox, AStopLeavesTheCommandsThatOnlyEndSomething) {
  const auto post = [](Inbox& inbox, const std::string& topic, const std::string& payload, bool retained = false) {
    Arrival arrival = Message(topic);
    arrival.payload = payload;
    arrival.retained = retained;
    EXPECT_TRUE(inbox.Post(arrival));
  };
  const auto request = [](const std::string& method, const std::string& params = "{}") {
    return R"({"jsonrpc":"2.0","id":"a","method":")" + method + R"(","params":)" + params + "}";
  };
  Inbox inbox;
  const std::string app = "rpc/app/d-abcdefghij/request";
  post(inbox, kRequestTopic, request("mowing.abort"));
  post(inbox, "action", "mowing.pause");
  post(inbox, "action", "mower_logic:mowing/pause");
  post(inbox, app, request("mowing.reset_job"));
  post(inbox, "rpc/remote/app-1/request", request("docking.abort"));
  post(inbox, kConfirmedTopic, request("manual_mowing.blade_off"));
  // None of these.
  post(inbox, "action", "mowing.start");
  post(inbox, kRequestTopic, request("mowing.start", R"({"client":"mowing.abort","method":"mowing.abort"})"));
  post(inbox, kRequestTopic, request("emergency.reset"));
  post(inbox, kRequestTopic, request("mowing.abort", "\"" + std::string(1000, 'x') + "\""));
  post(inbox, kRequestTopic, R"(["mowing.abort"])");
  post(inbox, kRequestTopic, R"({"method":["mowing.abort"]})");
  post(inbox, kRequestTopic, request("mowing.abort"), true);
  post(inbox, "teleop", "mowing.abort");
  EXPECT_TRUE(inbox.Post(Message(kStopTopic)));
  EXPECT_EQ(inbox.TakeDropped(), 8u);
  EXPECT_EQ(TakeAll(inbox), (Topics{kStopTopic, kRequestTopic, "action", "action", app, "rpc/remote/app-1/request",
                                     kConfirmedTopic}));
}

// The broker sends it again at every connect, and it stops nothing.
TEST(Inbox, AStopTheBrokerKeptEndsNoCommand) {
  Inbox inbox;
  EXPECT_TRUE(inbox.Post(Message("action")));
  Arrival kept = Message(kStopTopic);
  kept.retained = true;
  EXPECT_TRUE(inbox.Post(kept));
  EXPECT_EQ(inbox.TakeDropped(), 0u);
  EXPECT_EQ(TakeAll(inbox), (Topics{kStopTopic, "action"}));
}

// The stops that fill the lane would run before the command.
TEST(Inbox, AStopThatFindsItsLaneFullEndsTheCommandsToo) {
  Inbox inbox;
  while (inbox.Post(Message(kStopTopic))) {
  }
  EXPECT_TRUE(inbox.Post(Message("action")));
  EXPECT_FALSE(inbox.Post(Message(kStopTopic)));
  EXPECT_EQ(TakeAll(inbox), Topics(kMaxInboxStops, kStopTopic));
}

TEST(Inbox, BytesOfOtherMessagesLeaveRoomForStops) {
  Inbox inbox;
  while (inbox.Post(Message(kRequestTopic, kMaxRequestBytes))) {
  }
  EXPECT_TRUE(inbox.Post(Message(kStopTopic)));
  EXPECT_EQ(inbox.Next()->topic, kStopTopic);
}

TEST(Inbox, StopsHaveALimitOfTheirOwn) {
  Inbox inbox;
  EXPECT_TRUE(inbox.Post(Message("action")));
  EXPECT_FALSE(inbox.Post(Message(kStopTopic, kMaxInputBytes + 1)));
  EXPECT_EQ(TakeAll(inbox), Topics{"action"});
  std::size_t stops = 0;
  while (inbox.Post(Message(kStopTopic))) ++stops;
  EXPECT_EQ(stops, kMaxInboxStops);
  EXPECT_TRUE(inbox.Post(Message(kRequestTopic)));
  EXPECT_EQ(TakeAll(inbox).size(), kMaxInboxStops + 1);
  EXPECT_EQ(inbox.TakeDropped(), 2u);
}

TEST(Inbox, OtherArrivalsKeepTheirOrderAndConnectionChangesAlwaysGoIn) {
  Inbox inbox;
  EXPECT_FALSE(inbox.Post(Message(kRequestTopic, kMaxRequestBytes + 1)));
  EXPECT_FALSE(inbox.Post(Message("action", kMaxInputBytes + 1)));
  EXPECT_TRUE(inbox.Post(Message(kRequestTopic, kMaxRequestBytes)));
  EXPECT_TRUE(inbox.Post(Connected()));
  EXPECT_TRUE(inbox.Post(Message("action")));
  while (inbox.Post(Message("action"))) {
  }
  EXPECT_TRUE(inbox.Post(Connected()));
  const Topics topics = TakeAll(inbox);
  ASSERT_GE(topics.size(), 4u);
  EXPECT_EQ(topics[0], kRequestTopic);
  EXPECT_EQ(topics[1], "");
  EXPECT_EQ(topics[2], "action");
  EXPECT_EQ(topics.back(), "");
}

}  // namespace
}  // namespace mowbite_bridge
