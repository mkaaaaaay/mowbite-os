#include <gtest/gtest.h>

#include <deque>
#include <string>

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

TEST(Inbox, AStopGoesInAndFirstWhenTheRestIsFull) {
  Inbox inbox;
  std::size_t taken = 0;
  while (inbox.Post(Message(kRequestTopic))) ++taken;
  EXPECT_EQ(taken, kMaxInbox);
  EXPECT_FALSE(inbox.Post(Message("action")));
  EXPECT_TRUE(inbox.Post(Message(kStopTopic)));
  std::size_t dropped = 0;
  const std::deque<Arrival> arrivals = inbox.Take(&dropped);
  ASSERT_EQ(arrivals.size(), kMaxInbox + 1);
  EXPECT_EQ(arrivals.front().topic, kStopTopic);
  EXPECT_EQ(dropped, 2u);
  EXPECT_TRUE(inbox.Take(&dropped).empty());
  EXPECT_EQ(dropped, 0u);
}

TEST(Inbox, BytesOfOtherMessagesLeaveRoomForStops) {
  Inbox inbox;
  while (inbox.Post(Message(kRequestTopic, kMaxRequestBytes))) {
  }
  EXPECT_TRUE(inbox.Post(Message(kStopTopic)));
  std::size_t dropped = 0;
  EXPECT_EQ(inbox.Take(&dropped).front().topic, kStopTopic);
}

TEST(Inbox, StopsHaveALimitOfTheirOwn) {
  Inbox inbox;
  EXPECT_FALSE(inbox.Post(Message(kStopTopic, kMaxInputBytes + 1)));
  std::size_t stops = 0;
  while (inbox.Post(Message(kStopTopic))) ++stops;
  EXPECT_EQ(stops, kMaxInboxStops);
  EXPECT_TRUE(inbox.Post(Message(kRequestTopic)));
  std::size_t dropped = 0;
  EXPECT_EQ(inbox.Take(&dropped).size(), kMaxInboxStops + 1);
  EXPECT_EQ(dropped, 2u);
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
  std::size_t dropped = 0;
  const std::deque<Arrival> arrivals = inbox.Take(&dropped);
  ASSERT_GE(arrivals.size(), 4u);
  EXPECT_EQ(arrivals[0].topic, kRequestTopic);
  EXPECT_EQ(arrivals[1].kind, Arrival::kConnected);
  EXPECT_EQ(arrivals[2].topic, "action");
  EXPECT_EQ(arrivals.back().kind, Arrival::kConnected);
}

}  // namespace
}  // namespace mowbite_bridge
