#include <gtest/gtest.h>

#include "xcore_driver/link.h"
#include "xcore_driver/services.h"

using namespace xcore;

namespace {

const Endpoint kBoard{0xAC104E96, 49154};  // 172.16.78.150
const Endpoint kHost{0xAC104E01, 50000};   // 172.16.78.1

LinkConfig Config() {
  LinkConfig c;
  c.host = kHost;
  Writer ticks;
  ticks.F64(2025.0);
  Writer distance;
  distance.F64(0.3556);
  c.services[kEmergencyService] = {};
  c.services[kDiffDriveService] = {{diff_drive::kRegTicksPerMeter, ticks.Take()},
                                   {diff_drive::kRegWheelDistance, distance.Take()}};
  return c;
}

Bytes AnnouncementPacket(uint16_t sid, const ServiceDescription& description, uint16_t port = kBoard.port,
                         const std::string& ip = "172.16.78.150") {
  Announcement a;
  a.service_id = sid;
  a.ip = ip;
  a.port = port;
  a.description = description;
  Header h;
  h.type = MessageType::kAdvertisement;
  h.flags = kFlagReboot;
  return EncodePacket(h, EncodeAnnouncement(a));
}

Bytes FromBoard(uint16_t sid, MessageType type, uint8_t arg1 = 0, uint16_t arg2 = 0, const Bytes& payload = {},
                uint64_t timestamp = 0) {
  Header h;
  h.type = type;
  h.service_id = sid;
  h.arg1 = arg1;
  h.arg2 = arg2;
  h.timestamp = timestamp;
  return EncodePacket(h, payload);
}

struct Harness {
  Harness() = default;
  explicit Harness(const LinkConfig& config) : link(config) {
  }

  XcoreLink link{Config()};
  std::vector<LinkEvent> events;
  std::vector<Output> outputs;

  void Announce(uint16_t sid, const ServiceDescription& d, double now, uint16_t port = kBoard.port) {
    auto bytes = AnnouncementPacket(sid, d, port);
    link.OnAnnouncement(bytes.data(), bytes.size(), kBoard.ip, now, events);
  }
  void Receive(const Bytes& bytes, double now, Endpoint from = kBoard) {
    link.OnDatagram(bytes.data(), bytes.size(), from, now, outputs, events);
  }
  std::vector<Packet> Tick(double now) {
    std::vector<Packet> packets;
    for (const auto& d : link.Tick(now, events)) {
      EXPECT_EQ(d.to, kBoard);
      packets.push_back(*DecodePacket(d.bytes.data(), d.bytes.size()));
    }
    return packets;
  }
  bool Has(LinkEvent::Kind kind, uint16_t sid) const {
    for (const auto& e : events) {
      if (e.kind == kind && e.service_id == sid) return true;
    }
    return false;
  }
};

}  // namespace

TEST(Link, ClaimsAnAnnouncedService) {
  Harness h;
  EXPECT_TRUE(h.Tick(0).empty());
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  auto out = h.Tick(0);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].header.type, MessageType::kClaim);
  EXPECT_EQ(out[0].header.service_id, kEmergencyService);
  EXPECT_EQ(out[0].header.arg1, kClaimRequest);
  // Host address as a number, little endian; port; interval in µs.
  EXPECT_EQ(out[0].payload, (Bytes{0x01, 0x4E, 0x10, 0xAC, 0x50, 0xC3, 0x40, 0x42, 0x0F, 0x00}));
  // Repeated every second until acknowledged.
  EXPECT_TRUE(h.Tick(0.5).empty());
  EXPECT_EQ(h.Tick(1.0).size(), 1u);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 1.1);
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kRunning);
  EXPECT_TRUE(h.Has(LinkEvent::Kind::kRunning, kEmergencyService));
  EXPECT_TRUE(h.Tick(2.0).empty());
  // The same announcement again changes nothing.
  h.Announce(kEmergencyService, ExpectedEmergency(), 2.0);
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kRunning);
}

TEST(Link, ConfiguresAServiceWithRegisters) {
  Harness h;
  h.Announce(kDiffDriveService, ExpectedDiffDrive(1), 0);
  h.Tick(0);
  h.Receive(FromBoard(kDiffDriveService, MessageType::kClaim, kClaimAck), 0.1);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kConfiguring);
  auto out = h.Tick(0.1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].header.type, MessageType::kTransaction);
  EXPECT_EQ(out[0].header.arg1, kTransactionConfig);
  auto sections = DecodeSections(out[0].payload);
  ASSERT_TRUE(sections);
  ASSERT_EQ(sections->size(), 2u);
  EXPECT_EQ(Reader((*sections)[1].value).F64(), 0.3556);
  // A request after the configuration went out: it is sent again.
  h.Receive(FromBoard(kDiffDriveService, MessageType::kConfigurationRequest), 1.1);
  ASSERT_EQ(h.Tick(1.1).size(), 1u);
  EXPECT_TRUE(h.Tick(1.5).empty());
  // Data makes it run at once.
  Writer ticks;
  ticks.U32(5);
  ticks.U32(7);
  h.Receive(FromBoard(kDiffDriveService, MessageType::kTransaction, kTransactionData, 0,
                      EncodeSections({{diff_drive::kOutTicks, ticks.Take()}, {diff_drive::kOutLeftStatus, {200}}}),
                      123456),
            1.6);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kRunning);
  ASSERT_EQ(h.outputs.size(), 2u);
  EXPECT_EQ(h.outputs[0].channel_id, diff_drive::kOutTicks);
  EXPECT_EQ(h.outputs[0].board_time_us, 123456u);
  // A running service that asks again lost its configuration.
  h.Receive(FromBoard(kDiffDriveService, MessageType::kConfigurationRequest), 2.0);
  EXPECT_TRUE(h.Has(LinkEvent::Kind::kRestarted, kDiffDriveService));
  EXPECT_EQ(h.Tick(2.0).size(), 1u);
}

TEST(Link, RunsAfterTheRequestsStop) {
  Harness h;
  h.Announce(kDiffDriveService, ExpectedDiffDrive(1), 0);
  h.Tick(0);
  // The acknowledgement got lost, a request comes instead.
  h.Receive(FromBoard(kDiffDriveService, MessageType::kConfigurationRequest), 1.0);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kConfiguring);
  h.Tick(1.0);
  h.Receive(FromBoard(kDiffDriveService, MessageType::kHeartbeat), 1.4);
  h.Receive(FromBoard(kDiffDriveService, MessageType::kHeartbeat), 1.9);
  h.Tick(2.0);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kConfiguring);
  h.Receive(FromBoard(kDiffDriveService, MessageType::kHeartbeat), 2.4);
  h.Tick(2.5);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kRunning);
}

TEST(Link, RefusesServicesThatDoNotMatch) {
  Harness h;
  ServiceDescription other = ExpectedDiffDrive(2);
  other.version = 3;
  h.Announce(kDiffDriveService, other, 0);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kIncompatible);
  ASSERT_TRUE(h.Has(LinkEvent::Kind::kIncompatible, kDiffDriveService));
  EXPECT_TRUE(h.Tick(0).empty());
  // The same once more gives no second event.
  h.events.clear();
  h.Announce(kDiffDriveService, other, 1);
  EXPECT_TRUE(h.events.empty());
  // A register of another size than the configuration.
  ServiceDescription narrow = ExpectedDiffDrive(1);
  narrow.registers[0].type = *ParseValueType("float");
  h.Announce(kDiffDriveService, narrow, 2);
  ASSERT_FALSE(h.events.empty());
  EXPECT_NE(h.events.back().text.find("register 0"), std::string::npos);
  // A fitting one is claimed.
  h.Announce(kDiffDriveService, ExpectedDiffDrive(1), 3);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kClaiming);
  // Services not in the configuration are ignored.
  h.Announce(kMowerService, ExpectedMower(2), 3);
  EXPECT_EQ(h.link.State(kMowerService), ServiceState::kUnseen);
}

TEST(Link, ClaimsEveryVersionItKnows) {
  for (uint32_t version : {1u, 2u}) {
    Harness h;
    ServiceDescription announced = ExpectedDiffDrive(1);
    announced.version = version;
    h.Announce(kDiffDriveService, announced, 0);
    EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kClaiming) << version;
  }
}

TEST(Link, LosesASilentServiceAndClaimsItAgain) {
  Harness h;
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  h.Tick(0);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0.1);
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 0.55);
  EXPECT_TRUE(h.Tick(2.0).empty());
  auto out = h.Tick(2.1);
  EXPECT_TRUE(h.Has(LinkEvent::Kind::kLost, kEmergencyService));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].header.type, MessageType::kClaim);
  EXPECT_FALSE(h.link.Input(kEmergencyService, emergency::kInHighLevel, Bytes(4, 0)));
}

TEST(Link, NewEndpointIsARestart) {
  Harness h;
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  h.Tick(0);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0.1);
  h.Announce(kEmergencyService, ExpectedEmergency(), 0.5, 49160);
  EXPECT_TRUE(h.Has(LinkEvent::Kind::kRestarted, kEmergencyService));
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kClaiming);
  auto out = h.link.Tick(0.5, h.events);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].to.port, 49160);
  // The old endpoint is not heard any more.
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0.6);
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kClaiming);
  EXPECT_EQ(h.link.dropped(), 1u);
}

TEST(Link, NeverClaimsOnADebugOrBootPort) {
  for (uint16_t port : {8007, 10000, 65102, 65103, 65104}) {
    Harness h;
    h.Announce(kEmergencyService, ExpectedEmergency(), 0, port);
    EXPECT_TRUE(h.Has(LinkEvent::Kind::kIncompatible, kEmergencyService)) << port;
    EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kIncompatible);
    EXPECT_TRUE(h.link.Tick(0, h.events).empty()) << port;
  }
}

TEST(Link, InputsAndOutputsAreChecked) {
  Harness h;
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  h.Tick(0);
  EXPECT_FALSE(h.link.Input(kEmergencyService, emergency::kInHighLevel, Bytes(4, 0)));
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0.1);
  auto d = h.link.Input(kEmergencyService, emergency::kInHighLevel, Bytes{1, 0, 0, 0});
  ASSERT_TRUE(d);
  auto p = DecodePacket(d->bytes.data(), d->bytes.size());
  EXPECT_EQ(p->header.type, MessageType::kData);
  EXPECT_EQ(p->header.arg2, emergency::kInHighLevel);
  EXPECT_FALSE(h.link.Input(kEmergencyService, emergency::kInHighLevel, Bytes(6, 0)));
  EXPECT_FALSE(h.link.Input(kEmergencyService, 9, Bytes(4, 0)));
  // Output of the wrong size and from someone else are dropped.
  h.Receive(FromBoard(kEmergencyService, MessageType::kData, 0, emergency::kOutReason, Bytes{1, 0, 0}), 0.2);
  h.Receive(FromBoard(kEmergencyService, MessageType::kData, 0, emergency::kOutReason, Bytes{1, 0}), 0.2,
            Endpoint{0xAC104E05, 49154});
  EXPECT_TRUE(h.outputs.empty());
  h.Receive(FromBoard(kEmergencyService, MessageType::kData, 0, emergency::kOutReason, Bytes{1, 0}), 0.2);
  ASSERT_EQ(h.outputs.size(), 1u);
  EXPECT_EQ(h.link.dropped(), 2u);
}

TEST(Link, RtcmMayRunLongerThanAnnounced) {
  LinkConfig c;
  c.host = kHost;
  c.services[kGpsService] = {};
  XcoreLink link(c);
  std::vector<LinkEvent> events;
  std::vector<Output> outputs;
  auto a = AnnouncementPacket(kGpsService, ExpectedGps());
  link.OnAnnouncement(a.data(), a.size(), kBoard.ip, 0, events);
  link.Tick(0, events);
  auto ack = FromBoard(kGpsService, MessageType::kClaim, kClaimAck);
  link.OnDatagram(ack.data(), ack.size(), kBoard, 0.1, outputs, events);
  link.Tick(0.1, events);
  auto heartbeat = FromBoard(kGpsService, MessageType::kHeartbeat);
  link.OnDatagram(heartbeat.data(), heartbeat.size(), kBoard, 1.0, outputs, events);
  link.Tick(1.7, events);
  ASSERT_EQ(link.State(kGpsService), ServiceState::kRunning);
  EXPECT_TRUE(link.Input(kGpsService, gps::kInRtcm, Bytes(1000, 0xD3)));
  EXPECT_TRUE(link.Input(kGpsService, gps::kInRtcm, Bytes(kMaxPayload, 0xD3)));
  EXPECT_FALSE(link.Input(kGpsService, gps::kInRtcm, Bytes(kMaxPayload + 1, 0xD3)));
}

TEST(Link, Rpc) {
  Harness h;
  EXPECT_FALSE(h.link.CallRpc(kEmergencyService, 0, 0));
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  h.Tick(0);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0.1);
  ASSERT_TRUE(h.link.CallRpc(kEmergencyService, 1, 0.1));
  auto out = h.Tick(0.1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].header.type, MessageType::kRpcRequest);
  EXPECT_EQ(out[0].header.arg1, 1);
  uint16_t call = out[0].header.arg2;
  h.Receive(FromBoard(kEmergencyService, MessageType::kRpcResponse, 0, call, Bytes{1, 0}), 0.2);
  ASSERT_FALSE(h.events.empty());
  EXPECT_EQ(h.events.back().kind, LinkEvent::Kind::kRpcResult);
  EXPECT_EQ(h.events.back().function_id, 1);
  EXPECT_EQ(h.events.back().value, (Bytes{1, 0}));
  // Unanswered: three attempts a second apart, then it fails.
  h.link.CallRpc(kEmergencyService, 0, 1.0);
  int sent = 0;
  for (int i = 10; i <= 40; i++) {
    double t = i * 0.1;
    h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), t);
    sent += static_cast<int>(h.Tick(t).size());
  }
  EXPECT_EQ(sent, 3);
  EXPECT_TRUE(h.Has(LinkEvent::Kind::kRpcFailed, kEmergencyService));
}

namespace {

// Claims the emergency service at the given board port and lets it run; returns the time after.
double RunEmergency(Harness& h, double now, uint16_t port = kBoard.port) {
  h.link.Tick(now, h.events);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), now + 0.1, Endpoint{kBoard.ip, port});
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kRunning);
  return now + 0.1;
}

int Count(const Harness& h, LinkEvent::Kind kind) {
  int n = 0;
  for (const auto& e : h.events) n += e.kind == kind;
  return n;
}

}  // namespace

TEST(Link, TwoLossesAtTheSameEndpointMeanAnotherHost) {
  Harness h;
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  double t = RunEmergency(h, 0);
  // Another host claims it: the board answers there, this side hears nothing for 1.5 s.
  h.Tick(t + 1.6);
  EXPECT_EQ(Count(h, LinkEvent::Kind::kLost), 1);
  EXPECT_EQ(Count(h, LinkEvent::Kind::kContested), 0);
  t = RunEmergency(h, t + 1.6);
  h.Tick(t + 1.6);
  ASSERT_EQ(Count(h, LinkEvent::Kind::kContested), 1);
  for (const auto& e : h.events) {
    if (e.kind == LinkEvent::Kind::kContested) {
      EXPECT_NE(e.text.find("another host"), std::string::npos);
    }
  }
}

// Another host in the group cannot take a claimed service to itself; once the service went silent, it can.
TEST(Link, AnotherAddressMovesAServiceOnlyAfterItWentSilent) {
  Harness h;
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  const double t = RunEmergency(h, 0);
  constexpr uint32_t kOther = 0xAC104E97;  // 172.16.78.151
  const Bytes other = AnnouncementPacket(kEmergencyService, ExpectedEmergency(), 49160, "172.16.78.151");
  h.link.OnAnnouncement(other.data(), other.size(), kOther, t + 0.1, h.events);
  EXPECT_FALSE(h.Has(LinkEvent::Kind::kRestarted, kEmergencyService));
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kRunning);
  EXPECT_EQ(h.link.dropped(), 1u);
  // Silent for longer than service_timeout_s: lost, and the next announcement is taken from wherever it comes.
  h.link.Tick(t + 2.0, h.events);
  EXPECT_TRUE(h.Has(LinkEvent::Kind::kLost, kEmergencyService));
  h.link.OnAnnouncement(other.data(), other.size(), kOther, t + 2.1, h.events);
  auto out = h.link.Tick(t + 2.1, h.events);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].to, (Endpoint{kOther, 49160}));
}

TEST(Link, LossesAfterARestartOrFarApartAreNoContest) {
  Harness h;
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  double t = RunEmergency(h, 0);
  h.Tick(t + 1.6);
  // The board restarts and announces a new endpoint: the count starts again.
  h.Announce(kEmergencyService, ExpectedEmergency(), t + 2, 49160);
  t = RunEmergency(h, t + 2, 49160);
  h.link.Tick(t + 1.6, h.events);
  EXPECT_EQ(Count(h, LinkEvent::Kind::kContested), 0);
  // A loss while only claiming counts not; nor does one more than 10 s after the last.
  h.link.Tick(t + 5, h.events);
  t = RunEmergency(h, t + 11, 49160);
  h.link.Tick(t + 1.6, h.events);
  EXPECT_EQ(Count(h, LinkEvent::Kind::kLost), 3);
  EXPECT_EQ(Count(h, LinkEvent::Kind::kContested), 0);
}

TEST(Link, NeverWritesTheChargeCurrentOverride) {
  LinkConfig c = Config();
  Writer empty;
  empty.F32(24.5f);
  c.services[kPowerService] = {{power::kRegEmptyVoltage, empty.Take()},
                               {power::kRegOverrideChargeCurrentLimit, Bytes{1}}};
  XcoreLink link(c);
  ServiceDescription d = ExpectedPower();
  d.registers.push_back(Channel{power::kRegOverrideChargeCurrentLimit, "override", *ParseValueType("uint8_t")});
  Announcement a;
  a.service_id = kPowerService;
  a.ip = "172.16.78.150";
  a.port = kBoard.port;
  a.description = d;
  Header header;
  header.type = MessageType::kAdvertisement;
  auto bytes = EncodePacket(header, EncodeAnnouncement(a));
  std::vector<LinkEvent> events;
  std::vector<Output> outputs;
  link.OnAnnouncement(bytes.data(), bytes.size(), kBoard.ip, 0, events);
  link.Tick(0, events);
  auto ack = FromBoard(kPowerService, MessageType::kClaim, kClaimAck);
  link.OnDatagram(ack.data(), ack.size(), kBoard, 0.1, outputs, events);
  auto out = link.Tick(0.1, events);
  ASSERT_EQ(out.size(), 1u);
  auto packet = DecodePacket(out[0].bytes.data(), out[0].bytes.size());
  ASSERT_TRUE(packet);
  EXPECT_EQ(packet->header.arg1, kTransactionConfig);
  auto sections = DecodeSections(packet->payload);
  ASSERT_TRUE(sections);
  ASSERT_EQ(sections->size(), 1u);
  EXPECT_EQ((*sections)[0].id, power::kRegEmptyVoltage);
  EXPECT_TRUE(ForbiddenRegister(kPowerService, 10));
  EXPECT_FALSE(ForbiddenRegister(kDiffDriveService, 10));
}

TEST(Link, ChargeRegistersNeedTheirFloatType) {
  LinkConfig c = Config();
  Writer volts;
  volts.F32(29.4f);
  c.services[kPowerService] = {{power::kRegChargeVoltage, volts.Take()}};
  XcoreLink link(c);
  std::vector<LinkEvent> events;
  // Four bytes fit a uint32_t as well: only the float the driver writes is taken.
  ServiceDescription d = ExpectedPower();
  d.registers.push_back(Channel{power::kRegChargeVoltage, "charge voltage", *ParseValueType("uint32_t")});
  auto bytes = AnnouncementPacket(kPowerService, d);
  link.OnAnnouncement(bytes.data(), bytes.size(), kBoard.ip, 0, events);
  EXPECT_EQ(link.State(kPowerService), ServiceState::kIncompatible);
  ASSERT_FALSE(events.empty());
  EXPECT_NE(events.back().text.find("register 6"), std::string::npos);
  d.registers.back().type = *ParseValueType("float");
  bytes = AnnouncementPacket(kPowerService, d);
  link.OnAnnouncement(bytes.data(), bytes.size(), kBoard.ip, 1, events);
  EXPECT_EQ(link.State(kPowerService), ServiceState::kClaiming);
}

TEST(Link, DataBeforeTheConfigurationDoNotMakeItRun) {
  Harness h;
  h.Announce(kDiffDriveService, ExpectedDiffDrive(1), 0);
  h.Tick(0);
  h.Receive(FromBoard(kDiffDriveService, MessageType::kClaim, kClaimAck), 0.1);
  Writer ticks;
  ticks.U32(5);
  ticks.U32(7);
  const Bytes data = FromBoard(kDiffDriveService, MessageType::kData, 0, diff_drive::kOutTicks, ticks.Take());
  // Between the acknowledgement and the next tick: the outputs pass, the service waits for its configuration.
  h.Receive(data, 0.105);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kConfiguring);
  EXPECT_EQ(h.outputs.size(), 1u);
  auto out = h.Tick(0.11);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].header.arg1, kTransactionConfig);
  h.Receive(data, 0.12);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kRunning);
}

TEST(Link, AnAnnouncementNamesItsSender) {
  Harness h;
  auto bytes = AnnouncementPacket(kDiffDriveService, ExpectedDiffDrive(1));
  h.link.OnAnnouncement(bytes.data(), bytes.size(), kBoard.ip + 1, 0, h.events);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kUnseen);
  h.link.OnAnnouncement(bytes.data(), bytes.size(), kBoard.ip, 0, h.events);
  EXPECT_EQ(h.link.State(kDiffDriveService), ServiceState::kClaiming);
}

TEST(Link, RpcCarriesItsParametersOnEveryAttempt) {
  Harness h;
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  h.Tick(0);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0);
  RpcCall call;
  call.function_id = 2;
  call.params = Bytes{1, 2, 3, 4};
  call.timeout_s = 3.0;
  call.attempts = 2;
  const uint16_t id = h.link.CallRpc(kEmergencyService, call, 0.1);
  ASSERT_NE(id, 0);
  auto out = h.Tick(0.1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].header.type, MessageType::kRpcRequest);
  EXPECT_EQ(out[0].header.arg1, 2);
  EXPECT_EQ(out[0].header.arg2, id);
  EXPECT_EQ(out[0].payload, call.params);
  // Its own timeout, not the one of the config.
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 1.2);
  EXPECT_TRUE(h.Tick(1.2).empty());
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 2.4);
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 3.1);
  out = h.Tick(3.1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].header.arg2, id);
  EXPECT_EQ(out[0].payload, call.params);
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 4.5);
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 5.5);
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 6.1);
  h.events.clear();
  EXPECT_TRUE(h.Tick(6.1).empty());
  ASSERT_EQ(h.events.size(), 1u);
  EXPECT_EQ(h.events[0].kind, LinkEvent::Kind::kRpcFailed);
  EXPECT_EQ(h.events[0].call_id, id);

  // A result names its call; a busy answer ends the call like any other.
  const uint16_t second = h.link.CallRpc(kEmergencyService, call, 6.2);
  ASSERT_NE(second, 0);
  EXPECT_NE(second, id);
  h.Tick(6.2);
  h.events.clear();
  h.Receive(FromBoard(kEmergencyService, MessageType::kRpcResponse, kRpcBusy, second), 6.3);
  ASSERT_EQ(h.events.size(), 1u);
  EXPECT_EQ(h.events[0].kind, LinkEvent::Kind::kRpcResult);
  EXPECT_EQ(h.events[0].call_id, second);
  EXPECT_EQ(h.events[0].status, kRpcBusy);

  // Parameters that do not fit one datagram are refused.
  call.params = Bytes(kMaxPayload + 1, 0);
  EXPECT_EQ(h.link.CallRpc(kEmergencyService, call, 6.4), 0);
}

TEST(Link, OptionalServicesDoNotCountAndGoOutMarked) {
  LinkConfig c;
  c.host = kHost;
  c.services[kEmergencyService] = {};
  c.services[kSoundService] = {};
  c.services[kFileService] = {};
  c.optional = {kSoundService, kFileService};
  c.versioned[kSoundService][1] = {{sound::kRegDefinitions, Bytes{0x11}}};
  c.versioned[kSoundService][2] = {{sound::kRegDefinitions, Bytes{0x22, 0x22}}};
  Harness h(c);
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  h.Tick(0);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0);
  // The mower runs without them.
  EXPECT_TRUE(h.link.AllRunning());
  EXPECT_FALSE(h.link.Version(kSoundService));

  for (uint32_t version : {1u, 2u}) {
    Harness v(c);
    v.Announce(kSoundService, ExpectedSound(version), 0);
    auto claim = v.link.Tick(0, v.events);
    ASSERT_EQ(claim.size(), 1u);
    EXPECT_TRUE(claim[0].deferred);
    v.Receive(FromBoard(kSoundService, MessageType::kClaim, kClaimAck), 0);
    EXPECT_EQ(v.link.State(kSoundService), ServiceState::kConfiguring);
    // The registers of the announced version.
    auto out = v.Tick(0.01);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].header.type, MessageType::kTransaction);
    auto sections = DecodeSections(out[0].payload);
    ASSERT_TRUE(sections);
    ASSERT_EQ(sections->size(), 1u);
    EXPECT_EQ((*sections)[0].value.size(), version);
    v.Receive(FromBoard(kSoundService, MessageType::kHeartbeat), 1.0);
    v.Tick(1.6);
    EXPECT_EQ(v.link.State(kSoundService), ServiceState::kRunning);
    EXPECT_EQ(v.link.Version(kSoundService), version);
    auto input = v.link.Input(kSoundService, sound::kInVolume, Bytes{40});
    ASSERT_TRUE(input);
    EXPECT_TRUE(input->deferred);
    // Lost twice in a row is no contest for a service the mower does not need.
    v.events.clear();
    v.Tick(3.2);
    EXPECT_TRUE(v.Has(LinkEvent::Kind::kLost, kSoundService));
    v.Tick(3.3);
    v.Receive(FromBoard(kSoundService, MessageType::kClaim, kClaimAck), 3.3);
    v.Tick(3.4);
    v.Receive(FromBoard(kSoundService, MessageType::kHeartbeat), 3.5);
    v.Tick(5.0);
    ASSERT_EQ(v.link.State(kSoundService), ServiceState::kRunning);
    v.Tick(6.6);
    EXPECT_FALSE(v.Has(LinkEvent::Kind::kContested, kSoundService));
  }

  // A version the driver does not know is left alone.
  ServiceDescription newer = ExpectedSound(2);
  newer.version = 3;
  h.Announce(kSoundService, newer, 1);
  EXPECT_EQ(h.link.State(kSoundService), ServiceState::kIncompatible);
  EXPECT_TRUE(h.link.AllRunning());
  // The datagrams of a needed service are not marked.
  EXPECT_FALSE(h.link.Input(kEmergencyService, emergency::kInHighLevel, Bytes{0, 0, 0, 0})->deferred);
}

namespace {

LinkConfig SoundConfig() {
  LinkConfig c;
  c.host = kHost;
  c.services[kEmergencyService] = {};
  c.services[kSoundService] = {};
  c.optional = {kSoundService};
  return c;
}

// Emergency and sound service of version 2 claimed and running at 2.0.
void RunBoth(Harness& h) {
  h.Announce(kEmergencyService, ExpectedEmergency(), 0);
  h.Announce(kSoundService, ExpectedSound(2), 0);
  h.Tick(0);
  h.Receive(FromBoard(kEmergencyService, MessageType::kClaim, kClaimAck), 0);
  h.Receive(FromBoard(kSoundService, MessageType::kClaim, kClaimAck), 0);
  auto config = h.Tick(0.1);
  ASSERT_EQ(config.size(), 1u);
  EXPECT_TRUE(config[0].payload.empty());
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 1.0);
  h.Receive(FromBoard(kSoundService, MessageType::kHeartbeat), 1.0);
  h.Tick(2.0);
  ASSERT_EQ(h.link.State(kSoundService), ServiceState::kRunning);
  ASSERT_TRUE(h.link.AllRunning());
  h.events.clear();
}

}  // namespace

TEST(Link, AnOptionalServiceTakesNewRegistersWithANewClaim) {
  Harness h(SoundConfig());
  RunBoth(h);
  RpcCall call;
  call.function_id = sound::kFnStop;
  const uint16_t call_id = h.link.CallRpc(kSoundService, call, 2.0);
  ASSERT_NE(call_id, 0);
  h.Tick(2.0);

  // New registers alone send nothing.
  ASSERT_TRUE(h.link.SetVersioned(kSoundService, {{2, {{sound::kRegDefinitions, Bytes{7, 8, 9}}}}}));
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 2.1);
  h.Receive(FromBoard(kSoundService, MessageType::kHeartbeat), 2.1);
  EXPECT_TRUE(h.Tick(2.1).empty());
  EXPECT_EQ(h.link.State(kSoundService), ServiceState::kRunning);

  ASSERT_TRUE(h.link.ClaimAgain(kSoundService, 2.2, h.events));
  EXPECT_EQ(h.link.State(kSoundService), ServiceState::kClaiming);
  // The call on its way fails; the service is neither lost nor contested, and the mower still has what it needs.
  ASSERT_EQ(h.events.size(), 1u);
  EXPECT_EQ(h.events[0].kind, LinkEvent::Kind::kRpcFailed);
  EXPECT_EQ(h.events[0].call_id, call_id);
  EXPECT_EQ(h.events[0].text, "claimed again");
  EXPECT_TRUE(h.link.AllRunning());
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kRunning);

  auto claim = h.link.Tick(2.2, h.events);
  ASSERT_EQ(claim.size(), 1u);
  EXPECT_TRUE(claim[0].deferred);
  auto packet = DecodePacket(claim[0].bytes.data(), claim[0].bytes.size());
  EXPECT_EQ(packet->header.type, MessageType::kClaim);
  EXPECT_EQ(packet->header.service_id, kSoundService);
  h.Receive(FromBoard(kSoundService, MessageType::kClaim, kClaimAck), 2.3);
  auto config = h.Tick(2.3);
  ASSERT_EQ(config.size(), 1u);
  EXPECT_EQ(config[0].header.service_id, kSoundService);
  EXPECT_EQ(config[0].header.type, MessageType::kTransaction);
  auto sections = DecodeSections(config[0].payload);
  ASSERT_TRUE(sections);
  ASSERT_EQ(sections->size(), 1u);
  EXPECT_EQ((*sections)[0].id, sound::kRegDefinitions);
  EXPECT_EQ((*sections)[0].value, (Bytes{7, 8, 9}));
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 3.0);
  h.Receive(FromBoard(kSoundService, MessageType::kHeartbeat), 3.0);
  h.Tick(3.9);
  EXPECT_EQ(h.link.State(kSoundService), ServiceState::kRunning);
  EXPECT_FALSE(h.Has(LinkEvent::Kind::kLost, kSoundService));
  EXPECT_FALSE(h.Has(LinkEvent::Kind::kContested, kSoundService));

  // Without versions the entry in services counts again, from the next claim on.
  ASSERT_TRUE(h.link.SetVersioned(kSoundService, {}));
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 4.0);
  EXPECT_TRUE(h.Tick(4.0).empty());
  ASSERT_TRUE(h.link.ClaimAgain(kSoundService, 4.0, h.events));
  h.Tick(4.0);
  h.Receive(FromBoard(kSoundService, MessageType::kClaim, kClaimAck), 4.1);
  config = h.Tick(4.1);
  ASSERT_EQ(config.size(), 1u);
  EXPECT_TRUE(config[0].payload.empty());
}

TEST(Link, OnlyAnOptionalServiceIsClaimedAgain) {
  Harness h(SoundConfig());
  // Not claimed yet: the registers wait for the announcement, there is nothing to claim again.
  EXPECT_FALSE(h.link.ClaimAgain(kSoundService, 0, h.events));
  RunBoth(h);

  EXPECT_FALSE(h.link.SetVersioned(kEmergencyService, {{1, {{0, Bytes{1}}}}}));
  EXPECT_FALSE(h.link.ClaimAgain(kEmergencyService, 2.0, h.events));
  EXPECT_FALSE(h.link.SetVersioned(kDiffDriveService, {}));
  EXPECT_FALSE(h.link.ClaimAgain(kDiffDriveService, 2.0, h.events));
  EXPECT_EQ(h.link.State(kEmergencyService), ServiceState::kRunning);
  EXPECT_TRUE(h.events.empty());
  h.Receive(FromBoard(kEmergencyService, MessageType::kHeartbeat), 2.1);
  h.Receive(FromBoard(kSoundService, MessageType::kHeartbeat), 2.1);
  EXPECT_TRUE(h.Tick(2.1).empty());

  // Registers the claimed service does not announce are refused and the old ones stay.
  EXPECT_FALSE(h.link.SetVersioned(kSoundService, {{2, {{9, Bytes{1}}}}}));
  ASSERT_TRUE(h.link.ClaimAgain(kSoundService, 2.2, h.events));
  h.Tick(2.2);
  h.Receive(FromBoard(kSoundService, MessageType::kClaim, kClaimAck), 2.3);
  auto config = h.Tick(2.3);
  ASSERT_EQ(config.size(), 1u);
  EXPECT_TRUE(config[0].payload.empty());
}

TEST(Link, RegistersSetBeforeTheAnnouncementAreCheckedByIt) {
  Harness h(SoundConfig());
  ASSERT_TRUE(h.link.SetVersioned(kSoundService, {{2, {{9, Bytes{1}}}}}));
  h.Announce(kSoundService, ExpectedSound(2), 0);
  EXPECT_EQ(h.link.State(kSoundService), ServiceState::kIncompatible);
  EXPECT_TRUE(h.Tick(0).empty());
  // Announced again with registers it takes, it is claimed.
  ASSERT_TRUE(h.link.SetVersioned(kSoundService, {{2, {{sound::kRegDefinitions, Bytes{1}}}}}));
  h.Announce(kSoundService, ExpectedSound(2), 1);
  EXPECT_EQ(h.link.State(kSoundService), ServiceState::kClaiming);
}
