#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "mowbite_ntrip/caster_socket.h"
#include "mowbite_ntrip/ntrip_config.h"
#include "mowbite_ntrip/ntrip_table.h"

using mowbite_ntrip::Address;
using mowbite_ntrip::CheckValue;
using mowbite_ntrip::FetchTable;
using mowbite_ntrip::InterfaceAddresses;
using mowbite_ntrip::IsOwnAddress;
using mowbite_ntrip::OpenSocket;
using mowbite_ntrip::ParseTable;
using mowbite_ntrip::ParseTarget;
using mowbite_ntrip::Position;
using mowbite_ntrip::PositionOf;
using mowbite_ntrip::Resolve;
using mowbite_ntrip::Table;
using mowbite_ntrip::TableAnswer;
using mowbite_ntrip::TableFetch;
using mowbite_ntrip::TableTarget;
using json = nlohmann::ordered_json;

namespace {

// A line of a source table.
std::string Str(const std::string& name, const std::string& format, const std::string& lat, const std::string& lon,
                const std::string& nmea = "0", const std::string& solution = "0", const std::string& login = "B",
                const std::string& fee = "N") {
  return "STR;" + name + ";Place of " + name + ";" + format + ";1006(10),1077(1);2;GPS+GLO+GAL;NET;XXX;" + lat + ";" +
         lon + ";" + nmea + ";" + solution + ";Receiver;none;" + login + ";" + fee + ";9600;\r\n";
}

const std::string kHead =
    "CAS;caster.example;2101;Caster;Operator;0;XXX;0.00;0.00;0.0.0.0;0;\r\nNET;NET;Operator;B;N;;;;\r\n";
const char kEnd[] = "ENDSOURCETABLE\r\n";

std::vector<std::string> Names(const Table& table) {
  std::vector<std::string> names;
  for (const auto& point : table.mountpoints) names.push_back(point.name);
  return names;
}

Address V4(const std::string& ip) {
  Address address;
  address.family = AF_INET;
  auto* in = reinterpret_cast<sockaddr_in*>(&address.addr);
  EXPECT_EQ(inet_pton(AF_INET, ip.c_str(), &in->sin_addr), 1) << ip;
  return address;
}

Address V6(const std::string& ip) {
  Address address;
  address.family = AF_INET6;
  auto* in = reinterpret_cast<sockaddr_in6*>(&address.addr);
  EXPECT_EQ(inet_pton(AF_INET6, ip.c_str(), &in->sin6_addr), 1) << ip;
  return address;
}

// A caster on 127.0.0.1 that hands one connection to serve once its request is there.
class Caster {
 public:
  explicit Caster(std::function<void(int)> serve) {
    listen_ = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    EXPECT_EQ(::bind(listen_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
    EXPECT_EQ(::listen(listen_, 1), 0);
    socklen_t len = sizeof(addr);
    ::getsockname(listen_, reinterpret_cast<sockaddr*>(&addr), &len);
    target.host = "127.0.0.1";
    target.port = ntohs(addr.sin_port);
    thread_ = std::thread([this, serve] {
      const int fd = ::accept(listen_, nullptr, nullptr);
      if (fd < 0) return;
      char c;
      while (request.find("\r\n\r\n") == std::string::npos && ::recv(fd, &c, 1, 0) == 1) request.push_back(c);
      if (!request.empty()) serve(fd);
      ::close(fd);
    });
  }
  ~Caster() {
    Join();
    ::close(listen_);
  }
  void Join() {
    ::shutdown(listen_, SHUT_RDWR);
    if (thread_.joinable()) thread_.join();
  }

  TableTarget target;
  std::string request;

 private:
  int listen_ = -1;
  std::thread thread_;
};

void Send(int fd, const std::string& text) {
  size_t sent = 0;
  while (sent < text.size()) {
    const ssize_t n = ::send(fd, text.data() + sent, text.size() - sent, MSG_NOSIGNAL);
    if (n <= 0) return;
    sent += static_cast<size_t>(n);
  }
}

// What asking a caster that sends answer gives; open: the caster keeps the connection.
TableFetch Ask(const std::string& answer, bool open = false, double timeout_s = 5) {
  std::atomic<bool> running{true}, done{false};
  Caster caster([&](int fd) {
    Send(fd, answer);
    while (open && !done) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  });
  const TableFetch fetch = FetchTable(caster.target, "", std::nullopt, timeout_s, true, running);
  done = true;
  return fetch;
}

}  // namespace

TEST(Table, OnlyWhatTheReceiverTakesAndANameTheAccessTakes) {
  const std::string text = kHead + Str("A", "RTCM 3.2", "50", "8") + Str("B", "RTCM3", "50", "8") +
                           Str("C", "RTCM 3.3 MSM7", "50", "8") + Str("D", "rtcm 3", "50", "8") +
                           Str("OLD", "RTCM 2.3", "50", "8") + Str("CMR", "CMR+", "50", "8") +
                           Str("NONE", "", "50", "8") + Str("TWO WORDS", "RTCM 3", "50", "8") +
                           Str("/SLASH", "RTCM 3", "50", "8") + Str("", "RTCM 3", "50", "8") +
                           Str("K\xc3\xb6ln", "RTCM 3", "50", "8") + Str(std::string(400, 'x'), "RTCM 3", "50", "8") +
                           "STR;SHORT;x;RTCM 3\r\n" + kEnd + Str("AFTER", "RTCM 3", "50", "8");
  const auto table = ParseTable(text, std::nullopt);
  ASSERT_TRUE(table);
  EXPECT_EQ(Names(*table), (std::vector<std::string>{"A", "B", "C", "D", "SHORT"}));
  EXPECT_EQ(table->total, 13);
  EXPECT_EQ(table->skipped, 8);
  for (const auto& name : Names(*table)) EXPECT_EQ(CheckValue("mountpoint", name), "");
}

TEST(Table, TheNearestOneFirst) {
  const std::string text = Str("NOWHERE", "RTCM 3", "0.00", "0.00") + Str("FAR", "RTCM 3", "51", "8") +
                           Str("BROKEN", "RTCM 3", "x", "8") + Str("NEARBY", "RTCM 3", "50.1", "8", "1", "0") +
                           Str("NET", "RTCM 3", "0", "0", "1", "1") + Str("WEST", "RTCM 3", "50", "352.5") + kEnd;
  const auto table = ParseTable(text, Position{50.0, 8.0});
  ASSERT_TRUE(table);
  EXPECT_EQ(Names(*table), (std::vector<std::string>{"NET", "NEARBY", "FAR", "WEST", "NOWHERE", "BROKEN"}));
  const auto& points = table->mountpoints;
  EXPECT_TRUE(points[0].nearest);
  EXPECT_FALSE(points[0].distance);
  // Wants a position, but is one station.
  EXPECT_FALSE(points[1].nearest);
  EXPECT_NEAR(points[1].distance.value_or(0), 11119, 5);
  EXPECT_NEAR(points[2].distance.value_or(0), 111195, 50);
  EXPECT_NEAR(points[3].distance.value_or(0), 1104000, 5000);
  EXPECT_FALSE(points[4].distance);
  EXPECT_FALSE(points[5].distance);
  // Without a position of the mower in the order of the caster.
  const auto unknown = ParseTable(text, std::nullopt);
  EXPECT_EQ(Names(*unknown), (std::vector<std::string>{"NET", "NOWHERE", "FAR", "BROKEN", "NEARBY", "WEST"}));
}

// Centipede lists the mountpoint that picks the nearest station as a single station somewhere.
TEST(Table, OneNamedNearestIsIt) {
  for (const char* name : {"NEAR", "NEAR4", "near_msm", "NEAREST", "NearestRtcm3"}) {
    const auto table = ParseTable(Str(name, "RTCM3", "46", "-1", "1", "0") + kEnd, Position{50.0, 8.0});
    EXPECT_TRUE(table->mountpoints.at(0).nearest) << name;
    EXPECT_FALSE(table->mountpoints[0].distance) << name;
    // One that takes no position cannot pick.
    EXPECT_FALSE(ParseTable(Str(name, "RTCM3", "46", "-1", "0", "0") + kEnd, std::nullopt)->mountpoints[0].nearest);
  }
}

TEST(Table, ALongOneKeepsTheNearest) {
  std::string text;
  for (int i = 0; i < 500; ++i) text += Str("M" + std::to_string(i), "RTCM 3", std::to_string(80 - i * 0.05), "8");
  text += Str("NET", "RTCM 3", "0", "0", "1", "1") + kEnd;
  const auto table = ParseTable(text, Position{50.0, 8.0});
  ASSERT_TRUE(table);
  EXPECT_EQ(table->total, 501);
  EXPECT_EQ(table->skipped, 0);
  ASSERT_EQ(table->mountpoints.size(), mowbite_ntrip::kMaxMountpoints);
  EXPECT_EQ(table->mountpoints[0].name, "NET");
  EXPECT_EQ(table->mountpoints[1].name, "M499");
}

TEST(Table, TheAnswer) {
  const std::string text = Str("A", "RTCM 3.2", "50.1", "8", "0", "0", "N", "N") +
                           Str("B", "RTCM 3.2", "0", "0", "0", "0", "D", "Y") + Str("C", "CMR", "0", "0") + kEnd;
  TableTarget target;
  target.host = "caster.example";
  const json answer = TableAnswer(target, *ParseTable(text, Position{50.0, 8.0}));
  EXPECT_EQ(answer.dump(),
            R"({"host":"caster.example","port":2101,"total":3,"skipped":1,"mountpoints":[)"
            R"({"name":"A","place":"Place of A","format":"RTCM 3.2","systems":"GPS+GLO+GAL","nearest":false,)"
            R"("login":"none","fee":false,"distance":11119.0},)"
            R"({"name":"B","place":"Place of B","format":"RTCM 3.2","systems":"GPS+GLO+GAL","nearest":false,)"
            R"("login":"digest","fee":true}]})");
  // None that fits is an answer.
  EXPECT_EQ(TableAnswer(target, *ParseTable(Str("C", "CMR", "0", "0") + kEnd, std::nullopt))["mountpoints"].size(), 0u);
}

// Whatever the caster writes there, the answer is JSON without control characters and of a bounded size.
TEST(Table, TextsOfTheCasterAreCutAndClean) {
  const auto place = [](const std::string& raw) {
    const auto table = ParseTable("STR;M;" + raw + ";RTCM 3;;;GPS\r\n" + kEnd, std::nullopt);
    const std::string text = table ? table->mountpoints.at(0).place : "";
    EXPECT_NO_THROW(json(text).dump()) << raw;
    return text;
  };
  EXPECT_EQ(place("K\xc3\xb6ln"), "K\xc3\xb6ln");
  EXPECT_EQ(place("K\xf6ln"), "K?ln");
  EXPECT_EQ(place("a\x01\x7f\xc2\x85\xe2\x82"), "a?????\?");
  EXPECT_EQ(place("\xed\xa0\x80"), "???");
  EXPECT_EQ(place(std::string(59, 'x') + "\xc3\xb6"), std::string(59, 'x'));
  EXPECT_EQ(place(std::string(5000, 'x')).size(), 60u);
}

TEST(Table, AnythingElseIsNoTable) {
  EXPECT_FALSE(ParseTable("", std::nullopt));
  EXPECT_FALSE(ParseTable("<html>STR;A</html>", std::nullopt));
  EXPECT_FALSE(ParseTable("SSH-2.0-OpenSSH\r\n", std::nullopt));
  // One cut short neither: the nearest one may be missing.
  EXPECT_FALSE(ParseTable(Str("A", "RTCM 3", "50", "8"), std::nullopt));
  // One without streams is.
  EXPECT_TRUE(ParseTable(kEnd, std::nullopt));
}

TEST(Table, ThePositionOfTheReceiver) {
  const auto position = PositionOf("$GPGGA,120000.00,5030.0000,N,00815.0000,W,4,12,0.8,100.0,M,,M,,*00");
  ASSERT_TRUE(position);
  EXPECT_NEAR(position->lat, 50.5, 1e-9);
  EXPECT_NEAR(position->lon, -8.25, 1e-9);
  EXPECT_NEAR(PositionOf("$GPGGA,1,5030.0,S,00815.0,E,1,12")->lat, -50.5, 1e-9);
  EXPECT_FALSE(PositionOf(""));
  EXPECT_FALSE(PositionOf("$GPGGA,120000.00,,,,,0,00,99.9,,,,,,*00"));
  EXPECT_FALSE(PositionOf("$GPGGA,120000.00,5030.0,N,00815.0,E,0,12,0.8"));
}

TEST(Table, TheParams) {
  EXPECT_EQ(ParseTarget(json{{"host", "caster.example"}}).port, 2101);
  const auto good = ParseTarget(json{{"host", "caster.example"}, {"port", 80}});
  EXPECT_EQ(good.error, "");
  EXPECT_EQ(good.host + ":" + std::to_string(good.port), "caster.example:80");
  EXPECT_EQ(ParseTarget(json()).error, "params: an object with host and port");
  EXPECT_EQ(ParseTarget(json{{"port", 80}}).error, "host: missing");
  EXPECT_EQ(ParseTarget(json{{"host", 1}}).error, "host: not a text");
  EXPECT_NE(ParseTarget(json{{"host", "a b"}}).error, "");
  EXPECT_NE(ParseTarget(json{{"host", "a\r\nX: y"}}).error, "");
  EXPECT_NE(ParseTarget(json{{"host", ""}}).error, "");
  EXPECT_EQ(ParseTarget(json{{"host", "a"}, {"port", 0}}).error, "port: not a port number");
  EXPECT_EQ(ParseTarget(json{{"host", "a"}, {"port", 65536}}).error, "port: not a port number");
  EXPECT_EQ(ParseTarget(json{{"host", "a"}, {"password", "x"}}).error, "unknown field; known are host and port");
}

TEST(Table, AddressesOfTheMowerItself) {
  // What its interfaces have, in the WLAN and beyond.
  const std::vector<Address> mine = {V4("192.168.1.20"), V6("2001:db8::20")};
  for (const char* ip : {"127.0.0.1", "127.8.9.1", "0.0.0.0", "0.1.2.3", "169.254.1.1", "224.0.0.1",
                         "255.255.255.255", "192.168.1.20"}) {
    EXPECT_TRUE(IsOwnAddress(V4(ip), mine)) << ip;
    EXPECT_TRUE(IsOwnAddress(V6(std::string("::ffff:") + ip), mine)) << ip;
  }
  // The own base station at home is no address of the mower.
  for (const char* ip : {"192.168.1.5", "10.0.0.1", "172.16.0.1", "203.0.113.9"}) {
    EXPECT_FALSE(IsOwnAddress(V4(ip), mine)) << ip;
    EXPECT_FALSE(IsOwnAddress(V6(std::string("::ffff:") + ip), mine)) << ip;
  }
  for (const char* ip : {"::1", "::", "fe80::1", "ff02::1", "::127.0.0.1", "2001:db8::20"}) {
    EXPECT_TRUE(IsOwnAddress(V6(ip), mine)) << ip;
  }
  for (const char* ip : {"2001:db8::1", "fd00::1"}) EXPECT_FALSE(IsOwnAddress(V6(ip), mine)) << ip;
}

TEST(Socket, TheInterfacesOfThisComputer) {
  const auto addresses = InterfaceAddresses();
  int loopback = 0;
  for (const Address& a : addresses) {
    if (a.family != AF_INET) continue;
    loopback += reinterpret_cast<const sockaddr_in*>(&a.addr)->sin_addr.s_addr == htonl(INADDR_LOOPBACK);
  }
  EXPECT_EQ(loopback, 1);
}

// A name nobody knows, as with a resolver in a WLAN that is down.
TEST(Socket, TheLastGoodAddressWhereTheNameIsNotFound) {
  std::atomic<bool> running{true};
  Address last = V4("203.0.113.9");
  last.host = "caster.invalid";
  last.port = 2101;
  std::string error;
  const auto found = Resolve("caster.invalid", 2101, 10, running, last, &error);
  ASSERT_EQ(found.size(), 1u) << error;
  EXPECT_EQ(std::memcmp(&found[0].addr, &last.addr, sizeof(last.addr)), 0);
  // Not of another port, another host or without one: why stays the error, also past OpenSocket.
  for (const auto& other : {std::optional<Address>(), std::optional<Address>(last)}) {
    error.clear();
    const auto none = Resolve("caster.invalid", other ? 2102 : 2101, 10, running, other, &error);
    EXPECT_TRUE(none.empty());
    EXPECT_EQ(OpenSocket(none, "", 1, running, nullptr, &error), -1);
    EXPECT_EQ(error.rfind("cannot resolve the host: ", 0), 0u) << error;
  }
}

TEST(Socket, OverTheInterfaceOrNotAtAll) {
  std::atomic<bool> running{true};
  Caster caster([](int) {});
  std::string error;
  const auto addresses = Resolve(caster.target.host, caster.target.port, 5, running, std::nullopt, &error);
  std::optional<Address> used;
  EXPECT_EQ(OpenSocket(addresses, "nosuchif0", 1, running, &used, &error), -1);
  EXPECT_EQ(error.rfind("cannot bind to nosuchif0: ", 0), 0u) << error;
  EXPECT_FALSE(used);
  const int fd = OpenSocket(addresses, "", 1, running, &used, &error);
  ASSERT_GE(fd, 0) << error;
  ::close(fd);
  ASSERT_TRUE(used);
  EXPECT_EQ(used->host, caster.target.host);
  EXPECT_EQ(used->port, caster.target.port);
}

TEST(Fetch, HoweverTheCasterSendsIt) {
  const std::string table = kHead + Str("A", "RTCM 3.2", "50", "8") + kEnd;
  char size[16];
  std::snprintf(size, sizeof(size), "%zx", table.size());
  const std::vector<std::string> answers = {
      "HTTP/1.1 200 OK\r\nContent-Type: gnss/sourcetable\r\n\r\n" + table,
      "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\nContent-Type: gnss/sourcetable\r\n\r\n" + std::string(size) +
          "\r\n" + table + "\r\n0\r\n\r\n",
      "SOURCETABLE 200 OK\r\nServer: x\r\nContent-Type: text/plain\r\n\r\n" + table,
      "SOURCETABLE 200 OK\r\n" + table};
  for (const std::string& answer : answers) {
    // The end of the table is the end, whether the caster keeps the connection or not.
    for (const bool open : {true, false}) {
      const TableFetch fetch = Ask(answer, open);
      ASSERT_TRUE(fetch.text) << fetch.reason << " " << answer.substr(0, 60);
      const auto parsed = ParseTable(*fetch.text, std::nullopt);
      ASSERT_TRUE(parsed) << *fetch.text;
      EXPECT_EQ(Names(*parsed), std::vector<std::string>{"A"});
    }
  }
}

TEST(Fetch, WhyThereIsNone) {
  EXPECT_EQ(Ask("HTTP/1.1 401 Unauthorized\r\n\r\n").reason, "LOGIN");
  EXPECT_EQ(Ask("HTTP/1.1 404 Not Found\r\n\r\n").reason, "NO_LIST");
  EXPECT_EQ(Ask("SSH-2.0-OpenSSH_9.9\r\n\r\n").reason, "NO_LIST");
  EXPECT_EQ(Ask("ICY 200 OK\r\n\r\n").reason, "NO_LIST");
  // A caster with a fault may have a list another time.
  EXPECT_EQ(Ask("HTTP/1.1 503 Service Unavailable\r\n\r\n").reason, "UNREACHABLE");
  EXPECT_EQ(Ask("").reason, "UNREACHABLE");
  // More than a list may have ends it, although the caster would go on.
  EXPECT_EQ(Ask("HTTP/1.1 200 OK\r\n\r\n" + std::string(2100000, 'x'), true).reason, "NO_LIST");
  EXPECT_EQ(Ask("HTTP/1.1 200 OK\r\n\r\n<html></html>").reason, "NO_LIST");
  EXPECT_EQ(Ask("HTTP/1.1 200 OK\r\n\r\nSTR;half", true, 0.4).reason, "UNREACHABLE");
  // Cut short: no part is given for the whole.
  EXPECT_EQ(Ask("HTTP/1.1 200 OK\r\n\r\n" + Str("A", "RTCM 3", "50", "8")).reason, "UNREACHABLE");
  EXPECT_EQ(Ask("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n4\r\nSTR;\r\n0\r\n\r\n", true).reason,
            "UNREACHABLE");
  // Nothing the other side said comes back.
  for (const char* answer : {"HTTP/1.1 500 secret\r\n\r\n", "secret\r\n\r\n"}) {
    const TableFetch fetch = Ask(answer);
    EXPECT_FALSE(fetch.text);
    EXPECT_EQ(fetch.message.find("secret"), std::string::npos) << fetch.message;
  }
}

TEST(Fetch, InPiecesAndNotPastTheTime) {
  std::atomic<bool> running{true};
  const std::string answer = "SOURCETABLE 200 OK\r\n" + Str("A", "RTCM 3", "50", "8") + kEnd;
  Caster pieces([&](int fd) {
    // The end of the list in two pieces.
    Send(fd, answer.substr(0, answer.size() - 9));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    Send(fd, answer.substr(answer.size() - 9));
  });
  EXPECT_TRUE(FetchTable(pieces.target, "", std::nullopt, 5, true, running).text);
  Caster drops([&](int fd) {
    Send(fd, "SOURCETABLE 200 OK\r\n");
    for (int i = 0; i < 200 && ::send(fd, "x", 1, MSG_NOSIGNAL) == 1; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  const double began = mowbite_ntrip::MonotonicSeconds();
  EXPECT_EQ(FetchTable(drops.target, "", std::nullopt, 0.5, true, running).reason, "UNREACHABLE");
  EXPECT_LT(mowbite_ntrip::MonotonicSeconds() - began, 1.5);
}

TEST(Fetch, NoLoginGoesOutAndNothingToTheMowerItself) {
  std::atomic<bool> running{true};
  Caster caster([](int fd) { Send(fd, std::string("SOURCETABLE 200 OK\r\n") + kEnd); });
  const TableFetch refused = FetchTable(caster.target, "", std::nullopt, 5, false, running);
  EXPECT_FALSE(refused.text);
  EXPECT_EQ(refused.reason, "UNREACHABLE");
  ASSERT_TRUE(FetchTable(caster.target, "", std::nullopt, 5, true, running).text);
  caster.Join();
  EXPECT_EQ(caster.request.rfind("GET / HTTP/1.1\r\n", 0), 0u) << caster.request;
  EXPECT_EQ(caster.request.find("Authorization"), std::string::npos);
}

TEST(Fetch, EndsWithTheNode) {
  std::atomic<bool> running{true};
  std::thread stop([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    running = false;
  });
  Caster caster([&](int) {
    while (running) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  });
  const double began = mowbite_ntrip::MonotonicSeconds();
  EXPECT_FALSE(FetchTable(caster.target, "", std::nullopt, 20, true, running).text);
  EXPECT_LT(mowbite_ntrip::MonotonicSeconds() - began, 2.0);
  stop.join();
}
