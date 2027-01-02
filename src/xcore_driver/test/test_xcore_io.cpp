#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <functional>
#include <map>
#include <random>
#include <set>
#include <thread>

#include "xcore_driver/input_config.h"
#include "xcore_driver/schema.h"
#include "xcore_driver/services.h"
#include "xcore_driver/wire.h"
#include "xcore_driver/xcore_io.h"

using namespace xcore;

namespace {

// A board with the emergency service on the loopback, with `sound` also the file and the sound service, with `drives`
// those a mower needs to drive: announces them, acknowledges the claims, sends the heartbeats, answers calls and notes
// when the host's emergency input arrives.
class LoopbackBoard {
 public:
  explicit LoopbackBoard(uint16_t group_port, bool sound = false, bool drives = false)
      : group_port_(group_port), sound_(sound), drives_(drives) {
    std::string error;
    EXPECT_TRUE(socket_.Bind(0x7F000001, 0, false, error)) << error;
    sender_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    in_addr loopback{};
    loopback.s_addr = htonl(0x7F000001);
    setsockopt(sender_, IPPROTO_IP, IP_MULTICAST_IF, &loopback, sizeof(loopback));
    int one = 1;
    setsockopt(sender_, IPPROTO_IP, IP_MULTICAST_LOOP, &one, sizeof(one));
    thread_ = std::thread([this] { Run(); });
  }
  ~LoopbackBoard() {
    running_ = false;
    thread_.join();
    ::close(sender_);
  }

  // Monotonic seconds of each emergency input from the host.
  std::vector<double> inputs() {
    std::lock_guard<std::mutex> lock(mutex_);
    return inputs_;
  }
  // Bytes of the writes to the file service so far.
  size_t written() {
    std::lock_guard<std::mutex> lock(mutex_);
    return written_;
  }
  // While set the sound service sends no heartbeat, as if it hung.
  void HangSound(bool on) {
    sound_hangs_ = on;
  }
  // While set the drive service sends nothing, as if it hung.
  void HangDrive(bool on) {
    drive_hangs_ = on;
  }
  // Claims of a service so far.
  size_t claims(uint16_t service_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return claims_[service_id];
  }
  // The sound definitions of each configuration of the sound service, empty for one without them.
  std::vector<Bytes> definitions() {
    std::lock_guard<std::mutex> lock(mutex_);
    return definitions_;
  }

 private:
  std::vector<uint16_t> Services() const {
    if (sound_) return {kEmergencyService, kFileService, kSoundService};
    if (drives_) return {kEmergencyService, kDiffDriveService, kMetaService};
    return {kEmergencyService};
  }

  void Announce(uint16_t service_id) {
    Announcement a;
    a.service_id = service_id;
    a.ip = "127.0.0.1";
    a.port = socket_.LocalPort();
    a.description = service_id == kEmergencyService ? ExpectedEmergency() : *ExpectedFor(service_id, 2);
    Header h;
    h.type = MessageType::kAdvertisement;
    Bytes bytes = EncodePacket(h, EncodeAnnouncement(a));
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(group_port_);
    inet_pton(AF_INET, kAnnouncementGroup, &to.sin_addr);
    sendto(sender_, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
  }

  void Reply(uint16_t service_id, MessageType type, uint8_t arg1, uint16_t arg2 = 0, const Bytes& payload = {}) {
    if (!host_) return;
    Header h;
    h.type = type;
    h.service_id = service_id;
    h.arg1 = arg1;
    h.arg2 = arg2;
    Bytes bytes = EncodePacket(h, payload);
    socket_.Send(bytes.data(), bytes.size(), *host_);
  }

  // The answers of a board with nothing on its flash that takes every write.
  void Answer(const Packet& packet) {
    Writer w;
    if (packet.header.service_id == kSoundService) {
      w.U8(1);
    } else if (packet.header.service_id == kMetaService) {
      w.U16(1);
    } else if (packet.header.arg1 == files::kFnStats) {
      for (uint32_t value : {16000000u, 0u, 16000000u, 4096u}) w.U32(value);
    } else if (packet.header.arg1 == files::kFnList) {
      w.U32(0);
      w.U32(0);
    } else if (packet.header.arg1 == files::kFnWrite) {
      auto params = DecodeSections(packet.payload);
      const size_t size = params && params->size() == 4 ? (*params)[2].value.size() : 0;
      w.U32(static_cast<uint32_t>(size));
      std::lock_guard<std::mutex> lock(mutex_);
      written_ += size;
    } else {
      w.U8(0);
    }
    Reply(packet.header.service_id, MessageType::kRpcResponse, 0, packet.header.arg2, w.Take());
  }

  void Run() {
    uint8_t buffer[kMaxDatagram + 1];
    double next_announce = 0;
    double next_heartbeat = 0;
    while (running_) {
      const double now = MonotonicSeconds();
      if (now >= next_announce) {
        next_announce = now + 0.5;
        for (uint16_t id : Services()) Announce(id);
      }
      if (now >= next_heartbeat) {
        next_heartbeat = now + 0.2;
        for (uint16_t id : Services()) {
          if (id == kSoundService && sound_hangs_) continue;
          if (id == kDiffDriveService && drive_hangs_) continue;
          Reply(id, MessageType::kHeartbeat, 0);
        }
        Writer none;
        none.U16(0);
        if (drives_) Reply(kEmergencyService, MessageType::kData, 0, emergency::kOutReason, none.Take());
      }
      Endpoint from;
      const long n = socket_.Receive(buffer, sizeof(buffer), from, 10);
      if (n <= 0) continue;
      auto packet = DecodePacket(buffer, static_cast<size_t>(n));
      if (!packet) continue;
      const uint16_t id = packet->header.service_id;
      host_ = from;
      if (packet->header.type == MessageType::kClaim) {
        Reply(id, MessageType::kClaim, kClaimAck);
        std::lock_guard<std::mutex> lock(mutex_);
        claims_[id]++;
      }
      if (id == kSoundService && packet->header.type == MessageType::kTransaction &&
          packet->header.arg1 == kTransactionConfig) {
        Bytes definitions;
        if (auto sections = DecodeSections(packet->payload)) {
          for (const auto& section : *sections) {
            if (section.id == sound::kRegDefinitions) definitions = section.value;
          }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        definitions_.push_back(definitions);
      }
      if (packet->header.type == MessageType::kRpcRequest) Answer(*packet);
      if (id != kEmergencyService) continue;
      if (packet->header.type == MessageType::kData && packet->header.arg2 == emergency::kInHighLevel) {
        std::lock_guard<std::mutex> lock(mutex_);
        inputs_.push_back(MonotonicSeconds());
      }
    }
  }

  uint16_t group_port_;
  bool sound_;
  bool drives_;
  UdpSocket socket_;
  int sender_ = -1;
  std::optional<Endpoint> host_;
  std::atomic<bool> running_{true};
  std::atomic<bool> sound_hangs_{false};
  std::atomic<bool> drive_hangs_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<double> inputs_;
  size_t written_ = 0;
  std::map<uint16_t, size_t> claims_;
  std::vector<Bytes> definitions_;
};

// The longest time between two emergency inputs at the board within [from, to], counted from `from`.
double LargestGap(const std::vector<double>& inputs, double from, double to) {
  double largest = 0;
  double last = from;
  for (double t : inputs) {
    if (t < from || t > to) continue;
    largest = std::max(largest, t - last);
    last = t;
  }
  return largest;
}

IoConfig LoopbackConfig() {
  std::mt19937 random(std::random_device{}());
  IoConfig config;
  config.interface = "lo";
  // An address and a port of its own, so that tests side by side do not meet.
  config.bind_ip = 0x7F000000 | (1 + random() % 250) << 16 | (1 + random() % 250) << 8 | (2 + random() % 250);
  config.group_port = static_cast<uint16_t>(42000 + random() % 6000);
  config.services[kEmergencyService] = {};
  return config;
}

}  // namespace

// The emergency input reaches the board every 0.25 s while the output thread hangs for 2 s after taking its first
// entries: the I/O thread only fills the outbox, which never waits for the consumer.
TEST(XcoreIo, KeepsThePeriodWhileTheOutputHangs) {
  const IoConfig config = LoopbackConfig();
  LoopbackBoard board(config.group_port);
  XcoreIo io(config, ControlConfig{}, InputMap{});
  auto& out = io.outbox();
  io.Start();

  // Claimed and running: the first input arrives.
  const double start = MonotonicSeconds();
  const auto poll = std::chrono::milliseconds(15);
  while (board.inputs().empty() && MonotonicSeconds() - start < 10.0) std::this_thread::sleep_for(poll);
  ASSERT_FALSE(board.inputs().empty()) << "the board was not claimed";
  EXPECT_TRUE(io.open());

  // The consumer takes what is there and hangs, the way a publish blocked in DDS would.
  out.log.TakeAll();
  const size_t before = board.inputs().size();
  const double hang_start = MonotonicSeconds();
  std::this_thread::sleep_for(std::chrono::seconds(2));
  const double hang_end = MonotonicSeconds();

  auto inputs = board.inputs();
  std::vector<double> during;
  for (size_t i = before; i < inputs.size(); i++) {
    if (inputs[i] >= hang_start && inputs[i] <= hang_end) during.push_back(inputs[i]);
  }
  ASSERT_GE(during.size(), 7u) << "inputs during the hang";
  double largest = during.front() - hang_start;
  for (size_t i = 1; i < during.size(); i++) largest = std::max(largest, during[i] - during[i - 1]);
  // The board's period plus 0.1 s for a loaded machine.
  EXPECT_LE(largest, 0.35);
  // Nothing from the I/O thread waited: no tick came late by more than 50 ms.
  EXPECT_EQ(out.late_ticks.Take().count, 0u);
  EXPECT_EQ(out.send_failed.Take(), 0u);

  io.Stop();
  EXPECT_FALSE(io.open());
}

// A file on its way to the board changes nothing for the emergency input: same period, no late tick.
// The drive service falls silent while the mower drives: it does not go on by itself once the service is back.
TEST(XcoreIo, AServiceLostWhileDrivingLatches) {
  IoConfig config = LoopbackConfig();
  config.services[kDiffDriveService] = {};
  config.services[kMetaService] = {};
  LoopbackBoard board(config.group_port, false, true);
  ControlConfig control;
  control.imu_timeout_s = 0;
  control.ticks_timeout_s = 0;
  control.inputs_timeout_s = 0;
  XcoreIo io(config, control, InputMap{});
  io.Start();
  const auto until = [&](double seconds, const std::function<bool()>& done) {
    const double end = MonotonicSeconds() + seconds;
    while (MonotonicSeconds() < end) {
      io.OnCmdVel(0.1, 0);
      if (done()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  };
  ASSERT_TRUE(until(10, [&] { return !io.Snapshot().status.blocked; })) << io.Snapshot().status.emergency_reason;
  until(0.3, [] { return false; });
  board.HangDrive(true);
  ASSERT_TRUE(until(5, [&] { return io.Snapshot().status.blocked; }));
  board.HangDrive(false);
  until(3, [] { return false; });
  const auto status = io.Snapshot().status;
  EXPECT_TRUE(status.latched);
  EXPECT_EQ(status.emergency_reason & reason::kServiceNotReady, 0u);
  EXPECT_NE(status.emergency_reason & reason::kTimeoutHighLevel, 0u);
  io.Stop();
}

TEST(XcoreIo, KeepsThePeriodDuringATransfer) {
  IoConfig config = LoopbackConfig();
  config.sound = true;
  LoopbackBoard board(config.group_port, true);
  XcoreIo io(config, ControlConfig{}, InputMap{});
  auto& out = io.outbox();
  io.Start();

  const auto poll = std::chrono::milliseconds(15);
  const double start = MonotonicSeconds();
  while (!io.SoundState().listed && MonotonicSeconds() - start < 15.0) std::this_thread::sleep_for(poll);
  ASSERT_TRUE(io.SoundState().listed) << "file and sound service were not claimed";
  EXPECT_EQ(io.SoundState().free_bytes, 16000000u);
  EXPECT_TRUE(out.sound_due.exchange(false));
  out.late_ticks.Take();

  const double quiet_start = MonotonicSeconds();
  std::this_thread::sleep_for(std::chrono::seconds(2));
  const double quiet_end = MonotonicSeconds();

  Bytes data(60000);
  for (size_t i = 0; i < data.size(); i++) data[i] = static_cast<uint8_t>(i * 31);
  ASSERT_EQ(io.SoundPut("a.mp3", data), sound_code::kOk);
  const double transfer_start = MonotonicSeconds();
  while (!io.SoundState().transfer.empty() && MonotonicSeconds() - transfer_start < 30.0) {
    std::this_thread::sleep_for(poll);
  }
  const double transfer_end = MonotonicSeconds();
  EXPECT_EQ(io.SoundState().transfer, "");
  EXPECT_EQ(io.SoundState().last_name, "a.mp3");
  EXPECT_EQ(io.SoundState().last_code, "");
  EXPECT_EQ(board.written(), data.size());
  // 59 chunks, each a round trip and the pause.
  EXPECT_GE(transfer_end - transfer_start, 2.9);

  const auto inputs = board.inputs();
  // The board's period plus 0.1 s for a loaded machine, with and without the transfer.
  EXPECT_LE(LargestGap(inputs, quiet_start, quiet_end), 0.35);
  EXPECT_LE(LargestGap(inputs, transfer_start, transfer_end), 0.35);
  EXPECT_EQ(out.late_ticks.Take().count, 0u);
  EXPECT_EQ(out.send_failed.Take(), 0u);
  EXPECT_TRUE(out.sound_due.load());

  io.Stop();
  EXPECT_FALSE(io.SoundState().available);
}

// The definitions that turn off the sounds of the firmware reach the board once, after the host said that it plays
// the sounds, with a new claim of the sound service alone; the emergency input keeps its period.
TEST(XcoreIo, QuietsTheFirmwareOnTheWordOfTheHost) {
  IoConfig config = LoopbackConfig();
  config.sound = true;
  LoopbackBoard board(config.group_port, true);
  XcoreIo io(config, ControlConfig{}, InputMap{});
  auto& out = io.outbox();
  io.Start();

  const auto poll = std::chrono::milliseconds(15);
  auto wait = [&](double seconds, const std::function<bool()>& done) {
    const double start = MonotonicSeconds();
    while (!done() && MonotonicSeconds() - start < seconds) std::this_thread::sleep_for(poll);
    return done();
  };
  ASSERT_TRUE(wait(15.0, [&] { return io.SoundState().listed; })) << "file and sound service were not claimed";
  // Before the word of the host the board keeps what it has.
  io.SetFirmwareSounds(FirmwareQuiet::Want::kLeave);
  std::this_thread::sleep_for(std::chrono::seconds(1));
  ASSERT_FALSE(board.definitions().empty());
  for (const Bytes& definitions : board.definitions()) EXPECT_TRUE(definitions.empty());
  const size_t configurations = board.definitions().size();
  const size_t sound_claims = board.claims(kSoundService);
  const size_t emergency_claims = board.claims(kEmergencyService);
  const size_t file_claims = board.claims(kFileService);
  out.late_ticks.Take();
  out.log.TakeAll();

  const double start = MonotonicSeconds();
  io.SetFirmwareSounds(FirmwareQuiet::Want::kQuiet);
  ASSERT_TRUE(wait(5.0, [&] { return board.definitions().size() > configurations; }));
  EXPECT_EQ(board.definitions().back(), HeatshrinkEncode(QuietSoundsJson(2)));
  EXPECT_EQ(board.claims(kSoundService), sound_claims + 1);
  bool taken = false;
  ASSERT_TRUE(wait(10.0, [&] {
    for (const auto& line : out.log.TakeAll()) {
      taken |= line.text == "The board took the sound definitions and stores them";
    }
    return taken && io.SoundState().listed;
  }));
  const double end = MonotonicSeconds();

  // Once: a second yes of the host and the rounds after it send nothing.
  io.SetFirmwareSounds(FirmwareQuiet::Want::kQuiet);
  std::this_thread::sleep_for(std::chrono::seconds(1));
  EXPECT_EQ(board.definitions().size(), configurations + 1);
  EXPECT_EQ(board.claims(kSoundService), sound_claims + 1);
  // A sound service lost and claimed again gets no definitions: the board has them on its flash.
  board.HangSound(true);
  ASSERT_TRUE(wait(5.0, [&] { return board.claims(kSoundService) > sound_claims + 1; }));
  board.HangSound(false);
  ASSERT_TRUE(wait(10.0, [&] { return io.SoundState().listed; }));
  ASSERT_GT(board.definitions().size(), configurations + 1);
  for (size_t i = configurations + 1; i < board.definitions().size(); i++) EXPECT_TRUE(board.definitions()[i].empty());
  EXPECT_EQ(board.claims(kEmergencyService), emergency_claims);
  EXPECT_EQ(board.claims(kFileService), file_claims);
  EXPECT_LE(LargestGap(board.inputs(), start, end), 0.35);
  EXPECT_EQ(out.late_ticks.Take().count, 0u);
  EXPECT_EQ(out.send_failed.Take(), 0u);
  EXPECT_EQ(io.SoundState().firmware_sounds, "quiet");

  // Own: the empty set goes out once and the board has the sounds of its firmware again.
  const size_t before_own = board.definitions().size();
  io.SetFirmwareSounds(FirmwareQuiet::Want::kOwn);
  ASSERT_TRUE(wait(5.0, [&] {
    for (size_t i = before_own; i < board.definitions().size(); i++) {
      if (board.definitions()[i] == HeatshrinkEncode(OwnSoundsJson())) return true;
    }
    return false;
  }));
  ASSERT_TRUE(wait(10.0, [&] { return io.SoundState().firmware_sounds == "own"; }));
  io.Stop();
}

// What the I/O thread has to say lands in the outbox: the service runs, and the block changed from the start.
TEST(XcoreIo, ReportsThroughTheOutbox) {
  const IoConfig config = LoopbackConfig();
  LoopbackBoard board(config.group_port);
  XcoreIo io(config, ControlConfig{}, InputMap{});
  auto& out = io.outbox();
  io.Start();
  bool running = false;
  bool listening = false;
  const double start = MonotonicSeconds();
  while (!running && MonotonicSeconds() - start < 10.0) {
    out.wakeup.WaitFor(std::chrono::milliseconds(100));
    for (const auto& line : out.log.TakeAll()) {
      if (line.text.rfind("Listening for the board", 0) == 0) listening = true;
      if (line.text == "Service emergency (1) runs") running = true;
    }
  }
  EXPECT_TRUE(listening);
  EXPECT_TRUE(running);
  // Telemetry is missing (no emergency data from this board): the status is blocked and was asked for at once.
  EXPECT_TRUE(out.status_due.exchange(false));
  const auto snapshot = io.Snapshot();
  EXPECT_TRUE(snapshot.linked);
  EXPECT_TRUE(snapshot.status.blocked);
  EXPECT_NE(BlockOf(snapshot.status), 0u);
  io.Stop();
}

// The hooks of the watch: a sign at least every 0.25 s (its limit is 2 s), before the claim and after it, and each step named before it
// runs, so that a hang names its step.
TEST(XcoreIo, SignsItsWatchEveryRound) {
  IoConfig config = LoopbackConfig();
  std::mutex mutex;
  std::vector<double> signs;
  std::set<std::string> marks;
  config.watch.sign = [&] {
    std::lock_guard<std::mutex> lock(mutex);
    signs.push_back(MonotonicSeconds());
  };
  config.watch.mark = [&](const char* where) {
    std::lock_guard<std::mutex> lock(mutex);
    marks.insert(where);
  };
  LoopbackBoard board(config.group_port);
  XcoreIo io(config, ControlConfig{}, InputMap{});
  io.Start();
  const double start = MonotonicSeconds();
  while (board.inputs().empty() && MonotonicSeconds() - start < 10.0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  ASSERT_FALSE(board.inputs().empty()) << "the board was not claimed";
  std::this_thread::sleep_for(std::chrono::seconds(1));
  io.Stop();

  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_GE(signs.size(), 20u);
  double largest = 0;
  for (size_t i = 1; i < signs.size(); i++) largest = std::max(largest, signs[i] - signs[i - 1]);
  EXPECT_LE(largest, 0.25);
  EXPECT_EQ(marks, (std::set<std::string>{"foreign hosts", "open", "receive", "tick"}));
}

TEST(XcoreIo, BlockOfLeavesOutTheRest) {
  ControlStatus a;
  ControlStatus b;
  b.lift = true;
  b.moving = true;
  b.blade_on = true;
  EXPECT_EQ(BlockOf(a), BlockOf(b));
  b.held = true;
  EXPECT_NE(BlockOf(a), BlockOf(b));
  b = a;
  b.emergency_reason = kReasonStop;
  EXPECT_NE(BlockOf(a), BlockOf(b));
}

// The updater reads these lines after a start.
TEST(XcoreIo, MajorVersionLinesKeepTheirText) {
  EXPECT_EQ(MajorVersionLine(1, 1), "Firmware major version 1 as expected");
  EXPECT_EQ(MajorVersionLine(2, 1), "Firmware major version 2, expected 1: motion and blade stay blocked");
}
