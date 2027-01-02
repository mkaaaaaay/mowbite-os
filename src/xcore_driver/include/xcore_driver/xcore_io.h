#ifndef XCORE_DRIVER_XCORE_IO_H
#define XCORE_DRIVER_XCORE_IO_H

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "mowbite_outbox/outbox.h"
#include "xcore_driver/board_sound.h"
#include "xcore_driver/gnss.h"
#include "xcore_driver/link.h"
#include "xcore_driver/udp.h"
#include "xcore_driver/xcore_control.h"

namespace xcore {

// The watch of the I/O thread, empty without one: `sign` at the start of every round, `mark` names the step it
// takes next, for the line should it stall there.
struct IoWatch {
  std::function<void()> sign;
  std::function<void(const char*)> mark;
};

struct IoConfig {
  std::string interface = "eth0";
  // Host byte order.
  uint32_t bind_ip = 0;
  std::string group = kAnnouncementGroup;
  uint16_t group_port = kAnnouncementPort;
  uint16_t expected_major = 1;
  int contest_losses = 2;
  double contest_window_s = 10.0;
  std::map<uint16_t, std::vector<Section>> services;
  // The outputs of the GPS service go to the output thread; without it they are dropped.
  bool gnss = false;
  // Claims the file and the sound service where the board has them, for hw/sound.
  bool sound = false;
  // With sound: the board gets the definitions that hw/sound/firmware_sounds asks for (SetFirmwareSounds) and
  // stores them.
  bool quiet_firmware_sounds = true;
  BoardSoundConfig board_sound;
  IoWatch watch;
};

// Seconds on the monotonic clock, the time of the I/O thread and the control.
double MonotonicSeconds();
// Wall clock in ns since the epoch: the stamp of a message, taken when its values were read.
int64_t WallNanoseconds();

struct TwistReading {
  int64_t stamp_ns = 0;
  WheelTwist twist;
};

struct ImuReading {
  int64_t stamp_ns = 0;
  // Acceleration x, y, z, then rotation x, y, z.
  std::array<double, 6> axes{};
};

struct GpsReading {
  int64_t stamp_ns = 0;
  std::vector<Output> outputs;
  // Since the last RTCM passed to the board; none before the first.
  std::optional<double> correction_age_s;
};

// What hw/status and hw/capabilities are made of, taken under one lock.
struct IoSnapshot {
  ControlStatus status;
  bool linked = false;
  uint64_t link_received = 0;
  uint64_t link_dropped = 0;
  std::string firmware_version;
};

// The part of hw/status that goes out at once when it changes: emergency, latch, reason bits and the hold.
uint64_t BlockOf(const ControlStatus& status);

// The log line of the check of the firmware major version. The updater waits for it after a start: keep the text.
std::string MajorVersionLine(uint16_t major, uint16_t expected);

// Why another host could talk to the board from this machine: UDP sockets of other programs at bind_ip or at the
// announcement port, in the network namespace of this process. nullopt when there are none. Reads /proc: never from
// the I/O thread while the board is claimed.
std::optional<std::string> ForeignHosts(uint32_t bind_ip, uint16_t group_port);

// From the I/O thread to the output thread. Nothing here waits for the consumer.
struct IoOutbox {
  mowbite_outbox::Wakeup wakeup;
  // ~1.3 s of the streams at their rates: a longer hang of the output stops the mower anyway (S2, the logic).
  mowbite_outbox::Ring<TwistReading> twists{64, mowbite_outbox::Full::kDropOldest};
  mowbite_outbox::Ring<ImuReading> imu{128, mowbite_outbox::Full::kDropOldest};
  mowbite_outbox::Ring<GpsReading> gps{8, mowbite_outbox::Full::kDropOldest};
  mowbite_outbox::LogQueue log{&wakeup};
  // Datagrams the socket did not take.
  mowbite_outbox::Counter send_failed;
  // RTCM bytes dropped while the GPS service did not run.
  mowbite_outbox::Counter rtcm_dropped_closed;
  // Ticks later than kLateTickS, with the largest delay in s.
  mowbite_outbox::Peak late_ticks;
  // hw/status at once (a block changed) and hw/capabilities (the firmware answered).
  std::atomic<bool> status_due{false};
  std::atomic<bool> capabilities_due{false};
  // hw/sound/state: the state of the files and sounds of the board changed.
  std::atomic<bool> sound_due{false};
};

// The I/O thread of the driver without ROS: owns both sockets, reads announcements and service datagrams, runs link
// and control every 10 ms and sends their datagrams. It calls nothing but the sockets, the control under its lock,
// the outbox and the clocks: no DDS, no log line, no file while the board is claimed.
class XcoreIo {
 public:
  static constexpr double kTickS = 0.01;
  // A tick this much after its time counts as late.
  static constexpr double kLateTickS = 0.05;

  XcoreIo(const IoConfig& config, const ControlConfig& control, const InputMap& inputs);
  ~XcoreIo();
  XcoreIo(const XcoreIo&) = delete;
  XcoreIo& operator=(const XcoreIo&) = delete;

  void Start();
  // Asks the loop to end; it sends the stop inputs and closes the sockets. Safe from any thread.
  void RequestStop();
  // RequestStop and wait for the end of the loop.
  void Stop();

  IoOutbox& outbox() {
    return outbox_;
  }

  // From the executor and the output thread: computing under the lock, nothing else.
  void OnCmdVel(double linear, double angular);
  bool LatchEmergency(uint32_t bits);
  // The caller has checked for other hosts (ForeignHosts) before.
  std::optional<ReleaseRefusal> ReleaseEmergency(uint32_t latch_count);
  BladeResult SetBlade(const BladeRequest& request, uint32_t* emergency_reason);
  // False when the queue was full; the bytes dropped so far in rtcm_dropped_bytes.
  bool PushRtcm(const uint8_t* data, size_t size);
  uint64_t rtcm_dropped_bytes();
  void SetHold(bool held);
  void LatchForeignHost(const std::string& why);
  void OnSetupMotion(bool active);
  // hw/silence as XcoreControl::Silence: no datagram goes out meanwhile, not even the heartbeat.
  std::string Silence(double seconds, bool blade);
  // hw/end: empty when it may end, then from now on no datagram goes out, also not the stops at the end of the
  // loop; else why not, as XcoreControl::EndProblem.
  std::string Mute();
  // hw/sound: a code of sound_code, empty when taken. A put and a remove end in SoundState.
  std::string SoundPut(const std::string& name, Bytes data);
  std::string SoundRemove(const std::string& name);
  std::string SoundPlay(const std::string& name, uint8_t volume, bool preempt);
  std::string SoundTone(const std::vector<SoundNote>& notes, uint8_t volume, bool preempt);
  std::string SoundStop();
  BoardSoundState SoundState();
  // hw/sound/firmware_sounds: quiet while the host plays the sounds, own to have those of the firmware back, else
  // leave the board as it is.
  void SetFirmwareSounds(FirmwareQuiet::Want want);
  // While the sockets are open, i.e. the board is or is being claimed.
  bool open() const {
    return open_;
  }
  IoSnapshot Snapshot();

 private:
  void Loop();
  bool Open(double now);
  void Close();
  void HandleDatagram(const uint8_t* data, size_t size, const Endpoint& from);
  void Tick(double now);
  void Send(const std::vector<Datagram>& datagrams, std::optional<double> computed = std::nullopt);
  void AskFirmware(double now);
  // The link while the service socket is open; called with mutex_ held.
  XcoreLink& Link();
  // Tells the control of lost and restarted services, in the lock the events came under: before a tick of it stops the
  // wheels and the blade for the missing service and no longer knows that they ran. Called with mutex_ held.
  void NoteLostServices(const std::vector<LinkEvent>& events, double now);
  // The log lines and everything else.
  void HandleEvents(const std::vector<LinkEvent>& events);
  void Mark(const char* where) const;
  bool OnFirmwareAnswer(const LinkEvent& e, double now);
  // Wakes the output thread for hw/status when the block changed since the last request.
  void CheckBlock();
  // Log lines and a changed state of the sound to the outbox; called with mutex_ held.
  void NoteSound(double now);
  // The step of quiet_ due in this round; called with mutex_ held.
  void QuietFirmware(double now, std::vector<LinkEvent>& events);
  void Shutdown();

  const IoConfig config_;
  IoOutbox outbox_;
  std::mutex mutex_;
  XcoreControl control_;
  std::optional<XcoreLink> link_;
  std::optional<uint16_t> major_;
  std::optional<double> next_rpc_s_;
  std::string firmware_version_;
  RtcmQueue rtcm_;
  std::optional<double> last_rtcm_s_;
  BoardSound sound_;
  FirmwareQuiet quiet_;
  BoardSoundState sound_noted_;
  double sound_noted_s_ = 0;

  // Only the I/O thread.
  UdpSocket announcements_;
  UdpSocket service_socket_;
  uint64_t requested_block_ = 0;
  mowbite_outbox::Throttle open_problem_{10.0};
  mowbite_outbox::Throttle foreign_at_start_{10.0};

  std::atomic<bool> open_{false};
  // Nothing goes to the board: during hw/silence, and for good after hw/end.
  std::atomic<bool> silent_{false};
  std::atomic<bool> muted_{false};
  std::atomic<bool> running_{true};
  std::thread thread_;
};

}  // namespace xcore

#endif  // XCORE_DRIVER_XCORE_IO_H
