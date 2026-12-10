#ifndef XCORE_DRIVER_BOARD_SOUND_H
#define XCORE_DRIVER_BOARD_SOUND_H

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "xcore_driver/link.h"
#include "xcore_driver/services.h"

namespace xcore {

struct BoardSoundConfig {
  // Where the files of the host lie on the board.
  std::string dir = "/mb";
  size_t max_file_bytes = 512 * 1024;
  // From the answer to one call of the file service to the next call.
  double file_pause_s = 0.05;
  // A write may wait for the flash.
  double file_timeout_s = 3.0;
  int file_attempts = 2;
  // A busy service is asked again this often, each after busy_pause_s.
  int busy_retries = 20;
  double busy_pause_s = 0.25;
  // How long the sound service may take to run again with the quiet definitions before they count as refused.
  double quiet_take_s = 6.0;
};

struct SoundNote {
  // 0 is a pause.
  uint16_t hz = 0;
  uint16_t ms = 0;
};

// Refusals of a request, and what a transfer ended with.
namespace sound_code {
constexpr const char* kOk = "";
constexpr const char* kUnavailable = "UNAVAILABLE";
constexpr const char* kBusy = "BUSY";
constexpr const char* kInvalid = "INVALID";
constexpr const char* kTooLarge = "TOO_LARGE";
constexpr const char* kNoSpace = "NO_SPACE";
constexpr const char* kMoving = "MOVING";
constexpr const char* kNotFound = "NOT_FOUND";
constexpr const char* kFailed = "FAILED";
}  // namespace sound_code

struct BoardSoundState {
  // Both services run in a version the driver speaks.
  bool available = false;
  // The complete files, known once listed is true.
  bool listed = false;
  std::vector<std::string> files;
  // 0 while unknown; the file service of version 1 never tells.
  uint32_t free_bytes = 0;
  uint32_t total_bytes = 0;
  // The file on its way, empty without one.
  std::string transfer;
  uint32_t transfer_done = 0;
  uint32_t transfer_bytes = 0;
  // How the last put or remove ended: its name and a code, empty for success.
  std::string last_name;
  std::string last_code;
  // firmware_sounds of hw/sound/state: quiet, own or empty.
  std::string firmware_sounds;

  bool operator==(const BoardSoundState& o) const {
    return available == o.available && listed == o.listed && files == o.files && free_bytes == o.free_bytes &&
           total_bytes == o.total_bytes && transfer == o.transfer && transfer_done == o.transfer_done &&
           transfer_bytes == o.transfer_bytes && last_name == o.last_name && last_code == o.last_code &&
           firmware_sounds == o.firmware_sounds;
  }
};

// The parameters of a call as sections, one per parameter in the order given.
Bytes RpcParams(const std::vector<Bytes>& values);
// The 32 bits the board stores next to a complete file, never 0.
uint32_t FileMark(const Bytes& data);
// A file name the driver takes: 1 to 40 of a-z, 0-9, '.', '_' and '-', no leading dot, not a staging or mark file.
bool ValidSoundName(const std::string& name);

struct ListPage {
  uint32_t total = 0;
  struct Entry {
    std::string path;
    uint32_t mark = 0;
  };
  std::vector<Entry> entries;
};
// nullopt unless the value holds the counts and as many entries as it names.
std::optional<ListPage> DecodeListPage(const Bytes& value, const SoundDialect& dialect);

// Files and sounds of the board behind hw/sound: at most one call to the file service and one to the sound service
// at a time, the file service only while the mower stands with the blade off and with a pause after every answer.
// Nothing here sends: Next hands out the call the I/O thread may queue in this round.
class BoardSound {
 public:
  explicit BoardSound(const BoardSoundConfig& config = {});

  // The versions of the claimed services, nullopt while one does not run. A change drops what was on its way.
  void SetServices(std::optional<uint32_t> file_version, std::optional<uint32_t> sound_version, double now);

  // Requests; each returns a code of sound_code, empty when taken. Put and Remove end in the state.
  std::string Put(const std::string& name, Bytes data, bool standing);
  std::string Remove(const std::string& name, bool standing);
  std::string Play(const std::string& name, uint8_t volume, bool preempt);
  std::string Tone(const std::vector<SoundNote>& notes, uint8_t volume, bool preempt);
  std::string Stop();

  struct Call {
    uint16_t service_id = 0;
    RpcCall call;
  };
  // The next call, at most one per round. standing: wheels not commanded and blade off.
  std::optional<Call> Next(double now, bool standing);
  // The id the link gave the call of the last Next, 0 if it refused.
  void OnQueued(uint16_t call_id, double now);
  // kRpcResult or kRpcFailed of one of the two services.
  void OnResult(const LinkEvent& event, double now);
  // The main volume to send before the next call, when it differs from the one the board has.
  std::optional<uint8_t> TakeVolume();
  // What the board took of the definitions of FirmwareQuiet.
  void SetFirmwareSounds(const std::string& taken) {
    state_.firmware_sounds = taken;
  }

  const BoardSoundState& state() const {
    return state_;
  }
  // Lines for the log since the last call.
  std::vector<std::string> TakeLog();

 private:
  struct FileJob {
    enum class Kind { kStats, kList, kPut, kRemove };
    Kind kind = Kind::kList;
    std::string name;
    // Path on the board for a remove; a put and a list build theirs.
    std::string path;
    Bytes data;
    uint32_t offset = 0;
    uint32_t sent = 0;
    uint32_t mark = 0;
    bool restarted = false;
    std::vector<std::string> found;
  };
  struct SoundJob {
    uint8_t function_id = 0;
    Bytes params;
    std::optional<uint8_t> volume;
  };

  std::string PathOf(const std::string& name) const;
  bool Listed(const std::string& name) const;
  void Refresh();
  RpcCall FileCall(FileJob& job);
  void OnFileResult(const LinkEvent& event, double now);
  void EndFile(const std::string& code, double now);
  void EndTransfer(const std::string& name, const std::string& code);
  std::string Queue(SoundJob job);

  BoardSoundConfig config_;
  std::optional<SoundDialect> dialect_;
  std::optional<uint32_t> file_version_;
  std::optional<uint32_t> sound_version_;
  BoardSoundState state_;
  std::deque<FileJob> file_jobs_;
  // The call on its way: 0 none, kPending handed out but not yet queued.
  static constexpr uint32_t kPending = 0x10000;
  uint32_t file_call_ = 0;
  uint32_t sound_call_ = 0;
  uint16_t pending_service_ = 0;
  double next_file_s_ = 0;
  int busy_count_ = 0;
  uint32_t block_bytes_ = 0;
  std::deque<SoundJob> sound_jobs_;
  std::optional<uint8_t> board_volume_;
  std::optional<uint8_t> volume_due_;
  std::vector<std::string> log_;
};

// When sound definitions go to the board: those that keep the firmware from playing sounds of its own once the host
// plays the sounds, an empty set that brings the sounds of the firmware back once the host wants them back. Each once
// per word of the host and only while the mower stands with the blade off, because the board writes every set it
// takes to its flash and keeps it there.
class FirmwareQuiet {
 public:
  // hw/sound/firmware_sounds: quiet, own, or leave the board as it is.
  enum class Want { kLeave, kQuiet, kOwn };

  explicit FirmwareQuiet(double take_s) : take_s_(take_s) {
  }

  void SetWant(Want want) {
    want_ = want;
  }
  // What the definitions of the last kSend are for.
  Want sent() const {
    return sent_;
  }

  enum class Step {
    kNone,
    // Give the sound service the definitions of sent() and claim it again.
    kSend,
    // The service runs with them: later claims go without, the board has them.
    kTaken,
    // The service does not run with them: claim it again without, the board keeps what it had.
    kRefused,
    // The board went away meanwhile: later claims go without, the next try waits for the service.
    kAway,
  };
  // sound_runs, file_runs: the two services run. The file service tells a board that refuses from one that is gone.
  Step Tick(double now, bool standing, bool sound_runs, bool file_runs);
  // The definitions of kSend did not go out.
  void NotSent() {
    state_ = State::kRefused;
  }

 private:
  enum class State { kIdle, kSending, kDone, kRefused };
  double take_s_;
  Want want_ = Want::kLeave;
  Want sent_ = Want::kLeave;
  State state_ = State::kIdle;
  double sent_s_ = 0;
};

}  // namespace xcore

#endif  // XCORE_DRIVER_BOARD_SOUND_H
