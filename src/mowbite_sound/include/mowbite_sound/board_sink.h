#ifndef MOWBITE_SOUND_BOARD_SINK_H
#define MOWBITE_SOUND_BOARD_SINK_H

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "mowbite_sound/sound_service.h"

namespace mowbite_sound {

// hw/sound/state as the sink needs it.
struct BoardState {
  bool available = false;
  bool listed = false;
  std::vector<std::string> files;
  std::string transfer;
  std::string last_name;
  std::string last_code;
};

struct BoardNote {
  // 0 is a pause.
  uint16_t hz = 0;
  uint16_t ms = 0;
};

// hw/sound of the driver and the encoder. encode makes the file the device plays from a WAV away from the caller
// and ends in OnEncoded; put and remove end in OnAnswer.
struct BoardPort {
  std::function<void(const std::string& name, int volume, bool preempt)> play;
  std::function<void(const std::vector<BoardNote>& notes, int volume, bool preempt)> tone;
  std::function<void()> stop;
  std::function<void(const std::string& name, const std::string& wav)> encode;
  std::function<void(const std::string& name, const std::string& bytes)> put;
  std::function<void(const std::string& name)> remove;
  std::function<void(const std::string& line)> log;
};

// First wait in s before a file the driver did not take is put again; doubled each time up to kBoardRetryMax.
constexpr double kBoardRetry = 10.0;
constexpr double kBoardRetryMax = 300.0;
// s the state of the device gets to show a removal or the start of a transfer.
constexpr double kBoardSettle = 3.0;
// s after which an answer or an end that did not come counts as lost.
constexpr double kBoardAnswer = 10.0;
constexpr double kBoardEncode = 60.0;
constexpr double kBoardTransfer = 600.0;

// The name on the device of the sound whose original has this SHA-256.
std::string BoardName(const std::string& sha256);
// The level of the device, 1 to 100, for a gain above 0.
int BoardVolume(double gain);
// The alarm without a file and the tone of sound.test.
const std::vector<BoardNote>& AlarmNotes();
const std::vector<BoardNote>& TestNotes();
// The notes of a tone of mowbite_api::LoginTones(), empty for another name.
const std::vector<BoardNote>& LoginNotes(const std::string& tone);

// The speaker of a device that plays files from its own storage (hw/sound): plays a cue as the file of its name on
// the device, an alarm without one as a tone, and keeps the files there equal to the sounds of the OS, one step at a
// time: files nobody wants are removed, missing ones encoded and put. Everything runs in the thread of the caller.
class BoardSink : public Sink {
 public:
  explicit BoardSink(BoardPort port);

  void Play(const Cue& cue) override;
  void Stop() override;
  bool Ready(const Cue& cue) const override;
  double Test(double gain) override;
  double LoginTone(const std::string& tone, double gain) override;
  // An alarm plays preempting.
  bool AlarmEndsTheSound() const override { return true; }

  void OnState(BoardState state, double now);
  // wanted: name on the device -> the WAV it is made from. While sync is false nothing is put and nothing removed.
  void SetWanted(std::map<std::string, std::string> wanted, bool sync);
  // The file encoded for the device, nullopt and why when that failed.
  void OnEncoded(const std::string& name, std::optional<std::string> bytes, const std::string& error);
  // The driver's answer to a put or remove: its code, empty when taken.
  void OnAnswer(const std::string& name, const std::string& code, double now);
  // The next step when one is due; about once a second.
  void Tick(double now);

 private:
  enum class Busy { kNone, kEncoding, kAsking, kMoving, kRemoving };

  // Plays notes as a tone of the board; the seconds they last.
  double PlayNotes(const std::vector<BoardNote>& notes, double gain, bool preempt);

  bool Has(const std::string& name) const;
  void Begin(Busy busy, const std::string& name, double now);
  void Retry(double now);
  // Like Retry, and the other files come first: this one may never work.
  void PutOff(double now, const std::string& why);
  // Begins the next step, without the names put off; false when there is none.
  bool Next(double now);
  // What was refused or given up is tried again at once.
  void ForgetFailures();
  // Frees the file kept for a put.
  void DropEncoded();
  void GiveUp(const std::string& name, const std::string& why);
  // The transfer of busy_name_ is over: look at how it ended.
  void EndMoving(double now);

  BoardPort port_;
  BoardState state_;
  std::map<std::string, std::string> wanted_;
  bool sync_ = false;
  Busy busy_ = Busy::kNone;
  std::string busy_name_;
  double busy_since_ = 0;
  // The state showed the transfer of busy_name_.
  bool moving_seen_ = false;
  // The file encoded last, kept until the device has it.
  std::string encoded_name_;
  std::string encoded_bytes_;
  // Names not tried again until the sounds change.
  std::set<std::string> failed_;
  // Names whose step failed: they wait until each other file had its turn.
  std::set<std::string> put_off_;
  // Names whose removal the driver took.
  std::set<std::string> removed_;
  double retry_at_ = 0;
  double retry_s_ = kBoardRetry;
};

}  // namespace mowbite_sound

#endif  // MOWBITE_SOUND_BOARD_SINK_H
