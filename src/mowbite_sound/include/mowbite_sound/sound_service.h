#ifndef MOWBITE_SOUND_SOUND_SERVICE_H
#define MOWBITE_SOUND_SOUND_SERVICE_H

#include <cstdint>
#include <functional>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_bridge/rpc_outcome.h"
#include "mowbite_sound/wav.h"
#include "mowbite_time/quiet.h"

namespace mowbite_sound {

using Json = nlohmann::ordered_json;

// The emergency bits of a lift: LIFT and LIFT_MULTIPLE.
constexpr uint32_t kLiftBits = (1u << 3) | (1u << 4);
// Charge (0..1) at which charging is done.
constexpr double kCharged = 0.99;
// Largest original of a vendor announcement in bytes.
constexpr int64_t kMaxVendorBytes = 1 << 20;
// All originals and WAVs together in bytes.
constexpr int64_t kMaxStoreBytes = 40 << 20;
// Largest part of an upload in bytes, before base64.
constexpr int64_t kMaxPartBytes = 512 << 10;
// An unfinished upload is dropped this long after its last part, in s.
constexpr double kUploadExpiry = 60.0;
// Volume of the test tone while the volume is 0: the owner has to hear it to answer.
constexpr int kTestVolume = 60;

// A situation of the catalog (mowbite_api::SoundSituations); which file each has is the platform's.
bool IsSituation(const std::string& name);

// <dir>/<situation><extension>: the original (.mp3) and the WAV (.wav) of a vendor's announcement.
std::string SoundPath(const std::string& dir, const std::string& situation, const char* extension);

// How a conversion of an MP3 to a WAV ended.
enum class Converted { kOk, kNotMp3, kTooLong, kFailed };

// MP3 to WAV, and why not.
using Convert = std::function<Converted(const std::string& mp3, const std::string& wav, std::string* error)>;

// The sound of a situation as sounds.json keeps it; the files are <name>.mp3 (original) and <name>.wav.
struct SoundFile {
  // vendor: an announcement of the maker of the mower; upload: one of the user; os: made by the OS (OsSound), never
  // in sounds.json.
  std::string source;
  // The vendor's code of the announcement, empty for an upload.
  std::string code;
  // Of the original.
  int64_t size = 0;
  std::string sha256;
  double seconds = 0;
};

struct Cue {
  std::string situation;
  // The WAV to play.
  std::string path;
  // Factor on every sample, more than 0 and at most 1.
  double gain = 0;
  // An alarm: without a file that can be read (also an empty path) AlarmTone plays.
  bool alarm = false;
  // SHA-256 of the original of path, empty without a file.
  std::string sha256;
};

// What plays the cues, never waiting for the sound: one at a time, a newer cue replaces one that waits; Stop ends the one
// playing within 0.1 s and drops the one waiting.
class Sink {
 public:
  virtual ~Sink() = default;
  virtual void Play(const Cue& cue) = 0;
  virtual void Stop() = 0;
  // Whether the cue would play now; false while its file is on its way to the device or the device does not
  // answer. An empty path asks for a tone.
  virtual bool Ready(const Cue&) const { return true; }
  // Whether the last sound did not reach the speaker. Refuses nothing: only the next one tells whether it is back.
  virtual bool Failed() const { return false; }
  // A short tone that tells the owner whether a speaker is there; the s it lasts.
  virtual double Test(double /*gain*/) { return 0; }
  // A tone of mowbite_api::LoginTones(); the s it lasts.
  virtual double LoginTone(const std::string& /*tone*/, double /*gain*/) { return 0; }
  // Whether the Play of an alarm also ends the sound that plays; then no Stop goes before it, which could reach the
  // device after it.
  virtual bool AlarmEndsTheSound() const { return false; }
};

// Free bytes for unprivileged users on the file system of a path, -1 when unknown.
using FreeBytes = std::function<int64_t(const std::string& path)>;
int64_t FreeBytesOf(const std::string& path);

// The checks of a received upload away from the executor.
struct UploadJob {
  std::string situation;
  std::string sha256;
  // The original as received.
  std::string bytes;
  // The folder of the uploads.
  std::string dir;
  // Bytes of all other originals and WAVs.
  int64_t stored = 0;
  int64_t reserve_bytes = 0;
  FreeBytes free_bytes;
};

using mowbite_bridge::RpcOutcome;

// The quiet time of the sounds: muted, or quieter at volume % of the volume. The warnings (the alarm of an emergency,
// the announcement of a start of the schedule or of a path backwards) keep their volume unless warnings is quiet.
// sound.play is not affected, volume 0 stays silent.
struct SoundQuiet {
  mowbite_time::QuietTime time;
  bool mute = false;
  int volume = 30;
  bool warnings_quiet = false;
};

struct SoundConfig {
  // Where the originals, WAVs and sounds.json are kept; uploads in <dir>/upload.
  std::string dir;
  // Gain at volume 100, 0 to 1: the OS never plays louder.
  double max_volume = 1.0;
  // Volume (0 to 100) without one in sounds.json.
  int volume = 60;
  // Shortest time in s between two plays of one situation for its event.
  double min_gap = 10.0;
  // Bytes an upload leaves free on the file system of dir: the reserve of the journal.
  int64_t reserve_bytes = 0;
  FreeBytes free_bytes = FreeBytesOf;
  // The OS cannot tell whether a speaker is connected (a board that takes one as an option): nothing plays but the
  // test tone until the owner said so with sound.speaker.
  bool ask_speaker = false;
  // Volume of the talk of the app (0 to 100) without one in sounds.json.
  int talk = 80;
  // The sounds the OS makes itself (OsSound); off where the mower never meets their situations (no sensor behind it
  // for BACKWARDS_START). The one before a start by itself (SCHEDULE_START) it always makes.
  bool os_sounds = true;
};

// What FinishUpload found: the file when it is good, else the refusal or error to answer with.
struct UploadResult {
  std::optional<SoundFile> file;
  RpcOutcome failure;
};

// Checks the received original (sha256, MP3, length, room), converts it and puts both files under their names in the
// upload folder, nothing of a refusal. Safe to run in a thread of its own.
UploadResult FinishUpload(const UploadJob& job, const Convert& convert);

// <dir>/<situation>-<first 16 of sha256><extension>: the files of an upload.
std::string UploadPath(const std::string& dir, const std::string& situation, const std::string& sha256,
                       const char* extension);

// The sounds of the mower without ROS: which situation an event or a change of state means, the emergency over all of
// them, the RPC methods sound.* and sounds.json. An upload of the user plays instead of the vendor's announcement,
// which stays for sound.delete; the sound of the OS plays where neither is.
class SoundService {
 public:
  SoundService(SoundConfig config, Sink* sink);

  // Files, uploads and settings of sounds.json, removing upload files it does not name; what of it is not usable, ""
  // when it is fine or missing. Then the file stays as sounds.json.bad.
  std::string Load();
  // The vendor's files after an import; writes sounds.json, "" or why it could not.
  std::string SetFiles(std::map<std::string, SoundFile> files);
  // Writes the sounds of the OS to <dir>/os, without os_sounds only the one of SCHEDULE_START; "" or why one could not
  // be (that situation then has none of the OS).
  std::string MakeOsSounds();
  const std::map<std::string, SoundFile>& files() const { return files_; }
  const std::map<std::string, SoundFile>& uploads() const { return uploads_; }
  int volume() const { return volume_; }
  int talk() const { return talk_; }
  const SoundQuiet& quiet() const { return quiet_; }
  // The owner said that the speaker he was asked for is there: the host plays the sounds of the mower.
  bool HostSounds() const { return config_.ask_speaker && MayPlay(); }
  // hw/sound/firmware_sounds: quiet while the host plays the sounds, own to bring back those of the firmware after
  // they were turned quiet, else empty.
  std::string FirmwareSoundsWanted() const;
  // firmware_sounds of hw/sound/state: what the board took in this run of the driver; "" or why it was not stored.
  std::string OnFirmwareSounds(const std::string& taken);
  // board_sounds of sound.list: own, quiet, pending, null where the OS does not ask for the speaker.
  Json BoardSounds() const;
  // Whether DOCKING_START would play now at a volume above 0: a speaker that may play and answers, a sound for it that is
  // at the speaker, no emergency and no quiet time. Docking does not start again by itself without it (sound/docking_tone).
  bool DockingTonePlays() const;
  // Why the owner may not talk over the speaker now: EMERGENCY, NO_SPEAKER, MUTED (talk 0) or NOT_READY; empty when
  // he may, with (talk/100)² in *share, the share of the most gain of a talk. Neither volume nor quiet time count.
  std::string TalkRefusal(double* share) const;
  bool EmergencyNow() const { return InEmergency(); }
  // The sound of every situation that has one: SHA-256 of its original -> its WAV.
  std::map<std::string, std::string> ActiveWavs() const;

  // Every method; sound.test and sound.speaker are offered only where the speaker is asked for.
  static const std::vector<std::string>& Methods();
  const std::vector<std::string>& Offered() const { return offered_; }
  // nullopt for a method of another node; now in monotonic s.
  std::optional<RpcOutcome> Call(const std::string& method, const Json& params, double now);
  // Takes the result of FinishUpload into sounds.json and gives the answer to the last part; until then every upload
  // is BUSY.
  RpcOutcome CompleteUpload(const UploadResult& result);
  // The job of the last part of an upload, once: its answer is CompleteUpload of FinishUpload of the job.
  std::optional<UploadJob> TakeUploadJob();

  // An event of events/json.
  void OnEvent(const Json& event, double now);
  // The emergency of the driver (hw/status, 10 Hz) and of robot_state (1 Hz): either one counts, the bits of both.
  void OnDriverEmergency(bool emergency, uint32_t bits, double now);
  void OnRobotState(const std::string& state, bool emergency, uint32_t bits, bool charging, double battery,
                    double now, const std::string& sub_state = "");
  // logic/alarm: while its siren is true the sound of SIREN again and again, over everything but the start of an
  // emergency, at volume 100 whatever the volume and the quiet time, at most kSirenMaxS.
  void OnAlarm(const Json& alarm, double now);
  // The hold of an update in unix s, 0 for none.
  void SetHold(int64_t until) { hold_until_ = until; }
  // What the quiet time needs and the wall clock (unix s); the node sets it once a second.
  void SetQuietFacts(const mowbite_time::QuietFacts& facts, int64_t wall);

 private:
  struct Emergency {
    bool seen = false;
    bool on = false;
    uint32_t bits = 0;
  };

  // The upload that receives parts or is checked.
  struct Upload {
    std::string situation;
    std::string sha256;
    int64_t parts = 0;
    // The part it waits for; parts once all came and FinishUpload runs.
    int64_t next = 0;
    std::string bytes;
    double last = 0;
    bool Checked() const { return next == parts; }
  };

  // s of siren_seconds of alarm.settings at most.
  static constexpr double kSirenMaxS = 600;
  void SoundSiren(double now);
  void UpdateEmergency(Emergency* source, bool emergency, uint32_t bits, double now);
  bool InEmergency() const { return driver_.on || robot_.on; }
  uint32_t EmergencyBits() const { return driver_.bits | robot_.bits; }
  // Plays the situation's file unless the emergency, volume 0 or its last play min_gap ago keep it quiet. An alarm
  // (EMERGENCY, LIFT_TRIGGERED) plays every time: LIFT_TRIGGERED without a file of its own as EMERGENCY, without
  // either as the tone of the player.
  // Whether the sink got the cue.
  bool Announce(const std::string& situation, double now);
  void OnState(const std::string& state, const std::string& sub_state, double now);
  // The gain of a volume of 0 to 100.
  double Gain(double volume) const;
  // Whether the quiet time holds the sounds now.
  bool Quiet() const;
  // The upload of the situation, else the vendor's file, else the one of the OS; null for none.
  const SoundFile* Active(const std::string& situation) const;
  std::string WavOf(const std::string& situation) const;
  // The cue of a situation with a sound.
  Cue CueOf(const std::string& situation, double gain, bool alarm = false) const;
  std::string UploadDir() const;
  std::string OsDir() const;
  void RemoveUpload(const std::string& situation, const std::string& sha256) const;
  // Bytes of all originals and WAVs but those of the upload of situation.
  int64_t StoredBytes(const std::string& situation) const;
  std::string StorePath() const;
  // in_part: the rest was taken.
  std::string LoadStore(bool* in_part);
  std::string Save();

  RpcOutcome List() const;
  RpcOutcome Play(const Json& params);
  RpcOutcome Stop();
  RpcOutcome Volume(const Json& params);
  RpcOutcome SetQuiet(const Json& params);
  RpcOutcome SetSirenTone(const Json& params);
  // <dir>/os/<situation>.wav and its entry in os_; "" or why not.
  std::string MakeOsSound(const std::string& situation, const Wav& wav);
  RpcOutcome Test();
  RpcOutcome LoginTone(const Json& params);
  RpcOutcome SetSpeaker(const Json& params);
  // No speaker is asked for, or the owner said it is there.
  bool MayPlay() const { return !config_.ask_speaker || speaker_ == true; }
  RpcOutcome ReceivePart(const Json& params, double now);
  RpcOutcome Delete(const Json& params);
  RpcOutcome RefuseInHold(const std::string& what) const;

  SoundConfig config_;
  Sink* sink_;
  std::vector<std::string> offered_;
  // The vendor's announcements, the uploads and the sounds of the OS, by situation.
  std::map<std::string, SoundFile> files_;
  std::map<std::string, SoundFile> uploads_;
  std::map<std::string, SoundFile> os_;
  std::optional<Upload> upload_;
  std::optional<UploadJob> upload_job_;
  int volume_;
  int talk_;
  // What the owner said of the speaker, nothing yet without a value.
  std::optional<bool> speaker_;
  // The board holds the definitions that keep its firmware quiet, as its driver told last; stored.
  bool board_quiet_ = false;
  SoundQuiet quiet_;
  // One of SirenTones() (mowbite_api).
  std::string siren_tone_;
  mowbite_time::QuietClock quiet_clock_;
  int64_t hold_until_ = 0;
  Emergency driver_;
  Emergency robot_;
  // The state of the logic, from STATE once one came, before that from robot_state.
  std::string state_;
  std::string sub_state_;
  bool state_from_events_ = false;
  // The announcement of the drive home from a stand on the lawn (HOME_START): its end and the next tone.
  std::optional<double> home_until_;
  double home_tone_at_ = 0;
  std::optional<bool> charging_;
  double battery_ = 0;
  std::map<std::string, double> last_played_;
  // When the siren sounds next and when it ends without a word of the logic; nothing while it is off.
  std::optional<double> siren_at_;
  double siren_end_ = 0;
};

// The folders of the vendor's announcements in the order to look in: a * matches as in the shell, matches of one
// pattern newest version first.
std::vector<std::string> VendorDirs(const std::vector<std::string>& patterns);

// The vendor's announcement by situation (codes: situation -> code, the file <code>.mp3 in the first of dirs that has
// it) next to what have already holds: a situation with the same code and its WAV is kept; every other one is copied,
// converted and checked. Uploads are not its business. notes tells what was left out and why.
std::map<std::string, SoundFile> ImportVendor(const std::string& dir, const std::map<std::string, SoundFile>& have,
                                              const std::map<std::string, std::string>& codes,
                                              const std::vector<std::string>& dirs, const Convert& convert,
                                              std::vector<std::string>* notes);

}  // namespace mowbite_sound

#endif  // MOWBITE_SOUND_SOUND_SERVICE_H
