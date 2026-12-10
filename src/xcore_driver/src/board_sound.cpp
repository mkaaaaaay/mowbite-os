#include "xcore_driver/board_sound.h"

#include <algorithm>
#include <cstring>

namespace xcore {

namespace {

// Error numbers of the board's file system, as a write returns them.
constexpr int32_t kBoardInvalid = -22;
constexpr int32_t kBoardNoSpace = -28;
// A list that failed is asked for again after this long.
constexpr double kListRetryS = 5.0;
// More entries than any board holds: a list that claims more is cut off.
constexpr uint32_t kListMax = 2000;
constexpr size_t kSoundQueueMax = 4;
constexpr size_t kNotesMax = 8;
constexpr uint8_t kWaveSine = 0;

Bytes TextBytes(const std::string& text) {
  return Bytes(text.begin(), text.end());
}

Bytes U8Bytes(uint8_t value) {
  return Bytes{value};
}

Bytes U16Bytes(uint16_t value) {
  Writer w;
  w.U16(value);
  return w.Take();
}

Bytes U32Bytes(uint32_t value) {
  Writer w;
  w.U32(value);
  return w.Take();
}

bool EndsWith(const std::string& text, const char* end) {
  const size_t n = std::strlen(end);
  return text.size() >= n && text.compare(text.size() - n, n, end) == 0;
}

}  // namespace

Bytes RpcParams(const std::vector<Bytes>& values) {
  std::vector<Section> sections;
  sections.reserve(values.size());
  for (size_t i = 0; i < values.size(); i++) sections.push_back(Section{static_cast<uint16_t>(i), values[i]});
  return EncodeSections(sections);
}

uint32_t FileMark(const Bytes& data) {
  // FNV-1a.
  uint32_t hash = 2166136261u;
  for (uint8_t byte : data) hash = (hash ^ byte) * 16777619u;
  return hash ? hash : 1;
}

bool ValidSoundName(const std::string& name) {
  if (name.empty() || name.size() > 40 || name[0] == '.') return false;
  if (EndsWith(name, ".tmp") || EndsWith(name, ".hash")) return false;
  return std::all_of(name.begin(), name.end(), [](char c) {
    return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
  });
}

std::optional<ListPage> DecodeListPage(const Bytes& value, const SoundDialect& dialect) {
  Reader r(value);
  ListPage page;
  page.total = r.U32();
  const uint32_t count = r.U32();
  const size_t entry = dialect.list_path_bytes + 4;
  if (r.failed() || count > r.remaining() / entry) return std::nullopt;
  for (uint32_t i = 0; i < count; i++) {
    const uint8_t* field = value.data() + 8 + i * entry;
    const char* text = reinterpret_cast<const char*>(field);
    ListPage::Entry e;
    e.path.assign(text, strnlen(text, dialect.list_path_bytes));
    Reader mark(field + dialect.list_path_bytes, 4);
    e.mark = mark.U32();
    page.entries.push_back(std::move(e));
  }
  return page;
}

BoardSound::BoardSound(const BoardSoundConfig& config) : config_(config) {
}

std::string BoardSound::PathOf(const std::string& name) const {
  return config_.dir + "/" + name;
}

bool BoardSound::Listed(const std::string& name) const {
  return std::find(state_.files.begin(), state_.files.end(), name) != state_.files.end();
}

void BoardSound::SetServices(std::optional<uint32_t> file_version, std::optional<uint32_t> sound_version, double now) {
  if (file_version == file_version_ && sound_version == sound_version_) return;
  file_version_ = file_version;
  sound_version_ = sound_version;
  for (const auto& job : file_jobs_) {
    if (job.kind == FileJob::Kind::kPut) EndTransfer(job.name, sound_code::kFailed);
  }
  file_jobs_.clear();
  sound_jobs_.clear();
  file_call_ = 0;
  sound_call_ = 0;
  busy_count_ = 0;
  board_volume_.reset();
  volume_due_.reset();
  dialect_ = file_version ? SoundDialectOf(*file_version) : std::nullopt;
  const bool available = dialect_ && sound_version && (*sound_version == 1 || *sound_version == 2);
  BoardSoundState fresh;
  fresh.available = available;
  // The board keeps the definitions it took on its flash.
  fresh.firmware_sounds = state_.firmware_sounds;
  fresh.last_name = state_.last_name;
  fresh.last_code = state_.last_code;
  state_ = fresh;
  block_bytes_ = 0;
  if (!available) return;
  log_.push_back("Sound of the board: file service v" + std::to_string(*file_version) + ", sound service v" +
                 std::to_string(*sound_version));
  next_file_s_ = now;
  Refresh();
}

void BoardSound::Refresh() {
  // A list not yet begun covers this request as well.
  for (size_t i = 0; i < file_jobs_.size(); i++) {
    const bool in_flight = i == 0 && (file_call_ != 0 || file_jobs_[i].offset != 0);
    if (file_jobs_[i].kind == FileJob::Kind::kList && !in_flight) return;
  }
  if (dialect_ && dialect_->stats) {
    FileJob stats;
    stats.kind = FileJob::Kind::kStats;
    file_jobs_.push_back(std::move(stats));
  }
  file_jobs_.push_back(FileJob{});
}

std::string BoardSound::Put(const std::string& name, Bytes data, bool standing) {
  if (!state_.available) return sound_code::kUnavailable;
  if (!ValidSoundName(name) || data.empty()) return sound_code::kInvalid;
  if (data.size() > config_.max_file_bytes) return sound_code::kTooLarge;
  if (!standing) return sound_code::kMoving;
  if (!state_.transfer.empty()) return sound_code::kBusy;
  // The board keeps blocks for its own records; two more cover the mark file and the directory.
  if (state_.total_bytes > 0 && data.size() + 2 * static_cast<size_t>(block_bytes_) > state_.free_bytes) {
    return sound_code::kNoSpace;
  }
  FileJob job;
  job.kind = FileJob::Kind::kPut;
  job.name = name;
  job.mark = FileMark(data);
  job.data = std::move(data);
  state_.transfer = name;
  state_.transfer_done = 0;
  state_.transfer_bytes = static_cast<uint32_t>(job.data.size());
  file_jobs_.push_back(std::move(job));
  return sound_code::kOk;
}

std::string BoardSound::Remove(const std::string& name, bool standing) {
  if (!state_.available) return sound_code::kUnavailable;
  if (!ValidSoundName(name)) return sound_code::kInvalid;
  if (!standing) return sound_code::kMoving;
  if (state_.transfer == name) return sound_code::kBusy;
  // The staging file of an upload that never ended goes first, without a result of its own.
  FileJob staging;
  staging.kind = FileJob::Kind::kRemove;
  staging.path = PathOf(name) + ".tmp";
  file_jobs_.push_back(std::move(staging));
  FileJob job;
  job.kind = FileJob::Kind::kRemove;
  job.name = name;
  job.path = PathOf(name);
  file_jobs_.push_back(std::move(job));
  return sound_code::kOk;
}

std::string BoardSound::Queue(SoundJob job) {
  if (sound_jobs_.size() >= kSoundQueueMax) return sound_code::kBusy;
  sound_jobs_.push_back(std::move(job));
  return sound_code::kOk;
}

std::string BoardSound::Play(const std::string& name, uint8_t volume, bool preempt) {
  if (!state_.available) return sound_code::kUnavailable;
  if (!ValidSoundName(name) || volume > 100) return sound_code::kInvalid;
  // Before the first list the board decides; it plays nothing for a file it does not have.
  if (state_.listed && !Listed(name)) return sound_code::kNotFound;
  SoundJob job;
  job.function_id = sound::kFnPlayMp3;
  job.params = RpcParams({TextBytes(PathOf(name)), U8Bytes(preempt ? 1 : 0)});
  job.volume = volume;
  return Queue(std::move(job));
}

std::string BoardSound::Tone(const std::vector<SoundNote>& notes, uint8_t volume, bool preempt) {
  if (!state_.available) return sound_code::kUnavailable;
  if (notes.empty() || notes.size() > kNotesMax || volume > 100) return sound_code::kInvalid;
  std::string text;
  for (const auto& note : notes) {
    if (note.ms == 0) return sound_code::kInvalid;
    if (!text.empty()) text += " ";
    text += std::to_string(note.hz) + ":" + std::to_string(note.ms);
  }
  SoundJob job;
  job.function_id = sound::kFnPlaySequence;
  // Sequence, wave, volume of the notes under the main volume, unison, detune, attack, decay, preempt, repeat.
  job.params = RpcParams({TextBytes(text), U8Bytes(kWaveSine), U8Bytes(100), U8Bytes(1), U16Bytes(0), U8Bytes(0),
                          U8Bytes(0), U8Bytes(preempt ? 1 : 0), U16Bytes(0)});
  job.volume = volume;
  return Queue(std::move(job));
}

std::string BoardSound::Stop() {
  if (!state_.available) return sound_code::kUnavailable;
  // What waits is dropped; a call on its way keeps its place until its answer.
  while (sound_jobs_.size() > (sound_call_ != 0 ? 1u : 0u)) sound_jobs_.pop_back();
  SoundJob job;
  job.function_id = sound::kFnStop;
  sound_jobs_.push_back(std::move(job));
  return sound_code::kOk;
}

RpcCall BoardSound::FileCall(FileJob& job) {
  RpcCall call;
  call.timeout_s = config_.file_timeout_s;
  call.attempts = config_.file_attempts;
  switch (job.kind) {
    case FileJob::Kind::kStats:
      call.function_id = files::kFnStats;
      break;
    case FileJob::Kind::kList:
      call.function_id = files::kFnList;
      call.params = RpcParams({TextBytes(config_.dir), U32Bytes(job.offset)});
      break;
    case FileJob::Kind::kRemove:
      call.function_id = files::kFnRemove;
      call.params = RpcParams({TextBytes(job.path)});
      break;
    case FileJob::Kind::kPut: {
      const size_t left = job.data.size() - job.offset;
      // dialect_ is set while the services are available, and only then a job waits.
      const size_t chunk = std::min(left, dialect_ ? dialect_->chunk_bytes : size_t{256});
      job.sent = static_cast<uint32_t>(chunk);
      const auto begin = job.data.begin() + job.offset;
      call.function_id = files::kFnWrite;
      call.params = RpcParams({TextBytes(PathOf(job.name)), U32Bytes(job.offset), Bytes(begin, begin + chunk),
                               U32Bytes(chunk == left ? job.mark : 0)});
      break;
    }
  }
  return call;
}

std::optional<BoardSound::Call> BoardSound::Next(double now, bool standing) {
  if (!state_.available) return std::nullopt;
  if (sound_call_ == 0 && !sound_jobs_.empty()) {
    const SoundJob& job = sound_jobs_.front();
    if (job.volume && job.volume != board_volume_) volume_due_ = job.volume;
    RpcCall call;
    call.function_id = job.function_id;
    call.params = job.params;
    sound_call_ = kPending;
    pending_service_ = kSoundService;
    return Call{kSoundService, call};
  }
  if (file_call_ != 0 || file_jobs_.empty()) return std::nullopt;
  if (!standing) {
    // An upload does not wait for the mower to stand again: the host puts the file once more.
    if (file_jobs_.front().kind == FileJob::Kind::kPut) EndFile(sound_code::kMoving, now);
    return std::nullopt;
  }
  if (now < next_file_s_) return std::nullopt;
  file_call_ = kPending;
  pending_service_ = kFileService;
  return Call{kFileService, FileCall(file_jobs_.front())};
}

void BoardSound::OnQueued(uint16_t call_id, double now) {
  if (pending_service_ == kSoundService && sound_call_ == kPending) {
    sound_call_ = call_id;
  } else if (pending_service_ == kFileService && file_call_ == kPending) {
    file_call_ = call_id;
    // Refused by the link: the service is on its way out, SetServices follows.
    if (call_id == 0) next_file_s_ = now + config_.busy_pause_s;
  }
  pending_service_ = 0;
}

std::optional<uint8_t> BoardSound::TakeVolume() {
  if (!volume_due_) return std::nullopt;
  board_volume_ = volume_due_;
  volume_due_.reset();
  return board_volume_;
}

std::vector<std::string> BoardSound::TakeLog() {
  std::vector<std::string> lines;
  lines.swap(log_);
  return lines;
}

void BoardSound::OnResult(const LinkEvent& event, double now) {
  if (event.call_id == 0) return;
  if (event.call_id == file_call_) {
    OnFileResult(event, now);
    return;
  }
  if (event.call_id != sound_call_ || sound_jobs_.empty()) return;
  sound_call_ = 0;
  const uint8_t function_id = sound_jobs_.front().function_id;
  sound_jobs_.pop_front();
  const bool answered = event.kind == LinkEvent::Kind::kRpcResult && event.status == kRpcOk;
  if (!answered) {
    log_.push_back("Sound call " + std::to_string(function_id) + " to the board failed: " +
                   (event.kind == LinkEvent::Kind::kRpcFailed ? event.text : "status " + std::to_string(event.status)));
  } else if (event.value.size() != 1 || event.value[0] != 1) {
    log_.push_back("The board refused sound call " + std::to_string(function_id));
  }
}

void BoardSound::OnFileResult(const LinkEvent& event, double now) {
  file_call_ = 0;
  next_file_s_ = now + config_.file_pause_s;
  if (file_jobs_.empty()) return;
  if (event.kind == LinkEvent::Kind::kRpcFailed) {
    EndFile(sound_code::kFailed, now);
    return;
  }
  if (event.status == kRpcBusy) {
    // The service still works on a call: the same call again later, a write at its offset replaces what is there.
    if (++busy_count_ > config_.busy_retries) {
      EndFile(sound_code::kFailed, now);
    } else {
      next_file_s_ = now + config_.busy_pause_s;
    }
    return;
  }
  busy_count_ = 0;
  if (event.status != kRpcOk) {
    EndFile(sound_code::kFailed, now);
    return;
  }
  FileJob& job = file_jobs_.front();
  Reader r(event.value);
  switch (job.kind) {
    case FileJob::Kind::kStats: {
      const uint32_t total = r.U32();
      r.U32();
      const uint32_t free_bytes = r.U32();
      const uint32_t block = r.U32();
      if (r.failed()) {
        EndFile(sound_code::kFailed, now);
        return;
      }
      state_.total_bytes = total;
      state_.free_bytes = free_bytes;
      block_bytes_ = block;
      file_jobs_.pop_front();
      return;
    }
    case FileJob::Kind::kList: {
      // dialect_ is set while a job waits.
      auto page = dialect_ ? DecodeListPage(event.value, *dialect_) : std::nullopt;
      if (!page) {
        EndFile(sound_code::kFailed, now);
        return;
      }
      const std::string prefix = config_.dir + "/";
      for (const auto& entry : page->entries) {
        if (entry.path.compare(0, prefix.size(), prefix) != 0) continue;
        const std::string name = entry.path.substr(prefix.size());
        // A file without its mark never ended its upload.
        if (entry.mark != 0 && ValidSoundName(name)) job.found.push_back(name);
      }
      // Version 1 gives one entry per call and none for a name it cannot return: step past it.
      job.offset += std::max<uint32_t>(static_cast<uint32_t>(page->entries.size()), 1);
      if (job.offset >= std::min(page->total, kListMax)) {
        std::sort(job.found.begin(), job.found.end());
        state_.files = std::move(job.found);
        state_.listed = true;
        file_jobs_.pop_front();
      }
      return;
    }
    case FileJob::Kind::kRemove: {
      const uint8_t result = r.U8();
      EndFile(!r.failed() && result == 0 ? sound_code::kOk : sound_code::kFailed, now);
      return;
    }
    case FileJob::Kind::kPut: {
      const auto result = static_cast<int32_t>(r.U32());
      if (r.failed()) {
        EndFile(sound_code::kFailed, now);
      } else if (result == static_cast<int32_t>(job.sent)) {
        job.offset += job.sent;
        state_.transfer_done = job.offset;
        if (job.offset == job.data.size()) EndFile(sound_code::kOk, now);
      } else if (result == kBoardNoSpace) {
        EndFile(sound_code::kNoSpace, now);
      } else if (result == kBoardInvalid && job.offset > 0 && !job.restarted) {
        // The board lost the staged bytes (it restarted): once more from the start.
        job.restarted = true;
        job.offset = 0;
        state_.transfer_done = 0;
      } else {
        log_.push_back("Write of " + job.name + " at " + std::to_string(job.offset) + " returned " +
                       std::to_string(result));
        EndFile(sound_code::kFailed, now);
      }
      return;
    }
  }
}

void BoardSound::EndTransfer(const std::string& name, const std::string& code) {
  state_.transfer.clear();
  state_.transfer_done = 0;
  state_.transfer_bytes = 0;
  state_.last_name = name;
  state_.last_code = code;
  log_.push_back("Sound file " + name + (code.empty() ? " is on the board" : " not transferred: " + code));
}

void BoardSound::EndFile(const std::string& code, double now) {
  FileJob job = std::move(file_jobs_.front());
  file_jobs_.pop_front();
  busy_count_ = 0;
  switch (job.kind) {
    case FileJob::Kind::kPut:
      EndTransfer(job.name, code);
      if (!code.empty()) {
        FileJob staging;
        staging.kind = FileJob::Kind::kRemove;
        staging.path = PathOf(job.name) + ".tmp";
        file_jobs_.push_back(std::move(staging));
      }
      Refresh();
      break;
    case FileJob::Kind::kRemove:
      if (job.name.empty()) break;
      state_.last_name = job.name;
      state_.last_code = code;
      if (!code.empty()) log_.push_back("Sound file " + job.name + " not removed: " + code);
      Refresh();
      break;
    case FileJob::Kind::kStats:
      break;
    case FileJob::Kind::kList:
      log_.push_back("List of the sound files of the board failed, asking again");
      next_file_s_ = now + kListRetryS;
      Refresh();
      break;
  }
}

FirmwareQuiet::Step FirmwareQuiet::Tick(double now, bool standing, bool sound_runs, bool file_runs) {
  // Another word of the host sends again.
  if ((state_ == State::kDone || state_ == State::kRefused) && want_ != sent_) state_ = State::kIdle;
  switch (state_) {
    case State::kIdle:
      if (want_ == Want::kLeave || !standing || !sound_runs) return Step::kNone;
      sent_ = want_;
      state_ = State::kSending;
      sent_s_ = now;
      return Step::kSend;
    case State::kSending:
      if (sound_runs) {
        state_ = State::kDone;
        return Step::kTaken;
      }
      if (now - sent_s_ < take_s_) return Step::kNone;
      state_ = file_runs ? State::kRefused : State::kIdle;
      return file_runs ? Step::kRefused : Step::kAway;
    case State::kDone:
    case State::kRefused:
      return Step::kNone;
  }
  return Step::kNone;
}

}  // namespace xcore
