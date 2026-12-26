#include "mowbite_sound/player.h"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <vector>

#include "mowbite_hold/file_io.h"
#include "mowbite_sound/wav.h"

namespace mowbite_sound {

namespace {

// Pieces per second: Stop ends a sound after at most one piece.
constexpr uint32_t kPiecesPerSecond = 20;
constexpr auto kQueuedPoll = std::chrono::milliseconds(10);

class FileOutput : public Output {
 public:
  explicit FileOutput(std::string path) : path_(std::move(path)) {}

  bool Open(const Cue& cue, uint32_t rate, std::string* error) override {
    situation_ = cue.situation;
    rate_ = rate;
    return Append(Json{{"event", "start"}, {"situation", cue.situation}, {"gain", cue.gain}, {"rate", rate}}, error);
  }

  bool Write(const int16_t*, size_t count, std::string*) override {
    std::this_thread::sleep_for(std::chrono::duration<double>(static_cast<double>(count) / rate_));
    return true;
  }

  double Queued() override { return 0; }

  void Close(bool drop) override {
    std::string error;
    Append(Json{{"event", drop ? "stopped" : "done"}, {"situation", situation_}}, &error);
  }

 private:
  bool Append(const Json& line, std::string* error) {
    const int fd = ::open(path_.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd < 0) {
      *error = "cannot open " + path_;
      return false;
    }
    const std::string text = line.dump() + "\n";
    const bool ok = ::write(fd, text.data(), text.size()) == static_cast<ssize_t>(text.size());
    ::close(fd);
    if (!ok) *error = "cannot write " + path_;
    return ok;
  }

  std::string path_;
  std::string situation_;
  uint32_t rate_ = 1;
};

class FdInput : public LiveInput {
 public:
  explicit FdInput(int fd) : fd_(fd) { ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL) | O_NONBLOCK); }
  ~FdInput() override { ::close(fd_); }

  long Read(int16_t* samples, size_t max) override {
    if (ended_) return -1;
    char* bytes = reinterpret_cast<char*>(samples);
    // A byte of half a sample from the last read comes first.
    size_t have = 0;
    if (half_) {
      bytes[0] = *half_;
      half_.reset();
      have = 1;
    }
    const ssize_t got = ::read(fd_, bytes + have, max * sizeof(int16_t) - have);
    if (got == 0 || (got < 0 && errno != EAGAIN && errno != EINTR)) {
      ended_ = true;
      return -1;
    }
    if (got > 0) have += static_cast<size_t>(got);
    if (have % 2) half_ = bytes[--have];
    return static_cast<long>(have / sizeof(int16_t));
  }

 private:
  int fd_;
  std::optional<char> half_;
  bool ended_ = false;
};

int16_t Scaled(int16_t sample, double gain) {
  return static_cast<int16_t>(std::clamp(static_cast<double>(std::lround(sample * gain)), -32768.0, 32767.0));
}

}  // namespace

std::unique_ptr<LiveInput> MakeFdInput(int fd) {
  return std::make_unique<FdInput>(fd);
}

std::unique_ptr<Output> MakeFileOutput(const std::string& path) {
  return std::make_unique<FileOutput>(path);
}

Player::Player(std::unique_ptr<Output> output, std::function<void(const std::string&)> log)
    : output_(std::move(output)), log_(std::move(log)), thread_([this] { Run(); }) {}

Player::~Player() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
    stop_ = true;
    end_live_ = static_cast<int>(TalkEnd::kStopped);
    DropWaitingTalk(TalkEnd::kStopped);
  }
  wake_.notify_all();
  thread_.join();
}

void Player::Play(const Cue& cue) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    waiting_ = cue;
    // Warnings first: no talk goes on or waits behind a cue.
    DropWaitingTalk(TalkEnd::kCue);
    end_live_ = static_cast<int>(TalkEnd::kCue);
  }
  wake_.notify_all();
}

void Player::Stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    waiting_.reset();
    stop_ = true;
    DropWaitingTalk(TalkEnd::kStopped);
    end_live_ = static_cast<int>(TalkEnd::kStopped);
  }
  wake_.notify_all();
}

void Player::Talk(LiveTalk talk) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    DropWaitingTalk(TalkEnd::kStopped);
    end_live_ = static_cast<int>(TalkEnd::kStopped);
    waiting_talk_ = std::move(talk);
  }
  wake_.notify_all();
}

void Player::EndTalk() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    DropWaitingTalk(TalkEnd::kStopped);
    end_live_ = static_cast<int>(TalkEnd::kStopped);
  }
  wake_.notify_all();
}

void Player::DropWaitingTalk(TalkEnd why) {
  if (!waiting_talk_) return;
  if (waiting_talk_->ended) dropped_.emplace_back(std::move(waiting_talk_->ended), why);
  waiting_talk_.reset();
}

void Player::Run() {
  while (true) {
    std::optional<Cue> cue;
    std::optional<LiveTalk> talk;
    std::vector<std::pair<std::function<void(TalkEnd)>, TalkEnd>> dropped;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [this] { return quit_ || waiting_ || waiting_talk_ || !dropped_.empty(); });
      dropped.swap(dropped_);
      if (!quit_ && waiting_) {
        cue = std::move(waiting_);
        waiting_.reset();
        stop_ = false;
      } else if (!quit_ && waiting_talk_) {
        talk = std::move(waiting_talk_);
        waiting_talk_.reset();
        end_live_ = -1;
      }
    }
    for (auto& [ended, why] : dropped) ended(why);
    if (cue) PlayOne(*cue);
    if (talk) PlayLive(*talk);
    if (!cue && !talk && dropped.empty()) return;
  }
}

void Player::PlayOne(const Cue& cue) {
  std::string error;
  std::optional<Wav> wav;
  if (!cue.path.empty()) {
    std::string bytes;
    if (mowbite_hold::ReadSmallFile(cue.path, kMaxWavBytes, &bytes, &error) != mowbite_hold::FileRead::kText) {
      log_(cue.situation + ": cannot read " + cue.path + " " + error);
    } else {
      wav = DecodeWav(bytes, &error);
      if (!wav) log_(cue.situation + ": " + cue.path + ": " + error);
    }
  }
  if (!wav && cue.alarm) wav = AlarmTone();
  if (!wav) return;
  failed_ = !output_->Open(cue, wav->rate, &error);
  if (failed_) {
    log_(cue.situation + ": " + error);
    return;
  }
  const size_t piece = std::max<size_t>(1, wav->rate / kPiecesPerSecond);
  std::vector<int16_t> buffer(piece);
  const auto& samples = wav->samples;
  for (size_t at = 0; at < samples.size() && !stop_; at += piece) {
    const size_t count = std::min(piece, samples.size() - at);
    for (size_t i = 0; i < count; ++i) {
      const double value = std::lround(samples[at + i] * cue.gain);
      buffer[i] = static_cast<int16_t>(std::clamp(value, -32768.0, 32767.0));
    }
    if (!output_->Write(buffer.data(), count, &error)) {
      failed_ = true;
      log_(cue.situation + ": " + error);
      output_->Close(true);
      return;
    }
  }
  while (!stop_ && output_->Queued() > 0) std::this_thread::sleep_for(kQueuedPoll);
  output_->Close(stop_);
}

void Player::PlayLive(LiveTalk& talk) {
  TalkEnd why = TalkEnd::kFailed;
  std::string error;
  failed_ = !output_->Open(Cue{"talk", "", talk.gain, false, ""}, talk.rate, &error);
  if (failed_) {
    log_("talk: " + error);
    if (talk.ended) talk.ended(why);
    return;
  }
  const auto samples_of = [&](double s) { return static_cast<size_t>(s * talk.rate); };
  const size_t piece = std::max<size_t>(1, talk.rate / kPiecesPerSecond);
  std::vector<int16_t> buffer(piece), read(piece);
  std::deque<int16_t> held;
  size_t played = 0, silent = 0;
  bool heard = false, input_ended = false;
  while (true) {
    if (const int end = end_live_.load(); end >= 0) {
      why = static_cast<TalkEnd>(end);
      break;
    }
    for (long got; !input_ended && (got = talk.input->Read(read.data(), read.size())) != 0;) {
      if (got < 0) {
        input_ended = true;
      } else {
        held.insert(held.end(), read.begin(), read.begin() + got);
      }
    }
    // Late samples are dropped, the oldest first: the talk never falls further behind than the buffer.
    if (held.size() > samples_of(talk.buffer_s)) held.erase(held.begin(), held.end() - samples_of(talk.buffer_s));
    if (input_ended && held.empty()) {
      why = TalkEnd::kEnded;
      break;
    }
    const size_t count = std::min(piece, held.size());
    for (size_t i = 0; i < count; ++i) buffer[i] = Scaled(held[i], talk.gain);
    std::fill(buffer.begin() + count, buffer.end(), 0);
    held.erase(held.begin(), held.begin() + count);
    if (count > 0) {
      heard = true;
      silent = 0;
    } else {
      silent += piece;
    }
    if (silent >= samples_of(heard ? talk.lost_s : talk.first_s)) {
      why = TalkEnd::kLost;
      break;
    }
    if (!output_->Write(buffer.data(), piece, &error)) {
      log_("talk: " + error);
      why = TalkEnd::kFailed;
      break;
    }
    played += piece;
    if (played >= samples_of(talk.max_s)) {
      why = TalkEnd::kTime;
      break;
    }
  }
  output_->Close(why != TalkEnd::kEnded);
  if (talk.ended) talk.ended(why);
}

}  // namespace mowbite_sound
