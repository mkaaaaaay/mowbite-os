#include "mowbite_sound/board_sink.h"

#include <algorithm>
#include <cmath>
#include <map>

namespace mowbite_sound {

std::string BoardName(const std::string& sha256) {
  return sha256.substr(0, 16) + ".mp3";
}

int BoardVolume(double gain) {
  return std::clamp(static_cast<int>(std::lround(gain * 100.0)), 1, 100);
}

const std::vector<BoardNote>& AlarmNotes() {
  static const std::vector<BoardNote> notes = {{2000, 150}, {0, 100}, {2000, 150}, {0, 100}, {2000, 150}, {0, 100}};
  return notes;
}

const std::vector<BoardNote>& TestNotes() {
  static const std::vector<BoardNote> notes = {{523, 180}, {659, 180}, {784, 360}};
  return notes;
}

BoardSink::BoardSink(BoardPort port) : port_(std::move(port)) {}

bool BoardSink::Has(const std::string& name) const {
  return std::find(state_.files.begin(), state_.files.end(), name) != state_.files.end();
}

void BoardSink::Play(const Cue& cue) {
  if (!state_.available) return;
  if (!(cue.gain > 0)) {
    // An alarm stands for the Stop that did not go before it.
    if (cue.alarm) port_.stop();
    return;
  }
  const int volume = BoardVolume(cue.gain);
  if (!cue.sha256.empty() && Has(BoardName(cue.sha256))) {
    port_.play(BoardName(cue.sha256), volume, cue.alarm);
  } else if (cue.alarm) {
    port_.tone(AlarmNotes(), volume, true);
  }
}

void BoardSink::Stop() {
  if (state_.available) port_.stop();
}

bool BoardSink::Ready(const Cue& cue) const {
  return state_.available && (cue.path.empty() || Has(BoardName(cue.sha256)));
}

const std::vector<BoardNote>& LoginNotes(const std::string& tone) {
  static const std::map<std::string, std::vector<BoardNote>> notes = {
      {"login-request", {{1568, 70}}},
      {"login-opened", {{1319, 80}, {1760, 120}}},
      {"login-refused", {{392, 140}, {0, 90}, {392, 180}}},
      {"login-closed", {{1760, 80}, {1175, 140}}},
  };
  static const std::vector<BoardNote> none;
  const auto found = notes.find(tone);
  return found == notes.end() ? none : found->second;
}

double BoardSink::PlayNotes(const std::vector<BoardNote>& notes, double gain, bool preempt) {
  port_.tone(notes, BoardVolume(gain), preempt);
  double ms = 0;
  for (const auto& note : notes) ms += note.ms;
  return ms / 1000.0;
}

double BoardSink::LoginTone(const std::string& tone, double gain) {
  const auto& notes = LoginNotes(tone);
  return notes.empty() ? 0 : PlayNotes(notes, gain, false);
}

double BoardSink::Test(double gain) {
  return PlayNotes(TestNotes(), gain, true);
}

void BoardSink::SetWanted(std::map<std::string, std::string> wanted, bool sync) {
  sync_ = sync;
  if (wanted == wanted_) return;
  wanted_ = std::move(wanted);
  ForgetFailures();
  if (!wanted_.count(encoded_name_)) DropEncoded();
}

void BoardSink::ForgetFailures() {
  failed_.clear();
  put_off_.clear();
  removed_.clear();
  retry_at_ = 0;
  retry_s_ = kBoardRetry;
}

void BoardSink::DropEncoded() {
  encoded_name_.clear();
  encoded_bytes_.clear();
}

void BoardSink::Begin(Busy busy, const std::string& name, double now) {
  busy_ = busy;
  busy_name_ = name;
  busy_since_ = now;
  moving_seen_ = false;
}

void BoardSink::Retry(double now) {
  busy_ = Busy::kNone;
  retry_at_ = now + retry_s_;
  retry_s_ = std::min(retry_s_ * 2, kBoardRetryMax);
}

void BoardSink::PutOff(double now, const std::string& why) {
  if (put_off_.insert(busy_name_).second) {
    port_.log(busy_name_ + (busy_ == Busy::kRemoving ? " is not removed from" : " does not get to") +
              " the speaker yet: " + why);
  }
  Retry(now);
}

void BoardSink::GiveUp(const std::string& name, const std::string& why) {
  busy_ = Busy::kNone;
  failed_.insert(name);
  if (name == encoded_name_) DropEncoded();
  port_.log(name + " does not get to the speaker: " + why);
}

void BoardSink::OnState(BoardState state, double now) {
  const bool came = state.available && !state_.available;
  state_ = std::move(state);
  if (came) {
    // Another device, or the same after a restart: what it refused before is tried again.
    ForgetFailures();
  }
  if (!state_.available) {
    // The encoder ends by itself; the answers of a driver that left do not come.
    if (busy_ != Busy::kEncoding) busy_ = Busy::kNone;
    return;
  }
  if (busy_ != Busy::kMoving) return;
  if (state_.transfer == busy_name_) {
    moving_seen_ = true;
  } else if (moving_seen_) {
    EndMoving(now);
  }
}

void BoardSink::EndMoving(double now) {
  const bool told = state_.last_name == busy_name_;
  if (Has(busy_name_) || (told && state_.last_code.empty())) {
    busy_ = Busy::kNone;
    retry_s_ = kBoardRetry;
    // The list of the device may follow its last piece.
    retry_at_ = now + kBoardSettle;
    port_.log(busy_name_ + " is at the speaker");
    if (encoded_name_ == busy_name_) DropEncoded();
  } else if (told && state_.last_code == "NO_SPACE") {
    GiveUp(busy_name_, "the storage of the device is full");
  } else if (told && state_.last_code == "MOVING") {
    Retry(now);
  } else {
    PutOff(now, told ? state_.last_code : "the transfer did not end");
  }
}

void BoardSink::OnEncoded(const std::string& name, std::optional<std::string> bytes, const std::string& error) {
  if (busy_ != Busy::kEncoding || name != busy_name_) return;
  busy_ = Busy::kNone;
  if (!bytes) {
    GiveUp(name, "not encoded, " + error);
    return;
  }
  encoded_name_ = name;
  encoded_bytes_ = std::move(*bytes);
}

void BoardSink::OnAnswer(const std::string& name, const std::string& code, double now) {
  if (name != busy_name_) return;
  if (busy_ == Busy::kRemoving && code.empty()) {
    if (!removed_.insert(name).second) {
      PutOff(now, "it is still there");
      return;
    }
    busy_ = Busy::kNone;
    retry_at_ = now + kBoardSettle;
  } else if (busy_ == Busy::kRemoving || busy_ == Busy::kAsking) {
    if (code.empty()) {
      Begin(Busy::kMoving, name, now);
    } else if (code == "MOVING" || code == "BUSY") {
      Retry(now);
    } else if (busy_ == Busy::kAsking && (code == "INVALID" || code == "TOO_LARGE" || code == "NO_SPACE")) {
      GiveUp(name, "the driver answers " + code);
    } else {
      PutOff(now, "the driver answers " + code);
    }
  }
}

void BoardSink::Tick(double now) {
  const double waited = now - busy_since_;
  switch (busy_) {
    case Busy::kNone:
      break;
    case Busy::kEncoding:
      if (waited > kBoardEncode) GiveUp(busy_name_, "the encoder did not end");
      break;
    case Busy::kAsking:
    case Busy::kRemoving:
      if (waited > kBoardAnswer) PutOff(now, "no answer");
      break;
    case Busy::kMoving:
      // A transfer the state never showed ended before its first state, or was never begun.
      if ((!moving_seen_ && waited > kBoardSettle && state_.transfer.empty()) || waited > kBoardTransfer) {
        EndMoving(now);
      }
      break;
  }
  if (!sync_ || !state_.available || !state_.listed || busy_ != Busy::kNone || !state_.transfer.empty() ||
      now < retry_at_) {
    return;
  }
  if (Next(now) || put_off_.empty()) return;
  put_off_.clear();
  Next(now);
}

bool BoardSink::Next(double now) {
  // Removals first: they make room.
  for (const auto& file : state_.files) {
    if (wanted_.count(file) || put_off_.count(file)) continue;
    Begin(Busy::kRemoving, file, now);
    port_.remove(file);
    return true;
  }
  for (const auto& [name, wav] : wanted_) {
    if (Has(name) || failed_.count(name) || put_off_.count(name)) continue;
    if (encoded_name_ != name) {
      Begin(Busy::kEncoding, name, now);
      port_.encode(name, wav);
    } else {
      Begin(Busy::kAsking, name, now);
      port_.put(name, encoded_bytes_);
    }
    return true;
  }
  return false;
}

}  // namespace mowbite_sound
