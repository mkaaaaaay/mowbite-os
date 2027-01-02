#include "mowbite_sound/wav.h"

#include <algorithm>
#include <cmath>

namespace mowbite_sound {

namespace {

constexpr uint16_t kPcm = 1;
constexpr uint16_t kBits = 16;

void Put16(std::string* out, uint16_t value) {
  out->push_back(static_cast<char>(value & 0xff));
  out->push_back(static_cast<char>(value >> 8));
}

void Put32(std::string* out, uint32_t value) {
  for (int i = 0; i < 4; ++i) out->push_back(static_cast<char>((value >> (8 * i)) & 0xff));
}

uint32_t Get(const std::string& bytes, size_t at, int size) {
  uint32_t value = 0;
  for (int i = size - 1; i >= 0; --i) value = (value << 8) | static_cast<uint8_t>(bytes[at + i]);
  return value;
}

}  // namespace

Wav AlarmTone() {
  constexpr uint32_t kRate = 16000;
  constexpr double kPitch = 2000.0, kBeep = 0.15, kPause = 0.1;
  Wav wav;
  wav.rate = kRate;
  for (int beep = 0; beep < 3; ++beep) {
    for (uint32_t i = 0; i < static_cast<uint32_t>(kBeep * kRate); ++i) {
      wav.samples.push_back(static_cast<int16_t>(20000.0 * std::sin(2.0 * M_PI * kPitch * i / kRate)));
    }
    wav.samples.insert(wav.samples.end(), static_cast<size_t>(kPause * kRate), 0);
  }
  return wav;
}

namespace {

// Two soft tones rising a fifth, each faded in and out, 0.35 s in all: short and gentle, still heard near the mower.
Wav BackwardsTone() {
  constexpr uint32_t kRate = 16000;
  constexpr double kTone = 0.15, kGap = 0.05, kFade = 0.03, kLevel = 12000.0;
  const double pitches[] = {660.0, 990.0};
  const auto length = static_cast<uint32_t>(kTone * kRate);
  const auto fade = static_cast<uint32_t>(kFade * kRate);
  Wav wav;
  wav.rate = kRate;
  for (const double pitch : pitches) {
    if (!wav.samples.empty()) wav.samples.insert(wav.samples.end(), static_cast<size_t>(kGap * kRate), 0);
    for (uint32_t i = 0; i < length; ++i) {
      const uint32_t edge = std::min(i, length - 1 - i);
      const double envelope = edge >= fade ? 1.0 : 0.5 - 0.5 * std::cos(M_PI * edge / fade);
      wav.samples.push_back(static_cast<int16_t>(kLevel * envelope * std::sin(2.0 * M_PI * pitch * i / kRate)));
    }
  }
  return wav;
}

// Three even beeps of 1.1 s in all, louder than the one before a path backwards: the mower drives off by itself.
Wav StartTone() {
  constexpr uint32_t kRate = 16000;
  constexpr double kPitch = 1200.0, kBeep = 0.25, kPause = 0.175, kFade = 0.01, kLevel = 24000.0;
  const auto length = static_cast<uint32_t>(kBeep * kRate);
  Wav wav;
  wav.rate = kRate;
  for (int beep = 0; beep < 3; ++beep) {
    if (beep > 0) wav.samples.insert(wav.samples.end(), static_cast<size_t>(kPause * kRate), 0);
    for (uint32_t i = 0; i < length; ++i) {
      const double envelope = std::min(1.0, std::min(i, length - 1 - i) / (kFade * kRate));
      wav.samples.push_back(static_cast<int16_t>(kLevel * envelope * std::sin(2.0 * M_PI * kPitch * i / kRate)));
    }
  }
  return wav;
}

constexpr uint32_t kSirenRate = 16000;
constexpr double kSirenLevel = 30000.0;

// seconds of a tone whose pitch and share of kSirenLevel follow the time (s), its phase going on over every change. A
// share over 1 is cut off at it, which sounds rough and loud.
template <typename Pitch, typename Level>
Wav Tone(double seconds, Pitch pitch, Level level) {
  const auto length = static_cast<uint32_t>(seconds * kSirenRate);
  Wav wav;
  wav.rate = kSirenRate;
  double phase = 0;
  for (uint32_t i = 0; i < length; ++i) {
    const double t = static_cast<double>(i) / kSirenRate;
    wav.samples.push_back(static_cast<int16_t>(kSirenLevel * std::clamp(level(t) * std::sin(phase), -1.0, 1.0)));
    phase += 2.0 * M_PI * pitch(t) / kSirenRate;
  }
  return wav;
}

// 1 from begin to end, faded over 5 ms at both.
double Between(double t, double begin, double end) {
  return std::clamp(std::min(t - begin, end - t) / 0.005, 0.0, 1.0);
}

}  // namespace

Wav SirenTone(const std::string& tone) {
  if (tone == "two_tone") {
    return Tone(1.0, [](double t) { return t < 0.5 ? 2400.0 : 1800.0; }, [](double) { return 1.0; });
  }
  if (tone == "beeps") {
    return Tone(0.5, [](double) { return 2800.0; }, [](double t) {
      return Between(t, 0.0, 0.1) + Between(t, 0.15, 0.25);
    });
  }
  if (tone == "horn") {
    return Tone(1.2, [](double) { return 500.0; }, [](double t) { return 4.0 * Between(t, 0.0, 0.8); });
  }
  // Up and down between two pitches, its end at its start: played again and again one sound.
  constexpr double kSeconds = 1.2, kLow = 1200.0, kHigh = 2800.0;
  return Tone(kSeconds, [](double t) {
    return kLow + (kHigh - kLow) * (0.5 - 0.5 * std::cos(2.0 * M_PI * t / kSeconds));
  }, [](double) { return 1.0; });
}

std::optional<Wav> OsSound(const std::string& situation, const std::string& siren_tone) {
  if (situation == "SCHEDULE_START") return StartTone();
  if (situation == "BACKWARDS_START") return BackwardsTone();
  if (situation == "SIREN") return SirenTone(siren_tone);
  return std::nullopt;
}

std::string RateRange() {
  return std::to_string(kMinRate) + " to " + std::to_string(kMaxRate) + " Hz";
}

std::string EncodeWav(const Wav& wav) {
  const uint32_t data_bytes = static_cast<uint32_t>(wav.samples.size() * 2);
  std::string out = "RIFF";
  Put32(&out, 36 + data_bytes);
  out += "WAVEfmt ";
  Put32(&out, 16);
  Put16(&out, kPcm);
  Put16(&out, 1);
  Put32(&out, wav.rate);
  Put32(&out, wav.rate * 2);
  Put16(&out, 2);
  Put16(&out, kBits);
  out += "data";
  Put32(&out, data_bytes);
  for (const int16_t sample : wav.samples) Put16(&out, static_cast<uint16_t>(sample));
  return out;
}

std::optional<Wav> DecodeWav(const std::string& bytes, std::string* error) {
  if (bytes.size() < 12 || bytes.compare(0, 4, "RIFF") != 0 || bytes.compare(8, 4, "WAVE") != 0) {
    *error = "not a WAVE file";
    return std::nullopt;
  }
  bool format = false;
  size_t at = 12;
  Wav wav;
  while (at + 8 <= bytes.size()) {
    const std::string id = bytes.substr(at, 4);
    const uint32_t size = Get(bytes, at + 4, 4);
    const size_t body = at + 8;
    if (size > bytes.size() - body) {
      *error = "chunk " + id + " runs past the end";
      return std::nullopt;
    }
    if (id == "fmt ") {
      if (size < 16 || Get(bytes, body, 2) != kPcm || Get(bytes, body + 2, 2) != 1 ||
          Get(bytes, body + 14, 2) != kBits) {
        *error = "not 16-bit PCM with one channel";
        return std::nullopt;
      }
      wav.rate = Get(bytes, body + 4, 4);
      if (wav.rate < kMinRate || wav.rate > kMaxRate) {
        *error = "rate " + std::to_string(wav.rate) + " Hz is outside of " + RateRange();
        return std::nullopt;
      }
      format = true;
    } else if (id == "data") {
      if (!format) {
        *error = "data before fmt";
        return std::nullopt;
      }
      wav.samples.resize(size / 2);
      for (size_t i = 0; i < wav.samples.size(); ++i) {
        wav.samples[i] = static_cast<int16_t>(Get(bytes, body + 2 * i, 2));
      }
      return wav;
    }
    // Chunks are padded to an even size.
    at = body + size + (size & 1);
  }
  *error = "no data chunk";
  return std::nullopt;
}

}  // namespace mowbite_sound
