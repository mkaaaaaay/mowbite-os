#include <gtest/gtest.h>
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_sound/convert.h"
#include "mowbite_sound/wav.h"
#include "temp_dir.h"

using namespace mowbite_sound;
namespace fs = std::filesystem;

namespace {

void WriteAll(const std::string& path, const std::string& bytes) {
  std::ofstream(path, std::ios::binary) << bytes;
}

int Peak(const Wav& wav) {
  int peak = 0;
  for (const int16_t sample : wav.samples) peak = std::max(peak, std::abs(static_cast<int>(sample)));
  return peak;
}

}  // namespace

TEST(Wav, RoundTripsAndRefusesOtherFormats) {
  const Wav wav{24000, {0, 1000, -1000, 32767, -32768}};
  std::string error;
  const auto back = DecodeWav(EncodeWav(wav), &error);
  ASSERT_TRUE(back) << error;
  EXPECT_EQ(back->rate, 24000u);
  EXPECT_EQ(back->samples, wav.samples);

  std::string stereo = EncodeWav(wav);
  stereo[22] = 2;
  EXPECT_FALSE(DecodeWav(stereo, &error));
  EXPECT_FALSE(DecodeWav(EncodeWav({4000, {0}}), &error));
  EXPECT_FALSE(DecodeWav("RIFF....WAVE", &error));
  std::string cut = EncodeWav(wav);
  cut.resize(cut.size() - 2);
  EXPECT_FALSE(DecodeWav(cut, &error));
}

TEST(DecodeMp3, MonoAtItsRateAfterTheTag) {
  std::string error;
  const auto wav = DecodeMp3(ReadAll(TEST_DATA "/tone.mp3"), &error);
  ASSERT_TRUE(wav) << error;
  EXPECT_EQ(wav->rate, 24000u);
  EXPECT_NEAR(wav->Seconds(), 1.0, 0.15);
  EXPECT_GT(Peak(*wav), 1000);
}

TEST(DecodeMp3, MixesTwoChannelsToOne) {
  std::string error;
  const auto wav = DecodeMp3(ReadAll(TEST_DATA "/stereo.mp3"), &error);
  ASSERT_TRUE(wav) << error;
  EXPECT_EQ(wav->rate, 44100u);
  EXPECT_NEAR(wav->Seconds(), 0.5, 0.1);
  // One channel carries the tone, the other is silent: the mix has half its height.
  const auto mono = DecodeMp3(ReadAll(TEST_DATA "/tone.mp3"), &error);
  ASSERT_TRUE(mono);
  EXPECT_LT(Peak(*wav), Peak(*mono) * 3 / 4);
  EXPECT_GT(Peak(*wav), Peak(*mono) / 4);
}

TEST(DecodeMp3, RefusesWhatIsNoMp3) {
  std::string error;
  EXPECT_FALSE(DecodeMp3(std::string(5000, 'x'), &error));
  EXPECT_FALSE(DecodeMp3("", &error));
  EXPECT_FALSE(DecodeMp3(EncodeWav({24000, std::vector<int16_t>(24000, 0)}), &error));
}

TEST(Converter, WritesAWavOfTheMp3) {
  TempDir dir;
  std::string error;
  ASSERT_TRUE(RunProgram({CONVERTER, TEST_DATA "/tone.mp3", dir.path + "/tone.wav"}, 30, &error)) << error;
  const auto wav = DecodeWav(ReadAll(dir.path + "/tone.wav"), &error);
  ASSERT_TRUE(wav) << error;
  EXPECT_EQ(wav->rate, 24000u);
  EXPECT_NEAR(wav->Seconds(), 1.0, 0.15);
}

TEST(Converter, TellsWhyAFileFails) {
  TempDir dir;
  WriteAll(dir.path + "/broken.mp3", std::string(3000, 'x'));
  std::string error;
  int code = 0;
  EXPECT_FALSE(RunProgram({CONVERTER, dir.path + "/broken.mp3", dir.path + "/out.wav"}, 30, &error, &code));
  EXPECT_NE(error.find("exited with 2: no MP3 frames"), std::string::npos) << error;
  EXPECT_EQ(code, kExitNotMp3);

  WriteAll(dir.path + "/large.mp3", std::string((2 << 20) + 1, '\0'));
  EXPECT_FALSE(RunProgram({CONVERTER, dir.path + "/large.mp3", dir.path + "/out.wav"}, 30, &error, &code));
  EXPECT_NE(error.find("larger than 2 MB"), std::string::npos) << error;
  EXPECT_EQ(code, 1);

  // The frames of a 1-s tone 32 times after its tag: longer than 30 s.
  const std::string tone = ReadAll(TEST_DATA "/tone.mp3");
  size_t tag = 0;
  for (int i = 6; i < 10; ++i) tag = (tag << 7) | (static_cast<uint8_t>(tone[i]) & 0x7f);
  tag += 10;
  std::string long_one = tone.substr(0, tag);
  for (int i = 0; i < 32; ++i) long_one += tone.substr(tag);
  WriteAll(dir.path + "/long.mp3", long_one);
  EXPECT_FALSE(RunProgram({CONVERTER, dir.path + "/long.mp3", dir.path + "/out.wav"}, 30, &error, &code));
  EXPECT_NE(error.find("longer than 30 s"), std::string::npos) << error;
  EXPECT_EQ(code, kExitTooLong);

  EXPECT_FALSE(RunProgram({CONVERTER, dir.path + "/missing.mp3", dir.path + "/out.wav"}, 30, &error));
  EXPECT_NE(error.find("cannot open"), std::string::npos) << error;
}

TEST(RunProgram, KillsWhatTakesTooLongAndNamesAMissingProgram) {
  std::string error;
  EXPECT_FALSE(RunProgram({"/bin/sleep", "5"}, 0.3, &error));
  EXPECT_NE(error.find("took longer than"), std::string::npos) << error;
  EXPECT_FALSE(RunProgram({"/nonexistent/convert"}, 1, &error));
  EXPECT_NE(error.find("cannot start"), std::string::npos) << error;
  int code = -2;
  EXPECT_TRUE(RunProgram({"/bin/true"}, 5, &error, &code)) << error;
  EXPECT_EQ(code, 0);
  EXPECT_FALSE(RunProgram({"/bin/sleep", "5"}, 0.3, &error, &code));
  EXPECT_EQ(code, -1);
}

// Its end at its start, or it clicks each time it starts again.
TEST(Wav, TheSirenIsLoudAndGoesOnWithoutAClick) {
  const auto siren = OsSound("SIREN");
  ASSERT_TRUE(siren);
  EXPECT_NEAR(siren->Seconds(), 1.2, 0.001);
  int peak = 0;
  for (const int16_t sample : siren->samples) peak = std::max(peak, std::abs(static_cast<int>(sample)));
  EXPECT_GT(peak, 29000);
  // The sample before the first of the next time is as far below zero as the one after it is above.
  EXPECT_EQ(siren->samples.front(), 0);
  EXPECT_NEAR(siren->samples.back(), -siren->samples[1], 50);
}

TEST(Wav, EveryToneOfTheSirenIsLoudAnotherOneAndGoesOnWithoutAClick) {
  std::set<std::vector<int16_t>> tones;
  for (const auto& name : mowbite_api::SirenTones()) {
    const Wav tone = SirenTone(name);
    EXPECT_GE(tone.Seconds(), kMinSeconds) << name;
    int peak = 0;
    for (const int16_t sample : tone.samples) peak = std::max(peak, std::abs(static_cast<int>(sample)));
    EXPECT_GT(peak, 29000) << name;
    EXPECT_EQ(tone.samples.front(), 0) << name;
    // The step back to its start is no larger than the largest one within it.
    int step = 0;
    for (size_t i = 1; i < tone.samples.size(); ++i) {
      step = std::max(step, std::abs(tone.samples[i] - tone.samples[i - 1]));
    }
    EXPECT_LE(std::abs(static_cast<int>(tone.samples.back())), step) << name;
    tones.insert(tone.samples);
  }
  EXPECT_EQ(tones.size(), mowbite_api::SirenTones().size());
  EXPECT_EQ(SirenTone("").samples, SirenTone(mowbite_api::SirenTones().front()).samples);
}

TEST(Wav, TheStartOfTheOsIsHeardAndSoundsLikeNoOther) {
  const auto start = OsSound("SCHEDULE_START");
  ASSERT_TRUE(start);
  EXPECT_NEAR(start->Seconds(), 1.1, 0.001);
  int peak = 0;
  for (const int16_t sample : start->samples) peak = std::max(peak, std::abs(static_cast<int>(sample)));
  EXPECT_GT(peak, 20000);
  // No click at either end.
  EXPECT_LT(std::abs(static_cast<int>(start->samples.front())), 200);
  EXPECT_LT(std::abs(static_cast<int>(start->samples.back())), 200);
  EXPECT_NE(start->samples, OsSound("BACKWARDS_START")->samples);
}

TEST(Wav, TheSoundOfTheOsIsShortAndSoft) {
  EXPECT_FALSE(OsSound("MOWING_START"));
  const auto tone = OsSound("BACKWARDS_START");
  ASSERT_TRUE(tone);
  std::string error;
  const auto read = DecodeWav(EncodeWav(*tone), &error);
  ASSERT_TRUE(read) << error;
  EXPECT_GE(read->Seconds(), kMinSeconds);
  EXPECT_LT(read->Seconds(), 0.5);
  // Softer than the alarm, faded in and out: no click at either end.
  const auto loudest = [](const Wav& wav) {
    int peak = 0;
    for (const int16_t s : wav.samples) peak = std::max(peak, std::abs(static_cast<int>(s)));
    return peak;
  };
  EXPECT_LT(loudest(*read), loudest(AlarmTone()));
  EXPECT_GT(loudest(*read), 0);
  EXPECT_LE(std::abs(read->samples.front()), 100);
  EXPECT_LE(std::abs(read->samples.back()), 100);
  // Two tones with a pause between them.
  size_t pauses = 0;
  for (size_t i = 1; i < read->samples.size(); ++i) {
    pauses += read->samples[i] == 0 && read->samples[i - 1] != 0 && i + 400 < read->samples.size() &&
              std::all_of(read->samples.begin() + i, read->samples.begin() + i + 400, [](int16_t s) { return s == 0; });
  }
  EXPECT_EQ(pauses, 1u);
}

TEST(Wav, TheAlarmToneIsAWavTheOsPlays) {
  const Wav tone = AlarmTone();
  std::string error;
  const auto read = DecodeWav(EncodeWav(tone), &error);
  ASSERT_TRUE(read) << error;
  EXPECT_NEAR(read->Seconds(), 0.75, 1e-6);
  EXPECT_GE(read->Seconds(), kMinSeconds);
}
