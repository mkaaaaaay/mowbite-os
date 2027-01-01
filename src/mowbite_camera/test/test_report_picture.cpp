#include <gtest/gtest.h>
#include <turbojpeg.h>

#include <string>
#include <vector>

#include "mowbite_camera/report_picture.h"

using namespace mowbite_camera;

namespace {

struct Color {
  int r, g, b;
};

std::string Jpeg(int width, int height, Color color) {
  std::vector<unsigned char> rgb;
  for (int i = 0; i < width * height; ++i) {
    for (const int c : {color.r, color.g, color.b}) rgb.push_back(static_cast<unsigned char>(c));
  }
  tjhandle encoder = tjInitCompress();
  unsigned char* out = nullptr;
  unsigned long size = 0;
  tjCompress2(encoder, rgb.data(), width, 0, height, TJPF_RGB, &out, &size, TJSAMP_420, 90, 0);
  std::string jpeg(reinterpret_cast<char*>(out), size);
  tjFree(out);
  tjDestroy(encoder);
  return jpeg;
}

struct Sheet {
  int width = 0, height = 0;
  std::vector<unsigned char> rgb;

  explicit Sheet(const std::string& jpeg) {
    tjhandle decoder = tjInitDecompress();
    const auto* data = reinterpret_cast<const unsigned char*>(jpeg.data());
    int subsampling = 0, colors = 0;
    tjDecompressHeader3(decoder, data, jpeg.size(), &width, &height, &subsampling, &colors);
    rgb.resize(static_cast<size_t>(width) * height * 3);
    tjDecompress2(decoder, data, jpeg.size(), rgb.data(), width, 0, height, TJPF_RGB, 0);
    tjDestroy(decoder);
  }
  // The channel that is bright at x, y: r, g, b, w for all and - for none.
  char At(int x, int y) const {
    const unsigned char* p = rgb.data() + (static_cast<size_t>(y) * width + x) * 3;
    const bool r = p[0] > 128, g = p[1] > 128, b = p[2] > 128;
    return r && g && b ? 'w' : r ? 'r' : g ? 'g' : b ? 'b' : '-';
  }
};

const Color kRed{255, 0, 0}, kGreen{0, 255, 0}, kBlue{0, 0, 255}, kWhite{255, 255, 255};

Json Report(const Json& seconds, bool photos = true) {
  return {{"state", "taken"}, {"report", {{"seconds", seconds}, {"position", true}, {"photos", photos}}}};
}

using Jpegs = std::vector<std::string>;

}  // namespace

TEST(ReportPicture, FourCamerasInTwoRows) {
  std::string error;
  const auto jpeg = SideBySide({Jpeg(1280, 960, kRed), Jpeg(640, 480, kGreen), Jpeg(1600, 900, kBlue),
                                Jpeg(320, 240, kWhite)}, &error);
  ASSERT_TRUE(jpeg) << error;
  const Sheet sheet(*jpeg);
  EXPECT_EQ(sheet.width, 1280);
  EXPECT_EQ(sheet.height, 960);
  EXPECT_EQ(sheet.At(4, 4), 'r');
  EXPECT_EQ(sheet.At(635, 475), 'r');
  EXPECT_EQ(sheet.At(645, 4), 'g');
  EXPECT_EQ(sheet.At(1275, 475), 'g');
  // A wide one leaves a dark bar above, a small one a frame around it.
  EXPECT_EQ(sheet.At(320, 484), '-');
  EXPECT_EQ(sheet.At(320, 720), 'b');
  EXPECT_EQ(sheet.At(650, 490), '-');
  EXPECT_EQ(sheet.At(960, 720), 'w');
}

TEST(ReportPicture, OneAloneKeepsItsShape) {
  std::string error;
  const auto large = SideBySide({Jpeg(1920, 1080, kRed)}, &error);
  ASSERT_TRUE(large) << error;
  EXPECT_EQ(Sheet(*large).width, 1200);
  EXPECT_EQ(Sheet(*large).height, 675);
  const auto small = SideBySide({Jpeg(320, 240, kRed)}, &error);
  ASSERT_TRUE(small) << error;
  EXPECT_EQ(Sheet(*small).width, 320);
}

TEST(ReportPicture, ABrokenOneIsLeftOut) {
  std::string error;
  const std::string red = Jpeg(640, 480, kRed);
  const auto jpeg = SideBySide({"no jpeg", red, red.substr(0, 20)}, &error);
  ASSERT_TRUE(jpeg);
  EXPECT_EQ(Sheet(*jpeg).width, 640);
  EXPECT_EQ(Sheet(*jpeg).height, 480);
  EXPECT_FALSE(SideBySide({"no jpeg"}, &error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(SideBySide({}, &error));
}

TEST(ReportPictures, OneReportTakesTheNewestOfEveryCameraInTheirOrder) {
  ReportPictures pictures;
  pictures.OnPicture("front", "early", 1);
  pictures.OnAlarm(Report(300));
  EXPECT_EQ(pictures.Take({"front", "rear"}, 2), Jpegs());
  pictures.OnPicture("rear", "r1", 10);
  EXPECT_EQ(pictures.Take({"front", "rear"}, 11), Jpegs()) << "the front one may still come";
  pictures.OnPicture("front", "f1", 12);
  pictures.OnPicture("rear", "r2", 13);
  EXPECT_EQ(pictures.Take({"front", "rear"}, 13), (Jpegs{"f1", "r2"}));
  pictures.OnPicture("front", "f2", 20);
  pictures.OnPicture("rear", "r3", 20);
  EXPECT_EQ(pictures.Take({"front", "rear"}, 312), Jpegs());
  pictures.OnPicture("front", "f3", 300);
  EXPECT_EQ(pictures.Take({"front", "rear"}, 313), (Jpegs{"f3", "r3"}));
}

TEST(ReportPictures, ACameraWithoutPicturesHoldsNoReportBack) {
  ReportPictures pictures;
  pictures.OnAlarm(Report(300));
  pictures.OnPicture("rear", "r1", 10);
  EXPECT_EQ(pictures.Take({"front", "rear"}, 10 + ReportPictures::kWaitS - 0.1), Jpegs());
  EXPECT_EQ(pictures.Take({"front", "rear"}, 10 + ReportPictures::kWaitS), Jpegs{"r1"});
}

TEST(ReportPictures, NoneWithoutTheWishAndTheNextAlarmBeginsAtOnce) {
  ReportPictures pictures;
  for (const Json& alarm : {Json(), Json("x"), Json{{"report", nullptr}}, Report(300, false), Report("x"), Report(0)}) {
    pictures.OnAlarm(alarm);
    pictures.OnPicture("front", "f", 1);
    EXPECT_EQ(pictures.Take({"front"}, 100), Jpegs()) << alarm;
  }
  pictures.OnAlarm(Report(300));
  pictures.OnPicture("front", "f1", 200);
  EXPECT_EQ(pictures.Take({"front"}, 200), Jpegs{"f1"});
  pictures.OnPicture("front", "f2", 210);
  pictures.OnAlarm(Json{{"report", nullptr}});
  pictures.OnAlarm(Report(300));
  EXPECT_EQ(pictures.Take({"front"}, 220), Jpegs()) << "that one was of the alarm before";
  pictures.OnPicture("front", "f3", 230);
  EXPECT_EQ(pictures.Take({"front"}, 230), Jpegs{"f3"});
}
