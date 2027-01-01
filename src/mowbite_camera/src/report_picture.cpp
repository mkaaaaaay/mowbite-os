#include "mowbite_camera/report_picture.h"

#include <turbojpeg.h>

#include <algorithm>
#include <memory>
#include <utility>

namespace mowbite_camera {

namespace {

constexpr int kQuality = 70;
// Of a picture, each side; larger ones are none of a camera.
constexpr int kMaxSide = 8192;

using Handle = std::unique_ptr<void, int (*)(tjhandle)>;

struct Picture {
  int width = 0;
  int height = 0;
  std::vector<uint8_t> rgb;
};

// The JPEG scaled down in the decoder by n/8 to fit into width x height; never larger than it is.
std::optional<Picture> Read(tjhandle decoder, const std::string& jpeg, int width, int height, std::string* error) {
  const auto* data = reinterpret_cast<const unsigned char*>(jpeg.data());
  int w = 0, h = 0, subsampling = 0, colors = 0;
  if (tjDecompressHeader3(decoder, data, jpeg.size(), &w, &h, &subsampling, &colors) != 0) {
    *error = tjGetErrorStr2(decoder);
    return std::nullopt;
  }
  if (w <= 0 || h <= 0 || w > kMaxSide || h > kMaxSide) {
    *error = "a picture of " + std::to_string(w) + "x" + std::to_string(h);
    return std::nullopt;
  }
  for (int eighths = 8; eighths > 0; --eighths) {
    const tjscalingfactor scale{eighths, 8};
    Picture picture{TJSCALED(w, scale), TJSCALED(h, scale), {}};
    if (picture.width > width || picture.height > height) continue;
    picture.rgb.resize(static_cast<size_t>(picture.width) * picture.height * 3);
    if (tjDecompress2(decoder, data, jpeg.size(), picture.rgb.data(), picture.width, 0, picture.height, TJPF_RGB,
                      TJFLAG_FASTDCT) == 0) {
      return picture;
    }
    *error = tjGetErrorStr2(decoder);
    return std::nullopt;
  }
  *error = "a picture of " + std::to_string(w) + "x" + std::to_string(h) + " does not fit";
  return std::nullopt;
}

}  // namespace

std::optional<std::string> SideBySide(const std::vector<std::string>& jpegs, std::string* error) {
  const Handle decoder(tjInitDecompress(), tjDestroy);
  const Handle encoder(tjInitCompress(), tjDestroy);
  if (!decoder || !encoder) {
    *error = "no JPEG library";
    return std::nullopt;
  }
  const bool alone = jpegs.size() == 1;
  const int cell_width = alone ? 2 * kCellWidth : kCellWidth;
  const int cell_height = alone ? 2 * kCellHeight : kCellHeight;
  std::vector<Picture> pictures;
  for (const std::string& jpeg : jpegs) {
    auto picture = Read(decoder.get(), jpeg, cell_width, cell_height, error);
    if (picture) pictures.push_back(std::move(*picture));
  }
  if (pictures.empty()) return std::nullopt;

  const int columns = pictures.size() == 1 ? 1 : 2;
  const int rows = (static_cast<int>(pictures.size()) + columns - 1) / columns;
  const int width = columns == 1 ? pictures[0].width : columns * cell_width;
  const int height = columns == 1 ? pictures[0].height : rows * cell_height;
  std::vector<uint8_t> sheet(static_cast<size_t>(width) * height * 3, 0);
  for (size_t i = 0; i < pictures.size(); ++i) {
    const Picture& picture = pictures[i];
    const int column = static_cast<int>(i) % columns;
    const int row = static_cast<int>(i) / columns;
    const int left = columns == 1 ? 0 : column * cell_width + (cell_width - picture.width) / 2;
    const int top = columns == 1 ? 0 : row * cell_height + (cell_height - picture.height) / 2;
    const size_t line = static_cast<size_t>(picture.width) * 3;
    for (int y = 0; y < picture.height; ++y) {
      std::copy_n(picture.rgb.data() + y * line, line,
                  sheet.data() + (static_cast<size_t>(top + y) * width + left) * 3);
    }
  }

  std::string jpeg(tjBufSize(width, height, TJSAMP_420), '\0');
  auto* out = reinterpret_cast<unsigned char*>(jpeg.data());
  unsigned long size = jpeg.size();
  if (tjCompress2(encoder.get(), sheet.data(), width, 0, height, TJPF_RGB, &out, &size, TJSAMP_420, kQuality,
                  TJFLAG_NOREALLOC | TJFLAG_FASTDCT) != 0) {
    *error = tjGetErrorStr2(encoder.get());
    return std::nullopt;
  }
  jpeg.resize(size);
  return jpeg;
}

void ReportPictures::OnAlarm(const Json& alarm) {
  const Json report = alarm.is_object() ? alarm.value("report", Json()) : Json();
  const bool photos = report.is_object() && report.value("photos", Json()) == Json(true);
  const Json seconds = photos ? report.value("seconds", Json()) : Json();
  const double every = seconds.is_number() ? std::max(0.0, seconds.get<double>()) : 0.0;
  if (every <= 0.0) {
    newest_.clear();
    first_.reset();
    next_ = 0.0;
  }
  every_ = every;
}

void ReportPictures::OnPicture(const std::string& camera_id, std::string jpeg, double now) {
  if (every_ <= 0.0) return;
  newest_[camera_id] = std::move(jpeg);
  if (!first_) first_ = now;
}

std::vector<std::string> ReportPictures::Take(const std::vector<std::string>& cameras, double now) {
  if (!first_ || now < next_) return {};
  const bool whole = std::all_of(cameras.begin(), cameras.end(),
                                 [this](const std::string& id) { return newest_.count(id) > 0; });
  if (!whole && now - *first_ < kWaitS) return {};
  std::vector<std::string> jpegs;
  for (const std::string& id : cameras) {
    const auto found = newest_.find(id);
    if (found != newest_.end()) jpegs.push_back(std::move(found->second));
  }
  newest_.clear();
  first_.reset();
  if (!jpegs.empty()) next_ = now + every_;
  return jpegs;
}

}  // namespace mowbite_camera
