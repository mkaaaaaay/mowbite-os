#include "tron_vision/video_out.h"

#include <stdexcept>

#include "tron_vision/camera_node.h"
#include "tron_vision/encoder_library.h"
#include "tron_vision/marked_encoder.h"

namespace tron_vision {

namespace {

// An encode that takes longer counts as a failure of the encoder.
constexpr double kSlowEncodeS = 0.5;
// Side of a macroblock in pixels.
constexpr uint32_t kMacroblock = 16;

}  // namespace

VideoOut::VideoOut(rclcpp::Node& node, int64_t default_port) {
  const int64_t width = node.declare_parameter("stream_width", int64_t{1280});
  const int64_t height = node.declare_parameter("stream_height", int64_t{720});
  if (width < 16 || width > 1920 || height < 16 || height > 1080 || width % 2 != 0 || height % 2 != 0) {
    throw std::invalid_argument("stream size " + std::to_string(width) + "x" + std::to_string(height));
  }
  Declare(node, default_port);
  width_ = static_cast<uint32_t>(width);
  height_ = static_cast<uint32_t>(height);
}

VideoOut::VideoOut(rclcpp::Node& node, int64_t default_port, uint32_t width, uint32_t height)
    : width_(width), height_(height) {
  Declare(node, default_port);
}

void VideoOut::Declare(rclcpp::Node& node, int64_t default_port) {
  video_ = node.declare_parameter("video", true);
  const int64_t fps = node.declare_parameter("stream_fps", int64_t{30});
  const int64_t kbps = node.declare_parameter("bitrate_kbps", int64_t{2500});
  const int64_t port = node.declare_parameter("rtsp_port", default_port);
  library_ = node.declare_parameter("encoder_library", DefaultEncoderLibrary());
  // 0 takes any free port.
  if (port < 0 || port > 65535) throw std::invalid_argument("rtsp_port " + std::to_string(port) + " is no port");
  fps_ = static_cast<int>(fps);
  bitrate_bps_ = static_cast<int>(kbps) * 1000;
  port_ = static_cast<uint16_t>(port);
}

VideoOut::~VideoOut() {
  Close();
}

void VideoOut::Configure(TronCameraConfig& camera, VideoFeedConfig& feed) const {
  if (!video_) return;
  camera.width = width_;
  camera.height = height_;
  camera.export_buffers = true;
  Configure(feed);
  // The ISP writes lines of exactly the stream size.
  feed.encoder.line_bytes = width_;
  feed.encoder.lines = height_;
}

void VideoOut::Configure(VideoFeedConfig& feed) const {
  if (!video_) return;
  feed.encoder.format = PixelFormat::kNv12;
  feed.encoder.width = width_;
  feed.encoder.height = height_;
  feed.encoder.line_bytes = (width_ + kMacroblock - 1) / kMacroblock * kMacroblock;
  feed.encoder.lines = (height_ + kMacroblock - 1) / kMacroblock * kMacroblock;
  feed.encoder.fps = fps_;
  feed.encoder.bitrate_bps = bitrate_bps_;
}

bool VideoOut::Open(const std::string& path, const std::string& crash_dir, std::string& error, bool plain) {
  if (!video_) return true;
  RtspConfig rtsp;
  rtsp.port = port_;
  rtsp.paths = {path};
  if (plain) rtsp.paths.push_back(path + kPlainSuffix);
  const auto encoder = [this, &crash_dir](const std::string& name) {
    return std::make_unique<MarkedEncoder>(std::make_unique<MppEncoder>(library_), crash_dir + "/encoder-" + name,
                                           kBootId);
  };
  encoder_ = encoder(path);
  server_ = std::make_unique<RtspServer>(rtsp, MonotonicSeconds);
  if (!server_->Listen(error)) return false;
  stream_ = std::make_unique<H264Stream>(*encoder_, *server_, kSlowEncodeS, MonotonicSeconds);
  if (plain) {
    plain_encoder_ = encoder(path + kPlainSuffix);
    plain_stream_ = std::make_unique<H264Stream>(*plain_encoder_, *server_, kSlowEncodeS, MonotonicSeconds, 1);
  }
  source_ = "rtsp://127.0.0.1:" + std::to_string(server_->Port()) + "/" + path;
  return true;
}

void VideoOut::Close() {
  plain_stream_.reset();
  stream_.reset();
  server_.reset();
  plain_encoder_.reset();
  encoder_.reset();
}

bool VideoOut::Describe(bool active, mowbite_msgs::msg::Camera& entry) const {
  using mowbite_msgs::msg::Camera;
  static const std::vector<std::string> kBoth = {Camera::PROTOCOL_WEBRTC, Camera::PROTOCOL_MJPEG};
  static const std::vector<std::string> kJpeg = {Camera::PROTOCOL_MJPEG};
  static const std::string kNoSource;
  const bool webrtc = active && !source_.empty();
  const std::vector<std::string>& protocols = webrtc ? kBoth : kJpeg;
  const std::string& source = webrtc ? source_ : kNoSource;
  const uint32_t width = webrtc ? width_ : jpeg_width_;
  const uint32_t height = webrtc ? height_ : jpeg_height_;
  if (entry.protocols == protocols && entry.source == source && entry.width == width && entry.height == height) {
    return false;
  }
  entry.protocols = protocols;
  entry.source = source;
  entry.width = width;
  entry.height = height;
  return true;
}

}  // namespace tron_vision
