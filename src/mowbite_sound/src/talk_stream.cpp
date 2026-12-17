#include "mowbite_sound/talk_stream.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>

namespace mowbite_sound {

namespace {

std::string Lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return std::tolower(c); });
  return text;
}

std::string Trim(std::string_view text) {
  const size_t first = text.find_first_not_of(" \t\r");
  if (first == std::string_view::npos) return "";
  const size_t last = text.find_last_not_of(" \t\r");
  return std::string(text.substr(first, last - first + 1));
}

std::string Base64(const std::string& bytes) {
  static constexpr char kDigits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  for (size_t i = 0; i < bytes.size(); i += 3) {
    uint32_t block = static_cast<uint8_t>(bytes[i]) << 16;
    if (i + 1 < bytes.size()) block |= static_cast<uint8_t>(bytes[i + 1]) << 8;
    if (i + 2 < bytes.size()) block |= static_cast<uint8_t>(bytes[i + 2]);
    out += kDigits[(block >> 18) & 63];
    out += kDigits[(block >> 12) & 63];
    out += i + 1 < bytes.size() ? kDigits[(block >> 6) & 63] : '=';
    out += i + 2 < bytes.size() ? kDigits[block & 63] : '=';
  }
  return out;
}

// The lines of a text, without their \r.
std::vector<std::string_view> Lines(std::string_view text) {
  std::vector<std::string_view> lines;
  while (!text.empty()) {
    const size_t end = text.find('\n');
    std::string_view line = text.substr(0, end);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    lines.push_back(line);
    if (end == std::string_view::npos) break;
    text.remove_prefix(end + 1);
  }
  return lines;
}

}  // namespace

std::optional<RtspResponse> ParseRtspHead(std::string_view head) {
  const std::vector<std::string_view> lines = Lines(head);
  if (lines.empty() || lines[0].substr(0, 9) != "RTSP/1.0 ") return std::nullopt;
  RtspResponse response;
  const std::string code(lines[0].substr(9, 3));
  if (code.size() != 3 || !std::all_of(code.begin(), code.end(), ::isdigit)) return std::nullopt;
  response.status = std::atoi(code.c_str());
  for (size_t i = 1; i < lines.size(); ++i) {
    const size_t colon = lines[i].find(':');
    if (colon == std::string_view::npos) continue;
    response.headers[Lower(Trim(lines[i].substr(0, colon)))] = Trim(lines[i].substr(colon + 1));
  }
  const auto length = response.headers.find("content-length");
  if (length != response.headers.end()) {
    const long bytes = std::strtol(length->second.c_str(), nullptr, 10);
    if (bytes < 0) return std::nullopt;
    response.body_bytes = static_cast<size_t>(bytes);
  }
  return response;
}

std::string RtspRequest(const std::string& method, const std::string& url, int cseq, const std::string& user,
                        const std::string& password, const std::vector<std::string>& extra) {
  std::string text = method + " " + url + " RTSP/1.0\r\nCSeq: " + std::to_string(cseq) + "\r\n";
  if (!user.empty()) text += "Authorization: Basic " + Base64(user + ":" + password) + "\r\n";
  for (const std::string& header : extra) text += header + "\r\n";
  return text + "\r\n";
}

std::optional<OpusTrack> FindOpusTrack(std::string_view sdp, const std::string& base) {
  bool audio = false;
  std::optional<OpusTrack> found;
  std::string control;
  int payload_type = -1;
  const auto finish = [&] {
    if (audio && payload_type >= 0 && !found) {
      std::string url = base;
      if (control.rfind("rtsp://", 0) == 0) {
        url = control;
      } else if (!control.empty() && control != "*") {
        url = base + (base.empty() || base.back() == '/' ? "" : "/") + control;
      }
      found = OpusTrack{payload_type, url};
    }
  };
  for (const std::string_view line : Lines(sdp)) {
    if (line.substr(0, 2) == "m=") {
      finish();
      audio = line.substr(0, 8) == "m=audio ";
      control.clear();
      payload_type = -1;
    } else if (audio && line.substr(0, 9) == "a=rtpmap:") {
      const std::string map(line.substr(9));
      const size_t space = map.find(' ');
      if (space != std::string::npos && Lower(map.substr(space + 1, 5)) == "opus/") {
        payload_type = std::atoi(map.substr(0, space).c_str());
      }
    } else if (audio && line.substr(0, 10) == "a=control:") {
      control = Trim(line.substr(10));
    }
  }
  finish();
  return found;
}

std::string SessionId(const std::string& header) {
  return Trim(header.substr(0, header.find(';')));
}

std::optional<RtpPacket> ParseRtp(std::string_view packet, int payload_type) {
  if (packet.size() < 12) return std::nullopt;
  const auto byte = [&](size_t i) { return static_cast<uint8_t>(packet[i]); };
  if ((byte(0) >> 6) != 2 || (byte(1) & 0x7f) != payload_type) return std::nullopt;
  size_t start = 12 + 4 * (byte(0) & 0x0f);
  if (byte(0) & 0x10) {
    if (packet.size() < start + 4) return std::nullopt;
    start += 4 + 4 * ((byte(start + 2) << 8) | byte(start + 3));
  }
  size_t end = packet.size();
  if (byte(0) & 0x20) {
    const size_t padding = byte(end - 1);
    if (padding == 0 || padding > end) return std::nullopt;
    end -= padding;
  }
  if (start > end) return std::nullopt;
  return RtpPacket{static_cast<uint16_t>((byte(2) << 8) | byte(3)), packet.substr(start, end - start)};
}

Limiter::Limiter(double level, uint32_t rate, double release_s)
    : level_(level), release_(1 - std::exp(-1.0 / (release_s * rate))) {}

void Limiter::Apply(int16_t* samples, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    const double value = std::abs(static_cast<double>(samples[i]));
    if (value * gain_ > level_) gain_ = level_ / value;
    samples[i] = static_cast<int16_t>(std::lround(samples[i] * gain_));
    gain_ += (1 - gain_) * release_;
  }
}

}  // namespace mowbite_sound
