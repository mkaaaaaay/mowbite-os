#include "tron_mcu/capture_dump.h"

#include <cstdint>
#include <cstdio>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "tron_mcu/mcu_codec.h"

namespace tron {

namespace {

bool ParseHex(const std::string& text, std::vector<uint8_t>& out) {
  if (text.size() % 2 != 0) return false;
  out.clear();
  for (size_t i = 0; i < text.size(); i += 2) {
    unsigned value = 0;
    for (size_t k = i; k < i + 2; ++k) {
      const char c = text[k];
      value <<= 4;
      if (c >= '0' && c <= '9') {
        value |= static_cast<unsigned>(c - '0');
      } else if (c >= 'a' && c <= 'f') {
        value |= static_cast<unsigned>(c - 'a' + 10);
      } else if (c >= 'A' && c <= 'F') {
        value |= static_cast<unsigned>(c - 'A' + 10);
      } else {
        return false;
      }
    }
    out.push_back(static_cast<uint8_t>(value));
  }
  return true;
}

std::string Number(double value) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.6g", value);
  return text;
}

std::string Time(double t) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.6f", t);
  return text;
}

std::string PacketLine(double t, const SubPacket& packet) {
  std::ostringstream line;
  line << "{\"t\":" << Time(t);
  if (packet.type != static_cast<uint8_t>(PacketType::kMcuToHost)) {
    line << ",\"type\":" << int{packet.type} << ",\"module\":" << int{packet.module} << "}";
    return line.str();
  }
  switch (static_cast<Module>(packet.module)) {
    case Module::kSpeed:
      if (auto speed = DecodeSpeed(packet.payload)) {
        line << ",\"speed\":[" << Number(speed->linear) << "," << Number(speed->angular) << "]}";
        return line.str();
      }
      break;
    case Module::kSensor:
      if (auto s = DecodeSensorInfo(packet.payload)) {
        line << ",\"sensor\":{\"bumper\":" << s->bumper << ",\"rain\":" << s->rain << ",\"lift\":" << s->lift
             << ",\"stop\":" << s->stop << ",\"bumper_left\":" << s->bumper_left << ",\"bumper_right\":"
             << s->bumper_right << "}}";
        return line.str();
      }
      break;
    case Module::kMotors:
      if (auto m = DecodeMotors(packet.payload)) {
        line << ",\"motors\":{\"cutter\":" << m->cutter.rpm << ",\"left\":" << m->left.rpm << ",\"right\":"
             << m->right.rpm << "}}";
        return line.str();
      }
      break;
    default:
      line << ",\"module\":" << int{packet.module} << "}";
      return line.str();
  }
  line << ",\"module\":" << int{packet.module} << ",\"invalid\":true}";
  return line.str();
}

// What the parser could not take as part of a frame.
uint64_t Faults(const ParserStats& s) {
  return s.checksum_errors + s.length_errors + s.escape_errors + s.overflows + s.dropped_bytes;
}

}  // namespace

bool DumpCapture(std::istream& in, std::ostream& out) {
  FrameParser parser;
  uint64_t lines = 0;
  uint64_t bad_lines = 0;
  uint64_t bytes = 0;
  // The faults up to the first frame: the capture begins anywhere in the stream.
  std::optional<uint64_t> faults_before;
  std::string text;
  std::vector<uint8_t> chunk;
  while (std::getline(in, text)) {
    if (text.empty()) continue;
    ++lines;
    std::istringstream fields(text);
    double t = 0;
    std::string hex;
    std::string rest;
    if (!(fields >> t >> hex) || (fields >> rest) || !ParseHex(hex, chunk)) {
      ++bad_lines;
      continue;
    }
    bytes += chunk.size();
    // Byte by byte, so that the faults before the first frame are told from those after it.
    for (const uint8_t byte : chunk) {
      for (const auto& frame : parser.Push(&byte, 1)) {
        if (!faults_before) faults_before = Faults(parser.Stats());
        for (const auto& packet : frame) out << PacketLine(t, packet) << "\n";
      }
    }
  }
  const ParserStats& s = parser.Stats();
  const uint64_t faults = faults_before ? Faults(s) - *faults_before : 0;
  out << "{\"summary\":{\"lines\":" << lines << ",\"bad_lines\":" << bad_lines << ",\"bytes\":" << bytes
      << ",\"frames\":" << s.frames << ",\"checksum_errors\":" << s.checksum_errors << ",\"length_errors\":"
      << s.length_errors << ",\"escape_errors\":" << s.escape_errors << ",\"overflows\":" << s.overflows
      << ",\"dropped_bytes\":" << s.dropped_bytes << ",\"faults_after_first_frame\":" << faults << "}}\n";
  out.flush();
  return bad_lines == 0 && faults == 0 && out.good();
}

}  // namespace tron
