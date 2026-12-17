#ifndef MOWBITE_SOUND_TALK_STREAM_H
#define MOWBITE_SOUND_TALK_STREAM_H

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// The parts of mowbite_talk without sockets: it reads the path of the talk from the stream server over RTSP with TCP
// (RFC 2326, interleaved), takes the Opus packets out of RTP (RFC 3550, RFC 7587) and limits the decoded samples.
namespace mowbite_sound {

// The head of an RTSP response; headers by name in lower case.
struct RtspResponse {
  int status = 0;
  std::map<std::string, std::string> headers;
  size_t body_bytes = 0;
};

// The head ending in an empty line, nothing before it; none when it is no RTSP/1.0 response.
std::optional<RtspResponse> ParseRtspHead(std::string_view head);

// The request text with CSeq, Authorization (Basic, when user is not empty) and the extra headers.
std::string RtspRequest(const std::string& method, const std::string& url, int cseq, const std::string& user,
                        const std::string& password, const std::vector<std::string>& extra = {});

// The audio track of an SDP with Opus: its payload type and the url to SETUP.
struct OpusTrack {
  int payload_type = -1;
  std::string url;
};
// base: Content-Base of the DESCRIBE, else the url it asked for.
std::optional<OpusTrack> FindOpusTrack(std::string_view sdp, const std::string& base);

// Session id of a Session header, without ;timeout.
std::string SessionId(const std::string& header);

// The payload of an RTP packet of this payload type; none for any other packet.
struct RtpPacket {
  uint16_t sequence = 0;
  std::string_view payload;
};
std::optional<RtpPacket> ParseRtp(std::string_view packet, int payload_type);

// A peak limiter at a fixed level: louder samples are turned down at once, the gain comes back within about release_s.
class Limiter {
 public:
  Limiter(double level, uint32_t rate, double release_s = 0.05);
  void Apply(int16_t* samples, size_t count);

 private:
  double level_;
  double release_;
  double gain_ = 1;
};

// -6 dBFS.
constexpr double kTalkLimit = 32767 * 0.5;

}  // namespace mowbite_sound

#endif  // MOWBITE_SOUND_TALK_STREAM_H
