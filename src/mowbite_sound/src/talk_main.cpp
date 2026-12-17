// mowbite_talk: reads the talk of the app from the stream server over RTSP and writes it to stdout as signed 16-bit
// mono samples at 16 kHz in the byte order of the machine, limited to -6 dBFS. A process of its own, so that the
// network input and the decoder never run in the container of the nodes; it ends with its parent.
// Usage: mowbite_talk rtsp://<host>:<port>/<path>, with the reader in MOWBITE_TALK_USER and MOWBITE_TALK_KEY. A path
// without a sender yet is asked again for kWaitS. It runs niced and first in line for the OOM killer.
// Exit 0 when the stream ends (the server closes it, or nothing comes for 2 s after it began), 1 on any problem (on
// stderr).
#include <arpa/inet.h>
#include <netinet/in.h>
#include <opus/opus.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "mowbite_sound/talk_stream.h"

namespace {

using mowbite_sound::RtspResponse;
using Clock = std::chrono::steady_clock;

constexpr int kRate = 16000;
// The longest Opus frame, 120 ms.
constexpr int kMaxFrame = kRate * 120 / 1000;
// Lost packets up to this many in a row are filled by the decoder.
constexpr int kMaxConcealed = 5;
// No byte from the server for this long ends the process.
constexpr int kSilentS = 2;
constexpr auto kKeepAlive = std::chrono::seconds(20);
// How long a path without a sender (404) is asked again, and how often.
constexpr auto kWaitS = std::chrono::seconds(2);
constexpr auto kAskAgain = std::chrono::milliseconds(100);
constexpr int kNice = 10;

[[noreturn]] void Fail(const std::string& why) {
  std::cerr << "mowbite_talk: " << why << std::endl;
  std::exit(1);
}

class Connection {
 public:
  Connection(const std::string& host, int port) : fd_(::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0)) {
    if (fd_ < 0) Fail(std::string("socket: ") + std::strerror(errno));
    timeval timeout{kSilentS, 0};
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ::setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(port));
    if (::inet_pton(AF_INET, host.c_str(), &address.sin_addr) != 1) Fail("no IPv4 address: " + host);
    if (::connect(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
      Fail("connect " + host + ":" + std::to_string(port) + ": " + std::strerror(errno));
    }
  }
  ~Connection() { ::close(fd_); }

  void Send(const std::string& text) {
    for (size_t sent = 0; sent < text.size();) {
      const ssize_t n = ::send(fd_, text.data() + sent, text.size() - sent, MSG_NOSIGNAL);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) Fail(std::string("send: ") + std::strerror(errno));
      sent += static_cast<size_t>(n);
    }
  }

  // From now on 2 s without a byte end the stream instead of failing.
  void EndOnSilence() { end_on_silence_ = true; }

  // At least bytes in the buffer; false when the stream ended.
  bool Need(size_t bytes) {
    char chunk[4096];
    while (buffer_.size() < bytes) {
      const ssize_t n = ::recv(fd_, chunk, sizeof(chunk), 0);
      if (n == 0) return false;
      if (n < 0 && errno == EINTR) continue;
      if (n < 0 && errno == EAGAIN && end_on_silence_) return false;
      if (n < 0) Fail(errno == EAGAIN ? "nothing from the server for " + std::to_string(kSilentS) + " s"
                                      : std::string("recv: ") + std::strerror(errno));
      buffer_.append(chunk, static_cast<size_t>(n));
    }
    return true;
  }

  // The next response with its body; false when the server closed the connection.
  bool Response(RtspResponse* response, std::string* body) {
    size_t end;
    while ((end = buffer_.find("\r\n\r\n")) == std::string::npos) {
      if (buffer_.size() > 65536) Fail("response head too long");
      if (!Need(buffer_.size() + 1)) return false;
    }
    const auto head = mowbite_sound::ParseRtspHead(std::string_view(buffer_).substr(0, end + 4));
    if (!head) Fail("no RTSP response");
    *response = *head;
    if (response->body_bytes > 65536) Fail("response body too long");
    if (!Need(end + 4 + response->body_bytes)) return false;
    *body = buffer_.substr(end + 4, response->body_bytes);
    buffer_.erase(0, end + 4 + response->body_bytes);
    return true;
  }

  std::string& buffer() { return buffer_; }

 private:
  int fd_;
  std::string buffer_;
  bool end_on_silence_ = false;
};

void WriteAll(const int16_t* samples, size_t count) {
  const char* bytes = reinterpret_cast<const char*>(samples);
  size_t left = count * sizeof(int16_t);
  while (left > 0) {
    const ssize_t n = ::write(STDOUT_FILENO, bytes, left);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) Fail(std::string("write: ") + std::strerror(errno));
    bytes += n;
    left -= static_cast<size_t>(n);
  }
}

}  // namespace

int main(int argc, char** argv) {
  ::prctl(PR_SET_PDEATHSIG, SIGKILL);
  if (::getppid() == 1) return 1;
  // The talk gives way to everything else of the mower.
  ::setpriority(PRIO_PROCESS, 0, kNice);
  std::ofstream("/proc/self/oom_score_adj") << 1000;
  if (argc != 2) Fail("usage: mowbite_talk rtsp://<host>:<port>/<path>");
  const std::string url = argv[1];
  const char* user_env = std::getenv("MOWBITE_TALK_USER");  // NOLINT(concurrency-mt-unsafe)
  const char* key_env = std::getenv("MOWBITE_TALK_KEY");    // NOLINT(concurrency-mt-unsafe)
  const std::string user = user_env ? user_env : "", key = key_env ? key_env : "";
  const std::string prefix = "rtsp://";
  const size_t colon = url.find(':', prefix.size()), slash = url.find('/', prefix.size());
  if (url.rfind(prefix, 0) != 0 || colon == std::string::npos || slash == std::string::npos || colon > slash) {
    Fail("not rtsp://<host>:<port>/<path>: " + url);
  }
  const std::string host = url.substr(prefix.size(), colon - prefix.size());
  const int port = std::atoi(url.substr(colon + 1, slash - colon - 1).c_str());
  // The server closes the connection after a 404, so each question asks on a new one.
  auto server_of = std::make_unique<Connection>(host, port);

  int cseq = 0;
  RtspResponse response;
  std::string body;
  const auto send = [&](const std::string& method, const std::string& target, std::vector<std::string> extra) {
    server_of->Send(mowbite_sound::RtspRequest(method, target, ++cseq, user, key, extra));
    if (!server_of->Response(&response, &body)) Fail(method + ": the server closed the connection");
  };
  const auto ask = [&](const std::string& method, const std::string& target, std::vector<std::string> extra) {
    send(method, target, extra);
    if (response.status != 200) Fail(method + ": status " + std::to_string(response.status));
  };
  // The sender of the app comes a moment after its place was taken.
  const auto waited = Clock::now() + kWaitS;
  send("DESCRIBE", url, {"Accept: application/sdp"});
  while (response.status == 404 && Clock::now() < waited) {
    std::this_thread::sleep_for(kAskAgain);
    server_of = std::make_unique<Connection>(host, port);
    send("DESCRIBE", url, {"Accept: application/sdp"});
  }
  if (response.status != 200) Fail("DESCRIBE: status " + std::to_string(response.status));
  const auto base = response.headers.find("content-base");
  const auto track = mowbite_sound::FindOpusTrack(body, base != response.headers.end() ? base->second : url);
  if (!track) Fail("no Opus track in the stream");
  ask("SETUP", track->url, {"Transport: RTP/AVP/TCP;unicast;interleaved=0-1"});
  const std::string session = mowbite_sound::SessionId(response.headers["session"]);
  if (session.empty()) Fail("SETUP without a session");
  ask("PLAY", url, {"Session: " + session});
  Connection& server = *server_of;

  int error = 0;
  const std::unique_ptr<OpusDecoder, void (*)(OpusDecoder*)> decoder(opus_decoder_create(kRate, 1, &error),
                                                                     opus_decoder_destroy);
  if (!decoder || error != OPUS_OK) Fail(std::string("opus: ") + opus_strerror(error));
  mowbite_sound::Limiter limiter(mowbite_sound::kTalkLimit, kRate);
  std::vector<int16_t> pcm(kMaxFrame);
  int last_frame = kRate / 50;
  bool started = false;
  uint16_t next = 0;
  auto keep_alive = Clock::now() + kKeepAlive;
  std::string& in = server.buffer();
  while (true) {
    if (Clock::now() >= keep_alive) {
      server.Send(mowbite_sound::RtspRequest("OPTIONS", url, ++cseq, user, key, {"Session: " + session}));
      keep_alive = Clock::now() + kKeepAlive;
    }
    if (!server.Need(1)) return 0;
    if (in[0] != '$') {
      // An answer to OPTIONS between the packets.
      if (!server.Response(&response, &body)) return 0;
      continue;
    }
    if (!server.Need(4)) return 0;
    const int channel = static_cast<uint8_t>(in[1]);
    const size_t length = (static_cast<uint8_t>(in[2]) << 8) | static_cast<uint8_t>(in[3]);
    if (!server.Need(4 + length)) return 0;
    const std::string packet = in.substr(4, length);
    in.erase(0, 4 + length);
    if (channel != 0) continue;
    const auto rtp = mowbite_sound::ParseRtp(packet, track->payload_type);
    if (!rtp) continue;
    if (started) {
      const uint16_t missing = static_cast<uint16_t>(rtp->sequence - next);
      // An old or repeated packet comes too late to be heard.
      if (missing >= 0x8000) continue;
      for (int i = 0; i < std::min<int>(missing, kMaxConcealed); ++i) {
        const int samples = opus_decode(decoder.get(), nullptr, 0, pcm.data(), last_frame, 0);
        if (samples > 0) {
          limiter.Apply(pcm.data(), static_cast<size_t>(samples));
          WriteAll(pcm.data(), static_cast<size_t>(samples));
        }
      }
    }
    if (!started) server.EndOnSilence();
    started = true;
    next = static_cast<uint16_t>(rtp->sequence + 1);
    const int samples = opus_decode(decoder.get(), reinterpret_cast<const unsigned char*>(rtp->payload.data()),
                                    static_cast<opus_int32>(rtp->payload.size()), pcm.data(), kMaxFrame, 0);
    if (samples < 0) continue;
    last_frame = samples;
    limiter.Apply(pcm.data(), static_cast<size_t>(samples));
    WriteAll(pcm.data(), static_cast<size_t>(samples));
  }
}
