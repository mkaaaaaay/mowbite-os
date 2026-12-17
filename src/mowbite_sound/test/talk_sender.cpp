// mowbite_talk_sender rtsp://127.0.0.1:<port>/<path>[?t=<token>]: sends a sine of 440 Hz as Opus over RTSP with TCP,
// as the app sends its talk, until SIGTERM or SIGINT (exit 0). Writes "sending" to stdout once the server took it;
// exit 1 when it did not. Only for the tests, never in the image.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <opus/opus.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "mowbite_sound/talk_stream.h"

namespace {

std::atomic<bool> stop{false};

[[noreturn]] void Fail(const std::string& why) {
  std::cerr << "mowbite_talk_sender: " << why << std::endl;
  std::exit(1);
}

std::optional<mowbite_sound::RtspResponse> Answer(int fd) {
  std::string in;
  char c;
  while (in.size() < 4 || in.compare(in.size() - 4, 4, "\r\n\r\n") != 0) {
    if (::recv(fd, &c, 1, 0) != 1) return std::nullopt;
    in += c;
  }
  auto head = mowbite_sound::ParseRtspHead(in);
  for (size_t i = 0; head && i < head->body_bytes; ++i) ::recv(fd, &c, 1, 0);
  return head;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) Fail("usage: mowbite_talk_sender rtsp://127.0.0.1:<port>/<path>[?t=<token>]");
  const std::string url = argv[1];
  const std::string prefix = "rtsp://";
  const size_t colon = url.find(':', prefix.size()), slash = url.find('/', prefix.size());
  if (url.rfind(prefix, 0) != 0 || colon == std::string::npos || slash == std::string::npos || colon > slash) {
    Fail("not rtsp://<host>:<port>/<path>: " + url);
  }
  const size_t question = url.find('?');
  const std::string base = url.substr(0, question), query = question == std::string::npos ? "" : url.substr(question);

  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<uint16_t>(std::atoi(url.substr(colon + 1, slash - colon - 1).c_str())));
  if (::inet_pton(AF_INET, url.substr(prefix.size(), colon - prefix.size()).c_str(), &address.sin_addr) != 1 ||
      ::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    Fail("cannot connect to " + url);
  }
  int cseq = 0;
  const auto ask = [&](const std::string& method, const std::string& target, std::vector<std::string> extra,
                       const std::string& body = "") {
    const std::string text = mowbite_sound::RtspRequest(method, target, ++cseq, "", "", extra) + body;
    ::send(fd, text.data(), text.size(), MSG_NOSIGNAL);
    auto answer = Answer(fd);
    if (!answer || answer->status != 200) {
      Fail(method + ": " + (answer ? "status " + std::to_string(answer->status) : "no answer"));
    }
    return *answer;
  };
  const std::string sdp = "v=0\r\no=- 0 0 IN IP4 127.0.0.1\r\ns=talk\r\nc=IN IP4 127.0.0.1\r\nt=0 0\r\n"
                          "m=audio 0 RTP/AVP 111\r\na=rtpmap:111 opus/48000/2\r\na=control:trackID=0\r\n";
  ask("ANNOUNCE", url, {"Content-Type: application/sdp", "Content-Length: " + std::to_string(sdp.size())}, sdp);
  auto setup = ask("SETUP", base + "/trackID=0" + query, {"Transport: RTP/AVP/TCP;unicast;interleaved=0-1;mode=record"});
  ask("RECORD", url, {"Session: " + mowbite_sound::SessionId(setup.headers["session"])});
  std::cout << "sending" << std::endl;

  ::signal(SIGTERM, [](int) { stop = true; });
  ::signal(SIGINT, [](int) { stop = true; });
  int error = 0;
  OpusEncoder* encoder = opus_encoder_create(48000, 1, OPUS_APPLICATION_VOIP, &error);
  if (!encoder) Fail("no Opus encoder");
  std::vector<int16_t> frame(960);
  unsigned char data[1500];
  uint16_t sequence = 1;
  uint32_t timestamp = 0;
  auto next = std::chrono::steady_clock::now();
  while (!stop) {
    for (size_t i = 0; i < frame.size(); ++i) {
      frame[i] = static_cast<int16_t>(20000 * std::sin(2 * M_PI * 440 * (timestamp + i) / 48000.0));
    }
    const int bytes = opus_encode(encoder, frame.data(), 960, data, sizeof(data));
    std::string packet = {static_cast<char>(0x80), static_cast<char>(111), static_cast<char>(sequence >> 8),
                          static_cast<char>(sequence & 0xff), static_cast<char>(timestamp >> 24),
                          static_cast<char>(timestamp >> 16), static_cast<char>(timestamp >> 8),
                          static_cast<char>(timestamp), 0, 0, 0, 1};
    packet.append(reinterpret_cast<char*>(data), static_cast<size_t>(bytes));
    const std::string out =
        std::string{'$', 0, static_cast<char>(packet.size() >> 8), static_cast<char>(packet.size() & 0xff)} + packet;
    if (::send(fd, out.data(), out.size(), MSG_NOSIGNAL) < 0) break;
    sequence++;
    timestamp += 960;
    next += std::chrono::milliseconds(20);
    std::this_thread::sleep_until(next);
  }
  opus_encoder_destroy(encoder);
  ::close(fd);
  return 0;
}
