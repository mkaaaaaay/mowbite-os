#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <opus/opus.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <optional>
#include <thread>

#include "mowbite_sound/talk_stream.h"
#include "temp_dir.h"

namespace mowbite_sound {
namespace {

using namespace std::string_literals;

TEST(TalkRtsp, ReadsTheHeadOfAResponse) {
  const auto response = ParseRtspHead(
      "RTSP/1.0 200 OK\r\nCSeq: 2\r\nContent-Base: rtsp://127.0.0.1:8554/talk/\r\nContent-Length: 12\r\n"
      "Session:  ab12;timeout=60\r\n\r\n");
  ASSERT_TRUE(response);
  EXPECT_EQ(response->status, 200);
  EXPECT_EQ(response->headers.at("content-base"), "rtsp://127.0.0.1:8554/talk/");
  EXPECT_EQ(response->body_bytes, 12u);
  EXPECT_EQ(SessionId(response->headers.at("session")), "ab12");
  EXPECT_FALSE(ParseRtspHead("HTTP/1.1 200 OK\r\n\r\n"));
  EXPECT_FALSE(ParseRtspHead("RTSP/1.0 2x0 OK\r\n\r\n"));
  EXPECT_FALSE(ParseRtspHead("RTSP/1.0 200 OK\r\nContent-Length: -1\r\n\r\n"));
  EXPECT_EQ(ParseRtspHead("RTSP/1.0 404 Not Found\r\n\r\n")->status, 404);
}

TEST(TalkRtsp, ARequestCarriesItsNumberAndBasicAuthorization) {
  EXPECT_EQ(RtspRequest("DESCRIBE", "rtsp://h/talk", 3, "talkread", "k", {"Accept: application/sdp"}),
            "DESCRIBE rtsp://h/talk RTSP/1.0\r\nCSeq: 3\r\nAuthorization: Basic dGFsa3JlYWQ6aw==\r\n"
            "Accept: application/sdp\r\n\r\n");
  EXPECT_EQ(RtspRequest("PLAY", "rtsp://h/talk", 4, "", ""), "PLAY rtsp://h/talk RTSP/1.0\r\nCSeq: 4\r\n\r\n");
}

TEST(TalkRtsp, FindsTheOpusTrackAndItsUrl) {
  const std::string sdp =
      "v=0\r\no=- 0 0 IN IP4 127.0.0.1\r\ns=x\r\na=control:*\r\n"
      "m=video 0 RTP/AVP 96\r\na=rtpmap:96 H264/90000\r\na=control:trackID=0\r\n"
      "m=audio 0 RTP/AVP 111\r\na=rtpmap:111 opus/48000/2\r\na=control:trackID=1\r\n";
  const auto track = FindOpusTrack(sdp, "rtsp://127.0.0.1:8554/talk/");
  ASSERT_TRUE(track);
  EXPECT_EQ(track->payload_type, 111);
  EXPECT_EQ(track->url, "rtsp://127.0.0.1:8554/talk/trackID=1");
  EXPECT_EQ(FindOpusTrack(sdp, "rtsp://127.0.0.1:8554/talk")->url, "rtsp://127.0.0.1:8554/talk/trackID=1");
  EXPECT_EQ(FindOpusTrack("m=audio 0 RTP/AVP 97\na=rtpmap:97 OPUS/48000/2\na=control:rtsp://x/y\n", "b")->url,
            "rtsp://x/y");
  EXPECT_EQ(FindOpusTrack("m=audio 0 RTP/AVP 97\na=rtpmap:97 opus/48000/2\n", "rtsp://b/t")->url, "rtsp://b/t");
  EXPECT_FALSE(FindOpusTrack("m=audio 0 RTP/AVP 0\na=rtpmap:0 PCMU/8000\n", "b"));
  EXPECT_FALSE(FindOpusTrack("m=video 0 RTP/AVP 97\na=rtpmap:97 opus/48000/2\n", "b"));
}

std::string Rtp(uint8_t first, uint8_t type, uint16_t sequence, const std::string& rest) {
  std::string packet = {static_cast<char>(first), static_cast<char>(type), static_cast<char>(sequence >> 8),
                        static_cast<char>(sequence & 0xff)};
  packet += std::string(8, '\0') + rest;
  return packet;
}

TEST(TalkRtsp, TakesThePayloadOutOfRtp) {
  const std::string plain = Rtp(0x80, 111, 513, "opus");
  auto rtp = ParseRtp(plain, 111);
  ASSERT_TRUE(rtp);
  EXPECT_EQ(rtp->sequence, 513);
  EXPECT_EQ(rtp->payload, "opus");
  // The marker bit, one CSRC, an extension of one word and two bytes of padding.
  const std::string full = Rtp(0x80 | 0x20 | 0x10 | 1, 0x80 | 111, 1, "cccc\xbe\xde\x00\x01" "eeeeop\x00\x02"s);
  rtp = ParseRtp(full, 111);
  ASSERT_TRUE(rtp);
  EXPECT_EQ(rtp->payload, "op");
  EXPECT_FALSE(ParseRtp(Rtp(0x80, 96, 1, "x"), 111));
  EXPECT_FALSE(ParseRtp(Rtp(0x40, 111, 1, "x"), 111));
  EXPECT_FALSE(ParseRtp(std::string(11, '\x80'), 111));
  EXPECT_FALSE(ParseRtp(Rtp(0x80 | 0x20, 111, 1, std::string("x\x09", 2)), 111));
  EXPECT_FALSE(ParseRtp(Rtp(0x80 | 0x10, 111, 1, "\x00\x00"s), 111));
}

TEST(TalkLimiter, NothingGoesAboveTheLevelAndQuietPartsStay) {
  Limiter limiter(kTalkLimit, 16000);
  std::vector<int16_t> loud = {32767, -32768, 30000, 20000};
  limiter.Apply(loud.data(), loud.size());
  for (const int16_t sample : loud) EXPECT_LE(std::abs(sample), std::lround(kTalkLimit)) << sample;
  // Six release times later the gain is back near 1: a quiet sample keeps its value.
  std::vector<int16_t> quiet(4800, 0);
  quiet.push_back(1000);
  limiter.Apply(quiet.data(), quiet.size());
  EXPECT_NEAR(quiet.back(), 1000, 5);
  std::vector<int16_t> untouched = {100, -16000, 16383};
  Limiter fresh(kTalkLimit, 16000);
  fresh.Apply(untouched.data(), untouched.size());
  EXPECT_EQ(untouched, (std::vector<int16_t>{100, -16000, 16383}));
}

// --- Against the stream server, which runs only with MOWBITE_MEDIAMTX.

constexpr int kPort = 18554;

int Connect() {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(kPort);
  ::inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
  if (::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

// The head and body of the next response on fd.
std::optional<RtspResponse> Answer(int fd) {
  std::string in;
  char c;
  while (in.size() < 4 || in.compare(in.size() - 4, 4, "\r\n\r\n") != 0) {
    if (::recv(fd, &c, 1, 0) != 1) return std::nullopt;
    in += c;
  }
  auto head = ParseRtspHead(in);
  for (size_t i = 0; head && i < head->body_bytes; ++i) ::recv(fd, &c, 1, 0);
  return head;
}

// Publishes a sine of 440 Hz as Opus over RTSP with TCP until Stop.
class Publisher {
 public:
  bool Start() {
    fd_ = Connect();
    if (fd_ < 0) return false;
    const std::string url = "rtsp://127.0.0.1:" + std::to_string(kPort) + "/talk";
    const std::string sdp = "v=0\r\no=- 0 0 IN IP4 127.0.0.1\r\ns=talk\r\nc=IN IP4 127.0.0.1\r\nt=0 0\r\n"
                            "m=audio 0 RTP/AVP 111\r\na=rtpmap:111 opus/48000/2\r\na=control:trackID=0\r\n";
    const auto ask = [&](const std::string& request) {
      const std::string text = request;
      ::send(fd_, text.data(), text.size(), MSG_NOSIGNAL);
      return Answer(fd_);
    };
    auto answer = ask(RtspRequest("ANNOUNCE", url, 1, "", "",
                                  {"Content-Type: application/sdp", "Content-Length: " + std::to_string(sdp.size())}) +
                      sdp);
    if (!answer || answer->status != 200) return false;
    answer = ask(RtspRequest("SETUP", url + "/trackID=0", 2, "", "",
                             {"Transport: RTP/AVP/TCP;unicast;interleaved=0-1;mode=record"}));
    if (!answer || answer->status != 200) return false;
    const std::string session = SessionId(answer->headers["session"]);
    answer = ask(RtspRequest("RECORD", url, 3, "", "", {"Session: " + session}));
    if (!answer || answer->status != 200) return false;
    thread_ = std::thread([this] { Send(); });
    return true;
  }

  void Stop() {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }
  ~Publisher() { Stop(); }

 private:
  void Send() {
    int error = 0;
    OpusEncoder* encoder = opus_encoder_create(48000, 1, OPUS_APPLICATION_VOIP, &error);
    std::vector<int16_t> frame(960);
    unsigned char data[1500];
    uint16_t sequence = 1;
    uint32_t timestamp = 0;
    auto next = std::chrono::steady_clock::now();
    while (!stop_) {
      for (size_t i = 0; i < frame.size(); ++i) {
        frame[i] = static_cast<int16_t>(20000 * std::sin(2 * M_PI * 440 * (timestamp + i) / 48000.0));
      }
      const int bytes = opus_encode(encoder, frame.data(), 960, data, sizeof(data));
      std::string packet = {static_cast<char>(0x80), static_cast<char>(111), static_cast<char>(sequence >> 8),
                            static_cast<char>(sequence & 0xff), static_cast<char>(timestamp >> 24),
                            static_cast<char>(timestamp >> 16), static_cast<char>(timestamp >> 8),
                            static_cast<char>(timestamp), 0, 0, 0, 1};
      packet.append(reinterpret_cast<char*>(data), static_cast<size_t>(bytes));
      const std::string frame_out = std::string{'$', 0, static_cast<char>(packet.size() >> 8),
                                                static_cast<char>(packet.size() & 0xff)} + packet;
      ::send(fd_, frame_out.data(), frame_out.size(), MSG_NOSIGNAL);
      sequence++;
      timestamp += 960;
      next += std::chrono::milliseconds(20);
      std::this_thread::sleep_until(next);
    }
    opus_encoder_destroy(encoder);
  }

  int fd_ = -1;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

// A child with its stdout in a pipe.
struct Child {
  pid_t pid = -1;
  int out = -1;

  Child(const std::vector<std::string>& argv, const std::vector<std::string>& env) {
    int fds[2];
    if (::pipe(fds) != 0) return;
    pid = ::fork();
    if (pid == 0) {
      ::dup2(fds[1], STDOUT_FILENO);
      ::close(fds[0]);
      ::close(fds[1]);
      for (const std::string& pair : env) ::putenv(const_cast<char*>(pair.c_str()));
      std::vector<char*> args;
      for (const std::string& arg : argv) args.push_back(const_cast<char*>(arg.c_str()));
      args.push_back(nullptr);
      ::execv(args[0], args.data());
      ::_exit(127);
    }
    ::close(fds[1]);
    out = fds[0];
  }
  ~Child() {
    if (out >= 0) ::close(out);
    if (pid > 0) {
      ::kill(pid, SIGKILL);
      ::waitpid(pid, nullptr, 0);
    }
  }
  // The exit code once it ends within seconds, -1 if not.
  int Exit(double seconds) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      int status = 0;
      if (::waitpid(pid, &status, WNOHANG) == pid) {
        pid = -1;
        return WIFEXITED(status) ? WEXITSTATUS(status) : 128;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return -1;
  }
  // The samples that come within seconds.
  std::vector<int16_t> Samples(double seconds) {
    std::string bytes;
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    char chunk[4096];
    while (std::chrono::steady_clock::now() < end) {
      pollfd p{out, POLLIN, 0};
      if (::poll(&p, 1, 20) <= 0) continue;
      const ssize_t n = ::read(out, chunk, sizeof(chunk));
      if (n <= 0) break;
      bytes.append(chunk, static_cast<size_t>(n));
    }
    std::vector<int16_t> samples(bytes.size() / 2);
    std::memcpy(samples.data(), bytes.data(), samples.size() * 2);
    return samples;
  }
};

class TalkServer : public testing::Test {
 protected:
  void SetUp() override {
    const char* program = std::getenv("MOWBITE_MEDIAMTX");
    if (!program || !*program) GTEST_SKIP() << "MOWBITE_MEDIAMTX names no stream server";
    std::ofstream(dir_.path + "/talk.yml")
        << "logLevel: warn\nlogDestinations: [stdout]\napi: false\nmetrics: false\npprof: false\nplayback: false\n"
           "rtmp: false\nhls: false\nsrt: false\nmoq: false\nwebrtc: false\nrtsp: true\n"
           "rtspAddress: 127.0.0.1:" << kPort << "\nrtspTransports: [tcp]\nrtspAuthMethods: [basic]\n"
        << "authMethod: internal\nauthInternalUsers:\n"
           "- user: any\n  pass:\n  ips: ['127.0.0.1']\n  permissions:\n  - action: publish\n    path: talk\n"
           "- user: talkread\n  pass: k\n  ips: ['127.0.0.1']\n  permissions:\n  - action: read\n    path: talk\n"
           "paths:\n  talk:\n    overridePublisher: false\n";
    server_ = std::make_unique<Child>(std::vector<std::string>{program, dir_.path + "/talk.yml"},
                                      std::vector<std::string>{});
    for (int i = 0; i < 100; ++i) {
      const int fd = Connect();
      if (fd >= 0) {
        ::close(fd);
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    FAIL() << "the stream server did not start";
  }

  std::vector<std::string> Talk() const {
    return {TALK_PROGRAM, "rtsp://127.0.0.1:" + std::to_string(kPort) + "/talk"};
  }

  TempDir dir_;
  std::unique_ptr<Child> server_;
};

TEST_F(TalkServer, DecodesTheTalkLimitedAndEndsWithTheStream) {
  Publisher publisher;
  ASSERT_TRUE(publisher.Start());
  Child talk(Talk(), {"MOWBITE_TALK_USER=talkread", "MOWBITE_TALK_KEY=k"});
  const std::vector<int16_t> samples = talk.Samples(1.5);
  // About 1.5 s at 16 kHz; the first packets come once the stream is set up.
  EXPECT_GT(samples.size(), 16000u);
  EXPECT_LT(samples.size(), 16000u * 2);
  double sum = 0;
  int16_t peak = 0;
  for (size_t i = samples.size() / 2; i < samples.size(); ++i) {
    sum += static_cast<double>(samples[i]) * samples[i];
    peak = std::max<int16_t>(peak, static_cast<int16_t>(std::abs(samples[i])));
  }
  const double rms = std::sqrt(sum / (samples.size() - samples.size() / 2));
  // The sine of 20000 is limited to half the full scale: its RMS about 16383 / sqrt(2).
  EXPECT_GT(rms, 9000);
  EXPECT_LE(peak, std::lround(kTalkLimit) + 1);
  publisher.Stop();
  EXPECT_EQ(talk.Exit(3), 0);
}

TEST_F(TalkServer, AWrongKeyGetsNothing) {
  Publisher publisher;
  ASSERT_TRUE(publisher.Start());
  Child talk(Talk(), {"MOWBITE_TALK_USER=talkread", "MOWBITE_TALK_KEY=wrong"});
  EXPECT_EQ(talk.Exit(3), 1);
  EXPECT_TRUE(talk.Samples(0.1).empty());
}

TEST_F(TalkServer, NoStreamOnThePathEndsAtOnce) {
  Child talk(Talk(), {"MOWBITE_TALK_USER=talkread", "MOWBITE_TALK_KEY=k"});
  EXPECT_EQ(talk.Exit(3), 1);
}

}  // namespace
}  // namespace mowbite_sound
