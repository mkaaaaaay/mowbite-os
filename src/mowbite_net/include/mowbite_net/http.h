#ifndef MOWBITE_NET_HTTP_H
#define MOWBITE_NET_HTTP_H

#include <arpa/inet.h>

#include <cctype>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace mowbite_net {

// A request gives up after this long (s) unless it says otherwise, and an answer may hold this much.
constexpr long kHttpTimeout = 10;
constexpr size_t kMaxAnswerBytes = size_t{64} * 1024;

struct HttpRequest {
  std::string url;
  std::vector<std::string> headers;  // "Name: value"
  std::string body;                  // POST with a body, GET without
  // Only to an address outside the mower: never loopback or link-local, also not by a name that points there.
  bool outside = false;
  long timeout = kHttpTimeout;
};

// Set once at the start from the parameter pushes_on_the_mower: only simulations, which have nothing but the loopback.
inline bool& PushesOnTheMower() {
  static bool allowed = false;
  return allowed;
}

// Whether a host (an IP address, [IPv6] or a name) is the mower itself or its link: loopback, 0.0.0.0, link-local,
// localhost. Never while PushesOnTheMower().
inline bool OnTheMower(std::string host) {
  if (PushesOnTheMower()) return false;
  if (host.size() >= 2 && host.front() == '[' && host.back() == ']') host = host.substr(1, host.size() - 2);
  for (char& c : host) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  while (!host.empty() && host.back() == '.') host.pop_back();
  if (host == "localhost" || (host.size() > 10 && host.compare(host.size() - 10, 10, ".localhost") == 0)) return true;
  unsigned char v4[4];
  unsigned char v6[16];
  if (inet_pton(AF_INET, host.c_str(), v4) == 1) {
    return v4[0] == 127 || v4[0] == 0 || (v4[0] == 169 && v4[1] == 254);
  }
  if (inet_pton(AF_INET6, host.c_str(), v6) != 1) return false;
  static const unsigned char kMapped[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xff};
  if (std::memcmp(v6, kMapped, 12) == 0) {
    return v6[12] == 127 || v6[12] == 0 || (v6[12] == 169 && v6[13] == 254);
  }
  bool zero_head = true;
  for (int i = 0; i < 15; ++i) zero_head = zero_head && v6[i] == 0;
  return (zero_head && v6[15] <= 1) || (v6[0] == 0xfe && (v6[1] & 0xc0) == 0x80);
}

// The host of an http(s) URL, without user, port and path.
inline std::string HostOf(const std::string& url) {
  const size_t scheme = url.find("://");
  if (scheme == std::string::npos) return "";
  std::string rest = url.substr(scheme + 3);
  rest = rest.substr(0, rest.find_first_of("/?#"));
  const size_t at = rest.rfind('@');
  if (at != std::string::npos) rest = rest.substr(at + 1);
  if (!rest.empty() && rest.front() == '[') return rest.substr(0, rest.find(']') + 1);
  return rest.substr(0, rest.find(':'));
}

struct HttpResult {
  long status = 0;    // 0: no answer (no network, timeout, too large, TLS)
  std::string body;
  std::string error;  // why there was no answer; never the URL or a header
};

constexpr char kJsonHeader[] = "Content-Type: application/json";

inline bool HttpOk(long status) {
  return status >= 200 && status < 300;
}

// No answer, a server error or too many requests: it may go through later.
inline bool HttpTransient(long status) {
  return status == 0 || status == 429 || status >= 500;
}

// For a log line: the error without an answer, else "HTTP <status>".
inline std::string HttpWhy(const HttpResult& result) {
  return result.status == 0 ? result.error : "HTTP " + std::to_string(result.status);
}

// The one way out to the network, replaced by a fake in the tests.
class Http {
 public:
  virtual ~Http() = default;
  virtual HttpResult Send(const HttpRequest& request) = 0;
};

// libcurl: http and https only, no redirects, certificates checked, kHttpTimeout, kMaxAnswerBytes.
std::unique_ptr<Http> MakeCurlHttp();
// Once per process before the first MakeCurlHttp, while there is one thread.
void InitCurl();

}  // namespace mowbite_net

#endif  // MOWBITE_NET_HTTP_H
