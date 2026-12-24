#include "mowbite_ntrip/caster_socket.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>

namespace mowbite_ntrip {

namespace {

// The longest single wait on the socket, so a shutdown is seen within it.
constexpr int kPollStepMs = 100;

Address AddressOf(const addrinfo& a, const std::string& host, int port) {
  Address address;
  address.host = host;
  address.port = port;
  address.family = a.ai_family;
  address.socktype = a.ai_socktype;
  address.protocol = a.ai_protocol;
  address.len = std::min<socklen_t>(a.ai_addrlen, sizeof(address.addr));
  std::memcpy(&address.addr, a.ai_addr, address.len);
  return address;
}

// getaddrinfo has no time limit: it runs in a thread of its own, which frees what it found once nobody waits.
struct Lookup {
  std::mutex mutex;
  std::condition_variable done_cv;
  bool done = false;
  bool abandoned = false;
  int rc = EAI_AGAIN;
  addrinfo* result = nullptr;
};

// The 16 bytes of the address, an IPv4 one as IPv4 in IPv6; nullopt for another family.
std::optional<in6_addr> Bytes(const Address& address) {
  in6_addr ip{};
  if (address.family == AF_INET6) {
    ip = reinterpret_cast<const sockaddr_in6*>(&address.addr)->sin6_addr;
    if (!IN6_IS_ADDR_V4COMPAT(&ip)) return ip;
  } else if (address.family == AF_INET) {
    std::memcpy(ip.s6_addr + 12, &reinterpret_cast<const sockaddr_in*>(&address.addr)->sin_addr, 4);
  } else {
    return std::nullopt;
  }
  ip.s6_addr[10] = ip.s6_addr[11] = 0xFF;
  return ip;
}

// ip in host order.
bool IsOwnV4(uint32_t ip) {
  const uint32_t first = ip >> 24;
  return first == 0 || first == 127 || (ip >> 16) == 0xA9FE || first >= 224;
}

}  // namespace

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

int PollWhile(int fd, short events, int timeout_ms, const std::atomic<bool>& running) {
  const double end = MonotonicSeconds() + timeout_ms / 1000.0;
  while (running) {
    const int left = static_cast<int>((end - MonotonicSeconds()) * 1000.0);
    if (left <= 0) return 0;
    pollfd p{fd, events, 0};
    const int ready = ::poll(&p, 1, std::min(left, kPollStepMs));
    if (ready != 0) return ready;
  }
  return 0;
}

bool SendAll(int fd, const std::string& data, int timeout_ms, const std::atomic<bool>& running) {
  size_t sent = 0;
  const double end = MonotonicSeconds() + timeout_ms / 1000.0;
  while (sent < data.size()) {
    ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
    if (n > 0) {
      sent += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) return false;
    const int left = static_cast<int>((end - MonotonicSeconds()) * 1000.0);
    if (left <= 0 || PollWhile(fd, POLLOUT, left, running) == 0) return false;
  }
  return true;
}

std::vector<Address> InterfaceAddresses() {
  std::vector<Address> addresses;
  ifaddrs* all = nullptr;
  if (::getifaddrs(&all) != 0) return addresses;
  for (const ifaddrs* i = all; i; i = i->ifa_next) {
    if (!i->ifa_addr || (i->ifa_addr->sa_family != AF_INET && i->ifa_addr->sa_family != AF_INET6)) continue;
    Address address;
    address.family = i->ifa_addr->sa_family;
    address.len = address.family == AF_INET ? sizeof(sockaddr_in) : sizeof(sockaddr_in6);
    std::memcpy(&address.addr, i->ifa_addr, address.len);
    addresses.push_back(address);
  }
  ::freeifaddrs(all);
  return addresses;
}

bool IsOwnAddress(const Address& address, const std::vector<Address>& interfaces) {
  const auto ip = Bytes(address);
  if (!ip) return true;
  for (const Address& own : interfaces) {
    const auto other = Bytes(own);
    if (other && IN6_ARE_ADDR_EQUAL(&*ip, &*other)) return true;
  }
  if (IN6_IS_ADDR_V4MAPPED(&*ip)) {
    uint32_t v4;
    std::memcpy(&v4, ip->s6_addr + 12, sizeof(v4));
    return IsOwnV4(ntohl(v4));
  }
  return IN6_IS_ADDR_LOOPBACK(&*ip) || IN6_IS_ADDR_UNSPECIFIED(&*ip) || IN6_IS_ADDR_LINKLOCAL(&*ip) ||
         IN6_IS_ADDR_MULTICAST(&*ip);
}

std::vector<Address> Resolve(const std::string& host, int port, double timeout_s, const std::atomic<bool>& running,
                             const std::optional<Address>& last_good, std::string* error) {
  auto lookup = std::make_shared<Lookup>();
  std::thread([lookup, host, port] {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* result = nullptr;
    const int rc = ::getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &result);
    std::lock_guard<std::mutex> lock(lookup->mutex);
    if (lookup->abandoned) {
      if (rc == 0) ::freeaddrinfo(result);
      return;
    }
    lookup->rc = rc;
    lookup->result = result;
    lookup->done = true;
    lookup->done_cv.notify_all();
  }).detach();
  std::unique_lock<std::mutex> lock(lookup->mutex);
  const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (!lookup->done && running && std::chrono::steady_clock::now() < until) {
    lookup->done_cv.wait_for(lock, std::chrono::milliseconds(100));
  }
  if (!lookup->done) lookup->abandoned = true;
  std::vector<Address> addresses;
  if (lookup->done && lookup->rc == 0) {
    for (addrinfo* a = lookup->result; a; a = a->ai_next) addresses.push_back(AddressOf(*a, host, port));
    ::freeaddrinfo(lookup->result);
  } else if (last_good && last_good->host == host && last_good->port == port) {
    addresses.push_back(*last_good);
  } else {
    *error = std::string("cannot resolve the host: ") + ::gai_strerror(lookup->rc);
  }
  return addresses;
}

int OpenSocket(const std::vector<Address>& addresses, const std::string& route, double timeout_s,
               const std::atomic<bool>& running, std::optional<Address>* used, std::string* error) {
  if (error->empty() || !addresses.empty()) *error = "cannot connect";
  for (const Address& a : addresses) {
    if (!running) break;
    int fd = ::socket(a.family, a.socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, a.protocol);
    if (fd < 0) continue;
    // Over that interface or not at all: an unbound socket would take another way.
    if (!route.empty() &&
        ::setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, route.c_str(), static_cast<socklen_t>(route.size())) != 0) {
      *error = "cannot bind to " + route + ": " + std::strerror(errno);
      ::close(fd);
      continue;
    }
    if (::connect(fd, reinterpret_cast<const sockaddr*>(&a.addr), a.len) != 0 && errno != EINPROGRESS) {
      *error = std::string("connect: ") + std::strerror(errno);
      ::close(fd);
      continue;
    }
    int soerr = 0;
    socklen_t len = sizeof(soerr);
    if (PollWhile(fd, POLLOUT, static_cast<int>(timeout_s * 1000), running) <= 0) {
      *error = "connect: timeout";
      ::close(fd);
      continue;
    }
    ::getsockopt(fd, SOL_SOCKET, SO_ERROR, &soerr, &len);
    if (soerr != 0) {
      *error = std::string("connect: ") + std::strerror(soerr);
      ::close(fd);
      continue;
    }
    if (used) *used = a;
    return fd;
  }
  return -1;
}

}  // namespace mowbite_ntrip
