#ifndef MOWBITE_NTRIP_CASTER_SOCKET_H
#define MOWBITE_NTRIP_CASTER_SOCKET_H

#include <sys/socket.h>

#include <atomic>
#include <optional>
#include <string>
#include <vector>

namespace mowbite_ntrip {

// Everything here gives up within a tenth of a second once running turns false.

double MonotonicSeconds();

// Polls fd for events until timeout_ms is over or running turns false; > 0 when ready.
int PollWhile(int fd, short events, int timeout_ms, const std::atomic<bool>& running);

// Sends all of data within timeout_ms on a non-blocking socket.
bool SendAll(int fd, const std::string& data, int timeout_ms, const std::atomic<bool>& running);

// An address of the caster as getaddrinfo found it, with the host and port it was asked for.
struct Address {
  std::string host;
  int port = 0;
  int family = 0;
  int socktype = 0;
  int protocol = 0;
  sockaddr_storage addr{};
  socklen_t len = 0;
};

// The addresses of the interfaces of this computer, without host and port.
std::vector<Address> InterfaceAddresses();

// Whether the address leads to the mower itself or stays on one wire: one of interfaces, loopback, unspecified,
// link-local, multicast or broadcast, also an IPv4 one written as IPv6. A private one of another computer is none of
// them: the own base station at home.
bool IsOwnAddress(const Address& address, const std::vector<Address>& interfaces);

// The addresses of host:port within timeout_s. The name goes to the resolver of the system, which may take a WLAN that
// is down: then last_good, when it is of that host and port. Empty with why in error.
std::vector<Address> Resolve(const std::string& host, int port, double timeout_s, const std::atomic<bool>& running,
                             const std::optional<Address>& last_good, std::string* error);

// A non-blocking socket connected to the first address that answers, each within timeout_s, over the interface route
// alone when one is given; used gets that address. -1 with why in error; an error set before stays without addresses.
int OpenSocket(const std::vector<Address>& addresses, const std::string& route, double timeout_s,
               const std::atomic<bool>& running, std::optional<Address>* used, std::string* error);

}  // namespace mowbite_ntrip

#endif  // MOWBITE_NTRIP_CASTER_SOCKET_H
