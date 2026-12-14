#include "xcore_driver/link.h"

#include <algorithm>

#include "xcore_driver/services.h"

namespace xcore {

namespace {

const Channel* Find(const std::vector<Channel>& channels, uint16_t id) {
  for (const auto& c : channels) {
    if (c.id == id) return &c;
  }
  return nullptr;
}

LinkEvent Event(LinkEvent::Kind kind, uint16_t service_id, const std::string& text) {
  LinkEvent e;
  e.kind = kind;
  e.service_id = service_id;
  e.text = text;
  return e;
}

void DropForbidden(uint16_t id, std::vector<Section>& sections) {
  sections.erase(std::remove_if(sections.begin(), sections.end(),
                                [id](const Section& s) { return ForbiddenRegister(id, s.id); }),
                 sections.end());
}

}  // namespace

const char* ServiceStateText(ServiceState state) {
  switch (state) {
    case ServiceState::kUnseen:
      return "unseen";
    case ServiceState::kClaiming:
      return "claiming";
    case ServiceState::kConfiguring:
      return "configuring";
    case ServiceState::kRunning:
      return "running";
    case ServiceState::kIncompatible:
      return "incompatible";
  }
  return "unknown";
}

XcoreLink::XcoreLink(const LinkConfig& config) : config_(config) {
  for (auto& [id, sections] : config_.services) {
    DropForbidden(id, sections);
    services_[id];
  }
  for (auto& [id, versions] : config_.versioned) {
    for (auto& entry : versions) DropForbidden(id, entry.second);
  }
}

const std::vector<Section>& XcoreLink::ConfigFor(uint16_t id, uint32_t version) const {
  if (auto versions = config_.versioned.find(id); versions != config_.versioned.end()) {
    if (auto sections = versions->second.find(version); sections != versions->second.end()) return sections->second;
  }
  return config_.services.at(id);
}

bool XcoreLink::NeedsConfig(uint16_t id) const {
  // A service with registers waits for a configuration, even if none of them is required.
  auto it = services_.find(id);
  if (it == services_.end()) return false;
  const auto& description = it->second.description;
  return description && !description->registers.empty();
}

std::vector<std::string> XcoreLink::CheckConfig(uint16_t id, const ServiceDescription& description) const {
  std::vector<std::string> problems;
  for (const auto& section : ConfigFor(id, description.version)) {
    const Channel* reg = Find(description.registers, section.id);
    if (!reg) {
      problems.push_back("register " + std::to_string(section.id) + " is not announced");
    } else if (const Channel* optional = OptionalRegister(id, section.id); optional && reg->type != optional->type) {
      problems.push_back("register " + std::to_string(section.id) + " (" + reg->name + ") is " + TypeText(reg->type) +
                         ", expected " + TypeText(optional->type));
    } else if (!FitsType(reg->type, section.value.size())) {
      problems.push_back("register " + std::to_string(section.id) + " (" + reg->name + ") does not take " +
                         std::to_string(section.value.size()) + " bytes");
    }
  }
  return problems;
}

void XcoreLink::OnAnnouncement(const uint8_t* data, size_t size, uint32_t sender_ip, double now,
                               std::vector<LinkEvent>& events) {
  auto packet = DecodePacket(data, size);
  if (!packet || packet->header.type != MessageType::kAdvertisement) return;
  auto announcement = ParseAnnouncement(packet->payload.data(), packet->payload.size());
  if (!announcement) return;
  uint16_t id = announcement->service_id;
  auto it = services_.find(id);
  if (it == services_.end()) return;
  Service& s = it->second;
  Endpoint endpoint;
  // A service without a port yet cannot be claimed.
  if (!ParseIpv4(announcement->ip, endpoint.ip) || announcement->port == 0) return;
  // Another machine in the group must not move a service to an address of its choice.
  if (endpoint.ip != sender_ip) {
    dropped_++;
    return;
  }
  // Nor take a claimed service to another address: only once it went silent (Lose), a restart keeps the address.
  const bool claimed = s.state == ServiceState::kConfiguring || s.state == ServiceState::kRunning;
  if (claimed && endpoint.ip != s.endpoint.ip) {
    dropped_++;
    return;
  }
  endpoint.port = announcement->port;
  if (s.state != ServiceState::kUnseen && s.state != ServiceState::kIncompatible && endpoint == s.endpoint) return;

  std::vector<std::string> problems;
  if (ForbiddenPort(endpoint.port)) problems.push_back("announced on port " + std::to_string(endpoint.port) +
                                                        ", a debug or boot channel of the board");
  const ExpectedService* expected = ExpectedFor(id, announcement->description.version);
  if (expected && problems.empty()) problems = CheckDescription(*expected, announcement->description);
  if (problems.empty()) problems = CheckConfig(id, announcement->description);
  if (!problems.empty()) {
    std::string text;
    for (const auto& p : problems) text += (text.empty() ? "" : "; ") + p;
    if (s.state != ServiceState::kIncompatible || s.incompatible != text) {
      events.push_back(Event(LinkEvent::Kind::kIncompatible, id, text));
    }
    s.state = ServiceState::kIncompatible;
    s.incompatible = text;
    s.endpoint = endpoint;
    return;
  }
  if (s.state != ServiceState::kUnseen && s.state != ServiceState::kIncompatible) {
    events.push_back(Event(LinkEvent::Kind::kRestarted, id, "announced at a new endpoint"));
  }
  s = Service{};
  s.state = ServiceState::kClaiming;
  s.endpoint = endpoint;
  s.description = announcement->description;
  s.next_claim_s = now;
}

void XcoreLink::SetRunning(uint16_t id, Service& s, std::vector<LinkEvent>& events) {
  if (s.state == ServiceState::kRunning) return;
  s.state = ServiceState::kRunning;
  events.push_back(Event(LinkEvent::Kind::kRunning, id, ""));
}

void XcoreLink::Lose(uint16_t id, Service& s, const std::string& why, double now, std::vector<LinkEvent>& events) {
  events.push_back(Event(LinkEvent::Kind::kLost, id, why));
  if (s.state == ServiceState::kRunning && !Optional(id)) {
    auto& losses = s.running_losses_s;
    losses.erase(std::remove_if(losses.begin(), losses.end(),
                                [&](double t) { return now - t > config_.contest_window_s; }),
                 losses.end());
    losses.push_back(now);
    if (static_cast<int>(losses.size()) >= config_.contest_losses) {
      events.push_back(Event(LinkEvent::Kind::kContested, id,
                             "lost while running " + std::to_string(losses.size()) + " times within " +
                                 std::to_string(static_cast<int>(config_.contest_window_s)) +
                                 " s at the same endpoint: another host claims it"));
      losses.clear();
    }
  }
  Release(id, s, "service lost", events);
}

void XcoreLink::Release(uint16_t id, Service& s, const std::string& why, std::vector<LinkEvent>& events) {
  for (const auto& rpc : s.rpcs) {
    LinkEvent e = Event(LinkEvent::Kind::kRpcFailed, id, why);
    e.call_id = rpc.call_id;
    e.function_id = rpc.call.function_id;
    events.push_back(e);
  }
  s.rpcs.clear();
  s.config_sent_s.reset();
  // The endpoint stays: a service that only missed messages takes the claim again, a restarted one announces anew.
  s.state = ServiceState::kClaiming;
}

bool XcoreLink::SetVersioned(uint16_t id, std::map<uint32_t, std::vector<Section>> versions) {
  auto it = services_.find(id);
  if (it == services_.end() || !Optional(id)) return false;
  for (auto& entry : versions) DropForbidden(id, entry.second);
  const Service& s = it->second;
  const bool claimable = s.state != ServiceState::kUnseen && s.state != ServiceState::kIncompatible;
  std::swap(config_.versioned[id], versions);
  // An announcement checks the registers before a claim; those of a service already claimable are checked here.
  if (claimable && !CheckConfig(id, *s.description).empty()) {
    std::swap(config_.versioned[id], versions);
    return false;
  }
  if (config_.versioned[id].empty()) config_.versioned.erase(id);
  return true;
}

bool XcoreLink::ClaimAgain(uint16_t id, double now, std::vector<LinkEvent>& events) {
  auto it = services_.find(id);
  if (it == services_.end() || !Optional(id)) return false;
  Service& s = it->second;
  if (s.state != ServiceState::kConfiguring && s.state != ServiceState::kRunning) return false;
  Release(id, s, "claimed again", events);
  s.next_claim_s = now;
  return true;
}

void XcoreLink::OnDatagram(const uint8_t* data, size_t size, const Endpoint& from, double now,
                           std::vector<Output>& outputs, std::vector<LinkEvent>& events) {
  auto packet = DecodePacket(data, size);
  if (!packet) {
    dropped_++;
    return;
  }
  const Header& h = packet->header;
  auto it = services_.find(h.service_id);
  if (it == services_.end() || !(it->second.endpoint == from)) {
    dropped_++;
    return;
  }
  Service& s = it->second;
  if (s.state == ServiceState::kUnseen || s.state == ServiceState::kIncompatible) {
    dropped_++;
    return;
  }
  received_++;
  s.last_heard_s = now;
  uint16_t id = h.service_id;
  switch (h.type) {
    case MessageType::kClaim:
      if (h.arg1 != kClaimAck || s.state != ServiceState::kClaiming) break;
      if (NeedsConfig(id)) {
        s.state = ServiceState::kConfiguring;
        s.config_sent_s.reset();
      } else {
        SetRunning(id, s, events);
      }
      break;
    case MessageType::kConfigurationRequest:
      s.last_request_s = now;
      if (s.state == ServiceState::kRunning) {
        // A running service that asks again lost its configuration.
        events.push_back(Event(LinkEvent::Kind::kRestarted, id, "asks for its configuration again"));
        s.state = ServiceState::kConfiguring;
        s.config_sent_s.reset();
      } else if (s.state == ServiceState::kClaiming) {
        // The acknowledgement got lost.
        s.state = ServiceState::kConfiguring;
        s.config_sent_s.reset();
      }
      break;
    case MessageType::kData:
    case MessageType::kTransaction: {
      if (h.type == MessageType::kTransaction && h.arg1 != kTransactionData) break;
      if (s.state == ServiceState::kClaiming) break;
      std::vector<Section> sections;
      if (h.type == MessageType::kData) {
        sections.push_back(Section{h.arg2, packet->payload});
      } else if (auto decoded = DecodeSections(packet->payload)) {
        sections = std::move(*decoded);
      } else {
        dropped_++;
        break;
      }
      // Data count as the board's answer to the configuration only once it went out.
      if (s.state == ServiceState::kConfiguring && s.config_sent_s) SetRunning(id, s, events);
      for (auto& section : sections) {
        const Channel* out = Find(s.description->outputs, section.id);
        if (!out || !FitsType(out->type, section.value.size())) {
          dropped_++;
          continue;
        }
        outputs.push_back(Output{id, section.id, std::move(section.value), h.timestamp});
      }
      break;
    }
    case MessageType::kRpcResponse: {
      auto rpc = std::find_if(s.rpcs.begin(), s.rpcs.end(), [&](const Rpc& r) { return r.call_id == h.arg2; });
      if (rpc == s.rpcs.end()) break;
      LinkEvent e = Event(LinkEvent::Kind::kRpcResult, id, "");
      e.call_id = rpc->call_id;
      e.function_id = rpc->call.function_id;
      e.status = h.arg1;
      e.value = packet->payload;
      events.push_back(e);
      s.rpcs.erase(rpc);
      break;
    }
    default:
      break;
  }
}

Datagram XcoreLink::Make(const Service& s, uint16_t service_id, MessageType type, uint8_t arg1, uint16_t arg2,
                         const Bytes& payload) {
  Header h;
  h.type = type;
  h.service_id = service_id;
  h.arg1 = arg1;
  h.arg2 = arg2;
  h.sequence = ++sequence_;
  return Datagram{s.endpoint, EncodePacket(h, payload), Optional(service_id)};
}

std::vector<Datagram> XcoreLink::Tick(double now, std::vector<LinkEvent>& events) {
  std::vector<Datagram> out;
  for (auto& [id, s] : services_) {
    const bool claimed = s.state == ServiceState::kConfiguring || s.state == ServiceState::kRunning;
    if (claimed && now - s.last_heard_s > config_.service_timeout_s) {
      Lose(id, s, "silent for " + std::to_string(now - s.last_heard_s).substr(0, 4) + " s", now, events);
    }
    if (s.state == ServiceState::kClaiming && now >= s.next_claim_s) {
      Writer w;
      w.U32(config_.host.ip);
      w.U16(config_.host.port);
      w.U32(config_.heartbeat_interval_us);
      out.push_back(Make(s, id, MessageType::kClaim, kClaimRequest, 0, w.Take()));
      s.next_claim_s = now + config_.claim_retry_s;
    }
    if (s.state == ServiceState::kConfiguring) {
      if (!s.config_sent_s || s.last_request_s > *s.config_sent_s) {
        out.push_back(Make(s, id, MessageType::kTransaction, kTransactionConfig, 0,
                           EncodeSections(ConfigFor(id, s.description->version))));
        s.config_sent_s = now;
      } else if (now - std::max(*s.config_sent_s, s.last_request_s) >= config_.config_settle_s) {
        SetRunning(id, s, events);
      }
    }
    if (s.state != ServiceState::kRunning) continue;
    for (auto rpc = s.rpcs.begin(); rpc != s.rpcs.end();) {
      const int attempts = rpc->call.attempts > 0 ? rpc->call.attempts : config_.rpc_attempts;
      if (now < rpc->next_s) {
        ++rpc;
      } else if (rpc->attempts >= attempts) {
        LinkEvent e = Event(LinkEvent::Kind::kRpcFailed, id, "no answer");
        e.call_id = rpc->call_id;
        e.function_id = rpc->call.function_id;
        events.push_back(e);
        rpc = s.rpcs.erase(rpc);
      } else {
        out.push_back(Make(s, id, MessageType::kRpcRequest, rpc->call.function_id, rpc->call_id, rpc->call.params));
        rpc->attempts++;
        rpc->next_s = now + (rpc->call.timeout_s > 0 ? rpc->call.timeout_s : config_.rpc_timeout_s);
        ++rpc;
      }
    }
  }
  return out;
}

std::optional<Datagram> XcoreLink::Input(uint16_t service_id, uint16_t channel_id, const Bytes& value) {
  auto it = services_.find(service_id);
  if (it == services_.end() || it->second.state != ServiceState::kRunning) return std::nullopt;
  // A running service was described before it was configured.
  const auto& description = it->second.description;
  if (!description) return std::nullopt;
  const Channel* in = Find(description->inputs, channel_id);
  if (!in || in->type.base == ValueType::Base::kBlob) return std::nullopt;
  // Byte arrays (RTCM) may run longer than announced, up to one datagram: the firmware passes them on as a stream.
  bool byte_stream = in->type.base == ValueType::Base::kU8 && in->type.count && value.size() <= kMaxPayload;
  if (!FitsType(in->type, value.size()) && !byte_stream) return std::nullopt;
  return Make(it->second, service_id, MessageType::kData, 0, channel_id, value);
}

uint16_t XcoreLink::CallRpc(uint16_t service_id, const RpcCall& call, double now) {
  auto it = services_.find(service_id);
  if (it == services_.end() || call.params.size() > kMaxPayload) return 0;
  ServiceState state = it->second.state;
  if (state != ServiceState::kRunning && state != ServiceState::kConfiguring) return 0;
  const uint16_t call_id = next_call_id_++;
  if (next_call_id_ == 0) next_call_id_ = 1;
  it->second.rpcs.push_back(Rpc{call, call_id, 0, now});
  return call_id;
}

bool XcoreLink::CallRpc(uint16_t service_id, uint8_t function_id, double now) {
  RpcCall call;
  call.function_id = function_id;
  return CallRpc(service_id, call, now) != 0;
}

ServiceState XcoreLink::State(uint16_t service_id) const {
  auto it = services_.find(service_id);
  return it == services_.end() ? ServiceState::kUnseen : it->second.state;
}

std::optional<uint32_t> XcoreLink::Version(uint16_t service_id) const {
  auto it = services_.find(service_id);
  if (it == services_.end() || !it->second.description) return std::nullopt;
  const ServiceState state = it->second.state;
  if (state != ServiceState::kRunning && state != ServiceState::kConfiguring) return std::nullopt;
  return it->second.description->version;
}

bool XcoreLink::AllRunning() const {
  bool any = false;
  for (const auto& entry : services_) {
    if (Optional(entry.first)) continue;
    if (entry.second.state != ServiceState::kRunning) return false;
    any = true;
  }
  return any;
}

}  // namespace xcore
