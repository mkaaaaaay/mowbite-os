#include "xcore_driver/input_config.h"

#include <algorithm>
#include <initializer_list>

namespace xcore {

namespace {

constexpr size_t kMaxInputs = 30;

// Names and values here are short ASCII; quotes and backslashes are refused by the check.
std::string Quote(const std::string& text) {
  return "\"" + text + "\"";
}

bool PlainText(const std::string& text, size_t max) {
  if (text.empty() || text.size() > max) return false;
  for (char c : text) {
    if (c < 0x20 || c > 0x7E || c == '"' || c == '\\') return false;
  }
  return true;
}

class BitWriter {
 public:
  void Put(uint32_t value, int bits) {
    for (int i = bits - 1; i >= 0; i--) {
      current_ = static_cast<uint8_t>((current_ << 1) | ((value >> i) & 1u));
      if (++used_ == 8) {
        out_.push_back(current_);
        current_ = 0;
        used_ = 0;
      }
    }
  }
  Bytes Finish() {
    // The last byte is filled up with zero bits.
    if (used_) out_.push_back(static_cast<uint8_t>(current_ << (8 - used_)));
    used_ = 0;
    return out_;
  }

 private:
  Bytes out_;
  uint8_t current_ = 0;
  int used_ = 0;
};

class BitReader {
 public:
  explicit BitReader(const Bytes& in) : in_(in) {
  }
  bool Get(int bits, uint32_t& value) {
    if (in_.size() * 8 - at_ < static_cast<size_t>(bits)) return false;
    value = 0;
    for (int i = 0; i < bits; i++, at_++) value = (value << 1) | ((in_[at_ / 8] >> (7 - at_ % 8)) & 1u);
    return true;
  }

 private:
  const Bytes& in_;
  size_t at_ = 0;
};

constexpr int kWindowBits = 9;
constexpr int kLookaheadBits = 5;

constexpr char kCoverDriver[] = "yf_cover_ui";

// What a variant of the firmware registers: gpio or not, and its driver of named inputs.
struct Variant {
  const char* name;
  bool gpio;
  const char* fixed;
};

constexpr Variant kVariants[] = {
    {"YardForce", true, kCoverDriver}, {"YardForce-V4", true, kCoverDriver}, {"Sabo", false, "sabo"},
    {"Worx", true, "worx"},           {"Universal-5S", true, nullptr},     {"Universal-7S", true, nullptr},
    {"Universal-8S", true, nullptr},  {"Lyfco-E1600", true, nullptr},      {"Husq310MKII", true, nullptr},
};

const Variant* VariantOf(const std::string& name) {
  for (const auto& v : kVariants) {
    if (name == v.name) return &v;
  }
  return nullptr;
}

bool OneOf(const std::string& value, std::initializer_list<const char*> values) {
  return std::any_of(values.begin(), values.end(), [&value](const char* v) { return value == v; });
}

std::optional<std::string> CheckMeaning(const std::string& reason, const std::string& role, const std::string& name) {
  if (!reason.empty() && !OneOf(reason, {"stop", "lift", "collision"})) {
    return "unknown emergency reason '" + reason + "' of " + name;
  }
  if (!role.empty() && !OneOf(role, {"stop", "lift", "bumper_left", "bumper_right"})) {
    return "unknown role '" + role + "' of " + name;
  }
  return std::nullopt;
}

// The fields that name a named input in the JSON, e.g. "channel":"stop1"; nullopt for an id its driver does not know.
std::optional<std::string> NamedFields(const NamedInput& in) {
  const auto slash = in.id.find('/');
  const std::string kind = slash == std::string::npos ? in.id : in.id.substr(0, slash);
  const std::string rest = slash == std::string::npos ? "" : in.id.substr(slash + 1);
  if (in.driver == kCoverDriver) {
    if (slash == std::string::npos && OneOf(kind, {"latch", "stop1", "stop2", "lift", "liftx"})) {
      return "\"channel\":" + Quote(kind);
    }
    if (kind != "button" || rest.empty() || rest.size() > 3 ||
        !std::all_of(rest.begin(), rest.end(), [](char c) { return c >= '0' && c <= '9'; }) || std::stoi(rest) > 127) {
      return std::nullopt;
    }
    return "\"channel\":\"button\",\"button_id\":" + std::to_string(std::stoi(rest));
  }
  if (in.driver == "sabo") {
    const bool known =
        (kind == "sensor" && OneOf(rest, {"lift_fl", "lift_fr", "stop_top", "stop_rear"})) ||
        (kind == "button" && OneOf(rest, {"up", "down", "left", "right", "ok", "play", "select", "menu", "back", "auto",
                                          "mow", "home"}));
    // The board wants the type before the id.
    if (!known) return std::nullopt;
    return "\"type\":" + Quote(kind) + ",\"id\":" + Quote(rest);
  }
  if (in.driver == "worx" && slash == std::string::npos &&
      OneOf(kind, {"start", "home", "back", "battery_cover", "stop1", "trapped1", "trapped2", "stop2"})) {
    return "\"id\":" + Quote(kind);
  }
  return std::nullopt;
}

std::string Emergency(const std::string& reason, uint16_t delay_ms) {
  if (reason.empty()) return "";
  return ",\"emergency\":{\"reason\":" + Quote(reason) + ",\"delay\":" + std::to_string(delay_ms) + "}";
}

// The objects of one driver in the order the board indexes them; named holds the index into config.named of each
// object, -1 for a GPIO input or a setting.
struct Group {
  std::string driver;
  std::vector<std::string> objects;
  std::vector<int> named;
};

// gpio first, then each named driver with its inputs and, for the cover, its settings after them. Only for a config
// CheckInputConfig accepted.
std::vector<Group> Groups(const InputConfig& config) {
  std::vector<Group> groups;
  if (!config.gpio.empty()) {
    Group g{"gpio", {}, {}};
    for (const auto& in : config.gpio) {
      g.objects.push_back("{\"line\":" + Quote(in.line) + ",\"active\":" + Quote(in.active_high ? "high" : "low") +
                          Emergency(in.reason, in.delay_ms) + "}");
      g.named.push_back(-1);
    }
    groups.push_back(std::move(g));
  }
  for (const char* driver : {kCoverDriver, "sabo", "worx"}) {
    Group g{driver, {}, {}};
    for (size_t i = 0; i < config.named.size(); i++) {
      const NamedInput& in = config.named[i];
      if (in.driver != driver) continue;
      g.objects.push_back("{" + NamedFields(in).value_or("") + Emergency(in.reason, in.delay_ms) + "}");
      g.named.push_back(static_cast<int>(i));
    }
    if (std::string(driver) == kCoverDriver) {
      for (const auto& c : config.cover) {
        // The board wants the id before the value.
        g.objects.push_back("{\"id\":" + Quote(c.id) + ",\"value\":" + Quote(c.value) + "}");
        g.named.push_back(-1);
      }
    }
    if (!g.objects.empty()) groups.push_back(std::move(g));
  }
  return groups;
}

}  // namespace

std::optional<std::string> CheckInputConfig(const InputConfig& config, const std::string& variant) {
  const Variant* v = VariantOf(variant);
  if (!v) return "unknown firmware variant '" + variant + "'";
  if (config.gpio.size() + config.named.size() + config.cover.size() > kMaxInputs) return "more than 30 inputs";
  if (!config.gpio.empty() && !v->gpio) return "the variant " + variant + " has no gpio inputs";
  for (const auto& in : config.gpio) {
    if (!PlainText(in.line, 32)) return "bad line name '" + in.line + "'";
    if (auto problem = CheckMeaning(in.reason, in.role, in.line)) return problem;
  }
  for (const auto& in : config.named) {
    const std::string name = in.driver + ":" + in.id;
    if (!v->fixed || in.driver != v->fixed) return "the variant " + variant + " has no input driver " + in.driver;
    if (!NamedFields(in)) return "unknown input " + name;
    if (auto problem = CheckMeaning(in.reason, in.role, name)) return problem;
  }
  bool cover_off = false;
  for (const auto& c : config.cover) {
    if (!v->fixed || std::string(v->fixed) != kCoverDriver) return "the variant " + variant + " has no cover settings";
    const bool known = (c.id == "hall_mux" && (c.value == "om" || c.value == "oem_idc")) ||
                       (c.id == "protocol" && (c.value == "om" || c.value == "oem"));
    if (!known) return "bad cover setting '" + c.id + "=" + c.value + "'";
    // With protocol oem the board switches the cover off: its inputs would never switch.
    if (c.id == "protocol" && c.value == "oem") cover_off = true;
  }
  if (cover_off && !config.named.empty()) return "cover inputs with protocol oem, which switches the cover off";
  return std::nullopt;
}

std::optional<std::string> CheckSafetyInputs(const InputConfig& config) {
  bool stop = false;
  bool lift = false;
  const auto check = [&](const auto& in, const std::string& name) -> std::optional<std::string> {
    const bool stops = in.role == "stop";
    if (!stops && in.role != "lift") return std::nullopt;
    if (in.reason != in.role) return name + " has the role " + in.role + " and not its emergency reason";
    const int most = stops ? kStopDelayMax : kLiftDelayMax;
    if (in.delay_ms > most) {
      return name + " waits " + std::to_string(in.delay_ms) + " ms, at most " + std::to_string(most);
    }
    (stops ? stop : lift) = true;
    return std::nullopt;
  };
  for (const auto& in : config.gpio) {
    if (auto problem = check(in, in.line)) return problem;
  }
  for (const auto& in : config.named) {
    if (auto problem = check(in, in.driver + ":" + in.id)) return problem;
  }
  if (!stop) return "no input with the role stop";
  if (!lift) return "no input with the role lift";
  return std::nullopt;
}

std::vector<GpioInput> CandidateInputs(const std::vector<std::string>& lines) {
  std::vector<GpioInput> inputs;
  inputs.reserve(lines.size());
  for (const auto& line : lines) inputs.push_back(GpioInput{line, true, "", 0, ""});
  return inputs;
}

std::string InputConfigJson(const InputConfig& config) {
  std::string json = "{";
  bool first_driver = true;
  for (const auto& group : Groups(config)) {
    if (!first_driver) json += ",";
    first_driver = false;
    json += Quote(group.driver) + ":[";
    for (size_t i = 0; i < group.objects.size(); i++) {
      if (i) json += ",";
      json += group.objects[i];
    }
    json += "]";
  }
  return json + "}";
}

std::vector<int> NamedIndices(const InputConfig& config) {
  std::vector<int> indices(config.named.size(), -1);
  int index = 0;
  for (const auto& group : Groups(config)) {
    for (int named : group.named) {
      if (named >= 0) indices[static_cast<size_t>(named)] = index;
      index++;
    }
  }
  return indices;
}

InputMap InputMapOf(const InputConfig& config) {
  InputMap map;
  const auto add = [&map](const std::string& role, int index) {
    if (role == "stop") map.stop.push_back(index);
    if (role == "lift") map.lift.push_back(index);
    if (role == "bumper_left") map.bumper_left.push_back(index);
    if (role == "bumper_right") map.bumper_right.push_back(index);
  };
  for (size_t i = 0; i < config.gpio.size(); i++) add(config.gpio[i].role, static_cast<int>(i));
  const auto named = NamedIndices(config);
  for (size_t i = 0; i < config.named.size(); i++) add(config.named[i].role, named[i]);
  return map;
}

Bytes HeatshrinkLiterals(const std::string& text) {
  BitWriter w;
  for (unsigned char c : text) {
    w.Put(1, 1);
    w.Put(c, 8);
  }
  return w.Finish();
}

Bytes HeatshrinkEncode(const std::string& text) {
  const size_t window = size_t{1} << kWindowBits;
  const size_t longest = size_t{1} << kLookaheadBits;
  BitWriter w;
  size_t at = 0;
  while (at < text.size()) {
    // The longest repeat of what follows within the window; it may run into the bytes it produces.
    size_t best = 0;
    size_t best_distance = 0;
    for (size_t distance = 1; distance <= std::min(at, window); distance++) {
      size_t length = 0;
      while (length < longest && at + length < text.size() && text[at + length - distance] == text[at + length]) {
        length++;
      }
      if (length > best) {
        best = length;
        best_distance = distance;
      }
    }
    // A reference takes 1 + window + lookahead bits, a literal 9: worth it from two bytes on.
    if (best >= 2) {
      w.Put(0, 1);
      w.Put(static_cast<uint32_t>(best_distance - 1), kWindowBits);
      w.Put(static_cast<uint32_t>(best - 1), kLookaheadBits);
      at += best;
    } else {
      w.Put(1, 1);
      w.Put(static_cast<unsigned char>(text[at]), 8);
      at++;
    }
  }
  return w.Finish();
}

std::optional<std::string> HeatshrinkDecode(const Bytes& stream) {
  BitReader r(stream);
  std::string out;
  uint32_t tag;
  while (r.Get(1, tag)) {
    uint32_t value;
    if (tag) {
      if (!r.Get(8, value)) break;
      out.push_back(static_cast<char>(value));
      continue;
    }
    uint32_t count;
    if (!r.Get(kWindowBits, value) || !r.Get(kLookaheadBits, count)) break;
    size_t distance = value + 1;
    if (distance > out.size()) return std::nullopt;
    for (uint32_t i = 0; i <= count; i++) out.push_back(out[out.size() - distance]);
  }
  return out;
}

}  // namespace xcore
