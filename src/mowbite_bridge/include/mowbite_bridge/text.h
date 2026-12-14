#ifndef MOWBITE_BRIDGE_TEXT_H
#define MOWBITE_BRIDGE_TEXT_H

#include <string>
#include <string_view>

namespace mowbite_bridge {

// The text as valid UTF-8: every broken or overlong sequence, surrogate and lone byte becomes one U+FFFD.
std::string CleanUtf8(std::string_view text);

// Deepest nesting of [ and { outside of strings, without parsing; tells a payload too deep to parse safely.
std::size_t NestingDepth(std::string_view text);

// Most members of one object, counted by its colons outside of strings, without parsing.
std::size_t WidestObject(std::string_view text);

// The parser keeps the order of members and needs time by the square of their count in one object: more than this
// would hold the bridge, and the remote stop behind it, for long.
constexpr std::size_t kMaxObjectMembers = 4096;

// Deeper than max_depth or an object wider than kMaxObjectMembers: not to be parsed.
bool TooBigToParse(std::string_view text, std::size_t max_depth);

// A parameter or field name whose value is secret: it holds password, passwd, token, secret, api_key or private_key.
bool IsSecretName(std::string_view name);

// Hides user:password@ of a URL and the value after a secret name in a log line, "quoted" up to its closing quote.
std::string HideSecrets(std::string_view text);

// Appends whole lines to a file; a line torn off at its end (power loss) gets its line end first, so that it does not
// swallow the next one. False when the file cannot be written in full.
bool AppendLines(const std::string& path, const std::string& lines);

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_TEXT_H
