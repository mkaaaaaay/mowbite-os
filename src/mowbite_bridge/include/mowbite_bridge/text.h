#ifndef MOWBITE_BRIDGE_TEXT_H
#define MOWBITE_BRIDGE_TEXT_H

#include <string>
#include <string_view>

namespace mowbite_bridge {

// The text as valid UTF-8: every broken or overlong sequence, surrogate and lone byte becomes one U+FFFD.
std::string CleanUtf8(std::string_view text);

// Deepest nesting of [ and { outside of strings, without parsing; tells a payload too deep to parse safely.
std::size_t NestingDepth(std::string_view text);

// What parsing the members costs: the squares of their counts, summed over all objects. Counted by the colons outside
// of strings, without parsing.
std::size_t MemberCost(std::string_view text);

// The parser keeps the order of members and needs time by the square of their count in one object: as much as one
// object of 4096 members costs.
constexpr std::size_t kMaxMemberCost = std::size_t{4096} * 4096;

// Deeper than max_depth or over kMaxMemberCost: not to be parsed.
bool TooBigToParse(std::string_view text, std::size_t max_depth);

// A parameter or field name whose value is secret: it holds password, passwd, token, secret, api_key or private_key.
bool IsSecretName(std::string_view name);

// The start of the text of at most max_bytes, cut before a word that would be torn: half a login of a URL has no mark
// that tells it as one. Empty when the first word alone is longer.
std::string_view WholeWords(std::string_view text, std::size_t max_bytes);

// Hides user:password@ of a URL and the value after a secret name in a log line, "quoted" up to its closing quote.
std::string HideSecrets(std::string_view text);

// Appends whole lines to a file; a line torn off at its end (power loss) gets its line end first, so that it does not
// swallow the next one. False when the file cannot be written in full.
bool AppendLines(const std::string& path, const std::string& lines);

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_TEXT_H
