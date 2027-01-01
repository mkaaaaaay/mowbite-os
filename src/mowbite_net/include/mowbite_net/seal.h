#ifndef MOWBITE_NET_SEAL_H
#define MOWBITE_NET_SEAL_H

#include <optional>
#include <string>

namespace mowbite_net {

constexpr size_t kKeyBytes = 32;
constexpr size_t kNonceBytes = 12;
constexpr size_t kTagBytes = 16;

// n bytes of the random source of the system; throws without it, so nothing goes out under a weak key.
std::string RandomBytes(size_t n);
// text under a key of kKeyBytes with AES-256-GCM: a fresh nonce, the ciphertext, the tag. Throws for another key.
std::string Seal(const std::string& key, const std::string& text);
// What Seal made; nothing when the key is another or a byte was changed.
std::optional<std::string> Unseal(const std::string& key, const std::string& box);

std::string Base64(const std::string& bytes);
// Nothing for what is no base64 with its padding.
std::optional<std::string> FromBase64(const std::string& text);
// n random bytes as letters, digits, - and _.
std::string RandomName(size_t n);

}  // namespace mowbite_net

#endif  // MOWBITE_NET_SEAL_H
