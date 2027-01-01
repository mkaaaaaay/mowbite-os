#include "mowbite_net/seal.h"

#include <openssl/evp.h>
#include <openssl/rand.h>

#include <algorithm>
#include <memory>
#include <stdexcept>

namespace mowbite_net {

namespace {

using Context = std::unique_ptr<EVP_CIPHER_CTX, decltype(&EVP_CIPHER_CTX_free)>;

const unsigned char* In(const std::string& s) {
  return reinterpret_cast<const unsigned char*>(s.data());
}

unsigned char* Out(std::string& s, size_t at) {
  return reinterpret_cast<unsigned char*>(s.data()) + at;
}

}  // namespace

std::string RandomBytes(size_t n) {
  std::string bytes(n, '\0');
  if (RAND_bytes(Out(bytes, 0), static_cast<int>(n)) != 1) throw std::runtime_error("no random source");
  return bytes;
}

std::string Seal(const std::string& key, const std::string& text) {
  if (key.size() != kKeyBytes) throw std::invalid_argument("a key of another length");
  const Context c(EVP_CIPHER_CTX_new(), EVP_CIPHER_CTX_free);
  std::string box = RandomBytes(kNonceBytes);
  box.resize(kNonceBytes + text.size() + kTagBytes);
  int n = 0, last = 0;
  if (!c || EVP_EncryptInit_ex(c.get(), EVP_aes_256_gcm(), nullptr, In(key), In(box)) != 1 ||
      EVP_EncryptUpdate(c.get(), Out(box, kNonceBytes), &n, In(text), static_cast<int>(text.size())) != 1 ||
      EVP_EncryptFinal_ex(c.get(), Out(box, kNonceBytes + n), &last) != 1 ||
      EVP_CIPHER_CTX_ctrl(c.get(), EVP_CTRL_GCM_GET_TAG, static_cast<int>(kTagBytes),
                          Out(box, kNonceBytes + text.size())) != 1) {
    throw std::runtime_error("the seal failed");
  }
  return box;
}

std::optional<std::string> Unseal(const std::string& key, const std::string& box) {
  if (key.size() != kKeyBytes || box.size() < kNonceBytes + kTagBytes) return std::nullopt;
  const size_t size = box.size() - kNonceBytes - kTagBytes;
  const Context c(EVP_CIPHER_CTX_new(), EVP_CIPHER_CTX_free);
  std::string text(size, '\0');
  std::string tag = box.substr(kNonceBytes + size);
  int n = 0, last = 0;
  if (!c || EVP_DecryptInit_ex(c.get(), EVP_aes_256_gcm(), nullptr, In(key), In(box)) != 1 ||
      EVP_DecryptUpdate(c.get(), Out(text, 0), &n, In(box) + kNonceBytes, static_cast<int>(size)) != 1 ||
      EVP_CIPHER_CTX_ctrl(c.get(), EVP_CTRL_GCM_SET_TAG, static_cast<int>(kTagBytes), Out(tag, 0)) != 1 ||
      EVP_DecryptFinal_ex(c.get(), Out(text, n), &last) != 1) {
    return std::nullopt;
  }
  return text;
}

std::string Base64(const std::string& bytes) {
  std::string text((bytes.size() + 2) / 3 * 4 + 1, '\0');
  text.resize(static_cast<size_t>(EVP_EncodeBlock(Out(text, 0), In(bytes), static_cast<int>(bytes.size()))));
  return text;
}

std::optional<std::string> FromBase64(const std::string& text) {
  if (text.empty() || text.size() % 4 != 0) return std::nullopt;
  std::string bytes(text.size() / 4 * 3, '\0');
  if (EVP_DecodeBlock(Out(bytes, 0), In(text), static_cast<int>(text.size())) < 0) return std::nullopt;
  const size_t padding = text[text.size() - 2] == '=' ? 2 : text.back() == '=' ? 1 : 0;
  bytes.resize(bytes.size() - padding);
  // A text with blanks around it or bits left over is none of Base64.
  if (Base64(bytes) != text) return std::nullopt;
  return bytes;
}

std::string RandomName(size_t n) {
  std::string name = Base64(RandomBytes(n));
  name.erase(std::find(name.begin(), name.end(), '='), name.end());
  std::replace(name.begin(), name.end(), '+', '-');
  std::replace(name.begin(), name.end(), '/', '_');
  return name;
}

}  // namespace mowbite_net
