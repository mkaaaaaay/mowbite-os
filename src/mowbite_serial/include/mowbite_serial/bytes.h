#ifndef MOWBITE_SERIAL_BYTES_H
#define MOWBITE_SERIAL_BYTES_H

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

namespace mowbite_serial {

// The unsigned value of sizeof(T) bytes at data, low byte first (Le) or high byte first (Be).
template <typename T>
T GetLe(const uint8_t* data) {
  static_assert(std::is_unsigned<T>::value, "unsigned types only");
  T value = 0;
  for (size_t i = sizeof(T); i > 0; i--) value = static_cast<T>((value << 8) | data[i - 1]);
  return value;
}

template <typename T>
T GetBe(const uint8_t* data) {
  static_assert(std::is_unsigned<T>::value, "unsigned types only");
  T value = 0;
  for (size_t i = 0; i < sizeof(T); i++) value = static_cast<T>((value << 8) | data[i]);
  return value;
}

template <typename T>
void PutLe(std::vector<uint8_t>& out, T value) {
  static_assert(std::is_unsigned<T>::value, "unsigned types only");
  for (size_t i = 0; i < sizeof(T); i++) out.push_back(static_cast<uint8_t>((value >> (8 * i)) & 0xFF));
}

template <typename T>
void PutBe(std::vector<uint8_t>& out, T value) {
  static_assert(std::is_unsigned<T>::value, "unsigned types only");
  for (size_t i = sizeof(T); i > 0; i--) out.push_back(static_cast<uint8_t>((value >> (8 * (i - 1))) & 0xFF));
}

// The same bits as another type of the same size (IEEE 754 floats over the line).
template <typename To, typename From>
To BitsAs(From value) {
  static_assert(sizeof(To) == sizeof(From), "same size only");
  To out;
  std::memcpy(&out, &value, sizeof(out));
  return out;
}

// Reads little-endian fields one after another. Has asks before a field that may be missing: once one is, every
// later one counts as missing too.
class LeReader {
 public:
  LeReader(const std::vector<uint8_t>& bytes, size_t at) : bytes_(bytes), at_(at) {}

  bool Has(size_t size) {
    if (bytes_.size() - at_ < size) short_ = true;
    return !short_;
  }

  template <typename T>
  T Get() {
    const T value = GetLe<T>(bytes_.data() + at_);
    at_ += sizeof(T);
    return value;
  }

  float F32() {
    return BitsAs<float>(Get<uint32_t>());
  }

  double F64() {
    return BitsAs<double>(Get<uint64_t>());
  }

 private:
  const std::vector<uint8_t>& bytes_;
  size_t at_;
  bool short_ = false;
};

}  // namespace mowbite_serial

#endif
