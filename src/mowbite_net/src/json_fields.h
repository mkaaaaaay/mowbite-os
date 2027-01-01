#ifndef MOWBITE_NET_JSON_FIELDS_H
#define MOWBITE_NET_JSON_FIELDS_H

#include <cstdint>
#include <string>

#include "mowbite_net/notify_config.h"

namespace mowbite_net {

// The value of key, null where object is none or lacks it.
inline json Get(const json& object, const char* key) {
  return object.is_object() ? object.value(key, json()) : json();
}

// The text of key, empty for anything else.
inline std::string Text(const json& object, const char* key) {
  const json value = Get(object, key);
  return value.is_string() ? value.get<std::string>() : "";
}

// The whole number of key, 0 for anything else.
inline int64_t Whole(const json& object, const char* key) {
  const json value = Get(object, key);
  return value.is_number_integer() ? value.get<int64_t>() : 0;
}

}  // namespace mowbite_net

#endif  // MOWBITE_NET_JSON_FIELDS_H
