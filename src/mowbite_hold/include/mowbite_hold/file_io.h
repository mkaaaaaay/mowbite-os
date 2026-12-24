#ifndef MOWBITE_HOLD_FILE_IO_H
#define MOWBITE_HOLD_FILE_IO_H

#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace mowbite_hold {

enum class FileRead { kMissing, kText, kTooLarge, kFailed };

// The whole file into text if it has at most max_bytes; kFailed with error when it cannot be opened or read.
FileRead ReadSmallFile(const std::string& path, size_t max_bytes, std::string* text, std::string* error);
// Whole or not at all: written next to it as <path>.tmp, synced, renamed over it, the folder synced.
bool WriteFileAtomic(const std::string& path, const std::string& text, std::string* error);
// As WriteFileAtomic, in a folder made when missing.
bool WriteFileSafely(const std::string& path, const std::string& text, std::string* error);
// As WriteFileSafely, readable and writable by the owner alone (0600), also when it was open to others before.
bool WriteFileOwnerOnly(const std::string& path, const std::string& text, std::string* error);
// Removes it and syncs the folder; a file that is not there counts as removed.
bool RemoveFileSynced(const std::string& path, std::string* error);
// One version of a file as stat tells it: another one once it was written again or replaced.
struct FileIdentity {
  dev_t dev = 0;
  ino_t ino = 0;
  off_t size = 0;
  int64_t mtime_s = 0;
  int64_t mtime_ns = 0;
  bool operator==(const FileIdentity& other) const {
    return dev == other.dev && ino == other.ino && size == other.size && mtime_s == other.mtime_s &&
           mtime_ns == other.mtime_ns;
  }
};
// Empty with the errno in error when path is not there (ENOENT) or cannot be looked at.
std::optional<FileIdentity> IdentityOf(const std::string& path, int* error);
// The text of an errno value, safe from any thread.
std::string ErrorText(int error);

}  // namespace mowbite_hold

#endif  // MOWBITE_HOLD_FILE_IO_H
