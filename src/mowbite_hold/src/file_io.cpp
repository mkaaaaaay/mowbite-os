#include "mowbite_hold/file_io.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <system_error>

namespace mowbite_hold {

namespace {

std::string Folder(const std::string& path) {
  const size_t slash = path.rfind('/');
  if (slash == std::string::npos) return ".";
  return slash == 0 ? "/" : path.substr(0, slash);
}

void SyncFolder(const std::string& path) {
  const int fd = ::open(Folder(path).c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (fd < 0) return;
  ::fsync(fd);
  ::close(fd);
}

}  // namespace

std::string ErrorText(int error) {
  char text[128];
  // The GNU strerror_r gives the text, in text or a static string.
  return strerror_r(error, text, sizeof(text));
}

FileRead ReadSmallFile(const std::string& path, size_t max_bytes, std::string* text, std::string* error) {
  text->clear();
  const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd < 0) {
    if (errno == ENOENT) return FileRead::kMissing;
    *error = "cannot open " + path + ": " + ErrorText(errno);
    return FileRead::kFailed;
  }
  char buffer[512];
  while (text->size() <= max_bytes) {
    const ssize_t n = ::read(fd, buffer, sizeof(buffer));
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) {
      *error = "cannot read " + path + ": " + ErrorText(errno);
      ::close(fd);
      return FileRead::kFailed;
    }
    if (n == 0) break;
    text->append(buffer, static_cast<size_t>(n));
  }
  ::close(fd);
  return text->size() > max_bytes ? FileRead::kTooLarge : FileRead::kText;
}

namespace {

bool WriteAtomic(const std::string& path, const std::string& text, std::string* error, mode_t mode) {
  const std::string temp = path + ".tmp";
  const int fd = ::open(temp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, mode);
  if (fd < 0) {
    *error = "cannot write " + temp + ": " + ErrorText(errno);
    return false;
  }
  size_t done = 0;
  while (done < text.size()) {
    const ssize_t n = ::write(fd, text.data() + done, text.size() - done);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) {
      *error = "cannot write " + temp + ": " + ErrorText(errno);
      ::close(fd);
      ::unlink(temp.c_str());
      return false;
    }
    done += static_cast<size_t>(n);
  }
  const bool synced = ::fsync(fd) == 0;
  ::close(fd);
  if (!synced) {
    *error = "cannot sync " + temp + ": " + ErrorText(errno);
    ::unlink(temp.c_str());
    return false;
  }
  if (std::rename(temp.c_str(), path.c_str()) != 0) {
    *error = "cannot replace " + path + ": " + ErrorText(errno);
    ::unlink(temp.c_str());
    return false;
  }
  SyncFolder(path);
  return true;
}

bool MakeFolder(const std::string& path, std::string* error) {
  std::error_code ec;
  std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
  if (ec) *error = "cannot create the folder of " + path + ": " + ec.message();
  return !ec;
}

}  // namespace

bool WriteFileAtomic(const std::string& path, const std::string& text, std::string* error) {
  return WriteAtomic(path, text, error, 0644);
}

bool WriteFileOwnerOnly(const std::string& path, const std::string& text, std::string* error) {
  if (!MakeFolder(path, error)) return false;
  // A temp file left over keeps its mode under O_TRUNC.
  ::unlink((path + ".tmp").c_str());
  return WriteAtomic(path, text, error, 0600);
}

bool WriteFileSafely(const std::string& path, const std::string& text, std::string* error) {
  return MakeFolder(path, error) && WriteAtomic(path, text, error, 0644);
}

bool RemoveFileSynced(const std::string& path, std::string* error) {
  if (::unlink(path.c_str()) != 0 && errno != ENOENT) {
    *error = "cannot remove " + path + ": " + ErrorText(errno);
    return false;
  }
  SyncFolder(path);
  return true;
}

std::optional<FileIdentity> IdentityOf(const std::string& path, int* error) {
  struct stat st {};
  if (::stat(path.c_str(), &st) != 0) {
    *error = errno;
    return std::nullopt;
  }
  return FileIdentity{st.st_dev, st.st_ino, st.st_size, static_cast<int64_t>(st.st_mtim.tv_sec),
                      static_cast<int64_t>(st.st_mtim.tv_nsec)};
}

}  // namespace mowbite_hold
