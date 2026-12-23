#ifndef TRON_VISION_TEST_UTIL_H
#define TRON_VISION_TEST_UTIL_H

#include <dlfcn.h>
#include <unistd.h>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "tron_vision/frame_convert.h"

namespace tron_vision::test {

// Directory removed with everything in it at the end of the test; in memory where it can be: a busy disk holds each
// fsync for tenths of a second, and some tests measure time.
class TempDir {
 public:
  TempDir() {
    const std::filesystem::path memory = "/dev/shm";
    const bool usable = access(memory.c_str(), W_OK) == 0;
    std::string pattern = ((usable ? memory : std::filesystem::temp_directory_path()) / "tron_vision_XXXXXX").string();
    path_ = mkdtemp(pattern.data()) != nullptr ? pattern : "";
  }
  ~TempDir() {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;

  const std::string& Path() const {
    return path_;
  }
  std::string Write(const std::string& name, const std::string& text) const {
    const std::string file = path_ + "/" + name;
    std::ofstream(file) << text;
    return file;
  }

 private:
  std::string path_;
};

// Uniform NV12 frame.
struct Nv12Frame {
  Nv12Frame(uint32_t w, uint32_t h, uint8_t y, uint8_t u, uint8_t v) : width(w), height(h) {
    data.assign(static_cast<size_t>(w) * h, y);
    for (size_t i = 0; i < static_cast<size_t>(w) * h / 2; i += 2) {
      data.push_back(u);
      data.push_back(v);
    }
  }
  uint32_t width;
  uint32_t height;
  std::vector<uint8_t> data;
};

inline Nv12View View(const Nv12Frame& f) {
  Nv12View v;
  v.y = f.data.data();
  v.uv = f.data.data() + static_cast<size_t>(f.width) * f.height;
  v.width = f.width;
  v.height = f.height;
  v.stride = f.width;
  return v;
}

inline std::string Lines(size_t n) {
  std::string s;
  for (size_t i = 0; i < n; i++) s += "class" + std::to_string(i) + "\n";
  return s;
}

#ifdef FAKE_NPU_LIB
// Test hooks of the stand-in NPU library, from the same handle the model uses; null while it is not loaded.
template <typename Fn>
Fn Hook(const char* name) {
  void* lib = dlopen(FAKE_NPU_LIB, RTLD_NOW | RTLD_NOLOAD);
  Fn fn = lib != nullptr ? reinterpret_cast<Fn>(dlsym(lib, name)) : nullptr;
  if (lib != nullptr) dlclose(lib);
  return fn;
}
#endif

}  // namespace tron_vision::test

#endif  // TRON_VISION_TEST_UTIL_H
