#ifndef TRON_VISION_MODEL_CHECK_H
#define TRON_VISION_MODEL_CHECK_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "tron_vision/npu_model.h"

namespace tron_vision {

// Input of the vendor's detection models of the Tron: portrait, NHWC. Own models may also take it landscape.
constexpr uint32_t kModelWidth = 480;
constexpr uint32_t kModelHeight = 640;
// Box side as a distribution over this many bins per side, 4 sides.
constexpr uint32_t kBoxBins = 16;

enum class Head {
  // YOLOv8 export of the vendor: box [1,64,h,w] as 16 bins per side, classes [1,n,h,w], score sum [1,1,h,w].
  kBins,
  // YOLOX export with split outputs: box [1,4,h,w] as offset of the cell and log size, objectness [1,1,h,w] and
  // classes [1,n,h,w], the last two already through the sigmoid; the score is objectness times class.
  kYolox,
};

// One output scale: indices of its box, class and score tensors (score sum or objectness, see Head).
struct Branch {
  size_t box = 0;
  size_t cls = 0;
  size_t sum = 0;
  uint32_t height = 0;
  uint32_t width = 0;
  uint32_t stride = 0;
};

struct ModelLayout {
  Head head = Head::kBins;
  // Input size in pixels.
  uint32_t width = kModelWidth;
  uint32_t height = kModelHeight;
  uint32_t classes = 0;
  std::vector<Branch> branches;
};

// Accepts 1 input [1,640,480,3] or [1,480,640,3] NHWC 8 bit and 3 scales (stride 8, 16, 32) of one of the heads, all
// NCHW int8 quantized, with n equal to the class list. The reason names the first mismatch.
bool CheckModel(const std::vector<TensorInfo>& inputs, const std::vector<TensorInfo>& outputs, size_t class_names,
                ModelLayout& layout, std::string& reason);

// One class name per line, trimmed; empty lines are skipped. Fails on a missing file or more than 1000 lines.
bool ReadClassList(const std::string& path, std::vector<std::string>& names, std::string& error);

}  // namespace tron_vision

#endif  // TRON_VISION_MODEL_CHECK_H
