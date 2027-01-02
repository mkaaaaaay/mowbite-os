#ifndef TRON_VISION_MARKED_ENCODER_H
#define TRON_VISION_MARKED_ENCODER_H

#include <memory>
#include <string>
#include <vector>

#include "tron_vision/h264_encoder.h"

namespace tron_vision {

// An encoder whose calls may hang in the driver until the watch ends the process: the file `marker` names the one that
// runs. A process of the same boot that finds it opens the encoder no more, so that its camera runs on without the
// stream. Of the frames only the first after Open() is marked: an encoder that hangs for good hangs there again.
class MarkedEncoder : public H264Encoder {
 public:
  MarkedEncoder(std::unique_ptr<H264Encoder> encoder, std::string marker, std::string boot_id_file);

  bool Probe(std::string& error) override;
  bool Open(const EncoderSettings& settings, std::string& error) override;
  void Close() override;
  bool Header(std::vector<uint8_t>& header, std::string& error) override;
  bool Encode(const CapturedFrame& frame, const uint8_t*& data, size_t& size, std::string& error) override;

 private:
  void Mark(const char* call) const;
  void Returned() const;

  std::unique_ptr<H264Encoder> encoder_;
  std::string marker_;
  std::string boot_;
  // The call that did not return earlier in this boot, empty without one.
  std::string hung_;
  bool first_ = true;
};

}  // namespace tron_vision

#endif  // TRON_VISION_MARKED_ENCODER_H
