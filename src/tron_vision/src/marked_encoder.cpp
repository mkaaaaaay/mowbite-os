#include "tron_vision/marked_encoder.h"

#include <cstdio>
#include <fstream>
#include <utility>

#include "tron_vision/text_file.h"

namespace tron_vision {

MarkedEncoder::MarkedEncoder(std::unique_ptr<H264Encoder> encoder, std::string marker, std::string boot_id_file)
    : encoder_(std::move(encoder)), marker_(std::move(marker)), boot_(FirstLine(boot_id_file)) {
  MarkOfBoot(FirstLine(marker_), boot_, hung_);
}

// Not synced: it only has to outlive the process.
void MarkedEncoder::Mark(const char* call) const {
  std::ofstream(marker_, std::ios::trunc) << boot_ << ' ' << call << '\n';
}

void MarkedEncoder::Returned() const {
  std::remove(marker_.c_str());
}

bool MarkedEncoder::Probe(std::string& error) {
  // It is there; Open() tells what is wrong with it.
  if (!hung_.empty()) return true;
  Mark("probe");
  const bool ok = encoder_->Probe(error);
  Returned();
  return ok;
}

bool MarkedEncoder::Open(const EncoderSettings& settings, std::string& error) {
  if (!hung_.empty()) {
    error = "the encoder did not return earlier in this boot: " + hung_ + "; off until the mower restarts";
    return false;
  }
  first_ = true;
  Mark("open");
  const bool ok = encoder_->Open(settings, error);
  Returned();
  return ok;
}

void MarkedEncoder::Close() {
  if (!hung_.empty()) return;
  Mark("close");
  encoder_->Close();
  Returned();
}

bool MarkedEncoder::Header(std::vector<uint8_t>& header, std::string& error) {
  Mark("header");
  const bool ok = encoder_->Header(header, error);
  Returned();
  return ok;
}

bool MarkedEncoder::Encode(const CapturedFrame& frame, const uint8_t*& data, size_t& size, std::string& error) {
  const bool first = std::exchange(first_, false);
  if (first) Mark("first frame");
  const bool ok = encoder_->Encode(frame, data, size, error);
  if (first) Returned();
  return ok;
}

}  // namespace tron_vision
