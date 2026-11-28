// StreamParser::feed (spec 14.1). Mirrors romi_proto/stream.py.
#include "romi_fw/messages.h"

namespace romi_fw {
namespace {

// True if buf[0..len) is exactly "HELLO" or starts with "DEVICE:".
bool is_text_line(const uint8_t* buf, size_t len) {
  static const char kHello[] = ROMI_FW_HELLO;
  static const char kDevice[] = ROMI_FW_DEVICE_PREFIX;
  const size_t hn = sizeof(kHello) - 1;
  const size_t dn = sizeof(kDevice) - 1;
  if (len == hn) {
    size_t i = 0;
    while (i < hn && buf[i] == static_cast<uint8_t>(kHello[i])) ++i;
    if (i == hn) return true;
  }
  if (len >= dn) {
    size_t i = 0;
    while (i < dn && buf[i] == static_cast<uint8_t>(kDevice[i])) ++i;
    if (i == dn) return true;
  }
  return false;
}

}  // namespace

ParseEvent StreamParser::feed(uint8_t byte) {
  if (byte == 0) {
    const size_t n = len_;
    const bool skip = discarding_ || n == 0;
    len_ = 0;
    discarding_ = false;
    if (skip) return PARSE_NONE;
    if (decode_frame(buf_, n, &msg_)) return PARSE_FRAME;
    ++crc_errors_;
    return PARSE_NONE;
  }
  if (discarding_) return PARSE_NONE;
  if (byte == '\n' && is_text_line(buf_, len_)) {
    buf_[len_] = 0;   // len_ <= kMaxTextLine, so the NUL fits
    len_ = 0;
    return PARSE_TEXT;
  }
  if (len_ >= kMaxTextLine) {
    len_ = 0;
    discarding_ = true;
    ++overruns_;
    return PARSE_NONE;
  }
  buf_[len_++] = byte;
  return PARSE_NONE;
}

}  // namespace romi_fw
