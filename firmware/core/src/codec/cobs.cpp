// Consistent Overhead Byte Stuffing, no delimiter. Mirrors romi_proto/cobs.py.
#include "romi_fw/messages.h"

namespace romi_fw {

size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out, size_t cap) {
  if (cap == 0) return 0;
  size_t code_pos = 0;   // where the current block's code byte goes
  size_t w = 1;          // next write position
  uint8_t code = 1;
  for (size_t i = 0; i < len; ++i) {
    if (in[i] == 0) {
      out[code_pos] = code;
      code_pos = w;
      if (w >= cap) return 0;
      ++w;
      code = 1;
    } else {
      if (w >= cap) return 0;
      out[w++] = in[i];
      if (++code == 255) {
        out[code_pos] = code;
        code_pos = w;
        if (w >= cap) return 0;
        ++w;
        code = 1;
      }
    }
  }
  out[code_pos] = code;
  return w;
}

size_t cobs_decode(const uint8_t* in, size_t len, uint8_t* out, size_t cap) {
  if (len == 0) return 0;
  size_t i = 0;
  size_t w = 0;
  while (i < len) {
    const uint8_t code = in[i];
    if (code == 0) return 0;
    const size_t end = i + code;
    if (end > len) return 0;
    for (size_t j = i + 1; j < end; ++j) {
      if (in[j] == 0 || w >= cap) return 0;
      out[w++] = in[j];
    }
    i = end;
    if (code != 255 && i < len) {
      if (w >= cap) return 0;
      out[w++] = 0;
    }
  }
  return w;
}

}  // namespace romi_fw
