// CRC-16/CCITT-FALSE (spec 14.1). Bitwise: no table, so no RAM or flash cost.
#include "romi_fw/messages.h"

namespace romi_fw {

uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc) {
  for (size_t i = 0; i < len; ++i) {
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ kCrcPoly)
                            : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

}  // namespace romi_fw
