#include "motion/fixed.h"

#ifdef __AVR__
#include <avr/pgmspace.h>
#define ROMI_PROGMEM PROGMEM
#define ROMI_READ_U16(p) pgm_read_word(p)
#else
#define ROMI_PROGMEM
#define ROMI_READ_U16(p) (*(p))
#endif

namespace romi_fw {
namespace motion {

namespace {

// 64-bit product of two uint32 as (hi, lo) from four 16x16 products.
uint32_t mul64(uint32_t a, uint32_t b, uint32_t* hi) {
  const uint16_t al = static_cast<uint16_t>(a), ah = static_cast<uint16_t>(a >> 16);
  const uint16_t bl = static_cast<uint16_t>(b), bh = static_cast<uint16_t>(b >> 16);
  const uint32_t p0 = static_cast<uint32_t>(al) * bl;
  const uint32_t p1 = static_cast<uint32_t>(al) * bh;
  const uint32_t p2 = static_cast<uint32_t>(ah) * bl;
  const uint32_t p3 = static_cast<uint32_t>(ah) * bh;
  const uint32_t mid = (p0 >> 16) + (p1 & 0xFFFFu) + (p2 & 0xFFFFu);
  *hi = p3 + (p1 >> 16) + (p2 >> 16) + (mid >> 16);
  return (p0 & 0xFFFFu) | (mid << 16);
}

}  // namespace

int32_t mulshr(int32_t a, int32_t b, uint8_t sh) {
  const bool neg = (a < 0) != (b < 0);
  const uint32_t ua = a < 0 ? 0u - static_cast<uint32_t>(a) : static_cast<uint32_t>(a);
  const uint32_t ub = b < 0 ? 0u - static_cast<uint32_t>(b) : static_cast<uint32_t>(b);
  uint32_t hi;
  uint32_t lo = mul64(ua, ub, &hi);
  if (sh > 0) {                       // round half up on the magnitude
    const uint8_t h = static_cast<uint8_t>(sh - 1);
    if (h < 32) {
      const uint32_t add = 1UL << h;
      lo += add;
      if (lo < add) ++hi;
    } else {
      hi += 1UL << (h - 32);
    }
  }
  uint32_t r;
  bool ovf;
  if (sh == 0) {
    r = lo;
    ovf = hi != 0;
  } else if (sh < 32) {
    r = (lo >> sh) | (hi << (32 - sh));
    ovf = (hi >> sh) != 0;
  } else {
    r = hi >> (sh - 32);
    ovf = false;
  }
  if (neg) {
    if (ovf || r > 0x80000000UL) return INT32_MIN;
    return static_cast<int32_t>(0u - r);
  }
  if (ovf || r > 0x7FFFFFFFUL) return INT32_MAX;
  return static_cast<int32_t>(r);
}

uint32_t muldiv(uint32_t a, uint32_t b, uint32_t c) {
  if (c == 0) return 0xFFFFFFFFUL;
  uint32_t rem;
  uint32_t lo = mul64(a, b, &rem);
  if (rem >= c) return 0xFFFFFFFFUL;   // quotient does not fit
  uint32_t q = 0;
  for (uint8_t i = 0; i < 32; ++i) {   // restoring division of (rem:lo) by c
    const bool carry = (rem >> 31) != 0;
    rem = (rem << 1) | (lo >> 31);
    lo <<= 1;
    q <<= 1;
    if (carry || rem >= c) {
      rem -= c;
      q |= 1;
    }
  }
  return q;
}

uint16_t isqrt32(uint32_t x) {
  uint32_t r = 0, bit = 1UL << 30;
  while (bit > x) bit >>= 2;
  while (bit) {
    if (x >= r + bit) {
      x -= r + bit;
      r = (r >> 1) + bit;
    } else {
      r >>= 1;
    }
    bit >>= 2;
  }
  return static_cast<uint16_t>(r);
}

namespace {

// round(sin(i degrees) * 32768), i = 0..90.
const uint16_t kSin[91] ROMI_PROGMEM = {
    0, 572, 1144, 1715, 2286, 2856, 3425, 3993, 4560, 5126,
    5690, 6252, 6813, 7371, 7927, 8481, 9032, 9580, 10126, 10668,
    11207, 11743, 12275, 12803, 13328, 13848, 14365, 14876, 15384, 15886,
    16384, 16877, 17364, 17847, 18324, 18795, 19261, 19720, 20174, 20622,
    21063, 21498, 21926, 22348, 22763, 23170, 23571, 23965, 24351, 24730,
    25102, 25466, 25822, 26170, 26510, 26842, 27166, 27482, 27789, 28088,
    28378, 28660, 28932, 29197, 29452, 29698, 29935, 30163, 30382, 30592,
    30792, 30983, 31164, 31336, 31499, 31651, 31795, 31928, 32052, 32166,
    32270, 32365, 32449, 32524, 32588, 32643, 32688, 32723, 32748, 32763,
    32768};

const int32_t kQuadrant = 90000000L;   // micro-degrees

int32_t sin90(int32_t x) {   // x in [0, 90 deg] udeg
  const int32_t idx = x / 1000000L;
  if (idx >= 90) return 32768;
  const int32_t f = x % 1000000L;
  const int32_t t0 = static_cast<int32_t>(ROMI_READ_U16(&kSin[idx]));
  const int32_t t1 = static_cast<int32_t>(ROMI_READ_U16(&kSin[idx + 1]));
  return t0 + ((t1 - t0) * f + 500000L) / 1000000L;
}

}  // namespace

int32_t sin_q15(int32_t angle_udeg) {
  int32_t a = angle_udeg % 360000000L;
  if (a < 0) a += 360000000L;
  const int32_t q = a / kQuadrant;
  const int32_t r = a % kQuadrant;
  const int32_t v = sin90((q & 1) ? kQuadrant - r : r);
  return q >= 2 ? -v : v;
}

}  // namespace motion
}  // namespace romi_fw
