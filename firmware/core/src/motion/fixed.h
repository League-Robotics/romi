// Fixed-point helpers of the motion engine (ticket 018). No floating point
// anywhere in firmware/core: the 32U4 has no FPU and the soft-float library
// costs more flash than the whole budget leaves. These helpers are the same
// code on the host (simulation, tests) and on the AVR.
//
// Units used by the motion engine:
//   velocity   "vq"   mm/s * 4096 (Q12)        int32, +-32767 mm/s fits
//   distance          nm (exact: counts * count_len_nm)  int32
//   time              us                        int32 / uint32
//   angle             micro-degrees (udeg) per control step; pose heading is
//                     0.01 degree as on the wire
//   rates             "per 2^20 us" (~per second, 4.9% larger): a quantity
//                     that grows by `rate` units every 2^20 us; an increment
//                     over dt us is mulshr(rate, dt, 20)
//   gains             Qn constants built with Q() at compile time
//
// AVR note: int is 16 bit there. Every product below is done on int32_t /
// uint32_t operands explicitly; never write `a * b` on narrower types.
#ifndef ROMI_FW_MOTION_FIXED_H
#define ROMI_FW_MOTION_FIXED_H

#include <stdint.h>

namespace romi_fw {
namespace motion {

// Compile-time fixed-point constant: round(x * 2^bits). Only used in constant
// expressions (the compiler folds them; no float code reaches the AVR image).
constexpr int32_t Q(double x, int bits) {
  return static_cast<int32_t>(x * static_cast<double>(1UL << bits) + 0.5);
}

// Velocity unit.
static const int kVqBits = 12;
constexpr int32_t kVqOne = 1L << kVqBits;   // 1 mm/s
constexpr int32_t VQ(double mmps) { return Q(mmps, kVqBits); }
inline int32_t vq_from_mmps(int32_t mmps) { return mmps * kVqOne; }

// round(a * b / 2^sh) for sh in 0..63 with a 64-bit intermediate (no int64 on
// the AVR). Rounds half away from zero. Saturates to the int32 range.
int32_t mulshr(int32_t a, int32_t b, uint8_t sh);

// floor(a * b / c) with a 64-bit intermediate. Saturates to 0xFFFFFFFF
// (also for c == 0).
uint32_t muldiv(uint32_t a, uint32_t b, uint32_t c);

// floor(sqrt(x)).
uint16_t isqrt32(uint32_t x);

// sin() of an angle in micro-degrees, result Q15 (+-32768 = +-1.0). Quarter
// wave table (1 degree steps, flash) with linear interpolation: error below
// 7e-5 of full scale. angle_udeg may be any int32 (wrapped internally).
int32_t sin_q15(int32_t angle_udeg);
inline int32_t cos_q15(int32_t angle_udeg) {
  return sin_q15(angle_udeg + 90000000L);
}

inline int32_t abs32(int32_t v) { return v < 0 ? -v : v; }
inline int32_t clamp32(int32_t v, int32_t lo, int32_t hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// Round a vq velocity to mm/s, saturated to int16 (wire units).
inline int16_t vq_to_i16(int32_t v) {
  int32_t m = v >= 0 ? (v + kVqOne / 2) / kVqOne : -((-v + kVqOne / 2) / kVqOne);
  return static_cast<int16_t>(clamp32(m, -32768, 32767));
}

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_MOTION_FIXED_H
