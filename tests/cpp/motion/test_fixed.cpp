// Fixed-point helpers of the motion engine (ticket 018): range, rounding,
// saturation and the trig table accuracy against double.
#include <math.h>
#include <stdint.h>

#include "doctest/doctest.h"
#include "motion/fixed.h"

using namespace romi_fw::motion;

namespace {
// Small deterministic generator (no <random> dependence on the build).
uint32_t rng_state = 12345;
uint32_t rnd() {
  rng_state = rng_state * 1664525u + 1013904223u;
  return rng_state;
}
}  // namespace

TEST_CASE("fixed: mulshr matches an exact 64-bit reference") {
  for (int i = 0; i < 20000; ++i) {
    const int32_t a = (int32_t)rnd() >> (rnd() % 20);
    const int32_t b = (int32_t)rnd() >> (rnd() % 20);
    const uint8_t sh = (uint8_t)(rnd() % 40);
    const __int128 prod = (__int128)a * b;
    __int128 mag = prod < 0 ? -prod : prod;
    if (sh) mag += ((__int128)1 << (sh - 1));    // round half away from zero
    mag >>= sh;
    __int128 want = prod < 0 ? -mag : mag;
    if (want > INT32_MAX) want = INT32_MAX;
    if (want < INT32_MIN) want = INT32_MIN;
    REQUIRE(mulshr(a, b, sh) == (int32_t)want);
  }
}

TEST_CASE("fixed: mulshr rounding and saturation") {
  CHECK(mulshr(3, 1, 1) == 2);      // 1.5 -> 2
  CHECK(mulshr(-3, 1, 1) == -2);    // -1.5 -> -2 (half away from zero)
  CHECK(mulshr(5, 1, 2) == 1);      // 1.25 -> 1
  CHECK(mulshr(-5, 1, 2) == -1);
  CHECK(mulshr(INT32_MAX, INT32_MAX, 0) == INT32_MAX);
  CHECK(mulshr(INT32_MAX, INT32_MIN, 0) == INT32_MIN);
  CHECK(mulshr(INT32_MIN, INT32_MIN, 0) == INT32_MAX);
  CHECK(mulshr(INT32_MAX, INT32_MAX, 62) == 1);   // 2^62 / 2^62
  CHECK(mulshr(1, 1, 63) == 0);
  CHECK(mulshr(0, 12345, 5) == 0);
}

TEST_CASE("fixed: muldiv matches an exact reference and saturates") {
  for (int i = 0; i < 20000; ++i) {
    const uint32_t a = rnd() >> (rnd() % 24);
    const uint32_t b = rnd() >> (rnd() % 24);
    const uint32_t c = (rnd() >> (rnd() % 28)) | 1;
    const unsigned __int128 want = ((unsigned __int128)a * b) / c;
    const uint32_t got = muldiv(a, b, c);
    if (want > 0xFFFFFFFFu) {
      REQUIRE(got == 0xFFFFFFFFu);
    } else {
      REQUIRE(got == (uint32_t)want);
    }
  }
  CHECK(muldiv(5, 5, 0) == 0xFFFFFFFFu);
  CHECK(muldiv(0xFFFFFFFFu, 0xFFFFFFFFu, 1) == 0xFFFFFFFFu);
  CHECK(muldiv(0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu) == 0xFFFFFFFFu);
  CHECK(muldiv(7, 3, 2) == 10);
}

TEST_CASE("fixed: isqrt32 is the floor of the square root") {
  for (uint32_t x : {0u, 1u, 2u, 3u, 4u, 15u, 16u, 17u, 1000000u, 0xFFFFFFFFu,
                     0x7FFFFFFFu, 4294836225u /* 65535^2 */}) {
    const uint32_t r = isqrt32(x);
    CHECK((uint64_t)r * r <= x);
    CHECK((uint64_t)(r + 1) * (r + 1) > x);
  }
  for (int i = 0; i < 5000; ++i) {
    const uint32_t x = rnd();
    const uint32_t r = isqrt32(x);
    REQUIRE((uint64_t)r * r <= x);
    REQUIRE((uint64_t)(r + 1) * (r + 1) > x);
  }
}

TEST_CASE("fixed: sin/cos table within 7e-5 of double over the full circle") {
  double worst = 0;
  for (int32_t a = -720000000L; a <= 720000000L; a += 12345) {
    const double rad = (double)a * 1e-6 * M_PI / 180.0;
    const double es = fabs(sin_q15(a) / 32768.0 - sin(rad));
    const double ec = fabs(cos_q15(a) / 32768.0 - cos(rad));
    if (es > worst) worst = es;
    if (ec > worst) worst = ec;
  }
  CHECK(worst < 7e-5);   // interpolation 3.8e-5 + table rounding 1.5e-5
  CHECK(sin_q15(0) == 0);
  CHECK(sin_q15(90000000L) == 32768);
  CHECK(cos_q15(0) == 32768);
  CHECK(sin_q15(180000000L) == 0);
  CHECK(sin_q15(270000000L) == -32768);
  CHECK(sin_q15(-90000000L) == -32768);
  CHECK(sin_q15(2147483647L) == sin_q15(2147483647L % 360000000L));   // wraps
}

TEST_CASE("fixed: velocity unit conversions round and saturate") {
  CHECK(vq_to_i16(VQ(100.0)) == 100);
  CHECK(vq_to_i16(VQ(-100.0)) == -100);
  CHECK(vq_to_i16(VQ(0.4)) == 0);
  CHECK(vq_to_i16(VQ(0.6)) == 1);
  CHECK(vq_to_i16(VQ(-0.6)) == -1);
  CHECK(vq_to_i16(2000000000) == 32767);
  CHECK(vq_to_i16(-2000000000) == -32768);
  CHECK(vq_from_mmps(32767) == 32767L * 4096);
}
