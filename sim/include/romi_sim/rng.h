// Small deterministic PRNG (xorshift64*). The standard <random> distributions
// are implementation-defined, so noise would differ between libc++ (macOS) and
// libstdc++ (Linux); this one gives identical sequences everywhere.
#ifndef ROMI_SIM_RNG_H
#define ROMI_SIM_RNG_H

#include <stdint.h>

#include <cmath>

namespace romi_sim {

class Rng {
 public:
  explicit Rng(uint64_t seed = 1) { reseed(seed); }

  void reseed(uint64_t seed) {
    state_ = seed * 0x9E3779B97F4A7C15ULL + 0x1234567ULL;
    if (state_ == 0) state_ = 0x2545F4914F6CDD1DULL;
    have_spare_ = false;
  }

  uint64_t next_u64() {
    uint64_t x = state_;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    state_ = x;
    return x * 0x2545F4914F6CDD1DULL;
  }

  // Uniform in [0, 1).
  double uniform() { return (next_u64() >> 11) * (1.0 / 9007199254740992.0); }

  // Standard normal (Box-Muller, with the spare value cached).
  double normal() {
    if (have_spare_) {
      have_spare_ = false;
      return spare_;
    }
    double u1 = uniform();
    if (u1 < 1e-300) u1 = 1e-300;
    const double u2 = uniform();
    const double r = std::sqrt(-2.0 * std::log(u1));
    const double a = 6.283185307179586 * u2;
    spare_ = r * std::sin(a);
    have_spare_ = true;
    return r * std::cos(a);
  }

 private:
  uint64_t state_;
  bool have_spare_;
  double spare_;
};

}  // namespace romi_sim

#endif  // ROMI_SIM_RNG_H
