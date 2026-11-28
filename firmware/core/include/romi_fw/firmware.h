// romi_fw/firmware.h -- the facade: the whole firmware core behind two calls.
//
// CONTRACT FILE (sprint 001, ticket 001). The PUBLIC API below is frozen.
// Ticket 011 owns firmware.cpp and sized kStorageBytes for the integrated
// objects (that is not an API change).
//
//   Firmware fw(hal);   // Hal outlives the Firmware
//   fw.begin();         // once: announce on both ports, start calibration
//   for (;;) fw.step(); // one polling iteration; never blocks
//
// The Arduino sketch (ticket 010) and the simulated robot (ticket 005) call
// only these. src/firmware.cpp (ticket 011) wires codec + MotionCore + LinkCore.
//
// No heap. The sub-module objects (motion, link, two stream parsers, one shared
// tx scratch buffer) live in `storage_`, constructed in place by firmware.cpp,
// which static_asserts that they fit.
//
// Portable C++11, no Arduino includes, -fno-exceptions -fno-rtti.
#ifndef ROMI_FW_FIRMWARE_H
#define ROMI_FW_FIRMWARE_H

#include <stddef.h>
#include <stdint.h>

#include "romi_fw/hal.h"

namespace romi_fw {

class Firmware {
 public:
  // Bytes reserved for the implementation object (see firmware.cpp).
  // Sized for the objects in firmware.cpp (a static_assert there checks it).
  // The 8-bit AVR has 2-byte pointers and smaller objects than a 64-bit host.
#if defined(__AVR__)
  static const size_t kStorageBytes = 712;   // measured by bisection on the 32U4 build
#else
  static const size_t kStorageBytes = 1024;
#endif

  explicit Firmware(Hal& hal);
  ~Firmware();

  // Call once after construction, before the first step().
  void begin();

  // One polling iteration: read the Hal, feed both ports through their stream
  // parsers into the link layer, step motion, write motor outputs, step the
  // link layer, flush output. Non-blocking.
  void step();

  Hal& hal() { return hal_; }

 private:
  Firmware(const Firmware&);              // not copyable
  Firmware& operator=(const Firmware&);   // not assignable

  Hal& hal_;
  bool started_;
  alignas(8) unsigned char storage_[kStorageBytes];
};

}  // namespace romi_fw

#endif  // ROMI_FW_FIRMWARE_H
