// STUB facade (ticket 001). Does nothing, so that the simulated robot and the
// AVR size check can link before the real core exists. Ticket 011 replaces
// this file with the real wiring (see include/romi_fw/firmware.h).
#include "romi_fw/firmware.h"

namespace romi_fw {

Firmware::Firmware(Hal& hal) : hal_(hal), started_(false) {
  for (size_t i = 0; i < kStorageBytes; ++i) storage_[i] = 0;
}

Firmware::~Firmware() {}

void Firmware::begin() { started_ = true; }

void Firmware::step() {}

}  // namespace romi_fw
