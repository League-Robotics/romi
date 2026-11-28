// romi_fw -- Romi 32U4 firmware sketch (spec 15.1). All behaviour lives in
// firmware/core (romi_fw::Firmware); this file only wires the 32U4 HAL to it.
//
// No heap use. Does not open or react to 1200 baud: the stock Caterina
// bootloader's 1200-baud-touch reset is all that exists.
#include "hal_romi32u4.h"
#include "romi_fw/firmware.h"

static romi_fw::HalRomi32U4 hal;
static romi_fw::Firmware fw(hal);

void setup() {
  hal.begin();
  fw.begin();
}

void loop() { fw.step(); }
