// Tiny in-test "firmwares" for the stepped simulator tests.
#ifndef ROMI_TESTS_SIM_SUPPORT_PROGRAMS_H
#define ROMI_TESTS_SIM_SUPPORT_PROGRAMS_H

#include "romi_sim/sim_robot.h"

// Drives both motors at a constant duty, records the last encoder reading.
struct ConstantDrive : romi_sim::Program {
  int16_t left, right;
  int32_t enc_l, enc_r;
  explicit ConstantDrive(int16_t l = 0, int16_t r = 0) : left(l), right(r), enc_l(0), enc_r(0) {}
  void begin(romi_fw::Hal&) override {}
  void step(romi_fw::Hal& hal) override {
    hal.set_motors(left, right);
    hal.read_encoders(&enc_l, &enc_r);
  }
};

#endif
