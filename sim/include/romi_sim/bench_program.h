// romi_sim/bench_program.h -- a Hal probe used instead of the firmware
// (`romi_sim --program bench`, and in tests). It does not implement the Romi
// protocol: it echoes every byte back on the port it came from, drives the
// motors from set_duty() (the `motors` control command) and records what the
// Hal returned on its last iteration, so every fault can be observed without
// the real firmware.
#ifndef ROMI_SIM_BENCH_PROGRAM_H
#define ROMI_SIM_BENCH_PROGRAM_H

#include <stdint.h>

#include "romi_sim/sim_robot.h"

namespace romi_sim {

class BenchProgram : public Program {
 public:
  BenchProgram();
  void begin(romi_fw::Hal& hal) override;
  void step(romi_fw::Hal& hal) override;

  void set_duty(int16_t l, int16_t r) { duty_l = l; duty_r = r; }

  int16_t duty_l, duty_r;
  int32_t enc_l, enc_r;
  bool imu_ok;
  int16_t gyro[3], accel[3];
  uint16_t battery_mv;
  uint8_t buttons;
  uint32_t last_us;
  uint32_t min_gap_us;  // smallest and largest observed gap between iterations
  uint32_t max_gap_us;
};

}  // namespace romi_sim

#endif  // ROMI_SIM_BENCH_PROGRAM_H
