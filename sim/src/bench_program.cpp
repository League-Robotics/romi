#include "romi_sim/bench_program.h"

using romi_fw::Port;

namespace romi_sim {

BenchProgram::BenchProgram()
    : duty_l(0), duty_r(0), enc_l(0), enc_r(0), imu_ok(false), battery_mv(0),
      buttons(0), last_us(0), min_gap_us(0xFFFFFFFFu), max_gap_us(0) {
  for (int i = 0; i < 3; ++i) gyro[i] = accel[i] = 0;
}

void BenchProgram::begin(romi_fw::Hal& hal) {
  last_us = hal.micros();
  min_gap_us = 0xFFFFFFFFu;
  max_gap_us = 0;
}

void BenchProgram::step(romi_fw::Hal& hal) {
  const uint32_t now = hal.micros();
  const uint32_t gap = now - last_us;
  last_us = now;
  if (gap < min_gap_us) min_gap_us = gap;
  if (gap > max_gap_us) max_gap_us = gap;

  hal.set_motors(duty_l, duty_r);
  hal.read_encoders(&enc_l, &enc_r);
  imu_ok = hal.read_imu(gyro, accel);
  battery_mv = hal.battery_mv();
  buttons = hal.buttons();

  uint8_t buf[64];
  for (uint8_t p = 0; p < romi_fw::kPortCount; ++p) {
    const Port port = static_cast<Port>(p);
    const size_t n = hal.serial_read(port, buf, sizeof(buf));
    if (n) hal.serial_write(port, buf, n);
  }
}

}  // namespace romi_sim
