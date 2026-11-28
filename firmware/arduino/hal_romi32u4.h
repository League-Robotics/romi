// hal_romi32u4.h -- romi_fw::Hal on the Pololu Romi 32U4 control board
// (ATmega32U4, A-Star 32U4 core). Thin: no logic beyond hardware access.
#ifndef ROMI_FW_ARDUINO_HAL_ROMI32U4_H
#define ROMI_FW_ARDUINO_HAL_ROMI32U4_H

#include "Romi32U4Encoders.h"
#include "Romi32U4Motors.h"

#include "romi_fw/hal.h"

namespace romi_fw {

class HalRomi32U4 : public Hal {
 public:
  static const uint32_t kUartBaud = 250000;  // spec 3.4, fixed
  static const uint32_t kUsbBaud = 115200;   // ignored by CDC; never 1200
  // LSM6DS33 on the Romi 32U4 board. UNVERIFIED on hardware (spec 3.2).
  static const uint8_t kImuAddress = 0x6B;

  HalRomi32U4();

  // Objects of this class are never heap-allocated. Declaring the deallocator
  // keeps the compiler-generated deleting destructor (reached through the
  // virtual destructor) from linking malloc/free into the 32U4 image.
  static void operator delete(void*) {}

  // Start the serial ports, the IMU and the encoders. Call from setup().
  void begin();

  void set_motors(int16_t left, int16_t right) override;
  void read_encoders(int32_t* left, int32_t* right) override;
  bool read_imu(int16_t gyro[3], int16_t accel[3]) override;
  uint32_t micros() override;
  uint32_t millis() override;
  size_t serial_read(Port port, uint8_t* buf, size_t max) override;
  size_t serial_write(Port port, const uint8_t* buf, size_t len) override;
  uint8_t eeprom_read(uint16_t addr) override;
  void eeprom_write(uint16_t addr, uint8_t value) override;
  uint16_t battery_mv() override;
  uint8_t buttons() override;
  void set_leds(uint8_t bits) override;

 private:
  bool imu_write(uint8_t reg, uint8_t value);
  bool imu_init();
  bool imu_ok_;
  uint32_t imu_retry_ms_;
  int16_t last_left_;
  int16_t last_right_;
  int32_t acc_left_;
  int32_t acc_right_;
};

}  // namespace romi_fw

#endif  // ROMI_FW_ARDUINO_HAL_ROMI32U4_H
