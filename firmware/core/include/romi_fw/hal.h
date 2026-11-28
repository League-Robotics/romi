// romi_fw/hal.h -- the hardware interface of the firmware core (spec 15.1).
//
// CONTRACT FILE (sprint 001, ticket 001). Frozen: changes go through a ticket
// exception, not a silent edit.
//
// Everything in firmware/core reaches hardware ONLY through this class.
// Implementations: the Arduino sketch (firmware/arduino, ticket 010), the
// simulated robot (sim/, ticket 005) and test doubles (tests/cpp/**).
//
// Portable C++11. No heap. No Arduino includes. Compiles with
// -fno-exceptions -fno-rtti.
//
// Conventions every implementation MUST follow (the simulated robot and the
// 32U4 HAL must agree, otherwise bench and simulation diverge):
//
//   * Body axes: x forward, y left, z up (right-handed). Yaw is positive
//     counter-clockwise seen from above, so gyro z is positive when the robot
//     turns left (the left wheel slower than the right).
//   * Motor duty: positive = the wheel drives the robot forward.
//   * Encoder counts: positive = the wheel turned forward; counts accumulate
//     in a signed 32-bit value that is allowed to wrap.
//   * IMU raw counts use the scale below (LSM6DS33 at +/-245 dps and +/-2 g,
//     the Pololu library defaults). Scale factors are fixed constants, not
//     sent on the wire; the Pi applies them (spec 14.4).
//   * Time: micros() and millis() are monotonic since boot and wrap at 2^32.
//     Callers use unsigned subtraction.
//   * Nothing here may block. In particular serial_write must return
//     immediately even when nothing on the host has the port open.
#ifndef ROMI_FW_HAL_H
#define ROMI_FW_HAL_H

#include <stddef.h>
#include <stdint.h>

namespace romi_fw {

// The two serial links to the Pi (spec 3.4). Both carry the same protocol.
enum class Port : uint8_t { Usb = 0, Uart = 1 };
static const uint8_t kPortCount = 2;

// Motor duty range accepted by Hal::set_motors.
static const int16_t kDutyMax = 1000;

// IMU raw-count scale (see conventions above).
static const int32_t kGyroMicroDpsPerLsb = 8750;   // 8.75 mdps per count
static const int32_t kAccelMicroGPerLsb = 61;      // 0.061 mg per count

// EEPROM size of the ATmega32U4. Erased bytes read 0xFF.
static const uint16_t kEepromSize = 1024;

// LED bits for Hal::set_leds (the three LEDs of the Romi 32U4 control board).
static const uint8_t kLedYellow = 0x01;
static const uint8_t kLedRed = 0x02;
static const uint8_t kLedGreen = 0x04;

// Button bits returned by Hal::buttons (A, B, C). 1 = pressed.
static const uint8_t kButtonA = 0x01;
static const uint8_t kButtonB = 0x02;
static const uint8_t kButtonC = 0x04;

class Hal {
 public:
  virtual ~Hal() {}

  // ---- Actuators and sensors -------------------------------------------

  // Set both motor outputs. Signed duty in [-kDutyMax, kDutyMax]; values
  // outside the range are clamped by the implementation.
  virtual void set_motors(int16_t left, int16_t right) = 0;

  // Read the accumulated encoder counts (signed, wrapping).
  virtual void read_encoders(int32_t* left, int32_t* right) = 0;

  // Read the raw IMU: gyro[0..2] = x,y,z and accel[0..2] = x,y,z in raw
  // counts. Returns false if the IMU did not answer (outputs untouched).
  virtual bool read_imu(int16_t gyro[3], int16_t accel[3]) = 0;

  // ---- Time ---------------------------------------------------------------
  virtual uint32_t micros() = 0;
  virtual uint32_t millis() = 0;

  // ---- Serial ports (non-blocking) ---------------------------------------

  // Copy up to max bytes that have already arrived on port into buf and
  // return how many (0 if none). Never waits.
  virtual size_t serial_read(Port port, uint8_t* buf, size_t max) = 0;

  // Queue up to len bytes for transmission and return how many were accepted
  // (0..len). Never blocks; if the port has no room, or nothing listens,
  // fewer bytes (possibly 0) are accepted. The caller owns the policy for
  // the rest (the core drops whole frames, it never retries partial ones).
  virtual size_t serial_write(Port port, const uint8_t* buf, size_t len) = 0;

  // ---- Persistent storage --------------------------------------------------
  virtual uint8_t eeprom_read(uint16_t addr) = 0;
  virtual void eeprom_write(uint16_t addr, uint8_t value) = 0;

  // ---- Board ------------------------------------------------------------
  virtual uint16_t battery_mv() = 0;
  virtual uint8_t buttons() = 0;        // kButton* bitmask
  virtual void set_leds(uint8_t bits) = 0;  // kLed* bitmask, absolute state
};

}  // namespace romi_fw

#endif  // ROMI_FW_HAL_H
