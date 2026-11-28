// hal_romi32u4.cpp -- see hal_romi32u4.h. No heap; nothing here blocks except
// the bounded I2C transaction with the IMU.
#include "hal_romi32u4.h"

#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>

namespace romi_fw {

namespace {
// LSM6DS33 registers.
const uint8_t kRegWhoAmI = 0x0F;   // reads 0x69
const uint8_t kRegCtrl1Xl = 0x10;
const uint8_t kRegCtrl2G = 0x11;
const uint8_t kRegCtrl3C = 0x12;
const uint8_t kRegOutXLG = 0x22;   // gyro X..Z then accel X..Z, 12 bytes
// 1.66 kHz, +/-2 g (accel); 1.66 kHz, +/-245 dps (gyro); auto-increment.
const uint8_t kCtrl1XlValue = 0x80;
const uint8_t kCtrl2GValue = 0x80;
const uint8_t kCtrl3CValue = 0x04;
const uint32_t kImuRetryMs = 1000;

// Library motor range is +/-300 (Romi32U4Motors::setSpeeds, ICR1 = 400).
const int16_t kLibMotorMax = 300;
}  // namespace

HalRomi32U4::HalRomi32U4()
    : imu_ok_(false), imu_retry_ms_(0), last_left_(0), last_right_(0),
      acc_left_(0), acc_right_(0) {}

bool HalRomi32U4::imu_write(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

void HalRomi32U4::begin() {
  Serial.begin(kUsbBaud);   // USB CDC; the baud argument is ignored
  Serial1.begin(kUartBaud); // hardware UART, pins 0 (RX) / 1 (TX)

  Wire.begin();
  Wire.setClock(400000);
  imu_ok_ = imu_write(kRegCtrl3C, kCtrl3CValue) &&
            imu_write(kRegCtrl1Xl, kCtrl1XlValue) &&
            imu_write(kRegCtrl2G, kCtrl2GValue);
  (void)kRegWhoAmI;

  encoders_.init();
  last_left_ = encoders_.getCountsLeft();
  last_right_ = encoders_.getCountsRight();
}

void HalRomi32U4::set_motors(int16_t left, int16_t right) {
  if (left > kDutyMax) left = kDutyMax;
  if (left < -kDutyMax) left = -kDutyMax;
  if (right > kDutyMax) right = kDutyMax;
  if (right < -kDutyMax) right = -kDutyMax;
  motors_.setSpeeds((int32_t)left * kLibMotorMax / kDutyMax,
                    (int32_t)right * kLibMotorMax / kDutyMax);
}

void HalRomi32U4::read_encoders(int32_t* left, int32_t* right) {
  // The library counts in int16 and wraps; extend to int32 here. Correct as
  // long as this is called at least every ~32k counts (always, at >100 Hz).
  int16_t l = encoders_.getCountsLeft();
  int16_t r = encoders_.getCountsRight();
  acc_left_ += (int16_t)(l - last_left_);
  acc_right_ += (int16_t)(r - last_right_);
  last_left_ = l;
  last_right_ = r;
  *left = acc_left_;
  *right = acc_right_;
}

bool HalRomi32U4::read_imu(int16_t gyro[3], int16_t accel[3]) {
  if (!imu_ok_) {
    // Retry initialisation occasionally in case the IMU came up late.
    uint32_t now = ::millis();
    if ((int32_t)(now - imu_retry_ms_) < 0) return false;
    imu_retry_ms_ = now + kImuRetryMs;
    imu_ok_ = imu_write(kRegCtrl3C, kCtrl3CValue) &&
              imu_write(kRegCtrl1Xl, kCtrl1XlValue) &&
              imu_write(kRegCtrl2G, kCtrl2GValue);
    if (!imu_ok_) return false;
  }
  Wire.beginTransmission(kImuAddress);
  Wire.write(kRegOutXLG);
  if (Wire.endTransmission() != 0) { imu_ok_ = false; return false; }
  if (Wire.requestFrom(kImuAddress, (uint8_t)12) != 12) {
    imu_ok_ = false;
    return false;
  }
  int16_t v[6];
  for (uint8_t i = 0; i < 6; ++i) {
    uint8_t lo = Wire.read();
    uint8_t hi = Wire.read();
    v[i] = (int16_t)((uint16_t)hi << 8 | lo);
  }
  for (uint8_t i = 0; i < 3; ++i) {
    gyro[i] = v[i];
    accel[i] = v[3 + i];
  }
  return true;
}

uint32_t HalRomi32U4::micros() { return ::micros(); }
uint32_t HalRomi32U4::millis() { return ::millis(); }

size_t HalRomi32U4::serial_read(Port port, uint8_t* buf, size_t max) {
  size_t n = 0;
  if (port == Port::Usb) {
    while (n < max && Serial.available() > 0) buf[n++] = (uint8_t)Serial.read();
  } else {
    while (n < max && Serial1.available() > 0) buf[n++] = (uint8_t)Serial1.read();
  }
  return n;
}

size_t HalRomi32U4::serial_write(Port port, const uint8_t* buf, size_t len) {
  if (port == Port::Usb) {
    // Nobody has the CDC port open (no DTR): accept nothing, never wait.
    if (!Serial) return 0;
    int room = Serial.availableForWrite();
    if (room <= 0) return 0;
    size_t n = len < (size_t)room ? len : (size_t)room;
    return Serial.write(buf, n);
  }
  int room = Serial1.availableForWrite();
  if (room <= 0) return 0;
  size_t n = len < (size_t)room ? len : (size_t)room;
  return Serial1.write(buf, n);
}

uint8_t HalRomi32U4::eeprom_read(uint16_t addr) {
  if (addr >= kEepromSize) return 0xFF;
  return EEPROM.read(addr);
}

void HalRomi32U4::eeprom_write(uint16_t addr, uint8_t value) {
  if (addr >= kEepromSize) return;
  EEPROM.update(addr, value);  // skips the wear and 3.4 ms if unchanged
}

uint16_t HalRomi32U4::battery_mv() { return readBatteryMillivolts(); }

uint8_t HalRomi32U4::buttons() {
  uint8_t b = 0;
  if (button_a_.isPressed()) b |= kButtonA;
  if (button_b_.isPressed()) b |= kButtonB;
  if (button_c_.isPressed()) b |= kButtonC;
  return b;
}

void HalRomi32U4::set_leds(uint8_t bits) {
  ledYellow((bits & kLedYellow) != 0);
  ledRed((bits & kLedRed) != 0);
  ledGreen((bits & kLedGreen) != 0);
}

}  // namespace romi_fw
