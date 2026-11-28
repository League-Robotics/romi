// hal_romi32u4.cpp -- see hal_romi32u4.h. No heap; nothing here blocks except
// the bounded I2C transaction with the IMU.
#include "hal_romi32u4.h"

#include <Arduino.h>
#include <EEPROM.h>
#include <util/delay.h>
#include <avr/io.h>

#include "FastGPIO.h"
#include "USBPause.h"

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

// ---- Minimal polled TWI (I2C) master -------------------------------------
// The Arduino Wire library costs about 1.7 KB of flash and 170 B of RAM for
// two buffers and an interrupt service routine; the IMU needs one register
// write and one 12-byte burst read, so this is a bare master on the TWI
// peripheral (status codes from the ATmega32U4 datasheet, table 20-3..20-5).
// Every wait is bounded, so a stuck bus makes the call fail instead of hang.
const uint8_t kTwiStart = 0x08;
const uint8_t kTwiRepStart = 0x10;
const uint8_t kTwiSlaWAck = 0x18;
const uint8_t kTwiDataWAck = 0x28;
const uint8_t kTwiSlaRAck = 0x40;
const uint16_t kTwiSpin = 8000;   // about 2 ms of polling

bool twi_wait() {
  for (uint16_t n = kTwiSpin; n != 0; --n) {
    if (TWCR & _BV(TWINT)) return true;
  }
  return false;
}

// Send START (or repeated START) and the address byte; true if acknowledged.
bool twi_start(uint8_t address_rw, uint8_t expect_sla) {
  TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
  if (!twi_wait()) return false;
  const uint8_t st = TWSR & 0xF8;
  if (st != kTwiStart && st != kTwiRepStart) return false;
  TWDR = address_rw;
  TWCR = _BV(TWINT) | _BV(TWEN);
  return twi_wait() && (TWSR & 0xF8) == expect_sla;
}

bool twi_put(uint8_t b) {
  TWDR = b;
  TWCR = _BV(TWINT) | _BV(TWEN);
  return twi_wait() && (TWSR & 0xF8) == kTwiDataWAck;
}

// Receive one byte; ACK it unless it is the last of the burst.
bool twi_get(uint8_t* b, bool last) {
  TWCR = _BV(TWINT) | _BV(TWEN) | (last ? 0 : _BV(TWEA));
  if (!twi_wait()) return false;
  *b = TWDR;
  return true;
}

void twi_stop() {
  TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);
  for (uint16_t n = kTwiSpin; n != 0 && (TWCR & _BV(TWSTO)); --n) {
  }
}

// Library motor range is +/-300 (Romi32U4Motors::setSpeeds, ICR1 = 400).
const int16_t kLibMotorMax = 300;
}  // namespace

HalRomi32U4::HalRomi32U4()
    : imu_ok_(false), imu_retry_ms_(0), last_left_(0), last_right_(0),
      acc_left_(0), acc_right_(0) {}

bool HalRomi32U4::imu_write(uint8_t reg, uint8_t value) {
  const bool ok = twi_start(kImuAddress << 1, kTwiSlaWAck) && twi_put(reg) &&
                  twi_put(value);
  twi_stop();
  return ok;
}

bool HalRomi32U4::imu_init() {
  return imu_write(kRegCtrl3C, kCtrl3CValue) &&
         imu_write(kRegCtrl1Xl, kCtrl1XlValue) &&
         imu_write(kRegCtrl2G, kCtrl2GValue);
}

void HalRomi32U4::begin() {
  Serial.begin(kUsbBaud);   // USB CDC; the baud argument is ignored
  Serial1.begin(kUartBaud); // hardware UART, pins 0 (RX) / 1 (TX)

  // TWI at 400 kHz: SCL = F_CPU / (16 + 2 * TWBR * prescaler 1). Pull-ups on
  // SDA (PD1) and SCL (PD0) as the Wire library does.
  PORTD |= _BV(PD0) | _BV(PD1);
  TWSR = 0;
  TWBR = static_cast<uint8_t>((F_CPU / 400000UL - 16) / 2);
  TWCR = _BV(TWEN);
  imu_ok_ = imu_init();
  (void)kRegWhoAmI;

  Romi32U4Encoders::init();
  last_left_ = Romi32U4Encoders::getCountsLeft();
  last_right_ = Romi32U4Encoders::getCountsRight();
}

void HalRomi32U4::set_motors(int16_t left, int16_t right) {
  if (left > kDutyMax) left = kDutyMax;
  if (left < -kDutyMax) left = -kDutyMax;
  if (right > kDutyMax) right = kDutyMax;
  if (right < -kDutyMax) right = -kDutyMax;
  Romi32U4Motors::setSpeeds((int32_t)left * kLibMotorMax / kDutyMax,
                    (int32_t)right * kLibMotorMax / kDutyMax);
}

void HalRomi32U4::read_encoders(int32_t* left, int32_t* right) {
  // The library counts in int16 and wraps; extend to int32 here. Correct as
  // long as this is called at least every ~32k counts (always, at >100 Hz).
  int16_t l = Romi32U4Encoders::getCountsLeft();
  int16_t r = Romi32U4Encoders::getCountsRight();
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
    imu_ok_ = imu_init();
    if (!imu_ok_) return false;
  }
  // Point at OUTX_L_G, then read gyro XYZ and accel XYZ (12 bytes, LE).
  uint8_t raw[12];
  bool ok = twi_start(kImuAddress << 1, kTwiSlaWAck) && twi_put(kRegOutXLG) &&
            twi_start((kImuAddress << 1) | 1, kTwiSlaRAck);
  for (uint8_t i = 0; ok && i < 12; ++i) ok = twi_get(&raw[i], i == 11);
  twi_stop();
  if (!ok) {
    imu_ok_ = false;
    return false;
  }
  int16_t v[6];
  for (uint8_t i = 0; i < 6; ++i) {
    v[i] = (int16_t)(((uint16_t)raw[2 * i + 1] << 8) | raw[2 * i]);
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

uint16_t HalRomi32U4::battery_mv() {
  // As Pololu's readBatteryMillivolts(): VBAT = 3 * raw * 5000/1024 on A1,
  // eight samples averaged, rounded to the nearest mV.
  const uint8_t kSamples = 8;
  uint16_t sum = 0;
  for (uint8_t i = 0; i < kSamples; i++) sum += analogRead(A1);
  const uint32_t correction = 64 * kSamples - 1;
  return ((uint32_t)sum * 1875 + correction) / (128 * kSamples);
}

namespace {
// Buttons are active low with pull-ups. B (PD5) and C (PB0) share their pin
// with the USB TX/RX LEDs, so (as in Pololu's library) the pin is borrowed for
// a reading with USB interrupts paused and restored afterwards.
const uint8_t kButtonAPin = 14;
const uint8_t kButtonBPin = IO_D5;
const uint8_t kButtonCPin = 17;

template <uint8_t pin>
bool shared_button_pressed() {
  USBPause usb_pause;
  FastGPIO::PinLoan<pin> loan;
  FastGPIO::Pin<pin>::setInputPulledUp();
  _delay_us(3);
  return !FastGPIO::Pin<pin>::isInputHigh();
}
}  // namespace

uint8_t HalRomi32U4::buttons() {
  uint8_t b = 0;
  pinMode(kButtonAPin, INPUT_PULLUP);
  if (digitalRead(kButtonAPin) == LOW) b |= kButtonA;
  if (shared_button_pressed<kButtonBPin>()) b |= kButtonB;
  if (shared_button_pressed<kButtonCPin>()) b |= kButtonC;
  return b;
}

void HalRomi32U4::set_leds(uint8_t bits) {
  // Yellow: pin 13 (active high). Red (RX, PB0) and green (TX, PD5) are
  // active low.
  FastGPIO::Pin<13>::setOutput((bits & kLedYellow) != 0);
  FastGPIO::Pin<17>::setOutput((bits & kLedRed) == 0);
  FastGPIO::Pin<IO_D5>::setOutput((bits & kLedGreen) == 0);
}

}  // namespace romi_fw
