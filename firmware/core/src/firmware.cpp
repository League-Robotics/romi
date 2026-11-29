// firmware.cpp -- the Firmware facade (ticket 011): wires the codec, the
// MotionCore and the LinkCore to the Hal.
//
//   per port:  Hal::serial_read -> StreamParser -> LinkCore::on_command/on_text
//   each step: Hal -> MotionInputs -> MotionCore::step -> Hal::set_motors
//              LinkCore::step -> (this object as LinkOutput) -> encode_frame
//              -> Hal::serial_write
//
// Memory: everything lives in Firmware::storage_ (no heap). The link layer owns
// no parser or tx buffer, so this file owns the two receive parsers and ONE tx
// scratch buffer shared by both ports (a frame is encoded and written to the
// Hal in one go, never split across steps).
//
// Cadence: step() reads the encoders and the IMU on EVERY call, so the Hal's
// 16-bit-extended encoders see >= 100 Hz polling as long as the caller loops
// (the Arduino loop() runs at kHz; the sim ticks at 1 kHz). MotionCore decides
// on its own when a 10 ms control cycle is due.
#include "romi_fw/firmware.h"

#include <string.h>

#include "link/link_core.h"
#include "motion/motion_core.h"

namespace romi_fw {
namespace {

// Bytes pulled from one port per Hal::serial_read call, and the most bytes
// handled per port per step (bounds the time one step can take).
const size_t kRxChunk = 32;
const size_t kRxMaxPerStep = 96;
// A gap between step() calls longer than this means the loop overran (two
// control periods): counted in TLM_SLOW loop_overruns.
const uint32_t kLoopBudgetUs = 2 * motion::kControlPeriodUs;
// 'DEVICE:...' line + '\n'.
const size_t kTxScratch = kMaxTextLine + 2;

struct Impl : public LinkOutput {
  explicit Impl(Hal& h)
      : hal(h),
        motion(),
        link(h, motion, *this),
        last_us(0),
        stepped(false) {
    for (uint8_t i = 0; i < kPortCount; ++i) {
      seen_crc[i] = 0;
      seen_ovr[i] = 0;
    }
  }

  // Placement construction into Firmware::storage_ without <new> (not on
  // every AVR toolchain) and without clashing with the Arduino core's.
  static void* operator new(size_t, void* where) throw() { return where; }
  static void operator delete(void*) {}  // never used: no heap

  // ---- LinkOutput -------------------------------------------------------
  bool send_report(Port port, const Message& report) override {
    const size_t n = encode_frame(report, tx, sizeof(tx));
    return n != 0 && hal.serial_write(port, tx, n) == n;
  }

  bool send_text(Port port, const char* line) override {
    size_t n = strlen(line);
    if (n > kMaxTextLine) n = kMaxTextLine;
    memcpy(tx, line, n);
    tx[n++] = '\n';
    return hal.serial_write(port, tx, n) == n;
  }

  // ---- receive ------------------------------------------------------------
  void pump(Port port) {
    const uint8_t idx = static_cast<uint8_t>(port);
    StreamParser& p = parser[idx];
    uint8_t buf[kRxChunk];
    size_t total = 0;
    while (total < kRxMaxPerStep) {
      const size_t n = hal.serial_read(port, buf, sizeof(buf));
      if (n == 0) break;
      total += n;
      for (size_t i = 0; i < n; ++i) {
        const ParseEvent ev = p.feed(buf[i]);
        if (ev == PARSE_FRAME) {
          link.on_command(port, p.message());
        } else if (ev == PARSE_TEXT) {
          link.on_text(port, p.text());
        }
      }
      if (n < sizeof(buf)) break;
    }
    const uint16_t crc = p.crc_errors();
    if (crc != seen_crc[idx]) {
      link.note_crc_errors(static_cast<uint16_t>(crc - seen_crc[idx]));
      seen_crc[idx] = crc;
    }
    const uint16_t ovr = p.overruns();
    if (ovr != seen_ovr[idx]) {
      link.note_rx_overruns(static_cast<uint16_t>(ovr - seen_ovr[idx]));
      seen_ovr[idx] = ovr;
    }
  }

  Hal& hal;
  MotionCore motion;
  LinkCore link;
  StreamParser parser[kPortCount];
  uint16_t seen_crc[kPortCount];
  uint16_t seen_ovr[kPortCount];
  uint8_t tx[kTxScratch];
  uint32_t last_us;
  bool stepped;
};

Impl* impl_of(unsigned char* storage) {
  return reinterpret_cast<Impl*>(storage);
}

}  // namespace

static_assert(sizeof(Impl) <= Firmware::kStorageBytes,
              "Firmware::kStorageBytes too small for the core objects");

Firmware::Firmware(Hal& hal) : hal_(hal), started_(false) {
  memset(storage_, 0, sizeof(storage_));
  new (static_cast<void*>(storage_)) Impl(hal);
}

Firmware::~Firmware() { impl_of(storage_)->~Impl(); }

void Firmware::begin() {
  Impl* f = impl_of(storage_);
  const uint32_t now = hal_.micros();
  f->last_us = now;
  f->stepped = false;
  hal_.set_motors(0, 0);
  f->link.begin(now);
  started_ = true;
}

void Firmware::step() {
  if (!started_) return;
  Impl* f = impl_of(storage_);
  const uint32_t now = hal_.micros();

  // 1. Receive: both ports through their parsers into the link layer.
  f->pump(Port::Usb);
  f->pump(Port::Uart);

  // 2. Sensors -> motion -> actuators.
  MotionInputs in;
  memset(&in, 0, sizeof(in));
  hal_.read_encoders(&in.enc_l, &in.enc_r);
  in.imu_ok = hal_.read_imu(in.gyro, in.accel);
  if (!in.imu_ok) {
    for (int i = 0; i < 3; ++i) in.gyro[i] = in.accel[i] = 0;
  }
  in.battery_mv = hal_.battery_mv();
  MotionOutputs out;
  f->motion.step(now, in, &out);
  hal_.set_motors(out.duty_l, out.duty_r);

  // 3. Link: SEG_DONE, impact/skid, telemetry.
  f->link.step(now);

  if (f->stepped && static_cast<uint32_t>(now - f->last_us) > kLoopBudgetUs) {
    f->link.note_loop_overrun();
  }
  f->last_us = now;
  f->stepped = true;
}

}  // namespace romi_fw
