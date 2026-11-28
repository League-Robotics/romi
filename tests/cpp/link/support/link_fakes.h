// Test doubles for the link layer tests (ticket 004). Header-only, all in
// namespace linktest so they cannot clash with other areas' fakes.
#ifndef ROMI_TESTS_LINK_SUPPORT_LINK_FAKES_H
#define ROMI_TESTS_LINK_SUPPORT_LINK_FAKES_H

#include <stdint.h>
#include <string.h>

#include <string>
#include <vector>

#include "romi_fw/engine.h"

namespace linktest {

using namespace romi_fw;

// Hal with scriptable time/battery/buttons and a byte-array EEPROM that can be
// shared by several LinkCore instances.
class FakeHal : public Hal {
 public:
  FakeHal() : now_us(0), battery(7200), btn(0), leds(0), led_calls(0) {
    memset(eeprom, 0xFF, sizeof(eeprom));
  }
  void set_motors(int16_t, int16_t) override {}
  void read_encoders(int32_t* l, int32_t* r) override { *l = 0; *r = 0; }
  bool read_imu(int16_t[3], int16_t[3]) override { return true; }
  uint32_t micros() override { return now_us; }
  uint32_t millis() override { return now_us / 1000; }
  size_t serial_read(Port, uint8_t*, size_t) override { return 0; }
  size_t serial_write(Port, const uint8_t*, size_t) override { return 0; }
  uint8_t eeprom_read(uint16_t a) override { return eeprom[a % kEepromSize]; }
  void eeprom_write(uint16_t a, uint8_t v) override { eeprom[a % kEepromSize] = v; }
  uint16_t battery_mv() override { return battery; }
  uint8_t buttons() override { return btn; }
  void set_leds(uint8_t b) override { leds = b; ++led_calls; }

  uint32_t now_us;
  uint16_t battery;
  uint8_t btn;
  uint8_t leds;
  int led_calls;
  uint8_t eeprom[kEepromSize];
};

// MotionEngine double: records applied commands, answers a scripted status,
// exposes a settable MotionState and a queue of SegDoneEvents.
class FakeMotion : public MotionEngine {
 public:
  FakeMotion() : status(ST_OK) {
    memset(&st, 0, sizeof(st));
    st.flags = FLAG_CONFIGURED;
  }
  uint8_t apply(const Message& cmd) override {
    applied.push_back(cmd);
    return status;
  }
  void step(uint32_t, const MotionInputs&, MotionOutputs* out) override {
    out->duty_l = out->duty_r = 0;
  }
  const MotionState& state() const override { return st; }
  bool pop_seg_done(SegDoneEvent* ev) override {
    if (events.empty()) return false;
    *ev = events.front();
    events.erase(events.begin());
    return true;
  }

  uint8_t status;
  MotionState st;
  std::vector<Message> applied;
  std::vector<SegDoneEvent> events;
};

// LinkOutput double: records every report and text line per port. `accept`
// per port models a never-draining port (everything dropped).
class CaptureOutput : public LinkOutput {
 public:
  struct Sent { Port port; Message msg; };
  struct Text { Port port; std::string line; };
  CaptureOutput() { accept[0] = accept[1] = true; }
  bool send_report(Port port, const Message& r) override {
    if (!accept[static_cast<int>(port)]) return false;
    reports.push_back(Sent{port, r});
    return true;
  }
  bool send_text(Port port, const char* line) override {
    if (!accept[static_cast<int>(port)]) return false;
    texts.push_back(Text{port, line});
    return true;
  }
  size_t count(uint8_t type) const {
    size_t n = 0;
    for (size_t i = 0; i < reports.size(); ++i) n += reports[i].msg.type == type;
    return n;
  }
  // Last report of `type`, or nullptr.
  const Message* last(uint8_t type) const {
    for (size_t i = reports.size(); i-- > 0;) {
      if (reports[i].msg.type == type) return &reports[i].msg;
    }
    return nullptr;
  }
  void clear() { reports.clear(); texts.clear(); }

  bool accept[2];
  std::vector<Sent> reports;
  std::vector<Text> texts;
};

inline Message cmd(uint8_t type, uint8_t seq) {
  Message m;
  memset(&m, 0, sizeof(m));
  m.type = type;
  m.seq = seq;
  return m;
}

inline Message set_identity(uint8_t seq, uint32_t uid, const char* name) {
  Message m = cmd(MSG_SET_IDENTITY, seq);
  m.body.set_identity.uid = uid;
  m.body.set_identity.name_len = static_cast<uint8_t>(strlen(name));
  memcpy(m.body.set_identity.name, name, strlen(name));
  return m;
}

}  // namespace linktest

#endif
