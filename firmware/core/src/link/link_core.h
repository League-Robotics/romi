// link/link_core.h -- the firmware core's link layer (ticket 004).
//
// Implements romi_fw::LinkLayer (engine.h) per spec 3.5, 9 and 14.2/14.4.
// Plain object, no heap, no Arduino includes.
//
// DECISIONS (the contract was silent):
//   * EEPROM layout (private): addr 0 magic 0xA7, addr 1..4 uid (LE),
//     addr 5 name_len, addr 6..21 name. Anything else (erased 0xFF, bad
//     length) means "blank": defaults name "romi", uid 0. An empty name
//     also announces as the default name. A name may contain only printable
//     ASCII except ':'; SET_IDENTITY with anything else answers
//     ST_BAD_ARGUMENT. The uid is printed as 8 UPPERCASE hex digits.
//   * Report seq counter: one counter for TLM_FAST, TLM_SLOW and SEG_DONE,
//     incremented for every such report whether or not the port took it (so
//     the Pi sees the gap), plain uint8 wrap. ACK echoes the command seq.
//   * Impact: max(|accel x|, |accel y|) in raw counts above
//     kImpactBaseCounts plus, while the robot is commanded to move, the
//     acceleration the configured wheel_accel could explain. Skid: |gyro z
//     rate - wheel-implied rate| above kSkidThresholdMdps (needs CONFIG and
//     a calibrated gyro). Each rising edge counts once. impact_peak is the
//     peak raw accel count (saturated to int16); skid_peak is the peak
//     disagreement in 0.1 deg/s. Flags clear once a TLM_FAST carrying them
//     was accepted by the port; counts and peaks stay for TLM_SLOW.
//   * Low battery (FLAG_LOW_BATTERY): battery_mv below kLowBatteryMv, sampled
//     at TLM_SLOW rate; 0 mV (unknown) never flags.
//   * SEG_DONE events drained while no port is active are discarded.
#ifndef ROMI_FW_LINK_LINK_CORE_H
#define ROMI_FW_LINK_LINK_CORE_H

#include <stdint.h>

#include "romi_fw/engine.h"

namespace romi_fw {

// All of LinkCore's own state, as a base class so the constructor can
// value-initialise it with one compact zeroing loop (smaller than a
// member-by-member initialiser list on the 32U4).
struct LinkData {
  static const uint8_t kDefaultTlmPeriodMs = 20;

  char name_[kMaxName + 1];
  uint32_t uid_;

  bool active_;
  Port port_;
  uint8_t last_seq_;       // last processed command seq, 0 = none since HELLO
  uint8_t last_status_;
  uint8_t report_seq_;
  uint8_t leds_;

  uint8_t tlm_period_ms_;
  uint16_t wheel_accel_;

  bool fast_started_;
  bool slow_started_;
  uint32_t last_fast_us_;
  uint32_t last_slow_us_;

  uint16_t battery_mv_;
  bool impact_latched_;
  bool skid_latched_;
  bool impact_above_;
  bool skid_above_;
  uint8_t impact_count_;
  int16_t impact_peak_;
  uint8_t skid_count_;
  int16_t skid_peak_;

  LinkCounters counters_;
};

class LinkCore : public LinkLayer, private LinkData {
 public:
  static const uint16_t kEepromMagicAddr = 0;
  static const uint8_t kEepromMagic = 0xA7;
  static const uint8_t kDefaultTlmPeriodMs = LinkData::kDefaultTlmPeriodMs;
  static const uint32_t kSlowPeriodUs = 1000000UL;
  static const int16_t kImpactBaseCounts = 9836;       // ~0.6 g
  static const int32_t kSkidThresholdMdps = 60000;     // 60 deg/s (ticket 011: 40 gave a
                                                       // false skid when a pivot stops)
  static const uint16_t kLowBatteryMv = 6000;

  LinkCore(Hal& hal, MotionEngine& motion, LinkOutput& out);

  // Objects of this class are never heap-allocated. Declaring the deallocator
  // keeps the compiler-generated deleting destructor (reached through the
  // virtual destructor) from linking malloc/free into the 32U4 image.
  static void operator delete(void*) {}

  void begin(uint32_t now_us) override;
  void on_command(Port port, const Message& cmd) override;
  void on_text(Port port, const char* line) override;
  void note_crc_errors(uint16_t n) override { counters_.crc_errors += n; }
  void note_rx_overruns(uint16_t n) override { counters_.rx_overruns += n; }
  void note_loop_overrun() override { ++counters_.loop_overruns; }
  void step(uint32_t now_us) override;

  bool has_active_port() const override { return active_; }
  Port active_port() const override { return port_; }
  const LinkCounters& counters() const override { return counters_; }

  // Identity as currently loaded (for tests and diagnostics).
  const char* name() const { return name_; }
  uint32_t uid() const { return uid_; }

 private:
  void load_identity();
  void store_identity(const SetIdentity& id);
  void announce(Port port);
  uint8_t handle_command(const Message& cmd);
  void send_ack(uint8_t seq, uint8_t status);
  bool send_report(Message* m);
  void detect(const MotionState& st);
  void send_fast(const MotionState& st);
  void send_slow(const MotionState& st);

  Hal& hal_;
  MotionEngine& motion_;
  LinkOutput& out_;

};

}  // namespace romi_fw

#endif  // ROMI_FW_LINK_LINK_CORE_H
