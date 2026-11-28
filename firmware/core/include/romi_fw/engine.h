// romi_fw/engine.h -- interfaces between the firmware core's sub-modules.
//
// CONTRACT FILE (sprint 001, ticket 001). Frozen: changes go through a ticket
// exception.
//
// The core has three sub-modules that are developed in parallel and wired
// together only by the Firmware facade (firmware.cpp, ticket 011):
//
//     bytes --StreamParser--> Message --> LinkLayer --> MotionEngine
//     Hal  --MotionInputs-->  MotionEngine --MotionOutputs--> Hal
//     LinkLayer --LinkOutput--> (facade: encode_frame, serial_write)
//
// Motion and link exchange ONLY messages.h structs plus the types below.
// Bytes appear only in the codec and the facade.
//
// Concrete classes (names are part of the contract so that tickets 004, 005
// and 011 can rely on them without reading each other's code):
//
//   ticket 003:  firmware/core/src/motion/motion_core.h
//                  class romi_fw::MotionCore : public MotionEngine
//                  MotionCore();                       // default-constructible
//   ticket 004:  firmware/core/src/link/link_core.h
//                  class romi_fw::LinkCore : public LinkLayer
//                  LinkCore(Hal& hal, MotionEngine& motion, LinkOutput& out);
//
// Both are plain objects with no heap use, held by value in the facade.
//
// Portable C++11, no heap, no Arduino includes, -fno-exceptions -fno-rtti.
#ifndef ROMI_FW_ENGINE_H
#define ROMI_FW_ENGINE_H

#include <stdint.h>

#include "romi_fw/hal.h"
#include "romi_fw/messages.h"

namespace romi_fw {

// ===========================================================================
// Motion engine
// ===========================================================================

// Raw inputs for one motion step. The facade reads the Hal once per step and
// passes the values in, so motion needs no Hal reference and is testable with
// a plain in-test plant.
struct MotionInputs {
  int32_t enc_l;          // accumulated encoder counts, Hal convention
  int32_t enc_r;
  int16_t gyro[3];        // raw IMU counts (hal.h scale)
  int16_t accel[3];
  bool imu_ok;            // false when Hal::read_imu failed this step
  uint16_t battery_mv;    // for output scaling; 0 = unknown (assume nominal)
};

// What motion wants the motors to do.
struct MotionOutputs {
  int16_t duty_l;         // [-kDutyMax, kDutyMax]
  int16_t duty_r;
};

// Everything TLM_FAST and the link layer need from motion. Units are the wire
// units of spec 14.3/14.4.
struct MotionState {
  int32_t enc_l;          // accumulated counts (echo of the input)
  int32_t enc_r;
  int16_t vel_l;          // measured wheel velocity, mm/s
  int16_t vel_r;
  int16_t ref_l;          // commanded (reference) wheel velocity, mm/s
  int16_t ref_r;
  int32_t yaw;            // fused heading AND pose heading, 0.01 deg, CCW+,
                          // not wrapped. SET_POSE overwrites it.
  int32_t x;              // pose estimate, 0.1 mm, start-up pose = (0,0,0)
  int32_t y;
  uint8_t seg_id;         // id (= seq) of the segment in progress, 0 if none
  uint8_t queue;          // queued segments including the one in progress
  uint16_t flags;         // FastFlag bits 0-3 and 6-9 only (see messages.h)
  int16_t gyro[3];        // raw IMU counts as last read (for TLM_FAST and
  int16_t accel[3];       //   impact/skid detection in the link layer)
  uint16_t i2c_errors;    // cumulative failed IMU reads (TLM_SLOW)
  uint32_t track_width;   // micrometres, from CONFIG (0 before CONFIG);
                          //   lets the link layer compute the wheel-implied
                          //   yaw rate for skid detection
};

// Emitted once per segment (or jog) ending. Maps 1:1 to the SEG_DONE frame.
struct SegDoneEvent {
  uint8_t seg_id;
  uint8_t reason;         // SegReason
  uint8_t flags;          // SegDoneFlag bits
  int16_t time_diff;      // actual minus advisory duration, ms
  uint16_t overshoot;     // 0.1 mm, rule 5.5(2)
};

class MotionEngine {
 public:
  virtual ~MotionEngine() {}

  // Apply one motion-related command and return its Status (ST_*).
  // Handled types: MSG_JOG, MSG_SEG, MSG_STOP, MSG_ESTOP, MSG_ESTOP_CLEAR,
  // MSG_CONFIG, MSG_SET_POSE. Any other type returns ST_UNKNOWN_TYPE.
  // `cmd.seq` is the segment id for SEG. Rules: spec 5.5 and 14.2/14.3;
  // motion is refused with ST_NOT_CONFIGURED before the first successful
  // CONFIG and ST_ESTOPPED while latched (STOP, ESTOP, ESTOP_CLEAR, CONFIG,
  // SET_POSE are always accepted).
  virtual uint8_t apply(const Message& cmd) = 0;

  // Run one polling iteration. May be called more often than the control
  // period; the engine decides from now_us (wrapping microseconds) whether a
  // control cycle is due. `out` is always written.
  virtual void step(uint32_t now_us, const MotionInputs& in,
                    MotionOutputs* out) = 0;

  // State as of the last step().
  virtual const MotionState& state() const = 0;

  // Drain one pending SegDoneEvent. Returns false when none is pending. The
  // engine buffers a small bounded number of events (oldest dropped).
  virtual bool pop_seg_done(SegDoneEvent* ev) = 0;
};

// ===========================================================================
// Link layer
// ===========================================================================

// Where the link layer sends its output. Implemented by the facade (encode and
// write to the Hal port, with a bounded per-port buffer) and by test doubles.
class LinkOutput {
 public:
  virtual ~LinkOutput() {}

  // Send one report frame (ACK, TLM_FAST, TLM_SLOW, SEG_DONE). `report.seq`
  // is already filled in by the link layer. Returns false if the frame was
  // dropped because the port could not take it (never blocks, never retries).
  virtual bool send_report(Port port, const Message& report) = 0;

  // Send one text line (the DEVICE: announcement). `line` has no terminator;
  // the sink appends '\n'. Returns false if dropped.
  virtual bool send_text(Port port, const char* line) = 0;
};

// Cumulative counters kept by the link layer; the first five go into
// TLM_SLOW, tx_dropped is for tests and diagnostics only.
struct LinkCounters {
  uint16_t crc_errors;
  uint16_t rx_overruns;
  uint16_t loop_overruns;
  uint16_t tx_dropped;
};

class LinkLayer {
 public:
  virtual ~LinkLayer() {}

  // Load identity from EEPROM (the default for a blank EEPROM is chosen and
  // documented by ticket 004; the EEPROM layout is private to the link
  // layer), and announce `DEVICE:ROMI:robot:<name>:<uid as 8 hex digits>` on
  // BOTH ports (spec 3.5). No port is active until the first HELLO.
  virtual void begin(uint32_t now_us) = 0;

  // A decoded command frame arrived on `port`. cmd.seq is the wire seq.
  // Only the active port's commands are executed; frames from the other port
  // are ignored (spec 3.5). Implements spec 14.2: re-ACK a repeat of the last
  // processed seq, otherwise apply the command, record (seq, status) for
  // TLM_FAST and send an ACK for everything but JOG. Handles SET_IDENTITY,
  // SET_LEDS (via Hal) itself and forwards the rest to MotionEngine::apply.
  // Unknown types answer ST_UNKNOWN_TYPE.
  virtual void on_command(Port port, const Message& cmd) = 0;

  // A text line arrived (terminator stripped). "HELLO": reply with the
  // announcement on `port`, make `port` the active link, reset the command
  // seq to 0. Anything else is ignored.
  virtual void on_text(Port port, const char* line) = 0;

  // Receive-side error accounting, reported by the facade from the per-port
  // StreamParser deltas. n >= 1.
  virtual void note_crc_errors(uint16_t n) = 0;
  virtual void note_rx_overruns(uint16_t n) = 0;
  // The facade calls this when a step ran longer than its budget.
  virtual void note_loop_overrun() = 0;

  // Periodic work: drain MotionEngine::pop_seg_done into SEG_DONE frames,
  // detect impact/skid from MotionEngine::state(), emit TLM_FAST at the
  // CONFIG tlm_period (default 20 ms) and TLM_SLOW about every second, both
  // to the active port only (nothing until a HELLO has been seen).
  virtual void step(uint32_t now_us) = 0;

  virtual bool has_active_port() const = 0;
  virtual Port active_port() const = 0;
  virtual const LinkCounters& counters() const = 0;
};

}  // namespace romi_fw

#endif  // ROMI_FW_ENGINE_H
