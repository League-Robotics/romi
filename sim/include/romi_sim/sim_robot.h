// romi_sim/sim_robot.h -- the simulated robot: a romi_fw::Hal backed by the
// plant, running the Firmware facade (or a test Program).
//
// Used two ways:
//   * Stepped (unit tests, ticket 011): construct, start(), then tick()/
//     run_for(). Time is virtual and deterministic. Serial links are
//     in-memory queues, host_write()/host_read().
//   * Real time (romi_sim process): app/main.cpp advances the same object by
//     wall-clock time and moves bytes between the queues and ptys.
#ifndef ROMI_SIM_SIM_ROBOT_H
#define ROMI_SIM_SIM_ROBOT_H

#include <stddef.h>
#include <stdint.h>

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "romi_fw/firmware.h"
#include "romi_fw/hal.h"
#include "romi_sim/plant.h"
#include "romi_sim/rng.h"

namespace romi_sim {

// Replaces the Firmware in tests ("a tiny in-test firmware").
class Program {
 public:
  virtual ~Program() {}
  virtual void begin(romi_fw::Hal& hal) = 0;
  virtual void step(romi_fw::Hal& hal) = 0;
};

struct SimConfig {
  PlantParams plant;
  uint64_t seed = 1;
  std::string eeprom_path;      // empty = EEPROM in memory only
  uint32_t loop_us = 1000;      // virtual time per run_for() iteration
  size_t serial_buffer = 4096;  // bytes the robot can queue per port
  // Stepped mode applies loop_delay/loop_hang in virtual time. The real-time
  // process turns this off and waits in real time instead.
  bool virtual_delays = true;
};

struct Truth {
  double t, x, y, yaw, vl, vr;
};

// Link fault state for one port. dir index: 0 = rx (host to robot), 1 = tx.
struct LinkFaults {
  double corrupt[2];
  double drop[2];
  bool closed;
  LinkFaults() : closed(false) { corrupt[0] = corrupt[1] = drop[0] = drop[1] = 0; }
};

class SimRobot : public romi_fw::Hal {
 public:
  explicit SimRobot(const SimConfig& cfg = SimConfig());
  ~SimRobot();

  // Use `program` (not owned) instead of the Firmware facade; nullptr = the
  // Firmware. Takes effect at the next start().
  void set_program(Program* program) { program_ = program; }

  // Boot the firmware (construct it and call begin()).
  void start();

  // Power cycle: plant, time, serial queues and firmware restart. The EEPROM
  // is kept unless erase_eeprom. Faults stay until faults_clear().
  void reset(bool erase_eeprom = false);

  // ---- running ---------------------------------------------------------
  // Advance the plant by dt_us and run one firmware iteration.
  void tick(uint32_t dt_us);
  // Advance the plant and the clock without running the firmware (the
  // firmware is hung). Used by the real-time process for loop_hang.
  void coast(uint32_t dt_us);
  // Run cfg.loop_us ticks for `seconds` of virtual time.
  void run_for(double seconds);

  uint64_t now_us() const { return time_us_; }
  double time_s() const { return time_us_ * 1e-6; }
  uint64_t steps() const { return steps_; }

  // ---- host side of the serial links ------------------------------------
  // Bytes from the host to the robot (rx faults apply). Returns bytes taken.
  size_t host_write(romi_fw::Port port, const uint8_t* buf, size_t len);
  // Bytes the robot has sent (up to max). Returns how many.
  size_t host_read(romi_fw::Port port, uint8_t* buf, size_t max);
  size_t host_pending(romi_fw::Port port) const;

  // ---- ground truth ------------------------------------------------------
  Truth truth() const;
  Plant& plant() { return plant_; }
  const Plant& plant() const { return plant_; }

  // ---- fault injection (the control-channel commands) -------------------
  LinkFaults& link(romi_fw::Port p) { return links_[static_cast<int>(p)]; }
  const LinkFaults& link(romi_fw::Port p) const { return links_[static_cast<int>(p)]; }
  void link_close(romi_fw::Port p);
  void link_open(romi_fw::Port p);
  struct LinkEvent {
    romi_fw::Port port;
    bool open;
  };
  // Link state changes since the last call (the pty layer acts on them).
  std::vector<LinkEvent> take_link_events();

  void set_imu_fail(bool on) { imu_fail_ = on; }
  bool imu_fail() const { return imu_fail_; }
  void set_loop_delay_us(uint32_t us) { loop_delay_us_ = us; }
  uint32_t loop_delay_us() const { return loop_delay_us_; }
  void loop_hang_us(uint32_t us);
  // Real-time mode: hang requested and not yet served, in microseconds.
  uint32_t take_pending_hang_us();
  void set_battery_mv(uint16_t mv) { plant_.set_battery_mv(mv); }
  void set_buttons(uint8_t mask) { buttons_ = mask; }
  void faults_clear();

  uint8_t buttons_value() const { return buttons_; }
  uint8_t leds() const { return leds_; }
  int16_t duty_left() const { return duty_l_; }
  int16_t duty_right() const { return duty_r_; }
  const std::string& eeprom_path() const { return cfg_.eeprom_path; }

  // ---- romi_fw::Hal ------------------------------------------------------
  void set_motors(int16_t left, int16_t right) override;
  void read_encoders(int32_t* left, int32_t* right) override;
  bool read_imu(int16_t gyro[3], int16_t accel[3]) override;
  uint32_t micros() override { return static_cast<uint32_t>(time_us_); }
  uint32_t millis() override { return static_cast<uint32_t>(time_us_ / 1000); }
  size_t serial_read(romi_fw::Port port, uint8_t* buf, size_t max) override;
  size_t serial_write(romi_fw::Port port, const uint8_t* buf, size_t len) override;
  uint8_t eeprom_read(uint16_t addr) override;
  void eeprom_write(uint16_t addr, uint8_t value) override;
  uint16_t battery_mv() override;
  uint8_t buttons() override { return buttons_; }
  void set_leds(uint8_t bits) override { leds_ = bits; }

 private:
  void load_eeprom();
  void erase_eeprom();
  void flush_eeprom_byte(uint16_t addr);
  void boot();
  // Drop/corrupt per the link faults. Returns the surviving bytes in `out`.
  void apply_faults(const LinkFaults& lf, int dir, const uint8_t* in, size_t len,
                    std::vector<uint8_t>* out);

  SimConfig cfg_;
  Plant plant_;
  Rng fault_rng_;
  Program* program_;
  std::unique_ptr<romi_fw::Firmware> firmware_;

  uint64_t time_us_;
  uint64_t steps_;
  int16_t duty_l_, duty_r_;
  uint8_t buttons_, leds_;
  bool imu_fail_;
  uint32_t loop_delay_us_;
  uint32_t pending_hang_us_;

  LinkFaults links_[romi_fw::kPortCount];
  std::deque<uint8_t> rx_[romi_fw::kPortCount];  // host -> robot
  std::deque<uint8_t> tx_[romi_fw::kPortCount];  // robot -> host
  std::vector<LinkEvent> link_events_;

  uint8_t eeprom_[romi_fw::kEepromSize];
};

}  // namespace romi_sim

#endif  // ROMI_SIM_SIM_ROBOT_H
