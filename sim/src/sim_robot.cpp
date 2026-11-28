#include "romi_sim/sim_robot.h"

#include <stdio.h>
#include <string.h>

namespace romi_sim {

using romi_fw::Port;

namespace {
inline int idx(Port p) { return static_cast<int>(p); }
}  // namespace

SimRobot::SimRobot(const SimConfig& cfg)
    : cfg_(cfg),
      plant_(cfg.plant, cfg.seed),
      fault_rng_(cfg.seed ^ 0xFA017ULL),
      program_(nullptr),
      time_us_(0),
      steps_(0),
      duty_l_(0),
      duty_r_(0),
      buttons_(0),
      leds_(0),
      imu_fail_(false),
      loop_delay_us_(0),
      pending_hang_us_(0) {
  memset(eeprom_, 0xFF, sizeof(eeprom_));
  load_eeprom();
}

SimRobot::~SimRobot() {}

void SimRobot::start() { boot(); }

void SimRobot::boot() {
  firmware_.reset();
  steps_ = 0;
  if (program_) {
    program_->begin(*this);
  } else {
    firmware_.reset(new romi_fw::Firmware(*this));
    firmware_->begin();
  }
}

void SimRobot::reset(bool erase) {
  plant_.reset(cfg_.seed);
  fault_rng_.reseed(cfg_.seed ^ 0xFA017ULL);
  time_us_ = 0;
  duty_l_ = duty_r_ = 0;
  leds_ = 0;
  pending_hang_us_ = 0;
  for (int i = 0; i < romi_fw::kPortCount; ++i) {
    rx_[i].clear();
    tx_[i].clear();
  }
  if (erase) erase_eeprom();
  boot();
}

// ---- running -----------------------------------------------------------

void SimRobot::tick(uint32_t dt_us) {
  plant_.step(dt_us * 1e-6);
  time_us_ += dt_us;
  if (program_) {
    program_->step(*this);
  } else if (firmware_) {
    firmware_->step();
  }
  ++steps_;
  if (cfg_.virtual_delays) {
    const uint32_t extra = loop_delay_us_ + pending_hang_us_;
    pending_hang_us_ = 0;
    if (extra) {
      plant_.step(extra * 1e-6);
      time_us_ += extra;
    }
  }
}

void SimRobot::coast(uint32_t dt_us) {
  plant_.step(dt_us * 1e-6);
  time_us_ += dt_us;
}

void SimRobot::run_for(double seconds) {
  const uint64_t end = time_us_ + static_cast<uint64_t>(seconds * 1e6 + 0.5);
  while (time_us_ < end) {
    const uint64_t left = end - time_us_;
    tick(left < cfg_.loop_us ? static_cast<uint32_t>(left) : cfg_.loop_us);
  }
}

// ---- serial -------------------------------------------------------------

void SimRobot::apply_faults(const LinkFaults& lf, int dir, const uint8_t* in, size_t len,
                            std::vector<uint8_t>* out) {
  out->clear();
  out->reserve(len);
  for (size_t i = 0; i < len; ++i) {
    uint8_t b = in[i];
    if (lf.drop[dir] > 0 && fault_rng_.uniform() < lf.drop[dir]) continue;
    if (lf.corrupt[dir] > 0 && fault_rng_.uniform() < lf.corrupt[dir]) {
      b ^= static_cast<uint8_t>(1u << (fault_rng_.next_u64() & 7));
    }
    out->push_back(b);
  }
}

size_t SimRobot::host_write(Port port, const uint8_t* buf, size_t len) {
  const int p = idx(port);
  if (links_[p].closed) return len;  // lost in the closed link
  std::vector<uint8_t> kept;
  apply_faults(links_[p], 0, buf, len, &kept);
  for (size_t i = 0; i < kept.size(); ++i) rx_[p].push_back(kept[i]);
  return len;
}

size_t SimRobot::host_read(Port port, uint8_t* buf, size_t max) {
  std::deque<uint8_t>& q = tx_[idx(port)];
  size_t n = 0;
  while (n < max && !q.empty()) {
    buf[n++] = q.front();
    q.pop_front();
  }
  return n;
}

size_t SimRobot::host_pending(Port port) const { return tx_[idx(port)].size(); }

size_t SimRobot::serial_read(Port port, uint8_t* buf, size_t max) {
  std::deque<uint8_t>& q = rx_[idx(port)];
  size_t n = 0;
  while (n < max && !q.empty()) {
    buf[n++] = q.front();
    q.pop_front();
  }
  return n;
}

size_t SimRobot::serial_write(Port port, const uint8_t* buf, size_t len) {
  const int p = idx(port);
  if (links_[p].closed) return len;  // nobody there; the bytes vanish
  const size_t room = cfg_.serial_buffer > tx_[p].size() ? cfg_.serial_buffer - tx_[p].size() : 0;
  const size_t accept = len < room ? len : room;
  std::vector<uint8_t> kept;
  apply_faults(links_[p], 1, buf, accept, &kept);
  for (size_t i = 0; i < kept.size(); ++i) tx_[p].push_back(kept[i]);
  return accept;
}

void SimRobot::link_close(Port p) {
  LinkFaults& lf = links_[idx(p)];
  if (lf.closed) return;
  lf.closed = true;
  rx_[idx(p)].clear();
  tx_[idx(p)].clear();
  LinkEvent e = {p, false};
  link_events_.push_back(e);
}

void SimRobot::link_open(Port p) {
  LinkFaults& lf = links_[idx(p)];
  if (!lf.closed) return;
  lf.closed = false;
  LinkEvent e = {p, true};
  link_events_.push_back(e);
}

std::vector<SimRobot::LinkEvent> SimRobot::take_link_events() {
  std::vector<LinkEvent> out;
  out.swap(link_events_);
  return out;
}

// ---- faults ---------------------------------------------------------------

void SimRobot::loop_hang_us(uint32_t us) { pending_hang_us_ += us; }

uint32_t SimRobot::take_pending_hang_us() {
  const uint32_t v = pending_hang_us_;
  pending_hang_us_ = 0;
  return v;
}

void SimRobot::faults_clear() {
  for (int i = 0; i < romi_fw::kPortCount; ++i) {
    const bool was_closed = links_[i].closed;
    links_[i] = LinkFaults();
    if (was_closed) {
      LinkEvent e = {static_cast<Port>(i), true};
      link_events_.push_back(e);
    }
  }
  plant_.set_stall(false, false);
  plant_.set_slip(1.0, 1.0);
  plant_.set_battery_mv(cfg_.plant.nominal_battery_mv);
  imu_fail_ = false;
  loop_delay_us_ = 0;
  pending_hang_us_ = 0;
}

// ---- Hal sensors/actuators ------------------------------------------------

void SimRobot::set_motors(int16_t left, int16_t right) {
  if (left > romi_fw::kDutyMax) left = romi_fw::kDutyMax;
  if (left < -romi_fw::kDutyMax) left = -romi_fw::kDutyMax;
  if (right > romi_fw::kDutyMax) right = romi_fw::kDutyMax;
  if (right < -romi_fw::kDutyMax) right = -romi_fw::kDutyMax;
  duty_l_ = left;
  duty_r_ = right;
  plant_.set_duty(left, right);
}

void SimRobot::read_encoders(int32_t* left, int32_t* right) {
  *left = plant_.encoder_left();
  *right = plant_.encoder_right();
}

bool SimRobot::read_imu(int16_t gyro[3], int16_t accel[3]) {
  if (imu_fail_) return false;
  plant_.read_imu(gyro, accel);
  return true;
}

uint16_t SimRobot::battery_mv() {
  const double mv = plant_.battery_mv();
  return mv < 0 ? 0 : (mv > 65535 ? 65535 : static_cast<uint16_t>(mv + 0.5));
}

Truth SimRobot::truth() const {
  Truth t;
  t.t = time_us_ * 1e-6;
  t.x = plant_.pose().x;
  t.y = plant_.pose().y;
  t.yaw = plant_.pose().yaw;
  t.vl = plant_.wheel_speed_left();
  t.vr = plant_.wheel_speed_right();
  return t;
}

// ---- EEPROM -----------------------------------------------------------------

void SimRobot::load_eeprom() {
  if (cfg_.eeprom_path.empty()) return;
  FILE* f = fopen(cfg_.eeprom_path.c_str(), "rb");
  if (f) {
    uint8_t tmp[romi_fw::kEepromSize];
    const size_t n = fread(tmp, 1, sizeof(tmp), f);
    fclose(f);
    if (n == sizeof(tmp)) {
      memcpy(eeprom_, tmp, sizeof(tmp));
      return;
    }
  }
  erase_eeprom();  // missing or wrong-sized: create it filled with 0xFF
}

void SimRobot::erase_eeprom() {
  memset(eeprom_, 0xFF, sizeof(eeprom_));
  if (cfg_.eeprom_path.empty()) return;
  FILE* f = fopen(cfg_.eeprom_path.c_str(), "wb");
  if (f) {
    fwrite(eeprom_, 1, sizeof(eeprom_), f);
    fclose(f);
  }
}

void SimRobot::flush_eeprom_byte(uint16_t addr) {
  if (cfg_.eeprom_path.empty()) return;
  FILE* f = fopen(cfg_.eeprom_path.c_str(), "r+b");
  if (!f) f = fopen(cfg_.eeprom_path.c_str(), "wb");
  if (!f) return;
  fseek(f, addr, SEEK_SET);
  fputc(eeprom_[addr], f);
  fclose(f);
}

uint8_t SimRobot::eeprom_read(uint16_t addr) {
  return addr < romi_fw::kEepromSize ? eeprom_[addr] : 0xFF;
}

void SimRobot::eeprom_write(uint16_t addr, uint8_t value) {
  if (addr >= romi_fw::kEepromSize) return;
  if (eeprom_[addr] == value) return;
  eeprom_[addr] = value;
  flush_eeprom_byte(addr);
}

}  // namespace romi_sim
