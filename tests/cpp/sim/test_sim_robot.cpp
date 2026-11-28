// SimRobot in stepped (virtual time) mode with in-test firmwares: the Hal
// contract, determinism, serial links, EEPROM and every fault.
#include <stdio.h>
#include <unistd.h>

#include <math.h>
#include <string>
#include <vector>

#include "doctest/doctest.h"
#include "romi_sim/bench_program.h"
#include "romi_sim/sim_robot.h"
#include "sim/support_programs.h"

using romi_fw::Port;
using romi_sim::BenchProgram;
using romi_sim::SimConfig;
using romi_sim::SimRobot;

namespace {
double steady(const romi_sim::PlantParams& p, int duty) {
  return (duty - p.dead_band_duty) / (1000.0 - p.dead_band_duty) * p.max_speed_mps;
}
double lag_distance(double v, double tau, double t) { return v * (t - tau * (1 - exp(-t / tau))); }

std::vector<uint8_t> echo(SimRobot& r, Port port, const std::vector<uint8_t>& in) {
  r.host_write(port, in.data(), in.size());
  r.run_for(0.01);
  std::vector<uint8_t> out(in.size() + 16);
  out.resize(r.host_read(port, out.data(), out.size()));
  return out;
}

std::string temp_path(const char* tag) {
  char buf[64];
  snprintf(buf, sizeof(buf), "/tmp/romi_sim_test_%s_%d.bin", tag, static_cast<int>(getpid()));
  return buf;
}
}  // namespace

TEST_CASE("sim robot: the default Firmware runs") {
  SimRobot robot;
  robot.start();
  robot.run_for(0.1);
  CHECK(robot.now_us() == 100000);
}

TEST_CASE("sim robot: virtual time is exact and deterministic") {
  ConstantDrive prog(600, 600);
  SimRobot a, b;
  a.set_program(&prog);
  ConstantDrive prog2(600, 600);
  b.set_program(&prog2);
  a.start();
  b.start();
  a.run_for(1.0);
  b.run_for(1.0);
  CHECK(a.now_us() == 1000000);
  CHECK(a.micros() == 1000000);
  CHECK(a.millis() == 1000);
  CHECK(a.steps() == 1000);
  CHECK(a.truth().x == b.truth().x);  // bit for bit
  CHECK(a.truth().vl == b.truth().vl);
  CHECK(prog.enc_l == prog2.enc_l);
  int16_t ga[3], aa[3], gb[3], ab[3];
  a.read_imu(ga, aa);
  b.read_imu(gb, ab);
  for (int i = 0; i < 3; ++i) {
    CHECK(ga[i] == gb[i]);
    CHECK(aa[i] == ab[i]);
  }
}

TEST_CASE("sim robot: micros() wraps at 2^32 like the 32U4's") {
  SimRobot robot;
  robot.start();
  robot.tick(0);
  // ~71.6 minutes of virtual time in big ticks
  for (int i = 0; i < 4300; ++i) robot.tick(1000000);
  CHECK(robot.micros() == static_cast<uint32_t>(4300ULL * 1000000ULL));
  CHECK(robot.now_us() > 0xFFFFFFFFULL);
}

TEST_CASE("sim robot: wheel speed and pose match closed form") {
  SimConfig cfg;
  ConstantDrive prog(600, 600);
  SimRobot robot(cfg);
  robot.set_program(&prog);
  robot.start();
  robot.run_for(1.0);
  const double v = steady(cfg.plant, 600);
  // The program sets the duty at the end of the first 1 ms tick.
  const double t = 0.999;
  CHECK(robot.truth().vl == doctest::Approx(v * (1 - exp(-t / cfg.plant.tau_s))).epsilon(1e-6));
  CHECK(robot.truth().x == doctest::Approx(lag_distance(v, cfg.plant.tau_s, t)).epsilon(1e-6));
  CHECK(std::fabs(robot.truth().y) < 1e-9);
  CHECK(robot.truth().t == doctest::Approx(1.0));
  CHECK(static_cast<double>(prog.enc_l) ==
        doctest::Approx(lag_distance(v, cfg.plant.tau_s, t) * cfg.plant.counts_per_m).epsilon(1e-3));
  CHECK(robot.duty_left() == 600);
}

TEST_CASE("sim robot: differential-drive turn") {
  SimConfig cfg;
  ConstantDrive prog(-500, 500);
  SimRobot robot(cfg);
  robot.set_program(&prog);
  robot.start();
  robot.run_for(2.0);
  const double v = steady(cfg.plant, 500);
  const double yaw = 2 * lag_distance(v, cfg.plant.tau_s, 1.999) / cfg.plant.wheel_base_m;
  CHECK(robot.truth().yaw == doctest::Approx(yaw).epsilon(1e-6));
  CHECK(std::fabs(robot.truth().x) < 1e-6);
}

TEST_CASE("sim robot: serial echo both ways on both ports") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  const std::vector<uint8_t> msg = {0x7E, 0x00, 0xFF, 'a', 'b'};
  CHECK(echo(robot, Port::Usb, msg) == msg);
  CHECK(echo(robot, Port::Uart, msg) == msg);
  // the other port stays quiet
  uint8_t b[8];
  CHECK(robot.host_read(Port::Uart, b, sizeof(b)) == 0);
}

TEST_CASE("sim robot: serial_write never blocks when nobody reads") {
  SimConfig cfg;
  cfg.serial_buffer = 100;
  SimRobot robot(cfg);
  ConstantDrive quiet(0, 0);  // the real firmware would announce at boot
  robot.set_program(&quiet);
  robot.start();
  uint8_t data[300] = {0};
  CHECK(robot.serial_write(Port::Usb, data, 300) == 100);  // room for 100
  CHECK(robot.serial_write(Port::Usb, data, 10) == 0);     // full: accepted none
  CHECK(robot.host_pending(Port::Usb) == 100);
  uint8_t out[300];
  CHECK(robot.host_read(Port::Usb, out, sizeof(out)) == 100);
  CHECK(robot.serial_write(Port::Usb, data, 10) == 10);
}

TEST_CASE("sim robot: fault corrupt flips bits at the given rate") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.link(Port::Usb).corrupt[0] = 1.0;  // rx: every byte gets one bit flipped
  const std::vector<uint8_t> msg(200, 0x55);
  const std::vector<uint8_t> got = echo(robot, Port::Usb, msg);
  REQUIRE(got.size() == msg.size());
  for (size_t i = 0; i < got.size(); ++i) {
    const uint8_t d = got[i] ^ 0x55;
    CHECK(d != 0);
    CHECK((d & (d - 1)) == 0);  // exactly one bit
  }
  // A 10% rate corrupts roughly 10% of 4000 bytes.
  robot.link(Port::Usb).corrupt[0] = 0.1;
  const std::vector<uint8_t> big(4000, 0x00);
  robot.host_write(Port::Usb, big.data(), big.size());
  std::vector<uint8_t> out;
  uint8_t buf[512];
  for (int i = 0; i < 100; ++i) {
    robot.run_for(0.002);
    const size_t n = robot.host_read(Port::Usb, buf, sizeof(buf));
    out.insert(out.end(), buf, buf + n);
  }
  REQUIRE(out.size() == big.size());
  int bad = 0;
  for (size_t i = 0; i < out.size(); ++i) bad += out[i] != 0;
  CHECK(bad > 300);
  CHECK(bad < 500);
  // tx direction is separate
  robot.link(Port::Usb).corrupt[0] = 0;
  robot.link(Port::Usb).corrupt[1] = 1.0;
  CHECK(echo(robot, Port::Usb, msg) != msg);
}

TEST_CASE("sim robot: fault drop removes bytes") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.link(Port::Uart).drop[0] = 1.0;
  CHECK(echo(robot, Port::Uart, std::vector<uint8_t>(50, 1)).empty());
  robot.link(Port::Uart).drop[0] = 0.0;
  robot.link(Port::Uart).drop[1] = 0.5;
  const std::vector<uint8_t> msg(1000, 9);
  robot.host_write(Port::Uart, msg.data(), msg.size());
  std::vector<uint8_t> out(2000);
  size_t total = 0;
  for (int i = 0; i < 100; ++i) {
    robot.run_for(0.002);
    total += robot.host_read(Port::Uart, out.data(), out.size());
  }
  CHECK(total > 400);
  CHECK(total < 600);
}

TEST_CASE("sim robot: link close loses bytes and reports; open restores") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.link_close(Port::Usb);
  std::vector<SimRobot::LinkEvent> ev = robot.take_link_events();
  REQUIRE(ev.size() == 1);
  CHECK(ev[0].port == Port::Usb);
  CHECK(!ev[0].open);
  CHECK(echo(robot, Port::Usb, std::vector<uint8_t>(10, 3)).empty());
  CHECK(echo(robot, Port::Uart, std::vector<uint8_t>(10, 3)).size() == 10);  // other link fine
  robot.link_open(Port::Usb);
  ev = robot.take_link_events();
  REQUIRE(ev.size() == 1);
  CHECK(ev[0].open);
  CHECK(echo(robot, Port::Usb, std::vector<uint8_t>(10, 3)).size() == 10);
}

TEST_CASE("sim robot: stall blocks a wheel and its encoder") {
  BenchProgram bench;
  bench.set_duty(600, 600);
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.plant().set_stall(true, false);
  robot.run_for(1.0);
  CHECK(robot.truth().vl == 0.0);
  CHECK(bench.enc_l == 0);
  CHECK(bench.enc_r > 1000);
  CHECK(robot.truth().yaw > 0.1);
}

TEST_CASE("sim robot: slip counts encoders but moves the robot less") {
  BenchProgram a, b;
  a.set_duty(600, 600);
  b.set_duty(600, 600);
  SimRobot ref, slip;
  ref.set_program(&a);
  slip.set_program(&b);
  ref.start();
  slip.start();
  slip.plant().set_slip(0.4, 0.4);
  ref.run_for(1.0);
  slip.run_for(1.0);
  CHECK(a.enc_l == b.enc_l);
  CHECK(slip.truth().x == doctest::Approx(0.4 * ref.truth().x).epsilon(1e-9));
}

TEST_CASE("sim robot: push moves the robot without the encoders knowing") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.plant().push(0.4, 0, 0, 0.03);
  robot.run_for(1.0);
  CHECK(robot.truth().x > 0.04);
  CHECK(bench.enc_l == 0);
  CHECK(bench.enc_r == 0);
}

TEST_CASE("sim robot: battery sag scales the drive and the reading") {
  BenchProgram bench;
  bench.set_duty(800, 800);
  SimRobot full, sag;
  BenchProgram bench2;
  bench2.set_duty(800, 800);
  full.set_program(&bench);
  sag.set_program(&bench2);
  full.start();
  sag.start();
  sag.set_battery_mv(5000);
  full.run_for(2.0);
  sag.run_for(2.0);
  CHECK(bench.battery_mv == 7500);
  CHECK(bench2.battery_mv == 5000);
  CHECK(sag.truth().vl == doctest::Approx(full.truth().vl * 5000.0 / 7500.0).epsilon(1e-3));
}

TEST_CASE("sim robot: IMU failure") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.run_for(0.01);
  CHECK(bench.imu_ok);
  robot.set_imu_fail(true);
  robot.run_for(0.01);
  CHECK(!bench.imu_ok);
  int16_t g[3], a[3];
  CHECK(!robot.read_imu(g, a));
  robot.set_imu_fail(false);
  robot.run_for(0.01);
  CHECK(bench.imu_ok);
}

TEST_CASE("sim robot: loop delay and hang stretch the iteration gap") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.run_for(0.1);
  CHECK(robot.steps() == 100);
  CHECK(bench.max_gap_us == 1000);
  robot.set_loop_delay_us(4000);
  const uint64_t before = robot.steps();
  robot.run_for(1.0);
  const uint64_t its = robot.steps() - before;
  CHECK(its >= 195);
  CHECK(its <= 205);  // 5 ms per iteration instead of 1 ms
  CHECK(bench.max_gap_us == 5000);
  robot.set_loop_delay_us(0);
  bench.max_gap_us = 0;
  robot.loop_hang_us(250000);
  robot.run_for(0.5);
  CHECK(bench.max_gap_us == 251000);
}

TEST_CASE("sim robot: buttons and LEDs") {
  BenchProgram bench;
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.set_buttons(0x05);
  robot.run_for(0.01);
  CHECK(bench.buttons == 0x05);
  robot.set_leds(romi_fw::kLedRed | romi_fw::kLedGreen);
  CHECK(robot.leds() == 0x06);
}

TEST_CASE("sim robot: faults_clear switches everything off") {
  BenchProgram bench;
  bench.set_duty(600, 600);
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.link(Port::Usb).drop[0] = 1;
  robot.link_close(Port::Uart);
  robot.plant().set_stall(true, true);
  robot.plant().set_slip(0.1, 0.1);
  robot.set_battery_mv(4000);
  robot.set_imu_fail(true);
  robot.set_loop_delay_us(5000);
  robot.faults_clear();
  CHECK(robot.link(Port::Usb).drop[0] == 0);
  CHECK(!robot.link(Port::Uart).closed);
  CHECK(!robot.plant().stall_left());
  CHECK(robot.plant().slip_left() == 1.0);
  CHECK(!robot.imu_fail());
  CHECK(robot.loop_delay_us() == 0);
  robot.run_for(1.0);
  CHECK(robot.truth().vl > 0.2);
}

TEST_CASE("sim robot: EEPROM persists in its file across restarts") {
  const std::string path = temp_path("eeprom");
  remove(path.c_str());
  SimConfig cfg;
  cfg.eeprom_path = path;
  {
    SimRobot robot(cfg);
    CHECK(robot.eeprom_read(0) == 0xFF);  // erased
    CHECK(robot.eeprom_read(1023) == 0xFF);
    robot.eeprom_write(0, 0x12);
    robot.eeprom_write(1023, 0xAB);
    robot.eeprom_write(1024, 0x55);  // out of range: ignored
  }
  FILE* f = fopen(path.c_str(), "rb");
  REQUIRE(f);
  uint8_t raw[1100];
  CHECK(fread(raw, 1, sizeof(raw), f) == 1024);  // exactly the EEPROM size
  fclose(f);
  CHECK(raw[0] == 0x12);
  CHECK(raw[1023] == 0xAB);
  CHECK(raw[500] == 0xFF);
  {
    SimRobot robot(cfg);  // "restart"
    CHECK(robot.eeprom_read(0) == 0x12);
    CHECK(robot.eeprom_read(1023) == 0xAB);
    robot.start();
    robot.reset(false);  // power cycle keeps it
    CHECK(robot.eeprom_read(0) == 0x12);
    robot.reset(true);   // erase
    CHECK(robot.eeprom_read(0) == 0xFF);
  }
  {
    SimRobot robot(cfg);
    CHECK(robot.eeprom_read(1023) == 0xFF);
  }
  remove(path.c_str());
}

TEST_CASE("sim robot: reset restores pose and restarts the program") {
  BenchProgram bench;
  bench.set_duty(600, 600);
  SimRobot robot;
  robot.set_program(&bench);
  robot.start();
  robot.run_for(1.0);
  CHECK(robot.truth().x > 0.1);
  robot.reset(false);
  CHECK(robot.truth().x == 0.0);
  CHECK(robot.truth().t == 0.0);
  CHECK(robot.duty_left() == 0);
  CHECK(robot.steps() == 0);
}
