// Frame-level fault tolerance of the whole firmware: corruption, drops,
// garbage and oversize input never wedge it, crc_errors / rx_overruns count,
// and one clean resend recovers. Also loop overruns and IMU faults.
#include <stdlib.h>

#include "doctest/doctest.h"
#include "integration/support/rig.h"

using namespace itest;

namespace {
// Deterministic pseudo-random bytes (the tests must not flake).
struct Lcg {
  uint32_t s;
  explicit Lcg(uint32_t seed) : s(seed) {}
  uint8_t next() {
    s = s * 1664525u + 1013904223u;
    return static_cast<uint8_t>(s >> 24);
  }
};
}  // namespace

TEST_CASE("faults: one corrupted frame is counted, the resend recovers") {
  Rig r;
  r.configure();
  Message m = cmd(MSG_SET_POSE);
  m.body.set_pose.x = 5000;
  m.seq = r.take_seq();
  uint8_t buf[kMaxEncodedFrame];
  const size_t n = encode_frame(m, buf, sizeof(buf));
  buf[n / 2] ^= 0x10;   // one flipped bit mid-frame
  r.robot.host_write(Port::Usb, buf, n);
  r.run(0.1);
  CHECK(r.fast().x != 5000);   // not executed
  r.run(1.1);
  CHECK(r.slow().crc_errors == 1);
  // The Pi resends the same seq: executed and ACKed at once.
  const size_t from = r.usb().frames.size();
  r.send_frame(Port::Usb, m);
  r.run(0.05);
  bool acked = false;
  for (size_t i = from; i < r.usb().frames.size(); ++i)
    acked |= r.usb().frames[i].type == MSG_ACK && r.usb().frames[i].seq == m.seq;
  CHECK(acked);
  r.run(0.1);
  CHECK(r.fast().x == 5000);
}

TEST_CASE("faults: random corruption and drops on the link never wedge the firmware") {
  Rig r;
  r.configure();
  r.robot.link(Port::Usb).corrupt[0] = 0.02;
  r.robot.link(Port::Usb).drop[0] = 0.005;
  r.robot.link(Port::Usb).corrupt[1] = 0.01;
  int acked = 0;
  for (int i = 0; i < 40; ++i) {
    Message m = cmd(MSG_SET_POSE);
    m.body.set_pose.x = 1000 + i;
    m.body.set_pose.y = -i;
    // command() resends the same seq every 100 ms (up to 8 times).
    const int st = r.command(m);
    if (st == ST_OK) ++acked;
    else INFO("command " << i << " -> " << st);
  }
  CHECK(acked == 40);   // every command got through despite the line noise
  r.robot.link(Port::Usb).corrupt[0] = 0;
  r.robot.link(Port::Usb).drop[0] = 0;
  r.robot.link(Port::Usb).corrupt[1] = 0;
  r.run(1.5);
  CHECK(r.slow().crc_errors > 5);   // the firmware saw and counted the damage
  CHECK(r.usb().crc_errors > 0);    // so did the host, on the reports
  // Still fully alive: telemetry flows and a clean command works at once.
  const size_t before = r.usb().frames.size();
  r.run(0.5);
  CHECK(r.usb().frames.size() > before + 15);
  CHECK(r.command(cmd(MSG_STOP)) == ST_OK);
  CHECK(r.fast().x == 1039);
  CHECK(r.fast().y == -39);
}

TEST_CASE("faults: garbage, oversize frames and runaway text lines are survived") {
  Rig r;
  r.configure();
  Lcg g(12345);
  // 6000 random bytes, zeros included.
  std::vector<uint8_t> junk(6000);
  for (size_t i = 0; i < junk.size(); ++i) junk[i] = g.next();
  for (size_t off = 0; off < junk.size(); off += 200) {
    r.robot.host_write(Port::Usb, junk.data() + off, 200);
    r.run(0.01);
  }
  // 300 non-zero bytes with no delimiter (frame overrun), then a delimiter.
  std::vector<uint8_t> big(300, 0x5A);
  r.write_raw(Port::Usb, big);
  r.write_raw(Port::Usb, std::vector<uint8_t>(1, 0));
  // A DEVICE: line that never ends (text overrun), then a delimiter.
  std::string dev = "DEVICE:";
  dev.append(200, 'x');
  r.write_raw(Port::Usb, std::vector<uint8_t>(dev.begin(), dev.end()));
  r.write_raw(Port::Usb, std::vector<uint8_t>(1, 0));
  r.run(1.3);
  // Random runs between zero bytes are mostly longer than a frame (overrun),
  // the short ones fail the length/CRC check.
  CHECK(r.slow().crc_errors + r.slow().rx_overruns > 20);
  CHECK(r.slow().rx_overruns >= 2);
  // Not wedged: the next clean frame is executed and ACKed.
  CHECK(r.command(cmd(MSG_STOP)) == ST_OK);
  r.command(jog(200, 200, 1000));
  r.run(0.6);
  CHECK(r.robot.truth().vl > 0.1);
  // And a HELLO still re-discovers.
  const size_t lines = r.usb().lines.size();
  r.hello(Port::Usb);
  r.run(0.1);
  CHECK(r.usb().lines.size() == lines + 1);
}

TEST_CASE("faults: corruption of the telemetry stream is survived by the host parser") {
  Rig r;
  r.configure();
  r.robot.link(Port::Usb).corrupt[1] = 0.02;
  r.robot.link(Port::Usb).drop[1] = 0.01;
  r.run(3.0);
  r.robot.link(Port::Usb).corrupt[1] = 0;
  r.robot.link(Port::Usb).drop[1] = 0;
  const size_t before = r.usb().frames.size();
  r.run(1.0);
  CHECK(r.usb().frames.size() > before + 40);   // 50 Hz again, nothing wedged
  CHECK(r.usb().crc_errors > 0);
}

TEST_CASE("faults: a slow loop is counted as loop overruns") {
  Rig r;
  r.configure();
  r.run(1.2);
  const uint16_t before = r.slow().loop_overruns;
  r.robot.set_loop_delay_us(40000);   // every iteration takes 40 ms longer
  r.run(0.6);
  r.robot.set_loop_delay_us(0);
  r.run(1.5);
  CHECK(r.slow().loop_overruns > before);
  // Motion still works, with the control loop at a quarter of its rate.
  CHECK(r.command(cmd(MSG_STOP)) == ST_OK);
}

TEST_CASE("faults: an IMU that stops answering is flagged and the robot still drives") {
  Rig r;
  r.configure();
  r.robot.set_imu_fail(true);
  r.run(0.3);
  CHECK((r.fast().flags & FLAG_IMU_FAULT) != 0);
  r.run(1.2);
  CHECK(r.slow().i2c_errors > 0);
  r.trapezoid(250, 250, 0.5, 0.6);   // encoders alone carry the heading
  r.settle();
  CHECK(fabs(r.robot.truth().x - 0.250 * 1.1) < 0.02);
  r.robot.set_imu_fail(false);
  r.run(0.3);
  CHECK((r.fast().flags & FLAG_IMU_FAULT) == 0);
}
