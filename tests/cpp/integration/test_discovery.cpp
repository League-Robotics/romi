// Byte-level discovery and link behaviour of the whole firmware (spec 3.5,
// 14.2): USB only, UART only, both; non-blocking when nobody listens.
#include "doctest/doctest.h"
#include "integration/support/rig.h"

using namespace itest;

namespace {
size_t count_type(const Rx& r, uint8_t type, size_t from = 0) {
  size_t n = 0;
  for (size_t i = from; i < r.frames.size(); ++i) n += r.frames[i].type == type;
  return n;
}
}  // namespace

TEST_CASE("integration: both ports announce at boot, no telemetry before HELLO") {
  Rig r;
  r.run(0.5);
  REQUIRE(r.usb().lines.size() == 1);
  REQUIRE(r.uart().lines.size() == 1);
  CHECK(r.usb().lines[0] == "DEVICE:ROMI:robot:romi:00000000");
  CHECK(r.uart().lines[0] == r.usb().lines[0]);
  CHECK(r.usb().frames.empty());
  CHECK(r.uart().frames.empty());
}

TEST_CASE("integration: discovery on USB only") {
  Rig r;
  r.run(0.1);
  r.hello(Port::Usb);
  r.run(0.2);
  CHECK(r.usb().lines.size() == 2);    // boot announcement + HELLO reply
  CHECK(r.uart().lines.size() == 1);   // the UART only heard the boot line
  CHECK(r.usb().lines[1].compare(0, 7, "DEVICE:") == 0);
  CHECK(count_type(r.usb(), MSG_TLM_FAST) >= 8);
  CHECK(r.uart().frames.empty());
}

TEST_CASE("integration: discovery on the UART only") {
  Rig r;
  r.run(0.1);
  r.hello(Port::Uart);
  r.run(1.2);
  CHECK(r.uart().lines.size() == 2);
  CHECK(r.usb().lines.size() == 1);
  CHECK(count_type(r.uart(), MSG_TLM_FAST) >= 40);
  CHECK(count_type(r.uart(), MSG_TLM_SLOW) >= 1);
  CHECK(r.usb().frames.empty());
  // Commands work on the active port.
  CHECK(r.command(config(), Port::Uart) == ST_OK);
}

TEST_CASE("integration: both ports, the latest HELLO owns telemetry and commands") {
  Rig r;
  r.run(0.1);
  r.hello(Port::Usb);
  r.run(0.2);
  CHECK(r.command(config(), Port::Usb) == ST_OK);
  r.hello(Port::Uart);
  r.run(0.1);
  const size_t usb_frames = r.usb().frames.size();
  r.run(0.5);
  CHECK(r.usb().frames.size() == usb_frames);       // USB went quiet
  CHECK(count_type(r.uart(), MSG_TLM_FAST) >= 20);
  // A command on the inactive port is ignored (no ACK), on the active one works.
  Message st = cmd(MSG_STOP);
  st.seq = 78;
  r.send_frame(Port::Usb, st);
  r.run(0.2);
  CHECK(count_type(r.usb(), MSG_ACK, usb_frames) == 0);
  CHECK(r.command(cmd(MSG_STOP), Port::Uart) == ST_OK);
  // HELLO back on USB moves everything back; seq restarts at 1.
  r.hello(Port::Usb);
  r.run(0.2);
  CHECK(r.command(cmd(MSG_STOP), Port::Usb) == ST_OK);
}

TEST_CASE("integration: a repeated seq is re-ACKed, not re-executed") {
  Rig r;
  r.hello(Port::Usb);
  r.run(0.1);
  Message m = config();
  m.seq = 1;
  r.send_frame(Port::Usb, m);
  r.run(0.05);
  r.send_frame(Port::Usb, m);   // a resend: the ACK was "lost"
  r.run(0.05);
  size_t acks = 0;
  for (size_t i = 0; i < r.usb().frames.size(); ++i)
    if (r.usb().frames[i].type == MSG_ACK && r.usb().frames[i].seq == 1) {
      ++acks;
      CHECK(r.usb().frames[i].body.ack.status == ST_OK);
    }
  CHECK(acks == 2);
  // TLM_FAST repeats the last processed seq and status.
  CHECK(r.fast().ack_seq == 1);
  CHECK(r.fast().ack_status == ST_OK);
}

TEST_CASE("integration: nobody listening never blocks the firmware") {
  romi_sim::SimConfig cfg;
  cfg.serial_buffer = 64;   // tiny tx queue that nobody drains
  Rig r(cfg);
  // Drive the host side by hand and never read: the robot must keep running.
  r.hello(Port::Usb);
  Message m = config();
  m.seq = 1;
  r.send_frame(Port::Usb, m);
  r.robot.run_for(1.0);
  Message j = jog(200, 200, 2000);
  j.seq = 2;
  r.send_frame(Port::Usb, j);
  r.robot.run_for(1.0);
  CHECK(r.robot.now_us() == 2000000);
  CHECK(r.robot.truth().vl > 0.15);   // the jog executed although tx was full
  CHECK(r.robot.truth().x > 0.1);
  // Drain what fits, then the link still works.
  r.pump();
  r.run(0.2);
  CHECK(r.command(cmd(MSG_STOP)) == ST_OK);
}

TEST_CASE("integration: SET_IDENTITY persists and is announced") {
  Rig r;
  r.hello(Port::Usb);
  r.run(0.05);
  Message m = cmd(MSG_SET_IDENTITY);
  m.body.set_identity.uid = 0xCAFE0001;
  m.body.set_identity.name_len = 5;
  memcpy(m.body.set_identity.name, "bobby", 5);
  CHECK(r.command(m) == ST_OK);
  r.hello(Port::Usb);
  r.run(0.1);
  REQUIRE(!r.usb().lines.empty());
  CHECK(r.usb().lines.back() == "DEVICE:ROMI:robot:bobby:CAFE0001");
  // Survives a power cycle (EEPROM kept).
  r.robot.reset();
  r.usb() = Rx();
  r.run(0.1);
  REQUIRE(!r.usb().lines.empty());
  CHECK(r.usb().lines.back() == "DEVICE:ROMI:robot:bobby:CAFE0001");
}
