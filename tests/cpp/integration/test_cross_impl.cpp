// Python-C++ agreement: the frames of protocol/vectors/frames.json (generated
// by the Python codec) are fed byte for byte through the whole C++ firmware.
// The firmware must decode every command exactly as the Python codec encoded
// it, and treat the stream cases (garbage, truncation, oversize, text lines)
// the way the vector file says.
#include <string.h>

#include <string>
#include <vector>

#include "codec/support/minijson.h"
#include "doctest/doctest.h"
#include "integration/support/rig.h"

using namespace itest;
using minijson::Value;

namespace {

std::string vectors_path() {
  std::string f = __FILE__;   // .../tests/cpp/integration/test_cross_impl.cpp
  for (int i = 0; i < 4; ++i) f.erase(f.find_last_of('/'));
  return f + "/protocol/vectors/frames.json";
}

const Value& data() {
  static Value v = minijson::load_file(vectors_path());
  return v;
}

std::vector<uint8_t> unhex(const std::string& s) {
  std::vector<uint8_t> r;
  int hi = -1;
  for (size_t i = 0; i < s.size(); ++i) {
    const char c = s[i];
    const int d = (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10
                : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1;
    if (d < 0) continue;
    if (hi < 0) hi = d;
    else { r.push_back(static_cast<uint8_t>(hi * 16 + d)); hi = -1; }
  }
  return r;
}

const Value& vector_named(const std::string& n) {
  const Value& vs = data().at("vectors");
  for (size_t i = 0; i < vs.a.size(); ++i)
    if (vs.a[i].at("name").s == n) return vs.a[i];
  FAIL("no vector " << n);
  return vs;
}

// Last ACK for `seq` that arrived after frame index `from`, or -1.
int ack_for(const Rx& r, size_t from, uint8_t seq) {
  for (size_t i = r.frames.size(); i > from; --i)
    if (r.frames[i - 1].type == MSG_ACK && r.frames[i - 1].seq == seq)
      return r.frames[i - 1].body.ack.status;
  return -1;
}

}  // namespace

TEST_CASE("cross-impl: every command vector is decoded and answered by the firmware") {
  Rig r;
  r.hello(Port::Usb);
  r.run(0.1);
  const Value& vs = data().at("vectors");
  int commands = 0;
  for (size_t k = 0; k < vs.a.size(); ++k) {
    const Value& vec = vs.a[k];
    const std::string name = vec.at("name").s;
    const uint8_t seq = static_cast<uint8_t>(vec.at("seq").i);
    const std::vector<uint8_t> wire = unhex(vec.at("encoded_hex").s);
    const std::string frame = vec.at("frame").s;
    const bool is_command = frame == "JOG" || frame == "SEG" || frame == "STOP" ||
                            frame == "ESTOP" || frame == "ESTOP_CLEAR" ||
                            frame == "CONFIG" || frame == "SET_IDENTITY" ||
                            frame == "SET_POSE" || frame == "SET_LEDS";
    if (!is_command) continue;
    ++commands;
    INFO("vector " << name);
    const size_t from = r.usb().frames.size();
    r.write_raw(Port::Usb, wire);
    r.run(0.05);
    const int st = ack_for(r.usb(), from, seq);
    if (frame == "JOG") {
      CHECK(st == -1);   // JOG is never ACKed
    } else {
      REQUIRE(st >= 0);
      // The command arrived intact: not an UNKNOWN_TYPE and not a garbled
      // argument (the vectors are all well-formed), except where the vector
      // legitimately hits a state rule.
      CHECK(st != ST_UNKNOWN_TYPE);
      CHECK(st != ST_BAD_ARGUMENT);
    }
    if (name == "seg_replace" || name == "seg_chain_negative" || name == "seg_extremes") {
      CHECK(st == ST_NOT_CONFIGURED);   // CONFIG comes later in the file
    }
    if (frame == "STOP" || frame == "ESTOP" || frame == "ESTOP_CLEAR" || frame == "CONFIG" ||
        frame == "SET_POSE" || frame == "SET_LEDS" || frame == "SET_IDENTITY") {
      CHECK(st == ST_OK);
    }
    if (frame == "SET_POSE") {
      r.run(0.1);
      const Value& f = vec.at("fields");
      CHECK(r.fast().x == f.at("x").i);
      CHECK(r.fast().y == f.at("y").i);
      CHECK(r.fast().yaw == f.at("yaw").i);
    }
    if (frame == "SET_LEDS") {
      const Value& f = vec.at("fields");
      CHECK((r.robot.leds() & f.at("mask").i) == (f.at("values").i & f.at("mask").i));
    }
    if (frame == "ESTOP") {
      r.run(0.05);
      CHECK((r.fast().flags & FLAG_ESTOP_LATCHED) != 0);
    }
    if (frame == "ESTOP_CLEAR") {
      r.run(0.05);
      CHECK((r.fast().flags & FLAG_ESTOP_LATCHED) == 0);
    }
    if (frame == "CONFIG") {
      r.run(0.05);
      CHECK((r.fast().flags & FLAG_CONFIGURED) != 0);
    }
  }
  CHECK(commands >= 12);
  CHECK(r.slow().crc_errors == 0);
  // The last identity the vectors set (max-length name) is announced after HELLO.
  const Value& id = vector_named("set_identity_max_name").at("fields");
  r.hello(Port::Usb);
  r.run(0.1);
  REQUIRE(!r.usb().lines.empty());
  CHECK(r.usb().lines.back().find(id.at("name").s) != std::string::npos);
}

TEST_CASE("cross-impl: the stream cases give the vector file's events through the firmware") {
  const Value& cases = data().at("stream");
  for (size_t k = 0; k < cases.a.size(); ++k) {
    const Value& c = cases.a[k];
    INFO("stream case " << c.at("name").s);
    Rig r;
    r.hello(Port::Usb);
    r.run(0.1);
    const size_t lines0 = r.usb().lines.size();
    int want_crc = 0, want_ovr = 0, want_hello = 0;
    const Value& ev = c.at("events");
    for (size_t i = 0; i < ev.a.size(); ++i) {
      const std::string kind = ev.a[i].at("kind").s;
      if (kind == "crc_error") ++want_crc;
      if (kind == "overrun") ++want_ovr;
      if (kind == "text" && ev.a[i].at("text").s == "HELLO") ++want_hello;
    }
    const Value& in = c.at("input_hex");
    for (size_t i = 0; i < in.a.size(); ++i) {
      r.write_raw(Port::Usb, unhex(in.a[i].s));
      r.run(0.01);
    }
    r.run(1.3);   // let a TLM_SLOW carry the counters
    // After a HELLO the active port may have been re-selected: same port here.
    const TlmSlow& s = r.slow();
    CHECK(s.crc_errors == want_crc);
    CHECK(s.rx_overruns == want_ovr);
    // Each "HELLO" text event is answered with one DEVICE line.
    CHECK(r.usb().lines.size() == lines0 + static_cast<size_t>(want_hello));
  }
}
