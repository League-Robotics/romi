// Level 1 (spec 16): the C++ codec reproduces protocol/vectors/frames.json
// byte for byte, and the stream parser reproduces the stream cases.
#include <cstring>
#include <string>
#include <vector>

#include "codec/support/minijson.h"
#include "doctest/doctest.h"
#include "romi_fw/messages.h"

using namespace romi_fw;
using minijson::Value;

namespace {

std::string vectors_path() {
  std::string f = __FILE__;   // .../tests/cpp/codec/test_codec_vectors.cpp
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
    char c = s[i];
    int d = (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10
          : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1;
    if (d < 0) continue;
    if (hi < 0) hi = d; else { r.push_back(static_cast<uint8_t>(hi * 16 + d)); hi = -1; }
  }
  return r;
}

uint8_t type_of(const std::string& n) {
  struct E { const char* n; uint8_t t; };
  static const E tab[] = {
    {"JOG", MSG_JOG}, {"SEG", MSG_SEG}, {"STOP", MSG_STOP}, {"ESTOP", MSG_ESTOP},
    {"ESTOP_CLEAR", MSG_ESTOP_CLEAR}, {"CONFIG", MSG_CONFIG},
    {"SET_IDENTITY", MSG_SET_IDENTITY}, {"SET_POSE", MSG_SET_POSE},
    {"SET_LEDS", MSG_SET_LEDS}, {"ACK", MSG_ACK}, {"TLM_FAST", MSG_TLM_FAST},
    {"TLM_SLOW", MSG_TLM_SLOW}, {"SEG_DONE", MSG_SEG_DONE}};
  for (size_t i = 0; i < sizeof(tab) / sizeof(tab[0]); ++i)
    if (n == tab[i].n) return tab[i].t;
  FAIL("unknown frame " << n);
  return 0;
}

// Build a Message from a vector's logical fields.
Message build(const Value& vec) {
  Message m;
  std::memset(&m, 0, sizeof(m));
  m.type = type_of(vec.at("frame").s);
  m.seq = static_cast<uint8_t>(vec.at("seq").i);
  const Value& f = vec.at("fields");
#define I(name) f.at(#name).i
  Message::Body& b = m.body;
  switch (m.type) {
    case MSG_JOG:
      b.jog.vl = I(vl); b.jog.vr = I(vr); b.jog.s = I(s); b.jog.time = I(time); b.jog.flags = I(flags);
      break;
    case MSG_SEG:
      b.seg.vl = I(vl); b.seg.vr = I(vr); b.seg.s = I(s); b.seg.time = I(time); b.seg.flags = I(flags);
      break;
    case MSG_CONFIG:
      b.config.wheel_accel = I(wheel_accel); b.config.track_width = I(track_width);
      b.config.count_len = I(count_len); b.config.tlm_period = I(tlm_period);
      b.config.timeout_margin = I(timeout_margin);
      break;
    case MSG_SET_IDENTITY: {
      const std::string& n = f.at("name").s;
      b.set_identity.uid = I(uid);
      b.set_identity.name_len = static_cast<uint8_t>(n.size());
      for (size_t i = 0; i < n.size(); ++i) b.set_identity.name[i] = static_cast<uint8_t>(n[i]);
      break;
    }
    case MSG_SET_POSE: b.set_pose.x = I(x); b.set_pose.y = I(y); b.set_pose.yaw = I(yaw); break;
    case MSG_SET_LEDS: b.set_leds.mask = I(mask); b.set_leds.values = I(values); break;
    case MSG_ACK: b.ack.status = I(status); break;
    case MSG_TLM_FAST: {
      TlmFast& t = b.tlm_fast;
      t.t = I(t); t.ack_seq = I(ack_seq); t.ack_status = I(ack_status); t.seg_id = I(seg_id);
      t.queue = I(queue); t.flags = I(flags); t.enc_l = I(enc_l); t.enc_r = I(enc_r);
      t.vel_l = I(vel_l); t.vel_r = I(vel_r); t.ref_l = I(ref_l); t.ref_r = I(ref_r);
      t.yaw = I(yaw); t.x = I(x); t.y = I(y);
      for (int i = 0; i < 3; ++i) {
        t.gyro[i] = f.at("gyro").a[i].i;
        t.accel[i] = f.at("accel").a[i].i;
      }
      break;
    }
    case MSG_TLM_SLOW: {
      TlmSlow& t = b.tlm_slow;
      t.battery_mv = I(battery_mv); t.buttons = I(buttons); t.crc_errors = I(crc_errors);
      t.rx_overruns = I(rx_overruns); t.i2c_errors = I(i2c_errors);
      t.loop_overruns = I(loop_overruns); t.impact_count = I(impact_count);
      t.impact_peak = I(impact_peak); t.skid_count = I(skid_count); t.skid_peak = I(skid_peak);
      t.uptime_s = I(uptime_s);
      break;
    }
    case MSG_SEG_DONE:
      b.seg_done.seg_id = I(seg_id); b.seg_done.reason = I(reason); b.seg_done.flags = I(flags);
      b.seg_done.time_diff = I(time_diff); b.seg_done.overshoot = I(overshoot);
      break;
    default: break;
  }
#undef I
  return m;
}

// Field-by-field equality through the wire form: pack both, compare bytes,
// and also compare type/seq. (pack is the only complete field enumeration.)
bool same(const Message& a, const Message& b) {
  uint8_t pa[kMaxPayload], pb[kMaxPayload];
  size_t la = 0, lb = 0;
  return a.type == b.type && a.seq == b.seq && pack(a, pa, sizeof(pa), &la) &&
         pack(b, pb, sizeof(pb), &lb) && la == lb && std::memcmp(pa, pb, la) == 0;
}

const Value& vector_named(const std::string& n) {
  const Value& vs = data().at("vectors");
  for (size_t i = 0; i < vs.a.size(); ++i)
    if (vs.a[i].at("name").s == n) return vs.a[i];
  FAIL("no vector " << n);
  return vs;
}

}  // namespace

TEST_CASE("codec: every frame vector packs, encodes, decodes byte for byte") {
  const Value& vs = data().at("vectors");
  CHECK(vs.a.size() >= 26);
  for (size_t k = 0; k < vs.a.size(); ++k) {
    const Value& vec = vs.a[k];
    INFO("vector " << vec.at("name").s);
    Message m = build(vec);

    uint8_t payload[kMaxPayload];
    size_t plen = 0;
    REQUIRE(pack(m, payload, sizeof(payload), &plen));
    std::vector<uint8_t> want_payload = unhex(vec.at("payload_hex").s);
    REQUIRE(plen == want_payload.size());
    CHECK(std::memcmp(payload, want_payload.data(), plen) == 0);

    uint8_t enc[kMaxEncodedFrame];
    size_t n = encode_frame(m, enc, sizeof(enc));
    std::vector<uint8_t> want = unhex(vec.at("encoded_hex").s);
    REQUIRE(n == want.size());
    CHECK(std::memcmp(enc, want.data(), n) == 0);

    Message d;
    std::memset(&d, 0, sizeof(d));
    REQUIRE(decode_frame(enc, n - 1, &d));
    CHECK(same(d, m));

    Message u;
    std::memset(&u, 0, sizeof(u));
    REQUIRE(unpack(m.type, payload, plen, &u));
    u.seq = m.seq;
    CHECK(same(u, m));
  }
}

TEST_CASE("codec: COBS vectors") {
  const Value& cs = data().at("cobs");
  for (size_t k = 0; k < cs.a.size(); ++k) {
    const Value& c = cs.a[k];
    INFO("cobs " << c.at("name").s);
    std::vector<uint8_t> raw = unhex(c.at("raw_hex").s);
    std::vector<uint8_t> want = unhex(c.at("encoded_hex").s);
    std::vector<uint8_t> out(raw.size() + raw.size() / 254 + 2);
    size_t n = cobs_encode(raw.data(), raw.size(), out.data(), out.size());
    REQUIRE(n == want.size());
    CHECK(std::memcmp(out.data(), want.data(), n) == 0);
    std::vector<uint8_t> back(raw.size() + 1);
    size_t m = cobs_decode(want.data(), want.size(), back.data(), back.size());
    REQUIRE(m == raw.size());
    CHECK(std::memcmp(back.data(), raw.data(), m) == 0);
  }
}

TEST_CASE("codec: COBS and CRC edge cases") {
  uint8_t out[8];
  const uint8_t z = 0;
  CHECK(cobs_encode(&z, 1, out, 1) == 0);        // cap too small
  CHECK(cobs_encode(&z, 1, out, 2) == 2);
  const uint8_t bad1[] = {0x05, 1};
  const uint8_t bad2[] = {0x02, 0x00};
  const uint8_t bad3[] = {0x00};
  CHECK(cobs_decode(bad1, 2, out, 8) == 0);
  CHECK(cobs_decode(bad2, 2, out, 8) == 0);
  CHECK(cobs_decode(bad3, 1, out, 8) == 0);
  CHECK(cobs_decode(bad3, 0, out, 8) == 0);
  const uint8_t big[] = {5, 1, 2, 3, 4};
  CHECK(cobs_decode(big, 5, out, 3) == 0);       // output cap too small
  const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK(crc16(check, 9) == 0x29B1);
  CHECK(crc16(check + 4, 5, crc16(check, 4)) == 0x29B1);   // continuation
}

TEST_CASE("codec: pack/unpack/decode reject bad input") {
  Message m;
  std::memset(&m, 0, sizeof(m));
  uint8_t buf[kMaxPayload];
  size_t n = 0;
  m.type = 0x77;
  CHECK_FALSE(pack(m, buf, sizeof(buf), &n));
  m.type = MSG_TLM_FAST;
  CHECK_FALSE(pack(m, buf, 10, &n));              // cap too small
  m.type = MSG_SET_IDENTITY;
  m.body.set_identity.name_len = kMaxName + 1;
  CHECK_FALSE(pack(m, buf, sizeof(buf), &n));
  uint8_t enc[kMaxEncodedFrame];
  CHECK(encode_frame(m, enc, sizeof(enc)) == 0);
  m.type = MSG_STOP;
  CHECK(encode_frame(m, enc, 4) == 0);            // cap too small
  CHECK(encode_frame(m, enc, 0) == 0);

  Message out;
  const uint8_t two[2] = {0, 0};
  CHECK_FALSE(unpack(MSG_ACK, two, 2, &out));     // wrong length
  CHECK_FALSE(unpack(MSG_ACK, two, 0, &out));
  CHECK_FALSE(unpack(0x77, two, 0, &out));
  uint8_t ident[8] = {1, 0, 0, 0, 3, 'a', 'b', 0};
  CHECK_FALSE(unpack(MSG_SET_IDENTITY, ident, 7, &out));   // name_len 3, 2 bytes
  CHECK(unpack(MSG_SET_IDENTITY, ident, 8, &out));
  CHECK(out.body.set_identity.name_len == 3);
  ident[4] = 17;
  CHECK_FALSE(unpack(MSG_SET_IDENTITY, ident, 8, &out));

  // decode_frame: bad CRC, unknown type, too long
  m.type = MSG_JOG;
  std::memset(&m.body, 0, sizeof(m.body));
  m.seq = 1;
  size_t k = encode_frame(m, enc, sizeof(enc));
  REQUIRE(k > 0);
  CHECK(decode_frame(enc, k - 1, &out));
  enc[1] ^= 1;
  CHECK_FALSE(decode_frame(enc, k - 1, &out));
  uint8_t long_buf[70];
  std::memset(long_buf, 0x41, sizeof(long_buf));
  CHECK_FALSE(decode_frame(long_buf, 64, &out));
}

TEST_CASE("codec: stream vectors (the C++ parser is fed byte at a time)") {
  const Value& cases = data().at("stream");
  CHECK(cases.a.size() >= 15);
  for (size_t k = 0; k < cases.a.size(); ++k) {
    const Value& c = cases.a[k];
    {
      INFO("stream " << c.at("name").s);
      StreamParser p;
      std::vector<Message> frames;
      std::vector<std::string> texts;
      std::vector<int> order;                // 0 frame, 1 text
      for (size_t ci = 0; ci < c.at("input_hex").a.size(); ++ci) {
        std::vector<uint8_t> bytes = unhex(c.at("input_hex").a[ci].s);
        for (size_t i = 0; i < bytes.size(); ++i) {
          ParseEvent e = p.feed(bytes[i]);
          if (e == PARSE_FRAME) { frames.push_back(p.message()); order.push_back(0); }
          if (e == PARSE_TEXT) { texts.push_back(p.text()); order.push_back(1); }
        }
      }
      const Value& evs = c.at("events");
      size_t fi = 0, ti = 0, oi = 0;
      int crc = 0, over = 0;
      for (size_t i = 0; i < evs.a.size(); ++i) {
        const std::string& kind = evs.a[i].at("kind").s;
        if (kind == "crc_error") { ++crc; continue; }
        if (kind == "overrun") { ++over; continue; }
        REQUIRE(oi < order.size());
        if (kind == "frame") {
          REQUIRE(order[oi++] == 0);
          Message want = build(vector_named(evs.a[i].at("vector").s));
          CHECK(same(frames[fi++], want));
        } else {
          REQUIRE(order[oi++] == 1);
          CHECK(texts[ti++] == evs.a[i].at("text").s);
        }
      }
      CHECK(oi == order.size());
      CHECK(p.crc_errors() == crc);
      CHECK(p.overruns() == over);
    }
  }
}
