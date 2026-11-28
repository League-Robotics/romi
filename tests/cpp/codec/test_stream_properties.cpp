// Stream parser properties: frames are never mistaken for text, garbage
// resynchronises on the next 0x00, counters count.
#include <cstdlib>
#include <cstring>

#include "doctest/doctest.h"
#include "romi_fw/messages.h"

using namespace romi_fw;

namespace {

uint32_t g_state = 12345;
uint32_t rnd() { g_state = g_state * 1664525u + 1013904223u; return g_state >> 8; }

Message random_message() {
  static const uint8_t types[] = {MSG_JOG, MSG_SEG, MSG_STOP, MSG_ESTOP, MSG_ESTOP_CLEAR,
                                  MSG_CONFIG, MSG_SET_IDENTITY, MSG_SET_POSE, MSG_SET_LEDS,
                                  MSG_ACK, MSG_TLM_FAST, MSG_TLM_SLOW, MSG_SEG_DONE};
  Message m;
  std::memset(&m, 0, sizeof(m));
  m.type = types[rnd() % sizeof(types)];
  m.seq = static_cast<uint8_t>(rnd());
  uint8_t* body = reinterpret_cast<uint8_t*>(&m.body);
  for (size_t i = 0; i < sizeof(m.body); ++i) body[i] = static_cast<uint8_t>(rnd());
  if (m.type == MSG_SET_IDENTITY) m.body.set_identity.name_len = rnd() % (kMaxName + 1);
  return m;
}

size_t feed_all(StreamParser& p, const uint8_t* d, size_t n, int* frames, int* texts) {
  size_t last = 0;
  for (size_t i = 0; i < n; ++i) {
    ParseEvent e = p.feed(d[i]);
    if (e == PARSE_FRAME) { ++*frames; last = i; }
    if (e == PARSE_TEXT) ++*texts;
  }
  return last;
}

}  // namespace

TEST_CASE("stream: random frames never start with H or D and always parse") {
  for (int i = 0; i < 5000; ++i) {
    Message m = random_message();
    uint8_t enc[kMaxEncodedFrame];
    size_t n = encode_frame(m, enc, sizeof(enc));
    REQUIRE(n > 0);
    CHECK(enc[0] != 'H');
    CHECK(enc[0] != 'D');
    StreamParser p;
    int frames = 0, texts = 0;
    feed_all(p, enc, n, &frames, &texts);
    CHECK(frames == 1);
    CHECK(texts == 0);
    CHECK(p.crc_errors() == 0);
    CHECK(p.overruns() == 0);
  }
}

TEST_CASE("stream: garbage never swallows the frame after its delimiter") {
  uint8_t good[kMaxEncodedFrame];
  Message m;
  std::memset(&m, 0, sizeof(m));
  m.type = MSG_STOP;
  m.seq = 9;
  size_t gn = encode_frame(m, good, sizeof(good));
  for (int i = 0; i < 500; ++i) {
    uint8_t buf[300];
    size_t junk = rnd() % 200;
    for (size_t k = 0; k < junk; ++k) buf[k] = static_cast<uint8_t>(1 + rnd() % 255);
    buf[junk] = 0;
    std::memcpy(buf + junk + 1, good, gn);
    StreamParser p;
    int frames = 0, texts = 0;
    feed_all(p, buf, junk + 1 + gn, &frames, &texts);
    CHECK(frames >= 1);
    CHECK(p.message().type == MSG_STOP);
    CHECK(p.message().seq == 9);
  }
}

TEST_CASE("stream: text lines, including the longest, and counters") {
  StreamParser p;
  const char* hello = "HELLO\n";
  ParseEvent e = PARSE_NONE;
  for (const char* c = hello; *c; ++c) e = p.feed(static_cast<uint8_t>(*c));
  CHECK(e == PARSE_TEXT);
  CHECK(std::strcmp(p.text(), "HELLO") == 0);

  // 63-character DEVICE line is accepted; 64 overruns.
  char line[80];
  std::memset(line, 'x', sizeof(line));
  std::memcpy(line, "DEVICE:", 7);
  for (size_t len = 63; len <= 64; ++len) {
    StreamParser q;
    ParseEvent last = PARSE_NONE;
    for (size_t i = 0; i < len; ++i) q.feed(static_cast<uint8_t>(line[i]));
    last = q.feed('\n');
    if (len == 63) { CHECK(last == PARSE_TEXT); CHECK(std::strlen(q.text()) == 63); CHECK(q.overruns() == 0); }
    else { CHECK(last == PARSE_NONE); CHECK(q.overruns() == 1); }
  }

  // "HELLOX\n" and "HELL\n" are not text: '\n' is just a data byte there.
  StreamParser r;
  const char* notext = "HELLOX\n";
  for (const char* c = notext; *c; ++c) CHECK(r.feed(static_cast<uint8_t>(*c)) == PARSE_NONE);
  CHECK(r.feed(0) == PARSE_NONE);
  CHECK(r.crc_errors() == 1);

  // Truncated frame, bad CRC, and oversize each counted once.
  StreamParser s;
  const uint8_t bad[] = {3, 1, 2, 0};
  for (size_t i = 0; i < sizeof(bad); ++i) s.feed(bad[i]);
  CHECK(s.crc_errors() == 1);
  for (int i = 0; i < 70; ++i) s.feed(0x41);
  s.feed(0);
  CHECK(s.overruns() == 1);
  CHECK(s.crc_errors() == 1);
}
