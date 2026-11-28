// Compile-time check of the contract headers (ticket 001). Built with the
// core library under -std=c++11 -fno-exceptions -fno-rtti, which proves each
// header is self-contained and portable. Defines no symbols.
#include "romi_fw/engine.h"
#include "romi_fw/firmware.h"
#include "romi_fw/hal.h"
#include "romi_fw/messages.h"

namespace romi_fw {

static_assert(kMaxFrame == 2 + kMaxPayload + 2, "frame = type+seq+payload+crc");
static_assert(kMaxEncodedFrame == kMaxFrame + 2, "COBS overhead + delimiter");
static_assert(sizeof(TlmFast) >= 50, "TLM_FAST holds 50 payload bytes of fields");
static_assert(sizeof(Message) <= 64, "one decoded frame stays small (RAM)");
static_assert(sizeof(StreamParser) <= 136, "parser RAM budget (two instances)");
static_assert(kMaxName + 5 <= kMaxPayload, "SET_IDENTITY fits a frame");

}  // namespace romi_fw
