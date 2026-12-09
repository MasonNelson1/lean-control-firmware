#pragma once

// The SD card itself, for the ride log (sd_log.h has the format, the RAM buffer
// and the rules; this is only the part that talks to the card and to the USB
// port). LOG ONLY.
//
// When the card is touched:
//   - begin(), once, from setup(): mount, cut the previous boot's file to its
//     real length, pre-allocate and open this boot's file. Blocking, and that
//     is fine there: nothing is being driven yet.
//   - service(), every loop pass: at most ONE card operation, and only when
//     sdlog::mayWrite() allows it: DISARM, both wheels stopped, the safety
//     brake not holding, no bench run. Never in LEAN, REMOTE or ASSIST, standing
//     still or not (sd_log.h mayTouchCard says why). Normally that is one
//     512-byte sector handed to a card that has just said it is not busy.
//   - the USB commands (list, fetch, delete), under the same rule
//     (sdlog::mayTransfer()), a slice per loop pass.
// Any failure (no card, no room, a write error, a card call that stalls) ends
// logging until the next power-on. Nothing is retried, and driving is not told.
// A card put in after power-on is not noticed: switch the chair off and on.

#include "sd_log.h"

namespace sdstore
{
// setup(): `enabled` is main.cpp's SD_LOG_ENABLED.
void begin(uint32_t buildStamp, bool enabled);
// Into the RAM buffer. Never touches the card.
void add(const sdlog::Sample &sample);
// A telemetry text line (telemetry::Telemetry::setSink); kept if sdlog::keepLine() says so.
void addLine(const char *line, size_t length);
// Every loop pass.
void service(uint32_t nowMs, const sdlog::Motion &motion);
// The once-a-second line:
//   DBG SD <ms> st=<ok|no-card|bad-format|no-space|full|write-error|stalled|off> file=<number, 0 none>
//          kb=<written to this file> buf=<bytes waiting in RAM> peak=<most this second>
//          drop=<records>/<bytes dropped since boot, RAM buffer full> wr=<sectors written since boot>
//          maxUs=<slowest sector write since boot> slow=<writes over 2 ms> cmtUs=<slowest commit>
//          err=<SdFat card error code> openMs=<time the card took in setup()>
size_t statusLine(char *out, size_t size, uint32_t nowMs);
} // namespace sdstore
