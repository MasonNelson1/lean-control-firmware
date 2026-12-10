#pragma once

// The SD card itself, for the ride log (sd_log.h has the format, the RAM buffer
// and the writer; sd_logger.h what the card thread does). LOG ONLY.
//
// The control loop (main.cpp) never touches the card. It calls:
//   - begin(), once, from setup(): starts the card thread. Nothing else; the
//     card is mounted by that thread.
//   - add() / addLine(): a record into the RAM buffer (a copy with interrupts
//     off, microseconds).
//   - service(), every loop pass: passes on whether this is a quiet moment,
//     reads USB commands, forwards the card thread's replies to USB, prints its
//     DBG EVT lines, and restarts the thread if a card call never comes back.
//     It never waits for the thread.
//   - statusLine(): the once-a-second DBG SD line, from a copy of the thread's
//     counters.
// Every card call is made by the card thread (sd_store.cpp, top: why that keeps
// the control loop's timing whatever the card does).

#include "bt_log.h"
#include "sd_log.h"

namespace sdstore
{
// The Bluetooth ride log's commands (bt_log.h: btlog::CmdInfo..CmdStop), from
// the configuration protocol in loop(). Writes the reply body into `out`
// (btlog::ReplyMax bytes); returns its length, or -1 for a malformed request.
// The dump itself goes out from service(), a line at a time.
int btCommand(uint8_t command, const uint8_t *body, size_t size, uint8_t *out, size_t capacity);
// setup(): `enabled` is main.cpp's SD_LOG_ENABLED.
void begin(uint32_t buildStamp, bool enabled);
// Into the RAM buffer. Never touches the card.
void add(const sdlog::Sample &sample);
// A telemetry text line (telemetry::Telemetry::setSink); kept if sdlog::keepLine() says so.
void addLine(const char *line, size_t length);
// The all-data log (alldata.h): any whole record (type, length, payload) into the
// RAM buffer; the text lines kept with keepLine(rich); and whether a Bluetooth
// dump is running (the records 4-9 pause then).
void addRecord(const uint8_t *record, size_t size);
void setRichText(bool rich);
bool dumpActive();
// Every loop pass. Never waits for the card.
void service(uint32_t nowMs, const sdlog::Motion &motion);
// The once-a-second line:
//   DBG SD <ms> st=<state, sdlog::stateName> file=<number, 0 none> kb=<written to this file>
//          buf=<bytes waiting in RAM> peak=<most this second> drop=<records>/<bytes dropped since boot, RAM full>
//          wr=<sectors written since boot> maxUs=<slowest sector write> slow=<writes over 2 ms>
//          cmtUs=<slowest commit> err=<SdFat card error code> openMs=<the last mount-and-open>
//          age=<ms since the last sector write, -1 none> cmt=<ms since the last commit, -1 none>
//          totKb=<kB written since boot> stall=<card calls over 100 ms> errs=<failures since boot>
//          last=<the last failure, ok = none> mounts=<since boot> del=<old logs deleted for room>
//          hung=<card thread restarts>
size_t statusLine(char *out, size_t size, uint32_t nowMs);
} // namespace sdstore
