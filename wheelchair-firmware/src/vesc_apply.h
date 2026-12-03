#pragma once
#include "vesc_probe.h"
#include "vesc_apply_data.h"
#include "vesc_patch.h"
#include "telemetry/Telemetry.h"
#include <stdarg.h>

// ============================================================
// One-shot VESC settings write over CAN (approved by Charles 2026-11-22).
// For each VESC and each config (motor, app):
//   1. GET the config.
//   2. If it already equals AFTER: nothing to do. If it equals BEFORE byte for
//      byte: SET AFTER. Anything else: abort that job and report (the VESC holds
//      settings we haven't reviewed).
//   3. GET again and check it now equals AFTER.
// Runs only in DISARM, only once per boot, only with VESC_APPLY_ENABLED.
// Every step is reported as a DBG VAPPLY line.
//
// RETIRED 2026-12-01 (VESC_APPLY_ENABLED = false): both VESCs have reported
// "already applied" on every boot since 2026-11-22 (tap logs 17:56 and 18:04;
// the 21:47 dumps decode to the approved values), so the job has nothing left
// to do. Settings now change over Bluetooth (Patcher below, tools/vesc_set.py).
// Left on, the motor job would re-check l_current_min against -20 A and the app
// job against the full approved app bytes at every boot: a field changed over
// Bluetooth makes the live config differ from both AFTER and BEFORE, so each
// job would "abort" with a misleading line on every power-on (it never reverts:
// it writes only when the VESC holds BEFORE byte for byte). The arrays stay as
// the record of what was approved on 2026-11-22.
//
// Patcher: one compare-and-swap write (or read) requested over Bluetooth
// (vesc_patch.h has the request format, allowlist and checks). Same CAN path:
// GET, check every expected byte, patch, SET with LongSender, re-GET, verify.
// Every step is a DBG VWRITE line.
// ============================================================

namespace vescapply
{
constexpr bool VESC_APPLY_ENABLED = false; // retired 2026-12-01, see above
constexpr uint8_t COMM_SET_MCCONF = 13;
constexpr uint8_t COMM_SET_APPCONF = 16;
constexpr uint32_t REPLY_TIMEOUT_MS = 3000; // flash write on SET can take a moment
constexpr uint8_t MAX_TRIES = 3;

struct Job
{
  const char *name;
  bool left;
  bool motor; // mcconf (true) or appconf
  const uint8_t *before;
  const uint8_t *after;   // app config: the full approved bytes
  uint16_t len;           // config bytes, without the command byte
  const VescPatch *patch; // motor config: approved fields patched onto the live config
  uint8_t npatch;
};

// Bytes the VESC re-measures at every boot (motor config only); ignored when comparing.
inline bool isVolatile(bool motor, uint16_t i)
{
  if (!motor)
    return false;
  for (const auto &v : VESC_MC_VOLATILE)
    if (i >= v[0] && i < v[0] + v[1])
      return true;
  return false;
}
// First byte where a and b differ (ignoring boot-measured bytes), or len if equal.
inline uint16_t firstDiff(bool motor, const uint8_t *a, const uint8_t *b, uint16_t len)
{
  for (uint16_t i = 0; i < len; ++i)
    if (a[i] != b[i] && !isVolatile(motor, i))
      return i;
  return len;
}

enum class Step : uint8_t
{
  Idle,
  Get,
  WaitGet,
  Send,
  WaitSet,
  Verify,
  WaitVerify,
  Next,
  Done
};

// Sends one long buffer the way VESC's comm_can_send_buffer does: FILL_RX_BUFFER
// frames (7 bytes, offsets < 256), FILL_RX_BUFFER_LONG frames (6 bytes), then
// PROCESS_RX_BUFFER with length and CRC. Non-blocking; call pump() each loop.
struct LongSender
{
  uint8_t data[1024];
  uint16_t len = 0, pos = 0;
  uint8_t target = 0;
  bool fillsDone = false, processSent = true;
  uint32_t fillsDoneMs = 0;
  uint16_t framesSent = 0, writeFails = 0;
  uint32_t lastFrameUs = 0;

  void start(uint8_t vescId, const uint8_t *payload, uint16_t n)
  {
    memcpy(data, payload, n);
    len = n;
    pos = 0;
    target = vescId;
    fillsDone = false;
    processSent = false;
    framesSent = 0;
    writeFails = 0;
  }
  bool busy() const { return !processSent; }

  void pump(VescBus &bus)
  {
    if (processSent)
      return;
    // One frame at a time, 2 ms apart: VESC 6.06 drops the whole buffer if a fill
    // frame arrives out of order (rx_buffer_offset must match), and several frames
    // queued in different FlexCAN mailboxes can leave in mailbox order, not queue order.
    if (!fillsDone && micros() - lastFrameUs < 2000)
      return;
    for (int k = 0; k < 1 && !fillsDone; ++k)
    {
      lastFrameUs = micros();
      CAN_message_t m;
      m.flags.extended = 1;
      if (pos < 256 && pos <= 252)
      {
        const uint16_t n = min<uint16_t>(7, len - pos);
        m.id = target | ((uint32_t)vescprobe::CAN_FILL_RX_BUFFER << 8);
        m.buf[0] = (uint8_t)pos;
        memcpy(&m.buf[1], data + pos, n);
        m.len = n + 1;
        if (!bus.write(m))
        {
          ++writeFails;
          return; // TX full; try again next loop
        }
        ++framesSent;
        pos += n;
      }
      else
      {
        const uint16_t n = min<uint16_t>(6, len - pos);
        m.id = target | ((uint32_t)vescprobe::CAN_FILL_RX_BUFFER_LONG << 8);
        m.buf[0] = pos >> 8;
        m.buf[1] = pos & 0xFF;
        memcpy(&m.buf[2], data + pos, n);
        m.len = n + 2;
        if (!bus.write(m))
        {
          ++writeFails;
          return;
        }
        ++framesSent;
        pos += n;
      }
      if (pos >= len)
      {
        fillsDone = true;
        fillsDoneMs = millis();
      }
    }
    // Give queued fill frames time to leave before the PROCESS frame.
    if (fillsDone && millis() - fillsDoneMs >= 30)
    {
      const uint16_t crc = vescprobe::crc16(data, len);
      CAN_message_t m;
      m.flags.extended = 1;
      m.id = target | ((uint32_t)vescprobe::CAN_PROCESS_RX_BUFFER << 8);
      m.buf[0] = vescprobe::PROBE_CAN_ID;
      m.buf[1] = 0; // process and reply
      m.buf[2] = len >> 8;
      m.buf[3] = len & 0xFF;
      m.buf[4] = crc >> 8;
      m.buf[5] = crc & 0xFF;
      m.len = 6;
      if (bus.write(m))
        processSent = true;
    }
  }
};

class Applier
{
public:

  // Paused (chair armed) counts as inactive, so VESC monitoring and fault polling carry on.
  bool active() const { return step_ != Step::Idle && step_ != Step::Done && !paused_; }
  bool finished() const { return step_ == Step::Done; }

  // Start once both VESCs are reporting and the chair is disarmed.
  void maybeStart(bool bothFresh, bool disarmed, uint8_t leftId, uint8_t rightId)
  {
    leftId_ = leftId;
    rightId_ = rightId;
    if (!VESC_APPLY_ENABLED || step_ != Step::Idle || !bothFresh || !disarmed)
      return;
    if (firstOkMs_ == 0)
      firstOkMs_ = millis();
    if (millis() - firstOkMs_ < 30000) // let both VESCs boot and the Bluetooth tap reconnect
      return;
    job_ = 0;
    step_ = Step::Get;
    telemetry::Telemetry::logf("DBG VAPPLY start jobs=%u\n", (unsigned)JOBS);
  }

  // Abort if the chair leaves DISARM mid-run (it can't while the seat is empty, but be sure).
  void update(VescBus &bus, bool disarmed)
  {
    if (step_ == Step::Idle || step_ == Step::Done)
      return;
    if (!disarmed)
    {
      // Writes happen only in DISARM. Leaving DISARM pauses the run; it restarts
      // the current job from a fresh read once the chair is disarmed again
      // (court 2026-11-22: arming mid-run left one VESC written and one not).
      if (!paused_)
        report("pause", "chair left DISARM; resumes when disarmed");
      paused_ = true;
      step_ = Step::Get;
      tries_ = 0;
      return;
    }
    if (paused_)
    {
      paused_ = false;
      report("resume", "disarmed again; re-reading this VESC");
    }
    sender_.pump(bus);
    const Job &j = jobs()[job_];
    const uint8_t id = j.left ? leftId_ : rightId_;
    switch (step_)
    {
    case Step::Get:
    case Step::Verify:
      vescprobe::ask(bus, id, j.motor ? vescprobe::COMM_GET_MCCONF : vescprobe::COMM_GET_APPCONF);
      waitSince_ = millis();
      step_ = step_ == Step::Get ? Step::WaitGet : Step::WaitVerify;
      break;
    case Step::Send:
    {
      static uint8_t payload[1024];
      payload[0] = j.motor ? COMM_SET_MCCONF : COMM_SET_APPCONF;
      memcpy(payload + 1, target_, j.len);
      sender_.start(id, payload, j.len + 1);
      waitSince_ = millis();
      step_ = Step::WaitSet;
      break;
    }
    case Step::WaitGet:
    case Step::WaitSet:
    case Step::WaitVerify:
      if (millis() - waitSince_ > REPLY_TIMEOUT_MS)
      {
        if (++tries_ >= MAX_TRIES)
        {
          report("fail", "no reply");
          step_ = Step::Next;
        }
        else
        {
          report("retry", "timeout");
          step_ = step_ == Step::WaitGet ? Step::Get : step_ == Step::WaitSet ? Step::Send : Step::Verify;
        }
      }
      break;
    case Step::Next:
      tries_ = 0;
      if (++job_ >= JOBS)
      {
        step_ = Step::Done;
        telemetry::Telemetry::logf("DBG VAPPLY done\n");
      }
      else
        step_ = Step::Get;
      break;
    default:
      break;
    }
  }

  // Feed every complete CAN reply here while active().
  void onReply(const vescprobe::Reply &r)
  {
    if (!active() || !r.crcOk || r.len == 0)
      return;
    const Job &j = jobs()[job_];
    const uint8_t id = j.left ? leftId_ : rightId_;
    if (r.fromId != id)
      return;
    const uint8_t getCmd = j.motor ? vescprobe::COMM_GET_MCCONF : vescprobe::COMM_GET_APPCONF;
    const uint8_t setCmd = j.motor ? COMM_SET_MCCONF : COMM_SET_APPCONF;
    if (step_ == Step::WaitGet && r.data[0] == getCmd)
    {
      const uint8_t *live = r.data + 1;
      if (r.len != j.len + 1)
      {
        report("abort", "unexpected length");
        step_ = Step::Next;
        return;
      }
      // What we would write: the approved bytes (app) or the live config with the approved fields patched in (motor).
      if (j.patch)
      {
        memcpy(target_, live, j.len);
        for (uint8_t k = 0; k < j.npatch; ++k)
          memcpy(target_ + j.patch[k].off, j.patch[k].bytes, j.patch[k].len);
      }
      else
        memcpy(target_, j.after, j.len);
      if (firstDiff(j.motor, live, target_, j.len) == j.len)
      {
        report("ok", "already applied");
        step_ = Step::Next;
        return;
      }
      const uint16_t d = firstDiff(j.motor, live, j.before, j.len);
      if (d == j.len)
      {
        report("write", "config matches the reviewed copy; writing");
        tries_ = 0;
        step_ = Step::Send;
      }
      else
      {
        telemetry::Telemetry::logf("DBG VAPPLY job=%s result=abort why=config differs from the reviewed copy at byte %u\n", j.name, d);
        step_ = Step::Next;
      }
    }
    else if (step_ == Step::WaitSet && r.data[0] == setCmd)
    {
      report("written", "VESC acknowledged");
      tries_ = 0;
      step_ = Step::Verify;
    }
    else if (step_ == Step::WaitVerify && r.data[0] == getCmd)
    {
      const bool ok = r.len == j.len + 1 && firstDiff(j.motor, r.data + 1, target_, j.len) == j.len;
      report(ok ? "verified" : "VERIFY-FAILED", ok ? "read back equals the approved settings" : "read back differs");
      step_ = Step::Next;
    }
  }

private:
  static constexpr uint8_t JOBS = 4;
  static const Job *jobs()
  {
    static const Job j[JOBS] = {
        {"left-motor", true, true, VESC_MC_BEFORE_L, nullptr, sizeof(VESC_MC_BEFORE_L), VESC_MC_PATCH_L, sizeof(VESC_MC_PATCH_L) / sizeof(VescPatch)},
        {"left-app", true, false, VESC_APP_BEFORE_L, VESC_APP_AFTER_L, sizeof(VESC_APP_BEFORE_L), nullptr, 0},
        {"right-motor", false, true, VESC_MC_BEFORE_R, nullptr, sizeof(VESC_MC_BEFORE_R), VESC_MC_PATCH_R, sizeof(VESC_MC_PATCH_R) / sizeof(VescPatch)},
        {"right-app", false, false, VESC_APP_BEFORE_R, VESC_APP_AFTER_R, sizeof(VESC_APP_BEFORE_R), nullptr, 0},
    };
    return j;
  }
  static const char *stepName(Step s)
  {
    switch (s)
    {
    case Step::Get: return "get";
    case Step::WaitGet: return "wait-get";
    case Step::Send: return "send";
    case Step::WaitSet: return "wait-set";
    case Step::Verify: return "verify";
    case Step::WaitVerify: return "wait-verify";
    default: return "-";
    }
  }
  void report(const char *result, const char *why)
  {
    char line[96];
    snprintf(line, sizeof(line), "job=%s step=%s result=%s why=%s", jobs()[job_].name, stepName(step_), result, why);
    telemetry::Telemetry::logf("DBG VAPPLY %s fills=%u wfail=%u proc=%d\n", line, sender_.framesSent, sender_.writeFails, sender_.processSent);
    if (nlog_ < 12)
      snprintf(log_[nlog_++], sizeof(log_[0]), "%s", line);
  }

public:
  // After the run, repeat every result every 10 s so a reconnecting tap still sees them.
  void repeatSummary()
  {
    static uint32_t last = 0;
    if (step_ != Step::Done || millis() - last < 10000)
      return;
    last = millis();
    for (uint8_t i = 0; i < nlog_; ++i)
      telemetry::Telemetry::logf("DBG VAPPLY summary %u/%u %s\n", i + 1, nlog_, log_[i]);
  }

private:
  char log_[12][96] = {};
  uint8_t nlog_ = 0;

  uint8_t leftId_ = 0, rightId_ = 0;
  Step step_ = Step::Idle;
  uint8_t job_ = 0, tries_ = 0;
  uint32_t waitSince_ = 0, firstOkMs_ = 0;
  LongSender sender_;
  uint8_t target_[1024] = {};
  bool paused_ = false;
};

// One VESC settings write or read requested over Bluetooth (config-protocol
// commands in vesc_patch.h, answered by main.cpp). One job at a time; the
// laptop polls status() until the result is no longer Running.
//
//   GET -> compare every expected byte (Stale if any differs: nothing written)
//       -> bounds and cross-field rules on the patched config
//       -> SET the whole config (LongSender) -> re-GET -> read-back == sent?
//
// The chair must stay in DISARM with both wheels still until the SET goes out;
// otherwise the job ends Aborted with nothing written. Once the SET is on the
// bus it runs to the end (the re-GET is a read). A SET with no acknowledgement
// is never re-sent: the re-GET decides whether it landed.
class Patcher
{
public:
  static constexpr uint32_t GET_TIMEOUT_MS = 600; // a config reply takes ≈ 20 ms on the bus
  static constexpr uint32_t SET_TIMEOUT_MS = 3000; // flash write
  static constexpr uint8_t GET_TRIES = 3;

  bool active() const { return step_ != Step::Idle && step_ != Step::Done; }

  // A request from the laptop. Returns Running (the job started) or why not.
  vescpatch::Result start(const vescpatch::Request &r, const vescpatch::Gate &g, uint8_t leftId, uint8_t rightId)
  {
    using vescpatch::Result;
    Result why = active() ? Result::Busy : vescpatch::gate(r, g);
    if (why == Result::Ok)
      why = vescpatch::checkRequest(r);
    if (why == Result::Ok && !r.readOnly)
      why = vescpatch::checkValues(r);
    if (why != Result::Ok)
    {
      log("DBG VWRITE %lu %c %s refused why=%s\n", (unsigned long)millis(), r.side ? 'R' : 'L', r.motor ? "mc" : "app",
          vescpatch::resultName(why));
      return why;
    }
    req_ = r;
    id_ = r.side ? rightId : leftId;
    ++token_;
    tries_ = 0;
    setAcked_ = false;
    written_ = false;
    memset(observed_, 0, sizeof(observed_));
    result_ = Result::Running;
    step_ = Step::Get;
    char list[8 * 22 + 1];
    describe(list, sizeof(list));
    log("DBG VWRITE %lu tok=%u %c %s %s id=%u n=%u %s\n", (unsigned long)millis(), token_, r.side ? 'R' : 'L',
        r.motor ? "mc" : "app", r.readOnly ? "read" : "start", id_, r.n, list);
    return Result::Running;
  }

  // Every loop. writeOk: DISARM, safety brake off, both wheels still (needed
  // until the SET is sent). busFree: no other GET reply is in flight.
  void update(VescBus &bus, bool writeOk, bool busFree)
  {
    if (!active())
      return;
    sender_.pump(bus);
    const uint8_t getCmd = req_.motor ? vescprobe::COMM_GET_MCCONF : vescprobe::COMM_GET_APPCONF;
    switch (step_)
    {
    case Step::Get:
    case Step::Verify:
      if (!busFree)
        return;
      vescprobe::ask(bus, id_, getCmd);
      waitSince_ = millis();
      step_ = step_ == Step::Get ? Step::WaitGet : Step::WaitVerify;
      break;
    case Step::Send:
    {
      if (!writeOk)
      {
        finish(vescpatch::Result::Aborted, "chair armed or wheel moving before the write; nothing written");
        return;
      }
      static uint8_t payload[vescpatch::McConfBytes + 1];
      const uint16_t n = vescpatch::confBytes(req_.motor);
      payload[0] = req_.motor ? COMM_SET_MCCONF : COMM_SET_APPCONF;
      memcpy(payload + 1, target_, n);
      sender_.start(id_, payload, n + 1);
      if (req_.motor)
        motorSetSide_ = req_.side; // its live regen limit is the baseline from here on
      waitSince_ = millis();
      step_ = Step::WaitSet;
      log("DBG VWRITE %lu tok=%u send bytes=%u\n", (unsigned long)millis(), token_, n + 1);
      break;
    }
    case Step::WaitGet:
    case Step::WaitVerify:
      if (millis() - waitSince_ > GET_TIMEOUT_MS)
      {
        if (++tries_ >= GET_TRIES)
          finish(vescpatch::Result::NoReply, step_ == Step::WaitGet ? "no config reply; nothing written"
                                                                    : "no read-back; check with vesc_set.py show --live");
        else
        {
          log("DBG VWRITE %lu tok=%u retry %s\n", (unsigned long)millis(), token_, step_ == Step::WaitGet ? "get" : "verify");
          step_ = step_ == Step::WaitGet ? Step::Get : Step::Verify;
        }
      }
      break;
    case Step::WaitSet:
      if (millis() - waitSince_ > SET_TIMEOUT_MS)
      {
        log("DBG VWRITE %lu tok=%u set-unacked fills=%u wfail=%u proc=%d; re-reading\n", (unsigned long)millis(), token_,
            sender_.framesSent, sender_.writeFails, sender_.processSent);
        tries_ = 0;
        step_ = Step::Verify;
      }
      break;
    default:
      break;
    }
  }

  // Every complete CAN reply while active(). True when it was this job's.
  bool onReply(const vescprobe::Reply &r)
  {
    using vescpatch::Result;
    if (!active() || !r.crcOk || r.len == 0 || r.fromId != id_)
      return false;
    const uint8_t getCmd = req_.motor ? vescprobe::COMM_GET_MCCONF : vescprobe::COMM_GET_APPCONF;
    const uint8_t setCmd = req_.motor ? COMM_SET_MCCONF : COMM_SET_APPCONF;
    const uint16_t n = vescpatch::confBytes(req_.motor);
    if (step_ == Step::WaitGet && r.data[0] == getCmd)
    {
      if (r.len != n + 1)
      {
        finish(Result::BadLength, "config is not the firmware 6.06 size");
        return true;
      }
      memcpy(live_, r.data + 1, n);
      observe(live_);
      if (req_.readOnly)
      {
        finish(Result::Ok, "read");
        return true;
      }
      uint8_t bad = 0;
      const Result cas = vescpatch::applyCas(req_, live_, n, target_, &bad);
      if (cas != Result::Ok)
      {
        log("DBG VWRITE %lu tok=%u stale at=%u (the VESC holds other bytes than expected)\n", (unsigned long)millis(),
            token_, req_.e[bad].off);
        finish(cas, "compare-and-swap failed; nothing written");
        return true;
      }
      const Result rules = vescpatch::checkTarget(req_, target_);
      if (rules != Result::Ok)
      {
        finish(rules, "patched config breaks a bound or cross-field rule; nothing written");
        return true;
      }
      // The regen limit the VESC holds live is the Teensy's limit in force, not
      // a setting to keep: the stored config always carries the baseline.
      const float liveRegen = req_.motor ? vescpatch::getFloat32Auto(live_ + vescpatch::InCurrentMinOff) : 0.0f;
      const bool storeRegen = vescpatch::pinRegen(req_, target_);
      if (memcmp(target_, live_, n) == 0 && !storeRegen)
      {
        finish(Result::Ok, "already holds these values; nothing written");
        return true;
      }
      if (req_.motor)
        log("DBG VWRITE %lu tok=%u regen-baseline live=%.1f stored=%.1f\n", (unsigned long)millis(), token_, liveRegen,
            -common::REGEN_LIMIT_BASELINE_A);
      log("DBG VWRITE %lu tok=%u cas-ok\n", (unsigned long)millis(), token_);
      step_ = Step::Send;
    }
    else if (step_ == Step::WaitSet && r.data[0] == setCmd)
    {
      log("DBG VWRITE %lu tok=%u acked fills=%u wfail=%u\n", (unsigned long)millis(), token_, sender_.framesSent,
          sender_.writeFails);
      setAcked_ = true;
      tries_ = 0;
      step_ = Step::Verify;
    }
    else if (step_ == Step::WaitVerify && r.data[0] == getCmd)
    {
      if (r.len != n + 1)
      {
        finish(Result::VerifyFailed, "read-back has the wrong length");
        return true;
      }
      const uint8_t *back = r.data + 1;
      observe(back);
      const uint16_t d = firstDiff(req_.motor, back, target_, n);
      if (d == n)
      {
        written_ = true;
        finish(Result::Ok, setAcked_ ? "written and verified" : "written and verified (acknowledgement lost)");
      }
      else if (!setAcked_ && firstDiff(req_.motor, back, live_, n) == n)
        finish(Result::NoReply, "no acknowledgement and the VESC still holds the old config; nothing written");
      else
      {
        log("DBG VWRITE %lu tok=%u verify-diff at=%u\n", (unsigned long)millis(), token_, d);
        finish(Result::VerifyFailed, "read-back differs from what was sent");
      }
    }
    else
      return false;
    return true;
  }

  // CmdStatus body: token result side kind n, then n x [off u16 LE, len, observed[len]].
  // observed = the live bytes (read, stale) or the read-back (after a write).
  template <typename W>
  void status(W &out) const
  {
    out.put(token_);
    out.put(static_cast<uint8_t>(active() ? vescpatch::Result::Running : token_ ? result_ : vescpatch::Result::Idle));
    out.put(req_.side);
    out.put(static_cast<uint8_t>(req_.motor ? 0 : 1));
    out.put(req_.n);
    for (uint8_t k = 0; k < req_.n; ++k)
    {
      out.put(req_.e[k].off);
      out.put(req_.e[k].len);
      out.bytes(observed_[k], req_.e[k].len);
    }
  }

  uint8_t token() const { return token_; }
  vescpatch::Result result() const { return active() ? vescpatch::Result::Running : result_; }
  // The side (0 left, 1 right) whose motor config a job sent to its VESC, once,
  // after that job has ended; -1 otherwise. That VESC now holds the baseline
  // regen limit live (vesc_patch.h pinRegen), so main.cpp has the regen
  // controller read it again and put the limit in force back.
  int takeMotorSetSide()
  {
    if (active())
      return -1;
    const int side = motorSetSide_;
    motorSetSide_ = -1;
    return side;
  }
  // True once after a verified write (main.cpp blinks the mode LEDs).
  bool takeWritten()
  {
    const bool w = written_;
    written_ = false;
    return w;
  }

  // DBG VWRITE lines wait here for Bluetooth room; never dropped (call every loop).
  void flushLog()
  {
    while (nlines_ && telemetry::Telemetry::hasRoom(strlen(lines_[head_])))
    {
      telemetry::Telemetry::logf("%s", lines_[head_]);
      head_ = (head_ + 1) % MaxLines;
      --nlines_;
    }
  }

private:
  static constexpr uint8_t MaxLines = 8;

  void observe(const uint8_t *conf)
  {
    for (uint8_t k = 0; k < req_.n; ++k)
      memcpy(observed_[k], conf + req_.e[k].off, req_.e[k].len);
  }

  // "off:old>new,..." (hex) for a write, "off:len,..." for a read.
  void describe(char *s, size_t cap) const
  {
    size_t at = 0;
    s[0] = 0;
    for (uint8_t k = 0; k < req_.n && at + 22 < cap; ++k)
    {
      const auto &e = req_.e[k];
      at += snprintf(s + at, cap - at, "%s%u:", k ? "," : "", e.off);
      if (req_.readOnly)
      {
        at += snprintf(s + at, cap - at, "%u", e.len);
        continue;
      }
      for (uint8_t i = 0; i < e.len; ++i)
        at += snprintf(s + at, cap - at, "%02x", e.expect[i]);
      at += snprintf(s + at, cap - at, ">");
      for (uint8_t i = 0; i < e.len; ++i)
        at += snprintf(s + at, cap - at, "%02x", e.value[i]);
    }
  }

  void finish(vescpatch::Result r, const char *why)
  {
    result_ = r;
    step_ = Step::Done;
    log("DBG VWRITE %lu tok=%u done result=%s why=%s\n", (unsigned long)millis(), token_, vescpatch::resultName(r), why);
  }

  void log(const char *format, ...) __attribute__((format(printf, 2, 3)))
  {
    if (nlines_ == MaxLines) // keep the newest
    {
      head_ = (head_ + 1) % MaxLines;
      --nlines_;
    }
    va_list args;
    va_start(args, format);
    vsnprintf(lines_[(head_ + nlines_) % MaxLines], sizeof(lines_[0]), format, args);
    va_end(args);
    ++nlines_;
  }

  vescpatch::Request req_;
  uint8_t id_ = 0;
  uint8_t token_ = 0;
  vescpatch::Result result_ = vescpatch::Result::Idle;
  Step step_ = Step::Idle;
  uint8_t tries_ = 0;
  bool setAcked_ = false, written_ = false;
  int motorSetSide_ = -1;
  uint32_t waitSince_ = 0;
  uint8_t observed_[vescpatch::MaxEntries][vescpatch::MaxEntryBytes] = {};
  uint8_t live_[vescpatch::McConfBytes] = {};
  uint8_t target_[vescpatch::McConfBytes] = {};
  LongSender sender_;
  char lines_[MaxLines][240] = {};
  uint8_t head_ = 0, nlines_ = 0;
};
} // namespace vescapply
