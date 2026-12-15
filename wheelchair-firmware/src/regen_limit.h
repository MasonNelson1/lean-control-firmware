#pragma once

// Regen limit test (Charles, 2026-12-01): find where the battery's protection
// board (Bioenno BLF-4830A, LiFePO4 16s) trips on charge overcurrent during regen
// braking, by raising each VESC's battery regen limit (mcconf l_in_current_min,
// -3 A in flash) in small steps from the laptop:
//     python -X utf8 tools\chair_config.py set "regen" 5
//
// How it reaches the VESCs: CAN_PACKET_CONF_CURRENT_LIMITS_IN (23), the
// non-storing variant (24 would write flash). VESC 6.06 comm_can.c decode_msg:
//     float min = buffer_get_float32(data8, 1e3, &ind);
//     float max = buffer_get_float32(data8, 1e3, &ind);
//     ... mcconf->l_in_current_min = min; mcconf->l_in_current_max = max;
//     mc_interface_set_configuration(mcconf);
// so a power cycle brings the VESC back to the stored -3 A. The frame sets BOTH
// limits, so l_in_current_max is first read back from the VESC (GET_MCCONF) and
// sent unchanged. mcpwm_foc_set_configuration stops the motor only when foc_f_zv
// or foc_hfi_samples change, so applying it mid-ride doesn't drop the motor.
//
// After every send it reads the motor config back and logs
//     DBG REGEN set=<A> id=<vesc> readback=<A> ok=<0|1> max=<A>
// It falls back to 3 A (both VESCs, and the setting) on its own when:
//   - a likely protection trip (TripDetector): DBG EVT <ms> regen-trip ...
//   - a VESC goes silent (it may be rebooting, and comes back at -3 A)
//   - a read-back disagrees with what was sent (a VESC rebooted, or ignored us)
// Raises are sent only with both VESCs reporting and both limits read back (never
// blind: the frame also sets l_in_current_max, which is sent as read), and never
// while a VESC settings write runs (vesc_apply.h retired, vesc_patch.h): those
// write a whole mcconf read from the VESC, and must never be the thing that
// stores a raised limit.
// Up to the 7.5 A baseline a raise goes in ANY mode (Charles, 2026-12-15: regen
// is 7.5 A from power-on, armed or not; before this a rider who armed in the
// first seconds rode at 3 A). Above the baseline (the trip test, up to 10 A) a
// raise still needs DISARM, and so does the soft fall-back's recovery climb.
// The frame is the one a fall-back already sends mid-ride: it doesn't stop the
// motor (above).
//
// Pure logic, no Arduino: main.cpp feeds Inputs every loop, sends the frames and
// reads asked for in Output, and passes every GET_MCCONF reply to onMcconf().
// Tests: tests/native/regen_limit_test.cpp.

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "drive_constants.h"

namespace regen
{
// datatypes.h (6.06) CAN_PACKET_ID: 23 = CONF_CURRENT_LIMITS_IN, 24 = CONF_STORE_CURRENT_LIMITS_IN.
constexpr uint8_t CAN_PACKET_CONF_CURRENT_LIMITS_IN = 23;
constexpr uint8_t COMM_GET_MCCONF = 14;
constexpr uint8_t FAULT_CODE_OVER_VOLTAGE = 1; // mc_fault_code (datatypes.h 6.06)
constexpr uint32_t MCCONF_SIGNATURE = 788332866; // confgenerator_6_06.h MCCONF_SIGNATURE
// Byte offsets in a GET_MCCONF reply (command byte first), from
// confgenerator_serialize_mcconf: signature 1-4, pwm/comm/motor/sensor mode 5-8,
// l_current_max 9, l_current_min 13, l_in_current_max 17, l_in_current_min 21.
constexpr uint16_t MCCONF_IN_MAX_AT = 17;
constexpr uint16_t MCCONF_IN_MIN_AT = 21;

constexpr float DefaultA = common::REGEN_LIMIT_DEFAULT_A;
constexpr float BaselineA = common::REGEN_LIMIT_BASELINE_A;
constexpr float MatchA = 0.01f;          // the VESC stores what it got: int32 mA / 1e3, exact to 1 mA
constexpr uint32_t VerifyDelayMs = 250;  // read back only after any GET asked before the send has answered (monitor waits 150 ms)
constexpr uint32_t ReadTimeoutMs = 500;  // GET_MCCONF reply ≈ 20 ms on the bus, plus one VALUES poll ahead of it
constexpr uint8_t ReadTries = 3;
constexpr uint32_t ReadBackoffMs = 5000; // after ReadTries unanswered GETs; the periodic probe still reads every 30 s
constexpr uint32_t RaiseWaitMs = 3000;   // a raise waiting for read-backs gives up after this
constexpr uint8_t MaxVerifyFailures = 3; // then stop re-sending to that VESC (logged)

// The CAN frame payload: int32 min*1000, int32 max*1000, big-endian (buffer_append_float32 with scale 1e3).
inline void encodeLimitsIn(float minA, float maxA, uint8_t out[8])
{
  const int32_t v[2] = {static_cast<int32_t>(lroundf(minA * 1000.0f)), static_cast<int32_t>(lroundf(maxA * 1000.0f))};
  for (int i = 0; i < 2; ++i)
  {
    const uint32_t u = static_cast<uint32_t>(v[i]);
    out[4 * i] = u >> 24;
    out[4 * i + 1] = (u >> 16) & 0xFF;
    out[4 * i + 2] = (u >> 8) & 0xFF;
    out[4 * i + 3] = u & 0xFF;
  }
}

// buffer_get_float32_auto (util/buffer.c 6.06). Equals IEEE 754 for normal numbers.
inline float float32Auto(const uint8_t *p)
{
  const uint32_t res = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
  int e = (res >> 23) & 0xFF;
  const uint32_t sig_i = res & 0x7FFFFF;
  float sig = 0.0f;
  if (e != 0 || sig_i != 0)
  {
    sig = static_cast<float>(sig_i) / (8388608.0f * 2.0f) + 0.5f;
    e -= 126;
  }
  return ldexpf((res & 0x80000000u) ? -sig : sig, e);
}

// l_in_current_min/max from a GET_MCCONF reply (command byte first). False if it isn't one.
inline bool parseInputLimits(const uint8_t *reply, uint16_t len, float &minA, float &maxA)
{
  if (len < MCCONF_IN_MIN_AT + 4 || reply[0] != COMM_GET_MCCONF)
    return false;
  const uint32_t sig = (uint32_t(reply[1]) << 24) | (uint32_t(reply[2]) << 16) | (uint32_t(reply[3]) << 8) | reply[4];
  if (sig != MCCONF_SIGNATURE)
    return false;
  maxA = float32Auto(reply + MCCONF_IN_MAX_AT);
  minA = float32Auto(reply + MCCONF_IN_MIN_AT);
  return std::isfinite(minA) && std::isfinite(maxA);
}

enum class Trip : uint8_t
{
  None,
  Fault, // a VESC reports OVER_VOLTAGE
  Over,  // bus above REGEN_TRIP_MAX_VIN
  Rise   // bus REGEN_TRIP_RISE_V above its rest/regen reference while regenerating hard
};

inline const char *tripName(Trip t)
{
  switch (t)
  {
  case Trip::Fault: return "fault";
  case Trip::Over: return "over";
  case Trip::Rise: return "rise";
  default: return "none";
  }
}

// Likely battery protection trip, from the bus voltage (highest of the two
// VESCs), the summed battery current and the fault codes. Reports one trip per
// episode: a new one only after REGEN_TRIP_REARM_MS with no condition true.
//
// Rise compares the bus with a reference: the lowest voltage of the last 2 s
// among samples taken at rest or in regen (summed current <= REST_MAX_A, and
// RECENT_MS after the last draw above it), so a discharge sag never lowers it.
// With no such sample in the window (a long discharge) the last reference is
// held. It trips only with meaningful regen (<= REGEN_A) in the last RECENT_MS:
// a pack refusing charge while we push current into it. See drive_constants.h.
class TripDetector
{
public:
  Trip update(uint32_t now, float vin, float iin, bool overVoltageFault)
  {
    if (iin < common::REGEN_TRIP_REGEN_A)
    {
      lastRegenMs_ = now;
      regenSeen_ = true;
    }
    if (iin > common::REGEN_TRIP_REST_MAX_A)
    {
      lastDrawMs_ = now;
      drawSeen_ = true;
    }
    const bool regen = regenSeen_ && now - lastRegenMs_ <= common::REGEN_TRIP_RECENT_MS;
    const bool rest = !drawSeen_ || now - lastDrawMs_ > common::REGEN_TRIP_RECENT_MS;
    const bool valid = vin >= common::REGEN_TRIP_VIN_VALID;
    if (valid && rest)
      add(now, vin);
    const float m = windowMin(now);
    if (m > 0)
      floor_ = m; // else hold: only discharge since, which can't raise the pack's own voltage
    Trip t = Trip::None;
    if (overVoltageFault)
      t = Trip::Fault;
    else if (valid && vin > common::REGEN_TRIP_MAX_VIN)
      t = Trip::Over;
    else if (valid && regen && floor_ > 0 && vin - floor_ > common::REGEN_TRIP_RISE_V)
      t = Trip::Rise;
    if (t == Trip::None)
    {
      if (latched_ && now - lastHitMs_ >= common::REGEN_TRIP_REARM_MS)
        latched_ = false;
      return Trip::None;
    }
    lastHitMs_ = now;
    if (latched_)
      return Trip::None;
    latched_ = true;
    return t;
  }

  // The rise reference (DBG BATT vmin2s): lowest valid bus voltage over the last
  // REGEN_TRIP_WINDOW_MS at rest or in regen, held through discharge (0 = none yet).
  float floor() const { return floor_; }

private:
  static constexpr uint32_t BucketMs = 100;
  static constexpr uint32_t Buckets = common::REGEN_TRIP_WINDOW_MS / BucketMs;
  struct Bucket
  {
    uint32_t slot = 0;
    float min = 0;
    bool used = false;
  };

  void add(uint32_t now, float vin)
  {
    const uint32_t slot = now / BucketMs;
    Bucket &b = buckets_[slot % Buckets];
    if (!b.used || b.slot != slot)
      b = {slot, vin, true};
    else if (vin < b.min)
      b.min = vin;
  }
  float windowMin(uint32_t now) const
  {
    const uint32_t slot = now / BucketMs;
    float m = 0;
    for (const Bucket &b : buckets_)
      if (b.used && slot - b.slot < Buckets && (m == 0 || b.min < m))
        m = b.min;
    return m;
  }

  Bucket buckets_[Buckets];
  float floor_ = 0;
  uint32_t lastRegenMs_ = 0, lastDrawMs_ = 0, lastHitMs_ = 0;
  bool regenSeen_ = false, drawSeen_ = false, latched_ = false;
};

struct Inputs
{
  uint32_t nowMs = 0;
  float requestedA = DefaultA; // the setting
  bool disarmed = false;
  bool applyDone = false;      // the one-shot VESC settings write (vesc_apply.h) has finished
  uint8_t ids[2] = {0, 0};     // left, right CAN ids
  bool fresh[2] = {false, false}; // STATUS_1 recent: the VESC is up and talking
  float vin[2] = {0, 0};       // input voltage, V (0 = no recent reading)
  float iin[2] = {0, 0};       // battery current, A, negative = regen (0 = no recent reading)
  uint8_t fault[2] = {0, 0};   // latest fault code (COMM_GET_VALUES)
};

struct Send
{
  bool due = false;
  float minA = 0, maxA = 0; // l_in_current_min (negative), l_in_current_max
};

struct Output
{
  Send send[2];
  int read = -1;          // side whose GET_MCCONF to ask for (-1 = none)
  bool resetField = false; // set the setting to resetToA (the controller changed the limit itself)
  float resetToA = DefaultA;
};

class Controller
{
public:
  // startA: the target before anything is known. main.cpp starts at the 7.5 A
  // baseline (Charles, 2026-12-15: "always 7.5 unless a designed fall-back"), so
  // each VESC's first read is answered with 7.5 A directly: one frame, no dip to
  // 3 A on the way. The tests' default rig starts at the 3 A fall-back value.
  Controller() = default;
  explicit Controller(float startA) : target_(startA) {}

  Output update(const Inputs &in)
  {
    Output out;
    const uint32_t now = in.nowMs;
    ids_[0] = in.ids[0];
    ids_[1] = in.ids[1];

    // A VESC that stops talking may be rebooting: it comes back at its stored -3 A.
    // Fall back and read it again once it's back (the read is adopted as truth).
    for (int i = 0; i < 2; ++i)
    {
      Side &s = s_[i];
      if (s.wasFresh && !in.fresh[i])
      {
        if (s.sentA > DefaultA + MatchA || target_ > DefaultA + MatchA)
          fallback(now, "vesc-silent", i);
        s.sentKnown = false;
        s.verify = false;
        s.readAsked = false;
        s.failures = 0;
      }
      s.wasFresh = in.fresh[i];
    }

    // Bus voltage and battery current, and their per-second extremes for DBG BATT.
    float vin = 0, iin = 0;
    bool ovFault = false;
    for (int i = 0; i < 2; ++i)
    {
      vin = fmaxf(vin, in.vin[i]);
      iin += in.iin[i];
      ovFault = ovFault || in.fault[i] == FAULT_CODE_OVER_VOLTAGE;
      if (in.iin[i] < iinMin_[i])
        iinMin_[i] = in.iin[i];
      if (in.vin[i] > vinMax_[i])
        vinMax_[i] = in.vin[i];
    }
    const Trip trip = trip_.update(now, vin, iin, ovFault);
    trackResistance(now, vin, iin);
    bool force = false;
    if (trip != Trip::None)
    {
      ++trips_;
      log(now, "DBG EVT %lu regen-trip vin=%.1f iin=%.1f limit=%.1f why=%s vmin2s=%.1f faultL=%u faultR=%u\n",
          static_cast<unsigned long>(now), vin, iin, target_, tripName(trip), trip_.floor(), in.fault[0], in.fault[1]);
      if (trip == Trip::Rise && target_ > common::REGEN_SOFT_FLOOR_A + MatchA && epPeakA_ > 0 && epRiseV_ > 0)
        softFallback(now);
      else
        fallback(now, nullptr, -1);
      force = true; // to both VESCs now, talking or not, whatever we think they hold
    }

    // The setting. Lowering always goes through; a raise only when it's safe to.
    if (!resetPending_ && fabsf(in.requestedA - target_) > MatchA)
    {
      adaptive_ = false; // someone set it by hand: it stays where they put it
      if (in.requestedA < target_)
      {
        target_ = in.requestedA;
        raisePending_ = false;
      }
      else
      {
        const char *why = !in.applyDone      ? "vesc-apply-pending"
                          : !in.disarmed && in.requestedA > BaselineA + MatchA ? "not-disarmed"
                          : !in.fresh[0] || !in.fresh[1] ? "vesc-silent"
                          : nullptr;
        if (!why && !readyToRaise())
        {
          if (!raisePending_)
          {
            raisePending_ = true;
            raiseSinceMs_ = now;
          }
          if (now - raiseSinceMs_ > RaiseWaitMs)
            why = "no-readback";
        }
        if (why)
        {
          log(now, "DBG REGEN refused set=%.1f why=%s\n", in.requestedA, why);
          fallback(now, nullptr, -1);
        }
        else if (readyToRaise())
        {
          target_ = in.requestedA;
          raisePending_ = false;
        }
      }
    }
    // Recovery after a soft fall-back, without a power cycle: stopped in DISARM,
    // and the stops ridden since show a lower resistance (the pack warmed up, or
    // came off full), step back up toward the baseline. Never above what the
    // latest estimate allows, never while a read-back is outstanding.
    if (adaptive_ && !resetPending_ && in.disarmed && in.applyDone && in.fresh[0] && in.fresh[1] && readyToRaise() &&
        now - adaptMs_ >= common::REGEN_RECOVER_MS)
    {
      const float want = fminf(common::REGEN_LIMIT_BASELINE_A, allowedA());
      if (want >= target_ + 0.5f)
      {
        const float to = fminf(want, target_ + common::REGEN_LIMIT_MAX_RAISE_A);
        log(now, "DBG EVT %lu regen-recover from=%.1f to=%.1f r=%.3f\n", static_cast<unsigned long>(now), target_, to,
            rEst_);
        target_ = to;
        resetPending_ = true;
        resetToA_ = to;
        adaptMs_ = now;
        if (to >= common::REGEN_LIMIT_BASELINE_A - MatchA)
          adaptive_ = false;
      }
    }
    if (resetPending_)
    {
      out.resetField = true;
      out.resetToA = resetToA_;
      resetPending_ = false;
    }

    // Send wherever a VESC holds something else than the target. On a trip, send
    // to both regardless (the VESC ignores a frame equal to what it holds). A VESC
    // whose state is unknown is read first (below), not sent to blind.
    for (int i = 0; i < 2; ++i)
    {
      Side &s = s_[i];
      const bool differs = s.sentKnown && fabsf(s.sentA - target_) > MatchA;
      // A frame that RAISES a VESC (its read is below the target: the power-on
      // send when the controller starts at the baseline) waits until both VESCs
      // are talking and read and no VESC settings write runs, like any raise.
      // Lowering never waits.
      const bool raising = target_ > s.sentA + MatchA;
      const bool raiseOk = in.applyDone && in.fresh[0] && in.fresh[1] && s_[0].sentKnown && s_[1].sentKnown &&
                           s_[0].maxKnown && s_[1].maxKnown;
      const bool send = s.maxKnown && (force || (in.fresh[i] && differs && (!raising || raiseOk) &&
                                                 s.failures < MaxVerifyFailures));
      if (!send)
        continue;
      out.send[i] = {true, -target_, s.maxA};
      log(now, "DBG REGEN send set=%.1f id=%u max=%.1f\n", target_, ids_[i], s.maxA);
      s.sentA = target_;
      s.sentKnown = true;
      s.verify = true;
      s.verifyAtMs = now + VerifyDelayMs;
      s.readAsked = false;
      s.readTries = 0;
    }

    // Read-backs, one at a time (vesc_monitor.h serializes GETs anyway).
    for (int i = 0; i < 2 && out.read < 0; ++i)
    {
      Side &s = s_[i];
      const bool verifyDue = s.verify && static_cast<int32_t>(now - s.verifyAtMs) >= 0;
      const bool wanted = verifyDue || (!s.sentKnown && !s.verify) || (raisePending_ && !s.maxKnown);
      if (!wanted || !in.fresh[i] || static_cast<int32_t>(now - s.nextReadMs) < 0)
        continue;
      if (!s.readAsked)
      {
        out.read = i;
        s.readAsked = true;
        s.readAskedMs = now;
      }
      else if (now - s.readAskedMs > ReadTimeoutMs)
      {
        s.readAsked = false; // ask again on a later loop
        if (++s.readTries >= ReadTries)
        {
          s.readTries = 0;
          s.nextReadMs = now + ReadBackoffMs; // a VESC not answering GETs isn't asked every 500 ms forever
          if (verifyDue)
          {
            s.verify = false;
            log(now, "DBG REGEN set=%.1f id=%u readback=nan ok=0 why=no-reply\n", s.sentA, ids_[i]);
            s.sentKnown = false; // read it again (and adopt it) before trusting it
            if (target_ > DefaultA + MatchA)
              fallback(now, "no-readback", i);
          }
        }
      }
    }
    return out;
  }

  // Every GET_MCCONF reply from a VESC (ours or the periodic probe's).
  void onMcconf(int side, const uint8_t *reply, uint16_t len, uint32_t now)
  {
    float minA, maxA;
    if (side < 0 || side > 1 || !parseInputLimits(reply, len, minA, maxA))
      return;
    Side &s = s_[side];
    const float read = -minA; // magnitude, like the setting
    const bool asked = s.readAsked;
    s.readAsked = false;
    s.readTries = 0;
    s.maxKnown = true;
    s.readA = read;
    s.readKnown = true;
    if (s.verify)
    {
      // Only a reply to a GET asked after VerifyDelayMs counts: anything earlier
      // may have been answered before the VESC processed the limits frame.
      if (!asked || static_cast<int32_t>(now - s.verifyAtMs) < 0)
        return;
      const bool ok = fabsf(read - s.sentA) <= MatchA && fabsf(maxA - s.maxA) <= MatchA;
      log(now, "DBG REGEN set=%.1f id=%u readback=%.1f ok=%d max=%.1f\n", s.sentA, ids_[side], read, ok ? 1 : 0, maxA);
      s.verify = false;
      s.maxA = maxA;
      if (ok)
      {
        s.failures = 0;
        return;
      }
      ++s.failures;
      s.sentA = read; // what it really holds
      if (s.failures >= MaxVerifyFailures)
        log(now, "DBG REGEN giving-up id=%u readback=%.1f failures=%u\n", ids_[side], read, s.failures);
      if (target_ > DefaultA + MatchA)
        fallback(now, "verify-failed", side);
      return;
    }
    s.maxA = maxA;
    if (!s.sentKnown)
    {
      // First read since boot or since the VESC was silent: that's what it holds.
      s.sentA = read;
      s.sentKnown = true;
      log(now, "DBG REGEN read id=%u readback=%.1f max=%.1f\n", ids_[side], read, maxA);
      return;
    }
    if (fabsf(read - s.sentA) > MatchA)
    {
      // Periodic read-back disagrees: most likely the VESC rebooted (back to -3 A).
      log(now, "DBG EVT %lu regen-reset why=readback id=%u readback=%.1f expected=%.1f\n",
          static_cast<unsigned long>(now), ids_[side], read, s.sentA);
      s.sentA = read;
      if (target_ > DefaultA + MatchA)
        fallback(now, nullptr, side);
    }
  }

  // DBG BATT, once a second: what's in force, the read-backs, and per side the
  // peak regen (most negative battery current) and highest voltage since the
  // last line, so every stop's peak lands in the tap. Clears those peaks.
  int statusLine(char *buf, size_t size, uint32_t now)
  {
    const auto rb = [this](int i) { return s_[i].readKnown ? s_[i].readA : -1.0f; };
    const int n = snprintf(buf, size,
                           "DBG BATT %lu lim=%.1f rbL=%.1f rbR=%.1f iinMinL=%.1f iinMinR=%.1f vinMaxL=%.1f vinMaxR=%.1f "
                           "vmin2s=%.1f trips=%lu\n",
                           static_cast<unsigned long>(now), target_, rb(0), rb(1), iinMin_[0], iinMin_[1], vinMax_[0],
                           vinMax_[1], trip_.floor(), static_cast<unsigned long>(trips_));
    for (int i = 0; i < 2; ++i)
      iinMin_[i] = vinMax_[i] = 0;
    return n;
  }

  float target() const { return target_; }

  // True when nothing is raised: the target is the stored 3 A and every VESC is
  // known to hold it. A Bluetooth VESC write (vesc_patch.h) reads the whole live
  // mcconf and stores it to flash, so it must not run while a VESC holds a raised
  // limit in RAM, or that raised limit would be stored permanently.
  bool atDefault() const
  {
    if (target_ > DefaultA + MatchA)
      return false;
    for (const Side &s : s_)
      if (!s.sentKnown || s.sentA > DefaultA + MatchA)
        return false;
    return true;
  }
  uint32_t trips() const { return trips_; }

  // True when nothing is above `a`: the target is at or below it and every VESC
  // is known to hold at or below it. The Bluetooth VESC write gate asks this with
  // the 7.5 A baseline: a write stores the live limit, and the baseline is a
  // value the team wants stored, anything above it is not. A VESC just read at
  // the -8.5 A it still has in flash is above it, until the frame that lowers it
  // has been sent (the same loop; a failed read-back puts it back above).
  bool atOrBelow(float a) const
  {
    if (target_ > a + MatchA)
      return false;
    for (const Side &s : s_)
      if (!s.sentKnown || s.sentA > a + MatchA)
        return false;
    return true;
  }

  // True when a raise asked now goes through at once: both VESCs' limits are
  // known and no read-back is outstanding. main.cpp holds a raise back until
  // then, so the boot value is never refused (and reset) for being early.
  bool ready() const { return readyToRaise(); }

  // True when a raise to `askedA` would be taken now (main.cpp updateRegen;
  // until then it passes the limit in force, so the 7.5 A power-on value is
  // held, not refused). No VESC write running, both VESCs talking, both limits
  // read and no read-back outstanding; DISARM only above the baseline. Not
  // DISARM up to it: the chair is at the baseline from power-on in every mode.
  bool raiseAllowed(const Inputs &in, float askedA) const
  {
    return in.applyDone && in.fresh[0] && in.fresh[1] && readyToRaise() &&
           (in.disarmed || askedA <= BaselineA + MatchA);
  }

  // Queued log lines (main.cpp writes them when Bluetooth has room).
  bool hasLine() const { return count_ != 0; }
  const char *line() const { return lines_[head_]; }
  void popLine()
  {
    if (!count_)
      return;
    head_ = (head_ + 1) % MaxLines;
    --count_;
  }

private:
  struct Side
  {
    bool maxKnown = false;
    float maxA = 0;          // l_in_current_max as read from the VESC
    bool sentKnown = false;  // false until read: at boot and after a silence
    float sentA = DefaultA;  // what we believe the VESC holds (magnitude)
    bool readKnown = false;
    float readA = 0;         // last read-back (magnitude), for DBG BATT
    bool verify = false;     // a read-back of our last send is due
    uint32_t verifyAtMs = 0;
    bool readAsked = false;
    uint32_t readAskedMs = 0;
    uint8_t readTries = 0;
    uint32_t nextReadMs = 0; // no read before this (back-off after ReadTries unanswered GETs)
    uint8_t failures = 0;    // consecutive verify failures
    bool wasFresh = false;
  };

  bool readyToRaise() const
  {
    for (const Side &s : s_)
      if (!s.maxKnown || !s.sentKnown || s.verify)
        return false;
    return true;
  }

  // Back to 3 A: the target now, the setting on main.cpp's next look.
  void fallback(uint32_t now, const char *why, int side)
  {
    if (why)
      log(now, "DBG EVT %lu regen-reset why=%s id=%u limit=%.1f\n", static_cast<unsigned long>(now), why,
          side >= 0 ? ids_[side] : 0, target_);
    target_ = DefaultA;
    raisePending_ = false;
    resetPending_ = true;
    resetToA_ = DefaultA;
    adaptive_ = false;
  }

  // Resistance of the path to the pack (cells, protection board, connector,
  // leads), from each stretch of regen: the highest bus rise over the trip
  // reference divided by the highest charge current (both VESCs summed). Peaks,
  // not pairs: the voltage arrives at 5 Hz and the current at 50 Hz. Only
  // stretches that reached REGEN_EST_MIN_A count; a light touch on the brake is
  // mostly noise. 2026-12-05: 0.065 ohm on the warm pack of 12/02, 0.09-0.12 on a
  // pack left overnight in a cold shop.
  void trackResistance(uint32_t now, float vin, float iin)
  {
    const float floor = trip_.floor();
    if (iin < common::REGEN_TRIP_REGEN_A && vin >= common::REGEN_TRIP_VIN_VALID && floor > 0)
    {
      epActive_ = true;
      epLastMs_ = now;
      epPeakA_ = fmaxf(epPeakA_, -iin);
      epRiseV_ = fmaxf(epRiseV_, vin - floor);
    }
    else if (epActive_ && now - epLastMs_ > common::REGEN_TRIP_RECENT_MS)
    {
      if (epPeakA_ >= common::REGEN_EST_MIN_A && epRiseV_ > 0.2f)
      {
        const float r = epRiseV_ / epPeakA_;
        rEst_ = rKnown_ ? 0.5f * (rEst_ + r) : r;
        rKnown_ = true;
      }
      epActive_ = false;
      epPeakA_ = epRiseV_ = 0;
    }
  }

  // The limit per side that keeps the bus rise at REGEN_RISE_TARGET_V with the
  // resistance measured so far; the baseline until there is a measurement.
  float allowedA() const
  {
    if (!rKnown_ || rEst_ <= 0)
      return common::REGEN_LIMIT_BASELINE_A;
    const float a = common::REGEN_RISE_TARGET_V / rEst_ / 2.0f;
    return fminf(fmaxf(a, common::REGEN_SOFT_FLOOR_A), common::REGEN_LIMIT_MAX_A);
  }

  // A "rise" trip above the soft floor (Charles, 2026-12-05): the pack was still
  // taking the charge, the rise was current x resistance on a cold pack, and the
  // old fall-back to 3 A made every stop after it chatter (the -24 A motor limit
  // against a 3 A battery limit; experiments E17). So the limit drops only to
  // what the resistance seen in this stop allows, at least 1 A lower and never
  // under REGEN_SOFT_FLOOR_A. A rise trip at or under the floor, an OVER_VOLTAGE
  // fault and the bus over MAX_VIN still go to 3 A (fallback()).
  void softFallback(uint32_t now)
  {
    rEst_ = epRiseV_ / epPeakA_; // this stop, as it stands: the worst seen
    rKnown_ = true;
    const float to = floorf(fmaxf(common::REGEN_SOFT_FLOOR_A, fminf(allowedA(), target_ - 1.0f)) * 10.0f) / 10.0f;
    log(now, "DBG EVT %lu regen-soft from=%.1f to=%.1f r=%.3f rise=%.1f ipk=%.1f\n", static_cast<unsigned long>(now),
        target_, to, rEst_, epRiseV_, epPeakA_);
    target_ = to;
    raisePending_ = false;
    resetPending_ = true;
    resetToA_ = to;
    adaptive_ = true;
    adaptMs_ = now;
  }

  void log(uint32_t, const char *format, ...)
  {
    if (count_ == MaxLines)
      popLine(); // keep the newest
    va_list args;
    va_start(args, format);
    vsnprintf(lines_[(head_ + count_) % MaxLines], MaxLine, format, args);
    va_end(args);
    ++count_;
  }

  static constexpr size_t MaxLines = 8;
  static constexpr size_t MaxLine = 160;

  Side s_[2];
  uint8_t ids_[2] = {0, 0};
  float target_ = DefaultA;
  bool raisePending_ = false, resetPending_ = false;
  uint32_t raiseSinceMs_ = 0;
  TripDetector trip_;
  uint32_t trips_ = 0;
  float iinMin_[2] = {0, 0}, vinMax_[2] = {0, 0};
  // Resistance estimate and the soft fall-back (trackResistance, softFallback).
  bool epActive_ = false, rKnown_ = false, adaptive_ = false;
  uint32_t epLastMs_ = 0, adaptMs_ = 0;
  float epPeakA_ = 0, epRiseV_ = 0, rEst_ = 0, resetToA_ = DefaultA;
  char lines_[MaxLines][MaxLine] = {};
  size_t head_ = 0, count_ = 0;
};
} // namespace regen
