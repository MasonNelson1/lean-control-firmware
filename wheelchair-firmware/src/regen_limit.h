#pragma once

// Battery regen limit: how much charge current each VESC may push back into the
// battery while braking (mcconf l_in_current_min). Battery: Bioenno BLF-4830A,
// LiFePO4 16s, with a protection board whose charge trip current is unknown.
//
// What the limit is, at any moment (all numbers in drive_constants.h):
//   - at most the "Regen limit per side" setting: 8.5 A at every power-on (the
//     baseline the team settled on, E15), changed from the laptop with
//         python -X utf8 tools\chair_config.py set "regen" 5
//   - at most what the pack's RESTING voltage leaves room for (curveLimit): a
//     full pack gets 3 A, a pack at 53.5 V or less the full 8.5 A
//   - 3 A after a suspected protection trip (TripDetector), and it then stays
//     3 A until a power cycle or someone raises the setting on purpose: the
//     setting itself is put to 3 A, so it shows
//   - 3 A for a moment when one VESC is found holding less than the other and
//     it cannot be raised yet (both wheels must brake alike)
// Lowering is always immediate. Raising happens only while the chair is not
// braking on the motors (no regen current for a second), so a stop never gets
// stronger half way through, and at most once every 10 s.
//
// The baseline is meant to be stored in each VESC's flash too (vesc_set.py set
// l_in_current_min=-8.5), so a VESC powers up with it and braking never waits
// for this code. This code reads both VESCs after power-up, sends nothing until
// it knows the pack voltage, and then brings each VESC to the limit in force.
// A VESC that reboots mid-ride is read again when it is back.
//
// How it reaches the VESCs: CAN_PACKET_CONF_CURRENT_LIMITS_IN (23), the
// non-storing variant (24 would write flash). VESC 6.06 comm_can.c decode_msg:
//     float min = buffer_get_float32(data8, 1e3, &ind);
//     float max = buffer_get_float32(data8, 1e3, &ind);
//     ... mcconf->l_in_current_min = min; mcconf->l_in_current_max = max;
//     mc_interface_set_configuration(mcconf);
// so a power cycle brings the VESC back to what its flash holds. The frame sets
// BOTH limits, so l_in_current_max is first read back from the VESC (GET_MCCONF)
// and sent unchanged. mcpwm_foc_set_configuration stops the motor only when
// foc_f_zv or foc_hfi_samples change, so applying it mid-ride doesn't drop the motor.
//
// After every send it reads the motor config back and logs
//     DBG REGEN set=<A> id=<vesc> readback=<A> ok=<0|1> max=<A>
// Every change of the limit in force is logged as
//     DBG EVT <ms> regen-limit lim=<A> was=<A> base=<A> why=<reason> ...
// and DBG BATT (1 Hz) carries the limit, why, and what it is waiting for.
// Nothing is sent while a Bluetooth VESC write runs (vesc_apply.h Patcher): that
// write stores the motor config with the baseline in it and reads it back.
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

constexpr float BaselineA = common::REGEN_LIMIT_BASELINE_A; // 8.5 A: the setting's power-on value
constexpr float FallbackA = common::REGEN_LIMIT_FALLBACK_A; // 3 A: after a trip, and the bottom of the voltage curve
constexpr float MatchA = 0.01f;          // the VESC stores what it got: int32 mA / 1e3, exact to 1 mA
constexpr uint32_t VerifyDelayMs = 250;  // read back only after any GET asked before the send has answered (monitor waits 150 ms)
constexpr uint32_t ReadTimeoutMs = 500;  // GET_MCCONF reply ≈ 20 ms on the bus, plus one VALUES poll ahead of it
constexpr uint8_t ReadTries = 3;
constexpr uint32_t ReadBackoffMs = 5000; // after ReadTries unanswered GETs; the periodic probe still reads every 30 s
constexpr uint32_t RaiseWaitMs = 3000;   // a VESC found low waits this long for the read-backs a raise needs, then both go to the fallback
constexpr uint8_t MaxVerifyFailures = 3; // then stop sending to that VESC (logged) until it reboots or the setting is raised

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

// The voltage curve (drive_constants.h REGEN_CURVE_*): the regen limit per side
// a pack resting at `vrest` volts has room for, in STEP_A steps, never under the
// 3 A fallback. The caller caps it at the setting.
inline float curveLimit(float vrest)
{
  const float amps = (common::REGEN_CURVE_TOP_V - vrest) / common::REGEN_CURVE_V_PER_A;
  // +0.001 of a step: 8.4999 from float rounding is still 8.5.
  const float stepped = floorf(amps / common::REGEN_CURVE_STEP_A + 1e-3f) * common::REGEN_CURVE_STEP_A;
  return fminf(fmaxf(stepped, FallbackA), common::REGEN_LIMIT_MAX_A);
}

// The pack's resting voltage: the bus voltage while the summed battery current
// has been within +/-REST_A for SETTLE (neither driving nor charging), then a
// TAU low-pass. Kept while the chair is being ridden. The first sample after
// power-on counts at once: nothing has disturbed the pack yet.
class RestVoltage
{
public:
  // vin: bus voltage (0 = no reading). iin: battery current, both VESCs summed.
  // iinKnown: both VESCs' current readings are fresh.
  void update(uint32_t now, float vin, float iin, bool iinKnown)
  {
    if (!iinKnown)
    {
      if (everKnown_) // lost sight of the current: it may be anything
        busy(now);
      return;
    }
    everKnown_ = true;
    if (fabsf(iin) > common::REGEN_REST_A)
      return busy(now);
    if (vin < common::REGEN_TRIP_VIN_VALID)
      return;
    if (busySeen_ && now - busyMs_ < common::REGEN_REST_SETTLE_MS)
      return;
    if (!known_)
    {
      volts_ = vin;
      known_ = true;
    }
    else
    {
      const float dt = fminf(static_cast<float>(now - lastMs_), 1000.0f) / 1000.0f;
      volts_ += (vin - volts_) * dt / (common::REGEN_REST_TAU_S + dt);
    }
    lastMs_ = now;
  }

  bool known() const { return known_; }
  float volts() const { return volts_; } // 0 until known

private:
  void busy(uint32_t now)
  {
    busyMs_ = now;
    busySeen_ = true;
  }

  float volts_ = 0;
  bool known_ = false, everKnown_ = false, busySeen_ = false;
  uint32_t busyMs_ = 0, lastMs_ = 0;
};

struct Inputs
{
  uint32_t nowMs = 0;
  float requestedA = BaselineA; // the setting: the most regen the chair may use
  bool disarmed = false;
  bool vescWriteIdle = false;  // no Bluetooth VESC write or read job is running (vesc_apply.h)
  uint8_t ids[2] = {0, 0};     // left, right CAN ids
  bool fresh[2] = {false, false}; // STATUS_1 recent: the VESC is up and talking
  float vin[2] = {0, 0};       // input voltage, V (0 = no recent reading)
  float iin[2] = {0, 0};       // battery current, A, negative = regen (0 = no recent reading)
  bool iinKnown[2] = {false, false}; // iin is a recent reading, not the 0 that stands for none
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
  int read = -1;         // side whose GET_MCCONF to ask for (-1 = none)
  bool setField = false; // put the setting to fieldA (a trip: 3 A; a refused raise: what it was)
  float fieldA = 0;
};

class Controller
{
public:
  Output update(const Inputs &in)
  {
    Output out;
    const uint32_t now = in.nowMs;
    ids_[0] = in.ids[0];
    ids_[1] = in.ids[1];

    // A VESC that stops talking may be rebooting: it comes back holding what its
    // flash holds. Forget what we knew; it is read again once it is back, and
    // the result adopted as truth. The other VESC is left as it is meanwhile.
    for (int i = 0; i < 2; ++i)
    {
      Side &s = s_[i];
      if (s.wasFresh && !in.fresh[i])
      {
        log("DBG REGEN unknown id=%u why=vesc-silent held=%.1f\n", ids_[i], s.sentKnown ? s.sentA : -1.0f);
        s.sentKnown = false;
        s.verify = false;
        s.readAsked = false;
        s.failures = 0;
        s.surprise = false;
      }
      s.wasFresh = in.fresh[i];
    }

    // Bus voltage and battery current, and their per-second extremes for DBG BATT.
    float vin = 0, iin = 0;
    bool ovFault = false;
    const bool iinKnown = in.iinKnown[0] && in.iinKnown[1];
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
    rest_.update(now, vin, iin, iinKnown);
    // Braking on the motors: the VESCs whose current is known are charging the
    // battery. Blind: a VESC that is talking has no fresh current reading (a CAN
    // hiccup; it could be braking). A VESC that is not talking at all is not
    // driving its motor, so it counts as 0 A. Neither, for CALM_MS, is calm. At
    // power-on, before the first reading, nothing has happened yet.
    float knownIin = 0;
    bool blind = false;
    for (int i = 0; i < 2; ++i)
    {
      if (in.iinKnown[i])
        knownIin += in.iin[i];
      else
        blind = blind || in.fresh[i];
    }
    iinEverKnown_ = iinEverKnown_ || iinKnown;
    if (knownIin < common::REGEN_RAISE_CALM_A)
    {
      lastRegenMs_ = now;
      regenSeen_ = true;
    }
    if (blind && iinEverKnown_)
    {
      lastBlindMs_ = now;
      blindSeen_ = true;
    }
    braking_ = regenSeen_ && now - lastRegenMs_ < common::REGEN_RAISE_CALM_MS;
    blind_ = blindSeen_ && now - lastBlindMs_ < common::REGEN_RAISE_CALM_MS;

    const Trip trip = trip_.update(now, vin, iin, ovFault);
    if (trip != Trip::None)
    {
      ++trips_;
      log("DBG EVT %lu regen-trip vin=%.1f iin=%.1f limit=%.1f why=%s vmin2s=%.1f faultL=%u faultR=%u\n",
          static_cast<unsigned long>(now), vin, iin, target_, tripName(trip), trip_.floor(), in.fault[0], in.fault[1]);
      // Down to the fallback and kept there: the setting itself goes to 3 A, and
      // only a raise of the setting (or a power cycle) brings it back.
      tripHold_ = true;
      setting_ = FallbackA;
      hold_ = Why::None;
      fieldPending_ = fabsf(in.requestedA - FallbackA) > MatchA;
      setTarget(now, FallbackA, "trip");
      forcePending_ = true; // to both VESCs, talking or not, whatever we think they hold
    }

    // The setting. Lowering always goes through; a raise only in DISARM (the
    // settings protocol takes no Set at all outside DISARM, so this is a second
    // lock on the same door). It is a ceiling: the VESCs follow by the rules below.
    if (fieldPending_)
    {
      out.setField = true;
      out.fieldA = setting_;
      fieldPending_ = false;
    }
    else if (fabsf(in.requestedA - setting_) > MatchA)
    {
      const bool raise = in.requestedA > setting_;
      if (raise && !in.disarmed)
      {
        log("DBG REGEN refused set=%.1f why=not-disarmed\n", in.requestedA);
        out.setField = true;
        out.fieldA = setting_;
      }
      else
      {
        log("DBG REGEN setting=%.1f was=%.1f\n", in.requestedA, setting_);
        setting_ = in.requestedA;
        if (raise)
        {
          // Raised on purpose: a trip hold ends, a VESC we gave up on gets
          // another try, and the 10 s gap does not apply.
          tripHold_ = false;
          for (Side &s : s_)
            s.failures = 0;
          raiseNotBeforeMs_ = now;
        }
      }
    }

    // What the limit should be now. Until the pack's resting voltage is known
    // nothing changes: the VESCs keep what they hold.
    wait_ = Block::None;
    if (!rest_.known())
      wait_ = Block::NoVoltage;
    else
    {
      const float down = fminf(setting_, curveLimit(rest_.volts()));
      const float up = fminf(setting_, curveLimit(rest_.volts() + common::REGEN_CURVE_HYST_V));
      if (target_ > down + MatchA)
        setTarget(now, down, whyName(reasonFor(down)));
      else if (target_ < up - MatchA)
      {
        const Block block = raiseBlock(in, now);
        if (block == Block::None)
        {
          const bool wasHeld = hold_ != Why::None;
          hold_ = Why::None;
          raiseNotBeforeMs_ = now + common::REGEN_RAISE_GAP_MS;
          setTarget(now, up, wasHeld ? "restored" : whyName(reasonFor(up)));
        }
        else
          wait_ = block;
      }
      else
        hold_ = Why::None; // nothing above this to go back to: nothing is being held down
    }

    // A VESC holding less than the limit in force that cannot be raised right
    // now: the limit drops to the fallback so both wheels brake alike, and
    // comes back by the raise rule above. Mid-stop that is at once; while a
    // read-back, a current reading or the other VESC is merely slow to arrive,
    // after RaiseWaitMs.
    bool low = false;
    for (const Side &s : s_)
      low = low || (s.sentKnown && !s.verify && s.sentA < target_ - MatchA);
    const Block lowBlock = low && rest_.known() ? raiseBlock(in, now) : Block::None;
    if (lowBlock != Block::None && lowBlock != Block::Gap && target_ > FallbackA + MatchA)
    {
      if (!lowWaiting_)
      {
        lowWaiting_ = true;
        lowSinceMs_ = now;
      }
      if (lowBlock == Block::Braking || lowBlock == Block::GaveUp || now - lowSinceMs_ > RaiseWaitMs)
        holdDown(now, Why::VescLow, blockName(lowBlock));
    }
    else
      lowWaiting_ = false;

    // Sends. Lowering a VESC toward the limit: always. Raising one: only by the
    // raise rule. After a trip: both, regardless (the VESC ignores a frame equal
    // to what it holds). A VESC whose state is unknown is read first (below),
    // not sent to blind. Nothing at all while a Bluetooth VESC write runs: the
    // wheels are still for it, and its read-back must see what it wrote.
    if (in.vescWriteIdle && (rest_.known() || forcePending_))
    {
      const bool mayRaise = rest_.known() && raiseBlock(in, now) <= Block::Gap;
      for (int i = 0; i < 2; ++i)
      {
        Side &s = s_[i];
        const bool lower = s.sentKnown && s.sentA > target_ + MatchA;
        const bool raise = s.sentKnown && s.sentA < target_ - MatchA && mayRaise;
        const bool wanted = in.fresh[i] && !s.verify && s.failures < MaxVerifyFailures && (lower || raise);
        if (!s.maxKnown || !(forcePending_ || wanted))
          continue;
        if (s.surprise && s.sentKnown)
          log("DBG EVT %lu regen-correct id=%u found=%.1f to=%.1f\n", static_cast<unsigned long>(now), ids_[i],
              s.sentA, target_);
        s.surprise = false;
        out.send[i] = {true, -target_, s.maxA};
        log("DBG REGEN send set=%.1f id=%u max=%.1f\n", target_, ids_[i], s.maxA);
        s.sentA = target_;
        s.sentKnown = true;
        s.verify = true;
        s.verifyAtMs = now + VerifyDelayMs;
        s.readAsked = false;
        s.readTries = 0;
      }
      forcePending_ = false;
    }

    // Read-backs, one at a time (vesc_monitor.h serializes GETs anyway). None
    // while a Bluetooth VESC write runs: the monitor sends nothing then, so the
    // wait must not count as a VESC not answering.
    if (!in.vescWriteIdle)
    {
      for (Side &s : s_)
      {
        if (s.readAsked)
          s.readAskedMs = now;
        if (s.verify && static_cast<int32_t>(now + VerifyDelayMs - s.verifyAtMs) > 0)
          s.verifyAtMs = now + VerifyDelayMs;
      }
      return out;
    }
    for (int i = 0; i < 2 && out.read < 0; ++i)
    {
      Side &s = s_[i];
      const bool verifyDue = s.verify && static_cast<int32_t>(now - s.verifyAtMs) >= 0;
      const bool wanted = verifyDue || (!s.sentKnown && !s.verify);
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
            log("DBG REGEN set=%.1f id=%u readback=nan ok=0 why=no-reply\n", s.sentA, ids_[i]);
            s.sentKnown = false; // read it again (and adopt it) before trusting it
            if (++s.failures >= MaxVerifyFailures)
              log("DBG REGEN giving-up id=%u readback=nan failures=%u\n", ids_[i], s.failures);
            holdDown(now, Why::NoReadback, "no-reply");
          }
        }
      }
    }
    return out;
  }

  // Every GET_MCCONF reply from a VESC (ours or the periodic probe's). Returns
  // true when it answered a read this controller asked for.
  bool onMcconf(int side, const uint8_t *reply, uint16_t len, uint32_t now)
  {
    float minA, maxA;
    if (side < 0 || side > 1 || !parseInputLimits(reply, len, minA, maxA))
      return false;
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
        return asked;
      const bool ok = fabsf(read - s.sentA) <= MatchA && fabsf(maxA - s.maxA) <= MatchA;
      log("DBG REGEN set=%.1f id=%u readback=%.1f ok=%d max=%.1f\n", s.sentA, ids_[side], read, ok ? 1 : 0, maxA);
      s.verify = false;
      s.maxA = maxA;
      if (ok)
      {
        s.failures = 0;
        return asked;
      }
      ++s.failures;
      s.sentA = read; // what it really holds
      if (s.failures >= MaxVerifyFailures)
        log("DBG REGEN giving-up id=%u readback=%.1f failures=%u\n", ids_[side], read, s.failures);
      if (read < target_ - MatchA) // a raise it did not take: the other one comes down to match
        holdDown(now, Why::VerifyFailed, "readback");
      return asked;
    }
    s.maxA = maxA;
    if (!s.sentKnown)
    {
      // First read since power-up, since the VESC was silent, or since a
      // Bluetooth VESC write: that's what it holds.
      s.sentA = read;
      s.sentKnown = true;
      s.foundA = read;
      s.foundKnown = true;
      s.surprise = fabsf(read - target_) > MatchA;
      log("DBG REGEN read id=%u readback=%.1f max=%.1f\n", ids_[side], read, maxA);
      return asked;
    }
    if (fabsf(read - s.sentA) > MatchA)
    {
      // Periodic read-back disagrees: most likely the VESC rebooted unseen.
      log("DBG EVT %lu regen-reset why=readback id=%u readback=%.1f expected=%.1f\n",
          static_cast<unsigned long>(now), ids_[side], read, s.sentA);
      s.sentA = read;
      s.surprise = true;
    }
    return asked;
  }

  // A Bluetooth VESC write just stored that VESC's motor config: it now holds
  // the baseline (vesc_patch.h puts it in), whatever the limit in force is.
  // Read it again and bring it back.
  void invalidate(int side)
  {
    if (side < 0 || side > 1)
      return;
    Side &s = s_[side];
    s.sentKnown = false;
    s.verify = false;
    s.readAsked = false;
    s.readTries = 0;
    s.nextReadMs = 0;
    s.surprise = false;
  }

  // DBG BATT, once a second: the limit in force and why, the read-backs, and
  // per side the peak regen (most negative battery current) and highest voltage
  // since the last line, so every stop's peak lands in the tap. Clears those
  // peaks. Fields after trips= are new on 2026-12-02:
  //   base  the baseline, A                set   the setting (ceiling), A
  //   curve what the voltage curve allows, A (-1 = resting voltage not known yet)
  //   vrest the pack's resting voltage, V (0 = not known yet)
  //   ok    1 = both VESCs read back holding lim
  //   why   base | setting | voltage | trip | vesc-low | verify-failed | no-readback | no-voltage
  //   wait  what a raise toward the curve is waiting for, - = nothing
  //   fndL/fndR what each VESC held when first read after power-up or after it
  //         last went silent (its flash value if it had just powered up), -1 = not read
  int statusLine(char *buf, size_t size, uint32_t now)
  {
    const auto rb = [this](int i) { return s_[i].readKnown ? s_[i].readA : -1.0f; };
    const auto fnd = [this](int i) { return s_[i].foundKnown ? s_[i].foundA : -1.0f; };
    const int n = snprintf(buf, size,
                           "DBG BATT %lu lim=%.1f rbL=%.1f rbR=%.1f iinMinL=%.1f iinMinR=%.1f vinMaxL=%.1f vinMaxR=%.1f "
                           "vmin2s=%.1f trips=%lu base=%.1f set=%.1f curve=%.1f vrest=%.2f ok=%d why=%s wait=%s "
                           "fndL=%.1f fndR=%.1f\n",
                           static_cast<unsigned long>(now), target_, rb(0), rb(1), iinMin_[0], iinMin_[1], vinMax_[0],
                           vinMax_[1], trip_.floor(), static_cast<unsigned long>(trips_), BaselineA, setting_,
                           rest_.known() ? curveLimit(rest_.volts()) : -1.0f, rest_.volts(), confirmed() ? 1 : 0,
                           whyName(why()), blockName(wait_), fnd(0), fnd(1));
    for (int i = 0; i < 2; ++i)
      iinMin_[i] = vinMax_[i] = 0;
    return n;
  }

  float target() const { return target_; }   // the limit in force, A per side
  float setting() const { return setting_; } // the ceiling asked for
  float restVolts() const { return rest_.volts(); }
  uint32_t trips() const { return trips_; }
  bool tripHold() const { return tripHold_; }

  // True when both VESCs are known (read back) to hold the limit in force.
  bool confirmed() const
  {
    for (const Side &s : s_)
      if (!s.sentKnown || s.verify || fabsf(s.sentA - target_) > MatchA)
        return false;
    return true;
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
  // Why the limit in force is what it is (DBG BATT why=).
  enum class Why : uint8_t { None, Base, Setting, Voltage, Trip, VescLow, VerifyFailed, NoReadback, NoVoltage };
  // What keeps a raise from going out now, mildest first: None and Gap do not
  // stop a VESC that is merely behind from being brought up.
  enum class Block : uint8_t { None, Gap, Readback, VescWrite, VescSilent, Blind, Braking, GaveUp, NoVoltage };

  static const char *whyName(Why w)
  {
    switch (w)
    {
    case Why::Base: return "base";
    case Why::Setting: return "setting";
    case Why::Voltage: return "voltage";
    case Why::Trip: return "trip";
    case Why::VescLow: return "vesc-low";
    case Why::VerifyFailed: return "verify-failed";
    case Why::NoReadback: return "no-readback";
    case Why::NoVoltage: return "no-voltage";
    default: return "-";
    }
  }
  static const char *blockName(Block b)
  {
    switch (b)
    {
    case Block::Gap: return "raise-gap";
    case Block::Readback: return "readback";
    case Block::VescWrite: return "vesc-write";
    case Block::VescSilent: return "vesc-silent";
    case Block::Blind: return "current-unknown";
    case Block::Braking: return "braking";
    case Block::GaveUp: return "vesc-gave-up";
    case Block::NoVoltage: return "no-voltage";
    default: return "-";
    }
  }

  struct Side
  {
    bool maxKnown = false;
    float maxA = 0;          // l_in_current_max as read from the VESC
    bool sentKnown = false;  // false until read: at boot, after a silence, after a Bluetooth VESC write
    float sentA = BaselineA; // what we believe the VESC holds (magnitude)
    bool readKnown = false;
    float readA = 0;         // last read-back (magnitude), for DBG BATT
    bool foundKnown = false;
    float foundA = 0;        // what it held when first read (DBG BATT fndL/fndR)
    bool surprise = false;   // it was found holding something else than the limit in force
    bool verify = false;     // a read-back of our last send is due
    uint32_t verifyAtMs = 0;
    bool readAsked = false;
    uint32_t readAskedMs = 0;
    uint8_t readTries = 0;
    uint32_t nextReadMs = 0; // no read before this (back-off after ReadTries unanswered GETs)
    uint8_t failures = 0;    // consecutive sends it did not take
    bool wasFresh = false;
  };

  // The worst thing in the way of a raise right now (Block order).
  Block raiseBlock(const Inputs &in, uint32_t now) const
  {
    for (const Side &s : s_)
      if (s.failures >= MaxVerifyFailures)
        return Block::GaveUp;
    if (braking_)
      return Block::Braking;
    if (blind_)
      return Block::Blind;
    if (!in.fresh[0] || !in.fresh[1])
      return Block::VescSilent;
    if (!in.vescWriteIdle)
      return Block::VescWrite;
    for (const Side &s : s_)
      if (!s.maxKnown || !s.sentKnown || s.verify)
        return Block::Readback;
    if (static_cast<int32_t>(now - raiseNotBeforeMs_) < 0)
      return Block::Gap;
    return Block::None;
  }

  // What limits `limit` when nothing is holding it down.
  Why reasonFor(float limit) const
  {
    if (tripHold_)
      return Why::Trip;
    if (rest_.known() && limit < setting_ - MatchA)
      return Why::Voltage;
    return fabsf(setting_ - BaselineA) > MatchA ? Why::Setting : Why::Base;
  }
  Why why() const
  {
    if (hold_ != Why::None)
      return hold_;
    return rest_.known() ? reasonFor(target_) : Why::NoVoltage;
  }

  // The limit in force changes: one DBG EVT line, always.
  void setTarget(uint32_t now, float limit, const char *why)
  {
    if (fabsf(limit - target_) <= MatchA)
      return;
    log("DBG EVT %lu regen-limit lim=%.1f was=%.1f base=%.1f why=%s set=%.1f vrest=%.2f\n",
        static_cast<unsigned long>(now), limit, target_, BaselineA, why, setting_, rest_.volts());
    target_ = limit;
  }

  // Both VESCs to the fallback until a raise is allowed again (the raise rule
  // in update() brings the limit back, RAISE_GAP later at the earliest).
  void holdDown(uint32_t now, Why why, const char *detail)
  {
    lowWaiting_ = false;
    if (target_ <= FallbackA + MatchA)
      return;
    hold_ = why;
    raiseNotBeforeMs_ = now + common::REGEN_RAISE_GAP_MS;
    char reason[40];
    snprintf(reason, sizeof(reason), "%s/%s", whyName(why), detail);
    setTarget(now, FallbackA, reason);
  }

  void log(const char *format, ...)
  {
    if (count_ == MaxLines)
      popLine(); // keep the newest
    va_list args;
    va_start(args, format);
    vsnprintf(lines_[(head_ + count_) % MaxLines], MaxLine, format, args);
    va_end(args);
    ++count_;
  }

  static constexpr size_t MaxLines = 12;
  static constexpr size_t MaxLine = 160;

  Side s_[2];
  uint8_t ids_[2] = {0, 0};
  float target_ = BaselineA;  // the limit in force
  float setting_ = BaselineA; // the ceiling: the setting, or 3 A after a trip
  bool tripHold_ = false;     // a trip put the setting to 3 A and nobody has raised it since
  Why hold_ = Why::None;      // why the limit is held at the fallback, if it is
  Block wait_ = Block::None;  // what a raise is waiting for (DBG BATT wait=)
  bool fieldPending_ = false, forcePending_ = false;
  bool lowWaiting_ = false;
  uint32_t lowSinceMs_ = 0;
  uint32_t raiseNotBeforeMs_ = 0;
  bool braking_ = false, blind_ = false; // within CALM_MS of regen / of a talking VESC without a current reading
  bool regenSeen_ = false, blindSeen_ = false, iinEverKnown_ = false;
  uint32_t lastRegenMs_ = 0, lastBlindMs_ = 0;
  TripDetector trip_;
  RestVoltage rest_;
  uint32_t trips_ = 0;
  float iinMin_[2] = {0, 0}, vinMax_[2] = {0, 0};
  char lines_[MaxLines][MaxLine] = {};
  size_t head_ = 0, count_ = 0;
};
} // namespace regen
