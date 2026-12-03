#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

#include "drive_constants.h"

// ============================================================
// VESC settings over Bluetooth: the pure parts (no hardware; unit-tested in
// tests/native/vesc_patch_test.cpp). tools/vesc_set.py builds the requests;
// vesc_apply.h runs them over CAN; main.cpp answers the config-protocol
// commands below.
//
// A patch names one VESC (left/right), one config (mcconf/appconf) and up to
// MaxEntries byte ranges, each with the bytes the laptop believes are there now
// (expect) and the bytes it wants (value). The Teensy GETs the live config,
// refuses unless every expect matches (compare-and-swap: a stale laptop view
// can't clobber anything), patches, SETs the whole config, re-GETs and checks
// that the read-back equals what it sent. SET_MCCONF/SET_APPCONF store to the
// VESC's flash: a change stays until it is reverted.
//
// The battery regen limit (l_in_current_min) is the one field the Teensy itself
// changes on the VESCs while it runs, without storing it (regen_limit.h: voltage
// curve, trip fallback). A motor-config write stores the WHOLE config, so it
// would store whatever that limit happens to be. It never does: every motor
// config goes out with the baseline in that field (pinRegen below), and a
// request can name the field only to store exactly the baseline. main.cpp then
// has the regen controller read that VESC again and put the live limit back.
//
// Only the allowlisted fields below can be written, within their bounds. The
// laptop tool (tools/vesc_set.py ALLOW) carries the same table with the reason
// for every bound; tools/tests/test_vesc_set.py checks the two agree.
// ============================================================

namespace vescpatch
{
// Config-protocol commands (src/config/Protocol.h routes ids >= 0x40 here).
constexpr uint8_t CmdPatch = 0x40;  // side kind n {off len expect value}... -> result token
constexpr uint8_t CmdStatus = 0x41; // -> token result side kind n {off len observed}...
constexpr uint8_t CmdRead = 0x42;   // side kind n {off len}... -> result token (read only; poll CmdStatus)

constexpr uint8_t MaxEntries = 8;
constexpr uint8_t MaxEntryBytes = 4;
// Config sizes on VESC firmware 6.06, without the command byte.
constexpr uint16_t McConfBytes = 483;
constexpr uint16_t AppConfBytes = 278;
inline uint16_t confBytes(bool motor) { return motor ? McConfBytes : AppConfBytes; }

// Below this wheel speed (both wheels) a write may start. The VESC stops the
// motor while it writes flash, so the wheels must already be still.
constexpr float StillRpm = 3.0f;
// STATUS_1 (50 Hz) must be this fresh on the target VESC.
constexpr uint32_t FreshMs = 200;

enum class Result : uint8_t
{
  Ok = 0,           // written and verified; for a read, the bytes are in the status
  Running = 1,      // still going: poll CmdStatus
  NotDisarmed = 2,  // only in DISARM
  Moving = 3,       // a wheel is turning (>= StillRpm)
  Busy = 4,         // another VESC write/read, or the bench test, is running
  StatusStale = 5,  // the target VESC's STATUS_1 is missing or old
  NotAllowed = 6,   // a byte range that is not an allowlisted field
  OutOfBounds = 7,  // a value outside its bounds, or a cross-field rule
  Stale = 8,        // compare-and-swap: the VESC holds other bytes than expected (status has them)
  NoReply = 9,      // the VESC didn't answer (nothing written, as far as the read-back shows)
  VerifyFailed = 10,// the read-back differs from what was sent (status has the read-back)
  Aborted = 11,     // the chair left DISARM before the write went out: nothing written
  BadLength = 12,   // the VESC's config isn't the 6.06 size
  SafetyBrake = 13, // the safety brake is latched (DISARM blinking): press DISARM first
  Idle = 14,        // nothing has run since boot
  Malformed = 15,   // the request doesn't parse
  RegenRaised = 16, // not returned since 2026-12-02 (a write now always stores the baseline regen limit); the number stays taken
};

inline const char *resultName(Result r)
{
  switch (r)
  {
  case Result::Ok: return "ok";
  case Result::Running: return "running";
  case Result::NotDisarmed: return "not-disarmed";
  case Result::Moving: return "moving";
  case Result::Busy: return "busy";
  case Result::StatusStale: return "status-stale";
  case Result::NotAllowed: return "not-allowed";
  case Result::OutOfBounds: return "out-of-bounds";
  case Result::Stale: return "stale";
  case Result::NoReply: return "no-reply";
  case Result::VerifyFailed: return "VERIFY-FAILED";
  case Result::Aborted: return "aborted";
  case Result::BadLength: return "bad-length";
  case Result::SafetyBrake: return "safety-brake";
  case Result::Idle: return "idle";
  case Result::Malformed: return "malformed";
  case Result::RegenRaised: return "regen-raised";
  }
  return "?";
}

struct Entry
{
  uint16_t off = 0;
  uint8_t len = 0;
  uint8_t expect[MaxEntryBytes] = {};
  uint8_t value[MaxEntryBytes] = {};
};

struct Request
{
  uint8_t side = 0; // 0 = left, 1 = right
  bool motor = true; // mcconf (true) or appconf
  bool readOnly = false;
  uint8_t n = 0;
  Entry e[MaxEntries];
};

// Wire format (little-endian offsets, as the rest of the config protocol):
//   patch: side(0 L, 1 R) kind(0 mc, 1 app) n, then n x [off u16, len u8, expect[len], value[len]]
//   read:  side kind n, then n x [off u16, len u8]
// Offsets count from the first config byte (the signature), not the command byte.
inline bool parse(const uint8_t *body, size_t size, bool readOnly, Request &out)
{
  Request r;
  r.readOnly = readOnly;
  if (size < 3 || body[0] > 1 || body[1] > 1 || body[2] == 0 || body[2] > MaxEntries)
    return false;
  r.side = body[0];
  r.motor = body[1] == 0;
  r.n = body[2];
  size_t at = 3;
  const uint16_t total = confBytes(r.motor);
  for (uint8_t k = 0; k < r.n; ++k)
  {
    if (at + 3 > size)
      return false;
    Entry &e = r.e[k];
    e.off = (uint16_t)(body[at] | (body[at + 1] << 8));
    e.len = body[at + 2];
    at += 3;
    if (e.len == 0 || e.len > MaxEntryBytes || e.off + e.len > total)
      return false;
    if (!readOnly)
    {
      if (at + 2 * e.len > size)
        return false;
      memcpy(e.expect, body + at, e.len);
      memcpy(e.value, body + at + e.len, e.len);
      at += 2 * e.len;
    }
    // No two entries may touch the same byte.
    for (uint8_t j = 0; j < k; ++j)
      if (e.off < r.e[j].off + r.e[j].len && r.e[j].off < e.off + e.len)
        return false;
  }
  if (at != size)
    return false;
  out = r;
  return true;
}

// ---------------------------------------------------------------- encodings
// Big-endian, as confgenerator_6_06.c / buffer.c.

inline uint32_t be32(const uint8_t *p)
{
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
inline uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }

// buffer_get_float32_auto (VESC buffer.c).
inline float getFloat32Auto(const uint8_t *p)
{
  const uint32_t res = be32(p);
  int e = (res >> 23) & 0xFF;
  const uint32_t sigI = res & 0x7FFFFF;
  const bool neg = res & (1U << 31);
  float sig = 0.0f;
  if (e != 0 || sigI != 0)
  {
    sig = (float)sigI / (8388608.0f * 2.0f) + 0.5f;
    e -= 126;
  }
  if (neg)
    sig = -sig;
  return ldexpf(sig, e);
}

// buffer_append_float32_auto (VESC buffer.c).
inline void putFloat32Auto(float number, uint8_t *p)
{
  if (fabsf(number) < 1.5e-38f)
    number = 0.0f; // subnormals: not handled by this encoding
  int e = 0;
  const float sig = frexpf(number, &e);
  const float sigAbs = fabsf(sig);
  uint32_t sigI = 0;
  if (sigAbs >= 0.5f)
  {
    sigI = (uint32_t)((sigAbs - 0.5f) * 2.0f * 8388608.0f);
    e += 126;
  }
  uint32_t res = ((uint32_t)(e & 0xFF) << 23) | (sigI & 0x7FFFFF);
  if (sig < 0)
    res |= 1U << 31;
  p[0] = res >> 24;
  p[1] = res >> 16;
  p[2] = res >> 8;
  p[3] = res;
}

// ---------------------------------------------------------------- allowlist

enum class Type : uint8_t { U8, U16, U32, F16, F32Auto };
inline uint8_t typeBytes(Type t)
{
  return t == Type::U8 ? 1 : t == Type::U16 || t == Type::F16 ? 2 : 4;
}

struct Field
{
  const char *name;
  bool motor;
  uint16_t off;
  Type type;
  float scale; // float16 only
  float lo, hi;
};

// The writable fields and their bounds. Offsets from tools/vesc_conf.py's layout
// of confgenerator_6_06.c; the reasons for each bound are in tools/vesc_set.py.
// Never motor parameters (R, L, flux linkage, hall table, sensor mode, detection).
inline const Field *allowlist(size_t &count)
{
  static const Field fields[] = {
      // mcconf: speed PID
      {"s_pid_kp", true, 325, Type::F32Auto, 0, 0.0f, 0.05f},
      {"s_pid_ki", true, 329, Type::F32Auto, 0, 0.0f, 0.05f},
      {"s_pid_kd", true, 333, Type::F32Auto, 0, 0.0f, 0.005f},
      {"s_pid_kd_filter", true, 337, Type::F16, 10000, 0.01f, 1.0f},
      {"s_pid_min_erpm", true, 339, Type::F32Auto, 0, 100.0f, 1500.0f},
      {"s_pid_allow_braking", true, 343, Type::U8, 0, 1.0f, 1.0f}, // pinned to 1: 0 stops the speed loop braking
      {"s_pid_ramp_erpms_s", true, 344, Type::F32Auto, 0, 1000.0f, 50000.0f},
      // mcconf: current limits (cross-field rules against l_abs_current_max in checkTarget)
      {"l_current_max", true, 8, Type::F32Auto, 0, 5.0f, 40.0f},
      {"l_current_min", true, 12, Type::F32Auto, 0, -30.0f, -10.0f},
      {"l_in_current_max", true, 16, Type::F32Auto, 0, 5.0f, 30.0f},
      {"l_in_current_min", true, 20, Type::F32Auto, 0, -8.5f, -8.5f}, // pinned to the baseline (pinRegen)
      // mcconf: hall interpolation
      {"foc_hall_interp_erpm", true, 227, Type::F32Auto, 0, 100.0f, 2000.0f},
      // appconf
      {"timeout_msec", false, 5, Type::U32, 0, 100.0f, 1000.0f},
      {"timeout_brake_current", false, 9, Type::F32Auto, 0, 2.0f, 15.0f},
      {"can_status_rate_1", false, 13, Type::U16, 0, 25.0f, 100.0f},
      {"can_status_rate_2", false, 15, Type::U16, 0, 1.0f, 50.0f},
      {"can_status_msgs_r1", false, 17, Type::U8, 0, 1.0f, 31.0f}, // bits 0-4 = STATUS_1..5; keeps bit 0
      {"can_status_msgs_r2", false, 18, Type::U8, 0, 0.0f, 31.0f},
  };
  count = sizeof(fields) / sizeof(fields[0]);
  return fields;
}

// Not writable, but read for the cross-field current rules.
constexpr uint16_t AbsCurrentMaxOff = 28; // mcconf l_abs_current_max, float32_auto
constexpr uint16_t CurrentMaxOff = 8;
constexpr uint16_t CurrentMinOff = 12;
constexpr uint16_t StatusMsgsR1Off = 17;
constexpr uint16_t InCurrentMinOff = 20; // mcconf l_in_current_min, float32_auto (written by pinRegen)
// The allowlist row above carries the baseline as a plain number (the laptop
// tool's test reads the table as text); this keeps it tied to the constant.
static_assert(common::REGEN_LIMIT_BASELINE_A == 8.5f, "update l_in_current_min's bounds in allowlist() and tools/vesc_set.py ALLOW");

inline const Field *findField(bool motor, uint16_t off, uint8_t len)
{
  size_t count = 0;
  const Field *f = allowlist(count);
  for (size_t i = 0; i < count; ++i)
    if (f[i].motor == motor && f[i].off == off && typeBytes(f[i].type) == len)
      return &f[i];
  return nullptr;
}

// The field's value from config bytes p (pointing at the field). Scaled the way
// the VESC deserializes it (buffer_get_float16 = int16 / scale).
inline float decode(const Field &f, const uint8_t *p)
{
  switch (f.type)
  {
  case Type::U8: return p[0];
  case Type::U16: return be16(p);
  case Type::U32: return (float)be32(p);
  case Type::F16: return (float)(int16_t)be16(p) / f.scale;
  case Type::F32Auto: return getFloat32Auto(p);
  }
  return NAN;
}

// Every entry must be exactly one allowlisted field of the request's config.
// Reads may name any in-range bytes (parse() checked the range).
inline Result checkRequest(const Request &r)
{
  if (r.readOnly)
    return Result::Ok;
  for (uint8_t k = 0; k < r.n; ++k)
    if (!findField(r.motor, r.e[k].off, r.e[k].len))
      return Result::NotAllowed;
  return Result::Ok;
}

// Early refusal, before any CAN traffic: every new value within its own bounds.
inline Result checkValues(const Request &r)
{
  for (uint8_t k = 0; k < r.n; ++k)
  {
    const Field *f = findField(r.motor, r.e[k].off, r.e[k].len);
    if (!f)
      return Result::NotAllowed;
    const float v = decode(*f, r.e[k].value);
    if (!(v >= f->lo && v <= f->hi))
      return Result::OutOfBounds;
  }
  return Result::Ok;
}

// Bounds and cross-field rules on the config we would write (target), for the
// fields this request changes. The rules use the VESC's own l_abs_current_max:
//   l_current_max  <= l_abs_current_max / 1.5 (where both VESCs sit now: 32.68 vs 49.03)
//   |l_current_min| <= l_abs_current_max / 2  (the 2x rule: braking surges overshoot the
//       setting; court 2026-11-22 tripped ABS_OVER_CURRENT at -32.68 A)
//   can_status_msgs_r1 keeps bit 0 (STATUS_1: wheel RPM, which every drive mode needs)
inline Result checkTarget(const Request &r, const uint8_t *target)
{
  for (uint8_t k = 0; k < r.n; ++k)
  {
    const Field *f = findField(r.motor, r.e[k].off, r.e[k].len);
    if (!f)
      return Result::NotAllowed;
    const float v = decode(*f, target + f->off);
    if (!(v >= f->lo && v <= f->hi)) // NaN fails too
      return Result::OutOfBounds;
    if (!r.motor && f->off == StatusMsgsR1Off && !((uint8_t)v & 1))
      return Result::OutOfBounds;
    if (r.motor && (f->off == CurrentMaxOff || f->off == CurrentMinOff))
    {
      const float absMax = getFloat32Auto(target + AbsCurrentMaxOff);
      if (!(absMax > 0.0f))
        return Result::OutOfBounds;
      if (f->off == CurrentMaxOff && v * 1.5f > absMax * 1.0001f)
        return Result::OutOfBounds;
      if (f->off == CurrentMinOff && -v * 2.0f > absMax * 1.0001f)
        return Result::OutOfBounds;
    }
  }
  return Result::Ok;
}

// Compare-and-swap. live/target are config bytes (no command byte), len long.
// Every entry's expect must equal the live bytes; then target = live with the
// values written in. *badEntry = the first mismatching entry on Stale.
inline Result applyCas(const Request &r, const uint8_t *live, uint16_t len, uint8_t *target, uint8_t *badEntry)
{
  if (len != confBytes(r.motor))
    return Result::BadLength;
  for (uint8_t k = 0; k < r.n; ++k)
    if (memcmp(live + r.e[k].off, r.e[k].expect, r.e[k].len) != 0)
    {
      if (badEntry)
        *badEntry = k;
      return Result::Stale;
    }
  memcpy(target, live, len);
  for (uint8_t k = 0; k < r.n; ++k)
    memcpy(target + r.e[k].off, r.e[k].value, r.e[k].len);
  return Result::Ok;
}

// A motor config is only ever stored with the baseline regen limit in it,
// whatever the VESC holds live (the Teensy's limit in force: voltage curve,
// trip fallback, a test value). Writes it into target (config bytes, no command
// byte). Returns true when the request itself names the field: that is the
// deliberate "store the baseline" write, which must go out even when the live
// value already equals it, because live is RAM and says nothing about flash.
inline bool pinRegen(const Request &r, uint8_t *target)
{
  if (!r.motor)
    return false;
  putFloat32Auto(-common::REGEN_LIMIT_BASELINE_A, target + InCurrentMinOff);
  for (uint8_t k = 0; k < r.n; ++k)
    if (r.e[k].off == InCurrentMinOff)
      return true;
  return false;
}

// True when the patch changes nothing (every value equals its expect).
inline bool noChange(const Request &r)
{
  for (uint8_t k = 0; k < r.n; ++k)
    if (memcmp(r.e[k].expect, r.e[k].value, r.e[k].len) != 0)
      return false;
  return true;
}

// The chair-state gates, checked when the request arrives.
struct Gate
{
  bool disarmed = false;
  bool safetyBrake = false;
  bool benchActive = false;
  bool writerBusy = false; // a VESC write or read job (vesc_apply.h) is running
  bool fresh[2] = {false, false}; // each VESC's STATUS_1 is younger than FreshMs (0 = left)
  float rpmLeft = 0, rpmRight = 0;
};

inline Result gate(const Request &r, const Gate &g)
{
  if (g.writerBusy || g.benchActive)
    return Result::Busy;
  if (!g.fresh[r.side])
    return Result::StatusStale;
  if (r.readOnly)
    return Result::Ok; // a read changes nothing: any mode, any speed
  // A write needs both: "both wheels still" means nothing with a stale speed.
  if (!g.fresh[r.side ^ 1])
    return Result::StatusStale;
  if (!g.disarmed)
    return Result::NotDisarmed;
  if (g.safetyBrake)
    return Result::SafetyBrake;
  if (!(fabsf(g.rpmLeft) < StillRpm && fabsf(g.rpmRight) < StillRpm))
    return Result::Moving;
  return Result::Ok;
}
} // namespace vescpatch
