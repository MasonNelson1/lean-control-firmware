// Host test for VESC settings over Bluetooth (no hardware): the request parser,
// allowlist and bounds, the float32_auto/float16 encodings against the VESC's
// buffer.c, compare-and-swap, the chair-state gate, and the Patcher job
// (vesc_apply.h) end to end against real config bytes and the CAN stub.
#include "vesc_apply.h"
#include "vesc_real_conf.h"
#include "config/Protocol.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

TestSerial Serial, Serial1;

using namespace vescpatch;

namespace
{
uint32_t bits(float f)
{
  uint32_t u;
  memcpy(&u, &f, 4);
  return u;
}

std::vector<uint8_t> patchBody(uint8_t side, uint8_t kind, const std::vector<Entry> &entries)
{
  std::vector<uint8_t> b{side, kind, (uint8_t)entries.size()};
  for (const Entry &e : entries)
  {
    b.push_back(e.off & 0xFF);
    b.push_back(e.off >> 8);
    b.push_back(e.len);
    b.insert(b.end(), e.expect, e.expect + e.len);
    b.insert(b.end(), e.value, e.value + e.len);
  }
  return b;
}

// An entry for an allowlisted float32_auto field: expect = the live bytes in conf.
Entry f32Entry(const uint8_t *conf, uint16_t off, float value)
{
  Entry e;
  e.off = off;
  e.len = 4;
  memcpy(e.expect, conf + off, 4);
  putFloat32Auto(value, e.value);
  return e;
}

Entry u8Entry(const uint8_t *conf, uint16_t off, uint8_t value)
{
  Entry e;
  e.off = off;
  e.len = 1;
  e.expect[0] = conf[off];
  e.value[0] = value;
  return e;
}

Request request(uint8_t side, bool motor, const std::vector<Entry> &entries, bool readOnly = false)
{
  Request r;
  r.side = side;
  r.motor = motor;
  r.readOnly = readOnly;
  r.n = entries.size();
  for (size_t i = 0; i < entries.size(); ++i)
    r.e[i] = entries[i];
  return r;
}

Gate stillDisarmed()
{
  Gate g;
  g.disarmed = true;
  g.fresh[0] = g.fresh[1] = true;
  return g;
}

// The reverse of LongSender: rebuild the buffer from the frames written to the bus.
std::vector<uint8_t> reassemble(const std::vector<CAN_message_t> &frames, uint8_t target)
{
  std::vector<uint8_t> out;
  for (const auto &m : frames)
  {
    if ((m.id & 0xFF) != target)
      continue;
    const uint8_t type = (m.id >> 8) & 0xFF;
    size_t off = 0, head = 0;
    if (type == vescprobe::CAN_FILL_RX_BUFFER)
      off = m.buf[0], head = 1;
    else if (type == vescprobe::CAN_FILL_RX_BUFFER_LONG)
      off = (m.buf[0] << 8) | m.buf[1], head = 2;
    else
      continue;
    if (out.size() < off + m.len - head)
      out.resize(off + m.len - head);
    memcpy(out.data() + off, m.buf + head, m.len - head);
  }
  return out;
}

vescprobe::Reply reply(uint8_t fromId, const uint8_t *data, size_t len)
{
  vescprobe::Reply r;
  r.done = true;
  r.fromId = fromId;
  r.len = len;
  r.crcOk = true;
  memcpy(r.data, data, len);
  return r;
}

// Runs the job until it waits for a reply (or finishes), 2 ms per loop.
// 150 loops = 300 ms: room for a whole SET (≈ 81 frames, 2 ms apart), less than a GET timeout.
void run(vescapply::Patcher &p, VescBus &bus, bool writeOk = true, int loops = 150)
{
  for (int i = 0; i < loops && p.active(); ++i)
  {
    fakeMillis += 2;
    p.update(bus, writeOk, true);
  }
}

size_t count(const std::string &text, const std::string &what)
{
  size_t n = 0;
  for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1))
    ++n;
  return n;
}
} // namespace

int main()
{
  const uint8_t *mcL = REAL_MCCONF_2 + 1, *appL = REAL_APPCONF_2 + 1; // config bytes, no command byte
  assert(sizeof(REAL_MCCONF_2) == McConfBytes + 1 && sizeof(REAL_APPCONF_2) == AppConfBytes + 1);

  // ---- float32_auto: buffer.c's encoding is the IEEE single bits for normal numbers,
  // and decodes the real config's bytes to the values vesc_conf.py shows.
  {
    for (float v : {0.004f, -20.0f, 32.68f, 300.0f, 25000.0f, 1e-4f, 0.5f, 1.0f, -3.0f, 49.03f, 123456.78f})
    {
      uint8_t b[4];
      putFloat32Auto(v, b);
      assert(be32(b) == bits(v));
      assert(getFloat32Auto(b) == v);
    }
    uint8_t z[4];
    putFloat32Auto(0.0f, z);
    assert(be32(z) == 0 && getFloat32Auto(z) == 0.0f);
    putFloat32Auto(1e-39f, z); // subnormal: buffer.c writes zero
    assert(be32(z) == 0);
    // l_abs_current_max of the left VESC (offset 28) and s_pid_kp (325).
    assert(std::fabs(getFloat32Auto(mcL + AbsCurrentMaxOff) - 49.03f) < 1e-4f);
    assert(getFloat32Auto(mcL + 325) == 0.004f);
    // float16: s_pid_kd_filter (offset 337, scale 10000) = 0.2.
    size_t n = 0;
    const Field *kdf = nullptr;
    for (const Field *f = allowlist(n), *end = f + n; f != end; ++f)
      if (!strcmp(f->name, "s_pid_kd_filter"))
        kdf = f;
    assert(kdf && kdf->type == Type::F16 && kdf->off == 337 && std::fabs(decode(*kdf, mcL + 337) - 0.2f) < 1e-6f);
    // appconf: timeout_msec uint32 (offset 5) and can_status_rate_1 uint16 (13).
    assert(decode(*findField(false, 13, 2), appL + 13) > 0);
  }

  // ---- allowlist: every entry is inside its config, no overlaps, and the motor
  // parameters (R, L, flux linkage, hall table, sensor mode) are not on it.
  {
    size_t n = 0;
    const Field *f = allowlist(n);
    assert(n == 18);
    for (size_t i = 0; i < n; ++i)
    {
      assert(f[i].off + typeBytes(f[i].type) <= confBytes(f[i].motor));
      assert(f[i].lo <= f[i].hi);
      for (size_t j = 0; j < i; ++j)
        assert(f[i].motor != f[j].motor || f[i].off + typeBytes(f[i].type) <= f[j].off ||
               f[j].off + typeBytes(f[j].type) <= f[i].off);
    }
    // Motor parameters (offsets from tools/vesc_conf.py's layout of confgenerator_6_06.c):
    // motor_type 6, sensor_mode 7; hall_table 111-118 through foc_current_kp/ki,
    // encoder, foc_sensor_mode 148, PLL, foc_motor_l 157, ld_lq 161, foc_motor_r 165,
    // flux linkage 169, observer gains, ... foc_hall_table 219-226; boot-measured
    // offsets 278-302; m_invert_direction 416; si_motor_poles 447. None is writable.
    const uint16_t denied[][2] = {{0, 8}, {111, 227}, {278, 303}, {416, 417}, {447, 448}};
    for (const auto &d : denied)
      for (uint16_t off = d[0]; off < d[1]; ++off)
        for (uint8_t len = 1; len <= 4; ++len)
          assert(!findField(true, off, len));
    for (size_t i = 0; i < n; ++i)
      for (const auto &d : denied)
        assert(!f[i].motor || f[i].off + typeBytes(f[i].type) <= d[0] || f[i].off >= d[1]);
    assert(!findField(true, AbsCurrentMaxOff, 4)); // l_abs_current_max: read for the rules, never written
    assert(!findField(false, 4, 1));               // controller_id
    assert(!findField(true, 325, 2)); // right offset, wrong width
  }

  // ---- parse: format, limits, overlap, trailing bytes.
  {
    Request r;
    const auto good = patchBody(0, 0, {f32Entry(mcL, 325, 0.005f), f32Entry(mcL, 329, 0.003f)});
    assert(parse(good.data(), good.size(), false, r) && r.n == 2 && r.motor && r.side == 0);
    assert(r.e[1].off == 329 && r.e[1].len == 4 && be32(r.e[1].value) == bits(0.003f));
    assert(!parse(good.data(), good.size() - 1, false, r)); // short
    auto extra = good;
    extra.push_back(0);
    assert(!parse(extra.data(), extra.size(), false, r)); // trailing byte
    const auto overlap = patchBody(0, 0, {f32Entry(mcL, 325, 0.005f), f32Entry(mcL, 327, 0.003f)});
    assert(!parse(overlap.data(), overlap.size(), false, r));
    std::vector<Entry> eight;
    for (int i = 0; i < 8; ++i)
      eight.push_back(f32Entry(mcL, 8 + 4 * i, 1.0f));
    const auto full = patchBody(1, 0, eight);
    assert(full.size() == 91 && full.size() + 6 <= config::MaxRequestSize);
    assert(parse(full.data(), full.size(), false, r) && r.n == 8 && r.side == 1);
    eight.push_back(f32Entry(mcL, 100, 1.0f));
    const auto nine = patchBody(0, 0, eight);
    assert(!parse(nine.data(), nine.size(), false, r));
    const auto past = patchBody(0, 1, {f32Entry(appL, AppConfBytes - 2, 1.0f)});
    assert(!parse(past.data(), past.size(), false, r)); // runs past the app config
    const uint8_t badSide[] = {2, 0, 1, 0, 0, 1, 0, 0};
    assert(!parse(badSide, sizeof(badSide), false, r));
    const uint8_t zeroLen[] = {0, 0, 1, 8, 0, 0};
    assert(!parse(zeroLen, sizeof(zeroLen), true, r));
    const uint8_t read[] = {0, 1, 2, 13, 0, 2, 17, 0, 1}; // app: rate_1 (u16), msgs_r1 (u8)
    assert(parse(read, sizeof(read), true, r) && r.readOnly && !r.motor && r.n == 2 && r.e[1].off == 17);
  }

  // ---- allowlist and bounds, including the cross-field current rules.
  {
    uint8_t target[McConfBytes];
    auto check = [&](const Request &r) {
      if (checkRequest(r) != Result::Ok)
        return checkRequest(r);
      if (checkValues(r) != Result::Ok)
        return checkValues(r);
      if (applyCas(r, mcL, McConfBytes, target, nullptr) != Result::Ok)
        return Result::Stale;
      return checkTarget(r, target);
    };
    assert(check(request(0, true, {f32Entry(mcL, 325, 0.006f)})) == Result::Ok);
    assert(check(request(0, true, {f32Entry(mcL, 325, 0.2f)})) == Result::OutOfBounds);   // kp
    assert(check(request(0, true, {f32Entry(mcL, 325, -0.001f)})) == Result::OutOfBounds);
    assert(check(request(0, true, {f32Entry(mcL, 344, 0.0f)})) == Result::OutOfBounds);   // ramp 0 = no ramp
    assert(check(request(0, true, {f32Entry(mcL, 339, 50.0f)})) == Result::OutOfBounds);  // min erpm
    assert(check(request(0, true, {u8Entry(mcL, 343, 2)})) == Result::OutOfBounds);       // allow braking
    // Left l_abs_current_max = 49.03 A: |l_current_min| <= 24.5 A, l_current_max <= 32.69 A.
    assert(check(request(0, true, {f32Entry(mcL, CurrentMinOff, -24.0f)})) == Result::Ok);
    assert(check(request(0, true, {f32Entry(mcL, CurrentMinOff, -25.0f)})) == Result::OutOfBounds);
    assert(check(request(0, true, {f32Entry(mcL, CurrentMaxOff, 32.68f)})) == Result::Ok);
    assert(check(request(0, true, {f32Entry(mcL, CurrentMaxOff, 33.0f)})) == Result::OutOfBounds);
    // l_in_current_min: pinned to the 8.5 A baseline. Nothing else can be stored.
    assert(InCurrentMinOff == 20 && common::REGEN_LIMIT_BASELINE_A == 8.5f);
    assert(check(request(0, true, {f32Entry(mcL, InCurrentMinOff, -8.5f)})) == Result::Ok);
    for (float other : {-10.0f, -8.6f, -8.4f, -3.0f, -1.0f, 0.0f, 8.5f})
      assert(check(request(0, true, {f32Entry(mcL, InCurrentMinOff, other)})) == Result::OutOfBounds);
    // Not on the allowlist: l_abs_current_max itself, a hall-table byte.
    assert(check(request(0, true, {f32Entry(mcL, AbsCurrentMaxOff, 60.0f)})) == Result::NotAllowed);
    assert(check(request(0, true, {u8Entry(mcL, 115, 3)})) == Result::NotAllowed);
    // appconf: msgs_r1 must keep STATUS_1 (bit 0); 31 = STATUS_1..5.
    uint8_t appTarget[AppConfBytes];
    const Request r31 = request(0, false, {u8Entry(appL, StatusMsgsR1Off, 31)});
    assert(checkRequest(r31) == Result::Ok && applyCas(r31, appL, AppConfBytes, appTarget, nullptr) == Result::Ok);
    assert(checkTarget(r31, appTarget) == Result::Ok);
    const Request r30 = request(0, false, {u8Entry(appL, StatusMsgsR1Off, 30)});
    assert(applyCas(r30, appL, AppConfBytes, appTarget, nullptr) == Result::Ok);
    assert(checkTarget(r30, appTarget) == Result::OutOfBounds);
    // A motor-config offset in an app request is not allowed.
    assert(checkRequest(request(0, false, {f32Entry(appL, 8, 1.0f)})) == Result::NotAllowed);
    // Reads may name any bytes.
    Entry any;
    any.off = 3;
    any.len = 1;
    assert(checkRequest(request(0, true, {any}, true)) == Result::Ok);
  }

  // ---- compare-and-swap.
  {
    uint8_t target[McConfBytes];
    uint8_t bad = 99;
    Entry stale = f32Entry(mcL, 325, 0.006f);
    stale.expect[3] ^= 1;
    const Request r = request(0, true, {f32Entry(mcL, 329, 0.005f), stale});
    assert(applyCas(r, mcL, McConfBytes, target, &bad) == Result::Stale && bad == 1);
    const Request ok = request(0, true, {f32Entry(mcL, 329, 0.005f), f32Entry(mcL, 325, 0.006f)});
    assert(applyCas(ok, mcL, McConfBytes, target, &bad) == Result::Ok);
    assert(getFloat32Auto(target + 329) == 0.005f && getFloat32Auto(target + 325) == 0.006f);
    assert(memcmp(target, mcL, 325) == 0 && memcmp(target + 333, mcL + 333, McConfBytes - 333) == 0);
    assert(applyCas(ok, mcL, McConfBytes - 1, target, &bad) == Result::BadLength);
    assert(!noChange(ok) && noChange(request(0, true, {f32Entry(mcL, 325, getFloat32Auto(mcL + 325))})));
  }

  // ---- pinRegen: whatever regen limit the VESC holds live (the real configs
  // hold -3 A; the Teensy may have set anything from -3 to -10), a motor config
  // is stored with the baseline in it. Nothing else in the config moves.
  {
    assert(getFloat32Auto(mcL + InCurrentMinOff) == -3.0f);
    for (float live : {-3.0f, -5.5f, -8.5f, -10.0f})
    {
      uint8_t conf[McConfBytes], target[McConfBytes];
      memcpy(conf, mcL, McConfBytes);
      putFloat32Auto(live, conf + InCurrentMinOff);
      const Request kp = request(0, true, {f32Entry(conf, 325, 0.006f)});
      assert(applyCas(kp, conf, McConfBytes, target, nullptr) == Result::Ok);
      assert(!pinRegen(kp, target)); // the request does not name it
      assert(getFloat32Auto(target + InCurrentMinOff) == -8.5f && getFloat32Auto(target + 325) == 0.006f);
      assert(memcmp(target, conf, InCurrentMinOff) == 0);
      assert(memcmp(target + InCurrentMinOff + 4, conf + InCurrentMinOff + 4, 325 - InCurrentMinOff - 4) == 0);
      assert(memcmp(target + 329, conf + 329, McConfBytes - 329) == 0);
      // Naming it (vesc_set.py set l_in_current_min=-8.5) is the deliberate store.
      const Request store = request(0, true, {f32Entry(conf, InCurrentMinOff, -8.5f)});
      assert(applyCas(store, conf, McConfBytes, target, nullptr) == Result::Ok && pinRegen(store, target));
      assert(getFloat32Auto(target + InCurrentMinOff) == -8.5f);
    }
    // An app config has no such field: untouched.
    uint8_t app[AppConfBytes];
    memcpy(app, appL, AppConfBytes);
    assert(!pinRegen(request(0, false, {u8Entry(appL, StatusMsgsR1Off, 31)}), app) && memcmp(app, appL, AppConfBytes) == 0);
  }

  // ---- gate.
  {
    const Request w = request(1, true, {f32Entry(mcL, 325, 0.006f)});
    const Request rd = request(1, true, {f32Entry(mcL, 325, 0.006f)}, true);
    Gate g = stillDisarmed();
    assert(gate(w, g) == Result::Ok);
    g.disarmed = false;
    assert(gate(w, g) == Result::NotDisarmed && gate(rd, g) == Result::Ok); // reads in any mode
    g = stillDisarmed();
    g.rpmLeft = 3.0f;
    assert(gate(w, g) == Result::Moving && gate(rd, g) == Result::Ok);
    g = stillDisarmed();
    g.rpmRight = -2.9f;
    assert(gate(w, g) == Result::Ok);
    g.safetyBrake = true;
    assert(gate(w, g) == Result::SafetyBrake);
    g = stillDisarmed();
    g.fresh[1] = false;
    assert(gate(w, g) == Result::StatusStale && gate(rd, g) == Result::StatusStale);
    g = stillDisarmed();
    g.fresh[0] = false; // the other wheel's speed is unknown: no write, but a read is fine
    assert(gate(w, g) == Result::StatusStale && gate(rd, g) == Result::Ok);
    g = stillDisarmed();
    g.writerBusy = true;
    assert(gate(w, g) == Result::Busy);
    g = stillDisarmed();
    g.benchActive = true;
    assert(gate(rd, g) == Result::Busy);
  }

  // ---- Patcher: a write end to end (GET, CAS, SET frames, ack, re-GET, verify).
  {
    VescBus bus;
    vescapply::Patcher p;
    fakeMillis = 1000;
    const Request r = request(1, true, {f32Entry(REAL_MCCONF_26 + 1, 325, 0.006f)});
    assert(p.start(r, stillDisarmed(), 2, 26) == Result::Running && p.token() == 1 && p.active());
    run(p, bus);
    assert(bus.sent.size() == 1 && bus.sent[0].id == (26u | (vescprobe::CAN_PROCESS_SHORT_BUFFER << 8)) &&
           bus.sent[0].buf[2] == vescprobe::COMM_GET_MCCONF);
    assert(!p.onReply(reply(2, REAL_MCCONF_2, sizeof(REAL_MCCONF_2)))); // the other VESC: not ours
    assert(p.onReply(reply(26, REAL_MCCONF_26, sizeof(REAL_MCCONF_26))));
    bus.sent.clear();
    run(p, bus);
    const std::vector<uint8_t> sent = reassemble(bus.sent, 26);
    assert(sent.size() == McConfBytes + 1 && sent[0] == vescapply::COMM_SET_MCCONF);
    assert(getFloat32Auto(&sent[1] + 325) == 0.006f);
    // The VESC held -3 A of regen live; what is stored is the baseline.
    assert(getFloat32Auto(REAL_MCCONF_26 + 1 + InCurrentMinOff) == -3.0f);
    assert(getFloat32Auto(&sent[1] + InCurrentMinOff) == -8.5f);
    assert(memcmp(&sent[1], REAL_MCCONF_26 + 1, InCurrentMinOff) == 0); // everything else as read
    assert(memcmp(&sent[1] + InCurrentMinOff + 4, REAL_MCCONF_26 + 1 + InCurrentMinOff + 4, 325 - InCurrentMinOff - 4) == 0);
    assert(memcmp(&sent[1] + 329, REAL_MCCONF_26 + 1 + 329, McConfBytes - 329) == 0);
    assert(p.takeMotorSetSide() == -1); // not while the job runs
    const CAN_message_t &proc = bus.sent.back();
    assert(((proc.id >> 8) & 0xFF) == vescprobe::CAN_PROCESS_RX_BUFFER &&
           ((proc.buf[4] << 8) | proc.buf[5]) == vescprobe::crc16(sent.data(), sent.size()));
    const uint8_t ack[] = {vescapply::COMM_SET_MCCONF};
    assert(p.onReply(reply(26, ack, 1)));
    bus.sent.clear();
    run(p, bus);
    assert(bus.sent.size() == 1 && bus.sent[0].buf[2] == vescprobe::COMM_GET_MCCONF);
    std::vector<uint8_t> back(REAL_MCCONF_26, REAL_MCCONF_26 + sizeof(REAL_MCCONF_26));
    memcpy(back.data() + 1, &sent[1], McConfBytes);
    back[1 + 280] ^= 0x55; // a boot-measured current offset changed: ignored, as in the boot apply
    assert(p.onReply(reply(26, back.data(), back.size())));
    assert(!p.active() && p.result() == Result::Ok && p.takeWritten() && !p.takeWritten());
    // main.cpp has the regen controller read the right VESC again: once.
    assert(p.takeMotorSetSide() == 1 && p.takeMotorSetSide() == -1);
    uint8_t st[64];
    config::Writer w(st, sizeof(st));
    p.status(w);
    assert(w.size() == 5 + 3 + 4 && st[0] == 1 && st[1] == (uint8_t)Result::Ok && st[2] == 1 && st[3] == 0 && st[4] == 1);
    assert(be32(st + 8) == bits(0.006f)); // observed = the read-back
    Serial1.output.clear();
    p.flushLog();
    const std::string log = Serial1.output;
    assert(log.find("DBG VWRITE 1000 tok=1 R mc start id=26 n=1 325:3b83126f>3bc49ba6") != std::string::npos);
    assert(count(log, "tok=1 cas-ok") == 1 && count(log, "tok=1 send bytes=484") == 1 && count(log, "tok=1 acked") == 1);
    assert(count(log, "tok=1 regen-baseline live=-3.0 stored=-8.5\n") == 1);
    assert(count(log, "tok=1 done result=ok why=written and verified\n") == 1);
  }

  // ---- Patcher: stale expected bytes write nothing and report what the VESC holds.
  {
    VescBus bus;
    vescapply::Patcher p;
    Entry e = f32Entry(mcL, 325, 0.006f);
    putFloat32Auto(0.003f, e.expect); // the laptop thinks kp is 0.003
    assert(p.start(request(0, true, {e}), stillDisarmed(), 2, 26) == Result::Running);
    run(p, bus);
    assert(p.onReply(reply(2, REAL_MCCONF_2, sizeof(REAL_MCCONF_2))));
    run(p, bus);
    assert(!p.active() && p.result() == Result::Stale && bus.sent.size() == 1 && !p.takeWritten());
    uint8_t st[64];
    config::Writer w(st, sizeof(st));
    p.status(w);
    assert(be32(st + 8) == bits(0.004f));
    Serial1.output.clear();
    p.flushLog();
    assert(Serial1.output.find("stale at=325") != std::string::npos);
  }

  // ---- Patcher: armed before the SET goes out -> aborted, nothing sent.
  {
    VescBus bus;
    vescapply::Patcher p;
    assert(p.start(request(0, true, {f32Entry(mcL, 325, 0.006f)}), stillDisarmed(), 2, 26) == Result::Running);
    run(p, bus);
    assert(p.onReply(reply(2, REAL_MCCONF_2, sizeof(REAL_MCCONF_2))));
    run(p, bus, /*writeOk=*/false);
    assert(p.result() == Result::Aborted && bus.sent.size() == 1);
  }

  // ---- Patcher: SET never acknowledged and the read-back is the old config -> NoReply.
  {
    VescBus bus;
    vescapply::Patcher p;
    assert(p.start(request(0, true, {f32Entry(mcL, 325, 0.006f)}), stillDisarmed(), 2, 26) == Result::Running);
    run(p, bus);
    assert(p.onReply(reply(2, REAL_MCCONF_2, sizeof(REAL_MCCONF_2))));
    run(p, bus, true, 2000); // sends, then waits out SET_TIMEOUT_MS and re-reads
    assert(p.active() && bus.sent.back().buf[2] == vescprobe::COMM_GET_MCCONF);
    assert(p.onReply(reply(2, REAL_MCCONF_2, sizeof(REAL_MCCONF_2))));
    assert(p.result() == Result::NoReply && !p.takeWritten());
  }

  // ---- Patcher: refusals and an already-applied value; a read.
  {
    VescBus bus;
    vescapply::Patcher p;
    Gate g = stillDisarmed();
    g.rpmRight = 10.0f;
    assert(p.start(request(0, true, {f32Entry(mcL, 325, 0.006f)}), g, 2, 26) == Result::Moving && !p.active());
    assert(p.start(request(0, true, {f32Entry(mcL, 325, 0.5f)}), stillDisarmed(), 2, 26) == Result::OutOfBounds);
    assert(p.start(request(0, true, {u8Entry(mcL, 115, 1)}), stillDisarmed(), 2, 26) == Result::NotAllowed);
    assert(p.token() == 0);
    uint8_t st[16];
    config::Writer w(st, sizeof(st));
    p.status(w);
    assert(st[0] == 0 && st[1] == (uint8_t)Result::Idle);
    // Same value as live on a VESC that holds the baseline regen limit: verified without a SET.
    std::vector<uint8_t> at85(REAL_MCCONF_2, REAL_MCCONF_2 + sizeof(REAL_MCCONF_2));
    putFloat32Auto(-8.5f, at85.data() + 1 + InCurrentMinOff);
    assert(p.start(request(0, true, {f32Entry(mcL, 325, 0.004f)}), stillDisarmed(), 2, 26) == Result::Running);
    assert(p.start(request(0, true, {f32Entry(mcL, 325, 0.004f)}), stillDisarmed(), 2, 26) == Result::Busy);
    run(p, bus);
    assert(p.onReply(reply(2, at85.data(), at85.size())));
    assert(p.result() == Result::Ok && bus.sent.size() == 1 && !p.takeWritten() && p.takeMotorSetSide() == -1);
    Serial1.output.clear();
    p.flushLog();
    assert(Serial1.output.find("already holds these values; nothing written") != std::string::npos);
    bus.sent.clear();
    // A read: app config, any mode.
    Gate armed = stillDisarmed();
    armed.disarmed = false;
    Entry rate;
    rate.off = 13;
    rate.len = 2;
    assert(p.start(request(0, false, {rate}, true), armed, 2, 26) == Result::Running);
    run(p, bus);
    assert(bus.sent.back().buf[2] == vescprobe::COMM_GET_APPCONF);
    assert(p.onReply(reply(2, REAL_APPCONF_2, sizeof(REAL_APPCONF_2))));
    config::Writer w2(st, sizeof(st));
    p.status(w2);
    assert(p.result() == Result::Ok && st[3] == 1 && w2.size() == 5 + 3 + 2 && st[8] == appL[13] && st[9] == appL[14]);
    // No answer at all: three GETs, then NoReply.
    assert(p.start(request(1, false, {rate}, true), stillDisarmed(), 2, 26) == Result::Running);
    bus.sent.clear();
    run(p, bus, true, 2000);
    assert(p.result() == Result::NoReply && bus.sent.size() == 3);
  }

  // ---- Patcher: "vesc_set.py set l_in_current_min=-8.5" is always written, even
  // when the VESC already holds -8.5 A live: live is RAM (the Teensy may have
  // set it with a non-storing frame) and says nothing about what flash holds.
  for (float live : {-8.5f, -3.0f})
  {
    VescBus bus;
    vescapply::Patcher p;
    std::vector<uint8_t> conf(REAL_MCCONF_2, REAL_MCCONF_2 + sizeof(REAL_MCCONF_2));
    putFloat32Auto(live, conf.data() + 1 + InCurrentMinOff);
    const Request store = request(0, true, {f32Entry(conf.data() + 1, InCurrentMinOff, -8.5f)});
    assert(p.start(store, stillDisarmed(), 2, 26) == Result::Running);
    run(p, bus);
    assert(p.onReply(reply(2, conf.data(), conf.size())));
    bus.sent.clear();
    run(p, bus);
    const std::vector<uint8_t> sent = reassemble(bus.sent, 2);
    assert(sent.size() == McConfBytes + 1 && sent[0] == vescapply::COMM_SET_MCCONF);
    assert(getFloat32Auto(&sent[1] + InCurrentMinOff) == -8.5f);
    assert(memcmp(&sent[1], conf.data() + 1, InCurrentMinOff) == 0);
    assert(memcmp(&sent[1] + InCurrentMinOff + 4, conf.data() + 1 + InCurrentMinOff + 4, McConfBytes - InCurrentMinOff - 4) == 0);
    const uint8_t ack[] = {vescapply::COMM_SET_MCCONF};
    assert(p.onReply(reply(2, ack, 1)));
    run(p, bus);
    std::vector<uint8_t> back = conf;
    memcpy(back.data() + 1, &sent[1], McConfBytes);
    assert(p.onReply(reply(2, back.data(), back.size())));
    assert(p.result() == Result::Ok && p.takeWritten() && p.takeMotorSetSide() == 0);
  }

  // ---- Patcher: an app-config write stores no motor config: nothing for the regen controller to re-read.
  {
    VescBus bus;
    vescapply::Patcher p;
    assert(p.start(request(0, false, {u8Entry(appL, StatusMsgsR1Off, 31)}), stillDisarmed(), 2, 26) == Result::Running);
    run(p, bus);
    assert(p.onReply(reply(2, REAL_APPCONF_2, sizeof(REAL_APPCONF_2))));
    bus.sent.clear();
    run(p, bus);
    const std::vector<uint8_t> sent = reassemble(bus.sent, 2);
    assert(sent.size() == AppConfBytes + 1 && sent[0] == vescapply::COMM_SET_APPCONF);
    assert(sent[1 + StatusMsgsR1Off] == 31 && memcmp(&sent[1], appL, StatusMsgsR1Off) == 0);
    const uint8_t ack[] = {vescapply::COMM_SET_APPCONF};
    assert(p.onReply(reply(2, ack, 1)));
    run(p, bus);
    std::vector<uint8_t> back(REAL_APPCONF_2, REAL_APPCONF_2 + sizeof(REAL_APPCONF_2));
    back[1 + StatusMsgsR1Off] = 31;
    assert(p.onReply(reply(2, back.data(), back.size())));
    assert(p.result() == Result::Ok && p.takeMotorSetSide() == -1);
    Serial1.output.clear();
    p.flushLog();
    assert(Serial1.output.find("regen-baseline") == std::string::npos);
  }

  printf("vesc_patch: all checks passed\n");
  return 0;
}
