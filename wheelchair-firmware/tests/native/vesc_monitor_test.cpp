// Host test for the VESC CAN telemetry path (no hardware): status-frame
// handling, long-reply reassembly with real config bytes, the one-reply-at-a-
// time GET_VALUES poll, fault lines, and the DBG VESC / VVAL formats.
#include "vesc_monitor.h"
#include "vesc_real_conf.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

TestSerial Serial, Serial1;

namespace
{
// Splits a reply the way VESC's comm_can_send_buffer (comm_can.c, 6.06) sends
// it to PROBE_CAN_ID: FILL_RX_BUFFER (7 bytes, offsets < 256), then
// FILL_RX_BUFFER_LONG (6 bytes), then PROCESS_RX_BUFFER with length and CRC.
std::vector<CAN_message_t> vescSendBuffer(uint8_t fromId, const uint8_t *data, unsigned len)
{
  std::vector<CAN_message_t> frames;
  auto frame = [&](uint8_t type, std::initializer_list<uint8_t> head, const uint8_t *body, unsigned n) {
    CAN_message_t m;
    m.flags.extended = 1;
    m.id = vescprobe::PROBE_CAN_ID | ((uint32_t)type << 8);
    m.len = 0;
    for (uint8_t h : head)
      m.buf[m.len++] = h;
    for (unsigned i = 0; i < n; ++i)
      m.buf[m.len++] = body[i];
    frames.push_back(m);
  };
  unsigned end_a = 0;
  for (unsigned i = 0; i < len; i += 7)
  {
    if (i > 255)
      break;
    end_a = i + 7;
    frame(vescprobe::CAN_FILL_RX_BUFFER, {(uint8_t)i}, data + i, i + 7 <= len ? 7 : len - i);
  }
  for (unsigned i = end_a; i < len; i += 6)
    frame(vescprobe::CAN_FILL_RX_BUFFER_LONG, {(uint8_t)(i >> 8), (uint8_t)(i & 0xFF)}, data + i,
          i + 6 <= len ? 6 : len - i);
  const uint16_t crc = vescprobe::crc16(data, len);
  frame(vescprobe::CAN_PROCESS_RX_BUFFER,
        {fromId, 1, (uint8_t)(len >> 8), (uint8_t)(len & 0xFF), (uint8_t)(crc >> 8), (uint8_t)(crc & 0xFF)}, nullptr, 0);
  return frames;
}

bool feed(const std::vector<CAN_message_t> &frames, vescprobe::Reply &r)
{
  bool done = false;
  for (const auto &f : frames)
    done = vescprobe::handleFrame(f, r) || done;
  return done;
}

// A GET_VALUES reply as commands.c (6.06) builds it; see vesc_decode_test.cpp.
std::vector<uint8_t> valuesReply(uint8_t fault, float motorAmps)
{
  std::vector<uint8_t> b;
  auto i16 = [&](int16_t v) { b.push_back((uint16_t)v >> 8); b.push_back(v & 0xFF); };
  auto i32 = [&](int32_t v) { for (int s = 24; s >= 0; s -= 8) b.push_back(((uint32_t)v >> s) & 0xFF); };
  b.push_back(VESC_COMM_GET_VALUES);
  i16(254); i16(-2700);                                 // temps ×10
  i32((int32_t)(motorAmps * 100)); i32(-321); i32(12); i32((int32_t)(motorAmps * 100)); // currents ×100
  i16(-456); i32(-8123); i16(523);                      // duty ×1000, erpm, vin ×10
  i32(1234); i32(567); i32(64321); i32(25000);          // Ah, Ah charged, Wh, Wh charged ×1e4
  i32(-123456); i32(654321);                            // tachometer, abs
  b.push_back(fault);
  i32(0); b.push_back(2); i16(301); i16(302); i16(303); i32(1234); i32(-20500); b.push_back(0);
  return b;
}

vescprobe::Reply reply(uint8_t fromId, const std::vector<uint8_t> &data, bool crcOk = true)
{
  vescprobe::Reply r;
  r.done = true;
  r.fromId = fromId;
  r.len = data.size();
  r.crcOk = crcOk;
  memcpy(r.data, data.data(), data.size());
  return r;
}

size_t count(const std::string &text, const std::string &what)
{
  size_t n = 0;
  for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1))
    ++n;
  return n;
}

std::string lastLine(const std::string &text, const std::string &prefix)
{
  const size_t at = text.rfind(prefix);
  return at == std::string::npos ? "" : text.substr(at, text.find('\n', at) - at);
}
} // namespace

int main()
{
  // ---- vescHandleFrame: id filter, extended only, all five status types.
  {
    VescStatus left{}, right{};
    CAN_message_t m;
    m.flags.extended = 1;
    m.len = 8;
    const uint8_t s4[8] = {0x01, 0x60, 0xF5, 0x74, 0xFF, 0xD3, 0x00, 0x00}; // 35.2 °C, -270.0 °C, -4.5 A
    memcpy(m.buf, s4, 8);
    m.id = 26 | (VESC_STATUS_4 << 8);
    fakeMillis = 500;
    vescHandleFrame(m, 2, left);
    vescHandleFrame(m, 26, right);
    assert(left.frames == 0 && right.frames == 1 && right.typeFrames[3] == 1);
    assert(std::fabs(right.mosfetTempC - 35.2f) < 1e-4f && std::fabs(right.motorTempC + 270.0f) < 1e-4f);
    assert(std::fabs(right.inputCurrent + 4.5f) < 1e-4f);
    m.flags.extended = 0;
    vescHandleFrame(m, 26, right);
    assert(right.frames == 1);
  }

  // ---- Real config bytes from the chair survive the CAN long-buffer path.
  {
    vescprobe::Reply r;
    assert(feed(vescSendBuffer(2, REAL_MCCONF_2, sizeof REAL_MCCONF_2), r));
    assert(r.crcOk && r.fromId == 2 && r.len == sizeof REAL_MCCONF_2 && r.len == 484);
    assert(memcmp(r.data, REAL_MCCONF_2, r.len) == 0);
    assert(r.data[0] == vescprobe::COMM_GET_MCCONF && vescBe32(r.data + 1) == 788332866); // MCCONF_SIGNATURE
    vescprobe::Reply a;
    assert(feed(vescSendBuffer(26, REAL_APPCONF_26, sizeof REAL_APPCONF_26), a));
    assert(a.crcOk && a.len == 279 && a.data[0] == vescprobe::COMM_GET_APPCONF && vescBe32(a.data + 1) == 2099347128);

    // Two VESCs answering at once mix their FILL frames (they carry no sender
    // id); the CRC rejects the result. This is why the monitor asks one at a time.
    auto first = vescSendBuffer(2, REAL_MCCONF_2, sizeof REAL_MCCONF_2);
    auto second = vescSendBuffer(26, REAL_MCCONF_26, sizeof REAL_MCCONF_26);
    std::vector<CAN_message_t> mixed;
    for (size_t i = 0; i + 1 < first.size(); ++i)
    {
      mixed.push_back(first[i]);
      mixed.push_back(second[i]);
    }
    mixed.push_back(first.back());
    vescprobe::Reply bad;
    assert(feed(mixed, bad) && !bad.crcOk);
  }

  // ---- Poll schedule: alternate, 100 ms apart, one reply in flight at a time.
  {
    VescBus bus;
    vescmon::Monitor mon;
    fakeMillis = 1000;
    mon.update(bus, fakeMillis, 2, 26, true);
    assert(bus.sent.size() == 1);
    const CAN_message_t &ask = bus.sent[0];
    assert(ask.flags.extended && ask.id == (2u | (vescprobe::CAN_PROCESS_SHORT_BUFFER << 8)));
    assert(ask.len == 3 && ask.buf[0] == vescprobe::PROBE_CAN_ID && ask.buf[1] == 0 && ask.buf[2] == VESC_COMM_GET_VALUES);
    assert(mon.busy(1000));
    // No reply yet: nothing more is asked even when the poll period passes.
    for (fakeMillis = 1001; fakeMillis < 1150; fakeMillis += 7)
      mon.update(bus, fakeMillis, 2, 26, true);
    assert(bus.sent.size() == 1);
    // The reply frees the bus; the next poll goes to the other VESC.
    assert(mon.onReply(reply(2, valuesReply(0, 1.5f)), 1012));
    assert(!mon.busy(1012) && mon.side(0).replies == 1 && mon.side(0).values.fault == 0);
    fakeMillis = 1160;
    mon.update(bus, fakeMillis, 2, 26, true);
    assert(bus.sent.size() == 2 && (bus.sent[1].id & 0xFF) == 26);
    // No answer within REPLY_WAIT_MS: counted lost, and polling resumes.
    fakeMillis = 1160 + vescmon::REPLY_WAIT_MS;
    mon.update(bus, fakeMillis, 2, 26, true);
    assert(mon.side(1).bad == 1 && bus.sent.size() == 3 && (bus.sent[2].id & 0xFF) == 2);
    assert(mon.onReply(reply(2, valuesReply(0, 1.5f)), fakeMillis + 3));

    // A queued probe GET goes first, and its reply is left for main.cpp.
    mon.queueProbe(26, vescprobe::COMM_GET_MCCONF);
    fakeMillis += 5;
    mon.update(bus, fakeMillis, 2, 26, true);
    assert(bus.sent.size() == 4 && (bus.sent[3].id & 0xFF) == 26 && bus.sent[3].buf[2] == vescprobe::COMM_GET_MCCONF);
    assert(mon.busy(fakeMillis));
    assert(!mon.onReply(reply(26, std::vector<uint8_t>(REAL_MCCONF_26, REAL_MCCONF_26 + 484)), fakeMillis + 20));
    assert(!mon.busy(fakeMillis + 20));
    // A CRC failure is not consumed either (main.cpp logs it as before).
    assert(!mon.onReply(reply(26, valuesReply(0, 0), false), fakeMillis + 21));

    // While the settings applier runs (allowed = false) nothing is sent.
    const size_t sent = bus.sent.size();
    for (int i = 0; i < 50; ++i)
      mon.update(bus, fakeMillis += 20, 2, 26, false);
    mon.queueProbe(2, vescprobe::COMM_FW_VERSION);
    mon.update(bus, fakeMillis += 20, 2, 26, false);
    assert(bus.sent.size() == sent);
    mon.update(bus, fakeMillis += 20, 2, 26, true);
    assert(bus.sent.size() == sent + 1 && bus.sent.back().buf[2] == vescprobe::COMM_FW_VERSION);
  }

  // ---- Faults: logged at once, once per change, never dropped for lack of room.
  {
    vescmon::Monitor mon;
    VescBus bus;
    mon.update(bus, 0, 2, 26, true);
    Serial1.output.clear();
    assert(mon.onReply(reply(2, valuesReply(4, -48.7f)), 2000));
    mon.flushFaults();
    const std::string fault = lastLine(Serial1.output, "DBG VFAULT");
    assert(fault.find("DBG VFAULT id=2 code=4 name=ABS_OVER_CURRENT ms=2000 imot=-48.70") == 0);
    assert(fault.find(" n=1 side=L") != std::string::npos);
    // Still faulted on the next poll: no new line.
    assert(mon.onReply(reply(2, valuesReply(4, -10.0f)), 2200));
    mon.flushFaults();
    assert(count(Serial1.output, "DBG VFAULT") == 1);
    // Cleared: one NONE line. The other VESC is tracked separately.
    assert(mon.onReply(reply(26, valuesReply(0, 0)), 2300));
    assert(mon.onReply(reply(2, valuesReply(0, 0)), 2600));
    mon.flushFaults();
    assert(count(Serial1.output, "DBG VFAULT") == 2);
    assert(lastLine(Serial1.output, "DBG VFAULT").find("id=2 code=0 name=NONE") != std::string::npos);
    assert(mon.side(0).faults == 1 && mon.side(0).lastFault == 4 && mon.side(1).faults == 0);

    // No Bluetooth room: the line waits instead of being dropped.
    Serial1.capacity = 20;
    assert(mon.onReply(reply(26, valuesReply(5, 3.0f)), 3000));
    mon.flushFaults();
    assert(count(Serial1.output, "DBG VFAULT") == 2);
    Serial1.capacity = 4096;
    mon.flushFaults();
    assert(count(Serial1.output, "DBG VFAULT") == 3);
    assert(lastLine(Serial1.output, "DBG VFAULT").find("id=26 code=5 name=OVER_TEMP_FET") != std::string::npos);
  }

  // ---- Line formats: DBG VVAL and DBG VESC, worst-case lengths fit logf's buffer.
  {
    vescmon::Monitor mon;
    VescBus bus;
    Serial1.output.clear();
    mon.update(bus, 100, 2, 26, true); // first poll: the left VESC
    mon.logValues(1, 10);              // nothing received yet
    assert(lastLine(Serial1.output, "DBG VVAL") == "DBG VVAL id=26 age=-1 n=0/0/0 side=R");
    assert(mon.onReply(reply(2, valuesReply(0, -41.23f)), 100));
    mon.logValues(0, 180);
    const std::string vval = lastLine(Serial1.output, "DBG VVAL id=2 ");
    assert(vval.find("DBG VVAL id=2 age=80 fault=0 fetC=25.4 motC=-270.0 imot=-41.23 iin=-3.21 iD=0.12 iQ=-41.23 "
                     "duty=-0.456 erpm=-8123 vin=52.3 ah=0.1234/0.0567 wh=6.432/2.500 tach=-123456/654321 ") == 0);
    assert(vval.find(" mos=30.1/30.2/30.3 vD=1.23 vQ=-20.50 st=0 faults=0 last=0 n=1/1/0") != std::string::npos);

    // Extreme values must still fit (logf drops a line that doesn't).
    std::vector<uint8_t> worst(VESC_VALUES_FULL_LEN, 0x80); // most negative everywhere
    worst[0] = VESC_COMM_GET_VALUES;
    assert(mon.onReply(reply(2, worst), 200));
    const size_t before = Serial1.output.size();
    mon.logValues(0, 4000000000u);
    assert(Serial1.output.size() > before);
    const std::string longest = lastLine(Serial1.output, "DBG VVAL id=2 ");
    assert(longest.size() < 400);
    printf("DBG VVAL typical %zu bytes, worst %zu bytes\n", vval.size() + 1, longest.size() + 1);

    VescStatus s{};
    const uint8_t s1[8] = {0xFF, 0xFF, 0xE0, 0xC0, 0xFF, 0x1A, 0x00, 0x7B}; // -8000 erpm, -23.0 A, 0.123
    vescDecodeStatus(VESC_STATUS, s1, 8, s, 1000);
    fakeMillis = 1020;
    vescmon::logStatus(s, 2, 'L', 1020);
    const std::string vesc = lastLine(Serial1.output, "DBG VESC ");
    assert(vesc.find("DBG VESC id=2 age=20 frames=1 erpm=-8000 current=-23.0 duty=0.123 ") == 0);
    assert(vesc.find(" ipk=-23.0 ") != std::string::npos && vesc.find(" ages=20/-1/-1/-1/-1 side=L") != std::string::npos);
    VescStatus never{};
    vescmon::logStatus(never, 26, 'R', 1020);
    assert(lastLine(Serial1.output, "DBG VESC id=26").find("age=-1 frames=0") != std::string::npos);
    printf("DBG VESC typical %zu bytes\n", vesc.size() + 1);
  }

  // ---- Link accounting: a line that doesn't fit is dropped whole and counted.
  {
    const auto dropped = telemetry::Telemetry::link().droppedLines;
    Serial1.capacity = 10;
    telemetry::Telemetry::logf("DBG SYS this line does not fit\n");
    assert(telemetry::Telemetry::link().droppedLines == dropped + 1);
    assert(telemetry::Telemetry::takeMinFree() == 10);
    Serial1.capacity = 4096;
  }

  // ---- vescSend counts commands the CAN driver refused.
  {
    VescBus bus;
    bus.full = true;
    const uint32_t before = vescTxFailures();
    vescSetCurrent(bus, 2, 0.0f);
    assert(vescTxFailures() == before + 1);
  }

  // ---- IMU poll (enableImu): GET_IMU_DATA with the accel+gyro mask, after the
  // values poll, one reply in flight; a 28-byte reply over the long-buffer path.
  {
    VescBus bus;
    vescmon::Monitor mon;
    mon.enableImu(true);
    mon.setImuFast(true);
    fakeMillis = 5000;
    mon.update(bus, fakeMillis, 2, 26, true); // values poll first (left)
    assert(bus.sent.size() == 1 && bus.sent[0].buf[2] == VESC_COMM_GET_VALUES);
    assert(mon.onReply(reply(2, valuesReply(0, 0)), 5003));
    mon.update(bus, 5004, 2, 26, true); // then an IMU poll (left)
    assert(bus.sent.size() == 2);
    const CAN_message_t &ask = bus.sent[1];
    assert((ask.id & 0xFF) == 2 && ((ask.id >> 8) & 0xFF) == vescprobe::CAN_PROCESS_SHORT_BUFFER);
    assert(ask.len == 5 && ask.buf[0] == vescprobe::PROBE_CAN_ID && ask.buf[1] == 0 &&
           ask.buf[2] == VESC_COMM_GET_IMU_DATA && ask.buf[3] == 0x01 && ask.buf[4] == 0xF8);
    assert(mon.imu(0).asked == 1 && mon.busy(5004));
    mon.update(bus, 5020, 2, 26, true); // still waiting: nothing more
    assert(bus.sent.size() == 2 && mon.busy(5004 + vescmon::IMU_REPLY_WAIT_MS - 1));
    // An IMU reply is waited for 30 ms, not the 150 ms of a config reply.
    assert(vescmon::IMU_REPLY_WAIT_MS == 30 && !mon.busy(5004 + vescmon::IMU_REPLY_WAIT_MS));

    // The reply as commands.c builds it (float32_auto of IEEE-exact values is bit-identical).
    std::vector<uint8_t> b = {VESC_COMM_GET_IMU_DATA, 0x01, 0xF8};
    auto f32 = [&](float v) { uint32_t u; memcpy(&u, &v, 4); for (int s = 24; s >= 0; s -= 8) b.push_back((u >> s) & 0xFF); };
    for (float v : {0.25f, -0.5f, 1.0f, 2.0f, -4.0f, 8.0f})
      f32(v);
    b.push_back(2);
    assert(b.size() == 28);
    vescprobe::Reply r;
    const auto frames = vescSendBuffer(2, b.data(), b.size());
    assert(frames.size() == 5); // 4 FILL_RX_BUFFER + PROCESS_RX_BUFFER
    assert(feed(frames, r) && r.crcOk && r.len == 28);
    assert(mon.onReply(r, 5010));
    const vescmon::ImuSide &imu = mon.imu(0);
    assert(imu.have && imu.seq == 1 && imu.replies == 1 && imu.lastMs == 5010 && !imu.off);
    assert(imu.imu.acc[0] == 0.25f && imu.imu.acc[1] == -0.5f && imu.imu.acc[2] == 1.0f && imu.imu.gyro[0] == 2.0f &&
           imu.imu.gyro[2] == 8.0f);
    assert(!mon.busy(5010));

    // The other VESC is asked next; unanswered, it counts lost on the IMU side only.
    mon.update(bus, 5011, 2, 26, true);
    assert(bus.sent.size() == 3 && (bus.sent[2].id & 0xFF) == 26 && bus.sent[2].buf[2] == VESC_COMM_GET_IMU_DATA);
    const uint32_t lostAt = 5011 + vescmon::IMU_REPLY_WAIT_MS;
    mon.update(bus, lostAt, 2, 26, true);
    assert(mon.imu(1).bad == 1 && mon.side(1).bad == 0);
    // A reply whose mask lacks a field we need is counted bad, not used.
    std::vector<uint8_t> partial = {VESC_COMM_GET_IMU_DATA, 0x00, 0x03};
    for (int i = 0; i < 8; ++i)
      partial.push_back(0);
    assert(mon.onReply(reply(26, partial), lostAt + 1));
    assert(mon.imu(1).bad == 2 && !mon.imu(1).have);

    // A late IMU reply (its 30 ms ran out, a values poll is now in flight) does
    // not free the bus: the values reply is still on its way.
    {
      VescBus late;
      vescmon::Monitor m;
      m.enableImu(true);
      m.setImuFast(true);
      m.update(late, 7000, 2, 26, true); // values, left
      assert(m.onReply(reply(2, valuesReply(0, 0)), 7003));
      m.update(late, 7004, 2, 26, true); // IMU, left: no answer in time
      uint32_t t = 7005;
      for (; late.sent.back().buf[2] != VESC_COMM_GET_VALUES; ++t)
        m.update(late, t, 2, 26, true);
      assert(t > 7100 && t < 7140 && m.busy(t)); // the next values poll (right) is out
      const size_t sent = late.sent.size();
      assert(m.onReply(reply(2, b), t + 1));
      assert(m.busy(t + 1) && m.imu(0).have);
      m.update(late, t + 2, 2, 26, true);
      assert(late.sent.size() == sent);
      // Its own reply then frees the bus as usual.
      assert(m.onReply(reply(26, valuesReply(0, 0)), t + 3) && !m.busy(t + 3));
    }

    // Off by default: a plain monitor never asks for IMU data.
    VescBus quiet;
    vescmon::Monitor plain;
    for (uint32_t t = 9000; t < 10000; t += 5)
    {
      plain.update(quiet, t, 2, 26, true);
      if (plain.busy(t))
        plain.onReply(reply(quiet.sent.back().id & 0xFF, valuesReply(0, 0)), t + 2);
    }
    for (const auto &m : quiet.sent)
      assert(m.buf[2] == VESC_COMM_GET_VALUES);
  }

  // ---- IMU poll, 10 s on a simulated bus (1 ms steps, replies 3 ms after the
  // request): it never takes the fault poll's place, a VESC that does not answer
  // IMU polls is asked only every 2 s (the other keeps its rate), an IMU that is
  // switched off likewise, and a regen read-back still goes out first.
  {
    // A VESC answers with the fields its request's mask asked for (accel z = 1 g).
    const auto imuReply = [](uint8_t id, bool off, uint16_t mask = 0x01F8) {
      std::vector<uint8_t> b = {VESC_COMM_GET_IMU_DATA, (uint8_t)(mask >> 8), (uint8_t)(mask & 0xFF)};
      for (int bit = 0; bit < 16; ++bit)
      {
        if (!(mask & (1u << bit)))
          continue;
        const float v = bit == 5 && !off ? 1.0f : 0.0f;
        uint32_t u;
        memcpy(&u, &v, 4);
        for (int s = 24; s >= 0; s -= 8)
          b.push_back((u >> s) & 0xFF);
      }
      b.push_back(id);
      return b;
    };
    // GET_VALUES_SELECTIVE with every field: the mask, then GET_VALUES's fields.
    const auto selReply = []() {
      std::vector<uint8_t> v = valuesReply(0, 1.5f);
      std::vector<uint8_t> b = {VESC_COMM_GET_VALUES_SELECTIVE, 0x00, 0x3F, 0xFF, 0xFF};
      b.insert(b.end(), v.begin() + 1, v.end());
      return b;
    };
    struct Counts
    {
      int values[2] = {0, 0}, imu[2] = {0, 0}, sel[2] = {0, 0}, other = 0;
      bool imuMaskAll = true, imuMaskYaw = true;
      uint32_t maxValuesGap[2] = {0, 0}, maxImuGap[2] = {0, 0}, otherDelay = 0;
    };
    enum Right { Answers, Silent, Off };
    // right: what the right VESC's IMU does. replyMs: how long a reply takes.
    const auto simulate = [&](Right right, uint32_t from, uint32_t to, vescmon::Monitor &mon, bool urgent = false,
                              uint32_t replyMs = 3) {
      VescBus bus;
      Counts c;
      uint32_t lastValues[2] = {from, from}, lastImu[2] = {0, 0};
      size_t seen = 0;
      int64_t pendingAt = -1;
      uint32_t urgentAt = 0;
      CAN_message_t pending{};
      for (uint32_t t = from; t < to; ++t)
      {
        if (urgent && t == from + 5000)
        {
          mon.queueUrgent(26, vescprobe::COMM_GET_MCCONF);
          urgentAt = t;
        }
        if (pendingAt >= 0 && t >= static_cast<uint32_t>(pendingAt))
        {
          pendingAt = -1;
          const uint8_t id = pending.id & 0xFF, comm = pending.buf[2];
          if (comm == VESC_COMM_GET_VALUES)
            mon.onReply(reply(id, valuesReply(0, 0)), t);
          else if (comm == VESC_COMM_GET_IMU_DATA && (id == 2 || right != Silent))
            mon.onReply(reply(id, imuReply(id, id == 26 && right == Off, (uint16_t)((pending.buf[3] << 8) | pending.buf[4]))), t);
          else if (comm == VESC_COMM_GET_VALUES_SELECTIVE)
            assert(mon.onReply(reply(id, selReply()), t)); // the monitor's own: never passed on as a probe reply
          else if (comm == vescprobe::COMM_GET_MCCONF)
            mon.onReply(reply(id, {vescprobe::COMM_GET_MCCONF, 1, 2, 3}), t);
        }
        mon.update(bus, t, 2, 26, true);
        for (; seen < bus.sent.size(); ++seen)
        {
          const CAN_message_t &m = bus.sent[seen];
          const int side = (m.id & 0xFF) == 2 ? 0 : 1;
          assert(pendingAt < 0); // never two requests in flight
          pending = m;
          pendingAt = t + replyMs;
          if (m.buf[2] == VESC_COMM_GET_VALUES)
          {
            ++c.values[side];
            c.maxValuesGap[side] = std::max(c.maxValuesGap[side], t - lastValues[side]);
            lastValues[side] = t;
          }
          else if (m.buf[2] == VESC_COMM_GET_VALUES_SELECTIVE)
          {
            ++c.sel[side];
            assert(m.len == 7 && m.buf[3] == 0x00 && m.buf[4] == 0x3F && m.buf[5] == 0xFF && m.buf[6] == 0xFF);
          }
          else if (m.buf[2] == VESC_COMM_GET_IMU_DATA)
          {
            ++c.imu[side];
            c.imuMaskAll = c.imuMaskAll && m.buf[3] == 0xFF && m.buf[4] == 0xFF;
            c.imuMaskYaw = c.imuMaskYaw && m.buf[3] == 0x01 && m.buf[4] == 0xF8;
            if (lastImu[side])
              c.maxImuGap[side] = std::max(c.maxImuGap[side], t - lastImu[side]);
            lastImu[side] = t;
          }
          else
          {
            ++c.other;
            c.otherDelay = t - urgentAt;
          }
        }
      }
      return c;
    };

    // In LEAN, both answer: 50 Hz of IMU data per VESC, and the fault poll keeps
    // its 200 ms per VESC to within one IMU reply.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      mon.setImuFast(true);
      const Counts c = simulate(Answers, 20000, 30000, mon);
      assert(c.values[0] >= 49 && c.values[0] <= 51 && c.values[1] >= 49 && c.values[1] <= 51);
      assert(c.maxValuesGap[0] <= 206 && c.maxValuesGap[1] <= 206);
      const int want = static_cast<int>(10000 / vescmon::IMU_FAST_MS); // polls per VESC in the 10 s counted
      assert(c.imu[0] >= want - 5 && c.imu[0] <= want + 1 && c.imu[1] >= want - 5 && c.imu[1] <= want + 1);
      assert(c.maxImuGap[0] <= vescmon::IMU_FAST_MS + 10 && c.maxImuGap[1] <= vescmon::IMU_FAST_MS + 10);
      assert(mon.imu(0).bad == 0 && mon.imu(1).bad == 0 && mon.side(0).bad == 0 && mon.side(1).bad == 0);
      assert(mon.imu(0).replies == static_cast<uint32_t>(c.imu[0]) && mon.imu(0).seq == mon.imu(0).replies);
      printf("IMU poll in LEAN: %d + %d polls in 10 s, longest gap %lu / %lu ms; values poll gap %lu / %lu ms\n",
             c.imu[0], c.imu[1], (unsigned long)c.maxImuGap[0], (unsigned long)c.maxImuGap[1],
             (unsigned long)c.maxValuesGap[0], (unsigned long)c.maxValuesGap[1]);
    }
    // Replies as slow as the worst values reply logged (7 ms): the rate gives
    // way (2 x 50 Hz x 7 ms does not fit beside the rest), the fault poll does not.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      mon.setImuFast(true);
      const Counts c = simulate(Answers, 20000, 30000, mon, false, 7);
      assert(c.values[0] >= 49 && c.values[1] >= 49 && c.maxValuesGap[0] <= 215 && c.maxValuesGap[1] <= 215);
      const int slow = static_cast<int>(6000 / vescmon::IMU_FAST_MS);
      assert(c.imu[0] >= slow && c.imu[1] >= slow);
      assert(mon.imu(0).bad == 0 && mon.side(0).bad == 0 && mon.side(1).bad == 0);
    }
    // Outside LEAN: 5 Hz per VESC.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      const Counts c = simulate(Answers, 20000, 30000, mon);
      assert(c.imu[0] >= 49 && c.imu[0] <= 51 && c.imu[1] >= 49 && c.imu[1] <= 51);
      assert(c.values[0] >= 49 && c.values[1] >= 49);
      // Entering LEAN: the fast rate starts at once, not after the idle interval.
      mon.setImuFast(true);
      const Counts lean = simulate(Answers, 30000, 30100, mon);
      assert(lean.imu[0] >= 1 && lean.imu[1] >= 1); // 100 ms: the idle rate (200 ms) would give none
    }
    // The right VESC never answers IMU polls: 3 tries, then one every 2 s. The left keeps
    // its 50 Hz, the fault poll its 200 ms, and its GET_VALUES replies are not counted lost.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      mon.setImuFast(true);
      const Counts c = simulate(Silent, 20000, 30000, mon);
      assert(c.imu[1] >= 6 && c.imu[1] <= 9); // 3 at once, then about 5 more in 10 s
      assert(c.imu[0] >= static_cast<int>(10000 / vescmon::IMU_FAST_MS) - 10 && c.imu[0] <= static_cast<int>(10000 / vescmon::IMU_FAST_MS) + 1);
      assert(c.values[0] >= 48 && c.values[1] >= 48 && c.maxValuesGap[0] <= 240 && c.maxValuesGap[1] <= 240);
      assert(mon.imu(1).bad == static_cast<uint32_t>(c.imu[1]) && mon.imu(1).misses >= vescmon::IMU_MISS_LIMIT);
      assert(mon.side(0).bad == 0 && mon.side(1).bad == 0 && !mon.imu(1).have);
      // It starts answering: the next slow poll gets through, then it is back at 50 Hz.
      const Counts back = simulate(Answers, 30000, 40000, mon);
      assert(back.imu[1] >= static_cast<int>(10000 / vescmon::IMU_FAST_MS) * 78 / 100 && mon.imu(1).misses == 0 && mon.imu(1).have);
    }
    // The right IMU is switched off (it answers, all zeros): every 2 s.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      mon.setImuFast(true);
      const Counts c = simulate(Off, 20000, 30000, mon);
      assert(c.imu[1] >= 5 && c.imu[1] <= 6 && c.imu[0] >= static_cast<int>(10000 / vescmon::IMU_FAST_MS) - 10 && mon.imu(1).bad == 0 && mon.imu(1).off);
      assert(mon.imu(1).have && !mon.imu(0).off);
    }
    // A regen read-back queued while IMU polls run goes out within one reply time.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      mon.setImuFast(true);
      const Counts c = simulate(Answers, 20000, 30000, mon, /*urgent=*/true);
      assert(c.other == 1 && c.otherDelay <= 3 && c.values[0] >= 49 && c.imu[0] >= static_cast<int>(10000 / vescmon::IMU_FAST_MS) - 10);
    }
    // enableImu(false) stops the polling at once.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      mon.setImuFast(true);
      simulate(Answers, 20000, 21000, mon);
      mon.enableImu(false);
      const Counts c = simulate(Answers, 21000, 31000, mon);
      assert(c.imu[0] == 0 && c.imu[1] == 0 && c.values[0] >= 49);
      assert(c.imuMaskYaw && c.sel[0] == 0 && c.sel[1] == 0);
    }

    // ---- The all-data log (setLog, LogConfig). Riding in LEAN: every IMU poll
    // asks all 16 fields, 40 polls a second per VESC, but only every second reply
    // feeds `imu`/`seq` (the yaw estimates): those keep the old 20 Hz. SELECTIVE
    // polls (5 Hz per VESC) go to sel() only. The fault poll keeps its 200 ms.
    {
      vescmon::Monitor mon;
      mon.enableImu(true);
      mon.setImuFast(true);
      vescmon::LogConfig log;
      log.on = true;
      mon.setLog(log);
      const Counts c = simulate(Answers, 20000, 30000, mon);
      const int want = static_cast<int>(10000 / log.imuFastMs);
      assert(c.imuMaskAll);
      assert(c.imu[0] >= want - 5 && c.imu[0] <= want + 1 && c.imu[1] >= want - 5 && c.imu[1] <= want + 1);
      assert(c.values[0] >= 49 && c.values[0] <= 51 && c.values[1] >= 49 && c.values[1] <= 51);
      assert(c.maxValuesGap[0] <= 206 && c.maxValuesGap[1] <= 206);
      assert(c.sel[0] >= 49 && c.sel[0] <= 51 && c.sel[1] >= 49 && c.sel[1] <= 51);
      for (int i = 0; i < 2; ++i)
      {
        const vescmon::ImuSide &m = mon.imu(i);
        assert(m.bad == 0 && m.replies == static_cast<uint32_t>(c.imu[i]) && m.logSeq == m.replies);
        const uint32_t fed = static_cast<uint32_t>(10000 / vescmon::IMU_FAST_MS);
        assert(m.seq >= fed - 3 && m.seq <= fed + 1 && m.seq == (m.replies + 1) / 2);
        assert(m.logImu.mask == 0xFFFF && m.logImu.acc[2] == 1.0f && m.imu.acc[2] == 1.0f && m.logLatencyMs == 3);
        assert(mon.sel(i).replies == static_cast<uint32_t>(c.sel[i]) && mon.sel(i).bad == 0 &&
               mon.sel(i).raw[0] == VESC_COMM_GET_VALUES_SELECTIVE && mon.sel(i).latencyMs == 3);
        // SELECTIVE never reaches the fault poll's values.
        assert(mon.side(i).replies == static_cast<uint32_t>(c.values[i]) && mon.side(i).bad == 0);
        assert(mon.side(i).raw[0] == VESC_COMM_GET_VALUES && mon.side(i).rawLen == VESC_VALUES_FULL_LEN);
      }
      printf("all-data log in LEAN: IMU %d + %d polls in 10 s (%lu + %lu fed the yaw estimates), SELECTIVE %d + %d, "
             "values %d + %d\n",
             c.imu[0], c.imu[1], (unsigned long)mon.imu(0).seq, (unsigned long)mon.imu(1).seq, c.sel[0], c.sel[1],
             c.values[0], c.values[1]);

      // DISARM, rolling: 20 Hz per VESC polled, the old 5 Hz fed.
      mon.setImuFast(false);
      const uint32_t seq0 = mon.imu(0).seq, rep0 = mon.imu(0).replies;
      const Counts d = simulate(Answers, 30000, 40000, mon);
      assert(d.imu[0] >= 195 && d.imu[0] <= 201 && d.sel[0] >= 49);
      assert(mon.imu(0).seq - seq0 >= 49 && mon.imu(0).seq - seq0 <= 51 && mon.imu(0).replies - rep0 == (uint32_t)d.imu[0]);

      // Parked (quiet): the old idle rate, every reply fed, no SELECTIVE.
      log.quiet = true;
      mon.setLog(log);
      const uint32_t seq1 = mon.imu(1).seq;
      const Counts q = simulate(Answers, 40000, 50000, mon);
      assert(q.imu[1] >= 49 && q.imu[1] <= 51 && q.sel[0] == 0 && q.sel[1] == 0 && q.imuMaskAll);
      assert(mon.imu(1).seq - seq1 == static_cast<uint32_t>(q.imu[1]));
    }
  }

  printf("vesc monitor: status frames, real config reassembly, poll schedule, IMU poll, faults, line formats\n");
  return 0;
}
