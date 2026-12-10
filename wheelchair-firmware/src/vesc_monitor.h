#pragma once
#include "vesc_probe.h"
#include "telemetry/Telemetry.h"
#include <stdio.h>
#include <string.h>

// ============================================================
// Read-only VESC health monitor (telemetry only; never commands a motor).
//
// Polls COMM_GET_VALUES over CAN (short-buffer GET, reply to PROBE_CAN_ID),
// alternating left and right, and reports:
//   DBG VVAL   once a second per VESC: the full values, including the fault code
//   DBG VFAULT at once, whenever a VESC's fault code changes (to a fault or back to NONE)
//   DBG VESC   once a second per VESC: the CAN status frames 1-5 (vesc_decode.h)
//
// With enableImu(true) it also polls COMM_GET_IMU_DATA (accel and gyro) from each
// VESC, after everything else, for the wheel-slip log (gyro_yaw.h, DBG SLIP).
//
// It also owns the one-at-a-time rule for every GET over CAN. A long reply
// arrives as FILL_RX_BUFFER frames that carry no sender id, so two VESCs
// answering at once would mix their bytes (the CRC then rejects both). The
// probe in main.cpp queues its GET here instead of sending it directly, and
// nothing is asked while vescApplier (vesc_apply.h) is active.
// ============================================================

namespace vescmon
{
// A VESC holds a fault code for m_fault_stop_time_ms (500 ms on both of ours)
// and then clears it. Ten polls a second, alternating, asks each VESC every
// 200 ms, so a fault is seen at least twice even if one poll is skipped for a
// probe or a lost reply. 5 Hz (400 ms per VESC) could miss it after one skip.
constexpr uint32_t POLL_PERIOD_MS = 100;
// Wait this long for a reply before asking again (a 484-byte config reply
// takes ≈ 20 ms on the bus; a values reply ≈ 3 ms).
constexpr uint32_t REPLY_WAIT_MS = 150;

// ---- IMU poll (2026-12-05, log only: the wheel-slip line DBG SLIP) ----------
// How often each VESC is asked for its accel and gyro while the chair is in
// LEAN: every 20 ms, 50 Hz per VESC, the same rate as the STATUS_1 wheel speeds
// the gyro is compared with. What sets the limit:
//  - One GET at a time (see above). A 28-byte IMU reply is 5 frames, about
//    1.3 ms on the bus plus the VESC's turn-round; the 74-byte values reply
//    measures 4 ms typical, 7 ms at the 99th percentile (DBG VVAL lat, 12/02
//    session). 100 polls a second at 2-3 ms keep the one slot busy a quarter of
//    the time, and the fault poll, a regen read-back or a probe waits at most
//    one IMU reply for it.
//  - The bus. Each poll is 6 frames (request, 4 FILL_RX_BUFFER, PROCESS_RX_BUFFER),
//    so 600 frames/s, about 80 kbit/s, 16% of the 500 kbit/s bus, on top of the
//    about 24% already there (STATUS_1-4 at 50 Hz and STATUS_5 at 5 Hz from two
//    VESCs, two commands per 5 ms control tick, the values poll). Command frames
//    win arbitration against reply frames (lower packet type), so a command waits
//    for at most the one frame already on the wire, as it does today.
//  - The Teensy's receive queue: 256 frames. At 1540 frames/s it holds 166 ms of
//    a stalled loop (272 ms before). The longest loop logged is 121 ms, during a
//    settings save, which only happens in DISARM; hence the slower idle rate.
// Faster than this buys nothing: the line it feeds goes out at 20 Hz.
// 50 ms (20 Hz per VESC), not the 20 ms this was first written and simulated
// with: the first flash went onto a chair that had just been tuned to feel
// right, and 40 polls a second load the bus and the request slot far less than
// 100. The bus and queue figures above are for 20 ms. Raise it once a ride has
// shown canTxFail and loopMax (DBG SYS) unchanged.
constexpr uint32_t IMU_FAST_MS = 50;
// Outside LEAN: 5 Hz per VESC, enough to keep the gravity direction and the gyro
// offset current while the chair stands still (gyro_yaw.h), at 1.6% of the bus.
constexpr uint32_t IMU_IDLE_MS = 200;
// A VESC that does not answer IMU polls (IMU_MISS_LIMIT in a row), or whose IMU
// reads all zeros (switched off in its app config), is asked only this often, to
// notice when it comes back.
constexpr uint32_t IMU_SLOW_MS = 2000;
constexpr uint8_t IMU_MISS_LIMIT = 3;
// An IMU reply is on the bus within a few ms of the request. Waiting the 150 ms
// of a config reply for one that got lost would hold the fault poll and the
// regen read-backs behind it; 30 ms is about ten times the normal reply time.
constexpr uint32_t IMU_REPLY_WAIT_MS = 30;

// ---- All-data ride log (2026-12-09, LOG ONLY; main.cpp turns it on with setLog) ----
// Off (the default) the monitor is exactly as before. On:
//  - every IMU poll asks for all 16 fields (roll, pitch, yaw, accel, gyro, mag,
//    quaternion: 68-byte reply, 10 FILL frames instead of 4);
//  - the IMU is polled LogConfig::imuFastMs / imuIdleMs apart instead of
//    IMU_FAST_MS / IMU_IDLE_MS. Only every (old interval / new interval)-th poll
//    feeds ImuSide::imu / seq / lastMs, which the yaw estimates read (main.cpp
//    updateGyroYaw -> turn lean compensation, Option C, Option D): those keep the
//    old cadence. Every reply lands in logImu / logSeq for the log;
//  - COMM_GET_VALUES_SELECTIVE with every field is asked LogConfig::selectiveMs
//    apart, alternating VESCs, between the fault polls. Its replies go only to
//    Sel (below), never to Side: the fault code, voltage and freshness that the
//    regen limit and the bench read still come from the fault poll alone;
//  - quiet (DISARM and still, sdlog::quietMoment): the IMU goes back to its old
//    idle rate and no SELECTIVE polls, so the log is small while the laptop pulls it.
// Both extras go after the fault poll, a regen read-back and a probe, as the IMU
// poll always has. Bus load at the default rates: main.cpp ALL-DATA LOG.
struct LogConfig
{
  bool on = false;
  bool quiet = false;
  uint32_t imuFastMs = 25;    // with setImuFast(true); IMU_FAST_MS must be a multiple of it
  uint32_t imuIdleMs = 50;    // otherwise; IMU_IDLE_MS must be a multiple of it
  uint32_t selectiveMs = 100; // 0 = no SELECTIVE polls
};

// The latest IMU reply per VESC and its poll counters.
struct ImuSide
{
  VescImu imu{};
  bool have = false;
  uint32_t lastMs = 0; // millis() of that reply
  uint32_t seq = 0;    // replies decoded (main.cpp feeds each new one to the yaw math once)
  uint32_t asked = 0, replies = 0, bad = 0;
  uint8_t misses = 0;  // polls in a row with no usable answer
  bool off = false;    // the last reply was all zeros: the IMU is switched off
  bool started = false;
  uint32_t slotMs = 0; // when the latest poll was due (the next is one interval later)
  // All-data log: every reply, whether or not it fed `imu` above.
  VescImu logImu{};
  uint32_t logMs = 0, logSeq = 0;
  uint8_t logLatencyMs = 255; // request to reply (255 = unknown or longer)
  bool logFed = true;         // that reply also became `imu`
  uint32_t slotCount = 0;     // polls at the current ratio (every ratio-th feeds `imu`)
  uint32_t ratio = 1;
  bool pendingFeeds = true;   // the poll in flight feeds `imu`
};

struct Side
{
  VescValues values{};
  bool have = false;      // values holds a decoded reply
  uint32_t lastMs = 0;    // millis() of that reply
  uint32_t asked = 0;     // GET_VALUES sent
  uint32_t replies = 0;   // GET_VALUES replies decoded
  uint32_t bad = 0;       // replies lost: CRC failure, short, or no answer within REPLY_WAIT_MS
  uint32_t faults = 0;    // fault episodes (code changed to non-zero)
  uint8_t lastFault = 0;  // most recent non-zero fault code (0 = none seen since boot)
  uint32_t lastFaultMs = 0;
  uint32_t latencyMaxMs = 0; // slowest reply since the last DBG VVAL
  // All-data log: the latest reply's bytes as received (command byte first).
  uint8_t raw[80] = {};
  uint8_t rawLen = 0;
  uint8_t latencyMs = 255;
};

// All-data log: the latest COMM_GET_VALUES_SELECTIVE reply per VESC. Log only.
struct Sel
{
  uint8_t raw[80] = {};
  uint8_t rawLen = 0;
  uint8_t latencyMs = 255;
  uint32_t lastMs = 0, asked = 0, replies = 0, bad = 0;
};

class Monitor
{
public:
  // A probe GET (firmware version, motor or app config) for when the bus is free.
  void queueProbe(uint8_t vescId, uint8_t comm)
  {
    probeId_ = vescId;
    probeComm_ = comm;
    probePending_ = true;
  }

  // A GET that the periodic probe must not overwrite (the regen limit's
  // read-back, regen_limit.h). Goes out before the probe and the next poll.
  void queueUrgent(uint8_t vescId, uint8_t comm)
  {
    urgentId_ = vescId;
    urgentComm_ = comm;
    urgentPending_ = true;
  }

  // Poll the VESC IMUs too (off unless main.cpp switches it on).
  void enableImu(bool on) { imuEnabled_ = on; }
  // true: IMU_FAST_MS per VESC (main.cpp: in LEAN), false: IMU_IDLE_MS.
  void setImuFast(bool fast) { imuFast_ = fast; }
  // The all-data log's extras (LogConfig above). Call every loop; cheap.
  void setLog(const LogConfig &c) { log_ = c; }

  // True while a reply we asked for may still be arriving.
  bool busy(uint32_t now) const
  {
    return outstanding_ &&
           now - askedMs_ < ((outstandingImu_ || outstandingSel_) ? IMU_REPLY_WAIT_MS : REPLY_WAIT_MS);
  }

  // Call every loop. allowed = false (applier active) sends nothing.
  void update(VescBus &bus, uint32_t now, uint8_t leftId, uint8_t rightId, bool allowed)
  {
    ids_[0] = leftId;
    ids_[1] = rightId;
    if (outstanding_ && !busy(now))
    {
      outstanding_ = false; // timed out
      chargeLost();
    }
    if (!allowed || outstanding_)
      return;
    if (urgentPending_)
    {
      urgentPending_ = false;
      send(bus, urgentId_, urgentComm_, now, -1);
      return;
    }
    if (probePending_)
    {
      probePending_ = false;
      send(bus, probeId_, probeComm_, now, -1);
      return;
    }
    if (now - lastPollMs_ >= POLL_PERIOD_MS)
    {
      lastPollMs_ = now;
      next_ ^= 1;
      ++sides_[next_].asked;
      send(bus, ids_[next_], VESC_COMM_GET_VALUES, now, next_);
      return;
    }
    // All-data log: the values, every field, from one VESC at a time. Never
    // before the fault poll; its replies go only to sel_ (see LogConfig).
    if (log_.on && !log_.quiet && log_.selectiveMs && now - lastSelMs_ >= log_.selectiveMs)
    {
      lastSelMs_ = now;
      selNext_ ^= 1;
      ++sel_[selNext_].asked;
      const uint32_t all = VESC_VALUES_SELECTIVE_ALL;
      const uint8_t mask[4] = {(uint8_t)(all >> 24), (uint8_t)(all >> 16), (uint8_t)(all >> 8), (uint8_t)all};
      vescprobe::askWith(bus, ids_[selNext_], VESC_COMM_GET_VALUES_SELECTIVE, mask, 4);
      outstanding_ = true;
      outstandingSide_ = selNext_;
      outstandingImu_ = false;
      outstandingSel_ = true;
      askedMs_ = now;
      return;
    }
    // Last in line: after a regen read-back, a probe and the fault poll, so an
    // IMU poll only ever uses a slot nothing else wanted.
    if (!imuEnabled_)
      return;
    for (int k = 1; k <= 2; ++k)
    {
      const int i = (imuNext_ + k) & 1; // the VESC not asked last time goes first
      ImuSide &m = imu_[i];
      const bool slow = m.off || m.misses >= IMU_MISS_LIMIT;
      // `base` is the interval the yaw estimates are fed at (as before the
      // all-data log); `interval` the one polled at.
      const uint32_t base = slow ? IMU_SLOW_MS : imuFast_ ? IMU_FAST_MS : IMU_IDLE_MS;
      uint32_t interval = base;
      if (log_.on && !log_.quiet && !slow)
      {
        const uint32_t want = imuFast_ ? log_.imuFastMs : log_.imuIdleMs;
        if (want > 0 && want < base && base % want == 0)
          interval = want;
      }
      const uint32_t ratio = base / interval;
      if (ratio != m.ratio)
      {
        m.ratio = ratio;
        m.slotCount = 0; // the next poll feeds the estimates
      }
      if (m.started && now - m.slotMs < interval)
        continue;
      // A poll that went out a little late (another reply was in the way) keeps
      // its rhythm, so the rate holds; one that is far behind starts over.
      m.slotMs = (m.started && now - m.slotMs < 2 * interval) ? m.slotMs + interval : now;
      m.started = true;
      m.pendingFeeds = m.slotCount % ratio == 0;
      ++m.slotCount;
      imuNext_ = i;
      ++m.asked;
      const uint16_t fields = log_.on ? 0xFFFF : VESC_IMU_MASK_YAW_RATE;
      const uint8_t mask[2] = {(uint8_t)(fields >> 8), (uint8_t)(fields & 0xFF)};
      vescprobe::askWith(bus, ids_[i], VESC_COMM_GET_IMU_DATA, mask, 2);
      outstanding_ = true;
      outstandingSide_ = i;
      outstandingImu_ = true;
      outstandingSel_ = false;
      askedMs_ = now;
      return;
    }
  }

  // Every complete reply addressed to us (main.cpp's CAN loop). Returns true
  // when it was a values reply, which this consumes; anything else is the
  // probe's and main.cpp logs it as before.
  bool onReply(const vescprobe::Reply &r, uint32_t now)
  {
    // Any finished reply means nobody is mid-answer: the bus is free again.
    const bool waited = outstanding_;
    outstanding_ = false;
    const int side = r.fromId == ids_[0] ? 0 : r.fromId == ids_[1] ? 1 : -1;
    if (!r.crcOk || r.len == 0)
    {
      // Can't tell whose it was; charge it to the poll we were waiting on.
      if (waited)
        chargeLost();
      return false;
    }
    // The request-to-reply time of the poll this reply answers, for the log.
    const auto latency = [&](bool kindMatches) -> uint8_t {
      if (!waited || !kindMatches || side != outstandingSide_)
        return 255;
      const uint32_t ms = now - askedMs_;
      return ms > 254 ? 254 : (uint8_t)ms;
    };
    if (r.data[0] == VESC_COMM_GET_VALUES_SELECTIVE)
    {
      // All-data log only (LogConfig). A late one, like a late IMU reply below.
      const uint8_t lat = latency(outstandingSel_);
      if (waited && !outstandingSel_)
        outstanding_ = true;
      if (side < 0)
        return true;
      Sel &s = sel_[side];
      s.rawLen = (uint8_t)(r.len < sizeof(s.raw) ? r.len : sizeof(s.raw));
      memcpy(s.raw, r.data, s.rawLen);
      s.latencyMs = lat;
      s.lastMs = now;
      ++s.replies;
      return true;
    }
    if (r.data[0] == VESC_COMM_GET_IMU_DATA)
    {
      const uint8_t lat = latency(outstandingImu_);
      // An IMU reply that turns up after its 30 ms wait ran out, while another
      // GET is already in flight: that one's reply is still on its way.
      if (waited && !outstandingImu_)
        outstanding_ = true;
      if (side < 0)
        return true;
      ImuSide &m = imu_[side];
      VescImu v;
      if (!vescDecodeImu(r.data, r.len, v) || (v.mask & VESC_IMU_MASK_YAW_RATE) != VESC_IMU_MASK_YAW_RATE)
      {
        ++m.bad;
        if (m.misses < 255)
          ++m.misses;
        return true;
      }
      m.misses = 0;
      m.off = v.acc[0] == 0.0f && v.acc[1] == 0.0f && v.acc[2] == 0.0f && v.gyro[0] == 0.0f && v.gyro[1] == 0.0f &&
              v.gyro[2] == 0.0f;
      m.logImu = v;
      m.logMs = now;
      m.logLatencyMs = lat;
      m.logFed = m.pendingFeeds;
      ++m.logSeq;
      ++m.replies;
      if (m.pendingFeeds)
      {
        m.imu = v;
        m.have = true;
        m.lastMs = now;
        ++m.seq;
      }
      return true;
    }
    if (r.data[0] != VESC_COMM_GET_VALUES)
      return false;
    if (side < 0)
      return true;
    Side &s = sides_[side];
    const uint8_t lat = latency(!outstandingImu_ && !outstandingSel_);
    VescValues v;
    if (!vescDecodeValues(r.data, r.len, v))
    {
      ++s.bad;
      return true;
    }
    s.rawLen = (uint8_t)(r.len < sizeof(s.raw) ? r.len : sizeof(s.raw));
    memcpy(s.raw, r.data, s.rawLen);
    s.latencyMs = lat;
    if (waited && side == outstandingSide_ && now - askedMs_ > s.latencyMaxMs)
      s.latencyMaxMs = now - askedMs_;
    const uint8_t previous = s.have ? s.values.fault : 0;
    s.values = v;
    s.have = true;
    s.lastMs = now;
    ++s.replies;
    if (v.fault != previous)
    {
      if (v.fault)
      {
        ++s.faults;
        s.lastFault = v.fault;
        s.lastFaultMs = now;
      }
      queueFault(side, now);
    }
    return true;
  }

  // Writes queued DBG VFAULT lines as soon as Bluetooth has room for them.
  // Call every loop; a fault line is never dropped for lack of space.
  void flushFaults()
  {
    while (faultCount_ > 0)
    {
      const char *line = faultLines_[faultHead_];
      if (!telemetry::Telemetry::hasRoom(strlen(line)))
        return;
      telemetry::Telemetry::logf("%s", line);
      faultHead_ = (faultHead_ + 1) % MaxFaultLines;
      --faultCount_;
    }
  }

  const Side &side(int i) const { return sides_[i]; }
  const ImuSide &imu(int i) const { return imu_[i]; }
  const Sel &sel(int i) const { return sel_[i]; }

  // DBG VVAL: the latest values reply (side = L or R). Averages (imot, iin, iD, iQ, vD, vQ) are
  // means since the previous poll of that VESC. n = asked/replies/lost.
  void logValues(int i, uint32_t now)
  {
    Side &s = sides_[i];
    const VescValues &v = s.values;
    if (!s.have)
    {
      telemetry::Telemetry::logf("DBG VVAL id=%u age=-1 n=%lu/%lu/%lu side=%c\n", ids_[i], (unsigned long)s.asked,
                                 (unsigned long)s.replies, (unsigned long)s.bad, i == 0 ? 'L' : 'R');
      return;
    }
    telemetry::Telemetry::logf(
        "DBG VVAL id=%u age=%lu fault=%u fetC=%.1f motC=%.1f imot=%.2f iin=%.2f iD=%.2f iQ=%.2f duty=%.3f "
        "erpm=%.0f vin=%.1f ah=%.4f/%.4f wh=%.3f/%.3f tach=%ld/%ld pid=%.2f mos=%.1f/%.1f/%.1f vD=%.2f vQ=%.2f "
        "st=%u faults=%lu last=%u n=%lu/%lu/%lu lat=%lu side=%c\n",
        ids_[i], (unsigned long)(now - s.lastMs), v.fault, v.tempFet, v.tempMotor, v.currentMotor, v.currentIn,
        v.currentD, v.currentQ, v.duty, v.erpm, v.inputVoltage, v.ampHours, v.ampHoursCharged, v.wattHours,
        v.wattHoursCharged, (long)v.tachometer, (long)v.tachometerAbs, v.pidPos, v.tempMos[0], v.tempMos[1],
        v.tempMos[2], v.voltageD, v.voltageQ, v.status, (unsigned long)s.faults, s.lastFault,
        (unsigned long)s.asked, (unsigned long)s.replies, (unsigned long)s.bad, (unsigned long)s.latencyMaxMs,
        i == 0 ? 'L' : 'R');
    s.latencyMaxMs = 0;
  }

private:
  static constexpr uint8_t MaxFaultLines = 4;

  void send(VescBus &bus, uint8_t vescId, uint8_t comm, uint32_t now, int side)
  {
    vescprobe::ask(bus, vescId, comm);
    outstanding_ = true;
    outstandingSide_ = side;
    outstandingImu_ = false;
    outstandingSel_ = false;
    askedMs_ = now;
  }

  // The poll we were waiting on got no usable answer.
  void chargeLost()
  {
    if (outstandingSide_ < 0)
      return;
    if (outstandingSel_)
      ++sel_[outstandingSide_].bad;
    else if (outstandingImu_)
    {
      ImuSide &m = imu_[outstandingSide_];
      ++m.bad;
      if (m.misses < 255)
        ++m.misses;
    }
    else
      ++sides_[outstandingSide_].bad;
  }

  void queueFault(int i, uint32_t now)
  {
    const VescValues &v = sides_[i].values;
    if (faultCount_ == MaxFaultLines) // keep the newest
    {
      faultHead_ = (faultHead_ + 1) % MaxFaultLines;
      --faultCount_;
    }
    char *line = faultLines_[(faultHead_ + faultCount_) % MaxFaultLines];
    snprintf(line, sizeof(faultLines_[0]),
             "DBG VFAULT id=%u code=%u name=%s ms=%lu imot=%.2f iin=%.2f erpm=%.0f duty=%.3f vin=%.1f fetC=%.1f n=%lu side=%c\n",
             ids_[i], v.fault, vescFaultName(v.fault), (unsigned long)now, v.currentMotor, v.currentIn, v.erpm,
             v.duty, v.inputVoltage, v.tempFet, (unsigned long)sides_[i].faults, i == 0 ? 'L' : 'R');
    ++faultCount_;
  }

  Side sides_[2];
  uint8_t ids_[2] = {0, 0};
  int next_ = 1; // the first poll goes to the left VESC
  uint32_t lastPollMs_ = 0;
  bool outstanding_ = false;
  int outstandingSide_ = -1;    // -1 = a probe GET
  bool outstandingImu_ = false; // the outstanding poll is GET_IMU_DATA (else GET_VALUES or a probe)
  bool outstandingSel_ = false; // ...GET_VALUES_SELECTIVE (all-data log)
  bool imuEnabled_ = false, imuFast_ = false;
  ImuSide imu_[2];
  LogConfig log_;
  Sel sel_[2];
  int selNext_ = 1; // the first SELECTIVE poll goes to the left VESC
  uint32_t lastSelMs_ = 0;
  int imuNext_ = 1; // the first IMU poll goes to the left VESC
  uint32_t askedMs_ = 0;
  bool probePending_ = false;
  uint8_t probeId_ = 0, probeComm_ = 0;
  bool urgentPending_ = false;
  uint8_t urgentId_ = 0, urgentComm_ = 0;
  char faultLines_[MaxFaultLines][160];
  uint8_t faultHead_ = 0, faultCount_ = 0;
};

// DBG VESC: one VESC's CAN status frames. age = ms since any status frame
// (-1 = never); ages = per frame type STATUS_1..5 (-1 = never received, so a
// type the VESC doesn't send shows -1). ipk/iinpk = largest motor/input current
// since the previous line. side = L or R (which wheel). Clears those peaks.
inline void logStatus(VescStatus &v, uint8_t id, char side, uint32_t now)
{
  long ages[5];
  for (int i = 0; i < 5; ++i)
    ages[i] = v.typeFrames[i] ? (long)(now - v.typeMs[i]) : -1L;
  telemetry::Telemetry::logf(
      "DBG VESC id=%u age=%ld frames=%lu erpm=%ld current=%.1f duty=%.3f fetC=%.1f vin=%.1f motC=%.1f iin=%.1f "
      "ipk=%.1f iinpk=%.1f ah=%.4f/%.4f wh=%.3f/%.3f tach=%ld pid=%.1f ages=%ld/%ld/%ld/%ld/%ld side=%c\n",
      id, v.frames ? (long)(now - v.lastMs) : -1L, (unsigned long)v.frames, (long)v.erpm, v.current, v.duty,
      v.mosfetTempC, v.inputVoltage, v.motorTempC, v.inputCurrent, v.currentPeak, v.inputCurrentPeak, v.ampHours,
      v.ampHoursCharged, v.wattHours, v.wattHoursCharged, (long)v.tachometer, v.pidPos, ages[0], ages[1], ages[2],
      ages[3], ages[4], side);
  vescClearPeaks(v);
}
} // namespace vescmon
