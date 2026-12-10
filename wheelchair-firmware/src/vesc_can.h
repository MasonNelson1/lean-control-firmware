#pragma once
#include <Arduino.h>
#include <FlexCAN_T4.h>
#include "vesc_decode.h"

// ============================================================
// VESC CAN protocol helpers (see CLAUDE.md "VESC CAN protocol")
//   - extended 29-bit ids, 500 kbps
//   - id = controller_id | (packet_type << 8)
//   - multi-byte values big-endian, signed
// ============================================================

typedef FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> VescBus; // CAN1: TX 22, RX 23

const uint32_t VESC_CAN_BAUD = 500000;

// Command packet types. Status types and decoding are in vesc_decode.h.
const uint8_t VESC_SET_DUTY = 0;    // int32 duty * 100000
const uint8_t VESC_SET_ERPM = 3;    // int32 erpm, unscaled.
const uint8_t VESC_SET_CURRENT = 1; // int32 amps * 1000
const uint8_t VESC_SET_CURRENT_BRAKE = 2; // int32 amps * 1000; brakes toward zero speed, never reverses
constexpr float VESC_ERPM_PER_WHEEL_RPM = 14.5454f * 4.0f;

inline void vescBegin(VescBus &bus)
{
  bus.begin();
  bus.setBaudRate(VESC_CAN_BAUD);
  bus.setMaxMB(16);
  bus.enableFIFO();
  bus.setFIFOFilter(ACCEPT_ALL);
}

// Command frames the CAN driver refused (TX queue full), for DBG SYS.
inline uint32_t &vescTxFailures()
{
  static uint32_t failures = 0;
  return failures;
}

// The last wheel command frame sent to each VESC, for the all-data ride log
// (main.cpp logAllData). LOG ONLY: written here, read by the log, never by
// anything that decides a command. Every SET_DUTY / SET_CURRENT /
// SET_CURRENT_BRAKE / SET_ERPM goes through vescSend, so this is what the wheels
// were actually told, after every guard, brake and clamp.
struct VescCommandTap
{
  uint8_t id = 0;     // VESC id (0 = slot unused)
  uint8_t type = 0;   // CAN packet type (VESC_SET_*)
  int32_t value = 0;  // the int32 payload as sent
  uint32_t count = 0; // commands to this id since boot
};
constexpr int VESC_COMMAND_TAPS = 4;
inline VescCommandTap *vescCommandTaps()
{
  static VescCommandTap taps[VESC_COMMAND_TAPS];
  return taps;
}
inline void vescTapCommand(uint8_t id, uint8_t type, int32_t value)
{
  VescCommandTap *taps = vescCommandTaps();
  for (int i = 0; i < VESC_COMMAND_TAPS; ++i)
    if (taps[i].id == id || taps[i].id == 0)
    {
      taps[i].id = id;
      taps[i].type = type;
      taps[i].value = value;
      ++taps[i].count;
      return;
    }
}
inline const VescCommandTap *vescCommandTap(uint8_t id)
{
  const VescCommandTap *taps = vescCommandTaps();
  for (int i = 0; i < VESC_COMMAND_TAPS; ++i)
    if (taps[i].id == id)
      return &taps[i];
  return nullptr;
}

// One command frame: int32 payload, big-endian.
inline void vescSend(VescBus &bus, uint8_t id, uint8_t type, int32_t value)
{
  vescTapCommand(id, type, value);
  CAN_message_t m;
  m.id = id | ((uint32_t)type << 8);
  m.flags.extended = 1;
  m.len = 4;
  m.buf[0] = (value >> 24) & 0xFF;
  m.buf[1] = (value >> 16) & 0xFF;
  m.buf[2] = (value >> 8) & 0xFF;
  m.buf[3] = value & 0xFF;
  if (!bus.write(m))
    ++vescTxFailures(); // TX queue full: this command was dropped (counted for DBG SYS)
}

// One command frame with an arbitrary payload (up to 8 bytes, already encoded).
inline void vescSendBytes(VescBus &bus, uint8_t id, uint8_t type, const uint8_t *payload, uint8_t len)
{
  CAN_message_t m;
  m.id = id | ((uint32_t)type << 8);
  m.flags.extended = 1;
  m.len = len;
  memcpy(m.buf, payload, len);
  if (!bus.write(m))
    ++vescTxFailures();
}

inline void vescSetDuty(VescBus &bus, uint8_t id, float duty)
{
  vescSend(bus, id, VESC_SET_DUTY, (int32_t)lroundf(duty * 100000.0f));
}

// rpm is a float (2026-12-02): it was an int32_t, which cut every command down
// to a whole wheel RPM (0.03 m/s steps, and anything under 1 RPM became 0).
inline void vescSetWheelRPM(VescBus &bus, uint8_t id, float rpm)
{
  // 14 is the gear and belt reduction and 8 is because its an 8 pole motor and for some reason you need to do half that
  //  and the vesc takes erpm so you have to account for that.
  vescSend(bus, id, VESC_SET_ERPM, (int32_t)lroundf(rpm * VESC_ERPM_PER_WHEEL_RPM));
}

inline void vescSetBrakeCurrent(VescBus &bus, uint8_t id, float amps)
{
  vescSend(bus, id, VESC_SET_CURRENT_BRAKE, (int32_t)lroundf(fabsf(amps) * 1000.0f));
}

inline void vescSetCurrent(VescBus &bus, uint8_t id, float amps)
{
  vescSend(bus, id, VESC_SET_CURRENT, (int32_t)lroundf(amps * 1000.0f));
}

// Decode a received frame into v if it is a status frame (STATUS_1..5) from
// controllerId. Anything else is ignored.
inline void vescHandleFrame(const CAN_message_t &msg, uint8_t controllerId, VescStatus &v)
{
  if (!msg.flags.extended || (msg.id & 0xFF) != controllerId)
    return;
  vescDecodeStatus((msg.id >> 8) & 0xFF, msg.buf, msg.len, v, millis());
}

// True if this VESC has reported status within timeoutMs.
inline bool vescFresh(const VescStatus &v, uint32_t timeoutMs)
{
  return v.frames > 0 && millis() - v.lastMs <= timeoutMs;
}
