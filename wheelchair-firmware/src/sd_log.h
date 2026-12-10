#pragma once

// Ride log on the Teensy's microSD card (2026-12-05). LOG ONLY: nothing here
// reaches a motor command, a mode or a setting.
//
// Why: the chair's only data path was the Bluetooth link, which drops for
// seconds to minutes and clips 3-6% of lines; whole rides were lost. This keeps
// a complete record on the chair, and tools/sd_pull.py fetches it over USB.
//
// The rules, in order: the rider is never affected; everything is saved all the
// time, armed and riding too; and when the card fills, the oldest logs go.
// (2026-12-08: the first version only wrote in DISARM with the wheels stopped,
// so an armed stretch kept only its last two minutes. Wrong design.)
//
// How (sd_store.cpp has the detail): the control loop never calls the card.
// It copies each record into a ring buffer in RAM (microseconds), and a
// separate thread (TeensyThreads) owns the card: sectors, commits, files,
// deleting old logs, the USB commands. A hardware timer takes the processor
// back from that thread after at most one 100 µs tick whatever the card or the
// SdFat driver is doing, so a card that stalls, fills, fails or is pulled out
// costs the control loop at most 100 µs at a time, once a millisecond. Logger
// (sd_logger.h) is that thread's logic, pure, with tests. The ring holds about
// two minutes, which is how long the card may stall before the OLDEST records
// are dropped (counted, and marked in the file). Nothing waits on the card.
//
// The card keeps the last sectors of a write stream in its own buffer until
// the stream is ended. That is Writer::Step::Commit, every CommitMs while there
// is something new. A power cut loses what is in RAM (under one sector, at most
// PartialMs old) and what was written since the last commit (at most CommitMs):
// under 0.75 s on a card that keeps up.
//
// ---------------------------------------------------------------- the file
// One file per boot (another when one fills, or when the card had to be mounted
// again), LEAN0001.BIN, LEAN0002.BIN, ... (the Teensy has no clock;
// the number is kept in LEANSEQ.TXT on the card). All numbers little-endian.
// The file is a row of 512-byte sectors, each with its own check, so a sector
// is either whole or ignored:
//
//   sector 0, the file header:
//     0   8  "LEANSDL1"
//     8   u16 format version (1)        10  u16 sector size (512)
//     12  u32 BUILD_STAMP               16  u32 file number (the NNNN in the name)
//     20  u32 boot number (the file number of this boot's first file)
//     24  u16 part (0 = first file of this boot, then 1, 2, ...)
//     26  u16 sample record payload size (62)
//     28..507 zero                      508 u32 CRC-32 of bytes 0..507
//
//   every later sector, data:
//     0   u16 0x4453 ("SD")             2   u16 payload bytes in use (0..496)
//     4   u32 file number               8   u32 sector index in the file (1, 2, ...)
//     12..507 payload: whole records back to back, then zeros
//     508 u32 CRC-32 of bytes 0..507    (zlib's CRC-32)
//
//   a record: u8 type, u8 length, then `length` payload bytes. A record never
//   crosses a sector, so every sector can be read on its own.
//     1 SAMPLE (62 bytes, about 50 a second): see Sample below for the fields.
//     2 TEXT: u32 millis, then one telemetry line without its newline (at most
//       251 characters): every DBG EVT, DBG VFAULT, the 1 Hz DBG SYS / DBG BATT /
//       DBG SD, DBG BOOT and the plain-text messages. keepLine() is the list.
//     3 DROP: u32 records and u32 bytes dropped since boot because the RAM
//       buffer was full. It sits exactly where the gap is.
//     4-9 the all-data log (2026-12-09, alldata.h has the rates; each record's
//       fields are listed at its struct below; every one starts with u32 millis):
//       4 CTRL      every control tick: the lean command, the wheel targets, the
//                   smoother, the raw seat counts and the exact CAN command each
//                   VESC was sent (40 bytes)
//       5 INTERNALS with each SAMPLE: the smoother's internals, the speed caps, the
//                   lean filter, every compensation shift, side-forward suppression,
//                   reverse steering, the braking estimator, the intent estimator (70)
//       6 IMU       every IMU reply from a VESC: roll/pitch/yaw, accel, gyro, mag,
//                   quaternion (40)
//       7 VALUES    every COMM_GET_VALUES / _SELECTIVE reply, its bytes as received (6 + up to 80)
//       8 VSTATUS   10 Hz per VESC: the latest CAN STATUS_1..6 payloads as received, and their ages (59)
//       9 TEENSY    10 Hz: loop timing, control tick spacing, CPU temperature, CAN
//                   and Bluetooth counters, knobs, buttons, profiles, battery (47)
//       A decoder that does not know a type skips it by its length (sd_decode.py
//       always has), so the format version stays 1.
//     0 ends a sector early (padding).
//
// The file is pre-allocated (64 MB) so that a write is one sector to a known
// place and never touches the file system (no allocation table, no directory):
// a power cut while sectors are written cannot damage the file system or any
// earlier sector. The file shows 64 MB until the card is next mounted, which
// finds the last written sector and cuts the file to it. A reader stops at the
// first sector that is not this file's next one (wrong magic, file number,
// index or CRC): what follows is whatever the card held before.
//
// Rolling: when a file is full the next one is opened, and if the card has no
// room for it the oldest log files are deleted first (sd_logger.h). The file
// system is written only then, when the card is mounted (power-on, or again
// after a failure), and by an SD RM from the laptop.
//
// No card at power-on (2026-12-09): the same sectors are kept in RAM instead and
// fetched over Bluetooth by tools/bt_pull.py into the same file format; see bt_log.h.
//
// Pure logic, no Arduino. The card calls are in sd_store.cpp. Tests:
// tests/native/sd_log_test.cpp and sd_logger_test.cpp. The laptop's decoder is
// tools/sd_decode.py.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace sdlog
{
constexpr size_t SectorSize = 512;
constexpr size_t SectorHeaderSize = 12;
constexpr size_t PayloadMax = SectorSize - SectorHeaderSize - 4; // 496
constexpr uint16_t SectorMagic = 0x4453;                         // 'S' 'D'
constexpr char FileMagic[9] = "LEANSDL1";
constexpr uint16_t FormatVersion = 1;

enum RecordType : uint8_t
{
    RecPad = 0,
    RecSample = 1,
    RecText = 2,
    RecDrop = 3,
    RecCtrl = 4,
    RecInternals = 5,
    RecImu = 6,
    RecValues = 7,
    RecVescStatus = 8,
    RecTeensy = 9,
};
constexpr size_t SampleSize = 62;
constexpr size_t TextMax = 251; // 255 less the millis
constexpr size_t RecordMax = 2 + 255;

// The file is cut off at this size and the next one opened. About 4.5 hours at
// 3.9 kB/s on the card.
constexpr uint32_t FileBytes = 64UL * 1024 * 1024;

// zlib's CRC-32 (reflected 0xEDB88320, start and final xor 0xFFFFFFFF), four
// bits at a time: a 16-entry table instead of 1 kB, about 10 µs per sector on
// the Teensy. Python's zlib.crc32 gives the same number.
inline uint32_t crc32(const uint8_t *data, size_t length, uint32_t crc = 0)
{
    static const uint32_t table[16] = {0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4,
                                       0x4DB26158, 0x5005713C, 0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C,
                                       0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C};
    crc = ~crc;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= data[i];
        crc = table[crc & 0x0F] ^ (crc >> 4);
        crc = table[crc & 0x0F] ^ (crc >> 4);
    }
    return ~crc;
}

inline void put16(uint8_t *p, uint16_t v)
{
    p[0] = v & 0xFF;
    p[1] = v >> 8;
}
inline void put32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        p[i] = (v >> (8 * i)) & 0xFF;
}
inline uint16_t get16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline uint32_t get32(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

// A float as a 16-bit count of `perUnit` steps. Out of range sticks at the end
// of the range; nan becomes -32768, which no real value uses.
constexpr int16_t NanI16 = INT16_MIN;
inline int16_t scaled(float value, float perUnit)
{
    if (std::isnan(value))
        return NanI16;
    const float v = value * perUnit;
    if (v >= 32767.0f)
        return 32767;
    if (v <= -32767.0f)
        return -32767;
    return static_cast<int16_t>(std::lround(v));
}
inline uint8_t fraction8(float value) // 0..1 as 0..255
{
    if (!(value > 0.0f))
        return 0;
    return value >= 1.0f ? 255 : static_cast<uint8_t>(std::lround(value * 255.0f));
}

// Sample flags.
constexpr uint8_t FlagGuardL = 1 << 0;      // stop-band guard holding the left wheel
constexpr uint8_t FlagGuardR = 1 << 1;      // ...the right wheel
constexpr uint8_t FlagSeated = 1 << 2;      // seat load says someone is in the chair
constexpr uint8_t FlagSafetyBrake = 1 << 3; // safety brake latched
constexpr uint8_t FlagStopped = 1 << 4;     // the telemetry row's "stopped" column
constexpr uint8_t FlagRpmDrive = 1 << 5;    // LEAN or REMOTE: the target/sent RPM are live commands
constexpr uint8_t FlagTorque = 1 << 6;      // Option B: the wheels were on Teensy current control (torque_loop.h);
                                            // "sent" is then the loop's reference, not an RPM setpoint

// One 50 Hz sample: what the firmware already holds in RAM. Offsets are those
// of the record's payload; "x100" means the stored integer is the value times 100.
struct Sample
{
    uint32_t ms = 0;        //  0 u32  millis()
    uint8_t mode = 0;       //  4 u8   0 LEAN, 1 REMOTE, 2 DISARM, 3 ASSIST (Mode.h)
    uint8_t flags = 0;      //  5 u8   Flag* above
    uint32_t ageL = 255;    //  6 u8   ms since the left VESC's STATUS_1 (255 = older, or never)
    uint32_t ageR = 255;    //  7 u8
    float speed = 0;        //  8 i16  lean speed command, -1..1, x10000
    float turn = 0;         // 10 i16  lean turn command, x10000
    float targetL = 0;      // 12 i16  target wheel RPM, x100 (as in the telemetry row)
    float targetR = 0;      // 14 i16
    float sentL = 0;        // 16 i16  wheel RPM sent to the VESC, x100 ("smoothed" in the row)
    float sentR = 0;        // 18 i16
    float rpmL = 0;         // 20 i16  measured wheel RPM, x100 (the latest STATUS_1, see age)
    float rpmR = 0;         // 22 i16
    float motorL = 0;       // 24 i16  motor current, A x100
    float motorR = 0;       // 26 i16
    float batteryL = 0;     // 28 i16  battery (input) current, A x100
    float batteryR = 0;     // 30 i16
    float vinL = 0;         // 32 u16  bus voltage, V x100 (the latest STATUS_5: 5 Hz unless the VESC sends it faster)
    float vinR = 0;         // 34 u16
    float dutyL = 0;        // 36 i16  duty, x10000
    float dutyR = 0;        // 38 i16
    float copX = NAN;       // 40 i16  centre of pressure, inches x1000 (-32768 = not located)
    float copY = NAN;       // 42 i16
    float copDx = NAN;      // 44 i16  its offset from the calibrated neutral (-32768 = not calibrated)
    float copDy = NAN;      // 46 i16
    uint16_t raw[4] = {};   // 48 u16 x4  raw sensor counts F, B, L, R
    float yawL = NAN;       // 56 i16  turn rate from the left VESC's gyro, rad/s x1000 (-32768 = none)
    float yawR = NAN;       // 58 i16
    float pivot = 0;        // 60 u8   pivot weight 0..1, x255
    float brakeLevel = 0;   // 61 u8   braking level 0..1, x255
};

// Writes type, length and payload; returns the record's size (2 + SampleSize).
inline size_t encodeSample(const Sample &s, uint8_t *out)
{
    out[0] = RecSample;
    out[1] = static_cast<uint8_t>(SampleSize);
    uint8_t *p = out + 2;
    const auto volts = [](float v) {
        return static_cast<uint16_t>(!(v > 0.0f) ? 0 : v >= 655.35f ? 65535 : std::lround(v * 100.0f));
    };
    put32(p, s.ms);
    p[4] = s.mode;
    p[5] = s.flags;
    p[6] = static_cast<uint8_t>(s.ageL > 255 ? 255 : s.ageL);
    p[7] = static_cast<uint8_t>(s.ageR > 255 ? 255 : s.ageR);
    const float f16[] = {s.speed * 100.0f, s.turn * 100.0f, s.targetL, s.targetR, s.sentL,     s.sentR,     s.rpmL,
                         s.rpmR,           s.motorL,        s.motorR,  s.batteryL, s.batteryR};
    for (size_t i = 0; i < 12; ++i)
        put16(p + 8 + 2 * i, static_cast<uint16_t>(scaled(f16[i], 100.0f)));
    put16(p + 32, volts(s.vinL));
    put16(p + 34, volts(s.vinR));
    put16(p + 36, static_cast<uint16_t>(scaled(s.dutyL, 10000.0f)));
    put16(p + 38, static_cast<uint16_t>(scaled(s.dutyR, 10000.0f)));
    const float inches[] = {s.copX, s.copY, s.copDx, s.copDy};
    for (size_t i = 0; i < 4; ++i)
        put16(p + 40 + 2 * i, static_cast<uint16_t>(scaled(inches[i], 1000.0f)));
    for (size_t i = 0; i < 4; ++i)
        put16(p + 48 + 2 * i, s.raw[i]);
    put16(p + 56, static_cast<uint16_t>(scaled(s.yawL, 1000.0f)));
    put16(p + 58, static_cast<uint16_t>(scaled(s.yawR, 1000.0f)));
    p[60] = fraction8(s.pivot);
    p[61] = fraction8(s.brakeLevel);
    return 2 + SampleSize;
}

// A telemetry line as a TEXT record: the newline goes, a line over TextMax is
// cut. `out` needs RecordMax bytes. Returns the record's size.
inline size_t encodeText(uint32_t ms, const char *text, size_t length, uint8_t *out)
{
    while (length && (text[length - 1] == '\n' || text[length - 1] == '\r'))
        --length;
    if (length > TextMax)
        length = TextMax;
    out[0] = RecText;
    out[1] = static_cast<uint8_t>(4 + length);
    put32(out + 2, ms);
    memcpy(out + 6, text, length);
    return 6 + length;
}

// ---------------------------------------------------------------- the all-data records (4-9)
// Units as in Sample: "x100" means the stored integer is the value times 100;
// -32768 = nan (not known / not present). Rates and when each is written:
// alldata.h. Decoded by tools/sd_decode.py into NAME.<record>.csv.
constexpr size_t CtrlSize = 40, InternalsSize = 70, ImuSize = 40, VescStatusSize = 59, TeensySize = 47;
constexpr size_t ValuesRawMax = 80, ValuesHead = 6;

inline void putScaled(uint8_t *p, float value, float perUnit)
{
    put16(p, static_cast<uint16_t>(scaled(value, perUnit)));
}

// CTRL flags.
constexpr uint8_t CtrlGuardL = 1 << 0;       // stop-band guard replaced the left command this tick
constexpr uint8_t CtrlGuardR = 1 << 1;
constexpr uint8_t CtrlRollingL = 1 << 2;     // the guard is armed on the left wheel (it rolls)
constexpr uint8_t CtrlRollingR = 1 << 3;
constexpr uint8_t CtrlReverseFlip = 1 << 4;  // corner layout reverse-turn flip latched
constexpr uint8_t CtrlSeated = 1 << 5;
constexpr uint8_t CtrlSafetyBrake = 1 << 6;
constexpr uint8_t CtrlTorque = 1 << 7;       // Option B on current control this tick
constexpr uint8_t CmdNone = 15;              // no command sent to that VESC since power-on

// One control tick (every updateDrive() pass that ran the drive math).
struct Ctrl
{
    uint32_t ms = 0;        //  0 u32
    uint8_t mode = 0;       //  4 u8   Mode.h
    uint8_t flags = 0;      //  5 u8   Ctrl* above
    uint8_t cmdTypeL = CmdNone, cmdTypeR = CmdNone; //  6 u8  the CAN packet type last sent to each VESC
                            //         (0 SET_DUTY, 1 SET_CURRENT, 2 SET_CURRENT_BRAKE, 3 SET_ERPM), L low nibble
    uint8_t cmdCountL = 0, cmdCountR = 0; //  7 u8  commands sent to each since the previous CTRL (0-15), L low nibble
    int32_t cmdL = 0, cmdR = 0; //  8 i32 x2  that command's int32 payload exactly as sent:
                            //         ERPM, or mA, or duty x100000 (vesc_can.h)
    float speed = 0, turn = 0;  // 16 i16 x2  lean command -1..1, x10000 (LEAN; 0 otherwise)
    float targetL = 0, targetR = 0; // 20 i16 x2  shaped wheel ask, RPM x100
    float sentL = 0, sentR = 0;     // 24 i16 x2  final RPM command after every guard, RPM x100
    float pidL = 0, pidR = 0;       // 28 i16 x2  RPM smoother output (before the measured clamp), RPM x100
    uint16_t raw[4] = {};           // 32 u16 x4  raw seat ADC counts F, B, L, R as this tick read them
};

inline size_t encodeCtrl(const Ctrl &c, uint8_t *out)
{
    out[0] = RecCtrl;
    out[1] = static_cast<uint8_t>(CtrlSize);
    uint8_t *p = out + 2;
    put32(p, c.ms);
    p[4] = c.mode;
    p[5] = c.flags;
    p[6] = static_cast<uint8_t>((c.cmdTypeL & 0x0F) | (c.cmdTypeR << 4));
    p[7] = static_cast<uint8_t>((c.cmdCountL > 15 ? 15 : c.cmdCountL) | ((c.cmdCountR > 15 ? 15 : c.cmdCountR) << 4));
    put32(p + 8, static_cast<uint32_t>(c.cmdL));
    put32(p + 12, static_cast<uint32_t>(c.cmdR));
    putScaled(p + 16, c.speed, 10000.0f);
    putScaled(p + 18, c.turn, 10000.0f);
    const float rpm[] = {c.targetL, c.targetR, c.sentL, c.sentR, c.pidL, c.pidR};
    for (size_t i = 0; i < 6; ++i)
        putScaled(p + 20 + 2 * i, rpm[i], 100.0f);
    for (size_t i = 0; i < 4; ++i)
        put16(p + 32 + 2 * i, c.raw[i]);
    return 2 + CtrlSize;
}

// INTERNALS flags.
constexpr uint8_t InBrakeValid = 1 << 0;   // brakecomp had fresh wheel speeds in LEAN
constexpr uint8_t InBrakeMoving = 1 << 1;  // ...and the chair rolls (DBG BLC / SLIP condition)
constexpr uint8_t InIntentOn = 1 << 2;     // Option D estimator in use
constexpr uint8_t InCalibrating = 1 << 3;
constexpr uint8_t InCopValid = 1 << 4;
constexpr uint8_t InNeutralKnown = 1 << 5; // CoP offset from neutral means something
constexpr uint8_t InBench = 1 << 6;        // the wheels-off bench test runs
constexpr uint8_t InVescJob = 1 << 7;      // a VESC settings write/read runs

// The control path's internals, with each SAMPLE. Every value is one the
// firmware already holds; nothing is computed for the log but sideFwdCut.
struct Internals
{
    uint32_t ms = 0;                        //  0 u32
    float pidAccL = 0, pidAccR = 0;         //  4 i16 x2  RPM smoother acceleration, RPM/s x10
    float pidRateL = 0, pidRateR = 0;       //  8 i16 x2  its filtered rate (D input), RPM/s x10
    float pidIntL = 0, pidIntR = 0;         // 12 i16 x2  its integral, RPM*s x100
    float speedLimit = 0, userMax = 0;      // 16 i16 x2  slewed speed cap / speed knob's cap, m/s x1000
    float filteredSpeed = 0, filteredTurn = 0, sideForward = 0; // 20 i16 x3  lean filter state, side-lean forward smoother, x10000
    float brakeShift = 0, launchShift = 0, lateralShift = 0;   // 26 i16 x3  compensation shifts in force, inches x1000
    float forwardLean = 0;                  // 32 i16  forward lean the command used (getForwardLeanInches), in x1000
    float sideFwdCut = NAN;                 // 34 i16  side-forward suppression taken off y, in x1000 (corner, no intent)
    float sideHeld = 0, sideResidual = 0;   // 36 i16 x2  its latch: side lean held, release residual, in x1000
    float reverseSteer = 0, rollingFraction = 0; // 40 i16 x2  x10000
    float bcSpeed = 0, bcAccel = 0;         // 44 i16 x2  braking estimator: mean wheel speed m/s, filtered accel m/s2, x1000
    float bcLateral = 0, bcLateralFiltered = 0; // 48 i16 x2  lateral accel, m/s2 x1000 (+ = toward the rider's left)
    float wheelAccL = 0, wheelAccR = 0;     // 52 i16 x2  each wheel's own accel, m/s2 x1000
    uint8_t flags = 0;                      // 56 u8   In* above
    uint8_t intentState = 0;                // 57 u8   lean_intent.h state (0 still, 1 drive, 2 hold)
    float throwX = NAN, throwY = NAN, corrX = NAN, corrY = NAN, held = NAN; // 58 i16 x5  intent estimator, in x1000
    float copTotal = 0;                     // 68 u16  CoP total force, gain-scaled counts
};

inline size_t encodeInternals(const Internals &s, uint8_t *out)
{
    out[0] = RecInternals;
    out[1] = static_cast<uint8_t>(InternalsSize);
    uint8_t *p = out + 2;
    put32(p, s.ms);
    struct F
    {
        float v, per;
    };
    const F f[] = {{s.pidAccL, 10},       {s.pidAccR, 10},     {s.pidRateL, 10},       {s.pidRateR, 10},
                   {s.pidIntL, 100},      {s.pidIntR, 100},    {s.speedLimit, 1000},   {s.userMax, 1000},
                   {s.filteredSpeed, 1e4f}, {s.filteredTurn, 1e4f}, {s.sideForward, 1e4f}, {s.brakeShift, 1000},
                   {s.launchShift, 1000}, {s.lateralShift, 1000}, {s.forwardLean, 1000}, {s.sideFwdCut, 1000},
                   {s.sideHeld, 1000},    {s.sideResidual, 1000}, {s.reverseSteer, 1e4f}, {s.rollingFraction, 1e4f},
                   {s.bcSpeed, 1000},     {s.bcAccel, 1000},   {s.bcLateral, 1000},    {s.bcLateralFiltered, 1000},
                   {s.wheelAccL, 1000},   {s.wheelAccR, 1000}};
    for (size_t i = 0; i < sizeof(f) / sizeof(f[0]); ++i)
        putScaled(p + 4 + 2 * i, f[i].v, f[i].per);
    p[56] = s.flags;
    p[57] = s.intentState;
    const float in[] = {s.throwX, s.throwY, s.corrX, s.corrY, s.held};
    for (size_t i = 0; i < 5; ++i)
        putScaled(p + 58 + 2 * i, in[i], 1000.0f);
    put16(p + 68, static_cast<uint16_t>(!(s.copTotal > 0.0f) ? 0 : s.copTotal >= 65535.0f ? 65535 : std::lround(s.copTotal)));
    return 2 + InternalsSize;
}

// One COMM_GET_IMU_DATA reply (vesc_decode.h VescImu). Fields the reply's mask
// leaves out are nan. Scales match the BMI160 as the VESC sets it up (+-16 g,
// +-2000 deg/s): one count is about one sensor step.
struct Imu
{
    uint32_t ms = 0;          //  0 u32  when the reply arrived
    uint8_t side = 0;         //  4 u8   bit 0: 0 left, 1 right; bit 1: this reply also fed the yaw estimate
    bool fed = false;
    uint8_t latencyMs = 255;  //  5 u8   request to reply (255 unknown)
    uint16_t mask = 0;        //  6 u16  the fields present (VESC_IMU_*)
    float rpy[3] = {};        //  8 i16 x3  roll, pitch, yaw, rad x10000 (the VESC's own attitude filter)
    float acc[3] = {};        // 14 i16 x3  g x2048
    float gyro[3] = {};       // 20 i16 x3  deg/s x16
    float mag[3] = {};        // 26 i16 x3  x100 (no magnetometer on a VESC 6: 0)
    float q[4] = {};          // 32 i16 x4  quaternion x30000
};

inline size_t encodeImu(const Imu &m, uint8_t *out)
{
    out[0] = RecImu;
    out[1] = static_cast<uint8_t>(ImuSize);
    uint8_t *p = out + 2;
    put32(p, m.ms);
    p[4] = static_cast<uint8_t>((m.side & 1) | (m.fed ? 2 : 0));
    p[5] = m.latencyMs;
    put16(p + 6, m.mask);
    const float *v[16] = {&m.rpy[0], &m.rpy[1], &m.rpy[2], &m.acc[0], &m.acc[1], &m.acc[2], &m.gyro[0], &m.gyro[1],
                          &m.gyro[2], &m.mag[0], &m.mag[1], &m.mag[2], &m.q[0],   &m.q[1],   &m.q[2],   &m.q[3]};
    for (int b = 0; b < 16; ++b)
    {
        const float per = b < 3 ? 10000.0f : b < 6 ? 2048.0f : b < 9 ? 16.0f : b < 12 ? 100.0f : 30000.0f;
        putScaled(p + 8 + 2 * b, (m.mask >> b) & 1 ? *v[b] : NAN, per);
    }
    return 2 + ImuSize;
}

// One COMM_GET_VALUES (from the fault poll) or COMM_GET_VALUES_SELECTIVE (the
// log's own poll) reply, its bytes exactly as the VESC sent them, command byte
// first (vesc_decode.h has the layout). `out` needs 2 + ValuesHead + ValuesRawMax.
inline size_t encodeValues(uint32_t ms, uint8_t side, bool selective, uint8_t latencyMs, const uint8_t *reply,
                           size_t length, uint8_t *out)
{
    if (length > ValuesRawMax)
        length = ValuesRawMax;
    out[0] = RecValues;
    out[1] = static_cast<uint8_t>(ValuesHead + length);
    uint8_t *p = out + 2;
    put32(p, ms);                                               // 0 u32
    p[4] = static_cast<uint8_t>((side & 1) | (selective ? 2 : 0)); // 4 u8  bit 0 side, bit 1 SELECTIVE
    p[5] = latencyMs;                                           // 5 u8  request to reply, ms (255 unknown)
    memcpy(p + 6, reply, length);                               // 6..   the reply
    return 2 + ValuesHead + length;
}

// One VESC's CAN status frames (STATUS_1..6) as last received.
struct VescFrames
{
    uint32_t ms = 0;            //  0 u32
    uint8_t side = 0;           //  4 u8   0 left, 1 right
    uint8_t age[6] = {255, 255, 255, 255, 255, 255}; //  5 u8 x6  ms since each type (254 = that or older, 255 = never)
    uint8_t raw[6][8] = {};     // 11 8 bytes x6  each type's payload as sent (big-endian, vesc_decode.h)
};

inline size_t encodeVescFrames(const VescFrames &v, uint8_t *out)
{
    out[0] = RecVescStatus;
    out[1] = static_cast<uint8_t>(VescStatusSize);
    uint8_t *p = out + 2;
    put32(p, v.ms);
    p[4] = v.side;
    memcpy(p + 5, v.age, 6);
    memcpy(p + 11, v.raw, 48);
    return 2 + VescStatusSize;
}

// TEENSY flags.
constexpr uint8_t TnSeated = 1 << 0;
constexpr uint8_t TnSafetyBrake = 1 << 1;
constexpr uint8_t TnBench = 1 << 2;
constexpr uint8_t TnBtDump = 1 << 3;  // a Bluetooth ride-log dump is running
constexpr uint8_t TnQuiet = 1 << 4;   // sdlog::quietMoment: the log runs at its quiet rates
constexpr uint8_t TnVescJob = 1 << 5;

// The Teensy itself.
struct Teensy
{
    uint32_t ms = 0;              //  0 u32
    uint32_t loops = 0;           //  4 u16  loop() passes since the previous TEENSY
    uint32_t loopMaxUs = 0;       //  6 u16  longest of them, us (start to start)
    uint32_t ctrlMinMs = 0, ctrlMaxMs = 0; //  8 u8 x2  control tick spacing since the previous TEENSY (0 0 = no tick)
    float cpuC = NAN;             // 10 i16  die temperature, C x10
    uint32_t canRx = 0;           // 12 u32  CAN frames read since boot
    uint32_t canTxFail = 0;       // 16 u32  command frames the CAN driver refused since boot
    uint8_t tec = 0, rec = 0;     // 20 u8 x2  CAN error counters
    uint16_t speedKnobRaw = 0, profileKnobRaw = 0; // 22 u16 x2  knob ADC counts
    uint8_t speedKnob = 0, profileKnob = 0; // 26 u8 x2  position 0-3 | settled << 4 | faulted << 5
    uint8_t buttons = 0;          // 28 u8   held now: bit 0 lean, 1 remote, 2 disarm, 3 cal
    uint8_t selected = 0;         // 29 u8   selected mode
    uint8_t pendingProfile = 0, activeProfile = 0; // 30 u8 x2  slot + 1 (0 none)
    float battery = 0;            // 32 u16  battery volts x100 (from the VESCs)
    uint16_t userWeight = 0;      // 34 u16
    uint32_t btBytes = 0, btDroppedLines = 0; // 36 u32 x2  Bluetooth since boot
    float regenA = NAN;           // 44 i16  regen limit in force, A x100
    uint8_t flags = 0;            // 46 u8   Tn* above
};

inline size_t encodeTeensy(const Teensy &t, uint8_t *out)
{
    out[0] = RecTeensy;
    out[1] = static_cast<uint8_t>(TeensySize);
    uint8_t *p = out + 2;
    const auto u16cap = [](uint32_t v) { return static_cast<uint16_t>(v > 65535 ? 65535 : v); };
    const auto u8cap = [](uint32_t v) { return static_cast<uint8_t>(v > 255 ? 255 : v); };
    put32(p, t.ms);
    put16(p + 4, u16cap(t.loops));
    put16(p + 6, u16cap(t.loopMaxUs));
    p[8] = u8cap(t.ctrlMinMs);
    p[9] = u8cap(t.ctrlMaxMs);
    putScaled(p + 10, t.cpuC, 10.0f);
    put32(p + 12, t.canRx);
    put32(p + 16, t.canTxFail);
    p[20] = t.tec;
    p[21] = t.rec;
    put16(p + 22, t.speedKnobRaw);
    put16(p + 24, t.profileKnobRaw);
    p[26] = t.speedKnob;
    p[27] = t.profileKnob;
    p[28] = t.buttons;
    p[29] = t.selected;
    p[30] = t.pendingProfile;
    p[31] = t.activeProfile;
    put16(p + 32, static_cast<uint16_t>(!(t.battery > 0.0f) ? 0 : t.battery >= 655.35f ? 65535 : std::lround(t.battery * 100.0f)));
    put16(p + 34, t.userWeight);
    put32(p + 36, t.btBytes);
    put32(p + 40, t.btDroppedLines);
    putScaled(p + 44, t.regenA, 100.0f);
    p[46] = t.flags;
    return 2 + TeensySize;
}

// Which telemetry lines are stored as text. The 20 Hz lines (DBG R, COP, M,
// BLC, SLIP) and the telemetry row are in the binary sample instead; the big
// once-a-second dumps (DBG VESC, VVAL, IO, SENSORS, CORNER, the settings dumps)
// would each cost as much as the events put together and are left out, and so
// is DBG BTN, which a noisy button line can send 20 times a second.
//
// rich (the all-data log, alldata.h, outside quiet moments): also the once-a-
// second state lines that no binary record carries: DBG SENSORS (calibration,
// floors, rails), DBG CORNER (neutral zone, reach boxes, empty-plate baseline),
// DBG IO (button-line glitch counters), DYNAMIC_GAINS, DBG VESCFW and DBG
// VESCPROBE. About 0.7 kB/s together. Still not DBG VCONF (the VESC configs as
// hex, kilobytes every few seconds, and fixed: tools/vesc_conf.py reads them
// live) nor DBG BTN (per pulse; DBG IO has its counters).
inline bool keepLine(const char *line, size_t length, bool rich = false)
{
    const auto starts = [line, length](const char *prefix) {
        const size_t n = strlen(prefix);
        return length >= n && memcmp(line, prefix, n) == 0;
    };
    if (length == 0 || line[0] == '\n')
        return false;
    if (rich && (starts("DBG SENSORS") || starts("DBG CORNER") || starts("DBG IO ") || starts("DYNAMIC_GAINS") ||
                 starts("DBG VESCFW ") || starts("DBG VESCPROBE ")))
        return true;
    if (starts("DBG "))
        return starts("DBG EVT ") || starts("DBG VFAULT ") || starts("DBG SYS ") || starts("DBG BATT ") ||
               starts("DBG SD ") || starts("DBG BOOT ") || starts("DBG REGEN ") || starts("DBG BENCH ") ||
               starts("DBG VWRITE ") || starts("DBG VAPPLY ") ||
               // Rider intent estimator, 20 Hz, about 1 kB/s; printed only with
               // common::LEAN_INTENT_ESTIMATOR on (lean_intent.h), so off it costs nothing.
               starts("DBG INT ") ||
               // Settings in force (Option A's DBG TUNE, at boot and on a profile
               // change, about 230 bytes) and Option B's bench sign check (a few
               // lines per bench run). Both are rare; added 2026-12-09 on
               // charles/options-integrated, because the option docs read them
               // from the SD log and they were not kept.
               starts("DBG TUNE ") || starts("DBG TQBENCH ") ||
               // The compensation values in force (settings_line.h): at boot, on
               // entering LEAN and after a change, about 150 bytes each.
               starts("DBG SET ");
    // Plain messages ("Mode: LEAN", "Knobs: ...", "Empty plate re-zeroed"): rare,
    // and written for people. Not the 1 Hz gains dump.
    return !starts("DYNAMIC_GAINS");
}

// Where the writer takes its sectors' records from.
class Source
{
public:
    // Bytes the next sectors will carry.
    virtual size_t pending() const = 0;
    // Moves the oldest whole records (as many as fit) into `payload`; returns the bytes.
    virtual size_t fill(uint8_t *payload, size_t capacity) = 0;

protected:
    ~Source() = default;
};

// The record store in RAM. Whole records in, whole records out; when a new
// record does not fit, the oldest are dropped until it does. Not thread-safe by
// itself: on the chair the control loop pushes and the card thread fills, each
// with interrupts off for the copy (sd_store.cpp LockedRing).
class Ring : public Source
{
public:
    Ring(uint8_t *storage, size_t capacity) : buf_(storage), cap_(capacity) {}

    // `record` is type, length, payload (size = 2 + length). False = not stored
    // (malformed, or larger than the whole buffer).
    bool push(const uint8_t *record, size_t size)
    {
        if (size < 2 || size != 2u + record[1] || size > cap_)
            return false;
        while (cap_ - used_ < size)
            dropOldest();
        const size_t first = size < cap_ - head_ ? size : cap_ - head_;
        memcpy(buf_ + head_, record, first);
        memcpy(buf_, record + first, size - first);
        head_ = (head_ + size) % cap_;
        used_ += size;
        if (used_ > peak_)
            peak_ = used_;
        return true;
    }

    // From now on use only the first `capacity` bytes (bt_log.h: with no card,
    // the rest then holds sectors). The records held are kept, moved to the
    // start through `scratch`; so they must fit it: false, unchanged, otherwise.
    bool shrink(size_t capacity, uint8_t *scratch, size_t scratchSize)
    {
        if (capacity > cap_ || capacity < RecordMax || used_ > scratchSize || used_ >= capacity)
            return false;
        const size_t first = used_ < cap_ - tail_ ? used_ : cap_ - tail_;
        memcpy(scratch, buf_ + tail_, first);
        memcpy(scratch + first, buf_, used_ - first);
        memcpy(buf_, scratch, used_);
        cap_ = capacity;
        tail_ = 0;
        head_ = used_;
        peak_ = used_;
        return true;
    }

    size_t used() const { return used_; }
    size_t capacity() const { return cap_; }
    // Bytes the next sectors will carry: the records, and a DROP record if one is owed.
    size_t pending() const override { return used_ + (dropOwed() ? DropRecordSize : 0); }
    uint32_t droppedRecords() const { return droppedRecords_; }
    uint32_t droppedBytes() const { return droppedBytes_; }
    // The most the buffer has held since the last call.
    size_t takePeak()
    {
        const size_t p = peak_;
        peak_ = used_;
        return p;
    }

    // Moves the oldest records into `payload`, as many whole ones as fit, and
    // returns the bytes written. If records were dropped since the last call, a
    // DROP record goes first: the gap is exactly there.
    size_t fill(uint8_t *payload, size_t capacity) override
    {
        size_t n = 0;
        if (dropOwed() && capacity >= DropRecordSize)
        {
            payload[0] = RecDrop;
            payload[1] = 8;
            put32(payload + 2, droppedRecords_);
            put32(payload + 6, droppedBytes_);
            reportedRecords_ = droppedRecords_;
            n = DropRecordSize;
        }
        while (used_)
        {
            const size_t size = 2u + buf_[(tail_ + 1) % cap_];
            if (n + size > capacity)
                break;
            const size_t first = size < cap_ - tail_ ? size : cap_ - tail_;
            memcpy(payload + n, buf_ + tail_, first);
            memcpy(payload + n + first, buf_, size - first);
            tail_ = (tail_ + size) % cap_;
            used_ -= size;
            n += size;
        }
        return n;
    }

private:
    static constexpr size_t DropRecordSize = 10;
    bool dropOwed() const { return droppedRecords_ != reportedRecords_; }
    void dropOldest()
    {
        const size_t size = 2u + buf_[(tail_ + 1) % cap_];
        tail_ = (tail_ + size) % cap_;
        used_ -= size;
        ++droppedRecords_;
        droppedBytes_ += size;
    }

    uint8_t *buf_;
    size_t cap_;
    size_t head_ = 0, tail_ = 0, used_ = 0, peak_ = 0;
    uint32_t droppedRecords_ = 0, droppedBytes_ = 0, reportedRecords_ = 0;
};

// ---------------------------------------------------------------- sectors
inline void buildFileHeader(uint8_t out[SectorSize], uint32_t buildStamp, uint32_t fileNumber, uint32_t bootNumber,
                            uint16_t part)
{
    memset(out, 0, SectorSize);
    memcpy(out, FileMagic, 8);
    put16(out + 8, FormatVersion);
    put16(out + 10, SectorSize);
    put32(out + 12, buildStamp);
    put32(out + 16, fileNumber);
    put32(out + 20, bootNumber);
    put16(out + 24, part);
    put16(out + 26, SampleSize);
    put32(out + SectorSize - 4, crc32(out, SectorSize - 4));
}

inline bool fileHeaderValid(const uint8_t sector[SectorSize], uint32_t fileNumber)
{
    return memcmp(sector, FileMagic, 8) == 0 && get16(sector + 10) == SectorSize && get32(sector + 16) == fileNumber &&
           get32(sector + SectorSize - 4) == crc32(sector, SectorSize - 4);
}

// The payload (already in place at out + SectorHeaderSize, `used` bytes) gets
// its header, zero padding and CRC.
inline void sealDataSector(uint8_t out[SectorSize], size_t used, uint32_t fileNumber, uint32_t index)
{
    put16(out, SectorMagic);
    put16(out + 2, static_cast<uint16_t>(used));
    put32(out + 4, fileNumber);
    put32(out + 8, index);
    memset(out + SectorHeaderSize + used, 0, PayloadMax - used);
    put32(out + SectorSize - 4, crc32(out, SectorSize - 4));
}

// Is this the file's sector number `index`, whole? Anything else is the end of
// the log: the rest of a pre-allocated file is whatever the card held before.
inline bool dataSectorValid(const uint8_t sector[SectorSize], uint32_t fileNumber, uint32_t index)
{
    return get16(sector) == SectorMagic && get16(sector + 2) <= PayloadMax && get32(sector + 4) == fileNumber &&
           get32(sector + 8) == index && get32(sector + SectorSize - 4) == crc32(sector, SectorSize - 4);
}

// ---------------------------------------------------------------- quiet moments
constexpr float StillRpm = 3.0f; // the same 3 RPM as the tuning store and the VESC writes

struct Motion
{
    bool disarmed = false;    // the mode is DISARM
    bool benchActive = false; // the bench test is spinning the motors (it runs in DISARM)
    bool safetyBrake = false; // the safety brake is holding the wheels
    bool freshL = false, freshR = false; // a STATUS_1 from that VESC within 200 ms
    float rpmL = 0, rpmR = 0; // measured wheel RPM
};

// DISARM, no bench run, the safety brake not holding, neither wheel turning (a
// VESC that is not reporting counts as stopped: logs are pulled with the
// chair's battery off, when both are silent). Since the card has its own
// thread this is no longer a safety rule, only a choice of moment:
//   - the laptop may list, fetch and delete files only then (a transfer uses
//     the card's time, and nobody pulls logs from a moving chair);
//   - a file that is nearly full is swapped for the next one then rather than
//     later (Logger: fewer file-system writes while riding).
// Sectors and commits are written in every mode, moving or not.
inline bool quietMoment(const Motion &m)
{
    const bool leftStopped = !m.freshL || std::fabs(m.rpmL) < StillRpm;
    const bool rightStopped = !m.freshR || std::fabs(m.rpmR) < StillRpm;
    return m.disarmed && !m.benchActive && !m.safetyBrake && leftStopped && rightStopped;
}
// The laptop may list, fetch or delete files.
inline bool mayTransfer(const Motion &m) { return quietMoment(m); }

// ---------------------------------------------------------------- the state
enum class State : uint8_t
{
    Starting,   // the card thread has not mounted a card yet (records already collect in RAM)
    Ready,      // logging
    Disabled,   // SD_LOG_ENABLED is false
    NoCard,     // no card, or it did not answer; tried again (Logger retry)
    BadFormat,  // a card, but no FAT/exFAT volume on it; tried again
    NoSpace,    // no room for a file even after deleting every old log; tried again
    WriteError, // a card call failed (write, commit, file work); the card is mounted again
    Stalled,    // the card said busy for BusyGiveUpMs; the card is mounted again
    Hung,       // a card call never came back; the thread was restarted (sd_store.cpp watchdog)
};

inline const char *stateName(State s)
{
    switch (s)
    {
    case State::Starting: return "starting";
    case State::Ready: return "ok";
    case State::Disabled: return "off";
    case State::NoCard: return "no-card";
    case State::BadFormat: return "bad-format";
    case State::NoSpace: return "no-space";
    case State::WriteError: return "write-error";
    case State::Stalled: return "stalled";
    case State::Hung: return "hung";
    }
    return "?";
}

// Records are collected unless logging is switched off: every other state is
// on its way back to writing, and the ring keeps the newest two minutes.
inline bool collecting(State s) { return s != State::Disabled; }

// ---------------------------------------------------------------- timing
// A part-filled sector goes out once nothing has gone out for this long (a full
// one goes at once: at 3.6 kB/s that is every 0.14 s).
constexpr uint32_t PartialMs = 250;
// The write stream is ended this often while there is something new, so the
// card puts what it holds into flash. With PartialMs: a power cut loses under
// 0.75 s on a card that keeps up.
constexpr uint32_t CommitMs = 500;
// A card call that takes this long is counted (DBG SD slow=). Not being busy,
// the card should take a sector in well under a millisecond.
constexpr uint32_t SlowUs = 2000;
// ...and this long, counted as a stall (DBG SD stall=). Only counted: the
// control loop does not wait for the card, so a slow card only costs RAM.
constexpr uint32_t StallUs = 100000;
// A card that says busy this long without a break is given up on and mounted
// again (st=stalled). The records wait in RAM meanwhile.
constexpr uint32_t BusyGiveUpMs = 5000;

// ---------------------------------------------------------------- the writer
// Sectors written since the last commit that are kept in RAM: if the card fails
// before the commit, they go again, first, into the next file (the card may
// have dropped them). The writer commits when this many are waiting, whatever
// the time, so it never has to drop one.
constexpr size_t HeldMax = 16;

// Decides the next sector or commit and builds the sector. The card thread
// (Logger, sd_logger.h) makes the call and reports back.
class Writer
{
public:
    enum class Step : uint8_t
    {
        None,
        Write,  // write sector() at index()
        Commit, // end the card's write stream so it puts what it holds into flash
    };

    // A new file: sectors 1..sectors-1 are free for data (0 is the file header).
    // Sectors the last file did not get committed go first.
    void begin(uint32_t fileNumber, uint32_t sectors)
    {
        file_ = fileNumber;
        sectors_ = sectors;
        index_ = 1;
        done_ = 0;
        rewritten_ += held_;
    }
    uint32_t fileNumber() const { return file_; }
    uint32_t sectors() const { return sectors_; }
    uint32_t index() const { return index_; }                    // the next sector to write
    uint32_t bytesInFile() const { return index_ * SectorSize; } // header and data written so far
    uint32_t sectorsWritten() const { return written_; }         // data sectors since boot
    bool full() const { return index_ >= sectors_; }
    // Sectors written to this file since the last commit.
    size_t uncommitted() const { return done_; }
    // Sectors kept from a file the card failed on, still to go into this one.
    size_t toRewrite() const { return held_ - done_; }
    uint32_t rewritten() const { return rewritten_; } // since boot
    uint32_t maxWriteUs() const { return maxUs_; }
    uint32_t slowWrites() const { return slow_; }
    uint32_t stalls() const { return stalls_; }
    uint32_t maxCommitUs() const { return maxCommitUs_; }
    uint32_t lastWriteMs() const { return lastWriteMs_; }

    Step next(uint32_t nowMs, bool cardBusy, const Source &source)
    {
        if (cardBusy || file_ == 0)
            return Step::None;
        // On time also while a backlog drains: the power may go any moment.
        if (done_ > 0 && done_ == held_ && (held_ == HeldMax || nowMs - firstHeldMs_ >= CommitMs))
            return Step::Commit;
        if (full())
            return Step::None;
        if (done_ < held_)
            return Step::Write; // a kept sector goes again
        const size_t pending = source.pending();
        if (pending >= PayloadMax)
            return Step::Write;
        if (pending == 0)
        {
            idleSince_ = nowMs;
            return Step::None;
        }
        return nowMs - idleSince_ >= PartialMs ? Step::Write : Step::None;
    }

    // The sector for Step::Write: a kept one, or the next records out of the source.
    const uint8_t *sector(Source &source)
    {
        if (done_ == held_)
        {
            used_[held_] = source.fill(sector_ + SectorHeaderSize, PayloadMax);
            memcpy(payload_[held_], sector_ + SectorHeaderSize, used_[held_]);
            ++held_;
        }
        else
            memcpy(sector_ + SectorHeaderSize, payload_[done_], used_[done_]);
        sealDataSector(sector_, used_[done_], file_, index_);
        return sector_;
    }

    void wrote(bool ok, uint32_t tookUs, uint32_t nowMs)
    {
        note(tookUs);
        if (!ok)
            return; // kept: it goes again into the next file (Logger mounts the card again)
        if (done_ == 0)
            firstHeldMs_ = nowMs; // the commit is due CommitMs after the first write since the last one
        ++done_;
        ++index_;
        ++written_;
        lastWriteMs_ = nowMs;
        idleSince_ = nowMs;
    }

    void committed(bool ok, uint32_t tookUs, uint32_t nowMs)
    {
        (void)nowMs;
        if (tookUs > maxCommitUs_)
            maxCommitUs_ = tookUs;
        if (tookUs >= StallUs)
            ++stalls_;
        if (ok)
            held_ = done_ = 0;
    }

private:
    void note(uint32_t tookUs)
    {
        if (tookUs > maxUs_)
            maxUs_ = tookUs;
        if (tookUs >= SlowUs)
            ++slow_;
        if (tookUs >= StallUs)
            ++stalls_;
    }

    uint32_t file_ = 0, sectors_ = 0, index_ = 0, written_ = 0, rewritten_ = 0;
    uint32_t lastWriteMs_ = 0, firstHeldMs_ = 0, idleSince_ = 0;
    uint32_t maxUs_ = 0, slow_ = 0, stalls_ = 0, maxCommitUs_ = 0;
    size_t held_ = 0, done_ = 0; // payloads kept / of those, written to this file
    size_t used_[HeldMax] = {};
    uint8_t payload_[HeldMax][PayloadMax] = {};
    alignas(4) uint8_t sector_[SectorSize] = {}; // the SDIO driver reads it as 32-bit words
};

// When to take a sample: on each new pair of STATUS_1 frames (the VESCs send
// them 50 times a second), but never closer than 10 ms; and after 25 ms without
// a pair, so a silent VESC still leaves 40 samples a second.
class SampleClock
{
public:
    static constexpr uint32_t MinGapMs = 10, MaxGapMs = 25;
    bool due(uint32_t nowMs, uint32_t framesL, uint32_t framesR)
    {
        const uint32_t gap = nowMs - lastMs_;
        const bool pair = framesL != seenL_ && framesR != seenR_;
        if (started_ && !(pair && gap >= MinGapMs) && gap < MaxGapMs)
            return false;
        started_ = true;
        lastMs_ = nowMs;
        seenL_ = framesL;
        seenR_ = framesR;
        return true;
    }

private:
    bool started_ = false;
    uint32_t lastMs_ = 0, seenL_ = 0, seenR_ = 0;
};

// ---------------------------------------------------------------- the USB commands
// Three commands, each one line on the USB serial port (never Bluetooth):
//     SD LS                    list the log files
//     SD GET <name> [offset]   send a file, from a byte offset (a multiple of 512)
//     SD RM <name>             delete a file
//     SD STOP                  give up the transfer in progress
// Replies are lines that start with "SD " among the ordinary telemetry lines
// (see sd_store.cpp). Anything else on the port is ignored: a line that does not
// start with "SD ", one that is too long, bytes that are not text.

// LEAN + 4 to 7 digits + .BIN, nothing else: the commands can reach log files only.
inline bool validName(const char *name)
{
    if (strncmp(name, "LEAN", 4) != 0)
        return false;
    size_t digits = 0;
    while (name[4 + digits] >= '0' && name[4 + digits] <= '9')
        ++digits;
    return digits >= 4 && digits <= 7 && strcmp(name + 4 + digits, ".BIN") == 0;
}

// The number in a valid name.
inline uint32_t fileNumberOf(const char *name)
{
    uint32_t n = 0;
    for (const char *p = name + 4; *p >= '0' && *p <= '9'; ++p)
        n = n * 10 + static_cast<uint32_t>(*p - '0');
    return n;
}

struct Command
{
    enum class Kind : uint8_t
    {
        None,
        List,
        Get,
        Remove,
        Stop,
        Bad, // began with "SD " but is not a command: answered with an error line
    };
    Kind kind = Kind::None;
    char name[16] = {};
    uint32_t offset = 0;
};

class CommandParser
{
public:
    // One byte from the port. Returns a command when a line ends.
    Command feed(char c)
    {
        Command none;
        if (c == '\r')
            return none;
        if (c != '\n')
        {
            if (length_ < sizeof(line_) - 1 && c >= 0x20 && c < 0x7F)
                line_[length_++] = c;
            else
                overflow_ = true; // too long, or not text: the whole line is thrown away
            return none;
        }
        line_[length_] = 0;
        const bool usable = !overflow_;
        const size_t length = length_;
        length_ = 0;
        overflow_ = false;
        return usable && length ? parse(line_) : none;
    }

private:
    static Command parse(const char *line)
    {
        Command c;
        if (strncmp(line, "SD ", 3) != 0)
            return c; // not ours
        c.kind = Command::Kind::Bad;
        const char *rest = line + 3;
        if (strcmp(rest, "LS") == 0)
            c.kind = Command::Kind::List;
        else if (strcmp(rest, "STOP") == 0)
            c.kind = Command::Kind::Stop;
        else if (strncmp(rest, "GET ", 4) == 0 || strncmp(rest, "RM ", 3) == 0)
        {
            const bool get = rest[0] == 'G';
            const char *p = rest + (get ? 4 : 3);
            size_t n = 0;
            while (p[n] && p[n] != ' ' && n < sizeof(c.name) - 1)
            {
                c.name[n] = p[n];
                ++n;
            }
            c.name[n] = 0;
            p += n;
            if (!validName(c.name))
                return c;
            uint32_t offset = 0;
            if (get && *p == ' ')
            {
                ++p;
                size_t digits = 0;
                while (*p >= '0' && *p <= '9' && digits < 10)
                {
                    offset = offset * 10 + static_cast<uint32_t>(*p - '0');
                    ++p;
                    ++digits;
                }
                if (digits == 0 || digits > 9)
                    return c;
            }
            if (*p != 0 || offset % SectorSize != 0)
                return c;
            c.offset = offset;
            c.kind = get ? Command::Kind::Get : Command::Kind::Remove;
        }
        return c;
    }

    char line_[48] = {};
    size_t length_ = 0;
    bool overflow_ = false;
};
} // namespace sdlog
