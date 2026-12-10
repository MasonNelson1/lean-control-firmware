#pragma once

// The ride log over Bluetooth (2026-12-09). LOG ONLY: nothing here reaches a
// motor command, a mode or a setting.
//
// Why: the SD card is not found on the chair (DBG SD st=no-card), and the live
// Bluetooth stream loses about a fifth of its lines (mostly the chair's own TX
// buffer: telemetry drops whole lines rather than block). So when there is no
// card, the SD logger's sectors are kept in RAM instead, and after a ride the
// laptop (tools/bt_pull.py) fetches them over Bluetooth, checked and asked for
// again until complete, and writes the same .BIN file the card would have held.
//
// The store (SectorStore): sealed 512-byte data sectors exactly as on the card
// (sd_log.h: magic, payload bytes, file number, index, CRC-32), file number
// RamFileNumber, index = a sequence number counting from 1 since power-on.
// When it is full the oldest sector is overwritten. Where it lives
// (sd_store.cpp begin()): the PSRAM chip if the Teensy has one (8 MB: about
// half an hour), else, only when no card answered at power-on, most of the SD
// logger's own RAM buffer plus a block of RAM1 (512 kB: about two minutes).
// A card that works keeps the card path exactly as it was: the store fills only
// while no card has ever been opened since power-on (sinkWanted).
//
// The sink (RamSink) is the card writer's timing without the card: a sector as
// soon as one is full, a part-filled one after PartialMs with nothing new. It
// runs in the card thread, which takes records out of the RAM buffer.
//
// The dump (Dump), in loop(): three commands in the configuration protocol
// (main.cpp, extension ids 0x50-0x52; Protocol.h), each answered by one reply:
//   0x50 INFO   -> u8 1 (layout), u8 store (StoreKind), u8 recording, u8 dumping,
//                  u8 quiet (DISARM and still), u32 BUILD_STAMP, u32 millis,
//                  u32 oldest, u32 next (one past the newest), u32 capacity (sectors),
//                  u32 records dropped since power-on (RAM buffer full)
//   0x51 DUMP   u32 from (0 = the oldest), u16 count
//               -> u8 DumpResult, u32 from, u32 end, u32 oldest, u32 next
//   0x52 STOP   -> u8 1 if a dump was running
//   0x53 FIND   u32 ms -> u32 seq (the sector holding that chair time: the newest
//                  whose first record is at or before it; the oldest if all are
//                  later), u32 its first ms, u32 oldest, u32 next,
//                  u32 the oldest's first ms, u32 the newest's first ms
//               (tools/bt_pull.py fetches only the time windows the team marked)
// A DUMP is accepted only in DISARM with no bench run (mayDump; 2026-12-09:
// stillness is not required any more, a nudged chair aborted a pull and DISARM
// drives no motor) and ends the moment that changes. While it runs the
// live telemetry is held off Bluetooth (it still goes to USB and into the log),
// and the sectors go out as text lines among the ordinary ones:
//   BTL <seq> <the 512-byte sector, base64>
//   BTL GONE <first> <last>        overwritten before they could be sent
//   BTL END <from> <sent> <why>    done | aborted (not quiet) | stopped | stalled | replaced
// A line goes out only when Serial1's TX buffer has room for all of it, at most
// two a loop pass: the loop never waits, and the UART (115200 baud, 11.5 kB/s)
// sets the pace, about 16 sectors (8 kB of log) a second. Each sector carries
// its own CRC and index, so the laptop checks every one and asks again for any
// that went missing on the radio.
//
// Pure logic, no Arduino. sd_store.cpp does the locking and the port. Tests:
// tests/native/bt_log_test.cpp; tools/tests/test_bt_pull.py for the laptop side.

#include "sd_log.h"

namespace btlog
{
using sdlog::SectorSize;

// Card log files are numbered from 1; the RAM store's sectors carry 0.
constexpr uint32_t RamFileNumber = 0;

// Configuration protocol extension ids (config::ExtensionBase is 0x40; the VESC
// commands use 0x40-0x4F).
constexpr uint8_t CmdInfo = 0x50;
constexpr uint8_t CmdDump = 0x51;
constexpr uint8_t CmdStop = 0x52;
constexpr uint8_t CmdFind = 0x53;
constexpr uint8_t CmdFirst = CmdInfo, CmdLast = CmdFind;

// When a dump may run: DISARM, and the bench test (which spins the motors in
// DISARM) not running. Wheels may turn: someone leaning on the chair must not
// abort a pull.
inline bool mayDump(const sdlog::Motion &m) { return m.disarmed && !m.benchActive; }
constexpr size_t ReplyMax = 48;

// Sectors one DUMP may ask for (about 15 s of radio).
constexpr uint32_t DumpMax = 256;
// A dump that has sent nothing for this long is ended (the port cannot be
// stuck, but nothing should be able to hold the telemetry off for good).
constexpr uint32_t DumpStallMs = 3000;

enum class StoreKind : uint8_t
{
    Off = 0, // no store: a card answered at power-on and there is no PSRAM
    Ram = 1, // RAM2 + RAM1
    Psram = 2,
};
inline const char *storeName(StoreKind k)
{
    return k == StoreKind::Psram ? "psram" : k == StoreKind::Ram ? "ram" : "off";
}

enum class DumpResult : uint8_t
{
    Started = 0,
    NotQuiet = 1, // not DISARM, or the wheels turn, or a bench run
    Off = 2,      // no store in this boot
    Malformed = 3,
};

// Should the RAM store take the records? Only while no card has been opened
// since power-on and the card is missing or unreadable: the card's own path,
// RAM buffer and timing are untouched whenever a card works.
inline bool sinkWanted(sdlog::State state, uint32_t cardOpens)
{
    return cardOpens == 0 && (state == sdlog::State::NoCard || state == sdlog::State::BadFormat);
}

// ---------------------------------------------------------------- the store
// Whole sectors in up to two blocks of memory, used as one ring. Not
// thread-safe by itself: on the chair the card thread pushes and loop() copies,
// each with interrupts off (sd_store.cpp).
class SectorStore
{
public:
    // `bytesA` and `bytesB` are rounded down to whole sectors. Empties the store.
    void attach(uint8_t *a, size_t bytesA, uint8_t *b = nullptr, size_t bytesB = 0)
    {
        a_ = a;
        b_ = b;
        countA_ = a ? static_cast<uint32_t>(bytesA / SectorSize) : 0;
        capacity_ = countA_ + (b ? static_cast<uint32_t>(bytesB / SectorSize) : 0);
        oldest_ = next_ = 1;
    }
    uint32_t capacity() const { return capacity_; }
    uint32_t oldest() const { return oldest_; } // the first sequence number held (== next() when empty)
    uint32_t next() const { return next_; }     // the number the next sector gets
    uint32_t held() const { return next_ - oldest_; }
    uint32_t overwritten() const { return oldest_ - 1; }

    // Adds a second block, keeping what is held. Only before the first
    // overwrite (the slots move otherwise) and only once.
    bool grow(uint8_t *b, size_t bytes)
    {
        if (!capacity_ || b_ || oldest_ != 1 || bytes < SectorSize)
            return false;
        b_ = b;
        capacity_ += static_cast<uint32_t>(bytes / SectorSize);
        return true;
    }

    // A sealed sector whose index is next(). False: no store.
    bool push(const uint8_t sector[SectorSize])
    {
        if (!capacity_)
            return false;
        if (held() == capacity_)
            ++oldest_;
        memcpy(slot(next_), sector, SectorSize);
        ++next_;
        return true;
    }

    // Sector `seq` in place, or nullptr if not held. Only with the store locked.
    const uint8_t *peek(uint32_t seq) const
    {
        return capacity_ && seq >= oldest_ && seq < next_ ? slot(seq) : nullptr;
    }

    // Copies sector `seq` out. False: not held (overwritten, or not yet written).
    bool copy(uint32_t seq, uint8_t out[SectorSize]) const
    {
        if (!capacity_ || seq < oldest_ || seq >= next_)
            return false;
        memcpy(out, slot(seq), SectorSize);
        return true;
    }

private:
    uint8_t *slot(uint32_t seq) const
    {
        const uint32_t i = (seq - 1) % capacity_;
        return i < countA_ ? a_ + static_cast<size_t>(i) * SectorSize
                           : b_ + static_cast<size_t>(i - countA_) * SectorSize;
    }

    uint8_t *a_ = nullptr, *b_ = nullptr;
    uint32_t countA_ = 0, capacity_ = 0, oldest_ = 1, next_ = 1;
};

// ---------------------------------------------------------------- time to sector
// The chair time (millis) of the first sample or text record in a sealed
// sector. False: none (a sector of only a DROP record).
inline bool firstMs(const uint8_t *sector, uint32_t &ms)
{
    const size_t used = sdlog::get16(sector + 2);
    const uint8_t *p = sector + sdlog::SectorHeaderSize;
    for (size_t at = 0; at + 2 <= used && p[at] != sdlog::RecPad; at += 2u + p[at + 1])
        if ((p[at] == sdlog::RecSample || p[at] == sdlog::RecText) && p[at + 1] >= 4 && at + 6 <= used)
        {
            ms = sdlog::get32(p + at + 2);
            return true;
        }
    return false;
}

// The sector holding chair time `ms`: the newest held one whose first record is
// at or before it (records go in in time order), the oldest if all are later;
// next() when the store is empty. A binary search, about ten peeks. Only with
// the store locked.
inline uint32_t findSector(const SectorStore &s, uint32_t ms)
{
    if (!s.held())
        return s.next();
    uint32_t lo = s.oldest(), hi = s.next();
    while (hi - lo > 1)
    {
        const uint32_t mid = lo + (hi - lo) / 2;
        uint32_t at = 0;
        if (!firstMs(s.peek(mid), at) || at <= ms)
            lo = mid;
        else
            hi = mid;
    }
    return lo;
}

// ---------------------------------------------------------------- turning it on
// The store is turned on the first time it is wanted (sinkWanted), not at
// power-on. 2026-12-09, first build on the chair: begin() decided at power-on
// and the store never came on (DBG SD bt=off:0/0 with st=no-card): by then the
// record ring could not give up its tail, or the card had not failed yet.
//   PSRAM: all of it at once.
//   Otherwise: the RAM1 block at once; the sink then drains the record ring into
//   it, and once the ring holds no more than ShrinkMax bytes it keeps only its
//   first `keep` bytes and the rest joins the store. If the RAM1 block wraps
//   first (the ring held more than it), the store stays at the RAM1 block.
// The card thread calls step() before each sink step, with interrupts off (the
// ring and the store are shared with loop()); it costs a few compares except
// the once it moves at most ShrinkMax bytes.
class Activation
{
public:
    static constexpr size_t ShrinkMax = 2048;

    void configure(uint8_t *psram, size_t psramBytes, uint8_t *ram1, size_t ram1Bytes, uint8_t *ring,
                   size_t ringBytes, size_t keep)
    {
        psram_ = psram;
        psramBytes_ = psramBytes;
        ram1_ = ram1;
        ram1Bytes_ = ram1Bytes;
        ring_ = ring;
        ringBytes_ = ringBytes;
        keep_ = keep;
    }
    StoreKind kind() const { return kind_; }
    bool settled() const { return done_; }

    void step(bool wanted, sdlog::Ring &ring, SectorStore &store)
    {
        if (done_)
            return;
        if (kind_ == StoreKind::Off)
        {
            if (!wanted)
                return;
            if (psram_ && psramBytes_ >= SectorSize)
            {
                store.attach(psram_, psramBytes_);
                kind_ = StoreKind::Psram;
                done_ = true;
            }
            else if (ram1_ && ram1Bytes_ >= SectorSize)
            {
                store.attach(ram1_, ram1Bytes_);
                kind_ = StoreKind::Ram;
                done_ = !ring_ || ringBytes_ <= keep_;
            }
            else
                done_ = true;
            return;
        }
        if (store.overwritten() > 0)
        {
            done_ = true; // the RAM1 block wrapped before the ring drained: it stays that size
            return;
        }
        if (ring.used() > ShrinkMax || !ring.shrink(keep_, scratch_, sizeof(scratch_)))
            return;
        store.grow(ring_ + keep_, ringBytes_ - keep_);
        done_ = true;
    }

private:
    uint8_t *psram_ = nullptr, *ram1_ = nullptr, *ring_ = nullptr;
    size_t psramBytes_ = 0, ram1Bytes_ = 0, ringBytes_ = 0, keep_ = 0;
    StoreKind kind_ = StoreKind::Off;
    bool done_ = false;
    uint8_t scratch_[ShrinkMax] = {};
};

// ---------------------------------------------------------------- the sink
// Builds the next sector from the record buffer when one is due: full, or part
// filled after sdlog::PartialMs with nothing new (the card writer's rule).
class RamSink
{
public:
    // True: `out` holds a sealed sector with index `seq`.
    bool build(uint32_t nowMs, sdlog::Source &source, uint32_t seq, uint8_t out[SectorSize])
    {
        const size_t pending = source.pending();
        if (pending == 0)
        {
            idleSince_ = nowMs;
            return false;
        }
        if (pending < sdlog::PayloadMax && nowMs - idleSince_ < sdlog::PartialMs)
            return false;
        const size_t used = source.fill(out + sdlog::SectorHeaderSize, sdlog::PayloadMax);
        if (used == 0)
            return false;
        sdlog::sealDataSector(out, used, RamFileNumber, seq);
        idleSince_ = nowMs;
        return true;
    }

private:
    uint32_t idleSince_ = 0;
};

// ---------------------------------------------------------------- the lines
constexpr size_t Base64Size = (SectorSize + 2) / 3 * 4; // 684
// "BTL " + up to 10 digits + " " + base64 + "\n"
constexpr size_t LineMax = 4 + 10 + 1 + Base64Size + 1;
constexpr size_t ShortLineMax = 64; // GONE and END lines

inline size_t base64(const uint8_t *data, size_t length, char *out)
{
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t n = 0;
    for (size_t i = 0; i < length; i += 3)
    {
        const uint32_t b0 = data[i], b1 = i + 1 < length ? data[i + 1] : 0, b2 = i + 2 < length ? data[i + 2] : 0;
        const uint32_t v = (b0 << 16) | (b1 << 8) | b2;
        out[n++] = digits[(v >> 18) & 63];
        out[n++] = digits[(v >> 12) & 63];
        out[n++] = i + 1 < length ? digits[(v >> 6) & 63] : '=';
        out[n++] = i + 2 < length ? digits[v & 63] : '=';
    }
    return n;
}

inline size_t appendNumber(char *out, uint32_t value)
{
    char digits[10];
    size_t n = 0;
    do
    {
        digits[n++] = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value);
    for (size_t i = 0; i < n; ++i)
        out[i] = digits[n - 1 - i];
    return n;
}

inline size_t appendText(char *out, const char *text)
{
    const size_t n = strlen(text);
    memcpy(out, text, n);
    return n;
}

// "BTL <seq> <base64>\n". `out` needs LineMax bytes.
inline size_t sectorLine(uint32_t seq, const uint8_t sector[SectorSize], char *out)
{
    size_t n = appendText(out, "BTL ");
    n += appendNumber(out + n, seq);
    out[n++] = ' ';
    n += base64(sector, SectorSize, out + n);
    out[n++] = '\n';
    return n;
}

// "BTL GONE <first> <last>\n". `out` needs ShortLineMax bytes.
inline size_t goneLine(uint32_t first, uint32_t last, char *out)
{
    size_t n = appendText(out, "BTL GONE ");
    n += appendNumber(out + n, first);
    out[n++] = ' ';
    n += appendNumber(out + n, last);
    out[n++] = '\n';
    return n;
}

// "BTL END <from> <sent> <why>\n". `out` needs ShortLineMax bytes.
inline size_t endLine(uint32_t from, uint32_t sent, const char *why, char *out)
{
    size_t n = appendText(out, "BTL END ");
    n += appendNumber(out + n, from);
    out[n++] = ' ';
    n += appendNumber(out + n, sent);
    out[n++] = ' ';
    n += appendText(out + n, why);
    out[n++] = '\n';
    return n;
}

// ---------------------------------------------------------------- the dump
// Which line goes next. The caller checks the port has room, sends it, and
// reports back (sentSector, skipGone, finish).
class Dump
{
public:
    enum class Kind : uint8_t
    {
        None,
        Sector, // send sector `seq`
        Gone,   // send GONE seq..last, then skipGone()
        End,    // send END with `why`, then finish()
    };
    struct Action
    {
        Kind kind = Kind::None;
        uint32_t seq = 0, last = 0;
        const char *why = "";
    };

    // A new dump replaces one still running (its END says "replaced" first).
    // `from` 0 = the oldest held. Only what is held now is sent: a sector
    // written meanwhile waits for the next DUMP.
    void start(uint32_t from, uint32_t count, uint32_t oldest, uint32_t next, uint32_t nowMs)
    {
        replaced_ = active_;
        replacedFrom_ = from_;
        replacedSent_ = sent_;
        from_ = from == 0 ? oldest : from;
        if (count > DumpMax)
            count = DumpMax;
        end_ = from_ >= next ? from_ : (next - from_ < count ? next : from_ + count);
        at_ = from_;
        sent_ = 0;
        active_ = true;
        stopped_ = false;
        progressMs_ = nowMs;
    }
    void stop() { stopped_ = active_; }
    bool active() const { return active_ || replaced_; }
    uint32_t from() const { return from_; }
    uint32_t end() const { return end_; }

    Action poll(uint32_t oldest, bool quiet, uint32_t nowMs) const
    {
        Action a;
        if (replaced_)
        {
            a.kind = Kind::End;
            a.seq = replacedFrom_;
            a.last = replacedSent_;
            a.why = "replaced";
            return a;
        }
        if (!active_)
            return a;
        a.seq = from_;
        a.last = sent_;
        a.kind = Kind::End;
        if (stopped_)
            a.why = "stopped";
        else if (!quiet)
            a.why = "aborted";
        else if (at_ >= end_)
            a.why = "done";
        else if (nowMs - progressMs_ > DumpStallMs)
            a.why = "stalled";
        else if (at_ < oldest)
        {
            a.kind = Kind::Gone;
            a.seq = at_;
            a.last = (oldest < end_ ? oldest : end_) - 1;
        }
        else
        {
            a.kind = Kind::Sector;
            a.seq = at_;
        }
        return a;
    }

    void sentSector(uint32_t nowMs)
    {
        ++at_;
        ++sent_;
        progressMs_ = nowMs;
    }
    void skipGone(uint32_t last, uint32_t nowMs)
    {
        at_ = last + 1;
        progressMs_ = nowMs;
    }
    // After an END line: the replaced dump's, or this one's.
    void finish()
    {
        if (replaced_)
            replaced_ = false;
        else
            active_ = false;
    }

private:
    bool active_ = false, stopped_ = false, replaced_ = false;
    uint32_t from_ = 0, end_ = 0, at_ = 0, sent_ = 0, progressMs_ = 0;
    uint32_t replacedFrom_ = 0, replacedSent_ = 0;
};

// ---------------------------------------------------------------- the replies
struct Info
{
    StoreKind store = StoreKind::Off;
    bool recording = false, dumping = false, quiet = false;
    uint32_t stamp = 0, nowMs = 0, oldest = 1, next = 1, capacity = 0, droppedRecords = 0;
};

inline size_t infoReply(const Info &i, uint8_t *out)
{
    out[0] = 1;
    out[1] = static_cast<uint8_t>(i.store);
    out[2] = i.recording;
    out[3] = i.dumping;
    out[4] = i.quiet;
    const uint32_t v[] = {i.stamp, i.nowMs, i.oldest, i.next, i.capacity, i.droppedRecords};
    for (size_t k = 0; k < 6; ++k)
        sdlog::put32(out + 5 + 4 * k, v[k]);
    return 5 + 4 * 6;
}

inline size_t dumpReply(DumpResult r, uint32_t from, uint32_t end, uint32_t oldest, uint32_t next, uint8_t *out)
{
    out[0] = static_cast<uint8_t>(r);
    const uint32_t v[] = {from, end, oldest, next};
    for (size_t k = 0; k < 4; ++k)
        sdlog::put32(out + 1 + 4 * k, v[k]);
    return 1 + 4 * 4;
}

inline size_t findReply(uint32_t seq, uint32_t seqMs, uint32_t oldest, uint32_t next, uint32_t oldestMs,
                        uint32_t newestMs, uint8_t *out)
{
    const uint32_t v[] = {seq, seqMs, oldest, next, oldestMs, newestMs};
    for (size_t k = 0; k < 6; ++k)
        sdlog::put32(out + 4 * k, v[k]);
    return 4 * 6;
}

// A DUMP body: u32 from, u16 count. False when malformed.
inline bool parseDump(const uint8_t *body, size_t size, uint32_t &from, uint32_t &count)
{
    if (size != 6)
        return false;
    from = sdlog::get32(body);
    count = sdlog::get16(body + 4);
    return count > 0;
}
} // namespace btlog
