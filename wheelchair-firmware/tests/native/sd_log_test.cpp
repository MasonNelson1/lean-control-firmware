// SD card ride log (src/sd_log.h): the record and sector format, the RAM buffer
// with drop-oldest, the quiet-moment rule, the sector writer (commits, sectors
// kept for a retry), the sample clock and the USB command parser. Pure logic;
// no card, no hardware. The card thread's logic: sd_logger_test.cpp.
#include "sd_log.h"
#include <cstring>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace sdlog;
static int passed = 0, failed = 0;
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(std::string(#condition) + " line " + std::to_string(__LINE__)); } while (false)
static void test(const std::string &name, const std::function<void()> &body)
{
    try { body(); ++passed; std::cout << "PASS " << name << '\n'; }
    catch (const std::exception &error) { ++failed; std::cout << "FAIL " << name << " -- " << error.what() << '\n'; }
}

static int16_t i16(const uint8_t *p) { return static_cast<int16_t>(get16(p)); }

// A text record whose text is `size - 6` copies of `fill`.
static std::vector<uint8_t> textRecord(size_t size, char fill, uint32_t ms = 0)
{
    std::vector<uint8_t> out(RecordMax);
    const std::string text(size - 6, fill);
    out.resize(encodeText(ms, text.data(), text.size(), out.data()));
    return out;
}

// What a reader does with one sector's payload: whole records until padding.
static std::vector<std::vector<uint8_t>> records(const uint8_t *payload, size_t used)
{
    std::vector<std::vector<uint8_t>> out;
    size_t at = 0;
    while (at + 2 <= used && payload[at] != RecPad)
    {
        const size_t size = 2u + payload[at + 1];
        if (at + size > used)
            throw std::runtime_error("record crosses the end of the payload");
        out.emplace_back(payload + at, payload + at + size);
        at += size;
    }
    return out;
}

static void format()
{
    test("crc32 is zlib's", [] {
        const char *text = "123456789";
        CHECK(crc32(reinterpret_cast<const uint8_t *>(text), 9) == 0xCBF43926u);
        // In two pieces, as the file transfer does it.
        const uint32_t first = crc32(reinterpret_cast<const uint8_t *>(text), 4);
        CHECK(crc32(reinterpret_cast<const uint8_t *>(text) + 4, 5, first) == 0xCBF43926u);
        CHECK(crc32(nullptr, 0) == 0);
    });

    test("sample: every field at its offset and scale", [] {
        Sample s;
        s.ms = 0x01020304;
        s.mode = 2;
        s.flags = FlagGuardR | FlagSeated;
        s.ageL = 7;
        s.ageR = 9000; // stops at 255
        s.speed = 0.5f;
        s.turn = -0.25f;
        s.targetL = 100.25f;
        s.targetR = -100.25f;
        s.sentL = 99.5f;
        s.sentR = -98.5f;
        s.rpmL = 97.01f;
        s.rpmR = -96.0f;
        s.motorL = 12.34f;
        s.motorR = -30.0f;
        s.batteryL = -8.5f;
        s.batteryR = 4.0f;
        s.vinL = 52.31f;
        s.vinR = 4.8f;
        s.dutyL = 0.95f;
        s.dutyR = -0.5f;
        s.copX = 0.123f;
        s.copY = -1.5f;
        s.copDx = 0.02f;
        s.copDy = NAN;
        s.raw[0] = 372;
        s.raw[1] = 800;
        s.raw[2] = 4095;
        s.raw[3] = 1;
        s.yawL = 1.4f;
        s.yawR = NAN;
        s.pivot = 1.0f;
        s.brakeLevel = 0.5f;
        uint8_t r[2 + SampleSize];
        CHECK(encodeSample(s, r) == 64);
        CHECK(r[0] == RecSample && r[1] == 62);
        const uint8_t *p = r + 2;
        CHECK(get32(p) == 0x01020304 && p[0] == 0x04); // little-endian
        CHECK(p[4] == 2 && p[5] == (FlagGuardR | FlagSeated) && p[6] == 7 && p[7] == 255);
        CHECK(i16(p + 8) == 5000 && i16(p + 10) == -2500);
        CHECK(i16(p + 12) == 10025 && i16(p + 14) == -10025 && i16(p + 16) == 9950 && i16(p + 18) == -9850);
        CHECK(i16(p + 20) == 9701 && i16(p + 22) == -9600);
        CHECK(i16(p + 24) == 1234 && i16(p + 26) == -3000 && i16(p + 28) == -850 && i16(p + 30) == 400);
        CHECK(get16(p + 32) == 5231 && get16(p + 34) == 480);
        CHECK(i16(p + 36) == 9500 && i16(p + 38) == -5000);
        CHECK(i16(p + 40) == 123 && i16(p + 42) == -1500 && i16(p + 44) == 20 && i16(p + 46) == NanI16);
        CHECK(get16(p + 48) == 372 && get16(p + 50) == 800 && get16(p + 52) == 4095 && get16(p + 54) == 1);
        CHECK(i16(p + 56) == 1400 && i16(p + 58) == NanI16);
        CHECK(p[60] == 255 && p[61] == 128);
    });

    test("sample: out of range sticks at the end, never wraps, never reads as nan", [] {
        Sample s;
        s.targetL = 5000.0f;
        s.targetR = -5000.0f;
        s.vinL = 1000.0f;
        s.vinR = -3.0f;
        s.pivot = 7.0f;
        s.brakeLevel = -1.0f;
        uint8_t r[2 + SampleSize];
        encodeSample(s, r);
        const uint8_t *p = r + 2;
        CHECK(i16(p + 12) == 32767 && i16(p + 14) == -32767);
        CHECK(get16(p + 32) == 65535 && get16(p + 34) == 0);
        CHECK(p[60] == 255 && p[61] == 0);
    });

    test("text: millis first, newline gone, cut at 251 characters", [] {
        uint8_t r[RecordMax];
        const char *line = "DBG EVT 1234 mode LEAN sel=LEAN why=selected\n";
        const size_t n = encodeText(1234, line, strlen(line), r);
        CHECK(r[0] == RecText && n == 2u + r[1] && get32(r + 2) == 1234);
        CHECK(std::string(reinterpret_cast<char *>(r + 6), n - 6) == "DBG EVT 1234 mode LEAN sel=LEAN why=selected");
        const std::string longLine(400, 'x');
        CHECK(encodeText(1, longLine.data(), longLine.size(), r) == RecordMax && r[1] == 255);
    });

    test("which lines are kept as text", [] {
        const auto keep = [](const char *l) { return keepLine(l, strlen(l)); };
        CHECK(keep("DBG EVT 5 stop-guard L on meas=9.0 cmd=0.0 n=1\n"));
        CHECK(keep("DBG VFAULT id=2 code=1 name=OVER_VOLTAGE\n") && keep("DBG SYS up=3 loops=1\n"));
        CHECK(keep("DBG BATT 1000 lim=8.5\n") && keep("DBG BOOT stamp=0badf00d new=0 up=5\n") && keep("DBG SD 1 st=ok\n"));
        CHECK(keep("Mode: LEAN\n") && keep("Empty plate re-zeroed\n"));
        CHECK(keep("DBG INT 1 1 0.00 0.30 0.10 -0.20 0.00\n")); // intent estimator (only printed when it is on)
        CHECK(keep("DBG TUNE 1 why=boot rung=-1 gen=5\n") && keep("DBG TQBENCH 1 pos ok=1\n")); // settings, Option B bench
        CHECK(keep("DBG SET 1 why=boot b=0.200 bf=0.00 l=0.200 t=0.235 d=0\n"));                // compensation in force
        // In the binary sample instead, or too big for what they add.
        CHECK(!keep("DBG R 1 372 372 372 372\n") && !keep("DBG M 1 0.0\n") && !keep("DBG COP 1 0 0 0 0 0\n"));
        CHECK(!keep("DBG SLIP 1 0\n") && !keep("DBG BLC 1 0\n") && !keep("DBG VESC id=2\n") && !keep("DBG VVAL id=2\n"));
        CHECK(!keep("DBG BTN 1 src=cal\n") && !keep("DBG IO spd=1\n") && !keep("DBG VCONF id=2\n"));
        CHECK(!keep("DYNAMIC_GAINS 1 1 1 1\n") && !keep("") && !keep("\n"));
        CHECK(!keep("DBG EVT")); // a prefix needs its space: this is not a whole line
    });

    test("sectors: header, CRC, and what counts as this file's next sector", [] {
        uint8_t h[SectorSize];
        buildFileHeader(h, 0x0BADF00D, 12, 11, 1);
        CHECK(memcmp(h, "LEANSDL1", 8) == 0 && get16(h + 8) == 1 && get16(h + 10) == 512);
        CHECK(get32(h + 12) == 0x0BADF00D && get32(h + 16) == 12 && get32(h + 20) == 11 && get16(h + 24) == 1);
        CHECK(get16(h + 26) == SampleSize);
        CHECK(fileHeaderValid(h, 12) && !fileHeaderValid(h, 13));
        h[100] ^= 1;
        CHECK(!fileHeaderValid(h, 12));

        uint8_t s[SectorSize];
        memset(s, 0xEE, sizeof(s)); // what a pre-allocated file holds: anything
        const std::vector<uint8_t> r = textRecord(40, 'a');
        memcpy(s + SectorHeaderSize, r.data(), r.size());
        sealDataSector(s, r.size(), 12, 7);
        CHECK(get16(s) == 0x4453 && s[0] == 'S' && s[1] == 'D' && get16(s + 2) == 40);
        CHECK(s[SectorHeaderSize + 40] == 0 && s[SectorSize - 5] == 0); // the rest is zeroed
        CHECK(dataSectorValid(s, 12, 7));
        CHECK(!dataSectorValid(s, 12, 8)); // an older write left at this place
        CHECK(!dataSectorValid(s, 13, 7)); // another file's sector
        s[300] ^= 0x10;                    // a write the power cut short
        CHECK(!dataSectorValid(s, 12, 7));
        uint8_t blank[SectorSize] = {};
        CHECK(!dataSectorValid(blank, 0, 0));
    });
}

static void ringBuffer()
{
    test("ring: records come out whole, in order, across the wrap", [] {
        std::vector<uint8_t> storage(1000);
        Ring ring(storage.data(), storage.size());
        std::vector<std::vector<uint8_t>> in, out;
        uint8_t payload[PayloadMax];
        for (int round = 0; round < 200; ++round)
        {
            const auto r = textRecord(10 + (round * 37) % 240, static_cast<char>('a' + round % 26), round);
            CHECK(ring.push(r.data(), r.size()));
            in.push_back(r);
            if (ring.used() > 500)
                for (const auto &got : records(payload, ring.fill(payload, PayloadMax)))
                    out.push_back(got);
        }
        while (ring.used())
            for (const auto &got : records(payload, ring.fill(payload, PayloadMax)))
                out.push_back(got);
        CHECK(ring.droppedRecords() == 0 && in == out);
    });

    test("ring: full -> the oldest go, counted, and the gap is marked where it is", [] {
        std::vector<uint8_t> storage(256);
        Ring ring(storage.data(), storage.size());
        for (int i = 0; i < 4; ++i)
        {
            const auto r = textRecord(64, static_cast<char>('0' + i), i);
            CHECK(ring.push(r.data(), r.size()));
        }
        CHECK(ring.used() == 256 && ring.droppedRecords() == 0 && ring.pending() == 256);
        // One more 64-byte record: exactly the oldest goes.
        auto r = textRecord(64, '4', 4);
        CHECK(ring.push(r.data(), r.size()));
        CHECK(ring.used() == 256 && ring.droppedRecords() == 1 && ring.droppedBytes() == 64);
        // A 100-byte one needs two more out.
        r = textRecord(100, '5', 5);
        CHECK(ring.push(r.data(), r.size()));
        CHECK(ring.droppedRecords() == 3 && ring.droppedBytes() == 192 && ring.used() == 228);
        CHECK(ring.pending() == 238); // the DROP record is owed

        uint8_t payload[PayloadMax];
        const auto out = records(payload, ring.fill(payload, PayloadMax));
        CHECK(out.size() == 4);
        CHECK(out[0][0] == RecDrop && out[0][1] == 8 && get32(out[0].data() + 2) == 3 && get32(out[0].data() + 6) == 192);
        CHECK(get32(out[1].data() + 2) == 3 && get32(out[2].data() + 2) == 4 && get32(out[3].data() + 2) == 5);
        // Reported once; the totals stay.
        r = textRecord(64, '6', 6);
        ring.push(r.data(), r.size());
        CHECK(records(payload, ring.fill(payload, PayloadMax)).size() == 1);
        CHECK(ring.droppedRecords() == 3 && ring.used() == 0 && ring.pending() == 0);
    });

    test("ring: a record that cannot be one is refused, nothing is lost for it", [] {
        std::vector<uint8_t> storage(100);
        Ring ring(storage.data(), storage.size());
        const auto ok = textRecord(50, 'a');
        CHECK(ring.push(ok.data(), ok.size()));
        const auto big = textRecord(200, 'b');
        CHECK(!ring.push(big.data(), big.size()));       // larger than the whole buffer
        CHECK(!ring.push(ok.data(), ok.size() - 1));     // length byte disagrees
        CHECK(!ring.push(ok.data(), 1));
        CHECK(ring.used() == 50 && ring.droppedRecords() == 0);
    });

    test("ring: a sector takes only whole records", [] {
        std::vector<uint8_t> storage(2000);
        Ring ring(storage.data(), storage.size());
        for (int i = 0; i < 8; ++i)
        {
            const auto r = textRecord(100, 'a', i);
            ring.push(r.data(), r.size());
        }
        uint8_t payload[PayloadMax];
        CHECK(ring.fill(payload, PayloadMax) == 400); // four fit in 496, the fifth waits
        CHECK(ring.used() == 400);
        CHECK(ring.takePeak() == 800 && ring.takePeak() == 400);
    });

    test("the buffer the firmware has holds about two minutes of driving", [] {
        // 50 samples a second plus the text lines kept (measured sizes of DBG SYS,
        // BATT and SD, and a DBG BOOT every 5 s), each with its 6-byte record head.
        const double perSecond = 50.0 * (2 + SampleSize) + (175 + 6) + (115 + 6) + (130 + 6) + (40 + 6) / 5.0;
        const double seconds = 448.0 * 1024 / perSecond;
        std::cout << "  " << perSecond << " bytes/s in RAM, 448 kB holds " << seconds << " s\n";
        CHECK(perSecond < 3700.0 && seconds > 120.0);
    });
}

static void gates()
{
    test("a quiet moment: DISARM, wheels stopped, nothing braking them", [] {
        Motion m;
        m.freshL = m.freshR = true;
        CHECK(!quietMoment(m)); // LEAN (or REMOTE, ASSIST) at a dead stop: no
        m.freshL = m.freshR = false;
        CHECK(!quietMoment(m)); // ...nor with the VESCs silent
        m.freshL = m.freshR = true;
        m.disarmed = true;
        m.rpmL = 1.0f;
        m.rpmR = -2.9f;
        CHECK(quietMoment(m)); // DISARM, standing
        m.rpmR = -3.0f;
        CHECK(!quietMoment(m)); // DISARM, one wheel still turning: the chair is coasting
        m.rpmR = 0.0f;
        m.rpmL = 80.0f;
        CHECK(!quietMoment(m));
        m.freshL = false;
        CHECK(quietMoment(m)); // a VESC that is silent cannot brake: battery off, USB power
        m.freshL = true;
        m.rpmL = 0.0f;
        m.safetyBrake = true;
        CHECK(!quietMoment(m));
        m.safetyBrake = false;
        m.benchActive = true;
        CHECK(!quietMoment(m));
        m.benchActive = false;
        CHECK(quietMoment(m));
        // The laptop's transfers follow the same rule.
        for (int bits = 0; bits < 128; ++bits)
        {
            Motion x;
            x.disarmed = bits & 1;
            x.benchActive = bits & 2;
            x.safetyBrake = bits & 4;
            x.freshL = bits & 8;
            x.freshR = bits & 16;
            x.rpmL = bits & 32 ? 40.0f : 0.5f;
            x.rpmR = bits & 64 ? -40.0f : -0.5f;
            CHECK(quietMoment(x) == mayTransfer(x));
            if (!x.disarmed)
                CHECK(!mayTransfer(x));
        }
    });

    test("states: every one has a name, and only 'off' stops collecting", [] {
        for (State s : {State::Starting, State::Ready, State::NoCard, State::BadFormat, State::NoSpace,
                        State::WriteError, State::Stalled, State::Hung})
            CHECK(collecting(s) && std::string(stateName(s)) != "?");
        CHECK(!collecting(State::Disabled) && std::string(stateName(State::Disabled)) == "off");
        CHECK(std::string(stateName(State::Ready)) == "ok" && std::string(stateName(State::Hung)) == "hung");
    });
}

static void fillRing(Ring &ring, size_t bytes)
{
    while (ring.used() < bytes)
    {
        const auto r = textRecord(62, 'x');
        ring.push(r.data(), r.size());
    }
}

// Writes what the writer asks for to `card` (sector index -> 512 bytes).
static void doWrite(Writer &w, Ring &ring, std::vector<std::vector<uint8_t>> &card, uint32_t now, bool ok = true)
{
    const uint32_t index = w.index();
    const uint8_t *s = w.sector(ring);
    if (ok)
    {
        if (card.size() <= index)
            card.resize(index + 1);
        card[index].assign(s, s + SectorSize);
    }
    w.wrote(ok, 5, now);
}

static void writer()
{
    test("writer: nothing while the card is busy; a full sector at once, a part-filled one after PartialMs", [] {
        std::vector<uint8_t> storage(4096);
        Ring ring(storage.data(), storage.size());
        std::vector<std::vector<uint8_t>> card;
        Writer w;
        fillRing(ring, 1200);
        CHECK(w.next(10, false, ring) == Writer::Step::None); // no file yet
        w.begin(5, 100);
        CHECK(w.index() == 1 && w.bytesInFile() == 512);
        CHECK(w.next(10, true, ring) == Writer::Step::None); // card busy
        CHECK(w.next(10, false, ring) == Writer::Step::Write);
        doWrite(w, ring, card, 10);
        CHECK(dataSectorValid(card[1].data(), 5, 1) && get16(card[1].data() + 2) == 496);
        CHECK(records(card[1].data() + SectorHeaderSize, 496).size() == 8); // 8 x 62 = 496
        CHECK(w.index() == 2 && w.sectorsWritten() == 1 && w.uncommitted() == 1);
        CHECK(w.next(11, false, ring) == Writer::Step::Write);
        doWrite(w, ring, card, 11);
        // 248 bytes left: not a full sector, so it waits...
        CHECK(ring.used() == 248 && w.next(11 + PartialMs - 1, false, ring) == Writer::Step::None);
        // ...until nothing has gone out for PartialMs.
        CHECK(w.next(11 + PartialMs, false, ring) == Writer::Step::Write);
        doWrite(w, ring, card, 11 + PartialMs);
        CHECK(dataSectorValid(card[3].data(), 5, 3) && get16(card[3].data() + 2) == 248 && ring.used() == 0);
        CHECK(w.bytesInFile() == 4 * 512);
    });

    test("writer: commits CommitMs after the first uncommitted write, sooner at HeldMax sectors", [] {
        std::vector<uint8_t> storage(64 * 1024);
        Ring ring(storage.data(), storage.size());
        std::vector<std::vector<uint8_t>> card;
        Writer w;
        w.begin(1, 1000);
        fillRing(ring, 3000);
        CHECK(w.next(2000, false, ring) == Writer::Step::Write);
        doWrite(w, ring, card, 2000);
        CHECK(w.next(2000 + CommitMs - 1, false, ring) == Writer::Step::Write);
        doWrite(w, ring, card, 2000 + CommitMs - 1);
        // Due, with sectors still waiting: the commit goes first.
        CHECK(w.next(2000 + CommitMs, false, ring) == Writer::Step::Commit);
        CHECK(w.next(2000 + CommitMs, true, ring) == Writer::Step::None); // not while busy
        w.committed(true, 30000, 2000 + CommitMs);
        CHECK(w.uncommitted() == 0 && w.maxCommitUs() == 30000 && w.stalls() == 0);
        CHECK(w.next(2600, false, ring) == Writer::Step::Write);
        // A backlog: HeldMax sectors in a row, then a commit before the next, whatever the time.
        fillRing(ring, 40000);
        uint32_t t = 3000;
        for (size_t i = 0; i < HeldMax; ++i)
        {
            CHECK(w.next(t, false, ring) == Writer::Step::Write);
            doWrite(w, ring, card, t);
        }
        CHECK(w.next(t, false, ring) == Writer::Step::Commit);
        w.committed(true, 7000, t);
        CHECK(w.next(t, false, ring) == Writer::Step::Write);
    });

    test("writer: sectors the card may have dropped go again, first and in order, into the next file", [] {
        std::vector<uint8_t> storage(64 * 1024);
        Ring ring(storage.data(), storage.size());
        std::vector<std::vector<uint8_t>> first, second;
        std::vector<std::vector<uint8_t>> in, out;
        uint32_t n = 0;
        const auto produce = [&](size_t count) {
            for (size_t i = 0; i < count; ++i)
            {
                auto r = textRecord(62, 'a', n++);
                in.push_back(r);
                ring.push(r.data(), r.size());
            }
        };
        Writer w;
        w.begin(7, 1000);
        produce(16); // two sectors
        doWrite(w, ring, first, 0);
        doWrite(w, ring, first, 1);
        CHECK(w.next(CommitMs, false, ring) == Writer::Step::Commit);
        w.committed(true, 100, CommitMs);
        produce(24); // three more, never committed: the third write fails, the commit never comes
        doWrite(w, ring, first, 600);
        doWrite(w, ring, first, 601);
        CHECK(w.next(602, false, ring) == Writer::Step::Write);
        doWrite(w, ring, first, 602, /*ok=*/false);
        CHECK(w.uncommitted() == 2 && w.index() == 5);
        // The card is mounted again and a new file opened.
        w.begin(8, 1000);
        CHECK(w.toRewrite() == 3 && w.rewritten() == 3);
        for (int i = 0; i < 3; ++i)
        {
            CHECK(w.next(700, false, ring) == Writer::Step::Write);
            doWrite(w, ring, second, 700);
        }
        CHECK(w.toRewrite() == 0 && ring.used() == 0);
        // Everything is in the two files, in order: file 7's two committed sectors, then file 8.
        // (Two sectors that file 7 may also hold are only ever read once: its commit failed.)
        for (uint32_t i = 1; i <= 2; ++i)
            for (const auto &r : records(first[i].data() + SectorHeaderSize, get16(first[i].data() + 2)))
                out.push_back(r);
        for (uint32_t i = 1; i <= 3; ++i)
        {
            CHECK(dataSectorValid(second[i].data(), 8, i));
            for (const auto &r : records(second[i].data() + SectorHeaderSize, get16(second[i].data() + 2)))
                out.push_back(r);
        }
        CHECK(in == out);
        // A failed commit keeps them too.
        produce(8);
        doWrite(w, ring, second, 800);
        CHECK(w.next(800 + CommitMs, false, ring) == Writer::Step::Commit);
        w.committed(false, 100, 800 + CommitMs);
        w.begin(9, 1000);
        CHECK(w.toRewrite() == 4);
    });

    test("writer: a full file gets nothing more; slow and stalled calls are counted, logging carries on", [] {
        std::vector<uint8_t> storage(8192);
        Ring ring(storage.data(), storage.size());
        std::vector<std::vector<uint8_t>> card;
        fillRing(ring, 4000);
        Writer full;
        full.begin(1, 3); // header + two data sectors
        for (int i = 0; i < 2; ++i)
        {
            CHECK(full.next(0, false, ring) == Writer::Step::Write);
            doWrite(full, ring, card, 0);
        }
        CHECK(full.full() && full.next(1, false, ring) == Writer::Step::None);
        CHECK(full.next(CommitMs, false, ring) == Writer::Step::Commit); // what it holds is still committed

        Writer slow;
        slow.begin(3, 100);
        slow.sector(ring);
        slow.wrote(true, SlowUs, 0);
        CHECK(slow.slowWrites() == 1 && slow.stalls() == 0);
        slow.sector(ring);
        slow.wrote(true, StallUs, 1);
        CHECK(slow.slowWrites() == 2 && slow.stalls() == 1 && slow.maxWriteUs() == StallUs);
        CHECK(slow.next(2, false, ring) == Writer::Step::Write); // carries on
        slow.committed(true, StallUs * 3, CommitMs + 1);
        CHECK(slow.stalls() == 2 && slow.maxCommitUs() == StallUs * 3);
    });

    test("ring -> sectors -> records: what was logged is what is read back", [] {
        std::vector<uint8_t> storage(64 * 1024);
        Ring ring(storage.data(), storage.size());
        std::vector<std::vector<uint8_t>> card;
        Writer w;
        w.begin(42, 10000);
        std::vector<std::vector<uint8_t>> in, out;
        uint32_t now = 0;
        for (int i = 0; i < 3000; ++i)
        {
            now += 20;
            Sample s;
            s.ms = now;
            s.rpmL = static_cast<float>(i % 300);
            uint8_t r[RecordMax];
            in.emplace_back(r, r + encodeSample(s, r));
            ring.push(in.back().data(), in.back().size());
            if (i % 50 == 0)
            {
                const std::string line = "DBG SYS up=" + std::to_string(i);
                in.emplace_back(r, r + encodeText(now, line.data(), line.size(), r));
                ring.push(in.back().data(), in.back().size());
            }
            // The card is free every other pass.
            const Writer::Step step = i % 2 == 0 ? w.next(now, false, ring) : Writer::Step::None;
            if (step == Writer::Step::Write)
                doWrite(w, ring, card, now);
            else if (step == Writer::Step::Commit)
                w.committed(true, 5000, now);
        }
        for (int guard = 0; guard < 10000 && (ring.used() || w.uncommitted()); ++guard)
        {
            now += 100;
            const Writer::Step step = w.next(now, false, ring);
            if (step == Writer::Step::Write)
                doWrite(w, ring, card, now);
            else if (step == Writer::Step::Commit)
                w.committed(true, 5000, now);
        }
        for (uint32_t i = 1; i < w.index(); ++i)
        {
            CHECK(dataSectorValid(card[i].data(), 42, i));
            for (const auto &got : records(card[i].data() + SectorHeaderSize, get16(card[i].data() + 2)))
                out.push_back(got);
        }
        CHECK(ring.droppedRecords() == 0 && in == out);
    });
}

static void sampleClock()
{
    test("a sample per new pair of wheel speeds, 40 a second without them", [] {
        SampleClock c;
        CHECK(c.due(1000, 0, 0)); // the first one at once
        int taken = 0;
        uint32_t l = 0, r = 0;
        for (uint32_t t = 1001; t <= 2000; ++t)
        {
            if (t % 20 == 3)
                ++l; // the left VESC's frame
            if (t % 20 == 11)
                ++r; // the right one's, 8 ms later
            taken += c.due(t, l, r) ? 1 : 0;
        }
        CHECK(taken == 50);
        // One VESC silent: every 25 ms.
        taken = 0;
        for (uint32_t t = 2001; t <= 3000; ++t)
        {
            if (t % 20 == 3)
                ++l;
            taken += c.due(t, l, r) ? 1 : 0;
        }
        CHECK(taken == 40);
        // Frames far faster than expected: never more than 100 a second.
        taken = 0;
        for (uint32_t t = 3001; t <= 4000; ++t)
            taken += c.due(t, ++l, ++r) ? 1 : 0;
        CHECK(taken == 100);
    });
}

static Command feed(CommandParser &p, const std::string &bytes)
{
    Command last;
    for (const char c : bytes)
    {
        const Command got = p.feed(c);
        if (got.kind != Command::Kind::None)
            last = got;
    }
    return last;
}

static void commands()
{
    using Kind = Command::Kind;
    test("commands: list, get, get from an offset, remove, stop", [] {
        CommandParser p;
        CHECK(feed(p, "SD LS\n").kind == Kind::List);
        Command c = feed(p, "SD GET LEAN0012.BIN\r\n");
        CHECK(c.kind == Kind::Get && std::string(c.name) == "LEAN0012.BIN" && c.offset == 0);
        c = feed(p, "SD GET LEAN0012.BIN 1048576\n");
        CHECK(c.kind == Kind::Get && c.offset == 1048576);
        c = feed(p, "SD RM LEAN12345.BIN\n");
        CHECK(c.kind == Kind::Remove && std::string(c.name) == "LEAN12345.BIN");
        CHECK(feed(p, "SD STOP\n").kind == Kind::Stop);
    });

    test("commands: only log files can be named", [] {
        CHECK(validName("LEAN0001.BIN") && validName("LEAN1234567.BIN") && fileNumberOf("LEAN0042.BIN") == 42);
        for (const char *bad : {"LEANSEQ.TXT", "LEAN001.BIN", "LEAN12345678.BIN", "LEAN0001.BIN.BAK", "lean0001.bin",
                                "../LEAN0001.BIN", "LEAN0001.TXT", "LEAN00a1.BIN", "", "LEAN0001.BIN "})
            CHECK(!validName(bad));
        CommandParser p;
        CHECK(feed(p, "SD RM LEANSEQ.TXT\n").kind == Kind::Bad);
        CHECK(feed(p, "SD GET /LEAN0001.BIN\n").kind == Kind::Bad);
        CHECK(feed(p, "SD RM LEAN0001.BIN 0\n").kind == Kind::Bad);     // RM takes no offset
        CHECK(feed(p, "SD GET LEAN0001.BIN 100\n").kind == Kind::Bad);  // not a whole sector
        CHECK(feed(p, "SD GET LEAN0001.BIN 512x\n").kind == Kind::Bad);
        CHECK(feed(p, "SD GET LEAN0001.BIN \n").kind == Kind::Bad);
        CHECK(feed(p, "SD GET LEAN0001.BIN 99999999999\n").kind == Kind::Bad);
        CHECK(feed(p, "SD FORMAT\n").kind == Kind::Bad && feed(p, "SD LS extra\n").kind == Kind::Bad);
    });

    test("commands: anything else on the port is ignored, and the next command still works", [] {
        CommandParser p;
        CHECK(feed(p, "800,400,500,500\n").kind == Kind::None);
        CHECK(feed(p, "\n\r\n").kind == Kind::None);
        CHECK(feed(p, " SD LS\n").kind == Kind::None && feed(p, "sd ls\n").kind == Kind::None);
        CHECK(feed(p, std::string(5000, 'A') + "\n").kind == Kind::None);          // far too long
        CHECK(feed(p, "SD LS" + std::string(100, ' ') + "\n").kind == Kind::None); // too long, even if it starts right
        std::string binary;
        for (int i = 0; i < 2000; ++i)
            binary += static_cast<char>((i * 73 + 5) % 256 == '\n' ? 1 : (i * 73 + 5) % 256);
        CHECK(feed(p, binary).kind == Kind::None);
        CHECK(feed(p, "\nSD LS\n").kind == Kind::List);
        // A byte that is not text spoils its whole line, not the one after.
        CHECK(feed(p, std::string("SD L\x01S\n")).kind == Kind::None);
        CHECK(feed(p, "SD LS\n").kind == Kind::List);
        // Every prefix of a command, cut off: never a crash, never a wrong command.
        const std::string full = "SD GET LEAN0001.BIN 512";
        for (size_t n = 0; n < full.size(); ++n)
        {
            const Kind k = feed(p, full.substr(0, n) + "\n").kind;
            CHECK(k == Kind::None || k == Kind::Bad || (k == Kind::Get && n >= 19));
        }
    });
}

int main()
{
    format();
    ringBuffer();
    gates();
    writer();
    sampleClock();
    commands();
    std::cout << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
