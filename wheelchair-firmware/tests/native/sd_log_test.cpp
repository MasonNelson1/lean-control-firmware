// SD card ride log (src/sd_log.h): the record and sector format, the RAM buffer
// with drop-oldest, when the card may be touched, the one-step-per-pass writer,
// the sample clock and the USB command parser. Pure logic; no card, no hardware.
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
    test("the card may be written: DISARM, wheels stopped, nothing braking them; never while armed", [] {
        Motion m;
        m.freshL = m.freshR = true;
        m.rpmL = 1.0f;
        m.rpmR = -2.9f;
        CHECK(!mayWrite(m)); // LEAN (or REMOTE, ASSIST), standing still: no
        m.rpmL = m.rpmR = 0.0f;
        CHECK(!mayWrite(m)); // ...not even at a dead stop
        m.freshL = m.freshR = false;
        CHECK(!mayWrite(m)); // ...nor with the VESCs silent
        m.freshL = m.freshR = true;
        m.disarmed = true;
        m.rpmL = 1.0f;
        m.rpmR = -2.9f;
        CHECK(mayWrite(m)); // DISARM, standing
        m.rpmR = -3.0f;
        CHECK(!mayWrite(m)); // DISARM, one wheel still turning: the chair is coasting
        m.rpmR = 0.0f;
        m.rpmL = 80.0f;
        CHECK(!mayWrite(m));
        m.freshL = false;
        CHECK(mayWrite(m)); // a VESC that is silent cannot brake: battery off, USB power
        m.freshL = true;
        m.rpmL = 0.0f;
        m.safetyBrake = true;
        CHECK(!mayWrite(m)); // the safety brake is holding the wheels with current
        m.safetyBrake = false;
        m.benchActive = true;
        CHECK(!mayWrite(m)); // the bench test drives the motors from DISARM, also between its steps
        m.benchActive = false;
        CHECK(mayWrite(m));
        // One rule for the log and for the USB transfers.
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
            CHECK(mayWrite(x) == mayTransfer(x));
            if (!x.disarmed)
                CHECK(!mayWrite(x));
        }
    });

    test("files may be listed, fetched and deleted: DISARM and stopped only", [] {
        Motion m;
        m.disarmed = true;
        CHECK(mayTransfer(m)); // battery off, both VESCs silent: the usual way to pull logs
        m.freshL = m.freshR = true;
        m.rpmL = 2.0f;
        CHECK(mayTransfer(m));
        m.rpmL = 3.5f;
        CHECK(!mayTransfer(m)); // rolling
        m.rpmL = 0.0f;
        m.safetyBrake = true;
        CHECK(!mayTransfer(m));
        m.safetyBrake = false;
        m.benchActive = true;
        CHECK(!mayTransfer(m));
        m.benchActive = false;
        m.disarmed = false;
        CHECK(!mayTransfer(m)); // LEAN, standing still: no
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

static void writer()
{
    test("writer: nothing while moving or while the card is busy; one sector a pass otherwise", [] {
        std::vector<uint8_t> storage(4096);
        Ring ring(storage.data(), storage.size());
        Writer w;
        CHECK(w.state() == State::Starting);
        fillRing(ring, 1200);
        CHECK(w.next(10, true, true, false, ring) == Writer::Step::None); // no file yet
        w.begin(5, 100);
        CHECK(w.state() == State::Ready && w.index() == 1 && w.bytesInFile() == 512);
        CHECK(w.next(10, false, false, false, ring) == Writer::Step::None); // moving
        CHECK(w.next(10, true, false, true, ring) == Writer::Step::None);   // card busy
        CHECK(w.next(10, true, false, false, ring) == Writer::Step::Write);
        const uint8_t *s = w.sector(ring);
        CHECK(dataSectorValid(s, 5, 1) && get16(s + 2) == 496);
        CHECK(records(s + SectorHeaderSize, get16(s + 2)).size() == 8); // 8 x 62 = 496
        w.wrote(true, 11, 10);
        CHECK(w.index() == 2 && w.sectorsWritten() == 1 && w.maxWriteUs() == 11 && w.slowWrites() == 0);
        CHECK(w.next(11, true, false, false, ring) == Writer::Step::Write);
        CHECK(dataSectorValid(w.sector(ring), 5, 2));
        w.wrote(true, 5, 11);
        // 248 bytes left: not a full sector, so it waits...
        CHECK(ring.used() == 248 && w.next(500, true, false, false, ring) == Writer::Step::None);
        // ...until nothing has been written for a second.
        CHECK(w.next(1011, true, false, false, ring) == Writer::Step::Write);
        s = w.sector(ring);
        CHECK(dataSectorValid(s, 5, 3) && get16(s + 2) == 248 && ring.used() == 0);
        w.wrote(true, 5, 1011);
        CHECK(w.next(5000, true, false, false, ring) == Writer::Step::None); // nothing to write
        CHECK(w.bytesInFile() == 4 * 512);
    });

    test("writer: the stream is ended only when allowed, at most once a second", [] {
        std::vector<uint8_t> storage(8192);
        Ring ring(storage.data(), storage.size());
        Writer w;
        w.begin(1, 1000);
        fillRing(ring, 3000);
        CHECK(w.next(2000, true, false, false, ring) == Writer::Step::Write);
        w.sector(ring);
        w.wrote(true, 5, 2000);
        CHECK(w.streamOpen());
        // Commits not allowed: write on, never commit.
        CHECK(w.next(2001, true, false, false, ring) == Writer::Step::Write);
        // Allowed: commit first (none for over a second), with sectors still waiting.
        CHECK(w.next(2001, true, true, false, ring) == Writer::Step::Commit);
        w.committed(true, 30000, 2001);
        CHECK(!w.streamOpen() && w.maxCommitUs() == 30000);
        CHECK(w.slowWrites() == 0 && w.state() == State::Ready); // a slow commit is allowed
        CHECK(w.next(2002, true, true, false, ring) == Writer::Step::Write);
        w.sector(ring);
        w.wrote(true, 5, 2002);
        CHECK(w.next(2500, true, true, false, ring) == Writer::Step::Write); // not yet a second
        w.sector(ring);
        w.wrote(true, 5, 2500);
        CHECK(w.next(3001, true, true, false, ring) == Writer::Step::Commit);
        w.committed(false, 100, 3001);
        CHECK(w.state() == State::WriteError);
    });

    test("writer: file full, write error and a stalled card each end it", [] {
        std::vector<uint8_t> storage(8192);
        Ring ring(storage.data(), storage.size());
        fillRing(ring, 4000);
        Writer full;
        full.begin(1, 3); // header + two data sectors
        for (int i = 0; i < 2; ++i)
        {
            CHECK(full.next(0, true, false, false, ring) == Writer::Step::Write);
            full.sector(ring);
            full.wrote(true, 5, 0);
        }
        CHECK(full.next(0, true, false, false, ring) == Writer::Step::None && full.state() == State::Full);
        CHECK(collecting(State::Full)); // the next file takes what is still in RAM

        Writer bad;
        bad.begin(2, 100);
        CHECK(bad.next(0, true, false, false, ring) == Writer::Step::Write);
        bad.sector(ring);
        bad.wrote(false, 1000000, 0);
        CHECK(bad.state() == State::WriteError && bad.index() == 1 && !collecting(bad.state()));
        CHECK(bad.next(1, true, true, false, ring) == Writer::Step::None); // no retry

        Writer slow;
        slow.begin(3, 100);
        slow.sector(ring);
        slow.wrote(true, SlowUs, 0);
        CHECK(slow.slowWrites() == 1 && slow.state() == State::Ready); // counted, carries on
        slow.sector(ring);
        slow.wrote(true, StallUs, 1);
        CHECK(slow.state() == State::Stalled && slow.maxWriteUs() == StallUs);
        CHECK(slow.next(2, true, true, false, ring) == Writer::Step::None);
        CHECK(std::string(stateName(slow.state())) == "stalled" && std::string(stateName(State::Ready)) == "ok");

        // A commit may take its time, up to a limit that stays under the VESCs'
        // 250 ms command timeout; one over it ends logging like a stalled write.
        CHECK(StallUs < CommitStallUs && CommitStallUs <= 245000);
        Writer commit;
        commit.begin(4, 100);
        CHECK(commit.next(5000, true, true, false, ring) == Writer::Step::Write);
        commit.sector(ring);
        commit.wrote(true, 5, 5000);
        commit.committed(true, CommitStallUs - 1, 5001);
        CHECK(commit.state() == State::Ready && commit.slowWrites() == 0);
        CHECK(commit.next(5002, true, true, false, ring) == Writer::Step::Write);
        commit.sector(ring);
        commit.wrote(true, 5, 5002);
        commit.committed(true, CommitStallUs, 6100);
        CHECK(commit.state() == State::Stalled && commit.maxCommitUs() == CommitStallUs);
        CHECK(commit.next(8000, true, true, false, ring) == Writer::Step::None && !collecting(commit.state()));
    });

    test("ring -> sectors -> records: what was logged is what is read back", [] {
        std::vector<uint8_t> storage(64 * 1024);
        Ring ring(storage.data(), storage.size());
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
            if (i % 2 == 0 && w.next(now, true, false, false, ring) == Writer::Step::Write)
            {
                const uint32_t index = w.index();
                const uint8_t *s512 = w.sector(ring);
                CHECK(dataSectorValid(s512, 42, index));
                for (const auto &got : records(s512 + SectorHeaderSize, get16(s512 + 2)))
                    out.push_back(got);
                w.wrote(true, 5, now);
            }
        }
        while (ring.used())
        {
            now += 1000;
            CHECK(w.next(now, true, false, false, ring) == Writer::Step::Write);
            const uint8_t *s512 = w.sector(ring);
            for (const auto &got : records(s512 + SectorHeaderSize, get16(s512 + 2)))
                out.push_back(got);
            w.wrote(true, 5, now);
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
