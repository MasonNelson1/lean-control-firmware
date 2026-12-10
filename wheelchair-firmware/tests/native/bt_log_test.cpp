// Bluetooth ride log (src/bt_log.h): the sector store, the RAM sink, the line
// framing, the dump's state machine and the replies; and sd_log.h's
// Ring::shrink, which makes room for the store. Pure logic, no hardware.
#include "bt_log.h"
#include <cstring>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace btlog;
static int passed = 0, failed = 0;
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(std::string(#condition) + " line " + std::to_string(__LINE__)); } while (false)
static void test(const std::string &name, const std::function<void()> &body)
{
    try { body(); ++passed; std::cout << "PASS " << name << '\n'; }
    catch (const std::exception &error) { ++failed; std::cout << "FAIL " << name << " -- " << error.what() << '\n'; }
}

static std::vector<uint8_t> sealed(uint32_t seq, uint8_t fill)
{
    std::vector<uint8_t> s(SectorSize);
    memset(s.data() + sdlog::SectorHeaderSize, fill, 10);
    sdlog::sealDataSector(s.data(), 10, RamFileNumber, seq);
    return s;
}

static std::vector<uint8_t> textRecord(size_t size, char fill)
{
    std::vector<uint8_t> out(sdlog::RecordMax);
    const std::string text(size - 6, fill);
    out.resize(sdlog::encodeText(0, text.data(), text.size(), out.data()));
    return out;
}

static void store()
{
    test("an empty store holds nothing and refuses pushes without memory", [] {
        SectorStore s;
        uint8_t out[SectorSize];
        CHECK(s.capacity() == 0 && s.oldest() == 1 && s.next() == 1);
        CHECK(!s.push(sealed(1, 1).data()));
        CHECK(!s.copy(1, out));
    });
    test("two blocks act as one ring; the oldest is overwritten", [] {
        std::vector<uint8_t> a(3 * SectorSize + 100), b(2 * SectorSize);
        SectorStore s;
        s.attach(a.data(), a.size(), b.data(), b.size());
        CHECK(s.capacity() == 5);
        for (uint32_t seq = 1; seq <= 12; ++seq)
            CHECK(s.push(sealed(seq, static_cast<uint8_t>(seq)).data()));
        CHECK(s.oldest() == 8 && s.next() == 13 && s.held() == 5 && s.overwritten() == 7);
        uint8_t out[SectorSize];
        CHECK(!s.copy(7, out) && !s.copy(13, out));
        for (uint32_t seq = 8; seq <= 12; ++seq)
        {
            CHECK(s.copy(seq, out));
            CHECK(memcmp(out, sealed(seq, static_cast<uint8_t>(seq)).data(), SectorSize) == 0);
            CHECK(sdlog::dataSectorValid(out, RamFileNumber, seq));
        }
    });
    test("one block alone", [] {
        std::vector<uint8_t> a(2 * SectorSize);
        SectorStore s;
        s.attach(a.data(), a.size());
        for (uint32_t seq = 1; seq <= 3; ++seq)
            s.push(sealed(seq, 9).data());
        uint8_t out[SectorSize];
        CHECK(s.oldest() == 2 && s.copy(3, out) && sdlog::dataSectorValid(out, RamFileNumber, 3));
    });
}

static void sinkTests()
{
    test("the sink stores a full sector at once and a part one after PartialMs", [] {
        std::vector<uint8_t> mem(64 * 1024);
        sdlog::Ring ring(mem.data(), mem.size());
        RamSink sink;
        uint8_t out[SectorSize];
        const auto rec = textRecord(100, 'a');
        CHECK(!sink.build(1000, ring, 1, out)); // nothing to store: the idle clock starts
        ring.push(rec.data(), rec.size());
        CHECK(!sink.build(1000, ring, 1, out)); // only 100 bytes
        CHECK(!sink.build(1000 + sdlog::PartialMs - 1, ring, 1, out));
        CHECK(sink.build(1000 + sdlog::PartialMs, ring, 1, out)); // part sector after the wait
        CHECK(sdlog::dataSectorValid(out, RamFileNumber, 1) && sdlog::get16(out + 2) == 100);
        for (int i = 0; i < 6; ++i)
            ring.push(rec.data(), rec.size());
        CHECK(sink.build(2000, ring, 2, out)); // over a sector's worth: at once
        CHECK(sdlog::get16(out + 2) == 400 && sdlog::dataSectorValid(out, RamFileNumber, 2));
        CHECK(ring.used() == 200);
        CHECK(!sink.build(2001, ring, 3, out)); // the rest waits
    });
    test("the sink is wanted only with no card ever opened since power-on", [] {
        CHECK(sinkWanted(sdlog::State::NoCard, 0));
        CHECK(sinkWanted(sdlog::State::BadFormat, 0));
        CHECK(!sinkWanted(sdlog::State::Starting, 0)); // a card may be on its way: its file gets the boot lines
        CHECK(!sinkWanted(sdlog::State::Ready, 0));
        CHECK(!sinkWanted(sdlog::State::NoCard, 1)); // a card that worked once: its own retry path
        CHECK(!sinkWanted(sdlog::State::WriteError, 0));
    });
}

static void shrink()
{
    test("Ring::shrink moves the records held, wrapped or not, to the start", [] {
        std::vector<uint8_t> mem(2048), scratch(1024);
        sdlog::Ring ring(mem.data(), mem.size());
        const auto a = textRecord(250, 'a'), b = textRecord(250, 'b');
        for (int i = 0; i < 8; ++i)
            ring.push(a.data(), a.size()); // 2000 of 2048
        uint8_t payload[1024];
        while (ring.used() > 500)
            ring.fill(payload, 250);
        ring.push(b.data(), b.size()); // wraps around the end
        CHECK(ring.used() == 750);
        CHECK(ring.shrink(1024, scratch.data(), scratch.size()) && ring.capacity() == 1024);
        CHECK(ring.fill(payload, sizeof(payload)) == 750 && payload[6] == 'a' && payload[256] == 'a' &&
              payload[506] == 'b');
        for (int i = 0; i < 10; ++i)
            ring.push(b.data(), b.size());
        CHECK(ring.used() <= 1024 && ring.droppedRecords() > 0);
    });
    test("Ring::shrink refuses what will not fit the scratch or the new size", [] {
        std::vector<uint8_t> mem(4096), scratch(512);
        sdlog::Ring ring(mem.data(), mem.size());
        const auto rec = textRecord(250, 'c');
        for (int i = 0; i < 3; ++i)
            ring.push(rec.data(), rec.size());
        CHECK(!ring.shrink(1024, scratch.data(), scratch.size()) && ring.capacity() == 4096);
        CHECK(!ring.shrink(100, scratch.data(), 4096)); // smaller than one record
        sdlog::Ring empty(mem.data(), mem.size());
        CHECK(empty.shrink(1024, scratch.data(), scratch.size()) && empty.capacity() == 1024);
    });
}

// The boot the chair had on 2026-12-09: no card, the record ring already well
// past the size it keeps, the card thread trying the card a few times. The
// store must come on at the first no-card failure, drain the ring, then grow
// into it, with every record kept in order.
static void bootSequence()
{
    test("no card at boot: the store comes on, drains the ring, grows, keeps every record", [] {
        const size_t ringBytes = 64 * 1024, keep = 8 * 1024;
        std::vector<uint8_t> ringMem(ringBytes), ram1(24 * SectorSize);
        sdlog::Ring ring(ringMem.data(), ringBytes);
        SectorStore store;
        Activation act;
        act.configure(nullptr, 0, ram1.data(), ram1.size(), ringMem.data(), ringBytes, keep);
        RamSink sink;
        uint8_t sector[SectorSize];
        uint32_t ms = 0, pushed = 0;
        const auto record = [&] {
            const auto r = textRecord(100, static_cast<char>('A' + pushed % 26));
            ring.push(r.data(), r.size());
            ++pushed;
        };
        // Power-on: about 10 kB of records while the card is tried (Starting).
        while (pushed < 100)
        {
            record();
            act.step(sinkWanted(sdlog::State::Starting, 0), ring, store);
            ms += 5;
        }
        CHECK(act.kind() == StoreKind::Off && store.capacity() == 0 && ring.used() > keep);
        // The first failure: no card. Records keep coming, one per 20 ms.
        for (int pass = 0; pass < 4000; ++pass, ms += 1)
        {
            if (pass % 20 == 0)
                record();
            act.step(sinkWanted(sdlog::State::NoCard, 0), ring, store);
            if (store.capacity() && sink.build(ms, ring, store.next(), sector))
                store.push(sector);
        }
        CHECK(act.kind() == StoreKind::Ram && act.settled());
        CHECK(store.capacity() == 24 + (ringBytes - keep) / SectorSize && store.overwritten() == 0);
        CHECK(ring.capacity() == keep && ring.droppedRecords() == 0);
        // Every record, in order, across the drain and the growth.
        uint32_t seen = 0;
        for (uint32_t seq = store.oldest(); seq < store.next(); ++seq)
        {
            CHECK(store.copy(seq, sector) && sdlog::dataSectorValid(sector, RamFileNumber, seq));
            const uint16_t used = sdlog::get16(sector + 2);
            for (size_t at = 0; at + 2 <= used; at += 2u + sector[sdlog::SectorHeaderSize + at + 1])
                CHECK(sector[sdlog::SectorHeaderSize + at + 6] == static_cast<char>('A' + seen++ % 26));
        }
        CHECK(seen + ring.used() / 100 == pushed);
    });
    test("a card that opens is never replaced, and PSRAM is taken whole", [] {
        std::vector<uint8_t> ringMem(16 * 1024), ram1(4 * SectorSize), psram(64 * SectorSize);
        sdlog::Ring ring(ringMem.data(), ringMem.size());
        SectorStore store;
        Activation act;
        act.configure(nullptr, 0, ram1.data(), ram1.size(), ringMem.data(), ringMem.size(), 4096);
        act.step(sinkWanted(sdlog::State::Ready, 0), ring, store);
        act.step(sinkWanted(sdlog::State::NoCard, 1), ring, store); // failed after a file was open
        CHECK(act.kind() == StoreKind::Off && store.capacity() == 0 && ring.capacity() == 16 * 1024);
        Activation withChip;
        withChip.configure(psram.data(), psram.size(), ram1.data(), ram1.size(), ringMem.data(), ringMem.size(), 4096);
        withChip.step(true, ring, store);
        CHECK(withChip.kind() == StoreKind::Psram && withChip.settled() && store.capacity() == 64);
        CHECK(ring.capacity() == 16 * 1024);
    });
    test("if the RAM1 block wraps before the ring drains, the store stays that size", [] {
        std::vector<uint8_t> ringMem(32 * 1024), ram1(4 * SectorSize);
        sdlog::Ring ring(ringMem.data(), ringMem.size());
        for (int i = 0; i < 200; ++i)
        {
            const auto r = textRecord(100, 'x');
            ring.push(r.data(), r.size());
        }
        SectorStore store;
        Activation act;
        act.configure(nullptr, 0, ram1.data(), ram1.size(), ringMem.data(), ringMem.size(), 4096);
        RamSink sink;
        uint8_t sector[SectorSize];
        for (uint32_t ms = 0; ms < 100; ++ms)
        {
            act.step(true, ring, store);
            if (sink.build(ms, ring, store.next(), sector))
                store.push(sector);
        }
        CHECK(act.settled() && store.capacity() == 4 && store.overwritten() > 0 && ring.capacity() == 32 * 1024);
    });
}

static std::string decode64(const std::string &text)
{
    std::string out;
    uint32_t v = 0;
    int bits = 0;
    for (char c : text)
    {
        const char *digits = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        if (c == '=')
            break;
        v = (v << 6) | static_cast<uint32_t>(strchr(digits, c) - digits);
        bits += 6;
        if (bits >= 8)
        {
            bits -= 8;
            out.push_back(static_cast<char>((v >> bits) & 0xFF));
        }
    }
    return out;
}

static void lines()
{
    test("base64 matches the RFC 4648 vectors", [] {
        const char *in[] = {"", "f", "fo", "foo", "foob", "fooba", "foobar"};
        const char *want[] = {"", "Zg==", "Zm8=", "Zm9v", "Zm9vYg==", "Zm9vYmE=", "Zm9vYmFy"};
        for (int i = 0; i < 7; ++i)
        {
            char out[16];
            const size_t n = base64(reinterpret_cast<const uint8_t *>(in[i]), strlen(in[i]), out);
            CHECK(std::string(out, n) == want[i]);
        }
    });
    test("a sector line carries the sequence number and the whole sector", [] {
        const auto s = sealed(4000000000u, 0xAB);
        char line[LineMax];
        const size_t n = sectorLine(4000000000u, s.data(), line);
        CHECK(n == LineMax && line[n - 1] == '\n');
        const std::string text(line, n - 1);
        CHECK(text.rfind("BTL 4000000000 ", 0) == 0);
        const std::string bytes = decode64(text.substr(15));
        CHECK(bytes.size() == SectorSize && memcmp(bytes.data(), s.data(), SectorSize) == 0);
        CHECK(std::string(line, sectorLine(7, s.data(), line)).rfind("BTL 7 ", 0) == 0);
    });
    test("GONE and END lines", [] {
        char line[ShortLineMax];
        CHECK(std::string(line, goneLine(3, 9, line)) == "BTL GONE 3 9\n");
        CHECK(std::string(line, endLine(1, 256, "done", line)) == "BTL END 1 256 done\n");
        CHECK(endLine(4294967295u, 4294967295u, "replaced", line) < ShortLineMax);
    });
}

// Runs a dump to its END the way sd_store.cpp does; returns the lines.
static std::vector<std::string> run(Dump &d, SectorStore &s, std::function<bool(int)> quiet = [](int) { return true; },
                                    int pushEvery = 0)
{
    std::vector<std::string> out;
    for (int pass = 0; d.active() && pass < 10000; ++pass)
    {
        if (pushEvery && pass % pushEvery == 0)
            s.push(sealed(s.next(), 1).data());
        const Dump::Action a = d.poll(s.oldest(), quiet(pass), static_cast<uint32_t>(pass));
        if (a.kind == Dump::Kind::Sector)
        {
            uint8_t sector[SectorSize];
            if (!s.copy(a.seq, sector))
                continue;
            out.push_back("S" + std::to_string(a.seq));
            d.sentSector(static_cast<uint32_t>(pass));
        }
        else if (a.kind == Dump::Kind::Gone)
        {
            out.push_back("G" + std::to_string(a.seq) + "-" + std::to_string(a.last));
            d.skipGone(a.last, static_cast<uint32_t>(pass));
        }
        else if (a.kind == Dump::Kind::End)
        {
            out.push_back(std::string("E") + a.why + " " + std::to_string(a.seq) + " " + std::to_string(a.last));
            d.finish();
        }
    }
    return out;
}

static void dumps()
{
    std::vector<uint8_t> mem(8 * SectorSize);
    test("a dump sends what is held, from 0 = the oldest, then END done", [&] {
        SectorStore s;
        s.attach(mem.data(), mem.size());
        for (int i = 0; i < 5; ++i)
            s.push(sealed(s.next(), 1).data());
        Dump d;
        d.start(0, 100, s.oldest(), s.next(), 0);
        CHECK(d.from() == 1 && d.end() == 6);
        const auto out = run(d, s);
        CHECK((out == std::vector<std::string>{"S1", "S2", "S3", "S4", "S5", "Edone 1 5"}));
        CHECK(!d.active());
    });
    test("count is capped and the end is fixed at the start", [&] {
        SectorStore s;
        s.attach(mem.data(), mem.size());
        for (int i = 0; i < 6; ++i)
            s.push(sealed(s.next(), 1).data());
        Dump d;
        d.start(2, 3, s.oldest(), s.next(), 0);
        CHECK(d.end() == 5);
        const auto out = run(d, s, [](int) { return true; }, 1); // a sector arrives every pass
        CHECK((out.back() == "Edone 2 3"));
        Dump big;
        big.start(1, 100000, 1, 100000, 0);
        CHECK(big.end() == 1 + DumpMax);
    });
    test("a range already overwritten is reported GONE, then the rest follows", [&] {
        SectorStore s;
        s.attach(mem.data(), mem.size());
        for (int i = 0; i < 12; ++i)
            s.push(sealed(s.next(), 1).data()); // holds 5..12
        Dump d;
        d.start(2, 8, s.oldest(), s.next(), 0);
        const auto out = run(d, s);
        CHECK((out == std::vector<std::string>{"G2-4", "S5", "S6", "S7", "S8", "S9", "Edone 2 5"}));
    });
    test("a range entirely gone, and one in the future", [&] {
        SectorStore s;
        s.attach(mem.data(), mem.size());
        for (int i = 0; i < 20; ++i)
            s.push(sealed(s.next(), 1).data()); // holds 13..20
        Dump d;
        d.start(1, 5, s.oldest(), s.next(), 0);
        CHECK((run(d, s) == std::vector<std::string>{"G1-5", "Edone 1 0"}));
        d.start(30, 5, s.oldest(), s.next(), 0);
        CHECK((run(d, s) == std::vector<std::string>{"Edone 30 0"}));
    });
    test("leaving the quiet moment aborts at once; STOP stops", [&] {
        SectorStore s;
        s.attach(mem.data(), mem.size());
        for (int i = 0; i < 6; ++i)
            s.push(sealed(s.next(), 1).data());
        Dump d;
        d.start(1, 6, s.oldest(), s.next(), 0);
        const auto out = run(d, s, [](int pass) { return pass < 2; });
        CHECK((out == std::vector<std::string>{"S1", "S2", "Eaborted 1 2"}));
        d.start(1, 6, s.oldest(), s.next(), 0);
        d.stop();
        CHECK((run(d, s) == std::vector<std::string>{"Estopped 1 0"}));
        Dump idle;
        idle.stop();
        CHECK(!idle.active());
    });
    test("a new DUMP replaces a running one, which ENDs first", [&] {
        SectorStore s;
        s.attach(mem.data(), mem.size());
        for (int i = 0; i < 6; ++i)
            s.push(sealed(s.next(), 1).data());
        Dump d;
        d.start(1, 6, s.oldest(), s.next(), 0);
        d.sentSector(0);
        d.start(4, 2, s.oldest(), s.next(), 0);
        CHECK((run(d, s) == std::vector<std::string>{"Ereplaced 1 1", "S4", "S5", "Edone 4 2"}));
    });
    test("a dump that cannot send for DumpStallMs ends stalled", [] {
        Dump d;
        d.start(1, 5, 1, 6, 100);
        CHECK(d.poll(1, true, 100 + DumpStallMs).kind == Dump::Kind::Sector);
        const Dump::Action a = d.poll(1, true, 101 + DumpStallMs);
        CHECK(a.kind == Dump::Kind::End && std::string(a.why) == "stalled");
    });
}

static void replies()
{
    test("INFO, DUMP replies and the DUMP request body", [] {
        Info i;
        i.store = StoreKind::Psram;
        i.recording = true;
        i.quiet = true;
        i.stamp = 0xefa27256u;
        i.nowMs = 123456;
        i.oldest = 3;
        i.next = 4000;
        i.capacity = 16256;
        i.droppedRecords = 7;
        uint8_t out[ReplyMax];
        CHECK(infoReply(i, out) == 29);
        CHECK(out[0] == 1 && out[1] == 2 && out[2] == 1 && out[3] == 0 && out[4] == 1);
        CHECK(sdlog::get32(out + 5) == 0xefa27256u && sdlog::get32(out + 9) == 123456 && sdlog::get32(out + 13) == 3);
        CHECK(sdlog::get32(out + 17) == 4000 && sdlog::get32(out + 21) == 16256 && sdlog::get32(out + 25) == 7);
        CHECK(dumpReply(DumpResult::NotQuiet, 5, 5, 1, 9, out) == 17 && out[0] == 1 && sdlog::get32(out + 13) == 9);
        const uint8_t body[] = {0x10, 0x27, 0, 0, 0x80, 0};
        uint32_t from = 0, count = 0;
        CHECK(parseDump(body, 6, from, count) && from == 10000 && count == 128);
        CHECK(!parseDump(body, 5, from, count));
        const uint8_t zero[] = {1, 0, 0, 0, 0, 0};
        CHECK(!parseDump(zero, 6, from, count));
        CHECK(ReplyMax <= 48 && CmdFirst >= 0x50); // inside the config protocol's extension range, clear of the VESC ids
    });
}

static void finding()
{
    test("a dump may run in DISARM whether the wheels turn or not, never in a bench run or another mode", [] {
        sdlog::Motion m;
        m.disarmed = true;
        m.freshL = m.freshR = true;
        m.rpmL = 8.0f; // nudged (2026-12-09: this aborted a pull)
        CHECK(mayDump(m));
        m.benchActive = true;
        CHECK(!mayDump(m));
        m.benchActive = false;
        m.disarmed = false;
        CHECK(!mayDump(m));
    });
    test("FIND: the sector holding a chair time, by binary search over the store", [] {
        std::vector<uint8_t> mem(16 * SectorSize);
        SectorStore s;
        s.attach(mem.data(), mem.size());
        CHECK(findSector(s, 5000) == 1); // empty: next()
        // 40 sectors, each starting at 1000 + 100 * (seq - 1) ms, a DROP-only one at 30.
        for (uint32_t seq = 1; seq <= 40; ++seq)
        {
            std::vector<uint8_t> sector(SectorSize);
            uint8_t *p = sector.data() + sdlog::SectorHeaderSize;
            size_t used = 0;
            if (seq == 30)
            {
                p[0] = sdlog::RecDrop;
                p[1] = 8;
                used = 10;
            }
            else
            {
                sdlog::Sample smp;
                smp.ms = 1000 + 100 * (seq - 1);
                used = sdlog::encodeSample(smp, p);
                const auto t = textRecord(50, 't');
                memcpy(p + used, t.data(), t.size());
                used += t.size();
            }
            sdlog::sealDataSector(sector.data(), used, RamFileNumber, seq);
            s.push(sector.data());
        }
        CHECK(s.oldest() == 25 && s.next() == 41);
        uint32_t ms = 0;
        CHECK(firstMs(s.peek(25), ms) && ms == 3400 && !firstMs(s.peek(30), ms));
        CHECK(findSector(s, 3400) == 25 && findSector(s, 3499) == 25 && findSector(s, 3500) == 26);
        CHECK(findSector(s, 100) == 25);    // before everything held: the oldest
        CHECK(findSector(s, 99999) == 40);  // after: the newest
        CHECK(findSector(s, 4250) == 33);
        const uint32_t at = findSector(s, 3950); // around the DROP-only sector
        CHECK(at == 29 || at == 30);
        uint8_t out[ReplyMax];
        CHECK(findReply(33, 4200, 25, 41, 3400, 4900, out) == 24 && sdlog::get32(out + 20) == 4900);
    });
}

int main()
{
    store();
    sinkTests();
    shrink();
    bootSequence();
    lines();
    dumps();
    replies();
    finding();
    std::cout << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
