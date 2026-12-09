// The SD log's card thread (src/sd_logger.h) against a simulated card: a ride,
// a power cut at every sector, a card that goes busy for seconds, one that is
// pulled out and put back, one that never answers, a full card (rolling), a cut
// during the file work at power-on, and a thread restart. Pure logic.
//
// The simulated card keeps what it has been sent since the last commit in its
// own buffer: a power cut (or a reset by mount) loses that, as a real card may.
// Its clock moves with every call, so a slow card makes the thread late, not
// the "control loop" (Rig::produce), which keeps producing 50 samples a second
// whatever the card does. That the control loop really does not wait is the
// thread's job on the Teensy (sd_store.cpp), not something a host test can show.
#include "sd_logger.h"
#include <algorithm>
#include <array>
#include <functional>
#include <iostream>
#include <map>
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

using Block = std::array<uint8_t, SectorSize>;
constexpr uint32_t FileSectorsMax = FileBytes / SectorSize;

class FakeCard final : public Card
{
public:
    // ---- the simulated card
    uint32_t capacity = 1u << 22; // sectors: 2 GB
    uint32_t reserved = 2048;     // file system area at the start, never a file's
    uint32_t fileCap = 0;         // > 0: a file gets at most this many sectors (to make files fill quickly)
    uint64_t us = 0;
    bool present = true, formatted = true, failReads = false;
    uint64_t busyUntil = 0;
    uint32_t writeUs = 10, commitUs = 7000, fsUs = 3000, mountUs = 110000;
    int dieAfterFsWrites = -1; // the power goes right after this many file-system writes
    struct File
    {
        uint32_t first = 0, alloc = 0, size = 0;
    };
    std::map<uint32_t, File> files;
    std::map<uint32_t, Block> flash;                  // survives a power cut
    std::vector<std::pair<uint32_t, Block>> buffer;   // sent, not committed
    uint32_t counterValue = 0;
    bool mounted = false;
    uint8_t err = 0;
    // ---- what the tests look at
    uint32_t writes = 0, commits = 0, fsWrites = 0, mounts = 0;
    uint32_t writesWhileBusy = 0, writesOutsideFiles = 0;
    std::vector<uint64_t> commitTimes;

    // Pulled out, or the power went: the card's buffer is gone.
    void pull() { present = false; mounted = false; buffer.clear(); }
    // The power goes now. `keep` of the buffered sectors made it to flash first
    // (cards write in order); with `tear`, the next one is half written.
    void powerCut(size_t keep = 0, bool tear = false)
    {
        for (size_t i = 0; i < keep && i < buffer.size(); ++i)
            flash[buffer[i].first] = buffer[i].second;
        if (tear && keep < buffer.size())
        {
            Block b = buffer[keep].second;
            for (size_t i = SectorSize / 2; i < SectorSize; ++i)
                b[i] = 0xA5;
            flash[buffer[keep].first] = b;
        }
        buffer.clear();
        mounted = false;
    }
    Block peek(uint32_t lba) const
    {
        for (auto it = buffer.rbegin(); it != buffer.rend(); ++it)
            if (it->first == lba)
                return it->second;
        const auto f = flash.find(lba);
        if (f != flash.end())
            return f->second;
        Block garbage;
        garbage.fill(static_cast<uint8_t>(lba * 37));
        return garbage;
    }
    // A file's sectors as a reader of the card would see them.
    Block fileSector(uint32_t number, uint32_t index) const { return peek(files.at(number).first + index); }

    // ---- Card
    bool mount() override
    {
        us += mountUs;
        ++mounts;
        mounted = false;
        buffer.clear(); // a reset: whatever the card had not put into flash is gone
        if (!present)
        {
            err = 0x17;
            return false;
        }
        err = 0;
        if (!formatted)
            return false;
        mounted = true;
        return true;
    }
    uint8_t error() override { return err; }
    uint32_t nowUs() override { return static_cast<uint32_t>(us); }
    bool busy() override { return present && us < busyUntil; }
    bool write(uint32_t sector, const uint8_t *data) override
    {
        if (us < busyUntil)
            ++writesWhileBusy;
        us += writeUs;
        if (!ready())
            return false;
        bool inside = false;
        for (const auto &f : files)
            inside = inside || (sector >= f.second.first && sector < f.second.first + f.second.alloc);
        if (!inside)
            ++writesOutsideFiles;
        Block b;
        memcpy(b.data(), data, SectorSize);
        buffer.emplace_back(sector, b);
        ++writes;
        return true;
    }
    bool commit() override
    {
        us += commitUs;
        if (!ready())
            return false;
        for (const auto &w : buffer)
            flash[w.first] = w.second;
        buffer.clear();
        ++commits;
        commitTimes.push_back(us);
        return true;
    }
    uint32_t counter() override { return ready() ? counterValue : 0; }
    void setCounter(uint32_t n) override
    {
        if (fsWrite())
            counterValue = n;
    }
    uint32_t highest() override { return ready() && !files.empty() ? files.rbegin()->first : 0; }
    uint32_t oldest(uint32_t keepA, uint32_t keepB) override
    {
        if (!ready())
            return 0;
        for (const auto &f : files)
            if (f.first != keepA && f.first != keepB)
                return f.first;
        return 0;
    }
    bool remove(uint32_t n) override
    {
        if (!fsWrite())
            return false;
        return files.erase(n) == 1; // its sectors keep their old contents
    }
    Created create(uint32_t n, uint32_t bytes, uint32_t &first, uint32_t &sectors) override
    {
        if (!ready() || files.count(n))
            return Created::Failed;
        const uint32_t need = bytes / SectorSize;
        uint32_t at = reserved;
        for (const auto &f : sortedByPlace())
        {
            if (f.first >= at + need)
                break;
            at = std::max(at, f.first + f.alloc);
        }
        if (at + need > capacity)
            return Created::NoRoom;
        if (!fsWrite())
            return Created::Failed;
        File f;
        f.first = at;
        f.alloc = need;
        f.size = need;
        files[n] = f;
        first = at;
        sectors = fileCap ? std::min(need, fileCap) : need;
        return Created::Ok;
    }
    uint32_t fileSectors(uint32_t n) override { return ready() && files.count(n) ? files[n].size : 0; }
    bool read(uint32_t n, uint32_t index, uint8_t *out) override
    {
        us += 200;
        if (!ready() || failReads || !files.count(n))
            return false;
        const Block b = fileSector(n, index);
        memcpy(out, b.data(), SectorSize);
        return true;
    }
    bool truncate(uint32_t n, uint32_t sectors) override
    {
        if (!files.count(n) || !fsWrite())
            return false;
        files[n].size = files[n].alloc = sectors;
        return true;
    }

private:
    bool ready()
    {
        if (!present || !mounted)
        {
            err = 0x1C;
            return false;
        }
        return true;
    }
    bool fsWrite()
    {
        us += fsUs;
        if (!ready())
            return false;
        ++fsWrites;
        if (dieAfterFsWrites >= 0 && static_cast<int>(fsWrites) >= dieAfterFsWrites)
        {
            dieAfterFsWrites = -1;
            // This write lands; then the power goes (the caller's next call fails).
            pendingDeath_ = true;
        }
        return true;
    }
    std::vector<File> sortedByPlace() const
    {
        std::vector<File> v;
        for (const auto &f : files)
            v.push_back(f.second);
        std::sort(v.begin(), v.end(), [](const File &a, const File &b) { return a.first < b.first; });
        return v;
    }

public:
    bool pendingDeath_ = false;
};

// One power-on: the control loop's records into the ring, the card thread's steps.
struct Rig
{
    FakeCard &card;
    std::vector<uint8_t> storage;
    Ring ring;
    Logger logger;
    bool quiet = false;
    uint64_t nextSampleUs, nextTextUs;
    static uint32_t seq; // across power-ons, so a later boot's records are told apart
    std::vector<std::pair<uint32_t, uint32_t>> produced; // (sequence, ms)

    explicit Rig(FakeCard &c, size_t ringBytes = 448 * 1024)
        : card(c), storage(ringBytes), ring(storage.data(), storage.size()), logger(c, ring),
          nextSampleUs(c.us), nextTextUs(c.us)
    {
        logger.begin(0x0badf00d);
    }
    uint32_t ms() const { return static_cast<uint32_t>(card.us / 1000); }
    // The control loop: 50 samples a second (the sequence number in raw[0..1]) and a text line a second.
    void produce()
    {
        while (nextSampleUs <= card.us)
        {
            Sample s;
            s.ms = static_cast<uint32_t>(nextSampleUs / 1000);
            s.raw[0] = static_cast<uint16_t>(seq & 0xFFFF);
            s.raw[1] = static_cast<uint16_t>(seq >> 16);
            uint8_t r[RecordMax];
            ring.push(r, encodeSample(s, r));
            produced.emplace_back(seq++, s.ms);
            nextSampleUs += 20000;
        }
        while (nextTextUs <= card.us)
        {
            const std::string line = "DBG SYS up=" + std::to_string(nextTextUs / 1000000) + " loops=165000 loopMax=255 ctrl=5/5";
            uint8_t r[RecordMax];
            ring.push(r, encodeText(static_cast<uint32_t>(nextTextUs / 1000), line.data(), line.size(), r));
            nextTextUs += 1000000;
        }
    }
    // The card thread until `untilUs` or until `stop` says so (checked after every step).
    // An idle pass is the thread yielding: about a millisecond.
    void run(uint64_t untilUs, const std::function<bool()> &stop = nullptr)
    {
        while (card.us < untilUs)
        {
            produce();
            const bool used = logger.step(ms(), quiet);
            if (card.pendingDeath_)
            {
                card.pendingDeath_ = false;
                card.powerCut();
                card.present = false; // stays off until the test powers it on again
                return;
            }
            if (stop && stop())
                return;
            if (!used)
                card.us += 1000;
        }
        produce();
    }
    void runFor(double seconds, const std::function<bool()> &stop = nullptr)
    {
        run(card.us + static_cast<uint64_t>(seconds * 1e6), stop);
    }
};
uint32_t Rig::seq = 0;

// What a reader gets from the card: each file in number order, sectors until
// the first one that is not that file's next. Samples as their sequence
// numbers, a DROP as -(records dropped so far) - 1.
struct Read
{
    std::vector<int64_t> items;
    std::map<uint32_t, uint32_t> validSectors; // per file, header included
    std::vector<uint32_t> lastMsPerFile;
};
static Read readCard(const FakeCard &card)
{
    Read out;
    for (const auto &f : card.files)
    {
        const uint32_t n = f.first;
        uint32_t valid = 0;
        if (f.second.size == 0 || !fileHeaderValid(card.fileSector(n, 0).data(), n))
        {
            out.validSectors[n] = 0;
            continue;
        }
        valid = 1;
        for (uint32_t i = 1; i < f.second.size; ++i)
        {
            const Block b = card.fileSector(n, i);
            if (!dataSectorValid(b.data(), n, i))
                break;
            ++valid;
            const uint8_t *p = b.data() + SectorHeaderSize;
            const size_t used = get16(b.data() + 2);
            for (size_t at = 0; at + 2 <= used && p[at] != RecPad; at += 2u + p[at + 1])
            {
                if (p[at] == RecSample)
                    out.items.push_back(get16(p + at + 2 + 48) | (static_cast<int64_t>(get16(p + at + 2 + 50)) << 16));
                else if (p[at] == RecDrop)
                    out.items.push_back(-static_cast<int64_t>(get32(p + at + 2)) - 1);
            }
        }
        out.validSectors[n] = valid;
    }
    return out;
}
static std::vector<int64_t> samplesOnly(const std::vector<int64_t> &items)
{
    std::vector<int64_t> v;
    for (int64_t x : items)
        if (x >= 0)
            v.push_back(x);
    return v;
}
// first, first+1, ... with nothing missing and nothing twice.
static bool consecutive(const std::vector<int64_t> &v, int64_t first)
{
    for (size_t i = 0; i < v.size(); ++i)
        if (v[i] != first + static_cast<int64_t>(i))
            return false;
    return true;
}
static uint32_t msOf(const Rig &rig, int64_t sequence)
{
    for (const auto &p : rig.produced)
        if (p.first == sequence)
            return p.second;
    throw std::runtime_error("unknown sequence " + std::to_string(sequence));
}

static void ride()
{
    test("a ride: every record on the card in order, a commit every CommitMs, no file-system write while riding", [] {
        FakeCard card;
        Rig rig(card);
        const uint32_t first = Rig::seq;
        rig.run(2000000, [&] { return rig.logger.stats().opens == 1; });
        CHECK(rig.logger.stats().state == State::Ready && card.files.size() == 1);
        const uint32_t fsAtOpen = card.fsWrites;
        const size_t commitsAtOpen = card.commitTimes.size();
        rig.runFor(120.0); // two minutes armed and moving (quiet = false)
        CHECK(card.fsWrites == fsAtOpen);
        CHECK(card.writesOutsideFiles == 0 && card.writesWhileBusy == 0);
        uint64_t longest = 0;
        for (size_t i = commitsAtOpen + 1; i < card.commitTimes.size(); ++i)
            longest = std::max(longest, card.commitTimes[i] - card.commitTimes[i - 1]);
        std::cout << "  longest time between commits while riding: " << longest / 1000 << " ms\n";
        CHECK(longest <= (CommitMs + 200) * 1000ull);
        const auto got = samplesOnly(readCard(card).items);
        CHECK(consecutive(got, first));
        // All but what is still in RAM or not yet committed (well under a second).
        CHECK(rig.produced.back().second - msOf(rig, got.back()) < 800);
        const Logger::Stats s = rig.logger.stats();
        CHECK(s.failures == 0 && s.mounts == 1 && s.opens == 1 && rig.ring.droppedRecords() == 0);
        CHECK(s.sectorsWritten > 700 && s.everWritten && s.everCommitted);
    });
}

static void powerCuts()
{
    test("a power cut at every sector of a ride: earlier data and the file system intact, under 0.8 s lost", [] {
        size_t cuts = 0;
        uint32_t worstLossMs = 0;
        for (uint32_t k = 1; k <= 320; ++k)
            for (int variant = 0; variant < 3; ++variant)
            {
                // 0: everything the card had not committed is lost; 1: half of it
                // made it, then a torn sector; 2: all of it made it, the next torn.
                FakeCard card;
                Rig rig(card);
                const uint32_t first = Rig::seq;
                rig.run(120000000, [&] { return card.writes >= k + 1; }); // the header, then k data sectors
                const uint32_t fsBeforeCut = card.fsWrites;
                const uint32_t cutMs = rig.ms();
                const size_t buffered = card.buffer.size();
                card.powerCut(variant == 0 ? 0 : variant == 1 ? buffered / 2 : buffered, variant != 0);
                CHECK(card.fsWrites == fsBeforeCut && card.files.size() == 1);

                const Read before = readCard(card);
                const auto got = samplesOnly(before.items);
                CHECK(consecutive(got, first));
                if (cutMs > 1500)
                {
                    const uint32_t lost = got.empty() ? cutMs : cutMs - msOf(rig, got.back());
                    worstLossMs = std::max(worstLossMs, lost);
                    CHECK(lost < 800);
                }
                // Power on again: the file is cut to its last whole sector, nothing
                // in it changes, and a new file opens.
                Rig next(card);
                next.runFor(3.0, [&] { return next.logger.stats().opens == 1; });
                CHECK(next.logger.stats().state == State::Ready && card.files.size() == 2);
                const uint32_t number = card.files.begin()->first;
                CHECK(card.files.at(number).size == before.validSectors.at(number));
                const Read after = readCard(card);
                CHECK(std::vector<int64_t>(after.items.begin(), after.items.begin() + before.items.size()) == before.items);
                ++cuts;
            }
        std::cout << "  " << cuts << " cuts, the most lost: " << worstLossMs << " ms\n";
    });

    test("a power cut at each file-system write at power-on: the earlier logs stay whole, numbers never repeat", [] {
        for (int at = 1; at <= 6; ++at)
        {
            FakeCard card;
            {
                Rig rig(card);
                rig.runFor(10.0); // an earlier ride, file 1
                card.powerCut();
            }
            const Read ride = readCard(card);
            CHECK(!ride.items.empty());
            card.dieAfterFsWrites = static_cast<int>(card.fsWrites) + at; // during the next power-on
            {
                Rig rig(card);
                rig.runFor(5.0);
            }
            card.dieAfterFsWrites = -1; // past this boot's file work: it did not happen
            card.powerCut();
            card.present = true;
            Rig rig(card);
            rig.runFor(5.0, [&] { return rig.logger.stats().opens == 1; });
            CHECK(rig.logger.stats().state == State::Ready);
            const Read now = readCard(card);
            // File 1 reads exactly as it did; the newest file is above every other.
            CHECK(std::vector<int64_t>(now.items.begin(), now.items.begin() + ride.items.size()) == ride.items);
            CHECK(card.files.rbegin()->first >= 3 || card.files.size() == 2);
            CHECK(rig.logger.stats().file == card.files.rbegin()->first);
            // A file whose header never made it holds nothing and is cut to 0.
            for (const auto &f : card.files)
                if (f.first != rig.logger.stats().file)
                    CHECK(f.second.size == 0 || fileHeaderValid(card.fileSector(f.first, 0).data(), f.first));
        }
    });
}

static void badCards()
{
    test("the card goes busy for 3 s mid-ride: the thread waits, nothing is lost or written early", [] {
        FakeCard card;
        Rig rig(card);
        const uint32_t first = Rig::seq;
        rig.runFor(20.0);
        card.busyUntil = card.us + 3000000;
        rig.runFor(20.0);
        CHECK(card.writesWhileBusy == 0);
        const Logger::Stats s = rig.logger.stats();
        CHECK(s.state == State::Ready && s.failures == 0 && rig.ring.droppedRecords() == 0);
        const auto got = samplesOnly(readCard(card).items);
        CHECK(consecutive(got, first) && rig.produced.back().second - msOf(rig, got.back()) < 800);
    });

    test("busy for 8 s: given up after BusyGiveUpMs, mounted again, a new file, still nothing lost", [] {
        FakeCard card;
        Rig rig(card);
        const uint32_t first = Rig::seq;
        rig.runFor(20.0);
        card.busyUntil = card.us + 8000000;
        rig.runFor(30.0);
        const Logger::Stats s = rig.logger.stats();
        CHECK(s.state == State::Ready && s.failures == 1 && s.lastFailure == State::Stalled);
        CHECK(s.opens == 2 && card.files.size() == 2);
        // Only the new file's header was sent to a busy card (the driver waits
        // for it, in the card thread); no data sector ever was.
        CHECK(card.writesWhileBusy == 1);
        const auto got = samplesOnly(readCard(card).items);
        CHECK(consecutive(got, first) && rig.ring.droppedRecords() == 0);
        CHECK(rig.produced.back().second - msOf(rig, got.back()) < 800);
    });

    test("the card is pulled out mid-ride and put back 20 s later: retried, a new file, nothing lost", [] {
        FakeCard card;
        Rig rig(card);
        const uint32_t first = Rig::seq;
        rig.runFor(30.0);
        card.pull();
        rig.runFor(5.0);
        CHECK(rig.logger.stats().state == State::NoCard && rig.logger.stats().lastFailure == State::NoCard);
        rig.runFor(15.0);
        card.present = true;
        rig.runFor(40.0); // the retry delay has grown to 16 s by now
        const Logger::Stats s = rig.logger.stats();
        CHECK(s.state == State::Ready && s.opens == 2 && s.rewritten > 0);
        CHECK(s.failures >= 3 && rig.ring.droppedRecords() == 0);
        // The sectors the card had not committed when it went were written again into the new file.
        const auto got = samplesOnly(readCard(card).items);
        CHECK(consecutive(got, first));
        CHECK(rig.produced.back().second - msOf(rig, got.back()) < 800);
    });

    test("missing for longer than the RAM holds: the oldest of the wait go, counted and marked where they were", [] {
        FakeCard card;
        Rig rig(card, 64 * 1024); // about 18 s of RAM, to keep the test short
        const uint32_t first = Rig::seq;
        rig.runFor(10.0);
        card.pull();
        rig.runFor(60.0);
        card.present = true;
        rig.runFor(90.0);
        CHECK(rig.logger.stats().state == State::Ready && rig.ring.droppedRecords() > 0);
        const auto items = readCard(card).items;
        const auto drop = std::find_if(items.begin(), items.end(), [](int64_t x) { return x < 0; });
        CHECK(drop != items.end());
        CHECK(static_cast<uint32_t>(-*drop - 1) > 0);
        // Before the gap: from the start, whole. After it: whole to the end.
        const std::vector<int64_t> beforeGap(items.begin(), drop), afterGap(drop + 1, items.end());
        CHECK(consecutive(samplesOnly(beforeGap), first));
        const auto after = samplesOnly(afterGap);
        CHECK(!after.empty() && consecutive(after, after.front()));
        CHECK(rig.produced.back().second - msOf(rig, after.back()) < 800);
    });

    test("no card at power-on: retried with a growing delay (at most a minute), collected in RAM meanwhile", [] {
        FakeCard card;
        card.present = false;
        Rig rig(card);
        rig.runFor(200.0);
        CHECK(rig.logger.stats().state == State::NoCard && card.mounts >= 7 && card.mounts <= 10);
        CHECK(collecting(rig.logger.stats().state) && rig.ring.used() > 300 * 1024);
        card.present = true;
        rig.runFor(65.0, [&] { return rig.logger.stats().opens == 1; });
        CHECK(rig.logger.stats().state == State::Ready);
        rig.runFor(30.0);
        // The newest two minutes or so that were in RAM are on the card.
        const auto got = samplesOnly(readCard(card).items);
        CHECK(!got.empty() && consecutive(got, got.front()));
        CHECK(rig.produced.back().second - rig.produced[got.front() - rig.produced.front().first].second > 120000);

        FakeCard blank;
        blank.formatted = false;
        Rig other(blank);
        other.runFor(3.0);
        CHECK(other.logger.stats().state == State::BadFormat);
    });

    test("a card that cannot be read at power-on: nothing is cut, it is tried again", [] {
        FakeCard card;
        {
            Rig rig(card);
            rig.runFor(10.0);
            card.powerCut();
        }
        const uint32_t size = card.files.begin()->second.size;
        card.failReads = true;
        Rig rig(card);
        rig.runFor(3.0);
        CHECK(rig.logger.stats().state == State::WriteError && card.files.begin()->second.size == size);
        card.failReads = false;
        rig.runFor(5.0);
        CHECK(rig.logger.stats().state == State::Ready && card.files.begin()->second.size < size);
    });

    test("the thread is restarted mid-ride (watchdog): mounted again, nothing lost", [] {
        FakeCard card;
        Rig rig(card);
        const uint32_t first = Rig::seq;
        rig.runFor(20.0);
        rig.logger.restart(rig.ms());
        CHECK(rig.logger.stats().state == State::Hung);
        rig.runFor(10.0);
        const Logger::Stats s = rig.logger.stats();
        CHECK(s.state == State::Ready && s.opens == 2 && s.lastFailure == State::Hung);
        const auto got = samplesOnly(readCard(card).items);
        CHECK(consecutive(got, first) && rig.produced.back().second - msOf(rig, got.back()) < 800);
    });
}

static void rolling()
{
    test("a full card: the oldest logs are deleted for the next file, logging never stops", [] {
        FakeCard card;
        card.fileCap = 400; // a file fills in about a minute
        card.capacity = card.reserved + 3 * FileSectorsMax + FileSectorsMax / 2;
        // Something else on the card the log must never delete: a file system
        // entry outside `files` (a user's file) taking the first half file.
        card.reserved += FileSectorsMax / 2;
        Rig rig(card);
        const uint32_t first = Rig::seq;
        std::vector<uint32_t> seen;
        for (int i = 0; i < 60 * 12; ++i) // twelve minutes
        {
            rig.runFor(1.0);
            CHECK(rig.logger.stats().state == State::Ready || rig.logger.stats().opens == 0);
            if (seen.empty() || seen.back() != rig.logger.stats().file)
                seen.push_back(rig.logger.stats().file);
        }
        const Logger::Stats s = rig.logger.stats();
        std::cout << "  " << s.opens << " files opened, " << s.deleted << " old ones deleted, " << card.files.size()
                  << " on the card\n";
        CHECK(s.opens >= 10 && s.deleted >= s.opens - 3 && s.failures == 0);
        CHECK(card.files.size() == 3); // the card holds three; the oldest went each time
        CHECK(card.files.rbegin()->first == seen.back() && card.files.begin()->first == seen.back() - 2);
        // What is left is the newest stretch, whole, up to now.
        const auto got = samplesOnly(readCard(card).items);
        CHECK(consecutive(got, got.front()) && got.front() > static_cast<int64_t>(first));
        CHECK(rig.produced.back().second - msOf(rig, got.back()) < 800 && rig.ring.droppedRecords() == 0);
    });

    test("a card too small for a whole file: a smaller one, down to 4 MB", [] {
        FakeCard card;
        card.capacity = card.reserved + (FileBytes / 4 + 4096) / SectorSize;
        Rig rig(card);
        rig.runFor(3.0);
        CHECK(rig.logger.stats().state == State::Ready);
        CHECK(card.files.begin()->second.alloc == FileBytes / 4 / SectorSize);
        FakeCard tiny;
        tiny.capacity = tiny.reserved + SmallestFileBytes / SectorSize - 1;
        Rig none(tiny);
        none.runFor(3.0);
        CHECK(none.logger.stats().state == State::NoSpace && tiny.files.empty());
    });

    test("a nearly full file is swapped at a quiet moment, not while riding", [] {
        FakeCard card;
        card.fileCap = 800;
        Rig rig(card);
        rig.runFor(2.0);
        const uint32_t fs = card.fsWrites;
        // Riding until the file is in its last eighth: no new file.
        rig.run(~0ull, [&] { return rig.logger.writer().index() >= 800 - 800 / 8 + 5; });
        rig.runFor(1.0);
        CHECK(rig.logger.stats().opens == 1 && card.fsWrites == fs);
        rig.quiet = true; // DISARM, wheels stopped
        rig.runFor(1.0);
        CHECK(rig.logger.stats().opens == 2 && rig.logger.stats().state == State::Ready);
    });
}

int main()
{
    ride();
    powerCuts();
    badCards();
    rolling();
    std::cout << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
